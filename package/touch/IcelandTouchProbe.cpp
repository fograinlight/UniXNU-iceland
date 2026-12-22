// SPDX-License-Identifier: BSD-2-Clause-Patent
// OnePlus Pad 3 Pro (OPD2513 / SM8850P) NT36536 Touch Controller Bring-Up Probe.
// Uses QcomGeniSpi in PIO/FIFO mode (zero SMMU access, Gunyah EL2 safe).
// Boot args: touch=1..4 (1=GCC/TLMM snapshot, 2=clocks+pins+GENI info, 3=SPI init+NT36536 chip ID, 4=FW download+coord scan)
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <libkern/c++/OSSharedPtr.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <string.h>

extern "C" {
#include "GeniSpi.h"
#include "IcelandTouchBoard.h"
#include "IcelandNvtProtocol.h"
#include "IcelandTouchNoise.h"

void iceland_power_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void iceland_input_boost(uint32_t ms) __attribute__((weak_import));
void iceland_touch_sleep(bool asleep);
extern volatile int native_hid_input_results[8] __attribute__((weak_import));
extern const uint8_t iceland_touch_fw[];
extern const uint32_t iceland_touch_fw_size;

// Shared seqlock touch finger state consumed by NativeHidInput.cpp (ShengHidInput).
volatile uint32_t native_touch_seq = 0;
volatile uint32_t native_touch_count = 0;
volatile uint32_t native_touch_hid_reports = 0;
volatile int native_touch_xs[12] = {};
volatile int native_touch_ys[12] = {};
volatile int native_touch_ids[12] = {};

static void (*gTouchSinkFn)(void *) = nullptr;
static void *gTouchSinkCtx = nullptr;
void native_touch_set_sink(void (*fn)(void *), void *ctx) {
    gTouchSinkCtx = ctx;
    __atomic_store_n(&gTouchSinkFn, fn, __ATOMIC_RELEASE);
}
}

namespace {
volatile uint32_t gTouchWorkerReady = 0u;
volatile uint32_t gTouchAsleep = 0u;
volatile uint32_t gTouchPaused = 0u;

struct Region { OSSharedPtr<IOMemoryMap> keep; uintptr_t va = 0; };

bool mapRegion(uint64_t phys, uint64_t len, Region &r) {
    IODeviceMemory *m = IODeviceMemory::withRange(phys, len);
    if (!m) return false;
    r.keep = OSSharedPtr<IOMemoryMap>(m->map(kIOMapAnywhere | kIOMapInhibitCache), OSNoRetain);
    m->release();
    r.va = r.keep ? static_cast<uintptr_t>(r.keep->getVirtualAddress()) : 0;
    return r.va != 0;
}

uint32_t rd32(uintptr_t base, uint32_t off) { return *reinterpret_cast<volatile uint32_t *>(base + off); }
void wr32(uintptr_t base, uint32_t off, uint32_t v) {
    *reinterpret_cast<volatile uint32_t *>(base + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

uint32_t geniRd(void *ctx, uint32_t off) { return rd32(reinterpret_cast<uintptr_t>(ctx), off); }
void geniWr(void *ctx, uint32_t off, uint32_t v) { wr32(reinterpret_cast<uintptr_t>(ctx), off, v); }
void geniDelayUs(void *, unsigned us) {
    if (us > 50) { IODelay(us); return; }
    uint64_t f = 0, s = 0, n = 0;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(f));
    __asm__ volatile("isb\n\tmrs %0, cntpct_el0" : "=r"(s));
    uint64_t ticks = (f ? f : 19200000ULL) * us / 1000000ULL + 1;
    do { __asm__ volatile("isb\n\tmrs %0, cntpct_el0" : "=r"(n)); } while (n - s < ticks);
}

struct TouchSession {
    Region gccVote, gccHalt, gccS0, tlmmSpi, tlmmIrq, wrapper, se;
    struct geni_spi spi;
    struct nvt_bus bus;
    struct nvt_chip chip;
    uint8_t *scratch = nullptr;
    uint8_t *rxbuf = nullptr;
    uint64_t levelHz[TB_DFS_LEVELS];
    struct tb_clock_choice clk;
};

int nvtBusXfer(void *ctx, const uint8_t *tx, uint8_t *rx, size_t len) {
    TouchSession *s = static_cast<TouchSession *>(ctx);
    return geni_spi_transfer(&s->spi, tx, rx, len, 0);
}

void nvtBusDelayMs(void *, unsigned ms) {
    if (ms) IOSleep(ms);
}

// NativeHidInput.cpp (ShengHidInput) maps native_touch_xs[i] from 0..30479 and
// native_touch_ys[i] from 0..20319 into HID Report 3's 0..32767 logical range.
static constexpr uint32_t kNativeHidMaxX = 30480u;
static constexpr uint32_t kNativeHidMaxY = 20320u;

void publishFingers(const struct nvt_finger fingers[NVT_MAX_FINGERS], unsigned count,
                    unsigned rotMode, unsigned flipMask,
                    uint32_t *outFirstHx, uint32_t *outFirstHy) {
    // OPD2513 NT36536 reports native portrait 10x sub-pixel coords: X in 0..23999, Y in 0..33919
    // (verified from live.dts panel-coords=<0x5dc0 0x8480>, Android getevent -p, and stock ko).
    // Note: FWINFO b[4..7] swaps to 33920x24000 due to tx_rx_num_exchange_support; always use panel-coords.
    const uint32_t rawMaxX = TB_PANEL_X_MAX;  // 24000
    const uint32_t rawMaxY = TB_PANEL_Y_MAX;  // 33920
    if (count > 10u) count = 10u;

    uint32_t firstHx = 0, firstHy = 0;
    int tmpHx[10] = {}, tmpHy[10] = {}, tmpIds[10] = {};
    for (unsigned i = 0; i < count; ++i) {
        uint32_t rx = fingers[i].x;
        uint32_t ry = fingers[i].y;
        if (rx >= rawMaxX) rx = rawMaxX - 1u;
        if (ry >= rawMaxY) ry = rawMaxY - 1u;

        // Rotate native portrait sensor (24000x33920) into GOP landscape (3392x2400).
        // Default rotMode=1 (Android ROTATION_90 = 90 deg CCW, USB-C right, camera top):
        //   lx = ry (0..33919), ly = (rawMaxX - 1) - rx (0..23999).
        uint32_t lx, ly, landMaxX, landMaxY;
        switch (rotMode & 3u) {
        case 0u:  // Portrait 0 deg
            lx = rx; ly = ry;
            landMaxX = rawMaxX; landMaxY = rawMaxY;
            break;
        case 1u:  // Landscape 90 deg CCW (Android ROTATION_90 — default for OPD2513)
            lx = ry; ly = (rawMaxX - 1u) - rx;
            landMaxX = rawMaxY; landMaxY = rawMaxX;
            break;
        case 2u:  // Portrait 180 deg
            lx = (rawMaxX - 1u) - rx; ly = (rawMaxY - 1u) - ry;
            landMaxX = rawMaxX; landMaxY = rawMaxY;
            break;
        default:  // Landscape 270 deg (90 deg CW)
            lx = (rawMaxY - 1u) - ry; ly = rx;
            landMaxX = rawMaxY; landMaxY = rawMaxX;
            break;
        }
        if (flipMask & 1u) lx = (landMaxX - 1u) - lx;
        if (flipMask & 2u) ly = (landMaxY - 1u) - ly;

        uint32_t hx = (uint32_t)((uint64_t)lx * (kNativeHidMaxX - 1u) / (landMaxX - 1u));
        uint32_t hy = (uint32_t)((uint64_t)ly * (kNativeHidMaxY - 1u) / (landMaxY - 1u));
        if (hx >= kNativeHidMaxX) hx = kNativeHidMaxX - 1u;
        if (hy >= kNativeHidMaxY) hy = kNativeHidMaxY - 1u;
        tmpHx[i]  = (int)hx;
        tmpHy[i]  = (int)hy;
        tmpIds[i] = (int)fingers[i].id;
        if (i == 0u) { firstHx = hx; firstHy = hy; }
    }
    if (outFirstHx) *outFirstHx = firstHx;
    if (outFirstHy) *outFirstHy = firstHy;

    uint32_t seq = __atomic_load_n(&native_touch_seq, __ATOMIC_RELAXED);
    __atomic_store_n(&native_touch_seq, seq + 1u, __ATOMIC_RELEASE);
    native_touch_count = count;
    for (unsigned i = 0; i < count; ++i) {
        native_touch_xs[i]  = tmpHx[i];
        native_touch_ys[i]  = tmpHy[i];
        native_touch_ids[i] = tmpIds[i];
    }
    __atomic_store_n(&native_touch_seq, seq + 2u, __ATOMIC_RELEASE);
    void (*fn)(void *) = __atomic_load_n(&gTouchSinkFn, __ATOMIC_ACQUIRE);
    if (fn) fn(gTouchSinkCtx);
}

void touchWorker(void *arg, wait_result_t) {
    const unsigned stage = static_cast<unsigned>(reinterpret_cast<uintptr_t>(arg));
    IOSleep(2000);
    IOLog("iceland-touch: starting NT36536 bring-up (stage=%u, fw=%u bytes)\n", stage, (unsigned)iceland_touch_fw_size);

    TouchSession *s = static_cast<TouchSession *>(IOMalloc(sizeof(TouchSession)));
    if (!s) { IOLog("iceland-touch: OOM session\n"); thread_terminate(current_thread()); return; }
    memset(s, 0, sizeof(*s));

    // Map GCC pages, TLMM pages, QUP4 wrapper, and SPI SE0
    const bool okMap =
        mapRegion(TB_GCC_BASE + (TB_GCC_VOTE_ENABLE & ~0xfffu), 0x1000, s->gccVote) &&
        mapRegion(TB_GCC_BASE + (TB_HALT_M_AHB & ~0xfffu), 0x1000, s->gccHalt) &&
        mapRegion(TB_GCC_BASE + (TB_S0_RCG & ~0xfffu), 0x1000, s->gccS0) &&
        mapRegion(TB_TLMM_BASE + tb_tlmm_ctl(TB_GPIO_SPI_MISO), 4u * TB_GPIO_STRIDE, s->tlmmSpi) &&
        mapRegion(TB_TLMM_BASE + tb_tlmm_ctl(TB_GPIO_IRQ), TB_GPIO_STRIDE, s->tlmmIrq) &&
        mapRegion(TB_QUP_WRAPPER_BASE, 0x1000, s->wrapper) &&
        mapRegion(TB_SE_BASE, TB_SE_SIZE, s->se);
    if (!okMap) {
        IOLog("iceland-touch: MMIO map failed\n");
        thread_terminate(current_thread());
        return;
    }

    const uint32_t voteOff = TB_GCC_VOTE_ENABLE & 0xfffu;
    const uint32_t s0HaltOff = TB_HALT_S0 & 0xfffu;
    const uint32_t s0RcgOff = TB_S0_RCG & 0xfffu;
    const uint32_t voteBefore = rd32(s->gccVote.va, voteOff);
    const uint32_t dfsrBefore = rd32(s->gccS0.va, s0RcgOff + TB_RCG_DFSR_CMD);
    for (unsigned l = 0; l < TB_DFS_LEVELS; ++l) {
        uint32_t cfg = rd32(s->gccS0.va, s0RcgOff + TB_RCG_PERF_CFG(l));
        uint32_t mr  = rd32(s->gccS0.va, s0RcgOff + TB_RCG_PERF_M(l));
        uint32_t nr  = rd32(s->gccS0.va, s0RcgOff + TB_RCG_PERF_N(l));
        s->levelHz[l] = tb_dfs_level_hz(cfg, mr, nr);
    }
    const uint32_t pin48 = rd32(s->tlmmSpi.va, 0);
    const uint32_t pinIrq = rd32(s->tlmmIrq.va, 0);
    IOLog("iceland-touch: stage1 vote=0x%08x dfsr=0x%08x pin48=0x%08x pin158=0x%08x dfs0=%llu dfs1=%llu\n",
          voteBefore, dfsrBefore, pin48, pinIrq,
          (unsigned long long)s->levelHz[0], (unsigned long long)s->levelHz[1]);
    if (stage < 2u) { thread_terminate(current_thread()); return; }

    // Stage 2: Vote QUP4 clocks, wait for CBCR clear, configure SPI GPIOs 48..51 & IRQ 158
    wr32(s->gccVote.va, voteOff, voteBefore | TB_VOTE_ALL);
    const uint32_t halts[4] = {
        TB_HALT_M_AHB & 0xfffu, TB_HALT_S_AHB & 0xfffu,
        TB_HALT_CORE & 0xfffu, TB_HALT_CORE_2X & 0xfffu
    };
    unsigned clkOk = 0;
    for (unsigned t = 0; t < 200u; ++t) {
        bool off = (rd32(s->gccS0.va, s0HaltOff) & TB_CBCR_CLK_OFF) != 0;
        for (unsigned i = 0; i < 4u; ++i)
            if (rd32(s->gccHalt.va, halts[i]) & TB_CBCR_CLK_OFF) off = true;
        if (!off) { clkOk = 1; break; }
        geniDelayUs(nullptr, 20);
    }
    for (unsigned g = 0; g < 4u; ++g) {
        const uint32_t cur = rd32(s->tlmmSpi.va, g * TB_GPIO_STRIDE);
        uint32_t cfg = tb_pin_cfg(TB_FUNC_QUP4_SE0, TB_DRIVE_6MA);
        // SM8850P (pinctrl-kaanapali.c): GPIO 48..51 have egpio_present=BIT(11), egpio_enable=BIT(12).
        // Setting BIT(12) claims APPS TLMM ownership so QUP4 SE0 drives the physical SPI pads!
        if (cur & (1u << 11)) cfg |= (1u << 12);
        wr32(s->tlmmSpi.va, g * TB_GPIO_STRIDE, cfg);
    }
    wr32(s->tlmmIrq.va, 0, tb_pin_cfg(0u, 0u));
    const uint32_t pin48After = rd32(s->tlmmSpi.va, 0u);
    const uint32_t pin51After = rd32(s->tlmmSpi.va, 3u * TB_GPIO_STRIDE);

    s->spi.se = { reinterpret_cast<void *>(s->se.va), geniRd, geniWr, geniDelayUs };
    s->spi.wrapper = { reinterpret_cast<void *>(s->wrapper.va), geniRd, geniWr, geniDelayUs };
    s->spi.use_dma = 0;             // Pure PIO/FIFO mode -> zero SMMU access!
    s->spi.poll_only = 1;
    s->spi.allow_fifo_disabled = 1;
    s->spi.poll_limit = 500000u;

    int rc = clkOk ? geni_spi_read_info(&s->spi) : -1;
    IOLog("iceland-touch: stage2 clkOk=%u pin48=0x%08x pin51=0x%08x geni_info rc=%d proto=%u fw=0x%x fifo=%ux%u ifdis=0x%x qup=0x%x\n",
          clkOk, pin48After, pin51After, rc, s->spi.info.protocol, s->spi.info.fw_revision,
          s->spi.info.tx_fifo_depth, s->spi.info.fifo_width_bits,
          s->spi.info.if_disable, s->spi.info.qup_hw_version);
    if (stage < 3u || !clkOk || rc != 0) { thread_terminate(current_thread()); return; }

    // Stage 3: Init GENI SPI + clock + identify NT36536 silicon (TDDI in-cell shares LCD power/reset)
    rc = geni_spi_init(&s->spi);
    if (rc != 0) {
        IOLog("iceland-touch: geni_spi_init failed rc=%d\n", rc);
        thread_terminate(current_thread());
        return;
    }

    const unsigned os = s->spi.oversampling ? s->spi.oversampling : 1u;
    const unsigned idHz = 4000000u;
    if (tb_choose_clock(s->levelHz, TB_DFS_LEVELS, os, idHz, &s->clk) != 0) {
        s->clk = {0u, 1u, 19200000ULL, 19200000ULL / os};
    }
    rc = geni_spi_setup(&s->spi, TB_SPI_MODE, 0u);
    if (!rc) rc = geni_spi_set_clock(&s->spi, idHz, (unsigned)s->clk.sclk_hz, s->clk.level);
    IOLog("iceland-touch: stage3 spi setup/clk rc=%d level=%u sclk=%llu actual=%llu os=%u\n",
          rc, s->clk.level, (unsigned long long)s->clk.sclk_hz, (unsigned long long)s->clk.actual_hz, os);
    if (rc != 0) { thread_terminate(current_thread()); return; }

    s->scratch = static_cast<uint8_t *>(IOMalloc(NVT_TRANSFER_LEN + 16u));
    s->rxbuf   = static_cast<uint8_t *>(IOMalloc(NVT_READ_MAX + 16u));
    if (!s->scratch || !s->rxbuf) {
        IOLog("iceland-touch: OOM scratch/rxbuf\n");
        thread_terminate(current_thread());
        return;
    }
    s->bus = { s, nvtBusXfer, nvtBusDelayMs };
    s->chip.bus = &s->bus;
    s->chip.scratch = s->scratch;
    s->chip.rxbuf = s->rxbuf;

    rc = nvt_identify_nt36536(&s->chip);
    IOLog("iceland-touch: stage3 nvt_identify rc=%d id=%02x %02x %02x %02x %02x %02x cascade=%d map=%s\n",
          rc, s->chip.id[0], s->chip.id[1], s->chip.id[2], s->chip.id[3], s->chip.id[4], s->chip.id[5],
          s->chip.cascade, s->chip.map ? s->chip.map->name : "none");
    if (stage < 4u || rc != 0) { thread_terminate(current_thread()); return; }

    // Stay at 4 MHz SPI (verified clean ID readback) for reliable NT36536 cascade firmware download

    // Stage 4: Parse + download embedded NT36536 firmware + verify fw_ver/PID + start coordinate loop
    struct nvt_fw fw;
    rc = nvt_fw_parse_nt36536(&fw, iceland_touch_fw, iceland_touch_fw_size);
    IOLog("iceland-touch: stage4 fw_parse rc=%d parts=%u casc2=%d ilm=0x%x dlm=0x%x\n",
          rc, fw.count, fw.cascade_2nd_header,
          fw.count > 0 ? fw.part[0].size : 0u, fw.count > 1 ? fw.part[1].size : 0u);
    if (rc != 0) { thread_terminate(current_thread()); return; }

    rc = nvt_download_firmware_nt36536(&s->chip, &fw);
    IOLog("iceland-touch: stage4 fw_download rc=%d att=%u stg=%u polls=%u crcf=0x%02x ilm=%08x/%08x dlm=%08x/%08x rst=%02x evbuf=0x%x\n",
          rc, s->chip.dl_attempt, s->chip.dl_stage, s->chip.dl_polls, s->chip.crc_flags,
          s->chip.crc_golden[0], s->chip.crc_result[0],
          s->chip.crc_golden[1], s->chip.crc_result[1],
          s->chip.dl_reset_state[0], s->chip.event_buf_addr);
    if (rc != 0) { thread_terminate(current_thread()); return; }

    struct nvt_fw_info info;
    int infoRc = nvt_get_fw_info_nt36536(&s->chip, &info);
    IOLog("iceland-touch: stage4 fw_info rc=%d ver=0x%02x type=0x%02x prot=0x%02x PID=0x%04x max=%ux%u txrx=%ux%u\n",
          infoRc, info.fw_ver, info.fw_type, info.fw_eventbuf_prot, info.pid,
          info.abs_x_max, info.abs_y_max, info.x_num, info.y_num);

    // Coordinate poll loop (4 ms while touching with 120 Hz deduplicated MOVE pacing, 5 ms post-lift, 25 ms idle)
    unsigned rotMode = 1u;  // Default: Android ROTATION_90 (90 deg CCW -> 3392x2400 landscape, USB-C right)
    unsigned flipMask = 0u;
    unsigned noiseFilterOn = 1u; // Charging common-mode anti-noise filter (default ON; icetouch_noise=0 disables)
    unsigned moveMinMs = 8u;     // Min interval between continuous MOVE HID reports (8 ms = ~120 Hz 1:1 with DPU; 0 disables)
    (void)PE_parse_boot_argn("touch-rot", &rotMode, sizeof rotMode);
    (void)PE_parse_boot_argn("touch-flip", &flipMask, sizeof flipMask);
    (void)PE_parse_boot_argn("icetouch_noise", &noiseFilterOn, sizeof noiseFilterOn);
    (void)PE_parse_boot_argn("touch-move-ms", &moveMinMs, sizeof moveMinMs);
    if (moveMinMs > 33u) moveMinMs = 33u;
    const uint64_t moveMinUs = (moveMinMs > 0u) ? ((uint64_t)moveMinMs * 1000ULL - 500ULL) : 0ULL;
    auto touchNowUs = []() -> uint64_t {
        uint64_t ns = 0;
        absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
        return ns / 1000ULL;
    };
    auto touchNowMs = [&]() -> uint64_t {
        return touchNowUs() / 1000ULL;
    };

    auto recoverTouch = [&](const char *why, bool forceReload) -> bool {
        // 1. Re-assert QUP4 GCC clock votes and wait for CBCR halts to clear.
        wr32(s->gccVote.va, voteOff, rd32(s->gccVote.va, voteOff) | TB_VOTE_ALL);
        bool okClk = false;
        for (unsigned t = 0; t < 200u; ++t) {
            bool off = (rd32(s->gccS0.va, s0HaltOff) & TB_CBCR_CLK_OFF) != 0;
            for (unsigned i = 0; i < 4u; ++i)
                if (rd32(s->gccHalt.va, halts[i]) & TB_CBCR_CLK_OFF) off = true;
            if (!off) { okClk = true; break; }
            geniDelayUs(nullptr, 20);
        }
        // 2. Re-apply TLMM GPIO 48..51 (QUP4 SE0 + EGPIO_ENABLE) and IRQ GPIO 158.
        for (unsigned g = 0; g < 4u; ++g) {
            const uint32_t cur = rd32(s->tlmmSpi.va, g * TB_GPIO_STRIDE);
            uint32_t cfg = tb_pin_cfg(TB_FUNC_QUP4_SE0, TB_DRIVE_6MA);
            if (cur & (1u << 11)) cfg |= (1u << 12);
            wr32(s->tlmmSpi.va, g * TB_GPIO_STRIDE, cfg);
        }
        wr32(s->tlmmIrq.va, 0, tb_pin_cfg(0u, 0u));
        // 3. Re-initialize GENI SPI engine and clock divider.
        int r = okClk ? geni_spi_init(&s->spi) : -1;
        if (!r) r = geni_spi_setup(&s->spi, TB_SPI_MODE, 0u);
        if (!r) r = geni_spi_set_clock(&s->spi, idHz, (unsigned)s->clk.sclk_hz, s->clk.level);
        if (r != 0) {
            iceland_power_log("iceland-touch: %s GENI reinit failed (clk=%u rc=%d)\n", why, okClk ? 1u : 0u, r);
            return false;
        }
        // 4. Probe pre-reload NT36536 FW liveness for diagnostics.
        struct nvt_fw_info pre = {};
        int preRc = nvt_get_fw_info_nt36536(&s->chip, &pre);
        const bool alive = (preRc == 0 && pre.pid != 0u && pre.pid != 0xffffu &&
                            (info.pid == 0u || (pre.pid == info.pid && pre.fw_ver == info.fw_ver)));
        if (!forceReload && alive) {
            info = pre;
            iceland_power_log("iceland-touch: %s OK (FW alive PID=0x%04x ver=0x%02x)\n", why, pre.pid, pre.fw_ver);
            return true;
        }
        // 5. On deep-sleep wake (or dead FW), perform full bootloader reset + SRAM host download
        //    so the no-flash NT36536 MCU always resumes cleanly in active scan mode.
        struct nvt_fw_info wi = {};
        int idRc = nvt_identify_nt36536(&s->chip);
        int dlRc = (idRc == 0) ? nvt_download_firmware_nt36536(&s->chip, &fw) : idRc;
        int fiRc = (dlRc == 0) ? nvt_get_fw_info_nt36536(&s->chip, &wi) : dlRc;
        if (fiRc == 0 && wi.pid != 0u && wi.pid != 0xffffu) info = wi;
        iceland_power_log("iceland-touch: %s FW reload pre=(rc=%d pid=0x%04x ver=0x%02x) id=%d dl=%d info=%d PID=0x%04x ver=0x%02x\n",
                          why, preRc, pre.pid, pre.fw_ver, idRc, dlRc, fiRc, wi.pid, wi.fw_ver);
        return dlRc == 0;
    };

    uint8_t raw[NVT_COORD_BUF_LEN];
    struct nvt_finger fingers[NVT_MAX_FINGERS];
    struct iceland_tnoise tnoise;
    iceland_tnoise_reset(&tnoise);
    unsigned prevCount = 0;
    unsigned lastPubCnt = 0;
    uint64_t lastPubUs = 0ULL;
    uint8_t lastPubId[NVT_MAX_FINGERS] = {};
    uint16_t lastPubX[NVT_MAX_FINGERS] = {};
    uint16_t lastPubY[NVT_MAX_FINGERS] = {};
    uint32_t totalPolls = 0, totalEvents = 0, readErrs = 0, consecErrs = 0, wakeEvents = 8u, noiseLogged = 0u;
    __atomic_store_n(&gTouchWorkerReady, 1u, __ATOMIC_RELEASE);
    for (;;) {
        if (__atomic_load_n(&gTouchAsleep, __ATOMIC_ACQUIRE) != 0u) {
            if (prevCount > 0u) {
                publishFingers(fingers, 0u, rotMode, flipMask, nullptr, nullptr);
                prevCount = 0u;
            }
            lastPubCnt = 0u;
            lastPubUs = 0ULL;
            iceland_tnoise_reset(&tnoise);
            __atomic_store_n(&gTouchPaused, 1u, __ATOMIC_RELEASE);
            while (__atomic_load_n(&gTouchAsleep, __ATOMIC_ACQUIRE) != 0u) {
                IOSleep(25);
            }
            __atomic_store_n(&gTouchPaused, 0u, __ATOMIC_RELEASE);
            // Allow panel/TDDI power rails and DPU timing to settle before SPI recovery.
            IOSleep(80);
            for (unsigned attempt = 0u; attempt < 3u; ++attempt) {
                if (recoverTouch("wake", true)) break;
                IOSleep(150);
            }
            iceland_tnoise_reset(&tnoise);
            consecErrs = 0u;
            wakeEvents = 0u;
            continue;
        }
        uint32_t irqLevel = rd32(s->tlmmIrq.va, 4u) & 1u;
        // Unconditionally poll NT36536 coordinate buffer: NT36536 INT (GPIO 158) is a short
        // falling-edge pulse that level-sampling can miss. A 65-byte SPI read takes ~130 us.
        unsigned cnt = 0;
        int rrc = nvt_read_coords_nt36536(&s->chip, fingers, &cnt, raw);
        if (rrc == 0) {
            consecErrs = 0u;
            enum iceland_tnoise_action noiseAct = ICELAND_TNOISE_PASS;
            if (noiseFilterOn != 0u) {
                struct iceland_tnoise_pt pts[NVT_MAX_FINGERS];
                const unsigned npts = (cnt <= NVT_MAX_FINGERS) ? cnt : NVT_MAX_FINGERS;
                for (unsigned i = 0u; i < npts; ++i) {
                    pts[i].id = fingers[i].id;
                    pts[i].x = fingers[i].x;
                    pts[i].y = fingers[i].y;
                }
                noiseAct = iceland_tnoise_frame(&tnoise, touchNowMs(), pts, npts);
            }
            if (noiseAct != ICELAND_TNOISE_PASS) {
                const uint32_t totalDrops = tnoise.drops_flood + tnoise.drops_cool + tnoise.drops_jump;
                if (noiseLogged < 8u || (totalDrops % 100u) == 0u) {
                    ++noiseLogged;
                    iceland_power_log("iceland-touch: nf %u c=%u (%u/%u/%u)\n",
                                      (unsigned)noiseAct, cnt, tnoise.drops_flood, tnoise.drops_cool, tnoise.drops_jump);
                }
                if (noiseAct == ICELAND_TNOISE_LIFT && prevCount > 0u) {
                    publishFingers(fingers, 0u, rotMode, flipMask, nullptr, nullptr);
                    prevCount = 0u;
                    lastPubCnt = 0u;
                    lastPubUs = 0ULL;
                }
                cnt = 0u;
            } else if (cnt > 0u || prevCount > 0u) {
                if (cnt > 0u && &iceland_input_boost) iceland_input_boost(260u);
                const uint64_t nowUs = touchNowUs();
                // Always emit down / up / finger-count transitions immediately (0 ms delay).
                // For continuous MOVE frames, deduplicate identical sub-pixel coordinates (<= 0.2 px)
                // and pace to 1 report per 120 Hz display frame (default 8 ms) so macOS 27.3
                // BKHIDDirectTouchEventProcessor / Gestures.framework never starves WindowServer.
                bool shouldPub = (cnt != prevCount);
                if (!shouldPub && cnt > 0u) {
                    const unsigned ncmp = (cnt <= NVT_MAX_FINGERS) ? cnt : NVT_MAX_FINGERS;
                    bool moved = (ncmp != lastPubCnt);
                    for (unsigned i = 0u; !moved && i < ncmp; ++i) {
                        const uint32_t dx = (fingers[i].x >= lastPubX[i])
                            ? (uint32_t)(fingers[i].x - lastPubX[i])
                            : (uint32_t)(lastPubX[i] - fingers[i].x);
                        const uint32_t dy = (fingers[i].y >= lastPubY[i])
                            ? (uint32_t)(fingers[i].y - lastPubY[i])
                            : (uint32_t)(lastPubY[i] - fingers[i].y);
                        if (fingers[i].id != lastPubId[i] || dx > 2u || dy > 2u) {
                            moved = true;
                        }
                    }
                    if (moved && (moveMinUs == 0ULL || (nowUs - lastPubUs) >= moveMinUs)) {
                        shouldPub = true;
                    }
                }
                if (shouldPub) {
                    uint32_t hx = 0, hy = 0;
                    publishFingers(fingers, cnt, rotMode, flipMask, &hx, &hy);
                    lastPubUs = nowUs;
                    lastPubCnt = (cnt <= NVT_MAX_FINGERS) ? cnt : NVT_MAX_FINGERS;
                    for (unsigned i = 0u; i < lastPubCnt; ++i) {
                        lastPubId[i] = fingers[i].id;
                        lastPubX[i] = fingers[i].x;
                        lastPubY[i] = fingers[i].y;
                    }
                    if (cnt != prevCount || (totalEvents < 12u && cnt > 0u) || (wakeEvents < 6u && cnt > 0u)) {
                        const int hidRc = (&native_hid_input_results) ? native_hid_input_results[6] : -999;
                        if (wakeEvents < 6u && cnt > 0u) {
                            ++wakeEvents;
                            iceland_power_log("iceland-touch: wake-event #%u fingers=%u raw=(%u,%u) hid=(%u,%u) rep=%u hid_rc=%d\n",
                                              wakeEvents, cnt,
                                              fingers[0].x, fingers[0].y, hx, hy,
                                              native_touch_hid_reports, hidRc);
                        } else if (totalEvents < 12u || cnt != prevCount) {
                            iceland_power_log("iceland-touch: event #%u fingers=%u raw=(%u,%u) hid=(%u,%u)\n",
                                              ++totalEvents, cnt,
                                              cnt ? fingers[0].x : 0u, cnt ? fingers[0].y : 0u, hx, hy);
                        }
                    }
                }
                prevCount = cnt;
            }
        } else {
            // If QUP4 GCC vote or GENI SPI state was disturbed, re-vote and recover automatically.
            consecErrs++;
            if (++readErrs <= 5u || (readErrs % 100u) == 0u) {
                wr32(s->gccVote.va, voteOff, rd32(s->gccVote.va, voteOff) | TB_VOTE_ALL);
                iceland_power_log("iceland-touch: read_coords err=%d (#%u, revoted QUP4)\n", rrc, readErrs);
            }
            if (consecErrs == 5u || (consecErrs % 250u) == 0u) {
                (void)recoverTouch("err-recovery", false);
            }
        }
        if (++totalPolls == 1u) {
            iceland_power_log("iceland-touch: READY scanning (irq_pin158=%u, PID=0x%04x, ver=0x%02x, rot=%u, flip=%u, move_ms=%u)\n",
                              irqLevel, info.pid, info.fw_ver, rotMode, flipMask, moveMinMs);
        }
        static uint32_t idlePolls = 0u;
        if (cnt > 0u || prevCount > 0u || irqLevel == 0u) {
            idlePolls = 0u;
        } else if (idlePolls < 450u) {
            ++idlePolls;
        }
        // Poll at 4 ms while touching (pairs cleanly with 7.5 ms MOVE gate -> steady ~120 Hz unique reports
        // and <= 4 ms lift/tap latency), 5 ms for ~2 s post-lift, and 25 ms in deep idle.
        IOSleep(cnt > 0u ? 4u : (idlePolls >= 400u ? 25u : 5u));
    }
}
}  // namespace

extern "C" void iceland_touch_sleep(bool asleep) {
    if (!__atomic_load_n(&gTouchWorkerReady, __ATOMIC_ACQUIRE)) return;
    if (asleep) {
        const bool already = __atomic_exchange_n(&gTouchAsleep, 1u, __ATOMIC_ACQ_REL) != 0u;
        for (unsigned waited = 0u; waited < 250u && __atomic_load_n(&gTouchPaused, __ATOMIC_ACQUIRE) == 0u; waited += 5u) {
            IOSleep(5);
        }
        if (!already) {
            iceland_power_log("iceland-touch: sleep pause (paused=%u)\n",
                              __atomic_load_n(&gTouchPaused, __ATOMIC_ACQUIRE));
        }
    } else {
        __atomic_store_n(&gTouchAsleep, 0u, __ATOMIC_RELEASE);
    }
}

extern "C" void iceland_touch_probe(void) {
    unsigned stage = 0;
    if (!PE_parse_boot_argn("touch", &stage, sizeof stage) || stage < 1u || stage > 4u) return;
    thread_t thread = nullptr;
    if (kernel_thread_start(touchWorker, reinterpret_cast<void *>(static_cast<uintptr_t>(stage)), &thread) == KERN_SUCCESS)
        thread_deallocate(thread);
}
