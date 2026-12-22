// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure UniXNU Adreno 840 (SM8850P / gen8_2_1) staged GPU bring-up for OnePlus Pad 3 Pro (OPD2513 / iceland)
// running macOS 27.3 (26C5035r, arm64e) with NativeMetal (`NativeAdrenoMetal.bundle`).
//
// Boot arguments:
//   iceland-gpu=<1..11>       Staged bring-up (1..10 run up to stage N and panic with full register report;
//                             11 brings up GPU, runs 2x NativeAdrenoABI v2 client self-test rounds, logs via IOLog,
//                             and continues boot). Automatically defaults to 11 when gpu-metal=1 is set.
//   gpu-metal=1               Publish AGXAccelerator (: IOGraphicsFamily IOAccelerator) for macOS 27.3 Metal discovery.
//   iceland-gpu-perf=<1..18>  Initial GX performance level (default 18 = 1200 MHz).
//   iceland-gpu-bw=<1..11>    Override DDR bandwidth level.
//   iceland-gpu-dcvs=1        Enable GMU CX busy counter 16 ms DCVS loop.
//   iceland-gpu-pool=<MiB>    Contiguous write-combine BO pool size (default 1024 MiB).
//   iceland-gpu-delay=<s>     Optional startup delay in seconds.
#include <IOKit/IOService.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOUserClient.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSSymbol.h>
#include <kern/thread.h>
#include <kern/debug.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <mach/kmod.h>
#include <stdarg.h>

extern "C" {
void opd2513_log_putc(char c);
#include "IcelandGpuBoard.h"
#include "IcelandGmu.h"
#include "IcelandCmdDb.h"
#include "IcelandHfi.h"
#include "AdrenoHfi.h"
#include "AdrenoPM4.h"

volatile uint32_t iceland_gpu_stage;
extern const uint8_t iceland_gmu_firmware[], iceland_sqe_firmware[], iceland_aqe_firmware[], iceland_zap_firmware[];
extern const uint64_t iceland_gmu_firmware_size, iceland_sqe_firmware_size, iceland_aqe_firmware_size, iceland_zap_firmware_size;

int boot_log_export_put(uint32_t, uint32_t, uint32_t, const void *, uint32_t) { return -1; }
IOReturn armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *), void *context, uint32_t *readback, uint64_t *router);
int get_preemption_level(void);

void native_adreno_accelerator_static_init(void) __asm__("__GLOBAL__sub_I_NativeAdrenoAccelerator.cpp");
IOService *native_adreno_accelerator_allocate(void);
unsigned native_adreno_accelerator_instance_size(void);
kern_return_t OSKextLoadKextWithIdentifier(const char *);
extern kmod_info_t g_kernel_kmod_info;

volatile uint32_t native_adreno_pool_mib = 0;
extern volatile uint32_t native_adreno_pool_status, native_adreno_pool_stats[8];
extern volatile uint32_t native_adreno_io_coherent;
extern volatile uint32_t native_adreno_owned_coherent;
extern volatile uint32_t native_adreno_walk_coherent[3];
volatile uint32_t native_adreno_flush_imports = 0;
volatile uint32_t native_gpu_dcvs[15] = {};
unsigned int native_pmap_user_mappings(uint32_t, void **, uint64_t *, char *) { return 0; }
extern uint64_t (*native_adreno_vm_now_us)(void);
extern void native_adreno_gpu_interrupt(uint32_t status);
extern bool native_adreno_fences(uint32_t *submitted, uint32_t *retired);
volatile uint64_t native_adreno_fence_phys = 0;
}

#include "IcelandA840HwInit.h"
#include "NativeAdrenoGmuContext.h"
#include "NativeAdrenoGpuContext.h"
#include "NativeAdrenoCpInit.h"
#include "NativeAdrenoIrq.h"
#include "NativeAdrenoTimer.h"
#include "NativeAdrenoSubmit.h"
#include "NativeAdrenoUserClient.h"
#include "NativeAdrenoMemory.h"

extern "C" IOReturn native_adreno_publish(NativeAdrenoVm *, NativeAdrenoSubmit *, NativeAdrenoRing *, const NativeAdrenoRingClock *,
    const NativeAdrenoTimer *, const NativeAdrenoAbiDeviceInfo *, uint32_t, uint32_t);
extern "C" IOService *native_adreno_published_service();
extern "C" uint32_t native_adreno_publish_stats(uint32_t *closed);
extern "C" {
struct NativeAdrenoMetalDiag {
    uint32_t opens, busy, bad, closes, reports, property_reads, foreign_opens, foreign_type, name_reads, calls, last_selector, last_status, ext_entries, ext_selector, ext_status, ext_in, ext_out, tunnel_calls, probes, sel_bits[8], mb_maps, mb_calls, marks_total, marks[16], chk_macf, chk_res, chk_type, type_pass_lo, type_pass_hi, attach_status, inflight, inflight_since_calls, forced_unmaps;
    char opener[3][17];
    char reader[3][17];
    char name_reader[17];
    char starter[3][17];
    char report[64];
    char report2[64];
    uint32_t grants;
};
extern struct NativeAdrenoMetalDiag native_adreno_metal_diag;
extern volatile uint32_t native_adreno_mount_fail[4];
extern volatile uint32_t native_adreno_table_switches[8];
extern volatile uint32_t native_adreno_cp_aperture[4];
}

namespace {
struct Window { uint64_t phys, length; IOMemoryMap *map; uintptr_t va; };

Window gWindows[IG_WINDOWS] = {
    {IG_GCC_GPU_PAGE, 0x1000, nullptr, 0},
    {IG_GCC_VOTE_PAGE, 0x1000, nullptr, 0},
    {IG_GPUCC_BASE, IG_GPUCC_SIZE, nullptr, 0},
    {IG_GXCC_PAGE, 0x1000, nullptr, 0},
    {IG_SMMU_BASE, IG_SMMU_GR0_SIZE, nullptr, 0},
    {IG_GMU_PAGE, IG_GMU_WINDOW, nullptr, 0},
    {IG_GPU_BASE, IG_GPU_WINDOW, nullptr, 0},
};
Window gGmuWindows[IGM_WINDOWS] = {
    {IGM_GMU_BASE, IGM_GMU_SIZE, nullptr, 0},
    {IGM_RSCC_BASE, IGM_RSCC_SIZE, nullptr, 0},
    {IGM_GPU_BASE, IGM_GPU_SIZE, nullptr, 0},
    {IGM_CXMISC_BASE, IGM_CXMISC_SIZE, nullptr, 0},
};

uintptr_t mapOne(Window &w, IOOptionBits cache) {
    IODeviceMemory *memory = IODeviceMemory::withRange(w.phys, w.length);
    if (!memory) return 0;
    w.map = memory->map(kIOMapAnywhere | cache);
    memory->release();
    w.va = w.map ? static_cast<uintptr_t>(w.map->getVirtualAddress()) : 0;
    return w.va;
}
unsigned mapWindows(Window *windows, unsigned count) {
    unsigned have = 0;
    for (unsigned i = 0; i < count; ++i) if (mapOne(windows[i], kIOMapInhibitCache)) have |= 1u << i;
    return have;
}
int mmio(Window *windows, unsigned count, unsigned base, unsigned window, uint32_t offset, uint32_t *out, const uint32_t *in) {
    if (window >= count || !windows[window].va || offset + 4 > windows[window].length || (offset & 3)) return -1;
    iceland_gpu_stage = (base + window + 1) << 24 | offset | (in ? 1u << 23 : 0);
    volatile uint32_t *reg = reinterpret_cast<volatile uint32_t *>(windows[window].va + offset);
    if (in) { *reg = *in; __asm__ volatile("dsb sy" ::: "memory"); }
    else *out = *reg;
    return 0;
}
int rd(void *, unsigned window, uint32_t offset, uint32_t *out) { return mmio(gWindows, IG_WINDOWS, 0, window, offset, out, nullptr); }
int wr(void *, unsigned window, uint32_t offset, uint32_t value) { return mmio(gWindows, IG_WINDOWS, 0, window, offset, nullptr, &value); }
int grd(void *, unsigned window, uint32_t offset, uint32_t *out) { return mmio(gGmuWindows, IGM_WINDOWS, 8, window, offset, out, nullptr); }
int gwr(void *, unsigned window, uint32_t offset, uint32_t value) { return mmio(gGmuWindows, IGM_WINDOWS, 8, window, offset, nullptr, &value); }
void delayUs(void *, unsigned us) { IODelay(us); }
void barrier(void *) { __asm__ volatile("dsb sy" ::: "memory"); }

struct ScmRes { int64_t a0; uint64_t a1; unsigned resumes; };
ScmRes scmCall(uint64_t fn, uint64_t arginfo, uint64_t p0, uint64_t p1 = 0, uint64_t p2 = 0) {
    uint64_t first = fn, a6 = 0;
    unsigned resume = 0, busy = 0;
    while (resume < 10000) {
        register uint64_t x0 asm("x0") = first, x1 asm("x1") = arginfo, x2 asm("x2") = p0, x3 asm("x3") = p1;
        register uint64_t x4 asm("x4") = p2, x5 asm("x5") = 0, x6 asm("x6") = a6, x7 asm("x7") = 0;
        asm volatile("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
                     :: "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
        if (x0 == 1) { first = 1; a6 = x6; ++resume; continue; }
        if (int64_t(x0) == -12 && busy++ < 20) { first = fn; a6 = 0; IOSleep(30); continue; }
        return {int64_t(x0), x1, resume};
    }
    return {-1000, 0, resume};
}
constexpr uint64_t kScmGpuInitRegs = 0x42000000u | (0x28u << 8) | 0x01u;
constexpr uint64_t kGpuInitRegsArg = (1u << 0) | (1u << 3);

constexpr unsigned kGmuBank = 1, kGmuAsid = 1, kGmuSlot = 2, kGmuSid = 5;
constexpr uint64_t kSmmuWindow = 0x40000;

struct Mode4 {
    ScmRes scm;
    ig_gmu_clocks clocks;
    uint32_t smr[4], s2cr[4];
    uint32_t pwr_clk, rpmh, sysreset, fw_init, hfi, ao_count, version, rsc_status, seq_busy, rscc_ack, tcm_ret, ao_status;
    unsigned gmu_have;
    icd_result db;
    uint16_t gfx[16], mx[16], cx[16], gmxc[16];
    unsigned gfx_n, mx_n, cx_n, gmxc_n;
    int db_mapped;
};
struct Mode5 {
    int ran, s2cr_fixed;
    uint32_t s2cr_before;
    NativeAdrenoGmuContextReport ctx;
    IOReturn ctx_status, payload_status;
    NativeAdrenoGmuPayload payloads[5];
    unsigned payload_maps;
    igm_result gmu;
};
struct Mode6 {
    int ran;
    unsigned step;
    unsigned sent;
    ihf_tables t;
    AdrenoHfiStatus hs[5];
    uint32_t fw_error[5];
    size_t reply_words[5];
    int oob_ok;
    uint32_t oob_info, pwr_before, pwr_after, rpmh, gx_gdscr, gx_cfg, rbbm, rbbm_gfx, gbif_halt;
    unsigned oob_polls, gx_polls;
};
struct Mode7 {
    int ran;
    unsigned writes, io_errors;
    uint32_t gbif_halt, rbbm_gbif_halt;
    unsigned checked, matched;
    uint32_t bad_reg, bad_got, bad_want;
    uint32_t bad2_reg, bad2_got, bad2_want;
    uint32_t status, int0, cp_int;
    uint32_t fuse_freq, fuse_value, slices;
};
struct Mode8 {
    int ran;
    unsigned step;
    uint32_t s2cr_before[2];
    unsigned s2cr_fixed, views;
    NativeAdrenoGmuContextReport ctx;
    IOReturn ctx_status, buf_status;
    NativeAdrenoGpuBuffer buf[GpuBufferCount];
    uint32_t sqe_bad, aqe_bad;
    uint32_t actlr, actlr_set;
    uint32_t rptr0, wptr0, wptr;
    unsigned init_polls, fence_polls;
    int init_idle;
    uint32_t rptr, shadow, bv_rptr, status, int0, cp_int, pipe_int, hw_fault, sqe_status, protect_status;
    uint32_t fence, scratch, scratch_reg;
    uint32_t fsr, far_lo, far_hi, fsynr0, gfsr;
};
struct Mode9 {
    int ran, stage;
    int64_t init, mem, auth;
    unsigned resumes[3], polls, polls2;
    uint32_t fence, scratch, status, int0, cp_int, fsr;
};
struct Mode10 {
    int ran;
    unsigned step;
    IOReturn ring_attach, cp_init, irq_mask, irq_attach, timer, submit, publish;
    int init_wait, write_wait, secure_wait, nop_wait;
    uint32_t init_fence, init_seen, write_seen, scratch, secure_seen, irq_readback, irq_before, irq_after, irq_seen;
    uint64_t irq_router, ticks0, ticks1;
    int rounds[2], round_ok, round_steps, round_err_at;
    IOReturn round_err;
    uint32_t mem_status, opened, closed, status, int0, cp_int, fsr, gfsr;
    unsigned input_bits, output_bits;
};
struct Metal { uint32_t stage, registered; int kext, status; };

Mode4 gM4;
Mode5 gM5;
Mode6 gM6;
Mode7 gM7;
Mode8 gM8;
Mode9 gM9;
Mode10 gM10;
Metal gMetal = {0, 0, -99, 0};

Window gSmmu = {IG_SMMU_BASE, kSmmuWindow, nullptr, 0};
// CmdDb buffer allocated transiently in mode4() via IOMalloc(ICD_BYTES) and freed after mode6() ihf_build().
uint8_t *gCmdDbBuf = nullptr;
AdrenoHfi gHfi;
NativeAdrenoRing gRing;
NativeAdrenoCpInit gCpInit;
NativeAdrenoIrq gIrq;
NativeAdrenoTimer gTimer;
NativeAdrenoSubmit gSubmit;
volatile bool gIrqAttached;
volatile uint32_t gIrqCount, gIrqEmpty, gIrqSeen;
volatile uint32_t gIrqFatalStatus, gIrqFatalCp, gIrqFatalProt;
volatile uint32_t gIrqMaskActive = ICELAND_A8XX_INT_MASK;
volatile uint32_t gIrqConsecSame;
volatile uint32_t gIrqLastStatus;

constexpr uint64_t kGmemRangeMin = 0x4000000;
constexpr uint64_t kUcheTrapBase = 0x1fffffffff000ull;
NativeAdrenoAbiDeviceInfo gDeviceInfo = {
    0x44050a31u, 18u << 20, kGmemRangeMin, kUcheTrapBase,
    GpuClientVaStart, 0x60000000ull,
    16, 6, 1, 6, NativeAdrenoDeviceClientIova, 0
};

int hfiNotify(void *) {
    uint32_t one = 1;
    return mmio(gGmuWindows, IGM_WINDOWS, 8, IGM_WIN_GMU, IGM_GMU(IGM_HOST2GMU_INTR_SET), nullptr, &one);
}
int hfiInit(void *, volatile uint32_t *shared, uint32_t bytes, uint32_t iova) {
    return AdrenoHfiInitializeStopped(&gHfi, shared, bytes, iova, nullptr, hfiNotify) != AdrenoHfiSuccess;
}
void gmuProgress(uint32_t step) { iceland_gpu_stage = 0x50000000u | step; }
int hfiWaitOnce(void *) { IODelay(100); return 0; }

bool exchange(unsigned slot, unsigned id, const uint32_t *payload, size_t words) {
    Mode6 &m = gM6;
    uint32_t reply[16];
    iceland_gpu_stage = 0x60000000u | id << 8 | slot;
    m.sent |= 1u << slot;
    m.hs[slot] = AdrenoHfiExchange(&gHfi, id, payload, words, 10000, hfiWaitOnce, reply, 16, &m.reply_words[slot], &m.fw_error[slot]);
    gwr(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_GMU2HOST_INTR_CLR), 1);
    return m.hs[slot] == AdrenoHfiSuccess;
}

uint32_t gpuRd(uint32_t reg) {
    uint32_t v = 0xdeadbeef;
    if (grd(nullptr, IGM_WIN_GPU, reg * 4, &v)) ++gM7.io_errors;
    return v;
}
void gpuWr(uint32_t reg, uint32_t value) {
    ++gM7.writes;
    if (gwr(nullptr, IGM_WIN_GPU, reg * 4, value)) ++gM7.io_errors;
}
void gpuWr64(uint32_t reg, uint64_t value) { gpuWr(reg, uint32_t(value)); gpuWr(reg + 1, uint32_t(value >> 32)); }
void aperture(unsigned pipe) { gpuWr(A840_CP_APERTURE_CNTL_HOST, A840_APERTURE_PIPE(pipe)); }
void pipeWr(unsigned pipe, uint32_t reg, uint32_t value) { aperture(pipe); gpuWr(reg, value); }
uint32_t pipeRd(unsigned pipe, uint32_t reg) { aperture(pipe); return gpuRd(reg); }

void mode4(const ig_io &io, ig_result &r, unsigned have) {
    Mode4 &m = gM4;
    ig_gmu_clocks_on(&io, &r, &m.clocks);
    m.scm = scmCall(kScmGpuInitRegs, 1, kGpuInitRegsArg);
    if (have & (1u << IG_WIN_SMMU) && r.smmu == IG_DONE) {
        for (unsigned i = 0; i < 4; ++i) {
            rd(nullptr, IG_WIN_SMMU, IG_SMMU_SMR(i), &m.smr[i]);
            rd(nullptr, IG_WIN_SMMU, IG_SMMU_S2CR(i), &m.s2cr[i]);
        }
    }
    m.gmu_have = mapWindows(gGmuWindows, IGM_WINDOWS);
    if (m.clocks.step == 7 && m.gmu_have == (1u << IGM_WINDOWS) - 1) {
        grd(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_PWR_CLK_STATUS), &m.pwr_clk);
        grd(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_PWR_CLK_STATUS + 1), &m.rpmh);
        grd(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_CM3_SYSRESET), &m.sysreset);
        grd(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_CM3_FW_INIT_RESULT), &m.fw_init);
        grd(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_HFI_CTRL_STATUS), &m.hfi);
        grd(nullptr, IGM_WIN_GMU, IGM_GMU(0x1f840), &m.ao_count);
        grd(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_CM3_DTCM_START + 0xff8), &m.version);
        grd(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_RSCC_CONTROL_ACK), &m.rscc_ack);
        grd(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_AO_HOST_INTERRUPT_STATUS), &m.ao_status);
        grd(nullptr, IGM_WIN_RSCC, IGM_RSC_STATUS0, &m.rsc_status);
        grd(nullptr, IGM_WIN_RSCC, IGM_RSCC_SEQ_BUSY, &m.seq_busy);
        grd(nullptr, IGM_WIN_CXMISC, IGM_CX_TCM_RET_CNTL, &m.tcm_ret);
    }
    Window db = {ICD_BASE, ICD_BYTES, nullptr, 0};
    if (mapOne(db, kIOMapInhibitCache)) {
        m.db_mapped = 1;
        gCmdDbBuf = static_cast<uint8_t *>(IOMalloc(ICD_BYTES));
        if (gCmdDbBuf) {
            const volatile uint32_t *src = reinterpret_cast<const volatile uint32_t *>(db.va);
            uint32_t *dst = reinterpret_cast<uint32_t *>(gCmdDbBuf);
            for (uint32_t i = 0; i < ICD_BYTES / 4; ++i) dst[i] = src[i];
            icd_parse(gCmdDbBuf, ICD_BYTES, &m.db);
            m.gfx_n = icd_arc_levels(&m.db.r[ICD_GFX], m.gfx, 16);
            m.mx_n = icd_arc_levels(&m.db.r[ICD_MX], m.mx, 16);
            m.cx_n = icd_arc_levels(&m.db.r[ICD_CX], m.cx, 16);
            m.gmxc_n = icd_arc_levels(&m.db.r[ICD_GMXC], m.gmxc, 16);
        }
        db.map->release();
    }
}

void mode5(ig_result &r) {
    Mode5 &m = gM5;
    const Mode4 &p = gM4;
    if (r.smmu != IG_DONE || r.smr_valid || p.clocks.step != 7 || p.gmu_have != (1u << IGM_WINDOWS) - 1 || p.sysreset != 1) return;
    m.ran = 1;
    Window &smmu = gSmmu;
    if (!mapOne(smmu, kIOMapInhibitCache)) { m.ctx_status = kIOReturnNoMemory; return; }
    volatile uint32_t *s2cr = reinterpret_cast<volatile uint32_t *>(smmu.va + IG_SMMU_S2CR(kGmuSlot));
    m.s2cr_before = *s2cr;
    if (((m.s2cr_before >> 16) & 3) != 2 && !(p.smr[kGmuSlot] & (1u << 31))) {
        *s2cr = 0x20000;
        __asm__ volatile("dsb sy" ::: "memory");
        m.s2cr_fixed = 1;
    }
    m.ctx_status = NativeAdrenoGmuContextBringup(reinterpret_cast<volatile uint8_t *>(smmu.va), kSmmuWindow, kGmuBank, kGmuAsid,
                                                 kGmuSlot, kGmuSid, gmuProgress, &m.ctx);
    if (m.ctx_status) return;
    m.payload_status = NativeAdrenoGmuContextPayloads(m.payloads);
    if (m.payload_status) return;
    igm_memory memory[5] = {};
    static Window views[5];
    for (unsigned i = 0; i < 5; ++i) {
        views[i] = {m.payloads[i].physical, m.payloads[i].bytes, nullptr, 0};
        if (!mapOne(views[i], kIOMapWriteCombineCache)) return;
        ++m.payload_maps;
        memory[i] = {reinterpret_cast<volatile uint32_t *>(views[i].va), uint32_t(m.payloads[i].bytes), uint32_t(m.payloads[i].iova)};
    }
    igm_io io = {nullptr, grd, gwr, barrier, delayUs};
    igm_config config = {iceland_gmu_firmware, size_t(iceland_gmu_firmware_size), memory[0], memory[1], memory[2], memory[3], memory[4],
                         hfiInit, nullptr};
    iceland_gpu_stage = 0x51000000u;
    igm_cold_start(&io, &config, &m.gmu);
}

void mode6() {
    Mode6 &m = gM6;
    if (gM5.gmu.status != IGM_OK) return;
    m.ran = 1;
    m.step = 1;
    int ihfRc = ihf_build(&gM4.db, &m.t);
    if (gCmdDbBuf) { IOFree(gCmdDbBuf, ICD_BYTES); gCmdDbBuf = nullptr; }
    if (ihfRc) {
        IOLog("iceland-gpu: ihf_build failed st=%d failed_level=0x%x\n", m.t.status, m.t.failed_level);
        return;
    }
    m.step = 2;
    if (!exchange(0, IHF_MSG_TABLE, m.t.perf, IHF_PERF_WORDS)) return;
    m.step = 3;
    if (!exchange(1, IHF_MSG_BW_TABLE, m.t.bw, IHF_BW_WORDS)) return;
    m.step = 4;
    static const uint32_t handle = 0;
    if (!exchange(2, IHF_MSG_CORE_FW_START, &handle, 1)) return;
    m.step = 5;
    if (!exchange(3, IHF_MSG_START, nullptr, 0)) return;
    gwr(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_GMU2HOST_INTR_CLR), 0xffffffffu);
    gwr(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_GMU2HOST_INTR_MASK), ~IGM_CM3_FAULT);
    m.step = 6;
    grd(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_PWR_CLK_STATUS), &m.pwr_before);
    unsigned bw = 0, perf = 0;
    if (PE_parse_boot_argn("iceland-gpu-perf", &perf, sizeof perf) && perf >= 1 && perf <= m.t.perf_index) {
        m.t.perf_index = perf;
        m.t.bw_index = ihf_gpu_levels[perf].bw;
    }
    if (PE_parse_boot_argn("iceland-gpu-bw", &bw, sizeof bw) && bw >= 1 && bw < IHF_BWS) m.t.bw_index = bw;
    const uint32_t vote[3] = {1, m.t.perf_index, m.t.bw_index};
    if (!exchange(4, IHF_MSG_GX_BW_PERF_VOTE, vote, 3)) return;
    m.step = 7;
    gwr(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_HOST2GMU_INTR_SET), 1u << 30);
    for (;;) {
        ++m.oob_polls;
        grd(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_GMU2HOST_INTR_INFO), &m.oob_info);
        if (m.oob_info & (1u << 31)) break;
        if (m.oob_polls >= 1000) { grd(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_PWR_CLK_STATUS), &m.pwr_after); return; }
        IODelay(100);
    }
    gwr(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_GMU2HOST_INTR_CLR), 1u << 31);
    m.oob_ok = 1;
    m.step = 8;
    for (;;) {
        ++m.gx_polls;
        grd(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_PWR_CLK_STATUS), &m.pwr_after);
        if (!(m.pwr_after & 3)) break;
        if (m.gx_polls >= 1000) break;
        IODelay(100);
    }
    grd(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_PWR_CLK_STATUS + 1), &m.rpmh);
    rd(nullptr, IG_WIN_GXCC, IG_GX_GDSCR, &m.gx_gdscr);
    rd(nullptr, IG_WIN_GXCC, IG_GX_CFG_GDSCR, &m.gx_cfg);
    if (m.pwr_after & 3) return;
    m.step = 9;
    grd(nullptr, IGM_WIN_GPU, IG_RBBM_STATUS, &m.rbbm);
    grd(nullptr, IGM_WIN_GPU, IG_RBBM_GFX_STATUS, &m.rbbm_gfx);
    grd(nullptr, IGM_WIN_GPU, IG_RBBM_GBIF_HALT, &m.gbif_halt);
}

void mode7() {
    Mode7 &m = gM7;
    if (gM6.step != 9 || (gM6.pwr_after & 3)) return;
    m.ran = 1;
    aperture(A840_PIPE_NONE);
    gpuWr(A840_GBIF_HALT, 0);
    m.gbif_halt = gpuRd(A840_GBIF_HALT);
    gpuWr(A840_RBBM_GBIF_HALT, 0);
    m.rbbm_gbif_halt = gpuRd(A840_RBBM_GBIF_HALT);
    gpuWr(A840_RBBM_SECVID_TSB_CNTL, 0);
    gpuWr64(A840_RBBM_SECVID_TSB_TRUSTED_BASE, 0);
    gpuWr(A840_RBBM_SECVID_TSB_TRUSTED_SIZE, 0);
    gpuWr(A840_RBBM_PERFCTR_GPU_BUSY_MASKED, 0xffffffffu);
    gpuWr64(A840_UCHE_CCHE_GC_GMEM_RANGE_MIN, kGmemRangeMin);
    gpuWr64(A840_SP_HLSQ_GC_GMEM_RANGE_MIN, kGmemRangeMin);
    gpuWr64(A840_UCHE_TRAP_BASE, kUcheTrapBase);
    gpuWr64(A840_UCHE_WRITE_THRU_BASE, kUcheTrapBase);
    gpuWr64(A840_UCHE_CCHE_TRAP_BASE, kUcheTrapBase);
    gpuWr64(A840_UCHE_CCHE_WRITE_THRU_BASE, kUcheTrapBase);
    gpuWr(A840_RBBM_PERFCTR_CNTL, 1);
    gpuWr(A840_RBBM_SLICE_PERFCTR_CNTL, 1);
    gpuWr(A840_CP_PERFCTR_CP_SEL(0), 1);
    pipeWr(A840_PIPE_BV, A840_GRAS_NC_MODE_CNTL, A840_UBWC_GRAS_NC_MODE_CNTL);
    pipeWr(A840_PIPE_BR, A840_GRAS_NC_MODE_CNTL, A840_UBWC_GRAS_NC_MODE_CNTL);
    pipeWr(A840_PIPE_BR, A840_RB_CCU_NC_MODE_CNTL, A840_UBWC_RB_CCU_NC_MODE_CNTL);
    pipeWr(A840_PIPE_BR, A840_RB_CMP_NC_MODE_CNTL, A840_UBWC_RB_CMP_NC_MODE_CNTL);
    aperture(A840_PIPE_NONE);
    gpuWr(A840_SP_NC_MODE_CNTL, A840_UBWC_SP_NC_MODE_CNTL);
    gpuWr(A840_TPL1_NC_MODE_CNTL, A840_UBWC_TPL1_NC_MODE_CNTL);
    gpuWr(A840_UCHE_CLIENT_PF, (1u << 7) | 0x1);
    for (unsigned pipe = A840_PIPE_NONE; pipe <= A840_PIPE_DDE_BV; ++pipe) {
        if (pipe == A840_PIPE_LPAC) continue;
        aperture(pipe);
        for (unsigned i = 0; i < ICELAND_A840_NONCTXT_COUNT; ++i)
            if (IcelandA840Nonctxt[i][2] & (1u << pipe)) gpuWr(IcelandA840Nonctxt[i][0], IcelandA840Nonctxt[i][1]);
    }
    aperture(A840_PIPE_NONE);
    gpuWr(A840_RBBM_INTERFACE_HANG_INT_CNTL, (1u << 30) | 0xcfffff);
    gpuWr(A840_RBBM_SLICE_INTERFACE_HANG_INT_CNTL, 1u << 30);
    pipeWr(A840_PIPE_BR, A840_CP_PROTECT_CNTL_PIPE, ICELAND_A8XX_CP_PROTECT_CNTL);
    pipeWr(A840_PIPE_BV, A840_CP_PROTECT_CNTL_PIPE, ICELAND_A8XX_CP_PROTECT_CNTL);
    aperture(A840_PIPE_NONE);
    uint32_t final_cfg = 0;
    for (unsigned i = 0; i < ICELAND_A840_PROTECT_COUNT; ++i)
        if (IcelandA840Protect[i]) { gpuWr(A840_CP_PROTECT_GLOBAL(i), IcelandA840Protect[i]); final_cfg = IcelandA840Protect[i]; }
    pipeWr(A840_PIPE_BR, A840_CP_PROTECT_PIPE(15), final_cfg);
    pipeWr(A840_PIPE_BV, A840_CP_PROTECT_PIPE(15), final_cfg);
    aperture(A840_PIPE_NONE);
    pipeWr(A840_PIPE_BR, A840_RB_CONTEXT_SWITCH_GMEM_SAVE_RESTORE_ENABLE, 1);
    for (unsigned pipe = A840_PIPE_BR; pipe <= A840_PIPE_DDE_BV; ++pipe) {
        if (pipe == A840_PIPE_LPAC) continue;
        aperture(pipe);
        gpuWr(A840_CP_APRIV_CNTL_PIPE, pipe == A840_PIPE_BR ? ICELAND_A8XX_BR_APRIV_MASK : ICELAND_A8XX_APRIV_MASK);
        gpuWr(A840_CP_INTERRUPT_STATUS_MASK_PIPE, ICELAND_A8XX_CP_INTERRUPT_STATUS_MASK_PIPE);
        gpuWr(A840_CP_HW_FAULT_STATUS_MASK_PIPE, ICELAND_A8XX_CP_HW_FAULT_STATUS_MASK_PIPE);
    }
    aperture(A840_PIPE_NONE);
    gpuWr(A840_CP_INTERRUPT_STATUS_MASK_GLOBAL, ICELAND_A8XX_CP_GLOBAL_INT_MASK);
    gpuWr(A840_RBBM_INT_0_MASK, ICELAND_A8XX_INT_MASK);

    auto check = [&](unsigned pipe, uint32_t reg, uint32_t want) {
        const uint32_t got = pipeRd(pipe, reg);
        ++m.checked;
        if (got == want) ++m.matched;
        else if (!m.bad_reg) { m.bad_reg = reg | pipe << 20; m.bad_got = got; m.bad_want = want; }
        else if (!m.bad2_reg) { m.bad2_reg = reg | pipe << 20; m.bad2_got = got; m.bad2_want = want; }
    };
    for (unsigned i = 0; i < ICELAND_A840_PROTECT_COUNT; ++i) check(A840_PIPE_NONE, A840_CP_PROTECT_GLOBAL(i), IcelandA840Protect[i]);
    check(A840_PIPE_NONE, A840_RBBM_INT_0_MASK, ICELAND_A8XX_INT_MASK);
    check(A840_PIPE_NONE, A840_CP_INTERRUPT_STATUS_MASK_GLOBAL, ICELAND_A8XX_CP_GLOBAL_INT_MASK);
    check(A840_PIPE_NONE, A840_UCHE_TRAP_BASE, uint32_t(kUcheTrapBase));
    check(A840_PIPE_NONE, A840_UCHE_TRAP_BASE + 1, uint32_t(kUcheTrapBase >> 32));
    check(A840_PIPE_NONE, A840_SP_NC_MODE_CNTL, A840_UBWC_SP_NC_MODE_CNTL);
    check(A840_PIPE_NONE, A840_TPL1_NC_MODE_CNTL, A840_UBWC_TPL1_NC_MODE_CNTL);
    check(A840_PIPE_BR, A840_GRAS_NC_MODE_CNTL, A840_UBWC_GRAS_NC_MODE_CNTL);
    check(A840_PIPE_BR, A840_RB_CCU_NC_MODE_CNTL, A840_UBWC_RB_CCU_NC_MODE_CNTL);
    check(A840_PIPE_BR, A840_RB_CMP_NC_MODE_CNTL, A840_UBWC_RB_CMP_NC_MODE_CNTL);
    aperture(A840_PIPE_NONE);
    m.status = gpuRd(A840_RBBM_STATUS);
    m.int0 = gpuRd(A840_RBBM_INT_0_STATUS);
    m.cp_int = gpuRd(A840_CP_INTERRUPT_STATUS_GLOBAL);
    grd(nullptr, IGM_WIN_CXMISC, A840_CX_MISC_SW_FUSE_FREQ_LIMIT_STATUS * 4, &m.fuse_freq);
    grd(nullptr, IGM_WIN_CXMISC, A840_CX_MISC_SW_FUSE_VALUE * 4, &m.fuse_value);
    grd(nullptr, IGM_WIN_CXMISC, A840_CX_MISC_SLICE_ENABLE_FINAL * 4, &m.slices);
}

constexpr unsigned kGpuBank = 0, kGpuAsid = 2;
constexpr uint32_t kScratchMagic = 0x5e9a8400u;
enum : uint32_t { kPm4MemWrite = 0x3d, kPm4SetSecureMode = 0x66 };
volatile uint32_t *gGpuCpu[GpuBufferCount];
void gpuCtxProgress(uint32_t step) { iceland_gpu_stage = 0x80000000u | step; }

size_t bank0() {
    const uint32_t id1 = *reinterpret_cast<volatile uint32_t *>(gSmmu.va + 0x24);
    const size_t page = (id1 >> 31) ? 0x10000 : 0x1000, bank = page << (((id1 >> 28) & 7) + 1);
    return bank + 0x1000 <= kSmmuWindow ? bank : 0;
}
uint32_t smmuRd(size_t offset) { return gSmmu.va && offset ? *reinterpret_cast<volatile uint32_t *>(gSmmu.va + offset) : 0xdead; }

bool cpPrepare() {
    Mode8 &m = gM8;
    if (!gM7.ran || gM7.io_errors || !gSmmu.va) return false;
    m.ran = 1;
    m.step = 1;
    for (unsigned i = 0; i < 2; ++i) {
        volatile uint32_t *smr = reinterpret_cast<volatile uint32_t *>(gSmmu.va + IG_SMMU_SMR(i));
        volatile uint32_t *s2cr = reinterpret_cast<volatile uint32_t *>(gSmmu.va + IG_SMMU_S2CR(i));
        m.s2cr_before[i] = *s2cr;
        if (*smr & (1u << 31)) return false;
        if (((m.s2cr_before[i] >> 16) & 3) != 2) {
            *s2cr = 0x20000;
            __asm__ volatile("dsb sy" ::: "memory");
            m.s2cr_fixed |= 1u << i;
        }
    }
    m.step = 2;
    m.ctx_status = NativeAdrenoGpuContextBringup(reinterpret_cast<volatile uint8_t *>(gSmmu.va), kSmmuWindow, kGpuBank, kGpuAsid,
                                                 0, 0, 1, 1, gpuCtxProgress, &m.ctx);
    if (m.ctx_status) return false;
    const size_t b = bank0();
    m.actlr = smmuRd(b ? b + 0x4 : 0);
    unsigned actlr = 0x301;
    PE_parse_boot_argn("iceland-gpu-actlr", &actlr, sizeof actlr);
    m.actlr_set = m.actlr;
    if (b && actlr) {
        volatile uint32_t *cb = reinterpret_cast<volatile uint32_t *>(gSmmu.va + b);
        cb[0x4 / 4] = actlr;
        __asm__ volatile("dsb sy" ::: "memory");
        cb[0x618 / 4] = 0;
        __asm__ volatile("dsb sy" ::: "memory");
        cb[0x7f0 / 4] = 0;
        __asm__ volatile("dsb sy" ::: "memory");
        for (unsigned t = 0; t < 1000 && (cb[0x7f4 / 4] & 1); ++t) IODelay(1);
        m.actlr_set = cb[0x4 / 4];
    }
    m.step = 3;
    m.buf_status = NativeAdrenoGpuContextBuffers(m.buf);
    if (m.buf_status) return false;
    static Window views[GpuBufferCount];
    // Map SQE(0), Ring0(1), Memptrs0(2), Pwrup(3), Scratch(4), and AQE(11) write-combined for CPU access.
    static const unsigned wanted[6] = {0, 1, 2, 3, 4, 11};
    for (unsigned idx : wanted) {
        views[idx] = {m.buf[idx].physical, m.buf[idx].bytes, nullptr, 0};
        if (!mapOne(views[idx], kIOMapWriteCombineCache)) return false;
        gGpuCpu[idx] = reinterpret_cast<volatile uint32_t *>(views[idx].va);
        for (size_t k = 0; k < m.buf[idx].bytes / 4; ++k) gGpuCpu[idx][k] = 0;
        ++m.views;
    }
    native_adreno_fence_phys = m.buf[2].physical;
    m.step = 4;
    if (iceland_sqe_firmware_size <= 4 || iceland_sqe_firmware_size - 4 > m.buf[0].bytes) return false;
    if (iceland_aqe_firmware_size <= 4 || iceland_aqe_firmware_size - 4 > m.buf[11].bytes) return false;
    // Copy SQE and AQE microcode (dropping the 4-byte Linux header dword, as adreno_fw_create_bo does).
    m.step = 5;
    volatile uint8_t *sqeDst = reinterpret_cast<volatile uint8_t *>(gGpuCpu[0]);
    for (uint64_t i = 0; i < iceland_sqe_firmware_size - 4; ++i) sqeDst[i] = iceland_sqe_firmware[i + 4];
    volatile uint8_t *aqeDst = reinterpret_cast<volatile uint8_t *>(gGpuCpu[11]);
    for (uint64_t i = 0; i < iceland_aqe_firmware_size - 4; ++i) aqeDst[i] = iceland_aqe_firmware[i + 4];
    __asm__ volatile("dsb sy" ::: "memory");
    for (uint64_t i = 0; i < iceland_sqe_firmware_size - 4; ++i)
        if (sqeDst[i] != iceland_sqe_firmware[i + 4]) { m.sqe_bad = uint32_t(i + 1); return false; }
    for (uint64_t i = 0; i < iceland_aqe_firmware_size - 4; ++i)
        if (aqeDst[i] != iceland_aqe_firmware[i + 4]) { m.aqe_bad = uint32_t(i + 1); return false; }
    return true;
}

constexpr uint64_t kScmPil(uint32_t cmd) { return 0x42000000u | (0x02u << 8) | cmd; }
constexpr uint32_t kGpuPasId = 13;
constexpr uint64_t kZapPhys = 0x9959a000, kZapBytes = 0x2000;
NativeAdrenoMemory gZapMetadata;
uint32_t rd32le(const uint8_t *p) { return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24; }
uint16_t rd16le(const uint8_t *p) { return uint16_t(p[0] | p[1] << 8); }
int64_t scmResult(const ScmRes &r) { return r.a0 ? r.a0 : int64_t(r.a1); }

bool zapLoad() {
    Mode9 &m = gM9;
    m.ran = 1;
    const uint8_t *fw = iceland_zap_firmware;
    const uint64_t size = iceland_zap_firmware_size;
    m.stage = 1;
    if (size < 52 || fw[0] != 0x7f || fw[1] != 'E' || fw[2] != 'L' || fw[3] != 'F' || fw[4] != 1) { m.stage = -1; return false; }
    const uint32_t phoff = rd32le(fw + 28);
    const unsigned phent = rd16le(fw + 42), phnum = rd16le(fw + 44);
    if (phent != 32 || phnum < 2 || phnum > 16 || phoff + uint64_t(phnum) * 32 > size) { m.stage = -2; return false; }
    auto ph = [&](unsigned i, unsigned field) { return rd32le(fw + phoff + i * 32 + field * 4); };
    if (ph(0, 0) == 1) { m.stage = -3; return false; }
    unsigned hash = 0;
    for (unsigned i = 1; i < phnum && !hash; ++i) if (((ph(i, 6) >> 24) & 7) == 2) hash = i;
    if (!hash) { m.stage = -4; return false; }
    uint64_t lo = ~0ull, hi = 0;
    bool relocate = false;
    for (unsigned i = 0; i < phnum; ++i) {
        if (ph(i, 0) != 1 || ((ph(i, 6) >> 24) & 7) == 2 || !ph(i, 5)) continue;
        if (ph(i, 6) & (1u << 27)) relocate = true;
        lo = lo < ph(i, 3) ? lo : ph(i, 3);
        const uint64_t end = (uint64_t(ph(i, 3)) + ph(i, 5) + 0xfff) & ~0xfffull;
        hi = hi > end ? hi : end;
    }
    if (lo >= hi || hi - lo > kZapBytes) { m.stage = -5; return false; }
    const uint64_t ehdr = ph(0, 4), hashBytes = ph(hash, 4), hashOff = ph(hash, 1);
    if (ehdr > size || hashOff + hashBytes > size || ehdr + hashBytes > 0x4000) { m.stage = -6; return false; }
    m.stage = 2;
    const size_t metaBytes = size_t((ehdr + hashBytes + 0xfff) & ~0xfffull);
    if (gZapMetadata.allocate(metaBytes, 40, true, metaBytes) || gZapMetadata.spanCount() != 1) { m.stage = -7; return false; }
    uint8_t *meta = static_cast<uint8_t *>(gZapMetadata.mapping());
    for (uint64_t i = 0; i < ehdr; ++i) meta[i] = fw[i];
    for (uint64_t i = 0; i < hashBytes; ++i) meta[ehdr + i] = fw[hashOff + i];
    if (gZapMetadata.publishForDevice(0, metaBytes, true)) { m.stage = -8; return false; }
    m.stage = 3;
    ScmRes r = scmCall(kScmPil(0x01), 2 | (2u << 6), kGpuPasId, gZapMetadata.spans()[0].physical);
    m.init = scmResult(r);
    m.resumes[0] = r.resumes;
    if (m.init) return false;
    if (relocate) {
        m.stage = 4;
        r = scmCall(kScmPil(0x02), 3, kGpuPasId, kZapPhys, hi - lo);
        m.mem = scmResult(r);
        m.resumes[1] = r.resumes;
        if (m.mem) return false;
    }
    m.stage = 5;
    {
        Window region = {kZapPhys, kZapBytes, nullptr, 0};
        if (!mapOne(region, kIOMapWriteCombineCache)) { m.stage = -9; return false; }
        volatile uint8_t *dst = reinterpret_cast<volatile uint8_t *>(region.va);
        const uint64_t base = relocate ? lo : kZapPhys;
        bool fits = true;
        for (unsigned i = 0; i < phnum && fits; ++i) {
            if (ph(i, 0) != 1 || ((ph(i, 6) >> 24) & 7) == 2 || !ph(i, 5)) continue;
            const uint64_t to = uint64_t(ph(i, 3)) - base, file = ph(i, 4), mem = ph(i, 5), off = ph(i, 1);
            if (ph(i, 3) < base || to + mem > kZapBytes || file > mem || off + file > size) { fits = false; break; }
            for (uint64_t k = 0; k < file; ++k) dst[to + k] = fw[off + k];
            for (uint64_t k = file; k < mem; ++k) dst[to + k] = 0;
        }
        __asm__ volatile("dsb sy" ::: "memory");
        region.map->release();
        if (!fits) { m.stage = -10; return false; }
    }
    m.stage = 6;
    r = scmCall(kScmPil(0x05), 1, kGpuPasId);
    m.auth = scmResult(r);
    m.resumes[2] = r.resumes;
    if (m.auth) return false;
    m.stage = 9;
    return true;
}

static int gDcvsWait;
static volatile uint32_t gDcvsIdleSleep = 0;
int ringWrite(void *, uint32_t reg, uint32_t value) {
    int rc = gwr(nullptr, IGM_WIN_GPU, reg * 4, value);
    if (__atomic_load_n(&gDcvsIdleSleep, __ATOMIC_ACQUIRE) &&
        ml_get_interrupts_enabled() && !ml_at_interrupt_context() && get_preemption_level() == 0) {
        if (__atomic_exchange_n(&gDcvsIdleSleep, 0u, __ATOMIC_ACQ_REL)) {
            thread_wakeup(event_t(&gDcvsWait));
        }
    }
    return rc;
}
int ringRead(void *, uint32_t reg, uint32_t *value) { return grd(nullptr, IGM_WIN_GPU, reg * 4, value); }
int ringBarrier(void *) { __asm__ volatile("dsb sy" ::: "memory"); return 0; }
int ringPublish(void *, const volatile uint32_t *, size_t) { __asm__ volatile("dsb sy" ::: "memory"); return 0; }
int ringAcquire(void *, volatile uint32_t *, size_t) { __asm__ volatile("dsb sy" ::: "memory"); return 0; }
uint64_t ringNow(void *) { uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns / 1000; }
uint64_t vmClockNow(void) { return ringNow(nullptr); }
int ringIdle(void *) {
    if (gIrqAttached && ml_get_interrupts_enabled() && !ml_at_interrupt_context() && get_preemption_level() == 0) {
        assert_wait_timeout(event_t(&gIrqCount), THREAD_UNINT, 100, NSEC_PER_USEC);
        thread_block(THREAD_CONTINUE_NULL);
    } else {
        IODelay(20);
    }
    return 0;
}
const NativeAdrenoRingIo gRingIo{nullptr, ringWrite, ringRead, ringBarrier, nullptr, nullptr};
const NativeAdrenoRingCache gRingCache{nullptr, ringPublish, ringAcquire};
const NativeAdrenoRingClock gClock{nullptr, ringNow, ringIdle};
int timerRead(void *, uint32_t reg, uint32_t *value) { return grd(nullptr, IGM_WIN_GPU, reg * 4, value); }
const NativeAdrenoTimeIo gTimerIo{nullptr, timerRead};

void gpuIrq(void *) {
    NativeAdrenoIrqResult r{};
    const bool handled = gIrq.handle(&r) == kIOReturnSuccess;
    gIrqSeen = gIrqSeen | r.status;
    gIrqEmpty = handled && r.status ? 0 : gIrqEmpty + 1;
    const uint32_t nonFence = r.status & ~((1u << 20) | (1u << 8) | (1u << 0));
    if (handled && (r.flags & NativeAdrenoIrqFatal)) {
        gIrqFatalStatus = gIrqFatalStatus | r.status;
        if (r.cp_status) gIrqFatalCp = r.cp_status;
        if (r.protect_status) gIrqFatalProt = r.protect_status;
        // Mask off level-triggered fatal error bits immediately so CPU 0 never locks in an IRQ storm.
        if (nonFence) {
            gIrqMaskActive = gIrqMaskActive & ~nonFence;
            gwr(nullptr, IGM_WIN_GPU, A840_RBBM_INT_0_MASK * 4, gIrqMaskActive);
        }
    }
    // Only guard repeating NON-FENCE status bursts; normal fence completion IRQs (bit 20 / 8 / 0)
    // legitimately fire thousands of times in a row during smooth 60/120Hz rendering!
    if (nonFence && nonFence == gIrqLastStatus) {
        gIrqConsecSame = gIrqConsecSame + 1;
        if (gIrqConsecSame > 2000) {
            gIrqMaskActive = gIrqMaskActive & ~nonFence;
            gwr(nullptr, IGM_WIN_GPU, A840_RBBM_INT_0_MASK * 4, gIrqMaskActive);
            gIrqConsecSame = 0;
        }
    } else {
        gIrqLastStatus = nonFence;
        gIrqConsecSame = 0;
    }
    if (gIrqEmpty > 100000) {
        gIrqMaskActive = 0;
        gwr(nullptr, IGM_WIN_GPU, A840_RBBM_INT_0_MASK * 4, 0);
    }
    gIrqCount = gIrqCount + 1;
    if (handled && r.status) native_adreno_gpu_interrupt(r.status);
    thread_wakeup(event_t(&gIrqCount));
}

bool ringFence(const uint32_t *words, size_t count, int &result, uint32_t *seen) {
    uint32_t fence = 0;
    if (gRing.submit(words, count, &fence)) return false;
    result = gRing.wait(fence, &gClock, 200000, seen);
    return result == NativeAdrenoRingFenceComplete;
}

IOReturn clientCall(IOUserClient *uc, uint32_t method, const void *in, void *out) {
    IOExternalMethodArguments a{};
    a.version = kIOExternalMethodArgumentsCurrentVersion;
    a.selector = method;
    const size_t is = NativeAdrenoUserClient::inputSize(method), os = NativeAdrenoUserClient::outputSize(method);
    a.structureInput = is ? in : nullptr;
    a.structureInputSize = uint32_t(is);
    a.structureOutput = os ? out : nullptr;
    a.structureOutputSize = uint32_t(os);
    return uc->externalMethod(method, &a, nullptr, nullptr, nullptr);
}

constexpr UInt32 kAdrenoPluginOpenType = 0x4147;
int clientRound(IOService *service) {
    Mode10 &m = gM10;
    auto step = [&](IOReturn s) {
        const int index = m.round_steps++;
        if (!s) ++m.round_ok;
        else if (!m.round_err) { m.round_err = s; m.round_err_at = index; }
        return !s;
    };
    IOUserClient *uc = nullptr;
    if (!step(service->newUserClient(kernel_task, nullptr, kAdrenoPluginOpenType, nullptr, &uc)) || !uc) return -1;
    IOUserClient *second = nullptr;
    step(service->newUserClient(kernel_task, nullptr, kAdrenoPluginOpenType, nullptr, &second) == kIOReturnBusy ? 0 : kIOReturnError);
    if (second) second->release();
    NativeAdrenoAbiParams params{};
    step(clientCall(uc, NativeAdrenoMethodQuery, nullptr, &params));
    NativeAdrenoAbiDeviceInfo info{};
    step(clientCall(uc, NativeAdrenoMethodGetDeviceInfo, nullptr, &info));
    step(info.chip_id == gDeviceInfo.chip_id && info.gmem_bytes == gDeviceInfo.gmem_bytes ? 0 : kIOReturnError);
    NativeAdrenoAbiBoAlloc alloc{4096, 12, 0};
    NativeAdrenoAbiBoAllocReply ib{}, target{};
    int matched = -1;
    IOMemoryDescriptor *desc[2] = {};
    IOMemoryMap *maps[2] = {};
    if (step(clientCall(uc, NativeAdrenoMethodBoAlloc, &alloc, &ib)) && step(clientCall(uc, NativeAdrenoMethodBoAlloc, &alloc, &target))) {
        const uint64_t ibIova = 0x20004000, targetIova = 0x20005000;
        NativeAdrenoAbiBoMap mapIb{ib.handle, ibIova, 1, 0, 2, 0}, mapTarget{target.handle, targetIova, 3, 0, 2, 0};
        NativeAdrenoAbiBoMapReply mr{};
        NativeAdrenoAbiBoCpuMap cpuIb{ib.handle}, cpuTarget{target.handle};
        NativeAdrenoAbiBoCpuMapReply crIb{}, crTarget{};
        if (step(clientCall(uc, NativeAdrenoMethodBoMap, &mapIb, &mr)) && step(clientCall(uc, NativeAdrenoMethodBoMap, &mapTarget, &mr)) &&
            step(clientCall(uc, NativeAdrenoMethodBoCpuMap, &cpuIb, &crIb)) &&
            step(clientCall(uc, NativeAdrenoMethodBoCpuMap, &cpuTarget, &crTarget))) {
            IOOptionBits options[2] = {};
            const uint32_t tokens[2] = {crIb.token, crTarget.token};
            bool mapped = true;
            for (int i = 0; i < 2; ++i) {
                const IOReturn s = uc->clientMemoryForType(tokens[i], &options[i], &desc[i]);
                if (!m.mem_status) m.mem_status = uint32_t(s);
                if (s || !desc[i]) { mapped = false; continue; }
                maps[i] = desc[i]->createMappingInTask(kernel_task, 0, options[i]);
                if (!maps[i]) { mapped = false; if (!m.mem_status) m.mem_status = 0xbad; }
            }
            step(mapped ? 0 : kIOReturnNoMemory);
            if (mapped) {
                volatile uint32_t *iw = reinterpret_cast<volatile uint32_t *>(maps[0]->getVirtualAddress());
                volatile uint32_t *tw = reinterpret_cast<volatile uint32_t *>(maps[1]->getVirtualAddress());
                for (unsigned i = 0; i < 1024; ++i) tw[i] = 0xdeadbeef;
                const uint32_t values[3] = {0x0a840c0d, 0xfeed0840, 0x600d0000u | uint32_t(m.round_steps)};
                uint32_t words[12];
                bool built = true;
                for (unsigned i = 0; i < 3; ++i) {
                    built = built && AdrenoPM4Type7(kPm4MemWrite, 3, &words[i * 4]) == AdrenoPM4Success;
                    words[i * 4 + 1] = uint32_t(targetIova + i * 4); words[i * 4 + 2] = uint32_t(targetIova >> 32);
                    words[i * 4 + 3] = values[i];
                }
                for (unsigned i = 0; i < 12; ++i) iw[i] = words[i];
                __asm__ volatile("dsb sy" ::: "memory");
                NativeAdrenoAbiSubmit submit{};
                submit.buffer_count = 1;
                submit.buffers[0] = {ib.handle, ibIova, sizeof words};
                NativeAdrenoAbiSubmitReply sr{};
                if (step(built ? 0 : kIOReturnInternalError) && step(clientCall(uc, NativeAdrenoMethodSubmit, &submit, &sr))) {
                    NativeAdrenoAbiWaitFence wait{sr.fence, 200000000ull};
                    if (step(clientCall(uc, NativeAdrenoMethodWaitFence, &wait, nullptr))) {
                        __asm__ volatile("dsb sy" ::: "memory");
                        matched = (tw[0] == values[0]) + (tw[1] == values[1]) + (tw[2] == values[2]) + (tw[3] == 0xdeadbeef);
                    }
                }
                NativeAdrenoAbiTimestamp ts{};
                step(clientCall(uc, NativeAdrenoMethodGetTimestamp, nullptr, &ts));
            }
        }
    }
    for (auto *map : maps) if (map) map->release();
    for (auto *d : desc) if (d) d->release();
    step(uc->clientClose());
    uc->release();
    return matched;
}

static uint32_t gDcvsLevel, gDcvsChanges;
static volatile uint32_t gGpuLiveMHz = 0;
static volatile uint32_t gGpuLiveMaxMHz = 1200;
static volatile uint32_t gGpuLiveBusyPct = 0;
static volatile int32_t  gGpuLiveTempDeci = -1000;
static volatile uint32_t gGpuLivePerfLvl = 0;
static volatile uint32_t gGpuLiveBwLvl = 0;
static uint64_t gpuDcvsBusyTicks() {
    uint32_t hi = 0, lo = 0, hi2 = 0;
    if (grd(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_POWER_COUNTER_XO0_H), &hi)) return 0;
    if (grd(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_POWER_COUNTER_XO0_L), &lo)) return 0;
    if (grd(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_POWER_COUNTER_XO0_H), &hi2)) return 0;
    if (hi2 != hi && grd(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_POWER_COUNTER_XO0_L), &lo)) return 0;
    return uint64_t(hi2) << 32 | lo;
}
static volatile uint64_t gDcvsBootEndTicks = 0;
static volatile uint64_t gGpuInputBoostUntil = 0;
static volatile uint32_t gGpuSleepLocked = 0;
static volatile uint32_t gGpuSleepParked = 0;
static volatile uint32_t gGpuDcvsReady = 0;
static bool gpuDcvsVoteRaw(uint32_t level, uint32_t bw) {
    if (bw > 11u) bw = 11u;
    uint32_t vote[3] = {1, level, bw};
    bool ok = exchange(4, IHF_MSG_GX_BW_PERF_VOTE, vote, 3);
    if (ok) __atomic_store_n(&gGpuLiveBwLvl, bw, __ATOMIC_RELEASE);
    return ok;
}
static bool gpuDcvsVote(uint32_t level, uint32_t minBw = 3u) {
    // During the first 25s of boot OR heavy 3D / 120Hz Liquid Glass compositing, vote higher DDR/NOC
    // bandwidth so 3392x2400x4@120Hz multi-layer backdrop blur never starves LPDDR5X; at idle,
    // drop cleanly back to bw=3 (6.07 GB/s, safely above 3.91 GB/s DPU scanout).
    uint32_t bw = (level < IHF_GPU_LEVELS) ? ihf_gpu_levels[level].bw : 11u;
    const uint64_t bootEnd = __atomic_load_n(&gDcvsBootEndTicks, __ATOMIC_ACQUIRE);
    if (bootEnd && mach_absolute_time() < bootEnd) {
        bw = 11u;
    } else if (bw < minBw) {
        bw = minBw;
    }
    if (bw < 3u) bw = 3u;
    return gpuDcvsVoteRaw(level, bw);
}
static uint32_t gpuDcvsLevelFor(uint64_t hz, uint32_t top) {
    uint32_t l = 1;
    while (l < top && uint64_t(ihf_gpu_levels[l].khz) * 1000 < hz) ++l;
    return l;
}
extern "C" void iceland_gpu_activity_notify(uint32_t busyPct) __attribute__((weak_import));
extern "C" int32_t iceland_soc_max_temp_deci(void) __attribute__((weak_import));
extern "C" int32_t iceland_battery_temp_deci(void) __attribute__((weak_import));
extern "C" volatile uint32_t iceland_pm_lpm __attribute__((weak_import));
static void gpuDcvsThread(void *, wait_result_t) {
    uint32_t topMax = IHF_GPU_LEVELS - 1, arg = 0, minLevel = 1;
    if (PE_parse_boot_argn("iceland-gpu-dcvs-max", &arg, sizeof arg) && arg >= 1 && arg < IHF_GPU_LEVELS) topMax = arg;
    arg = 0;
    if (PE_parse_boot_argn("iceland-gpu-dcvs-min", &arg, sizeof arg) && arg >= 1 && arg <= topMax) minLevel = arg;
    uint64_t bootBwTicks = 0;
    nanoseconds_to_absolutetime(25ull * NSEC_PER_SEC, &bootBwTicks);
    __atomic_store_n(&gDcvsBootEndTicks, mach_absolute_time() + bootBwTicks, __ATOMIC_RELEASE);
    const uint32_t standbyLvl = (topMax >= 5u) ? 5u : topMax;   // L5 = 342 MHz gentle wake standby
    const uint32_t uiFloorLvl = (topMax >= 12u) ? 12u : topMax; // L12 = 646 MHz LPM UI cap
    const uint32_t uiDragFloorLvl = (topMax >= 15u) ? 15u : topMax; // L15 = 902 MHz smooth 120Hz Liquid Glass SYSMEM floor
    const uint32_t start = topMax >= 5u ? 5u : 1u;
    uint32_t cur = minLevel > start ? minLevel : start;
    gDcvsLevel = cur;
    gwr(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_AO_GPU_CX_BUSY_MASK), 0xff000000u);
    uint32_t sel = 0;
    if (!grd(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_POWER_COUNTER_SELECT_XO0), &sel))
        gwr(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_POWER_COUNTER_SELECT_XO0), (sel & ~0xffu) | (1u << 5));
    gwr(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_POWER_COUNTER_ENABLE), 1);
    if (gpuDcvsVote(cur, 3u)) gDcvsLevel = cur;
    __atomic_store_n(&gGpuLiveMaxMHz, ihf_gpu_levels[topMax].khz / 1000u, __ATOMIC_RELEASE);
    __atomic_store_n(&gGpuLiveMHz, ihf_gpu_levels[cur].khz / 1000u, __ATOMIC_RELEASE);
    __atomic_store_n(&gGpuLivePerfLvl, cur, __ATOMIC_RELEASE);
    IOLog("iceland-gpu: SM8850P DCVS 120Hz on levels %u..%u (%u..%u MHz), start %u MHz\n", minLevel, topMax,
          ihf_gpu_levels[minLevel].khz / 1000, ihf_gpu_levels[topMax].khz / 1000, ihf_gpu_levels[cur].khz / 1000);
    uint64_t gentleWakeTicks = 0, uiBurstTicks = 0;
    nanoseconds_to_absolutetime(48ull * NSEC_PER_MSEC, &gentleWakeTicks);
    nanoseconds_to_absolutetime(260ull * NSEC_PER_MSEC, &uiBurstTicks);
    uint64_t lastBusy = gpuDcvsBusyTicks(), lastT = mach_absolute_time(), idleSince = lastT;
    uint64_t runNs = 0, wakeUntil = 0, uiBurstUntil = 0;
    uint32_t down = 0, hold = 0;
    uint32_t thermalTop = topMax;
    uint64_t lastThermalT = lastT, lastLogT = lastT;
    const uint32_t thermalFloor = (topMax > 16u) ? 16u : minLevel; // L16 = 967 MHz sustained gaming floor
    const uint32_t warmFloor    = (topMax > 14u) ? 14u : minLevel; // L14 = 826 MHz warm cool-down floor
    const uint32_t emergFloor   = (topMax > 11u) ? 11u : minLevel; // L11 = 578 MHz high-temp protection floor
    // SM8850P dedicated GPU TSENS TM block: tsens5@0x0c22e000 (gpuss-0..10, 11 sensors,
    // verified from live.dts lines 16237-16650 & 27007-27015; Qualcomm tj_cfg = 105.0 C).
    Window gpuTsensWin = {0x0c22e000ULL, 0x1000ULL, nullptr, 0};
    (void)mapOne(gpuTsensWin, kIOMapInhibitCache);
    auto readGpuTempDeci = [&]() -> int32_t {
        if (!gpuTsensWin.va) return -1000;
        int32_t hottest = -1000;
        for (uint32_t i = 0; i < 11u; ++i) {
            uint32_t v = *reinterpret_cast<volatile uint32_t *>(gpuTsensWin.va + 0xa0u + 4u * i);
            if (!(v & (1u << 21))) continue;
            int32_t deci = (int32_t)((v & 0xfffu) << 20) >> 20;
            if (deci > hottest) hottest = deci;
        }
        return hottest;
    };
    int32_t lastGpuT = 0;
    int32_t lastSocT = 0;
    int32_t lastBattT = 250;
    uint32_t prevMinBw = 3u;
    uint32_t lastSubmitted = gRing.lastSubmitted();
    uint64_t lastSubmitT = 0;
    bool isIdleFloor = false;
    bool bootBwDone = false;
    __atomic_store_n(&gGpuDcvsReady, 1u, __ATOMIC_RELEASE);
    for (;;) {
        if (__atomic_load_n(&gGpuSleepLocked, __ATOMIC_ACQUIRE) != 0u) {
            // Safe system sleep park: drop GPU to L1 (160 MHz) and release GPU SH0/MC0/ACV DDR bandwidth
            // vote (bw=0, fallback bw=1) while backlight is dark so LPDDR5X/NoC can enter low power.
            uint32_t sleepBw = 0u;
            bool ok = gpuDcvsVoteRaw(minLevel, 0u);
            if (!ok) {
                sleepBw = 1u;
                ok = gpuDcvsVoteRaw(minLevel, 1u);
            }
            if (ok) {
                cur = minLevel;
                gDcvsLevel = cur;
                prevMinBw = sleepBw;
                __atomic_store_n(&gGpuLiveMHz, ihf_gpu_levels[cur].khz / 1000u, __ATOMIC_RELEASE);
                __atomic_store_n(&gGpuLivePerfLvl, cur, __ATOMIC_RELEASE);
            }
            __atomic_store_n(&gGpuLiveBusyPct, 0u, __ATOMIC_RELEASE);
            IOLog("[iceland-gpu] sleep park L%u(%uMHz) bw=%u (ok=%u)\n",
                  cur, ihf_gpu_levels[cur].khz / 1000u, sleepBw, ok ? 1u : 0u);
            __atomic_store_n(&gGpuSleepParked, 1u, __ATOMIC_RELEASE);
            while (__atomic_load_n(&gGpuSleepLocked, __ATOMIC_ACQUIRE) != 0u) {
                uint64_t sleepDl = 0;
                clock_interval_to_deadline(200, NSEC_PER_MSEC, &sleepDl);
                __atomic_store_n(&gDcvsIdleSleep, 1u, __ATOMIC_RELEASE);
                (void)assert_wait_deadline(event_t(&gDcvsWait), THREAD_UNINT, sleepDl);
                thread_block(THREAD_CONTINUE_NULL);
                __atomic_store_n(&gDcvsIdleSleep, 0u, __ATOMIC_RELEASE);
            }
            __atomic_store_n(&gGpuSleepParked, 0u, __ATOMIC_RELEASE);
            // Immediately restore snappy UI floor + BW9 on system wake before display lights up.
            if (gpuDcvsVote(uiFloorLvl, 9u)) {
                cur = uiFloorLvl;
                gDcvsLevel = cur;
                prevMinBw = 9u;
                __atomic_store_n(&gGpuLiveMHz, ihf_gpu_levels[cur].khz / 1000u, __ATOMIC_RELEASE);
                __atomic_store_n(&gGpuLivePerfLvl, cur, __ATOMIC_RELEASE);
            }
            lastBusy = gpuDcvsBusyTicks();
            lastT = mach_absolute_time();
            idleSince = lastT;
            isIdleFloor = false;
            continue;
        }
        uint64_t deadline;
        clock_interval_to_deadline(isIdleFloor ? 24 : 8, NSEC_PER_MSEC, &deadline);
        if (isIdleFloor) __atomic_store_n(&gDcvsIdleSleep, 1u, __ATOMIC_RELEASE);
        (void)assert_wait_deadline(event_t(&gDcvsWait), THREAD_UNINT, deadline);
        thread_block(THREAD_CONTINUE_NULL);
        __atomic_store_n(&gDcvsIdleSleep, 0u, __ATOMIC_RELEASE);
        const uint64_t busy = gpuDcvsBusyTicks(), t = mach_absolute_time();
        uint64_t ns = 0, sinceSubmit = 0;
        absolutetime_to_nanoseconds(t - lastT, &ns);
        if (!ns) continue;
        const uint64_t busyDelta = (busy - lastBusy) * 625 / 12;
        const uint64_t busyNs = busyDelta < ns ? busyDelta : ns;
        lastBusy = busy;
        lastT = t;
        const uint32_t submitted = gRing.lastSubmitted();
        if (submitted != lastSubmitted) {
            if (lastSubmitT) {
                absolutetime_to_nanoseconds(t - lastSubmitT, &sinceSubmit);
                if (sinceSubmit <= 45ull * NSEC_PER_MSEC) {
                    // Continuous multi-frame compositing (>22 fps: window drag, scroll, gesture, mouse/touch):
                    // latch smooth 120 Hz UI floor + full DDR BW for 260 ms, while 1 Hz idle ticks never trigger it.
                    uiBurstUntil = t + uiBurstTicks;
                } else {
                    // Cold single frame (e.g. clock tick / 1 Hz dashboard redraw): modest 342 MHz wake only.
                    wakeUntil = t + gentleWakeTicks;
                }
            }
            lastSubmitT = t;
            lastSubmitted = submitted;
        }
        const bool pending = int32_t(submitted - gRing.completedFence()) > 0;
        const bool active = (busyNs * 100ull >= ns * 2ull) || pending;
        const uint32_t busyPct = static_cast<uint32_t>((busyNs * 100ull) / ns);
        const uint32_t clampedBusy = busyPct > 100u ? 100u : busyPct;
        // Smooth GPU busy % with fast EWMA (alpha=1/4) so 1s UI polling doesn't flicker between 0% and 100%
        static uint32_t gBusySmoothQ4 = 0u;
        gBusySmoothQ4 = (gBusySmoothQ4 * 3u + (clampedBusy << 4)) >> 2;
        const uint32_t smoothBusy = (gBusySmoothQ4 + 8u) >> 4;
        __atomic_store_n(&gGpuLiveBusyPct, smoothBusy, __ATOMIC_RELEASE);
        const bool uiBurstActive = (t < uiBurstUntil);
        // Keep CPU clusters boosted during continuous window drag/compositing (works for mouse, trackpad & touch)
        // or genuinely sustained GPU workloads, while staying silent on 1 Hz idle ticks.
        if (&iceland_gpu_activity_notify) {
            if (active && smoothBusy >= 25u) {
                iceland_gpu_activity_notify(smoothBusy);
            } else if (uiBurstActive && active) {
                iceland_gpu_activity_notify(35u);
            }
        }
        // SM8850P tablet-friendly GPU + battery thermal control (checked every 500 ms):
        //   gpuT >= 96C / cpuT >= 98C / battT >= 44.5C: step down toward L11 (578 MHz)
        //   gpuT >= 88C / battT >= 42.5C: converge smoothly to L14 (826 MHz)
        //   gpuT >= 82C / battT >= 40.5C: converge smoothly to L16 (967 MHz sustained gaming sweet spot)
        //   gpuT <= 78C && cpuT < 85C && battT < 39.5C: climb +1 back up to L18 (1200 MHz)
        {
            uint64_t thNs = 0;
            absolutetime_to_nanoseconds(t - lastThermalT, &thNs);
            if (thNs >= 500ull * NSEC_PER_MSEC) {
                lastThermalT = t;
                const int32_t cpuT = (&iceland_soc_max_temp_deci) ? iceland_soc_max_temp_deci() : 0;
                const int32_t battT = (&iceland_battery_temp_deci) ? iceland_battery_temp_deci() : 250;
                const int32_t gpuT = readGpuTempDeci();
                lastSocT = cpuT;
                lastBattT = battT;
                const int32_t effGpuT = (gpuT > -1000) ? gpuT : cpuT;
                lastGpuT = effGpuT;
                if (effGpuT > -1000) __atomic_store_n(&gGpuLiveTempDeci, effGpuT, __ATOMIC_RELEASE);
                if (effGpuT >= 960 || cpuT >= 980 || battT >= 445) {
                    thermalTop = (thermalTop > emergFloor + 2u) ? (thermalTop - 2u) : emergFloor;
                } else if (effGpuT >= 880 || battT >= 425) {
                    if (thermalTop > warmFloor) --thermalTop;
                    else if (thermalTop < warmFloor) ++thermalTop;
                } else if (effGpuT >= 820 || battT >= 405) {
                    if (thermalTop > thermalFloor) --thermalTop;
                    else if (thermalTop < thermalFloor) ++thermalTop;
                } else if (effGpuT <= 780 && cpuT < 850 && battT < 395 && thermalTop < topMax) {
                    ++thermalTop;
                } else if (thermalTop < warmFloor) {
                    ++thermalTop;
                }
            }
        }
        const bool lpmOn = (&iceland_pm_lpm != nullptr) &&
                           (__atomic_load_n(&iceland_pm_lpm, __ATOMIC_RELAXED) != 0u);
        uint32_t top = (thermalTop < topMax) ? thermalTop : topMax;
        if (lpmOn && uiFloorLvl < top) top = uiFloorLvl;
        const bool inputActive = (t < __atomic_load_n(&gGpuInputBoostUntil, __ATOMIC_ACQUIRE));
        const bool uiActive = inputActive || uiBurstActive;
        uint32_t floor = minLevel;
        const uint32_t activeUiLvl = lpmOn ? uiFloorLvl : uiDragFloorLvl;
        if (uiActive && activeUiLvl > floor) floor = activeUiLvl;
        else if (t < wakeUntil && standbyLvl > floor) floor = standbyLvl;
        if (floor > top) floor = top;
        const uint64_t curHz = uint64_t(ihf_gpu_levels[cur].khz) * 1000;
        const uint64_t need = busyNs * curHz * 2 / ns;
        runNs = busyPct >= 45u ? runNs + ns : 0;
        uint32_t want = cur;
        if (busyPct >= 60u || runNs >= 16ull * NSEC_PER_MSEC) {
            want = top;
        } else {
            const uint32_t up = gpuDcvsLevelFor(need * 120 / 100, top);
            if (up > cur) want = up;
            else if (active) {
                if (cur > minLevel && need * 10 <= uint64_t(ihf_gpu_levels[cur - 1].khz) * 1000 * 8) {
                    if (++down >= 6 + hold) want = cur - 1;
                } else down = 0;
            } else {
                uint64_t idleNs = 0;
                absolutetime_to_nanoseconds(t - idleSince, &idleNs);
                if (idleNs >= 140ull * NSEC_PER_MSEC && cur > minLevel) {
                    want = minLevel;
                } else if (idleNs >= 50ull * NSEC_PER_MSEC && cur > standbyLvl) {
                    want = standbyLvl;
                }
            }
        }
        if (active) idleSince = t;
        if (want < floor) want = floor;
        if (want > top) want = top;
        const bool bootBwExpired = !bootBwDone && (t >= __atomic_load_n(&gDcvsBootEndTicks, __ATOMIC_ACQUIRE));
        uint32_t minBw = 3u;
        if (lastGpuT < 960 && lastBattT < 445) {
            if (!lpmOn && (uiActive || smoothBusy >= 30u || cur >= 15u)) minBw = 11u; // 20.8 GB/s full LPDDR5X for 120Hz Liquid Glass SYSMEM drag & 3D
            else if (uiActive || (lpmOn && smoothBusy >= 35u)) minBw = 9u; // 16.5 GB/s LPM cap
        }
        if (want != cur || bootBwExpired || minBw != prevMinBw) {
            if (gpuDcvsVote(want, minBw)) {
                hold = want > cur ? 1 : 0;
                cur = want;
                gDcvsLevel = cur;
                gDcvsChanges++;
                __atomic_store_n(&gGpuLiveMHz, ihf_gpu_levels[cur].khz / 1000u, __ATOMIC_RELEASE);
                __atomic_store_n(&gGpuLivePerfLvl, cur, __ATOMIC_RELEASE);
                prevMinBw = minBw;
                if (bootBwExpired) bootBwDone = true;
            }
            down = 0;
        }
        if (active) {
            uint64_t logNs = 0;
            absolutetime_to_nanoseconds(t - lastLogT, &logNs);
            if (logNs >= 30ull * NSEC_PER_SEC) {
                lastLogT = t;
                uint32_t curBw = (cur < IHF_GPU_LEVELS) ? ihf_gpu_levels[cur].bw : 11u;
                if (curBw < minBw) curBw = minBw;
                if (curBw < 3u) curBw = 3u;
                IOLog("[iceland-gpu] live L%u(%uMHz) bw=%u busy=%u%% cap=L%u(%uMHz) g=%d.%dC c=%d.%dC b=%d.%dC\n",
                      cur, ihf_gpu_levels[cur].khz / 1000, curBw, smoothBusy,
                      top, ihf_gpu_levels[top].khz / 1000,
                      lastGpuT / 10, (lastGpuT < 0 ? -lastGpuT : lastGpuT) % 10,
                      lastSocT / 10, (lastSocT < 0 ? -lastSocT : lastSocT) % 10,
                      lastBattT / 10, (lastBattT < 0 ? -lastBattT : lastBattT) % 10);
            }
        }
        isIdleFloor = (!active && cur == minLevel && !uiActive && t >= wakeUntil);
    }
}
static void gpuDcvsStart() {
    unsigned on = 0;
    if (!PE_parse_boot_argn("iceland-gpu-dcvs", &on, sizeof on) || on != 1) return;
    thread_t thread = nullptr;
    if (kernel_thread_start(gpuDcvsThread, nullptr, &thread) == KERN_SUCCESS) thread_deallocate(thread);
}

extern "C" {
vm_offset_t ml_io_map_unmappable(vm_offset_t phys_addr, vm_size_t size, unsigned int flags);
void ml_io_unmap(vm_offset_t addr, vm_size_t size);
}

static bool dramReadPage(uint64_t pa, uint32_t *out) {
    const vm_offset_t page = ml_io_map_unmappable(static_cast<vm_offset_t>(pa), 0x1000, 0x7 /* VM_WIMG_IO */);
    if (!page) return false;
    const volatile uint32_t *p = reinterpret_cast<const volatile uint32_t *>(page);
    for (unsigned i = 0; i < 1024; ++i) out[i] = p[i];
    ml_io_unmap(page, 0x1000);
    return true;
}

static bool gpuCopyPage(uint64_t src, uint64_t dst) {
    uint32_t words[8] = {};
    if (AdrenoPM4Type7(0x75, 5, &words[0]) != AdrenoPM4Success ||
        AdrenoPM4Type7(0x12, 0, &words[6]) != AdrenoPM4Success) return false;
    words[1] = 1024;
    words[2] = uint32_t(src); words[3] = uint32_t(src >> 32);
    words[4] = uint32_t(dst); words[5] = uint32_t(dst >> 32);
    int waitRes = 0;
    return ringFence(words, 7, waitRes, nullptr);
}

static void icelandCoherenceProbe(NativeAdrenoVm *vm) {
    unsigned wanted = 1;
    PE_parse_boot_argn("gpu-coherent", &wanted, sizeof wanted);
    if (!wanted || !vm) {
        native_adreno_io_coherent = 0;
        native_adreno_owned_coherent = 0;
        IOLog("iceland-gpu: IO-coherence skipped (gpu-coherent=%u)\n", wanted);
        return;
    }
    constexpr uint64_t kIova = 0x18000000ULL;
    constexpr size_t kBytes = 4 * 4096;
    uint8_t *buf = static_cast<uint8_t *>(IOMallocAligned(kBytes, 4096));
    NativeAdrenoMemory mem;
    uint64_t handle = 0;
    IOReturn st = buf ? mem.importTask(kernel_task, uint64_t(uintptr_t(buf)), kBytes, 40, kBytes) : kIOReturnNoMemory;
    if (!st) st = vm->map(&mem, 0, kIova, 3, 1, 3, &handle);
    uint64_t phys[4] = {};
    for (size_t j = 0; !st && j < mem.spanCount(); ++j)
        for (size_t at = 0; at < mem.spans()[j].bytes; at += 4096)
            phys[(mem.spans()[j].offset + at) / 4096] = mem.spans()[j].physical + at;
    static uint32_t words[1024];
    unsigned dirtyLines = 0, readNew = 0, readOld = 0, writeCpu = 0, writeDram = 0, attempts = 0;
    bool pass = false;
    if (!st && phys[0] && phys[1] && phys[2] && phys[3]) {
        volatile uint32_t *S = reinterpret_cast<volatile uint32_t *>(buf);
        volatile uint32_t *D = S + 1024, *R = S + 2048, *T = S + 3072;
        bool dirty = false;
        for (unsigned a = 0; a < 8 && !st && !dirty; ++a) {
            attempts = a + 1;
            for (unsigned i = 0; i < 1024; ++i) { S[i] = 0x11110000u | i; D[i] = 0; R[i] = 0x33330000u | i; T[i] = 0x44440000u | i; }
            st = NativeAdrenoMaintainOwnedPages(buf, kBytes, NativeAdrenoCleanInvalidate);
            for (unsigned i = 0; i < 1024; ++i) S[i] = 0x22220000u | i;
            __asm__ volatile("dsb sy" ::: "memory");
            dirtyLines = 0;
            if (!st && dramReadPage(phys[0], words))
                for (unsigned i = 0; i < 1024; i += 16) dirtyLines += (words[i] == (0x11110000u | i));
            dirty = (dirtyLines >= 48);
        }
        bool readOk = false;
        if (!st && gpuCopyPage(kIova, kIova + 4096) && dramReadPage(phys[1], words)) {
            for (unsigned i = 0; i < 1024; ++i) {
                readNew += (words[i] == (0x22220000u | i));
                readOld += (words[i] == (0x11110000u | i));
            }
            readOk = (readNew == 1024);
        }
        if (!st && readOk) {
            st = NativeAdrenoMaintainOwnedPages(const_cast<uint32_t *>(T), 4096, NativeAdrenoClean);
            uint32_t touch = 0;
            for (unsigned i = 0; i < 1024; ++i) touch += T[i];
            (void)touch;
            __asm__ volatile("dsb sy" ::: "memory");
            if (!st && gpuCopyPage(kIova + 8192, kIova + 12288)) {
                for (unsigned i = 0; i < 1024; ++i) writeCpu += (T[i] == (0x33330000u | i));
                if (dramReadPage(phys[3], words))
                    for (unsigned i = 0; i < 1024; ++i) writeDram += (words[i] == (0x33330000u | i));
            }
        }
        pass = (!st && readNew == 1024 && writeCpu == 1024 && writeDram == 1024);
    }
    if (handle) (void)vm->unmap(handle);
    if (buf) (void)NativeAdrenoMaintainOwnedPages(buf, kBytes, NativeAdrenoCleanInvalidate);
    (void)mem.release();
    if (buf) IOFreeAligned(buf, kBytes);

    native_adreno_io_coherent = pass ? 1u : 0u;
    unsigned ownedWanted = 1;
    PE_parse_boot_argn("gpu-owned-coherent", &ownedWanted, sizeof ownedWanted);
    native_adreno_owned_coherent = (pass && ownedWanted) ? 1u : 0u;
    IOLog("iceland-gpu: IO-coherence d=%u/64(a%u) r=%u/%u w=%u/%u st=0x%x -> io=%u owned=%u\n",
          dirtyLines, attempts, readNew, readOld, writeCpu, writeDram, uint32_t(st),
          uint32_t(native_adreno_io_coherent), uint32_t(native_adreno_owned_coherent));
}

void run10(unsigned mode) {
    Mode10 &m = gM10;
    native_adreno_vm_now_us = vmClockNow;
    unsigned pool = 1024;
    PE_parse_boot_argn("iceland-gpu-pool", &pool, sizeof pool);
    native_adreno_pool_mib = pool;
    if (!cpPrepare()) return;
    m.ran = 1;
    const Mode8 &p = gM8;

    m.ring_attach = gRing.attach(&gRingIo, &gRingCache, const_cast<uint32_t *>(gGpuCpu[1]), p.buf[1].bytes, p.buf[1].iova,
                                 const_cast<uint32_t *>(gGpuCpu[2]), p.buf[2].bytes, p.buf[2].iova);
    if (m.ring_attach) return;
    m.step = 1;
    gpuWr64(A840_CP_SQE_INSTR_BASE, p.buf[0].iova);
    gpuWr64(A840_CP_AQE_INSTR_BASE_0, p.buf[11].iova);
    gpuWr64(A840_CP_RB_RPTR_ADDR_BV, p.buf[2].iova + 8);
    gpuWr(A840_CP_SQE_CNTL, 1);

    const NativeAdrenoCpInitConfig config{p.buf[0].iova, p.buf[3].iova, 1};
    m.cp_init = gCpInit.run(&gRingIo, &gRing, &config, &m.init_fence);
    if (m.cp_init) return;
    m.init_wait = gRing.wait(m.init_fence, &gClock, 200000, &m.init_seen);
    if (m.init_wait) return;
    m.step = 2;

    volatile uint32_t *scratch = gGpuCpu[4];
    scratch[0] = 0;
    __asm__ volatile("dsb sy" ::: "memory");
    uint32_t write[4] = {};
    if (AdrenoPM4Type7(kPm4MemWrite, 3, &write[0]) != AdrenoPM4Success) return;
    write[1] = uint32_t(p.buf[4].iova); write[2] = uint32_t(p.buf[4].iova >> 32); write[3] = kScratchMagic;
    if (!ringFence(write, 4, m.write_wait, &m.write_seen)) return;
    m.scratch = scratch[0];
    if (m.scratch != kScratchMagic) return;
    m.step = 3;

    if (!zapLoad()) return;
    uint32_t secure[2] = {};
    if (AdrenoPM4Type7(kPm4SetSecureMode, 1, &secure[0]) != AdrenoPM4Success) return;
    if (!ringFence(secure, 2, m.secure_wait, &m.secure_seen)) return;
    pipeWr(A840_PIPE_BR, A840_RB_GC_GMEM_PROTECT, A840_GMEM_PROTECT);
    aperture(A840_PIPE_NONE);
    // Enable Adreno 840 hardware clock gating (a8xx_set_hwcg(true)): automatically gates idle shader slices,
    // UCHE, SP, TPL1, RB and GMU clocks cycle-by-cycle with zero wakeup latency.
    {
        gwr(nullptr, IGM_WIN_GMU, IGM_GMU(0x23b09u), 0u);          // GPU_GMU_AO_GMU_CGC_MODE_CNTL
        gwr(nullptr, IGM_WIN_GMU, IGM_GMU(0x23b0au), 0x110111u);   // GPU_GMU_AO_GMU_CGC_DELAY_CNTL
        gwr(nullptr, IGM_WIN_GMU, IGM_GMU(0x23b0bu), 0x55555u);    // GPU_GMU_AO_GMU_CGC_HYST_CNTL
        gpuWr(0x0009au, 1u);                                       // A8XX_RBBM_CLOCK_CNTL_GLOBAL
        gpuWr(0x0009bu, 1u);                                       // A8XX_RBBM_CGC_GLOBAL_LOAD_CMD
        gpuWr(0x0009cu, 1u);                                       // A8XX_RBBM_CGC_P2S_TRIG_CMD
        bool hwcgOk = false;
        uint32_t p2s = 0;
        for (unsigned p = 0; p < 1000u; ++p) {
            p2s = gpuRd(0x0009fu);                                 // A8XX_RBBM_CGC_P2S_STATUS
            if (p2s & 1u) { hwcgOk = true; break; }
            IODelay(1);
        }
        if (hwcgOk) gpuWr(0x0009au, 0u);
        IOLog("iceland-gpu: Adreno 840 HWCG %s (p2s=0x%x)\n", hwcgOk ? "ON" : "TIMEOUT", p2s);
    }
    m.step = 4;

    if (gIrq.attach(&gRingIo)) return;
    uint32_t programmed = 0;
    m.irq_mask = gIrq.programMask(&programmed);
    if (m.irq_mask) return;
    m.irq_attach = armcpu_spi_attach(332, false, gpuIrq, nullptr, &m.irq_readback, &m.irq_router);
    gIrqAttached = m.irq_attach == kIOReturnSuccess;
    IOSleep(20);
    m.irq_before = gIrqCount;
    uint32_t nop = 0;
    if (AdrenoPM4Type7(0x10, 0, &nop) == AdrenoPM4Success) ringFence(&nop, 1, m.nop_wait, nullptr);
    IOSleep(20);
    m.irq_after = gIrqCount;
    m.irq_seen = gIrqSeen;
    m.step = 5;

    m.timer = gTimer.attach(&gTimerIo, NativeAdrenoTimeCp);
    if (m.timer) return;
    gTimer.read(&m.ticks0);
    IOSleep(10);
    gTimer.read(&m.ticks1);
    m.step = 6;

    NativeAdrenoVm *vm = NativeAdrenoGpuContextVm();
    icelandCoherenceProbe(vm);
    unsigned flushImports = 0;
    PE_parse_boot_argn("iceland-gpu-flushall", &flushImports, sizeof flushImports);
    native_adreno_flush_imports = flushImports ? 1 : 0;

    m.submit = vm ? gSubmit.attach(vm, &gRing) : kIOReturnNotReady;
    if (m.submit) return;
    m.step = 7;

    // Populate live A840 device info (slice-encoded chip_id + 48-bit client VA window).
    const unsigned slices = uint32_t(__builtin_popcount(gM7.slices & 0xffu));
    gDeviceInfo.chip_id = slices ? (0x44050a01u | (slices << 4)) : 0x44050a31u;
    m.input_bits = NativeAdrenoGpuContextInputBits();
    m.output_bits = p.ctx.output_bits ? p.ctx.output_bits : 36;
    gDeviceInfo.va_start = GpuClientVaStart;
    gDeviceInfo.va_size = (m.input_bits > 32 && m.input_bits <= 48)
        ? ((UINT64_C(1) << m.input_bits) - GpuClientVaStart)
        : 0x60000000ull;

    m.publish = native_adreno_publish(vm, &gSubmit, &gRing, &gClock, &gTimer, &gDeviceInfo, m.input_bits, m.output_bits);
    IOService *service = m.publish ? nullptr : native_adreno_published_service();
    if (!service) return;
    m.step = 8;

    m.rounds[0] = clientRound(service);
    m.rounds[1] = clientRound(service);
    m.opened = native_adreno_publish_stats(&m.closed);
    m.step = 9;
    if (m.rounds[0] == 4 && m.rounds[1] == 4) m.step = 10;

    m.status = gpuRd(A840_RBBM_STATUS);
    m.int0 = gpuRd(A840_RBBM_INT_0_STATUS);
    m.cp_int = gpuRd(A840_CP_INTERRUPT_STATUS_GLOBAL);
    const size_t b = gSmmu.va ? bank0() : 0;
    m.fsr = smmuRd(b ? b + 0x58 : 0);
    m.gfsr = gSmmu.va ? smmuRd(0x48) : 0xdead;
    if (mode == 11 && m.step >= 8) gpuDcvsStart();
}

void publishMetal() {
    Metal &m = gMetal;
    m.stage = 1;
    const OSSymbol *name = OSSymbol::withCString("IOAccelerator");
    const OSMetaClass *parent = name ? OSMetaClass::getMetaClassWithName(name) : nullptr;
    if (!parent) {
        m.kext = OSKextLoadKextWithIdentifier("com.apple.iokit.IOGraphicsFamily");
        parent = name ? OSMetaClass::getMetaClassWithName(name) : nullptr;
    } else {
        m.kext = 0;
    }
    OSSafeReleaseNULL(name);
    if (!parent || parent->getClassSize() != 136) {
        m.status = m.kext ? m.kext : kIOReturnNotFound;
        IOLog("iceland-gpu: publishMetal failed at stage 1 (kext=0x%x parent=%p size=%u)\n",
              unsigned(m.kext), parent, parent ? unsigned(parent->getClassSize()) : 0u);
        return;
    }
    m.stage = 2;
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) { m.status = kIOReturnNoResources; return; }
    native_adreno_accelerator_static_init();
    m.status = OSMetaClass::postModLoad(handle);
    if (m.status) {
        IOLog("iceland-gpu: publishMetal postModLoad failed 0x%x\n", unsigned(m.status));
        return;
    }
    if (native_adreno_accelerator_instance_size() != 136) { m.status = kIOReturnInvalid; return; }
    m.stage = 3;
    IOService *accelerator = native_adreno_accelerator_allocate();
    if (!accelerator) { m.status = kIOReturnNoMemory; return; }
    if (!accelerator->init()) { accelerator->release(); m.status = kIOReturnError; return; }
    accelerator->setProperty("MetalPluginName", "NativeAdrenoMetal");
    accelerator->setProperty("MetalPluginClassName", "NativeAdrenoMetalDevice");
    static char sandboxClients[768] =
        "WindowServer,loginwindow,Dock,Finder,SystemUIServer,iconservicesagent,"
        "ControlCenter,NotificationCenter,CoreServicesUIAgent,Spotlight,MTLCompilerService,"
        "WallpaperAgent,WallpaperImageEx,com.apple.WebKit";
    (void)PE_parse_boot_argn("iceland-gpu-clients", sandboxClients, sizeof sandboxClients);
    accelerator->setProperty("NativeSandboxGrantProcess", sandboxClients);
    static constexpr uint32_t kQualcommVendorId = 0x5143u;
    if (OSData *vid = OSData::withBytes(&kQualcommVendorId, sizeof kQualcommVendorId)) {
        accelerator->setProperty("vendor-id", vid);
        vid->release();
    }
    if (OSData *did = OSData::withBytes(&gDeviceInfo.chip_id, sizeof gDeviceInfo.chip_id)) {
        accelerator->setProperty("device-id", did);
        did->release();
    }
    m.stage = 4;
    if (!accelerator->attach(IOService::getPlatform())) {
        accelerator->release();
        m.status = kIOReturnNotAttached;
        return;
    }
    accelerator->registerService();
    m.registered = 1;
    m.stage = 5;
    IOLog("iceland-gpu: AGXAccelerator published (IOAccelerator, MetalPluginName=NativeAdrenoMetal, chip_id=0x%08x)\n",
          gDeviceInfo.chip_id);
}

void logSummary(const ig_result &r, unsigned have) {
    IOLog("iceland-gpu: mode=%u win=0x%x io=%d gcc=%s cc=%s cx=0x%08x smmu=%s(smr=%u,id2=0x%08x) clk=%u/%d scm=%lld\n",
          r.mode, have, r.io_error, ig_state_text(r.gcc), ig_state_text(r.cc), r.cx_hwctrl,
          ig_state_text(r.smmu), r.smr_valid, r.id2, gM4.clocks.step, gM4.clocks.failed, (long long)gM4.scm.a0);
    IOLog("iceland-gpu: cmddb st=%d found=0x%02x gmu_ctx=0x%x gmu st=%u ph=%u ver=0x%08x fw=0x%08x(%u) hfi=0x%08x(%u)\n",
          gM4.db.status, gM4.db.found, unsigned(gM5.ctx_status), unsigned(gM5.gmu.status), gM5.gmu.phase,
          gM5.gmu.version, gM5.gmu.fw_init, gM5.gmu.fw_polls, gM5.gmu.hfi_status, gM5.gmu.hfi_polls);
    IOLog("iceland-gpu: hfi step=%u oob=%d(%u) pwr=0x%08x->0x%08x gx_polls=%u rbbm=0x%08x perf=%u(%uMHz,bw=%u)\n",
          gM6.step, gM6.oob_ok, gM6.oob_polls, gM6.pwr_before, gM6.pwr_after, gM6.gx_polls, gM6.rbbm,
          gM6.t.perf_index,
          (gM6.t.perf_index < IHF_GPU_LEVELS ? ihf_gpu_levels[gM6.t.perf_index].khz / 1000u : 0u),
          gM6.t.bw_index);
    IOLog("iceland-gpu: hw wr=%u io=%u rb=%u/%u bad=%05x=%08x/%08x slices=0x%08x fuse=0x%08x/0x%08x\n",
          gM7.writes, gM7.io_errors, gM7.matched, gM7.checked, gM7.bad_reg, gM7.bad_got, gM7.bad_want,
          gM7.slices, gM7.fuse_freq, gM7.fuse_value);
    IOLog("iceland-gpu: ctx st=0x%x step=%u actlr=0x%x->0x%x views=%u sqe_bad=%u aqe_bad=%u zap stage=%d init=%lld mem=%lld auth=%lld\n",
          unsigned(gM8.ctx_status), gM8.step, gM8.actlr, gM8.actlr_set, gM8.views, gM8.sqe_bad, gM8.aqe_bad,
          gM9.stage, (long long)gM9.init, (long long)gM9.mem, (long long)gM9.auth);
    IOLog("iceland-gpu: run s=%u ring=0x%x cp=0x%x/%d wr=%d(0x%08x) sec=%d irq=0x%x(%u->%u,seen=0x%08x) tmr=0x%x(%llu->%llu)\n",
          gM10.step, unsigned(gM10.ring_attach), unsigned(gM10.cp_init), gM10.init_wait,
          gM10.write_wait, gM10.scratch, gM10.secure_wait, unsigned(gM10.irq_attach),
          gM10.irq_before, gM10.irq_after, gM10.irq_seen, unsigned(gM10.timer),
          (unsigned long long)gM10.ticks0, (unsigned long long)gM10.ticks1);
    IOLog("iceland-gpu: pub=0x%x va=%ub/%ub chip=0x%08x rounds=%d/%d ok=%d/%d err=0x%x@%d open=%u/%u st=0x%08x int=0x%08x fsr=0x%x\n",
          unsigned(gM10.publish), gM10.input_bits, gM10.output_bits, gDeviceInfo.chip_id,
          gM10.rounds[0], gM10.rounds[1], gM10.round_ok, gM10.round_steps,
          unsigned(gM10.round_err), gM10.round_err_at, gM10.opened, gM10.closed,
          gM10.status, gM10.int0, gM10.fsr);
}

void gpuThread(void *argument, wait_result_t) {
    unsigned mode = static_cast<unsigned>(reinterpret_cast<uintptr_t>(argument)), delay = 0;
    if (PE_parse_boot_argn("iceland-gpu-delay", &delay, sizeof delay) && delay && delay <= 600) IOSleep(delay * 1000);
    unsigned have = mapWindows(gWindows, IG_WINDOWS);
    ig_io io = {nullptr, rd, wr, delayUs};
    static ig_result result;
    ig_run(&io, mode, have, &result);
    if (mode >= 4 && result.cc == IG_DONE && ig_gdsc_on(result.cx_hwctrl) && !result.io_error) {
        mode4(io, result, have);
        if (mode >= 5) mode5(result);
        if (mode >= 6) mode6();
        if (mode >= 7) mode7();
    }
    if (mode >= 10) run10(mode);
    logSummary(result, have);
    if (mode == 11) {
        unsigned metal = 0;
        if (PE_parse_boot_argn("gpu-metal", &metal, sizeof metal) && metal == 1 && gM10.step >= 8) {
            auto opdPuts = [](const char *s) { while (*s) opd2513_log_putc(*s++); };
            publishMetal();
            // Enable GMU AO GPU busy counter so we can report real GPU utilization % even when DCVS is off.
            gwr(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_AO_GPU_CX_BUSY_MASK), 0xff000000u);
            {
                uint32_t sel = 0;
                if (!grd(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_POWER_COUNTER_SELECT_XO0), &sel))
                    gwr(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_POWER_COUNTER_SELECT_XO0), (sel & ~0xffu) | (1u << 5));
                gwr(nullptr, IGM_WIN_GMU, IGM_GMU(IGM_POWER_COUNTER_ENABLE), 1);
            }
            uint64_t prevBusy = gpuDcvsBusyTicks();
            uint64_t prevT = mach_absolute_time();
            uint32_t prevSub = 0;
            for (unsigned tick = 1; tick <= 60; ++tick) {
                IOSleep(3000);
                const auto &d = native_adreno_metal_diag;
                uint32_t sub = 0, ret = 0;
                (void)native_adreno_fences(&sub, &ret);
                const uint64_t nowBusy = gpuDcvsBusyTicks();
                const uint64_t nowT = mach_absolute_time();
                uint64_t dtNs = 0;
                absolutetime_to_nanoseconds(nowT - prevT, &dtNs);
                const uint64_t busyNs = (nowBusy - prevBusy) * 625ULL / 12ULL;
                const unsigned busyPct = dtNs ? (unsigned)((busyNs * 100ULL) / dtNs) : 0u;
                const uint32_t dSub = sub - prevSub;
                prevBusy = nowBusy;
                prevT = nowT;
                prevSub = sub;
                const uint32_t curLvl = gDcvsLevel ? gDcvsLevel : gM6.t.perf_index;
                const uint32_t curMhz = curLvl < IHF_GPU_LEVELS ? (ihf_gpu_levels[curLvl].khz / 1000u) : 0u;
                char line[360];
                snprintf(line, sizeof line,
                         "[gpu] live t=%us mhz=%u(L%u,bw=%u) busy=%u%% sub=%u(+%u) ret=%u opens=%u ext=%u(sel=%u,st=0x%x) opener=%s irq=%u fat=0x%x\n",
                         tick * 3u, curMhz, curLvl, gM6.t.bw_index, busyPct > 100u ? 100u : busyPct,
                         sub, dSub, ret, d.opens,
                         d.ext_entries, d.ext_selector, d.ext_status,
                         d.opener[0], (unsigned)gIrqCount, (unsigned)gIrqFatalStatus);
                opdPuts(line);
                if (d.report[0] || d.report2[0]) {
                    snprintf(line, sizeof line, "[gpu] rep1='%s' rep2='%s'\n", d.report, d.report2);
                    opdPuts(line);
                }
                if (sub > ret) {
                    const uint32_t rbbm = gpuRd(A840_RBBM_STATUS);
                    const uint32_t int0 = gpuRd(A840_RBBM_INT_0_STATUS);
                    const uint32_t cpg  = gpuRd(A840_CP_INTERRUPT_STATUS_GLOBAL);
                    const uint32_t rptr = gpuRd(A840_CP_RB_RPTR);
                    const uint32_t wptr = gpuRd(A840_CP_RB_WPTR);
                    aperture(A840_PIPE_BR);
                    const uint32_t cpp  = gpuRd(A840_CP_INTERRUPT_STATUS_PIPE);
                    const uint32_t hwf  = gpuRd(A840_CP_HW_FAULT_STATUS_PIPE);
                    const uint32_t prot = gpuRd(A840_CP_PROTECT_STATUS_PIPE);
                    const uint32_t sqe  = gpuRd(A840_CP_SQE_STATUS_PIPE);
                    aperture(A840_PIPE_NONE);
                    const size_t b = gSmmu.va ? bank0() : 0;
                    const uint32_t fsr = b ? smmuRd(b + 0x58) : 0;
                    const uint32_t farLo = b ? smmuRd(b + 0x60) : 0;
                    const uint32_t farHi = b ? smmuRd(b + 0x64) : 0;
                    snprintf(line, sizeof line,
                             "[gpu] FAULT rbbm=0x%x int0=0x%x cpg=0x%x cpp=0x%x hwf=0x%x prot=0x%x sqe=0x%x rw=%x/%x fsr=0x%x far=0x%x%08x\n",
                             rbbm, int0, cpg, cpp, hwf, prot, sqe, rptr, wptr, fsr, farHi, farLo);
                    opdPuts(line);
                }
            }
        }
        return;
    }
    panic("iceland-gpu stage %u complete (run s=%u rounds=%d/%d)", mode, gM10.step, gM10.rounds[0], gM10.rounds[1]);
}
}  // namespace

extern "C" void iceland_gpu_sleep(bool entering) {
    if (!__atomic_load_n(&gGpuDcvsReady, __ATOMIC_ACQUIRE)) return;
    if (entering) {
        __atomic_store_n(&gGpuInputBoostUntil, 0ULL, __ATOMIC_RELEASE);
        __atomic_store_n(&gGpuSleepParked, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gGpuSleepLocked, 1u, __ATOMIC_RELEASE);
        __atomic_store_n(&gDcvsIdleSleep, 0u, __ATOMIC_RELEASE);
        thread_wakeup(event_t(&gDcvsWait));
        for (unsigned w = 0u; w < 80u && __atomic_load_n(&gGpuSleepParked, __ATOMIC_ACQUIRE) == 0u; w += 2u) {
            IOSleep(2);
        }
    } else {
        __atomic_store_n(&gGpuSleepLocked, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gGpuSleepParked, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gDcvsIdleSleep, 0u, __ATOMIC_RELEASE);
        thread_wakeup(event_t(&gDcvsWait));
        // Briefly allow DCVS thread to restore BW9 before backlight turns on.
        IOSleep(4);
    }
}

extern "C" void iceland_gpu_input_boost(uint32_t ms) {
    if (!ms || __atomic_load_n(&gGpuSleepLocked, __ATOMIC_ACQUIRE) != 0u) return;
    uint64_t ticks = 0;
    nanoseconds_to_absolutetime((uint64_t)ms * NSEC_PER_MSEC, &ticks);
    const uint64_t now = mach_absolute_time();
    const uint64_t until = now + ticks;
    const uint64_t prev = __atomic_load_n(&gGpuInputBoostUntil, __ATOMIC_RELAXED);
    if (until > prev) {
        __atomic_store_n(&gGpuInputBoostUntil, until, __ATOMIC_RELEASE);
        if (now >= prev && __atomic_exchange_n(&gDcvsIdleSleep, 0u, __ATOMIC_ACQ_REL)) {
            thread_wakeup(event_t(&gDcvsWait));
        }
    }
}

extern "C" void iceland_gpu_telemetry(uint32_t out[6]) {
    if (!out) return;
    out[0] = __atomic_load_n(&gGpuLiveMHz, __ATOMIC_ACQUIRE);
    out[1] = __atomic_load_n(&gGpuLiveMaxMHz, __ATOMIC_ACQUIRE);
    out[2] = __atomic_load_n(&gGpuLiveBusyPct, __ATOMIC_ACQUIRE);
    out[3] = (uint32_t)__atomic_load_n(&gGpuLiveTempDeci, __ATOMIC_ACQUIRE);
    out[4] = __atomic_load_n(&gGpuLivePerfLvl, __ATOMIC_ACQUIRE);
    out[5] = __atomic_load_n(&gGpuLiveBwLvl, __ATOMIC_ACQUIRE);
}

extern "C" void iceland_adreno840_irq_diag(uint32_t out[6]) {
    if (!out) return;
    out[0] = gIrqCount;
    out[1] = gIrqSeen;
    out[2] = gIrqFatalStatus;
    out[3] = gIrqFatalCp;
    out[4] = gIrqFatalProt;
    out[5] = gIrqMaskActive;
}

extern "C" void iceland_adreno840_probe(void) {
    unsigned mode = 0, metal = 0;
    const bool hasMode = PE_parse_boot_argn("iceland-gpu", &mode, sizeof mode);
    const bool hasMetal = PE_parse_boot_argn("gpu-metal", &metal, sizeof metal) && metal == 1;
    if (!hasMode && hasMetal) mode = 11;
    if (mode < 1 || mode > 11) return;
    IOLog("iceland-gpu: starting Adreno 840 bring-up (mode=%u, gpu-metal=%u)\n", mode, hasMetal ? 1u : 0u);
    thread_t thread = nullptr;
    if (kernel_thread_start(gpuThread, reinterpret_cast<void *>(static_cast<uintptr_t>(mode)), &thread) == KERN_SUCCESS)
        thread_deallocate(thread);
}
