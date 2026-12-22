// SPDX-License-Identifier: BSD-2-Clause-Patent
// OnePlus Pad 3 Pro (OPD2513 / SM8850P) DWC3 USB-C Direct controller behind Apple's AppleUSBXDCI & AppleUSBXHCI.
// Adapted cleanly from official upstream UniXNU-sheng/drivers/QcomDwc3/QcomDwc3.cpp for SM8850P (Gunyah EL2 safe).
#include "OriginalUsbXdciABI.h"
#include "OriginalUsbXhciABI.h"
#include "QcomUcsi.h"
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>

extern "C" {
boolean_t ml_set_interrupts_enabled(boolean_t enable);
int armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *);
int armcpu_spi_mask(uint32_t, bool);
int iceland_usb_power_get(void) __attribute__((weak_import));
int iceland_eusb2_repeater_mode(bool host) __attribute__((weak_import));
int iceland_wcd939x_ensure_usb(void) __attribute__((weak_import));
void iceland_battmgr_release_otg(void) __attribute__((weak_import));
void iceland_battmgr_notify_cable(bool connected, bool host_source, bool partner_dfp) __attribute__((weak_import));
int iceland_battmgr_otg_status(void) __attribute__((weak_import));
int iceland_battmgr_otg_boost_status(void) __attribute__((weak_import));
struct IcelandSuperVoocTelemetry {
    uint8_t  probed, master_ok, slave_ok, master_id, slave_id;
    uint8_t  master_r07, slave_r07, vooc_ctrl, vooc_int, active_mode;
    uint8_t  wcd_ok, wcd_en, wcd_sel0, hs_rx, hs_flag;
    int32_t  vbus_mv, vbat_mv, vac_mv, vout_mv, ibus_ma, slave_ibus_ma;
};
int iceland_supervooc_get_telemetry(IcelandSuperVoocTelemetry *out) __attribute__((weak_import));
void iceland_power_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
extern volatile uint32_t native_legacy_pm_stage, native_legacy_pm_calls, native_legacy_pm_callbacks, native_legacy_pm_ordinal;
extern volatile int native_legacy_pm_status;
volatile uint32_t native_usb_stats[54] = {};
bool iceland_usb_is_host(void);
bool iceland_usb_data_active(void);
bool iceland_usb_sourcing_vbus(void);
bool iceland_usb_partner_dfp(void);
uint32_t qcom_ucsi_maybe_data_host(uint8_t *out);
bool qcom_ucsi_dr_swap_pending(void);
extern volatile uint32_t iceland_dp_phy __attribute__((weak_import));
int iceland_usbh_ss_held(void);
void iceland_usb_release_qmp_for_dp(void);
}

namespace {
// SM8850P verified OPD2513 DT constants (dwc3@a600000, iommus=<apps_smmu 0x40 0>, hsphy@88e3000, ssphy@88e8000,
// tcsrcc@1fd5044 -> USB3_CLKREF_EN @ 0x1fd504c / USB2_CLKREF_EN @ 0x1fd505c, GCC_QUSB2PHY_PRIM_BCR @ 0x112000,
// GCC_USB3_PHY_GDSC @ 0x150018, GPIO 60, SPI IRQ 0x85).
constexpr uint64_t kCore        = 0x0a600000ULL;
constexpr uint64_t kAppleWindow = kCore + 0xc000ULL;
constexpr uint64_t kQscratch    = kCore + 0xf8800ULL;
constexpr uint64_t kGcc         = 0x00100000ULL;
constexpr uint64_t kTcsrPage    = 0x01fd5000ULL;  // TCSR_USB3_CLKREF_EN @ +0x4c, TCSR_USB2_CLKREF_EN @ +0x5c
constexpr uint64_t kHsPhy       = 0x088e3000ULL;  // qcom,usb-m31-eusb2-phy (hsphy@88e3000)
constexpr uint64_t kQmpPhy      = 0x088e8000ULL;  // qcom,sm8750/kaanapali QMP USB3/DP combo PHY v8 (ssphy@88e8000)
constexpr uint64_t kTlmm        = 0x0f100000ULL;
constexpr uint64_t kSmmu        = 0x15000000ULL;
constexpr uint64_t kSmmuSize    = 0x00100000ULL;  // SM8850P: 128 pages + 81 banks = 0xd1000
constexpr uint32_t kIrq         = 133u + 32u;     // GIC SPI 0x85 (133) -> INTID 165
constexpr uint32_t kOrientGpio  = 60u;
constexpr uint32_t kSid         = 0x40u;          // live.dts:26643 iommus = <0x6a 0x40 0x00>
constexpr uint32_t kGccQusb2Bcr = 0x12000u;       // gcc-kaanapali.c GCC_QUSB2PHY_PRIM_BCR

struct Region { IOMemoryMap *map = nullptr; volatile uint32_t *va = nullptr; };
Region gGcc, gTcsr, gHsPhy, gQmpPhy, gScratch, gGlobals, gXhciRegs, gSmmu;
IOBufferMemoryDescriptor *gSmmuTable = nullptr;
unsigned gSmmuBank = 0, gSmmuPages = 0;
QcomUcsi gUcsi = {};
bool gSuperSpeed = false;
bool gQmpPhyUp = false;
uint32_t gDetectedFsel = 0x60u; // Default 38.4 MHz (FSEL=6); auto-detected from ABL hsphy+0x54 at bring-up
bool gDrSwapOpt = false;
volatile uint32_t gWantDataHost = 0;
uint32_t gDrSwapConnGen = 0xffffffffu;
uint32_t gDrSwapRetries = 0;
uint64_t gDrSwapDueMs = 0;
uint32_t gUcsiFailRetries = 0;
bool gQmpGdscWasCollapsed = false;

inline uint32_t ld32(volatile uint32_t *a) {
    uint32_t v;
    __asm__ volatile("ldr %w0, [%1]" : "=r"(v) : "r"(a) : "memory");
    return v;
}
inline void st32(volatile uint32_t *a, uint32_t v) {
    __asm__ volatile("str %w0, [%1]" : : "r"(v), "r"(a) : "memory");
}

uint64_t usbNowMs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ULL;
}

void stage(int v) { native_usb_stats[0] = (uint32_t)v; }
inline void barrier() { __asm__ volatile("dsb sy" ::: "memory"); }

bool mapRegion(Region &r, uint64_t pa, uint64_t bytes) {
    IODeviceMemory *d = IODeviceMemory::withRange(pa, bytes);
    r.map = d ? d->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    OSSafeReleaseNULL(d);
    r.va = r.map ? reinterpret_cast<volatile uint32_t *>(r.map->getVirtualAddress()) : nullptr;
    return r.va != nullptr;
}

void vbusOverride(bool on) {
    if (!gScratch.va) return;
    volatile uint32_t *ss = gScratch.va + 0x30 / 4;
    volatile uint32_t *hs = gScratch.va + 0x10 / 4;
    const uint32_t ssBits = 1u << 24;
    const uint32_t hsBits = (1u << 20) | (1u << 28);
    if (on) { *ss = *ss | ssBits; *hs = *hs | hsBits; }
    else    { *ss = *ss & ~ssBits; *hs = *hs & ~hsBits; }
    barrier();
    native_usb_stats[10] = *hs;
}

void selectPipeClock(bool utmi) {
    if (!gScratch.va) return;
    volatile uint32_t *cfg = gScratch.va + 0x8 / 4;
    st32(cfg, ld32(cfg) | (1u << 8)); barrier(); IOSleep(1);
    if (utmi) st32(cfg, ld32(cfg) | 1u | (1u << 3));
    else      st32(cfg, ld32(cfg) & ~(1u | (1u << 3)));
    barrier(); IOSleep(1);
    st32(cfg, ld32(cfg) & ~(1u << 8)); barrier();
}

void selectUtmiClock() { selectPipeClock(true); }

bool waitBits(volatile uint32_t *reg, uint32_t mask, uint32_t want, unsigned limitUs, unsigned stepUs) {
    for (unsigned t = 0; t <= limitUs; t += stepUs) {
        if ((ld32(reg) & mask) == want) return true;
        IODelay(stepUs);
    }
    return (ld32(reg) & mask) == want;
}

bool readOrientation() {
    Region tlmm = {};
    if (!mapRegion(tlmm, kTlmm + (uint64_t)kOrientGpio * 0x1000ULL, 0x1000)) return false;
    bool rev = (ld32(tlmm.va + 1) & 1u) != 0;
    tlmm.map->release();
    native_usb_stats[34] = rev ? 1u : 0u;
    return rev;
}

// Reset and initialize OPD2513 SM8850P M31 eUSB2 PHY (hsphy@88e3000) + PMIH0108 repeater.
// Exact sequence verified from SM8850P phy-qcom-m31-eusb2.c + live.dts + tcsrcc-kaanapali.c + gcc-kaanapali.c.
void m31Eusb2PhyInit(bool host) {
    if (&iceland_usb_power_get) (void)iceland_usb_power_get();
    if (&iceland_eusb2_repeater_mode) (void)iceland_eusb2_repeater_mode(host);

    uint32_t tcsr5c = 0;
    if (gTcsr.va) {
        volatile uint32_t *usb2Ref = gTcsr.va + 0x5cu / 4u;
        if (!(ld32(usb2Ref) & 1u)) {
            st32(usb2Ref, ld32(usb2Ref) | 1u);
            barrier();
        }
        tcsr5c = ld32(usb2Ref);
    }
    IOSleep(2); // msm_m31_eusb2_phy_clocks settles 1500..2000 us

    if (!gHsPhy.va || !gGcc.va) {
        iceland_power_log("iceland-usb: m31-phy skipped (unmapped)\n");
        return;
    }

    const uint32_t orig54 = ld32(gHsPhy.va + 0x54u / 4u);
    const uint32_t origFsel = orig54 & 0x70u;
    if (origFsel == 0x40u || origFsel == 0x60u) gDetectedFsel = origFsel;
    const uint32_t fsel = gDetectedFsel;

    // Pulse GCC_QUSB2PHY_PRIM_BCR (0x12000): assert >= 100 us, then deassert.
    volatile uint32_t *bcr = gGcc.va + kGccQusb2Bcr / 4u;
    st32(bcr, ld32(bcr) | 1u);
    barrier();
    IODelay(150);
    st32(bcr, ld32(bcr) & ~1u);
    barrier();
    IODelay(50);

    struct PhyWrite { uint32_t off, mask, val; };
    unsigned mismatches = 0;
    auto applyTbl = [&](const PhyWrite *tbl, unsigned count) {
        for (unsigned i = 0; i < count; ++i) {
            volatile uint32_t *r = gHsPhy.va + tbl[i].off / 4u;
            const uint32_t next = (ld32(r) & ~tbl[i].mask) | (tbl[i].val & tbl[i].mask);
            st32(r, next);
            barrier();
            if ((ld32(r) & tbl[i].mask) != (tbl[i].val & tbl[i].mask)) ++mismatches;
        }
    };

    // SM8850P M31 eUSB2 PHY init table 1 (setup + POR asserted)
    static const PhyWrite kTbl1[] = {
        { 0x094u, 0x02u, 0x02u },
        { 0x050u, 0x02u, 0x02u },
        { 0x054u, 0x01u, 0x01u },
        { 0x154u, 0x01u, 0x00u },
        { 0x0b8u, 0x01u, 0x01u },
        { 0x1a8u, 0x80u, 0x80u },
    };
    applyTbl(kTbl1, sizeof(kTbl1) / sizeof(kTbl1[0]));

    // Reference clock FSEL (0x40 = 19.2 MHz, 0x60 = 38.4 MHz)
    const PhyWrite kFsel[] = { { 0x054u, 0x70u, fsel } };
    applyTbl(kFsel, 1u);

    // SM8850P M31 eUSB2 PHY tuning overrides
    static const PhyWrite kTbl2[] = {
        { 0x16cu, 0x0cu, 0x00u },
        { 0x17cu, 0x0fu, 0x07u },
        { 0x168u, 0x07u, 0x00u },
        { 0x15cu, 0x03u, 0x00u },
    };
    applyTbl(kTbl2, sizeof(kTbl2) / sizeof(kTbl2[0]));

    // Release SIDDQ, enable XCFGI_199_192 HS_DISCONNECT_EN_TX (0x1bc bit 4), then release POR.
    static const PhyWrite kResetTbl[] = {
        { 0x064u, 0x08u, 0x08u },
        { 0x064u, 0x04u, 0x04u },
        { 0x03cu, 0x01u, 0x01u },
        { 0x054u, 0x02u, 0x02u },
        { 0x054u, 0x04u, 0x00u },
        { 0x1bcu, 0x10u, 0x10u },
        { 0x050u, 0x02u, 0x00u },
        { 0x064u, 0x08u, 0x00u },
        { 0x094u, 0x02u, 0x00u },
    };
    applyTbl(kResetTbl, sizeof(kResetTbl) / sizeof(kResetTbl[0]));
    IOSleep(2);

    const uint32_t post54 = ld32(gHsPhy.va + 0x54u / 4u);
    const uint32_t post94 = ld32(gHsPhy.va + 0x94u / 4u);
    const uint32_t post1bc = ld32(gHsPhy.va + 0x1bcu / 4u);
    iceland_power_log("iceland-usb: m31-phy host=%d tcsr5c=0x%x orig54=0x%x fsel=0x%x post54=0x%x post94=0x%x 1bc=0x%x mm=%u\n",
                      host ? 1 : 0, tcsr5c, orig54, fsel, post54, post94, post1bc, mismatches);
}

// SM8850P (kaanapali / sm8750 v8 layout) QMP USB3/DP combo PHY @ 0x088e8000 (USB 3.0 5 Gbps Host).
// Verified register tables from mainline Linux phy-qcom-qmp-combo.c (sm8750_usb3_*_tbl) & gcc-kaanapali.c.
void qmpUsb3PhyDown() {
    if (!gQmpPhy.va || !gGcc.va) { gQmpPhyUp = false; return; }
    volatile uint8_t *q = reinterpret_cast<volatile uint8_t *>(gQmpPhy.va);
    auto qbits = [&](uint32_t off, uint32_t clr, uint32_t set) {
        volatile uint32_t *r = reinterpret_cast<volatile uint32_t *>(q + off);
        st32(r, (ld32(r) & ~clr) | set);
        (void)ld32(r);
    };
    if (gQmpPhyUp) {
        qbits(0x1e00u + 0x00u, 0u, 1u); // PCS SW_RESET
        qbits(0x1e00u + 0x44u, 3u, 0u); // SERDES_START | PCS_START off
        qbits(0x1e00u + 0x40u, 1u, 0u); // PCS power down
    }
    st32(gGcc.va + 0x50000u / 4u, ld32(gGcc.va + 0x50000u / 4u) | 1u); // phy BCR
    st32(gGcc.va + 0x50008u / 4u, ld32(gGcc.va + 0x50008u / 4u) | 1u); // common BCR
    barrier();
    st32(gGcc.va + 0x39070u / 4u, ld32(gGcc.va + 0x39070u / 4u) & ~1u); // G_PIPE
    st32(gGcc.va + 0x3906cu / 4u, ld32(gGcc.va + 0x3906cu / 4u) & ~1u); // G_COM_AUX
    if (gTcsr.va) st32(gTcsr.va + 0x4cu / 4u, ld32(gTcsr.va + 0x4cu / 4u) & ~1u); // TCSR USB3 CLKREF
    st32(gGcc.va + 0x39068u / 4u, ld32(gGcc.va + 0x39068u / 4u) & ~1u); // G_AUX
    barrier();
    if (gQmpGdscWasCollapsed) {
        st32(gGcc.va + 0x50018u / 4u, ld32(gGcc.va + 0x50018u / 4u) | 1u);
        barrier();
    }
    gQmpPhyUp = false;
}

bool qmpUsb3PhyUp() {
    if (!gQmpPhy.va || !gGcc.va || !gTcsr.va) return false;
    if (&iceland_dp_phy && iceland_dp_phy) {
        iceland_power_log("iceland-usb: qmp-phy deferred to DisplayPort (USB2 host active)\n");
        return false;
    }
    volatile uint8_t *q = reinterpret_cast<volatile uint8_t *>(gQmpPhy.va);
    auto qrd = [&](uint32_t off) -> uint32_t { return ld32(reinterpret_cast<volatile uint32_t *>(q + off)); };
    auto qwr = [&](uint32_t off, uint32_t val) { st32(reinterpret_cast<volatile uint32_t *>(q + off), val); };
    auto qbits = [&](uint32_t off, uint32_t clr, uint32_t set) {
        volatile uint32_t *r = reinterpret_cast<volatile uint32_t *>(q + off);
        st32(r, (ld32(r) & ~clr) | set);
        (void)ld32(r);
    };
    auto qtbl = [&](uint32_t base, const uint16_t (*t)[2], unsigned n) -> unsigned {
        unsigned bad = 0;
        for (unsigned i = 0; i < n; ++i) {
            qwr(base + t[i][0], t[i][1]);
            if ((qrd(base + t[i][0]) & 0xffu) != t[i][1]) ++bad;
        }
        return bad;
    };
    auto branchOn = [&](uint32_t off, bool halt) -> bool {
        volatile uint32_t *r = gGcc.va + off / 4u;
        st32(r, ld32(r) | 1u);
        barrier();
        return !halt || waitBits(r, 1u << 31, 0u, 10000u, 10u);
    };

    const bool rev = readOrientation();
    volatile uint32_t *pipeMux = gGcc.va + 0x39074u / 4u;
    if (ld32(pipeMux) & 3u) {
        st32(pipeMux, ld32(pipeMux) & ~3u); // PIPE clock from QMP PHY
        barrier();
        if (ld32(pipeMux) & 3u) return false;
    }

    volatile uint32_t *gdscr = gGcc.va + 0x50018u / 4u;
    volatile uint32_t *cfgGdscr = gGcc.va + 0x5001cu / 4u;
    const uint32_t gv = ld32(gdscr);
    gQmpGdscWasCollapsed = (gv & 1u) != 0u;
    if ((gv & 1u) || !(gv & (1u << 31))) {
        st32(gdscr, gv & ~1u);
        barrier();
        if (!waitBits(cfgGdscr, 1u << 16, 1u << 16, 5000u, 10u) &&
            !waitBits(gdscr, 1u << 31, 1u << 31, 1000u, 10u)) {
            iceland_power_log("iceland-usb: qmp-phy GDSC power-up failed (0x%x/0x%x)\n", ld32(gdscr), ld32(cfgGdscr));
            return false;
        }
    }

    volatile uint32_t *phyBcr = gGcc.va + 0x50000u / 4u;
    volatile uint32_t *comBcr = gGcc.va + 0x50008u / 4u;
    st32(phyBcr, ld32(phyBcr) | 1u);
    st32(comBcr, ld32(comBcr) | 1u);
    barrier(); IODelay(20);
    st32(phyBcr, ld32(phyBcr) & ~1u);
    st32(comBcr, ld32(comBcr) & ~1u);
    barrier(); IODelay(20);

    bool clksOk = branchOn(0x39068u, true);
    st32(gTcsr.va + 0x4cu / 4u, ld32(gTcsr.va + 0x4cu / 4u) | 1u);
    barrier(); IODelay(10);
    clksOk = branchOn(0x3906cu, true) && clksOk;
    (void)branchOn(0x39070u, false);
    if (!clksOk) { qmpUsb3PhyDown(); return false; }

    // DP_COM common init (USB3-only mode, Type-C orientation from TLMM GPIO 60)
    qbits(0x0008u, 0u, 1u);               // PWRDN: SW_PWRDN = 1 (powered)
    qbits(0x001cu, 0u, 0x3fu);            // RSTOVRD: hold resets
    qwr(0x0010u, 2u | (rev ? 1u : 0u));   // TYPEC_CTRL: SW_PORTSELECT_MUX | rev
    qwr(0x0000u, 1u);                     // PHY_MODE_CTRL: USB3
    qbits(0x001cu, 0x0cu, 0u);            // release USB3 reset override
    qbits(0x000cu, 3u, 0u);               // SWI_CTRL
    qbits(0x0004u, 1u, 0u);               // SW_RESET clear
    qbits(0x1e00u + 0x40u, 0u, 1u);       // PCS power up

    static const uint16_t kSerdes[][2] = {
        { 0x000, 0xc0 }, { 0x004, 0x01 }, { 0x010, 0x02 }, { 0x014, 0x16 }, { 0x018, 0x36 }, { 0x01c, 0x04 }, { 0x020, 0x16 },
        { 0x024, 0x41 }, { 0x028, 0x41 }, { 0x02c, 0x00 }, { 0x030, 0x55 }, { 0x034, 0x75 }, { 0x038, 0x01 }, { 0x03c, 0x01 },
        { 0x048, 0x25 }, { 0x04c, 0x02 }, { 0x050, 0x5c }, { 0x054, 0x0f }, { 0x058, 0x5c }, { 0x05c, 0x0f }, { 0x060, 0xc0 },
        { 0x064, 0x01 }, { 0x070, 0x02 }, { 0x074, 0x16 }, { 0x078, 0x36 }, { 0x080, 0x08 }, { 0x084, 0x1a }, { 0x088, 0x41 },
        { 0x08c, 0x00 }, { 0x090, 0x55 }, { 0x094, 0x75 }, { 0x098, 0x01 }, { 0x0a8, 0x25 }, { 0x0ac, 0x02 }, { 0x0bc, 0x0a },
        { 0x0c0, 0x01 }, { 0x0cc, 0x62 }, { 0x0d0, 0x02 }, { 0x0e8, 0x0c }, { 0x110, 0x1a }, { 0x124, 0x14 }, { 0x140, 0x04 },
        { 0x170, 0x20 }, { 0x174, 0x16 }, { 0x1a4, 0xb6 }, { 0x1a8, 0x4a }, { 0x1ac, 0x36 }, { 0x1b4, 0x0c },
    };
    static const uint16_t kTx[][3] = {
        { 0x034, 0x00, 3 }, { 0x038, 0x00, 3 }, { 0x03c, 0x1f, 3 }, { 0x040, 0x09, 3 }, { 0x084, 0xf5, 3 }, { 0x08c, 0x11, 3 },
        { 0x090, 0x31, 3 }, { 0x094, 0x5f, 3 }, { 0x0a4, 0x12, 3 }, { 0x0e4, 0x21, 1 }, { 0x0e4, 0x05, 2 },
    };
    static const uint16_t kRx[][2] = {
        { 0x008, 0x0a }, { 0x014, 0x06 }, { 0x030, 0x2f }, { 0x034, 0x7f }, { 0x03c, 0xff }, { 0x040, 0x0f }, { 0x044, 0x99 },
        { 0x04c, 0x08 }, { 0x050, 0x08 }, { 0x054, 0x00 }, { 0x058, 0x0a }, { 0x060, 0x20 }, { 0x0d4, 0x54 }, { 0x0d8, 0x0f },
        { 0x0dc, 0x13 }, { 0x0ec, 0x0e }, { 0x0f0, 0x4a }, { 0x0f4, 0x0a }, { 0x0f8, 0x07 }, { 0x0fc, 0x00 }, { 0x110, 0x27 },
        { 0x118, 0x0c }, { 0x11c, 0x04 }, { 0x124, 0x0e }, { 0x15c, 0x3f }, { 0x160, 0xbf }, { 0x164, 0xff }, { 0x168, 0xdf },
        { 0x16c, 0xed }, { 0x170, 0x19 }, { 0x174, 0x09 }, { 0x178, 0x91 }, { 0x17c, 0xb7 }, { 0x180, 0xaa }, { 0x1a0, 0x04 },
        { 0x1a4, 0x38 }, { 0x1a8, 0x0c }, { 0x1b0, 0x10 }, { 0x1e4, 0x14 }, { 0x1f8, 0x08 },
    };
    static const uint16_t kPcs[][2] = {
        { 0x0c4, 0xc4 }, { 0x0c8, 0x89 }, { 0x0cc, 0x20 }, { 0x0d8, 0x13 }, { 0x0dc, 0x21 }, { 0x188, 0x55 }, { 0x190, 0xe7 },
        { 0x194, 0x03 }, { 0x1b0, 0x0a }, { 0x1c0, 0x88 }, { 0x1c4, 0x13 }, { 0x1d0, 0x0c }, { 0x1dc, 0x4b }, { 0x1ec, 0x10 },
    };
    static const uint16_t kPcsUsb[][2] = {
        { 0x018, 0xf8 }, { 0x03c, 0x07 }, { 0x040, 0x40 }, { 0x044, 0x00 },
    };

    unsigned bad = 0;
    bad += qtbl(0x1000u, kSerdes, sizeof(kSerdes) / sizeof(kSerdes[0]));
    for (unsigned i = 0; i < sizeof(kTx) / sizeof(kTx[0]); ++i) {
        for (unsigned lane = 0; lane < 2u; ++lane) {
            if (kTx[i][2] & (1u << lane)) {
                const uint32_t off = (lane == 0u ? 0x1400u : 0x1800u) + kTx[i][0];
                qwr(off, kTx[i][1]);
                if ((qrd(off) & 0xffu) != kTx[i][1]) ++bad;
            }
        }
    }
    bad += qtbl(0x1600u, kRx, sizeof(kRx) / sizeof(kRx[0]));
    bad += qtbl(0x1a00u, kRx, sizeof(kRx) / sizeof(kRx[0]));
    bad += qtbl(0x1e00u, kPcs, sizeof(kPcs) / sizeof(kPcs[0]));
    bad += qtbl(0x2100u, kPcsUsb, sizeof(kPcsUsb) / sizeof(kPcsUsb[0]));

    qbits(0x1e00u + 0x00u, 1u, 0u); // PCS out of reset
    qbits(0x1e00u + 0x44u, 0u, 3u); // SERDES_START | PCS_START
    unsigned waited = 0;
    while ((qrd(0x1e00u + 0x14u) & (1u << 6)) && waited < 10000u) {
        IODelay(200);
        waited += 200u;
    }
    bool ok = !(qrd(0x1e00u + 0x14u) & (1u << 6));
    ok = ok && waitBits(gGcc.va + 0x39070u / 4u, 1u << 31, 0u, 1000u, 10u);
    native_usb_stats[33] = qrd(0x1e00u + 0x14u);
    iceland_power_log("iceland-usb: qmp-phy %s orient=%s bad=%u wait=%uus pcsSt=0x%x pipeClk=0x%x\n",
                      ok ? "UP" : "FAIL", rev ? "rev" : "norm", bad, waited,
                      native_usb_stats[33], ld32(gGcc.va + 0x39070u / 4u));
    if (!ok) {
        gQmpPhyUp = true;
        qmpUsb3PhyDown();
        return false;
    }
    gQmpPhyUp = true;
    return true;
}

void haltResetXhci() {
    if (!gXhciRegs.va) return;
    const uint32_t capLen = ld32(gXhciRegs.va) & 0xffu;
    volatile uint32_t *op = gXhciRegs.va + capLen / 4u;
    st32(op, ld32(op) & ~1u); // Clear USBCMD.RS
    barrier();
    (void)waitBits(op + 1, 1u, 1u, 50000u, 100u); // Wait USBSTS.HCH
    st32(op, ld32(op) | 2u); // Assert USBCMD.HCRST
    barrier();
    (void)waitBits(op, 2u, 0u, 100000u, 100u);
    (void)waitBits(op + 1, 1u << 11, 0u, 100000u, 100u); // Wait USBSTS.CNR == 0
}
}  // namespace

class QcomDwc3Nub;
static QcomDwc3Nub *volatile gActiveNub = nullptr;
static bool gLineAttached = false;
static thread_call_t gSecPoll = nullptr;
static volatile uint32_t gSecServing = 0;
static volatile uint32_t gSecCalls = 0, gSecPolls = 0;
static uint32_t gSecSeenIrqs = 0;
static uint64_t gSecBusyUntil = 0, gSecHoldAbs = 0;

class QcomDwc3Nub : public IOService {
    OSDeclareDefaultStructors(QcomDwc3Nub)
    struct Source {
        IOInterruptAction action = nullptr;
        OSObject *target = nullptr;
        void *refcon = nullptr;
        volatile bool enabled = false;
    };
    static constexpr int kSources = 3; // 0: primary (level), 1: I/O (edge), 2: isochronous (edge)
    Source fSrc[kSources] = {};

    static void armSecPoll(uint32_t ms) {
        if (!gSecPoll) return;
        uint64_t deadline = 0;
        clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
        thread_call_enter_delayed(gSecPoll, deadline);
    }

    static void secPollFn(thread_call_param_t, thread_call_param_t) {
        QcomDwc3Nub *self = gActiveNub;
        if (!self || !self->hasSecondary()) return;
        gSecPolls = gSecPolls + 1;
        bool busy = false;
        const uint32_t irqs = native_usb_stats[11];
        if (irqs != gSecSeenIrqs) {
            busy = true;
            gSecSeenIrqs = irqs;
        }
        if (gXhciRegs.va) {
            const uint32_t rtsoff = ld32(gXhciRegs.va + 0x18 / 4) & ~0x1fu;
            if (rtsoff && rtsoff + 0x80u <= 0x8000u) {
                volatile uint32_t *rt = gXhciRegs.va + rtsoff / 4u;
                if (((ld32(rt + 0x40 / 4) | ld32(rt + 0x60 / 4)) & 1u) != 0u) busy = true;
            }
        }
        const boolean_t was = ml_set_interrupts_enabled(FALSE);
        self->secondary();
        ml_set_interrupts_enabled(was);
        const uint64_t now = mach_absolute_time();
        if (busy) gSecBusyUntil = now + gSecHoldAbs;
        armSecPoll((now < gSecBusyUntil) ? 4u : 20u);
    }

    static void primary(void *) {
        QcomDwc3Nub *self = gActiveNub;
        native_usb_stats[11] = native_usb_stats[11] + 1;
        if (self && self->fSrc[0].enabled && self->fSrc[0].action) {
            self->fSrc[0].action(self->fSrc[0].target, self->fSrc[0].refcon, self, 0);
            self->secondary();
        } else {
            armcpu_spi_mask(kIrq, true);
        }
    }

    void unmask() {
        if (gActiveNub == this) armcpu_spi_mask(kIrq, !(fSrc[0].enabled && fSrc[0].action));
    }

public:
    bool hasSecondary() const { return fSrc[1].action != nullptr || fSrc[2].action != nullptr; }

    void secondary() {
        if (__atomic_exchange_n(&gSecServing, 1u, __ATOMIC_ACQUIRE)) return;
        for (int s = 1; s < kSources; ++s) {
            const IOInterruptAction act = fSrc[s].action;
            OSObject *const tgt = fSrc[s].target;
            void *const ref = fSrc[s].refcon;
            if (fSrc[s].enabled && act) {
                gSecCalls = gSecCalls + 1;
                act(tgt, ref, this, s);
            }
        }
        __atomic_store_n(&gSecServing, 0u, __ATOMIC_RELEASE);
    }

    static void route(QcomDwc3Nub *nub) {
        armcpu_spi_mask(kIrq, true);
        gActiveNub = nub;
        __asm__ volatile("dmb ish" ::: "memory");
        if (!nub) {
            if (gSecPoll) thread_call_cancel_wait(gSecPoll);
            return;
        }
        nub->unmask();
        if (nub->hasSecondary()) armSecPoll(4u);
    }

    IOReturn getInterruptType(int source, int *type) override {
        if (source < 0 || source >= kSources || !type) return kIOReturnNoInterrupt;
        *type = (source == 0) ? kIOInterruptTypeLevel : kIOInterruptTypeEdge;
        return kIOReturnSuccess;
    }

    IOReturn registerInterrupt(int source, OSObject *owner, IOInterruptAction handler, void *context) override {
        if (source < 0 || source >= kSources || !handler) return kIOReturnNoInterrupt;
        Source &src = fSrc[source];
        if (src.action) return kIOReturnNoResources;
        src.target = owner; src.refcon = context; src.enabled = false;
        __asm__ volatile("dmb ish" ::: "memory");
        src.action = handler;
        if (source != 0) {
            if (!gSecPoll) {
                nanoseconds_to_absolutetime(250ULL * 1000000ULL, &gSecHoldAbs);
                gSecPoll = thread_call_allocate(secPollFn, nullptr);
            }
            gSecBusyUntil = mach_absolute_time() + gSecHoldAbs;
            if (gActiveNub == this) armSecPoll(4u);
            return kIOReturnSuccess;
        }
        if (!gLineAttached) {
            if (armcpu_spi_attach(kIrq, false, primary, nullptr, nullptr, nullptr) != kIOReturnSuccess) {
                src.action = nullptr;
                return kIOReturnNoResources;
            }
            gLineAttached = true;
        }
        unmask();
        return kIOReturnSuccess;
    }

    IOReturn unregisterInterrupt(int source) override {
        if (source < 0 || source >= kSources) return kIOReturnNoInterrupt;
        fSrc[source].enabled = false;
        if (source == 0) unmask();
        __asm__ volatile("dmb ish" ::: "memory");
        fSrc[source].action = nullptr; fSrc[source].target = nullptr; fSrc[source].refcon = nullptr;
        __asm__ volatile("dmb ish" ::: "memory");
        for (uint32_t spin = 0; source != 0 && spin < 10000000u && __atomic_load_n(&gSecServing, __ATOMIC_ACQUIRE); ++spin) {}
        return kIOReturnSuccess;
    }

    IOReturn enableInterrupt(int source) override {
        if (source < 0 || source >= kSources) return kIOReturnNoInterrupt;
        fSrc[source].enabled = true;
        if (source == 0) unmask();
        else if (gActiveNub == this) armSecPoll(4u);
        return kIOReturnSuccess;
    }

    IOReturn disableInterrupt(int source) override {
        if (source < 0 || source >= kSources) return kIOReturnNoInterrupt;
        fSrc[source].enabled = false;
        if (source == 0) unmask();
        return kIOReturnSuccess;
    }
};
OSDefineMetaClassAndStructors(QcomDwc3Nub, IOService)

static volatile bool gDeviceStackAllowed = true;

class QcomDwc3Xdci : public AppleUSBXDCI {
    OSDeclareDefaultStructors(QcomDwc3Xdci)
    uint32_t read(uint32_t offset) {
        return (*reinterpret_cast<volatile uint32_t **>(reinterpret_cast<uint8_t *>(this) + 0x450))[offset / 4];
    }
    void write(uint32_t offset, uint32_t value) {
        (*reinterpret_cast<volatile uint32_t **>(reinterpret_cast<uint8_t *>(this) + 0x450))[offset / 4] = value;
        barrier();
    }
public:
    bool start(IOService *provider) override {
        uint8_t *self = reinterpret_cast<uint8_t *>(this);
        IOMemoryMap *map = provider->mapDeviceMemoryWithIndex(0, kIOMapInhibitCache);
        if (!map) return false;
        *reinterpret_cast<IOMemoryMap **>(self + 0x448) = map;
        *reinterpret_cast<uint64_t *>(self + 0x450) = map->getVirtualAddress();
        return AppleUSBXDCI::start(provider);
    }
    bool XDCI_KEEP_CONFIGURATIONS() override { return false; }
    bool XDCI_TRANSPORT_ACTIVE() override { return true; }
    uint32_t XDCI_DESIRED_POWER() override { return gDeviceStackAllowed ? AppleUSBXDCI::XDCI_DESIRED_POWER() : 0; }
    IOReturn XDCI_POWER_ON() override {
        native_usb_stats[12] = native_usb_stats[12] + 1;
        vbusOverride(true);
        native_usb_stats[15] = read(0x70c);
        IOLog("iceland-usb: XDCI_POWER_ON #%u DSTS=0x%08x\n",
              (unsigned)native_usb_stats[12], (unsigned)native_usb_stats[15]);
        return kIOReturnSuccess;
    }
    IOReturn XDCI_POWER_OFF() override {
        native_usb_stats[13] = native_usb_stats[13] + 1;
        vbusOverride(false);
        return kIOReturnSuccess;
    }
    void XDCI_PARAMETERS() override {
        uint32_t *fields = reinterpret_cast<uint32_t *>(reinterpret_cast<uint8_t *>(this) + 0x2628);
        fields[0] = 1; fields[1] = 0; fields[2] = 4; fields[3] = 4;
    }
    IOReturn XDCI_CONTROLLER_RESET() override {
        const IOReturn result = AppleUSBXDCI::XDCI_CONTROLLER_RESET();
        native_usb_stats[14] = (uint32_t)result;
        if (result != kIOReturnSuccess) return result;
        uint32_t *fields = reinterpret_cast<uint32_t *>(reinterpret_cast<uint8_t *>(this) + 0x2628);
        const uint32_t gctl = read(0x110);
        fields[1] = gctl >> 19;
        write(0x110, (gctl & ~(3u << 12)) | (2u << 12));
        const uint32_t hw0 = read(0x140), hw6 = read(0x158), hw7 = read(0x15c);
        const uint32_t mdwidth = ((hw0 >> 8) & 0xffu) | (((hw6 >> 8) & 3u) << 8);
        const uint32_t ram2 = hw7 >> 16;
        uint32_t nump = (ram2 * mdwidth / 8 > 40) ? (ram2 * mdwidth / 8 - 40) / 1024 : 1;
        fields[2] = nump > 16 ? 16 : (nump ? nump : 1);
        native_usb_stats[2] = hw0; native_usb_stats[3] = read(0x14c); native_usb_stats[4] = hw7;
        write(0x200, read(0x200) & ~((1u << 6) | (1u << 8)));
        write(0x2c0, read(0x2c0) & ~(1u << 17));
        if (!gSuperSpeed) write(0x700, read(0x700) & ~7u);  // High-Speed safe takeover
        native_usb_stats[16] = read(0x700);
        native_usb_stats[17] = read(0x110);
        native_usb_stats[18] = read(0x200);
        IOLog("iceland-usb: XDCI_RESET ok hw0=0x%08x hw7=0x%08x DCFG=0x%08x GCTL=0x%08x GUSB2=0x%08x\n",
              hw0, hw7, (unsigned)native_usb_stats[16], (unsigned)native_usb_stats[17], (unsigned)native_usb_stats[18]);
        return result;
    }
    IOReturn cable(bool connected) { return changePowerStateTo(connected ? 4 : 0); }
    uint32_t XDCI_PERIODIC_USAGE() override {
        return *reinterpret_cast<uint32_t *>(reinterpret_cast<uint8_t *>(this) + 0x58c) != 0;
    }
    void XDCI_PERIODIC_SET(uint32_t) override {}
};
OSDefineMetaClassAndStructors(QcomDwc3Xdci, AppleUSBXDCI)

class QcomDwc3Xhci : public AppleUSBXHCI {
    OSDeclareDefaultStructors(QcomDwc3Xhci)
public:
    uint32_t XHCI_DESIRED_POWER() override { return 3; }
    uint64_t XHCI_READ64(void *base, uint32_t offset) override {
        volatile uint32_t *at = reinterpret_cast<volatile uint32_t *>(static_cast<uint8_t *>(base) + offset);
        const uint64_t low = ld32(at);
        return low | ((uint64_t)ld32(at + 1) << 32);
    }
    void XHCI_WRITE64(void *base, uint32_t offset, uint64_t value) override {
        volatile uint32_t *at = reinterpret_cast<volatile uint32_t *>(static_cast<uint8_t *>(base) + offset);
        st32(at + 1, (uint32_t)(value >> 32));
        barrier();
        st32(at, (uint32_t)value);
        barrier();
    }
};
OSDefineMetaClassAndStructors(QcomDwc3Xhci, AppleUSBXHCI)

static QcomDwc3Xdci *gController = nullptr;
static QcomDwc3Nub *gDeviceNub = nullptr, *gHostNub = nullptr;
static QcomDwc3Xhci *gHost = nullptr;
enum Role { kRoleNone, kRoleDevice, kRoleHost };
static IOLock *gRoleLock = nullptr;
static int gRoleWanted = kRoleNone, gRoleApplied = kRoleNone, gCoreRole = kRoleDevice;
static int gVbusOn = -1;
static bool gForceHost = false;

static void wantRole(int role) {
    if (!gRoleLock) return;
    IOLockLock(gRoleLock);
    gRoleWanted = role;
    IOLockWakeup(gRoleLock, &gRoleWanted, false);
    IOLockUnlock(gRoleLock);
}

static bool shouldEnableOtgBoost() {
    // Passive OTG host: UCSI reports connected + Power Direction = Provider/Source (bit 20 == 1) and no external VBUS.
    return gUcsi.status_valid && gUcsi.connected &&
           (((gUcsi.status >> 20) & 1u) != 0u) && (gVbusOn <= 0);
}

static void cableChanged() {
    int role = gVbusOn > 0 ? kRoleDevice : kRoleNone;
    bool wantSwap = false;
    bool connected = false, hostSource = false, partnerDfp = false;
    if (gUcsi.status_valid) {
        role = kRoleNone;
        connected = (gUcsi.connected != 0);
        if (connected) {
            hostSource = (((gUcsi.status >> 20) & 1u) != 0u);
            partnerDfp = (gUcsi.partner == kUcsiPartnerDfp);
            if (gUcsi.partner == kUcsiPartnerUfp || gUcsi.partner == kUcsiPartnerCableUfp) role = kRoleHost;
            else if (partnerDfp && gUcsi.usb) role = kRoleDevice;
            // For PD pass-through Hubs that initially connect as Power Source + Data DFP (status[18:16]==3),
            // request UCSI SET_UOR (Host) after a short 250ms PD contract settle window (with up to 3 retries on transient BUSY/WAIT).
            if (partnerDfp && ((gUcsi.status >> 16) & 7u) == 3u && (gDrSwapOpt || gForceHost)) {
                const uint64_t now = usbNowMs();
                if (gUcsi.connection_generation != gDrSwapConnGen) {
                    gDrSwapConnGen = gUcsi.connection_generation;
                    gDrSwapRetries = 0;
                    gDrSwapDueMs = now + 250ULL;
                } else if (gUcsi.data_host_error && gDrSwapRetries < 3u) {
                    gDrSwapRetries++;
                    gUcsi.data_host_requested = 0;
                    gUcsi.data_host_error = 0;
                    gDrSwapDueMs = now + 600ULL;
                    iceland_power_log("iceland-usb: UCSI SET_UOR(Host) err -> scheduling retry #%u\n", gDrSwapRetries);
                }
                if (!gUcsi.data_host_requested && !gUcsi.data_host_error) {
                    wantSwap = true;
                }
            }
        }
    }
    __atomic_store_n(&gWantDataHost, wantSwap ? 1u : 0u, __ATOMIC_RELEASE);
    if (gForceHost) role = kRoleHost;
    // Always sync Type-C state to battery manager and unconditionally release OTG boost+switch on disconnect.
    if (&iceland_battmgr_notify_cable) iceland_battmgr_notify_cable(connected, hostSource, partnerDfp);
    if (!connected && &iceland_battmgr_release_otg) iceland_battmgr_release_otg();
    iceland_power_log("iceland-usb: cableChanged vbus=%d ucsi=(v=%d conn=%d usb=%d p=%d st=0x%x) force=%d -> role=%d\n",
                      gVbusOn, gUcsi.status_valid, gUcsi.connected, gUcsi.usb, gUcsi.partner, gUcsi.status, gForceHost ? 1 : 0, role);
    wantRole(role);
}

static void setCoreRole(int role) {
    if (gCoreRole == role || !gGlobals.va) return;
    volatile uint32_t *gctl   = gGlobals.va + 0x110 / 4;
    volatile uint32_t *guctl1 = gGlobals.va + 0x11c / 4;
    volatile uint32_t *gsnps  = gGlobals.va + 0x120 / 4;
    volatile uint32_t *gver   = gGlobals.va + 0x1a0 / 4;
    volatile uint32_t *gusb2  = gGlobals.va + 0x200 / 4;
    volatile uint32_t *gusb3  = gGlobals.va + 0x2c0 / 4;
    volatile uint32_t *guctl3 = gGlobals.va + 0x60c / 4;
    volatile uint32_t *dctl   = gGlobals.va + 0x704 / 4;
    QcomDwc3Nub::route(nullptr);

    if (&iceland_wcd939x_ensure_usb) (void)iceland_wcd939x_ensure_usb();

    const uint32_t snpsid = ld32(gsnps);
    const uint32_t ver    = ld32(gver);
    const bool isDwc31_190p = ((snpsid >> 16) == 0x3331u) && (ver >= 0x3139302au);

    // 1. Clear PHY suspend controls and bring up M31 eUSB2 PHY (+ QMP USB3 PHY in Host mode).
    st32(gusb2, ld32(gusb2) & ~((1u << 6) | (1u << 8)));
    st32(gusb3, ld32(gusb3) & ~((1u << 17) | (1u << 27)));
    barrier();

    m31Eusb2PhyInit(role == kRoleHost);

    if (role == kRoleHost) {
        if (qmpUsb3PhyUp()) {
            gSuperSpeed = true;
            selectPipeClock(false);
        } else {
            gSuperSpeed = false;
            selectPipeClock(true);
        }
    } else {
        selectPipeClock(true);
        if (gQmpPhyUp) qmpUsb3PhyDown();
        gSuperSpeed = false;
    }

    // 2. DCTL.CSFTRST with PHYs up (Linux dwc3_core_soft_reset for DWC_usb31 >= 1.90a).
    st32(dctl, (ld32(dctl) & ~((1u << 31) | (0xfu << 5))) | (1u << 30));
    barrier();
    for (unsigned ms = 0; (ld32(dctl) & (1u << 30)) && ms < 200u; ms += 20u) IOSleep(20);
    IOSleep(50);

    // 3. Linux __dwc3_set_mode: pulse GCTL.CoreSoftReset only on DWC_usb3 or DWC_usb31 < 1.90a.
    if (!isDwc31_190p) {
        st32(gctl, ld32(gctl) | (1u << 11));
        barrier();
        IOSleep(100);
        st32(gctl, ld32(gctl) & ~(1u << 11));
        barrier();
    }

    // 4. Program PRTCAPDIR (1=Host, 2=Device) and DSBLCLKGTNG=1 (STAR 4846132 / live.dts snps,disable-clk-gating).
    st32(gctl, (ld32(gctl) & ~(3u << 12)) | ((role == kRoleHost ? 1u : 2u) << 12) | 1u);
    st32(gusb2, ld32(gusb2) & ~((1u << 6) | (1u << 8)));
    st32(gusb3, ld32(gusb3) & ~((1u << 17) | (1u << 27)));
    if (role == kRoleHost) {
        // Linux dwc3/core.c SM8850P host bits: RESUME_OPMODE_HS_HOST (10), DEV_L1_EXIT_BY_HW (24),
        // DEV_DECOUPLE_L1L2_EVT (31), clear usb2-lpm-disable (8).
        st32(guctl1, (ld32(guctl1) & ~0x00000100u) | (1u << 10) | (1u << 24) | (1u << 31));
        if (((snpsid >> 16) == 0x3331u) && ver >= 0x3137302au && ver <= 0x3138302au) {
            st32(guctl3, ld32(guctl3) | (1u << 16));
        }
    }
    barrier();

    gCoreRole = role;
    gDeviceStackAllowed = (role == kRoleDevice);
    iceland_power_log("iceland-usb: setCoreRole role=%d ss=%d VER=0x%08x GCTL=0x%08x GUCTL1=0x%08x GUCTL3=0x%08x GUSB2=0x%08x GUSB3=0x%08x QSCR8=0x%08x\n",
                      role, gSuperSpeed ? 1 : 0, ver, ld32(gctl), ld32(guctl1), ld32(guctl3),
                      ld32(gusb2), ld32(gusb3), gScratch.va ? ld32(gScratch.va + 0x8 / 4) : 0u);
}

static void enterHost() {
    haltResetXhci();
    QcomDwc3Nub *nub = OSTypeAlloc(QcomDwc3Nub);
    IODeviceMemory *range = IODeviceMemory::withRange(kCore, 0x8000);
    OSArray *ranges = range ? OSArray::withObjects((const OSObject **)&range, 1) : nullptr;
    OSData *zero = OSData::withBytes("\0\0\0\0", 4);
    bool done = false;
    if (nub && nub->init() && ranges && zero) {
        nub->setDeviceMemory(ranges);
        nub->setName("usb-host0");
        nub->setProperty("bus-number", zero);
        if (nub->attach(IOService::getPlatform())) {
            nub->registerService();
            QcomDwc3Nub::route(nub);
            QcomDwc3Xhci *host = OSTypeAlloc(QcomDwc3Xhci);
            if (host && host->init() && host->attach(nub)) {
                done = host->start(nub);
                if (!done) host->detach(nub);
                else {
                    gHost = host;
                    if (&iceland_wcd939x_ensure_usb) (void)iceland_wcd939x_ensure_usb();
                    IOSleep(300);
                    iceland_power_log("iceland-usb: AppleUSBXHCI PM host=(pwr=%lu,des=%lu,cap=0x%lx) sec=(%u,%u)\n",
                                      (unsigned long)host->getPowerState(), (unsigned long)host->getDesiredPowerState(),
                                      (unsigned long)host->currentCapability(), (unsigned)gSecCalls, (unsigned)gSecPolls);
                }
            }
            OSSafeReleaseNULL(host);
        }
    }
    native_usb_stats[46] = (native_usb_stats[46] & 0xffff0000u) | (done ? 1u : 2u);
    IOLog("iceland-usb: AppleUSBXHCI host start=%u hcsparams1=0x%08x\n",
          done ? 1u : 0u, gXhciRegs.va ? ld32(gXhciRegs.va + 1) : 0u);
    OSSafeReleaseNULL(ranges); OSSafeReleaseNULL(range); OSSafeReleaseNULL(zero);
    if (done) gHostNub = nub;
    else if (nub) { QcomDwc3Nub::route(nullptr); nub->terminate(kIOServiceSynchronous); nub->release(); }
}

static void roleThread(void *, wait_result_t) {
    for (;;) {
        IOLockLock(gRoleLock);
        while (gRoleWanted == gRoleApplied) IOLockSleep(gRoleLock, &gRoleWanted, THREAD_UNINT);
        const int role = gRoleWanted;
        IOLockUnlock(gRoleLock);
        if (role == kRoleHost) gDeviceStackAllowed = false;
        if (gRoleApplied == kRoleDevice && gController) {
            IOService::getResourceService()->removeProperty("AppleUSBCableType");
            const uint32_t before = native_usb_stats[13];
            native_usb_stats[20] = (uint32_t)gController->cable(false);
            for (unsigned i = 0; i < 200u && native_usb_stats[13] == before; ++i) IOSleep(10);
        } else if (gRoleApplied == kRoleHost && gHostNub) {
            QcomDwc3Nub *oldNub = gHostNub;
            gHostNub = nullptr; gHost = nullptr;
            oldNub->terminate(kIOServiceSynchronous);
            QcomDwc3Nub::route(nullptr);
            oldNub->release();
            haltResetXhci();
            if (gQmpPhyUp) {
                selectPipeClock(true);
                qmpUsb3PhyDown();
            }
            gSuperSpeed = false;
            gCoreRole = kRoleNone;
            // Always release OTG boost + switch unconditionally when leaving Host mode.
            if (&iceland_battmgr_release_otg) iceland_battmgr_release_otg();
        }
        gRoleApplied = kRoleNone;
        if (role != kRoleNone) {
            setCoreRole(role);
            if (role == kRoleHost) {
                vbusOverride(false);
                if (shouldEnableOtgBoost()) {
                    // Allow SOCCP 0x50 notification + 5V boost (if passive OTG) up to 400ms to stabilize.
                    for (unsigned w = 0; w < 20u; ++w) {
                        if (&iceland_battmgr_otg_boost_status && iceland_battmgr_otg_boost_status() == 1) break;
                        IOSleep(20);
                    }
                    IOSleep(50);
                }
                enterHost();
            } else if (gController) {
                QcomDwc3Nub::route(gDeviceNub);
                IOService::getResourceService()->setProperty("AppleUSBCableType", "USBHost");
                native_usb_stats[20] = (uint32_t)gController->cable(true);
                IOLog("iceland-usb: device role active cable(true)=0x%x\n", (unsigned)native_usb_stats[20]);
            }
        }
        gRoleApplied = role;
        native_usb_stats[44] = (uint32_t)role | ((uint32_t)gRoleWanted << 8) | ((uint32_t)gCoreRole << 16);
    }
}

static void forceHostThread(void *seconds, wait_result_t) {
    IOSleep((uint32_t)reinterpret_cast<uintptr_t>(seconds) * 1000u);
    gForceHost = true;
    cableChanged();
}

static bool smmuIdentity() {
    if (!mapRegion(gSmmu, kSmmu, kSmmuSize)) return false;
    const uint32_t idr0 = gSmmu.va[0x20 / 4], idr1 = gSmmu.va[0x24 / 4];
    unsigned groups = idr0 & 255u;
    if (groups > 128u) groups = 128u;
    const unsigned banks = idr1 & 255u;
    const unsigned pages = 1u << (((idr1 >> 28) & 7u) + 1u);
    if ((idr1 >> 31) || !groups || banks < 2u || banks > 128u || pages > 128u || (pages + banks) * 4096u > kSmmuSize) {
        iceland_power_log("iceland-usb: smmu0x40 bad geom groups=%u banks=%u pages=%u\n", groups, banks, pages);
        return false;
    }
    uint64_t used[2] = {};
    unsigned slot = 0xffffffffu;
    unsigned existingSlot = 0xffffffffu;
    for (unsigned i = 0; i < groups; ++i) {
        const uint32_t smr = gSmmu.va[(0x800 + 4 * i) / 4];
        if (!(smr & 0x80000000u)) {
            if (slot == 0xffffffffu) slot = i;
            continue;
        }
        const uint32_t s2cr = gSmmu.va[(0xc00 + 4 * i) / 4];
        if (((smr ^ kSid) & 0xffffu & ~((smr >> 16) & 0x7fffu)) == 0u) {
            existingSlot = i;
            iceland_power_log("iceland-usb: smmu0x40 reusing existing slot=%u smr=0x%x s2cr=0x%x\n", i, smr, s2cr);
        }
        if (((s2cr >> 16) & 3u) == 0u) used[(s2cr & 127u) / 64u] |= 1ull << ((s2cr & 127u) % 64u);
    }
    if (existingSlot != 0xffffffffu) slot = existingSlot;
    if (slot == 0xffffffffu) {
        iceland_power_log("iceland-usb: smmu0x40 no free SMR slot\n");
        return false;
    }
    // Keep last bank (banks - 1 = 80) reserved for Wi-Fi's shared bypass bank.
    unsigned bank = 0xffffffffu;
    for (unsigned b = banks - 1u; b-- > 0u;) {
        if ((used[b / 64u] >> (b % 64u)) & 1ull) continue;
        if (gSmmu.va[(pages + b) * 1024u] & 1u) continue;
        bank = b;
        break;
    }
    if (bank == 0xffffffffu) {
        iceland_power_log("iceland-usb: smmu0x40 no free context bank\n");
        return false;
    }
    gSmmuTable = IOBufferMemoryDescriptor::withOptions(
        (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous, 4096, 4096);
    if (!gSmmuTable || gSmmuTable->prepare() != kIOReturnSuccess) {
        iceland_power_log("iceland-usb: smmu0x40 table alloc failed\n");
        return false;
    }
    uint64_t *table = static_cast<uint64_t *>(gSmmuTable->getBytesNoCopy());
    bzero(table, 4096);
    // 1 GiB blocks for 2..64 GiB DRAM: AF, Inner Shareable, AP unprivileged RW, Normal WB (MAIR attr 0).
    for (uint64_t i = 2; i < 64; ++i) {
        table[i] = (i << 30) | (1ull << 10) | (3ull << 8) | (1ull << 6) | 1ull;
    }
    for (uintptr_t at = reinterpret_cast<uintptr_t>(table); at < reinterpret_cast<uintptr_t>(table) + 4096; at += 64) {
        __asm__ volatile("dc cvac, %0" :: "r"(at) : "memory");
    }
    barrier();
    const uint64_t tablePa = gSmmuTable->getPhysicalSegment(0, nullptr, 0);
    volatile uint32_t *cb = gSmmu.va + (pages + bank) * 1024u;
    constexpr uint32_t kCbSctlr = 0x0, kCbTcr2 = 0x10, kCbTtbr0 = 0x20, kCbTtbr1 = 0x28,
                       kCbTcr = 0x30, kCbMair0 = 0x38, kCbMair1 = 0x3c, kCbFsr = 0x58,
                       kCbTlbiAsid = 0x610, kCbTlbSync = 0x7f0, kCbTlbStatus = 0x7f4;
    gSmmu.va[(0x1800 + 4 * bank) / 4] = 1u;                                    // CBA2R: AArch64
    gSmmu.va[(0x1000 + 4 * bank) / 4] = (1u << 16) | (0xfu << 12) | (3u << 8); // CBAR: S1 with S2 bypass
    cb[kCbTcr2 / 4] = 2u | (7u << 15);                                         // 40-bit output
    cb[kCbTcr / 4] = 28u | (1u << 8) | (1u << 10) | (3u << 12) | (1u << 23);   // 64 GiB, WB IS walks, 4 KiB
    cb[kCbTtbr0 / 4] = (uint32_t)tablePa;
    cb[kCbTtbr0 / 4 + 1] = (uint32_t)(tablePa >> 32);
    cb[kCbTtbr1 / 4] = 0;
    cb[kCbTtbr1 / 4 + 1] = 0;
    cb[kCbMair0 / 4] = 0xffu;
    cb[kCbMair1 / 4] = 0;
    barrier();
    cb[kCbTlbiAsid / 4] = 0;
    cb[kCbTlbSync / 4] = 0;
    barrier();
    for (unsigned i = 0; i < 1000 && (cb[kCbTlbStatus / 4] & 1u); ++i) IODelay(10);
    cb[kCbFsr / 4] = cb[kCbFsr / 4];
    cb[kCbSctlr / 4] = 1u | (1u << 1) | (1u << 2) | (1u << 5) | (1u << 12);    // M, TRE, AFE, CFRE, ASIDPNE
    barrier();
    gSmmu.va[(0xc00 + 4 * slot) / 4] = bank;
    barrier();
    gSmmu.va[(0x800 + 4 * slot) / 4] = 0x80000000u | kSid;
    barrier();
    native_usb_stats[7] = slot | (bank << 16);
    gSmmuBank = bank;
    gSmmuPages = pages;
    const bool ok = (cb[kCbSctlr / 4] & 1u) != 0 &&
                    (gSmmu.va[(0xc00 + 4 * slot) / 4] & 255u) == bank &&
                    gSmmu.va[(0x800 + 4 * slot) / 4] == (0x80000000u | kSid);
    iceland_power_log("iceland-usb: smmu0x40 identity %s slot=%u bank=%u tbl=0x%llx\n",
                      ok ? "OK" : "FAIL", slot, bank, (unsigned long long)tablePa);
    return ok;
}

static void ucsiStats() {
    native_usb_stats[40] = (uint32_t)gUcsi.state | (gUcsi.version << 16);
    native_usb_stats[41] = gUcsi.status;
    native_usb_stats[42] = gUcsi.cci;
    native_usb_stats[43] = gUcsi.changes | (gUcsi.errors << 16);
}

extern "C" bool iceland_usb_is_host(void) {
    return gCoreRole == kRoleHost || gRoleWanted == kRoleHost || gForceHost;
}

extern "C" bool iceland_usb_data_active(void) {
    if (iceland_usb_is_host()) return true;
    return gUcsi.status_valid && gUcsi.connected && gUcsi.usb;
}

extern "C" bool iceland_usb_sourcing_vbus(void) {
    return gUcsi.status_valid && gUcsi.state != kUcsiFailed &&
           gUcsi.connected && (((gUcsi.status >> 20) & 1u) != 0u);
}

extern "C" bool iceland_usb_partner_dfp(void) {
    return gUcsi.status_valid && gUcsi.state != kUcsiFailed &&
           gUcsi.connected && (gUcsi.partner == kUcsiPartnerDfp);
}

extern "C" bool qcom_ucsi_dr_swap_pending(void) {
    if (gUcsi.state == kUcsiSetDataHost || gUcsi.state == kUcsiAckDataHost) return true;
    return __atomic_load_n(&gWantDataHost, __ATOMIC_ACQUIRE) != 0u;
}

extern "C" uint32_t qcom_ucsi_maybe_data_host(uint8_t *out) {
    if (!out) return 0;
    if (gUcsi.state == kUcsiFailed && gUcsiFailRetries < 3u) {
        gUcsiFailRetries++;
        iceland_power_log("iceland-usb: UCSI failed -> restarting (#%u)\n", gUcsiFailRetries);
        uint32_t n = ucsi_start(&gUcsi, out);
        ucsiStats();
        return n;
    }
    if (!__atomic_load_n(&gWantDataHost, __ATOMIC_ACQUIRE)) return 0;
    if (gUcsi.state != kUcsiReady) return 0;
    if (usbNowMs() < gDrSwapDueMs) return 0;
    __atomic_store_n(&gWantDataHost, 0u, __ATOMIC_RELEASE);
    const uint32_t n = ucsi_request_data_host(&gUcsi, out);
    if (n) {
        iceland_power_log("iceland-usb: UCSI SET_UOR(Host) requested try=%u st=0x%x\n", gDrSwapRetries, gUcsi.status);
        ucsiStats();
    }
    return n;
}

extern "C" void qcom_dwc3_vbus(int online) {
    gVbusOn = online != 0;
    cableChanged();
}

extern "C" uint32_t qcom_ucsi_start(uint8_t *out) {
    uint32_t n = ucsi_start(&gUcsi, out);
    ucsiStats();
    return n;
}
extern "C" uint32_t qcom_ucsi_receive(const uint8_t *data, uint32_t len, uint8_t *out) {
    // If an earlier UCSI command timed out (kUcsiFailed), recover automatically on any Type-C hot-plug notify!
    if (gUcsi.state == kUcsiFailed && len >= 12u &&
        ucsi_get32(data) == QCOM_UCSI_OWNER && ucsi_get32(data + 8u) == kUcsiOpNotify) {
        gUcsi.state = kUcsiReady;
        gUcsi.change_pending = 1;
        gUcsi.change_read = 0;
        gUcsi.polling = 0;
        gUcsi.polls = 0;
    }
    const uint32_t n = ucsi_receive(&gUcsi, data, len, out);
    ucsiStats();
    if (gUcsi.state == kUcsiReady && !n) cableChanged();
    return n;
}
extern "C" uint32_t qcom_ucsi_tick(uint8_t *out) {
    const uint32_t n = ucsi_tick(&gUcsi, out);
    ucsiStats();
    return n;
}
extern "C" bool qcom_ucsi_polling(void) { return gUcsi.polling != 0; }

extern "C" bool qcom_dwc3_bring_up(void) {
    stage(1);
    if (!mapRegion(gGcc, kGcc, 0x60000) ||
        !mapRegion(gScratch, kQscratch & ~0xfffULL, 0x1000) ||
        !mapRegion(gGlobals, kAppleWindow, 0x1000) ||
        !mapRegion(gXhciRegs, kCore, 0x8000)) {
        stage(-1);
        IOLog("iceland-usb: MMIO map failed\n");
        return false;
    }
    (void)mapRegion(gTcsr, kTcsrPage, 0x1000);
    (void)mapRegion(gHsPhy, kHsPhy, 0x1000);
    (void)mapRegion(gQmpPhy, kQmpPhy, 0x4000);
    gScratch.va += (kQscratch & 0xfffu) / 4u;
    readOrientation();
    if (gHsPhy.va) {
        const uint32_t boot54 = gHsPhy.va[0x54u / 4u];
        if ((boot54 & 0x70u) == 0x40u || (boot54 & 0x70u) == 0x60u) {
            gDetectedFsel = boot54 & 0x70u;
        }
        iceland_power_log("iceland-usb: boot hsphy54=0x%08x fsel=0x%x tcsr5c=0x%08x\n",
                          boot54, gDetectedFsel, gTcsr.va ? gTcsr.va[0x5cu / 4u] : 0u);
    }

    // Gunyah EL2 safe bring-up: verify/enable USB30_PRIM GDSC (0x39004) + USB3_PHY GDSC (0x50018)
    // and all USB30_PRIM GCC clock branches BEFORE touching 0x0a600000 (an unclocked DWC3 read stalls AXI -> 900E!).
    auto enableGdsc = [&](uint32_t off) -> bool {
        volatile uint32_t *r = gGcc.va + off / 4u;
        uint32_t v = *r;
        if (!(v & (1u << 31))) {
            *r = v & ~1u;
            barrier();
            for (unsigned t = 0; t < 200u; ++t) {
                v = *r;
                if (v & (1u << 31)) break;
                IODelay(50);
            }
        }
        return (v & (1u << 31)) != 0;
    };
    auto enableBranch = [&](uint32_t off, bool checkHalt) -> bool {
        volatile uint32_t *r = gGcc.va + off / 4u;
        if (!(*r & 1u)) { *r = *r | 1u; barrier(); }
        if (!checkHalt) return true;
        for (unsigned t = 0; t < 200u; ++t) {
            if ((*r & (1u << 31)) == 0u) return true;
            IODelay(20);
        }
        return (*r & (1u << 31)) == 0u;
    };
    const bool gdscUsb = enableGdsc(0x39004u);
    const bool gdscPhy = enableGdsc(0x50018u);
    const bool clkCfg  = enableBranch(0x39090u, true);  // gcc_cfg_noc_usb3_prim_axi_clk
    const bool clkAgg  = enableBranch(0x39094u, true);  // gcc_aggre_usb3_prim_axi_clk
    const bool clkMst  = enableBranch(0x39018u, true);  // gcc_usb30_prim_master_clk
    enableBranch(0x39028u, false);                      // gcc_usb30_prim_sleep_clk
    enableBranch(0x3902cu, false);                      // gcc_usb30_prim_mock_utmi_clk
    enableBranch(0x39068u, false);                      // gcc_usb3_prim_phy_aux_clk
    enableBranch(0x3906cu, false);                      // gcc_usb3_prim_phy_com_aux_clk
    enableBranch(0x39070u, false);                      // gcc_usb3_prim_phy_pipe_clk
    IOLog("iceland-usb: gcc gdsc=(%u,%u) clks=(%u,%u,%u) gdsc39004=0x%08x mst39018=0x%08x rcgMst=(0x%x,0x%x) rcgUtmi=(0x%x,0x%x)\n",
          gdscUsb ? 1u : 0u, gdscPhy ? 1u : 0u, clkCfg ? 1u : 0u, clkAgg ? 1u : 0u, clkMst ? 1u : 0u,
          gGcc.va[0x39004u / 4u], gGcc.va[0x39018u / 4u],
          gGcc.va[0x39034u / 4u], gGcc.va[0x39038u / 4u],
          gGcc.va[0x3904cu / 4u], gGcc.va[0x39050u / 4u]);
    if (!gdscUsb || !clkMst || !clkCfg) {
        stage(-2);
        IOLog("iceland-usb: USB30_PRIM GDSC/master clock inactive; aborting safely before DWC3 MMIO\n");
        return false;
    }

    // Read GSNPSID safely now that USB30_PRIM power + master clock are confirmed active
    const uint32_t id = gGlobals.va[0x120 / 4];
    const uint32_t hw0 = gGlobals.va[0x140 / 4];
    const uint32_t dsts = gGlobals.va[0x70c / 4];
    native_usb_stats[1] = id;
    native_usb_stats[2] = hw0;
    native_usb_stats[15] = dsts;
    IOLog("iceland-usb: takeover GSNPSID=0x%08x VER=0x%08x GHWPARAMS0=0x%08x DSTS=0x%08x GUCTL1=0x%08x GUCTL3=0x%08x GFLADJ=0x%08x GSBUS0=0x%08x orient_gpio60=%u\n",
          id, gGlobals.va[0x1a0 / 4], hw0, dsts, gGlobals.va[0x11c / 4], gGlobals.va[0x60c / 4],
          gGlobals.va[0x630 / 4], gGlobals.va[0x100 / 4], (unsigned)native_usb_stats[34]);
    const uint32_t hi = id & 0xffff0000u;
    if (hi != 0x55330000u && hi != 0x33310000u && hi != 0x33320000u) {
        stage(-9);
        IOLog("iceland-usb: unexpected GSNPSID 0x%08x\n", id);
        return false;
    }
    // Configure coherent SMMU stage-1 identity map for USB3 DWC3 (SID 0x40, dma-coherent) BEFORE XDCI/XHCI DMA!
    if (!smmuIdentity()) {
        stage(-5);
        iceland_power_log("iceland-usb: SMMU 0x40 identity setup failed\n");
        return false;
    }

    // Check if SuperSpeed link is already trained; otherwise keep UTMI HS clock cleanly enabled.
    gSuperSpeed = ((dsts & 7u) >= 4u);
    if (!gSuperSpeed) selectUtmiClock();
    stage(9);
    return true;
}

extern "C" void qcom_dwc3_host_load(int result) { native_usb_stats[46] = (uint32_t)result << 16; }

extern "C" void qcom_dwc3_publish(void) {
    do {
        OSData *zero = OSData::withBytes("\0\0\0\0", 1);
        QcomDwc3Nub *nub = OSTypeAlloc(QcomDwc3Nub);
        IOService *platform = IOService::getPlatform();
        IODeviceMemory *range = IODeviceMemory::withRange(kAppleWindow, 0x1000);
        OSArray *ranges = range ? OSArray::withObjects((const OSObject **)&range, 1) : nullptr;
        if (!nub || !nub->init() || !ranges || !zero) { stage(-12); break; }
        nub->setDeviceMemory(ranges);
        nub->setName("usb-drd0");
        nub->setProperty("bus-number", zero);
        nub->setProperty("configuration-string", (void *)"standardMuxOnly", 16);
        nub->setProperty("u1-init-disable", true);
        nub->setProperty("u2-init-disable", true);
        if (!nub->attach(platform)) { stage(-13); break; }
        nub->registerService();
        OSSafeReleaseNULL(ranges); OSSafeReleaseNULL(range); OSSafeReleaseNULL(zero);
        stage(10);
        QcomDwc3Xdci *controller = OSTypeAlloc(QcomDwc3Xdci);
        if (!controller || !controller->init()) { stage(-14); break; }
        if (!controller->attach(nub)) { stage(-15); break; }
        const bool started = controller->start(nub);
        native_usb_stats[19] = started ? 1u : 0u;
        iceland_power_log("iceland-usb: AppleUSBXDCI start=%u stage=%d pwr=%lu\n",
                          started ? 1u : 0u, (int)native_usb_stats[0], (unsigned long)controller->getPowerState());
        if (!started) { stage(-16); break; }
        stage(11);
        gController = controller;
        gDeviceNub = nub;
        gActiveNub = nub;
        gRoleLock = IOLockAlloc();
        thread_t thread = nullptr;
        if (!gRoleLock || kernel_thread_start(roleThread, nullptr, &thread) != KERN_SUCCESS) { stage(-17); break; }
        thread_deallocate(thread);
        unsigned drSwap = 0;
        if (PE_parse_boot_argn("usb-dr-swap", &drSwap, sizeof drSwap) && drSwap) gDrSwapOpt = true;
        unsigned forced = 0;
        if (PE_parse_boot_argn("usb-host", &forced, sizeof forced) && forced) {
            if (kernel_thread_start(forceHostThread, reinterpret_cast<void *>((uintptr_t)forced), &thread) == KERN_SUCCESS)
                thread_deallocate(thread);
        }
        if (gVbusOn < 0 && !gUcsi.status_valid) gVbusOn = 1;
        cableChanged();
        stage(12);
        iceland_power_log("iceland-usb: READY stage=12 GSNPSID=0x%08x irqs=%u ucsi=(st=%d conn=%d partner=%d)\n",
                          (unsigned)native_usb_stats[1], (unsigned)native_usb_stats[11],
                          gUcsi.state, gUcsi.connected, gUcsi.partner);
    } while (false);
}

extern "C" void qcom_dwc3_diag(bool) {
    uint64_t elapsedSec = 0;
    for (;;) {
        const bool inHost = (gCoreRole == kRoleHost);
        const uint32_t stepSec = inHost ? 5u : (elapsedSec < 60u ? 10u : 30u);
        IOSleep(stepSec * 1000u);
        elapsedSec += stepSec;
        const uint32_t dsts = gGlobals.va ? gGlobals.va[0x70c / 4] : 0;
        const uint32_t dalepena = gGlobals.va ? gGlobals.va[0x720 / 4] : 0;
        const uint32_t gevnt = gGlobals.va ? gGlobals.va[0x40c / 4] : 0;
        volatile uint32_t *cb = gSmmu.va ? (gSmmu.va + (gSmmuPages + gSmmuBank) * 1024u) : nullptr;
        const uint32_t fsr = cb ? cb[0x58 / 4] : 0;
        IcelandSuperVoocTelemetry sv = {};
        const bool hasSv = (&iceland_supervooc_get_telemetry && iceland_supervooc_get_telemetry(&sv) == 0);
        const int otgSt = (&iceland_battmgr_otg_status) ? iceland_battmgr_otg_status() : -1;
        const int boostSt = (&iceland_battmgr_otg_boost_status) ? iceland_battmgr_otg_boost_status() : -1;
        if (gCoreRole == kRoleHost && gXhciRegs.va) {
            const uint32_t cap = ld32(gXhciRegs.va);
            const volatile uint32_t *op = gXhciRegs.va + (cap & 0xffu) / 4;
            uint32_t usbcmd = ld32(const_cast<volatile uint32_t *>(op));
            uint32_t usbsts = ld32(const_cast<volatile uint32_t *>(op + 1));
            uint32_t crcr   = ld32(const_cast<volatile uint32_t *>(op + 0x18 / 4));
            uint32_t p1     = ld32(const_cast<volatile uint32_t *>(op + 0x400 / 4));
            uint32_t pmsc1  = ld32(const_cast<volatile uint32_t *>(op + 0x404 / 4));
            uint32_t p2     = ld32(const_cast<volatile uint32_t *>(op + 0x410 / 4));
            const uint32_t rtsoff = ld32(gXhciRegs.va + 0x18 / 4) & ~0x1fu;
            uint32_t iman0 = 0, iman1 = 0;
            if (rtsoff && rtsoff + 0x80u <= 0x8000u) {
                volatile uint32_t *rt = gXhciRegs.va + rtsoff / 4;
                iman0 = ld32(rt + 0x20 / 4);
                iman1 = ld32(rt + 0x40 / 4);
            }
            auto readPortPwr = [](const char *cls, uint32_t &pwr, uint32_t &des) {
                pwr = 99u; des = 99u;
                if (OSDictionary *pm = IOService::serviceMatching(cls)) {
                    if (OSIterator *pi = IOService::getMatchingServices(pm)) {
                        if (IOService *ps = OSDynamicCast(IOService, pi->getNextObject())) {
                            pwr = (uint32_t)ps->getPowerState();
                            des = (uint32_t)ps->getDesiredPowerState();
                        }
                        pi->release();
                    }
                    pm->release();
                }
            };
            uint32_t p20Pwr = 99u, p20Des = 99u, p30Pwr = 99u, p30Des = 99u;
            readPortPwr("AppleUSB20XHCIPort", p20Pwr, p20Des);
            readPortPwr("AppleUSB30XHCIPort", p30Pwr, p30Des);
            OSDictionary *match = IOService::serviceMatching("IOUSBHostDevice");
            OSIterator *devs = match ? IOService::getMatchingServices(match) : nullptr;
            uint32_t cnt = 0, vp[4] = {};
            while (OSObject *o = devs ? devs->getNextObject() : nullptr) {
                IORegistryEntry *e = OSDynamicCast(IORegistryEntry, o);
                OSNumber *v = e ? OSDynamicCast(OSNumber, e->getProperty("idVendor")) : nullptr;
                OSNumber *p = e ? OSDynamicCast(OSNumber, e->getProperty("idProduct")) : nullptr;
                if (v && p && cnt < 4u) vp[cnt] = (v->unsigned32BitValue() << 16) | (p->unsigned32BitValue() & 0xffffu);
                ++cnt;
            }
            OSSafeReleaseNULL(devs); OSSafeReleaseNULL(match);
            const uint32_t hpwr = gHost ? (uint32_t)gHost->getPowerState() : 99u;
            iceland_power_log("iceland-usb: HOST t=%llus ss=%d irqs=%u sec=(%u,%u) pwr=%u p20=(%u,%u) p30=(%u,%u) cmd=0x%x sts=0x%x crcr=0x%x im=(0x%x,0x%x) p1=0x%x pmsc1=0x%x p2=0x%x devs=%u(%08x,%08x) vbus=%dmV otg=%d/%d wcd=(%u,%02x,%02x) fsr=0x%x ucsi=(st=%d c=%d p=%d u=%d)\n",
                              (unsigned long long)elapsedSec, gSuperSpeed ? 1 : 0,
                              (unsigned)native_usb_stats[11], (unsigned)gSecCalls, (unsigned)gSecPolls,
                              hpwr, p20Pwr, p20Des, p30Pwr, p30Des,
                              usbcmd, usbsts, crcr, iman0, iman1, p1, pmsc1, p2,
                              cnt, vp[0], vp[1], hasSv ? sv.vbus_mv : -1, otgSt, boostSt,
                              hasSv ? (unsigned)sv.wcd_ok : 0u, hasSv ? (unsigned)sv.wcd_en : 0u, hasSv ? (unsigned)sv.wcd_sel0 : 0u,
                              fsr, gUcsi.state, gUcsi.connected, gUcsi.partner, gUcsi.usb);
        } else {
            iceland_power_log("iceland-usb: diag t=%llus stg=%d role=%d irqs=%u pwrOn=%u DSTS=0x%08x EP=0x%x GEVNT=0x%08x vbus=%dmV otg=%d/%d wcd=%u fsr=0x%x ucsi=(st=%d v=0x%x c=%d p=%d u=%d)\n",
                              (unsigned long long)elapsedSec, (int)native_usb_stats[0], gCoreRole, (unsigned)native_usb_stats[11],
                              (unsigned)native_usb_stats[12], dsts, dalepena, gevnt,
                              hasSv ? sv.vbus_mv : -1, otgSt, boostSt, hasSv ? (unsigned)sv.wcd_ok : 0u, fsr,
                              gUcsi.state, gUcsi.version, gUcsi.connected, gUcsi.partner, gUcsi.usb);
        }
    }
}

extern "C" int iceland_usbh_ss_held(void) {
    return gQmpPhyUp ? 1 : 0;
}

extern "C" void iceland_usb_release_qmp_for_dp(void) {
    if (!gQmpPhyUp) return;
    iceland_power_log("iceland-usb: releasing QMP PHY to DisplayPort (switching DWC3 PIPE -> UTMI)\n");
    selectPipeClock(true);
    qmpUsb3PhyDown();
    gSuperSpeed = false;
}
