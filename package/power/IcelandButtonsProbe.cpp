// SPDX-License-Identifier: BSD-2-Clause-Patent
// OnePlus Pad 3 Pro (OPD2513 / SM8850P) Hardware Power & Volume Buttons via SPMI v8 PMIC Arbiter.
//
// Verified SM8850P / OPD2513 hardware facts (live.dts + upstream iceland + UniXNU-sheng ButtonProbe):
//   - arbiter@c400000 (qcom,canoe-spmi-pmic-arb, v8):
//       core=0x0c400000(0x3000), chnl_map=0x0c403000(0x8000), chnl_owner=0x0c42a000(0x8000),
//       obsrvr=0x0c4c0000(stride 0x20), chnls=0x0c900000(stride 0x200), bus0_intr=0x0c8c0000(0x10000)
//   - PDC (0x0b220000): pin 1 (level high) -> GIC SPI 745 + 1 = 746 -> INTID 778
//   - pmk8850@0 pon_hlos@1300 (SID 0, PPID 0x013):
//       pwrkey = bit 7 (0x80, Power), resin = bit 6 (0x40, Volume Up on OPD2513)
//   - pmh0101@1 pinctrl@8800 gpio6 (SID 1, PPID 0x18d):
//       vol_down = bit 0 active-low (Volume Down on OPD2513)
//
// Interrupt-driven on INTID 778 (with automatic fallback to observer polling if IRQ attach is unavailable)
// so GICD_ISENABLER keeps INTID 778 armed across platform sleep and power-key wake works cleanly.
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <kern/thread.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <stdint.h>

extern "C" {
void iceland_power_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void native_buttons_set_sink(void (*sink)(void *, uint32_t), void *context);
int armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *), void *context,
                      uint32_t *outIrq, uint64_t *outCount) __attribute__((weak_import));
void iceland_buttons_probe(void);
int iceland_buttons_sleep_check(void);
bool iceland_buttons_irq_ready(void);
void iceland_buttons_get_stats(uint32_t *irqs, uint32_t *foreign, uint32_t *spurious);
bool iceland_sleep_is_dark_charge(void) __attribute__((weak_import));
bool iceland_sleep_try_enter_dark_charge(void) __attribute__((weak_import));
void iceland_sleep_exit_dark_charge(const char *reason) __attribute__((weak_import));
}

namespace {
constexpr uint64_t kSpmiCore      = 0x0c400000ULL;
constexpr uint64_t kSpmiChnlMap   = 0x0c403000ULL;
constexpr uint64_t kSpmiChnlOwner = 0x0c42a000ULL;
constexpr uint64_t kSpmiObsrvr    = 0x0c4c0000ULL;
constexpr uint64_t kSpmiChnls     = 0x0c900000ULL;
constexpr uint64_t kSpmiBus0Intr  = 0x0c8c0000ULL;
constexpr uint64_t kPdcBase       = 0x0b220000ULL;

constexpr uint32_t kEe            = 0u;
constexpr uint32_t kMaxApids      = 8192u;
constexpr uint32_t kObsStride     = 0x20u;
constexpr uint32_t kChnlStride    = 0x200u;

constexpr uint32_t kCmdOff        = 0x00u;
constexpr uint32_t kStatusOff     = 0x08u;
constexpr uint32_t kWdata0Off     = 0x10u;
constexpr uint32_t kRdata0Off     = 0x18u;
constexpr uint32_t kAccEnableOff  = 0x100u;
constexpr uint32_t kIrqStatusOff  = 0x104u;
constexpr uint32_t kIrqClearOff   = 0x108u;

constexpr uint32_t kOpExtWritel   = 0u;
constexpr uint32_t kOpExtReadl    = 1u;

constexpr uint32_t kPdcPin        = 1u;
constexpr uint32_t kPdcVersionOff = 0x1000u;
constexpr uint32_t kPdcCfgOff     = 0x110u;
constexpr uint32_t kPdcBankOff    = 0x10u;
constexpr uint32_t kPdcLevelHigh  = 4u;
constexpr uint32_t kPdcEnable32   = 1u << 3;
constexpr uint32_t kSpmi0Intid    = 32u + 745u + kPdcPin; // INTID 778

constexpr uint32_t kPonPpid       = 0x013u; // pmk8850@0 pon_hlos@1300
constexpr uint32_t kVolDownPpid   = 0x18du; // pmh0101@1 gpio6 (0x88 + 5)

constexpr uint8_t kRegPerphType   = 0x04u;  // PON = 0x01, GPIO = 0x10
constexpr uint8_t kRegPerphSub    = 0x05u;  // PON HLOS = 0x09
constexpr uint8_t kRegRtSts       = 0x10u;
constexpr uint8_t kRegSetType     = 0x11u;
constexpr uint8_t kRegPolHigh     = 0x12u;
constexpr uint8_t kRegPolLow      = 0x13u;
constexpr uint8_t kRegLatchedClr  = 0x14u;
constexpr uint8_t kRegEnSet       = 0x15u;

constexpr uint8_t kPowerBit       = 1u << 7;
constexpr uint8_t kResinBit       = 1u << 6;
constexpr uint8_t kGpioBit        = 1u << 0;

// NativeHidInput Report 2 consumer button bits:
constexpr uint32_t kReportPower      = 1u << 1;
constexpr uint32_t kReportVolumeUp   = 1u << 2;
constexpr uint32_t kReportVolumeDown = 1u << 3;

struct Win { IOMemoryMap *map = nullptr; volatile uint32_t *va = nullptr; };

bool mapWin(Win &w, uint64_t base, uint64_t size) {
    IODeviceMemory *m = IODeviceMemory::withRange(base, size);
    w.map = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (m) m->release();
    w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}

Win gCore, gChnlMap, gChnlOwner, gObs, gChnls, gBus0Intr, gPdc;
uint32_t gApids = 0;
uint32_t gPdcVer = 0;
uint32_t gObsStride = kObsStride;
int gPonApid = -1;
int gVolDownApid = -1;
uint8_t gGpioType = 0;

volatile uint32_t gIrqMode = 0;       // 1 = INTID 778 attached, 0 = polling fallback
volatile uint32_t gEvents = 0;
volatile uint32_t gIrqCount = 0;
volatile uint32_t gForeignCleared = 0;
volatile uint32_t gSpuriousCount = 0;
volatile int gSwallowPower = 0;       // Set by sleep check: swallow wake press + its release
volatile int gWakeUserActive = 0;     // Set by sleep check: promote wake to full user-active

void (*volatile gSink)(void *, uint32_t) = nullptr;
void *volatile gSinkCtx = nullptr;

inline void barrier() { __asm__ volatile("dsb sy" ::: "memory"); }

inline volatile uint32_t *apidReg(uint32_t apid, uint32_t off) {
    return gChnls.va + ((uint64_t)apid * kChnlStride + off) / 4u;
}

int spmiObsRead8(int apid, uint8_t reg, uint8_t *out) {
    if (!gObs.va || apid < 0) return -3;
    volatile uint32_t *ch = gObs.va + ((uint64_t)kEe * 0x40000ULL + (uint64_t)(uint32_t)apid * gObsStride) / 4u;
    ch[kCmdOff / 4u] = (kOpExtReadl << 27) | ((uint32_t)reg << 4);
    barrier();
    for (unsigned i = 0; i < 20000u; ++i) {
        const uint32_t st = ch[kStatusOff / 4u];
        if (st & 1u) {
            if (st & 0xeu) return -2;
            *out = (uint8_t)(ch[kRdata0Off / 4u] & 0xffu);
            return 0;
        }
    }
    return -1;
}

int spmiWrite8(int apid, uint8_t reg, uint8_t val) {
    if (!gChnls.va || apid < 0) return -3;
    volatile uint32_t *ch = gChnls.va + ((uint64_t)(uint32_t)apid * kChnlStride) / 4u;
    ch[kWdata0Off / 4u] = val;
    ch[kCmdOff / 4u] = (kOpExtWritel << 27) | ((uint32_t)reg << 4);
    barrier();
    for (unsigned i = 0; i < 20000u; ++i) {
        const uint32_t st = ch[kStatusOff / 4u];
        if (st & 1u) return (st & 0xeu) ? -2 : 0;
    }
    return -1;
}

void maskPdcPin1() {
    if (!gPdc.va) return;
    if (gPdcVer >= 0x30200u) {
        gPdc.va[(kPdcCfgOff + 4u * kPdcPin) / 4u] = kPdcLevelHigh;
    } else {
        gPdc.va[(kPdcBankOff + 4u * (kPdcPin / 32u)) / 4u] &= ~(1u << (kPdcPin % 32u));
    }
    barrier();
}

bool enablePdcPin1() {
    if (!gPdc.va) return false;
    gPdcVer = gPdc.va[kPdcVersionOff / 4u];
    const uint32_t cfgIdx = (kPdcCfgOff + 4u * kPdcPin) / 4u;
    const uint32_t bankIdx = (kPdcBankOff + 4u * (kPdcPin / 32u)) / 4u;
    uint32_t rb = 0;
    bool ok = false;
    if (gPdcVer >= 0x30200u) {
        gPdc.va[cfgIdx] = kPdcEnable32 | kPdcLevelHigh;
        barrier();
        rb = gPdc.va[cfgIdx];
        ok = (rb & 0xfu) == (kPdcEnable32 | kPdcLevelHigh);
    } else {
        gPdc.va[cfgIdx] = kPdcLevelHigh;
        gPdc.va[bankIdx] |= (1u << (kPdcPin % 32u));
        barrier();
        rb = gPdc.va[cfgIdx];
        ok = ((rb & 7u) == kPdcLevelHigh) && ((gPdc.va[bankIdx] & (1u << (kPdcPin % 32u))) != 0u);
    }
    iceland_power_log("[buttons] PDC pin %u ver=0x%x cfg_rb=0x%x (%s)\n",
                      kPdcPin, gPdcVer, rb, ok ? "enabled" : "REFUSED");
    return ok;
}

// Configure peripheral for both-edge interrupts, clear any latched bits, enable peripheral & arbiter accumulator.
int armPeripheral(int apid, uint8_t bits) {
    for (unsigned attempt = 0; attempt < 4u; ++attempt) {
        uint8_t type = 0, high = 0, low = 0;
        int rc = spmiObsRead8(apid, kRegSetType, &type);
        if (!rc) rc = spmiObsRead8(apid, kRegPolHigh, &high);
        if (!rc) rc = spmiObsRead8(apid, kRegPolLow, &low);
        if (!rc) rc = spmiWrite8(apid, kRegSetType, (uint8_t)(type | bits));
        if (!rc) rc = spmiWrite8(apid, kRegPolHigh, (uint8_t)(high | bits));
        if (!rc) rc = spmiWrite8(apid, kRegPolLow, (uint8_t)(low | bits));
        if (!rc) rc = spmiWrite8(apid, kRegLatchedClr, bits);
        if (!rc) rc = spmiWrite8(apid, kRegEnSet, bits);
        if (!rc) {
            *apidReg((uint32_t)apid, kIrqClearOff) = 0xffu;
            *apidReg((uint32_t)apid, kAccEnableOff) = 1u;
            barrier();
            return 0;
        }
        IOSleep(25);
    }
    return -1;
}

// Primary interrupt handler on INTID 778 (PDC pin 1 -> GIC SPI 746).
// Clears foreign APIDs strictly via IRQ_CLEAR (never reading foreign registers to avoid SError).
void buttonsIrq(void *) {
    bool ours = false;
    const uint32_t eeWords = (0x1000u * kEe) / 4u;
    for (uint32_t word = 0; word * 32u < gApids; ++word) {
        uint32_t pending = gBus0Intr.va[eeWords + word];
        while (pending) {
            const int apid = (int)(word * 32u + (uint32_t)__builtin_ctz(pending));
            pending &= pending - 1u;
            if (apid != gPonApid && apid != gVolDownApid) {
                *apidReg((uint32_t)apid, kIrqClearOff) = 0xffu;
                __atomic_fetch_add(&gForeignCleared, 1u, __ATOMIC_RELAXED);
                continue;
            }
            const uint32_t status = *apidReg((uint32_t)apid, kIrqStatusOff);
            *apidReg((uint32_t)apid, kIrqClearOff) = status;
            if (status) (void)spmiWrite8(apid, kRegLatchedClr, (uint8_t)status);
            ours = true;
        }
    }
    barrier();

    static uint32_t stormCount = 0;
    static uint64_t stormWindowStart = 0;
    if (!ours) {
        __atomic_fetch_add(&gSpuriousCount, 1u, __ATOMIC_RELAXED);
        uint64_t now = 0, freq = 0;
        __asm__ volatile("mrs %0, cntpct_el0" : "=r"(now));
        __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(freq));
        if (!freq) freq = 19200000ULL;
        if (stormWindowStart == 0ULL || (now - stormWindowStart) >= freq) {
            stormWindowStart = now;
            stormCount = 1u;
        } else if (++stormCount >= 1000u) {
            maskPdcPin1();
            __atomic_store_n(&gIrqMode, 0u, __ATOMIC_RELEASE);
            __atomic_fetch_add(&gEvents, 1u, __ATOMIC_RELEASE);
            thread_wakeup((event_t)&gEvents);
        }
        return;
    }
    stormCount = 0;
    stormWindowStart = 0;
    __atomic_fetch_add(&gIrqCount, 1u, __ATOMIC_RELAXED);
    __atomic_fetch_add(&gEvents, 1u, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&gEvents);
}

int swallowPowerState(int *pending, int pressed) {
    if (!*pending) return pressed;
    if (!pressed) *pending = 0;
    return 0;
}

uint32_t sampleButtons(bool allowSleep, bool &rawPowerOut) {
    uint32_t mask = 0;
    rawPowerOut = false;
    uint8_t prt = 0;
    if (spmiObsRead8(gPonApid, kRegRtSts, &prt) == 0) {
        rawPowerOut = (prt & kPowerBit) != 0;
        if (rawPowerOut && allowSleep) mask |= kReportPower;
        if (prt & kResinBit) mask |= kReportVolumeUp;
    }
    if (gVolDownApid >= 0 && gGpioType == 0x10u) {
        uint8_t grt = 0xffu;
        if (spmiObsRead8(gVolDownApid, kRegRtSts, &grt) == 0 && !(grt & kGpioBit)) {
            mask |= kReportVolumeDown;
        }
    }
    return mask;
}

bool setupHardware() {
    if (!mapWin(gCore, kSpmiCore, 0x3000) ||
        !mapWin(gChnlMap, kSpmiChnlMap, 0x8000) ||
        !mapWin(gChnlOwner, kSpmiChnlOwner, 0x8000) ||
        !mapWin(gBus0Intr, kSpmiBus0Intr, 0x10000) ||
        !mapWin(gPdc, kPdcBase, 0x2000)) {
        iceland_power_log("[buttons] SPMI/PDC MMIO map failed\n");
        return false;
    }

    const uint32_t ver = gCore.va[0];
    const uint32_t feat = gCore.va[1];
    gApids = feat & 0x1fffu;
    if (ver < 0x80000000u || ver >= 0x90000000u || gApids == 0 || gApids > kMaxApids || gApids * 4u > 0x8000u) {
        iceland_power_log("[buttons] unexpected SPMI arbiter ver=0x%08x apids=%u\n", ver, gApids);
        return false;
    }

    for (uint32_t a = 0; a < gApids; ++a) {
        const uint32_t m = gChnlMap.va[a];
        if (!(m & 0x80000000u)) continue;
        const uint32_t ppid = m & 0x1fffu;
        const uint32_t owner = gChnlOwner.va[a] & 0x7u;
        if (owner != kEe) continue;
        if (ppid == kPonPpid) gPonApid = (int)a;
        if (ppid == kVolDownPpid) gVolDownApid = (int)a;
    }

    iceland_power_log("[buttons] SPMI v8 ver=0x%08x apids=%u pon_apid=%d voldown_apid=%d\n",
                      ver, gApids, gPonApid, gVolDownApid);
    if (gPonApid < 0) return false;

    if (!mapWin(gObs, kSpmiObsrvr, 0x40000) ||
        !mapWin(gChnls, kSpmiChnls, (uint64_t)gApids * kChnlStride)) {
        iceland_power_log("[buttons] SPMI obsrvr/chnls map failed\n");
        return false;
    }

    uint8_t ptype = 0, psub = 0, ponRt = 0, gpioRt = 0xff;
    if (spmiObsRead8(gPonApid, kRegPerphType, &ptype) != 0 ||
        spmiObsRead8(gPonApid, kRegPerphSub, &psub) != 0 ||
        ptype != 0x01u || psub != 0x09u) {
        iceland_power_log("[buttons] PON identity mismatch (type=0x%02x sub=0x%02x)\n", ptype, psub);
        return false;
    }
    (void)spmiObsRead8(gPonApid, kRegRtSts, &ponRt);
    if (gVolDownApid >= 0) {
        (void)spmiObsRead8(gVolDownApid, kRegPerphType, &gGpioType);
        (void)spmiObsRead8(gVolDownApid, kRegRtSts, &gpioRt);
    }

    // Attempt interrupt-driven setup via INTID 778 (PDC pin 1 -> GIC SPI 746).
    bool irqOk = false;
    if (armPeripheral(gPonApid, kPowerBit | kResinBit) == 0 &&
        (gVolDownApid < 0 || gGpioType != 0x10u || armPeripheral(gVolDownApid, kGpioBit) == 0) &&
        enablePdcPin1() &&
        armcpu_spi_attach != nullptr) {
        int rc = kIOReturnNotReady;
        for (unsigned tries = 0; tries <= 240u; ++tries) {
            rc = armcpu_spi_attach(kSpmi0Intid, false, buttonsIrq, nullptr, nullptr, nullptr);
            if (rc != kIOReturnNotReady) break;
            IOSleep(250);
        }
        if (rc == kIOReturnSuccess) {
            __atomic_store_n(&gIrqMode, 1u, __ATOMIC_RELEASE);
            irqOk = true;
        } else {
            maskPdcPin1();
            iceland_power_log("[buttons] armcpu_spi_attach(%u) failed rc=0x%x; falling back to polling\n",
                              kSpmi0Intid, (unsigned)rc);
        }
    } else {
        iceland_power_log("[buttons] SPMI IRQ setup unavailable; falling back to polling\n");
    }

    iceland_power_log("[buttons] READY mode=%s intid=%u pon_rt=0x%02x gpio_type=0x%02x gpio_rt=0x%02x\n",
                      irqOk ? "IRQ" : "POLL", kSpmi0Intid, ponRt, gGpioType, gpioRt);
    return true;
}

void buttonsWorker(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "iceland buttons");
    IOSleep(1500);
    if (!setupHardware()) {
        thread_terminate(current_thread());
        return;
    }

    unsigned btnSleep = 0, platSleep = 0;
    (void)PE_parse_boot_argn("buttons-sleep", &btnSleep, sizeof btnSleep);
    (void)PE_parse_boot_argn("platform-sleep", &platSleep, sizeof platSleep);
    const bool allowSleep = (btnSleep != 0u) || (platSleep == 1u);

    uint64_t powerHoldDelta = 0, powerHoldUntil = 0;
    nanoseconds_to_absolutetime(420ULL * NSEC_PER_MSEC, &powerHoldDelta);

    uint32_t seen = __atomic_load_n(&gEvents, __ATOMIC_ACQUIRE);
    uint32_t lastMask = 0;
    bool lastRawPower = false;

    for (;;) {
        if (__atomic_exchange_n(&gWakeUserActive, 0, __ATOMIC_ACQ_REL)) {
            if (IOPMrootDomain *root = IOService::getPMRootDomain()) {
                root->requestUserActive(root, "iceland power key");
            }
        }

        bool rawPower = false;
        uint32_t mask = sampleButtons(allowSleep, rawPower);

        const bool freshPowerPress = rawPower && !lastRawPower;
        if (rawPower != lastRawPower) {
            lastRawPower = rawPower;
            if (rawPower && !allowSleep) {
                iceland_power_log("[buttons] power key pressed (sleep gated off; pass platform-sleep=1 or buttons-sleep=1)\n");
            }
        }

        int swallow = __atomic_load_n(&gSwallowPower, __ATOMIC_ACQUIRE);
        if (allowSleep && !swallow && freshPowerPress) {
            if (iceland_sleep_is_dark_charge && iceland_sleep_is_dark_charge()) {
                if (iceland_sleep_exit_dark_charge) iceland_sleep_exit_dark_charge("power key");
                swallow = 1;
                __atomic_store_n(&gSwallowPower, swallow, __ATOMIC_RELEASE);
            } else if (iceland_sleep_try_enter_dark_charge && iceland_sleep_try_enter_dark_charge()) {
                swallow = 1;
                __atomic_store_n(&gSwallowPower, swallow, __ATOMIC_RELEASE);
            }
        }
        if (swallow) {
            if (!swallowPowerState(&swallow, rawPower ? 1 : 0)) mask &= ~kReportPower;
            __atomic_store_n(&gSwallowPower, swallow, __ATOMIC_RELEASE);
            powerHoldUntil = 0;
        }

        // macOS loginwindow ignores power presses <350 ms; extend a brief tap to 420 ms so short press sleeps.
        const uint64_t nowAbs = mach_absolute_time();
        if (allowSleep && !swallow) {
            if ((mask & kReportPower) && !(lastMask & kReportPower)) {
                powerHoldUntil = nowAbs + powerHoldDelta;
            } else if (!(mask & kReportPower) && (lastMask & kReportPower) && powerHoldUntil && nowAbs < powerHoldUntil) {
                mask |= kReportPower;
            } else if (!(mask & kReportPower) || nowAbs >= powerHoldUntil) {
                if (!(mask & kReportPower)) powerHoldUntil = 0;
            }
        }

        if (mask != lastMask) {
            lastMask = mask;
            void (*sink)(void *, uint32_t) = __atomic_load_n(&gSink, __ATOMIC_ACQUIRE);
            if (sink) sink(gSinkCtx, mask);
            iceland_power_log("[buttons] key mask=0x%x (pwr=%u vol+=%u vol-=%u irq=%u)\n",
                              mask, (mask & kReportPower) ? 1u : 0u,
                              (mask & kReportVolumeUp) ? 1u : 0u,
                              (mask & kReportVolumeDown) ? 1u : 0u,
                              __atomic_load_n(&gIrqMode, __ATOMIC_ACQUIRE));
        }

        if (__atomic_load_n(&gIrqMode, __ATOMIC_ACQUIRE) != 0u) {
            if (powerHoldUntil && (lastMask & kReportPower) && !rawPower) {
                assert_wait_deadline((event_t)&gEvents, THREAD_UNINT, powerHoldUntil);
            } else {
                assert_wait((event_t)&gEvents, THREAD_UNINT);
            }
            if (__atomic_load_n(&gEvents, __ATOMIC_ACQUIRE) != seen) {
                clear_wait(current_thread(), THREAD_AWAKENED);
            } else {
                thread_block(THREAD_CONTINUE_NULL);
            }
            seen = __atomic_load_n(&gEvents, __ATOMIC_ACQUIRE);
        } else {
            IOSleep(50);
        }
    }
}
}  // namespace

// Platform sleep check (called on boot core alone, interrupts masked, secondary cores off):
// Returns 1 if power key pressed (latched or real-time) and leaves it latched for buttonsIrq on wake
// while marking gSwallowPower + gWakeUserActive. Clears all other APIDs so the level line drops.
extern "C" int iceland_buttons_sleep_check(void) {
    if (__atomic_load_n(&gIrqMode, __ATOMIC_ACQUIRE) == 0u || gPonApid < 0 || !gBus0Intr.va) return 0;
    int wake = 0;
    const uint32_t eeWords = (0x1000u * kEe) / 4u;
    for (uint32_t word = 0; word * 32u < gApids; ++word) {
        uint32_t pending = gBus0Intr.va[eeWords + word];
        while (pending) {
            const int apid = (int)(word * 32u + (uint32_t)__builtin_ctz(pending));
            pending &= pending - 1u;
            if (apid != gPonApid && apid != gVolDownApid) {
                *apidReg((uint32_t)apid, kIrqClearOff) = 0xffu;
                __atomic_fetch_add(&gForeignCleared, 1u, __ATOMIC_RELAXED);
                continue;
            }
            const uint32_t status = *apidReg((uint32_t)apid, kIrqStatusOff);
            if (apid == gPonApid) {
                uint8_t rt = 0;
                (void)spmiObsRead8(gPonApid, kRegRtSts, &rt);
                if (((status | rt) & kPowerBit) != 0u) {
                    wake = 1;
                    continue;
                }
            }
            *apidReg((uint32_t)apid, kIrqClearOff) = status;
            if (status) (void)spmiWrite8(apid, kRegLatchedClr, (uint8_t)status);
        }
    }
    barrier();
    if (wake) {
        __atomic_store_n(&gSwallowPower, 1, __ATOMIC_RELEASE);
        __atomic_store_n(&gWakeUserActive, 1, __ATOMIC_RELEASE);
    }
    return wake;
}

extern "C" bool iceland_buttons_irq_ready(void) {
    return __atomic_load_n(&gIrqMode, __ATOMIC_ACQUIRE) != 0u;
}

extern "C" void iceland_buttons_get_stats(uint32_t *irqs, uint32_t *foreign, uint32_t *spurious) {
    if (irqs) *irqs = __atomic_load_n(&gIrqCount, __ATOMIC_RELAXED);
    if (foreign) *foreign = __atomic_load_n(&gForeignCleared, __ATOMIC_RELAXED);
    if (spurious) *spurious = __atomic_load_n(&gSpuriousCount, __ATOMIC_RELAXED);
}

extern "C" void native_buttons_set_sink(void (*sink)(void *, uint32_t), void *context) {
    gSinkCtx = context;
    __atomic_store_n(&gSink, sink, __ATOMIC_RELEASE);
}

extern "C" void iceland_buttons_probe(void) {
    unsigned enabled = 0;
    if (!PE_parse_boot_argn("buttons", &enabled, sizeof enabled) || enabled == 0u) return;
    thread_t th = nullptr;
    if (kernel_thread_start(buttonsWorker, nullptr, &th) == KERN_SUCCESS) {
        thread_deallocate(th);
    }
}
