// SPDX-License-Identifier: BSD-2-Clause-Patent
// OnePlus Pad 3 Pro (OPD2513 / SM8850P) Dual KTZ8869 12-bit Backlight Driver (AppleARMBacklight).
//
// Hardware facts (verified from OPD2513 devicetree and upstream iceland):
//   - Master KTZ8869 @ I2C 0x11 on i2c14 (QUP3 SE1): TLMM SDA=GPIO 8, SCL=GPIO 9 (2 mA, pull-up)
//   - Slave  KTZ8869 @ I2C 0x11 on i2c15 (QUP3 SE2): TLMM SDA=GPIO 12, SCL=GPIO 13 (2 mA, pull-up)
//   - Enable line (GPIO 1) and LCD bias/boost/string registers are left untouched as ABL configured them.
//   - Registers written:
//       0x04 BL_BRT_LSB       = level & 0x0f       (12-bit KTZ8869 layout)
//       0x05 BL_BRT_MSB       = (level >> 4) & 0xff
//       0x01 BACKLIGHT_ENABLE = 0x01 (on) / 0x00 (off)
//   - Manual range: 0..3542 (stock manual ceiling; hardware max 4095; default 1417).
//
// Bus transport: open-drain bit-banged I2C over TLMM GPIOs (~100 kHz with clock-stretching support)
// so QUP3 clocks/engines are never disturbed and transfers remain reliable across s2idle sleep/wake.
//
// macOS integration (modeled on UniXNU-sheng/package/AppleARMBacklight.cpp + LidClamshell.h):
//   - Conforms to AppleARMBacklight (arm64e getMetaClass impersonation) with calibration & marketing
//     tables + force-brightness-control + NativeSandboxGrantProcess for CoreBrightness/WindowServer.
//   - Display sleep (NativeLegacyDisplay setPowerState(0)) and system sleep (kIOMessageSystemWillSleep)
//     turn both KTZ8869 ICs off while preserving the requested brightness level.
//   - On system wake (kIOMessageSystemHasPoweredOn), the panel stays dark until the display presents
//     2 new frames (native_legacy_swapstat copies + flips + latches) or 1500 ms (600 ms blind).
#include <IOKit/IOService.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOTimerEventSource.h>
#include <IOKit/IOPlatformExpert.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSSymbol.h>
#include <mach/kmod.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

extern "C" {
#include "LidClamshell.h"
extern kmod_info_t g_kernel_kmod_info;
extern volatile uint32_t native_legacy_swapstat[16] __attribute__((weak_import));
int iceland_dpu_ubwc_live_test(uint64_t user_va, uint32_t size, uint32_t static_val,
                               uint32_t unpack_val, uint32_t hold_ms, char *out, uint32_t out_sz)
    __attribute__((weak_import));
int iceland_dpu_ubwc_reg(uint64_t lin_va, uint32_t lin_sz, uint64_t comp_va, uint32_t comp_sz)
    __attribute__((weak_import));
void iceland_dpu_ubwc_set_op(uint32_t op) __attribute__((weak_import));
void iceland_dpu_ubwc_stat(char *out, uint32_t out_sz) __attribute__((weak_import));
void iceland_dpu_dfps_stat(char *out, uint32_t out_sz) __attribute__((weak_import));
int iceland_dpu_dfps_set(uint32_t hz) __attribute__((weak_import));
void iceland_power_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void iceland_backlight_static_init(void) __asm__("__GLOBAL__sub_I_IcelandBacklight.cpp");
void iceland_backlight_probe(void);
void iceland_backlight_sleep(bool dark);
void iceland_backlight_display_power(bool on);
}

namespace {
constexpr uint64_t kTlmmBase        = 0x0f100000ULL;
constexpr uint64_t kTlmmSize        = 0x10000ULL; // GPIO 0..15
constexpr uint32_t kPinStride       = 0x1000u;
constexpr uint32_t kPinCtlOff       = 0x0u;
constexpr uint32_t kPinIoOff        = 0x4u;
constexpr uint32_t kCtlOe           = 1u << 9;
constexpr uint32_t kCtlEgpioPresent = 1u << 11;
constexpr uint32_t kCtlEgpioEnable  = 1u << 12;
constexpr uint32_t kPullUp          = 3u;

constexpr uint8_t  kKtzAddr         = 0x11u;
constexpr uint8_t  kRegDeviceId     = 0x00u;
constexpr uint8_t  kRegBlEnable     = 0x01u;
constexpr uint8_t  kRegBrtLsb       = 0x04u;
constexpr uint8_t  kRegBrtMsb       = 0x05u;

constexpr uint32_t kMaxLevel        = 3542u; // Stock manual ceiling (12-bit KTZ8869)
constexpr uint32_t kDefaultLevel    = 1417u;
constexpr uint32_t kMinNits         = 2u;
constexpr uint32_t kMidNits         = 180u;
constexpr uint32_t kMaxNits         = 600u;
constexpr uint32_t kStepMs          = 16u;

struct I2cBus {
    const char *name;
    uint32_t sda;
    uint32_t scl;
};

constexpr I2cBus kBuses[2] = {
    { "master(i2c14)", 8u,  9u  },
    { "slave(i2c15)",  12u, 13u },
};

IOMemoryMap *gTlmmMap = nullptr;
volatile uint8_t *gTlmmVa = nullptr;
IOLock *gBusLock = nullptr;
uint64_t gQuarterTicks = 0;
uint64_t gStretchLimitTicks = 0;
bool gIcUsable[2] = { false, false };
int32_t gInitLevel[2] = { -1, -1 };
int32_t gLastShown = -1;
uint32_t gWriteCount = 0;
uint32_t gWriteErrors = 0;

volatile uint64_t gRequest = 0;
volatile uint32_t gSystemAsleep = 0;
volatile uint32_t gDisplayOff = 0;
volatile uint32_t gClamshellDark = 0;
volatile uint32_t gWaking = 0;
volatile uint32_t gWakeFrames = 0;
volatile uint64_t gWakeAt = 0;
volatile uint32_t gCurrentLevel = kDefaultLevel;

IOTimerEventSource *volatile gPowerTimer = nullptr;
IOTimerEventSource *volatile gWakeTimer = nullptr;

inline volatile uint32_t *pinCtl(uint32_t pin) {
    return reinterpret_cast<volatile uint32_t *>(gTlmmVa + (uintptr_t)pin * kPinStride + kPinCtlOff);
}
inline volatile uint32_t *pinIo(uint32_t pin) {
    return reinterpret_cast<volatile uint32_t *>(gTlmmVa + (uintptr_t)pin * kPinStride + kPinIoOff);
}
inline void barrier() { __asm__ volatile("dsb sy" ::: "memory"); }

inline void quarterWait() {
    const uint64_t until = mach_absolute_time() + gQuarterTicks;
    while (mach_absolute_time() < until) {
        __asm__ volatile("yield" ::: "memory");
    }
}

inline void driveLine(uint32_t pin, bool high) {
    volatile uint32_t *ctl = pinCtl(pin);
    uint32_t v = *ctl;
    *ctl = high ? (v & ~kCtlOe) : (v | kCtlOe);
    (void)*ctl;
}

inline bool readLine(uint32_t pin) {
    return (*pinIo(pin) & 1u) != 0;
}

bool sclHigh(const I2cBus &b) {
    const uint64_t start = mach_absolute_time();
    driveLine(b.scl, true);
    while (!readLine(b.scl)) {
        if (mach_absolute_time() - start > gStretchLimitTicks) return false;
    }
    quarterWait();
    return true;
}

void setupBusPins(const I2cBus &b) {
    const uint32_t pins[2] = { b.sda, b.scl };
    for (uint32_t pin : pins) {
        uint32_t saved = *pinCtl(pin);
        *pinIo(pin) = 0u; // Output value stays 0; open-drain toggles OE only
        uint32_t v = (saved & ~0x3ffu) | kPullUp; // func=0 (GPIO), drv=0 (2 mA), pull-up, input
        if (v & kCtlEgpioPresent) v |= kCtlEgpioEnable;
        *pinCtl(pin) = v;
    }
    barrier();
}

void i2cStart(const I2cBus &b) {
    driveLine(b.sda, true);
    (void)sclHigh(b);
    driveLine(b.sda, false);
    quarterWait();
    driveLine(b.scl, false);
    quarterWait();
}

void i2cStop(const I2cBus &b) {
    driveLine(b.sda, false);
    quarterWait();
    (void)sclHigh(b);
    driveLine(b.sda, true);
    quarterWait();
}

bool i2cOut(const I2cBus &b, uint8_t byte) {
    for (int bit = 7; bit >= 0; --bit) {
        driveLine(b.sda, ((byte >> bit) & 1u) != 0);
        quarterWait();
        if (!sclHigh(b)) return false;
        driveLine(b.scl, false);
        quarterWait();
    }
    driveLine(b.sda, true);
    quarterWait();
    if (!sclHigh(b)) return false;
    const bool ack = !readLine(b.sda);
    driveLine(b.scl, false);
    quarterWait();
    return ack;
}

uint8_t i2cIn(const I2cBus &b, bool ack) {
    uint8_t byte = 0;
    driveLine(b.sda, true);
    for (int bit = 7; bit >= 0; --bit) {
        quarterWait();
        (void)sclHigh(b);
        byte = (uint8_t)((byte << 1) | (readLine(b.sda) ? 1u : 0u));
        driveLine(b.scl, false);
        quarterWait();
    }
    driveLine(b.sda, !ack);
    quarterWait();
    (void)sclHigh(b);
    driveLine(b.scl, false);
    quarterWait();
    driveLine(b.sda, true);
    return byte;
}

bool ktzWriteReg(const I2cBus &b, uint8_t reg, uint8_t val) {
    i2cStart(b);
    const bool ok = i2cOut(b, (uint8_t)(kKtzAddr << 1)) && i2cOut(b, reg) && i2cOut(b, val);
    i2cStop(b);
    return ok;
}

bool ktzReadReg(const I2cBus &b, uint8_t reg, uint8_t *val) {
    i2cStart(b);
    bool ok = i2cOut(b, (uint8_t)(kKtzAddr << 1)) && i2cOut(b, reg);
    if (ok) {
        i2cStart(b);
        ok = i2cOut(b, (uint8_t)((kKtzAddr << 1) | 1u));
        if (ok) *val = i2cIn(b, false);
    }
    i2cStop(b);
    return ok;
}

bool ktzReadState(unsigned idx, uint8_t *id, uint8_t *en, uint32_t *lvl) {
    uint8_t lsb = 0, msb = 0;
    const bool ok = ktzReadReg(kBuses[idx], kRegDeviceId, id) &&
                    ktzReadReg(kBuses[idx], kRegBlEnable, en) &&
                    ktzReadReg(kBuses[idx], kRegBrtLsb, &lsb) &&
                    ktzReadReg(kBuses[idx], kRegBrtMsb, &msb);
    *lvl = ((uint32_t)msb << 4) | (lsb & 0x0fu);
    return ok;
}

uint32_t shownFrames(bool &counted) {
    counted = (&native_legacy_swapstat != nullptr) && (native_legacy_swapstat[0] != 0u);
    return counted ? (native_legacy_swapstat[7] + native_legacy_swapstat[9] + native_legacy_swapstat[10]) : 0u;
}

bool applyHardwareLevel(uint32_t requested, bool force) {
    if (!gTlmmVa || !gBusLock) return false;
    if (requested > kMaxLevel) requested = kMaxLevel;
    const bool dark = (__atomic_load_n(&gSystemAsleep, __ATOMIC_ACQUIRE) != 0u) ||
                      (__atomic_load_n(&gDisplayOff, __ATOMIC_ACQUIRE) != 0u) ||
                      (__atomic_load_n(&gClamshellDark, __ATOMIC_ACQUIRE) != 0u);
    const uint32_t shown = dark ? 0u : requested;

    IOLockLock(gBusLock);
    if (!force && gLastShown == (int32_t)shown) {
        IOLockUnlock(gBusLock);
        return true;
    }
    bool ok = true;
    const uint8_t lsb = (uint8_t)(shown & 0x0fu);
    const uint8_t msb = (uint8_t)((shown >> 4) & 0xffu);
    const uint8_t en = shown ? 0x01u : 0x00u;
    for (unsigned i = 0; i < 2u; ++i) {
        if (!gIcUsable[i]) continue;
        bool icOk = ktzWriteReg(kBuses[i], kRegBrtLsb, lsb) &&
                    ktzWriteReg(kBuses[i], kRegBrtMsb, msb) &&
                    ktzWriteReg(kBuses[i], kRegBlEnable, en);
        if (icOk && gWriteCount < 4u) {
            uint8_t rbLsb = 0, rbMsb = 0, rbEn = 0;
            bool rbOk = ktzReadReg(kBuses[i], kRegBrtLsb, &rbLsb) &&
                        ktzReadReg(kBuses[i], kRegBrtMsb, &rbMsb) &&
                        ktzReadReg(kBuses[i], kRegBlEnable, &rbEn);
            uint32_t rbLvl = ((uint32_t)rbMsb << 4) | (rbLsb & 0x0fu);
            if (!rbOk || rbLvl != shown || (rbEn & 1u) != en) {
                icOk = ktzWriteReg(kBuses[i], kRegBrtLsb, lsb) &&
                       ktzWriteReg(kBuses[i], kRegBrtMsb, msb) &&
                       ktzWriteReg(kBuses[i], kRegBlEnable, en);
            }
        }
        ok &= icOk;
    }
    gWriteCount++;
    if (ok) gLastShown = (int32_t)shown;
    else gWriteErrors++;
    IOLockUnlock(gBusLock);
    return ok;
}
}  // namespace

class IcelandBacklight : public IOService {
    OSDeclareDefaultStructors(IcelandBacklight)
    IOWorkLoop *loop = nullptr;
    IOTimerEventSource *fade = nullptr, *reqTimer = nullptr, *powerTimer = nullptr, *wakeTimer = nullptr;
    uint32_t level = kDefaultLevel, from = kDefaultLevel, to = kDefaultLevel, lastLitLevel = kDefaultLevel;
    uint64_t startAbs = 0, periodAbs = 0;
    bool published = false;
    uint32_t setCount = 0;

    static inline const OSMetaClass *gAppleClass = nullptr;
    static inline bool gImpersonating = false;

    static uint64_t nowAbs() { return mach_absolute_time(); }

    void applyCurrent(bool force = false) {
        if (level > 0u) lastLitLevel = level;
        __atomic_store_n(&gCurrentLevel, level, __ATOMIC_RELEASE);
        (void)applyHardwareLevel(level, force);
    }

    static void reqFired(OSObject *owner, IOTimerEventSource *) {
        IcelandBacklight *self = static_cast<IcelandBacklight *>(owner);
        if (!self) return;
        uint64_t r = __atomic_exchange_n(&gRequest, 0ULL, __ATOMIC_ACQ_REL);
        if (r >> 63) self->beginFade((uint32_t)((r >> 16) & 0xffffu), (uint32_t)(r & 0xffffu));
    }

    static void powerFired(OSObject *owner, IOTimerEventSource *) {
        IcelandBacklight *self = static_cast<IcelandBacklight *>(owner);
        if (!self || !self->published) return;
        self->applyCurrent(true);
    }

    static void wakeFired(OSObject *owner, IOTimerEventSource *sender) {
        IcelandBacklight *self = static_cast<IcelandBacklight *>(owner);
        if (!self || !__atomic_load_n(&gWaking, __ATOMIC_ACQUIRE)) return;
        bool counted = false;
        const uint32_t frames = shownFrames(counted);
        uint64_t ns = 0;
        absolutetime_to_nanoseconds(nowAbs() - __atomic_load_n(&gWakeAt, __ATOMIC_ACQUIRE), &ns);
        const uint64_t ms = ns / NSEC_PER_MSEC;
        const uint32_t baseFrames = __atomic_load_n(&gWakeFrames, __ATOMIC_ACQUIRE);
        if (!lid_backlight_wake_ready(counted, baseFrames, frames, ms)) {
            sender->setTimeoutMS(20);
            return;
        }
        __atomic_store_n(&gWaking, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gSystemAsleep, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gDisplayOff, 0u, __ATOMIC_RELEASE);
        if (self->level == 0u) {
            self->level = self->from = self->to = (self->lastLitLevel > 0u) ? self->lastLitLevel : kDefaultLevel;
            self->publishParams(self->level);
        }
        iceland_power_log("[backlight] wake restore after %llu ms (%u new frames%s) -> level=%u\n",
                          (unsigned long long)ms, frames - baseFrames,
                          counted ? "" : ", blind timeout", self->level);
        if (self->published) self->applyCurrent(true);
    }

    static void fadeStep(OSObject *owner, IOTimerEventSource *sender) {
        IcelandBacklight *self = static_cast<IcelandBacklight *>(owner);
        if (!self) return;
        const uint64_t elapsed = nowAbs() - self->startAbs;
        uint32_t next = self->to;
        if (elapsed < self->periodAbs) {
            next = (uint32_t)((int64_t)self->from +
                              ((int64_t)self->to - (int64_t)self->from) * (int64_t)elapsed / (int64_t)self->periodAbs);
        }
        if (next != self->level) {
            self->level = next;
            self->applyCurrent(false);
        }
        if (next != self->to) sender->setTimeoutMS(kStepMs);
    }

    void beginFade(uint32_t goal, uint32_t ms) {
        fade->cancelTimeout();
        if (ms == 0u) {
            level = from = to = goal;
            applyCurrent(false);
            return;
        }
        from = level;
        to = goal;
        startAbs = nowAbs();
        nanoseconds_to_absolutetime((uint64_t)ms * NSEC_PER_MSEC, &periodAbs);
        fadeStep(this, fade);
    }

    void publishParams(uint32_t val) {
        OSDictionary *brt = OSDictionary::withCapacity(3);
        OSDictionary *mn = OSDictionary::withCapacity(3);
        OSDictionary *params = OSDictionary::withCapacity(2);
        OSNumber *nMin = OSNumber::withNumber(0ULL, 32);
        OSNumber *nMax = OSNumber::withNumber(kMaxLevel, 32);
        OSNumber *nCur = OSNumber::withNumber(val, 32);
        OSNumber *mMin = OSNumber::withNumber(kMinNits * 1000ULL, 32);
        OSNumber *mMax = OSNumber::withNumber(kMaxNits * 1000ULL, 32);
        OSNumber *mCur = OSNumber::withNumber((uint64_t)val * kMaxNits * 1000ULL / kMaxLevel, 32);
        if (brt && mn && params && nMin && nMax && nCur && mMin && mMax && mCur) {
            brt->setObject("min", nMin); brt->setObject("max", nMax); brt->setObject("value", nCur);
            mn->setObject("min", mMin); mn->setObject("max", mMax); mn->setObject("value", mCur);
            params->setObject("brightness", brt);
            params->setObject("BrightnessMilliNits", mn);
            setProperty("IODisplayParameters", params);
        }
        OSSafeReleaseNULL(nMin); OSSafeReleaseNULL(nMax); OSSafeReleaseNULL(nCur);
        OSSafeReleaseNULL(mMin); OSSafeReleaseNULL(mMax); OSSafeReleaseNULL(mCur);
        OSSafeReleaseNULL(brt); OSSafeReleaseNULL(mn); OSSafeReleaseNULL(params);
    }

    void publishCalibration() {
        const int32_t table[3] = { (int32_t)(kMinNits << 16), (int32_t)(kMidNits << 16), (int32_t)(kMaxNits << 16) };
        if (OSData *d = OSData::withBytes(table, sizeof(table))) { setProperty("backlight-marketing-table", d); d->release(); }
        if (OSData *d = OSData::withBytes(&table[2], sizeof(table[2]))) { setProperty("LmaxProduct", d); d->release(); }
        if (OSNumber *n = OSNumber::withNumber(kMinNits, 32)) { setProperty("LminProduct", n); n->release(); }
        if (OSNumber *n = OSNumber::withNumber(kMidNits, 32)) { setProperty("LmidProduct", n); n->release(); }
        OSDictionary *cal = OSDictionary::withCapacity(6);
        if (cal) {
            const struct { const char *k; uint32_t v; } f[] = {
                {"lMinProduct", kMinNits}, {"lMidProduct", kMidNits}, {"lMaxProduct", kMaxNits},
                {"lMinPanel",   kMinNits}, {"lMidPanel",   kMidNits}, {"lMaxPanel",   kMaxNits},
            };
            for (const auto &it : f) {
                if (OSNumber *n = OSNumber::withNumber((uint64_t)it.v << 16, 32)) {
                    cal->setObject(it.k, n);
                    n->release();
                }
            }
            setProperty("backlight-calibration-parameters", cal);
            cal->release();
        }
    }

    bool impersonateAppleBacklight() {
        const OSSymbol *sym = OSSymbol::withCString("AppleARMBacklight");
        gAppleClass = sym ? OSMetaClass::getMetaClassWithName(sym) : nullptr;
        OSSafeReleaseNULL(sym);
        if (!gAppleClass) return false;
        __atomic_store_n(&gImpersonating, true, __ATOMIC_RELEASE);
        return true;
    }

    void publishService() {
        published = true;
        int32_t rd = gInitLevel[0] > 0 ? gInitLevel[0] : gInitLevel[1];
        if (rd > (int32_t)kMaxLevel) rd = (int32_t)kMaxLevel;
        level = from = to = lastLitLevel = (rd > 0) ? (uint32_t)rd : kDefaultLevel;
        __atomic_store_n(&gCurrentLevel, level, __ATOMIC_RELEASE);
        gLastShown = (int32_t)level;

        uint32_t control = 1u;
        (void)PE_parse_boot_argn("backlight-control", &control, sizeof control);
        bool imp = (control == 1u) && impersonateAppleBacklight();
        if (imp) {
            setProperty("NativeSandboxGrantProcess", "backboardd,WindowServer,corebrightnessd");
            setProperty("backlight-control", true);
            const uint8_t force = 1;
            if (OSData *d = OSData::withBytes(&force, sizeof(force))) {
                setProperty("force-brightness-control", d);
                d->release();
            }
        }
        publishCalibration();
        publishParams(level);
        registerService();
        iceland_power_log("[backlight] KTZ8869 published as %s (ctrl=%u): master=%d slave=%d init=%u max=%u\n",
                          imp ? "AppleARMBacklight" : "IcelandBacklight",
                          control, gInitLevel[0], gInitLevel[1], level, kMaxLevel);
        if (__atomic_load_n(&gSystemAsleep, __ATOMIC_ACQUIRE) || __atomic_load_n(&gDisplayOff, __ATOMIC_ACQUIRE)) {
            applyCurrent(true);
        }
    }

public:
    bool startBacklight() {
        loop = IOWorkLoop::workLoop();
        fade = IOTimerEventSource::timerEventSource(this, &IcelandBacklight::fadeStep);
        reqTimer = IOTimerEventSource::timerEventSource(this, &IcelandBacklight::reqFired);
        powerTimer = IOTimerEventSource::timerEventSource(this, &IcelandBacklight::powerFired);
        wakeTimer = IOTimerEventSource::timerEventSource(this, &IcelandBacklight::wakeFired);
        if (!loop || !fade || !reqTimer || !powerTimer || !wakeTimer ||
            loop->addEventSource(fade) != kIOReturnSuccess ||
            loop->addEventSource(reqTimer) != kIOReturnSuccess ||
            loop->addEventSource(powerTimer) != kIOReturnSuccess ||
            loop->addEventSource(wakeTimer) != kIOReturnSuccess) {
            return false;
        }
        gPowerTimer = powerTimer;
        gWakeTimer = wakeTimer;

        for (unsigned i = 0; i < 2u; ++i) {
            setupBusPins(kBuses[i]);
            uint8_t id = 0, en = 0;
            uint32_t lvl = 0;
            if (ktzReadState(i, &id, &en, &lvl)) {
                gIcUsable[i] = true;
                gInitLevel[i] = (int32_t)lvl;
                iceland_power_log("[backlight] KTZ8869 %s: id=0x%02x en=0x%02x level=%u\n",
                                  kBuses[i].name, id, en, lvl);
            } else {
                gIcUsable[i] = false;
                gInitLevel[i] = -1;
                iceland_power_log("[backlight] KTZ8869 %s: no ACK on GPIO %u/%u\n",
                                  kBuses[i].name, kBuses[i].sda, kBuses[i].scl);
            }
        }
        if (!gIcUsable[0] && !gIcUsable[1]) return false;
        publishService();
        return true;
    }

    IOReturn setProperties(OSObject *properties) override {
        OSDictionary *dict = OSDynamicCast(OSDictionary, properties);
        if (!dict) return kIOReturnBadArgument;
        if (OSDictionary *ut = OSDynamicCast(OSDictionary, dict->getObject("dpu-ubwc-test"))) {
            if (!iceland_dpu_ubwc_live_test) return kIOReturnUnsupported;
            OSNumber *nVa = OSDynamicCast(OSNumber, ut->getObject("va"));
            OSNumber *nSz = OSDynamicCast(OSNumber, ut->getObject("sz"));
            OSNumber *nSt = OSDynamicCast(OSNumber, ut->getObject("st"));
            OSNumber *nUp = OSDynamicCast(OSNumber, ut->getObject("up"));
            OSNumber *nMs = OSDynamicCast(OSNumber, ut->getObject("ms"));
            char res[128] = {};
            int rc = iceland_dpu_ubwc_live_test(
                nVa ? nVa->unsigned64BitValue() : 0ULL,
                nSz ? nSz->unsigned32BitValue() : 0u,
                nSt ? nSt->unsigned32BitValue() : 0x106bu,
                nUp ? nUp->unsigned32BitValue() : 0x03010002u,
                nMs ? nMs->unsigned32BitValue() : 4000u,
                res, sizeof(res));
            setProperty("dpu-ubwc-res", res[0] ? res : (rc == 0 ? "OK" : "ERR"));
            return rc == 0 ? kIOReturnSuccess : kIOReturnError;
        }
        if (OSDictionary *ur = OSDynamicCast(OSDictionary, dict->getObject("dpu-ubwc-reg"))) {
            if (!iceland_dpu_ubwc_reg) return kIOReturnUnsupported;
            OSNumber *nLv = OSDynamicCast(OSNumber, ur->getObject("lv"));
            OSNumber *nLs = OSDynamicCast(OSNumber, ur->getObject("ls"));
            OSNumber *nCv = OSDynamicCast(OSNumber, ur->getObject("cv"));
            OSNumber *nCs = OSDynamicCast(OSNumber, ur->getObject("cs"));
            int rc = iceland_dpu_ubwc_reg(
                nLv ? nLv->unsigned64BitValue() : 0ULL,
                nLs ? nLs->unsigned32BitValue() : 0u,
                nCv ? nCv->unsigned64BitValue() : 0ULL,
                nCs ? nCs->unsigned32BitValue() : 0u);
            return rc == 0 ? kIOReturnSuccess : kIOReturnError;
        }
        if (dict->getObject("dpu-ubwc-stat")) {
            char res[128] = {};
            if (iceland_dpu_ubwc_stat) iceland_dpu_ubwc_stat(res, sizeof(res));
            setProperty("dpu-ubwc-res", res[0] ? res : "off");
            return kIOReturnSuccess;
        }
        if (OSNumber *nOp = OSDynamicCast(OSNumber, dict->getObject("dpu-ubwc-op"))) {
            const uint32_t v = nOp->unsigned32BitValue();
            if ((v & 0xf0000000u) == 0x20000000u) {
                const uint32_t hz = v & 0x00ffffffu;
                int rc = (hz && iceland_dpu_dfps_set) ? iceland_dpu_dfps_set(hz) : 0;
                char res[384] = {};
                if (iceland_dpu_dfps_stat) iceland_dpu_dfps_stat(res, sizeof(res));
                setProperty("dpu-ubwc-res", res[0] ? res : "off");
                return rc == 0 ? kIOReturnSuccess : kIOReturnError;
            }
            if (iceland_dpu_ubwc_set_op) iceland_dpu_ubwc_set_op(v);
            char res[128] = {};
            if (iceland_dpu_ubwc_stat) iceland_dpu_ubwc_stat(res, sizeof(res));
            setProperty("dpu-ubwc-res", res[0] ? res : "off");
            return kIOReturnSuccess;
        }
        if (dict->getObject("dpu-dfps-stat")) {
            char res[384] = {};
            if (iceland_dpu_dfps_stat) iceland_dpu_dfps_stat(res, sizeof(res));
            setProperty("dpu-dfps-res", res[0] ? res : "off");
            return kIOReturnSuccess;
        }
        if (OSNumber *nHz = OSDynamicCast(OSNumber, dict->getObject("dpu-dfps-set"))) {
            int rc = iceland_dpu_dfps_set ? iceland_dpu_dfps_set(nHz->unsigned32BitValue()) : -99;
            char res[384] = {};
            if (iceland_dpu_dfps_stat) iceland_dpu_dfps_stat(res, sizeof(res));
            setProperty("dpu-dfps-res", res[0] ? res : "off");
            return rc == 0 ? kIOReturnSuccess : kIOReturnError;
        }
        uint32_t goal = __atomic_load_n(&gCurrentLevel, __ATOMIC_ACQUIRE);
        uint32_t ms = 0;
        if (OSNumber *nits = OSDynamicCast(OSNumber, dict->getObject("brightness-nits"))) {
            int32_t fixed = (int32_t)nits->unsigned32BitValue();
            if (fixed <= 0) {
                goal = 0;
            } else {
                uint64_t scale = (uint64_t)kMaxNits << 16;
                uint64_t sc = ((uint64_t)fixed * kMaxLevel + scale / 2ULL) / scale;
                goal = sc < 1 ? 1u : (sc > kMaxLevel ? kMaxLevel : (uint32_t)sc);
            }
        } else if (OSNumber *brt = OSDynamicCast(OSNumber, dict->getObject("brightness"))) {
            int32_t v = (int32_t)brt->unsigned32BitValue();
            goal = v < 0 ? 0u : ((uint32_t)v > kMaxLevel ? kMaxLevel : (uint32_t)v);
            if (OSNumber *fp = OSDynamicCast(OSNumber, dict->getObject("FadePeriod"))) {
                ms = (uint32_t)(((uint64_t)fp->unsigned32BitValue() * 1000ULL) >> 16);
                if (ms > 5000u) ms = 5000u;
            }
        } else {
            return kIOReturnSuccess;
        }
        setCount++;
        if (setCount <= 12u) {
            iceland_power_log("[backlight] set #%u goal=%u ms=%u (writes=%u errs=%u)\n",
                              setCount, goal, ms, gWriteCount, gWriteErrors);
        }
        __atomic_store_n(&gRequest, (1ULL << 63) | ((uint64_t)goal << 16) | ms, __ATOMIC_RELEASE);
        reqTimer->setTimeoutUS(1);
        publishParams(goal);
        return kIOReturnSuccess;
    }
};

IcelandBacklight::MetaClass IcelandBacklight::gMetaClass;
const OSMetaClass *const IcelandBacklight::metaClass = &IcelandBacklight::gMetaClass;
const OSMetaClass *const IcelandBacklight::superClass = &IOService::gMetaClass;
IcelandBacklight::IcelandBacklight(const OSMetaClass *meta) : IOService(meta) {}
IcelandBacklight::~IcelandBacklight() {}
const OSMetaClass *IcelandBacklight::getMetaClass() const {
    return __atomic_load_n(&gImpersonating, __ATOMIC_ACQUIRE) && gAppleClass ? gAppleClass : &gMetaClass;
}
OSMetaClassConstructorInit(IcelandBacklight, IOService, )
OSDefineDefaultStructors(IcelandBacklight, IOService)

extern "C" void iceland_backlight_sleep(bool dark) {
    if (!gTlmmVa) return;
    if (dark) {
        __atomic_store_n(&gWaking, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gSystemAsleep, 1u, __ATOMIC_RELEASE);
        // Write off synchronously right away so KTZ8869 is guaranteed dark before CPUs quiesce.
        const bool ok = applyHardwareLevel(__atomic_load_n(&gCurrentLevel, __ATOMIC_ACQUIRE), true);
        iceland_power_log("[backlight] system sleep -> panel dark (ok=%u)\n", ok ? 1u : 0u);
        return;
    }
    bool counted = false;
    __atomic_store_n(&gWakeFrames, shownFrames(counted), __ATOMIC_RELEASE);
    __atomic_store_n(&gWakeAt, mach_absolute_time(), __ATOMIC_RELEASE);
    __atomic_store_n(&gWaking, 1u, __ATOMIC_RELEASE);
    if (IOTimerEventSource *timer = gWakeTimer) {
        timer->setTimeoutMS(20);
    } else {
        __atomic_store_n(&gWaking, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gSystemAsleep, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gDisplayOff, 0u, __ATOMIC_RELEASE);
        (void)applyHardwareLevel(__atomic_load_n(&gCurrentLevel, __ATOMIC_ACQUIRE), true);
    }
}

extern "C" void iceland_backlight_clamshell_dark(bool dark) {
    if (!gTlmmVa) return;
    const uint32_t v = dark ? 1u : 0u;
    __atomic_store_n(&gClamshellDark, v, __ATOMIC_RELEASE);
    const bool ok = applyHardwareLevel(__atomic_load_n(&gCurrentLevel, __ATOMIC_ACQUIRE), true);
    iceland_power_log("[backlight] clamshell dark=%u ok=%u\n", v, ok ? 1u : 0u);
}

extern "C" void iceland_backlight_display_power(bool on) {
    if (!gTlmmVa) return;
    const uint32_t off = on ? 0u : 1u;
    const uint32_t prev = __atomic_exchange_n(&gDisplayOff, off, __ATOMIC_ACQ_REL);
    if (prev == off) return;
    iceland_power_log("[backlight] display power -> %s (asleep=%u)\n",
                      on ? "ON" : "OFF", __atomic_load_n(&gSystemAsleep, __ATOMIC_ACQUIRE));
    // If system wake is still waiting for 2 frames, let wakeTimer bring the panel up cleanly.
    if (on && __atomic_load_n(&gSystemAsleep, __ATOMIC_ACQUIRE)) return;
    if (IOTimerEventSource *timer = gPowerTimer) {
        timer->setTimeoutUS(1);
    } else {
        (void)applyHardwareLevel(__atomic_load_n(&gCurrentLevel, __ATOMIC_ACQUIRE), true);
    }
}

extern "C" void iceland_backlight_probe(void) {
    unsigned enabled = 0;
    if (!PE_parse_boot_argn("backlight", &enabled, sizeof enabled) || enabled == 0u) return;
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) { iceland_power_log("[backlight] preModLoad failed\n"); return; }
    iceland_backlight_static_init();
    if (OSMetaClass::postModLoad(handle) != 0) { iceland_power_log("[backlight] postModLoad failed\n"); return; }

    IODeviceMemory *m = IODeviceMemory::withRange(kTlmmBase, kTlmmSize);
    gTlmmMap = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (m) m->release();
    gTlmmVa = gTlmmMap ? reinterpret_cast<volatile uint8_t *>(gTlmmMap->getVirtualAddress()) : nullptr;
    gBusLock = IOLockAlloc();
    if (!gTlmmVa || !gBusLock) {
        iceland_power_log("[backlight] TLMM map or lock alloc failed\n");
        return;
    }
    nanoseconds_to_absolutetime(2500ULL, &gQuarterTicks); // 2.5 us quarter-period (~100 kHz)
    if (gQuarterTicks == 0) gQuarterTicks = 1;
    nanoseconds_to_absolutetime(2ULL * NSEC_PER_MSEC, &gStretchLimitTicks);

    IcelandBacklight *bl = OSTypeAlloc(IcelandBacklight);
    if (!bl || !bl->init() || !bl->attach(IOService::getPlatform()) || !bl->startBacklight()) {
        iceland_power_log("[backlight] startBacklight failed\n");
        if (bl) bl->release();
        return;
    }
    bl->release();
}
