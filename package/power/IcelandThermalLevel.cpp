// SPDX-License-Identifier: BSD-2-Clause-Patent
// OnePlus Pad 3 Pro (OPD2513 / SM8850P) macOS Thermal Pressure Service & Low Power Mode Controller.
//
// Provides three independent, zero-risk macOS power/thermal integrations:
//   1. AppleSMCSensorDispatcher + AppleSMCSensorDispatcherUserClient (default ON; icethermal=0 disables):
//      Exposes thermal pressure key 'mTPL' (0=nominal, 1=moderate, 2=heavy, 3=trapping) to macOS
//      thermalmonitord so com.apple.system.thermalpressurelevel reflects live SM8850P CPU/GPU/battery
//      temperatures (CPU/GPU die trips 90/105/112 C with 5/5/4 C hysteresis; battery shell 41/45/51 C).
//   2. IOPMrootDomain Thermal_Level_Warning + CPU_Power_Limits (default ON; icethermal_iopm=0 disables):
//      Reports safe thermal warning levels (0/5/10 only — never 100/110 so ThermalTrap cannot force-sleep)
//      and live CPU_Speed_Limit percentage so powerd, dasd, and `pmset -g therm` observe real headroom.
//   3. IOPMrootDomain "LowPowerMode" PM Setting Controller (default ON; icepm_lpm=0 disables):
//      Subscribes to powerd's LowPowerMode toggle (System Settings -> Battery -> Low Power Mode) and
//      publishes `iceland_pm_lpm` for the SM8850P CPU DVFS and Adreno 840 GPU DCVS governors.
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSymbol.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/thread_call.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

extern "C" {
extern kmod_info_t g_kernel_kmod_info;
void iceland_power_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void iceland_thermal_static_init(void) __asm__("__GLOBAL__sub_I_IcelandThermalLevel.cpp");

int32_t  iceland_cpu_temp_deci(unsigned domain) __attribute__((weak_import));
uint32_t iceland_cpu_temp_checks(void) __attribute__((weak_import));
int32_t  iceland_battery_temp_deci(void) __attribute__((weak_import));
void     iceland_gpu_telemetry(uint32_t out[6]) __attribute__((weak_import));

volatile uint32_t iceland_pm_lpm = 0u;
volatile uint32_t iceland_iopm_warn = 0u;
volatile uint32_t iceland_iopm_pct = 100u;

void iceland_thermal_update_iopm(uint32_t warn, uint32_t cpuSpeedPct);
void iceland_thermal_level_probe(void);
}

namespace {
constexpr unsigned kSlots = 15u;
constexpr unsigned kArrayBytes = 4u * kSlots;
constexpr unsigned kWriteBytes = 88u;
constexpr unsigned kSelectors = 4u;
constexpr uint32_t kKeyMTPL = 0x6d54504cu; // 'mTPL'
constexpr const char *kEntitlement = "com.apple.private.smcsensor.user-access";

// SM8850P die trips (deci-Celsius): 90.0 C moderate, 105.0 C heavy, 112.0 C trapping (5/5/4 C hysteresis).
constexpr int32_t kDieTripDeci[3] = { 900, 1050, 1120 };
constexpr int32_t kDieHystDeci[3] = {  50,   50,   40 };
// Tablet battery shell trips (deci-Celsius): 41.0 C moderate, 45.0 C heavy, 51.0 C trapping (1 C hysteresis).
constexpr int32_t kShellTripDeci[3] = { 410, 450, 510 };
constexpr int32_t kShellHystDeci[3] = {  10,  10,  10 };

constexpr unsigned kDieInputs = 3u; // CPU domain 0 (tsens1), CPU domain 1 (tsens3), GPU die (tsens5)
const char *const kLevelName[5] = { "nominal", "moderate", "heavy", "trapping", "sleeping" };

IOLock  *gLock = nullptr;
uint8_t  gDieCrossed[kDieInputs] = {};
uint8_t  gShellCrossed = 0u;
uint8_t  gLevel = 0u;
uint64_t gLastAbs = 0ULL;
uint64_t gMinAbs = 0ULL;
uint32_t gChanges = 0u, gOpens = 0u, gRefused = 0u, gReads = 0u, gWrites = 0u, gUnsupported = 0u;
uint32_t gLastCpuChecks = 0u, gStaleRounds = 0u;
bool     gCpuStale = false;

unsigned evalTrips(int32_t deci, const int32_t trips[3], const int32_t hyst[3], uint8_t &crossedState) {
    unsigned crossed = 0u;
    if (deci > -1000) {
        for (unsigned t = 0u; t < 3u; ++t) {
            const int32_t thresh = (crossedState > t) ? (trips[t] - hyst[t]) : trips[t];
            if (deci < thresh) break;
            crossed = t + 1u;
        }
    }
    crossedState = static_cast<uint8_t>(crossed);
    return crossed;
}

// Called with gLock held.
unsigned currentLevel() {
    const uint64_t now = mach_absolute_time();
    if (gLastAbs != 0ULL && (now - gLastAbs) < gMinAbs) {
        return gLevel;
    }
    gLastAbs = now;

    // Stale-reading guard: if the CPU DVFS worker stops updating TSENS for 3 consecutive checks,
    // treat CPU die temps as unavailable rather than pinning a stale hot or cool reading.
    if (&iceland_cpu_temp_checks != nullptr) {
        const uint32_t checks = iceland_cpu_temp_checks();
        if (checks > 0u) {
            if (checks == gLastCpuChecks) {
                if (gStaleRounds < 3u) ++gStaleRounds;
            } else {
                gStaleRounds = 0u;
                gLastCpuChecks = checks;
            }
            const bool nowStale = (gStaleRounds >= 3u);
            if (nowStale != gCpuStale) {
                gCpuStale = nowStale;
                iceland_power_log("[th] tsens %s (%u)\n", nowStale ? "stale" : "ok", checks);
            }
        }
    }

    int32_t dieDeci[kDieInputs] = { -1000, -1000, -1000 };
    if (!gCpuStale && &iceland_cpu_temp_deci != nullptr) {
        dieDeci[0] = iceland_cpu_temp_deci(0u);
        dieDeci[1] = iceland_cpu_temp_deci(1u);
    }
    if (&iceland_gpu_telemetry != nullptr) {
        uint32_t gpuOut[6] = {};
        iceland_gpu_telemetry(gpuOut);
        const int32_t gt = static_cast<int32_t>(gpuOut[3]);
        if (gt > 0 && gt < 1500) dieDeci[2] = gt;
    }

    unsigned level = 0u;
    for (unsigned d = 0u; d < kDieInputs; ++d) {
        const unsigned c = evalTrips(dieDeci[d], kDieTripDeci, kDieHystDeci, gDieCrossed[d]);
        if (c > level) level = c;
    }

    int32_t battDeci = -1000;
    if (&iceland_battery_temp_deci != nullptr) {
        battDeci = iceland_battery_temp_deci();
    }
    const unsigned shellLvl = evalTrips(battDeci, kShellTripDeci, kShellHystDeci, gShellCrossed);
    if (shellLvl > level) level = shellLvl;

    if (level != gLevel) {
        if (gChanges++ < 100u) {
            auto abs10 = [](int32_t v) -> int { return (v < 0 ? -v : v) % 10; };
            iceland_power_log("[th] lvl=%u(%s)<-%u d0=%d.%d d1=%d.%d g=%d.%d b=%d.%d\n",
                              level, kLevelName[level], gLevel,
                              dieDeci[0] / 10, abs10(dieDeci[0]),
                              dieDeci[1] / 10, abs10(dieDeci[1]),
                              dieDeci[2] / 10, abs10(dieDeci[2]),
                              battDeci / 10, abs10(battDeci));
        }
        gLevel = static_cast<uint8_t>(level);
    }
    return level;
}

// --- Low Power Mode PM Setting Controller ---
bool parseLpmValue(OSObject *val) {
    if (OSBoolean *b = OSDynamicCast(OSBoolean, val)) {
        return b->isTrue();
    }
    if (OSNumber *n = OSDynamicCast(OSNumber, val)) {
        return n->unsigned32BitValue() != 0u;
    }
    return false;
}

void applyLpm(bool on) {
    const uint32_t next = on ? 1u : 0u;
    if (__atomic_exchange_n(&iceland_pm_lpm, next, __ATOMIC_ACQ_REL) == next) {
        return;
    }
    iceland_power_log("[lpm] %u\n", next);
}

IOReturn onLpmSettingChanged(OSObject *, const OSSymbol *, OSObject *val, uintptr_t) {
    applyLpm(parseLpmValue(val));
    return kIOReturnSuccess;
}

void registerLpmController(IOPMrootDomain *root) {
    static OSObject *gLpmHandle = nullptr;
    uint32_t enabled = 1u;
    (void)PE_parse_boot_argn("icepm_lpm", &enabled, sizeof(enabled));
    if (enabled == 0u || root == nullptr) return;

    const OSSymbol *csym = OSSymbol::withCString("LowPowerMode");
    OSSymbol *sym = const_cast<OSSymbol *>(csym);
    if (sym == nullptr) return;

    const OSSymbol *settings[2] = { sym, nullptr };
    const IOReturn ret = root->registerPMSettingController(settings, onLpmSettingChanged, nullptr, 0, &gLpmHandle);
    if (ret != kIOReturnSuccess || gLpmHandle == nullptr) {
        iceland_power_log("[lpm] reg err 0x%x\n", (unsigned)ret);
    } else {
        iceland_power_log("[lpm] ready\n");
        if (OSObject *cur = root->copyPMSetting(sym)) {
            applyLpm(parseLpmValue(cur));
            cur->release();
        }
    }
    sym->release();
}

// --- IOPMrootDomain Thermal Warning & CPU Power Limits Publisher ---
thread_call_t   gIopmCall = nullptr;
uint64_t        gIopmLastAbs = 0ULL;
uint64_t        gIopmMinAbs = 0ULL;
uint32_t        gIopmPubWarn = UINT32_MAX;
uint32_t        gIopmPubPct = UINT32_MAX;
uint32_t        gIopmPublishes = 0u;
const OSSymbol *gSymWarn = nullptr;
const OSSymbol *gSymLimits = nullptr;

void iopmPublishAction(thread_call_param_t, thread_call_param_t) {
    IOPMrootDomain *root = IOService::getPMRootDomain();
    const uint32_t warn = __atomic_load_n(&iceland_iopm_warn, __ATOMIC_ACQUIRE);
    const uint32_t pct  = __atomic_load_n(&iceland_iopm_pct, __ATOMIC_ACQUIRE);
    gIopmLastAbs = mach_absolute_time();
    if (root == nullptr || gSymWarn == nullptr || gSymLimits == nullptr) return;

    // Only safe levels (0 / 5 / 10); never send 100 / 110 so ThermalTrap will never force-sleep.
    const uint32_t safeWarn = (warn >= 10u) ? 10u : ((warn >= 5u) ? 5u : 0u);
    if (safeWarn != gIopmPubWarn && root->systemPowerEventOccurred(gSymWarn, safeWarn) == kIOReturnSuccess) {
        gIopmPubWarn = safeWarn;
    }
    if (pct != gIopmPubPct) {
        OSDictionary *limits = OSDictionary::withCapacity(2);
        OSNumber *speed = OSNumber::withNumber(static_cast<unsigned long long>(pct), 32);
        OSNumber *sched = OSNumber::withNumber(100ULL, 32);
        if (limits != nullptr && speed != nullptr && sched != nullptr) {
            limits->setObject(kIOPMCPUPowerLimitProcessorSpeedKey, speed);
            limits->setObject(kIOPMCPUPowerLimitSchedulerTimeKey, sched);
            if (root->systemPowerEventOccurred(gSymLimits, limits) == kIOReturnSuccess) {
                gIopmPubPct = pct;
            }
        }
        OSSafeReleaseNULL(limits);
        OSSafeReleaseNULL(speed);
        OSSafeReleaseNULL(sched);
    }
    if (gIopmPublishes++ < 40u) {
        iceland_power_log("[th] iopm w=%u pct=%u (%u/%u)\n",
                          safeWarn, pct, gIopmPubWarn, gIopmPubPct);
    }
}

void registerIopmPublisher() {
    uint32_t enabled = 1u;
    (void)PE_parse_boot_argn("icethermal_iopm", &enabled, sizeof(enabled));
    if (enabled == 0u) return;

    gSymWarn = OSSymbol::withCString(kIOPMThermalLevelWarningKey);
    gSymLimits = OSSymbol::withCString(kIOPMCPUPowerLimitsKey);
    gIopmCall = thread_call_allocate(iopmPublishAction, nullptr);
    if (gSymWarn == nullptr || gSymLimits == nullptr || gIopmCall == nullptr) {
        iceland_power_log("[th] iopm err\n");
        return;
    }
    nanoseconds_to_absolutetime(NSEC_PER_SEC, &gIopmMinAbs);
    thread_call_enter(gIopmCall);
}
}  // namespace

// AppleSMCSensorDispatcher + UserClient for macOS thermalmonitord
class AppleSMCSensorDispatcher : public IOService {
    OSDeclareDefaultStructors(AppleSMCSensorDispatcher)
};
OSDefineMetaClassAndStructors(AppleSMCSensorDispatcher, IOService)

class AppleSMCSensorDispatcherUserClient : public IOUserClient {
    OSDeclareDefaultStructors(AppleSMCSensorDispatcherUserClient)

    static IOReturn sCount(OSObject *, void *, IOExternalMethodArguments *args) {
        args->scalarOutput[0] = 1; // one key: 'mTPL'
        return kIOReturnSuccess;
    }

    static IOReturn sKeys(OSObject *, void *, IOExternalMethodArguments *args) {
        if (args->structureOutput == nullptr) return kIOReturnBadArgument;
        uint32_t keys[kSlots] = {};
        keys[0] = kKeyMTPL;
        memcpy(args->structureOutput, keys, sizeof(keys));
        return kIOReturnSuccess;
    }

    static IOReturn sValues(OSObject *, void *, IOExternalMethodArguments *args) {
        if (args->structureOutput == nullptr || gLock == nullptr) return kIOReturnBadArgument;
        uint32_t values[kSlots] = {};
        IOLockLock(gLock);
        values[0] = currentLevel();
        ++gReads;
        IOLockUnlock(gLock);
        memcpy(args->structureOutput, values, sizeof(values));
        return kIOReturnSuccess;
    }

    static IOReturn sWrite(OSObject *, void *, IOExternalMethodArguments *args) {
        if (args->structureInput == nullptr || gLock == nullptr) return kIOReturnBadArgument;
        IOLockLock(gLock);
        ++gWrites;
        IOLockUnlock(gLock);
        return (static_cast<const uint8_t *>(args->structureInput)[0] <= 5u) ? kIOReturnSuccess : kIOReturnBadArgument;
    }

public:
    bool initWithTask(task_t task, void *security, UInt32 type) override {
        OSObject *entitlement = copyClientEntitlement(task, kEntitlement);
        const bool entitled = (entitlement == kOSBooleanTrue);
        OSSafeReleaseNULL(entitlement);
        if (!entitled) {
            if (gLock != nullptr) {
                IOLockLock(gLock);
                const uint32_t refused = ++gRefused;
                IOLockUnlock(gLock);
                if (refused <= 10u) {
                    iceland_power_log("[th] noent #%u\n", refused);
                }
            }
            return false;
        }
        return IOUserClient::initWithTask(task, security, type);
    }

    bool start(IOService *provider) override {
        if (OSDynamicCast(AppleSMCSensorDispatcher, provider) == nullptr || !IOUserClient::start(provider)) {
            return false;
        }
        setProperty(kIOUserClientDefaultLockingKey, kOSBooleanTrue);
        unsigned lvl = 0u;
        uint32_t opens = 0u;
        if (gLock != nullptr) {
            IOLockLock(gLock);
            opens = ++gOpens;
            lvl = currentLevel();
            IOLockUnlock(gLock);
        }
        if (opens <= 3u) {
            iceland_power_log("[th] open #%u lvl=%u\n", opens, lvl);
        }
        return true;
    }

    IOReturn clientClose() override {
        terminate();
        return kIOReturnSuccess;
    }

    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                            IOExternalMethodDispatch *, OSObject *, void *) override {
        static const IOExternalMethodDispatch methods[kSelectors] = {
            { &AppleSMCSensorDispatcherUserClient::sCount,  0, 0,           1, 0           },
            { &AppleSMCSensorDispatcherUserClient::sKeys,   0, 0,           0, kArrayBytes },
            { &AppleSMCSensorDispatcherUserClient::sValues, 0, 0,           0, kArrayBytes },
            { &AppleSMCSensorDispatcherUserClient::sWrite,  0, kWriteBytes, 0, 0           },
        };
        if (selector >= kSelectors) {
            if (gLock != nullptr) {
                IOLockLock(gLock);
                ++gUnsupported;
                IOLockUnlock(gLock);
            }
            return kIOReturnUnsupported;
        }
        return IOUserClient::externalMethod(selector, args,
                                            const_cast<IOExternalMethodDispatch *>(&methods[selector]),
                                            this, nullptr);
    }
};
OSDefineMetaClassAndStructors(AppleSMCSensorDispatcherUserClient, IOUserClient)

namespace {
void publishSmcSensorDispatcher(IOService *platform) {
    uint32_t enabled = 1u;
    (void)PE_parse_boot_argn("icethermal", &enabled, sizeof(enabled));
    if (enabled == 0u || platform == nullptr) return;

    if (const OSSymbol *clsSym = OSSymbol::withCStringNoCopy("AppleSMCSensorDispatcher")) {
        const bool alreadyExists = (OSMetaClass::getMetaClassWithName(clsSym) != nullptr);
        clsSym->release();
        if (alreadyExists) {
            iceland_power_log("[th] dup\n");
            return;
        }
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (handle == nullptr) {
        iceland_power_log("[th] pre err\n");
        return;
    }
    iceland_thermal_static_init();
    if (OSMetaClass::postModLoad(handle) != 0) {
        iceland_power_log("[th] post err\n");
        return;
    }

    gLock = IOLockAlloc();
    nanoseconds_to_absolutetime(500ULL * NSEC_PER_MSEC, &gMinAbs);
    AppleSMCSensorDispatcher *service = OSTypeAlloc(AppleSMCSensorDispatcher);
    if (gLock == nullptr || service == nullptr || !service->init()) {
        OSSafeReleaseNULL(service);
        iceland_power_log("[th] init err\n");
        return;
    }
    service->setProperty("IOUserClientClass", "AppleSMCSensorDispatcherUserClient");
    if (!service->attach(platform) || !service->start(platform)) {
        service->detach(platform);
        service->release();
        iceland_power_log("[th] start err\n");
        return;
    }
    service->registerService();

    IOLockLock(gLock);
    const unsigned level = currentLevel();
    IOLockUnlock(gLock);
    iceland_power_log("[th] mTPL ready lvl=%u(%s)\n", level, kLevelName[level]);
    service->release();
}

void thermalInitThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "iceland thermal init");
    // Wait briefly for IOPMrootDomain & platform expert to come online without blocking IOKitBSDInit.
    IOPMrootDomain *root = nullptr;
    IOService *platform = nullptr;
    for (unsigned tries = 0u; tries < 60u; ++tries) {
        root = IOService::getPMRootDomain();
        platform = IOService::getPlatform();
        if (root != nullptr && platform != nullptr) break;
        IOSleep(250);
    }
    registerLpmController(root);
    registerIopmPublisher();
    publishSmcSensorDispatcher(platform);
    thread_terminate(current_thread());
}
}  // namespace

extern "C" void iceland_thermal_update_iopm(uint32_t warn, uint32_t cpuSpeedPct) {
    if (cpuSpeedPct < 20u) cpuSpeedPct = 20u;
    if (cpuSpeedPct > 100u) cpuSpeedPct = 100u;
    const uint32_t safeWarn = (warn >= 10u) ? 10u : ((warn >= 5u) ? 5u : 0u);
    const uint32_t prevW = __atomic_exchange_n(&iceland_iopm_warn, safeWarn, __ATOMIC_ACQ_REL);
    const uint32_t prevP = __atomic_exchange_n(&iceland_iopm_pct, cpuSpeedPct, __ATOMIC_ACQ_REL);
    if (gIopmCall == nullptr || (prevW == safeWarn && prevP == cpuSpeedPct)) {
        return;
    }
    const uint64_t at = gIopmLastAbs + gIopmMinAbs;
    if (mach_absolute_time() >= at) {
        thread_call_enter(gIopmCall);
    } else {
        thread_call_enter_delayed(gIopmCall, at);
    }
}

extern "C" void iceland_thermal_level_probe(void) {
    static volatile uint32_t gStarted = 0u;
    if (__atomic_exchange_n(&gStarted, 1u, __ATOMIC_ACQ_REL)) return;
    thread_t th = nullptr;
    if (kernel_thread_start(thermalInitThread, nullptr, &th) == KERN_SUCCESS) {
        thread_deallocate(th);
    }
}
