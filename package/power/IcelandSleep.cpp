// SPDX-License-Identifier: BSD-2-Clause-Patent
// OnePlus Pad 3 Pro (OPD2513 / SM8850P) Native Platform Sleep Coordinator (boot-arg platform-sleep=1).
//
// Architecture (modeled directly on UniXNU-sheng/package/ShengSleep.cpp + ArmCpu/ArmCpuSleep.h):
//   - Waits until all Oryon V3 CPUs are online (processor_avail_count == ml_get_cpu_count()) and calls
//     ml_cpu_init_completed() so IOCPUSleepKernel() / sched_override_available_cores_for_sleep() succeeds.
//   - Registers SM8850P board hooks with ArmCpu (armcpu_sleep_register):
//       * prepare(): saves all usable TLMM INTR_CFG registers (0x0f100000, 218 pins, stride 0x1000,
//         skipping reserved ranges {36,8}, {74,1}, {119,2}, {144,4}) and masks AP-targeted pins
//         (INTR_CFG target bits[10:8] == 3).
//       * wake_spis: INTID 778 (SPMI bus 0 / PDC pin 1 -> GIC SPI 746, armed by IcelandButtonsProbe).
//       * should_wake(778): delegates to iceland_buttons_sleep_check() (power key latched or RT status).
//       * restore(): restores all masked TLMM INTR_CFG registers on wake.
//   - Registers IOPMrootDomain sleep/wake interest:
//       * kIOMessageSystemWillSleep: turns dual KTZ8869 backlight off synchronously before CPUs quiesce.
//       * kIOMessageSystemWillPowerOn: claims power-key system wake event.
//       * kIOMessageSystemHasPoweredOn: logs full ArmCpu sleep counters, promotes power wake to full
//         user-active wake, and triggers backlight wake restore (waits for 2 presented frames).
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOMessage.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <IOKit/pwr_mgt/RootDomain.h>
#include <kern/thread.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <stdint.h>

// Exact ArmCpuSleep.h layout (verified against drivers/ArmCpu/ArmCpuSleep.h).
struct armcpu_sleep_board {
    void (*prepare)(void);
    int (*should_wake)(uint32_t intid);
    void (*restore)(void);
    const uint32_t *wake_spis;
    uint32_t wake_spi_count;
    void (*tick)(void);
    uint32_t tick_s;
};
struct armcpu_sleep_stats {
    uint32_t phase, entries, spurious, last_intid, last_reason, cpu_off_failures;
    uint64_t asleep_ticks;
    uint32_t masked, ticks, unarmed;
};
static_assert(sizeof(armcpu_sleep_board) == 56, "armcpu_sleep_board layout mismatch");
static_assert(sizeof(armcpu_sleep_stats) == 48, "armcpu_sleep_stats layout mismatch");

extern "C" {
extern unsigned int processor_avail_count;
extern volatile uint32_t armcpu_cpu_init_completed __attribute__((weak_import));
extern volatile struct armcpu_sleep_stats armcpu_sleep_stats __attribute__((weak_import));
int armcpu_sleep_register(const struct armcpu_sleep_board *) __attribute__((weak_import));
int iceland_buttons_sleep_check(void) __attribute__((weak_import));
bool iceland_buttons_irq_ready(void) __attribute__((weak_import));
void iceland_buttons_get_stats(uint32_t *irqs, uint32_t *foreign, uint32_t *spurious) __attribute__((weak_import));
void iceland_backlight_sleep(bool dark) __attribute__((weak_import));
void iceland_backlight_clamshell_dark(bool dark) __attribute__((weak_import));
void iceland_audio_sleep(void) __attribute__((weak_import));
void iceland_touch_sleep(bool asleep) __attribute__((weak_import));
void iceland_wifi_net_sleep(bool asleep) __attribute__((weak_import));
void iceland_supervooc_sleep(bool entering) __attribute__((weak_import));
void iceland_cpufreq_sleep(bool entering) __attribute__((weak_import));
bool iceland_supervooc_want_standby_charge(void) __attribute__((weak_import));
void iceland_battmgr_prepare_sleep_fastcharge(void) __attribute__((weak_import));
bool iceland_sleep_is_dark_charge(void);
bool iceland_sleep_try_enter_dark_charge(void);
void iceland_sleep_exit_dark_charge(const char *reason);
void iceland_sleep_supervooc_tick(bool wantStandbyCharge);
void iceland_power_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void iceland_sleep_probe(void);
volatile int32_t iceland_sleep_stats[8];
}

namespace {
// SM8850P (Kaanapali) TLMM facts (verified from OPD2513 live.dts & pinctrl-kaanapali):
constexpr uint64_t kTlmmBase    = 0x0f100000ULL;
constexpr uint32_t kTlmmPins    = 218u;
constexpr uint32_t kTlmmStride  = 0x1000u;
constexpr uint32_t kIntrCfgOff  = 0x08u;
constexpr uint32_t kIntrEnable  = 1u << 0;
constexpr uint32_t kTargetShift = 8u;   // Kaanapali bits [10:8] (3 = AP)
constexpr uint32_t kTargetAp    = 3u;
// Secure/reserved TLMM ranges: NEVER touch (triggers SError/sync abort).
constexpr uint32_t kReserved[][2] = { {36u, 8u}, {74u, 1u}, {119u, 2u}, {144u, 4u} };

constexpr uint32_t kPowerIntid      = 32u + 746u; // INTID 778 (SPMI bus 0 -> PDC pin 1)
constexpr IOOptionBits kWakeSource  = 0x1u;       // kIOPMWakeEventSource

enum WakeSource : int { WakeNone = 0, WakePower = 1 };

IOMemoryMap *gTlmmMap = nullptr;
uintptr_t gTlmmVa = 0;
bool gTlmmPass = true;
uint32_t gSavedCfg[kTlmmPins] = {};
uint32_t gAsleepCfg[kTlmmPins] = {};
volatile int gWakeSource = WakeNone;
volatile uint32_t gDarkChargeStandby = 0;
uint64_t gDarkChargeIdleSinceMs = 0;
uint64_t gLastVetoLogMs = 0;

uint64_t sleepNowMs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ULL;
}

const uint32_t kWakeSpis[] = { kPowerIntid };

inline bool pinUsable(uint32_t pin) {
    if (pin >= kTlmmPins) return false;
    for (const auto &r : kReserved) {
        if (pin >= r[0] && pin < r[0] + r[1]) return false;
    }
    return true;
}

inline volatile uint32_t *pinIntrCfg(uint32_t pin) {
    return reinterpret_cast<volatile uint32_t *>(gTlmmVa + (uintptr_t)pin * kTlmmStride + kIntrCfgOff);
}

inline void barrier() { __asm__ volatile("dsb sy" ::: "memory"); }

uint64_t ticksToMs(uint64_t ticks) {
    uint64_t hz = 0;
    __asm__ volatile("mrs %0, cntfrq_el0" : "=r"(hz));
    return hz ? (ticks / (hz / 1000ULL)) : 0ULL;
}

const char *reasonName(uint32_t reason, int src) {
    if (src == WakePower) return "power key";
    if (reason == 1u) return "wake source";
    if (reason == 2u) return "timer";
    if (reason == 3u) return "storm";
    return "none";
}

// Runs on the boot core alone with interrupts masked while all secondary cores are in PSCI CPU_OFF.
void sleepPrepare() {
    gWakeSource = WakeNone;
    if (gTlmmPass && gTlmmVa) {
        for (uint32_t i = 0; i < kTlmmPins; ++i) {
            if (!pinUsable(i)) continue;
            const uint32_t cfg = *pinIntrCfg(i);
            gSavedCfg[i] = cfg;
            const bool toAp = (((cfg >> kTargetShift) & 7u) == kTargetAp);
            gAsleepCfg[i] = toAp ? (cfg & ~kIntrEnable) : cfg;
            if (gAsleepCfg[i] != cfg) *pinIntrCfg(i) = gAsleepCfg[i];
        }
        barrier();
    }
    iceland_sleep_stats[1] = iceland_sleep_stats[1] + 1;
}

int sleepShouldWake(uint32_t intid) {
    if (intid == kPowerIntid && iceland_buttons_sleep_check && iceland_buttons_sleep_check()) {
        gWakeSource = WakePower;
        return 1;
    }
    return 0;
}

void sleepRestore() {
    if (gTlmmPass && gTlmmVa) {
        for (uint32_t i = 0; i < kTlmmPins; ++i) {
            if (pinUsable(i) && gAsleepCfg[i] != gSavedCfg[i]) {
                *pinIntrCfg(i) = gSavedCfg[i];
            }
        }
        barrier();
    }
    if (gWakeSource == WakePower) {
        iceland_sleep_stats[3] = iceland_sleep_stats[3] + 1;
    }
}

const armcpu_sleep_board gBoard = {
    sleepPrepare,
    sleepShouldWake,
    sleepRestore,
    kWakeSpis,
    (uint32_t)(sizeof(kWakeSpis) / sizeof(kWakeSpis[0])),
    nullptr,
    0u,
};

IOReturn capabilityChange(void *, void *, natural_t message, IOService *, void *arg, vm_size_t) {
    if (message != kIOMessageSystemCapabilityChange || !arg) return kIOReturnSuccess;
    const auto *p = static_cast<const IOPMSystemCapabilityChangeParameters *>(arg);
    const bool fromCpu = (p->fromCapabilities & kIOPMSystemCapabilityCPU) != 0;
    const bool toCpu   = (p->toCapabilities & kIOPMSystemCapabilityCPU) != 0;
    if ((p->changeFlags & kIOPMSystemCapabilityWillChange) && fromCpu && !toCpu) {
        // Real deep sleep (CPU 1->0), NOT DarkWake (f->9): pause touch SPI & SuperVOOC CP before CPU quiesce.
        if (iceland_supervooc_sleep) iceland_supervooc_sleep(true);
        if (iceland_touch_sleep) iceland_touch_sleep(true);
    }
    return kIOReturnSuccess;
}

IOReturn sleepWakeInterest(void *, void *, natural_t message, IOService *, void *, vm_size_t) {
    IOPMrootDomain *root = IOService::getPMRootDomain();
    switch (message) {
    case kIOMessageCanSystemSleep: {
        if (iceland_supervooc_want_standby_charge && iceland_supervooc_want_standby_charge()) {
            const uint64_t now = sleepNowMs();
            if (gLastVetoLogMs == 0 || (now - gLastVetoLogMs) >= 60000ULL) {
                gLastVetoLogMs = now;
                iceland_power_log("[sleep] deferring idle system sleep while SuperVOOC fast-charging (<90%%)\n");
            }
            return kIOReturnBusy;
        }
        break;
    }
    case kIOMessageSystemWillSleep: {
        iceland_sleep_stats[6] = iceland_sleep_stats[6] + 1;
        const bool pwrArmed = iceland_buttons_irq_ready && iceland_buttons_irq_ready();
        iceland_power_log("[sleep] entering system sleep (power_irq=%s tlmm_mask=%u)\n",
                          pwrArmed ? "yes" : "NO", gTlmmPass ? 1u : 0u);
        // Set gSystemAsleep=1 before clearing dark-charge clamshell flag so panel stays dark with zero flash.
        if (iceland_backlight_sleep) iceland_backlight_sleep(true);
        __atomic_store_n(&gDarkChargeStandby, 0u, __ATOMIC_RELEASE);
        gDarkChargeIdleSinceMs = 0;
        if (iceland_backlight_clamshell_dark) iceland_backlight_clamshell_dark(false);
        if (iceland_supervooc_sleep) iceland_supervooc_sleep(true);
        if (iceland_battmgr_prepare_sleep_fastcharge) iceland_battmgr_prepare_sleep_fastcharge();
        if (iceland_touch_sleep) iceland_touch_sleep(true);
        if (iceland_audio_sleep) iceland_audio_sleep();
        if (iceland_cpufreq_sleep) iceland_cpufreq_sleep(true);
        break;
    }
    case kIOMessageSystemWillPowerOn:
        if (root && gWakeSource == WakePower) {
            root->claimSystemWakeEvent(root, kWakeSource, "iceland power key");
        }
        break;
    case kIOMessageSystemHasPoweredOn: {
        iceland_sleep_stats[7] = iceland_sleep_stats[7] + 1;
        __atomic_store_n(&gDarkChargeStandby, 0u, __ATOMIC_RELEASE);
        gDarkChargeIdleSinceMs = 0;
        if (iceland_backlight_clamshell_dark) iceland_backlight_clamshell_dark(false);
        if (iceland_cpufreq_sleep) iceland_cpufreq_sleep(false);
        uint32_t btnIrqs = 0, btnForeign = 0, btnSpurious = 0;
        if (iceland_buttons_get_stats) iceland_buttons_get_stats(&btnIrqs, &btnForeign, &btnSpurious);
        if (&armcpu_sleep_stats) {
            const volatile struct armcpu_sleep_stats &st = armcpu_sleep_stats;
            iceland_power_log("[sleep] woke by %s (reason=%u intid=%u) after %llu ms; "
                              "sleeps=%u spurious=%u masked=%u ticks=%u unarmed=%u cpu_off_fail=%u phase=%u "
                              "btn_irq=(%u,%u,%u)\n",
                              reasonName(st.last_reason, gWakeSource), st.last_reason, st.last_intid,
                              (unsigned long long)ticksToMs(st.asleep_ticks), st.entries, st.spurious,
                              st.masked, st.ticks, st.unarmed, st.cpu_off_failures, st.phase,
                              btnIrqs, btnForeign, btnSpurious);
        }
        if (root && gWakeSource == WakePower) {
            root->requestUserActive(root, "iceland power key");
        }
        if (iceland_wifi_net_sleep) iceland_wifi_net_sleep(false);
        if (iceland_backlight_sleep) iceland_backlight_sleep(false);
        if (iceland_touch_sleep) iceland_touch_sleep(false);
        if (iceland_supervooc_sleep) iceland_supervooc_sleep(false);
        break;
    }
    default:
        break;
    }
    return kIOReturnSuccess;
}

bool waitAllCpusCompleted() {
    for (unsigned tries = 0; tries < 480u; ++tries) {
        const unsigned avail = processor_avail_count;
        const unsigned total = (unsigned)ml_get_cpu_count();
        if (total > 0 && avail >= total) {
            // Give ArmCpu::startThread() (when armcpu-edge=1 is active) a brief window to call
            // ml_cpu_init_completed() itself before falling back here.
            for (unsigned w = 0; w < 8u && &armcpu_cpu_init_completed && armcpu_cpu_init_completed == 0u; ++w) {
                IOSleep(50);
            }
            if (!(&armcpu_cpu_init_completed) || armcpu_cpu_init_completed == 0u) {
                ml_cpu_init_completed();
                if (&armcpu_cpu_init_completed) armcpu_cpu_init_completed = 1u;
            }
            iceland_power_log("[sleep] all %u/%u CPUs online -> ml_cpu_init_completed() done (armcpu=%u)\n",
                              avail, total, (&armcpu_cpu_init_completed) ? armcpu_cpu_init_completed : 0u);
            return true;
        }
        IOSleep(250);
    }
    iceland_power_log("[sleep] TIMEOUT: only %u/%u CPUs online; refusing to register platform sleep\n",
                      processor_avail_count, (unsigned)ml_get_cpu_count());
    return false;
}

void sleepInitThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "iceland sleep");
    if (!waitAllCpusCompleted()) {
        iceland_sleep_stats[0] = -6;
        thread_terminate(current_thread());
        return;
    }

    int rc = -1;
    for (unsigned tries = 0; tries <= 240u; ++tries) {
        rc = armcpu_sleep_register(&gBoard);
        if (rc == 0) break;
        IOSleep(250);
    }
    iceland_sleep_stats[5] = rc;
    if (rc != 0) {
        iceland_sleep_stats[0] = -3;
        iceland_power_log("[sleep] armcpu_sleep_register failed rc=%d\n", rc);
        thread_terminate(current_thread());
        return;
    }

    IONotifier *notifier = nullptr;
    IONotifier *capNotifier = nullptr;
    for (unsigned tries = 0; tries <= 240u && !notifier; ++tries) {
        if (IOService::getPMRootDomain()) {
            notifier = registerSleepWakeInterest(sleepWakeInterest, nullptr, nullptr);
            capNotifier = registerPrioritySleepWakeInterest(capabilityChange, nullptr, nullptr);
        }
        if (!notifier) IOSleep(250);
    }
    (void)capNotifier;
    if (!notifier) {
        iceland_sleep_stats[0] = -4;
        iceland_power_log("[sleep] registerSleepWakeInterest failed\n");
        thread_terminate(current_thread());
        return;
    }

    iceland_sleep_stats[0] = 2;
    iceland_power_log("[sleep] READY: wake_intid=%u tlmm_mask=%u power_irq=%s\n",
                      kPowerIntid, gTlmmPass ? 1u : 0u,
                      (iceland_buttons_irq_ready && iceland_buttons_irq_ready()) ? "ready" : "pending");
    thread_terminate(current_thread());
}
}  // namespace

extern "C" bool iceland_sleep_is_dark_charge(void) {
    return __atomic_load_n(&gDarkChargeStandby, __ATOMIC_ACQUIRE) != 0u;
}

extern "C" bool iceland_sleep_try_enter_dark_charge(void) {
    if (!iceland_supervooc_want_standby_charge || !iceland_supervooc_want_standby_charge()) {
        return false;
    }
    __atomic_store_n(&gDarkChargeStandby, 1u, __ATOMIC_RELEASE);
    gDarkChargeIdleSinceMs = 0;
    if (iceland_backlight_clamshell_dark) iceland_backlight_clamshell_dark(true);
    if (iceland_touch_sleep) iceland_touch_sleep(true);
    iceland_power_log("[sleep] SuperVOOC active -> screen-off fast-charge standby (67W CP kept alive)\n");
    return true;
}

extern "C" void iceland_sleep_exit_dark_charge(const char *reason) {
    if (__atomic_exchange_n(&gDarkChargeStandby, 0u, __ATOMIC_ACQ_REL) == 0u) {
        return;
    }
    gDarkChargeIdleSinceMs = 0;
    if (iceland_backlight_clamshell_dark) iceland_backlight_clamshell_dark(false);
    if (iceland_touch_sleep) iceland_touch_sleep(false);
    if (IOPMrootDomain *root = IOService::getPMRootDomain()) {
        root->requestUserActive(root, "iceland power key");
    }
    iceland_power_log("[sleep] exited SuperVOOC screen-off standby (%s)\n", reason ? reason : "wake");
}

extern "C" void iceland_sleep_supervooc_tick(bool wantStandbyCharge) {
    if (__atomic_load_n(&gDarkChargeStandby, __ATOMIC_ACQUIRE) == 0u) {
        gDarkChargeIdleSinceMs = 0;
        return;
    }
    if (wantStandbyCharge) {
        gDarkChargeIdleSinceMs = 0;
        return;
    }
    const uint64_t now = sleepNowMs();
    if (gDarkChargeIdleSinceMs == 0) {
        gDarkChargeIdleSinceMs = now;
        return;
    }
    if ((now - gDarkChargeIdleSinceMs) < 2500ULL) {
        return;
    }
    if (__atomic_exchange_n(&gDarkChargeStandby, 0u, __ATOMIC_ACQ_REL) != 0u) {
        gDarkChargeIdleSinceMs = 0;
        iceland_power_log("[sleep] SuperVOOC standby finished/unplugged -> entering deep sleep\n");
        if (IOPMrootDomain *root = IOService::getPMRootDomain()) {
            // Keep gClamshellDark=1 across the brief handoff; kIOMessageSystemWillSleep sets gSystemAsleep=1
            // and clears gClamshellDark with zero panel flash.
            root->receivePowerNotification(kIOPMSleepNow);
        } else {
            if (iceland_backlight_clamshell_dark) iceland_backlight_clamshell_dark(false);
            if (iceland_touch_sleep) iceland_touch_sleep(false);
        }
    }
}

extern "C" void iceland_sleep_probe(void) {
    unsigned enabled = 0;
    if (!PE_parse_boot_argn("platform-sleep", &enabled, sizeof enabled) || enabled != 1u) return;
    if (iceland_sleep_stats[0] != 0) return;
    iceland_sleep_stats[0] = 1;

    if (!armcpu_sleep_register) {
        iceland_sleep_stats[0] = -1;
        iceland_power_log("[sleep] ArmCpu sleep API absent\n");
        return;
    }

    unsigned tlmm = 1u;
    (void)PE_parse_boot_argn("platform-sleep-tlmm", &tlmm, sizeof tlmm);
    gTlmmPass = (tlmm != 0u);
    if (gTlmmPass) {
        IODeviceMemory *m = IODeviceMemory::withRange(kTlmmBase, (IOByteCount)kTlmmPins * kTlmmStride);
        gTlmmMap = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
        if (m) m->release();
        gTlmmVa = gTlmmMap ? static_cast<uintptr_t>(gTlmmMap->getVirtualAddress()) : 0;
        if (!gTlmmVa) {
            iceland_sleep_stats[0] = -2;
            iceland_power_log("[sleep] TLMM map failed\n");
            return;
        }
    }

    thread_t th = nullptr;
    if (kernel_thread_start(sleepInitThread, nullptr, &th) == KERN_SUCCESS) {
        thread_deallocate(th);
    } else {
        iceland_sleep_stats[0] = -5;
    }
}
