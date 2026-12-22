// SPDX-License-Identifier: BSD-2-Clause-Patent
// OnePlus Pad 3 Pro (OPD2513 / SM8850P) Platform Power Management (PSCI SYSTEM_OFF / SYSTEM_RESET)
// and shared power subsystem diagnostic logger.
#include <IOKit/IOLib.h>
#include <IOKit/IOPlatformExpert.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <stdarg.h>
#include <stdint.h>

extern "C" {
void opd2513_log_putc(char c) __attribute__((weak_import));
void opd2513_ufs_heartbeat_flush(const char *tag) __attribute__((weak_import));
void iceland_ufs_io_lock(void) __attribute__((weak_import));
void iceland_ufs_io_unlock(void) __attribute__((weak_import));
int native_ufs_store_sync(void) __attribute__((weak_import));
void iceland_wifi_pcie_quiesce(void) __attribute__((weak_import));
void iceland_camera_quiesce(void) __attribute__((weak_import));
void iceland_backlight_sleep(bool dark) __attribute__((weak_import));
int reboot_kernel(int howto, char *message) __attribute__((weak_import));

void iceland_power_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void iceland_shutdown_record_intent(int isHalt);
int iceland_willshutdown_active(void);
void iceland_willshutdown_arm(void);
void iceland_shutdown_arm(int isHalt);
void iceland_cpufreq_probe(void);
void iceland_battery_probe(void);
void iceland_buttons_probe(void);
void iceland_backlight_probe(void);
void iceland_supervooc_probe(void);
void iceland_supervooc_quiesce(void) __attribute__((weak_import));
void iceland_sleep_probe(void);
void iceland_bootb_probe(void);
void iceland_syscfg_probe(void);
void iceland_thermal_level_probe(void);
void iceland_power_probe(void);
}

namespace {
constexpr uint32_t kPsciFeatures    = 0x8400000au;
constexpr uint32_t kPsciSystemOff   = 0x84000008u;
constexpr uint32_t kPsciSystemReset = 0x84000009u;

int gOffAvail = 0;
int gResetAvail = 0;
volatile uint32_t gPowerInstalled = 0;

uint64_t psciCall(uint64_t fid, uint64_t a1) {
    register uint64_t x0 __asm__("x0") = fid;
    register uint64_t x1 __asm__("x1") = a1;
    register uint64_t x2 __asm__("x2") = 0;
    register uint64_t x3 __asm__("x3") = 0;
    __asm__ volatile("smc #0"
                     : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3)
                     :
                     : "memory", "x4", "x5", "x6", "x7", "x8", "x9",
                       "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17");
    return x0;
}

void flushStorageBeforePowerTransition(const char *tag) {
    if (native_ufs_store_sync) {
        (void)native_ufs_store_sync();
    }
    if (opd2513_ufs_heartbeat_flush) {
        if (iceland_ufs_io_lock) iceland_ufs_io_lock();
        opd2513_ufs_heartbeat_flush(tag);
        if (iceland_ufs_io_unlock) iceland_ufs_io_unlock();
    }
}

int icelandHaltRestart(unsigned type) {
    iceland_power_log("[power] PE_halt_restart type=%u off=%d reset=%d\n",
                      type, gOffAvail, gResetAvail);
    switch (type) {
    case kPEHaltCPU:
    case kPEUPSDelayHaltCPU:
        if (iceland_camera_quiesce) iceland_camera_quiesce();
        if (iceland_backlight_sleep) iceland_backlight_sleep(true);
        if (iceland_supervooc_quiesce) iceland_supervooc_quiesce();
        if (iceland_wifi_pcie_quiesce) iceland_wifi_pcie_quiesce();
        flushStorageBeforePowerTransition("xnu-poweroff");
        (void)psciCall(kPsciSystemOff, 0);
        iceland_power_log("[power] PSCI SYSTEM_OFF returned unexpectedly (off=%d)\n", gOffAvail);
        return -1;
    case kPERestartCPU:
    case kPEPanicRestartCPU:
    case kPEPanicRestartCPUNoCallouts:
        if (iceland_camera_quiesce) iceland_camera_quiesce();
        if (iceland_supervooc_quiesce) iceland_supervooc_quiesce();
        if (iceland_wifi_pcie_quiesce) iceland_wifi_pcie_quiesce();
        flushStorageBeforePowerTransition("xnu-restart");
        (void)psciCall(kPsciSystemReset, 0);
        iceland_power_log("[power] PSCI SYSTEM_RESET returned unexpectedly (reset=%d)\n", gResetAvail);
        return -1;
    case kPEPanicBegin:
        if (iceland_supervooc_quiesce) iceland_supervooc_quiesce();
        return 0;
    case kPEPanicSync:
    case kPEPagingOff:
    case kPEPanicEnd:
    case kPEPanicDiagnosticsDone:
    case kPEPanicDiagnosticsInProgress:
        return 0;
    default:
        return -1;
    }
}

volatile uint32_t gShutdownFailsafeArmed = 0;
volatile uint32_t gWillShutdownActive = 0;
volatile uint32_t gWillShutdownWatchdogArmed = 0;
volatile int32_t gShutdownIntentIsHalt = -1;

void shutdownFailsafeThread(void *arg, wait_result_t) {
    const bool isHalt = (reinterpret_cast<uintptr_t>(arg) != 0);
    thread_set_thread_name(current_thread(), "iceland shutdown failsafe");
    IOSleep(12000);
    iceland_power_log("[power] shutdown failsafe fired after 12s (%s) -> forcing PSCI transition\n",
                      isHalt ? "poweroff" : "restart");
    (void)icelandHaltRestart(isHalt ? kPEHaltCPU : kPERestartCPU);
    thread_terminate(current_thread());
}

void willshutdownWatchdogThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "iceland willshutdown watchdog");
    for (int i = 0; i < 10; ++i) {
        if (__atomic_load_n(&gShutdownFailsafeArmed, __ATOMIC_ACQUIRE) != 0) {
            thread_terminate(current_thread());
            return;
        }
        IOSleep(1000);
    }
    if (__atomic_load_n(&gShutdownFailsafeArmed, __ATOMIC_ACQUIRE) != 0) {
        thread_terminate(current_thread());
        return;
    }
    const int32_t intent = __atomic_load_n(&gShutdownIntentIsHalt, __ATOMIC_ACQUIRE);
    const bool isHalt = (intent > 0);
    iceland_power_log("[power] willshutdown watchdog fired after 10s (intent=%d -> %s), calling reboot_kernel\n",
                      (int)intent, isHalt ? "RB_HALT" : "RB_AUTOBOOT");
    if (reboot_kernel) {
        (void)reboot_kernel(isHalt ? 0x0008 /* RB_HALT */ : 0 /* RB_AUTOBOOT */,
                            const_cast<char *>("iceland willshutdown watchdog"));
    }
    (void)icelandHaltRestart(isHalt ? kPEHaltCPU : kPERestartCPU);
    thread_terminate(current_thread());
}
}  // namespace

extern "C" void iceland_shutdown_record_intent(int isHalt) {
    __atomic_store_n(&gShutdownIntentIsHalt, isHalt ? 1 : 0, __ATOMIC_RELEASE);
    iceland_power_log("[power] shutdown intent recorded: %s\n", isHalt ? "poweroff" : "restart");
}

extern "C" int iceland_willshutdown_active(void) {
    return __atomic_load_n(&gWillShutdownActive, __ATOMIC_ACQUIRE) != 0 ? 1 : 0;
}

extern "C" void iceland_willshutdown_arm(void) {
    __atomic_store_n(&gWillShutdownActive, 1u, __ATOMIC_RELEASE);
    if (__atomic_exchange_n(&gWillShutdownWatchdogArmed, 1u, __ATOMIC_ACQ_REL)) return;
    iceland_power_log("[power] kern.willshutdown=1 armed 10s watchdog (intent=%d)\n",
                      (int)__atomic_load_n(&gShutdownIntentIsHalt, __ATOMIC_ACQUIRE));
    thread_t th = nullptr;
    if (kernel_thread_start(willshutdownWatchdogThread, nullptr, &th) == KERN_SUCCESS) {
        thread_deallocate(th);
    }
}

extern "C" void iceland_shutdown_arm(int isHalt) {
    __atomic_store_n(&gWillShutdownActive, 1u, __ATOMIC_RELEASE);
    if (__atomic_exchange_n(&gShutdownFailsafeArmed, 1u, __ATOMIC_ACQ_REL)) return;
    thread_t th = nullptr;
    if (kernel_thread_start(shutdownFailsafeThread,
                            reinterpret_cast<void *>(static_cast<uintptr_t>(isHalt ? 1u : 0u)),
                            &th) == KERN_SUCCESS) {
        thread_deallocate(th);
    }
}

extern "C" {
void opd2513_log_putc(char c) __attribute__((weak_import));
void opd2513_ufs_panic_screen_flush(const char *panic_buf, size_t panic_len) __attribute__((weak_import));
char boot_progress_panic_text[2048] = {};
void boot_log_panic_flush(void);
}

extern "C" void boot_log_panic_flush(void) {
    static volatile uint32_t flushed = 0;
    if (__atomic_exchange_n(&flushed, 1u, __ATOMIC_ACQ_REL)) return;
    size_t plen = 0;
    while (plen < sizeof(boot_progress_panic_text) && boot_progress_panic_text[plen]) ++plen;
    if (opd2513_log_putc) {
        const char *hdr = "\n[PANIC_SCREEN] ";
        for (const char *p = hdr; *p; ++p) opd2513_log_putc(*p);
        for (size_t i = 0; i < plen; ++i) {
            opd2513_log_putc(boot_progress_panic_text[i]);
        }
        opd2513_log_putc('\n');
    }
    if (opd2513_ufs_panic_screen_flush) {
        opd2513_ufs_panic_screen_flush(boot_progress_panic_text, plen);
    } else if (opd2513_ufs_heartbeat_flush) {
        opd2513_ufs_heartbeat_flush("xnu-panic-screen");
    }
}

extern "C" void iceland_power_log(const char *fmt, ...) {
    char buf[320];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) return;
    if (opd2513_log_putc) {
        for (int i = 0; i < n && buf[i]; ++i) opd2513_log_putc(buf[i]);
    }
    IOLog("%s", buf);
}

extern "C" void iceland_power_probe(void) {
    if (!__atomic_exchange_n(&gPowerInstalled, 1u, __ATOMIC_ACQ_REL)) {
        gOffAvail = (int32_t)psciCall(kPsciFeatures, kPsciSystemOff) >= 0 ? 1 : 0;
        gResetAvail = (int32_t)psciCall(kPsciFeatures, kPsciSystemReset) >= 0 ? 1 : 0;
        int (*expected)(unsigned) = nullptr;
        bool installed = __atomic_compare_exchange_n(&PE_halt_restart, &expected,
                                                     icelandHaltRestart, false,
                                                     __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
        iceland_power_log("[power] PE_halt_restart %s (PSCI off=%d reset=%d)\n",
                          installed ? "installed" : "already-set", gOffAvail, gResetAvail);
    }
    iceland_cpufreq_probe();
    iceland_battery_probe();
    iceland_buttons_probe();
    iceland_backlight_probe();
    iceland_supervooc_probe();
    iceland_sleep_probe();
    iceland_bootb_probe();
    iceland_syscfg_probe();
    iceland_thermal_level_probe();
}
