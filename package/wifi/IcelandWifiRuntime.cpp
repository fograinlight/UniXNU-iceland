// SPDX-License-Identifier: BSD-2-Clause-Patent
// OnePlus Pad 3 Pro (OPD2513 / SM8850P) Wi-Fi Runtime:
//   - wifi=0 (default): off, touches nothing
//   - wifi=1 (Phase 1): PCIe0 Link Up + Apps SMMU dynamic mapping + WCN7860 hw2.0 (17cb:110e) verify
//   - wifi=2 (Phase 2): Ath12kWifi (nw_abi.h) mission mode + 2.4/5 GHz scan (logs AP counts only, no SSID/MAC)
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLocks.h>
#include <libkern/c++/OSSharedPtr.h>
#include <libkern/c++/OSData.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <kern/cpu_data.h>
#include <pexpert/pexpert.h>
#include <sys/kern_control.h>
#include <sys/kern_control_private.h>
#include <sys/kpi_mbuf.h>
#include <sys/errno.h>
#include <stdarg.h>
#include <stdint.h>
#include <string.h>

#include "IcelandPciePhyTable.h"
#include "../common/IcelandSmmuBypass.h"
#include "nw_abi.h"
#include "nw_control_endpoint.h"

extern "C" {
int iceland_wcn_power_get(unsigned radio) __attribute__((weak_import));
int iceland_pcie0_phy_power_get(void) __attribute__((weak_import));
int iceland_wcn_bt_reset(bool high) __attribute__((weak_import));
int sheng_fw_open(const char *path, void **handle, uint64_t *size) __attribute__((weak_import));
int sheng_fw_read(void *handle, uint64_t offset, void *to, size_t length) __attribute__((weak_import));
void sheng_fw_close(void *handle) __attribute__((weak_import));
int armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *) __attribute__((weak_import));
void iceland_power_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void opd2513_ufs_heartbeat_flush(const char *tag) __attribute__((weak_import));
void sheng_wifi_net_start(const uint8_t mac[6]);
extern volatile int native_gpu_addon_stage;

volatile uint32_t native_wifi_stats[29] = {};
void iceland_wifi_probe(void);
void iceland_wifi_pcie_quiesce(void);
void iceland_wifi_runtime_wake(void);
void sheng_wifi_wake(void);
int iceland_peach_cold_reset_retrain(void);
}

namespace {
constexpr uint64_t kGcc    = 0x00100000ULL;
constexpr uint64_t kTlmm   = 0x0f100000ULL;
constexpr uint64_t kParf   = 0x01c00000ULL;
constexpr uint64_t kPhy    = 0x01c06000ULL;
constexpr uint64_t kTcsrCc = 0x01fd5000ULL;
constexpr uint64_t kDmCore = 0x400000000ULL;
constexpr uint64_t kIatu   = 0x410000000ULL;

constexpr uint32_t kGpioWlanEn  = 16u;
constexpr uint32_t kGpioSwCtrl  = 18u;
constexpr uint32_t kGpioWlanSw  = 19u;
constexpr uint32_t kGpioPerst   = 102u;
constexpr uint32_t kGpioClkReq  = 103u;
constexpr uint32_t kGpioWake    = 104u;
constexpr uint32_t kGpioHostSol = 204u;

constexpr uint32_t kVoteAggreOff  = 0x52000u;
constexpr uint32_t kVoteAggreBit  = (1u << 12) | (1u << 19) | (1u << 22);
constexpr uint32_t kVotePcie0Off  = 0x52008u;
constexpr uint32_t kVotePcie0Bits = 0x6fu;
constexpr uint32_t kVotePhyAuxOff = 0x52018u;
constexpr uint32_t kVotePhyAuxBit = (1u << 31);

constexpr uint32_t kPcie0BcrOff         = 0x6b000u;
constexpr uint32_t kPcie0GdscOff        = 0x6b004u;
constexpr uint32_t kPcie0SlvHalt        = 0x6b020u;
constexpr uint32_t kPcie0MstrHalt       = 0x6b030u;
constexpr uint32_t kPcie0CfgHalt        = 0x6b040u;
constexpr uint32_t kPcie0AuxHalt        = 0x6b044u;
constexpr uint32_t kPcie0PhyAuxHalt     = 0x6b054u;
constexpr uint32_t kPcie0PipeHalt       = 0x6b064u;
constexpr uint32_t kPcie0PhyRchngHalt   = 0x6b074u;
constexpr uint32_t kPcie0PhyRchngCmd    = 0x6b078u;
constexpr uint32_t kPcie0PhyRchngCfg    = 0x6b07cu;
constexpr uint32_t kPcie0PipeMux        = 0x6b090u;
constexpr uint32_t kPcie0PhyGdscOff     = 0x6c000u;
constexpr uint32_t kPcie0PhyBcrOff      = 0x6c01cu;
constexpr uint32_t kPcie0PhyNocsrBcrOff = 0x6c028u;

constexpr uint32_t kParfSysCtrl     = 0x0000u;
constexpr uint32_t kParfPmCtrl      = 0x0020u;
constexpr uint32_t kParfPhyCtrl     = 0x0040u;
constexpr uint32_t kParfMhiClkReset = 0x0174u;
constexpr uint32_t kParfAxiHalt     = 0x01a8u;
constexpr uint32_t kParfLtssm       = 0x01b0u;
constexpr uint32_t kParfDbiBase     = 0x0350u;
constexpr uint32_t kParfDbiBaseHi   = 0x0354u;
constexpr uint32_t kParfSlvSpace    = 0x0358u;
constexpr uint32_t kParfSlvSpaceHi  = 0x035cu;
constexpr uint32_t kParfAtuBase     = 0x0634u;
constexpr uint32_t kParfAtuBaseHi   = 0x0638u;
constexpr uint32_t kParfDeviceType  = 0x1000u;

constexpr uint32_t kDbiBusNumbers = 0x0018u;
constexpr uint32_t kDbiDebug0     = 0x0728u;
constexpr uint32_t kDbiDebug1     = 0x072cu;

struct Region {
    OSSharedPtr<IOMemoryMap> keep;
    uintptr_t va = 0;
};

bool mapRegion(uint64_t phys, uint64_t len, Region &r, IOOptionBits cache = kIOMapInhibitCache) {
    IODeviceMemory *m = IODeviceMemory::withRange(phys, len);
    if (!m) return false;
    r.keep = OSSharedPtr<IOMemoryMap>(m->map(kIOMapAnywhere | cache), OSNoRetain);
    m->release();
    r.va = r.keep ? static_cast<uintptr_t>(r.keep->getVirtualAddress()) : 0;
    return r.va != 0;
}

inline uint32_t rd32(uintptr_t b, uint32_t o) {
    return *reinterpret_cast<volatile uint32_t *>(b + o);
}

inline void wr32(uintptr_t b, uint32_t o, uint32_t v) {
    *reinterpret_cast<volatile uint32_t *>(b + o) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}
}  // namespace

#include "IcelandWifiPower.inc"
#include "IcelandWifiDma.inc"
#include "IcelandWifiPcie.inc"

namespace {
// ---- Phase 2 Ath12kWifi (nw_abi.h) Platform Callbacks ----
uint64_t pNowNs() { uint64_t ns = 0; absolutetime_to_nanoseconds(mach_absolute_time(), &ns); return ns; }
uint64_t pBootNs() { uint64_t ns = 0; absolutetime_to_nanoseconds(mach_continuous_time(), &ns); return ns; }
uint64_t pNow() { return pNowNs() / 1000000ULL; }
void pSleep(unsigned ms) { IOSleep(ms); }
void pBusyDelayUs(unsigned us) { IODelay(us); }
void pHalt() { for (;;) IOSleep(1000); }

void pPoll() {
    nw_wifi_irq_mode(gMsiAttached ? 1 : 0);
    const uint32_t pending = __atomic_exchange_n(&gMsiPending, 0u, __ATOMIC_ACQ_REL);
    if (pending) nw_wifi_irq_pending(pending);
    nw_wifi_poll();
}

bool hasSubstr(const char *s, const char *w) {
    for (; *s; ++s) {
        const char *a = s, *b = w;
        while (*a && *b && *a == *b) { ++a; ++b; }
        if (!*b) return true;
    }
    return false;
}

void pLog(int level, const char *line) {
    if (!line || !line[0]) return;
    static uint32_t nLog = 0;
    const bool important = (level <= 4) ||
                           (level <= 6 && (hasSubstr(line, "peach ") || hasSubstr(line, "wifi-net: join") ||
                                           hasSubstr(line, "wifi-net: link") || hasSubstr(line, "wifi-net: dhcp") ||
                                           hasSubstr(line, "wifi-net: en0 ") || hasSubstr(line, "wifi-net: tx ") ||
                                           hasSubstr(line, "wifi-net: rx no ") || hasSubstr(line, "wifi-net: buffers live") ||
                                           hasSubstr(line, "wifi: rx ") || hasSubstr(line, "wifi: triggering")));
    if (important || (level <= 6 && nLog < 240u)) {
        iceland_power_log("ath12k[%d]: %s\n", level, line);
        nLog++;
    }
}

void *pAlloc(size_t n) {
    uint8_t *p = static_cast<uint8_t *>(IOMalloc(n + 16u));
    if (!p) return nullptr;
    *reinterpret_cast<size_t *>(p) = n + 16u;
    return p + 16u;
}

void pFree(void *q) {
    if (!q) return;
    uint8_t *p = static_cast<uint8_t *>(q) - 16u;
    IOFree(p, *reinterpret_cast<size_t *>(p));
}

void *pDmaAlloc(size_t n, uint64_t *bus) { return wifiArenaAlloc(n, bus); }
void pDmaFree(size_t, void *p, uint64_t) { wifiArenaFree(p); }

bool boardMac(uint8_t m[6]) {
    uint64_t seed = 0x5041443350524f31ULL;
    if (IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane)) {
        if (OSData *id = OSDynamicCast(OSData, chosen->getProperty("unique-chip-id"))) {
            if (id->getLength() >= sizeof(seed)) memcpy(&seed, id->getBytesNoCopy(), sizeof(seed));
        }
        chosen->release();
    }
    uint64_t h = 0xcbf29ce484222325ULL;
    for (unsigned i = 0; i < 8u; ++i) h = (h ^ ((seed >> (8u * i)) & 0xffu)) * 0x100000001b3ULL;
    for (unsigned i = 0; i < 6u; ++i) m[i] = static_cast<uint8_t>(h >> (8u * i));
    m[0] = static_cast<uint8_t>((m[0] & 0xfeu) | 0x02u);
    return true;
}

struct FwCache { char name[32]; uint8_t *data; size_t size; bool tried; } gFw[12] = {};

int pFwGet(const char *path, const uint8_t **data, size_t *size) {
    if (!path || !data || !size) return -1;
    const char *base = path;
    for (const char *c = path; *c; ++c) if (*c == '/') base = c + 1;
    if (strcmp(base, "wlan_mac.bin") == 0) {
        static char text[40];
        static size_t len = 0;
        if (!len) {
            uint8_t m[6];
            if (!boardMac(m)) return -1;
            len = static_cast<size_t>(snprintf(text, sizeof(text), "address=%02x%02x%02x%02x%02x%02x\n",
                                               m[0], m[1], m[2], m[3], m[4], m[5]));
        }
        *data = reinterpret_cast<const uint8_t *>(text);
        *size = len;
        return 0;
    }
    if (strcmp(base, "firmware-2.bin") == 0 || strcmp(base, "board-2.bin") == 0) return -1;

    const char *srcPath = nullptr;
    if (strcmp(base, "amss.bin") == 0) srcPath = "modemraw:image/peach/amss20.bin";
    else if (strcmp(base, "m3.bin") == 0) srcPath = "modemraw:image/peach/phy_ucode20.elf";
    else if (strcmp(base, "aux_ucode.bin") == 0) srcPath = "modemraw:image/peach/aux_ucode20.elf";
    else if (strcmp(base, "qdss_trace_config.cfg") == 0 || strcmp(base, "qdss.cfg") == 0) srcPath = "modemraw:image/peach/qdss_trace_config_v2.cfg";
    else if (strcmp(base, "board.bin") == 0) srcPath = "/private/var/ngpu/firmware/wifi/peach/bdwlan.elf";
    else if (strcmp(base, "regdb.bin") == 0) srcPath = "/private/var/ngpu/firmware/wifi/peach/regdb.bin";
    else return -1;

    FwCache *slot = nullptr;
    for (auto &f : gFw) { if (f.tried && strncmp(f.name, base, sizeof(f.name)) == 0) { slot = &f; break; } }
    if (!slot) for (auto &f : gFw) if (!f.tried) { slot = &f; strlcpy(f.name, base, sizeof(f.name)); f.tried = true; break; }
    if (!slot) return -1;
    if (!slot->data && slot->size == 0) {
        if (!sheng_fw_open || !sheng_fw_read || !sheng_fw_close) return -1;
        void *h = nullptr;
        uint64_t sz = 0;
        int rc = sheng_fw_open(srcPath, &h, &sz);
        if (rc != 0 || sz == 0 || sz > 16u * 1024u * 1024u) {
            if (h) sheng_fw_close(h);
            iceland_power_log("iceland-wifi: fw '%s' open failed rc=%d\n", base, rc);
            return -1;
        }
        uint8_t *buf = static_cast<uint8_t *>(IOMalloc(static_cast<size_t>(sz)));
        if (!buf) { sheng_fw_close(h); return -1; }
        rc = sheng_fw_read(h, 0, buf, static_cast<size_t>(sz));
        sheng_fw_close(h);
        if (rc != 0) { IOFree(buf, static_cast<size_t>(sz)); return -1; }
        slot->data = buf;
        slot->size = static_cast<size_t>(sz);
        iceland_power_log("iceland-wifi: fw loaded '%s' (%zu B)\n", base, slot->size);
    }
    if (!slot->data) return -1;
    *data = slot->data;
    *size = slot->size;
    return 0;
}

volatile uint32_t gScanDoneEvents = 0u;
void onScanDone() {
    __atomic_fetch_add(&gScanDoneEvents, 1u, __ATOMIC_RELEASE);
}

// ---- Standard Ath12kWifi kern_control transport (required by nl80211_init / nw_wifi_control_bind) ----
struct WifiControlClient { uint64_t session; uint32_t unit; };
kern_ctl_ref gControlRef = nullptr;
IOLock *gControlLock = nullptr;
WifiControlClient *gControlClient = nullptr;

errno_t wifiCtlErr(int s) {
    switch (s) {
        case NW_CONTROL_OK: return 0; case NW_CONTROL_INVALID: return EINVAL;
        case NW_CONTROL_BUSY: return EWOULDBLOCK; case NW_CONTROL_NOT_READY: return ENXIO;
        case NW_CONTROL_AUTH_FAILED: return EACCES; case NW_CONTROL_TIMED_OUT: return ETIMEDOUT;
        case NW_CONTROL_UNSUPPORTED: return EOPNOTSUPP; case NW_CONTROL_NO_MEMORY: return ENOBUFS;
        case NW_CONTROL_NOT_FOUND: return ENOENT; case NW_CONTROL_STALE: return ESTALE;
        default: return EIO;
    }
}
errno_t wifiCtlConnect(kern_ctl_ref, sockaddr_ctl *addr, void **info) {
    auto *owner = static_cast<WifiControlClient *>(IOMalloc(sizeof(WifiControlClient)));
    if (!owner) return ENOMEM;
    const int st = nw_wifi_control_attach(&owner->session);
    if (st) { IOFree(owner, sizeof(*owner)); return wifiCtlErr(st); }
    owner->unit = addr->sc_unit;
    IOLockLock(gControlLock); gControlClient = owner; IOLockUnlock(gControlLock);
    *info = owner;
    return 0;
}
errno_t wifiCtlDisconnect(kern_ctl_ref, uint32_t, void *info) {
    if (!info) return 0;
    auto *owner = static_cast<WifiControlClient *>(info);
    nw_wifi_control_detach(owner->session);
    IOLockLock(gControlLock); if (gControlClient == owner) gControlClient = nullptr; IOLockUnlock(gControlLock);
    IOFree(owner, sizeof(*owner));
    return 0;
}
int wifiCtlReadMbuf(void *src, void *dst, size_t len) { return mbuf_copydata(static_cast<mbuf_t>(src), 0, len, dst); }
errno_t wifiCtlReceive(kern_ctl_ref, uint32_t, void *info, mbuf_t pkt, int) {
    auto *owner = static_cast<WifiControlClient *>(info);
    const int st = nw_wifi_control_receive(owner->session, mbuf_pkthdr_len(pkt), wifiCtlReadMbuf, pkt);
    mbuf_freem(pkt);
    return wifiCtlErr(st);
}
void wifiCtlRcvd(kern_ctl_ref, uint32_t, void *info, int) {
    nw_wifi_control_writable(static_cast<WifiControlClient *>(info)->session);
}
errno_t wifiCtlGetOpt(kern_ctl_ref, uint32_t, void *info, int opt, void *bytes, size_t *len) {
    if (opt != NW_CONTROL_GET_SESSION) return ENOPROTOOPT;
    if (!len) return EINVAL;
    if (!bytes || *len < sizeof(uint64_t)) { *len = sizeof(uint64_t); return EMSGSIZE; }
    const uint64_t s = static_cast<WifiControlClient *>(info)->session;
    memcpy(bytes, &s, sizeof(s)); *len = sizeof(s);
    return 0;
}
int wifiCtlSend(void *, uint64_t session, const void *bytes, size_t len) {
    IOLockLock(gControlLock);
    const bool active = gControlClient && gControlClient->session == session;
    const uint32_t unit = active ? gControlClient->unit : 0u;
    IOLockUnlock(gControlLock);
    if (!active) return NW_CONTROL_SEND_CLOSED;
    const errno_t r = ctl_enqueuedata(gControlRef, unit, const_cast<void *>(bytes), len, CTL_DATA_EOR);
    if (!r) return NW_CONTROL_SEND_OK;
    if (r == ENOBUFS || r == EWOULDBLOCK) return NW_CONTROL_SEND_AGAIN;
    return NW_CONTROL_SEND_CLOSED;
}
void wifiCtlWake(void *) {
    __atomic_store_n(&gMsiWake, 1u, __ATOMIC_RELEASE);
    thread_wakeup(event_t(&gMsiWake));
}
int wifiControlStart() {
    if (gControlRef) return 0;
    if (!gControlLock) gControlLock = IOLockAlloc();
    if (!gControlLock) return ENOMEM;
    kern_ctl_reg reg{};
    snprintf(reg.ctl_name, sizeof(reg.ctl_name), "%s", NW_CONTROL_NAME);
    reg.ctl_flags = CTL_FLAG_PRIVILEGED | CTL_FLAG_REG_EXTENDED;
    reg.ctl_sendsize = 256 * 1024;
    reg.ctl_recvsize = 512 * 1024;
    reg.ctl_connect = wifiCtlConnect;
    reg.ctl_disconnect = wifiCtlDisconnect;
    reg.ctl_send = wifiCtlReceive;
    reg.ctl_getopt = wifiCtlGetOpt;
    reg.ctl_rcvd = wifiCtlRcvd;
    const errno_t r = ctl_register(&reg, &gControlRef);
    if (r) return r;
    const nw_control_transport tr{ nullptr, wifiCtlSend, wifiCtlWake };
    const int st = nw_wifi_control_transport_set(&tr);
    if (st) { ctl_deregister(gControlRef); gControlRef = nullptr; return wifiCtlErr(st); }
    return 0;
}

void wifiWorker(void *arg, wait_result_t) {
    const unsigned mode = static_cast<unsigned>(reinterpret_cast<uintptr_t>(arg));
    IOSleep(2800);
    iceland_power_log("iceland-wifi: PCIe0 bring-up start (mode=%u)\n", mode);
    native_wifi_stats[0] = 1u;

    if (!wifiPowerMapRegs()) {
        iceland_power_log("iceland-wifi: register map failed\n");
        __atomic_store_n(&native_wifi_stats[0], 0xffffffffu, __ATOMIC_RELEASE);
        thread_terminate(current_thread());
        return;
    }

    if (!wifiWcnPowerUp() || !wifiPciePowerClocksUp()) {
        wifiPcieQuiesceInternal("power-fail");
        __atomic_store_n(&native_wifi_stats[0], 0xffffffffu, __ATOMIC_RELEASE);
        thread_terminate(current_thread());
        return;
    }
    native_wifi_stats[0] = 10u;

    if (!wifiPcieBringUp()) {
        wifiPcieQuiesceInternal("pcie-fail");
        __atomic_store_n(&native_wifi_stats[0], 0xffffffffu, __ATOMIC_RELEASE);
        thread_terminate(current_thread());
        return;
    }
    __atomic_store_n(&native_wifi_stats[0], 17u, __ATOMIC_RELEASE);

    if (!wifiSmmuMap()) {
        wifiPcieQuiesceInternal("smmu-fail");
        __atomic_store_n(&native_wifi_stats[0], 0xffffffffu, __ATOMIC_RELEASE);
        thread_terminate(current_thread());
        return;
    }
    __atomic_store_n(&native_wifi_stats[0], 18u, __ATOMIC_RELEASE);

    if (mode < 2u) {
        iceland_power_log("iceland-wifi: Phase 1 PASS ep=0x%08x bar0=0x%08x(0x%x) smmu=(slot=%u,bank=%u)\n",
                          gHw.epId, gHw.bar0Addr, gHw.bar0Size, gHw.smmuPlan.slot, gHw.smmuPlan.bank);
        if (opd2513_ufs_heartbeat_flush) opd2513_ufs_heartbeat_flush("wifi-phase1-pass");
        thread_terminate(current_thread());
        return;
    }

    // ---- Phase 2: Ath12kWifi (nw_abi.h) mission mode + 2.4/5 GHz scan ----
    // Wait for NGPUADD2 VFS addon mount so board.bin/regdb.bin are available.
    while (__atomic_load_n(&native_gpu_addon_stage, __ATOMIC_ACQUIRE) < 1) IOSleep(100);
    IOSleep(500);

    if (!wifiArenaInit() || !wifiPcieFindEpCaps()) {
        iceland_power_log("iceland-wifi: Phase 2 DMA arena or PCIe/MSI caps failed\n");
        wifiPcieQuiesceInternal("phase2-init-fail");
        __atomic_store_n(&native_wifi_stats[0], 0xffffffffu, __ATOMIC_RELEASE);
        thread_terminate(current_thread());
        return;
    }
    wifiPcieEnableBusMaster();

    static const struct lx_platform plat = {
        pNow, pSleep, pPoll, pLog, pHalt, pAlloc, pFree,
        pDmaAlloc, pDmaFree, wifiArenaMap, wifiArenaSync, pFwGet,
        pNowNs, pBootNs, pBusyDelayUs, _disable_preemption, _enable_preemption
    };
    static const struct nw_wifi_events ev = {
        onScanDone, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr
    };
    nw_wifi_set_platform(&plat);
    nw_wifi_set_events(&ev);
    const int ctlRc = wifiControlStart();
    iceland_power_log("iceland-wifi: Phase 2 control transport rc=%d\n", ctlRc);

    static struct nw_board board = {};
    board.bar = reinterpret_cast<void *>(gHw.bar0.va);
    board.bar_len = gHw.bar0Size;
    board.device_id = static_cast<uint16_t>(gHw.epId >> 16);
    board.msi_cap = static_cast<uint16_t>(gEpMsiCap);
    board.irq_base = 1000;
    board.cfg_read = wifiCfgRead;
    board.cfg_write = wifiCfgWrite;
    board.msi_target = wifiMsiTarget;
    board.map_phys = nullptr;
    board.diagnostics = 0;

    const int msiRc = wifiMsiAttach();
    nw_wifi_irq_mode(0);
    const int startRc = nw_wifi_start(&plat, &board);
    nw_wifi_irq_mode(gMsiAttached ? 1 : 0);
    if (gMsiAttached) nw_wifi_irq_pending(0xffffu);
    iceland_power_log("iceland-wifi: Phase 2 nw_wifi_start rc=%d msiRc=%d(spi=%u) stage=%u lastErr=%d msi=%u\n",
                      startRc, msiRc, kMsiSpi, nw_wifi_stats.stage, nw_wifi_stats.last_err,
                      static_cast<unsigned>(gMsiCount));
    if (startRc != 0) {
        __atomic_store_n(&native_wifi_stats[0], 0xffffffffu, __ATOMIC_RELEASE);
        thread_terminate(current_thread());
        return;
    }

    bool radioUp = false;
    bool scanRequested = false;
    bool scanReported = false;
    uint64_t ctlUpMs = 0ULL;
    uint64_t nextStatusMs = pNow() + 5000ULL;
    uint64_t nextLinkLogMs = 0ULL;
    uint64_t rxWdMovedMs = 0ULL, rxWdPassMs = 0ULL, rxWdKickMs = 0ULL;
    uint32_t rxWdFrames = 0u, rxWdScans = 0u;
    uint64_t sliceStarted = pNowNs();

    for (;;) {
        const int busy = nw_wifi_step();
        if (!radioUp && nw_wifi_stats.stage >= 4u) {
            radioUp = true;
            __atomic_store_n(&native_wifi_stats[0], 20u, __ATOMIC_RELEASE);
            struct nw_wifi_status st = {};
            nw_wifi_status_get(&st);
            iceland_power_log("iceland-wifi: MISSION MODE UP stage=%u msi=%u mode=%u -> nw_wifi_power(1)\n",
                              nw_wifi_stats.stage, static_cast<unsigned>(gMsiCount), mode);
            nw_wifi_power(1);
            if (mode >= 3u) {
                iceland_power_log("iceland-wifi: Phase 3 attaching en0 data plane (IcelandWifiNet)\n");
                sheng_wifi_net_start(st.mac);
            }
            if (opd2513_ufs_heartbeat_flush) opd2513_ufs_heartbeat_flush(mode >= 3u ? "wifi-phase3-en0" : "wifi-phase2-mission");
        }

        const uint64_t now = pNow();
        if (radioUp && !scanRequested) {
            nw_control_stats cs{};
            nw_wifi_control_stats_get(&cs);
            if (cs.active_session > 0ULL && ctlUpMs == 0ULL) {
                ctlUpMs = now;
                iceland_power_log("iceland-wifi: Phase 2 supplicant control session active\n");
            }
            if (ctlUpMs != 0ULL && (now - ctlUpMs >= 1000ULL)) {
                scanRequested = true;
                const int sRc = nw_wifi_scan(nullptr, 0);
                iceland_power_log("iceland-wifi: Phase 2 2.4/5GHz scan requested rc=%d\n", sRc);
            }
        }

        if (radioUp && scanRequested && !scanReported &&
            (__atomic_load_n(&gScanDoneEvents, __ATOMIC_ACQUIRE) > 0u || nw_wifi_stats.scans > 0u)) {
            scanReported = true;
            const int total = nw_wifi_bss_count();
            unsigned n24 = 0u, n5 = 0u, nOther = 0u;
            for (int i = 0; i < total; ++i) {
                struct nw_bss_info b = {};
                if (nw_wifi_bss_get(i, &b) == 0) {
                    if (b.freq_mhz >= 2400u && b.freq_mhz <= 2500u) n24++;
                    else if (b.freq_mhz >= 4900u && b.freq_mhz <= 5900u) n5++;
                    else nOther++;
                }
            }
            // Privacy: report AP counts by band ONLY — never log SSID, BSSID/MAC, or keys.
            iceland_power_log("iceland-wifi: Phase 2 PASS scan_done scans=%u bss_total=%d (2.4GHz=%u, 5GHz=%u, other=%u) seen=%u msi=%u\n",
                              nw_wifi_stats.scans, total, n24, n5, nOther,
                              nw_wifi_stats.bss_seen, static_cast<unsigned>(gMsiCount));
            if (opd2513_ufs_heartbeat_flush) opd2513_ufs_heartbeat_flush("wifi-phase2-pass");
        }

        if (now >= nextStatusMs) {
            nextStatusMs = now + 5000ULL;
            if (nw_wifi_stats.stage < 4u && gMsiAttached) nw_wifi_irq_pending(0xffffu);
            nw_control_stats cs{};
            nw_wifi_control_stats_get(&cs);
            struct nw_wifi_status st = {};
            nw_wifi_status_get(&st);
            iceland_power_log("iceland-wifi: status t=%llus stage=%u scans=%u bss=%d sta=(st=%u res=%d f=%u rssi=%d) rx=%u err=%d msi=%u ctl=%llu\n",
                              static_cast<unsigned long long>(now / 1000ULL),
                              nw_wifi_stats.stage, nw_wifi_stats.scans, nw_wifi_bss_count(),
                              st.state, st.result, st.freq_mhz, static_cast<int>(st.signal_dbm),
                              nw_wifi_stats.frames, nw_wifi_stats.last_err, static_cast<unsigned>(gMsiCount),
                              static_cast<unsigned long long>(cs.active_session));
            if (st.state == NW_STA_UP && now >= nextLinkLogMs) {
                nextLinkLogMs = now + 30000ULL;
                char link[128] = {};
                nw_wifi_link_state(link, sizeof(link));
                if (link[0]) iceland_power_log("iceland-wifi: link %s\n", link);
            }
            // RX stall watchdog: if associated with zero RX frames for 15s (excluding sleep gaps / active scans),
            // cleanly disconnect so airportd/wpa_supplicant re-associates without PCIe/firmware reset.
            if (st.state != NW_STA_UP || (rxWdPassMs && (now - rxWdPassMs) > 10000ULL) || nw_wifi_stats.scans != rxWdScans) {
                rxWdFrames = nw_wifi_stats.frames;
                rxWdScans = nw_wifi_stats.scans;
                rxWdMovedMs = now;
            } else if (nw_wifi_stats.frames != rxWdFrames) {
                rxWdFrames = nw_wifi_stats.frames;
                rxWdMovedMs = now;
            } else if (rxWdMovedMs && (now - rxWdMovedMs) >= 15000ULL && (now - rxWdKickMs) >= 30000ULL) {
                rxWdMovedMs = now;
                rxWdKickMs = now;
                iceland_power_log("iceland-wifi: rx stall 15s (rx=%u msi=%u) -> disconnect\n",
                                  nw_wifi_stats.frames, static_cast<unsigned>(gMsiCount));
                nw_wifi_disconnect();
                sheng_wifi_wake();
            }
            rxWdPassMs = now;
        }

        if (!busy) {
            if (gMsiAttached) {
                const unsigned wait = nw_wifi_wait_ms(200u);
                if (wait) wifiMsiWait(wait);
            } else {
                IOSleep(1);
            }
            sliceStarted = pNowNs();
        } else if (pNowNs() - sliceStarted >= 4000000ULL) {
            thread_yield_to_preemption();
            sliceStarted = pNowNs();
        }
    }
}
}  // namespace

extern "C" void native_wifi_logf(int level, const char *fmt, ...) {
    char line[220];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    pLog(level, line);
}

extern "C" int sheng_wifi_file(const char *name, const uint8_t **data, size_t *size) {
    return pFwGet(name, data, size);
}

extern "C" void sheng_wifi_wake(void) {
    __atomic_store_n(&gMsiWake, 1u, __ATOMIC_RELEASE);
    thread_wakeup(event_t(&gMsiWake));
}

extern "C" void iceland_wifi_runtime_wake(void) {
    if (__atomic_load_n(&gWifiInReset, __ATOMIC_ACQUIRE)) return;
    uint32_t st = 0u, ee = 99u, mhistat = 0u;
    if (gHw.dmCore.va && gMsiAttached) {
        st = rd32(gHw.dmCore.va, kMsiStatus0);
        if (st) wr32(gHw.dmCore.va, kMsiStatus0, st);
        wr32(gHw.dmCore.va, kMsiMask0, 0u);
        wr32(gHw.dmCore.va, kMsiEnable0, 0xffffffffu);
        __atomic_fetch_or(&gMsiPending, st | 0xffffu, __ATOMIC_RELEASE);
    }
    if (gHw.bar0.va && pcieLinkIsUp()) {
        uint32_t bhiOff = rd32(gHw.bar0.va, 0x28u);
        if (bhiOff >= gHw.bar0Size - 0x40u) bhiOff = 0x100u;
        ee = rd32(gHw.bar0.va, bhiOff + 0x28u);
        mhistat = rd32(gHw.bar0.va, 0x48u);
    }
    iceland_power_log("iceland-wifi: wake MSI refresh st=0x%x attached=%u ee=%u mhistat=0x%08x\n",
                      st, gMsiAttached ? 1u : 0u, ee, mhistat);
    sheng_wifi_wake();
}

extern "C" int boot_kthread_report(const char *, char *out, unsigned size) {
    if (out && size) out[0] = '\0';
    return 0;
}

extern "C" unsigned boot_cpu_kick(char *out, unsigned size) {
    if (out && size) out[0] = '\0';
    return 0;
}

extern "C" int iceland_peach_cold_reset_retrain(void) {
    return wifiPcieColdResetRetrain();
}

extern "C" void iceland_wifi_pcie_quiesce(void) {
    wifiPcieQuiesceInternal("halt-restart");
}

extern "C" void iceland_wifi_probe(void) {
    static volatile uint32_t gProbeStarted = 0u;
    unsigned mode = 0;
    if (!PE_parse_boot_argn("wifi", &mode, sizeof(mode)) || mode == 0u) return;
    if (__atomic_exchange_n(&gProbeStarted, 1u, __ATOMIC_ACQ_REL)) return;
    thread_t th = nullptr;
    if (kernel_thread_start(wifiWorker, reinterpret_cast<void *>(static_cast<uintptr_t>(mode)), &th) == KERN_SUCCESS) {
        thread_deallocate(th);
    }
}
