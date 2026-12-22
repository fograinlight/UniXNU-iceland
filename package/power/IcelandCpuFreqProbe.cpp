// SPDX-License-Identifier: BSD-2-Clause-Patent
// OnePlus Pad 3 Pro (OPD2513 / SM8850P) Oryon V3 CPU Frequency Control via ARM SCMI Protocol 0x13
// over qcom,pdp0@0x19980000 + pdp-sram@81f08000 (verified from live.dts lines 131-271 & 13427-13514).
//
// Hardware facts (live.dts):
//   - Cluster 0 (6x Oryon M cores cpu@0..500):   clocks = <pdp-scmi-perf 0> -> SCMI Perf Domain 0
//   - Cluster 1 (2x Oryon P cores cpu@10000..1): clocks = <pdp-scmi-perf 1> -> SCMI Perf Domain 1
//   - pdp-sram@81f08000: pdp_rx (scmi-shmem@0, 0x80 B) @ 0x81f08000, pdp_tx (scmi-shmem@100, 0x80 B) @ 0x81f08100
//   - qcom,pdp0@0x19980000: tx @ 0x19980000 (0x300), rx @ 0x17610000 (0x4c08), mboxes = <pdp0 0, pdp0 1>
//   - qcom-cpucp-mbox.c: APSS_CPUCP_TX_MBOX_CMD(ch) = 0x100 + ch * 8, +0x4 cmd word (0x104 for ch 0).
//
// Boot args:
//   cpufreq=1  read-only probe: query SCMI Base/Perf versions, domain OPP tables & current clocks
//   cpufreq=2  set Cluster 0 & Cluster 1 to highest allowed OPP (optional cpufreq-cap=<MHz>) + verify readback
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

extern "C" {
void iceland_power_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void iceland_cpufreq_probe(void);
void iceland_cpufreq_sleep(bool entering);
void iceland_input_boost(uint32_t ms);
void iceland_gpu_input_boost(uint32_t ms) __attribute__((weak_import));
void iceland_gpu_activity_notify(uint32_t busyPct);
int32_t iceland_soc_max_temp_deci(void);
int32_t iceland_cpu_temp_deci(unsigned domain);
uint32_t iceland_cpu_temp_checks(void);
int32_t iceland_battery_temp_deci(void) __attribute__((weak_import));
extern volatile uint32_t iceland_pm_lpm __attribute__((weak_import));
void iceland_thermal_update_iopm(uint32_t warn, uint32_t cpuSpeedPct) __attribute__((weak_import));
void iceland_cpu_telemetry(uint32_t out[8]);
// XNU kernel per-CPU load telemetry (statically linked into kernel, weak_import for safety).
extern void *processor_array[] __attribute__((weak_import));
extern void processor_cpu_load_info(void *processor, uint32_t ticks[4]) __attribute__((weak_import));
}

namespace {
volatile uint64_t gBootBoostUntilNs = 0;
volatile uint64_t gInputBoostUntilNs = 0;
volatile uint64_t gGpuLightUntilNs = 0;
volatile uint64_t gGpuHeavyUntilNs = 0;
volatile uint64_t gWakeCapUntilNs = 0;
volatile uint32_t gWakeFreshSample = 0;
volatile int32_t  gSocMaxTempDeci = 450;
volatile uint32_t gBoostWait = 0;
volatile uint32_t gCpuSleepLocked = 0;
volatile uint32_t gCpuSleepParked = 0;
volatile uint32_t gCpuWorkerReady = 0;
volatile uint32_t gCpuLiveMHz[2]      = { 0u, 0u };
volatile uint32_t gCpuLiveMaxMHz[2]   = { 0u, 0u };
volatile uint32_t gCpuLiveUtilPct[2]  = { 0u, 0u };
volatile int32_t  gCpuLiveTempDeci[2] = { -1000, -1000 };
volatile uint32_t gCpuTempChecks      = 0u;

uint64_t nowNs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}

constexpr uint64_t kPdpSramBase   = 0x81f08000ULL;
constexpr uint64_t kPdpSramSize   = 0x1000ULL;     // covers 0x81f08000 (rx) and 0x81f08100 (tx)
constexpr uint32_t kPdpTxShmemOff = 0x100u;        // pdp_tx = 0x81f08100 (0x80 B)
constexpr uint64_t kPdpTxMboxBase = 0x19980000ULL; // qcom,pdp0 tx doorbell
constexpr uint64_t kPdpTxMboxSize = 0x1000ULL;
constexpr uint32_t kTxMboxCmd0Off = 0x100u;        // APSS_CPUCP_TX_MBOX_CMD(0)
constexpr uint32_t kTxMboxCmdWord = 0x104u;        // + APSS_CPUCP_MBOX_CMD_OFF (0x4)

// SM8850P PDP fast-channel LEVEL_SET registers (channel 3 cmd + doorbell 0xf)
constexpr uint64_t kFcPageBase[2] = { 0x19980000ULL, 0x1a980000ULL };
constexpr uint32_t kFcCmdOff      = 0x118u;
constexpr uint32_t kFcDbOff       = 0x11cu;
constexpr uint32_t kFcDbSet       = 0xfu;

// SM8850P CPU TSENS TM blocks: tsens1 (0x0c22a000, 12 sensors -> dom0), tsens3 (0x0c22c000, 4 sensors -> dom1)
constexpr uint64_t kTsensBase[2]  = { 0x0c22a000ULL, 0x0c22c000ULL };
constexpr uint32_t kTsensCount[2] = { 12u, 4u };
constexpr int32_t  kHotDeci       = 800;   // 80.0 C: gentle step-down to sustained tablet floor
constexpr int32_t  kCoolDeci      = 720;   // 72.0 C: climb back +1 level per 1000 ms
constexpr int32_t  kTooHotDeci    = 860;   // 86.0 C: faster step-down to cool-down floor + 10 s hold
constexpr int32_t  kEmergDeci     = 920;   // 92.0 C: instant emergency clamp to emergMin

// Standard ARM SCMI shared memory layout (DEN0056)
struct ScmiShmem {
    uint32_t reserved;
    uint32_t channel_status;  // bit 0: 1 = free, 0 = busy; bit 1: error
    uint32_t reserved2[2];
    uint32_t flags;           // bit 0: 0 = polling, 1 = interrupt
    uint32_t length;          // 4 + payload bytes
    uint32_t msg_header;      // [27:18]=token, [17:10]=proto_id, [9:8]=type(0=cmd), [7:0]=msg_id
    uint32_t payload[24];
};

constexpr uint8_t kProtoBase = 0x10u;
constexpr uint8_t kProtoPerf = 0x13u;

constexpr uint8_t kMsgVersion         = 0x00u;
constexpr uint8_t kMsgAttributes      = 0x01u;
constexpr uint8_t kPerfDomainAttrs    = 0x03u;
constexpr uint8_t kPerfDescribeLevels = 0x04u;
constexpr uint8_t kPerfLevelSet       = 0x07u;
constexpr uint8_t kPerfLevelGet       = 0x08u;

struct Win { IOMemoryMap *map = nullptr; uintptr_t va = 0; };

bool mapWin(Win &w, uint64_t base, uint64_t size) {
    IODeviceMemory *m = IODeviceMemory::withRange(base, size);
    w.map = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (m) m->release();
    w.va = w.map ? static_cast<uintptr_t>(w.map->getVirtualAddress()) : 0;
    return w.va != 0;
}

inline uint32_t rd32(uintptr_t addr) {
    uint32_t v = *reinterpret_cast<volatile uint32_t *>(addr);
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}
inline void wr32(uintptr_t addr, uint32_t v) {
    *reinterpret_cast<volatile uint32_t *>(addr) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

struct ScmiCtx {
    Win sram, txMbox;
    uint32_t token = 1;
    bool use64Doorbell = false;
};

int scmiXfer(ScmiCtx &ctx, uint8_t proto, uint8_t msgId,
             const uint32_t *txWords, unsigned txCount,
             uint32_t *rxWords, unsigned maxRxWords, unsigned *outRxWords) {
    uintptr_t sh = ctx.sram.va + kPdpTxShmemOff;
    uint32_t st = rd32(sh + 0x04);
    if (st == 0xffffffffu) return -19;
    for (unsigned t = 0; t < 200 && !(st & 1u); ++t) {
        IODelay(100);
        st = rd32(sh + 0x04);
    }
    if (!(st & 1u)) return -110;

    uint32_t tok = (ctx.token++) & 0x3ffu;
    uint32_t hdr = (tok << 18) | ((uint32_t)proto << 10) | (uint32_t)msgId;

    wr32(sh + 0x10, 0u);                              // flags = 0 (polling)
    wr32(sh + 0x14, 4u + txCount * 4u);               // length
    wr32(sh + 0x18, hdr);                             // msg_header
    for (unsigned i = 0; i < txCount; ++i) {
        wr32(sh + 0x1c + i * 4u, txWords[i]);
    }
    // Clear channel_status bit 0 -> busy
    wr32(sh + 0x04, 0u);

    // Ring qcom,pdp0 TX channel 0 doorbell:
    // Standard qcom-cpucp-mbox writes 1 to +0x104 (APSS_CPUCP_TX_MBOX_CMD(0) + APSS_CPUCP_MBOX_CMD_OFF).
    if (ctx.use64Doorbell) {
        wr32(ctx.txMbox.va + kTxMboxCmd0Off, 1u);
    }
    wr32(ctx.txMbox.va + kTxMboxCmdWord, 1u);

    // Poll for completion (channel_status bit 0 set back to 1 by PDP firmware, up to 50 ms)
    bool done = false;
    for (unsigned t = 0; t < 500; ++t) {
        st = rd32(sh + 0x04);
        if (st & 1u) { done = true; break; }
        IODelay(100);
    }
    if (!done) return -110;
    if (st & 2u) return -5;

    uint32_t rlen = rd32(sh + 0x14);
    if (rlen < 8u || rlen > 0x64u) return -22;
    unsigned words = (rlen - 4u) / 4u;
    uint32_t status = rd32(sh + 0x1c);
    if (outRxWords) *outRxWords = words > 1 ? words - 1 : 0;
    for (unsigned i = 1; i < words && (i - 1) < maxRxWords; ++i) {
        rxWords[i - 1] = rd32(sh + 0x1c + i * 4u);
    }
    return (int32_t)status;
}

struct PerfOpp {
    uint32_t perfVal;
    uint32_t powerCost;
    uint32_t latency;
    uint32_t freqKHz;  // SCMI v3.1+ level_index / indicative_freq or perfVal * freq_scale
};

void cpufreqWorker(void *arg, wait_result_t) {
    const unsigned mode = static_cast<unsigned>(reinterpret_cast<uintptr_t>(arg));
    unsigned capMHz = 0;
    (void)PE_parse_boot_argn("cpufreq-cap", &capMHz, sizeof capMHz);
    IOSleep(1200);

    ScmiCtx ctx;
    if (!mapWin(ctx.sram, kPdpSramBase, kPdpSramSize) ||
        !mapWin(ctx.txMbox, kPdpTxMboxBase, kPdpTxMboxSize)) {
        iceland_power_log("[cpufreq] MMIO map failed\n");
        thread_terminate(current_thread());
        return;
    }

    const uint32_t initSt = rd32(ctx.sram.va + kPdpTxShmemOff + 0x04);
    iceland_power_log("[cpufreq] SM8850P PDP-SCMI probe mode=%u cap=%uMHz shmem_st=0x%08x\n",
                      mode, capMHz, initSt);

    uint32_t rx[20] = {};
    unsigned rxN = 0;
    int rc = scmiXfer(ctx, kProtoBase, kMsgVersion, nullptr, 0, rx, 20, &rxN);
    if (rc == -110) {
        // Fallback: retry doorbell writing both low and high 32-bit words of channel 0
        ctx.use64Doorbell = true;
        // Restore channel free if timed out? Wait: only retry if PDP freed it or try once more cleanly
        iceland_power_log("[cpufreq] PDP-SCMI base version timeout on +0x104 (st=0x%08x), retrying 64b doorbell\n",
                          rd32(ctx.sram.va + kPdpTxShmemOff + 0x04));
        wr32(ctx.sram.va + kPdpTxShmemOff + 0x04, 1u);
        rc = scmiXfer(ctx, kProtoBase, kMsgVersion, nullptr, 0, rx, 20, &rxN);
    }
    if (rc != 0) {
        iceland_power_log("[cpufreq] PDP-SCMI BASE_VERSION failed rc=%d (st=0x%08x)\n",
                          rc, rd32(ctx.sram.va + kPdpTxShmemOff + 0x04));
        thread_terminate(current_thread());
        return;
    }
    const uint32_t baseVer = rxN >= 1 ? rx[0] : 0;

    uint32_t perfVer = 0, perfAttr = 0;
    rc = scmiXfer(ctx, kProtoPerf, kMsgVersion, nullptr, 0, rx, 20, &rxN);
    if (rc == 0 && rxN >= 1) perfVer = rx[0];
    rc = scmiXfer(ctx, kProtoPerf, kMsgAttributes, nullptr, 0, rx, 20, &rxN);
    if (rc == 0 && rxN >= 1) perfAttr = rx[0];
    const unsigned numDomains = perfAttr & 0xffffu;
    iceland_power_log("[cpufreq] PDP-SCMI ready base=0x%x perf=0x%x domains=%u (attr=0x%08x)\n",
                      baseVer, perfVer, numDomains, perfAttr);

    Win fcWin[2], tsensWin[2];
    fcWin[0].va = ctx.txMbox.va; // 0x19980000 already mapped
    (void)mapWin(fcWin[1], kFcPageBase[1], 0x1000ULL);
    (void)mapWin(tsensWin[0], kTsensBase[0], 0x1000ULL);
    (void)mapWin(tsensWin[1], kTsensBase[1], 0x1000ULL);

    auto fcSetLevel = [&](unsigned d, uint32_t lvl) -> bool {
        if (d >= 2u || !fcWin[d].va) return false;
        wr32(fcWin[d].va + kFcCmdOff, lvl);
        wr32(fcWin[d].va + kFcDbOff, kFcDbSet);
        return true;
    };

    auto readDomainTempDeci = [&](unsigned d) -> int32_t {
        if (d >= 2u || !tsensWin[d].va) return -1000;
        int32_t hottest = -1000;
        for (uint32_t i = 0; i < kTsensCount[d]; ++i) {
            uint32_t v = rd32(tsensWin[d].va + 0xa0u + 4u * i);
            if (!(v & (1u << 21))) continue;
            int32_t deci = (int32_t)((v & 0xfffu) << 20) >> 20;
            if (deci > hottest) hottest = deci;
        }
        return hottest;
    };

    uint32_t domTarget[2] = { 0, 0 };
    uint32_t domCur[2] = { 0, 0 };
    uint32_t domSustPerf[2] = { 0, 0 };
    uint32_t domSustKHz[2] = { 0, 0 };

    const unsigned scanDomains = numDomains > 2u ? 2u : numDomains;
    for (unsigned d = 0; d < scanDomains; ++d) {
        uint32_t domArg = d;
        char domName[17] = {};
        uint32_t domFlags = 0, domSustainedKHz = 0, domSustainedPerf = 0, domMult = 0;
        if (scmiXfer(ctx, kProtoPerf, kPerfDomainAttrs, &domArg, 1, rx, 20, &rxN) == 0 && rxN >= 5) {
            domFlags = rx[0];
            domSustainedKHz = rx[2];
            domSustainedPerf = rx[3];
            memcpy(domName, &rx[4], 16);
            domName[16] = 0;
            if (rxN >= 9) domMult = rx[8]; // SCMI v3.2 perf_freq_mult
        }
        domSustPerf[d] = domSustainedPerf;
        domSustKHz[d] = domSustainedKHz;

        uint32_t curLevel = 0;
        int getRc = scmiXfer(ctx, kProtoPerf, kPerfLevelGet, &domArg, 1, rx, 20, &rxN);
        if (getRc == 0 && rxN >= 1) curLevel = rx[0];

        // Probe first page of PERF_DESCRIBE_LEVELS to inspect SCMI v4.0 OPP table layout
        uint32_t descArgs[2] = { d, 0u };
        uint32_t descRx[20] = {};
        unsigned descN = 0;
        if (scmiXfer(ctx, kProtoPerf, kPerfDescribeLevels, descArgs, 2, descRx, 20, &descN) == 0 && descN >= 6) {
            iceland_power_log("[cpufreq] dom%u desc0 n=%u num=0x%x w=(%u,%u,%u,%u,%u | %u,%u,%u,%u,%u)\n",
                              d, descN, descRx[0],
                              descRx[1], descRx[2], descRx[3], descRx[4], descRx[5],
                              descN > 6 ? descRx[6] : 0u, descN > 7 ? descRx[7] : 0u,
                              descN > 8 ? descRx[8] : 0u, descN > 9 ? descRx[9] : 0u,
                              descN > 10 ? descRx[10] : 0u);
        }

        auto toMHz = [&](uint32_t pv) -> uint32_t {
            if (domSustainedPerf && domSustainedKHz)
                return (uint32_t)((uint64_t)pv * domSustainedKHz / ((uint64_t)domSustainedPerf * 1000ULL));
            return pv > 10000u ? pv / 1000u : pv;
        };

        // On SM8850P PDP-SCMI v4.0, PERF_LEVEL_GET/SET take the domain performance level index (0..domSustainedPerf).
        uint32_t bestPerf = domSustainedPerf;
        if (capMHz && domSustainedPerf && domSustainedKHz) {
            uint64_t capped = ((uint64_t)capMHz * 1000ULL * domSustainedPerf) / domSustainedKHz;
            if (capped < 1ULL) capped = 1ULL;
            if (capped < bestPerf) bestPerf = (uint32_t)capped;
        }
        domTarget[d] = bestPerf;
        domCur[d] = curLevel;

        iceland_power_log("[cpufreq] dom%u '%s' flags=0x%x sust=%uMHz(%u) mult=%u cur=%u(%uMHz) target=%u(%uMHz)\n",
                          d, domName, domFlags, domSustainedKHz / 1000u, domSustainedPerf, domMult,
                          curLevel, toMHz(curLevel), bestPerf, toMHz(bestPerf));

        if (mode >= 2u && bestPerf > 0u && bestPerf != curLevel) {
            bool usedFc = fcSetLevel(d, bestPerf);
            int setRc = 0;
            if (!usedFc) {
                uint32_t setArgs[2] = { d, bestPerf };
                setRc = scmiXfer(ctx, kProtoPerf, kPerfLevelSet, setArgs, 2, rx, 20, &rxN);
            }
            IOSleep(20);
            uint32_t afterLevel = 0;
            (void)scmiXfer(ctx, kProtoPerf, kPerfLevelGet, &domArg, 1, rx, 20, &rxN);
            if (rxN >= 1) afterLevel = rx[0];
            domCur[d] = afterLevel ? afterLevel : bestPerf;
            iceland_power_log("[cpufreq] dom%u %s=%u(%uMHz) rc=%d -> now=%u(%uMHz) t=%d.%dC\n",
                              d, usedFc ? "fc_set" : "set", bestPerf, toMHz(bestPerf), setRc,
                              afterLevel, toMHz(afterLevel),
                              readDomainTempDeci(d) / 10, (readDomainTempDeci(d) < 0 ? -readDomainTempDeci(d) : readDomainTempDeci(d)) % 10);
        }
    }

    // SM8850P Dual-Cluster Load-Driven DVFS + Differentiated Boost + TSENS Thermal Guard:
    //   - Cluster 0 (CPU 0..5, 6x Oryon M, up to 3.63 GHz) and Cluster 1 (CPU 6..7, 2x Oryon P,
    //     up to 4.23 GHz) scale INDEPENDENTLY based on real per-core XNU utilization + input/GPU hints.
    //   - Active tick: 25 ms; Idle tick: 100 ms; TSENS thermal guard: 500 ms.
    if (mode >= 2u && (tsensWin[0].va || tsensWin[1].va) && (domTarget[0] || domTarget[1])) {
        auto domMHz = [&](unsigned d, uint32_t pv) -> uint32_t {
            if (domSustPerf[d] && domSustKHz[d])
                return (uint32_t)((uint64_t)pv * domSustKHz[d] / ((uint64_t)domSustPerf[d] * 1000ULL));
            return pv;
        };
        auto pctLvl = [&](unsigned d, uint32_t pct) -> uint32_t {
            uint32_t v = (domTarget[d] * pct + 50u) / 100u;
            if (v < 1u) v = 1u;
            if (v > domTarget[d]) v = domTarget[d];
            return v;
        };
        uint32_t thermalCap[2] = { domTarget[0], domTarget[1] };
        uint32_t idleLvl[2] = { 1u, 1u }; // Deep idle OPP (~384-550 MHz) for minimal idle leakage
        uint32_t floorLvl[2] = {
            domTarget[0] > 19u ? 19u : 8u,
            domTarget[1] > 17u ? 17u : 8u,
        };
        const uint32_t severeFloorLvl[2] = {
            domTarget[0] > 15u ? 15u : 6u,
            domTarget[1] > 13u ? 13u : 5u,
        };
        const uint32_t inputFloor[2]    = { pctLvl(0, 78u), pctLvl(1, 65u) };
        const uint32_t gpuLightFloor[2] = { pctLvl(0, 62u), pctLvl(1, 40u) };
        const uint32_t gpuHeavyFloor[2] = { pctLvl(0, 82u), pctLvl(1, 78u) };
        const uint32_t wakeCapLvl[2]    = { pctLvl(0, 74u), pctLvl(1, 62u) }; // 5 s post-wake efficiency cap (~2.7 GHz)
        const uint32_t bootCapLvl[2]    = { pctLvl(0, 82u), pctLvl(1, 74u) }; // fast yet cool boot (~2.96 / 3.21 GHz)
        const uint32_t lpmCapLvl[2]     = { pctLvl(0, 62u), pctLvl(1, 52u) }; // ~2.2 GHz on both clusters under Low Power Mode
        bool throttled[2] = { false, false };
        uint32_t downHold[2] = { 0, 0 };
        uint32_t lastUtil[2] = { 0, 0 };
        uint64_t hotHoldUntilNs[2] = { 0, 0 };

        // Per-core CPU tick tracking (CPU 0..5 -> dom0, CPU 6..7 -> dom1).
        // XNU processor_cpu_load_info ticks at 100 Hz (10 ms/tick); wait until at least 8 ticks
        // (~80-100 ms) have elapsed before computing a window so short background wakeups do not
        // quantize to 100% and spike the entire cluster to max voltage.
        const bool hasCpuLoad = (&processor_array != nullptr) && (&processor_cpu_load_info != nullptr);
        uint32_t prevBusy[8] = {};
        uint32_t prevTotal[8] = {};
        bool loadPrimed = false;
        auto sampleClusterUtil = [&](uint32_t outUtil[2]) -> bool {
            outUtil[0] = lastUtil[0];
            outUtil[1] = lastUtil[1];
            if (!hasCpuLoad) return false;
            uint32_t sumUtil[2] = { 0u, 0u };
            uint32_t cnt[2] = { 0u, 0u };
            uint32_t maxU[2] = { 0u, 0u };
            uint32_t curBusy[8] = {};
            uint32_t curTotal[8] = {};
            uint32_t maxDeltaTot = 0u;
            for (unsigned cpu = 0; cpu < 8u; ++cpu) {
                void *proc = processor_array[cpu];
                if (!proc) continue;
                uint32_t ticks[4] = {};
                processor_cpu_load_info(proc, ticks);
                curBusy[cpu] = ticks[0] + ticks[1] + ticks[3]; // USER + SYSTEM + NICE
                curTotal[cpu] = curBusy[cpu] + ticks[2];       // + IDLE
                if (loadPrimed) {
                    const uint32_t dTot = curTotal[cpu] - prevTotal[cpu];
                    if (dTot > maxDeltaTot) maxDeltaTot = dTot;
                }
            }
            if (!loadPrimed) {
                for (unsigned cpu = 0; cpu < 8u; ++cpu) {
                    prevBusy[cpu] = curBusy[cpu];
                    prevTotal[cpu] = curTotal[cpu];
                }
                loadPrimed = true;
                return false;
            }
            if (maxDeltaTot < 4u) {
                return true; // Hold previous window until >= ~40 ms of ticks accumulate
            }
            bool anyValid = false;
            for (unsigned cpu = 0; cpu < 8u; ++cpu) {
                if (!processor_array[cpu]) continue;
                const uint32_t dBusy = curBusy[cpu] - prevBusy[cpu];
                const uint32_t dTot = curTotal[cpu] - prevTotal[cpu];
                prevBusy[cpu] = curBusy[cpu];
                prevTotal[cpu] = curTotal[cpu];
                if (dTot > 0u) {
                    uint32_t u = (dBusy * 100u) / dTot;
                    if (u > 100u) u = 100u;
                    const unsigned cl = (cpu < 6u) ? 0u : 1u;
                    sumUtil[cl] += u;
                    cnt[cl] += 1u;
                    if (u > maxU[cl]) maxU[cl] = u;
                    anyValid = true;
                }
            }
            for (unsigned cl = 0; cl < 2u; ++cl) {
                const uint32_t avg = cnt[cl] ? (sumUtil[cl] / cnt[cl]) : 0u;
                // Respect single-thread UI/WindowServer bursts (maxU >= 45%) so dragging/compositing never stalls
                // on a 134-400 MHz cluster, while still blending tiny background wakeups (< 30%).
                if (maxU[cl] >= 35u) outUtil[cl] = maxU[cl];
                else if (maxU[cl] >= 20u) outUtil[cl] = (avg + maxU[cl] * 2u) / 3u;
                else outUtil[cl] = (avg * 2u + maxU[cl]) / 3u;
            }
            return anyValid;
        };

        uint64_t lastTsensNs = 0;
        uint64_t lastThermalUpNs = 0;
        uint64_t lastLogNs = 0;
        // 25 s boot boost for fast launchd/WindowServer bring-up before entering cool dynamic DVFS.
        __atomic_store_n(&gBootBoostUntilNs, nowNs() + 25000000000ULL, __ATOMIC_RELEASE);
        for (unsigned d = 0; d < scanDomains; ++d) {
            __atomic_store_n(&gCpuLiveMaxMHz[d], domMHz(d, domTarget[d]), __ATOMIC_RELEASE);
            __atomic_store_n(&gCpuLiveMHz[d], domMHz(d, domCur[d]), __ATOMIC_RELEASE);
        }
        iceland_power_log("[cpufreq] SM8850P dual-cluster DVFS active (load_telemetry=%d d0_max=%uMHz d1_max=%uMHz)\n",
                          hasCpuLoad ? 1 : 0, domMHz(0, domTarget[0]), domMHz(1, domTarget[1]));
        __atomic_store_n(&gCpuWorkerReady, 1u, __ATOMIC_RELEASE);

        for (;;) {
            if (__atomic_load_n(&gCpuSleepLocked, __ATOMIC_ACQUIRE) != 0u) {
                for (unsigned d = 0; d < scanDomains; ++d) {
                    if (!domTarget[d]) continue;
                    if (domCur[d] != idleLvl[d]) {
                        if (fcSetLevel(d, idleLvl[d])) domCur[d] = idleLvl[d];
                    }
                    __atomic_store_n(&gCpuLiveMHz[d], domMHz(d, domCur[d]), __ATOMIC_RELEASE);
                }
                __atomic_store_n(&gCpuSleepParked, 1u, __ATOMIC_RELEASE);
                while (__atomic_load_n(&gCpuSleepLocked, __ATOMIC_ACQUIRE) != 0u) {
                    uint64_t sleepDl = 0;
                    clock_interval_to_deadline(200, NSEC_PER_MSEC, &sleepDl);
                    (void)assert_wait_deadline(event_t(&gBoostWait), THREAD_UNINT, sleepDl);
                    thread_block(THREAD_CONTINUE_NULL);
                }
                __atomic_store_n(&gCpuSleepParked, 0u, __ATOMIC_RELEASE);
                lastTsensNs = 0;
                continue;
            }
            const uint64_t now0 = nowNs();
            const bool wakeFresh = (__atomic_exchange_n(&gWakeFreshSample, 0u, __ATOMIC_ACQ_REL) != 0u);
            const bool anyBoost0 =
                (now0 < __atomic_load_n(&gBootBoostUntilNs, __ATOMIC_ACQUIRE)) ||
                (now0 < __atomic_load_n(&gInputBoostUntilNs, __ATOMIC_ACQUIRE)) ||
                (now0 < __atomic_load_n(&gGpuLightUntilNs, __ATOMIC_ACQUIRE)) ||
                (now0 < __atomic_load_n(&gGpuHeavyUntilNs, __ATOMIC_ACQUIRE));
            const bool atIdle = !wakeFresh && !anyBoost0 &&
                                (domCur[0] <= idleLvl[0]) && (domCur[1] <= idleLvl[1]) &&
                                (lastUtil[0] < 10u) && (lastUtil[1] < 10u);
            if (!wakeFresh) {
                uint64_t deadline = 0;
                clock_interval_to_deadline(atIdle ? 150 : 25, NSEC_PER_MSEC, &deadline);
                (void)assert_wait_deadline(event_t(&gBoostWait), THREAD_UNINT, deadline);
                thread_block(THREAD_CONTINUE_NULL);
            }
            const uint64_t tNs = nowNs();
            const bool bootBoost  = (tNs < __atomic_load_n(&gBootBoostUntilNs, __ATOMIC_ACQUIRE));
            const bool inputBoost = (tNs < __atomic_load_n(&gInputBoostUntilNs, __ATOMIC_ACQUIRE));
            const bool gpuLight   = (tNs < __atomic_load_n(&gGpuLightUntilNs, __ATOMIC_ACQUIRE));
            const bool gpuHeavy   = (tNs < __atomic_load_n(&gGpuHeavyUntilNs, __ATOMIC_ACQUIRE));
            const bool wakeQuiet  = (tNs < __atomic_load_n(&gWakeCapUntilNs, __ATOMIC_ACQUIRE));

            uint32_t util[2] = { 0u, 0u };
            const bool utilOk = sampleClusterUtil(util);
            if (utilOk) {
                lastUtil[0] = util[0];
                lastUtil[1] = util[1];
                __atomic_store_n(&gCpuLiveUtilPct[0], util[0], __ATOMIC_RELEASE);
                __atomic_store_n(&gCpuLiveUtilPct[1], util[1], __ATOMIC_RELEASE);
            }

            // Check TSENS + battery thermal guard every 200 ms for fast down-throttle;
            // keep climb-back-up paced at 1000 ms with a 10 s hold after >= 86 C to avoid sawtooth spikes.
            if (lastTsensNs == 0 || (tNs - lastTsensNs) >= 200000000ULL) {
                lastTsensNs = tNs;
                const bool allowClimb = (lastThermalUpNs == 0 || (tNs - lastThermalUpNs) >= 1000000000ULL);
                if (allowClimb) lastThermalUpNs = tNs;
                int32_t temp[2] = { readDomainTempDeci(0), readDomainTempDeci(1) };
                const int32_t battT = (&iceland_battery_temp_deci) ? iceland_battery_temp_deci() : 250;
                if (temp[0] > -1000) __atomic_store_n(&gCpuLiveTempDeci[0], temp[0], __ATOMIC_RELEASE);
                if (temp[1] > -1000) __atomic_store_n(&gCpuLiveTempDeci[1], temp[1], __ATOMIC_RELEASE);
                int32_t maxT = (temp[0] > temp[1]) ? temp[0] : temp[1];
                if (maxT > -1000) {
                    __atomic_store_n(&gSocMaxTempDeci, maxT, __ATOMIC_RELEASE);
                }
                __atomic_fetch_add(&gCpuTempChecks, 1u, __ATOMIC_RELEASE);
                for (unsigned d = 0; d < scanDomains; ++d) {
                    if (!domTarget[d] || temp[d] <= -1000) continue;
                    uint32_t cap = thermalCap[d];
                    const uint32_t severeFloor = severeFloorLvl[d];
                    const bool holdActive = (tNs < hotHoldUntilNs[d]);
                    if (temp[d] >= kEmergDeci || battT >= 445) { // >= 92.0 C die or >= 44.5 C battery: instant emergency clamp
                        const uint32_t emergMin = (d == 0u) ? 12u : 10u;
                        hotHoldUntilNs[d] = tNs + 10000000000ULL;
                        if (cap > emergMin) {
                            cap = emergMin;
                        }
                    } else if (temp[d] >= kTooHotDeci || battT >= 425) { // >= 86 C die or >= 42.5 C battery
                        hotHoldUntilNs[d] = tNs + 10000000000ULL;
                        if (cap > severeFloor) {
                            cap = (cap > severeFloor + 4u) ? (cap - 4u) : severeFloor;
                        } else if (allowClimb && cap < severeFloor) {
                            cap = cap + 1u;
                        }
                    } else if (temp[d] >= kHotDeci || battT >= 405) { // >= 80 C die or >= 40.5 C battery
                        if (cap > floorLvl[d]) {
                            cap = (cap > floorLvl[d] + 2u) ? (cap - 2u) : floorLvl[d];
                        } else if (allowClimb && cap < floorLvl[d]) {
                            cap = cap + 1u;
                        }
                    } else if (allowClimb && temp[d] <= kCoolDeci && battT < 395 && cap < domTarget[d]) { // <= 72 C & cool battery
                        const uint32_t maxRecov = holdActive ? floorLvl[d] : domTarget[d];
                        if (cap < maxRecov) {
                            cap = (cap + 1u <= maxRecov) ? (cap + 1u) : maxRecov;
                        }
                    } else if (allowClimb && cap < floorLvl[d] && battT < 425) {
                        cap = cap + 1u;
                    }
                    if (cap != thermalCap[d]) {
                        thermalCap[d] = cap;
                        bool nowThrot = (cap < domTarget[d]);
                        if (nowThrot != throttled[d] || temp[d] >= kTooHotDeci) {
                            throttled[d] = nowThrot;
                            iceland_power_log("[cpufreq] thermal dom%u t=%d.%dC -> cap=%u(%uMHz)\n",
                                              d, temp[d] / 10, (temp[d] < 0 ? -temp[d] : temp[d]) % 10,
                                              cap, domMHz(d, cap));
                        }
                    }
                }
                if (&iceland_thermal_update_iopm != nullptr) {
                    uint32_t warn = 0u;
                    if (maxT >= kEmergDeci || battT >= 445) warn = 10u;
                    else if (maxT >= kTooHotDeci || battT >= 425) warn = 5u;
                    uint32_t minPct = 100u;
                    for (unsigned d = 0; d < scanDomains; ++d) {
                        if (!domTarget[d]) continue;
                        uint32_t p = (thermalCap[d] * 100u + domTarget[d] / 2u) / domTarget[d];
                        if (p < minPct) minPct = p;
                    }
                    iceland_thermal_update_iopm(warn, minPct);
                }
                if ((tNs - lastLogNs) >= 30000000000ULL) { // every 30 s
                    lastLogNs = tNs;
                    iceland_power_log("[cpufreq] live d0=%u/%uMHz(%u%%,%d.%dC) d1=%u/%uMHz(%u%%,%d.%dC) boost=%d%d%d\n",
                                      domMHz(0, domCur[0]), domMHz(0, thermalCap[0]), lastUtil[0],
                                      temp[0] / 10, (temp[0] < 0 ? -temp[0] : temp[0]) % 10,
                                      domMHz(1, domCur[1]), domMHz(1, thermalCap[1]), lastUtil[1],
                                      temp[1] / 10, (temp[1] < 0 ? -temp[1] : temp[1]) % 10,
                                      inputBoost ? 1 : 0, gpuLight ? 1 : 0, gpuHeavy ? 1 : 0);
                }
            }

            // Compute per-cluster target OPP independently and apply via PDP fast-channel
            const bool lpmActive = (!bootBoost && &iceland_pm_lpm != nullptr &&
                                    __atomic_load_n(&iceland_pm_lpm, __ATOMIC_RELAXED) != 0u);
            for (unsigned d = 0; d < scanDomains; ++d) {
                if (!domTarget[d]) continue;
                uint32_t effCap = thermalCap[d];
                if (lpmActive && lpmCapLvl[d] < effCap) effCap = lpmCapLvl[d];
                if (wakeQuiet && !bootBoost && !gpuHeavy && wakeCapLvl[d] < effCap) effCap = wakeCapLvl[d];
                if (bootBoost && bootCapLvl[d] < effCap) effCap = bootCapLvl[d];
                uint32_t floor = idleLvl[d];
                if (bootBoost) {
                    floor = effCap;
                } else {
                    if (inputBoost && inputFloor[d] > floor) floor = inputFloor[d];
                    if (gpuLight && gpuLightFloor[d] > floor) floor = gpuLightFloor[d];
                    if (gpuHeavy && gpuHeavyFloor[d] > floor) floor = gpuHeavyFloor[d];
                }
                if (floor > effCap) floor = effCap;

                uint32_t want = floor;
                const uint32_t curUtil = utilOk ? util[d] : 0u;
                if (utilOk) {
                    const uint32_t maxBoostThresh = (d == 1u) ? 70u : 55u;
                    if (curUtil >= maxBoostThresh) {
                        want = effCap;
                        downHold[d] = 0u;
                    } else if (curUtil >= 12u) {
                        // Target ~50% utilization with a responsive ramp base (~1.3-1.6 GHz) so UI/frame
                        // dispatch waking from 134/169 MHz deep idle never gets trapped at 400 MHz.
                        const uint32_t rampBase = pctLvl(d, 40u);
                        uint32_t base = (domCur[d] > rampBase) ? domCur[d] : rampBase;
                        uint32_t need = (base * curUtil + 49u) / 50u;
                        if (need < idleLvl[d]) need = idleLvl[d];
                        if (need > effCap) need = effCap;
                        if (need > want) want = need;
                    }
                } else if (inputBoost || gpuLight || gpuHeavy) {
                    // Fallback if kernel telemetry symbol unavailable
                    want = effCap;
                }

                if (want > effCap) want = effCap;
                if (gpuHeavy && !bootBoost && __atomic_load_n(&gSocMaxTempDeci, __ATOMIC_RELAXED) >= 850) {
                    const uint32_t gpuFirstCap = (d == 0u) ? 20u : 19u;
                    if (want > gpuFirstCap) want = gpuFirstCap;
                }
                if (want < domCur[d]) {
                    const bool trulyIdle = (!bootBoost && !inputBoost && !gpuHeavy && curUtil < 12u);
                    const uint32_t holdNeed = trulyIdle ? 1u : 2u;
                    if (++downHold[d] < holdNeed) {
                        want = domCur[d];
                    } else {
                        downHold[d] = 0u;
                        const uint32_t diff = domCur[d] - want;
                        uint32_t step = trulyIdle ? (diff > 8u ? 8u : diff) : (diff > 4u ? 2u : 1u);
                        want = (domCur[d] > want + step) ? (domCur[d] - step) : want;
                    }
                } else {
                    downHold[d] = 0u;
                }

                if (want != domCur[d]) {
                    if (fcSetLevel(d, want)) domCur[d] = want;
                }
                __atomic_store_n(&gCpuLiveMHz[d], domMHz(d, domCur[d]), __ATOMIC_RELEASE);
            }
        }
    }

    thread_terminate(current_thread());
}
}  // namespace

extern "C" int32_t iceland_soc_max_temp_deci(void) {
    return __atomic_load_n(&gSocMaxTempDeci, __ATOMIC_ACQUIRE);
}

extern "C" int32_t iceland_cpu_temp_deci(unsigned domain) {
    if (domain >= 2u) return -1000;
    return __atomic_load_n(&gCpuLiveTempDeci[domain], __ATOMIC_ACQUIRE);
}

extern "C" uint32_t iceland_cpu_temp_checks(void) {
    return __atomic_load_n(&gCpuTempChecks, __ATOMIC_ACQUIRE);
}

extern "C" void iceland_cpu_telemetry(uint32_t out[8]) {
    if (!out) return;
    out[0] = __atomic_load_n(&gCpuLiveMHz[0], __ATOMIC_ACQUIRE);
    out[1] = __atomic_load_n(&gCpuLiveMaxMHz[0], __ATOMIC_ACQUIRE);
    out[2] = __atomic_load_n(&gCpuLiveUtilPct[0], __ATOMIC_ACQUIRE);
    out[3] = (uint32_t)__atomic_load_n(&gCpuLiveTempDeci[0], __ATOMIC_ACQUIRE);
    out[4] = __atomic_load_n(&gCpuLiveMHz[1], __ATOMIC_ACQUIRE);
    out[5] = __atomic_load_n(&gCpuLiveMaxMHz[1], __ATOMIC_ACQUIRE);
    out[6] = __atomic_load_n(&gCpuLiveUtilPct[1], __ATOMIC_ACQUIRE);
    out[7] = (uint32_t)__atomic_load_n(&gCpuLiveTempDeci[1], __ATOMIC_ACQUIRE);
}

extern "C" void iceland_cpufreq_sleep(bool entering) {
    if (!__atomic_load_n(&gCpuWorkerReady, __ATOMIC_ACQUIRE)) return;
    if (entering) {
        __atomic_store_n(&gInputBoostUntilNs, 0ULL, __ATOMIC_RELEASE);
        __atomic_store_n(&gGpuLightUntilNs, 0ULL, __ATOMIC_RELEASE);
        __atomic_store_n(&gGpuHeavyUntilNs, 0ULL, __ATOMIC_RELEASE);
        __atomic_store_n(&gWakeCapUntilNs, 0ULL, __ATOMIC_RELEASE);
        __atomic_store_n(&gWakeFreshSample, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gCpuSleepParked, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gCpuSleepLocked, 1u, __ATOMIC_RELEASE);
        thread_wakeup(event_t(&gBoostWait));
        for (unsigned w = 0u; w < 60u && __atomic_load_n(&gCpuSleepParked, __ATOMIC_ACQUIRE) == 0u; w += 2u) {
            IOSleep(2);
        }
        iceland_power_log("[cpufreq] sleep park -> d0=%uMHz d1=%uMHz (parked=%u)\n",
                          __atomic_load_n(&gCpuLiveMHz[0], __ATOMIC_ACQUIRE),
                          __atomic_load_n(&gCpuLiveMHz[1], __ATOMIC_ACQUIRE),
                          __atomic_load_n(&gCpuSleepParked, __ATOMIC_ACQUIRE));
    } else {
        // Do not fire a blind 3.0/3.5 GHz + GPU L15 boost on wake; let real load/touch drive DVFS
        // under a 5 s post-wake efficiency cap so background wake bursts stay cool.
        __atomic_store_n(&gInputBoostUntilNs, 0ULL, __ATOMIC_RELEASE);
        __atomic_store_n(&gGpuLightUntilNs, 0ULL, __ATOMIC_RELEASE);
        __atomic_store_n(&gGpuHeavyUntilNs, 0ULL, __ATOMIC_RELEASE);
        __atomic_store_n(&gWakeCapUntilNs, nowNs() + 5000000000ULL, __ATOMIC_RELEASE);
        __atomic_store_n(&gWakeFreshSample, 1u, __ATOMIC_RELEASE);
        __atomic_store_n(&gCpuSleepLocked, 0u, __ATOMIC_RELEASE);
        __atomic_store_n(&gCpuSleepParked, 0u, __ATOMIC_RELEASE);
        thread_wakeup(event_t(&gBoostWait));
    }
}

extern "C" void iceland_input_boost(uint32_t ms) {
    if (__atomic_load_n(&gCpuSleepLocked, __ATOMIC_ACQUIRE) != 0u) return;
    const uint64_t until = nowNs() + (uint64_t)ms * 1000000ULL;
    uint64_t prev = __atomic_load_n(&gInputBoostUntilNs, __ATOMIC_RELAXED);
    if (until > prev) {
        __atomic_store_n(&gInputBoostUntilNs, until, __ATOMIC_RELEASE);
        if (nowNs() >= prev) {
            thread_wakeup(event_t(&gBoostWait));
        }
    }
    if (&iceland_gpu_input_boost) {
        iceland_gpu_input_boost(ms > 200u ? 200u : ms);
    }
}

extern "C" void iceland_gpu_activity_notify(uint32_t busyPct) {
    if (__atomic_load_n(&gCpuSleepLocked, __ATOMIC_ACQUIRE) != 0u) return;
    if (busyPct >= 55u) {
        const uint64_t until = nowNs() + 220000000ULL;
        uint64_t prev = __atomic_load_n(&gGpuHeavyUntilNs, __ATOMIC_RELAXED);
        if (until > prev) {
            __atomic_store_n(&gGpuHeavyUntilNs, until, __ATOMIC_RELEASE);
            if (nowNs() >= prev) thread_wakeup(event_t(&gBoostWait));
        }
    } else if (busyPct >= 25u) {
        const uint64_t until = nowNs() + 180000000ULL;
        uint64_t prev = __atomic_load_n(&gGpuLightUntilNs, __ATOMIC_RELAXED);
        if (until > prev) {
            __atomic_store_n(&gGpuLightUntilNs, until, __ATOMIC_RELEASE);
            if (nowNs() >= prev) thread_wakeup(event_t(&gBoostWait));
        }
    }
}

extern "C" void iceland_cpufreq_probe(void) {
    static bool started = false;
    if (started) return;
    unsigned mode = 0;
    if (!PE_parse_boot_argn("cpufreq", &mode, sizeof mode) || mode == 0u) return;
    started = true;
    thread_t th = nullptr;
    if (kernel_thread_start(cpufreqWorker, reinterpret_cast<void *>(static_cast<uintptr_t>(mode)), &th) == KERN_SUCCESS) {
        thread_deallocate(th);
    }
}
