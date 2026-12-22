// SPDX-License-Identifier: BSD-2-Clause-Patent
// OnePlus Pad 3 Pro (OPD2513 / SM8850P) Shared WCN786x (Peach Wi-Fi 7 + Bluetooth) Power Sequencer.
// Verified directly from live.dts (lines 8772-9070, 11887-11936, 41322-41357):
//   - 6 RPMh VRM regulators voted via APPS RSC DRV2 (0x18920000, TCS +0xd00) + cmd-db (0x81c60000):
//       L2G_E0 (1800 mV, vdd18-aon), L3G_E0 (1200 mV, vdd12-io),
//       S1J_E1 (950 mV, vdd-wlan-aon), S2J_E1 (950 mV, vdd-aon/dig/rfa0p75),
//       S7F_E0 (1330 mV, vdd-rfa1p25), S8F_E0 (1900 mV, vdd-rfa1p8).
//   - Bluetooth reset/enable pin: pmh0104@9 (SPMI SID 9) GPIO 5 (PPID 0x98c, power-source=1, active-high).
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOLocks.h>
#include <stdint.h>
#include <string.h>

extern "C" {
#include "QcomRpmh.h"
void iceland_power_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

enum { ICELAND_WCN_WLAN = 0, ICELAND_WCN_BT = 1 };
int iceland_wcn_power_get(unsigned radio);
int iceland_pcie0_phy_power_get(void);
int iceland_usb_power_get(void);
int iceland_video_rpmh_vote(uint32_t *outFoundMask);
int iceland_video_rpmh_unvote(void);
int iceland_wcn_bt_reset(bool high);
void iceland_wcn_power_dump(const char *tag);
}

namespace {
constexpr uint64_t kCmdDbBase = 0x81c60000ULL;
constexpr uint64_t kCmdDbSize = 0x00020000ULL;
constexpr uint64_t kRscDrv    = 0x18920000ULL;
constexpr uint32_t kRscTcs    = 0x0d00u;

constexpr uint64_t kSpmiCore       = 0x0c400000ULL;
constexpr uint64_t kSpmiChnlMap    = 0x0c403000ULL;
constexpr uint64_t kSpmiChnlOwner0 = 0x0c42a000ULL;
constexpr uint64_t kSpmiChnlOwner1 = 0x0c43b000ULL;
constexpr uint64_t kSpmiChnls      = 0x0c900000ULL;
constexpr uint32_t kSleepClkPpid   = 0x0bau; // pmk8850@0 gpio3 (0xb8 + 2 = 0xba, alt-sleep-clk func1 on spmi-0)
constexpr uint32_t kBtResetPpid    = 0x98cu; // pmh0104@9 gpio5 (0x88 + 4 = 0x8c, bt_en on spmi-1)

struct Win { IOMemoryMap *map = nullptr; volatile uint32_t *va = nullptr; };

bool mapWin(Win &w, uint64_t base, uint64_t size) {
    IODeviceMemory *m = IODeviceMemory::withRange(base, size);
    w.map = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (m) m->release();
    w.va = w.map ? reinterpret_cast<volatile uint32_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}
void unmapWin(Win &w) {
    if (w.map) w.map->release();
    w.map = nullptr;
    w.va = nullptr;
}

struct RailSpec {
    const char *name;
    const char *altName;
    uint32_t mv;
};

static const RailSpec kWcnRails[] = {
    { "L2G_E0", "ldog2", 1800 },
    { "L3G_E0", "ldog3", 1200 },
    { "S1J_E1", "smpj1", 1000 }, // live.dts vdd-wlan-cx max=1000mV (WLCX headroom for active TX)
    { "S2J_E1", "smpj2", 1000 }, // live.dts vdd-wlan-dig max=1000mV (AON/WLMX/RFA_0P9 headroom)
    { "S7F_E0", "smpf7", 1340 }, // live.dts vdd-wlan-rfa2 max=1340mV
    { "S8F_E0", "smpf8", 1960 }, // live.dts vdd-wlan-rfa1 1876..2000mV (5GHz RFA/PA headroom)
};

IOLock *gLock = nullptr;
bool gRailsUp = false;
bool gPcie0PhyRailsUp = false;
bool gUsbRailsUp = false;
bool gVideoRailsUp = false;
bool gBtGpioUp = false;

IOLock *getLock() {
    IOLock *l = __atomic_load_n(&gLock, __ATOMIC_ACQUIRE);
    if (l) return l;
    IOLock *cand = IOLockAlloc();
    if (!cand) return nullptr;
    if (!__atomic_compare_exchange_n(&gLock, &l, cand, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        IOLockFree(cand);
        return l;
    }
    return cand;
}

int voteWcnRails() {
    uint8_t *db = static_cast<uint8_t *>(IOMalloc(kCmdDbSize));
    if (!db) return -12;

    Win dbW, rscW;
    if (!mapWin(dbW, kCmdDbBase, kCmdDbSize)) {
        IOFree(db, kCmdDbSize);
        return -12;
    }
    for (uint64_t i = 0; i < kCmdDbSize; i += 4) {
        uint32_t w = dbW.va[i / 4];
        memcpy(db + i, &w, 4);
    }
    unmapWin(dbW);

    if (!mapWin(rscW, kRscDrv, 0x10000)) {
        IOFree(db, kCmdDbSize);
        return -12;
    }

    const uint32_t drvId = rscW.va[0];
    const QcomRscLayout layout = qcom_rsc_layout(drvId);
    const unsigned tcs = 0;
    const uint32_t tcsBit = 1u << tcs;
    rscW.va[kRscTcs / 4] |= tcsBit;
    __asm__ volatile("dsb sy" ::: "memory");

    unsigned rpmhAckOk = 0, rpmhAckTo = 0;
    auto sendActive = [&](uint32_t addr, uint32_t val) {
        QcomRpmhWrite writes[16];
        unsigned n = qcom_rpmh_active_request(&layout, tcs, &addr, &val, 1, writes, 16);
        for (unsigned i = 0; i < n; ++i) rscW.va[(kRscTcs + writes[i].offset) / 4] = writes[i].value;
        __asm__ volatile("dsb sy" ::: "memory");
        bool acked = false;
        for (unsigned u = 0; u < 200u; ++u) {
            if (rscW.va[(kRscTcs + layout.irq_status) / 4] & tcsBit) {
                acked = true;
                break;
            }
            IODelay(50);
        }
        if (acked) rpmhAckOk++; else rpmhAckTo++;
        unsigned m = qcom_rpmh_finish(&layout, tcs, writes, 16);
        for (unsigned i = 0; i < m; ++i) rscW.va[(kRscTcs + writes[i].offset) / 4] = writes[i].value;
        __asm__ volatile("dsb sy" ::: "memory");
    };

    uint32_t foundMask = 0;
    uint32_t addrs[6] = {};
    for (unsigned i = 0; i < sizeof(kWcnRails) / sizeof(kWcnRails[0]); ++i) {
        QcomRpmhResource res = {};
        int rc = qcom_cmd_db_find(db, kCmdDbSize, kWcnRails[i].name, &res);
        if (rc != 0 && kWcnRails[i].altName) {
            rc = qcom_cmd_db_find(db, kCmdDbSize, kWcnRails[i].altName, &res);
        }
        if (rc != 0) continue;
        foundMask |= (1u << i);
        addrs[i] = res.address;
        sendActive(res.address + 8u, 7u);              // VRM mode = HPM (7)
        sendActive(res.address + 0u, kWcnRails[i].mv); // VRM voltage (mV)
        sendActive(res.address + 4u, 1u);              // VRM enable = 1
        IOSleep(5);
    }

    // Vote PCIe0 NoC BCM (QPC0) so WCN786x PCIe0 DMA to DDR is unblocked
    QcomRpmhResource qpcRes = {};
    uint32_t qpcAddr = 0;
    if (qcom_cmd_db_find(db, kCmdDbSize, "QPC0", &qpcRes) == 0) {
        qpcAddr = qpcRes.address;
        sendActive(qpcRes.address, (1u << 30) | (1u << 29) | (0x400u << 14) | 0x400u);
    }

    // Vote pmk8850 wcal-pbs-supply ("vrm.wcal", live.dts:9438,40926) — RPMh PBS regulator takes VRM enable (+4) = 1
    QcomRpmhResource wcalRes = {};
    uint32_t wcalAddr = 0;
    if (qcom_cmd_db_find(db, kCmdDbSize, "vrm.wcal", &wcalRes) == 0) {
        wcalAddr = wcalRes.address;
        sendActive(wcalRes.address + 4u, 1u);
    }

    // Verified from SM8850P cmd-db: C1A_E0 / rfclka1 is bt_rf_clk1!
    static const char *const kRfClkNames[] = {
        "C1A_E0", "rfclka1", "rfclkd1", "rfclk1", "RFCLK1", "RFCLK1_E0", "lnbbclk1", "lnbbclka1",
    };
    uint32_t rfClkAddr = 0;
    const char *rfClkHit = "none";
    for (unsigned i = 0; i < sizeof(kRfClkNames) / sizeof(kRfClkNames[0]); ++i) {
        QcomRpmhResource clkRes = {};
        if (qcom_cmd_db_find(db, kCmdDbSize, kRfClkNames[i], &clkRes) == 0) {
            rfClkAddr = clkRes.address;
            rfClkHit = kRfClkNames[i];
            sendActive(clkRes.address + 4u, 1u);
            break;
        }
    }

    // Scan cmd-db using exact QcomRpmh.c layout (data area starts at byte 144, slave records at 8 + 16*s: id+0, hdrOff+2, dataOff+4, count+6)
    char clkList[192];
    size_t clkPos = 0;
    clkList[0] = '\0';
    for (uint32_t s = 0; s < 8u; ++s) {
        const uint8_t *slv = db + 8u + 16u * s;
        uint16_t sid = 0, hdrOff = 0, cnt = 0;
        memcpy(&sid, slv + 0u, 2u);
        memcpy(&hdrOff, slv + 2u, 2u);
        memcpy(&cnt, slv + 6u, 2u);
        if (!sid) break;
        const size_t heads = 144u + (size_t)hdrOff;
        if (heads + (size_t)cnt * 24u > kCmdDbSize) continue;
        for (uint32_t e = 0; e < cnt; ++e) {
            const uint8_t *ent = db + heads + 24u * e;
            char nm[9] = {};
            memcpy(nm, ent, 8u);
            bool match = false;
            for (int k = 0; nm[k]; ++k) {
                char c0 = nm[k] | 0x20, c1 = nm[k + 1] ? (nm[k + 1] | 0x20) : 0;
                if ((c0 == 'c' && c1 == 'l') || (c0 == 'r' && c1 == 'f') || (c0 == 'x' && c1 == 'o') || (c0 == 'b' && c1 == 'b')) {
                    match = true;
                    break;
                }
            }
            if (match && clkPos + 12u < sizeof(clkList)) {
                if (clkPos) clkList[clkPos++] = ',';
                for (int k = 0; nm[k] && clkPos + 1u < sizeof(clkList); ++k) clkList[clkPos++] = nm[k];
                clkList[clkPos] = '\0';
            }
        }
    }

    iceland_power_log("[wcn-pwr] RPMh rails voted mask=0x%02x drv=0x%08x rfclk=%s(0x%x) qpc0=0x%x wcal=0x%x ack=(%u,%u) addrs=(%x,%x,%x,%x,%x,%x)\n",
                      foundMask, drvId, rfClkHit, rfClkAddr, qpcAddr, wcalAddr, rpmhAckOk, rpmhAckTo,
                      addrs[0], addrs[1], addrs[2], addrs[3], addrs[4], addrs[5]);
    unmapWin(rscW);
    IOFree(db, kCmdDbSize);
    return foundMask ? 0 : -2;
}

int votePcie0PhyRails() {
    static const RailSpec kPhyRails[] = {
        { "L3I_E0", "ldoi3", 880 },  // PCIe0 QMP PHY vdda-phy (0.88 V)
        { "L1D_E0", "ldod1", 1200 }, // PCIe0 QMP PHY vdda-pll (1.20 V)
    };
    uint8_t *db = static_cast<uint8_t *>(IOMalloc(kCmdDbSize));
    if (!db) return -12;

    Win dbW, rscW;
    if (!mapWin(dbW, kCmdDbBase, kCmdDbSize)) {
        IOFree(db, kCmdDbSize);
        return -12;
    }
    for (uint64_t i = 0; i < kCmdDbSize; i += 4) {
        uint32_t w = dbW.va[i / 4];
        memcpy(db + i, &w, 4);
    }
    unmapWin(dbW);

    if (!mapWin(rscW, kRscDrv, 0x10000)) {
        IOFree(db, kCmdDbSize);
        return -12;
    }

    const uint32_t drvId = rscW.va[0];
    const QcomRscLayout layout = qcom_rsc_layout(drvId);
    const unsigned tcs = 0;
    const uint32_t tcsBit = 1u << tcs;
    rscW.va[kRscTcs / 4] |= tcsBit;
    __asm__ volatile("dsb sy" ::: "memory");

    unsigned ackOk = 0, ackTo = 0;
    auto sendActive = [&](uint32_t addr, uint32_t val) {
        QcomRpmhWrite writes[16];
        unsigned n = qcom_rpmh_active_request(&layout, tcs, &addr, &val, 1, writes, 16);
        for (unsigned i = 0; i < n; ++i) rscW.va[(kRscTcs + writes[i].offset) / 4] = writes[i].value;
        __asm__ volatile("dsb sy" ::: "memory");
        bool acked = false;
        for (unsigned u = 0; u < 200u; ++u) {
            if (rscW.va[(kRscTcs + layout.irq_status) / 4] & tcsBit) { acked = true; break; }
            IODelay(50);
        }
        if (acked) ackOk++; else ackTo++;
        unsigned m = qcom_rpmh_finish(&layout, tcs, writes, 16);
        for (unsigned i = 0; i < m; ++i) rscW.va[(kRscTcs + writes[i].offset) / 4] = writes[i].value;
        __asm__ volatile("dsb sy" ::: "memory");
    };

    uint32_t foundMask = 0;
    uint32_t addrs[2] = {};
    for (unsigned i = 0; i < 2u; ++i) {
        QcomRpmhResource res = {};
        int rc = qcom_cmd_db_find(db, kCmdDbSize, kPhyRails[i].name, &res);
        if (rc != 0 && kPhyRails[i].altName) {
            rc = qcom_cmd_db_find(db, kCmdDbSize, kPhyRails[i].altName, &res);
        }
        if (rc != 0) continue;
        foundMask |= (1u << i);
        addrs[i] = res.address;
        sendActive(res.address + 8u, 5u);              // VRM mode = LDO HPM (5)
        sendActive(res.address + 0u, kPhyRails[i].mv); // VRM voltage (mV)
        sendActive(res.address + 4u, 1u);              // VRM enable = 1
        IOSleep(2);
    }

    iceland_power_log("[wcn-pwr] PCIe0 PHY rails voted mask=0x%02x ack=(%u,%u) addrs=(%x,%x)\n",
                      foundMask, ackOk, ackTo, addrs[0], addrs[1]);
    unmapWin(rscW);
    IOFree(db, kCmdDbSize);
    return (foundMask == 0x3u && ackTo == 0u) ? 0 : -2;
}

int voteUsbRails() {
    // Verified directly from OPD2513 live.dts (hsphy@88e3000 + eusb2-repeater@fd00 + wcd939x):
    //   L4F_E0  (0x381): 880 mV  (M31 eUSB2 PHY vdd + QMP SS PHY vdd)
    //   L1D_E0  (0x040): 1200 mV (M31 eUSB2 PHY vdda12 + QMP SS PHY core)
    //   L3D_E0  (0x041): 880 mV  (M31 eUSB2 PHY vdd_refgen)
    //   L15B_E0 (0x2a7): 1800 mV (PMIH0108 eUSB2 repeater vdd18 + WCD939x vdd-usb-cp)
    //   L5B_E0  (0x440): 3104 mV (PMIH0108 eUSB2 repeater vdd3)
    static const RailSpec kUsbRails[] = {
        { "L4F_E0",  "ldof4",  880  },
        { "L1D_E0",  "ldod1",  1200 },
        { "L3D_E0",  "ldod3",  880  },
        { "L15B_E0", "ldob15", 1800 },
        { "L5B_E0",  "ldob5",  3104 },
    };
    uint8_t *db = static_cast<uint8_t *>(IOMalloc(kCmdDbSize));
    if (!db) return -12;

    Win dbW, rscW;
    if (!mapWin(dbW, kCmdDbBase, kCmdDbSize)) {
        IOFree(db, kCmdDbSize);
        return -12;
    }
    for (uint64_t i = 0; i < kCmdDbSize; i += 4) {
        uint32_t w = dbW.va[i / 4];
        memcpy(db + i, &w, 4);
    }
    unmapWin(dbW);

    if (!mapWin(rscW, kRscDrv, 0x10000)) {
        IOFree(db, kCmdDbSize);
        return -12;
    }

    const uint32_t drvId = rscW.va[0];
    const QcomRscLayout layout = qcom_rsc_layout(drvId);
    const unsigned tcs = 0;
    const uint32_t tcsBit = 1u << tcs;
    rscW.va[kRscTcs / 4] |= tcsBit;
    __asm__ volatile("dsb sy" ::: "memory");

    unsigned ackOk = 0, ackTo = 0;
    auto sendActive = [&](uint32_t addr, uint32_t val) {
        QcomRpmhWrite writes[16];
        unsigned n = qcom_rpmh_active_request(&layout, tcs, &addr, &val, 1, writes, 16);
        for (unsigned i = 0; i < n; ++i) rscW.va[(kRscTcs + writes[i].offset) / 4] = writes[i].value;
        __asm__ volatile("dsb sy" ::: "memory");
        bool acked = false;
        for (unsigned u = 0; u < 200u; ++u) {
            if (rscW.va[(kRscTcs + layout.irq_status) / 4] & tcsBit) { acked = true; break; }
            IODelay(50);
        }
        if (acked) ackOk++; else ackTo++;
        unsigned m = qcom_rpmh_finish(&layout, tcs, writes, 16);
        for (unsigned i = 0; i < m; ++i) rscW.va[(kRscTcs + writes[i].offset) / 4] = writes[i].value;
        __asm__ volatile("dsb sy" ::: "memory");
    };

    uint32_t foundMask = 0;
    uint32_t addrs[5] = {};
    for (unsigned i = 0; i < sizeof(kUsbRails) / sizeof(kUsbRails[0]); ++i) {
        QcomRpmhResource res = {};
        int rc = qcom_cmd_db_find(db, kCmdDbSize, kUsbRails[i].name, &res);
        if (rc != 0 && kUsbRails[i].altName) {
            rc = qcom_cmd_db_find(db, kCmdDbSize, kUsbRails[i].altName, &res);
        }
        if (rc != 0) continue;
        foundMask |= (1u << i);
        addrs[i] = res.address;
        sendActive(res.address + 8u, 7u);               // VRM mode = HPM (7)
        sendActive(res.address + 0u, kUsbRails[i].mv);  // VRM voltage (mV)
        sendActive(res.address + 4u, 1u);               // VRM enable = 1
        IOSleep(2);
    }

    // Vote XO clock resource + SM8850P usb-ddr NoC BCM ("SN2" -> qnm_aggre1_noc per icc-kaanapali.c:1388)
    // so USB3 DWC3/xHCI DMA path to DRAM stays clocked and at full bandwidth.
    uint32_t xoAddr = 0, sn2Addr = 0, sn2Vote = 0;
    QcomRpmhResource res = {};
    if (qcom_cmd_db_find(db, kCmdDbSize, "xo.lvl", &res) == 0) {
        xoAddr = res.address;
        sendActive(res.address, 3u);
    }
    res = {};
    if (qcom_cmd_db_find(db, kCmdDbSize, "SN2", &res) == 0) {
        sn2Addr = res.address;
        uint32_t vote = 0x400u;
        const uint64_t unit = (res.level_count >= 3u)
            ? ((uint64_t)res.levels[0] | ((uint64_t)res.levels[1] << 16))
            : 0ull;
        if (unit && res.levels[2]) {
            const uint64_t x = (((2500000ull * res.levels[2] + 15ull) / 16ull) * 1000ull + unit - 1ull) / unit;
            vote = (x < 1ull) ? 1u : (x > 0x3fffu ? 0x3fffu : (uint32_t)x);
        }
        sn2Vote = (1u << 30) | (1u << 29) | (vote << 14) | vote;
        sendActive(res.address, sn2Vote);
    }

    iceland_power_log("[usb-pwr] RPMh USB rails voted mask=0x%02x ack=(%u,%u) addrs=(%x,%x,%x,%x,%x) xo=%x sn2=%x(0x%x)\n",
                      foundMask, ackOk, ackTo, addrs[0], addrs[1], addrs[2], addrs[3], addrs[4],
                      xoAddr, sn2Addr, sn2Vote);
    unmapWin(rscW);
    IOFree(db, kCmdDbSize);
    return (foundMask != 0u && ackTo == 0u) ? 0 : -2;
}

int spmiWait(volatile uint32_t *ch) {
    for (unsigned i = 0; i < 50000u; ++i) {
        uint32_t st = ch[0x08u / 4u];
        if (st & 1u) return (st & 0xeu) ? -2 : 0;
    }
    return -1;
}

int spmiWrite8(volatile uint32_t *chnBase, uint32_t stride, int apid, uint8_t reg, uint8_t val) {
    volatile uint32_t *ch = chnBase + (stride * (uint32_t)apid) / 4u;
    ch[0x10u / 4u] = val;
    ch[0x00u / 4u] = (0u << 27) | ((uint32_t)reg << 4); // EXT_WRITEL, bc=0 (1 byte)
    __asm__ volatile("dsb sy" ::: "memory");
    return spmiWait(ch);
}

int spmiRead8(volatile uint32_t *chnBase, uint32_t stride, int apid, uint8_t reg, uint8_t *out) {
    volatile uint32_t *ch = chnBase + (stride * (uint32_t)apid) / 4u;
    ch[0x00u / 4u] = (1u << 27) | ((uint32_t)reg << 4); // EXT_READL, bc=0 (1 byte)
    __asm__ volatile("dsb sy" ::: "memory");
    int rc = spmiWait(ch);
    if (!rc && out) *out = (uint8_t)(ch[0x18u / 4u] & 0xffu);
    return rc;
}

int enableSleepClkGpio() {
    Win core, chnlMap, chnlOwner0, chnls, obs;
    if (!mapWin(core, kSpmiCore, 0x3000) ||
        !mapWin(chnlMap, kSpmiChnlMap, 0x8000) ||
        !mapWin(chnlOwner0, kSpmiChnlOwner0, 0x8000)) {
        return -12;
    }
    const uint32_t ver = core.va[0];
    const uint32_t feat0 = core.va[1];
    const bool isV8 = (ver >= 0x80000000u);
    const uint32_t bus0Count = isV8 ? (feat0 & 0x1fffu) : 512u;

    int apid = -1, owner = -1;
    uint32_t rawMap = 0;
    for (uint32_t i = 0; i < bus0Count && i < 8192u; ++i) {
        uint32_t map = chnlMap.va[i];
        if (!map || (map & 0xfffu) != kSleepClkPpid) continue;
        uint32_t ow = chnlOwner0.va[i] & 7u;
        if (apid < 0 || ow == 0u) { apid = (int)i; owner = (int)ow; rawMap = map; }
    }
    unmapWin(core); unmapWin(chnlMap); unmapWin(chnlOwner0);

    if (apid < 0 || owner != 0) {
        iceland_power_log("[wcn-pwr] sleep_clk 0x0ba not EE0 apid=%d ow=%d map=0x%x\n", apid, owner, rawMap);
        return -13;
    }
    if (!mapWin(chnls, kSpmiChnls, 0x400000) || !mapWin(obs, 0x0c4c0000ULL, 0x400000)) {
        unmapWin(chnls); unmapWin(obs);
        return -12;
    }
    const uint32_t rwStride  = isV8 ? 0x200u : 0x1000u;
    const uint32_t obsStride = isV8 ? 0x20u  : 0x1000u;
    uint8_t obsType = 0, obsSub = 0, chnType = 0, chnSub = 0;
    int obsRc = spmiRead8(obs.va, obsStride, apid, 0x04u, &obsType);
    if (!obsRc) obsRc = spmiRead8(obs.va, obsStride, apid, 0x05u, &obsSub);
    int chnRc = spmiRead8(chnls.va, rwStride, apid, 0x04u, &chnType);
    if (!chnRc) chnRc = spmiRead8(chnls.va, rwStride, apid, 0x05u, &chnSub);
    if (obsRc != 0 || chnRc != 0 || obsType != 0x10u || chnType != 0x10u || obsSub != chnSub) {
        iceland_power_log("[wcn-pwr] sleep_clk 0x0ba SAFETY ABORT apid=%d obs(%d,%02x/%02x) chn(%d,%02x/%02x)\n",
                          apid, obsRc, obsType, obsSub, chnRc, chnType, chnSub);
        unmapWin(obs); unmapWin(chnls);
        return -14;
    }
    uint8_t preMode = 0, preOut = 0, preEn = 0;
    (void)spmiRead8(obs.va, obsStride, apid, 0x40u, &preMode);
    (void)spmiRead8(obs.va, obsStride, apid, 0x44u, &preOut);
    (void)spmiRead8(obs.va, obsStride, apid, 0x46u, &preEn);
    // live.dts alt-sleep-clk-default-state: pmk8850 gpio3, func1 (0x44=2), output (0x40=1), power-source=0 (0x41=0), bias-disable (0x42=5), CMOS high drive (0x45=3)
    int rc = spmiWrite8(chnls.va, rwStride, apid, 0x42u, 5u);
    if (!rc) rc = spmiWrite8(chnls.va, rwStride, apid, 0x41u, 0u);
    if (!rc) rc = spmiWrite8(chnls.va, rwStride, apid, 0x45u, 3u);
    if (!rc) rc = spmiWrite8(chnls.va, rwStride, apid, 0x40u, 1u);
    if (!rc) rc = spmiWrite8(chnls.va, rwStride, apid, 0x44u, 2u);
    if (!rc) rc = spmiWrite8(chnls.va, rwStride, apid, 0x46u, 0x80u);
    uint8_t postMode = 0, postVin = 0, postOut = 0, postDrv = 0, postEn = 0;
    (void)spmiRead8(obs.va, obsStride, apid, 0x40u, &postMode);
    (void)spmiRead8(obs.va, obsStride, apid, 0x41u, &postVin);
    (void)spmiRead8(obs.va, obsStride, apid, 0x44u, &postOut);
    (void)spmiRead8(obs.va, obsStride, apid, 0x45u, &postDrv);
    (void)spmiRead8(obs.va, obsStride, apid, 0x46u, &postEn);
    unmapWin(obs); unmapWin(chnls);
    iceland_power_log("[wcn-pwr] sleep_clk pmk8850 gpio3 apid=%d type=%02x/%02x pre=(%02x,%02x,%02x) post=(%02x,%02x,%02x,%02x,%02x) rc=%d\n",
                      apid, chnType, chnSub, preMode, preOut, preEn, postMode, postVin, postOut, postDrv, postEn, rc);
    return rc;
}

int setBtResetGpio(bool high) {
    Win core, chnlMap, chnlOwner1, chnls;
    if (!mapWin(core, kSpmiCore, 0x3000) ||
        !mapWin(chnlMap, kSpmiChnlMap, 0x8000) ||
        !mapWin(chnlOwner1, kSpmiChnlOwner1, 0x8000)) {
        return -12;
    }
    const uint32_t ver = core.va[0];
    const uint32_t feat0 = core.va[1], feat1 = core.va[2];
    const bool isV8 = (ver >= 0x80000000u);
    // SM8850P PMIC Arbiter v8 multi-bus layout (live.dts):
    //   bus 0 (spmi@c426000): APIDs [0 .. bus0Count-1], bus0Count = feat0 & 0x1fff (2048)
    //   bus 1 (spmi@c437000): APIDs [bus0Count .. bus0Count+bus1Count-1], bus1Count = feat1 & 0x1fff (512)
    //   pmh0104@9 (SID 9, GPIO 5 = PPID 0x98c) lives on bus 1 (spmi-1)!
    const uint32_t bus0Count = isV8 ? (feat0 & 0x1fffu) : 512u;
    const uint32_t bus1Count = isV8 ? (feat1 & 0x1fffu) : 0u;
    const uint32_t scanStart = isV8 ? bus0Count : 0u;
    const uint32_t scanEnd   = isV8 ? (bus0Count + bus1Count) : bus0Count;

    int apid = -1, owner = -1;
    uint32_t rawMap = 0, rawOw = 0, rawOwRel = 0;
    uint32_t hIdx[8] = {}, hMap[8] = {}, hOw[8] = {};
    unsigned hN = 0, s9N = 0;
    for (uint32_t i = scanStart; i < scanEnd && i < 8192u; ++i) {
        uint32_t map = chnlMap.va[i];
        if (!map) continue;
        uint32_t ppid = map & 0xfffu;
        uint32_t owAbs = chnlOwner1.va[i] & 7u;
        uint32_t owRel = chnlOwner1.va[i - scanStart] & 7u;
        if ((ppid >> 8) == 9u) {
            s9N++;
            if (hN < 8u && ((ppid & 0xf0u) == 0x80u || hN < 4u)) {
                hIdx[hN] = i;
                hMap[hN] = map;
                hOw[hN] = (owRel << 4) | owAbs;
                hN++;
            }
        }
        if (ppid != kBtResetPpid) continue;
        int ow = (owAbs == 0u || owRel == 0u) ? 0 : (int)owAbs;
        if (apid < 0 || ow == 0) { apid = (int)i; owner = ow; rawMap = map; rawOw = owAbs; rawOwRel = owRel; }
    }
    unmapWin(core); unmapWin(chnlMap); unmapWin(chnlOwner1);

    if (apid < 0) {
        iceland_power_log("[wcn-pwr] bt_en 0x98c NOT found on spmi-1 [%u..%u) s9=%u hits(%u)=[%u:%x/%x,%u:%x/%x,%u:%x/%x,%u:%x/%x]\n",
                          scanStart, scanEnd, s9N, hN,
                          hIdx[0], hMap[0], hOw[0], hIdx[1], hMap[1], hOw[1],
                          hIdx[2], hMap[2], hOw[2], hIdx[3], hMap[3], hOw[3]);
        return -13;
    }
    if (owner != 0) {
        iceland_power_log("[wcn-pwr] bt_en 0x98c FOUND apid=%d map=0x%x owAbs=%u owRel=%u (not EE0) s9=%u\n",
                          apid, rawMap, rawOw, rawOwRel, s9N);
        return -13;
    }
    if (!mapWin(chnls, kSpmiChnls, 0x400000)) return -12;
    Win obs;
    const bool hasObs = mapWin(obs, 0x0c4c0000ULL, 0x400000);

    // PMIC Arbiter v8: OBS stride = 0x20 * apid, RW (chnls) stride = 0x200 * apid.
    // STRICT SAFETY: perform READ-ONLY identity check on BOTH OBS and chnls BEFORE any write!
    // Qualcomm PMIC GPIO peripheral always has PERPH_TYPE (0x04) == 0x10.
    const uint32_t rwStride  = isV8 ? 0x200u : 0x1000u;
    const uint32_t obsStride = isV8 ? 0x20u  : 0x1000u;
    uint8_t obsType = 0, obsSub = 0, chnType = 0, chnSub = 0;
    int obsRc = hasObs ? spmiRead8(obs.va, obsStride, apid, 0x04u, &obsType) : -1;
    if (!obsRc) obsRc = spmiRead8(obs.va, obsStride, apid, 0x05u, &obsSub);
    int chnRc = spmiRead8(chnls.va, rwStride, apid, 0x04u, &chnType);
    if (!chnRc) chnRc = spmiRead8(chnls.va, rwStride, apid, 0x05u, &chnSub);

    uint8_t preMode = 0, preOut = 0, preEn = 0;
    if (!obsRc) {
        (void)spmiRead8(obs.va, obsStride, apid, 0x40u, &preMode);
        (void)spmiRead8(obs.va, obsStride, apid, 0x44u, &preOut);
        (void)spmiRead8(obs.va, obsStride, apid, 0x46u, &preEn);
    }

    if (obsRc != 0 || chnRc != 0 || obsType != 0x10u || chnType != 0x10u || obsSub != chnSub) {
        iceland_power_log("[wcn-pwr] bt_en SAFETY ABORT (read-only): apid=%d map=0x%x ow=(%u,%u) obs(rc=%d %02x/%02x) chn(rc=%d %02x/%02x) pre=(%02x,%02x,%02x)\n",
                          apid, rawMap, rawOw, rawOwRel, obsRc, obsType, obsSub, chnRc, chnType, chnSub, preMode, preOut, preEn);
        unmapWin(obs);
        unmapWin(chnls);
        return -14;
    }

    // Verified PERPH_TYPE==0x10 (GPIO) on both OBS and chnls -> safe to drive bt_en!
    int rc = spmiWrite8(chnls.va, rwStride, apid, 0x42u, 5u);       // DIG_PULL_CTL: no pull
    if (!rc) rc = spmiWrite8(chnls.va, rwStride, apid, 0x41u, 1u);  // DIG_VIN_CTL: power-source 1
    if (!rc) rc = spmiWrite8(chnls.va, rwStride, apid, 0x45u, 3u);  // DIG_OUT_DRV_CTL: CMOS push-pull, HIGH drive
    if (!rc) rc = spmiWrite8(chnls.va, rwStride, apid, 0x40u, 1u);  // MODE_CTL: output
    if (!rc) rc = spmiWrite8(chnls.va, rwStride, apid, 0x44u, high ? 0x80u : 0x00u); // DIG_OUT_SRC_CTL: HIGH or LOW
    if (!rc) rc = spmiWrite8(chnls.va, rwStride, apid, 0x46u, 0x80u); // EN_CTL: enable

    uint8_t postMode = 0, postVin = 0, postOut = 0, postDrv = 0, postEn = 0, postSt = 0;
    (void)spmiRead8(obs.va, obsStride, apid, 0x40u, &postMode);
    (void)spmiRead8(obs.va, obsStride, apid, 0x41u, &postVin);
    (void)spmiRead8(obs.va, obsStride, apid, 0x44u, &postOut);
    (void)spmiRead8(obs.va, obsStride, apid, 0x45u, &postDrv);
    (void)spmiRead8(obs.va, obsStride, apid, 0x46u, &postEn);
    (void)spmiRead8(obs.va, obsStride, apid, 0x08u, &postSt);
    unmapWin(obs);
    unmapWin(chnls);

    iceland_power_log("[wcn-pwr] bt_en(%d) pmh0104 gpio5 apid=%d type=%02x/%02x pre=(%02x,%02x,%02x) post=(%02x,%02x,%02x,%02x,%02x st=%02x) rc=%d\n",
                      high ? 1 : 0, apid, chnType, chnSub, preMode, preOut, preEn, postMode, postVin, postOut, postDrv, postEn, postSt, rc);
    return rc;
}
}  // namespace

extern "C" void iceland_wcn_power_dump(const char *tag) {
    // 100% READ-ONLY PMIC Arbiter v8 Observer dump for Peach WCN rails:
    //   bus 0: SID 5 (pmh0110_f: S7F, S8F), SID 6 (pmh0110_g: L2G, L3G) — strictly skip SID 7 (0x7fd)!
    //   bus 1: SID 9 (pmh0104_j: S1J, S2J, S3J, S4J + bt_en gpio5 0x98c)
    Win core, chnlMap, obs;
    if (!mapWin(core, kSpmiCore, 0x3000) ||
        !mapWin(chnlMap, kSpmiChnlMap, 0x8000) ||
        !mapWin(obs, 0x0c4c0000ULL, 0x400000)) {
        unmapWin(core); unmapWin(chnlMap); unmapWin(obs);
        iceland_power_log("[wcn-pwr] dump(%s): map failed\n", tag ? tag : "?");
        return;
    }
    const uint32_t ver = core.va[0];
    const uint32_t feat0 = core.va[1], feat1 = core.va[2];
    const bool isV8 = (ver >= 0x80000000u);
    const uint32_t bus0Count = isV8 ? (feat0 & 0x1fffu) : 512u;
    const uint32_t bus1Count = isV8 ? (feat1 & 0x1fffu) : 0u;
    const uint32_t totalApids = isV8 ? (bus0Count + bus1Count) : bus0Count;
    const uint32_t obsStride = isV8 ? 0x20u : 0x1000u;

    char lineJ[200], lineF[200], lineG[200];
    size_t posJ = 0, posF = 0, posG = 0;
    lineJ[0] = lineF[0] = lineG[0] = '\0';
    uint8_t btOut = 0xff, btEn = 0xff, btSt = 0xff;
    uint8_t clkOut = 0xff, clkEn = 0xff;

    auto appendReg = [](char *buf, size_t &pos, size_t cap, uint32_t ppid, uint8_t ty, uint8_t sub, uint8_t st, uint32_t mv, uint8_t md, uint8_t en) {
        if (pos + 36u >= cap) return;
        int n = snprintf(buf + pos, cap - pos, "%s%03x(%02x/%02x:%umV,e=%02x,m=%02x,s=%02x)",
                         pos ? " " : "", ppid, ty, sub, mv, en, md, st);
        if (n > 0) pos += (size_t)n;
    };

    for (uint32_t i = 0; i < totalApids && i < 8192u; ++i) {
        uint32_t map = chnlMap.va[i];
        if (!map) continue;
        uint32_t ppid = map & 0xfffu;
        uint32_t sid = ppid >> 8;
        if (sid == 7u) continue; // NEVER touch SID 7 (0x7fd)
        const bool isBus1 = isV8 && (i >= bus0Count);
        if (!isBus1 && ppid == kSleepClkPpid) {
            (void)spmiRead8(obs.va, obsStride, (int)i, 0x44u, &clkOut);
            (void)spmiRead8(obs.va, obsStride, (int)i, 0x46u, &clkEn);
            continue;
        }
        if (isBus1 && ppid == kBtResetPpid) {
            (void)spmiRead8(obs.va, obsStride, (int)i, 0x44u, &btOut);
            (void)spmiRead8(obs.va, obsStride, (int)i, 0x46u, &btEn);
            (void)spmiRead8(obs.va, obsStride, (int)i, 0x08u, &btSt);
            continue;
        }
        if (!isBus1 && sid != 5u && sid != 6u) continue;
        if (isBus1 && sid != 9u) continue;

        const bool isTargetLdoG = (!isBus1 && (ppid == 0x6c2u || ppid == 0x6c3u));
        const bool isTargetSmpsF = (!isBus1 && (ppid == 0x5adu || ppid == 0x5b0u));
        const bool isTargetSmpsJ = (isBus1 && (ppid == 0x99bu || ppid == 0x99eu));

        uint8_t ty = 0, sub = 0;
        if (spmiRead8(obs.va, obsStride, (int)i, 0x04u, &ty) != 0) continue;
        if (!isTargetLdoG && !isTargetSmpsF && !isTargetSmpsJ &&
            ty != 0x1cu && ty != 0x21u && ty != 0x03u && ty != 0x20u && ty != 0x22u) continue;
        (void)spmiRead8(obs.va, obsStride, (int)i, 0x05u, &sub);
        uint8_t st = 0, vlb = 0, vub = 0, md = 0, en = 0;
        (void)spmiRead8(obs.va, obsStride, (int)i, 0x08u, &st);
        (void)spmiRead8(obs.va, obsStride, (int)i, 0x40u, &vlb);
        (void)spmiRead8(obs.va, obsStride, (int)i, 0x41u, &vub);
        (void)spmiRead8(obs.va, obsStride, (int)i, 0x45u, &md);
        (void)spmiRead8(obs.va, obsStride, (int)i, 0x46u, &en);
        const uint32_t mv = (uint32_t)vlb | ((uint32_t)vub << 8);

        if (isBus1 && sid == 9u) {
            appendReg(lineJ, posJ, sizeof(lineJ), ppid, ty, sub, st, mv, md, en);
        } else if (!isBus1 && sid == 5u && (isTargetSmpsF || (mv >= 1150u && mv <= 2100u))) {
            appendReg(lineF, posF, sizeof(lineF), ppid, ty, sub, st, mv, md, en);
        } else if (!isBus1 && sid == 6u && (isTargetLdoG || (mv >= 1100u && mv <= 1900u))) {
            appendReg(lineG, posG, sizeof(lineG), ppid, ty, sub, st, mv, md, en);
        }
    }
    unmapWin(obs); unmapWin(chnlMap); unmapWin(core);
    iceland_power_log("[wcn-pwr] dump(%s) SID9(pmh0104): %s | bt=%02x/%02x/%02x clk=%02x/%02x\n",
                      tag ? tag : "?", lineJ[0] ? lineJ : "none", btOut, btEn, btSt, clkOut, clkEn);
    iceland_power_log("[wcn-pwr] dump(%s) SID5(pmh0110_f): %s\n", tag ? tag : "?", lineF[0] ? lineF : "none");
    iceland_power_log("[wcn-pwr] dump(%s) SID6(pmh0110_g): %s\n", tag ? tag : "?", lineG[0] ? lineG : "none");
}

extern "C" int iceland_wcn_bt_reset(bool high) {
    IOLock *l = getLock();
    if (!l) return -12;
    IOLockLock(l);
    int rc = setBtResetGpio(high);
    if (rc == 0) gBtGpioUp = high;
    IOLockUnlock(l);
    return rc;
}

extern "C" int iceland_pcie0_phy_power_get(void) {
    IOLock *l = getLock();
    if (!l) return -12;
    IOLockLock(l);
    int rc = 0;
    if (!gPcie0PhyRailsUp) {
        rc = votePcie0PhyRails();
        if (rc == 0) gPcie0PhyRailsUp = true;
    }
    IOLockUnlock(l);
    return rc;
}

extern "C" int iceland_usb_power_get(void) {
    IOLock *l = getLock();
    if (!l) return -12;
    IOLockLock(l);
    int rc = 0;
    if (!gUsbRailsUp) {
        rc = voteUsbRails();
        if (rc == 0) gUsbRailsUp = true;
    }
    IOLockUnlock(l);
    return rc;
}

extern "C" int iceland_wcn_power_get(unsigned radio) {
    IOLock *l = getLock();
    if (!l) return -12;
    IOLockLock(l);
    int rc = 0;
    if (!gRailsUp) {
        rc = voteWcnRails();
        (void)enableSleepClkGpio();
        if (rc == 0) {
            gRailsUp = true;
            IOSleep(20);
        }
    }
    if (radio == ICELAND_WCN_BT && !gBtGpioUp) {
        int brc = setBtResetGpio(false);
        IOSleep(100);
        if (brc == 0) brc = setBtResetGpio(true);
        if (brc == 0) {
            gBtGpioUp = true;
            IOSleep(100);
        }
    }
    IOLockUnlock(l);
    return rc;
}

// Switch SM8850P PMIH0108 eUSB2 Repeater (spmi_bus1 SID 7, PPID 0x7fd) between Host and Device mode.
// Mainline phy-qcom-eusb2-repeater.c + OPD2513 live.dts:11678-11679:
//   - Enable EN_CTL1(0x46)=0x80 and poll RPTR_STATUS(0x08) & 0x80 (repeater ready).
//   - Host override seq:   0x51=0x0e, 0x53=0x07, 0x54=0x05, 0x55=0x03, 0x57=0x05 + FORCE_EN_5(0xe8)=0x40, FORCE_VAL_5(0xed)=0x40.
//   - Device override seq: 0x51=0x0e, 0x53=0x07, 0x54=0x04, 0x55=0x02, 0x57=0x03 + FORCE_EN_5(0xe8)=0x00, FORCE_VAL_5(0xed)=0x00.
extern "C" int iceland_eusb2_repeater_mode(bool host) {
    IOLock *l = getLock();
    if (!l) return -12;
    IOLockLock(l);
    if (!gUsbRailsUp) {
        if (voteUsbRails() == 0) gUsbRailsUp = true;
    }

    Win core, chnlMap, chnlOwner1, chnls, obs;
    if (!mapWin(core, kSpmiCore, 0x3000) ||
        !mapWin(chnlMap, kSpmiChnlMap, 0x8000) ||
        !mapWin(chnlOwner1, kSpmiChnlOwner1, 0x8000)) {
        unmapWin(core); unmapWin(chnlMap); unmapWin(chnlOwner1);
        IOLockUnlock(l);
        return -12;
    }
    const uint32_t ver       = core.va[0];
    const bool isV8          = ((ver >> 28) == 8u) || ((ver >> 24) >= 0x70u);
    const uint32_t bus0Count = isV8 ? (core.va[1] & 0x1fffu) : 512u;
    const uint32_t bus1Count = isV8 ? (core.va[2] & 0x1fffu) : 0u;
    const uint32_t scanStart = isV8 ? bus0Count : 0u;
    const uint32_t scanEnd   = isV8 ? (bus0Count + bus1Count) : bus0Count;

    constexpr uint32_t kRepeaterPpid = 0x7fdu; // pmih0108@7 eusb2_repeater@fd00
    int apid = -1, owner = -1;
    uint32_t rawMap = 0, rawOw = 0, rawOwRel = 0;
    for (uint32_t i = scanStart; i < scanEnd && i < 0x2000u && (i - scanStart) < 0x2000u; ++i) {
        uint32_t map = chnlMap.va[i];
        if (!map) continue;
        uint32_t ppid = map & 0x1fffu;
        if (ppid != kRepeaterPpid) continue;
        uint32_t owRel = chnlOwner1.va[i - scanStart] & 7u;
        if (apid < 0 || owRel == 0u) { apid = (int)i; owner = (int)owRel; rawMap = map; rawOw = owRel; rawOwRel = owRel; }
    }
    unmapWin(core); unmapWin(chnlMap); unmapWin(chnlOwner1);

    if (apid < 0 || owner != 0) {
        iceland_power_log("[usb-rep] pmih0108 0x7fd unavailable apid=%d map=0x%x ow=(%u,%u)\n",
                          apid, rawMap, rawOw, rawOwRel);
        IOLockUnlock(l);
        return -13;
    }
    if (!mapWin(chnls, kSpmiChnls, 0x400000)) {
        IOLockUnlock(l);
        return -12;
    }
    const bool hasObs = mapWin(obs, 0x0c4c0000ULL, 0x400000);
    const uint32_t rwStride  = isV8 ? 0x200u : 0x1000u;
    const uint32_t obsStride = isV8 ? 0x20u  : 0x1000u;

    uint8_t preEn = 0, preVal = 0, st = 0, ty = 0, sub = 0;
    int rdRc = hasObs ? spmiRead8(obs.va, obsStride, apid, 0x04u, &ty) : -1;
    if (!rdRc) {
        (void)spmiRead8(obs.va, obsStride, apid, 0x05u, &sub);
        (void)spmiRead8(obs.va, obsStride, apid, 0x08u, &st);
        (void)spmiRead8(obs.va, obsStride, apid, 0xe8u, &preEn);
        (void)spmiRead8(obs.va, obsStride, apid, 0xedu, &preVal);
    }
    if (rdRc != 0 || ty == 0u || ty == 0xffu) {
        iceland_power_log("[usb-rep] pmih0108 0x7fd SAFETY ABORT apid=%d rdRc=%d ty=%02x/%02x\n",
                          apid, rdRc, ty, sub);
        unmapWin(obs); unmapWin(chnls);
        IOLockUnlock(l);
        return -14;
    }

    // Reset-pulse and enable repeater per vendor msm_m31_eusb2_repeater_reset_and_init (repeater-qti-pmic-eusb2.ko):
    // EN_CTL1(0x46)=0x00 -> delay -> 0x80 -> apply Host/Device overrides + FORCE_EN_5/VAL_5 -> poll STATUS(0x08) bit 7.
    int rc = spmiWrite8(chnls.va, rwStride, apid, 0x46u, 0x00u);
    if (!rc) {
        IODelay(150);
        rc = spmiWrite8(chnls.va, rwStride, apid, 0x46u, 0x80u);
    }
    if (!rc) IODelay(50);

    // Apply exact OPD2513 live.dts:11678-11679 tuning parameters for Host vs Device mode.
    struct RptrReg { uint8_t reg, val; };
    static const RptrReg kHostTune[] = {
        { 0x51u, 0x0eu }, { 0x53u, 0x07u }, { 0x54u, 0x05u }, { 0x55u, 0x03u }, { 0x57u, 0x05u },
    };
    static const RptrReg kDevTune[] = {
        { 0x51u, 0x0eu }, { 0x53u, 0x07u }, { 0x54u, 0x04u }, { 0x55u, 0x02u }, { 0x57u, 0x03u },
    };
    const RptrReg *tune = host ? kHostTune : kDevTune;
    for (unsigned i = 0; i < 5u && !rc; ++i) {
        rc = spmiWrite8(chnls.va, rwStride, apid, tune[i].reg, tune[i].val);
    }

    // RMW bit 6 (0x40) of FORCE_EN_5 (0xe8) and FORCE_VAL_5 (0xed) per vendor eusb2_repeater_init (9d4..a88).
    const uint8_t newEn  = host ? static_cast<uint8_t>(preEn | 0x40u)  : static_cast<uint8_t>(preEn & ~0x40u);
    const uint8_t newVal = host ? static_cast<uint8_t>(preVal | 0x40u) : static_cast<uint8_t>(preVal & ~0x40u);
    if (!rc) rc = spmiWrite8(chnls.va, rwStride, apid, 0xe8u, newEn);
    if (!rc) rc = spmiWrite8(chnls.va, rwStride, apid, 0xedu, newVal);

    uint8_t postSt = st;
    if (!rc) {
        for (unsigned u = 0; u < 100u; ++u) {
            if (spmiRead8(obs.va, obsStride, apid, 0x08u, &postSt) == 0 && (postSt & 0x80u)) break;
            IODelay(50);
        }
    }
    uint8_t postEn = 0, postVal = 0;
    (void)spmiRead8(obs.va, obsStride, apid, 0xe8u, &postEn);
    (void)spmiRead8(obs.va, obsStride, apid, 0xedu, &postVal);
    unmapWin(obs); unmapWin(chnls);
    IOLockUnlock(l);

    iceland_power_log("[usb-rep] pmih0108 0x7fd host=%d apid=%d ty=%02x/%02x st=%02x->%02x pre=(%02x,%02x) post=(%02x,%02x) rc=%d\n",
                      host ? 1 : 0, apid, ty, sub, st, postSt, preEn, preVal, postEn, postVal, rc);
    return rc;
}

extern "C" int iceland_video_rpmh_vote(uint32_t *outFoundMask) {
    IOLock *l = getLock();
    if (!l) return -12;
    IOLockLock(l);
    if (gVideoRailsUp) {
        if (outFoundMask) *outFoundMask = 7u;
        IOLockUnlock(l);
        return 0;
    }

    uint8_t *db = static_cast<uint8_t *>(IOMalloc(kCmdDbSize));
    if (!db) {
        IOLockUnlock(l);
        return -12;
    }
    Win dbW, rscW;
    if (!mapWin(dbW, kCmdDbBase, kCmdDbSize)) {
        IOFree(db, kCmdDbSize);
        IOLockUnlock(l);
        return -12;
    }
    for (uint64_t i = 0; i < kCmdDbSize; i += 4) {
        uint32_t w = dbW.va[i / 4];
        memcpy(db + i, &w, 4);
    }
    unmapWin(dbW);

    if (!mapWin(rscW, kRscDrv, 0x10000)) {
        IOFree(db, kCmdDbSize);
        IOLockUnlock(l);
        return -12;
    }

    const uint32_t drvId = rscW.va[0];
    const QcomRscLayout layout = qcom_rsc_layout(drvId);
    const unsigned tcs = 0;
    const uint32_t tcsBit = 1u << tcs;
    rscW.va[kRscTcs / 4] |= tcsBit;
    __asm__ volatile("dsb sy" ::: "memory");

    unsigned ackOk = 0, ackTo = 0;
    auto sendActive = [&](uint32_t addr, uint32_t val) {
        QcomRpmhWrite writes[16];
        unsigned n = qcom_rpmh_active_request(&layout, tcs, &addr, &val, 1, writes, 16);
        for (unsigned i = 0; i < n; ++i) rscW.va[(kRscTcs + writes[i].offset) / 4] = writes[i].value;
        __asm__ volatile("dsb sy" ::: "memory");
        bool acked = false;
        for (unsigned u = 0; u < 200u; ++u) {
            if (rscW.va[(kRscTcs + layout.irq_status) / 4] & tcsBit) { acked = true; break; }
            IODelay(50);
        }
        if (acked) ackOk++; else ackTo++;
        unsigned m = qcom_rpmh_finish(&layout, tcs, writes, 16);
        for (unsigned i = 0; i < m; ++i) rscW.va[(kRscTcs + writes[i].offset) / 4] = writes[i].value;
        __asm__ volatile("dsb sy" ::: "memory");
    };

    constexpr uint32_t kLevelNominal = 256u;
    QcomRpmhResource mmcx = {}, mxc = {}, mm1 = {}, sh1 = {}, cn0 = {}, mm0 = {};
    uint32_t mmcxLvl = 0, mxcLvl = 0, mask = 0;
    if (!qcom_cmd_db_find(db, kCmdDbSize, "mmcx.lvl", &mmcx) &&
        !qcom_rpmh_level_index(&mmcx, kLevelNominal, &mmcxLvl)) {
        mask |= 1u;
    }
    if (!qcom_cmd_db_find(db, kCmdDbSize, "mxc.lvl", &mxc) &&
        !qcom_rpmh_level_index(&mxc, kLevelNominal, &mxcLvl)) {
        mask |= 2u;
    }
    if (!qcom_cmd_db_find(db, kCmdDbSize, "MM1", &mm1)) mask |= 4u;
    if (!qcom_cmd_db_find(db, kCmdDbSize, "SH1", &sh1)) mask |= 8u;
    if (!qcom_cmd_db_find(db, kCmdDbSize, "CN0", &cn0)) mask |= 16u;
    if (!qcom_cmd_db_find(db, kCmdDbSize, "MM0", &mm0)) mask |= 32u;

    if (mask & 2u)  sendActive(mxc.address, mxcLvl);
    if (mask & 1u)  sendActive(mmcx.address, mmcxLvl);
    // Kaanapali video ICC path: qnm_video_v_cpu/mvp (MM1) -> qns_mem_noc_sf -> qnm_mnoc_sf (SH1) -> LLCC/DDR, plus CN0 (venus_cfg) & MM0.
    if (mask & 16u) sendActive(cn0.address, (1u << 30) | (1u << 29) | 1u);
    if (mask & 8u)  sendActive(sh1.address, (1u << 30) | (1u << 29) | 1u);
    if (mask & 4u)  sendActive(mm1.address, (1u << 30) | (1u << 29) | 1u);
    if (mask & 32u) sendActive(mm0.address, (1u << 30) | (1u << 29) | (0x400u << 14) | 0x400u);
    IOSleep(5);

    iceland_power_log("[video-pwr] RPMh mask=0x%x mmcx=%x(%u) mxc=%x(%u) mm1=%x sh1=%x cn0=%x mm0=%x ack=(%u,%u)\n",
                      mask, mmcx.address, mmcxLvl, mxc.address, mxcLvl,
                      mm1.address, sh1.address, cn0.address, mm0.address, ackOk, ackTo);

    unmapWin(rscW);
    IOFree(db, kCmdDbSize);
    if (outFoundMask) *outFoundMask = mask;
    if ((mask & 7u) == 7u && ackTo == 0u) {
        gVideoRailsUp = true;
        IOLockUnlock(l);
        return 0;
    }
    IOLockUnlock(l);
    return -5;
}

extern "C" int iceland_video_rpmh_unvote(void) {
    IOLock *l = getLock();
    if (!l) return -12;
    IOLockLock(l);
    if (!gVideoRailsUp) {
        IOLockUnlock(l);
        return 0;
    }

    uint8_t *db = static_cast<uint8_t *>(IOMalloc(kCmdDbSize));
    if (!db) {
        IOLockUnlock(l);
        return -12;
    }
    Win dbW, rscW;
    if (!mapWin(dbW, kCmdDbBase, kCmdDbSize)) {
        IOFree(db, kCmdDbSize);
        IOLockUnlock(l);
        return -12;
    }
    for (uint64_t i = 0; i < kCmdDbSize; i += 4) {
        uint32_t w = dbW.va[i / 4];
        memcpy(db + i, &w, 4);
    }
    unmapWin(dbW);

    if (!mapWin(rscW, kRscDrv, 0x10000)) {
        IOFree(db, kCmdDbSize);
        IOLockUnlock(l);
        return -12;
    }

    const uint32_t drvId = rscW.va[0];
    const QcomRscLayout layout = qcom_rsc_layout(drvId);
    const unsigned tcs = 0;
    const uint32_t tcsBit = 1u << tcs;
    rscW.va[kRscTcs / 4] |= tcsBit;
    __asm__ volatile("dsb sy" ::: "memory");

    unsigned ackOk = 0, ackTo = 0;
    auto sendActive = [&](uint32_t addr, uint32_t val) {
        QcomRpmhWrite writes[16];
        unsigned n = qcom_rpmh_active_request(&layout, tcs, &addr, &val, 1, writes, 16);
        for (unsigned i = 0; i < n; ++i) rscW.va[(kRscTcs + writes[i].offset) / 4] = writes[i].value;
        __asm__ volatile("dsb sy" ::: "memory");
        bool acked = false;
        for (unsigned u = 0; u < 200u; ++u) {
            if (rscW.va[(kRscTcs + layout.irq_status) / 4] & tcsBit) { acked = true; break; }
            IODelay(50);
        }
        if (acked) ackOk++; else ackTo++;
        unsigned m = qcom_rpmh_finish(&layout, tcs, writes, 16);
        for (unsigned i = 0; i < m; ++i) rscW.va[(kRscTcs + writes[i].offset) / 4] = writes[i].value;
        __asm__ volatile("dsb sy" ::: "memory");
    };

    // Release ONLY video-exclusive MM1 BCM (qnm_video_v_cpu/mvp).
    // CRITICAL: NEVER zero mmcx.lvl, mxc.lvl, MM0, SH1, or CN0 on APPS RSC DRV2!
    // Bootloader-initialized DPU/MDSS display scanout shares APPS DRV2's mmcx.lvl + MM0 + SH1;
    // zeroing them collapses the MDSS power domain and causes an immediate black screen!
    QcomRpmhResource mm1 = {};
    constexpr uint32_t kBcmZero = (1u << 30); // commit=1, valid=0, x=0, y=0
    if (!qcom_cmd_db_find(db, kCmdDbSize, "MM1", &mm1)) sendActive(mm1.address, kBcmZero);

    unmapWin(rscW);
    IOFree(db, kCmdDbSize);
    gVideoRailsUp = false;
    IOLockUnlock(l);
    return (ackTo == 0u) ? 0 : -5;
}
