// SPDX-License-Identifier: BSD-2-Clause-Patent
// OnePlus Pad 3 Pro (OPD2513 / SM8850P) Phase 1 PCIe0 Link Bring-Up & Symmetric Quiesce.
// Aligns with OPD2513 live.dts / iomem.txt and verified SM8850 + WCN7860 hw2.0 sequence.

namespace {

constexpr uint32_t kExpectedEpId = 0x110e17cbu; // Qualcomm WCN7860 hw2.0 (17cb:110e)
constexpr uint64_t kMemBase      = 0x40400000ULL; // OPD2513 iomem.txt cnss 2 MiB window
constexpr uint64_t kMemSize      = 0x00200000ULL;

uint8_t sidCrc8(uint16_t rid) {
    const uint8_t b[2] = { static_cast<uint8_t>(rid >> 8), static_cast<uint8_t>(rid) };
    uint8_t c = 0u;
    for (unsigned i = 0; i < 2u; ++i) {
        c ^= b[i];
        for (unsigned k = 0; k < 8u; ++k) {
            c = (c & 0x80u) ? static_cast<uint8_t>((c << 1) ^ 0x07u) : static_cast<uint8_t>(c << 1);
        }
    }
    return c;
}

bool pcieLinkIsUp() {
    if (!gHw.dmCore.va) return false;
    if (gHw.saved.rpXcap != 0u) {
        const uint32_t lnk = rd32(gHw.dmCore.va, gHw.saved.rpXcap + 0x10u) >> 16;
        return (lnk & (1u << 13)) != 0u;
    }
    const uint32_t d0 = rd32(gHw.dmCore.va, kDbiDebug0);
    const uint32_t d1 = rd32(gHw.dmCore.va, kDbiDebug1);
    return (d1 & (1u << 4)) && !(d1 & (1u << 29)) && ((d0 & 0x3fu) == 0x11u);
}

void pcieSidProgram() {
    static const uint16_t kRids[2] = { 0x0000u, 0x0100u };
    const uintptr_t tbl = gHw.parf.va + 0x2000u;
    wr32(tbl, 0xc00u, gHw.saved.sidCfg & ~1u);
    for (unsigned i = 0; i < 256u; ++i) wr32(tbl, 4u * i, 0u);

    for (unsigned j = 0; j < 2u; ++j) {
        uint8_t h = sidCrc8(kRids[j]);
        uint32_t v = rd32(tbl, 4u * h);
        while (v != 0u) {
            const uint8_t cur = h++;
            if ((v & 0xffu) == 0u) wr32(tbl, 4u * cur, v | h);
            v = rd32(tbl, 4u * h);
        }
        wr32(tbl, 4u * h, (static_cast<uint32_t>(kRids[j]) << 16) | (j << 8));
    }
}

void pcieSidOn() {
    const uintptr_t tbl = gHw.parf.va + 0x2000u;
    gHw.saved.sidCfg = rd32(tbl, 0xc00u);
    for (unsigned i = 0; i < 256u; ++i) gHw.saved.sidTbl[i] = rd32(tbl, 4u * i);

    gHw.done |= kDoneSid;
    pcieSidProgram();
}

void pcieSidOff() {
    if (!gHw.parf.va) return;
    const uintptr_t tbl = gHw.parf.va + 0x2000u;
    for (unsigned i = 0; i < 256u; ++i) wr32(tbl, 4u * i, gHw.saved.sidTbl[i]);
    wr32(tbl, 0xc00u, gHw.saved.sidCfg);
}

bool wifiPcieBringUp() {
    if (!mapRegion(kParf, 0x3000, gHw.parf) ||
        !mapRegion(kPhy, 0x2000, gHw.phy) ||
        !mapRegion(kDmCore, 0x2000, gHw.dmCore) ||
        !mapRegion(kIatu, 0x1000, gHw.iatu)) {
        iceland_power_log("iceland-wifi: PCIe0 MMIO map failed\n");
        return false;
    }

    gHw.saved.c102 = readGpioCfg(kGpioPerst);
    gHw.saved.i102 = readGpioInOut(kGpioPerst);
    gHw.saved.rcg  = rd32(gHw.gccPcie.va, kPcie0PhyRchngCfg - 0x6b000u);
    gHw.saved.mux  = rd32(gHw.gccPcie.va, kPcie0PipeMux - 0x6b000u);
    gHw.saved.pd   = rd32(gHw.phy.va, 0x1440u);

    gHw.done |= kDoneD2;
    // Assert PERST# low; configure phy_rchng RCG to 100 MHz (0x605)
    writeGpioOut(kGpioPerst, false);
    writeGpioCfg(kGpioPerst, (1u << 9) | 1u);
    wr32(gHw.gccPcie.va, kPcie0PhyRchngCfg - 0x6b000u, (gHw.saved.rcg & ~0x7ffu) | 0x605u);
    wr32(gHw.gccPcie.va, kPcie0PhyRchngCmd - 0x6b000u, rd32(gHw.gccPcie.va, kPcie0PhyRchngCmd - 0x6b000u) | 1u);
    for (unsigned i = 0; i < 100u && (rd32(gHw.gccPcie.va, kPcie0PhyRchngCmd - 0x6b000u) & 1u); ++i) {
        IODelay(100);
    }
    if (rd32(gHw.gccPcie.va, kPcie0PhyRchngCmd - 0x6b000u) & 1u) {
        iceland_power_log("iceland-wifi: phy_rchng RCG update timeout\n");
        return false;
    }

    gHw.done |= kDonePhy;
    // PHY + PHY NOCSR COM + controller resets (SM8850P PCIe0 QMP sequence)
    wr32(gHw.gccPcie.va, kPcie0PipeMux - 0x6b000u, (gHw.saved.mux & ~3u) | 2u);
    wr32(gHw.gccPcie.va, kPcie0PhyBcrOff - 0x6b000u, 1u);
    wr32(gHw.gccPcie.va, kPcie0PhyNocsrBcrOff - 0x6b000u, 1u);
    IODelay(1000);
    wr32(gHw.gccPcie.va, kPcie0PhyBcrOff - 0x6b000u, 0u);
    wr32(gHw.gccPcie.va, kPcie0BcrOff - 0x6b000u, 1u);
    IODelay(1000);
    wr32(gHw.gccPcie.va, kPcie0BcrOff - 0x6b000u, 0u);
    IODelay(1000);

    // PARF configuration
    wr32(gHw.parf.va, kParfDeviceType, 4u);
    wr32(gHw.parf.va, kParfPhyCtrl, rd32(gHw.parf.va, kParfPhyCtrl) & ~1u);
    wr32(gHw.parf.va, kParfDbiBase, static_cast<uint32_t>(kDmCore));
    wr32(gHw.parf.va, kParfDbiBaseHi, static_cast<uint32_t>(kDmCore >> 32));
    wr32(gHw.parf.va, kParfAtuBase, static_cast<uint32_t>(kIatu));
    wr32(gHw.parf.va, kParfAtuBaseHi, static_cast<uint32_t>(kIatu >> 32));
    wr32(gHw.parf.va, kParfSlvSpace, 0u);
    wr32(gHw.parf.va, kParfSlvSpaceHi, 0x80000000u);
    wr32(gHw.parf.va, kParfSysCtrl, rd32(gHw.parf.va, kParfSysCtrl) & ~(1u << 29));
    wr32(gHw.parf.va, kParfMhiClkReset, rd32(gHw.parf.va, kParfMhiClkReset) | (1u << 4));
    // Set REQ_NOT_ENTR_L1 (BIT 5) to prevent PCIe0 RC L1/L1SS entry (avoids Peach WCN7860 0xcafecace SBL drop).
    wr32(gHw.parf.va, kParfPmCtrl, rd32(gHw.parf.va, kParfPmCtrl) | (1u << 5));
    wr32(gHw.parf.va, kParfAxiHalt, rd32(gHw.parf.va, kParfAxiHalt) | (1u << 31));

    // QMP Gen3x2 PHY initialization table (from OPD2513 live.dts)
    for (unsigned i = 0; i < sizeof(kIcelandPcie0PhySeq) / sizeof(kIcelandPcie0PhySeq[0]); ++i) {
        wr32(gHw.phy.va, kIcelandPcie0PhySeq[i].off, kIcelandPcie0PhySeq[i].val);
        if (kIcelandPcie0PhySeq[i].delay_us) IODelay(kIcelandPcie0PhySeq[i].delay_us);
    }

    // Switch pipe_clk mux to PHY, vote pipe_clk, release PHY NOCSR COM + SW_RESET, start PCS
    wr32(gHw.gccPcie.va, kPcie0PipeMux - 0x6b000u, 0u);
    wr32(gHw.gccVote.va, kVotePcie0Off & 0xfffu, rd32(gHw.gccVote.va, kVotePcie0Off & 0xfffu) | (1u << 4));
    wr32(gHw.gccPcie.va, kPcie0PhyNocsrBcrOff - 0x6b000u, 0u);
    wr32(gHw.phy.va, 0x1400u, rd32(gHw.phy.va, 0x1400u) & ~1u);
    wr32(gHw.phy.va, 0x1444u, rd32(gHw.phy.va, 0x1444u) | 3u);
    IODelay(1000);

    for (unsigned t = 0; t < 200u && (rd32(gHw.phy.va, 0x1414u) & 0x80u); ++t) {
        IODelay(100);
    }
    const uint32_t phySt = rd32(gHw.phy.va, 0x1414u);
    const uint32_t pipeCbcr = rd32(gHw.gccPcie.va, kPcie0PipeHalt - 0x6b000u);
    if ((phySt & 0x80u) || (pipeCbcr & (1u << 31))) {
        iceland_power_log("iceland-wifi: PHY not ready st=0x%08x pipe_cbcr=0x%08x\n", phySt, pipeCbcr);
        return false;
    }

    // Root Port bus numbers (keep Gen3 x2 matching QMP Gen3x2 PHY table)
    wr32(gHw.dmCore.va, kDbiBusNumbers, 0x00ff0100u);
    uint32_t cap = rd32(gHw.dmCore.va, 0x34u) & 0xfcu;
    for (unsigned n = 0; cap != 0u && n < 16u && (rd32(gHw.dmCore.va, cap) & 0xffu) != 0x10u; ++n) {
        cap = (rd32(gHw.dmCore.va, cap) >> 8) & 0xfcu;
    }
    gHw.saved.rpXcap = cap;

    // Release PERST# after 100 ms, then enable LTSSM
    IOSleep(100);
    writeGpioOut(kGpioPerst, true);
    IODelay(1000);

    gHw.done |= kDoneLtssm;
    wr32(gHw.parf.va, kParfLtssm, rd32(gHw.parf.va, kParfLtssm) | (1u << 8));
    unsigned linkMs = 0u;
    bool linkUp = false;
    for (unsigned ms = 0; ms < 500u; ++ms) {
        if (pcieLinkIsUp()) { linkUp = true; linkMs = ms; break; }
        IOSleep(1);
    }
    const uint32_t lnkSta = gHw.saved.rpXcap ? (rd32(gHw.dmCore.va, gHw.saved.rpXcap + 0x10u) >> 16) : 0u;
    const uint32_t ltssm = rd32(gHw.parf.va, kParfLtssm) & 0x3fu;
    iceland_power_log("iceland-wifi: PCIe0 link %s in %ums lnksta=0x%04x (Gen%u x%u) ltssm=0x%x rc_id=0x%08x\n",
                      linkUp ? "UP" : "TIMEOUT", linkMs, lnkSta,
                      lnkSta & 0xfu, (lnkSta >> 4) & 0x3fu, ltssm, rd32(gHw.dmCore.va, 0u));
    if (!linkUp) return false;
    native_wifi_stats[16] = linkMs;

    // Program BDF-to-SID table (0x0000 -> 0x1400, 0x0100 -> 0x1401)
    pcieSidOn();

    // Outbound iATU Region 0: CFG0 for bus 1 dev 0
    const uint64_t cfgCpu = kDmCore + 0x100000ULL;
    gHw.done |= kDoneAtu0;
    wr32(gHw.iatu.va, 0x0008u, static_cast<uint32_t>(cfgCpu));
    wr32(gHw.iatu.va, 0x000cu, static_cast<uint32_t>(cfgCpu >> 32));
    wr32(gHw.iatu.va, 0x0010u, static_cast<uint32_t>(cfgCpu + 0xfffffull));
    wr32(gHw.iatu.va, 0x0020u, static_cast<uint32_t>((cfgCpu + 0xfffffull) >> 32));
    wr32(gHw.iatu.va, 0x0014u, 0x01000000u);
    wr32(gHw.iatu.va, 0x0018u, 0u);
    wr32(gHw.iatu.va, 0x0000u, 4u);
    wr32(gHw.iatu.va, 0x0004u, (1u << 31));
    for (unsigned i = 0; i < 10u && !(rd32(gHw.iatu.va, 0x0004u) & (1u << 31)); ++i) IODelay(10);

    if (!mapRegion(cfgCpu, 0x1000, gHw.epCfg)) {
        iceland_power_log("iceland-wifi: EP cfg map failed\n");
        return false;
    }
    const uint32_t epId = rd32(gHw.epCfg.va, 0u);
    gHw.epId = epId;
    native_wifi_stats[15] = epId;
    if (epId != kExpectedEpId) {
        iceland_power_log("iceland-wifi: unexpected EP ID 0x%08x (want 0x%08x)\n", epId, kExpectedEpId);
        return false;
    }

    // Save & size BAR0, assign 0x40400000 (2 MiB), configure iATU Region 1 (MEM32)
    gHw.saved.bar0  = rd32(gHw.epCfg.va, 0x0010u);
    gHw.saved.bar1  = rd32(gHw.epCfg.va, 0x0014u);
    gHw.saved.epCmd = rd32(gHw.epCfg.va, 0x0004u) & 0xffffu;
    gHw.saved.rpCmd = rd32(gHw.dmCore.va, 0x0004u);
    gHw.saved.rpWin = rd32(gHw.dmCore.va, 0x0020u);

    gHw.done |= kDoneBar0;
    wr32(gHw.epCfg.va, 0x0010u, 0xffffffffu);
    const uint32_t bar0Mask = rd32(gHw.epCfg.va, 0x0010u);
    wr32(gHw.epCfg.va, 0x0010u, gHw.saved.bar0);
    const uint32_t bar0Size = ~(bar0Mask & ~0xfu) + 1u;
    if ((bar0Mask & 1u) || bar0Size == 0u || bar0Size > kMemSize) {
        iceland_power_log("iceland-wifi: unexpected BAR0 mask=0x%08x size=0x%x\n", bar0Mask, bar0Size);
        return false;
    }
    gHw.saved.bar64 = ((bar0Mask & 6u) == 4u);
    gHw.bar0Addr = static_cast<uint32_t>(kMemBase);
    gHw.bar0Size = bar0Size;

    wr32(gHw.epCfg.va, 0x0010u, gHw.bar0Addr | (gHw.saved.bar0 & 0xfu));
    if (gHw.saved.bar64) wr32(gHw.epCfg.va, 0x0014u, 0u);
    wr32(gHw.dmCore.va, 0x0020u,
         static_cast<uint32_t>(((kMemBase + kMemSize - 1ULL) & 0xfff00000ULL) | ((kMemBase >> 16) & 0xfff0ULL)));
    wr32(gHw.dmCore.va, 0x0004u, gHw.saved.rpCmd | 0x2u);

    wr32(gHw.iatu.va, 0x0208u, static_cast<uint32_t>(kMemBase));
    wr32(gHw.iatu.va, 0x020cu, static_cast<uint32_t>(kMemBase >> 32));
    wr32(gHw.iatu.va, 0x0210u, static_cast<uint32_t>(kMemBase + kMemSize - 1ULL));
    wr32(gHw.iatu.va, 0x0220u, static_cast<uint32_t>((kMemBase + kMemSize - 1ULL) >> 32));
    wr32(gHw.iatu.va, 0x0214u, static_cast<uint32_t>(kMemBase));
    wr32(gHw.iatu.va, 0x0218u, static_cast<uint32_t>(kMemBase >> 32));
    wr32(gHw.iatu.va, 0x0200u, 0u);
    wr32(gHw.iatu.va, 0x0204u, (1u << 31));
    for (unsigned i = 0; i < 10u && !(rd32(gHw.iatu.va, 0x0204u) & (1u << 31)); ++i) IODelay(10);

    wr32(gHw.epCfg.va, 0x0004u, (rd32(gHw.epCfg.va, 0x0004u) & 0xffff0000u) | gHw.saved.epCmd | 0x2u);
    if (!mapRegion(gHw.bar0Addr, gHw.bar0Size, gHw.bar0)) {
        iceland_power_log("iceland-wifi: BAR0 map(0x%x, 0x%x) failed\n", gHw.bar0Addr, gHw.bar0Size);
        return false;
    }

    iceland_power_log("iceland-wifi: WCN7860 hw2.0 EP=0x%08x (17cb:110e) BAR0=0x%08x(0x%x) link=%ums\n",
                      gHw.epId, gHw.bar0Addr, gHw.bar0Size, linkMs);
    return true;
}

// ---- Phase 2 PCIe Bus Master, Config Space & DesignWare iMSI (SPI 141) ----
constexpr uint32_t kMsiAddrLo  = 0x820u;
constexpr uint32_t kMsiAddrHi  = 0x824u;
constexpr uint32_t kMsiEnable0 = 0x828u;
constexpr uint32_t kMsiMask0   = 0x82cu;
constexpr uint32_t kMsiStatus0 = 0x830u;
constexpr uint32_t kMsiSpi     = 141u;

uint32_t gEpPcieCap = 0u, gEpMsiCap = 0u;
volatile uint32_t gMsiPending = 0u, gMsiCount = 0u, gMsiBits = 0u, gMsiWake = 0u;
volatile uint32_t gWifiInReset = 0u;
bool gMsiAttached = false;

void wifiPcieEnableBusMaster() {
    gHw.done |= kDoneBm;
    wr32(gHw.dmCore.va, 0x0004u, rd32(gHw.dmCore.va, 0x0004u) | 0x6u);
    wr32(gHw.epCfg.va, 0x0004u, (rd32(gHw.epCfg.va, 0x0004u) & 0xffff0000u) | (rd32(gHw.epCfg.va, 0x0004u) & 0xffffu) | 0x6u);
}

uint32_t wifiPcieFindExtCap(uintptr_t base, uint16_t capId) {
    uint32_t off = 0x100u;
    for (unsigned g = 0; off >= 0x100u && off < 0xffcu && g < 48u; ++g) {
        const uint32_t h = rd32(base, off);
        if (h == 0u || h == 0xffffffffu) break;
        if ((h & 0xffffu) == capId) return off;
        off = (h >> 20) & 0xffcu;
    }
    return 0u;
}

void wifiPcieTuneLink() {
    const uint32_t xr = gHw.saved.rpXcap;
    const uint32_t xe = gEpPcieCap;
    if (!xr || !xe || !gHw.dmCore.va || !gHw.epCfg.va) return;

    // 1) DevCtl: MRRS 512 B + error reporting on both Root Port and Endpoint
    const uint32_t rpDc = rd32(gHw.dmCore.va, xr + 0x08u);
    wr32(gHw.dmCore.va, xr + 0x08u, (rpDc & 0xffff0000u) | ((rpDc & 0xffffu & ~0x7000u) | 0x2000u | 0xfu));
    const uint32_t epDc = rd32(gHw.epCfg.va, xe + 0x08u);
    wr32(gHw.epCfg.va, xe + 0x08u, (epDc & 0xffff0000u) | ((epDc & 0xffffu & ~0x7000u) | 0x2000u | 0xfu));

    // 2) LTR: zero max snoop/no-snoop latency on EP LTR extcap (0x18), enable LTR in DevCtl2 on RP & EP
    if (((rd32(gHw.epCfg.va, xe + 0x24u) >> 11) & 1u) && ((rd32(gHw.dmCore.va, xr + 0x24u) >> 11) & 1u)) {
        const uint32_t epLtr = wifiPcieFindExtCap(gHw.epCfg.va, 0x0018u);
        if (epLtr) wr32(gHw.epCfg.va, epLtr + 0x04u, 0u);
        const uint32_t rpDc2 = rd32(gHw.dmCore.va, xr + 0x28u);
        wr32(gHw.dmCore.va, xr + 0x28u, (rpDc2 & 0xffff0000u) | (rpDc2 & 0xffffu) | (1u << 10));
        const uint32_t epDc2 = rd32(gHw.epCfg.va, xe + 0x28u);
        wr32(gHw.epCfg.va, xe + 0x28u, (epDc2 & 0xffff0000u) | (epDc2 & 0xffffu) | (1u << 10));
    }

    // 3) Common Clock Configuration (LnkCtl bit 6) on EP then RP + Link Retrain (RP LnkCtl bit 5)
    const uint32_t epLc = rd32(gHw.epCfg.va, xe + 0x10u) & 0xffffu;
    const uint32_t rpLc = rd32(gHw.dmCore.va, xr + 0x10u) & 0xffffu;
    wr32(gHw.epCfg.va, xe + 0x10u, epLc | (1u << 6));
    wr32(gHw.dmCore.va, xr + 0x10u, rpLc | (1u << 6));
    for (unsigned i = 0; i < 1000u && ((rd32(gHw.dmCore.va, xr + 0x10u) >> 27) & 1u); ++i) IOSleep(1);
    wr32(gHw.dmCore.va, xr + 0x10u, rpLc | (1u << 6) | (1u << 5));
    uint32_t st = 0u;
    unsigned ms = 0u;
    for (; ms < 1000u; ++ms) {
        IOSleep(1);
        st = rd32(gHw.dmCore.va, xr + 0x10u) >> 16;
        if (!((st >> 11) & 1u) && ((st >> 13) & 1u)) break;
    }
    iceland_power_log("iceland-wifi: PCIe0 link tune (MRRS=512 LTR CCC+retrain %ums): lnksta=0x%04x (Gen%u x%u) ep=0x%08x\n",
                      ms, st, st & 0xfu, (st >> 4) & 0x3fu, rd32(gHw.epCfg.va, 0u));
}

bool wifiPcieFindEpCaps() {
    gEpPcieCap = 0u;
    gEpMsiCap = 0u;
    uint8_t cap = static_cast<uint8_t>(rd32(gHw.epCfg.va, 0x34u) & 0xffu);
    for (unsigned g = 0; cap >= 0x40u && g < 48u; ++g) {
        const uint32_t w = rd32(gHw.epCfg.va, cap);
        if (static_cast<uint8_t>(w) == 0x10u) gEpPcieCap = cap;
        if (static_cast<uint8_t>(w) == 0x05u) gEpMsiCap = cap;
        cap = static_cast<uint8_t>(w >> 8);
    }
    if (gEpPcieCap != 0u && gEpMsiCap != 0u) {
        wifiPcieTuneLink();
        return true;
    }
    return false;
}

int wifiCfgRead(int off, int size, uint32_t *v) {
    uint32_t o = static_cast<uint32_t>(off);
    if (o & 0x80000000u) o = gEpPcieCap + (o & 0x7fffffffu);
    const uint32_t w = rd32(gHw.epCfg.va, o & ~3u);
    *v = (size == 4) ? w : (size == 2) ? ((w >> ((o & 2u) * 8u)) & 0xffffu) : ((w >> ((o & 3u) * 8u)) & 0xffu);
    return 0;
}

int wifiCfgWrite(int off, int size, uint32_t v) {
    uint32_t o = static_cast<uint32_t>(off);
    if (o == 0x80000008u && size == 2) {
        // Keep MRRS=512 B + error reporting; nw_pci.c tries to force 128 B.
        v = (v & ~0x7000u) | 0x2000u | 0xfu;
    }
    if (o & 0x80000000u) o = gEpPcieCap + (o & 0x7fffffffu);
    if (size == 4) { wr32(gHw.epCfg.va, o, v); return 0; }
    const unsigned shift = ((size == 2) ? (o & 2u) : (o & 3u)) * 8u;
    const uint32_t mask = ((size == 2) ? 0xffffu : 0xffu) << shift;
    wr32(gHw.epCfg.va, o & ~3u, (rd32(gHw.epCfg.va, o & ~3u) & ~mask) | ((v << shift) & mask));
    return 0;
}

int wifiMsiTarget(uint32_t *lo, uint32_t *hi, uint32_t *data) {
    *lo = static_cast<uint32_t>(gArena.iova);
    *hi = static_cast<uint32_t>(gArena.iova >> 32);
    *data = 0u;
    return 0;
}

void wifiMsiIrq(void *) {
    if (__atomic_load_n(&gWifiInReset, __ATOMIC_ACQUIRE)) return;
    const uint32_t st = rd32(gHw.dmCore.va, kMsiStatus0);
    if (st) wr32(gHw.dmCore.va, kMsiStatus0, st);
    gMsiCount = gMsiCount + 1u;
    gMsiBits = gMsiBits | st;
    __atomic_fetch_or(&gMsiPending, st, __ATOMIC_RELEASE);
    static uint32_t empty = 0u;
    empty = st ? 0u : (empty + 1u);
    if (empty > 100000u) {
        wr32(gHw.dmCore.va, kMsiEnable0, 0u);
        gMsiAttached = false;
    }
    __atomic_store_n(&gMsiWake, 1u, __ATOMIC_RELEASE);
    thread_wakeup(event_t(&gMsiWake));
}

int wifiMsiAttach() {
    if (!armcpu_spi_attach || !gHw.dmCore.va) return -78;
    wr32(gHw.dmCore.va, kMsiAddrLo, static_cast<uint32_t>(gArena.iova));
    wr32(gHw.dmCore.va, kMsiAddrHi, static_cast<uint32_t>(gArena.iova >> 32));
    wr32(gHw.dmCore.va, kMsiMask0, 0u);
    wr32(gHw.dmCore.va, kMsiEnable0, 0xffffffffu);
    const int rc = armcpu_spi_attach(32u + kMsiSpi, false, wifiMsiIrq, nullptr, nullptr, nullptr);
    gMsiAttached = (rc == 0);
    return rc;
}

void wifiMsiWait(unsigned ms) {
    if (__atomic_exchange_n(&gMsiWake, 0u, __ATOMIC_ACQ_REL)) return;
    assert_wait_timeout(event_t(&gMsiWake), THREAD_UNINT, ms, NSEC_PER_MSEC);
    if (__atomic_exchange_n(&gMsiWake, 0u, __ATOMIC_ACQ_REL)) {
        clear_wait(current_thread(), THREAD_AWAKENED);
        return;
    }
    thread_block(THREAD_CONTINUE_NULL);
    __atomic_store_n(&gMsiWake, 0u, __ATOMIC_RELEASE);
}

// Safe in-band WCN7860 reset matching upstream ath12k_pci_sw_reset(ab, false) / peach_mhi_cold_reload:
// clears MHI vector DBs, clears WLAON_WARM_SW_ENTRY so Q6 exits RDDM/warm loop, pulses
// PCIE_SOC_GLOBAL_RESET_V over BAR0, and triggers MHICTRL_RESET.
// Keeps host PCIe0 link/PHY/BCR/WLAN_EN untouched (pulsing PCIe0 BCR while pipe_clk & L0 are active
// triggers SM8850P NoC/PCIe 900E crashdump).
int wifiPcieColdResetRetrain() {
    if (__atomic_load_n(&gHw.quiesced, __ATOMIC_ACQUIRE)) return -19;
    if (!gHw.bar0.va || !gHw.dmCore.va || !gHw.epCfg.va) return -19;
    if (!pcieLinkIsUp() || rd32(gHw.epCfg.va, 0u) != kExpectedEpId) {
        iceland_power_log("iceland-wifi: sw_reset aborted (PCIe0 link down)\n");
        return -19;
    }
    if (__atomic_exchange_n(&gWifiInReset, 1u, __ATOMIC_ACQ_REL)) return -16;

    constexpr uint32_t kWinReg     = 0x3278u;     // WINDOW_REG_ADDRESS_QCC2072
    constexpr uint32_t kWinEnable  = 0x40000000u; // WINDOW_ENABLE_BIT
    constexpr uint32_t kWinStart   = 0x80000u;    // WINDOW_START
    constexpr uint32_t kWinRange   = 0x7ffffu;    // WINDOW_RANGE_MASK
    constexpr uint32_t kSocWake    = 0x3004u;     // PCIE_SOC_WAKE_PCIE_LOCAL_REG
    constexpr uint32_t kSocReset   = 0x3008u;     // PCIE_SOC_GLOBAL_RESET
    constexpr uint32_t kMhiCtrl    = 0x0038u;
    constexpr uint32_t kMhiStatus  = 0x0048u;
    constexpr uint32_t kWlaonWarm  = 0x01f80504u; // WLAON_WARM_SW_ENTRY
    constexpr uint32_t kWlaonCause = 0x01f8060cu; // WLAON_SOC_RESET_CAUSE_REG

    // 1. Mask & clear DesignWare iMSI during SOC_GLOBAL_RESET.
    wr32(gHw.dmCore.va, kMsiEnable0, 0u);
    wr32(gHw.dmCore.va, kMsiMask0, 0xffffffffu);
    wr32(gHw.dmCore.va, kMsiStatus0, 0xffffffffu);
    __atomic_store_n(&gMsiPending, 0u, __ATOMIC_RELEASE);
    IODelay(500);

    // 2. Wake UMAC local domain and clear MHI vector doorbells (ath12k_mhi_clear_vector).
    wr32(gHw.bar0.va, kSocWake, 1u);
    IOSleep(5);
    wr32(gHw.bar0.va, 0x360u, 0u); // PCIE_TXVECDB
    wr32(gHw.bar0.va, 0x368u, 0u); // PCIE_TXVECSTATUS
    wr32(gHw.bar0.va, 0x394u, 0u); // PCIE_RXVECDB
    wr32(gHw.bar0.va, 0x39cu, 0u); // PCIE_RXVECSTATUS

    // 3. Clear WLAON_WARM_SW_ENTRY & read-clear WLAON_SOC_RESET_CAUSE_REG (ath12k_pci_clear_dbg_registers).
    const uint32_t savedWin = rd32(gHw.bar0.va, kWinReg);
    const uint32_t wlaonWin = (kWlaonWarm >> 19) & 0x3fu;
    wr32(gHw.bar0.va, kWinReg, kWinEnable | (savedWin & 0xffffffc0u) | wlaonWin);
    (void)rd32(gHw.bar0.va, kWinReg);
    const uint32_t warmBefore = rd32(gHw.bar0.va, kWinStart + (kWlaonWarm & kWinRange));
    IOSleep(10);
    wr32(gHw.bar0.va, kWinStart + (kWlaonWarm & kWinRange), 0u);
    IOSleep(10);
    const uint32_t resetCause = rd32(gHw.bar0.va, kWinStart + (kWlaonCause & kWinRange));

    // 4. Pulse PCIE_SOC_GLOBAL_RESET_V (ath12k_pci_soc_global_reset).
    const uint32_t rst = rd32(gHw.bar0.va, kSocReset);
    wr32(gHw.bar0.va, kSocReset, rst | 1u);
    IOSleep(10);
    wr32(gHw.bar0.va, kSocReset, rst & ~1u);
    IOSleep(10);
    const uint32_t rstAfter = rd32(gHw.bar0.va, kSocReset);
    wr32(gHw.bar0.va, kWinReg, savedWin | kWinEnable);
    (void)rd32(gHw.bar0.va, kWinReg);

    // 5. Pulse MHICTRL_RESET and wait for RDDM exit to PBL/SBL (ath12k_mhi_set_mhictrl_reset).
    wr32(gHw.bar0.va, kMhiCtrl, 0x2u);
    IOSleep(10);
    uint32_t bhiOff = rd32(gHw.bar0.va, 0x28u);
    if (bhiOff >= gHw.bar0Size - 0x40u) bhiOff = 0x100u;
    uint32_t ee = 99u, mhistat = 0u, mhictrl = 0u;
    for (unsigned t = 0; t < 40u; ++t) {
        mhictrl = rd32(gHw.bar0.va, kMhiCtrl);
        mhistat = rd32(gHw.bar0.va, kMhiStatus);
        ee = rd32(gHw.bar0.va, bhiOff + 0x28u);
        if ((mhictrl & 0x2u) == 0u && ee != 3u && ee != 0xffffffffu) break;
        IOSleep(10);
    }

    // 6. Re-arm DesignWare iMSI delivery.
    wr32(gHw.dmCore.va, kMsiStatus0, 0xffffffffu);
    wr32(gHw.dmCore.va, kMsiMask0, 0u);
    wr32(gHw.dmCore.va, kMsiEnable0, 0xffffffffu);
    __atomic_store_n(&gWifiInReset, 0u, __ATOMIC_RELEASE);

    iceland_power_log("iceland-wifi: sw_reset done warm=0x%x cause=0x%x rst=0x%x ctrl=0x%x st=0x%x ee=%u\n",
                      warmBefore, resetCause, rstAfter, mhictrl, mhistat, ee);
    return (rstAfter == 0xffffffffu || ee == 3u || ee == 0xffffffffu) ? -5 : 0;
}

void wifiPcieQuiesceInternal(const char *why) {
    const uint32_t d = __atomic_load_n(&gHw.done, __ATOMIC_ACQUIRE);
    if (d == 0u || __atomic_exchange_n(&gHw.quiesced, 1u, __ATOMIC_ACQ_REL)) return;

    const bool up = (d & kDoneLtssm) && pcieLinkIsUp();
    iceland_power_log("iceland-wifi: quiesce (%s) done=0x%x link=%s\n", why, d, up ? "up" : "down");

    if ((d & kDoneBm) && up && gHw.epCfg.va && rd32(gHw.epCfg.va, 0u) == kExpectedEpId) {
        wr32(gHw.epCfg.va, 0x0004u, rd32(gHw.epCfg.va, 0x0004u) & 0xfffbu);
    }
    if ((d & kDoneBm) && gHw.dmCore.va) {
        wr32(gHw.dmCore.va, 0x0004u, rd32(gHw.dmCore.va, 0x0004u) & ~4u);
    }
    wifiSmmuQuiesce(d);

    if (d & kDoneBar0) {
        if (up && gHw.epCfg.va && rd32(gHw.epCfg.va, 0u) == kExpectedEpId) {
            wr32(gHw.epCfg.va, 0x0004u, (rd32(gHw.epCfg.va, 0x0004u) & 0xffff0000u) | gHw.saved.epCmd);
            if (gHw.saved.bar64) wr32(gHw.epCfg.va, 0x0014u, gHw.saved.bar1);
            wr32(gHw.epCfg.va, 0x0010u, gHw.saved.bar0);
        }
        if (gHw.iatu.va) wr32(gHw.iatu.va, 0x0204u, 0u);
        if (gHw.dmCore.va) {
            wr32(gHw.dmCore.va, 0x0004u, gHw.saved.rpCmd);
            wr32(gHw.dmCore.va, 0x0020u, gHw.saved.rpWin);
        }
    }
    if ((d & kDoneAtu0) && gHw.iatu.va) wr32(gHw.iatu.va, 0x0004u, 0u);
    if (d & kDoneSid) pcieSidOff();
    if ((d & kDoneLtssm) && gHw.parf.va) {
        wr32(gHw.parf.va, kParfLtssm, rd32(gHw.parf.va, kParfLtssm) & ~(1u << 8));
    }
    if (d & kDoneD2) {
        if (gHw.tlmmPerst.va) writeGpioOut(kGpioPerst, false);
        if ((d & kDonePhy) && gHw.phy.va && gHw.gccPcie.va) {
            wr32(gHw.phy.va, 0x1444u, 0u);
            wr32(gHw.phy.va, 0x1400u, rd32(gHw.phy.va, 0x1400u) | 1u);
            wr32(gHw.phy.va, 0x1440u, gHw.saved.pd);
            wr32(gHw.gccPcie.va, kPcie0PhyNocsrBcrOff - 0x6b000u, 1u);
            wr32(gHw.gccPcie.va, kPcie0PhyBcrOff - 0x6b000u, 1u);
            IODelay(100);
            wr32(gHw.gccPcie.va, kPcie0PhyBcrOff - 0x6b000u, 0u);
            wr32(gHw.gccPcie.va, kPcie0PhyNocsrBcrOff - 0x6b000u, 0u);
            wr32(gHw.gccPcie.va, kPcie0PipeMux - 0x6b000u, gHw.saved.mux);
        }
        if (gHw.gccPcie.va) {
            wr32(gHw.gccPcie.va, kPcie0PhyRchngCfg - 0x6b000u, gHw.saved.rcg);
            wr32(gHw.gccPcie.va, kPcie0PhyRchngCmd - 0x6b000u, rd32(gHw.gccPcie.va, kPcie0PhyRchngCmd - 0x6b000u) | 1u);
        }
        if (gHw.tlmmPerst.va) {
            writeGpioCfg(kGpioPerst, gHw.saved.c102);
            wr32(gHw.tlmmPerst.va, 4u, gHw.saved.i102);
        }
    }
    wifiPowerClocksQuiesce(d);
    iceland_power_log("iceland-wifi: quiesce done\n");
}

}  // namespace
