// SPDX-License-Identifier: BSD-2-Clause-Patent
// OnePlus Pad 3 Pro (OPD2513 / SM8850P) Phase 1 Wi-Fi Power & Clock Sequencer.
// Hardware truth aligned with OPD2513 live.dts and verified SM8850 + WCN7860 hw2.0 bring-up.

namespace {

enum : uint32_t {
    kDoneRail  = 1u << 0,
    kDonePwr   = 1u << 1,
    kDoneGdsc  = 1u << 2,
    kDoneClk   = 1u << 3,
    kDoneD2    = 1u << 4,
    kDonePhy   = 1u << 5,
    kDoneLtssm = 1u << 6,
    kDoneSid   = 1u << 7,
    kDoneAtu0  = 1u << 8,
    kDoneBar0  = 1u << 9,
    kDoneSmmu  = 1u << 10,
    kDoneBm    = 1u << 11,
};

struct SavedState {
    uint32_t c16 = 0, i16 = 0;
    uint32_t c102 = 0, i102 = 0;
    uint32_t rcg = 0, mux = 0, pd = 0;
    uint32_t g0 = 0, g1 = 0;
    uint32_t v0 = 0, v8 = 0, v18 = 0, t0 = 0;
    uint32_t sidCfg = 0;
    uint32_t sidTbl[256] = {};
    uint32_t epCmd = 0, bar0 = 0, bar1 = 0;
    uint32_t rpCmd = 0, rpWin = 0, rpXcap = 0;
    bool bar64 = false;
    uint32_t ufsCensus[4] = {};
    bool ufsCensusValid = false;
};

struct WifiHwState {
    Region gccVote, gccPcie, tcsr;
    Region tlmmWlan, tlmmPerst, tlmmSol;
    Region parf, phy, dmCore, iatu, epCfg, bar0;
    Region smmu;
    uint32_t smmuPages = 0;
    uint32_t ufsCbOff = 0;
    struct smmu_plan smmuPlan = {};
    SavedState saved = {};
    uint32_t epId = 0;
    uint32_t bar0Addr = 0;
    uint32_t bar0Size = 0;
    volatile uint32_t done = 0;
    volatile uint32_t quiesced = 0;
} gHw;

inline uint32_t readGpioCfg(uint32_t pin) {
    if (pin >= kGpioWlanEn && pin < kGpioWlanEn + 4u) return rd32(gHw.tlmmWlan.va, (pin - kGpioWlanEn) * 0x1000u);
    if (pin >= kGpioPerst && pin < kGpioPerst + 4u) return rd32(gHw.tlmmPerst.va, (pin - kGpioPerst) * 0x1000u);
    if (pin >= kGpioHostSol && pin < kGpioHostSol + 2u) return rd32(gHw.tlmmSol.va, (pin - kGpioHostSol) * 0x1000u);
    return 0u;
}

inline uint32_t readGpioInOut(uint32_t pin) {
    if (pin >= kGpioWlanEn && pin < kGpioWlanEn + 4u) return rd32(gHw.tlmmWlan.va, (pin - kGpioWlanEn) * 0x1000u + 4u);
    if (pin >= kGpioPerst && pin < kGpioPerst + 4u) return rd32(gHw.tlmmPerst.va, (pin - kGpioPerst) * 0x1000u + 4u);
    if (pin >= kGpioHostSol && pin < kGpioHostSol + 2u) return rd32(gHw.tlmmSol.va, (pin - kGpioHostSol) * 0x1000u + 4u);
    return 0u;
}

inline void writeGpioCfg(uint32_t pin, uint32_t val) {
    if (pin >= kGpioWlanEn && pin < kGpioWlanEn + 4u) wr32(gHw.tlmmWlan.va, (pin - kGpioWlanEn) * 0x1000u, val);
    else if (pin >= kGpioPerst && pin < kGpioPerst + 4u) wr32(gHw.tlmmPerst.va, (pin - kGpioPerst) * 0x1000u, val);
    else if (pin >= kGpioHostSol && pin < kGpioHostSol + 2u) wr32(gHw.tlmmSol.va, (pin - kGpioHostSol) * 0x1000u, val);
}

inline void writeGpioOut(uint32_t pin, bool high) {
    if (pin >= kGpioWlanEn && pin < kGpioWlanEn + 4u) wr32(gHw.tlmmWlan.va, (pin - kGpioWlanEn) * 0x1000u + 4u, high ? 2u : 0u);
    else if (pin >= kGpioPerst && pin < kGpioPerst + 4u) wr32(gHw.tlmmPerst.va, (pin - kGpioPerst) * 0x1000u + 4u, high ? 2u : 0u);
    else if (pin >= kGpioHostSol && pin < kGpioHostSol + 2u) wr32(gHw.tlmmSol.va, (pin - kGpioHostSol) * 0x1000u + 4u, high ? 2u : 0u);
}

bool wifiPowerMapRegs() {
    return mapRegion(kGcc + 0x52000ULL, 0x1000, gHw.gccVote) &&
           mapRegion(kGcc + 0x6b000ULL, 0x5000, gHw.gccPcie) &&
           mapRegion(kTcsrCc, 0x1000, gHw.tcsr) &&
           mapRegion(kTlmm + (uint64_t)kGpioWlanEn * 0x1000ULL, 4ULL * 0x1000ULL, gHw.tlmmWlan) &&
           mapRegion(kTlmm + (uint64_t)kGpioPerst * 0x1000ULL, 4ULL * 0x1000ULL, gHw.tlmmPerst) &&
           mapRegion(kTlmm + (uint64_t)kGpioHostSol * 0x1000ULL, 2ULL * 0x1000ULL, gHw.tlmmSol);
}

bool wifiWcnPowerUp() {
    // Hold BT_EN low during WLAN bring-up, then vote shared WCN7860 PMU rails via RPMh.
    if (iceland_wcn_bt_reset) (void)iceland_wcn_bt_reset(false);
    const int wcnRc = iceland_wcn_power_get ? iceland_wcn_power_get(0u) : -38;
    if (wcnRc != 0) {
        iceland_power_log("iceland-wifi: WCN PMU rails vote failed rc=%d\n", wcnRc);
        return false;
    }
    gHw.done |= kDoneRail;

    gHw.saved.c16 = readGpioCfg(kGpioWlanEn);
    gHw.saved.i16 = readGpioInOut(kGpioWlanEn);
    const uint32_t preG18 = readGpioCfg(kGpioSwCtrl);
    const uint32_t preG19 = readGpioCfg(kGpioWlanSw);

    writeGpioCfg(kGpioClkReq, (1u << 2) | 3u);
    writeGpioCfg(kGpioWake, 3u);
    writeGpioCfg(kGpioHostSol, (1u << 6) | 1u);
    writeGpioCfg(kGpioSwCtrl, (preG18 & ~0x3cu) | (1u << 2));
    writeGpioCfg(kGpioWlanSw, (preG19 & ~0x3cu) | (1u << 2));

    // Assert WLAN_EN low -> high (16mA pull-up OE, matching live.dts cnss_wlan_en_active)
    writeGpioCfg(kGpioWlanEn, (1u << 9) | (7u << 6) | 3u);
    writeGpioOut(kGpioWlanEn, false);
    IOSleep(10);
    gHw.done |= kDonePwr;
    writeGpioOut(kGpioWlanEn, true);
    IOSleep(50);

    const uint32_t swCtrlIo = readGpioInOut(kGpioSwCtrl);
    iceland_power_log("iceland-wifi: WCN7860 power up gpio16=%x/%x sw_ctrl(gpio18)=%x\n",
                      readGpioCfg(kGpioWlanEn), readGpioInOut(kGpioWlanEn), swCtrlIo);
    return true;
}

bool wifiGdscOn(uint32_t off) {
    const uint32_t regOff = off - 0x6b000u;
    wr32(gHw.gccPcie.va, regOff, rd32(gHw.gccPcie.va, regOff) & ~1u);
    for (unsigned t = 0; t < 1000u; ++t) {
        if (rd32(gHw.gccPcie.va, regOff) & (1u << 31)) return true;
        IODelay(100);
    }
    iceland_power_log("iceland-wifi: GDSC +0x%x timeout (0x%08x)\n", off, rd32(gHw.gccPcie.va, regOff));
    return false;
}

bool wifiPciePowerClocksUp() {
    // Vote PCIe0 QMP PHY supplies (L3I_E0 0.88V, L1D_E0 1.20V) before enabling GDSCs.
    if (iceland_pcie0_phy_power_get) {
        const int phyPwrRc = iceland_pcie0_phy_power_get();
        if (phyPwrRc != 0) {
            iceland_power_log("iceland-wifi: PCIe0 PHY supply vote failed rc=%d\n", phyPwrRc);
            return false;
        }
    }

    gHw.saved.g0  = rd32(gHw.gccPcie.va, kPcie0GdscOff - 0x6b000u);
    gHw.saved.g1  = rd32(gHw.gccPcie.va, kPcie0PhyGdscOff - 0x6b000u);
    gHw.saved.v0  = rd32(gHw.gccVote.va, kVoteAggreOff & 0xfffu);
    gHw.saved.v8  = rd32(gHw.gccVote.va, kVotePcie0Off & 0xfffu);
    gHw.saved.v18 = rd32(gHw.gccVote.va, kVotePhyAuxOff & 0xfffu);
    gHw.saved.t0  = rd32(gHw.tcsr.va, 0x44u);

    gHw.done |= kDoneGdsc;
    if (!wifiGdscOn(kPcie0GdscOff) || !wifiGdscOn(kPcie0PhyGdscOff)) return false;

    gHw.done |= kDoneClk;
    wr32(gHw.tcsr.va, 0x44u, gHw.saved.t0 | 1u);
    wr32(gHw.gccVote.va, kVotePcie0Off & 0xfffu, gHw.saved.v8 | kVotePcie0Bits);
    wr32(gHw.gccVote.va, kVoteAggreOff & 0xfffu, gHw.saved.v0 | kVoteAggreBit);
    wr32(gHw.gccVote.va, kVotePhyAuxOff & 0xfffu, gHw.saved.v18 | kVotePhyAuxBit);
    IODelay(1000);

    bool clksOn = false;
    for (unsigned t = 0; t < 200u; ++t) {
        // Before PHY init, check cfg_ahb, aux, phy_aux, phy_rchng halt bits.
        // Bit 4 of 0x52008 (pipe_clk / mstr) is voted right after PHY table load.
        const uint32_t halted =
            rd32(gHw.gccPcie.va, kPcie0CfgHalt - 0x6b000u) |
            rd32(gHw.gccPcie.va, kPcie0AuxHalt - 0x6b000u) |
            rd32(gHw.gccPcie.va, kPcie0PhyAuxHalt - 0x6b000u) |
            rd32(gHw.gccPcie.va, kPcie0PhyRchngHalt - 0x6b000u);
        if ((halted & (1u << 31)) == 0u) { clksOn = true; break; }
        IODelay(50);
    }
    if (!clksOn) {
        iceland_power_log("iceland-wifi: PCIe0 clocks halted cfg=%x aux=%x phyAux=%x rchng=%x slv=%x mstr=%x\n",
                          rd32(gHw.gccPcie.va, kPcie0CfgHalt - 0x6b000u),
                          rd32(gHw.gccPcie.va, kPcie0AuxHalt - 0x6b000u),
                          rd32(gHw.gccPcie.va, kPcie0PhyAuxHalt - 0x6b000u),
                          rd32(gHw.gccPcie.va, kPcie0PhyRchngHalt - 0x6b000u),
                          rd32(gHw.gccPcie.va, kPcie0SlvHalt - 0x6b000u),
                          rd32(gHw.gccPcie.va, kPcie0MstrHalt - 0x6b000u));
        return false;
    }
    return true;
}

void wifiPowerClocksQuiesce(uint32_t d) {
    if ((d & kDoneClk) && gHw.gccVote.va && gHw.tcsr.va) {
        wr32(gHw.gccVote.va, kVotePhyAuxOff & 0xfffu,
             rd32(gHw.gccVote.va, kVotePhyAuxOff & 0xfffu) & ~(kVotePhyAuxBit & ~gHw.saved.v18));
        wr32(gHw.gccVote.va, kVoteAggreOff & 0xfffu,
             rd32(gHw.gccVote.va, kVoteAggreOff & 0xfffu) & ~(kVoteAggreBit & ~gHw.saved.v0));
        wr32(gHw.gccVote.va, kVotePcie0Off & 0xfffu,
             rd32(gHw.gccVote.va, kVotePcie0Off & 0xfffu) & ~((kVotePcie0Bits | (1u << 4)) & ~gHw.saved.v8));
        wr32(gHw.tcsr.va, 0x44u, gHw.saved.t0);
    }
    if ((d & kDoneGdsc) && gHw.gccPcie.va) {
        wr32(gHw.gccPcie.va, kPcie0PhyGdscOff - 0x6b000u, gHw.saved.g1);
        wr32(gHw.gccPcie.va, kPcie0GdscOff - 0x6b000u, gHw.saved.g0);
    }
    if ((d & kDonePwr) && gHw.tlmmWlan.va) {
        writeGpioOut(kGpioWlanEn, false);
        writeGpioCfg(kGpioWlanEn, gHw.saved.c16);
        wr32(gHw.tlmmWlan.va, 4u, gHw.saved.i16);
    }
    // Note: shared RPMh regulator votes are intentionally kept (shared with BT & boot chain).
}

}  // namespace
