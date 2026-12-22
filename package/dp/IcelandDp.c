/*
 * DP4 (30 Nov 2026): DisplayPort alt mode on the Pad 4 (SM8850 kaanapali), stages S1b and S2 of runs/dp1/REPORT.md. Two
 * boot words, both off by default: without icedp_census= and icedp= nothing in this file runs, maps, allocates, reads,
 * writes or logs (two PE_parse_boot_argn at start; the PAN hook in IcelandBatteryProbe.cpp reads one flag that stays 0).
 * QEMU's virt (psci_smp_hvc) and any other panel than the Pad's: one "not here" line, nothing else.
 *
 * icedp_census=1 (S1b, read only, unattended-safe): one census icedp_census_at=S s after the start (default 60, 5..3600),
 *   and again at the first HPD high when icedp is on (before any S2 write). Loads only, each block behind its own gate,
 *   piano's D1 order (lenzhang/UniXNU-xiaomipad8pro 5ba8df86 package/PianoDp/DpSurvey.h, BSD-2-Clause-Patent; its rules
 *   re-written in C for kaanapali's addresses): GCC's display AHB, then DISPCC (MDSS GDSC, MDSS AHB, MDP) and its DPTX0
 *   AUX / LINK / LINK_INTF / PIXEL0 branches and sources; the DP controller only with the MDSS gate open and DPTX0 AUX on
 *   (its link block with LINK + LINK_INTF on, p0 with PIXEL0 on; the AUX FIFO and the HPD acknowledge never); the DPU's
 *   CTL0-5, LM0-7, MERGE_3D_0-3, INTF_0 / INTF_3 with the MDSS gate open and its "free" verdict; the QMP PHY's DP_COM
 *   and DP half only with GCC_USB3_PHY_GDSC on and its aux / com_aux clocks on; TLMM GPIO 60 (orientation) and 44 / 45
 *   (I2C3); QUP wrapper 1's votes and, with every wrapper-1 / SE3 clock on, SE3's GENI words (does the boot loader leave
 *   it an I2C engine with a clock and SCL timing: what S2's I2C step needs). Anything gated off: "not clocked: not read".
 *
 * icedp=<bits> (S2, OWNER PRESENT: a powered USB-C dock with DP + PD passthrough and a monitor). Each bit one step; the
 *   steps run in this order on a PAN notification with SVID 0xff01, mux 2 or 3 and HPD 1; a step whose bit is off ends
 *   the chain there (the owner's test can stop at any step); the first failing step undoes everything done before it, in
 *   reverse order; HPD 0, mux 0, another SVID or icedp_hold=S s (default 300, 30..1800) undo it as well. At most
 *   icedp_tries=N plugs a boot (default 4).
 *   0x01 PAN   read only: every PAN message of the SoCCP (GLINK owner 32780) copied by the battery thread's reader and
 *              decoded here: opcode, SVID (the opcode's high half, Linux pmic_glink_altmode.c:585-586), port, orientation,
 *              mux, pin assignment, HPD, IRQ_HPD. With it, IcelandBatteryProbe.cpp's usbh_pan also takes the SVID-tagged
 *              notification (opcode 0xff010016) and acknowledges it as Linux does; without icedp it takes 0x16 alone (as
 *              before: a DP notification is dropped there unseen and unacknowledged).
 *   0x02 CLK   DISPCC DPTX0 AUX: its RCG put on XO 19.2 MHz only when it is on another source (Linux's only rate,
 *              dispcc-kaanapali.c:317-320, 410-423), then the branch 0x8074 enabled; MDSS GDSC / AHB must read on.
 *   0x04 PHY   the QMP combo PHY's DP half for AUX only (no lane, no PLL training): GCC_USB3_PHY_GDSC, the "phy" /
 *              "common" resets pulsed, aux / TCSR clkref / com_aux on -- only when the PHY was found powered down (a PHY
 *              the USB side runs is never reset: refused while IcelandDwc3.cpp holds it); DP_COM powered, the DP
 *              reset overridden, port select by GPIO 60, mode DP (USB3 kept as found), DP out of reset; then
 *              qmp_v4_dp_aux_init: PD_CTL 0x67, BIAS_EN 0x17, AUX_CFG0-9, AUX interrupt mask (qmp-combo.c:3349-3392,
 *              3795-3821, 4138-4269; piano displayport.md 2 the same values).
 *   0x08 SBU   the WCD9395 USB-SS switch (I2C3 0x0e) sends the SBU pins to the DP AUX pair by the plug's orientation, the
 *              DP part of Linux's wcd939x_usbss_set (wcd939x-usbss.c:494-531: 0x81 leakage coefficient 5, 0x80 OVP CM bits,
 *              0x404 AUXP/AUXM select, 0x403 AUX switch enables; 35 us off before a change, 15 us after). Over a NEW GENI
 *              I2C path on QUP wrapper 1 SE3 (0xa8c000): sheng's GeniI2c (UniXNU-sheng c8f92b2 package/GeniI2c.c,
 *              BSD-2-Clause-Patent; sheng first) re-written in C here, polled; its rule kept: the engine must already run
 *              the I2C firmware with its clock and SCL timing. Wrapper-1 / SE3 clock votes set where found off.
 *   0x10 AUX   the DP controller's AUX: PHY reset pulse, controller reset, AUX enabled (msm dp_ctrl.c:251-270, 2027-2033,
 *              dp_aux.c:89-100); DPCD 0x000-0x00f (receiver caps) and 0x200-0x205 (sink count, IRQ vector, lane status) by
 *              native AUX reads, logged. Polled: no DP interrupt mask is written (MDSS hwirq 12 would reach CH2's vblank
 *              handler, whose unknown-summary rule masks the panel's line).
 *   0x20 EDID  EDID over I2C-over-AUX (0x50; 0x30 segment pointer for blocks 2-3): the base block and up to 3 extensions,
 *              16-byte reads, each with its offset written first. Logged decoded; the base block in hex with the serial
 *              number (bytes 12-15) and the 0xff / 0xfe descriptors redacted; extensions by tag only.
 *   0x80 I2CSET (with 0x08) when SE3's pins are not on qup1_se3 or its clock / SCL counters are not set, set them as
 *              Linux does for 100 kHz on 19.2 MHz (i2c-qcom-geni.c:191-196, 253-267; pinctrl-kaanapali.c:1548-1549):
 *              CLK_SEL, M_CLK_CFG 0x71, SCL_COUNTERS 10/12/26; the pins' function 1. Restored at the undo.
 *   Every write is read back where the register reads back and undone to the value found. Never written: PD / charger
 *   (no GLINK battery-manager message comes from here), the link / stream blocks, lanes, DPU, any interrupt mask.
 *
 * Linux facts (linux a2e1ea44d3c3, GPL-2.0: facts only, by object): kaanapali.dtsi:1514-1545 (i2c3 a8c000, wrap1 s3),
 * 1308-1316 (qupv3_1), 4804-4842 (mdss_dp0: ahb 9ad2000, aux 9ad2200, link 9ad3000, p0 9ad4000), 5596-5602 (gpio44/45
 * qup1_se3); kaanapali-oneplus-iceland.dts:1301-1330 (wcd9395 0x0e); gcc-kaanapali.c:647-654, 2042-2149, 2636-2660;
 * dispcc-kaanapali.c:410-446, 818-826, 945-954, 1053-1134, 1557-1566, 1755-1765; catalog/dpu_13_0_kaanapali.h (CTL 0x1f000
 * +0x1000, LM 0x103000 +0x8000, MERGE_3D 0x163000 +0x1000, INTF_0 0x18d000, INTF_3 0x190000, MDP-relative);
 * dpu_hw_ctl.c:25-47, dpu_hw_lm.c:15-16, dpu_hw_merge3d.c:16-17, dpu_hw_intf.c:17-75; dp_reg.h:13-121, 395-397;
 * dp_aux.c:64-241, 449-500; dp_ctrl.c:36-58, 272-285; phy-qcom-qmp-dp-phy.h:46-60, -dp-phy-v4.h:10, -qserdes-com-v8.h:51,
 * -dp-com-v3.h:10-16, qmp-combo.c:63-82; wcd939x-usbss.c:59-116, 203-221 (8-bit registers, page register 0).
 *
 * DP6 (01 Dec 2026): the SBU step over SE-DMA. Tablet run dp4s2 found I2C3's engine with I2C firmware (fw 0x301) and
 * if_disable bit 0 (FIFO_IF_DISABLE, geni-se.h:179): the FIFO registers are off, the engine moves bytes by its own DMA only;
 * DP4's gate refused that. Now:
 *   - FIFO_IF_DISABLE selects the SE-DMA path (elden EldenI2c5Dma.c:230-289, BSD-2-Clause-Patent: the mode by IF_DISABLE);
 *     without it DP4's FIFO path (sheng GeniI2c) as before. In DMA mode the FIFO block (0x700-0x8ff) is never accessed, nor
 *     0x2004 / 0x2008 (sheng TouchProbe.cpp:598-599: 0x2008 aborts on access).
 *   - the engine (dma_open): GSI_EVENT_EN 0xe18 0, SE_IRQ_EN 0xe1c 0 (polled), DMA_MODE_EN 0x258 1 -- each written only when
 *     found otherwise --, M_IRQ_EN with CMD_DONE, cancel, abort and the error bits, TX/RX packing 8 bits a byte, the DMA IRQ
 *     enables DONE | EOT | AHB_ERR (elden :248-289; Linux facts qcom-geni-se.c:345-353, 408-429, 805-817, 856-869). Every
 *     register saved first and put back in reverse order by dma_close; the DMA lengths and M_CMD0 (they start transfers)
 *     are never "restored".
 *   - one transfer (dma_xfer, elden :417-538 polled; Linux i2c-qcom-geni.c:525-600 order): TRANS_LEN, M_CMD0 = op << 27 |
 *     0x0e << 9 | stop-stretch, the DMA pointer, ATTR (EOT_BUF for TX, 0 for RX), LEN last (starts it); done when the DMA
 *     says DONE / EOT -- or its LEN_IN reached the length: with SE_IRQ_EN 0 the status bits may stay hidden (sheng
 *     TouchProbe.cpp:597, while Linux runs SE-DMA with SE_IRQ_EN all ones, qcom-geni-se.c:352; elden polls with 0), so
 *     SE_IRQ_EN is not raised and the transfers done without a status bit are counted -- and the command is done
 *     (CMD_DONE or GENI_STATUS idle); at most 20 ms. A NACK shows only as a status bit: writes are read back. Error / timeout:
 *     cancel, then abort (Linux geni-se.h:200-201 bit values, as DP4; elden's two are swapped), the DMA FSM reset
 *     (0xc58 / 0xd58, RESET_DONE: elden :90-107, i2c-qcom-geni.c:475-497).
 *   - the buffer: one physically contiguous page (kmem_alloc_contig, as IcelandAdspProbe.cpp:1889), cached, with dc civac
 *     before and after each transfer (sheng TouchProbe.cpp:557-570: the QUP's view made coherent by cache maintenance).
 *   - the apps SMMU route for the QUP's stream 0xa3 (kaanapali.dtsi:1317, qupv3_1 iommus; gpi_dma1 is 0xb6, :1304):
 *     sheng's bypass model (SmmuBypass.h:1-7, 27-82: S2CR TYPE=TRANSLATE to a bank whose translation is off, S2CR before
 *     SMR, banks shared by bypass streams), with the bank the UFS already uses for physical-address DMA (its SMR for 0x60,
 *     IcelandUfs:3993; never written). An SMR already routing 0xa3 to a translation-off bank or bypassing it:
 *     used, nothing written. One faulting it: its S2CR pointed at the UFS's bank. None: the HIGHEST invalid SMR (the other
 *     pickers take the lowest), S2CR then SMR, both read back (the hypervisor vets SMRs: iceland_usbh_smmu.h:24-26).
 *     Held only while I2C traffic runs (open .. close); undone SMR first, then S2CR, read back; the UFS's SMR / S2CR /
 *     bank SCTLR compared before and after; the bank's FSR / FAR said when it changed.
 *   - the WCD9395 (wcd939x-usbss.c:203-213: register 0 is the page selector of 256-register windows): the page is read
 *     first and put back at every close; the DP order as Linux's wcd939x_usbss_set (:494-531), as DP4.
 * icedp_i2ctest=1|2 (unattended-safe, nothing plugged): once, icedp_i2ctest_at=S s after the start (default 90, 20..3600),
 *   with no clock vote, pin or clock-divider write (refused when the engine is not ready as found): the SMMU route, the
 *   engine opened, the WCD9395's page selector read and (1) only the registers of the page found, all READS; (2) also pages
 *   0 and 4 (080 081 403 404 405 413 415 419), the selector put back. Then everything closed and compared with the values
 *   found. Linux's probe reads no chip ID (wcd939x-usbss.c:641-713): 403 bit 7 (DEVICE_ENABLE) and 419 are the status.
 *
 * DP7 (01 Dec 2026): S2's aux step in Linux's order. Tablet run dp6s2 (3 plugs, both orientations): clk, phy and sbu OK,
 * then "dpcd 0x000 read FAILED (intr 80000000 aux_status 00000000 phy_int 00000000)": 0x80000000 is OUR code for "no
 * INTR_STATUS bit at all in 250 ms" (aux_xfer below), not a hardware bit -- no DONE, no TIMEOUT (bit 9), no NACK: the AUX
 * engine never finished nor timed out. DP6's order was: phy step (DP_COM + qmp_v4_dp_aux_init: PD_CTL 0x67, BIAS, AUX_CFG,
 * PHY AUX mask) .. sbu .. aux step (controller PHY_CTRL reset pulse 0x5, SW_RESET, AUX enable). Linux pulses PHY_CTRL
 * BEFORE phy_init (dp_ctrl.c:2027-2044 msm_dp_ctrl_phy_reset, then phy_init = qmp_combo_com_init + cfg->dp_aux_init,
 * qmp-combo.c:4339-4357): with DP_COM's reset override released (RESET_OVRD bits 0-1 cleared, qmp-combo.c:4225-4240) the
 * DP PHY's reset is the controller's, so DP6's late pulse most likely put the DP PHY (PD_CTL / AUX_CFG / AUX mask) back to
 * its reset values (found at boot: pd_ctl 0x78 = AUX powered down) right before the transaction. Now:
 *   - s2_aux: SW_RESET pulse and AUX enable (msm_dp_display_host_init order, dp_display.c:465-468; dp_ctrl.c:251-270;
 *     dp_aux.c:89-100: TIMEOUT_COUNT / AUX_LIMITS 0xffff), THEN the PHY_CTRL pulse, THEN qmp_v4_dp_aux_init again, every
 *     word read back (the values s2_phy saved stay the undo's). The v4 values are kaanapali's own in Linux
 *     (kaanapali_usb3dpphy_cfg qmp-combo.c:3349-3392 takes qmp_v4_dp_aux_init :3795-3821: BIAS 0x17, AUX_CFG2 0xa4; only
 *     glymur takes qmp_v8_dp_aux_init :3823-3849: 0x1c / 0x06) and SM8750's stock DT's (elden EldenDpPhy.c:111-115,
 *     BSD-2-Clause-Patent); offsets qmp_combo_offsets_v8 (:2735-2750: DP_SERDES 0x3000, DP_PHY 0x3c00) as before.
 *   - "aux census" lines (loads only) at the step's start, after the PHY_CTRL pulse, before the first transaction and after
 *     a failure: GCC / DISPCC / QMP clocks and BCRs, the controller's SW_RESET / PHY_CTRL / CLK_CTRL / CLK_ACTIVE /
 *     INTR_STATUS 1-4, the AUX block (HPD, REFTIMER, AUX_CTRL, TRANS_CTRL, TIMEOUT, LIMITS, AUX_STATUS, PHY_AUX_INT), DP_COM
 *     and DP_PHY (CFG, PD_CTL, MODE, AUX_CFG0-9, AUX mask, AUX status v4 0xd8 / v6-v8 0xe0, STATUS 0xe4 / v8 0x114), BIAS,
 *     CMN / C_READY: one run tells what is missing even if this fix misses.
 *   - completion still polled from INTR_STATUS with NO interrupt enable written (MDSS hwirq 12, see 0x10 above); its acks now
 *     keep the enable bits as found (elden EldenDpAux.c:28-34; Linux writes its own enables, dp_ctrl.c:272-285). A transfer
 *     with no status bit is told apart: TRANS_CTRL / AUX_STATUS / PHY_AUX_INT at the end, then the AUX FIFO read back once
 *     (Linux's rx order, dp_aux.c:209-241): our request still in it = nothing came back; anything else = a reply whose status
 *     bit did not latch without its enable. Then one AUX_CTRL reset pulse (msm_dp_aux_reset, dp_aux.c:75-87) and one more try;
 *     if still nothing, last resort: the controller's HPD block on (msm_dp_aux_hpd_enable, dp_aux.c:596-609: REFTIMER bit 16,
 *     HPD_CTRL 1; no HPD interrupt mask), its state watched 500 ms and logged, one more try (dp6s2 read hpd_int_status 0 with
 *     the PAN at HPD 1; Linux's USB-C path leaves that block off -- dp_display.c:1581-1597 -- so this is a probe, not the fix).
 *   - undo: AUX off, TIMEOUT / LIMITS / AUX_CTRL as found, SW_RESET / PHY_CTRL put back where found otherwise; the interrupt
 *     enables compared with the found ones (never written). PD / charger, lanes, link training, DPU: never.
 *
 * DP8 (01 Dec 2026): the AUX_ERROR. Tablet run dp7s2 (2 plugs, normal + reverse): DP7's order worked (the PHY_CTRL pulse
 * reset the DP PHY, the AUX setup after it read back 0 differences), then "dpcd 0x000 read FAILED (intr 08000000: AUX_ERROR
 * (PHY))" after ONE transfer each plug; the PHY's own AUX_INTERRUPT_STATUS (0xe0) read 00 before the transfer and 01
 * (PHY_AUX_STOP_ERR, -dp-phy.h:56) after it; the controller's 0xbc copy stayed 0. DP7's aux_try retried TIMEOUT / DEFER /
 * no-status but not AUX_ERROR, so the first transfer of a fresh plug was the only one. Linux never gives up there: msm's
 * isr maps AUX_ERROR to DP_AUX_ERR_PHY and clears (dp_aux.c:474-476, 64-70), the transfer returns a NACK reply
 * (dp_aux.c:428-433), drm_dp_dpcd_access turns it into -EIO and tries again, 32 times, 500 us apart (drm_dp_helper.c:562,
 * 620-645); and every drm_dp_dpcd_read starts with a throw-away 1-byte read of DPCD 0x102 (drm_dp_dpcd_probe, :667-678,
 * 748-757). kaanapali takes no calibrate_dp_phy (qmp-combo.c:3349-3392; only the v3 cfgs, :2863 / 2908 / 3110), so Linux
 * never moves AUX_CFG1 on this SoC. Our DP_COM / DP_PHY / BIAS after the step equal com_init + qmp_v4_dp_aux_init's
 * (qmp-combo.c:4196-4267, 3795-3821) except RESET_OVRD bits 4-5 (Linux leaves SW_USB4PHY_RESET | _MUX set in USB3DP mode,
 * :4199-4202 / 4229-4231; ours 0) and the USB3 PCS POWER_DOWN_CONTROL (:4266, not read before). Sheng has no DP work.
 * Now, in s2_aux, one plug tries up to three variants, each only when the one before it ended in an error other than
 * "no status" (DP7's no-status ladder is kept as it was):
 *   v1 Linux's policy: the 0x102 probe read, then 0x000-0x00f, each up to 32 transfers, 500 us after an error (none after a
 *      TIMEOUT, as drm); Linux's clear before every GO (dp_aux.c:169-170) as DP7. Per transfer: the time to the status bit
 *      (10 us steps), the PHY's AUX_INTERRUPT_STATUS before and after the controller-side clear: the first 8 logged.
 *   v2 the PHY side: the DP PHY's own AUX_INTERRUPT_CLEAR (0x58, the v4 layout -dp-phy-v4.h:11; kaanapali keeps its mask at
 *      0x54, so 0x58 is taken to be the clear: an assumption, read first and put back) pulsed 1f / 9f / 0 before every GO,
 *      and AUX_CFG1 0x23 then 0x1d (qmp_v3_calibrate_dp_phy's list, qmp-combo.c:3781-3793: NOT kaanapali's in Linux), 8
 *      transfers each; AUX_CFG1 back to 0x13 when neither works.
 *   v3 the WCD9395's analog set-up Linux's probe and set leave and DP6's sbu never wrote (wcd939x-usbss.c:669-691, 307-317;
 *      MG2_MISC at 0x2b, a2e1ea44 commit 3590be83): DP_DN_MISC1 0x20 |= 09, MG1_BIAS 0x25 |= 08, MG1_MISC 0x27 |= 20,
 *      MG2_BIAS 0x29 |= 08, MG2_MISC 0x2b |= 20, CPLDO_CTL2 0xa1 |= ff -- read first, only differing bits written, read
 *      back, put back (reverse order) at the start of the aux undo; then v1's policy again (16 transfers each, v2's clear).
 *   - after a success the later reads (0x200 status, EDID) also retry AUX_ERROR (4 tries as DP7's aux_try).
 *   - the census gains a fifth line (loads only): the PHY's AUX clear / status words in full, DP_PHY STATUS, the DP serdes
 *     RESETSM / CMN / C_READY, the USB3 serdes CMN / C_READY / BIAS, the USB3 PCS SW_RESET / STATUS1 / POWER_DOWN / START
 *     (usbcon.c reads the same words), DP_COM TYPEC_PWRDN_CTRL and GCC's USB3 PIPE branch (gcc-kaanapali.c:3082-3083).
 *
 * DP9 (01 Dec 2026): stage S3, icedp_s3=<bits> (OWNER PRESENT; off by default; needs icedp's clk..edid steps): after S2's
 *   EDID step on a plug, the link, the mode and the DP controller's own test-pattern generator -- no DPU (lane DP10's).
 *   0x1 on; 0x8 at half the hold one mode change (the next best fitting mode: re-timed, or re-trained if the rate must
 *   change). icedp_s3_hold=S (default 60, 10..600): the picture time, then everything undone (s2_down); HPD 0 / unplug /
 *   another SVID undo at once (no DPCD write then). One plug held is not re-run until an unplug.
 *   - the sink: the branch device (DPCD 080-08f downstream port caps: type, max TMDS clock as drm_dp_downstream_max_tmds_
 *     clock reads it; 500-50b OUI / id / revisions), the sink count polled until steady (<= 3 s), the EDID read again and
 *     compared (a DP-to-HDMI converter may give its own placeholder EDID until its HDMI sink is up).
 *   - the modes (bsd/dev/iceland_dp_modes.h, for DP10 / IOMFB): every detailed timing, standard and established
 *     timing (built-in DMT timings), the 0xfa / 0xfd / 0xfc descriptors, the CTA-861 SVDs (built-in VIC timings) and detailed
 *     timings; each checked against the link (pixel clock x 24 bpp <= rate x lanes x 8 x 0.994), the TMDS clock and the
 *     range limits, logged "fits / no: link tmds range timing"; picked: the preferred if it fits, else the largest at 59-61
 *     Hz, else the largest; trained at the lowest rate that carries it, re-picked on the link as trained.
 *   - the PHY (kaanapali_usb3dpphy_cfg, qmp-combo.c:3349-3392): qmp_combo_dp_power_on (:4389-4414): qmp_v6_n4_dp_serdes_tbl
 *     + qmp_v6_dp_serdes_tbl_rbr / _hbr / _hbr2, qmp_v6_dp_tx_tbl on both tx blocks (0x3400 / 0x3800), qmp_v4_configure_dp_tx,
 *     qmp_v4_configure_dp_phy (v456: CFG_1, configure_dp_mode PD_CTL / MODE by orientation, LANE_CTL, VCO_DIV, the CFG
 *     sequence, RESETSM, the C_READY / CMN / DP_PHY_STATUS polls at the v8-layout words; the lanes' bias / driver enables).
 *     As Linux, a status that never comes is logged and the training decides.
 *   - the clocks (dispcc-kaanapali.c): link RCG 0x81fc on the PHY's link clock (parent 1), divider 1; link 0x805c and
 *     link_intf 0x8064 branches (LINK_DIV read only); pixel0 RCG 0x8218 on the PHY's vco_div clock (parent 2) with M/N/D
 *     for the mode (clk_rcg2_dp_set_rate), branch 0x806c. Each read back.
 *   - the link (msm dp_ctrl.c msm_dp_ctrl_on_link :2421-2556, link_train_1 / _2 :1495-1675, dp_link.c adjust :1109-1173):
 *     mainlink reset + enable, CONFIGURATION_CTRL, lane map 0xe4; DPCD 101 / 100 / 107-108 (/ 10a), TPS1 with the
 *     swing / pre-emphasis the sink asks for (DPCD 103..), then TPS4 / TPS3 / TPS2; up to 4 tries with Linux's fallback (the
 *     rate down; half the lanes when some recovered); each lane status 202-207 logged. Polled: no interrupt mask written.
 *   - the stream (msm_dp_ctrl_on_stream :2670-2722, config_msa :2566-2632, dp_panel.c timing_cfg / tpg_enable :487-562,
 *     726-801): MISC0, the MSA timing, MVID / NVID from the pixel RCG's M/N, the TU (elden EldenDpLink.c's integer form,
 *     BSD-2-Clause-Patent, equal to Linux's where Linux does not moderate the boundary; Linux's own numbers for the 71
 *     built-in cases where it does), the p0 timing generator + TPG (0x100, the checkered rectangles, BIST, the timing engine),
 *     SEND_VIDEO; READY_FOR_VIDEO and MAINLINK_READY polled.
 *   - every S3 register write goes through one journal (first value saved, written, read back, logged by group with the
 *     group's line first); the undo: TPG off, PUSH_IDLE, the sink's DPCD words as found, mainlink off, the controller reset,
 *     the link / p0 words, the RCGs back (while their sources run) and the branches off, the PHY powered down (PD_CTL 0x02)
 *     and every word as found, PD_CTL last; "s3: undone: N words put back, M read back otherwise".
 *   Never: PD / charger, the DPU, GIC or DP interrupt masks.
 *
 * DP11 (01 Dec 2026): S3 joined to DP10's DPU half (iceland_dp_link.h; the bodies at this file's end).
 *   - the mode change fixed (dp9s2): pan_gone's queue start (tail + in_pan), a re-train in place (s3_reinit, no undo), a
 *     transient HPD low during / within 3 s of S3's own link change debounced (pan_transient: 1.5 s for an HPD high behind
 *     it, the sink count over AUX).
 *   - the pick: a PLACEHOLDER EDID (a converter's own) prefers the CTA 1920x1080 at 59-61 Hz over its DTD (mkey); every
 *     mode wider than one DPU layer mixer (iceland_dpout_max_width) is "no: dpu".
 *   - icedp_out=<bits> (DP10's word): no S3 hold time and no 0x8 test; the link held while the sink is plugged (S2's hold
 *     too); published to the DPU at link up (lk_publish), down at every undo and around a mode change (s3_release waits for
 *     the DPU's stream off, Linux's order); the TPG only until the DPU's stream on; a held plug with no S3 link re-plugs on
 *     the next HPD high (every plug brings the link up); icedp_tries default 8.
 *
 * MERGE (kit2-all, 01 Dec 2026): the faster link, two S3 words (absent: S3 exactly as DP11): icedp_rate=1620|2700|5400 caps
 *   the link's top rate below the sink's; icedp_rate_try=hbr2|hbr|rbr trains first at that rate when the sink and the cap
 *   allow, with s3_link's fallback kept (dp_rate_word, s3_up, s3_go).
 *
 * DPA1 (kit2-dpa1, 01 Dec 2026): DisplayPort audio, first step (runs/dpa1/PLAN.md). One word, icedpa=<bits>, absent by
 *   default: absent, nothing below runs, maps, reads, writes or logs (one PE_parse_boot_argn in iceland_dp_init).
 *   Sheng has no DP / HDMI audio in any branch or PR (survey runs/dpa1/REPORT.md); piano's displayport.md says DP audio is
 *   not planned; the facts are Linux's (a2e1ea44d3c3, GPL-2.0: facts only): msm dp_audio.c, dp_reg.h:190, 227-270.
 *   0x01 CAPS   read only, no MMIO: after every EDID read (S2's and S3's re-read) the CTA-861 extensions' audio side, as
 *               CTA-861 states it: byte 3 bit 6 (basic audio), the Audio Data Block's short audio descriptors (format,
 *               channels, rates, LPCM sizes / max bit rate), the Speaker Allocation block, the HDMI VSDB (OUI 000c03); the
 *               CTA block in hex (it carries no serial number). The verdict: LPCM 2 ch 48 kHz 16 bit offered or not (what
 *               a macOS output would play). On QEMU (icedp is "not here") the parser runs once on a built-in sample block.
 *   0x02 PEEK   loads only, with S3's stream on and the link / pixel0 branches on: the link block's audio words
 *               (0x044, 0x080-0x098, 0x200-0x214, 0x228-0x24c, 0x278-0x2b0), before and after 0x04.
 *   0x04 SDP    (needs icedp_s3 and the sink's basic-audio bit, or 0x10) icedpa_at=S s (default 20, 5..600) after S3's
 *               link up -- with icedp_out after the DPU's stream on -- msm_dp_audio_prepare's order without the engine:
 *               SDP_CFG |= timestamp, stream, copy management, ISRC (only when ISRC_1's HB3 reads 0), infoframe SDPs;
 *               SDP_CFG2 &= ~(IFRM_REGSRC | STREAM_HB3_REGSRC); the five SDP headers for 2 channels (header bytes with their
 *               parity: constants made by runs/dpa1/scripts/x04-parity.py); AUDIO_ACR_CTRL for the trained rate;
 *               MAINLINK_LEVELS' safe-to-exit level for the lane count. Every word through S3's journal (first value
 *               saved, written, read back, logged), so S3's undo puts it back.
 *   0x08 ENGINE (implies 0x04) AUDIO_CFG bit 0 (the audio engine) on for icedpa_hold=S s (default 60, 10..600), a status
 *               line every 10 s, then off and every audio word put back (the journal, newest first). No sample source
 *               is connected (no LPASS DISPLAY_PORT_RX graph yet): what the sink receives is the test's question.
 *   0x10 FORCE  0x04 / 0x08 even when the sink's EDID has no basic-audio bit.
 *   Once a plug; a mode change, the DPU's let-go, HPD low or S3's undo turn the engine off first (Linux's order: audio
 *   shutdown before the link goes, dp_display.c:908-921). New write kinds (all plain 32-bit stores in the DP link block
 *   0x9ad3000 that S3 already writes, read back): 0x044 0x200 0x210 0x228 0x22c 0x230 0x234 0x240 0x244 0x278 0x27c 0x290
 *   0x294 0x2a8 0x2ac. Never: LPASS, the ADSP, LLCC, PD / charger, the DPU, any interrupt mask.
 *
 * DPA2 (kit2-dpa2, 02 Dec 2026): the first sound on the TV (runs/dpa2). icedpa bit 0x20 TONE (implies 0x08): once the
 *   engine is on, the ADSP's sound service (IcelandAdspProbe.cpp, dpt_*) is asked for a kernel test tone through the
 *   DISPLAY_PORT_RX_0 path: icedpa_tone=S s (default 20, 2..120, at most icedpa_hold - 5), 440 Hz 1 s on / 1 s off,
 *   48 kHz 2 ch 16 bit, -20 dBFS. Two words cross between the files: iceland_dpt_go (here: the seconds wanted, 0 =
 *   stop now) and iceland_dpt_state (there: 0 idle, 1 opening, 2 playing, 3 closing, 4 closed, 5 failed). dpa_off
 *   (every engine off: the hold's end, HPD low, a mode change, the DPU's let-go, S3's undo) asks the stop first and waits up
 *   to 3 s for the graphs' close BEFORE the engine goes off and before the link changes (Linux's order: the audio stream
 *   ends before msm_dp_audio_shutdown). No new MMIO here; the ADSP side sends APM messages only (no PRM, never an ADSP stop).
 *
 * DPA3 (kit2-dpa3, 02 Dec 2026): macOS's own DisplayPort audio device (runs/dpa3). icedpa bit 0x40 DEVICE (implies 0x08;
 *   0x20's tone is off with it). The engine stays on while the link is up (no icedpa_hold; icedpa_at defaults to 8 s with
 *   0x40). Once it is on and the sink's CTA block offers 2-channel LPCM (DPA1's caps; FORCE never publishes), this file asks
 *   IcelandAudioDevice.cpp for a second output device -- iceland_dpa_dev_want = the plug number, the name in
 *   iceland_dpa_dev_name (the EDID's monitor name when it looks real, else "DisplayPort") -- and allows the ADSP's DP
 *   graphs (iceland_dpt_go = 1: the sound service opens them only while macOS plays to that device, closes them when
 *   it is idle). dpa_off keeps DPA2's order and adds the device: (1) the DP stream stopped and its graphs closed
 *   (dpt_stop, up to 3 s), (2) the device unpublished (want 0; up to 2 s for iceland_dpa_dev_has 0: its IO stopped,
 *   then the IOKit object terminated, so the audio server falls back to the speakers), (3) the engine off and the words put
 *   back, (4) the link changes. A DPU stream off / mode change inside one plug arms the device again once the stream is back.
 *   No new MMIO; no PRM message, never an ADSP stop.
 */
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <sys/param.h>
#include <sys/systm.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/kalloc.h>
#include <pexpert/pexpert.h>
#include <machine/machine_routines.h>
#include <mach/vm_param.h>
#include <vm/memory_types.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>
#include <sys/errno.h>
#include <kern/locks.h>
#include "iceland_dp_modes.h"
#include "iceland_dp_link.h"            /* DP11: the link contract with DP10's DPU half (one header) */

extern vm_offset_t ml_io_map_unmappable(vm_offset_t, vm_size_t, unsigned int);
extern uint64_t kvtophys(vm_offset_t va);
extern void IOSleep(unsigned int milliseconds);
extern void iceland_power_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static const uint32_t psci_smp_hvc = 0;
extern int iceland_usbh_ss_held(void) __attribute__((weak_import));
extern void iceland_usb_release_qmp_for_dp(void) __attribute__((weak_import));
__attribute__((weak)) void iceland_ipcc_dsp_kick(void) {}
extern int iceland_wcd939x_dp_open(uint8_t *outSavedPage);
extern int iceland_wcd939x_dp_rd(uint16_t reg, uint8_t *out);
extern int iceland_wcd939x_dp_wr(uint16_t reg, uint8_t val);
extern void iceland_wcd939x_dp_close(void);

void iceland_dp_init(void);
void iceland_dp_pan(const uint8_t *p, uint32_t n);
extern volatile uint32_t iceland_dp_pan_on;
extern volatile uint32_t iceland_dp_phy;
volatile uint32_t iceland_dp_pan_on;            /* icedp 0x01: read by IcelandBatteryProbe.cpp */
volatile uint32_t iceland_dp_phy;               /* 1 while S2 holds the QMP PHY: IcelandDwc3.cpp refuses */
/* DPA2: the DP tone's two words (above); read / written by IcelandAdspProbe.cpp's sound service */
extern volatile uint32_t iceland_dpt_go, iceland_dpt_state;
volatile uint32_t iceland_dpt_go, iceland_dpt_state;
/* DPA3: the macOS DisplayPort device's words, read by iokit/Native/IcelandAudio/IcelandAudioDevice.cpp (its DP worker):
 * want = the plug to publish for (0: none), has = the plug it has published (0: none), the name (NUL-terminated) */
extern volatile uint32_t iceland_dpa_dev_want, iceland_dpa_dev_has;
volatile uint32_t iceland_dpa_dev_want, iceland_dpa_dev_has;
extern char iceland_dpa_dev_name[16];
char iceland_dpa_dev_name[16];

#define say(...) ((void)0)
#define say_q(...) ((void)0)

#define DP_PAN          0x01u
#define DP_CLK          0x02u
#define DP_PHY          0x04u
#define DP_SBU          0x08u
#define DP_AUX          0x10u
#define DP_EDID         0x20u
#define DP_I2CSET       0x80u

/* addresses (header) */
#define GCC_DISP_AHB    0x00127004ull
#define DISPCC          0x09ba2000ull
#define CC_GDSC         0x9000u
#define CC_MDP          0x8010u
#define CC_AUX          0x8074u
#define CC_LINK         0x805cu
#define CC_LINK_INTF    0x8064u
#define CC_PIXEL0       0x806cu
#define CC_AHB          0x80c4u
#define CC_AUX_RCG      0x8248u
#define CC_LINK_RCG     0x81fcu
#define CC_LINK_DIV     0x8214u
#define CC_PIXEL0_RCG   0x8218u
#define DP_AHB_PA       0x09ad2000ull           /* + aux at 0x200 */
#define DP_LINK_PA      0x09ad3000ull
#define DP_P0_PA        0x09ad4000ull
#define MDSS_PA         0x09800000ull
#define MDSS_SIZE       0x1c9000u
#define QMP_PA          0x088e8000ull
#define GCC50_PA        0x00150000ull           /* USB3_PHY_GDSC 0x18, CFG 0x1c, BCRs phy 0x00 / common 0x08 */
#define GCCUSB_PA       0x00139000ull           /* aux 0x68, com_aux 0x6c */
#define TCSR_PA         0x01fd5000ull           /* USB3 clkref 0x4c */
#define TLMM_PA(g)      (0x0f100000ull + 0x1000ull * (g))
#define GCC52_PA        0x00152000ull           /* the branch vote 0x52008 */
#define GCC23_PA        0x00123000ull           /* wrap1 m_axi 0x140, s_ahb 0x144, core 0x148, core2x 0x15c */
#define GCC18_PA        0x00118000ull           /* s3 0x290, s3 RCG 0x2a0 */
#define SE3_PA          0x00a8c000ull
#define WCD_ADDR        0x0eu
#define VOTE_BITS       (1u << 18 | 1u << 19 | 1u << 20 | 1u << 21 | 1u << 25)
#define SMMU_PA         0x15000000ull           /* apps_smmu (DP6) */
#define QUP1_SID        0xa3u                   /* qupv3_1 iommus (kaanapali.dtsi:1317) */
#define UFS_SID         0x60u                   /* ufs_mem_hc iommus: the bank we share */

/* DP controller (dp_reg.h) */
#define A_SW_RESET      0x010u
#define A_PHY_CTRL      0x014u
#define A_INTR          0x020u
#define X_AUX           0x200u
#define X_HPD_STATUS    (X_AUX + 0x004u)
#define X_AUX_CTRL      (X_AUX + 0x030u)
#define X_AUX_DATA      (X_AUX + 0x034u)
#define X_AUX_TRANS     (X_AUX + 0x038u)
#define X_AUX_TIMEOUT   (X_AUX + 0x03cu)
#define X_AUX_LIMITS    (X_AUX + 0x040u)
#define X_AUX_STATUS    (X_AUX + 0x044u)
#define X_PHY_INT_CLEAR (X_AUX + 0x04cu)
#define X_PHY_INT_STAT  (X_AUX + 0x0bcu)
#define I_DONE          (1u << 3)
#define I_STATUS1       (1u << 3 | 1u << 6 | 1u << 9 | 1u << 12 | 1u << 15 | 1u << 18 | 1u << 21 | 1u << 24 | 1u << 27)
#define I_ENABLES       (I_STATUS1 << 2)        /* dp_ctrl.c:37-49: the enables, never written here (DP7) */
#define I_NONE          (1u << 31)              /* ours: no status bit in 250 ms */
#define A_CLK_CTRL      0x018u                  /* DP7: the aux census (dp_reg.h) */
#define A_CLK_ACTIVE    0x01cu
#define A_INTR2         0x024u
#define A_INTR3         0x028u
#define A_INTR4         0x02cu
#define A_MASK4         0x030u
#define X_HPD_MASK      (X_AUX + 0x00cu)
#define X_REFTIMER      (X_AUX + 0x018u)
#define AUX_CTRL_RESET  0x2u                    /* dp_reg.h:98 */

/* QMP (dp-com-v3.h, dp-phy.h) */
#define QC_MODE         0x00u
#define QC_SWRST        0x04u
#define QC_PWRDN        0x08u
#define QC_SWI          0x0cu
#define QC_TYPEC        0x10u
#define QC_RSTOVRD      0x1cu
#define QD_SERDES       0x3000u
#define QD_PHY          0x3c00u
#define QD_BIAS         (QD_SERDES + 0x0dcu)
#define QD_PD_CTL       (QD_PHY + 0x18u)
#define QD_MODE         (QD_PHY + 0x1cu)
#define QD_AUX_CFG0     (QD_PHY + 0x20u)
#define QD_AUX_INTMASK  (QD_PHY + 0x54u)
#define QD_STATUS       (QD_PHY + 0xe4u)
#define QD_CFG          (QD_PHY + 0x10u)        /* DP7: the aux census */
#define QD_CFG1         (QD_PHY + 0x14u)
#define QD_AUX_INT4     (QD_PHY + 0xd8u)        /* AUX_INTERRUPT_STATUS, v4 */
#define QD_AUX_INT6     (QD_PHY + 0xe0u)        /* AUX_INTERRUPT_STATUS, v6 / v8 */
#define QD_STATUS8      (QD_PHY + 0x114u)       /* DP_PHY_STATUS, v8 header */
#define QD_CMN_STATUS   (QD_SERDES + 0x2c8u)
#define QD_C_READY      (QD_SERDES + 0x2f0u)
#define QD_AUX_INTCLR   (QD_PHY + 0x58u)        /* DP8: AUX_INTERRUPT_CLEAR (v4 layout, -dp-phy-v4.h:11; assumed for v8) */
#define QD_RESETSM      (QD_SERDES + 0x118u)    /* QSERDES_V8_COM_RESETSM_CNTRL (-qserdes-com-v8.h:57) */
#define QU_SERDES       0x1000u                 /* USB3 serdes, PCS (qmp_combo_offsets_v8, qmp-combo.c:2741-2743) */
#define QU_PCS          0x1e00u
#define QC_TYPEC_PWRDN  0x14u                   /* -dp-com-v3.h:15 */
#define I_AUXERR        (1u << 27)
#define V_LOG           8u                      /* DP8: transfers logged per ladder */
#define S3_PHY          0x01u                   /* DP9: S3's steps done */
#define S3_LCLK         0x02u
#define S3_LINK         0x04u
#define S3_SINK         0x08u
#define S3_PCLK         0x10u
#define S3_STREAM       0x20u
#define J_MAX           160u                    /* DP9: S3's write journal */

#define PAN_SLOTS       8u
#define BRANCH_ON(v)    (!((v) >> 31))

static struct dp4 {
	uint32_t census, bits, census_at, hold_s, tries;
	vm_offset_t gcc27, cc, mdss, dp, dpl, dpp0, qmp, g50, gusb, tcsr, t44, t45, t60, g52, g23, g18, se;
	uint32_t loads;
	/* the PAN copies: one producer (the battery thread), one consumer (this thread) */
	volatile uint32_t head, tail, lost, seen;
	uint32_t len[PAN_SLOTS];
	uint8_t msg[PAN_SLOTS][32];
	/* S2 */
	bool up, census_plug;
	uint32_t done, plugs, rev, pin, mux;
	uint64_t up_ms;
	/* as found, for the undo */
	uint32_t f_aux_cbcr, f_aux_cfg, f_g50_gdsc, f_dpcom[6], f_pd, f_bias, f_auxcfg[10], f_auxmask;
	uint32_t f_vote, f_t44, f_t45, f_se[14];
	uint8_t f_wcd[4];               /* 0x080, 0x081, 0x404, 0x403 */
	uint32_t f_auxctrl, f_auxto, f_auxlim;
	bool w_rcg, w_cbcr, w_full, w_phy, w_pins, w_clk, w_se, w_wcd;
	/* the I2C engine (sheng GeniI2c's fields we use) */
	uint32_t g_txw, g_rxw;
	uint8_t edid[512];
	/* DP6: SE-DMA, the SMMU route, the WCD's page selector, the self-test */
	uint32_t i2ctest, i2ctest_at;
	bool dma, w_dma, w_smmu, m_on, page_known, w_page, i2c_done;
	uint32_t f_dma[24], f_page, wcd_page, x_m, x_d, x_in, x_n, x_quiet, m_ufs;
	vm_offset_t buf, smmu, cb;
	uint64_t buf_pa;
	uint32_t m_how, m_smr, m_bank, f_msmr, f_ms2cr, f_ufs[4];
	/* DP7: the aux step's found words and the last transfer's ends */
	uint32_t f_swreset, f_phyctrl, f_intr, f_intr2, e_com[6];
	uint32_t x_trans, x_auxst, x_phyint, x_intr, x_seen_us, xfers, peeked;
	uint32_t f_hpdctrl, f_reftimer;
	bool w_ctl, w_hpd;
	/* DP8: the variants' state and the last transfer's PHY words */
	bool phyclr, w_intclr, w_wcdx;
	uint32_t f_intclr, x_us, x_phy0, x_phy1, x_phy2, l_n;
	uint8_t f_wcdx[6], wcdx_mask, x_req[4];
	uint16_t l_us[V_LOG];
	uint8_t l_st[V_LOG], l_p0[V_LOG], l_p1[V_LOG];
	/* DP9: S3 */
	uint32_t s3, s3_hold, s3_done, s3_ri, s3_ln, s3_maxri, s3_maxln, s3_idx, s3_tries, eblocks, tv, tp, tps, crn, eqn;
	uint32_t cr_us, eq_us, pm, pn, nj, jn, jbad, lbn, mlost;
	volatile uint32_t req;
	uint8_t dpcd[16], f_d100[2], f_d107[2], f_d10a, f_d600;
	bool s3_on, s3_sw, gone, wait_unplug, jfull, w_lb, w_lib, w_pxb;
	bool in_pan;                    /* DP11: dp_thread is inside pan_one (dp->tail is the message being handled) */
	uint32_t pan_skip;              /* DP11: PAN messages before this index were a transient S3 rode through */
	uint64_t lchg_ms;               /* DP11: S3's own last link change (a train, a re-time, a stream), for the debounce */
	uint32_t rate_cap, rate_try;    /* MERGE (kit2-all): icedp_rate's rate index cap (2: none) / icedp_rate_try's (~0u: none) */
	uint64_t s3_ms, s3_last;
	const char *lg;
	char lb[240];
	struct {
		vm_offset_t a;
		uint32_t old;
	} j[J_MAX];
	struct icedp_modelist ml;
	/* DP11: the link as DP10's DPU half sees it (iceland_dp_link.h), derived from ml at each change; lgen is its
	 * seqcount (odd while written); modes[k] is ml.m[lmap[k]] */
	uint32_t out;                   /* icedp_out= (DP10's word): S3 holds the link for the DPU while the sink is plugged */
	volatile uint32_t lgen, dpu_on;
	uint8_t lmap[ICELAND_DP_MODES];
	lck_mtx_t *mtx;                 /* dp_thread's work against iceland_dp_stream (the DPU's thread) */
	struct iceland_dp_link lk;
	/* DPA1: icedpa= (DP audio, first step) */
	uint32_t dpa, dpa_at, dpa_hold;
	bool dpa_basic, dpa_sdp, dpa_on, dpa_done;
	uint64_t dpa_ms, dpa_last;
	/* DPA2: icedpa 0x20 (the tone through the ADSP) */
	uint32_t dpt_s, dpt_seen;
	bool dpt_asked;
	/* DPA3: icedpa 0x40 (the macOS device); mon = block 0's monitor name (0xfc descriptor) */
	bool dpd_asked;
	char mon[14];
} *dp;

/* ---- MMIO -------------------------------------------------------------------------------------------------------- */
static inline uint32_t
rd(vm_offset_t a)
{
	uint32_t v;

	__asm__ volatile ("ldr %w0, [%1]" : "=r" (v) : "r" (a) : "memory");
	dp->loads++;
	return v;
}

static inline void
wr(vm_offset_t a, uint32_t v)
{
	__asm__ volatile ("str %w0, [%1]" : : "r" (v), "r" (a) : "memory");
	__asm__ volatile ("dsb sy" ::: "memory");
}

static vm_offset_t
pmap(uint64_t pa, uint32_t size)
{
	vm_offset_t v = ml_io_map_unmappable((vm_offset_t)(pa & ~0xfffull), (vm_size_t)((size + 0xfffu) & ~0xfffu), VM_WIMG_IO);

	if (v == 0) {
		say_q("cannot map %#llx\n", pa);
	}
	return v;
}

static uint64_t
now_ms(void)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000000;
}

/* poll until (*r & mask) == want, every step_us, at most limit_us */
static bool
wait_bits(vm_offset_t r, uint32_t mask, uint32_t want, uint32_t limit_us, uint32_t step_us)
{
	for (uint32_t t = 0;; t += step_us) {
		if ((rd(r) & mask) == want) {
			return true;
		}
		if (t >= limit_us) {
			return false;
		}
		delay(step_us);
	}
}

static bool
maps(void)
{
	if (dp->cc != 0) {
		return true;
	}
	dp->gcc27 = pmap(GCC_DISP_AHB, 0x1000);
	dp->cc = pmap(DISPCC, 0xa000);
	dp->mdss = pmap(MDSS_PA, MDSS_SIZE);
	dp->dp = pmap(DP_AHB_PA, 0x1000);
	dp->dpl = pmap(DP_LINK_PA, 0x1000);
	dp->dpp0 = pmap(DP_P0_PA, 0x1000);
	dp->qmp = pmap(QMP_PA, 0x4000);
	dp->g50 = pmap(GCC50_PA, 0x1000);
	dp->gusb = pmap(GCCUSB_PA, 0x1000);
	dp->tcsr = pmap(TCSR_PA, 0x1000);
	dp->t44 = pmap(TLMM_PA(44), 0x1000);
	dp->t45 = pmap(TLMM_PA(45), 0x1000);
	dp->t60 = pmap(TLMM_PA(60), 0x1000);
	dp->g52 = pmap(GCC52_PA, 0x1000);
	dp->g23 = pmap(GCC23_PA, 0x1000);
	dp->g18 = pmap(GCC18_PA, 0x1000);
	dp->se = pmap(SE3_PA, 0x4000);
	if (!dp->gcc27 || !dp->cc || !dp->mdss || !dp->dp || !dp->dpl || !dp->dpp0 || !dp->qmp || !dp->g50 || !dp->gusb ||
	    !dp->tcsr || !dp->t44 || !dp->t45 || !dp->t60 || !dp->g52 || !dp->g23 || !dp->g18 || !dp->se) {
		dp->cc = 0;
		return false;
	}
	dp->gcc27 += GCC_DISP_AHB & 0xfff;
	return true;
}

/* ---- the gates ---------------------------------------------------------------------------------------------------- */
/* GCC_DISP_AHB counts as on as dpu.c's icedpu_ssip rule (piano DpuAhbVote.h): CLK_OFF clear, or enable + HW gating */
static bool
disp_ahb_on(void)
{
	uint32_t v = rd(dp->gcc27);

	return BRANCH_ON(v) || (v & 3u) == 3u;
}

/* MDSS powered (GDSC PWR_ON) with its AHB and MDP clocks running: the DPU and the DP controller's register files */
static bool
mdss_on(uint32_t *gdsc, uint32_t *ahb, uint32_t *mdp)
{
	*gdsc = rd(dp->cc + CC_GDSC);
	*ahb = rd(dp->cc + CC_AHB);
	*mdp = rd(dp->cc + CC_MDP);
	return (*gdsc >> 31) && BRANCH_ON(*ahb) && BRANCH_ON(*mdp);
}

static bool
qmp_on(uint32_t *gdsc, uint32_t *aux, uint32_t *com)
{
	*gdsc = rd(dp->g50 + 0x18);
	*aux = rd(dp->gusb + 0x68);
	*com = rd(dp->gusb + 0x6c);
	return (*gdsc >> 31) && BRANCH_ON(*aux) && BRANCH_ON(*com);
}

static bool
qup1_on(uint32_t *vote, uint32_t h[5])
{
	*vote = rd(dp->g52 + 0x008);
	h[0] = rd(dp->g18 + 0x290);
	h[1] = rd(dp->g23 + 0x140);
	h[2] = rd(dp->g23 + 0x144);
	h[3] = rd(dp->g23 + 0x148);
	h[4] = rd(dp->g23 + 0x15c);
	return BRANCH_ON(h[0]) && BRANCH_ON(h[1]) && BRANCH_ON(h[2]) && BRANCH_ON(h[3]) && BRANCH_ON(h[4]);
}

/* ---- S1b: the census (loads only) --------------------------------------------------------------------------------- */
static void
census(const char *tag)
{
	uint32_t g, a, m, v, h[5], l0 = dp->loads;
	bool mdss, aux_on, link_on, px_on;

	say_q("census %s: read only (loads; each block behind its gate)\n", tag);
	if (!disp_ahb_on()) {
		say_q("census %s: gcc_disp_ahb %08x off: DISPCC, DPU and DP not clocked: not read\n", tag, rd(dp->gcc27));
		goto qmp;
	}
	mdss = mdss_on(&g, &a, &m);
	say_q("census %s: gcc_disp_ahb %08x; dispcc mdss gdsc %08x ahb %08x mdp %08x: MDSS gate %s\n", tag, rd(dp->gcc27), g, a, m,
	    mdss ? "open" : "CLOSED");
	v = rd(dp->cc + CC_AUX);
	aux_on = BRANCH_ON(v);
	link_on = BRANCH_ON(rd(dp->cc + CC_LINK)) && BRANCH_ON(rd(dp->cc + CC_LINK_INTF));
	px_on = BRANCH_ON(rd(dp->cc + CC_PIXEL0));
	say_q("census %s: dispcc dptx0 aux %08x (rcg cmd %08x cfg %08x) link %08x (rcg %08x %08x) link_intf %08x (div %08x) "
	    "pixel0 %08x (rcg %08x %08x m %08x n %08x d %08x)\n", tag, v, rd(dp->cc + CC_AUX_RCG), rd(dp->cc + CC_AUX_RCG + 4),
	    rd(dp->cc + CC_LINK), rd(dp->cc + CC_LINK_RCG), rd(dp->cc + CC_LINK_RCG + 4), rd(dp->cc + CC_LINK_INTF),
	    rd(dp->cc + CC_LINK_DIV), rd(dp->cc + CC_PIXEL0), rd(dp->cc + CC_PIXEL0_RCG), rd(dp->cc + CC_PIXEL0_RCG + 4),
	    rd(dp->cc + CC_PIXEL0_RCG + 8), rd(dp->cc + CC_PIXEL0_RCG + 0xc), rd(dp->cc + CC_PIXEL0_RCG + 0x10));
	if (!mdss || !aux_on) {
		say_q("census %s: dp controller: not clocked: not read (%s)\n", tag, !mdss ? "MDSS gate closed" :
		    "DPTX0 AUX clock off, the controller's core clock: nothing lit DP");
	} else {
		vm_offset_t b = dp->dp;

		say_q("census %s: dp ahb: hw_version %08x sw_reset %08x phy_ctrl %08x clk_ctrl %08x clk_active %08x intr %08x %08x %08x "
		    "%08x mask4 %08x\n", tag, rd(b), rd(b + 0x10), rd(b + 0x14), rd(b + 0x18), rd(b + 0x1c), rd(b + 0x20),
		    rd(b + 0x24), rd(b + 0x28), rd(b + 0x2c), rd(b + 0x30));
		v = rd(b + X_HPD_STATUS);
		say_q("census %s: dp aux: hpd_ctrl %08x hpd_int_status %08x (state %u) hpd_mask %08x reftimer %08x aux_ctrl %08x "
		    "trans %08x timeout %08x limits %08x aux_status %08x\n", tag, rd(b + X_AUX), v, v >> 29, rd(b + X_AUX + 0xc),
		    rd(b + X_AUX + 0x18), rd(b + X_AUX_CTRL), rd(b + X_AUX_TRANS), rd(b + X_AUX_TIMEOUT), rd(b + X_AUX_LIMITS),
		    rd(b + X_AUX_STATUS));
		if (link_on) {
			say_q("census %s: dp link: mainlink_ctrl %08x state_ctrl %08x config %08x lane_map %08x ready %08x\n", tag,
			    rd(dp->dpl), rd(dp->dpl + 4), rd(dp->dpl + 8), rd(dp->dpl + 0x38), rd(dp->dpl + 0x40));
		} else {
			say_q("census %s: dp link: LINK or LINK_INTF off: not read\n", tag);
		}
		if (link_on && px_on) {
			say_q("census %s: dp p0: timing_engine %08x intf_config %08x\n", tag, rd(dp->dpp0 + 0x10), rd(dp->dpp0 + 0x14));
		} else {
			say_q("census %s: dp p0: PIXEL0 off: not read\n", tag);
		}
	}
	if (mdss) {
		uint32_t busy_ctl = 0, busy_lm = 0, busy_m3 = 0, busy_intf = 0, ie0, ie3;
		vm_offset_t mdp = dp->mdss + 0x1000;

		for (uint32_t i = 0; i < 6; i++) {
			vm_offset_t c = mdp + 0x1f000 + 0x1000 * i;
			uint32_t top = rd(c + 0x14), intf = rd(c + 0xf4), layer = rd(c + 0x130), pipe = rd(c + 0x12c),
			    fetch = rd(c + 0xfc), m3 = rd(c + 0xe4);

			say_q("census %s: dpu ctl%u: top %08x intf %08x layer %08x pipe %08x fetch %08x merge_3d %08x\n", tag, i, top, intf,
			    layer, pipe, fetch, m3);
			if (intf | layer | pipe | fetch | m3) {
				busy_ctl |= 1u << i;
			}
			busy_lm |= layer;
			busy_m3 |= m3;
			busy_intf |= intf;
		}
		for (uint32_t i = 0; i < 8; i++) {
			vm_offset_t l = mdp + 0x103000 + 0x8000 * i;
			uint32_t op = rd(l), size = rd(l + 4);

			say_q("census %s: dpu lm%u: op_mode %08x out_size %08x\n", tag, i, op, size);
			if (size != 0) {
				busy_lm |= 1u << i;
			}
		}
		for (uint32_t i = 0; i < 4; i++) {
			vm_offset_t x = mdp + 0x163000 + 0x1000 * i;
			uint32_t mux = rd(x), mode = rd(x + 4);

			say_q("census %s: dpu merge_3d_%u: mux %08x mode %08x\n", tag, i, mux, mode);
			if (mode != 0) {
				busy_m3 |= 1u << i;
			}
		}
		ie0 = rd(mdp + 0x18d000);
		ie3 = rd(mdp + 0x190000);
		say_q("census %s: dpu intf0 (DP): timing_engine %08x config %08x hsync %08x frames %08x mux %08x status %08x; intf3 (DP MST) "
		    "timing_engine %08x\n", tag, ie0, rd(mdp + 0x18d004), rd(mdp + 0x18d008), rd(mdp + 0x18d0ac), rd(mdp + 0x18d25c),
		    rd(mdp + 0x18d26c), ie3);
		{
			uint32_t ctl = 0;

			for (ctl = 1; ctl < 6 && (busy_ctl >> ctl) & 1; ctl++) {
			}
			say_q("census %s: dpu verdict: busy ctl %#x lm %#x merge_3d %#x intf %#x; free: ctl%s%u, lm2/lm3 %s, lm4-7 %s, "
			    "merge_3d_1 %s, intf0 %s: %s\n", tag, busy_ctl, busy_lm, busy_m3, busy_intf, ctl < 6 ? "" : " none (",
			    ctl < 6 ? ctl : 6, (busy_lm & 0xcu) ? "BUSY" : "free", (busy_lm & 0xf0u) ? "partly busy" : "free",
			    (busy_m3 & 2u) ? "BUSY" : "free", ((busy_intf & 1u) || (ie0 & 1u)) ? "BUSY" : "free",
			    ctl < 6 && !(busy_lm & 0xcu) && !(busy_m3 & 2u) && !(busy_intf & 1u) && !(ie0 & 1u) ?
			    "the DP path of displayport.md 4.4 (ctl, lm2/lm3, merge_3d_1, intf0) is free" : "the DP path is NOT all free");
		}
	} else {
		say_q("census %s: dpu: MDSS gate closed: not read\n", tag);
	}
qmp:
	if (!qmp_on(&g, &a, &m)) {
		say_q("census %s: qmp: usb3_phy_gdsc %08x aux %08x com_aux %08x: not clocked: not read (DP_COM / DP half)\n", tag, g, a, m);
	} else {
		vm_offset_t q = dp->qmp;

		say_q("census %s: qmp: usb3_phy_gdsc %08x aux %08x com_aux %08x; dp_com mode %08x sw_reset %08x pwrdn %08x swi %08x "
		    "typec %08x rst_ovrd %08x\n", tag, g, a, m, rd(q + QC_MODE), rd(q + QC_SWRST), rd(q + QC_PWRDN), rd(q + QC_SWI),
		    rd(q + QC_TYPEC), rd(q + QC_RSTOVRD));
		say_q("census %s: qmp dp_phy: rev %08x %08x %08x %08x cfg %08x pd_ctl %08x mode %08x status %08x vco_div %08x; aux_cfg "
		    "%02x %02x %02x %02x %02x %02x %02x %02x %02x %02x; serdes cmn %08x c_ready %08x bias %08x\n", tag,
		    rd(q + QD_PHY), rd(q + QD_PHY + 4), rd(q + QD_PHY + 8), rd(q + QD_PHY + 0xc), rd(q + QD_PHY + 0x10),
		    rd(q + QD_PD_CTL), rd(q + QD_MODE), rd(q + QD_STATUS), rd(q + QD_PHY + 0x70), rd(q + QD_AUX_CFG0) & 0xff,
		    rd(q + QD_AUX_CFG0 + 4) & 0xff, rd(q + QD_AUX_CFG0 + 8) & 0xff, rd(q + QD_AUX_CFG0 + 0xc) & 0xff,
		    rd(q + QD_AUX_CFG0 + 0x10) & 0xff, rd(q + QD_AUX_CFG0 + 0x14) & 0xff, rd(q + QD_AUX_CFG0 + 0x18) & 0xff,
		    rd(q + QD_AUX_CFG0 + 0x1c) & 0xff, rd(q + QD_AUX_CFG0 + 0x20) & 0xff, rd(q + QD_AUX_CFG0 + 0x24) & 0xff,
		    rd(q + QD_SERDES + 0x2c8), rd(q + QD_SERDES + 0x2f0), rd(q + QD_BIAS));
	}
	v = rd(dp->t60 + 4);
	say_q("census %s: pins: gpio60 (orientation) cfg %08x in %u (%s); gpio44 / gpio45 (I2C3 SDA / SCL) cfg %08x / %08x "
	    "(function %u / %u, 1 = qup1_se3) in %u / %u\n", tag, rd(dp->t60), v & 1, (v & 1) ? "reverse" : "normal", rd(dp->t44),
	    rd(dp->t45), (rd(dp->t44) >> 2) & 0xf, (rd(dp->t45) >> 2) & 0xf, rd(dp->t44 + 4) & 1, rd(dp->t45 + 4) & 1);
	{
		bool on = qup1_on(&v, h);
		uint32_t cfg = rd(dp->g18 + 0x2a4), dfs = rd(dp->g18 + 0x2b4);

		say_q("census %s: qup1: vote %08x (s3 %u m_axi %u s_ahb %u core %u core2x %u) s3 %08x m_axi %08x s_ahb %08x core %08x "
		    "core2x %08x; s3 rcg cmd %08x cfg %08x (src %u div %u) dfsr %08x\n", tag, v, (v >> 25) & 1, (v >> 20) & 1,
		    (v >> 21) & 1, (v >> 19) & 1, (v >> 18) & 1, h[0], h[1], h[2], h[3], h[4], rd(dp->g18 + 0x2a0), cfg, (cfg >> 8) & 7,
		    cfg & 0x1f, dfs);
		if (!on) {
			say_q("census %s: i2c3 se: a wrapper-1 / SE3 clock is off: not clocked: not read\n", tag);
		} else {
			vm_offset_t s = dp->se;
			uint32_t fw = rd(s + 0x68), clk = rd(s + 0x48), scl = rd(s + 0x278);

			say_q("census %s: i2c3 se: fw %08x (protocol %u: %s) if_disable %08x clk_sel %08x m_clk_cfg %08x scl %08x status %08x "
			    "dma %08x gsi %08x m_irq_en %08x se_irq_en %08x hw_param %08x %08x: %s%s\n", tag, fw, (fw >> 8) & 0xff,
			    ((fw >> 8) & 0xff) == 3 ? "I2C" : ((fw >> 8) & 0xff) == 0 ? "none" : "not I2C", rd(s + 0x64), rd(s + 0x7c), clk,
			    scl, rd(s + 0x40), rd(s + 0x258), rd(s + 0xe18), rd(s + 0x614), rd(s + 0xe1c), rd(s + 0xe24), rd(s + 0xe28),
			    ((fw >> 8) & 0xff) != 3 ? "no I2C firmware: S2's SBU step cannot run" : (clk & 1) && scl != 0 ?
			    "an I2C engine with clock and timing" : "I2C firmware, clock or timing NOT set (icedp 0x80 would set them)",
			    ((fw >> 8) & 0xff) != 3 ? "" : (rd(s + 0x64) & 1) ? " (FIFO_IF_DISABLE: SE-DMA, DP6)" : " (FIFO mode)");
		}
	}
	say_q("census %s: done: %u loads, 0 stores\n", tag, dp->loads - l0);
}

/* ---- the PAN copies ------------------------------------------------------------------------------------------------ */
/* from IcelandBatteryProbe.cpp typec_seen(), inside its reader: a copy, nothing else */
void
iceland_dp_pan(const uint8_t *p, uint32_t n)
{
	struct dp4 *d = dp;
	uint32_t s;

	if (d == NULL || !iceland_dp_pan_on) {
		return;
	}
	d->seen++;
	if (d->head - d->tail >= PAN_SLOTS) {
		d->lost++;
		return;
	}
	s = d->head % PAN_SLOTS;
	memcpy(d->msg[s], p, n < 32 ? n : 32);
	d->len[s] = n;
	__asm__ volatile ("dmb ish" ::: "memory");
	d->head++;
}

/* ---- WCD939x I2C bridge via IcelandSuperVooc (lock-protected GPIO 44/45 open-drain I2C) ---------------------------- */
static bool g_wcd_session_open = false;

static bool
wcd_rd(uint32_t reg, uint8_t *v)
{
	return iceland_wcd939x_dp_rd((uint16_t)reg, v) == 0;
}

static bool
wcd_wr(uint32_t reg, uint8_t v)
{
	uint8_t back = 0;

	if (iceland_wcd939x_dp_wr((uint16_t)reg, v) != 0) {
		say_q("s2 sbu: wcd %03x <- %02x FAILED\n", reg, v);
		return false;
	}
	dp->w_wcd = true;
	if (iceland_wcd939x_dp_rd((uint16_t)reg, &back) != 0 || back != v) {
		say_q("s2 sbu: wcd %03x <- %02x reads back %02x\n", reg, v, back);
		return false;
	}
	return true;
}

static void
i2c_close(void)
{
	if (g_wcd_session_open) {
		g_wcd_session_open = false;
		iceland_wcd939x_dp_close();
	}
}

static bool
i2c_open(bool test)
{
	uint8_t pg = 0;
	int rc;

	(void)test;
	if (g_wcd_session_open) {
		return true;
	}
	rc = iceland_wcd939x_dp_open(&pg);
	if (rc != 0) {
		say_q("i2c: wcd939x open failed (rc=%d)\n", rc);
		return false;
	}
	g_wcd_session_open = true;
	dp->wcd_page = pg;
	if (!dp->page_known) {
		dp->f_page = pg;
		dp->page_known = true;
	}
	return true;
}

/* ---- S2 steps and their undo -------------------------------------------------------------------------------------- */
static bool
s2_clk(void)
{
	uint32_t g = 0, a = 0, m = 0, cmd, cfg, v;

	if (!disp_ahb_on() || !mdss_on(&g, &a, &m)) {
		say("s2 clk: the MDSS gate is not open (gcc_disp_ahb %08x gdsc %08x ahb %08x mdp %08x): refused\n", rd(dp->gcc27), g, a, m);
		return false;
	}
	cmd = rd(dp->cc + CC_AUX_RCG);
	dp->f_aux_cfg = cfg = rd(dp->cc + CC_AUX_RCG + 4);
	dp->f_aux_cbcr = v = rd(dp->cc + CC_AUX);
	if ((cfg >> 8) & 7) {
		wr(dp->cc + CC_AUX_RCG + 4, (cfg & ~0x71fu) | 1u);      /* XO (source 0), divider 1 */
		wr(dp->cc + CC_AUX_RCG, rd(dp->cc + CC_AUX_RCG) | 1u);   /* UPDATE */
		dp->w_rcg = true;
		if (!wait_bits(dp->cc + CC_AUX_RCG, 1u, 0, 500, 5)) {
			say("s2 clk: aux rcg update stays pending (cmd %08x)\n", rd(dp->cc + CC_AUX_RCG));
			return false;
		}
	}
	if (!(v & 1u)) {
		wr(dp->cc + CC_AUX, v | 1u);
		dp->w_cbcr = true;
	}
	if (!wait_bits(dp->cc + CC_AUX, 1u << 31, 0, 200, 5)) {
		say("s2 clk: dptx0 aux branch stays off (%08x)\n", rd(dp->cc + CC_AUX));
		return false;
	}
	say("s2 clk: dptx0 aux: rcg cmd %08x cfg %08x -> %08x %08x%s, branch %08x -> %08x: on\n", cmd, cfg, rd(dp->cc + CC_AUX_RCG),
	    rd(dp->cc + CC_AUX_RCG + 4), dp->w_rcg ? " (put on XO)" : " (already XO: not written)", v, rd(dp->cc + CC_AUX));
	return true;
}

static void
s2_clk_undo(void)
{
	if (!dp->w_cbcr && !dp->w_rcg) {
		say_q("s2 undo clk: nothing was written\n");
		return;
	}
	if (dp->w_cbcr) {
		wr(dp->cc + CC_AUX, rd(dp->cc + CC_AUX) & ~1u);
		dp->w_cbcr = false;
	}
	if (dp->w_rcg) {
		wr(dp->cc + CC_AUX_RCG + 4, dp->f_aux_cfg);
		wr(dp->cc + CC_AUX_RCG, rd(dp->cc + CC_AUX_RCG) | 1u);
		(void)wait_bits(dp->cc + CC_AUX_RCG, 1u, 0, 500, 5);
		dp->w_rcg = false;
	}
	say_q("s2 undo clk: dptx0 aux branch %08x rcg cfg %08x (found %08x / %08x)\n", rd(dp->cc + CC_AUX), rd(dp->cc + CC_AUX_RCG + 4),
	    dp->f_aux_cbcr, dp->f_aux_cfg);
}

static const uint8_t aux_cfg[10] = { 0x00, 0x13, 0xa4, 0x00, 0x0a, 0x26, 0x0a, 0x03, 0xb7, 0x03 };

/* qmp_v4_dp_aux_init (qmp-combo.c:3795-3821, kaanapali's): PD_CTL, BIAS, AUX_CFG0-9, the PHY's AUX error mask; read back */
static uint32_t
qmp_aux_init(vm_offset_t q)
{
	uint32_t bad = 0;

	wr(q + QD_PD_CTL, 0x67);                                        /* PWRDN | PSR | AUX | PLL | CLAMP */
	wr(q + QD_BIAS, 0x17);
	for (uint32_t i = 0; i < 10; i++) {
		wr(q + QD_AUX_CFG0 + 4 * i, aux_cfg[i]);
		bad += (rd(q + QD_AUX_CFG0 + 4 * i) & 0xff) != aux_cfg[i];
	}
	wr(q + QD_AUX_INTMASK, 0x1f);
	bad += (rd(q + QD_PD_CTL) & 0x7f) != 0x67;                      /* (BIAS and the mask: logged, not counted, as DP6) */
	return bad;
}

static bool
s2_phy(void)
{
	vm_offset_t q = dp->qmp;
	uint32_t g, a, c, bad = 0;
	static const uint8_t com[6] = { QC_MODE, QC_SWRST, QC_PWRDN, QC_SWI, QC_TYPEC, QC_RSTOVRD };

	iceland_dp_phy = 1;
	if (iceland_usbh_ss_held && iceland_usbh_ss_held()) {
		if (iceland_usb_release_qmp_for_dp) {
			iceland_usb_release_qmp_for_dp();
		}
	}
	if (iceland_usbh_ss_held && iceland_usbh_ss_held()) {
		iceland_dp_phy = 0;
		say("s2 phy: the USB host path holds the QMP PHY (USB3 up): refused\n");
		return false;
	}
	dp->f_g50_gdsc = rd(dp->g50 + 0x18);
	if (!qmp_on(&g, &a, &c)) {
		/* found powered down: Fedora's qmp_combo_com_init power-up (usbcon.c ss_up's GCC part) */
		dp->w_full = true;
		if (!(g >> 31)) {
			wr(dp->g50 + 0x18, g & ~1u);
			if (!wait_bits(dp->g50 + 0x1c, 1u << 16, 1u << 16, 5000, 10) &&
			    !wait_bits(dp->g50 + 0x18, 1u << 31, 1u << 31, 1000, 10)) {
				say("s2 phy: usb3_phy_gdsc does not power up (%08x)\n", rd(dp->g50 + 0x18));
				return false;
			}
		}
		wr(dp->g50 + 0x00, rd(dp->g50 + 0x00) | 1u);
		wr(dp->g50 + 0x08, rd(dp->g50 + 0x08) | 1u);
		delay(20);
		wr(dp->g50 + 0x00, rd(dp->g50 + 0x00) & ~1u);
		wr(dp->g50 + 0x08, rd(dp->g50 + 0x08) & ~1u);
		delay(20);
		wr(dp->gusb + 0x68, rd(dp->gusb + 0x68) | 1u);
		wr(dp->tcsr + 0x4c, rd(dp->tcsr + 0x4c) | 1u);
		delay(10);
		wr(dp->gusb + 0x6c, rd(dp->gusb + 0x6c) | 1u);
		if (!qmp_on(&g, &a, &c)) {
			say("s2 phy: a PHY clock stays off: gdsc %08x aux %08x com_aux %08x\n", g, a, c);
			return false;
		}
	}
	for (uint32_t i = 0; i < 6; i++) {
		dp->f_dpcom[i] = rd(q + com[i]);
	}
	dp->f_pd = rd(q + QD_PD_CTL);
	dp->f_bias = rd(q + QD_BIAS);
	dp->f_auxmask = rd(q + QD_AUX_INTMASK);
	for (uint32_t i = 0; i < 10; i++) {
		dp->f_auxcfg[i] = rd(q + QD_AUX_CFG0 + 4 * i);
	}
	dp->w_phy = true;                                               /* every register below was saved first */
	dp->rev = rd(dp->t60 + 4) & 1u;
	wr(q + QC_PWRDN, rd(q + QC_PWRDN) | 1u);
	wr(q + QC_RSTOVRD, rd(q + QC_RSTOVRD) | (dp->w_full ? 0x3fu : 0x3u));
	wr(q + QC_TYPEC, 2u | dp->rev);
	wr(q + QC_MODE, (dp->f_dpcom[0] & 1u) | 2u);                   /* DP, USB3 as found */
	wr(q + QC_RSTOVRD, rd(q + QC_RSTOVRD) & ~3u);                   /* DP PHY out of reset */
	wr(q + QC_SWI, rd(q + QC_SWI) & ~3u);
	wr(q + QC_SWRST, rd(q + QC_SWRST) & ~1u);
	for (uint32_t i = 0; i < 6; i++) {
		dp->e_com[i] = rd(q + com[i]);                          /* DP7: DP_COM as this step leaves it */
	}
	bad = qmp_aux_init(q);
	say("s2 phy: %s; dp_com mode %08x -> %08x typec %08x (%s, gpio60) rst_ovrd %08x pwrdn %08x; dp_phy pd_ctl %08x -> %08x "
	    "bias %08x aux_cfg written, %u readback differences; status %08x\n", dp->w_full ? "powered up (found down)" :
	    "found powered (no reset)", dp->f_dpcom[0], rd(q + QC_MODE), rd(q + QC_TYPEC), dp->rev ? "reverse" : "normal",
	    rd(q + QC_RSTOVRD), rd(q + QC_PWRDN), dp->f_pd, rd(q + QD_PD_CTL), rd(q + QD_BIAS), bad, rd(q + QD_STATUS));
	return bad == 0;
}

static void
s2_phy_undo(void)
{
	vm_offset_t q = dp->qmp;

	if (dp->w_phy) {
		wr(q + QD_PD_CTL, dp->f_pd);
		wr(q + QD_AUX_INTMASK, dp->f_auxmask);
		for (uint32_t i = 0; i < 10; i++) {
			wr(q + QD_AUX_CFG0 + 4 * i, dp->f_auxcfg[i]);
		}
		wr(q + QD_BIAS, dp->f_bias);
		wr(q + QC_RSTOVRD, rd(q + QC_RSTOVRD) | 3u);            /* DP back in reset first */
		wr(q + QC_MODE, dp->f_dpcom[0]);
		wr(q + QC_TYPEC, dp->f_dpcom[4]);
		wr(q + QC_SWRST, dp->f_dpcom[1]);
		wr(q + QC_SWI, dp->f_dpcom[3]);
		wr(q + QC_RSTOVRD, dp->f_dpcom[5]);
		wr(q + QC_PWRDN, dp->f_dpcom[2]);
		dp->w_phy = false;
	}
	if (dp->w_full) {
		/* qmp_combo_com_exit: resets asserted, clocks off; the GDSC collapsed again as found */
		wr(dp->g50 + 0x00, rd(dp->g50 + 0x00) | 1u);
		wr(dp->g50 + 0x08, rd(dp->g50 + 0x08) | 1u);
		wr(dp->gusb + 0x6c, rd(dp->gusb + 0x6c) & ~1u);
		wr(dp->tcsr + 0x4c, rd(dp->tcsr + 0x4c) & ~1u);
		wr(dp->gusb + 0x68, rd(dp->gusb + 0x68) & ~1u);
		if (!(dp->f_g50_gdsc >> 31)) {
			wr(dp->g50 + 0x18, rd(dp->g50 + 0x18) | 1u);
		}
		dp->w_full = false;
	}
	say_q("s2 undo phy: dp_phy pd_ctl / dp_com mode / typec / rst_ovrd back to %08x / %08x / %08x / %08x; usb3_phy_gdsc %08x "
	    "(found %08x)\n", dp->f_pd, dp->f_dpcom[0], dp->f_dpcom[4], dp->f_dpcom[5], rd(dp->g50 + 0x18), dp->f_g50_gdsc);
	iceland_dp_phy = 0;
}

/* the switch's DP part (wcd939x-usbss.c:494-531 order, as DP4), inside one I2C session */
static bool
sbu_program(void)
{
	static const uint16_t regs[8] = { 0x080, 0x081, 0x403, 0x404, 0x405, 0x413, 0x415, 0x419 };
	uint8_t w[8] = { 0 };

	for (uint32_t i = 0; i < 8; i++) {
		if (!wcd_rd(regs[i], &w[i])) {
			return false;
		}
	}
	say("s2 sbu: wcd9395 as found: 080=%02x 081=%02x 403=%02x 404=%02x 405=%02x 413=%02x 415=%02x 419=%02x (page %u)\n", w[0],
	    w[1], w[2], w[3], w[4], w[5], w[6], w[7], dp->f_page);
	dp->f_wcd[0] = w[0];
	dp->f_wcd[1] = w[1];
	dp->f_wcd[2] = w[3];
	dp->f_wcd[3] = w[2];
	if (!(w[2] & 0x80)) {
		say("s2 sbu: wcd9395 DEVICE_ENABLE is clear (403=%02x): refused (not this lane's to enable)\n", w[2]);
		return false;
	}
	if (w[2] & 0x60) {                                              /* AUX switches on: off first, 35 us */
		if (!wcd_wr(0x403, w[2] & ~0x60)) {
			return false;
		}
		delay(35);
	}
	if (!wcd_wr(0x081, (w[1] & ~7u) | 5u) || !wcd_wr(0x080, w[0] | 0xe0) ||
	    !wcd_wr(0x404, (w[3] & ~0xc0u) | (dp->rev ? 0x80u : 0x40u)) || !wcd_wr(0x403, (w[2] & ~0x60u) | 0x60u)) {
		return false;
	}
	delay(15);
	say("s2 sbu: wcd9395 AUX on the SBU pins (%s): 081=%02x 080=%02x 404=%02x 403=%02x\n", dp->rev ? "reverse: AUXP on MG2" :
	    "normal: AUXP on MG1", (w[1] & ~7u) | 5u, w[0] | 0xe0, (w[3] & ~0xc0u) | (dp->rev ? 0x80u : 0x40u), (w[2] & ~0x60u) | 0x60u);
	return true;
}

/* DP6: votes / pins (kept until the undo), then the SMMU route + the engine only while the switch is programmed */
static bool
s2_sbu(void)
{
	bool ok;

	if (!i2c_open(false)) {
		return false;
	}
	ok = sbu_program();
	i2c_close();
	return ok;
}

/* reverse order: the switch (in its own session: SMMU route, engine, page put back, all closed again), pins, votes */
static void
s2_sbu_undo(void)
{
	if (dp->w_wcd) {
		uint8_t v = 0;

		if (i2c_open(false)) {
			if (wcd_rd(0x403, &v)) {
				(void)wcd_wr(0x403, v & ~0x60);
			}
			delay(35);
			(void)wcd_wr(0x404, dp->f_wcd[2]);
			(void)wcd_wr(0x080, dp->f_wcd[0]);
			(void)wcd_wr(0x081, dp->f_wcd[1]);
			(void)wcd_wr(0x403, dp->f_wcd[3]);
			say_q("s2 undo sbu: wcd9395 back to 403=%02x 404=%02x 080=%02x 081=%02x\n", dp->f_wcd[3], dp->f_wcd[2], dp->f_wcd[0],
			    dp->f_wcd[1]);
			i2c_close();
		} else {
			say_q("s2 undo sbu: no I2C session: the wcd9395 stays as programmed (a plug-out resets its use)\n");
		}
		dp->w_wcd = false;
	}
	i2c_close();                                                    /* (a session left open: nothing if none) */
	if (dp->w_pins) {
		wr(dp->t45, dp->f_t45);
		wr(dp->t44, dp->f_t44);
		dp->w_pins = false;
	}
	if (dp->w_clk) {
		wr(dp->g52 + 0x008, (rd(dp->g52 + 0x008) & ~VOTE_BITS) | (dp->f_vote & VOTE_BITS));
		dp->w_clk = false;
	}
	say_q("s2 undo sbu: i2c3 se, smmu route, pins, votes as found (vote %08x)\n", rd(dp->g52 + 0x008));
}

/* ---- DP6: the self-test (icedp_i2ctest=1|2): reads of the WCD9395 over the engine as found, all put back ---------------- */
static void
i2c_selftest(void)
{
	static const uint16_t p0[6] = { 0x002, 0x020, 0x024, 0x028, 0x080, 0x081 };
	static const uint16_t p4[6] = { 0x403, 0x404, 0x405, 0x413, 0x415, 0x419 };
	uint32_t l0 = dp->loads, n = 0, bad = 0;
	uint8_t v[6] = { 0 };

	dp->i2c_done = true;
	if (dp->up || dp->done) {
		say_q("i2ctest: S2 holds the path: not run\n");
		return;
	}
	say_q("i2ctest: level %u: i2c3 -> wcd9395 (0x0e) reads; no vote, pin or divider write; all put back\n", dp->i2ctest);
	if (!i2c_open(true)) {
		say_q("i2ctest: not run (above); nothing left changed\n");
		return;
	}
	say_q("i2ctest: wcd9395 page selector (register 0) reads %u: the engine %s works\n", dp->f_page, dp->dma ? "SE-DMA" : "FIFO");
	for (uint32_t pass = 0; pass < 2; pass++) {
		const uint16_t *r = pass == 0 ? p0 : p4;
		uint32_t page = pass == 0 ? 0 : 4;

		if (dp->i2ctest < 2 && page != dp->f_page) {
			say_q("i2ctest: page %u: not read (level 1 reads the page found only)\n", page);
			continue;
		}
		for (uint32_t i = 0; i < 6; i++) {
			n++;
			if (!wcd_rd(r[i], &v[i])) {
				bad++;
				v[i] = 0;
			}
		}
		say_q("i2ctest: wcd9395 page %u: %03x=%02x %03x=%02x %03x=%02x %03x=%02x %03x=%02x %03x=%02x%s\n", page, r[0], v[0], r[1],
		    v[1], r[2], v[2], r[3], v[3], r[4], v[4], r[5], v[5], page == 4 ? ((v[0] & 0x80) ? " (DEVICE_ENABLE set)" :
		    " (DEVICE_ENABLE CLEAR: S2's sbu would refuse)") : "");
	}
	i2c_close();
	say_q("i2ctest: done: %u register reads, %u failed; %u MMIO loads; i2c3 / smmu / wcd page back as found\n", n, bad,
	    dp->loads - l0);
}

/* one AUX transaction (msm dp_aux.c msm_dp_aux_write / _cmd_fifo_rx / _isr, polled): 0 ok, else the INTR_STATUS bits */
static uint32_t
aux_xfer(bool native, bool read, uint32_t addr, uint8_t *buf, uint32_t len)
{
	vm_offset_t b = dp->dp, q = dp->qmp;
	uint32_t st, t, hdr[4], n = 4 + (read ? 0 : len);

	st = rd(b + A_INTR);
	if (st & I_STATUS1) {
		wr(b + A_INTR, ((st & I_STATUS1) << 1) | (st & I_ENABLES));     /* DP7: the enables kept as found */
	}
	dp->xfers++;
	dp->x_seen_us = 0;
	hdr[0] = ((addr >> 16) & 0xf) | (read ? 0x10u : 0);
	hdr[1] = (addr >> 8) & 0xff;
	hdr[2] = addr & 0xff;
	hdr[3] = len - 1;
	for (uint32_t i = 0; i < 4; i++) {
		dp->x_req[i] = (uint8_t)hdr[i];                 /* DP8: the request, for aux_peek */
	}
	for (uint32_t i = 0; i < n; i++) {
		uint32_t v = (((i < 4 ? hdr[i] : buf[i - 4]) << 8) & 0xff00u) | (i == 0 ? 0x80000000u : 0);

		wr(b + X_AUX_DATA, v);
	}
	wr(b + X_AUX_TRANS, 0);
	(void)rd(b + X_PHY_INT_STAT);
	wr(b + X_PHY_INT_CLEAR, 0x1f);
	wr(b + X_PHY_INT_CLEAR, 0x9f);
	wr(b + X_PHY_INT_CLEAR, 0);
	if (dp->phyclr) {                                       /* DP8 v2 / v3: the DP PHY's own AUX interrupt clear too */
		wr(q + QD_AUX_INTCLR, 0x1f);
		wr(q + QD_AUX_INTCLR, 0x9f);
		wr(q + QD_AUX_INTCLR, 0);
	}
	wr(b + X_AUX_TRANS, 0x200u | (native ? 0 : (0x100u | 0x400u | (read ? 0 : 0x800u))));
	for (t = 0;; t++) {
		uint32_t raw = rd(b + A_INTR);

		st = raw & I_STATUS1;
		dp->x_intr = raw;
		if (dp->x_seen_us == 0 && (rd(b + X_AUX_STATUS) != 0 || rd(b + X_PHY_INT_STAT) != 0)) {
			dp->x_seen_us = 10 * t + 1;     /* DP7: when AUX_STATUS / PHY_AUX_INT first moved (DP8: 10 us steps) */
		}
		if (st != 0 || t >= 25000) {
			break;
		}
		delay(10);
	}
	dp->x_us = 10 * t;                                      /* DP8: GO to the status bit */
	dp->x_trans = rd(b + X_AUX_TRANS);
	dp->x_auxst = rd(b + X_AUX_STATUS);
	dp->x_phyint = rd(b + X_PHY_INT_STAT);
	dp->x_phy0 = dp->x_phy1 = dp->x_phy2 = rd(q + QD_AUX_INT6);    /* DP8: the PHY's own AUX status at the end */
	if (st) {
		wr(b + A_INTR, (st << 1) | (dp->x_intr & I_ENABLES));
	}
	if (st & I_AUXERR) {
		/* DP8: msm_dp_aux_isr's AUX_ERROR (dp_aux.c:474-476): DP_AUX_ERR_PHY and the clear; did it reach the PHY? */
		(void)rd(b + X_PHY_INT_STAT);
		wr(b + X_PHY_INT_CLEAR, 0x1f);
		wr(b + X_PHY_INT_CLEAR, 0x9f);
		wr(b + X_PHY_INT_CLEAR, 0);
		dp->x_phy1 = dp->x_phy2 = rd(q + QD_AUX_INT6);
		if (dp->phyclr) {
			wr(q + QD_AUX_INTCLR, 0x1f);
			wr(q + QD_AUX_INTCLR, 0x9f);
			wr(q + QD_AUX_INTCLR, 0);
			dp->x_phy2 = rd(q + QD_AUX_INT6);
		}
	}
	if (st == 0 || (st & ~I_DONE) != 0) {
		return st ? st : I_NONE;                /* (I_NONE: no status bit in 250 ms) */
	}
	if (read) {
		wr(b + X_AUX_TRANS, rd(b + X_AUX_TRANS) & ~0x200u);
		wr(b + X_AUX_DATA, 0x80000001u);
		(void)rd(b + X_AUX_DATA);               /* the reply command byte */
		for (uint32_t i = 0; i < len; i++) {
			uint32_t v = rd(b + X_AUX_DATA);

			buf[i] = (uint8_t)(v >> 8);
			if (((v >> 16) & 0xff) != i) {
				return 1u << 30;                /* (ours: short read) */
			}
		}
	}
	return 0;
}

static uint32_t
aux_try(bool native, bool read, uint32_t addr, uint8_t *buf, uint32_t len)
{
	uint32_t st = 0;

	for (uint32_t i = 0; i < 4; i++) {              /* DEFER / timeout / (DP8) AUX_ERROR: again, at most 4 tries */
		st = aux_xfer(native, read, addr, buf, len);
		if (st == 0 || !(st & (1u << 9 | 1u << 12 | 1u << 21 | I_AUXERR | 1u << 31))) {
			return st;
		}
		IOSleep(2);
	}
	return st;
}

static void
dpcd_status(const char *why)
{
	uint8_t s[6];
	uint32_t st = aux_try(true, true, 0x200, s, 6);

	if (st) {
		say_q("s2 aux: dpcd 0x200 (%s) FAILED (intr %08x)\n", why, st);
		return;
	}
	say_q("s2 aux: dpcd 0x200-0x205 (%s): sink count %u (cp %u) irq vector %02x lane01 %02x lane23 %02x align %02x sink %02x\n",
	    why, (s[0] & 0x3f) | ((s[0] >> 1) & 0x40), (s[0] >> 6) & 1, s[1], s[2], s[3], s[4], s[5]);
}

/* DP7: the aux census (loads only, all behind s2's clk / phy steps): the clocks, resets and registers the AUX path needs */
static void
aux_census(const char *tag)
{
	vm_offset_t b = dp->dp, q = dp->qmp, c = dp->cc;
	uint32_t l0 = dp->loads, a[16], k[12], x[12], m[6], p[20];

	a[0] = rd(dp->gcc27); a[1] = rd(c + CC_GDSC); a[2] = rd(c + CC_AHB); a[3] = rd(c + CC_MDP); a[4] = rd(c + CC_AUX);
	a[5] = rd(c + CC_AUX_RCG); a[6] = rd(c + CC_AUX_RCG + 4); a[7] = rd(c + CC_LINK); a[8] = rd(c + CC_LINK_INTF);
	a[9] = rd(c + CC_PIXEL0); a[10] = rd(dp->g50 + 0x18); a[11] = rd(dp->gusb + 0x68); a[12] = rd(dp->gusb + 0x6c);
	a[13] = rd(dp->tcsr + 0x4c); a[14] = rd(dp->g50 + 0x00); a[15] = rd(dp->g50 + 0x08);
	say_q("aux census %s: gcc_disp_ahb %08x mdss gdsc %08x ahb %08x mdp %08x; dptx0 aux %08x (rcg cmd %08x cfg %08x) link %08x "
	    "link_intf %08x pixel0 %08x; usb3_phy_gdsc %08x phy aux %08x com_aux %08x tcsr clkref %08x; bcr usb3_phy %08x usb3_dp_phy "
	    "%08x\n", tag, a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7], a[8], a[9], a[10], a[11], a[12], a[13], a[14], a[15]);
	k[0] = rd(b); k[1] = rd(b + A_SW_RESET); k[2] = rd(b + A_PHY_CTRL); k[3] = rd(b + A_CLK_CTRL); k[4] = rd(b + A_CLK_ACTIVE);
	k[5] = rd(b + A_INTR); k[6] = rd(b + A_INTR2); k[7] = rd(b + A_INTR3); k[8] = rd(b + A_INTR4); k[9] = rd(b + A_MASK4);
	say_q("aux census %s: dp ahb: hw_version %08x sw_reset %08x phy_ctrl %08x clk_ctrl %08x clk_active %08x intr %08x (enables "
	    "%08x) intr2 %08x intr3 %08x intr4 %08x mask4 %08x\n", tag, k[0], k[1], k[2], k[3], k[4], k[5], k[5] & I_ENABLES, k[6], k[7],
	    k[8], k[9]);
	x[0] = rd(b + X_AUX); x[1] = rd(b + X_HPD_STATUS); x[2] = rd(b + X_HPD_MASK); x[3] = rd(b + X_REFTIMER);
	x[4] = rd(b + X_AUX_CTRL); x[5] = rd(b + X_AUX_TRANS); x[6] = rd(b + X_AUX_TIMEOUT); x[7] = rd(b + X_AUX_LIMITS);
	x[8] = rd(b + X_AUX_STATUS); x[9] = rd(b + X_PHY_INT_STAT);
	say_q("aux census %s: dp aux: hpd_ctrl %08x hpd_int_status %08x (state %u) hpd_mask %08x reftimer %08x aux_ctrl %08x trans_ctrl "
	    "%08x timeout %08x limits %08x aux_status %08x phy_aux_int %08x\n", tag, x[0], x[1], x[1] >> 29, x[2], x[3], x[4], x[5],
	    x[6], x[7], x[8], x[9]);
	m[0] = rd(q + QC_MODE); m[1] = rd(q + QC_SWRST); m[2] = rd(q + QC_PWRDN); m[3] = rd(q + QC_SWI); m[4] = rd(q + QC_TYPEC);
	m[5] = rd(q + QC_RSTOVRD);
	for (uint32_t i = 0; i < 10; i++) {
		p[i] = rd(q + QD_AUX_CFG0 + 4 * i) & 0xff;
	}
	p[10] = rd(q + QD_CFG) & 0xff; p[11] = rd(q + QD_CFG1) & 0xff; p[12] = rd(q + QD_PD_CTL) & 0xff; p[13] = rd(q + QD_MODE) & 0xff;
	p[14] = rd(q + QD_AUX_INTMASK) & 0xff; p[15] = rd(q + QD_AUX_INT4) & 0xff; p[16] = rd(q + QD_AUX_INT6) & 0xff;
	p[17] = rd(q + QD_STATUS) & 0xff; p[18] = rd(q + QD_STATUS8) & 0xff; p[19] = rd(q + QD_BIAS) & 0xff;
	say_q("aux census %s: qmp dp_com: mode %08x sw_reset %08x pwrdn %08x swi %08x typec %08x rst_ovrd %08x; dp_phy: cfg %02x cfg_1 %02x "
	    "pd_ctl %02x mode %02x aux_cfg %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x (kaanapali's: 00 13 a4 00 0a 26 0a 03 b7 03) "
	    "aux_mask %02x aux_int v4 %02x v6/v8 %02x status v6 %02x v8 %02x; serdes bias %02x cmn %02x c_ready %02x; %u loads\n", tag,
	    m[0], m[1], m[2], m[3], m[4], m[5], p[10], p[11], p[12], p[13], p[0], p[1], p[2], p[3], p[4], p[5], p[6], p[7], p[8], p[9],
	    p[14], p[15], p[16], p[17], p[18], p[19], rd(q + QD_CMN_STATUS) & 0xff, rd(q + QD_C_READY) & 0xff, dp->loads - l0);
	/* DP8: the PHY's AUX interrupt words in full, the serdes / PLL states of both halves, the USB3 PCS, the PIPE branch */
	m[0] = rd(q + QD_AUX_INTCLR); m[1] = rd(q + QD_AUX_INT4); m[2] = rd(q + QD_AUX_INT6); m[3] = rd(q + QD_STATUS);
	m[4] = rd(q + QD_STATUS8); m[5] = rd(q + QD_RESETSM);
	p[0] = rd(q + QD_CMN_STATUS); p[1] = rd(q + QD_C_READY); p[2] = rd(q + QU_SERDES + 0x2c8u); p[3] = rd(q + QU_SERDES + 0x2f0u);
	p[4] = rd(q + QU_SERDES + 0x0dcu); p[5] = rd(q + QU_PCS); p[6] = rd(q + QU_PCS + 0x14u); p[7] = rd(q + QU_PCS + 0x40u);
	p[8] = rd(q + QU_PCS + 0x44u); p[9] = rd(q + QC_TYPEC_PWRDN); p[10] = rd(dp->gusb + 0x70);
	say_q("aux census %s: phy irq / pll: dp_phy aux_clear %08x aux_int v4 %08x v6 %08x status v6 %08x v8 %08x; dp serdes resetsm "
	    "%08x cmn %08x c_ready %08x; usb3 serdes cmn %08x c_ready %08x bias %08x; usb3 pcs sw_reset %08x status1 %08x pwrdn %08x "
	    "start %08x; dp_com typec_pwrdn %08x; gcc usb3 pipe %08x\n", tag, m[0], m[1], m[2], m[3], m[4], m[5], p[0], p[1], p[2], p[3],
	    p[4], p[5], p[6], p[7], p[8], p[9], p[10]);
}

/* DP7: after a transfer with no status bit: its ends, then the AUX FIFO read back once (Linux's rx order, dp_aux.c:209-241) */
static void
aux_peek(const char *tag)
{
	vm_offset_t b = dp->dp;
	const uint8_t *req = dp->x_req;                                 /* DP8: the last request (was DPCD 0x000's alone) */
	uint32_t w[6], same0 = 0, same1 = 0;

	dp->peeked++;
	wr(b + X_AUX_TRANS, rd(b + X_AUX_TRANS) & ~0x200u);
	wr(b + X_AUX_DATA, 0x80000001u);                                /* INDEX_WRITE | READ, index 0 */
	for (uint32_t i = 0; i < 6; i++) {
		w[i] = rd(b + X_AUX_DATA);
	}
	for (uint32_t i = 0; i < 4; i++) {
		same0 += ((w[i] >> 8) & 0xff) == req[i];
		same1 += ((w[i + 1] >> 8) & 0xff) == req[i];
	}
	say_q("s2 aux: %s: no status bit: at the end trans_ctrl %08x aux_status %08x phy_aux_int %08x intr %08x; aux_status / "
	    "phy_aux_int first moved: %s (%u us); the AUX FIFO from index 0: %08x %08x %08x %08x %08x %08x: %s\n", tag, dp->x_trans,
	    dp->x_auxst, dp->x_phyint, dp->x_intr, dp->x_seen_us ? "yes" : "never", dp->x_seen_us ? dp->x_seen_us - 1 : 0,
	    w[0], w[1], w[2], w[3], w[4], w[5], (same0 == 4 || same1 == 4) ? "OUR REQUEST still there: nothing came back" :
	    "not our request: something came back (a reply whose status bit did not latch without its enable?)");
}

static const char *
aux_why(uint32_t st)
{
	return (st & I_NONE) ? "no status bit in 250 ms" : (st & (1u << 30)) ? "short read" : (st & (1u << 27)) ? "AUX_ERROR (PHY)" :
	       (st & (1u << 9)) ? "TIMEOUT" : (st & (1u << 12)) ? "NACK / DEFER" : (st & (1u << 6)) ? "WRONG_ADDR" :
	       (st & (1u << 15)) ? "WRONG_DATA_CNT" : (st & (1u << 18)) ? "I2C NACK" : (st & (1u << 21)) ? "I2C DEFER" :
	       (st & (1u << 24)) ? "PLL_UNLOCKED" : "other";
}

/* ---- DP8: the variants ------------------------------------------------------------------------------------------- */
static char
aux_code(uint32_t st)
{
	return st == 0 ? 'D' : (st & I_NONE) ? 'Z' : (st & (1u << 30)) ? 'S' : (st & I_AUXERR) ? 'E' : (st & (1u << 9)) ? 'T' :
	       (st & (1u << 12)) ? 'N' : (st & (1u << 6)) ? 'A' : 'O';
}

/* drm_dp_dpcd_access's loop (drm_dp_helper.c:620-645) on one native read: up to `tries` transfers, 500 us before a retry
 * unless the last one timed out (AUX_RETRY_INTERVAL :562); stops at DONE or at "no status" (DP7's own ladder takes that) */
static uint32_t
aux_drm(uint32_t addr, uint8_t *buf, uint32_t len, uint32_t tries)
{
	uint32_t st = 0;

	for (uint32_t i = 0; i < tries; i++) {
		if (i > 0 && !(st & (1u << 9))) {
			delay(500);
		}
		st = aux_xfer(true, true, addr, buf, len);
		if (dp->l_n < V_LOG) {
			dp->l_us[dp->l_n] = (uint16_t)(dp->x_us > 0xffffu ? 0xffffu : dp->x_us);
			dp->l_st[dp->l_n] = (uint8_t)aux_code(st);
			dp->l_p0[dp->l_n] = (uint8_t)dp->x_phy0;
			dp->l_p1[dp->l_n] = (uint8_t)dp->x_phy2;
		}
		dp->l_n++;
		if (st == 0 || (st & I_NONE)) {
			break;
		}
	}
	return st;
}

/* one variant: Linux's drm_dp_dpcd_read (the throw-away 1-byte read of 0x102 first, :748-757), then 0x000-0x00f; logged */
static uint32_t
aux_ladder(const char *v, uint32_t tries, uint8_t *c)
{
	uint8_t one = 0;
	uint32_t st, n0 = dp->xfers;
	uint16_t *u = dp->l_us;
	uint8_t *s = dp->l_st, *a = dp->l_p0, *z = dp->l_p1;

	dp->l_n = 0;
	bzero(u, sizeof(dp->l_us));
	bzero(s, sizeof(dp->l_st));
	bzero(a, sizeof(dp->l_p0));
	bzero(z, sizeof(dp->l_p1));
	st = aux_drm(0x102, &one, 1, tries);
	if (st == 0) {
		st = aux_drm(0x000, c, 16, tries);
	}
	say_q("s2 aux %s: %s after %u transfers (0x102 reads %02x); first %u as us/code/phy aux_int at the end-after the clear (code D done "
	    "E AUX_ERROR T timeout N nack/defer Z no status): %u/%c/%02x-%02x %u/%c/%02x-%02x %u/%c/%02x-%02x %u/%c/%02x-%02x "
	    "%u/%c/%02x-%02x %u/%c/%02x-%02x %u/%c/%02x-%02x %u/%c/%02x-%02x\n", v, st ? aux_why(st) : "OK", dp->xfers - n0, one,
	    dp->l_n < V_LOG ? dp->l_n : V_LOG, u[0], s[0] ? s[0] : '-', a[0], z[0], u[1], s[1] ? s[1] : '-', a[1], z[1], u[2],
	    s[2] ? s[2] : '-', a[2], z[2], u[3], s[3] ? s[3] : '-', a[3], z[3], u[4], s[4] ? s[4] : '-', a[4], z[4], u[5],
	    s[5] ? s[5] : '-', a[5], z[5], u[6], s[6] ? s[6] : '-', a[6], z[6], u[7], s[7] ? s[7] : '-', a[7], z[7]);
	return st;
}

/* v2: the DP PHY's own AUX interrupt clear before every GO (0x58, assumed), AUX_CFG1 0x23 then 0x1d (qmp-combo.c:3781-3793) */
static uint32_t
aux_v2(uint8_t *c)
{
	vm_offset_t q = dp->qmp;
	static const uint8_t cfg1[2] = { 0x23, 0x1d };
	uint32_t st = I_AUXERR;

	if (!dp->w_intclr) {
		dp->f_intclr = rd(q + QD_AUX_INTCLR);
		dp->w_intclr = true;                    /* (saved first: put back by the undo) */
	}
	dp->phyclr = true;
	for (uint32_t k = 0; k < 2 && st != 0 && !(st & I_NONE); k++) {
		wr(q + QD_AUX_CFG0 + 4, cfg1[k]);
		say_q("s2 aux v2: dp_phy aux_clear (found %08x) pulsed 1f 9f 0 before every GO; aux_cfg1 %02x (reads %02x)\n", dp->f_intclr,
		    cfg1[k], rd(q + QD_AUX_CFG0 + 4) & 0xff);
		st = aux_ladder(k == 0 ? "v2 (phy clear, aux_cfg1 23; 8 transfers each)" : "v2 (phy clear, aux_cfg1 1d; 8 transfers each)",
		    8, c);
	}
	if (st != 0) {
		wr(q + QD_AUX_CFG0 + 4, aux_cfg[1]);    /* kaanapali's 0x13 again for v3 */
	}
	return st;
}

/* v3: the WCD9395's analog set-up as Linux's probe / set leave it (wcd939x-usbss.c:669-691, 307-317; page 0) */
static const uint16_t wcdx_reg[6] = { 0x020, 0x025, 0x027, 0x029, 0x02b, 0x0a1 };
static const uint8_t wcdx_set[6] = { 0x09, 0x08, 0x20, 0x08, 0x20, 0xff };

static bool
wcd_linux(void)
{
	uint8_t v[6] = { 0 }, now[6] = { 0 };
	bool ok = true;

	if (!i2c_open(false)) {
		say_q("s2 aux v3: no I2C session: not run\n");
		return false;
	}
	for (uint32_t i = 0; i < 6 && ok; i++) {
		ok = wcd_rd(wcdx_reg[i], &v[i]);
	}
	if (ok) {
		memcpy(dp->f_wcdx, v, sizeof(v));
		dp->wcdx_mask = 0;
		dp->w_wcdx = true;                      /* every register above saved first */
		for (uint32_t i = 0; i < 6 && ok; i++) {
			if ((v[i] & wcdx_set[i]) != wcdx_set[i]) {
				dp->wcdx_mask |= (uint8_t)(1u << i);
				ok = wcd_wr(wcdx_reg[i], v[i] | wcdx_set[i]);
			}
		}
		for (uint32_t i = 0; i < 6; i++) {
			(void)wcd_rd(wcdx_reg[i], &now[i]);
		}
	}
	i2c_close();
	say_q("s2 aux v3: wcd9395 as Linux leaves it: 020 %02x->%02x 025 %02x->%02x 027 %02x->%02x 029 %02x->%02x 02b %02x->%02x "
	    "0a1 %02x->%02x (written %#x)%s\n", v[0], now[0], v[1], now[1], v[2], now[2], v[3], now[3], v[4], now[4], v[5], now[5],
	    dp->wcdx_mask, ok ? "" : ": FAILED");
	return ok;
}

static bool
s2_aux(void)
{
	vm_offset_t b = dp->dp, q = dp->qmp;
	uint8_t c[16];
	uint32_t st, bad, v[6];
	const char *won;

	dp->f_auxctrl = rd(b + X_AUX_CTRL);
	dp->f_auxto = rd(b + X_AUX_TIMEOUT);
	dp->f_auxlim = rd(b + X_AUX_LIMITS);
	dp->f_swreset = rd(b + A_SW_RESET);
	dp->f_phyctrl = rd(b + A_PHY_CTRL);
	dp->f_intr = rd(b + A_INTR);
	dp->f_intr2 = rd(b + A_INTR2);
	dp->w_ctl = true;                                               /* every word above saved first */
	dp->xfers = 0;
	dp->peeked = 0;
	aux_census("found");
	/* 1. the controller as Linux's host_init (dp_display.c:465-468): SW_RESET pulse (dp_ctrl.c:251-270), AUX enabled
	 *    (dp_aux.c:89-100); the interrupt enables (dp_ctrl.c:301-310) are NOT written: completion is polled */
	wr(b + A_SW_RESET, dp->f_swreset | 1u);
	IOSleep(1);
	wr(b + A_SW_RESET, dp->f_swreset & ~1u);
	wr(b + X_AUX_TIMEOUT, 0xffff);
	wr(b + X_AUX_LIMITS, 0xffff);
	wr(b + X_AUX_CTRL, rd(b + X_AUX_CTRL) | 1u);
	say_q("s2 aux (DP7): controller hw_version %08x: sw_reset pulsed (found %08x, now %08x); aux_ctrl %08x (found %08x) timeout %08x "
	    "limits %08x (found %08x %08x); intr %08x (found %08x)\n", rd(b), dp->f_swreset, rd(b + A_SW_RESET), rd(b + X_AUX_CTRL),
	    dp->f_auxctrl, rd(b + X_AUX_TIMEOUT), rd(b + X_AUX_LIMITS), dp->f_auxto, dp->f_auxlim, rd(b + A_INTR), dp->f_intr);
	/* 2. msm_dp_ctrl_phy_init (dp_ctrl.c:2027-2044): the DP PHY reset pulse FIRST (DP6 had it after the PHY's AUX setup) */
	wr(b + A_PHY_CTRL, 0x5);                                        /* SW_RESET | SW_RESET_PLL (dp_reg.h:20-22) */
	IOSleep(1);
	wr(b + A_PHY_CTRL, 0);
	v[0] = rd(q + QD_PD_CTL) & 0xff;
	v[1] = rd(q + QD_AUX_CFG0 + 4) & 0xff;
	v[2] = rd(q + QD_AUX_CFG0 + 8) & 0xff;
	v[3] = rd(q + QD_AUX_CFG0 + 0x14) & 0xff;
	v[4] = rd(q + QD_AUX_INTMASK) & 0xff;
	v[5] = rd(q + QD_BIAS) & 0xff;
	say_q("s2 aux: phy_ctrl pulsed (5, 1 ms, 0; found %08x, now %08x); dp_phy right after it: pd_ctl %02x aux_cfg1 %02x cfg2 %02x "
	    "cfg5 %02x aux_mask %02x bias %02x (the phy step wrote 67 13 a4 26 1f 17): %s\n", dp->f_phyctrl, rd(b + A_PHY_CTRL), v[0],
	    v[1], v[2], v[3], v[4], v[5], (v[0] == 0x67 && v[1] == 0x13 && v[2] == 0xa4 && v[3] == 0x26) ? "kept (the pulse leaves them)" :
	    "RESET BY THE PULSE (DP6's order lost the AUX setup)");
	{
		static const uint8_t com[6] = { QC_MODE, QC_SWRST, QC_PWRDN, QC_SWI, QC_TYPEC, QC_RSTOVRD };
		uint32_t now[6], diff = 0;

		for (uint32_t i = 0; i < 6; i++) {
			now[i] = rd(q + com[i]);
			diff |= (now[i] != dp->e_com[i]) << i;
		}
		if (diff != 0) {
			/* DP_COM moved too: the phy step's DP_COM writes again (qmp_combo_com_init order, qmp-combo.c:4196-4265) */
			wr(q + QC_PWRDN, dp->e_com[2]);
			wr(q + QC_RSTOVRD, now[5] | 3u);
			wr(q + QC_TYPEC, dp->e_com[4]);
			wr(q + QC_MODE, dp->e_com[0]);
			wr(q + QC_RSTOVRD, dp->e_com[5]);
			wr(q + QC_SWI, dp->e_com[3]);
			wr(q + QC_SWRST, dp->e_com[1]);
		}
		say_q("s2 aux: dp_com after the pulse: mode %08x sw_reset %08x pwrdn %08x swi %08x typec %08x rst_ovrd %08x: moved %#x%s\n",
		    now[0], now[1], now[2], now[3], now[4], now[5], diff, diff ? " (MOVED: written again as the phy step left it, now mode "
		    "and typec read back below in the census)" : " (as the phy step left it)");
	}
	/* 3. then phy_init's AUX part (qmp_combo_dp_init -> qmp_v4_dp_aux_init, qmp-combo.c:4339-4357, 3795-3821), read back */
	bad = qmp_aux_init(q);
	say_q("s2 aux: qmp_v4_dp_aux_init after the pulse: pd_ctl %02x bias %02x aux_mask %02x, %u readback differences\n",
	    rd(q + QD_PD_CTL) & 0xff, rd(q + QD_BIAS) & 0xff, rd(q + QD_AUX_INTMASK) & 0xff, bad);
	aux_census("ready");
	if (bad != 0) {
		say_q("s2 aux: the DP PHY does not keep its AUX setup: stop\n");
		return false;
	}
	/* DP8 v1: Linux's own policy (drm_dp_dpcd_read: the 0x102 probe, then 0x000; 32 transfers each, 500 us apart) */
	dp->phyclr = false;
	won = "v1";
	st = aux_ladder("v1 (Linux's policy: 0x102 probe then 0x000, 32 transfers each, 500 us apart)", 32, c);
	if (st != 0 && !(st & I_NONE)) {
		aux_census("v1 failed");
		won = "v2";
		st = aux_v2(c);
		if (st != 0 && !(st & I_NONE)) {
			won = "v3";
			st = wcd_linux() ? aux_ladder("v3 (wcd9395 as Linux + phy clear, aux_cfg1 13; 16 transfers each)", 16, c) : st;
		}
	}
	if (st & I_NONE) {
		aux_census("no status");
		aux_peek("the last transfer");
		/* msm_dp_aux_reset (dp_aux.c:75-87): AUX_CTRL RESET pulse, then one more try */
		v[0] = rd(b + X_AUX_CTRL);
		wr(b + X_AUX_CTRL, v[0] | AUX_CTRL_RESET);
		IOSleep(1);
		wr(b + X_AUX_CTRL, v[0] & ~AUX_CTRL_RESET);
		say_q("s2 aux: aux_ctrl reset pulsed (%08x, %08x during, now %08x): one more try\n", v[0], v[0] | AUX_CTRL_RESET,
		    rd(b + X_AUX_CTRL));
		st = aux_try(true, true, 0x000, c, 16);
		if (st & I_NONE) {
			aux_peek("dpcd 0x000 after the aux reset");
		}
	}
	if (st & I_NONE) {
		/* last resort, NOT Linux's USB-C path (there the controller's HPD block stays off: only the aux-hpd bridge after it
		 * gets hpd_enable; dp_display.c:1581-1597, 1812-1832): the HPD block on as msm_dp_aux_hpd_enable (dp_aux.c:596-609:
		 * REFTIMER enable bit 16, HPD_CTRL enable), no HPD interrupt mask; its state watched 500 ms; one more try */
		uint32_t s = 0;

		dp->f_hpdctrl = rd(b + X_AUX);
		dp->f_reftimer = rd(b + X_REFTIMER);
		dp->w_hpd = true;
		wr(b + X_REFTIMER, dp->f_reftimer | (1u << 16));
		wr(b + X_AUX, 1u);
		for (uint32_t t = 0; t < 50; t++) {
			s = rd(b + X_HPD_STATUS);
			if ((s >> 29) == 2) {                           /* CONNECTED (dp_reg.h:83) */
				break;
			}
			IOSleep(10);
		}
		say_q("s2 aux: hpd block on (hpd_ctrl %08x -> %08x, reftimer %08x -> %08x): hpd_int_status %08x (state %u%s): one more try\n",
		    dp->f_hpdctrl, rd(b + X_AUX), dp->f_reftimer, rd(b + X_REFTIMER), s, s >> 29,
		    (s >> 29) == 2 ? ", connected" : ", NOT connected: the controller sees no HPD");
		st = aux_try(true, true, 0x000, c, 16);
		if (st & I_NONE) {
			aux_peek("dpcd 0x000 with the hpd block on");
		}
	}
	if (st) {
		say_q("s2 aux: dpcd 0x000 read FAILED (intr %08x: %s; last raw intr %08x aux_status %08x phy_aux_int %08x trans_ctrl %08x; "
		    "%u transfers, %u FIFO read-backs)\n", st, aux_why(st), dp->x_intr, dp->x_auxst, dp->x_phyint, dp->x_trans, dp->xfers,
		    dp->peeked);
		if (!(st & I_NONE)) {
			aux_census("failed");
		}
		return false;
	}
	say_q("s2 aux: dpcd 0x000 read OK after %u transfer%s (status DONE, aux_status %08x; variant %s%s)\n", dp->xfers,
	    dp->xfers == 1 ? "" : "s", dp->x_auxst, won, dp->peeked ? ", after DP7's no-status ladder" : "");
	say_q("s2 aux: dpcd 0x000-0x00f: %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x\n", c[0], c[1],
	    c[2], c[3], c[4], c[5], c[6], c[7], c[8], c[9], c[10], c[11], c[12], c[13], c[14], c[15]);
	say_q("s2 aux: DPCD rev %u.%u, max link rate %#x (%u Mbit/s a lane), %u lanes%s%s, downspread %u, downstream port %u, "
	    "training aux interval %u, extended caps %u\n", c[0] >> 4, c[0] & 0xf, c[1], c[1] * 270, c[2] & 0x1f,
	    (c[2] & 0x40) ? ", TPS3" : "", (c[2] & 0x80) ? ", enhanced framing" : "", c[3] & 1, c[5] & 1, c[14] & 0x7f, c[14] >> 7);
	memcpy(dp->dpcd, c, sizeof(dp->dpcd));          /* DP9: S3's caps */
	dpcd_status("plug");
	return true;
}

static void
s2_aux_undo(void)
{
	vm_offset_t b = dp->dp;
	uint32_t i1, i2;
	bool pc = false, sr = false;

	if (dp->w_wcdx) {                                               /* DP8: v3's WCD9395 bits (written last) first */
		bool open = i2c_open(false);

		for (uint32_t i = 6; open && i-- > 0;) {
			if (dp->wcdx_mask & (1u << i)) {
				(void)wcd_wr(wcdx_reg[i], dp->f_wcdx[i]);
			}
		}
		if (open) {
			i2c_close();
		}
		say_q("s2 undo aux: wcd9395 020 025 027 029 02b 0a1 %s %02x %02x %02x %02x %02x %02x (written %#x)\n", open ? "back to" :
		    "NOT put back (no I2C session; a plug-out does not reset them) from", dp->f_wcdx[0], dp->f_wcdx[1], dp->f_wcdx[2],
		    dp->f_wcdx[3], dp->f_wcdx[4], dp->f_wcdx[5], dp->wcdx_mask);
		dp->w_wcdx = false;
	}
	if (dp->w_intclr) {                                             /* DP8: v2's PHY-side clear register as found */
		wr(dp->qmp + QD_AUX_INTCLR, dp->f_intclr);
		say_q("s2 undo aux: dp_phy aux_clear %08x (found %08x)\n", rd(dp->qmp + QD_AUX_INTCLR), dp->f_intclr);
		dp->w_intclr = false;
	}
	dp->phyclr = false;
	if (dp->w_hpd) {                                                /* DP7: the HPD block (last resort, written last) first */
		wr(b + X_AUX, dp->f_hpdctrl);
		wr(b + X_REFTIMER, dp->f_reftimer);
		say_q("s2 undo aux: hpd_ctrl %08x reftimer %08x (found %08x %08x)\n", rd(b + X_AUX), rd(b + X_REFTIMER), dp->f_hpdctrl,
		    dp->f_reftimer);
		dp->w_hpd = false;
	}
	wr(b + X_AUX_CTRL, rd(b + X_AUX_CTRL) & ~1u);
	wr(b + X_AUX_TIMEOUT, dp->f_auxto);
	wr(b + X_AUX_LIMITS, dp->f_auxlim);
	wr(b + X_AUX_CTRL, dp->f_auxctrl);
	if (dp->w_ctl) {                                                /* DP7: the two pulses' registers as found */
		if (rd(b + A_PHY_CTRL) != dp->f_phyctrl) {
			wr(b + A_PHY_CTRL, dp->f_phyctrl);
			pc = true;
		}
		if (rd(b + A_SW_RESET) != dp->f_swreset) {
			wr(b + A_SW_RESET, dp->f_swreset);
			sr = true;
		}
		dp->w_ctl = false;
	}
	i1 = rd(b + A_INTR) & I_ENABLES;
	i2 = rd(b + A_INTR2);
	say_q("s2 undo aux: aux_ctrl %08x timeout %08x limits %08x (found %08x %08x %08x); phy_ctrl %08x%s sw_reset %08x%s (found %08x "
	    "%08x); interrupt enables %08x, intr2 %08x (found %08x, %08x: %s; never written)\n", rd(b + X_AUX_CTRL), rd(b + X_AUX_TIMEOUT),
	    rd(b + X_AUX_LIMITS), dp->f_auxctrl, dp->f_auxto, dp->f_auxlim, rd(b + A_PHY_CTRL), pc ? " (put back)" : "",
	    rd(b + A_SW_RESET), sr ? " (put back)" : "", dp->f_phyctrl, dp->f_swreset, i1, i2, dp->f_intr & I_ENABLES, dp->f_intr2,
	    (i1 == (dp->f_intr & I_ENABLES)) ? "same" : "DIFFER (the sw reset?)");
}

/* ---- DPA1 (icedpa 0x01): a CTA-861 extension's audio side; read only, no MMIO, no dp (QEMU runs it on a sample). Facts:
 * CTA-861 -- byte 2 the detailed timings' offset, byte 3 bit 6 basic audio (2-channel LPCM 32 / 44.1 / 48 kHz); data
 * blocks tag << 5 | length: 1 audio (3-byte short audio descriptors: format << 3 | channels - 1, the rate bits 32 44.1 48
 * 88.2 96 176.4 192 kHz, LPCM's 16 / 20 / 24-bit bits or a compressed format's max bit rate / 8 kHz), 3 vendor (OUI
 * 000c03: HDMI 1.4 VSDB), 4 speaker allocation (FL/FR LFE FC RL/RR RC FLC/FRC RLC/RRC) */
static const char *const dpa_fmt[16] = { "fmt0", "LPCM", "AC-3", "MPEG-1", "MP3", "MPEG-2", "AAC", "DTS", "ATRAC", "DSD",
	                                  "E-AC-3", "DTS-HD", "MAT", "DST", "WMA-Pro", "ext" };
static const char *const dpa_rate[7] = { "32", "44.1", "48", "88.2", "96", "176.4", "192" };
static const char *const dpa_spk[7] = { "FL/FR", "LFE", "FC", "RL/RR", "RC", "FLC/FRC", "RLC/RRC" };

#define DPA_CAT(...) do { \
	if (sn < sizeof(s) - 1) { \
	        int r_ = snprintf(s + sn, sizeof(s) - sn, __VA_ARGS__); \
	        sn = r_ < 0 ? sn : MIN((uint32_t)sizeof(s) - 1, sn + (uint32_t)r_); \
	} \
} while (0)

/* returns true when the block offers 2-channel LPCM at 48 kHz, 16 bit (basic audio, or a short audio descriptor) */
static bool
dpa_cta(const uint8_t *x, const char *tag, uint32_t blk, bool talk)
{
	uint32_t end = x[2] >= 4 && x[2] <= 127 ? x[2] : 4, nsad = 0, sn = 0, spk = ~0u;
	bool basic = (x[3] >> 6) & 1, lpcm = false, hdmi = false;
	char s[400];

	s[0] = 0;
	if (x[0] != 0x02) {
		if (talk) {
			say_q("dpa caps (%s): extension %u tag %02x: not CTA-861, no audio side\n", tag, blk, x[0]);
		}
		return false;
	}
	for (uint32_t i = 4; i < end; i += (x[i] & 31u) + 1) {
		uint32_t t = x[i] >> 5, n = x[i] & 31u;

		if (i + n >= end) {
			DPA_CAT(" [block at %u runs past %u]", i, end);
			break;
		}
		if (t == 1) {
			for (uint32_t k = 1; k + 2 <= n; k += 3) {
				const uint8_t *d = x + i + k;
				uint32_t f = (d[0] >> 3) & 15u, ch = (d[0] & 7u) + 1;

				nsad++;
				if (f == 1 && ch >= 2 && (d[1] & 4u) && (d[2] & 1u)) {
					lpcm = true;
				}
				DPA_CAT(" [%s %uch", dpa_fmt[f], ch);
				for (uint32_t r = 0; r < 7; r++) {
					if (d[1] & (1u << r)) {
						DPA_CAT(" %s", dpa_rate[r]);
					}
				}
				if (f == 1) {
					DPA_CAT(" kHz%s%s%s bit]", (d[2] & 1u) ? " 16" : "", (d[2] & 2u) ? " 20" : "", (d[2] & 4u) ? " 24" : "");
				} else if (f >= 2 && f <= 8) {
					DPA_CAT(" kHz max %u kbit/s]", d[2] * 8u);
				} else {
					DPA_CAT(" kHz b3 %02x]", d[2]);
				}
			}
		} else if (t == 4 && n >= 1) {
			spk = x[i + 1];
		} else if (t == 3 && n >= 3 && x[i + 1] == 0x03 && x[i + 2] == 0x0c && x[i + 3] == 0x00) {
			hdmi = true;
		}
	}
	if (talk) {
		for (uint32_t l = 0; l < 4; l++) {
			const uint8_t *h = x + 32 * l;

			say_q("dpa caps (%s): CTA block %u +%03u: %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x "
			    "%02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x\n", tag, blk, 32 * l, h[0], h[1], h[2], h[3],
			    h[4], h[5], h[6], h[7], h[8], h[9], h[10], h[11], h[12], h[13], h[14], h[15], h[16], h[17], h[18], h[19], h[20],
			    h[21], h[22], h[23], h[24], h[25], h[26], h[27], h[28], h[29], h[30], h[31]);
		}
		say_q("dpa caps (%s): CTA block %u revision %u: basic audio %s, underscan %u, YCbCr 4:4:4 %u 4:2:2 %u; %u short audio "
		    "descriptor%s:%s\n", tag, blk, x[1], basic ? "YES" : "no", x[3] >> 7, (x[3] >> 5) & 1, (x[3] >> 4) & 1, nsad,
		    nsad == 1 ? "" : "s", nsad ? s : " none");
		sn = 0;
		s[0] = 0;
		for (uint32_t b = 0; spk != ~0u && b < 7; b++) {
			if (spk & (1u << b)) {
				DPA_CAT(" %s", dpa_spk[b]);
			}
		}
		say_q("dpa caps (%s): CTA block %u: speaker allocation%s; HDMI VSDB (000c03) %s; verdict: LPCM 2 ch 48 kHz 16 bit %s\n",
		    tag, blk, spk == ~0u ? " none" : s, hdmi ? "present" : "ABSENT (a DVI sink to an HDMI source: no audio)",
		    (basic || lpcm) ? "OFFERED" : "NOT offered");
	}
	return basic || lpcm;
}

/* the sample block QEMU's bar parses (icedpa 0x01 there): basic audio, LPCM 2 ch 32 / 44.1 / 48 kHz 16 / 20 / 24 bit, FL/FR,
 * VICs 16 4 3, an HDMI VSDB; not a sink's */
static const uint8_t dpa_sample[128] = { 0x02, 0x03, 0x16, 0x71, 0x23, 0x09, 0x07, 0x07, 0x83, 0x01, 0x00, 0x00, 0x43, 0x10,
	                                0x04, 0x03, 0x65, 0x03, 0x0c, 0x00, 0x10, 0x00 };

/* 16 bytes of EDID block `blk` at `off`: segment pointer (blocks 2-3), the offset, then the read (I2C-over-AUX) */
static uint32_t
edid16(uint32_t blk, uint32_t off, uint8_t *to)
{
	uint8_t seg = (uint8_t)(blk / 2), o = (uint8_t)((blk & 1) * 128 + off);
	uint32_t st;

	for (uint32_t i = 0; i < 4; i++) {
		st = seg ? aux_xfer(false, false, 0x30, &seg, 1) : 0;
		st = st ? st : aux_xfer(false, false, 0x50, &o, 1);
		st = st ? st : aux_xfer(false, true, 0x50, to, 16);
		if (st == 0 || !(st & (1u << 9 | 1u << 21 | I_AUXERR | 1u << 31))) {
			return st;
		}
		IOSleep(2);
	}
	return st;
}

static bool
s2_edid(void)
{
	uint8_t *e = dp->edid;
	uint32_t blocks = 1, st;
	char name[14] = { 0 };

	for (uint32_t blk = 0; blk < blocks && blk < 4; blk++) {
		uint8_t sum = 0;

		for (uint32_t off = 0; off < 128; off += 16) {
			if ((st = edid16(blk, off, e + 128 * blk + off)) != 0) {
				say("s2 edid: block %u offset %u FAILED (intr %08x)\n", blk, off, st);
				dp->eblocks = blk;
				return blk > 0;
			}
		}
		for (uint32_t i = 0; i < 128; i++) {
			sum += e[128 * blk + i];
		}
		if (blk == 0) {
			static const uint8_t magic[8] = { 0, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0 };
			uint8_t r[128];

			if (memcmp(e, magic, 8) != 0) {
				say("s2 edid: block 0 has no EDID header: %02x %02x %02x %02x %02x %02x %02x %02x\n", e[0], e[1], e[2], e[3], e[4],
				    e[5], e[6], e[7]);
				return false;
			}
			blocks = 1 + (e[126] > 3 ? 3 : e[126]);
			memcpy(r, e, 128);
			memset(r + 12, 0, 4);                           /* the serial number: not recorded */
			for (uint32_t d = 54; d < 126; d += 18) {
				if (r[d] == 0 && r[d + 1] == 0 && (r[d + 3] == 0xff || r[d + 3] == 0xfe)) {
					memset(r + d + 5, 0, 13);       /* serial / free-text descriptors: not recorded */
				} else if (r[d] == 0 && r[d + 1] == 0 && r[d + 3] == 0xfc) {
					for (uint32_t k = 0; k < 13 && r[d + 5 + k] != 0x0a; k++) {
						name[k] = (char)(r[d + 5 + k] >= 0x20 && r[d + 5 + k] < 0x7f ? r[d + 5 + k] : '?');
					}
				}
			}
			memcpy(dp->mon, name, sizeof(dp->mon));         /* DPA3: the device's name, if it looks real */
			dp->mon[sizeof(dp->mon) - 1] = 0;
			for (uint32_t l = 0; l < 4; l++) {
				const uint8_t *x = r + 32 * l;

				say("s2 edid: block 0 +%03u: %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x "
				    "%02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x\n", 32 * l, x[0], x[1], x[2], x[3],
				    x[4], x[5], x[6], x[7], x[8], x[9], x[10], x[11], x[12], x[13], x[14], x[15], x[16], x[17], x[18], x[19],
				    x[20], x[21], x[22], x[23], x[24], x[25], x[26], x[27], x[28], x[29], x[30], x[31]);
			}
			say("s2 edid: %s%c%c%c product %04x, %u week %u, EDID %u.%u, %u x %u cm, name \"%s\", preferred %u x %u at %u.%02u MHz, "
			    "%u extension%s, checksum %s (serial number and 0xff / 0xfe descriptors redacted)\n", "maker ",
			    '@' + ((e[8] >> 2) & 0x1f), '@' + (((e[8] & 3) << 3) | (e[9] >> 5)), '@' + (e[9] & 0x1f), e[10] | e[11] << 8,
			    1990 + e[17], e[16], e[18], e[19], e[21], e[22], name, e[56] | (e[58] & 0xf0) << 4, e[59] | (e[61] & 0xf0) << 4,
			    (e[54] | e[55] << 8) / 100, (e[54] | e[55] << 8) % 100, e[126], e[126] == 1 ? "" : "s", sum ? "BAD" : "ok");
		} else {
			say("s2 edid: extension %u: tag %02x (%s) revision %u, checksum %s\n", blk, e[128 * blk], e[128 * blk] == 0x02 ? "CTA-861" :
			    e[128 * blk] == 0x70 ? "DisplayID" : e[128 * blk] == 0xf0 ? "block map" : "other", e[128 * blk + 1],
			    sum ? "BAD" : "ok");
		}
	}
	dp->eblocks = blocks > 4 ? 4 : blocks;
	if (dp->dpa != 0) {                             /* DPA1: the audio side of every CTA extension (printed with icedpa 0x01) */
		char tag[24];
		bool any = false;

		(void)snprintf(tag, sizeof(tag), "plug %u", dp->plugs);
		for (uint32_t b = 1; b < dp->eblocks; b++) {
			any = dpa_cta(dp->edid + 128 * b, tag, b, (dp->dpa & 1u) != 0) || any;
		}
		if ((dp->dpa & 1u) && dp->eblocks < 2) {
			say("dpa caps (%s): no extension block: an EDID 1.x base block alone declares no audio\n", tag);
		}
		dp->dpa_basic = any;
	}
	return true;
}

/* ---- DP9: stage S3 (icedp_s3=): the mode, the DP link, the controller's own test pattern; all undone ----------------- */
/* QMP DP half, kaanapali_usb3dpphy_cfg (qmp-combo.c:3349-3392): qmp_combo_offsets_v8 dp_txa 0x3400 / dp_txb 0x3800, the
 * serdes tables written at QSERDES_V6_COM offsets, the status words at the qmp_v8_usb3phy_regs_layout ones (:259-282) */
#define QD_TXA          0x3400u
#define QD_TXB          0x3800u
#define QT_EMP          0x00cu                  /* QSERDES_V6/V8_TX_TX_EMP_POST1_LVL */
#define QT_DRV          0x014u
#define QT_BIAS         0x054u                  /* TRANSCEIVER_BIAS_EN */
#define QT_HIGHZ        0x058u                  /* HIGHZ_DRVR_EN */
#define QT_POL          0x05cu
#define QD_VCO_DIV      (QD_PHY + 0x70u)        /* QSERDES_V6_DP_PHY_VCO_DIV */
#define QD_LANE01       (QD_PHY + 0x78u)        /* QSERDES_V4_DP_PHY_TX0_TX1_LANE_CTL */
#define QD_LANE23       (QD_PHY + 0x9cu)
#define QS_RESETSM      0x118u
#define QS_CMN          0x2c8u                  /* QSERDES_V8_COM_CMN_STATUS */
#define QS_C_READY      0x2f0u
/* the controller's link block (link_base, dp_reg.h:123-194) and p0 block (pixel_base, :334-364) */
#define L_STATE         0x004u
#define L_CONFIG        0x008u
#define L_MVID          0x010u
#define L_NVID          0x018u
#define L_TOTAL         0x01cu
#define L_START         0x020u
#define L_SYNC          0x024u
#define L_ACTIVE        0x028u
#define L_MISC          0x02cu
#define L_VB            0x030u
#define L_VB2           0x034u
#define L_LANEMAP       0x038u
#define L_READY         0x040u
#define L_TU            0x04cu
#define P_BIST          0x000u
#define P_TE            0x010u
#define P_INTF          0x014u
#define P_TPG           0x060u
#define P_TPGCFG        0x064u
#define P_DTO           0x07cu

static const uint32_t rate_khz[3] = { 162000, 270000, 540000 };
static const uint8_t rate_bw[3] = { 0x06, 0x0a, 0x14 };
static const uint8_t rate_vco[3] = { 1, 1, 2 };                 /* qmp_v3_configure_dp_clocks (:3691-3725) */
static const uint32_t rate_px[3] = { 810000, 1350000, 1350000 }; /* the PHY's vco_div clock, kHz (:5029-5049) */

/* qmp_v6_n4_dp_serdes_tbl (:1478-1501), then qmp_v6_dp_serdes_tbl_rbr / _hbr / _hbr2 (:1637-1671) */
static const uint16_t sd_off[22] = { 0x17c, 0x110, 0x0e4, 0x0e0, 0x0e8, 0x164, 0x0f4, 0x078, 0x074, 0x070, 0x088, 0x090, 0x094,
	                             0x174, 0x0a0, 0x0a4, 0x140, 0x0bc, 0x07c, 0x13c, 0x0dc, 0x170 };
static const uint8_t sd_val[22] = { 0x15, 0x3b, 0x02, 0x0c, 0x06, 0x30, 0x07, 0x36, 0x16, 0x06, 0x34, 0x00, 0xc0, 0x12, 0x3f, 0x00,
	                            0x00, 0x0a, 0x14, 0x00, 0x17, 0x0f };
static const uint16_t sr_off[9] = { 0x03c, 0x088, 0x094, 0x098, 0x080, 0x084, 0x120, 0x058, 0x05c };
static const uint8_t sr_val[3][9] = { { 0x05, 0x34, 0xc0, 0x0b, 0x37, 0x04, 0x04, 0x71, 0x0c },
	                              { 0x03, 0x34, 0xc0, 0x0b, 0x07, 0x07, 0x08, 0x71, 0x0c },
	                              { 0x01, 0x46, 0x00, 0x05, 0x0f, 0x0e, 0x08, 0x97, 0x10 } };
/* qmp_v6_dp_tx_tbl (:1535-1547), both lanes' tx blocks */
static const uint8_t tx_off[11] = { 0xc8, 0x20, 0x2c, 0x08, 0x1c, 0xc0, 0x60, 0xc4, 0x3c, 0x40, 0x24 };
static const uint8_t tx_val[11] = { 0x40, 0x30, 0x3b, 0x0f, 0x03, 0x0f, 0x00, 0x00, 0x0c, 0x0c, 0x04 };
/* swing / pre-emphasis [v][p]: qmp_dp_v6_*_hbr_rbr (:2462-2474) and qmp_dp_v5_*_hbr3_hbr2 (:2434-2446) */
static const uint8_t sw_tab[2][4][4] = { { { 0x27, 0x2f, 0x36, 0x3f }, { 0x31, 0x3e, 0x3f, 0xff }, { 0x36, 0x3f, 0xff, 0xff },
	                                   { 0x3f, 0xff, 0xff, 0xff } },
	                                 { { 0x22, 0x32, 0x36, 0x3a }, { 0x29, 0x39, 0x3f, 0xff }, { 0x30, 0x3f, 0xff, 0xff },
	                                   { 0x3f, 0xff, 0xff, 0xff } } };
static const uint8_t pe_tab[2][4][4] = { { { 0x20, 0x2d, 0x34, 0x3a }, { 0x20, 0x2e, 0x35, 0xff }, { 0x20, 0x2e, 0xff, 0xff },
	                                   { 0x22, 0xff, 0xff, 0xff } },
	                                 { { 0x20, 0x2c, 0x35, 0x3b }, { 0x22, 0x2e, 0x36, 0xff }, { 0x22, 0x31, 0xff, 0xff },
	                                   { 0x24, 0xff, 0xff, 0xff } } };

/* built-in timings for EDID standard / established timings and CTA VICs (VESA DMT, CTA-861: facts) */
static const struct icedp_bt {
	uint16_t w, h, ht, vt, hfp;
	uint8_t hsw, vfp, vsw, fl, vic;
	uint32_t khz;
} bt[] __attribute__((section("__DATA,__const"))) = {
	{ 640, 480, 800, 525, 16, 96, 10, 2, 3, 1, 25175 }, { 720, 400, 900, 449, 18, 108, 12, 2, 1, 0, 28322 },
	{ 720, 480, 858, 525, 16, 62, 9, 6, 3, 2, 27000 }, { 720, 576, 864, 625, 12, 64, 5, 5, 3, 17, 27000 },
	{ 800, 600, 1056, 628, 40, 128, 1, 4, 0, 0, 40000 }, { 1024, 768, 1344, 806, 24, 136, 3, 6, 3, 0, 65000 },
	{ 1280, 720, 1650, 750, 110, 40, 5, 5, 0, 4, 74250 }, { 1280, 720, 1980, 750, 440, 40, 5, 5, 0, 19, 74250 },
	{ 1280, 800, 1680, 831, 72, 128, 3, 6, 1, 0, 83500 }, { 1280, 1024, 1688, 1066, 48, 112, 1, 3, 0, 0, 108000 },
	{ 1360, 768, 1792, 795, 64, 112, 3, 6, 0, 0, 85500 }, { 1366, 768, 1792, 798, 70, 143, 3, 3, 0, 0, 85500 },
	{ 1440, 900, 1904, 934, 80, 152, 3, 6, 1, 0, 106500 }, { 1600, 900, 1800, 1000, 24, 80, 1, 3, 0, 0, 108000 },
	{ 1680, 1050, 2240, 1089, 104, 176, 3, 6, 1, 0, 146250 }, { 1920, 1080, 2200, 1125, 88, 44, 4, 5, 0, 16, 148500 },
	{ 1920, 1080, 2640, 1125, 528, 44, 4, 5, 0, 31, 148500 }, { 1920, 1080, 2200, 1125, 88, 44, 4, 5, 0, 34, 74250 },
	{ 1920, 1200, 2080, 1235, 48, 32, 3, 6, 2, 0, 154000 }, { 3840, 2160, 4400, 2250, 176, 88, 8, 10, 0, 95, 297000 },
};
#define BT_N            (sizeof(bt) / sizeof(bt[0]))

/* TU rows Linux's _dp_ctrl_calc_tu gives where it moderates the boundary (dp_ctrl.c:977-1310 run on the host: numbers only) */
static const struct icedp_tu {
	uint32_t khz;
	uint16_t w, ht, delay;
	uint8_t ri, ln, tu, vb, lo, up, dn;
} tu_fact[] __attribute__((section("__DATA,__const"))) = {
	{ 25175, 640, 800, 60, 0, 1, 48, 23, 22, 6, 1 },
	{ 25175, 640, 800, 77, 0, 2, 48, 12, 11, 3, 4 },
	{ 25175, 640, 800, 90, 0, 4, 48, 6, 5, 5, 2 },
	{ 25175, 640, 800, 101, 1, 1, 48, 14, 13, 5, 2 },
	{ 25175, 640, 800, 108, 1, 2, 48, 7, 6, 6, 1 },
	{ 25175, 640, 800, 122, 1, 4, 48, 4, 3, 3, 4 },
	{ 25175, 640, 800, 182, 2, 1, 60, 9, 8, 8, 7 },
	{ 25175, 640, 800, 208, 2, 2, 60, 5, 4, 4, 11 },
	{ 25175, 640, 800, 210, 2, 4, 60, 3, 2, 2, 13 },
	{ 28322, 720, 900, 101, 1, 2, 48, 8, 7, 5, 2 },
	{ 28322, 720, 900, 105, 1, 4, 48, 4, 3, 6, 1 },
	{ 28322, 720, 900, 149, 2, 1, 60, 10, 9, 3, 2 },
	{ 28322, 720, 900, 154, 2, 2, 60, 5, 4, 4, 1 },
	{ 28322, 720, 900, 175, 2, 4, 60, 3, 2, 2, 3 },
	{ 27000, 720, 858, 159, 2, 4, 39, 2, 1, 1, 1 },
	{ 27000, 720, 864, 159, 2, 4, 39, 2, 1, 1, 1 },
	{ 65000, 1024, 1344, 43, 0, 2, 43, 27, 26, 14, 15 },
	{ 65000, 1024, 1344, 61, 0, 4, 57, 18, 17, 5, 6 },
	{ 65000, 1024, 1344, 54, 1, 4, 33, 7, 6, 1, 6 },
	{ 65000, 1024, 1344, 80, 2, 2, 44, 9, 8, 1, 7 },
	{ 65000, 1024, 1344, 92, 2, 4, 44, 5, 4, 1, 15 },
	{ 74250, 1280, 1650, 76, 2, 1, 51, 22, 21, 9, 11 },
	{ 74250, 1280, 1650, 108, 2, 4, 61, 7, 6, 2, 3 },
	{ 74250, 1280, 1980, 76, 2, 1, 51, 22, 21, 9, 11 },
	{ 74250, 1280, 1980, 108, 2, 4, 61, 7, 6, 2, 3 },
	{ 83500, 1280, 1680, 22, 0, 2, 39, 31, 30, 14, 1 },
	{ 83500, 1280, 1680, 51, 0, 4, 39, 16, 15, 10, 11 },
	{ 83500, 1280, 1680, 23, 1, 1, 31, 30, 29, 9, 4 },
	{ 83500, 1280, 1680, 49, 1, 2, 46, 22, 21, 9, 2 },
	{ 83500, 1280, 1680, 68, 1, 4, 31, 8, 7, 11, 15 },
	{ 83500, 1280, 1680, 63, 2, 1, 43, 21, 20, 7, 10 },
	{ 83500, 1280, 1680, 84, 2, 2, 31, 8, 7, 11, 15 },
	{ 83500, 1280, 1680, 101, 2, 4, 46, 6, 5, 5, 6 },
	{ 85500, 1360, 1792, 58, 1, 4, 36, 9, 8, 15, 4 },
	{ 85500, 1360, 1792, 74, 2, 2, 36, 9, 8, 15, 4 },
	{ 85500, 1360, 1792, 75, 2, 4, 32, 4, 3, 12, 1 },
	{ 85500, 1366, 1792, 47, 0, 4, 33, 14, 13, 9, 10 },
	{ 85500, 1366, 1792, 55, 1, 4, 32, 8, 7, 11, 2 },
	{ 85500, 1366, 1792, 64, 2, 2, 31, 8, 7, 3, 2 },
	{ 85500, 1366, 1792, 75, 2, 4, 32, 4, 3, 12, 1 },
	{ 106500, 1440, 1904, 13, 0, 2, 32, 33, 32, 6, 5 },
	{ 106500, 1440, 1904, 32, 0, 4, 38, 20, 19, 1, 3 },
	{ 106500, 1440, 1904, 40, 1, 2, 49, 30, 29, 7, 5 },
	{ 106500, 1440, 1904, 48, 1, 4, 40, 13, 12, 2, 13 },
	{ 106500, 1440, 1904, 41, 2, 1, 31, 19, 18, 14, 1 },
	{ 106500, 1440, 1904, 61, 2, 2, 40, 13, 12, 2, 13 },
	{ 106500, 1440, 1904, 67, 2, 4, 40, 7, 6, 1, 14 },
	{ 148500, 1920, 2200, 31, 1, 4, 31, 14, 13, 1, 4 },
	{ 148500, 1920, 2200, 38, 2, 2, 31, 14, 13, 1, 4 },
	{ 148500, 1920, 2200, 55, 2, 4, 39, 9, 8, 1, 3 },
	{ 148500, 1920, 2640, 31, 1, 4, 31, 14, 13, 1, 4 },
	{ 148500, 1920, 2640, 38, 2, 2, 31, 14, 13, 1, 4 },
	{ 148500, 1920, 2640, 55, 2, 4, 39, 9, 8, 1, 3 },
	{ 74250, 1920, 2200, 38, 1, 2, 31, 14, 13, 1, 4 },
	{ 74250, 1920, 2200, 55, 1, 4, 39, 9, 8, 1, 3 },
	{ 74250, 1920, 2200, 62, 2, 1, 39, 17, 16, 1, 1 },
	{ 74250, 1920, 2200, 70, 2, 2, 39, 9, 8, 1, 3 },
	{ 74250, 1920, 2200, 81, 2, 4, 39, 5, 4, 1, 7 },
	{ 154000, 1920, 2080, 19, 0, 4, 35, 26, 25, 2, 1 },
	{ 154000, 1920, 2080, 19, 1, 2, 32, 29, 28, 4, 13 },
	{ 154000, 1920, 2080, 33, 1, 4, 32, 15, 14, 2, 15 },
	{ 154000, 1920, 2080, 28, 2, 1, 32, 29, 28, 4, 13 },
	{ 154000, 1920, 2080, 42, 2, 2, 32, 15, 14, 2, 15 },
	{ 154000, 1920, 2080, 57, 2, 4, 33, 8, 7, 3, 8 },
	{ 297000, 3840, 4400, 31, 2, 4, 31, 14, 13, 1, 4 },
	{ 68250, 1280, 1440, 26, 0, 2, 32, 21, 20, 6, 1 },
	{ 68250, 1280, 1440, 55, 0, 4, 32, 11, 10, 10, 13 },
	{ 68250, 1280, 1440, 32, 1, 1, 45, 35, 34, 8, 1 },
	{ 68250, 1280, 1440, 68, 2, 1, 44, 18, 17, 1, 14 },
	{ 68250, 1280, 1440, 93, 2, 2, 44, 9, 8, 8, 7 },
	{ 68250, 1280, 1440, 113, 2, 4, 44, 5, 4, 4, 11 },
};

/* ---- the write journal: every S3 register write saved first (the first value found), read back, logged; undone in reverse */
static char
blk(vm_offset_t a, uint32_t *off)
{
	const vm_offset_t b[5] = { dp->qmp, dp->cc, dp->dpl, dp->dpp0, dp->dp };
	static const uint32_t sz[5] = { 0x4000, 0xa000, 0x1000, 0x1000, 0x1000 };

	for (uint32_t i = 0; i < 5; i++) {
		if (a >= b[i] && a - b[i] < sz[i]) {
			*off = (uint32_t)(a - b[i]);
			return "qclpa"[i];
		}
	}
	*off = 0;
	return '?';
}

static void
lflush(void)
{
	if (dp->lbn) {
		say_q("s3 w %s:%s\n", dp->lg, dp->lb);
		dp->lbn = 0;
	}
}

/* the group's line first (if a write hangs the tablet, the last line names the group), its writes in one or two lines after */
static void
lgroup(const char *g)
{
	lflush();
	dp->lg = g;
	say_q("s3 %s: writing (q qmp c dispcc l link p p0 a ahb d dpcd: offset=value/read back)\n", g);
}

static void
lput(const char *fmt, uint32_t a, uint32_t b, uint32_t c)
{
	if (dp->lbn > sizeof(dp->lb) - 40) {
		lflush();
	}
	dp->lbn += (uint32_t)snprintf(dp->lb + dp->lbn, sizeof(dp->lb) - dp->lbn, fmt, a, b, c);
	if (dp->lbn >= sizeof(dp->lb)) {
		dp->lbn = sizeof(dp->lb) - 1;
	}
}

static uint32_t
jw(vm_offset_t a, uint32_t v)
{
	uint32_t i, off, rb;
	char c;

	for (i = 0; i < dp->nj && dp->j[i].a != a; i++) {
	}
	if (i == dp->nj) {
		if (i == J_MAX) {
			dp->jfull = true;                       /* not written: it could not be put back */
			return ~0u;
		}
		dp->j[i].a = a;
		dp->j[i].old = rd(a);
		dp->nj++;
	}
	wr(a, v);
	rb = rd(a);
	c = blk(a, &off);
	lput(c == 'q' ? " q%x=%x/%x" : c == 'c' ? " c%x=%x/%x" : c == 'l' ? " l%x=%x/%x" : c == 'p' ? " p%x=%x/%x" : " a%x=%x/%x", off,
	    v, c == 'q' ? rb & 0xff : rb);
	return rb;
}

static uint32_t
jfound(vm_offset_t a)
{
	for (uint32_t i = 0; i < dp->nj; i++) {
		if (dp->j[i].a == a) {
			return dp->j[i].old;
		}
	}
	return rd(a);
}

/* the journal's words in [lo, lo + size), newest first, except `skip`; those reading back otherwise are counted and logged */
static uint32_t
junwind(vm_offset_t lo, uint32_t size, vm_offset_t skip)
{
	uint32_t n = 0, off;

	for (uint32_t i = dp->nj; i-- > 0;) {
		vm_offset_t a = dp->j[i].a;

		if (a == 0 || a < lo || a - lo >= size || a == skip) {
			continue;
		}
		wr(a, dp->j[i].old);
		if (rd(a) != dp->j[i].old) {
			char c = blk(a, &off);

			dp->jbad++;
			say_q("s3 undo: %c%x reads %08x, found %08x\n", c, off, rd(a), dp->j[i].old);
		}
		dp->j[i].a = 0;
		n++;
	}
	dp->jn += n;
	return n;
}

static uint32_t
dwn(uint32_t a, const uint8_t *v, uint32_t n)
{
	uint8_t t[4];
	uint32_t st;

	memcpy(t, v, n);
	st = aux_try(true, false, a, t, n);
	lput(" d%x=%x/%c", a, n == 1 ? v[0] : n == 2 ? (uint32_t)(v[0] << 8 | v[1]) : (uint32_t)(v[0] << 24 | v[1] << 16 |
	    v[2] << 8 | v[3]), (uint32_t)aux_code(st));
	return st;
}

static uint32_t
dw(uint32_t a, uint8_t v)
{
	return dwn(a, &v, 1);
}

static bool
branch_on(uint32_t off, bool *w)
{
	uint32_t v = rd(dp->cc + off);

	if (!(v & 1u)) {
		wr(dp->cc + off, v | 1u);
		*w = true;
	}
	return wait_bits(dp->cc + off, 1u << 31, 0, 500, 5);
}

static void
branch_off(uint32_t off, bool *w)
{
	if (*w) {
		wr(dp->cc + off, rd(dp->cc + off) & ~1u);
		*w = false;
	}
}

static bool
rcg_update(uint32_t rcg)
{
	wr(dp->cc + rcg, rd(dp->cc + rcg) | 1u);                       /* CMD_UPDATE (clk-rcg2.c:26-33) */
	return wait_bits(dp->cc + rcg, 1u, 0, 1000, 5);
}

/* ---- the PHY: qmp_combo_dp_power_on (qmp-combo.c:4389-4414) for kaanapali --------------------------------------------- */
static void
s3_swing(uint32_t ri, uint32_t v, uint32_t p)
{
	vm_offset_t t[2] = { dp->qmp + QD_TXA, dp->qmp + QD_TXB };
	uint8_t a = sw_tab[ri == 2][v][p], b = pe_tab[ri == 2][v][p];

	if (a == 0xff && b == 0xff) {
		return;                                 /* qmp_combo_configure_dp_swing's -EINVAL: nothing written */
	}
	for (uint32_t k = 0; k < 2; k++) {
		jw(t[k] + QT_DRV, a | 0x20u);           /* DP_PHY_TXn_TX_DRV_LVL_MUX_EN / _EMP_POST1_LVL_MUX_EN */
		jw(t[k] + QT_EMP, b | 0x20u);
	}
}

static void
s3_phy_on(uint32_t ri, uint32_t ln)
{
	vm_offset_t q = dp->qmp, s = q + QD_SERDES, t[2] = { q + QD_TXA, q + QD_TXB };
	bool rev = dp->rev != 0, k[6];
	uint32_t b0, b1, d0 = 0x10, d1 = 0x10;

	dp->s3_done |= S3_PHY;
	lgroup("phy serdes: qmp_v6_n4_dp_serdes_tbl + the rate table");
	for (uint32_t i = 0; i < 22; i++) {
		jw(s + sd_off[i], sd_val[i]);
	}
	for (uint32_t i = 0; i < 9; i++) {
		jw(s + sr_off[i], sr_val[ri][i]);
	}
	lgroup("phy tx: qmp_v6_dp_tx_tbl on txa + txb, qmp_v4_configure_dp_tx");
	for (uint32_t j = 0; j < 2; j++) {
		for (uint32_t i = 0; i < 11; i++) {
			jw(t[j] + tx_off[i], tx_val[i]);
		}
	}
	for (uint32_t j = 0; j < 2; j++) {
		jw(t[j] + QT_DRV, 0x27);
		jw(t[j] + QT_EMP, 0x20);
	}
	s3_swing(ri, 0, 0);
	lgroup("phy dp_phy: qmp_v456_configure_dp_phy + qmp_v3_configure_dp_clocks");
	jw(q + QD_CFG1, 0x0f);
	jw(q + QD_PD_CTL, 0x65u | ((ln == 4 || rev) ? 0x08u : 0) | ((ln == 4 || !rev) ? 0x10u : 0));    /* configure_dp_mode */
	jw(q + QD_MODE, rev ? 0x4c : 0x5c);
	jw(q + QD_AUX_CFG0 + 4, 0x13);
	jw(q + QD_AUX_CFG0 + 8, 0xa4);
	jw(q + QD_LANE01, 0x05);
	jw(q + QD_LANE23, 0x05);
	jw(q + QD_VCO_DIV, rate_vco[ri]);
	jw(q + QD_CFG, 0x01);
	jw(q + QD_CFG, 0x05);
	jw(q + QD_CFG, 0x01);
	jw(q + QD_CFG, 0x09);
	jw(s + QS_RESETSM, 0x20);
	lflush();
	k[0] = wait_bits(s + QS_C_READY, 1, 1, 10000, 500);
	k[1] = wait_bits(s + QS_CMN, 1, 1, 10000, 500);
	k[2] = wait_bits(s + QS_CMN, 2, 2, 10000, 500);
	jw(q + QD_CFG, 0x19);
	lflush();
	k[3] = wait_bits(q + QD_STATUS, 1, 1, 10000, 500);
	k[4] = wait_bits(q + QD_STATUS, 2, 2, 10000, 500);
	/* qmp_v4_configure_dp_phy (:3984-4045): the lanes' bias / driver enables by lane count and orientation */
	b0 = ln == 4 ? 0x3f : rev ? (ln == 2 ? 0x3f : 0x3e) : 0x15;
	b1 = ln == 4 ? 0x3f : rev ? 0x15 : (ln == 2 ? 0x3f : 0x3e);
	if (ln == 1) {
		d0 = rev ? 0x13 : 0x10;
		d1 = rev ? 0x10 : 0x13;
	}
	lgroup("phy lanes: qmp_v4_configure_dp_phy");
	jw(t[0] + QT_HIGHZ, d0);
	jw(t[0] + QT_BIAS, b0);
	jw(t[1] + QT_HIGHZ, d1);
	jw(t[1] + QT_BIAS, b1);
	jw(q + QD_CFG, 0x18);
	delay(2000);
	jw(q + QD_CFG, 0x19);
	lflush();
	k[5] = wait_bits(q + QD_STATUS, 2, 2, 10000, 500);
	for (uint32_t j = 0; j < 2; j++) {
		jw(t[j] + QT_POL, 0x0a);
		jw(t[j] + QT_DRV, 0x27);
		jw(t[j] + QT_EMP, 0x20);
	}
	lflush();
	say("s3 phy: %u Mbit/s a lane x %u (%s): serdes c_ready %s, cmn bit0 %s bit1 %s, dp_phy status bit0 %s bit1 %s, after the "
	    "lanes %s: PLL %s (c_ready %02x cmn %02x; v6-layout words %02x %02x; dp_phy status %02x, v8 %02x)\n", rate_khz[ri] / 100,
	    ln, rev ? "reverse" : "normal", k[0] ? "ok" : "NO", k[1] ? "ok" : "NO", k[2] ? "ok" : "NO", k[3] ? "ok" : "NO",
	    k[4] ? "ok" : "NO", k[5] ? "ok" : "NO", k[0] && k[1] && k[2] && k[3] && k[4] && k[5] ? "LOCKED" :
	    "NOT locked (Linux goes on: qmp_combo_dp_power_on ignores it)", rd(s + QS_C_READY) & 0xff, rd(s + QS_CMN) & 0xff,
	    rd(s + 0x1f8) & 0xff, rd(s + 0x1d0) & 0xff, rd(q + QD_STATUS) & 0xff, rd(q + QD_STATUS8) & 0xff);
}

/* link and link_intf: the link RCG on the PHY's link clock (parent 1, dispcc-kaanapali.c:277-283, 425-438), divider 1 (clk_byte2:
 * ceil(2 * parent / rate) - 1), the branches 0x805c / 0x8064; LINK_DIV 0x8214 is read only in Linux (clk_regmap_div_ro_ops) */
static bool
s3_lclk_on(void)
{
	vm_offset_t c = dp->cc;
	bool u, a, b;

	dp->s3_done |= S3_LCLK;
	lgroup("dispcc link rcg");
	jw(c + CC_LINK_RCG + 4, (rd(c + CC_LINK_RCG + 4) & ~0x371fu) | (1u << 8) | 1u);
	lflush();
	(void)rcg_update(CC_LINK_RCG);
	a = branch_on(CC_LINK, &dp->w_lb);
	b = branch_on(CC_LINK_INTF, &dp->w_lib);
	u = wait_bits(c + CC_LINK_RCG, 1u, 0, 1000, 5);        /* (an update the root off kept pending ends once a branch runs) */
	say_q("s3 clk: link rcg cmd %08x cfg %08x (update %s); link %08x link_intf %08x (div %08x)%s\n", rd(c + CC_LINK_RCG),
	    rd(c + CC_LINK_RCG + 4), u ? "done" : "PENDING", rd(c + CC_LINK), rd(c + CC_LINK_INTF), rd(c + CC_LINK_DIV),
	    u && a && b ? ": on" : ": a branch stays OFF");
	return u && a && b;
}

static void
s3_lclk_off(void)
{
	branch_off(CC_LINK_INTF, &dp->w_lib);
	branch_off(CC_LINK, &dp->w_lb);
}

/* m / n closest to num / den with both <= 0xffff: exact when the reduced fraction fits, else the best over every n */
static void
frac16(uint32_t num, uint32_t den, uint32_t *m, uint32_t *n)
{
	uint32_t a = num, b = den, g;
	uint64_t be = ~0ull, bn = 1;

	while (b) {
		g = a % b;
		a = b;
		b = g;
	}
	if (num / a <= 0xffff && den / a <= 0xffff) {
		*m = num / a;
		*n = den / a;
		return;
	}
	*m = 0;
	*n = 1;
	for (uint64_t q = 1; q <= 0xffff; q++) {
		uint64_t p = (q * num + den / 2) / den, e = p * den > q * num ? p * den - q * num : q * num - p * den;

		if (p && p <= 0xffff && e * bn < be * q) {
			be = e;
			bn = q;
			*m = (uint32_t)p;
			*n = (uint32_t)q;
		}
	}
}

/* pixel0: the RCG on the PHY's vco_div clock (parent 2, :235-242), M/N for the mode (clk_rcg2_dp_set_rate, clk-rcg2.c:1785-1827,
 * __clk_rcg2_configure_mnd :517-560: N = ~(n - m), D = ~clamp(n, m, 2(n - m)), dual edge), its pre-divider kept as found */
static bool
s3_pclk_on(uint32_t ri, uint32_t pclk)
{
	vm_offset_t r = dp->cc + CC_PIXEL0_RCG;
	uint32_t m, n, d;
	bool u, b;

	frac16(pclk, rate_px[ri], &m, &n);
	d = n < m ? m : n > 2 * (n - m) ? 2 * (n - m) : n;
	dp->s3_done |= S3_PCLK;
	dp->pm = m;
	dp->pn = n;
	lgroup("dispcc pixel0 rcg");
	if (m != n) {
		jw(r + 8, (rd(r + 8) & ~0xffffu) | m);
		jw(r + 0xc, (rd(r + 0xc) & ~0xffffu) | (~(n - m) & 0xffffu));
		jw(r + 0x10, (rd(r + 0x10) & ~0xffffu) | (~d & 0xffffu));
	}
	jw(r + 4, (rd(r + 4) & ~0x3700u) | (2u << 8) | (m != n ? 0x2000u : 0));
	lflush();
	(void)rcg_update(CC_PIXEL0_RCG);
	b = branch_on(CC_PIXEL0, &dp->w_pxb);
	u = wait_bits(r, 1u, 0, 1000, 5);
	say_q("s3 clk: pixel0 %u kHz = %u kHz x %u / %u: rcg cmd %08x cfg %08x m %08x n %08x d %08x (update %s), branch %08x%s\n", pclk,
	    rate_px[ri], m, n, rd(r), rd(r + 4), rd(r + 8), rd(r + 0xc), rd(r + 0x10), u ? "done" : "PENDING", rd(dp->cc + CC_PIXEL0),
	    u && b ? ": on" : ": NOT on");
	return u && b;
}

/* ---- the TU (elden drivers/dp-altmode/EldenDpLink.c elden_dp_calc_msa_tu, BSD-2-Clause-Patent: its integer Q32.32 form of
 * msm's _dp_ctrl_calc_tu without the boundary moderation; the rows above where Linux moderates) ------------------------- */
static uint64_t
q32(uint64_t n, uint64_t d)
{
	uint64_t q = n / d, r = n % d;

	while (r >> 32) {
		r >>= 1;
		d >>= 1;
	}
	return q << 32 | (r << 32) / d;
}

#define Q32C(x)         ((uint32_t)(((x) + 0xffffffffull) >> 32))

static bool
tu_calc(const struct icedp_mode *md, uint32_t ri, uint32_t ln, uint32_t *tu, uint32_t *vb, uint32_t *vb2)
{
	uint32_t rate = rate_khz[ri], pk = md->pclk_khz, best = 64, v, ntus, xb, xp, xl, dl;
	uint64_t r0 = q32((uint64_t)pk * 24, (uint64_t)rate * ln * 8), r = r0, err = ~0ull, s, d;

	for (uint32_t i = 0; i < sizeof(tu_fact) / sizeof(tu_fact[0]); i++) {
		const struct icedp_tu *f = &tu_fact[i];

		if (f->khz == pk && f->w == md->w && f->ht == md->htot && f->ri == ri && f->ln == ln) {
			*tu = f->tu;
			*vb = f->vb | (uint32_t)f->delay << 16;
			*vb2 = 1u | (uint32_t)f->lo << 1 | (uint32_t)f->up << 16 | (uint32_t)f->dn << 20;
			return true;
		}
	}
	if ((md->w % ln) && r < (1ull << 32)) {
		r = r / 1000 * 1001;
		r = r > (1ull << 32) ? 1ull << 32 : r;
	}
	for (uint32_t t = 32; t <= 64; t++) {
		s = r * t;
		if (((uint64_t)Q32C(s) << 32) - s < err) {
			err = ((uint64_t)Q32C(s) << 32) - s;
			best = t;
		}
	}
	v = Q32C(r * best);
	v = v == 0 ? 1 : v > best ? best : v;
	ntus = (uint32_t)md->w * 3 / v;
	s = r0 * best;
	d = ((uint64_t)v << 32) > s ? ((uint64_t)v << 32) - s : 0;
	d *= ntus + 1;
	xb = d >= (1ull << 32) ? Q32C(d) : 0;
	xp = (xb * 8 + 23) / 24;
	xl = xp ? (uint32_t)(((uint64_t)xp * rate + pk - 1) / pk) : 0;
	dl = xl + best - v + (uint32_t)((4ull * rate + pk - 1) / pk);
	*tu = best - 1;
	*vb = v | (dl > 0xffff ? 0xffff : dl) << 16;
	*vb2 = 0;
	return false;
}

/* ---- the modes ---------------------------------------------------------------------------------------------------------- */
static const char *const msrc[6] = { "?", "dtd", "cta-dtd", "vic", "std", "est" };

static void
ml_begin(void)
{
	dp->ml.gen |= 1u;
	__asm__ volatile ("dmb ish" ::: "memory");
}

static void
ml_end(void)
{
	__asm__ volatile ("dmb ish" ::: "memory");
	dp->ml.gen++;
}

static void
madd(struct icedp_mode *m)
{
	struct icedp_modelist *l = &dp->ml;

	if (m->htot < m->w + m->hfp + m->hsw || m->vtot < m->h + m->vfp + m->vsw || !m->hsw || !m->vsw || !m->pclk_khz || !m->w ||
	    !m->h) {
		m->why |= 8;
	}
	m->refresh_mhz = m->htot && m->vtot ? (uint32_t)((uint64_t)m->pclk_khz * 1000000ull / ((uint64_t)m->htot * m->vtot)) : 0;
	for (uint32_t i = 0; i < l->count; i++) {
		struct icedp_mode *o = &l->m[i];

		if (o->w == m->w && o->h == m->h && o->htot == m->htot && o->vtot == m->vtot && o->pclk_khz == m->pclk_khz) {
			o->vic = o->vic ? o->vic : m->vic;
			return;                         /* the same timing from another source */
		}
	}
	if (l->count == ICEDP_MODES_MAX) {
		dp->mlost++;
		return;
	}
	l->m[l->count++] = *m;
}

static bool
dtd(const uint8_t *d, struct icedp_mode *m, uint8_t src)
{
	if (!(d[0] | d[1])) {
		return false;
	}
	bzero(m, sizeof(*m));
	m->pclk_khz = (d[0] | (uint32_t)d[1] << 8) * 10u;
	m->w = (uint16_t)(d[2] | (d[4] & 0xf0) << 4);
	m->htot = (uint16_t)(m->w + (d[3] | (d[4] & 0xf) << 8));
	m->h = (uint16_t)(d[5] | (d[7] & 0xf0) << 4);
	m->vtot = (uint16_t)(m->h + (d[6] | (d[7] & 0xf) << 8));
	m->hfp = (uint16_t)(d[8] | (d[11] >> 6) << 8);
	m->hsw = (uint16_t)(d[9] | ((d[11] >> 4) & 3) << 8);
	m->vfp = (uint16_t)((d[10] >> 4) | ((d[11] >> 2) & 3) << 4);
	m->vsw = (uint16_t)((d[10] & 0xf) | (d[11] & 3) << 4);
	if ((d[17] & 0x18) == 0x18) {                   /* digital separate sync: the polarity bits */
		m->flags = (uint8_t)((d[17] & 2 ? 0 : ICEDP_M_HNEG) | (d[17] & 4 ? 0 : ICEDP_M_VNEG));
	}
	m->why = d[17] & 0x80 ? 8 : 0;                  /* interlaced: not offered */
	m->src = src;
	return true;
}

static void
btadd(const struct icedp_bt *b, uint8_t src, uint8_t vic)
{
	struct icedp_mode m = { b->w, b->h, b->ht, b->vt, b->hfp, b->hsw, b->vfp, b->vsw, b->khz, 0, b->fl, src, vic, 0 };

	madd(&m);
}

static void
btfind(uint32_t w, uint32_t h, uint32_t hz, uint32_t vic, uint8_t src)
{
	uint32_t tv = vic == 3 ? 2 : vic == 18 ? 17 : vic;     /* the 16:9 twins share the 4:3 timing */

	for (uint32_t i = 0; i < BT_N; i++) {
		uint32_t r = (uint32_t)(((uint64_t)bt[i].khz * 1000 + (uint64_t)bt[i].ht * bt[i].vt / 2) / ((uint64_t)bt[i].ht * bt[i].vt));

		if (vic ? bt[i].vic == tv :(bt[i].w == w && bt[i].h == h && r + 1 >= hz && r <= hz + 1)) {
			btadd(&bt[i], src, vic ? (uint8_t)vic : bt[i].vic);
			return;
		}
	}
	if (vic) {
		say_q("s3 edid: VIC %u: no built-in timing (not offered)\n", vic);
	} else {
		say_q("s3 edid: %s %ux%u@%u: no built-in timing (not offered)\n", msrc[src], w, h, hz);
	}
}

static void
std2(uint8_t a, uint8_t b)
{
	uint32_t w = (a + 31u) * 8, h;

	if (a <= 1) {
		return;                                 /* 01 01 / 00: unused */
	}
	h = (b >> 6) == 0 ? w * 10 / 16 : (b >> 6) == 1 ? w * 3 / 4 : (b >> 6) == 2 ? w * 4 / 5 : w * 9 / 16;
	btfind(w, h, (b & 0x3fu) + 60, 0, ICEDP_S_STD);
}

/* every mode the EDID names (block 0: detailed, standard, established timings, 0xfa / 0xfd / 0xfc descriptors; CTA-861
 * extensions: the video data blocks' SVDs and the detailed timings) into dp->ml; the limits the EDID states with them */
static void
s3_edid_modes(void)
{
	struct icedp_modelist *l = &dp->ml;
	const uint8_t *e = dp->edid;
	struct icedp_mode m;
	uint32_t g = l->gen;

	ml_begin();
	bzero(l, sizeof(*l));
	l->gen = g | 1u;
	l->version = ICEDP_MODES_VERSION;
	l->chosen = l->preferred = ~0u;
	dp->mlost = 0;
	for (uint32_t d = 54; d < 126; d += 18) {
		if (dtd(e + d, &m, ICEDP_S_DTD)) {
			if (d == 54) {
				m.flags |= ICEDP_M_PREFERRED;
				l->preferred = l->count;
			}
			madd(&m);
		} else if (e[d + 3] == 0xfd) {
			l->range_vmin = e[d + 5];
			l->range_vmax = e[d + 6];
			l->range_hmin_khz = e[d + 7];
			l->range_hmax_khz = e[d + 8];
			l->range_pclk_khz = e[d + 9] * 10000u;
		} else if (e[d + 3] == 0xfc) {
			for (uint32_t k = 0; k < 13 && e[d + 5 + k] != 0x0a; k++) {
				l->name[k] = (char)(e[d + 5 + k] >= 0x20 && e[d + 5 + k] < 0x7f ? e[d + 5 + k] : '?');
			}
		} else if (e[d + 3] == 0xfa) {
			for (uint32_t k = 5; k < 17; k += 2) {
				std2(e[d + k], e[d + k + 1]);
			}
		}
	}
	for (uint32_t k = 38; k < 54; k += 2) {
		std2(e[k], e[k + 1]);
	}
	if (e[35] & 0x80) {
		btfind(720, 400, 70, 0, ICEDP_S_EST);
	}
	if (e[35] & 0x20) {
		btfind(640, 480, 60, 0, ICEDP_S_EST);
	}
	if (e[35] & 0x01) {
		btfind(800, 600, 60, 0, ICEDP_S_EST);
	}
	if (e[36] & 0x08) {
		btfind(1024, 768, 60, 0, ICEDP_S_EST);
	}
	for (uint32_t b = 1; b < dp->eblocks; b++) {
		const uint8_t *x = e + 128 * b;
		uint32_t end = x[2] >= 4 && x[2] <= 127 ? x[2] : 4;

		if (x[0] != 0x02) {
			continue;
		}
		for (uint32_t i = 4; i < end; i += (x[i] & 31u) + 1) {
			if ((x[i] >> 5) == 2) {                 /* the video data block: short video descriptors */
				for (uint32_t k = 1; k <= (x[i] & 31u) && i + k < end; k++) {
					uint32_t v = x[i + k];

					btfind(0, 0, 0, (v >= 129 && v <= 192) ? v & 0x7f : v, ICEDP_S_VIC);
				}
			}
		}
		for (uint32_t d = end; d + 18 <= 127; d += 18) {
			if (dtd(x + d, &m, ICEDP_S_CTA_DTD)) {
				madd(&m);
			}
		}
	}
	l->placeholder = (e[8] == 0x63 && e[9] == 0x18) || ((e[10] | e[11]) == 0 && (e[21] | e[22]) == 0);
	ml_end();
	say_q("s3 edid: %u modes (%u dropped: list full); range limits %s %u-%u Hz, %u-%u kHz, pixel clock <= %u kHz; name \"%s\"; %s\n",
	    l->count, dp->mlost, l->range_vmax ? "" : "(none)", l->range_vmin, l->range_vmax, l->range_hmin_khz, l->range_hmax_khz,
	    l->range_pclk_khz, l->name, l->placeholder ? "maker XXX / product 0 / no size: a PLACEHOLDER EDID (the converter's own, "
	    "not the monitor's)" : "the monitor's EDID by its maker / size");
}

static uint32_t
mwhy(const struct icedp_mode *m, uint32_t ri, uint32_t ln)
{
	const struct icedp_modelist *l = &dp->ml;
	uint32_t why = m->why & 8, hk = m->htot ? m->pclk_khz / m->htot : 0;

	if ((uint64_t)m->pclk_khz * 24 * 1000 > (uint64_t)rate_khz[ri] * 8 * ln * 994) {
		why |= 1;                               /* 8b/10b payload less 0.6 % (0.5 % down-spread + margin) */
	}
	if (l->tmds_max_khz && m->pclk_khz > l->tmds_max_khz) {
		why |= 2;
	}
	if (l->range_vmax && (m->refresh_mhz + 500 < l->range_vmin * 1000u || m->refresh_mhz > l->range_vmax * 1000u + 500 ||
	    hk + 1 < l->range_hmin_khz || hk > l->range_hmax_khz + 1u || (l->range_pclk_khz && m->pclk_khz > l->range_pclk_khz))) {
		why |= 4;
	}
	if (m->w > iceland_dpout_max_width()) {
		why |= 16;                              /* DP11: wider than one DPU layer mixer (DP10's LM_4 alone) */
	}
	return why;
}

/* DP11: the pick's order. The preferred one first: the EDID's preferred timing, or, when the EDID is a converter's
 * PLACEHOLDER (dp9s2: maker XXX / product 0 / no size, its DTD 1360x768 the converter's own), the CTA 1920x1080 at 59-61 Hz
 * (VIC 16 in dp9s2's CTA block); then 59-61 Hz, then the area, then the refresh */
static uint64_t
mkey(const struct icedp_mode *m)
{
	const bool hz60 = m->refresh_mhz >= 59000 && m->refresh_mhz <= 61000;
	const bool pref = dp->ml.placeholder ? (m->w == 1920 && m->h == 1080 && hz60) : (m->flags & ICEDP_M_PREFERRED) != 0;

	return (pref ? 1ull << 63 : 0) | (hz60 ? 1ull << 62 : 0) | (uint64_t)m->w * m->h << 24 | m->refresh_mhz >> 8;
}

/* the best mode for link (ri, ln): mkey's order among the fitting ones; `flag` marks the fitting ones (ICEDP_M_FITS: the
 * table is logged, with what each needs and why not) */
static uint32_t
mpick(uint32_t ri, uint32_t ln, uint8_t flag)
{
	struct icedp_modelist *l = &dp->ml;
	uint32_t best = ~0u;
	uint64_t bk = 0;

	ml_begin();
	for (uint32_t i = 0; i < l->count; i++) {
		struct icedp_mode *m = &l->m[i];
		uint32_t why = mwhy(m, ri, ln), need = 3;
		uint64_t key;

		m->flags = (uint8_t)(why ? m->flags & ~flag : m->flags | flag);
		if (flag == ICEDP_M_FITS) {
			m->why = (uint8_t)why;
			for (need = 0; need < 3 && (mwhy(m, need, ln) & 1); need++) {
			}
			say_q("s3 mode %2u: %4ux%-4u %2u.%03u Hz %3u.%03u MHz h %u/%u/%u v %u/%u/%u%s%s %-7s%s needs %s: %s%s%s%s%s%s\n", i,
			    m->w, m->h, m->refresh_mhz / 1000, m->refresh_mhz % 1000, m->pclk_khz / 1000, m->pclk_khz % 1000, m->hfp,
			    m->hsw, m->htot - m->w - m->hfp - m->hsw, m->vfp, m->vsw, m->vtot - m->h - m->vfp - m->vsw,
			    m->flags & ICEDP_M_HNEG ? " -h" : " +h", m->flags & ICEDP_M_VNEG ? "-v" : "+v", msrc[m->src],
			    m->flags & ICEDP_M_PREFERRED ? " pref" : "     ", need < 3 ? (need == 0 ? "RBR" : need == 1 ? "HBR" : "HBR2") :
			    "more than HBR2", why ? "no:" : "fits", why & 1 ? " link" : "", why & 2 ? " tmds" : "", why & 4 ? " range" : "",
			    why & 8 ? " timing" : "", why & 16 ? " dpu" : "");
		}
		if (why) {
			continue;
		}
		key = mkey(m);
		if (key > bk) {
			bk = key;
			best = i;
		}
	}
	ml_end();
	return best;
}

/* ---- the sink before training: the branch device, the sink count settled, the EDID again --------------------------------- */
static void
s3_branch(void)
{
	const uint8_t *c = dp->dpcd;
	uint8_t b[16] = { 0 }, o[12] = { 0 };
	uint32_t n = (c[5] & 0x10) ? 16 : ((c[7] & 0xf) ? (c[7] & 0xf) : 1), s1, s2, t;
	char id[7];

	if (!(c[5] & 1)) {
		say_q("s3 branch: DPCD 005 %02x: no downstream port: not a branch device\n", c[5]);
		return;
	}
	s1 = aux_try(true, true, 0x080, b, n);
	s2 = aux_try(true, true, 0x500, o, 12);
	t = b[0] & 7;
	for (uint32_t i = 0; i < 6; i++) {
		id[i] = (char)(o[3 + i] >= 0x20 && o[3 + i] < 0x7f ? o[3 + i] : '.');
	}
	id[6] = 0;
	/* drm_dp_downstream_max_tmds_clock: DVI / HDMI ports with detailed caps say it in 2.5 MHz units, else nothing is known */
	dp->ml.tmds_max_khz = (c[5] & 0x10) && (t == 2 || t == 3) && !s1 ? b[1] * 2500u : 0;
	say_q("s3 branch: DPCD 005 %02x 007 %02x (%u port%s, %s caps); port 0 type %u (%s) %02x %02x %02x %02x: max TMDS clock %u kHz%s, "
	    "max bpc code %u; branch OUI %02x%02x%02x id \"%s\" hw %02x fw %u.%u (reads %c %c)\n", c[5], c[7], c[7] & 0xf,
	    (c[7] & 0xf) == 1 ? "" : "s", (c[5] & 0x10) ? "detailed" : "1-byte", t, t == 0 ? "DP" : t == 1 ? "VGA" : t == 2 ? "DVI" :
	    t == 3 ? "HDMI" : t == 4 ? "no EDID" : t == 5 ? "DP++" : "other", b[0], b[1], b[2], b[3], dp->ml.tmds_max_khz,
	    dp->ml.tmds_max_khz ? "" : " (none stated: no TMDS limit applied)", b[2] & 3, o[0], o[1], o[2], id, o[9], o[10], o[11],
	    aux_code(s1), aux_code(s2));
}

static void
s3_settle(void)
{
	uint8_t s[2] = { 0 }, k[4], e0[2];
	uint32_t last = ~0u, same = 0, t, cnt = 0;

	for (t = 0; t < 12 && same < 2; t++) {
		if (aux_try(true, true, 0x200, s, 2) == 0) {
			cnt = (s[0] & 0x3fu) | ((s[0] >> 1) & 0x40u);
			same = cnt && cnt == last ? same + 1 : 0;
			last = cnt;
		}
		IOSleep(250);
	}
	say_q("s3 settle: sink count %u after %u ms (irq vector %02x)\n", cnt, 250 * t, s[1]);
	memcpy(k, dp->edid + 8, 4);
	e0[0] = dp->edid[126];
	e0[1] = dp->edid[127];
	if (!s2_edid()) {
		say_q("s3 edid: the re-read FAILED: the first read is used\n");
		return;
	}
	say_q("s3 edid: re-read after the sink settled: %s (maker / product %02x%02x %02x%02x -> %02x%02x %02x%02x, checksum %02x -> "
	    "%02x, %u -> %u extensions)\n", memcmp(k, dp->edid + 8, 4) == 0 && e0[1] == dp->edid[127] ? "the same EDID" : "CHANGED",
	    k[0], k[1], k[2], k[3], dp->edid[8], dp->edid[9], dp->edid[10], dp->edid[11], e0[1], dp->edid[127], e0[0], dp->edid[126]);
}

/* ---- the link: msm_dp_ctrl_on_link (dp_ctrl.c:2421-2556) and its training (:1448-1757), polled ------------------------- */
static bool
s3_state(uint32_t bit)
{
	jw(dp->dpl + L_STATE, bit ? 1u << (bit - 1) : 0);
	return bit == 0 || wait_bits(dp->dpl + L_READY, 1u << (bit + 2), 1u << (bit + 2), 10000, 1000);
}

static bool
cr_ok(const uint8_t *s, uint32_t ln)
{
	for (uint32_t i = 0; i < ln; i++) {
		if (!((s[i >> 1] >> (4 * (i & 1))) & 1)) {
			return false;
		}
	}
	return true;
}

static bool
eq_ok(const uint8_t *s, uint32_t ln)
{
	for (uint32_t i = 0; i < ln; i++) {
		if (((s[i >> 1] >> (4 * (i & 1))) & 7) != 7) {
			return false;
		}
	}
	return (s[2] & 1) != 0;                         /* 204: INTERLANE_ALIGN_DONE */
}

/* the PHY's swing / pre-emphasis and DPCD 103.. (msm_dp_ctrl_update_phy_vx_px :1392-1446) */
static uint32_t
s3_levels(uint32_t ri, uint32_t ln)
{
	uint8_t b[4];

	s3_swing(ri, dp->tv, dp->tp);
	for (uint32_t i = 0; i < ln; i++) {
		b[i] = (uint8_t)(dp->tv | dp->tp << 3 | (dp->tv >= 3 ? 0x04 : 0) | (dp->tp >= 3 ? 0x20 : 0));
	}
	return dwn(0x103, b, ln);
}

/* msm_dp_link_adjust_levels (dp_link.c:1109-1173): the highest request of the lanes, v + p <= 3 */
static void
s3_adjust(const uint8_t *s, uint32_t ln)
{
	uint32_t v = 0, p = 0;

	for (uint32_t i = 0; i < ln; i++) {
		uint32_t a = (s[4 + (i >> 1)] >> (4 * (i & 1))) & 0xf;

		v = (a & 3) > v ? a & 3 : v;
		p = (a >> 2) > p ? a >> 2 : p;
	}
	dp->tv = v;
	dp->tp = p > 3 - v ? 3 - v : p;
}

static void
s3_slog(const char *ph, uint32_t n, const uint8_t *s)
{
	lflush();
	say_q("s3 train %s %u: v%u p%u; 202-207 %02x %02x %02x %02x %02x %02x\n", ph, n, dp->tv, dp->tp, s[0], s[1], s[2], s[3], s[4],
	    s[5]);
}

/* 0 passed; 1 CR failed, 2 EQ failed (s: the last lane status) */
static uint32_t
s3_train(uint32_t ri, uint32_t ln, uint8_t *s)
{
	const uint8_t *c = dp->dpcd;
	uint32_t old = 0, n, bit, pat;

	/* msm_dp_ctrl_link_train_1 (:1495-1555): TPS1, 4 tries at a level, the level from the sink's request */
	lgroup("train cr");
	jw(dp->dpl + L_STATE, 0);
	if (!s3_state(1)) {
		say_q("s3 train: mainlink_ready %08x: the controller never confirms TPS1\n", rd(dp->dpl + L_READY));
		return 1;
	}
	dw(0x102, 0x21);                                /* TPS1 | scrambling disabled */
	dp->tv = dp->tp = 0;
	s3_levels(ri, ln);
	for (n = 0; n < 4; n++) {
		delay(dp->cr_us);
		if (aux_try(true, true, 0x202, s, 6)) {
			return 1;
		}
		s3_slog("cr", ++dp->crn, s);
		if (cr_ok(s, ln)) {
			break;
		}
		if (dp->tv >= 3) {
			return 1;
		}
		if (old != dp->tv) {
			n = 0;
			old = dp->tv;
		}
		s3_adjust(s, ln);
		s3_levels(ri, ln);
	}
	if (n == 4) {
		return 1;
	}
	/* msm_dp_ctrl_link_train_2 (:1620-1675): TPS4 / TPS3 / TPS2 as the sink offers, 6 tries */
	bit = (c[3] & 0x80) ? 4 : (c[2] & 0x40) ? 3 : 2;
	pat = bit == 4 ? 0x07 : bit == 3 ? 0x23 : 0x22;
	lgroup("train eq");
	jw(dp->dpl + L_STATE, 0);
	if (!s3_state(bit)) {
		say_q("s3 train: mainlink_ready %08x: the controller never confirms TPS%u\n", rd(dp->dpl + L_READY), bit);
		return 2;
	}
	dw(0x102, (uint8_t)pat);
	for (n = 0; n <= 5; n++) {
		IOSleep(dp->eq_us / 1000 ? dp->eq_us / 1000 : 1);
		if (aux_try(true, true, 0x202, s, 6)) {
			return 2;
		}
		s3_slog("eq", ++dp->eqn, s);
		if (eq_ok(s, ln)) {
			dp->tps = bit;
			return 0;
		}
		s3_adjust(s, ln);
		s3_levels(ri, ln);
	}
	return 2;
}

static void
s3_ml_enable(uint32_t ln)
{
	const uint8_t *c = dp->dpcd;
	uint32_t v = rd(dp->dpl) & ~3u;

	dp->s3_done |= S3_LINK;
	lgroup("mainlink + config (msm_dp_ctrl_mainlink_enable, config_ctrl_link / _streams)");
	jw(dp->dpl, v);
	jw(dp->dpl, v | 2u);                            /* RESET */
	jw(dp->dpl, v);
	jw(dp->dpl, v | 1u | 0x02000000u);              /* ENABLE | FB_BOUNDARY_SEL */
	/* LSCLK_DIV 2, lanes, P_INTERLACED (progressive), STATIC_DYNAMIC_CN, SYNC_ASYNC_CLK, BPC 8, enhanced framing, ASSR */
	jw(dp->dpl + L_CONFIG, (2u << 13) | ((ln - 1) << 4) | 0x107u | ((c[2] & 0x80) ? 0x40u : 0) | ((c[13] & 1) ? 0x400u : 0));
	jw(dp->dpl + L_LANEMAP, 0xe4);                  /* data-lanes <0 1 2 3> (kaanapali.dtsi:4870); Linux writes it at stream on */
	lflush();
}

static bool pan_gone(const char *where);

static bool
s3_link(uint32_t ri, uint32_t maxri, uint32_t ln)
{
	const uint8_t *c = dp->dpcd;
	uint8_t s[6] = { 0 }, b[2];
	uint32_t step = 0, top = ri;

	for (uint32_t a = 1; a <= 4; a++) {             /* link_train_max_retries 5: four tries */
		if (a > 1) {
			/* msm_dp_ctrl_reinitialize_mainlink (:2059-2087): mainlink off, link clocks off, PHY power off, 20 ms */
			lgroup("re-init");
			jw(dp->dpl, rd(dp->dpl) & ~1u);
			s3_lclk_off();
			jw(dp->qmp + QD_PD_CTL, 0x02);
			lflush();
			IOSleep(20);
		}
		if (pan_gone("before a training attempt")) {
			return false;
		}
		say_q("s3 train: attempt %u: %u Mbit/s a lane x %u lanes (+%u ms after HPD)\n", a, rate_khz[ri] / 100, ln,
		    (uint32_t)(now_ms() - dp->up_ms));
		s3_phy_on(ri, ln);
		if (!s3_lclk_on()) {
			return false;
		}
		s3_ml_enable(ln);
		/* msm_dp_aux_link_configure + DOWNSPREAD / CODING (+ ASSR): msm_dp_ctrl_link_train (:1700-1730) */
		dp->s3_done |= S3_SINK;
		lgroup("sink link config");
		dw(0x101, (uint8_t)(ln | 0x80));
		dw(0x100, rate_bw[ri]);
		b[0] = (c[3] & 1) ? 0x10 : 0;
		b[1] = 0x01;
		dwn(0x107, b, 2);
		if (c[13] & 1) {
			dw(0x10a, 1);
		}
		step = s3_train(ri, ln, s);
		jw(dp->dpl + L_STATE, 0);
		lflush();
		if (step == 0) {
			dp->s3_ri = ri;
			dp->s3_ln = ln;
			dp->s3_tries = a;
			return true;
		}
		say_q("s3 train: attempt %u: %s FAILED; 202-207 %02x %02x %02x %02x %02x %02x\n", a, step == 1 ? "clock recovery" :
		    "channel equalisation", s[0], s[1], s[2], s[3], s[4], s[5]);
		if (aux_try(true, true, 0x202, s, 6)) {
			return false;
		}
		/* msm_dp_ctrl_on_link's fallback: the rate down, then (some lanes recovered) half the lanes at the top rate */
		if (step == 1) {
			if (ri > 0) {
				ri--;
			} else if (ln > 1 && cr_ok(s, ln / 2)) {
				ln /= 2;
				ri = maxri;
			} else {
				return false;
			}
		} else {
			if (!cr_ok(s, ln)) {
				if (ri == 0) {
					return false;
				}
				ri--;
			} else if (ln > 1) {
				ln /= 2;
				ri = maxri;
			} else {
				return false;
			}
			lgroup("clear pattern");
			dw(0x102, 0);
			lflush();
			IOSleep(dp->eq_us / 1000 + 1);
		}
	}
	(void)top;
	return false;
}

/* ---- the stream: msm_dp_ctrl_on_stream (:2670-2722) with the p0 block's test-pattern generator (dp_panel.c:487-562) ------ */
static bool
intr2_wait(uint32_t bit, uint32_t ms)
{
	for (uint32_t t = 0; t <= ms; t++) {
		uint32_t v = rd(dp->dp + A_INTR2);

		if (v & bit) {
			wr(dp->dp + A_INTR2, bit << 1 | (v & (0x249u << 2)));  /* the ack; the enables kept as found (never written) */
			return true;
		}
		IOSleep(1);
	}
	return false;
}

static bool
s3_stream(uint32_t idx)
{
	struct icedp_mode *m = &dp->ml.m[idx];
	vm_offset_t l = dp->dpl, p = dp->dpp0;
	uint32_t ri = dp->s3_ri, hss = m->w + m->hfp, vss = m->h + m->vfp, tu, vb, vb2, mv, nv, vstart, vend;
	bool fact, rdy, ok;

	if (!s3_pclk_on(ri, m->pclk_khz)) {
		return false;
	}
	fact = tu_calc(m, ri, dp->s3_ln, &tu, &vb, &vb2);
	/* msm_dp_ctrl_config_msa (:2566-2632): M / N of the pixel RCG, x5, N at least 0x8000, x2 at HBR2 */
	mv = dp->pm * 5;
	nv = dp->pn;
	if (nv < 0x8000) {
		mv *= 0x8000 / nv;
		nv *= 0x8000 / nv;
	}
	nv *= ri == 2 ? 2 : 1;
	dp->s3_done |= S3_STREAM;
	lgroup("stream: flush, misc, timing, msa, tu");
	jw(l, rd(l) | (3u << 23));                      /* FLUSH_MODE_SDE_PERIPH_UPDATE (hw_version 0x20000000 >= 1.2) */
	jw(l + L_MISC, (rd(l + L_MISC) & ~0xe0u) | 0x21u);      /* 8 bpc, legacy RGB, synchronous clock */
	jw(l + L_TOTAL, (uint32_t)m->vtot << 16 | m->htot);
	jw(l + L_START, (uint32_t)(m->vtot - vss) << 16 | (m->htot - hss));
	jw(l + L_SYNC, (m->flags & ICEDP_M_VNEG ? 1u << 31 : 0) | (uint32_t)m->vsw << 16 | (m->flags & ICEDP_M_HNEG ? 1u << 15 : 0) |
	    m->hsw);
	jw(l + L_ACTIVE, (uint32_t)m->h << 16 | m->w);
	jw(p + P_INTF, rd(p + P_INTF) & ~0x10u);        /* no wide bus: the TPG at the full pixel clock */
	jw(l + L_MVID, mv);
	jw(l + L_NVID, nv);
	jw(p + P_DTO, 0);
	jw(l + L_VB, vb);
	jw(l + L_TU, tu);
	jw(l + L_VB2, vb2);
	/* msm_dp_panel_tpg_enable: the p0 timing generator for the mode, the checkered-rectangle pattern, BIST, the engine */
	vstart = (m->vtot - vss) * m->htot + (m->htot - hss);
	vend = (m->vtot - (vss - m->h)) * m->htot - 1 - (hss - m->w);
	lgroup("tpg (msm_dp_panel_tpg_enable)");
	jw(p + 0x18, (uint32_t)m->htot << 16 | m->hsw);
	jw(p + 0x1c, (uint32_t)m->vtot * m->htot);
	jw(p + 0x24, (uint32_t)m->vsw * m->htot);
	jw(p + 0x20, 0);
	jw(p + 0x28, 0);
	jw(p + 0x4c, (uint32_t)(m->htot - (hss - m->w) - 1) << 16 | (m->htot - hss));
	jw(p + 0x50, 0);
	jw(p + 0x2c, vstart);
	jw(p + 0x34, vend);
	for (uint32_t o = 0x30; o <= 0x48; o += 4) {
		if (o != 0x34) {
			jw(p + o, 0);                   /* V_START_F1, V_END_F1, ACTIVE_V_START / END F0 / F1 */
		}
	}
	jw(p + 0x58, 0);
	jw(p + P_TPG, 0x100);                           /* DP_TPG_CHECKERED_RECT_PATTERN */
	jw(p + P_TPGCFG, 0x5);                          /* BPP_8BIT | RGB */
	jw(p + P_BIST, 1);
	jw(p + P_TE, 1);
	lgroup("send video");
	jw(l + L_STATE, 0x80);                          /* SEND_VIDEO */
	lflush();
	rdy = intr2_wait(1, 500);                       /* READY_FOR_VIDEO */
	ok = wait_bits(l + L_READY, 1, 1, 10000, 1000);
	ml_begin();
	for (uint32_t i = 0; i < dp->ml.count; i++) {
		dp->ml.m[i].flags &= (uint8_t)~ICEDP_M_CHOSEN;
	}
	m->flags |= ICEDP_M_CHOSEN;
	dp->ml.chosen = idx;
	ml_end();
	dp->s3_idx = idx;
	say_q("s3 stream: tu %u valid_boundary %08x vb2 %08x (%s), mvid %x nvid %x; ready_for_video %s, mainlink_ready %08x %s\n", tu,
	    vb, vb2, fact ? "Linux's row" : "elden's integer form", mv, nv, rdy ? "yes" : "NO (500 ms)", rd(l + L_READY),
	    ok ? "(video bit set)" : "(video bit NOT set)");
	return true;
}

/* ---- DPA1 (icedpa 0x02 / 0x04 / 0x08): the DP controller's audio words (dp_reg.h:190, 204-210, 227-270: the link block) */
#define LA_LEVELS       0x044u                  /* REG_DP_MAINLINK_LEVELS */
#define LA_TIMING       0x080u                  /* MMSS_DP_AUDIO_TIMING_GEN .. _HBR_48 (0x080-0x098): read only here */
#define LA_CFG          0x200u                  /* MMSS_DP_AUDIO_CFG: bit 0 the audio engine */
#define LA_STATUS       0x204u
#define LA_PKT          0x208u
#define LA_ACR          0x210u
#define LA_RESET        0x214u                  /* AUDIO_CTRL_RESET: read only here */
#define LA_SDP          0x228u
#define LA_SDP2         0x22cu
#define LA_TS0          0x230u
#define LA_ST0          0x240u
#define LA_SDP3         0x24cu                  /* read only here */
#define LA_CM0          0x278u
#define LA_ISRC0        0x290u
#define LA_IF0          0x2a8u
#define LA_WORDS        15u                     /* the most journal entries dpa_up adds */

/* the link block's audio words may be touched: the link and link_intf branches on (and, for dpa_up, S3's stream) */
static bool
dpa_link_on(void)
{
	return BRANCH_ON(rd(dp->cc + CC_LINK)) && BRANCH_ON(rd(dp->cc + CC_LINK_INTF));
}

static void
dpa_peek(const char *when)
{
	vm_offset_t l = dp->dpl;

	say_q("dpa peek (%s): levels %08x timing %08x %08x %08x %08x %08x %08x %08x; cfg %08x status %08x pkt %08x %08x acr %08x "
	    "reset %08x\n", when, rd(l + LA_LEVELS), rd(l + LA_TIMING), rd(l + LA_TIMING + 4), rd(l + LA_TIMING + 8),
	    rd(l + LA_TIMING + 0xc), rd(l + LA_TIMING + 0x10), rd(l + LA_TIMING + 0x14), rd(l + LA_TIMING + 0x18), rd(l + LA_CFG),
	    rd(l + LA_STATUS), rd(l + LA_PKT), rd(l + LA_PKT + 4), rd(l + LA_ACR), rd(l + LA_RESET));
	say_q("dpa peek (%s): sdp_cfg %08x %08x %08x; timestamp %08x %08x stream %08x %08x copy %08x %08x isrc %08x %08x infoframe "
	    "%08x %08x %08x\n", when, rd(l + LA_SDP), rd(l + LA_SDP2), rd(l + LA_SDP3), rd(l + LA_TS0), rd(l + LA_TS0 + 4),
	    rd(l + LA_ST0), rd(l + LA_ST0 + 4), rd(l + LA_CM0), rd(l + LA_CM0 + 4), rd(l + LA_ISRC0), rd(l + LA_ISRC0 + 4),
	    rd(l + LA_IF0), rd(l + LA_IF0 + 4), rd(l + LA_IF0 + 8));
}

static void dpd_up(void);              /* DPA3 (below dpt_stop) */

/* msm_dp_audio_prepare's order (dp_audio.c:296-303): config_sdp (:135-159), the headers (:48-128), acr (:177-201), the
 * safe-to-exit level (:208-234), then (0x08) the engine (:241-252); 2 channels; once a plug (dp_thread) */
static void
dpa_up(void)
{
	static const uint32_t acr[3] = { 0x80004100u, 0x80004110u, 0x80004120u };      /* sel << 4 | 31 | 14 | 8: RBR HBR HBR2 */
	vm_offset_t l = dp->dpl;
	uint32_t ri = dp->s3_ri > 2 ? 2 : dp->s3_ri, ln = dp->s3_ln, lvl = ln == 4 ? 5 : ln == 2 ? 8 : 14, isrc, n0 = dp->nj;

	dp->dpa_done = true;
	if (!(dp->s3_done & S3_STREAM) || !dpa_link_on() || !BRANCH_ON(rd(dp->cc + CC_PIXEL0))) {
		say_q("dpa: S3's stream or its clocks are not on: nothing read or written\n");
		return;
	}
	if (dp->dpa & 2u) {
		dpa_peek("before");
	}
	if (!(dp->dpa & 4u)) {
		return;
	}
	if (!dp->dpa_basic && !(dp->dpa & 0x10u)) {
		say_q("dpa sdp: the sink's EDID offers no 2-channel LPCM (no basic-audio bit; icedpa 0x10 forces): nothing written\n");
		return;
	}
	if (dp->nj + LA_WORDS > J_MAX) {
		say_q("dpa sdp: S3's journal has %u of %u words: no room for the audio words: nothing written\n", dp->nj, J_MAX);
		return;
	}
	isrc = (rd(l + LA_ISRC0 + 4) >> 16) & 0xffu;   /* Linux keeps ISRC_1's HB3; our constant is for HB3 0 only */
	lgroup("dpa sdp (msm_dp_audio_prepare: config_sdp, the stream / timestamp / infoframe / copy / isrc headers, acr, level)");
	jw(l + LA_SDP, rd(l + LA_SDP) | 1u << 1 | 1u << 2 | 1u << 5 | (isrc == 0 ? 1u << 6 : 0) | 1u << 20);
	jw(l + LA_SDP2, rd(l + LA_SDP2) & ~3u);
	jw(l + LA_ST0, 0xce020000u);                    /* HB 00 02 00 01 (2 channels) with parity */
	jw(l + LA_ST0 + 4, 0x67010000u);
	jw(l + LA_TS0, 0x67010000u);                    /* HB 00 01 17 44 */
	jw(l + LA_TS0 + 4, 0x33443517u);
	jw(l + LA_IF0, 0x84840000u);                    /* HB 00 84 1b 44 */
	jw(l + LA_IF0 + 4, 0x3344d71bu);
	jw(l + LA_CM0, 0xd8050000u);                    /* HB 00 05 0f 00 */
	jw(l + LA_CM0 + 4, 0x00004b0fu);
	if (isrc == 0) {
		jw(l + LA_ISRC0, 0x71060000u);          /* HB 00 06 0f 00 */
		jw(l + LA_ISRC0 + 4, 0x00004b0fu);
	}
	jw(l + LA_ACR, acr[ri]);
	jw(l + LA_LEVELS, (rd(l + LA_LEVELS) & 0xfe0u) | lvl);
	lflush();
	dp->dpa_sdp = true;
	say_q("dpa sdp: %u words journalled (2 channels; acr %08x for %u Mbit/s; safe-to-exit level %u for %u lanes; isrc %s)\n",
	    dp->nj - n0, acr[ri], rate_khz[ri] / 100, lvl, ln, isrc == 0 ? "on" : "OFF (ISRC_1's HB3 not 0: its SDP left off)");
	if (dp->dpa & 2u) {
		dpa_peek("after sdp");
	}
	if (dp->dpa & 8u) {
		lgroup("dpa engine on (AUDIO_CFG bit 0)");
		jw(l + LA_CFG, rd(l + LA_CFG) | 1u);
		lflush();
		dp->dpa_on = true;
		dp->dpa_ms = dp->dpa_last = now_ms();
		if (dp->dpa & 0x40u) {
			say_q("dpa engine: ON while the link is up (the sample source: macOS's DisplayPort device through the ADSP's "
			    "DISPLAY_PORT_RX_0); cfg %08x status %08x mainlink_ready %08x state %08x\n", rd(l + LA_CFG), rd(l + LA_STATUS),
			    rd(l + L_READY), rd(l + L_STATE));
			dpd_up();                       /* DPA3: the macOS device asked, the DP graphs allowed */
			return;
		}
		say_q("dpa engine: ON for %u s (%s); cfg %08x status %08x mainlink_ready %08x state %08x\n", dp->dpa_hold,
		    (dp->dpa & 0x20u) ? "the sample source: the ADSP's DISPLAY_PORT_RX_0 tone, asked now" :
		    "no sample source: no LPASS DISPLAY_PORT_RX graph", rd(l + LA_CFG), rd(l + LA_STATUS), rd(l + L_READY),
		    rd(l + L_STATE));
		if (dp->dpa & 0x20u) {
			/* DPA2: the engine runs (S3's link up, the DPU's stream on, the SDPs set): the ADSP side may start its graphs */
			iceland_dpt_state = 0;
			__asm__ volatile ("dmb ish" ::: "memory");
			iceland_dpt_go = dp->dpt_s;
			__asm__ volatile ("dmb ish" ::: "memory");
			iceland_ipcc_dsp_kick();         /* a sound service asleep on the DSP doorbell looks at once */
			dp->dpt_asked = true;
			dp->dpt_seen = 0;
			say_q("dpa tone: the ADSP's sound service asked for %u s of 440 Hz (1 s on / 1 s off, -20 dBFS) on DISPLAY_PORT_RX_0\n",
			    dp->dpt_s);
		}
	}
}

/* DPA2: the ADSP side's state (IcelandAdspProbe.cpp dpt_*) as a word */
static const char *
dpt_name(uint32_t s)
{
	return s == 0 ? "not taken yet" : s == 1 ? "opening the graphs" : s == 2 ? "playing" : s == 3 ? "closing" : s == 4 ?
	       "closed" : s == 5 ? "FAILED (the graphs closed)" : "?";
}

/* DPA2: before the engine goes off (and so before any link change): the tone stopped and its graphs closed first. go = 0,
 * then a full barrier, then the state read: the ADSP side writes its state 1 before it reads go again (dpt_step), so one of
 * the two sees the other. Up to 3 s (a GPR call's own limit is 2 s); dp->mtx stays held (the ADSP thread never takes it). */
static void
dpt_stop(const char *why)
{
	uint32_t ms = 0, s;

	if (!dp->dpt_asked) {
		return;
	}
	dp->dpt_asked = false;
	iceland_dpt_go = 0;
	__asm__ volatile ("dmb ish" ::: "memory");
	iceland_ipcc_dsp_kick();
	s = iceland_dpt_state;
	if (s == 0) {
		say_q("%s: stop (%s): the ADSP never %s: nothing to close\n", (dp->dpa & 0x40u) ? "dpa dev: DP stream" : "dpa tone", why,
		    (dp->dpa & 0x40u) ? "opened the DP graphs (macOS did not play to the device)" : "took it (no sound service running?)");
		return;
	}
	while ((s == 1 || s == 2 || s == 3) && ms < 3000) {
		IOSleep(10);
		ms += 10;
		__asm__ volatile ("dmb ish" ::: "memory");
		s = iceland_dpt_state;
	}
	say_q("%s: stop (%s): the ADSP side %s after %u ms (state %u: %s), before the engine off\n", (dp->dpa & 0x40u) ?
	    "dpa dev: DP stream" : "dpa tone", why, s == 4 ? "closed the DP graphs" : s == 5 ?
	    "had failed and closed what it opened" : "did NOT confirm the close", ms, s, dpt_name(s));
}

/* DPA3 (icedpa 0x40): the macOS device asked once the engine runs (dpa_up), if the sink's CTA offers 2-channel LPCM. The
 * name: block 0's monitor name when it looks real (2+ characters, a letter, not one character repeated: the converter's
 * placeholder "AAA" is not), else "DisplayPort". The DP graphs are allowed (go = 1); the ADSP side opens them only while
 * macOS plays to the device. */
static void
dpd_up(void)
{
	char nm[16];
	uint32_t n = 0;
	bool letter = false, same = true;

	if (!dp->dpa_basic) {
		say_q("dpa dev: plug %u: the sink's EDID offers no 2-channel LPCM: no macOS device (the engine stays on alone)\n",
		    dp->plugs);
		return;
	}
	for (n = 0; n < sizeof(dp->mon) - 1 && dp->mon[n] != 0; n++) {
		letter = letter || (dp->mon[n] >= 'A' && dp->mon[n] <= 'Z') || (dp->mon[n] >= 'a' && dp->mon[n] <= 'z');
		same = same && dp->mon[n] == dp->mon[0];
	}
	while (n > 0 && dp->mon[n - 1] == ' ') {
		n--;
	}
	if (n >= 2 && letter && !same) {
		memcpy(nm, dp->mon, n);
		nm[n] = 0;
	} else {
		strlcpy(nm, "DisplayPort", sizeof(nm));
	}
	memcpy(iceland_dpa_dev_name, nm, sizeof(nm));
	iceland_dpt_state = 0;
	__asm__ volatile ("dmb ish" ::: "memory");
	iceland_dpt_go = 1;              /* device mode: the DP graphs may open whenever macOS plays to the device */
	dp->dpt_asked = true;
	dp->dpt_seen = 0;
	iceland_dpa_dev_want = dp->plugs != 0 ? dp->plugs : 1;
	__asm__ volatile ("dmb ish" ::: "memory");
	dp->dpd_asked = true;
	iceland_ipcc_dsp_kick();
	say_q("dpa dev: plug %u: macOS's DisplayPort audio device asked: \"%s\" (EDID name \"%s\"%s), 48 kHz 2 ch 16 bit LPCM; the "
	    "ADSP's DISPLAY_PORT_RX_0 graphs open when macOS plays to it, close when it is idle; no PRM message\n", dp->plugs, nm,
	    dp->mon, strcmp(nm, dp->mon) == 0 ? "" : ": not a real name");
}

/* DPA3: after the DP stream's stop (dpt_stop) and before the engine off: the device unpublished. want = 0, then up to 2 s for
 * the device's worker (it polls every 100 ms) to stop its IO and terminate it (has = 0). dp->mtx stays held (the worker never
 * takes it). */
static void
dpd_down(const char *why)
{
	uint32_t ms = 0;

	if (!dp->dpd_asked) {
		return;
	}
	dp->dpd_asked = false;
	iceland_dpa_dev_want = 0;
	__asm__ volatile ("dmb ish" ::: "memory");
	while (iceland_dpa_dev_has != 0 && ms < 2000) {
		IOSleep(10);
		ms += 10;
		__asm__ volatile ("dmb ish" ::: "memory");
	}
	say_q("dpa dev: unpublish (%s): macOS's DisplayPort device %s after %u ms, before the engine off\n", why,
	    iceland_dpa_dev_has == 0 ? "gone (its IO stopped, the device terminated)" : "NOT confirmed gone", ms);
}

static void
dpa_status(void)
{
	vm_offset_t l = dp->dpl;

	if (!dpa_link_on()) {
		return;
	}
	say_q("dpa engine: %u s: cfg %08x status %08x acr %08x sdp_cfg %08x; state %08x mainlink_ready %08x intr2 %08x\n",
	    (uint32_t)((now_ms() - dp->dpa_ms) / 1000), rd(l + LA_CFG), rd(l + LA_STATUS), rd(l + LA_ACR), rd(l + LA_SDP),
	    rd(l + L_STATE), rd(l + L_READY), rd(dp->dp + A_INTR2));
	if (dp->dpt_asked && (dp->dpa & 0x40u)) {
		uint32_t s = iceland_dpt_state;

		say_q("dpa dev: %u s: the DP stream %s (state %u)%s; macOS's device %s\n", (uint32_t)((now_ms() - dp->dpa_ms) / 1000),
		    s == 0 ? "not opened yet" : s == 4 ? "closed (idle)" : dpt_name(s), s, s == dp->dpt_seen ? "" : ", changed",
		    iceland_dpa_dev_has != 0 ? "published" : "NOT published (yet)");
		dp->dpt_seen = s;
	} else if (dp->dpt_asked) {
		uint32_t s = iceland_dpt_state;

		say_q("dpa tone: %u s: the ADSP side %s (state %u)%s\n", (uint32_t)((now_ms() - dp->dpa_ms) / 1000), dpt_name(s), s,
		    s == dp->dpt_seen ? "" : ", changed");
		dp->dpt_seen = s;
	}
}

/* msm_dp_audio_shutdown's (dp_audio.c:330-335): the engine off; then (ours) every audio word put back as found (the
 * journal, newest first); with the link's clocks off, nothing (S3's undo resets the controller) */
static void
dpa_off(const char *why)
{
	vm_offset_t l = dp->dpl;
	uint32_t n, on_s = dp->dpa_on ? (uint32_t)((now_ms() - dp->dpa_ms) / 1000) : 0;

	dpt_stop(why);                  /* DPA2: the ADSP's DP graphs stopped and closed before the engine and the link */
	dpd_down(why);                  /* DPA3: then macOS's DisplayPort device unpublished, still before the engine off */
	if (dp->dpa & 0x40u) {
		dp->dpa_done = false;   /* DPA3: armed again inside the plug (a mode change, the DPU's stream off and back) */
	}
	if (!dp->dpa_sdp && !dp->dpa_on) {
		return;
	}
	if (!dpa_link_on()) {
		say_q("dpa: off (%s): the link's clocks are off: the words left to S3's undo\n", why);
		dp->dpa_on = dp->dpa_sdp = false;
		return;
	}
	if (dp->dpa_on) {
		lgroup("dpa engine off (msm_dp_audio_enable false)");
		jw(l + LA_CFG, rd(l + LA_CFG) & ~1u);
		lflush();
	}
	n = junwind(l + LA_CFG, LA_IF0 + 8 - LA_CFG, 0) + junwind(l + LA_LEVELS, 4, 0);
	say_q("dpa: off (%s): engine %s after %u s, %u audio words put back (%u read back otherwise in all); cfg %08x sdp_cfg %08x acr "
	    "%08x levels %08x\n", why, dp->dpa_on ? "off" : "was not on", on_s, n, dp->jbad, rd(l + LA_CFG), rd(l + LA_SDP),
	    rd(l + LA_ACR), rd(l + LA_LEVELS));
	dp->dpa_on = dp->dpa_sdp = false;
}

/* ---- DP11: the link published for DP10's DPU half (iceland_dp_link.h); one source of truth: S3's dp->ml ------- */
/* UP: S3's link runs ml.chosen (trained, the controller's timing on the pixel clock): every FITTING mode published (the
 * best link's budget, the TMDS clock, the range limits, one layer mixer's width: a mode the trained link does not carry is
 * re-trained for by set_mode), in mkey's order, the chosen one marked; !UP: down. seq + 1 at each change. */
static void
lk_publish(bool up, const char *why)
{
	struct iceland_dp_link *k = &dp->lk;
	const struct icedp_modelist *l = &dp->ml;
	bool used[ICEDP_MODES_MAX] = { false };
	uint32_t n = 0, ch = ~0u, lim;

	if (!up && !k->up) {
		return;                                 /* down already: no change */
	}
	dp->lgen |= 1u;
	__asm__ volatile ("dmb ish" ::: "memory");
	k->seq++;
	k->up = k->n_modes = k->wide_bus = 0;
	k->chosen = 0;
	if (up && l->chosen < l->count) {
		for (n = 0; n < ICELAND_DP_MODES; n++) {
			uint32_t b = ~0u;
			uint64_t bk = 0;

			for (uint32_t i = 0; i < l->count; i++) {
				if (!used[i] && (l->m[i].flags & ICEDP_M_FITS) && (b == ~0u || mkey(&l->m[i]) > bk)) {
					bk = mkey(&l->m[i]);
					b = i;
				}
			}
			if (b == ~0u) {
				break;
			}
			const struct icedp_mode *m = &l->m[b];
			struct iceland_dp_mode *o = &k->modes[n];

			used[b] = true;
			dp->lmap[n] = (uint8_t)b;
			o->pclk_khz = m->pclk_khz;
			o->vrefresh_mhz = m->refresh_mhz;
			o->hdisplay = m->w;
			o->hfp = m->hfp;
			o->hsync = m->hsw;
			o->hbp = (uint16_t)(m->htot - m->w - m->hfp - m->hsw);
			o->vdisplay = m->h;
			o->vfp = m->vfp;
			o->vsync = m->vsw;
			o->vbp = (uint16_t)(m->vtot - m->h - m->vfp - m->vsw);
			o->hsync_neg = (m->flags & ICEDP_M_HNEG) ? 1 : 0;
			o->vsync_neg = (m->flags & ICEDP_M_VNEG) ? 1 : 0;
			o->preferred = (uint8_t)(bk >> 63);     /* the EDID's preferred, or the CTA 1080p60 for a placeholder EDID */
			o->interlaced = 0;
			if (b == l->chosen) {
				ch = n;
			}
		}
		k->n_modes = n;
		k->chosen = ch == ~0u ? 0 : ch;
		k->up = ch != ~0u;
		k->lanes = dp->s3_ln;
		k->rate_khz = rate_khz[dp->s3_ri];
		lim = (uint32_t)((uint64_t)rate_khz[dp->s3_maxri] * 8 * dp->s3_maxln * 994 / 24000);
		lim = l->tmds_max_khz && l->tmds_max_khz < lim ? l->tmds_max_khz : lim;
		k->max_pclk_khz = l->range_pclk_khz && l->range_pclk_khz < lim ? l->range_pclk_khz : lim;
		k->edid_len = dp->eblocks >= 2 ? 256 : 128;
		memcpy(k->edid, dp->edid, k->edid_len);
	}
	__asm__ volatile ("dmb ish" ::: "memory");
	dp->lgen++;
	if (k->up) {
		const struct iceland_dp_mode *c = &k->modes[k->chosen];

		say_q("s3 dpu: link published UP (%s): seq %u, %u modes, chosen %u = %ux%u@%u.%03u (%u kHz), %u Mbit/s a lane x %u, max "
		    "pixel clock %u kHz, wide bus 0\n", why, k->seq, k->n_modes, k->chosen, c->hdisplay, c->vdisplay, c->vrefresh_mhz / 1000,
		    c->vrefresh_mhz % 1000, c->pclk_khz, k->rate_khz / 100, k->lanes, k->max_pclk_khz);
	} else {
		say_q("s3 dpu: link published DOWN (%s): seq %u%s\n", why, k->seq, up ? " (the chosen mode is not among the published: "
		    "NOT up)" : "");
	}
}

/* before the link changes under it, the DPU lets go: the link published down, then up to 1.5 s for DP10's thread (it polls
 * every 100 ms) to stop INTF_0, which it does after iceland_dp_stream(false) (Linux's order: the encoder off before the
 * DP stream and link, dpu_encoder.c / dp_display.c); dp->mtx let go while waiting (stream() takes it) */
static void
s3_release(const char *why)
{
	uint32_t ms = 0;

	dpa_off(why);                                   /* DPA1: the audio engine off before the link changes (Linux's order) */
	lk_publish(false, why);
	while (dp->dpu_on && ms < 1500) {
		lck_mtx_unlock(dp->mtx);
		IOSleep(10);
		ms += 10;
		lck_mtx_lock(dp->mtx);
	}
	if (ms) {
		say_q("s3 dpu: %s: the DPU %s after %u ms\n", why, dp->dpu_on ? "did NOT let go (going on without it)" : "let go", ms);
		dp->dpu_on = 0;
	}
}

/* pix: the pixel branch off too (a re-time); the undo keeps it until the p0 words are put back (p0 is read only clocked) */
static void
s3_stream_off(bool pix)
{
	vm_offset_t p = dp->dpp0;
	bool idle;

	lgroup("stream off (msm_dp_panel_tpg_disable, push idle)");
	jw(p + P_TPG, 0);
	jw(p + P_BIST, 0);
	jw(p + P_TE, 0);
	jw(dp->dpl + L_STATE, 0x100);                   /* PUSH_IDLE */
	lflush();
	idle = intr2_wait(8, 30);                       /* IDLE_PATTERN_SENT */
	if (pix) {
		branch_off(CC_PIXEL0, &dp->w_pxb);
	}
	dp->s3_done &= ~S3_STREAM;
	say_q("s3 stream off: idle pattern %s; pixel0 branch %08x\n", idle ? "sent" : "NOT confirmed in 30 ms", rd(dp->cc + CC_PIXEL0));
}

static void
s3_down(const char *why, bool keep)
{
	vm_offset_t q = dp->qmp, c = dp->cc;
	uint32_t n0 = dp->jn, pd;
	bool sink = !dp->gone, lk, px;

	say("s3: undo (%s), steps %#x, %s\n", why, dp->s3_done, sink ? "the sink still there" : "the sink gone: no DPCD writes");
	dpa_off(why);                                   /* DPA1 (nothing when s3_release did it) */
	lk_publish(false, why);                       /* DP11 (s2_down's s3_release waited for the DPU already) */
	dp->dpu_on = 0;
	dp->jbad = 0;
	lk = BRANCH_ON(rd(c + CC_LINK)) && BRANCH_ON(rd(c + CC_LINK_INTF));
	px = BRANCH_ON(rd(c + CC_PIXEL0));
	if ((dp->s3_done & S3_STREAM) && lk && px) {
		s3_stream_off(false);
	}
	if ((dp->s3_done & S3_SINK) && sink) {
		lgroup("sink back as found");
		dw(0x102, 0);
		dwn(0x100, dp->f_d100, 2);
		dwn(0x107, dp->f_d107, 2);
		if (dp->dpcd[13] & 1) {
			dw(0x10a, dp->f_d10a);
		}
		dw(0x600, dp->f_d600);
		lflush();
	}
	if (dp->s3_done & S3_LINK) {
		/* msm_dp_ctrl_off_link (:2737-2751): mainlink off, the controller reset, the link clocks, the PHY */
		if (lk) {
			wr(dp->dpl, rd(dp->dpl) & ~1u);
		}
		wr(dp->dp + A_SW_RESET, dp->f_swreset | 1u);
		IOSleep(1);
		wr(dp->dp + A_SW_RESET, dp->f_swreset & ~1u);
	}
	if (lk) {                                       /* the link / p0 words only while their clocks run (else: the reset only) */
		junwind(dp->dpl, 0x1000, 0);
	}
	if (lk && px) {
		junwind(dp->dpp0, 0x1000, 0);
	}
	if (!lk || !px) {
		say("s3 undo: link %s, pixel0 %s: those blocks' words left to the controller reset\n", lk ? "on" : "OFF", px ? "on" : "OFF");
	}
	if (dp->s3_done & S3_PCLK) {                    /* the RCGs back on XO while both sources still run, then the branches */
		if (junwind(c + CC_PIXEL0_RCG, 0x14, 0)) {
			(void)rcg_update(CC_PIXEL0_RCG);
		}
		branch_off(CC_PIXEL0, &dp->w_pxb);
	}
	if (dp->s3_done & S3_LCLK) {
		if (junwind(c + CC_LINK_RCG, 8, 0)) {
			(void)rcg_update(CC_LINK_RCG);
		}
		s3_lclk_off();
	}
	if (dp->s3_done & S3_PHY) {                     /* qmp_combo_dp_power_off, then every word as found, PD_CTL last */
		pd = jfound(q + QD_PD_CTL);
		wr(q + QD_PD_CTL, 0x02);
		junwind(q, 0x4000, q + QD_PD_CTL);
		wr(q + QD_PD_CTL, pd);
		dp->jn++;
		if ((rd(q + QD_PD_CTL) & 0xff) != (pd & 0xff)) {
			dp->jbad++;
		}
	}
	say("s3: undone (%s): %u words put back, %u read back otherwise%s; dispcc link %08x link_intf %08x pixel0 %08x rcg %08x %08x; "
	    "dp_phy pd_ctl %02x status %02x\n", why, dp->jn - n0, dp->jbad, dp->jfull ? " (JOURNAL FULL: some words were not written)" :
	    "", rd(c + CC_LINK), rd(c + CC_LINK_INTF), rd(c + CC_PIXEL0), rd(c + CC_LINK_RCG + 4), rd(c + CC_PIXEL0_RCG + 4),
	    rd(q + QD_PD_CTL) & 0xff, rd(q + QD_STATUS) & 0xff);
	dp->nj = 0;
	dp->jfull = false;
	dp->s3_done = 0;
	dp->s3_on = false;
	dp->req = ~0u;
	ml_begin();
	dp->ml.link_khz = dp->ml.lanes = 0;
	dp->ml.chosen = ~0u;
	for (uint32_t i = 0; i < dp->ml.count; i++) {
		dp->ml.m[i].flags &= (uint8_t)~(ICEDP_M_CHOSEN | ICEDP_M_LINKED);
	}
	if (!keep) {
		dp->ml.count = 0;
	}
	ml_end();
}

/* the PAN messages queued behind the one being handled: an unplug / HPD low among them stops S3 (the sink is gone: no DPCD
 * write at the undo); the battery thread's copies can come in a batch (dp8s2: each plug's HPD low beside it).
 * DP11: from pan_one (a plug) dp->tail is the message being handled, so the queue behind it starts at tail + 1; from
 * dp_thread's own work (a mode change) every message was handled, tail == head, and the queue starts AT tail. dp9s2's mode
 * change started at tail + 1 == head + 1: the loop ran past head through the ring's old slots (PAN_SLOTS 8, 13 messages
 * seen) and stopped at the plug's own earlier "mux 1 (USB3)" message: a false HPD low, S3 undone, no signal. */
/* DP11: queued message I for port 0: 1 an unplug / HPD low / mux 0-1 / another SVID, 2 DP with HPD high, 0 neither */
static uint32_t
pan_kind(uint32_t i)
{
	const uint8_t *m = dp->msg[i % PAN_SLOTS];
	uint32_t op;

	memcpy(&op, m + 8, 4);
	if ((op & 0xff) != 0x16 || dp->len[i % PAN_SLOTS] < 21 || m[12] != 0) {
		return 0;
	}
	return ((op >> 16) != 0xff01 || !((m[20] >> 6) & 1) || m[14] == 0 || m[14] == 1) ? 1 : 2;
}

/* DP11 (the coordinator's ask after dp9s2): an HPD low / unplug queued at FROM during or just after S3's own link change may
 * be the converter's transient: up to 1.5 s (dp->mtx let go while sleeping) for an HPD high to follow it as the queue's last
 * word for port 0, then the sink count over AUX (when the PHY's AUX is powered: not inside a re-init). True: ride through,
 * dp_thread skips the queue up to that HPD high (pan_skip); false: the sink is gone. An IRQ_HPD is never a teardown (pan_one
 * reads the sink's status only). */
static bool
pan_transient(uint32_t from, const char *where)
{
	uint32_t hi = ~0u, ms = 0, cnt = 0, st = ~0u;
	uint8_t s[2] = { 0 };
	bool aux;

	for (;;) {
		hi = ~0u;
		for (uint32_t i = from; i != dp->head; i++) {
			const uint32_t k = pan_kind(i);

			hi = k == 2 ? i : k == 1 ? ~0u : hi;
		}
		if (hi != ~0u || ms >= 1500) {
			break;
		}
		lck_mtx_unlock(dp->mtx);
		IOSleep(50);
		ms += 50;
		lck_mtx_lock(dp->mtx);
	}
	if (hi == ~0u) {
		say_q("s3: %s: HPD low / unplug queued, no HPD high behind it in %u ms: the sink is gone\n", where, ms);
		return false;
	}
	aux = (rd(dp->qmp + QD_PD_CTL) & 0x04u) != 0;   /* DP_PHY_PD_CTL_AUX_PWRDN (the bit set: powered) */
	if (aux) {
		st = aux_try(true, true, 0x200, s, 2);
		cnt = (s[0] & 0x3fu) | ((s[0] >> 1) & 0x40u);
		if (st != 0 || cnt == 0) {
			say_q("s3: %s: HPD high again after %u ms but the sink count reads %u (aux %c): the sink is gone\n", where, ms, cnt,
			    aux_code(st));
			return false;
		}
	}
	dp->pan_skip = hi + 1;
	say_q("s3: %s: HPD low queued, HPD high again after %u ms, sink count %s%u: a transient, going on (PAN messages %u-%u skipped)\n",
	    where, ms, aux ? "" : "not read (the PHY's AUX is down for the re-init) ", cnt, from, hi);
	return true;
}

static bool
pan_gone(const char *where)
{
	for (uint32_t i = dp->tail + (dp->in_pan ? 1u : 0u); i != dp->head; i++) {
		if (pan_kind(i) == 1) {
			if (pan_transient(i, where)) {
				return false;           /* DP11: debounced */
			}
			dp->gone = true;
			say_q("s3: %s: the PAN queue already holds HPD low / an unplug (+%u ms after HPD): stop\n", where,
			    (uint32_t)(now_ms() - dp->up_ms));
			return true;
		}
	}
	return false;
}

/* DP11: a running link to another rate in place (msm_dp_ctrl_reinitialize_mainlink, dp_ctrl.c:2059-2087, as s3_link's own
 * retries do): the stream off with its pixel branch, mainlink off, the link clocks off, the PHY powered down, 20 ms. No
 * controller SW_RESET (that is the undo's: it would take S2's AUX set-up with it) and the sink's words stay as trained;
 * the journal keeps every first-found value, so the final undo is unchanged. */
static void
s3_reinit(void)
{
	if (dp->s3_done & S3_STREAM) {
		s3_stream_off(true);
	} else {
		branch_off(CC_PIXEL0, &dp->w_pxb);
	}
	lgroup("re-init for another rate (msm_dp_ctrl_reinitialize_mainlink)");
	jw(dp->dpl, rd(dp->dpl) & ~1u);
	s3_lclk_off();
	jw(dp->qmp + QD_PD_CTL, 0x02);
	lflush();
	IOSleep(20);
}

/* train at the rate mode `idx` needs (falling back as Linux does), re-pick on the trained link, start the test pattern;
 * REINIT (DP11): a link already runs (a mode change at another rate): s3_reinit first */
static bool
s3_go(uint32_t idx, bool reinit)
{
	uint8_t s[6];
	uint32_t ri;

	for (ri = 0; ri < dp->s3_maxri && (mwhy(&dp->ml.m[idx], ri, dp->s3_maxln) & 1); ri++) {
	}
	if (dp->rate_try != ~0u && MIN(dp->rate_try, dp->s3_maxri) > ri) {
		/* MERGE (kit2-all), icedp_rate_try: the faster link first when the sink (and icedp_rate) allows; s3_link's fallback
		 * (the rate down on a clock-recovery failure, Linux's) still ends at the rate the mode needs or below */
		say("s3 rate: icedp_rate_try: trained first at %u Mbit/s a lane (mode %u needs %u; sink / icedp_rate max %u)\n",
		    rate_khz[MIN(dp->rate_try, dp->s3_maxri)] / 100, idx, rate_khz[ri] / 100, rate_khz[dp->s3_maxri] / 100);
		ri = MIN(dp->rate_try, dp->s3_maxri);
	}
	dp->lchg_ms = now_ms();                         /* DP11: the debounce's window */
	if (reinit) {
		s3_reinit();
	}
	dp->crn = dp->eqn = 0;
	if (!s3_link(ri, dp->s3_maxri, dp->s3_maxln)) {
		say("s3 train: FAILED (%s)\n", dp->gone ? "the sink went away" : "every fallback tried");
		s3_down(dp->gone ? "HPD low queued" : "link training failed", true);
		return false;
	}
	(void)aux_try(true, true, 0x202, s, 6);
	say("s3 train: PASSED at %u Mbit/s a lane x %u lanes (attempt %u, CR %u reads, EQ %u reads, TPS%u, v%u p%u); 202-207 %02x %02x "
	    "%02x %02x %02x %02x\n", rate_khz[dp->s3_ri] / 100, dp->s3_ln, dp->s3_tries, dp->crn, dp->eqn, dp->tps, dp->tv, dp->tp,
	    s[0], s[1], s[2], s[3], s[4], s[5]);
	ml_begin();
	dp->ml.link_khz = rate_khz[dp->s3_ri];
	dp->ml.lanes = dp->s3_ln;
	ml_end();
	if (mwhy(&dp->ml.m[idx], dp->s3_ri, dp->s3_ln)) {
		uint32_t b = mpick(dp->s3_ri, dp->s3_ln, ICEDP_M_LINKED);

		say("s3 pick: mode %u does not fit the trained link: mode %u instead\n", idx, b);
		if (b == ~0u) {
			s3_down("no mode fits the trained link", true);
			return false;
		}
		idx = b;
	} else {
		(void)mpick(dp->s3_ri, dp->s3_ln, ICEDP_M_LINKED);
	}
	/* msm_dp_ctrl_prepare_stream_on: the sink's training pattern off */
	lgroup("clear pattern");
	dw(0x102, 0);
	lflush();
	IOSleep(dp->eq_us / 1000 + 1);
	if (pan_gone("before the stream")) {
		s3_down("HPD low queued", true);
		return false;
	}
	if (!s3_stream(idx)) {
		s3_down("pixel clock", true);
		return false;
	}
	dp->lchg_ms = now_ms();
	return true;
}

static void
s3_say_on(const char *tag)
{
	const struct icedp_mode *m = &dp->ml.m[dp->s3_idx];

	if (dp->out) {                                  /* DP11: no hold time; the TPG until the DPU's stream on */
		say_q("s3: test pattern on the monitor (mode %ux%u@%u, %u Mbit/s a lane, %u lanes)%s: the TPG's checkered rectangles until "
		    "the DPU's stream on; the link held while the sink is plugged (icedp_out=%u) (+%u ms after HPD)\n", m->w, m->h,
		    (m->refresh_mhz + 500) / 1000, rate_khz[dp->s3_ri] / 100, dp->s3_ln, tag, dp->out, (uint32_t)(now_ms() - dp->up_ms));
	} else {
		say_q("s3: test pattern on the monitor (mode %ux%u@%u, %u Mbit/s a lane, %u lanes)%s: the TPG's checkered rectangles, held %u "
		    "s (+%u ms after HPD)\n", m->w, m->h, (m->refresh_mhz + 500) / 1000, rate_khz[dp->s3_ri] / 100, dp->s3_ln, tag,
		    dp->s3_hold, (uint32_t)(now_ms() - dp->up_ms));
	}
	dpcd_status("s3 stream");
}

static void
s3_up(void)
{
	const uint8_t *c = dp->dpcd;
	uint32_t idx, ri, ri0 = c[1] >= 0x14 ? 2 : c[1] >= 0x0a ? 1 : 0, lpin = dp->mux == 2 ? 4 : 2, ls = c[2] & 0x1f;
	uint8_t v = 0;

	if (ri0 > dp->rate_cap) {
		/* MERGE (kit2-all), icedp_rate=<Mbit/s>: the link's top rate held below the sink's (the pick, the fallback's top
		 * and the modes published to the DPU all follow it) */
		say("s3 rate: icedp_rate=%u: the sink offers %u Mbit/s a lane: at most %u\n", rate_khz[dp->rate_cap] / 100,
		    rate_khz[ri0] / 100, rate_khz[dp->rate_cap] / 100);
		ri0 = dp->rate_cap;
	}
	dp->gone = false;
	dp->nj = dp->jn = dp->jbad = 0;
	dp->s3_maxri = ri0;
	dp->s3_maxln = ls >= 4 && lpin == 4 ? 4 : ls >= 2 ? 2 : 1;
	dp->cr_us = (c[0] >= 0x14 || (c[14] & 0x7f) == 0) ? 100 : ((c[14] & 0x7f) > 4 ? 4 : (c[14] & 0x7f)) * 4000;
	dp->eq_us = (c[14] & 0x7f) == 0 ? 400 : ((c[14] & 0x7f) > 4 ? 4 : (c[14] & 0x7f)) * 4000;
	say("s3: start (icedp_s3=%#x): sink max %u Mbit/s a lane x %u lanes, pins %u lanes: at most %u Mbit/s x %u (no HBR3 tables); "
	    "CR wait %u us, EQ wait %u us (+%u ms after HPD)\n", dp->s3, rate_khz[ri0] / 100, ls, lpin, rate_khz[ri0] / 100,
	    dp->s3_maxln, dp->cr_us, dp->eq_us, (uint32_t)(now_ms() - dp->up_ms));
	s3_branch();
	s3_settle();
	if (pan_gone("after the settle")) {
		return;                                 /* (nothing of S3's written yet) */
	}
	s3_edid_modes();
	ml_begin();
	dp->ml.max_link_khz = rate_khz[ri0];
	dp->ml.max_lanes = dp->s3_maxln;
	ml_end();
	idx = mpick(ri0, dp->s3_maxln, ICEDP_M_FITS);
	if (idx == ~0u) {
		say("s3: no mode fits the link, the TMDS clock and the range limits: stop (S2 still holds AUX)\n");
		return;
	}
	for (ri = 0; ri < ri0 && (mwhy(&dp->ml.m[idx], ri, dp->s3_maxln) & 1); ri++) {
	}
	say("s3 pick: mode %u %ux%u@%u.%03u (%s%s), trained at %u Mbit/s a lane x %u, the lowest rate it fits\n", idx, dp->ml.m[idx].w,
	    dp->ml.m[idx].h, dp->ml.m[idx].refresh_mhz / 1000, dp->ml.m[idx].refresh_mhz % 1000, msrc[dp->ml.m[idx].src],
	    mkey(&dp->ml.m[idx]) >> 63 ? (dp->ml.placeholder ? ", the CTA 1920x1080 at 60 Hz: the EDID is a placeholder" :
	    ", the EDID's preferred") : ", the largest fitting", rate_khz[ri] / 100, dp->s3_maxln);
	/* the sink's link words as found (put back at the undo), then D0 (msm_dp_aux_link_power_up, dp_link.c:50-77) */
	(void)aux_try(true, true, 0x100, dp->f_d100, 2);
	(void)aux_try(true, true, 0x107, dp->f_d107, 2);
	(void)aux_try(true, true, 0x10a, &dp->f_d10a, 1);
	(void)aux_try(true, true, 0x600, &dp->f_d600, 1);
	dp->s3_done |= S3_SINK;
	lgroup("sink d0");
	v = (uint8_t)((dp->f_d600 & ~7u) | 1u);
	for (uint32_t i = 0; i < 3 && dw(0x600, v) != 0; i++) {
		IOSleep(1);
	}
	lflush();
	if (!s3_go(idx, false)) {
		return;
	}
	dp->s3_on = true;
	dp->s3_ms = dp->s3_last = now_ms();
	s3_say_on("");
	lk_publish(true, "link up");                    /* DP11: DP10's DPU takes it from here (icedp_out) */
}

/* a mode change (iceland_dp_set_mode or icedp_s3 0x8's test): re-timed when the trained link carries it, else re-trained;
 * DP11: the DPU let go first (the link published down), the link published up again after (seq + 1 each) */
static void
s3_setmode(uint32_t idx)
{
	struct icedp_mode *m = &dp->ml.m[idx];

	dp->lchg_ms = now_ms();
	s3_release("mode change");
	if (!mwhy(m, dp->s3_ri, dp->s3_ln)) {
		say_q("s3 mode change: %u -> %u (%ux%u@%u): the trained link carries it: re-timed\n", dp->s3_idx, idx, m->w, m->h,
		    (m->refresh_mhz + 500) / 1000);
		s3_stream_off(false);                   /* the pixel RCG re-pointed while it runs (an RCG with its root off may not update) */
		if (!s3_stream(idx)) {
			s3_down("mode change: no pixel clock", true);
			return;
		}
	} else {
		say_q("s3 mode change: %u -> %u (%ux%u@%u): needs another rate: re-trained in place\n", dp->s3_idx, idx, m->w, m->h,
		    (m->refresh_mhz + 500) / 1000);
		/* DP11: not s3_down + s3_go (dp9s2): that undo pulsed the controller's SW_RESET under S2's AUX set-up, put the
		 * sink's words back and cleared s3_on; the link is now re-initialised in place and trained again */
		if (!s3_go(idx, true)) {
			return;                         /* (s3_go's failure paths undo everything) */
		}
	}
	s3_say_on(" after the mode change");
	dp->lchg_ms = now_ms();
	lk_publish(true, "mode change");
}

static void
s3_status(void)
{
	vm_offset_t l = dp->dpl;

	say_q("s3 hold %u s: state %08x mainlink_ready %08x intr2 %08x; p0 timing engine %08x tpg %08x; dispcc link %08x pixel0 %08x; "
	    "dp_phy status %02x\n", (uint32_t)((now_ms() - dp->s3_ms) / 1000), rd(l + L_STATE), rd(l + L_READY), rd(dp->dp + A_INTR2),
	    rd(dp->dpp0 + P_TE), rd(dp->dpp0 + P_TPG), rd(dp->cc + CC_LINK), rd(dp->cc + CC_PIXEL0), rd(dp->qmp + QD_STATUS) & 0xff);
	dpcd_status("s3 hold");
}

static void
s2_down(const char *why)
{
	if (!dp->up && dp->done == 0) {
		return;
	}
	say("s2: undo (%s), steps done %#x, in reverse order\n", why, dp->done);
	s3_release(why);                                /* DP11: the DPU's INTF_0 stops before the DP stream / link go */
	if (dp->s3_done || dp->ml.count) {
		s3_down(why, false);                    /* DP9: S3 first (it still needs AUX for the sink's words) */
	}
	if (dp->done & DP_AUX) {
		s2_aux_undo();
	}
	if (dp->done & DP_SBU) {
		s2_sbu_undo();
	}
	if (dp->done & DP_PHY) {
		s2_phy_undo();
	}
	if (dp->done & DP_CLK) {
		s2_clk_undo();
	}
	dp->done = 0;
	dp->up = false;
	say("s2: undone (%s)\n", why);
}

static void
s2_up(void)
{
	dp->plugs++;
	dp->up = true;
	dp->up_ms = now_ms();
	dp->dpa_done = false;                           /* DPA1: once a plug */
	say("s2: plug %u: pin %c, mux %u, orientation %s (gpio60): steps %#x\n", dp->plugs, dp->pin ? 'A' + dp->pin - 1 : '-', dp->mux,
	    (rd(dp->t60 + 4) & 1) ? "reverse" : "normal", dp->bits & 0x3eu);
	if (dp->census && !dp->census_plug) {
		dp->census_plug = true;
		census("plug");
	}
	dp->rev = rd(dp->t60 + 4) & 1u;
	if (!(dp->bits & DP_CLK)) {
		say("s2: stop before step clk (0x02 not on the line)\n");
		return;
	}
	if (!s2_clk()) {
		dp->done |= DP_CLK;                     /* (its own partial writes are undone too) */
		s2_down("step clk failed");
		return;
	}
	dp->done |= DP_CLK;
	if (!(dp->bits & DP_PHY)) {
		say("s2: stop before step phy (0x04 not on the line); held until unplug or %u s\n", dp->hold_s);
		return;
	}
	dp->done |= DP_PHY;
	if (!s2_phy()) {
		s2_down("step phy failed");
		return;
	}
	if (!(dp->bits & DP_SBU)) {
		say("s2: stop before step sbu (0x08 not on the line); held until unplug or %u s\n", dp->hold_s);
		return;
	}
	dp->done |= DP_SBU;
	if (!s2_sbu()) {
		s2_down("step sbu failed");
		return;
	}
	if (!(dp->bits & DP_AUX)) {
		say("s2: stop before step aux (0x10 not on the line); held until unplug or %u s\n", dp->hold_s);
		return;
	}
	dp->done |= DP_AUX;
	if (!s2_aux()) {
		s2_down("step aux failed");
		return;
	}
	if (!(dp->bits & DP_EDID)) {
		say("s2: stop before step edid (0x20 not on the line); held until unplug or %u s\n", dp->hold_s);
		return;
	}
	if (!s2_edid()) {
		s2_down("step edid failed");
		return;
	}
	say("s2: all steps done (DPCD and EDID read); AUX held until unplug or %u s\n", dp->hold_s);
	if (dp->s3 & 1u) {
		s3_up();                                /* DP9 */
	}
}

/* one PAN message: decoded as Linux pmic_glink_altmode.c:530-600 (32 bytes; opcode low byte 0x16 = notify, SVID above) */
static void
pan_one(const uint8_t *m, uint32_t n)
{
	uint32_t op, svid, port, orient, mux, pin, hpd, irq;

	memcpy(&op, m + 8, 4);
	svid = op >> 16;
	if ((op & 0xff) != 0x16 || n < 21) {
		say("pan: opcode %#x, %u bytes (not a notification)\n", op, n);
		return;
	}
	port = m[12];
	orient = m[13];
	mux = m[14];
	pin = m[20] & 0x3f;
	hpd = (m[20] >> 6) & 1;
	irq = m[20] >> 7;
	say("pan: port %u svid %04x (opcode %#x) orientation %u (%s) mux %u (%s) vid %04x payload svid %04x pin %c hpd %u irq_hpd %u, "
	    "%u bytes\n", port, svid, op, orient, orient == 0 ? "normal" : orient == 1 ? "reverse" : "none", mux,
	    mux == 0 ? "none" : mux == 1 ? "USB3" : mux == 2 ? "DP 4 lanes" : mux == 3 ? "USB3 + DP" : "other", m[16] | m[17] << 8,
	    m[18] | m[19] << 8, pin ? 'A' + pin - 1 : '-', hpd, irq, n);
	if (port != 0 || !(dp->bits & 0x3eu)) {
		return;
	}
	if (!hpd || mux == 0 || svid != 0xff01) {
		dp->wait_unplug = false;                /* DP9 */
	}
	if (svid == 0xff01 && hpd && (mux == 2 || mux == 3) && !dp->up && dp->wait_unplug) {
		say("s3: HPD high again on the plug S3's hold ended: not re-run until an unplug\n");
	} else if (svid == 0xff01 && hpd && (mux == 2 || mux == 3) && !dp->up) {
		if (dp->plugs >= dp->tries) {
			say("s2: plug ignored: %u plugs this boot (icedp_tries)\n", dp->plugs);
			return;
		}
		dp->pin = pin;
		dp->mux = mux;
		s2_up();
	} else if (dp->up && (svid != 0xff01 || !hpd || mux == 0 || mux == 1)) {
		if (dp->s3_on && now_ms() - dp->lchg_ms < 3000 && pan_transient(dp->tail, "HPD low within 3 s of S3's link change")) {
			return;                         /* DP11: debounced (dp_thread skips to the HPD high behind it) */
		}
		dp->gone = true;                        /* DP9: no DPCD write in S3's undo */
		s2_down(svid != 0xff01 ? "another SVID" : !hpd ? "HPD low" : "mux not DP");
	} else if (dp->up && dp->out && (dp->s3 & 1u) && !dp->s3_on && svid == 0xff01 && hpd && !irq && (mux == 2 || mux == 3)) {
		/* DP11: icedp_out: every plug brings the link up. S2 still holds a plug whose S3 link is gone (S3 failed, or the
		 * unplug's PAN was never seen): this HPD high is taken as a new plug */
		say("s2: HPD high while S2 holds a plug with no S3 link (icedp_out: every plug brings the link up): plugged again\n");
		s2_down("HPD high again, no S3 link");
		if (dp->plugs >= dp->tries) {
			say("s2: plug ignored: %u plugs this boot (icedp_tries)\n", dp->plugs);
			return;
		}
		dp->pin = pin;
		dp->mux = mux;
		s2_up();
	} else if (dp->up && irq && (dp->done & DP_AUX)) {
		dpcd_status("IRQ_HPD");
	}
}

static void
dp_thread(__unused void *arg, __unused wait_result_t wr0)
{
	uint64_t t0 = now_ms(), last_say = 0;
	bool censused = dp->census == 0;

	for (;;) {
		lck_mtx_lock(dp->mtx);                  /* DP11: let go only while sleeping (and in s3_release's wait) */
		uint64_t t = now_ms();

		if (!censused && t - t0 >= 1000ull * dp->census_at) {
			censused = true;
			census("boot");
		}
		if (!dp->i2c_done && t - t0 >= 1000ull * dp->i2ctest_at) {
			i2c_selftest();
		}
		while (dp->tail != dp->head) {
			uint32_t s = dp->tail % PAN_SLOTS;

			__asm__ volatile ("dmb ish" ::: "memory");
			if ((int32_t)(dp->pan_skip - dp->tail) > 0) {
				say("pan: message %u skipped (a transient S3 rode through)\n", dp->tail);
			} else {
				dp->in_pan = true;      /* DP11: pan_gone scans from tail + 1 */
				pan_one(dp->msg[s], dp->len[s]);
				dp->in_pan = false;
			}
			dp->tail++;
		}
		t = now_ms();                           /* DP9: after the steps a plug ran (else t - up_ms / s3_ms wraps) */
		/* DP11: with icedp_out the link stays while the sink is plugged: no S3 hold, no 0x8 test, no S2 hold while S3 runs */
		if (dp->s3_on && !dp->out && t - dp->s3_ms >= 1000ull * dp->s3_hold) {
			dp->wait_unplug = true;
			s2_down("icedp_s3_hold time");  /* DP9: everything undone; the picture ends */
		} else if (dp->s3_on && dp->req != ~0u) {
			uint32_t r = dp->req;

			dp->req = ~0u;
			s3_setmode(r);
		} else if (dp->s3_on && (dp->s3 & 8u) && !dp->out && !dp->s3_sw && t - dp->s3_ms >= 500ull * dp->s3_hold) {
			uint32_t b = ~0u, cur = dp->s3_idx;
			uint64_t bk = 0;

			dp->s3_sw = true;               /* icedp_s3 0x8: the next best fitting mode of another size, once */
			for (uint32_t i = 0; i < dp->ml.count; i++) {
				const struct icedp_mode *m = &dp->ml.m[i];
				uint64_t k = (m->refresh_mhz >= 59000 && m->refresh_mhz <= 61000 ? 1ull << 62 : 0) |
				    (uint64_t)m->w * m->h << 24 | m->refresh_mhz >> 8;

				if ((m->flags & ICEDP_M_FITS) && (m->w != dp->ml.m[cur].w || m->h != dp->ml.m[cur].h) && k > bk) {
					bk = k;
					b = i;
				}
			}
			if (b == ~0u) {
				say("s3 mode change test: no other fitting mode\n");
			} else {
				s3_setmode(b);
			}
		} else if (dp->s3_on && t - dp->s3_last >= (dp->out ? 60000u : 15000u)) {
			dp->s3_last = t;
			s3_status();
		}
		/* DPA1 (icedpa 0x02 / 0x04 / 0x08): once a plug, icedpa_at s after S3's link up (with icedp_out: the DPU's stream on) */
		if (dp->dpa_on && !(dp->dpa & 0x40u) && t - dp->dpa_ms >= 1000ull * dp->dpa_hold) {
			dpa_off("icedpa_hold time");    /* (DPA3: no hold with the device; the engine stays on while the link is up) */
		} else if (dp->dpa_on && t - dp->dpa_last >= ((dp->dpa & 0x40u) ? 60000u : 10000u)) {
			dp->dpa_last = t;
			dpa_status();
		} else if ((dp->dpa & 0xeu) && !dp->dpa_done && dp->s3_on && (dp->s3_done & S3_STREAM) && (!dp->out || dp->dpu_on) &&
		    t - dp->s3_ms >= 1000ull * dp->dpa_at) {
			dpa_up();
		}
		if (dp->up && !(dp->out && dp->s3_on) && t - dp->up_ms >= 1000ull * dp->hold_s) {
			s2_down("icedp_hold time");
		}
		if ((dp->bits & DP_PAN) && t - last_say >= 300000) {
			last_say = t;
			say("pan: %u message%s seen, %u lost; s2 %s, plugs %u\n", dp->seen, dp->seen == 1 ? "" : "s", dp->lost,
			    dp->up ? "up" : "down", dp->plugs);
		}
		if (censused && dp->i2c_done && !(dp->bits & DP_PAN)) {
			say("census / i2ctest only: the thread ends\n");
			lck_mtx_unlock(dp->mtx);
			return;
		}
		lck_mtx_unlock(dp->mtx);
		IOSleep(50);
	}
}

/*
 * MERGE (kit2-all, 01 Dec; the owner: "train the faster link"): two S3 words, both absent by default (S3 as DP11: the
 * sink's top rate as the limit, trained at the lowest rate the picked mode fits -- CTA 1080p60 at HBR 2.7 on two lanes).
 *   icedp_rate=1620|2700|5400   the link's top rate (Mbit/s a lane, or 0 / 1 / 2 as the rate index); below the sink's,
 *                               it caps the pick, the fallback's top and the modes published to the DPU
 *   icedp_rate_try=hbr2|hbr|rbr (or 5400|2700|1620, 2|1|0): train first at that rate when the sink and icedp_rate allow,
 *                               even when the mode fits a lower one (the faster link: a later mode change within its budget
 *                               is re-timed, not re-trained); s3_link's fallback is kept (Linux's: the rate down after a
 *                               clock-recovery failure, half the lanes at the top rate after an equalisation failure with
 *                               the clocks recovered), and s3_go's re-pick on the trained link as before
 * Each value is parsed as a number or a word (a char buffer: PE_parse_boot_argn copies a word, or stores a number in 8
 * bytes). An unknown value: the word ignored, said once.
 */
static uint32_t
dp_rate_word(const char *word, uint32_t none, char *said, size_t said_len)
{
	union {
		char s[8];
		uint64_t n;
	} v;
	uint32_t ri = none;

	bzero(&v, sizeof(v));
	if (!PE_parse_boot_argn(word, &v, sizeof(v))) {
		return none;
	}
	v.s[7] = 0;
	if ((v.s[0] | 0x20) == 'h' || (v.s[0] | 0x20) == 'r') {
		ri = strcmp(v.s, "hbr2") == 0 || strcmp(v.s, "HBR2") == 0 ? 2 : strcmp(v.s, "hbr") == 0 || strcmp(v.s, "HBR") == 0 ? 1 :
		    strcmp(v.s, "rbr") == 0 || strcmp(v.s, "RBR") == 0 ? 0 : none;
		(void)snprintf(said, said_len, "%s", v.s);
	} else {
		ri = v.n == 5400 || v.n == 2 ? 2 : v.n == 2700 || v.n == 1 ? 1 : v.n == 1620 || v.n == 0 ? 0 : none;
		(void)snprintf(said, said_len, "%llu", (unsigned long long)v.n);
	}
	if (ri == none) {
		say_q("icedp: %s=%s: not 1620 / 2700 / 5400 (rbr / hbr / hbr2): ignored\n", word, said);
	}
	return ri;
}

void
iceland_dp_init(void)
{
	uint32_t census = 0, bits = 0, i2ctest = 0, rate_cap, rate_try, dpa = 0;
	char cap_s[24] = "", try_s[24] = "";
	PE_Video video;
	thread_t thread;

	(void)PE_parse_boot_argn("icedp_census", &census, sizeof(census));
	(void)PE_parse_boot_argn("icedp", &bits, sizeof(bits));
	(void)PE_parse_boot_argn("icedp_i2ctest", &i2ctest, sizeof(i2ctest));
	(void)PE_parse_boot_argn("icedpa", &dpa, sizeof(dpa));         /* DPA1 (absent: 0, nothing) */
	dpa &= 0x7fu;                                   /* DPA2: + 0x20 TONE; DPA3: + 0x40 DEVICE */
	if (dpa & 0x40u) {
		dpa &= ~0x20u;                          /* DPA3: the device's stream takes the DP graphs: no tone with it */
	}
	if (dpa & 0x60u) {
		dpa |= 8u;                              /* DPA2 / DPA3: the tone and the device need the engine */
	}
	if (dpa != 0 && psci_smp_hvc != 0) {
		/* QEMU's virt: no DP; the CTA parser alone, once, on the built-in sample block (no MMIO) */
		bool ok = (dpa & 1u) ? dpa_cta(dpa_sample, "qemu sample", 1, true) : false;

		printf("icedp: icedpa=%#x on QEMU's virt: %s; nothing else runs\n", dpa, (dpa & 1u) ? (ok ? "the CTA parser ran on the "
		    "sample block: 2-channel LPCM found" : "the CTA parser ran on the sample block: NOT found (parser fault)") :
		    "no CAPS bit: the parser not run");
	}
	if (census == 0 && bits == 0 && i2ctest == 0) {
		if (dpa != 0 && psci_smp_hvc == 0) {
			printf("icedp: icedpa=%#x needs icedp (its edid step 0x20; 0x02-0x08 also icedp_s3): nothing runs\n", dpa);
		}
		return;
	}
	rate_cap = dp_rate_word("icedp_rate", 2, cap_s, sizeof(cap_s));         /* MERGE: the faster-link words (above) */
	rate_try = dp_rate_word("icedp_rate_try", ~0u, try_s, sizeof(try_s));
	if (rate_try != ~0u) {
		printf("icedp: icedp_rate=%s icedp_rate_try=%s: S3's link at most %u Mbit/s a lane; trained first at %u Mbit/s when the "
		    "sink allows (the fallback as Linux's)\n", cap_s[0] ? cap_s : "(sink's)", try_s, rate_khz[rate_cap] / 100,
		    rate_khz[MIN(rate_try, rate_cap)] / 100);
	} else if (rate_cap != 2) {
		printf("icedp: icedp_rate=%s: S3's link at most %u Mbit/s a lane; trained at the lowest rate the mode fits\n", cap_s,
		    rate_khz[rate_cap] / 100);
	}
	bzero(&video, sizeof(video));
	if (psci_smp_hvc != 0 || PE_current_console(&video) != 0 || video.v_baseAddr != 0xfc800000ul || video.v_width != 3392 ||
	    video.v_height != 2400) {
		printf("icedp: icedp=%#x icedp_census=%u icedp_i2ctest=%u: not here (%s): nothing runs\n", bits, census, i2ctest,
		    psci_smp_hvc ? "QEMU's virt: no DP" : "not the Pad's panel");
		return;
	}
	dp = kalloc_data(sizeof(*dp), Z_WAITOK | Z_ZERO);
	if (dp == NULL || !maps()) {
		printf("icedp: no memory or no mapping: nothing runs\n");
		return;
	}
	dp->census = census;
	dp->bits = bits & (DP_PAN | DP_CLK | DP_PHY | DP_SBU | DP_AUX | DP_EDID | DP_I2CSET);
	dp->rate_cap = rate_cap;                        /* MERGE: icedp_rate (2: the sink's top) */
	dp->rate_try = rate_try;                        /* MERGE: icedp_rate_try (~0u: none) */
	dp->dpa = dpa | ((dpa & 8u) ? 4u : 0);          /* DPA1: the engine needs the SDP set-up */
	dp->dpa_at = (dpa & 0x40u) ? 8 : 20;           /* DPA3: the device 8 s after the link up / the DPU's stream on */
	dp->dpa_hold = 60;
	(void)PE_parse_boot_argn("icedpa_at", &dp->dpa_at, sizeof(dp->dpa_at));
	(void)PE_parse_boot_argn("icedpa_hold", &dp->dpa_hold, sizeof(dp->dpa_hold));
	dp->dpa_at = dp->dpa_at < 5 ? 5 : dp->dpa_at > 600 ? 600 : dp->dpa_at;
	dp->dpa_hold = dp->dpa_hold < 10 ? 10 : dp->dpa_hold > 600 ? 600 : dp->dpa_hold;
	dp->dpt_s = 20;                                 /* DPA2: icedpa_tone=S (2..120, at most the hold - 5) */
	(void)PE_parse_boot_argn("icedpa_tone", &dp->dpt_s, sizeof(dp->dpt_s));
	dp->dpt_s = dp->dpt_s < 2 ? 2 : dp->dpt_s > 120 ? 120 : dp->dpt_s;
	dp->dpt_s = dp->dpt_s > dp->dpa_hold - 5 ? dp->dpa_hold - 5 : dp->dpt_s;
	dp->s3_hold = 60;
	dp->req = ~0u;
	dp->ml.chosen = dp->ml.preferred = ~0u;
	dp->ml.version = ICEDP_MODES_VERSION;
	dp->mtx = lck_mtx_alloc_init(lck_grp_alloc_init("icedp", LCK_GRP_ATTR_NULL), LCK_ATTR_NULL);
	(void)PE_parse_boot_argn("icedp_out", &dp->out, sizeof(dp->out));      /* DP11: DP10's word, read here too */
	(void)PE_parse_boot_argn("icedp_s3", &dp->s3, sizeof(dp->s3));
	(void)PE_parse_boot_argn("icedp_s3_hold", &dp->s3_hold, sizeof(dp->s3_hold));
	dp->s3_hold = dp->s3_hold < 10 ? 10 : dp->s3_hold > 600 ? 600 : dp->s3_hold;
	if ((dp->s3 & 1u) && (dp->bits & 0x3eu) != 0x3eu) {
		printf("icedp: icedp_s3=%#x needs icedp's clk phy sbu aux edid steps (0x3e): S3 off\n", dp->s3);
		dp->s3 = 0;
	}
	dp->census_at = 60;
	dp->hold_s = 300;
	dp->tries = dp->out ? 8 : 4;                    /* DP11: icedp_out re-plugs a held plug with no link (pan_one) */
	(void)PE_parse_boot_argn("icedp_census_at", &dp->census_at, sizeof(dp->census_at));
	(void)PE_parse_boot_argn("icedp_hold", &dp->hold_s, sizeof(dp->hold_s));
	(void)PE_parse_boot_argn("icedp_tries", &dp->tries, sizeof(dp->tries));
	dp->census_at = dp->census_at < 5 ? 5 : dp->census_at > 3600 ? 3600 : dp->census_at;
	dp->hold_s = dp->hold_s < 30 ? 30 : dp->hold_s > 1800 ? 1800 : dp->hold_s;
	dp->i2ctest = i2ctest > 2 ? 2 : i2ctest;
	dp->i2ctest_at = 90;
	dp->i2c_done = i2ctest == 0;
	(void)PE_parse_boot_argn("icedp_i2ctest_at", &dp->i2ctest_at, sizeof(dp->i2ctest_at));
	dp->i2ctest_at = dp->i2ctest_at < 20 ? 20 : dp->i2ctest_at > 3600 ? 3600 : dp->i2ctest_at;
	if ((dp->bits & 0x3eu) && !(dp->bits & DP_PAN)) {
		dp->bits |= DP_PAN;                     /* the steps run on PAN notifications */
	}
	if ((dp->dpa & 0xeu) && !(dp->s3 & 1u)) {
		dp->dpa &= 0x11u;
	}
	say("init bits=%#x s3=%#x out=%u rate_cap=%u rate_try=%u tries=%u\n",
	    dp->bits, dp->s3, dp->out, dp->rate_cap, dp->rate_try, dp->tries);
	if (dp->bits & DP_PAN) {
		iceland_dp_pan_on = 1;
	}
	if (kernel_thread_start(dp_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}

/*
 * DP10 (01 Dec): the link as the DPU's DP-out sees it (iceland_dp_link.h: the contract, every field named there).
 * DP11 (01 Dec): the three bodies filled from S3 (DP10's stubs replaced; DP10's plan, runs/dp10: "DP9 fills iceland_dp_link
 * at link-up / down (seq++), implements set_mode (re-time / re-train, then chosen + seq++), and stream (on = TPG off +
 * mainlink video on; off = idle)"):
 *   iceland_dp_get_link   a seqcount copy of dp->lk (lk_publish: S3's link up after the stream runs, down at every undo,
 *                            down / up around a mode change); hpd follows S2's own plug state (dp->up)
 *   iceland_dp_set_mode   the published modes[index] -> S3's list (lmap) -> dp->req; dp_thread's s3_setmode: the DPU
 *                            let go (published down, its stream off), re-timed on the trained link or re-trained in place,
 *                            the stream, published up with chosen = the new mode
 *   iceland_dp_stream on: msm_dp_panel_tpg_disable (TPG, BIST, the p0 timing engine off) and SEND_VIDEO: the mainlink
 *                            carries INTF_0's pixels; off: PUSH_IDLE before INTF_0 stops (msm_dp_ctrl_push_idle)
 * QEMU only (psci_smp_hvc; dp is NULL there), icedp_out_fake=1|2: DP10's dry-run link icedp_out_fake_at=S s (default 20) after
 * the first ask, five modes (1080p60 preferred and chosen, 720p60, 1360x768, 1024x768, 640x480), so the second display's
 * mode list and plug run with no hardware; =2 also moves the link to 1280x720 100 s later itself. Never on the tablet.
 */
static const struct iceland_dp_mode dpl_fake[] = {
	{ 148500, 60000, 1920, 88, 44, 148, 1080, 4, 5, 36, 0, 0, 1, 0 },       /* CEA-861 VIC 16 */
	{ 74250, 60000, 1280, 110, 40, 220, 720, 5, 5, 20, 0, 0, 0, 0 },        /* CEA-861 VIC 4 */
	{ 85500, 60015, 1360, 64, 112, 256, 768, 3, 6, 18, 0, 0, 0, 0 },        /* VESA DMT 0x39 */
	{ 65000, 60004, 1024, 24, 136, 160, 768, 3, 6, 29, 1, 1, 0, 0 },        /* VESA DMT 0x10 */
	{ 25175, 59940, 640, 16, 96, 48, 480, 10, 2, 33, 1, 1, 0, 0 },          /* VESA DMT 0x04 */
};
static uint64_t dpl_fake_t0;            /* QEMU dry run: the first ask (0: not yet) */
static uint32_t dpl_fake_chosen, dpl_fake_seq;

bool
iceland_dp_get_link(struct iceland_dp_link *out)
{
	struct dp4 *d = dp;
	uint32_t fake = 0, at = 20;
	uint64_t ns = 0;

	bzero(out, sizeof(*out));
	if (d != NULL) {                        /* DP11: S3's published link (lk_publish), a consistent copy */
		for (uint32_t i = 0; i < 100; i++) {
			const uint32_t g = d->lgen;

			__asm__ volatile ("dmb ish" ::: "memory");
			if (!(g & 1u)) {
				memcpy(out, &d->lk, sizeof(*out));
				__asm__ volatile ("dmb ish" ::: "memory");
				if (d->lgen == g) {
					out->hpd = d->up;
					return true;
				}
			}
			delay(10);
		}
		bzero(out, sizeof(*out));       /* (written all the time: down this once) */
		out->hpd = d->up;
		return true;
	}
	if (psci_smp_hvc == 0 || !PE_parse_boot_argn("icedp_out_fake", &fake, sizeof(fake)) || fake == 0) {
		return false;                   /* no DP code here (icedp off) */
	}
	if (dpl_fake_t0 == 0) {
		dpl_fake_t0 = mach_absolute_time();
		dpl_fake_seq = 1;
	}
	(void)PE_parse_boot_argn("icedp_out_fake_at", &at, sizeof(at));
	absolutetime_to_nanoseconds(mach_absolute_time() - dpl_fake_t0, &ns);
	if (ns < at * 1000000000ull) {
		return true;
	}
	if (fake == 2 && ns >= (at + 100) * 1000000000ull && dpl_fake_chosen == 0 && dpl_fake_seq == 1) {
		dpl_fake_chosen = 1;
		dpl_fake_seq++;
	}
	out->up = out->hpd = 1;
	out->seq = dpl_fake_seq;
	out->lanes = 4;
	out->rate_khz = 270000;
	out->max_pclk_khz = 300000;
	out->n_modes = sizeof(dpl_fake) / sizeof(dpl_fake[0]);
	out->chosen = dpl_fake_chosen;
	memcpy(out->modes, dpl_fake, sizeof(dpl_fake));
	return true;
}

/* macOS chose the published modes[index] (NativeLegacyDisplay's work loop, through dpout_set_mode): recorded for dp_thread
 * (s3_setmode); 0 taken (or already shown), -EBUSY no link up, -EINVAL no such mode */
int
iceland_dp_set_mode(uint32_t index)
{
	struct dp4 *d = dp;
	uint32_t fake = 0, up = 0, n = 0, seq = 0, mi = ~0u;

	if (d == NULL) {
		if (psci_smp_hvc != 0 && PE_parse_boot_argn("icedp_out_fake", &fake, sizeof(fake)) && fake != 0 &&
		    index < sizeof(dpl_fake) / sizeof(dpl_fake[0])) {
			if (index != dpl_fake_chosen) {
				dpl_fake_chosen = index;
				dpl_fake_seq++;
			}
			return 0;
		}
		return -1;
	}
	for (uint32_t i = 0; i < 100; i++) {
		const uint32_t g = d->lgen;

		__asm__ volatile ("dmb ish" ::: "memory");
		if (!(g & 1u)) {
			up = d->lk.up;
			n = d->lk.n_modes;
			seq = d->lk.seq;
			mi = index < n && index < ICELAND_DP_MODES ? d->lmap[index] : ~0u;
			__asm__ volatile ("dmb ish" ::: "memory");
			if (d->lgen == g) {
				break;
			}
		}
		up = 0;
		delay(10);
	}
	if (!up) {
		say("s3 dpu: mode %u asked by macOS: no link up (seq %u): refused\n", index, seq);
		return -EBUSY;
	}
	if (mi == ~0u || mi >= d->ml.count) {
		say("s3 dpu: mode %u asked by macOS: not among the link's %u modes: refused\n", index, n);
		return -EINVAL;
	}
	if (mi == d->s3_idx && d->req == ~0u) {
		say("s3 dpu: mode %u asked by macOS: the mode shown already (S3 mode %u)\n", index, mi);
		return 0;
	}
	d->req = mi;
	say("s3 dpu: mode %u asked by macOS (S3 mode %u, %ux%u): queued for the DP thread (link seq %u)\n", index, mi, d->ml.m[mi].w,
	    d->ml.m[mi].h, seq);
	return 0;
}

/* DP10's dpo_start (after INTF_0's timing engine is on) / dpo_off (before it stops), with its own lock held: on = the TPG off
 * (msm_dp_panel_tpg_disable, dp_panel.c) and SEND_VIDEO (the mainlink carries INTF_0's pixels, msm_dp_ctrl_on_stream); off =
 * PUSH_IDLE (msm_dp_ctrl_push_idle). Journalled words (S3's undo puts them back); nothing written while no S3 stream runs. */
void
iceland_dp_stream(bool on)
{
	struct dp4 *d = dp;
	bool clk, ok;

	if (d == NULL || d->mtx == NULL) {
		return;
	}
	lck_mtx_lock(d->mtx);
	d->lchg_ms = now_ms();
	clk = (d->s3_done & S3_STREAM) && BRANCH_ON(rd(d->cc + CC_LINK)) && BRANCH_ON(rd(d->cc + CC_PIXEL0));
	if (on && clk && d->lk.up) {
		const struct icedp_mode *m = &d->ml.m[d->s3_idx];

		lgroup("dpu stream on (msm_dp_panel_tpg_disable, SEND_VIDEO: INTF_0's pixels on the mainlink)");
		jw(d->dpp0 + P_TPG, 0);
		jw(d->dpp0 + P_BIST, 0);
		jw(d->dpp0 + P_TE, 0);
		jw(d->dpl + L_STATE, 0x80);
		lflush();
		ok = intr2_wait(1, 100);
		d->dpu_on = 1;
		say("s3 dpu: stream on: the TPG off, the DPU's INTF_0 on the monitor (mode %ux%u@%u, link seq %u): ready_for_video %s, "
		    "mainlink_ready %08x, p0 timing engine %08x\n", m->w, m->h, (m->refresh_mhz + 500) / 1000, d->lk.seq,
		    ok ? "yes" : "not seen in 100 ms (SEND_VIDEO was already on)", rd(d->dpl + L_READY), rd(d->dpp0 + P_TE));
	} else if (on) {
		say("s3 dpu: stream on asked with no S3 stream (link seq %u %s): nothing written\n", d->lk.seq, d->lk.up ? "up" : "down");
	} else if (d->dpu_on && clk) {
		dpa_off("the DPU's stream off");        /* DPA1: the audio engine first (once a plug: not started again) */
		lgroup("dpu stream off (msm_dp_ctrl_push_idle, before INTF_0 stops)");
		jw(d->dpl + L_STATE, 0x100);
		lflush();
		ok = intr2_wait(8, 30);
		d->dpu_on = 0;
		say("s3 dpu: stream off: idle pattern %s\n", ok ? "sent" : "NOT confirmed in 30 ms");
	} else {
		say("s3 dpu: stream off: %s: nothing written\n", d->dpu_on ? "no S3 stream any more" : "the DPU had no stream");
		d->dpu_on = 0;
	}
	lck_mtx_unlock(d->mtx);
}

/* kit2 APP2 #11 (IcelandCpuFreqProbe.cpp, iceddr_disp): an external display is being fed (the DPU's stream is on); a read only */
bool iceland_dp_lit(void);
bool
iceland_dp_lit(void)
{
	struct dp4 *d = dp;

	return d != NULL && d->dpu_on != 0;
}