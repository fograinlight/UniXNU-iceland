/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* SM8850P (Kaanapali / OPD2513) GCC Video + VIDEO_CC Clock, Taycan EKO T PLL & 5-GDSC implementation. */
#include "KaanapaliVideoCc.h"

/* GCC video clock registers (gcc-kaanapali.c:3102-3468) */
#define GCC_VIDEO_AHB_CBCR    0x32004u
#define GCC_VIDEO_AXI0_CBCR   0x32018u
#define GCC_VIDEO_AXI1_CBCR   0x3202cu
#define GCC_VIDEO_XO_CBCR     0x32040u

/* VIDEO_CC one-time quirk registers (videocc-kaanapali.c:758-776) */
#define VIDEO_CC_SPARE1       0x9f24u
#define ACCU_CFG_MASK         (0x1fu << 21)

/* VIDEO_CC Taycan EKO T PLL bases & offsets (clk-alpha-pll.c:220-233) */
#define PLL0_BASE             0x0000u   /* MVS0C */
#define PLL1_BASE             0x1000u   /* MVS0  */
#define PLL2_BASE             0x2000u   /* MVS0B */
#define PLL3_BASE             0x3000u   /* MVS0A */

#define PLL_OFF_MODE          0x00u
#define PLL_OFF_OPMODE        0x04u
#define PLL_OFF_STATUS        0x0cu
#define PLL_OFF_L_VAL         0x10u
#define PLL_OFF_ALPHA_VAL     0x14u
#define PLL_OFF_USER_CTL      0x18u
#define PLL_OFF_USER_CTL_U    0x1cu
#define PLL_OFF_CONFIG_CTL    0x20u
#define PLL_OFF_CONFIG_CTL_U  0x24u
#define PLL_OFF_CONFIG_CTL_U1 0x28u

#define PLL_OUTCTRL           (1u << 0)
#define PLL_RESET_N           (1u << 2)
#define PLL_LOCK_DET          (1u << 31)
#define PLL_STANDBY           0x0u
#define PLL_RUN               0x1u
#define PLL_OUT_MASK          0x7u
#define PLL_CAL_L_VAL         0x48u

/* VIDEO_CC RCG2 registers (videocc-kaanapali.c:214-350) */
#define RCG_MVS0A             0x8000u
#define RCG_MVS0B             0x8018u
#define RCG_MVS0              0x8030u
#define RCG_MVS0C             0x8048u
#define RCG_AHB               0x8060u
#define RCG_XO                0x8194u

/* VIDEO_CC GDSC registers (videocc-kaanapali.c:627-686) */
#define GDSC_MVS0A            0x807cu
#define GDSC_MVS0             0x80a8u
#define GDSC_VPP1             0x80f4u
#define GDSC_VPP0             0x8120u
#define GDSC_MVS0C            0x814cu

#define GDSC_SW_COLLAPSE      (1u << 0)
#define GDSC_HW_CONTROL       (1u << 1)
#define GDSC_RETAIN_FF_ENABLE (1u << 11)
#define GDSC_PWR_UP_COMPLETE  (1u << 16)
#define GDSC_PWR_DN_COMPLETE  (1u << 15)

/* VIDEO_CC branch clocks (videocc-kaanapali.c:352-625, 743-748) */
#define CBCR_MVS0A            0x8090u
#define CBCR_MVS0B            0x80bcu
#define CBCR_MVS0             0x80d0u
#define CBCR_MVS0_FREERUN     0x80e0u
#define MEM_MVS0_FREERUN      0x80e4u
#define CBCR_VPP1             0x8108u
#define CBCR_VPP0             0x8134u
#define CBCR_MVS0C            0x8164u
#define CBCR_MVS0C_FREERUN    0x8174u
#define CBCR_AHB              0x817cu
#define CBCR_XO               0x81acu
#define CBCR_TS_XO            0x81b0u
#define CBCR_SLEEP            0x81bcu

static uint32_t gcc_rd(const struct kaanapali_video_cc_io *io, uint32_t o) { return io->read(io->context, KaanapaliVideoGcc, o); }
static void gcc_wr(const struct kaanapali_video_cc_io *io, uint32_t o, uint32_t v) { io->write(io->context, KaanapaliVideoGcc, o, v); }
static uint32_t cc_rd(const struct kaanapali_video_cc_io *io, uint32_t o) { return io->read(io->context, KaanapaliVideoCc, o); }
static void cc_wr(const struct kaanapali_video_cc_io *io, uint32_t o, uint32_t v) { io->write(io->context, KaanapaliVideoCc, o, v); }

static bool fail(struct kaanapali_video_cc_state *st, uint32_t step, uint32_t val) {
    st->failed_step = step;
    st->failed_value = val;
    return false;
}

static bool poll_cc(const struct kaanapali_video_cc_io *io, enum kaanapali_video_cc_window w,
                    uint32_t reg, uint32_t mask, uint32_t want, unsigned step_us, unsigned timeout_us, uint32_t *last) {
    for (unsigned waited = 0;; waited += step_us) {
        uint32_t v = io->read(io->context, w, reg);
        if (last) *last = v;
        if ((v & mask) == want) return true;
        if (waited >= timeout_us) return false;
        io->delay_us(io->context, step_us);
    }
}

static bool cbcr_enable(const struct kaanapali_video_cc_io *io, enum kaanapali_video_cc_window w,
                        uint32_t reg, struct kaanapali_video_cc_state *st, uint32_t step) {
    uint32_t v = io->read(io->context, w, reg);
    io->write(io->context, w, reg, v | 1u);
    uint32_t last = 0;
    for (unsigned waited = 0; waited <= 5000u; waited += 20u) {
        last = io->read(io->context, w, reg);
        uint32_t noc_fsm = (last >> 28) & 7u;
        if ((last & (1u << 31)) == 0u || noc_fsm == 2u) return true;
        io->delay_us(io->context, 20u);
    }
    return fail(st, step, last);
}

static void cbcr_enable_nohalt(const struct kaanapali_video_cc_io *io, enum kaanapali_video_cc_window w, uint32_t reg) {
    uint32_t v = io->read(io->context, w, reg);
    io->write(io->context, w, reg, v | 1u);
    io->delay_us(io->context, 10u);
}

static void cbcr_disable(const struct kaanapali_video_cc_io *io, enum kaanapali_video_cc_window w, uint32_t reg) {
    uint32_t v = io->read(io->context, w, reg);
    io->write(io->context, w, reg, v & ~1u);
}

static bool configure_and_enable_pll(const struct kaanapali_video_cc_io *io, struct kaanapali_video_cc_state *st,
                                     uint32_t base, uint32_t l_val, uint32_t alpha_val, uint32_t step) {
    uint32_t mode = cc_rd(io, base + PLL_OFF_MODE);
    uint32_t op = cc_rd(io, base + PLL_OFF_OPMODE);
    if ((op & PLL_RUN) && (mode & PLL_OUTCTRL) && (mode & PLL_LOCK_DET)) {
        return true;
    }

    cc_wr(io, base + PLL_OFF_L_VAL, (l_val & 0xffffu) | (PLL_CAL_L_VAL << 16));
    cc_wr(io, base + PLL_OFF_ALPHA_VAL, alpha_val & 0xffffu);
    cc_wr(io, base + PLL_OFF_CONFIG_CTL, 0x25c400e7u);
    cc_wr(io, base + PLL_OFF_CONFIG_CTL_U, 0x0a8062e0u);
    cc_wr(io, base + PLL_OFF_CONFIG_CTL_U1, 0xf51dea20u);
    cc_wr(io, base + PLL_OFF_USER_CTL, 0x00000008u);
    cc_wr(io, base + PLL_OFF_USER_CTL_U, 0x00000002u);

    /* Disable output, set STANDBY, de-assert RESET_N */
    cc_wr(io, base + PLL_OFF_MODE, cc_rd(io, base + PLL_OFF_MODE) & ~PLL_OUTCTRL);
    cc_wr(io, base + PLL_OFF_OPMODE, PLL_STANDBY);
    cc_wr(io, base + PLL_OFF_MODE, cc_rd(io, base + PLL_OFF_MODE) | PLL_RESET_N);
    io->delay_us(io->context, 10u);

    /* Switch to RUN and wait for lock */
    cc_wr(io, base + PLL_OFF_OPMODE, PLL_RUN);
    uint32_t last = 0;
    if (!poll_cc(io, KaanapaliVideoCc, base + PLL_OFF_MODE, PLL_LOCK_DET, PLL_LOCK_DET, 25u, 10000u, &last)) {
        return fail(st, step, last);
    }

    /* Enable main outputs and global OUTCTRL */
    cc_wr(io, base + PLL_OFF_USER_CTL, cc_rd(io, base + PLL_OFF_USER_CTL) | PLL_OUT_MASK);
    cc_wr(io, base + PLL_OFF_MODE, cc_rd(io, base + PLL_OFF_MODE) | PLL_OUTCTRL);
    io->delay_us(io->context, 10u);
    return true;
}

static void disable_pll(const struct kaanapali_video_cc_io *io, uint32_t base) {
    /* Put Taycan EKO T PLL cleanly into STANDBY with outputs gated for zero idle VCO draw. */
    cc_wr(io, base + PLL_OFF_MODE, cc_rd(io, base + PLL_OFF_MODE) & ~PLL_OUTCTRL);
    cc_wr(io, base + PLL_OFF_USER_CTL, cc_rd(io, base + PLL_OFF_USER_CTL) & ~PLL_OUT_MASK);
    cc_wr(io, base + PLL_OFF_OPMODE, PLL_STANDBY);
    cc_wr(io, base + PLL_OFF_MODE, cc_rd(io, base + PLL_OFF_MODE) & ~PLL_RESET_N);
}

static bool rcg_set(const struct kaanapali_video_cc_io *io, struct kaanapali_video_cc_state *st,
                    uint32_t cmd_off, uint32_t src_sel, uint32_t hid_div, uint32_t step) {
    uint32_t cfg = cc_rd(io, cmd_off + 4u);
    cfg &= ~((0x7u << 8) | 0x1fu);
    cfg |= ((src_sel & 0x7u) << 8) | (hid_div & 0x1fu);
    cc_wr(io, cmd_off + 4u, cfg);
    cc_wr(io, cmd_off, cc_rd(io, cmd_off) | 1u);
    uint32_t last = 0;
    if (!poll_cc(io, KaanapaliVideoCc, cmd_off, 1u, 0u, 10u, 5000u, &last)) {
        return fail(st, step, last);
    }
    return true;
}

static void gdsc_init_timing(const struct kaanapali_video_cc_io *io, uint32_t gdscr, uint32_t clk_dis_wait) {
    uint32_t v = cc_rd(io, gdscr);
    v &= ~((0xfu << 20) | (0xfu << 16) | (0xfu << 12));
    v |= (0x2u << 20) | (0x2u << 16) | ((clk_dis_wait & 0xfu) << 12);
    cc_wr(io, gdscr, v);
}

static bool gdsc_enable(const struct kaanapali_video_cc_io *io, struct kaanapali_video_cc_state *st,
                        uint32_t gdscr, uint32_t step) {
    uint32_t v = cc_rd(io, gdscr);
    cc_wr(io, gdscr, v & ~GDSC_SW_COLLAPSE);
    uint32_t last = 0;
    if (!poll_cc(io, KaanapaliVideoCc, gdscr + 4u, GDSC_PWR_UP_COMPLETE, GDSC_PWR_UP_COMPLETE, 20u, 10000u, &last)) {
        return fail(st, step, last);
    }
    io->delay_us(io->context, 2u);
    cc_wr(io, gdscr, cc_rd(io, gdscr) | GDSC_RETAIN_FF_ENABLE);
    return true;
}

static void gdsc_disable(const struct kaanapali_video_cc_io *io, uint32_t gdscr) {
    uint32_t v = cc_rd(io, gdscr);
    v &= ~GDSC_HW_CONTROL;
    v |= GDSC_SW_COLLAPSE;
    cc_wr(io, gdscr, v);
    (void)poll_cc(io, KaanapaliVideoCc, gdscr + 4u, GDSC_PWR_DN_COMPLETE, GDSC_PWR_DN_COMPLETE, 20u, 5000u, 0);
}

static void gdsc_hwctrl(const struct kaanapali_video_cc_io *io, uint32_t gdscr, bool en) {
    uint32_t v = cc_rd(io, gdscr);
    if (en) v |= GDSC_HW_CONTROL;
    else v &= ~GDSC_HW_CONTROL;
    cc_wr(io, gdscr, v);
}

static void ares_set(const struct kaanapali_video_cc_io *io, enum kaanapali_video_cc_window w, uint32_t reg, bool assert_rst) {
    uint32_t v = io->read(io->context, w, reg);
    if (assert_rst) v |= (1u << 2);
    else v &= ~(1u << 2);
    io->write(io->context, w, reg, v);
}

bool kaanapali_video_cc_configure(const struct kaanapali_video_cc_io *io, struct kaanapali_video_cc_state *st) {
    if (!io || !st) return false;
    if (st->configured) return true;

    /* 1. Enable GCC_VIDEO_AHB_CLK and GCC_VIDEO_XO_CLK so VIDEO_CC MMIO and XO inputs are live */
    if (!cbcr_enable(io, KaanapaliVideoGcc, GCC_VIDEO_AHB_CBCR, st, 1u)) return false;
    if (!cbcr_enable(io, KaanapaliVideoGcc, GCC_VIDEO_XO_CBCR, st, 2u)) return false;

    /* 2. Kaanapali one-time VIDEO_CC quirks (videocc-kaanapali.c:clk_kaanapali_regs_configure) */
    cc_wr(io, VIDEO_CC_SPARE1, cc_rd(io, VIDEO_CC_SPARE1) | 1u);
    cc_wr(io, 0x8088u, cc_rd(io, 0x8088u) | ACCU_CFG_MASK);
    cc_wr(io, 0x80b4u, cc_rd(io, 0x80b4u) | ACCU_CFG_MASK);
    cc_wr(io, 0x8100u, cc_rd(io, 0x8100u) | ACCU_CFG_MASK);
    cc_wr(io, 0x812cu, cc_rd(io, 0x812cu) | ACCU_CFG_MASK);
    cc_wr(io, 0x8158u, cc_rd(io, 0x8158u) | ACCU_CFG_MASK);

    /* 3. Program GDSC timing wait fields */
    gdsc_init_timing(io, GDSC_MVS0C, 0x6u);
    gdsc_init_timing(io, GDSC_MVS0,  0x6u);
    gdsc_init_timing(io, GDSC_VPP0,  0xfu);
    gdsc_init_timing(io, GDSC_VPP1,  0xfu);
    gdsc_init_timing(io, GDSC_MVS0A, 0xfu);

    /* 4. Configure AHB & XO RCGs on BI_TCXO (19.2 MHz) and enable critical CBCRs */
    if (!rcg_set(io, st, RCG_AHB, 0u, 1u, 3u)) return false;
    if (!rcg_set(io, st, RCG_XO,  0u, 1u, 4u)) return false;
    if (!cbcr_enable(io, KaanapaliVideoCc, CBCR_AHB,   st, 5u)) return false;
    if (!cbcr_enable(io, KaanapaliVideoCc, CBCR_XO,    st, 6u)) return false;
    if (!cbcr_enable(io, KaanapaliVideoCc, CBCR_TS_XO, st, 7u)) return false;
    if (!cbcr_enable(io, KaanapaliVideoCc, CBCR_SLEEP, st, 8u)) return false;

    /* 5. Configure & lock 4 Taycan EKO T PLLs at exact NOM-safe rates:
     *    PLL0 = 666.0 MHz (L=0x22, alpha=0xb000) -> MVS0C = 666 MHz (div 1)
     *    PLL1/2/3 = 888.0 MHz (L=0x2e, alpha=0x4000) -> MVS0/MVS0B/MVS0A = 444 MHz (div 2) */
    if (!configure_and_enable_pll(io, st, PLL0_BASE, 0x22u, 0xb000u, 10u)) return false;
    if (!configure_and_enable_pll(io, st, PLL1_BASE, 0x2eu, 0x4000u, 11u)) return false;
    if (!configure_and_enable_pll(io, st, PLL2_BASE, 0x2eu, 0x4000u, 12u)) return false;
    if (!configure_and_enable_pll(io, st, PLL3_BASE, 0x2eu, 0x4000u, 13u)) return false;

    /* 6. Switch MVS0C / MVS0 / MVS0B / MVS0A RCGs onto their PLLs */
    if (!rcg_set(io, st, RCG_MVS0C, 1u, 1u, 14u)) return false;
    if (!rcg_set(io, st, RCG_MVS0,  1u, 3u, 15u)) return false;
    if (!rcg_set(io, st, RCG_MVS0B, 1u, 3u, 16u)) return false;
    if (!rcg_set(io, st, RCG_MVS0A, 1u, 3u, 17u)) return false;

    st->configured = true;
    return true;
}

void kaanapali_video_cc_unconfigure(const struct kaanapali_video_cc_io *io, struct kaanapali_video_cc_state *st) {
    if (!io || !st || !st->configured || st->controller_on || st->hardware_on) return;

    /* 1. Park MVS0* RCGs back on BI_TCXO (src 0) before shutting down the 4 PLLs */
    (void)rcg_set(io, st, RCG_MVS0C, 0u, 1u, 50u);
    (void)rcg_set(io, st, RCG_MVS0,  0u, 1u, 51u);
    (void)rcg_set(io, st, RCG_MVS0B, 0u, 1u, 52u);
    (void)rcg_set(io, st, RCG_MVS0A, 0u, 1u, 53u);

    /* 2. Power down all 4 Taycan EKO T PLLs (666 MHz + 3x 888 MHz VCOs off!) */
    disable_pll(io, PLL3_BASE);
    disable_pll(io, PLL2_BASE);
    disable_pll(io, PLL1_BASE);
    disable_pll(io, PLL0_BASE);

    /* 3. Gate VIDEO_CC AHB/XO/SLEEP branches and GCC VIDEO_AHB/XO roots */
    cbcr_disable(io, KaanapaliVideoCc, CBCR_SLEEP);
    cbcr_disable(io, KaanapaliVideoCc, CBCR_TS_XO);
    cbcr_disable(io, KaanapaliVideoCc, CBCR_XO);
    cbcr_disable(io, KaanapaliVideoCc, CBCR_AHB);
    cbcr_disable(io, KaanapaliVideoGcc, GCC_VIDEO_XO_CBCR);
    cbcr_disable(io, KaanapaliVideoGcc, GCC_VIDEO_AHB_CBCR);

    st->configured = false;
}

bool kaanapali_video_cc_controller_on(const struct kaanapali_video_cc_io *io, struct kaanapali_video_cc_state *st) {
    if (!io || !st || !st->configured) return false;
    if (st->controller_on) return true;

    /* iris_vpu35_vpu4x_power_on_controller: MVS0C GDSC -> AXI1 (BRANCH_HALT_SKIP) -> MVS0C_FREERUN -> MVS0C */
    if (!gdsc_enable(io, st, GDSC_MVS0C, 20u)) return false;
    cbcr_enable_nohalt(io, KaanapaliVideoGcc, GCC_VIDEO_AXI1_CBCR);
    if (!cbcr_enable(io, KaanapaliVideoCc, CBCR_MVS0C_FREERUN, st, 22u)) {
        cbcr_disable(io, KaanapaliVideoGcc, GCC_VIDEO_AXI1_CBCR);
        gdsc_disable(io, GDSC_MVS0C);
        return false;
    }
    if (!cbcr_enable(io, KaanapaliVideoCc, CBCR_MVS0C, st, 23u)) {
        cbcr_disable(io, KaanapaliVideoCc, CBCR_MVS0C_FREERUN);
        cbcr_disable(io, KaanapaliVideoGcc, GCC_VIDEO_AXI1_CBCR);
        gdsc_disable(io, GDSC_MVS0C);
        return false;
    }
    st->controller_on = true;
    return true;
}

void kaanapali_video_cc_controller_off(const struct kaanapali_video_cc_io *io, struct kaanapali_video_cc_state *st) {
    if (!io || !st || !st->controller_on) return;
    /* Exact __power_off_iris4_controller order from stock OPD2513 msm_video.ko:
     * disable MVS0C, MVS0C_FREERUN, MVS0_FREERUN, AXI0, AXI1 and MVS0C GDSC,
     * then assert all 4 resets simultaneously for 500 us and deassert in reverse. */
    cbcr_disable(io, KaanapaliVideoCc, CBCR_MVS0C);
    cbcr_disable(io, KaanapaliVideoCc, CBCR_MVS0C_FREERUN);
    cbcr_disable(io, KaanapaliVideoCc, CBCR_MVS0_FREERUN);
    cc_wr(io, MEM_MVS0_FREERUN, cc_rd(io, MEM_MVS0_FREERUN) | (1u << 3));
    cbcr_disable(io, KaanapaliVideoGcc, GCC_VIDEO_AXI0_CBCR);
    cbcr_disable(io, KaanapaliVideoGcc, GCC_VIDEO_AXI1_CBCR);
    gdsc_disable(io, GDSC_MVS0C);

    ares_set(io, KaanapaliVideoGcc, GCC_VIDEO_AXI1_CBCR, true);
    ares_set(io, KaanapaliVideoGcc, GCC_VIDEO_AXI0_CBCR, true);
    ares_set(io, KaanapaliVideoCc,  CBCR_MVS0C_FREERUN,  true);
    ares_set(io, KaanapaliVideoCc,  CBCR_MVS0_FREERUN,   true);
    io->delay_us(io->context, 500u);
    ares_set(io, KaanapaliVideoCc,  CBCR_MVS0_FREERUN,   false);
    ares_set(io, KaanapaliVideoCc,  CBCR_MVS0C_FREERUN,  false);
    ares_set(io, KaanapaliVideoGcc, GCC_VIDEO_AXI0_CBCR, false);
    ares_set(io, KaanapaliVideoGcc, GCC_VIDEO_AXI1_CBCR, false);
    st->controller_on = false;
}

bool kaanapali_video_cc_hardware_on(const struct kaanapali_video_cc_io *io, struct kaanapali_video_cc_state *st, uint32_t efuse) {
    if (!io || !st || !st->controller_on) return false;
    if (st->hardware_on) return true;
    st->efuse = efuse;

    /* 1. Power domains: MVS0, VPP0 (if enabled), VPP1 (if enabled) */
    if (!gdsc_enable(io, st, GDSC_MVS0, 30u)) return false;
    if (!(efuse & KAANAPALI_EFUSE_DISABLE_VPP0) && !gdsc_enable(io, st, GDSC_VPP0, 31u)) goto err_vpp0;
    if (!(efuse & KAANAPALI_EFUSE_DISABLE_VPP1) && !gdsc_enable(io, st, GDSC_VPP1, 32u)) goto err_vpp1;

    /* 2. Hardware clocks: AXI0 (BRANCH_HALT_SKIP) -> MVS0_FREERUN (with inverted mem_en bit 3!) -> MVS0 -> MVS0B -> VPP0 -> VPP1 */
    cbcr_enable_nohalt(io, KaanapaliVideoGcc, GCC_VIDEO_AXI0_CBCR);
    cc_wr(io, MEM_MVS0_FREERUN, cc_rd(io, MEM_MVS0_FREERUN) & ~(1u << 3));
    (void)poll_cc(io, KaanapaliVideoCc, MEM_MVS0_FREERUN, (3u << 10), (3u << 10), 10u, 2000u, 0);
    if (!cbcr_enable(io, KaanapaliVideoCc, CBCR_MVS0_FREERUN, st, 34u)) goto err_mvs0_fr;
    if (!cbcr_enable(io, KaanapaliVideoCc, CBCR_MVS0, st, 35u)) goto err_mvs0;
    if (!cbcr_enable(io, KaanapaliVideoCc, CBCR_MVS0B, st, 36u)) goto err_mvs0b;
    if (!(efuse & KAANAPALI_EFUSE_DISABLE_VPP0) && !cbcr_enable(io, KaanapaliVideoCc, CBCR_VPP0, st, 37u)) goto err_cvpp0;
    if (!(efuse & KAANAPALI_EFUSE_DISABLE_VPP1) && !cbcr_enable(io, KaanapaliVideoCc, CBCR_VPP1, st, 38u)) goto err_cvpp1;

    /* 3. APV domain & clock if not fused off */
    if (!(efuse & KAANAPALI_EFUSE_DISABLE_APV)) {
        if (!gdsc_enable(io, st, GDSC_MVS0A, 39u)) goto err_apv_gdsc;
        if (!cbcr_enable(io, KaanapaliVideoCc, CBCR_MVS0A, st, 40u)) {
            gdsc_disable(io, GDSC_MVS0A);
            goto err_apv_gdsc;
        }
    }

    st->hardware_on = true;
    return true;

err_apv_gdsc:
    if (!(efuse & KAANAPALI_EFUSE_DISABLE_VPP1)) cbcr_disable(io, KaanapaliVideoCc, CBCR_VPP1);
err_cvpp1:
    if (!(efuse & KAANAPALI_EFUSE_DISABLE_VPP0)) cbcr_disable(io, KaanapaliVideoCc, CBCR_VPP0);
err_cvpp0:
    cbcr_disable(io, KaanapaliVideoCc, CBCR_MVS0B);
err_mvs0b:
    cbcr_disable(io, KaanapaliVideoCc, CBCR_MVS0);
err_mvs0:
    cbcr_disable(io, KaanapaliVideoCc, CBCR_MVS0_FREERUN);
err_mvs0_fr:
    cc_wr(io, MEM_MVS0_FREERUN, cc_rd(io, MEM_MVS0_FREERUN) | (1u << 3));
    cbcr_disable(io, KaanapaliVideoGcc, GCC_VIDEO_AXI0_CBCR);
    if (!(efuse & KAANAPALI_EFUSE_DISABLE_VPP1)) gdsc_disable(io, GDSC_VPP1);
err_vpp1:
    if (!(efuse & KAANAPALI_EFUSE_DISABLE_VPP0)) gdsc_disable(io, GDSC_VPP0);
err_vpp0:
    gdsc_disable(io, GDSC_MVS0);
    return false;
}

bool kaanapali_video_cc_hardware_mode(const struct kaanapali_video_cc_io *io, struct kaanapali_video_cc_state *st, bool hw_mode) {
    if (!io || !st || !st->hardware_on) return false;
    gdsc_hwctrl(io, GDSC_MVS0, hw_mode);
    if (!(st->efuse & KAANAPALI_EFUSE_DISABLE_VPP0)) gdsc_hwctrl(io, GDSC_VPP0, hw_mode);
    if (!(st->efuse & KAANAPALI_EFUSE_DISABLE_VPP1)) gdsc_hwctrl(io, GDSC_VPP1, hw_mode);
    if (!(st->efuse & KAANAPALI_EFUSE_DISABLE_APV))  gdsc_hwctrl(io, GDSC_MVS0A, hw_mode);
    return true;
}

void kaanapali_video_cc_hardware_off(const struct kaanapali_video_cc_io *io, struct kaanapali_video_cc_state *st) {
    if (!io || !st || !st->hardware_on) return;
    const uint32_t efuse = st->efuse;
    (void)kaanapali_video_cc_hardware_mode(io, st, false);
    if (!(efuse & KAANAPALI_EFUSE_DISABLE_APV)) {
        cbcr_disable(io, KaanapaliVideoCc, CBCR_MVS0A);
        gdsc_disable(io, GDSC_MVS0A);
    }
    if (!(efuse & KAANAPALI_EFUSE_DISABLE_VPP1)) cbcr_disable(io, KaanapaliVideoCc, CBCR_VPP1);
    if (!(efuse & KAANAPALI_EFUSE_DISABLE_VPP0)) cbcr_disable(io, KaanapaliVideoCc, CBCR_VPP0);
    cbcr_disable(io, KaanapaliVideoCc, CBCR_MVS0B);
    cbcr_disable(io, KaanapaliVideoCc, CBCR_MVS0);
    /* Keep GCC_VIDEO_AXI0 and CBCR_MVS0_FREERUN enabled until controller_off (exact msm_video.ko order). */
    if (!(efuse & KAANAPALI_EFUSE_DISABLE_VPP1)) gdsc_disable(io, GDSC_VPP1);
    if (!(efuse & KAANAPALI_EFUSE_DISABLE_VPP0)) gdsc_disable(io, GDSC_VPP0);
    gdsc_disable(io, GDSC_MVS0);
    st->hardware_on = false;
}
