/* SPDX-License-Identifier: GPL-2.0-only */
/* SM8850P (Kaanapali / OPD2513) Iris VPU 4.0 register sequences implementing QcomIrisVpu.h.
 * Exact VPU 4.0 sequences verified against Linux mainline iris_vpu4x.c & iris_vpu_common.c:
 *   - WRAPPER_IRIS_VCODEC_VPU_WRAPPER_SPARE_0 (0xb0078) = 1 before CTRL_INIT
 *   - WRAPPER_EFUSE_MONITOR (0xb0008) VPP0/VPP1/APV fuse awareness
 *   - VPU 4.0 APV + Core AHB bridge sync reset (0xa0174 & 0xa0160)
 *   - VPU 4.0 power-off hardware (0x70103, 0x7103, 0x1f008, 0x080200 APV)
 *   - VPU 3.5/4.x power-off controller (AON_WRAPPER_MVP_VIDEO_CTL_NOC_LPI_CONTROL 0xe002c / 0xe0030) */
#include "QcomIrisVpu.h"

#define VCODEC_SS_IDLE_STATUSN                    0x00070u
#define AON_MVP_NOC_RESET                         0x1f000u
#define AON_WRAPPER_MVP_NOC_RESET_REQ             (AON_MVP_NOC_RESET + 0x000u)
#define AON_WRAPPER_MVP_NOC_RESET_ACK             (AON_MVP_NOC_RESET + 0x004u)
#define AON_WRAPPER_MVP_NOC_RESET_SYNCRST         (AON_MVP_NOC_RESET + 0x008u)
#define MVP_NOC_RESET_REQ_MASK                    0x70103u
#define MVP_APV_NOC_RESET_MASK                    0x080200u
#define VPU_IDLE_BITS                             0x7103u

#define CPU_CS                                    0xa0000u
#define CPU_CS_A2HSOFTINTCLR                      (CPU_CS + 0x01cu)
#define CTRL_INIT                                 (CPU_CS + 0x048u)
#define CTRL_STATUS                               (CPU_CS + 0x04cu)
#define CTRL_ERROR_STATUS_M                       0xfeu
#define CTRL_STATUS_PC_READY                      0x100u
#define CTRL_INIT_IDLE_MSG_BMSK                   0x40000000u
#define QTBL_INFO                                 (CPU_CS + 0x050u)
#define QTBL_ADDR                                 (CPU_CS + 0x054u)
#define CPU_CS_SCIACMDARG3                        (CPU_CS + 0x058u)
#define SFR_ADDR                                  (CPU_CS + 0x05cu)
#define UC_REGION_ADDR                            (CPU_CS + 0x064u)
#define UC_REGION_SIZE                            (CPU_CS + 0x068u)
#define CPU_CS_H2XSOFTINTEN                       (CPU_CS + 0x148u)
#define CPU_IC_SOFTINT                            (CPU_CS + 0x150u)
#define CPU_CS_AHB_BRIDGE_SYNC_RESET              (CPU_CS + 0x160u)
#define CPU_CS_X2RPMH                             (CPU_CS + 0x168u)
#define CPU_CS_APV_BRIDGE_SYNC_RESET              (CPU_CS + 0x174u)
#define CORE_BRIDGE_SW_RESET                      1u
#define CORE_BRIDGE_HW_RESET_DISABLE              2u
#define MSK_SIGNAL_FROM_TENSILICA                 1u
#define MSK_CORE_POWER_ON                         2u

#define WRAPPER                                   0xb0000u
#define WRAPPER_EFUSE_MONITOR                     (WRAPPER + 0x008u)
#define WRAPPER_INTR_STATUS                       (WRAPPER + 0x00cu)
#define WRAPPER_INTR_STATUS_A2HWD                 (1u << 3)
#define WRAPPER_INTR_STATUS_A2H                   (1u << 2)
#define WRAPPER_INTR_MASK                         (WRAPPER + 0x010u)
#define WRAPPER_INTR_MASK_A2HWD                   (1u << 3)
#define WRAPPER_INTR_MASK_A2HCPU                  (1u << 2)
#define WRAPPER_DEBUG_BRIDGE_LPI_CONTROL          (WRAPPER + 0x054u)
#define WRAPPER_DEBUG_BRIDGE_LPI_STATUS           (WRAPPER + 0x058u)
#define WRAPPER_IRIS_CPU_NOC_LPI_CONTROL          (WRAPPER + 0x05cu)
#define WRAPPER_IRIS_CPU_NOC_LPI_STATUS           (WRAPPER + 0x060u)
#define WRAPPER_IRIS_VCODEC_VPU_WRAPPER_SPARE_0   (WRAPPER + 0x078u)
#define WRAPPER_CORE_POWER_STATUS                 (WRAPPER + 0x080u)
#define WRAPPER_CORE_CLOCK_CONFIG                 (WRAPPER + 0x088u)
#define REQ_POWER_DOWN_PREP                       1u
#define NOC_LPI_STATUS_DONE                       (1u << 0)
#define NOC_LPI_STATUS_DENY                       (1u << 1)
#define NOC_LPI_STATUS_ACTIVE                     (1u << 2)
#define DISABLE_VIDEO_APV_BIT                     (1u << 27)

#define WRAPPER_TZ                                0xc0000u
#define WRAPPER_TZ_CPU_STATUS                     (WRAPPER_TZ + 0x010u)

#define AON                                       0xe0000u
#define AON_WRAPPER_MVP_NOC_LPI_CONTROL           (AON + 0x000u)
#define AON_WRAPPER_MVP_NOC_LPI_STATUS            (AON + 0x004u)
#define AON_WRAPPER_MVP_VIDEO_CTL_NOC_LPI_CONTROL (AON + 0x02cu)
#define AON_WRAPPER_MVP_VIDEO_CTL_NOC_LPI_STATUS  (AON + 0x030u)

#define SFR_ARCH_OFFSET                           1u

static uint32_t rd(const struct qcom_iris_vpu_io *io, uint32_t o) { return io->read(io->context, o); }
static void wr(const struct qcom_iris_vpu_io *io, uint32_t o, uint32_t v) { io->write(io->context, o, v); }

static bool poll(const struct qcom_iris_vpu_io *io, uint32_t offset, uint32_t mask, uint32_t value, unsigned step, unsigned timeout) {
    for (unsigned waited = 0;; waited += step) {
        if ((rd(io, offset) & mask) == value) return true;
        if (waited >= timeout) return false;
        io->delay_us(io->context, step);
    }
}

static bool poll_any(const struct qcom_iris_vpu_io *io, uint32_t offset, uint32_t mask, unsigned step, unsigned timeout) {
    for (unsigned waited = 0;; waited += step) {
        if (rd(io, offset) & mask) return true;
        if (waited >= timeout) return false;
        io->delay_us(io->context, step);
    }
}

static void lpi_handshake(const struct qcom_iris_vpu_io *io, uint32_t ctrl_reg, uint32_t stat_reg) {
    wr(io, ctrl_reg, REQ_POWER_DOWN_PREP);
    for (unsigned count = 0; count < 1000u; ++count) {
        uint32_t val = rd(io, stat_reg);
        bool done = (val & NOC_LPI_STATUS_DONE) != 0u;
        bool busy = (val & (NOC_LPI_STATUS_DENY | NOC_LPI_STATUS_ACTIVE)) != 0u;
        if (done || !busy) break;
        wr(io, ctrl_reg, 0u);
        io->delay_us(io->context, 15u);
        wr(io, ctrl_reg, REQ_POWER_DOWN_PREP);
    }
    (void)poll(io, stat_reg, NOC_LPI_STATUS_DONE, NOC_LPI_STATUS_DONE, 200u, 2000u);
    /* Must release LPI power-down request back to 0 so the NOC is not left quiesced on next resume! */
    wr(io, ctrl_reg, 0u);
}

static void sync_reset_bridge(const struct qcom_iris_vpu_io *io, uint32_t reg) {
    wr(io, reg, CORE_BRIDGE_SW_RESET | CORE_BRIDGE_HW_RESET_DISABLE);
    wr(io, reg, CORE_BRIDGE_HW_RESET_DISABLE);
    wr(io, reg, 0u);
}

void kaanapali_iris_vpu4x_prepare_hwmode(const struct qcom_iris_vpu_io *io) {
    uint32_t efuse = rd(io, WRAPPER_EFUSE_MONITOR);
    if (!(efuse & DISABLE_VIDEO_APV_BIT)) {
        sync_reset_bridge(io, CPU_CS_APV_BRIDGE_SYNC_RESET);
    }
    sync_reset_bridge(io, CPU_CS_AHB_BRIDGE_SYNC_RESET);
}

void qcom_iris_vpu_preset(const struct qcom_iris_vpu_io *io) {
    /* Exact canoe_reg_preset_table from stock OPD2513 msm_video.ko */
    wr(io, WRAPPER_CORE_CLOCK_CONFIG, 0x00000000u);
    wr(io, 0x013030u, 0x33332211u);
    wr(io, 0x013034u, 0x44444444u);
    wr(io, 0x013038u, 0x00001001u);
    wr(io, 0x013040u, 0x00000000u);
    wr(io, 0x013048u, 0x0000ffffu);
    wr(io, 0x013430u, 0x33332211u);
    wr(io, 0x013434u, 0x44444444u);
    wr(io, 0x013438u, 0x00001001u);
    wr(io, 0x013440u, 0x00000000u);
    wr(io, 0x013448u, 0x0000ffffu);
    wr(io, 0x013830u, 0x33332211u);
    wr(io, 0x013834u, 0x44444444u);
    wr(io, 0x013838u, 0x00001010u);
    wr(io, 0x0a013cu, 0x00000099u);
    wr(io, WRAPPER_INTR_MASK, rd(io, WRAPPER_INTR_MASK) & ~(WRAPPER_INTR_MASK_A2HWD | WRAPPER_INTR_MASK_A2HCPU));
}

extern void iceland_power_log(const char *fmt, ...);
extern void iceland_video_dump_boot_state(void);

int qcom_iris_vpu_boot(const struct qcom_iris_vpu_io *io, uint32_t queue, uint32_t uc_region_size, uint32_t sfr, uint32_t *status) {
    wr(io, UC_REGION_ADDR, queue);
    wr(io, UC_REGION_SIZE, uc_region_size);
    wr(io, QTBL_ADDR, queue);
    wr(io, QTBL_INFO, 1u);
    if (sfr) wr(io, SFR_ADDR, sfr + SFR_ARCH_OFFSET);
    /* VPU 3.5 / 4.x mandatory bootup register (iris_vpu35_vpu4x_program_bootup_registers) */
    wr(io, WRAPPER_IRIS_VCODEC_VPU_WRAPPER_SPARE_0, 1u);
    wr(io, CTRL_INIT, 1u);
    wr(io, CPU_CS_SCIACMDARG3, 1u);
    uint32_t s = 0;
    for (unsigned tries = 0; !s && tries < 2000u; ++tries) {
        s = rd(io, CTRL_STATUS);
        if ((s & CTRL_ERROR_STATUS_M) == 0x4u) {
            if (status) *status = s;
            iceland_power_log("[video] vpu_boot FAIL ctrl_status=0x%x\n", s);
            iceland_video_dump_boot_state();
            return -1;
        }
        io->delay_us(io->context, 50u);
    }
    if (status) *status = s;
    if (!s) {
        iceland_power_log("[video] vpu_boot TIMEOUT ctrl_status=0x0\n");
        iceland_video_dump_boot_state();
        return -2;
    }
    wr(io, CPU_CS_H2XSOFTINTEN, 1u);
    wr(io, CPU_CS_X2RPMH, 0u);
    return 0;
}

void qcom_iris_vpu_raise(const struct qcom_iris_vpu_io *io) { wr(io, CPU_IC_SOFTINT, 1u); }

uint32_t qcom_iris_vpu_clear(const struct qcom_iris_vpu_io *io) {
    const uint32_t status = rd(io, WRAPPER_INTR_STATUS);
    const uint32_t mask = WRAPPER_INTR_STATUS_A2H | WRAPPER_INTR_STATUS_A2HWD | CTRL_INIT_IDLE_MSG_BMSK;
    wr(io, CPU_CS_A2HSOFTINTCLR, 1u);
    return (status & mask) ? status : 0u;
}

bool qcom_iris_vpu_watchdog(uint32_t status) { return (status & WRAPPER_INTR_STATUS_A2HWD) != 0u; }

enum qcom_iris_pc qcom_iris_vpu_pc_state(const struct qcom_iris_vpu_io *io) {
    const uint32_t ctrl = rd(io, CTRL_STATUS);
    if (ctrl & CTRL_STATUS_PC_READY) return QcomIrisPcReady;
    const bool wfi = (rd(io, WRAPPER_TZ_CPU_STATUS) & 1u) != 0u;
    const bool idle = (ctrl & (1u << 30)) != 0u;
    return (wfi && idle) ? QcomIrisPcPrepare : QcomIrisPcBusy;
}

bool qcom_iris_vpu_pc_wait(const struct qcom_iris_vpu_io *io) {
    return poll(io, CTRL_STATUS, CTRL_STATUS_PC_READY, CTRL_STATUS_PC_READY, 250u, 2500u) &&
           poll(io, WRAPPER_TZ_CPU_STATUS, 1u, 1u, 250u, 2500u);
}

extern void kaanapali_video_hw_swmode(void);

void qcom_iris_vpu3_power_off_hardware(const struct qcom_iris_vpu_io *io, unsigned pipes) {
    (void)pipes;
    /* Switch hardware GDSCs back to SW control before touching VPU 4.0 hardware LPI/reset regs. */
    kaanapali_video_hw_swmode();

    /* Exact __power_off_iris4_hardware sequence from stock OPD2513 msm_video.ko */
    if (!(rd(io, WRAPPER_CORE_POWER_STATUS) & (1u << 1))) return;
    if (rd(io, WRAPPER_CORE_CLOCK_CONFIG) & 1u) wr(io, WRAPPER_CORE_CLOCK_CONFIG, 0u);
    (void)poll(io, VCODEC_SS_IDLE_STATUSN, VPU_IDLE_BITS, VPU_IDLE_BITS, 2000u, 20000u);

    lpi_handshake(io, AON_WRAPPER_MVP_NOC_LPI_CONTROL, AON_WRAPPER_MVP_NOC_LPI_STATUS);

    wr(io, AON_WRAPPER_MVP_NOC_RESET_REQ, MVP_NOC_RESET_REQ_MASK);
    (void)poll(io, AON_WRAPPER_MVP_NOC_RESET_ACK, 0xffffffffu, MVP_NOC_RESET_REQ_MASK, 200u, 2000u);
    wr(io, AON_WRAPPER_MVP_NOC_RESET_SYNCRST, MVP_NOC_RESET_REQ_MASK);
    wr(io, AON_WRAPPER_MVP_NOC_RESET_SYNCRST, 0u);
    wr(io, AON_WRAPPER_MVP_NOC_RESET_REQ, 0u);
    (void)poll(io, AON_WRAPPER_MVP_NOC_RESET_ACK, 0xffffffffu, 0u, 200u, 2000u);

    sync_reset_bridge(io, CPU_CS_AHB_BRIDGE_SYNC_RESET);
}

void qcom_iris_vpu_power_off_controller(const struct qcom_iris_vpu_io *io) {
    /* Exact __power_off_iris4_controller register sequence from stock OPD2513 msm_video.ko */
    wr(io, CPU_CS_X2RPMH, MSK_SIGNAL_FROM_TENSILICA | MSK_CORE_POWER_ON);

    lpi_handshake(io, WRAPPER_IRIS_CPU_NOC_LPI_CONTROL, WRAPPER_IRIS_CPU_NOC_LPI_STATUS);
    lpi_handshake(io, AON_WRAPPER_MVP_VIDEO_CTL_NOC_LPI_CONTROL, AON_WRAPPER_MVP_VIDEO_CTL_NOC_LPI_STATUS);

    wr(io, WRAPPER_DEBUG_BRIDGE_LPI_CONTROL, 0u);
    (void)poll(io, WRAPPER_DEBUG_BRIDGE_LPI_STATUS, 0xffffffffu, 0u, 200u, 2000u);
}
