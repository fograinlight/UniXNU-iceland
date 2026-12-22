/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* SM8850P (Kaanapali / OPD2513) GCC Video + VIDEO_CC (0x020f0000) Clock, Taycan EKO T PLL & 5-GDSC Controller.
 * Register offsets and sequences verified directly from Linux mainline videocc-kaanapali.c, gcc-kaanapali.c,
 * clk-alpha-pll.c, gdsc.c, and OPD2513 live.dts. */
#ifndef KAANAPALI_VIDEO_CC_H
#define KAANAPALI_VIDEO_CC_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define KAANAPALI_GCC_BASE       0x00100000ULL
#define KAANAPALI_GCC_SIZE       0x00080000ULL
#define KAANAPALI_VIDEO_CC_BASE  0x020f0000ULL
#define KAANAPALI_VIDEO_CC_SIZE  0x00010000ULL
#define KAANAPALI_IRIS_BASE      0x02000000ULL
#define KAANAPALI_IRIS_SIZE      0x000f0000ULL
#define KAANAPALI_APPS_SMMU_BASE 0x15000000ULL
#define KAANAPALI_APPS_SMMU_SIZE 0x00100000ULL

/* Efuse monitor bits in WRAPPER_EFUSE_MONITOR (VPU + 0xb0008) */
#define KAANAPALI_EFUSE_DISABLE_APV   (1u << 27)
#define KAANAPALI_EFUSE_DISABLE_VPP1  (1u << 28)
#define KAANAPALI_EFUSE_DISABLE_VPP0  (1u << 29)

enum kaanapali_video_cc_window {
    KaanapaliVideoGcc = 0,
    KaanapaliVideoCc  = 1,
};

struct kaanapali_video_cc_io {
    void *context;
    uint32_t (*read)(void *context, enum kaanapali_video_cc_window w, uint32_t offset);
    void (*write)(void *context, enum kaanapali_video_cc_window w, uint32_t offset, uint32_t value);
    void (*delay_us)(void *context, unsigned us);
};

struct kaanapali_video_cc_state {
    bool configured;
    bool controller_on;
    bool hardware_on;
    uint32_t efuse;
    uint32_t failed_step;
    uint32_t failed_value;
};

/* One-time VIDEO_CC quirk setup, critical CBCRs, 4 Taycan EKO T PLLs (MVS0C=666 MHz, MVS0/A/B=444 MHz), and RCGs. */
bool kaanapali_video_cc_configure(const struct kaanapali_video_cc_io *io, struct kaanapali_video_cc_state *st);
void kaanapali_video_cc_unconfigure(const struct kaanapali_video_cc_io *io, struct kaanapali_video_cc_state *st);

/* Controller power domain (MVS0C GDSC) + GCC_VIDEO_AXI1 + MVS0C_FREERUN + MVS0C. */
bool kaanapali_video_cc_controller_on(const struct kaanapali_video_cc_io *io, struct kaanapali_video_cc_state *st);
void kaanapali_video_cc_controller_off(const struct kaanapali_video_cc_io *io, struct kaanapali_video_cc_state *st);

/* Hardware power domains (MVS0, VPP0, VPP1, MVS0A respecting efuse) + GCC_VIDEO_AXI0 + MVS0_FREERUN + core/VPP/APV clocks. */
bool kaanapali_video_cc_hardware_on(const struct kaanapali_video_cc_io *io, struct kaanapali_video_cc_state *st, uint32_t efuse);
void kaanapali_video_cc_hardware_off(const struct kaanapali_video_cc_io *io, struct kaanapali_video_cc_state *st);

/* Switch MVS0 / VPP0 / VPP1 / MVS0A GDSCs between SW and HW control mode. */
bool kaanapali_video_cc_hardware_mode(const struct kaanapali_video_cc_io *io, struct kaanapali_video_cc_state *st, bool hw_mode);

#ifdef __cplusplus
}
#endif

#endif
