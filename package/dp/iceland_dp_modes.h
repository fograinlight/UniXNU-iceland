/*
 * DP9 (01 Dec 2026): the external display's mode list, as IcelandDp.c's stage S3 negotiated it. Filled by S3 on each
 * plug (EDID: every detailed timing, standard and established timings, the CTA-861 extension's SVDs and detailed timings;
 * limits: the trained or trainable DP link, the branch device's downstream TMDS clock, the EDID range limits; DP11: one DPU
 * layer mixer's width). Empty (count 0) while nothing is plugged.
 *
 * DP11 (01 Dec 2026): INTERNAL to IcelandDp.c, the one source of truth. The only public API is the link contract,
 * iceland_dp_link.h (iceland_dp_get_link / _set_mode / _stream): its modes[] are this list's fitting entries
 * (ICEDP_M_FITS) in S3's pick order, derived at each link change. DP9's iceland_dp_modes() and its own
 * iceland_dp_set_mode (this list's index) are gone; set_mode takes the link's index.
 */
#ifndef ICELAND_DP_MODES_H
#define ICELAND_DP_MODES_H

#include <stdint.h>

#define ICEDP_MODES_MAX         24u
#define ICEDP_MODES_VERSION     1u

/* icedp_mode.flags */
#define ICEDP_M_HNEG            0x01u   /* hsync active low */
#define ICEDP_M_VNEG            0x02u   /* vsync active low */
#define ICEDP_M_PREFERRED       0x04u   /* the EDID's preferred timing (first detailed timing of block 0) */
#define ICEDP_M_FITS            0x08u   /* fits all three limits at the best link the sink, the PHY and the pins allow */
#define ICEDP_M_LINKED          0x10u   /* fits the link as trained now */
#define ICEDP_M_CHOSEN          0x20u   /* on the monitor now */

/* icedp_mode.src */
#define ICEDP_S_DTD             1u      /* EDID block 0 detailed timing */
#define ICEDP_S_CTA_DTD         2u      /* CTA-861 extension detailed timing */
#define ICEDP_S_VIC             3u      /* CTA-861 short video descriptor (built-in VIC timing) */
#define ICEDP_S_STD             4u      /* EDID standard timing (built-in DMT / CTA timing) */
#define ICEDP_S_EST             5u      /* EDID established timing (built-in DMT timing) */

struct icedp_mode {
	uint16_t w, h, htot, vtot;      /* active and total, pixels / lines */
	uint16_t hfp, hsw, vfp, vsw;    /* front porch and sync width (back porch = total - active - fp - sw) */
	uint32_t pclk_khz;
	uint32_t refresh_mhz;           /* milli-Hz */
	uint8_t flags, src, vic, why;   /* why: 0 fits; else bit 0 link, 1 TMDS clock, 2 range limits, 3 timing invalid,
	                                 * 4 wider than iceland_dpout_max_width() (DP11) */
};

struct icedp_modelist {
	uint32_t version, gen;          /* gen: odd while S3 writes it (seqcount) */
	uint32_t count, chosen, preferred;      /* chosen / preferred: index, or ~0u */
	uint32_t link_khz, lanes;       /* trained link (symbol clock kHz: 162000 / 270000 / 540000), 0 when down */
	uint32_t max_link_khz, max_lanes;
	uint32_t tmds_max_khz;          /* the branch's downstream port (0: no limit known) */
	uint16_t range_vmin, range_vmax, range_hmin_khz, range_hmax_khz;        /* 0: no range descriptor */
	uint32_t range_pclk_khz;
	uint8_t placeholder;            /* 1: the EDID looks like a converter's own placeholder (maker XXX / product 0 / no size) */
	uint8_t pad[3];
	char name[14];                  /* the EDID's monitor name descriptor (0xfc) */
	struct icedp_mode m[ICEDP_MODES_MAX];
};

/* (no functions: iceland_dp_link.h is the API) */

#endif
