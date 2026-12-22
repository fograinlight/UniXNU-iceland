/*
 * DP10 (01 Dec): the contract between the DisplayPort link (IcelandDp.c, lane DP9: PHY power-on, clocks, AUX, EDID,
 * mode choice, link training, the DP controller's timing) and the DPU's DP-out (IcelandDpuDirect.cpp icedp_out=, lane DP10:
 * a RAM framebuffer -> SSPP DMA -> LM -> PINGPONG -> INTF_0; NativeLegacyDisplay.cpp's second display on top). Plain C, no
 * state: IcelandDp.c owns the link, this header only names what crosses. DP11 (01 Dec): the three functions are filled
 * from DP9's stage S3 at the end of IcelandDp.c (icedp_s3=1 + icedp_out); the one public DP API (S3's own mode list,
 * iceland_dp_modes.h, is internal to it and the source the modes below are derived from).
 *
 * The link (a copy, taken by iceland_dp_get_link()):
 *   up        1 once the link is trained AND the controller's timing (REG_DP_TOTAL_HOR_VER .. MMSS_DP_INTF_CONFIG) runs
 *             modes[chosen] on the DPTX0 pixel clock; 0 otherwise (no sink, training failed, unplugged)
 *   seq       +1 at every change: link up / down, a retrain, another chosen mode, another sink. The DPU tears down and
 *             starts again on any change; the second display is unplugged across it
 *   hpd       the PAN's HPD for port 0 (1: a sink is there), up or not
 *   wide_bus  1 when MMSS_DP_INTF_CONFIG's DATABUS_WIDEN (bit 4) is set: INTF_0 then runs 2 pixels a clock (its horizontal
 *             timing halved, linux a2e1ea44 dpu_encoder_phys_vid.c:106-123, dp_panel.c:785-793); the pixel clock DP9 sets is
 *             then the mode's / 2 (dp_ctrl.c:2684)
 *   lanes, rate_khz, max_pclk_khz   the trained link and the most it carries (link budget and the branch device's downstream
 *             limit, DP9's), for the log and the mode filter
 *   modes[n_modes]   every timing DP9 found usable (EDID DTDs, standard timings, CTA SVDs within the range limits, the link
 *             budget, the downstream limit), best first; preferred = the EDID's own preferred timing
 *   chosen    the index of the mode the link runs now
 *   edid      the sink's EDID (base block + first extension), edid_len bytes (0: none read)
 */
#ifndef ICELAND_DP_LINK_H
#define ICELAND_DP_LINK_H
#include <stdint.h>
#include <stdbool.h>

#define ICELAND_DP_MODES 32

struct iceland_dp_mode {
	uint32_t pclk_khz;              /* the mode's pixel clock (not halved for the wide bus) */
	uint32_t vrefresh_mhz;          /* refresh in millihertz (59940, 60000, ...) */
	uint16_t hdisplay, hfp, hsync, hbp;
	uint16_t vdisplay, vfp, vsync, vbp;
	uint8_t hsync_neg, vsync_neg, preferred, interlaced;   /* interlaced modes: never listed (the DPU path is progressive) */
};

struct iceland_dp_link {
	uint32_t up, seq, hpd, wide_bus, lanes, rate_khz, max_pclk_khz;
	uint32_t n_modes, chosen;
	struct iceland_dp_mode modes[ICELAND_DP_MODES];
	uint32_t edid_len;
	uint8_t edid[256];
};

#ifdef __cplusplus
extern "C" {
#endif
/* IcelandDp.c (DP9 fills them; stubs until then) */
bool iceland_dp_get_link(struct iceland_dp_link *out);   /* false: no DP code / no link state at all */
/* macOS chose modes[index] (the display's work loop: record it and return; DP9's thread re-programs pclk + timing, retrains if
 * the budget needs it, then seq + 1 with chosen = index); 0 taken, < 0 refused */
int iceland_dp_set_mode(uint32_t index);
void iceland_dp_stream(bool on);                   /* INTF_0's timing engine is on (true) / about to stop (false) */
/* IcelandDpuDirect.cpp, for DP9's mode picker: the widest active line one layer mixer takes (LM_4 alone, no 3D merge) */
uint32_t iceland_dpout_max_width(void);
#ifdef __cplusplus
}
#endif
#endif /* ICELAND_DP_LINK_H */
