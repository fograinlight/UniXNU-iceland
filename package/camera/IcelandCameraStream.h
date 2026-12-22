/*
 * IcelandCameraStream.h - icecam=3 / icecam=4: RAW frames of the Pad 4's front camera into kernel memory.
 * Part of IcelandCameraHw.c (included there, after the sensor's power and bus helpers); nothing here runs
 * below icecam=3.
 *
 * The route is the one the owner's Linux runs this camera on (linux a2e1ea44d3c3, read by object; facts only): the
 * sensor in a RAW10 mode, CSIPHY5 (D-PHY, 4 lanes) -> CSID0 -> TFE0's RDI0 write master, a raw dump: no ISP block.
 *   kaanapali.dtsi:4087-4284       camss: csid0 0x9253000, vfe0 (TFE 0) 0x9151000, csiphy5 0x952d000; iommus apps_smmu
 *                                  stream 0x1c00; power domains TFE_0_GDSC, TITAN_TOP_GDSC; :4547 camcc 0x956d000 on
 *                                  MMCX + MXC (low_svs), GCC_CAMERA_AHB_CLK; :4522 csiphy5: CSIPHY5_CLK, CSI5PHYTIMER,
 *                                  CORE_AHB; supplies 0.9 V = L3I (0.88 V), 1.2 V = L1D (the board file :1161-1163)
 *   camcc-kaanapali.c              PLL0 (0x0) 1200 MHz: L 0x3e, CAL_L 0x48, alpha 0x8000, config 0x25c400e7 /
 *                                  0x0a8062e0 / 0xf51dea20, user 0x8408 (even / 2, odd / 3), user_u 2; PLL3 (0x3000)
 *                                  720.56 MHz: L 0x25, alpha 0x8777, user 0x408 (Taycan EKO_T: the GPU's PLL0 layout);
 *                                  sources (CMD, CFG = CMD + 4: source 10:8, divider 2 x div - 1 in 4:0): cphy_rx
 *                                  0x21064 and csid 0x212a4 at 400 MHz (PLL0 main 1, / 3), csi5phytimer 0x200a4 at
 *                                  400 MHz (PLL0 odd 3, / 1), tfe_0 0x21018 at 360.28 MHz (PLL3 even 6, / 1),
 *                                  camnoc_rt_axi 0x212cc at 300 MHz (PLL0 even 2, / 2; hw_clk_ctrl: CFG bit 20);
 *                                  the AHB sources get no rate in Linux (left as found); branches and GDSCs below
 *   camss.c:92-314                 csid_res / vfe_res_kaanapali: which clocks each block takes, and their rates
 *   phy-qcom-mipi-csi2-3ph-dphy.c  mipi_csi2_dphy_3nm_kaanapali: common block at 0x1000, status at +0x138; reset,
 *                                  version, CTRL5 = clock lane bit 7 | data lanes 0 2 4 6, CTRL6 = 1, CTRL7 = 2,
 *                                  CTRL0 = 0, the lane list (skew calibration entries not written), CTRL11..21 = 0;
 *                                  settle count = (85 ns + 6 x UI / 2) / the timer's period - 6
 *   camss-csid-gen4.c              the CSID's reset, RX and RDI registers and its register-update commands
 *   camss-vfe-gen4.c               the TFE's bus at 0x1000: write master 23 = RDI0, frame mode, address >> 8
 *   camss-vfe.c:506-600            two addresses queued at the start, the next one at every buffer-done
 *   drivers/media/i2c/sc1320cs.c   the stream start: soft reset 0x0103 = 1, 0.2 ms, the mode's list, exposure
 *                                  0x3e00 (24 bit, lines << 5), frame length 0x320e, gain 0x3e08 (ladder) and 0x3e07
 *                                  (fine), then 0x0100 = 1; front: 1632x1224 BGGR10, 4 lanes, link 330 MHz, 30 fps
 *   interconnect/qcom/kaanapali.c:1303  BCM "MM1": the camera NoC's masters to the multimedia NoC
 * The SMMU window is IcelandWifiPci.cpp's (the same apps SMMU, proven on the tablet): a free stream match register
 * and a free context bank, stage 1, a 32-bit input space, only the frame buffers mapped; unmatched streams fault on
 * this SMMU (sCR0 0x2b0406: USFCFG), so without the window the write master could store nothing.
 * UniXNU's Pad 8 Pro port (docs/drivers/camera.md, MIT) gave the order of the teardown (the window first, while its
 * clocks run), the report before the power-down, and the stale buffer-done rule.
 *
 * The sensor's register list is not in this file: it comes from the stock camera's bus trace and is the owner's
 * private data. A private build links iceland_cam_front_tbl / _n (strong); without them level 3 stops before any
 * camera-subsystem write.
 *
 *   icecam=3        the survey, then: the front sensor streaming, icecam_frames (4) frames into three buffers, the
 *                   newest whole one measured (written extent, per Bayer position min / mean / max and an 8-bin
 *                   histogram, a text thumbnail), everything powered down and put back
 *   icecam=4        ... for icecam_secs (20) seconds, each frame made into a half-size BGRA picture on the CPU, the
 *                   gain following the picture's brightness; a line a second
 *   icecam_stop=N   stop after step N (301..316) and take everything down again
 *   icecam_gain=G   the start gain x 128 (512 = 4x, Linux's start), icecam_exp=L the exposure in lines (2495)
 *   icecam_mmcx=V / icecam_mxc=V  the level asked of the two rails (320: at or above the boot display's)
 *   icecam_smr=N / icecam_cb=N    the SMMU's stream match register (14) and context bank (10); without the word each
 *                   is picked at every start (kit2-cam): today's when free, else sheng's rule (see cam_smmu_pick)
 *   icecam_ae=N     the service's (icecam=5) auto exposure: 0 off (icecam_gain / icecam_exp stay), 1 the gain only (the
 *                   loop of w4..kit2), 2 (default) the exposure too, below its maximum only when the gain is at 1x
 * CAM3 (29 Nov; every word off by default = kit2-fix9's behaviour):
 *   icecam_bcm=2    BCM MM0 (qns_mem_noc_hf) and SH1 (qnm_mnoc_hf) voted too, with MM1 at step 301, before TITAN_TOP
 *                   powers on: the rest of the camera NoC's path to DDR (linux b2532281 camss.c:5559-5595, :5669-5670;
 *                   kaanapali.c:1297-1312, :1367-1375: MM0, MM1, SH1, none keep-alive). On the TB323FU (same SoC) a
 *                   stream start with the display off hung there: MM1 0x5002c, MM0 0x50028 and SH1 0x50008 never
 *                   completed. Linux drops the
 *                   three once TITAN_TOP is off; here MM0 and SH1 stay voted to the boot's end, as MMCX / MXC do: the
 *                   display's scan-out runs on the same two BCMs, nothing of ours votes them for it, and a release from
 *                   this DRV (apps RSC drv-2, the boot chain's) could take the boot chain's display vote with it
 *   icecam_phyrst=1 CSIPHY 5 left in software reset at the stream's stop: COMMON_CTRL0 = 1, 30 us (linux 7186fac9
 *                   camss-csiphy-3ph-1-0.c:1214-1215: 1, then 20-40 us); the next stream's step 314 takes it out of
 *                   reset as before (CTRL0 1, 6 ms, 0; Linux :1164 writes 0 at the lanes' enable). Needed before a
 *                   second sensor on another CSIPHY
 *   icecam_cam3=B   the short form for the 970-byte line (svc.h): 0x1 icecam_bcm=2, 0x2 icecam_phyrst=1 and svc.h's
 *                   0x4 trace, 0x8 catch-up, 0x10 6 buffers, 0x20 re-arm 70 ms; 63 = all. A word of its own wins
 * piano (BSD, the same camera design on SM8750) votes MM1 only and leaves MM0 to the boot display (CameraHw.h:357-358,
 * docs/drivers/camera.md:381); sheng has no camera driver.
 */

struct icecam_reg {
	uint16_t reg;
	uint8_t val, pad;
};
/* SmartSens SC820CS 1632x1224 2x2-binned 4-lane D-PHY RAW10 register sequence (soft reset 0x0103 done before loop). */
static const struct icecam_reg iceland_cam_front_tbl[] = {
	{ 0x0100u, 0x00u, 0u },
	{ 0x36e9u, 0x80u, 0u }, { 0x37f9u, 0x80u, 0u }, { 0x36e9u, 0x24u, 0u }, { 0x37f9u, 0x24u, 0u },
	{ 0x301fu, 0x0eu, 0u }, { 0x3205u, 0xc7u, 0u }, { 0x3211u, 0x04u, 0u },
	{ 0x3270u, 0x00u, 0u }, { 0x3271u, 0x00u, 0u }, { 0x3272u, 0x00u, 0u }, { 0x3273u, 0x03u, 0u },
	{ 0x3301u, 0x08u, 0u }, { 0x3303u, 0x10u, 0u }, { 0x3306u, 0x84u, 0u }, { 0x3309u, 0x88u, 0u },
	{ 0x330au, 0x01u, 0u }, { 0x330bu, 0x0cu, 0u }, { 0x330cu, 0x10u, 0u }, { 0x330du, 0x18u, 0u },
	{ 0x330eu, 0x30u, 0u }, { 0x3314u, 0x15u, 0u }, { 0x331fu, 0x79u, 0u }, { 0x3326u, 0x0eu, 0u },
	{ 0x3327u, 0x0au, 0u }, { 0x3329u, 0x0bu, 0u }, { 0x3333u, 0x10u, 0u }, { 0x3334u, 0x40u, 0u },
	{ 0x335du, 0x60u, 0u }, { 0x3364u, 0x56u, 0u }, { 0x336cu, 0xceu, 0u },
	{ 0x3390u, 0x08u, 0u }, { 0x3391u, 0x09u, 0u }, { 0x3392u, 0x0fu, 0u }, { 0x3393u, 0x10u, 0u },
	{ 0x3394u, 0x20u, 0u }, { 0x3395u, 0x28u, 0u }, { 0x33adu, 0x3cu, 0u }, { 0x33afu, 0x70u, 0u },
	{ 0x33b2u, 0x70u, 0u }, { 0x33b3u, 0x40u, 0u },
	{ 0x349fu, 0x1eu, 0u }, { 0x34a6u, 0x09u, 0u }, { 0x34a7u, 0x0fu, 0u }, { 0x34a8u, 0x30u, 0u },
	{ 0x34a9u, 0x20u, 0u }, { 0x34f8u, 0x1fu, 0u }, { 0x34f9u, 0x08u, 0u },
	{ 0x3637u, 0x43u, 0u }, { 0x363cu, 0x8du, 0u }, { 0x3670u, 0x4au, 0u }, { 0x3674u, 0xf6u, 0u },
	{ 0x3675u, 0xdcu, 0u }, { 0x3676u, 0xccu, 0u }, { 0x367cu, 0x09u, 0u }, { 0x367du, 0x0fu, 0u },
	{ 0x3221u, 0x66u, 0u },
	{ 0x3690u, 0x34u, 0u }, { 0x3691u, 0x44u, 0u }, { 0x3692u, 0x55u, 0u }, { 0x3698u, 0x86u, 0u },
	{ 0x3699u, 0x8du, 0u }, { 0x369au, 0x99u, 0u }, { 0x369bu, 0xb7u, 0u }, { 0x369cu, 0x0fu, 0u },
	{ 0x369du, 0x1fu, 0u }, { 0x36a2u, 0x09u, 0u }, { 0x36a3u, 0x0bu, 0u }, { 0x36a4u, 0x0fu, 0u },
	{ 0x36b0u, 0x48u, 0u }, { 0x36b1u, 0x38u, 0u }, { 0x36b2u, 0x41u, 0u },
	{ 0x370fu, 0x01u, 0u }, { 0x3724u, 0xc1u, 0u }, { 0x3771u, 0x07u, 0u }, { 0x3772u, 0x03u, 0u },
	{ 0x3773u, 0x63u, 0u }, { 0x377au, 0x08u, 0u }, { 0x377bu, 0x0fu, 0u },
	{ 0x3901u, 0x04u, 0u }, { 0x3903u, 0xa0u, 0u }, { 0x3905u, 0x8du, 0u }, { 0x391du, 0x01u, 0u },
	{ 0x3926u, 0x23u, 0u }, { 0x393fu, 0x80u, 0u }, { 0x3940u, 0x00u, 0u }, { 0x3941u, 0x00u, 0u },
	{ 0x3942u, 0x00u, 0u }, { 0x3943u, 0x63u, 0u }, { 0x3944u, 0x5fu, 0u },
	{ 0x3e00u, 0x01u, 0u }, { 0x3e01u, 0x38u, 0u }, { 0x3e02u, 0x00u, 0u },
	{ 0x4401u, 0x13u, 0u }, { 0x4402u, 0x03u, 0u }, { 0x4403u, 0x0eu, 0u }, { 0x4404u, 0x28u, 0u },
	{ 0x4405u, 0x34u, 0u }, { 0x4407u, 0x0eu, 0u }, { 0x440cu, 0x42u, 0u }, { 0x440du, 0x42u, 0u },
	{ 0x440eu, 0x32u, 0u }, { 0x440fu, 0x53u, 0u }, { 0x4412u, 0x01u, 0u }, { 0x4424u, 0x01u, 0u },
	{ 0x442du, 0x00u, 0u }, { 0x442eu, 0x00u, 0u },
	{ 0x4509u, 0x28u, 0u }, { 0x450du, 0x18u, 0u }, { 0x451du, 0xc8u, 0u }, { 0x4526u, 0x09u, 0u },
	{ 0x5000u, 0x0eu, 0u }, { 0x550eu, 0x00u, 0u }, { 0x550fu, 0xbcu, 0u },
	{ 0x5780u, 0x66u, 0u }, { 0x578du, 0x40u, 0u }, { 0x57aau, 0xebu, 0u },
	/* Mode 1: 1632x1224 @ 2x2 binning, RAW10 */
	{ 0x301fu, 0x0eu, 0u },
	{ 0x3200u, 0x00u, 0u }, { 0x3201u, 0x00u, 0u }, { 0x3202u, 0x00u, 0u }, { 0x3203u, 0x00u, 0u },
	{ 0x3204u, 0x0cu, 0u }, { 0x3206u, 0x09u, 0u }, { 0x3207u, 0x9fu, 0u },
	{ 0x3208u, 0x06u, 0u }, { 0x3209u, 0x60u, 0u }, { 0x320au, 0x04u, 0u }, { 0x320bu, 0xc8u, 0u },
	{ 0x3210u, 0x00u, 0u }, { 0x3212u, 0x00u, 0u }, { 0x3213u, 0x04u, 0u }, { 0x3215u, 0x31u, 0u },
	{ 0x3220u, 0x01u, 0u }, { 0x5000u, 0x4eu, 0u }, { 0x5900u, 0xf1u, 0u }, { 0x5901u, 0x04u, 0u },
};
static const uint32_t iceland_cam_front_tbl_n = (uint32_t)(sizeof(iceland_cam_front_tbl) / sizeof(iceland_cam_front_tbl[0]));

extern int iceland_rpmh_bcm(const char *name, bool up);
extern int iceland_rpmh_arc(const char *name, uint32_t vlvl);

/* ---- the geometry and the pure parts (the host test runs these) ---------------------------------------------------- */

#define CAM_W                   1632u
#define CAM_H                   1224u
#define CAM_BPL                 (CAM_W * 10u / 8u)              /* 2040: RAW10, MIPI packing */
#define CAM_BPL16               ((CAM_BPL + 15u) & ~15u)        /* 2048: the driver's stride for FRAME_INCR */
#define CAM_BUF_BYTES           0x300000u                       /* a frame (at most 2048 x 1224) and its guard */
#define CAM_BUFS                3u
#define CAM_FILL                0xa5u
#define CAM_IOVA                0x10000000u
#define CAM_L3_MAX              9u                              /* CAM3: up to 6 service buffers (18 MB): 9 level-3 tables */
#define CAM_TBL_BYTES           ((2u + CAM_L3_MAX) * 0x1000u)   /* level 1, level 2, the level-3 tables (was 8 pages) */
#define CAM_LINK_HZ             330000000ull
#define CAM_TIMER_HZ            400000000u
#define CAM_VTS                 2500u
#define CAM_BLACK               64u                             /* of 1023 (the owner's Linux tuning) */
#define OUT_W                   (CAM_W / 2u)
#define OUT_H                   (CAM_H / 2u)

/* phy_qcom_mipi_csi2_settle_cnt_calc */
static uint32_t
cam_settle(uint64_t link_hz, uint32_t timer_hz)
{
	uint32_t ui_ps = (uint32_t)(1000000000000ull / link_hz) / 2;
	uint32_t settle_ps = 85000 + 6 * ui_ps, timer_ps = (uint32_t)(1000000000000ull / timer_hz);

	return settle_ps / timer_ps < 6 ? 0 : settle_ps / timer_ps - 6;
}

/* pixel x of a RAW10 MIPI-packed line: four pixels' top 8 bits in four bytes, their low 2 bits in the fifth */
static inline uint32_t
cam_px(const uint8_t *row, uint32_t x)
{
	const uint8_t *g = row + (x >> 2) * 5;

	return (uint32_t)g[x & 3] << 2 | ((g[4] >> ((x & 3) * 2)) & 3);
}

struct cam_stats {
	uint32_t min[4], max[4], hist[4][8];
	uint64_t sum[4], n[4];
};

/* per Bayer position (row parity x 2 + column parity): every pixel of every `step`-th row pair */
static void
cam_measure(const uint8_t *frame, uint32_t stride, uint32_t step, struct cam_stats *s)
{
	bzero(s, sizeof(*s));
	for (unsigned k = 0; k < 4; k++) {
		s->min[k] = 1023;
	}
	for (uint32_t y = 0; y + 1 < CAM_H; y += 2 * step) {
		for (uint32_t r = 0; r < 2; r++) {
			const uint8_t *row = frame + (uint64_t)(y + r) * stride;

			for (uint32_t x = 0; x < CAM_W; x++) {
				uint32_t v = cam_px(row, x), k = r * 2 + (x & 1);

				s->sum[k] += v;
				s->n[k]++;
				s->hist[k][v >> 7]++;
				if (v < s->min[k]) {
					s->min[k] = v;
				}
				if (v > s->max[k]) {
					s->max[k] = v;
				}
			}
		}
	}
}

/* how far the buffer was written: one past the last byte that is not the fill */
static uint32_t
cam_extent(const uint8_t *buf, uint32_t size)
{
	while (size > 0 && buf[size - 1] == CAM_FILL) {
		size--;
	}
	return size;
}

static bool
cam_all_fill(const uint8_t *p, uint32_t n)
{
	for (uint32_t i = 0; i < n; i++) {
		if (p[i] != CAM_FILL) {
			return false;
		}
	}
	return true;
}

/* 48 x 16 cells of the green pixels' brightness (black level off, the frame's own maximum as white) */
#define THUMB_W                 48u
#define THUMB_H                 16u
static void
cam_thumb_row(const uint8_t *frame, uint32_t stride, uint32_t ty, uint32_t white, char *out)
{
	static const char shade[] = " .:-=+*#%@";
	uint32_t y0 = ty * (CAM_H / THUMB_H);

	for (uint32_t tx = 0; tx < THUMB_W; tx++) {
		uint32_t x0 = tx * (CAM_W / THUMB_W), sum = 0, n = 0;

		for (uint32_t y = y0; y < y0 + CAM_H / THUMB_H; y += 8) {
			const uint8_t *row = frame + (uint64_t)y * stride;         /* an even row: B G B G */

			for (uint32_t x = x0 | 1; x < x0 + CAM_W / THUMB_W; x += 4) {
				uint32_t v = cam_px(row, x);

				sum += v > CAM_BLACK ? v - CAM_BLACK : 0;
				n++;
			}
		}
		sum = n ? sum / n : 0;
		out[tx] = shade[white ? MIN(sum * 9 / white, 9u) : 0];
	}
	out[THUMB_W] = 0;
}

/*
 * The half-size picture: each 2 x 2 quad (B G / G R) one BGRA pixel, from the pixels' top 8 bits; black level off,
 * rough daylight gains (red x 1.8, blue x 1.6: a start, not a calibration), a square-root tone curve. Returns the
 * mean of the quads' green before the gains (0..255, black level off): the brightness the gain follows.
 */
static uint8_t cam_curve[256];

static void
cam_curve_init(void)
{
	for (uint32_t i = 0, r = 0; i < 256; i++) {
		while ((r + 1) * (r + 1) <= i * 255) {
			r++;
		}
		cam_curve[i] = (uint8_t)r;
	}
}

/*
 * CHK C1, boot-arg icecam_awb=1 (default 0: the fixed red x 1.8 / blue x 1.6 above): grey-world white balance, as
 * UniXNU-caihong 9977d5de package/PadCamera.cpp:350-351,1453-1469 (BSD-2-Clause-Patent; the same SmartSens family): the
 * red and blue gains (8.8) start at x 1.25 / x 1.41 and after each frame move a quarter of the way to green's mean over
 * the colour's own (before the gains, black level off), inside x 1 .. x 4. A line at the first frame and every 1024.
 */
static struct {
	int on;                         /* -1 not read yet */
	uint32_t r, b, frames;          /* the gains in 8.8 */
} cam_awb = { -1, 461, 410, 0 };

static uint32_t
cam_debayer(const uint8_t *frame, uint32_t stride, uint8_t *bgra, uint32_t means[3])
{
	uint64_t gsum = 0, sum[3] = { 0, 0, 0 }, rsum = 0, bsum = 0;
	const uint32_t black = CAM_BLACK >> 2;

	if (cam_awb.on < 0) {
		uint32_t awb_arg = 1;
		(void)PE_parse_boot_argn("icecam_awb", &awb_arg, sizeof(awb_arg));
		cam_awb.on = awb_arg ? 1 : 0;
		if (cam_awb.on) {
			cam_awb.r = 320;
			cam_awb.b = 360;
		}
	}
	const uint32_t rg = cam_awb.r, bg = cam_awb.b;

	for (uint32_t y = 0; y < OUT_H; y++) {
		const uint8_t *r0 = frame + (uint64_t)(2 * y) * stride, *r1 = r0 + stride;
		uint8_t *o = bgra + (uint64_t)y * OUT_W * 4;

		for (uint32_t x = 0; x < OUT_W; x += 2, r0 += 5, r1 += 5, o += 8) {
			for (uint32_t k = 0; k < 2; k++) {
				uint32_t b = r0[2 * k], g = ((uint32_t)r0[2 * k + 1] + r1[2 * k]) / 2, r = r1[2 * k + 1];

				b = b > black ? b - black : 0;
				g = g > black ? g - black : 0;
				r = r > black ? r - black : 0;
				gsum += g;
				rsum += r;
				bsum += b;
				b = MIN(b * bg >> 8, 255u);
				r = MIN(r * rg >> 8, 255u);
				g = MIN(g, 255u);
				o[4 * k] = cam_curve[b];
				o[4 * k + 1] = cam_curve[g];
				o[4 * k + 2] = cam_curve[r];
				o[4 * k + 3] = 0xff;
				sum[0] += o[4 * k + 2];
				sum[1] += o[4 * k + 1];
				sum[2] += o[4 * k];
			}
		}
	}
	for (unsigned k = 0; k < 3; k++) {
		means[k] = (uint32_t)(sum[k] / (OUT_W * OUT_H));
	}
	if (cam_awb.on == 1 && rsum != 0 && bsum != 0 && gsum != 0) {
		const uint32_t tr = (uint32_t)MIN(MAX(gsum * 256 / rsum, 256ull), 1024ull);
		const uint32_t tb = (uint32_t)MIN(MAX(gsum * 256 / bsum, 256ull), 1024ull);

		cam_awb.r = (cam_awb.r * 3 + tr) >> 2;
		cam_awb.b = (cam_awb.b * 3 + tb) >> 2;
		if ((cam_awb.frames++ & 1023) == 0) {
			printf("icecam: icecam_awb=1: frame %u: red x %u/256, blue x %u/256\n", cam_awb.frames, cam_awb.r, cam_awb.b);
		}
	}
	return (uint32_t)(gsum / (OUT_W * OUT_H));
}

/* the gain (x 128) for the next frames: toward a green mean of 56 of 255, at most x 4 a step, inside 1x .. 64x */
static uint32_t
cam_ae(uint32_t gain, uint32_t green)
{
	uint32_t want;

	if (green >= 42 && green <= 70) {
		return gain;
	}
	want = green == 0 ? gain * 4 : (uint32_t)((uint64_t)gain * 56 / green);
	want = MIN(want, gain * 4);
	want = MAX(want, gain / 4);
	return MIN(MAX(want, 128u), 8192u);
}

/*
 * kit2-cam (icecam_ae=2): the exposure (lines) and the gain (x 128) for the next frames, toward cam_ae's target (a green
 * mean of 56 of 255, the band 42..70, at most x 4 a step), the light they give being exposure x gain. The exposure is
 * spent first (up to CAM_VTS - 5, the frame's limit: the Linux driver's exposure range 1 .. VTS - 5, sc1320cs.c), the
 * gain only above it: so while the gain is above 1x and the exposure at its maximum (every scene the gain-only loop
 * handled) the answer is cam_ae's, and only a scene too bright at 1x shortens the exposure (to CAM_EXP_MIN at least).
 * T970 (facts only) runs its exposure every 8 frames over CCI; the owner's Fedora (libcamera's soft ISP) changes the
 * same two controls while streaming. Returns true when either changed.
 */
#define CAM_EXP_MIN             4u

/*
 * S18-CAM anti-banding (icecam_band=50|60, default 50; 0 = off). Under mains light the picture's brightness beats at
 * twice the mains frequency, so an exposure that is a whole number of those half periods (10 ms at 50 Hz, 8.33 ms at
 * 60 Hz) integrates the same light in every line: no rolling bars. The half period in lines is
 * CAM_VTS x fps / (2 x mains), with fps the MEASURED frame rate (the sensor's own clock is the line clock; opp's PR 265
 * measures it for the same reason: a stream restarted on a PLL that was reconfigured out of reset ran +4.9 % fast).
 * Method only from opp (BSD-2-Clause-Patent, yzddmr6/onepluspad-2pro-macos PR 265, aeBandLines / aeSplit); the code is ours.
 * fps_x100 is the frame rate x 100 (3000 = nominal). Below one half period the bars cannot be avoided by the exposure
 * (a bright scene): the exposure stays as the loop asks.
 */
static uint32_t
cam_band_lines(uint32_t mains, uint32_t fps_x100)
{
	if (mains != 50 && mains != 60) {
		return 0;
	}
	if (fps_x100 < 2500 || fps_x100 > 3500) {
		fps_x100 = 3000;
	}
	return (uint32_t)(((uint64_t)CAM_VTS * fps_x100 + 100ull * mains) / (200ull * mains));
}

/* the frame rate x 100 from two (SOF count, ms) readings; 0 when they are too close to say */
static uint32_t
cam_fps_x100(uint32_t sof_a, uint64_t ms_a, uint32_t sof_b, uint64_t ms_b)
{
	if (sof_b <= sof_a + 20 || ms_b <= ms_a) {
		return 0;
	}
	return (uint32_t)((uint64_t)(sof_b - sof_a) * 100000ull / (ms_b - ms_a));
}

/* the exposure rounded down to whole half periods, the light kept in the gain (x 128); false = nothing to snap */
static bool
cam_band_snap(uint32_t band, uint32_t *exp, uint32_t *gain)
{
	uint64_t light = (uint64_t)*exp * *gain;
	uint32_t e;

	if (band == 0 || *exp < band || *exp % band == 0) {
		return false;
	}
	e = *exp / band * band;
	*gain = (uint32_t)MIN(MAX(light / e, 128ull), 8192ull);
	*exp = e;
	return true;
}

static bool
cam_ae2(uint32_t *gain, uint32_t *exp, uint32_t green, uint32_t band)
{
	const uint32_t emax = CAM_VTS - 5;
	uint64_t cur = (uint64_t)*exp * *gain, want;
	uint32_t g, e;

	if (green >= 42 && green <= 70) {
		/* a good picture: only the banding snap (when the half period was measured or the exposure came from elsewhere) */
		return cam_band_snap(band, exp, gain);
	}
	want = green == 0 ? cur * 4 : cur * 56 / green;
	want = MIN(want, cur * 4);
	want = MAX(want, cur / 4);
	if (want / 128 >= emax) {
		e = emax;
		g = (uint32_t)MIN(want / emax, 8192ull);
		g = MAX(g, 128u);
	} else {
		e = (uint32_t)MAX(want / 128, (uint64_t)CAM_EXP_MIN);
		g = 128;
	}
	if (band && e >= band && e % band) {
		/* whole half periods only; the light that drops comes back as gain (want = the light asked for) */
		e = e / band * band;
		g = (uint32_t)MIN(MAX(want / e, 128ull), 8192ull);
	}
	if (g == *gain && e == *exp) {
		return false;
	}
	*gain = g;
	*exp = e;
	return true;
}

/* sc1320cs.c's gain split: the analogue ladder's step and the fine digital gain */
static void
cam_gain_regs(uint32_t gain, uint8_t *ladder, uint8_t *fine)
{
	static const uint8_t steps[] = { 0x00, 0x08, 0x09, 0x0b, 0x0f, 0x1f, 0x3f };
	uint32_t step = 0, f;

	while (step < 6 && (gain >> (step + 1)) >= 128) {
		step++;
	}
	f = gain >> step;
	*ladder = steps[step];
	*fine = (uint8_t)MIN(MAX(f, 0x80u), 0xffu);
}

/* the window's tables: 4 KB pages, level 1 -> level 2 -> `n3` level-3 tables, `bytes` at CAM_IOVA -> pa */
static void
cam_tables(uint64_t *l1, uint64_t *l2, uint64_t *l3, uint64_t l2_pa, const uint64_t *l3_pa, uint32_t n3, uint64_t pa,
    uint32_t bytes)
{
	l1[(CAM_IOVA >> 30) & 0x1ff] = l2_pa | 3;
	for (uint32_t k = 0; k < n3; k++) {
		l2[((CAM_IOVA >> 21) & 0x1ff) + k] = l3_pa[k] | 3;
	}
	/* Normal non-cacheable (AttrIndx 0), outer shareable, access flag, read/write, nG, XN: IcelandWifiPci.cpp's */
	for (uint32_t i = 0; i < bytes / 0x1000; i++) {
		l3[i] = (pa + i * 0x1000ull) | 3 | 1ull << 10 | 2ull << 8 | 1ull << 6 | 1ull << 11 | 3ull << 53;
	}
}

#ifndef ICECAM_PURE_ONLY

/* ---- registers ------------------------------------------------------------------------------------------------------ */

#define CAMCC_PHYS              0x0956d000UL
#define CSID_PHYS               0x09253000UL
#define VFE_PHYS                0x09151000UL
#define PHY_PHYS                0x0952d000UL
#define SMMU_PHYS               0x15000000UL
#define CAM_SID                 0x1c00u

#define CC_PLL0                 0x0000u
#define CC_PLL3                 0x3000u
#define P_MODE                  0x00u
#define P_OPMODE                0x04u
#define P_L                     0x10u
#define P_ALPHA                 0x14u
#define P_USER                  0x18u
#define P_USER_U                0x1cu
#define P_CONFIG                0x20u
#define P_OUTCTRL               (1u << 0)
#define P_RESET_N               (1u << 2)
#define P_LOCK                  (1u << 31)
#define P_VOTE_RUN              (1u << 25)

#define CC_TITAN_GDSCR          0x21334u
#define CC_TFE0_GDSCR           0x21004u
#define GDSC_COLLAPSE           (1u << 0)
#define GDSC_RETAIN             (1u << 11)
#define GDSC_WAITS_MASK         (0xfu << 20 | 0xfu << 16 | 0xfu << 12)
#define GDSC_WAITS              (2u << 20 | 2u << 16 | 0xfu << 12)
#define GDSC_ON                 (1u << 31)
#define GDSC_CFG_UP             (1u << 16)      /* GDSCR + 4 */
#define GDSC_CFG_DOWN           (1u << 15)

#define CSID_TOP_STATUS         0x180u
#define CSID_TOP_MASK           0x184u
#define CSID_TOP_CLEAR          0x188u
#define CSID_BUF_STATUS         0x1a0u
#define CSID_BUF_MASK           0x1a4u
#define CSID_BUF_CLEAR          0x1a8u
#define CSID_RX_STATUS          0x1b0u
#define CSID_RX_MASK            0x1b4u
#define CSID_RX_CLEAR           0x1b8u
#define CSID_RDI_STATUS         0x224u
#define CSID_RDI_MASK           0x228u
#define CSID_RDI_CLEAR          0x22cu
#define CSID_RST_CFG            0x108u
#define CSID_RST_CMD            0x10cu
#define CSID_IRQ_CMD            0x110u
#define CSID_RUP_CMD            0x114u
#define CSID_AUP_CMD            0x118u
#define CSID_RUP_AUP_CMD        0x11cu
#define CSID_RX_CFG0            0x880u
#define CSID_RX_CFG1            0x884u
#define CSID_RDI_CFG0           0x5480u
#define CSID_RDI_CTRL           0x5488u
#define CSID_RDI_CFG1           0x5494u
#define CSID_RDI_PIX_STORE      0x5498u
#define RDI0_BIT                (1u << 8)       /* in the RUP / AUP commands */
#define BUF_DONE_RDI0           (1u << 16)
#define RDI_SOF                 (1u << 12)      /* UniXNU-xiaomi17u's reading of this CSID's RDI status word */
#define RDI_EOF                 (1u << 9)
#define RDI_RUP_DONE            (1u << 23)

#define VFE_CGC                 0x1008u
#define VFE_TEST_BUS            0x1128u
#define VFE_WM                  0x2c00u         /* 0x1000 + 0x500 + 23 x 0x100 */

#define PHY_CTRL(n)             (0x1000u + 4u * (n))
#define PHY_STATUS(n)           (0x1138u + 4u * (n))

/* what is up, for the teardown */
#define D_ARC                   0x00001u
#define D_BCM                   0x00002u
#define D_AXI                   0x00004u
#define D_CBCR                  0x00008u
#define D_TITAN                 0x00010u
#define D_PLL0                  0x00020u
#define D_PLL3                  0x00040u
#define D_RCG                   0x00080u
#define D_TFE                   0x00100u
#define D_BRANCH                0x00200u
#define D_SMMU                  0x00400u
#define D_WM                    0x00800u
#define D_CSID                  0x01000u
#define D_PHY                   0x02000u
#define D_SENSOR                0x04000u
#define D_STREAM                0x08000u
#define D_PHY09                 0x10000u

static struct rail phy09 = { .name = "L3I (CSIPHY 0.88 V)", .res = "L3I_E0", .mv = 880,
	                     .p = { .name = "L3I", .ppid = 0x8c3 }, .alt = { .name = "L3I (alt)", .ppid = 0x842 } };

static const struct {
	const char *name;
	uint32_t cmd, cfg;
} cam_rcg[] = {
	{ "cphy_rx 400 MHz", 0x21064, 1u << 8 | 5 },
	{ "csid 400 MHz", 0x212a4, 1u << 8 | 5 },
	{ "csi5phytimer 400 MHz", 0x200a4, 3u << 8 | 1 },
	{ "tfe_0 360.28 MHz", 0x21018, 6u << 8 | 1 },
	{ "camnoc_rt_axi 300 MHz", 0x212cc, 1u << 20 | 2u << 8 | 3 },
};
#define CAM_RCGS                (sizeof(cam_rcg) / sizeof(cam_rcg[0]))

/* wait: 1 = CLK_OFF must clear, 0 = not waited on (Linux: a delay, or voted / gated by hardware) */
static const struct {
	const char *name;
	uint32_t off;
	uint8_t wait;
} cam_branch[] = {
	{ "cam_top_ahb", 0x2137c, 1 }, { "cam_top_fast_ahb", 0x2136c, 1 }, { "core_ahb", 0x21348, 0 },
	{ "camnoc_rt_axi", 0x212e4, 1 }, { "camnoc_nrt_axi", 0x212f8, 0 }, { "qdss_debug_xo", 0x21330, 1 },
	{ "tfe_0_main_fast_ahb", 0x2105c, 1 }, { "tfe_0_main", 0x21030, 1 }, { "camnoc_rt_tfe_0_main", 0x21040, 1 },
	{ "camnoc_rt_tfe_1_main", 0x210bc, 0 }, { "camnoc_rt_tfe_2_main", 0x21120, 0 },
	{ "csid", 0x212bc, 1 }, { "csid_csiphy_rx", 0x20020, 1 }, { "csiphy5", 0x200c0, 1 }, { "csi5phytimer", 0x200bc, 1 },
};
#define CAM_BRANCHES            (sizeof(cam_branch) / sizeof(cam_branch[0]))
static const uint32_t cam_cbcr[4] = { 0x21398, 0x21390, 0x21364, 0x21368 };  /* DRV AHB, DRV XO, GDSC, sleep: Linux's always-on */

/* the lane list of phy-qcom-mipi-csi2-3ph-dphy.c (lane_regs_x1e80100, as kaanapali uses it), without the skew entries:
 * per lane base the same 17 entries; the clock lane at 0xe00 has its own; `settle` marks the settle count's register */
static const struct {
	uint16_t reg;
	uint8_t val, wait_us;
} phy_data_lane[] = {
	{ 0x94, 0x00, 0 }, { 0xa0, 0x00, 0 }, { 0x90, 0x0f, 0 }, { 0x98, 0x08, 0 }, { 0x94, 0x07, 1 }, { 0x30, 0x00, 0 },
	{ 0x00, 0x8e, 0 }, { 0x38, 0xfe, 0 }, { 0x2c, 0x01, 0 }, { 0x34, 0x0f, 0 }, { 0x1c, 0x0a, 0 }, { 0x14, 0x60, 0 },
	{ 0x3c, 0xb8, 0 }, { 0x04, 0x0c, 0 }, { 0x20, 0x00, 0 }, { 0x08, 0x10, 0 /* settle */ }, { 0x10, 0x52, 0 },
}, phy_clock_lane[] = {
	{ 0x94, 0x00, 0 }, { 0xa0, 0x00, 0 }, { 0x90, 0x0f, 0 }, { 0x98, 0x08, 0 }, { 0x94, 0x07, 1 }, { 0x30, 0x00, 0 },
	{ 0x28, 0x04, 0 }, { 0x00, 0x80, 0 }, { 0x0c, 0xff, 0 }, { 0x38, 0x1f, 0 }, { 0x2c, 0x01, 0 }, { 0x34, 0x0f, 0 },
	{ 0x1c, 0x0a, 0 }, { 0x14, 0x60, 0 }, { 0x3c, 0xb8, 0 }, { 0x04, 0x0c, 0 }, { 0x20, 0x00, 0 },
	{ 0x08, 0x10, 0 /* settle */ }, { 0x10, 0x52, 0 },
};
static const uint16_t phy_lane_base[5] = { 0x000, 0xe00, 0x400, 0x800, 0xc00 };     /* the list's order: lane 0, clock, 1, 2, 3 */

static struct {
	vm_offset_t cc, csid, vfe, phy, gr0, gr1, cb, gcc, smmu;      /* smmu: the whole 1 MB (kit2-cam: any bank's page) */
	uint32_t did, stop, writes;
	uint32_t f_axi, f_cbcr[4], f_titan, f_tfe, f_pll[2][7], f_rcg[CAM_RCGS][2], f_branch[CAM_BRANCHES];
	uint32_t f_smr, f_s2cr, smr, bank, asid, ae, bcm, phyrst;      /* bcm, phyrst: CAM3's icecam_bcm / icecam_phyrst */
	uint32_t pllreset, band, band_lines;    /* S18-CAM: icecam_pllreset (1), icecam_band (50 Hz; 0 off); the half period in lines */
	bool smr_fixed, bank_fixed;             /* icecam_smr / icecam_cb on the line: that slot, no search */
	uint32_t nbufs;                         /* CAM_BUFS, or the service's SVC_BUFS */
	bool pll_ours[2], quiet;                /* quiet: the named stores are counted, not said (the service's later sessions) */
	vm_offset_t buf, tables, out;
	uint64_t buf_pa;
	uint32_t gain, exp, stride;
	/* the stream */
	uint32_t frames, stale, sof, eof, rup, rx_bits, rdi_bits, queued;
	uint64_t t_on, t_first;
} cam;

static struct cam_stats cam_st;         /* not on the thread's 16 KB stack */

static bool
cam_wait(vm_offset_t a, uint32_t mask, uint32_t want, uint32_t us)
{
	for (uint32_t t = 0; t <= us; t += 10) {
		if ((rd(a) & mask) == want) {
			return true;
		}
		wait_us(10);
	}
	return (rd(a) & mask) == want;
}

/* a store that is named in the log: the value before, the value written, the read-back */
static void
cwl(const char *name, vm_offset_t base, uint32_t off, uint32_t v)
{
	uint32_t was = rd(base + off);

	wr(base + off, v);
	cam.writes++;
	if (!cam.quiet) {
		say("w %s +%#x: %#x > %#x = %#x\n", name, off, was, v, rd(base + off));
	}
}

/* a store that is only counted (the PHY's list, the CSID's and the write master's per-frame registers) */
static inline void
cw(vm_offset_t base, uint32_t off, uint32_t v)
{
	wr(base + off, v);
	cam.writes++;
}

static void
cam_step(uint32_t n, const char *what)
{
	say("step %u: %s\n", n, what);
}

static bool
cam_stop_at(uint32_t n)
{
	if (cam.stop != 0 && cam.stop <= n) {
		say("icecam_stop=%u: stopping after step %u\n", cam.stop, n);
		return true;
	}
	return false;
}

/* ---- the clock controller ---------------------------------------------------------------------------------------- */

static bool
gdsc_on(const char *name, uint32_t off, uint32_t *found)
{
	*found = rd(cam.cc + off);
	if ((*found & GDSC_WAITS_MASK) != GDSC_WAITS || (*found & 6)) {
		cwl(name, cam.cc, off, (*found & ~(GDSC_WAITS_MASK | 6u)) | GDSC_WAITS);   /* gdsc_init: the waits, no hardware control */
	}
	cwl(name, cam.cc, off, rd(cam.cc + off) & ~GDSC_COLLAPSE);
	if (!cam_wait(cam.cc + off + 4, GDSC_CFG_UP, GDSC_CFG_UP, 2000)) {
		say("%s does not come up: %#x cfg %#x\n", name, rd(cam.cc + off), rd(cam.cc + off + 4));
		return false;
	}
	wait_us(1);
	cwl(name, cam.cc, off, rd(cam.cc + off) | GDSC_RETAIN);
	say("%s on: %#x cfg %#x\n", name, rd(cam.cc + off), rd(cam.cc + off + 4));
	return true;
}

static void
gdsc_off(const char *name, uint32_t off, uint32_t found)
{
	cwl(name, cam.cc, off, rd(cam.cc + off) | GDSC_COLLAPSE);
	if (!cam_wait(cam.cc + off + 4, GDSC_CFG_DOWN, GDSC_CFG_DOWN, 2000)) {
		say("%s does not go down: %#x cfg %#x\n", name, rd(cam.cc + off), rd(cam.cc + off + 4));
	}
	if ((rd(cam.cc + off) & (GDSC_WAITS_MASK | GDSC_RETAIN | 6u)) != (found & (GDSC_WAITS_MASK | GDSC_RETAIN | 6u))) {
		cwl(name, cam.cc, off, (rd(cam.cc + off) & ~(GDSC_WAITS_MASK | GDSC_RETAIN | 6u)) |
		    (found & (GDSC_WAITS_MASK | GDSC_RETAIN | 6u)));
	}
}

/* clk_lucid_evo_pll_configure + alpha_pll_lucid_evo_enable, as iceland_gpu.c's pll0_on for the same PLL type */
static bool
cam_pll_on(unsigned which, const char *name, uint32_t base, uint32_t l, uint32_t alpha, uint32_t user)
{
	static const uint32_t regs[7] = { P_MODE, P_OPMODE, P_L, P_ALPHA, P_USER, P_USER_U, P_CONFIG };
	vm_offset_t p = cam.cc + base;

	for (unsigned i = 0; i < 7; i++) {
		cam.f_pll[which][i] = rd(p + regs[i]);
	}
	say("%s as found: mode %#x opmode %#x L %#x alpha %#x user %#x / %#x config %#x\n", name, cam.f_pll[which][0],
	    cam.f_pll[which][1], cam.f_pll[which][2], cam.f_pll[which][3], cam.f_pll[which][4], cam.f_pll[which][5],
	    cam.f_pll[which][6]);
	if (rd(p + P_USER) & P_VOTE_RUN) {
		say("%s is in FSM vote mode: not ours to drive\n", name);
		return false;
	}
	if ((rd(p + P_OPMODE) & 1) && (rd(p + P_MODE) & P_OUTCTRL)) {
		if ((rd(p + P_L) & 0xffff) != l) {
			say("%s runs at L %#x, not %#x: REFUSED\n", name, rd(p + P_L), l);
			return false;
		}
		say("%s runs already: used as it is\n", name);
		return true;
	}
	cam.pll_ours[which] = true;
	if (cam.pllreset && (rd(p + P_MODE) & P_RESET_N)) {
		/*
		 * S18-CAM (opp PR 265's fix, method only): cam_pll_off leaves the PLL in standby with RESET_N set, so a second
		 * stream wrote L / alpha / config into a PLL that was not in reset (opp measured +4.9 % frame rate after a
		 * restart on the same sequence). From reset is the path the first start takes (as found: RESET_N clear): outputs
		 * off, then reset, then the configuration. icecam_pllreset=0 = the old order.
		 */
		say("%s was left out of reset (mode %#x): back into reset before the configuration\n", name, rd(p + P_MODE));
		cwl(name, cam.cc, base + P_MODE, rd(p + P_MODE) & ~(P_OUTCTRL | P_RESET_N));
		wait_us(10);
	}
	cwl(name, cam.cc, base + P_L, l | 0x48u << 16);
	cwl(name, cam.cc, base + P_ALPHA, alpha);
	cwl(name, cam.cc, base + P_CONFIG, 0x25c400e7);
	cwl(name, cam.cc, base + P_CONFIG + 4, 0x0a8062e0);
	cwl(name, cam.cc, base + P_CONFIG + 8, 0xf51dea20);
	cwl(name, cam.cc, base + P_USER, user);
	cwl(name, cam.cc, base + P_USER_U, 2);
	cwl(name, cam.cc, base + P_MODE, rd(p + P_MODE) & ~P_OUTCTRL);
	cwl(name, cam.cc, base + P_OPMODE, 0);
	cwl(name, cam.cc, base + P_MODE, rd(p + P_MODE) | P_RESET_N);
	cwl(name, cam.cc, base + P_OPMODE, 1);
	if (!cam_wait(p + P_MODE, P_LOCK, P_LOCK, 1500)) {
		say("%s does not lock (mode %#x)\n", name, rd(p + P_MODE));
		return false;
	}
	cwl(name, cam.cc, base + P_USER, rd(p + P_USER) | 7);
	cwl(name, cam.cc, base + P_MODE, rd(p + P_MODE) | P_OUTCTRL);
	say("%s locked: mode %#x L %#x alpha %#x user %#x\n", name, rd(p + P_MODE), rd(p + P_L), rd(p + P_ALPHA),
	    rd(p + P_USER));
	return true;
}

/* outputs off, standby; the configuration stays, as Linux's probe leaves it */
static void
cam_pll_off(unsigned which, const char *name, uint32_t base)
{
	vm_offset_t p = cam.cc + base;

	if (!cam.pll_ours[which]) {
		return;
	}
	cwl(name, cam.cc, base + P_MODE, rd(p + P_MODE) & ~P_OUTCTRL);
	cwl(name, cam.cc, base + P_USER, rd(p + P_USER) & ~7u);
	cwl(name, cam.cc, base + P_OPMODE, 0);
	cam.pll_ours[which] = false;
}

/* clk_rcg2_shared: the root forced on, the new source and divider, the update, the force taken off */
static bool
cam_rcg_set(const char *name, uint32_t cmd, uint32_t cfg)
{
	vm_offset_t c = cam.cc + cmd;
	bool ok;

	wr(c, rd(c) | 2);
	cam.writes++;
	if (!cam_wait(c, 1u << 31, 0, 500)) {
		say("%s: the root does not turn on (cmd %#x)\n", name, rd(c));
		wr(c, rd(c) & ~2u);
		return false;
	}
	wr(c + 4, cfg);
	wr(c, rd(c) | 1);
	cam.writes += 2;
	ok = cam_wait(c, 1, 0, 500);
	wr(c, rd(c) & ~2u);
	cam.writes++;
	say("rcg %s: cfg %#x %s (cmd %#x cfg %#x)\n", name, cfg, ok ? "set" : "NOT TAKEN", rd(c), rd(c + 4));
	return ok;
}

static bool
cam_branches(bool on)
{
	bool ok = true;

	if (on) {
		for (unsigned i = 0; i < CAM_BRANCHES && ok; i++) {
			vm_offset_t b = cam.cc + cam_branch[i].off;

			cam.f_branch[i] = rd(b);
			wr(b, cam.f_branch[i] | 1);
			cam.writes++;
			if (!cam_wait(b, 1u << 31, 0, 500)) {
				say("branch %s: CLK_OFF stays (%#x)%s\n", cam_branch[i].name, rd(b),
				    cam_branch[i].wait ? ": stop" : ": not waited on, as Linux");
				ok = !cam_branch[i].wait;
			}
		}
		say("branches: %s\n", ok ? "all on" : "NOT all on");
		return ok;
	}
	for (int i = (int)CAM_BRANCHES - 1; i >= 0; i--) {
		vm_offset_t b = cam.cc + cam_branch[i].off;

		wr(b, (rd(b) & ~1u) | (cam.f_branch[i] & 1));
		cam.writes++;
	}
	say("branches: back as found\n");
	return true;
}

/* ---- the SMMU window (IcelandWifiPci.cpp's smmu_on / smmu_off, for stream 0x1c00) -------------------------------- */

#define CBAR_OURS               (1u << 16 | 3u << 8 | 0xfu << 12)

static void
cam_clean(vm_offset_t va, vm_size_t size)
{
	for (vm_offset_t l = va & ~63ul; l < va + size; l += 64) {
		__asm__ volatile ("dc civac, %0" : : "r" (l) : "memory");
	}
	__asm__ volatile ("dsb sy" ::: "memory");
}

/*
 * kit2-cam: the camera's slots, picked at every start. Since kit1 the QcomIris video driver (~103 s) and since FIX-682 the
 * ADSP's C2 / FastRPC domains pick theirs at run time; on the installed layout (runs/fix682 REPORT: video SMR 9-12 + bank
 * 7, FastRPC SMR 14/15 + bank 8, C2 SMR 16/17 + bank 10) the camera's fixed SMR 14 + bank 10 are both taken, and the
 * checks below refused every start. The rule is sheng's (UniXNU Sm8550AppsSmmu.c sm8550_apps_smmu_pick, BSD-2-Clause-
 * Patent; written fresh here; sheng itself has no camera, BootWatchdogPolicy.c:40-65 disables cameracaptured): an
 * invalid SMR for the stream; the first bank >= 1 that no valid SMR routes, with SCTLR.M 0 and no FSR fault bits
 * 0xc00001fe (CBAR 0, or the CBAR_OURS a camera or C2 teardown leaves, as iceland_adsp.c accepts); an ASID no
 * live bank's TTBR0 holds. Today's SMR 14 / bank 10 are kept whenever they are free, so an idle layout gets the slots of
 * w4..kit2. A word (icecam_smr / icecam_cb) fixes its slot: no search. Reads only.
 * CAMFIX (27 Nov): the reads are those iceland_adsp.c's survey and adsp_smmu_pick already make on the same
 * window (ml_io_map(0x15000000, 1 MB), the DT's apps_smmu reg: linux a2e1ea44d3c3 kaanapali.dtsi:7265-7267): SMR / S2CR
 * (GR0 + 0x800 / 0xc00), CBAR (GR1), a bank's SCTLR, FSR and TTBR0's upper word; TTBR1 is no longer read. The ASID is
 * the ADSP's rule (C2_ASID / FRPC_ASID: the bank, Linux's cfg->asid = cfg->cbndx), so the camera never tags its TLB
 * entries with the ASID an ADSP domain on the next bank takes (the old bank + 1, 11, is frpc's ASID on bank 11); a live
 * bank already using it gives sheng's first free 1..255. The accessors are one ldr / str each (IcelandCameraHw.c).
 */
static bool
cam_bank_free(uint32_t nsmr, uint32_t page, uint32_t numpage, uint32_t b)
{
	vm_offset_t cb = cam.smmu + (vm_offset_t)(numpage + b) * page;
	uint32_t cbar;

	if (b == 0 || (uint64_t)(numpage + b + 1) * page > 0x100000) {
		return false;
	}
	cbar = rd(cam.smmu + page + 4 * b);
	for (uint32_t i = 0; i < nsmr && i < 128; i++) {
		uint32_t s2cr = rd(cam.smmu + 0xc00 + 4 * i);

		if ((rd(cam.smmu + 0x800 + 4 * i) >> 31) && ((s2cr >> 16) & 3) == 0 && (s2cr & 0xff) == b) {
			return false;
		}
	}
	return !(rd(cb) & 1) && (cbar == 0 || cbar == CBAR_OURS) && !(rd(cb + 0x58) & 0xc00001feu);
}

/* true when a live bank (SCTLR.M set, or routed by a valid SMR) other than `self` tags its TLB entries with `asid`
 * (TTBR0's ASID field, as the ADSP survey reads it; the camera's, C2's and FastRPC's banks set TCR.EPD1: TTBR0 only) */
static bool
cam_asid_taken(uint32_t nsmr, uint32_t ncb, uint32_t page, uint32_t numpage, uint32_t self, uint32_t asid)
{
	for (uint32_t b = 0; b < ncb && (uint64_t)(numpage + b + 1) * page <= 0x100000; b++) {
		vm_offset_t cb = cam.smmu + (vm_offset_t)(numpage + b) * page;
		bool live = (rd(cb) & 1) != 0;

		if (b == self) {
			continue;
		}
		for (uint32_t i = 0; i < nsmr && i < 128 && !live; i++) {
			uint32_t s2cr = rd(cam.smmu + 0xc00 + 4 * i);

			live = (rd(cam.smmu + 0x800 + 4 * i) >> 31) && ((s2cr >> 16) & 3) == 0 && (s2cr & 0xff) == b;
		}
		if (live && (rd(cb + 0x24) >> 16) == asid) {
			return true;
		}
	}
	return false;
}

/* cam.smr / cam.bank hold the defaults or the words' values; false: nothing free (nothing written) */
static bool
cam_smmu_pick(uint32_t nsmr, uint32_t ncb, uint32_t page, uint32_t numpage)
{
	uint32_t lim = MIN(nsmr, 128u), i, b, a;
	const char *how_s = cam.smr_fixed ? "icecam_smr" : "default", *how_b = cam.bank_fixed ? "icecam_cb" : "default";

	if (!cam.smr_fixed && (cam.smr >= lim || (rd(cam.smmu + 0x800 + 4 * cam.smr) >> 31))) {
		for (i = 0; i < lim && (rd(cam.smmu + 0x800 + 4 * i) >> 31); i++) {
		}
		if (i >= lim) {
			say("smmu: slots: no invalid SMR (%u SMRs): nothing written\n", nsmr);
			return false;
		}
		cam.smr = i;
		how_s = "first free, 14 taken";
	}
	if (!cam.bank_fixed && (cam.bank >= ncb || !cam_bank_free(nsmr, page, numpage, cam.bank))) {
		for (b = 1; b < ncb && !cam_bank_free(nsmr, page, numpage, b); b++) {
		}
		if (b >= ncb) {
			say("smmu: slots: no free bank (%u banks): nothing written\n", ncb);
			return false;
		}
		cam.bank = b;
		how_b = "first free, 10 taken";
	}
	/* the ASID: the bank (the ADSP's C2_ASID / FRPC_ASID rule) when no live bank uses it, else sheng's first free 1..255 */
	a = cam.bank;
	if (a == 0 || a > 255 || cam_asid_taken(nsmr, ncb, page, numpage, cam.bank, a)) {
		for (a = 1; a < 256 && cam_asid_taken(nsmr, ncb, page, numpage, cam.bank, a); a++) {
		}
		if (a >= 256) {
			say("smmu: slots: no free ASID: nothing written\n");
			return false;
		}
	}
	cam.asid = a;
	say("smmu: slots: SMR %u (%s), bank %u (%s), ASID %u\n", cam.smr, how_s, cam.bank, how_b, cam.asid);
	return true;
}

static void cam_smmu_off(void);

static bool
cam_smmu_on(void)
{
	uint32_t id0, id1, nsmr, ncb, page, numpage, cbar, sctlr;
	uint64_t l3_pa[CAM_L3_MAX], tpa;
	const uint32_t total = cam.nbufs * CAM_BUF_BYTES, n3 = (total + 0x1fffff) >> 21;

	/* the mapping (all 1 MB: global spaces and every bank's page) and the tables' memory are made once and kept: the
	 * service comes through here at every start, and the bank may differ from one start to the next */
	if (cam.smmu == 0) {
		cam.smmu = ml_io_map(SMMU_PHYS, 0x100000);
	}
	if (cam.smmu == 0) {
		say("smmu REFUSED: the apps SMMU %#lx was not mapped: the camera does not start\n", SMMU_PHYS);
		return false;
	}
	cam.gr0 = cam.smmu;
	id0 = rd(cam.gr0 + 0x20);
	id1 = rd(cam.gr0 + 0x24);
	nsmr = id0 & 0xff;
	ncb = id1 & 0xff;
	page = (id1 & (1u << 31)) ? 0x10000 : 0x1000;
	numpage = 1u << (((id1 >> 28) & 7) + 1);
	/* CAMFIX: the window's address first, so a fault address (far) names its register: SMR n = this + 0x800 + 4n */
	say("smmu: apps SMMU %#lx (1 MB, as the ADSP's) at %#lx; ID0 %#x ID1 %#x: %u SMRs, %u banks, %u KB pages\n",
	    SMMU_PHYS, (unsigned long)cam.smmu, id0, id1, nsmr, ncb, page >> 10);
	if (id0 == 0xffffffffu || nsmr == 0 || ncb == 0) {
		say("smmu REFUSED: ID0 / ID1 unreadable: nothing written, the camera does not start\n");
		return false;
	}
	if (!cam_smmu_pick(nsmr, ncb, page, numpage)) {
		say("smmu REFUSED: no usable slot (icecam_smr / icecam_cb fix one): nothing written, the camera does not start\n");
		return false;
	}
	if (cam.smr >= nsmr || cam.bank >= ncb || (uint64_t)(numpage + cam.bank + 1) * page > 0x100000) {
		say("smmu REFUSED: %u SMRs, %u banks (ID0 %#x)\n", nsmr, ncb, id0);
		return false;
	}
	cam.gr1 = cam.smmu + page;
	cam.cb = cam.smmu + (vm_offset_t)(numpage + cam.bank) * page;
	cam.f_smr = rd(cam.gr0 + 0x800 + 4 * cam.smr);
	cam.f_s2cr = rd(cam.gr0 + 0xc00 + 4 * cam.smr);
	cbar = rd(cam.gr1 + 4 * cam.bank);
	sctlr = rd(cam.cb);
	say("smmu as found: sCR0 %#x; SMR%u %#x S2CR %#x; bank %u CBAR %#x SCTLR %#x (%u SMRs, %u banks)\n", rd(cam.gr0),
	    cam.smr, cam.f_smr, cam.f_s2cr, cam.bank, cbar, sctlr, nsmr, ncb);
	if ((cam.f_smr >> 31) || (sctlr & 1) || (cbar != 0 && cbar != CBAR_OURS)) {
		say("smmu REFUSED: SMR %u or bank %u is not free\n", cam.smr, cam.bank);
		return false;
	}
	for (uint32_t i = 0; i < nsmr; i++) {
		uint32_t smr = rd(cam.gr0 + 0x800 + 4 * i), s2cr = rd(cam.gr0 + 0xc00 + 4 * i);

		if (!(smr >> 31)) {
			continue;
		}
		if (((CAM_SID ^ smr) & ~(smr >> 16) & 0x7fff) == 0 || (((s2cr >> 16) & 3) == 0 && (s2cr & 0xff) == cam.bank)) {
			say("smmu REFUSED: SMR %u (%#x, S2CR %#x) has the camera's stream or bank %u\n", i, smr, s2cr, cam.bank);
			return false;
		}
	}
	/* level 1, level 2 and n3 level-3 tables, 4 KB each, whatever the kernel's page size */
	if (n3 > CAM_L3_MAX || (cam.tables == 0 && kmem_alloc(kernel_map, &cam.tables, CAM_TBL_BYTES, KMA_KOBJECT | KMA_ZERO |
	    KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS)) {
		say("smmu REFUSED: no memory for the tables\n");
		cam.tables = 0;
		return false;
	}
	bzero((void *)cam.tables, CAM_TBL_BYTES);
	/* the level-3 tables are filled as one array through their mapping; each is named by its own physical address */
	for (uint32_t k = 0; k < n3; k++) {
		l3_pa[k] = kvtophys(cam.tables + (2 + k) * 0x1000);
	}
	cam_tables((uint64_t *)cam.tables, (uint64_t *)(cam.tables + 0x1000), (uint64_t *)(cam.tables + 0x2000),
	    kvtophys(cam.tables + 0x1000), l3_pa, n3, cam.buf_pa, total);
	cam_clean(cam.tables, CAM_TBL_BYTES);
	tpa = kvtophys(cam.tables);
	say("smmu: window %#x + %#x -> %#llx, tables %#llx, SMR %u -> bank %u, ASID %u\n", CAM_IOVA, total, cam.buf_pa, tpa,
	    cam.smr, cam.bank, cam.asid);
	cam.did |= D_SMMU;
	cwl("CBA2R", cam.gr1, 0x800 + 4 * cam.bank, 1);
	cwl("CBAR", cam.gr1, 4 * cam.bank, CBAR_OURS);
	cwl("TCR2", cam.cb, 0x10, 2u | 7u << 15);
	cwl("TTBR0lo", cam.cb, 0x20, (uint32_t)tpa);
	cwl("TTBR0hi", cam.cb, 0x24, (uint32_t)(tpa >> 32) | cam.asid << 16);
	cwl("TCR", cam.cb, 0x30, 1u << 23 | 3u << 12 | 1u << 10 | 1u << 8 | 32u);
	cwl("MAIR0", cam.cb, 0x38, 0x44u | 0xffu << 8 | 0x04u << 16 | 0xf4u << 24);
	cwl("MAIR1", cam.cb, 0x3c, 0);
	cwl("TLBIASID", cam.cb, 0x610, cam.asid);
	cwl("TLBSYNC", cam.cb, 0x7f0, 0);
	(void)cam_wait(cam.cb + 0x7f4, 1, 0, 10000);
	cwl("FSR", cam.cb, 0x58, rd(cam.cb + 0x58));
	/* M, TRE, AFE, CFRE, S1_ASIDPNE: IcelandWifiPci.cpp's word (no fault interrupt: nothing handles it) */
	cwl("SCTLR", cam.cb, 0x0, 1u << 5 | 1u << 2 | 1u << 1 | 1u << 0 | 1u << 12);
	/* SMR-READBACK (always on): the hypervisor vets SMR writes against the device tree's iommus (u0er / unixnu-
	 * xiaomi17u 0501:5015: an unlisted SID reads back 0): read back; else put back and the next invalid SMR (icecam_smr
	 * fixed: none), then a clean refusal (the bank off as cam_smmu_off does) */
	for (uint32_t tries = 0;; tries++) {
		uint32_t got, next;

		cwl("S2CR", cam.gr0, 0xc00 + 4 * cam.smr, cam.bank);
		cwl("SMR", cam.gr0, 0x800 + 4 * cam.smr, 1u << 31 | CAM_SID);
		if ((got = rd(cam.gr0 + 0x800 + 4 * cam.smr)) == (1u << 31 | CAM_SID)) {
			break;
		}
		say("smmu: SMR %u read back %#x, written %#x: not taken (the hypervisor vets SMRs): put back\n", cam.smr, got,
		    1u << 31 | CAM_SID);
		cwl("SMR", cam.gr0, 0x800 + 4 * cam.smr, cam.f_smr);
		cwl("S2CR", cam.gr0, 0xc00 + 4 * cam.smr, cam.f_s2cr);
		for (next = cam.smr + 1; next < MIN(nsmr, 128u) && (rd(cam.gr0 + 0x800 + 4 * next) >> 31); next++) {
		}
		if (cam.smr_fixed || tries >= 7 || next >= MIN(nsmr, 128u)) {
			say("smmu REFUSED: no SMR took the camera's stream (%u tried)\n", tries + 1);
			cam_smmu_off();
			return false;
		}
		cam.smr = next;
		cam.f_smr = rd(cam.gr0 + 0x800 + 4 * cam.smr);
		cam.f_s2cr = rd(cam.gr0 + 0xc00 + 4 * cam.smr);
		say("smmu: the next invalid SMR: %u\n", cam.smr);
	}
	return true;
}

static bool
cam_smmu_fault(const char *when)
{
	uint32_t fsr;

	if (cam.cb == 0 || !(cam.did & D_SMMU)) {
		return false;
	}
	fsr = rd(cam.cb + 0x58);
	if ((fsr & ~0x600u) == 0) {             /* bits 10:9 are the format, not a fault */
		return false;
	}
	say("smmu FAULT (%s): FSR %#x FAR %#x_%08x FSYNR0 %#x\n", when, fsr, rd(cam.cb + 0x64), rd(cam.cb + 0x60),
	    rd(cam.cb + 0x68));
	return true;
}

/* the stream invalid first (as found), the bank off; CBAR / CBA2R stay (the hypervisor refuses a stage-2 type back) */
static void
cam_smmu_off(void)
{
	cwl("SMR", cam.gr0, 0x800 + 4 * cam.smr, cam.f_smr);
	cwl("S2CR", cam.gr0, 0xc00 + 4 * cam.smr, cam.f_s2cr);
	cwl("SCTLR", cam.cb, 0x0, 0);
	cwl("TLBIASID", cam.cb, 0x610, cam.asid);
	cwl("TLBSYNC", cam.cb, 0x7f0, 0);
	(void)cam_wait(cam.cb + 0x7f4, 1, 0, 10000);
	cwl("FSR", cam.cb, 0x58, rd(cam.cb + 0x58));
	cwl("TTBR0lo", cam.cb, 0x20, 0);
	cwl("TTBR0hi", cam.cb, 0x24, 0);
	cwl("TCR", cam.cb, 0x30, 0);
	cwl("TCR2", cam.cb, 0x10, 0);
	cwl("MAIR0", cam.cb, 0x38, 0);
}

/* ---- the sensor on the bus ------------------------------------------------------------------------------------------ */

static bool
cam_write8(uint8_t addr, uint16_t reg, uint8_t val)
{
	bool ok;

	if (!level(PIN_SDA) || !level(PIN_SCL)) {
		return false;
	}
	i2c_start();
	ok = i2c_out((uint8_t)(addr << 1)) && i2c_out((uint8_t)(reg >> 8)) && i2c_out((uint8_t)reg) && i2c_out(val);
	i2c_stop();
	return ok;
}

static bool
cam_read8(uint8_t addr, uint16_t reg, uint8_t *val)
{
	uint16_t v = 0;

	/* two bytes from `reg`: the first is the register's */
	if (read16(addr, reg, &v) != 0) {
		return false;
	}
	*val = (uint8_t)(v >> 8);
	return true;
}

/* sensor_run()'s power-up, for a sensor that stays on */
static bool
cam_sensor_up(const struct sensor *s)
{
	struct pad *m = s->mclk;
	uint16_t id = 0;
	int r = 4;
	bool ok;

	say("%s: power up\n", s->name);
	cam.did |= D_SENSOR;
	ok = reset_drive(&reset_front, false) && reset_drive(&reset_rear, false);
	if (ok) {
		ok = rail_on(&vio);
		wait_us(1000);
	}
	if (ok) {
		ok = rail_on(&vdig);
		wait_us(1000);
	}
	if (ok) {
		ok = rail_on(&vana);
		wait_us(1000);
	}
	if (ok) {
		bus_look("with the rails on");
		ok = reset_drive(s->reset, true);
		wait_us(5000);
	}
	if (ok) {
		m->source_set = true;
		ok = sp_write(&m->p, GPIO_OUT_SOURCE_CTL, (m->source & 0x80) | GPIO_FUNC2);
		if (ok && (m->mode & 3) == 0) {
			m->mode_set = true;
			ok = sp_write(&m->p, GPIO_MODE_CTL, 2);
		}
		if (ok && !(m->en & 0x80)) {
			m->en_set = true;
			ok = sp_write(&m->p, GPIO_EN_CTL, 0x80);
		}
	}
	if (ok) {
		mclk_voted = true;
		stores++;
		ok = iceland_rpmh_vote(MCLK_RES, -1, 0, true) == 0;
		wait_us(6000);
	}
	for (int t = 0; ok && t < 3; t++) {
		r = read16(s->addr, REG_CHIP_ID, &id);
		if (r == 0) {
			break;
		}
		wait_us(20000);
	}
	if (!ok || r != 0 || id != s->id) {
		say("%s: %s (chip id %#x, bus result %d)\n", s->name, ok ? "does not answer as expected" : "a power-up step failed",
		    id, r);
		return false;
	}
	say("%s: chip id 0x%04x at 0x%02x: OK\n", s->name, id, s->addr);
	return true;
}

static bool
cam_sensor_down(const struct sensor *s)
{
	struct pad *m = s->mclk;
	bool ok;

	say("%s: power down\n", s->name);
	if (mclk_voted) {
		stores++;
		if (iceland_rpmh_vote(MCLK_RES, -1, 0, false) == 0) {
			mclk_voted = false;
		}
		wait_us(4000);
	}
	ok = reset_drive(s->reset, false);
	ok &= pad_back(m);
	wait_us(1000);
	rail_off(&vana);
	wait_us(1000);
	rail_off(&vdig);
	wait_us(1000);
	rail_off(&vio);
	ok &= pad_back(&reset_front);
	ok &= pad_back(&reset_rear);
	ok = ok && !mclk_voted && !vio.voted && !vdig.voted && !vana.voted;
	say("%s: power down %s\n", s->name, ok ? "complete" : "NOT complete");
	return ok;
}

static bool
cam_gain_write(const struct sensor *s, uint32_t gain)
{
	uint8_t ladder, fine;

	cam_gain_regs(gain, &ladder, &fine);
	return cam_write8(s->addr, 0x3e08, ladder) && cam_write8(s->addr, 0x3e07, fine);
}

/* kit2-cam: the exposure while streaming, the three bytes cam_sensor_setup writes (half lines in [19:4]: lines << 5) */
static bool
cam_exp_write(const struct sensor *s, uint32_t lines)
{
	uint32_t e = lines << 5;

	return cam_write8(s->addr, 0x3e00, (uint8_t)(e >> 16)) && cam_write8(s->addr, 0x3e01, (uint8_t)(e >> 8)) &&
	       cam_write8(s->addr, 0x3e02, (uint8_t)e);
}

/* the mode's list and the controls, as sc_enable_streams; the stream-on is cam_stream_on() */
static bool
cam_sensor_setup(const struct sensor *s)
{
	uint32_t e = cam.exp << 5, bad = 0;
	uint8_t back[3] = { 0, 0, 0 };

	if (!cam_write8(s->addr, 0x0103, 0x01)) {
		say("%s: the soft reset was not acknowledged\n", s->name);
		return false;
	}
	wait_us(250);
	for (uint32_t i = 0; i < iceland_cam_front_tbl_n; i++) {
		if (!cam_write8(s->addr, iceland_cam_front_tbl[i].reg, iceland_cam_front_tbl[i].val)) {
			bad++;
		}
	}
	bad += !cam_write8(s->addr, 0x3e00, (uint8_t)(e >> 16));
	bad += !cam_write8(s->addr, 0x3e01, (uint8_t)(e >> 8));
	bad += !cam_write8(s->addr, 0x3e02, (uint8_t)e);
	bad += !cam_write8(s->addr, 0x320e, (uint8_t)(CAM_VTS >> 8));
	bad += !cam_write8(s->addr, 0x320f, (uint8_t)CAM_VTS);
	bad += !cam_gain_write(s, cam.gain);
	(void)cam_read8(s->addr, 0x3e01, &back[0]);
	(void)cam_read8(s->addr, 0x320e, &back[1]);
	(void)cam_read8(s->addr, 0x3e08, &back[2]);
	/*
	 * CHK C1, read only: 0x3e09 beside 0x3e08. UniXNU-caihong 9977d5de package/PadCamera.cpp:1361-1363,1380 (BSD-2-Clause-
	 * Patent): its SmartSens rear SC1320CS takes the coarse gain at 0x3e09 and the front SC820CS at 0x3e08 (ours writes 0x3e08):
	 * the line shows which of the two follows our write on this sensor.
	 */
	uint8_t g9 = 0;
	(void)cam_read8(s->addr, 0x3e09, &g9);
	say("%s: %u list writes + 7 controls, %u not acknowledged; exposure %u lines, gain %u/128; read back 0x3e01 %02x "
	    "(%02x) 0x320e %02x (%02x) 0x3e08 %02x 0x3e09 %02x\n", s->name, iceland_cam_front_tbl_n, bad, cam.exp, cam.gain,
	    back[0], (uint8_t)(e >> 8), back[1], (uint8_t)(CAM_VTS >> 8), back[2], g9);
	/* a write that was not acknowledged is said, not fatal: the frames tell what the sensor took */
	return true;
}

/* at boot, while memory is not yet fragmented: the three frame buffers as one physical range (kept for the boot) */
static void
cam_reserve(void)
{
	if (kIcelandQemuVirt != 0 || cam.buf != 0) {
		return;
	}
	if (kmem_alloc_contig(kernel_map, &cam.buf, CAM_BUFS * CAM_BUF_BYTES, PAGE_MASK, 0, 0, KMA_KOBJECT | KMA_DATA,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		cam.buf = 0;
	}
	say("%u MB of frame buffers %s at boot\n", CAM_BUFS * CAM_BUF_BYTES >> 20, cam.buf ? "reserved" : "NOT reserved");
}

/* ---- the CSIPHY, the CSID, the write master --------------------------------------------------------------------------- */

static bool
cam_phy_on(void)
{
	uint32_t settle = cam_settle(CAM_LINK_HZ, CAM_TIMER_HZ), version, before = cam.writes;

	if (settle == 0) {
		return false;
	}
	cam.did |= D_PHY;
	cw(cam.phy, PHY_CTRL(0), 1);                    /* reset */
	delay_for_interval(6, NSEC_PER_MSEC);
	cw(cam.phy, PHY_CTRL(0), 0);
	cw(cam.phy, PHY_CTRL(6), 2);                    /* show the revision in STATUS12..15 */
	version = rd(cam.phy + PHY_STATUS(12)) | rd(cam.phy + PHY_STATUS(13)) << 8 | rd(cam.phy + PHY_STATUS(14)) << 16 |
	    rd(cam.phy + PHY_STATUS(15)) << 24;
	cw(cam.phy, PHY_CTRL(5), 1u << 7 | 0x55);       /* the clock lane and data lanes 0..3 (bits 0 2 4 6) */
	cw(cam.phy, PHY_CTRL(6), 1);
	cw(cam.phy, PHY_CTRL(7), 2);
	cw(cam.phy, PHY_CTRL(0), 0);
	cw(cam.phy, PHY_CTRL(7), 0x7a);                 /* the list's first two entries */
	cw(cam.phy, PHY_CTRL(6), 1);
	for (unsigned l = 0; l < 5; l++) {
		bool clock = phy_lane_base[l] == 0xe00;
		unsigned n = clock ? sizeof(phy_clock_lane) / sizeof(phy_clock_lane[0]) :
		    sizeof(phy_data_lane) / sizeof(phy_data_lane[0]);

		for (unsigned i = 0; i < n; i++) {
			uint16_t reg = clock ? phy_clock_lane[i].reg : phy_data_lane[i].reg;
			uint8_t val = clock ? phy_clock_lane[i].val : phy_data_lane[i].val;
			uint8_t us = clock ? phy_clock_lane[i].wait_us : phy_data_lane[i].wait_us;

			cw(cam.phy, phy_lane_base[l] + reg, reg == 0x08 ? settle : val);
			if (us) {
				wait_us(us);
			}
		}
	}
	for (unsigned n = 11; n <= 21; n++) {
		cw(cam.phy, PHY_CTRL(n), 0);            /* its interrupts masked */
	}
	say("csiphy5: version %#x, settle count %u, %u stores; CTRL5 %#x CTRL6 %#x CTRL7 %#x, lane 0 +0 %#x +8 %#x%s\n", version,
	    settle, cam.writes - before, rd(cam.phy + PHY_CTRL(5)), rd(cam.phy + PHY_CTRL(6)), rd(cam.phy + PHY_CTRL(7)),
	    rd(cam.phy), rd(cam.phy + 8), rd(cam.phy + PHY_CTRL(5)) == 0xd5 && rd(cam.phy + 8) == settle ? "" :
	    " (NOT as written: the stream goes on, the frames tell)");
	return true;
}

static void
cam_phy_off(void)
{
	cw(cam.phy, PHY_CTRL(5), 0);
	cw(cam.phy, PHY_CTRL(6), 0);
	if (cam.phyrst) {
		/* CAM3 icecam_phyrst=1: the PHY held in software reset until the next stream's step 314 (linux 7186fac9) */
		cw(cam.phy, PHY_CTRL(0), 1);
		wait_us(30);
		say("csiphy5: left in reset at the stop (icecam_phyrst=1): CTRL0 %#x\n", rd(cam.phy + PHY_CTRL(0)));
	}
}

static bool
cam_csid_reset(void)
{
	bool done = false;

	cam.did |= D_CSID;
	cw(cam.csid, CSID_TOP_CLEAR, 0x9);              /* reset done, buffer done */
	cw(cam.csid, CSID_TOP_MASK, 0x9);
	cw(cam.csid, CSID_BUF_CLEAR, BUF_DONE_RDI0);
	cw(cam.csid, CSID_BUF_MASK, BUF_DONE_RDI0);
	cw(cam.csid, CSID_IRQ_CMD, 1);
	cw(cam.csid, CSID_RST_CFG, 0x11);
	cw(cam.csid, CSID_RST_CMD, 0x5);
	for (unsigned t = 0; t < 500 && !done; t++) {
		done = rd(cam.csid + CSID_TOP_STATUS) & 1;
		if (!done) {
			delay_for_interval(1, NSEC_PER_MSEC);
		}
	}
	cw(cam.csid, CSID_TOP_CLEAR, 0x1);
	cw(cam.csid, CSID_IRQ_CMD, 1);
	say("csid0: reset %s (top status %#x)\n", done ? "done" : "NOT seen done within 500 ms (the stream goes on, the frames tell)",
	    rd(cam.csid + CSID_TOP_STATUS));
	return true;
}

static inline void
cam_addr(uint32_t buffer)
{
	cw(cam.vfe, VFE_WM + 0x04, (CAM_IOVA + buffer * CAM_BUF_BYTES) >> 8);
}

/* vfe_wm_start, then the first two addresses (vfe_enable_output_v2) */
static void
cam_wm_on(void)
{
	cam.did |= D_WM;
	cw(cam.vfe, VFE_CGC, 0x7ffffff);
	cw(cam.vfe, VFE_TEST_BUS, 0);
	cw(cam.vfe, VFE_WM + 0x08, CAM_BPL16 * CAM_H >> 8);     /* FRAME_INCR */
	cw(cam.vfe, VFE_WM + 0x0c, 0xffff);                     /* IMAGE_CFG_0 */
	cw(cam.vfe, VFE_WM + 0x14, 0xffff);                     /* IMAGE_CFG_2 */
	cw(cam.vfe, VFE_WM + 0x18, 0);                          /* PACKER_CFG */
	cw(cam.vfe, VFE_WM + 0x38, 0);                          /* FRAMEDROP_PERIOD / PATTERN */
	cw(cam.vfe, VFE_WM + 0x3c, 1);
	cw(cam.vfe, VFE_WM + 0x30, 0);                          /* IRQ_SUBSAMPLE_PERIOD / PATTERN */
	cw(cam.vfe, VFE_WM + 0x34, 1);
	cw(cam.vfe, VFE_WM + 0x60, 1);                          /* MMU_PREFETCH_CFG / MAX_OFFSET */
	cw(cam.vfe, VFE_WM + 0x64, 0xffffffff);
	cw(cam.vfe, VFE_WM + 0x00, 1u | 1u << 16);              /* enable, frame mode */
	cam_addr(0);
	cam_addr(1);
	cam.queued = 2;
	say("tfe0 write master 23: cfg %#x addr %#x frame incr %#x\n", rd(cam.vfe + VFE_WM), rd(cam.vfe + VFE_WM + 4),
	    rd(cam.vfe + VFE_WM + 8));
}

/* csid_configure_stream for RDI0: csiphy5, 4 lanes in order, RAW10, payload only, virtual channel 0 */
static void
cam_csid_on(void)
{
	cw(cam.csid, CSID_RX_CFG0, 3u | 0x3210u << 4 | (5u + 1) << 20);
	cw(cam.csid, CSID_RX_CFG1, 1);
	cw(cam.csid, CSID_RDI_CFG0, 1u << 6 | 1u << 8 | 1u << 5 | 0xfu << 12 | 0x2bu << 16);
	cw(cam.csid, CSID_RDI_CFG1, 1u << 15);
	cw(cam.csid, CSID_RDI_PIX_STORE, 4u << 1 | 1);
	cw(cam.csid, CSID_RDI_CTRL, 0);
	cw(cam.csid, CSID_RDI_CFG0, rd(cam.csid + CSID_RDI_CFG0) | 1u << 31);
	/* polled, no interrupt line attached: the receiver's and RDI0's status words are let through to be read */
	cw(cam.csid, CSID_RX_CLEAR, 0xffffffff);
	cw(cam.csid, CSID_RX_MASK, 0xffffffff);
	cw(cam.csid, CSID_RDI_CLEAR, 0xffffffff);
	cw(cam.csid, CSID_RDI_MASK, 0xffffffff);
	cw(cam.csid, CSID_BUF_CLEAR, BUF_DONE_RDI0);
	cw(cam.csid, CSID_BUF_MASK, BUF_DONE_RDI0);
	cw(cam.csid, CSID_TOP_MASK, 0xd);
	cw(cam.csid, CSID_IRQ_CMD, 1);
	for (unsigned k = 0; k < 2; k++) {
		cw(cam.csid, CSID_AUP_CMD, RDI0_BIT);
		cw(cam.csid, CSID_RUP_AUP_CMD, 1);
	}
	cw(cam.csid, CSID_RUP_CMD, RDI0_BIT);
	cw(cam.csid, CSID_RUP_AUP_CMD, 1);
	cw(cam.csid, CSID_RDI_CTRL, 1);
	say("csid0: rx cfg0 %#x, rdi0 cfg0 %#x cfg1 %#x ctrl %#x\n", rd(cam.csid + CSID_RX_CFG0), rd(cam.csid + CSID_RDI_CFG0),
	    rd(cam.csid + CSID_RDI_CFG1), rd(cam.csid + CSID_RDI_CTRL));
}

/* the write master first (nothing more reaches memory), then RDI0 */
static void
cam_csid_off(void)
{
	if (cam.did & D_WM) {
		cw(cam.vfe, VFE_WM + 0x00, 0);
	}
	cw(cam.csid, CSID_RDI_CTRL, 0);
	cw(cam.csid, CSID_RDI_CFG0, rd(cam.csid + CSID_RDI_CFG0) & ~(1u << 31));
	cw(cam.csid, CSID_RUP_CMD, RDI0_BIT);
	cw(cam.csid, CSID_RUP_AUP_CMD, 1);
	cw(cam.csid, CSID_RX_MASK, 0);
	cw(cam.csid, CSID_RDI_MASK, 0);
	cw(cam.csid, CSID_BUF_MASK, 0);
	cw(cam.csid, CSID_TOP_MASK, 0);
	say("stopped: write master cfg %#x, rdi0 cfg0 %#x\n", (cam.did & D_WM) ? rd(cam.vfe + VFE_WM) : 0,
	    rd(cam.csid + CSID_RDI_CFG0));
}

/* ---- the buffers ---------------------------------------------------------------------------------------------------- */

static inline uint8_t *
cam_buffer(uint32_t b)
{
	return (uint8_t *)(cam.buf + (vm_offset_t)b * CAM_BUF_BYTES);
}

/* what the hardware stored is not what the caches hold: the lines dropped before a read (nothing of ours is dirty there) */
static void
cam_fresh(const uint8_t *p, uint32_t n)
{
	cam_clean((vm_offset_t)p, n);
}

/* a buffer's first and last 64 bytes of a frame are the fill again: a whole new frame replaces both */
static void
cam_mark(uint32_t b)
{
	uint8_t *p = cam_buffer(b);

	memset(p, CAM_FILL, 64);
	memset(p + cam.stride * CAM_H - 64, CAM_FILL, 64);
	cam_clean((vm_offset_t)p, 64);
	cam_clean((vm_offset_t)p + cam.stride * CAM_H - 64, 64);
}

static bool
cam_whole(uint32_t b)
{
	const uint8_t *p = cam_buffer(b);

	cam_fresh(p, 64);
	cam_fresh(p + cam.stride * CAM_H - 64, 64);
	return !cam_all_fill(p, 64) && !cam_all_fill(p + cam.stride * CAM_H - 64, 64);
}

/* ---- the stream ------------------------------------------------------------------------------------------------------ */

static uint64_t
cam_ms(uint64_t since)
{
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time() - since, &ns);
	return ns / NSEC_PER_MSEC;
}

/* one look at the CSID's status words (each cleared when seen); true = RDI0's buffer done */
static bool
cam_poll(void)
{
	uint32_t top = rd(cam.csid + CSID_TOP_STATUS), buf = rd(cam.csid + CSID_BUF_STATUS);
	uint32_t rdi = rd(cam.csid + CSID_RDI_STATUS), rx = rd(cam.csid + CSID_RX_STATUS);

	if ((top | buf | rdi | rx) == 0) {
		return false;
	}
	if (top) {
		cw(cam.csid, CSID_TOP_CLEAR, top);
	}
	if (buf) {
		cw(cam.csid, CSID_BUF_CLEAR, buf);
	}
	if (rdi) {
		cw(cam.csid, CSID_RDI_CLEAR, rdi);
	}
	if (rx) {
		cw(cam.csid, CSID_RX_CLEAR, rx);
	}
	cw(cam.csid, CSID_IRQ_CMD, 1);
	cam.sof += (rdi & RDI_SOF) != 0;
	cam.eof += (rdi & RDI_EOF) != 0;
	cam.rup += (rdi & RDI_RUP_DONE) != 0;
	if (cam.rx_bits == 0 && rx != 0 && cam.t_on != 0) {
		say("stream: the first receiver word %#x, %llu ms after stream-on\n", rx, cam_ms(cam.t_on));
	}
	cam.rx_bits |= rx;
	cam.rdi_bits |= rdi;
	return (buf & BUF_DONE_RDI0) != 0;
}

/* the next address at every buffer-done, as vfe_buf_done: the buffers go round, the one two frames back is free to read */
static void
cam_next(void)
{
	cam_addr(cam.queued % CAM_BUFS);
	cam.queued++;
	cw(cam.csid, CSID_AUP_CMD, RDI0_BIT);
	cw(cam.csid, CSID_RUP_AUP_CMD, 1);
}

static void
cam_report(const char *what, uint32_t b)
{
	const uint8_t *p = cam_buffer(b);
	uint32_t extent, white = 0;
	char cells[THUMB_W + 1];

	cam_fresh(p, CAM_BUF_BYTES);
	extent = cam_extent(p, CAM_BUF_BYTES);
	say("%s: buffer %u: %u bytes written (packed %u, padded %u): stride %u%s; guard %s; first bytes %02x %02x %02x %02x %02x "
	    "%02x %02x %02x %02x %02x\n", what, b, extent, CAM_BPL * CAM_H, CAM_BPL16 * CAM_H, cam.stride,
	    extent == CAM_BPL * CAM_H || extent == CAM_BPL16 * CAM_H - (CAM_BPL16 - CAM_BPL) || extent == CAM_BPL16 * CAM_H ?
	    "" : " (NOT a whole frame's extent)", extent <= CAM_BPL16 * CAM_H ? "intact" : "WRITTEN INTO", p[0], p[1], p[2],
	    p[3], p[4], p[5], p[6], p[7], p[8], p[9]);
	cam_measure(p, cam.stride, 2, &cam_st);
	for (unsigned k = 0; k < 4; k++) {
		static const char *const pos[4] = { "B  (0,0)", "Gb (0,1)", "Gr (1,0)", "R  (1,1)" };
		uint32_t mean10 = cam_st.n[k] ? (uint32_t)(cam_st.sum[k] * 10 / cam_st.n[k]) : 0;

		say("stats %s: min %u mean %u.%u max %u; histogram %u %u %u %u %u %u %u %u\n", pos[k], cam_st.min[k], mean10 / 10,
		    mean10 % 10, cam_st.max[k], cam_st.hist[k][0], cam_st.hist[k][1], cam_st.hist[k][2], cam_st.hist[k][3],
		    cam_st.hist[k][4], cam_st.hist[k][5], cam_st.hist[k][6], cam_st.hist[k][7]);
	}
	/* the thumbnail's white: the top of the highest bin that holds a hundredth of the green pixels */
	for (int bin = 7; bin >= 0 && white == 0; bin--) {
		if ((uint64_t)(cam_st.hist[1][bin] + cam_st.hist[2][bin]) * 100 >= cam_st.n[1] + cam_st.n[2]) {
			white = ((uint32_t)bin + 1) * 128;
		}
	}
	white = white > CAM_BLACK ? white - CAM_BLACK : 0;
	for (uint32_t ty = 0; ty < THUMB_H; ty++) {
		cam_thumb_row(p, cam.stride, ty, white, cells);
		say("thumb |%s|\n", cells);
	}
}

/* level 3: `want` frames, then the newest whole buffer measured; level 4: `secs` seconds of pictures */
static bool
cam_capture(const struct sensor *s, uint32_t level_arg, uint32_t want, uint32_t secs)
{
	uint64_t t_last = 0, t_sec, t0;
	uint32_t n_sec = 0, torn = 0, pictures = 0, means[3] = { 0, 0, 0 }, green = 0, last_whole = CAM_BUFS;
	uint32_t limit_ms = level_arg >= 4 ? secs * 1000 : 3000;
	bool first = false, stride_known = false;

	/* stale words from before the stream are not frames: read, logged and cleared */
	say("stream: before stream-on: top %#x buf %#x rdi0 %#x rx %#x\n", rd(cam.csid + CSID_TOP_STATUS),
	    rd(cam.csid + CSID_BUF_STATUS), rd(cam.csid + CSID_RDI_STATUS), rd(cam.csid + CSID_RX_STATUS));
	(void)cam_poll();
	cam.sof = cam.eof = cam.rup = cam.rx_bits = cam.rdi_bits = 0;
	cam.did |= D_STREAM;
	if (!cam_write8(s->addr, 0x0100, 0x01)) {
		say("%s: the stream-on was not acknowledged\n", s->name);
		return false;
	}
	cam.t_on = t0 = t_sec = mach_absolute_time();
	say("%s: stream on\n", s->name);
	while (cam_ms(t0) < limit_ms && (level_arg >= 4 || cam.frames < want)) {
		if (!cam_poll()) {
			if (!first && cam_ms(t0) >= 1500) {
				say("stream: no frame within 1.5 s of stream-on\n");
				break;
			}
			wait_us(250);
			continue;
		}
		if (cam_ms(t0) < 1 || (t_last != 0 && cam_ms(t_last) < 1)) {
			cam.stale++;                    /* a sensor frame takes 33 ms */
			continue;
		}
		cam_next();
		if (!first) {
			first = true;
			cam.t_first = mach_absolute_time();
			say("stream: the first buffer done %llu ms after stream-on (sof %u eof %u rup %u)\n", cam_ms(t0), cam.sof,
			    cam.eof, cam.rup);
		}
		t_last = mach_absolute_time();
		cam.frames++;
		n_sec++;
		/* the buffer of this frame: queued three addresses ago (two queued ahead at every moment) */
		last_whole = (cam.queued - 3) % CAM_BUFS;
		if (level_arg >= 4) {
			if (cam_whole(last_whole)) {
				if (!stride_known) {
					/* the first whole frame says whether the lines are padded to 16 bytes (the rest is still the fill) */
					cam_fresh(cam_buffer(last_whole), CAM_BUF_BYTES);
					if (cam_extent(cam_buffer(last_whole), CAM_BUF_BYTES) > CAM_BPL * CAM_H) {
						cam.stride = CAM_BPL16;
					}
					stride_known = true;
					say("stream: the lines are %u bytes apart\n", cam.stride);
				}
				cam_fresh(cam_buffer(last_whole), cam.stride * CAM_H);
				green = cam_debayer(cam_buffer(last_whole), cam.stride, (uint8_t *)cam.out, means);
				pictures++;
				cam_mark(last_whole);
			} else {
				torn++;
			}
			if (cam.frames % 6 == 0 && pictures != 0) {
				uint32_t g = cam_ae(cam.gain, green);

				if (g != cam.gain && cam_gain_write(s, g)) {
					cam.gain = g;
				}
			}
			if (cam_ms(t_sec) >= 1000) {
				say("stream: %u frames in %llu ms; %u pictures, %u not whole; R %u G %u B %u (of 255), green %u, gain "
				    "%u/128; sof %u eof %u\n", n_sec, cam_ms(t_sec), pictures, torn, means[0], means[1], means[2], green,
				    cam.gain, cam.sof, cam.eof);
				n_sec = 0;
				t_sec = mach_absolute_time();
			}
		}
	}
	say("stream: %u frames, %u stale, in %llu ms; sof %u eof %u rup %u; receiver bits %#x, rdi0 bits %#x; phy status "
	    "%#x %#x %#x %#x\n", cam.frames, cam.stale, cam_ms(t0), cam.sof, cam.eof, cam.rup, cam.rx_bits, cam.rdi_bits,
	    rd(cam.phy + PHY_STATUS(0)), rd(cam.phy + PHY_STATUS(1)), rd(cam.phy + PHY_STATUS(2)), rd(cam.phy + PHY_STATUS(3)));
	(void)cam_smmu_fault("after the stream");
	/* stop: the write master and RDI0, the PHY's lanes, the sensor's stream; then what arrived late */
	cam_csid_off();
	cam_phy_off();
	(void)cam_write8(s->addr, 0x0100, 0x00);
	cam.did &= ~(D_STREAM | D_WM | D_CSID | D_PHY);
	delay_for_interval(100, NSEC_PER_MSEC);
	say("stream: after the stop: top %#x buf %#x; write master cfg %#x\n", rd(cam.csid + CSID_TOP_STATUS),
	    rd(cam.csid + CSID_BUF_STATUS), rd(cam.vfe + VFE_WM));
	if (cam.frames == 0) {
		for (uint32_t b = 0; b < CAM_BUFS; b++) {
			cam_fresh(cam_buffer(b), CAM_BUF_BYTES);
			say("no frame: buffer %u holds %u bytes that are not the fill\n", b, cam_extent(cam_buffer(b), CAM_BUF_BYTES));
		}
		return false;
	}
	/* the newest buffer that holds a whole frame: the last one done, else the ones before it */
	for (uint32_t k = 0; k < CAM_BUFS; k++) {
		uint32_t b = (last_whole + CAM_BUFS - k) % CAM_BUFS;

		if (cam_whole(b)) {
			uint32_t extent;

			cam_fresh(cam_buffer(b), CAM_BUF_BYTES);
			extent = cam_extent(cam_buffer(b), CAM_BUF_BYTES);
			if (extent > CAM_BPL * CAM_H) {
				cam.stride = CAM_BPL16;         /* the lines are padded to 16 bytes */
			}
			cam_report(level_arg >= 4 ? "last frame" : "frame", b);
			return true;
		}
	}
	if (level_arg >= 4 && pictures != 0) {
		/* every whole frame was made into a picture and its buffer marked again: nothing raw is left to measure */
		say("pictures: %u of %u frames (%u not whole); the last one's means R %u G %u B %u, gain %u/128\n", pictures,
		    cam.frames, torn, means[0], means[1], means[2], cam.gain);
		return true;
	}
	say("no buffer holds a whole frame (%u buffer-done events)\n", cam.frames);
	return false;
}

/* ---- the whole run --------------------------------------------------------------------------------------------------- */

static void
cam_down(const struct sensor *s)
{
	say("down: what is up %#x\n", cam.did);
	if (cam.did & D_CSID) {
		cam_csid_off();
	}
	if (cam.did & D_PHY) {
		cam_phy_off();
	}
	if (cam.did & D_STREAM) {
		(void)cam_write8(s->addr, 0x0100, 0x00);
	}
	/* the window first, while the camera NoC's clocks and MM1 still run */
	if (cam.did & D_SMMU) {
		(void)cam_smmu_fault("at the end");
		cam_smmu_off();
	}
	if (cam.did & D_SENSOR) {
		if (icecam_last) {
			say("down: the sensor into reset only: %s\n", reset_drive(s->reset, false) ? "done" : "NOT done");
		} else {
			(void)cam_sensor_down(s);
		}
	}
	if (cam.did & D_BRANCH) {
		(void)cam_branches(false);
	}
	if (cam.did & D_TFE) {
		gdsc_off("TFE_0_GDSCR", CC_TFE0_GDSCR, cam.f_tfe);
	}
	if (cam.did & D_RCG) {
		/* the sources back to what they were, before their PLLs stop */
		for (unsigned i = 0; i < CAM_RCGS; i++) {
			if (cam.f_rcg[i][1] != rd(cam.cc + cam_rcg[i].cmd + 4)) {
				(void)cam_rcg_set(cam_rcg[i].name, cam_rcg[i].cmd, cam.f_rcg[i][1]);
			}
		}
	}
	if (cam.did & D_PLL3) {
		cam_pll_off(1, "PLL3", CC_PLL3);
	}
	if (cam.did & D_PLL0) {
		cam_pll_off(0, "PLL0", CC_PLL0);
	}
	if (cam.did & D_TITAN) {
		gdsc_off("TITAN_TOP_GDSCR", CC_TITAN_GDSCR, cam.f_titan);
	}
	if (cam.did & D_CBCR) {
		for (unsigned i = 0; i < 4; i++) {
			if (rd(cam.cc + cam_cbcr[i]) != cam.f_cbcr[i]) {
				cwl("CBCR (as found)", cam.cc, cam_cbcr[i], cam.f_cbcr[i]);
			}
		}
	}
	if (cam.did & D_AXI) {
		cwl("GCC_CAMERA_HF_AXI (as found)", cam.gcc, 0x2014, cam.f_axi);
	}
	if ((cam.did & D_BCM) && !icecam_last) {
		(void)iceland_rpmh_bcm("MM1", false);
	}
	if ((cam.did & D_PHY09) && !icecam_last) {
		rail_off(&phy09);
	}
	/* MMCX / MXC: the votes stay (a release could take the boot display's level with it) */
	say("down: done; %u camera-subsystem stores in all; MMCX / MXC votes left\n", cam.writes);
	cam.did = 0;
}

static bool
cam_up(const struct sensor *s, uint32_t level_arg)
{
	uint32_t mmcx = 320, mxc = 320, v;

	PE_parse_boot_argn("icecam_mmcx", &mmcx, sizeof(mmcx));
	PE_parse_boot_argn("icecam_mxc", &mxc, sizeof(mxc));

	cam_step(301, "the rails MMCX and MXC, the CSIPHY's 0.88 V and 1.2 V, BCM MM1");
	rail_report(&ref, "for the CSIPHY");
	find_apid(&phy09.p);
	find_apid(&phy09.alt);
	rail_report(&phy09, "as found");
	if (!(ref.read && (ref.en & 0x80))) {
		say("L1D (the CSIPHY's 1.2 V) is not on: stop\n");
		return false;
	}
	cam.did |= D_ARC;
	if (iceland_rpmh_arc("mmcx.lvl", mmcx) < 0 || iceland_rpmh_arc("mxc.lvl", mxc) < 0) {
		say("MMCX / MXC not voted: stop\n");
		return false;
	}
	if (!phy09.read) {
		/*
		 * also PCIe0's PHY supply (the board file :1710; IcelandWifiPci.cpp keeps its vote): without a read its state is
		 * not known, so it is voted on at the DT's 880 mV and left on (a withdrawal could take the Wi-Fi's with it)
		 */
		stores += 3;
		say("L3I is not readable here: voted on at 880 mV and left on: %s\n",
		    iceland_rpmh_vote_vme(phy09.res, 880, LDO_MODE_AUTO, 1) == 0 ? "done" : "NOT DONE");
	} else {
		cam.did |= D_PHY09;
		if (!rail_on(&phy09)) {
			return false;
		}
	}
	cam.did |= D_BCM;
	if (iceland_rpmh_bcm("MM1", true) != 0) {
		say("BCM MM1 not voted: stop\n");
		return false;
	}
	if (cam.bcm >= 2) {
		/* CAM3 icecam_bcm=2: the rest of the path to DDR before TITAN_TOP, the same command as MM1's (head of file) */
		int r0 = iceland_rpmh_bcm("MM0", true), r1 = iceland_rpmh_bcm("SH1", true);

		say("icecam_bcm=2: BCM MM0 %d, SH1 %d (0 = voted; kept to the boot's end)\n", r0, r1);
	}
	if (cam_stop_at(301)) {
		return false;
	}

	cam_step(302, "GCC: the camera AHB clock (read), the HF AXI branch on");
	v = rd(cam.gcc + 0x2004);
	if (v >> 31) {
		say("GCC camera AHB is off (%#x): the clock controller cannot be read: stop\n", v);
		return false;
	}
	cam.f_axi = rd(cam.gcc + 0x2014);
	cam.did |= D_AXI;
	cwl("GCC_CAMERA_HF_AXI", cam.gcc, 0x2014, cam.f_axi | 1);
	if (cam_stop_at(302)) {
		return false;
	}

	cam_step(303, "CAMCC: the first read, Linux's always-on branches");
	if (cam.cc == 0) {
		cam.cc = ml_io_map(CAMCC_PHYS, 0x30000);
	}
	if (cam.cc == 0) {
		return false;
	}
	say("camcc as found: PLL0 mode %#x L %#x, PLL3 mode %#x, TITAN_TOP %#x, TFE_0 %#x, cphy_rx cfg %#x, csid cfg %#x\n",
	    rd(cam.cc + CC_PLL0), rd(cam.cc + CC_PLL0 + P_L), rd(cam.cc + CC_PLL3), rd(cam.cc + CC_TITAN_GDSCR),
	    rd(cam.cc + CC_TFE0_GDSCR), rd(cam.cc + 0x21068), rd(cam.cc + 0x212a8));
	if (rd(cam.cc + CC_TITAN_GDSCR) == 0xffffffffu || (rd(cam.cc + CC_TITAN_GDSCR) & GDSC_ON)) {
		say("TITAN_TOP is on already or unreadable: someone else's camera subsystem: REFUSED\n");
		return false;
	}
	cam.did |= D_CBCR;
	for (unsigned i = 0; i < 4; i++) {
		cam.f_cbcr[i] = rd(cam.cc + cam_cbcr[i]);
		if (!(cam.f_cbcr[i] & 1)) {
			cwl("CBCR always-on", cam.cc, cam_cbcr[i], cam.f_cbcr[i] | 1);
		}
	}
	if (cam_stop_at(303)) {
		return false;
	}

	cam_step(304, "TITAN_TOP's power switch");
	cam.did |= D_TITAN;
	if (!gdsc_on("TITAN_TOP_GDSCR", CC_TITAN_GDSCR, &cam.f_titan) || cam_stop_at(304)) {
		return false;
	}

	cam_step(305, "PLL0 (1200 MHz) and PLL3 (720.56 MHz)");
	cam.did |= D_PLL0;
	if (!cam_pll_on(0, "PLL0", CC_PLL0, 0x3e, 0x8000, 0x8408)) {
		return false;
	}
	cam.did |= D_PLL3;
	if (!cam_pll_on(1, "PLL3", CC_PLL3, 0x25, 0x8777, 0x408) || cam_stop_at(305)) {
		return false;
	}

	cam_step(306, "the five clock sources");
	for (unsigned i = 0; i < CAM_RCGS; i++) {
		cam.f_rcg[i][0] = rd(cam.cc + cam_rcg[i].cmd);
		cam.f_rcg[i][1] = rd(cam.cc + cam_rcg[i].cmd + 4);
	}
	cam.did |= D_RCG;
	for (unsigned i = 0; i < CAM_RCGS; i++) {
		if (!cam_rcg_set(cam_rcg[i].name, cam_rcg[i].cmd, cam_rcg[i].cfg)) {
			return false;
		}
	}
	if (cam_stop_at(306)) {
		return false;
	}

	cam_step(307, "TFE 0's power switch");
	cam.did |= D_TFE;
	if (!gdsc_on("TFE_0_GDSCR", CC_TFE0_GDSCR, &cam.f_tfe) || cam_stop_at(307)) {
		return false;
	}

	cam_step(308, "fifteen branches");
	cam.did |= D_BRANCH;
	if (!cam_branches(true) || cam_stop_at(308)) {
		return false;
	}

	cam_step(309, "the blocks' versions (reads)");
	if (cam.csid == 0) {
		cam.csid = ml_io_map(CSID_PHYS, 0x6000);
		cam.vfe = ml_io_map(VFE_PHYS, 0x4000);
		cam.phy = ml_io_map(PHY_PHYS, 0x2000);
	}
	if (cam.csid == 0 || cam.vfe == 0 || cam.phy == 0) {
		return false;
	}
	say("versions: csid0 %#x, tfe0 %#x\n", rd(cam.csid), rd(cam.vfe));
	if (cam_stop_at(309)) {
		return false;
	}

	cam_step(310, "the frame buffers and the SMMU window");
	if (cam.buf == 0 && kmem_alloc_contig(kernel_map, &cam.buf, cam.nbufs * CAM_BUF_BYTES, PAGE_MASK, 0, 0,
	    KMA_KOBJECT | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		say("no contiguous %u MB for the buffers: stop\n", cam.nbufs * CAM_BUF_BYTES >> 20);
		cam.buf = 0;
		return false;
	}
	cam.buf_pa = kvtophys(cam.buf);
	/* every 4 KB step of the range is checked: the service's buffers are IOKit's, not kmem_alloc_contig's */
	for (uint32_t o = 0; o < cam.nbufs * CAM_BUF_BYTES; o += 0x1000) {
		if (kvtophys(cam.buf + o) != cam.buf_pa + o || (cam.buf_pa & 0xfff) != 0) {
			say("the buffers are not one physical range (at +%#x): stop\n", o);
			return false;
		}
	}
	memset((void *)cam.buf, CAM_FILL, cam.nbufs * CAM_BUF_BYTES);
	cam_clean(cam.buf, cam.nbufs * CAM_BUF_BYTES);
	if (level_arg == 4 && cam.out == 0 && kmem_alloc(kernel_map, &cam.out, round_page(OUT_W * OUT_H * 4),
	    KMA_KOBJECT | KMA_ZERO | KMA_DATA, VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		say("no memory for the picture: stop\n");
		cam.out = 0;
		return false;
	}
	if (!cam_smmu_on() || cam_stop_at(310)) {
		return false;
	}

	cam_step(311, "the CSID's reset");
	if (!cam_csid_reset() || cam_stop_at(311)) {
		return false;
	}
	cam_step(312, "TFE 0's write master 23 (RDI0) and its first two addresses");
	cam_wm_on();
	if (cam_stop_at(312)) {
		return false;
	}
	cam_step(313, "the CSID: receiver and RDI0");
	cam_csid_on();
	if (cam_stop_at(313)) {
		return false;
	}
	cam_step(314, "CSIPHY 5");
	if (!cam_phy_on() || cam_stop_at(314)) {
		return false;
	}
	cam_step(315, "the sensor: power, chip id");
	if (!cam_sensor_up(s) || cam_stop_at(315)) {
		return false;
	}
	cam_step(316, "the sensor: its mode's list and controls");
	if (!cam_sensor_setup(s) || cam_stop_at(316)) {
		return false;
	}
	return true;
}

/* a run's (or a service session's) start values: the defaults, then the boot-args */
static void
cam_defaults(uint32_t nbufs)
{
	cam.did = cam.stop = cam.writes = 0;
	cam.pll_ours[0] = cam.pll_ours[1] = false;
	cam.nbufs = nbufs;
	cam.smr = 14;
	cam.bank = 10;
	cam.gain = 512;
	cam.exp = CAM_VTS - 5;
	cam.stride = CAM_BPL;
	cam.frames = cam.stale = 0;
	cam.ae = 2;
	PE_parse_boot_argn("icecam_stop", &cam.stop, sizeof(cam.stop));
	cam.smr_fixed = PE_parse_boot_argn("icecam_smr", &cam.smr, sizeof(cam.smr));
	cam.bank_fixed = PE_parse_boot_argn("icecam_cb", &cam.bank, sizeof(cam.bank));
	PE_parse_boot_argn("icecam_gain", &cam.gain, sizeof(cam.gain));
	PE_parse_boot_argn("icecam_exp", &cam.exp, sizeof(cam.exp));
	PE_parse_boot_argn("icecam_ae", &cam.ae, sizeof(cam.ae));
	cam.bcm = 0;                    /* CAM3: icecam_cam3 (svc.h) bit 0x1 = icecam_bcm=2, 0x2 = icecam_phyrst=1 */
	(void)PE_parse_boot_argn("icecam_cam3", &cam.bcm, sizeof(cam.bcm));
	cam.phyrst = (cam.bcm >> 1) & 1;
	cam.bcm = (cam.bcm & 1) ? 2 : 0;
	PE_parse_boot_argn("icecam_bcm", &cam.bcm, sizeof(cam.bcm));
	PE_parse_boot_argn("icecam_phyrst", &cam.phyrst, sizeof(cam.phyrst));
	cam.asid = cam.bank;           /* the ADSP's rule (cam_smmu_pick confirms it or takes a free one) */
	cam.gain = MIN(MAX(cam.gain, 128u), 8192u);
	cam.exp = MIN(MAX(cam.exp, 1u), CAM_VTS - 5);
	/* S18-CAM: both on by default (the camera is only brought up by icecam=3..5; probe-only icecam=1/2 is untouched) */
	cam.pllreset = 1;
	cam.band = 50;                  /* the owner's mains (Cairo); icecam_band=60 for 60 Hz, 0 = off */
	PE_parse_boot_argn("icecam_pllreset", &cam.pllreset, sizeof(cam.pllreset));
	PE_parse_boot_argn("icecam_band", &cam.band, sizeof(cam.band));
	cam.band_lines = cam_band_lines(cam.band, 3000);
	if (cam.band_lines && cam.exp >= cam.band_lines && cam.exp % cam.band_lines) {
		(void)cam_band_snap(cam.band_lines, &cam.exp, &cam.gain);   /* the start exposure too: 2495 -> 2250 lines at 50 Hz */
	}
}

/* true = a whole frame was measured */
static bool
cam_run(const struct sensor *s, uint32_t level_arg)
{
	uint32_t frames = 4, secs = 20;
	bool got = false;

	cam_defaults(CAM_BUFS);
	PE_parse_boot_argn("icecam_frames", &frames, sizeof(frames));
	PE_parse_boot_argn("icecam_secs", &secs, sizeof(secs));
	frames = MIN(MAX(frames, 1u), 300u);
	secs = MIN(MAX(secs, 1u), 120u);

	say("level %u: %s, %ux%u RAW10, %s\n", level_arg, s->name, CAM_W, CAM_H, level_arg >= 4 ? "a stream of pictures" :
	    "frames into memory");
	if (s != &front) {
		say("only the front camera's stream is in this build: nothing done\n");
		return false;
	}
	if (iceland_cam_front_tbl_n == 0) {
		say("this build holds no register list for the sensor (the private object is not linked): nothing done\n");
		return false;
	}
	if (cam.gcc == 0 && (cam.gcc = ml_io_map(0x00124000UL, 0x4000)) == 0) {
		return false;
	}
	cam_curve_init();
	if (cam_up(s, level_arg)) {
		got = cam_capture(s, level_arg, frames, secs);
	}
	say("level %u (before the power-down): %s; %u frames; what was up %#x\n", level_arg, got ? "FRAME CAPTURED" :
	    "no frame", cam.frames, cam.did);
	cam_down(s);
	return got;
}

#endif /* ICECAM_PURE_ONLY */
