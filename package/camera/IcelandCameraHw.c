/*
 * The OnePlus Pad 4's (iceland, SM8850 "kaanapali") cameras, first step: are the two sensors there. Only with boot-arg
 * icecam=N; without it nothing here touches the hardware. No frame is taken and no sensor register is written.
 *
 * Every value is the Pad's own (linux a2e1ea44d3c3, read by object; facts only):
 *   kaanapali-oneplus-iceland.dts:1332-1431  &i2c9 (400 kHz): camera@10 "smartsens,sc820cs" (front, chip id 0xd154),
 *                                  camera@36 "smartsens,sc1320cs" (rear, chip id 0xc658); both: clocks RPMH_DIV_CLK1,
 *                                  dovdd L2F 1.8 V, dvdd L1F 1.2 V, avdd L14B 2.8 V; reset-gpios pmh0110_g_e0 gpio13
 *                                  (front) / gpio14 (rear), active low; the MCLK pads pmk8850 gpio1 (front) / gpio2
 *                                  (rear), function func2, power-source 0, output-enable (:1911-1926); the reset pads
 *                                  function normal, power-source 0, drive strength MED, output-low, input-disable
 *                                  (:1871-1893)
 *   kaanapali-oneplus-iceland.dts:785-799    ls1 / ls2 of the PMH0101 (RPMh "LS1B_E0" / "LS2B_E0", enable only): the
 *                                  level shifters that carry the camera I2C lines; always on in Linux and in stock
 *   kaanapali-oneplus-iceland.dts:909-933    L1F 1.2 V, L2F 1.8 V (always on in Linux: the bus pull-ups); :733-742
 *                                  L14B 2.8 V; initial mode AUTO (rpmh-regulator pmic530 LDO: mode value 5)
 *   kaanapali.dtsi:911-935, 5636-5642        i2c9 = QUP2 SE1 (0x884000): SDA gpio4, SCL gpio5, function qup2_se1,
 *                                  bias-pull-up (the board file: 8 mA); TLMM 0xf100000, a pad every 0x1000
 *   pinctrl-kaanapali.c:13-41, 1505-1506     pad word: pull 1:0, function 5:2, drive 8:6, OE 9, egpio present 11 /
 *                                  enable 12 (gpio4 / gpio5 are egpio pads: Linux sets the enable with any function)
 *   clk-rpmh.c:408, 920            RPMH_DIV_CLK1 = the RPMh resource "C11A_E0", enable at +4 = 1 (19.2 MHz)
 *   pmk8850.dtsi:23-55, pmh0110-kaanapali.dtsi:166-186, pmh0101.dtsi   spmi_bus0: PMK8850 SID 0 gpio@b800, PMH0110
 *                                  "G" SID 6 gpio@8800, PMH0110 "F" SID 5, PMH0101 SID 1
 *   pinctrl-spmi-gpio.c:32-58, 129-132       a GPIO's registers: TYPE 0x04, SUBTYPE 0x05 (0x10..0x15: the LV / MV
 *                                  layout), MODE_CTL 0x40 (0 in, 1 out, 2 in + out), DIG_VIN_CTL 0x41, DIG_PULL_CTL
 *                                  0x42, DIG_OUT_SOURCE_CTL 0x44 (bit 7 = high, 3:0 function: 0 normal, 3 func2),
 *                                  DIG_OUT_CTL 0x45, EN_CTL 0x46 (bit 7)
 *   drivers/media/i2c/sc1320cs.c:32, 42, 165-210   chip id = register 0x3107, two bytes, up to 3 tries 20 ms apart;
 *                                  on: reset asserted, vio, vdig, vana 1 ms apart, reset released, 5 ms, MCLK, 6 ms;
 *                                  off: MCLK, 4 ms, reset, vana, vdig, vio 1 ms apart
 * An LDO's SPMI registers (STATUS1 0x08 bit 7 ready, VSET 0x40 / 0x41 in mV, MODE 0x45, EN_CTL 0x46 bit 7; LDO n at
 * peripheral 0xc0 + n, else 0x40 + n - 1) are UniXNU-piano's (CameraHw.h:190-214, another PMIC family): level 1 shows
 * whether they read sensibly here (L1D, the CSIPHY's 1.2 V, is read as a rail that must be on).
 *
 * L14B's input is BOB1 (the board file :574, not always-on; Linux turns it on with L14B). It is never voted here (a
 * vote of ours would replace whatever the boot chain left on the same DRV for a rail other parts hang on): if L14B does
 * not come ready, the run stops there and says so.
 *
 * The bus is driven by hand on the two pads as GPIOs (open drain, ~100 kHz), as IcelandBacklight.cpp does: the
 * QUP engine and its clocks are not touched. The camera subsystem (CAMCC, CSIPHY, CSID, TFE) is not touched.
 *
 *   icecam=1        read only: the arbiter's channels of the four PMIC pads and the rails, their registers, the two
 *                   TLMM pads, the seven RPMh resources' cmd-db addresses, GCC's camera branches. No store but the
 *                   SPMI observer's read command (as icebuttons)
 *   icecam=2        ... then each sensor in turn (icecam_sensor: 1 rear, 2 front, 3 both = default, front first):
 *                   powered as above, its chip id read, powered down again, everything put back as found
 *   icecam=3 / 4    ... then, in place of level 2's two chip ids, the front camera's RAW stream into kernel memory
 *                   (3: a few frames, one measured; 4: a stream of half-size pictures): IcelandCameraStream.h
 *   icecam=5        nothing at boot but the IOKit service "IcelandCamera" (iokit/Kernel/IcelandCamera.cpp): the front
 *                   camera's stream runs while a user client holds it started (IcelandCameraSvc.h); in QEMU
 *                   the service gives a pattern
 *   icecam_delay=S  seconds before the thread starts working (default 45; levels 1 to 4)
 *   icecam_blind=1  level 2 goes on when a rail's SPMI registers cannot be read (the votes are then not checked)
 *   icecam_ls_off=1 the level shifters' votes are withdrawn at the end (default: left on, as Linux and stock have them)
 *   icecam_vset_lax=1 a rail whose set point does not follow the vote before its enable is enabled anyway and turned
 *                   off at the first read that is not the DT's voltage (default: not enabled, the run stops)
 * Lines go to the kernel log, prefixed "icecam:".
 */
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <mach/mach_types.h>
#include <mach/vm_param.h>
#include <pexpert/pexpert.h>
#include <sys/param.h>
#include <kern/locks.h>
#include <sys/systm.h>
#ifndef ICECAM_HOST_MODEL
#include <vm/memory_types.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>
extern uint64_t kvtophys(vm_offset_t va);
static const uint32_t kIcelandQemuVirt = 0;
#endif

#define say(...) do {} while (0)
#define cam_log(...) printf("icecam: " __VA_ARGS__)

static LCK_GRP_DECLARE(iceland_cam_spmi_grp, "iceland-cam-spmi");
static LCK_MTX_DECLARE(iceland_cam_spmi_mtx, &iceland_cam_spmi_grp);
static inline void iceland_cam_spmi_lock(void) { lck_mtx_lock(&iceland_cam_spmi_mtx); }
static inline void iceland_cam_spmi_unlock(void) { lck_mtx_unlock(&iceland_cam_spmi_mtx); }


extern vm_offset_t ml_io_map(vm_offset_t phys_addr, vm_size_t size);
extern int iceland_rpmh_vote(const char *name, int32_t mode, uint32_t uv, bool enable);
extern int iceland_rpmh_vote_vme(const char *name, uint32_t mv, int32_t mode, int enable);
extern uint32_t iceland_rpmh_addr(const char *name);
extern int iceland_rpmh_volt(const char *name, uint32_t mv);

void iceland_camera_init(void);

#ifndef ICECAM_HOST_MODEL              /* the host test (runs/w3-camera/host) supplies rd / wr over a model of the hardware */
/*
 * CAMFIX (27 Nov): every register access is ONE plain ldr / str with the address in a register (osfmk/arm64/
 * gic_v3_irq.c's rule, sheng's ArmCpu a2c5dd3 "emulatable single-register MMIO accesses", ArmCpu.cpp:166-200). A
 * volatile dereference lets the compiler pick a post-indexed load: kit2-cam's SMR scan in cam_smmu_pick became
 * `ldr w13, [x12], #4` from GR0 + 0x800. Gunyah emulates the apps SMMU's GR0 (it vets SMRs), cannot decode an access
 * without a syndrome (ESR ISV 0) and injects a synchronous external abort: install-6.8.7's panic at step 310,
 * esr 0x96000010 far = the mapping + 0x800 (SMR 0). The camera's other blocks never trapped, but the rule costs nothing.
 */
static inline uint32_t
rd(vm_offset_t a)
{
	uint32_t v;

	__asm__ volatile ("ldr %w0, [%1]" : "=r" (v) : "r" (a) : "memory");
	return v;
}

static inline void
wr(vm_offset_t a, uint32_t v)
{
	__asm__ volatile ("str %w0, [%1]" : : "r" (v), "r" (a) : "memory");
}
#endif

static bool icecam_last;                /* loader_return(): nothing may be waited on, so the delays spin */

static void
wait_us(uint32_t us)
{
	if (icecam_last) {
		uint64_t ticks;

		nanoseconds_to_absolutetime((uint64_t)us * NSEC_PER_USEC, &ticks);
		ticks += mach_absolute_time();
		while (mach_absolute_time() < ticks) {
		}
		return;
	}
	delay_for_interval(us, NSEC_PER_USEC);
}

/* ---- the PMIC arbiter (v8), bus 0 --------------------------------------------------------------------------------- */

#define ARB_CORE_PHYS           0x0c400000UL
#define ARB_CHNL_MAP_PHYS       0x0c403000UL
#define ARB_BUS0_OWNER_PHYS     0x0c42a000UL
#define ARB_OBSERVER_PHYS       0x0c4c0000UL    /* ee 0's observer channels, 0x20 each */
#define ARB_CHNLS_PHYS          0x0c900000UL    /* the write channels, 0x200 each */
#define ARB_MAX_APIDS           8192

static vm_offset_t arb_core, arb_map, arb_owner, arb_obs;
static uint32_t bus0_apids, stores;

struct periph {
	const char *name;
	uint16_t ppid;                          /* sid << 8 | peripheral */
	uint16_t apid;
	uint8_t owner;
	bool found;
	vm_offset_t chnl;                       /* its write channel, mapped at the first write */
};

/* a command's status word, polled (no sleep: the bus lock is held) for at most 1 ms, as PMIC_ARB_TIMEOUT_US */
static uint32_t
arb_done(vm_offset_t status_reg)
{
	uint64_t limit, start = mach_absolute_time();
	uint32_t status;

	nanoseconds_to_absolutetime(NSEC_PER_MSEC, &limit);
	do {
		status = rd(status_reg);
	} while (!(status & 1) && mach_absolute_time() - start < limit);
	return status;
}

static bool
sp_read(const struct periph *p, uint8_t reg, uint8_t *bytes, uint32_t count)
{
	vm_offset_t ch = arb_obs + 0x20UL * p->apid;
	uint32_t status = 0, data;

	if (!p->found || count == 0 || count > 4) {
		return false;
	}
	iceland_cam_spmi_lock();
	wr(ch + 0x00, 1u << 27 | (uint32_t)reg << 4 | (count - 1));     /* EXT_READL */
	status = arb_done(ch + 0x08);
	data = rd(ch + 0x18);
	iceland_cam_spmi_unlock();
	if (status != 1) {
		say("%s: read of %#x: status %#x (%s)\n", p->name, reg, status, !(status & 1) ? "no answer" :
		    (status & 4) ? "denied" : (status & 2) ? "failed" : "dropped");
		return false;
	}
	for (uint32_t i = 0; i < count; i++) {
		bytes[i] = (uint8_t)(data >> (8 * i));
	}
	return true;
}

/* one byte, only to a peripheral the apps own (Linux refuses the others too); read back through the observer */
static bool
sp_write(struct periph *p, uint8_t reg, uint8_t val)
{
	uint32_t status = 0;
	uint8_t back = 0;
	bool read;

	if (!p->found || p->owner != 0) {
		say("%s: %#x <- %02x REFUSED: not the apps' peripheral\n", p->name, reg, val);
		return false;
	}
	if (p->chnl == 0) {
		vm_offset_t phys = ARB_CHNLS_PHYS + 0x200UL * p->apid, page = phys & ~(vm_offset_t)PAGE_MASK;
		vm_offset_t v = ml_io_map(page, PAGE_SIZE);

		if (v == 0) {
			say("%s: its write channel is not mapped: no write\n", p->name);
			return false;
		}
		p->chnl = v + (phys - page);
	}
	iceland_cam_spmi_lock();
	wr(p->chnl + 0x10, val);
	wr(p->chnl + 0x00, (uint32_t)reg << 4);                         /* EXT_WRITEL, one byte */
	status = arb_done(p->chnl + 0x08);
	iceland_cam_spmi_unlock();
	stores++;
	read = sp_read(p, reg, &back, 1);
	say("%s: %#x <- %02x: status %#x, read back %02x%s\n", p->name, reg, val, status, back,
	    status == 1 && read && back == val ? "" : " (NOT as written)");
	return status == 1 && read && back == val;
}

static void
find_apid(struct periph *p)
{
	for (uint32_t apid = 0; apid < bus0_apids; apid++) {
		uint32_t map = rd(arb_map + 4UL * apid), owner;

		if (map == 0 || (map & 0x1fff) != p->ppid) {
			continue;
		}
		owner = rd(arb_owner + 4UL * apid) & 7;
		if (!p->found || owner == 0) {  /* _pmic_arb_read_apid_map: the first, unless a later one is the apps' */
			p->found = true;
			p->apid = (uint16_t)apid;
			p->owner = (uint8_t)owner;
		}
	}
}

/* ---- the hardware ------------------------------------------------------------------------------------------------- */

#define GPIO_TYPE               0x04
#define GPIO_MODE_CTL           0x40
#define GPIO_VIN_CTL            0x41
#define GPIO_OUT_SOURCE_CTL     0x44
#define GPIO_OUT_CTL            0x45
#define GPIO_EN_CTL             0x46
#define GPIO_FUNC2              3
#define GPIO_STRENGTH_MED       2               /* dt-bindings/pinctrl/qcom,pmic-gpio.h:16 */

struct pad {
	struct periph p;
	uint8_t is[2], mode, vin, pull, source, out, en;        /* as found */
	bool read, mode_set, source_set, en_set, out_set;       /* what this driver changed */
};

struct rail {
	const char *name, *res;                                 /* the RPMh resource */
	uint32_t mv;
	struct periph p, alt;                                   /* 0xc0 + n, 0x40 + n - 1 */
	struct periph *at;
	uint8_t status1, mode, en;
	uint32_t found_mv, vset_was;                            /* the last read; the set point before our vote */
	bool read, found_on, voted, volt_back;                  /* volt_back: our voltage request goes at the end */
};

static struct pad mclk_front = { .p = { .name = "PMK8850 gpio1 (front MCLK)", .ppid = 0x0b8 } };
static struct pad mclk_rear = { .p = { .name = "PMK8850 gpio2 (rear MCLK)", .ppid = 0x0b9 } };
static struct pad reset_front = { .p = { .name = "PMH0110-G gpio13 (front reset)", .ppid = 0x694 } };
static struct pad reset_rear = { .p = { .name = "PMH0110-G gpio14 (rear reset)", .ppid = 0x695 } };

static struct rail vio = { .name = "L2F (vio 1.8 V)", .res = "L2F_E0", .mv = 1800,
	                   .p = { .name = "L2F", .ppid = 0x5c2 }, .alt = { .name = "L2F (alt)", .ppid = 0x541 } };
static struct rail vdig = { .name = "L1F (vdig 1.2 V)", .res = "L1F_E0", .mv = 1200,
	                    .p = { .name = "L1F", .ppid = 0x5c1 }, .alt = { .name = "L1F (alt)", .ppid = 0x540 } };
static struct rail vana = { .name = "L14B (vana 2.8 V)", .res = "L14B_E0", .mv = 2800,
	                    .p = { .name = "L14B", .ppid = 0x1ce }, .alt = { .name = "L14B (alt)", .ppid = 0x14d } };
/* only read: a rail that is on (the CSIPHY's 1.2 V), to show that the LDO registers read sensibly */
static struct rail ref = { .name = "L1D (reference, 1.2 V)", .res = "L1D_E0", .mv = 1200,
	                   .p = { .name = "L1D", .ppid = 0x3c1 }, .alt = { .name = "L1D (alt)", .ppid = 0x340 } };

static const struct sensor {
	const char *name;
	uint8_t addr;
	uint16_t id;
	struct pad *reset, *mclk;
} front = { "front SC820CS", 0x10, 0xd154, &reset_front, &mclk_front },
    rear = { "rear SC1320CS", 0x36, 0xc658, &reset_rear, &mclk_rear };

#define LS1                     "LS1B_E0"
#define LS2                     "LS2B_E0"
#define MCLK_RES                "C11A_E0"
#define LDO_MODE_AUTO           5               /* PMIC530_LDO_MODE_OPM: the DT's initial mode */
#define REG_CHIP_ID             0x3107

static bool blind, vset_lax, ls_voted, mclk_voted;
static bool ready_known;                /* the reference rail reads on and ready: STATUS1 bit 7 means what we think */

static bool
pad_read(struct pad *g)
{
	struct periph *p = &g->p;

	g->read = sp_read(p, GPIO_TYPE, g->is, 2) && sp_read(p, GPIO_MODE_CTL, &g->mode, 1) &&
	    sp_read(p, GPIO_VIN_CTL, &g->vin, 1) && sp_read(p, 0x42, &g->pull, 1) &&
	    sp_read(p, GPIO_OUT_SOURCE_CTL, &g->source, 1) && sp_read(p, GPIO_OUT_CTL, &g->out, 1) &&
	    sp_read(p, GPIO_EN_CTL, &g->en, 1);
	return g->read;
}

static void
pad_report(struct pad *g, const char *when)
{
	uint8_t st = 0xff;

	if (!g->p.found) {
		say("%s: no channel on bus 0 (ppid %#x)\n", g->p.name, g->p.ppid);
		return;
	}
	if (!pad_read(g)) {
		say("%s: apid %u (ee %u): not readable\n", g->p.name, g->p.apid, g->p.owner);
		return;
	}
	(void)sp_read(&g->p, 0x08, &st, 1);
	say("%s %s: apid %u ee %u, type %02x/%02x, mode %02x, vin %02x, pull %02x, source %02x, out %02x, en %02x, status %02x\n",
	    g->p.name, when, g->p.apid, g->p.owner, g->is[0], g->is[1], g->mode, g->vin, g->pull, g->source, g->out, g->en,
	    st);
}

/* what level 2 needs of a pad before it writes it: the apps', the LV / MV layout, the DT's power source, a CMOS output */
static bool
pad_usable(const struct pad *g)
{
	return g->read && g->p.owner == 0 && g->is[0] == 0x10 && g->is[1] >= 0x10 && g->is[1] <= 0x15 && (g->vin & 7) == 0 &&
	       (g->out & 0x30) == 0 && (g->mode & 3) != 3;
}

static bool
pad_back(struct pad *g)
{
	bool ok = true;

	if (g->source_set) {
		ok &= sp_write(&g->p, GPIO_OUT_SOURCE_CTL, g->source);
	}
	if (g->mode_set) {
		ok &= sp_write(&g->p, GPIO_MODE_CTL, g->mode);
	}
	if (g->en_set) {
		ok &= sp_write(&g->p, GPIO_EN_CTL, g->en);
	}
	if (g->out_set) {
		ok &= sp_write(&g->p, GPIO_OUT_CTL, g->out);
	}
	if (ok) {
		g->source_set = g->mode_set = g->en_set = g->out_set = false;
	}
	return ok;
}

/*
 * a reset pad as a digital output at `high` (active low: low = the sensor held in reset); first its drive strength as
 * the DT's state asks (qcom,drive-strength = PMIC_GPIO_STRENGTH_MED = 2 in DIG_OUT_CTL 1:0, pinctrl-spmi-gpio.c:592;
 * the output type 5:4 kept: pad_usable() wants it CMOS): a pad found at strength 0 ("no drive") would not drive at all
 */
static bool
reset_drive(struct pad *g, bool high)
{
	bool ok = true;

	if ((g->out & 3) != GPIO_STRENGTH_MED && !g->out_set) {
		g->out_set = true;
		ok = sp_write(&g->p, GPIO_OUT_CTL, (uint8_t)((g->out & ~3u) | GPIO_STRENGTH_MED));
	}
	if (!ok) {
		return false;
	}
	g->source_set = true;
	ok = sp_write(&g->p, GPIO_OUT_SOURCE_CTL, high ? 0x80 : 0x00);
	if (ok && (g->mode & 3) != 1 && !g->mode_set) {
		g->mode_set = true;
		ok = sp_write(&g->p, GPIO_MODE_CTL, 1);
	}
	if (ok && !(g->en & 0x80) && !g->en_set) {
		g->en_set = true;
		ok = sp_write(&g->p, GPIO_EN_CTL, 0x80);
	}
	return ok;
}

static void
rail_read(struct rail *r)
{
	uint8_t type[2] = { 0, 0 }, v[2] = { 0, 0 };

	r->read = false;
	r->at = r->p.found ? &r->p : r->alt.found ? &r->alt : NULL;
	if (r->at == NULL || !sp_read(r->at, 0x04, type, 2) || !sp_read(r->at, 0x08, &r->status1, 1) ||
	    !sp_read(r->at, 0x40, v, 2) || !sp_read(r->at, 0x45, &r->mode, 1) || !sp_read(r->at, 0x46, &r->en, 1)) {
		return;
	}
	r->found_mv = v[0] | (uint32_t)v[1] << 8;
	r->read = true;
}

static void
rail_report(struct rail *r, const char *when)
{
	uint8_t type[2] = { 0, 0 };

	rail_read(r);
	if (!r->read) {
		say("%s %s: not readable (peripheral %#x %s, %#x %s); cmd-db %s = %#x\n", r->name, when, r->p.ppid,
		    r->p.found ? "found" : "absent", r->alt.ppid, r->alt.found ? "found" : "absent", r->res,
		    iceland_rpmh_addr(r->res));
		return;
	}
	(void)sp_read(r->at, 0x04, type, 2);
	say("%s %s: ppid %#x apid %u ee %u, type %02x/%02x, status1 %02x, vset %u mV, mode %02x, en %02x: %s; cmd-db %s = %#x\n",
	    r->name, when, r->at->ppid, r->at->apid, r->at->owner, type[0], type[1], r->status1, r->found_mv, r->mode, r->en,
	    (r->en & 0x80) ? "ON" : "off", r->res, iceland_rpmh_addr(r->res));
}

static bool
vset_is_dt(const struct rail *r)
{
	return r->read && r->found_mv + 50 >= r->mv && r->found_mv <= r->mv + 50;
}

/*
 * voltage and mode (Linux's order), the set point read back, then the enable; a rail found on at its voltage is used and
 * never voted. A rail is never enabled at a set point other than the DT's (min = max): if the PMIC's set point does not
 * follow the vote (another master's higher request, or VRM writing it only at the enable) the rail stays off and the run
 * stops, unless icecam_vset_lax=1, which enables and turns it off again at the first read that is not the DT's value
 * (the sensors are held in reset meanwhile). A set point found other than the DT's (run A: L14B 3200 mV) has our voltage
 * request taken back at the end (rail_off): we never vote a value outside the DT's.
 */
static bool
rail_on(struct rail *r)
{
	rail_read(r);
	r->found_on = r->read && (r->en & 0x80);
	if (r->found_on) {
		if (r->found_mv + 50 < r->mv || r->found_mv > r->mv + 50) {
			say("%s: found on at %u mV, not %u: REFUSED\n", r->name, r->found_mv, r->mv);
			return false;
		}
		say("%s: found on at %u mV: used as it is, no vote\n", r->name, r->found_mv);
		return true;
	}
	if (!r->read && !blind) {
		say("%s: not readable and no icecam_blind=1: REFUSED\n", r->name);
		return false;
	}
	r->vset_was = r->read ? r->found_mv : 0;
	r->volt_back = !vset_is_dt(r);
	r->voted = true;
	stores += 2;
	if (iceland_rpmh_vote_vme(r->res, r->mv, LDO_MODE_AUTO, -1) != 0) {
		say("%s: the voltage / mode vote was not done\n", r->name);
		return false;
	}
	for (int t = 0; t < 10 && r->read; t++) {
		rail_read(r);
		if (vset_is_dt(r)) {
			break;
		}
		wait_us(500);
	}
	if (r->read && !vset_is_dt(r)) {
		if (!vset_lax) {
			say("%s: set point %u mV after the vote for %u mV (found %u): NOT enabled, stop (icecam_vset_lax=1 would "
			    "enable it and check after)\n", r->name, r->found_mv, r->mv, r->vset_was);
			return false;
		}
		say("%s: set point %u mV after the vote for %u mV: enabled and checked at once (icecam_vset_lax=1)\n", r->name,
		    r->found_mv, r->mv);
	}
	stores++;
	if (iceland_rpmh_vote(r->res, -1, 0, true) != 0) {
		say("%s: the enable vote was not done\n", r->name);
		return false;
	}
	for (int t = 0; t < 10; t++) {
		wait_us(500);
		rail_read(r);
		if (r->read && (r->en & 0x80) && ((r->status1 & 0x80) || !vset_is_dt(r))) {
			break;
		}
	}
	if (!r->read) {
		say("%s: voted (%u mV), not readable (blind)\n", r->name, r->mv);
		return true;
	}
	say("%s: voted: en %02x, status1 %02x, vset %u mV (found %u)\n", r->name, r->en, r->status1, r->found_mv,
	    r->vset_was);
	if (!vset_is_dt(r)) {
		say("%s: on at %u mV, not the DT's %u: stop, turned off at once\n", r->name, r->found_mv, r->mv);
		return false;
	}
	if (ready_known && !(r->status1 & 0x80)) {
		say("%s: not ready (is its parent supply off? L14B hangs on BOB1, which this driver never votes)\n", r->name);
		return false;
	}
	return (r->en & 0x80) != 0;
}

static void
rail_off(struct rail *r)
{
	bool ok;

	if (!r->voted) {
		return;
	}
	stores++;
	ok = iceland_rpmh_vote(r->res, -1, 0, false) == 0;
	if (ok && r->volt_back) {
		/* the set point was found other than the DT's: our voltage request taken back (0 mV = none from this DRV) */
		stores++;
		if (iceland_rpmh_volt(r->res, 0) == 0) {
			r->volt_back = false;
		}
	}
	if (ok && !r->volt_back) {
		r->voted = false;
	}
	wait_us(1000);
	rail_read(r);
	say("%s: enable withdrawn: en %02x, status1 %02x, set point now %u mV (found %u)%s\n", r->name, r->en, r->status1,
	    r->found_mv, r->vset_was, r->read ? "" : " (not readable)");
}

/* ---- the bus: gpio4 (SDA) / gpio5 (SCL) by hand ------------------------------------------------------------------ */

#define TLMM_PHYS               0x0f100000UL
#define TLMM_SIZE               0x10000UL               /* gpio0..15 */
#define PIN_SDA                 4
#define PIN_SCL                 5
#define PIN_CTL(n)              (tlmm + 0x1000UL * (n))
#define PIN_IO(n)               (tlmm + 0x1000UL * (n) + 4)
#define CTL_OE                  (1u << 9)
#define CTL_EGPIO_PRESENT       (1u << 11)
#define CTL_EGPIO_ENABLE        (1u << 12)
#define PULL_DOWN               1
#define PULL_UP                 3

static vm_offset_t tlmm;
static uint32_t found_ctl[2], found_io[2];
static bool pins_set;
static uint64_t quarter_ticks;

static inline void
quarter(void)
{
	uint64_t until = mach_absolute_time() + quarter_ticks;

	while (mach_absolute_time() < until) {
	}
}

/* open drain: low = the output enabled at 0, high = released */
static inline void
line(unsigned pin, bool high)
{
	uint32_t v = rd(PIN_CTL(pin));

	wr(PIN_CTL(pin), high ? v & ~CTL_OE : v | CTL_OE);
	(void)rd(PIN_CTL(pin));
}

static inline bool
level(unsigned pin)
{
	return rd(PIN_IO(pin)) & 1;
}

static bool
scl_high(void)
{
	uint64_t limit, start = mach_absolute_time();

	line(PIN_SCL, true);
	nanoseconds_to_absolutetime(2 * NSEC_PER_MSEC, &limit);
	while (!level(PIN_SCL)) {
		if (mach_absolute_time() - start > limit) {
			return false;
		}
	}
	quarter();
	return true;
}

/* both pads: function gpio, released, the output value 0, 8 mA (the board file's), the given pull */
static void
pins_setup(unsigned pull)
{
	static const unsigned pins[2] = { PIN_SDA, PIN_SCL };

	for (unsigned k = 0; k < 2; k++) {
		uint32_t v;

		if (!pins_set) {
			found_ctl[k] = rd(PIN_CTL(pins[k]));
			found_io[k] = rd(PIN_IO(pins[k]));
		}
		wr(PIN_IO(pins[k]), 0);
		v = (found_ctl[k] & ~0x3ffu) | pull | (8 / 2 - 1) << 6;
		if (v & CTL_EGPIO_PRESENT) {
			v |= CTL_EGPIO_ENABLE;
		}
		wr(PIN_CTL(pins[k]), v);
		stores += 2;
	}
	pins_set = true;
}

static void
pins_back(void)
{
	static const unsigned pins[2] = { PIN_SDA, PIN_SCL };

	if (!pins_set) {
		return;
	}
	for (unsigned k = 0; k < 2; k++) {
		wr(PIN_CTL(pins[k]), found_ctl[k]);
		wr(PIN_IO(pins[k]), found_io[k] & 2);
		stores += 2;
	}
	pins_set = false;
	say("gpio4 / gpio5 back as found: ctl %#x %#x (now %#x %#x)\n", found_ctl[0], found_ctl[1], rd(PIN_CTL(PIN_SDA)),
	    rd(PIN_CTL(PIN_SCL)));
}

/* with the pads' own pull-downs: a line that reads high is pulled up from the far side (the level shifters are on) */
static void
bus_look(const char *when)
{
	bool sda, scl;

	pins_setup(PULL_DOWN);
	wait_us(2000);
	sda = level(PIN_SDA);
	scl = level(PIN_SCL);
	say("bus %s, the pads pulling down: SDA %u SCL %u (%s)\n", when, sda, scl,
	    sda && scl ? "pulled up from the camera side" : "not pulled up: shifters or vio off");
	pins_setup(PULL_UP);
	wait_us(1000);
}

static void
i2c_start(void)
{
	line(PIN_SDA, true);
	scl_high();
	line(PIN_SDA, false);
	quarter();
	line(PIN_SCL, false);
	quarter();
}

static void
i2c_stop(void)
{
	line(PIN_SDA, false);
	quarter();
	scl_high();
	line(PIN_SDA, true);
	quarter();
}

static bool
i2c_out(uint8_t byte)
{
	bool ack;

	for (int bit = 7; bit >= 0; bit--) {
		line(PIN_SDA, (byte >> bit) & 1);
		quarter();
		if (!scl_high()) {
			return false;
		}
		line(PIN_SCL, false);
		quarter();
	}
	line(PIN_SDA, true);
	quarter();
	if (!scl_high()) {
		return false;
	}
	ack = !level(PIN_SDA);
	line(PIN_SCL, false);
	quarter();
	return ack;
}

static uint8_t
i2c_in(bool ack)
{
	uint8_t byte = 0;

	line(PIN_SDA, true);
	for (int bit = 7; bit >= 0; bit--) {
		quarter();
		scl_high();
		byte = (uint8_t)(byte << 1 | level(PIN_SDA));
		line(PIN_SCL, false);
		quarter();
	}
	line(PIN_SDA, !ack);
	quarter();
	scl_high();
	line(PIN_SCL, false);
	quarter();
	line(PIN_SDA, true);
	return byte;
}

/* 0 = read; 1 = the address was not acknowledged, 2 = the register's, 3 = the read address's, 4 = a line is held low */
static int
read16(uint8_t addr, uint16_t reg, uint16_t *val)
{
	int step = 0;

	if (!level(PIN_SDA) || !level(PIN_SCL)) {
		return 4;
	}
	i2c_start();
	if (!i2c_out((uint8_t)(addr << 1))) {
		step = 1;
	} else if (!i2c_out((uint8_t)(reg >> 8)) || !i2c_out((uint8_t)reg)) {
		step = 2;
	} else {
		i2c_start();
		if (!i2c_out((uint8_t)(addr << 1 | 1))) {
			step = 3;
		} else {
			*val = (uint16_t)(i2c_in(true) << 8);
			*val |= i2c_in(false);
		}
	}
	i2c_stop();
	return step;
}

/* ---- level 2: one sensor on, its chip id, off --------------------------------------------------------------------- */

static bool
sensor_run(const struct sensor *s)
{
	static const char *const why[] = { "", "its address was not acknowledged", "the register address was not acknowledged",
		                           "the read address was not acknowledged", "SDA or SCL is held low" };
	struct pad *m = s->mclk;
	uint16_t id = 0;
	int r = 4;
	bool ok, good = false;

	say("%s: power up\n", s->name);
	/* both sensors hang on the same rails: both held in reset before the rails come up (Linux's default pad state) */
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
		/* the DT's pad state (func2, output-enable), then the clock: enable only, 19.2 MHz as it comes */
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
		say("%s: chip id try %d: %s\n", s->name, t + 1, why[r]);
		wait_us(20000);
	}
	if (ok && r == 0) {
		good = id == s->id;
		say("%s: chip id 0x%04x at 0x%02x%s\n", s->name, id, s->addr, good ? ": OK" : ": NOT the expected one");
	} else {
		say("%s: no chip id (%s)\n", s->name, ok ? "the sensor does not answer" : "a power-up step failed");
	}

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
	say("%s: power down %s\n", s->name, ok && !mclk_voted && !vio.voted && !vdig.voted && !vana.voted ? "complete" :
	    "NOT complete");
	return good;
}

#ifndef ICECAM_HOST_MODEL
#include "IcelandCameraStream.h"       /* levels 3 and 4 */
#endif

static void
survey(const char *when)
{
	pad_report(&mclk_front, when);
	pad_report(&mclk_rear, when);
	pad_report(&reset_front, when);
	pad_report(&reset_rear, when);
	rail_report(&vio, when);
	rail_report(&vdig, when);
	rail_report(&vana, when);
	rail_report(&ref, when);
	say("gpio4 (SDA) ctl %#x io %#x, gpio5 (SCL) ctl %#x io %#x %s\n", rd(PIN_CTL(PIN_SDA)), rd(PIN_IO(PIN_SDA)),
	    rd(PIN_CTL(PIN_SCL)), rd(PIN_IO(PIN_SCL)), when);
}

/* the reads every level starts with, and level 2's verdict: true = the pads, the rails and the resources can be used */
static bool
icecam_survey(uint32_t level_arg)
{
	uint32_t version;
	struct periph *all[] = { &mclk_front.p, &mclk_rear.p, &reset_front.p, &reset_rear.p, &vio.p, &vio.alt, &vdig.p,
		                 &vdig.alt, &vana.p, &vana.alt, &ref.p, &ref.alt };
	vm_offset_t gcc;
	bool usable;

	say("level %u: the survey (reads only)\n", level_arg);
	arb_core = ml_io_map(ARB_CORE_PHYS, 0x3000);
	tlmm = ml_io_map(TLMM_PHYS, TLMM_SIZE);
	if (arb_core == 0 || tlmm == 0) {
		say("the arbiter or the TLMM is not mapped: nothing done\n");
		return false;
	}
	version = rd(arb_core);
	bus0_apids = rd(arb_core + 4) & 0x1fff;
	if (version < 0x80000000u || version >= 0x90000000u || bus0_apids == 0 || bus0_apids > ARB_MAX_APIDS) {
		say("arbiter version %#x, bus 0 with %u apids: not the one expected, nothing done\n", version, bus0_apids);
		return false;
	}
	arb_map = ml_io_map(ARB_CHNL_MAP_PHYS, 0x8000);
	arb_owner = ml_io_map(ARB_BUS0_OWNER_PHYS, 0x8000);
	arb_obs = ml_io_map(ARB_OBSERVER_PHYS, 0x40000);
	if (arb_map == 0 || arb_owner == 0 || arb_obs == 0) {
		return false;
	}
	for (unsigned i = 0; i < sizeof(all) / sizeof(all[0]); i++) {
		find_apid(all[i]);
	}
	survey("as found");
	say("cmd-db: %s %#x, %s %#x, %s %#x\n", LS1, iceland_rpmh_addr(LS1), LS2, iceland_rpmh_addr(LS2),
	    MCLK_RES, iceland_rpmh_addr(MCLK_RES));
	/* gcc-kaanapali.c:1345, 1360, 3461: camera AHB 0x26004, HF AXI 0x26014, SF AXI 0x26028 (GCC at 0x100000) */
	gcc = ml_io_map(0x00124000UL, 0x4000);
	if (gcc != 0) {
		say("gcc camera ahb %#x, hf axi %#x, sf axi %#x (read only)\n", rd(gcc + 0x2004), rd(gcc + 0x2014),
		    rd(gcc + 0x2028));
	}
	usable = pad_usable(&mclk_front) && pad_usable(&mclk_rear) && pad_usable(&reset_front) && pad_usable(&reset_rear) &&
	    iceland_rpmh_addr(LS1) != 0 && iceland_rpmh_addr(LS2) != 0 && iceland_rpmh_addr(MCLK_RES) != 0 &&
	    iceland_rpmh_addr(vio.res) != 0 && iceland_rpmh_addr(vdig.res) != 0 &&
	    iceland_rpmh_addr(vana.res) != 0 && (blind || (vio.read && vdig.read && vana.read));
	ready_known = ref.read && (ref.en & 0x80) && (ref.status1 & 0x80);
	say("the reference rail reads %s: a voted rail %s\n", ready_known ? "on and ready" : "not as expected",
	    ready_known ? "must read ready too" : "is checked by its enable and voltage only");
	say("level 2's verdict: %s; %u stores so far\n", usable ? "can run" :
	    "REFUSED (a pad is not the apps' LV/MV CMOS pad at power source 0, a resource is not in cmd-db, or a rail is unread)",
	    stores);
	return usable;
}

static void
icecam_thread(void *parameter, __unused wait_result_t result)
{
	uint32_t level_arg = (uint32_t)(uintptr_t)parameter, wait_s = 45, which = 3, flag = 0;
	bool front_ok = false, rear_ok = false, stream_ok = false;

	PE_parse_boot_argn("icecam_delay", &wait_s, sizeof(wait_s));
	PE_parse_boot_argn("icecam_sensor", &which, sizeof(which));
	blind = PE_parse_boot_argn("icecam_blind", &flag, sizeof(flag)) && flag != 0;
	flag = 0;
	vset_lax = PE_parse_boot_argn("icecam_vset_lax", &flag, sizeof(flag)) && flag != 0;
	flag = 0;
	delay_for_interval(wait_s > 600 ? 600 : wait_s, NSEC_PER_SEC);

#ifndef ICECAM_HOST_MODEL
	if (kIcelandQemuVirt != 0) {
		/* QEMU's virt machine has none of this hardware, and a read of an address nothing answers aborts there */
		say("level %u: not the Pad (QEMU's virt machine): no camera hardware, nothing read or written\n", level_arg);
		return;
	}
#endif
	if (!icecam_survey(level_arg) || level_arg < 2) {
		return;
	}

	nanoseconds_to_absolutetime(2500, &quarter_ticks);      /* a quarter of a 100 kHz period */
	bus_look("as found");
	ls_voted = true;
	stores += 2;
	if (iceland_rpmh_vote(LS1, -1, 0, true) != 0 || iceland_rpmh_vote(LS2, -1, 0, true) != 0) {
		say("the level shifters' votes were not done: stop\n");
#ifndef ICECAM_HOST_MODEL
	} else if (level_arg >= 3) {
		stream_ok = cam_run((which & 2) ? &front : &rear, level_arg);
#endif
	} else {
		if (which & 2) {
			front_ok = sensor_run(&front);
		}
		if (which & 1) {
			delay_for_interval(50, NSEC_PER_MSEC);
			rear_ok = sensor_run(&rear);
		}
	}
	bus_look("at the end");
	pins_back();
	if (PE_parse_boot_argn("icecam_ls_off", &flag, sizeof(flag)) && flag != 0) {
		stores += 2;
		(void)iceland_rpmh_vote(LS2, -1, 0, false);
		(void)iceland_rpmh_vote(LS1, -1, 0, false);
		say("the level shifters' votes withdrawn\n");
	} else {
		say("the level shifters' votes left on (as Linux and stock keep them)\n");
	}
	survey("at the end");
	if (level_arg >= 3) {
		say("result: level %u: %s; %u pad / rail / pin stores in all; shifters voted %u\n", level_arg,
		    stream_ok ? "FRAME CAPTURED" : "no frame", stores, ls_voted);
		return;
	}
	say("result: front %s, rear %s; %u stores in all; shifters voted %u\n",
	    (which & 2) ? front_ok ? "FOUND" : "not found" : "not asked",
	    (which & 1) ? rear_ok ? "FOUND" : "not found" : "not asked", stores, ls_voted);
}

#ifndef ICECAM_HOST_MODEL
#include "IcelandCameraSvc.h"          /* level 5 */

/*
 * From loader_return() (the A3 re-entry, a panic's end), on the one processor left, the others stopped where they were:
 * a camera that is up (a service user still holds the stream, or a level 3 / 4 run was cut) is taken down by cam_down()
 * with a panic's rules: delays spin, no lock is taken. So the RPMh votes are not touched (the sensor's rails and clock,
 * the CSIPHY's rail, BCM MM1 stay as voted; the reset that follows the loader clears them) and the sensor is only put
 * into reset. The write master, the CSID, the PHY, the SMMU window, the clocks and the power switches go as in any
 * other down: nothing stores into memory that is about to be reused.
 */
void iceland_camera_quiesce(void);

void
iceland_camera_quiesce(void)
{
	if (cam.did == 0 || icecam_last) {
		return;
	}
	icecam_last = true;
	cam.quiet = true;
	say("quiesce: the camera is up (%#x): down, the RPMh votes left\n", cam.did);
	cam_down(&front);
}
#else
void iceland_camera_quiesce(void);

void
iceland_camera_quiesce(void)
{
}
#endif

void
iceland_camera_init(void)
{
	uint32_t level_arg = 5;
	thread_t thread;

	(void)PE_parse_boot_argn("icecam", &level_arg, sizeof(level_arg));
	if (level_arg == 0) {
		return;
	}
#ifndef ICECAM_HOST_MODEL
	(void)thread;
	svc_init();
#endif
}
