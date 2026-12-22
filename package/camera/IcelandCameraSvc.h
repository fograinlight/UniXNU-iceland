/*
 * IcelandCameraSvc.h - icecam=5: the front camera's stream as a service, for a camera extension in userspace.
 * Part of IcelandCameraHw.c (included there, after the stream's own file); nothing here runs below icecam=5.
 *
 * iokit/Kernel/IcelandCamera.cpp is the IOKit side: the IOService "IcelandCamera", its user client, and the frame
 * buffers (one IOBufferMemoryDescriptor: kernel-object memory, which levels 3 and 4 use, cannot be mapped into a task).
 * This file is the stream behind it:
 *   start   the first user brings the camera up (the survey once, then level 3's steps 301..316 and the stream-on);
 *           further users share it
 *   stop    the last user takes it down again, everything put back as levels 3 and 4 do
 *   ring    SVC_BUFS (4) buffers written in turn by TFE 0's write master. A finished frame is announced by its sequence
 *           number and buffer index; its buffer goes back to the write master three frames later (its first and last 64
 *           bytes are marked then), so a reader that finds the sequence less than two ahead after its copy has a whole
 *           frame
 *   wait    sleeps until the sequence moves (the frame-ready notification), a timeout, or the stream's end
 * One kernel thread does all hardware work; the calls only set the state and sleep on it. The CSID is polled (no
 * interrupt line is attached), every 0.5 ms.
 *
 * Stage 2 on the tablet (runs/w4-camera-2/20261115-235711) counted 49 buffer-done events against 599 frame starts: the
 * events stopped 1.6 s into the stream. The cause is not known. A guess, not a finding: two events seen as one leave the
 * write master one address short each time, and with none left it reports no buffer done. Here a stream that shows no
 * buffer done for 150 ms is given two addresses again, and the count of such restarts is in every report.
 *
 * QEMU's virt machine has no camera: there the service is published all the same and the thread writes a moving
 * colour-bar frame (RAW10, the sensor's geometry) into the ring 30 times a second, so the user client, the mapping and
 * the wait can be tested without the tablet.
 *
 * A stream that a user still holds at loader_return() (a panic's end, the A3 re-entry) is taken down there by
 * iceland_camera_quiesce() (IcelandCameraHw.c), without this file's thread and without the RPMh votes.
 *
 * Lines: "icecam: svc: ...". A session's first bring-up is logged store by store as levels 3 and 4 are; later sessions
 * only count their stores.
 *
 * CAM3 (29 Nov; off by default, kit2-fix9's behaviour without the words):
 *   icecam_bufs=N   the ring holds N (4..6, default 4) buffers. A frame's buffer goes back to the write master only
 *                   N - 2 frames after it was announced (svc_pick: 4 buffers = the rule above, exactly), so a reader has
 *                   N - 2 frames to copy it; the extension's torn test follows the count (camera-cmio 0.4). The SMMU
 *                   window and the IOKit buffer grow with N (18 MB at 6)
 *   icecam_rearm=MS a stream with no buffer done for MS ms (default 150, 50..1000) is given two addresses again
 *   icecam_catchup=1  a buffer-done that finds a second whole buffer nobody announced (two events between two polls,
 *                   one status bit: the write master took two addresses) gives the write master a second address at
 *                   once instead of running one short until the re-arm (stage 2's guess, above, made testable)
 *   icecam_trace=1  the stall trace (C-C3): a line for every frame that came 50 ms or more after the one before and for
 *                   every re-arm (the CSID's start / end of frame counts since the last buffer done, the longest gap
 *                   between two polls), and at the session's end how often the clients' waits found them a frame or
 *                   more behind (the hand-off to CoreMediaIO)
 *   Always (read only, one line at a session's end): the gaps between buffer-done events, binned, the longest one, and
 *   the longest gap between two polls of the CSID. The 10-minute check reads "no stall over 100 ms" from it.
 * The 150 ms re-arm and the VFE fact (linux 248b18c2 camss-vfe.c:1196, :1201: after a flush both active-buffer pointers
 * are cleared, so nothing completes a buffer twice): our re-arm gives back the two buffers outside the readers' hold and
 * marks them (svc_queue), and a buffer-done is matched only to a buffer that is not announced (fresh) and whole, so a
 * stale address can complete nothing twice either. What the re-arm cannot tell is whether the write master still held
 * its two addresses (events lost between two polls) or had none: the trace's poll gap and frame-start counts tell.
 */
#include <kern/locks.h>
#include <sys/proc.h>

#define SVC_BUFS                4u              /* the default ring */
#define SVC_BUFS_MAX            6u
enum { SVC_IDLE, SVC_STARTING, SVC_STREAMING, SVC_FAILED, SVC_STOPPING };

extern int iceland_camera_publish(vm_size_t bytes, vm_offset_t *va);    /* 0 published, 1 not yet, < 0 failed */
int iceland_camera_start(void);
void iceland_camera_stop(void);
int iceland_camera_wait(uint32_t last_seq, uint32_t timeout_ms, uint64_t out[8]);
void iceland_camera_info(uint64_t out[8]);
void iceland_camera_note(int pid, uint64_t kind, uint64_t a, uint64_t b);

static LCK_GRP_DECLARE(svc_grp, "icecam");
static LCK_MTX_DECLARE(svc_lock, &svc_grp);

static struct {
	uint32_t users, state, seq, index, sessions, restarts, torn;
	uint64_t stamp;
	bool model, surveyed, published, fresh[SVC_BUFS_MAX];   /* fresh: announced, and not given back to the write master yet */
	uint32_t nbufs, rearm, trace, catchup, caught, waits, behind;   /* CAM3 */
	uint32_t aseq[SVC_BUFS_MAX];                                    /* CAM3: the sequence each buffer was announced as */
} svc;

/*
 * CAM3: the next buffer for the write master, in turn from *queued, past `done` (this event's buffer, or n: none) and
 * past every buffer announced within the last `keep` sequences (`seq` the newest). Pure (the host test runs it):
 * kit2-fix9's rule is n 4 with keep 1 at a buffer-done (done and the newest kept) and keep 2 at a re-arm (the newest
 * two kept); n buffers keep n - 3 / n - 2.
 */
static uint32_t
svc_pick(uint32_t *queued, uint32_t n, const uint32_t *aseq, uint32_t seq, uint32_t done, uint32_t keep)
{
	uint32_t b = *queued % n;

	for (uint32_t k = 0; k + 1 < n && (b == done || (aseq[b] != 0 && seq - aseq[b] < keep)); k++) {
		b = ++*queued % n;
	}
	++*queued;
	return b;
}

/* with svc_lock held; false = the time ran out */
static bool
svc_sleep(void *chan, uint32_t ms)
{
	struct timespec ts = { .tv_sec = ms / 1000, .tv_nsec = (long)(ms % 1000) * NSEC_PER_MSEC };

	return msleep(chan, &svc_lock, PZERO, "icecam", &ts) == 0;
}

static void
svc_announce(uint32_t b)
{
	svc.fresh[b] = true;
	lck_mtx_lock(&svc_lock);
	svc.index = b;
	svc.aseq[b] = ++svc.seq;
	svc.stamp = mach_absolute_time();
	lck_mtx_unlock(&svc_lock);
	wakeup(&svc.seq);
}

/* the next buffer in turn to the write master, marked first; never `done` nor one of the newest `keep` frames' */
static void
svc_queue(uint32_t done, uint32_t keep)
{
	uint32_t b = svc_pick(&cam.queued, svc.nbufs, svc.aseq, svc.seq, done, keep);

	svc.fresh[b] = false;
	cam_mark(b);
	cam_addr(b);
	cw(cam.csid, CSID_AUP_CMD, RDI0_BIT);
	cw(cam.csid, CSID_RUP_AUP_CMD, 1);
}

/* the green pixels' mean of a frame's top 8 bits, black level off: what cam_debayer() returns, from 1 line pair in 16 */
static uint32_t
svc_green(const uint8_t *frame, uint32_t stride)
{
	uint32_t sum = 0, n = 0;

	for (uint32_t y = 0; y + 1 < CAM_H; y += 32) {
		const uint8_t *r0 = frame + (uint64_t)y * stride, *r1 = r0 + stride;

		for (uint32_t g = 0; g < CAM_W / 4; g += 4) {
			sum += (uint32_t)r0[g * 5 + 1] + r1[g * 5];
			n += 2;
		}
	}
	sum = n ? sum / n : 0;
	return sum > (CAM_BLACK >> 2) ? sum - (CAM_BLACK >> 2) : 0;
}

static void
svc_hw_down(void)
{
	cam_down(&front);
	bus_look("at the end");
	pins_back();
}

static bool
svc_hw_up(void)
{
	uint32_t flag = 0;
	bool ok;

	cam.quiet = svc.sessions != 0;
	if (!svc.surveyed) {
		blind = PE_parse_boot_argn("icecam_blind", &flag, sizeof(flag)) && flag != 0;
		flag = 0;
		vset_lax = PE_parse_boot_argn("icecam_vset_lax", &flag, sizeof(flag)) && flag != 0;
		if (!icecam_survey(5)) {
			return false;
		}
		nanoseconds_to_absolutetime(2500, &quarter_ticks);
		svc.surveyed = true;
	}
	if (iceland_cam_front_tbl_n == 0) {
		say("svc: this build holds no register list for the sensor (the private object is not linked): no stream\n");
		return false;
	}
	if (cam.gcc == 0 && (cam.gcc = ml_io_map(0x00124000UL, 0x4000)) == 0) {
		return false;
	}
	bus_look("as found");
	ls_voted = true;
	stores += 2;
	ok = iceland_rpmh_vote(LS1, -1, 0, true) == 0 && iceland_rpmh_vote(LS2, -1, 0, true) == 0;
	if (!ok) {
		say("svc: the level shifters' votes were not done\n");
	}
	ok = ok && cam_up(&front, 5);
	if (ok) {
		(void)cam_poll();               /* stale words from before the stream */
		cam.sof = cam.eof = cam.rup = cam.rx_bits = cam.rdi_bits = 0;
		cam.did |= D_STREAM;
		ok = cam_write8(front.addr, 0x0100, 0x01);
		if (ok) {
			(void)cam_write8(front.addr, 0x302d, 0x00);
		}
		cam.t_on = mach_absolute_time();
		if (!ok) {
			say("svc: the stream-on was not acknowledged\n");
		}
	}
	if (!ok) {
		printf("icecam: up fail did=0x%x tbl=%u\n", cam.did, iceland_cam_front_tbl_n);
		svc_hw_down();
	}
	return ok;
}

static void
svc_hw_run(void)
{
	const uint32_t n = svc.nbufs;
	uint64_t t_last = cam.t_on, t_done = cam.t_on, t_poll = cam.t_on, poll_max = 0, gap;   /* t_done: not moved by a re-arm */
	uint32_t expect = 0, exp_moves = 0, exp_min = CAM_VTS, bins[4] = { 0, 0, 0, 0 }, gap_max = 0, sof0 = 0, eof0 = 0;
	uint32_t traced = 0, band_ref_sof = 0, band_fps = 0;
	uint64_t band_ref_ms = 0;
	bool stride_known = false, said = false;

	while (svc.state == SVC_STREAMING) {
		uint32_t done = n;
		uint64_t now = mach_absolute_time();

		/* CAM3: the longest time between two looks at the CSID (a gap over a frame would merge two buffer-done events) */
		poll_max = MAX(poll_max, now - t_poll);
		t_poll = now;
		if (!cam_poll()) {
			if (cam.frames != 0 && cam_ms(t_last) >= svc.rearm) {
				svc.restarts++;
				if (!said) {
					said = true;
					say("svc: no buffer done for %llu ms after %u frames (sof %u eof %u): two addresses queued again\n",
					    cam_ms(t_last), cam.frames, cam.sof, cam.eof);
				}
				if (svc.trace && traced++ < 64) {
					absolutetime_to_nanoseconds(poll_max, &gap);
					say("svc: trace: re-arm %u after frame %u, %llu ms: sof +%u eof +%u since its buffer done; polls up to %llu us "
					    "apart\n", svc.restarts, cam.frames, cam_ms(t_done), cam.sof - sof0, cam.eof - eof0, gap / 1000);
				}
				svc_queue(n, n - 2);
				svc_queue(n, n - 2);
				t_last = mach_absolute_time();
			} else if (cam.frames == 0 && !said && cam_ms(cam.t_on) >= 1500) {
				said = true;
				say("svc: no frame within 1.5 s of stream-on (sof %u eof %u, receiver bits %#x)\n", cam.sof, cam.eof,
				    cam.rx_bits);
			}
			wait_us(500);
			continue;
		}
		if (cam_ms(cam.t_on) < 1 || (cam.frames != 0 && cam_ms(t_last) < 1)) {
			cam.stale++;                    /* a sensor frame takes 33 ms */
			continue;
		}
		if (cam.frames != 0) {
			/* CAM3: the gap since the last buffer done, binned (under 50, 50-99, 100-149, 150 ms and more) */
			uint32_t ms = (uint32_t)cam_ms(t_done);

			bins[MIN(ms / 50, 3u)]++;
			gap_max = MAX(gap_max, ms);
			if (svc.trace && ms >= 50 && traced++ < 64) {
				say("svc: trace: frame %u %u ms after the one before: sof +%u eof +%u\n", cam.frames + 1, ms,
				    cam.sof - sof0, cam.eof - eof0);
			}
		}
		sof0 = cam.sof;
		eof0 = cam.eof;
		t_last = t_done = mach_absolute_time();
		cam.frames++;
		/* the frame's buffer: the next in turn, or (after a slip) any other that was queued and is whole now */
		for (uint32_t k = 0; k < n && done == n; k++) {
			uint32_t b = (expect + k) % n;

			if (!svc.fresh[b] && cam_whole(b)) {
				done = b;
			}
		}
		if (svc.catchup && done != n) {
			/* CAM3 icecam_catchup=1: another whole buffer nobody announced = two buffer-done events seen as one poll's
			 * bit, so the write master took two addresses: it is given a second one now, not at the re-arm (looked for
			 * before the first one is queued: that one may be this very buffer, marked) */
			for (uint32_t k = 1; k < n; k++) {
				uint32_t b = (done + k) % n;

				if (!svc.fresh[b] && cam_whole(b)) {
					svc.caught++;
					svc_queue(done, n - 3);
					break;
				}
			}
		}
		svc_queue(done, n - 3);
		if (done == n) {
			svc.torn++;
			continue;
		}
		if (!stride_known) {
			/* the first whole frame says whether the lines are padded to 16 bytes (the rest is still the fill) */
			cam_fresh(cam_buffer(done), CAM_BUF_BYTES);
			if (cam_extent(cam_buffer(done), CAM_BUF_BYTES) > CAM_BPL * CAM_H) {
				cam.stride = CAM_BPL16;
			}
			stride_known = true;
			say("svc: the first frame %llu ms after stream-on, in buffer %u; the lines are %u bytes apart\n",
			    cam_ms(cam.t_on), done, cam.stride);
		}
		cam_fresh(cam_buffer(done), cam.stride * CAM_H);
		expect = (done + 1) % n;
		svc_announce(done);
		if (svc.seq % 6 == 0 && cam.ae == 1) {
			uint32_t g = cam_ae(cam.gain, svc_green(cam_buffer(done), cam.stride));

			if (g != cam.gain && cam_gain_write(&front, g)) {
				cam.gain = g;
			}
		} else if (svc.seq % 6 == 0 && cam.ae >= 2) {
			/* kit2-cam: exposure and gain (cam_ae2); the exposure first, each value kept only when its writes were acked */
			uint32_t g = cam.gain, e = cam.exp;

			/* S18-CAM: the half period in lines from the measured frame rate: SOF count and time of two readings
			 * 30+ frames apart, the first taken once the stream has settled (6 frames) */
			if (cam.band) {
				uint64_t now = cam_ms(cam.t_on);
				uint32_t fps;

				if (!band_ref_sof && svc.seq >= 6) {
					band_ref_sof = cam.sof;
					band_ref_ms = now;
				} else if (band_ref_sof && (fps = cam_fps_x100(band_ref_sof, band_ref_ms, cam.sof, now)) != 0 &&
				    fps >= 2500 && fps <= 3500 && (!band_fps || (fps > band_fps ? fps - band_fps : band_fps - fps) > 20)) {
					band_fps = fps;
					cam.band_lines = cam_band_lines(cam.band, fps);
					say("svc: anti-banding %u Hz: %u.%02u fps measured, half period %u lines, exposure %u\n", cam.band,
					    fps / 100, fps % 100, cam.band_lines, cam.exp);
				}
			}
			if (cam_ae2(&g, &e, svc_green(cam_buffer(done), cam.stride), cam.band_lines)) {
				if (e != cam.exp && cam_exp_write(&front, e)) {
					cam.exp = e;
					exp_moves++;
					exp_min = MIN(exp_min, e);
				}
				if (g != cam.gain && cam_gain_write(&front, g)) {
					cam.gain = g;
				}
			}
		}
	}
	say("svc: stream: %u frames announced of %u buffer-done events, %u not whole, %u stale, %u restarts, in %llu ms; sof "
	    "%u eof %u; receiver bits %#x, rdi0 bits %#x; gain %u/128\n", svc.seq, cam.frames, svc.torn, cam.stale, svc.restarts,
	    cam_ms(cam.t_on), cam.sof, cam.eof, cam.rx_bits, cam.rdi_bits, cam.gain);
	say("svc: auto exposure %u: exposure %u lines at the end, %u changes, shortest %u\n", cam.ae, cam.exp, exp_moves,
	    exp_moves ? exp_min : cam.exp);
	say("svc: anti-banding %u Hz: half period %u lines, measured %u.%02u fps, exposure %s a whole number of them; pll "
	    "reset %u\n", cam.band, cam.band_lines, band_fps / 100, band_fps % 100,
	    cam.band_lines && cam.exp >= cam.band_lines && cam.exp % cam.band_lines == 0 ? "is" : "is NOT", cam.pllreset);
	absolutetime_to_nanoseconds(poll_max, &gap);
	say("svc: frame gaps: %u under 50 ms, %u 50-99, %u 100-149, %u 150+, longest %u ms; polls up to %llu us apart; %u "
	    "buffers, re-arm %u ms, %u caught up\n", bins[0], bins[1], bins[2], bins[3], gap_max, gap / 1000, n, svc.rearm,
	    svc.caught);
	(void)cam_smmu_fault("after the stream");
}

/* QEMU: eight colour bars that move, as the sensor would send them (BGGR, MIPI-packed, the lines 2048 bytes apart) */
static void
svc_model_run(void)
{
	static const uint8_t bars[8][3] = { { 235, 235, 235 }, { 41, 235, 235 }, { 235, 235, 41 }, { 41, 235, 41 },
					    { 235, 41, 235 }, { 41, 41, 235 }, { 235, 41, 41 }, { 16, 16, 16 } };  /* B G R */

	cam.stride = CAM_BPL16;
	while (svc.state == SVC_STREAMING) {
		uint32_t b = cam.frames % svc.nbufs;
		uint8_t *p = cam_buffer(b);

		svc.fresh[b] = false;
		for (uint32_t g = 0; g < CAM_W / 4; g++) {
			const uint8_t *c = bars[((g + cam.frames * 2) % (CAM_W / 4)) * 8 / (CAM_W / 4)];
			uint8_t *e = p + g * 5, *o = e + cam.stride;

			e[0] = e[2] = c[0];
			e[1] = e[3] = o[0] = o[2] = c[1];
			o[1] = o[3] = c[2];
			e[4] = o[4] = 0;
		}
		for (uint32_t y = 2; y < CAM_H; y++) {
			memcpy(p + (uint64_t)y * cam.stride, p + (y & 1) * cam.stride, CAM_BPL);
		}
		cam.frames++;
		svc_announce(b);
		delay_for_interval(33, NSEC_PER_MSEC);
	}
	say("svc: pattern stream: %u frames announced\n", svc.seq);
}

static void
svc_thread(__unused void *parameter, __unused wait_result_t result)
{
	int r = 1;

	/* the platform expert may not be there yet when the BSD side starts */
	for (unsigned t = 0; t < 300 && r == 1; t++) {
		r = iceland_camera_publish(svc.nbufs * CAM_BUF_BYTES, &cam.buf);
		if (r == 1) {
			delay_for_interval(200, NSEC_PER_MSEC);
		}
	}
	if (r != 0 || cam.buf == 0) {
		say("svc: IcelandCamera NOT published (%d)\n", r);
		return;
	}
	say("svc: IcelandCamera published: %u buffers of %u MB at %#llx%s\n", svc.nbufs, CAM_BUF_BYTES >> 20,
	    (uint64_t)kvtophys(cam.buf), svc.model ? "; not the Pad (QEMU): a pattern, no camera hardware" : "");
	lck_mtx_lock(&svc_lock);
	svc.published = true;
	for (;;) {
		bool ok;

		while (svc.state != SVC_STARTING) {
			(void)msleep(&svc.users, &svc_lock, PZERO, "icecam", NULL);
		}
		svc.seq = svc.restarts = svc.torn = svc.waits = svc.behind = svc.caught = 0;
		lck_mtx_unlock(&svc_lock);
		bzero(svc.fresh, sizeof(svc.fresh));
		bzero(svc.aseq, sizeof(svc.aseq));
		cam_defaults(svc.nbufs);
		say("svc: session %u: start (%s)\n", svc.sessions + 1, svc.model ? "pattern" : "front SC820CS, 1632x1224 RAW10");
		ok = svc.model || svc_hw_up();
		lck_mtx_lock(&svc_lock);
		/* a user that gave up while the camera came up leaves a stream nobody wants: it goes down at once */
		svc.state = !ok ? SVC_FAILED : svc.users != 0 ? SVC_STREAMING : SVC_STOPPING;
		wakeup(&svc.state);
		if (!ok) {
			say("svc: session %u: NOT started\n", svc.sessions + 1);
			continue;
		}
		svc.sessions++;
		lck_mtx_unlock(&svc_lock);
		say("svc: session %u: streaming\n", svc.sessions);
		if (svc.model) {
			svc_model_run();
		} else {
			svc_hw_run();
			svc_hw_down();
		}
		say("svc: session %u: down\n", svc.sessions);
		if (svc.trace) {
			say("svc: trace: %u client waits, %u found the client a frame or more behind\n", svc.waits, svc.behind);
		}
		lck_mtx_lock(&svc_lock);
		svc.state = SVC_IDLE;
		wakeup(&svc.state);
		wakeup(&svc.seq);
	}
}

/* 0 = streaming; EIO: the camera did not come up; ETIMEDOUT; ENXIO: no service */
int
iceland_camera_start(void)
{
	bool asked = false;
	int error = 0;

	lck_mtx_lock(&svc_lock);
	if (!svc.published) {
		lck_mtx_unlock(&svc_lock);
		return ENXIO;
	}
	svc.users++;
	while (svc.state != SVC_STREAMING) {
		if (svc.state == SVC_IDLE || (svc.state == SVC_FAILED && !asked)) {
			asked = true;
			svc.state = SVC_STARTING;
			wakeup(&svc.users);
		} else if (svc.state == SVC_FAILED) {
			error = EIO;
		}
		if (error == 0 && !svc_sleep(&svc.state, 15000)) {
			error = ETIMEDOUT;
		}
		if (error != 0) {
			svc.users--;
			break;
		}
	}
	lck_mtx_unlock(&svc_lock);
	return error;
}

/* one user less; the last one's call returns when the camera is down (or after 5 s) */
void
iceland_camera_stop(void)
{
	lck_mtx_lock(&svc_lock);
	if (svc.users != 0 && --svc.users == 0 && svc.state == SVC_STREAMING) {
		svc.state = SVC_STOPPING;
		wakeup(&svc.seq);
		while (svc.state == SVC_STOPPING && svc_sleep(&svc.state, 5000)) {
		}
	}
	lck_mtx_unlock(&svc_lock);
}

/* 0 = a frame newer than last_seq is in out; 1 = none within the time; 2 = no stream */
int
iceland_camera_wait(uint32_t last_seq, uint32_t timeout_ms, uint64_t out[8])
{
	int r = 0;

	lck_mtx_lock(&svc_lock);
	/* CAM3: the hand-off seen from here: a client asking after `last_seq` while a newer one than the next is out */
	svc.waits++;
	svc.behind += last_seq != 0 && svc.seq > last_seq + 1;
	while (r == 0 && (svc.state != SVC_STREAMING || svc.seq == last_seq || svc.seq == 0)) {
		if (svc.state != SVC_STREAMING) {
			r = 2;
		} else if (!svc_sleep(&svc.seq, timeout_ms)) {
			r = 1;
		}
	}
	if (r == 0) {
		out[0] = svc.seq;
		out[1] = svc.index;
		out[2] = CAM_W;
		out[3] = CAM_H;
		out[4] = cam.stride;
		out[5] = cam.gain;
		out[6] = cam.exp;
		out[7] = svc.stamp;
	}
	lck_mtx_unlock(&svc_lock);
	return r;
}

/* state, width, height, the lines' distance, a buffer's bytes, the buffers, the newest sequence, the users */
void
iceland_camera_info(uint64_t out[8])
{
	lck_mtx_lock(&svc_lock);
	out[0] = svc.state;
	out[1] = CAM_W;
	out[2] = CAM_H;
	out[3] = cam.stride > CAM_BPL ? cam.stride : CAM_BPL16;
	out[4] = CAM_BUF_BYTES;
	out[5] = svc.nbufs;
	out[6] = svc.state == SVC_STREAMING ? svc.seq : 0;
	out[7] = svc.users;
	lck_mtx_unlock(&svc_lock);
}

/* a line of the userland's in the kernel log (at most 20 a second); kind SVC_NOTE_OPEN is the user client's own */
#define SVC_NOTE_OPEN           ~0ull
#define SVC_NOTE_GIVES          ~1ull           /* a: 0 the stop call, 1 the close, 2 a termination, 3 the release */
void
iceland_camera_note(int pid, uint64_t kind, uint64_t a, uint64_t b)
{
	static const char *const what[] = { "cmio start, pattern", "cmio client pid", "cmio stream start, pattern",
		                            "cmio frames served, kernel seq", "cmio stream stop: served, torn",
		                            "cmio failure", "host activation: step, code", "probe: devices, ours listed",
		                            "probe frames, status", "probe session: frames, torn", "probe session end: why, attempts",
		                            "probe fps x100, pictures" };
	static uint64_t second;
	static uint32_t count;
	uint64_t now;

	absolutetime_to_nanoseconds(mach_absolute_time(), &now);
	now /= NSEC_PER_SEC;
	if (now != second) {
		second = now;
		count = 0;
	}
	if (count++ >= 20) {
		return;
	}
	if (kind == SVC_NOTE_OPEN) {
		say("svc: client pid %d opened\n", pid);
	} else if (kind == SVC_NOTE_GIVES) {
		static const char *const how[] = { "its stop call", "its close", "a termination", "its release" };

		say("svc: client pid %d gives the stream back: %s\n", pid, how[a & 3]);
	} else {
		say("svc: note pid %d: %s: %llu %llu\n", pid, kind < sizeof(what) / sizeof(what[0]) ? what[kind] : "?", a, b);
	}
}

static void
svc_init(void)
{
	thread_t thread;
	uint32_t m = 0, bcm, phyrst;
	bool any;

	svc.model = kIcelandQemuVirt != 0;
	/* CAM3's words (the boot-args do not change: read once); a line only when one of them is on the line. icecam_cam3=<bits>
	 * is the line-length form (the test line has ~90 B left): 0x1 icecam_bcm=2, 0x2 icecam_phyrst=1, 0x4 icecam_trace=1,
	 * 0x8 icecam_catchup=1, 0x10 icecam_bufs=6, 0x20 icecam_rearm=70 (63 = all); a word of its own wins over its bit */
	any = PE_parse_boot_argn("icecam_cam3", &m, sizeof(m));
	bcm = (m & 1) ? 2 : 0;
	phyrst = (m >> 1) & 1;
	svc.trace = (m >> 2) & 1;
	svc.catchup = (m >> 3) & 1;
	svc.nbufs = (m & 0x10) ? SVC_BUFS_MAX : SVC_BUFS;
	svc.rearm = (m & 0x20) ? 70 : 150;
	if (any | PE_parse_boot_argn("icecam_bufs", &svc.nbufs, sizeof(svc.nbufs)) |
	    PE_parse_boot_argn("icecam_rearm", &svc.rearm, sizeof(svc.rearm)) |
	    PE_parse_boot_argn("icecam_trace", &svc.trace, sizeof(svc.trace)) |
	    PE_parse_boot_argn("icecam_catchup", &svc.catchup, sizeof(svc.catchup)) |
	    PE_parse_boot_argn("icecam_bcm", &bcm, sizeof(bcm)) | PE_parse_boot_argn("icecam_phyrst", &phyrst, sizeof(phyrst))) {
		svc.nbufs = MIN(MAX(svc.nbufs, SVC_BUFS), SVC_BUFS_MAX);
		svc.rearm = MIN(MAX(svc.rearm, 50u), 1000u);
		say("svc: CAM3 words (icecam_cam3 %#x): bufs %u, re-arm %u ms, trace %u, catch-up %u, bcm %u, phyrst %u\n", m,
		    svc.nbufs, svc.rearm, svc.trace, svc.catchup, bcm, phyrst);
	}
	if (kernel_thread_start(svc_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}
