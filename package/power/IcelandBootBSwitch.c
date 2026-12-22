/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* OnePlus Pad 3 Pro (OPD2513 / SM8850P) Safe LUN4 boot_b Switch Device (/dev/iceland_bootb).
 *
 * Exposes a root-only (0600) character device strictly bounded to UFS LUN 4 "boot_b"
 * (verified dynamically against LUN 4 GPT: LBA 379830..404405, 96.0 MiB).
 *
 * Safety invariants:
 *   1. Root-only (UID 0) open; never registered as a BSD block disk (invisible to diskarbitrationd).
 *   2. open() verifies LUN 4 GPT "boot_b" exact LBA bounds before allowing any I/O.
 *   3. write() requires 4096-byte aligned offset & length, strictly within 96 MiB.
 *   4. write() at offset 0 MUST carry a valid Android boot image header ("ANDROID!" + header_version == 4);
 *      writes at offset > 0 are rejected unless a valid header was written at offset 0 in this open session.
 *   5. Every write uses FUA=1; close() after any write issues SCSI SYNCHRONIZE CACHE(10) on LUN 4.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/conf.h>
#include <sys/errno.h>
#include <sys/fcntl.h>
#include <sys/kauth.h>
#include <sys/proc.h>
#include <sys/uio.h>
#include <kern/locks.h>
#include <kern/thread.h>
#include <miscfs/devfs/devfs.h>
#include <stdint.h>
#include <string.h>

extern kern_return_t thread_terminate(thread_t);

extern int  opd_ufs_bootb_init(uint64_t *out_first_lba, uint64_t *out_blocks);
extern int  opd_ufs_bootb_read(uint64_t rel_lba, uint32_t sectors, void *dst);
extern int  opd_ufs_bootb_write(uint64_t rel_lba, uint32_t sectors, const void *src, int fua);
extern int  opd_ufs_bootb_sync(void);
extern int  native_ufs_part_read(uint32_t lun, uint64_t abs_lba, uint32_t sectors, void *dst);
extern void iceland_ufs_io_lock(void) __attribute__((weak_import));
extern void iceland_ufs_io_unlock(void) __attribute__((weak_import));

#define BOOTB_SECTOR_BYTES  4096ULL
#define BOOTB_MAX_SECS      28U
#define BOOTB_BUF_BYTES     (BOOTB_MAX_SECS * BOOTB_SECTOR_BYTES) /* 112 KiB */
#define BOOTB_DEV_NAME      "iceland_bootb"
#define SDAGPT_DEV_NAME     "iceland_sdagpt"
#define SDA_TOTAL_SECS      124444672ULL
#define SDAGPT_SECS         16ULL /* 0..7 = primary LBA 0..7, 8..15 = backup LBA (N-8)..(N-1) */

static LCK_GRP_DECLARE(g_bootb_lck_grp, "iceland-bootb");
static LCK_MTX_DECLARE(g_bootb_lock, &g_bootb_lck_grp);

static uint8_t  g_bootb_buf[BOOTB_BUF_BYTES] __attribute__((aligned(4096)));
static int      g_bootb_major = -1;
static void    *g_bootb_node = NULL;
static void    *g_sdagpt_node = NULL;
static int      g_bootb_open_cnt = 0;
static uint64_t g_bootb_first_lba = 0;
static uint64_t g_bootb_blocks = 0;
static int      g_bootb_header_ok = 0;
static int      g_bootb_dirty = 0;
static uint64_t g_bootb_written_bytes = 0;
static int      g_bootb_wait_chan = 0;

static inline void bootb_ufs_lock(void) {
    if (iceland_ufs_io_lock) iceland_ufs_io_lock();
}
static inline void bootb_ufs_unlock(void) {
    if (iceland_ufs_io_unlock) iceland_ufs_io_unlock();
}

static int
bootb_open(dev_t dev, int flags __unused, int devtype __unused, struct proc *p __unused)
{
    if (kauth_cred_getuid(kauth_cred_get()) != 0) {
        return EPERM;
    }
    if (minor(dev) == 1) {
        return 0; /* read-only /dev/iceland_sdagpt */
    }
    lck_mtx_lock(&g_bootb_lock);
    if (g_bootb_open_cnt > 0) {
        lck_mtx_unlock(&g_bootb_lock);
        return EBUSY;
    }
    uint64_t first = 0, blocks = 0;
    bootb_ufs_lock();
    int rc = opd_ufs_bootb_init(&first, &blocks);
    bootb_ufs_unlock();
    if (rc != 0 || blocks == 0) {
        lck_mtx_unlock(&g_bootb_lock);
        printf("[bootb] open rejected: LUN4 boot_b GPT verification failed (rc=%d)\n", rc);
        return ENXIO;
    }
    g_bootb_first_lba = first;
    g_bootb_blocks = blocks;
    g_bootb_header_ok = 0;
    g_bootb_dirty = 0;
    g_bootb_written_bytes = 0;
    g_bootb_open_cnt = 1;
    lck_mtx_unlock(&g_bootb_lock);
    return 0;
}

static int
bootb_close(dev_t dev, int flags __unused, int devtype __unused, struct proc *p __unused)
{
    if (minor(dev) == 1) {
        return 0;
    }
    lck_mtx_lock(&g_bootb_lock);
    if (g_bootb_dirty) {
        bootb_ufs_lock();
        int src = opd_ufs_bootb_sync();
        bootb_ufs_unlock();
        printf("[bootb] wrote %llu bytes to LUN4 boot_b (first=%llu) sync_rc=%d\n",
               (unsigned long long)g_bootb_written_bytes,
               (unsigned long long)g_bootb_first_lba, src);
    }
    g_bootb_header_ok = 0;
    g_bootb_dirty = 0;
    g_bootb_written_bytes = 0;
    g_bootb_open_cnt = 0;
    lck_mtx_unlock(&g_bootb_lock);
    return 0;
}

static int
bootb_read(dev_t dev, struct uio *uio, int ioflag __unused)
{
    lck_mtx_lock(&g_bootb_lock);
    if (minor(dev) == 1) {
        const uint64_t total_bytes = SDAGPT_SECS * BOOTB_SECTOR_BYTES;
        int err = 0;
        while (uio_resid(uio) > 0) {
            off_t off = uio_offset(uio);
            if (off < 0 || (uint64_t)off >= total_bytes) break;
            uint64_t uoff = (uint64_t)off;
            uint64_t sec_idx = uoff / BOOTB_SECTOR_BYTES;
            uint64_t sec_off = uoff & (BOOTB_SECTOR_BYTES - 1ULL);
            uint64_t want = (uint64_t)uio_resid(uio);
            uint64_t avail = BOOTB_SECTOR_BYTES - sec_off;
            if (want > avail) want = avail;
            uint64_t abs_lba = (sec_idx < 8ULL) ? sec_idx : (SDA_TOTAL_SECS - 8ULL + (sec_idx - 8ULL));
            bootb_ufs_lock();
            int ok = native_ufs_part_read(0U, abs_lba, 1U, g_bootb_buf);
            bootb_ufs_unlock();
            if (!ok) { err = EIO; break; }
            err = uiomove((caddr_t)(g_bootb_buf + sec_off), (int)want, uio);
            if (err != 0) break;
        }
        lck_mtx_unlock(&g_bootb_lock);
        return err;
    }
    const uint64_t total_bytes = g_bootb_blocks * BOOTB_SECTOR_BYTES;
    int err = 0;

    while (uio_resid(uio) > 0) {
        off_t off = uio_offset(uio);
        if (off < 0 || (uint64_t)off >= total_bytes) {
            break; /* EOF */
        }
        uint64_t uoff = (uint64_t)off;
        uint64_t sec_off = uoff & (BOOTB_SECTOR_BYTES - 1ULL);
        uint64_t rel_lba = uoff / BOOTB_SECTOR_BYTES;
        uint64_t avail = total_bytes - uoff;
        uint64_t want = (uint64_t)uio_resid(uio);
        if (want > avail) want = avail;

        uint64_t max_from_buf = BOOTB_BUF_BYTES - sec_off;
        if (want > max_from_buf) want = max_from_buf;

        uint32_t secs = (uint32_t)((sec_off + want + BOOTB_SECTOR_BYTES - 1ULL) / BOOTB_SECTOR_BYTES);
        if (secs == 0 || rel_lba + secs > g_bootb_blocks) {
            err = EIO;
            break;
        }
        bootb_ufs_lock();
        int rrc = opd_ufs_bootb_read(rel_lba, secs, g_bootb_buf);
        bootb_ufs_unlock();
        if (rrc != 0) {
            err = EIO;
            break;
        }
        err = uiomove((caddr_t)(g_bootb_buf + sec_off), (int)want, uio);
        if (err != 0) {
            break;
        }
    }

    lck_mtx_unlock(&g_bootb_lock);
    return err;
}

static int
bootb_write(dev_t dev, struct uio *uio, int ioflag __unused)
{
    if (minor(dev) == 1) {
        return EROFS;
    }
    lck_mtx_lock(&g_bootb_lock);
    const uint64_t total_bytes = g_bootb_blocks * BOOTB_SECTOR_BYTES;
    int err = 0;

    while (uio_resid(uio) > 0) {
        off_t off = uio_offset(uio);
        uint64_t resid = (uint64_t)uio_resid(uio);
        if (off < 0 ||
            ((uint64_t)off & (BOOTB_SECTOR_BYTES - 1ULL)) != 0ULL ||
            (resid & (BOOTB_SECTOR_BYTES - 1ULL)) != 0ULL) {
            printf("[bootb] write rejected: unaligned off=%lld len=%llu (must be 4096B aligned)\n",
                   (long long)off, (unsigned long long)resid);
            err = EINVAL;
            break;
        }
        uint64_t uoff = (uint64_t)off;
        if (uoff >= total_bytes || resid > total_bytes - uoff) {
            printf("[bootb] write rejected: out of bounds off=%llu len=%llu max=%llu\n",
                   (unsigned long long)uoff, (unsigned long long)resid, (unsigned long long)total_bytes);
            err = ENOSPC;
            break;
        }
        if (uoff > 0 && !g_bootb_header_ok) {
            printf("[bootb] write rejected: offset %llu without prior valid ANDROID! v4 header at 0\n",
                   (unsigned long long)uoff);
            err = EINVAL;
            break;
        }
        uint64_t chunk = resid > BOOTB_BUF_BYTES ? BOOTB_BUF_BYTES : resid;
        uint32_t secs = (uint32_t)(chunk / BOOTB_SECTOR_BYTES);
        uint64_t rel_lba = uoff / BOOTB_SECTOR_BYTES;

        err = uiomove((caddr_t)g_bootb_buf, (int)chunk, uio);
        if (err != 0) {
            break;
        }
        if (uoff == 0) {
            uint32_t hdr_ver = 0;
            memcpy(&hdr_ver, g_bootb_buf + 40, sizeof(hdr_ver));
            if (memcmp(g_bootb_buf, "ANDROID!", 8) != 0 || hdr_ver != 4U) {
                printf("[bootb] write rejected: invalid boot header (magic!=ANDROID! or ver=%u!=4)\n", hdr_ver);
                err = EINVAL;
                break;
            }
            g_bootb_header_ok = 1;
        }
        bootb_ufs_lock();
        int wrc = opd_ufs_bootb_write(rel_lba, secs, g_bootb_buf, 1);
        bootb_ufs_unlock();
        if (wrc != 0) {
            printf("[bootb] UFS write failed at rel_lba=%llu secs=%u rc=%d\n",
                   (unsigned long long)rel_lba, secs, wrc);
            err = EIO;
            break;
        }
        g_bootb_dirty = 1;
        g_bootb_written_bytes += chunk;
    }

    lck_mtx_unlock(&g_bootb_lock);
    return err;
}

static const struct cdevsw g_bootb_cdevsw = {
    .d_open       = bootb_open,
    .d_close      = bootb_close,
    .d_read       = bootb_read,
    .d_write      = bootb_write,
    .d_ioctl      = eno_ioctl,
    .d_stop       = eno_stop,
    .d_reset      = eno_reset,
    .d_ttys       = NULL,
    .d_select     = eno_select,
    .d_mmap       = eno_mmap,
    .d_strategy   = eno_strat,
    .d_reserved_1 = eno_getc,
    .d_reserved_2 = eno_putc,
    .d_type       = 0,
};

static int
bootb_make_node(void)
{
    lck_mtx_lock(&g_bootb_lock);
    if (g_bootb_major < 0) {
        g_bootb_major = cdevsw_add(-1, &g_bootb_cdevsw);
    }
    if (g_bootb_major >= 0 && g_bootb_node == NULL) {
        g_bootb_node = devfs_make_node(makedev(g_bootb_major, 0),
                                       DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0600,
                                       BOOTB_DEV_NAME);
    }
    if (g_bootb_major >= 0 && g_sdagpt_node == NULL) {
        g_sdagpt_node = devfs_make_node(makedev(g_bootb_major, 1),
                                        DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0400,
                                        SDAGPT_DEV_NAME);
    }
    int made = (g_bootb_node != NULL) ? 1 : 0;
    lck_mtx_unlock(&g_bootb_lock);
    return made;
}

static void
bootb_node_thread(void *ctx __unused, wait_result_t res __unused)
{
    unsigned tries = 0;
    while (!bootb_make_node() && ++tries < 600) {
        struct timespec pause = { 0, 100 * 1000 * 1000 };
        (void)msleep(&g_bootb_wait_chan, NULL, PZERO, "bootbnode", &pause);
    }
    printf("[bootb] /dev/%s %s after %u waits (major=%d)\n",
           BOOTB_DEV_NAME, g_bootb_node ? "registered" : "FAILED", tries, g_bootb_major);
    thread_terminate(current_thread());
}

void
iceland_bootb_probe(void)
{
    static volatile uint32_t started = 0;
    if (__atomic_exchange_n(&started, 1U, __ATOMIC_ACQ_REL)) {
        return;
    }
    thread_t th = NULL;
    if (kernel_thread_start(bootb_node_thread, NULL, &th) == KERN_SUCCESS) {
        thread_deallocate(th);
    }
}
