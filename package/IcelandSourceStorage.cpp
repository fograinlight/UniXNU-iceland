// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPD2513 12+256: retain the SHNGROOT reader ABI for linkage only.
// No dedicated volume exists on the stock layout. No persistent store,
// writable Extra volume, log timer, or root provider is published here.
#include <IOKit/IOLib.h>
#include <IOKit/IOBSD.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSIterator.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSSymbol.h>
#include <libkern/crypto/sha2.h>
#include <kern/clock.h>
#include <kern/thread_call.h>
#include <pexpert/pexpert.h>
#include <sys/param.h>
#include <string.h>
#include "IcelandUfsApi.h"

#ifndef ICELAND_OS_VOLUME_UUID
#define ICELAND_OS_VOLUME_UUID "84581E99-85BE-4957-AC53-2947E887B3E4"
#endif
#ifndef ICELAND_OS_IMAGE_SHA256
#define ICELAND_OS_IMAGE_SHA256 "40d8282eb8650da9b4d7437a981764c48d47ee4bdc5b8b362248f25ecbce0e70"
#endif
#ifndef ICELAND_SYSTEMOS_VOLUME_UUID
#define ICELAND_SYSTEMOS_VOLUME_UUID "6678E466-2F88-4C56-9408-DC7361BAA0BA"
#endif
#ifndef ICELAND_SYSTEMOS_IMAGE_SHA256
#define ICELAND_SYSTEMOS_IMAGE_SHA256 "14330ed990fe7022114b10718f4defe3049d49b6e5d52fd3ac71a487541cd1f3"
#endif
#ifndef ICELAND_APP_VOLUME_UUID
#define ICELAND_APP_VOLUME_UUID "F2AEA010-C8EB-4AF8-92A9-4B90781CD668"
#endif
#ifndef ICELAND_APP_IMAGE_SHA256
#define ICELAND_APP_IMAGE_SHA256 "797bb1e07e354e80e75d3be2658d8f586b343dbdc05cb93cb880e772ab0d23d1"
#endif

extern "C" {
extern void __GLOBAL__sub_I_IOBlockStorageDevice_cpp(void) __asm__("__GLOBAL__sub_I_IOBlockStorageDevice.cpp");
extern void __GLOBAL__sub_I_IcelandUfs_cpp(void)           __asm__("__GLOBAL__sub_I_IcelandUfs.cpp");
extern void __GLOBAL__sub_I_NativeRamBlock_cpp(void)       __asm__("__GLOBAL__sub_I_NativeRamBlock.cpp");

/* Expected sizeof(IOBlockStorageDevice) compiled with TARGET_OS_OSX=1 (generated header) */
extern const uint32_t iceland_expected_ioblockstoragedevice_size;
}

namespace {

static const OSMetaClass *g_storage_parent = nullptr;
static IOLock *g_ufs_io_lock = nullptr;
static bool g_storage_started = false;
static uint64_t g_unixnu_first_lba = 0;
static uint64_t g_unixnu_last_lba = 0;
static uint64_t g_unixnu_total_sectors = 0;
static thread_call_t g_hb_call = nullptr;
static uint32_t g_hb_ticks = 0;
static uint32_t g_auto_reboot_secs = 0;

static bool parse_hex32(const char *hex, uint8_t out[32])
{
    if (!hex || strlen(hex) != 64) {
        return false;
    }
    for (unsigned i = 0; i < 32; ++i) {
        auto nib = [](char c) -> int {
            if (c >= '0' && c <= '9') return c - '0';
            if (c >= 'a' && c <= 'f') return c - 'a' + 10;
            if (c >= 'A' && c <= 'F') return c - 'A' + 10;
            return -1;
        };
        int hi = nib(hex[2 * i]), lo = nib(hex[2 * i + 1]);
        if (hi < 0 || lo < 0) return false;
        out[i] = static_cast<uint8_t>((hi << 4) | lo);
    }
    return true;
}

static uint32_t rd_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint64_t rd_le64(const uint8_t *p)
{
    return (uint64_t)rd_le32(p) | ((uint64_t)rd_le32(p + 4) << 32);
}

static void heartbeat_tick(thread_call_param_t, thread_call_param_t)
{
    g_hb_ticks++;
    uint32_t elapsed = g_hb_ticks;

    // Only flush UFS every 5s and strictly while holding g_ufs_io_lock so we never
    // race with APFS/IcelandUfs DMA transactions on the UFS UTRL slot.
    if ((elapsed % 5u) == 0u) {
        if (!g_ufs_io_lock || IOLockTryLock(g_ufs_io_lock)) {
            char tag[48];
            snprintf(tag, sizeof(tag), "xnu-alive-%us", elapsed);
            opd2513_ufs_heartbeat_flush(tag);
            if (g_ufs_io_lock) {
                IOLockUnlock(g_ufs_io_lock);
            }
        }
    }

    if (g_auto_reboot_secs > 0 && elapsed >= g_auto_reboot_secs) {
        bool locked = (!g_ufs_io_lock || IOLockTryLock(g_ufs_io_lock));
        opd2513_psci_reset_now("auto-reboot-timeout");
        if (locked && g_ufs_io_lock) {
            IOLockUnlock(g_ufs_io_lock);
        }
        return;
    }

    if (g_hb_call) {
        uint64_t deadline = 0;
        clock_interval_to_deadline(1, kSecondScale, &deadline);
        thread_call_enter_delayed(g_hb_call, deadline);
    }
}

static int verified_volume_query(dev_t device, const char *expectedUUID, uint8_t manifestDigest[48])
{
    OSDictionary *matching = IOService::serviceMatching("IOMedia");
    OSDictionary *properties = OSDictionary::withCapacity(2);
    OSNumber *mjr = OSNumber::withNumber(static_cast<unsigned>(major(static_cast<uint32_t>(device))), 32);
    OSNumber *mnr = OSNumber::withNumber(static_cast<unsigned>(minor(static_cast<uint32_t>(device))), 32);
    if (!matching || !properties || !mjr || !mnr) {
        OSSafeReleaseNULL(mnr);
        OSSafeReleaseNULL(mjr);
        OSSafeReleaseNULL(properties);
        OSSafeReleaseNULL(matching);
        return 0;
    }
    bool ready = properties->setObject(kIOBSDMajorKey, mjr) &&
                 properties->setObject(kIOBSDMinorKey, mnr) &&
                 matching->setObject("IOPropertyMatch", properties);
    mnr->release();
    mjr->release();
    properties->release();
    OSIterator *iterator = ready ? IOService::getMatchingServices(matching) : nullptr;
    matching->release();
    if (!iterator) {
        return 0;
    }
    bool authenticated = false;
    unsigned matches = 0;
    while (OSObject *object = iterator->getNextObject()) {
        IOService *media = OSDynamicCast(IOService, object);
        if (!media) continue;
        if (++matches != 1) {
            authenticated = false;
            break;
        }
        OSString *uuid = OSDynamicCast(OSString, media->getProperty("UUID"));
        if (!uuid || uuid->getLength() != 36 ||
            (expectedUUID && strcmp(expectedUUID, uuid->getCStringNoCopy()) != 0)) {
            continue;
        }
        unsigned depth = 0;
        for (IOService *provider = media; provider && depth < 64; provider = provider->getProvider(), ++depth) {
            int res = iceland_ufs_window_authenticates(provider, uuid->getCStringNoCopy(), manifestDigest);
            if (res >= 0) {
                authenticated = (res == 1);
                break;
            }
        }
    }
    iterator->release();
    if (!authenticated || matches != 1) {
        IOLog("IcelandUfs: verified_volume_query(dev=0x%x, expected=%s) FAILED matches=%u auth=%d\n",
              static_cast<unsigned>(device), expectedUUID ? expectedUUID : "*", matches, authenticated ? 1 : 0);
        if (manifestDigest) bzero(manifestDigest, SHA384_DIGEST_LENGTH);
        return 0;
    }
    return 1;
}

} // namespace

extern "C" {

void iceland_ufs_io_lock(void)
{
    if (g_ufs_io_lock) {
        IOLockLock(g_ufs_io_lock);
    }
}

void iceland_ufs_io_unlock(void)
{
    if (g_ufs_io_lock) {
        IOLockUnlock(g_ufs_io_lock);
    }
}

const OSMetaClass *native_source_storage_parent(void)
{
    return g_storage_parent;
}

/* --- Verified Root / SystemOS / App authorization hooks expected by XNU patches --- */
int native_verified_block_root_authorized(dev_t device)
{
    return verified_volume_query(device, nullptr, nullptr);
}

int native_verified_block_manifest_sha384(dev_t device, const char *uuid, uint8_t digest[48])
{
    if (!digest) return 0;
    bzero(digest, SHA384_DIGEST_LENGTH);
    if (!uuid || strlen(uuid) != 36) return 0;
    return verified_volume_query(device, uuid, digest);
}

int native_verified_block_volume_device(const char *uuid, dev_t *device, char *path, size_t size)
{
    if (!uuid || !device || !path || size < 6 || strlen(uuid) != 36) return 0;
    *device = NODEV;
    path[0] = 0;

    /* Wait up to 15s for asynchronous AppleAPFSContainerScheme matching to publish IOMedia + BSD name */
    for (unsigned attempt = 0; attempt < 150; ++attempt) {
        OSDictionary *matching = IOService::serviceMatching("IOMedia");
        OSDictionary *properties = OSDictionary::withCapacity(1);
        OSString *wanted = OSString::withCString(uuid);
        if (!matching || !properties || !wanted) {
            OSSafeReleaseNULL(wanted);
            OSSafeReleaseNULL(properties);
            OSSafeReleaseNULL(matching);
            return 0;
        }
        bool ready = properties->setObject("UUID", wanted) && matching->setObject("IOPropertyMatch", properties);
        wanted->release();
        properties->release();
        OSIterator *iterator = ready ? IOService::getMatchingServices(matching) : nullptr;
        matching->release();
        if (!iterator) {
            IOSleep(100);
            continue;
        }
        unsigned matches = 0;
        bool authenticated = false;
        dev_t candidate = NODEV;
        char candidatePath[64] = {};
        while (OSObject *object = iterator->getNextObject()) {
            IOService *media = OSDynamicCast(IOService, object);
            if (!media) continue;
            if (++matches != 1) {
                authenticated = false;
                break;
            }
            OSString *identity = OSDynamicCast(OSString, media->getProperty("UUID"));
            OSString *name = OSDynamicCast(OSString, media->getProperty(kIOBSDNameKey));
            OSNumber *mjr = OSDynamicCast(OSNumber, media->getProperty(kIOBSDMajorKey));
            OSNumber *mnr = OSDynamicCast(OSNumber, media->getProperty(kIOBSDMinorKey));
            if (!identity || strcmp(identity->getCStringNoCopy(), uuid) != 0 || !name || !mjr || !mnr ||
                !name->getLength() || name->getLength() >= sizeof(candidatePath) - 6 || name->getLength() >= size - 6 ||
                mjr->unsigned64BitValue() > 255 || mnr->unsigned64BitValue() > 0xffffff) {
                continue;
            }
            candidate = static_cast<dev_t>(makedev(mjr->unsigned32BitValue(), mnr->unsigned32BitValue()));
            if (!native_verified_block_root_authorized(candidate)) continue;
            snprintf(candidatePath, sizeof(candidatePath), "/dev/%s", name->getCStringNoCopy());
            authenticated = true;
        }
        iterator->release();
        if (authenticated && matches == 1) {
            *device = candidate;
            strlcpy(path, candidatePath, size);
            IOLog("IcelandUfs: volume_device(%s) -> %s (dev=0x%x) after %u ms\n",
                  uuid, candidatePath, static_cast<unsigned>(candidate), attempt * 100U);
            return 1;
        }
        IOSleep(100);
    }
    IOLog("IcelandUfs: volume_device(%s) TIMED OUT after 15000 ms\n", uuid);
    return 0;
}

/* NativeRamBlock hooks. Never select persistent storage via a boot argument. */
unsigned native_ufs_store_mode(void) { return 0; }

int native_ufs_store_open(uint64_t, uint64_t *, const char **why)
{
    if (why) *why = "iceland stock layout: no dedicated store";
    return 0;
}

int native_ufs_store_read(uint64_t, uint32_t, void *) { return 0; }
int native_ufs_store_write(uint64_t, uint32_t, const void *) { return 0; }
int native_ufs_store_write_cached(uint64_t, uint32_t, const void *) { return 0; }
int native_ufs_store_sync(void) { return 0; }
unsigned native_ufs_store_gpt_check(void) { return 0; }

} // extern "C"

class NativeUfs : public IOService {
    OSDeclareDefaultStructors(NativeUfs)
public:
    IOService *probe(IOService *provider, SInt32 *score) override;
    bool start(IOService *provider) override;
};

OSDefineMetaClassAndStructors(NativeUfs, IOService)

IOService *NativeUfs::probe(IOService *, SInt32 *)
{
    // A missing unixnu partition must not fall back to Android userdata.
    return nullptr;
}

bool NativeUfs::start(IOService *provider)
{
    if (!IOService::start(provider)) {
        return false;
    }
    if (g_storage_started) {
        return false;
    }
    g_storage_started = true;

    g_ufs_io_lock = IOLockAlloc();
    if (!g_ufs_io_lock) {
        IOLog("IcelandUfs: IOLockAlloc failed\n");
        return false;
    }

    /* Start periodic Core-5 Guardian heartbeat & UFS log flush right away! */
    (void)PE_parse_boot_argn("opd2513-auto-reboot", &g_auto_reboot_secs, sizeof(g_auto_reboot_secs));
    g_hb_call = thread_call_allocate(heartbeat_tick, nullptr);
    if (g_hb_call) {
        uint64_t deadline = 0;
        clock_interval_to_deadline(3, kSecondScale, &deadline);
        thread_call_enter_delayed(g_hb_call, deadline);
    }

    IOLog("IcelandUfs: starting SM8850P UFS 4.1 SourceStorage on OPD2513 (auto_reboot=%us)\n", g_auto_reboot_secs);

    iceland_ufs_io_lock();
    int ufs_rc = opd_ufs_unixnu_init(&g_unixnu_first_lba, &g_unixnu_last_lba);
    if (ufs_rc != 0 || g_unixnu_last_lba <= g_unixnu_first_lba) {
        iceland_ufs_io_unlock();
        IOLog("IcelandUfs: opd_ufs_unixnu_init failed rc=%d\n", ufs_rc);
        return false;
    }
    g_unixnu_total_sectors = g_unixnu_last_lba - g_unixnu_first_lba + 1ULL;
    IOLog("IcelandUfs: verified GPT unixnu LBA %llu..%llu (%llu sectors = %llu MiB)\n",
          g_unixnu_first_lba, g_unixnu_last_lba, g_unixnu_total_sectors, (g_unixnu_total_sectors * 4096ULL) >> 20);

    uint8_t *hdr = static_cast<uint8_t *>(IOMalloc(4096));
    if (!hdr) {
        iceland_ufs_io_unlock();
        return false;
    }
    int rd_rc = opd_ufs_unixnu_read(0, 1, hdr);
    iceland_ufs_io_unlock();

    if (rd_rc != 0) {
        IOFree(hdr, 4096);
        IOLog("IcelandUfs: failed to read SHNGROOT sector 0 rc=%d\n", rd_rc);
        return false;
    }

    if (memcmp(hdr, "SHNGROOT", 8) != 0) {
        IOFree(hdr, 4096);
        IOLog("IcelandUfs: SHNGROOT magic missing at unixnu LBA 0\n");
        return false;
    }

    uint8_t computed[32];
    SHA256_CTX sha;
    SHA256_Init(&sha);
    SHA256_Update(&sha, hdr, 4064);
    SHA256_Final(computed, &sha);
    if (memcmp(computed, hdr + 4064, 32) != 0) {
        IOFree(hdr, 4096);
        IOLog("IcelandUfs: SHNGROOT header SHA-256 mismatch!\n");
        return false;
    }

    uint32_t version = rd_le32(hdr + 8);
    uint32_t count = rd_le32(hdr + 12);
    uint64_t image_bytes = rd_le64(hdr + 16);
    IOLog("IcelandUfs: SHNGROOT v%u count=%u image_bytes=%llu (%llu MiB) SHA-256 OK\n",
          version, count, image_bytes, image_bytes >> 20);

    if ((version != 1 && version != 2) || count == 0 || count > 8 ||
        image_bytes < 0x100000ULL || image_bytes > g_unixnu_total_sectors * 4096ULL) {
        IOFree(hdr, 4096);
        IOLog("IcelandUfs: invalid SHNGROOT geometry\n");
        return false;
    }

    /* Parse windows and match compile-time macOS 27.3 profile pins */
    struct Pin {
        const char *name;
        const char *uuid;
        const char *sha256_hex;
    };
    static const Pin kPins[] = {
        { "OS",       ICELAND_OS_VOLUME_UUID,       ICELAND_OS_IMAGE_SHA256 },
        { "SystemOS", ICELAND_SYSTEMOS_VOLUME_UUID, ICELAND_SYSTEMOS_IMAGE_SHA256 },
        { "App",      ICELAND_APP_VOLUME_UUID,      ICELAND_APP_IMAGE_SHA256 },
    };

    IcelandWindowSpec specs[4];
    unsigned num_windows = 0;
    for (uint32_t i = 0; i < count && num_windows < 4; ++i) {
        const uint8_t *ent = hdr + 24 + i * 128;
        char wname[33];
        memcpy(wname, ent, 32);
        wname[32] = '\0';
        uint64_t woff = rd_le64(ent + 32);
        uint64_t wsize = rd_le64(ent + 40);
        uint32_t wblk = rd_le32(ent + 48);
        uint32_t wflags = rd_le32(ent + 52);
        const uint8_t *wsha = ent + 56;
        if (wflags != 1 || wblk != 512) {
            continue; /* Skip data objects (flags == 3) */
        }
        if (woff < 0x100000ULL || woff > image_bytes || !wsize ||
            wsize > image_bytes - woff || (woff & 4095) || (wsize & 511)) {
            IOLog("IcelandUfs: skipping malformed window %s\n", wname);
            continue;
        }
        IcelandWindowSpec &sp = specs[num_windows];
        bzero(&sp, sizeof(sp));
        strlcpy(sp.name, wname, sizeof(sp.name));
        sp.offset_bytes = woff;
        sp.size_bytes = wsize;
        memcpy(sp.image_sha256, wsha, 32);

        for (unsigned p = 0; p < sizeof(kPins) / sizeof(kPins[0]); ++p) {
            if (strcmp(wname, kPins[p].name) == 0) {
                uint8_t pinned[32];
                if (parse_hex32(kPins[p].sha256_hex, pinned) && memcmp(pinned, wsha, 32) == 0) {
                    strlcpy(sp.volume_uuid, kPins[p].uuid, sizeof(sp.volume_uuid));
                    IOLog("IcelandUfs: window %s offset=0x%llx size=%llu MiB PIN MATCH uuid=%s\n",
                          sp.name, sp.offset_bytes, sp.size_bytes >> 20, sp.volume_uuid);
                } else {
                    IOLog("IcelandUfs: WARNING window %s SHA-256 did not match compile pin!\n", sp.name);
                }
                break;
            }
        }
        num_windows++;
    }
    IOFree(hdr, 4096);

    if (num_windows == 0) {
        IOLog("IcelandUfs: no valid block windows found in SHNGROOT\n");
        return false;
    }

    /* Load Apple's prelinked IOStorageFamily before late-registering subclasses!
     * (APFS is loaded by IOKit personality / offline-apfs-load=1 after vfsinit() in bsd_init.) */
    OSReturn kr = OSKextLoadKextWithIdentifier("com.apple.iokit.IOStorageFamily");
    IOLog("IcelandUfs: load IOStorageFamily -> 0x%x\n", kr);

    const OSSymbol *sym = OSSymbol::withCStringNoCopy("IOBlockStorageDevice");
    const OSMetaClass *parent = sym ? OSMetaClass::getMetaClassWithName(sym) : nullptr;
    if (sym) sym->release();
    if (!parent) {
        IOLog("IcelandUfs: FATAL IOBlockStorageDevice MetaClass not found!\n");
        return false;
    }
    IOLog("IcelandUfs: IOBlockStorageDevice MetaClass=%p classSize=%u (expected=%u)\n",
          parent, parent->getClassSize(), iceland_expected_ioblockstoragedevice_size);
    if (parent->getClassSize() != iceland_expected_ioblockstoragedevice_size) {
        IOLog("IcelandUfs: FATAL IOBlockStorageDevice size mismatch (%u != %u)!\n",
              parent->getClassSize(), iceland_expected_ioblockstoragedevice_size);
        return false;
    }

    g_storage_parent = parent;
    void *tok = OSMetaClass::preModLoad("com.apple.iokit.IOStorageFamily");
    if (!tok) {
        IOLog("IcelandUfs: FATAL OSMetaClass::preModLoad failed!\n");
        return false;
    }
    __GLOBAL__sub_I_IOBlockStorageDevice_cpp();
    __GLOBAL__sub_I_IcelandUfs_cpp();
    __GLOBAL__sub_I_NativeRamBlock_cpp();
    OSReturn post_kr = OSMetaClass::postModLoad(tok);
    IOLog("IcelandUfs: late-registered storage classes postModLoad=0x%x\n", post_kr);
    if (post_kr != kOSReturnSuccess) {
        return false;
    }

    /* Publish OS, SystemOS, App read-only block devices */
    for (unsigned i = 0; i < num_windows; ++i) {
        IOService *win = iceland_create_ufs_window(&specs[i], this);
        IOLog("IcelandUfs: published window %s -> %p\n", specs[i].name, win);
    }

    /* Volatile seed only. */
    IOService *ram = iceland_create_ram_block(this);
    IOLog("IcelandUfs: published NativeRamBlock -> %p\n", ram);

    iceland_ufs_io_lock();
    opd2513_ufs_heartbeat_flush("xnu-storage-ready");
    iceland_ufs_io_unlock();

    registerService();
    return true;
}
