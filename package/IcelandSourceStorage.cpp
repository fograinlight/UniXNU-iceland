// SPDX-License-Identifier: BSD-2-Clause-Patent
// OPD2513 12+256. Keep the prelink class name NativeUfs for ABI compatibility.
// No UFS reads or writes. A private USB image index is required for root.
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
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <sys/param.h>
#include <string.h>
#include "IcelandUfsApi.h"
#ifdef ICELAND_USB_ROOT
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/storage/IOMedia.h>
#include "IcelandUsbRoot.h"
#include "IcelandUsbIndex.h"
#endif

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
#ifdef ICELAND_USB_ROOT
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

#endif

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
#ifdef ICELAND_USB_ROOT
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    bool publishWindows();
    static void discover(void *arg, wait_result_t result);
#endif
};

OSDefineMetaClassAndStructors(NativeUfs, IOService)

IOService *NativeUfs::probe(IOService *provider, SInt32 *score)
{
#ifdef ICELAND_USB_ROOT
    int enabled = 0;
    if (PE_parse_boot_argn("iceland-usb-root", &enabled, sizeof(enabled)) && enabled == 1)
        return IOService::probe(provider, score);
#else
    (void)provider;
    (void)score;
#endif
    return nullptr;
}

#ifndef ICELAND_USB_ROOT
bool iceland_external_read(const IcelandWindowSpec &, uint64_t, size_t, uint8_t *)
{
    return false;
}
#else
namespace {
constexpr uint32_t kTransfer = 128 * 1024;
constexpr uint64_t kCount = sizeof(kUsbHashes) / sizeof(kUsbHashes[0]);
static_assert(kCount >= 4 && kCount <= 65536, "wrong USB root index");
static IOMedia *media;
static NativeUfs *client;
static IOBufferMemoryDescriptor *input;
static uint32_t claimed;

static bool readChunk(uint64_t pos, uint8_t *dst)
{
    if (!media || media->isInactive() || !input || !client) return false;
    for (uint32_t n = 0; n < IcelandUsb::chunk; n += kTransfer) {
        UInt64 done = 0;
        if (media->read(client, pos + n, input, nullptr, &done) != kIOReturnSuccess ||
            done != kTransfer || input->readBytes(0, dst + n, kTransfer) != kTransfer) return false;
    }
    return true;
}

static void digestChunk(const uint8_t *p, uint8_t *out)
{
    SHA256_CTX sha;
    SHA256_Init(&sha);
    SHA256_Update(&sha, p, IcelandUsb::chunk);
    SHA256_Final(out, &sha);
}

static IcelandUsb::Reader reader = {kUsbHashes, kCount, nullptr, readChunk, digestChunk, UINT64_MAX};

static bool onUsb(IOService *p)
{
    for (unsigned i = 0; p && i < 48; ++i, p = p->getProvider()) {
        if (p->metaCast("IcelandUfsWindow") || p->metaCast("NativeRamBlock")) return false;
        if (p->metaCast("IOUSBHostDevice") || p->metaCast("IOUSBDevice")) return true;
    }
    return false;
}

// Only read a whole USB medium. No partition discovery, remapping or raw UFS fallback.
// Called under the same lock as all window reads and teardown.
static bool findMedia()
{
    OSDictionary *match = IOService::serviceMatching("IOMedia");
    OSIterator *it = match ? IOService::getMatchingServices(match) : nullptr;
    OSSafeReleaseNULL(match);
    if (!it) return false;
    while (OSObject *obj = it->getNextObject()) {
        IOService *svc = OSDynamicCast(IOService, obj);
        if (!svc || svc->isInactive() || !svc->metaCast("IOMedia") || !onUsb(svc)) continue;
        IOMedia *m = static_cast<IOMedia *>(svc);
        const UInt64 lbs = m->getPreferredBlockSize();
        if (!m->isWhole() || (lbs != 512 && lbs != 4096) ||
            m->getSize() < kCount * IcelandUsb::chunk ||
            !m->open(client, 0, kIOStorageAccessReader)) continue;
        media = m;
        reader.invalidate();
        if (reader.load(0)) {
            m->retain();
            break;
        }
        media = nullptr;
        m->close(client);
    }
    it->release();
    return media != nullptr;
}

static void disconnect()
{
    reader.invalidate();
    if (media) {
        media->close(client);
        OSSafeReleaseNULL(media);
    }
    OSSafeReleaseNULL(input);
    if (reader.cache) {
        IOFree(reader.cache, IcelandUsb::chunk);
        reader.cache = nullptr;
    }
    client = nullptr;
}
} // namespace

// The window holds the I/O lock. Copy only bytes from an authenticated cache page.
bool iceland_external_read(const IcelandWindowSpec &sp, uint64_t pos, size_t n, uint8_t *dst)
{
    if (!media || media->isInactive()) return false;
    for (const auto &w : kUsbWindows)
        if (w.offset == sp.offset_bytes && w.size == sp.size_bytes)
            return reader.copy(w, pos, n, dst);
    return false;
}

bool NativeUfs::start(IOService *provider)
{
    if (!IOService::start(provider) || __atomic_exchange_n(&claimed, 1u, __ATOMIC_ACQ_REL))
        return false;
    // A single root instance per boot. Never rebind already published volumes.
    g_ufs_io_lock = IOLockAlloc();
    if (!g_ufs_io_lock) return false;
    client = this;
    input = IOBufferMemoryDescriptor::withCapacity(kTransfer, kIODirectionIn);
    reader.cache = static_cast<uint8_t *>(IOMalloc(IcelandUsb::chunk));
    thread_t thread = THREAD_NULL;
    retain();
    if (!input || !reader.cache ||
        kernel_thread_start(discover, this, &thread) != KERN_SUCCESS) {
        disconnect();
        release();
        return false;
    }
    thread_deallocate(thread);
    return true;
}

void NativeUfs::stop(IOService *provider)
{
    iceland_ufs_io_lock();
    if (client == this) disconnect();
    iceland_ufs_io_unlock();
    IOService::stop(provider);
}

void NativeUfs::discover(void *arg, wait_result_t)
{
    NativeUfs *self = static_cast<NativeUfs *>(arg);
    // Never block the matching thread while waiting for the USB stack.
    bool ready = false;
    for (unsigned i = 0; i < 120; ++i) {
        iceland_ufs_io_lock();
        bool alive = client == self && !self->isInactive();
        ready = alive && findMedia();
        iceland_ufs_io_unlock();
        if (!alive || ready) break;
        IOSleep(100);
    }
    if (!ready || self->isInactive() || !self->publishWindows()) {
        iceland_ufs_io_lock();
        if (client == self) disconnect();
        iceland_ufs_io_unlock();
        IOLog("IcelandUSB: no verified external root, internal storage remains disabled\n");
    }
    self->release();
    thread_terminate(current_thread());
}

bool NativeUfs::publishWindows()
{
    const char *names[] = {"OS", "SystemOS", "App"};
    const char *ids[] = {ICELAND_OS_VOLUME_UUID, ICELAND_SYSTEMOS_VOLUME_UUID,
                         ICELAND_APP_VOLUME_UUID};
    const char *pins[] = {ICELAND_OS_IMAGE_SHA256, ICELAND_SYSTEMOS_IMAGE_SHA256,
                          ICELAND_APP_IMAGE_SHA256};
    IcelandWindowSpec specs[3] = {};
    for (unsigned i = 0; i < 3; ++i) {
        IcelandWindowSpec &sp = specs[i];
        if (strlen(ids[i]) != 36 || !parse_hex32(pins[i], sp.image_sha256)) return false;
        strlcpy(sp.name, names[i], sizeof(sp.name));
        strlcpy(sp.volume_uuid, ids[i], sizeof(sp.volume_uuid));
        sp.offset_bytes = kUsbWindows[i].offset;
        sp.size_bytes = kUsbWindows[i].size;
        sp.block_size = 512;
    }

    /* Load Apple's prelinked IOStorageFamily before late-registering subclasses!
     * (APFS is loaded by IOKit personality / offline-apfs-load=1 after vfsinit() in bsd_init.) */
    OSReturn kr = OSKextLoadKextWithIdentifier("com.apple.iokit.IOStorageFamily");
    IOLog("IcelandUSB: load IOStorageFamily -> 0x%x\n", kr);

    if (kr != kOSReturnSuccess) return false;
    const OSSymbol *sym = OSSymbol::withCStringNoCopy("IOBlockStorageDevice");
    const OSMetaClass *parent = sym ? OSMetaClass::getMetaClassWithName(sym) : nullptr;
    if (sym) sym->release();
    if (!parent) {
        IOLog("IcelandUSB: FATAL IOBlockStorageDevice MetaClass not found!\n");
        return false;
    }
    IOLog("IcelandUSB: IOBlockStorageDevice MetaClass=%p classSize=%u (expected=%u)\n",
          parent, parent->getClassSize(), iceland_expected_ioblockstoragedevice_size);
    if (parent->getClassSize() != iceland_expected_ioblockstoragedevice_size) {
        IOLog("IcelandUSB: FATAL IOBlockStorageDevice size mismatch (%u != %u)!\n",
              parent->getClassSize(), iceland_expected_ioblockstoragedevice_size);
        return false;
    }

    g_storage_parent = parent;
    void *tok = OSMetaClass::preModLoad("com.apple.iokit.IOStorageFamily");
    if (!tok) {
        IOLog("IcelandUSB: FATAL OSMetaClass::preModLoad failed!\n");
        return false;
    }
    __GLOBAL__sub_I_IOBlockStorageDevice_cpp();
    __GLOBAL__sub_I_IcelandUfs_cpp();
    __GLOBAL__sub_I_NativeRamBlock_cpp();
    OSReturn post_kr = OSMetaClass::postModLoad(tok);
    IOLog("IcelandUSB: late-registered storage classes postModLoad=0x%x\n", post_kr);
    if (post_kr != kOSReturnSuccess) {
        return false;
    }

    // Publish the boot volume last. No persistent Data overlay or Extra volume.
    IOService *children[4] = {};
    children[0] = iceland_create_ram_block(this);
    unsigned count = children[0] ? 1 : 0;
    for (unsigned i = 3; count && i > 0; --i) {
        children[count] = iceland_create_ufs_window(&specs[i-1], this);
        if (!children[count]) break;
        ++count;
    }
    const bool ok = count == 4;
    while (count) {
        IOService *child = children[--count];
        if (!ok) child->terminate();
        child->release();
    }
    if (ok) registerService();
    return ok;
}
#endif
