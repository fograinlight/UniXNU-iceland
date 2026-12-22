// SPDX-License-Identifier: BSD-2-Clause-Patent
// Late-registered IOBlockStorageDevice subclass serving verified read-only SHNGROOT windows
// (OS, SystemOS, App) from the dedicated 300 GiB /dev/block/by-name/unixnu partition on OPD2513.
#include <IOKit/IOLib.h>
#include <IOKit/storage/IOBlockStorageDevice.h>
#include <IOKit/storage/IOStorageDeviceCharacteristics.h>
#include <IOKit/storage/IOStorageProtocolCharacteristics.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSString.h>
#include <libkern/crypto/sha2.h>
#include <string.h>
#include "IcelandUfsApi.h"

namespace {
constexpr uint32_t kUfsSectorBytes = 4096;
constexpr uint32_t kMaxChunkSectors = 28; /* 112 KiB, matches OPD_MAX_XFER_SECS */
constexpr uint32_t kMaxChunkBytes = kMaxChunkSectors * kUfsSectorBytes;
}

class IcelandUfsWindow : public IOBlockStorageDevice {
    OSDeclareDefaultStructors(IcelandUfsWindow)

    IcelandWindowSpec spec_ = {};
    uint32_t blockBytes_ = 512;
    uint64_t capacityBlks_ = 0;
    uint8_t *bounce_ = nullptr;
    bool online_ = false;
    char product_[64] = {};

public:
    bool configure(const IcelandWindowSpec *spec);
    bool authenticatesVolume(const char *uuid, uint8_t manifestSha384[48]) const;

    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    void free() override;

    IOReturn doEjectMedia() override { return kIOReturnUnsupported; }
    IOReturn doFormatMedia(UInt64) override { return kIOReturnNotWritable; }
    UInt32 doGetFormatCapacities(UInt64 *, UInt32) const override { return 0; }
    char *getVendorString() override { return const_cast<char *>("UniXNU-Iceland"); }
    char *getProductString() override { return product_[0] ? product_ : const_cast<char *>("UFS Root Window"); }
    char *getRevisionString() override { return const_cast<char *>("1.0"); }
    char *getAdditionalDeviceInfoString() override {
        return const_cast<char *>(spec_.writable ? "SM8850P UFS 4.1 persistent Extra volume" : "SM8850P UFS 4.1 read-only SHNGROOT window");
    }
    IOReturn reportBlockSize(UInt64 *value) override { *value = blockBytes_; return kIOReturnSuccess; }
    IOReturn reportEjectability(bool *value) override { *value = false; return kIOReturnSuccess; }
    IOReturn reportMaxValidBlock(UInt64 *value) override { *value = capacityBlks_ ? capacityBlks_ - 1 : 0; return kIOReturnSuccess; }
    IOReturn reportMediaState(bool *present, bool *changed) override {
        *present = online_;
        if (changed) *changed = false;
        return kIOReturnSuccess;
    }
    IOReturn reportRemovability(bool *value) override { *value = false; return kIOReturnSuccess; }
    IOReturn reportWriteProtection(bool *value) override { *value = !spec_.writable; return kIOReturnSuccess; }
    IOReturn doSynchronizeCache() override {
        if (!online_) return kIOReturnNotReady;
        if (spec_.writable) {
            iceland_ufs_io_lock();
            int r = opd_ufs_unixnu_sync();
            iceland_ufs_io_unlock();
            return r == 0 ? kIOReturnSuccess : kIOReturnIOError;
        }
        return kIOReturnSuccess;
    }
    IOReturn doSynchronize(UInt64, UInt64, IOOptionBits) override { return doSynchronizeCache(); }
    IOReturn getWriteCacheState(bool *value) override { *value = false; return kIOReturnSuccess; }
    IOReturn setWriteCacheState(bool) override { return kIOReturnUnsupported; }
    IOReturn doAsyncReadWrite(IOMemoryDescriptor *buffer, UInt64 block, UInt64 nblks,
                              IOStorageAttributes *attributes, IOStorageCompletion *completion) override;
};

OSDefineMetaClassAndStructors(IcelandUfsWindow, IOBlockStorageDevice)

bool IcelandUfsWindow::configure(const IcelandWindowSpec *spec)
{
    uint32_t bs = (spec && spec->block_size) ? spec->block_size : 512u;
    if (!spec || !spec->size_bytes || (bs != 512u && bs != 4096u) ||
        (spec->offset_bytes & (kUfsSectorBytes - 1)) || (spec->size_bytes & (bs - 1))) {
        return false;
    }
    spec_ = *spec;
    blockBytes_ = bs;
    capacityBlks_ = spec->size_bytes / bs;
    snprintf(product_, sizeof(product_), "Iceland UFS %s", spec_.name);
    return true;
}

bool IcelandUfsWindow::authenticatesVolume(const char *uuid, uint8_t manifestSha384[48]) const
{
    if (!online_ || !uuid || strlen(uuid) != 36 || spec_.volume_uuid[0] == '\0') {
        return false;
    }
    if (strcmp(uuid, spec_.volume_uuid) != 0) {
        return false;
    }
    if (manifestSha384) {
        static const char domain[] = "UniXNU.Iceland.SHNGROOT.v1";
        SHA384_CTX ctx;
        SHA384_Init(&ctx);
        SHA384_Update(&ctx, domain, sizeof(domain));
        SHA384_Update(&ctx, spec_.name, sizeof(spec_.name));
        SHA384_Update(&ctx, spec_.volume_uuid, 36);
        SHA384_Update(&ctx, &spec_.offset_bytes, sizeof(spec_.offset_bytes));
        SHA384_Update(&ctx, &spec_.size_bytes, sizeof(spec_.size_bytes));
        SHA384_Update(&ctx, spec_.image_sha256, 32);
        SHA384_Final(manifestSha384, &ctx);
    }
    return true;
}

bool IcelandUfsWindow::start(IOService *provider)
{
    if (!IOBlockStorageDevice::start(provider)) {
        return false;
    }
    if (!capacityBlks_) {
        return false;
    }
    bounce_ = static_cast<uint8_t *>(IOMalloc(kMaxChunkBytes));
    if (!bounce_) {
        return false;
    }

    OSDictionary *characteristics = OSDictionary::withCapacity(1);
    OSString *medium = OSString::withCString(kIOPropertyMediumTypeSolidStateKey);
    if (characteristics && medium && characteristics->setObject(kIOPropertyMediumTypeKey, medium)) {
        setProperty(kIOPropertyDeviceCharacteristicsKey, characteristics);
    }
    OSSafeReleaseNULL(medium);
    OSSafeReleaseNULL(characteristics);

    OSDictionary *protocol = OSDictionary::withCapacity(2);
    OSString *interconnect = OSString::withCString(kIOPropertyPhysicalInterconnectTypeVirtual);
    OSString *location = OSString::withCString(kIOPropertyInternalKey);
    if (protocol && interconnect && location &&
        protocol->setObject(kIOPropertyPhysicalInterconnectTypeKey, interconnect) &&
        protocol->setObject(kIOPropertyPhysicalInterconnectLocationKey, location)) {
        setProperty(kIOPropertyProtocolCharacteristicsKey, protocol);
    }
    OSSafeReleaseNULL(location);
    OSSafeReleaseNULL(interconnect);
    OSSafeReleaseNULL(protocol);

    setProperty("IcelandWindowName", spec_.name);
    if (spec_.volume_uuid[0]) {
        setProperty("IcelandVolumeUUID", spec_.volume_uuid);
    }

    online_ = true;
    registerService();
    return true;
}

void IcelandUfsWindow::stop(IOService *provider)
{
    online_ = false;
    IOBlockStorageDevice::stop(provider);
}

void IcelandUfsWindow::free()
{
    if (bounce_) {
        IOFree(bounce_, kMaxChunkBytes);
        bounce_ = nullptr;
    }
    IOBlockStorageDevice::free();
}

IOReturn IcelandUfsWindow::doAsyncReadWrite(IOMemoryDescriptor *buffer, UInt64 block, UInt64 nblks,
                                            IOStorageAttributes *, IOStorageCompletion *completion)
{
    if (!buffer || !completion || !completion->action || !nblks || block >= capacityBlks_ ||
        nblks > capacityBlks_ - block || nblks > UINT64_MAX / blockBytes_ || buffer->getLength() < nblks * blockBytes_) {
        return kIOReturnBadArgument;
    }
    const IODirection dir = buffer->getDirection();
    const bool isWrite = (dir == kIODirectionOut);
    if (dir != kIODirectionIn && !(isWrite && spec_.writable)) {
        return kIOReturnNotWritable;
    }
    if (!online_ || !bounce_) {
        return kIOReturnNotReady;
    }

    const uint64_t totalBytes = nblks * blockBytes_;
    const uint64_t baseByte = spec_.offset_bytes + block * blockBytes_;
    uint64_t done = 0;
    IOReturn status = kIOReturnSuccess;

    iceland_ufs_io_lock();
    while (online_ && done < totalBytes) {
        const uint64_t curByte = baseByte + done;
        const uint64_t startLba = curByte / kUfsSectorBytes;
        const uint32_t skip = static_cast<uint32_t>(curByte & (kUfsSectorBytes - 1));
        const uint64_t remain = totalBytes - done;
        const uint64_t needBytes = skip + remain;
        uint32_t secs = static_cast<uint32_t>((needBytes + kUfsSectorBytes - 1) / kUfsSectorBytes);
        if (secs > kMaxChunkSectors) {
            secs = kMaxChunkSectors;
        }
        uint64_t avail = static_cast<uint64_t>(secs) * kUfsSectorBytes - skip;
        uint32_t take = static_cast<uint32_t>(remain < avail ? remain : avail);

        if (isWrite) {
            if (skip != 0 || take != secs * kUfsSectorBytes) {
                if (opd_ufs_unixnu_read(startLba, secs, bounce_) != 0) {
                    status = kIOReturnIOError;
                    break;
                }
            }
            if (buffer->readBytes(done, bounce_ + skip, take) != take) {
                status = kIOReturnIOError;
                break;
            }
            if (opd_ufs_unixnu_write(startLba, secs, bounce_, 0) != 0) {
                status = kIOReturnIOError;
                break;
            }
        } else {
            if (opd_ufs_unixnu_read(startLba, secs, bounce_) != 0) {
                status = kIOReturnIOError;
                break;
            }
            if (buffer->writeBytes(done, bounce_ + skip, take) != take) {
                status = kIOReturnIOError;
                break;
            }
        }
        done += take;
    }
    iceland_ufs_io_unlock();

    completion->action(completion->target, completion->parameter, status, done);
    return kIOReturnSuccess;
}

extern "C" IOService *iceland_create_ufs_window(const struct IcelandWindowSpec *spec, IOService *provider)
{
    IcelandUfsWindow *win = new IcelandUfsWindow;
    if (!win) {
        return nullptr;
    }
    if (!win->init(nullptr) || !win->configure(spec)) {
        win->release();
        return nullptr;
    }
    if (!win->attach(provider)) {
        win->release();
        return nullptr;
    }
    if (!win->start(provider)) {
        win->detach(provider);
        win->release();
        return nullptr;
    }
    return win;
}

extern "C" int iceland_ufs_window_authenticates(IOService *service, const char *uuid, uint8_t manifestSha384[48])
{
    IcelandUfsWindow *win = OSDynamicCast(IcelandUfsWindow, service);
    if (!win) {
        return -1;
    }
    return win->authenticatesVolume(uuid, manifestSha384) ? 1 : 0;
}

extern "C" IOService *iceland_create_ram_block(IOService *provider)
{
    const OSMetaClass *meta = OSMetaClass::getMetaClassWithName(OSSymbol::withCStringNoCopy("NativeRamBlock"));
    if (!meta) {
        return nullptr;
    }
    OSObject *obj = meta->alloc();
    IOService *svc = OSDynamicCast(IOService, obj);
    if (!svc) {
        if (obj) obj->release();
        return nullptr;
    }
    if (!svc->init(nullptr) || !svc->attach(provider)) {
        svc->release();
        return nullptr;
    }
    {
        OSDictionary *protocol = OSDictionary::withCapacity(2);
        OSString *interconnect = OSString::withCString(kIOPropertyPhysicalInterconnectTypeVirtual);
        OSString *location = OSString::withCString(kIOPropertyInternalKey);
        if (protocol && interconnect && location &&
            protocol->setObject(kIOPropertyPhysicalInterconnectTypeKey, interconnect) &&
            protocol->setObject(kIOPropertyPhysicalInterconnectLocationKey, location)) {
            svc->setProperty(kIOPropertyProtocolCharacteristicsKey, protocol);
        }
        OSSafeReleaseNULL(location);
        OSSafeReleaseNULL(interconnect);
        OSSafeReleaseNULL(protocol);
    }
    if (!svc->start(provider)) {
        svc->detach(provider);
        svc->release();
        return nullptr;
    }
    return svc;
}
