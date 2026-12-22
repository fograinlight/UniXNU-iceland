// SPDX-License-Identifier: BSD-2-Clause-Patent
// Built-in Apple multitouch trackpad IOHIDDevice (MTCompactV7 report 0x31) for 2+ finger gestures.
// Matches AppleTopCaseDriverV2's "Mac MTP MT - TopCase - MTP" personality (Built-In, FIFO, VID/PID 0).
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-anon-enum-enum-conversion"
#pragma clang diagnostic ignored "-Wdocumentation"
#include <IOKit/hid/IOHIDDevice.h>
#pragma clang diagnostic pop
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOWorkLoop.h>
#include <kern/clock.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <mach/mach_time.h>
#include "IcelandMtp.h"

extern "C" {
void iceland_power_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
IOService *iceland_mtp_allocate(void);
bool iceland_mtp_active(void);
void iceland_mtp_feed(uint16_t mask, const uint16_t x[10], const uint16_t y[10]);
}

namespace {

constexpr uint32_t kMtpLocation = 0x49480004u;

constexpr uint8_t kMtpDescriptor[] = {
    0x05, 0x01, 0x09, 0x02, 0xa1, 0x01,  // Generic Desktop, Mouse, Application
    0x85, 0x02, 0x09, 0x01, 0xa1, 0x00,  //   Report ID 2, Pointer, Physical
    0x05, 0x09, 0x19, 0x01, 0x29, 0x01, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x01, 0x81, 0x02,
    0x95, 0x07, 0x81, 0x03,
    0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x15, 0x81, 0x25, 0x7f, 0x75, 0x08, 0x95, 0x02, 0x81, 0x06,
    0xc0, 0xc0,
    0x05, 0x0d, 0x09, 0x05, 0xa1, 0x01,  // Digitizer, Touch Pad, Application
    0x85, 0x3f, 0x09, 0x54, 0x15, 0x00, 0x25, 0x0f, 0x75, 0x08, 0x95, 0x01, 0x81, 0x02,
    0xc0,
    0x06, 0x00, 0xff, 0x09, 0x0c, 0xa1, 0x01,  // Vendor 0xff00, Usage 0x0c, Application
    0x15, 0x00, 0x26, 0xff, 0x00, 0x75, 0x08,
    0x85, 0x31, 0x09, 0x01, 0x95, 0x8f, 0x81, 0x02,  // Report ID 0x31: MTCompactV7 input
    0x85, 0xd1, 0x09, 0x01, 0x95, 0x01, 0xb1, 0x02,
    0x85, 0xd3, 0x09, 0x01, 0x95, 0x0e, 0xb1, 0x02,
    0x85, 0xd9, 0x09, 0x01, 0x95, 0x10, 0xb1, 0x02,
    0x85, 0xd0, 0x09, 0x01, 0x95, 0x0f, 0xb1, 0x02,
    0x85, 0xa1, 0x09, 0x01, 0x95, 0x06, 0xb1, 0x02,
    0x85, 0x7f, 0x09, 0x01, 0x95, 0x02, 0xb1, 0x02,
    0xc0,
};

constexpr uint8_t kMtpFeatureD1[] = { 0xd1, 0x6e };
constexpr uint8_t kMtpFeatureD3[] = {
    0xd3, 0x01, 18, 26, 0x07, 0x95, 0x00, 0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00,
};
constexpr uint8_t kMtpFeatureD9[] = {
    0xd9,
    uint8_t(icelandmtp::kSurfaceW), uint8_t(icelandmtp::kSurfaceW >> 8),
    uint8_t(icelandmtp::kSurfaceW >> 16), uint8_t(icelandmtp::kSurfaceW >> 24),
    uint8_t(icelandmtp::kSurfaceH), uint8_t(icelandmtp::kSurfaceH >> 8),
    uint8_t(icelandmtp::kSurfaceH >> 16), uint8_t(icelandmtp::kSurfaceH >> 24),
    uint8_t(0u - (icelandmtp::kRawX - 1)), uint8_t((0u - (icelandmtp::kRawX - 1)) >> 8),
    0x00, 0x00,
    uint8_t(icelandmtp::kRawX - 1), uint8_t((icelandmtp::kRawX - 1) >> 8),
    uint8_t(icelandmtp::kSurfaceH), uint8_t(icelandmtp::kSurfaceH >> 8),
};
constexpr uint8_t kMtpFeatureD0[] = {
    0xd0, 0x02, 0x01, 0x00, 0x10, 0x01, 0x00, 0x1a, 0x00, 0x02, 0x10, 0x02, 0x01, 0x0c, 0x02, 0x00,
};
constexpr uint8_t kMtpFeatureA1[] = { 0xa1, 0x00, 0x00, 0x04, 0x00, 0x00, 0x02 };
constexpr uint8_t kMtpFeature7F[] = { 0x7f, 0x00, 0x00 };

struct MtpFrameArg {
    uint16_t mask;
    uint16_t x[10];
    uint16_t y[10];
};

inline uint32_t nowMs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return (uint32_t)(ns / 1000000ULL);
}

}  // namespace

class IcelandMtpDevice : public IOHIDDevice {
    OSDeclareDefaultStructors(IcelandMtpDevice)
    IOWorkLoop *workLoop_ = nullptr;
    icelandmtp::State state_ = {};
    uint32_t reportCount_ = 0;
    uint32_t errorCount_ = 0;

    static IOReturn feedAction(OSObject *owner, void *arg0, void *, void *, void *) {
        IcelandMtpDevice *self = OSDynamicCast(IcelandMtpDevice, owner);
        const MtpFrameArg *frame = static_cast<const MtpFrameArg *>(arg0);
        if (!self || !frame) return kIOReturnSuccess;
        uint8_t out[2][icelandmtp::kReportMax];
        uint32_t len[2] = {};
        const unsigned count = icelandmtp::frame(self->state_, frame->mask, frame->x, frame->y,
                                                 nowMs(), out, len);
        for (unsigned i = 0; i < count; ++i) {
            IOBufferMemoryDescriptor *buf = IOBufferMemoryDescriptor::withBytes(out[i], len[i], kIODirectionNone);
            const IOReturn rc = buf ? self->handleReport(buf, kIOHIDReportTypeInput, 0) : kIOReturnNoMemory;
            OSSafeReleaseNULL(buf);
            ++self->reportCount_;
            if (rc != kIOReturnSuccess && ++self->errorCount_ <= 5u) {
                iceland_power_log("iceland-mtp: handleReport err=0x%x\n", (unsigned)rc);
            }
        }
        return kIOReturnSuccess;
    }

public:
    IOWorkLoop *getWorkLoop() const override { return workLoop_; }
    OSString *newTransportString() const override { return OSString::withCString("FIFO"); }
    OSString *newManufacturerString() const override { return OSString::withCString("Apple Inc."); }
    OSString *newProductString() const override { return OSString::withCString("Apple Internal Keyboard / Trackpad"); }
    OSNumber *newVendorIDNumber() const override { return OSNumber::withNumber(0ULL, 32); }
    OSNumber *newProductIDNumber() const override { return OSNumber::withNumber(0ULL, 32); }
    OSNumber *newLocationIDNumber() const override { return OSNumber::withNumber(kMtpLocation, 32); }
    OSNumber *newPrimaryUsagePageNumber() const override { return OSNumber::withNumber(1ULL, 32); }
    OSNumber *newPrimaryUsageNumber() const override { return OSNumber::withNumber(2ULL, 32); }

    IOReturn newReportDescriptor(IOMemoryDescriptor **descriptor) const override {
        if (!descriptor) return kIOReturnBadArgument;
        *descriptor = IOBufferMemoryDescriptor::withBytes(kMtpDescriptor, sizeof(kMtpDescriptor), kIODirectionNone);
        return *descriptor ? kIOReturnSuccess : kIOReturnNoMemory;
    }

    using IOHIDDevice::getReport;
    IOReturn getReport(IOMemoryDescriptor *report, IOHIDReportType reportType, IOOptionBits options) override {
        if (!report || reportType != kIOHIDReportTypeFeature) return kIOReturnUnsupported;
        const uint8_t *bytes = nullptr;
        IOByteCount total = 0;
        switch ((uint8_t)(options & 0xffu)) {
        case 0xd1: bytes = kMtpFeatureD1; total = sizeof(kMtpFeatureD1); break;
        case 0xd3: bytes = kMtpFeatureD3; total = sizeof(kMtpFeatureD3); break;
        case 0xd9: bytes = kMtpFeatureD9; total = sizeof(kMtpFeatureD9); break;
        case 0xd0: bytes = kMtpFeatureD0; total = sizeof(kMtpFeatureD0); break;
        case 0xa1: bytes = kMtpFeatureA1; total = sizeof(kMtpFeatureA1); break;
        case 0x7f: bytes = kMtpFeature7F; total = sizeof(kMtpFeature7F); break;
        default: return kIOReturnUnsupported;
        }
        if (IOBufferMemoryDescriptor *buffer = OSDynamicCast(IOBufferMemoryDescriptor, report)) {
            if (buffer->getCapacity() < total) return kIOReturnNoSpace;
            buffer->setLength(total);
        } else if (report->getLength() < total) {
            return kIOReturnNoSpace;
        }
        return report->writeBytes(0, bytes, total) == total ? kIOReturnSuccess : kIOReturnNoSpace;
    }

    IOReturn setReport(IOMemoryDescriptor *report, IOHIDReportType reportType, IOOptionBits) override {
        return (report && (reportType == kIOHIDReportTypeOutput || reportType == kIOHIDReportTypeFeature))
            ? kIOReturnSuccess : kIOReturnUnsupported;
    }

    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    void free() override {
        OSSafeReleaseNULL(workLoop_);
        IOHIDDevice::free();
    }

    void dispatchFrame(uint16_t mask, const uint16_t x[10], const uint16_t y[10]) {
        if (!workLoop_) return;
        MtpFrameArg arg = {};
        arg.mask = mask;
        if (x && y) {
            memcpy(arg.x, x, sizeof(arg.x));
            memcpy(arg.y, y, sizeof(arg.y));
        }
        workLoop_->runAction(&IcelandMtpDevice::feedAction, this, &arg);
    }
};

OSDefineMetaClassAndStructors(IcelandMtpDevice, IOHIDDevice)

static IcelandMtpDevice *volatile gMtpDevice = nullptr;

bool IcelandMtpDevice::start(IOService *provider) {
    workLoop_ = IOWorkLoop::workLoop();
    if (!workLoop_) return false;
    setProperty("Built-In", true);
    if (!IOHIDDevice::start(provider)) {
        OSSafeReleaseNULL(workLoop_);
        return false;
    }
    __atomic_store_n(&gMtpDevice, this, __ATOMIC_RELEASE);
    return true;
}

void IcelandMtpDevice::stop(IOService *provider) {
    __atomic_store_n(&gMtpDevice, nullptr, __ATOMIC_RELEASE);
    IOHIDDevice::stop(provider);
}

extern "C" IOService *iceland_mtp_allocate(void) {
    return OSTypeAlloc(IcelandMtpDevice);
}

extern "C" bool iceland_mtp_active(void) {
    return __atomic_load_n(&gMtpDevice, __ATOMIC_ACQUIRE) != nullptr;
}

extern "C" void iceland_mtp_feed(uint16_t mask, const uint16_t x[10], const uint16_t y[10]) {
    IcelandMtpDevice *dev = __atomic_load_n(&gMtpDevice, __ATOMIC_ACQUIRE);
    if (dev) dev->dispatchFrame(mask, x, y);
}
