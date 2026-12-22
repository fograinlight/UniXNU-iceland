// SPDX-License-Identifier: BSD-2-Clause-Patent
// OnePlus Pad 3 Pro (OPD2513 / SM8850P / Kaanapali) Iris VPU 4.0 Platform & VideoToolbox Paravirt Probe.
// Verified against OPD2513 live.dts and Linux mainline iris_vpu4x.c / videocc-kaanapali.c:
//   - Iris MMIO: 0x02000000 (0xf0000), GIC_SPI 174 (INTID 206), num_vpp_pipe = 2
//   - Carveout (video_mem): 0x9a600000 (8 MiB), PAS ID 9, fw: /private/var/firmware/vpu40_2v.mbn
//   - Apps SMMU (0x15000000, 1 MiB): Gunyah-safe translating domain (NEVER touches SCR0),
//     allocates unused S1 bank from top-down (skipping bypass bank banks-1 and any active/S2CR-bound bank)
//     and 4 free SMR slots from top-down (skipping slot 0 UFS) for SIDs {0x1940, 0x1943, 0x1944, 0x1a20}.
//   - RPMh: mxc.lvl NOM (256), mmcx.lvl NOM (256), MM1 BCM enable via iceland_video_rpmh_vote().
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>
#include <string.h>
#include "QcomIrisDevice.h"

extern "C" {
#include "QcomMdt.h"
#include "QcomScm.h"
#include "ArmSmmu4KLive.h"
#include "QcomIrisMmu.h"
#include "KaanapaliVideoCc.h"

void kaanapali_iris_vpu4x_prepare_hwmode(const struct qcom_iris_vpu_io *io);
void kaanapali_video_hw_swmode(void);
int iceland_video_rpmh_vote(uint32_t *outFoundMask);
int iceland_video_rpmh_unvote(void);
void iceland_power_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
int vt_paravirt_attach(void);
extern volatile uint32_t iris_media_stats[14];
void iceland_video_telemetry(uint32_t out[8]);

int sheng_fw_open(const char *path, void **handle, uint64_t *size);
int sheng_fw_read(void *handle, uint64_t offset, void *to, size_t length);
void sheng_fw_close(void *handle);
int armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *) __attribute__((weak_import));
int armcpu_spi_mask(uint32_t, bool) __attribute__((weak_import));

volatile int32_t native_video_stats[24];
char native_video_text[128];
volatile int32_t native_video_alloc[5];
char native_video_fw_text[4][100];
volatile uint32_t native_video_fw_lines;
char native_video_fw_error[6][200];
volatile uint32_t native_video_fw_errors;
}

namespace {
constexpr uint64_t kCarveout     = 0x9a600000ULL;
constexpr uint64_t kCarveoutSize = 0x00800000ULL; // 8 MiB video_mem
constexpr uint32_t kIntid        = 32u + QCOM_IRIS_SPI; // SPI 174 -> INTID 206
constexpr unsigned kPollBudget   = 1000u;
constexpr unsigned kSidCount     = 4u;
constexpr uint16_t kSids[kSidCount] = { 0x1940u, 0x1943u, 0x1944u, 0x1a20u };
constexpr uint32_t kWrapperEfuseMonitor = 0xb0008u;
const char kFirmware[] = "/private/var/firmware/vpu40_2v.mbn";

enum Stage { StMapped = 1, StDomain, StQueues, StInterrupt, StThreads, StReady };

struct Window {
    IOMemoryMap *map = nullptr;
    volatile uint8_t *va = nullptr;
    uint64_t size = 0;
};

bool mapWindow(Window &w, uint64_t base, uint64_t size, IOOptionBits cache = kIOMapInhibitCache) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    w.map = memory ? memory->map(kIOMapAnywhere | cache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress()) : nullptr;
    w.size = size;
    return w.va != nullptr;
}

void unmapWindow(Window &w) {
    if (w.map) w.map->release();
    w = {};
}

inline void barrier() { __asm__ volatile("dsb sy" ::: "memory"); }
inline uint32_t rd(const Window &w, uint64_t at) { return *reinterpret_cast<volatile uint32_t *>(w.va + at); }
inline void wr(const Window &w, uint64_t at, uint32_t val) { *reinterpret_cast<volatile uint32_t *>(w.va + at) = val; barrier(); }

uint64_t nowMs() {
    uint64_t ns;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ULL;
}

void cleanToPoc(const volatile void *start, size_t length) {
    uint64_t ctr;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const uintptr_t line = static_cast<uintptr_t>(4) << ((ctr >> 16) & 15);
    for (uintptr_t a = reinterpret_cast<uintptr_t>(start) & ~(line - 1);
         a < reinterpret_cast<uintptr_t>(start) + length; a += line) {
        __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
    }
    barrier();
}

void fail(int step, int error) {
    native_video_stats[1] = error;
    native_video_stats[0] = -step;
}

// ---- Page table backing store for ArmSmmu4KLive ----
struct TablePages {
    struct Page {
        uint64_t physical;
        volatile uint64_t *mapping;
        IOBufferMemoryDescriptor *memory;
    };
    Page *pages = nullptr;
    size_t count = 0, capacity = 0;
    uint64_t limit = 0;
    ArmSmmu4KTablePages provider = {};

    size_t lowerBound(uint64_t physical) const {
        size_t low = 0, high = count;
        while (low < high) {
            const size_t mid = low + (high - low) / 2;
            if (pages[mid].physical < physical) low = mid + 1;
            else high = mid;
        }
        return low;
    }

    static int allocate(void *cookie, uint64_t *physical, volatile uint64_t **mapping) {
        auto *self = static_cast<TablePages *>(cookie);
        if (self->count == self->capacity) {
            const size_t size = self->capacity ? self->capacity * 2 : 64;
            Page *made = IONewData(Page, size);
            if (!made) return 1;
            if (self->count) memcpy(made, self->pages, sizeof(Page) * self->count);
            if (self->pages) IODeleteData(self->pages, Page, self->capacity);
            self->pages = made;
            self->capacity = size;
        }
        IOBufferMemoryDescriptor *page = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
            kernel_task,
            static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous),
            4096, (self->limit - 1) & ~UINT64_C(4095));
        if (!page) return 1;
        if (page->prepare() != kIOReturnSuccess) { page->release(); return 1; }
        IOByteCount length = 0;
        const addr64_t at = page->getPhysicalSegment(0, &length, kIOMemoryMapperNone);
        void *virt = page->getBytesNoCopy();
        if (!at || (at & 4095) || at >= self->limit || length < 4096 || !virt) {
            page->complete();
            page->release();
            return 1;
        }
        memset(virt, 0, 4096);
        cleanToPoc(virt, 4096);
        const size_t i = self->lowerBound(at);
        memmove(self->pages + i + 1, self->pages + i, sizeof(Page) * (self->count - i));
        self->pages[i] = { at, static_cast<volatile uint64_t *>(virt), page };
        ++self->count;
        *physical = at;
        *mapping = static_cast<volatile uint64_t *>(virt);
        return 0;
    }

    static volatile uint64_t *find(void *cookie, uint64_t physical) {
        auto *self = static_cast<TablePages *>(cookie);
        const size_t i = self->lowerBound(physical);
        return (i < self->count && self->pages[i].physical == physical) ? self->pages[i].mapping : nullptr;
    }

    static int overlaps(void *cookie, uint64_t physical, uint64_t bytes) {
        auto *self = static_cast<TablePages *>(cookie);
        if (!bytes || !self->count) return 0;
        const size_t i = self->lowerBound(physical > 4095 ? physical - 4095 : 0);
        return (i < self->count && self->pages[i].physical < physical + bytes) ? 1 : 0;
    }
};

int publishTable(void *, volatile uint64_t *page, size_t bytes) {
    cleanToPoc(page, bytes);
    return 0;
}

struct Video {
    Window vpu, gcc, videocc, smmu;
    IOLock *lock = nullptr;
    struct qcom_iris_core core = {};
    struct qcom_iris_vpu_io vpuIo = {};
    struct kaanapali_video_cc_io ccIo = {};
    struct kaanapali_video_cc_state cc = {};
    struct qcom_iris_mmu mmu = {};
    TablePages tables = {};
    QcomIrisBuffer uc = {};
    unsigned smmuBank = 0, smmuAsid = 0, smmuSlots[kSidCount] = {};
    bool voted = false, ready = false, initSignalled = false;
    IOSimpleLock *irqLock = nullptr;
    unsigned irqDepth = 0;
    volatile uint32_t irqPending = 0;
    uint64_t suspendAt = 0, recoveryAt = 0;
    uint32_t workPending = 0;
};
Video *gVid = nullptr;
#define v (*gVid)

// ---- Register access callbacks ----
uint32_t vpuRead(void *, uint32_t offset) { return rd(v.vpu, offset); }
void vpuWrite(void *, uint32_t offset, uint32_t value) { wr(v.vpu, offset, value); }
void delayUs(void *, unsigned us) { IODelay(us); }

uint32_t ccRead(void *, enum kaanapali_video_cc_window w, uint32_t offset) {
    return rd(w == KaanapaliVideoGcc ? v.gcc : v.videocc, offset);
}
void ccWrite(void *, enum kaanapali_video_cc_window w, uint32_t offset, uint32_t value) {
    wr(w == KaanapaliVideoGcc ? v.gcc : v.videocc, offset, value);
}

int kitRead32(void *, size_t at, uint32_t *value) {
    if (at + 4 > v.smmu.size) return 1;
    *value = rd(v.smmu, at);
    return 0;
}
int kitRead64(void *, size_t at, uint64_t *value) {
    if (at + 8 > v.smmu.size || (at & 7)) return 1;
    *value = *reinterpret_cast<volatile uint64_t *>(v.smmu.va + at);
    return 0;
}
int kitWrite32(void *, size_t at, uint32_t value) {
    if (at + 4 > v.smmu.size) return 1;
    wr(v.smmu, at, value);
    return 0;
}
int kitWrite64(void *, size_t at, uint64_t value) {
    if (at + 8 > v.smmu.size || (at & 7)) return 1;
    *reinterpret_cast<volatile uint64_t *>(v.smmu.va + at) = value;
    barrier();
    return 0;
}
int kitBarrier(void *) { barrier(); return 0; }

// ---- SCM calls ----
struct ScmResult { int64_t x0; uint64_t x1; };
ScmResult scm(uint32_t svc, uint32_t command, unsigned count, uint64_t a, uint64_t b, uint64_t c, uint64_t d, unsigned rwSecond = 0) {
    ScmResult result = { -1, 0 };
    const uint32_t arginfo = qcom_scm_args(count, 0, rwSecond ? QCOM_SCM_RW : 0, 0);
    for (unsigned busy = 0; busy < 20u; ++busy) {
        uint64_t function = qcom_scm_fn(svc, command), session = 0;
        for (unsigned resumes = 0;;) {
            register uint64_t x0 __asm__("x0") = function;
            register uint64_t x1 __asm__("x1") = arginfo;
            register uint64_t x2 __asm__("x2") = a;
            register uint64_t x3 __asm__("x3") = b;
            register uint64_t x4 __asm__("x4") = c;
            register uint64_t x5 __asm__("x5") = d;
            register uint64_t x6 __asm__("x6") = session;
            register uint64_t x7 __asm__("x7") = 0;
            __asm__ volatile("smc #0"
                             : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
                             :: "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
            result = { static_cast<int64_t>(x0), x1 };
            if (static_cast<int64_t>(x0) != QCOM_SCM_INTERRUPTED || ++resumes > 100000u) break;
            function = QCOM_SCM_INTERRUPTED;
            session = x6;
        }
        if (result.x0 != QCOM_SCM_V2_EBUSY) break;
        IOSleep(30);
    }
    if (result.x0 || result.x1) {
        native_video_stats[12] = static_cast<int32_t>(result.x0);
        native_video_stats[13] = static_cast<int32_t>(result.x1);
    }
    return result;
}
inline bool scmOk(const ScmResult &r) { return r.x0 == 0 && r.x1 == 0; }
constexpr uint32_t kSvcBoot = 0x01u, kBootSetRemoteState = 0x0au, kSvcMp = 0x0cu, kMpVideoVar = 0x08u;

// ---- Core platform ops ----
int powerOnController(void *) {
    if (!v.voted) {
        uint32_t mask = 0;
        const int rc = iceland_video_rpmh_vote(&mask);
        native_video_stats[14] = static_cast<int32_t>(mask);
        if (rc) {
            iceland_power_log("[video] RPMh vote failed rc=%d mask=0x%x\n", rc, mask);
            return -EIO;
        }
        v.voted = true;
    }
    if (!kaanapali_video_cc_configure(&v.ccIo, &v.cc)) {
        native_video_stats[11] = static_cast<int32_t>(v.cc.failed_step | (v.cc.failed_value << 8));
        iceland_power_log("[video] VideoCC configure FAIL step=%u val=0x%x\n", v.cc.failed_step, v.cc.failed_value);
        return -EIO;
    }
    if (!kaanapali_video_cc_controller_on(&v.ccIo, &v.cc)) {
        native_video_stats[11] = static_cast<int32_t>(v.cc.failed_step | (v.cc.failed_value << 8));
        iceland_power_log("[video] VideoCC controller_on FAIL step=%u val=0x%x\n", v.cc.failed_step, v.cc.failed_value);
        return -EIO;
    }
    return 0;
}

int powerOnHardware(void *) {
    const uint32_t efuse = rd(v.vpu, kWrapperEfuseMonitor);
    if (kaanapali_video_cc_hardware_on(&v.ccIo, &v.cc, efuse)) return 0;
    native_video_stats[11] = static_cast<int32_t>(v.cc.failed_step | (v.cc.failed_value << 8));
    iceland_power_log("[video] VideoCC hardware_on FAIL efuse=0x%x step=%u val=0x%x\n",
                      efuse, v.cc.failed_step, v.cc.failed_value);
    return -EIO;
}

int setHwmode(void *) {
    kaanapali_iris_vpu4x_prepare_hwmode(&v.vpuIo);
    if (kaanapali_video_cc_hardware_mode(&v.ccIo, &v.cc, true)) return 0;
    native_video_stats[11] = static_cast<int32_t>(v.cc.failed_step | (v.cc.failed_value << 8));
    iceland_power_log("[video] VideoCC hwmode(1) failed step=%u val=0x%x\n",
                      v.cc.failed_step, v.cc.failed_value);
    return -EIO;
}

void powerOffHardware(void *) {
    (void)kaanapali_video_cc_hardware_mode(&v.ccIo, &v.cc, false);
    kaanapali_video_cc_hardware_off(&v.ccIo, &v.cc);
}

void powerOffController(void *) {
    kaanapali_video_cc_controller_off(&v.ccIo, &v.cc);
    kaanapali_video_cc_unconfigure(&v.ccIo, &v.cc);
    if (v.voted) {
        (void)iceland_video_rpmh_unvote();
        v.voted = false;
    }
}

int fileRead(void *context, uint64_t offset, void *to, size_t length) {
    return sheng_fw_read(context, offset, to, length);
}

void copyToDevice(volatile uint8_t *dst, const uint8_t *src, size_t n) {
    size_t i = 0;
    if (((uintptr_t)dst & 7u) == 0 && ((uintptr_t)src & 7u) == 0) {
        for (; i + 8u <= n; i += 8u) {
            uint64_t val;
            memcpy(&val, src + i, 8u);
            *reinterpret_cast<volatile uint64_t *>(dst + i) = val;
        }
    }
    for (; i < n; ++i) dst[i] = src[i];
}

void zeroDevice(volatile uint8_t *dst, size_t n) {
    size_t i = 0;
    while (i < n && (((uintptr_t)(dst + i)) & 7u) != 0) dst[i++] = 0;
    for (; i + 8u <= n; i += 8u) *reinterpret_cast<volatile uint64_t *>(dst + i) = 0ULL;
    for (; i < n; ++i) dst[i] = 0;
}

int loadFirmwareImage() {
    void *file = nullptr;
    uint64_t size = 0;
    int rc = sheng_fw_open(kFirmware, &file, &size);
    if (rc) {
        iceland_power_log("[video] fw open %s failed rc=%d\n", kFirmware, rc);
        return -rc;
    }
    QcomMdtImage *image = IOMallocType(QcomMdtImage);
    IOBufferMemoryDescriptor *meta = nullptr;
    Window region = {};
    rc = qcom_mdt_parse(image, size, fileRead, file) ? -EINVAL : 0;
    if (!rc && qcom_mdt_span(image) > kCarveoutSize) rc = -EINVAL;
    const uint64_t bytes = rc ? 0 : qcom_mdt_metadata_size(image);
    if (!rc) {
        meta = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
            kernel_task,
            static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous),
            bytes, 0xfffffffffffff000ULL);
        if (!meta || meta->prepare() != kIOReturnSuccess) rc = -ENOMEM;
    }
    if (!rc) {
        uint8_t *va = static_cast<uint8_t *>(meta->getBytesNoCopy());
        if (qcom_mdt_metadata(image, fileRead, file, va, bytes)) rc = -EIO;
        else cleanToPoc(va, bytes);
    }
    ScmResult sr = {};
    if (!rc) {
        IOByteCount segLen = 0;
        const uint64_t metaPhys = meta->getPhysicalSegment(0, &segLen, kIOMemoryMapperNone);
        sr = scm(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_INIT_IMAGE, 2, QCOM_IRIS_PAS_ID, metaPhys, 0, 0, 1);
        if (!scmOk(sr)) {
            iceland_power_log("[video] PAS_INIT_IMAGE failed x0=%lld x1=0x%llx\n",
                              (long long)sr.x0, (unsigned long long)sr.x1);
            rc = -EIO;
        }
    }
    if (!rc && image->relocatable) {
        sr = scm(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_MEM_SETUP, 3, QCOM_IRIS_PAS_ID,
                 kCarveout, qcom_mdt_span(image), 0);
        if (!scmOk(sr)) {
            iceland_power_log("[video] PAS_MEM_SETUP failed x0=%lld x1=0x%llx span=0x%llx\n",
                              (long long)sr.x0, (unsigned long long)sr.x1,
                              (unsigned long long)qcom_mdt_span(image));
            rc = -EIO;
        }
    }
    const bool initialized = !rc;
    if (!rc) {
        if (!mapWindow(region, kCarveout, kCarveoutSize, kIOMapWriteCombineCache)) rc = -ENOMEM;
    }
    constexpr size_t kChunk = 256u * 1024u;
    uint8_t *bounce = rc ? nullptr : static_cast<uint8_t *>(IOMallocData(kChunk));
    if (!rc && !bounce) rc = -ENOMEM;
    for (unsigned i = 0; !rc && i < image->count; ++i) {
        const QcomMdtSegment &s = image->segment[i];
        uint64_t at = 0;
        if (!s.load) continue;
        if (qcom_mdt_place(image, i, kCarveout, kCarveoutSize, &at)) { rc = -EINVAL; break; }
        volatile uint8_t *to = region.va + at;
        for (uint64_t done = 0; !rc && done < s.file_size;) {
            const size_t n = (s.file_size - done < kChunk) ? static_cast<size_t>(s.file_size - done) : kChunk;
            if (sheng_fw_read(file, s.file_offset + done, bounce, n)) { rc = -EIO; break; }
            copyToDevice(to + done, bounce, n);
            done += n;
        }
        if (!rc && s.memory_size > s.file_size) {
            zeroDevice(to + s.file_size, static_cast<size_t>(s.memory_size - s.file_size));
        }
    }
    barrier();
    if (bounce) IOFreeData(bounce, kChunk);
    unmapWindow(region);
    if (!rc) {
        sr = scm(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_AUTH_AND_RESET, 1, QCOM_IRIS_PAS_ID, 0, 0, 0);
        if (!scmOk(sr)) {
            iceland_power_log("[video] PAS_AUTH_AND_RESET failed x0=%lld x1=0x%llx\n",
                              (long long)sr.x0, (unsigned long long)sr.x1);
            rc = -EIO;
        }
    }
    if (!rc) {
        // SM8850P (Canoe / Iris 4.0) msm_vidc_mem_protect_video_regions_v2:
        //   Call 1: region=1 (SEC_NON_PIXEL), 0, start=0x01000000, size=0x24800000
        //   Call 2: region=5 (NON_SECURE),    0, start=0x25800000, size=0xda400000
        sr = scm(kSvcMp, kMpVideoVar, 4, 1ULL, 0ULL, 0x01000000ULL, 0x24800000ULL);
        if (!scmOk(sr)) {
            iceland_power_log("[video] CP_CONFIG_V2(1) failed x0=%lld x1=0x%llx\n",
                              (long long)sr.x0, (unsigned long long)sr.x1);
            rc = -EIO;
        }
        if (!rc) {
            sr = scm(kSvcMp, kMpVideoVar, 4, 5ULL, 0ULL, 0x25800000ULL, 0xda400000ULL);
            if (!scmOk(sr)) {
                iceland_power_log("[video] CP_CONFIG_V2(5) failed x0=%lld x1=0x%llx\n",
                                  (long long)sr.x0, (unsigned long long)sr.x1);
                rc = -EIO;
            }
        }
        if (rc) {
            scm(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_SHUTDOWN, 1, QCOM_IRIS_PAS_ID, 0, 0, 0);
        }
    } else if (initialized) {
        scm(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_SHUTDOWN, 1, QCOM_IRIS_PAS_ID, 0, 0, 0);
    }
    if (meta) { meta->complete(); meta->release(); }
    IOFreeType(image, QcomMdtImage);
    sheng_fw_close(file);
    if (!rc) {
        iceland_power_log("[video] fw %s loaded (%llu B -> 0x%llx PAS %u)\n",
                          kFirmware, (unsigned long long)size, (unsigned long long)kCarveout, QCOM_IRIS_PAS_ID);
    }
    return rc;
}

int loadFirmware(void *) {
    const int rc = loadFirmwareImage();
    native_video_stats[10] = rc;
    return rc;
}

void unloadFirmware(void *) {
    scm(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_SHUTDOWN, 1, QCOM_IRIS_PAS_ID, 0, 0, 0);
}

int setRemoteState(void *, bool resume) {
    return scmOk(scm(kSvcBoot, kBootSetRemoteState, 2, resume ? 1 : 0, 0, 0, 0)) ? 0 : -EIO;
}

void irqDepth(int change) {
    const IOInterruptState state = IOSimpleLockLockDisableInterrupt(v.irqLock);
    const unsigned before = v.irqDepth;
    v.irqDepth = (change > 0) ? before + 1 : (before ? before - 1 : 0);
    if (!before && v.irqDepth) armcpu_spi_mask(kIntid, true);
    else if (before && !v.irqDepth) armcpu_spi_mask(kIntid, false);
    IOSimpleLockUnlockEnableInterrupt(v.irqLock, state);
}
void enableIrq(void *) { irqDepth(-1); }
void disableIrq(void *) { irqDepth(1); }

void primary(void *) {
    irqDepth(1);
    native_video_stats[3] = native_video_stats[3] + 1;
    __atomic_store_n(&v.irqPending, 1u, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&v.irqPending);
}

bool waitInit(void *, unsigned ms) {
    uint64_t deadline;
    clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
    while (!v.initSignalled && mach_absolute_time() < deadline) {
        IOLockSleepDeadline(v.lock, &v.initSignalled, deadline, THREAD_UNINT);
    }
    const bool signalled = v.initSignalled;
    v.initSignalled = false;
    return signalled;
}
void signalInit(void *) {
    v.initSignalled = true;
    IOLockWakeup(v.lock, &v.initSignalled, false);
}

void scheduleWork(uint64_t *slot, unsigned ms) {
    *slot = nowMs() + ms;
    if (!*slot) *slot = 1;
    __atomic_store_n(&v.workPending, 1u, __ATOMIC_RELEASE);
    thread_wakeup(reinterpret_cast<event_t>(&v.workPending));
}
void scheduleRecovery(void *, unsigned ms) { scheduleWork(&v.recoveryAt, ms); }
void scheduleSuspend(void *, unsigned ms) { scheduleWork(&v.suspendAt, ms); }
uint64_t nowOp(void *) { return nowMs(); }

void logText(void *, const char *text) {
    if (!strncmp(text, "video-firmware", 14) || !strncmp(text, "vfw", 3)) {
        strlcpy(native_video_text, text, sizeof native_video_text);
        iceland_power_log("[video] %s\n", text);
    } else {
        const uint32_t n = native_video_fw_lines;
        strlcpy(native_video_fw_text[n & 3], text, sizeof native_video_fw_text[0]);
        native_video_fw_lines = n + 1;
        if (!strncmp(text, "<VFW_E", 6) && !strnstr(text, "ParseC2SysPacket", 120)) {
            const uint32_t e = native_video_fw_errors;
            strlcpy(native_video_fw_error[e < 2 ? e : 2 + (e & 3)], text, sizeof native_video_fw_error[0]);
            native_video_fw_errors = e + 1;
            iceland_power_log("[video] %s\n", text);
        } else if (!strncmp(text, "iris:", 5)) {
            iceland_power_log("[video] %s\n", text);
        }
    }
}

const struct qcom_iris_core_ops kOps = {
    nullptr, powerOnController, powerOnHardware, setHwmode, powerOffHardware, powerOffController,
    loadFirmware, unloadFirmware, setRemoteState, enableIrq, disableIrq,
    waitInit, signalInit, scheduleRecovery, scheduleSuspend, nowOp, logText,
};

void note() {
    native_video_stats[5] = static_cast<int32_t>(v.core.state);
    native_video_stats[6] = static_cast<int32_t>(v.core.last_error);
    native_video_stats[7] = static_cast<int32_t>(v.core.recoveries);
    native_video_stats[15] = static_cast<int32_t>(v.mmu.last_status);
    native_video_stats[16] = static_cast<int32_t>(v.mmu.iova.allocated / 4096);
}

void irqThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "iceland-video-irq");
    for (;;) {
        assert_wait((event_t)&v.irqPending, THREAD_UNINT);
        if (__atomic_exchange_n(&v.irqPending, 0u, __ATOMIC_ACQ_REL)) {
            clear_wait(current_thread(), THREAD_AWAKENED);
        } else {
            thread_block(THREAD_CONTINUE_NULL);
            __atomic_store_n(&v.irqPending, 0u, __ATOMIC_RELEASE);
        }
        IOLockLock(v.lock);
        const bool enable = qcom_iris_core_thread(&v.core);
        native_video_stats[4] = native_video_stats[4] + 1;
        note();
        IOLockUnlock(v.lock);
        if (enable) irqDepth(-1);
    }
}

void workThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "iceland-video-work");
    for (;;) {
        IOLockLock(v.lock);
        const uint64_t now = nowMs();
        if (v.recoveryAt && now >= v.recoveryAt) {
            v.recoveryAt = 0;
            qcom_iris_core_recover(&v.core);
        }
        if (v.suspendAt && nowMs() >= v.suspendAt) {
            v.suspendAt = 0;
            const bool was = v.core.suspended;
            qcom_iris_core_autosuspend(&v.core);
            if (!was && v.core.suspended) native_video_stats[8] = native_video_stats[8] + 1;
        }
        note();
        uint64_t next = UINT64_MAX;
        if (v.recoveryAt && v.recoveryAt < next) next = v.recoveryAt;
        if (v.suspendAt && v.suspendAt < next) next = v.suspendAt;
        IOLockUnlock(v.lock);
        if (next == UINT64_MAX) {
            assert_wait(reinterpret_cast<event_t>(&v.workPending), THREAD_UNINT);
        } else {
            const uint64_t t = nowMs();
            uint64_t deadline;
            clock_interval_to_deadline(next > t ? static_cast<uint32_t>(next - t) : 0u, kMillisecondScale, &deadline);
            assert_wait_deadline(reinterpret_cast<event_t>(&v.workPending), THREAD_UNINT, deadline);
        }
        if (__atomic_exchange_n(&v.workPending, 0u, __ATOMIC_ACQ_REL)) {
            clear_wait(current_thread(), THREAD_AWAKENED);
        } else {
            thread_block(THREAD_CONTINUE_NULL);
            __atomic_store_n(&v.workPending, 0u, __ATOMIC_RELEASE);
        }
    }
}

// ---- VPU DMA memory mapping ----
void *hostAllocate(void *, size_t bytes) { return IOMallocData(bytes); }
void hostRelease(void *, void *memory, size_t bytes) { IOFreeData(memory, bytes); }

int mapPrepared(IOMemoryDescriptor *memory, uint64_t first, uint64_t end, uint32_t align, uint32_t *iova) {
    size_t count = 0;
    for (uint64_t at = first; at < end;) {
        IOByteCount length = 0;
        const addr64_t pa = memory->getPhysicalSegment(at, &length, kIOMemoryMapperNone);
        if (!pa || (pa & 4095) || !length) return -EFAULT;
        if (pa + length > (UINT64_C(1) << v.mmu.arena.config.output_bits)) return -EFAULT;
        at += (length > end - at) ? (end - at) : length;
        ++count;
    }
    struct qcom_iris_segment *segments = IONewData(struct qcom_iris_segment, count);
    if (!segments) return -ENOMEM;
    size_t n = 0;
    for (uint64_t at = first; at < end; ++n) {
        IOByteCount length = 0;
        const addr64_t pa = memory->getPhysicalSegment(at, &length, kIOMemoryMapperNone);
        const uint64_t take = (length > end - at) ? (end - at) : length;
        segments[n] = { pa, (take + 4095) & ~UINT64_C(4095) };
        at += take;
    }
    const int rc = qcom_iris_mmu_map(&v.mmu, segments, count, align, iova);
    IODeleteData(segments, struct qcom_iris_segment, count);
    return rc;
}

// ---- Gunyah-safe SM8850P Apps SMMU translating domain setup (NEVER touches SCR0) ----
int setupSmmuDomain() {
    const uint32_t id0 = rd(v.smmu, 0x20u);
    const uint32_t id1 = rd(v.smmu, 0x24u);
    const uint32_t id2 = rd(v.smmu, 0x28u);
    if (id0 == 0xffffffffu || id1 == 0xffffffffu || id2 == 0xffffffffu) return -EIO;

    unsigned nsmr = id0 & 0xffu;
    if (nsmr > 128u) nsmr = 128u;
    const unsigned banks = id1 & 0xffu;
    const unsigned s2 = (id1 >> 16) & 0xffu;
    const unsigned pages = 1u << (((id1 >> 28) & 7u) + 1u);
    const unsigned stride = (id1 >> 31) ? 0x10000u : 0x1000u;
    if (nsmr < 8u || banks < 4u || banks > 128u || s2 >= banks ||
        static_cast<uint64_t>(2u) * pages * stride > v.smmu.size) {
        return -ENOTSUP;
    }

    static const uint8_t kOas[6] = { 32, 36, 40, 42, 44, 48 };
    const unsigned code = (id2 >> 4) & 15u;
    const unsigned output = (code < 6u) ? kOas[code] : 0u;
    if (!output) return -ENOTSUP;

    // UFS census before touching SMMU
    const uint32_t ufsSmr0 = rd(v.smmu, 0x800u);
    const uint32_t ufsS2cr0 = rd(v.smmu, 0xc00u);
    if (ufsSmr0 == 0xffffffffu || ufsS2cr0 == 0xffffffffu) return -EIO;
    uint32_t ufsCbOff = 0, ufsSctlr = 0, ufsTtbr0 = 0;
    if (((ufsS2cr0 >> 16) & 3u) == 0u && (ufsS2cr0 & 0xffu) < banks) {
        ufsCbOff = (pages + (ufsS2cr0 & 0xffu)) * stride;
        ufsSctlr = rd(v.smmu, ufsCbOff + 0x00u);
        ufsTtbr0 = rd(v.smmu, ufsCbOff + 0x20u);
    }

    bool usedBank[128] = {};
    bool slotTaken[128] = {};
    unsigned slots[kSidCount];
    for (unsigned k = 0; k < kSidCount; ++k) slots[k] = 0xffffffffu;

    for (unsigned i = 0; i < nsmr; ++i) {
        const uint32_t smr = rd(v.smmu, 0x800u + 4u * i);
        if (!(smr & 0x80000000u)) continue;
        slotTaken[i] = true;
        const uint32_t s2cr = rd(v.smmu, 0xc00u + 4u * i);
        if (((s2cr >> 16) & 3u) == 0u && (s2cr & 0xffu) < banks) {
            usedBank[s2cr & 0xffu] = true;
        }
        const uint32_t mask = (smr >> 16) & 0x7fffu;
        for (unsigned k = 0; k < kSidCount; ++k) {
            if (((smr ^ kSids[k]) & 0x7fffu & ~mask) == 0u) {
                if (mask != 0u || slots[k] != 0xffffffffu) return -EBUSY;
                slots[k] = i;
            }
        }
    }

    // Pick free SMR slots from top down (nsmr-1 .. 1) to stay clear of UFS (slot 0) and bottom-up Wi-Fi/USB allocators.
    for (unsigned k = 0; k < kSidCount; ++k) {
        if (slots[k] != 0xffffffffu) continue;
        for (unsigned i = nsmr; i-- > 1u;) {
            if (!slotTaken[i]) {
                slots[k] = i;
                slotTaken[i] = true;
                break;
            }
        }
        if (slots[k] == 0xffffffffu) return -ENOSPC;
    }

    v.tables.limit = UINT64_C(1) << output;
    v.tables.provider = { &v.tables, TablePages::allocate, TablePages::find, TablePages::overlaps };
    const struct qcom_iris_mmu_memory memory = { nullptr, hostAllocate, hostRelease };
    const ArmSmmu4KLiveVisibility visibility = { nullptr, publishTable };
    int rc = qcom_iris_mmu_prepare(&v.mmu, &memory, &v.tables.provider, &visibility, output);
    if (rc) return rc;

    const ArmSmmu4KIo kit = { nullptr, static_cast<size_t>(v.smmu.size), kitRead32, kitRead64, kitWrite32, kitWrite64, kitBarrier };

    // Scan disabled, unreferenced S1 banks from banks-2 down to max(s2, 1) (skipping bypass bank banks-1 and bank 0).
    // Note: on Qualcomm MMU-500, a disabled bank's reset SCTLR may have non-zero default bits (only bit 0 M is enable).
    bool programmed = false;
    unsigned chosenBank = 0, chosenAsid = 0, tried = 0;
    const unsigned minBank = (s2 > 1u) ? s2 : 1u;
    for (unsigned b = banks - 1u; b-- > minBank;) {
        if (usedBank[b]) continue;
        const uint32_t sctlr = rd(v.smmu, (pages + b) * stride);
        if ((sctlr & 1u) != 0u || sctlr == 0xffffffffu) continue;
        ++tried;
        const unsigned asid = 0x100u + b;
        v.mmu.poisoned = false;
        rc = qcom_iris_mmu_program(&v.mmu, &kit, b, asid, kPollBudget);
        if (rc == 0) {
            chosenBank = b;
            chosenAsid = asid;
            programmed = true;
            break;
        }
        iceland_power_log("[video] SMMU bank %u (sctlr=%08x) rejected rc=%d st=%u\n",
                          b, sctlr, rc, (unsigned)v.mmu.last_status);
    }
    if (!programmed) {
        iceland_power_log("[video] SMMU no bank (id=%08x,%08x,%08x banks=%u s2=%u tried=%u)\n",
                          id0, id1, id2, banks, s2, tried);
        return rc ? rc : -ENOSPC;
    }

    // Route all 4 VPU non-secure SIDs: S2CR first (TRANSLATE -> chosenBank), then SMR (VALID | sid), with readback.
    for (unsigned k = 0; k < kSidCount; ++k) {
        const unsigned s = slots[k];
        wr(v.smmu, 0xc00u + 4u * s, chosenBank);
        if (rd(v.smmu, 0xc00u + 4u * s) != chosenBank) return -EIO;
        wr(v.smmu, 0x800u + 4u * s, 0x80000000u | kSids[k]);
        if (rd(v.smmu, 0x800u + 4u * s) != (0x80000000u | kSids[k])) return -EIO;
        v.smmuSlots[k] = s;
    }

    // Verify UFS census unchanged
    if (rd(v.smmu, 0x800u) != ufsSmr0 || rd(v.smmu, 0xc00u) != ufsS2cr0 ||
        (ufsCbOff && (rd(v.smmu, ufsCbOff + 0x00u) != ufsSctlr || rd(v.smmu, ufsCbOff + 0x20u) != ufsTtbr0))) {
        iceland_power_log("[video] WARNING: UFS SMMU census mismatch after video route\n");
    }

    v.smmuBank = chosenBank;
    v.smmuAsid = chosenAsid;
    native_video_stats[2] = static_cast<int32_t>(chosenBank | (chosenAsid << 8) | (output << 24));
    native_video_stats[15] = static_cast<int32_t>(v.mmu.last_status);
    iceland_power_log("[video] SMMU bank=%u asid=0x%x oas=%u slots=(%u,%u,%u,%u) for SIDs (1940,1943,1944,1a20)\n",
                      chosenBank, chosenAsid, output, slots[0], slots[1], slots[2], slots[3]);
    return 0;
}

bool start() {
    gVid = static_cast<Video *>(IOMallocZeroData(sizeof(Video)));
    if (!gVid) { fail(StMapped, -ENOMEM); return false; }
    if (!mapWindow(v.vpu, KAANAPALI_IRIS_BASE, KAANAPALI_IRIS_SIZE) ||
        !mapWindow(v.gcc, KAANAPALI_GCC_BASE, KAANAPALI_GCC_SIZE) ||
        !mapWindow(v.videocc, KAANAPALI_VIDEO_CC_BASE, KAANAPALI_VIDEO_CC_SIZE) ||
        !mapWindow(v.smmu, KAANAPALI_APPS_SMMU_BASE, KAANAPALI_APPS_SMMU_SIZE)) {
        fail(StMapped, -ENOMEM);
        return false;
    }
    v.lock = IOLockAlloc();
    v.irqLock = IOSimpleLockAlloc();
    if (!v.lock || !v.irqLock) { fail(StMapped, -ENOMEM); return false; }
    v.vpuIo = { nullptr, vpuRead, vpuWrite, delayUs };
    v.ccIo = { nullptr, ccRead, ccWrite, delayUs };
    native_video_stats[0] = StMapped;

    const int smmuRc = setupSmmuDomain();
    if (smmuRc) {
        iceland_power_log("[video] SMMU setup failed rc=%d status=%u\n", smmuRc, (unsigned)v.mmu.last_status);
        fail(StDomain, smmuRc);
        return false;
    }
    native_video_stats[0] = StDomain;

    // UC region: queue table + HFI queues + SFR (1 MiB aligned in IOVA).
    const uint32_t region = qcom_iris_uc_region_size();
    {
        IOBufferMemoryDescriptor *memory = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
            kernel_task, static_cast<IOOptionBits>(kIODirectionInOut), region,
            ((UINT64_C(1) << v.mmu.arena.config.output_bits) - 1) & ~UINT64_C(4095));
        if (!memory || memory->prepare() != kIOReturnSuccess) {
            if (memory) memory->release();
            fail(StQueues, -ENOMEM);
            return false;
        }
        bzero(memory->getBytesNoCopy(), region);
        uint32_t iova = 0;
        const int rc = mapPrepared(memory, 0, region, 1u << 20, &iova);
        if (rc) {
            memory->complete();
            memory->release();
            fail(StQueues, rc);
            return false;
        }
        v.uc = { memory, iova, 0, region, memory->getBytesNoCopy(), nullptr };
    }
    uint8_t *base = static_cast<uint8_t *>(v.uc.cpu);
    const struct qcom_iris_queues queues = { base, v.uc.iova };
    // SM8850P Iris VPU 4.0 has num_vpp_pipe = 2
    qcom_iris_core_setup(&v.core, &kOps, &v.vpuIo, &queues,
                         reinterpret_cast<volatile uint32_t *>(base + QCOM_IRIS_QUEUE_BYTES),
                         v.uc.iova + static_cast<uint32_t>(QCOM_IRIS_QUEUE_BYTES), 2u);
    {
        uint32_t logging = 1;
        PE_parse_boot_argn("log-video", &logging, sizeof logging);
        if (logging) v.core.debug_level = 1u | 2u | 8u;
    }
    native_video_stats[0] = StQueues;

    v.irqDepth = 1;
    if (!armcpu_spi_attach || !armcpu_spi_mask ||
        armcpu_spi_attach(kIntid, false, primary, nullptr, nullptr, nullptr)) {
        fail(StInterrupt, -EIO);
        return false;
    }
    armcpu_spi_mask(kIntid, true);
    native_video_stats[0] = StInterrupt;

    thread_t thread = nullptr;
    if (kernel_thread_start(irqThread, nullptr, &thread) != KERN_SUCCESS) { fail(StThreads, -ENOMEM); return false; }
    thread_deallocate(thread);
    if (kernel_thread_start(workThread, nullptr, &thread) != KERN_SUCCESS) { fail(StThreads, -ENOMEM); return false; }
    thread_deallocate(thread);

    __atomic_store_n(&v.ready, true, __ATOMIC_RELEASE);
    native_video_stats[0] = StReady;
    return true;
}
}  // namespace

extern "C" void kaanapali_video_hw_swmode(void) {
    if (gVid) (void)kaanapali_video_cc_hardware_mode(&v.ccIo, &v.cc, false);
}

extern "C" void iceland_video_dump_boot_state(void) {
    if (!gVid || !v.vpu.va || !v.smmu.va || !v.videocc.va || !v.gcc.va) return;
    const uint32_t tzCpu  = rd(v.vpu, 0xc0010u);
    const uint32_t pwrSt  = rd(v.vpu, 0xb0080u);
    const uint32_t clkCfg = rd(v.vpu, 0xb0088u);
    const uint32_t intrSt = rd(v.vpu, 0xb000cu);
    const uint32_t intrMk = rd(v.vpu, 0xb0010u);
    const uint32_t spare0 = rd(v.vpu, 0xb0078u);
    const uint32_t cInit  = rd(v.vpu, 0xa0048u);
    const uint32_t ucAddr = rd(v.vpu, 0xa0064u);
    iceland_power_log("[video-dbg] vpu: tzCpu=0x%x pwr=0x%x clkCfg=0x%x intr=(0x%x/0x%x) sp0=0x%x init=0x%x uc=0x%x\n",
                      tzCpu, pwrSt, clkCfg, intrSt, intrMk, spare0, cInit, ucAddr);
    const uint32_t gfsr   = rd(v.smmu, 0x48u);
    const uint32_t gfs0   = rd(v.smmu, 0x50u);
    const uint32_t gfs1   = rd(v.smmu, 0x54u);
    const uint32_t id1    = rd(v.smmu, 0x24u);
    const unsigned pages  = 1u << (((id1 >> 28) & 7u) + 1u);
    const unsigned stride = (id1 >> 31) ? 0x10000u : 0x1000u;
    const uint64_t cb     = static_cast<uint64_t>(pages + v.smmuBank) * stride;
    const uint32_t sctlr  = rd(v.smmu, cb + 0x00u);
    const uint32_t fsr    = rd(v.smmu, cb + 0x58u);
    const uint32_t farLo  = rd(v.smmu, cb + 0x60u);
    const uint32_t farHi  = rd(v.smmu, cb + 0x64u);
    const uint32_t fsynr0 = rd(v.smmu, cb + 0x68u);
    iceland_power_log("[video-dbg] smmu: gfsr=0x%x gfs=(0x%x,0x%x) cb%u sctlr=0x%x fsr=0x%x far=0x%x%08x fsynr0=0x%x\n",
                      gfsr, gfs0, gfs1, v.smmuBank, sctlr, fsr, farHi, farLo, fsynr0);
    const uint32_t pll0M  = rd(v.videocc, 0x0000u);
    const uint32_t mvs0c  = rd(v.videocc, 0x8164u);
    const uint32_t mvs0cf = rd(v.videocc, 0x8174u);
    const uint32_t axi1   = rd(v.gcc, 0x3202cu);
    const uint32_t axi0   = rd(v.gcc, 0x32018u);
    iceland_power_log("[video-dbg] cc: pll0=0x%x mvs0c=0x%x mvs0cf=0x%x axi1=0x%x axi0=0x%x\n",
                      pll0M, mvs0c, mvs0cf, axi1, axi0);
}

bool QcomIrisDeviceReady(void) { return gVid && __atomic_load_n(&v.ready, __ATOMIC_ACQUIRE); }
IOLock *QcomIrisDeviceLock(void) { return gVid ? v.lock : nullptr; }
struct qcom_iris_core *QcomIrisDeviceCore(void) { return QcomIrisDeviceReady() ? &v.core : nullptr; }

int QcomIrisDeviceAllocate(uint64_t bytes, QcomIrisBuffer *b) {
    *b = {};
    bytes = (bytes + 4095) & ~UINT64_C(4095);
    const uint64_t limit = UINT64_C(1) << v.mmu.arena.config.output_bits;
    IOBufferMemoryDescriptor *memory = limit >= (UINT64_C(1) << 36)
        ? IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task,
              static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPageable), bytes, 4096)
        : IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
              static_cast<IOOptionBits>(kIODirectionInOut), bytes, (limit - 1) & ~UINT64_C(4095));
    const auto refused = [&](int step, int result) {
        native_video_alloc[0] = native_video_alloc[0] + 1;
        native_video_alloc[1] = static_cast<int32_t>(bytes >> 12);
        native_video_alloc[2] = step;
        native_video_alloc[3] = result;
        native_video_alloc[4] = static_cast<int32_t>(v.mmu.arena.config.output_bits);
    };
    if (!memory) { refused(1, 0); return -ENOMEM; }
    if (const IOReturn wired = memory->prepare(); wired != kIOReturnSuccess) {
        refused(2, static_cast<int>(wired));
        memory->release();
        return -ENOMEM;
    }
    bzero(memory->getBytesNoCopy(), static_cast<size_t>(bytes));
    uint32_t iova = 0;
    const int rc = mapPrepared(memory, 0, bytes, 4096, &iova);
    if (rc) {
        refused(3, rc);
        memory->complete();
        memory->release();
        return rc;
    }
    *b = { memory, iova, 0, bytes, memory->getBytesNoCopy(), nullptr };
    native_video_stats[17] = native_video_stats[17] + 1;
    return 0;
}

int QcomIrisDeviceMap(IOMemoryDescriptor *memory, uint64_t offset, uint64_t length, QcomIrisBuffer *b) {
    *b = {};
    if (!memory || !length || offset + length > memory->getLength() || offset + length < offset) return -EINVAL;
    const uint64_t first = offset & ~UINT64_C(4095);
    const uint64_t end = (offset + length + 4095) & ~UINT64_C(4095);
    if (memory->prepare(kIODirectionInOut) != kIOReturnSuccess) return -ENOMEM;
    memory->retain();
    uint32_t iova = 0;
    const int rc = mapPrepared(memory, first, end > memory->getLength() ? memory->getLength() : end, 4096, &iova);
    if (rc) {
        memory->complete(kIODirectionInOut);
        memory->release();
        return rc;
    }
    *b = { memory, iova, first, end - first, nullptr, nullptr };
    native_video_stats[17] = native_video_stats[17] + 1;
    return 0;
}

void QcomIrisDeviceRelease(QcomIrisBuffer *b) {
    if (!b->memory) return;
    if (qcom_iris_mmu_unmap(&v.mmu, b->iova, (b->bytes + 4095) & ~UINT64_C(4095))) { *b = {}; return; }
    b->memory->complete(kIODirectionInOut);
    b->memory->release();
    native_video_stats[17] = native_video_stats[17] - 1;
    *b = {};
}

int QcomIrisDeviceSend(const void *message, uint32_t size) { return qcom_iris_core_send(&v.core, message, size); }

bool QcomIrisDeviceWait(struct qcom_iris_session *s, unsigned ms) {
    uint64_t deadline;
    clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
    while (!s->responded && s->state != QcomIrisError && mach_absolute_time() < deadline) {
        IOLockSleepDeadline(v.lock, s, deadline, THREAD_UNINT);
    }
    return s->responded;
}

void QcomIrisDeviceSignal(struct qcom_iris_session *s) { IOLockWakeup(v.lock, s, false); }

int QcomIrisDeviceAllocateInternal(uint32_t bytes, uint64_t *device_addr, void **handle) {
    QcomIrisBuffer *b = IOMallocType(QcomIrisBuffer);
    const int rc = QcomIrisDeviceAllocate(bytes, b);
    if (rc) { IOFreeType(b, QcomIrisBuffer); return rc; }
    *device_addr = b->iova;
    *handle = b;
    return 0;
}

void QcomIrisDeviceReleaseInternal(void *handle) {
    auto *b = static_cast<QcomIrisBuffer *>(handle);
    if (!b) return;
    QcomIrisDeviceRelease(b);
    IOFreeType(b, QcomIrisBuffer);
}

extern "C" void iceland_video_telemetry(uint32_t out[8]) {
    if (!out) return;
    if (!gVid || !__atomic_load_n(&v.ready, __ATOMIC_ACQUIRE)) {
        for (unsigned i = 0; i < 8u; ++i) out[i] = 0u;
        return;
    }
    const bool active = v.cc.controller_on || v.cc.hardware_on;
    const uint32_t opened = iris_media_stats[0];
    const uint32_t closed = iris_media_stats[1];
    out[0] = 1u;                                                // ready
    out[1] = active ? 1u : 0u;                                  // active (1=running, 0=power-collapsed)
    out[2] = active ? 666u : 0u;                                // MVS0C clock MHz
    out[3] = (opened >= closed) ? (opened - closed) : 0u;       // active decode sessions
    out[4] = iris_media_stats[11];                              // decoded frames returned
    out[5] = static_cast<uint32_t>(native_video_stats[8]);      // idle power-collapse suspends
    out[6] = iris_media_stats[8];                               // last coded (width << 16) | height
    out[7] = native_video_fw_errors;                            // firmware error count
}

extern "C" void iceland_video_probe(void) {
    unsigned enabled = 1;
    PE_parse_boot_argn("icevideo", &enabled, sizeof enabled);
    if (!enabled) return;
    if (!start()) {
        iceland_power_log("[video] Iris VPU 4.0 init failed stage=%d err=%d\n",
                          (int)native_video_stats[0], (int)native_video_stats[1]);
        return;
    }
    const int vtRc = vt_paravirt_attach();
    iceland_power_log("[video] Iris VPU 4.0 ready (uc=0x%x, spi=%u, vtpv=%d)\n",
                      v.uc.iova, kIntid, vtRc);
}
