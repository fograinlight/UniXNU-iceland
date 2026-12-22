// SPDX-License-Identifier: BSD-2-Clause-Patent
// OnePlus Pad 3 Pro (OPD2513 / SM8850P) ADSP (LPASS) PAS Cold Boot + SMP2P + AOSS QMP + RPMh + GLINK Driver.
// Verified SM8850P live.dts constants:
//   SMEM 0x81d00000 (2 MiB), TCSR mutex 3 at 0x01f43000, IPCC 0x01106000 (SPI 0xf6 = 246),
//   AOSS QMP 0x0c300000 (0x400), APPS RSC DRV2 0x18920000 (TCS 0xd00, SPI 5), CMDDB 0x81c60000,
//   adspslpi 0xa1400000 (80 MiB, PAS 1), adsp_dtb 0xa1380000 (512 KiB, PAS 36).
// Firmware loaded in-place read-only from modem_a/modem_b FAT32 (/image/adsp_dtb.b00.. & adsp.b00..) via AdspFirmware.c.
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <sys/errno.h>
#include <pexpert/pexpert.h>
#include <string.h>

extern "C" {
#include "QcomGlink.h"
#include "QcomMdt.h"
#include "QcomQmp.h"
#include "QcomRpmh.h"
#include "QcomScm.h"
#include "QcomSmem.h"
#include "QcomSmp2p.h"
#include "ShengAdsp.h"
int sheng_fw_open(const char *path, void **handle, uint64_t *size);
int sheng_fw_read(void *handle, uint64_t offset, void *to, size_t length);
void sheng_fw_close(void *handle);
int armcpu_spi_attach(uint32_t, bool, void (*)(void *), void *, uint32_t *, uint64_t *) __attribute__((weak_import));
volatile int32_t native_adsp_stats[16] = {};
volatile int32_t native_adsp_audio[8] = {};
char native_adsp_text[96] = {};
}

namespace {
enum Stage {
    StMapped = 1, StSurveyed = 2, StFirmware = 3, StSmp2p = 4, StDoorbells = 5, StLoadState = 6,
    StRails = 7, StDtb = 8, StLoaded = 9, StStarted = 10, StReady = 11, StGlink = 12, StChannel = 13,
};
constexpr uint64_t kSmem = 0x81d00000ULL, kSmemSize = 0x200000ULL;
constexpr uint64_t kMutex = 0x01f40000ULL + 3ULL * 0x1000ULL;
constexpr uint64_t kIpcc = 0x01106000ULL, kAoss = 0x0c300000ULL;
constexpr uint64_t kRscDrv = 0x18920000ULL, kRscTcs = 0xd00ULL;
constexpr uint64_t kCmdDb = 0x81c60000ULL, kCmdDbSize = 0x20000ULL;
constexpr uint64_t kAdspBase = 0xa1400000ULL, kAdspSize = 0x5000000ULL;
constexpr uint64_t kDtbBase  = 0xa1380000ULL, kDtbSize  = 0x0080000ULL;
constexpr uint32_t kPasAdsp = 1u, kPasDtb = 36u, kRemotePid = 2u;
constexpr uint32_t kItemIn = 443u, kItemOut = 429u, kItemCrash = 423u;
constexpr uint32_t kItemGlinkDesc = 478u, kItemGlinkTx = 479u, kItemGlinkRx = 480u, kGlinkFifo = 0x4000u;
constexpr uint32_t kSpiIpcc = 0xf6u, kSpiRsc = 5u;
constexpr uint32_t kFatal = 1u << 0, kReady = 1u << 1, kHandover = 1u << 2;
constexpr uint32_t kEvSmp2p = 1u, kEvGlink = 2u, kEvAop = 4u, kEvRsc = 8u, kEvSend = 16u;
constexpr unsigned kClients = 4u, kQueue = 32u;

struct Window { IOMemoryMap *map = nullptr; volatile uint8_t *va = nullptr; };
bool mapWindow(Window &w, uint64_t base, uint64_t size, IOOptionBits cache = kIOMapInhibitCache) {
    IODeviceMemory *memory = IODeviceMemory::withRange(base, size);
    w.map = memory ? memory->map(kIOMapAnywhere | cache) : nullptr;
    if (memory) memory->release();
    w.va = w.map ? reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}
void unmap(Window &w) { if (w.map) w.map->release(); w = {}; }
uint32_t rd(const Window &w, uint64_t at) { return *reinterpret_cast<volatile uint32_t *>(w.va + at); }
void wr(const Window &w, uint64_t at, uint32_t value) {
    *reinterpret_cast<volatile uint32_t *>(w.va + at) = value;
    __asm__ volatile("dsb sy" ::: "memory");
}
void fail(int step, int error) { native_adsp_stats[1] = error; native_adsp_stats[0] = -step; }
void stage(int value) { native_adsp_stats[0] = value; }
void note(const char *prefix, const char *text) {
    size_t at = 0;
    for (; prefix[at] && at < sizeof native_adsp_text - 1; ++at) native_adsp_text[at] = prefix[at];
    for (size_t i = 0; text[i] && at < sizeof native_adsp_text - 1; ++i) native_adsp_text[at++] = text[i];
    native_adsp_text[at] = 0;
}

Window gSmemW, gMutex, gIpcc, gAoss, gRsc;
QcomSmem gSmem;
QcomSmemPartition gPart;
QcomSmp2p gP2p;
int gStopEntry = -1;
QcomQmp gQmp;
QcomGlink gGlink;
bool gGlinkStarted = false;
QcomRscLayout gLayout;
uint32_t gRscIrqBits = 0;
volatile uint32_t gPending = 0, gRscDone = 0;

struct Message { uint32_t length; uint8_t data[SHENG_ADSP_MAX_MESSAGE]; };
}  // namespace

struct ShengAdspChannel {
    char name[QCOM_GLINK_NAME];
    uint32_t intent_size, intent_count;
    int initiator;
    ShengAdspClient client;
    void *context;
    uint8_t *storage;
    QcomGlinkChannel *glink;
    Message *queue;
    uint32_t head, count;
};

namespace {
ShengAdspChannel gClients[kClients];
uint32_t gClientCount = 0;
IOLock *gClientLock = nullptr;

void wake(uint32_t bits) {
    __atomic_fetch_or(&gPending, bits, __ATOMIC_RELEASE);
    thread_wakeup((event_t)&gPending);
}

void ipccDrain() {
    uint32_t bits = 0;
    for (unsigned n = 0; n < 32u; ++n) {
        const uint32_t id = rd(gIpcc, QCOM_IPCC_RECV_ID);
        if (id == QCOM_IPCC_NONE) break;
        wr(gIpcc, QCOM_IPCC_RECV_CLEAR, id);
        if (id == qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_SMP2P)) bits |= kEvSmp2p;
        else if (id == qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_GLINK_QMP)) bits |= kEvGlink;
        else if (id == qcom_ipcc_id(QCOM_IPCC_CLIENT_AOP, QCOM_IPCC_SIGNAL_GLINK_QMP)) bits |= kEvAop;
    }
    if (bits) __atomic_fetch_or(&gPending, bits, __ATOMIC_RELEASE);
}

void ipccIrq(void *) {
    uint32_t bits = 0;
    for (unsigned n = 0; n < 32u; ++n) {
        const uint32_t id = rd(gIpcc, QCOM_IPCC_RECV_ID);
        if (id == QCOM_IPCC_NONE) break;
        wr(gIpcc, QCOM_IPCC_RECV_CLEAR, id);
        if (id == qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_SMP2P)) bits |= kEvSmp2p;
        else if (id == qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_GLINK_QMP)) bits |= kEvGlink;
        else if (id == qcom_ipcc_id(QCOM_IPCC_CLIENT_AOP, QCOM_IPCC_SIGNAL_GLINK_QMP)) bits |= kEvAop;
    }
    native_adsp_stats[2] = native_adsp_stats[2] + 1;
    if (bits) wake(bits);
}

void rscIrq(void *) {
    const uint32_t status = rd(gRsc, kRscTcs + gLayout.irq_status) & gRscIrqBits;
    if (!status) return;
    wr(gRsc, kRscTcs + gLayout.irq_clear, status);
    __atomic_fetch_or(&gRscDone, status, __ATOMIC_RELEASE);
    native_adsp_stats[15] = native_adsp_stats[15] + (1 << 16);
    wake(kEvRsc);
}

uint32_t waitEvents(uint32_t ms) {
    uint32_t bits = __atomic_exchange_n(&gPending, 0u, __ATOMIC_ACQ_REL);
    if (bits) return bits;
    assert_wait_timeout((event_t)&gPending, THREAD_UNINT, ms, kMillisecondScale);
    bits = __atomic_exchange_n(&gPending, 0u, __ATOMIC_ACQ_REL);
    if (bits) { clear_wait(current_thread(), THREAD_AWAKENED); return bits; }
    thread_block(THREAD_CONTINUE_NULL);
    return __atomic_exchange_n(&gPending, 0u, __ATOMIC_ACQ_REL);
}

void ring(uint32_t client, uint32_t signal) { wr(gIpcc, QCOM_IPCC_SEND, qcom_ipcc_id(client, signal)); }
void kickAop(void *) { ring(QCOM_IPCC_CLIENT_AOP, QCOM_IPCC_SIGNAL_GLINK_QMP); }
void kickGlink(void *) { ring(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_GLINK_QMP); }
void kickSmp2p() { ring(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_SMP2P); }

bool lockSmem() {
    for (unsigned i = 0; i < 1000u; ++i) {
        wr(gMutex, 0u, 1u);
        if (rd(gMutex, 0u) == 1u) return true;
        IODelay(10);
    }
    return false;
}
void unlockSmem() { wr(gMutex, 0u, 0u); }
int allocItem(uint16_t item, uint32_t size) {
    if (!lockSmem()) return -16;
    const int rc = qcom_smem_alloc(&gSmem, &gPart, item, size);
    unlockSmem();
    return rc == QcomSmemExists ? 0 : rc;
}
volatile uint8_t *item(uint16_t id, uint32_t *size) {
    uint32_t at = 0, bytes = 0;
    if (qcom_smem_find(&gSmem, &gPart, id, &at, &bytes)) return nullptr;
    if (size) *size = bytes;
    return gSmemW.va + at;
}

void readCrashReason() {
    QcomSmemPartition global;
    uint32_t at = 0, size = 0;
    if (qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global) ||
        qcom_smem_find(&gSmem, &global, kItemCrash, &at, &size) || !size)
        return;
    char text[80];
    size_t n = 0;
    for (; n < sizeof text - 1 && n < size; ++n) {
        const char c = (char)gSmemW.va[at + n];
        if (!c) break;
        text[n] = (c >= 32 && c < 127) ? c : '.';
    }
    text[n] = 0;
    if (n) {
        note("crash: ", text);
        IOLog("iceland-adsp: crash reason: %s\n", text);
    }
}

void survey() {
    int32_t bits = 0;
    if (!qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_APPS, kRemotePid, &gPart)) {
        bits |= 1 << 8;
        const uint16_t ids[5] = { kItemIn, kItemOut, kItemGlinkDesc, kItemGlinkTx, kItemGlinkRx };
        for (unsigned i = 0; i < 5u; ++i) if (item(ids[i], nullptr)) bits |= 1 << i;
    }
    QcomSmemPartition global;
    if (!qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &global)) bits |= 1 << 9;
    native_adsp_stats[4] = bits;
    native_adsp_stats[3] = -1;
    if (volatile uint8_t *in = item(kItemIn, nullptr)) {
        QcomSmp2p view = {};
        view.in = reinterpret_cast<volatile uint32_t *>(in);
        view.local_pid = 0; view.remote_pid = kRemotePid;
        const int index = qcom_smp2p_check_in(view.in, 0, kRemotePid) ? -1 : qcom_smp2p_find_in(&view, "slave-kernel");
        if (index >= 0) native_adsp_stats[3] = (int32_t)qcom_smp2p_in_value(&view, index);
    }
    const uint32_t up = 0xffffu;
    native_adsp_stats[5] = (rd(gAoss, 0) == 0x4d41494cu ? 1 : 0) << 12 | (rd(gAoss, 0xc) == up) << 8 |
                           (rd(gAoss, 0x24) == up) << 9 | (rd(gAoss, 0x14) == up) << 10 | (rd(gAoss, 0x2c) == up) << 11;
    native_adsp_stats[6] = (int32_t)rd(gRsc, 0);
    readCrashReason();
}

void service(uint32_t bits);

bool readCmdDb(uint8_t *copy) {
    Window db = {};
    if (!mapWindow(db, kCmdDb, kCmdDbSize)) return false;
    for (uint64_t i = 0; i < kCmdDbSize; i += 4) { const uint32_t w = rd(db, i); memcpy(copy + i, &w, 4); }
    unmap(db);
    return true;
}

QcomRpmhResource gLcx, gLmx, gXo;
int gTcs = -1;
IOLock *gRpmhLock = nullptr;
uint8_t *gCmdDbCache = nullptr;

bool ensureRpmhReady() {
    if (!gRsc.va) {
        if (!mapWindow(gRsc, kRscDrv, 0x10000ULL)) return false;
        gLayout = qcom_rsc_layout(rd(gRsc, 0));
    }
    if (gTcs < 0) {
        gTcs = 1; // TCS 1 (TCS 0 is used by IcelandWcnPower)
        gRscIrqBits = 1u << gTcs;
        wr(gRsc, kRscTcs + 0, rd(gRsc, kRscTcs + 0) | gRscIrqBits);
    }
    if (!gCmdDbCache) {
        uint8_t *copy = static_cast<uint8_t *>(IOMallocData(kCmdDbSize));
        if (copy && readCmdDb(copy)) {
            gCmdDbCache = copy;
        } else if (copy) {
            IOFreeData(copy, kCmdDbSize);
        }
    }
    return gRsc.va != 0 && gCmdDbCache != nullptr;
}

bool rpmhSendOneLocked(uint32_t addr, uint32_t val) {
    if (!addr || !ensureRpmhReady()) return false;
    QcomRpmhWrite writes[16];
    const unsigned n = qcom_rpmh_active_request(&gLayout, (unsigned)gTcs, &addr, &val, 1u, writes, 16);
    if (!n) return false;
    __atomic_store_n(&gRscDone, 0u, __ATOMIC_RELEASE);
    for (unsigned i = 0; i < n; ++i) wr(gRsc, kRscTcs + writes[i].offset, writes[i].value);
    uint64_t deadline;
    clock_interval_to_deadline(100, kMillisecondScale, &deadline);
    bool done = false;
    while (mach_absolute_time() < deadline) {
        if ((__atomic_load_n(&gRscDone, __ATOMIC_ACQUIRE) & gRscIrqBits) ||
            (rd(gRsc, kRscTcs + gLayout.irq_status) & gRscIrqBits)) {
            done = true;
            break;
        }
        IODelay(50);
    }
    const unsigned m = qcom_rpmh_finish(&gLayout, (unsigned)gTcs, writes, 16);
    for (unsigned i = 0; i < m; ++i) wr(gRsc, kRscTcs + writes[i].offset, writes[i].value);
    return done;
}

uint32_t rpmhLookupLocked(const char *name) {
    if (!name || !ensureRpmhReady()) return 0;
    QcomRpmhResource res = {};
    return !qcom_cmd_db_find(gCmdDbCache, kCmdDbSize, name, &res) ? res.address : 0;
}

int vote(uint32_t lcx, uint32_t lmx, uint32_t xo = 0) {
    if (gRpmhLock) IOLockLock(gRpmhLock);
    if (gTcs < 0) {
        gTcs = 1; // TCS 1 (TCS 0 is used by IcelandWcnPower)
        gRscIrqBits = 1u << gTcs;
        wr(gRsc, kRscTcs + 0, rd(gRsc, kRscTcs + 0) | gRscIrqBits);
    }
    uint32_t addresses[3] = { gLcx.address, gLmx.address, gXo.address };
    uint32_t values[3]    = { lcx, lmx, xo };
    const unsigned cnt    = (gXo.address && xo) ? 3u : 2u;
    QcomRpmhWrite writes[16];
    const unsigned n = qcom_rpmh_active_request(&gLayout, (unsigned)gTcs, addresses, values, cnt, writes, 16);
    if (!n) { if (gRpmhLock) IOLockUnlock(gRpmhLock); return -22; }
    __atomic_store_n(&gRscDone, 0u, __ATOMIC_RELEASE);
    for (unsigned i = 0; i < n; ++i) wr(gRsc, kRscTcs + writes[i].offset, writes[i].value);
    uint64_t deadline;
    clock_interval_to_deadline(100, kMillisecondScale, &deadline);
    while (!(__atomic_load_n(&gRscDone, __ATOMIC_ACQUIRE) & gRscIrqBits) && mach_absolute_time() < deadline) service(waitEvents(20));
    bool done = (__atomic_load_n(&gRscDone, __ATOMIC_ACQUIRE) & gRscIrqBits) != 0;
    if (!done && (rd(gRsc, kRscTcs + gLayout.irq_status) & gRscIrqBits)) done = true;
    const unsigned m = qcom_rpmh_finish(&gLayout, (unsigned)gTcs, writes, 16);
    for (unsigned i = 0; i < m; ++i) wr(gRsc, kRscTcs + writes[i].offset, writes[i].value);
    native_adsp_stats[15] = (native_adsp_stats[15] & ~0xffff) | (int32_t)(lcx | (lmx << 8) | (done ? 0u : (1u << 15)));
    if (gRpmhLock) IOLockUnlock(gRpmhLock);
    return 0;
}

int voteBcm(uint32_t addr, uint32_t val) {
    if (gRpmhLock) IOLockLock(gRpmhLock);
    bool ok = rpmhSendOneLocked(addr, val);
    if (gRpmhLock) IOLockUnlock(gRpmhLock);
    return ok ? 0 : -22;
}

struct ScmResult { int64_t x0; uint64_t x1; };
ScmResult scm(uint32_t command, uint32_t arginfo, uint64_t a, uint64_t b, uint64_t c) {
    ScmResult result = { -1, 0 };
    for (unsigned busy = 0; busy < 20u; ++busy) {
        uint64_t function = qcom_scm_fn(QCOM_SCM_SVC_PIL, command), session = 0;
        unsigned resumes = 0;
        for (;;) {
            register uint64_t x0 __asm__("x0") = function, x1 __asm__("x1") = arginfo, x2 __asm__("x2") = a, x3 __asm__("x3") = b,
                              x4 __asm__("x4") = c, x5 __asm__("x5") = 0, x6 __asm__("x6") = session, x7 __asm__("x7") = 0;
            __asm__ volatile("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
                             :: "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory");
            result = { (int64_t)x0, x1 };
            if ((int64_t)x0 != QCOM_SCM_INTERRUPTED || ++resumes > 100000u) break;
            function = QCOM_SCM_INTERRUPTED;
            session = x6;
        }
        if (result.x0 != QCOM_SCM_V2_EBUSY) break;
        IOSleep(30);
    }
    native_adsp_stats[13] = (int32_t)result.x0;
    native_adsp_stats[14] = (int32_t)result.x1;
    return result;
}
bool scmOk(const ScmResult &r) { return r.x0 == 0 && r.x1 == 0; }

void cleanToPoc(const void *start, size_t length) {
    uint64_t ctr;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const uintptr_t line = static_cast<uintptr_t>(4) << ((ctr >> 16) & 15);
    for (uintptr_t a = reinterpret_cast<uintptr_t>(start) & ~(line - 1); a < reinterpret_cast<uintptr_t>(start) + length; a += line)
        __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
}

struct Image {
    void *file;
    uint64_t size;
    QcomMdtImage mdt;
    IOBufferMemoryDescriptor *meta;
};
Image gDtbImage, gAdspImage;

int fileRead(void *context, uint64_t offset, void *to, size_t length) { return sheng_fw_read(context, offset, to, length); }
void release(Image &image) {
    if (image.file) sheng_fw_close(image.file);
    if (image.meta) image.meta->release();
    image.file = nullptr; image.meta = nullptr;
}
int openImage(Image &image, const char *path) {
    int rc = sheng_fw_open(path, &image.file, &image.size);
    if (rc) { image.file = nullptr; return rc; }
    rc = qcom_mdt_parse(&image.mdt, image.size, fileRead, image.file);
    return rc ? 1000 - rc : 0;
}
int authenticateHeader(Image &image, uint32_t pas, uint64_t base) {
    const uint64_t bytes = qcom_mdt_metadata_size(&image.mdt);
    image.meta = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(kernel_task,
        (IOOptionBits)kIODirectionInOut | (IOOptionBits)kIOMemoryPhysicallyContiguous, bytes, 0xfffffffffffff000ull);
    if (!image.meta || image.meta->prepare() != kIOReturnSuccess) return -12;
    uint8_t *va = static_cast<uint8_t *>(image.meta->getBytesNoCopy());
    if (qcom_mdt_metadata(&image.mdt, fileRead, image.file, va, bytes)) return -5;
    cleanToPoc(va, bytes);
    const uint64_t phys = image.meta->getPhysicalSegment(0, nullptr, kIOMemoryMapperNone);
    IOLog("iceland-adsp: PAS(%u) calling INIT_IMAGE bytes=%llu phys=0x%llx span=0x%llx reloc=%u\n",
          pas, (unsigned long long)bytes, (unsigned long long)phys,
          (unsigned long long)qcom_mdt_span(&image.mdt), (unsigned)image.mdt.relocatable);
    ScmResult r = scm(QCOM_SCM_PAS_INIT_IMAGE, qcom_scm_args(2, QCOM_SCM_VAL, QCOM_SCM_RW, 0), pas, phys, 0);
    if (!scmOk(r)) {
        IOLog("iceland-adsp: PAS_INIT_IMAGE(pas=%u phys=0x%llx) failed x0=%lld x1=0x%llx\n",
              pas, (unsigned long long)phys, (long long)r.x0, (unsigned long long)r.x1);
        return -1;
    }
    IOLog("iceland-adsp: PAS(%u) INIT_IMAGE OK! calling MEM_SETUP(base=0x%llx span=0x%llx)\n",
          pas, (unsigned long long)base, (unsigned long long)qcom_mdt_span(&image.mdt));
    if (image.mdt.relocatable) {
        r = scm(QCOM_SCM_PAS_MEM_SETUP, qcom_scm_args(3, 0, 0, 0), pas, base, qcom_mdt_span(&image.mdt));
        if (!scmOk(r)) {
            IOLog("iceland-adsp: PAS_MEM_SETUP(pas=%u base=0x%llx span=0x%llx) failed x0=%lld x1=0x%llx\n",
                  pas, (unsigned long long)base, (unsigned long long)qcom_mdt_span(&image.mdt),
                  (long long)r.x0, (unsigned long long)r.x1);
            return -2;
        }
    }
    IOLog("iceland-adsp: PAS(%u) MEM_SETUP OK!\n", pas);
    return 0;
}
void copyToDevice(volatile uint8_t *dst, const uint8_t *src, size_t n) {
    size_t i = 0;
    if (((uintptr_t)dst & 7u) == 0 && ((uintptr_t)src & 7u) == 0) {
        for (; i + 8u <= n; i += 8u) {
            uint64_t v;
            memcpy(&v, src + i, 8u);
            *reinterpret_cast<volatile uint64_t *>(dst + i) = v;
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
int loadSegments(Image &image, uint64_t base, uint64_t size) {
    IOLog("iceland-adsp: loadSegments base=0x%llx size=0x%llx segs=%u\n",
          (unsigned long long)base, (unsigned long long)size, image.mdt.count);
    Window region = {};
    if (!mapWindow(region, base, size, kIOMapWriteCombineCache)) {
        IOLog("iceland-adsp: loadSegments mapWindow failed\n");
        return -12;
    }
    IOLog("iceland-adsp: loadSegments mapped va=0x%llx\n", (unsigned long long)(uintptr_t)region.va);
    constexpr size_t kChunk = 256 * 1024;
    uint8_t *bounce = static_cast<uint8_t *>(IOMallocData(kChunk));
    int rc = bounce ? 0 : -12;
    unsigned loaded = 0;
    for (unsigned i = 0; !rc && i < image.mdt.count; ++i) {
        const QcomMdtSegment &s = image.mdt.segment[i];
        uint64_t at = 0;
        if (!s.load) continue;
        if (qcom_mdt_place(&image.mdt, i, base, size, &at)) { rc = -7; break; }
        if (loaded < 3u || (loaded % 10u) == 0u) {
            IOLog("iceland-adsp: seg[%u] at=0x%llx foff=0x%llx fsz=0x%llx msz=0x%llx\n",
                  i, (unsigned long long)at, (unsigned long long)s.file_offset,
                  (unsigned long long)s.file_size, (unsigned long long)s.memory_size);
        }
        volatile uint8_t *to = region.va + at;
        for (uint64_t done = 0; !rc && done < s.file_size;) {
            const size_t n = (s.file_size - done < kChunk) ? (size_t)(s.file_size - done) : kChunk;
            if (sheng_fw_read(image.file, s.file_offset + done, bounce, n)) { rc = -5; break; }
            if (loaded == 0u && done == 0u) {
                IOLog("iceland-adsp: seg[%u] first read OK (%zu B), writing to 0x%llx...\n",
                      i, n, (unsigned long long)(base + at));
            }
            copyToDevice(to + done, bounce, n);
            done += n;
        }
        if (!rc && s.memory_size > s.file_size) {
            zeroDevice(to + s.file_size, (size_t)(s.memory_size - s.file_size));
        }
        if (loaded == 0u && !rc) {
            IOLog("iceland-adsp: seg[%u] write+zero OK!\n", i);
        }
        ++loaded;
    }
    __asm__ volatile("dsb sy" ::: "memory");
    if (bounce) IOFreeData(bounce, kChunk);
    unmap(region);
    IOLog("iceland-adsp: loadSegments done rc=%d loaded=%u\n", rc, loaded);
    return rc;
}

uint32_t gSlave = 0;
bool gHandedOver = false;
void serviceSmp2p() {
    if (!gP2p.in) {
        if (volatile uint8_t *in = item(kItemIn, nullptr)) gP2p.in = reinterpret_cast<volatile uint32_t *>(in);
        else return;
    }
    uint32_t value = 0, changed = 0;
    if (qcom_smp2p_service(&gP2p, "slave-kernel", &value, &changed)) kickSmp2p();
    gSlave = value;
    native_adsp_stats[3] = (int32_t)value;
    if (changed & value & kFatal) readCrashReason();
    if ((value & kHandover) && !gHandedOver) {
        gHandedOver = true;
        vote(0, 0);
    }
}

void applyClients();
void pumpSends();
void serviceGlink() {
    if (!gGlinkStarted) return;
    if (!gGlink.rx.data) {
        uint32_t size = 0;
        if (volatile uint8_t *rx = item(kItemGlinkRx, &size)) qcom_glink_set_rx(&gGlink, rx, size);
    }
    qcom_glink_poll(&gGlink);
    pumpSends();
    uint32_t up = 0;
    for (unsigned i = 0; i < gClientCount; ++i) if (gClients[i].glink && gClients[i].glink->up) up |= 1u << i;
    native_adsp_stats[9] = (int32_t)gGlink.rx_messages;
    native_adsp_stats[10] = (int32_t)gGlink.tx_messages;
    native_adsp_stats[11] = (int32_t)(up | ((uint32_t)gGlink.version_agreed << 14) | ((uint32_t)gGlink.broken << 15));
    native_adsp_stats[12] = (int32_t)gGlink.unknown_opens;
    if (gGlink.version_agreed && native_adsp_stats[0] >= StReady && native_adsp_stats[0] < StGlink) stage(StGlink);
    if (up && native_adsp_stats[0] >= StGlink) stage(StChannel);
}
void service(uint32_t bits) {
    ipccDrain();
    bits |= __atomic_exchange_n(&gPending, 0u, __ATOMIC_ACQ_REL);
    if (bits & kEvAop) qcom_qmp_step(&gQmp);
    serviceSmp2p();
    if (gGlinkStarted) { applyClients(); serviceGlink(); }
}
template <typename F> bool waitUntil(uint32_t ms, F done) {
    uint64_t deadline;
    clock_interval_to_deadline(ms, kMillisecondScale, &deadline);
    while (!done()) {
        const uint64_t now = mach_absolute_time();
        if (now >= deadline) return done();
        uint64_t left = 0;
        absolutetime_to_nanoseconds(deadline - now, &left);
        uint32_t slice = (uint32_t)(left / 1000000) + 1;
        if (slice > 20u) slice = 20u;
        service(waitEvents(slice));
    }
    return true;
}

void clientState(void *context, QcomGlinkChannel *, int up) {
    ShengAdspChannel *c = static_cast<ShengAdspChannel *>(context);
    if (c->client.state) c->client.state(c->context, up);
}
void clientReceive(void *context, QcomGlinkChannel *, const uint8_t *data, uint32_t length) {
    ShengAdspChannel *c = static_cast<ShengAdspChannel *>(context);
    if (c->client.receive) c->client.receive(c->context, data, length);
}
void applyClients() {
    if (!gGlinkStarted) return;
    const QcomGlinkClient glue = { clientState, clientReceive };
    IOLockLock(gClientLock);
    for (unsigned i = 0; i < gClientCount; ++i) {
        ShengAdspChannel &c = gClients[i];
        if (!c.glink) c.glink = qcom_glink_channel(&gGlink, c.name, c.intent_size, c.intent_count, c.storage, &glue, &c, c.initiator);
    }
    IOLockUnlock(gClientLock);
}
void pumpSends() {
    for (unsigned i = 0; i < gClientCount; ++i) {
        ShengAdspChannel &c = gClients[i];
        if (!c.glink || !c.glink->up) continue;
        for (;;) {
            IOLockLock(gClientLock);
            if (!c.count) { IOLockUnlock(gClientLock); break; }
            Message *m = &c.queue[c.head];
            IOLockUnlock(gClientLock);
            const int rc = qcom_glink_send(&gGlink, c.glink, m->data, m->length);
            if (rc != QcomGlinkOk) break;
            IOLockLock(gClientLock);
            c.head = (c.head + 1) % kQueue;
            c.count--;
            IOLockUnlock(gClientLock);
        }
    }
}

bool attachIrqs() {
    if (!armcpu_spi_attach) return false;
    int rc = 0;
    for (unsigned tries = 0;; ++tries) {
        rc = armcpu_spi_attach(32u + kSpiIpcc, false, ipccIrq, nullptr, nullptr, nullptr);
        if (rc != kIOReturnNotReady || tries == 120u) break;
        IOSleep(100);
    }
    if (rc) { fail(StDoorbells, rc); return false; }
    if (armcpu_spi_attach(32u + kSpiRsc, false, rscIrq, nullptr, nullptr, nullptr))
        native_adsp_stats[15] |= (0x80 << 16);
    wr(gIpcc, 0x08u, rd(gIpcc, 0x08u) | 1u); // IPCC_REG_CLIENT_CONFIG: enable client IRQ output
    const uint32_t enable[3] = {
        qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_SMP2P),
        qcom_ipcc_id(QCOM_IPCC_CLIENT_LPASS, QCOM_IPCC_SIGNAL_GLINK_QMP),
        qcom_ipcc_id(QCOM_IPCC_CLIENT_AOP, QCOM_IPCC_SIGNAL_GLINK_QMP),
    };
    for (uint32_t id : enable) wr(gIpcc, QCOM_IPCC_RECV_ENABLE, id);
    IOLog("iceland-adsp: IPCC attached spi=%u ver=0x%08x cfg=0x%08x\n",
          kSpiIpcc, rd(gIpcc, 0x00u), rd(gIpcc, 0x08u));
    return true;
}

int openPair(Image &dtb, Image &adsp, const char *source, char *path, size_t size) {
    const bool modem = !strcmp(source, "modem:");
    snprintf(path, size, modem ? "%sadsp_dtb" : "%s/adsp_dtb.mbn", source);
    int rc = openImage(dtb, path);
    if (rc) return rc;
    snprintf(path, size, modem ? "%sadsp" : "%s/adsp.mbn", source);
    if ((rc = openImage(adsp, path))) release(dtb);
    return rc;
}

int openFirmware(Image &dtb, Image &adsp, char *path, size_t size) {
    static const uint32_t pauses[] = { 1, 2, 4, 8 };
    const char *sources[2] = { "modem:", "/private/var/firmware/audio" };
    int rc = 0;
    for (unsigned i = 0;; ++i) {
        int first = 0;
        for (unsigned s = 0; s < 2u; ++s) {
            rc = openPair(dtb, adsp, sources[s], path, size);
            if (!rc) return 0;
            if (!s) first = rc;
            if (rc != ENOENT && rc != ENXIO && rc != EIO) return rc;
        }
        rc = first;
        if (i == sizeof pauses / sizeof pauses[0]) return rc;
        IOSleep(pauses[i] * 1000u);
    }
}

void shutdownDsp(bool dtb, bool adsp) {
    if (adsp) scm(QCOM_SCM_PAS_SHUTDOWN, qcom_scm_args(1, 0, 0, 0), kPasAdsp, 0, 0);
    if (dtb) scm(QCOM_SCM_PAS_SHUTDOWN, qcom_scm_args(1, 0, 0, 0), kPasDtb, 0, 0);
}

bool startColdBoot() {
    char path[112] = "";
    Image &dtb = gDtbImage, &adsp = gAdspImage;
    int rc = openFirmware(dtb, adsp, path, sizeof path);
    if (rc) {
        IOLog("iceland-adsp: openFirmware failed rc=%d path=%s\n", rc, path);
        note("fw: ", path);
        fail(StFirmware, rc);
        return false;
    }
    native_adsp_stats[7] = (int32_t)(adsp.size >> 10);
    stage(StFirmware);
    IOLog("iceland-adsp: firmware opened dtb=%llu B (%u segs) adsp=%llu B (%u segs)\n",
          (unsigned long long)dtb.size, dtb.mdt.count, (unsigned long long)adsp.size, adsp.mdt.count);

    if (native_adsp_stats[3] > 0) {
        IOLog("iceland-adsp: slave-kernel already active (0x%x), reusing\n", native_adsp_stats[3]);
        release(dtb); release(adsp);
        if (!attachIrqs()) return false;
        stage(StReady);
        return true;
    }

    if ((rc = allocItem(kItemOut, QCOM_SMP2P_ITEM_BYTES))) {
        IOLog("iceland-adsp: SMP2P alloc failed rc=%d\n", rc);
        fail(StSmp2p, rc); release(dtb); release(adsp); return false;
    }
    qcom_smp2p_init_out(&gP2p, reinterpret_cast<volatile uint32_t *>(item(kItemOut, nullptr)), 0, kRemotePid);
    gStopEntry = qcom_smp2p_add_entry(&gP2p, "master-kernel");
    stage(StSmp2p);

    if (!attachIrqs()) {
        IOLog("iceland-adsp: attachIrqs failed\n");
        release(dtb); release(adsp); return false;
    }
    kickSmp2p();
    stage(StDoorbells);

    qcom_qmp_init(&gQmp, reinterpret_cast<volatile uint32_t *>(gAoss.va), 0x400, kickAop, nullptr);
    for (int phase = 0; phase < 4 && qcom_qmp_step(&gQmp) > 0 && gQmp.state != QcomQmpOpen; ++phase)
        waitUntil(1000, [] { return qcom_qmp_step(&gQmp) == QcomQmpOpen || gQmp.state < 0; });
    native_adsp_stats[5] = (native_adsp_stats[5] & ~0xff) | (gQmp.state & 0xff);
    if (gQmp.state != QcomQmpOpen) {
        IOLog("iceland-adsp: AOSS QMP open failed state=%d\n", gQmp.state);
        fail(StLoadState, gQmp.state); release(dtb); release(adsp); return false;
    }
    qcom_qmp_send(&gQmp, "{class: image, res: load_state, name: adsp, val: on}");
    if (!waitUntil(1000, [] { return qcom_qmp_step(&gQmp) == QcomQmpOpen; })) {
        qcom_qmp_abandon(&gQmp);
        IOLog("iceland-adsp: AOSS QMP load_state timeout\n");
        fail(StLoadState, -60); release(dtb); release(adsp); return false;
    }
    stage(StLoadState);
    IOLog("iceland-adsp: AOSS QMP load_state=on OK\n");

    uint8_t *db = static_cast<uint8_t *>(IOMallocData(kCmdDbSize));
    uint32_t lcx = 0, lmx = 0, xo = 0;
    bool dbOk = false;
    uint32_t bcmAddrs[4] = {};
    static const char *const kAdspBcms[4] = { "LP0", "MC0", "SH0", "SN0" };
    if (db && readCmdDb(db)) {
        dbOk = !qcom_cmd_db_find(db, kCmdDbSize, "lcx.lvl", &gLcx) &&
               !qcom_cmd_db_find(db, kCmdDbSize, "lmx.lvl", &gLmx) &&
               !qcom_rpmh_level_index(&gLcx, 0xffffffffu, &lcx) &&
               !qcom_rpmh_level_index(&gLmx, 0xffffffffu, &lmx);
        if (!qcom_cmd_db_find(db, kCmdDbSize, "xo.lvl", &gXo)) {
            (void)qcom_rpmh_level_index(&gXo, 0xffffffffu, &xo);
        }
        for (unsigned b = 0; b < 4u; ++b) {
            QcomRpmhResource bRes = {};
            if (!qcom_cmd_db_find(db, kCmdDbSize, kAdspBcms[b], &bRes)) bcmAddrs[b] = bRes.address;
        }
    }
    if (db) IOFreeData(db, kCmdDbSize);
    if (!dbOk || (rc = vote(lcx, lmx, xo))) {
        IOLog("iceland-adsp: RPMh lcx/lmx/xo vote failed dbOk=%d rc=%d\n", dbOk ? 1 : 0, rc);
        fail(StRails, dbOk ? rc : -2); release(dtb); release(adsp); return false;
    }
    // Vote SM8850P ADSP interconnect BCMs (rproc_ddr + crypto_ddr: LP0, MC0, SH0, SN0)
    const uint32_t bcmVoteVal = (1u << 30) | (1u << 29) | (0x400u << 14) | 0x400u;
    uint32_t bcmMask = 0;
    for (unsigned b = 0; b < 4u; ++b) {
        if (bcmAddrs[b] && voteBcm(bcmAddrs[b], bcmVoteVal) == 0) bcmMask |= (1u << b);
    }
    stage(StRails);
    IOLog("iceland-adsp: RPMh lcx=%u(0x%x) lmx=%u(0x%x) xo=%u(0x%x) bcmMask=0x%x(LP0=%x,MC0=%x,SH0=%x,SN0=%x) st15=0x%x\n",
          lcx, gLcx.address, lmx, gLmx.address, xo, gXo.address, bcmMask,
          bcmAddrs[0], bcmAddrs[1], bcmAddrs[2], bcmAddrs[3], native_adsp_stats[15]);

    // Boot ADSP DTB (PAS 36)
    if ((rc = authenticateHeader(dtb, kPasDtb, kDtbBase))) {
        IOLog("iceland-adsp: PAS DTB(36) auth failed rc=%d x0=%d x1=0x%x\n", rc, native_adsp_stats[13], native_adsp_stats[14]);
        fail(StDtb, rc); vote(0, 0); release(dtb); release(adsp); return false;
    }
    if ((rc = loadSegments(dtb, kDtbBase, kDtbSize)) ||
        (rc = scmOk(scm(QCOM_SCM_PAS_AUTH_AND_RESET, qcom_scm_args(1, 0, 0, 0), kPasDtb, 0, 0)) ? 0 : -3)) {
        IOLog("iceland-adsp: PAS DTB(36) failed rc=%d x0=%d x1=0x%x\n", rc, native_adsp_stats[13], native_adsp_stats[14]);
        fail(StDtb, rc); vote(0, 0); release(dtb); release(adsp); return false;
    }
    stage(StDtb);
    IOLog("iceland-adsp: PAS DTB(36) AUTH_AND_RESET OK!\n");

    // Boot ADSP image (PAS 1)
    if ((rc = authenticateHeader(adsp, kPasAdsp, kAdspBase))) {
        IOLog("iceland-adsp: PAS ADSP(1) auth failed rc=%d x0=%d x1=0x%x\n", rc, native_adsp_stats[13], native_adsp_stats[14]);
        fail(StLoaded, rc); shutdownDsp(true, false); vote(0, 0); release(dtb); release(adsp); return false;
    }
    if ((rc = loadSegments(adsp, kAdspBase, kAdspSize))) {
        IOLog("iceland-adsp: PAS ADSP(1) load failed rc=%d\n", rc);
        fail(StLoaded, rc); shutdownDsp(true, false); vote(0, 0); release(dtb); release(adsp); return false;
    }
    stage(StLoaded);
    IOLog("iceland-adsp: PAS ADSP(1) segments loaded into 0x%llx, calling AUTH_AND_RESET...\n", (unsigned long long)kAdspBase);
    const uint64_t began = mach_absolute_time();
    if (!scmOk(scm(QCOM_SCM_PAS_AUTH_AND_RESET, qcom_scm_args(1, 0, 0, 0), kPasAdsp, 0, 0))) {
        IOLog("iceland-adsp: PAS ADSP(1) AUTH_AND_RESET failed x0=%d x1=0x%x\n", native_adsp_stats[13], native_adsp_stats[14]);
        fail(StStarted, -3); shutdownDsp(true, false); vote(0, 0); release(dtb); release(adsp); return false;
    }
    stage(StStarted);
    IOLog("iceland-adsp: PAS ADSP(1) AUTH_AND_RESET OK, waiting SMP2P slave-kernel READY...\n");

    const bool ready = waitUntil(6000, [] { serviceSmp2p(); return (gSlave & (kReady | kFatal)) != 0; });
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time() - began, &ns);
    native_adsp_stats[8] = (int32_t)(ns / 1000000);
    release(dtb);
    release(adsp);
    if (!ready || (gSlave & kFatal)) {
        readCrashReason();
        // Also check crash item 423 in APPS<->ADSP partition and check SMEM 443 in GLOBAL partition
        uint32_t cSz = 0;
        if (volatile uint8_t *cPart = item(kItemCrash, &cSz)) {
            char cText[80] = {};
            for (size_t n = 0; n < sizeof(cText) - 1 && n < cSz && cPart[n]; ++n)
                cText[n] = (cPart[n] >= 32 && cPart[n] < 127) ? (char)cPart[n] : '.';
            if (cText[0]) IOLog("iceland-adsp: part crash(423): %s\n", cText);
        }
        uint32_t inSz = 0, gInSz = 0, gInAt = 0;
        volatile uint32_t *inW = reinterpret_cast<volatile uint32_t *>(item(kItemIn, &inSz));
        QcomSmemPartition glob;
        if (!qcom_smem_partition(&gSmem, QCOM_SMEM_HOST_GLOBAL, QCOM_SMEM_HOST_GLOBAL, &glob)) {
            (void)qcom_smem_find(&gSmem, &glob, kItemIn, &gInAt, &gInSz);
        }
        uint32_t rxFifoSz = 0;
        (void)item(kItemGlinkRx, &rxFifoSz);
        IOLog("iceland-adsp: SMP2P READY failed ready=%d slave=0x%x ms=%d ipccIrqs=%d inSz=%u gInSz=%u rxSz=%u text='%s' in0=(%x,%x,%x,%x)\n",
              ready ? 1 : 0, gSlave, native_adsp_stats[8], native_adsp_stats[2], inSz, gInSz, rxFifoSz, native_adsp_text,
              inW ? inW[0] : 0u, inW ? inW[1] : 0u, inW ? inW[2] : 0u, inW ? inW[3] : 0u);
        fail(StReady, ready ? -5 : -60);
        // Do NOT call PAS_SHUTDOWN here (avoid EL3/ADSP bus stall while debugging)
        return false;
    }
    stage(StReady);
    IOLog("iceland-adsp: ADSP READY in %d ms! slave=0x%x handover=%d ipccIrqs=%d\n",
          native_adsp_stats[8], gSlave, gHandedOver ? 1 : 0, native_adsp_stats[2]);
    return true;
}

bool startGlink() {
    int rc = allocItem(kItemGlinkDesc, 32);
    if (!rc) rc = allocItem(kItemGlinkTx, kGlinkFifo);
    uint32_t size = 0;
    volatile uint8_t *desc = item(kItemGlinkDesc, nullptr), *txf = item(kItemGlinkTx, &size);
    if (rc || !desc || !txf) {
        IOLog("iceland-adsp: GLINK SMEM alloc failed rc=%d\n", rc);
        fail(StGlink, rc ? rc : -2);
        return false;
    }
    volatile uint32_t *d = reinterpret_cast<volatile uint32_t *>(desc);
    const QcomGlinkFifo tx = { &d[1], &d[0], txf, size }, rx = { &d[3], &d[2], nullptr, 0 };
    qcom_glink_init(&gGlink, tx, rx, kickGlink, nullptr);
    gGlinkStarted = true;
    applyClients();
    serviceGlink();
    IOLog("iceland-adsp: GLINK initialized! tx=%u rx=%u ver=%d\n", size, gGlink.rx.length, gGlink.version_agreed);
    return true;
}

void adspWorker(void *arg, wait_result_t) {
    const unsigned mode = static_cast<unsigned>(reinterpret_cast<uintptr_t>(arg));
    IOSleep(1500);
    IOLog("iceland-adsp: starting SM8850P ADSP PAS cold-boot driver (mode=%u)\n", mode);
    if (!mapWindow(gSmemW, kSmem, kSmemSize) || !mapWindow(gMutex, kMutex, 0x1000) ||
        !mapWindow(gIpcc, kIpcc, 0x1000) || !mapWindow(gAoss, kAoss, 0x1000) ||
        !mapWindow(gRsc, kRscDrv, 0x10000)) {
        fail(StMapped, -12);
        IOLog("iceland-adsp: MMIO map failed\n");
        thread_terminate(current_thread());
        return;
    }
    gSmem = { gSmemW.va, (uint32_t)kSmemSize };
    gLayout = qcom_rsc_layout(rd(gRsc, 0));
    stage(StMapped);
    survey();
    stage(StSurveyed);
    IOLog("iceland-adsp: survey items=0x%x slave=%d aoss=0x%x rsc_drv=0x%08x\n",
          native_adsp_stats[4], native_adsp_stats[3], native_adsp_stats[5], native_adsp_stats[6]);
    if (mode < 2u || !startColdBoot() || !startGlink()) {
        thread_terminate(current_thread());
        return;
    }
    for (;;) {
        bool pending = false;
        for (unsigned i = 0; i < gClientCount; ++i) pending |= (gClients[i].count != 0);
        service(waitEvents(pending ? 5u : 20u) | (pending ? kEvSend : 0u));
    }
}
}  // namespace

extern "C" ShengAdspChannel *sheng_adsp_channel(const char *name, uint32_t intent_size, uint32_t intent_count,
                                                int initiator, const ShengAdspClient *client, void *context) {
    if (!gClientLock) gClientLock = IOLockAlloc();
    if (!gClientLock || !name || !client || !intent_size || !intent_count || intent_count > QCOM_GLINK_MAX_LOCAL_INTENTS)
        return nullptr;
    uint8_t *storage = static_cast<uint8_t *>(IOMallocData((vm_size_t)intent_size * intent_count));
    Message *queue = static_cast<Message *>(IOMallocData(sizeof(Message) * kQueue));
    IOLockLock(gClientLock);
    ShengAdspChannel *c = (gClientCount < kClients && storage && queue) ? &gClients[gClientCount] : nullptr;
    if (c) {
        bzero(c, sizeof *c);
        strlcpy(c->name, name, sizeof c->name);
        c->intent_size = intent_size; c->intent_count = intent_count; c->initiator = initiator;
        c->client = *client; c->context = context; c->storage = storage; c->queue = queue;
        __atomic_store_n(&gClientCount, gClientCount + 1u, __ATOMIC_RELEASE);
    }
    IOLockUnlock(gClientLock);
    if (!c) {
        if (storage) IOFreeData(storage, (vm_size_t)intent_size * intent_count);
        if (queue) IOFreeData(queue, sizeof(Message) * kQueue);
        return nullptr;
    }
    wake(kEvSend);
    return c;
}

extern "C" int sheng_adsp_send(ShengAdspChannel *c, const void *data, uint32_t length) {
    if (!c || !data || !length || !gClientLock) return -2;
    if (length > SHENG_ADSP_MAX_MESSAGE) return -1;
    IOLockLock(gClientLock);
    if (c->count == kQueue) { IOLockUnlock(gClientLock); return -1; }
    Message &m = c->queue[(c->head + c->count) % kQueue];
    memcpy(m.data, data, length);
    m.length = length;
    c->count++;
    IOLockUnlock(gClientLock);
    wake(kEvSend);
    return 0;
}

extern "C" uint32_t iceland_rpmh_addr(const char *name) {
    if (!gRpmhLock) gRpmhLock = IOLockAlloc();
    IOLockLock(gRpmhLock);
    const uint32_t addr = rpmhLookupLocked(name);
    IOLockUnlock(gRpmhLock);
    return addr;
}

extern "C" int iceland_rpmh_vote(const char *name, int32_t mode, uint32_t uv, bool enable) {
    if (!gRpmhLock) gRpmhLock = IOLockAlloc();
    IOLockLock(gRpmhLock);
    const uint32_t addr = rpmhLookupLocked(name);
    if (!addr) { IOLockUnlock(gRpmhLock); return -1; }
    bool ok = true;
    if (mode >= 0) ok = ok && rpmhSendOneLocked(addr + 8u, (uint32_t)mode);
    if (ok && uv != 0u) ok = ok && rpmhSendOneLocked(addr, (uv + 999u) / 1000u);
    if (ok) ok = ok && rpmhSendOneLocked(addr + 4u, enable ? 1u : 0u);
    IOLockUnlock(gRpmhLock);
    return ok ? 0 : -2;
}

extern "C" int iceland_rpmh_vote_vme(const char *name, uint32_t mv, int32_t mode, int enable) {
    if (!gRpmhLock) gRpmhLock = IOLockAlloc();
    IOLockLock(gRpmhLock);
    const uint32_t addr = rpmhLookupLocked(name);
    if (!addr) { IOLockUnlock(gRpmhLock); return -1; }
    bool ok = true;
    if (mv != 0u) ok = ok && rpmhSendOneLocked(addr, mv);
    if (ok && mode >= 0) ok = ok && rpmhSendOneLocked(addr + 8u, (uint32_t)mode);
    if (ok && enable >= 0) ok = ok && rpmhSendOneLocked(addr + 4u, enable ? 1u : 0u);
    IOLockUnlock(gRpmhLock);
    return ok ? 0 : -2;
}

extern "C" int iceland_rpmh_volt(const char *name, uint32_t mv) {
    if (!gRpmhLock) gRpmhLock = IOLockAlloc();
    IOLockLock(gRpmhLock);
    const uint32_t addr = rpmhLookupLocked(name);
    if (!addr) { IOLockUnlock(gRpmhLock); return -1; }
    const bool ok = rpmhSendOneLocked(addr, mv);
    IOLockUnlock(gRpmhLock);
    return ok ? 0 : -2;
}

extern "C" int iceland_rpmh_bcm(const char *name, bool up) {
    if (!name) return -1;
    // Display safety: never withdraw active display/NoC BCMs (MM0, SH1, CN0) on APPS DRV2.
    if (!up && (!strcmp(name, "MM0") || !strcmp(name, "SH1") || !strcmp(name, "CN0"))) {
        return 0;
    }
    if (!gRpmhLock) gRpmhLock = IOLockAlloc();
    IOLockLock(gRpmhLock);
    const uint32_t addr = rpmhLookupLocked(name);
    if (!addr) { IOLockUnlock(gRpmhLock); return -1; }
    const uint32_t val = up ? ((1u << 30) | (1u << 29) | (0x3fffu << 14) | 0x3fffu) : (1u << 30);
    const bool ok = rpmhSendOneLocked(addr, val);
    IOLockUnlock(gRpmhLock);
    return ok ? 0 : -2;
}

extern "C" int iceland_rpmh_arc(const char *name, uint32_t vlvl) {
    if (!name) return -1;
    // Display safety: never drop mmcx.lvl or mxc.lvl below active display floor (320).
    if ((!strcmp(name, "mmcx.lvl") || !strcmp(name, "mxc.lvl")) && vlvl < 320u) {
        vlvl = 320u;
    }
    if (!gRpmhLock) gRpmhLock = IOLockAlloc();
    IOLockLock(gRpmhLock);
    if (!ensureRpmhReady()) { IOLockUnlock(gRpmhLock); return -1; }
    QcomRpmhResource res = {};
    uint32_t idx = 0;
    if (qcom_cmd_db_find(gCmdDbCache, kCmdDbSize, name, &res) != 0 ||
        qcom_rpmh_level_index(&res, vlvl, &idx) != 0) {
        IOLockUnlock(gRpmhLock);
        return -1;
    }
    const bool ok = rpmhSendOneLocked(res.address, idx);
    IOLockUnlock(gRpmhLock);
    return ok ? 0 : -2;
}

extern "C" void iceland_adsp_start(unsigned mode) {
    IOLog("iceland-adsp: spawning worker mode=%u\n", mode);
    if (!gClientLock) gClientLock = IOLockAlloc();
    if (!gRpmhLock) gRpmhLock = IOLockAlloc();
    thread_t th = nullptr;
    kern_return_t kr = kernel_thread_start(adspWorker, reinterpret_cast<void *>(static_cast<uintptr_t>(mode)), &th);
    if (kr == KERN_SUCCESS) thread_deallocate(th);
    else IOLog("iceland-adsp: kernel_thread_start FAILED kr=0x%x\n", kr);
}
