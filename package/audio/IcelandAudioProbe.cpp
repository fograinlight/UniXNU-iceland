// SPDX-License-Identifier: BSD-2-Clause-Patent
// OnePlus Pad 3 Pro (OPD2513 / SM8850P) Full Audio Subsystem Driver:
//   - ADSP / GLINK ("adsp_apps") + AudioReach GPR (ShengGpr + ShengAudioReach) on Primary I2S0 (gpio122..125)
//   - Dual GENI I2C buses: i2c@a80000 (QUP1 SE0, GPIO 80/83) & i2c@1a8c000 (QUP4 SE3, GPIO 121/84)
//   - 6x NXP TFA9866 speaker amps (0x34/0x36/0x37 on both buses, exact tfa98xx.cnt factory bitfields)
//   - macOS 27.3 CoreAudio IOKit service (ShengAudio / ShengAudioService.cpp -> ShengAudio.driver HAL)
// Gunyah EL2 safe: ZERO apps-smmu@15000000 global register writes!
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOLocks.h>
#include <libkern/c++/OSSharedPtr.h>
#include <libkern/c++/OSMetaClass.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <pexpert/pexpert.h>
#include <mach/kmod.h>
#include <string.h>

extern kmod_info_t g_kernel_kmod_info;

extern "C" {
#include "GeniI2c.h"
#include "IcelandTfa98xx.h"
#include "IcelandMicHw.h"
#include "ShengAdsp.h"
#include "ShengGpr.h"
#include "ShengAudioReach.h"
#include "ShengAudioAbi.h"
#include "../common/IcelandSmmuBypass.h"
void iceland_adsp_start(unsigned mode);
void iceland_power_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void opd2513_ufs_heartbeat_flush(const char *tag) __attribute__((weak_import));
void native_audio_service_static_init(void) __asm__("__GLOBAL__sub_I_ShengAudioService.cpp");
void sheng_audio_service_start(void);
extern volatile int32_t native_audio_service[8];
extern volatile uint64_t native_audio_clock[4];
volatile int32_t native_audio_sync[5] = { 0, 0x7fffffff, -0x7fffffff, 0, 0 };
volatile int32_t native_audio_stats[16] = {};
volatile uint32_t native_audio_tfa_revs[ICELAND_TFA_AMPS] = {};
}

namespace {
constexpr uint64_t kGcc      = 0x00100000ULL;
constexpr uint64_t kTlmm     = 0x0f100000ULL;
constexpr uint64_t kLowDmaPa = 0xac000000ULL; // 64 KiB unused 32-bit clean System RAM (a6400000..c3dcffff)
constexpr uint64_t kMicDmaPa = 0xac010000ULL; // 64 KiB separate capture DMA buffer for simultaneous full-duplex mic
constexpr uint32_t kDmaBytes = 64u * 1024u;
constexpr uint32_t kPort     = 0x2001u;
constexpr uint32_t kMicPort  = 0x2002u;
constexpr uint32_t kRate     = SHENG_AUDIO_RATE;
constexpr uint32_t kChannels = SHENG_AUDIO_OUT_CHANNELS;
constexpr uint32_t kPeriodFrames = SHENG_AUDIO_PERIOD_FRAMES;
constexpr uint32_t kPeriodBytes  = kPeriodFrames * kChannels * sizeof(int16_t);
constexpr uint32_t kMicPeriodFrames = 3840u;  // 80 ms mono capture period (7680 B >= 6144 B SM8850P capture min)
constexpr uint32_t kMicPeriodBytes  = kMicPeriodFrames * SHENG_AUDIO_IN_CHANNELS * sizeof(int16_t);
constexpr uint32_t kMicSlots        = 8u;     // 8 * 7680 B = 61440 B <= 64 KiB
constexpr uint32_t kRingFrames   = SHENG_AUDIO_RING_FRAMES;
constexpr uint32_t kSlots        = 16u;
constexpr uint32_t kInFlight     = 6u;
constexpr uint32_t kLeadFrames   = 30u * kPeriodFrames;
constexpr int64_t  kDriftLimit   = 3 * (int64_t)kPeriodFrames;
constexpr uint32_t kKeepMs       = 2000u;

constexpr uint64_t kI2cBase[2] = { 0x00a80000ULL, 0x01a8c000ULL };
constexpr uint32_t kVoteQup1Off  = 0x52008u;
constexpr uint32_t kVoteQup1Bits = (1u << 18) | (1u << 19) | (1u << 20) | (1u << 21) | (1u << 22);
constexpr uint32_t kVoteQup4Off  = 0x52018u;
constexpr uint32_t kVoteQup4Bits = (1u << 22) | (1u << 23) | (1u << 24) | (1u << 25) | (1u << 29);

struct PinMux { uint16_t gpio; uint8_t func; };
constexpr PinMux kI2cPins[4] = {
    {  80u, 1u }, {  83u, 1u },
    { 121u, 2u }, {  84u, 1u },
};
// Primary TDM0 / I2S0 pins verified from live.dts + pinctrl-kaanapali.c:1630-1633 (all func 1)
constexpr uint16_t kPriI2sPins[4] = { 122u, 123u, 124u, 125u };

constexpr uint32_t kSclCounters = (5u << 20) | (11u << 10) | 22u;
constexpr uint32_t kClkCfg      = (2u << 4) | 1u;

// 64-sample 750 Hz sine table (48 kHz / 64 = 750 Hz) for gentle boot verification tone
[[maybe_unused]] constexpr int16_t kSine[64] = {
        0,  3212,  6393,  9512, 12539, 15446, 18204, 20787, 23170, 25329, 27245, 28898, 30273, 31356, 32137, 32609,
    32767, 32609, 32137, 31356, 30273, 28898, 27245, 25329, 23170, 20787, 18204, 15446, 12539,  9512,  6393,  3212,
        0, -3212, -6393, -9512,-12539,-15446,-18204,-20787,-23170,-25329,-27245,-28898,-30273,-31356,-32137,-32609,
   -32767,-32609,-32137,-31356,-30273,-28898,-27245,-25329,-23170,-20787,-18204,-15446,-12539, -9512, -6393, -3212,
};

struct Region { OSSharedPtr<IOMemoryMap> keep; uintptr_t va = 0; };
bool mapRegion(uint64_t phys, uint64_t len, Region &r, IOOptionBits cache = kIOMapInhibitCache) {
    IODeviceMemory *m = IODeviceMemory::withRange(phys, len);
    if (!m) return false;
    r.keep = OSSharedPtr<IOMemoryMap>(m->map(kIOMapAnywhere | cache), OSNoRetain);
    m->release();
    r.va = r.keep ? static_cast<uintptr_t>(r.keep->getVirtualAddress()) : 0;
    return r.va != 0;
}
inline uint32_t rd32(uintptr_t b, uint32_t o) { return *reinterpret_cast<volatile uint32_t *>(b + o); }
inline void wr32(uintptr_t b, uint32_t o, uint32_t v) {
    *reinterpret_cast<volatile uint32_t *>(b + o) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}
uint32_t geniRd(void *ctx, uint32_t reg) { return rd32(reinterpret_cast<uintptr_t>(ctx), reg); }
void geniWr(void *ctx, uint32_t reg, uint32_t val) { wr32(reinterpret_cast<uintptr_t>(ctx), reg, val); }
uint64_t nowMs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ULL;
}

struct AudioCtx {
    Region gccVote, se[2], dmaWin, micDmaWin;
    GeniI2c bus[2];
    bool busReady[2];
    IcelandTfaState amps[ICELAND_TFA_AMPS];
    OSSharedPtr<IOBufferMemoryDescriptor> control, outRing, inRing;
    ShengAudioControl *ctl;
    int16_t *outSamples;
    int16_t *inSamples;
    uint8_t *dmaVa;
    uint64_t dspAddr;
    uint32_t memHandle;
    uint8_t *micDmaVa;
    uint64_t micDspAddr;
    uint32_t micMemHandle;
    uint32_t token;
    ShengAdspChannel *glinkCh;
    IOLock *rxLock;
    IOSimpleLock *rxSpin;
    ArAnswer rxRing[32];
    uint32_t rxHead, rxCount;
    volatile uint32_t want;
    volatile uint32_t adspUp;
    volatile uint32_t sleepReq;
    bool graphReady;
    bool running;
    bool tone;
    bool ampsPowered;
    bool micGraphReady;
    bool micRunning;
    bool micHpfDone;
    uint64_t nextPeriod, donePeriod, firstPeriod, stopAsked;
    uint64_t micStartMs, micStopAsked, micFramesTotal;
    int64_t baseLead;
    uint32_t inFlight;
    uint32_t micInFlight;
    uint32_t micBufsDone;
    uint32_t micPeak;
};

AudioCtx *gAudio = nullptr;

void ensureI2cClocks(AudioCtx *a) {
    if (!a || !a->gccVote.va) return;
    const uint32_t v1 = rd32(a->gccVote.va, kVoteQup1Off & 0xfffu);
    const uint32_t v4 = rd32(a->gccVote.va, kVoteQup4Off & 0xfffu);
    if ((v1 & kVoteQup1Bits) != kVoteQup1Bits)
        wr32(a->gccVote.va, kVoteQup1Off & 0xfffu, v1 | kVoteQup1Bits);
    if ((v4 & kVoteQup4Bits) != kVoteQup4Bits) {
        wr32(a->gccVote.va, kVoteQup4Off & 0xfffu, v4 | kVoteQup4Bits);
        IODelay(100);
    }
}

void reinitI2cBus(AudioCtx *a, uint8_t busIdx, uint8_t addr) {
    ensureI2cClocks(a);
    GeniIo io = { geniRd, geniWr, reinterpret_cast<void *>(a->se[busIdx].va) };
    wr32(a->se[busIdx].va, GENI_CLK_CFG, kClkCfg);
    wr32(a->se[busIdx].va, GENI_SCL_COUNTERS, kSclCounters);
    uint32_t cfg = 0;
    (void)geni_i2c_prepare(&a->bus[busIdx], &io, addr, &cfg);
}

int i2cWait(GeniI2c *g) {
    for (unsigned t = 0; t < 2000u; ++t) {
        int r = geni_i2c_poll(g);
        if (r == GeniDone) return 0;
        if (r == GeniFailed) return -1;
        IODelay(20);
    }
    geni_i2c_timeout(g);
    return -1;
}
int tfaRegRead16(void *ctx, uint8_t busIdx, uint8_t addr, uint8_t reg, uint16_t *out) {
    AudioCtx *a = static_cast<AudioCtx *>(ctx);
    if (!a || busIdx > 1u || !a->busReady[busIdx] || !out) return -1;
    ensureI2cClocks(a);
    GeniI2c *g = &a->bus[busIdx];
    for (unsigned attempt = 0; attempt < 2u; ++attempt) {
        g->address = addr;
        if (geni_i2c_start_read_bytes(g, &reg, 1u, 2u) == 0 && i2cWait(g) == 0) {
            uint8_t hi = (uint8_t)(g->rx & 0xffu);
            uint8_t lo = (uint8_t)((g->rx >> 8) & 0xffu);
            *out = (uint16_t)(((uint16_t)hi << 8) | lo);
            return 0;
        }
        reinitI2cBus(a, busIdx, addr);
    }
    return -1;
}
int tfaRegWrite16(void *ctx, uint8_t busIdx, uint8_t addr, uint8_t reg, uint16_t val) {
    AudioCtx *a = static_cast<AudioCtx *>(ctx);
    if (!a || busIdx > 1u || !a->busReady[busIdx]) return -1;
    ensureI2cClocks(a);
    GeniI2c *g = &a->bus[busIdx];
    uint8_t buf[3] = { reg, (uint8_t)(val >> 8), (uint8_t)(val & 0xffu) };
    for (unsigned attempt = 0; attempt < 2u; ++attempt) {
        g->address = addr;
        if (geni_i2c_start_write_bytes(g, buf, 3u) == 0 && i2cWait(g) == 0) return 0;
        reinitI2cBus(a, busIdx, addr);
    }
    return -1;
}
void tfaSleepMs(void *, uint32_t ms) { if (ms) IOSleep(ms); }

void onAdspState(void *ctx, int up) {
    AudioCtx *a = static_cast<AudioCtx *>(ctx);
    if (a) __atomic_store_n(&a->adspUp, up ? 1u : 0u, __ATOMIC_RELEASE);
    IOLog("iceland-audio: GLINK adsp_apps state=%d\n", up);
}

void onAdspRx(void *ctx, const uint8_t *data, uint32_t len) {
    AudioCtx *a = static_cast<AudioCtx *>(ctx);
    native_audio_stats[2] = native_audio_stats[2] + 1;
    if (!a || !a->rxSpin || !a->rxLock) return;
    ArAnswer ans = {};
    if (ar_parse(data, len, &ans) == ArBad) return;
    IOSimpleLockLock(a->rxSpin);
    if (a->rxCount < 32u) {
        a->rxRing[(a->rxHead + a->rxCount) % 32u] = ans;
        a->rxCount++;
    }
    IOSimpleLockUnlock(a->rxSpin);
    IOLockWakeup(a->rxLock, &a->rxCount, false);
}

bool nextAnswer(AudioCtx *a, ArAnswer &out, uint32_t waitMs) {
    auto pop = [&]() -> bool {
        bool got = false;
        IOSimpleLockLock(a->rxSpin);
        if (a->rxCount) {
            out = a->rxRing[a->rxHead];
            a->rxHead = (a->rxHead + 1u) % 32u;
            a->rxCount--;
            got = true;
        }
        IOSimpleLockUnlock(a->rxSpin);
        return got;
    };
    if (pop()) return true;
    if (!waitMs) return false;
    AbsoluteTime dl;
    clock_interval_to_deadline(waitMs, kMillisecondScale, &dl);
    IOLockLock(a->rxLock);
    IOSimpleLockLock(a->rxSpin);
    const bool empty = (a->rxCount == 0u);
    IOSimpleLockUnlock(a->rxSpin);
    if (empty) {
        IOLockSleepDeadline(a->rxLock, &a->rxCount, dl, THREAD_UNINT);
    }
    IOLockUnlock(a->rxLock);
    return pop();
}

bool gprSend(AudioCtx *a, const uint8_t *pkt, uint32_t n) {
    if (!a->glinkCh || !n) return false;
    if (sheng_adsp_send(a->glinkCh, pkt, n) != 0) return false;
    native_audio_stats[3] = native_audio_stats[3] + 1;
    return true;
}

bool gprCmd(AudioCtx *a, uint32_t n, const uint8_t *pkt, uint32_t expectOp, uint32_t *outStatus = nullptr, uint32_t *outHandle = nullptr) {
    if (!gprSend(a, pkt, n)) return false;
    const uint64_t end = nowMs() + 2000ULL;
    ArAnswer ans;
    while (nowMs() < end) {
        if (!nextAnswer(a, ans, 200u)) continue;
        if (expectOp == AR_OP_MEM_MAP && ans.opcode == AR_OP_MEM_MAP_DONE) {
            if (outHandle) *outHandle = ans.handle;
            else a->memHandle = ans.handle;
            if (outStatus) *outStatus = 0;
            return ans.handle != 0;
        }
        if ((expectOp == AR_OP_PRM_REQUEST && ans.opcode == AR_OP_PRM_REQUEST_DONE) ||
            (expectOp == AR_OP_PRM_RELEASE && ans.opcode == AR_OP_PRM_RELEASE_DONE)) {
            native_audio_stats[1] = (int32_t)ans.status;
            if (outStatus) *outStatus = ans.status;
            return ans.status == 0;
        }
        if (ans.opcode == GPR_OP_BASIC_RESULT && ans.result_opcode == expectOp) {
            native_audio_stats[1] = (int32_t)ans.status;
            if (outStatus) *outStatus = ans.status;
            return ans.status == 0;
        }
    }
    return false;
}

bool dspReady(AudioCtx *a) {
    uint8_t b[GPR_MAX_PACKET];
    for (unsigned q = 0; q < 100u; ++q) {
        const GprPacket pkt = {
            .dst_domain = GPR_DOMAIN_ADSP, .src_domain = GPR_DOMAIN_APPS,
            .src_port = kPort, .dst_port = GPR_PORT_APM,
            .token = ++a->token, .opcode = GPR_OP_APM_GET_SPF_STATE
        };
        if (gprSend(a, b, gpr_encode(b, sizeof b, &pkt, nullptr, 0))) {
            const uint64_t end = nowMs() + 500ULL;
            ArAnswer ans;
            while (nowMs() < end && nextAnswer(a, ans, 250u)) {
                if (ans.opcode == GPR_OP_APM_SPF_STATE) {
                    native_audio_stats[1] = (int32_t)ans.status;
                    if (ans.status == 1u) return true;
                    break;
                }
                if (ans.opcode == GPR_OP_BASIC_RESULT && ans.result_opcode == GPR_OP_APM_GET_SPF_STATE) break;
            }
        }
        IOSleep(100);
    }
    return false;
}

// Build OPD2513 PRIMARY_TDM_RX_0 back-end packets (AudioReach 8-slot x 32-bit TDM at 12.288 MHz).
// Sub-graph AR_SG_SPEAKER (0x4005), container 0x4005:
//   MFC (0x07001015, iid=AR_IID_SPEAKER_I2S=0x6051, 1 in/1 out) -> TDM_SINK (0x0700100E, iid=0x6052, 1 in/0 out)
// Giving MFC iid=AR_IID_SPEAKER_I2S lets ar_open_playback_stream() connect PLAY_CNV:1 -> MFC:2 directly.
constexpr uint32_t kIidTdmSink = 0x6052u;

static inline void putLe32(uint8_t *&p, uint32_t v) { memcpy(p, &v, 4); p += 4; }
static inline void putLe16(uint8_t *&p, uint16_t v) { memcpy(p, &v, 2); p += 2; }
static inline void putApmParam(uint8_t *&p, uint32_t iid, uint32_t pid, uint32_t sz) {
    putLe32(p, iid); putLe32(p, pid); putLe32(p, sz); putLe32(p, 0u);
}

uint32_t wrapApmCmd(uint8_t *b, uint32_t cap, uint32_t token, uint32_t opcode, const uint8_t *body, uint32_t bodyLen) {
    uint8_t payload[512];
    if (16u + bodyLen > sizeof(payload)) return 0;
    uint8_t *p = payload;
    putLe32(p, 0u); putLe32(p, 0u); putLe32(p, 0u); putLe32(p, bodyLen); // apm_cmd_header_t (in-band)
    memcpy(p, body, bodyLen);
    const GprPacket pkt = {
        .dst_domain = GPR_DOMAIN_ADSP, .src_domain = GPR_DOMAIN_APPS,
        .src_port = kPort, .dst_port = AR_APM_IID,
        .token = token, .opcode = opcode
    };
    return gpr_encode(b, cap, &pkt, payload, 16u + bodyLen);
}

uint32_t buildPrimaryTdmOpen(uint8_t *b, uint32_t cap, uint32_t token) {
    uint8_t body[384] = {};
    uint8_t *o = body;
    // Sub-graph config: 16 + 4 + 44 = 64
    putApmParam(o, AR_APM_IID, 0x08001001u, 48u);
    putLe32(o, 1u);
    putLe32(o, AR_SG_SPEAKER); putLe32(o, 3u);
    putLe32(o, 0x0800100Eu); putLe32(o, 4u); putLe32(o, 2u); // perf: low latency
    putLe32(o, 0x0800100Fu); putLe32(o, 4u); putLe32(o, 1u); // direction: TX
    putLe32(o, 0x08001010u); putLe32(o, 4u); putLe32(o, 1u); // scenario: playback
    // Container config: 16 + 4 + 60 = 80
    putApmParam(o, AR_APM_IID, 0x08001000u, 64u);
    putLe32(o, 1u);
    putLe32(o, AR_SG_SPEAKER); putLe32(o, 4u);
    putLe32(o, 0x08001011u); putLe32(o, 8u); putLe32(o, 1u); putLe32(o, 0x0B001001u); // GC
    putLe32(o, 0x08001012u); putLe32(o, 4u); putLe32(o, 1u); // pos: stream
    putLe32(o, 0x08001013u); putLe32(o, 4u); putLe32(o, 8192u);
    putLe32(o, 0x08001014u); putLe32(o, 4u); putLe32(o, 2u); // domain: ADSP
    // Module list: 16 + 4 + 12 + 2*8 = 48
    putApmParam(o, AR_APM_IID, 0x08001002u, 32u);
    putLe32(o, 1u);
    putLe32(o, AR_SG_SPEAKER); putLe32(o, AR_SG_SPEAKER); putLe32(o, 2u);
    putLe32(o, 0x07001015u); putLe32(o, AR_IID_SPEAKER_I2S); // MFC
    putLe32(o, 0x0700100Eu); putLe32(o, kIidTdmSink);        // TDM_SINK
    // Module properties: 16 + 4 + 2*24 = 68, padded to 72
    putApmParam(o, AR_APM_IID, 0x08001003u, 56u);
    putLe32(o, 2u);
    putLe32(o, AR_IID_SPEAKER_I2S); putLe32(o, 1u); putLe32(o, 0x08001015u); putLe32(o, 8u); putLe32(o, 1u); putLe32(o, 1u);
    putLe32(o, kIidTdmSink);        putLe32(o, 1u); putLe32(o, 0x08001015u); putLe32(o, 8u); putLe32(o, 1u); putLe32(o, 0u);
    putLe32(o, 0u); // pad to 8
    // Module connections: 16 + 4 + 1*16 = 36, padded to 40
    putApmParam(o, AR_APM_IID, 0x08001004u, 24u);
    putLe32(o, 1u);
    putLe32(o, AR_IID_SPEAKER_I2S); putLe32(o, 1u); putLe32(o, kIidTdmSink); putLe32(o, 2u);
    putLe32(o, 0u); // pad to 8
    return wrapApmCmd(b, cap, token, AR_OP_GRAPH_OPEN, body, (uint32_t)(o - body));
}

uint32_t buildPrimaryTdmMfcCfg(uint8_t *b, uint32_t cap, uint32_t token) {
    uint8_t body[64] = {};
    uint8_t *o = body;
    // PARAM_ID_MFC_OUTPUT_MEDIA_FORMAT (0x08001024): 48kHz / 32-bit / 8-ch, map FL FR x 4 (all 6 speakers!)
    putApmParam(o, AR_IID_SPEAKER_I2S, 0x08001024u, 24u);
    putLe32(o, 48000u); putLe16(o, 32u); putLe16(o, 8u);
    for (unsigned i = 0; i < 4u; ++i) { putLe16(o, 1u); putLe16(o, 2u); }
    return wrapApmCmd(b, cap, token, AR_OP_SET_CFG, body, (uint32_t)(o - body));
}

uint32_t buildPrimaryTdmSinkCfg(uint8_t *b, uint32_t cap, uint32_t token) {
    uint8_t body[104] = {};
    uint8_t *o = body;
    // PARAM_ID_TDM_INTF_CFG (0x0800101B): LPAIF 0, PRIMARY 0, internal sync 1, data out 1, mask 0xff, 8x32b, long sync, delay 1
    putApmParam(o, kIidTdmSink, 0x0800101Bu, 32u);
    putLe32(o, 0u); putLe32(o, 0u);
    putLe16(o, 1u); putLe16(o, 1u);
    putLe32(o, 0xffu);
    putLe16(o, 8u); putLe16(o, 32u);
    putLe16(o, 1u); putLe16(o, 0u); putLe16(o, 1u); putLe16(o, 0u);
    o = body + 48u;
    // PARAM_HW_EP_MF (0x08001017): 48000 Hz, 32-bit, 8-ch, fixed point 1
    putApmParam(o, kIidTdmSink, 0x08001017u, 16u);
    putLe32(o, 48000u); putLe16(o, 32u); putLe16(o, 8u); putLe32(o, 1u);
    o = body + 80u;
    // PARAM_FRAME_SIZE_FACTOR (0x08001018): 1
    putApmParam(o, kIidTdmSink, 0x08001018u, 8u);
    putLe32(o, 1u);
    return wrapApmCmd(b, cap, token, AR_OP_SET_CFG, body, 104u);
}

bool openSpeakerGraph(AudioCtx *a) {
    uint8_t b[GPR_MAX_PACKET];
    const ArFormat f = { kRate, 16u, kChannels };
    uint32_t st = 0xff;
    // 1. Request PRI_TDM_IBIT (0x200) at 12.288 MHz (48kHz * 32bit * 8 slots) via PRM
    if (!gprCmd(a, ar_prm_clock(b, sizeof b, AR_PRM_IID, ++a->token, 0x200u, 12288000u), b, AR_OP_PRM_REQUEST, &st)) {
        IOLog("iceland-audio: PRM PRI_TDM_IBIT 12.288MHz failed st=0x%x\n", st); return false;
    }
    // 2. Open PRIMARY_TDM_RX_0 back-end (MFC -> TDM_SINK) + configure 8x32b TDM & FL/FRx4 map
    if (!gprCmd(a, buildPrimaryTdmOpen(b, sizeof b, ++a->token), b, AR_OP_GRAPH_OPEN, &st)) {
        IOLog("iceland-audio: open_primary_tdm failed st=0x%x\n", st); return false;
    }
    if (!gprCmd(a, buildPrimaryTdmMfcCfg(b, sizeof b, ++a->token), b, AR_OP_SET_CFG, &st)) {
        IOLog("iceland-audio: config_primary_tdm_mfc failed st=0x%x\n", st); return false;
    }
    if (!gprCmd(a, buildPrimaryTdmSinkCfg(b, sizeof b, ++a->token), b, AR_OP_SET_CFG, &st)) {
        IOLog("iceland-audio: config_primary_tdm_sink failed st=0x%x\n", st); return false;
    }
    // 3. Open playback stream (WR_SHMEM -> PCM_DEC -> PCM_CNV -> MFC)
    if (!gprCmd(a, ar_open_playback_stream(b, sizeof b, kPort, ++a->token), b, AR_OP_GRAPH_OPEN, &st)) {
        IOLog("iceland-audio: open_playback_stream failed st=0x%x\n", st); return false;
    }
    if (!gprCmd(a, ar_config_playback_stream(b, sizeof b, kPort, ++a->token, &f), b, AR_OP_SET_CFG, &st)) {
        IOLog("iceland-audio: config_playback_stream failed st=0x%x\n", st); return false;
    }
    if (!gprCmd(a, ar_config_playback_shmem(b, sizeof b, kPort, ++a->token, &f), b, AR_OP_SET_CFG, &st)) {
        IOLog("iceland-audio: config_playback_shmem failed st=0x%x\n", st); return false;
    }
    // Try ADSP MEM_MAP with stream index 1 (pa | 1<<32), fallback to raw physical pa if refused
    if (!gprCmd(a, ar_map(b, sizeof b, kPort, ++a->token, a->dspAddr, kDmaBytes), b, AR_OP_MEM_MAP, &st)) {
        IOLog("iceland-audio: MEM_MAP(0x%llx) failed st=0x%x, trying raw pa 0x%llx\n",
              (unsigned long long)a->dspAddr, st, (unsigned long long)kLowDmaPa);
        a->dspAddr = kLowDmaPa;
        if (!gprCmd(a, ar_map(b, sizeof b, kPort, ++a->token, a->dspAddr, kDmaBytes), b, AR_OP_MEM_MAP, &st)) {
            IOLog("iceland-audio: MEM_MAP(raw 0x%llx) failed st=0x%x\n", (unsigned long long)kLowDmaPa, st);
            return false;
        }
    }
    IOLog("iceland-audio: AudioReach PRIMARY_TDM_RX_0 (12.288MHz 8x32b, 6-spkr) OPEN + MEM_MAP OK! handle=0x%x addr=0x%llx\n",
          a->memHandle, (unsigned long long)a->dspAddr);
    return true;
}

bool graphsCmd(AudioCtx *a, uint32_t opcode) {
    uint8_t b[GPR_MAX_PACKET];
    const uint32_t first  = (opcode == AR_OP_GRAPH_STOP) ? AR_SG_PLAY : AR_SG_SPEAKER;
    const uint32_t second = (first == AR_SG_PLAY) ? AR_SG_SPEAKER : AR_SG_PLAY;
    bool ok1 = gprCmd(a, ar_graph_command(b, sizeof b, kPort, ++a->token, opcode, first), b, opcode);
    bool ok2 = gprCmd(a, ar_graph_command(b, sizeof b, kPort, ++a->token, opcode, second), b, opcode);
    return ok1 && ok2;
}

bool openMicGraph(AudioCtx *a) {
    if (!a->micDmaVa || !a->inSamples) return false;
    uint8_t b[GPR_MAX_PACKET];
    const ArFormat micFmt = { kRate, 16u, SHENG_AUDIO_IN_CHANNELS };
    uint32_t st = 0xffu;

    // 1. ADSP PRM votes required for LPASS TX/VA macros & SoundWire swr2
    if (!gprCmd(a, ar_prm_vote(b, sizeof b, AR_PRM_IID, ++a->token, AR_HW_MACRO, 1), b, AR_OP_PRM_REQUEST, &st)) {
        iceland_power_log("iceland-mic: PRM HW_MACRO vote failed st=0x%x\n", st);
        return false;
    }
    if (!gprCmd(a, ar_prm_vote(b, sizeof b, AR_PRM_IID, ++a->token, AR_HW_DCODEC, 1), b, AR_OP_PRM_REQUEST, &st)) {
        iceland_power_log("iceland-mic: PRM HW_DCODEC vote failed st=0x%x\n", st);
        return false;
    }
    if (!gprCmd(a, ar_prm_clock(b, sizeof b, AR_PRM_IID, ++a->token, AR_CLK_TX_CORE_MCLK, 19200000u), b, AR_OP_PRM_REQUEST, &st)) {
        iceland_power_log("iceland-mic: PRM TX_CORE_MCLK 19.2MHz failed st=0x%x\n", st);
        return false;
    }

    // 2. Map dedicated 64 KiB capture DMA window to ADSP
    if (!gprCmd(a, ar_map(b, sizeof b, kMicPort, ++a->token, a->micDspAddr, kDmaBytes), b, AR_OP_MEM_MAP, &st, &a->micMemHandle)) {
        a->micDspAddr = kMicDmaPa;
        if (!gprCmd(a, ar_map(b, sizeof b, kMicPort, ++a->token, a->micDspAddr, kDmaBytes), b, AR_OP_MEM_MAP, &st, &a->micMemHandle)) {
            iceland_power_log("iceland-mic: MEM_MAP(0x%llx) failed st=0x%x\n", (unsigned long long)kMicDmaPa, st);
            return false;
        }
    }

    // 3. Open BE (AR_SG_MIC = 0x4007, CODEC_DMA_SOURCE) then FE (AR_SG_CAPTURE = 0x4003, RD_SHMEM)
    if (!gprCmd(a, ar_open_mic_device(b, sizeof b, kMicPort, ++a->token), b, AR_OP_GRAPH_OPEN, &st)) {
        iceland_power_log("iceland-mic: open_mic_device failed st=0x%x\n", st);
        return false;
    }
    if (!gprCmd(a, ar_open_capture_stream(b, sizeof b, kMicPort, ++a->token), b, AR_OP_GRAPH_OPEN, &st)) {
        iceland_power_log("iceland-mic: open_capture_stream failed st=0x%x\n", st);
        return false;
    }

    // 4. Bring up WCD9395 + VA/TX macro + swr2 + SoundWire DP1/DP2 capture stream (Linux DPCM order)
    const int hwRc = iceland_mic_hw_prepare();
    if (hwRc != 0) {
        iceland_power_log("iceland-mic: hardware bring-up failed rc=%d (speakers unaffected)\n", hwRc);
        return false;
    }

    // 5. Configure BE TX_CODEC_DMA_TX_3 (48kHz 16-bit mono ch-mask 0x1) & prepare BE
    if (!gprCmd(a, ar_config_mic_device(b, sizeof b, kMicPort, ++a->token, &micFmt, 0x1u), b, AR_OP_SET_CFG, &st)) {
        iceland_power_log("iceland-mic: config_mic_device failed st=0x%x\n", st);
        return false;
    }
    if (!gprCmd(a, ar_graph_command(b, sizeof b, kMicPort, ++a->token, AR_OP_GRAPH_PREPARE, AR_SG_MIC), b, AR_OP_GRAPH_PREPARE, &st)) {
        iceland_power_log("iceland-mic: GRAPH_PREPARE AR_SG_MIC failed st=0x%x\n", st);
        return false;
    }

    // 6. Start TX macro DEC0 + configure FE capture stream
    if (iceland_mic_hw_start_dec() != 0) {
        iceland_power_log("iceland-mic: TX DEC0 start failed\n");
        return false;
    }
    if (!gprCmd(a, ar_config_capture_stream(b, sizeof b, kMicPort, ++a->token, &micFmt), b, AR_OP_SET_CFG, &st)) {
        iceland_power_log("iceland-mic: config_capture_stream failed st=0x%x\n", st);
        return false;
    }
    iceland_mic_hw_set_mute(1); // muted while idle
    iceland_power_log("iceland-mic: AudioReach TX_CODEC_DMA_TX_3 (48kHz mono) OPEN + MEM_MAP OK! handle=0x%x addr=0x%llx\n",
                      a->micMemHandle, (unsigned long long)a->micDspAddr);
    return true;
}

void cacheClean(const void *p, uint32_t bytes) {
    uintptr_t a = reinterpret_cast<uintptr_t>(p) & ~63ULL;
    const uintptr_t end = reinterpret_cast<uintptr_t>(p) + bytes;
    for (; a < end; a += 64u) __asm__ volatile("dc cvac, %0" :: "r"(a) : "memory");
    __asm__ volatile("dsb sy" ::: "memory");
}

void notePeak(const int16_t *p, uint32_t count) {
    int32_t peak = 0;
    for (uint32_t i = 0; i < count; ++i) {
        const int32_t v = p[i] < 0 ? -p[i] : p[i];
        if (v > peak) peak = v;
    }
    if (peak > 0x7fff) peak = 0x7fff;
    const uint32_t cur = (uint32_t)native_audio_service[7];
    if ((uint32_t)peak > (cur & 0xffffu)) {
        native_audio_service[7] = (int32_t)((cur & ~0xffffu) | (uint32_t)peak);
    }
}

uint64_t framesNow(AudioCtx *a) {
    const uint64_t now = mach_absolute_time(), anchor = a->ctl->out_anchor_host;
    if (now <= anchor || !a->ctl->ticks_per_frame_q32) return 0;
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(now - anchor, &ns);
    return (ns / 1000000ULL) * (kRate / 1000ULL) + ((ns % 1000000ULL) * (kRate / 1000ULL)) / 1000000ULL;
}

void syncPlayback(AudioCtx *a) {
    if (!a->ctl || a->tone) return;
    const uint64_t now = framesNow(a), played = a->donePeriod - a->firstPeriod;
    const int64_t lead = (int64_t)(a->nextPeriod * kPeriodFrames) - (int64_t)now;
    if (played < 2u * kInFlight) return;
    if (played == 2u * kInFlight) {
        a->baseLead = lead;
        native_audio_sync[4] = (int32_t)lead;
        const int64_t want = lead + 2 * (int64_t)kPeriodFrames;
        a->ctl->lead_frames = (uint32_t)(want < (int64_t)kLeadFrames ? kLeadFrames : (want > 24000 ? 24000 : want));
        return;
    }
    const int64_t drift = lead - a->baseLead;
    if (drift < native_audio_sync[1]) native_audio_sync[1] = (int32_t)drift;
    if (drift > native_audio_sync[2]) native_audio_sync[2] = (int32_t)drift;
    if (drift > kDriftLimit || drift < -kDriftLimit) {
        const int64_t target = (int64_t)now + a->baseLead + (int64_t)(kPeriodFrames / 2u);
        a->nextPeriod = (target > 0) ? ((uint64_t)target / kPeriodFrames) : a->donePeriod;
        native_audio_sync[0] = native_audio_sync[0] + 1;
    }
}

// Audiophile 5-stage 6-speaker bass-forward DSP chain (48 kHz, pure fixed-point):
//   1. 4th-order Butterworth HPF (2 cascaded biquads, Q30 coeffs / Q12 state):
//      - Default 60 Hz (-16.6 dB @ 30 Hz: protects micro-woofer excursion while unlocking deep 60-120 Hz bass)
//      - Boot-arg audio-hp=130 or audio-hp=150 selects stricter HPF; audio-hp=0 bypasses DSP chain.
//   2. Stereo-linked 2.5:1 compressor over -24 dBFS (2068/32768) with +6.5 dB makeup (runs BEFORE EQ & exciter).
//   3. Psychoacoustic sub-bass harmonic exciter (MaxxBass-style, 45-115 Hz LPF -> soft full-wave harmonic
//      generator -> 195 Hz BPF Q=0.90) synthesizing audible 120-260 Hz 2nd/3rd bass harmonics for micro-woofers
//      with zero vocal distortion and zero DC offset.
//   4. 4-band bold bass-forward tablet speaker EQ (-1.5 dB headroom trim, ~+12 dB net bass-to-mid contrast):
//      - 115 Hz +9.0 dB low shelf (S=0.78): massive deep low-end foundation
//      - 175 Hz +5.5 dB bell (Q=0.80): tactile 4-woofer chest punch
//      - 1.8 kHz -4.0 dB bell (Q=0.65): wide chassis midrange dip so bass truly stands out
//      - 10.5 kHz +1.5 dB high shelf (S=0.707): crisp vocal & cymbal air
//   5. Smooth peak soft-limiter (knee -3.1 dBFS = 23000, asymptotic ceiling -1.0 dBFS = 29204, zero TFA9866 clipping).
static const int64_t kHp60Q30[2][5] = {
    { 1065990377LL, -2131980755LL, 1065990377LL, -2131947876LL, 1058271809LL },
    { 1070507793LL, -2141015585LL, 1070507793LL, -2140982568LL, 1067306779LL },
};
static const int64_t kHp130Q30[2][5] = {
    { 1057046412LL, -2114092824LL, 1057046412LL, -2113939768LL, 1040504055LL },
    { 1066717846LL, -2133435692LL, 1066717846LL, -2133281236LL, 1059848324LL },
};
static const int64_t kHp150Q30[2][5] = {
    { 1054503587LL, -2109007175LL, 1054503587LL, -2108803890LL, 1035468636LL },
    { 1065634382LL, -2131268765LL, 1065634382LL, -2131063334LL, 1057732371LL },
};
static const int64_t kToneEqQ30[4][5] = {
    { 1080624042LL, -2127124357LL, 1046904979LL, -2127254899LL, 1053656655LL }, // 115 Hz +9.0 dB low shelf S=0.78
    { 1083536540LL, -2124757252LL, 1041778318LL, -2124757252LL, 1051573034LL }, // 175 Hz +5.5 dB Q=0.80
    { 1000677855LL, -1703124145LL,  750840892LL, -1703124145LL,  677776923LL }, // 1.8 kHz -4.0 dB Q=0.65
    { 1181428322LL,  -307129461LL,  118599541LL,  -179677981LL,   98834559LL }, // 10.5 kHz +1.5 dB high shelf
};
static const int64_t kSubLp115Q30[1][5] = {
    {      60188LL,      120375LL,      60188LL, -2124625593LL, 1051124519LL }, // 115 Hz 2nd-order LPF
};
static const int64_t kSubBp195Q30[1][5] = {
    {   15012006LL,           0LL,  -15012006LL, -2116769861LL, 1043717813LL }, // 195 Hz Q=0.90 BPF
};
static const uint16_t kCompGainQ14[33] = {
    34627u, 34627u, 34627u, 27308u, 22979u, 20100u, 18017u, 16425u,
    15161u, 14126u, 13261u, 12524u, 11887u, 11329u, 10837u, 10397u,
    10002u,  9645u,  9320u,  9022u,  8749u,  8496u,  8263u,  8045u,
     7842u,  7653u,  7475u,  7307u,  7149u,  7001u,  6860u,  6726u,
     6599u,
};
static int64_t  gHpState[2][2][4];
static int64_t  gEqState[2][4][4];
static int64_t  gSubLpState[1][4];
static int64_t  gSubBpState[1][4];
static uint32_t gCompEnvQ16 = 0;
static uint32_t gQuietCount = 0;
static uint32_t gGateQ12 = 4096u;
static uint32_t gSpeakerHpHz = 60u;

static void resetSpeakerDsp() {
    memset(gHpState, 0, sizeof(gHpState));
    memset(gEqState, 0, sizeof(gEqState));
    memset(gSubLpState, 0, sizeof(gSubLpState));
    memset(gSubBpState, 0, sizeof(gSubBpState));
    gCompEnvQ16 = 0u;
    gQuietCount = 0u;
    gGateQ12 = 4096u;
}

static inline int64_t runBiquads(int64_t x, int64_t (*st)[4], const int64_t (*k)[5], unsigned count) {
    for (unsigned s = 0; s < count; ++s) {
        int64_t *z = st[s];
        const int64_t *c = k[s];
        // Symmetric rounding toward zero / nearest without asymmetric +0.5 bias prevents DC limit-cycle buzz!
        const int64_t acc = c[0] * x + c[1] * z[0] + c[2] * z[1] - c[3] * z[2] - c[4] * z[3];
        int64_t y = (acc >= 0) ? ((acc + (1LL << 29)) >> 30) : -((-acc + (1LL << 29)) >> 30);
        if (y > (1LL << 29)) y = (1LL << 29);
        else if (y < -(1LL << 29)) y = -(1LL << 29);
        z[1] = z[0]; z[0] = x;
        z[3] = z[2]; z[2] = y;
        x = y;
    }
    return x;
}

static inline int16_t softLimitSample(int32_t v) {
    const int32_t neg = (v < 0);
    int32_t a = neg ? -v : v;
    if (a > 23000) {
        const int32_t over = a - 23000;
        a = 23000 + (int32_t)(((int64_t)6204 * over) / (over + 6204));
    }
    if (a > 29204) a = 29204;
    return (int16_t)(neg ? -a : a);
}

static inline void processSpeakerPair(int16_t &lSample, int16_t &rSample) {
    if (gSpeakerHpHz == 0u) return;
    // True silence gate: prevent +6.5 dB idle compressor makeup from amplifying dither or IIR tails
    const int32_t inAbsL = lSample < 0 ? -lSample : lSample;
    const int32_t inAbsR = rSample < 0 ? -rSample : rSample;
    const int32_t inMag = inAbsL > inAbsR ? inAbsL : inAbsR;
    if (inMag < 10) {
        if (gQuietCount < 4800u) gQuietCount++; // ~100 ms hold before closing gate
        if (gQuietCount >= 4800u) {
            if (gGateQ12 > 8u) {
                gGateQ12 -= 8u;
            } else {
                gGateQ12 = 0u;
                memset(gHpState, 0, sizeof(gHpState));
                memset(gEqState, 0, sizeof(gEqState));
                memset(gSubLpState, 0, sizeof(gSubLpState));
                memset(gSubBpState, 0, sizeof(gSubBpState));
                gCompEnvQ16 = 0u;
                lSample = 0;
                rSample = 0;
                return;
            }
        }
    } else {
        gQuietCount = 0u;
        if (gGateQ12 < 4096u) {
            gGateQ12 = (gGateQ12 + 32u > 4096u) ? 4096u : (gGateQ12 + 32u);
        }
    }

    const int64_t (*hpK)[5] = (gSpeakerHpHz >= 145u) ? kHp150Q30 : (gSpeakerHpHz >= 110u) ? kHp130Q30 : kHp60Q30;

    // 1. 4th-order Butterworth HPF on both channels (Q12)
    int64_t lx = runBiquads((int64_t)lSample << 12, gHpState[0], hpK, 2u);
    int64_t rx = runBiquads((int64_t)rSample << 12, gHpState[1], hpK, 2u);

    // 2. Stereo-linked 2.5:1 compressor BEFORE bass EQ & exciter so bass kicks keep full dynamic punch
    int32_t lAbs = (int32_t)((lx >= 0 ? lx : -lx) >> 12);
    int32_t rAbs = (int32_t)((rx >= 0 ? rx : -rx) >> 12);
    int32_t mag = (lAbs > rAbs) ? lAbs : rAbs;
    if (mag > 32768) mag = 32768;
    const uint32_t magQ16 = (uint32_t)mag << 16;
    if (magQ16 > gCompEnvQ16) {
        gCompEnvQ16 += (magQ16 - gCompEnvQ16) >> 7;
    } else {
        gCompEnvQ16 -= (gCompEnvQ16 - magQ16) >> 13;
    }
    const uint32_t eLin = gCompEnvQ16 >> 16;
    const uint32_t idx = eLin >> 10;
    uint32_t gQ14;
    if (idx >= 32u) {
        gQ14 = kCompGainQ14[32];
    } else {
        const int32_t g0 = kCompGainQ14[idx];
        const int32_t g1 = kCompGainQ14[idx + 1u];
        gQ14 = (uint32_t)(g0 + (((g1 - g0) * (int32_t)(eLin & 1023u)) >> 10));
    }
    lx = (lx * (int64_t)gQ14 + (lx >= 0 ? 8192LL : -8192LL)) >> 14;
    rx = (rx * (int64_t)gQ14 + (rx >= 0 ? 8192LL : -8192LL)) >> 14;

    // 3. Psychoacoustic sub-bass harmonic exciter (MaxxBass-style):
    //    Isolate 45-115 Hz sub-bass, softly rectify to synthesize warm 2nd/3rd harmonics (120-260 Hz),
    //    bandpass at 195 Hz (strips DC + keeps vocals untouched), and blend into both channels.
    const int64_t mono = (lx + rx) >> 1;
    const int64_t sub = runBiquads(mono, gSubLpState, kSubLp115Q30, 1u);
    const int64_t subAbs = (sub >= 0) ? sub : -sub;
    const int64_t shaped = (subAbs * 67108864LL) / (subAbs + 67108864LL);
    const int64_t harm = runBiquads(shaped, gSubBpState, kSubBp195Q30, 1u);
    const int64_t harmMix = (harm * 9LL) >> 3;
    lx += harmMix;
    rx += harmMix;

    // 4. -1.5 dB headroom trim + 4-band bold bass-forward tablet speaker EQ (before soft-limiter)
    lx = (lx * 27LL) >> 5;
    rx = (rx * 27LL) >> 5;
    lx = runBiquads(lx, gEqState[0], kToneEqQ30, 4u);
    rx = runBiquads(rx, gEqState[1], kToneEqQ30, 4u);

    if (gGateQ12 < 4096u) {
        lx = (lx * (int64_t)gGateQ12) >> 12;
        rx = (rx * (int64_t)gGateQ12) >> 12;
    }

    // 4. Smooth peak soft-limiter (ceiling -1.0 dBFS = 29204)
    const int32_t lo = (int32_t)((lx + (lx >= 0 ? 2048LL : -2048LL)) >> 12);
    const int32_t ro = (int32_t)((rx + (rx >= 0 ? 2048LL : -2048LL)) >> 12);
    lSample = softLimitSample(lo);
    rSample = softLimitSample(ro);
}

bool submitPeriod(AudioCtx *a, uint64_t n) {
    if (!a->dmaVa || !a->memHandle) return false;
    uint8_t b[GPR_MAX_PACKET];
    int16_t tmp[kPeriodFrames * kChannels];
    const uint32_t slot = (uint32_t)(n % kSlots);
    int16_t *dst = reinterpret_cast<int16_t *>(a->dmaVa + slot * kPeriodBytes);
    const uint32_t at = (uint32_t)((n * kPeriodFrames) % kRingFrames);
    const uint32_t head = (kRingFrames - at < kPeriodFrames) ? (kRingFrames - at) : kPeriodFrames;
    memcpy(tmp, a->outSamples + at * kChannels, head * kChannels * sizeof(int16_t));
    if (head < kPeriodFrames) {
        memcpy(tmp + head * kChannels, a->outSamples, (kPeriodFrames - head) * kChannels * sizeof(int16_t));
    }
    if (!a->tone && a->ctl) {
        memset(a->outSamples + at * kChannels, 0, head * kChannels * sizeof(int16_t));
        if (head < kPeriodFrames) memset(a->outSamples, 0, (kPeriodFrames - head) * kChannels * sizeof(int16_t));
        uint64_t recent = 0;
        nanoseconds_to_absolutetime(100000000ULL, &recent);
        const uint32_t wantNow = __atomic_load_n(&a->want, __ATOMIC_ACQUIRE);
        if ((wantNow & ShengAudioOutputRunning) && mach_absolute_time() - a->ctl->out_written_host < recent &&
            a->ctl->out_written < (n + 1u) * kPeriodFrames) {
            a->ctl->out_late = a->ctl->out_late + 1;
        } else if ((wantNow & ShengAudioOutputRunning) && a->ctl->out_written >= (n + 1u) * kPeriodFrames) {
            uint32_t run = 0, longest = 0, loud = 0;
            for (uint32_t i = 0; i < kPeriodFrames; ++i) {
                const bool quiet = tmp[2u * i] == 0 && tmp[2u * i + 1u] == 0;
                run = quiet ? run + 1u : 0u;
                if (run > longest) longest = run;
                if (!quiet) loud++;
            }
            if (longest >= 64u && loud) a->ctl->out_holes = a->ctl->out_holes + 1;
        }
        notePeak(tmp, kPeriodFrames * kChannels);
        for (uint32_t i = 0; i < kPeriodFrames; ++i) {
            processSpeakerPair(tmp[2u * i + 0u], tmp[2u * i + 1u]);
        }
    }
    memcpy(dst, tmp, kPeriodBytes);
    cacheClean(dst, kPeriodBytes);
    if (!gprSend(a, b, ar_write(b, sizeof b, kPort, (uint32_t)n, a->dspAddr + slot * kPeriodBytes, a->memHandle, kPeriodBytes))) {
        return false;
    }
    native_audio_stats[4] = native_audio_stats[4] + 1;
    a->inFlight++;
    return true;
}

void startOutput(AudioCtx *a) {
    if (a->running || !a->graphReady) return;
    // Drain any stale WRITE_DONE packets from a previous run so inFlight is exact
    {
        ArAnswer stale;
        while (nextAnswer(a, stale, 0u)) {
            if (stale.opcode == AR_OP_WRITE_DONE) native_audio_stats[5] = native_audio_stats[5] + 1;
        }
    }
    if (!graphsCmd(a, AR_OP_GRAPH_PREPARE) || !graphsCmd(a, AR_OP_GRAPH_START)) {
        IOLog("iceland-audio: GRAPH PREPARE/START failed st=0x%x\n", native_audio_stats[1]);
        return;
    }
    // Power up pre-initialized 6x TFA9866 AFTER Primary TDM 12.288 MHz clock is live, BEFORE queueing periods
    // so I2C + 25 ms settle never starves the initial DSP buffer queue!
    if (native_audio_stats[6] && !a->ampsPowered) {
        IcelandTfaIo tio = { tfaRegRead16, tfaRegWrite16, tfaSleepMs, a };
        iceland_tfa_power(&tio, a->amps, 1);
        a->ampsPowered = true;
    }
    resetSpeakerDsp();
    a->nextPeriod = a->donePeriod = a->firstPeriod = (framesNow(a) + kPeriodFrames - 1u) / kPeriodFrames;
    a->baseLead = 0;
    a->ctl->out_frames = 0;
    a->inFlight = 0;
    a->running = true;
    while (a->inFlight < kInFlight && submitPeriod(a, a->nextPeriod)) a->nextPeriod++;
    __atomic_or_fetch(&a->ctl->state, ShengAudioOutputRunning, __ATOMIC_ACQ_REL);
}

void stopOutput(AudioCtx *a) {
    if (!a->running) return;
    a->running = false;
    // Power down amps while Primary TDM clock is still running (H_MUTE=1 -> AMPE=0 -> MANSCONF=0 -> PWDN=1)
    if (a->ampsPowered) {
        IcelandTfaIo tio = { tfaRegRead16, tfaRegWrite16, tfaSleepMs, a };
        iceland_tfa_power(&tio, a->amps, 0);
        a->ampsPowered = false;
    }
    (void)graphsCmd(a, AR_OP_GRAPH_STOP);
    // Drain flushed WRITE_DONE replies from AR_OP_GRAPH_STOP so next startOutput() never has stale inFlight
    const uint64_t drainEnd = nowMs() + 80ULL;
    while (a->inFlight && nowMs() < drainEnd) {
        ArAnswer ans;
        if (!nextAnswer(a, ans, 20u)) break;
        if (ans.opcode == AR_OP_WRITE_DONE) {
            native_audio_stats[5] = native_audio_stats[5] + 1;
            if (a->inFlight) a->inFlight--;
        }
    }
    a->inFlight = 0;
    // Clear stale ring samples only when idle (never inside startOutput where coreaudiod is already writing!)
    if (!a->tone && a->outSamples && (__atomic_load_n(&a->want, __ATOMIC_ACQUIRE) & ShengAudioOutputRunning) == 0u) {
        memset(a->outSamples, 0, kRingFrames * kChannels * sizeof(int16_t));
    }
    __atomic_and_fetch(&a->ctl->state, ~ShengAudioOutputRunning, __ATOMIC_ACQ_REL);
}

bool submitMicRead(AudioCtx *a, uint32_t slot) {
    if (!a->micDmaVa || !a->micMemHandle || slot >= kMicSlots) return false;
    uint8_t b[GPR_MAX_PACKET];
    const uint64_t addr = a->micDspAddr + static_cast<uint64_t>(slot) * kMicPeriodBytes;
    if (!gprSend(a, b, ar_read(b, sizeof b, kMicPort, slot, addr, a->micMemHandle, kMicPeriodBytes))) {
        return false;
    }
    a->micInFlight++;
    return true;
}

void startInput(AudioCtx *a) {
    if (a->micRunning || !a->micGraphReady || !a->ctl) return;
    uint8_t b[GPR_MAX_PACKET];
    uint32_t st = 0xffu;
    if (!gprCmd(a, ar_graph_command(b, sizeof b, kMicPort, ++a->token, AR_OP_GRAPH_PREPARE, AR_SG_MIC), b, AR_OP_GRAPH_PREPARE, &st) ||
        !gprCmd(a, ar_graph_command(b, sizeof b, kMicPort, ++a->token, AR_OP_GRAPH_PREPARE, AR_SG_CAPTURE), b, AR_OP_GRAPH_PREPARE, &st) ||
        !gprCmd(a, ar_graph_command(b, sizeof b, kMicPort, ++a->token, AR_OP_GRAPH_START, AR_SG_CAPTURE), b, AR_OP_GRAPH_START, &st)) {
        iceland_power_log("iceland-mic: startInput FE PREPARE/START failed st=0x%x\n", st);
        return;
    }
    if (!gprCmd(a, ar_graph_command(b, sizeof b, kMicPort, ++a->token, AR_OP_GRAPH_START, AR_SG_MIC), b, AR_OP_GRAPH_START, &st)) {
        iceland_power_log("iceland-mic: startInput BE START failed st=0x%x\n", st);
        (void)gprCmd(a, ar_graph_command(b, sizeof b, kMicPort, ++a->token, AR_OP_GRAPH_STOP, AR_SG_CAPTURE), b, AR_OP_GRAPH_STOP);
        return;
    }
    a->micInFlight = 0;
    for (uint32_t s = 0; s < kMicSlots; ++s) {
        (void)submitMicRead(a, s);
    }
    iceland_mic_hw_set_mute(0);
    a->micStartMs = nowMs();
    a->micHpfDone = false;
    a->micRunning = true;
    const uint64_t cur = framesNow(a);
    a->ctl->in_written = cur;
    a->ctl->in_frames = 0;
    __atomic_or_fetch(&a->ctl->state, ShengAudioInputRunning, __ATOMIC_ACQ_REL);
    iceland_power_log("iceland-mic: capture STARTED (inFlight=%u anchorNow=%llu)\n",
                      a->micInFlight, (unsigned long long)cur);
}

void stopInput(AudioCtx *a) {
    if (!a->micRunning) return;
    a->micRunning = false;
    iceland_mic_hw_set_mute(1);
    uint8_t b[GPR_MAX_PACKET];
    (void)gprCmd(a, ar_graph_command(b, sizeof b, kMicPort, ++a->token, AR_OP_GRAPH_STOP, AR_SG_MIC), b, AR_OP_GRAPH_STOP);
    (void)gprCmd(a, ar_graph_command(b, sizeof b, kMicPort, ++a->token, AR_OP_GRAPH_STOP, AR_SG_CAPTURE), b, AR_OP_GRAPH_STOP);
    const uint64_t drainEnd = nowMs() + 100ULL;
    while (a->micInFlight && nowMs() < drainEnd) {
        ArAnswer ans;
        if (!nextAnswer(a, ans, 20u)) break;
        if (ans.opcode == AR_OP_READ_DONE) {
            if (a->micInFlight) a->micInFlight--;
        } else if (ans.opcode == AR_OP_WRITE_DONE) {
            native_audio_stats[5] = native_audio_stats[5] + 1;
            if (a->inFlight) a->inFlight--;
        }
    }
    a->micInFlight = 0;
    if (a->ctl) __atomic_and_fetch(&a->ctl->state, ~ShengAudioInputRunning, __ATOMIC_ACQ_REL);
    iceland_power_log("iceland-mic: capture STOPPED (bufs=%u peak=%u)\n", a->micBufsDone, a->micPeak);
}

void handleAnswer(AudioCtx *a, const ArAnswer &ans) {
    if (ans.opcode == AR_OP_WRITE_DONE) {
        native_audio_stats[5] = native_audio_stats[5] + 1;
        if (ans.status) native_audio_stats[1] = (int32_t)ans.status;
        if (a->inFlight) a->inFlight--;
        a->donePeriod++;
        if (a->ctl) a->ctl->out_frames = (a->donePeriod - a->firstPeriod) * kPeriodFrames;
        if (a->running) {
            syncPlayback(a);
            while (a->inFlight < kInFlight && submitPeriod(a, a->nextPeriod)) a->nextPeriod++;
        }
    } else if (ans.opcode == AR_OP_READ_DONE) {
        if (a->micInFlight) a->micInFlight--;
        const uint32_t slot = ans.token;
        if (a->micRunning && ans.status == 0 && slot < kMicSlots && a->micDmaVa && a->inSamples && a->ctl) {
            uint32_t off = ans.offset;
            uint32_t sz = ans.data_bytes;
            if (off > kMicPeriodBytes) off = 0;
            if (sz > kMicPeriodBytes - off) sz = kMicPeriodBytes - off;
            const uint32_t frames = sz / sizeof(int16_t);
            __asm__ volatile("dsb sy" ::: "memory");
            const volatile int16_t *src = reinterpret_cast<const volatile int16_t *>(
                a->micDmaVa + static_cast<size_t>(slot) * kMicPeriodBytes + off);
            uint64_t w = a->ctl->in_written;
            const uint64_t nowF = framesNow(a);
            // Keep capture write head gently synced near CoreAudio's live sample timeline
            if (w + 19200ULL < nowF || w > nowF + 19200ULL) {
                w = (nowF > frames) ? (nowF - frames) : 0ULL;
            }
            uint32_t pk = 0;
            for (uint32_t i = 0; i < frames; ++i) {
                const int16_t s = src[i];
                a->inSamples[(w + i) % kRingFrames] = s;
                const uint32_t m = static_cast<uint32_t>(s < 0 ? -s : s);
                if (m > pk) pk = m;
            }
            __asm__ volatile("dsb sy" ::: "memory");
            a->ctl->in_written = w + frames;
            a->micFramesTotal += frames;
            a->ctl->in_frames = a->micFramesTotal;
            a->micBufsDone++;
            if (pk > a->micPeak) a->micPeak = pk;
            if (!a->micHpfDone && (nowMs() - a->micStartMs) >= 300ULL) {
                a->micHpfDone = true;
                iceland_mic_hw_hpf_settle();
            }
            (void)submitMicRead(a, slot);
        }
    }
}

bool configureAudioSmmuBypass() {
    Region smmu;
    if (!mapRegion(0x15000000ULL, 0x100000ULL, smmu)) {
        IOLog("iceland-audio: apps-smmu map(0x100000) failed\n");
        return false;
    }
    auto sRd = [](void *c, unsigned off) -> uint32_t {
        return rd32(reinterpret_cast<uintptr_t>(c), off);
    };
    auto sWr = [](void *c, unsigned off, uint32_t v) {
        wr32(reinterpret_cast<uintptr_t>(c), off, v);
    };
    struct smmu_io io = { reinterpret_cast<void *>(smmu.va), sRd, sWr };
    const uint32_t scr0 = sRd(io.ctx, 0x00u);
    const uint32_t idr0 = sRd(io.ctx, 0x20u);
    const uint32_t idr1 = sRd(io.ctx, 0x24u);
    const uint32_t idr2 = sRd(io.ctx, 0x28u);
    const uint32_t gfsr = sRd(io.ctx, 0x48u);
    const unsigned banks = idr1 & 0xffu;
    const unsigned pages = 1u << (((idr1 >> 28) & 7u) + 1u);
    uint32_t lastSctlr = 0, lastCbar = 0, lastCba2r = 0;
    if (banks >= 2u && (pages + banks) * 4096u <= 0x100000u) {
        const unsigned last = banks - 1u;
        lastSctlr = sRd(io.ctx, (pages + last) * 4096u);
        lastCbar  = sRd(io.ctx, 0x1000u + 4u * last);
        lastCba2r = sRd(io.ctx, 0x1800u + 4u * last);
    }
    const struct smmu_plan pAud  = smmu_plan_bypass(&io, 0x1001u, kLowDmaPa, kDmaBytes);
    const struct smmu_plan pWifi = smmu_plan_bypass(&io, 0x1401u, 0xb0000000ULL, 0x08000000ULL);
    IOLog("iceland-audio: SMMU(RO) scr0=0x%x idr=(%x,%x,%x) gfsr=0x%x banks=%u pages=%u lastCb=(sctlr=%x cbar=%x cba2r=%x)\n",
          scr0, idr0, idr1, idr2, gfsr, banks, pages, lastSctlr, lastCbar, lastCba2r);
    IOLog("iceland-audio: SMMU plan aud(0x1001)=[slot=%u bank=%u reuse=%d rdy=%d err='%s'] wifi(0x1401)=[slot=%u bank=%u reuse=%d rdy=%d err='%s']\n",
          pAud.slot, pAud.bank, pAud.reuse, pAud.bank_ready, pAud.error ? pAud.error : "ok",
          pWifi.slot, pWifi.bank, pWifi.reuse, pWifi.bank_ready, pWifi.error ? pWifi.error : "ok");
    if (pAud.error) return false;

    // Configure all 4 msm-audio-ion SIDs (live.dts: <0x1001 0x80>, <0x1041 0x20>) on shared bypass bank (banks-1)
    static const uint16_t kAudSids[4] = { 0x1001u, 0x1081u, 0x1041u, 0x1061u };
    unsigned mapped = 0;
    for (unsigned i = 0; i < 4u; ++i) {
        struct smmu_plan p = smmu_plan_bypass(&io, kAudSids[i], kLowDmaPa, kDmaBytes);
        const char *err = smmu_configure_bypass(&io, &p, kAudSids[i]);
        if (!err) {
            mapped++;
        } else {
            IOLog("iceland-audio: SMMU sid=0x%04x bypass failed: %s\n", kAudSids[i], err);
        }
    }
    IOLog("iceland-audio: SMMU audio bypass mapped=%u/4 bank=%u slot0=%u\n", mapped, pAud.bank, pAud.slot);
    return mapped > 0;
}

void audioWorker(void *arg, wait_result_t) {
    const unsigned mode = static_cast<unsigned>(reinterpret_cast<uintptr_t>(arg));
    AudioCtx *a = static_cast<AudioCtx *>(IOMalloc(sizeof(AudioCtx)));
    if (!a) { native_audio_stats[0] = -1; thread_terminate(current_thread()); return; }
    memset(a, 0, sizeof(*a));
    a->rxLock = IOLockAlloc();
    a->rxSpin = IOSimpleLockAlloc();
    gAudio = a;
    {
        unsigned hp = 70u;
        if (PE_parse_boot_argn("audio-hp", &hp, sizeof(hp))) gSpeakerHpHz = hp;
    }
    // Register "adsp_apps" GLINK client IMMEDIATELY before ADSP boots so fast bw=11 boot never misses remote CMD_OPEN!
    ShengAdspClient cli = { onAdspState, onAdspRx };
    a->glinkCh = sheng_adsp_channel("adsp_apps", 512u, 20u, 1, &cli, a);

    IOSleep(2500);
    IOLog("iceland-audio: starting SM8850P Audio + 6x TFA9866 + AudioReach Primary-I2S0 (mode=%u)\n", mode);

    // 1. Allocate CoreAudio HAL shared memory + map 64 KiB 32-bit DMA buffer (0xac000000, WC)
    const size_t outBytes = (size_t)kRingFrames * kChannels * sizeof(int16_t);
    const size_t inBytes  = (size_t)kRingFrames * SHENG_AUDIO_IN_CHANNELS * sizeof(int16_t);
    const IOOptionBits memOpts = static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryKernelUserShared);
    a->control = OSSharedPtr<IOBufferMemoryDescriptor>(
        IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, memOpts, 4096, 4096), OSNoRetain);
    a->outRing = OSSharedPtr<IOBufferMemoryDescriptor>(
        IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, memOpts, outBytes, 4096), OSNoRetain);
    a->inRing = OSSharedPtr<IOBufferMemoryDescriptor>(
        IOBufferMemoryDescriptor::inTaskWithOptions(kernel_task, memOpts, inBytes, 4096), OSNoRetain);
    if (mapRegion(kLowDmaPa, kDmaBytes, a->dmaWin, kIOMapWriteCombineCache)) {
        a->dmaVa = reinterpret_cast<uint8_t *>(a->dmaWin.va);
        a->dspAddr = kLowDmaPa | (1ULL << 32);
        // Zero using volatile writes (avoid dc zva on write-combine memory!)
        for (uint32_t i = 0; i < kDmaBytes; i += 8u) *reinterpret_cast<volatile uint64_t *>(a->dmaVa + i) = 0ULL;
    }
    if (mapRegion(kMicDmaPa, kDmaBytes, a->micDmaWin, kIOMapWriteCombineCache)) {
        a->micDmaVa = reinterpret_cast<uint8_t *>(a->micDmaWin.va);
        a->micDspAddr = kMicDmaPa | (1ULL << 32);
        for (uint32_t i = 0; i < kDmaBytes; i += 8u) *reinterpret_cast<volatile uint64_t *>(a->micDmaVa + i) = 0ULL;
    }
    if (a->control && a->outRing && a->inRing) {
        memset(a->control->getBytesNoCopy(), 0, 4096);
        memset(a->outRing->getBytesNoCopy(), 0, outBytes);
        memset(a->inRing->getBytesNoCopy(), 0, inBytes);
        a->ctl = static_cast<ShengAudioControl *>(a->control->getBytesNoCopy());
        a->outSamples = static_cast<int16_t *>(a->outRing->getBytesNoCopy());
        a->inSamples  = static_cast<int16_t *>(a->inRing->getBytesNoCopy());
        a->ctl->magic = SHENG_AUDIO_MAGIC;
        a->ctl->version = SHENG_AUDIO_VERSION;
        a->ctl->rate = kRate;
        a->ctl->out_channels = kChannels;
        a->ctl->in_channels = SHENG_AUDIO_IN_CHANNELS;
        a->ctl->ring_frames = kRingFrames;
        a->ctl->period_frames = kPeriodFrames;
        a->ctl->lead_frames = kLeadFrames;
        mach_timebase_info_data_t tb = {};
        clock_timebase_info(&tb);
        // Exact 64-bit Q32 ticks/frame without __udivti3: ticksPerSec = (1e9 * denom) / numer = 19,200,000; 19200000/48000 = 400 exact!
        const uint64_t ticksPerSec = tb.numer ? ((1000000000ULL * (uint64_t)tb.denom) / (uint64_t)tb.numer) : 19200000ULL;
        const uint64_t q = ticksPerSec / kRate;
        const uint64_t r = ticksPerSec % kRate;
        a->ctl->ticks_per_frame_q32 = (q << 32) | ((r << 32) / kRate);
        iceland_power_log("iceland-audio: timebase=%u/%u hz=%llu ticks/frame=%llu lead=%u\n",
                          tb.numer, tb.denom, (unsigned long long)ticksPerSec, (unsigned long long)q, kLeadFrames);
        uint64_t anchor = mach_absolute_time();
        a->ctl->out_anchor_host = anchor;
        a->ctl->in_anchor_host = anchor;
        a->ctl->state = ShengAudioOutputReady | ShengAudioInputReady;
    }

    // 2. Publish ShengAudio IOKit service immediately so macOS coreaudiod + ShengAudio.driver bind cleanly!
    void *modHandle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    int postRc = -1;
    if (modHandle) {
        native_audio_service_static_init();
        postRc = OSMetaClass::postModLoad(modHandle);
        if (postRc == 0) {
            sheng_audio_service_start();
            native_audio_stats[0] = 20;
        }
    }
    IOLog("iceland-audio: ShengAudio IOKit service published postRc=%d (48kHz stereo HAL ready)\n", postRc);

    // 3. Configure Primary I2S0 pins (gpio122..125 func 1) + Dual I2C buses + Probe 6x TFA9866 amps
    Region gccQup1Halt, gccQup1S0, gccQup4Halt, gccQup4S3;
    if ((mode & 2u) && mapRegion(kGcc + 0x52000ULL, 0x1000, a->gccVote) &&
        mapRegion(kGcc + 0x23000ULL, 0x1000, gccQup1Halt) &&
        mapRegion(kGcc + 0x18000ULL, 0x1000, gccQup1S0) &&
        mapRegion(kGcc + 0x23000ULL, 0x1000, gccQup4Halt) &&
        mapRegion(kGcc + 0xa9000ULL, 0x1000, gccQup4S3) &&
        mapRegion(kI2cBase[0], 0x4000, a->se[0]) && mapRegion(kI2cBase[1], 0x4000, a->se[1])) {

        // Primary I2S0 pins (gpio122=sck, 123=data0, 124=data1, 125=ws): func 1, 6mA drive, no bias
        for (unsigned p = 0; p < 4u; ++p) {
            Region pin;
            if (mapRegion(kTlmm + (uint64_t)kPriI2sPins[p] * 0x1000ULL, 0x1000, pin)) {
                wr32(pin.va, 0u, (1u << 2) | (2u << 6));
            }
        }

        wr32(a->gccVote.va, kVoteQup1Off & 0xfffu, rd32(a->gccVote.va, kVoteQup1Off & 0xfffu) | kVoteQup1Bits);
        wr32(a->gccVote.va, kVoteQup4Off & 0xfffu, rd32(a->gccVote.va, kVoteQup4Off & 0xfffu) | kVoteQup4Bits);
        bool busClkOk[2] = { false, false };
        for (unsigned t = 0; t < 200u && !(busClkOk[0] && busClkOk[1]); ++t) {
            if (!busClkOk[0]) {
                uint32_t h1 = rd32(gccQup1Halt.va, 0x140u) | rd32(gccQup1Halt.va, 0x144u) |
                              rd32(gccQup1Halt.va, 0x148u) | rd32(gccQup1Halt.va, 0x15cu) |
                              rd32(gccQup1S0.va,   0x004u);
                if ((h1 & (1u << 31)) == 0u) busClkOk[0] = true;
            }
            if (!busClkOk[1]) {
                uint32_t h4 = rd32(gccQup4Halt.va, 0x548u) | rd32(gccQup4Halt.va, 0x54cu) |
                              rd32(gccQup4Halt.va, 0x550u) | rd32(gccQup4Halt.va, 0x564u) |
                              rd32(gccQup4S3.va,   0x3b8u);
                if ((h4 & (1u << 31)) == 0u) busClkOk[1] = true;
            }
            if (!(busClkOk[0] && busClkOk[1])) IODelay(20);
        }
        IOLog("iceland-audio: QUP I2C clocks qup1_se0=%u qup4_se3=%u\n",
              busClkOk[0] ? 1u : 0u, busClkOk[1] ? 1u : 0u);

        for (unsigned p = 0; p < 4u; ++p) {
            Region pin;
            if (mapRegion(kTlmm + (uint64_t)kI2cPins[p].gpio * 0x1000ULL, 0x1000, pin)) {
                wr32(pin.va, 0u, ((uint32_t)kI2cPins[p].func << 2) | 3u);
            }
        }
        for (unsigned i = 0; i < ICELAND_TFA_AMPS; ++i) {
            Region pin;
            if (mapRegion(kTlmm + (uint64_t)iceland_tfa_amps[i].rst_gpio * 0x1000ULL, 0x1000, pin)) {
                wr32(pin.va, 0u, (1u << 9));
                wr32(pin.va, 4u, 0u);
            }
        }
        IOSleep(2);
        for (unsigned i = 0; i < ICELAND_TFA_AMPS; ++i) {
            Region pin;
            if (mapRegion(kTlmm + (uint64_t)iceland_tfa_amps[i].rst_gpio * 0x1000ULL, 0x1000, pin)) {
                wr32(pin.va, 4u, 2u);
            }
        }
        IOSleep(5);

        for (unsigned b = 0; b < 2u; ++b) {
            if (!busClkOk[b]) continue;
            GeniIo io = { geniRd, geniWr, reinterpret_cast<void *>(a->se[b].va) };
            wr32(a->se[b].va, GENI_CLK_CFG, kClkCfg);
            wr32(a->se[b].va, GENI_SCL_COUNTERS, kSclCounters);
            uint32_t cfg = 0;
            if (geni_i2c_prepare(&a->bus[b], &io, 0x34u, &cfg) == 0) {
                a->busReady[b] = true;
                native_audio_stats[10 + b] = (int32_t)cfg;
            }
        }

        IcelandTfaIo tio = { tfaRegRead16, tfaRegWrite16, tfaSleepMs, a };
        uint32_t mask = 0;
        iceland_tfa_probe_all(&tio, a->amps, &mask);
        native_audio_stats[6] = (int32_t)mask;
        for (unsigned i = 0; i < ICELAND_TFA_AMPS; ++i) native_audio_tfa_revs[i] = a->amps[i].rev;
        const int initRc = mask ? iceland_tfa_init_all(&tio, a->amps) : -1;
        IOLog("iceland-audio: 6x TFA9866 probe mask=0x%02x init=%d hp=%uHz revs=%04x,%04x,%04x,%04x,%04x,%04x\n",
              mask, initRc, gSpeakerHpHz, a->amps[0].rev, a->amps[1].rev, a->amps[2].rev,
              a->amps[3].rev, a->amps[4].rev, a->amps[5].rev);
    }

    // 4. Configure safe last-bank SMMU bypass for Audio SIDs (0x1001/0x1081/0x1041/0x1061), then wait for ADSP GLINK
    const bool smmuOk = configureAudioSmmuBypass();
    for (unsigned w = 0; w < 300u && !__atomic_load_n(&a->adspUp, __ATOMIC_ACQUIRE); ++w) IOSleep(100);
    if (__atomic_load_n(&a->adspUp, __ATOMIC_ACQUIRE)) {
        if (dspReady(a)) {
            IOLog("iceland-audio: ADSP SPF READY! opening Primary-I2S0 speaker graph...\n");
            if (openSpeakerGraph(a)) {
                native_audio_stats[0] = 56;
                if (smmuOk) {
                    a->graphReady = true;
                    // Log factory POR registers of amp 0 before powering up, then run 450 ms gentle 750 Hz chime!
                    if (native_audio_stats[6]) {
                        uint16_t p00=0, p01=0, p02=0, p04=0, p20=0, p21=0, p22=0;
                        (void)tfaRegRead16(a, iceland_tfa_amps[0].bus, iceland_tfa_amps[0].addr, 0x00u, &p00);
                        (void)tfaRegRead16(a, iceland_tfa_amps[0].bus, iceland_tfa_amps[0].addr, 0x01u, &p01);
                        (void)tfaRegRead16(a, iceland_tfa_amps[0].bus, iceland_tfa_amps[0].addr, 0x02u, &p02);
                        (void)tfaRegRead16(a, iceland_tfa_amps[0].bus, iceland_tfa_amps[0].addr, 0x04u, &p04);
                        (void)tfaRegRead16(a, iceland_tfa_amps[0].bus, iceland_tfa_amps[0].addr, 0x20u, &p20);
                        (void)tfaRegRead16(a, iceland_tfa_amps[0].bus, iceland_tfa_amps[0].addr, 0x21u, &p21);
                        (void)tfaRegRead16(a, iceland_tfa_amps[0].bus, iceland_tfa_amps[0].addr, 0x22u, &p22);
                        iceland_power_log("iceland-audio: TFA0 POR r00=%04x r01=%04x r02=%04x r04=%04x r20=%04x r21=%04x r22=%04x\n",
                                          p00, p01, p02, p04, p20, p21, p22);
                    }
                    if (a->outSamples) {
                        for (uint32_t i = 0; i < kRingFrames; ++i) {
                            const int16_t s = (int16_t)(kSine[i & 63u] / 4);
                            a->outSamples[i * 2u + 0u] = s;
                            a->outSamples[i * 2u + 1u] = s;
                        }
                    }
                    a->tone = true;
                    startOutput(a);
                    const uint64_t endTone = nowMs() + 450ULL;
                    while (nowMs() < endTone) {
                        ArAnswer ans;
                        if (nextAnswer(a, ans, 40u)) handleAnswer(a, ans);
                    }
                    // Read live TFA9866 status + physical GPIO122(SCK)/123(D0)/124(D1)/125(WS) toggles while streaming!
                    uint32_t sckT = 0, wsT = 0, d0T = 0, d1T = 0, cfg122 = 0, cfg125 = 0;
                    {
                        Region pSck, pD0, pD1, pWs;
                        if (mapRegion(kTlmm + 122ULL * 0x1000ULL, 0x1000, pSck) &&
                            mapRegion(kTlmm + 123ULL * 0x1000ULL, 0x1000, pD0) &&
                            mapRegion(kTlmm + 124ULL * 0x1000ULL, 0x1000, pD1) &&
                            mapRegion(kTlmm + 125ULL * 0x1000ULL, 0x1000, pWs)) {
                            cfg122 = rd32(pSck.va, 0u);
                            cfg125 = rd32(pWs.va,  0u);
                            uint32_t prevS = rd32(pSck.va, 4u) & 1u;
                            uint32_t prev0 = rd32(pD0.va,  4u) & 1u;
                            uint32_t prev1 = rd32(pD1.va,  4u) & 1u;
                            uint32_t prevW = rd32(pWs.va,  4u) & 1u;
                            for (unsigned k = 0; k < 512u; ++k) {
                                uint32_t curS = rd32(pSck.va, 4u) & 1u;
                                uint32_t cur0 = rd32(pD0.va,  4u) & 1u;
                                uint32_t cur1 = rd32(pD1.va,  4u) & 1u;
                                uint32_t curW = rd32(pWs.va,  4u) & 1u;
                                if (curS != prevS) { sckT++; prevS = curS; }
                                if (cur0 != prev0) { d0T++;  prev0 = cur0; }
                                if (cur1 != prev1) { d1T++;  prev1 = cur1; }
                                if (curW != prevW) { wsT++;  prevW = curW; }
                                IODelay(1);
                            }
                        }
                    }
                    uint16_t liveSt0[ICELAND_TFA_AMPS] = {}, liveSt1[ICELAND_TFA_AMPS] = {};
                    uint16_t sys0 = 0, clk0 = 0, man0 = 0, tdm0 = 0, tdm1 = 0;
                    for (unsigned i = 0; i < ICELAND_TFA_AMPS; ++i) {
                        (void)tfaRegRead16(a, iceland_tfa_amps[i].bus, iceland_tfa_amps[i].addr, 0x10u, &liveSt0[i]);
                        (void)tfaRegRead16(a, iceland_tfa_amps[i].bus, iceland_tfa_amps[i].addr, 0x11u, &liveSt1[i]);
                    }
                    (void)tfaRegRead16(a, iceland_tfa_amps[0].bus, iceland_tfa_amps[0].addr, 0x12u, &man0);
                    (void)tfaRegRead16(a, iceland_tfa_amps[0].bus, iceland_tfa_amps[0].addr, 0x00u, &sys0);
                    (void)tfaRegRead16(a, iceland_tfa_amps[0].bus, iceland_tfa_amps[0].addr, 0x04u, &clk0);
                    (void)tfaRegRead16(a, iceland_tfa_amps[0].bus, iceland_tfa_amps[0].addr, 0x12u, &man0);
                    (void)tfaRegRead16(a, iceland_tfa_amps[0].bus, iceland_tfa_amps[0].addr, 0x20u, &tdm0);
                    (void)tfaRegRead16(a, iceland_tfa_amps[0].bus, iceland_tfa_amps[0].addr, 0x21u, &tdm1);
                    iceland_power_log("iceland-audio: LIVE PLAYBACK TEST wrSent=%d wrDone=%d st=0x%x sckT=%u wsT=%u d0T=%u d1T=%u cfg=(%x,%x) r00=%04x r04=%04x man0=%04x tdm=(%04x,%04x) st0=%04x st1=(%04x,%04x,%04x,%04x,%04x,%04x)\n",
                          native_audio_stats[4], native_audio_stats[5], native_audio_stats[1],
                          sckT, wsT, d0T, d1T, cfg122, cfg125, sys0, clk0, man0, tdm0, tdm1, liveSt0[0],
                          liveSt1[0], liveSt1[1], liveSt1[2], liveSt1[3], liveSt1[4], liveSt1[5]);
                    stopOutput(a);
                    a->tone = false;
                    if (a->outSamples) memset(a->outSamples, 0, kRingFrames * kChannels * sizeof(int16_t));
                    // Open bottom microphone capture path (WCD9395 + swr2 + TX_CODEC_DMA_TX_3 -> inRing)
                    a->micGraphReady = openMicGraph(a);
                }
            }
        } else {
            IOLog("iceland-audio: ADSP SPF ready timeout (rx=%d st=0x%x)\n", native_audio_stats[2], native_audio_stats[1]);
        }
    }
    native_audio_stats[0] = 60;

    // 5. Real-time CoreAudio HAL service loop (full-duplex playback + microphone capture)
    uint64_t lastDiagMs = nowMs();
    for (;;) {
        const uint32_t want = __atomic_load_n(&a->want, __ATOMIC_ACQUIRE);
        const uint32_t sleepNow = __atomic_exchange_n(&a->sleepReq, 0u, __ATOMIC_ACQ_REL);
        if (a->graphReady) {
            if (sleepNow) {
                a->stopAsked = 0;
                a->micStopAsked = 0;
                if (a->running) stopOutput(a);
                if (a->micRunning) stopInput(a);
            } else {
                if (want & ShengAudioOutputRunning) {
                    a->stopAsked = 0;
                    if (!a->running) startOutput(a);
                } else if (a->running && !a->stopAsked) {
                    a->stopAsked = nowMs();
                } else if (a->running && nowMs() - a->stopAsked >= kKeepMs) {
                    a->stopAsked = 0;
                    stopOutput(a);
                }
                if (a->micGraphReady) {
                    if (want & ShengAudioInputRunning) {
                        a->micStopAsked = 0;
                        if (!a->micRunning) startInput(a);
                    } else if (a->micRunning && !a->micStopAsked) {
                        a->micStopAsked = nowMs();
                    } else if (a->micRunning && nowMs() - a->micStopAsked >= kKeepMs) {
                        a->micStopAsked = 0;
                        stopInput(a);
                    }
                }
            }
            ArAnswer ans;
            if (nextAnswer(a, ans, (a->running || a->micRunning) ? 50u : 250u)) {
                handleAnswer(a, ans);
                while (nextAnswer(a, ans, 0u)) handleAnswer(a, ans);
            }
        } else {
            IOSleep(50);
        }
        if (nowMs() - lastDiagMs >= 30000ULL && a->ctl) {
            lastDiagMs = nowMs();
            ShengAudioDiag *diag = reinterpret_cast<ShengAudioDiag *>(reinterpret_cast<uint8_t *>(a->ctl) + SHENG_AUDIO_DIAG_OFFSET);
            uint16_t dMan0 = 0, dSt1 = 0;
            // Never perform blocking I2C reads on the real-time audio worker while playback is running
            if (!a->running && native_audio_stats[6]) {
                (void)tfaRegRead16(a, iceland_tfa_amps[0].bus, iceland_tfa_amps[0].addr, 0x12u, &dMan0);
                (void)tfaRegRead16(a, iceland_tfa_amps[0].bus, iceland_tfa_amps[0].addr, 0x11u, &dSt1);
            }
            iceland_power_log("iceland-audio: HAL diag loads=%u vol=%u wr=%d/%d inFl=%u run=%d mic=(rdy=%d,run=%d,bufs=%u,pk=%u) want=0x%x late=%u holes=%u peak=%u lead=%u man0=%04x st1=%04x sync=(%d,%d,%d)\n",
                              diag->loads, diag->volume_milli, native_audio_stats[4], native_audio_stats[5],
                              a->inFlight, a->running ? 1 : 0, a->micGraphReady ? 1 : 0, a->micRunning ? 1 : 0,
                              a->micBufsDone, a->micPeak, want,
                              a->ctl->out_late, a->ctl->out_holes, (unsigned)(native_audio_service[7] & 0xffffu),
                              a->ctl->lead_frames, dMan0, dSt1,
                              native_audio_sync[0], native_audio_sync[1], native_audio_sync[2]);
        }
    }
}
}  // namespace

extern "C" void iceland_audio_sleep(void) {
    if (!gAudio) return;
    __atomic_store_n(&gAudio->sleepReq, 1u, __ATOMIC_RELEASE);
    if (gAudio->rxLock) IOLockWakeup(gAudio->rxLock, &gAudio->rxCount, false);
}

extern "C" IOBufferMemoryDescriptor *sheng_audio_memory(uint32_t type) {
    if (!gAudio) return nullptr;
    IOBufferMemoryDescriptor *m = nullptr;
    if (type == ShengAudioMemoryControl) m = gAudio->control.get();
    else if (type == ShengAudioMemoryOutput) m = gAudio->outRing.get();
    else if (type == ShengAudioMemoryInput) m = gAudio->inRing.get();
    if (m) m->retain();
    return m;
}

extern "C" int sheng_audio_request(uint32_t selector) {
    if (!gAudio) return -1;
    if (selector == ShengAudioStartOutput) {
        __atomic_fetch_or(&gAudio->want, ShengAudioOutputRunning, __ATOMIC_RELEASE);
        native_audio_stats[14] = native_audio_stats[14] + 1;
        if (gAudio->rxLock) IOLockWakeup(gAudio->rxLock, &gAudio->rxCount, false);
        return 0;
    }
    if (selector == ShengAudioStopOutput) {
        __atomic_fetch_and(&gAudio->want, ~ShengAudioOutputRunning, __ATOMIC_RELEASE);
        native_audio_stats[14] = native_audio_stats[14] + (1 << 16);
        if (gAudio->rxLock) IOLockWakeup(gAudio->rxLock, &gAudio->rxCount, false);
        return 0;
    }
    if (selector == ShengAudioStartInput) {
        __atomic_fetch_or(&gAudio->want, ShengAudioInputRunning, __ATOMIC_RELEASE);
        if (gAudio->rxLock) IOLockWakeup(gAudio->rxLock, &gAudio->rxCount, false);
        return 0;
    }
    if (selector == ShengAudioStopInput) {
        __atomic_fetch_and(&gAudio->want, ~ShengAudioInputRunning, __ATOMIC_RELEASE);
        if (gAudio->rxLock) IOLockWakeup(gAudio->rxLock, &gAudio->rxCount, false);
        return 0;
    }
    return -1;
}

extern "C" void iceland_audio_probe(void) {
    unsigned adspMode = 0, audioMode = 0;
    if (PE_parse_boot_argn("adsp", &adspMode, sizeof adspMode) && adspMode >= 1u) {
        iceland_adsp_start(adspMode);
    }
    if (!PE_parse_boot_argn("audio", &audioMode, sizeof audioMode) || audioMode == 0u) return;
    thread_t th = nullptr;
    if (kernel_thread_start(audioWorker, reinterpret_cast<void *>(static_cast<uintptr_t>(audioMode)), &th) == KERN_SUCCESS)
        thread_deallocate(th);
}
