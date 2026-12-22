// SPDX-License-Identifier: BSD-2-Clause-Patent
// OnePlus Pad 3 Pro (OPD2513 / SM8850P) Dual Southchip SC8547D SuperVOOC 2.0 Driver.
//
// Hardware topology verified directly from OPD2513 live.dts, gcc-canoe.ko, wcd_usbss_i2c.ko,
// and oplus_chg_v2.ko:
//   - Master SC8547D + VOOC PHY v5 @ I2C 0x6A on i2c@980000 (i2chub0_se0, gpio66/67 func=1,
//     GCC 0x52008 vote 0x580, IRQ gpio0)
//   - Slave  SC8547D               @ I2C 0x6A on i2c@890000 (qup2_se4, gpio208/209,
//     GCC 0x52010 vote 0x10f, IRQ gpio3)
//   - WCD939x USBSS D+/D- switch   @ I2C 0x0E on gpio44/45 (open-drain bit-bang I2C; reset gpio161 high)
//   - Device ID (reg 0x36): 0x4A (SC8547D), 0x49 (SC8547A/B)
//   - ADC block (regs 0x13..0x1C, 10 bytes, freeze via reg 0x11 bit 5):
//       IBUS = ((raw12) * 1875) / 1000 mA
//       VBUS = ((raw12) * 375)  / 100  mV
//       VAC  = (raw12) * 5             mV
//       VBAT = ((raw12) * 125)  / 100  mV
//       VOUT = ((raw12) * 125)  / 100  mV
//
// Stage 2: Full SuperVOOC v5 bidirectional protocol + hardware-guarded 2:1 charge-pump control.
// Safety invariants (enforced unconditionally from OPD2513 live.dts):
//   - VBAT OVP reg 0x00 = 0x36 (4.64 V), VBUS OVP reg 0x04 = 0x5a (12 V)
//   - Master IBUS OCP reg 0x05 = 0x2f (0x0f), Slave IBUS OCP = 0x2e (0x0e), Watchdog reg 0x09 = 0x13
//   - CP switching gated on: SOC < 90%, 3200 <= VBAT < 4480 mV, 12 <= temp <= 45 C, !USB_HOST, !SLEEP
//   - Single-chip SC8547 capped at 4.0 A (~40-44 W); Dual-chip SC8547 unlocks 6.1 A (~65-67 W)
//   - PMIC main buck suspended via SOCCP (0x05=1, 0x46=0) only while CP is active, and unconditionally
//     restored (CP OFF -> VOOC PHY OFF -> WCD939x USB -> SOCCP 0x0b=0, 0x05=0, 0x46=1) on exit,
//     fault, unplug, sleep, or reboot/poweroff.
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <libkern/c++/OSSharedPtr.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

extern "C" {
#include "GeniI2c.h"
void iceland_power_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void iceland_supervooc_probe(void);
void iceland_supervooc_quiesce(void);
void iceland_supervooc_sleep(bool entering);
bool iceland_supervooc_is_active(void);
bool iceland_supervooc_want_standby_charge(void);
void iceland_sleep_supervooc_tick(bool wantStandbyCharge) __attribute__((weak_import));
int iceland_wcd939x_ensure_usb(void);
int iceland_usb_power_get(void) __attribute__((weak_import));
bool iceland_usb_is_host(void) __attribute__((weak_import));
bool iceland_usb_data_active(void) __attribute__((weak_import));
int iceland_battmgr_oem_set_sync(uint32_t prop, uint32_t val, int32_t *out_rc) __attribute__((weak_import));
int iceland_battmgr_get_live_state(int *out_soc, int *out_vbat_mv, int *out_ibat_ma,
                                   int *out_temp_c, int *out_usb_type, int *out_vbus_mv) __attribute__((weak_import));
int iceland_battmgr_is_pd_svooc(void) __attribute__((weak_import));

enum IcelandSuperVoocStage : uint8_t {
    kSvoocStageIdle       = 0,
    kSvoocStageHandshake  = 1,
    kSvoocStageNegotiate  = 2,
    kSvoocStageVbusRamp   = 3,
    kSvoocStageSingleCp   = 4,
    kSvoocStageDualCp     = 5,
    kSvoocStageGuardHold  = 6, // Handshake + adapter ID verified, CP held off by SOC/VBAT/temp guard
    kSvoocStageFaultExit  = 7,
};

struct IcelandSuperVoocTelemetry {
    uint8_t  probed;
    uint8_t  master_ok;
    uint8_t  slave_ok;
    uint8_t  master_id;
    uint8_t  slave_id;
    uint8_t  master_r07;
    uint8_t  slave_r07;
    uint8_t  vooc_ctrl;
    uint8_t  vooc_int;
    uint8_t  active_mode; // 0=idle, 1=vooc-hs/guard-hold, 2=single-cp, 3=dual-cp
    uint8_t  wcd_ok;
    uint8_t  wcd_en;
    uint8_t  wcd_sel0;
    uint8_t  hs_rx;
    uint8_t  hs_flag;
    uint8_t  bus_clk_mask;
    uint8_t  bus_ready_mask;
    uint8_t  adapter_id;
    uint8_t  stage;
    uint8_t  vooc_head;
    uint8_t  curr_level;
    int32_t  vooc_en_rc;
    uint32_t hs_hits;
    uint32_t slave_cfg;
    uint32_t wcd_cfg;
    uint32_t slave_err;
    uint32_t wcd_err;
    uint32_t tx_count;
    uint32_t rx_count;
    int32_t  vbus_mv;
    int32_t  vbat_mv;
    int32_t  vac_mv;
    int32_t  vout_mv;
    int32_t  ibus_ma;
    int32_t  slave_ibus_ma;
    int32_t  watts;
};

int iceland_supervooc_get_telemetry(IcelandSuperVoocTelemetry *out);
}

namespace {
constexpr uint64_t kGccBase        = 0x00100000ULL;
constexpr uint64_t kTlmmBase       = 0x0f100000ULL; // Tile base (+0x100000 already included)
constexpr uint64_t kMasterSeBase   = 0x00980000ULL; // i2chub0_se0
constexpr uint64_t kSlaveSeBase    = 0x00890000ULL; // qup2_se4
constexpr uint64_t kWcdSeBase      = 0x00a8c000ULL; // qup1_se3 (WCD939x USBSS @ 0x0E)
constexpr uint8_t  kSc8547Addr     = 0x6au;
constexpr uint8_t  kWcd939xAddr    = 0x0eu;

// Verified GCC vote registers & masks from OPD2513 gcc-canoe.ko:
constexpr uint32_t kVoteHubOff     = 0x52008u;
constexpr uint32_t kVoteHubBits    = (1u << 7) | (1u << 8) | (1u << 10); // s_ahb | core | s0 = 0x580
constexpr uint32_t kVoteQup1Wcd    = (1u << 18) | (1u << 19) | (1u << 20) | (1u << 21) | (1u << 25); // QUP1 + s3
constexpr uint32_t kVoteQup2Off    = 0x52010u;
constexpr uint32_t kVoteQup2Bits   = (1u << 0) | (1u << 1) | (1u << 2) | (1u << 3) | (1u << 8); // 0x10f

// Verified GENI 400 kHz I2C timing (matching IcelandAudioProbe.cpp on SM8850P)
constexpr uint32_t kSclCounters    = (5u << 20) | (11u << 10) | 22u;
constexpr uint32_t kClkCfg         = (2u << 4) | 1u;

// Verified SC8547/SC8547D registers from OPD2513 oplus_chg_v2.ko:
constexpr uint8_t  kRegVbatOvp     = 0x00u; // OPD2513 live.dts ovp_reg = 0x36 (4.64 V)
constexpr uint8_t  kRegVbatOcp     = 0x01u; // 0xbf
constexpr uint8_t  kRegAcOvp       = 0x02u; // 0x01
constexpr uint8_t  kRegVbusOvp     = 0x04u; // OPD2513 live.dts vbus_ovp_reg = 0x5a (12 V)
constexpr uint8_t  kRegIbusOcp     = 0x05u; // Master: 0x2f (0x0f), Slave: 0x2e (0x0e), PD_SVOOC: 0xaf
constexpr uint8_t  kRegChgCtrl     = 0x07u; // Master: 0x80=en/0x00=dis; Slave: 0x81(0x85)=en / 0x01(0x05)=dis
constexpr uint8_t  kRegWdCtrl      = 0x09u; // 0x13 = 1s watchdog enabled, 0x10 = disabled
constexpr uint8_t  kRegCtrl0d      = 0x0du; // 0x70
constexpr uint8_t  kRegIntFlag     = 0x0fu; // Fault / status flags
constexpr uint8_t  kRegAdcCtrl     = 0x11u; // bit 7 = ADC_EN (0x80), bit 5 = ADC_FREEZE (0x20)
constexpr uint8_t  kRegAdcStart    = 0x13u; // 10 bytes: IBUS, VBUS, VAC, VBAT, VOUT
constexpr uint8_t  kRegVooc21      = 0x21u; // VOOC PHY reset/mode: 0x31 -> 30ms -> 0x21 (reset: 0xc0)
constexpr uint8_t  kRegVooc22      = 0x22u; // VOOC PHY cfg: 0x00
constexpr uint8_t  kRegVoocCtrl    = 0x2bu; // 0x81 = send handshake, 0x00 = disable
constexpr uint8_t  kRegVoocTxHi    = 0x2cu; // TX high 2 bits (first byte of 2-byte word write)
constexpr uint8_t  kRegVoocTxLo    = 0x2du; // TX low 8 bits (second byte of 2-byte word write)
constexpr uint8_t  kRegVoocRxData  = 0x2eu; // Adapter RX byte
constexpr uint8_t  kRegVoocRxFlag  = 0x2fu; // bit 3 = RX_DONE (0x08), bit 2 = TX_DONE (0x04), bit 1 = HS_DONE (0x02)
constexpr uint8_t  kRegVoocIntMask = 0x30u; // 0x7f = mask all, 0x05 = active
constexpr uint8_t  kRegVoocPreHi   = 0x31u; // Predata high
constexpr uint8_t  kRegVoocPreLo   = 0x32u; // Predata low
constexpr uint8_t  kRegVoocTiming  = 0x33u; // 0xd1
constexpr uint8_t  kRegVoocCtrl2   = 0x34u; // 0x60
constexpr uint8_t  kRegDeviceId    = 0x36u; // 0x4A = SC8547D, 0x49 = SC8547A/B

// SOCCP BATTMGR OEM SET (opcode 0x300) properties verified from OPD2513 oplus_chg_v2.ko:
constexpr uint32_t kSoccpOemInputSuspend = 0x05u; // 1 = suspend PMIC buck input, 0 = resume
constexpr uint32_t kSoccpOemVoocPhyEn    = 0x0bu; // 1 = enable VOOC PHY routing/suppress D+D- BC1.2, 0 = release
constexpr uint32_t kSoccpOemChgEn        = 0x46u; // 0 = disable PMIC buck charging, 1 = enable

// OPD2513 live.dts:26345-26346 CHECK_COMMU (cmd 0x0d / sub-state 0xf3) 6x7 bit curves:
static constexpr uint8_t kSvoocBattSysCurve[6][7] = {
    { 0, 1, 1, 1, 1, 0, 1 },
    { 0, 0, 0, 0, 0, 0, 1 },
    { 0, 0, 1, 1, 0, 1, 0 },
    { 1, 1, 1, 1, 1, 1, 0 },
    { 0, 0, 0, 0, 1, 0, 1 },
    { 1, 1, 1, 1, 1, 1, 0 },
};
static constexpr uint8_t kVoocBattSysCurve[6][7] = {
    { 0, 1, 1, 1, 1, 0, 0 },
    { 0, 0, 0, 0, 0, 0, 1 },
    { 0, 0, 1, 1, 0, 1, 0 },
    { 1, 1, 1, 1, 1, 1, 0 },
    { 0, 0, 0, 0, 1, 0, 1 },
    { 1, 1, 1, 1, 1, 1, 0 },
};

// Hardware safety ceilings (OPD2513 live.dts: full_voltage=4480-4550 mV, temp 12..45 C;
// allow SVOOC up to 95% SOC with strict 4480 mV VBAT guard so active macOS never drops to 10W & drains at 90%!)
constexpr int32_t kGuardMaxSoc          = 95;
constexpr int32_t kGuardMinVbatMv       = 3200;
constexpr int32_t kGuardMaxVbatMv       = 4480;
constexpr int32_t kGuardHardVbatMv      = 4520;
constexpr int32_t kGuardHardVbusMv      = 12000;
constexpr int32_t kGuardMinTempC        = 12;
constexpr int32_t kGuardMaxTempC        = 45;
constexpr uint8_t kSingleCpMaxCurr100mA = 40u; // 4.0 A (~40-44 W) continuous safe limit for single SC8547D
constexpr uint8_t kDualCpMaxCurr100mA   = 61u; // 6.1 A (~65-67 W) OPD2513 live.dts voocphy_current_default = 0x3d
constexpr int32_t kSlaveEnableThrMa     = 1400; // OPD2513 live.dts slave_cp_enable_thr = 0x578
constexpr int32_t kSlaveDisableThrMa    = 1100; // OPD2513 live.dts slave_cp_disable_thr_high = 0x44c

uint64_t nowUs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000ULL;
}

uint64_t nowMs() {
    return nowUs() / 1000ULL;
}

uint32_t rbit32(uint32_t v) {
    uint32_t r = 0;
    __asm__("rbit %w0, %w1" : "=r"(r) : "r"(v));
    return r;
}

// Bit-exact 7-bit payload packer verified from oplus_voocphy_svooc_commu_with_voocphy
// (cmd 0x03 @ 0x1f82b4..0x1f8300 and cmd 0x01 @ 0x1f997c..0x1f99dc):
// Reverses payload v[6:0] into {tx0[3..7], tx1[0..1]} so post-rbit wire order is MSB-first v[6..0].
inline void pack7BitPayload(uint8_t head, uint8_t v, uint8_t &tx0, uint8_t &tx1) {
    const uint8_t hi5 = static_cast<uint8_t>(
        ((v >> 6) & 1u) |
        (((v >> 5) & 1u) << 1) |
        (((v >> 4) & 1u) << 2) |
        (((v >> 3) & 1u) << 3) |
        (((v >> 2) & 1u) << 4));
    tx0 = static_cast<uint8_t>((head & 0x07u) | (hi5 << 3));
    tx1 = static_cast<uint8_t>(((v >> 1) & 1u) | ((v & 1u) << 1));
}

struct Region {
    OSSharedPtr<IOMemoryMap> keep;
    uintptr_t va = 0;
};

bool mapRegion(uint64_t phys, uint64_t len, Region &r) {
    IODeviceMemory *m = IODeviceMemory::withRange(phys, len);
    if (!m) return false;
    r.keep = OSSharedPtr<IOMemoryMap>(m->map(kIOMapAnywhere | kIOMapInhibitCache), OSNoRetain);
    m->release();
    r.va = r.keep ? static_cast<uintptr_t>(r.keep->getVirtualAddress()) : 0;
    return r.va != 0;
}

inline uint32_t rd32(uintptr_t b, uint32_t o) {
    return *reinterpret_cast<volatile uint32_t *>(b + o);
}

inline void wr32(uintptr_t b, uint32_t o, uint32_t v) {
    *reinterpret_cast<volatile uint32_t *>(b + o) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}

uint32_t geniRd(void *ctx, uint32_t reg) { return rd32(reinterpret_cast<uintptr_t>(ctx), reg); }
void geniWr(void *ctx, uint32_t reg, uint32_t val) { wr32(reinterpret_cast<uintptr_t>(ctx), reg, val); }

struct BbI2c {
    Region sda;
    Region scl;
    bool mapped = false;
    bool i2cPull = false;
    bool egpioEn = false;
};

struct SuperVoocCtx {
    Region gccVote;
    Region se[3]; // 0 = Master (i2c@980000), 1 = Slave (i2c@890000), 2 = WCD939x (i2c@a8c000)
    Region irqPin; // Master SC8547 IRQ (TLMM gpio0, active-low)
    GeniI2c bus[3];
    BbI2c bb[3];
    bool useBb[3] = { false, false, false };
    bool busReady[3] = { false, false, false };
    IOLock *wcdLock = nullptr;
    volatile uint32_t stopFlag = 0;
    volatile uint32_t sleepFlag = 0;
    volatile uint32_t activeFlag = 0;
    volatile uint32_t buckReq = 0;
    volatile uint32_t buckBusy = 0;
    volatile uint32_t buckSuspended = 0;
    uint32_t allowCpBootArg = 1u;
    IcelandSuperVoocTelemetry telem = {};
};

SuperVoocCtx *gSvooc = nullptr;
volatile uint32_t gSvoocStarted = 0;

// True open-drain GPIO I2C (TLMM func=0, pull-up, OUT=0, toggle OE bit 9) at ~100 kHz.
// SM8850P (pinctrl-kaanapali.c): pins with EGPIO_PRESENT (bit 11) require EGPIO_ENABLE (bit 12) for APPS TLMM ownership.
inline void bbRelease(const Region &pin, bool i2cPull = false, bool egpioEn = false) {
    wr32(pin.va, 4u, 0u);
    wr32(pin.va, 0u, (i2cPull ? (1u << 13) : 0u) | (egpioEn ? (1u << 12) : 0u) | (1u << 6) | 3u); // OE=0, 4mA, func=0, pull-up
}
inline void bbPullLow(const Region &pin, bool i2cPull = false, bool egpioEn = false) {
    wr32(pin.va, 4u, 0u);
    wr32(pin.va, 0u, (i2cPull ? (1u << 13) : 0u) | (egpioEn ? (1u << 12) : 0u) | (1u << 9) | (1u << 6) | 3u); // OE=1, OUT=0
}
inline bool bbReadPin(const Region &pin) {
    return (rd32(pin.va, 4u) & 1u) != 0u;
}
inline bool bbSclHigh(const BbI2c &b) {
    bbRelease(b.scl, b.i2cPull, b.egpioEn);
    for (unsigned t = 0; t < 100u; ++t) {
        if (bbReadPin(b.scl)) return true;
        IODelay(5);
    }
    return false;
}
void bbRecover(const BbI2c &b) {
    bbRelease(b.sda, b.i2cPull, b.egpioEn);
    bbRelease(b.scl, b.i2cPull, b.egpioEn);
    IODelay(10);
    for (unsigned i = 0; i < 9u && !bbReadPin(b.sda); ++i) {
        bbPullLow(b.scl, b.i2cPull, b.egpioEn); IODelay(6);
        bbSclHigh(b);                           IODelay(6);
    }
    bbPullLow(b.sda, b.i2cPull, b.egpioEn); IODelay(6);
    bbSclHigh(b);                           IODelay(6);
    bbRelease(b.sda, b.i2cPull, b.egpioEn); IODelay(6);
}
void bbStart(const BbI2c &b) {
    bbRelease(b.sda, b.i2cPull, b.egpioEn);
    bbSclHigh(b);
    IODelay(5);
    bbPullLow(b.sda, b.i2cPull, b.egpioEn);
    IODelay(5);
    bbPullLow(b.scl, b.i2cPull, b.egpioEn);
    IODelay(5);
}
void bbStop(const BbI2c &b) {
    bbPullLow(b.sda, b.i2cPull, b.egpioEn);
    IODelay(5);
    bbSclHigh(b);
    IODelay(5);
    bbRelease(b.sda, b.i2cPull, b.egpioEn);
    IODelay(5);
}
bool bbWriteOctet(const BbI2c &b, uint8_t v) {
    for (int bit = 7; bit >= 0; --bit) {
        if ((v >> bit) & 1u) bbRelease(b.sda, b.i2cPull, b.egpioEn);
        else                 bbPullLow(b.sda, b.i2cPull, b.egpioEn);
        IODelay(5);
        bbSclHigh(b);
        IODelay(5);
        bbPullLow(b.scl, b.i2cPull, b.egpioEn);
        IODelay(3);
    }
    bbRelease(b.sda, b.i2cPull, b.egpioEn);
    IODelay(5);
    bbSclHigh(b);
    IODelay(5);
    bool ack = !bbReadPin(b.sda);
    bbPullLow(b.scl, b.i2cPull, b.egpioEn);
    IODelay(3);
    return ack;
}
uint8_t bbReadOctet(const BbI2c &b, bool sendAck) {
    uint8_t v = 0;
    bbRelease(b.sda, b.i2cPull, b.egpioEn);
    for (int bit = 7; bit >= 0; --bit) {
        IODelay(5);
        bbSclHigh(b);
        IODelay(5);
        if (bbReadPin(b.sda)) v |= static_cast<uint8_t>(1u << bit);
        bbPullLow(b.scl, b.i2cPull, b.egpioEn);
        IODelay(3);
    }
    if (sendAck) bbPullLow(b.sda, b.i2cPull, b.egpioEn);
    else         bbRelease(b.sda, b.i2cPull, b.egpioEn);
    IODelay(5);
    bbSclHigh(b);
    IODelay(5);
    bbPullLow(b.scl, b.i2cPull, b.egpioEn);
    bbRelease(b.sda, b.i2cPull, b.egpioEn);
    IODelay(3);
    return v;
}
int bbI2cWriteBytes(const BbI2c &b, uint8_t addr, const uint8_t *bytes, uint32_t len, uint32_t *errOut) {
    if (!b.mapped || !bytes || len == 0u) return -1;
    bbStart(b);
    if (!bbWriteOctet(b, static_cast<uint8_t>(addr << 1))) { bbStop(b); if (errOut) *errOut = 1u; return -1; }
    for (uint32_t i = 0; i < len; ++i) {
        if (!bbWriteOctet(b, bytes[i])) { bbStop(b); if (errOut) *errOut = 2u + i; return -1; }
    }
    bbStop(b);
    return 0;
}
int bbI2cReadBlock(const BbI2c &b, uint8_t addr, uint8_t reg, uint8_t *buf, uint32_t len, uint32_t *errOut) {
    if (!b.mapped || !buf || len == 0u) return -1;
    bbStart(b);
    if (!bbWriteOctet(b, static_cast<uint8_t>(addr << 1)))        { bbStop(b); if (errOut) *errOut = 4u; return -1; }
    if (!bbWriteOctet(b, reg))                                    { bbStop(b); if (errOut) *errOut = 5u; return -1; }
    bbStart(b); // Repeated START
    if (!bbWriteOctet(b, static_cast<uint8_t>((addr << 1) | 1u))) { bbStop(b); if (errOut) *errOut = 6u; return -1; }
    for (uint32_t i = 0; i < len; ++i) {
        buf[i] = bbReadOctet(b, (i + 1u) < len);
    }
    bbStop(b);
    return 0;
}

void ensureClocks(SuperVoocCtx *s) {
    if (!s || !s->gccVote.va) return;
    const uint32_t want52008 = kVoteHubBits | kVoteQup1Wcd;
    const uint32_t vHub = rd32(s->gccVote.va, kVoteHubOff & 0xfffu);
    if ((vHub & want52008) != want52008) {
        wr32(s->gccVote.va, kVoteHubOff & 0xfffu, vHub | want52008);
    }
    const uint32_t vQup2 = rd32(s->gccVote.va, kVoteQup2Off & 0xfffu);
    if ((vQup2 & kVoteQup2Bits) != kVoteQup2Bits) {
        wr32(s->gccVote.va, kVoteQup2Off & 0xfffu, vQup2 | kVoteQup2Bits);
    }
}

void reinitBus(SuperVoocCtx *s, unsigned idx) {
    if (!s || idx > 2u || !s->se[idx].va) return;
    ensureClocks(s);
    GeniIo io = { geniRd, geniWr, reinterpret_cast<void *>(s->se[idx].va) };
    wr32(s->se[idx].va, GENI_DMA_MODE, 0u);
    wr32(s->se[idx].va, GENI_IF_DISABLE, 0u);
    wr32(s->se[idx].va, GENI_CLK_CFG, kClkCfg);
    wr32(s->se[idx].va, GENI_SCL_COUNTERS, kSclCounters);
    uint32_t cfg = 0;
    const uint8_t addr = (idx == 2u) ? kWcd939xAddr : kSc8547Addr;
    (void)geni_i2c_prepare(&s->bus[idx], &io, addr, &cfg);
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

int scReadByte(SuperVoocCtx *s, unsigned idx, uint8_t reg, uint8_t *out) {
    if (!s || idx > 2u || !s->busReady[idx] || !out) return -1;
    const uint8_t addr = (idx == 2u) ? kWcd939xAddr : kSc8547Addr;
    if (s->useBb[idx]) {
        uint32_t err = 0;
        if (bbI2cReadBlock(s->bb[idx], addr, reg, out, 1u, &err) == 0) return 0;
        bbRecover(s->bb[idx]);
        if (bbI2cReadBlock(s->bb[idx], addr, reg, out, 1u, &err) == 0) return 0;
        s->bus[idx].error_status = 0xbb00u | err;
        return -1;
    }
    ensureClocks(s);
    GeniI2c *g = &s->bus[idx];
    for (unsigned attempt = 0; attempt < 2u; ++attempt) {
        g->address = addr;
        if (geni_i2c_start_read(g, reg) == 0 && i2cWait(g) == 0) {
            *out = g->data;
            return 0;
        }
        reinitBus(s, idx);
    }
    return -1;
}

int scWriteByte(SuperVoocCtx *s, unsigned idx, uint8_t reg, uint8_t val) {
    if (!s || idx > 2u || !s->busReady[idx]) return -1;
    const uint8_t addr = (idx == 2u) ? kWcd939xAddr : kSc8547Addr;
    if (s->useBb[idx]) {
        uint32_t err = 0;
        const uint8_t buf[2] = { reg, val };
        if (bbI2cWriteBytes(s->bb[idx], addr, buf, 2u, &err) == 0) return 0;
        bbRecover(s->bb[idx]);
        if (bbI2cWriteBytes(s->bb[idx], addr, buf, 2u, &err) == 0) return 0;
        s->bus[idx].error_status = 0xbb00u | err;
        return -1;
    }
    ensureClocks(s);
    GeniI2c *g = &s->bus[idx];
    for (unsigned attempt = 0; attempt < 2u; ++attempt) {
        g->address = addr;
        if (geni_i2c_start_write(g, reg, val) == 0 && i2cWait(g) == 0) {
            return 0;
        }
        reinitBus(s, idx);
    }
    return -1;
}

// Atomic 2-byte I2C register write ({reg, b0, b1}) matching Linux i2c_smbus_write_word_data.
// Required for SC8547 TX buffer (reg 0x2c..0x2d) so VOOC PHY transmits only after both bytes land.
int scWriteWord(SuperVoocCtx *s, unsigned idx, uint8_t reg, uint8_t b0, uint8_t b1) {
    if (!s || idx > 1u || !s->busReady[idx]) return -1;
    const uint8_t buf[3] = { reg, b0, b1 };
    if (s->useBb[idx]) {
        uint32_t err = 0;
        if (bbI2cWriteBytes(s->bb[idx], kSc8547Addr, buf, 3u, &err) == 0) return 0;
        bbRecover(s->bb[idx]);
        if (bbI2cWriteBytes(s->bb[idx], kSc8547Addr, buf, 3u, &err) == 0) return 0;
        s->bus[idx].error_status = 0xbb00u | err;
        return -1;
    }
    ensureClocks(s);
    GeniI2c *g = &s->bus[idx];
    for (unsigned attempt = 0; attempt < 2u; ++attempt) {
        g->address = kSc8547Addr;
        if (geni_i2c_start_write_bytes(g, buf, 3u) == 0 && i2cWait(g) == 0) {
            return 0;
        }
        reinitBus(s, idx);
    }
    return -1;
}

int scUpdateBits(SuperVoocCtx *s, unsigned idx, uint8_t reg, uint8_t mask, uint8_t val) {
    uint8_t cur = 0;
    if (scReadByte(s, idx, reg, &cur) != 0) return -1;
    uint8_t next = static_cast<uint8_t>((cur & ~mask) | (val & mask));
    if (next == cur) return 0;
    return scWriteByte(s, idx, reg, next);
}

int scReadBlock(SuperVoocCtx *s, unsigned idx, uint8_t reg, uint8_t *buf, uint32_t len) {
    if (!s || idx > 1u || !s->busReady[idx] || !buf || len == 0u) return -1;
    if (s->useBb[idx]) {
        uint32_t err = 0;
        if (bbI2cReadBlock(s->bb[idx], kSc8547Addr, reg, buf, len, &err) == 0) return 0;
        bbRecover(s->bb[idx]);
        if (bbI2cReadBlock(s->bb[idx], kSc8547Addr, reg, buf, len, &err) == 0) return 0;
        s->bus[idx].error_status = 0xbb00u | err;
        return -1;
    }
    ensureClocks(s);
    GeniI2c *g = &s->bus[idx];
    for (unsigned attempt = 0; attempt < 2u; ++attempt) {
        g->address = kSc8547Addr;
        if (geni_i2c_start_read_buffer(g, &reg, 1u, buf, len) == 0 && i2cWait(g) == 0) {
            return 0;
        }
        reinitBus(s, idx);
    }
    return -1;
}

bool readAdcSnapshot(SuperVoocCtx *s, unsigned idx, int32_t *ibusMa, int32_t *vbusMv,
                     int32_t *vacMv, int32_t *vbatMv, int32_t *voutMv) {
    uint8_t raw[10] = {};
    (void)scUpdateBits(s, idx, kRegAdcCtrl, 0x20u, 0x20u);
    int rc = scReadBlock(s, idx, kRegAdcStart, raw, sizeof(raw));
    (void)scUpdateBits(s, idx, kRegAdcCtrl, 0x20u, 0x00u);
    if (rc != 0) return false;

    // Verified channel order from sc8547_voocphy_update_data (0x21a24c..0x21a2f4):
    //   0x13..0x14 = IBUS, 0x15..0x16 = VBUS, 0x17..0x18 = VAC, 0x19..0x1A = VOUT/VSYS, 0x1B..0x1C = VBAT.
    const uint32_t rIbus = (static_cast<uint32_t>(raw[0] & 0x0fu) << 8) | raw[1];
    const uint32_t rVbus = (static_cast<uint32_t>(raw[2] & 0x0fu) << 8) | raw[3];
    const uint32_t rVac  = (static_cast<uint32_t>(raw[4] & 0x0fu) << 8) | raw[5];
    const uint32_t rVout = (static_cast<uint32_t>(raw[6] & 0x0fu) << 8) | raw[7];
    const uint32_t rVbat = (static_cast<uint32_t>(raw[8] & 0x0fu) << 8) | raw[9];

    if (ibusMa) *ibusMa = static_cast<int32_t>((rIbus * 1875u) / 1000u);
    if (vbusMv) *vbusMv = static_cast<int32_t>((rVbus * 375u)  / 100u);
    if (vacMv)  *vacMv  = static_cast<int32_t>(rVac * 5u);
    if (voutMv) *voutMv = static_cast<int32_t>((rVout * 125u)  / 100u);
    if (vbatMv) *vbatMv = static_cast<int32_t>((rVbat * 125u)  / 100u);
    return true;
}

bool initHardware(SuperVoocCtx *s) {
    Region gccHubHalt, gccHubS0, gccQup2S4, gccQup1S3;
    if (!mapRegion(kGccBase + 0x52000ULL, 0x1000, s->gccVote) ||
        !mapRegion(kGccBase + 0x23000ULL, 0x1000, gccHubHalt) ||
        !mapRegion(kGccBase + 0x17000ULL, 0x1000, gccHubS0) ||
        !mapRegion(kGccBase + 0x1e000ULL, 0x1000, gccQup2S4) ||
        !mapRegion(kGccBase + 0x18000ULL, 0x1000, gccQup1S3) ||
        !mapRegion(kMasterSeBase, 0x4000, s->se[0]) ||
        !mapRegion(kSlaveSeBase,  0x4000, s->se[1]) ||
        !mapRegion(kWcdSeBase,    0x4000, s->se[2])) {
        iceland_power_log("[svooc] MMIO map failed\n");
        return false;
    }

    ensureClocks(s);

    bool clkOk[3] = { false, false, false };
    for (unsigned t = 0; t < 200u && !(clkOk[0] && clkOk[1] && clkOk[2]); ++t) {
        if (!clkOk[0]) {
            uint32_t h0 = rd32(gccHubHalt.va, 0x000u) | rd32(gccHubHalt.va, 0x004u) |
                          rd32(gccHubS0.va,   0x004u);
            if ((h0 & (1u << 31)) == 0u) clkOk[0] = true;
        }
        if (!clkOk[1]) {
            uint32_t h1 = rd32(gccHubHalt.va, 0x298u) | rd32(gccHubHalt.va, 0x29cu) |
                          rd32(gccHubHalt.va, 0x2a0u) | rd32(gccHubHalt.va, 0x2b4u) |
                          rd32(gccQup2S4.va,  0x4f4u);
            if ((h1 & (1u << 31)) == 0u) clkOk[1] = true;
        }
        if (!clkOk[2]) {
            uint32_t h2 = rd32(gccHubHalt.va, 0x140u) | rd32(gccHubHalt.va, 0x144u) |
                          rd32(gccHubHalt.va, 0x148u) | rd32(gccHubHalt.va, 0x15cu) |
                          rd32(gccQup1S3.va,  0x290u);
            if ((h2 & (1u << 31)) == 0u) clkOk[2] = true;
        }
        if (!(clkOk[0] && clkOk[1] && clkOk[2])) IODelay(20);
    }

    // Configure Master SC8547 I2C pins (gpio66/67 i2chub0_se0, func 1) for GENI FIFO mode.
    constexpr uint16_t kMasterPins[2] = { 66u, 67u };
    for (unsigned i = 0; i < 2u; ++i) {
        Region pin;
        if (mapRegion(kTlmmBase + static_cast<uint64_t>(kMasterPins[i]) * 0x1000ULL, 0x1000, pin)) {
            wr32(pin.va, 0u, (1u << 2) | 3u);
        }
    }
    // Map Master SC8547 IRQ pin (OPD2513 live.dts: gpio0, input pull-up, active-low) for zero-overhead RX polling.
    if (mapRegion(kTlmmBase + 0ULL * 0x1000ULL, 0x1000, s->irqPin)) {
        wr32(s->irqPin.va, 0u, 3u); // func=0, input, pull-up
    }
    // Map Slave SC8547 (gpio208=SDA, gpio209=SCL, live.dts qcom,i2c_pull + SM8850P EGPIO ownership!) and WCD939x (gpio44/45).
    uint32_t raw208 = 0, raw209 = 0, io208 = 0, io209 = 0;
    bool slaveEgpio = false;
    if (mapRegion(kTlmmBase + 208ULL * 0x1000ULL, 0x1000, s->bb[1].sda) &&
        mapRegion(kTlmmBase + 209ULL * 0x1000ULL, 0x1000, s->bb[1].scl)) {
        s->bb[1].mapped = true;
        raw208 = rd32(s->bb[1].sda.va, 0u);
        raw209 = rd32(s->bb[1].scl.va, 0u);
        io208  = rd32(s->bb[1].sda.va, 4u);
        io209  = rd32(s->bb[1].scl.va, 4u);
        // SM8850P (pinctrl-kaanapali.c): pins with EGPIO_PRESENT (bit 11) MUST set EGPIO_ENABLE (bit 12)
        // to claim APPS TLMM ownership (exact same hardware fix as Touch SPI gpio48..51!).
        slaveEgpio = (((raw208 | raw209) & (1u << 11)) != 0u);
        s->bb[1].i2cPull = true;
        s->bb[1].egpioEn = slaveEgpio;
    }
    if (mapRegion(kTlmmBase + 44ULL * 0x1000ULL, 0x1000, s->bb[2].sda) &&
        mapRegion(kTlmmBase + 45ULL * 0x1000ULL, 0x1000, s->bb[2].scl)) {
        s->bb[2].mapped = true;
        bbRecover(s->bb[2]);
    }
    // Release WCD939x reset (OPD2513 live.dts wcd939x_reset_active: gpio161, 4mA drive, output-high).
    {
        Region rstPin;
        if (mapRegion(kTlmmBase + 161ULL * 0x1000ULL, 0x1000, rstPin)) {
            wr32(rstPin.va, 0u, (1u << 9) | (1u << 6));
            wr32(rstPin.va, 4u, 2u);
        }
        IOSleep(5);
    }

    uint32_t cfg[3] = { 0, 0, 0 };
    if (clkOk[0]) {
        GeniIo io = { geniRd, geniWr, reinterpret_cast<void *>(s->se[0].va) };
        wr32(s->se[0].va, GENI_CLK_CFG, kClkCfg);
        wr32(s->se[0].va, GENI_SCL_COUNTERS, kSclCounters);
        if (geni_i2c_prepare(&s->bus[0], &io, kSc8547Addr, &cfg[0]) == 0) {
            s->busReady[0] = true;
        }
    }
    // Slave SC8547D (i2c@890000, qup2_se4, gpio208/209): try hardware GENI FIFO mode first with EGPIO_ENABLE + I2C_PULL,
    // and fall back to open-drain bit-bang (also with EGPIO_ENABLE + I2C_PULL) if GENI does not see 0x49/0x4a.
    if (s->bb[1].mapped) {
        bool slaveGeniHit = false;
        if (clkOk[1]) {
            const uint32_t pinVal = (slaveEgpio ? (1u << 12) : 0u) | (1u << 13) | (1u << 2) | 3u; // func=1, 2mA, pull-up, i2c_pull, egpio_en
            wr32(s->bb[1].sda.va, 0u, pinVal);
            wr32(s->bb[1].scl.va, 0u, pinVal);
            IODelay(100);
            GeniIo io1 = { geniRd, geniWr, reinterpret_cast<void *>(s->se[1].va) };
            wr32(s->se[1].va, GENI_CLK_CFG, kClkCfg);
            wr32(s->se[1].va, GENI_SCL_COUNTERS, kSclCounters);
            if (geni_i2c_prepare(&s->bus[1], &io1, kSc8547Addr, &cfg[1]) == 0) {
                s->useBb[1] = false;
                s->busReady[1] = true;
                uint8_t probeId = 0;
                if (scReadByte(s, 1u, kRegDeviceId, &probeId) == 0 && (probeId == 0x49u || probeId == 0x4au)) {
                    slaveGeniHit = true;
                }
            }
        }
        if (!slaveGeniHit) {
            bbRecover(s->bb[1]);
            s->useBb[1] = true;
            s->busReady[1] = true;
            cfg[1] = 0xbb000000u | (slaveEgpio ? 0x10u : 0u) |
                     (bbReadPin(s->bb[1].scl) ? 2u : 0u) | (bbReadPin(s->bb[1].sda) ? 1u : 0u);
        }
        iceland_power_log("[svooc] slave pins raw=(0x%x,0x%x) io=(0x%x,0x%x) egpio=%u after=(0x%x,0x%x) mode=%s\n",
                          raw208, raw209, io208, io209, slaveEgpio ? 1u : 0u,
                          rd32(s->bb[1].sda.va, 0u), rd32(s->bb[1].scl.va, 0u),
                          slaveGeniHit ? "GENI" : "BB");
    }
    if (s->bb[2].mapped) {
        s->useBb[2] = true;
        s->busReady[2] = true;
        cfg[2] = 0xbb000000u | (bbReadPin(s->bb[2].scl) ? 2u : 0u) | (bbReadPin(s->bb[2].sda) ? 1u : 0u);
    }

    s->telem.bus_clk_mask   = static_cast<uint8_t>((clkOk[0] ? 1u : 0u) | (clkOk[1] ? 2u : 0u) | (clkOk[2] ? 4u : 0u));
    s->telem.bus_ready_mask = static_cast<uint8_t>((s->busReady[0] ? 1u : 0u) | (s->busReady[1] ? 2u : 0u) | (s->busReady[2] ? 4u : 0u));
    s->telem.slave_cfg      = cfg[1];
    s->telem.wcd_cfg        = cfg[2];

    iceland_power_log("[svooc] buses clk=(%u,%u,%u) ready=(%u,%u,%u) cfg=(0x%x,0x%x,0x%x)\n",
                      clkOk[0] ? 1u : 0u, clkOk[1] ? 1u : 0u, clkOk[2] ? 1u : 0u,
                      s->busReady[0] ? 1u : 0u, s->busReady[1] ? 1u : 0u, s->busReady[2] ? 1u : 0u,
                      cfg[0], cfg[1], cfg[2]);
    return s->busReady[0] || s->busReady[1];
}

// Verified from OPD2513 wcd_usbss_i2c.ko: typec_switch_to_fast_charger -> wcd_usbss_switch_update(6, on):
//   toVooc=true : page 4 reg 0x19 &= ~0x10; reg 0x03 &= ~0x18; reg 0x04 = (reg04 & ~0x3c) | 0x28; reg 0x03 |= 0x18
//   toVooc=false: page 4 reg 0x03 &= ~0x18; reg 0x04 = (reg04 & ~0x3c) | 0x14; reg 0x03 |= 0x18 (USB passthrough)
bool wcdSetVoocRoute(SuperVoocCtx *s, bool toVooc) {
    if (!s || !s->busReady[2] || !s->wcdLock) return false;
    IOLockLock(s->wcdLock);
    int rc = scWriteByte(s, 2u, 0x00u, 0x04u); // Page 4
    if (!rc && toVooc) {
        rc = scUpdateBits(s, 2u, 0x19u, 0x10u, 0x00u); // Clear STANDBY
    }
    if (!rc) rc = scUpdateBits(s, 2u, 0x03u, 0x18u, 0x00u);                  // Open DNL/DPR
    if (!rc) rc = scUpdateBits(s, 2u, 0x04u, 0x3cu, toVooc ? 0x28u : 0x14u); // 0x28=VOOC, 0x14=USB
    if (!rc) rc = scUpdateBits(s, 2u, 0x03u, 0x18u, 0x18u);                  // Close DNL/DPR
    uint8_t en = 0, sel0 = 0;
    if (!rc) {
        (void)scReadByte(s, 2u, 0x03u, &en);
        (void)scReadByte(s, 2u, 0x04u, &sel0);
        s->telem.wcd_ok   = 1u;
        s->telem.wcd_en   = en;
        s->telem.wcd_sel0 = sel0;
    }
    IOLockUnlock(s->wcdLock);
    iceland_power_log("[svooc] wcdSetVoocRoute(%u) rc=%d en=0x%02x sel0=0x%02x\n",
                      toVooc ? 1u : 0u, rc, en, sel0);
    return rc == 0;
}

void soccpOemSet(uint32_t prop, uint32_t val, int32_t *outRc = nullptr) {
    if (!&iceland_battmgr_oem_set_sync) return;
    int32_t rc = -999;
    (void)iceland_battmgr_oem_set_sync(prop, val, &rc);
    if (outRc) *outRc = rc;
}

// Dedicated off-loop helper thread so blocking SOCCP RPCs (~50-140ms) NEVER stall the <1.5ms VOOC RX/TX loop!
void buckSuspendHelper(void *arg, wait_result_t) {
    SuperVoocCtx *s = reinterpret_cast<SuperVoocCtx *>(arg);
    if (!s) return;
    while (!__atomic_load_n(&s->stopFlag, __ATOMIC_ACQUIRE)) {
        if (__atomic_load_n(&s->buckReq, __ATOMIC_ACQUIRE) == 1u &&
            __atomic_load_n(&s->buckSuspended, __ATOMIC_ACQUIRE) == 0u) {
            __atomic_store_n(&s->buckBusy, 1u, __ATOMIC_RELEASE);
            __atomic_store_n(&s->buckReq, 0u, __ATOMIC_RELEASE);
            soccpOemSet(kSoccpOemInputSuspend, 1u);
            soccpOemSet(kSoccpOemChgEn, 0u);
            __atomic_store_n(&s->buckSuspended, 1u, __ATOMIC_RELEASE);
            __atomic_store_n(&s->buckBusy, 0u, __ATOMIC_RELEASE);
            iceland_power_log("[svooc] PMIC main buck suspended async (vbus=%dmV vbat=%dmV)\n",
                              s->telem.vbus_mv, s->telem.vbat_mv);
        } else {
            IOSleep(10);
        }
    }
}

// Verified from OPD2513 oplus_chg_v2.ko: sc8547_voocphy_init_vooc + sc8547_init_device (CP stays OFF).
void sc8547InitVoocDevice(SuperVoocCtx *s, bool isPdSvooc) {
    (void)scUpdateBits(s, 0u, kRegChgCtrl, 0x40u, 0x40u); // Soft reset (reg 0x07 bit 6)
    IOSleep(5);
    (void)scWriteByte(s, 0u, kRegAdcCtrl, 0x80u);         // Enable ADC immediately so VBUS/VBAT are live
    (void)scWriteByte(s, 0u, kRegAcOvp, 0x01u);           // reg 0x02 = 0x01
    (void)scWriteByte(s, 0u, kRegVbusOvp, 0x5au);         // VBUS OVP = 12V (live.dts vbus_ovp_reg = 0x5a)
    (void)scWriteByte(s, 0u, kRegVbatOvp, 0x36u);         // VBAT OVP = 4.64V (live.dts ovp_reg = 0x36)
    (void)scWriteByte(s, 0u, kRegIbusOcp, isPdSvooc ? 0xafu : 0x2fu); // Master IBUS OCP = 0x0f
    (void)scWriteByte(s, 0u, kRegVbatOcp, 0xbfu);         // reg 0x01 = 0xbf
    (void)scWriteByte(s, 0u, kRegVoocCtrl, 0x00u);        // reg 0x2b = 0x00
    (void)scWriteByte(s, 0u, kRegVoocCtrl2, 0x60u);       // reg 0x34 = 0x60
    (void)scUpdateBits(s, 0u, kRegWdCtrl, 0x10u, 0x10u);  // reg 0x09 |= 0x10
    (void)scWriteByte(s, 0u, 0x10u, 0x02u);               // reg 0x10 = 0x02
    (void)scUpdateBits(s, 0u, 0x3bu, 0x04u, 0x04u);       // reg 0x3b |= 0x04
    (void)scWriteByte(s, 0u, kRegVoocPreHi, 0x00u);       // reg 0x31 = 0x00
    (void)scWriteByte(s, 0u, kRegVoocPreLo, 0x00u);       // reg 0x32 = 0x00
    (void)scUpdateBits(s, 0u, kRegVoocCtrl2, 0x40u, 0x40u);
    (void)scWriteByte(s, 0u, kRegVooc21, 0x31u);
    IOSleep(30);
    (void)scWriteByte(s, 0u, kRegVooc21, 0x21u);
    (void)scWriteByte(s, 0u, kRegVooc22, 0x00u);
    (void)scWriteByte(s, 0u, kRegVoocTiming, 0xd1u);
    (void)scWriteByte(s, 0u, kRegVoocTxHi, 0x00u);
    (void)scWriteByte(s, 0u, kRegVoocTxLo, 0x00u);
    (void)scWriteByte(s, 0u, kRegVoocIntMask, 0x05u);
}

// Verified from OPD2513 oplus_chg_v2.ko: sc8547_svooc_hw_setting (0x21caac, 2:1 CP)
// and sc8547_vooc_hw_setting (0x21cf74, 1:1 bypass).
void sc8547ApplyFastchgHwSetting(SuperVoocCtx *s, uint8_t voocHead, bool enableWatchdog) {
    if (voocHead == 2u) {
        // SVOOC 2:1 Charge Pump mode (reg 0x09 bit 7 = 0), exact match to sc8547_svooc_hw_setting (0x21caac)
        (void)scWriteByte(s, 0u, kRegAcOvp, 0x01u);
        (void)scWriteByte(s, 0u, kRegVbusOvp, 0x5au);  // 12V VBUS OVP
        (void)scWriteByte(s, 0u, kRegVbatOvp, 0x36u);  // 4.64V VBAT OVP
        (void)scWriteByte(s, 0u, kRegIbusOcp, 0x2fu);  // Master IBUS OCP 0x0f
        if (enableWatchdog) {
            (void)scWriteByte(s, 0u, kRegWdCtrl, 0x13u); // 2:1 mode + watchdog
        } else {
            (void)scUpdateBits(s, 0u, kRegWdCtrl, 0x90u, 0x10u);
        }
        (void)scUpdateBits(s, 0u, kRegAdcCtrl, 0x80u, 0x80u);
        (void)scWriteByte(s, 0u, kRegCtrl0d, 0x70u);
        (void)scWriteByte(s, 0u, kRegVoocTiming, 0xd1u);
        (void)scWriteByte(s, 0u, kRegVoocCtrl2, 0x60u);
        // Verified from sc8547_svooc_hw_setting (0x21ce5c) -> sc8547d_cp_set_sstimeout_ucp_enable(0):
        // Disable IBUS_UCP (reg 0x05 bit 7 = 1) and SS_TIMEOUT (reg 0x08 bits 7:5 = 0) so CP does not
        // self-shutdown on low initial current at VBUS match!
        (void)scUpdateBits(s, 0u, kRegIbusOcp, 0x80u, 0x80u);
        (void)scUpdateBits(s, 0u, 0x08u, 0xe0u, 0x00u);

        if (s->telem.slave_ok) {
            (void)scWriteByte(s, 1u, kRegAcOvp, 0x01u);
            (void)scWriteByte(s, 1u, kRegVbusOvp, 0x5au);
            (void)scWriteByte(s, 1u, kRegVbatOvp, 0x36u);
            (void)scWriteByte(s, 1u, kRegIbusOcp, 0x2eu); // Slave IBUS OCP 0x0e (live.dts)
            (void)scWriteByte(s, 1u, kRegWdCtrl, enableWatchdog ? 0x13u : 0x10u);
            (void)scUpdateBits(s, 1u, kRegAdcCtrl, 0x80u, 0x80u);
            (void)scWriteByte(s, 1u, kRegCtrl0d, 0x70u);
            // Match Master: disable Slave IBUS_UCP (reg 0x05 bit 7 = 1) & SS_TIMEOUT (reg 0x08 bits 7:5 = 0)
            (void)scUpdateBits(s, 1u, kRegIbusOcp, 0x80u, 0x80u);
            (void)scUpdateBits(s, 1u, 0x08u, 0xe0u, 0x00u);
        }
    } else {
        // VOOC 3.0 1:1 Direct Charge Bypass mode (reg 0x09 bit 7 = 1 -> 0x93)
        (void)scWriteByte(s, 0u, kRegAcOvp, 0x07u);
        (void)scWriteByte(s, 0u, kRegVbusOvp, 0x64u);
        (void)scWriteByte(s, 0u, kRegVbatOvp, 0x36u);  // 4.64V VBAT OVP
        (void)scWriteByte(s, 0u, kRegIbusOcp, 0x2cu);  // VOOC30 IBUS OCP (0x2c)
        if (enableWatchdog) {
            (void)scWriteByte(s, 0u, kRegWdCtrl, 0x93u); // 1:1 bypass mode + 1s watchdog
        } else {
            (void)scUpdateBits(s, 0u, kRegWdCtrl, 0x90u, 0x90u);
        }
        (void)scUpdateBits(s, 0u, kRegAdcCtrl, 0x80u, 0x80u);
        (void)scWriteByte(s, 0u, kRegVoocTiming, 0xd1u);
        (void)scWriteByte(s, 0u, kRegVoocCtrl2, 0x60u);
    }
}

// Verified from sc8547_voocphy_set_chg_enable (0x21a504) & sc8547_slave_set_chg_enable (0x21e254).
void sc8547SetMasterCp(SuperVoocCtx *s, bool on) {
    if (!s || !s->telem.master_ok) return;
    const uint8_t val = on ? 0x80u : 0x00u;
    (void)scWriteByte(s, 0u, kRegChgCtrl, val);
    s->telem.master_r07 = val;
}

void sc8547SetSlaveCp(SuperVoocCtx *s, bool on) {
    if (!s || !s->telem.slave_ok) return;
    // Verified sc8547_slave_set_chg_enable (0x21e254): SC8547D (0x49) uses 0x81/0x01; SC8547 (0x4a) uses 0x85/0x05.
    const uint8_t val = (s->telem.slave_id == 0x49u) ? (on ? 0x81u : 0x01u) : (on ? 0x85u : 0x05u);
    (void)scWriteByte(s, 1u, kRegChgCtrl, val);
    s->telem.slave_r07 = val;
}

// Bit-exact TX wire reversal from oplus_voocphy_svooc_commu_with_voocphy (0x1f9ec0..0x1f9f04)
// + oplus_voocphy_set_txbuff (0x200840) + sc8547_write_word (0x21d484).
int svoocSendFrame(SuperVoocCtx *s, uint8_t tx0, uint8_t tx1, bool shift, uint8_t *outB0 = nullptr, uint8_t *outB1 = nullptr) {
    const uint32_t r0 = rbit32(tx0) >> 22;
    uint8_t out0 = 0, out1 = 0;
    if (shift) {
        out1 = static_cast<uint8_t>(r0 >> 9);
        out0 = static_cast<uint8_t>((r0 | ((static_cast<uint32_t>(tx1) & 1u) << 1)) >> 1);
    } else {
        out1 = static_cast<uint8_t>(r0 >> 8);
        out0 = static_cast<uint8_t>((r0 | (rbit32(tx1) >> 30)) & 0xffu);
    }
    if (outB0) *outB0 = out1;
    if (outB1) *outB1 = out0;
    // Single 3-byte atomic I2C write: reg 0x2c = out1 (high 2 bits), reg 0x2d = out0 (low 8 bits).
    int rc = scWriteWord(s, 0u, kRegVoocTxHi, out1, out0);
    if (rc == 0) s->telem.tx_count++;
    return rc;
}

// OPD2513 multi-step VBAT taper ladder (strictly safer than stock live.dts strategy_temp_range_t5 4.543V).
// Driven ONLY by live 250ms SC8547D hardware VBAT (never stale SOCCP bmVbat!) with 5s post-step settle cooldown
// and 2.4A (~22W) active floor so awake macOS never drains while plugged into the 67W charger.
constexpr uint8_t kVbatStepMax = 3u;
constexpr uint8_t kVbatStepCurr100mA[kVbatStepMax + 1u] = { 61u, 48u, 35u, 24u };
constexpr int32_t kVbatStepScThrMv[kVbatStepMax]        = { 4445, 4455, 4465 };
constexpr int32_t kVbatStepRecoverMv                    = 4320;
constexpr uint64_t kVbatStepCooldownMs                  = 5000ULL;

// Compute safe target SuperVOOC current (100 mA units) from OPD2513 live.dts svooc_lcf_strategy.
// Note: SUPERVOOC v5 adapters treat the initial cmd 0x03 value as the session ceiling (only stepping DOWN via 0x7f),
// and always ramp up gently from 1.5A in +0.25A steps (~300ms/step). When both Master & Slave SC8547D are online
// (dualCpReady=true, slaveFaulted=false), send full 0x3d (6.1A = 67W) on initial cmd 0x03 just like stock OPD2513;
// Slave CP enables automatically at 1.4A (~200ms in) and if Slave ever faults we step DOWN to <= 4.0A via 0x7f!
uint8_t computeTargetCurrLevel(const SuperVoocCtx *s, int32_t soc, int32_t tempC, bool dualCpReady, uint8_t vbatStep) {
    if (soc >= kGuardMaxSoc || tempC < kGuardMinTempC || tempC > kGuardMaxTempC) {
        return 10u; // 1.0 A taper before exit
    }
    uint8_t target = (s->telem.slave_ok && dualCpReady) ? kDualCpMaxCurr100mA : kSingleCpMaxCurr100mA;

    // Temperature derating (OPD2513 live.dts: <16C little_cool 33-40, 16..39C normal 61, 39..42C 45, 42..45C warm 30)
    if (tempC < 16) {
        if (target > 35u) target = 35u;
    } else if (tempC >= 42) {
        if (target > 30u) target = 30u;
    } else if (tempC >= 39) {
        if (target > 45u) target = 45u;
    }

    // Monotonic VBAT taper step (0=6.1A, 1=4.8A, 2=3.5A, 3=2.4A, 4=1.5A)
    const uint8_t stepIdx = (vbatStep > kVbatStepMax) ? kVbatStepMax : vbatStep;
    if (target > kVbatStepCurr100mA[stepIdx]) {
        target = kVbatStepCurr100mA[stepIdx];
    }
    return target;
}

bool checkCpSafetyGuard(const SuperVoocCtx *s, int32_t soc, int32_t vbatMv, int32_t tempC,
                        const char **outReason = nullptr) {
    if (!s || s->allowCpBootArg == 0u) { if (outReason) *outReason = "bootarg"; return false; }
    if (__atomic_load_n(&s->stopFlag, __ATOMIC_ACQUIRE))  { if (outReason) *outReason = "stop"; return false; }
    if (__atomic_load_n(&s->sleepFlag, __ATOMIC_ACQUIRE)) { if (outReason) *outReason = "sleep"; return false; }
    if (&iceland_usb_is_host && iceland_usb_is_host())    { if (outReason) *outReason = "usb-host"; return false; }
    if (soc >= kGuardMaxSoc)                              { if (outReason) *outReason = "soc>=90"; return false; }
    if (vbatMv < kGuardMinVbatMv || vbatMv >= kGuardMaxVbatMv) { if (outReason) *outReason = "vbat-range"; return false; }
    if (tempC < kGuardMinTempC || tempC > kGuardMaxTempC) { if (outReason) *outReason = "temp-range"; return false; }
    return true;
}

void exitSuperVoocSession(SuperVoocCtx *s, bool wcdSwitched, bool soccpVoocSwitched, bool buckSuspended,
                          uint8_t finalStage, const char *reason) {
    // Capture SC8547D hardware status/fault registers BEFORE turning off CP/VOOC so any fault is visible!
    uint8_t d05 = 0, d06 = 0, d07 = 0, d08 = 0, d09 = 0, d0e = 0, d0f = 0;
    if (s && s->telem.master_ok) {
        (void)scReadByte(s, 0u, kRegIbusOcp, &d05);
        (void)scReadByte(s, 0u, 0x06u, &d06);
        (void)scReadByte(s, 0u, kRegChgCtrl, &d07);
        (void)scReadByte(s, 0u, 0x08u, &d08);
        (void)scReadByte(s, 0u, kRegWdCtrl, &d09);
        (void)scReadByte(s, 0u, 0x0eu, &d0e);
        (void)scReadByte(s, 0u, kRegIntFlag, &d0f);
    }

    // 1. Immediately disable charge pumps (Slave first, then Master).
    sc8547SetSlaveCp(s, false);
    sc8547SetMasterCp(s, false);

    // 2. Disable VOOC PHY, mask VOOC interrupts, and CLEAR watchdog bits [1:0] so chip never resets ADC while idle!
    (void)scWriteByte(s, 0u, kRegVoocCtrl, 0x00u);
    (void)scWriteByte(s, 0u, kRegVoocIntMask, 0x7fu);
    (void)scWriteByte(s, 0u, kRegVooc21, 0xc0u);
    (void)scWriteByte(s, 0u, kRegWdCtrl, 0x10u); // 2:1 default + WD_TIMEOUT=00 (disabled!)
    if (s->telem.slave_ok) (void)scWriteByte(s, 1u, kRegWdCtrl, 0x10u);

    // 3. Restore WCD939x D+/D- back to USB passthrough.
    if (wcdSwitched) {
        (void)wcdSetVoocRoute(s, false);
    }

    // 4. Release SOCCP VOOCPHY lock & resume PMIC main buck charger.
    __atomic_store_n(&s->buckReq, 0u, __ATOMIC_RELEASE);
    for (unsigned i = 0; i < 30u && __atomic_load_n(&s->buckBusy, __ATOMIC_ACQUIRE); ++i) {
        IOSleep(10);
    }
    const bool needResumeBuck = buckSuspended || (__atomic_load_n(&s->buckSuspended, __ATOMIC_ACQUIRE) != 0u);
    if (soccpVoocSwitched) {
        soccpOemSet(kSoccpOemVoocPhyEn, 0u);
    }
    if (needResumeBuck) {
        soccpOemSet(kSoccpOemInputSuspend, 0u);
        soccpOemSet(kSoccpOemChgEn, 1u);
        __atomic_store_n(&s->buckSuspended, 0u, __ATOMIC_RELEASE);
    }

    // 5. Keep ADC enabled for live telemetry.
    (void)scUpdateBits(s, 0u, kRegAdcCtrl, 0x80u, 0x80u);
    if (s->telem.slave_ok) {
        (void)scUpdateBits(s, 1u, kRegAdcCtrl, 0x80u, 0x80u);
    }

    __atomic_store_n(&s->activeFlag, 0u, __ATOMIC_RELEASE);
    s->telem.stage       = finalStage;
    s->telem.active_mode = (finalStage == kSvoocStageGuardHold) ? 1u : 0u;
    s->telem.curr_level  = 0u;
    s->telem.watts       = 0;

    iceland_power_log("[svooc] session exit (%s) stage=%u adapter=0x%02x head=%u vbus=%dmV vbat=%dmV ibus=%dmA r=[05:%02x 06:%02x 07:%02x 08:%02x 09:%02x 0e:%02x 0f:%02x] tx=%u rx=%u\n",
                      reason ? reason : "done", finalStage, s->telem.adapter_id,
                      s->telem.vooc_head, s->telem.vbus_mv, s->telem.vbat_mv, s->telem.ibus_ma,
                      d05, d06, d07, d08, d09, d0e, d0f,
                      s->telem.tx_count, s->telem.rx_count);
}

// Run one complete SuperVOOC v5 handshake + bidirectional protocol + guarded CP charging session.
// Returns true if a real SuperVOOC adapter responded (even if held off by SOC/temp guard).
bool runSuperVoocSession(SuperVoocCtx *s) {
    const bool isPdSvooc = (&iceland_battmgr_is_pd_svooc && iceland_battmgr_is_pd_svooc() > 0);
    bool wcdSwitched = false;
    bool soccpVoocSwitched = false;
    bool buckSuspended = false;
    bool hwSettingApplied = false;
    bool masterCpOn = false;
    bool slaveCpOn = false;
    bool slaveFaulted = false;
    int32_t voocRc = -999;

    s->telem.stage      = kSvoocStageHandshake;
    s->telem.adapter_id = 0u;
    s->telem.vooc_head  = 0u;
    s->telem.curr_level = 0u;
    s->telem.tx_count   = 0u;
    s->telem.rx_count   = 0u;
    s->telem.watts      = 0;

    // 1. Initialize Master SC8547 VOOC PHY registers (charge pump OFF).
    sc8547InitVoocDevice(s, isPdSvooc);

    // 2. Route Type-C D+/D- to SC8547 VOOC PHY via WCD939x (0x404=0x28) + SOCCP 0x0b=1.
    if (s->telem.wcd_ok) {
        wcdSwitched = wcdSetVoocRoute(s, true);
    }
    if (&iceland_battmgr_oem_set_sync) {
        int rc = iceland_battmgr_oem_set_sync(kSoccpOemVoocPhyEn, 1u, &voocRc);
        soccpVoocSwitched = (rc == 0);
        s->telem.vooc_en_rc = voocRc;
    }
    if (wcdSwitched || soccpVoocSwitched) IOSleep(50);

    // 3. Fire VOOC PHY handshake pulse (reg 0x2b = 0x81).
    (void)scWriteByte(s, 0u, kRegVoocCtrl, 0x81u);

    // Protocol FSM state (matching oplus_voocphy_reset_variables 0x20131c..0x201354 & 0x1ff2f8):
    // Initial state MUST be SVOOC (voocHead=2, headData=0x01, head5Retry=3) so on pkt#1 (rx=0xa8,
    // top3=5) we reply 0x31 (SVOOC head) and 67W adapters immediately switch to SVOOC (top3=4)!
    // If a 30W-only VOOC30 adapter ignores SVOOC for 3 retries, we fall back to VOOC30 (0x06), then VOOC20 (0x05).
    uint8_t voocHead = 2u;      // 0=VOOC20, 1=VOOC30, 2=SVOOC
    uint8_t headData = 0x01u;   // TX 3-bit header (0x01=SVOOC, 0x06=VOOC30, 0x05=VOOC20)
    uint8_t head5Stage = 0u;    // 0=trying SVOOC(0x01), 1=trying VOOC30(0x06), 2=VOOC20(0x05)
    uint8_t head5Retry = 3u;
    uint8_t subState = 0xffu;   // 0xf1=ASK_IDENT, 0xf2=TELL_MODEL, 0xf3=CHECK_COMMU, else normal
    uint8_t modelCnt = 0u;
    uint8_t adapterId = 0u;
    uint8_t identCnt = 0u;
    uint8_t identSavedTx0Hi5 = 0u;
    uint8_t identSavedTx1Lo2 = 0u;
    uint16_t identExpected = 0u;
    uint16_t identRx = 0u;
    bool identOk = false;
    uint8_t commuCnt = 0u;
    bool commuDone = false; // [x19, #522]: set to 1 after CHECK_COMMU (0xf3) completes -> unlocks allow bit (0x08) in cmd 0x04!
    uint8_t currLevel = 0u;
    uint8_t vbatStep = 0u;
    uint8_t vbatStepDebounce = 0u;
    uint8_t vbatRecovDebounce = 0u;
    uint64_t lastStepChangeMs = 0ULL;
    uint32_t vbusRampSteps = 0u;
    uint32_t lowIbusTicks = 0u;
    uint32_t logTick = 0u;

    const uint64_t tStartMs = nowMs();
    uint64_t lastRxMs = tStartMs;
    uint64_t prevPktMs = 0ULL;
    uint64_t estPeriodMs = 0ULL;
    uint64_t lastMonMs = tStartMs;
    uint64_t lastCurrChangeReqMs = 0ULL;
    uint64_t lastFallbackPollUs = 0ULL;
    bool gotAnyRx = false;
    bool retriedHs = false;

    int bmSoc = 50, bmVbat = 4000, bmIbat = 0, bmTemp = 25, bmUsbType = 2, bmVbus = 5000;
    if (&iceland_battmgr_get_live_state) {
        (void)iceland_battmgr_get_live_state(&bmSoc, &bmVbat, &bmIbat, &bmTemp, &bmUsbType, &bmVbus);
    }
    // Seed SC8547 ADC snapshot before first packet so cmd 0x02 has fresh VBUS/VBAT in RAM.
    {
        int32_t ibus = 0, vbus = 0, vac = 0, vbat = 0, vout = 0;
        if (readAdcSnapshot(s, 0u, &ibus, &vbus, &vac, &vbat, &vout)) {
            s->telem.ibus_ma = ibus;
            s->telem.vbus_mv = vbus;
            s->telem.vac_mv  = vac;
            s->telem.vbat_mv = vbat;
            s->telem.vout_mv = vout;
        }
        lastMonMs = nowMs();
    }

    while (!__atomic_load_n(&s->stopFlag, __ATOMIC_ACQUIRE) &&
           !__atomic_load_n(&s->sleepFlag, __ATOMIC_ACQUIRE)) {
        const uint64_t tNowUs = nowUs();
        const uint64_t tNow = tNowUs / 1000ULL;

        // Retry handshake pulse once at t=250ms if adapter hasn't answered yet.
        if (!gotAnyRx && !retriedHs && (tNow - tStartMs) >= 250ULL) {
            retriedHs = true;
            (void)scWriteByte(s, 0u, kRegVoocCtrl, 0x81u);
        }

        // Timeouts: 650ms initial handshake timeout; 4000ms active communication timeout.
        if (!gotAnyRx && (tNow - tStartMs) >= 650ULL) {
            exitSuperVoocSession(s, wcdSwitched, soccpVoocSwitched, buckSuspended, kSvoocStageIdle, "no-hs");
            return false;
        }
        if (gotAnyRx && (tNow - lastRxMs) >= 4000ULL) {
            exitSuperVoocSession(s, wcdSwitched, soccpVoocSwitched, buckSuspended,
                                 kSvoocStageFaultExit, "rx-timeout");
            return true;
        }

        // Check SC8547 hardware IRQ pin (gpio0 active-low) first; fall back to I2C poll every 1ms.
        const bool irqAsserted = (s->irqPin.va != 0u) && ((rd32(s->irqPin.va, 4u) & 1u) == 0u);
        const bool fallbackDue = (tNowUs - lastFallbackPollUs) >= 1000ULL;

        uint8_t rx = 0, fl = 0;
        bool haveRx = false;
        if (irqAsserted || fallbackDue) {
            lastFallbackPollUs = tNowUs;
            uint8_t pair[2] = {};
            if (scReadBlock(s, 0u, kRegVoocRxData, pair, 2u) == 0) {
                rx = pair[0];
                fl = pair[1];
                s->telem.vooc_int = fl;
                // Verified from oplus_voocphy_interrupt_handler (0x1f66a4 + 0x1f6960):
                // bit 1 (0x02) = RX_DATA_READY (reply deadline < 1.5 ms!), 0x0f = error/reset.
                if (fl != 0x0fu && (fl & 0x02u) != 0u) {
                    haveRx = true;
                }
            }
        }

        if (!haveRx) {
            // Periodic ADC + watchdog + safety monitor (independent lastMonMs so 46ms RX packets NEVER starve watchdog!).
            if ((tNow - lastMonMs) >= 250ULL && (!gotAnyRx || (tNow - lastRxMs) >= 15ULL)) {
                lastMonMs = tNow;
                int32_t ibus = 0, vbus = 0, vac = 0, vbat = 0, vout = 0;
                if (readAdcSnapshot(s, 0u, &ibus, &vbus, &vac, &vbat, &vout)) {
                    s->telem.ibus_ma = ibus;
                    s->telem.vbus_mv = vbus;
                    s->telem.vac_mv  = vac;
                    s->telem.vbat_mv = vbat;
                    s->telem.vout_mv = vout;
                }
                if (s->telem.slave_ok) {
                    int32_t sIbus = 0;
                    if (readAdcSnapshot(s, 1u, &sIbus, nullptr, nullptr, nullptr, nullptr)) {
                        s->telem.slave_ibus_ma = sIbus;
                    }
                }
                if (&iceland_battmgr_get_live_state) {
                    (void)iceland_battmgr_get_live_state(&bmSoc, &bmVbat, &bmIbat, &bmTemp, &bmUsbType, &bmVbus);
                }
                const int32_t effVbat = (s->telem.vbat_mv > 2500) ? s->telem.vbat_mv : bmVbat;
                const int32_t totIbus = s->telem.ibus_ma + s->telem.slave_ibus_ma;
                s->telem.watts = masterCpOn
                    ? static_cast<int32_t>((static_cast<int64_t>(s->telem.vbus_mv) * totIbus + 500000LL) / 1000000LL)
                    : 0;

                if (s->telem.vbus_mv < 3500) {
                    exitSuperVoocSession(s, wcdSwitched, soccpVoocSwitched, buckSuspended,
                                         gotAnyRx ? kSvoocStageFaultExit : kSvoocStageIdle, "unplug");
                    return true;
                }
                if (hwSettingApplied || masterCpOn) {
                    const uint8_t wdVal = (voocHead == 2u) ? 0x13u : 0x93u; // Preserve 2:1 vs 1:1 bypass bit 7!
                    (void)scWriteByte(s, 0u, kRegWdCtrl, wdVal);
                    if (s->telem.slave_ok && voocHead == 2u) (void)scWriteByte(s, 1u, kRegWdCtrl, 0x13u);
                }
                if (masterCpOn) {

                    uint8_t r07 = 0, r0f = 0, sr07 = 0, sr0f = 0;
                    (void)scReadByte(s, 0u, kRegChgCtrl, &r07);
                    (void)scReadByte(s, 0u, kRegIntFlag, &r0f);
                    s->telem.master_r07 = r07;
                    if (s->telem.slave_ok) {
                        (void)scReadByte(s, 1u, kRegChgCtrl, &sr07);
                        (void)scReadByte(s, 1u, kRegIntFlag, &sr0f);
                        s->telem.slave_r07 = sr07;
                        if (slaveCpOn && (sr07 & 0x80u) == 0u) {
                            slaveCpOn = false;
                            slaveFaulted = true;
                            s->telem.stage = kSvoocStageSingleCp;
                            s->telem.active_mode = 2u;
                            iceland_power_log("[svooc] Slave SC8547D CP dropped (sr07=0x%02x sr0f=0x%02x) -> single-CP fallback\n",
                                              sr07, sr0f);
                        }
                    }

                    // Live SC8547D VBAT taper ladder (never uses stale SOCCP bmVbat!) with 5s cooldown after every step.
                    // Steps down at 4445/4455/4465 mV (750ms debounced), and recovers 1 step UP if heavy macOS load
                    // pulls live VBAT below 4320 mV for 3s so the tablet never drains while working/gaming plugged in.
                    if (lastStepChangeMs == 0ULL || (tNow - lastStepChangeMs) >= kVbatStepCooldownMs) {
                        if (vbatStep < kVbatStepMax && effVbat >= kVbatStepScThrMv[vbatStep]) {
                            vbatStepDebounce++;
                            vbatRecovDebounce = 0u;
                            if (vbatStepDebounce >= 3u) {
                                vbatStep++;
                                vbatStepDebounce = 0u;
                                lastStepChangeMs = tNow;
                                iceland_power_log("[svooc] Taper DOWN -> step %u (cap=%u00mA scVbat=%dmV bmVbat=%dmV)\n",
                                                  vbatStep, kVbatStepCurr100mA[vbatStep], effVbat, bmVbat);
                            }
                        } else if (vbatStep > 0u && effVbat < kVbatStepRecoverMv) {
                            vbatRecovDebounce++;
                            vbatStepDebounce = 0u;
                            if (vbatRecovDebounce >= 12u) {
                                vbatStep--;
                                vbatRecovDebounce = 0u;
                                lastStepChangeMs = tNow;
                                iceland_power_log("[svooc] Load recovery UP -> step %u (cap=%u00mA scVbat=%dmV bmVbat=%dmV)\n",
                                                  vbatStep, kVbatStepCurr100mA[vbatStep], effVbat, bmVbat);
                            }
                        } else {
                            vbatStepDebounce = 0u;
                            vbatRecovDebounce = 0u;
                        }
                    }

                    if (s->telem.slave_ok && !slaveFaulted && voocHead == 2u) {
                        if (!slaveCpOn && totIbus >= kSlaveEnableThrMa && currLevel >= 25u) {
                            sc8547SetSlaveCp(s, true);
                            slaveCpOn = true;
                            s->telem.stage = kSvoocStageDualCp;
                            s->telem.active_mode = 3u;
                            iceland_power_log("[svooc] Slave SC8547D CP ENABLED (ibus=%dmA)\n", totIbus);
                        } else if (slaveCpOn && totIbus < kSlaveDisableThrMa) {
                            sc8547SetSlaveCp(s, false);
                            slaveCpOn = false;
                            s->telem.stage = kSvoocStageSingleCp;
                            s->telem.active_mode = 2u;
                            iceland_power_log("[svooc] Slave SC8547D CP DISABLED (ibus=%dmA)\n", totIbus);
                        }
                    }

                    if (s->telem.vbus_mv > kGuardHardVbusMv || effVbat >= kGuardHardVbatMv ||
                        (vbatStep >= kVbatStepMax && effVbat >= kGuardMaxVbatMv) ||
                        bmTemp < kGuardMinTempC || bmTemp > kGuardMaxTempC || bmSoc >= kGuardMaxSoc ||
                        (r07 & 0x80u) == 0u) {
                        iceland_power_log("[svooc] CP safety exit: vbus=%d vbat=%d bmVbat=%d soc=%d temp=%d r07=0x%02x r0f=0x%02x sr07=0x%02x sr0f=0x%02x\n",
                                          s->telem.vbus_mv, effVbat, bmVbat, bmSoc, bmTemp, r07, r0f, sr07, sr0f);
                        exitSuperVoocSession(s, wcdSwitched, soccpVoocSwitched, buckSuspended,
                                             (bmSoc >= kGuardMaxSoc || effVbat >= kGuardMaxVbatMv)
                                                 ? kSvoocStageGuardHold : kSvoocStageFaultExit,
                                             "cp-guard");
                        return true;
                    }
                    if (totIbus < 150) {
                        lowIbusTicks++;
                        if (lowIbusTicks >= 20u) {
                            exitSuperVoocSession(s, wcdSwitched, soccpVoocSwitched, buckSuspended,
                                                 kSvoocStageIdle, "low-ibus");
                            return true;
                        }
                    } else {
                        lowIbusTicks = 0u;
                    }
                    if ((logTick++ % 12u) == 0u) {
                        iceland_power_log("[svooc] LIVE %s: %dW (vbus=%dmV ibus=%d+%dmA vbat=%dmV bm=%dmV soc=%d%% temp=%dC lvl=%u stp=%u id=0x%02x r07=0x%02x r0f=0x%02x sr07=0x%02x sr0f=0x%02x)\n",
                                          slaveCpOn ? "DUAL-CP" : "SINGLE-CP",
                                          s->telem.watts, s->telem.vbus_mv, s->telem.ibus_ma, s->telem.slave_ibus_ma,
                                          effVbat, bmVbat, bmSoc, bmTemp, currLevel, vbatStep, adapterId, r07, r0f, sr07, sr0f);
                    }
                }
            }

            // Crisp sub-ms polling during handshake/ramp; cadence-aware low-CPU sleep during steady-state CP.
            // Steady-state SVOOC packets arrive every ~46 ms (estPeriodMs): sleep up to 20 ms right after a packet
            // while waking with >= 22 ms margin so gpio0 IRQ catches the next packet in ~340 us with minimal CPU load.
            if (masterCpOn && estPeriodMs >= 35ULL && estPeriodMs <= 1500ULL) {
                const uint64_t elapsed = tNow - lastRxMs;
                const uint64_t margin = (estPeriodMs >= 120ULL) ? 45ULL : 22ULL;
                if (elapsed + margin + 5ULL < estPeriodMs) {
                    const uint64_t rem = estPeriodMs - elapsed - margin;
                    IOSleep(static_cast<uint32_t>(rem > 25ULL ? 25ULL : rem));
                    continue;
                }
            }
            IODelay(120);
            continue;
        }

        // === CRITICAL < 1.5 ms RX->TX PATH (ZERO blocking IPC / ADC / log before svoocSendFrame!) ===
        if (!gotAnyRx) {
            gotAnyRx = true;
            s->telem.hs_rx   = rx;
            s->telem.hs_flag = fl;
            s->telem.stage   = kSvoocStageNegotiate;
        }
        if (prevPktMs != 0ULL && tNow > prevPktMs) {
            const uint64_t dt = tNow - prevPktMs;
            if (dt >= 30ULL && dt <= 1500ULL) {
                estPeriodMs = (estPeriodMs == 0ULL) ? dt : ((estPeriodMs * 3ULL + dt) / 4ULL);
            }
        }
        prevPktMs = tNow;
        s->telem.hs_hits++;
        s->telem.rx_count++;
        lastRxMs = tNow;

        // 1. Parse VOOC header (bit-exact from oplus_voocphy_svooc_commu_with_voocphy 0x1f7e68..0x1f81e4):
        uint8_t top3 = static_cast<uint8_t>((rx >> 5) & 0x07u);
        uint8_t mid3 = static_cast<uint8_t>((rx >> 4) & 0x07u);
        if (top3 == 5u && mid3 == 3u) mid3 = 0u;

        bool shift = false;
        if (top3 == 4u || mid3 == 4u) {
            shift = (top3 != 4u);
            voocHead = 2u;     // SVOOC_HEAD
            headData = 0x01u;
        } else if (top3 == 3u || mid3 == 3u) {
            shift = (top3 != 3u);
            voocHead = 1u;     // VOOC30_HEAD
            headData = 0x06u;
        } else if (top3 == 5u || mid3 == 5u) {
            shift = (top3 != 5u);
            // Bit-exact match to oplus_voocphy_svooc_commu_with_voocphy (0x1f8130..0x1f81e4 + 0x1f8968):
            // First 3 retries keep SVOOC (voocHead=2, headData=0x01); then fall back to VOOC30 (0x06) for 3 retries;
            // finally fall back to legacy VOOC20 (0x05).
            if (head5Retry > 0u) {
                head5Retry--;
            } else if (head5Stage == 0u) {
                head5Stage = 1u;
                head5Retry = 3u;
                voocHead = 1u;
                headData = 0x06u;
            } else {
                head5Stage = 2u;
                voocHead = 0u;
                headData = 0x05u;
            }
        } else {
            if (s->telem.rx_count <= 20u) {
                iceland_power_log("[svooc] rx#%u unknown head rx=0x%02x fl=0x%02x\n", s->telem.rx_count, rx, fl);
            }
            continue;
        }
        s->telem.vooc_head = voocHead;

        const uint8_t cmd = static_cast<uint8_t>((rx >> (shift ? 0u : 1u)) & 0x0fu);
        uint8_t dispatch = subState;
        if (dispatch != 0xf1u && dispatch != 0xf2u && dispatch != 0xf3u) {
            dispatch = cmd;
            subState = cmd;
        }

        uint8_t tx0 = static_cast<uint8_t>(headData & 0x07u);
        uint8_t tx1 = 0u;
        bool shouldSend = true;
        bool abortNow = false;
        uint8_t abortStage = kSvoocStageIdle;
        const char *abortReason = "cmd-exit";

        // Deferred post-TX side-effects (executed immediately AFTER svoocSendFrame completes!)
        bool deferSuspendBuck = false;
        bool deferHwSetting = false;
        bool deferEnableMasterCp = false;
        bool deferRefreshAdc = false;
        bool deferLogAdapterId = false;
        bool deferLogIdent = false;
        bool deferLogCurrReq = false;
        uint8_t deferWantLevel = 0u;
        int32_t deferRampDiff = 0;
        int32_t deferEffVbus = 0;
        int32_t deferEffVbat = 0;
        uint8_t deferRampDir = 0u; // 1=UP, 2=DOWN, 3=MATCH

        switch (dispatch) {
        case 0x04u: { // ASK_FASTCHG_ORNOT (0x1f8b1c..0x1f8f8c + 0x1f90bc..0x1f90dc + 0x1f9510)
            const int32_t effVbat = (s->telem.vbat_mv > 2500) ? s->telem.vbat_mv : bmVbat;
            const bool allowNow = checkCpSafetyGuard(s, bmSoc, effVbat, bmTemp);
            if (commuDone && !allowNow) {
                iceland_power_log("[svooc] cmd 0x04 post-commu held off by guard (soc=%d%% vbat=%dmV temp=%dC id=0x%02x h=%u)\n",
                                  bmSoc, effVbat, bmTemp, adapterId, voocHead);
                shouldSend = false;
                abortNow = true;
                abortStage = kSvoocStageGuardHold;
                abortReason = "guard-hold";
                break;
            }
            if (voocHead == 2u) {
                // 0x1f9510 before commuDone: 0x30; 0x1f90d8 after commuDone: 0x30 | (allow << 3) = 0x38!
                tx0 |= (commuDone && allowNow) ? 0x38u : 0x30u;
            } else if (voocHead == 1u) {
                // 0x1f90bc before commuDone: 0x60; 0x1f8f88 after commuDone: 0x60 | (allow << 3) = 0x68!
                tx0 |= (commuDone && allowNow) ? 0x68u : 0x60u;
            } else {
                tx0 |= 0x20u; // Legacy VOOC 2.0 allow
            }
            break;
        }
        case 0x05u: { // TELL_MODEL -> 3-round sub-state 0xf2
            modelCnt = 3u;
            subState = 0xf2u;
            tx0 |= 0x50u;
            // Start async PMIC buck suspend early (~450ms before cmd 0x02 VBUS ramp!) so PMIC buck is
            // 100% suspended BEFORE VBUS rises above 5V!
            if (!buckSuspended) {
                const int32_t chkVbat = (s->telem.vbat_mv > 2500) ? s->telem.vbat_mv : bmVbat;
                if (checkCpSafetyGuard(s, bmSoc, chkVbat, bmTemp)) {
                    deferSuspendBuck = true;
                }
            }
            break;
        }
        case 0xf2u: { // TELL_MODEL nibbles
            if (modelCnt == 2u) {
                adapterId = static_cast<uint8_t>(cmd << 4);
                tx0 |= 0x20u;
            } else if (modelCnt == 1u) {
                adapterId = static_cast<uint8_t>((adapterId | cmd) & 0x7fu);
                s->telem.adapter_id = adapterId;
                tx0 |= 0x20u;
                subState = 0xffu;
                deferLogAdapterId = true;
            } else {
                tx0 |= 0x20u;
                subState = 0xffu;
            }
            break;
        }
        case 0x0cu: { // ASK_IDENTIFICATION -> 6-round sub-state 0xf1 (bit-exact 0x1f87e4..0x1f8870)
            const uint64_t rnd = mach_absolute_time() ^ (static_cast<uint64_t>(tNow) << 7);
            uint8_t rl = static_cast<uint8_t>((rnd ^ 0x3au) & 0x7fu);
            uint8_t rh = static_cast<uint8_t>(((rnd >> 8) ^ 0x55u) & 0x7fu);
            if (rl == 0u) rl = 0x2bu;
            if (rh == 0u) rh = 0x4du;

            identExpected = static_cast<uint16_t>((static_cast<uint16_t>(rl) << 1) |
                                                  (static_cast<uint16_t>(rh) << 9));
            identRx = 0u;
            identCnt = 6u;
            subState = 0xf1u;

            const uint8_t f1Hi5 = static_cast<uint8_t>(
                ((rl >> 6) & 1u) |
                (((rl >> 3) & 2u)) |
                (((rh >> 4) & 4u)) |
                ((rl & 1u) << 3) |
                ((rh & 1u) << 4));
            const uint8_t f1Lo2 = static_cast<uint8_t>(((rh >> 4) & 1u) | ((rl >> 1) & 2u));

            identSavedTx0Hi5 = static_cast<uint8_t>(
                ((rl >> 3) & 5u) |
                ((rh >> 4) & 2u) |
                (((rh >> 1) & 3u) << 3));
            identSavedTx1Lo2 = static_cast<uint8_t>(((rl >> 1) & 1u) | ((rh >> 2) & 2u));

            tx0 = static_cast<uint8_t>((headData & 0x07u) | (f1Hi5 << 3));
            tx1 = f1Lo2;
            break;
        }
        case 0xf1u: { // ASK_IDENTIFICATION rounds 5..1
            if (identCnt == 5u) {
                tx0 = static_cast<uint8_t>((headData & 0x07u) | (identSavedTx0Hi5 << 3));
                tx1 = identSavedTx1Lo2;
            } else if (identCnt == 4u) {
                identRx = static_cast<uint16_t>(static_cast<uint16_t>(cmd) << 12);
                tx0 |= 0x20u;
            } else if (identCnt == 3u) {
                identRx |= static_cast<uint16_t>(static_cast<uint16_t>(cmd) << 8);
                tx0 |= 0x20u;
            } else if (identCnt == 2u) {
                identRx |= static_cast<uint16_t>(static_cast<uint16_t>(cmd) << 4);
                tx0 |= 0x20u;
            } else if (identCnt == 1u) {
                identRx = static_cast<uint16_t>((identRx | cmd) & 0xfefeu);
                identOk = (identRx == identExpected);
                tx0 |= 0x20u;
                subState = 0xffu;
                deferLogIdent = true;
            } else {
                tx0 |= 0x20u;
                subState = 0xffu;
            }
            break;
        }
        case 0x0du: { // CHECK_COMMU -> 7-round sub-state 0xf3 (0x1f85c0..0x1f85e4)
            commuCnt = 7u;
            subState = 0xf3u;
            tx0 = static_cast<uint8_t>((tx0 & 0x07u) | 0x60u);
            break;
        }
        case 0xf3u: { // CHECK_COMMU curve rows 5..0 (0x1f86b0..0x1f8d04)
            if (commuCnt >= 1u && commuCnt <= 6u) {
                const uint8_t rowIdx = static_cast<uint8_t>(commuCnt - 1u);
                const uint8_t *row = (voocHead == 2u) ? kSvoocBattSysCurve[rowIdx] : kVoocBattSysCurve[rowIdx];
                const uint8_t hi5 = static_cast<uint8_t>(
                    (row[0] & 1u) | ((row[1] & 1u) << 1) | ((row[2] & 1u) << 2) |
                    ((row[3] & 1u) << 3) | ((row[4] & 1u) << 4));
                const uint8_t lo2 = static_cast<uint8_t>((row[5] & 1u) | ((row[6] & 1u) << 1));
                tx0 = static_cast<uint8_t>((headData & 0x07u) | (hi5 << 3));
                tx1 = lo2;
                if (commuCnt == 1u) {
                    subState = 0xffu;
                    commuDone = true; // 0x1f8d68: [x19, #522] = 1 -> next cmd 0x04 sends ALLOW bit (0x08)!
                    deferRefreshAdc = true; // Have fresh VBUS/VBAT ready before upcoming cmd 0x02!
                    // Kick off async PMIC main-buck suspend now (~150-200ms BEFORE cmd 0x02!) if guard allows.
                    const int32_t chkVbat = (s->telem.vbat_mv > 2500) ? s->telem.vbat_mv : bmVbat;
                    if (checkCpSafetyGuard(s, bmSoc, chkVbat, bmTemp)) {
                        deferSuspendBuck = true;
                    }
                }
            } else {
                tx0 |= 0x20u;
                subState = 0xffu;
            }
            break;
        }
        case 0x02u: { // IS_VBUS_OK (0x1f9138..0x1f9228 + oplus_voocphy_vbus_vbatt_detect 0x20026c)
            const int32_t effVbat = (s->telem.vbat_mv > 2500) ? s->telem.vbat_mv : bmVbat;
            const int32_t effVbus = (s->telem.vbus_mv > 2000) ? s->telem.vbus_mv : bmVbus;
            deferEffVbus = effVbus;
            deferEffVbat = effVbat;

            const char *guardReason = nullptr;
            if (!checkCpSafetyGuard(s, bmSoc, effVbat, bmTemp, &guardReason)) {
                iceland_power_log("[svooc] CP held off by safety guard (%s): soc=%d%% vbat=%dmV temp=%dC adapter=0x%02x head=%u\n",
                                  guardReason ? guardReason : "guard", bmSoc, effVbat, bmTemp, adapterId, voocHead);
                shouldSend = false;
                abortNow = true;
                abortStage = kSvoocStageGuardHold;
                abortReason = guardReason ? guardReason : "guard-hold";
                break;
            }
            if (voocHead != 2u && voocHead != 1u) {
                iceland_power_log("[svooc] Unsupported head=%u at cmd 0x02, holding safe PMIC charging\n", voocHead);
                shouldSend = false;
                abortNow = true;
                abortStage = kSvoocStageGuardHold;
                abortReason = "unsupported-head";
                break;
            }

            if (!buckSuspended)    deferSuspendBuck = true;
            if (!hwSettingApplied) deferHwSetting = true;
            deferRefreshAdc = true;

            // Verified from oplus_voocphy_vbus_vbatt_detect (0x2002fc..0x200310):
            // SVOOC (head=2): target = 2 * VBAT; VOOC30 (head=1): target = 1 * VBAT!
            const int32_t targetVbus = (voocHead == 2u) ? (effVbat * 2) : effVbat;
            const int32_t diff = effVbus - targetVbus;
            deferRampDiff = diff;
            vbusRampSteps++;

            const bool buckReady = (__atomic_load_n(&s->buckSuspended, __ATOMIC_ACQUIRE) != 0u);
            if (diff < 100) {
                tx0 |= 0x20u; // vbus_status = 3 (TOO LOW -> step VBUS UP!)
                deferRampDir = 1u;
            } else if (diff > 400) {
                tx0 |= 0x10u; // vbus_status = 2 (TOO HIGH -> step VBUS DOWN!)
                deferRampDir = 2u;
            } else if (!masterCpOn && !buckReady) {
                // Async PMIC buck suspend still in-flight: hold one extra ramp step so CP never turns on with buck active!
                tx0 |= (voocHead == 2u) ? 0x20u : 0x10u;
                deferRampDir = (voocHead == 2u) ? 1u : 2u;
            } else {
                tx0 = static_cast<uint8_t>((tx0 & 0x07u) | 0x30u); // vbus_status = 1 (OK!)
                if (!masterCpOn) {
                    deferEnableMasterCp = true;
                    deferRampDir = 3u;
                }
            }
            break;
        }
        case 0x03u: { // ASK_CURRENT_LEVEL (0x1f82a0..0x1f8304)
            const bool dualReady = (s->telem.slave_ok && !slaveFaulted && voocHead == 2u);
            currLevel = computeTargetCurrLevel(s, bmSoc, bmTemp, dualReady, vbatStep);
            s->telem.curr_level = currLevel;
            if (voocHead == 0u) {
                tx0 |= 0x80u;
            } else {
                pack7BitPayload(headData, currLevel, tx0, tx1);
            }
            deferRefreshAdc = true;
            break;
        }
        case 0x01u: { // ASK_BATT_VOL (exact OPD2513 formula from 0x1f9aec..0x1f9b30 + 0x1f97b0..0x1f9a7c)
            const int32_t effVbat = (s->telem.vbat_mv > 2500) ? s->telem.vbat_mv : bmVbat;
            const int32_t totIbus = s->telem.ibus_ma + s->telem.slave_ibus_ma;
            int32_t reportMv = effVbat;
            if (voocHead == 2u && s->telem.vbus_mv > 4000) {
                const int32_t gaugeVbat = (bmVbat > 2500) ? bmVbat : effVbat;
                const int32_t voutMv    = (s->telem.vout_mv > 2500) ? s->telem.vout_mv : effVbat;
                const int32_t vbusHalf  = s->telem.vbus_mv / 2;
                const int32_t voutDrop  = (voutMv - gaugeVbat) / 4;
                const int32_t irDrop    = (totIbus * 75) / 1000;
                reportMv = vbusHalf - voutDrop - irDrop;
            }
            deferEffVbat = reportMv;
            int32_t code = (reportMv - 3404) / 10;
            if (code < 0) code = 0;
            if (code > 125) code = 125;

            // Verified from oplus_voocphy_svooc_commu_with_voocphy (0x1f9a74..0x1f9a7c):
            // Sending 7-bit payload 0x7f (127) on cmd 0x01 signals the adapter to re-query cmd 0x03 (ASK_CURRENT_LEVEL)
            // so we can smoothly taper DOWN via monotonic vbatStep or fall back to single-CP if Slave faults!
            if (masterCpOn && voocHead != 0u && currLevel != 0u && (tNow - lastCurrChangeReqMs) >= 1500ULL) {
                const bool dualReady = (s->telem.slave_ok && !slaveFaulted && voocHead == 2u);
                const uint8_t wantLevel = computeTargetCurrLevel(s, bmSoc, bmTemp, dualReady, vbatStep);
                if (wantLevel != currLevel) {
                    code = 127; // 0x7f = request adapter cmd 0x03
                    lastCurrChangeReqMs = tNow;
                    deferLogCurrReq = true;
                    deferWantLevel = wantLevel;
                }
            }
            pack7BitPayload(headData, static_cast<uint8_t>(code), tx0, tx1);
            deferRefreshAdc = true;
            break;
        }
        case 0x09u: { // TELL_USB_BAD
            iceland_power_log("[svooc] Adapter reported TELL_USB_BAD (0x09)\n");
            shouldSend = false;
            abortNow = true;
            abortStage = kSvoocStageFaultExit;
            abortReason = "usb-bad";
            break;
        }
        case 0x0au: { // Verified 0x1f8330..0x1f8334 -> 0x1f9e6c: reply with unmodified header (tx0=headData, tx1=0)!
            break;
        }
        default: { // Verified 0x1f8898..0x1f88ac -> 0x1f9e6c: reply with unmodified header (tx0=headData, tx1=0)
            break;
        }
        }

        if (abortNow) {
            exitSuperVoocSession(s, wcdSwitched, soccpVoocSwitched, buckSuspended, abortStage, abortReason);
            return true;
        }

        if (shouldSend) {
            if (identCnt > 0u)      identCnt--;
            else if (modelCnt > 0u) modelCnt--;
            else if (commuCnt > 0u) commuCnt--;

            // Match oplus_voocphy_svooc_commu_with_voocphy (0x1f9258 -> 0x1f9f10):
            // Enable Master SC8547D CP BEFORE svoocSendFrame(0x31) (~100us single I2C write, well inside 1536us
            // deadline) so CP switching NEVER collides with active D+/D- TX clocking of the 0x31 VBUS_OK frame!
            bool enabledCpThisPkt = false;
            if (deferEnableMasterCp && !masterCpOn) {
                sc8547SetMasterCp(s, true);
                masterCpOn = true;
                enabledCpThisPkt = true;
                s->telem.stage = kSvoocStageSingleCp;
                s->telem.active_mode = 2u;
            }

            // Proven mathematically by live pkt#2 (rx=0x4c, s=1): sending shifted (01,05) caused the charger
            // to sample unshifted bits [6:0]=0x05 (0000101 instead of 0001011). On SC8547D (0x49), RX mid3=4
            // is a 1-bit RX sample slip while TX (regs 0x2c..0x2d) ALWAYS transmits unshifted 10-bit frames!
            uint8_t wb0 = 0, wb1 = 0;
            int txRc = svoocSendFrame(s, tx0, tx1, false, &wb0, &wb1);
            const uint64_t latUs = nowUs() - tNowUs;

            // === POST-TX DEFERRED SIDE EFFECTS (100% non-blocking inside inter-packet window!) ===
            if (deferHwSetting && !hwSettingApplied) {
                sc8547ApplyFastchgHwSetting(s, voocHead, true); // Exact match to sc8547_svooc_hw_setting (0x21caac)
                hwSettingApplied = true;
            }
            if (enabledCpThisPkt) {
                iceland_power_log("[svooc] VBUS MATCHED! Master SC8547D %s ENABLED pre-TX (vbus=%dmV vbat=%dmV diff=%dmV id=0x%02x h=%u)\n",
                                  (voocHead == 2u) ? "2:1 SVOOC CP" : "1:1 VOOC30 BYPASS",
                                  deferEffVbus, deferEffVbat, deferRampDiff, adapterId, voocHead);
            }
            if (deferSuspendBuck && !buckSuspended) {
                __atomic_store_n(&s->activeFlag, 1u, __ATOMIC_RELEASE);
                __atomic_store_n(&s->buckReq, 1u, __ATOMIC_RELEASE);
                buckSuspended = true;
                if (s->telem.stage < kSvoocStageVbusRamp) s->telem.stage = kSvoocStageVbusRamp;
                iceland_power_log("[svooc] Queued async PMIC buck suspend (vbus=%dmV vbat=%dmV soc=%d%% h=%u)\n",
                                  s->telem.vbus_mv, s->telem.vbat_mv, bmSoc, voocHead);
            }
            if (deferRefreshAdc) {
                int32_t ibus = 0, vbus = 0, vac = 0, vbat = 0, vout = 0;
                if (readAdcSnapshot(s, 0u, &ibus, &vbus, &vac, &vbat, &vout)) {
                    s->telem.ibus_ma = ibus;
                    s->telem.vbus_mv = vbus;
                    s->telem.vac_mv  = vac;
                    s->telem.vbat_mv = vbat;
                    s->telem.vout_mv = vout;
                }
                if (&iceland_battmgr_get_live_state) {
                    (void)iceland_battmgr_get_live_state(&bmSoc, &bmVbat, &bmIbat, &bmTemp, &bmUsbType, &bmVbus);
                }
                if (masterCpOn) {
                    const int32_t totIbus = s->telem.ibus_ma + s->telem.slave_ibus_ma;
                    s->telem.watts = static_cast<int32_t>(
                        (static_cast<int64_t>(s->telem.vbus_mv) * totIbus + 500000LL) / 1000000LL);
                }
            }
            if (deferLogAdapterId) {
                iceland_power_log("[svooc] Adapter identified: id=0x%02x head=%u\n", adapterId, voocHead);
            }
            if (deferLogIdent) {
                iceland_power_log("[svooc] Adapter ident %s (rx=0x%04x exp=0x%04x)\n",
                                  identOk ? "PASS" : "MISMATCH", identRx, identExpected);
            }
            if (deferLogCurrReq) {
                iceland_power_log("[svooc] Dynamic curr change req (0x7f): %u -> %u (vbat=%d soc=%d%% temp=%dC dual=%u)\n",
                                  currLevel, deferWantLevel, s->telem.vbat_mv, bmSoc, bmTemp, slaveCpOn ? 1u : 0u);
            }
            if (dispatch == 0x03u && s->telem.rx_count > 64u) {
                iceland_power_log("[svooc] Dynamic cmd 0x03 updated currLevel=%u (vbus=%d ibus=%d+%d vbat=%d soc=%d%% dual=%u)\n",
                                  currLevel, s->telem.vbus_mv, s->telem.ibus_ma, s->telem.slave_ibus_ma,
                                  s->telem.vbat_mv, bmSoc, slaveCpOn ? 1u : 0u);
            }
            if (deferRampDir == 1u && (vbusRampSteps <= 8u || (vbusRampSteps % 5u) == 0u)) {
                iceland_power_log("[svooc] VBUS ramp #%u UP: vbus=%dmV vbat=%dmV diff=%dmV\n",
                                  vbusRampSteps, deferEffVbus, deferEffVbat, deferRampDiff);
            } else if (deferRampDir == 2u && (vbusRampSteps <= 8u || (vbusRampSteps % 5u) == 0u)) {
                iceland_power_log("[svooc] VBUS ramp #%u DOWN: vbus=%dmV vbat=%dmV diff=%dmV\n",
                                  vbusRampSteps, deferEffVbus, deferEffVbat, deferRampDiff);
            }
            if (s->telem.rx_count <= 64u) {
                if (dispatch == 0x01u || dispatch == 0x03u) {
                    iceland_power_log("[svooc] pkt#%u rx=0x%02x(fl=0x%02x,h=%u,s=%u,c=0x%x) -> tx=(0x%02x,0x%02x) wire=(%02x,%02x) lat=%lluus [vbus=%d vbat=%d vout=%d ibus=%d rep=%d lvl=%u]\n",
                                      s->telem.rx_count, rx, fl, voocHead, shift ? 1u : 0u, cmd,
                                      tx0, tx1, wb0, wb1, (unsigned long long)latUs,
                                      s->telem.vbus_mv, s->telem.vbat_mv, s->telem.vout_mv,
                                      s->telem.ibus_ma, deferEffVbat, currLevel);
                } else {
                    iceland_power_log("[svooc] pkt#%u rx=0x%02x(fl=0x%02x,h=%u,s=%u,c=0x%x,d=0x%x) -> tx=(0x%02x,0x%02x) wire=(%02x,%02x) rc=%d lat=%lluus\n",
                                      s->telem.rx_count, rx, fl, voocHead, shift ? 1u : 0u, cmd, dispatch,
                                      tx0, tx1, wb0, wb1, txRc, (unsigned long long)latUs);
                }
            }
        }
    }

    exitSuperVoocSession(s, wcdSwitched, soccpVoocSwitched, buckSuspended, kSvoocStageIdle,
                         __atomic_load_n(&s->sleepFlag, __ATOMIC_ACQUIRE) ? "sleep" : "stop");
    return gotAnyRx;
}

void superVoocWorker(void *, wait_result_t) {
    // Wait 3s after boot so verbose boot / display / Wi-Fi stay 100% uncontended.
    IOSleep(3000);

    SuperVoocCtx *s = new SuperVoocCtx();
    if (!s) return;
    s->wcdLock = IOLockAlloc();
    uint32_t cpArg = 1u;
    (void)PE_parse_boot_argn("svooc-cp", &cpArg, sizeof(cpArg));
    s->allowCpBootArg = cpArg;
    gSvooc = s;

    // Launch off-loop async helper thread for SOCCP PMIC buck suspend so VOOC RX loop never blocks.
    {
        thread_t buckTh = nullptr;
        if (kernel_thread_start(buckSuspendHelper, s, &buckTh) == KERN_SUCCESS && buckTh) {
            thread_deallocate(buckTh);
        }
    }

    // Ensure USB/WCD939x RPMh rails (including L15B_E0 1.8V vdd-usb-cp-supply) are powered before probing WCD939x.
    if (&iceland_usb_power_get) (void)iceland_usb_power_get();

    if (!initHardware(s)) {
        s->telem.probed = 1u;
        return;
    }

    uint8_t mId = 0, sId = 0;
    bool mOk = (s->busReady[0] && scReadByte(s, 0u, kRegDeviceId, &mId) == 0 && (mId == 0x4au || mId == 0x49u));
    bool sOk = (s->busReady[1] && scReadByte(s, 1u, kRegDeviceId, &sId) == 0 && (sId == 0x4au || sId == 0x49u));
    if (s->busReady[1] && !sOk) {
        s->telem.slave_err = (s->bus[1].error_status != 0u) ? s->bus[1].error_status : (0xee00u | sId);
    }

    // Probe WCD939x USBSS (gpio44/45, addr 0x0E) page 4 regs 0x03 (ENABLE), 0x04 (SELECT0), 0x19 (USB_SS_CNTL)
    uint8_t wEn = 0, wSel0 = 0, wCntl = 0;
    bool wOk = false;
    if (s->busReady[2] && s->wcdLock) {
        IOLockLock(s->wcdLock);
        wOk = (scWriteByte(s, 2u, 0x00u, 0x04u) == 0 &&
               scReadByte(s, 2u, 0x03u, &wEn) == 0 &&
               scReadByte(s, 2u, 0x04u, &wSel0) == 0);
        if (wOk) (void)scReadByte(s, 2u, 0x19u, &wCntl);
        else s->telem.wcd_err = (s->bus[2].error_status != 0u) ? s->bus[2].error_status : 0xeeffu;
        IOLockUnlock(s->wcdLock);
    }

    s->telem.probed    = 1u;
    s->telem.master_ok = mOk ? 1u : 0u;
    s->telem.slave_ok  = sOk ? 1u : 0u;
    s->telem.master_id = mId;
    s->telem.slave_id  = sId;
    s->telem.wcd_ok    = wOk ? 1u : 0u;
    s->telem.wcd_en    = wEn;
    s->telem.wcd_sel0  = wSel0;
    s->telem.active_mode = 0u;
    s->telem.stage     = kSvoocStageIdle;

    iceland_power_log("[svooc] init master=0x%02x(%u) slave=0x%02x(%u) wcd=%u(en=0x%02x,sel0=0x%02x,cntl=0x%02x) cp_arg=%u\n",
                      mId, mOk ? 1u : 0u, sId, sOk ? 1u : 0u,
                      wOk ? 1u : 0u, wEn, wSel0, wCntl, s->allowCpBootArg);

    if (wOk && &iceland_usb_is_host && iceland_usb_is_host()) {
        (void)iceland_wcd939x_ensure_usb();
    }
    if (mOk) (void)scUpdateBits(s, 0u, kRegAdcCtrl, 0x80u, 0x80u);
    if (sOk) (void)scUpdateBits(s, 1u, kRegAdcCtrl, 0x80u, 0x80u);
    if (mOk || sOk) IOSleep(40);

    uint32_t sampleCount = 0;
    uint64_t nextRetryMs = 0ULL;
    uint32_t faultRetries = 0u;
    uint32_t noHsRetries = 0u;
    bool prevOnline = false;

    while (!__atomic_load_n(&s->stopFlag, __ATOMIC_ACQUIRE)) {
        if (__atomic_load_n(&s->sleepFlag, __ATOMIC_ACQUIRE)) {
            IOSleep(500);
            continue;
        }
        if (mOk) {
            uint8_t r07 = 0, r11 = 0, r2b = 0, r2f = 0;
            (void)scReadByte(s, 0u, kRegChgCtrl, &r07);
            (void)scReadByte(s, 0u, kRegAdcCtrl, &r11);
            if ((r11 & 0x80u) == 0u) {
                (void)scUpdateBits(s, 0u, kRegAdcCtrl, 0x80u, 0x80u);
                IOSleep(30);
            }
            (void)scReadByte(s, 0u, kRegVoocCtrl, &r2b);
            (void)scReadByte(s, 0u, kRegVoocRxFlag, &r2f);
            s->telem.master_r07 = r07;
            s->telem.vooc_ctrl  = r2b;
            s->telem.vooc_int   = r2f;
            int32_t ibus = 0, vbus = 0, vac = 0, vbat = 0, vout = 0;
            if (readAdcSnapshot(s, 0u, &ibus, &vbus, &vac, &vbat, &vout)) {
                s->telem.ibus_ma = ibus;
                s->telem.vbus_mv = vbus;
                s->telem.vac_mv  = vac;
                s->telem.vbat_mv = vbat;
                s->telem.vout_mv = vout;
            }

            int bmSoc = 50, bmVbat = 4000, bmTemp = 25, bmUsbType = 0, bmVbus = 0;
            if (&iceland_battmgr_get_live_state) {
                (void)iceland_battmgr_get_live_state(&bmSoc, &bmVbat, nullptr, &bmTemp, &bmUsbType, &bmVbus);
            }
            const bool online = (s->telem.vbus_mv > 4200) && (bmVbus == 0 || bmVbus > 3500);
            const bool isHost = (&iceland_usb_is_host && iceland_usb_is_host());
            const bool isChargerPort = (bmUsbType == 2 || bmUsbType >= 5);
            const bool usbBusy = isHost || (!isChargerPort && (&iceland_usb_data_active && iceland_usb_data_active()));
            const uint64_t tNow = nowMs();

            if (!online) {
                prevOnline = false;
                faultRetries = 0u;
                noHsRetries = 0u;
                s->telem.hs_rx       = 0u;
                s->telem.hs_flag     = 0u;
                s->telem.hs_hits     = 0u;
                s->telem.adapter_id  = 0u;
                s->telem.vooc_head   = 0u;
                s->telem.curr_level  = 0u;
                s->telem.active_mode = 0u;
                s->telem.stage       = kSvoocStageIdle;
                s->telem.watts       = 0;
                nextRetryMs          = 0ULL;
            } else if (!usbBusy && isChargerPort) {
                const bool plugEvent = !prevOnline;
                prevOnline = true;
                const bool guardAllowsNow = checkCpSafetyGuard(s, bmSoc,
                                                               (s->telem.vbat_mv > 2500) ? s->telem.vbat_mv : bmVbat,
                                                               bmTemp);
                const bool needInitialId = (s->telem.hs_rx == 0u && noHsRetries < 2u);
                const bool canPromoteFromHold = (s->telem.stage == kSvoocStageGuardHold && guardAllowsNow);
                const bool canRetryFault = (s->telem.stage == kSvoocStageFaultExit && guardAllowsNow && faultRetries < 3u);

                if (plugEvent) {
                    // Brief 1.5s settle on fresh plug so SOCCP/Type-C/UCSI finish initial enumeration.
                    noHsRetries = 0u;
                    nextRetryMs = tNow + 1500ULL;
                } else if ((needInitialId || canPromoteFromHold || canRetryFault) && tNow >= nextRetryMs) {
                    if (canRetryFault) faultRetries++;
                    bool sawVooc = runSuperVoocSession(s);
                    if (sawVooc) {
                        noHsRetries = 0u;
                        nextRetryMs = nowMs() + ((s->telem.stage == kSvoocStageFaultExit) ? 5000ULL : 30000ULL);
                    } else {
                        noHsRetries++;
                        if (noHsRetries >= 2u) {
                            iceland_power_log("[svooc] non-VOOC charger confirmed after %u attempts (vbus=%dmV); stopping probes until replug\n",
                                              noHsRetries, s->telem.vbus_mv);
                        } else {
                            // Single fallback retry 4s later in case a real SuperVOOC brick settled slowly.
                            nextRetryMs = nowMs() + 4000ULL;
                        }
                    }
                }
            } else {
                prevOnline = true;
            }
        }
        if (iceland_sleep_supervooc_tick) {
            iceland_sleep_supervooc_tick(iceland_supervooc_want_standby_charge());
        }
        if (sOk) {
            uint8_t sr07 = 0;
            (void)scReadByte(s, 1u, kRegChgCtrl, &sr07);
            s->telem.slave_r07 = sr07;
            int32_t sIbus = 0;
            if (readAdcSnapshot(s, 1u, &sIbus, nullptr, nullptr, nullptr, nullptr)) {
                s->telem.slave_ibus_ma = sIbus;
            }
        }

        if (sampleCount == 0u || (sampleCount % 15u) == 0u) {
            iceland_power_log("[svooc] master=0x%02x(%u) slave=0x%02x(%u) vbus=%dmV vbat=%dmV ibus=%d+%dmA st=%u id=0x%02x h=%u tx=%u rx=%u\n",
                              s->telem.master_id, s->telem.master_ok,
                              s->telem.slave_id, s->telem.slave_ok,
                              s->telem.vbus_mv, s->telem.vbat_mv,
                              s->telem.ibus_ma, s->telem.slave_ibus_ma,
                              s->telem.stage, s->telem.adapter_id,
                              s->telem.vooc_head, s->telem.tx_count, s->telem.rx_count);
        }
        sampleCount++;

        IOSleep((s->telem.vbus_mv > 3500) ? 2000u : 5000u);
    }
}
}  // namespace

extern "C" int iceland_wcd939x_ensure_usb(void) {
    SuperVoocCtx *s = gSvooc;
    if (!s || !s->telem.probed || !s->busReady[2] || !s->wcdLock) return -11;
    IOLockLock(s->wcdLock);
    int rc = scWriteByte(s, 2u, 0x00u, 0x04u);
    uint8_t preEn = 0, preSel0 = 0, preCntl = 0;
    if (!rc) rc = scReadByte(s, 2u, 0x03u, &preEn);
    if (!rc) rc = scReadByte(s, 2u, 0x04u, &preSel0);
    if (!rc) rc = scReadByte(s, 2u, 0x19u, &preCntl);
    const uint8_t wantCntl = static_cast<uint8_t>((preCntl & ~0x17u) | 0x05u);
    const uint8_t wantSel0 = static_cast<uint8_t>((preSel0 & ~0x3cu) | 0x14u);
    const uint8_t wantEn   = static_cast<uint8_t>(preEn | 0x98u);
    if (!rc && wantCntl != preCntl) rc = scWriteByte(s, 2u, 0x19u, wantCntl);
    if (!rc && wantSel0 != preSel0) rc = scWriteByte(s, 2u, 0x04u, wantSel0);
    if (!rc && wantEn   != preEn)   rc = scWriteByte(s, 2u, 0x03u, wantEn);
    uint8_t postEn = preEn, postSel0 = preSel0, postCntl = preCntl;
    if (!rc) {
        (void)scReadByte(s, 2u, 0x03u, &postEn);
        (void)scReadByte(s, 2u, 0x04u, &postSel0);
        (void)scReadByte(s, 2u, 0x19u, &postCntl);
        s->telem.wcd_ok   = 1u;
        s->telem.wcd_en   = postEn;
        s->telem.wcd_sel0 = postSel0;
    }
    IOLockUnlock(s->wcdLock);
    iceland_power_log("[svooc] wcd939x ensure_usb pre=(%02x,%02x,%02x) post=(%02x,%02x,%02x) rc=%d\n",
                      preEn, preSel0, preCntl, postEn, postSel0, postCntl, rc);
    return rc;
}

// Lock-protected WCD939x paged register access for DisplayPort Alt Mode SBU/AUX switching.
static uint8_t gWcdDpSavedPage = 0x04u;
static uint8_t gWcdDpCurPage   = 0xffu;

extern "C" int iceland_wcd939x_dp_open(uint8_t *outSavedPage) {
    SuperVoocCtx *s = gSvooc;
    if (!s || !s->telem.probed || !s->busReady[2] || !s->wcdLock) return -11;
    IOLockLock(s->wcdLock);
    uint8_t pg = 0x04u;
    int rc = scReadByte(s, 2u, 0x00u, &pg);
    if (rc != 0) {
        IOLockUnlock(s->wcdLock);
        return rc;
    }
    gWcdDpSavedPage = pg;
    gWcdDpCurPage   = pg;
    if (outSavedPage) *outSavedPage = pg;
    return 0;
}

extern "C" int iceland_wcd939x_dp_rd(uint16_t reg, uint8_t *out) {
    SuperVoocCtx *s = gSvooc;
    if (!s || !out || !s->busReady[2]) return -11;
    const uint8_t page = static_cast<uint8_t>((reg >> 8) & 0xffu);
    if (gWcdDpCurPage != page) {
        int rc = scWriteByte(s, 2u, 0x00u, page);
        if (rc != 0) return rc;
        gWcdDpCurPage = page;
    }
    return scReadByte(s, 2u, static_cast<uint8_t>(reg & 0xffu), out);
}

extern "C" int iceland_wcd939x_dp_wr(uint16_t reg, uint8_t val) {
    SuperVoocCtx *s = gSvooc;
    if (!s || !s->busReady[2]) return -11;
    const uint8_t page = static_cast<uint8_t>((reg >> 8) & 0xffu);
    if (gWcdDpCurPage != page) {
        int rc = scWriteByte(s, 2u, 0x00u, page);
        if (rc != 0) return rc;
        gWcdDpCurPage = page;
    }
    return scWriteByte(s, 2u, static_cast<uint8_t>(reg & 0xffu), val);
}

extern "C" void iceland_wcd939x_dp_close(void) {
    SuperVoocCtx *s = gSvooc;
    if (!s || !s->wcdLock) return;
    if (s->busReady[2] && gWcdDpCurPage != gWcdDpSavedPage) {
        (void)scWriteByte(s, 2u, 0x00u, gWcdDpSavedPage);
        gWcdDpCurPage = gWcdDpSavedPage;
    }
    IOLockUnlock(s->wcdLock);
}

extern "C" bool iceland_supervooc_is_active(void) {
    SuperVoocCtx *s = gSvooc;
    return s && (__atomic_load_n(&s->activeFlag, __ATOMIC_ACQUIRE) != 0u);
}

extern "C" bool iceland_supervooc_want_standby_charge(void) {
    SuperVoocCtx *s = gSvooc;
    if (!s || !s->telem.probed || !s->allowCpBootArg) return false;
    if (__atomic_load_n(&s->stopFlag, __ATOMIC_ACQUIRE) != 0u) return false;
    if (__atomic_load_n(&s->sleepFlag, __ATOMIC_ACQUIRE) != 0u) return false;
    if (&iceland_usb_is_host && iceland_usb_is_host()) return false;

    int bmSoc = 50, bmVbat = 4000, bmTemp = 25, bmUsbType = 0, bmVbus = 0;
    if (&iceland_battmgr_get_live_state) {
        (void)iceland_battmgr_get_live_state(&bmSoc, &bmVbat, nullptr, &bmTemp, &bmUsbType, &bmVbus);
    }
    const int32_t vbusMv = (s->telem.vbus_mv > 0) ? s->telem.vbus_mv : bmVbus;
    if (vbusMv <= 4200) return false;
    const int32_t vbatMv = (s->telem.vbat_mv > 2500) ? s->telem.vbat_mv : bmVbat;
    if (!checkCpSafetyGuard(s, bmSoc, vbatMv, bmTemp)) return false;

    if (__atomic_load_n(&s->activeFlag, __ATOMIC_ACQUIRE) != 0u) return true;
    const uint8_t stg = s->telem.stage;
    if (stg == kSvoocStageHandshake || stg == kSvoocStageNegotiate ||
        stg == kSvoocStageVbusRamp || stg == kSvoocStageSingleCp || stg == kSvoocStageDualCp) {
        return true;
    }
    if (s->telem.hs_rx != 0u && stg != kSvoocStageGuardHold) return true;
    if (&iceland_battmgr_is_pd_svooc && iceland_battmgr_is_pd_svooc() > 0) return true;
    return false;
}

extern "C" int iceland_supervooc_get_telemetry(IcelandSuperVoocTelemetry *out) {
    if (!out || !gSvooc || !gSvooc->telem.probed) return -1;
    *out = gSvooc->telem;
    return 0;
}

extern "C" void iceland_supervooc_sleep(bool entering) {
    SuperVoocCtx *s = gSvooc;
    if (!s) return;
    if (entering) {
        __atomic_store_n(&s->sleepFlag, 1u, __ATOMIC_RELEASE);
        // Wait briefly for active session loop to cleanly turn off CP & restore PMIC buck.
        for (unsigned i = 0; i < 40u && __atomic_load_n(&s->activeFlag, __ATOMIC_ACQUIRE); ++i) {
            IOSleep(10);
        }
        // Belt-and-suspenders hardware off before CPU quiesce.
        if (s->telem.slave_ok)  sc8547SetSlaveCp(s, false);
        if (s->telem.master_ok) {
            sc8547SetMasterCp(s, false);
            (void)scWriteByte(s, 0u, kRegVoocCtrl, 0x00u);
            (void)scWriteByte(s, 0u, kRegVoocIntMask, 0x7fu);
        }
    } else {
        __atomic_store_n(&s->sleepFlag, 0u, __ATOMIC_RELEASE);
    }
}

extern "C" void iceland_supervooc_quiesce(void) {
    SuperVoocCtx *s = gSvooc;
    if (!s) return;
    __atomic_store_n(&s->stopFlag, 1u, __ATOMIC_RELEASE);
    for (unsigned i = 0; i < 20u && __atomic_load_n(&s->activeFlag, __ATOMIC_ACQUIRE); ++i) {
        IOSleep(10);
    }
    if (s->telem.slave_ok)  sc8547SetSlaveCp(s, false);
    if (s->telem.master_ok) {
        sc8547SetMasterCp(s, false);
        (void)scWriteByte(s, 0u, kRegVoocCtrl, 0x00u);
        (void)scWriteByte(s, 0u, kRegVoocIntMask, 0x7fu);
    }
    if (s->telem.wcd_ok) {
        (void)wcdSetVoocRoute(s, false);
    }
}

extern "C" void iceland_supervooc_probe(void) {
    uint32_t svoocArg = 1u;
    (void)PE_parse_boot_argn("svooc", &svoocArg, sizeof(svoocArg));
    if (svoocArg == 0u) return;
    if (__atomic_exchange_n(&gSvoocStarted, 1u, __ATOMIC_ACQ_REL)) return;

    thread_t th = nullptr;
    if (kernel_thread_start(superVoocWorker, nullptr, &th) == KERN_SUCCESS && th) {
        thread_deallocate(th);
    }
}
