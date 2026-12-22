// SPDX-License-Identifier: BSD-2-Clause-Patent
// OnePlus Pad 3 Pro (OPD2513 / SM8850P) Native Battery & USB-PD/PPS Charger Driver (IOPMPowerSource).
// Connects to SM8850P SOCCP PMIC GLINK ("PMIC_RTR_SOCCP_APPS", remote-pid 0x13 = 19, IPCC client 0x0d = 13 sig 0)
// using standard Qualcomm SM8850P BATTMGR (owner 32778) + UCSI (owner 32779) with zero Xiaomi OEM timeouts.
//
// Boot args:
//   battery=1  enable SOCCP PMIC GLINK battery probe + IOPMPowerSource
//   battery=2  same, plus publish clean fallback AC power source if SOCCP GLINK RX is not active at boot
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/pwr_mgt/IOPM.h>
#include <IOKit/pwr_mgt/IOPMPowerSource.h>
#include <libkern/c++/OSArray.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSDictionary.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSString.h>
#include <libkern/c++/OSSymbol.h>
#include <kern/thread.h>
#include <mach/kmod.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

extern "C" {
#include "QcomGlink.h"
#include "QcomSmem.h"
extern kmod_info_t g_kernel_kmod_info;
void iceland_power_log(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void iceland_battery_static_init(void) __asm__("__GLOBAL__sub_I_IcelandBatteryProbe.cpp");
void iceland_battery_probe(void);
uint32_t qcom_ucsi_start(uint8_t *out) __attribute__((weak_import));
uint32_t qcom_ucsi_receive(const uint8_t *data, uint32_t len, uint8_t *out) __attribute__((weak_import));
uint32_t qcom_ucsi_tick(uint8_t *out) __attribute__((weak_import));
bool qcom_ucsi_polling(void) __attribute__((weak_import));
uint32_t qcom_ucsi_maybe_data_host(uint8_t *out) __attribute__((weak_import));
bool qcom_ucsi_dr_swap_pending(void) __attribute__((weak_import));
bool iceland_usb_sourcing_vbus(void) __attribute__((weak_import));
bool iceland_usb_partner_dfp(void) __attribute__((weak_import));
void qcom_dwc3_vbus(int online) __attribute__((weak_import));
extern volatile uint32_t iceland_dp_pan_on __attribute__((weak_import));
void iceland_dp_pan(const uint8_t *data, uint32_t len) __attribute__((weak_import));
void iceland_battmgr_release_otg(void);
void iceland_battmgr_notify_cable(bool connected, bool host_source, bool partner_dfp);
int iceland_battmgr_otg_status(void);
int iceland_battmgr_otg_boost_status(void);
int iceland_battmgr_oem_set_sync(uint32_t prop, uint32_t val, int32_t *out_rc);
int iceland_battmgr_get_live_state(int *out_soc, int *out_vbat_mv, int *out_ibat_ma,
                                   int *out_temp_c, int *out_usb_type, int *out_vbus_mv);
int iceland_battmgr_is_pd_svooc(void);
int32_t iceland_battery_temp_deci(void);
void iceland_battmgr_prepare_sleep_fastcharge(void);
void iceland_cpu_telemetry(uint32_t out[8]) __attribute__((weak_import));
void iceland_gpu_telemetry(uint32_t out[6]) __attribute__((weak_import));
void iceland_video_telemetry(uint32_t out[8]) __attribute__((weak_import));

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
    uint8_t  active_mode;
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
int iceland_supervooc_get_telemetry(IcelandSuperVoocTelemetry *out) __attribute__((weak_import));
bool iceland_supervooc_is_active(void) __attribute__((weak_import));
}

namespace {
// Verified SM8850P live.dts constants (lines 12260-12303, 12923-12970):
constexpr uint64_t kSmemBase     = 0x81d00000ULL;
constexpr uint64_t kSmemSize     = 0x00200000ULL;
constexpr uint64_t kMutex3Base   = 0x01f43000ULL; // TCSR mutex 3
constexpr uint64_t kIpccBase     = 0x01106000ULL; // IPCC MPROC
constexpr uint32_t kSoccpPid     = 19u;           // qcom,remote-pid = <0x13>
constexpr uint32_t kSoccpIpccCli = 13u;           // mboxes = <ipcc 0x0d 0x00>
constexpr uint32_t kSoccpIpccSig = 0u;
constexpr uint32_t kItemDesc     = 478u;
constexpr uint32_t kItemTx       = 479u;
constexpr uint32_t kItemRx       = 480u;
constexpr uint32_t kGlinkFifoSz  = 0x4000u;

// Standard Qualcomm PMIC GLINK BATTMGR protocol (drivers/power/supply/qcom_battmgr.c)
constexpr uint32_t kBattmgrOwner       = 32778u;
constexpr uint32_t kBattmgrTypeReq     = 1u;
constexpr uint32_t kBattmgrTypeNotif   = 2u;
constexpr uint32_t kBattmgrOpEnable    = 0x04u;
constexpr uint32_t kBattmgrOpNotify    = 0x07u;
constexpr uint32_t kBattmgrOpBattGet   = 0x30u;
constexpr uint32_t kBattmgrOpUsbGet    = 0x32u;
constexpr uint32_t kBattmgrOpUsbSet    = 0x33u;
// Verified SM8850P / OPD2513 OPLUS BATTMGR OEM properties (from OPD2513 oplus_chg_v2.ko):
constexpr uint32_t kBattmgrOpOemSet     = 0x300u;
constexpr uint32_t kBattmgrOpOemGet     = 0x301u;
[[maybe_unused]] constexpr uint32_t kOemPropInputSusp = 0x05u; //  5: OPLUS_INPUT_SUSPEND (1=suspend PMIC buck input, 0=resume)
constexpr uint32_t kOemPropChgType      = 0x07u; //  7: OPLUS_CHARGER_TYPE (polled via 0x301)
constexpr uint32_t kOemPropPdActive     = 0x08u; //  8: OPLUS_PD_ACTIVE (1=PD, 2=PPS, 4=PD_DRP, polled via 0x301)
constexpr uint32_t kOemPropVoocPhyEn    = 0x0bu; // 11: OPLUS_ADSP_VOOCPHY_ENABLE (1=route D+/D- to SC8547 VOOC PHY, 0=USB)
constexpr uint32_t kOemPropOtgApEnable  = 0x0cu; // 12: OPLUS_OTG_AP_ENABLE (enables SOCCP 0x50 OTG attach notification)
constexpr uint32_t kOemPropOtgSwitch    = 0x0du; // 13: OPLUS_OTG_SWITCH (set 0 on boot & detach to clear latched OTG state)
constexpr uint32_t kOemPropCidStatus    = 0x10u; // 16: OPLUS_CID_STATUS (Type-C cable presence, polled via 0x301)
constexpr uint32_t kOemPropOtgBoostEn   = 0x13u; // 19: OPLUS_OTG_VBUS_ENABLE (1 ONLY after SOCCP 0x50 notify; 0 on detach/charger)
constexpr uint32_t kOemPropPpsVoltMv    = 0x1du; // 29: OPLUS_PPS_VOLT (USB-PD PPS voltage request in mV, e.g. 9000)
constexpr uint32_t kOemPropPpsCurrMa    = 0x1eu; // 30: OPLUS_PPS_CURR (USB-PD PPS current request in mA, e.g. 3000)
constexpr uint32_t kOemPropOtgBoostCurr = 0x3bu; // 59: OPLUS_OTG_BOOST_MA (mA, e.g. 1000)
constexpr uint32_t kOemPropFccUa        = 0x42u; // 66: OPLUS_SET_FCC (fast charge current limit in uA, e.g. 5000000)
constexpr uint32_t kOemPropChgEn        = 0x46u; // 70: OPLUS_CHG_EN (1=allow charging on safe attach, 0=guard stop)
constexpr uint32_t kOemPropPdVolt       = 0x47u; // 71: OPLUS_SET_PDO (USB-PD fixed PDO voltage request in mV: 5000/9000/12000)
constexpr uint32_t kOemPropGetPdSvooc   = 0x79u; // 121: OPLUS_GET_PD_SVOOC (1=attached C-to-C charger is PD_SVOOC, polled via 0x301)
constexpr uint32_t kBattmgrReqBytes    = 24u;
constexpr uint32_t kBattmgrEnableBytes = 28u;
constexpr uint8_t  kNoCycle            = 0xffu;

enum BmField : uint8_t {
    // Standard Qualcomm SM8850P BC_BATTERY_STATUS_GET (0x30) properties:
    // 0=status, 2=present, 3=chg_type, 4=capacity(0.01%), 7=volt_now(uV), 8=volt_max(uV),
    // 9=curr_now(uA), 10=thermal_lvl, 12=temp, 14=chg_counter(uAh), 15=cycles,
    // 16=full_design(uAh), 17=full(uAh), 19=ttf(s), 20=tte(s)
    BmStatus = 0,
    BmPresent,
    BmChargeType,
    BmCapacity,
    BmVoltage,
    BmVoltageMax,
    BmCurrent,
    BmThermalLevel,
    BmTemperature,
    BmChargeCounter,
    BmCycles,
    BmDesign,
    BmFull,
    BmTimeToFull,
    BmTimeToEmpty,
    // Standard Qualcomm SM8850P BC_USB_STATUS_GET (0x32) properties:
    // 0=online, 1=volt_now(uV), 2=volt_max(uV), 3=curr_now(uA), 4=curr_max(uA),
    // 5=input_curr_limit(uA), 6=usb_type, 7=adap_type, 11=real_type
    BmUsbOnline,
    BmUsbVoltage,
    BmUsbVoltageMax,
    BmUsbCurrent,
    BmUsbCurrentMax,
    BmUsbInputLimit,
    BmUsbType,
    BmUsbAdapter,
    BmUsbRealType,
    // OPLUS OEM GET (0x301) properties:
    BmOplusCid,
    BmOplusChgType,
    BmOplusPdActive,
    BmOplusPdSvooc,
    BmFields
};

struct FieldDesc {
    uint16_t opcode;
    uint8_t property;
    uint8_t slow;
};

constexpr FieldDesc kFields[BmFields] = {
    /* BmStatus        */ { kBattmgrOpBattGet,  0u, 0u },
    /* BmPresent       */ { kBattmgrOpBattGet,  2u, 0u },
    /* BmChargeType    */ { kBattmgrOpBattGet,  3u, 0u },
    /* BmCapacity      */ { kBattmgrOpBattGet,  4u, 0u },
    /* BmVoltage       */ { kBattmgrOpBattGet,  7u, 0u },
    /* BmVoltageMax    */ { kBattmgrOpBattGet,  8u, 1u },
    /* BmCurrent       */ { kBattmgrOpBattGet,  9u, 0u },
    /* BmThermalLevel  */ { kBattmgrOpBattGet, 10u, 0u },
    /* BmTemperature   */ { kBattmgrOpBattGet, 12u, 0u },
    /* BmChargeCounter */ { kBattmgrOpBattGet, 14u, 0u },
    /* BmCycles        */ { kBattmgrOpBattGet, 15u, 1u },
    /* BmDesign        */ { kBattmgrOpBattGet, 16u, 1u },
    /* BmFull          */ { kBattmgrOpBattGet, 17u, 1u },
    /* BmTimeToFull    */ { kBattmgrOpBattGet, 19u, 0u },
    /* BmTimeToEmpty   */ { kBattmgrOpBattGet, 20u, 0u },
    /* BmUsbOnline     */ { kBattmgrOpUsbGet,   0u, 0u },
    /* BmUsbVoltage    */ { kBattmgrOpUsbGet,   1u, 0u },
    /* BmUsbVoltageMax */ { kBattmgrOpUsbGet,   2u, 0u },
    /* BmUsbCurrent    */ { kBattmgrOpUsbGet,   3u, 0u },
    /* BmUsbCurrentMax */ { kBattmgrOpUsbGet,   4u, 0u },
    /* BmUsbInputLimit */ { kBattmgrOpUsbGet,   5u, 0u },
    /* BmUsbType       */ { kBattmgrOpUsbGet,   6u, 0u },
    /* BmUsbAdapter    */ { kBattmgrOpUsbGet,   7u, 0u },
    /* BmUsbRealType   */ { kBattmgrOpUsbGet,  11u, 0u },
    /* BmOplusCid      */ { kBattmgrOpOemGet,   kOemPropCidStatus, 0u },
    /* BmOplusChgType  */ { kBattmgrOpOemGet,   kOemPropChgType, 0u },
    /* BmOplusPdActive */ { kBattmgrOpOemGet,   kOemPropPdActive, 0u },
    /* BmOplusPdSvooc  */ { kBattmgrOpOemGet,   kOemPropGetPdSvooc, 0u },
};

struct BatterySnapshot {
    int present, external, charging, fully_charged, critical;
    int percent;
    int charge_known;
    int external_known, status_known;
    int voltage_mv, current_ma;
    int temperature, temperature_valid; // centi-Celsius (e.g. 3150 = 31.50 C)
    int raw_mah, full_mah, design_mah, cycles;
    int time_to_empty_min, time_to_full_min;
    uint32_t adapter_family;
    int adapter_mv, adapter_ma, adapter_watts;
    int usb_type, usb_icl_ma, usb_max_ma;
    int oplus_chg_type, oplus_pd_active, oplus_pd_svooc;
};

struct IcelandBattmgr {
    int32_t value[BmFields];
    uint32_t valid;
    uint32_t charge_known;
    uint8_t cursor, in_flight, enabled, slow_due;
    uint8_t notif_sub_due;
    uint32_t cycles_done, responses, notifications, errors, timeouts, ignored;
    uint32_t refresh_wanted;
    int32_t limit_port;
    uint32_t limit_due, limit_in_flight, limit_tries, limit_sets;
    int32_t limit_result;
    uint32_t pd_due, pd_tries;
    uint32_t fcc_due, fcc_tries;
    uint32_t pps_volt_due, pps_curr_due, pps_tries;
    uint8_t chg_en_due, chg_en_done, chg_stopped;
    uint64_t plug_since_ms;
    // OTG VBUS state machine (Linux qcom_battmgr.c rules: boost ONLY after 0x50 notify; unconditional release on detach).
    uint8_t otg_sourcing;       // 1 after SOCCP 0x50 notify, 0 after 0x51 or detach
    uint8_t otg_boost_on;       // 1 while 0x13=1 boost is active
    uint8_t otg_released;       // 1 after 0x13=0 + 0x0d=0 sent for current no-cable state
    uint8_t otg_refused;        // 1 if SOCCP refused boost enable on current attach
    uint8_t otg_release_due;    // bit 0: send 0x13=0, bit 1: send 0x0d=0
    uint8_t otg_ap_en_due;      // 1: send 0x0c=1 (OPLUS_OTG_AP_ENABLE)
    uint8_t otg_ap_retries;     // attach retry counter (max 3 per attach, 3s apart)
    uint8_t otg_boost_due;      // 1: send 0x13=otg_boost_want
    uint8_t otg_boost_want;
    uint8_t otg_notif_mask;     // bit0=0x50, bit1=0x51, bit2=0x53
    uint32_t otg_curr_due;      // mA to write to 0x3b before enabling boost
    uint64_t otg_sourcing_ms;   // timestamp of last SOCCP 0x50 OTG enable notify
    uint64_t otg_ap_retry_ms;
    uint64_t otg_eval_due_ms;
    uint32_t oem_in_flight_prop, oem_in_flight_val, oem_sets;
    uint8_t oem_in_flight_ext;
    int32_t last_pd_rc, last_fcc_rc, last_pps_rc, last_vooc_rc;
};

volatile int32_t gOtgReleasePending = 0;
volatile int32_t gCableEventPending = 0;
volatile int32_t gCableConnected    = 0;
volatile int32_t gCableHostSource   = 0;
volatile int32_t gCablePartnerDfp   = 0;
volatile int32_t gOtgState          = 0; // 0=idle/off, 1=SOCCP 0x50 sourcing
volatile int32_t gOtgBoostState     = 0; // 0=OFF, 1=5V boost ON
volatile uint32_t gExtOemPending    = 0; // 1=queued, 2=in_flight, 0=idle
volatile uint32_t gExtOemProp       = 0;
volatile uint32_t gExtOemVal        = 0;
volatile int32_t  gExtOemRc         = -11;
volatile uint32_t gExtOemDoneSeq    = 0;
volatile int32_t  gLiveSoc          = -1;
volatile int32_t  gLiveVbatMv       = 0;
volatile int32_t  gLiveIbatMa       = 0;
volatile int32_t  gLiveTempC        = 25;
volatile int32_t  gLiveTempDeciC    = 250;
volatile int32_t  gLiveUsbType      = 0;
volatile int32_t  gLiveVbusMv       = 0;
volatile int32_t  gLivePdSvooc      = 0;
volatile int32_t  gLastPdRc         = -999;
volatile int32_t  gLastFccRc        = -999;
volatile int32_t  gLastPpsRc        = -999;
volatile int32_t  gLastVoocRc       = -999;
volatile uint32_t gOemSetsTotal     = 0;

uint64_t battNowMs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ULL;
}

inline void put32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}
inline uint32_t le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
inline void putHeader(uint8_t *out, uint32_t opcode) {
    put32(out, kBattmgrOwner);
    put32(out + 4, kBattmgrTypeReq);
    put32(out + 8, opcode);
}

void bmInit(IcelandBattmgr *b) {
    memset(b, 0, sizeof(*b));
    b->cursor = kNoCycle;
    b->limit_port = -1;
}

uint32_t bmEnableReq(uint8_t out[kBattmgrEnableBytes]) {
    putHeader(out, kBattmgrOpEnable);
    put32(out + 12, 0u);
    put32(out + 16, 0u);
    put32(out + 20, 1u);
    put32(out + 24, 100u);
    return kBattmgrEnableBytes;
}

uint32_t bmNotifSubReq(uint8_t out[kBattmgrEnableBytes]) {
    put32(out, kBattmgrOwner);
    put32(out + 4, kBattmgrTypeNotif);
    put32(out + 8, kBattmgrOpEnable);
    put32(out + 12, 0u);
    put32(out + 16, 0u);
    put32(out + 20, 0u);
    put32(out + 24, 0u);
    return kBattmgrEnableBytes;
}

void bmSkip(IcelandBattmgr *b) {
    while (b->cursor < BmFields && kFields[b->cursor].slow && !b->slow_due) {
        b->cursor++;
    }
}

void bmRefresh(IcelandBattmgr *b, int slow) {
    if (b->cursor != kNoCycle) {
        b->refresh_wanted = 1u + (slow ? 1u : 0u);
        return;
    }
    b->slow_due = (slow || !((b->valid >> BmFull) & 1u)) ? 1u : 0u;
    b->cursor = 0u;
    b->in_flight = 0u;
    bmSkip(b);
}

// Compute desired SOCCP USB input current limit (uA) so USB-PD / PPS / DCP adapters
// (including OnePlus 67W official charger's USB-PD / PPS profiles) run at full negotiated power
// while SOCCP firmware enforces all hardware OVP/OCP/AICL/thermal protections.
uint32_t bmWantedLimitUa(const IcelandBattmgr *b, int port) {
    const int32_t fwMax = ((b->valid >> BmUsbCurrentMax) & 1u) ? b->value[BmUsbCurrentMax] : 0;
    const int32_t pdAct = ((b->valid >> BmOplusPdActive) & 1u) ? b->value[BmOplusPdActive] : 0;
    if (pdAct == 2) {
        // SOCCP reports USB-PD PPS active: allow up to 5A (firmware clamps to charger/thermal limits).
        if (fwMax >= 1500000) return (uint32_t)fwMax > 5000000u ? 5000000u : (uint32_t)fwMax;
        return 3000000u;
    }
    switch (port) {
    case 1: // SDP (PC USB port): 900 mA (USB 3.0)
        return 900000u;
    case 3: // CDP: 1.5 A
        return 1500000u;
    case 2: // DCP (dedicated charger, e.g. OnePlus 67W on D+/D- fallback)
    case 5: // Type-C 1.5A / 3.0A
        if (fwMax >= 1500000 && fwMax <= 3250000) return (uint32_t)fwMax;
        return 2000000u;
    case 6: // USB-PD
    case 7: // USB-PD DRP
    case 8: // USB-PD PPS (up to 45W-55W negotiated by SOCCP)
    case 9: // OPLUS C-to-C PD / PD_SVOOC / high-current DCP
    case 10:
    case 11:
    case 13:
    case 14:
        if (fwMax >= 1500000) {
            uint32_t cap = (port == 8 || port == 14) ? 5000000u : 3250000u;
            return (uint32_t)fwMax > cap ? cap : (uint32_t)fwMax;
        }
        return 3000000u;
    default:
        return (pdAct != 0) ? 3000000u : 0u;
    }
}

int bmEffectivePort(const IcelandBattmgr *b) {
    int p = 0;
    if (((b->valid >> BmUsbRealType) & 1u) && b->value[BmUsbRealType] > 0) p = b->value[BmUsbRealType];
    else if (((b->valid >> BmUsbAdapter) & 1u) && b->value[BmUsbAdapter] > 0) p = b->value[BmUsbAdapter];
    else if (((b->valid >> BmUsbType) & 1u) && b->value[BmUsbType] > 0) p = b->value[BmUsbType];
    return p;
}

void bmCheckOtg(IcelandBattmgr *b) {
    const bool hasOnline = ((b->valid >> BmUsbOnline) & 1u) != 0u;
    const bool hasCid    = ((b->valid >> BmOplusCid) & 1u) != 0u;
    const bool hasVolt   = ((b->valid >> BmVoltage) & 1u) != 0u;
    const bool hasCap    = ((b->valid >> BmCapacity) & 1u) != 0u;
    const bool online    = hasOnline && (b->value[BmUsbOnline] != 0);
    const bool cableConn = (__atomic_load_n(&gCableConnected, __ATOMIC_ACQUIRE) != 0);
    const bool partnerDfp = (__atomic_load_n(&gCablePartnerDfp, __ATOMIC_ACQUIRE) != 0) ||
                            (&iceland_usb_partner_dfp && iceland_usb_partner_dfp());
    const int cid = hasCid ? (b->value[BmOplusCid] != 0 ? 1 : 0) : (cableConn ? 1 : 0);
    const uint64_t now = battNowMs();

    // Clear otg_released whenever ANY cable/OTG presence is seen so subsequent detach ALWAYS sends 0x13=0 & 0x0d=0.
    if (cid == 1 || cableConn || b->otg_sourcing) {
        b->otg_released = 0u;
    }

    // SOCCP's 0x50 OTG-enable notify can arrive ~100ms before UCSI/CID finishes refreshing.
    // Never let stale cid=0 wipe out a fresh 0x50 notification during that grace window.
    const bool freshOtgNotify = (b->otg_sourcing != 0u) && ((now - b->otg_sourcing_ms) < 2000ULL);

    // No cable attached: unconditionally release both OTG VBUS boost (0x13=0) and OTG switch (0x0d=0).
    if (!freshOtgNotify && ((hasCid && cid == 0 && !cableConn) || (!hasCid && !cableConn && !online))) {
        b->otg_sourcing = 0u;
        b->otg_ap_retries = 0u;
        b->otg_refused = 0u;
        b->otg_curr_due = 0u;
        b->otg_boost_due = 0u;
        __atomic_store_n(&gOtgState, 0, __ATOMIC_RELEASE);
        if (!b->otg_released || b->otg_boost_on) {
            b->otg_boost_on = 0u;
            b->otg_release_due = 3u;
            b->otg_released = 1u;
        }
        return;
    }

    // Cable present: evaluate whether 5V OTG VBUS boost should be ON.
    // Linux qcom_battmgr.c rule: ONLY enable boost AFTER SOCCP sends 0x50 notify (b->otg_sourcing == 1),
    // never while charging (online != 0) or attached to a DFP (PC/charger), and only with safe battery/temp.
    const int32_t battMv = hasVolt ? (b->value[BmVoltage] / 1000) : 0;
    const int32_t soc    = hasCap ? ((b->value[BmCapacity] + 50) / 100) : 0;
    int32_t tempC = 25;
    if ((b->valid >> BmTemperature) & 1u) {
        int32_t t = b->value[BmTemperature];
        if (t > -400 && t < 900 && t != 0) t *= 10;
        tempC = t / 100;
    }
    const bool telemetryReady = hasOnline && hasVolt && hasCap;
    const bool wantBoost = telemetryReady && (b->otg_sourcing != 0u) && !online && !partnerDfp &&
                           !b->otg_refused && (battMv >= 3600) && (soc >= 15) && (tempC >= 0 && tempC <= 45);

    if (wantBoost && !b->otg_boost_on && !b->otg_boost_due && !b->otg_curr_due &&
        b->oem_in_flight_prop != kOemPropOtgBoostCurr && b->oem_in_flight_prop != kOemPropOtgBoostEn) {
        b->otg_curr_due = 1000u;
        b->otg_boost_want = 1u;
        b->otg_boost_due = 1u;
    } else if (!wantBoost && b->otg_boost_on && !b->otg_boost_due && b->oem_in_flight_prop != kOemPropOtgBoostEn) {
        b->otg_curr_due = 0u;
        b->otg_boost_want = 0u;
        b->otg_boost_due = 1u;
    }

    // Attach retry (Linux qcom_battmgr.c): if cable is present without external VBUS and SOCCP has not
    // sent 0x50 yet, re-assert OPLUS_OTG_AP_ENABLE (0x0c=1) up to 3 times, spaced >= 3000ms apart.
    if (hasOnline && !online && !partnerDfp && (cid == 1 || cableConn) &&
        !b->otg_sourcing && b->otg_ap_retries < 3u && !b->otg_ap_en_due &&
        b->oem_in_flight_prop != kOemPropOtgApEnable &&
        (b->otg_ap_retries == 0u || (now - b->otg_ap_retry_ms) >= 3000ULL)) {
        b->otg_ap_retries++;
        b->otg_ap_retry_ms = now;
        b->otg_ap_en_due = 1u;
    }
}

void bmCheckLimit(IcelandBattmgr *b) {
    const bool online = ((b->valid >> BmUsbOnline) & 1u) && b->value[BmUsbOnline] != 0;
    const bool ownBus = (&iceland_usb_sourcing_vbus && iceland_usb_sourcing_vbus()) || (b->otg_boost_on != 0u);
    if (!online || ownBus) {
        b->limit_port = -1;
        b->limit_tries = 0;
        b->pd_tries = 0;
        b->fcc_tries = 0;
        b->pps_tries = 0;
        b->chg_en_done = 0;
        b->chg_stopped = 0;
        b->chg_en_due = 0;
        b->plug_since_ms = 0;
        return;
    }
    const uint64_t now = battNowMs();
    const int port = bmEffectivePort(b);
    if (port != b->limit_port) {
        b->limit_port = port;
        b->limit_tries = 0;
        b->pd_tries = 0;
        b->fcc_tries = 0;
        b->pps_tries = 0;
        b->plug_since_ms = now;
    }
    if (!b->plug_since_ms) b->plug_since_ms = now;

    // Charging enable & safety guard (OPLUS_CHG_EN = 0x46): ensure charging is enabled on safe attach
    // (recovers cleanly if SOCCP paused charging after a prior OTG/fault event), and stop if out of range.
    const int32_t battMv = ((b->valid >> BmVoltage) & 1u) ? (b->value[BmVoltage] / 1000) : 0;
    const int32_t vbusMv = ((b->valid >> BmUsbVoltage) & 1u) ? (b->value[BmUsbVoltage] / 1000) : 0;
    int32_t tempC = 25;
    if ((b->valid >> BmTemperature) & 1u) {
        int32_t t = b->value[BmTemperature];
        if (t > -400 && t < 900 && t != 0) t *= 10;
        tempC = t / 100;
    }
    const bool unsafe = (tempC < -10 || tempC >= 53 || (battMv > 4550) || (vbusMv > 12800));
    if (unsafe) {
        if (!b->chg_stopped && !b->chg_en_due) b->chg_en_due = 2u; // 2 = disable (0)
        return;
    }
    // While SuperVOOC 2:1 charge pump is active, PMIC main buck is intentionally suspended by
    // IcelandSuperVooc; do not re-enable PMIC buck or issue PD/PPS requests that disturb VBUS.
    if (&iceland_supervooc_is_active && iceland_supervooc_is_active()) {
        return;
    }
    if ((!b->chg_en_done || b->chg_stopped) && !b->chg_en_due && b->oem_in_flight_prop != kOemPropChgEn) {
        b->chg_en_due = 1u; // 1 = enable (1)
    }

    const uint32_t want = bmWantedLimitUa(b, port);
    if (want && b->limit_tries < 3u) {
        if (!(((b->valid >> BmUsbInputLimit) & 1u) && b->value[BmUsbInputLimit] >= (int32_t)want - 100000)) {
            b->limit_due = want;
        }
    }
    // Unlock SOCCP fast-charge current ceiling (OPLUS_SET_FCC = 0x42, in uA) on dedicated chargers/PD.
    const int32_t pdAct = ((b->valid >> BmOplusPdActive) & 1u) ? b->value[BmOplusPdActive] : 0;
    const bool isPdCapable = (port >= 6) || (pdAct != 0);
    if ((port == 2 || port >= 5 || pdAct != 0) &&
        b->fcc_tries < 2u && !b->fcc_due && (tempC >= 10 && tempC <= 45)) {
        b->fcc_due = isPdCapable ? 5000000u : 3000000u;
    }
    // For USB-PD / PPS / PD_SVOOC adapters (including port == 9 OnePlus 67W dual-C charger),
    // request 9000 mV fixed PDO via SOCCP OEM opcode 0x300/0x47 once battery < 4520 mV,
    // temperature in 12..45 C, and UCSI DR_Swap has settled (2.5s grace).
    // If Fixed PD stays < 7500 mV after 2 tries, also try SOCCP ADSP PPS (0x1d=9000mV, 0x1e=3000mA).
    const bool drSwapBusy = (&qcom_ucsi_dr_swap_pending && qcom_ucsi_dr_swap_pending());
    if (isPdCapable && !drSwapBusy &&
        (now - b->plug_since_ms) >= 2500ULL &&
        (battMv < 4520) && (tempC >= 12 && tempC <= 45)) {
        if (vbusMv < 7500 && b->pd_tries < 2u && !b->pd_due) {
            b->pd_due = 9000u;
        } else if (vbusMv < 7500 && b->pd_tries >= 2u && b->pps_tries < 2u && !b->pps_volt_due && !b->pps_curr_due) {
            b->pps_volt_due = 9000u;
            b->pps_curr_due = 3000u;
        }
    }
}

int bmFinish(IcelandBattmgr *b) {
    if (b->cursor == kNoCycle || b->cursor < BmFields) return 0;
    b->cursor = kNoCycle;
    b->cycles_done++;
    bmCheckOtg(b);
    bmCheckLimit(b);
    if (b->refresh_wanted) {
        const int slow = (b->refresh_wanted == 2u) ? 1 : 0;
        b->refresh_wanted = 0;
        bmRefresh(b, slow);
    }
    return 1;
}

void bmAdvance(IcelandBattmgr *b) {
    b->in_flight = 0;
    b->cursor++;
    bmSkip(b);
}

uint32_t bmNext(IcelandBattmgr *b, uint8_t out[kBattmgrReqBytes]) {
    if (b->in_flight || b->limit_in_flight || b->oem_in_flight_prop) return 0;
    // Highest priority: unconditional OTG release (0x13=0 then 0x0d=0) so VBUS boost never stays latched.
    if (b->otg_release_due) {
        const uint32_t prop = (b->otg_release_due & 1u) ? kOemPropOtgBoostEn : kOemPropOtgSwitch;
        b->otg_release_due &= (b->otg_release_due & 1u) ? ~1u : ~2u;
        putHeader(out, kBattmgrOpOemSet);
        put32(out + 12, 0u);
        put32(out + 16, prop);
        put32(out + 20, 0u);
        b->oem_in_flight_prop = prop;
        b->oem_in_flight_val = 0u;
        return kBattmgrReqBytes;
    }
    if (b->otg_curr_due) {
        putHeader(out, kBattmgrOpOemSet);
        put32(out + 12, 0u);
        put32(out + 16, kOemPropOtgBoostCurr);
        put32(out + 20, b->otg_curr_due);
        b->oem_in_flight_prop = kOemPropOtgBoostCurr;
        b->oem_in_flight_val = b->otg_curr_due;
        b->otg_curr_due = 0;
        return kBattmgrReqBytes;
    }
    if (b->otg_boost_due) {
        putHeader(out, kBattmgrOpOemSet);
        put32(out + 12, 0u);
        put32(out + 16, kOemPropOtgBoostEn);
        put32(out + 20, b->otg_boost_want ? 1u : 0u);
        b->oem_in_flight_prop = kOemPropOtgBoostEn;
        b->oem_in_flight_val = b->otg_boost_want ? 1u : 0u;
        b->otg_boost_due = 0;
        return kBattmgrReqBytes;
    }
    if (b->otg_ap_en_due) {
        putHeader(out, kBattmgrOpOemSet);
        put32(out + 12, 0u);
        put32(out + 16, kOemPropOtgApEnable);
        put32(out + 20, 1u);
        b->oem_in_flight_prop = kOemPropOtgApEnable;
        b->oem_in_flight_val = 1u;
        b->otg_ap_en_due = 0;
        return kBattmgrReqBytes;
    }
    if (b->chg_en_due) {
        const uint32_t val = (b->chg_en_due == 1u) ? 1u : 0u;
        putHeader(out, kBattmgrOpOemSet);
        put32(out + 12, 0u);
        put32(out + 16, kOemPropChgEn);
        put32(out + 20, val);
        b->oem_in_flight_prop = kOemPropChgEn;
        b->oem_in_flight_val = val;
        b->chg_en_due = 0;
        return kBattmgrReqBytes;
    }
    if (b->limit_due) {
        putHeader(out, kBattmgrOpUsbSet);
        put32(out + 12, 0u);
        put32(out + 16, 5u); // USB_INPUT_CURR_LIMIT
        put32(out + 20, b->limit_due);
        b->limit_in_flight = b->limit_due;
        b->limit_due = 0;
        b->limit_tries++;
        return kBattmgrReqBytes;
    }
    if (__atomic_load_n(&gExtOemPending, __ATOMIC_ACQUIRE) == 1u) {
        const uint32_t prop = __atomic_load_n(&gExtOemProp, __ATOMIC_ACQUIRE);
        const uint32_t val  = __atomic_load_n(&gExtOemVal, __ATOMIC_ACQUIRE);
        __atomic_store_n(&gExtOemPending, 2u, __ATOMIC_RELEASE);
        putHeader(out, kBattmgrOpOemSet);
        put32(out + 12, 0u);
        put32(out + 16, prop);
        put32(out + 20, val);
        b->oem_in_flight_prop = prop;
        b->oem_in_flight_val = val;
        b->oem_in_flight_ext = 1u;
        return kBattmgrReqBytes;
    }
    if (b->fcc_due) {
        putHeader(out, kBattmgrOpOemSet);
        put32(out + 12, 0u);
        put32(out + 16, kOemPropFccUa);
        put32(out + 20, b->fcc_due);
        b->oem_in_flight_prop = kOemPropFccUa;
        b->oem_in_flight_val = b->fcc_due;
        b->oem_in_flight_ext = 0u;
        b->fcc_due = 0;
        b->fcc_tries++;
        return kBattmgrReqBytes;
    }
    if (b->pd_due) {
        putHeader(out, kBattmgrOpOemSet);
        put32(out + 12, 0u);
        put32(out + 16, kOemPropPdVolt);
        put32(out + 20, b->pd_due);
        b->oem_in_flight_prop = kOemPropPdVolt;
        b->oem_in_flight_val = b->pd_due;
        b->oem_in_flight_ext = 0u;
        b->pd_due = 0;
        b->pd_tries++;
        return kBattmgrReqBytes;
    }
    if (b->pps_volt_due) {
        putHeader(out, kBattmgrOpOemSet);
        put32(out + 12, 0u);
        put32(out + 16, kOemPropPpsVoltMv);
        put32(out + 20, b->pps_volt_due);
        b->oem_in_flight_prop = kOemPropPpsVoltMv;
        b->oem_in_flight_val = b->pps_volt_due;
        b->oem_in_flight_ext = 0u;
        b->pps_volt_due = 0;
        return kBattmgrReqBytes;
    }
    if (b->pps_curr_due) {
        putHeader(out, kBattmgrOpOemSet);
        put32(out + 12, 0u);
        put32(out + 16, kOemPropPpsCurrMa);
        put32(out + 20, b->pps_curr_due);
        b->oem_in_flight_prop = kOemPropPpsCurrMa;
        b->oem_in_flight_val = b->pps_curr_due;
        b->oem_in_flight_ext = 0u;
        b->pps_curr_due = 0;
        b->pps_tries++;
        return kBattmgrReqBytes;
    }
    if (b->cursor == kNoCycle || b->cursor >= BmFields) return 0;
    putHeader(out, kFields[b->cursor].opcode);
    put32(out + 12, 0u);
    put32(out + 16, kFields[b->cursor].property);
    put32(out + 20, 0u);
    b->in_flight = 1;
    return kBattmgrReqBytes;
}

void bmTimeout(IcelandBattmgr *b) {
    if (b->limit_in_flight) {
        b->limit_in_flight = 0;
        b->limit_result = -60;
        b->timeouts++;
        return;
    }
    if (b->oem_in_flight_prop) {
        iceland_power_log("[battery] SOCCP OEM set prop=0x%x val=%u timeout\n",
                          b->oem_in_flight_prop, b->oem_in_flight_val);
        if (b->oem_in_flight_prop == kOemPropPdVolt) __atomic_store_n(&gLastPdRc, -60, __ATOMIC_RELEASE);
        else if (b->oem_in_flight_prop == kOemPropFccUa) __atomic_store_n(&gLastFccRc, -60, __ATOMIC_RELEASE);
        else if (b->oem_in_flight_prop == kOemPropPpsVoltMv || b->oem_in_flight_prop == kOemPropPpsCurrMa)
            __atomic_store_n(&gLastPpsRc, -60, __ATOMIC_RELEASE);
        else if (b->oem_in_flight_prop == kOemPropVoocPhyEn) __atomic_store_n(&gLastVoocRc, -60, __ATOMIC_RELEASE);
        if (b->oem_in_flight_ext) {
            __atomic_store_n(&gExtOemRc, -60, __ATOMIC_RELEASE);
            __atomic_store_n(&gExtOemPending, 0u, __ATOMIC_RELEASE);
            __atomic_fetch_add(&gExtOemDoneSeq, 1u, __ATOMIC_ACQ_REL);
            b->oem_in_flight_ext = 0u;
        }
        b->oem_in_flight_prop = 0;
        b->oem_in_flight_val = 0;
        b->timeouts++;
        return;
    }
    if (b->cursor == kNoCycle || !b->in_flight) return;
    b->timeouts++;
    b->valid &= ~(1u << b->cursor);
    bmAdvance(b);
    bmFinish(b);
}

enum { BmIgnored = 0, BmAnswer = 1, BmCycleDone = 2, BmNotified = 3, BmEnabled = 4 };

int bmReceive(IcelandBattmgr *b, const uint8_t *data, uint32_t length) {
    if (length < 12u || le32(data) != kBattmgrOwner) { b->ignored++; return BmIgnored; }
    const uint32_t type = le32(data + 4), opcode = le32(data + 8);
    if (opcode == kBattmgrOpNotify) {
        b->notifications++;
        if (type == kBattmgrTypeNotif && length >= 16u) {
            const uint8_t code = data[12];
            if (code == 0x50u) {
                const uint64_t now = battNowMs();
                b->otg_sourcing = 1u;
                b->otg_sourcing_ms = now;
                b->otg_notif_mask |= 1u;
                b->valid &= ~(1u << BmOplusCid);
                b->otg_eval_due_ms = now;
                __atomic_store_n(&gOtgState, 1, __ATOMIC_RELEASE);
                iceland_power_log("[battery] SOCCP OTG notify 0x50 (enable)\n");
            } else if (code == 0x51u) {
                b->otg_sourcing = 0u;
                b->otg_sourcing_ms = 0ULL;
                b->otg_notif_mask |= 2u;
                b->valid &= ~(1u << BmOplusCid);
                b->otg_eval_due_ms = battNowMs();
                __atomic_store_n(&gOtgState, 0, __ATOMIC_RELEASE);
                iceland_power_log("[battery] SOCCP OTG notify 0x51 (disable)\n");
            } else if (code == 0x53u) {
                b->otg_notif_mask |= 4u;
                b->valid &= ~(1u << BmOplusCid);
                b->otg_eval_due_ms = battNowMs() + 250ULL;
                iceland_power_log("[battery] SOCCP cable notify 0x53\n");
            }
        }
        bmRefresh(b, 0);
        return BmNotified;
    }
    if (type != kBattmgrTypeReq) { b->ignored++; return BmIgnored; }
    if (opcode == kBattmgrOpEnable) { b->enabled = 1; return BmEnabled; }
    if (opcode == kBattmgrOpOemSet) {
        if (!b->oem_in_flight_prop || length < 16u) {
            b->ignored++;
            return BmIgnored;
        }
        const int32_t rc = (length >= 24u) ? (int32_t)le32(data + 20) : (int32_t)le32(data + 12);
        iceland_power_log("[battery] SOCCP OEM set prop=0x%x val=%u rc=%d\n",
                          b->oem_in_flight_prop, b->oem_in_flight_val, rc);
        if (b->oem_in_flight_prop == kOemPropPdVolt) __atomic_store_n(&gLastPdRc, rc, __ATOMIC_RELEASE);
        else if (b->oem_in_flight_prop == kOemPropFccUa) __atomic_store_n(&gLastFccRc, rc, __ATOMIC_RELEASE);
        else if (b->oem_in_flight_prop == kOemPropPpsVoltMv || b->oem_in_flight_prop == kOemPropPpsCurrMa)
            __atomic_store_n(&gLastPpsRc, rc, __ATOMIC_RELEASE);
        else if (b->oem_in_flight_prop == kOemPropVoocPhyEn) __atomic_store_n(&gLastVoocRc, rc, __ATOMIC_RELEASE);
        if (rc == 0) {
            b->oem_sets++;
            __atomic_store_n(&gOemSetsTotal, b->oem_sets, __ATOMIC_RELEASE);
            if (b->oem_in_flight_prop == kOemPropOtgBoostEn) {
                b->otg_boost_on = b->oem_in_flight_val ? 1u : 0u;
                __atomic_store_n(&gOtgBoostState, (int32_t)b->otg_boost_on, __ATOMIC_RELEASE);
            } else if (b->oem_in_flight_prop == kOemPropOtgSwitch && b->oem_in_flight_val == 0u) {
                __atomic_store_n(&gOtgState, 0, __ATOMIC_RELEASE);
            } else if (b->oem_in_flight_prop == kOemPropChgEn) {
                b->chg_en_done = 1u;
                b->chg_stopped = (b->oem_in_flight_val == 0u) ? 1u : 0u;
            }
        } else if (b->oem_in_flight_prop == kOemPropOtgBoostEn && b->oem_in_flight_val != 0u) {
            b->otg_refused = 1u;
        }
        if (b->oem_in_flight_ext) {
            __atomic_store_n(&gExtOemRc, rc, __ATOMIC_RELEASE);
            __atomic_store_n(&gExtOemPending, 0u, __ATOMIC_RELEASE);
            __atomic_fetch_add(&gExtOemDoneSeq, 1u, __ATOMIC_ACQ_REL);
            b->oem_in_flight_ext = 0u;
        }
        b->oem_in_flight_prop = 0;
        b->oem_in_flight_val = 0;
        bmRefresh(b, 0);
        return BmAnswer;
    }
    if (opcode == kBattmgrOpUsbSet) {
        if (!b->limit_in_flight || length < 24u || le32(data + 12) != 5u) {
            b->ignored++;
            return BmIgnored;
        }
        b->limit_result = (int32_t)le32(data + 20);
        if (!b->limit_result) b->limit_sets++;
        b->limit_in_flight = 0;
        bmRefresh(b, 0);
        return BmAnswer;
    }
    if (b->cursor == kNoCycle || b->cursor >= BmFields || !b->in_flight || length < 24u) {
        b->ignored++;
        return BmIgnored;
    }
    const uint32_t prop = le32(data + 12), val = le32(data + 16), res = le32(data + 20);
    if (opcode != kFields[b->cursor].opcode || prop != kFields[b->cursor].property) {
        b->ignored++;
        return BmIgnored;
    }
    b->responses++;
    if (res) {
        b->errors++;
        b->valid &= ~(1u << b->cursor);
    } else {
        b->value[b->cursor] = (int32_t)val;
        b->valid |= (1u << b->cursor);
        b->charge_known |= (1u << b->cursor) & ((1u << BmStatus) | (1u << BmUsbOnline));
    }
    bmAdvance(b);
    return bmFinish(b) ? BmCycleDone : BmAnswer;
}

uint32_t usbFamilyCode(int type) {
    switch (type) {
    case 1: return 0xe0004000u; // SDP
    case 2: return 0xe0004004u; // DCP
    case 3: return 0xe0004005u; // CDP
    case 5: return 0xe0004009u; // Type-C
    case 6: case 7: case 8: case 9: case 10: case 11: case 13: case 14: return 0xe000400au; // USB-PD / PPS / PD_SVOOC
    default: return 0xe0004007u;
    }
}

void bmSnapshot(const IcelandBattmgr *b, BatterySnapshot *s) {
    memset(s, 0, sizeof(*s));
    auto has = [&](BmField f) -> bool { return (((b->valid | b->charge_known) >> f) & 1u) != 0u; };
    auto val = [&](BmField f) -> int32_t { return b->value[f]; };

    const int status = has(BmStatus) ? val(BmStatus) : 0;
    const bool ownBus = (&iceland_usb_sourcing_vbus && iceland_usb_sourcing_vbus()) || (b->otg_boost_on != 0u);
    s->present = has(BmPresent) ? (val(BmPresent) != 0) : has(BmCapacity);
    s->external_known = has(BmUsbOnline);
    s->status_known = has(BmStatus);
    s->external = !ownBus && has(BmUsbOnline) && (val(BmUsbOnline) != 0);

    int pct = has(BmCapacity) ? (val(BmCapacity) + 50) / 100 : 0;
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    s->percent = pct;
    s->charge_known = has(BmCapacity);
    s->charging = s->external && (status == 1);
    s->fully_charged = s->external && (status == 4 || s->percent == 100);
    s->critical = s->present && s->external_known && !s->external && s->percent <= 2;
    s->voltage_mv = has(BmVoltage) ? (val(BmVoltage) / 1000) : 0;
    s->current_ma = has(BmCurrent) ? (-val(BmCurrent) / 1000) : 0;

    if (has(BmTemperature)) {
        int32_t t = val(BmTemperature);
        // Handle both centi-Celsius (e.g. 3150 = 31.5C) and deci-Celsius (e.g. 315 = 31.5C).
        if (t > -400 && t < 900 && t != 0) t *= 10;
        if (t >= -4000 && t <= 9000) {
            s->temperature_valid = 1;
            s->temperature = t;
        }
    }
    s->raw_mah = has(BmChargeCounter) ? (val(BmChargeCounter) / 1000) : 0;
    s->full_mah = has(BmFull) ? (val(BmFull) / 1000) : 0;
    s->design_mah = has(BmDesign) ? (val(BmDesign) / 1000) : 0;
    // OPD2513 uses an external Oplus fuel gauge; SOCCP BATTMGR often reports 0 for Full/Design,
    // which makes macOS Battery Health compute 0%. Fall back to OPD2513 rated 12140 mAh (100% health).
    if (s->design_mah < 5000 || s->design_mah > 20000) s->design_mah = 12140;
    if (s->full_mah < 5000 || s->full_mah > 20000) s->full_mah = s->design_mah;
    if (s->raw_mah <= 0 && s->percent > 0) s->raw_mah = (s->full_mah * s->percent) / 100;
    s->cycles = has(BmCycles) ? val(BmCycles) : 0;
    s->time_to_empty_min = (has(BmTimeToEmpty) && val(BmTimeToEmpty) > 0 && val(BmTimeToEmpty) < 100 * 3600)
        ? (val(BmTimeToEmpty) / 60) : -1;
    s->time_to_full_min = (has(BmTimeToFull) && val(BmTimeToFull) > 0 && val(BmTimeToFull) < 100 * 3600)
        ? (val(BmTimeToFull) / 60) : -1;

    s->usb_type = bmEffectivePort(b);
    s->usb_icl_ma = has(BmUsbInputLimit) ? (val(BmUsbInputLimit) / 1000) : 0;
    s->usb_max_ma = has(BmUsbCurrentMax) ? (val(BmUsbCurrentMax) / 1000) : 0;
    s->oplus_chg_type  = has(BmOplusChgType)  ? val(BmOplusChgType)  : -1;
    s->oplus_pd_active = has(BmOplusPdActive) ? val(BmOplusPdActive) : -1;
    s->oplus_pd_svooc  = has(BmOplusPdSvooc)  ? val(BmOplusPdSvooc)  : -1;

    if (s->external) {
        s->adapter_family = usbFamilyCode(s->usb_type);
        int vNow = has(BmUsbVoltage) ? (val(BmUsbVoltage) / 1000) : 0;
        int vMax = has(BmUsbVoltageMax) ? (val(BmUsbVoltageMax) / 1000) : 0;
        s->adapter_mv = (vNow > 1000) ? vNow : vMax;
        int iNow = has(BmUsbCurrent) ? (val(BmUsbCurrent) / 1000) : 0;
        if (iNow < 0) iNow = -iNow;
        int iMax = s->usb_max_ma > 0 ? s->usb_max_ma : s->usb_icl_ma;
        s->adapter_ma = (iMax > iNow) ? iMax : iNow;
        if (s->adapter_mv < 0) s->adapter_mv = 0;
        if (s->adapter_ma < 0) s->adapter_ma = 0;
        s->adapter_watts = (int)(((int64_t)s->adapter_mv * s->adapter_ma + 500000) / 1000000);
    }
}

struct Win { IOMemoryMap *map = nullptr; volatile uint8_t *va = nullptr; };
bool mapWin(Win &w, uint64_t base, uint64_t size) {
    IODeviceMemory *m = IODeviceMemory::withRange(base, size);
    w.map = m ? m->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (m) m->release();
    w.va = w.map ? reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress()) : nullptr;
    return w.va != nullptr;
}
inline uint32_t rd32(const Win &w, uint64_t off) { return *reinterpret_cast<volatile uint32_t *>(w.va + off); }
inline void wr32(const Win &w, uint64_t off, uint32_t v) {
    *reinterpret_cast<volatile uint32_t *>(w.va + off) = v;
    __asm__ volatile("dsb sy" ::: "memory");
}
}  // namespace

class AppleSmartBatteryBank : public IOService {
    OSDeclareDefaultStructors(AppleSmartBatteryBank)
public:
    bool published = false;
    void updateBank(OSDictionary *bdata, const char *serial) {
        if (OSNumber *id = OSNumber::withNumber(0ULL, 32)) {
            setProperty("ID", id);
            setProperty("Index", id);
            id->release();
        }
        if (serial) {
            setProperty("Battery Serial", serial);
            setProperty("Serial", serial);
        }
        if (bdata) setProperty("BatteryData", bdata);
        if (!published) {
            published = true;
            registerService();
        }
    }
};

OSDefineMetaClassAndStructors(AppleSmartBatteryBank, IOService)

class AppleSmartBatteryPack : public IOService {
    OSDeclareDefaultStructors(AppleSmartBatteryPack)
public:
    bool published = false;
    AppleSmartBatteryBank *bank = nullptr;
    void updatePack(OSDictionary *bdata, const char *serial) {
        if (OSNumber *id = OSNumber::withNumber(0ULL, 32)) {
            setProperty("ID", id);
            id->release();
        }
        if (serial) {
            setProperty("Battery Serial", serial);
            setProperty("Serial", serial);
        }
        if (bdata) setProperty("BatteryData", bdata);
        // Attach and populate AppleSmartBatteryBank[0] BEFORE publishing AppleSmartBatteryPack
        // so macOS 27.3 powerd immediately finds bank[0] when reading pack/bank battery data.
        if (!bank) {
            bank = OSTypeAlloc(AppleSmartBatteryBank);
            if (bank && (!bank->init() || !bank->attach(this))) {
                bank->release();
                bank = nullptr;
            }
        }
        if (bank) bank->updateBank(bdata, serial);
        if (!published) {
            published = true;
            registerService();
        }
    }
};

OSDefineMetaClassAndStructors(AppleSmartBatteryPack, IOService)

class AppleSmartBattery : public IOPMPowerSource {
    OSDeclareDefaultStructors(AppleSmartBattery)
    bool published = false;
    AppleSmartBatteryPack *pack = nullptr;

    void setNum(const char *key, int64_t value) {
        const OSSymbol *sym = OSSymbol::withCString(key);
        OSNumber *n = OSNumber::withNumber((unsigned long long)value, 32);
        if (sym && n) setPSProperty(sym, n);
        OSSafeReleaseNULL(n);
        OSSafeReleaseNULL(sym);
    }
    void setFlag(const char *key, bool value) {
        const OSSymbol *sym = OSSymbol::withCString(key);
        if (sym) setPSProperty(sym, value ? kOSBooleanTrue : kOSBooleanFalse);
        OSSafeReleaseNULL(sym);
    }
    void setStr(const char *key, const char *value) {
        const OSSymbol *sym = OSSymbol::withCString(key);
        OSString *str = OSString::withCString(value);
        if (sym && str) setPSProperty(sym, str);
        OSSafeReleaseNULL(str);
        OSSafeReleaseNULL(sym);
    }

public:
    void applySnapshot(const BatterySnapshot &s) {
        setBatteryInstalled(s.present != 0);
        if (s.external_known) {
            setExternalConnected(s.external != 0);
            setExternalChargeCapable(s.external != 0);
            setFlag("AppleRawExternalConnected", s.external != 0);
        }
        IcelandSuperVoocTelemetry sv = {};
        const bool hasSv = (iceland_supervooc_get_telemetry && iceland_supervooc_get_telemetry(&sv) == 0);
        const bool svCpActive = hasSv && (sv.active_mode >= 2u) && (sv.vbus_mv > 4200);
        if (s.external_known && s.status_known) {
            setIsCharging((s.charging != 0) || svCpActive);
            setFlag("FullyCharged", s.fully_charged != 0);
        }
        setAtCriticalLevel(s.critical != 0);
        const unsigned pct = (unsigned)(s.percent < 0 ? 0 : (s.percent > 100 ? 100 : s.percent));
        const unsigned fullMah = (unsigned)(s.full_mah > 0 ? s.full_mah : 12140);
        const unsigned designMah = (unsigned)(s.design_mah > 0 ? s.design_mah : fullMah);
        const unsigned curMah = (unsigned)(((uint64_t)fullMah * pct + 50u) / 100u);
        const unsigned vmv = (unsigned)(s.voltage_mv > 0 ? s.voltage_mv : 3800);
        // Apple Silicon AppleSmartBattery contract: CurrentCapacity/MaxCapacity in %,
        // NominalChargeCapacity/AppleRawMaxCapacity/DesignCapacity in mAh, plus BatteryData.
        setCurrentCapacity(pct);
        setMaxCapacity(100);
        setVoltage(vmv);
        setAmperage(s.current_ma);
        setNum("InstantAmperage", s.current_ma);
        const unsigned cyc = (unsigned)(s.cycles > 0 ? s.cycles : 1);
        setCycleCount(cyc);
        setNum("DesignCycleCount9C", 1000);
        setTimeRemaining(s.charging ? (s.time_to_full_min >= 0 ? s.time_to_full_min : 0xffff)
                                    : (s.time_to_empty_min >= 0 ? s.time_to_empty_min : 0xffff));
        if (s.temperature_valid) setNum("Temperature", s.temperature);
        setNum("AppleRawCurrentCapacity", s.raw_mah > 0 ? s.raw_mah : (int64_t)curMah);
        setNum("AppleRawMaxCapacity", fullMah);
        setNum("NominalChargeCapacity", fullMah);
        setNum("DesignCapacity", designMah);
        setNum("PermanentFailureStatus", 0);
        setNum("MaximumCapacityPercent", 100);
        setNum("AvgTimeToEmpty", s.time_to_empty_min >= 0 ? s.time_to_empty_min : 65535);
        setNum("AvgTimeToFull", s.time_to_full_min >= 0 ? s.time_to_full_min : 65535);
        setStr("BatteryHealth", "Good");
        setStr("Serial", "OPD2513BATT0001");
        setStr("Battery Serial", "OPD2513BATT0001");
        setStr("DeviceName", "OPD2513-12140");

        OSDictionary *bdata = OSDictionary::withCapacity(14);
        if (bdata) {
            auto putN = [&](const char *k, uint64_t v) {
                if (OSNumber *n = OSNumber::withNumber(v, 32)) { bdata->setObject(k, n); n->release(); }
            };
            auto putS = [&](const char *k, const char *v) {
                if (OSString *str = OSString::withCString(v)) { bdata->setObject(k, str); str->release(); }
            };
            putS("Serial", "OPD2513BATT0001");
            putS("Battery Serial", "OPD2513BATT0001");
            putN("DesignCapacity", designMah);
            putN("AppleRawMaxCapacity", fullMah);
            putN("NominalChargeCapacity", fullMah);
            putN("CycleCount", cyc);
            putN("StateOfCharge", pct);
            putN("Voltage", vmv);
            putN("ManufactureDate", 0x5b61u);
            putN("Flags", 0u);
            if (OSArray *qmax = OSArray::withCapacity(1)) {
                if (OSNumber *n = OSNumber::withNumber(designMah, 32)) { qmax->setObject(n); n->release(); }
                bdata->setObject("Qmax", qmax);
                qmax->release();
            }
            if (OSArray *cells = OSArray::withCapacity(1)) {
                if (OSNumber *n = OSNumber::withNumber(vmv, 32)) { cells->setObject(n); n->release(); }
                bdata->setObject("CellVoltage", cells);
                cells->release();
            }
            const OSSymbol *bk = OSSymbol::withCString("BatteryData");
            if (bk) setPSProperty(bk, bdata);
            OSSafeReleaseNULL(bk);
            if (!pack) {
                pack = OSTypeAlloc(AppleSmartBatteryPack);
                if (pack && (!pack->init() || !pack->attach(this))) {
                    pack->release();
                    pack = nullptr;
                }
            }
            if (pack) pack->updatePack(bdata, "OPD2513BATT0001");
            bdata->release();
        }

        OSDictionary *adapter = OSDictionary::withCapacity(5);
        if (adapter) {
            OSNumber *fam = OSNumber::withNumber(s.adapter_family, 32);
            if (fam) { adapter->setObject(kIOPMPSAdapterDetailsFamilyKey, fam); fam->release(); }
            if (s.external) {
                int repW  = s.adapter_watts;
                int repMv = s.adapter_mv;
                int repMa = s.adapter_ma;
                if (svCpActive) {
                    const int totIbus = sv.ibus_ma + sv.slave_ibus_ma;
                    if (sv.vbus_mv > 0) repMv = sv.vbus_mv;
                    if (totIbus > 0) repMa = totIbus;
                    if (sv.watts > repW) repW = sv.watts;
                }
                OSNumber *w  = OSNumber::withNumber((unsigned long long)repW, 32);
                OSNumber *mv = OSNumber::withNumber((unsigned long long)repMv, 32);
                OSNumber *ma = OSNumber::withNumber((unsigned long long)repMa, 32);
                if (w)  { adapter->setObject(kIOPMPSAdapterDetailsWattsKey, w); w->release(); }
                if (mv) { adapter->setObject(kIOPMPSAdapterDetailsVoltage, mv); mv->release(); }
                if (ma) { adapter->setObject(kIOPMPSAdapterDetailsAmperageKey, ma); ma->release(); }
            }
            const OSSymbol *k = OSSymbol::withCString(kIOPMPSAdapterDetailsKey);
            if (k) setPSProperty(k, adapter);
            OSSafeReleaseNULL(k);
            adapter->release();
        }

        setNum("SoccpUsbType", s.usb_type);
        setNum("SoccpOplusChgType", s.oplus_chg_type);
        setNum("SoccpPdActive", s.oplus_pd_active);
        setNum("SoccpIsPdSvooc", s.oplus_pd_svooc);
        setNum("SoccpOemSets", __atomic_load_n(&gOemSetsTotal, __ATOMIC_ACQUIRE));
        setNum("SoccpPdRc", __atomic_load_n(&gLastPdRc, __ATOMIC_ACQUIRE));
        setNum("SoccpFccRc", __atomic_load_n(&gLastFccRc, __ATOMIC_ACQUIRE));
        setNum("SoccpPpsRc", __atomic_load_n(&gLastPpsRc, __ATOMIC_ACQUIRE));
        setNum("SoccpVoocEnRc", __atomic_load_n(&gLastVoocRc, __ATOMIC_ACQUIRE));

        if (hasSv) {
            setNum("SuperVOOCMasterId", sv.master_id);
            setNum("SuperVOOCSlaveId", sv.slave_id);
            setNum("SuperVOOCVbusMv", sv.vbus_mv);
            setNum("SuperVOOCVbatMv", sv.vbat_mv);
            setNum("SuperVOOCVacMv", sv.vac_mv);
            setNum("SuperVOOCIbusMa", sv.ibus_ma + sv.slave_ibus_ma);
            setNum("SuperVOOCMode", sv.active_mode);
            setNum("SuperVOOCStage", sv.stage);
            setNum("SuperVOOCAdapterId", sv.adapter_id);
            setNum("SuperVOOCVoocHead", sv.vooc_head);
            setNum("SuperVOOCCurrLevel", sv.curr_level);
            setNum("SuperVOOCTxCount", sv.tx_count);
            setNum("SuperVOOCRxCount", sv.rx_count);
            setNum("SuperVOOCWatts", sv.watts);
            setNum("SuperVOOCWcdOk", sv.wcd_ok);
            setNum("SuperVOOCWcdEn", sv.wcd_en);
            setNum("SuperVOOCWcdSel0", sv.wcd_sel0);
            setNum("SuperVOOCHsRx", sv.hs_rx);
            setNum("SuperVOOCHsFlag", sv.hs_flag);
            setNum("SuperVOOCVoocEnRc", sv.vooc_en_rc);
            setNum("SuperVOOCHsHits", sv.hs_hits);
            setNum("SuperVOOCBusClkMask", sv.bus_clk_mask);
            setNum("SuperVOOCBusReadyMask", sv.bus_ready_mask);
            setNum("SuperVOOCSlaveCfg", sv.slave_cfg);
            setNum("SuperVOOCWcdCfg", sv.wcd_cfg);
            setNum("SuperVOOCSlaveErr", sv.slave_err);
            setNum("SuperVOOCWcdErr", sv.wcd_err);
        }

        updateHwTelemetry();
        if (!published) {
            published = true;
            registerService();
        }
        updateStatus();
    }

    void updateHwTelemetry() {
        auto putU32 = [&](const char *k, uint32_t v) {
            this->setProperty(k, (unsigned long long)v, 32);
        };
        auto putI32 = [&](const char *k, int32_t v) {
            this->setProperty(k, (unsigned long long)(int64_t)v, 32);
        };
        if (&iceland_cpu_telemetry) {
            uint32_t ct[8] = {};
            iceland_cpu_telemetry(ct);
            putU32("CpuMMHz",       ct[0]);
            putU32("CpuMMaxMHz",    ct[1]);
            putU32("CpuMUtilPct",   ct[2]);
            putI32("CpuMTempDeciC", (int32_t)ct[3]);
            putU32("CpuPMHz",       ct[4]);
            putU32("CpuPMaxMHz",    ct[5]);
            putU32("CpuPUtilPct",   ct[6]);
            putI32("CpuPTempDeciC", (int32_t)ct[7]);
        }
        if (&iceland_gpu_telemetry) {
            uint32_t gt[6] = {};
            iceland_gpu_telemetry(gt);
            putU32("GpuMHz",       gt[0]);
            putU32("GpuMaxMHz",    gt[1]);
            putU32("GpuBusyPct",   gt[2]);
            putI32("GpuTempDeciC", (int32_t)gt[3]);
            putU32("GpuPerfLevel", gt[4]);
            putU32("GpuBwLevel",   gt[5]);
        }
        if (&iceland_video_telemetry) {
            uint32_t vt[8] = {};
            iceland_video_telemetry(vt);
            putU32("VpuReady",      vt[0]);
            putU32("VpuActive",     vt[1]);
            putU32("VpuMHz",        vt[2]);
            putU32("VpuSessions",   vt[3]);
            putU32("VpuFrames",     vt[4]);
            putU32("VpuSuspends",   vt[5]);
            putU32("VpuResolution", vt[6]);
            putU32("VpuErrors",     vt[7]);
        }
    }
};

OSDefineMetaClassAndStructors(AppleSmartBattery, IOPMPowerSource)

namespace {

struct BattWorkerCtx {
    static constexpr uint32_t kUcsiQSlots = 8u;
    Win smemW, mutexW, ipccW;
    QcomSmem smem;
    QcomSmemPartition part;
    QcomGlink glink;
    QcomGlinkChannel *ch = nullptr;
    uint8_t *storage = nullptr;
    IcelandBattmgr bm;
    AppleSmartBattery *svc = nullptr;
    bool chUp = false;
    bool panEnabled = false;
    bool livePublished = false;
    uint64_t lastReqMs = 0;
    uint64_t lastRefreshMs = 0;
    uint64_t lastUcsiTickMs = 0;
    uint32_t rxPackets = 0;
    uint32_t ucsiRxCnt = 0;
    uint32_t panRxCnt = 0;
    int lastExt = -1;
    uint32_t ucsiQHead = 0;
    uint32_t ucsiQTail = 0;
    uint32_t ucsiQCount = 0;
    uint32_t ucsiQLen[kUcsiQSlots];
    uint8_t ucsiQ[kUcsiQSlots][600];
    uint8_t ucsiScratch[600];
};

uint64_t nowMs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ULL;
}

void kickSoccp(void *arg) {
    BattWorkerCtx *c = static_cast<BattWorkerCtx *>(arg);
    if (c && c->ipccW.va) {
        wr32(c->ipccW, 0x000cu, (kSoccpIpccCli << 16) | kSoccpIpccSig);
    }
}

bool acquireSmemLock(Win &mutexW) {
    if (!mutexW.va) return false;
    for (unsigned t = 0; t < 2000u; ++t) {
        wr32(mutexW, 0, 1u);
        if (rd32(mutexW, 0) == 1u) return true;
        IODelay(10);
    }
    return false;
}

void enqueueUcsi(BattWorkerCtx *c, const uint8_t *msg, uint32_t len) {
    if (!c || !msg || !len || len > sizeof(c->ucsiScratch)) return;
    // Coalesce consecutive duplicate 12-byte UCSI READ requests (kUcsiOpRead = 0x11) so bursts of Notify never overflow.
    if (len == 12u && c->ucsiQCount > 0u) {
        const uint32_t lastIdx = (c->ucsiQTail + BattWorkerCtx::kUcsiQSlots - 1u) % BattWorkerCtx::kUcsiQSlots;
        if (c->ucsiQLen[lastIdx] == 12u && memcmp(c->ucsiQ[lastIdx], msg, 12u) == 0) return;
    }
    if (c->ucsiQCount >= BattWorkerCtx::kUcsiQSlots) {
        iceland_power_log("[battery] UCSI tx queue full (drop len=%u)\n", len);
        return;
    }
    memcpy(c->ucsiQ[c->ucsiQTail], msg, len);
    c->ucsiQLen[c->ucsiQTail] = len;
    c->ucsiQTail = (c->ucsiQTail + 1u) % BattWorkerCtx::kUcsiQSlots;
    c->ucsiQCount++;
}

void trySendUcsi(BattWorkerCtx *c) {
    if (!c || !c->chUp) return;
    while (c->ucsiQCount > 0u) {
        const uint32_t idx = c->ucsiQHead;
        const uint32_t len = c->ucsiQLen[idx];
        int rc = qcom_glink_send(&c->glink, c->ch, c->ucsiQ[idx], len);
        if (rc == QcomGlinkOk) {
            c->ucsiQHead = (idx + 1u) % BattWorkerCtx::kUcsiQSlots;
            c->ucsiQCount--;
        } else if (rc == QcomGlinkAgain) {
            break;
        } else {
            iceland_power_log("[battery] UCSI send err rc=%d len=%u\n", rc, len);
            c->ucsiQHead = (idx + 1u) % BattWorkerCtx::kUcsiQSlots;
            c->ucsiQCount--;
            break;
        }
    }
}

void onSoccpState(void *arg, QcomGlinkChannel *, int up) {
    BattWorkerCtx *c = static_cast<BattWorkerCtx *>(arg);
    if (!c) return;
    c->chUp = (up != 0);
    iceland_power_log("[battery] SOCCP PMIC_RTR_SOCCP_APPS channel %s\n", up ? "UP" : "DOWN");
    if (up) {
        bmInit(&c->bm);
        c->ucsiQHead = c->ucsiQTail = c->ucsiQCount = 0;
        c->panEnabled = false;
        uint8_t en[kBattmgrEnableBytes];
        (void)qcom_glink_send(&c->glink, c->ch, en, bmEnableReq(en));
        // Subscribe to SOCCP BATTMGR type=2 notifications (0x50 OTG enable, 0x51 disable, 0x53 cable),
        // unconditionally clear any latched OTG boost/switch from a prior session (0x13=0, 0x0d=0),
        // then enable OPLUS_OTG_AP_ENABLE (0x0c=1) for clean Type-C OTG detection.
        c->bm.notif_sub_due = 1u;
        c->bm.otg_release_due = 3u;
        c->bm.otg_released = 1u;
        c->bm.otg_ap_en_due = 1u;
        bmRefresh(&c->bm, 1);
        c->lastRefreshMs = nowMs();
        if (&qcom_ucsi_start) {
            uint32_t un = qcom_ucsi_start(c->ucsiScratch);
            enqueueUcsi(c, c->ucsiScratch, un);
            trySendUcsi(c);
        }
        if (&iceland_dp_pan_on && iceland_dp_pan_on) {
            const uint32_t panEn[6] = { 32780u, 1u, 0x15u, 0x10u, 0u, 0u };
            enqueueUcsi(c, reinterpret_cast<const uint8_t *>(panEn), sizeof(panEn));
            trySendUcsi(c);
            c->panEnabled = true;
            iceland_power_log("[battery] PAN altmode enable (owner 32780, op 0x15, cmd 0x10) queued\n");
        }
    }
}

void publishLive(BattWorkerCtx *c) {
    if (!c) return;
    BatterySnapshot s = {};
    bmSnapshot(&c->bm, &s);
    if (s.external_known && s.external != c->lastExt) {
        c->lastExt = s.external;
        if (&qcom_dwc3_vbus) qcom_dwc3_vbus(s.external);
    }
    if (s.charge_known) {
        __atomic_store_n(&gLiveSoc, s.percent, __ATOMIC_RELEASE);
        __atomic_store_n(&gLiveVbatMv, s.voltage_mv, __ATOMIC_RELEASE);
        __atomic_store_n(&gLiveIbatMa, s.current_ma, __ATOMIC_RELEASE);
        __atomic_store_n(&gLiveTempC, s.temperature_valid ? (s.temperature / 100) : 25, __ATOMIC_RELEASE);
        __atomic_store_n(&gLiveTempDeciC, s.temperature_valid ? (s.temperature / 10) : 250, __ATOMIC_RELEASE);
        __atomic_store_n(&gLiveUsbType, s.external ? s.usb_type : 0, __ATOMIC_RELEASE);
        __atomic_store_n(&gLiveVbusMv, s.external ? s.adapter_mv : 0, __ATOMIC_RELEASE);
        __atomic_store_n(&gLivePdSvooc, (s.external && s.oplus_pd_svooc > 0) ? 1 : 0, __ATOMIC_RELEASE);
    }
    if (c->svc && s.charge_known) {
        c->svc->applySnapshot(s);
        c->livePublished = true;
    }
    const int cid = ((c->bm.valid >> BmOplusCid) & 1u) ? c->bm.value[BmOplusCid] : -1;
    iceland_power_log("[battery] SOCCP live: %d%% %dmV %dmA temp=%d.%dC(ok=%d) ext=%d chg=%d cid=%d otg=(src=%u boost=%u n=0x%x) usb(t=%d oc=%d pd=%d psv=%d %dmV/%dmA icl=%d max=%d %dW) (resp=%u err=%u to=%u lim=%u)\n",
                      s.percent, s.voltage_mv, s.current_ma,
                      s.temperature / 100, (s.temperature < 0 ? -s.temperature : s.temperature) % 100 / 10,
                      s.temperature_valid, s.external, s.charging, cid,
                      (unsigned)c->bm.otg_sourcing, (unsigned)c->bm.otg_boost_on, (unsigned)c->bm.otg_notif_mask,
                      s.usb_type, s.oplus_chg_type, s.oplus_pd_active, s.oplus_pd_svooc,
                      s.adapter_mv, s.adapter_ma, s.usb_icl_ma, s.usb_max_ma, s.adapter_watts,
                      c->bm.responses, c->bm.errors, c->bm.timeouts, c->bm.limit_sets);
}

void onSoccpRx(void *arg, QcomGlinkChannel *, const uint8_t *data, uint32_t len) {
    BattWorkerCtx *c = static_cast<BattWorkerCtx *>(arg);
    if (!c) return;
    c->rxPackets++;
    if (data && len >= 12u) {
        uint32_t owner = 0;
        memcpy(&owner, data, sizeof(owner));
        if (owner == 32780u) {
            c->panRxCnt++;
            uint32_t op = 0;
            memcpy(&op, data + 8, 4);
            if (c->panRxCnt <= 32u) {
                uint32_t w3 = 0, w4 = 0, w5 = 0;
                if (len >= 16u) memcpy(&w3, data + 12, 4);
                if (len >= 20u) memcpy(&w4, data + 16, 4);
                if (len >= 24u) memcpy(&w5, data + 20, 4);
                iceland_power_log("[battery] PAN rx#%u len=%u op=0x%x w3=0x%x w4=0x%x w5=0x%x dp_on=%u\n",
                                  c->panRxCnt, len, op, w3, w4, w5,
                                  (&iceland_dp_pan_on && iceland_dp_pan_on) ? 1u : 0u);
            }
            if (&iceland_dp_pan_on && iceland_dp_pan_on) {
                if (&iceland_dp_pan) {
                    iceland_dp_pan(data, len);
                }
                if ((op & 0xffu) == 0x16u && len >= 28u) {
                    const uint32_t ack[6] = { 32780u, 1u, 0x15u, 0x11u, data[12], 0u };
                    enqueueUcsi(c, reinterpret_cast<const uint8_t *>(ack), sizeof(ack));
                    trySendUcsi(c);
                }
            }
            return;
        }
        if (owner == 32779u && &qcom_ucsi_receive) {
            c->ucsiRxCnt++;
            uint32_t op = 0, w3 = 0, w4 = 0;
            memcpy(&op, data + 8, 4);
            if (len >= 20u) { memcpy(&w3, data + 12, 4); memcpy(&w4, data + 16, 4); }
            uint32_t un = qcom_ucsi_receive(data, len, c->ucsiScratch);
            if (un) {
                enqueueUcsi(c, c->ucsiScratch, un);
                trySendUcsi(c);
            }
            if (c->ucsiRxCnt <= 24u) {
                iceland_power_log("[battery] UCSI rx#%u len=%u op=0x%x w3=0x%x cci=0x%x -> tx=%u(q=%u)\n",
                                  c->ucsiRxCnt, len, op, w3, w4, un, c->ucsiQCount);
            }
            return;
        }
    }
    int res = bmReceive(&c->bm, data, len);
    if (res == BmCycleDone) {
        publishLive(c);
    }
}

void batteryWorker(void *arg, wait_result_t) {
    const unsigned mode = static_cast<unsigned>(reinterpret_cast<uintptr_t>(arg));
    IOSleep(2000);

    BattWorkerCtx *c = static_cast<BattWorkerCtx *>(IOMalloc(sizeof(BattWorkerCtx)));
    if (!c) {
        iceland_power_log("[battery] OOM\n");
        thread_terminate(current_thread());
        return;
    }
    memset(c, 0, sizeof(*c));
    bmInit(&c->bm);

    if (mode >= 2u) {
        c->svc = OSTypeAlloc(AppleSmartBattery);
        if (!c->svc || !c->svc->init() || !c->svc->attach(IOService::getPlatform())) {
            iceland_power_log("[battery] AppleSmartBattery IOPMPowerSource attach failed\n");
            if (c->svc) c->svc->release();
            c->svc = nullptr;
        }
    }

    if (!mapWin(c->smemW, kSmemBase, kSmemSize) ||
        !mapWin(c->mutexW, kMutex3Base, 0x1000) ||
        !mapWin(c->ipccW, kIpccBase, 0x1000)) {
        iceland_power_log("[battery] MMIO map failed\n");
        thread_terminate(current_thread());
        return;
    }

    c->smem = { c->smemW.va, (uint32_t)kSmemSize };
    int pRc = qcom_smem_partition(&c->smem, QCOM_SMEM_HOST_APPS, kSoccpPid, &c->part);
    uint32_t offDesc = 0, szDesc = 0, offTx = 0, szTx = 0, offRx = 0, szRx = 0;
    if (pRc == QcomSmemOk) {
        (void)qcom_smem_find(&c->smem, &c->part, kItemDesc, &offDesc, &szDesc);
        (void)qcom_smem_find(&c->smem, &c->part, kItemTx, &offTx, &szTx);
        (void)qcom_smem_find(&c->smem, &c->part, kItemRx, &offRx, &szRx);
    }
    iceland_power_log("[battery] SOCCP SMEM(0,19) part=%d desc=0x%x(%u) tx=0x%x(%u) rx=0x%x(%u)\n",
                      pRc, offDesc, szDesc, offTx, szTx, offRx, szRx);

    bool glinkOk = false;
    if (pRc == QcomSmemOk) {
        if (szDesc < 16u && acquireSmemLock(c->mutexW)) {
            (void)qcom_smem_alloc(&c->smem, &c->part, kItemDesc, 16u);
            (void)qcom_smem_alloc(&c->smem, &c->part, kItemTx, kGlinkFifoSz);
            wr32(c->mutexW, 0, 0u);
            (void)qcom_smem_find(&c->smem, &c->part, kItemDesc, &offDesc, &szDesc);
            (void)qcom_smem_find(&c->smem, &c->part, kItemTx, &offTx, &szTx);
        }
        if (szDesc >= 16u && szTx >= 64u) {
            volatile uint32_t *desc = reinterpret_cast<volatile uint32_t *>(c->smemW.va + offDesc);
            QcomGlinkFifo tx = { &desc[1], &desc[0], c->smemW.va + offTx, szTx };
            QcomGlinkFifo rx = { &desc[3], &desc[2], szRx >= 64u ? (c->smemW.va + offRx) : nullptr, szRx };
            qcom_glink_init(&c->glink, tx, rx, kickSoccp, c);
            c->storage = static_cast<uint8_t *>(IOMalloc(1024u * 4u));
            if (c->storage) {
                memset(c->storage, 0, 1024u * 4u);
                QcomGlinkClient cli = { onSoccpState, onSoccpRx };
                c->ch = qcom_glink_channel(&c->glink, "PMIC_RTR_SOCCP_APPS", 1024u, 4u, c->storage, &cli, c, 0);
                glinkOk = (c->ch != nullptr);
                qcom_glink_poll(&c->glink);
            }
        }
    }

    uint32_t lastPublishedResp = 0;
    const uint64_t startMs = nowMs();
    uint64_t lastHwTelemMs = 0;
    bool fallbackPublished = false;
    for (;;) {
        const uint64_t now = nowMs();
        if (c->svc && (c->livePublished || fallbackPublished) && (now - lastHwTelemMs) >= 500ULL) {
            lastHwTelemMs = now;
            c->svc->updateHwTelemetry();
        }
        if (glinkOk) {
            if (!c->glink.rx.data &&
                qcom_smem_find(&c->smem, &c->part, kItemRx, &offRx, &szRx) == QcomSmemOk &&
                szRx >= 64u) {
                qcom_glink_set_rx(&c->glink, c->smemW.va + offRx, szRx);
                iceland_power_log("[battery] SOCCP GLINK RX appeared late at 0x%x(%u)\n", offRx, szRx);
            }
            qcom_glink_poll(&c->glink);

            if (c->chUp) {
                if (!c->panEnabled && &iceland_dp_pan_on && iceland_dp_pan_on) {
                    const uint32_t panEn[6] = { 32780u, 1u, 0x15u, 0x10u, 0u, 0u };
                    enqueueUcsi(c, reinterpret_cast<const uint8_t *>(panEn), sizeof(panEn));
                    trySendUcsi(c);
                    c->panEnabled = true;
                    iceland_power_log("[battery] PAN altmode enable (late) queued\n");
                }
                if (c->ucsiQCount > 0u) {
                    trySendUcsi(c);
                }
                if (c->ucsiQCount == 0u && &qcom_ucsi_maybe_data_host) {
                    uint32_t dn = qcom_ucsi_maybe_data_host(c->ucsiScratch);
                    if (dn) {
                        enqueueUcsi(c, c->ucsiScratch, dn);
                        trySendUcsi(c);
                    }
                }
                if (c->ucsiQCount == 0u && &qcom_ucsi_polling && &qcom_ucsi_tick &&
                    qcom_ucsi_polling() && (now - c->lastUcsiTickMs) >= 20ULL) {
                    c->lastUcsiTickMs = now;
                    uint32_t un = qcom_ucsi_tick(c->ucsiScratch);
                    if (un) {
                        enqueueUcsi(c, c->ucsiScratch, un);
                        trySendUcsi(c);
                    }
                }
                if (c->bm.notif_sub_due) {
                    uint8_t sub[kBattmgrEnableBytes];
                    if (qcom_glink_send(&c->glink, c->ch, sub, bmNotifSubReq(sub)) == QcomGlinkOk) {
                        c->bm.notif_sub_due = 0u;
                        iceland_power_log("[battery] SOCCP BATTMGR notify subscription sent (type=2 op=4)\n");
                    }
                }
                if (__atomic_exchange_n(&gOtgReleasePending, 0, __ATOMIC_ACQ_REL)) {
                    c->bm.otg_sourcing = 0u;
                    c->bm.otg_boost_on = 0u;
                    c->bm.otg_ap_retries = 0u;
                    c->bm.otg_refused = 0u;
                    c->bm.otg_curr_due = 0u;
                    c->bm.otg_boost_due = 0u;
                    c->bm.otg_release_due = 3u;
                    c->bm.otg_released = 1u;
                    __atomic_store_n(&gOtgState, 0, __ATOMIC_RELEASE);
                    __atomic_store_n(&gOtgBoostState, 0, __ATOMIC_RELEASE);
                    bmRefresh(&c->bm, 0);
                }
                if (__atomic_exchange_n(&gCableEventPending, 0, __ATOMIC_ACQ_REL)) {
                    c->bm.otg_eval_due_ms = now;
                    bmRefresh(&c->bm, 0);
                }
                if (c->bm.otg_eval_due_ms != 0ULL && now >= c->bm.otg_eval_due_ms) {
                    c->bm.otg_eval_due_ms = 0ULL;
                    bmCheckOtg(&c->bm);
                }
                if ((c->bm.in_flight || c->bm.limit_in_flight || c->bm.oem_in_flight_prop) && (now - c->lastReqMs) >= 400ULL) {
                    bmTimeout(&c->bm);
                }
                if (!c->bm.in_flight && !c->bm.limit_in_flight && !c->bm.oem_in_flight_prop) {
                    uint8_t req[kBattmgrReqBytes];
                    uint32_t n = bmNext(&c->bm, req);
                    if (n) {
                        if (qcom_glink_send(&c->glink, c->ch, req, n) == QcomGlinkOk) {
                            c->lastReqMs = now;
                        }
                    } else {
                        if (c->bm.responses > 0u && c->bm.responses != lastPublishedResp) {
                            lastPublishedResp = c->bm.responses;
                            publishLive(c);
                        }
                        const bool cableNoChg =
                            (((__atomic_load_n(&gCableConnected, __ATOMIC_ACQUIRE) != 0) ||
                              (((c->bm.valid >> BmOplusCid) & 1u) && c->bm.value[BmOplusCid] != 0)) &&
                             !(((c->bm.valid >> BmUsbOnline) & 1u) && c->bm.value[BmUsbOnline] != 0));
                        const uint64_t pollMs = (cableNoChg || c->bm.otg_boost_on) ? 2000ULL : 15000ULL;
                        if ((now - c->lastRefreshMs) >= pollMs) {
                            bmRefresh(&c->bm, 0);
                            c->lastRefreshMs = now;
                        }
                    }
                }
            }
        }

        if (mode >= 2u && !c->livePublished && !fallbackPublished && (now - startMs) >= 4000ULL) {
            BatterySnapshot fb = {};
            fb.present = 1;
            fb.external_known = 1;
            fb.status_known = 1;
            fb.external = 1;
            fb.charging = 0;
            fb.fully_charged = 1;
            fb.charge_known = 1;
            fb.percent = 100;
            fb.voltage_mv = 4350;
            fb.current_ma = 0;
            fb.temperature_valid = 1;
            fb.temperature = 3000;
            fb.raw_mah = 12140;
            fb.full_mah = 12140;
            fb.design_mah = 12140;
            fb.cycles = 1;
            fb.time_to_empty_min = -1;
            fb.time_to_full_min = -1;
            fb.adapter_family = 0xe000400au;
            fb.adapter_mv = 5000;
            fb.adapter_ma = 3000;
            fb.adapter_watts = 15;
            c->svc->applySnapshot(fb);
            fallbackPublished = true;
            iceland_power_log("[battery] published fallback AC IOPMPowerSource (SOCCP chUp=%d rx=%u)\n",
                              c->chUp ? 1 : 0, c->rxPackets);
        }

        const bool busy = !c->chUp || c->bm.in_flight || (c->bm.limit_in_flight != 0u) ||
                          (c->bm.oem_in_flight_prop != 0u) || (c->bm.notif_sub_due != 0u) ||
                          (c->bm.otg_release_due != 0u) || (c->bm.otg_ap_en_due != 0u) ||
                          (c->bm.otg_boost_due != 0u) || (c->bm.otg_curr_due != 0u) ||
                          (c->bm.chg_en_due != 0u) || (c->bm.fcc_due != 0u) ||
                          (c->bm.pd_due != 0u) || (c->bm.pps_volt_due != 0u) ||
                          (c->bm.pps_curr_due != 0u) ||
                          (__atomic_load_n(&gExtOemPending, __ATOMIC_ACQUIRE) != 0u) ||
                          (c->bm.otg_eval_due_ms != 0ULL) ||
                          (c->bm.cursor != kNoCycle) || (c->ucsiQCount != 0u) ||
                          (&qcom_ucsi_polling && qcom_ucsi_polling()) ||
                          (&qcom_ucsi_dr_swap_pending && qcom_ucsi_dr_swap_pending()) ||
                          (mode >= 2u && !c->livePublished && !fallbackPublished);
        IOSleep(busy ? 10 : 250);
    }
}
}  // namespace

extern "C" void iceland_battmgr_release_otg(void) {
    __atomic_store_n(&gOtgReleasePending, 1, __ATOMIC_RELEASE);
}

extern "C" void iceland_battmgr_notify_cable(bool connected, bool host_source, bool partner_dfp) {
    __atomic_store_n(&gCableConnected, connected ? 1 : 0, __ATOMIC_RELEASE);
    __atomic_store_n(&gCableHostSource, host_source ? 1 : 0, __ATOMIC_RELEASE);
    __atomic_store_n(&gCablePartnerDfp, partner_dfp ? 1 : 0, __ATOMIC_RELEASE);
    __atomic_store_n(&gCableEventPending, 1, __ATOMIC_RELEASE);
}

extern "C" int iceland_battmgr_otg_status(void) {
    return (int)__atomic_load_n(&gOtgState, __ATOMIC_ACQUIRE);
}

extern "C" int iceland_battmgr_otg_boost_status(void) {
    return (int)__atomic_load_n(&gOtgBoostState, __ATOMIC_ACQUIRE);
}

extern "C" int iceland_battmgr_oem_set_sync(uint32_t prop, uint32_t val, int32_t *out_rc) {
    if (out_rc) *out_rc = -11;
    // Wait up to 300ms for any prior external OEM request to finish.
    for (unsigned t = 0; t < 30u; ++t) {
        if (__atomic_load_n(&gExtOemPending, __ATOMIC_ACQUIRE) == 0u) break;
        IOSleep(10);
    }
    if (__atomic_load_n(&gExtOemPending, __ATOMIC_ACQUIRE) != 0u) return -16;
    const uint32_t seqBefore = __atomic_load_n(&gExtOemDoneSeq, __ATOMIC_ACQUIRE);
    __atomic_store_n(&gExtOemProp, prop, __ATOMIC_RELEASE);
    __atomic_store_n(&gExtOemVal, val, __ATOMIC_RELEASE);
    __atomic_store_n(&gExtOemPending, 1u, __ATOMIC_RELEASE);
    for (unsigned t = 0; t < 70u; ++t) {
        if (__atomic_load_n(&gExtOemDoneSeq, __ATOMIC_ACQUIRE) != seqBefore) {
            const int32_t rc = __atomic_load_n(&gExtOemRc, __ATOMIC_ACQUIRE);
            if (out_rc) *out_rc = rc;
            return (rc == 0) ? 0 : -5;
        }
        IOSleep(10);
    }
    __atomic_store_n(&gExtOemPending, 0u, __ATOMIC_RELEASE);
    if (out_rc) *out_rc = -60;
    return -60;
}

extern "C" int iceland_battmgr_get_live_state(int *out_soc, int *out_vbat_mv, int *out_ibat_ma,
                                              int *out_temp_c, int *out_usb_type, int *out_vbus_mv) {
    const int soc = (int)__atomic_load_n(&gLiveSoc, __ATOMIC_ACQUIRE);
    if (soc < 0) return -11;
    if (out_soc)      *out_soc      = soc;
    if (out_vbat_mv)  *out_vbat_mv  = (int)__atomic_load_n(&gLiveVbatMv, __ATOMIC_ACQUIRE);
    if (out_ibat_ma)  *out_ibat_ma  = (int)__atomic_load_n(&gLiveIbatMa, __ATOMIC_ACQUIRE);
    if (out_temp_c)   *out_temp_c   = (int)__atomic_load_n(&gLiveTempC, __ATOMIC_ACQUIRE);
    if (out_usb_type) *out_usb_type = (int)__atomic_load_n(&gLiveUsbType, __ATOMIC_ACQUIRE);
    if (out_vbus_mv)  *out_vbus_mv  = (int)__atomic_load_n(&gLiveVbusMv, __ATOMIC_ACQUIRE);
    return 0;
}

extern "C" int iceland_battmgr_is_pd_svooc(void) {
    return (int)__atomic_load_n(&gLivePdSvooc, __ATOMIC_ACQUIRE);
}

extern "C" int32_t iceland_battery_temp_deci(void) {
    return __atomic_load_n(&gLiveTempDeciC, __ATOMIC_ACQUIRE);
}

extern "C" void iceland_battmgr_prepare_sleep_fastcharge(void) {
    const int32_t vbusMv  = __atomic_load_n(&gLiveVbusMv, __ATOMIC_ACQUIRE);
    const int32_t vbatMv  = __atomic_load_n(&gLiveVbatMv, __ATOMIC_ACQUIRE);
    const int32_t tempC   = __atomic_load_n(&gLiveTempC, __ATOMIC_ACQUIRE);
    const int32_t usbType = __atomic_load_n(&gLiveUsbType, __ATOMIC_ACQUIRE);
    const int32_t pdSvooc = __atomic_load_n(&gLivePdSvooc, __ATOMIC_ACQUIRE);
    const int32_t otg     = __atomic_load_n(&gOtgState, __ATOMIC_ACQUIRE);
    const int32_t soc     = __atomic_load_n(&gLiveSoc, __ATOMIC_ACQUIRE);
    if (vbusMv <= 4200 || otg != 0 || tempC < 10 || tempC > 45 || vbatMv >= 4520) {
        return;
    }
    int32_t rcEn = -99, rcFcc = -99, rcPd = -99;
    (void)iceland_battmgr_oem_set_sync(kOemPropChgEn, 1u, &rcEn);
    const bool isPdCapable = (usbType >= 6 || pdSvooc > 0);
    (void)iceland_battmgr_oem_set_sync(kOemPropFccUa, isPdCapable ? 5000000u : 3000000u, &rcFcc);
    if (isPdCapable && vbusMv < 7500) {
        (void)iceland_battmgr_oem_set_sync(kOemPropPdVolt, 9000u, &rcPd);
    }
    iceland_power_log("[battery] sleep fast-charge handoff (usb=%d pdSvooc=%d vbus=%dmV vbat=%dmV soc=%d%% rc=%d/%d/%d)\n",
                      usbType, pdSvooc, vbusMv, vbatMv, soc, rcEn, rcFcc, rcPd);
}

extern "C" void iceland_battery_probe(void) {
    unsigned mode = 0;
    if (!PE_parse_boot_argn("battery", &mode, sizeof mode) || mode == 0u) return;
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        iceland_power_log("[battery] preModLoad failed\n");
        return;
    }
    iceland_battery_static_init();
    if (OSMetaClass::postModLoad(handle) != 0) {
        iceland_power_log("[battery] postModLoad failed\n");
        return;
    }
    thread_t th = nullptr;
    if (kernel_thread_start(batteryWorker, reinterpret_cast<void *>(static_cast<uintptr_t>(mode)), &th) == KERN_SUCCESS) {
        thread_deallocate(th);
    }
}
