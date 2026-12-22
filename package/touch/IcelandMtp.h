// SPDX-License-Identifier: BSD-2-Clause-Patent
// MTCompactV7 (report 0x31) packing for the built-in Apple multitouch trackpad device,
// fed from NT36536 touch frames for 2+ finger gestures (scrolling, pinch, Mission Control / Spaces).
// Ported from UniXNU-sheng (f8e027fa) & UniXNU-iceland (IcelandMtp.h), BSD-2-Clause-Patent.
#pragma once
#include <stdint.h>
#include <string.h>

namespace icelandmtp {

// OPD2513 13.2-inch 3392x2400 @ 315 dpi = 273.5 x 193.5 mm.
// Contact fields are 13-bit signed (-4096..4095) at 0.02 mm/count -> declare half panel in 0.01 mm units.
constexpr uint32_t kSurfaceW = 13676, kSurfaceH = 9676;           // 0.01 mm
constexpr uint32_t kRawX = kSurfaceW / 2, kRawY = kSurfaceH / 2;  // 6838, 4838 (0.02 mm counts)
constexpr uint32_t kReportMax = 144;

constexpr unsigned kSlots = 15, kMaxFingers = 8, kJump = 1100;
constexpr uint8_t kReportId = 0x31;  // Apple MTCompactV7

struct Slot {
    uint8_t active = 0;
    uint8_t contactId = 0;  // 0..9 finger slot index
    uint16_t x = 0, y = 0;  // 0..32767
};

struct State {
    Slot slots[kSlots];
    uint16_t retiredLast = 0;
    uint32_t atMs = 0;
    uint32_t lastTs21 = 0;
    uint8_t tsStarted = 0;
    uint8_t fingersDown = 0;
};

inline uint32_t nextTs21(State &s, uint32_t targetMs) {
    if (!s.tsStarted) {
        s.tsStarted = 1;
        s.lastTs21 = targetMs;
    } else if ((int32_t)(targetMs - s.lastTs21) <= 0) {
        s.lastTs21 += 1u;
    } else {
        s.lastTs21 = targetMs;
    }
    return s.lastTs21 & 0x1fffffu;
}

inline void packHeader(uint8_t out[4], uint32_t ts21) {
    const uint32_t hdr = (ts21 & 0x1fffffu) << 3;
    out[0] = kReportId;
    out[1] = uint8_t(hdr & 0xffu);
    out[2] = uint8_t((hdr >> 8) & 0xffu);
    out[3] = uint8_t((hdr >> 16) & 0xffu);
}

inline void packContact(uint8_t c[9], uint16_t x, uint16_t y, uint8_t cstate, uint8_t pressure, uint8_t slotId) {
    const uint32_t cx = x > 32767u ? 32767u : x;
    const uint32_t cy = y > 32767u ? 32767u : y;
    const int32_t rawX = (int32_t)((cx * kRawX + 16383u) / 32767u) - (int32_t)(kRawX / 2);
    const int32_t rawY = (int32_t)(((32767u - cy) * kRawY + 16383u) / 32767u) - 2500;
    const uint32_t ux = (uint32_t)rawX & 0x1fffu;
    const uint32_t uy = (uint32_t)rawY & 0x1fffu;
    c[0] = uint8_t(ux & 0xffu);
    c[1] = uint8_t(((ux >> 8) & 0x1fu) | ((uy & 0x07u) << 5));
    c[2] = uint8_t((uy >> 3) & 0xffu);
    c[3] = uint8_t(((uy >> 11) & 0x03u) | (2u << 2) | (((uint32_t)cstate & 0x07u) << 5));
    if (cstate == 7u) {
        c[4] = 0; c[5] = 0; c[6] = 0; c[7] = 0;
    } else {
        c[4] = 100u; c[5] = 100u; c[6] = 30u; c[7] = pressure;
    }
    c[8] = uint8_t((slotId & 0x0fu) | (4u << 5));
}

inline unsigned frame(State &s, uint16_t mask, const uint16_t *x, const uint16_t *y,
                      uint32_t nowMs, uint8_t out[2][kReportMax], uint32_t len[2]) {
    if (!out || !len) return 0;
    len[0] = 0;
    len[1] = 0;
    uint8_t fingerId[kMaxFingers];
    uint16_t fx[kMaxFingers], fy[kMaxFingers];
    unsigned nfingers = 0;
    if (x && y) {
        for (unsigned slot = 0; slot < 10 && nfingers < kMaxFingers; slot++) {
            if (mask & (uint16_t)(1u << slot)) {
                fingerId[nfingers] = uint8_t(slot);
                fx[nfingers] = x[slot] > 32767u ? uint16_t(32767) : x[slot];
                fy[nfingers] = y[slot] > 32767u ? uint16_t(32767) : y[slot];
                nfingers++;
            }
        }
    }
    const bool hadFingers = s.fingersDown != 0;
    const bool paused = hadFingers && (nowMs - s.atMs > 60u);
    s.atMs = nowMs;

    bool matchedSlot[kSlots] = {};
    bool retiredSlot[kSlots] = {};
    int fingerSlot[kMaxFingers];
    for (unsigned i = 0; i < nfingers; i++) fingerSlot[i] = -1;

    for (unsigned i = 0; i < nfingers; i++) {
        for (unsigned slot = 0; slot < kSlots; slot++) {
            if (!s.slots[slot].active || matchedSlot[slot] || retiredSlot[slot]) continue;
            if (s.slots[slot].contactId != fingerId[i]) continue;
            const int32_t dx = (int32_t)fx[i] - (int32_t)s.slots[slot].x;
            const int32_t dy = (int32_t)fy[i] - (int32_t)s.slots[slot].y;
            const int32_t dist = (dx < 0 ? -dx : dx) + (dy < 0 ? -dy : dy);
            if (paused && dist > (int32_t)kJump) {
                retiredSlot[slot] = true;
            } else {
                matchedSlot[slot] = true;
                fingerSlot[i] = (int)slot;
            }
            break;
        }
    }
    for (unsigned slot = 0; slot < kSlots; slot++) {
        if (s.slots[slot].active && !matchedSlot[slot]) retiredSlot[slot] = true;
    }
    uint16_t usedMask = 0;
    for (unsigned slot = 0; slot < kSlots; slot++) {
        if (matchedSlot[slot] || retiredSlot[slot]) usedMask |= uint16_t(1u << slot);
    }

    uint8_t *report = out[0];
    unsigned nrecords = 0;
    bool hadRetired = false;
    uint16_t retiredMask = 0;
    for (unsigned slot = 0; slot < kSlots; slot++) {
        if (!retiredSlot[slot]) continue;
        packContact(report + 4 + 9 * nrecords, s.slots[slot].x, s.slots[slot].y, 7u, 0u, uint8_t(slot + 1));
        nrecords++;
        hadRetired = true;
        retiredMask |= uint16_t(1u << slot);
        s.slots[slot].active = 0;
    }
    for (unsigned i = 0; i < nfingers; i++) {
        int slot = fingerSlot[i];
        uint8_t cstate = 4u;
        if (slot < 0) {
            for (unsigned pass = 0; pass < 2 && slot < 0; pass++) {
                const uint16_t avoid = uint16_t(usedMask | (pass ? 0u : s.retiredLast));
                for (unsigned cand = 0; cand < kSlots; cand++) {
                    if (!(avoid & (uint16_t)(1u << cand))) {
                        slot = (int)cand;
                        usedMask |= uint16_t(1u << cand);
                        break;
                    }
                }
            }
            if (slot < 0) continue;
            cstate = 3u;
            s.slots[slot].active = 1;
            s.slots[slot].contactId = fingerId[i];
        }
        s.slots[slot].x = fx[i];
        s.slots[slot].y = fy[i];
        packContact(report + 4 + 9 * nrecords, fx[i], fy[i], cstate, 10u, uint8_t(slot + 1));
        nrecords++;
    }

    unsigned activeNow = 0;
    for (unsigned slot = 0; slot < kSlots; slot++) {
        if (s.slots[slot].active) activeNow++;
    }
    s.fingersDown = uint8_t(activeNow);
    if (!nrecords) return 0;
    s.retiredLast = retiredMask;
    packHeader(report, nextTs21(s, nowMs));
    len[0] = 4u + 9u * nrecords;

    if (hadRetired && activeNow == 0) {
        packHeader(out[1], nextTs21(s, s.lastTs21 + 1u));
        len[1] = 4u;
        s.retiredLast = 0;
        return 2;
    }
    return 1;
}

}  // namespace icelandmtp
