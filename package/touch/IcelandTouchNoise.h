// SPDX-License-Identifier: BSD-2-Clause-Patent
// OnePlus Pad 3 Pro (OPD2513 / NT36536) charging common-mode touch noise filter.
// Suppresses ghost touch floods (>= 7 simultaneous contacts), short post-flood cooldown tails,
// and impossible single-frame coordinate teleports during high-power charging while leaving
// normal 1..5 finger touches and multitouch gestures untouched.
#ifndef ICELAND_TOUCH_NOISE_H
#define ICELAND_TOUCH_NOISE_H

#include <stdint.h>
#include <string.h>

#define ICELAND_TNOISE_FLOOD    7u    // >= 7 simultaneous contacts -> charger common-mode flood
#define ICELAND_TNOISE_COOL_MS  120u  // ms to suppress frames after a flood burst
#define ICELAND_TNOISE_JUMP_PX  5500u // impossible single-frame displacement (10x sub-pixel raw coords = 550 physical px)
#define ICELAND_TNOISE_JUMP_MAX 3u    // accept real displacement after 3 consecutive frames instead of lifting
#define ICELAND_TNOISE_MAX_ID   10u   // NT36536 finger IDs 1..10

enum iceland_tnoise_action {
    ICELAND_TNOISE_PASS = 0,
    ICELAND_TNOISE_DROP = 1,
    ICELAND_TNOISE_LIFT = 2,
};

struct iceland_tnoise_pt {
    uint8_t  id;
    uint16_t x;
    uint16_t y;
};

struct iceland_tnoise {
    uint64_t cool_until_ms;
    uint32_t drops_flood;
    uint32_t drops_cool;
    uint32_t drops_jump;
    uint16_t prev_x[ICELAND_TNOISE_MAX_ID + 1u];
    uint16_t prev_y[ICELAND_TNOISE_MAX_ID + 1u];
    uint8_t  prev_down[ICELAND_TNOISE_MAX_ID + 1u];
    uint8_t  had_down;
    uint8_t  jump_streak;
};

static inline void iceland_tnoise_reset(struct iceland_tnoise *s) {
    memset(s, 0, sizeof(*s));
}

static inline enum iceland_tnoise_action iceland_tnoise_drop_or_lift(struct iceland_tnoise *s) {
    memset(s->prev_down, 0, sizeof(s->prev_down));
    s->jump_streak = 0u;
    if (s->had_down) {
        s->had_down = 0u;
        return ICELAND_TNOISE_LIFT;
    }
    return ICELAND_TNOISE_DROP;
}

static inline enum iceland_tnoise_action iceland_tnoise_frame(
    struct iceland_tnoise *s,
    uint64_t now_ms,
    const struct iceland_tnoise_pt *pts,
    unsigned count)
{
    // 1. Flood burst: 7+ simultaneous contacts in a single NT36536 scan frame.
    if (count >= ICELAND_TNOISE_FLOOD) {
        s->drops_flood++;
        s->cool_until_ms = now_ms + ICELAND_TNOISE_COOL_MS;
        return iceland_tnoise_drop_or_lift(s);
    }

    // 2. Post-flood cooldown window: suppress trailing ghost contacts.
    if (s->cool_until_ms != 0ULL && now_ms < s->cool_until_ms) {
        if (count > 0u) {
            s->drops_cool++;
            return iceland_tnoise_drop_or_lift(s);
        }
        // Clean 0-contact frame passes through so any held state finishes lifting.
        memset(s->prev_down, 0, sizeof(s->prev_down));
        s->had_down = 0u;
        s->jump_streak = 0u;
        return ICELAND_TNOISE_PASS;
    }

    // 3. Impossible single-frame coordinate jump while tracking existing finger(s).
    // Hold the touch down (DROP) for 1-2 glitch frames instead of lifting mid-drag;
    // if the finger remains at the new position for ICELAND_TNOISE_JUMP_MAX frames,
    // accept it smoothly as a genuine rapid swipe or post-stall catch-up.
    if (count > 0u) {
        bool jumped = false;
        for (unsigned i = 0u; i < count; ++i) {
            const uint8_t id = pts[i].id;
            if (id < 1u || id > ICELAND_TNOISE_MAX_ID) continue;
            if (s->prev_down[id]) {
                const uint32_t dx = (pts[i].x >= s->prev_x[id])
                    ? (uint32_t)(pts[i].x - s->prev_x[id])
                    : (uint32_t)(s->prev_x[id] - pts[i].x);
                const uint32_t dy = (pts[i].y >= s->prev_y[id])
                    ? (uint32_t)(pts[i].y - s->prev_y[id])
                    : (uint32_t)(s->prev_y[id] - pts[i].y);
                if (dx >= ICELAND_TNOISE_JUMP_PX || dy >= ICELAND_TNOISE_JUMP_PX) {
                    jumped = true;
                    break;
                }
            }
        }
        if (jumped) {
            if (++s->jump_streak < ICELAND_TNOISE_JUMP_MAX) {
                s->drops_jump++;
                return ICELAND_TNOISE_DROP;
            }
            s->jump_streak = 0u;
        } else {
            s->jump_streak = 0u;
        }
    } else {
        s->jump_streak = 0u;
    }

    // 4. Clean frame: update per-ID tracking state and pass through.
    memset(s->prev_down, 0, sizeof(s->prev_down));
    for (unsigned i = 0u; i < count; ++i) {
        const uint8_t id = pts[i].id;
        if (id < 1u || id > ICELAND_TNOISE_MAX_ID) continue;
        s->prev_down[id] = 1u;
        s->prev_x[id] = pts[i].x;
        s->prev_y[id] = pts[i].y;
    }
    s->had_down = (count > 0u) ? 1u : 0u;
    return ICELAND_TNOISE_PASS;
}

#endif // ICELAND_TOUCH_NOISE_H
