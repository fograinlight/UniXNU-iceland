/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* NXP TFA9866 (TFA9865 MN / TFA9864) 6-speaker smart PA driver for OnePlus Pad 3 Pro (OPD2513).
 * Exact register sequence and 8-slot x 32-bit PRIMARY_TDM_RX_0 slot map matching
 * Linux tfa9865.c and OxygenOS /odm/firmware/tfa98xx.cnt. */
#include "IcelandTfa98xx.h"
#include <string.h>

/* Verified from OPD2513 live devicetree (i2c@a80000 & i2c@1a8c000):
 * Order: TopLeft, BottomLeft, MidLeft (bus 0: 0x34/0x36/0x37, resets GPIO 2/114/115, TDM slots 0/2/4),
 *        TopRight, BottomRight, MidRight (bus 1: 0x34/0x36/0x37, resets GPIO 160/116/117, TDM slots 1/3/5). */
const IcelandTfaDesc iceland_tfa_amps[ICELAND_TFA_AMPS] = {
    { 0u, 0x34u,   2u, 0x01u, 0u },
    { 0u, 0x36u, 114u, 0x04u, 2u },
    { 0u, 0x37u, 115u, 0x10u, 4u },
    { 1u, 0x34u, 160u, 0x02u, 1u },
    { 1u, 0x36u, 116u, 0x08u, 3u },
    { 1u, 0x37u, 117u, 0x20u, 5u },
};

volatile uint16_t iceland_tfa_tdm0_cfg = 0x6f91u;
static uint8_t tfa_inited[ICELAND_TFA_AMPS];

typedef struct { uint8_t reg; uint16_t val; } TfaReg;

/* Per-variant settings (Linux tfa9865.c tfa9865_init) */
static const TfaReg kAmp9864[] = {
    { 0x00u, 0xf241u }, { 0x02u, 0x0628u }, { 0x50u, 0xc000u }, { 0x5au, 0x5f4cu },
    { 0x5bu, 0x74e2u }, { 0x5cu, 0x302bu }, { 0x5fu, 0x00a0u }, { 0x62u, 0x05c6u },
    { 0x63u, 0x80d4u }, { 0x67u, 0x0066u }, { 0x68u, 0x0820u }, { 0x74u, 0x60f0u },
    { 0x75u, 0x0e00u }, { 0x76u, 0xbf00u }, { 0x78u, 0x0001u }, { 0x7cu, 0x10f2u },
    { 0xcfu, 0x2cd7u }, { 0xd7u, 0x1000u }, { 0xddu, 0x0036u },
};

static const TfaReg kAmp9865Mn[] = {
    { 0x00u, 0xf241u }, { 0x02u, 0x0628u }, { 0x50u, 0xc000u }, { 0x5au, 0x5f4cu },
    { 0x5bu, 0x74e2u }, { 0x5cu, 0x302bu }, { 0x5fu, 0x00a0u }, { 0x62u, 0x05c6u },
    { 0x63u, 0x80d4u }, { 0x67u, 0x0066u }, { 0x68u, 0x0820u }, { 0x74u, 0x60f0u },
    { 0x75u, 0x0e00u }, { 0x78u, 0x0001u }, { 0x7cu, 0x10f2u }, { 0xcfu, 0x2cd7u },
    { 0xd7u, 0x1000u }, { 0xddu, 0x0036u },
};

/* OPD2513 per-device board register lists (from stock tfa98xx.cnt / Linux tfa9865.c) */
static const TfaReg kAmpDev0_34_36[] = {
    { 0x20u, 0x0021u }, { 0x21u, 0x100fu }, { 0x02u, 0x0c28u }, { 0x87u, 0x0000u },
    { 0x67u, 0x0621u }, { 0x7cu, 0x50f2u }, { 0x63u, 0x90d4u }, { 0x62u, 0x05c4u },
    { 0x68u, 0x0914u }, { 0x5au, 0x2d8eu }, { 0x74u, 0x6120u }, { 0x08u, 0x0042u },
    { 0x5bu, 0x6095u }, { 0x5cu, 0x330bu }, { 0x01u, 0x0084u }, { 0x00u, 0xf251u },
};

static const TfaReg kAmpDev0_37[] = {
    { 0x20u, 0x0021u }, { 0x21u, 0x100fu }, { 0x02u, 0x0c28u }, { 0x87u, 0x0000u },
    { 0x67u, 0x0616u }, { 0x7cu, 0x50f2u }, { 0x63u, 0x90d4u }, { 0x62u, 0x05c4u },
    { 0x68u, 0x0914u }, { 0x5au, 0x2d8eu }, { 0x74u, 0x6120u }, { 0x08u, 0x0042u },
    { 0x5bu, 0x6095u }, { 0x5cu, 0x330bu }, { 0x01u, 0x0084u }, { 0x76u, 0xf000u },
    { 0x5fu, 0x00a0u }, { 0x00u, 0xf251u },
};

static const TfaReg kAmpDev1_34_36[] = {
    { 0x20u, 0x0001u }, { 0x21u, 0x100fu }, { 0x02u, 0x0c28u }, { 0x87u, 0x0000u },
    { 0x67u, 0x0621u }, { 0x7cu, 0x50f2u }, { 0x63u, 0x90d4u }, { 0x62u, 0x05c4u },
    { 0x68u, 0x0914u }, { 0x5au, 0x2d8eu }, { 0x74u, 0x6120u }, { 0x08u, 0x0042u },
    { 0x5bu, 0x6095u }, { 0x5cu, 0x330bu }, { 0x01u, 0x0084u }, { 0x00u, 0xf251u },
};

static const TfaReg kAmpDev1_37[] = {
    { 0x20u, 0x0001u }, { 0x21u, 0x100fu }, { 0x02u, 0x0c28u }, { 0x87u, 0x0000u },
    { 0x67u, 0x0616u }, { 0x7cu, 0x50f2u }, { 0x63u, 0x90d4u }, { 0x62u, 0x05c4u },
    { 0x68u, 0x0914u }, { 0x5au, 0x2d8eu }, { 0x74u, 0x6120u }, { 0x08u, 0x0042u },
    { 0x5bu, 0x6095u }, { 0x5cu, 0x330bu }, { 0x01u, 0x0084u }, { 0x76u, 0xf000u },
    { 0x5fu, 0x00a0u }, { 0x00u, 0xf251u },
};

/* Slot map: TopLeft=0, BottomLeft=2, MidLeft=4, TopRight=1, BottomRight=3, MidRight=5 */
static const struct {
    const TfaReg *regs;
    unsigned count;
    uint16_t r21;
    uint16_t r22;
} kAmpCfg[ICELAND_TFA_AMPS] = {
    { kAmpDev0_34_36, 16u, 0x101fu, 0x0210u },
    { kAmpDev0_34_36, 16u, 0x321fu, 0x0212u },
    { kAmpDev0_37,    18u, 0x541fu, 0x0214u },
    { kAmpDev1_34_36, 16u, 0x011fu, 0x0211u },
    { kAmpDev1_34_36, 16u, 0x231fu, 0x0213u },
    { kAmpDev1_37,    18u, 0x451fu, 0x0215u },
};

static int tfaUpdate(const IcelandTfaIo *io, const IcelandTfaDesc *d, uint8_t reg, uint16_t mask, uint16_t val) {
    uint16_t cur = 0;
    if (io->reg_read16(io->ctx, d->bus, d->addr, reg, &cur) != 0) return -1;
    return io->reg_write16(io->ctx, d->bus, d->addr, reg, (uint16_t)((cur & ~mask) | (val & mask)));
}

static void tfaPollManState(const IcelandTfaIo *io, const IcelandTfaDesc *d, int want_nonzero) {
    for (unsigned i = 0; i < 20u; ++i) {
        uint16_t v = 0;
        if (io->reg_read16(io->ctx, d->bus, d->addr, 0x12u, &v) == 0 && (((v & 0x0fu) != 0u) == (want_nonzero != 0))) {
            break;
        }
        if (io->sleep_ms) io->sleep_ms(io->ctx, 1u);
    }
}

static int tfaInitOne(const IcelandTfaIo *io, unsigned idx) {
    const IcelandTfaDesc *d = &iceland_tfa_amps[idx];
    uint16_t rev = 0, v = 0;
    if (io->reg_write16(io->ctx, d->bus, d->addr, TFA_REG_SYS_CTRL, 0x0002u) != 0) return -1; /* soft reset */
    if (io->sleep_ms) io->sleep_ms(io->ctx, 2u);
    if (io->reg_read16(io->ctx, d->bus, d->addr, TFA_REG_REV, &rev) != 0 || rev != 0x9866u) return -1;

    /* Wake on internal oscillator for variant reads & key unlock */
    (void)tfaUpdate(io, d, TFA_REG_SYS_CTRL, 0x0001u, 0x0000u); /* PWDN=0 */
    (void)tfaUpdate(io, d, TFA_REG_CLK_CTRL, 0x0040u, 0x0000u); /* MANAOOSC=0 */
    tfaPollManState(io, d, 1);

    uint16_t product = rev;
    if (io->reg_read16(io->ctx, d->bus, d->addr, 0xf3u, &v) == 0 && (v & 0x1800u)) {
        product--;
        if (io->reg_read16(io->ctx, d->bus, d->addr, 0xf4u, &v) == 0 && (v & 0x8000u)) {
            product--;
        }
    }
    int n_variant = 0;
    if (io->reg_read16(io->ctx, d->bus, d->addr, 0xf0u, &v) == 0 && (v & 0x0200u)) n_variant = 1;
    int version = -1;
    if (io->reg_read16(io->ctx, d->bus, d->addr, 0x06u, &v) == 0) version = (int)(v >> 8);

    /* Key1 + Key2 unlock */
    (void)io->reg_write16(io->ctx, d->bus, d->addr, TFA_REG_KEY1, 0x5a6bu);
    uint16_t fb = 0;
    (void)io->reg_read16(io->ctx, d->bus, d->addr, 0xfbu, &fb);
    (void)io->reg_write16(io->ctx, d->bus, d->addr, 0xa0u, (uint16_t)(fb ^ 0x005au));
    (void)io->reg_write16(io->ctx, d->bus, d->addr, 0xa1u, 0x005au);

    const TfaReg *vlist = NULL;
    unsigned vcount = 0;
    if (product == 0x9864u && version == 0x30) {
        vlist = kAmp9864;
        vcount = sizeof(kAmp9864) / sizeof(kAmp9864[0]);
    } else if (product == 0x9865u && version == 0x30 && !n_variant) {
        vlist = kAmp9865Mn;
        vcount = sizeof(kAmp9865Mn) / sizeof(kAmp9865Mn[0]);
    }
    for (unsigned k = 0; k < vcount; ++k) {
        (void)io->reg_write16(io->ctx, d->bus, d->addr, vlist[k].reg, vlist[k].val);
    }

    /* Return to powered-down state before IRQ + board list + TDM config */
    (void)tfaUpdate(io, d, TFA_REG_SYS_CTRL, 0x0001u, 0x0001u); /* PWDN=1 */
    tfaPollManState(io, d, 0);
    (void)tfaUpdate(io, d, TFA_REG_CLK_CTRL, 0x0040u, 0x0040u); /* MANAOOSC=1 */

    (void)io->reg_write16(io->ctx, d->bus, d->addr, 0x48u, 0x0000u);
    (void)io->reg_write16(io->ctx, d->bus, d->addr, 0x44u, 0xffffu);
    (void)io->reg_write16(io->ctx, d->bus, d->addr, 0x48u, 0x071eu);

    for (unsigned k = 0; k < kAmpCfg[idx].count; ++k) {
        (void)io->reg_write16(io->ctx, d->bus, d->addr, kAmpCfg[idx].regs[k].reg, kAmpCfg[idx].regs[k].val);
    }

    /* 8-slot x 32-bit PRIMARY_TDM_RX_0 (12.288 MHz) + per-speaker slot assignment */
    (void)io->reg_write16(io->ctx, d->bus, d->addr, TFA_REG_TDM_CONFIG0, iceland_tfa_tdm0_cfg);
    (void)io->reg_write16(io->ctx, d->bus, d->addr, TFA_REG_TDM_CONFIG1, kAmpCfg[idx].r21);
    (void)io->reg_write16(io->ctx, d->bus, d->addr, TFA_REG_TDM_CONFIG2, kAmpCfg[idx].r22);

    /* Per-driver attenuation (0.5 dB/step): 4 woofers (0x34/0x36) at atten=0 (0.0 dB full drive),
     * 2 tweeters (0x37) at atten=14 (-7.0 dB) for a bold +7.0 dB hardware woofer-to-tweeter bass bias. */
    const uint16_t atten = (d->addr == 0x37u) ? 14u : 0u;
    (void)tfaUpdate(io, d, 0x5fu, 0x03e0u, (uint16_t)(atten << 5));
    (void)tfaUpdate(io, d, 0x76u, 0xff00u, 0xf000u);
    (void)tfaUpdate(io, d, 0x58u, 0x0002u, 0x0002u); /* H_MUTE=1 while powered down */
    tfa_inited[idx] = 1u;
    return 0;
}

int iceland_tfa_probe_all(const IcelandTfaIo *io, IcelandTfaState out[ICELAND_TFA_AMPS], uint32_t *present_mask) {
    uint32_t mask = 0;
    if (!io || !io->reg_read16 || !out) return -1;
    memset(out, 0, sizeof(IcelandTfaState) * ICELAND_TFA_AMPS);
    memset(tfa_inited, 0, sizeof(tfa_inited));
    for (unsigned i = 0; i < ICELAND_TFA_AMPS; ++i) {
        const IcelandTfaDesc *d = &iceland_tfa_amps[i];
        uint16_t rev = 0, st = 0;
        if (io->reg_read16(io->ctx, d->bus, d->addr, TFA_REG_REV, &rev) == 0 && rev != 0u && rev != 0xffffu) {
            io->reg_read16(io->ctx, d->bus, d->addr, TFA_REG_STATUS, &st);
            out[i].rev = rev;
            out[i].status = st;
            out[i].present = 1u;
            mask |= (1u << i);
        }
    }
    if (present_mask) *present_mask = mask;
    return mask ? 0 : -1;
}

int iceland_tfa_init_all(const IcelandTfaIo *io, IcelandTfaState states[ICELAND_TFA_AMPS]) {
    if (!io || !io->reg_read16 || !io->reg_write16 || !states) return -1;
    int ok = 0;
    for (unsigned i = 0; i < ICELAND_TFA_AMPS; ++i) {
        if (!states[i].present) continue;
        if (tfaInitOne(io, i) == 0) ++ok;
    }
    return ok > 0 ? 0 : -1;
}

int iceland_tfa_power(const IcelandTfaIo *io, IcelandTfaState states[ICELAND_TFA_AMPS], int enable) {
    if (!io || !io->reg_read16 || !io->reg_write16 || !states) return -1;
    int ok = 0;
    for (unsigned i = 0; i < ICELAND_TFA_AMPS; ++i) {
        if (!states[i].present) continue;
        const IcelandTfaDesc *d = &iceland_tfa_amps[i];
        if (enable) {
            if (!tfa_inited[i]) {
                (void)tfaInitOne(io, i);
            }
            /* Standard tfa9865.c 4-step DAPM power-up: PWDN=0 -> MANSCONF=1 -> AMPE=1 -> H_MUTE=0 */
            (void)tfaUpdate(io, d, TFA_REG_SYS_CTRL, 0x0001u, 0x0000u);  /* PWDN=0 */
            (void)tfaUpdate(io, d, TFA_REG_SYS_CTRL1, 0x0004u, 0x0004u); /* MANSCONF=1 */
            if (tfaUpdate(io, d, TFA_REG_SYS_CTRL, 0x0008u, 0x0008u) == 0) { /* AMPE=1 */
                (void)tfaUpdate(io, d, 0x58u, 0x0002u, 0x0000u);         /* H_MUTE=0 */
                states[i].powered = 1u;
                ++ok;
            }
        } else {
            /* Reverse 4-step DAPM power-down: H_MUTE=1 -> AMPE=0 -> MANSCONF=0 -> PWDN=1 */
            (void)tfaUpdate(io, d, 0x58u, 0x0002u, 0x0002u);             /* H_MUTE=1 */
            (void)tfaUpdate(io, d, TFA_REG_SYS_CTRL, 0x0008u, 0x0000u);  /* AMPE=0 */
            (void)tfaUpdate(io, d, TFA_REG_SYS_CTRL1, 0x0004u, 0x0000u); /* MANSCONF=0 */
            if (tfaUpdate(io, d, TFA_REG_SYS_CTRL, 0x0001u, 0x0001u) == 0) { /* PWDN=1 */
                states[i].powered = 0u;
                ++ok;
            }
        }
    }
    if (io->sleep_ms) io->sleep_ms(io->ctx, enable ? 25u : 2u);
    for (unsigned i = 0; i < ICELAND_TFA_AMPS; ++i) {
        if (!states[i].present) continue;
        const IcelandTfaDesc *d = &iceland_tfa_amps[i];
        io->reg_read16(io->ctx, d->bus, d->addr, TFA_REG_STATUS, &states[i].status);
    }
    return ok > 0 ? 0 : -1;
}
