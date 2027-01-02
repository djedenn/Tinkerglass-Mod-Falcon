/* SPDX-License-Identifier: MIT */
/*
 * falcon_l1c_abi.h — RX-only Sparrow2 L1C ABI & Band-4 RF/PLL/RXDFE helpers.
 *
 * Adapted as a strictly receive-only subset of tinkerglass-mod-fpvos
 * include/fpvos_l1c_lite.h (MIT/AGPL-3.0-or-later, Copyright (c) bkleiner).
 * Strictly receive-only: all transmit and uplink definitions are omitted.
 *
 * No libc, no floating-point, no 64-bit division.
 */
#ifndef FALCON_L1C_ABI_H
#define FALCON_L1C_ABI_H

#include <stddef.h>
#include <stdint.h>

/* Mailbox at L1C DTCM 0x20000000 (AP global bus address 0x71200000). */
#define FALCON_L1C_MBOX_LOCAL       0x20000000u
#define FALCON_L1C_MBOX_GLOBAL      0x71200000u

/* Band 4 (5.8 GHz) LO bounds (5470..5970 MHz). */
#define FALCON_L1C_BAND4_NF_MIN     0x08ecu     /* 5470.5 MHz (nf = freq_mhz - 3186) */
#define FALCON_L1C_BAND4_NF_MAX     0x0adfu     /* 5969.5 MHz */
#define FALCON_L1C_BAND4_LO_MIN_KHZ 5469500u
#define FALCON_L1C_BAND4_LO_MAX_KHZ 5970500u
#define FALCON_L1C_ADC_CLK_HZ       247000000u
#define FALCON_L1C_PLL_FRAC_ONE     (1u << 21)
#define FALCON_L1C_PLL_INT_MAX      0x3ffu

/* Analog RX LPF multiplier constants (with ADC open/bypass bit for >=20 MHz). */
#define FALCON_L1C_LPF_MULT_33M     0x00014000u
#define FALCON_L1C_LPF_MULT_20M     0x0002127fu
#define FALCON_L1C_LPF_ADC_OPEN     0x80000000u

#define FALCON_L1C_GAIN_STEPS       44u
#define FALCON_L1C_GAIN_DB_MAX      45
#define FALCON_L1C_GAIN_DB_MIN      (-41)

/* RXDFE fractional resampler steps (Q29: round((fin / fs) * 2^29) on 247 MHz ADC clock). */
#define FALCON_L1C_RESAMP_10M0      0x31666666u /* (247/16) / 10.00 * 2^29 = 1.543750 */
#define FALCON_L1C_RESAMP_20M0      0x31666666u /* (247/8)  / 20.00 * 2^29 = 1.543750 */
#define FALCON_L1C_RESAMP_15M36     0x20295555u /* (247/16) / 15.36 * 2^29 = 1.005046 */

/* Configurable RX-only sample rates on 247 MHz ADC clock. */
enum falcon_l1c_rate {
    FALCON_RATE_10M0  = 0, /* 10.000 MS/s (/16 HBF: native 10 MHz 802.11n, 1080p@60 priority) */
    FALCON_RATE_20M0  = 1, /* 20.000 MS/s (/8  HBF: native 20 MHz 802.11n, 1080p@100 ready) */
    FALCON_RATE_15M36 = 2, /* 15.360 MS/s (/16 HBF: diagnostic/fallback rate) */
};

/* Custom L1C mailbox opcode for runtime rate selection (RX-only). */
#define FALCON_AMT_LITE_SET_RATE    25u

struct falcon_l1c_rxdfe_cfg {
    uint32_t d6;
    uint32_t d7;
    uint32_t d32;
    uint32_t d35;
    uint32_t lpf_mult;
    uint32_t fs_hz;
};

/* Exact RXDFE descriptor words for Falcon's RX-only rates.
 * HW DCOC stays ON (d6 bit 22 = 0), ChFIR is bypassed (d6 bit 3 = 1). */
static inline int falcon_l1c_rate_params(uint32_t rate_mode, struct falcon_l1c_rxdfe_cfg *out)
{
    if (!out) return -1;
    switch (rate_mode) {
    case FALCON_RATE_10M0:
        out->d6       = 0x2ab79f09u; /* /16 HBF (0x1f00), ChFIR bypass, IQMC bypass, HW DCOC ON */
        out->d7       = 0xc146900cu;
        out->d32      = FALCON_L1C_RESAMP_10M0;
        out->d35      = 0x00000007u;
        out->lpf_mult = FALCON_L1C_LPF_MULT_20M;
        out->fs_hz    = 10000000u;
        return 0;
    case FALCON_RATE_20M0:
        out->d6       = 0x2ab79f89u; /* /8 HBF (0x1f80), ChFIR bypass, IQMC bypass, HW DCOC ON */
        out->d7       = 0xe146900cu;
        out->d32      = FALCON_L1C_RESAMP_20M0;
        out->d35      = 0x0000000fu;
        out->lpf_mult = FALCON_L1C_LPF_MULT_20M | FALCON_L1C_LPF_ADC_OPEN;
        out->fs_hz    = 20000000u;
        return 0;
    case FALCON_RATE_15M36:
        out->d6       = 0x2ab79f09u; /* /16 HBF (0x1f00), diagnostic fallback rate */
        out->d7       = 0xc146900cu;
        out->d32      = FALCON_L1C_RESAMP_15M36;
        out->d35      = 0x00000007u;
        out->lpf_mult = FALCON_L1C_LPF_MULT_20M;
        out->fs_hz    = 15360000u;
        return 0;
    default:
        return -1;
    }
}

/* Band-4 PLL divider/fraction computation (matching verified G3 L1C fixed-point shifts). */
static inline int falcon_l1c_band4_pll(uint32_t lo_khz, int32_t ref_trim,
                                       uint32_t *out_int, uint32_t *out_frac)
{
    if (!out_int || !out_frac ||
        lo_khz < FALCON_L1C_BAND4_LO_MIN_KHZ || lo_khz > FALCON_L1C_BAND4_LO_MAX_KHZ) {
        return -1;
    }
    uint64_t lo_scaled = (uint64_t)(lo_khz - 10000u) * 0x0142a386u;
    uint32_t divider = (uint32_t)(lo_scaled >> 40) - 64u;
    uint32_t ref = (uint32_t)(10000000 + (int64_t)ref_trim);
    uint32_t frac = (uint32_t)((lo_scaled & ((UINT64_C(1) << 40) - 1u)) >> 19)
                  + (uint32_t)(((uint64_t)ref * 0x5298u) >> 19);
    uint32_t carry = (frac == 0u) ? 0u : (frac - 1u) >> 21;
    divider += carry;
    frac = (frac - carry * FALCON_L1C_PLL_FRAC_ONE) | 1u;
    if (divider > FALCON_L1C_PLL_INT_MAX) return -1;
    *out_int = divider;
    *out_frac = frac;
    return 0;
}

/* Analog RX LPF capacitor code from RC calibration result and LPF multiplier. */
static inline uint32_t falcon_l1c_lpf_cap(uint32_t rc_code, uint32_t lpf_mult)
{
    uint32_t mult = lpf_mult & 0x00ffffffu;
    if (mult == 0u) mult = FALCON_L1C_LPF_MULT_20M;
    uint32_t cap = ((mult * (rc_code + 34u)) >> 15);
    return (cap > 9u) ? (cap - 9u) : 1u;
}

/* External FEM RX LNA bypass hysteresis (bkleiner / fpvOS verified on G3 & N3):
 *   Bypass external LNA when virtual gain step >= 23 (<= -1 dB),
 *   re-enable when step <= 18 (>= +9 dB), returning 1 when bypassed. */
static inline int falcon_l1c_fem_lna_step(int cur_bypass, uint32_t vstep)
{
    if (cur_bypass) {
        return (vstep <= 18u) ? 0 : 1;
    }
    return (vstep >= 23u) ? 1 : 0;
}

/* RX-only FEM Bank 1 (0x5200c814) GPIO word for active lanes and LNA bypass mask.
 * ANT0=0x01, ANT1=0x02, ANT2=0x08, ANT3=0x40 when LNA ON (all 4 ON = 0x4b,
 * all 4 bypass = 0xd8). Zero PA bits are ever set. */
static inline uint32_t falcon_l1c_fem_b1_rx(uint32_t ant_mask, uint32_t bypass_mask)
{
    uint32_t b1 = 0u;
    if (ant_mask & 0x01u) b1 |= (bypass_mask & 0x01u) ? 0x00u : 0x01u;
    if (ant_mask & 0x02u) b1 |= (bypass_mask & 0x02u) ? 0x00u : 0x02u;
    if (ant_mask & 0x04u) b1 |= (bypass_mask & 0x04u) ? 0x10u : 0x08u;
    if (ant_mask & 0x08u) b1 |= (bypass_mask & 0x08u) ? 0x80u : 0x40u;
    /* Keep strictly inside RX LNA/bypass mask (never 0x14 / 0xa0 PA bits). */
    return b1 & 0xdbu;
}

/* Unpack 4 signed int8 RX gain trims from factory amt.bin word (clamped +-12 dB). */
static inline void falcon_l1c_parse_amt_trims(uint32_t packed, int8_t out_trim[4])
{
    if (!out_trim) return;
    for (int i = 0; i < 4; i++) {
        int8_t v = (int8_t)((packed >> (i * 8)) & 0xffu);
        if (v > 12) v = 12;
        if (v < -12) v = -12;
        out_trim[i] = v;
    }
}

#endif /* FALCON_L1C_ABI_H */
