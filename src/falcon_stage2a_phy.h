/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * falcon_stage2a_phy.h — Pure C11 freestanding Stage 2A 802.11n preamble/SIG/channel control.
 *
 * Shared bit-exactly between fw/ap_falcon.c (Cortex-M7 FPv5-SP, zero .data, zero libm)
 * and offline host/unit test harnesses. Strictly receive-only.
 */
#ifndef FALCON_STAGE2A_PHY_H
#define FALCON_STAGE2A_PHY_H

#include <stddef.h>
#include <stdint.h>
#include "falcon_dsp_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FALCON_S2A_PI        3.14159265358979323846f
#define FALCON_S2A_2PI       6.28318530717958647692f
#define FALCON_S2A_HALF_PI   1.57079632679489661923f
#define FALCON_S2A_TRIG_N    1024u
#define FALCON_S2A_INV_LTF_E 0.0017991724f /* 1 / sqrt(308926) for k_s2a_lltf_td */

static const uint8_t k_s2a_lltf_bins_52[52] = {
     1, 2, 3, 4, 5, 6, 7, 8, 9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,
    38,39,40,41,42,43,44,45,46,47,48,49,50,51,52,53,54,55,56,57,58,59,60,61,62,63
};

static const uint8_t k_s2a_vit_g[64] = {
    0,3,1,2,3,0,2,1,3,0,2,1,0,3,1,2,
    0,3,1,2,3,0,2,1,3,0,2,1,0,3,1,2,
    2,1,3,0,1,2,0,3,1,2,0,3,2,1,3,0,
    2,1,3,0,1,2,0,3,1,2,0,3,2,1,3,0
};

/* IEEE 802.11 L-LTF / HT-LTF frequency sequences (FFT bin order: 0..31 = k 0..+31, 32..63 = k -32..-1) */
static const int8_t k_s2a_lltf_freq[64] = {
     0, 1,-1,-1, 1, 1,-1, 1,-1, 1,-1,-1,-1,-1,-1, 1, 1,-1,-1, 1,-1, 1,-1, 1, 1, 1, 1,
     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
     1, 1,-1,-1, 1, 1,-1, 1,-1, 1, 1, 1, 1, 1, 1,-1,-1, 1, 1,-1, 1,-1, 1, 1, 1, 1
};

static const int8_t k_s2a_htltf_freq[64] = {
     0, 1,-1,-1, 1, 1,-1, 1,-1, 1,-1,-1,-1,-1,-1, 1, 1,-1,-1, 1,-1, 1,-1, 1, 1, 1, 1,-1,-1,
     0, 0, 0, 0, 0, 0, 0,
     1, 1, 1, 1,-1,-1, 1, 1,-1, 1,-1, 1, 1, 1, 1, 1, 1,-1,-1, 1, 1,-1, 1,-1, 1, 1, 1, 1
};

/* Time-domain L-LTF normalized to peak ~100 (matches src/ofdm/ofdm_tables.c bit-for-bit) */
static const int8_t k_s2a_lltf_td_re[64] = {
     96, -3, 25, 60, 13, 37,-71,-24, 60, 33,  1,-84, 15, 36,-14, 74,
     39, 23,-35,-81, 51, 43,-37,-35,-22,-75,-78, 46, -2,-57, 57,  8,
    -96,  8, 57,-57, -2, 46,-78,-75,-22,-35,-37, 43, 51,-81,-35, 23,
     39, 74,-14, 36, 15,-84,  1, 33, 60,-24,-71, 37, 13, 60, 25, -3
};

static const int8_t k_s2a_lltf_td_im[64] = {
      0,-74,-69, 51, 17,-54,-34,-65,-16,  3,-71,-29,-36, -9, 99, -3,
    -39, 61, 24, 40, 57,  9, 50,-13,-93,-10,-13,-46, 33, 71, 65, 60,
      0,-60,-65,-71,-33, 46, 13, 10, 93, 13,-50, -9,-57,-40,-24,-61,
     39,  3,-99,  9, 36, 29, 71, -3, 16, 65, 34, 54,-17,-51, 69, 74
};

/* Pre-packed 32-bit L-LTF templates for Cortex-M7 SMLAD:
 *   pack[k] = {lo16=re, hi16=im}  -> smlad(x, pack) = ar*lr + ai*li
 *   swap[k] = {lo16=-im, hi16=re} -> smlad(x, swap) = ai*lr - ar*li */
static const uint32_t k_s2a_lltf_td_pack[64] = {
    0x00000060u,0xffb6fffdu,0xffbb0019u,0x0033003cu,0x0011000du,0xffca0025u,0xffdeffb9u,0xffbfffe8u,
    0xfff0003cu,0x00030021u,0xffb90001u,0xffe3ffacu,0xffdc000fu,0xfff70024u,0x0063fff2u,0xfffd004au,
    0xffd90027u,0x003d0017u,0x0018ffddu,0x0028ffafu,0x00390033u,0x0009002bu,0x0032ffdbu,0xfff3ffddu,
    0xffa3ffeau,0xfff6ffb5u,0xfff3ffb2u,0xffd2002eu,0x0021fffeu,0x0047ffc7u,0x00410039u,0x003c0008u,
    0x0000ffa0u,0xffc40008u,0xffbf0039u,0xffb9ffc7u,0xffdffffeu,0x002e002eu,0x000dffb2u,0x000affb5u,
    0x005dffeau,0x000dffddu,0xffceffdbu,0xfff7002bu,0xffc70033u,0xffd8ffafu,0xffe8ffddu,0xffc30017u,
    0x00270027u,0x0003004au,0xff9dfff2u,0x00090024u,0x0024000fu,0x001dffacu,0x00470001u,0xfffd0021u,
    0x0010003cu,0x0041ffe8u,0x0022ffb9u,0x00360025u,0xffef000du,0xffcd003cu,0x00450019u,0x004afffdu
};

static const uint32_t k_s2a_lltf_td_swap[64] = {
    0x00600000u,0xfffd004au,0x00190045u,0x003cffcdu,0x000dffefu,0x00250036u,0xffb90022u,0xffe80041u,
    0x003c0010u,0x0021fffdu,0x00010047u,0xffac001du,0x000f0024u,0x00240009u,0xfff2ff9du,0x004a0003u,
    0x00270027u,0x0017ffc3u,0xffddffe8u,0xffafffd8u,0x0033ffc7u,0x002bfff7u,0xffdbffceu,0xffdd000du,
    0xffea005du,0xffb5000au,0xffb2000du,0x002e002eu,0xfffeffdfu,0xffc7ffb9u,0x0039ffbfu,0x0008ffc4u,
    0xffa00000u,0x0008003cu,0x00390041u,0xffc70047u,0xfffe0021u,0x002effd2u,0xffb2fff3u,0xffb5fff6u,
    0xffeaffa3u,0xffddfff3u,0xffdb0032u,0x002b0009u,0x00330039u,0xffaf0028u,0xffdd0018u,0x0017003du,
    0x0027ffd9u,0x004afffdu,0xfff20063u,0x0024fff7u,0x000fffdcu,0xffacffe3u,0x0001ffb9u,0x00210003u,
    0x003cfff0u,0xffe8ffbfu,0xffb9ffdeu,0x0025ffcau,0x000d0011u,0x003c0033u,0x0019ffbbu,0xfffdffb6u
};

static const int8_t k_s2a_pilot_idx[4] = { 43, 57, 7, 21 };

static const int8_t k_s2a_data_idx_48[48] = {
    38,39,40,41,42, 44,45,46,47,48,49,50,51,52,53,54,55,56, 58,59,60,61,62,63,
     1, 2, 3, 4, 5, 6,  8, 9,10,11,12,13,14,15,16,17,18,19,20, 22,23,24,25,26
};

static const int8_t k_s2a_data_idx_52[52] = {
    36,37,38,39,40,41,42, 44,45,46,47,48,49,50,51,52,53,54,55,56, 58,59,60,61,62,63,
     1, 2, 3, 4, 5, 6,  8, 9,10,11,12,13,14,15,16,17,18,19,20, 22,23,24,25,26,27,28
};

static const uint8_t k_s2a_deint_48[48] = {
     0, 3, 6, 9,12,15,18,21,24,27,30,33,36,39,42,45,
     1, 4, 7,10,13,16,19,22,25,28,31,34,37,40,43,46,
     2, 5, 8,11,14,17,20,23,26,29,32,35,38,41,44,47
};

static const int8_t k_s2a_pilot_pol[127] = {
     1, 1, 1, 1,-1,-1,-1, 1,-1,-1,-1,-1, 1, 1,-1, 1,
    -1,-1, 1, 1,-1, 1, 1,-1, 1, 1, 1, 1, 1, 1,-1, 1,
     1, 1,-1, 1, 1,-1,-1, 1, 1, 1,-1, 1,-1,-1,-1, 1,
    -1, 1,-1,-1, 1,-1,-1, 1, 1, 1, 1, 1,-1,-1, 1, 1,
    -1,-1, 1,-1, 1,-1, 1, 1,-1,-1,-1, 1, 1,-1,-1,-1,
    -1, 1,-1,-1, 1,-1, 1, 1, 1, 1,-1, 1,-1, 1,-1, 1,
    -1,-1,-1,-1,-1, 1,-1, 1, 1,-1, 1,-1, 1, 1, 1,-1,
    -1, 1,-1,-1,-1, 1, 1, 1,-1,-1,-1,-1,-1,-1,-1
};

static const int8_t k_s2a_ht_psi[4][4] = {
    {  1,  1,  1, -1 },
    {  1,  1, -1,  1 },
    {  1, -1,  1,  1 },
    { -1,  1,  1,  1 }
};

/* Quarter-wave Q15 cosine table (1024-pt full circle, matches ofdm_tables.c) */
static const int16_t k_s2a_cos_q15_qtr[257] = {
    32767,32766,32765,32761,32757,32752,32745,32737,32728,32717,32705,32692,32678,32663,32646,32628,
    32609,32589,32567,32545,32521,32495,32469,32441,32412,32382,32351,32318,32285,32250,32213,32176,
    32137,32098,32057,32014,31971,31926,31880,31833,31785,31736,31685,31633,31580,31526,31470,31414,
    31356,31297,31237,31176,31113,31050,30985,30919,30852,30783,30714,30643,30571,30498,30424,30349,
    30273,30195,30117,30037,29956,29874,29791,29706,29621,29534,29447,29358,29268,29177,29085,28992,
    28898,28803,28706,28609,28510,28411,28310,28208,28105,28001,27896,27790,27683,27575,27466,27356,
    27245,27133,27019,26905,26790,26674,26556,26438,26319,26198,26077,25955,25832,25708,25582,25456,
    25329,25201,25072,24942,24811,24680,24547,24413,24279,24143,24007,23870,23731,23592,23452,23311,
    23170,23027,22884,22739,22594,22448,22301,22154,22005,21856,21705,21554,21403,21250,21096,20942,
    20787,20631,20475,20317,20159,20000,19841,19680,19519,19357,19195,19032,18868,18703,18537,18371,
    18204,18037,17869,17700,17530,17360,17189,17018,16846,16673,16499,16325,16151,15976,15800,15623,
    15446,15269,15090,14912,14732,14553,14372,14191,14010,13828,13645,13462,13279,13094,12910,12725,
    12539,12353,12167,11980,11793,11605,11417,11228,11039,10849,10659,10469,10278,10087, 9896, 9704,
     9512, 9319, 9126, 8933, 8739, 8545, 8351, 8157, 7962, 7767, 7571, 7375, 7179, 6983, 6786, 6590,
     6393, 6195, 5998, 5800, 5602, 5404, 5205, 5007, 4808, 4609, 4410, 4210, 4011, 3811, 3612, 3412,
     3212, 3012, 2811, 2611, 2410, 2210, 2009, 1809, 1608, 1407, 1206, 1005,  804,  603,  402,  201,
        0
};

static inline int16_t s2a_cos_q15(uint32_t idx)
{
    uint32_t p = idx & 1023u;
    if (p <= 256u) return k_s2a_cos_q15_qtr[p];
    if (p <= 512u) return (int16_t)(-k_s2a_cos_q15_qtr[512u - p]);
    if (p <= 768u) return (int16_t)(-k_s2a_cos_q15_qtr[p - 512u]);
    return k_s2a_cos_q15_qtr[1024u - p];
}

static inline int16_t s2a_sin_q15(uint32_t idx)
{
    return s2a_cos_q15((idx - 256u) & 1023u);
}

static inline float s2a_i64_to_f(int64_t x)
{
    int32_t hi = (int32_t)(x >> 32);
    uint32_t lo = (uint32_t)(x & 0xFFFFFFFFu);
    return (float)hi * 4294967296.0f + (float)lo;
}

static inline float s2a_sqrtf(float x)
{
    if (x <= 0.0f) return 0.0f;
#if defined(__arm__) && defined(__ARM_FP) && (__ARM_FP & 0x04)
    float r;
    __asm__("vsqrt.f32 %0, %1" : "=t"(r) : "t"(x));
    return r;
#elif defined(__aarch64__)
    float r;
    __asm__("fsqrt %s0, %s1" : "=w"(r) : "w"(x));
    return r;
#else
    float g = x;
    union { float f; uint32_t u; } u;
    u.f = x;
    u.u = 0x1fbd1df5u + (u.u >> 1);
    g = u.f;
    g = 0.5f * (g + x / g);
    g = 0.5f * (g + x / g);
    g = 0.5f * (g + x / g);
    return g;
#endif
}

static inline float s2a_fabsf(float x) { return (x < 0.0f) ? -x : x; }

static inline int32_t s2a_lrintf(float x)
{
#if defined(__arm__) && defined(__ARM_FP) && (__ARM_FP & 0x04)
    float tmp;
    int32_t r;
    __asm__("vcvta.s32.f32 %0, %2\n\t"
            "vmov %1, %0" : "=&t"(tmp), "=r"(r) : "t"(x));
    return r;
#else
    return (x >= 0.0f) ? (int32_t)(x + 0.5f) : (int32_t)(x - 0.5f);
#endif
}

/* Accurate pure-C cos/sin for once-per-alias/per-burst phasor step calculation. */
static inline void s2a_sincosf_exact(float x, float *out_c, float *out_s)
{
    int32_t q = s2a_lrintf(x * (1.0f / FALCON_S2A_HALF_PI));
    float r = x - (float)q * FALCON_S2A_HALF_PI;
    float r2 = r * r;
    float s = r * (1.0f + r2 * (-0.16666666f + r2 * (0.00833333f - r2 * 0.00019841f)));
    float c = 1.0f + r2 * (-0.5f + r2 * (0.04166667f + r2 * (-0.00138889f + r2 * 0.00002480f)));
    switch (q & 3) {
        case 0: *out_c = c;  *out_s = s;  break;
        case 1: *out_c = -s; *out_s = c;  break;
        case 2: *out_c = -c; *out_s = -s; break;
        default:*out_c = s;  *out_s = -c; break;
    }
}

static inline float s2a_atan2f(float y, float x)
{
    if (x == 0.0f) {
        if (y > 0.0f) return FALCON_S2A_HALF_PI;
        if (y < 0.0f) return -FALCON_S2A_HALF_PI;
        return 0.0f;
    }
    float ax = s2a_fabsf(x);
    float ay = s2a_fabsf(y);
    float mn = (ax < ay) ? ax : ay;
    float mx = (ax < ay) ? ay : ax;
    float z = mn / mx;
    float z2 = z * z;
    /* Minimax polynomial on [0, 1], max error < 0.0015 rad */
    float a = z * (0.9998660f + z2 * (-0.3302995f + z2 * (0.1801410f + z2 * (-0.0851330f + z2 * 0.0208351f))));
    if (ay > ax) a = FALCON_S2A_HALF_PI - a;
    if (x < 0.0f) a = FALCON_S2A_PI - a;
    if (y < 0.0f) a = -a;
    return a;
}

static inline float s2a_log10f(float x)
{
    if (x <= 1e-12f) return -12.0f;
    union { float f; uint32_t u; } u;
    u.f = x;
    int exp2 = (int)((u.u >> 23) & 0xffu) - 127;
    u.u = (u.u & 0x007fffffu) | 0x3f800000u;
    float m = u.f;
    float t = (m - 1.0f) / (m + 1.0f);
    float t2 = t * t;
    float ln_m = 2.0f * t * (1.0f + t2 * (0.3333333f + t2 * (0.2f + t2 * 0.1428571f)));
    return (ln_m + (float)exp2 * 0.69314718f) * 0.43429448f;
}

static inline int16_t s2a_sat16(int32_t v)
{
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
    int32_t r;
    __asm__("ssat %0, #16, %1" : "=r"(r) : "r"(v));
    return (int16_t)r;
#else
    if (v > 32767) return 32767;
    if (v < -32767) return -32767;
    return (int16_t)v;
#endif
}

static inline int16_t s2a_q15_mul(int16_t a, int16_t b)
{
    int32_t p = (int32_t)a * (int32_t)b;
    return s2a_sat16((p + 16384) >> 15);
}

static inline uint32_t falcon_s2a_pick_in_shift(int32_t peak)
{
    if (peak < 0) peak = -peak;
    if (peak < 1) peak = 1;
    uint32_t sh = 0u;
    while (sh < 6u && (peak << (sh + 1u)) <= 6144) {
        sh++;
    }
    return sh;
}

static inline int16_t falcon_s2a_apply_in_shift(int16_t v, uint32_t sh)
{
    int32_t s = (int32_t)v * (1 << (sh & 7u));
    return s2a_sat16(s);
}

static inline void falcon_s2a_build_cfo_vec(float dphi_rad, int16_t cfo_vec_iq[128])
{
    const float rad_to_lut = (float)FALCON_S2A_TRIG_N / FALCON_S2A_2PI;
    for (uint32_t n = 0u; n < 64u; n++) {
        int32_t idx = s2a_lrintf(dphi_rad * (float)n * rad_to_lut) & (int32_t)(FALCON_S2A_TRIG_N - 1u);
        cfo_vec_iq[2u * n + 0u] = s2a_cos_q15((uint32_t)idx);
        cfo_vec_iq[2u * n + 1u] = s2a_sin_q15((uint32_t)idx);
    }
}

typedef struct {
    uint32_t t_ltf1;
    uint32_t in_shift;
    float    dphi_rad;
    int32_t  cfo_hz;
    float    best_corr;
    int16_t  dc_i[4];
    int16_t  dc_q[4];
    uint8_t  clip_pct[4];
    uint8_t  best_ant;
    uint8_t  pa_comp;
    uint8_t  pa_valid;
    int32_t  best_peak_sq;
    int32_t  best_ac_en;
} falcon_s2a_sync_t;

typedef struct {
    uint8_t valid_mask;
    uint8_t active_mask;
    uint32_t h_iq[4][64];
    float   sigma2[4];
    float   w_lin[4];
} falcon_s2a_chest_t;

static inline uint32_t s2a_pack_iq16(int16_t re, int16_t im)
{
    return (uint32_t)(uint16_t)re | ((uint32_t)(uint16_t)im << 16);
}

static inline uint32_t s2a_pack_iq16_sat(int32_t re, int32_t im)
{
    return s2a_pack_iq16(s2a_sat16(re), s2a_sat16(im));
}

static inline int32_t s2a_smusd_ab(uint32_t a, uint32_t b)
{
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
    int32_t r;
    __asm__("smusd %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
    return r;
#else
    int32_t ar = (int16_t)(a & 0xffffu), ai = (int16_t)(a >> 16);
    int32_t br = (int16_t)(b & 0xffffu), bi = (int16_t)(b >> 16);
    return ar * br - ai * bi;
#endif
}

static inline int32_t s2a_smuadx_ab(uint32_t a, uint32_t b)
{
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
    int32_t r;
    __asm__("smuadx %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
    return r;
#else
    int32_t ar = (int16_t)(a & 0xffffu), ai = (int16_t)(a >> 16);
    int32_t br = (int16_t)(b & 0xffffu), bi = (int16_t)(b >> 16);
    return ar * bi + ai * br;
#endif
}

static inline uint32_t s2a_qsub16(uint32_t a, uint32_t b)
{
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
    uint32_t r;
    __asm__("qsub16 %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
    return r;
#else
    int16_t dr = s2a_sat16((int32_t)(int16_t)(a & 0xffffu) - (int32_t)(int16_t)(b & 0xffffu));
    int16_t di = s2a_sat16((int32_t)(int16_t)(a >> 16) - (int32_t)(int16_t)(b >> 16));
    return s2a_pack_iq16(dr, di);
#endif
}

static inline int32_t s2a_smlad(uint32_t a, uint32_t b, int32_t acc)
{
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
    __asm__("smlad %0, %1, %2, %0" : "+r"(acc) : "r"(a), "r"(b));
    return acc;
#else
    int32_t ar = (int16_t)(a & 0xffffu), ai = (int16_t)(a >> 16);
    int32_t br = (int16_t)(b & 0xffffu), bi = (int16_t)(b >> 16);
    return acc + ar * br + ai * bi;
#endif
}

/* Computes acc + (ai*br - ar*bi) matching Cortex-M7 SMLSDX b, a, acc. */
static inline int32_t s2a_smlsdx_ba(uint32_t a, uint32_t b, int32_t acc)
{
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
    __asm__("smlsdx %0, %2, %1, %0" : "+r"(acc) : "r"(a), "r"(b));
    return acc;
#else
    int32_t ar = (int16_t)(a & 0xffffu), ai = (int16_t)(a >> 16);
    int32_t br = (int16_t)(b & 0xffffu), bi = (int16_t)(b >> 16);
    return acc + ai * br - ar * bi;
#endif
}

static inline int32_t s2a_smuad(uint32_t a)
{
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
    int32_t r;
    __asm__("smuad %0, %1, %1" : "=r"(r) : "r"(a));
    return r;
#else
    int32_t ar = (int16_t)(a & 0xffffu), ai = (int16_t)(a >> 16);
    return ar * ar + ai * ai;
#endif
}

static inline int32_t s2a_smuad_ab(uint32_t a, uint32_t b)
{
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
    int32_t r;
    __asm__("smuad %0, %1, %2" : "=r"(r) : "r"(a), "r"(b));
    return r;
#else
    int32_t ar = (int16_t)(a & 0xffffu), ai = (int16_t)(a >> 16);
    int32_t br = (int16_t)(b & 0xffffu), bi = (int16_t)(b >> 16);
    return ar * br + ai * bi;
#endif
}

/* Computes ai*br - ar*bi matching Cortex-M7 SMUSDX b, a (no zero-init accumulator). */
static inline int32_t s2a_smusdx_ba(uint32_t a, uint32_t b)
{
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
    int32_t r;
    __asm__("smusdx %0, %2, %1" : "=r"(r) : "r"(a), "r"(b));
    return r;
#else
    int32_t ar = (int16_t)(a & 0xffffu), ai = (int16_t)(a >> 16);
    int32_t br = (int16_t)(b & 0xffffu), bi = (int16_t)(b >> 16);
    return ai * br - ar * bi;
#endif
}

static inline void s2a_dot_pack32(const uint32_t *x, uint32_t n, int32_t *out_r, int32_t *out_i)
{
    int32_t cr = 0, ci = 0;
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
    const uint32_t *pk = k_s2a_lltf_td_pack;
    for (uint32_t k = 0u; k < n; k += 4u) {
        uint32_t x0 = x[k + 0u], p0 = pk[k + 0u];
        uint32_t x1 = x[k + 1u], p1 = pk[k + 1u];
        uint32_t x2 = x[k + 2u], p2 = pk[k + 2u];
        uint32_t x3 = x[k + 3u], p3 = pk[k + 3u];
        __asm__("smlad  %0, %2, %3, %0\n\t"
                "smlsdx %1, %3, %2, %1\n\t"
                "smlad  %0, %4, %5, %0\n\t"
                "smlsdx %1, %5, %4, %1\n\t"
                "smlad  %0, %6, %7, %0\n\t"
                "smlsdx %1, %7, %6, %1\n\t"
                "smlad  %0, %8, %9, %0\n\t"
                "smlsdx %1, %9, %8, %1"
                : "+r"(cr), "+r"(ci)
                : "r"(x0), "r"(p0), "r"(x1), "r"(p1),
                  "r"(x2), "r"(p2), "r"(x3), "r"(p3));
    }
#else
    for (uint32_t k = 0u; k < n; k++) {
        int32_t ar = (int16_t)(x[k] & 0xffffu);
        int32_t ai = (int16_t)(x[k] >> 16);
        int32_t lr = k_s2a_lltf_td_re[k];
        int32_t li = k_s2a_lltf_td_im[k];
        cr += ar * lr + ai * li;
        ci += ai * lr - ar * li;
    }
#endif
    *out_r = cr;
    *out_i = ci;
}

static inline void s2a_dot_pack32_2ant(const uint32_t *x0, const uint32_t *x1, uint32_t n,
                                       int32_t *out_r0, int32_t *out_i0,
                                       int32_t *out_r1, int32_t *out_i1)
{
    int32_t r0 = 0, i0 = 0, r1 = 0, i1 = 0;
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
    const uint32_t *pk = k_s2a_lltf_td_pack;
    for (uint32_t k = 0u; k < n; k += 2u) {
        uint32_t p0 = pk[k + 0u], p1 = pk[k + 1u];
        uint32_t a0 = x0[k + 0u], b0 = x1[k + 0u];
        uint32_t a1 = x0[k + 1u], b1 = x1[k + 1u];
        __asm__("smlad  %0, %4, %8, %0\n\t"
                "smlsdx %1, %8, %4, %1\n\t"
                "smlad  %2, %5, %8, %2\n\t"
                "smlsdx %3, %8, %5, %3\n\t"
                "smlad  %0, %6, %9, %0\n\t"
                "smlsdx %1, %9, %6, %1\n\t"
                "smlad  %2, %7, %9, %2\n\t"
                "smlsdx %3, %9, %7, %3"
                : "+r"(r0), "+r"(i0), "+r"(r1), "+r"(i1)
                : "r"(a0), "r"(b0), "r"(a1), "r"(b1), "r"(p0), "r"(p1));
    }
#else
    for (uint32_t k = 0u; k < n; k++) {
        int32_t lr = k_s2a_lltf_td_re[k];
        int32_t li = k_s2a_lltf_td_im[k];
        int32_t ar0 = (int16_t)(x0[k] & 0xffffu), ai0 = (int16_t)(x0[k] >> 16);
        int32_t ar1 = (int16_t)(x1[k] & 0xffffu), ai1 = (int16_t)(x1[k] >> 16);
        r0 += ar0 * lr + ai0 * li;
        i0 += ai0 * lr - ar0 * li;
        r1 += ar1 * lr + ai1 * li;
        i1 += ai1 * lr - ar1 * li;
    }
#endif
    *out_r0 = r0; *out_i0 = i0;
    *out_r1 = r1; *out_i1 = i1;
}

typedef struct {
    int32_t  psum[4][641];
    uint32_t x_iq[4][640];   /* packed lo16=re, hi16=im for Cortex-M7 DSP MACs */
    uint32_t rot_iq[4][640]; /* packed lo16=re, hi16=im for Cortex-M7 SMLAD */
    int32_t  p_r[641];       /* reused sequentially: lag-16 STF then lag-64 LTF */
    int32_t  p_i[641];
    int32_t  p_e[641];
    float    m64_arr[640];
    float    c32_sc[640];
} falcon_s2a_sync_scratch_t;

static inline void falcon_s2a_pack_dc_iq(const falcon_s2a_sync_t *s, int16_t dc_iq[8])
{
    for (uint8_t a = 0u; a < 4u; a++) {
        dc_iq[2u * a + 0u] = s ? s->dc_i[a] : 0;
        dc_iq[2u * a + 1u] = s ? s->dc_q[a] : 0;
    }
}

static inline uint8_t falcon_s2a_compute_kurtosis_from_scr(const falcon_s2a_sync_scratch_t *scr,
                                                           uint32_t best_ia,
                                                           uint32_t t_ltf1,
                                                           uint32_t pre_n)
{
    uint32_t k0 = t_ltf1;
    uint32_t ke = k0 + 256u;
    if (ke > pre_n) ke = pre_n;
    if (ke < k0 + 128u) {
        k0 = (pre_n > 256u) ? (pre_n - 256u) : 0u;
        ke = pre_n;
    }
    float s2 = 0.0f, s4 = 0.0f;
    uint32_t cnt = 0u;
    const uint32_t *xb_pa = scr->x_iq[best_ia];
    for (uint32_t k = k0; k < ke; k += 2u) {
        float e = (float)s2a_smuad(xb_pa[k]);
        s2 += e;
        s4 += e * e;
        cnt++;
    }
    return (cnt >= 32u && s2 > 1.0f && (s4 * (float)cnt < 1.50f * s2 * s2)) ? 1u : 0u;
}

static inline int32_t s2a_build_ant_xiq(const int16_t *pre_a,
                                        uint32_t pre_n,
                                        int16_t dci,
                                        int16_t dcq,
                                        int32_t rsh,
                                        uint32_t *xdst,
                                        int32_t *ps)
{
    const uint32_t *p32 = (const uint32_t *)(const void *)pre_a;
    uint32_t dc_pk = s2a_pack_iq16(dci, dcq);
    int32_t acc = 0;
    ps[0] = 0;
    if (rsh == 0) {
        for (uint32_t k = 0u; k < pre_n; k++) {
            uint32_t wx = s2a_qsub16(p32[k], dc_pk);
            xdst[k] = wx;
            acc += s2a_smuad(wx) >> 2;
            ps[k + 1u] = acc;
        }
    } else {
        uint32_t rsh_q = (uint32_t)(16 + rsh);
        for (uint32_t k = 0u; k < pre_n; k++) {
            uint32_t d = s2a_qsub16(p32[k], dc_pk);
            int32_t xr = ((int32_t)(int16_t)(d & 0xffffu)) >> rsh;
            int32_t xi = ((int32_t)d) >> rsh_q;
            uint32_t wx = s2a_pack_iq16((int16_t)xr, (int16_t)xi);
            xdst[k] = wx;
            acc += s2a_smuad(wx) >> 2;
            ps[k + 1u] = acc;
        }
    }
    return acc;
}

/* Fast O(N) sliding-window STF + lag-64 anchored 32-tap L-LTF + energy-weighted
 * 64-tap SMLAD refinement. Runs in < 100 us on 416 MHz Cortex-M7 (zero int64 spills!).
 * pre_iq: array of 4 pointers to complex int16 interleaved [I,Q] samples (NULL if excluded). */
static inline int falcon_s2a_sync_preamble_core(const int16_t *const pre_iq[4],
                                                uint32_t pre_n,
                                                uint8_t valid_mask,
                                                uint8_t bw_mhz,
                                                const falcon_dsp_blk_stats_t *pre_stats,
                                                falcon_s2a_sync_scratch_t *scr,
                                                falcon_s2a_sync_t *out,
                                                int compute_pa,
                                                uint32_t *out_best_ia)
{
    if (!pre_iq || !scr || !out || pre_n < 320u) return -1;
    if (pre_n > 512u) pre_n = 512u;

    uint8_t acts[4];
    uint32_t n_act = 0u;
    int32_t est_pk = 1;
    out->best_ant = 0u;
    out->pa_comp = 0u;
    out->pa_valid = 0u;
    out->best_peak_sq = 0;
    out->best_ac_en = 0;

    /* Lean stride-1 pre-pass for exact DC mean (zero STF-16 aliasing), clip %, and peak.
     * Live stream may pass silicon OP_DC_STATS(30) results here to skip the M7 pre-pass. */
    const uint32_t clip_off = (uint32_t)(FALCON_DSP_CLIP_THR_12B - 1);
    const uint32_t clip_lim = (uint32_t)(2 * FALCON_DSP_CLIP_THR_12B - 1);
    const uint32_t pre_cnt = pre_n;
    for (uint8_t a = 0u; a < 4u; a++) {
        if (!(valid_mask & (1u << a)) || !pre_iq[a]) {
            out->dc_i[a] = 0;
            out->dc_q[a] = 0;
            out->clip_pct[a] = 0u;
            continue;
        }
        acts[n_act++] = a;
        if (pre_stats) {
            const falcon_dsp_blk_stats_t *st = &pre_stats[a];
            int32_t di = st->dc_i;
            int32_t dq = st->dc_q;
            if (di < -32768) di = -32768;
            if (di > 32767) di = 32767;
            if (dq < -32768) dq = -32768;
            if (dq > 32767) dq = 32767;
            out->dc_i[a] = (int16_t)di;
            out->dc_q[a] = (int16_t)dq;
            uint32_t clip_cnt = st->clip_cnt;
            if (clip_cnt > pre_cnt) clip_cnt = pre_cnt;
            out->clip_pct[a] = (uint8_t)((clip_cnt * 100u) / pre_cnt);
            int32_t pk = (int32_t)st->peak;
            if (pk > est_pk) est_pk = pk;
            continue;
        }
        const uint32_t *p32 = (const uint32_t *)(const void *)pre_iq[a];
        int32_t si = 0, sq = 0;
        int32_t mni = 32767, mxi = -32768, mnq = 32767, mxq = -32768;
        uint32_t clip_cnt = 0u;
        for (uint32_t k = 0u; k < pre_cnt; k++) {
            uint32_t w = p32[k];
            int32_t iv = (int16_t)(w & 0xffffu);
            int32_t qv = (int16_t)(w >> 16);
            si += iv;
            sq += qv;
            if (iv < mni) mni = iv;
            if (iv > mxi) mxi = iv;
            if (qv < mnq) mnq = qv;
            if (qv > mxq) mxq = qv;
            if ((uint32_t)(iv + (int32_t)clip_off) >= clip_lim ||
                (uint32_t)(qv + (int32_t)clip_off) >= clip_lim) {
                clip_cnt++;
            }
        }
        out->clip_pct[a] = (uint8_t)((clip_cnt * 100u) / pre_cnt);
        int32_t di = si / (int32_t)pre_cnt;
        int32_t dq = sq / (int32_t)pre_cnt;
        out->dc_i[a] = (int16_t)di;
        out->dc_q[a] = (int16_t)dq;
        int32_t pk = mxi - di;
        if (di - mni > pk) pk = di - mni;
        if (mxq - dq > pk) pk = mxq - dq;
        if (dq - mnq > pk) pk = dq - mnq;
        if (pk > est_pk) est_pk = pk;
    }
    if (n_act == 0u) return -1;

    /* Fused single-pass DC removal, downshift, DTCM pack (x_iq), and psum.
     * When pre_stats != NULL, rank clean/strong antennas directly from OP_DC_STATS
     * ac_energy and build x_iq/psum ONLY for top-2 scan antennas (lazily building the
     * remaining antennas in mode 1 only if best_corr < 0.55f). */
    int32_t rsh = 0;
    while ((est_pk >> rsh) > 320 && rsh < 6) rsh++;
    int32_t ant_tot_e[4] = { 0, 0, 0, 0 };
    uint8_t built_mask = 0u;
    if (!pre_stats) {
        for (uint32_t ia = 0u; ia < n_act; ia++) {
            uint8_t a = acts[ia];
            ant_tot_e[ia] = s2a_build_ant_xiq(pre_iq[a], pre_n, out->dc_i[a], out->dc_q[a],
                                              rsh, scr->x_iq[ia], scr->psum[ia]);
        }
        built_mask = (uint8_t)((1u << n_act) - 1u);
    } else {
        for (uint32_t ia = 0u; ia < n_act; ia++) {
            uint8_t a = acts[ia];
            ant_tot_e[ia] = (int32_t)pre_stats[a].ac_energy;
        }
    }
    out->in_shift = falcon_s2a_pick_in_shift(est_pk + (est_pk >> 3));

    /* Select best_ant (prefer clip_pct < 20%) and top-2 non-clipping scan antennas */
    uint32_t best_ia = 0u;
    {
        int32_t best_clean_e = -1, best_any_e = -1;
        uint32_t best_clean_ia = 0u, best_any_ia = 0u;
        for (uint32_t ia = 0u; ia < n_act; ia++) {
            uint8_t a = acts[ia];
            if (ant_tot_e[ia] > best_any_e) { best_any_e = ant_tot_e[ia]; best_any_ia = ia; }
            if (out->clip_pct[a] < 20u && ant_tot_e[ia] > best_clean_e) {
                best_clean_e = ant_tot_e[ia];
                best_clean_ia = ia;
            }
        }
        best_ia = (best_clean_e >= 0) ? best_clean_ia : best_any_ia;
        out->best_ant = acts[best_ia];
        out->best_peak_sq = 0;
        out->best_ac_en = ant_tot_e[best_ia];
    }

    uint32_t scan_ia[2] = { 0u, 0u };
    uint32_t n_scan = 0u;
    if (n_act <= 2u) {
        for (uint32_t ia = 0u; ia < n_act; ia++) scan_ia[n_scan++] = ia;
    } else {
        int32_t s0_e = -1, s1_e = -1;
        uint32_t s0 = 0u, s1 = 0u;
        for (uint32_t ia = 0u; ia < n_act; ia++) {
            if (out->clip_pct[acts[ia]] >= 20u) continue;
            if (ant_tot_e[ia] > s0_e) { s1_e = s0_e; s1 = s0; s0_e = ant_tot_e[ia]; s0 = ia; }
            else if (ant_tot_e[ia] > s1_e) { s1_e = ant_tot_e[ia]; s1 = ia; }
        }
        if (s0_e >= 0) { scan_ia[n_scan++] = s0; }
        if (s1_e >= 0) { scan_ia[n_scan++] = s1; }
        if (n_scan < 2u) {
            for (uint32_t ia = 0u; ia < n_act && n_scan < 2u; ia++) {
                if (n_scan == 1u && ia == scan_ia[0]) continue;
                int32_t best_rem = -1;
                uint32_t pick = ia;
                for (uint32_t j = 0u; j < n_act; j++) {
                    if (n_scan == 1u && j == scan_ia[0]) continue;
                    if (ant_tot_e[j] > best_rem) { best_rem = ant_tot_e[j]; pick = j; }
                }
                scan_ia[n_scan++] = pick;
            }
        }
    }
    if (pre_stats) {
        for (uint32_t i = 0u; i < n_scan; i++) {
            uint32_t ia = scan_ia[i];
            if (!(built_mask & (1u << ia))) {
                uint8_t a = acts[ia];
                ant_tot_e[ia] = s2a_build_ant_xiq(pre_iq[a], pre_n, out->dc_i[a], out->dc_q[a],
                                                  rsh, scr->x_iq[ia], scr->psum[ia]);
                built_mask |= (uint8_t)(1u << ia);
            }
        }
        if (!(built_mask & (1u << best_ia))) {
            uint8_t a = acts[best_ia];
            ant_tot_e[best_ia] = s2a_build_ant_xiq(pre_iq[a], pre_n, out->dc_i[a], out->dc_q[a],
                                                   rsh, scr->x_iq[best_ia], scr->psum[best_ia]);
            built_mask |= (uint8_t)(1u << best_ia);
        }
        out->best_ac_en = scr->psum[best_ia][pre_n];
    }

    static const int k_aliases[3] = { 0, -1, 1 };
    const float inv_ltf_e = FALCON_S2A_INV_LTF_E;
    uint32_t search_end = (pre_n > 384u) ? 384u : pre_n;
    float best_corr = 0.0f;
    float best_cfo = 0.0f;
    uint32_t best_ltf1 = 0u;
    uint32_t mode_ia[4];

    /* Mode 0: top-2 non-clipping antennas; Mode 1 (4-ant fallback): only if best_corr < 0.55f */
    int allow_m1_fade = 0;
    for (int mode = 0; mode < 2; mode++) {
        uint32_t n_use;
        if (mode == 0) {
            n_use = n_scan;
            for (uint32_t i = 0u; i < n_use; i++) mode_ia[i] = scan_ia[i];
        } else {
            if (best_corr >= 0.55f || n_act <= n_scan || (!allow_m1_fade && best_corr < 0.25f)) break;
            n_use = n_act;
            for (uint32_t i = 0u; i < n_use; i++) {
                mode_ia[i] = i;
                if (!(built_mask & (1u << i))) {
                    uint8_t a = acts[i];
                    ant_tot_e[i] = s2a_build_ant_xiq(pre_iq[a], pre_n, out->dc_i[a], out->dc_q[a],
                                                     rsh, scr->x_iq[i], scr->psum[i]);
                    built_mask |= (uint8_t)(1u << i);
                }
            }
        }

        /* 1. Sliding-window O(search_end) lag-16 STF autocorr (division-free peak scan) */
        scr->p_r[0] = 0;
        scr->p_i[0] = 0;
        scr->p_e[0] = 0;
        if (n_use == 2u) {
            const uint32_t *x0 = scr->x_iq[mode_ia[0]];
            const uint32_t *x1 = scr->x_iq[mode_ia[1]];
            for (uint32_t k = 0u; k < 16u; k++) {
                scr->p_r[k + 1u] = 0;
                scr->p_i[k + 1u] = 0;
                scr->p_e[k + 1u] = 0;
            }
            int32_t pr = 0, pi = 0, pe = 0;
            for (uint32_t k = 16u; k < search_end; k++) {
                uint32_t wa0 = x0[k], wb0 = x0[k - 16u];
                uint32_t wa1 = x1[k], wb1 = x1[k - 16u];
                pr = s2a_smlad(wa0, wb0, pr);
                pi = s2a_smlsdx_ba(wa0, wb0, pi);
                pe += s2a_smuad(wa0);
                pr = s2a_smlad(wa1, wb1, pr);
                pi = s2a_smlsdx_ba(wa1, wb1, pi);
                pe += s2a_smuad(wa1);
                scr->p_r[k + 1u] = pr;
                scr->p_i[k + 1u] = pi;
                scr->p_e[k + 1u] = pe;
            }
        } else {
            int32_t pr = 0, pi = 0, pe = 0;
            for (uint32_t k = 0u; k < search_end; k++) {
                if (k >= 16u) {
                    for (uint32_t i = 0u; i < n_use; i++) {
                        uint32_t ia = mode_ia[i];
                        uint32_t wa = scr->x_iq[ia][k];
                        uint32_t wb = scr->x_iq[ia][k - 16u];
                        pr = s2a_smlad(wa, wb, pr);
                        pi = s2a_smlsdx_ba(wa, wb, pi);
                        pe += s2a_smuad(wa);
                    }
                }
                scr->p_r[k + 1u] = pr;
                scr->p_i[k + 1u] = pi;
                scr->p_e[k + 1u] = pe;
            }
        }

        float best_num = 0.0f, best_den = 1.0f;
        float best_rr = 0.0f, best_ri = 0.0f;
        uint32_t stf_pos = 0u;
        int have_stf = 0;
        for (uint32_t i = 16u; i + 48u < search_end; i += 4u) {
            int32_t rr = scr->p_r[i + 48u] - scr->p_r[i];
            int32_t ri = scr->p_i[i + 48u] - scr->p_i[i];
            int32_t ee = scr->p_e[i + 48u] - scr->p_e[i];
            if (ee > 200) {
                float fr = (float)rr, fi = (float)ri, fe = (float)ee;
                float num = fr * fr + fi * fi;
                float den = fe * fe;
                if (!have_stf || num * best_den > best_num * den) {
                    best_num = num;
                    best_den = den;
                    best_rr = fr;
                    best_ri = fi;
                    stf_pos = i;
                    have_stf = 1;
                }
            }
        }
        if (!have_stf) continue;
        float peak_stf = best_num / best_den;
        if (peak_stf < 0.25f) {
            /* Pure noise / dead burst: fail before any L-LTF Pass 0/1 search. */
            if (mode == 0 && n_act > n_scan) continue;
            return -2;
        }

        float cfo_coarse = s2a_atan2f(best_ri, best_rr) * (1.0f / 16.0f);
        float thr16 = (0.55f * best_num) / best_den;
        uint32_t stf_end = stf_pos;
        for (uint32_t j = stf_pos; j + 48u < search_end; j += 4u) {
            int32_t rr = scr->p_r[j + 48u] - scr->p_r[j];
            int32_t ri = scr->p_i[j + 48u] - scr->p_i[j];
            int32_t ee = scr->p_e[j + 48u] - scr->p_e[j];
            if (ee > 200) {
                float fr = (float)rr, fi = (float)ri, fe = (float)ee;
                if (fr * fr + fi * fi >= thr16 * (fe * fe)) stf_end = j;
            }
        }

        uint32_t ltf_lo = (stf_pos > 48u) ? (stf_pos - 48u) : 0u;
        uint32_t ltf_hi = stf_pos + 240u;
        if (ltf_hi + 128u > pre_n) ltf_hi = (pre_n > 128u) ? (pre_n - 128u) : 0u;
        if (ltf_hi <= ltf_lo) continue;

        /* 2. Tight lag-64 right-edge detector around STF plateau end (division-free peak scan) */
        uint32_t est_ltf = stf_end + 80u;
        uint32_t l64_lo = (est_ltf > 48u) ? (est_ltf - 48u) : 0u;
        uint32_t l64_hi = est_ltf + 48u;
        uint32_t max_l64 = (pre_n > 128u) ? (pre_n - 128u) : 0u;
        if (l64_hi > max_l64) l64_hi = max_l64;
        if (l64_lo < ltf_lo) l64_lo = ltf_lo;
        if (l64_hi > ltf_hi) l64_hi = ltf_hi;
        if (l64_hi <= l64_lo + 4u) {
            l64_lo = ltf_lo;
            l64_hi = ltf_hi;
        }
        uint32_t p64_lim = l64_hi + 64u;
        if (p64_lim + 64u > pre_n) p64_lim = pre_n - 64u;

        scr->p_r[l64_lo] = 0;
        scr->p_i[l64_lo] = 0;
        scr->p_e[l64_lo] = 0;
        if (n_use == 2u) {
            const uint32_t *x0 = scr->x_iq[mode_ia[0]];
            const uint32_t *x1 = scr->x_iq[mode_ia[1]];
            int32_t pr = 0, pi = 0, pe = 0;
            for (uint32_t k = l64_lo; k < p64_lim; k++) {
                uint32_t wb0 = x0[k], wa0 = x0[k + 64u];
                uint32_t wb1 = x1[k], wa1 = x1[k + 64u];
                pr = s2a_smlad(wa0, wb0, pr);
                pi = s2a_smlsdx_ba(wa0, wb0, pi);
                pe += (s2a_smuad(wa0) + s2a_smuad(wb0)) >> 1;
                pr = s2a_smlad(wa1, wb1, pr);
                pi = s2a_smlsdx_ba(wa1, wb1, pi);
                pe += (s2a_smuad(wa1) + s2a_smuad(wb1)) >> 1;
                scr->p_r[k + 1u] = pr;
                scr->p_i[k + 1u] = pi;
                scr->p_e[k + 1u] = pe;
            }
        } else {
            int32_t pr = 0, pi = 0, pe = 0;
            for (uint32_t k = l64_lo; k < p64_lim; k++) {
                for (uint32_t i = 0u; i < n_use; i++) {
                    uint32_t ia = mode_ia[i];
                    uint32_t wb = scr->x_iq[ia][k];
                    uint32_t wa = scr->x_iq[ia][k + 64u];
                    pr = s2a_smlad(wa, wb, pr);
                    pi = s2a_smlsdx_ba(wa, wb, pi);
                    pe += (s2a_smuad(wa) + s2a_smuad(wb)) >> 1;
                }
                scr->p_r[k + 1u] = pr;
                scr->p_i[k + 1u] = pi;
                scr->p_e[k + 1u] = pe;
            }
        }

        float peak_num64 = 0.0f, peak_den64 = 1.0f;
        uint32_t pos_end_even = l64_lo;
        for (uint32_t pos = l64_lo; pos < l64_hi; pos += 2u) {
            int32_t rr = scr->p_r[pos + 64u] - scr->p_r[pos];
            int32_t ri = scr->p_i[pos + 64u] - scr->p_i[pos];
            int32_t ee = scr->p_e[pos + 64u] - scr->p_e[pos];
            float num64 = 0.0f, den64 = 1.0f;
            if (ee > 200) {
                float fr = (float)rr, fi = (float)ri, fe = (float)ee;
                num64 = fr * fr + fi * fi;
                den64 = fe * fe;
                if (num64 * peak_den64 > peak_num64 * den64) {
                    peak_num64 = num64;
                    peak_den64 = den64;
                }
            }
            scr->m64_arr[pos] = num64;
            scr->c32_sc[pos] = den64;
            pos_end_even = pos;
        }
        if (peak_num64 <= 0.12f * peak_den64) {
            if (mode == 0 && n_act > n_scan && peak_stf >= 0.40f) {
                allow_m1_fade = 1;
                continue;
            }
            return -2;
        }
        float peak_l64 = peak_num64 / peak_den64;
        uint32_t right_edge = (l64_lo + l64_hi) >> 1;
        if (peak_num64 > 0.15f * peak_den64) {
            float thr64 = (0.90f * peak_num64) / peak_den64;
            for (uint32_t pos = pos_end_even; ; pos -= 2u) {
                if (scr->m64_arr[pos] >= thr64 * scr->c32_sc[pos]) {
                    right_edge = pos;
                    break;
                }
                if (pos <= l64_lo) break;
            }
            if (right_edge + 1u < l64_hi && right_edge + 65u <= p64_lim) {
                int32_t rr = scr->p_r[right_edge + 65u] - scr->p_r[right_edge + 1u];
                int32_t ri = scr->p_i[right_edge + 65u] - scr->p_i[right_edge + 1u];
                int32_t ee = scr->p_e[right_edge + 65u] - scr->p_e[right_edge + 1u];
                if (ee > 200) {
                    float fr = (float)rr, fi = (float)ri, fe = (float)ee;
                    if (fr * fr + fi * fi >= thr64 * (fe * fe)) right_edge += 1u;
                }
            }
        }
        uint32_t win_lo = (right_edge > ltf_lo + 12u) ? (right_edge - 12u) : ltf_lo;
        uint32_t win_hi = (right_edge + 4u < ltf_hi) ? (right_edge + 4u) : ltf_hi;
        uint32_t fb_lo = (right_edge > ltf_lo + 24u) ? (right_edge - 24u) : ltf_lo;
        uint32_t fb_hi = (right_edge + 24u < ltf_hi) ? (right_edge + 24u) : ltf_hi;
        if (fb_hi <= fb_lo) {
            fb_lo = win_lo;
            fb_hi = win_hi;
        }

        /* 3. L-LTF1+2 matched filter (Q15 phasor recurrence + 32-tap SMLAD + div/sqrt-free 64-tap).
         * Mode 1 (4-ant retry) is capped to Pass 0 only so a failed noise burst stays <700us M7. */
        const int pass_end = (mode == 0) ? 2 : 1;
        for (int pass = 0; pass < pass_end; pass++) {
            uint32_t slo = (pass == 0) ? win_lo : fb_lo;
            uint32_t shi = (pass == 0) ? win_hi : fb_hi;
            if (pass == 1 && (best_corr >= 0.45f || peak_l64 < 0.20f)) break;
            uint32_t rot_end = shi + 128u;
            if (rot_end > pre_n) rot_end = pre_n;
            const int n_aliases = (pass == 0) ? 3 : 1;

            for (int ai = 0; ai < n_aliases; ai++) {
                float cfo_try = cfo_coarse + (float)k_aliases[ai] * (FALCON_S2A_2PI / 16.0f);
                float dc_f, ds_f;
                s2a_sincosf_exact(-cfo_try, &dc_f, &ds_f);
                int32_t dr = s2a_lrintf(dc_f * 32767.0f);
                int32_t di = s2a_lrintf(ds_f * 32767.0f);
                uint32_t d_pk = s2a_pack_iq16((int16_t)dr, (int16_t)di);

                if (n_use == 2u) {
                    const uint32_t *x0 = scr->x_iq[mode_ia[0]];
                    const uint32_t *x1 = scr->x_iq[mode_ia[1]];
                    uint32_t *r0 = scr->rot_iq[mode_ia[0]];
                    uint32_t *r1 = scr->rot_iq[mode_ia[1]];
                    for (uint32_t k0 = slo; k0 < rot_end; k0 += 64u) {
                        uint32_t k1 = (k0 + 64u < rot_end) ? (k0 + 64u) : rot_end;
                        float pc, ps;
                        s2a_sincosf_exact(-cfo_try * (float)k0, &pc, &ps);
                        int32_t cr = s2a_lrintf(pc * 32767.0f);
                        int32_t ci = s2a_lrintf(ps * 32767.0f);
                        for (uint32_t k = k0; k < k1; k++) {
                            uint32_t c_pk = s2a_pack_iq16((int16_t)cr, (int16_t)ci);
                            uint32_t w0 = x0[k], w1 = x1[k];
                            int16_t rr0 = (int16_t)((s2a_smusd_ab(w0, c_pk) + 16384) >> 15);
                            int16_t ri0 = (int16_t)((s2a_smuadx_ab(w0, c_pk) + 16384) >> 15);
                            int16_t rr1 = (int16_t)((s2a_smusd_ab(w1, c_pk) + 16384) >> 15);
                            int16_t ri1 = (int16_t)((s2a_smuadx_ab(w1, c_pk) + 16384) >> 15);
                            r0[k] = s2a_pack_iq16(rr0, ri0);
                            r1[k] = s2a_pack_iq16(rr1, ri1);
                            int32_t ncr = (s2a_smusd_ab(c_pk, d_pk) + 16384) >> 15;
                            int32_t nci = (s2a_smuadx_ab(c_pk, d_pk) + 16384) >> 15;
                            cr = ncr;
                            ci = nci;
                        }
                    }
                } else {
                    for (uint32_t k0 = slo; k0 < rot_end; k0 += 64u) {
                        uint32_t k1 = (k0 + 64u < rot_end) ? (k0 + 64u) : rot_end;
                        float pc, ps;
                        s2a_sincosf_exact(-cfo_try * (float)k0, &pc, &ps);
                        int32_t cr = s2a_lrintf(pc * 32767.0f);
                        int32_t ci = s2a_lrintf(ps * 32767.0f);
                        for (uint32_t k = k0; k < k1; k++) {
                            uint32_t c_pk = s2a_pack_iq16((int16_t)cr, (int16_t)ci);
                            for (uint32_t i = 0u; i < n_use; i++) {
                                uint32_t ia = mode_ia[i];
                                uint32_t wx = scr->x_iq[ia][k];
                                int16_t rr = (int16_t)((s2a_smusd_ab(wx, c_pk) + 16384) >> 15);
                                int16_t ri = (int16_t)((s2a_smuadx_ab(wx, c_pk) + 16384) >> 15);
                                scr->rot_iq[ia][k] = s2a_pack_iq16(rr, ri);
                            }
                            int32_t ncr = (s2a_smusd_ab(c_pk, d_pk) + 16384) >> 15;
                            int32_t nci = (s2a_smuadx_ab(c_pk, d_pk) + 16384) >> 15;
                            cr = ncr;
                            ci = nci;
                        }
                    }
                }

                uint32_t c_lim = (rot_end > 32u) ? (rot_end - 32u) : 0u;
                uint32_t p1_end = (shi < c_lim) ? shi : c_lim;
                uint32_t p2_lo  = (slo + 64u > p1_end) ? (slo + 64u) : p1_end;
                uint32_t p2_end = (shi + 64u < c_lim) ? (shi + 64u) : c_lim;
                if (n_use == 2u) {
                    const uint32_t *r0 = scr->rot_iq[mode_ia[0]];
                    const uint32_t *r1 = scr->rot_iq[mode_ia[1]];
                    const int32_t *ps0 = scr->psum[mode_ia[0]];
                    const int32_t *ps1 = scr->psum[mode_ia[1]];
                    for (uint32_t p = slo; p < p1_end; p++) {
                        int32_t e0 = ps0[p + 32u] - ps0[p];
                        int32_t e1 = ps1[p + 32u] - ps1[p];
                        float sc = 0.0f;
                        if (e0 > 0 && e1 > 0) {
                            int32_t d0r, d0i, d1r, d1i;
                            s2a_dot_pack32_2ant(&r0[p], &r1[p], 32u, &d0r, &d0i, &d1r, &d1i);
                            float n0 = (float)d0r * (float)d0r + (float)d0i * (float)d0i;
                            float n1 = (float)d1r * (float)d1r + (float)d1i * (float)d1i;
                            float fe0 = (float)e0, fe1 = (float)e1;
                            sc = (n0 * fe1 + n1 * fe0) / (fe0 * fe1);
                        } else if (e0 > 0) {
                            int32_t d0r, d0i;
                            s2a_dot_pack32(&r0[p], 32u, &d0r, &d0i);
                            sc = ((float)d0r * (float)d0r + (float)d0i * (float)d0i) / (float)e0;
                        } else if (e1 > 0) {
                            int32_t d1r, d1i;
                            s2a_dot_pack32(&r1[p], 32u, &d1r, &d1i);
                            sc = ((float)d1r * (float)d1r + (float)d1i * (float)d1i) / (float)e1;
                        }
                        scr->c32_sc[p] = sc;
                    }
                    for (uint32_t p = p2_lo; p < p2_end; p++) {
                        int32_t e0 = ps0[p + 32u] - ps0[p];
                        int32_t e1 = ps1[p + 32u] - ps1[p];
                        float sc = 0.0f;
                        if (e0 > 0 && e1 > 0) {
                            int32_t d0r, d0i, d1r, d1i;
                            s2a_dot_pack32_2ant(&r0[p], &r1[p], 32u, &d0r, &d0i, &d1r, &d1i);
                            float n0 = (float)d0r * (float)d0r + (float)d0i * (float)d0i;
                            float n1 = (float)d1r * (float)d1r + (float)d1i * (float)d1i;
                            float fe0 = (float)e0, fe1 = (float)e1;
                            sc = (n0 * fe1 + n1 * fe0) / (fe0 * fe1);
                        } else if (e0 > 0) {
                            int32_t d0r, d0i;
                            s2a_dot_pack32(&r0[p], 32u, &d0r, &d0i);
                            sc = ((float)d0r * (float)d0r + (float)d0i * (float)d0i) / (float)e0;
                        } else if (e1 > 0) {
                            int32_t d1r, d1i;
                            s2a_dot_pack32(&r1[p], 32u, &d1r, &d1i);
                            sc = ((float)d1r * (float)d1r + (float)d1i * (float)d1i) / (float)e1;
                        }
                        scr->c32_sc[p] = sc;
                    }
                } else {
                    for (uint32_t p = slo; p < p1_end; p++) {
                        float sc = 0.0f;
                        for (uint32_t i = 0u; i < n_use; i++) {
                            uint32_t ia = mode_ia[i];
                            int32_t e = scr->psum[ia][p + 32u] - scr->psum[ia][p];
                            if (e <= 0) continue;
                            int32_t d1r = 0, d1i = 0;
                            s2a_dot_pack32(&scr->rot_iq[ia][p], 32u, &d1r, &d1i);
                            sc += ((float)d1r * (float)d1r + (float)d1i * (float)d1i) / (float)e;
                        }
                        scr->c32_sc[p] = sc;
                    }
                    for (uint32_t p = p2_lo; p < p2_end; p++) {
                        float sc = 0.0f;
                        for (uint32_t i = 0u; i < n_use; i++) {
                            uint32_t ia = mode_ia[i];
                            int32_t e = scr->psum[ia][p + 32u] - scr->psum[ia][p];
                            if (e <= 0) continue;
                            int32_t d1r = 0, d1i = 0;
                            s2a_dot_pack32(&scr->rot_iq[ia][p], 32u, &d1r, &d1i);
                            sc += ((float)d1r * (float)d1r + (float)d1i * (float)d1i) / (float)e;
                        }
                        scr->c32_sc[p] = sc;
                    }
                }

                float best_sq = 0.0f;
                uint32_t coarse_pos = slo;
                for (uint32_t pos = slo; pos < shi; pos++) {
                    float m_sq = scr->c32_sc[pos] + scr->c32_sc[pos + 64u];
                    if (m_sq > best_sq) {
                        best_sq = m_sq;
                        coarse_pos = pos;
                    }
                }

                uint32_t f_lo = (coarse_pos > slo + 2u) ? (coarse_pos - 2u) : slo;
                uint32_t f_hi = (coarse_pos + 3u < shi) ? (coarse_pos + 3u) : shi;
                float cand_best_num = 0.0f, cand_best_den = 1.0f;
                uint32_t cand_pos = coarse_pos;
                for (uint32_t pos = f_lo; pos < f_hi; pos++) {
                    float num = 0.0f, den = 0.0f;
                    for (uint32_t i = 0u; i < n_use; i++) {
                        uint32_t ia = mode_ia[i];
                        int32_t e1 = (scr->psum[ia][pos + 64u] - scr->psum[ia][pos]) << 2;
                        int32_t e2 = (scr->psum[ia][pos + 128u] - scr->psum[ia][pos + 64u]) << 2;
                        if (e1 <= 0 || e2 <= 0) continue;
                        int32_t c1r = 0, c1i = 0, c2r = 0, c2i = 0;
                        s2a_dot_pack32(&scr->rot_iq[ia][pos], 64u, &c1r, &c1i);
                        s2a_dot_pack32(&scr->rot_iq[ia][pos + 64u], 64u, &c2r, &c2i);
                        num += (float)c1r * (float)c1r + (float)c1i * (float)c1i +
                               (float)c2r * (float)c2r + (float)c2i * (float)c2i;
                        den += (float)(e1 + e2);
                    }
                    if (den > 0.0f && num * cand_best_den > cand_best_num * den) {
                        cand_best_num = num;
                        cand_best_den = den;
                        cand_pos = pos;
                    }
                }
                float cand_best = (cand_best_num > 0.0f) ? (s2a_sqrtf(cand_best_num / cand_best_den) * inv_ltf_e) : 0.0f;
                if (cand_best > best_corr) {
                    best_corr = cand_best;
                    best_cfo = cfo_try;
                    best_ltf1 = cand_pos;
                }
                if (ai == 0 && best_corr >= 0.55f) break;
            }
        }
    }

    if (best_corr < 0.30f || best_ltf1 + 128u + 80u > pre_n + 64u) return -2;

    /* 4. Direct 64-tap conjugate dot-product fine CFO across active non-clipping ants.
     *    For any antenna not yet packed into scr->x_iq (lazy 2-ant fast path), read ONLY
     *    [best_ltf1 .. best_ltf1 + 128) directly from pre_iq so the other 384 samps stay untouched. */
    int32_t fr = 0, fi = 0;
    uint32_t cfo_used = 0u;
    uint32_t rsh_q_cfo = (uint32_t)(16 + rsh);
    for (int pass_cfo = 0; pass_cfo < 2; pass_cfo++) {
        if (pass_cfo == 1 && cfo_used > 0u) break;
        for (uint32_t ia = 0u; ia < n_act; ia++) {
            uint8_t a = acts[ia];
            if (pass_cfo == 0 && out->clip_pct[a] >= 20u) continue;
            if (built_mask & (1u << ia)) {
                const uint32_t *xb = &scr->x_iq[ia][best_ltf1];
                const uint32_t *xa = &scr->x_iq[ia][best_ltf1 + 64u];
                for (uint32_t k = 0u; k < 64u; k++) {
                    uint32_t wb = xb[k], wa = xa[k];
                    fr = s2a_smlad(wa, wb, fr);
                    fi = s2a_smlsdx_ba(wa, wb, fi);
                }
            } else {
                const uint32_t *p32 = (const uint32_t *)(const void *)pre_iq[a];
                uint32_t dc_pk = s2a_pack_iq16(out->dc_i[a], out->dc_q[a]);
                for (uint32_t k = 0u; k < 64u; k++) {
                    uint32_t wb = s2a_qsub16(p32[best_ltf1 + k], dc_pk);
                    uint32_t wa = s2a_qsub16(p32[best_ltf1 + 64u + k], dc_pk);
                    if (rsh != 0) {
                        wb = s2a_pack_iq16((int16_t)(((int32_t)(int16_t)(wb & 0xffffu)) >> rsh),
                                           (int16_t)(((int32_t)wb) >> rsh_q_cfo));
                        wa = s2a_pack_iq16((int16_t)(((int32_t)(int16_t)(wa & 0xffffu)) >> rsh),
                                           (int16_t)(((int32_t)wa) >> rsh_q_cfo));
                    }
                    fr = s2a_smlad(wa, wb, fr);
                    fi = s2a_smlsdx_ba(wa, wb, fi);
                }
            }
            cfo_used++;
        }
    }
    float raw_ang = s2a_atan2f((float)fi, (float)fr);
    float d_ang = raw_ang - 64.0f * best_cfo;
    d_ang -= FALCON_S2A_2PI * (float)s2a_lrintf(d_ang * (1.0f / FALCON_S2A_2PI));
    out->t_ltf1 = best_ltf1;
    out->dphi_rad = best_cfo + d_ang * (1.0f / 64.0f);
    out->best_corr = best_corr;
    float fs_hz = (bw_mhz == 20u) ? 20000000.0f : 10000000.0f;
    out->cfo_hz = s2a_lrintf(out->dphi_rad * fs_hz / FALCON_S2A_2PI);
    if (out_best_ia) *out_best_ia = best_ia;

    /* 5. Free PA-compression kurtosis check directly from 0-wait-state DTCM x_iq[best_ia] */
    if (compute_pa) {
        out->pa_comp = falcon_s2a_compute_kurtosis_from_scr(scr, best_ia, best_ltf1, pre_n);
        out->pa_valid = 1u;
    }
    return 0;
}

static inline int falcon_s2a_sync_preamble_ex(const int16_t *const pre_iq[4],
                                              uint32_t pre_n,
                                              uint8_t valid_mask,
                                              uint8_t bw_mhz,
                                              const falcon_dsp_blk_stats_t *pre_stats,
                                              falcon_s2a_sync_scratch_t *scr,
                                              falcon_s2a_sync_t *out)
{
    return falcon_s2a_sync_preamble_core(pre_iq, pre_n, valid_mask, bw_mhz,
                                         pre_stats, scr, out, 1, NULL);
}

static inline int falcon_s2a_sync_preamble(const int16_t *const pre_iq[4],
                                           uint32_t pre_n,
                                           uint8_t valid_mask,
                                           uint8_t bw_mhz,
                                           falcon_s2a_sync_scratch_t *scr,
                                           falcon_s2a_sync_t *out)
{
    return falcon_s2a_sync_preamble_ex(pre_iq, pre_n, valid_mask, bw_mhz, NULL, scr, out);
}

static inline void s2a_rot_cfo_phase(int16_t yr, int16_t yi, float phase_rad, float *or_, float *oi)
{
    const float rad_to_lut = (float)FALCON_S2A_TRIG_N / FALCON_S2A_2PI;
    uint32_t idx = (uint32_t)s2a_lrintf(-phase_rad * rad_to_lut) & (FALCON_S2A_TRIG_N - 1u);
    float c = (float)s2a_cos_q15(idx) * (1.0f / 32767.0f);
    float s = (float)s2a_sin_q15(idx) * (1.0f / 32767.0f);
    *or_ = (float)yr * c - (float)yi * s;
    *oi = (float)yr * s + (float)yi * c;
}

static inline uint8_t falcon_s2a_htsig_crc8(const uint8_t *bits, size_t n_bits)
{
    uint8_t reg = 0xFFu;
    for (size_t i = 0u; i < n_bits; i++) {
        uint8_t fb = (uint8_t)(((reg >> 7) ^ (bits[i] & 1u)) & 1u);
        reg = (uint8_t)(reg << 1);
        if (fb) reg ^= 0x07u;
    }
    return (uint8_t)(~reg);
}

static inline uint8_t s2a_parity7(uint8_t x)
{
    x ^= (uint8_t)(x >> 4);
    x ^= (uint8_t)(x >> 2);
    x ^= (uint8_t)(x >> 1);
    return (uint8_t)(x & 1u);
}

/* Fast 32-butterfly K=7 (133_8/171_8) Rate-1/2 soft Viterbi for L-SIG (24) & HT-SIG (48).
 * Packed int16x2 path metrics (pm0/pm1) + compact 2-word traceback matrix (tb_lo/tb_hi).
 * Constant offset 14 cancels from every ACS compare; max |pm| <= 2048 + 64*14 = 2944 << 32767. */
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
#define S2A_VIT_PAIR_ARM(K, OP_A, OP_B, CUR, NXT, BM, Z, ONE, D) do {          \
    uint32_t _p0 = (CUR)[(K)], _p1 = (CUR)[(K) + 16u];                         \
    uint32_t _t0, _t1, _m0, _m1, _g0;                                          \
    __asm__(                                                                    \
        OP_A " %[t0], %[p0], %[bm]\n\t"                                        \
        OP_B " %[t1], %[p1], %[bm]\n\t"                                        \
        "ssub16 %[m0], %[t1], %[t0]\n\t"                                       \
        "sel    %[m0], %[t0], %[t1]\n\t"                                       \
        "sel    %[g0], %[z],  %[one]\n\t"                                      \
        OP_B " %[t0], %[p0], %[bm]\n\t"                                        \
        OP_A " %[t1], %[p1], %[bm]\n\t"                                        \
        "ssub16 %[m1], %[t1], %[t0]\n\t"                                       \
        "sel    %[m1], %[t0], %[t1]\n\t"                                       \
        "sel    %[t0], %[z],  %[one]\n\t"                                      \
        "orr    %[g0], %[g0], %[t0], lsl #1\n\t"                               \
        "orr    %[d],  %[g0], %[d],  lsl #2\n\t"                               \
        "pkhbt  %[t0], %[m0], %[m1], lsl #16\n\t"                              \
        "pkhtb  %[m1], %[m1], %[m0], asr #16\n\t"                              \
        "strd   %[t0], %[m1], [%[nxt], #" #K "*8]"                             \
        : [t0]"=&r"(_t0), [t1]"=&r"(_t1), [m0]"=&r"(_m0),                      \
          [m1]"=&r"(_m1), [g0]"=&r"(_g0), [d]"+r"(D)                           \
        : [p0]"r"(_p0), [p1]"r"(_p1), [bm]"r"(BM), [nxt]"r"(NXT),              \
          [z]"r"(Z), [one]"r"(ONE)                                             \
        : "cc", "memory");                                                     \
} while (0)
#endif

static inline void falcon_s2a_viterbi_r12_small(const int8_t *llrs, size_t n_bits, uint8_t *out_bits)
{
    if (!llrs || !out_bits || n_bits == 0u || n_bits > 64u) return;
    uint32_t tb_lo[64], tb_hi[64];

#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
    uint32_t pm0[32], pm1[32];
    uint32_t *cur = pm0, *nxt = pm1;
    const uint32_t z_val = 0u, one_val = 0x00010001u;
    cur[0] = 0x08000000u;
    for (unsigned i = 1u; i < 32u; i++) cur[i] = 0x08000800u;

    for (size_t t = 0u; t < n_bits; t++) {
        int r0 = (int)llrs[2u * t];
        int r1 = (int)llrs[2u * t + 1u];
        if (r0 > 7) r0 = 7; else if (r0 < -7) r0 = -7;
        if (r1 > 7) r1 = 7; else if (r1 < -7) r1 = -7;
        uint32_t bm_lo = s2a_pack_iq16((int16_t)(r0 + r1), (int16_t)(r0 - r1));

        uint32_t d_lo = 0u;
        S2A_VIT_PAIR_ARM(7, "sadd16", "ssub16", cur, nxt, bm_lo, z_val, one_val, d_lo);
        S2A_VIT_PAIR_ARM(6, "ssub16", "sadd16", cur, nxt, bm_lo, z_val, one_val, d_lo);
        S2A_VIT_PAIR_ARM(5, "ssub16", "sadd16", cur, nxt, bm_lo, z_val, one_val, d_lo);
        S2A_VIT_PAIR_ARM(4, "sadd16", "ssub16", cur, nxt, bm_lo, z_val, one_val, d_lo);
        S2A_VIT_PAIR_ARM(3, "sadd16", "ssub16", cur, nxt, bm_lo, z_val, one_val, d_lo);
        S2A_VIT_PAIR_ARM(2, "ssub16", "sadd16", cur, nxt, bm_lo, z_val, one_val, d_lo);
        S2A_VIT_PAIR_ARM(1, "ssub16", "sadd16", cur, nxt, bm_lo, z_val, one_val, d_lo);
        S2A_VIT_PAIR_ARM(0, "sadd16", "ssub16", cur, nxt, bm_lo, z_val, one_val, d_lo);
        tb_lo[t] = d_lo;

        uint32_t bm_hi = (bm_lo >> 16) | (bm_lo << 16);
        uint32_t d_hi = 0u;
        S2A_VIT_PAIR_ARM(15, "ssub16", "sadd16", cur, nxt, bm_hi, z_val, one_val, d_hi);
        S2A_VIT_PAIR_ARM(14, "sadd16", "ssub16", cur, nxt, bm_hi, z_val, one_val, d_hi);
        S2A_VIT_PAIR_ARM(13, "sadd16", "ssub16", cur, nxt, bm_hi, z_val, one_val, d_hi);
        S2A_VIT_PAIR_ARM(12, "ssub16", "sadd16", cur, nxt, bm_hi, z_val, one_val, d_hi);
        S2A_VIT_PAIR_ARM(11, "ssub16", "sadd16", cur, nxt, bm_hi, z_val, one_val, d_hi);
        S2A_VIT_PAIR_ARM(10, "sadd16", "ssub16", cur, nxt, bm_hi, z_val, one_val, d_hi);
        S2A_VIT_PAIR_ARM( 9, "sadd16", "ssub16", cur, nxt, bm_hi, z_val, one_val, d_hi);
        S2A_VIT_PAIR_ARM( 8, "ssub16", "sadd16", cur, nxt, bm_hi, z_val, one_val, d_hi);
        tb_hi[t] = d_hi;

        uint32_t *tmp = cur; cur = nxt; nxt = tmp;
    }
#else
    int16_t pm0[64], pm1[64];
    int16_t *cur = pm0, *nxt = pm1;
    cur[0] = 0;
    for (unsigned s = 1u; s < 64u; s++) cur[s] = 2048;

    for (size_t t = 0u; t < n_bits; t++) {
        int r0 = (int)llrs[2u * t];
        int r1 = (int)llrs[2u * t + 1u];
        if (r0 > 7) r0 = 7; else if (r0 < -7) r0 = -7;
        if (r1 > 7) r1 = 7; else if (r1 < -7) r1 = -7;
        int d_pp = r0 + r1;
        int d_pm = r0 - r1;
        int bm4[4] = { d_pp, d_pm, -d_pm, -d_pp };
        uint32_t d_lo = 0u, d_hi = 0u;
        for (unsigned j = 0u; j < 16u; j++) {
            int p0 = cur[j], p1 = cur[j + 32u];
            int b = bm4[k_s2a_vit_g[2u * j]];
            unsigned s0 = 2u * j;
            int c00 = p0 + b, c01 = p1 - b;
            if (c01 <= c00) { nxt[s0] = (int16_t)c01; d_lo |= (1u << s0); }
            else            { nxt[s0] = (int16_t)c00; }
            int c10 = p0 - b, c11 = p1 + b;
            if (c11 <= c10) { nxt[s0 + 1u] = (int16_t)c11; d_lo |= (1u << (s0 + 1u)); }
            else            { nxt[s0 + 1u] = (int16_t)c10; }
        }
        for (unsigned j = 16u; j < 32u; j++) {
            int p0 = cur[j], p1 = cur[j + 32u];
            int b = bm4[k_s2a_vit_g[2u * j]];
            unsigned s0 = 2u * j;
            unsigned bit = s0 - 32u;
            int c00 = p0 + b, c01 = p1 - b;
            if (c01 <= c00) { nxt[s0] = (int16_t)c01; d_hi |= (1u << bit); }
            else            { nxt[s0] = (int16_t)c00; }
            int c10 = p0 - b, c11 = p1 + b;
            if (c11 <= c10) { nxt[s0 + 1u] = (int16_t)c11; d_hi |= (1u << (bit + 1u)); }
            else            { nxt[s0 + 1u] = (int16_t)c10; }
        }
        tb_lo[t] = d_lo;
        tb_hi[t] = d_hi;
        int16_t *tmp = cur; cur = nxt; nxt = tmp;
    }
#endif

    unsigned s = 0u;
    for (size_t t = n_bits; t > 0u; t--) {
        size_t idx = t - 1u;
        out_bits[idx] = (uint8_t)(s & 1u);
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
        uint32_t r = s & 31u;
        uint32_t bp = ((r >> 2) << 1) | (r & 1u) | ((r & 2u) << 3);
        uint32_t dv = (((s < 32u) ? tb_lo[idx] : tb_hi[idx]) >> bp) & 1u;
#else
        uint32_t dv = (s < 32u) ? ((tb_lo[idx] >> s) & 1u) : ((tb_hi[idx] >> (s - 32u)) & 1u);
#endif
        s = (unsigned)((s >> 1) | (dv << 5));
    }
}

static inline void s2a_cfo_cs(float phase_rad, float *c, float *s)
{
    const float rad_to_lut = (float)FALCON_S2A_TRIG_N / FALCON_S2A_2PI;
    uint32_t idx = (uint32_t)s2a_lrintf(-phase_rad * rad_to_lut) & (FALCON_S2A_TRIG_N - 1u);
    *c = (float)s2a_cos_q15(idx) * (1.0f / 32767.0f);
    *s = (float)s2a_sin_q15(idx) * (1.0f / 32767.0f);
}

/* Estimate per-antenna H_a[k], noise variance sigma2[a], and inverse-noise weights w_a
 * from OP 33 FFT outputs of L-LTF1 and L-LTF2 (each 4 x 64 complex int16).
 * When clip_pct_opt != NULL, excludes hard-clipped chains (>=20%) if another clean strong
 * chain exists (>=1/64 power), and inflates sigma2 for moderately clipped chains (5..19%)
 * so L-LTF1 == L-LTF2 flat clipping cannot poison MRC weights. */
static inline int falcon_s2a_est_lltf_ex(const int16_t y_ltf1[4][128],
                                         const int16_t y_ltf2[4][128],
                                         uint8_t valid_mask,
                                         float dphi_rad,
                                         const uint8_t clip_pct_opt[4],
                                         falcon_s2a_chest_t *est)
{
    if (!y_ltf1 || !y_ltf2 || !est) return -1;
    est->valid_mask = valid_mask;
    est->active_mask = 0u;
    float cs_p, sn_p;
    s2a_cfo_cs(64.0f * dphi_rad, &cs_p, &sn_p);
    int16_t cs_q15 = s2a_sat16(s2a_lrintf(cs_p * 32767.0f));
    int16_t sn_q15 = s2a_sat16(s2a_lrintf(sn_p * 32767.0f));
    uint32_t rot_pk = s2a_pack_iq16(cs_q15, sn_q15);
    float c_sum = 0.0f;
    float h_acc_arr[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    float inv_sig2[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    float max_h_acc = 0.0f;
    for (uint8_t a = 0u; a < 4u; a++) {
        est->sigma2[a] = 1e9f;
        est->w_lin[a] = 0.0f;
        if (!(valid_mask & (1u << a))) {
            uint32_t *zq = est->h_iq[a];
            for (int k = 0; k < 64; k++) zq[k] = 0u;
            continue;
        }
        est->h_iq[a][0] = 0u;
        for (int k = 27; k <= 37; k++) {
            est->h_iq[a][k] = 0u;
        }
        const uint32_t *y1_32 = (const uint32_t *)(const void *)y_ltf1[a];
        const uint32_t *y2_32 = (const uint32_t *)(const void *)y_ltf2[a];
        int64_t n_acc64 = 0;
        int64_t h_acc64 = 0;
        for (int k = 1; k <= 26; k++) {
            uint32_t y1w = y1_32[k], y2w = y2_32[k];
            int32_t r1 = (int16_t)(y1w & 0xffffu), i1 = (int16_t)(y1w >> 16);
            int32_t r2 = (s2a_smusd_ab(y2w, rot_pk) + 16384) >> 15;
            int32_t i2 = (s2a_smuadx_ab(y2w, rot_pk) + 16384) >> 15;
            int32_t sr = r1 + r2, si = i1 + i2;
            int32_t dr = r1 - r2, di = i1 - i2;
            h_acc64 += (int64_t)sr * (int64_t)sr + (int64_t)si * (int64_t)si;
            n_acc64 += (int64_t)dr * (int64_t)dr + (int64_t)di * (int64_t)di;
            int32_t hr32 = (k_s2a_lltf_freq[k] < 0) ? ((-sr + 1) >> 1) : ((sr + 1) >> 1);
            int32_t hi32 = (k_s2a_lltf_freq[k] < 0) ? ((-si + 1) >> 1) : ((si + 1) >> 1);
            est->h_iq[a][k] = s2a_pack_iq16_sat(hr32, hi32);
        }
        for (int k = 38; k <= 63; k++) {
            uint32_t y1w = y1_32[k], y2w = y2_32[k];
            int32_t r1 = (int16_t)(y1w & 0xffffu), i1 = (int16_t)(y1w >> 16);
            int32_t r2 = (s2a_smusd_ab(y2w, rot_pk) + 16384) >> 15;
            int32_t i2 = (s2a_smuadx_ab(y2w, rot_pk) + 16384) >> 15;
            int32_t sr = r1 + r2, si = i1 + i2;
            int32_t dr = r1 - r2, di = i1 - i2;
            h_acc64 += (int64_t)sr * (int64_t)sr + (int64_t)si * (int64_t)si;
            n_acc64 += (int64_t)dr * (int64_t)dr + (int64_t)di * (int64_t)di;
            int32_t hr32 = (k_s2a_lltf_freq[k] < 0) ? ((-sr + 1) >> 1) : ((sr + 1) >> 1);
            int32_t hi32 = (k_s2a_lltf_freq[k] < 0) ? ((-si + 1) >> 1) : ((si + 1) >> 1);
            est->h_iq[a][k] = s2a_pack_iq16_sat(hr32, hi32);
        }
        float h_acc = s2a_i64_to_f(h_acc64) * 0.25f;
        float n_acc = s2a_i64_to_f(n_acc64);
        if (h_acc < 10.0f) continue;
        h_acc_arr[a] = h_acc;
        if (h_acc > max_h_acc) max_h_acc = h_acc;
        float sig2 = n_acc * (1.0f / (2.0f * 52.0f));
        if (sig2 < 1.0f) sig2 = 1.0f;
        est->sigma2[a] = sig2;
        inv_sig2[a] = 1.0f / sig2;
        est->active_mask |= (uint8_t)(1u << a);
        c_sum += inv_sig2[a];
    }
    if (est->active_mask == 0u || c_sum <= 0.0f) return -1;
    if (clip_pct_opt) {
        int have_clean = 0;
        float min_clean_h = max_h_acc * (1.0f / 64.0f);
        for (uint8_t b = 0u; b < 4u; b++) {
            if ((est->active_mask & (1u << b)) && clip_pct_opt[b] < 10u && h_acc_arr[b] >= min_clean_h) {
                have_clean = 1;
                break;
            }
        }
        if (have_clean) {
            c_sum = 0.0f;
            for (uint8_t a = 0u; a < 4u; a++) {
                if (!(est->active_mask & (1u << a))) continue;
                if (clip_pct_opt[a] >= 20u) {
                    est->active_mask &= (uint8_t)~(1u << a);
                    est->sigma2[a] = 1e9f;
                    est->w_lin[a] = 0.0f;
                    inv_sig2[a] = 0.0f;
                    uint32_t *zq = est->h_iq[a];
                    for (int k = 0; k < 64; k++) zq[k] = 0u;
                    continue;
                }
                if (clip_pct_opt[a] >= 5u) {
                    est->sigma2[a] += (h_acc_arr[a] * (1.0f / 52.0f)) * ((float)clip_pct_opt[a] * 0.02f);
                    inv_sig2[a] = 1.0f / est->sigma2[a];
                }
                c_sum += inv_sig2[a];
            }
            if (est->active_mask == 0u || c_sum <= 0.0f) return -1;
        }
    }
    float inv_csum = 1.0f / c_sum;
    for (uint8_t a = 0u; a < 4u; a++) {
        if (est->active_mask & (1u << a)) {
            est->w_lin[a] = inv_sig2[a] * inv_csum;
        }
    }
    return 0;
}

static inline int falcon_s2a_est_lltf(const int16_t y_ltf1[4][128],
                                      const int16_t y_ltf2[4][128],
                                      uint8_t valid_mask,
                                      float dphi_rad,
                                      falcon_s2a_chest_t *est)
{
    return falcon_s2a_est_lltf_ex(y_ltf1, y_ltf2, valid_mask, dphi_rad, (const uint8_t *)0, est);
}

static inline void s2a_pilot_cpe_derot48(const float z_re[64], const float z_im[64],
                                         int8_t pol, float out_re[48], float out_im[48])
{
    static const int8_t p_sgn[4] = { 1, 1, 1, -1 };
    float pr = 0.0f, pi = 0.0f;
    for (int i = 0; i < 4; i++) {
        int b = k_s2a_pilot_idx[i];
        float s = (float)(pol * p_sgn[i]);
        pr += z_re[b] * s;
        pi += z_im[b] * s;
    }
    float pm = s2a_sqrtf(pr * pr + pi * pi);
    float cr = 1.0f, si = 0.0f;
    if (pm > 1e-3f) { cr = pr / pm; si = pi / pm; }
    for (int i = 0; i < 48; i++) {
        int b = k_s2a_data_idx_48[i];
        float er = z_re[b], ei = z_im[b];
        out_re[i] = er * cr + ei * si;
        out_im[i] = ei * cr - er * si;
    }
}

static inline void s2a_mrc_sym_52(const int16_t y[4][128],
                                  const falcon_s2a_chest_t *est,
                                  float z_re[64], float z_im[64])
{
    uint32_t acts[4];
    float w_act[4];
    uint32_t n_act = 0u;
    for (uint8_t a = 0u; a < 4u; a++) {
        if (est->active_mask & (1u << a)) {
            acts[n_act] = a;
            w_act[n_act] = est->w_lin[a];
            n_act++;
        }
    }
    if (n_act == 4u) {
        const uint32_t *y0 = (const uint32_t *)(const void *)y[0];
        const uint32_t *y1 = (const uint32_t *)(const void *)y[1];
        const uint32_t *y2 = (const uint32_t *)(const void *)y[2];
        const uint32_t *y3 = (const uint32_t *)(const void *)y[3];
        const uint32_t *h0 = est->h_iq[0];
        const uint32_t *h1 = est->h_iq[1];
        const uint32_t *h2 = est->h_iq[2];
        const uint32_t *h3 = est->h_iq[3];
        const float w0 = w_act[0], w1 = w_act[1], w2 = w_act[2], w3 = w_act[3];
        for (int k = 1; k <= 26; k++) {
            uint32_t p0 = y0[k], c0 = h0[k];
            uint32_t p1 = y1[k], c1 = h1[k];
            uint32_t p2 = y2[k], c2 = h2[k];
            uint32_t p3 = y3[k], c3 = h3[k];
            float zr = w0 * (float)s2a_smuad_ab(p0, c0) + w1 * (float)s2a_smuad_ab(p1, c1) +
                       w2 * (float)s2a_smuad_ab(p2, c2) + w3 * (float)s2a_smuad_ab(p3, c3);
            float zi = w0 * (float)s2a_smusdx_ba(p0, c0) + w1 * (float)s2a_smusdx_ba(p1, c1) +
                       w2 * (float)s2a_smusdx_ba(p2, c2) + w3 * (float)s2a_smusdx_ba(p3, c3);
            z_re[k] = zr;
            z_im[k] = zi;
        }
        for (int k = 38; k <= 63; k++) {
            uint32_t p0 = y0[k], c0 = h0[k];
            uint32_t p1 = y1[k], c1 = h1[k];
            uint32_t p2 = y2[k], c2 = h2[k];
            uint32_t p3 = y3[k], c3 = h3[k];
            float zr = w0 * (float)s2a_smuad_ab(p0, c0) + w1 * (float)s2a_smuad_ab(p1, c1) +
                       w2 * (float)s2a_smuad_ab(p2, c2) + w3 * (float)s2a_smuad_ab(p3, c3);
            float zi = w0 * (float)s2a_smusdx_ba(p0, c0) + w1 * (float)s2a_smusdx_ba(p1, c1) +
                       w2 * (float)s2a_smusdx_ba(p2, c2) + w3 * (float)s2a_smusdx_ba(p3, c3);
            z_re[k] = zr;
            z_im[k] = zi;
        }
        return;
    }
    for (int k = 1; k <= 26; k++) {
        float zr = 0.0f, zi = 0.0f;
        for (uint32_t i = 0u; i < n_act; i++) {
            uint32_t a = acts[i];
            const uint32_t *ya = (const uint32_t *)(const void *)y[a];
            uint32_t yw = ya[k], hw = est->h_iq[a][k];
            float w = w_act[i];
            zr += w * (float)s2a_smuad_ab(yw, hw);
            zi += w * (float)s2a_smusdx_ba(yw, hw);
        }
        z_re[k] = zr;
        z_im[k] = zi;
    }
    for (int k = 38; k <= 63; k++) {
        float zr = 0.0f, zi = 0.0f;
        for (uint32_t i = 0u; i < n_act; i++) {
            uint32_t a = acts[i];
            const uint32_t *ya = (const uint32_t *)(const void *)y[a];
            uint32_t yw = ya[k], hw = est->h_iq[a][k];
            float w = w_act[i];
            zr += w * (float)s2a_smuad_ab(yw, hw);
            zi += w * (float)s2a_smusdx_ba(yw, hw);
        }
        z_re[k] = zr;
        z_im[k] = zi;
    }
}

static inline int falcon_s2a_decode_lsig_mrc(const int16_t y_lsig[4][128],
                                             const falcon_s2a_chest_t *est,
                                             float delta_n_dphi,
                                             uint8_t *out_rate,
                                             uint16_t *out_len)
{
    if (!y_lsig || !est || est->active_mask == 0u) return -1;
    (void)delta_n_dphi; /* Common per-symbol CFO phase cancels identically in s2a_pilot_cpe_derot48 */
    float z_re[64], z_im[64];
    s2a_mrc_sym_52(y_lsig, est, z_re, z_im);
    float dr[48], di[48];
    s2a_pilot_cpe_derot48(z_re, z_im, k_s2a_pilot_pol[0], dr, di);
    float zabs = 0.0f;
    for (int i = 0; i < 48; i++) zabs += s2a_fabsf(dr[i]);
    float inv_sc = (zabs > 1.0f) ? (4.5f * 48.0f / zabs) : 1.0f;
    int8_t llr48[48];
    for (int k = 0; k < 48; k++) {
        int v = s2a_lrintf(dr[k_s2a_deint_48[k]] * inv_sc);
        if (v > 7) v = 7; else if (v < -7) v = -7;
        llr48[k] = (int8_t)v;
    }
    uint8_t bits[24];
    falcon_s2a_viterbi_r12_small(llr48, 24u, bits);
    int par = 0;
    for (int i = 0; i <= 17; i++) par ^= (int)bits[i];
    if (par != 0 || bits[4] != 0u) return -1;
    uint8_t rate = (uint8_t)(bits[0] | (bits[1] << 1) | (bits[2] << 2) | (bits[3] << 3));
    uint16_t len = 0u;
    for (int i = 0; i < 12; i++) len |= (uint16_t)((bits[5 + i] & 1u) << i);
    if (len < 14u || len > 2048u) return -1;
    if (out_rate) *out_rate = rate;
    if (out_len) *out_len = len;
    return 0;
}

/* Returns: 1 = valid HT-MF, 0 = legacy 802.11a (not rotated BPSK), -1 = CRC/error */
static inline int falcon_s2a_decode_htsig_mrc(const int16_t y_hs1[4][128],
                                              const int16_t y_hs2[4][128],
                                              const falcon_s2a_chest_t *est,
                                              float dn1_dphi,
                                              float dn2_dphi,
                                              uint8_t *out_mcs,
                                              uint16_t *out_len,
                                              uint8_t *out_cbw40,
                                              uint8_t *out_ldpc)
{
    if (!y_hs1 || !y_hs2 || !est || est->active_mask == 0u) return -1;
    (void)dn1_dphi; /* Common per-symbol CFO phase cancels identically in s2a_pilot_cpe_derot48 */
    (void)dn2_dphi;
    int8_t llr96[96];
    float re_e = 0.0f, im_e = 0.0f;
    for (int s = 0; s < 2; s++) {
        const int16_t (*ys)[128] = (s == 0) ? y_hs1 : y_hs2;
        float z_re[64], z_im[64];
        s2a_mrc_sym_52(ys, est, z_re, z_im);
        float dr[48], di[48];
        s2a_pilot_cpe_derot48(z_re, z_im, k_s2a_pilot_pol[1 + s], dr, di);
        float zabs = 0.0f;
        for (int i = 0; i < 48; i++) {
            if (s == 0) {
                re_e += dr[i] * dr[i];
                im_e += di[i] * di[i];
            }
            zabs += s2a_fabsf(di[i]);
        }
        if (s == 0 && im_e <= re_e * 1.5f) return 0;
        float inv_sc = (zabs > 1.0f) ? (4.5f * 48.0f / zabs) : 1.0f;
        for (int k = 0; k < 48; k++) {
            int v = s2a_lrintf(di[k_s2a_deint_48[k]] * inv_sc);
            if (v > 7) v = 7; else if (v < -7) v = -7;
            llr96[s * 48 + k] = (int8_t)v;
        }
    }
    uint8_t bits[48];
    falcon_s2a_viterbi_r12_small(llr96, 48u, bits);
    uint8_t crc_calc = falcon_s2a_htsig_crc8(bits, 34u);
    uint8_t crc_rx = 0u;
    for (int i = 0; i < 8; i++) crc_rx = (uint8_t)((crc_rx << 1) | (bits[34 + i] & 1u));
    if (crc_calc != crc_rx) return -1;
    uint8_t mcs = 0u;
    for (int i = 0; i < 7; i++) mcs |= (uint8_t)((bits[i] & 1u) << i);
    uint8_t cbw40 = (uint8_t)(bits[7] & 1u);
    uint16_t len = 0u;
    for (int i = 0; i < 16; i++) len |= (uint16_t)((bits[8 + i] & 1u) << i);
    uint8_t ldpc = (uint8_t)(bits[30] & 1u);
    if (len < 14u || len > 2048u) return -1;
    if (out_mcs) *out_mcs = mcs;
    if (out_len) *out_len = len;
    if (out_cbw40) *out_cbw40 = cbw40;
    if (out_ldpc) *out_ldpc = ldpc;
    return 1;
}

/* Detect PA compression (saturated TX waveform) via sample kurtosis E[|x|^4] / E[|x|^2]^2.
 * Returns 1 when kurtosis < 1.80 (matches real Goggles 3 PA-compressed OFDM ~1.21), else 0. */
static inline int falcon_s2a_detect_pa_compressed(const int16_t *const pre_iq[4],
                                                  uint32_t pre_n,
                                                  uint8_t valid_mask,
                                                  const falcon_s2a_sync_t *sync)
{
    if (!sync) return 0;
    if (sync->pa_valid) return (int)sync->pa_comp;
    if (!pre_iq || pre_n < 128u) return 0;
    uint32_t start = sync->t_ltf1;
    if (start + 128u > pre_n) start = 0u;
    uint32_t end = start + 640u;
    if (end > pre_n) end = pre_n;
    uint8_t order[5];
    uint32_t n_ord = 0u;
    if (sync->best_ant < 4u && (valid_mask & (1u << sync->best_ant)) && pre_iq[sync->best_ant]) {
        order[n_ord++] = sync->best_ant;
    }
    for (uint8_t a = 0u; a < 4u; a++) {
        if (n_ord > 0u && a == order[0]) continue;
        if ((valid_mask & (1u << a)) && pre_iq[a]) order[n_ord++] = a;
    }
    for (uint32_t oi = 0u; oi < n_ord; oi++) {
        uint8_t a = order[oi];
        float dci = (float)sync->dc_i[a];
        float dcq = (float)sync->dc_q[a];
        float s2 = 0.0f, s4 = 0.0f;
        uint32_t cnt = 0u;
        const uint32_t *p32 = (const uint32_t *)(const void *)pre_iq[a];
        for (uint32_t k = start; k < end; k++) {
#if defined(__GNUC__)
            if ((k & 7u) == 0u && k + 16u < end) __builtin_prefetch(p32 + k + 16u);
#endif
            uint32_t w = p32[k];
            float xr = (float)(int16_t)(w & 0xffffu) - dci;
            float xi = (float)(int16_t)(w >> 16) - dcq;
            float e = xr * xr + xi * xi;
            s2 += e;
            s4 += e * e;
            cnt++;
        }
        if (cnt >= 64u && s2 > 1.0f) {
            float m2 = s2 / (float)cnt;
            float m4 = s4 / (float)cnt;
            float kap = m4 / (m2 * m2 + 1e-9f);
            return (kap < 1.80f) ? 1 : 0;
        }
    }
    return 0;
}

static inline void s2a_trig_sincos(float ang_rad, float *out_c, float *out_s)
{
    const float rad_to_lut = (float)FALCON_S2A_TRIG_N / FALCON_S2A_2PI;
    uint32_t idx = (uint32_t)s2a_lrintf(ang_rad * rad_to_lut) & (FALCON_S2A_TRIG_N - 1u);
    *out_c = (float)s2a_cos_q15(idx) * (1.0f / 32767.0f);
    *out_s = (float)s2a_sin_q15(idx) * (1.0f / 32767.0f);
}

/* 5-tap de-ramped frequency-domain LTF smoother per active antenna (k = -28..+28, k != 0).
 * Scrubs +/-40% TX PA-compression IMD3 phase/amp ripple (exact match to ofdm_fft_eq.c). */
static inline void falcon_s2a_smooth_htltf_5tap(falcon_s2a_chest_t *est)
{
    if (!est) return;
    static const int32_t k_inv_q15[57] = {
        10923, 8192, 6554, 6554, 6554, 6554, 6554, 6554, 6554, 6554,
         6554, 6554, 6554, 6554, 6554, 6554, 6554, 6554, 6554, 6554,
         6554, 6554, 6554, 6554, 6554, 6554, 8192, 8192,    0, 8192,
         8192, 6554, 6554, 6554, 6554, 6554, 6554, 6554, 6554, 6554,
         6554, 6554, 6554, 6554, 6554, 6554, 6554, 6554, 6554, 6554,
         6554, 6554, 6554, 6554, 6554, 8192, 10923
    };
    for (uint8_t a = 0u; a < 4u; a++) {
        if (!(est->active_mask & (1u << a))) continue;
        const uint32_t *hq = est->h_iq[a];
        int64_t ar_adj64 = 0, ai_adj64 = 0;
        for (int b = 1; b < 28; b++) {
            uint32_t h0 = hq[b], h1 = hq[b + 1];
            ar_adj64 += (int64_t)s2a_smuad_ab(h1, h0);
            ai_adj64 += (int64_t)s2a_smusdx_ba(h1, h0);
        }
        for (int b = 36; b < 63; b++) {
            uint32_t h0 = hq[b], h1 = hq[b + 1];
            ar_adj64 += (int64_t)s2a_smuad_ab(h1, h0);
            ai_adj64 += (int64_t)s2a_smusdx_ba(h1, h0);
        }
        float ph_sl = s2a_atan2f(s2a_i64_to_f(ai_adj64), s2a_i64_to_f(ar_adj64));
        float dc, ds;
        s2a_sincosf_exact(-ph_sl, &dc, &ds);
        int32_t dr = s2a_lrintf(dc * 32767.0f);
        int32_t di = s2a_lrintf(ds * 32767.0f);
        uint32_t d_pk = s2a_pack_iq16((int16_t)dr, (int16_t)di);
        float cc_f, ss_f;
        s2a_sincosf_exact(28.0f * ph_sl, &cc_f, &ss_f);
        int32_t cr = s2a_lrintf(cc_f * 32767.0f);
        int32_t ci = s2a_lrintf(ss_f * 32767.0f);

        /* Padded array: idx = k + 30, so [0,1]=0, [30](DC)=0, [59,60]=0 */
        int32_t fr_fl[61], fi_fl[61];
        uint32_t cs_pk[57];
        fr_fl[0] = 0; fr_fl[1] = 0; fr_fl[30] = 0; fr_fl[59] = 0; fr_fl[60] = 0;
        fi_fl[0] = 0; fi_fl[1] = 0; fi_fl[30] = 0; fi_fl[59] = 0; fi_fl[60] = 0;
        for (int k = -28; k <= 28; k++) {
            int i = k + 28;
            uint32_t cpk = s2a_pack_iq16_sat(cr, ci);
            cs_pk[i] = cpk;
            if (k != 0) {
                int b = (k > 0) ? k : (k + 64);
                uint32_t hw = hq[b];
                fr_fl[i + 2] = (s2a_smusd_ab(hw, cpk) + 16384) >> 15;
                fi_fl[i + 2] = (s2a_smuadx_ab(hw, cpk) + 16384) >> 15;
            }
            int32_t ncr = (s2a_smusd_ab(cpk, d_pk) + 16384) >> 15;
            int32_t nci = (s2a_smuadx_ab(cpk, d_pk) + 16384) >> 15;
            cr = ncr;
            ci = nci;
        }
        /* O(1) sliding 5-tap running sum (exact match to fr_fl[idx-2..idx+2]; DC slot [30]=0) */
        int32_t sr_sum = fr_fl[0] + fr_fl[1] + fr_fl[2] + fr_fl[3];
        int32_t si_sum = fi_fl[0] + fi_fl[1] + fi_fl[2] + fi_fl[3];
        for (int i = 0; i < 57; i++) {
            int idx = i + 2;
            sr_sum += fr_fl[idx + 2];
            si_sum += fi_fl[idx + 2];
            if (i != 28) {
                int32_t inv = k_inv_q15[i];
                int32_t sr = (sr_sum * inv + 16384) >> 15;
                int32_t si = (si_sum * inv + 16384) >> 15;
                uint32_t s_pk = s2a_pack_iq16_sat(sr, si);
                uint32_t cpk = cs_pk[i];
                int16_t hr = s2a_sat16((s2a_smuad_ab(s_pk, cpk) + 16384) >> 15);
                int16_t hi = s2a_sat16((s2a_smusdx_ba(s_pk, cpk) + 16384) >> 15);
                int b = (i > 28) ? (i - 28) : (i + 36);
                est->h_iq[a][b] = s2a_pack_iq16(hr, hi);
            }
            sr_sum -= fr_fl[idx - 2];
            si_sum -= fi_fl[idx - 2];
        }
    }
}

static inline void s2a_fit_linear(const float *y, uint32_t n, float *out_mean, float *out_slope)
{
    if (!y || n == 0u) { *out_mean = 0.0f; *out_slope = 0.0f; return; }
    if (n == 1u) { *out_mean = y[0]; *out_slope = 0.0f; return; }
    float nf = (float)n;
    float xm = 0.5f * (float)(n - 1u);
    float y0 = y[0], sy = 0.0f, siy = 0.0f;
    for (uint32_t i = 0u; i < n; i++) {
        float dy = y[i] - y0;
        sy += dy;
        siy += (float)i * dy;
    }
    float den = nf * (nf * nf - 1.0f) * (1.0f / 12.0f);
    *out_mean = y0 + sy / nf;
    *out_slope = (den > 1e-6f) ? ((siy - xm * sy) / den) : 0.0f;
}

/* Incremental per-symbol pilot CPE/SFO state so Pass-1 chunk extraction overlaps
 * atan2f + unwrap with the next chunk's CEVA-XC DSP FFT+MRC execution. */
typedef struct {
    float    th0[272];
    int32_t  sfo_r;
    int32_t  sfo_i;
    uint32_t p_idx;
    float    dphi_sym;
    uint32_t m_done;
} falcon_s2a_cpe_state_t;

static inline void falcon_s2a_cpe_init(falcon_s2a_cpe_state_t *st, float dphi_rad, uint32_t pilot_base)
{
    st->sfo_r = 0;
    st->sfo_i = 0;
    st->p_idx = pilot_base % 127u;
    st->dphi_sym = 80.0f * dphi_rad;
    st->m_done = 0u;
}

static inline void falcon_s2a_cpe_step_sym(falcon_s2a_cpe_state_t *st, uint32_t m, const int16_t pz[8])
{
    if (m >= 272u) return;
    int8_t ppol = k_s2a_pilot_pol[st->p_idx];
    if (++st->p_idx >= 127u) st->p_idx = 0u;
    const uint32_t *pz32 = (const uint32_t *)(const void *)pz;
    uint32_t w0 = pz32[0], w1 = pz32[1], w2 = pz32[2], w3 = pz32[3];
    uint32_t ph = m & 3u;
    if (ph == 0u)      w3 = s2a_qsub16(0u, w3);
    else if (ph == 1u) w2 = s2a_qsub16(0u, w2);
    else if (ph == 2u) w1 = s2a_qsub16(0u, w1);
    else               w0 = s2a_qsub16(0u, w0);
    st->sfo_r += (s2a_smuad_ab(w1, w0) >> 10) + (s2a_smuad_ab(w2, w1) >> 10) + (s2a_smuad_ab(w3, w2) >> 10);
    st->sfo_i += (s2a_smusdx_ba(w1, w0) >> 10) + (s2a_smusdx_ba(w2, w1) >> 10) + (s2a_smusdx_ba(w3, w2) >> 10);
    int32_t pr_i = (int16_t)(w0 & 0xffffu) + (int16_t)(w1 & 0xffffu) +
                   (int16_t)(w2 & 0xffffu) + (int16_t)(w3 & 0xffffu);
    int32_t pi_i = (int16_t)(w0 >> 16) + (int16_t)(w1 >> 16) +
                   (int16_t)(w2 >> 16) + (int16_t)(w3 >> 16);
    if (ppol < 0) { pr_i = -pr_i; pi_i = -pi_i; }
    int32_t pm2 = pr_i * pr_i + pi_i * pi_i;
    if (m > 0u && pm2 < 16) {
        st->th0[m] = st->th0[m - 1u] + st->dphi_sym;
    } else {
        float ang = s2a_atan2f((float)pi_i, (float)pr_i);
        if (m == 0u) {
            st->th0[0] = ang;
        } else {
            const float inv_2pi = 1.0f / FALCON_S2A_2PI;
            float pred = st->th0[m - 1u] + st->dphi_sym;
            float d = ang - pred;
            d -= FALCON_S2A_2PI * (float)s2a_lrintf(d * inv_2pi);
            st->th0[m] = pred + d;
        }
    }
    st->m_done = m + 1u;
}

static inline int falcon_s2a_cpe_finish(const falcon_s2a_cpe_state_t *st,
                                        uint32_t n_syms,
                                        uint8_t mcs,
                                        int pa_compressed,
                                        int16_t *out_rot_iq,
                                        int16_t out_sfo_iq[128])
{
    if (!st || !out_rot_iq || !out_sfo_iq || n_syms == 0u || n_syms > 272u) return 0;
    const float *th0 = st->th0;
    float th0_sm[272];
    const float rad_to_lut = (float)FALCON_S2A_TRIG_N / FALCON_S2A_2PI;

    int linear_cpe = (pa_compressed || mcs >= 3u || n_syms < 5u);
    if (linear_cpe && n_syms > 2u) {
        float ym = 0.0f, sl = 0.0f;
        s2a_fit_linear(th0, n_syms, &ym, &sl);
        float xm = 0.5f * (float)(n_syms - 1u);
        float th = ym - sl * xm;
        float dc_f, ds_f;
        s2a_sincosf_exact(sl, &dc_f, &ds_f);
        uint32_t d_pk = s2a_pack_iq16((int16_t)s2a_lrintf(dc_f * 32767.0f),
                                      (int16_t)s2a_lrintf(ds_f * 32767.0f));
        int32_t cr = 32767, ci = 0;
        for (uint32_t m = 0u; m < n_syms; m++) {
            if ((m & 63u) == 0u) {
                float pc, ps;
                s2a_sincosf_exact(th + sl * (float)m, &pc, &ps);
                cr = s2a_lrintf(pc * 32767.0f);
                ci = s2a_lrintf(ps * 32767.0f);
            }
            uint32_t c_pk = s2a_pack_iq16(s2a_sat16(cr), s2a_sat16(ci));
            out_rot_iq[2u * m + 0u] = (int16_t)(c_pk & 0xffffu);
            out_rot_iq[2u * m + 1u] = (int16_t)(c_pk >> 16);
            int32_t ncr = (s2a_smusd_ab(c_pk, d_pk) + 16384) >> 15;
            int32_t nci = (s2a_smuadx_ab(c_pk, d_pk) + 16384) >> 15;
            cr = ncr;
            ci = nci;
        }
    } else {
        if (linear_cpe) {
            for (uint32_t m = 0u; m < n_syms; m++) th0_sm[m] = th0[m];
        } else {
            float l_ym = 0.0f, l_sl = 0.0f;
            s2a_fit_linear(th0, 5u, &l_ym, &l_sl);
            th0_sm[0] = l_ym - 2.0f * l_sl;
            th0_sm[1] = l_ym - 1.0f * l_sl;
            for (uint32_t m = 2u; m + 2u < n_syms; m++) {
                th0_sm[m] = 0.2f * (th0[m - 2u] + th0[m - 1u] + th0[m] + th0[m + 1u] + th0[m + 2u]);
            }
            float r_ym = 0.0f, r_sl = 0.0f;
            s2a_fit_linear(th0 + (n_syms - 5u), 5u, &r_ym, &r_sl);
            th0_sm[n_syms - 2u] = r_ym + 1.0f * r_sl;
            th0_sm[n_syms - 1u] = r_ym + 2.0f * r_sl;
        }
        for (uint32_t m = 0u; m < n_syms; m++) {
            uint32_t idx = (uint32_t)s2a_lrintf(th0_sm[m] * rad_to_lut) & (FALCON_S2A_TRIG_N - 1u);
            out_rot_iq[2u * m + 0u] = s2a_cos_q15(idx);
            out_rot_iq[2u * m + 1u] = s2a_sin_q15(idx);
        }
    }

    float sfr = (float)st->sfo_r, sfi = (float)st->sfo_i;
    float th1_mean = (sfr * sfr + sfi * sfi > 1.0f) ? (s2a_atan2f(sfi, sfr) * (1.0f / 14.0f)) : 0.0f;
    if (th1_mean > 0.20f) th1_mean = 0.20f;
    if (th1_mean < -0.20f) th1_mean = -0.20f;
    if (s2a_fabsf(th1_mean) < 0.0005f) {
        uint32_t *dst = (uint32_t *)out_sfo_iq;
        for (int b = 0; b < 64; b++) dst[b] = 0x00007fffu;
        return 0;
    }
    float dc_f, ds_f;
    s2a_sincosf_exact(th1_mean, &dc_f, &ds_f);
    uint32_t d_pk = s2a_pack_iq16((int16_t)s2a_lrintf(dc_f * 32767.0f),
                                  (int16_t)s2a_lrintf(ds_f * 32767.0f));
    int32_t cr = 32767, ci = 0;
    out_sfo_iq[0] = 32767;
    out_sfo_iq[1] = 0;
    for (int k = 1; k < 32; k++) {
        uint32_t c_pk = s2a_pack_iq16(s2a_sat16(cr), s2a_sat16(ci));
        int32_t ncr = (s2a_smusd_ab(c_pk, d_pk) + 16384) >> 15;
        int32_t nci = (s2a_smuadx_ab(c_pk, d_pk) + 16384) >> 15;
        cr = ncr;
        ci = nci;
        int16_t c16 = s2a_sat16(cr), s16 = s2a_sat16(ci);
        out_sfo_iq[2 * k + 0] = c16;
        out_sfo_iq[2 * k + 1] = s16;
        int nb = 64 - k;
        out_sfo_iq[2 * nb + 0] = c16;
        out_sfo_iq[2 * nb + 1] = (int16_t)(-s16);
    }
    uint32_t c_pk = s2a_pack_iq16(s2a_sat16(cr), s2a_sat16(ci));
    out_sfo_iq[64] = (int16_t)((s2a_smusd_ab(c_pk, d_pk) + 16384) >> 15);
    out_sfo_iq[65] = (int16_t)((s2a_smuadx_ab(c_pk, d_pk) + 16384) >> 15);
    return 1;
}

/* Burst-wide pilot CPE & SFO fitter for OP 35 external fast path (ext_rot_addr / sfo_addr).
 * pilot_z[m][0..7]: 4 MRC pilot complexes {re, im} at bins {43, 57, 7, 21} (k = -21,-7,+7,+21).
 * Outputs:
 *   out_rot_iq[2*m + 0/1]: Q15 {cos(+th0_sm[m]), sin(+th0_sm[m])} for OP 35 vmpyxp_conj.
 *   out_sfo_iq[2*b + 0/1]: Q15 {cos(+th1_mean*k), sin(+th1_mean*k)} for OP 35 vmpyxp_conj.
 * Returns 1 if SFO correction is non-negligible (write out_sfo_iq & set sfo_addr), else 0. */
static inline int falcon_s2a_fit_cpe_sfo(const int16_t pilot_z[][8],
                                         uint32_t n_syms,
                                         float dphi_rad,
                                         uint8_t mcs,
                                         int pa_compressed,
                                         uint32_t pilot_base,
                                         int16_t *out_rot_iq,
                                         int16_t out_sfo_iq[128])
{
    if (!pilot_z || !out_rot_iq || !out_sfo_iq || n_syms == 0u || n_syms > 272u) return 0;
    falcon_s2a_cpe_state_t st;
    falcon_s2a_cpe_init(&st, dphi_rad, pilot_base);
    for (uint32_t m = 0u; m < n_syms; m++) {
        falcon_s2a_cpe_step_sym(&st, m, pilot_z[m]);
    }
    return falcon_s2a_cpe_finish(&st, n_syms, mcs, pa_compressed, out_rot_iq, out_sfo_iq);
}

/* Refine 56-tone H_a[k] with HT-LTF1, build Q15 pre-weighted channel array W_a[4][64] for OP 34,
 * and build falcon_s2a_llr_cfg_t for OP 35 so soft LLRs match ofdm_viterbi.c exactly.
 *
 * Scaling guarantee:
 *   - OP 34 computes Z[k] = sum_{a=0..3} sat16((Y_a[k] * conj(W_a[k])) >> 15)  (using VA.vmpyxp_conj)
 *   - Each W_a[k] is scaled so max_{a,k}(|W_a[k]|) <= 16384 and 4 * max|W| <= safe int16 headroom.
 *   - Note: Because OP 35 tracks pilot CPE per symbol, inter-symbol constant phase offset from
 *     HT-LTF1 to data symbols cancels out automatically!
 */
static inline int falcon_s2a_refine_htltf_and_build_cfg(falcon_s2a_chest_t *est,
                                                        const int16_t y_htltf[4][128],
                                                        float dn_ht_dphi,
                                                        uint8_t mcs,
                                                        uint8_t llr_fmt,
                                                        int pa_compressed,
                                                        int16_t out_w_iq[4][128],
                                                        falcon_s2a_llr_cfg_t *out_cfg,
                                                        int16_t *out_snr_q4)
{
    if (!est || !y_htltf || !out_w_iq || !out_cfg || est->active_mask == 0u) return -1;
    if (mcs < 1u || mcs > 4u) return -1;

    /* 1. Phase-align L-LTF to HT-LTF1 per antenna and average (2*L-LTF + HT-LTF1)/3 on 52 tones */
    float cs_ht, sn_ht;
    s2a_cfo_cs(dn_ht_dphi, &cs_ht, &sn_ht);
    uint32_t rot_ht = s2a_pack_iq16(s2a_sat16(s2a_lrintf(cs_ht * 32767.0f)),
                                    s2a_sat16(s2a_lrintf(sn_ht * 32767.0f)));
    for (uint8_t a = 0u; a < 4u; a++) {
        if (!(est->active_mask & (1u << a))) {
            uint32_t *w32 = (uint32_t *)out_w_iq[a];
            for (int k = 0; k < 64; k++) w32[k] = 0u;
            continue;
        }
        est->h_iq[a][0] = 0u;
        out_w_iq[a][0] = 0;
        out_w_iq[a][1] = 0;
        for (int k = 29; k <= 35; k++) {
            est->h_iq[a][k] = 0u;
            out_w_iq[a][2 * k + 0] = 0;
            out_w_iq[a][2 * k + 1] = 0;
        }
        const uint32_t *y_ht32 = (const uint32_t *)(const void *)y_htltf[a];
        uint32_t h_ht_pk[64];
        int64_t cr64 = 0, ci64 = 0;
        for (int k = 1; k <= 26; k++) {
            uint32_t y0w = y_ht32[k];
            int32_t er = (s2a_smusd_ab(y0w, rot_ht) + 16384) >> 15;
            int32_t ei = (s2a_smuadx_ab(y0w, rot_ht) + 16384) >> 15;
            if (k_s2a_htltf_freq[k] < 0) { er = -er; ei = -ei; }
            uint32_t eh = s2a_pack_iq16_sat(er, ei);
            h_ht_pk[k] = eh;
            uint32_t lh = est->h_iq[a][k];
            cr64 += (int64_t)s2a_smuad_ab(eh, lh);
            ci64 += (int64_t)s2a_smusdx_ba(eh, lh);
        }
        for (int k = 38; k <= 63; k++) {
            uint32_t y0w = y_ht32[k];
            int32_t er = (s2a_smusd_ab(y0w, rot_ht) + 16384) >> 15;
            int32_t ei = (s2a_smuadx_ab(y0w, rot_ht) + 16384) >> 15;
            if (k_s2a_htltf_freq[k] < 0) { er = -er; ei = -ei; }
            uint32_t eh = s2a_pack_iq16_sat(er, ei);
            h_ht_pk[k] = eh;
            uint32_t lh = est->h_iq[a][k];
            cr64 += (int64_t)s2a_smuad_ab(eh, lh);
            ci64 += (int64_t)s2a_smusdx_ba(eh, lh);
        }
        float cr = s2a_i64_to_f(cr64);
        float ci = s2a_i64_to_f(ci64);
        /* Extra 4 HT-LTF edge bins: k = 27(-1), 28(-1), 36(+1), 37(+1) */
        {
            static const uint8_t k_edge_b[4] = { 27u, 28u, 36u, 37u };
            for (int ei_idx = 0; ei_idx < 4; ei_idx++) {
                uint32_t kb = k_edge_b[ei_idx];
                uint32_t y0w = y_ht32[kb];
                int32_t er = (s2a_smusd_ab(y0w, rot_ht) + 16384) >> 15;
                int32_t ei = (s2a_smuadx_ab(y0w, rot_ht) + 16384) >> 15;
                if (ei_idx < 2) { er = -er; ei = -ei; }
                est->h_iq[a][kb] = s2a_pack_iq16_sat(er, ei);
            }
        }
        float cmag = s2a_sqrtf(cr * cr + ci * ci);
        int16_t ur_q15 = 32767, ui_q15 = 0;
        if (cmag > 1e-3f) {
            float inv_cm = 32767.0f / cmag;
            ur_q15 = s2a_sat16(s2a_lrintf(cr * inv_cm));
            ui_q15 = s2a_sat16(s2a_lrintf(ci * inv_cm));
        }
        uint32_t u_pk = s2a_pack_iq16(ur_q15, ui_q15);
        for (int k = 1; k <= 26; k++) {
            uint32_t lh = est->h_iq[a][k];
            uint32_t eh = h_ht_pk[k];
            int32_t lr = (s2a_smusd_ab(lh, u_pk) + 16384) >> 15;
            int32_t li = (s2a_smuadx_ab(lh, u_pk) + 16384) >> 15;
            int32_t er = (int16_t)(eh & 0xffffu), ei = (int16_t)(eh >> 16);
            est->h_iq[a][k] = s2a_pack_iq16_sat(((lr * 2 + er) * 21845 + 32768) >> 16,
                                                ((li * 2 + ei) * 21845 + 32768) >> 16);
        }
        for (int k = 38; k <= 63; k++) {
            uint32_t lh = est->h_iq[a][k];
            uint32_t eh = h_ht_pk[k];
            int32_t lr = (s2a_smusd_ab(lh, u_pk) + 16384) >> 15;
            int32_t li = (s2a_smuadx_ab(lh, u_pk) + 16384) >> 15;
            int32_t er = (int16_t)(eh & 0xffffu), ei = (int16_t)(eh >> 16);
            est->h_iq[a][k] = s2a_pack_iq16_sat(((lr * 2 + er) * 21845 + 32768) >> 16,
                                                ((li * 2 + ei) * 21845 + 32768) >> 16);
        }
    }
    if (pa_compressed) {
        falcon_s2a_smooth_htltf_5tap(est);
    }

    /* 2. Build pre-weighted W_a[k] = round(beta * w_lin[a] * H_a[k]) so max |W| <= 12288
     *    and max_k sum_a (w_lin[a] * |H_a[k]|^2 * beta) / 32768 <= 8192 (OP 34 sat16 headroom). */
    float max_wh = 0.0f;
    float pu_arr[52];
    for (int i = 0; i < 52; i++) pu_arr[i] = 0.0f;
    float snr_acc = 0.0f;
    for (uint8_t a = 0u; a < 4u; a++) {
        if (!(est->active_mask & (1u << a))) continue;
        float inv_s = 1.0f / est->sigma2[a];
        float wa = est->w_lin[a];
        const uint32_t *ha = est->h_iq[a];
        int32_t max_ri = 0;
        int64_t h2_sum64 = 0;
        for (int i = 0; i < 52; i++) {
            int b = k_s2a_data_idx_52[i];
            uint32_t hw = ha[b];
            int32_t hr = (int16_t)(hw & 0xffffu), hi = (int16_t)(hw >> 16);
            int32_t ahr = (hr < 0) ? -hr : hr;
            int32_t ahi = (hi < 0) ? -hi : hi;
            if (ahr > max_ri) max_ri = ahr;
            if (ahi > max_ri) max_ri = ahi;
            int32_t h2 = s2a_smuad(hw);
            h2_sum64 += (int64_t)h2;
            pu_arr[i] += wa * (float)h2;
        }
        float wmax = wa * (float)max_ri;
        if (wmax > max_wh) max_wh = wmax;
        snr_acc += s2a_i64_to_f(h2_sum64) * inv_s;
    }
    float max_p_unsc = 0.0f;
    float pu_sum = 0.0f;
    for (int i = 0; i < 52; i++) {
        float pu = pu_arr[i] * (1.0f / 32768.0f);
        pu_arr[i] = pu;
        pu_sum += pu;
        if (pu > max_p_unsc) max_p_unsc = pu;
    }
    if (out_snr_q4) {
        float snr_lin = snr_acc * (1.0f / 52.0f);
        float snr_db = 10.0f * s2a_log10f(snr_lin + 1e-9f);
        int32_t q4 = s2a_lrintf(snr_db * 16.0f);
        if (q4 > 1600) q4 = 1600;
        if (q4 < -320) q4 = -320;
        *out_snr_q4 = (int16_t)q4;
    }
    if (max_wh < 1e-6f) return -1;
    /* Keep peak |W_a[k]| <= 12288 and combined OP 34 tone gain <= 8192 for safe int16 headroom */
    float beta = 12288.0f / max_wh;
    if (max_p_unsc > 1e-6f && beta * max_p_unsc > 8192.0f) {
        beta = 8192.0f / max_p_unsc;
    }
    for (uint8_t a = 0u; a < 4u; a++) {
        if (!(est->active_mask & (1u << a))) continue;
        float bw = beta * est->w_lin[a];
        int32_t sh = 15;
        while (sh > 0 && bw * (float)(1 << sh) > 32767.0f) sh--;
        int32_t bw_q = s2a_lrintf(bw * (float)(1 << sh));
        int32_t rnd = (sh > 0) ? (1 << (sh - 1)) : 0;
        const uint32_t *ha = est->h_iq[a];
        uint32_t *w32 = (uint32_t *)(void *)out_w_iq[a];
        for (int k = 1; k <= 28; k++) {
            uint32_t hw = ha[k];
            int32_t wr = ((int32_t)(int16_t)(hw & 0xffffu) * bw_q + rnd) >> sh;
            int32_t wi = ((int32_t)(int16_t)(hw >> 16) * bw_q + rnd) >> sh;
            w32[k] = s2a_pack_iq16_sat(wr, wi);
        }
        for (int k = 36; k <= 63; k++) {
            uint32_t hw = ha[k];
            int32_t wr = ((int32_t)(int16_t)(hw & 0xffffu) * bw_q + rnd) >> sh;
            int32_t wi = ((int32_t)(int16_t)(hw >> 16) * bw_q + rnd) >> sh;
            w32[k] = s2a_pack_iq16_sat(wr, wi);
        }
    }
    float mean_p_eff = beta * pu_sum * (1.0f / 52.0f);
    if (mean_p_eff < 1e-3f) return -1;

    /* 3. Compute OP 35 LLR scaling:
     *    OP 35 computes:
     *      w_pre = (Z_rot * q_gain_q15) >> 15   (exact VA.vmpyxp_conj with im=0)
     *      QPSK:   llr = clamp(w_pre >> q_rshift, -7, +7)     target = 5.0 * Z / mean_p_eff
     *      16-QAM: target_w = 5.0 * sqrt(10) * Z / mean_p_eff (in fixed-point shifted by << bnd_sh)
     *              In OP 35 16-QAM, w is kept in int16 with 2 fractional bits (or q_rshift=0:
     *              target = 5*sqrt(10)*Z/mean_p_eff -> bnd[i] = 10*p_tone[i]/mean_p_eff).
     *              Even cleaner: keep Q11-ish fractional precision (scale = 2^frac, frac = 4 -> +/-16*7=112
     *              fits int16 easily up to +/-32767!), do branchless max-log in Q(frac), then >> frac! */
    for (uint32_t i = 0u; i < 9u; i++) out_cfg->reserved[i] = 0u;
    out_cfg->mcs = (uint32_t)mcs;
    out_cfg->llr_fmt = (uint32_t)llr_fmt;
    out_cfg->pilot_base = 3u;
    out_cfg->ext_rot_addr = 0u;
    out_cfg->sfo_addr = 0u;
    uint32_t *bnd32 = (uint32_t *)out_cfg->bnd_iq;
    for (int i = 0; i < 64; i++) bnd32[i] = 0u;
    for (int i = 0; i < 127; i++) out_cfg->pilot_pol[i] = k_s2a_pilot_pol[i];
    out_cfg->pilot_pol[127] = 0;

    int qam16 = (mcs >= 3u);
    if (!qam16) {
        /* QPSK: Z_rot * (q_gain_q15 / 32768) / 2^q_rshift = (5.0 / mean_p_eff) * Z_rot
         * Allow negative rsh down to -4 so ultra-weak bursts never clip gain below target. */
        float g_lin = 5.0f / mean_p_eff;
        int32_t rsh = 0;
        while (rsh < 12 && g_lin * (float)(1 << (rsh + 1)) <= 0.99f) rsh++;
        while (rsh > -4 && g_lin * (rsh >= 0 ? (float)(1 << rsh) : (1.0f / (float)(1 << (-rsh)))) > 0.99f) rsh--;
        float sc_r = (rsh >= 0) ? (float)(1 << rsh) : (1.0f / (float)(1 << (-rsh)));
        float g_q15 = g_lin * sc_r * 32768.0f;
        if (g_q15 > 32767.0f) g_q15 = 32767.0f;
        if (g_q15 < 1.0f) g_q15 = 1.0f;
        out_cfg->q_gain_q15 = s2a_lrintf(g_q15);
        out_cfg->q_rshift = rsh;
    } else {
        const float q16_s = (pa_compressed ? 3.0f : 5.0f) * 3.1622776601683795f;
        float g_base = q16_s / mean_p_eff;
        int32_t frac = 0;
        while (frac < 8 && g_base * (float)(1 << (frac + 1)) <= 0.95f) frac++;
        float g_q15 = g_base * (float)(1 << frac) * 32768.0f;
        if (g_q15 > 32767.0f) g_q15 = 32767.0f;
        if (g_q15 < 1.0f) g_q15 = 1.0f;
        out_cfg->q_gain_q15 = s2a_lrintf(g_q15);
        out_cfg->q_rshift = frac;
        float bnd_sc = (pa_compressed ? 6.0f : 10.0f) * (float)(1 << frac) * beta / mean_p_eff;
        for (int i = 0; i < 52; i++) {
            int16_t bv = s2a_sat16(s2a_lrintf(pu_arr[i] * bnd_sc));
            if (bv < 1) bv = 1;
            out_cfg->bnd_iq[2 * i + 0] = bv;
            out_cfg->bnd_iq[2 * i + 1] = bv;
        }
    }
    return 0;
}

/* Lightweight anchored QPSK H_dd fused directly into OP 35's existing sfo_iq[64] vector.
 * Active on PA-compressed QPSK bursts (n_syms >= 16); uses read_sym callback so both
 * fw/ap_falcon.c (DMEM Z -> DTCM tmp) and offline harnesses share bit-exact code. */
typedef const int16_t *(*falcon_s2a_read_sym_fn)(uint32_t sym_idx, void *ctx);

static inline void s2a_hdd_accum_nosfo(const uint32_t *zp, uint32_t r_re_pk, int32_t acc[28][2])
{
    for (uint32_t i = 0u; i < 28u; i++) {
        uint32_t zw = zp[i];
        int32_t ar = acc[i][0], ai = acc[i][1];
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
        int32_t rr, ri;
        uint32_t rw, qk, qi;
        __asm__(
            "smuad  %[rr], %[zw], %[rk]\n\t"
            "smusdx %[ri], %[rk], %[zw]\n\t"
            "asr    %[rr], %[rr], #15\n\t"
            "asr    %[ri], %[ri], #15\n\t"
            "pkhbt  %[rw], %[rr], %[ri], lsl #16\n\t"
            "asr    %[qk], %[rr], #31\n\t"
            "asr    %[qi], %[ri], #31\n\t"
            "orr    %[qk], %[qk], #1\n\t"
            "orr    %[qi], %[qi], #1\n\t"
            "pkhbt  %[qk], %[qk], %[qi], lsl #16\n\t"
            "smlad  %[ar], %[rw], %[qk], %[ar]\n\t"
            "smlsdx %[ai], %[qk], %[rw], %[ai]"
            : [rr]"=&r"(rr), [ri]"=&r"(ri), [rw]"=&r"(rw),
              [qk]"=&r"(qk), [qi]"=&r"(qi), [ar]"+r"(ar), [ai]"+r"(ai)
            : [zw]"r"(zw), [rk]"r"(r_re_pk));
#else
        int32_t rr = s2a_smuad_ab(zw, r_re_pk) >> 15;
        int32_t ri = s2a_smusdx_ba(zw, r_re_pk) >> 15;
        uint32_t rw = s2a_pack_iq16((int16_t)rr, (int16_t)ri);
        uint32_t qk = s2a_pack_iq16((rr < 0) ? -1 : 1, (ri < 0) ? -1 : 1);
        ar = s2a_smlad(rw, qk, ar);
        ai = s2a_smlsdx_ba(rw, qk, ai);
#endif
        acc[i][0] = ar;
        acc[i][1] = ai;
    }
}

static inline void s2a_hdd_accum_sfo(const uint32_t *zp, const uint32_t *sp, uint32_t r_re_pk, int32_t acc[28][2])
{
    for (uint32_t i = 0u; i < 28u; i++) {
        uint32_t zw = zp[i], sw = sp[i];
        int32_t ar = acc[i][0], ai = acc[i][1];
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
        int32_t rr, ri;
        uint32_t rw;
        __asm__(
            "smuad  %[rr], %[zw], %[rk]\n\t"
            "smusdx %[ri], %[rk], %[zw]\n\t"
            "asr    %[rr], %[rr], #15\n\t"
            "asr    %[ri], %[ri], #15\n\t"
            "pkhbt  %[rw], %[rr], %[ri], lsl #16\n\t"
            "smuad  %[rr], %[rw], %[sw]\n\t"
            "smusdx %[ri], %[sw], %[rw]\n\t"
            "asr    %[rr], %[rr], #31\n\t"
            "asr    %[ri], %[ri], #31\n\t"
            "orr    %[rr], %[rr], #1\n\t"
            "orr    %[ri], %[ri], #1\n\t"
            "pkhbt  %[rr], %[rr], %[ri], lsl #16\n\t"
            "smlad  %[ar], %[rw], %[rr], %[ar]\n\t"
            "smlsdx %[ai], %[rr], %[rw], %[ai]"
            : [rr]"=&r"(rr), [ri]"=&r"(ri), [rw]"=&r"(rw),
              [ar]"+r"(ar), [ai]"+r"(ai)
            : [zw]"r"(zw), [rk]"r"(r_re_pk), [sw]"r"(sw));
#else
        int32_t rr = s2a_smuad_ab(zw, r_re_pk) >> 15;
        int32_t ri = s2a_smusdx_ba(zw, r_re_pk) >> 15;
        uint32_t rw = s2a_pack_iq16((int16_t)rr, (int16_t)ri);
        int32_t t_r = s2a_smuad_ab(rw, sw);
        int32_t t_i = s2a_smusdx_ba(rw, sw);
        uint32_t qk = s2a_pack_iq16((t_r < 0) ? -1 : 1, (t_i < 0) ? -1 : 1);
        ar = s2a_smlad(rw, qk, ar);
        ai = s2a_smlsdx_ba(rw, qk, ai);
#endif
        acc[i][0] = ar;
        acc[i][1] = ai;
    }
}

/* Transposed, branchless, register-accumulated H_dd fast path:
 * z_t[ti][k] holds tone ti (k_s2a_data_idx_52[ti]) for strided symbol index k in [0..cnt_m). */
static inline void s2a_hdd_step_nosfo(uint32_t zw, uint32_t rk, int32_t *ar, int32_t *ai)
{
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
    int32_t rr, ri;
    uint32_t rw, qk, qi;
    __asm__(
        "smuad  %[rr], %[zw], %[rk]\n\t"
        "smusdx %[ri], %[rk], %[zw]\n\t"
        "asr    %[rr], %[rr], #15\n\t"
        "asr    %[ri], %[ri], #15\n\t"
        "pkhbt  %[rw], %[rr], %[ri], lsl #16\n\t"
        "asr    %[qk], %[rr], #31\n\t"
        "asr    %[qi], %[ri], #31\n\t"
        "orr    %[qk], %[qk], #1\n\t"
        "orr    %[qi], %[qi], #1\n\t"
        "pkhbt  %[qk], %[qk], %[qi], lsl #16\n\t"
        "smlad  %[ar], %[rw], %[qk], %[ar]\n\t"
        "smlsdx %[ai], %[qk], %[rw], %[ai]"
        : [rr]"=&r"(rr), [ri]"=&r"(ri), [rw]"=&r"(rw),
          [qk]"=&r"(qk), [qi]"=&r"(qi), [ar]"+r"(*ar), [ai]"+r"(*ai)
        : [zw]"r"(zw), [rk]"r"(rk));
#else
    int32_t rr = s2a_smuad_ab(zw, rk) >> 15;
    int32_t ri = s2a_smusdx_ba(zw, rk) >> 15;
    uint32_t rw = s2a_pack_iq16((int16_t)rr, (int16_t)ri);
    uint32_t qk = s2a_pack_iq16((rr < 0) ? -1 : 1, (ri < 0) ? -1 : 1);
    *ar = s2a_smlad(rw, qk, *ar);
    *ai = s2a_smlsdx_ba(rw, qk, *ai);
#endif
}

static inline void s2a_hdd_step_sfo(uint32_t zw, uint32_t rk, uint32_t sw, int32_t *ar, int32_t *ai)
{
#if defined(__arm__) && defined(__ARM_FEATURE_DSP)
    int32_t rr, ri;
    uint32_t rw;
    __asm__(
        "smuad  %[rr], %[zw], %[rk]\n\t"
        "smusdx %[ri], %[rk], %[zw]\n\t"
        "asr    %[rr], %[rr], #15\n\t"
        "asr    %[ri], %[ri], #15\n\t"
        "pkhbt  %[rw], %[rr], %[ri], lsl #16\n\t"
        "smuad  %[rr], %[rw], %[sw]\n\t"
        "smusdx %[ri], %[sw], %[rw]\n\t"
        "asr    %[rr], %[rr], #31\n\t"
        "asr    %[ri], %[ri], #31\n\t"
        "orr    %[rr], %[rr], #1\n\t"
        "orr    %[ri], %[ri], #1\n\t"
        "pkhbt  %[rr], %[rr], %[ri], lsl #16\n\t"
        "smlad  %[ar], %[rw], %[rr], %[ar]\n\t"
        "smlsdx %[ai], %[rr], %[rw], %[ai]"
        : [rr]"=&r"(rr), [ri]"=&r"(ri), [rw]"=&r"(rw),
          [ar]"+r"(*ar), [ai]"+r"(*ai)
        : [zw]"r"(zw), [rk]"r"(rk), [sw]"r"(sw));
#else
    int32_t rr = s2a_smuad_ab(zw, rk) >> 15;
    int32_t ri = s2a_smusdx_ba(zw, rk) >> 15;
    uint32_t rw = s2a_pack_iq16((int16_t)rr, (int16_t)ri);
    int32_t tr = s2a_smuad_ab(rw, sw);
    int32_t t_i = s2a_smusdx_ba(rw, sw);
    uint32_t qk = s2a_pack_iq16((tr < 0) ? -1 : 1, (t_i < 0) ? -1 : 1);
    *ar = s2a_smlad(rw, qk, *ar);
    *ai = s2a_smlsdx_ba(rw, qk, *ai);
#endif
}

static inline void falcon_s2a_refine_hdd_sfo_t(const uint32_t z_t[52][68],
                                               uint32_t cnt_m,
                                               uint32_t n_syms,
                                               uint8_t mcs,
                                               int pa_compressed,
                                               const int16_t *rot_iq,
                                               int16_t sfo_iq[128],
                                               int *io_use_sfo)
{
    if (!z_t || !rot_iq || !sfo_iq || !io_use_sfo || cnt_m == 0u) return;
    if (!pa_compressed || mcs > 2u || n_syms < 16u) return;
    if (cnt_m > 68u) cnt_m = 68u;

    uint32_t step_m = (n_syms >= 96u) ? 4u : (n_syms >= 48u) ? 2u : 1u;
    uint32_t rot_step[68];
    uint32_t n_use = 0u;
    for (uint32_t k = 0u; k < cnt_m; k++) {
        uint32_t m = k * step_m;
        if (m >= n_syms) break;
        rot_step[k] = s2a_pack_iq16(rot_iq[2u * m + 0u], rot_iq[2u * m + 1u]);
        n_use++;
    }
    if (n_use == 0u) return;

    const int use_sfo0 = *io_use_sfo;
    const uint32_t *sfo32 = (const uint32_t *)(const void *)sfo_iq;
    float g_r[52], g_i[52];
    float g_max2 = 1e-12f;

    if (!use_sfo0) {
        for (uint32_t ti = 0u; ti < 52u; ti++) {
            const uint32_t *zp = z_t[ti];
            int32_t ar = 0, ai = 0;
            uint32_t k = 0u;
            for (; k + 1u < n_use; k += 2u) {
                uint32_t zw0 = zp[k],      rk0 = rot_step[k];
                uint32_t zw1 = zp[k + 1u], rk1 = rot_step[k + 1u];
                s2a_hdd_step_nosfo(zw0, rk0, &ar, &ai);
                s2a_hdd_step_nosfo(zw1, rk1, &ar, &ai);
            }
            if (k < n_use) {
                s2a_hdd_step_nosfo(zp[k], rot_step[k], &ar, &ai);
            }
            float far = (float)ar, fai = (float)ai;
            float inv_m = 1.0f / s2a_sqrtf(far * far + fai * fai + 1.0f);
            float gr = far * inv_m + 0.25f;
            float gi = fai * inv_m;
            g_r[ti] = gr;
            g_i[ti] = gi;
            float m2 = gr * gr + gi * gi;
            if (m2 > g_max2) g_max2 = m2;
        }
    } else {
        for (uint32_t ti = 0u; ti < 52u; ti++) {
            int b = k_s2a_data_idx_52[ti];
            const uint32_t *zp = z_t[ti];
            uint32_t sw = sfo32[b];
            int32_t ar = 0, ai = 0;
            uint32_t k = 0u;
            for (; k + 1u < n_use; k += 2u) {
                uint32_t zw0 = zp[k],      rk0 = rot_step[k];
                uint32_t zw1 = zp[k + 1u], rk1 = rot_step[k + 1u];
                s2a_hdd_step_sfo(zw0, rk0, sw, &ar, &ai);
                s2a_hdd_step_sfo(zw1, rk1, sw, &ar, &ai);
            }
            if (k < n_use) {
                s2a_hdd_step_sfo(zp[k], rot_step[k], sw, &ar, &ai);
            }
            float far = (float)ar, fai = (float)ai;
            float inv_m = 1.0f / s2a_sqrtf(far * far + fai * fai + 1.0f);
            float sr0 = (float)sfo_iq[2 * b + 0] * (1.0f / 32767.0f);
            float si0 = (float)sfo_iq[2 * b + 1] * (1.0f / 32767.0f);
            float gr = far * inv_m + 0.25f * sr0;
            float gi = fai * inv_m + 0.25f * si0;
            g_r[ti] = gr;
            g_i[ti] = gi;
            float m2 = gr * gr + gi * gi;
            if (m2 > g_max2) g_max2 = m2;
        }
    }
    float sc = 32767.0f / s2a_sqrtf(g_max2);
    uint32_t *sfo_dst = (uint32_t *)sfo_iq;
    for (int b = 0; b < 64; b++) sfo_dst[b] = 0x00007fffu;
    for (uint32_t ti = 0u; ti < 52u; ti++) {
        int b = k_s2a_data_idx_52[ti];
        sfo_iq[2 * b + 0] = s2a_sat16(s2a_lrintf(g_r[ti] * sc));
        sfo_iq[2 * b + 1] = s2a_sat16(s2a_lrintf(g_i[ti] * sc));
    }
    *io_use_sfo = 1;
}

static inline void falcon_s2a_refine_hdd_sfo(falcon_s2a_read_sym_fn read_sym,
                                             void *read_ctx,
                                             uint32_t n_syms,
                                             uint8_t mcs,
                                             int pa_compressed,
                                             const int16_t *rot_iq,
                                             int16_t sfo_iq[128],
                                             int *io_use_sfo)
{
    if (!read_sym || !rot_iq || !sfo_iq || !io_use_sfo) return;
    if (!pa_compressed || mcs > 2u || n_syms < 16u) return;

    uint32_t step_m = (n_syms >= 96u) ? 4u : (n_syms >= 48u) ? 2u : 1u;
    int32_t acc[64][2];
    uint32_t *a32 = (uint32_t *)acc;
    for (int i = 0; i < 128; i++) a32[i] = 0u;

    const int use_sfo0 = *io_use_sfo;
    const uint32_t *sfo32 = (const uint32_t *)(const void *)sfo_iq;
    uint32_t cnt_m = 0u;
    if (!use_sfo0) {
        for (uint32_t m = 0u; m < n_syms; m += step_m) {
            const int16_t *z = read_sym(m, read_ctx);
            if (!z) continue;
            cnt_m++;
            const uint32_t *z32 = (const uint32_t *)(const void *)z;
            uint32_t r_re_pk = s2a_pack_iq16(rot_iq[2u * m + 0u], rot_iq[2u * m + 1u]);
            s2a_hdd_accum_nosfo(z32 + 1,  r_re_pk, acc + 1);
            s2a_hdd_accum_nosfo(z32 + 36, r_re_pk, acc + 36);
        }
    } else {
        for (uint32_t m = 0u; m < n_syms; m += step_m) {
            const int16_t *z = read_sym(m, read_ctx);
            if (!z) continue;
            cnt_m++;
            const uint32_t *z32 = (const uint32_t *)(const void *)z;
            uint32_t r_re_pk = s2a_pack_iq16(rot_iq[2u * m + 0u], rot_iq[2u * m + 1u]);
            s2a_hdd_accum_sfo(z32 + 1,  sfo32 + 1,  r_re_pk, acc + 1);
            s2a_hdd_accum_sfo(z32 + 36, sfo32 + 36, r_re_pk, acc + 36);
        }
    }
    if (cnt_m == 0u) return;

    float g_r[64], g_i[64];
    float g_max = 1e-6f;
    for (int ti = 0; ti < 52; ti++) {
        int b = k_s2a_data_idx_52[ti];
        float ar = (float)acc[b][0], ai = (float)acc[b][1];
        float inv_m = 1.0f / s2a_sqrtf(ar * ar + ai * ai + 1.0f);
        float sr0 = use_sfo0 ? ((float)sfo_iq[2 * b + 0] * (1.0f / 32767.0f)) : 1.0f;
        float si0 = use_sfo0 ? ((float)sfo_iq[2 * b + 1] * (1.0f / 32767.0f)) : 0.0f;
        g_r[b] = ar * inv_m + 0.25f * sr0;
        g_i[b] = ai * inv_m + 0.25f * si0;
        float mag = s2a_sqrtf(g_r[b] * g_r[b] + g_i[b] * g_i[b]);
        if (mag > g_max) g_max = mag;
    }
    float sc = 32767.0f / g_max;
    uint32_t *sfo_dst = (uint32_t *)sfo_iq;
    for (int b = 0; b < 64; b++) sfo_dst[b] = 0x00007fffu;
    for (int ti = 0; ti < 52; ti++) {
        int b = k_s2a_data_idx_52[ti];
        sfo_iq[2 * b + 0] = s2a_sat16(s2a_lrintf(g_r[b] * sc));
        sfo_iq[2 * b + 1] = s2a_sat16(s2a_lrintf(g_i[b] * sc));
    }
    *io_use_sfo = 1;
}

#ifdef __cplusplus
}
#endif
#endif /* FALCON_STAGE2A_PHY_H */
