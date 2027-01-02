/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * falcon_ldpc_params.h — Shared pure-integer IEEE 802.11n §19.3.11.7.5 (Table 19-16)
 * LDPC codeword framing helper.
 *
 * ZERO floating-point operations (safe for freestanding Cortex-M7 fw/ap_falcon.c
 * and host/ARM64 src/ofdm/ofdm_rx.c + src/ofdm/ofdm_ldpc.c).
 */
#ifndef FALCON_LDPC_PARAMS_H
#define FALCON_LDPC_PARAMS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FALCON_LDPC_RATE_12  0u
#define FALCON_LDPC_RATE_23  1u
#define FALCON_LDPC_RATE_34  2u
#define FALCON_LDPC_RATE_56  3u

typedef struct {
    uint32_t n_pld;     /* 16 + 8 * ht_len (zero BCC tail bits) */
    uint32_t n_avbits;  /* n_sym * n_cbps */
    uint32_t n_sym;     /* OFDM data symbols (incl. extra_sym if triggered) */
    uint32_t n_cw;      /* number of LDPC codewords */
    uint32_t l_ldpc;    /* 648, 1296, or 1944 */
    uint32_t z;         /* 27, 54, or 81 */
    uint32_t k_cw;      /* info bits per full codeword = l_ldpc * R */
    uint32_t m_cw;      /* parity bits per full codeword = l_ldpc - k_cw */
    uint32_t n_shrt;    /* total shortened info bits across n_cw codewords */
    uint32_t n_punc;    /* total punctured parity bits across n_cw codewords */
    uint32_t n_rep;     /* total repeated coded bits across n_cw codewords */
    uint8_t  rate_idx;  /* FALCON_LDPC_RATE_* (0..3) */
    uint8_t  extra_sym; /* 0 or 1 */
    uint8_t  r_num;     /* rate numerator: 1, 2, 3, or 5 */
    uint8_t  r_den;     /* rate denominator: 2, 3, 4, or 6 */
} falcon_ldpc_params_t;

static inline int falcon_ldpc_compute_params(uint16_t ht_len,
                                             uint32_t n_cbps,
                                             uint32_t n_dbps,
                                             uint8_t rate_idx,
                                             falcon_ldpc_params_t *out)
{
    if (!out || ht_len < 1u || ht_len > 4095u || n_cbps == 0u || n_dbps == 0u || rate_idx > 3u) {
        return -1;
    }

    static const uint8_t k_rnum[4] = { 1u, 2u, 3u, 5u };
    static const uint8_t k_rden[4] = { 2u, 3u, 4u, 6u };
    const uint32_t r_num = (uint32_t)k_rnum[rate_idx];
    const uint32_t r_den = (uint32_t)k_rden[rate_idx];

    /* Step 1: payload bit count (16 SERVICE + 8*LENGTH; NO +6 BCC tail bits) */
    const uint32_t n_pld = 16u + (uint32_t)ht_len * 8u;
    uint32_t n_sym = (n_pld + n_dbps - 1u) / n_dbps;
    uint32_t n_avbits = n_sym * n_cbps;

    /* Step 2: IEEE 802.11n Table 19-16 (N_cw, L_ldpc) — pure integer exact comparisons */
    uint32_t n_cw = 1u;
    uint32_t l_ldpc = 1944u;
    const uint32_t diff = (n_avbits > n_pld) ? (n_avbits - n_pld) : 0u;
    const uint32_t one_minus_r_num = r_den - r_num;

    if (n_avbits <= 648u) {
        n_cw = 1u;
        l_ldpc = (r_den * diff >= 912u * one_minus_r_num) ? 1296u : 648u;
    } else if (n_avbits <= 1296u) {
        n_cw = 1u;
        l_ldpc = (r_den * diff >= 1464u * one_minus_r_num) ? 1944u : 1296u;
    } else if (n_avbits <= 1944u) {
        n_cw = 1u;
        l_ldpc = 1944u;
    } else if (n_avbits <= 2592u) {
        n_cw = 2u;
        l_ldpc = (r_den * diff >= 2916u * one_minus_r_num) ? 1944u : 1296u;
    } else {
        const uint32_t k_1944 = (1944u * r_num) / r_den;
        n_cw = (n_pld + k_1944 - 1u) / k_1944;
        l_ldpc = 1944u;
    }

    const uint32_t z = l_ldpc / 24u;
    const uint32_t k_cw = (l_ldpc * r_num) / r_den;
    const uint32_t m_cw = l_ldpc - k_cw;

    /* Step 3: Shortening bits */
    const uint32_t tot_k = n_cw * k_cw;
    const uint32_t tot_l = n_cw * l_ldpc;
    const uint32_t n_shrt = (tot_k > n_pld) ? (tot_k - n_pld) : 0u;

    /* Step 4: Puncturing bits + extra OFDM symbol check (pure integer, zero floats) */
    uint32_t n_punc = (tot_l > n_avbits + n_shrt) ? (tot_l - n_avbits - n_shrt) : 0u;
    const uint32_t tot_par = n_cw * m_cw;
    const int cond_a = (10u * n_punc > tot_par) &&
                       (10u * n_shrt * one_minus_r_num < 12u * n_punc * r_num);
    const int cond_b = (10u * n_punc > 3u * tot_par);
    const uint8_t extra_sym = (cond_a || cond_b) ? 1u : 0u;
    if (extra_sym) {
        n_sym += 1u;
        n_avbits += n_cbps;
        n_punc = (tot_l > n_avbits + n_shrt) ? (tot_l - n_avbits - n_shrt) : 0u;
    }

    /* Step 5: Repetition bits */
    const uint32_t n_rep = (n_avbits + n_shrt > tot_l) ? (n_avbits + n_shrt - tot_l) : 0u;

    out->n_pld     = n_pld;
    out->n_avbits  = n_avbits;
    out->n_sym     = n_sym;
    out->n_cw      = n_cw;
    out->l_ldpc    = l_ldpc;
    out->z         = z;
    out->k_cw      = k_cw;
    out->m_cw      = m_cw;
    out->n_shrt    = n_shrt;
    out->n_punc    = n_punc;
    out->n_rep     = n_rep;
    out->rate_idx  = rate_idx;
    out->extra_sym = extra_sym;
    out->r_num     = (uint8_t)r_num;
    out->r_den     = (uint8_t)r_den;
    return 0;
}

/* MCS 0..7 framing for 20 MHz / half-clocked 10 MHz HT-MF (N_ss = 1, 52 data tones). */
static inline int falcon_ldpc_mcs_params(uint8_t mcs, uint16_t ht_len, falcon_ldpc_params_t *out)
{
    static const uint16_t k_cbps[8] = { 52u, 104u, 104u, 208u, 208u, 312u, 312u, 312u };
    static const uint16_t k_dbps[8] = { 26u,  52u,  78u, 104u, 156u, 208u, 234u, 260u };
    static const uint8_t  k_rate[8] = {
        FALCON_LDPC_RATE_12, FALCON_LDPC_RATE_12, FALCON_LDPC_RATE_34, FALCON_LDPC_RATE_12,
        FALCON_LDPC_RATE_34, FALCON_LDPC_RATE_23, FALCON_LDPC_RATE_34, FALCON_LDPC_RATE_56
    };
    if (mcs > 7u) return -1;
    return falcon_ldpc_compute_params(ht_len, k_cbps[mcs], k_dbps[mcs], k_rate[mcs], out);
}

static inline uint32_t falcon_ldpc_cw_shrt(const falcon_ldpc_params_t *p, uint32_t i)
{
    return (p->n_shrt / p->n_cw) + ((i < (p->n_shrt % p->n_cw)) ? 1u : 0u);
}

static inline uint32_t falcon_ldpc_cw_punc(const falcon_ldpc_params_t *p, uint32_t i)
{
    return (p->n_punc / p->n_cw) + ((i < (p->n_punc % p->n_cw)) ? 1u : 0u);
}

static inline uint32_t falcon_ldpc_cw_rep(const falcon_ldpc_params_t *p, uint32_t i)
{
    return (p->n_rep / p->n_cw) + ((i < (p->n_rep % p->n_cw)) ? 1u : 0u);
}

#ifdef __cplusplus
}
#endif
#endif /* FALCON_LDPC_PARAMS_H */
