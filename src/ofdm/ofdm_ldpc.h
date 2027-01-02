/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * ofdm_ldpc.h — IEEE 802.11n QC-LDPC encoder, syndrome checker, and
 * layered normalized min-sum (alpha = 0.75) decoder with portable C11 scalar
 * and bit-exact ARM64 NEON 16-lane int8x16_t backends.
 *
 * Input LLR convention matches Falcon Stage 2A OP 35 / ofdm_viterbi.c:
 *   positive (+7) => bit 1, negative (-7) => bit 0.
 * Zero dynamic allocation; thread-safe across all worker threads.
 */
#ifndef FALCON_OFDM_LDPC_H
#define FALCON_OFDM_LDPC_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define OFDM_LDPC_DEFAULT_ITERS  8

/* Systematic QC-LDPC encoder for IEEE 802.11n Annex R (Z in {27,54,81}, rate_idx 0..3).
 * info_bits: K = Kb * Z bits (0/1). out_cw_bits: N = 24 * Z bits (0/1).
 * Returns 0 on success, -1 on invalid parameters or self-check failure. */
int ofdm_ldpc_encode_cw(int z, int rate_idx, const uint8_t *info_bits, uint8_t *out_cw_bits);

/* Returns the number of violated parity-check equations (0 = valid codeword), or -1 on error. */
int ofdm_ldpc_check_syndrome(int z, int rate_idx, const uint8_t *cw_bits);

/* Single-codeword layered NMS decoder (alpha = 0.75, pack4 upscale x4 into symmetric [-127..+127]).
 * rx_llrs: natural coded-bit LLRs (+ favors bit 1, - favors bit 0).
 * Returns 0 if syndrome converged (valid codeword), 1 if max_iters hit without convergence, -1 on error. */
int ofdm_ldpc_decode_cw_scalar(int z, int rate_idx,
                               int n_shrt, int n_punc, int n_rep,
                               const int8_t *rx_llrs, size_t n_rx_llrs,
                               int max_iters,
                               uint8_t *out_info_bits, int *out_iters);

int ofdm_ldpc_decode_cw(int z, int rate_idx,
                        int n_shrt, int n_punc, int n_rep,
                        const int8_t *rx_llrs, size_t n_rx_llrs,
                        int max_iters,
                        uint8_t *out_info_bits, int *out_iters);

/* Multi-codeword IEEE 802.11n packet LDPC decoder (MCS 0..7, ht_len 1..4095).
 * coded_llrs: natural subcarrier-order LLRs (+ favors bit 1, - favors bit 0).
 * out_info_bits: receives N_pld = 16 + 8 * ht_len decoded bits (0/1).
 * Returns 0 if all codewords converged, 1 if >=1 codeword hit max_iters, -1 on invalid params. */
int ofdm_ldpc_decode_packet(const int8_t *coded_llrs, size_t n_coded_llrs,
                            uint8_t mcs, uint16_t ht_len, int max_iters,
                            uint8_t *out_info_bits,
                            int *out_total_iters, int *out_cw_failed);

#ifdef __cplusplus
}
#endif
#endif /* FALCON_OFDM_LDPC_H */
