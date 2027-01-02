/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * ofdm_ldpc.c — IEEE 802.11n QC-LDPC encoder & layered NMS decoder (alpha = 0.75).
 *
 * Supports all 12 Annex R matrices: Z in {27, 54, 81} x R in {1/2, 2/3, 3/4, 5/6}.
 * Internal sign convention (textbook): L > 0 => bit 0, L < 0 => bit 1.
 * External input convention (Falcon OP 35 / ofdm_viterbi.c): +7 => bit 1, -7 => bit 0.
 * On entry: clamp input LLR to [-7..+7], negate, and upscale x4 into [-28..+28] inside
 * symmetric int8 [-127..+127] (proven optimal for alpha=0.75 NMS without ±127 saturation).
 *
 * Zero dynamic allocation; thread-safe across all worker threads.
 */
#include "ofdm_ldpc.h"
#include "falcon_ldpc_params.h"

#include <pthread.h>
#include <string.h>

#if defined(__aarch64__) && defined(__ARM_NEON)
#include <arm_neon.h>
#define OFDMLDPC_USE_NEON 1
#else
#define OFDMLDPC_USE_NEON 0
#endif

#define LDPC_NB        24
#define LDPC_MAX_MB    12
#define LDPC_MAX_Z     81
#define LDPC_MAX_DEG   22
#define LDPC_MAX_EDGES 88
#define LDPC_L_STRIDE  192 /* >= 2 * 81 + 16, 16B-aligned for branchless vextq_s8 loads */
#define LDPC_Z_PAD     96  /* >= 81 rounded up to 16B */
#define LDPC_SCALE     4   /* proven optimal pack4 upscale factor for alpha=0.75 int8 NMS */

/* Triple-verified IEEE Std 802.11n Annex R parity-check base matrices. */
static const int8_t k_h_648_12[12][24] = {
    {  0, -1, -1, -1,  0,  0, -1, -1,  0, -1, -1,  0,  1,  0, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 22,  0, -1, -1, 17, -1,  0,  0, 12, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {  6, -1,  0, -1, 10, -1, -1, -1, 24, -1,  0, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1, -1, -1},
    {  2, -1, -1,  0, 20, -1, -1, -1, 25,  0, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1, -1},
    { 23, -1, -1, -1,  3, -1, -1, -1,  0, -1,  9, 11, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1},
    { 24, -1, 23,  1, 17, -1,  3, -1, 10, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1},
    { 25, -1, -1, -1,  8, -1, -1, -1,  7, 18, -1, -1,  0, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1},
    { 13, 24, -1, -1,  0, -1,  8, -1,  6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1},
    {  7, 20, -1, 16, 22, 10, -1, -1, 23, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1},
    { 11, -1, -1, -1, 19, -1, -1, -1, 13, -1,  3, 17, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1},
    { 25, -1,  8, -1, 23, 18, -1, 14,  9, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0},
    {  3, -1, -1, -1, 16, -1, -1,  2, 25,  5, -1, -1,  1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0},
};

static const int8_t k_h_648_23[8][24] = {
    { 25, 26, 14, -1, 20, -1,  2, -1,  4, -1, -1,  8, -1, 16, -1, 18,  1,  0, -1, -1, -1, -1, -1, -1},
    { 10,  9, 15, 11, -1,  0, -1,  1, -1, -1, 18, -1,  8, -1, 10, -1, -1,  0,  0, -1, -1, -1, -1, -1},
    { 16,  2, 20, 26, 21, -1,  6, -1,  1, 26, -1,  7, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1},
    { 10, 13,  5,  0, -1,  3, -1,  7, -1, -1, 26, -1, -1, 13, -1, 16, -1, -1, -1,  0,  0, -1, -1, -1},
    { 23, 14, 24, -1, 12, -1, 19, -1, 17, -1, -1, -1, 20, -1, 21, -1,  0, -1, -1, -1,  0,  0, -1, -1},
    {  6, 22,  9, 20, -1, 25, -1, 17, -1,  8, -1, 14, -1, 18, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1},
    { 14, 23, 21, 11, 20, -1, 24, -1, 18, -1, 19, -1, -1, -1, -1, 22, -1, -1, -1, -1, -1, -1,  0,  0},
    { 17, 11, 11, 20, -1, 21, -1, 26, -1,  3, -1, -1, 18, -1, 26, -1,  1, -1, -1, -1, -1, -1, -1,  0},
};

static const int8_t k_h_648_34[6][24] = {
    { 16, 17, 22, 24,  9,  3, 14, -1,  4,  2,  7, -1, 26, -1,  2, -1, 21, -1,  1,  0, -1, -1, -1, -1},
    { 25, 12, 12,  3,  3, 26,  6, 21, -1, 15, 22, -1, 15, -1,  4, -1, -1, 16, -1,  0,  0, -1, -1, -1},
    { 25, 18, 26, 16, 22, 23,  9, -1,  0, -1,  4, -1,  4, -1,  8, 23, 11, -1, -1, -1,  0,  0, -1, -1},
    {  9,  7,  0,  1, 17, -1, -1,  7,  3, -1,  3, 23, -1, 16, -1, -1, 21, -1,  0, -1, -1,  0,  0, -1},
    { 24,  5, 26,  7,  1, -1, -1, 15, 24, 15, -1,  8, -1, 13, -1, 13, -1, 11, -1, -1, -1, -1,  0,  0},
    {  2,  2, 19, 14, 24,  1, 15, 19, -1, 21, -1,  2, -1, 24, -1,  3, -1,  2,  1, -1, -1, -1, -1,  0},
};

static const int8_t k_h_648_56[4][24] = {
    { 17, 13,  8, 21,  9,  3, 18, 12, 10,  0,  4, 15, 19,  2,  5, 10, 26, 19, 13, 13,  1,  0, -1, -1},
    {  3, 12, 11, 14, 11, 25,  5, 18,  0,  9,  2, 26, 26, 10, 24,  7, 14, 20,  4,  2, -1,  0,  0, -1},
    { 22, 16,  4,  3, 10, 21, 12,  5, 21, 14, 19,  5, -1,  8,  5, 18, 11,  5,  5, 15,  0, -1,  0,  0},
    {  7,  7, 14, 14,  4, 16, 16, 24, 24, 10,  1,  7, 15,  6, 10, 26,  8, 18, 21, 14,  1, -1, -1,  0},
};

static const int8_t k_h_1296_12[12][24] = {
    { 40, -1, -1, -1, 22, -1, 49, 23, 43, -1, -1, -1,  1,  0, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 50,  1, -1, -1, 48, 35, -1, -1, 13, -1, 30, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 39, 50, -1, -1,  4, -1,  2, -1, -1, -1, -1, 49, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1, -1, -1},
    { 33, -1, -1, 38, 37, -1, -1,  4,  1, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1, -1},
    { 45, -1, -1, -1,  0, 22, -1, -1, 20, 42, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1},
    { 51, -1, -1, 48, 35, -1, -1, -1, 44, -1, 18, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1},
    { 47, 11, -1, -1, -1, 17, -1, -1, 51, -1, -1, -1,  0, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1},
    {  5, -1, 25, -1,  6, -1, 45, -1, 13, 40, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1},
    { 33, -1, -1, 34, 24, -1, -1, -1, 23, -1, -1, 46, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1},
    {  1, -1, 27, -1,  1, -1, -1, -1, 38, -1, 44, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1},
    { -1, 18, -1, -1, 23, -1, -1,  8,  0, 35, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0},
    { 49, -1, 17, -1, 30, -1, -1, -1, 34, -1, -1, 19,  1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0},
};

static const int8_t k_h_1296_23[8][24] = {
    { 39, 31, 22, 43, -1, 40,  4, -1, 11, -1, -1, 50, -1, -1, -1,  6,  1,  0, -1, -1, -1, -1, -1, -1},
    { 25, 52, 41,  2,  6, -1, 14, -1, 34, -1, -1, -1, 24, -1, 37, -1, -1,  0,  0, -1, -1, -1, -1, -1},
    { 43, 31, 29,  0, 21, -1, 28, -1, -1,  2, -1, -1,  7, -1, 17, -1, -1, -1,  0,  0, -1, -1, -1, -1},
    { 20, 33, 48, -1,  4, 13, -1, 26, -1, -1, 22, -1, -1, 46, 42, -1, -1, -1, -1,  0,  0, -1, -1, -1},
    { 45,  7, 18, 51, 12, 25, -1, -1, -1, 50, -1, -1,  5, -1, -1, -1,  0, -1, -1, -1,  0,  0, -1, -1},
    { 35, 40, 32, 16,  5, -1, -1, 18, -1, -1, 43, 51, -1, 32, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1},
    {  9, 24, 13, 22, 28, -1, -1, 37, -1, -1, 25, -1, -1, 52, -1, 13, -1, -1, -1, -1, -1, -1,  0,  0},
    { 32, 22,  4, 21, 16, -1, -1, -1, 27, 28, -1, 38, -1, -1, -1,  8,  1, -1, -1, -1, -1, -1, -1,  0},
};

static const int8_t k_h_1296_34[6][24] = {
    { 39, 40, 51, 41,  3, 29,  8, 36, -1, 14, -1,  6, -1, 33, -1, 11, -1,  4,  1,  0, -1, -1, -1, -1},
    { 48, 21, 47,  9, 48, 35, 51, -1, 38, -1, 28, -1, 34, -1, 50, -1, 50, -1, -1,  0,  0, -1, -1, -1},
    { 30, 39, 28, 42, 50, 39,  5, 17, -1,  6, -1, 18, -1, 20, -1, 15, -1, 40, -1, -1,  0,  0, -1, -1},
    { 29,  0,  1, 43, 36, 30, 47, -1, 49, -1, 47, -1,  3, -1, 35, -1, 34, -1,  0, -1, -1,  0,  0, -1},
    {  1, 32, 11, 23, 10, 44, 12,  7, -1, 48, -1,  4, -1,  9, -1, 17, -1, 16, -1, -1, -1, -1,  0,  0},
    { 13,  7, 15, 47, 23, 16, 47, -1, 43, -1, 29, -1, 52, -1,  2, -1, 53, -1,  1, -1, -1, -1, -1,  0},
};

static const int8_t k_h_1296_56[4][24] = {
    { 48, 29, 37, 52,  2, 16,  6, 14, 53, 31, 34,  5, 18, 42, 53, 31, 45, -1, 46, 52,  1,  0, -1, -1},
    { 17,  4, 30,  7, 43, 11, 24,  6, 14, 21,  6, 39, 17, 40, 47,  7, 15, 41, 19, -1, -1,  0,  0, -1},
    {  7,  2, 51, 31, 46, 23, 16, 11, 53, 40, 10,  7, 46, 53, 33, 35, -1, 25, 35, 38,  0, -1,  0,  0},
    { 19, 48, 41,  1, 10,  7, 36, 47,  5, 29, 52, 52, 31, 10, 26,  6,  3,  2, -1, 51,  1, -1, -1,  0},
};

static const int8_t k_h_1944_12[12][24] = {
    { 57, -1, -1, -1, 50, -1, 11, -1, 50, -1, 79, -1,  1,  0, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {  3, -1, 28, -1,  0, -1, -1, -1, 55,  7, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 30, -1, -1, -1, 24, 37, -1, -1, 56, 14, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1, -1, -1},
    { 62, 53, -1, -1, 53, -1, -1,  3, 35, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1, -1},
    { 40, -1, -1, 20, 66, -1, -1, 22, 28, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1, -1},
    {  0, -1, -1, -1,  8, -1, 42, -1, 50, -1, -1,  8, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1},
    { 69, 79, 79, -1, -1, -1, 56, -1, 52, -1, -1, -1,  0, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1},
    { 65, -1, -1, -1, 38, 57, -1, -1, 72, -1, 27, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1},
    { 64, -1, -1, -1, 14, 52, -1, -1, 30, -1, -1, 32, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1, -1},
    { -1, 45, -1, 70,  0, -1, -1, -1, 77,  9, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0, -1},
    {  2, 56, -1, 57, 35, -1, -1, -1, -1, -1, 12, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0,  0},
    { 24, -1, 61, -1, 60, -1, -1, 27, 51, -1, -1, 16,  1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  0},
};

static const int8_t k_h_1944_23[8][24] = {
    { 61, 75,  4, 63, 56, -1, -1, -1, -1, -1, -1,  8, -1,  2, 17, 25,  1,  0, -1, -1, -1, -1, -1, -1},
    { 56, 74, 77, 20, -1, -1, -1, 64, 24,  4, 67, -1,  7, -1, -1, -1, -1,  0,  0, -1, -1, -1, -1, -1},
    { 28, 21, 68, 10,  7, 14, 65, -1, -1, -1, 23, -1, -1, -1, 75, -1, -1, -1,  0,  0, -1, -1, -1, -1},
    { 48, 38, 43, 78, 76, -1, -1, -1, -1,  5, 36, -1, 15, 72, -1, -1, -1, -1, -1,  0,  0, -1, -1, -1},
    { 40,  2, 53, 25, -1, 52, 62, -1, 20, -1, -1, 44, -1, -1, -1, -1,  0, -1, -1, -1,  0,  0, -1, -1},
    { 69, 23, 64, 10, 22, -1, 21, -1, -1, -1, -1, -1, 68, 23, 29, -1, -1, -1, -1, -1, -1,  0,  0, -1},
    { 12,  0, 68, 20, 55, 61, -1, 40, -1, -1, -1, 52, -1, -1, -1, 44, -1, -1, -1, -1, -1, -1,  0,  0},
    { 58,  8, 34, 64, 78, -1, -1, 11, 78, 24, -1, -1, -1, -1, -1, 58,  1, -1, -1, -1, -1, -1, -1,  0},
};

static const int8_t k_h_1944_34[6][24] = {
    { 48, 29, 28, 39,  9, 61, -1, -1, -1, 63, 45, 80, -1, -1, -1, 37, 32, 22,  1,  0, -1, -1, -1, -1},
    {  4, 49, 42, 48, 11, 30, -1, -1, -1, 49, 17, 41, 37, 15, -1, 54, -1, -1, -1,  0,  0, -1, -1, -1},
    { 35, 76, 78, 51, 37, 35, 21, -1, 17, 64, -1, -1, -1, 59,  7, -1, -1, 32, -1, -1,  0,  0, -1, -1},
    {  9, 65, 44,  9, 54, 56, 73, 34, 42, -1, -1, -1, 35, -1, -1, -1, 46, 39,  0, -1, -1,  0,  0, -1},
    {  3, 62,  7, 80, 68, 26, -1, 80, 55, -1, 36, -1, 26, -1,  9, -1, 72, -1, -1, -1, -1, -1,  0,  0},
    { 26, 75, 33, 21, 69, 59,  3, 38, -1, -1, -1, 35, -1, 62, 36, 26, -1, -1,  1, -1, -1, -1, -1,  0},
};

static const int8_t k_h_1944_56[4][24] = {
    { 13, 48, 80, 66,  4, 74,  7, 30, 76, 52, 37, 60, -1, 49, 73, 31, 74, 73, 23, -1,  1,  0, -1, -1},
    { 69, 63, 74, 56, 64, 77, 57, 65,  6, 16, 51, -1, 64, -1, 68,  9, 48, 62, 54, 27, -1,  0,  0, -1},
    { 51, 15,  0, 80, 24, 25, 42, 54, 44, 71, 71,  9, 67, 35, -1, 58, -1, 29, -1, 53,  0, -1,  0,  0},
    { 16, 29, 36, 41, 44, 56, 59, 37, 50, 24, -1, 65,  4, 65, 52, -1,  4, -1, 73, 52,  1, -1, -1,  0},
};

typedef struct {
    int8_t  z;
    int8_t  mb;
    int8_t  kb;
    int8_t  p0_mid_row;
    int8_t  p0_shift;
    uint8_t row_deg[LDPC_MAX_MB];
    uint8_t row_edge_off[LDPC_MAX_MB];
    uint8_t row_col[LDPC_MAX_MB][LDPC_MAX_DEG];
    uint8_t row_sh[LDPC_MAX_MB][LDPC_MAX_DEG];
    uint8_t total_edges;
} ldpc_mat_t;

static ldpc_mat_t s_mats[3][4];
static pthread_once_t s_ldpc_once = PTHREAD_ONCE_INIT;

static void init_one_mat(ldpc_mat_t *out, int z, int mb, const int8_t (*h)[24])
{
    memset(out, 0, sizeof(*out));
    out->z = (int8_t)z;
    out->mb = (int8_t)mb;
    out->kb = (int8_t)(LDPC_NB - mb);
    out->p0_mid_row = (int8_t)(mb / 2);
    out->p0_shift = h[0][out->kb];
    uint8_t eoff = 0u;
    for (int m = 0; m < mb; m++) {
        out->row_edge_off[m] = eoff;
        uint8_t deg = 0u;
        for (int c = 0; c < LDPC_NB; c++) {
            if (h[m][c] >= 0) {
                out->row_col[m][deg] = (uint8_t)c;
                out->row_sh[m][deg] = (uint8_t)h[m][c];
                deg++;
            }
        }
        out->row_deg[m] = deg;
        eoff = (uint8_t)(eoff + deg);
    }
    out->total_edges = eoff;
}

static void ldpc_init_tables(void)
{
    init_one_mat(&s_mats[0][0], 27, 12, k_h_648_12);
    init_one_mat(&s_mats[0][1], 27,  8, k_h_648_23);
    init_one_mat(&s_mats[0][2], 27,  6, k_h_648_34);
    init_one_mat(&s_mats[0][3], 27,  4, k_h_648_56);
    init_one_mat(&s_mats[1][0], 54, 12, k_h_1296_12);
    init_one_mat(&s_mats[1][1], 54,  8, k_h_1296_23);
    init_one_mat(&s_mats[1][2], 54,  6, k_h_1296_34);
    init_one_mat(&s_mats[1][3], 54,  4, k_h_1296_56);
    init_one_mat(&s_mats[2][0], 81, 12, k_h_1944_12);
    init_one_mat(&s_mats[2][1], 81,  8, k_h_1944_23);
    init_one_mat(&s_mats[2][2], 81,  6, k_h_1944_34);
    init_one_mat(&s_mats[2][3], 81,  4, k_h_1944_56);
}

static const ldpc_mat_t *get_mat(int z, int rate_idx)
{
    pthread_once(&s_ldpc_once, ldpc_init_tables);
    int zi = (z == 27) ? 0 : (z == 54) ? 1 : (z == 81) ? 2 : -1;
    if (zi < 0 || rate_idx < 0 || rate_idx > 3) return NULL;
    return &s_mats[zi][rate_idx];
}

static inline int8_t clamp7(int8_t v)
{
    if (v > 7) return 7;
    if (v < -7) return -7;
    return v;
}

static inline int8_t sat8_sym(int v)
{
    if (v > 127) return 127;
    if (v < -127) return -127;
    return (int8_t)v;
}

int ofdm_ldpc_check_syndrome(int z, int rate_idx, const uint8_t *cw_bits)
{
    const ldpc_mat_t *mt = get_mat(z, rate_idx);
    if (!mt || !cw_bits) return -1;
    int fails = 0;
    for (int m = 0; m < mt->mb; m++) {
        const int deg = (int)mt->row_deg[m];
        for (int r = 0; r < z; r++) {
            uint8_t p = 0u;
            for (int e = 0; e < deg; e++) {
                int c = (int)mt->row_col[m][e];
                int idx = r + (int)mt->row_sh[m][e];
                if (idx >= z) idx -= z;
                p ^= (uint8_t)(cw_bits[c * z + idx] & 1u);
            }
            if (p) fails++;
        }
    }
    return fails;
}

int ofdm_ldpc_encode_cw(int z, int rate_idx, const uint8_t *info_bits, uint8_t *out_cw_bits)
{
    const ldpc_mat_t *mt = get_mat(z, rate_idx);
    if (!mt || !info_bits || !out_cw_bits) return -1;
    const int kb = (int)mt->kb;
    const int mb = (int)mt->mb;
    const int k_bits = kb * z;
    const int mid = (int)mt->p0_mid_row;
    const int s0 = (int)mt->p0_shift;

    for (int i = 0; i < k_bits; i++) out_cw_bits[i] = (uint8_t)(info_bits[i] & 1u);

    uint8_t lam[LDPC_MAX_MB][LDPC_MAX_Z];
    uint8_t p0[LDPC_MAX_Z];
    memset(p0, 0, (size_t)z);

    for (int m = 0; m < mb; m++) {
        const int deg = (int)mt->row_deg[m];
        for (int r = 0; r < z; r++) {
            uint8_t v = 0u;
            for (int e = 0; e < deg; e++) {
                int c = (int)mt->row_col[m][e];
                if (c >= kb) break;
                int idx = r + (int)mt->row_sh[m][e];
                if (idx >= z) idx -= z;
                v ^= (uint8_t)(info_bits[c * z + idx] & 1u);
            }
            lam[m][r] = v;
            p0[r] ^= v;
        }
    }

    /* Parity block 0 */
    uint8_t *p_cur = out_cw_bits + kb * z;
    memcpy(p_cur, p0, (size_t)z);

    /* Parity block 1: lambda[0] ^ roll(p0, -s0) */
    uint8_t *p_next = p_cur + z;
    for (int r = 0; r < z; r++) {
        int idx = r + s0;
        if (idx >= z) idx -= z;
        p_next[r] = (uint8_t)(lam[0][r] ^ p0[idx]);
    }

    /* Parity blocks 2 .. mb-1 */
    for (int m = 1; m < mb - 1; m++) {
        uint8_t *p_prev = out_cw_bits + (kb + m) * z;
        uint8_t *p_dst  = p_prev + z;
        for (int r = 0; r < z; r++) {
            uint8_t v = (uint8_t)(lam[m][r] ^ p_prev[r]);
            if (m == mid) v ^= p0[r];
            p_dst[r] = v;
        }
    }

    return (ofdm_ldpc_check_syndrome(z, rate_idx, out_cw_bits) == 0) ? 0 : -1;
}

static int init_cw_llr(const ldpc_mat_t *mt, int n_shrt, int n_punc, int n_rep,
                       const int8_t *rx_llrs, size_t n_rx_llrs,
                       int8_t L[LDPC_NB][LDPC_L_STRIDE],
                       uint8_t shrt_mask[LDPC_NB][LDPC_L_STRIDE])
{
    const int z = (int)mt->z;
    const int k_cw = (int)mt->kb * z;
    const int m_cw = (int)mt->mb * z;
    const int n_cw = LDPC_NB * z;
    if (n_shrt < 0 || n_shrt >= k_cw || n_punc < 0 || n_punc > m_cw || n_rep < 0) return -1;
    const int k_tx = k_cw - n_shrt;
    const int m_tx = m_cw - n_punc;
    const int l_tx = k_tx + m_cw; /* when n_rep > 0, n_punc == 0 so l_tx == k_tx + m_tx */
    if (n_rx_llrs < (size_t)(k_tx + m_tx + n_rep)) return -1;

    memset(L, 0, LDPC_NB * LDPC_L_STRIDE);
    if (n_shrt > 0) memset(shrt_mask, 0, LDPC_NB * LDPC_L_STRIDE);

    int pos = 0;
    for (int i = 0; i < k_tx; i++, pos++) {
        L[i / z][i % z] = sat8_sym(-(int)clamp7(rx_llrs[pos]) * LDPC_SCALE);
    }
    for (int i = k_tx; i < k_cw; i++) {
        int col = i / z;
        int r = i % z;
        L[col][r] = 127;
        if (n_shrt > 0) shrt_mask[col][r] = 0xFFu;
    }
    for (int i = k_cw; i < k_cw + m_tx; i++, pos++) {
        L[i / z][i % z] = sat8_sym(-(int)clamp7(rx_llrs[pos]) * LDPC_SCALE);
    }
    /* Punctured parity bits [k_cw + m_tx .. n_cw - 1] remain 0 (erasure). */

    /* Chase-combine repeated coded bits over the non-shortened codeword positions. */
    if (n_rep > 0 && l_tx > 0) {
        for (int rep = 0; rep < n_rep; rep++, pos++) {
            int p = rep % l_tx;
            int cw_idx = (p < k_tx) ? p : (k_cw + (p - k_tx));
            int col = cw_idx / z;
            int r = cw_idx % z;
            int add = -(int)clamp7(rx_llrs[pos]) * LDPC_SCALE;
            L[col][r] = sat8_sym((int)L[col][r] + add);
        }
    }

    (void)n_cw;
    /* Mirror [0..Z-1] into [Z..2*Z-1] for wrap-free cyclic reads. */
    for (int c = 0; c < LDPC_NB; c++) {
        memcpy(L[c] + z, L[c], (size_t)z);
        if (n_shrt > 0) memcpy(shrt_mask[c] + z, shrt_mask[c], (size_t)z);
    }
    return 0;
}

static int syndrome_ok_scalar(const ldpc_mat_t *mt, const int8_t L[LDPC_NB][LDPC_L_STRIDE])
{
    const int z = (int)mt->z;
    for (int m = 0; m < mt->mb; m++) {
        const int deg = (int)mt->row_deg[m];
        for (int r = 0; r < z; r++) {
            uint8_t p = 0u;
            for (int e = 0; e < deg; e++) {
                p ^= (uint8_t)(L[mt->row_col[m][e]][r + mt->row_sh[m][e]] < 0);
            }
            if (p) return 0;
        }
    }
    return 1;
}

int ofdm_ldpc_decode_cw_scalar(int z, int rate_idx,
                               int n_shrt, int n_punc, int n_rep,
                               const int8_t *rx_llrs, size_t n_rx_llrs,
                               int max_iters,
                               uint8_t *out_info_bits, int *out_iters)
{
    const ldpc_mat_t *mt = get_mat(z, rate_idx);
    if (!mt || !rx_llrs || !out_info_bits || max_iters < 0) return -1;

    int8_t  L[LDPC_NB][LDPC_L_STRIDE];
    uint8_t shrt_mask[LDPC_NB][LDPC_L_STRIDE];
    int8_t  R[LDPC_MAX_EDGES][LDPC_Z_PAD];
    memset(R, 0, sizeof(R));

    if (init_cw_llr(mt, n_shrt, n_punc, n_rep, rx_llrs, n_rx_llrs, L, shrt_mask) != 0) {
        return -1;
    }

    const int k_tx = (int)mt->kb * z - n_shrt;
    int converged = 0;
    int it_done = 0;

    if (syndrome_ok_scalar(mt, L)) {
        converged = 1;
        it_done = 0;
    } else {
        for (int it = 1; it <= max_iters; it++) {
            for (int m = 0; m < mt->mb; m++) {
                const int deg = (int)mt->row_deg[m];
                const int eoff = (int)mt->row_edge_off[m];
                int8_t q[LDPC_MAX_DEG][LDPC_Z_PAD];
                int8_t l_tmp[LDPC_MAX_DEG][LDPC_Z_PAD];
                for (int r = 0; r < z; r++) {
                    int tot_sgn = 0;
                    int min1 = 127;
                    int min2 = 127;
                    int min1_idx = 0;
                    for (int e = 0; e < deg; e++) {
                        const int c = (int)mt->row_col[m][e];
                        const int off = r + (int)mt->row_sh[m][e];
                        int8_t qv;
                        if (n_shrt > 0 && shrt_mask[c][off]) {
                            qv = 127;
                        } else {
                            qv = sat8_sym((int)L[c][off] - (int)R[eoff + e][r]);
                        }
                        q[e][r] = qv;
                        int s = (qv < 0);
                        int a = s ? -(int)qv : (int)qv;
                        tot_sgn ^= s;
                        if (a < min1) {
                            min2 = min1;
                            min1 = a;
                            min1_idx = e;
                        } else if (a < min2) {
                            min2 = a;
                        }
                    }
                    const int smin1 = min1 - (min1 >> 2);
                    const int smin2 = min2 - (min2 >> 2);
                    for (int e = 0; e < deg; e++) {
                        const int c = (int)mt->row_col[m][e];
                        const int off = r + (int)mt->row_sh[m][e];
                        const int mag = (e == min1_idx) ? smin2 : smin1;
                        const int s = tot_sgn ^ (q[e][r] < 0);
                        const int8_t rn = (int8_t)(s ? -mag : mag);
                        R[eoff + e][r] = rn;
                        if (n_shrt > 0 && shrt_mask[c][off]) {
                            l_tmp[e][r] = 127;
                        } else {
                            l_tmp[e][r] = sat8_sym((int)q[e][r] + (int)rn);
                        }
                    }
                }
                for (int e = 0; e < deg; e++) {
                    const int c = (int)mt->row_col[m][e];
                    const int sh = (int)mt->row_sh[m][e];
                    const int tail = z - sh;
                    memcpy(L[c] + sh, l_tmp[e], (size_t)tail);
                    if (sh > 0) memcpy(L[c], l_tmp[e] + tail, (size_t)sh);
                    memcpy(L[c] + z, L[c], (size_t)z);
                }
            }
            it_done = it;
            if (syndrome_ok_scalar(mt, L)) {
                converged = 1;
                break;
            }
        }
    }

    for (int i = 0; i < k_tx; i++) {
        out_info_bits[i] = (uint8_t)(L[i / z][i % z] < 0);
    }
    if (out_iters) *out_iters = it_done;
    return converged ? 0 : 1;
}

#if OFDMLDPC_USE_NEON
static inline int8x16_t neon_load_rot16_s8(const int8_t *base, int off)
{
    const int aligned = off & ~15;
    const int rem = off & 15;
    const int8x16_t a = vld1q_s8(base + aligned);
    if (rem == 0) return a;
    const int8x16_t b = vld1q_s8(base + aligned + 16);
    switch (rem) {
    case  1: return vextq_s8(a, b,  1);
    case  2: return vextq_s8(a, b,  2);
    case  3: return vextq_s8(a, b,  3);
    case  4: return vextq_s8(a, b,  4);
    case  5: return vextq_s8(a, b,  5);
    case  6: return vextq_s8(a, b,  6);
    case  7: return vextq_s8(a, b,  7);
    case  8: return vextq_s8(a, b,  8);
    case  9: return vextq_s8(a, b,  9);
    case 10: return vextq_s8(a, b, 10);
    case 11: return vextq_s8(a, b, 11);
    case 12: return vextq_s8(a, b, 12);
    case 13: return vextq_s8(a, b, 13);
    case 14: return vextq_s8(a, b, 14);
    default: return vextq_s8(a, b, 15);
    }
}

static inline uint8x16_t neon_load_rot16_u8(const uint8_t *base, int off)
{
    return vreinterpretq_u8_s8(neon_load_rot16_s8((const int8_t *)base, off));
}

static int syndrome_ok_neon(const ldpc_mat_t *mt, const int8_t L[LDPC_NB][LDPC_L_STRIDE])
{
    static const uint8_t k_tail_mask[16][16] = {
        {0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff},
        {0xff,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00},
        {0xff,0xff,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00},
        {0xff,0xff,0xff,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00},
        {0xff,0xff,0xff,0xff,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00},
        {0xff,0xff,0xff,0xff,0xff,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00},
        {0xff,0xff,0xff,0xff,0xff,0xff,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00},
        {0xff,0xff,0xff,0xff,0xff,0xff,0xff,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00},
        {0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00},
        {0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0x00,0x00,0x00,0x00,0x00,0x00,0x00},
        {0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0x00,0x00,0x00,0x00,0x00,0x00},
        {0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0x00,0x00,0x00,0x00,0x00},
        {0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0x00,0x00,0x00,0x00},
        {0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0x00,0x00,0x00},
        {0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0x00,0x00},
        {0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0xff,0x00},
    };
    const int z = (int)mt->z;
    const uint8x16_t tail_m = vld1q_u8(k_tail_mask[z & 15]);
    uint8x16_t any_err = vdupq_n_u8(0);
    for (int m = 0; m < mt->mb; m++) {
        const int deg = (int)mt->row_deg[m];
        for (int r = 0; r < z; r += 16) {
            uint8x16_t syn = vdupq_n_u8(0);
            for (int e = 0; e < deg; e++) {
                int8x16_t lv = neon_load_rot16_s8(L[mt->row_col[m][e]], r + (int)mt->row_sh[m][e]);
                syn = veorq_u8(syn, vcltzq_s8(lv));
            }
            if (r + 16 > z) syn = vandq_u8(syn, tail_m);
            any_err = vorrq_u8(any_err, syn);
        }
    }
    return vmaxvq_u8(any_err) == 0u;
}
#endif

int ofdm_ldpc_decode_cw(int z, int rate_idx,
                        int n_shrt, int n_punc, int n_rep,
                        const int8_t *rx_llrs, size_t n_rx_llrs,
                        int max_iters,
                        uint8_t *out_info_bits, int *out_iters)
{
#if OFDMLDPC_USE_NEON
    const ldpc_mat_t *mt = get_mat(z, rate_idx);
    if (!mt || !rx_llrs || !out_info_bits || max_iters < 0) return -1;

    int8_t  L[LDPC_NB][LDPC_L_STRIDE]         __attribute__((aligned(16)));
    uint8_t shrt_mask[LDPC_NB][LDPC_L_STRIDE] __attribute__((aligned(16)));
    int8_t  R[LDPC_MAX_EDGES][LDPC_Z_PAD]     __attribute__((aligned(16)));
    memset(R, 0, sizeof(R));

    if (init_cw_llr(mt, n_shrt, n_punc, n_rep, rx_llrs, n_rx_llrs, L, shrt_mask) != 0) {
        return -1;
    }

    const int k_tx = (int)mt->kb * z - n_shrt;
    const int8x16_t v127    = vdupq_n_s8(127);
    const int8x16_t vneg127 = vdupq_n_s8(-127);
    int converged = 0;
    int it_done = 0;

    if (syndrome_ok_neon(mt, L)) {
        converged = 1;
        it_done = 0;
    } else {
        for (int it = 1; it <= max_iters; it++) {
            for (int m = 0; m < mt->mb; m++) {
                const int deg = (int)mt->row_deg[m];
                const int eoff = (int)mt->row_edge_off[m];
                int8_t l_rot_tmp[LDPC_MAX_DEG][LDPC_Z_PAD] __attribute__((aligned(16)));
                for (int r = 0; r < z; r += 16) {
                    int8x16_t  qv_arr[LDPC_MAX_DEG];
                    uint8x16_t sgn_arr[LDPC_MAX_DEG];
                    uint8x16_t sm_arr[LDPC_MAX_DEG];
                    uint8x16_t tot_sign = vdupq_n_u8(0);
                    int8x16_t  min1 = v127;
                    int8x16_t  min2 = v127;
                    uint8x16_t min1_idx = vdupq_n_u8(0);

                    for (int e = 0; e < deg; e++) {
                        const int c = (int)mt->row_col[m][e];
                        const int off = r + (int)mt->row_sh[m][e];
                        int8x16_t lv = neon_load_rot16_s8(L[c], off);
                        int8x16_t rv = vld1q_s8(&R[eoff + e][r]);
                        int8x16_t qv = vmaxq_s8(vqsubq_s8(lv, rv), vneg127);
                        if (n_shrt > 0) {
                            uint8x16_t sm = neon_load_rot16_u8(shrt_mask[c], off);
                            sm_arr[e] = sm;
                            qv = vbslq_s8(sm, v127, qv);
                        }
                        qv_arr[e] = qv;
                        uint8x16_t sgn = vcltzq_s8(qv);
                        int8x16_t  mag = vabsq_s8(qv);
                        sgn_arr[e] = sgn;
                        tot_sign = veorq_u8(tot_sign, sgn);

                        uint8x16_t lt1 = vcltq_s8(mag, min1);
                        min2 = vbslq_s8(lt1, min1, vminq_s8(min2, mag));
                        min1_idx = vbslq_u8(lt1, vdupq_n_u8((uint8_t)e), min1_idx);
                        min1 = vminq_s8(min1, mag);
                    }

                    /* alpha = 0.75: m - (m >> 2), exact match with scalar C11 */
                    const int8x16_t smin1 = vsubq_s8(min1, vshrq_n_s8(min1, 2));
                    const int8x16_t smin2 = vsubq_s8(min2, vshrq_n_s8(min2, 2));

                    for (int e = 0; e < deg; e++) {
                        uint8x16_t is_m1 = vceqq_u8(min1_idx, vdupq_n_u8((uint8_t)e));
                        int8x16_t  emag  = vbslq_s8(is_m1, smin2, smin1);
                        int8x16_t  esgn  = vreinterpretq_s8_u8(veorq_u8(tot_sign, sgn_arr[e]));
                        int8x16_t  rn    = vsubq_s8(veorq_s8(emag, esgn), esgn);
                        vst1q_s8(&R[eoff + e][r], rn);
                        int8x16_t lnew = vmaxq_s8(vqaddq_s8(qv_arr[e], rn), vneg127);
                        if (n_shrt > 0) lnew = vbslq_s8(sm_arr[e], v127, lnew);
                        vst1q_s8(&l_rot_tmp[e][r], lnew);
                    }
                }
                for (int e = 0; e < deg; e++) {
                    const int c = (int)mt->row_col[m][e];
                    const int sh = (int)mt->row_sh[m][e];
                    const int tail = z - sh;
                    memcpy(L[c] + sh, l_rot_tmp[e], (size_t)tail);
                    if (sh > 0) memcpy(L[c], l_rot_tmp[e] + tail, (size_t)sh);
                    memcpy(L[c] + z, L[c], (size_t)z);
                }
            }
            it_done = it;
            if (syndrome_ok_neon(mt, L)) {
                converged = 1;
                break;
            }
        }
    }

    for (int i = 0; i < k_tx; i++) {
        out_info_bits[i] = (uint8_t)(L[i / z][i % z] < 0);
    }
    if (out_iters) *out_iters = it_done;
    return converged ? 0 : 1;
#else
    return ofdm_ldpc_decode_cw_scalar(z, rate_idx, n_shrt, n_punc, n_rep,
                                      rx_llrs, n_rx_llrs, max_iters,
                                      out_info_bits, out_iters);
#endif
}

int ofdm_ldpc_decode_packet(const int8_t *coded_llrs, size_t n_coded_llrs,
                            uint8_t mcs, uint16_t ht_len, int max_iters,
                            uint8_t *out_info_bits,
                            int *out_total_iters, int *out_cw_failed)
{
    if (!coded_llrs || !out_info_bits) return -1;
    falcon_ldpc_params_t p;
    if (falcon_ldpc_mcs_params(mcs, ht_len, &p) != 0) return -1;
    if (n_coded_llrs < (size_t)p.n_avbits) return -1;

    int total_iters = 0;
    int cw_failed = 0;
    size_t in_off = 0u;
    size_t out_off = 0u;

    for (uint32_t i = 0u; i < p.n_cw; i++) {
        const uint32_t shrt_i = falcon_ldpc_cw_shrt(&p, i);
        const uint32_t punc_i = falcon_ldpc_cw_punc(&p, i);
        const uint32_t rep_i  = falcon_ldpc_cw_rep(&p, i);
        const uint32_t k_tx   = p.k_cw - shrt_i;
        const uint32_t m_tx   = p.m_cw - punc_i;
        const size_t   n_rx   = (size_t)(k_tx + m_tx + rep_i);
        if (in_off + n_rx > n_coded_llrs || out_off + (size_t)k_tx > (size_t)p.n_pld) {
            return -1;
        }
        int it_i = 0;
        int rc = ofdm_ldpc_decode_cw((int)p.z, (int)p.rate_idx,
                                     (int)shrt_i, (int)punc_i, (int)rep_i,
                                     coded_llrs + in_off, n_rx,
                                     max_iters, out_info_bits + out_off, &it_i);
        if (rc < 0) return -1;
        if (rc != 0) cw_failed++;
        total_iters += it_i;
        in_off += n_rx;
        out_off += (size_t)k_tx;
    }

    if (out_total_iters) *out_total_iters = total_iters;
    if (out_cw_failed) *out_cw_failed = cw_failed;
    return (cw_failed == 0) ? 0 : 1;
}
