/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * sparrow2_s2_loader.h — RAM-only RX-only Sparrow2 bare-metal + DSP Stage 1 loader.
 *
 * Enforces:
 *   - All 10 Goggles 3 (zv902 01.00.1600) firmware word guards BEFORE any custom RAM write
 *   - Clean zv300 (Goggles N3 01.00.0900) board guard table seam
 *   - Startup DSP self-test: USB PING + "S2RP" magic + OP_NOOP ("S2OK") + OP_FFT64 golden vector
 *   - Automatic fallback to unmodified mods/analog/assets/radio_hook.bin on ANY boot/self-test failure
 *   - Clean switch-without-restart stop (FALCON_STOP + AMT_LITE STOP + DSP_HALT + USB release)
 */
#ifndef FALCON_SPARROW2_S2_LOADER_H
#define FALCON_SPARROW2_S2_LOADER_H

#include <signal.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    S2_BOARD_G3 = 0, /* zv902 01.00.1600 */
    S2_BOARD_N3 = 1, /* zv300 01.00.0900 (table seam ready) */
} s2_board_t;

typedef enum {
    S2_ENGINE_AUTO    = 0, /* Try S2A -> S1 (no reboot) -> legacy radio_hook.bin */
    S2_ENGINE_DSP     = 1, /* Require bare-metal Stage 1 DSP (fail on error, no fallback) */
    S2_ENGINE_LEGACY  = 2, /* Use unmodified mods/analog/assets/radio_hook.bin directly */
    S2_ENGINE_DSP_S2A = 3, /* Require Stage 2A 4-ant MRC soft-LLR DSP (fail on error) */
} s2_engine_mode_t;

typedef enum {
    S2_SIDES_FOLDOUT  = 0,
    S2_SIDES_FOREHEAD = 3, /* left+right headband bits (0x01 | 0x02) */
} s2_ant_sides_t;

typedef enum {
    S2_LOADED_NONE    = 0,
    S2_LOADED_DSP     = 1,
    S2_LOADED_LEGACY  = 2,
    S2_LOADED_DSP_S2A = 3,
} s2_loaded_kind_t;

typedef int (*s2_read_word_cb)(uint32_t addr, uint32_t *out_val, void *ctx);

/* Host-testable RPC vtable for startup self-test & fallback orchestration */
typedef struct {
    int (*ping)(void *ctx, uint32_t *out_cpuid);
    int (*read_dsp_magic)(void *ctx, uint32_t *out_magic);
    int (*dsp_noop)(void *ctx, uint32_t *out_status);
    int (*dsp_fft64_golden)(void *ctx, const int16_t in_iq[128], int16_t out_iq[128], uint32_t *out_status);
} s2_selftest_ops_t;

/* Host-testable load-with-fallback vtable */
typedef struct {
    int (*try_boot_dsp)(void *ctx, char *err, size_t errlen);
    int (*run_selftest)(void *ctx, char *err, size_t errlen);
    int (*run_selftest_s2a)(void *ctx, char *err, size_t errlen); /* optional: NULL = Stage 1 only */
    void (*halt_and_reset_dsp)(void *ctx);
    int (*try_boot_legacy)(void *ctx, char *err, size_t errlen);
} s2_fallback_ops_t;

/* Parse sdr_engine / ant_sides config strings safely (default AUTO / FOLDOUT). */
s2_engine_mode_t s2_parse_engine_mode(const char *s);
const char      *s2_engine_mode_name(s2_engine_mode_t m);
s2_ant_sides_t   s2_parse_ant_sides(const char *s);
const char      *s2_ant_sides_name(s2_ant_sides_t s);

/* Verify all 4 Stage 1 assets (ap_falcon.bin, l1c_falcon.bin, dsp_boot.bin, dsp_falcon_s1.bin)
 * are readable in dir. Returns 0 if all exist and are readable, else -1 with missing list. */
int s2_check_assets_dir(const char *dir, char *missing_out, size_t missing_cap);

/* Resolve Stage 1 assets directory in priority order:
 *   1. $FALCON_ASSETS_DIR (if set and non-empty)
 *   2. <exe_dir>/../assets (works for --preview versioned dirs and installed dirs)
 *   3. <exe_dir>/assets
 *   4. $TG_MOD_DIR/assets (if set and non-empty)
 *   5. /vendor/tinkerglass/current/mods/falcon/assets
 * Returns 0 on success with the verified directory in out; else -1 with err populated. */
int s2_resolve_assets_dir(const char *exe_path, char *out, size_t cap,
                          char *err, size_t errlen);

/* Verify firmware guard words BEFORE any custom Sparrow2 RAM write.
 * G3 verifies all 10 01.00.1600 words from g_iqcap_fw_guards.
 * N3 checks the zv300 01.00.0900 start_slot seam (0x890 == 0x28781). */
int s2_loader_verify_fw_words(s2_board_t board, s2_read_word_cb read_cb, void *ctx,
                              char *err, size_t errlen);

/* Verify USB PING + "S2RP" DSP magic + OP_NOOP ("S2OK") + OP_FFT64 golden impulse check. */
int s2_loader_selftest(const s2_selftest_ops_t *ops, void *ctx, char *err, size_t errlen);

/* Execute engine selection + self-test + automatic fallback policy.
 * Returns S2_LOADED_DSP or S2_LOADED_LEGACY on success; S2_LOADED_NONE on hard failure. */
s2_loaded_kind_t s2_loader_open_with_fallback(s2_engine_mode_t mode,
                                              const s2_fallback_ops_t *ops,
                                              void *ctx,
                                              int *out_fell_back,
                                              char *status_out, size_t status_cap);

#ifdef __ANDROID__
typedef struct {
    int      usb_fd;
    int      ep_in;
    int      ep_out;
    uint32_t ant_sides;
    uint32_t rate_mode;
    int      streaming;
} s2_live_ctx_t;

/* Live Android RAM-only loader split into boot + selftest/start so s2_loader_open_with_fallback()
 * can orchestrate halt/reset and automatic fallback cleanly. */
int  s2_live_boot_dsp(s2_live_ctx_t *c, const char *assets_dir,
                      const volatile sig_atomic_t *stop,
                      char *err, size_t errlen);
int  s2_live_selftest_and_start(s2_live_ctx_t *c,
                                int freq_mhz, int bw_mhz, int gain_db,
                                s2_ant_sides_t sides,
                                char *err, size_t errlen);
/* On-silicon Stage 2A smoke test (< 3 ms): runs OP 33 -> OP 34 -> OP 35 via OP_EXEC_BATCH
 * on a golden 4-antenna synthetic QPSK symbol, verifies exact pack4 LLRs, logs DWT cycles. */
int  s2_live_selftest_s2a(s2_live_ctx_t *c, char *err, size_t errlen);
/* Convenience wrapper calling s2_live_boot_dsp + s2_live_selftest_and_start. */
int  s2_live_open_dsp(s2_live_ctx_t *c, const char *assets_dir,
                      int freq_mhz, int bw_mhz, int gain_db,
                      s2_ant_sides_t sides, const volatile sig_atomic_t *stop,
                      char *err, size_t errlen);
int  s2_live_start_stream(s2_live_ctx_t *c, uint32_t ant_mask, uint32_t bw_mhz,
                          uint32_t gain_idx, uint32_t fmt);
int  s2_live_set_gain(s2_live_ctx_t *c, uint32_t ant_mask, int gain_db);
int  s2_live_set_sides(s2_live_ctx_t *c, s2_ant_sides_t sides);
void s2_live_stop_and_close(s2_live_ctx_t *c);
#endif

#ifdef __cplusplus
}
#endif
#endif /* FALCON_SPARROW2_S2_LOADER_H */
