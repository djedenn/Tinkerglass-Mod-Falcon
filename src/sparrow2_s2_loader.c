/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * sparrow2_s2_loader.c — RAM-only RX-only Sparrow2 loader + startup self-test + auto-fallback.
 *
 * Adapted from OpenOFDM/openofdm/view/load.c and view/s2_radio.c (AGPL-3.0-or-later).
 * Strictly receive-only. Zero /system or /vendor writes. Zero proprietary firmware blobs.
 */
#include "sparrow2_s2_loader.h"
#include "falcon_dsp_proto.h"
#include "falcon_stage2a_phy.h"
#include "iq_cap_safety.h"

#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

extern void vlog(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

#define S2_DEFAULT_ASSETS_DIR "/vendor/tinkerglass/current/mods/falcon/assets"

static const char *const k_s2_asset_files[4] = {
    "ap_falcon.bin",
    "l1c_falcon.bin",
    "dsp_boot.bin",
    "dsp_falcon_s1.bin",
};

static int s2_join_path(char *out, size_t cap, const char *dir, const char *tail)
{
    if (!out || cap == 0 || !dir || !*dir || !tail || !*tail) return -1;
    size_t dlen = strlen(dir);
    while (dlen > 1u && dir[dlen - 1u] == '/') dlen--;
    int n = snprintf(out, cap, "%.*s/%s", (int)dlen, dir, tail);
    return (n > 0 && (size_t)n < cap) ? 0 : -1;
}

int s2_check_assets_dir(const char *dir, char *missing_out, size_t missing_cap)
{
    if (missing_out && missing_cap) missing_out[0] = '\0';
    if (!dir || !*dir) {
        if (missing_out && missing_cap) snprintf(missing_out, missing_cap, "empty assets dir");
        return -1;
    }
    int miss = 0;
    size_t pos = 0u;
    for (size_t i = 0; i < sizeof(k_s2_asset_files) / sizeof(k_s2_asset_files[0]); i++) {
        char path[768];
        if (s2_join_path(path, sizeof(path), dir, k_s2_asset_files[i]) != 0) {
            miss++;
            if (missing_out && missing_cap && pos + 1u < missing_cap) {
                int w = snprintf(missing_out + pos, missing_cap - pos, "%s%s (path too long)",
                                 pos > 0u ? ", " : "", k_s2_asset_files[i]);
                if (w > 0) pos += ((size_t)w < missing_cap - pos) ? (size_t)w : (missing_cap - pos - 1u);
            }
            continue;
        }
        errno = 0;
        if (access(path, R_OK) != 0) {
            int e = errno ? errno : ENOENT;
            miss++;
            if (missing_out && missing_cap && pos + 1u < missing_cap) {
                int w = snprintf(missing_out + pos, missing_cap - pos, "%s%s (%s)",
                                 pos > 0u ? ", " : "", k_s2_asset_files[i], strerror(e));
                if (w > 0) pos += ((size_t)w < missing_cap - pos) ? (size_t)w : (missing_cap - pos - 1u);
            }
        }
    }
    return (miss == 0) ? 0 : -1;
}

int s2_resolve_assets_dir(const char *exe_path, char *out, size_t cap,
                          char *err, size_t errlen)
{
    if (!out || cap == 0) return -1;
    out[0] = '\0';
    if (err && errlen) err[0] = '\0';

    char cands[5][512];
    int nc = 0;

    /* 1. Explicit override */
    const char *env_assets = getenv("FALCON_ASSETS_DIR");
    if (env_assets && *env_assets && nc < 5) {
        snprintf(cands[nc++], sizeof(cands[0]), "%s", env_assets);
    }

    /* 2 & 3. Derived from executable path (works for --preview versioned dirs!) */
    if (exe_path && *exe_path) {
        char exe_dir[512];
        snprintf(exe_dir, sizeof(exe_dir), "%s", exe_path);
        char *sl = strrchr(exe_dir, '/');
        if (sl) {
            if (sl == exe_dir) exe_dir[1] = '\0';
            else *sl = '\0';

            /* 2. <exe_dir>/../assets (canonical: .../mods/falcon/bin -> .../mods/falcon/assets) */
            char parent[512];
            snprintf(parent, sizeof(parent), "%s", exe_dir);
            char *psl = strrchr(parent, '/');
            if (psl && psl != parent) {
                *psl = '\0';
                if (nc < 5 && s2_join_path(cands[nc], sizeof(cands[0]), parent, "assets") == 0) {
                    nc++;
                }
            } else if (nc < 5 && s2_join_path(cands[nc], sizeof(cands[0]), exe_dir, "../assets") == 0) {
                nc++;
            }

            /* 3. <exe_dir>/assets */
            if (nc < 5 && s2_join_path(cands[nc], sizeof(cands[0]), exe_dir, "assets") == 0) {
                nc++;
            }
        }
    }

    /* 4. $TG_MOD_DIR/assets */
    const char *env_mod = getenv("TG_MOD_DIR");
    if (env_mod && *env_mod && nc < 5 &&
        s2_join_path(cands[nc], sizeof(cands[0]), env_mod, "assets") == 0) {
        nc++;
    }

    /* 5. Installed symlink fallback */
    if (nc < 5) {
        snprintf(cands[nc++], sizeof(cands[0]), "%s", S2_DEFAULT_ASSETS_DIR);
    }

    char first_missing[256] = "";
    for (int i = 0; i < nc; i++) {
        char miss[256] = "";
        if (s2_check_assets_dir(cands[i], miss, sizeof(miss)) == 0) {
            snprintf(out, cap, "%s", cands[i]);
            return 0;
        }
        if (i == 0) snprintf(first_missing, sizeof(first_missing), "%s", miss);
    }

    snprintf(out, cap, "%s", cands[0]);
    if (err && errlen) {
        snprintf(err, errlen, "Stage 1 assets missing in %s: %s",
                 cands[0], first_missing[0] ? first_missing : "unreadable");
    }
    return -1;
}

s2_engine_mode_t s2_parse_engine_mode(const char *s)
{
    if (!s || !*s) return S2_ENGINE_AUTO;
    if (strcmp(s, "dsp_s2a") == 0) return S2_ENGINE_DSP_S2A;
    if (strcmp(s, "dsp") == 0) return S2_ENGINE_DSP;
    if (strcmp(s, "legacy") == 0) return S2_ENGINE_LEGACY;
    return S2_ENGINE_AUTO;
}

const char *s2_engine_mode_name(s2_engine_mode_t m)
{
    switch (m) {
    case S2_ENGINE_DSP_S2A: return "dsp_s2a";
    case S2_ENGINE_DSP:     return "dsp";
    case S2_ENGINE_LEGACY:  return "legacy";
    default:                return "auto";
    }
}

s2_ant_sides_t s2_parse_ant_sides(const char *s)
{
    if (s && strcmp(s, "forehead") == 0) return S2_SIDES_FOREHEAD;
    return S2_SIDES_FOLDOUT;
}

const char *s2_ant_sides_name(s2_ant_sides_t s)
{
    return (s == S2_SIDES_FOREHEAD) ? "forehead" : "foldout";
}

/* N3 (zv300 01.00.0900) guard table seam */
typedef struct {
    uint32_t addr;
    uint32_t expected;
    const char *label;
} s2_n3_guard_t;

static const s2_n3_guard_t k_n3_guards[] = {
    { 0x890u, 0x00028781u, "zv300_start_slot" },
};

int s2_loader_verify_fw_words(s2_board_t board, s2_read_word_cb read_cb, void *ctx,
                              char *err, size_t errlen)
{
    if (!read_cb) {
        if (err && errlen) snprintf(err, errlen, "missing word reader callback");
        return -1;
    }
    if (board == S2_BOARD_G3) {
        /* Enforce ALL 10 verified 01.00.1600 AP+CP firmware words */
        return iqcap_verify_fw_words(read_cb, ctx, err, errlen);
    }
    if (board == S2_BOARD_N3) {
        for (size_t i = 0; i < sizeof(k_n3_guards) / sizeof(k_n3_guards[0]); i++) {
            uint32_t val = 0u;
            if (read_cb(k_n3_guards[i].addr, &val, ctx) != 0) {
                if (err && errlen)
                    snprintf(err, errlen, "N3 guard read failed @ 0x%x (%s)",
                             k_n3_guards[i].addr, k_n3_guards[i].label);
                return -1;
            }
            if (val != k_n3_guards[i].expected) {
                if (err && errlen)
                    snprintf(err, errlen, "N3 guard mismatch @ 0x%x (%s): got 0x%08x want 0x%08x",
                             k_n3_guards[i].addr, k_n3_guards[i].label,
                             val, k_n3_guards[i].expected);
                return -1;
            }
        }
        return 0;
    }
    if (err && errlen) snprintf(err, errlen, "unknown Sparrow2 board id %d", (int)board);
    return -1;
}

int s2_loader_selftest(const s2_selftest_ops_t *ops, void *ctx, char *err, size_t errlen)
{
    if (!ops || !ops->ping || !ops->read_dsp_magic || !ops->dsp_noop || !ops->dsp_fft64_golden) {
        if (err && errlen) snprintf(err, errlen, "selftest ops incomplete");
        return -1;
    }
    uint32_t cpuid = 0u;
    if (ops->ping(ctx, &cpuid) != 0 || cpuid == 0u) {
        if (err && errlen) snprintf(err, errlen, "USB PING failed (cpuid=0x%08x)", cpuid);
        vlog("s2_loader: selftest FAIL: USB PING (cpuid=0x%08x)", cpuid);
        return -1;
    }
    vlog("s2_loader: selftest PING OK (cpuid=0x%08x)", cpuid);
    uint32_t magic = 0u;
    if (ops->read_dsp_magic(ctx, &magic) != 0 || magic != FALCON_DSP_MAGIC_READY) {
        if (err && errlen)
            snprintf(err, errlen, "DSP magic mismatch: got 0x%08x want 0x%08x (S2RP)",
                     magic, FALCON_DSP_MAGIC_READY);
        vlog("s2_loader: selftest FAIL: DSP magic 0x%08x != 0x%08x (S2RP)",
             magic, FALCON_DSP_MAGIC_READY);
        return -1;
    }
    vlog("s2_loader: selftest DSP magic OK (0x%08x \"S2RP\")", magic);
    uint32_t nstat = 0u;
    if (ops->dsp_noop(ctx, &nstat) != 0 || nstat != FALCON_DSP_STATUS_OK) {
        if (err && errlen)
            snprintf(err, errlen, "DSP OP_NOOP failed (status=0x%08x)", nstat);
        vlog("s2_loader: selftest FAIL: OP_NOOP status=0x%08x", nstat);
        return -1;
    }
    vlog("s2_loader: selftest OP_NOOP OK (status=0x%08x)", nstat);
    /* Golden vector: impulse x[0] = 8000+0j -> four-step FFT64 (scale 1/8) gives 1000+0j at all 64 bins */
    int16_t in_iq[128];
    int16_t out_iq[128];
    memset(in_iq, 0, sizeof(in_iq));
    memset(out_iq, 0, sizeof(out_iq));
    in_iq[0] = 8000;
    uint32_t fstat = 0u;
    if (ops->dsp_fft64_golden(ctx, in_iq, out_iq, &fstat) != 0 || fstat != FALCON_DSP_STATUS_OK) {
        if (err && errlen)
            snprintf(err, errlen, "DSP OP_FFT64 failed (status=0x%08x)", fstat);
        vlog("s2_loader: selftest FAIL: OP_FFT64 status=0x%08x", fstat);
        return -1;
    }
    for (int k = 0; k < 64; k++) {
        int dr = (int)out_iq[2 * k] - 1000;
        int di = (int)out_iq[2 * k + 1];
        if (dr < -8 || dr > 8 || di < -8 || di > 8) {
            if (err && errlen)
                snprintf(err, errlen, "DSP OP_FFT64 golden mismatch @ bin %d: (%d,%d) vs (1000,0)",
                         k, (int)out_iq[2 * k], (int)out_iq[2 * k + 1]);
            vlog("s2_loader: selftest FAIL: OP_FFT64 bin %d got (%d,%d) want (1000,0)",
                 k, (int)out_iq[2 * k], (int)out_iq[2 * k + 1]);
            return -1;
        }
    }
    vlog("s2_loader: selftest OP_FFT64 golden OK (64 bins within +/-8 of 1000+0j)");
    return 0;
}

s2_loaded_kind_t s2_loader_open_with_fallback(s2_engine_mode_t mode,
                                              const s2_fallback_ops_t *ops,
                                              void *ctx,
                                              int *out_fell_back,
                                              char *status_out, size_t status_cap)
{
    if (out_fell_back) *out_fell_back = 0;
    if (!ops) return S2_LOADED_NONE;

    vlog("s2_loader: open mode=%s", s2_engine_mode_name(mode));
    if (mode == S2_ENGINE_LEGACY) {
        char err[192] = "";
        vlog("s2_loader: booting legacy radio_hook.bin directly");
        if (ops->try_boot_legacy && ops->try_boot_legacy(ctx, err, sizeof(err)) == 0) {
            if (status_out && status_cap)
                snprintf(status_out, status_cap, "legacy radio_hook.bin active");
            vlog("s2_loader: legacy radio_hook.bin active");
            return S2_LOADED_LEGACY;
        }
        if (status_out && status_cap)
            snprintf(status_out, status_cap, "legacy boot failed: %s", err[0] ? err : "unknown");
        vlog("s2_loader: legacy boot failed: %s", err[0] ? err : "unknown");
        return S2_LOADED_NONE;
    }

    char dsp_err[192] = "";
    int dsp_ok = 0;
    if (ops->try_boot_dsp && ops->try_boot_dsp(ctx, dsp_err, sizeof(dsp_err)) == 0) {
        vlog("s2_loader: DSP boot OK -> running selftest + configure + start");
        if (ops->run_selftest && ops->run_selftest(ctx, dsp_err, sizeof(dsp_err)) == 0) {
            dsp_ok = 1;
        } else {
            vlog("s2_loader: DSP selftest/start FAILED: %s", dsp_err[0] ? dsp_err : "unknown");
        }
    } else {
        vlog("s2_loader: DSP boot FAILED: %s", dsp_err[0] ? dsp_err : "unknown");
    }
    if (dsp_ok) {
        if (mode == S2_ENGINE_DSP) {
            if (status_out && status_cap)
                snprintf(status_out, status_cap, "DSP Stage 1 (1209:5332) selftest OK");
            vlog("s2_loader: DSP Stage 1 (1209:5332) active");
            return S2_LOADED_DSP;
        }
        /* AUTO or DSP_S2A: run optional Stage 2A golden smoke test (OP 33 -> OP 34 -> OP 35) */
        char s2a_err[192] = "";
        int s2a_ok = 0;
        if (ops->run_selftest_s2a) {
            if (ops->run_selftest_s2a(ctx, s2a_err, sizeof(s2a_err)) == 0) {
                s2a_ok = 1;
            } else {
                vlog("s2_loader: Stage 2A selftest FAILED: %s", s2a_err[0] ? s2a_err : "unknown");
            }
        } else {
            snprintf(s2a_err, sizeof(s2a_err), "Stage 2A selftest op not wired");
        }
        if (s2a_ok) {
            if (status_out && status_cap)
                snprintf(status_out, status_cap, "DSP Stage 2A (4-ant MRC LLR) selftest OK");
            vlog("s2_loader: DSP Stage 2A (4-ant MRC LLR) active");
            return S2_LOADED_DSP_S2A;
        }
        if (mode == S2_ENGINE_AUTO) {
            /* Triple fallback layer 1->2: stay on live Stage 1 without rebooting Sparrow2! */
            if (status_out && status_cap)
                snprintf(status_out, status_cap,
                         "DSP Stage 2A failed (%s) -> stayed on DSP Stage 1",
                         s2a_err[0] ? s2a_err : "err");
            vlog("s2_loader: AUTO fallback S2A -> Stage 1 (no reboot): %s",
                 s2a_err[0] ? s2a_err : "err");
            return S2_LOADED_DSP;
        }
        /* S2_ENGINE_DSP_S2A strict mode: halt and fail */
        vlog("s2_loader: mode=dsp_s2a strict -> aborting (no fallback): %s",
             s2a_err[0] ? s2a_err : "unknown");
        if (ops->halt_and_reset_dsp) ops->halt_and_reset_dsp(ctx);
        if (status_out && status_cap)
            snprintf(status_out, status_cap, "DSP Stage 2A failed (no fallback): %s",
                     s2a_err[0] ? s2a_err : "unknown");
        return S2_LOADED_NONE;
    }

    /* Cleanly halt & reset Sparrow2 on any DSP boot or self-test failure */
    vlog("s2_loader: halting and closing DSP context after failure");
    if (ops->halt_and_reset_dsp) ops->halt_and_reset_dsp(ctx);

    if (mode == S2_ENGINE_DSP || mode == S2_ENGINE_DSP_S2A) {
        if (status_out && status_cap)
            snprintf(status_out, status_cap, "DSP failed (no fallback): %s",
                     dsp_err[0] ? dsp_err : "unknown");
        vlog("s2_loader: mode=%s strict -> aborting (no fallback): %s",
             s2_engine_mode_name(mode), dsp_err[0] ? dsp_err : "unknown");
        return S2_LOADED_NONE;
    }

    /* AUTO mode: automatically fall back to unmodified radio_hook.bin */
    vlog("s2_loader: AUTO fallback -> unmodified radio_hook.bin (reason: %s)",
         dsp_err[0] ? dsp_err : "err");
    char leg_err[192] = "";
    if (ops->try_boot_legacy && ops->try_boot_legacy(ctx, leg_err, sizeof(leg_err)) == 0) {
        if (out_fell_back) *out_fell_back = 1;
        if (status_out && status_cap)
            snprintf(status_out, status_cap, "DSP failed (%s) -> fell back to legacy radio_hook.bin",
                     dsp_err[0] ? dsp_err : "err");
        vlog("s2_loader: fallback legacy radio_hook.bin active");
        return S2_LOADED_LEGACY;
    }
    if (status_out && status_cap)
        snprintf(status_out, status_cap, "DSP failed (%s) and legacy fallback failed (%s)",
                 dsp_err[0] ? dsp_err : "err", leg_err[0] ? leg_err : "err");
    vlog("s2_loader: fallback legacy radio_hook.bin FAILED: %s", leg_err[0] ? leg_err : "err");
    return S2_LOADED_NONE;
}

#ifdef __ANDROID__
#include <dirent.h>
#include <fcntl.h>
#include <linux/usbdevice_fs.h>
#include <poll.h>
#include <stdarg.h>
#include <sys/ioctl.h>
#include <sys/system_properties.h>
#include <termios.h>
#include <time.h>
#include "../fw/s2/s2_usb_proto.h"
#include "../fw/s2/s2_l1c_amt_lite.h"

#define S2_SDRS_AGENT     "dji.sdrs_agent_service"
#define S2_SDRS_AGENT_SVC "init.svc.dji_sdrs_agent"
#define S2_PATH_RESET     "/sys/class/gpio/gpio0/value"
#define S2_PATH_POWER_1   "/sys/class/gpio/gpio96/value"
#define S2_PATH_POWER_2   "/sys/class/gpio/gpio99/value"
#define S2_PATH_CONSOLE   "/dev/ttyS1"
#define S2_PATH_FW        "/vendor/modem_firmware/sparrow2/"
#define S2_PATH_FW_SET    "/vendor/modem_firmware/sparrow2/za530_pro/"
#define S2_PATH_USB_SYSFS "/sys/bus/usb/devices"
#define S2_PATH_USB_NODES "/dev/bus/usb"

static uint64_t s2_now_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)ts.tv_nsec / 1000ULL;
}

static int s2_usb_find(int vid, int pid, char path[64])
{
    DIR *d = opendir(S2_PATH_USB_SYSFS);
    path[0] = 0;
    for (struct dirent *e; d && !path[0] && (e = readdir(d));) {
        if (e->d_name[0] == '.' || strchr(e->d_name, ':')) continue;
        long v[4];
        static const char *const F[4] = { "idVendor", "idProduct", "busnum", "devnum" };
        for (int i = 0; i < 4; i++) {
            char p[300], b[16] = "";
            snprintf(p, sizeof(p), S2_PATH_USB_SYSFS "/%s/%s", e->d_name, F[i]);
            int fd = open(p, O_RDONLY | O_CLOEXEC);
            ssize_t n = fd >= 0 ? read(fd, b, sizeof(b) - 1) : -1;
            if (fd >= 0) close(fd);
            v[i] = n > 0 ? strtol(b, NULL, i < 2 ? 16 : 10) : -1;
        }
        if (v[0] == vid && v[1] == pid) {
            snprintf(path, 64, S2_PATH_USB_NODES "/%03ld/%03ld", v[2], v[3]);
        }
    }
    if (d) closedir(d);
    return path[0] != 0;
}

static int s2_usb_wait(int vid, int pid, int ms, const volatile sig_atomic_t *stop)
{
    uint64_t end = s2_now_us() + (uint64_t)ms * 1000ULL;
    do {
        char path[64];
        if (s2_usb_find(vid, pid, path)) {
            int fd = open(path, O_RDWR | O_CLOEXEC);
            unsigned iface = 0;
            if (fd >= 0 && ioctl(fd, USBDEVFS_CLAIMINTERFACE, &iface) == 0) return fd;
            if (fd >= 0) close(fd);
        }
        usleep(50000);
    } while (s2_now_us() < end && !(stop && *stop));
    return -1;
}

static int s2_bulk(int fd, int ep, void *data, unsigned len, unsigned ms)
{
    struct usbdevfs_bulktransfer b = { .ep = (unsigned)ep, .len = len, .timeout = ms, .data = data };
    return ioctl(fd, USBDEVFS_BULK, &b);
}

static int s2_rpc(int fd, int ep_in, int ep_out, uint32_t op,
                  uint32_t a0, uint32_t a1, uint32_t a2, uint32_t a3,
                  struct s2_usb_rsp *rsp, void *extra, uint32_t extra_cap)
{
    struct s2_usb_cmd cmd = { S2_USB_PROTO_MAGIC, op, a0, a1, a2, a3 };
    if (s2_bulk(fd, ep_out, &cmd, sizeof(cmd), 2000) != (int)sizeof(cmd)) return -1;
    if (s2_bulk(fd, ep_in, rsp, sizeof(*rsp), 3000) != (int)sizeof(*rsp)) return -1;
    if (rsp->magic != S2_USB_PROTO_MAGIC || rsp->op != op) return -1;
    if (extra && rsp->extra_len > 0u) {
        uint32_t want = rsp->extra_len < extra_cap ? rsp->extra_len : extra_cap;
        uint32_t got = 0u;
        while (got < want) {
            int k = s2_bulk(fd, ep_in, (uint8_t *)extra + got, want - got, 3000);
            if (k <= 0) return -1;
            got += (uint32_t)k;
        }
    }
    return 0;
}

static int s2_mem_write(int fd, int ep_in, int ep_out, uint32_t dst, const void *buf, uint32_t len)
{
    uint32_t aligned = (len + 3u) & ~3u;
    struct s2_usb_rsp rsp;
    if (s2_rpc(fd, ep_in, ep_out, S2_USB_OP_MEM_WRITE, dst, aligned, 0u, 0u, &rsp, NULL, 0u) != 0 ||
        rsp.status != 0u) {
        return -1;
    }
    uint8_t *tmp = (uint8_t *)calloc(1, aligned);
    if (!tmp) return -1;
    memcpy(tmp, buf, len);
    int w = s2_bulk(fd, ep_out, tmp, aligned, 5000);
    free(tmp);
    if (w != (int)aligned) return -1;
    if (s2_bulk(fd, ep_in, &rsp, sizeof(rsp), 5000) != (int)sizeof(rsp) ||
        rsp.magic != S2_USB_PROTO_MAGIC || rsp.status != 0u) {
        return -1;
    }
    return 0;
}

static int s2_mem_read(int fd, int ep_in, int ep_out, uint32_t src, void *buf, uint32_t len)
{
    struct s2_usb_rsp rsp;
    if (s2_rpc(fd, ep_in, ep_out, S2_USB_OP_MEM_READ, src, len, 0u, 0u, &rsp, buf, len) != 0 ||
        rsp.status != 0u) {
        return -1;
    }
    return 0;
}

static int s2_console_open(void)
{
    int fd = open(S2_PATH_CONSOLE, O_RDWR | O_NOCTTY | O_CLOEXEC | O_NONBLOCK);
    struct termios t;
    if (fd < 0 || tcgetattr(fd, &t) < 0) { if (fd >= 0) close(fd); return -1; }
    cfmakeraw(&t);
    cfsetspeed(&t, B921600);
    t.c_cflag |= CLOCAL | CREAD;
    tcsetattr(fd, TCSANOW, &t);
    return fd;
}

static int s2_console_read(int fd, char *out, size_t max, int ms)
{
    uint64_t end = s2_now_us() + (uint64_t)ms * 1000ULL;
    size_t n = 0;
    while (s2_now_us() < end) {
        struct pollfd p = { .fd = fd, .events = POLLIN };
        if (poll(&p, 1, 20) <= 0) {
            if (n >= 2 && memcmp(out + n - 2, "] ", 2) == 0) return 1;
            continue;
        }
        ssize_t k = read(fd, out + n, max - 1 - n);
        if (k > 0) n += (size_t)k;
        if (n > max - 256) { memmove(out, out + n - 256, 256); n = 256; }
        out[n] = 0;
    }
    return 0;
}

static int s2_console_cmd(int fd, char *out, size_t max, const char *fmt, ...)
{
    char c[96];
    va_list a;
    va_start(a, fmt);
    int n = vsnprintf(c, sizeof(c) - 1, fmt, a);
    va_end(a);
    if (n < 0 || (size_t)n >= sizeof(c) - 1) return -1;
    c[n++] = '\r';
    tcflush(fd, TCIFLUSH);
    out[0] = 0;
    if (write(fd, c, (size_t)n) != n) return -1;
    return s2_console_read(fd, out, max, 600) ? 0 : -1;
}

static int s2_agent_stop(int ms)
{
    char v[PROP_VALUE_MAX];
    if (__system_property_set(S2_SDRS_AGENT, "0") != 0) return -1;
    for (int t = 0;; t += 50) {
        if (__system_property_get(S2_SDRS_AGENT_SVC, v) > 0 && strcmp(v, "stopped") == 0) return 0;
        if (t >= ms) return -1;
        usleep(50000);
    }
}

static int s2_power_on(const char *pin)
{
    char v = '1';
    int fd = open(pin, O_RDWR | O_CLOEXEC);
    if (fd < 0) return 0;
    int off = pread(fd, &v, 1, 0) == 1 && v == '0';
    if (off) (void)pwrite(fd, "1", 1, 0);
    close(fd);
    return off;
}

static int s2_radio_reset(int ms)
{
    int rfd = open(S2_PATH_RESET, O_WRONLY | O_CLOEXEC);
    if (rfd < 0) return -1;
    int ok = write(rfd, "0", 1) == 1;
    int p1 = s2_power_on(S2_PATH_POWER_1);
    int p2 = s2_power_on(S2_PATH_POWER_2);
    if (p1 || p2) vlog("s2_loader: Sparrow2 power rails were off (p1=%d p2=%d) -> enabled", p1, p2);
    usleep(120000);
    ok &= write(rfd, "1", 1) == 1;
    close(rfd);
    char path[64];
    for (int i = 0; i < ms / 20 && (s2_usb_find(0x2ca3, 0x1020, path) || s2_usb_find(0x1209, 0x5332, path)); i++) {
        usleep(20000);
    }
    return ok ? 0 : -1;
}

static int s2_lk_read_word(uint32_t addr, uint32_t *out_val, void *ctx)
{
    int tty = *(int *)ctx;
    char o[1024], at[16];
    if (s2_console_cmd(tty, o, sizeof(o), "dw 0x%x 4", addr) < 0) return -1;
    snprintf(at, sizeof(at), "0x%08x:", addr);
    for (char *q = o; *q; q++) if (*q >= 'A' && *q <= 'F') *q += 32;
    char *p = strstr(o, at);
    if (!p) return -1;
    *out_val = (uint32_t)strtoul(p + strlen(at), NULL, 16);
    return 0;
}

static int s2_lk_read_3words(int tty, uint32_t addr, uint32_t *w0, uint32_t *w1, uint32_t *w2)
{
    char o[1024], at[16];
    if (s2_console_cmd(tty, o, sizeof(o), "dw 0x%x 12", addr) < 0) return -1;
    snprintf(at, sizeof(at), "0x%08x:", addr);
    for (char *q = o; *q; q++) if (*q >= 'A' && *q <= 'F') *q += 32;
    char *p = strstr(o, at);
    if (!p) return -1;
    p += strlen(at);
    char *end = NULL;
    unsigned long v0 = strtoul(p, &end, 16);
    if (end == p) return -1;
    p = end;
    unsigned long v1 = strtoul(p, &end, 16);
    if (end == p) return -1;
    p = end;
    unsigned long v2 = strtoul(p, &end, 16);
    if (end == p) return -1;
    *w0 = (uint32_t)v0;
    *w1 = (uint32_t)v1;
    *w2 = (uint32_t)v2;
    return 0;
}

static int s2_send_bootloader(int fd);

static int s2_lk_connect(const char *phase, int *out_fd, int *out_tty,
                         const volatile sig_atomic_t *stop,
                         char *err, size_t errlen)
{
    *out_fd = -1;
    *out_tty = -1;
    if (s2_radio_reset(2000) != 0) {
        if (err && errlen) snprintf(err, errlen, "[%s] failed resetting Sparrow2 (%s)", phase, S2_PATH_RESET);
        vlog("s2_loader: [%s] FAIL resetting Sparrow2 (%s)", phase, S2_PATH_RESET);
        return -1;
    }
    vlog("s2_loader: [%s] Sparrow2 reset complete -> waiting for bootrom USB 2ca3:0040", phase);

    int fd = s2_usb_wait(0x2ca3, 0x0040, 8000, stop);
    if (fd < 0) {
        if (err && errlen) snprintf(err, errlen, "[%s] Sparrow2 bootrom USB (2ca3:0040) did not appear", phase);
        return -1;
    }
    if (s2_send_bootloader(fd) != 0) {
        close(fd);
        if (err && errlen) snprintf(err, errlen, "[%s] Sparrow2 ROM bootloader handshake failed", phase);
        return -1;
    }
    close(fd);
    vlog("s2_loader: [%s] bootrom handshake OK -> waiting for fastboot USB 18d1:d00d", phase);

    fd = s2_usb_wait(0x18d1, 0xd00d, 8000, stop);
    int tty = (fd >= 0) ? s2_console_open() : -1;
    char o[1024];
    int ok = 0;
    if (fd >= 0 && tty >= 0) {
        for (int i = 0; i < 8; i++) {
            (void)!write(tty, "\r", 1);
            if (s2_console_read(tty, o, sizeof(o), 300)) { ok = 1; break; }
        }
    }
    if (!ok) {
        if (tty >= 0) close(tty);
        if (fd >= 0) close(fd);
        if (err && errlen) snprintf(err, errlen, "[%s] Sparrow2 LK fastboot/console unavailable (fd=%d tty=%d)",
                                    phase, fd, tty);
        return -1;
    }
    vlog("s2_loader: [%s] fastboot USB 18d1:d00d & LK console ready", phase);
    *out_fd = fd;
    *out_tty = tty;
    return 0;
}

static int s2_lk_set_word(int tty, uint32_t addr, uint32_t val)
{
    char o[512];
    return s2_console_cmd(tty, o, sizeof(o), "mw 0x%x 0x%08x", addr, val);
}

static int s2_fastboot(int fd, const char *want, unsigned ms)
{
    char r[513];
    for (int i = 0; i < 64; i++) {
        int n = s2_bulk(fd, 0x81, r, sizeof(r) - 1, ms);
        if (n < 4) return -1;
        r[n] = 0;
        if (strncmp(r, want, 4) == 0) return 0;
        if (strncmp(r, "INFO", 4) != 0) return -1;
    }
    return -1;
}

static int s2_fb_send(int fd, const char *part, const uint8_t *b, size_t n)
{
    char c[80];
    snprintf(c, sizeof(c), "download:%08x", (unsigned)n);
    if (s2_bulk(fd, 0x01, c, (unsigned)strlen(c), 3000) < 0 || s2_fastboot(fd, "DATA", 5000) < 0)
        return -1;
    for (size_t o = 0; o < n;) {
        unsigned k = (n - o > 16384u) ? 16384u : (unsigned)(n - o);
        int w = s2_bulk(fd, 0x01, (void *)(b + o), k, 10000);
        if (w <= 0) return -1;
        o += (size_t)w;
    }
    if (s2_fastboot(fd, "OKAY", 10000) < 0) return -1;
    if (!part) return 0;
    snprintf(c, sizeof(c), "flash:%s", part);
    return (s2_bulk(fd, 0x01, c, (unsigned)strlen(c), 3000) < 0) ? -1 : s2_fastboot(fd, "OKAY", 15000);
}

static uint8_t *s2_slurp(const char *path, size_t max, size_t *out_len)
{
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    if (fd < 0) return NULL;
    uint8_t *b = (uint8_t *)calloc(1, max + 4);
    if (!b) { close(fd); return NULL; }
    size_t len = 0;
    ssize_t n;
    while (len <= max && (n = read(fd, b + len, max + 1 - len)) > 0) len += (size_t)n;
    close(fd);
    if (len == 0 || len > max) { free(b); return NULL; }
    *out_len = len;
    return b;
}

static int s2_fb_file(int fd, const char *part, const char *path)
{
    size_t n = 0;
    uint8_t *b = s2_slurp(path, 0xfffffu, &n);
    int r = b ? s2_fb_send(fd, part, b, n) : -1;
    free(b);
    return r;
}

static int s2_send_bootloader(int fd)
{
    size_t n = 0;
    uint8_t *b = s2_slurp(S2_PATH_FW "bootarea.img", 0x38000u, &n), r[512];
    if (!b) return -1;
    uint32_t sum = 0u, hello = 0x7c2a5260u, h[4] = { 0x7c2a5242u, (uint32_t)n, 0u, 0u };
    for (size_t i = 0; i + 3 < n; i += 4) { uint32_t w; memcpy(&w, b + i, 4); sum += w; }
    h[2] = sum;
    h[3] = h[0] + h[1] + sum;
    int ok = s2_bulk(fd, 0x01, &hello, 4, 2000) == 4 && s2_bulk(fd, 0x81, r, sizeof(r), 3000) > 0 && r[0] == 'D' &&
             s2_bulk(fd, 0x01, h, 16, 3000) == 16 && s2_bulk(fd, 0x81, r, sizeof(r), 3000) > 0 && r[0] == 'J' &&
             s2_bulk(fd, 0x01, b, (unsigned)n, 8000) == (int)n && s2_bulk(fd, 0x81, r, sizeof(r), 5000) > 0 && r[0] == 'I';
    free(b);
    return ok ? 0 : -1;
}

static int s2_stage_ram(int fd, int tty, const uint8_t *buf, size_t n, uint32_t dst)
{
    char o[512];
    if (n < 8u) return -1;
    if (s2_fb_send(fd, NULL, buf, n) < 0) return -1;
    unsigned align_n = ((unsigned)n + 0xfffu) & ~0xfffu;
    if (s2_console_cmd(tty, o, sizeof(o), "mc 0x%x 0x%x 0x%x", IQCAP_DOWNLOAD, dst, align_n) < 0)
        return -1;
    uint32_t vec[2] = { 0u, 0u }, c0 = 0u, c1 = 0u;
    memcpy(vec, buf, sizeof(vec));
    if (s2_lk_read_word(dst, &c0, &tty) != 0 || c0 != vec[0] ||
        s2_lk_read_word(dst + 4u, &c1, &tty) != 0 || c1 != vec[1]) {
        return -1;
    }
    return 0;
}

typedef struct { s2_live_ctx_t *live; } s2_live_st_ctx_t;

static int live_st_ping(void *ctx, uint32_t *out_cpuid)
{
    s2_live_ctx_t *c = ((s2_live_st_ctx_t *)ctx)->live;
    struct s2_usb_rsp rsp;
    if (s2_rpc(c->usb_fd, c->ep_in, c->ep_out, S2_USB_OP_PING, 0, 0, 0, 0, &rsp, NULL, 0) != 0 || rsp.status != 0)
        return -1;
    *out_cpuid = rsp.v0;
    return 0;
}

static int live_st_magic(void *ctx, uint32_t *out_magic)
{
    s2_live_ctx_t *c = ((s2_live_st_ctx_t *)ctx)->live;
    struct s2_usb_rsp rsp;
    if (s2_rpc(c->usb_fd, c->ep_in, c->ep_out, S2_USB_OP_READ32, 0x72000100u, 0, 0, 0, &rsp, NULL, 0) != 0 || rsp.status != 0)
        return -1;
    *out_magic = rsp.v0;
    return 0;
}

static int live_st_noop(void *ctx, uint32_t *out_status)
{
    s2_live_ctx_t *c = ((s2_live_st_ctx_t *)ctx)->live;
    struct s2_usb_rsp rsp;
    if (s2_rpc(c->usb_fd, c->ep_in, c->ep_out, S2_USB_OP_DSP_CALL, FALCON_DSP_OP_NOOP, 0, 0, 0, &rsp, NULL, 0) != 0)
        return -1;
    *out_status = rsp.v1;
    return (rsp.status == 0u) ? 0 : -1;
}

static int live_st_fft64(void *ctx, const int16_t in_iq[128], int16_t out_iq[128], uint32_t *out_status)
{
    s2_live_ctx_t *c = ((s2_live_st_ctx_t *)ctx)->live;
    if (s2_mem_write(c->usb_fd, c->ep_in, c->ep_out, 0x72020000u, in_iq, 256u) != 0) return -1;
    struct s2_usb_rsp rsp;
    if (s2_rpc(c->usb_fd, c->ep_in, c->ep_out, S2_USB_OP_DSP_CALL,
               FALCON_DSP_OP_FFT64, 0x00020000u, 0x00024000u, 0x00028000u, &rsp, NULL, 0) != 0)
        return -1;
    *out_status = rsp.v1;
    if (rsp.status != 0u) return -1;
    return s2_mem_read(c->usb_fd, c->ep_in, c->ep_out, 0x72024000u, out_iq, 256u);
}

static uint8_t *s2_slurp_logged(const char *path, size_t max, size_t *out_len, char *err, size_t errlen)
{
    errno = 0;
    uint8_t *b = s2_slurp(path, max, out_len);
    if (!b && err && errlen) {
        int e = errno ? errno : EINVAL;
        snprintf(err, errlen, "cannot read %s (%s)", path, strerror(e));
    }
    return b;
}

int s2_live_boot_dsp(s2_live_ctx_t *c, const char *assets_dir,
                     const volatile sig_atomic_t *stop,
                     char *err, size_t errlen)
{
    if (!c || !assets_dir || !*assets_dir) {
        if (err && errlen) snprintf(err, errlen, "invalid DSP boot args");
        return -1;
    }
    memset(c, 0, sizeof(*c));
    c->usb_fd = -1;
    c->ep_in = S2_USB_EP_IN;
    c->ep_out = S2_USB_EP_OUT;

    vlog("s2_loader: assets_dir=%s", assets_dir);

    char ap_p[512], l1c_p[512], boot_p[512], dsp_p[512];
    if (s2_join_path(ap_p, sizeof(ap_p), assets_dir, "ap_falcon.bin") != 0 ||
        s2_join_path(l1c_p, sizeof(l1c_p), assets_dir, "l1c_falcon.bin") != 0 ||
        s2_join_path(boot_p, sizeof(boot_p), assets_dir, "dsp_boot.bin") != 0 ||
        s2_join_path(dsp_p, sizeof(dsp_p), assets_dir, "dsp_falcon_s1.bin") != 0) {
        if (err && errlen) snprintf(err, errlen, "assets path too long: %s", assets_dir);
        return -1;
    }

    size_t ap_n = 0, l1c_n = 0, boot_n = 0, dsp_n = 0;
    uint8_t *ap = s2_slurp_logged(ap_p, 196608u, &ap_n, err, errlen);
    uint8_t *l1c = ap ? s2_slurp_logged(l1c_p, 65536u, &l1c_n, err, errlen) : NULL;
    uint8_t *boot = l1c ? s2_slurp_logged(boot_p, 4096u, &boot_n, err, errlen) : NULL;
    uint8_t *dsp = boot ? s2_slurp_logged(dsp_p, 262144u, &dsp_n, err, errlen) : NULL;
    if (!ap || !l1c || !boot || !dsp) {
        vlog("s2_loader: asset load FAIL: %s", (err && err[0]) ? err : assets_dir);
        free(ap); free(l1c); free(boot); free(dsp);
        return -1;
    }
    ap_n = (ap_n + 3u) & ~(size_t)3u;
    l1c_n = (l1c_n + 3u) & ~(size_t)3u;
    if (ap_n < 1024u || l1c_n < 256u) {
        if (err && errlen) snprintf(err, errlen, "invalid image sizes (ap=%zu l1c=%zu)", ap_n, l1c_n);
        free(ap); free(l1c); free(boot); free(dsp);
        return -1;
    }
    vlog("s2_loader: loaded assets ap=%zuB l1c=%zuB boot=%zuB dsp=%zuB", ap_n, l1c_n, boot_n, dsp_n);

    /* Stop stock dji_sdrs_agent before touching Sparrow2 GPIO/USB */
    if (s2_agent_stop(3000) != 0) {
        if (err && errlen) snprintf(err, errlen, "failed stopping stock %s", S2_SDRS_AGENT);
        vlog("s2_loader: FAIL stopping %s", S2_SDRS_AGENT);
        free(ap); free(l1c); free(boot); free(dsp);
        return -1;
    }
    vlog("s2_loader: stopped %s", S2_SDRS_AGENT);

    /* Phase A: Cold reset into LK with LK_AFTER_AP=0x57 (halted), flash all 5 stock images,
     * and enforce ALL 10 G3 01.00.1600 AP+L1C+CP word guards BEFORE any custom RAM write.
     * Because flashing modem-sparrow-l1c/cp releases stock cores inside LK, Phase A is then
     * torn down and Phase B performs a fresh cold reset into standalone start_s2_lite mode. */
    int fd = -1, tty = -1;
    char o[1024];
    if (s2_lk_connect("guard", &fd, &tty, stop, err, errlen) != 0) {
        free(ap); free(l1c); free(boot); free(dsp);
        return -1;
    }

    static const struct { const char *part, *file; } k_guard_stages[] = {
        { "modem-pub_key",     S2_PATH_FW     "bootarea.img" },
        { "modem-sparrow-scp", S2_PATH_FW_SET "scp.img"      },
        { "modem-sparrow-l1c", S2_PATH_FW_SET "l1c.img"      },
        { "modem-sparrow-cp",  S2_PATH_FW_SET "cp.img"       },
        { "modem-sparrow-ap",  S2_PATH_FW_SET "ap.img"       },
    };
    if (s2_console_cmd(tty, o, sizeof(o), "mb 0x%x 0x57", IQCAP_LK_AFTER_AP) < 0) {
        if (err && errlen) snprintf(err, errlen, "LK cmd mb 0x%x 0x57 failed", IQCAP_LK_AFTER_AP);
        close(tty); close(fd);
        free(ap); free(l1c); free(boot); free(dsp);
        return -1;
    }
    for (size_t i = 0; i < sizeof(k_guard_stages) / sizeof(k_guard_stages[0]); i++) {
        if (stop && *stop) {
            if (err && errlen) snprintf(err, errlen, "aborted before fastboot stage %s", k_guard_stages[i].part);
            close(tty); close(fd);
            free(ap); free(l1c); free(boot); free(dsp);
            return -1;
        }
        if (s2_fb_file(fd, k_guard_stages[i].part, k_guard_stages[i].file) < 0) {
            if (err && errlen) snprintf(err, errlen, "fastboot stage %s (%s) failed",
                                        k_guard_stages[i].part, k_guard_stages[i].file);
            close(tty); close(fd);
            free(ap); free(l1c); free(boot); free(dsp);
            return -1;
        }
    }
    vlog("s2_loader: fastboot guard stages OK (bootarea/scp/l1c/cp/ap)");

    if (s2_loader_verify_fw_words(S2_BOARD_G3, s2_lk_read_word, &tty, err, errlen) != 0) {
        vlog("s2_loader: 10-word G3 01.00.1600 guard FAIL: %s", (err && err[0]) ? err : "mismatch");
        close(tty); close(fd);
        free(ap); free(l1c); free(boot); free(dsp);
        return -1;
    }
    vlog("s2_loader: 10-word G3 01.00.1600 guard OK -> clean reset for standalone start_s2_lite");
    close(tty);
    close(fd);

    /* Phase B: Fresh cold reset (matches openofdm start_s2_lite / fpvos s2_loader).
     * Stage ONLY bootarea.img + scp.img so stock L1C/CP/AP are NEVER released from reset
     * before loading standalone l1c_falcon.bin @ 0x71000000 and ap_falcon.bin @ 0x00000400. */
    if (s2_lk_connect("boot", &fd, &tty, stop, err, errlen) != 0) {
        free(ap); free(l1c); free(boot); free(dsp);
        return -1;
    }
    static const struct { const char *part, *file; } k_lite_stages[] = {
        { "modem-pub_key",     S2_PATH_FW     "bootarea.img" },
        { "modem-sparrow-scp", S2_PATH_FW_SET "scp.img"      },
    };
    for (size_t i = 0; i < sizeof(k_lite_stages) / sizeof(k_lite_stages[0]); i++) {
        if (stop && *stop) {
            if (err && errlen) snprintf(err, errlen, "aborted before lite stage %s", k_lite_stages[i].part);
            close(tty); close(fd);
            free(ap); free(l1c); free(boot); free(dsp);
            return -1;
        }
        if (s2_fb_file(fd, k_lite_stages[i].part, k_lite_stages[i].file) < 0) {
            if (err && errlen) snprintf(err, errlen, "lite fastboot stage %s (%s) failed",
                                        k_lite_stages[i].part, k_lite_stages[i].file);
            close(tty); close(fd);
            free(ap); free(l1c); free(boot); free(dsp);
            return -1;
        }
    }
    vlog("s2_loader: clean LK ready (bootarea/scp OK)");

    /* Clear stale SHARERAM staging header and L1C mailbox before staging custom binaries */
    if (s2_lk_set_word(tty, 0x73200000u, 0u) < 0 ||
        s2_lk_set_word(tty, 0x73200004u, 0u) < 0 ||
        s2_lk_set_word(tty, 0x71200000u, 0u) < 0) {
        if (err && errlen) snprintf(err, errlen, "failed clearing SHARERAM/L1C mailbox headers");
        close(tty); close(fd);
        free(ap); free(l1c); free(boot); free(dsp);
        return -1;
    }

    /* Stage l1c_falcon.bin @ 0x71000000, kick L1C, verify "S2AL" + version + advancing heartbeat */
    if (s2_stage_ram(fd, tty, l1c, l1c_n, 0x71000000u) != 0) {
        if (err && errlen) snprintf(err, errlen, "l1c_falcon stage/readback @ 0x71000000 failed");
        close(tty); close(fd);
        free(ap); free(l1c); free(boot); free(dsp);
        return -1;
    }
    vlog("s2_loader: l1c staged @0x71000000 (%zu B, readback OK)", l1c_n);

    uint32_t v = 0u;
    if (s2_lk_set_word(tty, 0x40001080u, 0u) < 0 ||
        s2_lk_read_word(0x50013140u, &v, &tty) < 0 ||
        s2_lk_set_word(tty, 0x50013138u, (~v) | (1u << 4)) < 0 ||
        s2_lk_read_word(0x50013140u, &v, &tty) < 0 ||
        s2_lk_set_word(tty, 0x5001313cu, v | (1u << 4)) < 0 ||
        s2_lk_set_word(tty, 0x4000107cu, 0u) < 0) {
        if (err && errlen) snprintf(err, errlen, "l1c_falcon kickoff register sequence failed");
        close(tty); close(fd);
        free(ap); free(l1c); free(boot); free(dsp);
        return -1;
    }
    int l1c_alive = 0, have_hb0 = 0;
    uint32_t hb0 = 0u, hb1 = 0u, mag = 0u, ver = 0u;
    for (int i = 0; i < 20 && !(stop && *stop); i++) {
        usleep(50000);
        if (s2_lk_read_3words(tty, 0x71200000u, &mag, &ver, &hb1) == 0 &&
            mag == S2_AMT_LITE_MAGIC && ver == S2_AMT_LITE_VERSION) {
            if (!have_hb0) { hb0 = hb1; have_hb0 = 1; }
            else if (hb1 != hb0) { l1c_alive = 1; break; }
        }
    }
    if (!l1c_alive) {
        uint32_t st = 0u, cfsr = 0u, hfsr = 0u;
        (void)s2_lk_read_word(0x7120000cu, &st, &tty);
        (void)s2_lk_read_word(0x71200088u, &cfsr, &tty);
        (void)s2_lk_read_word(0x7120008cu, &hfsr, &tty);
        if (err && errlen)
            snprintf(err, errlen,
                     "l1c_falcon heartbeat failed (magic=0x%08x ver=%u hb=%u->%u st=%u cfsr=0x%08x hfsr=0x%08x)",
                     mag, ver, hb0, hb1, st, cfsr, hfsr);
        close(tty); close(fd);
        free(ap); free(l1c); free(boot); free(dsp);
        return -1;
    }
    vlog("s2_loader: l1c_falcon heartbeat OK (magic=0x%08x ver=%u hb=%u->%u)", mag, ver, hb0, hb1);

    if (s2_stage_ram(fd, tty, ap, ap_n, 0x00000400u) != 0) {
        if (err && errlen) snprintf(err, errlen, "ap_falcon stage @ 0x400 failed");
        close(tty); close(fd);
        free(ap); free(l1c); free(boot); free(dsp);
        return -1;
    }
    vlog("s2_loader: ap staged @0x00000400 (%zu B, readback OK)", ap_n);
    tcflush(tty, TCIFLUSH);
    if (write(tty, "chain 0x400\r", 12) != 12) {
        if (err && errlen) snprintf(err, errlen, "LK chain 0x400 write failed");
        close(tty); close(fd);
        free(ap); free(l1c); free(boot); free(dsp);
        return -1;
    }
    vlog("s2_loader: LK go -> waiting USB 1209:5332");
    close(tty);
    close(fd);
    free(ap); free(l1c);

    int ufd = s2_usb_wait(S2_USB_PROTO_VID, S2_USB_PROTO_PID, 8000, stop);
    if (ufd < 0) {
        if (err && errlen) snprintf(err, errlen, "ap_falcon USB 3.0 (1209:5332) did not enumerate");
        free(boot); free(dsp);
        return -1;
    }
    c->usb_fd = ufd;
    vlog("s2_loader: USB 1209:5332 opened (fd=%d)", ufd);

    /* Upload DSP bootstrap @ 0x73340000 + Stage 1 image @ 0x73350000 and boot (up to 3 tries) */
    struct s2_usb_rsp rsp;
    memset(&rsp, 0, sizeof(rsp));
    int booted = 0;
    for (int attempt = 1; attempt <= 3 && !booted && !(stop && *stop); attempt++) {
        if (s2_mem_write(ufd, c->ep_in, c->ep_out, 0x73340000u, boot, (uint32_t)boot_n) != 0 ||
            s2_mem_write(ufd, c->ep_in, c->ep_out, 0x73350000u, dsp, (uint32_t)dsp_n) != 0) {
            if (err && errlen) snprintf(err, errlen, "DSP asset MEM_WRITE failed (attempt %d/3)", attempt);
            break;
        }
        memset(&rsp, 0, sizeof(rsp));
        if (s2_rpc(ufd, c->ep_in, c->ep_out, S2_USB_OP_DSP_BOOT, 1u, 0u, 0u, 0u, &rsp, NULL, 0u) == 0 &&
            rsp.status == 0u) {
            booted = 1;
            vlog("s2_loader: dsp_boot + dsp_falcon_s1 staged -> DSP_BOOT OK (attempt %d/3 magic=0x%08x cyc=%u)",
                 attempt, rsp.v0, rsp.v1);
            break;
        }
        vlog("s2_loader: DSP_BOOT retry %d/3 failed (st=0x%08x magic=0x%08x)",
             attempt, rsp.status, rsp.v0);
    }
    free(boot); free(dsp);
    if (!booted) {
        if (err && errlen && !err[0])
            snprintf(err, errlen, "DSP boot failed after 3 tries (st=0x%08x magic=0x%08x)",
                     rsp.status, rsp.v0);
        s2_live_stop_and_close(c);
        return -1;
    }
    return 0;
}

int s2_live_selftest_and_start(s2_live_ctx_t *c,
                               int freq_mhz, int bw_mhz, int gain_db,
                               s2_ant_sides_t sides,
                               char *err, size_t errlen)
{
    if (!c || c->usb_fd < 0) {
        if (err && errlen) snprintf(err, errlen, "USB 1209:5332 not open");
        return -1;
    }
    c->ant_sides = (uint32_t)sides;
    c->rate_mode = (bw_mhz == 20) ? 1u : 0u;

    /* Mandatory startup self-test: PING + "S2RP" + OP_NOOP + OP_FFT64 golden vector */
    s2_selftest_ops_t stops = { live_st_ping, live_st_magic, live_st_noop, live_st_fft64 };
    s2_live_st_ctx_t stctx = { c };
    if (s2_loader_selftest(&stops, &stctx, err, errlen) != 0) {
        return -1;
    }
    vlog("s2_loader: dsp_boot + dsp_falcon_s1 selftest OK (PING + S2RP + OP_NOOP + OP_FFT64)");

    /* Fast (< 2 ms) on-silicon smoke test of all 3 custom Stage 1 DSP kernels:
     *   1) OP_SQUELCH_SCAN(2) idle pair fast path (300, -250) -> both (0,0,0,0)
     *   2) OP_SQUELCH_SCAN(2) mixed fallback (DC + tone) -> blk0 zero, blk1 ac_en > 0
     *   3) OP_DC_STATS(64) on tone with DC (10, -6)
     *   4) OP_PACK_I8(64, shift=0) -> 128 bytes, first 4 = {-40,-30,40,-30}
     *   5) OP_DC_STATS(896) non-power-of-2 negative/positive DC (-37, 29) */
    {
        struct s2_usb_rsp srsp;
        int16_t pair_dc[256];
        int16_t pair_mix[256];
        int16_t tone_blk[128];
        int16_t np2_blk[896 * 2];
        falcon_dsp_scan_blk_t sb2[2];
        falcon_dsp_blk_stats_t bs;
        int8_t pk[128];
        uint32_t cyc_scan_dc = 0u, cyc_scan_mix = 0u, cyc_dc64 = 0u, cyc_dc896 = 0u, cyc_pack64 = 0u;
        for (int k = 0; k < 128; k++) {
            pair_dc[2 * k]     = 300;
            pair_dc[2 * k + 1] = -250;
            if (k < 64) {
                int16_t ti = (int16_t)(10 + ((k & 1) ? 40 : -40));
                int16_t tq = (int16_t)(-6 + ((k & 2) ? 30 : -30));
                tone_blk[2 * k]     = ti;
                tone_blk[2 * k + 1] = tq;
                pair_mix[2 * k]     = 300;
                pair_mix[2 * k + 1] = -250;
            } else {
                int j = k - 64;
                pair_mix[2 * k]     = tone_blk[2 * j];
                pair_mix[2 * k + 1] = tone_blk[2 * j + 1];
            }
        }
        for (int k = 0; k < 896; k++) {
            np2_blk[2 * k]     = (int16_t)(-37 + ((k & 1) ? 20 : -20));
            np2_blk[2 * k + 1] = (int16_t)(29 + ((k & 2) ? 16 : -16));
        }

        /* 1) OP_SQUELCH_SCAN(2) idle pair fast path */
        if (s2_mem_write(c->usb_fd, c->ep_in, c->ep_out, 0x72020000u, pair_dc, sizeof(pair_dc)) != 0) {
            if (err && errlen) snprintf(err, errlen, "Stage 1 smoke: scan2_dc MEM_WRITE failed");
            return -1;
        }
        memset(&srsp, 0, sizeof(srsp));
        if (s2_rpc(c->usb_fd, c->ep_in, c->ep_out, S2_USB_OP_DSP_CALL,
                   FALCON_DSP_OP_SQUELCH_SCAN, 0x00020000u, 0x00022000u, 2u, &srsp, NULL, 0u) != 0 ||
            srsp.status != 0u ||
            s2_mem_read(c->usb_fd, c->ep_in, c->ep_out, 0x72022000u, sb2, sizeof(sb2)) != 0) {
            if (err && errlen)
                snprintf(err, errlen, "Stage 1 smoke: scan2_dc failed (st=0x%08x cyc=%u dstat=0x%08x magic=0x%08x)",
                         srsp.status, srsp.v0, srsp.v1, srsp.v2);
            return -1;
        }
        cyc_scan_dc = srsp.v0;
        if (sb2[0].mean_pwr != 0u || sb2[0].ac_en != 0u || sb2[0].clip_pct != 0u || sb2[0].corr_mag != 0u ||
            sb2[1].mean_pwr != 0u || sb2[1].ac_en != 0u || sb2[1].clip_pct != 0u || sb2[1].corr_mag != 0u) {
            if (err && errlen)
                snprintf(err, errlen, "Stage 1 smoke: scan2_dc mismatch b0=(%u,%u,%u,%u) b1=(%u,%u,%u,%u) cyc=%u",
                         sb2[0].mean_pwr, sb2[0].ac_en, sb2[0].clip_pct, sb2[0].corr_mag,
                         sb2[1].mean_pwr, sb2[1].ac_en, sb2[1].clip_pct, sb2[1].corr_mag, cyc_scan_dc);
            return -1;
        }

        /* 2) OP_SQUELCH_SCAN(2) mixed pair fallback path */
        if (s2_mem_write(c->usb_fd, c->ep_in, c->ep_out, 0x72020000u, pair_mix, sizeof(pair_mix)) != 0) {
            if (err && errlen) snprintf(err, errlen, "Stage 1 smoke: scan2_mix MEM_WRITE failed");
            return -1;
        }
        memset(&srsp, 0, sizeof(srsp));
        if (s2_rpc(c->usb_fd, c->ep_in, c->ep_out, S2_USB_OP_DSP_CALL,
                   FALCON_DSP_OP_SQUELCH_SCAN, 0x00020000u, 0x00022000u, 2u, &srsp, NULL, 0u) != 0 ||
            srsp.status != 0u ||
            s2_mem_read(c->usb_fd, c->ep_in, c->ep_out, 0x72022000u, sb2, sizeof(sb2)) != 0) {
            if (err && errlen)
                snprintf(err, errlen, "Stage 1 smoke: scan2_mix failed (st=0x%08x cyc=%u dstat=0x%08x magic=0x%08x)",
                         srsp.status, srsp.v0, srsp.v1, srsp.v2);
            return -1;
        }
        cyc_scan_mix = srsp.v0;
        if (sb2[0].mean_pwr != 0u || sb2[0].ac_en != 0u || sb2[1].mean_pwr == 0u || sb2[1].ac_en == 0u) {
            if (err && errlen)
                snprintf(err, errlen, "Stage 1 smoke: scan2_mix mismatch b0=(%u,%u,%u,%u) b1=(%u,%u,%u,%u) cyc=%u",
                         sb2[0].mean_pwr, sb2[0].ac_en, sb2[0].clip_pct, sb2[0].corr_mag,
                         sb2[1].mean_pwr, sb2[1].ac_en, sb2[1].clip_pct, sb2[1].corr_mag, cyc_scan_mix);
            return -1;
        }

        /* 3) OP_DC_STATS(64) on tone with DC (10, -6) */
        if (s2_mem_write(c->usb_fd, c->ep_in, c->ep_out, 0x72020000u, tone_blk, sizeof(tone_blk)) != 0) {
            if (err && errlen) snprintf(err, errlen, "Stage 1 smoke: dc64 MEM_WRITE failed");
            return -1;
        }
        memset(&srsp, 0, sizeof(srsp));
        if (s2_rpc(c->usb_fd, c->ep_in, c->ep_out, S2_USB_OP_DSP_CALL,
                   FALCON_DSP_OP_DC_STATS, 0x00020000u, 0x00022000u, 64u, &srsp, NULL, 0u) != 0 ||
            srsp.status != 0u ||
            s2_mem_read(c->usb_fd, c->ep_in, c->ep_out, 0x72022000u, &bs, sizeof(bs)) != 0) {
            if (err && errlen)
                snprintf(err, errlen, "Stage 1 smoke: OP_DC_STATS(64) failed (st=0x%08x cyc=%u dstat=0x%08x magic=0x%08x)",
                         srsp.status, srsp.v0, srsp.v1, srsp.v2);
            return -1;
        }
        cyc_dc64 = srsp.v0;
        if (bs.dc_i != 10 || bs.dc_q != -6 || bs.peak != 40u || bs.clip_cnt != 0u || bs.shift != 0u) {
            if (err && errlen)
                snprintf(err, errlen, "Stage 1 smoke: OP_DC_STATS(64) mismatch (dc=%d,%d pk=%u cc=%u sh=%u cyc=%u)",
                         bs.dc_i, bs.dc_q, bs.peak, bs.clip_cnt, bs.shift, cyc_dc64);
            return -1;
        }

        /* 4) OP_PACK_I8(64, shift=0) on DC-removed tone */
        memset(&srsp, 0, sizeof(srsp));
        if (s2_rpc(c->usb_fd, c->ep_in, c->ep_out, S2_USB_OP_DSP_CALL,
                   FALCON_DSP_OP_PACK_I8, 0x00020000u, 0x00024000u, 64u, &srsp, NULL, 0u) != 0 ||
            srsp.status != 0u || srsp.v3 != 128u ||
            s2_mem_read(c->usb_fd, c->ep_in, c->ep_out, 0x72024000u, pk, sizeof(pk)) != 0) {
            if (err && errlen)
                snprintf(err, errlen, "Stage 1 smoke: OP_PACK_I8(64) failed (st=0x%08x cyc=%u dstat=0x%08x magic=0x%08x n=%u)",
                         srsp.status, srsp.v0, srsp.v1, srsp.v2, srsp.v3);
            return -1;
        }
        cyc_pack64 = srsp.v0;
        if (pk[0] != -40 || pk[1] != -30 || pk[2] != 40 || pk[3] != -30) {
            if (err && errlen)
                snprintf(err, errlen, "Stage 1 smoke: OP_PACK_I8(64) mismatch (%d,%d,%d,%d exp -40,-30,40,-30 cyc=%u)",
                         (int)pk[0], (int)pk[1], (int)pk[2], (int)pk[3], cyc_pack64);
            return -1;
        }

        /* 5) OP_DC_STATS(896) non-power-of-2 negative/positive DC */
        if (s2_mem_write(c->usb_fd, c->ep_in, c->ep_out, 0x72020000u, np2_blk, sizeof(np2_blk)) != 0) {
            if (err && errlen) snprintf(err, errlen, "Stage 1 smoke: dc896 MEM_WRITE failed");
            return -1;
        }
        memset(&srsp, 0, sizeof(srsp));
        if (s2_rpc(c->usb_fd, c->ep_in, c->ep_out, S2_USB_OP_DSP_CALL,
                   FALCON_DSP_OP_DC_STATS, 0x00020000u, 0x00022000u, 896u, &srsp, NULL, 0u) != 0 ||
            srsp.status != 0u ||
            s2_mem_read(c->usb_fd, c->ep_in, c->ep_out, 0x72022000u, &bs, sizeof(bs)) != 0) {
            if (err && errlen)
                snprintf(err, errlen, "Stage 1 smoke: OP_DC_STATS(896) failed (st=0x%08x cyc=%u dstat=0x%08x magic=0x%08x)",
                         srsp.status, srsp.v0, srsp.v1, srsp.v2);
            return -1;
        }
        cyc_dc896 = srsp.v0;
        if (bs.dc_i != -37 || bs.dc_q != 29 || bs.peak != 20u || bs.clip_cnt != 0u || bs.shift != 0u) {
            if (err && errlen)
                snprintf(err, errlen, "Stage 1 smoke: OP_DC_STATS(896) mismatch (dc=%d,%d pk=%u cc=%u sh=%u cyc=%u)",
                         bs.dc_i, bs.dc_q, bs.peak, bs.clip_cnt, bs.shift, cyc_dc896);
            return -1;
        }

        /* 6) OP_PACK_I8(512, shift=2) via OP_EXEC_BATCH (multi-chunk + non-zero shift on silicon) */
        int16_t pk512_in[512 * 2];
        int8_t pk512_out[512 * 2];
        uint32_t pk512_cmd[5] = {
            FALCON_DSP_OP_PACK_I8, 0x00020000u, 0x00024000u, 512u, 2u
        };
        for (int k = 0; k < 512; k++) {
            pk512_in[2 * k]     = (int16_t)(((k * 37) % 961) - 480);
            pk512_in[2 * k + 1] = (int16_t)(((k * 53) % 961) - 480);
        }
        if (s2_mem_write(c->usb_fd, c->ep_in, c->ep_out, 0x72020000u, pk512_in, sizeof(pk512_in)) != 0 ||
            s2_mem_write(c->usb_fd, c->ep_in, c->ep_out, 0x72022000u, pk512_cmd, sizeof(pk512_cmd)) != 0) {
            if (err && errlen) snprintf(err, errlen, "Stage 1 smoke: pack512 MEM_WRITE failed");
            return -1;
        }
        memset(&srsp, 0, sizeof(srsp));
        if (s2_rpc(c->usb_fd, c->ep_in, c->ep_out, S2_USB_OP_DSP_CALL,
                   FALCON_DSP_OP_EXEC_BATCH, 0x00022000u, 1u, 0u, &srsp, NULL, 0u) != 0 ||
            srsp.status != 0u || srsp.v3 != 1024u ||
            s2_mem_read(c->usb_fd, c->ep_in, c->ep_out, 0x72024000u, pk512_out, sizeof(pk512_out)) != 0) {
            if (err && errlen)
                snprintf(err, errlen, "Stage 1 smoke: OP_PACK_I8(512,sh=2) failed (st=0x%08x cyc=%u dstat=0x%08x magic=0x%08x n=%u)",
                         srsp.status, srsp.v0, srsp.v1, srsp.v2, srsp.v3);
            return -1;
        }
        uint32_t cyc_pack512 = srsp.v0;
        for (int k = 0; k < 1024; k++) {
            int32_t vt = (int32_t)pk512_in[k] + 2;
            int32_t exp_v = (vt < 0) ? -(((-vt) + 3) >> 2) : (vt >> 2);
            if (exp_v > 127) exp_v = 127;
            if (exp_v < -127) exp_v = -127;
            if ((int)pk512_out[k] != exp_v) {
                if (err && errlen)
                    snprintf(err, errlen, "Stage 1 smoke: OP_PACK_I8(512,sh=2) mismatch @%d: got=%d exp=%d cyc=%u",
                             k, (int)pk512_out[k], exp_v, cyc_pack512);
                return -1;
            }
        }
        vlog("s2_loader: Stage 1 custom kernel smoke OK (scan2_dc=%u scan2_mix=%u dc64=%u dc896=%u pack64=%u pack512=%u cyc)",
             cyc_scan_dc, cyc_scan_mix, cyc_dc64, cyc_dc896, cyc_pack64, cyc_pack512);
    }

    /* Antenna side switch (non-fatal) */
    if (s2_live_set_sides(c, sides) == 0) {
        vlog("s2_loader: ant_sides=%s (%u) OK", s2_ant_sides_name(sides), (unsigned)sides);
    } else {
        vlog("s2_loader: ant_sides=%s (%u) rejected (continuing)", s2_ant_sides_name(sides), (unsigned)sides);
    }

    /* RC calibration with fallback to fixed rc=16 (matches openofdm/view/s2_radio.c) */
    struct s2_usb_rsp rsp;
    memset(&rsp, 0, sizeof(rsp));
    if (s2_rpc(c->usb_fd, c->ep_in, c->ep_out, S2_USB_OP_AMT_LITE,
               S2_AMT_LITE_MEASURE_RC, 0u, 0u, 0u, &rsp, NULL, 0u) == 0 && rsp.status == 0u) {
        vlog("s2_loader: AMT_LITE MEASURE_RC OK");
    } else {
        vlog("s2_loader: AMT_LITE MEASURE_RC failed (st=0x%08x) -> fallback SET_CALIBRATION(0,16)",
             rsp.status);
        memset(&rsp, 0, sizeof(rsp));
        if (s2_rpc(c->usb_fd, c->ep_in, c->ep_out, S2_USB_OP_AMT_LITE,
                   S2_AMT_LITE_SET_CALIBRATION, 0u, 16u, 0u, &rsp, NULL, 0u) != 0 ||
            rsp.status != 0u) {
            if (err && errlen) snprintf(err, errlen, "L1C SET_CALIBRATION failed (st=0x%08x)", rsp.status);
            return -1;
        }
        vlog("s2_loader: AMT_LITE SET_CALIBRATION(0,16) OK");
    }

    /* Explicit sample rate selection (avoids colliding with S2_AMT_LITE_CFG_NO_DOOR2 bit 8) */
    memset(&rsp, 0, sizeof(rsp));
    if (s2_rpc(c->usb_fd, c->ep_in, c->ep_out, S2_USB_OP_FALCON_SET_RATE,
               c->rate_mode, 0u, 0u, 0u, &rsp, NULL, 0u) != 0 || rsp.status != 0u) {
        if (err && errlen) snprintf(err, errlen, "FALCON_SET_RATE(%u) failed (st=0x%08x)",
                                    c->rate_mode, rsp.status);
        return -1;
    }
    vlog("s2_loader: FALCON_SET_RATE=%u (%d MHz) OK", c->rate_mode, bw_mhz);

    /* Configure L1C centered RX @ native 10/20 MS/s with Door 2 enabled (bit 8 = 0) */
    memset(&rsp, 0, sizeof(rsp));
    if (s2_rpc(c->usb_fd, c->ep_in, c->ep_out, S2_USB_OP_AMT_LITE, S2_AMT_LITE_CONFIGURE,
               (uint32_t)freq_mhz * 1000u, 0x0fu, (uint32_t)(int32_t)gain_db, &rsp, NULL, 0u) != 0 ||
        rsp.status != 0u) {
        if (err && errlen) snprintf(err, errlen, "L1C CONFIGURE(%d MHz, %d dB) failed (st=0x%08x)",
                                    freq_mhz, gain_db, rsp.status);
        return -1;
    }
    vlog("s2_loader: AMT_LITE CONFIGURE %d MHz %d dB mask=0x0f OK", freq_mhz, gain_db);

    memset(&rsp, 0, sizeof(rsp));
    if (s2_rpc(c->usb_fd, c->ep_in, c->ep_out, S2_USB_OP_AMT_LITE, S2_AMT_LITE_START,
               0u, 0u, 0u, &rsp, NULL, 0u) != 0 || rsp.status != 0u) {
        if (err && errlen) snprintf(err, errlen, "L1C RX START failed (st=0x%08x)", rsp.status);
        return -1;
    }
    uint32_t door2_en = rsp.v1, wr0_chk = 0u, wr1_chk = 0u;
    struct s2_usb_rsp wrsp;
    memset(&wrsp, 0, sizeof(wrsp));
    if (s2_rpc(c->usb_fd, c->ep_in, c->ep_out, S2_USB_OP_READ32, 0x521100e4u, 0u, 0u, 0u, &wrsp, NULL, 0u) == 0 &&
        wrsp.status == 0u) {
        wr0_chk = wrsp.v0;
    }
    usleep(15000);
    memset(&wrsp, 0, sizeof(wrsp));
    if (s2_rpc(c->usb_fd, c->ep_in, c->ep_out, S2_USB_OP_READ32, 0x521100e4u, 0u, 0u, 0u, &wrsp, NULL, 0u) == 0 &&
        wrsp.status == 0u) {
        wr1_chk = wrsp.v0;
    }
    vlog("s2_loader: RXDFE configured (freq=%dMHz bw=%dMHz rate=%u door2_en=%u Door2 wr=%u->%u delta=%u)",
         freq_mhz, bw_mhz, c->rate_mode, door2_en, wr0_chk, wr1_chk, (uint32_t)(wr1_chk - wr0_chk));
    if (door2_en == 1u && wr1_chk == wr0_chk) {
        if (err && errlen) snprintf(err, errlen, "Door 2 DMA counter stalled (wr=%u->%u)", wr0_chk, wr1_chk);
        return -1;
    }
    return 0;
}

static uint8_t s2_sm_par7(uint8_t x)
{
    x ^= (uint8_t)(x >> 4);
    x ^= (uint8_t)(x >> 2);
    x ^= (uint8_t)(x >> 1);
    return (uint8_t)(x & 1u);
}

static void s2_sm_ifft64(const double fr[64], const double fi[64], double tr[64], double ti[64])
{
    for (int n = 0; n < 64; n++) {
        double ar = 0.0, ai = 0.0;
        for (int k = 0; k < 64; k++) {
            double ang = 2.0 * 3.14159265358979323846 * (double)k * (double)n / 64.0;
            ar += fr[k] * cos(ang) - fi[k] * sin(ang);
            ai += fr[k] * sin(ang) + fi[k] * cos(ang);
        }
        tr[n] = ar / 64.0;
        ti[n] = ai / 64.0;
    }
}

static void s2_sm_bcc_r12(const uint8_t *in, size_t n, uint8_t *out)
{
    uint8_t sr = 0u;
    for (size_t i = 0u; i < n; i++) {
        sr = (uint8_t)(((sr << 1) | (in[i] & 1u)) & 0x7fu);
        out[2u * i + 0u] = s2_sm_par7((uint8_t)(sr & 0x6du));
        out[2u * i + 1u] = s2_sm_par7((uint8_t)(sr & 0x4fu));
    }
}

static int s2_live_smoke_s2a_run(s2_live_ctx_t *c, uint16_t ht_len, uint32_t n_syms,
                                 uint32_t n_len, falcon_s2a_smoke_prof_t *out_prof,
                                 uint32_t *out_ccr, int *out_matched, int *out_total,
                                 char *err, size_t errlen)
{
    /* Synthesize one 4-ant raw 16-bit HT-MF MCS2 burst with per-antenna DC offsets
     * and -42 kHz CFO into WB-WA SHARERAM FALCON_S2A_SMOKE_BASE. */
    static const int8_t k_stf_b[12] = { 1, -1, 1, -1, -1, 1, -1, -1, 1, 1, 1, 1 };
    static const int k_stf_bins[12] = { 40, 44, 48, 52, 56, 60, 4, 8, 12, 16, 20, 24 };
    static const int8_t k_lps[4] = { 1, 1, 1, -1 };
    static const double k_ag[4] = { 1.0, 0.85, 0.92, 0.78 };
    static const double k_ap[4] = { 0.0, 1.1, -0.7, 2.3 };
    static const int16_t k_dci[4] = { 30, -25, 35, -30 };
    static const int16_t k_dcq[4] = { -20, 28, -22, 18 };
    const uint8_t mcs = 2u;
    const uint32_t total_bits = n_syms * 104u;
    const uint32_t pay_bytes = n_syms * 52u;

    if (n_len > FALCON_S2A_SMOKE_WORDS || 784u + n_syms * 80u > n_len) {
        if (err && errlen) snprintf(err, errlen, "Stage 2A full-path smoke: invalid geometry len=%u syms=%u", n_len, n_syms);
        return -1;
    }

    double *br = (double *)calloc(n_len, sizeof(double));
    double *bi = (double *)calloc(n_len, sizeof(double));
    uint8_t *exp_bits = (uint8_t *)calloc(total_bits, 1u);
    int16_t *ant_buf = (int16_t *)calloc((size_t)n_len * 2u, sizeof(int16_t));
    uint8_t *out_pkt = (uint8_t *)calloc(FALCON_DSP_LLR_HDR_SIZE + pay_bytes, 1u);
    if (!br || !bi || !exp_bits || !ant_buf || !out_pkt) {
        free(br); free(bi); free(exp_bits); free(ant_buf); free(out_pkt);
        if (err && errlen) snprintf(err, errlen, "Stage 2A full-path smoke: OOM");
        return -1;
    }
    int rc = -1;

    double sfr[64] = {0}, sfi[64] = {0}, str[64], sti[64];
    for (int i = 0; i < 12; i++) {
        sfr[k_stf_bins[i]] = (double)k_stf_b[i] * 2.5;
        sfi[k_stf_bins[i]] = (double)k_stf_b[i] * 2.5;
    }
    s2_sm_ifft64(sfr, sfi, str, sti);

    double lfr[64] = {0}, lfi[64] = {0}, ltr[64], lti[64];
    for (int k = 0; k < 64; k++) lfr[k] = (double)k_s2a_lltf_freq[k];
    s2_sm_ifft64(lfr, lfi, ltr, lti);

    double hfr[64] = {0}, hfi[64] = {0}, htr[64], hti[64];
    for (int k = 0; k < 64; k++) hfr[k] = (double)k_s2a_htltf_freq[k];
    s2_sm_ifft64(hfr, hfi, htr, hti);

    size_t p = 64u;
    for (int n = 0; n < 160; n++) { br[p] = str[n & 63]; bi[p] = sti[n & 63]; p++; }
    for (int n = 32; n < 64; n++) { br[p] = ltr[n]; bi[p] = lti[n]; p++; }
    for (int n = 0; n < 64; n++)  { br[p] = ltr[n]; bi[p] = lti[n]; p++; }
    for (int n = 0; n < 64; n++)  { br[p] = ltr[n]; bi[p] = lti[n]; p++; }

    uint8_t lbits[24] = {0};
    lbits[0] = 1u; lbits[2] = 1u;
    for (int i = 0; i < 12; i++) lbits[5 + i] = (uint8_t)((ht_len >> i) & 1u);
    int par = 0;
    for (int i = 0; i <= 16; i++) par ^= (int)lbits[i];
    lbits[17] = (uint8_t)par;
    uint8_t lcod[48];
    s2_sm_bcc_r12(lbits, 24u, lcod);
    double fr[64], fi[64], tr[64], ti[64];
    memset(fr, 0, sizeof(fr)); memset(fi, 0, sizeof(fi));
    for (int k = 0; k < 48; k++) fr[k_s2a_data_idx_48[k_s2a_deint_48[k]]] = lcod[k] ? 1.0 : -1.0;
    for (int i = 0; i < 4; i++) fr[k_s2a_pilot_idx[i]] = (double)(k_s2a_pilot_pol[0] * k_lps[i]);
    s2_sm_ifft64(fr, fi, tr, ti);
    for (int n = 48; n < 64; n++) { br[p] = tr[n]; bi[p] = ti[n]; p++; }
    for (int n = 0; n < 64; n++)  { br[p] = tr[n]; bi[p] = ti[n]; p++; }

    uint8_t hbits[48] = {0};
    for (int i = 0; i < 7; i++) hbits[i] = (uint8_t)((mcs >> i) & 1u);
    for (int i = 0; i < 16; i++) hbits[8 + i] = (uint8_t)((ht_len >> i) & 1u);
    uint8_t crc = falcon_s2a_htsig_crc8(hbits, 34u);
    for (int i = 0; i < 8; i++) hbits[34 + i] = (uint8_t)((crc >> (7 - i)) & 1u);
    uint8_t hcod[96];
    s2_sm_bcc_r12(hbits, 48u, hcod);
    for (int s = 0; s < 2; s++) {
        memset(fr, 0, sizeof(fr)); memset(fi, 0, sizeof(fi));
        for (int k = 0; k < 48; k++) fi[k_s2a_data_idx_48[k_s2a_deint_48[k]]] = hcod[s * 48 + k] ? 1.0 : -1.0;
        for (int i = 0; i < 4; i++) fr[k_s2a_pilot_idx[i]] = (double)(k_s2a_pilot_pol[1 + s] * k_lps[i]);
        s2_sm_ifft64(fr, fi, tr, ti);
        for (int n = 48; n < 64; n++) { br[p] = tr[n]; bi[p] = ti[n]; p++; }
        for (int n = 0; n < 64; n++)  { br[p] = tr[n]; bi[p] = ti[n]; p++; }
    }
    for (int n = 0; n < 80; n++)  { br[p] = str[n & 63]; bi[p] = sti[n & 63]; p++; }
    for (int n = 48; n < 64; n++) { br[p] = htr[n]; bi[p] = hti[n]; p++; }
    for (int n = 0; n < 64; n++)  { br[p] = htr[n]; bi[p] = hti[n]; p++; }

    for (uint32_t s = 0u; s < n_syms; s++) {
        memset(fr, 0, sizeof(fr)); memset(fi, 0, sizeof(fi));
        for (int ti_i = 0; ti_i < 52; ti_i++) {
            uint8_t b0 = (uint8_t)(((s * 37u + (uint32_t)ti_i * 13u + ((uint32_t)ti_i >> 2)) & 1u));
            uint8_t b1 = (uint8_t)(((s * 29u + (uint32_t)ti_i * 7u + 1u) & 1u));
            exp_bits[s * 104u + (uint32_t)ti_i * 2u + 0u] = b0;
            exp_bits[s * 104u + (uint32_t)ti_i * 2u + 1u] = b1;
            int bin = k_s2a_data_idx_52[ti_i];
            fr[bin] = (b0 ? 1.0 : -1.0) * 0.70710678;
            fi[bin] = (b1 ? 1.0 : -1.0) * 0.70710678;
        }
        int8_t ppol = k_s2a_pilot_pol[(3u + s) % 127u];
        for (int i = 0; i < 4; i++) fr[k_s2a_pilot_idx[i]] = (double)(ppol * k_s2a_ht_psi[s & 3u][i]);
        s2_sm_ifft64(fr, fi, tr, ti);
        for (int n = 48; n < 64; n++) { br[p] = tr[n]; bi[p] = ti[n]; p++; }
        for (int n = 0; n < 64; n++)  { br[p] = tr[n]; bi[p] = ti[n]; p++; }
    }

    const double dphi = 2.0 * 3.14159265358979323846 * (-42000.0) / 10000000.0;
    for (int a = 0; a < 4; a++) {
        for (uint32_t n = 0u; n < n_len; n++) {
            double ph = dphi * (double)n + k_ap[a];
            double cs = cos(ph), sn = sin(ph);
            double xr = (br[n] * cs - bi[n] * sn) * 1800.0 * k_ag[a] + (double)k_dci[a];
            double xi = (br[n] * sn + bi[n] * cs) * 1800.0 * k_ag[a] + (double)k_dcq[a];
            ant_buf[2u * n + 0u] = s2a_sat16((int32_t)lrint(xr));
            ant_buf[2u * n + 1u] = s2a_sat16((int32_t)lrint(xi));
        }
        if (s2_mem_write(c->usb_fd, c->ep_in, c->ep_out,
                         FALCON_S2A_SMOKE_BASE + (uint32_t)a * FALCON_S2A_SMOKE_STRIDE,
                         ant_buf, n_len * 4u) != 0) {
            if (err && errlen) snprintf(err, errlen, "Stage 2A full-path smoke(syms=%u): MEM_WRITE ant%d failed", n_syms, a);
            goto done;
        }
    }

    struct s2_usb_rsp srsp;
    memset(&srsp, 0, sizeof(srsp));
    if (s2_rpc(c->usb_fd, c->ep_in, c->ep_out, S2_USB_OP_FALCON_S2A_SMOKE,
               0x0fu, 10u, n_len, FALCON_DSP_LLR_FMT_PACK4, &srsp, NULL, 0u) != 0 ||
        srsp.status != 0u || (srsp.v1 & 0xffffu) != 1u) {
        if (err && errlen)
            snprintf(err, errlen, "Stage 2A full-path smoke(syms=%u) failed (st=0x%08x ok=%u sf=%u err=%u/%u/%u)",
                     n_syms, srsp.status, srsp.v1 & 0xffffu, srsp.v1 >> 16,
                     srsp.v2 & 0xffu, (srsp.v2 >> 8) & 0xffu, (srsp.v2 >> 16) & 0xffu);
        goto done;
    }

    struct {
        falcon_s2a_smoke_prof_t prof;
        uint32_t ccr;
    } prof_ext;
    memset(&prof_ext, 0, sizeof(prof_ext));
    if (s2_mem_read(c->usb_fd, c->ep_in, c->ep_out, FALCON_S2A_SMOKE_PROF_ADDR,
                    &prof_ext, sizeof(prof_ext)) != 0) {
        if (err && errlen) snprintf(err, errlen, "Stage 2A full-path smoke(syms=%u): MEM_READ prof failed", n_syms);
        goto done;
    }
    falcon_s2a_smoke_prof_t prof = prof_ext.prof;
    uint32_t ccr = prof_ext.ccr;
    if (out_prof) *out_prof = prof;
    if (out_ccr) *out_ccr = ccr;

    if (s2_mem_read(c->usb_fd, c->ep_in, c->ep_out, srsp.v3,
                    out_pkt, FALCON_DSP_LLR_HDR_SIZE + pay_bytes) != 0) {
        if (err && errlen) snprintf(err, errlen, "Stage 2A full-path smoke(syms=%u): MEM_READ FBL2 failed", n_syms);
        goto done;
    }
    falcon_dsp_llr_hdr_t lh;
    memcpy(&lh, out_pkt, sizeof(lh));
    int cfo_err = lh.cfo_hz - (-42000);
    if (cfo_err < 0) cfo_err = -cfo_err;
    if (lh.magic != FALCON_DSP_LLR_MAGIC || lh.mcs != mcs || lh.ht_len != ht_len ||
        lh.n_syms != n_syms || lh.ant_mask != 0x0fu || cfo_err >= 5000) {
        if (err && errlen)
            snprintf(err, errlen,
                     "Stage 2A full-path smoke(syms=%u) hdr mismatch (magic=0x%08x mcs=%u len=%u syms=%u mask=0x%x cfo=%d)",
                     n_syms, lh.magic, lh.mcs, lh.ht_len, lh.n_syms, lh.ant_mask, lh.cfo_hz);
        goto done;
    }
    int matched = 0;
    const uint8_t *llr_p = out_pkt + FALCON_DSP_LLR_HDR_SIZE;
    for (uint32_t i = 0u; i < pay_bytes; i++) {
        int lo = (int)((int8_t)((llr_p[i] & 0x0fu) << 4) >> 4);
        int hi = (int)((int8_t)(llr_p[i] & 0xf0u) >> 4);
        if ((lo > 0 && exp_bits[2u * i + 0u] == 1u) || (lo < 0 && exp_bits[2u * i + 0u] == 0u)) matched++;
        if ((hi > 0 && exp_bits[2u * i + 1u] == 1u) || (hi < 0 && exp_bits[2u * i + 1u] == 0u)) matched++;
    }
    if (out_matched) *out_matched = matched;
    if (out_total) *out_total = (int)total_bits;
    if ((uint64_t)matched * 20u < (uint64_t)total_bits * 19u) {
        if (err && errlen)
            snprintf(err, errlen, "Stage 2A full-path smoke(syms=%u) LLR match=%d/%u (<95%%) m7_us=%u dsp_us=%u ccr=0x%08x",
                     n_syms, matched, total_bits, (unsigned)prof.m7_us, (unsigned)prof.dsp_us, ccr);
        goto done;
    }
    vlog("s2_loader: Stage 2A smoke syms=%u OK (mcs=%u len=%u cfo=%dHz snr=%.1fdB llr=%d/%u wall_us=%u m7_us=%u dsp_us=%u [cp=%u sy=%u sg=%u dt=%u] ccr=0x%08x)",
         n_syms, (unsigned)lh.mcs, (unsigned)lh.ht_len, lh.cfo_hz,
         (double)lh.snr_q4 / 16.0, matched, total_bits,
         (unsigned)prof.wall_us, (unsigned)prof.m7_us, (unsigned)prof.dsp_us,
         (unsigned)prof.cp_us, (unsigned)prof.sy_us, (unsigned)prof.sg_us, (unsigned)prof.dt_us, ccr);
    rc = 0;

done:
    free(br);
    free(bi);
    free(exp_bits);
    free(ant_buf);
    free(out_pkt);
    return rc;
}

static int s2_live_smoke_s2a_fullpath(s2_live_ctx_t *c, char *err, size_t errlen)
{
    falcon_s2a_smoke_prof_t prof2, prof16, prof32;
    uint32_t ccr2 = 0u, ccr16 = 0u, ccr32 = 0u;
    int m2 = 0, t2 = 0, m16 = 0, t16 = 0, m32 = 0, t32 = 0;
    if (s2_live_smoke_s2a_run(c, 16u, 2u, 1024u, &prof2, &ccr2, &m2, &t2, err, errlen) != 0) {
        return -1;
    }
    if (prof2.m7_us >= 650u) {
        if (err && errlen)
            snprintf(err, errlen, "Stage 2A full-path smoke(syms=2) too slow: m7_us=%u (>=650) wall_us=%u dsp_us=%u [cp=%u sy=%u sg=%u dt=%u] ccr=0x%08x",
                     (unsigned)prof2.m7_us, (unsigned)prof2.wall_us, (unsigned)prof2.dsp_us,
                     (unsigned)prof2.cp_us, (unsigned)prof2.sy_us,
                     (unsigned)prof2.sg_us, (unsigned)prof2.dt_us, ccr2);
        return -1;
    }
    if (s2_live_smoke_s2a_run(c, 152u, 16u, 2176u, &prof16, &ccr16, &m16, &t16, err, errlen) != 0) {
        return -1;
    }
    if (prof16.m7_us >= 900u) {
        if (err && errlen)
            snprintf(err, errlen, "Stage 2A full-path smoke(syms=16) too slow: m7_us=%u (>=900) wall_us=%u dsp_us=%u [cp=%u sy=%u sg=%u dt=%u] ccr=0x%08x",
                     (unsigned)prof16.m7_us, (unsigned)prof16.wall_us, (unsigned)prof16.dsp_us,
                     (unsigned)prof16.cp_us, (unsigned)prof16.sy_us,
                     (unsigned)prof16.sg_us, (unsigned)prof16.dt_us, ccr16);
        return -1;
    }
    /* 2 overlapped 16-symbol Pass-1 chunks (ht_len=308, n_syms=32, n_len=3344 <= 4096) */
    if (s2_live_smoke_s2a_run(c, 308u, 32u, 3344u, &prof32, &ccr32, &m32, &t32, err, errlen) != 0) {
        return -1;
    }
    if (prof32.wall_us >= 1000u) {
        if (err && errlen)
            snprintf(err, errlen, "Stage 2A full-path smoke(syms=32) too slow: wall_us=%u (>=1000) m7_us=%u dsp_us=%u [cp=%u sy=%u sg=%u dt=%u] ccr=0x%08x",
                     (unsigned)prof32.wall_us, (unsigned)prof32.m7_us, (unsigned)prof32.dsp_us,
                     (unsigned)prof32.cp_us, (unsigned)prof32.sy_us,
                     (unsigned)prof32.sg_us, (unsigned)prof32.dt_us, ccr32);
        return -1;
    }
    double chunk16_wall = (double)((int32_t)prof32.wall_us - (int32_t)prof16.wall_us);
    if (chunk16_wall < 0.0) chunk16_wall = 0.0;
    double proj135_wall_clean = (double)prof16.wall_us + chunk16_wall * (119.0 / 16.0);
    double proj135_wall_pa = proj135_wall_clean + 100.0; /* conservative live pa_comp=1 (5-tap LTF + DTCM H_dd) */
    vlog("s2_loader: Stage 2A scaling proj135: wall2=%u wall16=%u wall32=%u chunk16=%.0fus -> proj135_wall_clean=%.0fus proj135_wall_pa=%.0fus",
         (unsigned)prof2.wall_us, (unsigned)prof16.wall_us, (unsigned)prof32.wall_us,
         chunk16_wall, proj135_wall_clean, proj135_wall_pa);
    if (proj135_wall_pa >= 1500.0) {
        if (err && errlen)
            snprintf(err, errlen, "Stage 2A scaling proj135_wall_pa too slow: %.0fus (>=1500) [wall16=%u wall32=%u chunk16=%.0fus]",
                     proj135_wall_pa, (unsigned)prof16.wall_us, (unsigned)prof32.wall_us, chunk16_wall);
        return -1;
    }
    return 0;
}

int s2_live_selftest_s2a(s2_live_ctx_t *c, char *err, size_t errlen)
{
    if (!c || c->usb_fd < 0) {
        if (err && errlen) snprintf(err, errlen, "USB 1209:5332 not open");
        return -1;
    }
    /* Golden 4-antenna synthetic QPSK symbol (time-domain impulse x[0] = 4000+0j on all 4 ants):
     *   - OP 33 (FFT64_4ANT, direct, shift=0, cfo=0) yields 500+0j on every bin of every ant
     *   - OP 34 (MRC4, W_a[k] = 4096+0j on all 4 ants) yields Z[k] = 4 * ((500*4096)>>15) = 248+0j
     *     (pilots have known positive/negative signs via ht_psi[0] * pilot_pol[3], wait:
     *     with uniform Z=248+0j on all 4 pilots, P_sum = (1+1+1-1)*pol*248 = 2*pol*248 != 0!)
     *   - OP 35 (LLR_DEMAP, QPSK pack4, q_gain=16384, q_rshift=4, pilot_pol[3]=1) yields exact
     *     positive I LLR (+7) and 0 Q LLR on all 52 data tones (0x07 repeated)!
     *   CRITICAL: invoked via FALCON_DSP_OP_EXEC_BATCH because S2_USB_OP_DSP_CALL passes a3=0! */
    static const int8_t k_pol[127] = {
        1,1,1,1,-1,-1,-1,1,-1,-1,-1,-1,1,1,-1,1,-1,-1,1,1,-1,1,1,-1,1,1,1,1,1,1,-1,1,
        1,1,-1,1,1,-1,-1,1,1,1,-1,1,-1,-1,-1,1,-1,1,-1,-1,1,-1,-1,1,1,1,1,1,-1,-1,1,1,
        -1,-1,1,-1,1,-1,1,1,-1,-1,-1,1,1,-1,-1,-1,-1,1,-1,-1,1,-1,1,1,1,1,-1,1,-1,1,-1,1,
        -1,-1,-1,-1,-1,1,-1,1,1,-1,1,-1,1,1,1,-1,-1,1,-1,-1,-1,1,1,1,-1,-1,-1,-1,-1,-1,-1
    };
    int16_t raw16[16 * 128];
    int16_t w4[4 * 128];
    falcon_s2a_llr_cfg_t cfg;
    memset(raw16, 0, sizeof(raw16));
    memset(w4, 0, sizeof(w4));
    memset(&cfg, 0, sizeof(cfg));
    for (int a = 0; a < 4; a++) {
        raw16[a * 128 + 0] = 4000;
        for (int k = 0; k < 64; k++) w4[a * 128 + k * 2] = 4096;
    }
    cfg.mcs = 2u;
    cfg.llr_fmt = FALCON_DSP_LLR_FMT_PACK4;
    cfg.q_gain_q15 = 16384;
    cfg.q_rshift = 4;
    cfg.pilot_base = 3u;
    for (int i = 0; i < 127; i++) cfg.pilot_pol[i] = k_pol[i];

    uint32_t cmds[3 * 5] = {
        FALCON_DSP_OP_FFT64_4ANT, 0x00020000u, 0x00028000u, 0u,          0u,
        FALCON_DSP_OP_MRC4,       0x00028000u, 0x00029400u, 0x00029000u, 1u,
        FALCON_DSP_OP_LLR_DEMAP,  0x00029000u, 0x0002A000u, 0x00029C00u, 1u,
    };
    if (s2_mem_write(c->usb_fd, c->ep_in, c->ep_out, 0x72020000u, raw16, sizeof(raw16)) != 0 ||
        s2_mem_write(c->usb_fd, c->ep_in, c->ep_out, 0x72029400u, w4, sizeof(w4)) != 0 ||
        s2_mem_write(c->usb_fd, c->ep_in, c->ep_out, 0x72029C00u, &cfg, sizeof(cfg)) != 0 ||
        s2_mem_write(c->usb_fd, c->ep_in, c->ep_out, 0x72013000u, cmds, sizeof(cmds)) != 0) {
        if (err && errlen) snprintf(err, errlen, "Stage 2A smoke: MEM_WRITE failed");
        return -1;
    }
    struct s2_usb_rsp srsp;
    memset(&srsp, 0, sizeof(srsp));
    if (s2_rpc(c->usb_fd, c->ep_in, c->ep_out, S2_USB_OP_DSP_CALL,
               FALCON_DSP_OP_EXEC_BATCH, 0x00013000u, 3u, 0u, &srsp, NULL, 0u) != 0 ||
        srsp.status != 0u) {
        if (err && errlen)
            snprintf(err, errlen, "Stage 2A smoke: OP_EXEC_BATCH(33->34->35) failed (st=0x%08x cyc=%u dstat=0x%08x)",
                     srsp.status, srsp.v0, srsp.v1);
        return -1;
    }
    uint8_t got[52];
    if (s2_mem_read(c->usb_fd, c->ep_in, c->ep_out, 0x7202A000u, got, sizeof(got)) != 0) {
        if (err && errlen) snprintf(err, errlen, "Stage 2A smoke: MEM_READ LLRs failed");
        return -1;
    }
    /* Expected: Z=248+0j, pilot_pol[3]=1, psi_sum=1+1+1-1=+2 -> rot=(+1,0),
     * w=(248*16384)>>15 = 124, rounded >> 4 = 8 -> clamped to +7, Q=0 -> byte 0x07 on all 52 tones! */
    int bad = 0;
    for (int i = 0; i < 52; i++) {
        int lo = (int)((int8_t)((got[i] & 0x0Fu) << 4) >> 4);
        int hi = (int)((int8_t)(got[i] & 0xF0u) >> 4);
        if (lo < 6 || lo > 7 || hi < -1 || hi > 1) {
            bad++;
            if (err && errlen && bad == 1)
                snprintf(err, errlen, "Stage 2A smoke: LLR mismatch @tone %d got=(%d,%d) exp=(7,0)", i, lo, hi);
        }
    }
    if (bad > 0) return -1;
    vlog("s2_loader: Stage 2A golden smoke OK (OP 33->34->35 pack4 52/52 tones=7+0j, %u cyc)", srsp.v0);
    return s2_live_smoke_s2a_fullpath(c, err, errlen);
}

int s2_live_open_dsp(s2_live_ctx_t *c, const char *assets_dir,
                     int freq_mhz, int bw_mhz, int gain_db,
                     s2_ant_sides_t sides, const volatile sig_atomic_t *stop,
                     char *err, size_t errlen)
{
    if (s2_live_boot_dsp(c, assets_dir, stop, err, errlen) != 0) return -1;
    if (s2_live_selftest_and_start(c, freq_mhz, bw_mhz, gain_db, sides, err, errlen) != 0) {
        s2_live_stop_and_close(c);
        return -1;
    }
    return 0;
}

int s2_live_start_stream(s2_live_ctx_t *c, uint32_t ant_mask, uint32_t bw_mhz,
                         uint32_t gain_idx, uint32_t fmt)
{
    if (!c || c->usb_fd < 0) {
        vlog("s2_loader: FALCON_STREAM start failed (USB 1209:5332 not open)");
        return -1;
    }
    struct s2_usb_rsp rsp;
    memset(&rsp, 0, sizeof(rsp));
    if (s2_rpc(c->usb_fd, c->ep_in, c->ep_out, S2_USB_OP_FALCON_STREAM,
               ant_mask, bw_mhz, gain_idx, fmt, &rsp, NULL, 0u) != 0 || rsp.status != 0u) {
        vlog("s2_loader: FALCON_STREAM start failed (st=0x%08x)", rsp.status);
        return -1;
    }
    c->streaming = 1;
    vlog("s2_loader: FALCON_STREAM started (ant=0x%02x bw=%u fmt=%u)", ant_mask, bw_mhz, fmt);
    return 0;
}

int s2_live_set_gain(s2_live_ctx_t *c, uint32_t ant_mask, int gain_db)
{
    if (!c || c->usb_fd < 0) return -1;
    struct s2_usb_cmd cmd = { S2_USB_PROTO_MAGIC, S2_USB_OP_SET_GAIN,
                              ant_mask, (uint32_t)(int32_t)gain_db, (uint32_t)(int32_t)gain_db, 0u };
    errno = 0;
    int rc = s2_bulk(c->usb_fd, c->ep_out, &cmd, sizeof(cmd), 250);
    if (rc != (int)sizeof(cmd)) {
        int e = errno;
        vlog("s2_loader: SET_GAIN(%d dB mask=0x%02x) failed rc=%d ep=0x%02x errno=%d (%s)",
             gain_db, ant_mask, rc, c->ep_out, e, strerror(e));
        return -1;
    }
    return 0;
}

int s2_live_set_sides(s2_live_ctx_t *c, s2_ant_sides_t sides)
{
    if (!c || c->usb_fd < 0) return -1;
    c->ant_sides = (uint32_t)sides;
    struct s2_usb_rsp rsp;
    if (c->streaming) {
        struct s2_usb_cmd cmd = { S2_USB_PROTO_MAGIC, S2_USB_OP_AMT_LITE,
                                  S2_AMT_LITE_ANT_SIDES, (uint32_t)sides, 0u, 0u };
        return (s2_bulk(c->usb_fd, c->ep_out, &cmd, sizeof(cmd), 1000) == (int)sizeof(cmd)) ? 0 : -1;
    }
    return (s2_rpc(c->usb_fd, c->ep_in, c->ep_out, S2_USB_OP_AMT_LITE,
                   S2_AMT_LITE_ANT_SIDES, (uint32_t)sides, 0u, 0u, &rsp, NULL, 0u) == 0 && rsp.status == 0u) ? 0 : -1;
}

void s2_live_stop_and_close(s2_live_ctx_t *c)
{
    if (!c || c->usb_fd < 0) return;
    struct s2_usb_rsp rsp;
    if (c->streaming) {
        struct s2_usb_cmd stop_cmd = { S2_USB_PROTO_MAGIC, S2_USB_OP_FALCON_STOP, 0, 0, 0, 0 };
        (void)s2_bulk(c->usb_fd, c->ep_out, &stop_cmd, sizeof(stop_cmd), 1000);
        uint8_t drain[4096];
        for (int i = 0; i < 2; i++) {
            if (s2_bulk(c->usb_fd, c->ep_in, drain, sizeof(drain), 100) <= 0) break;
        }
        c->streaming = 0;
    }
    (void)s2_rpc(c->usb_fd, c->ep_in, c->ep_out, S2_USB_OP_AMT_LITE, S2_AMT_LITE_STOP, 0u, 0u, 0u, &rsp, NULL, 0u);
    (void)s2_rpc(c->usb_fd, c->ep_in, c->ep_out, S2_USB_OP_DSP_HALT, 0u, 0u, 0u, 0u, &rsp, NULL, 0u);
    unsigned iface = 0;
    (void)ioctl(c->usb_fd, USBDEVFS_RELEASEINTERFACE, &iface);
    close(c->usb_fd);
    c->usb_fd = -1;
}
#endif /* __ANDROID__ */
