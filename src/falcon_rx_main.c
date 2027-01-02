// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * falcon_rx_main.c — falcon_rx: Falcon v2 receiver for the DJI Goggles 3 (tinkerglass mod).
 *
 *   usb_bulk (stream.sock) / tcp_bridge / flc_replay
 *       └──► falcon_core (falcon-link SBI+RS, VPS/SPS/PPS cache, IDR gate, TLM2, MSP)
 *                ├──► SPS parser ──► lazy falcon_video_out (<= 1920x1080, 1:1 centred VIDEO0)
 *                └──► falcon_hud (tg_popup overlay card: logo, TLM2 bar, OSD, idle/alert, dirty-skip)
 *
 * Launched from the tinkerglass Mods menu (mod.json menu: "falcon_rx -b") or by hand. While
 * active it holds core.display's GUI lease at alpha=255 with Back claimed (Back yields when
 * display/ui_busy is set so the Tinkerglass menu can close cleanly). Back (or any crash/signal)
 * releases the lease and the stock UI returns. Hooks nothing in dji_glasses and touches neither
 * /system nor /vendor nor MCU nor Sparrow2 registers.
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "falcon_au_worker.h"
#include "falcon_core.h"
#include "falcon_gui_lease.h"
#include "falcon_h265_sps.h"
#include "falcon_hud.h"
#include "falcon_key.h"
#include "falcon_rx_transport.h"
#include "falcon_video_out.h"
#include "falcon_watchdog.h"
#include "tg_contract.h"
#include "tg_falcon_contract.h"
#include "tg_status.h"

#ifndef TG_FALCON_DEFAULT_RUN
#define TG_FALCON_DEFAULT_RUN TG_PATH_RUN "/falcon"
#endif

#define FALCON_HUD_REFRESH_MS        200u
#define FALCON_IDLE_AFTER_MS         2000u
#define FALCON_SETTINGS_POLL_MS      250u
#define FALCON_STATS_LOG_MS          5000u
#define FALCON_TELEM_LOG_MS          10000u
#define FALCON_MAX_CONSEC_DEC_ERR    2u
#define FALCON_RT_JUMP_CLAMP_MS      500u

static volatile sig_atomic_t g_exit;
static char g_ready_path[512];
static char g_log_path[512];
static FILE *g_log;
static int g_ring_log_enabled;
static uint64_t g_ring_bucket_s;
static unsigned g_ring_bucket_n;
static pthread_mutex_t g_log_mu = PTHREAD_MUTEX_INITIALIZER;
static int g_lock_fd = -1;

static uint64_t now_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

static uint64_t now_ms(void) { return now_us() / 1000u; }

static void sleep_interruptible_ms(uint64_t ms)
{
    while (!g_exit && ms > 0) {
        uint64_t chunk = ms > 20u ? 20u : ms;
        struct timespec req = { .tv_sec = 0, .tv_nsec = (long)chunk * 1000000L };
        (void)nanosleep(&req, NULL);
        ms -= chunk;
    }
}

/* Mirror concise log lines into $TG_LOG_DIR/tinkerglass.log (default /data/tinkerglass/log)
 * using core's exact line format ("<ISO8601> I falcon[<pid>] <msg>") so ./tg logs --mod=falcon
 * works natively. Matches device/runtime/common/tgc.c rotation and stays well under its 50/s cap. */
static void tg_ring_log_append(const char *msg)
{
    const char *ld = getenv("TG_LOG_DIR");
    int has_env = (ld && *ld);
    if (!g_ring_log_enabled && !has_env) return;
    if (!has_env) ld = TG_PATH_LOG;
    if (access(ld, W_OK) != 0) return;

    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    uint64_t sec = (uint64_t)ts.tv_sec;
    if (sec != g_ring_bucket_s) {
        g_ring_bucket_s = sec;
        g_ring_bucket_n = 0;
    }
    if (++g_ring_bucket_n > 20u) return;

    struct tm tm;
    gmtime_r(&ts.tv_sec, &tm);
    char line[TG_LIMIT_LOG_LINE];
    int n = snprintf(line, sizeof line,
                     "%04d-%02d-%02dT%02d:%02d:%02d.%03dZ I falcon[%d] %s",
                     tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
                     tm.tm_hour, tm.tm_min, tm.tm_sec, (int)(ts.tv_nsec / 1000000L),
                     (int)getpid(), msg);
    if (n <= 0) return;
    if ((size_t)n > sizeof line - 2u) n = (int)(sizeof line - 2u);
    for (int i = 0; i < n; i++) if (line[i] == '\n' || line[i] == '\r') line[i] = ' ';
    line[n++] = '\n';

    char path[512];
    snprintf(path, sizeof path, "%s/%s", ld, TG_FILE_LOG);
    int fd = open(path, O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0644);
    if (fd < 0) return;
    struct stat st;
    if (fstat(fd, &st) == 0 && st.st_size > (off_t)TG_LIMIT_LOG_BYTES) {
        char old[520];
        snprintf(old, sizeof old, "%s.1", path);
        close(fd);
        (void)rename(path, old);
        fd = open(path, O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0644);
        if (fd < 0) return;
    }
    (void)!write(fd, line, (size_t)n);
    close(fd);
}

void vlog(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void vlog(const char *fmt, ...)
{
    char buf[1024];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    pthread_mutex_lock(&g_log_mu);
    fprintf(stderr, "[tinkerglass] %s\n", buf);
    if (g_log) {
        fprintf(g_log, "%llu %s\n", (unsigned long long)now_ms(), buf);
        fflush(g_log);
        if (ftell(g_log) > (long)TG_FALCON_LOG_MAX_BYTES) {
            char prev[sizeof g_log_path + 8];
            snprintf(prev, sizeof prev, "%s.1", g_log_path);
            fclose(g_log);
            rename(g_log_path, prev);
            g_log = fopen(g_log_path, "w");
        }
    }
    tg_ring_log_append(buf);
    pthread_mutex_unlock(&g_log_mu);
}

static const char *run_dir(void)
{
    const char *d = getenv("TG_RUN_DIR");
    return d && *d ? d : TG_FALCON_DEFAULT_RUN;
}

static void run_path(char *out, size_t cap, const char *name)
{
    snprintf(out, cap, "%s/%s", run_dir(), name);
}

/* ---- status file (home row/card + mod page) ------------------------------- */
static char g_status_last[512];

static void status_write(const char *tone, const char *value, const char *detail, const char *shortv)
{
    char text[512];
    int n = tg_status_self(text, sizeof text);
    if (n < 0 || (size_t)n >= sizeof text) return;
    snprintf(text + n, sizeof text - (size_t)n,
             "tone=%s\nvalue=%s\ndetail=%s\nshort=%s\nglyph=cast\n",
             tone, value, detail, shortv);
    if (strcmp(text, g_status_last) == 0) return;
    char path[512];
    run_path(path, sizeof path, TG_HOME_STATUS);
    if (tg_status_store(path, text) == 0) snprintf(g_status_last, sizeof g_status_last, "%s", text);
}

/* ---- one instance at a time (newest wins), shared per-mod run lock -------- */
static int take_over(void)
{
    char path[512];
    run_path(path, sizeof path, TG_FALCON_LOCK_FILE);
    int fd = open(path, O_RDWR | O_CREAT | O_CLOEXEC, 0666);
    if (fd < 0) return 0;
    if (flock(fd, LOCK_EX | LOCK_NB) < 0) {
        char b[32] = {0};
        (void)!pread(fd, b, sizeof b - 1, 0);
        pid_t old = (pid_t)atoi(b);
        fprintf(stderr, "[tinkerglass] Falcon: another falcon_rx (pid %d) is running: asking it to exit\n", (int)old);
        if (old > 1) kill(old, SIGTERM);
        int ok = 0;
        for (int i = 0; i < 50 && !ok; i++) { usleep(100000); ok = flock(fd, LOCK_EX | LOCK_NB) == 0; }
        if (!ok && old > 1) {
            kill(old, SIGKILL);
            for (int i = 0; i < 30 && !ok; i++) { usleep(100000); ok = flock(fd, LOCK_EX | LOCK_NB) == 0; }
        }
        if (!ok) { close(fd); return -1; }
    }
    char b[32];
    int n = snprintf(b, sizeof b, "%d\n", (int)getpid());
    if (ftruncate(fd, 0) == 0) (void)!pwrite(fd, b, (size_t)n, 0);
    g_lock_fd = fd;
    return 0;
}

/* ---- ready marker (pid for Launch, optional bound port for tcp_bridge) ---- */
static void ready_write(int port)
{
    run_path(g_ready_path, sizeof g_ready_path, TG_FALCON_READY_FILE);
    char b[96], tmp[540];
    int n = port > 0
        ? snprintf(b, sizeof b, "pid=%d\nport=%d\n", (int)getpid(), port)
        : snprintf(b, sizeof b, "pid=%d\n", (int)getpid());
    snprintf(tmp, sizeof tmp, "%s.tmp", g_ready_path);
    int fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0 || write(fd, b, (size_t)n) != n || close(fd) < 0 || rename(tmp, g_ready_path) < 0) {
        vlog("cannot write %s: %s", g_ready_path, strerror(errno));
        if (fd >= 0) unlink(tmp);
        g_ready_path[0] = 0;
    }
}

/* Preserve the previous session's full log as <stem>.last.log (falcon.last.log in the mod
 * run dir) so the exit summary survives reboots/reconnects. */
static void archive_previous_log(const char *path)
{
    size_t n = strlen(path);
    char last[sizeof g_log_path + 24];
    if (n > 4u && strcmp(path + n - 4u, ".log") == 0)
        snprintf(last, sizeof last, "%.*s.last.log", (int)(n - 4u), path);
    else
        snprintf(last, sizeof last, "%s.last", path);
    struct stat st;
    if (stat(path, &st) == 0 && st.st_size > 0) {
        (void)rename(path, last);
    }
}

static void ready_remove(void)
{
    if (!g_ready_path[0]) return;
    char b[96] = {0};
    int fd = open(g_ready_path, O_RDONLY | O_CLOEXEC);
    if (fd >= 0) { (void)!read(fd, b, sizeof b - 1); close(fd); }
    int pid = atoi(b + 4);
    if (pid == (int)getpid()) unlink(g_ready_path);
    g_ready_path[0] = 0;
}

/* ---- settings (config/<id>.conf via TG_CONFIG_FILE; mod.json defaults) ---- */
typedef struct {
    int channel;
    int bw_mhz;
    int sdr_agc;
    int sdr_gain_db;
    int sdr_ant;
    char sdr_engine[16];
    char ant_sides[16];
    char preset[16];
    int osd_enabled;
    int osd_diag;
    char rx_source[24];
} falcon_settings_t;

static void settings_defaults(falcon_settings_t *s)
{
    s->channel = 149;
    s->bw_mhz = 10;
    s->sdr_agc = 1;
    s->sdr_gain_db = -5;
    s->sdr_ant = -1;
    snprintf(s->sdr_engine, sizeof s->sdr_engine, "auto");
    snprintf(s->ant_sides, sizeof s->ant_sides, "foldout");
    snprintf(s->preset, sizeof s->preset, "g3_sdr_1080");
    s->osd_enabled = 1;
    s->osd_diag = 1;
    snprintf(s->rx_source, sizeof s->rx_source, "sparrow2_sdr");
}

static int reset_optimal_defaults(void)
{
    const char *env_cfg = getenv("TG_CONFIG_FILE");
    const char *path = (env_cfg && *env_cfg) ? env_cfg : "/data/tinkerglass/config/falcon.conf";

    /* Ensure parent directory exists when invoked standalone. */
    char dir[512];
    snprintf(dir, sizeof dir, "%s", path);
    char *slash = strrchr(dir, '/');
    if (slash && slash != dir) {
        *slash = '\0';
        for (char *p = dir + 1; *p; p++) {
            if (*p == '/') {
                *p = '\0';
                (void)mkdir(dir, 0755);
                *p = '/';
            }
        }
        (void)mkdir(dir, 0755);
    }

    static const char kDefaults[] =
        "channel=149\n"
        "bw_mhz=10\n"
        "sdr_agc=1\n"
        "sdr_gain_db=-5\n"
        "sdr_ant=-1\n"
        "sdr_engine=auto\n"
        "ant_sides=foldout\n"
        "preset=g3_sdr_1080\n"
        "osd_enabled=1\n"
        "osd_diag=1\n"
        "rx_source=sparrow2_sdr\n";
    const size_t len = sizeof(kDefaults) - 1u;

    char tmp[544];
    int tn = snprintf(tmp, sizeof tmp, "%s.tmp.%d", path, (int)getpid());
    if (tn <= 0 || (size_t)tn >= sizeof tmp) return 1;

    int fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) {
        fprintf(stderr, "[tinkerglass] Falcon: reset defaults open %s failed: %s\n", tmp, strerror(errno));
        return 1;
    }
    size_t off = 0u;
    while (off < len) {
        ssize_t w = write(fd, kDefaults + off, len - off);
        if (w < 0) {
            if (errno == EINTR) continue;
            fprintf(stderr, "[tinkerglass] Falcon: reset defaults write failed: %s\n", strerror(errno));
            close(fd);
            unlink(tmp);
            return 1;
        }
        off += (size_t)w;
    }
    (void)fsync(fd);
    if (close(fd) != 0 || rename(tmp, path) != 0) {
        fprintf(stderr, "[tinkerglass] Falcon: reset defaults commit %s failed: %s\n", path, strerror(errno));
        unlink(tmp);
        return 1;
    }
    status_write("blue", "Optimal defaults restored",
                 "ch 149 10 MHz | AGC on (-5 dB) | auto ant", "Falcon");
    fprintf(stderr, "[tinkerglass] Falcon: optimal defaults written to %s\n", path);
    return 0;
}

static int one_of(const char *v, const char *const *opts, size_t n)
{
    for (size_t i = 0; i < n; i++) if (strcmp(v, opts[i]) == 0) return 1;
    return 0;
}

static void settings_load(falcon_settings_t *s)
{
    const char *path = getenv("TG_CONFIG_FILE");
    if (!path || !*path) return;
    FILE *f = fopen(path, "r");
    if (!f) return;
    static const char *const kPresets[] = { "racing", "balanced", "detail", "long_range",
                                            "g3_sdr", "g3_sdr_1080", "g3_sdr_1080p100",
                                            "g3_sdr_1080p100_hq", "g3_sdr_1080p90",
                                            "g3_sdr_race", "g3_sdr_lr" };
    static const char *const kSources[] = { "usb_bulk", "tcp_bridge", "flc_replay", "rtl8812au", "sparrow2_sdr", "usb_bridge" };
    static const char *const kEngines[] = { "auto", "dsp", "legacy" };
    static const char *const kSides[] = { "foldout", "forehead" };
    char line[256];
    while (fgets(line, sizeof line, f)) {
        char *nl = strpbrk(line, "\r\n");
        if (nl) *nl = 0;
        char *eq = strchr(line, '=');
        if (!eq) continue;
        *eq = 0;
        const char *k = line, *v = eq + 1;
        if (strcmp(k, "channel") == 0) {
            char *end = NULL;
            long c = strtol(v, &end, 10);
            if (end && *end == 0 && c >= 36 && c <= 165) s->channel = (int)c;
        } else if (strcmp(k, "bw_mhz") == 0) {
            if (strcmp(v, "10") == 0) s->bw_mhz = 10;
            else if (strcmp(v, "20") == 0) s->bw_mhz = 20;
        } else if (strcmp(k, "sdr_agc") == 0) {
            char *end = NULL;
            long a = strtol(v, &end, 10);
            if (end && (end == v || *end == 0 || strcmp(end, ".0") == 0)) {
                s->sdr_agc = (a != 0);
            } else {
                s->sdr_agc = (strcmp(v, "false") != 0 && strcmp(v, "off") != 0);
            }
        } else if (strcmp(k, "sdr_gain_db") == 0) {
            char *end = NULL;
            long g = strtol(v, &end, 10);
            if (end && *end == 0 && g >= -40 && g <= 40) s->sdr_gain_db = (int)g;
        } else if (strcmp(k, "sdr_ant") == 0) {
            char *end = NULL;
            long a = strtol(v, &end, 10);
            if (end && *end == 0 && a >= -1 && a <= 3) s->sdr_ant = (int)a;
        } else if (strcmp(k, "sdr_engine") == 0) {
            if (one_of(v, kEngines, sizeof kEngines / sizeof kEngines[0]))
                snprintf(s->sdr_engine, sizeof s->sdr_engine, "%s", v);
        } else if (strcmp(k, "ant_sides") == 0) {
            if (one_of(v, kSides, sizeof kSides / sizeof kSides[0]))
                snprintf(s->ant_sides, sizeof s->ant_sides, "%s", v);
        } else if (strcmp(k, "preset") == 0) {
            if (one_of(v, kPresets, sizeof kPresets / sizeof kPresets[0]))
                snprintf(s->preset, sizeof s->preset, "%s", v);
        } else if (strcmp(k, "osd_enabled") == 0) {
            s->osd_enabled = (strcmp(v, "0") != 0 && strcmp(v, "false") != 0 && strcmp(v, "off") != 0);
        } else if (strcmp(k, "osd_diag") == 0) {
            char *end = NULL;
            long d = strtol(v, &end, 10);
            if (end && (end == v || *end == 0 || strcmp(end, ".0") == 0)) {
                s->osd_diag = (d != 0);
            } else {
                s->osd_diag = (strcmp(v, "false") != 0 && strcmp(v, "off") != 0);
            }
        } else if (strcmp(k, "rx_source") == 0) {
            if (one_of(v, kSources, sizeof kSources / sizeof kSources[0])) {
                if (strcmp(v, "usb_bridge") == 0) snprintf(s->rx_source, sizeof s->rx_source, "usb_bulk");
                else snprintf(s->rx_source, sizeof s->rx_source, "%s", v);
            }
        }
    }
    fclose(f);
}

/* ---- signals --------------------------------------------------------------- */
static void on_signal(int sig) { (void)sig; g_exit = 1; }

static void on_crash(int sig)
{
    const char *lease = falcon_gui_lease_path();
    if (lease) unlink(lease);
    if (g_ready_path[0]) unlink(g_ready_path);
    signal(sig, SIG_DFL);
    raise(sig);
}

/* ---- transport selection --------------------------------------------------- */
typedef struct {
    const falcon_rx_transport_ops_t *ops;
    falcon_rx_transport_t tr;
    falcon_rx_transport_opts_t topts;
    char capture_path[512];
    int is_demo;
    int opened;
} transport_sel_t;

static int is_demo_name(const char *path)
{
    const char *base = strrchr(path, '/');
    base = base ? base + 1 : path;
    return strcmp(base, "demo.flc") == 0;
}

static void resolve_flc_source(const char *opt_file, int opt_loop, transport_sel_t *sel)
{
    int demo = 0;
    if (opt_file && *opt_file) {
        snprintf(sel->capture_path, sizeof sel->capture_path, "%s", opt_file);
        demo = is_demo_name(opt_file);
    } else {
        char cand[512];
        run_path(cand, sizeof cand, "demo.flc");
        if (access(cand, R_OK) == 0) {
            snprintf(sel->capture_path, sizeof sel->capture_path, "%s", cand);
            demo = 1;
        } else {
            const char *dd = getenv("TG_DATA_DIR");
            if (dd && *dd) {
                snprintf(cand, sizeof cand, "%s/demo.flc", dd);
                if (access(cand, R_OK) == 0) {
                    snprintf(sel->capture_path, sizeof sel->capture_path, "%s", cand);
                    demo = 1;
                }
            }
        }
        if (!demo) {
            const char *dd = getenv("TG_DATA_DIR");
            if (dd && *dd) snprintf(sel->capture_path, sizeof sel->capture_path, "%s/%s", dd, TG_FALCON_CAPTURE_FILE);
            else run_path(sel->capture_path, sizeof sel->capture_path, TG_FALCON_CAPTURE_FILE);
        }
    }
    sel->is_demo = demo;
    sel->topts.source = sel->capture_path;
    sel->topts.loop = opt_loop || demo;
}

static int open_transport(const char *tname, const char *opt_file, int opt_port, int opt_bind_all,
                          int opt_loop, int channel, int bw_mhz, int agc_en, int gain_db, int ant_sel,
                          const char *sdr_engine, const char *ant_sides,
                          transport_sel_t *sel)
{
    memset(sel, 0, sizeof *sel);
    const falcon_rx_transport_ops_t *ops = falcon_rx_transport_find(tname);
    if (!ops) { errno = EINVAL; return -1; }
    sel->ops = ops;
    if (strcmp(ops->name, "flc_replay") == 0) {
        resolve_flc_source(opt_file, opt_loop, sel);
    } else if (strcmp(ops->name, "tcp_bridge") == 0) {
        sel->topts.port = opt_port >= 0 ? opt_port : TG_FALCON_TCP_PORT;
        sel->topts.bind_all = opt_bind_all;
    } else if (strcmp(ops->name, "sparrow2_sdr") == 0) {
        sel->topts.channel = channel;
        sel->topts.bw_mhz = bw_mhz;
        sel->topts.agc_en = agc_en;
        sel->topts.agc_set = 1;
        sel->topts.gain_db = gain_db;
        sel->topts.gain_set = 1;
        sel->topts.ant_sel = ant_sel;
        sel->topts.ant_set = 1;
        sel->topts.sdr_engine = (sdr_engine && *sdr_engine) ? sdr_engine : "auto";
        sel->topts.ant_sides = (ant_sides && *ant_sides) ? ant_sides : "foldout";
        if (opt_file && *opt_file) sel->topts.source = opt_file;
    }
    if (falcon_rx_transport_open(&sel->tr, ops, &sel->topts) != 0) {
        int e = errno ? errno : EIO;
        errno = e;
        return -1;
    }
    sel->is_demo = sel->is_demo && sel->topts.loop;
    sel->opened = 1;
    return 0;
}

static void close_transport(transport_sel_t *sel)
{
    if (sel->opened) {
        falcon_rx_transport_close(&sel->tr);
        sel->opened = 0;
    }
}

/* ---- receiver state -------------------------------------------------------- */
typedef struct {
    falcon_video_out_t *vout;
    falcon_rx_transport_t *tr;
    falcon_core_t *core;
    int opt_null;
    int opt_w;
    int opt_h;
    int vout_w;
    int vout_h;
    int vout_failed;
    int stream_rejected;
    int res_changed;
    int was_live;
    char alert_title[64];
    char alert_msg[128];
    uint64_t last_hw_errors;
    uint32_t consec_decode_errors;
    uint32_t last_rejected_w;
    uint32_t last_rejected_h;
    falcon_telemetry_t telem;
    falcon_telemetry_t last_logged_telem;
    int have_telem;
    int have_logged_telem;
    uint64_t last_telem_log_ms;
    uint32_t telemetry_seen;
    uint32_t submit_failures;
    falcon_pts_state_t pts_state;
    uint64_t au_count;
    uint64_t last_au_ms;
    uint64_t gap_log_last_ms;
    uint64_t gap_prev_dropped;
    uint64_t gap_prev_s2a_skip;
    uint64_t gap_prev_fcs_bad;
    uint64_t gap_prev_disp_push;
    uint64_t last_hw_recoveries;
    float dec_fps;              /* decoded video AU rate, refreshed on the 5 Hz HUD tick */
    uint64_t dec_fps_ms;
    uint64_t dec_fps_au0;
    falcon_au_worker_t au_worker;
    volatile int worker_relock_req;
} app_t;

static void au_submit_worker_cb(void *user, const uint8_t *au, size_t len,
                                int idr, uint64_t pts_us)
{
    app_t *a = (app_t *)user;
    int sub_rc = falcon_video_out_submit(a->vout, au, len, idr, pts_us);
    uint64_t rec = falcon_video_out_recoveries(a->vout);
    int recovered_now = 0;
    if (rec > a->last_hw_recoveries) {
        a->last_hw_recoveries = rec;
        recovered_now = 1;
        vlog("video: VC8000D recovered after stall (#%llu) -> requesting IDR re-lock",
             (unsigned long long)rec);
        __atomic_store_n(&a->worker_relock_req, 1, __ATOMIC_RELEASE);
        a->consec_decode_errors = 0;
    }
    if (sub_rc != 0) {
        if (a->submit_failures++ < 5)
            vlog("video: access unit submit failed (len %zu, idr %d)", len, idr);
        if (!recovered_now) a->consec_decode_errors++;
    } else {
        uint64_t hwe = falcon_video_out_errors(a->vout);
        if (hwe > a->last_hw_errors) {
            a->last_hw_errors = hwe;
            a->consec_decode_errors++;
        } else {
            a->consec_decode_errors = 0;
        }
    }
    if (a->consec_decode_errors >= FALCON_MAX_CONSEC_DEC_ERR) {
        vlog("video: %u consecutive decode errors -> requesting IDR re-lock", a->consec_decode_errors);
        a->consec_decode_errors = 0;
        __atomic_store_n(&a->worker_relock_req, 1, __ATOMIC_RELEASE);
    }
}

static void on_au(const uint8_t *au, size_t len, int idr, uint32_t ts_ms, void *user)
{
    app_t *a = (app_t *)user;

    /* Extract exact dimensions from H.265 SPS (current AU, else cached SPS). */
    falcon_h265_sps_info_t sps;
    int have_sps = (falcon_h265_find_and_parse_sps(au, len, &sps) == 0);
    if (!have_sps && a->core) {
        const uint8_t *csps = NULL;
        size_t csps_len = 0;
        if (falcon_core_get_sps(a->core, &csps, &csps_len))
            have_sps = (falcon_h265_find_and_parse_sps(csps, csps_len, &sps) == 0);
    }

    if (have_sps) {
        /* 1) Mid-session resolution change: never call unsafe VC8000D teardown on 01.00.1600. */
        if (a->vout && (sps.width != (uint32_t)a->vout_w || sps.height != (uint32_t)a->vout_h)) {
            if (!a->res_changed) {
                a->res_changed = 1;
                snprintf(a->alert_title, sizeof a->alert_title, "Stream Resolution Changed");
                snprintf(a->alert_msg, sizeof a->alert_msg,
                         "Stream changed to %ux%u -- press Back & reopen Falcon",
                         sps.width, sps.height);
                vlog("video: %s (open decoder is %dx%d; halting submission)",
                     a->alert_msg, a->vout_w, a->vout_h);
            }
            return;
        }
        /* 2) Panel safety gate: VIDEO0 has no scaler (1920x1080 panel max). */
        if (sps.width == 0 || sps.height == 0 ||
            sps.width > TG_FALCON_PANEL_W || sps.height > TG_FALCON_PANEL_H) {
            if (!a->stream_rejected || a->last_rejected_w != sps.width || a->last_rejected_h != sps.height) {
                a->stream_rejected = 1;
                a->last_rejected_w = sps.width;
                a->last_rejected_h = sps.height;
                snprintf(a->alert_title, sizeof a->alert_title, "Unsupported Stream Size");
                snprintf(a->alert_msg, sizeof a->alert_msg,
                         "Stream %ux%u exceeds 1080p panel (use Racing / Balanced / G3 SDR)",
                         sps.width, sps.height);
                vlog("video: %s", a->alert_msg);
            }
            return;
        }
        /* 3) Lazy first open using exact SPS dimensions (or explicit -s WxH override). */
        if (!a->vout && !a->vout_failed) {
            int open_w = (a->opt_w > 0 && a->opt_h > 0) ? a->opt_w : (int)sps.width;
            int open_h = (a->opt_w > 0 && a->opt_h > 0) ? a->opt_h : (int)sps.height;
            if (open_w > TG_FALCON_PANEL_W || open_h > TG_FALCON_PANEL_H) {
                a->stream_rejected = 1;
                snprintf(a->alert_title, sizeof a->alert_title, "Unsupported Stream Size");
                snprintf(a->alert_msg, sizeof a->alert_msg,
                         "Stream %dx%d exceeds 1080p panel (use Racing / Balanced / G3 SDR)",
                         open_w, open_h);
                vlog("video: %s", a->alert_msg);
                return;
            }
            char verr[160] = "";
            a->vout = falcon_video_out_open(open_w, open_h, TG_FALCON_HW_FRAMES, a->opt_null, verr, sizeof verr);
            if (!a->vout) {
                a->vout_failed = 1;
                snprintf(a->alert_title, sizeof a->alert_title, "Video Output Unavailable");
                snprintf(a->alert_msg, sizeof a->alert_msg, "%.127s", verr[0] ? verr : "VIDEO0 / VC8000D open failed");
                vlog("video: %s", a->alert_msg);
                return;
            }
            a->vout_w = open_w;
            a->vout_h = open_h;
            if (falcon_au_worker_start(&a->au_worker, au_submit_worker_cb, a) != 0) {
                vlog("video: AU worker start failed -> falling back to direct submit");
            }
            a->stream_rejected = 0;
            a->alert_title[0] = 0;
            a->alert_msg[0] = 0;
            int off_x = ((TG_FALCON_PANEL_W - open_w) / 2) & ~1;
            int off_y = ((TG_FALCON_PANEL_H - open_h) / 2) & ~1;
            vlog("video: opened %s %dx%d from SPS (1:1 centred +%d+%d)",
                 falcon_video_out_is_mock(a->vout) ? "mock sink" : "VIDEO0+VC8000D",
                 open_w, open_h, off_x, off_y);
        }
    } else if (!a->vout) {
        /* Wait for an AU with SPS before opening VC8000D. */
        return;
    }

    if (a->res_changed || a->stream_rejected || a->vout_failed || !a->vout) return;

    if (__atomic_exchange_n(&a->worker_relock_req, 0, __ATOMIC_ACQ_REL) && a->core) {
        falcon_core_request_idr_relock(a->core);
    }

    uint64_t au_now_ms = now_ms();
    if (a->last_au_ms > 0u && au_now_ms > a->last_au_ms) {
        uint64_t gap_ms = au_now_ms - a->last_au_ms;
        if (gap_ms > 80u && (a->gap_log_last_ms == 0u || au_now_ms >= a->gap_log_last_ms + 1000u)) {
            const falcon_stats_t *fs_g = a->core ? falcon_core_stats(a->core) : NULL;
            uint64_t cur_drop = fs_g ? fs_g->video_dropped : 0u;
            falcon_rx_transport_diag_t dg_g;
            memset(&dg_g, 0, sizeof dg_g);
            if (a->tr) falcon_rx_transport_get_diag(a->tr, &dg_g);
            falcon_hw_stats_t hs_g;
            memset(&hs_g, 0, sizeof hs_g);
            if (a->vout) falcon_video_out_hw_stats(a->vout, &hs_g);
            vlog("au_gap: %llums dropped=+%llu s2a_skip=+%llu fcs_bad=+%llu disp_push=+%llu gain=%ddB",
                 (unsigned long long)gap_ms,
                 (unsigned long long)(cur_drop - a->gap_prev_dropped),
                 (unsigned long long)(dg_g.s2a_skip - a->gap_prev_s2a_skip),
                 (unsigned long long)(dg_g.fcs_bad - a->gap_prev_fcs_bad),
                 (unsigned long long)(hs_g.disp_push - a->gap_prev_disp_push),
                 dg_g.gain_db);
            a->gap_log_last_ms = au_now_ms;
            a->gap_prev_dropped = cur_drop;
            a->gap_prev_s2a_skip = dg_g.s2a_skip;
            a->gap_prev_fcs_bad = dg_g.fcs_bad;
            a->gap_prev_disp_push = hs_g.disp_push;
        }
    }
    a->au_count++;
    a->last_au_ms = au_now_ms;
    a->was_live = 1;

    uint64_t pts_us = falcon_pts_next_us(&a->pts_state, ts_ms);
    if (a->au_worker.started) {
        int req_relock = 0;
        if (falcon_au_worker_enqueue(&a->au_worker, au, len, idr, pts_us, &req_relock) != 0) {
            if (a->submit_failures++ < 5)
                vlog("video: AU worker enqueue failed (len %zu, idr %d)", len, idr);
        } else if (req_relock && a->core) {
            vlog("video: AU worker queue overflow (drops=%llu) -> requesting single IDR re-lock",
                 (unsigned long long)falcon_au_worker_drops(&a->au_worker));
            falcon_core_request_idr_relock(a->core);
        }
    } else {
        au_submit_worker_cb(a, au, len, idr, pts_us);
        if (__atomic_exchange_n(&a->worker_relock_req, 0, __ATOMIC_ACQ_REL) && a->core) {
            falcon_core_request_idr_relock(a->core);
        }
    }
}

static void on_telemetry(const falcon_telemetry_t *t, void *user)
{
    app_t *a = (app_t *)user;
    a->telem = *t;
    a->have_telem = 1;
    a->telemetry_seen++;
    uint64_t now = now_ms();
    int state_changed = !a->have_logged_telem ||
                        t->channel != a->last_logged_telem.channel ||
                        t->bw_mhz != a->last_logged_telem.bw_mhz ||
                        t->rf_state != a->last_logged_telem.rf_state ||
                        t->rollback_cnt != a->last_logged_telem.rollback_cnt;
    if (a->telemetry_seen == 1 || state_changed || now - a->last_telem_log_ms >= FALCON_TELEM_LOG_MS) {
        a->last_telem_log_ms = now;
        a->last_logged_telem = *t;
        a->have_logged_telem = 1;
        vlog("TLM2 ch=%u bw=%uMHz mcs=%u txp=%u temp=%.1fC fps=%.1f rf=%s(%u) vbat=%udV %ukbps uptime=%us rollback=%u",
             t->channel, t->bw_mhz, t->mcs, t->tx_power, t->soc_temp_c_x10 / 10.0, t->fps_x10 / 10.0,
             falcon_telemetry_rf_state_name(t->rf_state), t->rf_state, t->vbat_dv,
             t->bitrate_kbps, t->uptime_s, t->rollback_cnt);
    }
}

static void on_osd(const falcon_osd_t *osd, void *user)
{
    (void)osd;
    (void)user;
}

static void status_streaming(app_t *a, const falcon_settings_t *s, const transport_sel_t *sel)
{
    char value[96], detail[96];
    if (a->res_changed || a->stream_rejected || a->vout_failed) {
        status_write("amber", a->alert_title[0] ? a->alert_title : "Video alert",
                     a->alert_msg, "Falcon");
        return;
    }
    if (a->was_live && a->have_telem) {
        const falcon_telemetry_t *t = &a->telem;
        snprintf(value, sizeof value, "%.1f fps, %u kbps", t->fps_x10 / 10.0, t->bitrate_kbps);
        snprintf(detail, sizeof detail, "ch %u %u MHz | %s | VTX %.1f C",
                 t->channel ? t->channel : (unsigned)s->channel,
                 t->bw_mhz ? t->bw_mhz : (unsigned)s->bw_mhz,
                 falcon_telemetry_rf_state_name(t->rf_state), t->soc_temp_c_x10 / 10.0);
        status_write("green", value, detail, "Falcon");
    } else if (a->was_live) {
        snprintf(value, sizeof value, "Streaming %dx%d", a->vout_w, a->vout_h);
        snprintf(detail, sizeof detail, "ch %d %d MHz | %s", s->channel, s->bw_mhz, s->rx_source);
        status_write("green", value, detail, "Falcon");
    } else {
        status_write("blue", "Waiting for signal",
                     sel && sel->tr.status[0] ? sel->tr.status : s->rx_source, "Falcon");
    }
}

/* ---- HUD publication ------------------------------------------------------- */
static int hud_publish_state(falcon_hud_t *hud, app_t *app, const falcon_settings_t *s,
                             const transport_sel_t *sel, int forced_live)
{
    if (!hud) return 0;
    falcon_hud_frame_t f;
    memset(&f, 0, sizeof f);
    uint64_t t = now_ms();
    int alert = app->res_changed || app->stream_rejected || app->vout_failed;
    int live = !alert && (forced_live ||
               (app->au_count > 0 && t >= app->last_au_ms && t - app->last_au_ms <= FALCON_IDLE_AFTER_MS));
    f.live = live;
    f.alert = alert;
    f.osd_enabled = s->osd_enabled;
    f.osd_diag = s->osd_diag;
    if (app->dec_fps_ms == 0) {
        app->dec_fps_ms = t;
        app->dec_fps_au0 = app->au_count;
    } else if (t >= app->dec_fps_ms + 1000u) {
        uint64_t dt = t - app->dec_fps_ms;
        uint64_t da = app->au_count - app->dec_fps_au0;
        app->dec_fps = dt > 0u ? (float)((double)da * 1000.0 / (double)dt) : 0.0f;
        app->dec_fps_ms = t;
        app->dec_fps_au0 = app->au_count;
    }
    f.dec_fps = app->dec_fps;
    if (app->vout_w > 0 && app->vout_h > 0)
        snprintf(f.res, sizeof f.res, "%dx%d", app->vout_w, app->vout_h);
    else if (app->opt_w > 0 && app->opt_h > 0)
        snprintf(f.res, sizeof f.res, "%dx%d", app->opt_w, app->opt_h);
    falcon_rx_transport_diag_t dg;
    falcon_rx_transport_get_diag((falcon_rx_transport_t *)&sel->tr, &dg);
    f.p95_ms = (float)dg.p95_ms;
    f.fcs_pct = (float)dg.fcs_ok_pct;
    f.mrc_retries = (unsigned)dg.mrc_retries;
    f.mrc_recovered = (unsigned)dg.mrc_recovered;
    f.clip = dg.clip;
    f.gain_db = dg.gain_db;
    f.agc_en = dg.agc_en;
    memcpy(f.ant_pwr, dg.ant_pwr, sizeof f.ant_pwr);
    f.nf_pwr = dg.nf_pwr;
    f.ant_mask = dg.ant_mask;
    f.active_ant = dg.active_ant;
    f.ant_sides = dg.ant_sides;
    f.ant_valid = dg.ant_valid;
    unsigned rx_drops = (unsigned)(dg.ring_drop + dg.reorder_drop);
    const falcon_stats_t *fs = app->core ? falcon_core_stats(app->core) : NULL;
    if (fs) {
        uint64_t total = fs->video_blocks + fs->video_dropped;
        uint64_t permille = total ? (fs->video_dropped * 1000u) / total : 0;
        if (permille > 1000u) permille = 1000u;
        f.loss_permille = (unsigned)permille;
    }
    if (app->have_telem) {
        const falcon_telemetry_t *tm = &app->telem;
        f.have_telem = 1;
        f.fps = tm->fps_x10 / 10.0f;
        f.vtx_temp_c = tm->soc_temp_c_x10 / 10.0f;
        f.channel = tm->channel ? tm->channel : (unsigned)s->channel;
        f.bw_mhz = tm->bw_mhz ? tm->bw_mhz : (unsigned)s->bw_mhz;
        f.rf_state = tm->rf_state;
        f.mcs = tm->mcs;
        f.kbps = tm->bitrate_kbps;
        f.drops = (unsigned)tm->waybeam_drop_cnt + rx_drops;
    } else {
        f.channel = (unsigned)s->channel;
        f.bw_mhz = (unsigned)s->bw_mhz;
        f.rf_state = 0xFFu;
        f.drops = rx_drops;
    }
    if (alert) {
        snprintf(f.title, sizeof f.title, "%s", app->alert_title[0] ? app->alert_title : "Falcon Alert");
        snprintf(f.detail, sizeof f.detail, "%s", app->alert_msg);
    } else if (sel->ops) {
        if (strcmp(sel->ops->name, "tcp_bridge") == 0)
            snprintf(f.detail, sizeof f.detail, "tcp_bridge :%d  |  waiting for stream", sel->tr.bound_port);
        else if (strcmp(sel->ops->name, "usb_bulk") == 0)
            snprintf(f.detail, sizeof f.detail, "usb_bulk  |  %.110s",
                     sel->tr.status[0] ? sel->tr.status : "Waiting for USB host...");
        else if (strcmp(sel->ops->name, "flc_replay") == 0)
            snprintf(f.detail, sizeof f.detail, "flc_replay  |  %.108s",
                     sel->is_demo ? "demo loop" : sel->capture_path);
        else if (strcmp(sel->ops->name, "sparrow2_sdr") == 0)
            snprintf(f.detail, sizeof f.detail, "sparrow2_sdr  |  ch %d %d MHz  |  %.72s",
                     s->channel, s->bw_mhz,
                     sel->tr.status[0] ? sel->tr.status : "waiting for Falcon VTX");
        else
            snprintf(f.detail, sizeof f.detail, "%.20s  |  %.80s", sel->ops->name, s->rx_source);
    }
    if (app->core) {
        const falcon_osd_t *osd = falcon_core_osd(app->core);
        if (osd) memcpy(f.osd, osd->display, sizeof f.osd);
    }
    return falcon_hud_publish(hud, &f);
}

static void usage(const char *a0)
{
    fprintf(stderr,
        "usage: %s [options]\n"
        "  -t NAME   transport: usb_bulk | tcp_bridge | flc_replay | devourer_usb | sparrow2_sdr\n"
        "            (default: from rx_source setting: usb_bulk)\n"
        "  -f FILE   .flc capture for flc_replay (default $TG_RUN_DIR/demo.flc if present, else $TG_DATA_DIR/%s)\n"
        "  -p PORT   listen on TCP 127.0.0.1:PORT and use tcp_bridge (0 = any free port)\n"
        "  -A        with tcp_bridge: listen on all interfaces instead of loopback\n"
        "  -L        flc_replay: loop the capture (automatic for demo.flc)\n"
        "  -r        flc_replay: pace packets by capture timestamps (always on for device builds)\n"
        "  -s WxH    override decoder size (default: auto-detected from H.265 SPS, max 1920x1080)\n"
        "  -N        null video sink (mock decoder; verify the pipeline without VIDEO0)\n"
        "  -b        exit on Back key (yields while Tinkerglass UI is busy)\n"
        "  -1        tcp_bridge: exit after the first client disconnects\n"
        "  -l FILE   log file (default $TG_RUN_DIR/%s; '-' = none)\n"
        "  --reset-defaults  write optimal G3 SDR defaults to $TG_CONFIG_FILE and exit\n",
        a0, TG_FALCON_CAPTURE_FILE, TG_FALCON_LOG_FILE);
}

int main(int argc, char **argv)
{
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--reset-defaults") == 0) {
            return reset_optimal_defaults();
        }
    }
    const char *opt_transport = NULL, *opt_file = NULL, *opt_log = NULL;
    int opt_port = -1, opt_bind_all = 0, opt_back = 0, opt_null = 0, opt_once = 0, opt_loop = 0;
    int opt_realtime = 0, opt_w = 0, opt_h = 0;
    (void)opt_realtime;
    int o;
    while ((o = getopt(argc, argv, "t:f:p:ALrs:1Nbl:h")) != -1) {
        switch (o) {
        case 't': opt_transport = optarg; break;
        case 'f': opt_file = optarg; break;
        case 'p':
            opt_port = atoi(optarg);
            if (opt_port < 0 || opt_port > 65535) { usage(argv[0]); return 2; }
            break;
        case 'A': opt_bind_all = 1; break;
        case 'L': opt_loop = 1; break;
        case 'r': opt_realtime = 1; break;
        case 's':
            if (sscanf(optarg, "%dx%d", &opt_w, &opt_h) != 2 || opt_w <= 0 || opt_h <= 0) {
                usage(argv[0]);
                return 2;
            }
            break;
        case '1': opt_once = 1; break;
        case 'N': opt_null = 1; break;
        case 'b': opt_back = 1; break;
        case 'l': opt_log = optarg; break;
        case 'h': usage(argv[0]); return 0;
        default: usage(argv[0]); return 2;
        }
    }

    if (take_over() < 0) {
        fprintf(stderr, "[tinkerglass] Falcon: another falcon_rx did not exit; giving up\n");
        return 1;
    }

    if (opt_log && strcmp(opt_log, "-") == 0) {
        g_log_path[0] = 0;
        g_ring_log_enabled = 0;
    } else if (opt_log) {
        snprintf(g_log_path, sizeof g_log_path, "%s", opt_log);
        archive_previous_log(g_log_path);
        g_log = fopen(g_log_path, "w");
        g_ring_log_enabled = 1;
    } else {
        run_path(g_log_path, sizeof g_log_path, TG_FALCON_LOG_FILE);
        archive_previous_log(g_log_path);
        g_log = fopen(g_log_path, "w");
        g_ring_log_enabled = 1;
    }

    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_signal;
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGINT, &sa, NULL);
    struct sigaction cur;
    if (sigaction(SIGHUP, NULL, &cur) == 0 && cur.sa_handler != SIG_IGN) sigaction(SIGHUP, &sa, NULL);
    signal(SIGPIPE, SIG_IGN);

#if defined(__ANDROID__)
    {
        /* OpenOFDM PR #24: keep main/video/HUD loop off USB (Core 2) and OFDM workers (Cores 1/3). */
        cpu_set_t cs;
        CPU_ZERO(&cs);
        CPU_SET(0, &cs);
        (void)sched_setaffinity(0, sizeof cs, &cs);
    }
#endif
    signal(SIGSEGV, on_crash);
    signal(SIGBUS, on_crash);
    signal(SIGABRT, on_crash);
    signal(SIGILL, on_crash);

    falcon_settings_t st;
    settings_defaults(&st);
    settings_load(&st);

    const char *tname = opt_transport;
    if (!tname && opt_port >= 0) tname = "tcp_bridge";
    if (!tname) tname = falcon_rx_transport_name_for_source(st.rx_source);
    if (!tname) {
        vlog("Falcon: unknown rx_source '%s'", st.rx_source);
        status_write("red", "Bad receiver source", st.rx_source, "Falcon");
        return 2;
    }

    vlog("falcon_rx starting: transport=%s preset=%s ch=%d bw=%dMHz agc=%d gain=%ddB ant=%d engine=%s sides=%s osd=%d diag=%d video=auto(SPS,<=%dx%d)",
         tname, st.preset, st.channel, st.bw_mhz, st.sdr_agc, st.sdr_gain_db, st.sdr_ant,
         st.sdr_engine, st.ant_sides, st.osd_enabled, st.osd_diag,
         TG_FALCON_PANEL_W, TG_FALCON_PANEL_H);
    vlog("settings: active channel=%d bw_mhz=%d sdr_agc=%d sdr_gain_db=%d sdr_ant=%d sdr_engine=%s ant_sides=%s preset=%s osd_enabled=%d osd_diag=%d rx_source=%s",
         st.channel, st.bw_mhz, st.sdr_agc, st.sdr_gain_db, st.sdr_ant,
         st.sdr_engine, st.ant_sides, st.preset, st.osd_enabled, st.osd_diag, st.rx_source);

    transport_sel_t sel;
    if (open_transport(tname, opt_file, opt_port, opt_bind_all, opt_loop,
                       st.channel, st.bw_mhz, st.sdr_agc, st.sdr_gain_db, st.sdr_ant,
                       st.sdr_engine, st.ant_sides, &sel) != 0) {
        vlog("%s unavailable: %s%s%s", tname, strerror(errno),
             sel.tr.status[0] ? " | " : "", sel.tr.status);
        status_write("amber", "Receiver unavailable", strerror(errno), "Falcon");
        return 2;
    }
    const falcon_rx_transport_ops_t *ops = sel.ops;
    vlog("%s", sel.tr.status);
    ready_write(sel.tr.bound_port);

    int lease = 0;
    if (!opt_null) {
        if (falcon_gui_lease_begin_ex(255, "158") == 0) {
            lease = 1;
            vlog("GUI lease active at alpha 255 (overlay card visible; Back claimed; lease %s)",
                 falcon_gui_lease_path() ? falcon_gui_lease_path() : "");
        } else {
            vlog("core.display did not grant the GUI lease (are the mods running?): VIDEO0 output unavailable");
            status_write("red", "core.display missing", "The mods must be running", "Falcon");
            close_transport(&sel);
            ready_remove();
            return 1;
        }
    }

    app_t app;
    memset(&app, 0, sizeof app);
    app.tr = &sel.tr;
    app.opt_null = opt_null;
    app.opt_w = opt_w;
    app.opt_h = opt_h;

    falcon_core_cfg_t ccfg;
    memset(&ccfg, 0, sizeof ccfg);
    ccfg.on_au = on_au;
    ccfg.on_telemetry = on_telemetry;
    ccfg.on_osd = on_osd;
    ccfg.user = &app;
    app.core = falcon_core_create(&ccfg);
    uint8_t *pkt = (uint8_t *)malloc(FALCON_RX_MAX_PACKET);
    if (!app.core || !pkt) {
        vlog("out of memory");
        if (lease) falcon_gui_lease_end();
        close_transport(&sel);
        ready_remove();
        free(pkt);
        falcon_core_destroy(app.core);
        return 1;
    }

    falcon_hud_t *hud = falcon_hud_create();
    if (hud) vlog("HUD overlay card: %s (tg_popup overlay, %dx%d at %d,%d)",
                  falcon_hud_path(hud), FALCON_HUD_W, FALCON_HUD_H, FALCON_HUD_X, FALCON_HUD_Y);
    else vlog("HUD overlay unavailable: %s", strerror(errno));

    if (opt_back && falcon_key_start(&g_exit) != 0) vlog("keys: Back watcher unavailable");

    if (strcmp(ops->name, "tcp_bridge") == 0) {
        char detail[96];
        snprintf(detail, sizeof detail, "listening on port %d", sel.tr.bound_port);
        status_write("blue", "Ready, waiting for a bridge", detail, "Falcon");
    } else if (strcmp(ops->name, "usb_bulk") == 0) {
        status_write("blue", "Waiting for USB host", sel.tr.status, "Falcon");
    } else if (strcmp(ops->name, "flc_replay") == 0) {
        status_write("blue", "Replaying capture", sel.capture_path, "Falcon");
    } else if (strcmp(ops->name, "sparrow2_sdr") == 0) {
        status_write("blue", "Sparrow2 SDR active", sel.tr.status, "Falcon");
    }

    uint64_t last_hud_ms = 0;
    (void)hud_publish_state(hud, &app, &st, &sel, 0);

    int rc = 0;
    uint64_t rt_wall0 = now_ms();
    uint32_t rt_ts0 = 0, last_ts = 0;
    int have_ts = 0;
    uint64_t last_session_id = sel.tr.session_id;
    uint64_t last_status_ms = now_ms();
    uint64_t last_stats_ms = now_ms();
    uint64_t last_cfg_poll_ms = now_ms();
    falcon_wd_t wd;
    falcon_wd_init(&wd, now_ms(), 0u);
    const char *cfg_path = getenv("TG_CONFIG_FILE");
    struct stat cfg_st;
    int cfg_have = 0;
    if (cfg_path && *cfg_path && stat(cfg_path, &cfg_st) == 0) cfg_have = 1;

    while (!g_exit) {
        size_t len = 0;
        uint32_t ts = 0;
        int r = falcon_rx_transport_read(&sel.tr, pkt, FALCON_RX_MAX_PACKET, &len, &ts, 100);
        int keep_going = 1;

        if (sel.tr.session_id != last_session_id) {
            last_session_id = sel.tr.session_id;
            vlog("transport: new session %llu (%s) -> resetting streams & awaiting IDR",
                 (unsigned long long)last_session_id, sel.tr.status);
            falcon_core_reset_streams(app.core);
            const falcon_stats_t *fs_ses = falcon_core_stats(app.core);
            falcon_wd_reset_window(&wd, now_ms(), app.au_count,
                                   fs_ses ? fs_ses->video_subblocks_valid : 0u);
            have_ts = 0;
        }

        if (r == 1) {
            int is_flc = (strcmp(ops->name, "flc_replay") == 0);
#if defined(TG_HOST)
            int pace = is_flc && (opt_realtime || sel.is_demo);
#else
            /* Device thermal guard: always pace flc_replay by timestamps on Goggles 3. */
            int pace = is_flc;
#endif
            if (!have_ts || ts < last_ts || (ts - last_ts) > FALCON_RT_JUMP_CLAMP_MS) {
                if (pace && have_ts && ts < last_ts) {
                    /* Loop restart: small floor sleep prevents busy loop on tiny captures. */
                    sleep_interruptible_ms(16u);
                }
                have_ts = 1;
                rt_ts0 = ts;
                rt_wall0 = now_ms();
            }
            int had_vout = (app.vout != NULL);
            falcon_core_feed_packet(app.core, pkt, len, ts);
            if (!had_vout && app.vout != NULL) {
                /* Lazy VIDEO0/VC8000D open blocks ~165 ms: re-anchor pacing so we do not burst. */
                rt_ts0 = ts;
                rt_wall0 = now_ms();
            }
            last_ts = ts;
            if (pace && ts >= rt_ts0) {
                uint64_t delta = (uint64_t)(ts - rt_ts0);
                uint64_t target = rt_wall0 + delta;
                uint64_t now = now_ms();
                if (target > now) {
                    uint64_t wait = target - now;
                    if (wait > FALCON_RT_JUMP_CLAMP_MS) wait = FALCON_RT_JUMP_CLAMP_MS;
                    sleep_interruptible_ms(wait);
                }
            }
        } else if (r < 0) {
            if (errno == 0) {
                if (strcmp(ops->name, "tcp_bridge") == 0 && !opt_once && !g_exit) {
                    vlog("tcp_bridge: %s", sel.tr.status);
                    falcon_core_reset_streams(app.core);
                    have_ts = 0;
                    char dv[96];
                    snprintf(dv, sizeof dv, "listening on port %d", sel.tr.bound_port);
                    status_write("blue", "Ready, waiting for a bridge", dv, "Falcon");
                } else {
                    keep_going = 0;
                }
            } else {
                vlog("transport error: %s (%s)", strerror(errno), sel.tr.status[0] ? sel.tr.status : "");
                snprintf(app.alert_title, sizeof app.alert_title, "Safety Stop");
                snprintf(app.alert_msg, sizeof app.alert_msg, "%.127s",
                         sel.tr.status[0] ? sel.tr.status : strerror(errno));
                app.stream_rejected = 1;
                (void)hud_publish_state(hud, &app, &st, &sel, 0);
                status_write("red", "Safety Stop", app.alert_msg, "Falcon");
                rc = 1;
                keep_going = 0;
            }
        }
        if (!keep_going) break;

        if (app.vout && falcon_video_out_is_fatal(app.vout)) {
            vlog("video: VC8000D stalled and could not be reopened -> stopping receiver cleanly");
            snprintf(app.alert_title, sizeof app.alert_title, "Video Decoder Stalled");
            snprintf(app.alert_msg, sizeof app.alert_msg,
                     "VC8000D did not recover -- reopen Falcon");
            app.stream_rejected = 1;
            (void)hud_publish_state(hud, &app, &st, &sel, 0);
            status_write("red", "Video Decoder Stalled", app.alert_msg, "Falcon");
            rc = 1;
            break;
        }

        uint64_t t = now_ms();

        if (__atomic_exchange_n(&app.worker_relock_req, 0, __ATOMIC_ACQ_REL) && app.core) {
            falcon_core_request_idr_relock(app.core);
        }

        /* Unified non-looping watchdog: UI idle banner (>2s no AU) is decoupled from
         * destructive resets, and stall resets require >=300 advancing stream-0
         * video_subblocks_valid with a shared >=5s cooldown. */
        {
            const falcon_stats_t *fs_wd = falcon_core_stats(app.core);
            uint64_t video_valid_sb = fs_wd ? fs_wd->video_subblocks_valid : 0u;
            int idle_now = 0;
            int do_stall_reset = falcon_wd_tick(&wd, t, app.au_count, video_valid_sb, &idle_now);
            app.was_live = wd.was_live;
            if (idle_now) {
                vlog("watchdog: no video AUs for >%ums -> idle banner (no reset)",
                     FALCON_WD_IDLE_BANNER_MS);
            }
            if (do_stall_reset) {
                vlog("watchdog: stream-0 video subblocks advancing (video_valid=%llu) with au_in stalled at %llu >=%ums -> falcon_core_reset_video (cooldown %ums)",
                     (unsigned long long)video_valid_sb,
                     (unsigned long long)app.au_count,
                     FALCON_WD_STALL_MS, FALCON_WD_COOLDOWN_MS);
                falcon_core_reset_video(app.core);
            }
        }

        if (cfg_path && *cfg_path && t - last_cfg_poll_ms >= FALCON_SETTINGS_POLL_MS) {
            last_cfg_poll_ms = t;
            struct stat cur_st;
            if (stat(cfg_path, &cur_st) == 0 &&
                (!cfg_have || cur_st.st_mtim.tv_sec != cfg_st.st_mtim.tv_sec ||
                 cur_st.st_mtim.tv_nsec != cfg_st.st_mtim.tv_nsec || cur_st.st_size != cfg_st.st_size)) {
                int first_seen = !cfg_have;
                cfg_st = cur_st;
                cfg_have = 1;
                if (!first_seen) {
                    falcon_settings_t ns;
                    settings_defaults(&ns);
                    settings_load(&ns);
                    int changed = ns.channel != st.channel || ns.bw_mhz != st.bw_mhz ||
                                  ns.sdr_agc != st.sdr_agc || ns.sdr_gain_db != st.sdr_gain_db ||
                                  ns.sdr_ant != st.sdr_ant ||
                                  strcmp(ns.sdr_engine, st.sdr_engine) != 0 ||
                                  strcmp(ns.ant_sides, st.ant_sides) != 0 ||
                                  strcmp(ns.preset, st.preset) != 0 || ns.osd_enabled != st.osd_enabled ||
                                  ns.osd_diag != st.osd_diag ||
                                  strcmp(ns.rx_source, st.rx_source) != 0;
                    if (changed) {
                        char old_rx[24], old_eng[16], old_sides[16];
                        int old_ch = st.channel, old_bw = st.bw_mhz, old_agc = st.sdr_agc,
                            old_gain = st.sdr_gain_db, old_ant = st.sdr_ant;
                        snprintf(old_rx, sizeof old_rx, "%s", st.rx_source);
                        snprintf(old_eng, sizeof old_eng, "%s", st.sdr_engine);
                        snprintf(old_sides, sizeof old_sides, "%s", st.ant_sides);
                        int source_changed = strcmp(ns.rx_source, old_rx) != 0;
                        int rf_changed = (ns.channel != old_ch || ns.bw_mhz != old_bw ||
                                          ns.sdr_agc != old_agc || ns.sdr_gain_db != old_gain ||
                                          ns.sdr_ant != old_ant ||
                                          strcmp(ns.sdr_engine, old_eng) != 0 ||
                                          strcmp(ns.ant_sides, old_sides) != 0);
                        st = ns;
                        if (source_changed && !opt_transport && opt_port < 0) {
                            const char *nt = falcon_rx_transport_name_for_source(st.rx_source);
                            if (!nt) {
                                vlog("settings: unknown rx_source '%s'; keeping %s", st.rx_source, ops->name);
                                snprintf(st.rx_source, sizeof st.rx_source, "%s", old_rx);
                            } else if (ops && strcmp(nt, ops->name) == 0) {
                                vlog("settings: rx_source=%s (transport unchanged at %s)", st.rx_source, ops->name);
                            } else {
                                transport_sel_t nsel;
                                if (open_transport(nt, opt_file, opt_port, opt_bind_all, opt_loop,
                                                   st.channel, st.bw_mhz, st.sdr_agc, st.sdr_gain_db, st.sdr_ant,
                                                   st.sdr_engine, st.ant_sides, &nsel) == 0) {
                                    close_transport(&sel);
                                    sel = nsel;
                                    sel.topts.source = strcmp(sel.ops->name, "flc_replay") == 0 ? sel.capture_path : NULL;
                                    ops = sel.ops;
                                    app.tr = &sel.tr;
                                    ready_write(sel.tr.bound_port);
                                    falcon_core_reset_streams(app.core);
                                    last_session_id = sel.tr.session_id;
                                    have_ts = 0;
                                    vlog("settings: switched transport to %s | %s", ops->name, sel.tr.status);
                                } else {
                                    int e = errno ? errno : EIO;
                                    vlog("settings: cannot switch to rx_source '%s' (%s): %s; keeping %s",
                                         st.rx_source, nt, strerror(e), ops->name);
                                    snprintf(st.rx_source, sizeof st.rx_source, "%s", old_rx);
                                }
                            }
                        } else if (rf_changed && ops && strcmp(ops->name, "sparrow2_sdr") == 0) {
                            close_transport(&sel);
                            if (open_transport("sparrow2_sdr", opt_file, opt_port, opt_bind_all, opt_loop,
                                               st.channel, st.bw_mhz, st.sdr_agc, st.sdr_gain_db, st.sdr_ant,
                                               st.sdr_engine, st.ant_sides, &sel) == 0) {
                                app.tr = &sel.tr;
                                falcon_core_reset_streams(app.core);
                                last_session_id = sel.tr.session_id;
                                have_ts = 0;
                                vlog("settings: retuned sparrow2_sdr to ch %d %d MHz agc=%d %d dB ant=%d engine=%s sides=%s | %s",
                                     st.channel, st.bw_mhz, st.sdr_agc, st.sdr_gain_db, st.sdr_ant,
                                     st.sdr_engine, st.ant_sides, sel.tr.status);
                            } else {
                                vlog("settings: retune failed (%s)", sel.tr.status);
                                status_write("red", "Retune failed", sel.tr.status, "Falcon");
                                rc = 1;
                                break;
                            }
                        }
                        vlog("settings: applied channel=%d bw_mhz=%d sdr_agc=%d sdr_gain_db=%d sdr_ant=%d sdr_engine=%s ant_sides=%s preset=%s osd_enabled=%d osd_diag=%d rx_source=%s",
                             st.channel, st.bw_mhz, st.sdr_agc, st.sdr_gain_db, st.sdr_ant,
                             st.sdr_engine, st.ant_sides, st.preset, st.osd_enabled, st.osd_diag, st.rx_source);
                        (void)hud_publish_state(hud, &app, &st, &sel, 0);
                        last_hud_ms = t;
                    }
                }
            }
        }

        if (t - last_hud_ms >= FALCON_HUD_REFRESH_MS) {
            last_hud_ms = t;
            (void)hud_publish_state(hud, &app, &st, &sel, 0);
        }
        if (t - last_status_ms >= 1000u) { last_status_ms = t; status_streaming(&app, &st, &sel); }
        if ((app.vout || app.au_count > 0 || (ops && strcmp(ops->name, "sparrow2_sdr") == 0)) &&
            t - last_stats_ms >= FALCON_STATS_LOG_MS) {
            last_stats_ms = t;
            falcon_hw_stats_t hs;
            memset(&hs, 0, sizeof hs);
            if (app.vout) falcon_video_out_hw_stats(app.vout, &hs);
            char sdr_line[512] = "";
            int sdr_n = falcon_rx_transport_format_stats(&sel.tr, sdr_line, sizeof sdr_line);
            vlog("stats: au_in=%llu au_q_drop=%llu hw_sub=%llu dec_out=%llu disp_push=%llu disp_pop=%llu "
                 "disp_reclaim=%llu disp_err=%llu strm_wait_to=%llu recoveries=%llu ret_q=%u%s%s",
                 (unsigned long long)app.au_count,
                 (unsigned long long)falcon_au_worker_drops(&app.au_worker),
                 (unsigned long long)hs.hw_sub,
                 (unsigned long long)hs.dec_out,
                 (unsigned long long)hs.disp_push,
                 (unsigned long long)hs.disp_pop,
                 (unsigned long long)hs.disp_reclaim,
                 (unsigned long long)hs.disp_err,
                 (unsigned long long)hs.strm_wait_to,
                 (unsigned long long)hs.recoveries,
                 hs.ret_q,
                 sdr_n > 0 ? " | " : "",
                 sdr_n > 0 ? sdr_line : "");
        }
    }

    falcon_core_finish(app.core);
    /* Drain/join AU worker cleanly strictly BEFORE falcon_video_out_close(). */
    falcon_au_worker_stop(&app.au_worker, !g_exit);

    falcon_video_out_stats_t vs;
    memset(&vs, 0, sizeof vs);
    if (app.vout) {
        falcon_video_out_stats(app.vout, &vs);
        if (!falcon_video_out_is_mock(app.vout) && !g_exit) {
            uint64_t last_disp = falcon_video_out_displayed(app.vout);
            uint64_t last_change = now_ms(), wait_start = last_change;
            while (now_ms() - last_change < 800u && now_ms() - wait_start < 3000u) {
                uint64_t d = falcon_video_out_displayed(app.vout);
                if (d >= vs.submitted) break;
                if (d != last_disp) { last_disp = d; last_change = now_ms(); }
                usleep(20000);
            }
        }
        falcon_video_out_stats(app.vout, &vs);
    }

    const falcon_stats_t *fs = falcon_core_stats(app.core);
    const falcon_telemetry_t *lt = falcon_core_telemetry(app.core);
    vlog("summary: records=%llu bytes=%llu subblocks=%llu valid=%llu invalid=%llu",
         (unsigned long long)fs->records, (unsigned long long)fs->bytes_in,
         (unsigned long long)fs->subblocks_total, (unsigned long long)fs->subblocks_valid,
         (unsigned long long)fs->subblocks_invalid);
    vlog("summary: video blocks=%llu fec_recovered=%llu dropped=%llu slices_ok=%llu slices_aborted=%llu midloss=%llu gap_drops=%llu",
         (unsigned long long)fs->video_blocks, (unsigned long long)fs->video_fec_recovered,
         (unsigned long long)fs->video_dropped, (unsigned long long)fs->video_slices_ok,
         (unsigned long long)fs->video_slices_aborted, (unsigned long long)fs->video_slices_midloss,
         (unsigned long long)fs->video_gap_drops);
    vlog("summary: H.265 access_units=%llu idr=%llu au_bytes=%llu overflows=%llu dropped_wait_idr=%llu relocks=%llu ref_gap_relocks=%llu damage_idr_relocks=%llu",
         (unsigned long long)fs->video_aus, (unsigned long long)fs->video_au_idr,
         (unsigned long long)fs->video_au_bytes, (unsigned long long)fs->video_au_overflows,
         (unsigned long long)fs->video_aus_dropped_wait_idr, (unsigned long long)fs->video_idr_relocks,
         (unsigned long long)fs->video_ref_gap_relocks, (unsigned long long)fs->video_damage_idr_relocks);
    vlog("summary: telemetry blocks=%llu ok=%llu bad=%llu; msp blocks=%llu draws=%llu osd_content=%d",
         (unsigned long long)fs->telemetry_blocks, (unsigned long long)fs->telemetry_ok,
         (unsigned long long)fs->telemetry_bad, (unsigned long long)fs->msp_blocks,
         (unsigned long long)fs->osd_draws, falcon_core_osd(app.core)->has_content);
    if (falcon_core_has_telemetry(app.core))
        vlog("summary: last TLM2 ch=%u bw=%u mcs=%u txp=%u temp=%.1fC fps=%.1f rf=%s vbat=%udV %ukbps uptime=%us rollback=%u",
             lt->channel, lt->bw_mhz, lt->mcs, lt->tx_power, lt->soc_temp_c_x10 / 10.0,
             lt->fps_x10 / 10.0, falcon_telemetry_rf_state_name(lt->rf_state), lt->vbat_dv,
             lt->bitrate_kbps, lt->uptime_s, lt->rollback_cnt);
    vlog("summary: video sink=%dx%d submitted=%llu bytes=%llu keyframes=%llu rejected=%llu displayed=%llu errors=%llu au_q_drops=%llu",
         app.vout_w, app.vout_h, (unsigned long long)vs.submitted, (unsigned long long)vs.bytes,
         (unsigned long long)vs.keyframes, (unsigned long long)vs.rejected,
         (unsigned long long)(app.vout ? falcon_video_out_displayed(app.vout) : 0),
         (unsigned long long)(app.vout ? falcon_video_out_errors(app.vout) : 0),
         (unsigned long long)falcon_au_worker_drops(&app.au_worker));
    if (hud) vlog("summary: hud_writes=%llu", (unsigned long long)falcon_hud_writes(hud));

    if (opt_back) falcon_key_stop();
    falcon_hud_destroy(hud);
    if (lease) falcon_gui_lease_end();
    close_transport(&sel);
    ready_remove();
    falcon_video_out_close(app.vout);
    falcon_core_destroy(app.core);
    free(pkt);
    if (g_log) { fclose(g_log); g_log = NULL; }
    if (g_lock_fd >= 0) { close(g_lock_fd); g_lock_fd = -1; }
    return rc;
}
