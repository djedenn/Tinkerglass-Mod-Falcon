/*
 * falcon_iq_cap_main.c — Safe zero-custom-firmware Sparrow2 I/Q capture helper.
 *
 * Parent supervisor writes SERVICE_RADIO (boot_id), traps SIGINT/SIGTERM/SIGHUP,
 * spawns capture child with PR_SET_PDEATHSIG=SIGTERM, enforces a hard 10 s wall-clock cap,
 * and UNCONDITIONALLY calls gfsk_back() + radio_stock(1) on every exit, error, or timeout.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _POSIX_C_SOURCE 200809L

#include "iq_cap_safety.h"

#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/prctl.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

typedef struct {
    const char *hook_path;
    const char *out_path;
    uint32_t    dur_ms;
    uint32_t    freq_mhz;
    uint8_t     bw_code;
    int         gain_db;
} iqcap_run_cfg_t;

extern void iqcap_gfsk_back(void);
extern int  iqcap_gfsk_quiet(void);
extern int  iqcap_radio_stock(int wait_back);
extern int  iqcap_radio_load_unmodified(const char *hook_path, const volatile sig_atomic_t *stop,
                                        char *errbuf, size_t errlen);
extern int  iqcap_child_capture(const iqcap_run_cfg_t *cfg, const volatile sig_atomic_t *stop);

static volatile sig_atomic_t g_stop = 0;

static void on_sig(int sig)
{
    (void)sig;
    g_stop = 1;
}

static int write_boot_id_marker(const char *analog_dir)
{
    char boot_id[64] = "unknown\n";
    int rfd = open("/proc/sys/kernel/random/boot_id", O_RDONLY | O_CLOEXEC);
    if (rfd >= 0) {
        ssize_t n = read(rfd, boot_id, sizeof(boot_id) - 1);
        close(rfd);
        if (n > 0) boot_id[n] = '\0';
    }
    char path[512];
    snprintf(path, sizeof(path), "%s/%s", analog_dir, IQCAP_SERVICE_RADIO);
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) return -1;
    size_t len = strlen(boot_id);
    int ok = write(fd, boot_id, len) == (ssize_t)len;
    close(fd);
    return ok ? 0 : -1;
}

static void remove_boot_id_marker(const char *analog_dir)
{
    char path[512];
    snprintf(path, sizeof(path), "%s/%s", analog_dir, IQCAP_SERVICE_RADIO);
    (void)unlink(path);
}

static uint64_t mono_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000ULL + (uint64_t)t.tv_nsec / 1000000ULL;
}

static void usage(const char *prog)
{
    fprintf(stderr,
            "Usage: %s --out <path.iq> [--dur-ms 100..2000] [--freq-mhz 5745] [--bw 4|5]\n"
            "          [--gain-db -40..40] [--hook-path <radio_hook.bin>] [--analog-dir <dir>]\n"
            "          [--check-only] [--print-thermal]\n",
            prog);
}

int main(int argc, char **argv)
{
    const char *out_path = NULL;
    const char *hook_path = IQCAP_HOOK_DEFAULT_PATH;
    const char *analog_dir = IQCAP_ANALOG_DEFAULT_DIR;
    long req_dur = (long)IQCAP_DUR_DEFAULT_MS;
    long freq_mhz = 5745;
    long bw_code = 4;
    int req_gain = IQCAP_GAIN_DEFAULT_DB;
    int check_only = 0;

    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--out") == 0 && i + 1 < argc) {
            out_path = argv[++i];
        } else if (strcmp(argv[i], "--dur-ms") == 0 && i + 1 < argc) {
            req_dur = strtol(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--freq-mhz") == 0 && i + 1 < argc) {
            freq_mhz = strtol(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--bw") == 0 && i + 1 < argc) {
            bw_code = strtol(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--gain-db") == 0 && i + 1 < argc) {
            req_gain = (int)strtol(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--hook-path") == 0 && i + 1 < argc) {
            hook_path = argv[++i];
        } else if (strcmp(argv[i], "--analog-dir") == 0 && i + 1 < argc) {
            analog_dir = argv[++i];
        } else if (strcmp(argv[i], "--check-only") == 0) {
            check_only = 1;
        } else if (strcmp(argv[i], "--print-thermal") == 0) {
            printf("Goggles 3 has no /sys/class/thermal/thermal_zone*; read SoC temp/fan via:\n  %s\n",
                   iqcap_thermal_hint_cmd());
            return 0;
        } else {
            usage(argv[0]);
            return 2;
        }
    }

    if (!out_path) {
        usage(argv[0]);
        return 2;
    }
    if (freq_mhz < 5470 || freq_mhz > 5969) {
        fprintf(stderr, "falcon_iq_cap: freq-mhz out of Band-4 safe bounds (5470..5969)\n");
        return 2;
    }
    if (bw_code != 4 && bw_code != 5) {
        fprintf(stderr, "falcon_iq_cap: --bw must be 4 (10 MHz) or 5 (20 MHz)\n");
        return 2;
    }

    uint32_t dur_ms = iqcap_clamp_dur_ms(req_dur);
    int gain_db = iqcap_clamp_gain_db(req_gain);
    char err[256] = "";
    int lock_fd = -1;

    if (iqcap_check_preflight(analog_dir, hook_path, out_path, dur_ms,
                              &lock_fd, err, sizeof(err)) != 0) {
        fprintf(stderr, "falcon_iq_cap: preflight failed: %s\n", err);
        return 1;
    }

    if (check_only) {
        printf("falcon_iq_cap: check-only OK | dur_ms=%u | needed=%llu B | freq=%ld MHz | bw=%ld | gain=%d dB | hook=%s\n",
               dur_ms, (unsigned long long)iqcap_needed_bytes(dur_ms),
               freq_mhz, bw_code, gain_db, hook_path);
        if (lock_fd >= 0) close(lock_fd);
        return 0;
    }

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_sig;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGHUP, &sa, NULL);

    int rc = 1;
    int taken = 0;
    pid_t child = -1;
    uint64_t deadline_ms = mono_ms() + (uint64_t)IQCAP_HARD_WALL_CAP_S * 1000ULL;

    if (write_boot_id_marker(analog_dir) != 0) {
        fprintf(stderr, "falcon_iq_cap: warning: could not write SERVICE_RADIO marker in %s\n", analog_dir);
    }
    taken = 1;
    (void)iqcap_gfsk_quiet();

    if (iqcap_radio_load_unmodified(hook_path, &g_stop, err, sizeof(err)) != 0) {
        fprintf(stderr, "falcon_iq_cap: load aborted: %s\n", err);
        goto restore;
    }

    iqcap_run_cfg_t rcfg = {
        .hook_path = hook_path,
        .out_path = out_path,
        .dur_ms = dur_ms,
        .freq_mhz = (uint32_t)freq_mhz,
        .bw_code = (uint8_t)bw_code,
        .gain_db = gain_db,
    };

    pid_t parent = getpid();
    child = fork();
    if (child == 0) {
        prctl(PR_SET_PDEATHSIG, SIGTERM);
        if (getppid() != parent) _exit(127);
        _exit(iqcap_child_capture(&rcfg, &g_stop));
    }
    if (child < 0) {
        fprintf(stderr, "falcon_iq_cap: fork failed: %s\n", strerror(errno));
        goto restore;
    }

    while (!g_stop) {
        int st = 0;
        pid_t w = waitpid(child, &st, WNOHANG);
        if (w == child) {
            rc = (WIFEXITED(st) && WEXITSTATUS(st) == 0) ? 0 : 1;
            child = -1;
            break;
        }
        if (mono_ms() >= deadline_ms) {
            fprintf(stderr, "falcon_iq_cap: hard %us wall-clock cap reached, stopping child\n",
                    IQCAP_HARD_WALL_CAP_S);
            g_stop = 1;
            break;
        }
        usleep(50000);
    }

restore:
    if (child > 0) {
        kill(child, SIGTERM);
        uint64_t wait_end = mono_ms() + 1000ULL;
        while (mono_ms() < wait_end) {
            if (waitpid(child, NULL, WNOHANG) == child) { child = -1; break; }
            usleep(20000);
        }
        if (child > 0) {
            kill(child, SIGKILL);
            waitpid(child, NULL, 0);
        }
    }
    if (taken) {
        /* Unconditional restore on every exit path, error, signal, or timeout. */
        iqcap_gfsk_back();
        if (iqcap_radio_stock(1) == 0) {
            remove_boot_id_marker(analog_dir);
        } else {
            fprintf(stderr, "falcon_iq_cap: ERROR: radio_stock(1) restore failed\n");
            rc = 1;
        }
    }
    if (lock_fd >= 0) close(lock_fd);
    return rc;
}
