/*
 * falcon_key.c — see falcon_key.h. Input device lookup, ui_busy guard and timing follow
 * tinkerglass-mod-pcdisplay's key_thread (AGPL-3.0-or-later); no DJI hooks.
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "falcon_key.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/input.h>
#include <poll.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

#include "falcon_gui_lease.h"
#include "tg_contract.h"

__attribute__((weak)) void vlog(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    fprintf(stderr, "[tinkerglass] ");
    vfprintf(stderr, fmt, ap);
    fprintf(stderr, "\n");
    va_end(ap);
}

static pthread_t g_thread;
static int g_started;
static volatile sig_atomic_t g_stop;
static volatile sig_atomic_t *g_exit_flag;
static int g_test_gpio_fd = -1;
static uint64_t g_grace_us = 2000000u;

static uint64_t now_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000u + (uint64_t)ts.tv_nsec / 1000u;
}

/* Open the input device whose name is `want` (event numbers depend on probe order and on
 * dji_glasses creating omc_keys as uinput); fallback path if no name matches. */
static int open_input(const char *want, const char *fallback)
{
    char path[32], name[64];
    for (int n = 0; n < 10; n++) {
        snprintf(path, sizeof path, "/dev/input/event%d", n);
        int fd = open(path, O_RDONLY | O_CLOEXEC);
        if (fd < 0) continue;
        if (ioctl(fd, EVIOCGNAME(sizeof name), name) > 0) {
            name[sizeof name - 1] = 0;
            if (strcmp(name, want) == 0) return fd;
        }
        close(fd);
    }
    return open(fallback, O_RDONLY | O_CLOEXEC);
}

static void *key_thread(void *arg)
{
    (void)arg;
    struct input_event ev;
    int own_gpio = (g_test_gpio_fd < 0);
    struct pollfd pf[2] = {
        { .fd = own_gpio ? open_input("gpio_keys", "/dev/input/event0") : g_test_gpio_fd, .events = POLLIN },
        { .fd = own_gpio ? open_input("omc_keys", "/dev/input/event3") : -1, .events = POLLIN },
    };
    if (pf[0].fd < 0) {
        if (pf[1].fd >= 0) close(pf[1].fd);
        vlog("falcon keys: cannot open gpio_keys: %s", strerror(errno));
        return NULL;
    }
    uint64_t t_start = now_us(), t_down = 0;
    while (!g_stop && !*g_exit_flag) {
        int r = poll(pf, pf[1].fd >= 0 ? 2 : 1, 100);
        if (r < 0 && errno != EINTR) break;
        uint64_t t = now_us();
        /* While the GUI shows and is busy (Tinkerglass menu/console/dialog), buttons belong to the UI. */
        if (falcon_gui_lease_alpha() > 0 && falcon_gui_lease_ui_busy()) {
            t_down = 0;
            if (r > 0) {
                if (pf[1].fd >= 0 && (pf[1].revents & POLLIN)) (void)!read(pf[1].fd, &ev, sizeof ev);
                if (pf[0].revents & POLLIN) (void)!read(pf[0].fd, &ev, sizeof ev);
            }
            continue;
        }
        if (t_down && t - t_down >= 1500000u) {   /* long hold exits, no release needed */
            vlog("Falcon: Back held -> exiting");
            *g_exit_flag = 1;
            break;
        }
        if (r <= 0) continue;
        if (pf[1].fd >= 0 && (pf[1].revents & POLLIN))
            (void)!read(pf[1].fd, &ev, sizeof ev);   /* 5D directions are not ours */
        if (!(pf[0].revents & POLLIN)) continue;
        ssize_t n = read(pf[0].fd, &ev, sizeof ev);
        if (n <= 0) {
            if (n < 0 && (errno == EINTR || errno == EAGAIN)) continue;
            break;
        }
        if (n != (ssize_t)sizeof ev) break;
        if (ev.type != EV_KEY || ev.code != TG_KEY_BACK_CODE) continue;
        if (t - t_start < g_grace_us) { t_down = 0; continue; }   /* stray event after UI start */
        if (ev.value == 1) { t_down = t; continue; }
        if (ev.value == 0 && t_down) {
            vlog("Falcon: Back clicked -> exiting");
            *g_exit_flag = 1;
        }
        t_down = 0;
    }
    if (own_gpio && pf[0].fd >= 0) close(pf[0].fd);
    if (pf[1].fd >= 0) close(pf[1].fd);
    return NULL;
}

int falcon_key_start(volatile sig_atomic_t *exit_flag)
{
    if (g_started) return 0;
    g_exit_flag = exit_flag;
    g_test_gpio_fd = -1;
    g_grace_us = 2000000u;
    g_stop = 0;
    if (pthread_create(&g_thread, NULL, key_thread, NULL) != 0) return -1;
    g_started = 1;
    return 0;
}

#ifdef TG_HOST
int falcon_key_start_for_test(volatile sig_atomic_t *exit_flag, int gpio_fd,
                              uint64_t startup_grace_us)
{
    if (g_started) return 0;
    g_exit_flag = exit_flag;
    g_test_gpio_fd = gpio_fd;
    g_grace_us = startup_grace_us;
    g_stop = 0;
    if (pthread_create(&g_thread, NULL, key_thread, NULL) != 0) return -1;
    g_started = 1;
    return 0;
}
#endif

void falcon_key_stop(void)
{
    if (!g_started) return;
    g_stop = 1;
    pthread_join(g_thread, NULL);
    g_started = 0;
    g_test_gpio_fd = -1;
}
