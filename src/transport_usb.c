/*
 * transport_usb.c — usb_bulk transport: receives falcon-link SBI frames over Tinkerglass
 * SDK 1.5.0 link streams (device/sdk/tg_stream.h, core.link -> $TG_RUN_ROOT/falcon/stream.sock).
 *
 * Wire framing matches tcp_bridge (big-endian):
 *   u32 payload_len (1..65536, multiple of 256), u32 timestamp_ms, payload[payload_len]
 *
 * Never fails fatally if the socket directory is not yet ready or transient errors occur;
 * enters a clean waiting state with bounded interruptible backoff (250 ms -> 500 ms max)
 * so the Goggles 3 SoC never spins at high CPU.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "falcon_rx_transport.h"

#include <errno.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "tg_stream.h"

#define USB_BACKOFF_MIN_MS 250u
#define USB_BACKOFF_MAX_MS 500u

typedef struct {
    int lfd;
    int cfd;
    char sock_path[128];
    uint8_t *rx;
    size_t have, need;
    int len_known;
    uint32_t frame_len, frame_ts;
    uint32_t backoff_ms;
    uint64_t reconnect_at_ms;
    uint64_t sessions;
} usb_priv_t;

static uint64_t mono_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000u + (uint64_t)ts.tv_nsec / 1000000u;
}

static void sleep_interruptible_ms(uint32_t ms)
{
    if (ms == 0) return;
    struct timespec req;
    req.tv_sec = (time_t)(ms / 1000u);
    req.tv_nsec = (long)(ms % 1000u) * 1000000L;
    (void)nanosleep(&req, NULL);
}

static void usb_reset_parser(usb_priv_t *p)
{
    p->have = 0;
    p->need = FALCON_TCP_FRAME_HEADER;
    p->len_known = 0;
    p->frame_len = 0;
    p->frame_ts = 0;
}

static void usb_end_session(falcon_rx_transport_t *t, usb_priv_t *p, const char *reason)
{
    if (p->cfd >= 0) {
        close(p->cfd);
        p->cfd = -1;
    }
    usb_reset_parser(p);
    p->backoff_ms = USB_BACKOFF_MIN_MS;
    p->reconnect_at_ms = mono_ms() + p->backoff_ms;
    snprintf(t->status, sizeof t->status, "%s", reason ? reason : "Waiting for USB host...");
}

static int usb_try_listen(falcon_rx_transport_t *t, usb_priv_t *p)
{
    const char *root = getenv("TG_RUN_ROOT");
    if (!root || !*root) root = TG_PATH_RUN;
    char dir[256];
    if (snprintf(dir, sizeof dir, "%s/falcon", root) < (int)sizeof dir) {
        (void)mkdir(dir, 0755);
    }
    if (tg_stream_path("falcon", p->sock_path, sizeof p->sock_path) != 0) {
        snprintf(t->status, sizeof t->status, "USB stream path too long");
        p->backoff_ms = USB_BACKOFF_MAX_MS;
        p->reconnect_at_ms = mono_ms() + p->backoff_ms;
        return -1;
    }
    int fd = tg_stream_listen("falcon");
    if (fd < 0) {
        int e = errno ? errno : EIO;
        if (e == EADDRINUSE || e == EBUSY)
            snprintf(t->status, sizeof t->status, "USB busy: stream.sock in use");
        else
            snprintf(t->status, sizeof t->status, "Waiting for USB link (%s)...", strerror(e));
        p->backoff_ms = USB_BACKOFF_MAX_MS;
        p->reconnect_at_ms = mono_ms() + p->backoff_ms;
        return -1;
    }
    p->lfd = fd;
    p->backoff_ms = USB_BACKOFF_MIN_MS;
    p->reconnect_at_ms = 0;
    snprintf(t->status, sizeof t->status, "Waiting for USB host...");
    return 0;
}

static int usb_open(falcon_rx_transport_t *t, falcon_rx_transport_opts_t *opts)
{
    (void)opts;
    usb_priv_t *p = (usb_priv_t *)calloc(1, sizeof(*p));
    if (!p) { errno = ENOMEM; return -1; }
    p->lfd = -1;
    p->cfd = -1;
    p->backoff_ms = USB_BACKOFF_MIN_MS;
    p->rx = (uint8_t *)malloc(FALCON_TCP_FRAME_HEADER + FALCON_RX_MAX_PACKET);
    if (!p->rx) { free(p); errno = ENOMEM; return -1; }
    t->priv = p;
    usb_reset_parser(p);
    /* Non-fatal at startup: stay cleanly idle and retry with bounded backoff in usb_read(). */
    (void)usb_try_listen(t, p);
    return 0;
}

static int usb_read(falcon_rx_transport_t *t, uint8_t *buf, size_t cap, size_t *len,
                    uint32_t *ts_ms, int timeout_ms)
{
    usb_priv_t *p = (usb_priv_t *)t->priv;
    if (!p) { errno = EBADF; return -1; }
    if (len) *len = 0;
    if (ts_ms) *ts_ms = 0;

    uint32_t max_wait = timeout_ms > 0 ? (uint32_t)timeout_ms : 50u;
    if (p->lfd < 0) {
        uint64_t now = mono_ms();
        if (now < p->reconnect_at_ms) {
            uint64_t rem = p->reconnect_at_ms - now;
            sleep_interruptible_ms(rem > max_wait ? max_wait : (uint32_t)rem);
            errno = 0;
            return 0;
        }
        if (usb_try_listen(t, p) != 0) {
            uint32_t d = p->backoff_ms > max_wait ? max_wait : p->backoff_ms;
            sleep_interruptible_ms(d);
            errno = 0;
            return 0;
        }
    }

    if (p->cfd < 0) {
        uint64_t now = mono_ms();
        if (now < p->reconnect_at_ms) {
            uint64_t rem = p->reconnect_at_ms - now;
            sleep_interruptible_ms(rem > max_wait ? max_wait : (uint32_t)rem);
            errno = 0;
            return 0;
        }
        int cfd = tg_stream_accept(p->lfd, (int)max_wait);
        if (cfd < 0) {
            if (errno != ETIMEDOUT && errno != EINTR) {
                p->backoff_ms = USB_BACKOFF_MAX_MS;
                p->reconnect_at_ms = mono_ms() + p->backoff_ms;
                snprintf(t->status, sizeof t->status, "Waiting for USB host (%s)...", strerror(errno));
            }
            errno = 0;
            return 0;
        }
        p->cfd = cfd;
        p->backoff_ms = USB_BACKOFF_MIN_MS;
        p->sessions++;
        t->session_id++;
        usb_reset_parser(p);
        snprintf(t->status, sizeof t->status, "USB link stream connected (session %llu)",
                 (unsigned long long)p->sessions);
    }

    uint64_t deadline = mono_ms() + (uint64_t)(timeout_ms > 0 ? timeout_ms : 0);
    for (;;) {
        int rem = timeout_ms > 0 ? (int)(deadline > mono_ms() ? deadline - mono_ms() : 0) : 0;
        struct pollfd pf = { .fd = p->cfd, .events = POLLIN };
        int pr = poll(&pf, 1, rem);
        if (pr < 0 && errno == EINTR) { errno = 0; return 0; }
        if (pr < 0) {
            usb_end_session(t, p, "Waiting for USB host...");
            errno = 0;
            return 0;
        }
        if (pr == 0) { errno = 0; return 0; }

        size_t want = p->need - p->have;
        ssize_t r = recv(p->cfd, p->rx + p->have, want, MSG_DONTWAIT);
        if (r == 0) {
            usb_end_session(t, p, "USB host disconnected; waiting...");
            errno = 0;
            return 0;
        }
        if (r < 0) {
            if (errno == EINTR) { errno = 0; return 0; }
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                if (timeout_ms <= 0 || mono_ms() >= deadline) { errno = 0; return 0; }
                continue;
            }
            char msg[128];
            snprintf(msg, sizeof msg, "USB read error (%s); waiting...", strerror(errno));
            usb_end_session(t, p, msg);
            errno = 0;
            return 0;
        }
        p->have += (size_t)r;

        if (!p->len_known && p->have >= FALCON_TCP_FRAME_HEADER) {
            const uint8_t *h = p->rx;
            p->frame_len = ((uint32_t)h[0] << 24) | ((uint32_t)h[1] << 16) | ((uint32_t)h[2] << 8) | h[3];
            p->frame_ts = ((uint32_t)h[4] << 24) | ((uint32_t)h[5] << 16) | ((uint32_t)h[6] << 8) | h[7];
            if (p->frame_len == 0 || p->frame_len > FALCON_RX_MAX_PACKET || (p->frame_len % 256u) != 0) {
                char msg[128];
                snprintf(msg, sizeof msg, "USB bad frame length %u; waiting...", p->frame_len);
                usb_end_session(t, p, msg);
                errno = 0;
                return 0;
            }
            p->len_known = 1;
            p->need = FALCON_TCP_FRAME_HEADER + p->frame_len;
        }
        if (p->len_known && p->have == p->need) {
            if (p->frame_len > cap) {
                snprintf(t->status, sizeof t->status, "USB frame %u exceeds buffer %zu",
                         p->frame_len, cap);
                usb_end_session(t, p, t->status);
                errno = EMSGSIZE;
                return -1;
            }
            if (buf) memcpy(buf, p->rx + FALCON_TCP_FRAME_HEADER, p->frame_len);
            if (len) *len = p->frame_len;
            if (ts_ms) *ts_ms = p->frame_ts;
            usb_reset_parser(p);
            return 1;
        }
    }
}

static void usb_close(falcon_rx_transport_t *t)
{
    usb_priv_t *p = (usb_priv_t *)t->priv;
    if (p) {
        if (p->cfd >= 0) close(p->cfd);
        if (p->lfd >= 0) {
            close(p->lfd);
            if (p->sock_path[0]) unlink(p->sock_path);
        }
        free(p->rx);
        free(p);
    }
    t->priv = NULL;
}

const falcon_rx_transport_ops_t falcon_transport_usb = {
    "usb_bulk", usb_open, usb_read, usb_close, NULL, NULL,
};
