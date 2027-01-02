/*
 * transport_tcp.c — tcp_bridge transport: receives live falcon-link SBI frames over TCP.
 * Wire framing (both sides big-endian):
 *   u32 payload_len (1..65536, multiple of 256), u32 timestamp_ms, payload[payload_len]
 * One client at a time; after a client disconnects the listener accepts the next one.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "falcon_rx_transport.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

typedef struct {
    int lfd, cfd;
    int bind_all;
    uint8_t *rx;
    size_t have, need;
    int len_known;
    uint32_t frame_len, frame_ts;
    uint64_t clients;
} tcp_priv_t;

static uint64_t mono_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000u + (uint64_t)ts.tv_nsec / 1000000u;
}

static void drop_client(falcon_rx_transport_t *t, tcp_priv_t *p)
{
    if (p->cfd >= 0) close(p->cfd);
    p->cfd = -1;
    p->have = 0;
    p->need = FALCON_TCP_FRAME_HEADER;
    p->len_known = 0;
    p->frame_len = 0;
    (void)t;
}

static int tcp_open(falcon_rx_transport_t *t, falcon_rx_transport_opts_t *opts)
{
    tcp_priv_t *p = (tcp_priv_t *)calloc(1, sizeof(*p));
    if (!p) { errno = ENOMEM; return -1; }
    p->lfd = p->cfd = -1;
    p->bind_all = opts ? opts->bind_all : 0;
    int port = (opts && opts->port >= 0) ? opts->port : FALCON_RX_DEFAULT_TCP_PORT;
    p->rx = (uint8_t *)malloc(FALCON_TCP_FRAME_HEADER + FALCON_RX_MAX_PACKET);
    if (!p->rx) { free(p); errno = ENOMEM; return -1; }
    p->need = FALCON_TCP_FRAME_HEADER;

    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) { int e = errno; free(p->rx); free(p); errno = e; return -1; }
    fcntl(fd, F_SETFD, FD_CLOEXEC);
    int one = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof addr);
    addr.sin_family = AF_INET;
    addr.sin_port = htons((uint16_t)port);
    addr.sin_addr.s_addr = htonl(p->bind_all ? INADDR_ANY : INADDR_LOOPBACK);
    if (bind(fd, (struct sockaddr *)&addr, sizeof addr) < 0 || listen(fd, 2) < 0) {
        int e = errno;
        snprintf(t->status, sizeof t->status, "tcp_bridge: bind/listen :%d failed: %s", port, strerror(e));
        close(fd);
        free(p->rx);
        free(p);
        errno = e;
        return -1;
    }
    socklen_t al = sizeof addr;
    if (getsockname(fd, (struct sockaddr *)&addr, &al) == 0) port = ntohs(addr.sin_port);
    p->lfd = fd;
    t->priv = p;
    t->bound_port = port;
    if (opts) opts->bound_port = port;
    snprintf(t->status, sizeof t->status, "tcp_bridge: listening on %s:%d",
             p->bind_all ? "0.0.0.0" : "127.0.0.1", port);
    return 0;
}

static int poll_fd(int fd, short events, int timeout_ms)
{
    struct pollfd pf = { .fd = fd, .events = events };
    for (;;) {
        int r = poll(&pf, 1, timeout_ms);
        if (r < 0 && errno == EINTR) return 0;
        return r;
    }
}

static int tcp_read(falcon_rx_transport_t *t, uint8_t *buf, size_t cap, size_t *len,
                    uint32_t *ts_ms, int timeout_ms)
{
    tcp_priv_t *p = (tcp_priv_t *)t->priv;
    if (!p || p->lfd < 0) { errno = EBADF; return -1; }
    *len = 0;
    *ts_ms = 0;
    uint64_t deadline = mono_ms() + (uint64_t)(timeout_ms > 0 ? timeout_ms : 0);
    int remaining = timeout_ms;
    if (timeout_ms < 0) remaining = 100;   /* bounded wait; caller loops */

    if (p->cfd < 0) {
        int r = poll_fd(p->lfd, POLLIN, remaining);
        if (r == 0) { errno = 0; return 0; }
        if (r < 0) return -1;
        int cfd = accept(p->lfd, NULL, NULL);
        if (cfd < 0) {
            if (errno == EINTR || errno == EAGAIN || errno == ECONNABORTED) { errno = 0; return 0; }
            snprintf(t->status, sizeof t->status, "tcp_bridge: accept: %s", strerror(errno));
            return -1;
        }
        fcntl(cfd, F_SETFD, FD_CLOEXEC);
        int one = 1;
        setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
        p->cfd = cfd;
        p->have = 0;
        p->need = FALCON_TCP_FRAME_HEADER;
        p->len_known = 0;
        p->clients++;
        snprintf(t->status, sizeof t->status, "tcp_bridge: client %llu connected on port %d",
                 (unsigned long long)p->clients, t->bound_port);
    }

    for (;;) {
        int rem = timeout_ms > 0 ? (int)(deadline > mono_ms() ? deadline - mono_ms() : 0) : remaining;
        int pr = poll_fd(p->cfd, POLLIN, rem);
        if (pr == 0) { errno = 0; return 0; }       /* idle: partial frame kept for next call */
        if (pr < 0) { drop_client(t, p); return -1; }

        size_t want = p->need - p->have;
        ssize_t r = recv(p->cfd, p->rx + p->have, want, MSG_DONTWAIT);
        if (r == 0) {
            drop_client(t, p);
            snprintf(t->status, sizeof t->status, "tcp_bridge: client disconnected");
            errno = 0;
            return -1;
        }
        if (r < 0) {
            if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
                if (timeout_ms > 0 && mono_ms() >= deadline) { errno = 0; return 0; }
                continue;
            }
            int e = errno;
            snprintf(t->status, sizeof t->status, "tcp_bridge: recv: %s", strerror(e));
            drop_client(t, p);
            errno = e;
            return -1;
        }
        p->have += (size_t)r;

        if (!p->len_known && p->have >= FALCON_TCP_FRAME_HEADER) {
            const uint8_t *h = p->rx;
            p->frame_len = ((uint32_t)h[0] << 24) | ((uint32_t)h[1] << 16) | ((uint32_t)h[2] << 8) | h[3];
            p->frame_ts = ((uint32_t)h[4] << 24) | ((uint32_t)h[5] << 16) | ((uint32_t)h[6] << 8) | h[7];
            if (p->frame_len == 0 || p->frame_len > FALCON_RX_MAX_PACKET || (p->frame_len % 256) != 0) {
                snprintf(t->status, sizeof t->status,
                         "tcp_bridge: bad frame length %u (multiple of 256, <= %u); dropped client",
                         p->frame_len, FALCON_RX_MAX_PACKET);
                drop_client(t, p);
                errno = 0;
                return 0;
            }
            p->len_known = 1;
            p->need = FALCON_TCP_FRAME_HEADER + p->frame_len;
        }
        if (p->len_known && p->have == p->need) {
            if (p->frame_len > cap) {
                snprintf(t->status, sizeof t->status, "tcp_bridge: frame %u exceeds caller buffer %zu",
                         p->frame_len, cap);
                drop_client(t, p);
                errno = EMSGSIZE;
                return -1;
            }
            memcpy(buf, p->rx + FALCON_TCP_FRAME_HEADER, p->frame_len);
            *len = p->frame_len;
            *ts_ms = p->frame_ts;
            p->have = 0;
            p->need = FALCON_TCP_FRAME_HEADER;
            p->len_known = 0;
            return 1;
        }
    }
}

static void tcp_close(falcon_rx_transport_t *t)
{
    tcp_priv_t *p = (tcp_priv_t *)t->priv;
    if (p) {
        if (p->cfd >= 0) close(p->cfd);
        if (p->lfd >= 0) close(p->lfd);
        free(p->rx);
        free(p);
    }
    t->priv = NULL;
}

const falcon_rx_transport_ops_t falcon_transport_tcp = {
    "tcp_bridge", tcp_open, tcp_read, tcp_close, NULL, NULL,
};
