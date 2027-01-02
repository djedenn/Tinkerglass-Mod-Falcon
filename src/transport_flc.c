/*
 * transport_flc.c — flc_replay transport: reads the frozen FLC2 golden capture container
 * (big-endian: 16-byte header "FLC2", version u16=1, reserved u16, record_count u32,
 * reserved u32; then records of payload_len u32, timestamp_ms u32, payload[payload_len]).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "falcon_rx_transport.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    FILE *fp;
    uint32_t expected_records;
    uint32_t records_read;
    int loop;
    char path[512];
} flc_priv_t;

static uint16_t be16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static uint32_t be32(const uint8_t *p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

static int flc_open(falcon_rx_transport_t *t, falcon_rx_transport_opts_t *opts)
{
    if (!opts || !opts->source || !opts->source[0]) {
        snprintf(t->status, sizeof t->status, "flc_replay: no capture file given");
        errno = EINVAL;
        return -1;
    }
    flc_priv_t *p = (flc_priv_t *)calloc(1, sizeof(*p));
    if (!p) { errno = ENOMEM; return -1; }
    snprintf(p->path, sizeof p->path, "%s", opts->source);
    p->loop = opts->loop;
    p->fp = fopen(p->path, "rb");
    if (!p->fp) {
        snprintf(t->status, sizeof t->status, "flc_replay: cannot open %.120s: %.40s", p->path, strerror(errno));
        free(p);
        return -1;
    }
    uint8_t hdr[16];
    if (fread(hdr, 1, sizeof hdr, p->fp) != sizeof hdr || memcmp(hdr, "FLC2", 4) != 0 ||
        be16(hdr + 4) != 1u) {
        snprintf(t->status, sizeof t->status, "flc_replay: %.120s is not an FLC2 v1 capture", p->path);
        fclose(p->fp);
        free(p);
        errno = EINVAL;
        return -1;
    }
    p->expected_records = be32(hdr + 8);
    t->priv = p;
    snprintf(t->status, sizeof t->status, "flc_replay: %.120s (%u records)", p->path, p->expected_records);
    return 0;
}

static int flc_read(falcon_rx_transport_t *t, uint8_t *buf, size_t cap, size_t *len,
                    uint32_t *ts_ms, int timeout_ms)
{
    (void)timeout_ms;
    flc_priv_t *p = (flc_priv_t *)t->priv;
    if (!p || !p->fp) { errno = EBADF; return -1; }
    *len = 0;
    *ts_ms = 0;

    for (int attempt = 0; attempt < 2; attempt++) {
        uint8_t rh[8];
        size_t got = fread(rh, 1, sizeof rh, p->fp);
        if (got == 0) {
            if (p->loop && p->records_read > 0) {
                if (fseek(p->fp, 16, SEEK_SET) != 0) {
                    snprintf(t->status, sizeof t->status, "flc_replay: rewind failed: %s", strerror(errno));
                    return -1;
                }
                p->records_read = 0;
                continue;
            }
            errno = 0;                       /* clean EOF */
            return -1;
        }
        if (got != sizeof rh) {
            snprintf(t->status, sizeof t->status, "flc_replay: truncated record header");
            errno = EINVAL;
            return -1;
        }
        uint32_t n = be32(rh);
        uint32_t ts = be32(rh + 4);
        if (n == 0 || n > cap) {
            snprintf(t->status, sizeof t->status, "flc_replay: record length %u (cap %zu)", n, cap);
            errno = n > cap ? EMSGSIZE : EINVAL;
            return -1;
        }
        if (fread(buf, 1, n, p->fp) != n) {
            snprintf(t->status, sizeof t->status, "flc_replay: truncated record payload");
            errno = EINVAL;
            return -1;
        }
        p->records_read++;
        *len = n;
        *ts_ms = ts;
        return 1;
    }
    errno = 0;
    return -1;
}

static void flc_close(falcon_rx_transport_t *t)
{
    flc_priv_t *p = (flc_priv_t *)t->priv;
    if (p) {
        if (p->fp) fclose(p->fp);
        free(p);
    }
    t->priv = NULL;
}

const falcon_rx_transport_ops_t falcon_transport_flc = {
    "flc_replay", flc_open, flc_read, flc_close, NULL, NULL,
};
