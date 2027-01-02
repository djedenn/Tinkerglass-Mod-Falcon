/*
 * falcon_rx_transport.c — transport registry and dispatch. See falcon_rx_transport.h.
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "falcon_rx_transport.h"

#include <errno.h>
#include <string.h>

static const falcon_rx_transport_ops_t *const kTransports[] = {
    &falcon_transport_usb,
    &falcon_transport_tcp,
    &falcon_transport_flc,
    &falcon_transport_devourer_usb,
    &falcon_transport_sparrow2_sdr,
};

const falcon_rx_transport_ops_t *falcon_rx_transport_find(const char *name)
{
    if (!name) return NULL;
    if (strcmp(name, "usb_bridge") == 0) return &falcon_transport_usb;
    for (size_t i = 0; i < sizeof kTransports / sizeof kTransports[0]; i++)
        if (strcmp(kTransports[i]->name, name) == 0) return kTransports[i];
    return NULL;
}

const char *falcon_rx_transport_name_for_source(const char *rx_source)
{
    if (!rx_source) return NULL;
    if (strcmp(rx_source, "usb_bulk") == 0) return "usb_bulk";
    if (strcmp(rx_source, "usb_bridge") == 0) return "usb_bulk";
    if (strcmp(rx_source, "tcp_bridge") == 0) return "tcp_bridge";
    if (strcmp(rx_source, "flc_replay") == 0) return "flc_replay";
    if (strcmp(rx_source, "rtl8812au") == 0) return "devourer_usb";
    if (strcmp(rx_source, "sparrow2_sdr") == 0) return "sparrow2_sdr";
    return NULL;
}

int falcon_rx_transport_open(falcon_rx_transport_t *t, const falcon_rx_transport_ops_t *ops,
                             falcon_rx_transport_opts_t *opts)
{
    if (!t || !ops || !ops->open) { errno = EINVAL; return -1; }
    memset(t, 0, sizeof *t);
    t->ops = ops;
    if (ops->open(t, opts) != 0) {
        int e = errno ? errno : EIO;
        t->ops = NULL;
        errno = e;
        return -1;
    }
    if (opts) t->bound_port = opts->bound_port;
    return 0;
}

void falcon_rx_transport_close(falcon_rx_transport_t *t)
{
    if (!t || !t->ops) return;
    if (t->ops->close) t->ops->close(t);
    t->ops = NULL;
    t->priv = NULL;
}

int falcon_rx_transport_read(falcon_rx_transport_t *t, uint8_t *buf, size_t cap, size_t *len,
                             uint32_t *ts_ms, int timeout_ms)
{
    if (!t || !t->ops || !t->ops->read) { errno = EINVAL; return -1; }
    return t->ops->read(t, buf, cap, len, ts_ms, timeout_ms);
}

int falcon_rx_transport_format_stats(falcon_rx_transport_t *t, char *out, size_t cap)
{
    if (!t || !t->ops || !t->ops->format_stats || !out || cap == 0) return 0;
    return t->ops->format_stats(t, out, cap);
}

void falcon_rx_transport_get_diag(falcon_rx_transport_t *t, falcon_rx_transport_diag_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof *out);
    out->fcs_ok_pct = -1.0;
    out->active_ant = -1;
    if (!t || !t->ops || !t->ops->get_diag) return;
    t->ops->get_diag(t, out);
    out->valid = 1;
}
