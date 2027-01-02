/*
 * transport_stubs.c — devourer_usb receiver adapter. Fails cleanly with ENOTSUP so
 * rx_source=rtl8812au/devourer_usb reports a clear status instead of silently doing nothing.
 * Live Goggles 3 reception is handled by transport_sparrow2_sdr.c.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include "falcon_rx_transport.h"

#include <errno.h>
#include <stdio.h>

static int stub_open(falcon_rx_transport_t *t, falcon_rx_transport_opts_t *opts, const char *what)
{
    (void)opts;
    snprintf(t->status, sizeof t->status, "%s: %s is not implemented yet (hardware phase)", t->ops ? t->ops->name : "stub", what);
    errno = ENOTSUP;
    return -1;
}

static int stub_read(falcon_rx_transport_t *t, uint8_t *buf, size_t cap, size_t *len,
                     uint32_t *ts_ms, int timeout_ms)
{
    (void)t; (void)buf; (void)cap; (void)timeout_ms;
    if (len) *len = 0;
    if (ts_ms) *ts_ms = 0;
    errno = ENOTSUP;
    return -1;
}

static void stub_close(falcon_rx_transport_t *t) { (void)t; }

static int devourer_open(falcon_rx_transport_t *t, falcon_rx_transport_opts_t *opts)
{
    return stub_open(t, opts, "RTL8812AU capture via the devourer USB backend");
}

const falcon_rx_transport_ops_t falcon_transport_devourer_usb = {
    "devourer_usb", devourer_open, stub_read, stub_close, NULL, NULL,
};
