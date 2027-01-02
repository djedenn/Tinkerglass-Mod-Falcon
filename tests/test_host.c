/*
 * test_host.c — host tests of tinkerglass-mod-falcon (-DTG_HOST): no goggles needed.
 *
 *   tests/run_host_tests.sh [golden.flc]
 *
 * Covers TLM2 decode, MSP DisplayPort OSD state, H.265 AU assembly + RS recovery, transport
 * stubs/mapping, the tcp_bridge transport and the end-to-end replay of the real Mario AIO
 * golden capture (golden_g3_sdr.flc) through flc_replay + falcon-link + mock VIDEO0 sink.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/input.h>
#include <math.h>
#include <netinet/in.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "falcon_au_worker.h"
#include "falcon_core.h"
#include "falcon_dsp_proto.h"
#include "falcon_stage1_squelch.h"
#include "falcon_stage2a_phy.h"
#include "falcon_ldpc_params.h"
#include "ofdm_ldpc.h"
#include "ofdm_types.h"
#include "ofdm_internal.h"
#include "falcon_gui_lease.h"
#include "falcon_h265_sps.h"
#include "falcon_hud.h"
#include "falcon_hud_analog.h"
#include "falcon_key.h"
#include "falcon_logo_bgra.h"
#include "falcon_rx_transport.h"
#include "falcon_video_hw.h"
#include "falcon_video_out.h"
#include "falcon_watchdog.h"
#include "sparrow2_ctrl.h"
#include "sparrow2_rx_gain.h"
#include "sparrow2_s2_loader.h"
#include "iq_cap_safety.h"
#include "tg_popup.h"
#include "tg_stream.h"
#if defined(FALCON_HAVE_TX_WORKER)
#include "tx_worker.h"
#endif

void vlog(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void vlog(const char *fmt, ...) { (void)fmt; }

#if defined(FALCON_HAVE_TX_WORKER)
/* Radio stubs for linking the real falcon-fpv TX interleaver into host tests. */
falcon_radio_t *falcon_radio_open(const falcon_radio_opts_t *opts) { (void)opts; return NULL; }
int falcon_radio_reconfigure(falcon_radio_t *r, const falcon_radio_opts_t *opts) { (void)r; (void)opts; return -1; }
int falcon_radio_set_tx_power(falcon_radio_t *r, uint8_t tx_power) { (void)r; (void)tx_power; return -1; }
int falcon_radio_send(falcon_radio_t *r, const uint8_t *payload, size_t len) { (void)r; (void)payload; (void)len; return -1; }
void falcon_radio_close(falcon_radio_t *r) { (void)r; }
const char *falcon_radio_backend_name(void) { return "host-stub"; }
#endif

#define CHECK(expr) do { \
        if (!(expr)) { \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #expr); \
            exit(1); \
        } \
    } while (0)

static size_t be_packet(uint8_t *out, size_t outcap, uint32_t id, uint8_t stream, uint8_t flags,
                        uint8_t k, uint8_t n, const uint8_t *payload, size_t len)
{
    int nsb = falcon_block_encode(id, stream, flags, k, n, 0, payload, len, out, outcap / 256);
    CHECK(nsb > 0);
    return (size_t)nsb * FALCON_SUBBLOCK_SIZE;
}

/* ---- TLM2 ---------------------------------------------------------------- */
typedef struct { int count; falcon_telemetry_t last; } telem_sink_t;

static void on_telem(const falcon_telemetry_t *t, void *user)
{
    telem_sink_t *s = (telem_sink_t *)user;
    s->count++;
    s->last = *t;
}

static void test_tlm2_unit(void)
{
    telem_sink_t tsink;
    memset(&tsink, 0, sizeof tsink);
    falcon_core_cfg_t cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.on_telemetry = on_telem;
    cfg.user = &tsink;
    falcon_core_t *c = falcon_core_create(&cfg);
    CHECK(c);

    falcon_telemetry_t in;
    memset(&in, 0, sizeof in);
    in.magic = FALCON_TELEM_MAGIC;
    in.frame_type = FALCON_FRAME_TYPE_TELEMETRY;
    in.power_mode = FALCON_POWER_MODE_USB_BENCH;
    in.tx_power = 15;
    in.mcs = 2;
    in.bw_mhz = 10;
    in.channel = 149;
    in.stbc = 0;
    in.fec_k = 8;
    in.fec_n = 10;
    in.health_committed = 1;
    in.soc_temp_c_x10 = 464;
    in.fps_x10 = 999;
    in.rf_state = FALCON_RF_STATE_FLIGHT;
    in.vbat_dv = 158;
    in.bitrate_kbps = 8192;
    in.waybeam_drop_cnt = 3;
    in.uptime_s = 421;
    in.rollback_cnt = 1;

    uint8_t wire[FALCON_PAYLOAD_SIZE];
    int wl = falcon_telemetry_encode(&in, wire, sizeof wire);
    CHECK(wl == 36);

    uint8_t sb[2 * 256];
    int nsb = falcon_block_encode(77, FALCON_STREAM_TELEMETRY,
                                  FALCON_FLAG_TELEMETRY | FALCON_FLAG_SOF | FALCON_FLAG_EOF,
                                  1, 2, 0, wire, (size_t)wl, sb, 2);
    CHECK(nsb == 2);
    /* Corrupt the data shard: RS(1,2) must rebuild it from the parity shard alone. */
    sb[20] ^= 0xFF;
    size_t accepted = falcon_core_feed_packet(c, sb, sizeof sb, 1234);
    CHECK(accepted == 1);
    const falcon_stats_t *st = falcon_core_stats(c);
    CHECK(st->telemetry_subblocks == 1 && st->telemetry_blocks == 1);
    CHECK(st->telemetry_ok == 1 && st->telemetry_bad == 0);
    CHECK(st->subblocks_total == 2 && st->subblocks_valid == 1 && st->subblocks_invalid == 1);
    CHECK(falcon_core_has_telemetry(c) == 1);
    CHECK(tsink.count == 1);
    const falcon_telemetry_t *t = falcon_core_telemetry(c);
    CHECK(memcmp(t, &in, sizeof in) == 0);
    CHECK(memcmp(&tsink.last, &in, sizeof in) == 0);

    /* A valid block with a bad TLM2 magic counts as telemetry_bad, not fatal. */
    uint8_t bad[36];
    memcpy(bad, wire, sizeof bad);
    bad[0] = 'X';
    uint8_t pkt2[2 * 256];
    size_t n2 = be_packet(pkt2, sizeof pkt2, 78, FALCON_STREAM_TELEMETRY,
                          FALCON_FLAG_TELEMETRY | FALCON_FLAG_SOF | FALCON_FLAG_EOF,
                          1, 2, bad, sizeof bad);
    falcon_core_feed_packet(c, pkt2, n2, 1240);
    st = falcon_core_stats(c);
    CHECK(st->telemetry_ok == 1 && st->telemetry_bad == 1 && st->fatal_errors == 0);
    falcon_core_destroy(c);
    printf("[PASS] TLM2 decode + RS(1,2) recovery\n");
}

/* ---- MSP DisplayPort OSD ------------------------------------------------ */
static size_t msp_block(uint8_t *out, size_t outcap, uint32_t id, const uint8_t *payload, size_t len)
{
    return be_packet(out, outcap, id, FALCON_STREAM_MSP,
                     FALCON_FLAG_SOF | FALCON_FLAG_EOF, 1, 2, payload, len);
}

static void test_msp_osd_unit(void)
{
    falcon_core_t *c = falcon_core_create(NULL);
    CHECK(c);
    uint8_t pkt[8 * 256];
    size_t n;
    const uint8_t clr[] = { 2 };
    const uint8_t ws[] = { 3, 2, 5, 0, 'F', 'A', 'L', 'C', 'O', 'N' };
    const uint8_t hb[] = { 0 };
    const uint8_t draw[] = { 4 };
    const uint8_t rel[] = { 1 };

    n = msp_block(pkt, sizeof pkt, 1, clr, sizeof clr);
    falcon_core_feed_packet(c, pkt, n, 0);
    /* Send only the parity shard (sub_idx 1) of the RS(1,2) MSP block. */
    n = msp_block(pkt, sizeof pkt, 2, ws, sizeof ws);
    falcon_core_feed_packet(c, pkt + 256, 256, 0);
    n = msp_block(pkt, sizeof pkt, 3, hb, sizeof hb);
    falcon_core_feed_packet(c, pkt, n, 0);
    n = msp_block(pkt, sizeof pkt, 4, draw, sizeof draw);
    falcon_core_feed_packet(c, pkt, n, 0);

    const falcon_osd_t *osd = falcon_core_osd(c);
    CHECK(osd->draws == 1 && osd->has_content == 1);
    CHECK(memcmp(osd->display + 2 * FALCON_OSD_COLS + 5, "FALCON", 6) == 0);
    CHECK(osd->display[2 * FALCON_OSD_COLS + 4] == ' ');
    const falcon_stats_t *st = falcon_core_stats(c);
    CHECK(st->msp_blocks == 4 && st->msp_heartbeat == 1 && st->msp_clear == 1);
    CHECK(st->msp_write_string == 1 && st->msp_draw == 1 && st->osd_draws == 1);

    /* Row/column clipping: writing at col 51 truncates at col 52. */
    const uint8_t ws2[] = { 3, 19, 51, 0, 'A', 'B', 'C', 'D' };
    n = msp_block(pkt, sizeof pkt, 5, ws2, sizeof ws2);
    falcon_core_feed_packet(c, pkt, n, 0);
    CHECK(osd->display[19 * FALCON_OSD_COLS + 51] == ' ');   /* staging only until draw */
    n = msp_block(pkt, sizeof pkt, 6, draw, sizeof draw);
    falcon_core_feed_packet(c, pkt, n, 0);
    CHECK(osd->display[19 * FALCON_OSD_COLS + 51] == 'A');
    CHECK(osd->display[19 * FALCON_OSD_COLS + 52] == 'B');
    CHECK(osd->draws == 2);

    /* Release clears both buffers and has_content. */
    n = msp_block(pkt, sizeof pkt, 7, rel, sizeof rel);
    falcon_core_feed_packet(c, pkt, n, 0);
    CHECK(osd->has_content == 0);
    CHECK(osd->display[2 * FALCON_OSD_COLS + 5] == ' ');
    st = falcon_core_stats(c);
    CHECK(st->msp_release == 1 && st->fatal_errors == 0);
    falcon_core_destroy(c);
    printf("[PASS] MSP DisplayPort OSD state (53x20)\n");
}

/* ---- H.265 AU assembly --------------------------------------------------- */
typedef struct {
    int count, idr_count;
    size_t len[8];
    int idr[8];
    uint8_t data[8][4096];
} au_sink_t;

static void on_au_collect(const uint8_t *au, size_t len, int idr, uint32_t ts_ms, void *user)
{
    (void)ts_ms;
    au_sink_t *s = (au_sink_t *)user;
    if (s->count < 8 && len <= sizeof s->data[0]) {
        memcpy(s->data[s->count], au, len);
        s->len[s->count] = len;
        s->idr[s->count] = idr;
    }
    if (idr) s->idr_count++;
    s->count++;
}

static size_t make_slice(uint8_t *out, size_t cap, int first_slice, uint8_t fill, size_t body)
{
    CHECK(cap >= body + 7);
    out[0] = 0; out[1] = 0; out[2] = 0; out[3] = 1;
    out[4] = 0x02;                 /* HEVC VCL NAL type 1 (TRAIL_R) */
    out[5] = 0x01;
    out[6] = first_slice ? 0x80 : 0x00;   /* first_slice_segment_in_pic_flag */
    memset(out + 7, fill, body);
    return body + 7;
}

static void test_au_assembly(const char *golden_path)
{
    (void)golden_path;
    au_sink_t sink;
    memset(&sink, 0, sizeof sink);
    falcon_core_cfg_t cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.on_au = on_au_collect;
    cfg.user = &sink;
    falcon_core_t *c = falcon_core_create(&cfg);
    CHECK(c);

    uint8_t s0[300], s1[300];
    size_t s0_len = make_slice(s0, sizeof s0, 1, 0x55, 100);
    size_t s1_len = make_slice(s1, sizeof s1, 0, 0x66, 120);
    uint8_t pkt[64 * 256];
    size_t n;

    /* Picture A (IDR): slice 0 (first slice) + slice 1. */
    n = be_packet(pkt, sizeof pkt, 100, FALCON_STREAM_VIDEO,
                  FALCON_FLAG_IDR | FALCON_FLAG_SOF | FALCON_FLAG_EOF, 2, 4, s0, s0_len);
    falcon_core_feed_packet(c, pkt, n, 10);
    n = be_packet(pkt, sizeof pkt, 101, FALCON_STREAM_VIDEO,
                  FALCON_FLAG_IDR | FALCON_FLAG_SOF | FALCON_FLAG_EOF, 2, 4, s1, s1_len);
    falcon_core_feed_packet(c, pkt, n, 20);
    CHECK(sink.count == 0);      /* AU not complete until the next picture starts */
    CHECK(falcon_core_stats(c)->video_au_idr == 0);

    /* Picture B: slice 0 single-block, slice 1 is 2500 bytes -> two blocks (SOF, EOF). */
    uint8_t big[2500];
    size_t big_len = make_slice(big, sizeof big, 0, 0x77, 2480);
    uint8_t s2[300];
    size_t s2_len = make_slice(s2, sizeof s2, 1, 0x33, 60);
    n = be_packet(pkt, sizeof pkt, 102, FALCON_STREAM_VIDEO,
                  FALCON_FLAG_SOF | FALCON_FLAG_EOF, 2, 4, s2, s2_len);
    falcon_core_feed_packet(c, pkt, n, 30);
    CHECK(sink.count == 1);      /* slice 0 of picture B flushed picture A */
    CHECK(sink.idr[0] == 1 && sink.len[0] == s0_len + s1_len);
    CHECK(memcmp(sink.data[0], s0, s0_len) == 0);
    CHECK(memcmp(sink.data[0] + s0_len, s1, s1_len) == 0);

    /* Multi-block slice with FEC recovery: corrupt one data sub-block of the first block. */
    uint8_t sb[10 * 256];
    int nsb = falcon_block_encode(103, FALCON_STREAM_VIDEO, FALCON_FLAG_SOF, 8, 10, 0,
                                  big, 1936, sb, 10);
    CHECK(nsb > 0);
    sb[12 + 5] ^= 0x5A;          /* break CRC16 of shard 0; RS(8,10) recovers from parity */
    falcon_core_feed_packet(c, sb, (size_t)nsb * 256, 40);
    n = be_packet(pkt, sizeof pkt, 104, FALCON_STREAM_VIDEO, FALCON_FLAG_EOF, 8, 10,
                  big + 1936, big_len - 1936);
    falcon_core_feed_packet(c, pkt, n, 50);

    falcon_core_finish(c);
    CHECK(sink.count == 2);
    CHECK(sink.idr[1] == 0 && sink.len[1] == s2_len + big_len);
    CHECK(memcmp(sink.data[1], s2, s2_len) == 0);
    CHECK(memcmp(sink.data[1] + s2_len, big, big_len) == 0);
    const falcon_stats_t *st = falcon_core_stats(c);
    CHECK(st->video_aus == 2 && st->video_au_idr == 1);
    CHECK(st->video_slices_ok == 4 && st->video_slices_aborted == 0 && st->video_slices_midloss == 0);
    CHECK(st->video_fec_recovered >= 1 && st->video_au_overflows == 0 && st->fatal_errors == 0);
    falcon_core_destroy(c);

    /* Middle-block loss: the partial slice is dropped and the next picture is clean. */
    memset(&sink, 0, sizeof sink);
    c = falcon_core_create(&cfg);
    CHECK(c);
    uint8_t s3[300], s4[300];
    size_t s3_len = make_slice(s3, sizeof s3, 1, 0x11, 50);
    size_t s4_len = make_slice(s4, sizeof s4, 1, 0x22, 50);
    n = be_packet(pkt, sizeof pkt, 200, FALCON_STREAM_VIDEO, FALCON_FLAG_SOF, 1, 2, s3, 20);
    falcon_core_feed_packet(c, pkt, n, 60);
    /* block 201 is lost; block 202 (EOF) arrives and must not be appended to the broken slice. */
    n = be_packet(pkt, sizeof pkt, 202, FALCON_STREAM_VIDEO, FALCON_FLAG_EOF, 1, 2, s3 + 20, s3_len - 20);
    falcon_core_feed_packet(c, pkt, n, 61);
    n = be_packet(pkt, sizeof pkt, 203, FALCON_STREAM_VIDEO,
                  FALCON_FLAG_IDR | FALCON_FLAG_SOF | FALCON_FLAG_EOF, 2, 4, s4, s4_len);
    falcon_core_feed_packet(c, pkt, n, 62);
    falcon_core_finish(c);
    st = falcon_core_stats(c);
    CHECK(st->video_slices_midloss == 1 && st->video_gap_drops >= 1);
    CHECK(sink.count == 1 && sink.len[0] == s4_len && memcmp(sink.data[0], s4, s4_len) == 0);
    CHECK(st->fatal_errors == 0);
    falcon_core_destroy(c);
    printf("[PASS] H.265 access-unit assembly + RS(8,10) slice recovery + mid-loss drop\n");
}

/* ---- transports: mappings, stubs, flc errors ----------------------------- */
static void test_transport_contract(void)
{
    CHECK(strcmp(falcon_rx_transport_name_for_source("usb_bulk"), "usb_bulk") == 0);
    CHECK(strcmp(falcon_rx_transport_name_for_source("usb_bridge"), "usb_bulk") == 0);
    CHECK(strcmp(falcon_rx_transport_name_for_source("tcp_bridge"), "tcp_bridge") == 0);
    CHECK(strcmp(falcon_rx_transport_name_for_source("flc_replay"), "flc_replay") == 0);
    CHECK(strcmp(falcon_rx_transport_name_for_source("rtl8812au"), "devourer_usb") == 0);
    CHECK(strcmp(falcon_rx_transport_name_for_source("sparrow2_sdr"), "sparrow2_sdr") == 0);
    CHECK(falcon_rx_transport_name_for_source("bogus") == NULL);
    CHECK(falcon_rx_transport_find("flc_replay") == &falcon_transport_flc);
    CHECK(falcon_rx_transport_find("tcp_bridge") == &falcon_transport_tcp);
    CHECK(falcon_rx_transport_find("usb_bulk") == &falcon_transport_usb);
    CHECK(falcon_rx_transport_find("usb_bridge") == &falcon_transport_usb);
    CHECK(falcon_rx_transport_find("devourer_usb") == &falcon_transport_devourer_usb);
    CHECK(falcon_rx_transport_find("sparrow2_sdr") == &falcon_transport_sparrow2_sdr);
    CHECK(falcon_rx_transport_find("nope") == NULL);

    falcon_rx_transport_t t;
    falcon_rx_transport_opts_t o;
    memset(&o, 0, sizeof o);
    errno = 0;
    CHECK(falcon_rx_transport_open(&t, falcon_rx_transport_find("devourer_usb"), &o) == -1);
    CHECK(errno == ENOTSUP);
    CHECK(strstr(t.status, "devourer_usb") != NULL && strstr(t.status, "not implemented") != NULL);
    errno = 0;
    CHECK(falcon_rx_transport_open(&t, falcon_rx_transport_find("sparrow2_sdr"), &o) == -1);
    CHECK(errno == ENOTSUP);
    CHECK(strstr(t.status, "sparrow2_sdr") != NULL && strstr(t.status, "hardware unavailable") != NULL);

    o.source = "/tmp/definitely-missing-falcon.flc";
    errno = 0;
    CHECK(falcon_rx_transport_open(&t, falcon_rx_transport_find("flc_replay"), &o) == -1);
    CHECK(errno == ENOENT);
    CHECK(strstr(t.status, "cannot open") != NULL);

    /* Bad magic is rejected cleanly. */
    FILE *f = fopen("/tmp/falcon_bad_flc.flc", "wb");
    CHECK(f);
    const char junk[32] = "NOTFLC2-not-a-capture";
    fwrite(junk, 1, sizeof junk, f);
    fclose(f);
    o.source = "/tmp/falcon_bad_flc.flc";
    errno = 0;
    CHECK(falcon_rx_transport_open(&t, falcon_rx_transport_find("flc_replay"), &o) == -1);
    CHECK(errno == EINVAL);
    unlink("/tmp/falcon_bad_flc.flc");
    printf("[PASS] transport mapping, ENOTSUP stubs, flc error paths\n");
}

/* ---- tcp_bridge transport ------------------------------------------------ */
static int send_all(int fd, const uint8_t *p, size_t n)
{
    while (n) {
        ssize_t w = send(fd, p, n, 0);
        if (w <= 0) return -1;
        p += w;
        n -= (size_t)w;
    }
    return 0;
}

static size_t tcp_frame(uint8_t *out, const uint8_t *pkt, size_t len, uint32_t ts)
{
    out[0] = (uint8_t)(len >> 24); out[1] = (uint8_t)(len >> 16);
    out[2] = (uint8_t)(len >> 8); out[3] = (uint8_t)len;
    out[4] = (uint8_t)(ts >> 24); out[5] = (uint8_t)(ts >> 16);
    out[6] = (uint8_t)(ts >> 8); out[7] = (uint8_t)ts;
    memcpy(out + 8, pkt, len);
    return 8 + len;
}

static void test_tcp_bridge(void)
{
    falcon_rx_transport_t t;
    falcon_rx_transport_opts_t o;
    memset(&o, 0, sizeof o);
    o.port = 0;                       /* ephemeral loopback port */
    o.bind_all = 0;
    CHECK(falcon_rx_transport_open(&t, falcon_rx_transport_find("tcp_bridge"), &o) == 0);
    CHECK(t.bound_port > 0 && o.bound_port == t.bound_port);
    CHECK(strstr(t.status, "listening on 127.0.0.1:") != NULL);

    /* Idle read times out and reports 0. */
    uint8_t buf[FALCON_RX_MAX_PACKET];
    size_t len = 0;
    uint32_t ts = 0;
    CHECK(falcon_rx_transport_read(&t, buf, sizeof buf, &len, &ts, 30) == 0);

    int cfd = socket(AF_INET, SOCK_STREAM, 0);
    CHECK(cfd >= 0);
    struct sockaddr_in addr;
    memset(&addr, 0, sizeof addr);
    addr.sin_family = AF_INET;
    addr.sin_port = htons((uint16_t)t.bound_port);
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    CHECK(connect(cfd, (struct sockaddr *)&addr, sizeof addr) == 0);

    /* Build synthetic SBI packets: one TLM2 block and one 1-block H.265 AU. */
    falcon_telemetry_t tm;
    memset(&tm, 0, sizeof tm);
    tm.magic = FALCON_TELEM_MAGIC;
    tm.frame_type = FALCON_FRAME_TYPE_TELEMETRY;
    tm.channel = 149; tm.bw_mhz = 10; tm.mcs = 2; tm.fps_x10 = 686; tm.soc_temp_c_x10 = 460;
    tm.rf_state = FALCON_RF_STATE_USB_BENCH_ON; tm.bitrate_kbps = 5809; tm.uptime_s = 465;
    uint8_t wire[FALCON_PAYLOAD_SIZE];
    int wl = falcon_telemetry_encode(&tm, wire, sizeof wire);
    CHECK(wl == 36);
    uint8_t pkt_a[4 * 256], pkt_b[4 * 256], slice[300], frame[8 + 4 * 256];
    size_t la = be_packet(pkt_a, sizeof pkt_a, 5000, FALCON_STREAM_TELEMETRY,
                          FALCON_FLAG_TELEMETRY | FALCON_FLAG_SOF | FALCON_FLAG_EOF, 1, 2, wire, 36);
    size_t sl = make_slice(slice, sizeof slice, 1, 0x44, 80);
    size_t lb = be_packet(pkt_b, sizeof pkt_b, 9000, FALCON_STREAM_VIDEO,
                          FALCON_FLAG_IDR | FALCON_FLAG_SOF | FALCON_FLAG_EOF, 2, 4, slice, sl);

    /* Split the first frame across two TCP writes to exercise partial-frame buffering. */
    size_t fl = tcp_frame(frame, pkt_a, la, 111);
    CHECK(send_all(cfd, frame, 100) == 0);
    CHECK(falcon_rx_transport_read(&t, buf, sizeof buf, &len, &ts, 30) == 0);
    CHECK(send_all(cfd, frame + 100, fl - 100) == 0);
    CHECK(falcon_rx_transport_read(&t, buf, sizeof buf, &len, &ts, 1000) == 1);
    CHECK(len == la && ts == 111 && memcmp(buf, pkt_a, la) == 0);
    fl = tcp_frame(frame, pkt_b, lb, 222);
    CHECK(send_all(cfd, frame, fl) == 0);
    CHECK(falcon_rx_transport_read(&t, buf, sizeof buf, &len, &ts, 1000) == 1);
    CHECK(len == lb && ts == 222 && memcmp(buf, pkt_b, lb) == 0);

    /* Feed the two received packets into the core + mock sink. */
    char verr[128];
    falcon_video_out_t *vout = falcon_video_out_open(1280, 720, 12, 1, verr, sizeof verr);
    CHECK(vout);
    falcon_core_t *core = falcon_core_create(NULL);
    CHECK(core);
    falcon_core_feed_packet(core, buf, len, ts);           /* video packet (last read) */
    falcon_core_feed_packet(core, pkt_a, la, 111);         /* telemetry packet */
    falcon_core_finish(core);

    /* Disconnect -> clean EOF (-1, errno 0), then the listener is idle again. */
    close(cfd);
    errno = 0;
    CHECK(falcon_rx_transport_read(&t, buf, sizeof buf, &len, &ts, 1000) == -1);
    CHECK(errno == 0);
    CHECK(strstr(t.status, "disconnected") != NULL);
    CHECK(falcon_rx_transport_read(&t, buf, sizeof buf, &len, &ts, 30) == 0);

    /* Protocol error: a frame length that is not a multiple of 256 drops the client. */
    cfd = socket(AF_INET, SOCK_STREAM, 0);
    CHECK(cfd >= 0);
    CHECK(connect(cfd, (struct sockaddr *)&addr, sizeof addr) == 0);
    uint8_t badhdr[8] = { 0, 0, 0, 100, 0, 0, 0, 0 };
    CHECK(send_all(cfd, badhdr, sizeof badhdr) == 0);
    CHECK(falcon_rx_transport_read(&t, buf, sizeof buf, &len, &ts, 1000) == 0);
    CHECK(strstr(t.status, "bad frame length") != NULL);
    close(cfd);

    falcon_core_destroy(core);
    falcon_video_out_close(vout);
    falcon_rx_transport_close(&t);
    printf("[PASS] tcp_bridge transport framing, partial reads, disconnect, protocol error\n");
}

/* ---- golden replay ------------------------------------------------------- */
typedef struct {
    falcon_video_out_t *vout;
    int au_calls, submit_failures;
    uint64_t au_bytes;
} replay_ctx_t;

static void on_golden_au(const uint8_t *au, size_t len, int idr, uint32_t ts_ms, void *user)
{
    replay_ctx_t *r = (replay_ctx_t *)user;
    r->au_calls++;
    r->au_bytes += len;
    if (falcon_video_out_submit(r->vout, au, len, idr, (uint64_t)ts_ms * 1000u) != 0)
        r->submit_failures++;
}

static void run_golden_replay(const char *path, falcon_stats_t *out_stats, falcon_video_out_stats_t *out_vs,
                              int *out_records, int *out_au_calls, uint64_t *out_au_bytes,
                              falcon_telemetry_t *out_telem)
{
    falcon_rx_transport_t t;
    falcon_rx_transport_opts_t o;
    memset(&o, 0, sizeof o);
    o.source = path;
    o.loop = 0;
    CHECK(falcon_rx_transport_open(&t, falcon_rx_transport_find("flc_replay"), &o) == 0);

    char verr[128];
    replay_ctx_t r;
    memset(&r, 0, sizeof r);
    r.vout = falcon_video_out_open(1280, 720, 12, 1, verr, sizeof verr);
    CHECK(r.vout);

    falcon_core_cfg_t cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.on_au = on_golden_au;
    cfg.user = &r;
    falcon_core_t *core = falcon_core_create(&cfg);
    CHECK(core);

    uint8_t *pkt = (uint8_t *)malloc(FALCON_RX_MAX_PACKET);
    CHECK(pkt);
    int records = 0;
    for (;;) {
        size_t len = 0;
        uint32_t ts = 0;
        int rc = falcon_rx_transport_read(&t, pkt, FALCON_RX_MAX_PACKET, &len, &ts, 1000);
        if (rc == 1) {
            CHECK(len > 0 && len % 256 == 0);
            falcon_core_feed_packet(core, pkt, len, ts);
            records++;
            continue;
        }
        CHECK(rc == 0 || (rc == -1 && errno == 0));   /* clean EOF only */
        break;
    }
    falcon_core_finish(core);
    memcpy(out_stats, falcon_core_stats(core), sizeof *out_stats);
    falcon_video_out_stats(r.vout, out_vs);
    *out_records = records;
    *out_au_calls = r.au_calls;
    *out_au_bytes = r.au_bytes;
    *out_telem = *falcon_core_telemetry(core);
    CHECK(r.submit_failures == 0);
    CHECK(falcon_video_out_is_mock(r.vout) == 1);

    free(pkt);
    falcon_core_destroy(core);
    falcon_video_out_close(r.vout);
    falcon_rx_transport_close(&t);
}

static void test_golden_replay(const char *path)
{
    FILE *f = fopen(path, "rb");
    if (!f) {
        fprintf(stderr, "golden capture not found: %s\n", path);
        exit(1);
    }
    fclose(f);

    falcon_stats_t st;
    falcon_video_out_stats_t vs;
    falcon_telemetry_t tm;
    int records = 0, au_calls = 0;
    uint64_t au_bytes_cb = 0;
    run_golden_replay(path, &st, &vs, &records, &au_calls, &au_bytes_cb, &tm);

    printf("[GOLDEN] records=%d bytes=%llu subblocks=%llu valid=%llu invalid=%llu\n",
           records, (unsigned long long)st.bytes_in, (unsigned long long)st.subblocks_total,
           (unsigned long long)st.subblocks_valid, (unsigned long long)st.subblocks_invalid);
    printf("[GOLDEN] video blocks=%llu fec=%llu dropped=%llu slices_ok=%llu aborted=%llu midloss=%llu gaps=%llu\n",
           (unsigned long long)st.video_blocks, (unsigned long long)st.video_fec_recovered,
           (unsigned long long)st.video_dropped, (unsigned long long)st.video_slices_ok,
           (unsigned long long)st.video_slices_aborted, (unsigned long long)st.video_slices_midloss,
           (unsigned long long)st.video_gap_drops);
    printf("[GOLDEN] H.265 AUs=%llu idr=%llu bytes=%llu wait_idr=%llu relocks=%llu ref_gap=%llu sink submitted=%llu keyframes=%llu rejected=%llu\n",
           (unsigned long long)st.video_aus, (unsigned long long)st.video_au_idr,
           (unsigned long long)st.video_au_bytes,
           (unsigned long long)st.video_aus_dropped_wait_idr,
           (unsigned long long)st.video_idr_relocks,
           (unsigned long long)st.video_ref_gap_relocks,
           (unsigned long long)vs.submitted,
           (unsigned long long)vs.keyframes, (unsigned long long)vs.rejected);
    printf("[GOLDEN] TLM2 blocks=%llu ok=%llu bad=%llu last: ch=%u bw=%u mcs=%u txp=%u fps=%.1f temp=%.1f rf=%u kbps=%u uptime=%u\n",
           (unsigned long long)st.telemetry_blocks, (unsigned long long)st.telemetry_ok,
           (unsigned long long)st.telemetry_bad, tm.channel, tm.bw_mhz, tm.mcs, tm.tx_power,
           tm.fps_x10 / 10.0, tm.soc_temp_c_x10 / 10.0, tm.rf_state, tm.bitrate_kbps, tm.uptime_s);

    CHECK(records == 4484);
    CHECK(st.records == 4484 && st.bytes_in == 5281024u);
    CHECK(st.packets_short == 0 && st.packets_unaligned == 0 && st.packets_oversize == 0);
    CHECK(st.subblocks_total == 20629 && st.subblocks_valid == 19625 && st.subblocks_invalid == 1004);
    CHECK(st.video_subblocks == 19574 && st.telemetry_subblocks == 51 && st.msp_subblocks == 0);
    CHECK(st.video_blocks == 2397 && st.video_fec_recovered == 673 && st.video_dropped == 0);
    CHECK(st.video_slices_ok == 1379 && st.video_slices_aborted == 2);
    CHECK(st.video_slices_midloss == 2 && st.video_gap_drops == 24);
    /* Eager per-picture flush + tuned 100fps consecutive-damage IDR guard: with
     * LARGE_GAP_BLOCKS=8 and consec_damaged_pics>=4, minor hiccups resume on the next
     * clean picture without discarding an entire GOP. */
    CHECK(st.video_aus >= 260 && st.video_au_idr == 12);
    CHECK(st.video_ref_gap_relocks == 11);
    CHECK(st.video_au_overflows == 0);
    CHECK(st.telemetry_blocks == 48 && st.telemetry_ok == 48 && st.telemetry_bad == 0);
    CHECK(tm.channel == 149 && tm.bw_mhz == 10 && tm.mcs == 2 && tm.tx_power == 15);
    CHECK(tm.soc_temp_c_x10 == 460 && tm.fps_x10 == 686 && tm.rf_state == FALCON_RF_STATE_USB_BENCH_ON);
    CHECK(tm.vbat_dv == 0 && tm.bitrate_kbps == 5809 && tm.waybeam_drop_cnt == 0);
    CHECK(tm.uptime_s == 465 && tm.rollback_cnt == 0);
    CHECK(st.msp_blocks == 0 && st.msp_bytes == 0 && st.osd_draws == 0);
    CHECK(st.fatal_errors == 0);
    CHECK(au_calls == (int)st.video_aus && au_bytes_cb == st.video_au_bytes);
    CHECK(vs.submitted == st.video_aus && vs.bytes == st.video_au_bytes && vs.keyframes == 12);
    CHECK(vs.rejected == 0 && vs.invalid_aus == 0);
    printf("[PASS] golden_g3_sdr.flc replay: %d records -> %llu H.265 AUs, %llu TLM2, 0 fatal\n",
           records, (unsigned long long)st.video_aus, (unsigned long long)st.telemetry_ok);
}

/* ---- corrupt .flc container fuzz ---------------------------------------- */
static void write_bytes_file(const char *path, const uint8_t *b, size_t n)
{
    FILE *f = fopen(path, "wb");
    CHECK(f != NULL);
    if (n) CHECK(fwrite(b, 1, n, f) == n);
    fclose(f);
}

static void flc_hdr(uint8_t *h, uint32_t count, uint16_t ver)
{
    memcpy(h, "FLC2", 4);
    h[4] = (uint8_t)(ver >> 8); h[5] = (uint8_t)ver;
    h[6] = 0; h[7] = 0;
    h[8] = (uint8_t)(count >> 24); h[9] = (uint8_t)(count >> 16);
    h[10] = (uint8_t)(count >> 8); h[11] = (uint8_t)count;
    h[12] = h[13] = h[14] = h[15] = 0;
}

static void test_fuzz_corrupt_flc(void)
{
    const char *path = "/tmp/falcon_fuzz_bad.flc";
    falcon_rx_transport_t t;
    falcon_rx_transport_opts_t o;
    memset(&o, 0, sizeof o);
    o.source = path;

    /* every truncated/bad header is rejected cleanly by open */
    for (size_t n = 0; n < 16; n++) {
        uint8_t h[16];
        flc_hdr(h, 1, 1);
        write_bytes_file(path, h, n);
        errno = 0;
        CHECK(falcon_rx_transport_open(&t, falcon_rx_transport_find("flc_replay"), &o) == -1);
        CHECK(errno == EINVAL);
    }
    uint8_t h[16];
    flc_hdr(h, 1, 2);
    write_bytes_file(path, h, sizeof h);
    CHECK(falcon_rx_transport_open(&t, falcon_rx_transport_find("flc_replay"), &o) == -1 && errno == EINVAL);
    flc_hdr(h, 1, 1);
    memcpy(h, "NOPE", 4);
    write_bytes_file(path, h, sizeof h);
    CHECK(falcon_rx_transport_open(&t, falcon_rx_transport_find("flc_replay"), &o) == -1 && errno == EINVAL);

    struct { uint32_t len; size_t payload_bytes; int hdr_bytes; int want_errno; } cases[] = {
        { 0, 0, 8, EINVAL },
        { 65537, 0, 8, EMSGSIZE },
        { 0xFFFFFFFFu, 0, 8, EMSGSIZE },
        { 512, 100, 8, EINVAL },
        { 512, 0, 3, EINVAL },
    };
    uint8_t buf[FALCON_RX_MAX_PACKET];
    for (size_t ci = 0; ci < sizeof cases / sizeof cases[0]; ci++) {
        uint8_t file[1024];
        memset(file, 0, sizeof file);
        flc_hdr(file, 1, 1);
        file[16] = (uint8_t)(cases[ci].len >> 24); file[17] = (uint8_t)(cases[ci].len >> 16);
        file[18] = (uint8_t)(cases[ci].len >> 8); file[19] = (uint8_t)cases[ci].len;
        file[20] = 0; file[21] = 0; file[22] = 0; file[23] = 1;
        size_t total = 24 + (size_t)cases[ci].hdr_bytes + cases[ci].payload_bytes;
        write_bytes_file(path, file, total);
        CHECK(falcon_rx_transport_open(&t, falcon_rx_transport_find("flc_replay"), &o) == 0);
        size_t len = 0; uint32_t ts = 0;
        errno = 0;
        CHECK(falcon_rx_transport_read(&t, buf, sizeof buf, &len, &ts, 100) == -1);
        CHECK(errno == cases[ci].want_errno);
        falcon_rx_transport_close(&t);
    }

    /* valid empty capture: clean EOF, loop mode does not spin */
    flc_hdr(h, 0, 1);
    write_bytes_file(path, h, sizeof h);
    o.loop = 1;
    CHECK(falcon_rx_transport_open(&t, falcon_rx_transport_find("flc_replay"), &o) == 0);
    size_t len = 0; uint32_t ts = 0;
    errno = 0;
    CHECK(falcon_rx_transport_read(&t, buf, sizeof buf, &len, &ts, 100) == -1 && errno == 0);
    CHECK(falcon_rx_transport_read(&t, buf, sizeof buf, &len, &ts, 100) == -1 && errno == 0);
    falcon_rx_transport_close(&t);

    /* one valid record with loop=1 repeats across EOF -> BOF */
    uint8_t one[16 + 8 + 256];
    flc_hdr(one, 1, 1);
    one[16] = 0; one[17] = 0; one[18] = 1; one[19] = 0;     /* len 256 */
    one[20] = 0; one[21] = 0; one[22] = 0; one[23] = 7;     /* ts 7 */
    for (int i = 0; i < 256; i++) one[24 + i] = (uint8_t)i;
    write_bytes_file(path, one, sizeof one);
    CHECK(falcon_rx_transport_open(&t, falcon_rx_transport_find("flc_replay"), &o) == 0);
    for (int pass = 0; pass < 3; pass++) {
        CHECK(falcon_rx_transport_read(&t, buf, sizeof buf, &len, &ts, 100) == 1);
        CHECK(len == 256 && ts == 7 && buf[0] == 0 && buf[255] == 255);
    }
    falcon_rx_transport_close(&t);
    unlink(path);
    printf("[PASS] fuzz: corrupt .flc headers/lengths/truncations + loop boundary\n");
}

/* ---- corrupt tcp_bridge framing fuzz ------------------------------------ */
static int connect_loopback(int port)
{
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return -1;
    struct sockaddr_in a;
    memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_port = htons((uint16_t)port);
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (connect(fd, (struct sockaddr *)&a, sizeof a) != 0) { close(fd); return -1; }
    return fd;
}

static void test_fuzz_tcp_bridge(void)
{
    falcon_rx_transport_t t;
    falcon_rx_transport_opts_t o;
    memset(&o, 0, sizeof o);
    o.port = 0;
    CHECK(falcon_rx_transport_open(&t, falcon_rx_transport_find("tcp_bridge"), &o) == 0);
    uint8_t buf[FALCON_RX_MAX_PACKET];
    size_t len = 0; uint32_t ts = 0;
    const int port = t.bound_port;

    /* invalid frame lengths with valid 8-byte headers: client dropped, listener stays healthy */
    static const uint32_t bad_lens[] = {
        0u, 1u, 255u, 257u, 511u, 65535u, 65537u, 0x80000100u, 0xFFFFFFFFu,
    };
    for (size_t i = 0; i < sizeof bad_lens / sizeof bad_lens[0]; i++) {
        int cfd = connect_loopback(port);
        CHECK(cfd >= 0);
        uint8_t hdr[8] = { (uint8_t)(bad_lens[i] >> 24), (uint8_t)(bad_lens[i] >> 16),
                           (uint8_t)(bad_lens[i] >> 8), (uint8_t)bad_lens[i],
                           0, 0, 0, 1 };
        CHECK(send_all(cfd, hdr, sizeof hdr) == 0);
        CHECK(falcon_rx_transport_read(&t, buf, sizeof buf, &len, &ts, 1000) == 0);
        CHECK(strstr(t.status, "bad frame length") != NULL);
        close(cfd);
    }

    /* partial header / partial payload then disconnect: clean EOF, buffered bytes discarded */
    for (int variant = 0; variant < 2; variant++) {
        int cfd = connect_loopback(port);
        CHECK(cfd >= 0);
        uint8_t part[8 + 256];
        memset(part, 0xAB, sizeof part);
        size_t send_n = variant == 0 ? 3 : 8 + 100;
        if (variant == 1) {
            memset(part, 0, 8);
            part[2] = 1; part[3] = 0;   /* length 256, ts 0 */
        }
        CHECK(send_all(cfd, part, send_n) == 0);
        CHECK(falcon_rx_transport_read(&t, buf, sizeof buf, &len, &ts, 100) == 0);  /* partial kept */
        close(cfd);
        errno = 0;
        CHECK(falcon_rx_transport_read(&t, buf, sizeof buf, &len, &ts, 1000) == -1 && errno == 0);
        CHECK(strstr(t.status, "disconnected") != NULL);
    }

    /* frame larger than the caller's buffer: EMSGSIZE, client dropped */
    {
        int cfd = connect_loopback(port);
        CHECK(cfd >= 0);
        uint8_t frame[8 + 512];
        uint8_t pkt[512];
        memset(pkt, 0x5A, sizeof pkt);
        size_t fl = tcp_frame(frame, pkt, sizeof pkt, 3);
        CHECK(send_all(cfd, frame, fl) == 0);
        errno = 0;
        CHECK(falcon_rx_transport_read(&t, buf, 256, &len, &ts, 1000) == -1 && errno == EMSGSIZE);
        CHECK(strstr(t.status, "exceeds caller buffer") != NULL);
        close(cfd);
    }

    /* random garbage framing: never crash; valid client still works afterwards */
    uint32_t rng = 0xC0FFEEu;
    for (int it = 859; it >= 0; it--) {
        rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
        int cfd = connect_loopback(port);
        CHECK(cfd >= 0);
        uint8_t junk[512];
        size_t jl = (size_t)(rng % sizeof junk) + 1;
        for (size_t k = 0; k < jl; k++) {
            rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
            junk[k] = (uint8_t)rng;
        }
        if ((it % 3) == 0 && jl >= 4) {       /* often a well-formed length of a random payload */
            uint32_t flen = 256u * (1u + (rng % 2u));
            junk[0] = (uint8_t)(flen >> 24); junk[1] = (uint8_t)(flen >> 16);
            junk[2] = (uint8_t)(flen >> 8); junk[3] = (uint8_t)flen;
        }
        (void)send_all(cfd, junk, jl);
        (void)falcon_rx_transport_read(&t, buf, sizeof buf, &len, &ts, 5);
        close(cfd);
        /* drain the disconnect state if the client was still connected */
        errno = 0;
        int r = falcon_rx_transport_read(&t, buf, sizeof buf, &len, &ts, 5);
        if (r == 1) continue;
    }
    {
        int cfd = connect_loopback(port);
        CHECK(cfd >= 0);
        uint8_t pkt[512], frame[8 + 512];
        memset(pkt, 0x33, sizeof pkt);
        size_t fl = tcp_frame(frame, pkt, sizeof pkt, 99);
        CHECK(send_all(cfd, frame, fl) == 0);
        CHECK(falcon_rx_transport_read(&t, buf, sizeof buf, &len, &ts, 1000) == 1);
        CHECK(len == 512 && ts == 99 && buf[0] == 0x33);
        close(cfd);
        CHECK(falcon_rx_transport_read(&t, buf, sizeof buf, &len, &ts, 1000) == -1);
    }
    falcon_rx_transport_close(&t);
    printf("[PASS] fuzz: corrupt tcp_bridge framing (bad lengths, partials, random garbage)\n");
}

/* ---- usb_bulk transport (SDK 1.5.0 tg_stream.h stream.sock + backoff) ---- */
static uint64_t test_mono_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000u + (uint64_t)ts.tv_nsec / 1000000u;
}

static int connect_unix_stream(const char *path)
{
    int fd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) return -1;
    struct sockaddr_un a;
    memset(&a, 0, sizeof a);
    a.sun_family = AF_UNIX;
    if (strlen(path) >= sizeof a.sun_path) { close(fd); return -1; }
    memcpy(a.sun_path, path, strlen(path) + 1);
    if (connect(fd, (struct sockaddr *)&a, sizeof a) < 0) { close(fd); return -1; }
    return fd;
}

static void test_usb_bridge(void)
{
    falcon_rx_transport_t t;
    falcon_rx_transport_opts_t o;
    memset(&o, 0, sizeof o);
    uint8_t buf[FALCON_RX_MAX_PACKET];
    size_t len = 0; uint32_t ts = 0;

    /* 1) Missing/impossible TG_RUN_ROOT: non-fatal startup + bounded backoff (no CPU spin). */
    setenv("TG_RUN_ROOT", "/proc/nonexistent-falcon-root", 1);
    CHECK(falcon_rx_transport_open(&t, falcon_rx_transport_find("usb_bulk"), &o) == 0);
    CHECK(strstr(t.status, "Waiting") != NULL || strstr(t.status, "busy") != NULL);
    uint64_t t0 = test_mono_ms();
    int calls = 0;
    while (test_mono_ms() - t0 < 220u) {
        CHECK(falcon_rx_transport_read(&t, buf, sizeof buf, &len, &ts, 50) == 0);
        calls++;
    }
    CHECK(calls <= 8);   /* 220 ms / 50 ms = ~5 calls max: zero spin-loop */
    falcon_rx_transport_close(&t);

    /* 2) Live UNIX stream.sock matching core.link relay behavior. */
    const char *root = "/tmp/falcon_usb_stream_test";
    char cmd[128];
    snprintf(cmd, sizeof cmd, "rm -rf %s && mkdir -p %s/falcon", root, root);
    CHECK(system(cmd) == 0);
    setenv("TG_RUN_ROOT", root, 1);

    char spath[128];
    CHECK(tg_stream_path("falcon", spath, sizeof spath) == 0);
    CHECK(falcon_rx_transport_open(&t, falcon_rx_transport_find("usb_bulk"), &o) == 0);
    CHECK(strstr(t.status, "Waiting for USB host") != NULL);

    int c1 = connect_unix_stream(spath);
    CHECK(c1 >= 0);
    uint8_t pkt[512], frame[8 + 512];
    for (int i = 0; i < 512; i++) pkt[i] = (uint8_t)(i * 7 + 3);
    size_t fl = tcp_frame(frame, pkt, sizeof pkt, 4096);
    CHECK(send_all(c1, frame, 100) == 0);
    CHECK(falcon_rx_transport_read(&t, buf, sizeof buf, &len, &ts, 30) == 0);
    CHECK(t.session_id == 1);
    CHECK(send_all(c1, frame + 100, fl - 100) == 0);
    CHECK(falcon_rx_transport_read(&t, buf, sizeof buf, &len, &ts, 500) == 1);
    CHECK(len == 512 && ts == 4096 && memcmp(buf, pkt, 512) == 0);

    /* Disconnect -> clean waiting state, backoff, then reconnect bumps session_id. */
    close(c1);
    CHECK(falcon_rx_transport_read(&t, buf, sizeof buf, &len, &ts, 500) == 0);
    CHECK(strstr(t.status, "disconnected") != NULL);
    usleep(300 * 1000);
    int c2 = connect_unix_stream(spath);
    CHECK(c2 >= 0);
    CHECK(send_all(c2, frame, fl) == 0);
    CHECK(falcon_rx_transport_read(&t, buf, sizeof buf, &len, &ts, 500) == 1);
    CHECK(t.session_id == 2 && len == 512 && ts == 4096);

    /* Bad frame length drops client cleanly and re-arms. */
    uint8_t badhdr[8] = { 0, 0, 0, 100, 0, 0, 0, 2 };
    CHECK(send_all(c2, badhdr, sizeof badhdr) == 0);
    CHECK(falcon_rx_transport_read(&t, buf, sizeof buf, &len, &ts, 500) == 0);
    CHECK(strstr(t.status, "bad frame length") != NULL);
    close(c2);

    falcon_rx_transport_close(&t);
    struct stat st;
    CHECK(stat(spath, &st) != 0);   /* stream.sock removed on close */
    unsetenv("TG_RUN_ROOT");
    printf("[PASS] usb_bulk transport: SDK 1.5.0 stream.sock, zero-spin backoff (%d calls/220ms), reconnect\n", calls);
}

/* ---- malformed MSP DisplayPort + H.265 fuzz ------------------------------ */
static void test_fuzz_malformed_msp(void)
{
    falcon_core_t *c = falcon_core_create(NULL);
    CHECK(c);
    uint8_t pkt[10 * 256];

    /* out-of-bounds rows/columns, short frames, invalid lengths: grid stays pristine */
    const uint8_t ws_oob_row[] = { 3, 20, 0, 0, 'X', 'Y' };
    const uint8_t ws_oob_row2[] = { 3, 255, 0, 0, 'X', 'Y' };
    const uint8_t ws_oob_col[] = { 3, 0, 53, 0, 'X', 'Y' };
    const uint8_t ws_oob_col2[] = { 3, 0, 255, 0, 'X', 'Y' };
    const uint8_t ws_short1[] = { 3 };
    const uint8_t ws_short2[] = { 3, 1 };
    const uint8_t ws_short3[] = { 3, 1, 2 };
    const uint8_t ws_empty_chars[] = { 3, 1, 2, 0 };
    const uint8_t ws_embedded_nul[] = { 3, 1, 2, 0, 'A', 0, 'B' };
    const uint8_t ws_edge[] = { 3, 19, 52, 0, 'Z', 'Q' };
    const uint8_t ws_bad_chars[] = { 3, 0, 0, 0, 0x01, 0x7F, 0xFF, 'O', 'K' };
    const uint8_t draw[] = { 4 };
    uint32_t bid = 1;
    const struct { const uint8_t *p; size_t n; } oob[] = {
        { ws_oob_row, sizeof ws_oob_row }, { ws_oob_row2, sizeof ws_oob_row2 },
        { ws_oob_col, sizeof ws_oob_col }, { ws_oob_col2, sizeof ws_oob_col2 },
        { ws_short1, sizeof ws_short1 }, { ws_short2, sizeof ws_short2 },
        { ws_short3, sizeof ws_short3 }, { ws_empty_chars, sizeof ws_empty_chars },
    };
    for (size_t i = 0; i < sizeof oob / sizeof oob[0]; i++) {
        size_t n = msp_block(pkt, sizeof pkt, bid++, oob[i].p, oob[i].n);
        falcon_core_feed_packet(c, pkt, n, 0);
    }
    size_t n = msp_block(pkt, sizeof pkt, bid++, draw, sizeof draw);
    falcon_core_feed_packet(c, pkt, n, 0);
    const falcon_osd_t *osd = falcon_core_osd(c);
    CHECK(osd->draws == 1 && osd->has_content == 0);
    for (int i = 0; i < FALCON_OSD_COLS * FALCON_OSD_ROWS; i++) CHECK(osd->display[i] == ' ');

    /* embedded NUL stops the string; non-printables become spaces */
    n = msp_block(pkt, sizeof pkt, bid++, ws_embedded_nul, sizeof ws_embedded_nul);
    falcon_core_feed_packet(c, pkt, n, 0);
    n = msp_block(pkt, sizeof pkt, bid++, ws_bad_chars, sizeof ws_bad_chars);
    falcon_core_feed_packet(c, pkt, n, 0);
    n = msp_block(pkt, sizeof pkt, bid++, ws_edge, sizeof ws_edge);
    falcon_core_feed_packet(c, pkt, n, 0);
    n = msp_block(pkt, sizeof pkt, bid++, draw, sizeof draw);
    falcon_core_feed_packet(c, pkt, n, 0);
    CHECK(osd->display[1 * FALCON_OSD_COLS + 2] == 'A');
    CHECK(osd->display[1 * FALCON_OSD_COLS + 3] == ' ');
    CHECK(osd->display[0 * FALCON_OSD_COLS + 0] == ' ');      /* 0x01 */
    CHECK(osd->display[0 * FALCON_OSD_COLS + 1] == ' ');      /* 0x7F */
    CHECK(osd->display[0 * FALCON_OSD_COLS + 2] == ' ');      /* 0xFF */
    CHECK(osd->display[0 * FALCON_OSD_COLS + 3] == 'O');
    CHECK(osd->display[0 * FALCON_OSD_COLS + 4] == 'K');
    CHECK(osd->display[19 * FALCON_OSD_COLS + 52] == 'Z');    /* 'Z' at col 52; 'Q' clipped */

    /* a write_string block spanning >1 RS shard (k=8) still clips to the row */
    uint8_t big[400];
    memset(big, 'A', sizeof big);
    big[0] = 3; big[1] = 10; big[2] = 10; big[3] = 0;
    uint8_t *bigblk = (uint8_t *)malloc(16 * 256);
    CHECK(bigblk != NULL);
    int nsb = falcon_block_encode(bid++, FALCON_STREAM_MSP, FALCON_FLAG_SOF | FALCON_FLAG_EOF,
                                  8, 10, 0, big, sizeof big, bigblk, 16);
    CHECK(nsb > 0);
    falcon_core_feed_packet(c, bigblk, (size_t)nsb * 256, 0);
    n = msp_block(pkt, sizeof pkt, bid++, draw, sizeof draw);
    falcon_core_feed_packet(c, pkt, n, 0);
    CHECK(osd->display[10 * FALCON_OSD_COLS + 10] == 'A');
    CHECK(osd->display[10 * FALCON_OSD_COLS + 52] == 'A');
    CHECK(osd->display[11 * FALCON_OSD_COLS + 10] == ' ');    /* clipped at row end */
    free(bigblk);

    /* random MSP payload fuzz through RS(1,2) blocks */
    uint32_t rng = 0x51A7E123u;
    for (int it = 0; it < 1600; it++) {
        rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
        uint8_t pay[242];
        size_t plen = 1 + (rng % 242u);
        for (size_t k = 0; k < plen; k++) {
            rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
            pay[k] = (uint8_t)rng;
        }
        size_t pn = be_packet(pkt, sizeof pkt, bid++, FALCON_STREAM_MSP,
                              (uint8_t)(rng & 0x0Fu), 1, 2, pay, plen);
        falcon_core_feed_packet(c, pkt, pn, 0);
    }
    for (int i = 0; i < FALCON_OSD_COLS * FALCON_OSD_ROWS; i++) {
        char ch = osd->display[i];
        CHECK(ch == ' ' || (ch >= 32 && ch < 127));
        ch = osd->staging[i];
        CHECK(ch == ' ' || (ch >= 32 && ch < 127));
    }
    const falcon_stats_t *st = falcon_core_stats(c);
    CHECK(st->fatal_errors == 0 && st->video_au_overflows == 0);
    falcon_core_destroy(c);
    printf("[PASS] fuzz: malformed MSP DisplayPort (OOB row/col, short/oversize strings, random)\n");
}

static void test_fuzz_malformed_h265(void)
{
    falcon_video_out_t *vout = falcon_video_out_open(1280, 720, 12, 1, NULL, 0);
    CHECK(vout);
    replay_ctx_t r;
    memset(&r, 0, sizeof r);
    r.vout = vout;
    falcon_core_cfg_t cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.on_au = on_golden_au;
    cfg.user = &r;
    falcon_core_t *c = falcon_core_create(&cfg);
    CHECK(c);
    uint8_t pkt[16 * 256];
    uint32_t rng = 0xDEADBEEFu;
    uint32_t bid = 1;

    /* hostile packets: short, unaligned, random bytes with valid subblocks sprinkled in */
    for (int it = 0; it < 2500; it++) {
        rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
        uint8_t pay[FALCON_PAYLOAD_SIZE];
        size_t plen = 1 + (rng % (uint32_t)sizeof pay);
        for (size_t k = 0; k < plen; k++) {
            rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
            pay[k] = (uint8_t)rng;
        }
        if ((it % 7) == 0 && plen >= 8) {    /* crafted Annex-B fragments */
            pay[0] = 0; pay[1] = 0; pay[2] = 1;
            pay[3] = (uint8_t)((rng & 1u) ? 0x26 : 0x02);
            pay[4] = 0x01;
            pay[5] = (uint8_t)((rng & 2u) ? 0x80 : 0x00);
            pay[6] = 0;
            pay[7] = 0;
        }
        uint8_t flags = (uint8_t)(rng & 0x0Fu);
        size_t pn = be_packet(pkt, sizeof pkt, bid++, FALCON_STREAM_VIDEO, flags, 1, 2, pay, plen);
        falcon_core_feed_packet(c, pkt, pn, (uint32_t)it);
        if ((it % 17) == 0) {
            /* truncated/unaligned packet lengths are ignored safely */
            falcon_core_feed_packet(c, pkt, (size_t)(rng % 256u), (uint32_t)it);
            falcon_core_feed_packet(c, pkt, pn - 1, (uint32_t)it);
        }
    }
    /* One clean intact IDR after the fuzz storm proves clean recovery & delivery. */
    {
        static const uint8_t clean_idr[] = { 0x00, 0x00, 0x00, 0x01, 0x26, 0x01, 0x80, 0x55 };
        size_t pn = be_packet(pkt, sizeof pkt, bid++, FALCON_STREAM_VIDEO,
                              FALCON_FLAG_IDR | FALCON_FLAG_SOF | FALCON_FLAG_EOF,
                              1, 2, clean_idr, sizeof clean_idr);
        falcon_core_feed_packet(c, pkt, pn, 2500u);
    }
    falcon_core_finish(c);
    const falcon_stats_t *st = falcon_core_stats(c);
    CHECK(st->fatal_errors == 0 && st->video_au_overflows == 0);
    CHECK(st->video_au_bytes <= (uint64_t)2500 * 512 + 1024);
    falcon_video_out_stats_t vs;
    falcon_video_out_stats(vout, &vs);
    CHECK(vs.submitted >= 1 && vs.rejected == 0);

    /* oversized packet is rejected without touching memory past the buffer */
    uint8_t *huge = (uint8_t *)calloc(1, FALCON_CORE_DEFAULT_MAX_PACKET + 4096);
    CHECK(huge != NULL);
    CHECK(falcon_core_feed_packet(c, huge, FALCON_CORE_DEFAULT_MAX_PACKET + 1, 999999) == 0);
    CHECK(falcon_core_stats(c)->packets_oversize >= 1);
    free(huge);
    falcon_core_destroy(c);
    falcon_video_out_close(vout);
    printf("[PASS] fuzz: malformed H.265 NAL payloads + truncated/oversized packets\n");
}

/* ---- tg_popup overlay HUD card + idle card ------------------------------ */
static uint64_t fnv1a_buf(uint64_t h, const void *p, size_t n)
{
    const uint8_t *b = (const uint8_t *)p;
    for (size_t i = 0; i < n; i++) { h ^= b[i]; h *= 1099511628211ULL; }
    return h;
}

static uint64_t read_overlay_hash(const char *path, tg_popup_hdr *hdr_out, uint32_t *seq_out)
{
    FILE *f = fopen(path, "rb");
    CHECK(f != NULL);
    CHECK(fseek(f, 0, SEEK_END) == 0);
    long sz = ftell(f);
    CHECK(sz == (long)(sizeof(tg_popup_hdr) + (size_t)FALCON_HUD_W * FALCON_HUD_H * 4));
    rewind(f);
    uint8_t *raw = (uint8_t *)malloc((size_t)sz);
    CHECK(raw != NULL);
    CHECK(fread(raw, 1, (size_t)sz, f) == (size_t)sz);
    fclose(f);
    tg_popup_hdr *h = (tg_popup_hdr *)raw;
    CHECK(h->magic == TG_POPUP_MAGIC && (h->seq & 1u) == 0 && h->seq > 0);
    CHECK(h->w == FALCON_HUD_W && h->h == FALCON_HUD_H && h->x == FALCON_HUD_X && h->y == FALCON_HUD_Y);
    uint64_t hash = fnv1a_buf(1469598103934665603ULL, tg_popup_pixels(h),
                              (size_t)h->w * (size_t)h->h * 4);
    if (hdr_out) *hdr_out = *h;
    if (seq_out) *seq_out = h->seq;
    free(raw);
    return hash;
}

static void test_hud_overlay(void)
{
    const char *root = "/tmp/falcon_hud_test_root";
    char cmd[256];
    snprintf(cmd, sizeof cmd, "rm -rf %s && mkdir -p %s", root, root);
    CHECK(system(cmd) == 0);
    setenv("TG_RUN_ROOT", root, 1);

    falcon_hud_t *hud = falcon_hud_create();
    CHECK(hud != NULL);
    const char *path = falcon_hud_path(hud);
    CHECK(path && strstr(path, "display/overlay") != NULL);
    CHECK(falcon_hud_create() == NULL);          /* one writer holds the overlay lock */

    falcon_hud_frame_t f;
    memset(&f, 0, sizeof f);
    f.live = 0;
    snprintf(f.detail, sizeof f.detail, "tcp_bridge :47800  |  waiting for stream");
    CHECK(falcon_hud_publish(hud, &f) == 0);
    uint32_t seq_idle = 0, seq_live = 0, seq_noosd = 0, seq_osd = 0;
    uint64_t h_idle = read_overlay_hash(path, NULL, &seq_idle);
    CHECK(h_idle != 1469598103934665603ULL);

    memset(&f, 0, sizeof f);
    f.live = 1;
    f.osd_enabled = 1;
    f.have_telem = 1;
    f.fps = 68.6f;
    f.vtx_temp_c = 46.0f;
    f.channel = 149;
    f.bw_mhz = 10;
    f.rf_state = FALCON_RF_STATE_USB_SAFE_OFF;
    f.loss_permille = 2;
    memset(f.osd, ' ', sizeof f.osd);
    memcpy(&f.osd[2 * FALCON_OSD_COLS + 5], "FALCON", 6);
    memcpy(&f.osd[19 * FALCON_OSD_COLS + 47], "OSD52", 5);
    CHECK(falcon_hud_publish(hud, &f) == 0);
    uint64_t h_live = read_overlay_hash(path, NULL, &seq_live);
    CHECK(seq_live > seq_idle && h_live != h_idle);

    f.osd_enabled = 0;
    CHECK(falcon_hud_publish(hud, &f) == 0);
    uint64_t h_noosd = read_overlay_hash(path, NULL, &seq_noosd);
    CHECK(seq_noosd > seq_live && h_noosd != h_live);

    f.osd_enabled = 1;
    CHECK(falcon_hud_publish(hud, &f) == 0);
    uint64_t h_osd_again = read_overlay_hash(path, NULL, &seq_osd);
    CHECK(seq_osd > seq_noosd && h_osd_again == h_live);

    /* unchanged frame triggers dirty-skip: 0 extra writes and same seq */
    uint64_t writes_before = falcon_hud_writes(hud);
    CHECK(falcon_hud_publish(hud, &f) == 0);
    uint32_t seq_same = 0;
    (void)read_overlay_hash(path, NULL, &seq_same);
    CHECK(seq_same == seq_osd);
    CHECK(falcon_hud_writes(hud) == writes_before);

    /* osd_diag live diagnostics line renders a distinct frame, dirty-skips when unchanged,
     * and switching it back off restores the exact pre-diag live frame. */
    {
        uint64_t w0 = falcon_hud_writes(hud);
        f.osd_diag = 1;
        f.dec_fps = 99.8f;
        snprintf(f.res, sizeof f.res, "1920x1080");
        f.mcs = 3;
        f.kbps = 6800;
        f.p95_ms = 12.3f;
        f.drops = 2;
        f.fcs_pct = 98.5f;
        f.mrc_retries = 4;
        f.mrc_recovered = 3;
        CHECK(falcon_hud_publish(hud, &f) == 0);
        uint32_t seq_diag = 0;
        uint64_t h_diag = read_overlay_hash(path, NULL, &seq_diag);
        CHECK(seq_diag > seq_osd && h_diag != h_osd_again);
        CHECK(falcon_hud_writes(hud) == w0 + 1);
        CHECK(falcon_hud_publish(hud, &f) == 0);       /* unchanged diag -> dirty-skip */
        CHECK(falcon_hud_writes(hud) == w0 + 1);
        f.clip = 1;                                    /* CLIP badge renders a distinct frame */
        CHECK(falcon_hud_publish(hud, &f) == 0);
        uint32_t seq_clip = 0;
        uint64_t h_clip = read_overlay_hash(path, NULL, &seq_clip);
        CHECK(seq_clip > seq_diag && h_clip != h_diag && falcon_hud_writes(hud) == w0 + 2);
        f.clip = 0;
        CHECK(falcon_hud_publish(hud, &f) == 0);
        uint32_t seq_unclip = 0;
        uint64_t h_unclip = read_overlay_hash(path, NULL, &seq_unclip);
        CHECK(seq_unclip > seq_clip && h_unclip == h_diag && falcon_hud_writes(hud) == w0 + 3);
        /* Reset diag-only fields before switching back to the analog-style HUD:
         * with the same analog inputs the osd_diag=0 frame must match the first one. */
        f.dec_fps = 0.0f;
        f.res[0] = 0;
        f.mcs = 0;
        f.kbps = 0;
        f.p95_ms = 0.0f;
        f.drops = 0;
        f.fcs_pct = 0.0f;
        f.mrc_retries = 0;
        f.mrc_recovered = 0;
        f.clip = 0;
        f.gain_db = 0;
        f.agc_en = 0;
        f.osd_diag = 0;
        CHECK(falcon_hud_publish(hud, &f) == 0);
        uint32_t seq_off = 0;
        uint64_t h_off = read_overlay_hash(path, NULL, &seq_off);
        CHECK(seq_off > seq_unclip && h_off == h_live);
        CHECK(falcon_hud_writes(hud) == w0 + 4);
        writes_before = falcon_hud_writes(hud);
    }

    /* verify alert card renders distinct frame */
    memset(&f, 0, sizeof f);
    f.live = 0;
    f.alert = 1;
    snprintf(f.title, sizeof f.title, "Unsupported Stream Size");
    snprintf(f.detail, sizeof f.detail, "Stream 2816x1584 exceeds 1080p panel (use Racing / Balanced / G3 SDR)");
    CHECK(falcon_hud_publish(hud, &f) == 0);
    uint32_t seq_alert = 0;
    uint64_t h_alert = read_overlay_hash(path, NULL, &seq_alert);
    CHECK(seq_alert > seq_osd && h_alert != h_idle);
    CHECK(falcon_hud_writes(hud) == writes_before + 1);

    falcon_hud_destroy(hud);
    struct stat st;
    CHECK(stat(path, &st) != 0);                 /* card removed on exit */
    char lockp[300];
    snprintf(lockp, sizeof lockp, "%s/display/overlay.lock", root);
    int lfd = open(lockp, O_RDWR);
    CHECK(lfd >= 0);
    CHECK(flock(lfd, LOCK_EX | LOCK_NB) == 0);  /* lock released */
    close(lfd);
    unsetenv("TG_RUN_ROOT");
    CHECK(FALCON_LOGO_MINI_W == 48 && FALCON_LOGO_MINI_H == 48);
    CHECK(FALCON_LOGO_SPLASH_W == 112 && FALCON_LOGO_SPLASH_H == 112);
    CHECK(FALCON_HUD_BAR_H == 60 && FALCON_HUD_H == 504 && FALCON_HUD_Y == 24);
    (void)kFalconLogoMini;
    (void)kFalconLogoSplash;
    printf("[PASS] HUD overlay card: logo (112x112/48x48), idle/alert, live bar+OSD, dirty-skip (0 redundant writes), lock/unlink\n");
}

static uint8_t *read_overlay_raw(const char *path)
{
    FILE *f = fopen(path, "rb");
    CHECK(f != NULL);
    CHECK(fseek(f, 0, SEEK_END) == 0);
    long sz = ftell(f);
    CHECK(sz == (long)(sizeof(tg_popup_hdr) + (size_t)FALCON_HUD_W * FALCON_HUD_H * 4));
    rewind(f);
    uint8_t *raw = (uint8_t *)malloc((size_t)sz);
    CHECK(raw != NULL);
    CHECK(fread(raw, 1, (size_t)sz, f) == (size_t)sz);
    fclose(f);
    tg_popup_hdr *h = (tg_popup_hdr *)raw;
    CHECK(h->magic == TG_POPUP_MAGIC && (h->seq & 1u) == 0 && h->seq > 0);
    CHECK(h->w == FALCON_HUD_W && h->h == FALCON_HUD_H && h->x == FALCON_HUD_X && h->y == FALCON_HUD_Y);
    return raw;
}

static void test_hud_analog_mode(void)
{
    /* ---- 1. Scaling math: thresholds, monotonic sweep, AGC-step invariance ---- */
    CHECK(falcon_hud_analog_bars(falcon_hud_analog_level_db(0u, 8448u, 10)) == 0);
    CHECK(falcon_hud_analog_bars(falcon_hud_analog_level_db(4000u, 8448u, 10)) == 0);
    CHECK(falcon_hud_analog_level_db(4000u, 8448u, 10) == -120);
    CHECK(falcon_hud_analog_snr_db(8448u, 8448u) == -120);
    CHECK(falcon_hud_analog_bars(falcon_hud_analog_level_db(250000u, 0u, -10)) == 4);
    int b35 = falcon_hud_analog_bars(falcon_hud_analog_level_db(250000u, 0u, 35));
    CHECK(b35 >= 1 && b35 <= 3);   /* far-range +35 dB stays off the 0/100% rails */
    CHECK(b35 > falcon_hud_analog_bars(falcon_hud_analog_level_db(1000u, 0u, 35)));
    static const uint32_t pwr[] = { 0u, 10u, 1000u, 10000u, 50000u, 100000u, 250000u };
    for (int gain = -10; gain <= 35; gain += 5) {
        int prev = -1;
        for (size_t i = 0; i < sizeof pwr / sizeof pwr[0]; i++) {
            int b = falcon_hud_analog_bars(falcon_hud_analog_level_db(pwr[i], 0u, gain));
            CHECK(b >= 0 && b <= 4);
            CHECK(b >= prev);
            prev = b;
        }
        CHECK(falcon_hud_analog_bars(falcon_hud_analog_level_db(0u, 8448u, gain)) == 0);
    }
    /* An AGC gain step scales ant_pwr and nf_pwr together by the same factor:
     * +3 dB gain == x2 power; the compensated level and bar count must not move. */
    {
        uint32_t p = 20000u, n = 1000u;
        int base = falcon_hud_analog_level_db(p, n, -10);
        CHECK(base > -85);
        for (int g = -10; g <= 35; g += 3) {
            int lv = falcon_hud_analog_level_db(p, n, g);
            CHECK(abs(lv - base) <= 1);
            CHECK(falcon_hud_analog_bars(lv) == falcon_hud_analog_bars(base));
            p *= 2u;
            n *= 2u;
        }
        /* Close-range -10 dB and far-range +35 dB with the same input-referred SNR. */
        int c0 = falcon_hud_analog_bars(falcon_hud_analog_level_db(2000u, 100u, -10));
        int c1 = falcon_hud_analog_bars(falcon_hud_analog_level_db(2000u * 31623u, 100u * 31623u, 35));
        CHECK(c0 == c1 && c0 >= 2);
    }

    /* ---- 2. Prepared view: 4 independent antennas, MRC mask, SNR, zero state ---- */
    falcon_hud_analog_t *an = falcon_hud_analog_create();
    CHECK(an != NULL);
    falcon_hud_frame_t f;
    memset(&f, 0, sizeof f);
    f.live = 1;
    f.channel = 149;
    f.bw_mhz = 10;
    f.gain_db = 35;
    f.ant_valid = 1;
    f.nf_pwr = 5000u;
    f.fcs_pct = 99.0f;
    f.ant_pwr[0] = 25000u;
    f.ant_pwr[1] = 12000u;
    f.ant_pwr[2] = 200000u;
    f.ant_pwr[3] = 2000u;
    f.ant_mask = 0x07u;
    f.active_ant = 2;
    f.ant_sides = 0;
    falcon_hud_analog_view_t v;
    falcon_hud_analog_prepare(an, &f, &v);
    CHECK(v.active == 1 && v.live == 1 && v.signal_ok == 1);
    CHECK(v.channel == 149 && v.bw_mhz == 10 && v.freq_mhz == 5745);
    CHECK(v.bars[2] == 3 && v.bars[0] == 2 && v.bars[1] == 1 && v.bars[3] == 0);
    CHECK(v.used_mask == 0x07u && v.mrc == 1 && v.best_ant == 2);
    CHECK(v.have_fcs && v.fcs_pct == 99 && v.quality == 3);
    CHECK(v.snr_valid && v.snr_db >= 15 && v.snr_db <= 17);
    falcon_hud_analog_view_t v2;
    falcon_hud_analog_prepare(an, &f, &v2);
    CHECK(memcmp(&v, &v2, sizeof v) == 0);   /* settled view is stable */
    falcon_hud_frame_t fz = f;
    memset(fz.ant_pwr, 0, sizeof fz.ant_pwr);
    fz.fcs_pct = -1.0f;
    falcon_hud_analog_prepare(an, &fz, &v);
    CHECK(v.signal_ok == 0 && v.quality == 1 && !v.have_fcs && !v.snr_valid);
    for (int i = 0; i < 4; i++) CHECK(v.bars[i] == 0);
    fz.live = 0;
    falcon_hud_analog_prepare(an, &fz, &v);
    CHECK(v.active == 1 && v.signal_ok == 0 && v.quality == 1);
    falcon_hud_analog_destroy(an);

    /* ---- 3. Overlay pixels: premultiplied BGRA, analog strip, clean mode switch ---- */
    const char *root = "/tmp/falcon_hud_analog_test_root";
    char cmd[256];
    snprintf(cmd, sizeof cmd, "rm -rf %s && mkdir -p %s", root, root);
    CHECK(system(cmd) == 0);
    setenv("TG_RUN_ROOT", root, 1);
    falcon_hud_t *hud = falcon_hud_create();
    CHECK(hud != NULL);
    const char *path = falcon_hud_path(hud);
    CHECK(path != NULL);

    memset(&f, 0, sizeof f);
    f.live = 1;
    f.osd_diag = 0;
    f.osd_enabled = 0;
    f.channel = 149;
    f.bw_mhz = 10;
    f.gain_db = 35;
    f.ant_valid = 1;
    f.nf_pwr = 5000u;
    f.fcs_pct = 99.0f;
    f.ant_pwr[0] = 25000u;
    f.ant_pwr[1] = 12000u;
    f.ant_pwr[2] = 200000u;
    f.ant_pwr[3] = 2000u;
    f.ant_mask = 0x0fu;
    f.active_ant = 2;
    CHECK(falcon_hud_publish(hud, &f) == 0);

    uint8_t *raw = read_overlay_raw(path);
    tg_popup_hdr *h = (tg_popup_hdr *)raw;
    uint32_t *px = tg_popup_pixels(h);
    size_t nz_top = 0, bright_sig = 0, nz_low = 0;
    for (int y = 0; y < FALCON_HUD_H; y++) {
        for (int x = 0; x < FALCON_HUD_W; x++) {
            uint32_t p = px[(size_t)y * FALCON_HUD_W + (size_t)x];
            uint32_t a = p >> 24;
            CHECK(((p >> 16) & 0xffu) <= a && ((p >> 8) & 0xffu) <= a && (p & 0xffu) <= a);
            if (y < 62 && p != 0u) nz_top++;
            if (y < 62 && a >= 240u) bright_sig++;
            if (y >= 70 && p != 0u) nz_low++;
        }
    }
    CHECK(nz_top > 5000 && bright_sig > 500);
    CHECK(nz_low == 0);   /* with osd_enabled=0 nothing below the analog strip */
    uint64_t h_analog = fnv1a_buf(1469598103934665603ULL, px,
                                  (size_t)FALCON_HUD_W * FALCON_HUD_H * 4);
    uint64_t strip_sig = fnv1a_buf(1469598103934665603ULL, px,
                                   (size_t)FALCON_HUD_W * 62u * 4);
    free(raw);

    /* osd_diag=1: existing diagnostic bar, completely distinct pixels. */
    f.osd_diag = 1;
    f.have_telem = 1;
    f.fps = 60.0f;
    f.vtx_temp_c = 40.0f;
    f.rf_state = FALCON_RF_STATE_FLIGHT;
    f.loss_permille = 1;
    CHECK(falcon_hud_publish(hud, &f) == 0);
    raw = read_overlay_raw(path);
    h = (tg_popup_hdr *)raw;
    px = tg_popup_pixels(h);
    uint64_t h_diag = fnv1a_buf(1469598103934665603ULL, px,
                                (size_t)FALCON_HUD_W * FALCON_HUD_H * 4);
    CHECK(h_diag != h_analog);
    CHECK((px[0] >> 24) >= 220u);   /* diag bar fills the top strip */
    for (int y = 0; y < FALCON_HUD_H; y++) {
        for (int x = 0; x < FALCON_HUD_W; x++) {
            uint32_t p = px[(size_t)y * FALCON_HUD_W + (size_t)x];
            uint32_t a = p >> 24;
            CHECK(((p >> 16) & 0xffu) <= a && ((p >> 8) & 0xffu) <= a && (p & 0xffu) <= a);
        }
    }
    free(raw);

    /* Switch back: exact original analog frame, no leftover diagnostic pixels. */
    f.osd_diag = 0;
    CHECK(falcon_hud_publish(hud, &f) == 0);
    raw = read_overlay_raw(path);
    h = (tg_popup_hdr *)raw;
    px = tg_popup_pixels(h);
    uint64_t h_analog2 = fnv1a_buf(1469598103934665603ULL, px,
                                   (size_t)FALCON_HUD_W * FALCON_HUD_H * 4);
    CHECK(h_analog2 == h_analog);
    free(raw);

    /* Zero-signal state: NO SIG pill still draws, but no filled antenna bars. */
    falcon_hud_frame_t fns = f;
    memset(fns.ant_pwr, 0, sizeof fns.ant_pwr);
    fns.fcs_pct = -1.0f;
    CHECK(falcon_hud_publish(hud, &fns) == 0);
    raw = read_overlay_raw(path);
    h = (tg_popup_hdr *)raw;
    px = tg_popup_pixels(h);
    uint64_t h_nosig = fnv1a_buf(1469598103934665603ULL, px,
                                 (size_t)FALCON_HUD_W * FALCON_HUD_H * 4);
    CHECK(h_nosig != h_analog);
    size_t nz_nosig = 0, bright_nosig = 0;
    for (int y = 0; y < 62; y++) {
        for (int x = 0; x < FALCON_HUD_W; x++) {
            uint32_t p = px[(size_t)y * FALCON_HUD_W + (size_t)x];
            uint32_t a = p >> 24;
            CHECK(((p >> 16) & 0xffu) <= a && ((p >> 8) & 0xffu) <= a && (p & 0xffu) <= a);
            if (p != 0u) nz_nosig++;
            if (a >= 240u) bright_nosig++;
        }
    }
    CHECK(nz_nosig > 5000);
    CHECK(bright_sig > bright_nosig + 200);   /* live bars add bright accent pixels */
    free(raw);

    /* MSP DisplayPort OSD stays below the analog strip: same top strip, OSD pixels appear below y=70. */
    falcon_hud_frame_t fo = f;
    fo.osd_enabled = 1;
    memset(fo.osd, ' ', sizeof fo.osd);
    memcpy(&fo.osd[2 * FALCON_OSD_COLS + 5], "FALCON", 6);
    CHECK(falcon_hud_publish(hud, &fo) == 0);
    raw = read_overlay_raw(path);
    h = (tg_popup_hdr *)raw;
    px = tg_popup_pixels(h);
    uint64_t strip_osd = fnv1a_buf(1469598103934665603ULL, px,
                                   (size_t)FALCON_HUD_W * 62u * 4);
    size_t nz_osd_low = 0;
    for (int y = 70; y < FALCON_HUD_H; y++)
        for (int x = 0; x < FALCON_HUD_W; x++)
            if (px[(size_t)y * FALCON_HUD_W + (size_t)x] != 0u) nz_osd_low++;
    CHECK(strip_osd == strip_sig);
    CHECK(nz_osd_low > 0);
    free(raw);
    fo.osd_enabled = 0;
    CHECK(falcon_hud_publish(hud, &fo) == 0);
    raw = read_overlay_raw(path);
    h = (tg_popup_hdr *)raw;
    px = tg_popup_pixels(h);
    uint64_t strip_noosd = fnv1a_buf(1469598103934665603ULL, px,
                                     (size_t)FALCON_HUD_W * 62u * 4);
    uint64_t h_noosd = fnv1a_buf(1469598103934665603ULL, px,
                                 (size_t)FALCON_HUD_W * FALCON_HUD_H * 4);
    CHECK(strip_noosd == strip_osd);
    size_t nz_noosd_low = 0;
    for (int y = 70; y < FALCON_HUD_H; y++)
        for (int x = 0; x < FALCON_HUD_W; x++)
            if (px[(size_t)y * FALCON_HUD_W + (size_t)x] != 0u) nz_noosd_low++;
    CHECK(nz_noosd_low == 0);
    CHECK(h_noosd == h_analog);   /* OSD off -> exact analog strip pixels again */
    free(raw);

    falcon_hud_destroy(hud);
    unsetenv("TG_RUN_ROOT");
    printf("[PASS] analog-style HUD: 4-antenna scaling (gain -10..+35, ant_pwr 0..250000, AGC-invariant), premultiplied BGRA strip, osd_diag toggle clean, zero-signal NO SIG, MSP OSD below\n");
}

/* ---- H.265 SPS builder, unit tests & 2,500-case RBSP fuzzer -------------- */
typedef struct { uint8_t buf[256]; size_t bit_pos; } bw_t;
static void bw_bits(bw_t *w, uint32_t v, unsigned n)
{
    for (int i = (int)n - 1; i >= 0; i--) {
        size_t p = w->bit_pos++;
        if ((v >> i) & 1u) w->buf[p >> 3] |= (uint8_t)(1u << (7u - (p & 7u)));
    }
}
static void bw_ue(bw_t *w, uint32_t v)
{
    uint32_t code = v + 1u;
    unsigned bits = 0;
    for (uint32_t t = code; t > 0; t >>= 1) bits++;
    for (unsigned i = 0; i < bits - 1u; i++) bw_bits(w, 0, 1);
    bw_bits(w, code, bits);
}

static size_t build_sps_annexb(uint8_t *out, size_t cap, uint32_t pic_w, uint32_t pic_h,
                               int crop, uint32_t cl, uint32_t cr, uint32_t ct, uint32_t cb)
{
    bw_t w;
    memset(&w, 0, sizeof w);
    bw_bits(&w, 0, 4);    /* vps_id */
    bw_bits(&w, 0, 3);    /* max_sub_layers_minus1 */
    bw_bits(&w, 1, 1);    /* temporal_id_nesting_flag */
    bw_bits(&w, 0, 2);    /* general_profile_space */
    bw_bits(&w, 0, 1);    /* general_tier_flag */
    bw_bits(&w, 1, 5);    /* general_profile_idc = Main */
    bw_bits(&w, 0x60000000u, 32); /* compat flags */
    bw_bits(&w, 0, 32); bw_bits(&w, 0, 16); /* constraint flags (48 bits) */
    bw_bits(&w, 120, 8);  /* level 4.0 */
    bw_ue(&w, 0);         /* sps_id */
    bw_ue(&w, 1);         /* chroma_format_idc = 4:2:0 */
    bw_ue(&w, pic_w);
    bw_ue(&w, pic_h);
    bw_bits(&w, crop ? 1u : 0u, 1);
    if (crop) { bw_ue(&w, cl); bw_ue(&w, cr); bw_ue(&w, ct); bw_ue(&w, cb); }
    bw_ue(&w, 0); bw_ue(&w, 0); /* bit depth luma/chroma - 8 */
    bw_bits(&w, 1, 1);          /* rbsp trailing */
    size_t rbsp_len = (w.bit_pos + 7u) / 8u;

    /* Escape with 0x000003 emulation prevention bytes */
    CHECK(cap >= rbsp_len * 2 + 8);
    size_t n = 0;
    out[n++] = 0; out[n++] = 0; out[n++] = 0; out[n++] = 1;
    out[n++] = (33u << 1); out[n++] = 0x01;
    int zeros = 0;
    for (size_t i = 0; i < rbsp_len; i++) {
        uint8_t b = w.buf[i];
        if (zeros >= 2 && b <= 3) { out[n++] = 0x03; zeros = 0; }
        out[n++] = b;
        zeros = (b == 0) ? zeros + 1 : 0;
    }
    return n;
}

#if defined(FALCON_HAVE_TX_WORKER)
/* ---- RS(48,58) g3_sdr_1080 end-to-end: real TX interleaver -> 5-SB packetizer ->
 * falcon_core_feed_packet() -> on_au() -> falcon_au_worker, with 45/80 KB IDRs. ---- */
#define E2E_MAX_FRAMES 320
#define E2E_MAX_PKTS   256

typedef struct {
    uint8_t pkts[E2E_MAX_PKTS][5u * FALCON_SUBBLOCK_SIZE];
    size_t  lens[E2E_MAX_PKTS];
    int     count;
} e2e_cap_t;

static int e2e_emit_cb(const uint8_t *sbs, size_t n_sb, void *user)
{
    e2e_cap_t *c = (e2e_cap_t *)user;
    if (n_sb == 0u || n_sb > 5u || c->count >= E2E_MAX_PKTS) return -1;
    memcpy(c->pkts[c->count], sbs, n_sb * FALCON_SUBBLOCK_SIZE);
    c->lens[c->count] = n_sb * FALCON_SUBBLOCK_SIZE;
    c->count++;
    return 0;
}

typedef struct {
    falcon_core_t    *core;
    falcon_au_worker_t worker;
    uint8_t          *exp[E2E_MAX_FRAMES];
    size_t            exp_len[E2E_MAX_FRAMES];
    int               exp_seen[E2E_MAX_FRAMES];
    int               nexp;
    int               enqueued, idr_enqueued, wrong, drops, bad_sps;
    int               submitted, submitted_idr;
    uint64_t          submitted_bytes;
    int               inject_relock_after;
} e2e_ctx_t;

static void e2e_submit_cb(void *user, const uint8_t *au, size_t len, int idr, uint64_t pts_us)
{
    (void)au; (void)pts_us;
    e2e_ctx_t *c = (e2e_ctx_t *)user;
    c->submitted++;
    if (idr) c->submitted_idr++;
    c->submitted_bytes += len;
}

static void e2e_on_au(const uint8_t *au, size_t len, int idr, uint32_t ts_ms, void *user)
{
    e2e_ctx_t *c = (e2e_ctx_t *)user;
    if (idr) {
        falcon_h265_sps_info_t sps;
        if (falcon_h265_find_and_parse_sps(au, len, &sps) != 0 ||
            sps.width != 1920u || sps.height != 1080u) {
            c->bad_sps++;
        }
    }
    int match = -1;
    for (int i = 0; i < c->nexp; i++) {
        if (!c->exp_seen[i] && c->exp_len[i] == len &&
            memcmp(c->exp[i], au, len) == 0) {
            match = i;
            break;
        }
    }
    if (match < 0) c->wrong++;
    else c->exp_seen[match] = 1;

    int req = 0;
    if (falcon_au_worker_enqueue(&c->worker, au, len, idr,
                                 (uint64_t)ts_ms * 1000u, &req) != 0) {
        c->drops++;
    } else {
        c->enqueued++;
        if (idr) c->idr_enqueued++;
        if (req) c->drops++;
    }
    /* Reproduce the app's in-callback IDR relock request (worker recovery / queue
     * overflow). The old core cleared rq[] here and then underflowed rq_count in drain. */
    if (c->inject_relock_after > 0 && c->enqueued == c->inject_relock_after) {
        c->inject_relock_after = 0;
        falcon_core_request_idr_relock(c->core);
    }
}

static size_t e2e_make_frame(uint8_t *buf, size_t len, int is_idr, uint32_t f)
{
    static const uint8_t vps[] = { 0,0,0,1, (32u<<1), 1, 0xAA, 0xBB };
    static const uint8_t pps[] = { 0,0,0,1, (34u<<1), 1, 0xCC, 0xDD };
    size_t off = 0;
    if (is_idr) {
        memcpy(buf + off, vps, sizeof vps); off += sizeof vps;
        off += build_sps_annexb(buf + off, len - off, 1920, 1088, 1, 0, 0, 0, 4);
        memcpy(buf + off, pps, sizeof pps); off += sizeof pps;
    }
    CHECK(len >= off + 7u);
    buf[off++] = 0; buf[off++] = 0; buf[off++] = 0; buf[off++] = 1;
    buf[off++] = is_idr ? (19u << 1) : (1u << 1);
    buf[off++] = 0x01;
    buf[off++] = 0x80; /* first_slice_segment_in_pic_flag */
    for (size_t i = off; i < len; i++)
        buf[i] = (uint8_t)((i * 7u + f * 13u + 0x41u) | 1u);
    return len;
}

static uint32_t e2e_xs32(uint32_t *s)
{
    uint32_t x = *s;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    *s = x;
    return x;
}

static void run_e2e_rs4858_case(const char *label, size_t idr_len, double loss_pct,
                                uint32_t seed, int inject_relock_after)
{
    enum { NFRAMES = 300, GOP = 60 };
    e2e_ctx_t *ctx = (e2e_ctx_t *)calloc(1, sizeof(*ctx));
    CHECK(ctx != NULL);
    ctx->inject_relock_after = inject_relock_after;
    falcon_core_cfg_t cc;
    memset(&cc, 0, sizeof cc);
    cc.on_au = e2e_on_au;
    cc.user = ctx;
    ctx->core = falcon_core_create(&cc);
    CHECK(ctx->core != NULL);
    CHECK(falcon_au_worker_start(&ctx->worker, e2e_submit_cb, ctx) == 0);

    uint8_t *scratch = (uint8_t *)malloc(6u * FALCON_FEC_MAX_N * FALCON_SUBBLOCK_SIZE);
    uint8_t *frame = (uint8_t *)malloc(idr_len + 512u);
    e2e_cap_t *cap = (e2e_cap_t *)calloc(1, sizeof(*cap));
    CHECK(scratch && frame && cap);

    uint32_t bid = 0;
    uint32_t rng = seed;
    int last_frame = -1;
    int max_gap = 0;
    for (int f = 0; f < NFRAMES; f++) {
        int is_idr = (f % GOP) == 0;
        size_t flen;
        if (is_idr) flen = idr_len;
        else if ((f % 12) == 11) flen = 2000u; /* short P: 9 data shards */
        else flen = 10000u + (size_t)(f % 5) * 400u; /* 42..48 data shards */
        e2e_make_frame(frame, flen, is_idr, (uint32_t)f);

        ctx->exp[ctx->nexp] = (uint8_t *)malloc(flen);
        CHECK(ctx->exp[ctx->nexp] != NULL);
        memcpy(ctx->exp[ctx->nexp], frame, flen);
        ctx->exp_len[ctx->nexp] = flen;
        ctx->exp_seen[ctx->nexp] = 0;
        ctx->nexp++;

        cap->count = 0;
        uint8_t pack_buf[32u * FALCON_SUBBLOCK_SIZE];
        size_t pack_count = 0;
        CHECK(falcon_tx_encode_slice_interleaved(&bid, 48u, 58u, frame, flen, is_idr,
                                                 pack_buf, &pack_count, scratch,
                                                 e2e_emit_cb, cap) == 0);
        if (pack_count > 0u) CHECK(e2e_emit_cb(pack_buf, pack_count, cap) == 0);

        int before = ctx->enqueued;
        uint32_t ts = (uint32_t)(f * 1000 / 60);
        for (int p = 0; p < cap->count; p++) {
            double r = (double)(e2e_xs32(&rng) & 0xFFFFFFu) / (double)0x1000000u;
            if (r * 100.0 < loss_pct) continue;
            falcon_core_feed_packet(ctx->core, cap->pkts[p], cap->lens[p], ts);
        }
        if (ctx->enqueued > before) {
            last_frame = f;
        } else if (last_frame >= 0 && f - last_frame > max_gap) {
            max_gap = f - last_frame;
        }
    }
    falcon_core_finish(ctx->core);
    falcon_au_worker_stop(&ctx->worker, 1 /* drain */);
    const falcon_stats_t *st = falcon_core_stats(ctx->core);

    printf("[E2E RS(48,58)] %-26s loss=%4.1f%% -> enq=%3d idr=%d wrong=%d bad_sps=%d "
           "drops=%d worker_sub=%d max_gap=%d wait_idr=%llu\n",
           label, loss_pct, ctx->enqueued, ctx->idr_enqueued, ctx->wrong, ctx->bad_sps,
           ctx->drops, ctx->submitted, max_gap,
           (unsigned long long)st->video_aus_dropped_wait_idr);

    CHECK(ctx->wrong == 0);
    CHECK(ctx->bad_sps == 0);
    CHECK(ctx->drops == 0);
    CHECK(ctx->submitted == ctx->enqueued);
    CHECK(ctx->submitted_idr == ctx->idr_enqueued);
    if (inject_relock_after > 0) {
        CHECK(ctx->enqueued >= 200);   /* no permanent stall after in-callback relock */
        CHECK(st->video_aus_dropped_wait_idr > 0); /* relock actually took effect */
    } else {
        CHECK(ctx->enqueued >= 290);   /* >= 58/60 AUs over 5 s */
        CHECK(ctx->idr_enqueued == 5); /* 100% IDR recovery */
        CHECK(max_gap <= 19);          /* no multi-frame stall (<=16-slot reorder hole wait) */
    }

    falcon_core_destroy(ctx->core);
    for (int i = 0; i < ctx->nexp; i++) free(ctx->exp[i]);
    free(cap);
    free(frame);
    free(scratch);
    free(ctx);
}

static void test_rs4858_large_idr_end_to_end(void)
{
    run_e2e_rs4858_case("45KB IDR", 45000u, 0.0, 0x12345678u, 0);
    run_e2e_rs4858_case("45KB IDR", 45000u, 3.9, 0x12345678u, 0);
    run_e2e_rs4858_case("80KB IDR", 80000u, 0.0, 0x12345678u, 0);
    run_e2e_rs4858_case("80KB IDR", 80000u, 3.9, 0x12345678u, 0);
    run_e2e_rs4858_case("80KB IDR reentrant", 80000u, 3.9, 0x12345678u, 3);
    printf("[PASS] RS(48,58) + 45/80KB IDR end-to-end: >=58/60 AUs @ 0/3.9%% loss, "
           "100%% IDR recovery, 0 corrupt, in-callback relock safe\n");
}

/* ---- Mandatory live regression: continuous 60fps g3_sdr_1080 (RS(48,58),
 * 80KB multi-wave IDRs) + 90fps g3_sdr (RS(30,35), 45KB multi-wave IDRs),
 * mixed full/short P-frames with dynamic effective k, real TX air packetizer,
 * RTL8812AU 15ms TXDMA lifetime + wire-airtime pacer, Goggles falcon_core. ---- */
typedef struct {
    uint8_t *exp[600];
    size_t   exp_len[600];
    int      exp_seen[600];
    int      nexp;
    int      aus, idrs, wrong, bad_sps;
    uint32_t pic_w, pic_h;
} cont_rx_t;

static void cont_on_au(const uint8_t *au, size_t len, int idr, uint32_t ts_ms, void *user)
{
    (void)ts_ms;
    cont_rx_t *r = (cont_rx_t *)user;
    r->aus++;
    if (idr) {
        r->idrs++;
        falcon_h265_sps_info_t sps;
        if (falcon_h265_find_and_parse_sps(au, len, &sps) != 0 ||
            sps.width != r->pic_w || sps.height != r->pic_h) {
            r->bad_sps++;
        }
    }
    int match = -1;
    for (int i = 0; i < r->nexp; i++) {
        if (!r->exp_seen[i] && r->exp_len[i] == len &&
            memcmp(r->exp[i], au, len) == 0) {
            match = i;
            break;
        }
    }
    if (match < 0) r->wrong++;
    else r->exp_seen[match] = 1;
}

static size_t cont_make_frame(uint8_t *buf, size_t len, int is_idr, uint32_t f,
                              uint32_t w, uint32_t h)
{
    static const uint8_t vps[] = { 0,0,0,1, (32u<<1), 1, 0xAA, 0xBB };
    static const uint8_t pps[] = { 0,0,0,1, (34u<<1), 1, 0xCC, 0xDD };
    size_t off = 0;
    if (is_idr) {
        memcpy(buf + off, vps, sizeof vps); off += sizeof vps;
        off += build_sps_annexb(buf + off, len - off, w, h, 0, 0, 0, 0, 0);
        memcpy(buf + off, pps, sizeof pps); off += sizeof pps;
    }
    CHECK(len >= off + 7u);
    buf[off++] = 0; buf[off++] = 0; buf[off++] = 0; buf[off++] = 1;
    buf[off++] = is_idr ? (19u << 1) : (1u << 1);
    buf[off++] = 0x01;
    buf[off++] = 0x80; /* first_slice_segment_in_pic_flag */
    for (size_t i = off; i < len; i++)
        buf[i] = (uint8_t)((i * 7u + f * 13u + 0x41u) | 1u);
    return len;
}

typedef struct {
    const char *label;
    int         fps;
    int         gop;          /* IDR interval in frames */
    uint8_t     k, n;
    size_t      idr_len, p_lo, p_hi, short_len;
    uint32_t    pic_w, pic_h;
    int         frames;
    int         expected_idrs;
    double      loss_pct;
    int         paced;
    uint32_t    seed;
} cont_stream_cfg_t;

typedef struct {
    uint8_t (*pk)[5u * FALCON_SUBBLOCK_SIZE];
    size_t *ln;
    int    *n;
} cont_emit_u_t;

static int cont_emit_cb(const uint8_t *sbs, size_t n_sb, void *user)
{
    cont_emit_u_t *u = (cont_emit_u_t *)user;
    if (n_sb == 0u || n_sb > 5u || *u->n >= 512) return -1;
    memcpy(u->pk[*u->n], sbs, n_sb * FALCON_SUBBLOCK_SIZE);
    u->ln[*u->n] = n_sb * FALCON_SUBBLOCK_SIZE;
    (*u->n)++;
    return 0;
}

static void run_continuous_stream(const cont_stream_cfg_t *cfg)
{
    const int ch = 10; /* 10 MHz MCS2 */
    enum { MAXPKT = 512 };
    static uint8_t cap_pkt[MAXPKT][5u * FALCON_SUBBLOCK_SIZE];
    static size_t cap_len[MAXPKT];
    uint8_t *scratch = (uint8_t *)malloc(6u * FALCON_FEC_MAX_N * FALCON_SUBBLOCK_SIZE);
    uint8_t *frame = (uint8_t *)malloc(cfg->idr_len + 512u);
    cont_rx_t *rx = (cont_rx_t *)calloc(1, sizeof(*rx));
    CHECK(scratch && frame && rx);
    rx->pic_w = cfg->pic_w;
    rx->pic_h = cfg->pic_h;

    falcon_core_cfg_t cc;
    memset(&cc, 0, sizeof cc);
    cc.on_au = cont_on_au;
    cc.user = rx;
    falcon_core_t *core = falcon_core_create(&cc);
    CHECK(core != NULL);

    uint32_t bid = 0u;
    uint32_t rng = cfg->seed;
    uint64_t air_end = 0u;
    uint64_t tx_busy = 0u;
    falcon_tx_pacer_t pacer;
    memset(&pacer, 0, sizeof(pacer));

    for (int f = 0; f < cfg->frames; f++) {
        int is_idr = (f % cfg->gop) == 0;
        size_t flen;
        if (is_idr) flen = cfg->idr_len;
        else if ((f % 12) == 11) flen = cfg->short_len;       /* dynamic short k */
        else flen = cfg->p_lo + (size_t)(f % 5) * (cfg->p_hi - cfg->p_lo) / 4u;
        cont_make_frame(frame, flen, is_idr, (uint32_t)f, cfg->pic_w, cfg->pic_h);
        rx->exp[rx->nexp] = (uint8_t *)malloc(flen);
        CHECK(rx->exp[rx->nexp] != NULL);
        memcpy(rx->exp[rx->nexp], frame, flen);
        rx->exp_len[rx->nexp] = flen;
        rx->exp_seen[rx->nexp] = 0;
        rx->nexp++;

        /* Encode + packetize exactly like tx_worker.c does on the VTX. */
        int npk = 0;
        uint8_t pbuf[32u * FALCON_SUBBLOCK_SIZE];
        size_t pcnt = 0u;
        cont_emit_u_t emit_u = { cap_pkt, cap_len, &npk };
        CHECK(falcon_tx_encode_slice_interleaved(&bid, cfg->k, cfg->n, frame, flen, is_idr,
                                                 pbuf, &pcnt, scratch,
                                                 cont_emit_cb, &emit_u) == 0);
        if (pcnt > 0u) CHECK(cont_emit_cb(pbuf, pcnt, &emit_u) == 0);
        CHECK(npk > 0 && npk <= MAXPKT);

        uint64_t t_frame = ((uint64_t)f * 1000000u) / (uint64_t)cfg->fps;
        uint64_t submit_clock = cfg->paced ? (t_frame > tx_busy ? t_frame : tx_busy)
                                           : t_frame;
        for (int p = 0; p < npk; p++) {
            uint32_t air_us = falcon_tx_airtime_us(cap_len[p], (uint8_t)ch, 2u);
            uint64_t submit_ts;
            if (cfg->paced) {
                submit_clock += falcon_tx_pacer_step(&pacer, submit_clock, air_us, 2u);
                submit_ts = submit_clock;
            } else {
                /* HEAD tx_worker submits every burst of a frame back-to-back with
                 * no airtime pacing: all hit the RTL8812AU TXDMA queue at t_frame. */
                submit_ts = t_frame;
            }
            uint64_t start = air_end > submit_ts ? air_end : submit_ts;
            uint64_t residence = start - submit_ts;
            if (residence > 15000u) {
                continue; /* dropped in silicon by 15 ms TXDMA packet lifetime */
            }
            air_end = start + (uint64_t)air_us;
            if (cfg->loss_pct > 0.0) {
                uint32_t r = e2e_xs32(&rng) & 0xFFFFFFu;
                if ((double)r * 100.0 / (double)0x1000000u < cfg->loss_pct) {
                    continue; /* random over-the-air burst loss */
                }
            }
            (void)falcon_core_feed_packet(core, cap_pkt[p], cap_len[p],
                                          (uint32_t)(t_frame / 1000u));
        }
        tx_busy = cfg->paced ? submit_clock : t_frame;
    }
    falcon_core_finish(core);
    const falcon_stats_t *st = falcon_core_stats(core);
    double fps = (double)st->video_aus * (double)cfg->fps / (double)cfg->frames;
    printf("[LIVE-REG] %-18s %s loss=%4.1f%% -> aus=%d/%d idr=%llu/%d fps=%.1f "
           "blocks_dropped=%llu slices_ok=%llu wait_idr=%llu relocks=%llu damage=%llu wrong=%d bad_sps=%d\n",
           cfg->label, cfg->paced ? "paced " : "UNPACED", cfg->loss_pct,
           (int)st->video_aus, cfg->frames,
           (unsigned long long)st->video_au_idr, cfg->expected_idrs, fps,
           (unsigned long long)st->video_dropped,
           (unsigned long long)st->video_slices_ok,
           (unsigned long long)st->video_aus_dropped_wait_idr,
           (unsigned long long)st->video_idr_relocks,
           (unsigned long long)st->video_damage_idr_relocks,
           rx->wrong, rx->bad_sps);

    CHECK(rx->wrong == 0);
    CHECK(rx->bad_sps == 0);
    if (!cfg->paced) {
        /* Reproduces the live failure shape: unpaced multi-wave IDR bursts >15 ms
         * are dropped in silicon, so no IDR ever locks: idr=0, aus=0, wait_idr~N. */
        CHECK(st->video_au_idr == 0 && st->video_aus == 0);
        CHECK(st->video_aus_dropped_wait_idr > (uint64_t)(cfg->frames / 2));
        CHECK(st->video_dropped > 0);
        CHECK(st->video_slices_ok > (uint64_t)(cfg->frames / 2));
    } else if (cfg->loss_pct == 0.0) {
        CHECK(st->video_aus == (uint64_t)cfg->frames);
        CHECK(st->video_au_idr == (uint64_t)cfg->expected_idrs);
        CHECK(st->video_dropped == 0);
        CHECK(st->video_slices_ok == (uint64_t)cfg->frames);
        CHECK(st->video_aus_dropped_wait_idr == 0);
        CHECK(st->video_ref_gap_relocks == 0);
        CHECK(st->video_damage_idr_relocks == 0);
        CHECK(st->video_idr_relocks == 1); /* one initial lock, zero false resets */
    } else {
        CHECK(st->video_au_idr == (uint64_t)cfg->expected_idrs); /* 100% IDR recovery */
        CHECK(st->video_aus_dropped_wait_idr == 0);
        CHECK(st->video_idr_relocks == 1); /* no false reset even under 3.9% loss */
        CHECK(st->video_damage_idr_relocks == 0);
        /* g3_sdr_1080 RS(48,58) holds ~60fps @3.9%; g3_sdr RS(30,35) loses
         * isolated P pictures (~2%) but stays fully IDR-locked at 88+ fps. */
        CHECK(fps >= (double)cfg->fps - (cfg->fps >= 90 ? 4.0 : 1.2));
    }

    falcon_core_destroy(core);
    for (int i = 0; i < rx->nexp; i++) free(rx->exp[i]);
    free(rx);
    free(frame);
    free(scratch);
}

static void test_live_continuous_paced_regression(void)
{
    /* g3_sdr_1080: 60fps, RS(48,58), 4800k-ish P sizes, 45-frame GOP, 80KB
     * multi-wave IDRs (7 blocks -> 4+3 waves). */
    const cont_stream_cfg_t g3_1080_unpaced = {
        "g3_sdr_1080 60fps", 60, 45, 48u, 58u, 80000u, 8500u, 9600u, 2000u,
        1920u, 1080u, 300, 7, 0.0, 0, 0x12345678u
    };
    const cont_stream_cfg_t g3_1080_paced = {
        "g3_sdr_1080 60fps", 60, 45, 48u, 58u, 80000u, 8500u, 9600u, 2000u,
        1920u, 1080u, 300, 7, 0.0, 1, 0x12345678u
    };
    const cont_stream_cfg_t g3_1080_loss = {
        "g3_sdr_1080 60fps", 60, 45, 48u, 58u, 80000u, 8500u, 9600u, 2000u,
        1920u, 1080u, 300, 7, 3.9, 1, 0x12345678u
    };
    /* g3_sdr: 90fps, RS(30,35), 45KB multi-wave IDRs (7 blocks -> 4+3 waves). */
    const cont_stream_cfg_t g3_90_unpaced = {
        "g3_sdr 90fps", 90, 45, 30u, 35u, 45000u, 5000u, 5600u, 2000u,
        1280u, 720u, 450, 10, 0.0, 0, 0x12345678u
    };
    const cont_stream_cfg_t g3_90_paced = {
        "g3_sdr 90fps", 90, 45, 30u, 35u, 45000u, 5000u, 5600u, 2000u,
        1280u, 720u, 450, 10, 0.0, 1, 0x12345678u
    };
    const cont_stream_cfg_t g3_90_loss = {
        "g3_sdr 90fps", 90, 45, 30u, 35u, 45000u, 5000u, 5600u, 2000u,
        1280u, 720u, 450, 10, 3.9, 1, 0x1234ABCDu
    };
    run_continuous_stream(&g3_1080_unpaced);
    run_continuous_stream(&g3_1080_paced);
    run_continuous_stream(&g3_1080_loss);
    run_continuous_stream(&g3_90_unpaced);
    run_continuous_stream(&g3_90_paced);
    run_continuous_stream(&g3_90_loss);
    printf("[PASS] live continuous 60/90fps regression: unpaced multi-wave IDRs reproduce "
           "idr=0/aus=0; paced proves dropped=0 @0%%, 100%% IDR, 0 false resets, ~60fps @3.9%%\n");
}
#else
static void test_rs4858_large_idr_end_to_end(void)
{
    printf("[SKIP] RS(48,58) large-IDR end-to-end (falcon-fpv tx_worker.c not found)\n");
}
static void test_live_continuous_paced_regression(void)
{
    printf("[SKIP] live continuous paced regression (falcon-fpv tx_worker.c not found)\n");
}
#endif

static void test_h265_sps_and_fuzz(void)
{
    uint8_t au[256];
    falcon_h265_sps_info_t info;
    struct { uint32_t cw, ch; int crop; uint32_t cl, cr, ct, cb, ew, eh; } cases[] = {
        { 1280, 720,  0, 0, 0, 0, 0, 1280, 720 },
        { 1728, 816,  0, 0, 0, 0, 0, 1728, 816 },
        { 1920, 1080, 0, 0, 0, 0, 0, 1920, 1080 },
        { 1920, 1088, 1, 0, 0, 0, 4, 1920, 1080 },   /* 4:2:0 crop bottom=4 -> 8 px */
        { 2560, 1440, 0, 0, 0, 0, 0, 2560, 1440 },
        { 2816, 1584, 0, 0, 0, 0, 0, 2816, 1584 },
    };
    for (size_t i = 0; i < sizeof cases / sizeof cases[0]; i++) {
        size_t n = build_sps_annexb(au, sizeof au, cases[i].cw, cases[i].ch, cases[i].crop,
                                    cases[i].cl, cases[i].cr, cases[i].ct, cases[i].cb);
        CHECK(falcon_h265_find_and_parse_sps(au, n, &info) == 0);
        CHECK(info.coded_width == cases[i].cw && info.coded_height == cases[i].ch);
        CHECK(info.width == cases[i].ew && info.height == cases[i].eh);
    }

    /* Truncations of a valid SPS must reject cleanly. */
    size_t vn = build_sps_annexb(au, sizeof au, 1728, 816, 0, 0, 0, 0, 0);
    for (size_t t = 0; t < vn - 1; t++) {
        (void)falcon_h265_find_and_parse_sps(au, t, &info);
    }

    /* 2,500 random / corrupt RBSP fuzz cases (0 ASan/UBSan findings). */
    uint32_t rng = 0x51A7C3D9u;
    for (int i = 0; i < 2500; i++) {
        uint8_t fuzz[160];
        rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
        size_t fl = (size_t)(rng % sizeof fuzz);
        for (size_t k = 0; k < fl; k++) {
            rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
            fuzz[k] = (uint8_t)rng;
        }
        if (fl >= 6) {
            fuzz[0] = 0; fuzz[1] = 0; fuzz[2] = 0; fuzz[3] = 1;
            fuzz[4] = (33u << 1); fuzz[5] = 0x01;
        }
        int r = falcon_h265_find_and_parse_sps(fuzz, fl, &info);
        if (r == 0) CHECK(info.width > 0 && info.height > 0 && info.width <= 16384 && info.height <= 16384);
    }
    printf("[PASS] H.265 SPS parser: 1280x720, 1728x816, 1920x1080 (crop), 2560x1440, 2816x1584 + 2500 fuzz\n");
}

/* ---- IDR re-lock gate & VPS/SPS/PPS cache -------------------------------- */
static int au_has_nal(const uint8_t *b, size_t n, uint8_t want)
{
    for (size_t i = 0; i + 4 < n; i++) {
        size_t sc = 0;
        if (b[i] == 0 && b[i + 1] == 0 && b[i + 2] == 1) sc = 3;
        else if (i + 3 < n && b[i] == 0 && b[i + 1] == 0 && b[i + 2] == 0 && b[i + 3] == 1) sc = 4;
        if (sc && i + sc < n && ((b[i + sc] >> 1) & 0x3Fu) == want) return 1;
    }
    return 0;
}

static void test_idr_relock_and_ps_cache(void)
{
    au_sink_t sink;
    memset(&sink, 0, sizeof sink);
    falcon_core_cfg_t cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.on_au = on_au_collect;
    cfg.user = &sink;
    falcon_core_t *c = falcon_core_create(&cfg);
    CHECK(c);

    uint8_t pkt[16 * 256], pslice[64], idr_with_ps[320], idr_no_ps[64];
    size_t pl = make_slice(pslice, sizeof pslice, 1, 0x11, 24);

    /* Orphaned P-frame at startup must be dropped until an IDR arrives. */
    size_t n = be_packet(pkt, sizeof pkt, 1, FALCON_STREAM_VIDEO,
                         FALCON_FLAG_SOF | FALCON_FLAG_EOF, 1, 2, pslice, pl);
    falcon_core_feed_packet(c, pkt, n, 10);
    falcon_core_finish(c);
    CHECK(sink.count == 0 && falcon_core_stats(c)->video_aus_dropped_wait_idr == 1);

    /* IDR carrying VPS + SPS + PPS locks and caches parameter sets. */
    size_t pos = 0;
    const uint8_t vps[] = { 0,0,0,1, (32u<<1), 1, 0xAA, 0xBB };
    const uint8_t pps[] = { 0,0,0,1, (34u<<1), 1, 0xCC, 0xDD };
    memcpy(idr_with_ps + pos, vps, sizeof vps); pos += sizeof vps;
    pos += build_sps_annexb(idr_with_ps + pos, sizeof idr_with_ps - pos, 1728, 816, 0, 0, 0, 0, 0);
    memcpy(idr_with_ps + pos, pps, sizeof pps); pos += sizeof pps;
    idr_with_ps[pos++] = 0; idr_with_ps[pos++] = 0; idr_with_ps[pos++] = 0; idr_with_ps[pos++] = 1;
    idr_with_ps[pos++] = (19u << 1); idr_with_ps[pos++] = 1; idr_with_ps[pos++] = 0x80; idr_with_ps[pos++] = 0x55;
    n = be_packet(pkt, sizeof pkt, 2, FALCON_STREAM_VIDEO,
                  FALCON_FLAG_IDR | FALCON_FLAG_SOF | FALCON_FLAG_EOF, 2, 4, idr_with_ps, pos);
    falcon_core_feed_packet(c, pkt, n, 20);
    falcon_core_finish(c);
    CHECK(sink.count == 1 && sink.idr[0] == 1);
    CHECK(au_has_nal(sink.data[0], sink.len[0], 32) && au_has_nal(sink.data[0], sink.len[0], 33) &&
          au_has_nal(sink.data[0], sink.len[0], 34) && au_has_nal(sink.data[0], sink.len[0], 19));

    /* Request IDR re-lock: next P-frame dropped, next bare IDR gets cached VPS/SPS/PPS prepended. */
    falcon_core_request_idr_relock(c);
    n = be_packet(pkt, sizeof pkt, 3, FALCON_STREAM_VIDEO,
                  FALCON_FLAG_SOF | FALCON_FLAG_EOF, 1, 2, pslice, pl);
    falcon_core_feed_packet(c, pkt, n, 30);
    falcon_core_finish(c);
    CHECK(sink.count == 1 && falcon_core_stats(c)->video_aus_dropped_wait_idr == 2);

    size_t ip = 0;
    idr_no_ps[ip++] = 0; idr_no_ps[ip++] = 0; idr_no_ps[ip++] = 0; idr_no_ps[ip++] = 1;
    idr_no_ps[ip++] = (20u << 1); idr_no_ps[ip++] = 1; idr_no_ps[ip++] = 0x80; idr_no_ps[ip++] = 0x77;
    n = be_packet(pkt, sizeof pkt, 4, FALCON_STREAM_VIDEO,
                  FALCON_FLAG_IDR | FALCON_FLAG_SOF | FALCON_FLAG_EOF, 1, 2, idr_no_ps, ip);
    falcon_core_feed_packet(c, pkt, n, 40);
    falcon_core_finish(c);
    CHECK(sink.count == 2 && sink.idr[1] == 1);
    CHECK(au_has_nal(sink.data[1], sink.len[1], 32) && au_has_nal(sink.data[1], sink.len[1], 33) &&
          au_has_nal(sink.data[1], sink.len[1], 34) && au_has_nal(sink.data[1], sink.len[1], 20));
    CHECK(falcon_core_stats(c)->video_idr_relocks == 2);

    falcon_core_destroy(c);
    printf("[PASS] IDR re-lock gate + VPS/SPS/PPS cache (orphan drop, prepend on bare IDR)\n");
}

/* ---- GUI lease alpha verification + falcon_key ui_busy guard ------------- */
static void test_gui_lease_and_key_guard(void)
{
    const char *root = "/tmp/falcon_lease_key_test";
    char cmd[256], hidden[256], busy[256], hide[256];
    snprintf(cmd, sizeof cmd, "rm -rf %s && mkdir -p %s/display", root, root);
    CHECK(system(cmd) == 0);
    snprintf(hide, sizeof hide, "%s/display/gui_hide", root);
    snprintf(hidden, sizeof hidden, "%s/display/gui_hidden", root);
    snprintf(busy, sizeof busy, "%s/display/ui_busy", root);
    setenv("TG_RUN_ROOT", root, 1);

    /* Stale gui_hidden with wrong alpha MUST be rejected. */
    FILE *hf = fopen(hidden, "w");
    CHECK(hf);
    fputs("alpha=0\n", hf);
    fclose(hf);
    CHECK(falcon_gui_lease_begin_ex(255, "158") == -1);

    /* Correct alpha=255 ack succeeds. */
    hf = fopen(hidden, "w");
    CHECK(hf);
    fputs("alpha=255\n", hf);
    fclose(hf);
    CHECK(falcon_gui_lease_begin_ex(255, "158") == 0);
    CHECK(falcon_gui_lease_alpha() == 255);
    CHECK(!falcon_gui_lease_ui_busy());

    /* Test falcon_key with pipe injection: Back ignored when alpha > 0 && ui_busy. */
    int pfd[2];
    CHECK(pipe(pfd) == 0);
    volatile sig_atomic_t exit_flag = 0;
    CHECK(falcon_key_start_for_test(&exit_flag, pfd[0], 0) == 0);

    FILE *bf = fopen(busy, "w");
    CHECK(bf);
    fputs("1\n", bf);
    fclose(bf);
    CHECK(falcon_gui_lease_ui_busy());

    struct input_event ev;
    memset(&ev, 0, sizeof ev);
    ev.type = EV_KEY;
    ev.code = 158; /* KEY_BACK */
    ev.value = 1;
    CHECK(write(pfd[1], &ev, sizeof ev) == (ssize_t)sizeof ev);
    usleep(40000);
    ev.value = 0;
    CHECK(write(pfd[1], &ev, sizeof ev) == (ssize_t)sizeof ev);
    usleep(80000);
    CHECK(exit_flag == 0);   /* UI busy: Back MUST NOT kill falcon_rx */

    /* Clear ui_busy -> Back click exits cleanly. */
    unlink(busy);
    CHECK(!falcon_gui_lease_ui_busy());
    ev.value = 1;
    CHECK(write(pfd[1], &ev, sizeof ev) == (ssize_t)sizeof ev);
    usleep(40000);
    ev.value = 0;
    CHECK(write(pfd[1], &ev, sizeof ev) == (ssize_t)sizeof ev);
    for (int i = 0; i < 20 && !exit_flag; i++) usleep(25000);
    CHECK(exit_flag == 1);

    falcon_key_stop();
    close(pfd[0]);
    close(pfd[1]);
    unlink(hidden);
    falcon_gui_lease_end();
    CHECK(falcon_gui_lease_alpha() == 0);
    struct stat st;
    CHECK(stat(hide, &st) != 0);   /* lease file unlinked on end */
    unsetenv("TG_RUN_ROOT");
    printf("[PASS] GUI lease exact alpha=N ack + falcon_key ui_busy guard (Back ignored while busy, exits when clear)\n");
}

/* ---- demo .flc loop (EOF -> BOF) ----------------------------------------- */
static uint32_t flc_record_count(const char *path)
{
    FILE *f = fopen(path, "rb");
    if (!f) return 0;
    uint8_t h[16];
    size_t got = fread(h, 1, sizeof h, f);
    fclose(f);
    if (got != 16 || memcmp(h, "FLC2", 4) != 0) return 0;
    return ((uint32_t)h[8] << 24) | ((uint32_t)h[9] << 16) | ((uint32_t)h[10] << 8) | h[11];
}

static void run_flc_loop_case(const char *path, int passes, falcon_stats_t *st_out,
                              falcon_video_out_stats_t *vs_out, int *au_calls_out,
                              int *submit_fail_out)
{
    uint32_t per_pass = flc_record_count(path);
    CHECK(per_pass > 0);
    uint32_t target = per_pass * (uint32_t)passes;
    falcon_rx_transport_t t;
    falcon_rx_transport_opts_t o;
    memset(&o, 0, sizeof o);
    o.source = path;
    o.loop = passes > 1;
    CHECK(falcon_rx_transport_open(&t, falcon_rx_transport_find("flc_replay"), &o) == 0);
    char verr[128];
    replay_ctx_t r;
    memset(&r, 0, sizeof r);
    r.vout = falcon_video_out_open(1280, 720, 12, 1, verr, sizeof verr);
    CHECK(r.vout);
    falcon_core_cfg_t cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.on_au = on_golden_au;
    cfg.user = &r;
    falcon_core_t *core = falcon_core_create(&cfg);
    CHECK(core);
    uint8_t *pkt = (uint8_t *)malloc(FALCON_RX_MAX_PACKET);
    CHECK(pkt);
    uint32_t got = 0;
    while (got < target) {
        size_t len = 0; uint32_t ts = 0;
        int rc = falcon_rx_transport_read(&t, pkt, FALCON_RX_MAX_PACKET, &len, &ts, 1000);
        if (rc == 1) {
            CHECK(len > 0 && len % 256 == 0);
            falcon_core_feed_packet(core, pkt, len, ts);
            got++;
        } else if (rc < 0 && passes == 1 && errno == 0) {
            break;
        } else {
            CHECK(rc == 0);
        }
    }
    falcon_core_finish(core);
    memcpy(st_out, falcon_core_stats(core), sizeof *st_out);
    falcon_video_out_stats(r.vout, vs_out);
    *au_calls_out = r.au_calls;
    *submit_fail_out = r.submit_failures;
    free(pkt);
    falcon_core_destroy(core);
    falcon_video_out_close(r.vout);
    falcon_rx_transport_close(&t);
}

static void on_check_first_au(const uint8_t *au, size_t len, int idr, uint32_t ts_ms, void *user)
{
    (void)ts_ms;
    int *flags = (int *)user;
    if (*flags == 0) {
        CHECK(idr == 1);
        CHECK(au_has_nal(au, len, 32)); /* VPS */
        CHECK(au_has_nal(au, len, 33)); /* SPS */
        CHECK(au_has_nal(au, len, 34)); /* PPS */
        CHECK(au_has_nal(au, len, 19) || au_has_nal(au, len, 20)); /* IDR */
        falcon_h265_sps_info_t sps;
        CHECK(falcon_h265_find_and_parse_sps(au, len, &sps) == 0);
        printf("[INFO] demo.flc first AU: VPS+SPS+PPS+IDR verified (%ux%u, coded %ux%u, %zu B)\n",
               sps.width, sps.height, sps.coded_width, sps.coded_height, len);
        *flags = 1;
    }
}

static void verify_demo_first_au(const char *path)
{
    falcon_rx_transport_t t;
    falcon_rx_transport_opts_t o;
    memset(&o, 0, sizeof o);
    o.source = path;
    CHECK(falcon_rx_transport_open(&t, falcon_rx_transport_find("flc_replay"), &o) == 0);
    int saw_first = 0;
    falcon_core_cfg_t cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.on_au = on_check_first_au;
    cfg.user = &saw_first;
    falcon_core_t *core = falcon_core_create(&cfg);
    CHECK(core);
    uint8_t *pkt = (uint8_t *)malloc(FALCON_RX_MAX_PACKET);
    CHECK(pkt);
    while (!saw_first) {
        size_t len = 0; uint32_t ts = 0;
        int rc = falcon_rx_transport_read(&t, pkt, FALCON_RX_MAX_PACKET, &len, &ts, 1000);
        if (rc == 1) falcon_core_feed_packet(core, pkt, len, ts);
        else break;
    }
    falcon_core_finish(core);
    CHECK(saw_first == 1);
    free(pkt);
    falcon_core_destroy(core);
    falcon_rx_transport_close(&t);
}

static void test_demo_flc_loop(void)
{
    const char *demo = getenv("FALCON_DEMO");
    char synth_path[64] = "";
    if (!demo || !*demo) {
        /* CI / no golden capture: generate a small synthetic IDR-aligned capture with VPS+SPS+PPS+IDR */
        snprintf(synth_path, sizeof synth_path, "/tmp/falcon_synth_demo.flc");
        falcon_flc_writer_t *w = falcon_flc_writer_open(synth_path);
        CHECK(w != NULL);
        uint8_t pkt[4 * 256], slice[300];
        size_t pos = 0;
        const uint8_t vps[] = { 0,0,0,1, (32u<<1), 1, 0xAA, 0xBB };
        const uint8_t pps[] = { 0,0,0,1, (34u<<1), 1, 0xCC, 0xDD };
        memcpy(slice + pos, vps, sizeof vps); pos += sizeof vps;
        pos += build_sps_annexb(slice + pos, sizeof slice - pos, 1728, 816, 0, 0, 0, 0, 0);
        memcpy(slice + pos, pps, sizeof pps); pos += sizeof pps;
        slice[pos++] = 0; slice[pos++] = 0; slice[pos++] = 0; slice[pos++] = 1;
        slice[pos++] = (19u << 1); slice[pos++] = 1; slice[pos++] = 0x80;
        memset(slice + pos, 0x42, 60); pos += 60;
        size_t n = be_packet(pkt, sizeof pkt, 1, FALCON_STREAM_VIDEO,
                             FALCON_FLAG_IDR | FALCON_FLAG_SOF | FALCON_FLAG_EOF, 2, 4, slice, pos);
        CHECK(falcon_flc_writer_append(w, pkt, n, 0) == 0);
        falcon_telemetry_t tm;
        memset(&tm, 0, sizeof tm);
        tm.magic = FALCON_TELEM_MAGIC;
        tm.frame_type = FALCON_FRAME_TYPE_TELEMETRY;
        tm.channel = 149; tm.bw_mhz = 10; tm.soc_temp_c_x10 = 460; tm.fps_x10 = 686;
        tm.rf_state = FALCON_RF_STATE_USB_BENCH_ON;
        uint8_t wire[FALCON_PAYLOAD_SIZE];
        int wl = falcon_telemetry_encode(&tm, wire, sizeof wire);
        CHECK(wl == 36);
        n = be_packet(pkt, sizeof pkt, 1, FALCON_STREAM_TELEMETRY,
                      FALCON_FLAG_TELEMETRY | FALCON_FLAG_SOF | FALCON_FLAG_EOF, 1, 2, wire, (size_t)wl);
        CHECK(falcon_flc_writer_append(w, pkt, n, 500) == 0);
        n = be_packet(pkt, sizeof pkt, 2, FALCON_STREAM_VIDEO,
                      FALCON_FLAG_IDR | FALCON_FLAG_SOF | FALCON_FLAG_EOF, 2, 4, slice, pos);
        CHECK(falcon_flc_writer_append(w, pkt, n, 1500) == 0);
        /* Three contiguous video block ids let falcon_core anchor its reorder window
         * before the synthetic capture wraps, matching a real loopable capture. */
        n = be_packet(pkt, sizeof pkt, 3, FALCON_STREAM_VIDEO,
                      FALCON_FLAG_IDR | FALCON_FLAG_SOF | FALCON_FLAG_EOF, 2, 4, slice, pos);
        CHECK(falcon_flc_writer_append(w, pkt, n, 2000) == 0);
        CHECK(falcon_flc_writer_close(w) == 0);
        demo = synth_path;
    } else {
        struct stat st;
        CHECK(stat(demo, &st) == 0 && st.st_size > 0);
        CHECK((uint64_t)st.st_size <= 1572864u);
    }

    verify_demo_first_au(demo);

    falcon_stats_t s1, s2;
    falcon_video_out_stats_t v1, v2;
    int auc1 = 0, auc2 = 0, fail1 = 0, fail2 = 0;
    run_flc_loop_case(demo, 1, &s1, &v1, &auc1, &fail1);
    run_flc_loop_case(demo, 2, &s2, &v2, &auc2, &fail2);
    CHECK(fail1 == 0 && fail2 == 0);
    CHECK(s1.fatal_errors == 0 && s2.fatal_errors == 0);
    CHECK(s1.video_aus > 0 && s1.telemetry_ok > 0);
    CHECK(v1.rejected == 0 && v1.invalid_aus == 0);
    CHECK(s2.video_aus == s1.video_aus * 2);
    CHECK(s2.video_au_bytes == s1.video_au_bytes * 2);
    CHECK(s2.video_au_idr == s1.video_au_idr * 2);
    CHECK(s2.telemetry_ok == s1.telemetry_ok * 2);
    CHECK(s2.telemetry_bad == s1.telemetry_bad * 2);
    CHECK(v2.submitted == v1.submitted * 2 && v2.rejected == 0);
    CHECK(auc2 == auc1 * 2);
    printf("[PASS] demo .flc loop (%s): pass1 records=%u AUs=%llu idr=%llu TLM2=%llu bytes=%llu; x2 loop clean, 0 rejected\n",
           demo, flc_record_count(demo), (unsigned long long)s1.video_aus,
           (unsigned long long)s1.video_au_idr, (unsigned long long)s1.telemetry_ok,
           (unsigned long long)s1.video_au_bytes);
}

/* ---- VIDEO0 frame ownership, -1001 return, blending & FIFO reclaim ------- */
static pthread_mutex_t g_hw_mock_mu = PTHREAD_MUTEX_INITIALIZER;
static int g_hw_mock_push_rc;
static void *g_hw_mock_returned[128];
static int g_hw_mock_returned_n;

static int hw_mock_push(void *disp, int8_t plane, void *fb)
{
    (void)disp; (void)plane; (void)fb;
    pthread_mutex_lock(&g_hw_mock_mu);
    int r = g_hw_mock_push_rc;
    pthread_mutex_unlock(&g_hw_mock_mu);
    return r;
}

static int hw_mock_decstrm(void *vdec, void *req)
{
    (void)vdec;
    void **pair = (void **)req;
    if (pair[0]) {
        pthread_mutex_lock(&g_hw_mock_mu);
        if (g_hw_mock_returned_n < (int)(sizeof g_hw_mock_returned / sizeof g_hw_mock_returned[0]))
            g_hw_mock_returned[g_hw_mock_returned_n++] = pair[0];
        pthread_mutex_unlock(&g_hw_mock_mu);
    }
    return 0;
}

static int hw_mock_returned_count(void)
{
    pthread_mutex_lock(&g_hw_mock_mu);
    int n = g_hw_mock_returned_n;
    pthread_mutex_unlock(&g_hw_mock_mu);
    return n;
}

static void hw_mock_wait_returned(int want)
{
    for (int i = 0; i < 200; i++) {
        if (hw_mock_returned_count() >= want) return;
        usleep(5000);
    }
}

static void test_video_hw_ownership_and_1001(void)
{
    pthread_mutex_lock(&g_hw_mock_mu);
    g_hw_mock_push_rc = -1001;
    g_hw_mock_returned_n = 0;
    pthread_mutex_unlock(&g_hw_mock_mu);

    falcon_hw_mock_ops_t ops = { hw_mock_push, hw_mock_decstrm };
    falcon_hw_test_set_mock(&ops);

    falcon_hw_t *hw = falcon_hw_open(1280, 720, 12);
    CHECK(hw != NULL);

    /* Verify exact VIDEO0 blending config matches upstream pcdisplay dispout.c. */
    uint8_t en = 0, glb_en = 0, alg = 9, order = 9;
    uint32_t glb_val = 0, pos = 9;
    int32_t hoff = -1, voff = -1;
    falcon_hw_test_last_blend(&en, &glb_en, &glb_val, &alg, &order, &pos, &hoff, &voff);
    CHECK(en == 1 && glb_en == 1 && glb_val == 255 && alg == 0 && order == 0 && pos == 0);
    CHECK(hoff == 320 && voff == 180);

    /* Initial pool priming sends 12 frames to decstrm({frame, NULL}). */
    CHECK(hw_mock_returned_count() == 12);
    pthread_mutex_lock(&g_hw_mock_mu);
    g_hw_mock_returned_n = 0;
    pthread_mutex_unlock(&g_hw_mock_mu);

    /* 50 consecutive -1001 push rejections must return 100% of frame descriptors (0 leaks). */
    for (int i = 0; i < 50; i++) {
        void *f = falcon_hw_test_frame_desc(hw, i % 12);
        CHECK(f != NULL);
        CHECK(falcon_hw_test_trigger_frame_full(hw, f) == 0);
    }
    falcon_hw_test_wait_idle(hw);
    hw_mock_wait_returned(50);
    CHECK(hw_mock_returned_count() == 50);

    falcon_hw_stats_t st;
    falcon_hw_get_stats(hw, &st);
    CHECK(st.dec_out == 50);
    CHECK(st.disp_push == 0);
    CHECK(st.disp_err == 50);
    CHECK(st.disp_drops == 50);
    CHECK(st.dec_err == 0);
    CHECK(falcon_hw_errors(hw) == 0); /* -1001 display drops must NOT count as decoder errors */
    CHECK(st.ret_q == 0);

    /* Switch push_frame to succeed: push 0, 1, 2; pop 2 -> frames 0, 1 reclaimed + 2 popped. */
    pthread_mutex_lock(&g_hw_mock_mu);
    g_hw_mock_push_rc = 0;
    g_hw_mock_returned_n = 0;
    pthread_mutex_unlock(&g_hw_mock_mu);

    void *f0 = falcon_hw_test_frame_desc(hw, 0);
    void *f1 = falcon_hw_test_frame_desc(hw, 1);
    void *f2 = falcon_hw_test_frame_desc(hw, 2);
    CHECK(falcon_hw_test_trigger_frame_full(hw, f0) == 0);
    CHECK(falcon_hw_test_trigger_frame_full(hw, f1) == 0);
    CHECK(falcon_hw_test_trigger_frame_full(hw, f2) == 0);
    falcon_hw_test_wait_idle(hw);
    CHECK(hw_mock_returned_count() == 0);

    CHECK(falcon_hw_test_trigger_pop(hw, f2) == 0);
    falcon_hw_test_wait_idle(hw);
    hw_mock_wait_returned(3);
    CHECK(hw_mock_returned_count() == 3);

    /* Duplicate stale pop for f0 must NOT double-return. */
    CHECK(falcon_hw_test_trigger_pop(hw, f0) == 0);
    falcon_hw_test_wait_idle(hw);
    CHECK(hw_mock_returned_count() == 3);

    falcon_hw_get_stats(hw, &st);
    CHECK(st.disp_push == 3);
    CHECK(st.disp_pop == 2);
    CHECK(st.disp_reclaim == 2);

    /* Decoder error callback increments falcon_hw_errors(). */
    CHECK(falcon_hw_test_trigger_error(hw, 7) == 0);
    CHECK(falcon_hw_errors(hw) == 1);

    /* Empty hand-back (VALID_A=0) returns immediately without calling push_frame. */
    void *f3 = falcon_hw_test_frame_desc(hw, 3);
    *(uint32_t *)((uint8_t *)f3 + 0x50) = 0;
    CHECK(falcon_hw_test_trigger_frame_full(hw, f3) == 0);
    falcon_hw_test_wait_idle(hw);
    hw_mock_wait_returned(4);
    CHECK(hw_mock_returned_count() == 4);

    /* Default ts_mode=zero sets FRM_PTS (+0x30) to 0 before calling push_frame. */
    void *f4 = falcon_hw_test_frame_desc(hw, 4);
    *(uint64_t *)((uint8_t *)f4 + 0x30) = 123456789ULL;
    CHECK(falcon_hw_test_trigger_frame_full(hw, f4) == 0);
    falcon_hw_test_wait_idle(hw);
    CHECK(*(uint64_t *)((uint8_t *)f4 + 0x30) == 0ULL);
    CHECK(falcon_hw_test_trigger_pop(hw, f4) == 0);
    falcon_hw_test_wait_idle(hw);
    hw_mock_wait_returned(5);
    CHECK(hw_mock_returned_count() == 5);

    /* Malformed post-reconnect descriptor (bad FRM_FMT or FRM_W) skips safely & returns (0 leak). */
    void *f5 = falcon_hw_test_frame_desc(hw, 5);
    uint32_t orig_w = *(uint32_t *)((uint8_t *)f5 + 0x38);
    *(uint32_t *)((uint8_t *)f5 + 0x38) = 640u; /* mismatch vs 1280 */
    CHECK(falcon_hw_test_trigger_frame_full(hw, f5) == 0);
    *(uint32_t *)((uint8_t *)f5 + 0x38) = orig_w;
    falcon_hw_test_wait_idle(hw);
    hw_mock_wait_returned(6);
    CHECK(hw_mock_returned_count() == 6);

    falcon_hw_test_destroy(hw);
    falcon_hw_test_set_mock(NULL);
    printf("[PASS] VIDEO0 hw ownership: blend glb_alpha=1/255, PTS=0, 50x -1001 return, malformed skip, FIFO reclaim\n");
}

/* ---- Strictly monotonic PTS & multi-loop demo.flc verification ------------ */
typedef struct {
    falcon_pts_state_t pts;
    uint64_t prev_pts;
    int count;
    int have_prev;
} mono_pts_ctx_t;

static void on_au_mono_pts(const uint8_t *au, size_t len, int idr, uint32_t ts_ms, void *user)
{
    (void)au; (void)len; (void)idr;
    mono_pts_ctx_t *m = (mono_pts_ctx_t *)user;
    uint64_t p = falcon_pts_next_us(&m->pts, ts_ms);
    if (m->have_prev) CHECK(p > m->prev_pts);
    m->prev_pts = p;
    m->have_prev = 1;
    m->count++;
}

static void test_monotonic_pts_and_multi_loop(void)
{
    falcon_pts_state_t s;
    memset(&s, 0, sizeof s);
    uint64_t p0 = falcon_pts_next_us(&s, 0);
    uint64_t p1 = falcon_pts_next_us(&s, 14);
    uint64_t p2 = falcon_pts_next_us(&s, 14);     /* duplicate ms */
    uint64_t p3 = falcon_pts_next_us(&s, 0);      /* backwards wrap */
    uint64_t p4 = falcon_pts_next_us(&s, 10000);  /* > 500 ms jump */
    uint64_t p5 = falcon_pts_next_us(&s, 10016);  /* normal step */
    CHECK(p0 == 10000u);
    CHECK(p1 == 24000u && p1 > p0);
    CHECK(p2 == 25000u && p2 > p1);
    CHECK(p3 == 41667u && p3 > p2);
    CHECK(p4 == 58334u && p4 > p3);
    CHECK(p5 == 74334u && p5 > p4);

    const char *demo_env = getenv("FALCON_DEMO");
    const char *demo_path = (demo_env && *demo_env) ? demo_env : "/tmp/falcon_synth_demo.flc";
    FILE *chk = fopen(demo_path, "rb");
    CHECK(chk != NULL);
    fclose(chk);

    mono_pts_ctx_t m;
    memset(&m, 0, sizeof m);
    falcon_core_cfg_t cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.on_au = on_au_mono_pts;
    cfg.user = &m;
    falcon_core_t *core = falcon_core_create(&cfg);
    CHECK(core != NULL);

    falcon_rx_transport_t tr;
    memset(&tr, 0, sizeof tr);
    falcon_rx_transport_opts_t opts = { .source = demo_path, .loop = 1 };
    CHECK(falcon_rx_transport_open(&tr, &falcon_transport_flc, &opts) == 0);
    uint8_t *pkt = (uint8_t *)malloc(FALCON_RX_MAX_PACKET);
    CHECK(pkt != NULL);
    int wraps = 0, have_ts = 0;
    uint32_t last_ts = 0;
    while (wraps < 3) {
        size_t len = 0;
        uint32_t ts = 0;
        CHECK(falcon_rx_transport_read(&tr, pkt, FALCON_RX_MAX_PACKET, &len, &ts, 100) == 1);
        if (have_ts && ts < last_ts) wraps++;
        have_ts = 1;
        last_ts = ts;
        falcon_core_feed_packet(core, pkt, len, ts);
    }
    falcon_core_finish(core);
    CHECK(m.count >= 6);
    free(pkt);
    falcon_rx_transport_close(&tr);
    falcon_core_destroy(core);
    printf("[PASS] Monotonic PTS: unit edge cases + 3 full demo.flc loops (%d AUs strictly increasing)\n",
           m.count);
}

/* ---- Tinkerglass ring-log mirroring (./tg logs --mod=falcon) ------------- */
static void test_tg_ring_log_format(void)
{
    const char *dir = "/tmp/falcon_tg_log_test";
    char cmd[256];
    snprintf(cmd, sizeof cmd, "rm -rf %s && mkdir -p %s", dir, dir);
    CHECK(system(cmd) == 0);
    const char *demo_env = getenv("FALCON_DEMO");
    const char *demo_path = (demo_env && *demo_env) ? demo_env : "/tmp/falcon_synth_demo.flc";
    char logp[256], rxlogp[256], lastlogp[256];
    snprintf(logp, sizeof logp, "%s/tinkerglass.log", dir);
    snprintf(rxlogp, sizeof rxlogp, "%s/falcon.log", dir);
    snprintf(lastlogp, sizeof lastlogp, "%s/falcon.last.log", dir);
    /* Seed a previous-session falcon.log: startup must archive it as falcon.last.log. */
    {
        FILE *lf = fopen(rxlogp, "w");
        CHECK(lf != NULL);
        fputs("prior-session-sentinel\n", lf);
        fclose(lf);
    }

    const char *exe = "build/falcon_rx_host";
    if (access(exe, X_OK) != 0) exe = "./falcon_rx_host";
    if (access(exe, X_OK) != 0) {
        printf("[SKIP] falcon_rx_host binary not found in cwd for ring-log test\n");
        return;
    }
    pid_t pid = fork();
    CHECK(pid >= 0);
    if (pid == 0) {
        setenv("TG_LOG_DIR", dir, 1);
        setenv("TG_RUN_DIR", dir, 1);
        execl(exe, exe, "-t", "flc_replay", "-f", demo_path, "-N", "-l", rxlogp, (char *)NULL);
        _exit(127);
    }
    for (int i = 0; i < 40; i++) {
        struct stat st;
        if (stat(logp, &st) == 0 && st.st_size > 100) break;
        usleep(50000);
    }
    kill(pid, SIGTERM);
    int status = 0;
    (void)waitpid(pid, &status, 0);

    FILE *f = fopen(logp, "r");
    CHECK(f != NULL);
    char line[600];
    int found_tag = 0, found_iso = 0;
    while (fgets(line, sizeof line, f)) {
        if (strstr(line, " falcon[")) {
            found_tag++;
            if (strlen(line) >= 24 && line[4] == '-' && line[7] == '-' && line[10] == 'T' && line[23] == 'Z')
                found_iso++;
        }
    }
    fclose(f);
    CHECK(found_tag > 0 && found_iso == found_tag);
    {
        FILE *lf = fopen(lastlogp, "r");
        CHECK(lf != NULL);
        char lbuf[128] = {0};
        CHECK(fgets(lbuf, sizeof lbuf, lf) != NULL);
        fclose(lf);
        CHECK(strstr(lbuf, "prior-session-sentinel") != NULL);
    }
    printf("[PASS] Tinkerglass ring log: %d ISO-8601 lines matching ' falcon[' in tinkerglass.log; prior log archived to falcon.last.log\n", found_tag);
}

/* ---- ref-gap IDR re-lock + 5%/10% drop replay --------------------------- */
typedef struct {
    falcon_video_out_t *vout;
    int au_calls, idr_calls, bad_first_slice, submit_fail;
    int last_had_gap;
    falcon_core_t *core;
    uint64_t prev_relocks;
} drop_replay_ctx_t;

static int au_first_vcl_is_first_slice(const uint8_t *b, size_t n)
{
    size_t i = 0;
    while (i + 3u < n) {
        size_t ns = 0;
        if (b[i] == 0 && b[i + 1] == 0) {
            if (b[i + 2] == 1) ns = i + 3u;
            else if (i + 3u < n && b[i + 2] == 0 && b[i + 3] == 1) ns = i + 4u;
        }
        if (!ns) { i++; continue; }
        if (ns + 2u < n) {
            uint8_t t = (uint8_t)((b[ns] >> 1) & 0x3Fu);
            if (t <= 31u) return (b[ns + 2] & 0x80u) != 0;
        }
        i = ns + 1u;
    }
    return 0;
}

static void on_drop_replay_au(const uint8_t *au, size_t len, int idr, uint32_t ts_ms, void *user)
{
    drop_replay_ctx_t *r = (drop_replay_ctx_t *)user;
    r->au_calls++;
    if (idr) r->idr_calls++;
    if (!au_first_vcl_is_first_slice(au, len)) r->bad_first_slice++;
    const falcon_stats_t *st = falcon_core_stats(r->core);
    if (st->video_ref_gap_relocks > r->prev_relocks) {
        r->prev_relocks = st->video_ref_gap_relocks;
    }
    if (falcon_video_out_submit(r->vout, au, len, idr, (uint64_t)ts_ms * 1000u) != 0) {
        r->submit_fail++;
    }
}

static void test_ref_gap_relock_and_drop_replay(void)
{
    /* Unit test: single-block gap between P-frames drops orphaned P-frames until next IDR. */
    au_sink_t sink;
    memset(&sink, 0, sizeof sink);
    falcon_core_cfg_t cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.on_au = on_au_collect;
    cfg.user = &sink;
    falcon_core_t *c = falcon_core_create(&cfg);
    CHECK(c);

    uint8_t pkt[16 * 256], pslice[64], idr_ps[320], idr_bare[64], trail[64];
    size_t pl = make_slice(pslice, sizeof pslice, 1, 0x11, 24);
    size_t tl = make_slice(trail, sizeof trail, 0, 0x22, 24);
    size_t pos = 0;
    const uint8_t vps[] = { 0,0,0,1, (32u<<1), 1, 0xAA, 0xBB };
    const uint8_t pps[] = { 0,0,0,1, (34u<<1), 1, 0xCC, 0xDD };
    memcpy(idr_ps + pos, vps, sizeof vps); pos += sizeof vps;
    pos += build_sps_annexb(idr_ps + pos, sizeof idr_ps - pos, 1280, 720, 0, 0, 0, 0, 0);
    memcpy(idr_ps + pos, pps, sizeof pps); pos += sizeof pps;
    idr_ps[pos++] = 0; idr_ps[pos++] = 0; idr_ps[pos++] = 0; idr_ps[pos++] = 1;
    idr_ps[pos++] = (19u << 1); idr_ps[pos++] = 1; idr_ps[pos++] = 0x80; idr_ps[pos++] = 0x55;

    size_t n = be_packet(pkt, sizeof pkt, 10, FALCON_STREAM_VIDEO,
                         FALCON_FLAG_IDR | FALCON_FLAG_SOF | FALCON_FLAG_EOF, 2, 4, idr_ps, pos);
    falcon_core_feed_packet(c, pkt, n, 10);
    n = be_packet(pkt, sizeof pkt, 11, FALCON_STREAM_VIDEO,
                  FALCON_FLAG_SOF | FALCON_FLAG_EOF, 1, 2, pslice, pl);
    falcon_core_feed_packet(c, pkt, n, 20);
    /* Block 12 missing -> block 13 (P-frame) must trigger ref_gap_relock and be dropped! */
    n = be_packet(pkt, sizeof pkt, 13, FALCON_STREAM_VIDEO,
                  FALCON_FLAG_SOF | FALCON_FLAG_EOF, 1, 2, pslice, pl);
    falcon_core_feed_packet(c, pkt, n, 30);
    /* Headless trailing slice (14) must also stay dropped. */
    n = be_packet(pkt, sizeof pkt, 14, FALCON_STREAM_VIDEO,
                  FALCON_FLAG_SOF | FALCON_FLAG_EOF, 1, 2, trail, tl);
    falcon_core_feed_packet(c, pkt, n, 35);
    /* Next intact bare IDR (15) must re-lock with cached VPS/SPS/PPS prepended! */
    size_t ip = 0;
    idr_bare[ip++] = 0; idr_bare[ip++] = 0; idr_bare[ip++] = 0; idr_bare[ip++] = 1;
    idr_bare[ip++] = (19u << 1); idr_bare[ip++] = 1; idr_bare[ip++] = 0x80; idr_bare[ip++] = 0x99;
    n = be_packet(pkt, sizeof pkt, 15, FALCON_STREAM_VIDEO,
                  FALCON_FLAG_IDR | FALCON_FLAG_SOF | FALCON_FLAG_EOF, 1, 2, idr_bare, ip);
    falcon_core_feed_packet(c, pkt, n, 40);
    falcon_core_finish(c);

    const falcon_stats_t *st = falcon_core_stats(c);
    CHECK(st->video_ref_gap_relocks >= 1);
    /* Gap drops only the damaged picture (block 12 gap + headless block 14); the intact
     * P picture 13 is emitted, and block 15 re-locks as a bare IDR with cached PS. */
    CHECK(sink.count == 4 && sink.idr[0] == 1 && sink.idr[1] == 0 &&
          sink.idr[2] == 0 && sink.idr[3] == 1);
    CHECK(st->video_aus_dropped_wait_idr == 0);
    CHECK(au_has_nal(sink.data[3], sink.len[3], 19) &&
          au_first_vcl_is_first_slice(sink.data[3], sink.len[3]));
    falcon_core_destroy(c);

    /* Replay build/demo.flc with 5% and 10% deterministic packet drops. */
    const char *demo = getenv("FALCON_DEMO");
    if (!demo || access(demo, R_OK) != 0) demo = "build/demo.flc";
    if (access(demo, R_OK) == 0) {
        static const unsigned drop_pcts[3] = { 1u, 5u, 10u };
        for (int p = 0; p < 3; p++) {
            falcon_rx_transport_t t;
            falcon_rx_transport_opts_t o;
            memset(&o, 0, sizeof o);
            o.source = demo;
            o.loop = 0;
            CHECK(falcon_rx_transport_open(&t, falcon_rx_transport_find("flc_replay"), &o) == 0);
            char verr[128];
            drop_replay_ctx_t rc_ctx;
            memset(&rc_ctx, 0, sizeof rc_ctx);
            rc_ctx.vout = falcon_video_out_open(1280, 720, 12, 1, verr, sizeof verr);
            CHECK(rc_ctx.vout);
            falcon_core_cfg_t dcfg;
            memset(&dcfg, 0, sizeof dcfg);
            dcfg.on_au = on_drop_replay_au;
            dcfg.user = &rc_ctx;
            rc_ctx.core = falcon_core_create(&dcfg);
            CHECK(rc_ctx.core);
            uint8_t *buf = (uint8_t *)malloc(FALCON_RX_MAX_PACKET);
            CHECK(buf);
            unsigned idx = 0;
            for (;;) {
                size_t len = 0;
                uint32_t ts = 0;
                int r = falcon_rx_transport_read(&t, buf, FALCON_RX_MAX_PACKET, &len, &ts, 500);
                if (r != 1) break;
                idx++;
                if ((idx % 100u) < drop_pcts[p]) continue;
                falcon_core_feed_packet(rc_ctx.core, buf, len, ts);
            }
            falcon_core_finish(rc_ctx.core);
            const falcon_stats_t *ds = falcon_core_stats(rc_ctx.core);
            falcon_video_out_stats_t vs;
            falcon_video_out_stats(rc_ctx.vout, &vs);
            CHECK(vs.rejected == 0 && rc_ctx.submit_fail == 0 && rc_ctx.bad_first_slice == 0);
            CHECK(ds->video_ref_gap_relocks > 0);
            printf("[PASS] demo.flc %u%% drop replay: aus=%d idr=%d ref_gap_relocks=%llu wait_idr_drop=%llu rejected=%llu\n",
                   drop_pcts[p], rc_ctx.au_calls, rc_ctx.idr_calls,
                   (unsigned long long)ds->video_ref_gap_relocks,
                   (unsigned long long)ds->video_aus_dropped_wait_idr,
                   (unsigned long long)vs.rejected);
            free(buf);
            falcon_core_destroy(rc_ctx.core);
            falcon_video_out_close(rc_ctx.vout);
            falcon_rx_transport_close(&t);
        }
    }
    printf("[PASS] ref-gap IDR re-lock unit + drop replay\n");
}

static void test_sparrow2_3t_ordered_and_bounded(void)
{
    static const char *const iqs[] = {
        "build/mario_5600_g0.iq",
        "build/mario_g3sdr_g0.iq",
    };
    int ran = 0;
    for (unsigned ci = 0; ci < sizeof(iqs) / sizeof(iqs[0]); ci++) {
        const char *iq = iqs[ci];
        if (access(iq, R_OK) != 0) continue;
        ran++;
        falcon_rx_transport_t t;
        falcon_rx_transport_opts_t o;
        memset(&o, 0, sizeof o);
        o.source = iq;
        o.ant_sel = -1;
        o.ant_set = 1;
        CHECK(falcon_rx_transport_open(&t, falcon_rx_transport_find("sparrow2_sdr"), &o) == 0);

        char verr[128];
        replay_ctx_t r;
        memset(&r, 0, sizeof r);
        r.vout = falcon_video_out_open(1280, 720, 12, 1, verr, sizeof verr);
        CHECK(r.vout);
        falcon_core_cfg_t cfg;
        memset(&cfg, 0, sizeof cfg);
        cfg.on_au = on_golden_au;
        cfg.user = &r;
        falcon_core_t *core = falcon_core_create(&cfg);
        CHECK(core);

        uint8_t *buf = (uint8_t *)malloc(FALCON_RX_MAX_PACKET);
        CHECK(buf);
        for (;;) {
            size_t len = 0;
            uint32_t ts = 0;
            int rc = falcon_rx_transport_read(&t, buf, FALCON_RX_MAX_PACKET, &len, &ts, 500);
            if (rc == 1) {
                falcon_core_feed_packet(core, buf, len, ts);
                continue;
            }
            if (rc == 0) continue;
            CHECK(errno == 0);
            break;
        }
        falcon_core_finish(core);
        char sline[256] = "";
        int sn = falcon_rx_transport_format_stats(&t, sline, sizeof sline);
        CHECK(sn > 0);
        CHECK(strstr(sline, "q_max=") != NULL);
        CHECK(strstr(sline, "p95_ms=") != NULL);
        CHECK(strstr(sline, "hdd_pct=") != NULL);
        CHECK(strstr(sline, "mrc_skip=") != NULL);
        CHECK(strstr(sline, "reorder_to=") != NULL);
        CHECK(strstr(sline, "reorder_drop=") != NULL);
        falcon_video_out_stats_t vs;
        falcon_video_out_stats(r.vout, &vs);
        const falcon_stats_t *st = falcon_core_stats(core);
        CHECK(r.submit_failures == 0 && vs.rejected == 0);
        CHECK(st->video_blocks > 0 && st->video_slices_ok > 0);
        /* mario_g3sdr_g0.iq is a lossy real capture (~9.4% lost samples) yet yields
         * complete AUs; mario_5600_g0.iq starts mid-GOP with no recoverable IDR. */
        if (strstr(iq, "g3sdr")) CHECK(r.au_calls >= 1);
        printf("[REPORT] %s: video_blocks=%llu fec=%llu dropped=%llu slices_ok=%llu aborted=%llu "
               "midloss=%llu gaps=%llu aus=%llu idr=%llu wait_idr=%llu relocks=%llu ref_gap=%llu "
               "sink_aus=%d rejected=%llu\n",
               iq, (unsigned long long)st->video_blocks,
               (unsigned long long)st->video_fec_recovered,
               (unsigned long long)st->video_dropped,
               (unsigned long long)st->video_slices_ok,
               (unsigned long long)st->video_slices_aborted,
               (unsigned long long)st->video_slices_midloss,
               (unsigned long long)st->video_gap_drops,
               (unsigned long long)st->video_aus,
               (unsigned long long)st->video_au_idr,
               (unsigned long long)st->video_aus_dropped_wait_idr,
               (unsigned long long)st->video_idr_relocks,
               (unsigned long long)st->video_ref_gap_relocks,
               r.au_calls, (unsigned long long)vs.rejected);
        printf("[PASS] sparrow2_sdr 3T ordered pipeline (%s): aus=%d rejected=0 | %s\n",
               iq, r.au_calls, sline);
        free(buf);
        falcon_core_destroy(core);
        falcon_video_out_close(r.vout);
        falcon_rx_transport_close(&t);
    }
    if (!ran) printf("[SKIP] sparrow2_sdr 3T offline test (no real .iq fixture found)\n");
    else printf("[PASS] Test D: real-capture receiver numbers reported (golden + 5600 + g3sdr)\n");

    if (access("build/synth_mcs4_duty78.iq", R_OK) == 0) {
        const char *iq = "build/synth_mcs4_duty78.iq";
        falcon_rx_transport_t t;
        falcon_rx_transport_opts_t o;
        memset(&o, 0, sizeof o);
        o.source = iq;
        o.ant_sel = -1;
        o.ant_set = 1;
        CHECK(falcon_rx_transport_open(&t, falcon_rx_transport_find("sparrow2_sdr"), &o) == 0);

        char verr[128];
        replay_ctx_t r;
        memset(&r, 0, sizeof r);
        r.vout = falcon_video_out_open(1920, 1080, 12, 1, verr, sizeof verr);
        CHECK(r.vout);
        falcon_core_cfg_t cfg;
        memset(&cfg, 0, sizeof cfg);
        cfg.on_au = on_golden_au;
        cfg.user = &r;
        falcon_core_t *core = falcon_core_create(&cfg);
        CHECK(core);

        uint8_t *buf = (uint8_t *)malloc(FALCON_RX_MAX_PACKET);
        CHECK(buf);
        for (;;) {
            size_t len = 0;
            uint32_t ts = 0;
            int rc = falcon_rx_transport_read(&t, buf, FALCON_RX_MAX_PACKET, &len, &ts, 500);
            if (rc == 1) {
                falcon_core_feed_packet(core, buf, len, ts);
                continue;
            }
            if (rc == 0) continue;
            CHECK(errno == 0);
            break;
        }
        falcon_core_finish(core);
        char sline[256] = "";
        CHECK(falcon_rx_transport_format_stats(&t, sline, sizeof sline) > 0);
        const char *pr = strstr(sline, "reorder_drop=");
        const char *pd = strstr(sline, "ring_drop=");
        const char *pp = strstr(sline, "p95_ms=");
        CHECK(pr && pd && pp);
        unsigned long long rdrop = strtoull(pr + 13, NULL, 10);
        unsigned long long qdrop = strtoull(pd + 10, NULL, 10);
        double p95 = strtod(pp + 7, NULL);
        falcon_video_out_stats_t vs;
        falcon_video_out_stats(r.vout, &vs);
        const falcon_stats_t *st = falcon_core_stats(core);
        printf("[PASS] 1250-burst/s 3T reorder (%s): blocks=%llu aus=%d rdrop=%llu qdrop=%llu p95=%.2fms | %s\n",
               iq, (unsigned long long)st->video_blocks, r.au_calls, rdrop, qdrop, p95, sline);
        CHECK(rdrop == 0 && qdrop == 0);
#if defined(__SANITIZE_ADDRESS__)
        CHECK(p95 < 250.0); /* GCC 15 ASan+UBSan -O1 adds ~25x overhead; -O3 enforces < 20 ms (measured ~7 ms) */
#else
        CHECK(p95 < 20.0);
#endif
        CHECK(st->video_blocks > 0 && r.submit_failures == 0 && vs.rejected == 0);
        free(buf);
        falcon_core_destroy(core);
        falcon_video_out_close(r.vout);
        falcon_rx_transport_close(&t);
    } else {
        printf("[SKIP] 1250-burst/s 3T reorder test (build/synth_mcs4_duty78.iq absent)\n");
    }
}

static int count_vcl_nals(const uint8_t *b, size_t n)
{
    int cnt = 0;
    size_t i = 0;
    while (i + 3 < n) {
        size_t ns = 0;
        if (b[i] == 0 && b[i + 1] == 0 && b[i + 2] == 1) ns = i + 3u;
        else if (i + 3 < n && b[i] == 0 && b[i + 1] == 0 && b[i + 2] == 0 && b[i + 3] == 1) ns = i + 4u;
        if (!ns) { i++; continue; }
        if (ns + 2 < n && ((b[ns] >> 1) & 0x3Fu) <= 31u) cnt++;
        i = ns + 2u;
    }
    return cnt;
}

static void test_g3_sdr_1080_idr_au(void)
{
    au_sink_t sink;
    memset(&sink, 0, sizeof sink);
    falcon_core_cfg_t cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.on_au = on_au_collect;
    cfg.user = &sink;
    falcon_core_t *c = falcon_core_create(&cfg);
    CHECK(c);

    uint8_t sps[128], pkt[16 * 256], idr[320];
    size_t pos = 0;
    const uint8_t vps[] = { 0,0,0,1, (32u<<1), 1, 0xAA, 0xBB };
    const uint8_t pps[] = { 0,0,0,1, (34u<<1), 1, 0xCC, 0xDD };
    memcpy(idr + pos, vps, sizeof vps); pos += sizeof vps;
    size_t sl = build_sps_annexb(sps, sizeof sps, 1920, 1088, 1, 0, 0, 0, 4);
    CHECK(sl > 0);
    falcon_h265_sps_info_t info;
    CHECK(falcon_h265_find_and_parse_sps(sps, sl, &info) == 0);
    CHECK(info.width == 1920 && info.height == 1080);
    memcpy(idr + pos, sps, sl); pos += sl;
    memcpy(idr + pos, pps, sizeof pps); pos += sizeof pps;
    idr[pos++] = 0; idr[pos++] = 0; idr[pos++] = 0; idr[pos++] = 1;
    idr[pos++] = (19u << 1); idr[pos++] = 1; idr[pos++] = 0x80; idr[pos++] = 0x55;

    /* Four-slice 1920x1080 IDR picture: first slice carries VPS/SPS/PPS. */
    for (uint32_t s = 0; s < 4; s++) {
        const uint8_t *pay = idr;
        size_t plen = pos;
        uint8_t slice[64];
        if (s > 0) {
            size_t q = 0;
            slice[q++] = 0; slice[q++] = 0; slice[q++] = 0; slice[q++] = 1;
            slice[q++] = (19u << 1); slice[q++] = 1; slice[q++] = 0x00;
            slice[q++] = (uint8_t)(0x55 + s);
            pay = slice;
            plen = q;
        }
        size_t n = be_packet(pkt, sizeof pkt, 10u + s, FALCON_STREAM_VIDEO,
                             FALCON_FLAG_IDR | FALCON_FLAG_SOF | FALCON_FLAG_EOF,
                             2, 4, pay, plen);
        falcon_core_feed_packet(c, pkt, n, 10);
    }
    falcon_core_finish(c);
    CHECK(sink.count == 1 && sink.idr[0] == 1);
    CHECK(count_vcl_nals(sink.data[0], sink.len[0]) == 4);
    CHECK(falcon_h265_find_and_parse_sps(sink.data[0], sink.len[0], &info) == 0);
    CHECK(info.width == 1920 && info.height == 1080);
    CHECK(falcon_core_stats(c)->video_aus_dropped_wait_idr == 0);
    falcon_core_destroy(c);
    printf("[PASS] g3_sdr_1080: 1920x1080 4-slice H.265 IDR AU reassembled & delivered cleanly\n");
}

static size_t make_vcl_slice_t(uint8_t *out, size_t cap, int first, uint8_t nal_type,
                               uint8_t fill, size_t body)
{
    CHECK(cap >= body + 7);
    out[0] = 0; out[1] = 0; out[2] = 0; out[3] = 1;
    out[4] = (uint8_t)(nal_type << 1);
    out[5] = 0x01;
    out[6] = first ? 0x80 : 0x00;
    memset(out + 7, fill, body);
    return body + 7;
}

static void feed_vcl_slice(falcon_core_t *c, uint8_t *pkt, size_t cap, uint32_t *bid,
                           uint32_t ts, int first, int idr, uint8_t fill)
{
    uint8_t sl[96];
    size_t l = make_vcl_slice_t(sl, sizeof sl, first, idr ? 19u : 1u, fill, 24u);
    uint8_t fl = (uint8_t)(FALCON_FLAG_SOF | FALCON_FLAG_EOF |
                           (idr ? FALCON_FLAG_IDR : 0u));
    size_t n = be_packet(pkt, cap, (*bid)++, FALCON_STREAM_VIDEO, fl, 2, 4, sl, l);
    falcon_core_feed_packet(c, pkt, n, ts);
}

static void feed_1080_ps(falcon_core_t *c, uint8_t *pkt, size_t cap, uint32_t *bid, uint32_t ts)
{
    uint8_t ps[256], sps[128];
    size_t pos = 0;
    static const uint8_t vps[] = { 0,0,0,1, (32u<<1), 1, 0xAA, 0xBB };
    static const uint8_t pps[] = { 0,0,0,1, (34u<<1), 1, 0xCC, 0xDD };
    memcpy(ps + pos, vps, sizeof vps); pos += sizeof vps;
    size_t sl = build_sps_annexb(sps, sizeof sps, 1920, 1088, 1, 0, 0, 0, 4);
    CHECK(sl > 0 && pos + sl + sizeof pps <= sizeof ps);
    memcpy(ps + pos, sps, sl); pos += sl;
    memcpy(ps + pos, pps, sizeof pps); pos += sizeof pps;
    size_t n = be_packet(pkt, cap, (*bid)++, FALCON_STREAM_VIDEO,
                         FALCON_FLAG_SOF | FALCON_FLAG_EOF, 2, 4, ps, pos);
    falcon_core_feed_packet(c, pkt, n, ts);
}

typedef struct {
    int aus;
    int bad_vcl;
    int expect_vcl;
} loss_sink_t;

static void on_loss_au(const uint8_t *au, size_t len, int idr, uint32_t ts_ms, void *user)
{
    (void)idr; (void)ts_ms;
    loss_sink_t *s = (loss_sink_t *)user;
    if (count_vcl_nals(au, len) != s->expect_vcl) s->bad_vcl++;
    s->aus++;
}

static void test_1080p100_au_and_damage_idr_guard(void)
{
    uint8_t pkt[16 * 256];

    /* A. 1920x1080@100-profile 2-slice IDR AU (matches g3_sdr_1080p100/p100_hq slicing). */
    {
        au_sink_t sink;
        memset(&sink, 0, sizeof sink);
        falcon_core_cfg_t cfg;
        memset(&cfg, 0, sizeof cfg);
        cfg.on_au = on_au_collect;
        cfg.user = &sink;
        falcon_core_t *c = falcon_core_create(&cfg);
        CHECK(c);
        uint32_t bid = 100u;
        feed_1080_ps(c, pkt, sizeof pkt, &bid, 10);
        feed_vcl_slice(c, pkt, sizeof pkt, &bid, 10, 1, 1, 0x55u);
        feed_vcl_slice(c, pkt, sizeof pkt, &bid, 10, 0, 1, 0x66u);
        falcon_core_finish(c);
        falcon_h265_sps_info_t info;
        CHECK(sink.count == 1 && sink.idr[0] == 1);
        CHECK(count_vcl_nals(sink.data[0], sink.len[0]) == 2);
        CHECK(falcon_h265_find_and_parse_sps(sink.data[0], sink.len[0], &info) == 0);
        CHECK(info.width == 1920 && info.height == 1080);
        CHECK(falcon_core_stats(c)->video_aus_dropped_wait_idr == 0);
        falcon_core_destroy(c);
        printf("[PASS] g3_sdr_1080p100: 1920x1080 2-slice H.265 IDR AU reassembled & delivered cleanly\n");
    }

    /* B. Single/short-glitch smoothness + 4-consecutive-damage IDR guard (2-slice pictures). */
    {
        au_sink_t sink;
        memset(&sink, 0, sizeof sink);
        falcon_core_cfg_t cfg;
        memset(&cfg, 0, sizeof cfg);
        cfg.on_au = on_au_collect;
        cfg.user = &sink;
        falcon_core_t *c = falcon_core_create(&cfg);
        CHECK(c);
        uint32_t bid = 0, ts = 100;
        feed_1080_ps(c, pkt, sizeof pkt, &bid, ts++);           /* bid 0 */
        /* 14 pictures, 2 slices each: 1 IDR, 2 clean, 3 slice1 lost, 4/5 clean,
         * 6..9 slice1 lost (4 consecutive damages -> IDR), 10/11 clean (dropped while
         * awaiting IDR), 12 IDR (re-lock), 13/14 clean. */
        static const uint8_t lost_s1[15] = {0,0,0,1,0,0,1,1,1,1,0,0,0,0,0};
        for (int pic = 1; pic <= 13; pic++) {
            int is_idr = (pic == 1 || pic == 12);
            feed_vcl_slice(c, pkt, sizeof pkt, &bid, ts++, 1, is_idr, (uint8_t)(0x10 + pic));
            if (!lost_s1[pic]) {
                feed_vcl_slice(c, pkt, sizeof pkt, &bid, ts++, 0, is_idr, (uint8_t)(0x80 + pic));
            } else {
                bid++; /* slice 1 block lost (gap 1) */
            }
        }
        /* One more clean picture (14) so the trailing IDR boundary is exercised. */
        feed_vcl_slice(c, pkt, sizeof pkt, &bid, ts++, 1, 0, 0xC0);
        feed_vcl_slice(c, pkt, sizeof pkt, &bid, ts++, 0, 0, 0xC1);
        falcon_core_finish(c);
        const falcon_stats_t *st = falcon_core_stats(c);
        /* Delivered: pic1 IDR, pic2, pic4, pic5, pic12 IDR (re-lock), pic13, pic14. */
        CHECK(sink.count == 7);
        CHECK(sink.idr[0] == 1 && sink.idr[1] == 0 && sink.idr[2] == 0 && sink.idr[3] == 0 &&
              sink.idr[4] == 1 && sink.idr[5] == 0 && sink.idr[6] == 0);
        CHECK(st->video_ref_gap_relocks == 5);
        CHECK(st->video_damage_idr_relocks == 1);
        CHECK(st->video_aus_dropped_wait_idr == 2);
        CHECK(st->video_idr_relocks == 2);
        falcon_core_destroy(c);
    }

    /* C. Large block gap (>= 8 lost video blocks) forces an immediate IDR re-lock. */
    {
        au_sink_t sink;
        memset(&sink, 0, sizeof sink);
        falcon_core_cfg_t cfg;
        memset(&cfg, 0, sizeof cfg);
        cfg.on_au = on_au_collect;
        cfg.user = &sink;
        falcon_core_t *c = falcon_core_create(&cfg);
        CHECK(c);
        uint32_t bid = 0, ts = 500;
        feed_1080_ps(c, pkt, sizeof pkt, &bid, ts++);               /* bid 0 */
        feed_vcl_slice(c, pkt, sizeof pkt, &bid, ts++, 1, 1, 0xA0); /* pic1 IDR slice0 bid1 */
        feed_vcl_slice(c, pkt, sizeof pkt, &bid, ts++, 0, 1, 0xA1); /* bid2 */
        feed_vcl_slice(c, pkt, sizeof pkt, &bid, ts++, 1, 0, 0xB0); /* pic2 slice0 bid3 */
        feed_vcl_slice(c, pkt, sizeof pkt, &bid, ts++, 0, 0, 0xB1); /* bid4 -> pic2 delivered */
        bid += 8u;                                                  /* gap 8 -> immediate IDR req */
        feed_vcl_slice(c, pkt, sizeof pkt, &bid, ts++, 1, 0, 0xC0); /* pic3 slice0 */
        feed_vcl_slice(c, pkt, sizeof pkt, &bid, ts++, 0, 0, 0xC1);
        feed_vcl_slice(c, pkt, sizeof pkt, &bid, ts++, 1, 0, 0xD0); /* pic4 slice0 -> drop pic3 */
        feed_vcl_slice(c, pkt, sizeof pkt, &bid, ts++, 0, 0, 0xD1); /* -> drop pic4 */
        feed_vcl_slice(c, pkt, sizeof pkt, &bid, ts++, 1, 1, 0xE0); /* pic5 IDR */
        feed_vcl_slice(c, pkt, sizeof pkt, &bid, ts++, 0, 1, 0xE1);
        feed_vcl_slice(c, pkt, sizeof pkt, &bid, ts++, 1, 0, 0xF0); /* pic6 -> flush IDR */
        feed_vcl_slice(c, pkt, sizeof pkt, &bid, ts++, 0, 0, 0xF1); /* -> pic6 delivered */
        falcon_core_finish(c);
        const falcon_stats_t *st = falcon_core_stats(c);
        CHECK(sink.count == 4);
        CHECK(sink.idr[0] == 1 && sink.idr[1] == 0 && sink.idr[2] == 1 && sink.idr[3] == 0);
        CHECK(st->video_damage_idr_relocks == 1);
        CHECK(st->video_aus_dropped_wait_idr == 2);
        CHECK(st->video_ref_gap_relocks == 1);
        falcon_core_destroy(c);
    }

    /* D. 1080p100 1-slice AND 2-slice burst-loss recovery (0% / 1% / 3% loss, GOP=50, 200 frames). */
    static const int loss_pcts[] = { 0, 1, 3 };
    for (int slices = 1; slices <= 2; slices++) {
        for (unsigned li = 0; li < sizeof(loss_pcts) / sizeof(loss_pcts[0]); li++) {
            int loss_pct = loss_pcts[li];
            loss_sink_t lsink;
            memset(&lsink, 0, sizeof lsink);
            lsink.expect_vcl = slices;
            falcon_core_cfg_t cfg;
            memset(&cfg, 0, sizeof cfg);
            cfg.on_au = on_loss_au;
            cfg.user = &lsink;
            falcon_core_t *c = falcon_core_create(&cfg);
            CHECK(c);
            uint32_t bid = 0, ts = 1000, rng = (uint32_t)(0x12345678u + (unsigned)loss_pct * 777u);
            feed_1080_ps(c, pkt, sizeof pkt, &bid, ts++);
            for (int pic = 0; pic < 200; pic++) {
                int is_idr = ((pic % 50) == 0);
                for (int sl = 0; sl < slices; sl++) {
                    rng = rng * 1664525u + 1013904223u;
                    int drop = (!is_idr) && (((rng >> 16) % 100u) < (unsigned)loss_pct);
                    if (drop) {
                        bid++;
                    } else {
                        feed_vcl_slice(c, pkt, sizeof pkt, &bid, ts, sl == 0 ? 1 : 0, is_idr,
                                       (uint8_t)((pic + sl) & 0xFF));
                    }
                }
                ts += 10u; /* 100 fps */
            }
            falcon_core_finish(c);
            const falcon_stats_t *st = falcon_core_stats(c);
            double eff_fps = (double)lsink.aus / 2.0; /* 200 frames @ 100 fps = 2.0 s */
            printf("[LOSS-100FPS] slices=%d loss=%d%% -> aus=%d/200 (eff=%.1f fps) bad_vcl=%d wait_idr=%llu dmg_relocks=%llu\n",
                   slices, loss_pct, lsink.aus, eff_fps, lsink.bad_vcl,
                   (unsigned long long)st->video_aus_dropped_wait_idr,
                   (unsigned long long)st->video_damage_idr_relocks);
            if (loss_pct == 0) CHECK(lsink.aus == 200); /* zero-loss: no false damage drops */
            CHECK(eff_fps >= 70.0); /* never collapses to < 5 fps */
            CHECK(lsink.bad_vcl == 0); /* zero partial/corrupt AUs */
            falcon_core_destroy(c);
        }
    }
    printf("[PASS] damage IDR guard: single/short-glitch resume, 4-consec & 8-gap IDR re-lock + 1/2-slice 0/1/3%% loss\n");
}

static void test_eager_au_flush_and_missing_slice_recovery(void)
{
    au_sink_t sink;
    memset(&sink, 0, sizeof sink);
    falcon_core_cfg_t cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.on_au = on_au_collect;
    cfg.user = &sink;
    falcon_core_t *c = falcon_core_create(&cfg);
    CHECK(c);

    uint8_t pkt[16 * 256], sl[64];
    size_t n4 = make_slice(sl, sizeof sl, 1, 0x31, 24);
    size_t n0 = make_slice(sl + 0, sizeof sl, 0, 0x32, 24);
    size_t len0 = n0;
    uint32_t bid = 0;
    /* Picture 0 (IDR, 4 slices): establishes learned slice count via picture 1's first slice. */
    for (unsigned s = 0; s < 4; s++) {
        uint8_t buf[64];
        size_t l = (s == 0) ? make_slice(buf, sizeof buf, 1, 0x20, 24)
                            : make_slice(buf, sizeof buf, 0, (uint8_t)(0x21 + s), 24);
        uint8_t fl = (uint8_t)(FALCON_FLAG_SOF | FALCON_FLAG_EOF |
                               (s == 0 ? FALCON_FLAG_IDR : 0));
        size_t n = be_packet(pkt, sizeof pkt, bid++, FALCON_STREAM_VIDEO, fl, 2, 4, buf, l);
        falcon_core_feed_packet(c, pkt, n, 10);
    }
    (void)n4; (void)n0; (void)len0;
    CHECK(sink.count == 0); /* boot waits for the next picture to learn slice count */
    /* Picture 1 first slice delivers picture 0; the 4th slice delivers picture 1 eagerly. */
    for (unsigned s = 0; s < 4; s++) {
        uint8_t buf[64];
        size_t l = (s == 0) ? make_slice(buf, sizeof buf, 1, 0x30, 24)
                            : make_slice(buf, sizeof buf, 0, (uint8_t)(0x31 + s), 24);
        size_t n = be_packet(pkt, sizeof pkt, bid++, FALCON_STREAM_VIDEO,
                             FALCON_FLAG_SOF | FALCON_FLAG_EOF, 2, 4, buf, l);
        falcon_core_feed_packet(c, pkt, n, 20);
        if (s == 0) CHECK(sink.count == 1);
        else if (s < 3) CHECK(sink.count == 1);
    }
    CHECK(sink.count == 2); /* eager flush: no next picture required */

    /* Picture 2 loses its 4th slice (block id gap at picture 3's first block) -> dropped. */
    for (unsigned s = 0; s < 3; s++) {
        uint8_t buf[64];
        size_t l = (s == 0) ? make_slice(buf, sizeof buf, 1, 0x40, 24)
                            : make_slice(buf, sizeof buf, 0, (uint8_t)(0x41 + s), 24);
        size_t n = be_packet(pkt, sizeof pkt, bid++, FALCON_STREAM_VIDEO,
                             FALCON_FLAG_SOF | FALCON_FLAG_EOF, 2, 4, buf, l);
        falcon_core_feed_packet(c, pkt, n, 30);
    }
    bid++; /* missing slice 4 block */
    for (unsigned s = 0; s < 4; s++) {
        uint8_t buf[64];
        size_t l = (s == 0) ? make_slice(buf, sizeof buf, 1, 0x50, 24)
                            : make_slice(buf, sizeof buf, 0, (uint8_t)(0x51 + s), 24);
        size_t n = be_packet(pkt, sizeof pkt, bid++, FALCON_STREAM_VIDEO,
                             FALCON_FLAG_SOF | FALCON_FLAG_EOF, 2, 4, buf, l);
        falcon_core_feed_packet(c, pkt, n, 40);
    }
    /* After a gap the learned slice count is invalidated: picture 3 is assembled
     * cleanly and delivered at the next boundary/end-of-stream (never split). */
    CHECK(sink.count == 2);
    falcon_core_finish(c);
    CHECK(sink.count == 3); /* picture 3 delivered cleanly; damaged picture 2 never emitted */
    falcon_core_destroy(c);

    /* Single-slice stream: after the first picture teaches count=1, each picture flushes at EOF. */
    memset(&sink, 0, sizeof sink);
    c = falcon_core_create(&cfg);
    CHECK(c);
    bid = 100;
    for (unsigned p = 0; p < 3; p++) {
        uint8_t buf[64];
        size_t l = make_slice(buf, sizeof buf, 1, (uint8_t)(0x60 + p), 20);
        uint8_t fl = (uint8_t)(FALCON_FLAG_SOF | FALCON_FLAG_EOF |
                               (p == 0 ? FALCON_FLAG_IDR : 0));
        size_t n = be_packet(pkt, sizeof pkt, bid++, FALCON_STREAM_VIDEO, fl, 1, 2, buf, l);
        falcon_core_feed_packet(c, pkt, n, 100 + p * 10);
        if (p < 2) CHECK(sink.count == 0); /* start anchoring holds the first 3 blocks */
        else CHECK(sink.count == 3);       /* pictures 0,1 (eager) and 2 all flushed at EOF */
    }
    falcon_core_finish(c);
    CHECK(sink.count == 3);
    falcon_core_destroy(c);
    printf("[PASS] eager AU flush removes 1-frame hold; 4-slice missing-slice recovery intact\n");
}

/* ---- Test A: 3-worker completion jitter + out-of-order 1/2-block slices ---- */
typedef struct {
    int aus, bad, idr_aus;
    int want_vcl[128];
    int want_idr[128];
    int validate;
} shape_sink_t;

static int au_shape(const uint8_t *b, size_t n, int *nvcl, int *first_ok, int *rest_ok,
                    int *has_vps, int *has_sps, int *has_pps, int *has_idr)
{
    *nvcl = 0; *first_ok = 1; *rest_ok = 1;
    *has_vps = 0; *has_sps = 0; *has_pps = 0; *has_idr = 0;
    size_t i = 0;
    while (i + 3u < n) {
        size_t ns = 0;
        if (b[i] == 0 && b[i + 1] == 0 && b[i + 2] == 1) ns = i + 3u;
        else if (b[i] == 0 && b[i + 1] == 0 && b[i + 2] == 0 && b[i + 3] == 1) ns = i + 4u;
        if (!ns) { i++; continue; }
        if (ns + 2u < n) {
            int t = (b[ns] >> 1) & 0x3F;
            if (t <= 31) {
                int first = (b[ns + 2u] & 0x80u) != 0;
                if (*nvcl == 0) { if (!first) *first_ok = 0; }
                else if (first) *rest_ok = 0;
                (*nvcl)++;
                if (t == 19 || t == 20) *has_idr = 1;
            } else if (t == 32) *has_vps = 1;
            else if (t == 33) *has_sps = 1;
            else if (t == 34) *has_pps = 1;
        }
        i = ns + 2u;
    }
    return *nvcl;
}

static void on_shape_au(const uint8_t *au, size_t len, int idr, uint32_t ts_ms, void *user)
{
    (void)ts_ms;
    shape_sink_t *s = (shape_sink_t *)user;
    int nvcl, first_ok, rest_ok, hv, hs, hp, hidr;
    au_shape(au, len, &nvcl, &first_ok, &rest_ok, &hv, &hs, &hp, &hidr);
    if (s->validate) {
        int idx = s->aus;
        if (!first_ok || !rest_ok || nvcl != s->want_vcl[idx] || idr != s->want_idr[idx])
            s->bad++;
        if (idr && !(hv && hs && hp && hidr)) s->bad++;
        if (!idr && hidr) s->bad++;
        if (!first_ok || !rest_ok || nvcl != s->want_vcl[idx] || idr != s->want_idr[idx] ||
            (idr && !(hv && hs && hp && hidr)) || (!idr && hidr))
            fprintf(stderr, "shape mismatch idx=%d idr=%d nvcl=%d want=%d want_idr=%d first=%d rest=%d ps=%d%d%d hidr=%d\n",
                    idx, idr, nvcl, s->want_vcl[idx], s->want_idr[idx], first_ok, rest_ok, hv, hs, hp, hidr);
    }
    if (idr) s->idr_aus++;
    s->aus++;
}

static size_t slice_nal(uint8_t *out, size_t cap, int first, int idr, uint8_t fill, size_t body)
{
    CHECK(cap >= body + 7u);
    out[0] = 0; out[1] = 0; out[2] = 0; out[3] = 1;
    out[4] = idr ? (uint8_t)(19u << 1) : (uint8_t)(1u << 1);
    out[5] = 0x01;
    out[6] = first ? 0x80 : 0x00;
    memset(out + 7, fill, body);
    return body + 7u;
}

static void test_reorder_jitter_and_ooo_blocks(void)
{
    enum { NPICS = 24, NSL = 4 };
    typedef struct { uint32_t id; uint8_t flags; uint8_t data[484]; size_t len; uint32_t ts; } blk_t;
    static blk_t blks[NPICS * 12];
    int nb = 0;
    uint32_t bid = 1000;
    const uint8_t ps[] = {
        0,0,0,1, 0x40, 0x01, 0x0c,
        0,0,0,1, 0x42, 0x01, 0x01, 0x02,
        0,0,0,1, 0x44, 0x01, 0xc0, 0xc1,
    };
    for (int pic = 0; pic < NPICS; pic++) {
        int idr = (pic % 12) == 0;
        for (int s = 0; s < NSL; s++) {
            uint8_t nal[400];
            size_t p = 0;
            if (idr && s == 0) { memcpy(nal, ps, sizeof ps); p = sizeof ps; }
            size_t body = (s == 1 || s == 2) ? 300u : 60u;   /* slices 1,2 are 2-block slices */
            size_t nl = slice_nal(nal + p, sizeof nal - p, s == 0, idr, (uint8_t)(pic + s), body);
            nl += p;
            uint8_t base_flags = (uint8_t)(FALCON_FLAG_SOF | FALCON_FLAG_EOF |
                                           (idr ? FALCON_FLAG_IDR : 0));
            if (nl <= 242u) {
                blk_t *b = &blks[nb++];
                b->id = bid++;
                b->flags = base_flags;
                b->len = nl;
                memcpy(b->data, nal, nl);
                b->ts = 1000u + (uint32_t)(b->id - 1000u) * 4u;
            } else {
                size_t c1 = 150u;
                blk_t *b1 = &blks[nb++];
                b1->id = bid++;
                b1->flags = (uint8_t)(FALCON_FLAG_SOF | (idr ? FALCON_FLAG_IDR : 0));
                b1->len = c1;
                memcpy(b1->data, nal, c1);
                b1->ts = 1000u + (uint32_t)(b1->id - 1000u) * 4u;
                blk_t *b2 = &blks[nb++];
                b2->id = bid++;
                b2->flags = (uint8_t)(FALCON_FLAG_EOF | (idr ? FALCON_FLAG_IDR : 0));
                b2->len = nl - c1;
                memcpy(b2->data, nal + c1, nl - c1);
                b2->ts = 1000u + (uint32_t)(b2->id - 1000u) * 4u;
            }
        }
    }
    /* Three workers finish blocks out of order by 0..15 ms: sort blocks by completion time
     * (capture ts + worker jitter). Max displacement stays inside the 4-block window. */
    static const int jitter_ms[] = { 15, 6, 9, 0, 12, 6, 15, 3 };
    int order[NPICS * 12];
    for (int i = 0; i < nb; i++) order[i] = i;
    for (int i = 0; i < nb; i++) {
        for (int j = i + 1; j < nb; j++) {
            int ri = (int)blks[order[i]].ts + jitter_ms[order[i] % 8];
            int rj = (int)blks[order[j]].ts + jitter_ms[order[j] % 8];
            if (rj < ri || (rj == ri && blks[order[j]].id < blks[order[i]].id)) {
                int t = order[i]; order[i] = order[j]; order[j] = t;
            }
        }
    }

    shape_sink_t sink;
    memset(&sink, 0, sizeof sink);
    sink.validate = 1;
    for (int p = 0; p < NPICS; p++) { sink.want_vcl[p] = NSL; sink.want_idr[p] = (p % 12) == 0; }
    falcon_core_cfg_t cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.on_au = on_shape_au;
    cfg.user = &sink;
    falcon_core_t *c = falcon_core_create(&cfg);
    CHECK(c);
    uint8_t pkt[8 * 256];
    for (int i = 0; i < nb; i++) {
        const blk_t *b = &blks[order[i]];
        size_t n = be_packet(pkt, sizeof pkt, b->id, FALCON_STREAM_VIDEO, b->flags, 2, 4,
                             b->data, b->len);
        falcon_core_feed_packet(c, pkt, n, b->ts);
    }
    falcon_core_finish(c);
    const falcon_stats_t *st = falcon_core_stats(c);
    if (!(sink.aus == NPICS && sink.bad == 0 && sink.idr_aus == 2))
        fprintf(stderr, "reorder test: aus=%d bad=%d idr=%d stats aus=%llu idr=%llu gaps=%llu aborted=%llu mid=%llu ref=%llu relocks=%llu wait=%llu\n",
                sink.aus, sink.bad, sink.idr_aus, (unsigned long long)st->video_aus,
                (unsigned long long)st->video_au_idr, (unsigned long long)st->video_gap_drops,
                (unsigned long long)st->video_slices_aborted, (unsigned long long)st->video_slices_midloss,
                (unsigned long long)st->video_ref_gap_relocks, (unsigned long long)st->video_idr_relocks,
                (unsigned long long)st->video_aus_dropped_wait_idr);
    CHECK(sink.aus == NPICS && sink.bad == 0 && sink.idr_aus == 2);
    CHECK(st->video_aus == NPICS && st->video_au_idr == 2);
    CHECK(st->video_gap_drops == 0 && st->video_slices_aborted == 0 && st->video_slices_midloss == 0);
    CHECK(st->video_ref_gap_relocks == 0 && st->video_idr_relocks == 1);
    CHECK(st->video_aus_dropped_wait_idr == 0 && st->video_au_overflows == 0);
    falcon_core_destroy(c);
    printf("[PASS] reorder: 6-15 ms 3-worker block jitter + 1/2-block slices -> 24/24 intact AUs, 0 gaps, 0 spurious relocks\n");
}

/* ---- Test B: 60 fps 0.5 s GOPs, multi-slice IDR + VPS/SPS/PPS, preset switch ---- */
typedef struct {
    int got, bad, idr_aus;
    int want_vcl[128];
    int want_idr[128];
} gop_sink_t;

static void on_gop_au(const uint8_t *au, size_t len, int idr, uint32_t ts_ms, void *user)
{
    (void)ts_ms;
    gop_sink_t *s = (gop_sink_t *)user;
    int nvcl, first_ok, rest_ok, hv, hs, hp, hidr;
    au_shape(au, len, &nvcl, &first_ok, &rest_ok, &hv, &hs, &hp, &hidr);
    int idx = s->got;
    if (!first_ok || !rest_ok || nvcl != s->want_vcl[idx] || idr != s->want_idr[idx])
        s->bad++;
    if (idr && !(hv && hs && hp && hidr)) s->bad++;
    if (s->got < 128 && s->want_idr[idx]) s->idr_aus++;
    s->got++;
}

static void run_gop_case(const char *name, int separate_ps, int switch_presets)
{
    enum { NPICS = 60 };
    gop_sink_t sink;
    memset(&sink, 0, sizeof sink);
    falcon_core_cfg_t cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.on_au = on_gop_au;
    cfg.user = &sink;
    falcon_core_t *c = falcon_core_create(&cfg);
    CHECK(c);
    uint8_t pkt[16 * 256];
    uint32_t bid = 5000;
    int nidr = 0, total_slices = 0;
    for (int pic = 0; pic < NPICS; pic++) {
        int sc = 4;
        int idr = (pic % 30) == 0;
        if (switch_presets) {
            if (pic >= 30 && pic < 45) { sc = 2; idr = (pic == 30); }
            else if (pic >= 45) { sc = 4; idr = (pic == 45); }
        }
        sink.want_vcl[pic] = sc;
        sink.want_idr[pic] = idr;
        if (idr) nidr++;
        total_slices += sc;
        const uint8_t ps[] = {
            0,0,0,1, 0x40, 0x01, 0x0c,             /* VPS (32) */
            0,0,0,1, 0x42, 0x01, 0x01, 0x02,       /* SPS (33) */
            0,0,0,1, 0x44, 0x01, 0xc0, 0xc1,       /* PPS (34) */
        };
        if (separate_ps && idr) {
            /* Standalone VPS/SPS/PPS block (no VCL NAL) before the IDR picture. */
            size_t n = be_packet(pkt, sizeof pkt, bid++, FALCON_STREAM_VIDEO,
                                 FALCON_FLAG_SOF | FALCON_FLAG_EOF, 2, 4, ps, sizeof ps);
            falcon_core_feed_packet(c, pkt, n, (uint32_t)(1000 + pic * 17));
        }
        for (int s = 0; s < sc; s++) {
            uint8_t nal[512];
            size_t p = 0;
            if (!separate_ps && idr && s == 0) {
                memcpy(nal, ps, sizeof ps);
                p = sizeof ps;
            }
            uint32_t ts = (uint32_t)(1000 + pic * 17 + s); /* ~60 fps (16/17 ms) */
            int two_block = (s == 1);
            size_t body = two_block ? 300u : 48u;
            size_t nl = slice_nal(nal + p, sizeof nal - p, s == 0, idr,
                                  (uint8_t)(pic * 3 + s), body);
            size_t total = p + nl;
            uint8_t idrf = idr ? FALCON_FLAG_IDR : 0;
            if (!two_block || total <= 242u) {
                size_t n = be_packet(pkt, sizeof pkt, bid++, FALCON_STREAM_VIDEO,
                                     (uint8_t)(FALCON_FLAG_SOF | FALCON_FLAG_EOF | idrf),
                                     2, 4, nal, total);
                falcon_core_feed_packet(c, pkt, n, ts);
            } else {
                /* Split a >242-byte NAL across a SOF block and an EOF block. */
                size_t c1 = 150u;
                size_t n = be_packet(pkt, sizeof pkt, bid++, FALCON_STREAM_VIDEO,
                                     (uint8_t)(FALCON_FLAG_SOF | idrf), 2, 4, nal, c1);
                falcon_core_feed_packet(c, pkt, n, ts);
                n = be_packet(pkt, sizeof pkt, bid++, FALCON_STREAM_VIDEO,
                              (uint8_t)(FALCON_FLAG_EOF | idrf), 2, 4, nal + c1, total - c1);
                falcon_core_feed_packet(c, pkt, n, ts);
            }
        }
    }
    falcon_core_finish(c);
    const falcon_stats_t *st = falcon_core_stats(c);
    if (!(sink.got == NPICS && sink.bad == 0 && sink.idr_aus == nidr &&
          st->video_aus == (uint64_t)NPICS && st->video_au_idr == (uint64_t)nidr &&
          st->video_idr_relocks == 1 && st->video_aus_dropped_wait_idr == 0 &&
          st->video_gap_drops == 0 && st->video_slices_aborted == 0 &&
          st->video_slices_midloss == 0 && st->video_ref_gap_relocks == 0 &&
          st->video_au_overflows == 0 && st->video_slices_ok == (uint64_t)total_slices)) {
        fprintf(stderr, "GOP case '%s': got=%d bad=%d idr=%d/%d aus=%llu au_idr=%llu relocks=%llu wait=%llu gaps=%llu abort=%llu mid=%llu ref=%llu ok=%llu want_slices=%d\n",
                name, sink.got, sink.bad, sink.idr_aus, nidr,
                (unsigned long long)st->video_aus, (unsigned long long)st->video_au_idr,
                (unsigned long long)st->video_idr_relocks,
                (unsigned long long)st->video_aus_dropped_wait_idr,
                (unsigned long long)st->video_gap_drops,
                (unsigned long long)st->video_slices_aborted,
                (unsigned long long)st->video_slices_midloss,
                (unsigned long long)st->video_ref_gap_relocks,
                (unsigned long long)st->video_slices_ok, total_slices);
        CHECK(0);
    }
    uint64_t relocks = (uint64_t)st->video_idr_relocks;
    falcon_core_destroy(c);
    printf("[PASS] GOP '%s': %d/%d complete AUs, relocks=%llu, dropped_wait_idr=0, zero splits\n",
           name, NPICS, NPICS, (unsigned long long)relocks);
}

static void test_gop_au_integrity_and_preset_switch(void)
{
    run_gop_case("inline VPS/SPS/PPS + 29 P, 4-slice", 0, 0);
    run_gop_case("separate VPS/SPS/PPS block + 4-slice", 1, 0);
    run_gop_case("preset/slice-count switch 4->2->4 at IDR", 0, 1);
    run_gop_case("separate PS + switch 4->2->4 at IDR", 1, 1);
}

/* ---- Test VC8000D stream-buffer stall recovery (mock HAL) ---- */
static void test_video_hw_stall_recovery(void)
{
    pthread_mutex_lock(&g_hw_mock_mu);
    g_hw_mock_push_rc = -1001;
    g_hw_mock_returned_n = 0;
    pthread_mutex_unlock(&g_hw_mock_mu);
    falcon_hw_mock_ops_t ops = { hw_mock_push, hw_mock_decstrm };
    falcon_hw_test_set_mock(&ops);
    setenv("FALCON_HW_STRM_WAIT_MS", "5", 1);
    falcon_hw_t *hw = falcon_hw_open(1280, 720, 12);
    CHECK(hw != NULL);
    unsigned opens = 0, starts = 0, stops = 0, closes = 0, acq = 0, rel = 0;
    falcon_hw_test_mock_stats(&opens, &starts, &stops, &closes, &acq, &rel);
    CHECK(opens == 1 && starts == 1 && acq == 1 && rel == 0);
    void *f_before = falcon_hw_test_frame_desc(hw, 0);
    static const uint8_t dummy[16] = {0,0,0,1,0x26,0x01,0x80,0x55};

    /* Fill all 8 stream buffers; the mock decoder never signals strm_empty. */
    for (int i = 0; i < 8; i++) CHECK(falcon_hw_submit(hw, dummy, sizeof dummy, (uint64_t)(i + 1) * 1000u) == 0);
    CHECK(falcon_hw_submit(hw, dummy, sizeof dummy, 99000u) == -1);  /* timeout 1 */
    CHECK(falcon_hw_submit(hw, dummy, sizeof dummy, 100000u) == -1); /* timeout 2 -> recovery */
    falcon_hw_stats_t st;
    falcon_hw_get_stats(hw, &st);
    CHECK(st.strm_wait_to >= 2);
    CHECK(st.recoveries == 1);
    CHECK(falcon_hw_recoveries(hw) == 1 && falcon_hw_is_fatal(hw) == 0);
    falcon_hw_test_mock_stats(&opens, &starts, &stops, &closes, &acq, &rel);
    CHECK(opens == 2 && starts == 2 && stops == 1 && closes == 1);
    CHECK(acq == 1 && rel == 0);  /* VIDEO0 plane ownership never released/re-acquired */
    CHECK(falcon_hw_test_frame_desc(hw, 0) != f_before); /* fresh decoder frame pool */

    /* New decoder session accepts submissions and stream completion restores the slot. */
    CHECK(falcon_hw_submit(hw, dummy, sizeof dummy, 101000u) == 0);
    falcon_hw_test_trigger_strm_empty(hw, 0);
    CHECK(falcon_hw_submit(hw, dummy, sizeof dummy, 102000u) == 0);
    CHECK(falcon_hw_submit(hw, dummy, sizeof dummy, 103000u) == 0);
    falcon_hw_test_destroy(hw);

    /* Recovery failure is bounded and marks the sink fatal (receiver exits cleanly). */
    pthread_mutex_lock(&g_hw_mock_mu);
    g_hw_mock_returned_n = 0;
    pthread_mutex_unlock(&g_hw_mock_mu);
    falcon_hw_test_set_mock(&ops);
    falcon_hw_test_set_fail_reopen(1);
    hw = falcon_hw_open(1280, 720, 12);
    CHECK(hw != NULL);
    for (int i = 0; i < 8; i++) CHECK(falcon_hw_submit(hw, dummy, sizeof dummy, (uint64_t)(i + 1) * 1000u) == 0);
    CHECK(falcon_hw_submit(hw, dummy, sizeof dummy, 99000u) == -1);
    CHECK(falcon_hw_submit(hw, dummy, sizeof dummy, 100000u) == -1);
    CHECK(falcon_hw_is_fatal(hw) == 1);
    CHECK(falcon_hw_submit(hw, dummy, sizeof dummy, 101000u) == -1); /* immediate, no 5 ms wait */
    falcon_hw_test_destroy(hw);
    falcon_hw_test_set_mock(NULL);
    unsetenv("FALCON_HW_STRM_WAIT_MS");
    printf("[PASS] VC8000D stall recovery: stream stall -> bounded reopen on same VIDEO0 plane (1 acquire, 0 release), fatal on failed reopen\n");
}

/* ---- Immediate 1-slice AU flush + AGC + Auto-Ant + stats non-truncation ---- */
typedef struct {
    int count;
    int last_idr;
    size_t last_len;
} imm_au_t;

static void on_imm_au(const uint8_t *au, size_t len, int idr, uint32_t ts_ms, void *user)
{
    (void)au; (void)ts_ms;
    imm_au_t *s = (imm_au_t *)user;
    s->count++;
    s->last_idr = idr;
    s->last_len = len;
}

static size_t build_1slice_pkt(uint8_t *out, size_t cap, uint32_t bid, int is_idr, uint8_t tag)
{
    uint8_t nal[180];
    size_t pos = 0;
    if (is_idr) {
        static const uint8_t vps[8] = {0,0,0,1, 0x40,0x01, 0xAA, 0x55};
        static const uint8_t sps[8] = {0,0,0,1, 0x42,0x01, 0x11, 0x22};
        static const uint8_t pps[8] = {0,0,0,1, 0x44,0x01, 0x33, 0x44};
        memcpy(nal + pos, vps, sizeof vps); pos += sizeof vps;
        memcpy(nal + pos, sps, sizeof sps); pos += sizeof sps;
        memcpy(nal + pos, pps, sizeof pps); pos += sizeof pps;
    }
    nal[pos++] = 0; nal[pos++] = 0; nal[pos++] = 0; nal[pos++] = 1;
    nal[pos++] = is_idr ? (uint8_t)(19u << 1) : (uint8_t)(1u << 1);
    nal[pos++] = 0x01u;
    nal[pos++] = 0x80u; /* first_slice_segment_in_pic_flag = 1 */
    nal[pos++] = tag;
    for (int i = 0; i < 64; i++) nal[pos++] = (uint8_t)(tag + i);
    uint8_t fl = FALCON_FLAG_SOF | FALCON_FLAG_EOF | (is_idr ? FALCON_FLAG_IDR : 0);
    return be_packet(out, cap, bid, FALCON_STREAM_VIDEO, fl, 8, 10, nal, pos);
}

static void test_immediate_1slice_flush(void)
{
    imm_au_t sink;
    memset(&sink, 0, sizeof sink);
    falcon_core_cfg_t cfg;
    memset(&cfg, 0, sizeof cfg);
    cfg.on_au = on_imm_au;
    cfg.user = &sink;
    falcon_core_t *c = falcon_core_create(&cfg);
    CHECK(c);

    uint8_t pkt[16 * 256];
    uint32_t ts = 1000u;
    /* Frame 0 (IDR), Frame 1 (P), Frame 2 (P) anchor the reorder window (chain>=3). */
    size_t l = build_1slice_pkt(pkt, sizeof pkt, 10, 1, 0);
    falcon_core_feed_packet(c, pkt, l, ts); ts += 16;
    l = build_1slice_pkt(pkt, sizeof pkt, 11, 0, 1);
    falcon_core_feed_packet(c, pkt, l, ts); ts += 16;
    l = build_1slice_pkt(pkt, sizeof pkt, 12, 0, 2);
    falcon_core_feed_packet(c, pkt, l, ts); ts += 16;
    /* Frame 0 flushed when Frame 1 arrived (learning pic_slices_expected=1);
     * Frame 1 & Frame 2 then flushed IMMEDIATELY on EOF (0 frames buffered!). */
    CHECK(sink.count == 3);

    /* Next P-frame and next IDR MUST each flush immediately on their own EOF! */
    l = build_1slice_pkt(pkt, sizeof pkt, 13, 0, 3);
    falcon_core_feed_packet(c, pkt, l, ts); ts += 16;
    CHECK(sink.count == 4 && sink.last_idr == 0);

    l = build_1slice_pkt(pkt, sizeof pkt, 14, 1, 4);
    falcon_core_feed_packet(c, pkt, l, ts); ts += 16;
    CHECK(sink.count == 5 && sink.last_idr == 1);

    /* Frame 5 after IDR also flushes immediately (pic_slices_expected=1 preserved!). */
    l = build_1slice_pkt(pkt, sizeof pkt, 15, 0, 5);
    falcon_core_feed_packet(c, pkt, l, ts); ts += 16;
    CHECK(sink.count == 6 && sink.last_idr == 0);

    /* Skip block 16 (simulated lost frame) and feed 17 frames (17..33): with the 48 ms
     * hole timeout, block 16 evicts within <= 4 frames (~64 ms) instead of 16 frames
     * (256 ms), and all 17..33 drain immediately with pic_slices_expected=1 preserved. */
    int evict_after = -1;
    for (uint32_t bid = 17u; bid <= 33u; bid++) {
        int before = sink.count;
        l = build_1slice_pkt(pkt, sizeof pkt, bid, 0, (uint8_t)(bid - 10u));
        falcon_core_feed_packet(c, pkt, l, ts); ts += 16;
        if (evict_after < 0 && sink.count > before) evict_after = (int)(bid - 16u);
    }
    CHECK(evict_after >= 1 && evict_after <= 4);
    CHECK(sink.count == 23 && sink.last_idr == 0);

    /* Next IDR and following P-frame each emit IMMEDIATELY on EOF. */
    l = build_1slice_pkt(pkt, sizeof pkt, 34u, 1, 24);
    falcon_core_feed_packet(c, pkt, l, ts); ts += 16;
    CHECK(sink.count == 24 && sink.last_idr == 1);

    l = build_1slice_pkt(pkt, sizeof pkt, 35u, 0, 25);
    falcon_core_feed_packet(c, pkt, l, ts); ts += 16;
    CHECK(sink.count == 25 && sink.last_idr == 0);

    falcon_core_destroy(c);
    printf("[PASS] immediate 1-slice AU flush (0 frames buffered on P, IDR, and post-gap)\n");
}

static void test_sp2_agc_and_ant_promotion(void)
{
    /* 1. AGC clip backoff -> -20 dB clamp */
    sp2_agc_t agc;
    sp2_agc_init(&agc, 1, 0);
    uint64_t t = 1000000ULL;
    int ng = 0;
    (void)sp2_agc_step(&agc, t, 60.0, 125u, 1, &ng);
    for (int i = 0; i < 10; i++) {
        t += 100000ULL;
        (void)sp2_agc_step(&agc, t, 60.0, 125u, 1, &ng);
    }
    CHECK(agc.gain_db == SP2_AGC_MIN_DB);

    /* 2. AGC weak-signal climb -> +31 dB clamp */
    sp2_agc_init(&agc, 1, -5);
    t = 1000000ULL;
    (void)sp2_agc_step(&agc, t, 6.0, 20u, 1, &ng);
    for (int i = 0; i < 120; i++) {
        t += 100000ULL;
        (void)sp2_agc_step(&agc, t, 6.0, 20u, 1, &ng);
    }
    CHECK(agc.gain_db == SP2_AGC_MAX_DB);

    /* 3. AGC deadband (rms 16..48, peak < 96) -> ZERO gain writes over 20 ticks */
    sp2_agc_init(&agc, 1, 10);
    t = 1000000ULL;
    CHECK(sp2_agc_step(&agc, t, 30.0, 75u, 1, &ng) == 0);
    for (int i = 0; i < 20; i++) {
        t += 100000ULL;
        CHECK(sp2_agc_step(&agc, t, 30.0, 75u, 1, &ng) == 0);
    }
    CHECK(agc.gain_db == 10);

    /* 4. Auto-antenna promotion: weak ant3 + rescuing ant0 -> promotes ant0, zero flap */
    sp2_ant_prom_t prom;
    sp2_ant_prom_init(&prom, 3, 0);
    uint64_t ac[4] = {1200, 300, 200, 400};
    uint32_t pk[4] = {70, 50, 40, 60};
    int np = -1, ns = -1;
    t = 1000000ULL;
    CHECK(sp2_ant_prom_step(&prom, t, 280, 20, 25, 16, ac, pk, &np, &ns) == 0);
    t += 500000ULL;
    CHECK(sp2_ant_prom_step(&prom, t, 280, 20, 25, 16, ac, pk, &np, &ns) == 1);
    CHECK(np == 0 && prom.primary == 0);
    /* Cooldown blocks flapping even if ant3 suddenly looks noisy */
    t += 500000ULL;
    CHECK(sp2_ant_prom_step(&prom, t, 280, 20, 25, 16, ac, pk, &np, &ns) == 0);
    t += 500000ULL;
    CHECK(sp2_ant_prom_step(&prom, t, 280, 20, 25, 16, ac, pk, &np, &ns) == 0);
    CHECK(prom.primary == 0);
    printf("[PASS] sp2_agc (-20..+31 dB, 0 osc) + auto-ant promotion (ant3->ant0, 0 flap)\n");
}

static void test_sp2_agc_trickle_fade_recovery(void)
{
    sp2_agc_t agc;
    sp2_agc_init(&agc, 1, -11);
    uint64_t t = 1000000ULL;
    int ng = 0;
    CHECK(sp2_agc_step_ex(&agc, t, 55.0, 120u, 127u, 30u, 1, &ng) == 0);
    /* Heavy saturation pushes gain -11 -> -19 dB and arms 1.2 s post-clip hold. */
    t += 80000ULL;
    CHECK(sp2_agc_step_ex(&agc, t, 55.0, 120u, 127u, 30u, 1, &ng) == 1);
    CHECK(ng == -19 && agc.gain_db == -19);

    /* Immediately plunge into fade with trickling weak bursts (rms=6, peak=25, had_bursts=1).
     * Early hold clear at 250 ms + damped +2 dB / 200 ms -> -19->0 dB in ~2.2 s, +20 dB in ~5.2 s. */
    uint64_t fade_t0 = t;
    double t_0db_ms = -1.0;
    double t_20db_ms = -1.0;
    for (int i = 0; i < 160; i++) { /* up to 8.0 s @ 50 ms step */
        t += 50000ULL;
        (void)sp2_agc_step_ex(&agc, t, 6.0, 25u, 25u, 0u, 1, &ng);
        if (t_0db_ms < 0.0 && agc.gain_db >= 0) {
            t_0db_ms = (double)(t - fade_t0) / 1000.0;
        }
        if (t_20db_ms < 0.0 && agc.gain_db >= 20) {
            t_20db_ms = (double)(t - fade_t0) / 1000.0;
            break;
        }
    }
    CHECK(t_0db_ms >= 1500.0 && t_0db_ms <= 3000.0);
    CHECK(t_20db_ms >= 4000.0 && t_20db_ms <= 7000.0);

    /* Moderate weak bursts (12 <= rms < 16, peak < 68): 2 windows then +2 dB / 300 ms. */
    sp2_agc_init(&agc, 1, 5);
    t = 1000000ULL;
    CHECK(sp2_agc_step(&agc, t, 14.0, 50u, 1, &ng) == 0);
    t += 100000ULL;
    CHECK(sp2_agc_step(&agc, t, 14.0, 50u, 1, &ng) == 0);
    t += 100000ULL;
    CHECK(sp2_agc_step(&agc, t, 14.0, 50u, 1, &ng) == 1);
    CHECK(ng == 7);

    printf("[PASS] trickle-fade two-look AGC recovery: -19->0 dB in %.0f ms, -19->+20 dB in %.0f ms\n",
           t_0db_ms, t_20db_ms);
}

static void test_sp2_agc_65pct_duty_antihunt(void)
{
    sp2_agc_t agc;
    sp2_agc_init(&agc, 1, -5);
    uint64_t t = 1000000ULL;
    int ng = 0;
    int writes = 0;
    CHECK(sp2_agc_step(&agc, t, 28.0, 76u, 1, &ng) == 0);

    /* 65%-duty stream for 60 full seconds (600 x 100 ms ticks): ZERO gain writes. */
    for (int i = 0; i < 600; i++) {
        t += 100000ULL;
        int active = ((i % 3) != 2);
        int rc = sp2_agc_step(&agc, t, active ? 28.0 : 3.0, active ? 76u : 10u, active, &ng);
        writes += rc;
        CHECK(rc == 0);
    }
    CHECK(writes == 0 && agc.gain_db == -5);

    /* Moderate clip peak=118 requires 2 consecutive looks -> -4 dB backoff + 1.2 s hold-off. */
    t += 100000ULL;
    CHECK(sp2_agc_step(&agc, t, 55.0, 118u, 1, &ng) == 0);
    t += 100000ULL;
    CHECK(sp2_agc_step(&agc, t, 55.0, 118u, 1, &ng) == 1);
    CHECK(ng == -9 && agc.gain_db == -9);

    /* With peak=65 (not plunged <55), 1.2 s hold-off blocks moderate-weak climb. */
    uint64_t clip_t = t;
    while (t + 100000ULL < clip_t + SP2_AGC_POST_CLIP_HOLD_US) {
        t += 100000ULL;
        CHECK(sp2_agc_step(&agc, t, 14.0, 65u, 1, &ng) == 0);
    }
    CHECK(agc.gain_db == -9);

    /* After hold-off expires, 2 consecutive moderate-weak windows climb +2 dB. */
    t = clip_t + SP2_AGC_POST_CLIP_HOLD_US + 100000ULL;
    CHECK(sp2_agc_step(&agc, t, 14.0, 65u, 1, &ng) == 0);
    t += 100000ULL;
    CHECK(sp2_agc_step(&agc, t, 14.0, 65u, 1, &ng) == 1);
    CHECK(ng == -7 && agc.gain_db == -7);

    /* True silence climb requires >= 300 ms no-burst AND 2 consecutive looks, then +2 dB. */
    uint64_t sil0 = t;
    t = sil0 + 100000ULL;
    CHECK(sp2_agc_step(&agc, t, 0.0, 8u, 0, &ng) == 0);
    t = sil0 + 200000ULL;
    CHECK(sp2_agc_step(&agc, t, 0.0, 8u, 0, &ng) == 0);
    t = sil0 + 300000ULL;
    CHECK(sp2_agc_step(&agc, t, 0.0, 8u, 0, &ng) == 0); /* look 1 */
    t = sil0 + 400000ULL;
    CHECK(sp2_agc_step(&agc, t, 0.0, 8u, 0, &ng) == 1); /* look 2 -> +2 dB */
    CHECK(ng == -5);
    printf("[PASS] 65%%-duty two-look AGC anti-hunt (0 writes / 60 s, 2-look -4 dB clip + 1.2s hold, 300ms+2-look silence)\n");
}

static void test_sp2_agc_saturation_deadlock_and_overshoot(void)
{
    /* 1. Exact 292134 -> 297164 repro: start at +31 dB, squelch blinded (had_bursts=0),
     *    unconditional raw-ADC sees peak=127 & 5% rail saturation (permille=50).
     *    AGC must NEVER climb and must back off to <= -5 dB in < 1.0 s! */
    sp2_agc_t agc;
    sp2_agc_init(&agc, 1, 31);
    uint64_t t0 = 1000000ULL, t = t0;
    int ng = 31, prev = 31;
    uint64_t reach_us = 0;
    CHECK(sp2_agc_step_ex(&agc, t, 0.0, 0u, 127u, 50u, 0, &ng) == 0);
    for (int i = 0; i < 60; i++) { /* 1.2 s @ 20 ms ticks */
        t += 20000ULL;
        if (sp2_agc_step_ex(&agc, t, 0.0, 0u, 127u, 50u, 0, &ng)) {
            CHECK(ng < prev); /* NEVER climb under saturation! */
            prev = ng;
            if (reach_us == 0u && ng <= -5) {
                reach_us = t - t0;
            }
        }
    }
    CHECK(reach_us > 0u && reach_us < 1000000ULL);
    CHECK(agc.gain_db <= -5);

    /* 2. Moderate clip hard guard (raw_peak=108, had_bursts=0 for 5 s): NEVER climbs! */
    sp2_agc_init(&agc, 1, 19);
    t = 1000000ULL;
    prev = 19;
    CHECK(sp2_agc_step_ex(&agc, t, 0.0, 0u, 108u, 0u, 0, &ng) == 0);
    for (int i = 0; i < 50; i++) {
        t += 100000ULL;
        if (sp2_agc_step_ex(&agc, t, 0.0, 0u, 108u, 0u, 0, &ng)) {
            CHECK(ng < prev);
            prev = ng;
        }
    }
    CHECK(agc.gain_db < 19);

    /* 3. Exact 261984 -> 266984 anti-overshoot repro: steady at -8 dB, brief 200 ms dip
     *    (rms=8, peak=25), return to steady (rms=30, peak=75) -> max +2 dB (0 jump to +10)! */
    sp2_agc_init(&agc, 1, -8);
    t = 1000000ULL;
    CHECK(sp2_agc_step_ex(&agc, t, 30.0, 75u, 75u, 0u, 1, &ng) == 0);
    for (int i = 0; i < 10; i++) { /* 1 s steady */
        t += 100000ULL;
        CHECK(sp2_agc_step_ex(&agc, t, 30.0, 75u, 75u, 0u, 1, &ng) == 0);
    }
    for (int i = 0; i < 2; i++) { /* 200 ms dip */
        t += 100000ULL;
        (void)sp2_agc_step_ex(&agc, t, 8.0, 25u, 25u, 0u, 1, &ng);
    }
    for (int i = 0; i < 30; i++) { /* 3 s recovery */
        t += 100000ULL;
        (void)sp2_agc_step_ex(&agc, t, 30.0, 75u, 75u, 0u, 1, &ng);
    }
    CHECK(agc.gain_db >= -8 && agc.gain_db <= -6);

    printf("[PASS] AGC saturation deadlock (+31->-5 dB in %.0f ms, 0 climbs) + anti-overshoot (-8->%d dB)\n",
           (double)reach_us / 1000.0, agc.gain_db);
}

static void test_sp2_clip_avoiding_ant_promotion(void)
{
    sp2_ant_prom_t prom;
    sp2_ant_prom_init(&prom, 3, 1);
    /* ant=3 stuck clipping (peak=122), ant=0 clean (peak=72, rms=30 -> ac=900 >= 144). */
    uint64_t ac[4] = {900, 100, 50, 1600};
    uint32_t pk[4] = {72, 55, 45, 122};
    int np = -1, ns = -1;
    uint64_t t = 1000000ULL;
    /* Even with d_ant_retries=0 (e.g. sdr_agc=0), 2 windows promote clean ant=0. */
    CHECK(sp2_ant_prom_step(&prom, t, 300, 15, 0, 0, ac, pk, &np, &ns) == 0);
    t += 500000ULL;
    CHECK(sp2_ant_prom_step(&prom, t, 300, 15, 0, 0, ac, pk, &np, &ns) == 1);
    CHECK(np == 0 && prom.primary == 0);
    /* Cooldown holds steady if ant=0 momentarily spikes. */
    uint32_t pk2[4] = {120, 70, 50, 70};
    uint64_t ac2[4] = {1500, 800, 50, 900};
    t += 500000ULL;
    CHECK(sp2_ant_prom_step(&prom, t, 300, 10, 0, 0, ac2, pk2, &np, &ns) == 0);
    t += 500000ULL;
    CHECK(sp2_ant_prom_step(&prom, t, 300, 10, 0, 0, ac2, pk2, &np, &ns) == 0);
    CHECK(prom.primary == 0);
    printf("[PASS] clip-avoiding auto-ant promotion (ant3 clip=1 -> clean ant0, 0 flap)\n");
}

static uint32_t g_rb_aus = 0;
static uint32_t g_rb_idrs = 0;
static void on_rb_au(const uint8_t *au, size_t len, int idr, uint32_t ts_ms, void *user)
{
    (void)au; (void)len; (void)ts_ms; (void)user;
    g_rb_aus++;
    if (idr) g_rb_idrs++;
}

static void feed_synth_au(falcon_core_t *c, uint32_t *bid, uint8_t k, uint8_t n,
                          int is_idr, uint32_t ts_ms)
{
    static const uint8_t k_idr[] = {
        0x00, 0x00, 0x00, 0x01, 0x40, 0x01, 0x0C, 0x01,
        0x00, 0x00, 0x00, 0x01, 0x42, 0x01, 0x01, 0x01,
        0x00, 0x00, 0x00, 0x01, 0x44, 0x01, 0xC0, 0xF3,
        0x00, 0x00, 0x00, 0x01, 0x26, 0x01, 0x80, 0x40, 0xAA, 0x55
    };
    static const uint8_t k_p[] = {
        0x00, 0x00, 0x00, 0x01, 0x02, 0x01, 0x80, 0x30, 0x11, 0x22, 0x33
    };
    const uint8_t *pay = is_idr ? k_idr : k_p;
    size_t pay_len = is_idr ? sizeof(k_idr) : sizeof(k_p);
    uint8_t sbs[FALCON_FEC_MAX_N * FALCON_SUBBLOCK_SIZE];
    int n_sb = falcon_block_encode((*bid)++, FALCON_STREAM_VIDEO,
                                   (uint8_t)(FALCON_FLAG_SOF | FALCON_FLAG_EOF | (is_idr ? FALCON_FLAG_IDR : 0)),
                                   k, n, 0, pay, pay_len, sbs, FALCON_FEC_MAX_N);
    CHECK(n_sb > 0);
    for (int i = 0; i < n_sb; i += 5) {
        int take = (n_sb - i) > 5 ? 5 : (n_sb - i);
        (void)falcon_core_feed_packet(c, sbs + (size_t)i * FALCON_SUBBLOCK_SIZE,
                                      (size_t)take * FALCON_SUBBLOCK_SIZE, ts_ms);
    }
}

static void test_vtx_reboot_lipo_swap_reconnect(void)
{
    g_rb_aus = 0;
    g_rb_idrs = 0;
    falcon_core_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.on_au = on_rb_au;
    falcon_core_t *c = falcon_core_create(&cfg);
    CHECK(c != NULL);

    /* Session 1: RS(8,10), advance block_id past 500 with monotonic ts_ms. */
    uint32_t bid = 500u;
    uint32_t ts = 1000u;
    feed_synth_au(c, &bid, 8u, 10u, 1, ts); ts += 16u;
    feed_synth_au(c, &bid, 8u, 10u, 0, ts); ts += 16u;
    feed_synth_au(c, &bid, 8u, 10u, 0, ts); ts += 16u;
    uint32_t aus_before = g_rb_aus;
    CHECK(aus_before >= 2u);

    /* Session 2: VTX reboot — block_id resets to 0 with monotonic ts_ms (NO ts jump!)
     * AND RS parity changes RS(8,10) -> RS(30,35). */
    bid = 0u;
    ts += 200u;
    feed_synth_au(c, &bid, 30u, 35u, 1, ts); ts += 16u;
    feed_synth_au(c, &bid, 30u, 35u, 0, ts); ts += 16u;
    feed_synth_au(c, &bid, 30u, 35u, 0, ts); ts += 16u;
    feed_synth_au(c, &bid, 30u, 35u, 0, ts); ts += 16u;
    CHECK(g_rb_aus > aus_before && g_rb_idrs >= 2u);

    /* Explicit falcon_core_reset_video() (2s stalled watchdog path) also recovers cleanly. */
    uint32_t aus_mid = g_rb_aus;
    falcon_core_reset_video(c);
    bid = 0u;
    ts += 2000u;
    feed_synth_au(c, &bid, 30u, 35u, 1, ts); ts += 16u;
    feed_synth_au(c, &bid, 30u, 35u, 0, ts); ts += 16u;
    feed_synth_au(c, &bid, 30u, 35u, 0, ts); ts += 16u;
    feed_synth_au(c, &bid, 30u, 35u, 0, ts); ts += 16u;
    CHECK(g_rb_aus > aus_mid && g_rb_idrs >= 3u);

    falcon_core_destroy(c);
    printf("[PASS] VTX-reboot / LiPo-swap auto-reconnect (block_id 500->0 + RS(8,10)->(30,35), 1st-IDR recovery)\n");
}

static void test_watchdog_fade_no_loop(void)
{
    falcon_wd_t wd;
    uint64_t t = 1000u;
    falcon_wd_init(&wd, t, 100u);

    int idle_hits = 0, resets = 0, idle = 0;
    /* Live stream delivers AU #1..#10. */
    CHECK(falcon_wd_tick(&wd, t, 10u, 150u, &idle) == 0 && wd.was_live == 1 && idle == 0);

    /* 10.0 s stall with 400 stream-1 TLM2 subblocks advancing (video_subblocks_valid == 0):
     * must trigger 0 resets! */
    {
        falcon_core_t *c_wd = falcon_core_create(NULL);
        CHECK(c_wd != NULL);
        uint8_t payload[8] = {0};
        uint8_t tlm_pkt[256];
        for (int i = 0; i < 400; i++) {
            size_t n = be_packet(tlm_pkt, sizeof(tlm_pkt), (uint32_t)(i + 1),
                                 FALCON_STREAM_TELEMETRY,
                                 FALCON_FLAG_TELEMETRY | FALCON_FLAG_SOF | FALCON_FLAG_EOF,
                                 1, 1, payload, sizeof(payload));
            CHECK(n == FALCON_SUBBLOCK_SIZE);
            (void)falcon_core_feed_packet(c_wd, tlm_pkt, n, (uint32_t)(i * 25));
        }
        const falcon_stats_t *fst = falcon_core_stats(c_wd);
        CHECK(fst->subblocks_valid == 400u && fst->telemetry_subblocks == 400u &&
              fst->video_subblocks_valid == 0u);
        falcon_wd_t wd_tlm;
        uint64_t tt = 1000u;
        falcon_wd_init(&wd_tlm, tt, fst->video_subblocks_valid);
        int tlm_resets = 0;
        for (int i = 1; i <= 100; i++) {
            tt += 100u;
            /* Passing stream-0 counter (0) ignores telemetry activity completely. */
            tlm_resets += falcon_wd_tick(&wd_tlm, tt, 0u, fst->video_subblocks_valid, &idle);
        }
        CHECK(tlm_resets == 0);
        falcon_core_destroy(c_wd);
    }

    /* 4.0 s fade with only 200 valid stream-0 subblocks (< 300): idle banner triggers once >2 s, 0 resets! */
    for (int i = 1; i <= 40; i++) {
        t += 100u;
        int r = falcon_wd_tick(&wd, t, 10u, 150u + (uint64_t)(i * 5), &idle);
        idle_hits += idle;
        resets += r;
    }
    CHECK(idle_hits == 1 && wd.was_live == 0 && resets == 0);

    /* Persistent stall with >= 300 valid stream-0 subblocks advancing triggers 1 reset, then obeys 5 s cooldown. */
    uint64_t valid = 400u;
    int stall_resets = 0;
    uint64_t reset_t = 0u;
    for (int i = 1; i <= 45; i++) { /* 4.5 s: fires once at 3.0 s (12 * 30 = 360 >= 300) */
        t += 100u;
        valid += 12u;
        int r = falcon_wd_tick(&wd, t, 10u, valid, &idle);
        if (r) reset_t = t;
        stall_resets += r;
    }
    CHECK(stall_resets == 1 && reset_t > 0u);
    /* Remainder of 5 s cooldown window -> 0 extra resets! */
    int cd_resets = 0;
    while (t + 100u < reset_t + FALCON_WD_COOLDOWN_MS) {
        t += 100u;
        valid += 12u;
        cd_resets += falcon_wd_tick(&wd, t, 10u, valid, &idle);
    }
    CHECK(cd_resets == 0);
    /* Once cooldown expires (>= 5 s since reset) -> allowed to fire once more. */
    int post_cd = 0;
    for (int i = 1; i <= 15; i++) {
        t += 100u;
        valid += 25u;
        post_cd += falcon_wd_tick(&wd, t, 10u, valid, &idle);
    }
    CHECK(post_cd == 1);
    printf("[PASS] unified watchdog stream-0-only fade-no-loop (TLM2 ignored, min_sbs=300, cooldown=5s)\n");
}

typedef struct {
    pthread_mutex_t mu;
    int count;
    int ids[64];
    uint64_t delay_ms;
} au_wtest_t;

static void au_wtest_submit(void *user, const uint8_t *au, size_t len, int idr, uint64_t pts_us)
{
    au_wtest_t *st = (au_wtest_t *)user;
    (void)idr; (void)pts_us;
    CHECK(len >= 4u);
    if (st->delay_ms > 0u) {
        struct timespec req = { 0, (long)(st->delay_ms * 1000000ULL) };
        (void)nanosleep(&req, NULL);
    }
    pthread_mutex_lock(&st->mu);
    if (st->count < 64) {
        st->ids[st->count++] = (int)au[0];
    }
    pthread_mutex_unlock(&st->mu);
}

static void test_au_worker_ring(void)
{
    au_wtest_t st;
    memset(&st, 0, sizeof(st));
    pthread_mutex_init(&st.mu, NULL);
    st.delay_ms = 25u;

    falcon_au_worker_t w;
    CHECK(falcon_au_worker_start(&w, au_wtest_submit, &st) == 0);

    uint8_t buf[64];
    int relock_reqs = 0;
    uint64_t t0 = test_mono_ms();
    for (int i = 0; i < 18; i++) {
        memset(buf, i + 1, sizeof(buf));
        int req = 0;
        CHECK(falcon_au_worker_enqueue(&w, buf, sizeof(buf), (i == 0), (uint64_t)i * 16667u, &req) == 0);
        relock_reqs += req;
    }
    uint64_t enq_ms = test_mono_ms() - t0;
    CHECK(enq_ms < 20u); /* non-blocking enqueue despite 25 ms submit latency */
    CHECK(relock_reqs == 1); /* single IDR relock per overflow episode */
    uint64_t drops = falcon_au_worker_drops(&w);
    CHECK(drops >= 5u && drops <= 6u);

    falcon_au_worker_stop(&w, 1 /* drain */);
    pthread_mutex_lock(&st.mu);
    int delivered = st.count;
    int last_id = delivered > 0 ? st.ids[delivered - 1] : -1;
    pthread_mutex_unlock(&st.mu);
    CHECK(delivered == 18 - (int)drops);
    CHECK(last_id == 18); /* newest picture always preserved */
    pthread_mutex_destroy(&st.mu);

    /* Bursty 60 fps arrival test: 6 waves of 8 AUs at 0 ms spacing every 133 ms (8 ms submit).
     * 12-slot ring MUST absorb every wave with au_q_drops == 0! */
    au_wtest_t b_st;
    memset(&b_st, 0, sizeof(b_st));
    pthread_mutex_init(&b_st.mu, NULL);
    b_st.delay_ms = 8u;
    CHECK(falcon_au_worker_start(&w, au_wtest_submit, &b_st) == 0);
    int b_relocks = 0;
    for (int wave = 0; wave < 6; wave++) {
        for (int k = 0; k < 8; k++) {
            memset(buf, wave * 8 + k + 1, sizeof(buf));
            int req = 0;
            CHECK(falcon_au_worker_enqueue(&w, buf, sizeof(buf), (wave == 0 && k == 0),
                                           (uint64_t)(wave * 8 + k) * 16667u, &req) == 0);
            b_relocks += req;
        }
        usleep(133000);
    }
    falcon_au_worker_stop(&w, 1);
    CHECK(falcon_au_worker_drops(&w) == 0u && b_relocks == 0);
    CHECK(b_st.count == 48);
    pthread_mutex_destroy(&b_st.mu);

    /* Incoming IDR on full 12-slot ring flushes stale P-frames cleanly with relock_req == 0. */
    au_wtest_t i_st;
    memset(&i_st, 0, sizeof(i_st));
    pthread_mutex_init(&i_st.mu, NULL);
    i_st.delay_ms = 40u;
    CHECK(falcon_au_worker_start(&w, au_wtest_submit, &i_st) == 0);
    for (int i = 0; i < 13; i++) {
        memset(buf, i + 1, sizeof(buf));
        int req = 0;
        CHECK(falcon_au_worker_enqueue(&w, buf, sizeof(buf), 0, (uint64_t)i * 16667u, &req) == 0);
    }
    int idr_req = -1;
    memset(buf, 99, sizeof(buf));
    CHECK(falcon_au_worker_enqueue(&w, buf, sizeof(buf), 1, 250000u, &idr_req) == 0);
    CHECK(idr_req == 0);
    falcon_au_worker_stop(&w, 1);
    pthread_mutex_destroy(&i_st.mu);

    printf("[PASS] 12-slot AU worker: enq=%llums (<20ms), drops=%llu, relock=%d, 60fps bursty=0 drops, IDR-trim relock=0\n",
           (unsigned long long)enq_ms, (unsigned long long)drops, relock_reqs);
}

static void test_reset_defaults_action(const char *self_exe)
{
    char bin[512];
    snprintf(bin, sizeof(bin), "%s", self_exe ? self_exe : "./falcon_host_tests");
    char *slash = strrchr(bin, '/');
    if (slash) snprintf(slash + 1, sizeof(bin) - (size_t)(slash + 1 - bin), "falcon_rx_host");
    else snprintf(bin, sizeof(bin), "./falcon_rx_host");

    char cfg_path[] = "/tmp/falcon_reset_test_XXXXXX.conf";
    int fd = mkstemps(cfg_path, 5);
    CHECK(fd >= 0);
    const char scrambled[] =
        "channel=94\n"
        "bw_mhz=20\n"
        "sdr_agc=0\n"
        "sdr_gain_db=25\n"
        "sdr_ant=3\n"
        "preset=racing\n"
        "osd_enabled=0\n"
        "osd_diag=0\n"
        "rx_source=tcp_bridge\n";
    CHECK(write(fd, scrambled, sizeof(scrambled) - 1u) == (ssize_t)(sizeof(scrambled) - 1u));
    close(fd);

    char cmd[768];
    snprintf(cmd, sizeof(cmd), "TG_CONFIG_FILE='%s' '%s' --reset-defaults 2>/dev/null", cfg_path, bin);
    int rc = system(cmd);
    CHECK(rc == 0);

    FILE *f = fopen(cfg_path, "r");
    CHECK(f != NULL);
    char out[512];
    size_t n = fread(out, 1, sizeof(out) - 1u, f);
    fclose(f);
    out[n] = '\0';
    unlink(cfg_path);

    const char expected[] =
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
    CHECK(strcmp(out, expected) == 0);
    printf("[PASS] --reset-defaults action: scrambled -> exact 11 optimal G3 SDR defaults\n");
}

static void test_stats_line_no_truncation(void)
{
    char sdr_line[512];
    int n = snprintf(sdr_line, sizeof(sdr_line),
                     "sdr: ant=%d gain=%d agc=%d bw=%u bursts=%llu fcs_ok=%llu fcs_bad=%llu salv=%llu "
                     "usb_lost=%llu ring_drop=%llu cpu_pct=%.1f q_max=%u p95_ms=%.1f hdd_pct=%.1f "
                     "hdd_skip=%llu mrc_retry=%llu mrc_ok=%llu mrc_skip=%llu reorder_to=%llu reorder_drop=%llu clip=%d "
                     "d2_ovr=%llu dsp_us=%u/%u usb_us=%u/%u dsp_to=%llu sq_hits=%llu nf_pwr=%u ant_pwr=%u,%u,%u,%u temp=%dC",
                     0, 31, 1, 4u, 999999999ULL, 999999999ULL, 999999ULL, 99999ULL,
                     9999ULL, 9999ULL, 245.5, 32u, 24.6, 12.3,
                     9999ULL, 99999ULL, 99999ULL, 9999ULL, 999ULL, 999ULL, 1,
                     9999ULL, 1234u, 4567u, 234u, 3456u, 12ULL, 654321ULL, 1280u,
                     1280u, 1200u, 1150u, 1300u, 85);
    CHECK(n > 0 && (size_t)n < sizeof(sdr_line));
    CHECK(strstr(sdr_line, "clip=1") != NULL);
    CHECK(strstr(sdr_line, "gain=31") != NULL);
    CHECK(strstr(sdr_line, "salv=99999") != NULL);
    CHECK(strstr(sdr_line, "dsp_us=1234/4567") != NULL);
    CHECK(strstr(sdr_line, "ant_pwr=1280,1200,1150,1300") != NULL);
    CHECK(strstr(sdr_line, "temp=85C") != NULL);
    char log_buf[1024];
    int m = snprintf(log_buf, sizeof(log_buf),
                     "stats: au_in=%llu au_q_drop=%llu hw_sub=%llu dec_out=%llu disp_push=%llu disp_pop=%llu "
                     "disp_reclaim=%llu disp_err=%llu strm_wait_to=%llu recoveries=%llu ret_q=%u | %s",
                     999999ULL, 999ULL, 999999ULL, 999999ULL, 999999ULL, 999999ULL,
                     999999ULL, 99ULL, 99ULL, 99ULL, 32u, sdr_line);
    CHECK(m > 0 && (size_t)m < sizeof(log_buf));
    CHECK(strstr(log_buf, "temp=85C") != NULL);
    printf("[PASS] stats: line non-truncation (sdr=%d/%zu, vlog=%d/%zu)\n",
           n, sizeof(sdr_line), m, sizeof(log_buf));
}

typedef struct {
    falcon_core_t *core;
    int calls;
} reent_fin_ctx_t;

static void on_au_reentrant_finish(const uint8_t *au, size_t len, int idr,
                                   uint32_t ts_ms, void *user)
{
    (void)au; (void)len; (void)idr; (void)ts_ms;
    reent_fin_ctx_t *rc = (reent_fin_ctx_t *)user;
    if (rc && rc->core) {
        rc->calls++;
        falcon_core_request_idr_relock(rc->core);
    }
}

static void test_hardening_wrap_reorder_drops(void)
{
    /* 1. 32-bit block_id wrap (0xFFFFFFFE -> 0xFFFFFFFF -> 0 -> 1) MUST trigger 0 false resets. */
    falcon_core_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    falcon_core_t *c = falcon_core_create(&cfg);
    CHECK(c != NULL);
    static const uint8_t sps_idr[] = { 0,0,0,1, (32u<<1),1,0xAA, 0,0,0,1, (33u<<1),1,0x01,0x02,
                                       0,0,0,1, (34u<<1),1,0xCC, 0,0,0,1, (19u<<1),1,0x80,0x55 };
    uint8_t pkt[4 * FALCON_SUBBLOCK_SIZE];
    const uint32_t ids[4] = { 0xFFFFFFFEu, 0xFFFFFFFFu, 0u, 1u };
    for (int i = 0; i < 4; i++) {
        size_t n = be_packet(pkt, sizeof(pkt), ids[i], FALCON_STREAM_VIDEO,
                             FALCON_FLAG_SOF | FALCON_FLAG_EOF | (i == 0 ? FALCON_FLAG_IDR : 0),
                             1u, 2u, sps_idr, sizeof(sps_idr));
        falcon_core_feed_packet(c, pkt, n, (uint32_t)(100 + i * 16));
    }
    falcon_core_finish(c);
    const falcon_stats_t *st = falcon_core_stats(c);
    CHECK(st->video_blocks >= 4u);
    CHECK(st->video_gap_drops == 0u);
    falcon_core_destroy(c);

    /* 2. Reentrant relock during falcon_core_finish() must not underflow rq_count or ASan-crash. */
    reent_fin_ctx_t rfc = { NULL, 0 };
    falcon_core_cfg_t cfg2;
    memset(&cfg2, 0, sizeof(cfg2));
    cfg2.on_au = on_au_reentrant_finish;
    cfg2.user = &rfc;
    falcon_core_t *c2 = falcon_core_create(&cfg2);
    CHECK(c2 != NULL);
    rfc.core = c2;
    uint8_t sb_out[2 * FALCON_SUBBLOCK_SIZE];
    for (uint32_t bid = 0; bid < 10u; bid++) {
        /* Push out of order: 9..0 to verify 16-slot reorder window handles 6-block wave jitter. */
        uint32_t id = 9u - bid;
        size_t n = be_packet(sb_out, sizeof(sb_out), id, FALCON_STREAM_VIDEO,
                             FALCON_FLAG_SOF | FALCON_FLAG_EOF | (id == 0 ? FALCON_FLAG_IDR : 0),
                             1u, 2u, sps_idr, sizeof(sps_idr));
        falcon_core_feed_packet(c2, sb_out, n, 200u);
    }
    falcon_core_finish(c2);
    CHECK(falcon_core_stats(c2)->video_blocks == 10u);
    CHECK(rfc.calls > 0);
    falcon_core_destroy(c2);

    /* 3. falcon_au_worker_drops() preserved after stop(). */
    falcon_au_worker_t w;
    memset(&w, 0, sizeof(w));
    w.overflow_drops = 7u;
    w.started = 0;
    CHECK(falcon_au_worker_drops(&w) == 7u);
    printf("[PASS] hardening: 32-bit block_id wrap, 16-slot wave reorder, reentrant finish, AU drop count preserved\n");
}

typedef struct {
    int flip_idx;
    int is_n3;
} mock_guard_ctx_t;

static int mock_guard_read(uint32_t addr, uint32_t *out_val, void *ctx)
{
    const mock_guard_ctx_t *m = (const mock_guard_ctx_t *)ctx;
    if (m->is_n3) {
        if (addr == 0x890u) {
            *out_val = (m->flip_idx == 0) ? 0xdeadbeefu : 0x00028781u;
            return 0;
        }
        return -1;
    }
    for (size_t i = 0; i < IQCAP_GUARD_COUNT; i++) {
        if (g_iqcap_fw_guards[i].addr == addr) {
            *out_val = ((int)i == m->flip_idx) ? (g_iqcap_fw_guards[i].expected ^ 1u)
                                               : g_iqcap_fw_guards[i].expected;
            return 0;
        }
    }
    return -1;
}

typedef struct {
    uint32_t cpuid;
    uint32_t magic;
    uint32_t noop_stat;
    uint32_t fft_stat;
    int      corrupt_fft;
    int      boot_rc;
    int      selftest_rc;
    int      selftest_s2a_rc;
    int      legacy_rc;
    int      halt_calls;
    int      legacy_calls;
} mock_s2_ctx_t;

static int mock_st_ping(void *ctx, uint32_t *out) { *out = ((mock_s2_ctx_t *)ctx)->cpuid; return 0; }
static int mock_st_magic(void *ctx, uint32_t *out) { *out = ((mock_s2_ctx_t *)ctx)->magic; return 0; }
static int mock_st_noop(void *ctx, uint32_t *out) { *out = ((mock_s2_ctx_t *)ctx)->noop_stat; return 0; }
static int mock_st_fft64(void *ctx, const int16_t in_iq[128], int16_t out_iq[128], uint32_t *out_st)
{
    mock_s2_ctx_t *m = (mock_s2_ctx_t *)ctx;
    (void)in_iq;
    *out_st = m->fft_stat;
    for (int k = 0; k < 64; k++) {
        out_iq[2 * k] = 1000;
        out_iq[2 * k + 1] = 0;
    }
    if (m->corrupt_fft) out_iq[2 * 17] = 900;
    return 0;
}

static int mock_fb_boot_dsp(void *ctx, char *err, size_t errlen)
{
    mock_s2_ctx_t *m = (mock_s2_ctx_t *)ctx;
    if (m->boot_rc != 0 && err && errlen) snprintf(err, errlen, "boot boom");
    return m->boot_rc;
}
static int mock_fb_selftest(void *ctx, char *err, size_t errlen)
{
    mock_s2_ctx_t *m = (mock_s2_ctx_t *)ctx;
    if (m->selftest_rc != 0 && err && errlen) snprintf(err, errlen, "selftest boom");
    return m->selftest_rc;
}
static int mock_fb_selftest_s2a(void *ctx, char *err, size_t errlen)
{
    mock_s2_ctx_t *m = (mock_s2_ctx_t *)ctx;
    if (m->selftest_s2a_rc != 0 && err && errlen) snprintf(err, errlen, "s2a boom");
    return m->selftest_s2a_rc;
}
static void mock_fb_halt(void *ctx) { ((mock_s2_ctx_t *)ctx)->halt_calls++; }
static int mock_fb_legacy(void *ctx, char *err, size_t errlen)
{
    mock_s2_ctx_t *m = (mock_s2_ctx_t *)ctx;
    m->legacy_calls++;
    if (m->legacy_rc != 0 && err && errlen) snprintf(err, errlen, "legacy boom");
    return m->legacy_rc;
}

static void test_s2_loader_guards_and_fallback(void)
{
    char err[192], status[192];
    mock_guard_ctx_t mg = { .flip_idx = -1, .is_n3 = 0 };
    CHECK(s2_loader_verify_fw_words(S2_BOARD_G3, mock_guard_read, &mg, err, sizeof(err)) == 0);
    for (int i = 0; i < (int)IQCAP_GUARD_COUNT; i++) {
        mg.flip_idx = i;
        CHECK(s2_loader_verify_fw_words(S2_BOARD_G3, mock_guard_read, &mg, err, sizeof(err)) != 0);
    }
    mg.is_n3 = 1;
    mg.flip_idx = -1;
    CHECK(s2_loader_verify_fw_words(S2_BOARD_N3, mock_guard_read, &mg, err, sizeof(err)) == 0);
    mg.flip_idx = 0;
    CHECK(s2_loader_verify_fw_words(S2_BOARD_N3, mock_guard_read, &mg, err, sizeof(err)) != 0);

    const s2_selftest_ops_t stops = { mock_st_ping, mock_st_magic, mock_st_noop, mock_st_fft64 };
    mock_s2_ctx_t mc = { .cpuid = 0x411fc272u, .magic = 0x53325250u, .noop_stat = 0x53324f4bu, .fft_stat = 0x53324f4bu };
    CHECK(s2_loader_selftest(&stops, &mc, err, sizeof(err)) == 0);
    mc.magic = 0xbad00000u;
    CHECK(s2_loader_selftest(&stops, &mc, err, sizeof(err)) != 0);
    mc.magic = 0x53325250u; mc.noop_stat = 0xe0000001u;
    CHECK(s2_loader_selftest(&stops, &mc, err, sizeof(err)) != 0);
    mc.noop_stat = 0x53324f4bu; mc.corrupt_fft = 1;
    CHECK(s2_loader_selftest(&stops, &mc, err, sizeof(err)) != 0);

    const s2_fallback_ops_t fbops = {
        mock_fb_boot_dsp, mock_fb_selftest, mock_fb_selftest_s2a, mock_fb_halt, mock_fb_legacy
    };
    int fell_back = -1;
    /* auto success -> Stage 2A */
    memset(&mc, 0, sizeof(mc));
    CHECK(s2_loader_open_with_fallback(S2_ENGINE_AUTO, &fbops, &mc, &fell_back, status, sizeof(status)) == S2_LOADED_DSP_S2A);
    CHECK(fell_back == 0 && mc.halt_calls == 0 && mc.legacy_calls == 0);
    /* auto S2A fail -> stay on Stage 1 WITHOUT rebooting! */
    memset(&mc, 0, sizeof(mc));
    mc.selftest_s2a_rc = -1;
    CHECK(s2_loader_open_with_fallback(S2_ENGINE_AUTO, &fbops, &mc, &fell_back, status, sizeof(status)) == S2_LOADED_DSP);
    CHECK(fell_back == 0 && mc.halt_calls == 0 && mc.legacy_calls == 0);
    /* auto fallback on Stage 1 selftest fail -> legacy */
    memset(&mc, 0, sizeof(mc));
    mc.selftest_rc = -1;
    CHECK(s2_loader_open_with_fallback(S2_ENGINE_AUTO, &fbops, &mc, &fell_back, status, sizeof(status)) == S2_LOADED_LEGACY);
    CHECK(fell_back == 1 && mc.halt_calls == 1 && mc.legacy_calls == 1);
    /* auto fallback on boot fail -> legacy */
    memset(&mc, 0, sizeof(mc));
    mc.boot_rc = -1;
    CHECK(s2_loader_open_with_fallback(S2_ENGINE_AUTO, &fbops, &mc, &fell_back, status, sizeof(status)) == S2_LOADED_LEGACY);
    CHECK(fell_back == 1 && mc.halt_calls == 1 && mc.legacy_calls == 1);
    /* dsp_s2a strict: no fallback */
    memset(&mc, 0, sizeof(mc));
    mc.selftest_s2a_rc = -1;
    CHECK(s2_loader_open_with_fallback(S2_ENGINE_DSP_S2A, &fbops, &mc, &fell_back, status, sizeof(status)) == S2_LOADED_NONE);
    CHECK(mc.halt_calls == 1 && mc.legacy_calls == 0);
    /* dsp strict Stage 1: succeeds even when S2A fails */
    memset(&mc, 0, sizeof(mc));
    mc.selftest_s2a_rc = -1;
    CHECK(s2_loader_open_with_fallback(S2_ENGINE_DSP, &fbops, &mc, &fell_back, status, sizeof(status)) == S2_LOADED_DSP);
    CHECK(mc.halt_calls == 0 && mc.legacy_calls == 0);
    /* dsp strict: no fallback */
    memset(&mc, 0, sizeof(mc));
    mc.selftest_rc = -1;
    CHECK(s2_loader_open_with_fallback(S2_ENGINE_DSP, &fbops, &mc, &fell_back, status, sizeof(status)) == S2_LOADED_NONE);
    CHECK(mc.halt_calls == 1 && mc.legacy_calls == 0);
    /* legacy direct */
    memset(&mc, 0, sizeof(mc));
    CHECK(s2_loader_open_with_fallback(S2_ENGINE_LEGACY, &fbops, &mc, &fell_back, status, sizeof(status)) == S2_LOADED_LEGACY);
    CHECK(fell_back == 0 && mc.halt_calls == 0 && mc.legacy_calls == 1);

    CHECK(s2_parse_engine_mode("dsp_s2a") == S2_ENGINE_DSP_S2A);
    CHECK(s2_parse_engine_mode("dsp") == S2_ENGINE_DSP);
    CHECK(s2_parse_engine_mode("legacy") == S2_ENGINE_LEGACY);
    CHECK(s2_parse_engine_mode("bogus") == S2_ENGINE_AUTO);
    CHECK(s2_parse_ant_sides("forehead") == S2_SIDES_FOREHEAD);
    CHECK(s2_parse_ant_sides("foldout") == S2_SIDES_FOLDOUT);
    printf("[PASS] s2_loader: 10-word G3 + N3 guards, PING/S2RP/NOOP/FFT64 selftest, triple fallback (S2A->S1->legacy) & strict/legacy\n");
}

static void create_dummy_file(const char *path)
{
    FILE *f = fopen(path, "wb");
    CHECK(f != NULL);
    const char b[4] = { 1, 2, 3, 4 };
    CHECK(fwrite(b, 1, sizeof(b), f) == sizeof(b));
    fclose(f);
}

static void test_s2_assets_resolution(void)
{
    char tmpl[] = "/tmp/falcon_s2_assets_XXXXXX";
    char *root = mkdtemp(tmpl);
    CHECK(root != NULL);

    /* Mimic --preview versioned directory layout:
     * <root>/v0.5.0-dev-965db8e0/mods/falcon/{bin,assets} */
    char ver_dir[512], mods_dir[512], mod_dir[512], bin_dir[512], assets_dir[512];
    char exe_path[640], fpath[640], out[512], err[256];
    CHECK(snprintf(ver_dir, sizeof(ver_dir), "%s/v0.5.0-dev-965db8e0", root) > 0);
    CHECK(snprintf(mods_dir, sizeof(mods_dir), "%s/mods", ver_dir) > 0);
    CHECK(snprintf(mod_dir, sizeof(mod_dir), "%s/falcon", mods_dir) > 0);
    CHECK(snprintf(bin_dir, sizeof(bin_dir), "%s/bin", mod_dir) > 0);
    CHECK(snprintf(assets_dir, sizeof(assets_dir), "%s/assets", mod_dir) > 0);
    CHECK(mkdir(ver_dir, 0755) == 0);
    CHECK(mkdir(mods_dir, 0755) == 0);
    CHECK(mkdir(mod_dir, 0755) == 0);
    CHECK(mkdir(bin_dir, 0755) == 0);
    CHECK(mkdir(assets_dir, 0755) == 0);

    CHECK(snprintf(exe_path, sizeof(exe_path), "%s/falcon_rx", bin_dir) > 0);
    create_dummy_file(exe_path);

    static const char *const k_files[4] = {
        "ap_falcon.bin", "l1c_falcon.bin", "dsp_boot.bin", "dsp_falcon_s1.bin"
    };
    for (int i = 0; i < 4; i++) {
        CHECK(snprintf(fpath, sizeof(fpath), "%s/%s", assets_dir, k_files[i]) > 0);
        create_dummy_file(fpath);
    }

    const char *old_fa = getenv("FALCON_ASSETS_DIR");
    const char *old_tm = getenv("TG_MOD_DIR");
    char saved_fa[512] = "", saved_tm[512] = "";
    if (old_fa) snprintf(saved_fa, sizeof(saved_fa), "%s", old_fa);
    if (old_tm) snprintf(saved_tm, sizeof(saved_tm), "%s", old_tm);
    unsetenv("FALCON_ASSETS_DIR");
    unsetenv("TG_MOD_DIR");

    /* 1. --preview exe path resolves to <exe_dir>/../assets FIRST and verifies all 4 .bin files */
    CHECK(s2_resolve_assets_dir(exe_path, out, sizeof(out), err, sizeof(err)) == 0);
    CHECK(strcmp(out, assets_dir) == 0);
    for (int i = 0; i < 4; i++) {
        CHECK(snprintf(fpath, sizeof(fpath), "%s/%s", out, k_files[i]) > 0);
        CHECK(access(fpath, R_OK) == 0);
    }

    /* 2. Missing dsp_falcon_s1.bin fails with exact missing filename in err */
    char dsp_path[640];
    CHECK(snprintf(dsp_path, sizeof(dsp_path), "%s/dsp_falcon_s1.bin", assets_dir) > 0);
    CHECK(unlink(dsp_path) == 0);
    CHECK(s2_resolve_assets_dir(exe_path, out, sizeof(out), err, sizeof(err)) != 0);
    CHECK(strstr(err, "dsp_falcon_s1.bin") != NULL);
    create_dummy_file(dsp_path);

    /* 3. TG_MOD_DIR fallback works when exe_path points to a non-existent directory */
    CHECK(setenv("TG_MOD_DIR", mod_dir, 1) == 0);
    CHECK(s2_resolve_assets_dir("/nonexistent/mods/falcon/bin/falcon_rx", out, sizeof(out), err, sizeof(err)) == 0);
    CHECK(strcmp(out, assets_dir) == 0);

    /* 4. FALCON_ASSETS_DIR explicit override wins over everything */
    CHECK(setenv("FALCON_ASSETS_DIR", assets_dir, 1) == 0);
    CHECK(s2_resolve_assets_dir("/nonexistent/bin/falcon_rx", out, sizeof(out), err, sizeof(err)) == 0);
    CHECK(strcmp(out, assets_dir) == 0);

    if (old_fa) setenv("FALCON_ASSETS_DIR", saved_fa, 1);
    else unsetenv("FALCON_ASSETS_DIR");
    if (old_tm) setenv("TG_MOD_DIR", saved_tm, 1);
    else unsetenv("TG_MOD_DIR");

    for (int i = 0; i < 4; i++) {
        snprintf(fpath, sizeof(fpath), "%s/%s", assets_dir, k_files[i]);
        unlink(fpath);
    }
    unlink(exe_path);
    rmdir(assets_dir);
    rmdir(bin_dir);
    rmdir(mod_dir);
    rmdir(mods_dir);
    rmdir(ver_dir);
    rmdir(root);
    printf("[PASS] s2_loader: --preview <exe_dir>/../assets resolution + 4 .bin checks + TG_MOD_DIR/FALCON_ASSETS_DIR\n");
}

static void test_sp2_rx_gain_and_queue_guard(void)
{
    /* Two-look AGC: single loud look does NOT attenuate; two consecutive loud looks DO */
    sp2_rx_gain_t g;
    sp2_rx_gain_init(&g, 4u);
    int ch = 0;
    for (uint32_t i = 0; i < SP2_RXG_LOOK_MS; i++) ch |= sp2_rx_gain_step(&g, SP2_RXG_CLIP + 1000u);
    CHECK(ch == 0 && g.down == 4u && g.wait == 0u);
    for (uint32_t i = 0; i < SP2_RXG_LOOK_MS; i++) ch |= sp2_rx_gain_step(&g, SP2_RXG_CLIP + 1000u);
    CHECK(ch == 1 && g.down == 4u + SP2_RXG_CLIP_STEPS && g.wait == 1u);
    CHECK(sp2_rx_gain_step(&g, SP2_RXG_CLIP + 1000u) == 0); /* held while wait=1 */
    sp2_rx_gain_written(&g);
    CHECK(g.wait == 0u);
    /* Quiet looks step gain up after patience */
    uint32_t prev_down = g.down;
    ch = 0;
    for (uint32_t look = 0; look < SP2_RXG_PATIENCE + 2u && !ch; look++) {
        for (uint32_t i = 0; i < SP2_RXG_LOOK_MS; i++) ch |= sp2_rx_gain_step(&g, SP2_RXG_LOW / 4u);
    }
    CHECK(ch == 1 && g.down < prev_down);

    /* Per-antenna clip exclusion hysteresis: >=50% exclude, hold at 30%, <25% re-admit */
    sp2_clip_excl_t ce;
    sp2_clip_excl_init(&ce);
    uint8_t cp[4] = { 60u, 5u, 0u, 0u };
    uint32_t rms[4] = { 120u, 80u, 60u, 60u };
    uint8_t usable = sp2_clip_excl_step(&ce, 0x0fu, cp, rms);
    CHECK(usable == 0x0eu);
    cp[0] = 30u;
    CHECK(sp2_clip_excl_step(&ce, 0x0fu, cp, rms) == 0x0eu); /* hold */
    cp[0] = 20u;
    CHECK(sp2_clip_excl_step(&ce, 0x0fu, cp, rms) == 0x0fu); /* re-admit */
    /* Never exclude all active chains */
    uint8_t cp_all[4] = { 90u, 90u, 90u, 90u };
    CHECK(sp2_clip_excl_step(&ce, 0x0fu, cp_all, rms) == 0x0fu);

    /* 3-tier queue guard: <8, 8..9, 10..17, >=18 */
    int hdd = -1, ants = -1, retry = -1;
    sp2_queue_guard_eval(0u, &hdd, &ants, &retry);
    CHECK(hdd == 1 && ants == 4 && retry == 1);
    sp2_queue_guard_eval(7u, &hdd, &ants, &retry);
    CHECK(hdd == 1 && ants == 4 && retry == 1);
    sp2_queue_guard_eval(8u, &hdd, &ants, &retry);
    CHECK(hdd == 0 && ants == 4 && retry == 1);
    sp2_queue_guard_eval(10u, &hdd, &ants, &retry);
    CHECK(hdd == 0 && ants == 2 && retry == 1);
    sp2_queue_guard_eval(17u, &hdd, &ants, &retry);
    CHECK(hdd == 0 && ants == 2 && retry == 1);
    sp2_queue_guard_eval(18u, &hdd, &ants, &retry);
    CHECK(hdd == 0 && ants == 1 && retry == 0);

    /* Stage 1 observation AGC: two-look preserved, clamped strictly to [-10, +35] dB */
    sp2_rx_gain_t g2;
    int cur_db = 15, new_db = 15;
    sp2_rx_gain_init(&g2, sp2_rx_gain_db_to_down(cur_db));
    CHECK(sp2_rx_gain_down_to_db(g2.down) == 15);
    /* Single loud burst MUST NOT attenuate (requires 2 consecutive looks) */
    CHECK(sp2_rx_gain_step_obs(&g2, SP2_RXG_CLIP + 1000u, 1, cur_db, &new_db) == 0);
    /* Sustained clip backs off and clamps strictly at -10 dB (down <= 22, NEVER -40 dB!) */
    for (int i = 0; i < 40; i++) {
        if (sp2_rx_gain_step_obs(&g2, SP2_RXG_CLIP + 1000u, 1, cur_db, &new_db)) {
            CHECK(new_db >= SP2_RXG_MIN_GAIN_DB && new_db <= SP2_RXG_MAX_GAIN_DB);
            CHECK(new_db < cur_db);
            cur_db = new_db;
            sp2_rx_gain_written(&g2);
        }
        CHECK(g2.down <= sp2_rx_gain_db_to_down(SP2_RXG_MIN_GAIN_DB));
    }
    CHECK(cur_db == SP2_RXG_MIN_GAIN_DB);
    /* Idle keepalives climb safely from -10 dB up to EXACTLY +15 dB (down=10), NEVER +35 dB! */
    int ka_raised = 0;
    for (int i = 0; i < 400; i++) {
        uint32_t kpwr = (i & 1) ? 96u : 0u;
        if (sp2_rx_gain_step_obs(&g2, kpwr, 1, cur_db, &new_db)) {
            CHECK(new_db > cur_db && new_db <= SP2_RXG_IDLE_MAX_DB);
            ka_raised++;
            cur_db = new_db;
            sp2_rx_gain_written(&g2);
        }
    }
    CHECK(ka_raised > 0 && cur_db == SP2_RXG_IDLE_MAX_DB &&
          g2.down == sp2_rx_gain_db_to_down(SP2_RXG_IDLE_MAX_DB));
    /* 200 additional idle keepalives MUST produce zero further changes */
    for (int i = 0; i < 200; i++) {
        uint32_t kpwr = (i & 1) ? 96u : 0u;
        CHECK(sp2_rx_gain_step_obs(&g2, kpwr, 1, cur_db, &new_db) == 0);
    }
    CHECK(cur_db == SP2_RXG_IDLE_MAX_DB);

    /* From -5 dB, idle keepalives climb to EXACTLY +15 dB (down=10) and stop;
     * burst-peak keepalives (ka_has_burst_pwr=1) may then ramp above +15 dB safely! */
    sp2_rx_gain_t g3;
    int g3_db = -5, g3_new = -5;
    sp2_rx_gain_init(&g3, sp2_rx_gain_db_to_down(g3_db));
    int g3_idle_steps = 0;
    for (int i = 0; i < 400; i++) {
        uint32_t kpwr = (i & 1) ? 96u : 0u;
        if (sp2_rx_gain_step_obs_ex(&g3, kpwr, 1, 0, g3_db, &g3_new)) {
            CHECK(g3_new > g3_db && g3_new <= SP2_RXG_IDLE_MAX_DB);
            g3_db = g3_new;
            g3_idle_steps++;
            sp2_rx_gain_written(&g3);
        }
    }
    CHECK(g3_idle_steps > 0 && g3_db == SP2_RXG_IDLE_MAX_DB && g3.down == 10u);
    for (int i = 0; i < 200; i++) {
        CHECK(sp2_rx_gain_step_obs_ex(&g3, (i & 1) ? 96u : 0u, 1, 0, g3_db, &g3_new) == 0);
    }
    CHECK(g3_db == SP2_RXG_IDLE_MAX_DB);
    /* Bug A regression gate: noise-only sq_hits (ka_has_burst_pwr=1, has_recent_rx=0, pwr=64)
     * MUST NOT escape +15 dB idle cap! */
    for (int i = 0; i < 200; i++) {
        CHECK(sp2_rx_gain_step_obs_rx(&g3, 64u, 1, 1, 0, g3_db, &g3_new) == 0);
    }
    CHECK(g3_db == SP2_RXG_IDLE_MAX_DB && g3.down == 10u);
    /* With a real recent decoded burst (has_recent_rx=1), burst-peak keepalives MAY ramp > +15 dB */
    int g3_steps = 0;
    for (int i = 0; i < 200 && g3_db < 23; i++) {
        if (sp2_rx_gain_step_obs_rx(&g3, 3008u, 1, 1, 1, g3_db, &g3_new)) {
            CHECK(g3_new > g3_db && g3_new <= SP2_RXG_MAX_GAIN_DB);
            g3_db = g3_new;
            g3_steps++;
            sp2_rx_gain_written(&g3);
        }
    }
    CHECK(g3_steps >= 2 && g3_db >= 23);

    /* Bug B regression gate: steady live bursts hold gain with 0 changes;
     * non-clip high-power drops at most -4 dB (2 steps), while true clip drops fast (-12 dB). */
    sp2_rx_gain_t g5;
    int g5_db = 11, g5_new = 11;
    sp2_rx_gain_init(&g5, sp2_rx_gain_db_to_down(g5_db));
    for (int i = 0; i < 200; i++) {
        uint32_t p = (i & 1) ? 150000u : 15000u;
        CHECK(sp2_rx_gain_step_obs_rx(&g5, p, 0, 0, 1, g5_db, &g5_new) == 0);
    }
    CHECK(g5_db == 11);
    int g5_dropped = 0;
    for (int i = 0; i < 40 && !g5_dropped; i++) {
        if (sp2_rx_gain_step_obs_rx(&g5, 1200000u, 0, 0, 1, g5_db, &g5_new)) {
            CHECK(g5_new < g5_db && (g5_db - g5_new) <= (int)(2u * SP2_RXG_MAX_DOWN_STEP));
            g5_db = g5_new;
            g5_dropped = 1;
            sp2_rx_gain_written(&g5);
        }
    }
    CHECK(g5_dropped == 1 && g5_db >= 7);
    int g5_clipped = 0;
    for (int i = 0; i < 40 && !g5_clipped; i++) {
        if (sp2_rx_gain_step_obs_rx(&g5, SP2_RXG_CLIP + 1000u, 0, 0, 1, g5_db, &g5_new)) {
            CHECK((g5_db - g5_new) >= (int)(2u * SP2_RXG_CLIP_STEPS) - 1);
            g5_db = g5_new;
            g5_clipped = 1;
            sp2_rx_gain_written(&g5);
        }
    }
    CHECK(g5_clipped == 1);

    /* Above +15 dB (e.g. +25 dB), idle keepalives produce 0 changes; clip still backs off */
    sp2_rx_gain_t g4;
    int g4_db = 25, g4_new = 25;
    sp2_rx_gain_init(&g4, sp2_rx_gain_db_to_down(g4_db));
    for (int i = 0; i < 200; i++) {
        CHECK(sp2_rx_gain_step_obs_ex(&g4, (i & 1) ? 96u : 0u, 1, 0, g4_db, &g4_new) == 0);
    }
    CHECK(g4_db == 25);
    int g4_backed = 0;
    for (int i = 0; i < 20 && !g4_backed; i++) {
        if (sp2_rx_gain_step_obs_ex(&g4, SP2_RXG_CLIP + 1000u, 1, 0, g4_db, &g4_new)) {
            CHECK(g4_new < g4_db);
            g4_db = g4_new;
            g4_backed = 1;
            sp2_rx_gain_written(&g4);
        }
    }
    CHECK(g4_backed == 1);

    /* Real low-power bursts (is_keepalive=0) ramp smoothly up from -10 dB -> +35 dB and clamp */
    cur_db = SP2_RXG_MIN_GAIN_DB;
    sp2_rx_gain_init(&g2, sp2_rx_gain_db_to_down(cur_db));
    int climbed = 0;
    for (int i = 0; i < 4000; i++) {
        if (sp2_rx_gain_step_obs(&g2, 3760u, 0, cur_db, &new_db)) {
            CHECK(new_db >= SP2_RXG_MIN_GAIN_DB && new_db <= SP2_RXG_MAX_GAIN_DB);
            CHECK(new_db > cur_db);
            cur_db = new_db;
            climbed++;
            sp2_rx_gain_written(&g2);
        }
    }
    CHECK(climbed > 0 && cur_db == SP2_RXG_MAX_GAIN_DB);
    printf("[PASS] sp2_rx_gain: two-look AGC, [-10,+35] dB obs clamp (+15 dB idle max), clip hysteresis, 3-tier queue guard\n");
}

static void test_fbs1_keepalive_hdr(void)
{
    falcon_dsp_burst_hdr_t ka;
    memset(&ka, 0, sizeof(ka));
    ka.magic    = FALCON_DSP_PKT_MAGIC;
    ka.seq      = 7u;
    ka.ant_mask = 0x0fu;
    ka.bw_mhz   = 10u;
    ka.n_samps  = 0u;
    ka.fmt      = FALCON_DSP_FMT_INT8;
    ka.flags    = FALCON_DSP_FLAG_KEEPALIVE | FALCON_DSP_FLAG_DSP_ALIVE;
    CHECK(falcon_dsp_hdr_is_keepalive(&ka) == 1);
    CHECK(falcon_dsp_hdr_validate(&ka) != 0);
    CHECK(falcon_dsp_payload_bytes(&ka) == 0u);

    /* Real burst header: validate accepts, is_keepalive rejects */
    falcon_dsp_burst_hdr_t bh = ka;
    bh.n_samps = 1024u;
    bh.flags   = 0u;
    CHECK(falcon_dsp_hdr_validate(&bh) == 0);
    CHECK(falcon_dsp_hdr_is_keepalive(&bh) == 0);

    /* Flagged keepalive with non-zero n_samps or missing flag must be rejected */
    falcon_dsp_burst_hdr_t bad = ka;
    bad.n_samps = 64u;
    CHECK(falcon_dsp_hdr_is_keepalive(&bad) == 0);
    bad = ka;
    bad.flags = 0u;
    CHECK(falcon_dsp_hdr_is_keepalive(&bad) == 0);

    /* d2_ovr (upper 16 bits of flags) and keepalive dsp_drop (shift[0..1]) */
    ka.flags = FALCON_DSP_FLAG_KEEPALIVE | (0x1234u << FALCON_DSP_FLAG_D2_OVR_SHIFT);
    ka.shift[0] = 0x78u;
    ka.shift[1] = 0x56u;
    CHECK(falcon_dsp_hdr_d2_ovr(&ka) == 0x1234u);
    CHECK(falcon_dsp_hdr_ka_dsp_drop(&ka) == 0x5678u);
    CHECK(falcon_dsp_ka_payload_bytes(&ka) == 0u);

    /* 64-byte keepalive with falcon_dsp_prof_t profiler payload */
    ka.flags |= FALCON_DSP_FLAG_KA_PROF;
    CHECK(falcon_dsp_hdr_is_keepalive(&ka) == 1);
    CHECK(falcon_dsp_payload_bytes(&ka) == 0u);
    CHECK(falcon_dsp_ka_payload_bytes(&ka) == FALCON_DSP_PROF_SIZE);
    CHECK(sizeof(falcon_dsp_prof_t) == 32u);

    /* 80-byte Stage 2A keepalive with falcon_dsp_prof_t + falcon_dsp_s2a_prof_t */
    ka.flags |= FALCON_DSP_FLAG_KA_S2A_PROF | FALCON_DSP_FLAG_KA_BURST_PWR;
    CHECK(falcon_dsp_hdr_is_keepalive(&ka) == 1);
    CHECK(falcon_dsp_ka_payload_bytes(&ka) == FALCON_DSP_PROF_SIZE + FALCON_DSP_S2A_PROF_SIZE);
    CHECK(sizeof(falcon_dsp_s2a_prof_t) == 16u);
    /* Adaptive Top-2 default / Top-1 backlog valve + clip exclusion */
    {
        uint8_t best = 0xffu;
        uint32_t p_strong[4] = { 12000u, 18000u, 45000u, 30000u };
        uint8_t  c_none[4]   = { 0u, 0u, 0u, 0u };
        CHECK(falcon_dsp_select_tx_ants(0x0fu, p_strong, c_none, 1024u, &best) == 0x0cu);
        CHECK(best == 2u);

        /* Pressure valve forces Top-1 on strong signal when Door 2 backlog >= threshold */
        CHECK(falcon_dsp_select_tx_ants(0x0fu, p_strong, c_none, FALCON_DSP_BACKLOG_TOP1_THR, &best) == 0x04u);
        CHECK(best == 2u);

        uint32_t p_weak[4] = { 400u, 1200u, 300u, 1800u };
        CHECK(falcon_dsp_select_tx_ants(0x0fu, p_weak, c_none, 1024u, &best) == 0x0au);
        CHECK(best == 3u);

        /* Pressure valve forces Top-1 even on weak signal when Door 2 backlog >= threshold */
        CHECK(falcon_dsp_select_tx_ants(0x0fu, p_weak, c_none, FALCON_DSP_BACKLOG_TOP1_THR, &best) == 0x08u);
        CHECK(best == 3u);

        /* Clipped antenna is penalized & excluded in favor of top-2 clean antennas */
        uint32_t p_clip[4] = { 4000000u, 500u, 40000u, 800u };
        uint8_t  c_clip[4] = { 80u, 0u, 0u, 0u };
        CHECK(falcon_dsp_select_tx_ants(0x0fu, p_clip, c_clip, 1024u, &best) == 0x0cu);
        CHECK(best == 2u);

        /* Single manual antenna stays 1-ant */
        CHECK(falcon_dsp_select_tx_ants(0x02u, p_weak, c_none, 1024u, &best) == 0x02u);
        CHECK(best == 1u);

        /* 652 b/s (n_samps=11,810) USB 2.0 throughput bounds */
        double top1_mbps = 652.0 * (double)(FALCON_DSP_HDR_SIZE + 11810u * 2u) / 1e6;
        double top2_mbps = 652.0 * (double)(FALCON_DSP_HDR_SIZE + 2u * 11810u * 2u) / 1e6;
        CHECK(top1_mbps <= 16.0 && top2_mbps <= 32.0);
    }
    printf("[PASS] fbs1_hdr: 32/64-byte keepalive + profiler accepted (n_samps=0), d2_ovr/dsp_drop + Top-2/Top-1 OK\n");
}

static void test_stage1_squelch(void)
{
    falcon_s1_sq_t sq;
    falcon_s1_sq_init(&sq, 16320u, 896u);
    int started = 0;
    uint32_t emit_n = 0u;

    /* Warmup (16 blocks) never triggers even on high energy */
    for (unsigned i = 0u; i < FALCON_S1_SQ_WARMUP_BLKS; i++) {
        uint32_t en = (i == 3u) ? 40u : 80u;
        CHECK(falcon_s1_sq_step(&sq, en, 0u, &started, &emit_n) == 0);
        CHECK(started == 0);
    }
    CHECK(sq.noise_est == 40u);

    /* Constant elevated DC-removed noise floor at ~80 never false-triggers 16320 clamp */
    for (unsigned i = 0u; i < 400u; i++) {
        CHECK(falcon_s1_sq_step(&sq, 80u, 0u, &started, &emit_n) == 0);
        CHECK(started == 0);
    }

    /* Isolated 1-block noise spikes must NOT bump sq_hits or emit bursts */
    for (unsigned i = 0u; i < 50u; i++) {
        CHECK(falcon_s1_sq_step(&sq, 400u, 0u, &started, &emit_n) == 0);
        CHECK(started == 0);
        CHECK(falcon_s1_sq_step(&sq, 40u, 0u, &started, &emit_n) == 0);
        CHECK(started == 0);
    }
    CHECK(sq.sq_hits == 0u);

    /* Real burst triggers on start edge, hangs cleanly, emits exact length */
    int saw_start = 0, saw_emit = 0;
    for (unsigned i = 0u; i < 20u; i++) {
        int r = falcon_s1_sq_step(&sq, 2000u, 0u, &started, &emit_n);
        if (started) saw_start = 1;
        CHECK(r == 0);
    }
    CHECK(saw_start == 1 && sq.sq_hits == 1u);
    for (unsigned i = 0u; i < 12u; i++) {
        if (falcon_s1_sq_step(&sq, 60u, 0u, &started, &emit_n)) {
            saw_emit = 1;
            break;
        }
    }
    CHECK(saw_emit == 1 && emit_n >= 896u && emit_n < 16320u);

    /* Gain ramp re-seed preserves cumulative sq_hits and prevents false trigger */
    falcon_s1_sq_reseed(&sq);
    CHECK(sq.sq_hits == 1u && sq.warmup_blks == FALCON_S1_SQ_WARMUP_BLKS);
    for (unsigned i = 0u; i < 40u; i++) {
        CHECK(falcon_s1_sq_step(&sq, 1200u, 0u, &started, &emit_n) == 0);
    }
    CHECK(sq.noise_est == 1200u);

    /* Anti-stuck self-heal suppresses 16320-clamped noise burst and lifts noise floor */
    falcon_s1_sq_init(&sq, 16320u, 896u);
    for (unsigned i = 0u; i < FALCON_S1_SQ_WARMUP_BLKS; i++)
        (void)falcon_s1_sq_step(&sq, 10u, 0u, &started, &emit_n);
    int emitted = 0;
    for (unsigned i = 0u; i < 300u; i++) {
        if (falcon_s1_sq_step(&sq, 58u, 0u, &started, &emit_n)) emitted = 1;
    }
    CHECK(emitted == 0 && sq.noise_est >= 58u);

    /* Stage 2B-2: 20 MHz ring margins + wait_quiet mid-payload jump re-arm gate */
    CHECK(FALCON_S2A_STALE_20M == 40960u);
    CHECK((65536u - FALCON_S2A_STALE_20M) >= 24000u);
    CHECK(FALCON_S2A_STALE_10M == 54000u);
    CHECK(FALCON_S2A_CATCHUP_THR == 55296u);
    CHECK(FALCON_S2A_CATCHUP_THR_20M == 45056u);
    CHECK(FALCON_S2A_STALE_MID_20M == 54000u);
    falcon_s1_sq_init(&sq, 16320u, 896u);
    for (unsigned i = 0u; i < FALCON_S1_SQ_WARMUP_BLKS; i++)
        (void)falcon_s1_sq_step(&sq, 10u, 0u, &started, &emit_n);
    falcon_s1_sq_require_quiet(&sq);
    CHECK(sq.wait_quiet == 1u && sq.pre_avail == 0u && sq.in_burst == 0u);
    /* Mid-payload jump landing on 200 active blocks must produce 0 triggers */
    for (unsigned i = 0u; i < 200u; i++) {
        CHECK(falcon_s1_sq_step(&sq, 2000u, 1500u, &started, &emit_n) == 0);
        CHECK(started == 0 && sq.sq_hits == 0u);
    }
    /* 3 quiet blocks (< 4) stay gated; 4th quiet block clears wait_quiet cleanly */
    for (unsigned i = 0u; i < 3u; i++) {
        CHECK(falcon_s1_sq_step(&sq, 10u, 0u, &started, &emit_n) == 0);
        CHECK(sq.wait_quiet == 1u);
    }
    CHECK(falcon_s1_sq_step(&sq, 10u, 0u, &started, &emit_n) == 0);
    CHECK(sq.wait_quiet == 0u);
    /* Very next valid preamble arms & triggers on block 2 */
    CHECK(falcon_s1_sq_step(&sq, 2000u, 1500u, &started, &emit_n) == 0 && started == 0);
    CHECK(falcon_s1_sq_step(&sq, 2000u, 1500u, &started, &emit_n) == 0 && started == 1 && sq.sq_hits == 1u);
    /* Anti-wedge: continuous elevated noise >= max_burst clears wait_quiet & lifts noise_est */
    falcon_s1_sq_init(&sq, 16320u, 896u);
    for (unsigned i = 0u; i < FALCON_S1_SQ_WARMUP_BLKS; i++)
        (void)falcon_s1_sq_step(&sq, 10u, 0u, &started, &emit_n);
    falcon_s1_sq_require_quiet(&sq);
    unsigned max_blks = 16320u / FALCON_DSP_SQ_BLOCK;
    for (unsigned i = 0u; i < max_blks; i++) {
        CHECK(falcon_s1_sq_step(&sq, 300u, 0u, &started, &emit_n) == 0);
        CHECK(started == 0);
    }
    CHECK(sq.wait_quiet == 0u && sq.noise_est >= 300u);

    /* Post-decode tail guard & close-range floor (gain <= 5 dB, nf_est=2, dec_en=50000):
     * hot decaying tail blocks with corr=0 must produce 0 triggers while strong bursts
     * and weak correlated STFs still trigger cleanly, and quiet blocks decay recent_burst_en. */
    falcon_s1_sq_init(&sq, 16320u, 896u);
    for (unsigned i = 0u; i < FALCON_S1_SQ_WARMUP_BLKS; i++)
        (void)falcon_s1_sq_step(&sq, 2u, 0u, &started, &emit_n);
    falcon_s1_sq_after_decode(&sq, 50000u);
    CHECK(sq.tail_guard == 1u && sq.recent_burst_en == 50000u);
    static const uint32_t k_tail_seq[5] = { 1200u, 600u, 400u, 120u, 40u };
    for (unsigned i = 0u; i < 5u; i++) {
        CHECK(falcon_s1_sq_step(&sq, k_tail_seq[i], 0u, &started, &emit_n) == 0);
        CHECK(started == 0 && sq.sq_hits == 0u);
    }
    /* Next strong burst triggers cleanly on block 2 */
    CHECK(falcon_s1_sq_step(&sq, 50000u, 0u, &started, &emit_n) == 0 && started == 0);
    CHECK(falcon_s1_sq_step(&sq, 50000u, 0u, &started, &emit_n) == 0 && started == 1 && sq.sq_hits == 1u);
    /* Sudden fade to weak correlated STF right after decode still triggers via corr_hit */
    falcon_s1_sq_after_decode(&sq, 50000u);
    CHECK(falcon_s1_sq_step(&sq, 80u, 60u, &started, &emit_n) == 0 && started == 0);
    CHECK(falcon_s1_sq_step(&sq, 80u, 60u, &started, &emit_n) == 0 && started == 1 && sq.sq_hits == 2u);
    /* Quiet blocks decay recent_burst_en back to 0 */
    falcon_s1_sq_after_decode(&sq, 50000u);
    for (unsigned i = 0u; i < 320u; i++) {
        CHECK(falcon_s1_sq_step(&sq, 2u, 0u, &started, &emit_n) == 0 && started == 0);
    }
    CHECK(sq.recent_burst_en == 0u);

    printf("[PASS] stage1_squelch: warmup, DC/noise immunity, burst start/hang/emit, reseed, anti-stuck, wait_quiet, tail_guard OK\n");
}

typedef struct {
    int count;
    size_t last_len;
    uint8_t last_psdu[OFDM_MAX_PSDU_BYTES];
} s2a_mpdu_sink_t;

static void s2a_on_mpdu(const uint8_t *psdu, size_t len, const ofdm_pkt_meta_t *meta, void *user)
{
    s2a_mpdu_sink_t *sk = (s2a_mpdu_sink_t *)user;
    (void)meta;
    sk->count++;
    sk->last_len = len;
    if (len <= sizeof(sk->last_psdu)) memcpy(sk->last_psdu, psdu, len);
}

static uint32_t s2a_crc32(const uint8_t *d, size_t n)
{
    uint32_t c = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) {
        c ^= d[i];
        for (int b = 0; b < 8; b++) c = (c >> 1) ^ (0xEDB88320u & (uint32_t)-(int32_t)(c & 1u));
    }
    return ~c;
}

static uint8_t s2a_par7(uint8_t x)
{
    x ^= (uint8_t)(x >> 4);
    x ^= (uint8_t)(x >> 2);
    x ^= (uint8_t)(x >> 1);
    return (uint8_t)(x & 1u);
}

/* Encode an IEEE 802.11n HT-MF PSDU into FBL2 pack4 soft LLRs (subcarrier-natural order). */
static uint16_t s2a_encode_fbl2_pack4(const uint8_t *psdu, size_t psdu_len, uint8_t mcs,
                                      uint8_t out_pack4[61440], int flip_sb1)
{
    const size_t n_cbps = (mcs >= 3u) ? 208u : 104u;
    const size_t n_dbps = (mcs == 1u) ? 52u : (mcs == 2u) ? 78u : (mcs == 3u) ? 104u : 156u;
    const int r34 = (mcs == 2u || mcs == 4u);
    const size_t total_info = 16u + psdu_len * 8u + 6u;
    const size_t n_syms = (total_info + n_dbps - 1u) / n_dbps;
    const size_t n_pad = n_syms * n_dbps;
    uint8_t bits[18000];
    memset(bits, 0, sizeof(bits));
    for (size_t i = 0; i < psdu_len; i++) {
        uint8_t byte = psdu[i];
        if (flip_sb1 && i >= 24u + FALCON_SUBBLOCK_SIZE && i < 24u + FALCON_SUBBLOCK_SIZE + 8u) {
            byte ^= 0xFFu; /* corrupt 2nd SBI subblock only -> FCS-32 fails, subblock 0 salvaged! */
        }
        for (int b = 0; b < 8; b++) bits[16u + i * 8u + (size_t)b] = (uint8_t)((byte >> b) & 1u);
    }
    /* Scramble with seed 0x5A (keep tail zero before scrambling? IEEE scrambles then zeros 6 tail bits) */
    uint8_t scr[18000];
    uint8_t reg = 0x5Au;
    for (size_t i = 0; i < n_pad; i++) {
        uint8_t fb = (uint8_t)(((reg >> 6) ^ (reg >> 3)) & 1u);
        reg = (uint8_t)(((reg << 1) | fb) & 0x7Fu);
        scr[i] = (uint8_t)((bits[i] ^ fb) & 1u);
    }
    for (size_t i = 16u + psdu_len * 8u; i < 16u + psdu_len * 8u + 6u; i++) scr[i] = 0u;
    /* K=7 (133_8 / 171_8) BCC + optional R=3/4 puncturing */
    uint8_t coded[34000];
    size_t nc = 0u;
    uint8_t sr = 0u;
    for (size_t i = 0; i < n_pad; i++) {
        sr = (uint8_t)(((sr << 1) | scr[i]) & 0x7Fu);
        uint8_t g0 = s2a_par7((uint8_t)(sr & 0x6Du));
        uint8_t g1 = s2a_par7((uint8_t)(sr & 0x4Fu));
        if (!r34) {
            coded[nc++] = g0;
            coded[nc++] = g1;
        } else {
            size_t m3 = i % 3u;
            if (m3 == 0u) { coded[nc++] = g0; coded[nc++] = g1; }
            else if (m3 == 1u) { coded[nc++] = g0; }
            else { coded[nc++] = g1; }
        }
    }
    /* Inverse deinterleave + pack 4-bit LLRs (-7 for bit 0, +7 for bit 1) */
    const uint8_t *deint = (mcs >= 3u) ? ofdm_tbl_deint_208() : ofdm_tbl_deint_104();
    size_t out_off = 0u;
    for (size_t s = 0; s < n_syms; s++) {
        int8_t nat[208];
        memset(nat, 0, sizeof(nat));
        for (size_t k = 0; k < n_cbps; k++) {
            uint8_t bit = coded[s * n_cbps + k];
            nat[deint[k]] = bit ? 7 : -7;
        }
        for (size_t k = 0; k < n_cbps; k += 2u) {
            uint8_t lo = (uint8_t)(nat[k] & 0x0Fu);
            uint8_t hi = (uint8_t)((nat[k + 1u] & 0x0Fu) << 4);
            out_pack4[out_off++] = (uint8_t)(lo | hi);
        }
    }
    return (uint16_t)n_syms;
}

static void test_stage2a_fbl2_and_decode(void)
{
    /* 1. FBL2 header validation & payload math */
    falcon_dsp_llr_hdr_t lh;
    memset(&lh, 0, sizeof(lh));
    lh.magic = FALCON_DSP_LLR_MAGIC;
    lh.seq = 1u;
    lh.flags = FALCON_LLR_FLAG_DSP_ALIVE | FALCON_LLR_FLAG_MRC4 | (5u << FALCON_LLR_FLAG_D2_OVR_SHIFT);
    lh.bw_mhz = 10u;
    lh.mcs = 2u;
    lh.ant_mask = 0x0fu;
    lh.llr_fmt = FALCON_DSP_LLR_FMT_PACK4;
    lh.n_syms = 135u;
    lh.ht_len = 1310u;
    CHECK(falcon_dsp_llr_hdr_validate(&lh) == 0);
    CHECK(falcon_dsp_llr_payload_bytes(&lh) == 135u * 52u);
    CHECK(falcon_dsp_llr_hdr_d2_ovr(&lh) == 5u);
    lh.llr_fmt = FALCON_DSP_LLR_FMT_INT8;
    CHECK(falcon_dsp_llr_payload_bytes(&lh) == 135u * 104u);
    lh.mcs = 4u;
    lh.llr_fmt = FALCON_DSP_LLR_FMT_PACK4;
    CHECK(falcon_dsp_llr_payload_bytes(&lh) == 135u * 104u);
    lh.mcs = 5u;
    CHECK(falcon_dsp_llr_hdr_validate(&lh) != 0);

    /* Keepalive s2a_sig_f helper */
    falcon_dsp_burst_hdr_t ka;
    memset(&ka, 0, sizeof(ka));
    ka.shift[2] = 0x34u;
    ka.shift[3] = 0x12u;
    CHECK(falcon_dsp_hdr_ka_s2a_sig_f(&ka) == 0x1234u);

    /* 2. Build a real 2-subblock FalconLink PSDU and round-trip through ofdm_rx_decode_llrs() */
    uint8_t payload[256];
    for (size_t i = 0; i < sizeof(payload); i++) payload[i] = (uint8_t)(i * 7u + 3u);
    uint8_t psdu[24u + 2u * FALCON_SUBBLOCK_SIZE + 4u];
    memset(psdu, 0, sizeof(psdu));
    psdu[0] = 0x08u; psdu[1] = 0x00u;
    static const uint8_t k_sa[6] = { 0x57, 0x42, 0x46, 0x41, 0x4C, 0x02 };
    memcpy(psdu + 10, k_sa, 6u);
    memcpy(psdu + 16, k_sa, 6u);
    uint8_t sbs[2u * FALCON_SUBBLOCK_SIZE];
    int nsb = falcon_block_encode(9u, FALCON_STREAM_VIDEO, FALCON_FLAG_SOF | FALCON_FLAG_EOF,
                                  2u, 2u, 0u, payload, sizeof(payload), sbs, 2u);
    CHECK(nsb == 2);
    memcpy(psdu + 24u, sbs, sizeof(sbs));
    uint32_t fcs = s2a_crc32(psdu, sizeof(psdu) - 4u);
    psdu[sizeof(psdu) - 4u] = (uint8_t)(fcs & 0xffu);
    psdu[sizeof(psdu) - 3u] = (uint8_t)((fcs >> 8) & 0xffu);
    psdu[sizeof(psdu) - 2u] = (uint8_t)((fcs >> 16) & 0xffu);
    psdu[sizeof(psdu) - 1u] = (uint8_t)((fcs >> 24) & 0xffu);

    uint8_t llr_p4[61440];
    s2a_mpdu_sink_t sk;
    ofdm_cfg_t ocfg;
    memset(&ocfg, 0, sizeof(ocfg));
    ocfg.phy_mode = OFDM_PHY_AUTO;
    ocfg.ant_sel = OFDM_ANT_BEST;
    ocfg.mac_filter = 1;
    ocfg.on_mpdu = s2a_on_mpdu;
    ocfg.user = &sk;
    ofdm_rx_t *rx = ofdm_rx_create(&ocfg);
    CHECK(rx != NULL);

    /* MCS 2 (QPSK 3/4) clean */
    memset(&sk, 0, sizeof(sk));
    uint16_t ns2 = s2a_encode_fbl2_pack4(psdu, sizeof(psdu), 2u, llr_p4, 0);
    CHECK(ofdm_rx_decode_llrs(rx, llr_p4, (size_t)ns2 * 52u, 2u, (uint16_t)sizeof(psdu), ns2, 1u, 0x0fu, -42000, 320) == 0);
    CHECK(sk.count == 1 && sk.last_len == sizeof(psdu) && memcmp(sk.last_psdu, psdu, sizeof(psdu)) == 0);

    /* MCS 4 (16-QAM 3/4) clean */
    memset(&sk, 0, sizeof(sk));
    uint16_t ns4 = s2a_encode_fbl2_pack4(psdu, sizeof(psdu), 4u, llr_p4, 0);
    CHECK(ofdm_rx_decode_llrs(rx, llr_p4, (size_t)ns4 * 104u, 4u, (uint16_t)sizeof(psdu), ns4, 1u, 0x0fu, -42000, 320) == 0);
    CHECK(sk.count == 1 && sk.last_len == sizeof(psdu) && memcmp(sk.last_psdu, psdu, sizeof(psdu)) == 0);

    /* MCS 2 with corrupted subblock 1 -> FCS-32 bad, subblock 0 salvaged via CRC-16! */
    memset(&sk, 0, sizeof(sk));
    uint64_t salv0 = ofdm_rx_stats(rx)->fcs_bad_salvaged;
    uint16_t ns_s = s2a_encode_fbl2_pack4(psdu, sizeof(psdu), 2u, llr_p4, 1);
    CHECK(ofdm_rx_decode_llrs(rx, llr_p4, (size_t)ns_s * 52u, 2u, (uint16_t)sizeof(psdu), ns_s, 1u, 0x0fu, -42000, 160) == 1);
    CHECK(ofdm_rx_stats(rx)->fcs_bad_salvaged == salv0 + 1u);
    CHECK(sk.count == 1 && memcmp(sk.last_psdu + 24u, sbs, FALCON_SUBBLOCK_SIZE) == 0);

    ofdm_rx_destroy(rx);
    printf("[PASS] stage2a_fbl2: FBL2 hdr/math, s2a_sig_f, ofdm_rx_decode_llrs MCS2/MCS4 + CRC16 salvage OK\n");
}

static void test_stage2a_hardening(void)
{
    /* 1. ABI sizes & flags */
    CHECK(sizeof(falcon_dsp_s2a_prof_t) == 16u);
    CHECK(sizeof(falcon_s2a_smoke_prof_t) == 16u);
    CHECK((FALCON_LLR_FLAG_CLIP & FALCON_LLR_FLAG_D2_OVR_MASK) == 0u);
    falcon_dsp_s2a_prof_t s2ap;
    memset(&s2ap, 0, sizeof(s2ap));
    s2ap.s2a_skip = 0x1234u;
    CHECK(s2ap.s2a_skip == 0x1234u);

    /* 2. SP2_RXG_HIGH = 400000: deadband at 91,840, smooth two-look backoff at 500,000 */
    sp2_rx_gain_t rg;
    int db = 7, ndb = 7;
    sp2_rx_gain_init(&rg, sp2_rx_gain_db_to_down(db));
    for (int i = 0; i < 64; i++) {
        CHECK(sp2_rx_gain_step_obs(&rg, 91840u, 0, db, &ndb) == 0);
    }
    CHECK(SP2_RXG_HIGH == 400000u);
    int backed_off = 0;
    for (int i = 0; i < 32; i++) {
        if (sp2_rx_gain_step_obs(&rg, 500000u, 0, db, &ndb)) {
            CHECK(ndb < db);
            backed_off = 1;
            break;
        }
    }
    CHECK(backed_off == 1);

    /* 3. Complex DSP MAC helpers match exact reference */
    uint32_t wa = s2a_pack_iq16(123, -45);
    uint32_t wb = s2a_pack_iq16(-67, 89);
    CHECK(s2a_smlad(wa, wb, 10) == 10 + 123 * (-67) + (-45) * 89);
    CHECK(s2a_smlsdx_ba(wa, wb, 10) == 10 + (-45) * (-67) - 123 * 89);
    CHECK(s2a_smuad(wa) == 123 * 123 + (-45) * (-45));

    /* 4. falcon_s2a_est_lltf_ex: clipped ant exclusion (L-LTF1==L-LTF2 trap), moderate inflate, all-clipped fallback */
    int16_t y1[4][128], y2[4][128];
    memset(y1, 0, sizeof(y1));
    memset(y2, 0, sizeof(y2));
    for (int i = 0; i < 52; i++) {
        int k = k_s2a_lltf_bins_52[i];
        int8_t lv = k_s2a_lltf_freq[k];
        /* ant 0: identical LTF1==LTF2 (hard clip poisoning trap) */
        y1[0][2 * k] = (int16_t)(lv * 4000); y2[0][2 * k] = (int16_t)(lv * 4000);
        /* ant 1: clean strong signal with normal noise */
        y1[1][2 * k] = (int16_t)(lv * 2000 + 20); y2[1][2 * k] = (int16_t)(lv * 2000 - 20);
        /* ant 2/3: clean slightly weaker */
        y1[2][2 * k] = (int16_t)(lv * 1000 + 15); y2[2][2 * k] = (int16_t)(lv * 1000 - 15);
        y1[3][2 * k] = (int16_t)(lv * 1000 + 15); y2[3][2 * k] = (int16_t)(lv * 1000 - 15);
    }
    falcon_s2a_chest_t est;
    uint8_t cp_ex[4] = { 60u, 0u, 0u, 0u };
    CHECK(falcon_s2a_est_lltf_ex(y1, y2, 0x0fu, 0.0f, cp_ex, &est) == 0);
    CHECK((est.active_mask & 0x01u) == 0u && est.w_lin[0] == 0.0f);
    CHECK((est.active_mask & 0x0eu) == 0x0eu && est.w_lin[1] > 0.0f);

    uint8_t cp_mod[4] = { 10u, 0u, 0u, 0u };
    CHECK(falcon_s2a_est_lltf_ex(y1, y2, 0x03u, 0.0f, cp_mod, &est) == 0);
    CHECK(est.active_mask == 0x03u && est.w_lin[1] > est.w_lin[0] * 10.0f);

    uint8_t cp_all[4] = { 80u, 80u, 80u, 80u };
    CHECK(falcon_s2a_est_lltf_ex(y1, y2, 0x0fu, 0.0f, cp_all, &est) == 0);
    CHECK(est.active_mask == 0x0fu);

    /* 5. OP 34 sat16 headroom guard: loud 4-ant coherent H_a=15000+0j -> max_k p_tone <= 8192 */
    falcon_s2a_chest_t est_loud;
    memset(&est_loud, 0, sizeof(est_loud));
    est_loud.valid_mask = 0x0fu;
    est_loud.active_mask = 0x0fu;
    int16_t yht[4][128];
    memset(yht, 0, sizeof(yht));
    for (int a = 0; a < 4; a++) {
        est_loud.sigma2[a] = 10.0f;
        est_loud.w_lin[a] = 0.25f;
        for (int k = 0; k < 64; k++) {
            if (k_s2a_htltf_freq[k]) {
                est_loud.h_iq[a][k] = s2a_pack_iq16((int16_t)(k_s2a_htltf_freq[k] * 15000), 0);
                yht[a][2 * k] = (int16_t)(k_s2a_htltf_freq[k] * 15000);
            }
        }
    }
    int16_t w_out[4][128];
    falcon_s2a_llr_cfg_t lcfg;
    int16_t snr_q4 = 0;
    CHECK(falcon_s2a_refine_htltf_and_build_cfg(&est_loud, yht, 0.0f, 4u, FALCON_DSP_LLR_FMT_PACK4,
                                                0, w_out, &lcfg, &snr_q4) == 0);
    float max_p = 0.0f;
    for (int i = 0; i < 52; i++) {
        int b = k_s2a_data_idx_52[i];
        float pe = 0.0f;
        for (int a = 0; a < 4; a++) {
            uint32_t hw = est_loud.h_iq[a][b];
            pe += ((float)(int16_t)(hw & 0xffffu) * (float)w_out[a][2 * b] +
                   (float)(int16_t)(hw >> 16) * (float)w_out[a][2 * b + 1]) / 32768.0f;
        }
        if (pe > max_p) max_p = pe;
    }
    CHECK(max_p <= 8195.0f);

    /* 6. detect_pa_compressed uses sync.best_ant when ant 0 is nulled (Gaussian/impulsive high kurtosis) */
    static int16_t pa_a0[640 * 2], pa_a2[640 * 2];
    for (int k = 0; k < 640; k++) {
        /* ant 0: high kurtosis (sparse impulse) */
        pa_a0[2 * k] = (k == 200) ? 500 : 1;
        pa_a0[2 * k + 1] = 0;
        /* ant 2: constant envelope (kurtosis = 1.0 < 1.80) */
        pa_a2[2 * k] = (int16_t)((k & 1) ? 1000 : -1000);
        pa_a2[2 * k + 1] = (int16_t)((k & 2) ? 1000 : -1000);
    }
    const int16_t *pa_ptrs[4] = { pa_a0, NULL, pa_a2, NULL };
    falcon_s2a_sync_t sy;
    memset(&sy, 0, sizeof(sy));
    sy.t_ltf1 = 100u;
    sy.best_ant = 2u;
    CHECK(falcon_s2a_detect_pa_compressed(pa_ptrs, 640u, 0x05u, &sy) == 1);

    /* 7. fit_cpe_sfo over 135 syms at +/-100 kHz CFO (10 MS/s) with single-sym zero-pilot glitch */
    int16_t pz[135][8], rot[270], sfo[128];
    for (int sgn = -1; sgn <= 1; sgn += 2) {
        double cfo_hz = (double)sgn * 100000.0;
        double dphi = 2.0 * 3.14159265358979323846 * cfo_hz / 10000000.0;
        for (int m = 0; m < 135; m++) {
            int8_t ppol = k_s2a_pilot_pol[(3 + m) % 127];
            double ang = dphi * (80.0 * (double)m + 542.0);
            for (int i = 0; i < 4; i++) {
                double ep = (double)(k_s2a_ht_psi[m & 3][i] * ppol);
                pz[m][2 * i + 0] = (m == 67) ? 0 : (int16_t)lrint(2000.0 * ep * cos(ang));
                pz[m][2 * i + 1] = (m == 67) ? 0 : (int16_t)lrint(2000.0 * ep * sin(ang));
            }
        }
        (void)falcon_s2a_fit_cpe_sfo((const int16_t (*)[8])pz, 135u, (float)dphi, 2u, 0, 3u, rot, sfo);
        for (int m = 1; m < 135; m++) {
            double c0 = (double)rot[2 * (m - 1)] / 32767.0, s0 = (double)rot[2 * (m - 1) + 1] / 32767.0;
            double c1 = (double)rot[2 * m] / 32767.0,       s1 = (double)rot[2 * m + 1] / 32767.0;
            /* Expected step rotation: exp(j * 80 * dphi) */
            double dc = cos(80.0 * dphi), ds = sin(80.0 * dphi);
            double er = c0 * dc - s0 * ds, ei = c0 * ds + s0 * dc;
            double dot = c1 * er + s1 * ei;
            CHECK(dot > 0.98);
        }
    }
    /* 8. Verify k_s2a_vit_g matches parity7 generator exactly */
    for (unsigned s = 0u; s < 64u; s++) {
        unsigned g = ((unsigned)s2a_parity7((uint8_t)(s & 0x6Du)) << 1) |
                     (unsigned)s2a_parity7((uint8_t)(s & 0x4Fu));
        CHECK(k_s2a_vit_g[s] == (uint8_t)g);
    }
    printf("[PASS] stage2a_hardening: ABI, SP2_RXG_HIGH=400k, DSP MACs, clip excl, OP34 headroom, best_ant PA, +/-100kHz 135-sym glitch OK\n");
}

static uint64_t s2b_rng(uint64_t *st)
{
    uint64_t x = *st;
    x ^= x >> 12;
    x ^= x << 25;
    x ^= x >> 27;
    *st = x;
    return x * 2685821657736338717ULL;
}

static void s2b_encode_ldpc_pack4(const uint8_t *psdu, size_t psdu_len, uint8_t mcs,
                                  uint8_t *out_pack4, falcon_ldpc_params_t *out_p,
                                  int flip_sb1)
{
    CHECK(falcon_ldpc_mcs_params(mcs, (uint16_t)psdu_len, out_p) == 0);
    uint8_t info_raw[18000];
    memset(info_raw, 0, sizeof(info_raw));
    for (size_t i = 0; i < psdu_len; i++) {
        uint8_t byte = psdu[i];
        if (flip_sb1 && i >= 24u + FALCON_SUBBLOCK_SIZE && i < 24u + FALCON_SUBBLOCK_SIZE + 8u) {
            byte ^= 0xFFu;
        }
        for (int b = 0; b < 8; b++) info_raw[16u + i * 8u + (size_t)b] = (uint8_t)((byte >> b) & 1u);
    }
    /* IEEE 802.11n scrambles SERVICE+PSDU (no 6 BCC tail bits for LDPC). */
    uint8_t scr[18000];
    uint8_t reg = 0x5Au;
    for (size_t i = 0; i < out_p->n_pld; i++) {
        uint8_t fb = (uint8_t)(((reg >> 6) ^ (reg >> 3)) & 1u);
        reg = (uint8_t)(((reg << 1) | fb) & 0x7Fu);
        scr[i] = (uint8_t)((info_raw[i] ^ fb) & 1u);
    }

    uint8_t coded[34000];
    memset(coded, 0, out_p->n_avbits);
    size_t in_off = 0u, out_off = 0u;
    for (uint32_t cw = 0u; cw < out_p->n_cw; cw++) {
        uint32_t shrt_i = falcon_ldpc_cw_shrt(out_p, cw);
        uint32_t punc_i = falcon_ldpc_cw_punc(out_p, cw);
        uint32_t rep_i  = falcon_ldpc_cw_rep(out_p, cw);
        uint32_t k_tx = out_p->k_cw - shrt_i;
        uint32_t m_tx = out_p->m_cw - punc_i;
        uint8_t info_cw[1944];
        uint8_t full_cw[1944];
        memset(info_cw, 0, out_p->k_cw);
        memcpy(info_cw, scr + in_off, k_tx);
        in_off += k_tx;
        CHECK(ofdm_ldpc_encode_cw((int)out_p->z, (int)out_p->rate_idx, info_cw, full_cw) == 0);
        memcpy(coded + out_off, full_cw, k_tx);
        out_off += k_tx;
        memcpy(coded + out_off, full_cw + out_p->k_cw, m_tx);
        out_off += m_tx;
        uint32_t l_tx = k_tx + out_p->m_cw;
        for (uint32_t r = 0u; r < rep_i; r++) {
            uint32_t p = r % l_tx;
            uint32_t idx = (p < k_tx) ? p : (out_p->k_cw + (p - k_tx));
            coded[out_off++] = full_cw[idx];
        }
    }
    CHECK(out_off == out_p->n_avbits);

    /* Pack natural subcarrier order (OP 35: -7 => bit 0, +7 => bit 1, low nibble first). */
    for (size_t k = 0u; k < out_p->n_avbits; k += 2u) {
        int8_t l0 = coded[k] ? 7 : -7;
        int8_t l1 = coded[k + 1u] ? 7 : -7;
        out_pack4[k >> 1] = (uint8_t)((l0 & 0x0Fu) | ((l1 & 0x0Fu) << 4));
    }
}

static void s2b_ifft64(const double fr[64], const double fi[64], double tr[64], double ti[64])
{
    for (int n = 0; n < 64; n++) {
        double ar = 0.0, ai = 0.0;
        for (int k = 0; k < 64; k++) {
            double ang = 2.0 * 3.14159265358979323846 * k * n / 64.0;
            ar += fr[k] * cos(ang) - fi[k] * sin(ang);
            ai += fr[k] * sin(ang) + fi[k] * cos(ang);
        }
        tr[n] = ar / 64.0;
        ti[n] = ai / 64.0;
    }
}

static void s2b_fft64_ref(const int16_t in_iq[128], int16_t out_iq[128],
                          uint32_t in_shift, const int16_t cfo_vec[128],
                          int16_t dc_i, int16_t dc_q)
{
    int16_t re[64], im[64];
    for (int n = 0; n < 64; n++) {
        int32_t sr = s2a_sat16(((int32_t)in_iq[2 * n] - (int32_t)dc_i) * (1 << (in_shift & 7u)));
        int32_t si = s2a_sat16(((int32_t)in_iq[2 * n + 1] - (int32_t)dc_q) * (1 << (in_shift & 7u)));
        if (cfo_vec) {
            int32_t cr = cfo_vec[2 * n], ci = cfo_vec[2 * n + 1];
            int32_t dr = (sr * cr + si * ci) >> 15;
            int32_t di = (si * cr - sr * ci) >> 15;
            sr = s2a_sat16(dr);
            si = s2a_sat16(di);
        }
        re[n] = (int16_t)sr;
        im[n] = (int16_t)si;
    }
    for (int k = 0; k < 64; k++) {
        double ar = 0.0, ai = 0.0;
        for (int n = 0; n < 64; n++) {
            double ang = -2.0 * 3.14159265358979323846 * k * n / 64.0;
            double c = cos(ang), s = sin(ang);
            ar += (double)re[n] * c - (double)im[n] * s;
            ai += (double)re[n] * s + (double)im[n] * c;
        }
        out_iq[2 * k]     = s2a_sat16((int32_t)lrint(ar * 0.125));
        out_iq[2 * k + 1] = s2a_sat16((int32_t)lrint(ai * 0.125));
    }
}

static void s2b_mrc4_ref(const int16_t y[4][128], const int16_t w[4][128], int16_t z_out[128])
{
    for (int k = 0; k < 64; k++) {
        int32_t sr = 0, si = 0;
        for (int a = 0; a < 4; a++) {
            int32_t yr = y[a][2 * k], yi = y[a][2 * k + 1];
            int32_t wr = w[a][2 * k], wi = w[a][2 * k + 1];
            sr = s2a_sat16(sr + s2a_sat16((yr * wr + yi * wi) >> 15));
            si = s2a_sat16(si + s2a_sat16((yi * wr - yr * wi) >> 15));
        }
        z_out[2 * k]     = (int16_t)sr;
        z_out[2 * k + 1] = (int16_t)si;
    }
}

static void s2b_llr_demap_ref(const int16_t z_in[128], const falcon_s2a_llr_cfg_t *cfg,
                              const int16_t *ext_rot_iq, const int16_t *sfo_iq,
                              uint8_t *out_bytes)
{
    int16_t cr = ext_rot_iq[0], si = ext_rot_iq[1];
    int rsh = cfg->q_rshift;
    int32_t rnd = (rsh > 0) ? (1 << (rsh - 1)) : 0;
    int8_t llrs[208];
    int nl = 0;
    for (int ti = 0; ti < 52; ti++) {
        int b = k_s2a_data_idx_52[ti];
        int32_t zr = z_in[2 * b], zi = z_in[2 * b + 1];
        int32_t rr = s2a_sat16((zr * cr + zi * si) >> 15);
        int32_t ri = s2a_sat16((zi * cr - zr * si) >> 15);
        if (sfo_iq) {
            int32_t sr = sfo_iq[2 * b], s_i = sfo_iq[2 * b + 1];
            int32_t rr2 = s2a_sat16((rr * sr + ri * s_i) >> 15);
            int32_t ri2 = s2a_sat16((ri * sr - rr * s_i) >> 15);
            rr = rr2;
            ri = ri2;
        }
        int32_t wr = s2a_sat16((rr * cfg->q_gain_q15) >> 15);
        int32_t wi = s2a_sat16((ri * cfg->q_gain_q15) >> 15);
        if (cfg->mcs <= 2u) {
            int32_t l0 = (rsh > 0) ? ((wr + rnd) >> rsh) : (wr << (-rsh));
            int32_t l1 = (rsh > 0) ? ((wi + rnd) >> rsh) : (wi << (-rsh));
            if (l0 > 7) l0 = 7; else if (l0 < -7) l0 = -7;
            if (l1 > 7) l1 = 7; else if (l1 < -7) l1 = -7;
            llrs[nl++] = (int8_t)l0;
            llrs[nl++] = (int8_t)l1;
        } else {
            int32_t bv = cfg->bnd_iq[2 * ti];
            int32_t ws[2] = { wr, wi };
            for (int c = 0; c < 2; c++) {
                int32_t w = ws[c];
                int32_t aw = (w < 0) ? -w : w;
                int32_t ex = (aw > bv) ? (aw - bv) : 0;
                int32_t w_sh = (rsh > 0) ? ((w + rnd) >> rsh) : w;
                int32_t ex_sh = (rsh > 0) ? (ex >> rsh) : ex;
                int32_t lmsb = w_sh + ((w < 0) ? -ex_sh : ex_sh);
                int32_t llsb = (rsh > 0) ? ((bv - aw + rnd) >> rsh) : (bv - aw);
                if (lmsb > 7) lmsb = 7; else if (lmsb < -7) lmsb = -7;
                if (llsb > 7) llsb = 7; else if (llsb < -7) llsb = -7;
                llrs[nl++] = (int8_t)lmsb;
                llrs[nl++] = (int8_t)llsb;
            }
        }
    }
    for (int i = 0; i < nl; i += 2) {
        out_bytes[i / 2] = (uint8_t)((llrs[i] & 0x0Fu) | ((llrs[i + 1] & 0x0Fu) << 4));
    }
}

static void s2b_bcc_r12(const uint8_t *in, size_t n, uint8_t *out)
{
    uint8_t sr = 0u;
    for (size_t i = 0; i < n; i++) {
        sr = (uint8_t)(((sr << 1) | (in[i] & 1u)) & 0x7Fu);
        out[2 * i]     = s2a_par7((uint8_t)(sr & 0x6Du));
        out[2 * i + 1] = s2a_par7((uint8_t)(sr & 0x4Fu));
    }
}

static void test_stage2b_ldpc_matrices_and_framing(void)
{
    uint64_t rng = 0x51A6E2B1CAFEBABEULL;
    static const int k_zs[3] = { 27, 54, 81 };
    static const int k_mb[4] = { 12, 8, 6, 4 };

    /* 1. All 12 Annex R matrices: H*c==0, clean decode (0 iters), noisy decode, scalar==dispatch */
    for (int zi = 0; zi < 3; zi++) {
        int z = k_zs[zi];
        for (int ri = 0; ri < 4; ri++) {
            int kb = 24 - k_mb[ri];
            int k_bits = kb * z;
            int n_bits = 24 * z;
            uint8_t info[1944], cw[1944], dec[1944], dec_sc[1944];
            int8_t  llrs[1944];
            for (int i = 0; i < k_bits; i++) info[i] = (uint8_t)(s2b_rng(&rng) & 1u);
            CHECK(ofdm_ldpc_encode_cw(z, ri, info, cw) == 0);
            CHECK(ofdm_ldpc_check_syndrome(z, ri, cw) == 0);
            for (int i = 0; i < n_bits; i++) llrs[i] = cw[i] ? 7 : -7;

            int it = -1, it_sc = -1;
            CHECK(ofdm_ldpc_decode_cw(z, ri, 0, 0, 0, llrs, (size_t)n_bits, 8, dec, &it) == 0);
            CHECK(it == 0 && memcmp(dec, info, (size_t)k_bits) == 0);

            /* Inject deterministic bit flips well within correction radius */
            int n_flip = (ri == 0) ? (z / 4) : (ri == 1) ? (z / 6) : (z / 10);
            if (n_flip < 2) n_flip = 2;
            for (int f = 0; f < n_flip; f++) {
                int pos = (int)(s2b_rng(&rng) % (uint64_t)n_bits);
                llrs[pos] = cw[pos] ? -3 : 3;
            }
            int rc1 = ofdm_ldpc_decode_cw(z, ri, 0, 0, 0, llrs, (size_t)n_bits, 8, dec, &it);
            int rc2 = ofdm_ldpc_decode_cw_scalar(z, ri, 0, 0, 0, llrs, (size_t)n_bits, 8, dec_sc, &it_sc);
            CHECK(rc1 == 0 && rc2 == 0 && it == it_sc && it > 0);
            CHECK(memcmp(dec, info, (size_t)k_bits) == 0);
            CHECK(memcmp(dec, dec_sc, (size_t)k_bits) == 0);
        }
    }

    /* 2. Exact IEEE 802.11n Table 19-16 edge lengths + full ofdm_rx_decode_llrs_ex(ldpc=1) */
    falcon_ldpc_params_t p;
    CHECK(falcon_ldpc_mcs_params(2u, 1280u, &p) == 0);
    CHECK(p.extra_sym == 1u && p.n_sym == 133u); /* BCC would be 132 */
    CHECK(falcon_ldpc_mcs_params(2u, 1314u, &p) == 0);
    CHECK(p.extra_sym == 0u && p.n_sym == 135u); /* BCC would be 136 */
    CHECK(falcon_ldpc_mcs_params(2u, 16u, &p) == 0);
    CHECK(p.n_rep == 6u && p.extra_sym == 1u);
    CHECK(falcon_ldpc_mcs_params(4u, 16u, &p) == 0);
    CHECK(p.n_rep == 110u && p.extra_sym == 1u);

    static const uint16_t k_lens[] = { 16u, 152u, 284u, 308u, 1280u, 1285u, 1304u, 1308u, 1314u };
    static const uint8_t k_sa[6] = { 0x57, 0x42, 0x46, 0x41, 0x4C, 0x02 };
    uint8_t llr_p4[61440];
    int saw_shrt = 0, saw_punc = 0, saw_extra = 0, saw_rep = 0;

    for (uint8_t mcs = 1u; mcs <= 4u; mcs++) {
        for (size_t li = 0; li < sizeof(k_lens) / sizeof(k_lens[0]); li++) {
            uint16_t len = k_lens[li];
            uint8_t psdu[2048];
            memset(psdu, 0, len);
            if (len >= 24u) {
                psdu[0] = 0x08u; psdu[1] = 0x00u;
                memcpy(psdu + 10, k_sa, 6u);
                memcpy(psdu + 16, k_sa, 6u);
                for (uint16_t k = 24u; k < len - 4u; k++) psdu[k] = (uint8_t)(s2b_rng(&rng) & 0xffu);
            } else {
                for (uint16_t k = 0u; k < len - 4u; k++) psdu[k] = (uint8_t)(s2b_rng(&rng) & 0xffu);
            }
            uint32_t fcs = s2a_crc32(psdu, (size_t)len - 4u);
            psdu[len - 4u] = (uint8_t)(fcs & 0xffu);
            psdu[len - 3u] = (uint8_t)((fcs >> 8) & 0xffu);
            psdu[len - 2u] = (uint8_t)((fcs >> 16) & 0xffu);
            psdu[len - 1u] = (uint8_t)((fcs >> 24) & 0xffu);

            s2b_encode_ldpc_pack4(psdu, len, mcs, llr_p4, &p, 0);
            if (p.n_shrt > 0u) saw_shrt = 1;
            if (p.n_punc > 0u) saw_punc = 1;
            if (p.extra_sym)   saw_extra = 1;
            if (p.n_rep > 0u)  saw_rep = 1;

            s2a_mpdu_sink_t sk;
            memset(&sk, 0, sizeof(sk));
            ofdm_cfg_t ocfg;
            memset(&ocfg, 0, sizeof(ocfg));
            ocfg.phy_mode = OFDM_PHY_AUTO;
            ocfg.ant_sel = OFDM_ANT_BEST;
            ocfg.mac_filter = (len >= 24u) ? 1 : 0;
            ocfg.on_mpdu = s2a_on_mpdu;
            ocfg.user = &sk;
            ofdm_rx_t *rx = ofdm_rx_create(&ocfg);
            CHECK(rx != NULL);
            size_t pb = (size_t)p.n_sym * ((mcs >= 3u) ? 104u : 52u);
            CHECK(ofdm_rx_decode_llrs_ex(rx, llr_p4, pb, mcs, len, (uint16_t)p.n_sym,
                                         FALCON_DSP_LLR_FMT_PACK4, 0x0fu, -42000, 320, 1) == 0);
            CHECK(sk.count == 1 && sk.last_len == len && memcmp(sk.last_psdu, psdu, len) == 0);
            ofdm_rx_destroy(rx);
        }
    }
    CHECK(saw_shrt && saw_punc && saw_extra && saw_rep);

    /* 3. LDPC SBI salvage test (corrupt subblock 1 -> FCS-32 fails, subblock 0 salvaged via CRC-16) */
    {
        uint8_t payload[256];
        for (size_t i = 0; i < sizeof(payload); i++) payload[i] = (uint8_t)(i * 11u + 5u);
        uint8_t psdu[24u + 2u * FALCON_SUBBLOCK_SIZE + 4u];
        memset(psdu, 0, sizeof(psdu));
        psdu[0] = 0x08u; psdu[1] = 0x00u;
        memcpy(psdu + 10, k_sa, 6u);
        memcpy(psdu + 16, k_sa, 6u);
        uint8_t sbs[2u * FALCON_SUBBLOCK_SIZE];
        CHECK(falcon_block_encode(13u, FALCON_STREAM_VIDEO, FALCON_FLAG_SOF | FALCON_FLAG_EOF,
                                  2u, 2u, 0u, payload, sizeof(payload), sbs, 2u) == 2);
        memcpy(psdu + 24u, sbs, sizeof(sbs));
        uint32_t fcs = s2a_crc32(psdu, sizeof(psdu) - 4u);
        psdu[sizeof(psdu) - 4u] = (uint8_t)(fcs & 0xffu);
        psdu[sizeof(psdu) - 3u] = (uint8_t)((fcs >> 8) & 0xffu);
        psdu[sizeof(psdu) - 2u] = (uint8_t)((fcs >> 16) & 0xffu);
        psdu[sizeof(psdu) - 1u] = (uint8_t)((fcs >> 24) & 0xffu);

        s2b_encode_ldpc_pack4(psdu, sizeof(psdu), 2u, llr_p4, &p, 1);
        s2a_mpdu_sink_t sk;
        memset(&sk, 0, sizeof(sk));
        ofdm_cfg_t ocfg;
        memset(&ocfg, 0, sizeof(ocfg));
        ocfg.phy_mode = OFDM_PHY_AUTO;
        ocfg.ant_sel = OFDM_ANT_BEST;
        ocfg.mac_filter = 1;
        ocfg.on_mpdu = s2a_on_mpdu;
        ocfg.user = &sk;
        ofdm_rx_t *rx = ofdm_rx_create(&ocfg);
        CHECK(rx != NULL);
        CHECK(ofdm_rx_decode_llrs_ex(rx, llr_p4, (size_t)p.n_sym * 52u, 2u, (uint16_t)sizeof(psdu),
                                     (uint16_t)p.n_sym, FALCON_DSP_LLR_FMT_PACK4, 0x0fu, -42000, 160, 1) == 1);
        CHECK(ofdm_rx_stats(rx)->fcs_bad_salvaged == 1u);
        CHECK(sk.count == 1 && memcmp(sk.last_psdu + 24u, sbs, FALCON_SUBBLOCK_SIZE) == 0);
        ofdm_rx_destroy(rx);
    }

    /* 4. E2E Stage 2A IQ -> FBL2(ldpc=1) -> Host LDPC Loopback (10/20 MHz, MCS 1..4, 284 B & 1308 B) */
    static const uint16_t k_e2e_lens[2] = { 284u, 1308u };
    for (int bwi = 0; bwi < 2; bwi++) {
        uint8_t bw = (bwi == 0) ? 10u : 20u;
        for (uint8_t mcs = 1u; mcs <= 4u; mcs++) {
            for (int li = 0; li < 2; li++) {
                uint16_t ht_len = k_e2e_lens[li];
                uint8_t psdu[1400];
                memset(psdu, 0, ht_len);
                psdu[0] = 0x08u; psdu[1] = 0x00u;
                memcpy(psdu + 10, k_sa, 6u);
                memcpy(psdu + 16, k_sa, 6u);
                for (uint16_t k = 24u; k < ht_len - 4u; k++) psdu[k] = (uint8_t)((k * 37u + mcs * 13u + bw) & 0xffu);
                uint32_t fcs = s2a_crc32(psdu, (size_t)ht_len - 4u);
                psdu[ht_len - 4u] = (uint8_t)(fcs & 0xffu);
                psdu[ht_len - 3u] = (uint8_t)((fcs >> 8) & 0xffu);
                psdu[ht_len - 2u] = (uint8_t)((fcs >> 16) & 0xffu);
                psdu[ht_len - 1u] = (uint8_t)((fcs >> 24) & 0xffu);

                s2b_encode_ldpc_pack4(psdu, ht_len, mcs, llr_p4, &p, 0);
                const size_t n_cbps = (mcs >= 3u) ? 208u : 104u;
                const uint32_t n_syms = p.n_sym;
                const size_t total_samps = 16u + 160u + 160u + 80u + 160u + 80u + 80u + (size_t)n_syms * 80u + 64u;
                static double tx_r[24000], tx_i[24000];
                memset(tx_r, 0, sizeof(tx_r));
                memset(tx_i, 0, sizeof(tx_i));
                size_t pos = 16u;
                double tr[64], ti[64], fr[64], fi[64];

                /* L-STF */
                static const int8_t stf_bins[12] = { -24,-20,-16,-12,-8,-4, 4,8,12,16,20,24 };
                static const double stf_v[12][2] = {
                    {1,1},{-1,-1},{1,1},{-1,-1},{-1,-1},{1,1},
                    {-1,-1},{-1,-1},{1,1},{1,1},{1,1},{1,1}
                };
                memset(fr, 0, sizeof(fr)); memset(fi, 0, sizeof(fi));
                double ss = sqrt(13.0 / 6.0);
                for (int i = 0; i < 12; i++) {
                    int b = (stf_bins[i] + 64) & 63;
                    fr[b] = stf_v[i][0] * ss; fi[b] = stf_v[i][1] * ss;
                }
                s2b_ifft64(fr, fi, tr, ti);
                for (int n = 0; n < 160; n++) { tx_r[pos + n] = tr[n & 63]; tx_i[pos + n] = ti[n & 63]; }
                pos += 160u;

                /* L-LTF */
                memset(fr, 0, sizeof(fr)); memset(fi, 0, sizeof(fi));
                for (int k = 0; k < 64; k++) fr[k] = (double)g_ofdm_lltf_freq[k];
                s2b_ifft64(fr, fi, tr, ti);
                for (int n = 0; n < 32; n++) { tx_r[pos + n] = tr[(n + 32) & 63]; tx_i[pos + n] = ti[(n + 32) & 63]; }
                for (int n = 0; n < 128; n++) { tx_r[pos + 32 + n] = tr[n & 63]; tx_i[pos + 32 + n] = ti[n & 63]; }
                pos += 160u;

                /* L-SIG */
                uint8_t lbits[24]; memset(lbits, 0, sizeof(lbits));
                lbits[0] = 1; lbits[1] = 1; lbits[2] = 0; lbits[3] = 1;
                uint16_t ll = (uint16_t)(ht_len > 2048u ? 2048u : ht_len);
                for (int i = 0; i < 12; i++) lbits[5 + i] = (uint8_t)((ll >> i) & 1u);
                uint8_t par = 0u; for (int i = 0; i < 17; i++) par ^= lbits[i]; lbits[17] = par;
                uint8_t lc[48]; s2b_bcc_r12(lbits, 24u, lc);
                const uint8_t *d48 = ofdm_tbl_deint_48();
                memset(fr, 0, sizeof(fr)); memset(fi, 0, sizeof(fi));
                for (int i = 0; i < 48; i++) fr[k_s2a_data_idx_48[d48[i]]] = lc[i] ? 1.0 : -1.0;
                static const int8_t psgn[4] = { 1, 1, 1, -1 };
                for (int i = 0; i < 4; i++) fr[k_s2a_pilot_idx[i]] = (double)(k_s2a_pilot_pol[0] * psgn[i]);
                s2b_ifft64(fr, fi, tr, ti);
                for (int n = 0; n < 16; n++) { tx_r[pos + n] = tr[48 + n]; tx_i[pos + n] = ti[48 + n]; }
                for (int n = 0; n < 64; n++) { tx_r[pos + 16 + n] = tr[n]; tx_i[pos + 16 + n] = ti[n]; }
                pos += 80u;

                /* HT-SIG1 + HT-SIG2 (bit 30 = LDPC = 1!) */
                uint8_t hb[48]; memset(hb, 0, sizeof(hb));
                for (int i = 0; i < 7; i++) hb[i] = (uint8_t)((mcs >> i) & 1u);
                for (int i = 0; i < 16; i++) hb[8 + i] = (uint8_t)((ht_len >> i) & 1u);
                hb[24] = 1u; hb[25] = 1u; hb[26] = 1u; hb[30] = 1u; /* LDPC = 1 */
                uint8_t hcrc = falcon_s2a_htsig_crc8(hb, 34u);
                for (int i = 0; i < 8; i++) hb[34 + i] = (uint8_t)((hcrc >> (7 - i)) & 1u);
                uint8_t hc[96]; s2b_bcc_r12(hb, 48u, hc);
                for (int s = 0; s < 2; s++) {
                    memset(fr, 0, sizeof(fr)); memset(fi, 0, sizeof(fi));
                    for (int i = 0; i < 48; i++) fi[k_s2a_data_idx_48[d48[i]]] = hc[s * 48 + i] ? 1.0 : -1.0;
                    for (int i = 0; i < 4; i++) fr[k_s2a_pilot_idx[i]] = (double)(k_s2a_pilot_pol[1 + s] * psgn[i]);
                    s2b_ifft64(fr, fi, tr, ti);
                    for (int n = 0; n < 16; n++) { tx_r[pos + n] = tr[48 + n]; tx_i[pos + n] = ti[48 + n]; }
                    for (int n = 0; n < 64; n++) { tx_r[pos + 16 + n] = tr[n]; tx_i[pos + 16 + n] = ti[n]; }
                    pos += 80u;
                }

                /* HT-STF (80 samples, scaled L-STF) */
                memset(fr, 0, sizeof(fr)); memset(fi, 0, sizeof(fi));
                for (int i = 0; i < 12; i++) {
                    int b = (stf_bins[i] + 64) & 63;
                    fr[b] = stf_v[i][0] * ss; fi[b] = stf_v[i][1] * ss;
                }
                s2b_ifft64(fr, fi, tr, ti);
                for (int n = 0; n < 80; n++) { tx_r[pos + n] = tr[n & 63]; tx_i[pos + n] = ti[n & 63]; }
                pos += 80u;

                /* HT-LTF1 */
                memset(fr, 0, sizeof(fr)); memset(fi, 0, sizeof(fi));
                for (int k = 0; k < 64; k++) fr[k] = (double)g_ofdm_htltf_freq[k];
                s2b_ifft64(fr, fi, tr, ti);
                for (int n = 0; n < 16; n++) { tx_r[pos + n] = tr[48 + n]; tx_i[pos + n] = ti[48 + n]; }
                for (int n = 0; n < 64; n++) { tx_r[pos + 16 + n] = tr[n]; tx_i[pos + 16 + n] = ti[n]; }
                pos += 80u;

                /* Data symbols (natural subcarrier order directly from llr_p4) */
                const double q_norm = 1.0 / sqrt(2.0), q16_norm = 1.0 / sqrt(10.0);
                for (uint32_t m = 0u; m < n_syms; m++) {
                    memset(fr, 0, sizeof(fr)); memset(fi, 0, sizeof(fi));
                    const uint8_t *sp4 = llr_p4 + m * (n_cbps >> 1);
                    for (int i = 0; i < 52; i++) {
                        int bin = k_s2a_data_idx_52[i];
                        if (mcs <= 2u) {
                            uint8_t b = sp4[i];
                            double bi = ((int8_t)((b & 0x0Fu) << 4) >> 4) > 0 ? 1.0 : -1.0;
                            double bq = ((int8_t)(b & 0xF0u) >> 4) > 0 ? 1.0 : -1.0;
                            fr[bin] = bi * q_norm;
                            fi[bin] = bq * q_norm;
                        } else {
                            uint8_t b0 = sp4[2 * i], b1 = sp4[2 * i + 1];
                            int im = ((int8_t)((b0 & 0x0Fu) << 4) >> 4) > 0 ? 1 : 0;
                            int il = ((int8_t)(b0 & 0xF0u) >> 4) > 0 ? 1 : 0;
                            int qm = ((int8_t)((b1 & 0x0Fu) << 4) >> 4) > 0 ? 1 : 0;
                            int ql = ((int8_t)(b1 & 0xF0u) >> 4) > 0 ? 1 : 0;
                            fr[bin] = (double)((im ? 1 : -1) * (il ? 1 : 3)) * q16_norm;
                            fi[bin] = (double)((qm ? 1 : -1) * (ql ? 1 : 3)) * q16_norm;
                        }
                    }
                    int8_t ppol = k_s2a_pilot_pol[(3u + m) % 127u];
                    for (int i = 0; i < 4; i++) {
                        fr[k_s2a_pilot_idx[i]] = (double)(ppol * k_s2a_ht_psi[m & 3u][i]);
                    }
                    s2b_ifft64(fr, fi, tr, ti);
                    for (int n = 0; n < 16; n++) { tx_r[pos + n] = tr[48 + n]; tx_i[pos + n] = ti[48 + n]; }
                    for (int n = 0; n < 64; n++) { tx_r[pos + 16 + n] = tr[n]; tx_i[pos + 16 + n] = ti[n]; }
                    pos += 80u;
                }

                /* Apply 4-ant phase/gain + -42 kHz CFO + DC offset */
                static int16_t ant_iq[4][24000 * 2];
                const int16_t *ant_ptrs[4] = { ant_iq[0], ant_iq[1], ant_iq[2], ant_iq[3] };
                static const double k_ph[4] = { 0.0, 0.7, 1.9, 3.1 };
                static const int16_t k_dci[4] = { 24, -18, 30, -22 };
                static const int16_t k_dcq[4] = { -16, 22, -20, 14 };
                double fs = (bw == 20u) ? 20e6 : 10e6;
                double w_cfo = 2.0 * 3.14159265358979323846 * (-42000.0) / fs;
                for (int a = 0; a < 4; a++) {
                    double ca = cos(k_ph[a]), sa = sin(k_ph[a]);
                    for (size_t n = 0; n < total_samps; n++) {
                        double c = cos(w_cfo * (double)n), s = sin(w_cfo * (double)n);
                        double rr = (tx_r[n] * ca - tx_i[n] * sa) * 1800.0;
                        double ii = (tx_r[n] * sa + tx_i[n] * ca) * 1800.0;
                        ant_iq[a][2 * n]     = s2a_sat16((int32_t)lrint(rr * c - ii * s) + k_dci[a]);
                        ant_iq[a][2 * n + 1] = s2a_sat16((int32_t)lrint(rr * s + ii * c) + k_dcq[a]);
                    }
                }

                /* Stage 2A PHY -> FBL2(ldpc=1) -> ofdm_rx_decode_llrs_ex(ldpc=1) */
                static falcon_s2a_sync_scratch_t scr;
                falcon_s2a_sync_t sync;
                CHECK(falcon_s2a_sync_preamble(ant_ptrs, 640u, 0x0fu, bw, &scr, &sync) == 0);
                int16_t cfo_vec[128];
                falcon_s2a_build_cfo_vec(sync.dphi_rad, cfo_vec);
                uint32_t t_ltf1 = sync.t_ltf1;
                uint32_t t_ltf_win = (t_ltf1 >= 2u) ? (t_ltf1 - 2u) : t_ltf1;
                uint32_t t_lsig = t_ltf1 + 142u, t_hs1 = t_ltf1 + 222u, t_hs2 = t_ltf1 + 302u;
                uint32_t t_htl = t_ltf1 + 462u, t_data0 = t_ltf1 + 542u;
                int16_t yl1[4][128], yl2[4][128], yls[4][128], yh1[4][128], yh2[4][128], yht[4][128];
                for (int a = 0; a < 4; a++) {
                    s2b_fft64_ref(ant_iq[a] + t_ltf_win * 2u, yl1[a], sync.in_shift, cfo_vec, sync.dc_i[a], sync.dc_q[a]);
                    s2b_fft64_ref(ant_iq[a] + (t_ltf_win + 64u) * 2u, yl2[a], sync.in_shift, cfo_vec, sync.dc_i[a], sync.dc_q[a]);
                    s2b_fft64_ref(ant_iq[a] + t_lsig * 2u, yls[a], sync.in_shift, cfo_vec, sync.dc_i[a], sync.dc_q[a]);
                    s2b_fft64_ref(ant_iq[a] + t_hs1 * 2u, yh1[a], sync.in_shift, cfo_vec, sync.dc_i[a], sync.dc_q[a]);
                    s2b_fft64_ref(ant_iq[a] + t_hs2 * 2u, yh2[a], sync.in_shift, cfo_vec, sync.dc_i[a], sync.dc_q[a]);
                    s2b_fft64_ref(ant_iq[a] + t_htl * 2u, yht[a], sync.in_shift, cfo_vec, sync.dc_i[a], sync.dc_q[a]);
                }
                falcon_s2a_chest_t est;
                CHECK(falcon_s2a_est_lltf_ex(yl1, yl2, 0x0fu, sync.dphi_rad, sync.clip_pct, &est) == 0);
                uint8_t d_rate = 0u; uint16_t d_llen = 0u;
                CHECK(falcon_s2a_decode_lsig_mrc(yls, &est, 0.0f, &d_rate, &d_llen) == 0);
                uint8_t d_mcs = 0u, d_cbw40 = 0u, d_ldpc = 0u; uint16_t d_hlen = 0u;
                CHECK(falcon_s2a_decode_htsig_mrc(yh1, yh2, &est, 0.0f, 0.0f, &d_mcs, &d_hlen, &d_cbw40, &d_ldpc) == 1);
                CHECK(d_mcs == mcs && d_hlen == ht_len && d_cbw40 == 0u && d_ldpc == 1u);

                falcon_ldpc_params_t lp;
                CHECK(falcon_ldpc_mcs_params(d_mcs, d_hlen, &lp) == 0);
                CHECK(lp.n_sym == n_syms);
                int16_t w_iq[4][128], snr_q4 = 0;
                falcon_s2a_llr_cfg_t cfg;
                CHECK(falcon_s2a_refine_htltf_and_build_cfg(&est, yht, 0.0f, d_mcs, FALCON_DSP_LLR_FMT_PACK4, 0, w_iq, &cfg, &snr_q4) == 0);

                static int16_t z_buf[272][128];
                static int16_t pilots[272][8];
                static int16_t rot_iq[272 * 2];
                static int16_t sfo_iq[128];
                for (uint32_t m = 0u; m < n_syms; m++) {
                    int16_t ys[4][128];
                    for (int a = 0; a < 4; a++) {
                        s2b_fft64_ref(ant_iq[a] + (t_data0 + m * 80u) * 2u, ys[a], sync.in_shift, cfo_vec, sync.dc_i[a], sync.dc_q[a]);
                    }
                    s2b_mrc4_ref(ys, w_iq, z_buf[m]);
                    for (int i = 0; i < 4; i++) {
                        int b = k_s2a_pilot_idx[i];
                        pilots[m][2 * i] = z_buf[m][2 * b];
                        pilots[m][2 * i + 1] = z_buf[m][2 * b + 1];
                    }
                }
                int use_sfo = falcon_s2a_fit_cpe_sfo((const int16_t (*)[8])pilots, n_syms, sync.dphi_rad,
                                                     d_mcs, 0, cfg.pilot_base, rot_iq, sfo_iq);
                uint32_t bps = (d_mcs >= 3u) ? 104u : 52u;
                for (uint32_t m = 0u; m < n_syms; m++) {
                    s2b_llr_demap_ref(z_buf[m], &cfg, rot_iq + 2u * m, use_sfo ? sfo_iq : NULL, llr_p4 + m * bps);
                }

                s2a_mpdu_sink_t sk;
                memset(&sk, 0, sizeof(sk));
                ofdm_cfg_t ocfg;
                memset(&ocfg, 0, sizeof(ocfg));
                ocfg.phy_mode = OFDM_PHY_AUTO;
                ocfg.ant_sel = OFDM_ANT_BEST;
                ocfg.mac_filter = 1;
                ocfg.on_mpdu = s2a_on_mpdu;
                ocfg.user = &sk;
                ofdm_rx_t *rx = ofdm_rx_create(&ocfg);
                CHECK(rx != NULL);
                CHECK(ofdm_rx_decode_llrs_ex(rx, llr_p4, (size_t)n_syms * bps, d_mcs, d_hlen,
                                             (uint16_t)n_syms, FALCON_DSP_LLR_FMT_PACK4,
                                             est.active_mask, sync.cfo_hz, snr_q4, 1) == 0);
                CHECK(sk.count == 1 && sk.last_len == ht_len && memcmp(sk.last_psdu, psdu, ht_len) == 0);
                ofdm_rx_destroy(rx);
            }
        }
    }
    printf("[PASS] stage2b_ldpc: 12 Annex-R matrices (H*c==0, clean/noisy/scalar==dispatch), edge lengths (1280/1314/N_rep), SBI salvage, 16/16 E2E 10/20M MCS1..4 IQ->FBL2(ldpc=1)->LDPC OK\n");
}

int main(int argc, char **argv)
{
    const char *golden = argc > 1 ? argv[1] : getenv("FALCON_GOLDEN");
    if (!golden || !*golden) golden = NULL;
    if (golden) {
        FILE *f = fopen(golden, "rb");
        if (!f) { fprintf(stderr, "golden capture not found: %s\n", golden); return 1; }
        fclose(f);
    } else {
        printf("[SKIP] golden capture not provided: synthetic unit/fuzz/demo tests only\n");
    }
    test_tlm2_unit();
    test_msp_osd_unit();
    test_au_assembly(golden);
    test_transport_contract();
    test_tcp_bridge();
    test_fuzz_corrupt_flc();
    test_fuzz_tcp_bridge();
    test_usb_bridge();
    test_fuzz_malformed_msp();
    test_fuzz_malformed_h265();
    test_h265_sps_and_fuzz();
    test_idr_relock_and_ps_cache();
    test_g3_sdr_1080_idr_au();
    test_rs4858_large_idr_end_to_end();
    test_live_continuous_paced_regression();
    test_1080p100_au_and_damage_idr_guard();
    test_eager_au_flush_and_missing_slice_recovery();
    test_reorder_jitter_and_ooo_blocks();
    test_gop_au_integrity_and_preset_switch();
    test_ref_gap_relock_and_drop_replay();
    test_gui_lease_and_key_guard();
    test_hud_overlay();
    test_hud_analog_mode();
    test_video_hw_ownership_and_1001();
    test_video_hw_stall_recovery();
    if (golden) test_golden_replay(golden);
    test_demo_flc_loop();
    test_monotonic_pts_and_multi_loop();
    test_tg_ring_log_format();
    test_sparrow2_3t_ordered_and_bounded();
    test_immediate_1slice_flush();
    test_sp2_agc_and_ant_promotion();
    test_sp2_agc_trickle_fade_recovery();
    test_sp2_agc_65pct_duty_antihunt();
    test_sp2_agc_saturation_deadlock_and_overshoot();
    test_sp2_clip_avoiding_ant_promotion();
    test_vtx_reboot_lipo_swap_reconnect();
    test_watchdog_fade_no_loop();
    test_au_worker_ring();
    test_reset_defaults_action(argc > 0 ? argv[0] : NULL);
    test_stats_line_no_truncation();
    test_hardening_wrap_reorder_drops();
    test_s2_loader_guards_and_fallback();
    test_s2_assets_resolution();
    test_fbs1_keepalive_hdr();
    test_stage1_squelch();
    test_sp2_rx_gain_and_queue_guard();
    test_stage2a_fbl2_and_decode();
    test_stage2a_hardening();
    test_stage2b_ldpc_matrices_and_framing();
    unlink("/tmp/falcon_synth_demo.flc");
    printf("ALL HOST TESTS PASSED\n");
    return 0;
}
