/*
 * transport_sparrow2.c — I12-safe onboard Sparrow2 15.36 MS/s OFDM transport for falcon_rx.
 *
 * Pipeline (shared on Android & host offline FIQ1 mode):
 *   USB async URB reaper (or host FIQ1 feeder)
 *       -> Inline Stage A NEON SDOT squelch (zero-copy on active antenna)
 *       -> BURST_Q (48 slots, drop-if-full on HW, retry guard depth 14)
 *       -> 3x ARMv8.2 NEON OFDM workers (leaves 1 Cortex-A55 core for USB+squelch+VC8000D/OS)
 *       -> Tight reorder window (48-slot ring AND <= 45 ms max hold timeout)
 *       -> OUT_Q (64 SBI packet slots, drop-oldest, CLOCK_MONOTONIC condvar wakeup)
 *
 * Android safety guarantees (100% I12-compliant):
 *   - Uses unmodified mods/analog/assets/radio_hook.bin + all 10 01.00.1600 word guards
 *   - Zero TX writes; refuses to start if FILES_FLYING exists or analog service.lock is held
 *   - Dedicated guardian child process ignores SIGINT/SIGTERM/SIGHUP, blocks on a pipe, and
 *     unconditionally restores stock O4 (gfsk_back + radio_stock(1)) even if falcon_rx crashes
 *   - Watchdog thread stops SDR & restores O4 on FILES_FLYING or SoC temp >= 82 C (2x)
 *   - Host-paced gapless AGC (-20..+31 dB, IQP_F_FAST_GAIN OFF, IQP_F_CP_OFFLOAD OFF)
 *   - USB ingest locks best antenna and extracts FIQ1_FMT_IQ8 (4x lower memory bandwidth)
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define _GNU_SOURCE

#include "falcon_rx_transport.h"
#include "falcon_core.h"
#include "falcon_dsp_proto.h"
#include "fiq1.h"
#include "iq_cap_safety.h"
#include "ofdm_types.h"
#include "sparrow2_ctrl.h"
#include "sparrow2_rx_gain.h"
#include "sparrow2_s2_loader.h"

extern void vlog(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <math.h>
#include <unistd.h>

#ifdef __ANDROID__
#include <dirent.h>
#include <linux/usbdevice_fs.h>
#include <poll.h>
#include <sched.h>
#include <sys/ioctl.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <sys/wait.h>
#endif

#define SP2_BURST_SLOTS       48u
#define SP2_OUT_SLOTS         64u
#define SP2_OUT_MAX_BYTES     2048u
#define SP2_REORDER_SLOTS     48u
 /* 45 ms max hold: three ARMv8.2 workers complete bursts out of order with a p95 latency
  * of ~13 ms and tails to ~25 ms. A shorter (12 ms) hold released bursts out of order and
  * destroyed video sync; this window absorbs worker jitter and only skips on real stalls. */
#define SP2_REORDER_HOLD_NS   45000000ULL
#define SP2_WORKERS           3
/* Tight 3-tier CPU guard (replaces legacy 16 / 32 guard to eliminate 45 ms reorder stalls):
 *   q_depth < 8:       full quality (4-ant coherent MRC + H_dd)
 *   8 <= q_depth < 10: shed H_dd, keep 4-ant coherent MRC
 *   10 <= q_depth < 18: fast 2-ant MRC, no H_dd
 *   q_depth >= 18:     primary-only (guarantees ring_drop == 0, reorder_to == 0) */
#define SP2_GUARD_TIER1_DEPTH SP2_QGUARD_TIER1_DEPTH
#define SP2_GUARD_TIER2_DEPTH SP2_QGUARD_TIER2_DEPTH

static __attribute__((unused)) void sp2_pin_core(int core)
{
#ifdef __ANDROID__
    if (core < 0 || core >= 8) return;
    cpu_set_t cs;
    CPU_ZERO(&cs);
    CPU_SET(core, &cs);
    (void)sched_setaffinity(0, sizeof(cs), &cs);
#else
    (void)core;
#endif
}

static __attribute__((unused)) void sp2_pin_xhci_irq(int core)
{
#ifdef __ANDROID__
    FILE *fp = fopen("/proc/interrupts", "r");
    if (!fp) return;
    char line[256];
    char mask[16];
    snprintf(mask, sizeof(mask), "%x\n", (1u << (unsigned)(core & 7)));
    while (fgets(line, sizeof(line), fp)) {
        if (!strstr(line, "xhci") && !strstr(line, "dwc3")) continue;
        unsigned long irq = strtoul(line, NULL, 10);
        if (irq == 0ul) continue;
        char path[96];
        snprintf(path, sizeof(path), "/proc/irq/%lu/smp_affinity", irq);
        int fd = open(path, O_WRONLY | O_CLOEXEC);
        if (fd >= 0) {
            (void)!write(fd, mask, strlen(mask));
            close(fd);
        }
    }
    fclose(fp);
#else
    (void)core;
#endif
}
#define SP2_LAT_RING          256u
#define SP2_DEFAULT_GAIN_DB   (-5)
#define SP2_ANT_HEALTHY_RATE  50.0
#define SP2_ANT_HEALTHY_RATIO 0.50
#define SP2_ANT_LOSS_RATE     20.0
#define SP2_ANT_LOSS_US       2000000ULL
#define SP2_ANT_SCAN_DWELL_US 150000ULL
#define SP2_ANT_HEALTH_INT_US 500000ULL

static uint64_t sp2_now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static uint64_t sp2_cpu_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static uint64_t sp2_now_us(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)ts.tv_nsec / 1000ULL;
}

static void sp2_cond_init_mono(pthread_cond_t *cv)
{
    pthread_condattr_t a;
    pthread_condattr_init(&a);
    pthread_condattr_setclock(&a, CLOCK_MONOTONIC);
    pthread_cond_init(cv, &a);
    pthread_condattr_destroy(&a);
}

static void sp2_deadline_ms(struct timespec *out, int timeout_ms)
{
    clock_gettime(CLOCK_MONOTONIC, out);
    if (timeout_ms < 0) timeout_ms = 0;
    out->tv_sec += timeout_ms / 1000;
    out->tv_nsec += (long)(timeout_ms % 1000) * 1000000L;
    if (out->tv_nsec >= 1000000000L) {
        out->tv_sec += 1;
        out->tv_nsec -= 1000000000L;
    }
}

typedef struct {
    int8_t   i_raw[OFDM_MAX_BURST_RAW + 32u];
    int8_t   q_raw[OFDM_MAX_BURST_RAW + 32u];
    int8_t   i_raw2[OFDM_MAX_BURST_RAW + 32u];
    int8_t   q_raw2[OFDM_MAX_BURST_RAW + 32u];
    int8_t   raw_iq8x4[OFDM_MAX_BURST_RAW * 8u + 32u];
    uint8_t  has_raw4;
    /* Stage 1 native FBS1 zero-resample burst storage (up to 4 planar ant lanes)
     * OR Stage 2A "FBL2" soft-LLR payload (zero extra RAM via union). */
    uint8_t  is_native;
    uint8_t  is_fbl2;
    uint8_t  nat_fmt;
    uint8_t  nat_ant_mask;
    uint8_t  nat_shift[4];
    int16_t  nat_gain_db;
    falcon_dsp_llr_hdr_t fbl2_hdr;
    union {
        uint8_t nat_buf[4][OFDM_MAX_BURST_NATIVE * 2u + 32u];
        uint8_t fbl2_buf[61440u];
    };
    size_t   n_raw;
    uint8_t  ant_used;
    uint8_t  ant_used2;   /* 0xFF = single-antenna burst */
    uint64_t seq;
    uint64_t enq_ns;
    int      busy;        /* owned by a worker until it finishes decoding this slot */
} sp2_burst_slot_t;

typedef struct {
    uint8_t  data[SP2_OUT_MAX_BYTES];
    size_t   len;
    uint32_t ts_ms;
} sp2_out_slot_t;

typedef struct {
    int      ready;
    size_t   len;
    uint32_t ts_ms;
    uint64_t seq;
    uint8_t  data[SP2_OUT_MAX_BYTES];
} sp2_reorder_slot_t;

typedef struct {
    int channel;
    int bw_mhz;
    uint32_t freq_mhz;
    uint8_t bw_code;
    int gain_db;
    int live_gain_db;
    int agc_en;
    int forced_ant; /* -1 = auto, 0..3 = manual lock */
    s2_engine_mode_t engine_mode;
    s2_ant_sides_t   ant_sides;
    s2_loaded_kind_t loaded_kind;
    int fell_back_legacy;
    int worker_pin_idx;

    volatile int stop;
    volatile sig_atomic_t stop_sig;
    volatile int feeder_done;
    volatile int squelch_done;
    volatile int workers_done;
    volatile int fatal_errno;
    uint64_t t0_us;

    pthread_mutex_t status_mu;
    char status[192];
    ofdm_ant_shared_t *ant_shared;

    /* Burst queue (inline Stage A squelch -> 3x OFDM workers) */
    sp2_burst_slot_t *burst_q;
    size_t b_head, b_tail, b_count;
    uint32_t q_max_win;
    uint64_t b_next_seq;
    uint64_t b_drops;
    pthread_mutex_t b_mu;
    pthread_cond_t b_cv;
    pthread_cond_t b_space_cv;

    /* Output SBI queue + reorder window (<= 16 bursts AND <= 45 ms on HW) */
    sp2_out_slot_t *out_q;
    sp2_reorder_slot_t reorder[SP2_REORDER_SLOTS];
    uint64_t o_next_seq;
    uint64_t reorder_wait_since_ns;
    uint64_t reorder_hold_ns;
    uint64_t reorder_to;        /* reorder window timeouts / forced skips */
    uint64_t reorder_drop;      /* late bursts dropped rather than emitted out of order */
    uint32_t last_out_ts_ms;    /* last emitted capture time (monotonic clamp) */
    int have_out_ts;
    size_t o_head, o_tail, o_count;
    uint64_t o_drops;
    uint32_t lat_ring[SP2_LAT_RING];
    uint32_t lat_idx;
    uint32_t lat_cnt;
    pthread_mutex_t o_mu;
    pthread_cond_t o_cv;

    /* Merged live telemetry/stats (updated atomically for 5s stats: line) */
    uint64_t rx_pkts;
    uint64_t rx_fcs_ok;
    uint64_t bursts;
    uint64_t fcs_ok;
    uint64_t fcs_bad;
    uint64_t htsig_ok;
    uint64_t hdd_retries;
    uint64_t hdd_skipped;
    uint64_t clip_events;
    uint64_t last_clip_us;
    uint64_t mrc_retries;
    uint64_t mrc_recovered;
    uint64_t mrc_skipped;
    uint64_t ant_retries;
    uint64_t ant_recovered;
    uint64_t salvaged_sbs;
    uint64_t dec_attempts;
    uint64_t usb_lost;
    uint64_t usb_restarts;
    uint64_t d2_ovr;
    uint64_t dsp_drop;
    uint32_t prof_dsp_us_avg;
    uint32_t prof_dsp_us_max;
    uint32_t prof_m7_us_avg;
    uint32_t prof_m7_us_max;
    uint32_t prof_usb_us_avg;
    uint32_t prof_usb_us_max;
    uint32_t prof_nf_pwr;
    uint32_t prof_ant_pwr[4];
    uint64_t prof_dsp_to;
    uint64_t prof_sq_hits;
    uint64_t s2a_err_stf;
    uint64_t s2a_err_lsig;
    uint64_t s2a_err_htsig;
    uint64_t s2a_skip;
    uint64_t s2a_skip_catchup;
    uint64_t s2a_skip_pre;
    uint64_t s2a_skip_mid;
    uint64_t s2a_skip_wait;
    uint64_t nat_nsamps_sum;
    uint64_t nat_nsamps_cnt;
    uint64_t sync_fail;
    uint64_t sig_fail;
    uint64_t trunc_fail;
    int64_t  cfo_hz_sum;
    uint64_t cfo_hz_cnt;
    uint32_t nat_diag_logged;
    uint32_t fbl2_diag_logged;
    uint64_t s2a_ok;
    uint64_t ldpc_ok;
    uint64_t s2a_sig_f;
    uint64_t last_rx_ok_us;
    uint64_t last_cpu_ns;
    uint64_t last_wall_ns;
    int active_ant;
    uint32_t live_ant_mask; /* last contributing/captured antenna mask (FBL2/FBS1 header) */
    int thermal_c;

    /* Burst-active + unconditional raw-ADC AGC accumulator (feeder/squelch thread only). */
    double   agc_rms_sum;
    uint32_t agc_rms_cnt;
    uint32_t agc_peak;
    uint32_t agc_bursts_win;
    uint32_t agc_raw_peak;
    uint64_t agc_raw_sat;
    uint64_t agc_raw_cnt;
    uint32_t raw_frame_ctr;

    pthread_t th_feeder;
    pthread_t th_workers[SP2_WORKERS];
    int th_feeder_started;
    int th_workers_started;

#ifdef __ANDROID__
    char analog_dir[256];
    char hook_path[512];
    char flying_path[512];
    int lock_fd;
    int guardian_fd;
    pid_t guardian_pid;
    int radio_loaded;
    s2_live_ctx_t dsp_live;
    pthread_t th_watchdog;
    int th_watchdog_started;
#else
    FILE *fiq_fp;
    uint8_t fiq_fmt;
    uint64_t fiq_remaining;
    int is_fbs1_file;
    int is_fbl2_file;
    int is_framed_file;
#endif
} sp2_ctx_t;

static void sp2_set_status(sp2_ctx_t *s, const char *msg)
{
    pthread_mutex_lock(&s->status_mu);
    snprintf(s->status, sizeof(s->status), "%s", msg ? msg : "");
    pthread_mutex_unlock(&s->status_mu);
}

static void sp2_signal_all(sp2_ctx_t *s)
{
    pthread_mutex_lock(&s->b_mu);
    pthread_cond_broadcast(&s->b_cv);
    pthread_cond_broadcast(&s->b_space_cv);
    pthread_mutex_unlock(&s->b_mu);
    pthread_mutex_lock(&s->o_mu);
    pthread_cond_broadcast(&s->o_cv);
    pthread_mutex_unlock(&s->o_mu);
}

static void sp2_fatal(sp2_ctx_t *s, int err, const char *msg)
{
    if (msg) sp2_set_status(s, msg);
    int expected = 0;
    __atomic_compare_exchange_n(&s->fatal_errno, &expected, err ? err : EIO,
                                0, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
    __atomic_store_n(&s->stop, 1, __ATOMIC_RELEASE);
    s->stop_sig = 1;
    sp2_signal_all(s);
}

static void sp2_out_push_locked(sp2_ctx_t *s, const uint8_t *data, size_t len, uint32_t ts_ms)
{
    if (s->o_count == SP2_OUT_SLOTS) {
        s->o_head = (s->o_head + 1u) % SP2_OUT_SLOTS;
        s->o_count--;
        s->o_drops++;
    }
    sp2_out_slot_t *slot = &s->out_q[s->o_tail];
    memcpy(slot->data, data, len);
    slot->len = len;
    /* Capture/enqueue timestamps are monotonic in sequence order; clamp defensively so a
     * reordered timeout emission can never hand falcon_core a backwards timestamp. */
    if (s->have_out_ts && (int32_t)(ts_ms - s->last_out_ts_ms) < 0) ts_ms = s->last_out_ts_ms;
    s->last_out_ts_ms = ts_ms;
    s->have_out_ts = 1;
    slot->ts_ms = ts_ms;
    s->o_tail = (s->o_tail + 1u) % SP2_OUT_SLOTS;
    s->o_count++;
    s->rx_pkts++;
    pthread_cond_signal(&s->o_cv);
}

static void sp2_reorder_flush_locked(sp2_ctx_t *s, uint64_t now_ns)
{
    for (;;) {
        for (;;) {
            sp2_reorder_slot_t *rs = &s->reorder[s->o_next_seq % SP2_REORDER_SLOTS];
            if (!rs->ready || rs->seq != s->o_next_seq) break;
            if (rs->len > 0) sp2_out_push_locked(s, rs->data, rs->len, rs->ts_ms);
            rs->ready = 0;
            s->o_next_seq++;
        }

        int have_wait = 0;
        uint64_t min_seq = 0;
        for (size_t i = 0; i < SP2_REORDER_SLOTS; i++) {
            sp2_reorder_slot_t *rs = &s->reorder[i];
            if (rs->ready && rs->seq > s->o_next_seq) {
                if (!have_wait || rs->seq < min_seq) {
                    min_seq = rs->seq;
                    have_wait = 1;
                }
            }
        }
        if (!have_wait) {
            s->reorder_wait_since_ns = 0;
            break;
        }
        if (s->reorder_hold_ns == 0) {
            break;
        }
        if (s->reorder_wait_since_ns == 0) {
            s->reorder_wait_since_ns = now_ns;
            break;
        }
        if (now_ns >= s->reorder_wait_since_ns &&
            (now_ns - s->reorder_wait_since_ns) >= s->reorder_hold_ns) {
            /* Max hold elapsed: the missing head is lost/stalled. Emit ready entries in
             * sequence order; a very late copy of a skipped seq is dropped on arrival
             * instead of being emitted out of order. */
            s->reorder_to++;
            uint64_t max_seq = min_seq;
            for (size_t i = 0; i < SP2_REORDER_SLOTS; i++) {
                sp2_reorder_slot_t *r2 = &s->reorder[i];
                if (r2->ready && r2->seq > max_seq && r2->seq >= s->o_next_seq)
                    max_seq = r2->seq;
            }
            if (max_seq < s->o_next_seq + SP2_REORDER_SLOTS) {
                for (uint64_t seq = s->o_next_seq; seq <= max_seq; seq++) {
                    sp2_reorder_slot_t *rs = &s->reorder[seq % SP2_REORDER_SLOTS];
                    if (rs->ready && rs->seq == seq) {
                        if (rs->len > 0) sp2_out_push_locked(s, rs->data, rs->len, rs->ts_ms);
                        rs->ready = 0;
                    }
                }
                s->o_next_seq = max_seq + 1u;
            } else {
                s->o_next_seq = min_seq;
            }
            s->reorder_wait_since_ns = 0;
            continue;
        }
        break;
    }
}

static void sp2_seq_complete(sp2_ctx_t *s, uint64_t seq, uint64_t enq_ns,
                             const uint8_t *data, size_t len, uint32_t ts_ms)
{
    uint64_t now_ns = sp2_now_ns();
    uint32_t lat_us = (uint32_t)((now_ns > enq_ns ? (now_ns - enq_ns) : 0u) / 1000ULL);

    pthread_mutex_lock(&s->o_mu);
    s->lat_ring[s->lat_idx] = lat_us;
    s->lat_idx = (s->lat_idx + 1u) % SP2_LAT_RING;
    if (s->lat_cnt < SP2_LAT_RING) s->lat_cnt++;

    /* If a slow worker lags far behind, advance window so pipeline never stalls. */
    while (seq >= s->o_next_seq + SP2_REORDER_SLOTS) {
        sp2_reorder_slot_t *old = &s->reorder[s->o_next_seq % SP2_REORDER_SLOTS];
        if (old->ready && old->seq == s->o_next_seq && old->len > 0) {
            s->reorder_to++;
            sp2_out_push_locked(s, old->data, old->len, old->ts_ms);
        }
        old->ready = 0;
        s->o_next_seq++;
        sp2_reorder_flush_locked(s, now_ns);
    }
    if (seq < s->o_next_seq) {
        /* Late burst after a timeout: never emit it out of order (that scrambles SBI
         * blocks and wipes video sync). Drop it; the block-id gap is handled downstream. */
        if (len > 0) s->reorder_drop++;
        pthread_mutex_unlock(&s->o_mu);
        return;
    }
    sp2_reorder_slot_t *rs = &s->reorder[seq % SP2_REORDER_SLOTS];
    if (rs->ready && rs->seq != seq && rs->len > 0) {
        sp2_out_push_locked(s, rs->data, rs->len, rs->ts_ms);
    }
    rs->ready = 1;
    rs->seq = seq;
    rs->len = len;
    rs->ts_ms = ts_ms;
    if (len > 0) memcpy(rs->data, data, len);
    sp2_reorder_flush_locked(s, now_ns);
    pthread_mutex_unlock(&s->o_mu);
}

typedef struct {
    sp2_ctx_t *s;
    int got_mpdu;
    size_t pay_len;
    uint32_t ts_ms;
    uint8_t pay[SP2_OUT_MAX_BYTES];
} sp2_worker_cb_t;

static void sp2_on_burst_common(sp2_ctx_t *s,
                                const int8_t *i1, const int8_t *q1,
                                const int8_t *i2, const int8_t *q2,
                                const int8_t *raw_iq8x4,
                                size_t n_raw, uint8_t ant1, uint8_t ant2)
{
    if (n_raw < 640u) return;
    if (n_raw > OFDM_MAX_BURST_RAW) n_raw = OFDM_MAX_BURST_RAW;
    __atomic_fetch_add(&s->bursts, 1u, __ATOMIC_RELAXED);
    /* Sample ONLY burst-active IQ for AGC (skip leading preroll if present). */
    {
        size_t start = (n_raw > 256u) ? 64u : 0u;
        int64_t si = 0, sq = 0;
        uint64_t sum_sq = 0, cnt = 0;
        uint32_t peak = 0;
        for (size_t k = start; k < n_raw; k += 4u) {
            int32_t iv = i1[k];
            int32_t qv = q1[k];
            si += iv;
            sq += qv;
            sum_sq += (uint64_t)(iv * iv + qv * qv);
            uint32_t ai = (uint32_t)(iv < 0 ? -iv : iv);
            uint32_t aq = (uint32_t)(qv < 0 ? -qv : qv);
            uint32_t ap = ai > aq ? ai : aq;
            if (ap > peak) peak = ap;
            cnt++;
        }
        if (cnt > 0u) {
            uint64_t dc_e = (uint64_t)(si * si + sq * sq) / cnt;
            uint64_t ac_e = (sum_sq > dc_e) ? (sum_sq - dc_e) : 0u;
            double rms = sqrt((double)ac_e / (double)cnt);
            s->agc_rms_sum += rms;
            s->agc_rms_cnt++;
            if (peak > s->agc_peak) s->agc_peak = peak;
            s->agc_bursts_win++;
        }
    }
    __atomic_store_n(&s->active_ant, (int)ant1, __ATOMIC_RELAXED);

    pthread_mutex_lock(&s->b_mu);
#ifdef __ANDROID__
    if (s->b_count == SP2_BURST_SLOTS || s->burst_q[s->b_tail].busy) {
        /* Non-blocking drop-if-full so squelch stays real-time on hardware. */
        __atomic_fetch_add(&s->b_drops, 1u, __ATOMIC_RELAXED);
        pthread_mutex_unlock(&s->b_mu);
        return;
    }
#else
    /* Offline host replay waits for a worker slot so ASan runs stay lossless. */
    while ((s->b_count == SP2_BURST_SLOTS || s->burst_q[s->b_tail].busy) &&
           !__atomic_load_n(&s->stop, __ATOMIC_ACQUIRE)) {
        pthread_cond_wait(&s->b_space_cv, &s->b_mu);
    }
    if (__atomic_load_n(&s->stop, __ATOMIC_ACQUIRE)) {
        pthread_mutex_unlock(&s->b_mu);
        return;
    }
#endif
    sp2_burst_slot_t *slot = &s->burst_q[s->b_tail];
    memcpy(slot->i_raw, i1, n_raw);
    memcpy(slot->q_raw, q1, n_raw);
    memset(slot->i_raw + n_raw, 0, 32u);
    memset(slot->q_raw + n_raw, 0, 32u);
    if (raw_iq8x4) {
        memcpy(slot->raw_iq8x4, raw_iq8x4, n_raw * 8u);
        slot->has_raw4 = 1u;
        slot->ant_used2 = ant2;
    } else if (ant2 != 0xFFu && i2 && q2) {
        memcpy(slot->i_raw2, i2, n_raw);
        memcpy(slot->q_raw2, q2, n_raw);
        memset(slot->i_raw2 + n_raw, 0, 32u);
        memset(slot->q_raw2 + n_raw, 0, 32u);
        slot->has_raw4 = 0u;
    slot->is_native = 0u;
        slot->ant_used2 = ant2;
    } else {
        slot->has_raw4 = 0u;
    slot->is_native = 0u;
        slot->ant_used2 = 0xFFu;
    }
    slot->n_raw = n_raw;
    slot->ant_used = ant1;
    slot->seq = s->b_next_seq++;
    slot->enq_ns = sp2_now_ns();
    slot->busy = 1;
    s->b_tail = (s->b_tail + 1u) % SP2_BURST_SLOTS;
    s->b_count++;
    if ((uint32_t)s->b_count > s->q_max_win) s->q_max_win = (uint32_t)s->b_count;
    pthread_cond_signal(&s->b_cv);
    pthread_mutex_unlock(&s->b_mu);
}

static void sp2_on_burst(const int8_t *i_raw, const int8_t *q_raw,
                         size_t n_raw, uint8_t ant_used, void *user)
{
    sp2_on_burst_common((sp2_ctx_t *)user, i_raw, q_raw, NULL, NULL, NULL,
                        n_raw, ant_used, 0xFFu);
}

static void sp2_on_burst2(const int8_t *i1, const int8_t *q1,
                          const int8_t *i2, const int8_t *q2,
                          size_t n_raw, uint8_t ant1, uint8_t ant2, void *user)
{
    sp2_on_burst_common((sp2_ctx_t *)user, i1, q1, i2, q2, NULL, n_raw, ant1, ant2);
}

static void sp2_on_burst4(const int8_t *i1, const int8_t *q1,
                          const int8_t *raw_iq8x4, size_t n_raw,
                          uint8_t ant1, uint8_t ant2, void *user)
{
    sp2_on_burst_common((sp2_ctx_t *)user, i1, q1, NULL, NULL, raw_iq8x4, n_raw, ant1, ant2);
}

static void sp2_on_mpdu(const uint8_t *psdu, size_t len,
                        const ofdm_pkt_meta_t *meta, void *user)
{
    sp2_worker_cb_t *cb = (sp2_worker_cb_t *)user;
    if (!meta || !meta->mac_matched) return;
    if (len < 24u + FALCON_SUBBLOCK_SIZE + 4u) return;
    size_t pay_len = (len - 24u - 4u) & ~(size_t)(FALCON_SUBBLOCK_SIZE - 1u);
    if (pay_len == 0 || pay_len > SP2_OUT_MAX_BYTES) return;
    memcpy(cb->pay, psdu + 24u, pay_len);
    cb->pay_len = pay_len;
    cb->got_mpdu = 1;
    if (cb->s && (cb->s->loaded_kind == S2_LOADED_DSP || cb->s->loaded_kind == S2_LOADED_DSP_S2A)) {
        __atomic_store_n(&cb->s->active_ant, (int)meta->ant_used, __ATOMIC_RELAXED);
    }
    if (cb->s) {
        __atomic_fetch_add(&cb->s->cfo_hz_sum, (int64_t)meta->cfo_hz, __ATOMIC_RELAXED);
        __atomic_fetch_add(&cb->s->cfo_hz_cnt, 1u, __ATOMIC_RELAXED);
    }
}

static void *sp2_worker_thread(void *arg)
{
    sp2_ctx_t *s = (sp2_ctx_t *)arg;
#ifdef __ANDROID__
    /* OpenOFDM PR #24 thread pinning: workers on Cores 1 & 3 (USB on Core 2, main/video/HUD on Core 0). */
    int widx = __atomic_fetch_add(&s->worker_pin_idx, 1, __ATOMIC_RELAXED);
    sp2_pin_core((widx & 1) ? 3 : 1);
    /* Yield CPU headroom to the tiny I/O-bound AU-submit thread and main RX loop. */
    (void)setpriority(PRIO_PROCESS, (id_t)syscall(SYS_gettid), 4);
#endif
    sp2_worker_cb_t cb;
    memset(&cb, 0, sizeof(cb));
    cb.s = s;
    ofdm_cfg_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.phy_mode = OFDM_PHY_AUTO;
    cfg.ant_sel = (s->forced_ant >= 0) ? s->forced_ant : OFDM_ANT_BEST;
    cfg.mac_filter = 1;
    cfg.on_mpdu = sp2_on_mpdu;
    cfg.user = &cb;
    cfg.ant_shared = s->ant_shared;
    cfg.bw_mhz = s->bw_mhz;
    cfg.skip_resample = (s->loaded_kind == S2_LOADED_DSP || s->loaded_kind == S2_LOADED_DSP_S2A) ? 1 : 0;
    cfg.lo_offset_hz = (s->loaded_kind == S2_LOADED_DSP || s->loaded_kind == S2_LOADED_DSP_S2A) ? 0 : -544500;
    ofdm_rx_t *rx = ofdm_rx_create(&cfg);
    if (!rx) {
        sp2_fatal(s, ENOMEM, "sparrow2_sdr: out of memory in OFDM worker");
        return NULL;
    }

    uint64_t prev_fcs_ok = 0, prev_fcs_bad = 0, prev_htsig_ok = 0;
    uint64_t prev_hdd = 0, prev_hdd_skip = 0, prev_attempts = 0, prev_mrc_retry = 0, prev_mrc_ok = 0, prev_mrc_skip = 0;
    uint64_t prev_ant_r = 0, prev_ant_ok = 0, prev_salv = 0;
    uint64_t prev_sync_f = 0, prev_sig_f = 0, prev_trunc_f = 0;
    for (;;) {
        pthread_mutex_lock(&s->b_mu);
        while (s->b_count == 0 && !__atomic_load_n(&s->squelch_done, __ATOMIC_ACQUIRE) &&
               !__atomic_load_n(&s->stop, __ATOMIC_ACQUIRE)) {
            pthread_cond_wait(&s->b_cv, &s->b_mu);
        }
        if (s->b_count == 0 && (__atomic_load_n(&s->squelch_done, __ATOMIC_ACQUIRE) ||
                                __atomic_load_n(&s->stop, __ATOMIC_ACQUIRE))) {
            pthread_mutex_unlock(&s->b_mu);
            break;
        }
        sp2_burst_slot_t *slot = &s->burst_q[s->b_head];
        const size_t local_n = slot->n_raw;
        const uint8_t local_a1 = slot->ant_used;
        const uint8_t local_a2 = slot->ant_used2;
        const uint64_t local_seq = slot->seq;
        const uint64_t local_enq_ns = slot->enq_ns;
        s->b_head = (s->b_head + 1u) % SP2_BURST_SLOTS;
        s->b_count--;
        size_t q_depth = s->b_count;
        pthread_mutex_unlock(&s->b_mu);

#ifdef __ANDROID__
        /* Tight 3-tier queue guard (8 / 10 / 18) prevents 45 ms reorder stalls & ring overflows. */
        int allow_hdd = 1, max_ants = 4, allow_retry = 1;
        sp2_queue_guard_eval(q_depth, &allow_hdd, &max_ants, &allow_retry);
        ofdm_rx_set_hdd_budget(rx, allow_hdd);
        ofdm_rx_set_mrc_max_ants(rx, max_ants);
        (void)allow_retry;
#else
        /* Offline host replay has no real-time deadline: keep all retries for full quality. */
        (void)q_depth;
        ofdm_rx_set_retry_tier(rx, 0);
#endif

        cb.got_mpdu = 0;
        cb.pay_len = 0;
        /* Capture/enqueue time, NOT worker completion time: concurrent workers finish out
         * of order, and completion timestamps went backwards on the wire-ordered queue,
         * making falcon_core restart streams several times per second. */
        {
            uint64_t enq_us = local_enq_ns / 1000ULL;
            cb.ts_ms = (uint32_t)((enq_us >= s->t0_us) ? ((enq_us - s->t0_us) / 1000ULL) : 0ULL);
        }
        /* Decode directly from the owned queue slot (zero worker-side copy of up to 213 KB). */
        if (slot->is_fbl2) {
            falcon_dsp_llr_hdr_t lh = slot->fbl2_hdr;
            size_t pb = falcon_dsp_llr_payload_bytes(&lh);
            int is_ldpc = (lh.flags & FALCON_LLR_FLAG_LDPC) != 0u;
            int f_rc = ofdm_rx_decode_llrs_ex(rx, slot->fbl2_buf, pb,
                                              lh.mcs, lh.ht_len, lh.n_syms,
                                              lh.llr_fmt, lh.ant_mask,
                                              lh.cfo_hz, lh.snr_q4, is_ldpc);
            __atomic_fetch_add(&s->s2a_ok, 1u, __ATOMIC_RELAXED);
            if (is_ldpc && f_rc == 0) {
                __atomic_fetch_add(&s->ldpc_ok, 1u, __ATOMIC_RELAXED);
            }
            uint32_t d_idx = __atomic_load_n(&s->fbl2_diag_logged, __ATOMIC_RELAXED);
            if (d_idx < 3u) {
                d_idx = __atomic_fetch_add(&s->fbl2_diag_logged, 1u, __ATOMIC_RELAXED);
                if (d_idx < 3u) {
                    vlog("s2_loader: fbl2#%u: mcs=%u ht_len=%u n_syms=%u ldpc=%u ant_mask=0x%02x fmt=%u cfo=%d snr=%.1f fcs=%d",
                         d_idx + 1u, (unsigned)lh.mcs, (unsigned)lh.ht_len, (unsigned)lh.n_syms,
                         (unsigned)is_ldpc, (unsigned)lh.ant_mask, (unsigned)lh.llr_fmt,
                         (int)lh.cfo_hz, (double)lh.snr_q4 / 16.0, f_rc == 0 ? 1 : 0);
                }
            }
        } else if (slot->is_native) {
            const uint8_t *ant_iq[4] = { NULL, NULL, NULL, NULL };
            uint8_t ant_ids[4] = { 0, 0, 0, 0 };
            uint8_t shifts[4] = { 0, 0, 0, 0 };
            uint8_t all_shifts[4] = {
                slot->nat_shift[0], slot->nat_shift[1],
                slot->nat_shift[2], slot->nat_shift[3]
            };
            uint8_t diag_mask = slot->nat_ant_mask;
            int diag_gain = (int)slot->nat_gain_db;
            uint8_t na = 0u;
            for (uint8_t a = 0u; a < 4u; a++) {
                if (!(slot->nat_ant_mask & (1u << a))) continue;
                ant_iq[na] = slot->nat_buf[a];
                ant_ids[na] = a;
                shifts[na] = slot->nat_shift[a];
                na++;
            }
            uint32_t diag_n = 3u;
            uint32_t h_rms[4] = { 0u, 0u, 0u, 0u };
            uint32_t h_pk[4]  = { 0u, 0u, 0u, 0u };
            ofdm_stage_stats_t dpre;
            memset(&dpre, 0, sizeof(dpre));
            if (__atomic_load_n(&s->nat_diag_logged, __ATOMIC_RELAXED) < 3u) {
                diag_n = __atomic_fetch_add(&s->nat_diag_logged, 1u, __ATOMIC_RELAXED);
                if (diag_n < 3u) {
                    dpre = *ofdm_rx_stats(rx);
                    for (uint8_t a = 0u; a < 4u; a++) {
                        if (!(slot->nat_ant_mask & (1u << a)) || local_n == 0u) continue;
                        uint64_t s2 = 0u;
                        uint32_t pk = 0u;
                        if (slot->nat_fmt == FALCON_DSP_FMT_INT16) {
                            const int16_t *p16 = (const int16_t *)slot->nat_buf[a];
                            for (size_t k = 0u; k < local_n; k++) {
                                int32_t iv = p16[k * 2u], qv = p16[k * 2u + 1u];
                                s2 += (uint64_t)((int64_t)iv * iv + (int64_t)qv * qv);
                                uint32_t ai = (uint32_t)(iv < 0 ? -iv : iv);
                                uint32_t aq = (uint32_t)(qv < 0 ? -qv : qv);
                                if (ai > pk) pk = ai;
                                if (aq > pk) pk = aq;
                            }
                        } else {
                            const int8_t *p8 = (const int8_t *)slot->nat_buf[a];
                            for (size_t k = 0u; k < local_n; k++) {
                                int32_t iv = p8[k * 2u], qv = p8[k * 2u + 1u];
                                s2 += (uint64_t)(iv * iv + qv * qv);
                                uint32_t ai = (uint32_t)(iv < 0 ? -iv : iv);
                                uint32_t aq = (uint32_t)(qv < 0 ? -qv : qv);
                                if (ai > pk) pk = ai;
                                if (aq > pk) pk = aq;
                            }
                        }
                        h_rms[a] = (uint32_t)sqrt((double)s2 / (double)local_n);
                        h_pk[a] = pk;
                    }
                }
            }
            if (na == 1u) {
                (void)ofdm_rx_decode_burst_native(rx, (const int8_t *)ant_iq[0],
                                                  local_n, ant_ids[0], shifts[0], slot->nat_fmt);
            } else if (na > 1u) {
                (void)ofdm_rx_decode_burst_native_multi(rx, ant_iq, ant_ids, shifts,
                                                        na, local_n, slot->nat_fmt);
            }
            if (diag_n < 3u) {
                const ofdm_stage_stats_t *dpost = ofdm_rx_stats(rx);
                vlog("s2_loader: burst#%u: ant_mask=0x%02x n_samps=%zu gain=%d shift=%u,%u,%u,%u rms=%u,%u,%u,%u peak=%u,%u,%u,%u lsig=%llu htsig=%llu fcs=%llu/%llu",
                     diag_n + 1u, (unsigned)diag_mask, local_n, diag_gain,
                     (unsigned)all_shifts[0], (unsigned)all_shifts[1],
                     (unsigned)all_shifts[2], (unsigned)all_shifts[3],
                     h_rms[0], h_rms[1], h_rms[2], h_rms[3],
                     h_pk[0], h_pk[1], h_pk[2], h_pk[3],
                     (unsigned long long)(dpost->lsig_ok - dpre.lsig_ok),
                     (unsigned long long)(dpost->htsig_ok - dpre.htsig_ok),
                     (unsigned long long)(dpost->fcs_ok - dpre.fcs_ok),
                     (unsigned long long)(dpost->fcs_bad - dpre.fcs_bad));
            }
        } else if (slot->has_raw4) {
            (void)ofdm_rx_decode_burst_div4(rx, slot->i_raw, slot->q_raw,
                                            slot->raw_iq8x4, local_n, local_a1, local_a2);
        } else if (local_a2 != 0xFFu && local_a2 != local_a1) {
            (void)ofdm_rx_decode_burst_div(rx, slot->i_raw, slot->q_raw,
                                           slot->i_raw2, slot->q_raw2,
                                           local_n, local_a1, local_a2);
        } else {
            (void)ofdm_rx_decode_burst(rx, slot->i_raw, slot->q_raw, local_n, local_a1);
        }
        /* Release the slot for future producers only after decoding has finished. */
        pthread_mutex_lock(&s->b_mu);
        slot->busy = 0;
        pthread_cond_broadcast(&s->b_space_cv);
        pthread_mutex_unlock(&s->b_mu);

        const ofdm_stage_stats_t *cur = ofdm_rx_stats(rx);
        if (cur->fcs_ok > prev_fcs_ok) {
            __atomic_fetch_add(&s->fcs_ok, cur->fcs_ok - prev_fcs_ok, __ATOMIC_RELAXED);
            prev_fcs_ok = cur->fcs_ok;
            __atomic_store_n(&s->last_rx_ok_us, sp2_now_us(), __ATOMIC_RELEASE);
        }
        if (cur->fcs_bad > prev_fcs_bad) {
            __atomic_fetch_add(&s->fcs_bad, cur->fcs_bad - prev_fcs_bad, __ATOMIC_RELAXED);
            prev_fcs_bad = cur->fcs_bad;
        }
        if (cur->htsig_ok > prev_htsig_ok) {
            __atomic_fetch_add(&s->htsig_ok, cur->htsig_ok - prev_htsig_ok, __ATOMIC_RELAXED);
            prev_htsig_ok = cur->htsig_ok;
        }
        if (cur->hdd_retries > prev_hdd) {
            __atomic_fetch_add(&s->hdd_retries, cur->hdd_retries - prev_hdd, __ATOMIC_RELAXED);
            prev_hdd = cur->hdd_retries;
        }
        if (cur->hdd_skipped > prev_hdd_skip) {
            __atomic_fetch_add(&s->hdd_skipped, cur->hdd_skipped - prev_hdd_skip, __ATOMIC_RELAXED);
            prev_hdd_skip = cur->hdd_skipped;
        }
        if (cur->mrc_retries > prev_mrc_retry) {
            __atomic_fetch_add(&s->mrc_retries, cur->mrc_retries - prev_mrc_retry, __ATOMIC_RELAXED);
            prev_mrc_retry = cur->mrc_retries;
        }
        if (cur->mrc_recovered > prev_mrc_ok) {
            __atomic_fetch_add(&s->mrc_recovered, cur->mrc_recovered - prev_mrc_ok, __ATOMIC_RELAXED);
            prev_mrc_ok = cur->mrc_recovered;
        }
        if (cur->mrc_skipped > prev_mrc_skip) {
            __atomic_fetch_add(&s->mrc_skipped, cur->mrc_skipped - prev_mrc_skip, __ATOMIC_RELAXED);
            prev_mrc_skip = cur->mrc_skipped;
        }
        if (cur->ant_retries > prev_ant_r) {
            __atomic_fetch_add(&s->ant_retries, cur->ant_retries - prev_ant_r, __ATOMIC_RELAXED);
            prev_ant_r = cur->ant_retries;
        }
        if (cur->ant_recovered > prev_ant_ok) {
            __atomic_fetch_add(&s->ant_recovered, cur->ant_recovered - prev_ant_ok, __ATOMIC_RELAXED);
            prev_ant_ok = cur->ant_recovered;
        }
        if (cur->fcs_bad_salvaged > prev_salv) {
            __atomic_fetch_add(&s->salvaged_sbs, cur->fcs_bad_salvaged - prev_salv, __ATOMIC_RELAXED);
            prev_salv = cur->fcs_bad_salvaged;
        }
        if (cur->sync_fail > prev_sync_f) {
            __atomic_fetch_add(&s->sync_fail, cur->sync_fail - prev_sync_f, __ATOMIC_RELAXED);
            prev_sync_f = cur->sync_fail;
        }
        uint64_t cur_sig_f = cur->lsig_fail + cur->htsig_fail;
        if (cur_sig_f > prev_sig_f) {
            __atomic_fetch_add(&s->sig_fail, cur_sig_f - prev_sig_f, __ATOMIC_RELAXED);
            prev_sig_f = cur_sig_f;
        }
        if (cur->trunc_fail > prev_trunc_f) {
            __atomic_fetch_add(&s->trunc_fail, cur->trunc_fail - prev_trunc_f, __ATOMIC_RELAXED);
            prev_trunc_f = cur->trunc_fail;
        }
        uint64_t cur_att = cur->pkts_decoded + cur->service_bad + cur->pkts_mac_drop;
        if (cur_att > prev_attempts) {
            __atomic_fetch_add(&s->dec_attempts, cur_att - prev_attempts, __ATOMIC_RELAXED);
            prev_attempts = cur_att;
        }
        sp2_seq_complete(s, local_seq, local_enq_ns,
                         cb.pay, cb.got_mpdu ? cb.pay_len : 0u, cb.ts_ms);
    }

    const ofdm_stage_stats_t *st = ofdm_rx_stats(rx);
    pthread_mutex_lock(&s->o_mu);
    s->rx_fcs_ok += st->fcs_ok;
    s->workers_done++;
    if (s->workers_done >= SP2_WORKERS) {
        /* Drain any remaining reorder entries on clean shutdown. */
        for (size_t i = 0; i < SP2_REORDER_SLOTS; i++) {
            sp2_reorder_slot_t *rs = &s->reorder[(s->o_next_seq + i) % SP2_REORDER_SLOTS];
            if (rs->ready && rs->len > 0) sp2_out_push_locked(s, rs->data, rs->len, rs->ts_ms);
            rs->ready = 0;
        }
    }
    pthread_cond_broadcast(&s->o_cv);
    pthread_mutex_unlock(&s->o_mu);

    ofdm_rx_destroy(rx);
    return NULL;
}

static void sp2_note_clip(sp2_ctx_t *s, ofdm_rx_t *sq_rx)
{
    if (!sq_rx) return;
    uint64_t ce = ofdm_rx_stats(sq_rx)->clip_events;
    uint64_t prev = __atomic_load_n(&s->clip_events, __ATOMIC_RELAXED);
    while (ce > prev && !__atomic_compare_exchange_n(&s->clip_events, &prev, ce, 0,
                                                     __ATOMIC_RELAXED, __ATOMIC_RELAXED)) { }
    if (ce > prev) __atomic_store_n(&s->last_clip_us, sp2_now_us(), __ATOMIC_RELEASE);
}

static void sp2_squelch_feed(sp2_ctx_t *s, ofdm_rx_t *sq_rx, const int8_t *iq,
                             size_t n_samps, uint8_t fmt)
{
    if (s->forced_ant < 0 && fmt == FIQ1_FMT_IQ8X4) {
        ofdm_squelch_feed_div4_cb(sq_rx, iq, n_samps, fmt, sp2_on_burst4, s);
    } else if (ofdm_rx_dual_enabled(sq_rx, fmt)) {
        ofdm_squelch_feed_div_cb(sq_rx, iq, n_samps, fmt, sp2_on_burst2, s);
    } else {
        ofdm_squelch_feed_cb(sq_rx, iq, n_samps, fmt, sp2_on_burst, s);
    }
    sp2_note_clip(s, sq_rx);
}

static void sp2_squelch_flush(sp2_ctx_t *s, ofdm_rx_t *sq_rx, uint8_t fmt)
{
    if (s->forced_ant < 0 && fmt == FIQ1_FMT_IQ8X4) {
        ofdm_squelch_flush_div4_cb(sq_rx, sp2_on_burst4, s);
    } else if (ofdm_rx_dual_enabled(sq_rx, fmt)) {
        ofdm_squelch_flush_div_cb(sq_rx, sp2_on_burst2, s);
    } else {
        ofdm_squelch_flush_cb(sq_rx, sp2_on_burst, s);
    }
}

#ifdef __ANDROID__

#define SP2_URBS            128
#define SP2_CHUNK_FRAMES    64u
#define SP2_RADIO_FRAME_MAX 32768u
#define SP2_HOOK_MAGIC      0x494a444fu
#define SP2_IQP_MAGIC       0x31505149u
#define SP2_IQP_STATS_MAGIC 0x53505149u
#define SP2_IQP_FMT_IQ8X4   4u
#define SP2_IQP_FMT_MASK    0x0fu
#define SP2_IQP_F_CONTINUE  0x0002u
#define SP2_IQP_F_KEEP      0x0004u
#define SP2_IQP_F_CACHED    0x0008u
#define SP2_IQP_F_HOLD      0x0020u
#define SP2_IQP_F_FOUR      0x0080u
#define SP2_IQP_F_BW(c)     (((uint32_t)(c) & 15u) << 8)
#define SP2_IQP_F_STRIDE(w) (((uint32_t)(w) & 15u) << 12)
#define SP2_STATUS_N(st)    ((st) & 0xffffu)
#define SP2_STATUS_FMT(st)  (((st) >> 16) & 0xffu)
#define SP2_CMD_STREAM      15u

typedef struct { uint32_t magic, cmd, a[4]; } sp2_req_t;
typedef struct { uint32_t magic, cmd, status, len; } sp2_rsp_t;

struct sp2_iqp_hdr {
    uint32_t magic;
    uint16_t seq;
    uint8_t  fmt;
    uint8_t  shift;
    uint16_t n;
    uint16_t peak;
    uint32_t lost;
};

struct sp2_iqp_stats {
    uint32_t magic, frames, samples, lost, ticks;
    uint32_t pack_cycles_lo, pack_cycles_hi, cycles_per_tick, ccr, max_backlog;
    uint32_t usb_cycles_lo, usb_cycles_hi, paused, pauses;
};

/* File-scope URB arrays avoid clang -Wgnu-variable-sized-type-not-at-end. */
static struct usbdevfs_urb g_sp2_in_urbs[SP2_URBS];
static struct usbdevfs_urb g_sp2_out_urb;

#define SP2_FBS1_URBS      16
#define SP2_FBS1_URB_SZ    32768u
#define SP2_FBS1_PKT_MAX   262144u
static struct usbdevfs_urb g_sp2_fbs1_urbs[SP2_FBS1_URBS];

static void sp2_fbs1_agc_tick(sp2_ctx_t *s, sp2_rx_gain_t *rxg,
                              uint32_t ant_mask, const falcon_dsp_burst_hdr_t *hdr,
                              int is_keepalive, int ka_has_burst_pwr, int has_recent_rx,
                              int *cur_gain_db, uint64_t *last_gain_up_us,
                              uint64_t *last_gain_dn_us, uint64_t *last_gain_wr_us)
{
    uint64_t now_us = sp2_now_us();
    /* 100 ms post-SET_GAIN blanking lets in-flight URBs, SPI, FEM LNA & DCOC settle. */
    if (*last_gain_wr_us > 0u && now_us < *last_gain_wr_us + 100000ULL) {
        return;
    }
    int any_clip = 0;
    for (unsigned a = 0u; a < 4u; a++) {
        if ((hdr->ant_mask & (1u << a)) && hdr->clip_pct[a] >= SP2_CLIP_EXCL_PCT) {
            any_clip = 1;
            break;
        }
    }
    if (any_clip) {
        __atomic_store_n(&s->last_clip_us, now_us, __ATOMIC_RELEASE);
    }
    if (!s->agc_en) return;

    int new_db = *cur_gain_db;
    uint32_t obs_pwr = hdr->rxdfe_pwr;
    if (any_clip && obs_pwr <= SP2_RXG_HIGH) {
        obs_pwr = SP2_RXG_HIGH + 1000u;
    }
    if (!sp2_rx_gain_step_obs_rx(rxg, obs_pwr, is_keepalive, ka_has_burst_pwr,
                                 has_recent_rx, *cur_gain_db, &new_db)) {
        return;
    }
    if (new_db > *cur_gain_db && !any_clip &&
        *last_gain_up_us > 0u && now_us < *last_gain_up_us + 200000ULL) {
        /* Keep cooldown on gain raises; re-sync rxg->down so it never drifts from cur_gain_db. */
        rxg->down = sp2_rx_gain_db_to_down(*cur_gain_db);
        sp2_rx_gain_written(rxg);
        return;
    }
    if (new_db < *cur_gain_db && !any_clip && obs_pwr < SP2_RXG_CLIP &&
        *last_gain_dn_us > 0u && now_us < *last_gain_dn_us + 200000ULL) {
        /* Matching 200 ms cooldown on non-clip attenuations prevents limit-cycle swings. */
        rxg->down = sp2_rx_gain_db_to_down(*cur_gain_db);
        sp2_rx_gain_written(rxg);
        return;
    }
    if (s2_live_set_gain(&s->dsp_live, ant_mask, new_db) == 0) {
        int prev_db = *cur_gain_db;
        sp2_rx_gain_written(rxg);
        *cur_gain_db = new_db;
        *last_gain_wr_us = now_us;
        if (new_db > prev_db) *last_gain_up_us = now_us;
        if (new_db < prev_db) *last_gain_dn_us = now_us;
        __atomic_store_n(&s->live_gain_db, new_db, __ATOMIC_RELAXED);
    } else {
        rxg->down = sp2_rx_gain_db_to_down(*cur_gain_db);
        sp2_rx_gain_written(rxg);
    }
}

typedef struct {
    int fd;
    int ep_in;
    int ep_out;
    sp2_req_t out_req;
    uint8_t *buf;
    unsigned head;
    unsigned pos;
    unsigned len;
    int have;
    int queued;
    int out_busy;
} sp2_usb_t;

static int sp2_urb_submit(int fd, struct usbdevfs_urb *u, int ep, void *data, int len)
{
    memset(u, 0, sizeof(*u));
    u->type = USBDEVFS_URB_TYPE_BULK;
    u->endpoint = (unsigned char)ep;
    u->buffer = data;
    u->buffer_length = len;
    return ioctl(fd, USBDEVFS_SUBMITURB, u);
}

static int sp2_submit_in(sp2_usb_t *u, unsigned i)
{
    if (sp2_urb_submit(u->fd, &g_sp2_in_urbs[i], u->ep_in,
                       u->buf + (size_t)i * SP2_RADIO_FRAME_MAX,
                       (int)SP2_RADIO_FRAME_MAX) < 0) {
        return -1;
    }
    u->queued++;
    return 0;
}

static struct usbdevfs_urb *sp2_reap(sp2_usb_t *u, int ms, const volatile int *stop)
{
    for (;;) {
        struct usbdevfs_urb *urb = NULL;
        if (ioctl(u->fd, USBDEVFS_REAPURBNDELAY, &urb) == 0) {
            if (urb == &g_sp2_out_urb) u->out_busy = 0;
            else u->queued--;
            return urb;
        }
        if (errno != EAGAIN) return NULL;
        if (stop && __atomic_load_n(stop, __ATOMIC_ACQUIRE)) return NULL;
        struct pollfd p = { .fd = u->fd, .events = POLLOUT };
        int pr = poll(&p, 1, ms);
        if (pr <= 0 || (p.revents & ~POLLOUT)) return NULL;
    }
}

static void sp2_queue_stop(sp2_usb_t *u)
{
    for (int i = 0; i < SP2_URBS; i++) (void)ioctl(u->fd, USBDEVFS_DISCARDURB, &g_sp2_in_urbs[i]);
    if (u->out_busy) (void)ioctl(u->fd, USBDEVFS_DISCARDURB, &g_sp2_out_urb);
    while ((u->queued > 0 || u->out_busy) && sp2_reap(u, 500, NULL)) { }
}

static int sp2_ask(sp2_usb_t *u, const sp2_req_t *q)
{
    if (u->out_busy) return -1;
    u->out_req = *q;
    if (sp2_urb_submit(u->fd, &g_sp2_out_urb, u->ep_out, &u->out_req, (int)sizeof(u->out_req)) < 0) {
        return -1;
    }
    u->out_busy = 1;
    return 0;
}

static int sp2_read_exact(sp2_usb_t *u, void *dst, unsigned n, const volatile int *stop)
{
    uint8_t *o = (uint8_t *)dst;
    while (n > 0) {
        if (u->have && u->pos < u->len) {
            unsigned c = u->len - u->pos < n ? u->len - u->pos : n;
            memcpy(o, u->buf + (size_t)((u->head + SP2_URBS - 1u) % SP2_URBS) * SP2_RADIO_FRAME_MAX + u->pos, c);
            o += c;
            n -= c;
            u->pos += c;
            continue;
        }
        if (u->have) {
            u->have = 0;
            if (sp2_submit_in(u, (u->head + SP2_URBS - 1u) % SP2_URBS) < 0) return -1;
        }
        struct usbdevfs_urb *urb = sp2_reap(u, 1000, stop);
        if (!urb || urb->status != 0) return -1;
        if (urb == &g_sp2_out_urb) continue;
        if (urb != &g_sp2_in_urbs[u->head]) return -1;
        u->len = (unsigned)urb->actual_length;
        u->pos = 0;
        u->have = 1;
        u->head = (u->head + 1u) % SP2_URBS;
    }
    return 0;
}

/* Unconditional raw-ADC peak/saturation sensing across raw USB IQ frames.
 * Runs regardless of squelch burst detection so heavy saturation can never blind AGC. */
static void sp2_sample_raw_adc(sp2_ctx_t *s, const uint8_t *iq8x4, uint32_t n_samps)
{
    const int8_t *samples = (const int8_t *)iq8x4;
    const uint32_t sn = (n_samps > 256u) ? 256u : n_samps;
    if (sn == 0u) return;

    int start_a = 0, end_a = 4;
    if (s->forced_ant >= 0) {
        start_a = s->forced_ant & 3;
        end_a = start_a + 1;
    }

    int have_clean = 0;
    uint64_t best_clean_ac = 0u;
    uint32_t best_clean_peak = 0u, best_clean_sat = 0u;

    int have_clip = 0;
    uint32_t best_clip_sat = 0xFFFFFFFFu, best_clip_peak = 0xFFFFFFFFu;
    uint64_t best_clip_ac = 0u;

    for (int a = start_a; a < end_a; a++) {
        const size_t off = (size_t)(a * 2);
        int64_t si = 0, sq = 0;
        uint64_t sum_sq = 0, sat_cnt = 0;
        uint32_t peak = 0;
        for (uint32_t i = 0; i < sn; i++) {
            int32_t iv = samples[(size_t)i * 8u + off];
            int32_t qv = samples[(size_t)i * 8u + off + 1u];
            si += iv;
            sq += qv;
            sum_sq += (uint64_t)(iv * iv + qv * qv);
            uint32_t ai = (uint32_t)(iv < 0 ? -iv : iv);
            uint32_t aq = (uint32_t)(qv < 0 ? -qv : qv);
            uint32_t ap = ai > aq ? ai : aq;
            if (ap > peak) peak = ap;
            if (ai >= 122u || aq >= 122u) sat_cnt++;
        }
        uint64_t dc_e = (uint64_t)(si * si + sq * sq) / (uint64_t)sn;
        uint64_t ac_e = (sum_sq > dc_e) ? (sum_sq - dc_e) : 0u;
        if (peak < 112u) {
            if (!have_clean || ac_e > best_clean_ac ||
                (ac_e == best_clean_ac && peak < best_clean_peak)) {
                have_clean = 1;
                best_clean_ac = ac_e;
                best_clean_peak = peak;
                best_clean_sat = (uint32_t)sat_cnt;
            }
        } else {
            if (!have_clip || sat_cnt < best_clip_sat ||
                (sat_cnt == best_clip_sat && peak < best_clip_peak) ||
                (sat_cnt == best_clip_sat && peak == best_clip_peak && ac_e > best_clip_ac)) {
                have_clip = 1;
                best_clip_sat = (uint32_t)sat_cnt;
                best_clip_peak = peak;
                best_clip_ac = ac_e;
            }
        }
    }

    uint32_t f_peak = have_clean ? best_clean_peak : best_clip_peak;
    uint32_t f_sat = have_clean ? best_clean_sat : best_clip_sat;
    if (f_peak > s->agc_raw_peak) s->agc_raw_peak = f_peak;
    s->agc_raw_sat += (uint64_t)f_sat;
    s->agc_raw_cnt += (uint64_t)sn;
    if (f_peak >= 120u) {
        __atomic_store_n(&s->last_clip_us, sp2_now_us(), __ATOMIC_RELEASE);
    }
}

static void sp2_resolve_hook_path(char *out, size_t cap)
{
    const char *e1 = getenv("FALCON_RADIO_HOOK_PATH");
    if (e1 && *e1) { snprintf(out, cap, "%s", e1); return; }
    const char *e2 = getenv("FALCON_HOOK_PATH");
    if (e2 && *e2) { snprintf(out, cap, "%s", e2); return; }
    char exe[512];
    exe[0] = '\0';
    ssize_t n = readlink("/proc/self/exe", exe, sizeof(exe) - 1u);
    if (n > 0) exe[n] = '\0';
    if (iqcap_resolve_hook_path(n > 0 ? exe : NULL, out, cap) != 0) {
        /* Leave the preferred (exe-relative) or default path in out for the ENOENT message. */
        if (out[0] == '\0') snprintf(out, cap, "%s", IQCAP_HOOK_DEFAULT_PATH);
    }
}

static int sp2_read_thermal_c(int *out_c)
{
    /* Non-blocking sysfs thermal_zone read only: never fork/exec popen("logcat")
     * while streaming RF over SCHED_FIFO USB xHCI. */
    DIR *d = opendir("/sys/class/thermal");
    if (d) {
        int best = -1;
        struct dirent *e;
        while ((e = readdir(d)) != NULL) {
            if (strncmp(e->d_name, "thermal_zone", 12) != 0) continue;
            char p[300], b[32];
            snprintf(p, sizeof(p), "/sys/class/thermal/%s/temp", e->d_name);
            int fd = open(p, O_RDONLY | O_CLOEXEC);
            if (fd < 0) continue;
            ssize_t n = read(fd, b, sizeof(b) - 1);
            close(fd);
            if (n <= 0) continue;
            b[n] = '\0';
            int v = (int)strtol(b, NULL, 10);
            if (v > 1000) v /= 1000;
            if (v > best && v < 150) best = v;
        }
        closedir(d);
        if (best >= 0) { *out_c = best; return 0; }
    }
    return -1;
}

static void *sp2_watchdog_thread(void *arg)
{
    sp2_ctx_t *s = (sp2_ctx_t *)arg;
    unsigned ticks = 0;
    int hot_streak = 0;
    while (!__atomic_load_n(&s->stop, __ATOMIC_ACQUIRE)) {
        struct timespec req = { .tv_sec = 0, .tv_nsec = 500000000L };
        nanosleep(&req, NULL);
        if (__atomic_load_n(&s->stop, __ATOMIC_ACQUIRE)) break;

        if (access(s->flying_path, F_OK) == 0) {
            sp2_fatal(s, ECANCELED, "O4 aircraft armed -- stopped SDR & restoring O4");
            break;
        }
        if ((++ticks % 10u) == 0u) {
            int tc = 0;
            if (sp2_read_thermal_c(&tc) == 0) {
                __atomic_store_n(&s->thermal_c, tc, __ATOMIC_RELEASE);
                if (tc >= IQCAP_THERMAL_CUTOFF_C) {
                    if (++hot_streak >= 2) {
                        char msg[128];
                        snprintf(msg, sizeof(msg),
                                 "Thermal protection: SoC %d C >= %d C -- stopped SDR & restoring O4",
                                 tc, IQCAP_THERMAL_CUTOFF_C);
                        sp2_fatal(s, ECANCELED, msg);
                        break;
                    }
                } else {
                    hot_streak = 0;
                    if (tc >= IQCAP_THERMAL_WARN_C) {
                        char msg[128];
                        snprintf(msg, sizeof(msg),
                                 "ch %d %d MHz | %d dB | WARN SoC %d C",
                                 s->channel, s->bw_mhz, s->gain_db, tc);
                        sp2_set_status(s, msg);
                    }
                }
            }
        }
    }
    return NULL;
}

static int sp2_stream_chunk(sp2_ctx_t *s, sp2_usb_t *u, const sp2_req_t *q, const sp2_req_t *next,
                            uint8_t *fbuf, ofdm_rx_t *sq_rx, uint32_t *frames_good)
{
    sp2_rsp_t r;
    if (sp2_read_exact(u, &r, (unsigned)sizeof(r), &s->stop) < 0 ||
        r.magic != SP2_HOOK_MAGIC || r.cmd != SP2_CMD_STREAM) {
        return -1;
    }
    uint32_t nf = SP2_STATUS_N(r.status);
    uint32_t fmt = SP2_STATUS_FMT(r.status);
    uint32_t fbytes = nf * 8u + (uint32_t)sizeof(struct sp2_iqp_hdr);
    if (fmt != SP2_IQP_FMT_IQ8X4 || fbytes > SP2_RADIO_FRAME_MAX) return -1;
    if (next && sp2_ask(u, next) < 0) return -1;

    for (uint32_t i = 0; i < q->a[0]; i++) {
        if (sp2_read_exact(u, fbuf, fbytes, &s->stop) < 0) return -1;
        struct sp2_iqp_hdr fh;
        memcpy(&fh, fbuf, sizeof(fh));
        if (fh.magic != SP2_IQP_MAGIC || (fh.fmt & SP2_IQP_FMT_MASK) != SP2_IQP_FMT_IQ8X4 ||
            (uint32_t)fh.n * 8u + (uint32_t)sizeof(fh) > fbytes) {
            return -1;
        }
        const uint8_t *iq = fbuf + sizeof(fh);
        /* Unconditional raw-ADC peak/saturation sensing every 4th USB frame (never burst-gated). */
        if (((s->raw_frame_ctr++) & 3u) == 0u && fh.n >= 64u) {
            sp2_sample_raw_adc(s, iq, fh.n);
        }
        /* Zero-copy inline NEON SDOT squelch with per-burst 4-ant non-clipping selection. */
        sp2_squelch_feed(s, sq_rx, (const int8_t *)iq, fh.n, FIQ1_FMT_IQ8X4);
        (*frames_good)++;
    }

    struct sp2_iqp_stats st;
    if (sp2_read_exact(u, &st, (unsigned)sizeof(st), &s->stop) < 0 ||
        st.magic != SP2_IQP_STATS_MAGIC) {
        return -1;
    }
    __atomic_fetch_add(&s->usb_lost, st.lost, __ATOMIC_RELAXED);
    return 0;
}

static int sp2_send_gapless_gain(sp2_ctx_t *s, sp2_usb_t *u, int db)
{
    static uint8_t gmsg[256];
    size_t glen = iqcap_radio_build_gapless_gain_msg(gmsg, sizeof(gmsg), db);
    if (glen == 0 || u->out_busy) return -1;
    if (sp2_urb_submit(u->fd, &g_sp2_out_urb, u->ep_out, gmsg, (int)glen) < 0) return -1;
    u->out_busy = 1;
    sp2_rsp_t grsp;
    if (sp2_read_exact(u, &grsp, (unsigned)sizeof(grsp), &s->stop) < 0 ||
        grsp.magic != SP2_HOOK_MAGIC || grsp.cmd != 8u || grsp.status != 19u || grsp.len != 0u) {
        return -1;
    }
    return 0;
}

static void *sp2_usb_feeder_thread(void *arg)
{
    sp2_ctx_t *s = (sp2_ctx_t *)arg;
    /* OpenOFDM PR #24: pin USB reader to Core 2 with SCHED_FIFO prio 10 + xhci/dwc3 IRQ affinity */
    sp2_pin_core(2);
    sp2_pin_xhci_irq(2);
    struct sched_param sp = { .sched_priority = 10 };
    (void)pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);

    /* Stage 2A ("FBL2") / Stage 1 ("FBS1") bare-metal DSP async USB 3.0 stream path */
    if (s->loaded_kind == S2_LOADED_DSP || s->loaded_kind == S2_LOADED_DSP_S2A) {
        int cur_gain_db = sp2_rx_gain_clamp_db(s->gain_db);
        uint32_t init_down = sp2_rx_gain_db_to_down(cur_gain_db);
        sp2_rx_gain_t rxg;
        sp2_rx_gain_init(&rxg, init_down);
        __atomic_store_n(&s->live_gain_db, cur_gain_db, __ATOMIC_RELAXED);

        uint32_t ant_mask = (s->forced_ant >= 0) ? (1u << (s->forced_ant & 3)) : 0x0fu;
        uint32_t stream_fmt = (s->loaded_kind == S2_LOADED_DSP_S2A)
            ? FALCON_DSP_FMT_S2A_LLR4 : FALCON_DSP_FMT_INT8;
        if (s2_live_start_stream(&s->dsp_live, ant_mask, (uint32_t)s->bw_mhz,
                                 rxg.down, stream_fmt) != 0) {
            sp2_fatal(s, EIO, "sparrow2_sdr: FALCON_STREAM start failed");
            goto out;
        }

        uint8_t *urb_mem = (uint8_t *)malloc((size_t)SP2_FBS1_URBS * SP2_FBS1_URB_SZ);
        uint8_t *pkt_buf = (uint8_t *)malloc(SP2_FBS1_PKT_MAX);
        if (!urb_mem || !pkt_buf) {
            free(pkt_buf);
            free(urb_mem);
            sp2_fatal(s, ENOMEM, "sparrow2_sdr: out of memory for FBS1 USB ring");
            goto out;
        }

        int active[SP2_FBS1_URBS];
        memset(active, 0, sizeof(active));
        int inflight = 0, hard_errs = 0;
        int got_first_ka = 0, got_first_burst = 0;
        size_t pkt_len = 0u, pkt_want = 0u;
        int pkt_is_fbl2 = 0;
        uint16_t prev_d2_ovr = 0u, prev_dsp_drop = 0u, prev_s2a_sig_f = 0u;
        uint16_t prev_dsp_to = 0u, prev_sq_hits = 0u;
        uint16_t prev_err_stf = 0u, prev_err_lsig = 0u, prev_err_htsig = 0u, prev_s2a_skip = 0u;
        uint8_t prev_skip_c = 0u, prev_skip_p = 0u, prev_skip_m = 0u, prev_skip_w = 0u;
        uint64_t last_gain_up_us = 0u;
        uint64_t last_gain_dn_us = 0u;
        uint64_t last_gain_wr_us = 0u;
        uint64_t last_rx_ok_us = 0u;
        uint64_t prev_fcs_ok = __atomic_load_n(&s->fcs_ok, __ATOMIC_RELAXED);
        FILE *dump_fp = NULL;
        uint32_t dump_rem = 0u;
        uint32_t dump_written = 0u;
        if (access("/data/local/tmp/falcon_dump_s1", F_OK) == 0) {
            (void)unlink("/data/local/tmp/falcon_dump_s1");
            dump_fp = fopen("/data/local/tmp/live_s1.fbs1", "wb");
            if (dump_fp) dump_rem = 250u;
        }
        const int ep_in = s->dsp_live.ep_in;
        const int ufd = s->dsp_live.usb_fd;

        for (int i = 0; i < SP2_FBS1_URBS; i++) {
            memset(&g_sp2_fbs1_urbs[i], 0, sizeof(g_sp2_fbs1_urbs[i]));
            g_sp2_fbs1_urbs[i].type = USBDEVFS_URB_TYPE_BULK;
            g_sp2_fbs1_urbs[i].endpoint = (unsigned char)ep_in;
            g_sp2_fbs1_urbs[i].buffer = urb_mem + (size_t)i * SP2_FBS1_URB_SZ;
            g_sp2_fbs1_urbs[i].buffer_length = (int)SP2_FBS1_URB_SZ;
            g_sp2_fbs1_urbs[i].usercontext = (void *)(uintptr_t)i;
            errno = 0;
            if (ioctl(ufd, USBDEVFS_SUBMITURB, &g_sp2_fbs1_urbs[i]) != 0) {
                int e = errno;
                vlog("s2_loader: DSP FBS1 SUBMITURB[%d] failed ep=0x%02x len=%u errno=%d (%s)",
                     i, ep_in, SP2_FBS1_URB_SZ, e, strerror(e));
                sp2_fatal(s, e ? e : EIO, "sparrow2_sdr: DSP FBS1 SUBMITURB failed");
                break;
            }
            active[i] = 1;
            inflight++;
        }

        while (!__atomic_load_n(&s->stop, __ATOMIC_ACQUIRE) && inflight > 0) {
            struct pollfd pfd = { .fd = ufd, .events = POLLOUT };
            errno = 0;
            int prc = poll(&pfd, 1, 50);
            if (prc < 0) {
                int e = errno;
                if (e == EINTR || e == EAGAIN) continue;
                vlog("s2_loader: DSP FBS1 poll failed ep=0x%02x rc=%d errno=%d (%s)",
                     ep_in, prc, e, strerror(e));
                sp2_fatal(s, e ? e : EIO, "sparrow2_sdr: DSP FBS1 poll failed");
                break;
            }
            if (prc == 0) continue; /* Idle wait is never fatal */

            struct usbdevfs_urb *reaped = NULL;
            errno = 0;
            int rrc = ioctl(ufd, USBDEVFS_REAPURBNDELAY, &reaped);
            if (rrc != 0) {
                int e = errno;
                if (e == EAGAIN || e == EINTR) continue;
                vlog("s2_loader: DSP FBS1 REAPURBNDELAY failed ep=0x%02x rc=%d errno=%d (%s)",
                     ep_in, rrc, e, strerror(e));
                if (e == ENODEV || e == ESHUTDOWN || e == ENXIO || ++hard_errs >= 5) {
                    sp2_fatal(s, e ? e : EIO, "sparrow2_sdr: DSP FBS1 USB reap failed");
                    break;
                }
                continue;
            }

            int idx = (int)(uintptr_t)reaped->usercontext;
            if (idx >= 0 && idx < SP2_FBS1_URBS) active[idx] = 0;
            inflight--;

            if (reaped->status != 0) {
                int st = (reaped->status < 0) ? -reaped->status : reaped->status;
                pkt_len = 0u;
                pkt_want = 0u;
                if (st == ETIMEDOUT || st == EAGAIN || st == EINTR || st == ENOENT) {
                    /* Non-fatal transient/idle status */
                } else if (st == ENODEV || st == ESHUTDOWN || st == ENXIO) {
                    vlog("s2_loader: DSP FBS1 USB disconnect ep=0x%02x len=%d rc=%d errno=%d (%s)",
                         ep_in, reaped->actual_length, reaped->status, st, strerror(st));
                    sp2_fatal(s, st, "sparrow2_sdr: DSP FBS1 USB disconnected");
                    break;
                } else {
                    hard_errs++;
                    vlog("s2_loader: DSP FBS1 URB error ep=0x%02x len=%d rc=%d errno=%d (%s) (err %d/5)",
                         ep_in, reaped->actual_length, reaped->status, st, strerror(st), hard_errs);
                    if (hard_errs >= 5) {
                        sp2_fatal(s, st ? st : EIO, "sparrow2_sdr: DSP FBS1 USB read failed");
                        break;
                    }
                }
            } else {
                hard_errs = 0;
                const uint8_t *src = (const uint8_t *)reaped->buffer;
                size_t actual = (reaped->actual_length > 0) ? (size_t)reaped->actual_length : 0u;
                size_t off = 0u;

                while (off < actual && !__atomic_load_n(&s->stop, __ATOMIC_ACQUIRE)) {
                    if (pkt_want == 0u) {
                        size_t need = FALCON_DSP_HDR_SIZE - pkt_len;
                        size_t take = (actual - off < need) ? (actual - off) : need;
                        memcpy(pkt_buf + pkt_len, src + off, take);
                        pkt_len += take;
                        off += take;
                        if (pkt_len < FALCON_DSP_HDR_SIZE) continue;

                        uint32_t magic32 = 0u;
                        memcpy(&magic32, pkt_buf, 4u);
                        if (magic32 == FALCON_DSP_LLR_MAGIC) {
                            falcon_dsp_llr_hdr_t lh;
                            memcpy(&lh, pkt_buf, sizeof(lh));
                            if (falcon_dsp_llr_hdr_validate(&lh) != 0) {
                                pkt_len = 0u; pkt_want = 0u; pkt_is_fbl2 = 0; break;
                            }
                            size_t pb = falcon_dsp_llr_payload_bytes(&lh);
                            if (FALCON_DSP_LLR_HDR_SIZE + pb > SP2_FBS1_PKT_MAX) {
                                pkt_len = 0u; pkt_want = 0u; pkt_is_fbl2 = 0; break;
                            }
                            pkt_is_fbl2 = 1;
                            pkt_want = FALCON_DSP_LLR_HDR_SIZE + pb;
                        } else {
                            falcon_dsp_burst_hdr_t hdr;
                            memcpy(&hdr, pkt_buf, sizeof(hdr));
                            pkt_is_fbl2 = 0;
                            if (falcon_dsp_hdr_is_keepalive(&hdr)) {
                                pkt_want = FALCON_DSP_HDR_SIZE + falcon_dsp_ka_payload_bytes(&hdr);
                            } else if (falcon_dsp_hdr_validate(&hdr) == 0) {
                                size_t pb = falcon_dsp_payload_bytes(&hdr);
                                if (FALCON_DSP_HDR_SIZE + pb > SP2_FBS1_PKT_MAX) {
                                    pkt_len = 0u;
                                    pkt_want = 0u;
                                    break;
                                }
                                pkt_want = FALCON_DSP_HDR_SIZE + pb;
                            } else {
                                /* Invalid header / misalignment: drop remainder and resync at boundary */
                                pkt_len = 0u;
                                pkt_want = 0u;
                                break;
                            }
                        }
                    }

                    if (pkt_want > pkt_len) {
                        size_t need = pkt_want - pkt_len;
                        size_t take = (actual - off < need) ? (actual - off) : need;
                        memcpy(pkt_buf + pkt_len, src + off, take);
                        pkt_len += take;
                        off += take;
                    }

                    if (pkt_want > 0u && pkt_len == pkt_want && pkt_is_fbl2) {
                        falcon_dsp_llr_hdr_t lh;
                        memcpy(&lh, pkt_buf, sizeof(lh));
                        __atomic_store_n(&s->live_ant_mask, (uint32_t)(lh.ant_mask & 0x0fu), __ATOMIC_RELAXED);
                        uint8_t cur_ovr8 = falcon_dsp_llr_hdr_d2_ovr(&lh);
                        if ((uint16_t)cur_ovr8 != (prev_d2_ovr & 0xffu)) {
                            uint8_t delta8 = (uint8_t)(cur_ovr8 - (uint8_t)(prev_d2_ovr & 0xffu));
                            __atomic_fetch_add(&s->d2_ovr, (uint64_t)delta8, __ATOMIC_RELAXED);
                            prev_d2_ovr = (uint16_t)((prev_d2_ovr & 0xff00u) | cur_ovr8);
                        }
                        falcon_dsp_burst_hdr_t agc_h;
                        memset(&agc_h, 0, sizeof(agc_h));
                        agc_h.ant_mask = lh.ant_mask;
                        agc_h.rxdfe_pwr = lh.pwr;
                        if ((lh.flags & FALCON_LLR_FLAG_CLIP) != 0u) {
                            for (unsigned a = 0u; a < 4u; a++) {
                                if (lh.ant_mask & (1u << a)) {
                                    agc_h.clip_pct[a] = SP2_CLIP_EXCL_PCT;
                                    break;
                                }
                            }
                        }
                        last_rx_ok_us = sp2_now_us();
                        sp2_fbs1_agc_tick(s, &rxg, ant_mask, &agc_h, 0, 0, 1,
                                          &cur_gain_db, &last_gain_up_us, &last_gain_dn_us,
                                          &last_gain_wr_us);
                        __atomic_fetch_add(&s->bursts, 1u, __ATOMIC_RELAXED);
                        size_t pb = falcon_dsp_llr_payload_bytes(&lh);
                        pthread_mutex_lock(&s->b_mu);
                        if (s->b_count < SP2_BURST_SLOTS && !s->burst_q[s->b_tail].busy &&
                            pb <= sizeof(s->burst_q[s->b_tail].fbl2_buf)) {
                            sp2_burst_slot_t *slot = &s->burst_q[s->b_tail];
                            slot->is_native = 0u;
                            slot->is_fbl2 = 1u;
                            slot->has_raw4 = 0u;
                            slot->fbl2_hdr = lh;
                            slot->n_raw = pb;
                            memcpy(slot->fbl2_buf, pkt_buf + FALCON_DSP_LLR_HDR_SIZE, pb);
                            slot->seq = s->b_next_seq++;
                            slot->enq_ns = sp2_now_ns();
                            slot->busy = 1;
                            s->b_tail = (s->b_tail + 1u) % SP2_BURST_SLOTS;
                            s->b_count++;
                            if ((uint32_t)s->b_count > s->q_max_win) s->q_max_win = (uint32_t)s->b_count;
                            pthread_cond_signal(&s->b_cv);
                        } else {
                            __atomic_fetch_add(&s->b_drops, 1u, __ATOMIC_RELAXED);
                        }
                        pthread_mutex_unlock(&s->b_mu);
                        pkt_len = 0u;
                        pkt_want = 0u;
                        pkt_is_fbl2 = 0;
                    } else if (pkt_want > 0u && pkt_len == pkt_want) {
                        falcon_dsp_burst_hdr_t hdr;
                        memcpy(&hdr, pkt_buf, sizeof(hdr));
                        int is_ka = falcon_dsp_hdr_is_keepalive(&hdr);
                        uint16_t cur_ovr = falcon_dsp_hdr_d2_ovr(&hdr);
                        if (cur_ovr != prev_d2_ovr) {
                            uint16_t delta = (uint16_t)(cur_ovr - prev_d2_ovr);
                            __atomic_fetch_add(&s->d2_ovr, (uint64_t)delta, __ATOMIC_RELAXED);
                            prev_d2_ovr = cur_ovr;
                        }
                        if (is_ka) {
                            uint16_t cur_drop = falcon_dsp_hdr_ka_dsp_drop(&hdr);
                            if (cur_drop != prev_dsp_drop) {
                                uint16_t delta = (uint16_t)(cur_drop - prev_dsp_drop);
                                __atomic_fetch_add(&s->dsp_drop, (uint64_t)delta, __ATOMIC_RELAXED);
                                prev_dsp_drop = cur_drop;
                            }
                            uint16_t cur_sf = falcon_dsp_hdr_ka_s2a_sig_f(&hdr);
                            if (cur_sf != prev_s2a_sig_f) {
                                uint16_t delta = (uint16_t)(cur_sf - prev_s2a_sig_f);
                                __atomic_fetch_add(&s->s2a_sig_f, (uint64_t)delta, __ATOMIC_RELAXED);
                                prev_s2a_sig_f = cur_sf;
                            }
                            int has_prof = ((hdr.flags & FALCON_DSP_FLAG_KA_PROF) != 0u) &&
                                           (pkt_len >= FALCON_DSP_HDR_SIZE + FALCON_DSP_PROF_SIZE);
                            uint16_t sq_delta = 0u;
                            if (has_prof) {
                                falcon_dsp_prof_t prof;
                                memcpy(&prof, pkt_buf + FALCON_DSP_HDR_SIZE, sizeof(prof));
                                __atomic_store_n(&s->prof_dsp_us_avg, (uint32_t)prof.dsp_us_avg, __ATOMIC_RELAXED);
                                uint32_t dmax_cur = __atomic_load_n(&s->prof_dsp_us_max, __ATOMIC_RELAXED);
                                if ((uint32_t)prof.dsp_us_max > dmax_cur)
                                    __atomic_store_n(&s->prof_dsp_us_max, (uint32_t)prof.dsp_us_max, __ATOMIC_RELAXED);
                                __atomic_store_n(&s->prof_usb_us_avg, (uint32_t)prof.usb_us_avg, __ATOMIC_RELAXED);
                                uint32_t umax_cur = __atomic_load_n(&s->prof_usb_us_max, __ATOMIC_RELAXED);
                                if ((uint32_t)prof.usb_us_max > umax_cur)
                                    __atomic_store_n(&s->prof_usb_us_max, (uint32_t)prof.usb_us_max, __ATOMIC_RELAXED);
                                __atomic_store_n(&s->prof_nf_pwr, prof.nf_pwr, __ATOMIC_RELAXED);
                                for (unsigned a = 0u; a < 4u; a++)
                                    __atomic_store_n(&s->prof_ant_pwr[a], prof.ant_pwr[a], __ATOMIC_RELAXED);
                                if (prof.dsp_to != prev_dsp_to) {
                                    uint16_t delta = (uint16_t)(prof.dsp_to - prev_dsp_to);
                                    __atomic_fetch_add(&s->prof_dsp_to, (uint64_t)delta, __ATOMIC_RELAXED);
                                    prev_dsp_to = prof.dsp_to;
                                }
                                if (prof.sq_hits != prev_sq_hits) {
                                    sq_delta = (uint16_t)(prof.sq_hits - prev_sq_hits);
                                    __atomic_fetch_add(&s->prof_sq_hits, (uint64_t)sq_delta, __ATOMIC_RELAXED);
                                    prev_sq_hits = prof.sq_hits;
                                }
                            }
                            if (has_prof && (hdr.flags & FALCON_DSP_FLAG_KA_S2A_PROF) != 0u &&
                                pkt_len >= FALCON_DSP_HDR_SIZE + FALCON_DSP_PROF_SIZE + FALCON_DSP_S2A_PROF_SIZE) {
                                falcon_dsp_s2a_prof_t s2ap;
                                memcpy(&s2ap, pkt_buf + FALCON_DSP_HDR_SIZE + FALCON_DSP_PROF_SIZE, sizeof(s2ap));
                                __atomic_store_n(&s->prof_m7_us_avg, (uint32_t)s2ap.m7_us_avg, __ATOMIC_RELAXED);
                                uint32_t m7max_cur = __atomic_load_n(&s->prof_m7_us_max, __ATOMIC_RELAXED);
                                if ((uint32_t)s2ap.m7_us_max > m7max_cur)
                                    __atomic_store_n(&s->prof_m7_us_max, (uint32_t)s2ap.m7_us_max, __ATOMIC_RELAXED);
                                if (s2ap.err_stf != prev_err_stf) {
                                    __atomic_fetch_add(&s->s2a_err_stf, (uint64_t)(uint16_t)(s2ap.err_stf - prev_err_stf), __ATOMIC_RELAXED);
                                    prev_err_stf = s2ap.err_stf;
                                }
                                if (s2ap.err_lsig != prev_err_lsig) {
                                    __atomic_fetch_add(&s->s2a_err_lsig, (uint64_t)(uint16_t)(s2ap.err_lsig - prev_err_lsig), __ATOMIC_RELAXED);
                                    prev_err_lsig = s2ap.err_lsig;
                                }
                                if (s2ap.err_htsig != prev_err_htsig) {
                                    __atomic_fetch_add(&s->s2a_err_htsig, (uint64_t)(uint16_t)(s2ap.err_htsig - prev_err_htsig), __ATOMIC_RELAXED);
                                    prev_err_htsig = s2ap.err_htsig;
                                }
                                if (s2ap.s2a_skip != prev_s2a_skip) {
                                    __atomic_fetch_add(&s->s2a_skip, (uint64_t)(uint16_t)(s2ap.s2a_skip - prev_s2a_skip), __ATOMIC_RELAXED);
                                    prev_s2a_skip = s2ap.s2a_skip;
                                }
                                if (s2ap.skip_catchup != prev_skip_c) {
                                    __atomic_fetch_add(&s->s2a_skip_catchup, (uint64_t)(uint8_t)(s2ap.skip_catchup - prev_skip_c), __ATOMIC_RELAXED);
                                    prev_skip_c = s2ap.skip_catchup;
                                }
                                if (s2ap.skip_pre_stale != prev_skip_p) {
                                    __atomic_fetch_add(&s->s2a_skip_pre, (uint64_t)(uint8_t)(s2ap.skip_pre_stale - prev_skip_p), __ATOMIC_RELAXED);
                                    prev_skip_p = s2ap.skip_pre_stale;
                                }
                                if (s2ap.skip_mid_stale != prev_skip_m) {
                                    __atomic_fetch_add(&s->s2a_skip_mid, (uint64_t)(uint8_t)(s2ap.skip_mid_stale - prev_skip_m), __ATOMIC_RELAXED);
                                    prev_skip_m = s2ap.skip_mid_stale;
                                }
                                if (s2ap.skip_wait_to != prev_skip_w) {
                                    __atomic_fetch_add(&s->s2a_skip_wait, (uint64_t)(uint8_t)(s2ap.skip_wait_to - prev_skip_w), __ATOMIC_RELAXED);
                                    prev_skip_w = s2ap.skip_wait_to;
                                }
                            }
                            uint64_t now_ka_us = sp2_now_us();
                            uint64_t fcs_now = __atomic_load_n(&s->fcs_ok, __ATOMIC_RELAXED);
                            if (fcs_now > prev_fcs_ok) {
                                prev_fcs_ok = fcs_now;
                                last_rx_ok_us = now_ka_us;
                            }
                            int has_recent_rx = (last_rx_ok_us > 0u &&
                                                 now_ka_us < last_rx_ok_us + 2000000ULL);
                            int ka_clip = (hdr.rxdfe_pwr >= SP2_RXG_CLIP);
                            if (!ka_clip) {
                                for (unsigned a = 0u; a < 4u; a++) {
                                    if ((hdr.ant_mask & (1u << a)) &&
                                        hdr.clip_pct[a] >= SP2_CLIP_EXCL_PCT) {
                                        ka_clip = 1;
                                        break;
                                    }
                                }
                            }
                            int ka_burst_pwr = ((hdr.flags & FALCON_DSP_FLAG_KA_BURST_PWR) != 0u &&
                                                sq_delta > 0u && hdr.rxdfe_pwr > 0u);
                            int live_burst_active = (last_rx_ok_us > 0u &&
                                                     now_ka_us < last_rx_ok_us + 500000ULL);
                            if (!live_burst_active || ka_clip) {
                                sp2_fbs1_agc_tick(s, &rxg, ant_mask, &hdr, 1, ka_burst_pwr,
                                                  has_recent_rx, &cur_gain_db, &last_gain_up_us,
                                                  &last_gain_dn_us, &last_gain_wr_us);
                            }
                            if (!got_first_ka) {
                                got_first_ka = 1;
                                if (has_prof) {
                                    vlog("s2_loader: first FBS1 keepalive: seq=%u bw=%u ant_mask=0x%02x pwr=%u wr=%u dsp=%u "
                                         "m7_us=%u/%u dsp_us=%u/%u usb_us=%u/%u dsp_to=%llu sq_hits=%llu nf_pwr=%u",
                                         (unsigned)hdr.seq, (unsigned)hdr.bw_mhz, (unsigned)hdr.ant_mask,
                                         (unsigned)hdr.rxdfe_pwr, (unsigned)hdr.ts_ticks,
                                         (unsigned)((hdr.flags & FALCON_DSP_FLAG_DSP_ALIVE) ? 1u : 0u),
                                         __atomic_load_n(&s->prof_m7_us_avg, __ATOMIC_RELAXED),
                                         __atomic_load_n(&s->prof_m7_us_max, __ATOMIC_RELAXED),
                                         __atomic_load_n(&s->prof_dsp_us_avg, __ATOMIC_RELAXED),
                                         __atomic_load_n(&s->prof_dsp_us_max, __ATOMIC_RELAXED),
                                         __atomic_load_n(&s->prof_usb_us_avg, __ATOMIC_RELAXED),
                                         __atomic_load_n(&s->prof_usb_us_max, __ATOMIC_RELAXED),
                                         (unsigned long long)__atomic_load_n(&s->prof_dsp_to, __ATOMIC_RELAXED),
                                         (unsigned long long)__atomic_load_n(&s->prof_sq_hits, __ATOMIC_RELAXED),
                                         __atomic_load_n(&s->prof_nf_pwr, __ATOMIC_RELAXED));
                                } else {
                                    vlog("s2_loader: first FBS1 keepalive: seq=%u bw=%u ant_mask=0x%02x pwr=%u wr=%u dsp=%u",
                                         (unsigned)hdr.seq, (unsigned)hdr.bw_mhz, (unsigned)hdr.ant_mask,
                                         (unsigned)hdr.rxdfe_pwr, (unsigned)hdr.ts_ticks,
                                         (unsigned)((hdr.flags & FALCON_DSP_FLAG_DSP_ALIVE) ? 1u : 0u));
                                }
                            }
                        } else if (falcon_dsp_hdr_validate(&hdr) == 0) {
                            uint64_t now_b_us = sp2_now_us();
                            uint64_t fcs_now = __atomic_load_n(&s->fcs_ok, __ATOMIC_RELAXED);
                            if (fcs_now > prev_fcs_ok) {
                                prev_fcs_ok = fcs_now;
                                last_rx_ok_us = now_b_us;
                            }
                            int has_recent_rx = (last_rx_ok_us > 0u &&
                                                 now_b_us < last_rx_ok_us + 2000000ULL);
                            sp2_fbs1_agc_tick(s, &rxg, ant_mask, &hdr, 0, 0, has_recent_rx,
                                              &cur_gain_db, &last_gain_up_us, &last_gain_dn_us,
                                              &last_gain_wr_us);
                            if (!got_first_burst) {
                                got_first_burst = 1;
                                vlog("s2_loader: first FBS1: seq=%u bw=%u n_samps=%u ant_mask=0x%02x gain=%d shift=%u,%u,%u,%u pwr=%u",
                                     (unsigned)hdr.seq, (unsigned)hdr.bw_mhz, (unsigned)hdr.n_samps,
                                     (unsigned)hdr.ant_mask, cur_gain_db,
                                     (unsigned)hdr.shift[0], (unsigned)hdr.shift[1],
                                     (unsigned)hdr.shift[2], (unsigned)hdr.shift[3],
                                     (unsigned)hdr.rxdfe_pwr);
                            }
                            __atomic_fetch_add(&s->bursts, 1u, __ATOMIC_RELAXED);
                            __atomic_fetch_add(&s->nat_nsamps_sum, (uint64_t)hdr.n_samps, __ATOMIC_RELAXED);
                            __atomic_fetch_add(&s->nat_nsamps_cnt, 1u, __ATOMIC_RELAXED);
                            if (dump_fp && dump_rem > 0u) {
                                uint32_t plen = (uint32_t)pkt_len;
                                (void)fwrite(&plen, 4, 1, dump_fp);
                                (void)fwrite(pkt_buf, 1, pkt_len, dump_fp);
                                dump_written++;
                                if (--dump_rem == 0u) {
                                    fclose(dump_fp);
                                    dump_fp = NULL;
                                    vlog("s2_loader: dumped %u raw FBS1 bursts to /data/local/tmp/live_s1.fbs1",
                                         dump_written);
                                }
                            }
                            const uint8_t *pbuf = pkt_buf + FALCON_DSP_HDR_SIZE;
                            pthread_mutex_lock(&s->b_mu);
                            if (s->b_count < SP2_BURST_SLOTS && !s->burst_q[s->b_tail].busy) {
                                sp2_burst_slot_t *slot = &s->burst_q[s->b_tail];
                                slot->is_native = 1u;
                                slot->is_fbl2 = 0u;
                                slot->has_raw4 = 0u;
                                slot->nat_fmt = hdr.fmt;
                                slot->nat_ant_mask = hdr.ant_mask;
                                __atomic_store_n(&s->live_ant_mask, (uint32_t)(hdr.ant_mask & 0x0fu), __ATOMIC_RELAXED);
                                slot->nat_gain_db = (int16_t)cur_gain_db;
                                slot->n_raw = hdr.n_samps;
                                size_t bps_ant = (hdr.fmt == FALCON_DSP_FMT_INT8) ? 2u : 4u;
                                size_t copy_bytes = (size_t)hdr.n_samps * bps_ant;
                                if (copy_bytes > sizeof(slot->nat_buf[0])) copy_bytes = sizeof(slot->nat_buf[0]);
                                size_t poff = 0u;
                                for (unsigned a = 0u; a < 4u; a++) {
                                    slot->nat_shift[a] = hdr.shift[a];
                                    if (!(hdr.ant_mask & (1u << a))) continue;
                                    memcpy(slot->nat_buf[a], pbuf + poff, copy_bytes);
                                    poff += (size_t)hdr.n_samps * bps_ant;
                                }
                                slot->seq = s->b_next_seq++;
                                slot->enq_ns = sp2_now_ns();
                                slot->busy = 1;
                                s->b_tail = (s->b_tail + 1u) % SP2_BURST_SLOTS;
                                s->b_count++;
                                if ((uint32_t)s->b_count > s->q_max_win) s->q_max_win = (uint32_t)s->b_count;
                                pthread_cond_signal(&s->b_cv);
                            } else {
                                __atomic_fetch_add(&s->b_drops, 1u, __ATOMIC_RELAXED);
                            }
                            pthread_mutex_unlock(&s->b_mu);
                        }
                        pkt_len = 0u;
                        pkt_want = 0u;
                    }
                }
                if (actual < SP2_FBS1_URB_SZ && pkt_len > 0u) {
                    /* Clean short-packet transfer boundary */
                    pkt_len = 0u;
                    pkt_want = 0u;
                }
            }

            if (!__atomic_load_n(&s->stop, __ATOMIC_ACQUIRE)) {
                reaped->buffer_length = (int)SP2_FBS1_URB_SZ;
                reaped->actual_length = 0;
                reaped->status = 0;
                errno = 0;
                if (ioctl(ufd, USBDEVFS_SUBMITURB, reaped) != 0) {
                    int e = errno;
                    vlog("s2_loader: DSP FBS1 resubmit failed ep=0x%02x len=%u errno=%d (%s)",
                         ep_in, SP2_FBS1_URB_SZ, e, strerror(e));
                    sp2_fatal(s, e ? e : EIO, "sparrow2_sdr: DSP FBS1 resubmit failed");
                    break;
                }
                if (idx >= 0 && idx < SP2_FBS1_URBS) active[idx] = 1;
                inflight++;
            }
        }

        /* Clean teardown before freeing DMA-visible URB buffer */
        if (s->dsp_live.streaming) {
            struct { uint32_t magic, op, a0, a1, a2, a3; } stop_cmd = {
                0x53325533u, S2_USB_OP_FALCON_STOP, 0u, 0u, 0u, 0u
            };
            struct usbdevfs_bulktransfer sb = {
                .ep = (unsigned)s->dsp_live.ep_out,
                .len = sizeof(stop_cmd),
                .timeout = 250,
                .data = &stop_cmd,
            };
            (void)ioctl(ufd, USBDEVFS_BULK, &sb);
            s->dsp_live.streaming = 0;
        }
        for (int i = 0; i < SP2_FBS1_URBS; i++) {
            if (active[i]) (void)ioctl(ufd, USBDEVFS_DISCARDURB, &g_sp2_fbs1_urbs[i]);
        }
        uint64_t disc_dl = sp2_now_us() + 150000ULL;
        while (inflight > 0 && sp2_now_us() < disc_dl) {
            struct usbdevfs_urb *reaped = NULL;
            if (ioctl(ufd, USBDEVFS_REAPURBNDELAY, &reaped) == 0) inflight--;
            else usleep(1000);
        }
        if (dump_fp) {
            fclose(dump_fp);
            dump_fp = NULL;
            vlog("s2_loader: dumped %u raw FBS1 bursts to /data/local/tmp/live_s1.fbs1", dump_written);
        }
        free(pkt_buf);
        free(urb_mem);
        goto out;
    }

    sp2_usb_t *u = (sp2_usb_t *)calloc(1, sizeof(*u));
    uint8_t *fbuf = (uint8_t *)malloc(SP2_RADIO_FRAME_MAX);
    ofdm_cfg_t sq_cfg;
    memset(&sq_cfg, 0, sizeof(sq_cfg));
    sq_cfg.phy_mode = OFDM_PHY_AUTO;
    /* Per-burst 4-ant non-clipping diversity in auto mode; explicit single-ant lock otherwise. */
    sq_cfg.ant_sel = (s->forced_ant >= 0) ? s->forced_ant : OFDM_ANT_AUTO;
    sq_cfg.mac_filter = 1;
    sq_cfg.ant_shared = s->ant_shared;
    ofdm_rx_t *sq_rx = ofdm_rx_create(&sq_cfg);
    if (!u || !fbuf || !sq_rx) {
        ofdm_rx_destroy(sq_rx);
        free(fbuf);
        free(u);
        sp2_fatal(s, ENOMEM, "sparrow2_sdr: out of memory in USB reader");
        goto out;
    }
    u->buf = (uint8_t *)malloc((size_t)SP2_URBS * SP2_RADIO_FRAME_MAX);
    if (!u->buf) {
        ofdm_rx_destroy(sq_rx);
        free(fbuf);
        free(u);
        sp2_fatal(s, ENOMEM, "sparrow2_sdr: cannot allocate 4 MiB USB ring");
        goto out;
    }

    int ep_in = 0, ep_out = 0;
    u->fd = iqcap_radio_open_hooked(&ep_in, &ep_out, &s->stop_sig);
    if (u->fd < 0) {
        free(u->buf);
        ofdm_rx_destroy(sq_rx);
        free(fbuf);
        free(u);
        sp2_fatal(s, EIO, "sparrow2_sdr: cannot open hooked Sparrow2 USB interface 10");
        goto out;
    }
    u->ep_in = ep_in;
    u->ep_out = ep_out;

    if (iqcap_radio_park_and_tune(u->fd, u->ep_in, u->ep_out, s->freq_mhz, s->gain_db, &s->stop_sig) < 0) {
        (void)iqcap_radio_restore_and_park(u->fd, u->ep_in, u->ep_out);
        close(u->fd);
        free(u->buf);
        ofdm_rx_destroy(sq_rx);
        free(fbuf);
        free(u);
        sp2_fatal(s, EIO, "sparrow2_sdr: failed parking/tuning Sparrow2");
        goto out;
    }

    /* Fixed manual gain ONLY: IQP_F_FAST_GAIN OFF and IQP_F_CP_OFFLOAD OFF. */
    uint32_t flags = SP2_IQP_F_CACHED | SP2_IQP_F_HOLD | SP2_IQP_F_FOUR |
                     SP2_IQP_F_BW(s->bw_code) | SP2_IQP_F_KEEP;
    if (s->bw_code == 5u) flags |= SP2_IQP_F_STRIDE(4u);
    uint32_t samps_per_frame = (SP2_RADIO_FRAME_MAX - 1024u - (unsigned)sizeof(struct sp2_iqp_hdr)) / 8u;

    int tries = 0;
    sp2_agc_t agc;
    sp2_agc_init(&agc, s->agc_en, s->gain_db);
    int cur_gain = agc.gain_db;
    __atomic_store_n(&s->live_gain_db, cur_gain, __ATOMIC_RELAXED);
    s->agc_rms_sum = 0.0;
    s->agc_rms_cnt = 0u;
    s->agc_peak = 0u;
    s->agc_bursts_win = 0u;
    s->agc_raw_peak = 0u;
    s->agc_raw_sat = 0u;
    s->agc_raw_cnt = 0u;
    s->raw_frame_ctr = 0u;
    if (s->forced_ant >= 0) {
        ofdm_rx_set_ant(sq_rx, s->forced_ant);
        __atomic_store_n(&s->active_ant, s->forced_ant, __ATOMIC_RELAXED);
    } else {
        ofdm_rx_set_ant(sq_rx, OFDM_ANT_AUTO);
    }

    while (!__atomic_load_n(&s->stop, __ATOMIC_ACQUIRE)) {
        u->head = u->pos = u->len = 0;
        u->have = u->queued = u->out_busy = 0;
        uint32_t frames_good = 0;
        int ok = 1;

        for (unsigned i = 0; i < SP2_URBS; i++) {
            if (sp2_submit_in(u, i) < 0) { ok = 0; break; }
        }
        sp2_req_t first = { SP2_HOOK_MAGIC, SP2_CMD_STREAM, { SP2_CHUNK_FRAMES, 0x0fu, samps_per_frame, flags } };
        sp2_req_t more = first;
        more.a[3] |= SP2_IQP_F_CONTINUE;
        sp2_req_t last = first;
        last.a[0] = 1u;
        last.a[3] = (last.a[3] | SP2_IQP_F_CONTINUE) & ~SP2_IQP_F_KEEP;
        sp2_req_t q = first;

        if (ok && sp2_ask(u, &q) < 0) ok = 0;

        while (ok && !__atomic_load_n(&s->stop, __ATOMIC_ACQUIRE)) {
            int want_gain = cur_gain;
            uint64_t now_g = sp2_now_us();
            uint64_t prev_eval = agc.last_eval_us;
            int prev_have = agc.have_eval;
            double w_rms = s->agc_rms_cnt ? (s->agc_rms_sum / (double)s->agc_rms_cnt) : 0.0;
            uint32_t w_peak = s->agc_peak;
            int w_bursts = (s->agc_bursts_win > 0u);
            uint32_t w_raw_peak = s->agc_raw_peak;
            uint32_t w_raw_clip_pm = s->agc_raw_cnt
                                         ? (uint32_t)((s->agc_raw_sat * 1000ULL) / s->agc_raw_cnt)
                                         : 0u;
            int do_gain = sp2_agc_step_ex(&agc, now_g, w_rms, w_peak,
                                          w_raw_peak, w_raw_clip_pm, w_bursts, &want_gain);
            if (agc.have_eval != prev_have || agc.last_eval_us != prev_eval) {
                s->agc_rms_sum = 0.0;
                s->agc_rms_cnt = 0u;
                s->agc_peak = 0u;
                s->agc_bursts_win = 0u;
                s->agc_raw_peak = 0u;
                s->agc_raw_sat = 0u;
                s->agc_raw_cnt = 0u;
            }
            if (do_gain && want_gain != cur_gain) {
                /* Gapless gain update matching mods/analog/view/radio.c: drain current
                 * chunk with next=NULL, issue CMD_WRITE, re-issue more immediately. */
                if (sp2_stream_chunk(s, u, &q, NULL, fbuf, sq_rx, &frames_good) < 0 ||
                    sp2_send_gapless_gain(s, u, want_gain) < 0 ||
                    sp2_ask(u, &more) < 0) {
                    ok = 0;
                } else {
                    cur_gain = want_gain;
                    __atomic_store_n(&s->live_gain_db, cur_gain, __ATOMIC_RELAXED);
                    q = more;
                }
            } else {
                if (sp2_stream_chunk(s, u, &q, &more, fbuf, sq_rx, &frames_good) < 0) {
                    ok = 0;
                } else {
                    q = more;
                }
            }
        }

        if (ok) {
            (void)sp2_stream_chunk(s, u, &q, &last, fbuf, sq_rx, &frames_good);
            (void)sp2_stream_chunk(s, u, &last, NULL, fbuf, sq_rx, &frames_good);
        }
        sp2_queue_stop(u);

        if (__atomic_load_n(&s->stop, __ATOMIC_ACQUIRE)) break;
        if (frames_good > 500u) tries = 0;
        if (++tries > 3) {
            sp2_fatal(s, EIO, "sparrow2_sdr: USB stream failed 3 times -- restoring O4");
            break;
        }
        s->usb_restarts++;
        usleep(300000);
        uint8_t junk[16384];
        struct usbdevfs_bulktransfer b = { .ep = (unsigned)u->ep_in, .len = sizeof(junk), .timeout = 50, .data = junk };
        while (ioctl(u->fd, USBDEVFS_BULK, &b) > 0) { }
    }

    if (!__atomic_load_n(&s->stop, __ATOMIC_ACQUIRE)) {
        sp2_squelch_flush(s, sq_rx, FIQ1_FMT_IQ8X4);
    }
    (void)iqcap_radio_restore_and_park(u->fd, u->ep_in, u->ep_out);
    close(u->fd);
    /* Free URB buffer strictly after close(fd) so kernel cannot DMA into freed memory. */
    free(u->buf);
    ofdm_rx_destroy(sq_rx);
    free(fbuf);
    free(u);

out:
    __atomic_store_n(&s->feeder_done, 1, __ATOMIC_RELEASE);
    __atomic_store_n(&s->squelch_done, 1, __ATOMIC_RELEASE);
    sp2_signal_all(s);
    return NULL;
}

static void sp2_guardian_spawn(sp2_ctx_t *s)
{
    int pfd[2];
    if (pipe(pfd) != 0) return;
    (void)fcntl(pfd[1], F_SETFD, FD_CLOEXEC);
    pid_t pid = fork();
    if (pid < 0) {
        close(pfd[0]);
        close(pfd[1]);
        return;
    }
    if (pid == 0) {
        /* Guardian ignores group termination signals until parent writes 'K' or dies (pipe EOF). */
        close(pfd[1]);
        if (s->lock_fd >= 0) close(s->lock_fd);
        signal(SIGINT, SIG_IGN);
        signal(SIGTERM, SIG_IGN);
        signal(SIGHUP, SIG_IGN);
        signal(SIGPIPE, SIG_IGN);
        char b = 0;
        ssize_t n;
        do {
            n = read(pfd[0], &b, 1);
        } while (n < 0 && errno == EINTR);
        close(pfd[0]);
        if (n == 1 && b == 'K') _exit(0);
        iqcap_gfsk_back();
        (void)iqcap_radio_stock(1);
        iqcap_remove_boot_id_marker(s->analog_dir);
        _exit(0);
    }
    close(pfd[0]);
    s->guardian_fd = pfd[1];
    s->guardian_pid = pid;
}

static void sp2_guardian_finish(sp2_ctx_t *s, int clean)
{
    if (s->guardian_fd >= 0) {
        if (clean) (void)!write(s->guardian_fd, "K", 1);
        close(s->guardian_fd);
        s->guardian_fd = -1;
    }
    if (s->guardian_pid > 0) {
        (void)waitpid(s->guardian_pid, NULL, 0);
        s->guardian_pid = -1;
    }
}

typedef struct {
    sp2_ctx_t *s;
    const char *assets_dir;
    const char *asset_err;
    const volatile sig_atomic_t *load_stop;
} sp2_fb_ctx_t;

static int sp2_fb_try_boot_dsp(void *ctx, char *err, size_t errlen)
{
    sp2_fb_ctx_t *fc = (sp2_fb_ctx_t *)ctx;
    if (!fc->assets_dir || !fc->assets_dir[0] || (fc->asset_err && fc->asset_err[0])) {
        if (err && errlen) {
            snprintf(err, errlen, "%s",
                     (fc->asset_err && fc->asset_err[0]) ? fc->asset_err : "Stage 1 assets unresolved");
        }
        return -1;
    }
    return s2_live_boot_dsp(&fc->s->dsp_live, fc->assets_dir, fc->load_stop, err, errlen);
}

static int sp2_fb_run_selftest(void *ctx, char *err, size_t errlen)
{
    sp2_fb_ctx_t *fc = (sp2_fb_ctx_t *)ctx;
    return s2_live_selftest_and_start(&fc->s->dsp_live,
                                      (int)fc->s->freq_mhz, fc->s->bw_mhz,
                                      fc->s->gain_db, fc->s->ant_sides,
                                      err, errlen);
}

static int sp2_fb_run_selftest_s2a(void *ctx, char *err, size_t errlen)
{
    sp2_fb_ctx_t *fc = (sp2_fb_ctx_t *)ctx;
    return s2_live_selftest_s2a(&fc->s->dsp_live, err, errlen);
}

static void sp2_fb_halt_reset(void *ctx)
{
    sp2_fb_ctx_t *fc = (sp2_fb_ctx_t *)ctx;
    s2_live_stop_and_close(&fc->s->dsp_live);
}

static int sp2_fb_try_boot_legacy(void *ctx, char *err, size_t errlen)
{
    sp2_fb_ctx_t *fc = (sp2_fb_ctx_t *)ctx;
    return iqcap_radio_load_unmodified(fc->s->hook_path, fc->load_stop, err, errlen);
}

#else /* !__ANDROID__ host offline FIQ1 feeder */

static void *sp2_fiq_feeder_thread(void *arg)
{
    sp2_ctx_t *s = (sp2_ctx_t *)arg;
    if (s->is_fbs1_file || s->is_fbl2_file) {
        uint8_t hraw[32];
        while (!__atomic_load_n(&s->stop, __ATOMIC_ACQUIRE)) {
            uint32_t rec_len = 0u;
            if (s->is_framed_file) {
                if (fread(&rec_len, 4, 1, s->fiq_fp) != 1 || rec_len < 32u) break;
            }
            if (fread(hraw, 1, 32, s->fiq_fp) != 32) break;
            uint32_t mag = 0u;
            memcpy(&mag, hraw, 4);
            if (mag == FALCON_DSP_LLR_MAGIC) {
                falcon_dsp_llr_hdr_t lh;
                memcpy(&lh, hraw, sizeof(lh));
                if (falcon_dsp_llr_hdr_validate(&lh) != 0) break;
                size_t pb = falcon_dsp_llr_payload_bytes(&lh);
                uint8_t *pbuf = (uint8_t *)malloc(pb ? pb : 1u);
                if (!pbuf || fread(pbuf, 1, pb, s->fiq_fp) != pb) { free(pbuf); break; }
                __atomic_fetch_add(&s->bursts, 1u, __ATOMIC_RELAXED);
                pthread_mutex_lock(&s->b_mu);
                while ((s->b_count == SP2_BURST_SLOTS || s->burst_q[s->b_tail].busy) &&
                       !__atomic_load_n(&s->stop, __ATOMIC_ACQUIRE)) {
                    pthread_cond_wait(&s->b_space_cv, &s->b_mu);
                }
                if (!__atomic_load_n(&s->stop, __ATOMIC_ACQUIRE) &&
                    pb <= sizeof(s->burst_q[s->b_tail].fbl2_buf)) {
                    sp2_burst_slot_t *slot = &s->burst_q[s->b_tail];
                    slot->is_native = 0u;
                    slot->is_fbl2 = 1u;
                    slot->has_raw4 = 0u;
                    slot->fbl2_hdr = lh;
                    slot->n_raw = pb;
                    memcpy(slot->fbl2_buf, pbuf, pb);
                    slot->seq = s->b_next_seq++;
                    slot->enq_ns = sp2_now_ns();
                    slot->busy = 1;
                    s->b_tail = (s->b_tail + 1u) % SP2_BURST_SLOTS;
                    s->b_count++;
                    pthread_cond_signal(&s->b_cv);
                }
                pthread_mutex_unlock(&s->b_mu);
                free(pbuf);
                continue;
            }
            falcon_dsp_burst_hdr_t hdr;
            memcpy(&hdr, hraw, sizeof(hdr));
            if (falcon_dsp_hdr_is_keepalive(&hdr)) {
                size_t skip = s->is_framed_file ? (size_t)(rec_len - 32u) : falcon_dsp_ka_payload_bytes(&hdr);
                if (skip > 0u) (void)fseek(s->fiq_fp, (long)skip, SEEK_CUR);
                continue;
            }
            if (falcon_dsp_hdr_validate(&hdr) != 0) break;
            size_t pb = falcon_dsp_payload_bytes(&hdr);
            uint8_t *pbuf = (uint8_t *)malloc(pb ? pb : 1u);
            if (!pbuf || fread(pbuf, 1, pb, s->fiq_fp) != pb) { free(pbuf); break; }
            __atomic_fetch_add(&s->bursts, 1u, __ATOMIC_RELAXED);
            pthread_mutex_lock(&s->b_mu);
            while ((s->b_count == SP2_BURST_SLOTS || s->burst_q[s->b_tail].busy) &&
                   !__atomic_load_n(&s->stop, __ATOMIC_ACQUIRE)) {
                pthread_cond_wait(&s->b_space_cv, &s->b_mu);
            }
            if (!__atomic_load_n(&s->stop, __ATOMIC_ACQUIRE)) {
                sp2_burst_slot_t *slot = &s->burst_q[s->b_tail];
                slot->is_native = 1u;
                slot->is_fbl2 = 0u;
                slot->has_raw4 = 0u;
                slot->nat_fmt = hdr.fmt;
                slot->nat_ant_mask = hdr.ant_mask;
                __atomic_store_n(&s->live_ant_mask, (uint32_t)(hdr.ant_mask & 0x0fu), __ATOMIC_RELAXED);
                slot->nat_gain_db = (int16_t)s->live_gain_db;
                slot->n_raw = hdr.n_samps;
                size_t bps_ant = (hdr.fmt == FALCON_DSP_FMT_INT8) ? 2u : 4u;
                size_t copy_bytes = (size_t)hdr.n_samps * bps_ant;
                if (copy_bytes > sizeof(slot->nat_buf[0])) copy_bytes = sizeof(slot->nat_buf[0]);
                size_t poff = 0u;
                for (unsigned a = 0u; a < 4u; a++) {
                    slot->nat_shift[a] = hdr.shift[a];
                    if (!(hdr.ant_mask & (1u << a))) continue;
                    memcpy(slot->nat_buf[a], pbuf + poff, copy_bytes);
                    poff += (size_t)hdr.n_samps * bps_ant;
                }
                slot->seq = s->b_next_seq++;
                slot->enq_ns = sp2_now_ns();
                slot->busy = 1;
                s->b_tail = (s->b_tail + 1u) % SP2_BURST_SLOTS;
                s->b_count++;
                pthread_cond_signal(&s->b_cv);
            }
            pthread_mutex_unlock(&s->b_mu);
            free(pbuf);
        }
        goto out;
    }
    const uint32_t chunk_samps = 3966u;
    const size_t bps = (s->fiq_fmt == FIQ1_FMT_IQ8X4) ? 8u : 2u;
    uint8_t *buf = (uint8_t *)malloc((size_t)chunk_samps * bps);
    ofdm_cfg_t sq_cfg;
    memset(&sq_cfg, 0, sizeof(sq_cfg));
    sq_cfg.phy_mode = OFDM_PHY_AUTO;
    sq_cfg.ant_sel = (s->forced_ant >= 0) ? s->forced_ant : OFDM_ANT_AUTO;
    sq_cfg.mac_filter = 1;
    sq_cfg.ant_shared = s->ant_shared;
    ofdm_rx_t *sq_rx = ofdm_rx_create(&sq_cfg);
    if (!buf || !sq_rx) {
        ofdm_rx_destroy(sq_rx);
        free(buf);
        sp2_fatal(s, ENOMEM, "sparrow2_sdr: out of memory in FIQ1 feeder");
        goto out;
    }
    if (s->forced_ant < 0 && s->fiq_fmt != FIQ1_FMT_IQ8X4) {
        ofdm_rx_set_ant(sq_rx, OFDM_ANT_BEST);
    }

    while (!__atomic_load_n(&s->stop, __ATOMIC_ACQUIRE) && s->fiq_remaining > 0) {
        uint32_t want = chunk_samps;
        if ((uint64_t)want > s->fiq_remaining) want = (uint32_t)s->fiq_remaining;
        size_t got = fread(buf, bps, want, s->fiq_fp);
        if (got == 0) break;
        sp2_squelch_feed(s, sq_rx, (const int8_t *)buf, got, s->fiq_fmt);
        s->fiq_remaining -= got;
    }
    if (!__atomic_load_n(&s->stop, __ATOMIC_ACQUIRE)) {
        sp2_squelch_flush(s, sq_rx, s->fiq_fmt);
    }
    ofdm_rx_destroy(sq_rx);
    free(buf);

out:
    __atomic_store_n(&s->feeder_done, 1, __ATOMIC_RELEASE);
    __atomic_store_n(&s->squelch_done, 1, __ATOMIC_RELEASE);
    sp2_signal_all(s);
    return NULL;
}

#endif /* __ANDROID__ */

static void sp2_free_ctx(sp2_ctx_t *s)
{
    if (!s) return;
    pthread_mutex_destroy(&s->status_mu);
    pthread_mutex_destroy(&s->b_mu);
    pthread_cond_destroy(&s->b_cv);
    pthread_cond_destroy(&s->b_space_cv);
    pthread_mutex_destroy(&s->o_mu);
    pthread_cond_destroy(&s->o_cv);
    ofdm_ant_shared_destroy(s->ant_shared);
    free(s->burst_q);
    free(s->out_q);
    free(s);
}

static void sparrow2_close(falcon_rx_transport_t *t)
{
    sp2_ctx_t *s = t ? (sp2_ctx_t *)t->priv : NULL;
    if (!s) return;

    __atomic_store_n(&s->stop, 1, __ATOMIC_RELEASE);
    s->stop_sig = 1;
    sp2_signal_all(s);

#ifdef __ANDROID__
    if (s->th_watchdog_started) pthread_join(s->th_watchdog, NULL);
#endif
    if (s->th_feeder_started) pthread_join(s->th_feeder, NULL);
    __atomic_store_n(&s->feeder_done, 1, __ATOMIC_RELEASE);
    __atomic_store_n(&s->squelch_done, 1, __ATOMIC_RELEASE);
    sp2_signal_all(s);
    if (s->th_workers_started) {
        for (int i = 0; i < s->th_workers_started; i++) pthread_join(s->th_workers[i], NULL);
    }

#ifdef __ANDROID__
    if (s->loaded_kind == S2_LOADED_DSP || s->loaded_kind == S2_LOADED_DSP_S2A) {
        s2_live_stop_and_close(&s->dsp_live);
    }
    if (s->radio_loaded) {
        iqcap_gfsk_back();
        (void)iqcap_radio_stock(1);
        iqcap_remove_boot_id_marker(s->analog_dir);
        s->radio_loaded = 0;
    }
    sp2_guardian_finish(s, 1);
    if (s->lock_fd >= 0) {
        close(s->lock_fd);
        s->lock_fd = -1;
    }
#else
    if (s->fiq_fp) {
        fclose(s->fiq_fp);
        s->fiq_fp = NULL;
    }
#endif

    sp2_free_ctx(s);
    t->priv = NULL;
}

static int sparrow2_open(falcon_rx_transport_t *t, falcon_rx_transport_opts_t *opts)
{
    int ch = (opts && opts->channel >= 36 && opts->channel <= 165) ? opts->channel : 149;
    int bw_mhz = (opts && opts->bw_mhz == 20) ? 20 : 10;
    uint32_t freq_mhz = 5000u + (uint32_t)ch * 5u;
    if (freq_mhz < 5470u || freq_mhz > 5969u) {
        snprintf(t->status, sizeof(t->status),
                 "sparrow2_sdr: ch %d (%u MHz) outside Band-4 bounds (5470..5969 MHz)", ch, freq_mhz);
        errno = EINVAL;
        return -1;
    }

    int init_gain = SP2_DEFAULT_GAIN_DB;
    if (opts && opts->gain_set) init_gain = iqcap_clamp_gain_db(opts->gain_db);
    const char *env_gain = getenv("FALCON_GAIN_DB");
    if (env_gain && *env_gain) init_gain = iqcap_clamp_gain_db((int)strtol(env_gain, NULL, 10));

    int init_agc = 1;
    if (opts && opts->agc_set) init_agc = opts->agc_en ? 1 : 0;
    const char *env_agc = getenv("FALCON_SDR_AGC");
    if (env_agc && *env_agc) init_agc = (strtol(env_agc, NULL, 10) != 0);

    int init_ant = -1;
    if (opts && opts->ant_set && opts->ant_sel >= -1 && opts->ant_sel <= 3) {
        init_ant = opts->ant_sel;
    }
    const char *env_ant = getenv("FALCON_SDR_ANT");
    if (env_ant && *env_ant) {
        long ea = strtol(env_ant, NULL, 10);
        if (ea >= -1 && ea <= 3) init_ant = (int)ea;
    }

    sp2_ctx_t *s = (sp2_ctx_t *)calloc(1, sizeof(*s));
    if (!s) { errno = ENOMEM; return -1; }
    s->channel = ch;
    s->bw_mhz = bw_mhz;
    s->freq_mhz = freq_mhz;
    s->bw_code = (bw_mhz == 20) ? 5u : 4u;
    init_gain = sp2_agc_clamp(init_gain);
    s->gain_db = init_gain;
    s->live_gain_db = init_gain;
    s->agc_en = init_agc;
    s->forced_ant = init_ant;
    s->active_ant = (init_ant >= 0) ? init_ant : -1;
    const char *eng_str = (opts && opts->sdr_engine) ? opts->sdr_engine : NULL;
    const char *env_eng = getenv("FALCON_SDR_ENGINE");
    if (env_eng && *env_eng) eng_str = env_eng;
    s->engine_mode = s2_parse_engine_mode(eng_str);

    const char *sides_str = (opts && opts->ant_sides) ? opts->ant_sides : NULL;
    const char *env_sides = getenv("FALCON_ANT_SIDES");
    if (env_sides && *env_sides) sides_str = env_sides;
    s->ant_sides = s2_parse_ant_sides(sides_str);
    s->loaded_kind = S2_LOADED_LEGACY;
#ifdef __ANDROID__
    s->reorder_hold_ns = SP2_REORDER_HOLD_NS;
#else
    /* Offline host replay has no real-time pacing (ASan runs can exceed any wall-clock
     * hold); default to waiting for the in-order head. Tests can set the env below. */
    s->reorder_hold_ns = 0;
#endif
    const char *env_hold = getenv("FALCON_SP2_REORDER_HOLD_MS");
    if (env_hold && *env_hold) {
        char *endp = NULL;
        long hold_ms = strtol(env_hold, &endp, 10);
        if (endp && *endp == '\0' && hold_ms >= 0 && hold_ms <= 1000)
            s->reorder_hold_ns = (uint64_t)hold_ms * 1000000ULL;
    }
    s->t0_us = sp2_now_us();
    s->last_wall_ns = sp2_now_ns();
    s->last_cpu_ns = sp2_cpu_ns();

    pthread_mutex_init(&s->status_mu, NULL);
    pthread_mutex_init(&s->b_mu, NULL);
    sp2_cond_init_mono(&s->b_cv);
    sp2_cond_init_mono(&s->b_space_cv);
    pthread_mutex_init(&s->o_mu, NULL);
    sp2_cond_init_mono(&s->o_cv);

    s->burst_q = (sp2_burst_slot_t *)malloc(SP2_BURST_SLOTS * sizeof(*s->burst_q));
    s->out_q = (sp2_out_slot_t *)malloc(SP2_OUT_SLOTS * sizeof(*s->out_q));
    s->ant_shared = ofdm_ant_shared_create();
    if (!s->burst_q || !s->out_q || !s->ant_shared) {
        sp2_free_ctx(s);
        errno = ENOMEM;
        return -1;
    }

#ifdef __ANDROID__
    s->lock_fd = -1;
    s->guardian_fd = -1;
    s->guardian_pid = -1;

    const char *adir = getenv("FALCON_ANALOG_DIR");
    snprintf(s->analog_dir, sizeof(s->analog_dir), "%s",
             (adir && *adir) ? adir : IQCAP_ANALOG_DEFAULT_DIR);
    sp2_resolve_hook_path(s->hook_path, sizeof(s->hook_path));
    snprintf(s->flying_path, sizeof(s->flying_path), "%s/%s",
             s->analog_dir, IQCAP_FILES_FLYING);

    char err[256] = "";
    errno = 0;
    if (iqcap_check_live_preflight(s->analog_dir, s->hook_path, &s->lock_fd, err, sizeof(err)) != 0) {
        int e = errno ? errno : EIO;
        snprintf(t->status, sizeof(t->status), "sparrow2_sdr: %s", err);
        sp2_free_ctx(s);
        errno = e;
        return -1;
    }

    sp2_guardian_spawn(s);
    if (iqcap_write_boot_id_marker(s->analog_dir) != 0) {
        snprintf(t->status, sizeof(t->status), "sparrow2_sdr: cannot write radio boot_id marker");
        sp2_guardian_finish(s, 1);
        if (s->lock_fd >= 0) close(s->lock_fd);
        sp2_free_ctx(s);
        errno = EIO;
        return -1;
    }
    s->radio_loaded = 1;
    (void)iqcap_gfsk_quiet();

    volatile sig_atomic_t load_stop = 0;
    s->dsp_live.usb_fd = -1;
    char exe_p[512] = "", assets_dir[512] = "", asset_err[256] = "";
    if (s->engine_mode != S2_ENGINE_LEGACY) {
        ssize_t en = readlink("/proc/self/exe", exe_p, sizeof(exe_p) - 1u);
        if (en > 0) exe_p[en] = '\0';
        if (s2_resolve_assets_dir(en > 0 ? exe_p : NULL, assets_dir, sizeof(assets_dir),
                                  asset_err, sizeof(asset_err)) == 0) {
            vlog("s2_loader: resolved Stage 1 assets_dir=%s (exe=%s)",
                 assets_dir, en > 0 ? exe_p : "<unknown>");
        } else {
            vlog("s2_loader: Stage 1 assets unresolved (exe=%s): %s",
                 en > 0 ? exe_p : "<unknown>", asset_err);
        }
    }

    sp2_fb_ctx_t fb_ctx = { s, assets_dir, asset_err, &load_stop };
    const s2_fallback_ops_t fb_ops = {
        .try_boot_dsp       = sp2_fb_try_boot_dsp,
        .run_selftest       = sp2_fb_run_selftest,
        .run_selftest_s2a   = sp2_fb_run_selftest_s2a,
        .halt_and_reset_dsp = sp2_fb_halt_reset,
        .try_boot_legacy    = sp2_fb_try_boot_legacy,
    };
    char load_status[256] = "";
    s->loaded_kind = s2_loader_open_with_fallback(s->engine_mode, &fb_ops, &fb_ctx,
                                                  &s->fell_back_legacy,
                                                  load_status, sizeof(load_status));
    vlog("s2_loader: engine=%s ant_sides=%s -> %s",
         s2_engine_mode_name(s->engine_mode), s2_ant_sides_name(s->ant_sides), load_status);
    if (s->loaded_kind == S2_LOADED_NONE) {
        snprintf(t->status, sizeof(t->status), "sparrow2_sdr: %s", load_status);
        iqcap_gfsk_back();
        (void)iqcap_radio_stock(1);
        iqcap_remove_boot_id_marker(s->analog_dir);
        s->radio_loaded = 0;
        sp2_guardian_finish(s, 1);
        if (s->lock_fd >= 0) close(s->lock_fd);
        sp2_free_ctx(s);
        errno = EIO;
        return -1;
    }

    t->priv = s;
    const char *k_eng_lbl = (s->loaded_kind == S2_LOADED_DSP_S2A)
        ? "DSP Stage 2A (4-ant MRC LLR)"
        : (s->loaded_kind == S2_LOADED_DSP) ? "DSP Stage 1" : "legacy hook";
    snprintf(s->status, sizeof(s->status), "ch %d %d MHz | gain %d dB | %s%s",
             s->channel, s->bw_mhz, s->gain_db, k_eng_lbl,
             s->fell_back_legacy ? " (fallback)" : "");
    snprintf(t->status, sizeof(t->status), "%s", s->status);

    for (int i = 0; i < SP2_WORKERS; i++) {
        if (pthread_create(&s->th_workers[i], NULL, sp2_worker_thread, s) != 0) {
            sparrow2_close(t);
            errno = EAGAIN;
            return -1;
        }
        s->th_workers_started++;
    }
    if (pthread_create(&s->th_feeder, NULL, sp2_usb_feeder_thread, s) != 0) {
        sparrow2_close(t);
        errno = EAGAIN;
        return -1;
    }
    s->th_feeder_started = 1;
    if (pthread_create(&s->th_watchdog, NULL, sp2_watchdog_thread, s) != 0) {
        sparrow2_close(t);
        errno = EAGAIN;
        return -1;
    }
    s->th_watchdog_started = 1;
    return 0;

#else /* !__ANDROID__ host offline FIQ1 mode */
    const char *iq_path = (opts && opts->source && opts->source[0])
                              ? opts->source
                              : getenv("FALCON_SPARROW2_IQ_FILE");
    if (!iq_path || !iq_path[0]) {
        snprintf(t->status, sizeof(t->status),
                 "sparrow2_sdr: Sparrow2 hardware unavailable on host (pass -f file.iq for offline FIQ1 replay)");
        sp2_free_ctx(s);
        errno = ENOTSUP;
        return -1;
    }

    FILE *fp = fopen(iq_path, "rb");
    if (!fp) {
        int e = errno ? errno : ENOENT;
        snprintf(t->status, sizeof(t->status), "sparrow2_sdr: cannot open %s: %s", iq_path, strerror(e));
        sp2_free_ctx(s);
        errno = e;
        return -1;
    }
    uint32_t magic = 0u, magic2 = 0u;
    if (fread(&magic, 1, 4, fp) != 4) {
        fclose(fp);
        snprintf(t->status, sizeof(t->status), "sparrow2_sdr: empty capture %s", iq_path);
        sp2_free_ctx(s);
        errno = EINVAL;
        return -1;
    }
    if (magic != FALCON_DSP_PKT_MAGIC && magic != FALCON_DSP_LLR_MAGIC) {
        if (fread(&magic2, 1, 4, fp) != 4) magic2 = 0u;
    }
    rewind(fp);
    if (magic == FALCON_DSP_LLR_MAGIC || magic2 == FALCON_DSP_LLR_MAGIC) {
        s->fiq_fp = fp;
        s->is_fbl2_file = 1;
        s->is_framed_file = (magic != FALCON_DSP_LLR_MAGIC);
        s->loaded_kind = S2_LOADED_DSP_S2A;
        t->priv = s;
        snprintf(s->status, sizeof(s->status), "offline FBL2 %s (%d MHz)", iq_path, s->bw_mhz);
        snprintf(t->status, sizeof(t->status), "%s", s->status);
    } else if (magic == FALCON_DSP_PKT_MAGIC || magic2 == FALCON_DSP_PKT_MAGIC) {
        s->fiq_fp = fp;
        s->is_fbs1_file = 1;
        s->is_framed_file = (magic != FALCON_DSP_PKT_MAGIC);
        s->loaded_kind = S2_LOADED_DSP;
        t->priv = s;
        snprintf(s->status, sizeof(s->status), "offline FBS1 %s (%d MHz)", iq_path, s->bw_mhz);
        snprintf(t->status, sizeof(t->status), "%s", s->status);
    } else {
        fiq1_hdr_t hdr;
        if (fread(&hdr, 1, sizeof(hdr), fp) != sizeof(hdr) || fiq1_hdr_validate(&hdr) != 0) {
            fclose(fp);
            snprintf(t->status, sizeof(t->status), "sparrow2_sdr: invalid FIQ1 header in %s", iq_path);
            sp2_free_ctx(s);
            errno = EINVAL;
            return -1;
        }
        s->fiq_fp = fp;
        s->fiq_fmt = hdr.fmt;
        s->fiq_remaining = hdr.total_samples;
        s->freq_mhz = hdr.center_freq_mhz;
        s->is_fbs1_file = 0;
        t->priv = s;
        snprintf(s->status, sizeof(s->status), "offline FIQ1 %s (%u MHz)", iq_path, hdr.center_freq_mhz);
        snprintf(t->status, sizeof(t->status), "%s", s->status);
    }

    for (int i = 0; i < SP2_WORKERS; i++) {
        if (pthread_create(&s->th_workers[i], NULL, sp2_worker_thread, s) != 0) {
            sparrow2_close(t);
            errno = EAGAIN;
            return -1;
        }
        s->th_workers_started++;
    }
    if (pthread_create(&s->th_feeder, NULL, sp2_fiq_feeder_thread, s) != 0) {
        sparrow2_close(t);
        errno = EAGAIN;
        return -1;
    }
    s->th_feeder_started = 1;
    return 0;
#endif
}

static int sparrow2_read(falcon_rx_transport_t *t, uint8_t *buf, size_t cap,
                         size_t *len, uint32_t *ts_ms, int timeout_ms)
{
    sp2_ctx_t *s = t ? (sp2_ctx_t *)t->priv : NULL;
    if (!s || !buf || !len) { errno = EINVAL; return -1; }
    *len = 0;
    if (ts_ms) *ts_ms = 0;

    struct timespec dl;
    sp2_deadline_ms(&dl, timeout_ms);

    pthread_mutex_lock(&s->o_mu);
    while (s->o_count == 0) {
        if (s->reorder_hold_ns > 0 && s->reorder_wait_since_ns != 0) {
            sp2_reorder_flush_locked(s, sp2_now_ns());
            if (s->o_count > 0) break;
        }
        int ferr = __atomic_load_n(&s->fatal_errno, __ATOMIC_ACQUIRE);
        if (ferr != 0) {
            pthread_mutex_unlock(&s->o_mu);
            pthread_mutex_lock(&s->status_mu);
            snprintf(t->status, sizeof(t->status), "%s", s->status);
            pthread_mutex_unlock(&s->status_mu);
            errno = ferr;
            return -1;
        }
        if (s->workers_done >= SP2_WORKERS && __atomic_load_n(&s->squelch_done, __ATOMIC_ACQUIRE)) {
            pthread_mutex_unlock(&s->o_mu);
            errno = 0;
            return -1;
        }
        struct timespec wait_dl = dl;
        if (s->reorder_hold_ns > 0 && s->reorder_wait_since_ns != 0) {
            uint64_t rdl_ns = s->reorder_wait_since_ns + s->reorder_hold_ns;
            uint64_t dl_ns = (uint64_t)dl.tv_sec * 1000000000ULL + (uint64_t)dl.tv_nsec;
            if (rdl_ns < dl_ns) {
                wait_dl.tv_sec = (time_t)(rdl_ns / 1000000000ULL);
                wait_dl.tv_nsec = (long)(rdl_ns % 1000000000ULL);
            }
        }
        int wr = pthread_cond_timedwait(&s->o_cv, &s->o_mu, &wait_dl);
        if (wr == ETIMEDOUT) {
            if (s->reorder_hold_ns > 0 && s->reorder_wait_since_ns != 0) {
                sp2_reorder_flush_locked(s, sp2_now_ns());
                if (s->o_count > 0) break;
            }
            uint64_t now_ns = sp2_now_ns();
            uint64_t dl_ns = (uint64_t)dl.tv_sec * 1000000000ULL + (uint64_t)dl.tv_nsec;
            if (now_ns >= dl_ns) {
                pthread_mutex_unlock(&s->o_mu);
                return 0;
            }
        }
    }

    sp2_out_slot_t *slot = &s->out_q[s->o_head];
    size_t n = slot->len;
    if (n > cap) n = cap;
    memcpy(buf, slot->data, n);
    *len = n;
    if (ts_ms) *ts_ms = slot->ts_ms;
    s->o_head = (s->o_head + 1u) % SP2_OUT_SLOTS;
    s->o_count--;
    pthread_mutex_unlock(&s->o_mu);

    pthread_mutex_lock(&s->status_mu);
    snprintf(t->status, sizeof(t->status), "%s", s->status);
    pthread_mutex_unlock(&s->status_mu);
    return 1;
}

static int sparrow2_format_stats(falcon_rx_transport_t *t, char *out, size_t cap)
{
    sp2_ctx_t *s = t ? (sp2_ctx_t *)t->priv : NULL;
    if (!s || !out || cap == 0) return 0;

    uint64_t now_w = sp2_now_ns();
    uint64_t now_c = sp2_cpu_ns();
    uint64_t dw = (now_w > s->last_wall_ns) ? (now_w - s->last_wall_ns) : 0u;
    uint64_t dc = (now_c > s->last_cpu_ns) ? (now_c - s->last_cpu_ns) : 0u;
    double cpu_pct = (dw > 0u) ? ((double)dc * 100.0 / (double)dw) : 0.0;
    s->last_wall_ns = now_w;
    s->last_cpu_ns = now_c;

    int ant = __atomic_load_n(&s->active_ant, __ATOMIC_RELAXED);
    uint64_t bursts = __atomic_load_n(&s->bursts, __ATOMIC_RELAXED);
    uint64_t fcs_ok = __atomic_load_n(&s->fcs_ok, __ATOMIC_RELAXED);
    uint64_t fcs_bad = __atomic_load_n(&s->fcs_bad, __ATOMIC_RELAXED);
    uint64_t usb_lost = __atomic_load_n(&s->usb_lost, __ATOMIC_RELAXED);
    uint64_t ring_drop = __atomic_load_n(&s->b_drops, __ATOMIC_RELAXED);
    uint64_t hdd_r = __atomic_load_n(&s->hdd_retries, __ATOMIC_RELAXED);
    uint64_t hdd_skip = __atomic_load_n(&s->hdd_skipped, __ATOMIC_RELAXED);
    uint64_t last_clip = __atomic_load_n(&s->last_clip_us, __ATOMIC_RELAXED);
    int clip_now = (last_clip != 0 && sp2_now_us() <= last_clip + 2000000ULL) ? 1 : 0;
    uint64_t mrc_r = __atomic_load_n(&s->mrc_retries, __ATOMIC_RELAXED);
    uint64_t mrc_ok = __atomic_load_n(&s->mrc_recovered, __ATOMIC_RELAXED);
    uint64_t mrc_skip = __atomic_load_n(&s->mrc_skipped, __ATOMIC_RELAXED);
    uint64_t dec_att = __atomic_load_n(&s->dec_attempts, __ATOMIC_RELAXED);
    double hdd_pct = dec_att > 0 ? (100.0 * (double)hdd_r / (double)dec_att) : 0.0;
    int tc = __atomic_load_n(&s->thermal_c, __ATOMIC_RELAXED);

    pthread_mutex_lock(&s->b_mu);
    uint32_t q_max = s->q_max_win;
    s->q_max_win = (uint32_t)s->b_count;
    pthread_mutex_unlock(&s->b_mu);

    uint32_t lcopy[SP2_LAT_RING];
    uint32_t lcnt = 0;
    pthread_mutex_lock(&s->o_mu);
    lcnt = s->lat_cnt;
    if (lcnt > 0) memcpy(lcopy, s->lat_ring, lcnt * sizeof(uint32_t));
    uint64_t reorder_to = s->reorder_to;
    uint64_t reorder_drop = s->reorder_drop;
    pthread_mutex_unlock(&s->o_mu);
    double p95_ms = 0.0;
    if (lcnt > 0) {
        for (uint32_t i = 1; i < lcnt; i++) {
            uint32_t key = lcopy[i];
            uint32_t j = i;
            while (j > 0 && lcopy[j - 1u] > key) {
                lcopy[j] = lcopy[j - 1u];
                j--;
            }
            lcopy[j] = key;
        }
        uint32_t idx = (lcnt * 95u) / 100u;
        if (idx >= lcnt) idx = lcnt - 1u;
        p95_ms = (double)lcopy[idx] / 1000.0;
    }

    int n = snprintf(out, cap,
                     "sdr: ant=%d gain=%d agc=%d bw=%u bursts=%llu fcs_ok=%llu fcs_bad=%llu salv=%llu "
                     "usb_lost=%llu ring_drop=%llu cpu_pct=%.1f q_max=%u p95_ms=%.1f hdd_pct=%.1f "
                     "hdd_skip=%llu mrc_retry=%llu mrc_ok=%llu mrc_skip=%llu reorder_to=%llu reorder_drop=%llu clip=%d",
                     ant, __atomic_load_n(&s->live_gain_db, __ATOMIC_RELAXED), s->agc_en,
                     (unsigned)s->bw_code,
                     (unsigned long long)bursts,
                     (unsigned long long)fcs_ok,
                     (unsigned long long)fcs_bad,
                     (unsigned long long)__atomic_load_n(&s->salvaged_sbs, __ATOMIC_RELAXED),
                     (unsigned long long)usb_lost,
                     (unsigned long long)ring_drop,
                     cpu_pct, q_max, p95_ms, hdd_pct,
                     (unsigned long long)hdd_skip,
                     (unsigned long long)mrc_r, (unsigned long long)mrc_ok,
                     (unsigned long long)mrc_skip,
                     (unsigned long long)reorder_to, (unsigned long long)reorder_drop,
                     clip_now);
    if (n > 0 && (size_t)n < cap &&
        (s->loaded_kind == S2_LOADED_DSP || s->loaded_kind == S2_LOADED_DSP_S2A)) {
        uint32_t d_avg = __atomic_load_n(&s->prof_dsp_us_avg, __ATOMIC_RELAXED);
        uint32_t d_max = __atomic_exchange_n(&s->prof_dsp_us_max, 0u, __ATOMIC_RELAXED);
        uint32_t m7_avg = __atomic_load_n(&s->prof_m7_us_avg, __ATOMIC_RELAXED);
        uint32_t m7_max = __atomic_exchange_n(&s->prof_m7_us_max, 0u, __ATOMIC_RELAXED);
        uint32_t u_avg = __atomic_load_n(&s->prof_usb_us_avg, __ATOMIC_RELAXED);
        uint32_t u_max = __atomic_exchange_n(&s->prof_usb_us_max, 0u, __ATOMIC_RELAXED);
        uint64_t ns_sum = __atomic_load_n(&s->nat_nsamps_sum, __ATOMIC_RELAXED);
        uint64_t ns_cnt = __atomic_load_n(&s->nat_nsamps_cnt, __ATOMIC_RELAXED);
        uint32_t ns_avg = ns_cnt ? (uint32_t)(ns_sum / ns_cnt) : 0u;
        int64_t  cfo_sum = __atomic_load_n(&s->cfo_hz_sum, __ATOMIC_RELAXED);
        uint64_t cfo_cnt = __atomic_load_n(&s->cfo_hz_cnt, __ATOMIC_RELAXED);
        double   cfo_khz = cfo_cnt ? ((double)cfo_sum / (1000.0 * (double)cfo_cnt)) : 0.0;
        int m = snprintf(out + n, cap - (size_t)n,
                         " s2a=%d s2a_ok=%llu ldpc_ok=%llu s2a_sig_f=%llu"
                         " m7_us=%u/%u s2a_err=%llu/%llu/%llu s2a_skip=%llu(%llu/%llu/%llu/%llu)"
                         " d2_ovr=%llu dsp_us=%u/%u usb_us=%u/%u dsp_to=%llu sq_hits=%llu nf_pwr=%u ant_pwr=%u,%u,%u,%u"
                         " ns_avg=%u sync_f=%llu sig_f=%llu trunc=%llu cfo_khz=%.1f",
                         s->loaded_kind == S2_LOADED_DSP_S2A ? 1 : 0,
                         (unsigned long long)__atomic_load_n(&s->s2a_ok, __ATOMIC_RELAXED),
                         (unsigned long long)__atomic_load_n(&s->ldpc_ok, __ATOMIC_RELAXED),
                         (unsigned long long)__atomic_load_n(&s->s2a_sig_f, __ATOMIC_RELAXED),
                         m7_avg, m7_max,
                         (unsigned long long)__atomic_load_n(&s->s2a_err_stf, __ATOMIC_RELAXED),
                         (unsigned long long)__atomic_load_n(&s->s2a_err_lsig, __ATOMIC_RELAXED),
                         (unsigned long long)__atomic_load_n(&s->s2a_err_htsig, __ATOMIC_RELAXED),
                         (unsigned long long)__atomic_load_n(&s->s2a_skip, __ATOMIC_RELAXED),
                         (unsigned long long)__atomic_load_n(&s->s2a_skip_catchup, __ATOMIC_RELAXED),
                         (unsigned long long)__atomic_load_n(&s->s2a_skip_pre, __ATOMIC_RELAXED),
                         (unsigned long long)__atomic_load_n(&s->s2a_skip_mid, __ATOMIC_RELAXED),
                         (unsigned long long)__atomic_load_n(&s->s2a_skip_wait, __ATOMIC_RELAXED),
                         (unsigned long long)__atomic_load_n(&s->d2_ovr, __ATOMIC_RELAXED),
                         d_avg, d_max, u_avg, u_max,
                         (unsigned long long)__atomic_load_n(&s->prof_dsp_to, __ATOMIC_RELAXED),
                         (unsigned long long)__atomic_load_n(&s->prof_sq_hits, __ATOMIC_RELAXED),
                         __atomic_load_n(&s->prof_nf_pwr, __ATOMIC_RELAXED),
                         __atomic_load_n(&s->prof_ant_pwr[0], __ATOMIC_RELAXED),
                         __atomic_load_n(&s->prof_ant_pwr[1], __ATOMIC_RELAXED),
                         __atomic_load_n(&s->prof_ant_pwr[2], __ATOMIC_RELAXED),
                         __atomic_load_n(&s->prof_ant_pwr[3], __ATOMIC_RELAXED),
                         ns_avg,
                         (unsigned long long)__atomic_load_n(&s->sync_fail, __ATOMIC_RELAXED),
                         (unsigned long long)__atomic_load_n(&s->sig_fail, __ATOMIC_RELAXED),
                         (unsigned long long)__atomic_load_n(&s->trunc_fail, __ATOMIC_RELAXED),
                         cfo_khz);
        if (m > 0) n += m;
    }
    if (n > 0 && (size_t)n < cap && tc > 0) {
        int m = snprintf(out + n, cap - (size_t)n, " temp=%dC", tc);
        if (m > 0) n += m;
    }
    return n > 0 ? n : 0;
}

/* Structured live diagnostics for the on-goggles HUD (same counters as format_stats,
 * without mutating the CPU accounting window). */
static void sparrow2_get_diag(falcon_rx_transport_t *t, falcon_rx_transport_diag_t *out)
{
    sp2_ctx_t *s = t ? (sp2_ctx_t *)t->priv : NULL;
    if (!s || !out) return;
    uint64_t fcs_ok = __atomic_load_n(&s->fcs_ok, __ATOMIC_RELAXED);
    uint64_t fcs_bad = __atomic_load_n(&s->fcs_bad, __ATOMIC_RELAXED);
    out->bursts = __atomic_load_n(&s->bursts, __ATOMIC_RELAXED);
    out->fcs_ok = fcs_ok;
    out->fcs_bad = fcs_bad;
    out->fcs_bad_salvaged = __atomic_load_n(&s->salvaged_sbs, __ATOMIC_RELAXED);
    out->fcs_ok_pct = (fcs_ok + fcs_bad) > 0u
                          ? (100.0 * (double)fcs_ok / (double)(fcs_ok + fcs_bad))
                          : -1.0;
    out->mrc_retries = __atomic_load_n(&s->mrc_retries, __ATOMIC_RELAXED);
    out->mrc_recovered = __atomic_load_n(&s->mrc_recovered, __ATOMIC_RELAXED);
    out->hdd_skipped = __atomic_load_n(&s->hdd_skipped, __ATOMIC_RELAXED);
    out->ring_drop = __atomic_load_n(&s->b_drops, __ATOMIC_RELAXED);
    out->s2a_skip = __atomic_load_n(&s->s2a_skip, __ATOMIC_RELAXED);
    out->gain_db = __atomic_load_n(&s->live_gain_db, __ATOMIC_RELAXED);
    out->agc_en = s->agc_en;
    {
        uint64_t last_clip = __atomic_load_n(&s->last_clip_us, __ATOMIC_RELAXED);
        uint64_t now_us = sp2_now_us();
        out->clip = (last_clip != 0 && now_us <= last_clip + 2000000ULL) ? 1 : 0;
    }
    uint64_t now_w = sp2_now_ns();
    uint64_t now_c = sp2_cpu_ns();
    uint64_t dw = (s->last_wall_ns && now_w > s->last_wall_ns)
                      ? (now_w - s->last_wall_ns) : 0u;
    uint64_t dc = (s->last_cpu_ns && now_c > s->last_cpu_ns)
                      ? (now_c - s->last_cpu_ns) : 0u;
    out->cpu_pct = dw > 0u ? ((double)dc * 100.0 / (double)dw) : 0.0;

    uint32_t lcopy[SP2_LAT_RING];
    uint32_t lcnt = 0;
    pthread_mutex_lock(&s->o_mu);
    lcnt = s->lat_cnt;
    if (lcnt > SP2_LAT_RING) lcnt = SP2_LAT_RING;
    if (lcnt > 0) memcpy(lcopy, s->lat_ring, lcnt * sizeof(uint32_t));
    out->reorder_drop = s->reorder_drop;
    pthread_mutex_unlock(&s->o_mu);
    if (lcnt > 0) {
        for (uint32_t i = 1; i < lcnt; i++) {
            uint32_t key = lcopy[i];
            uint32_t j = i;
            while (j > 0 && lcopy[j - 1u] > key) {
                lcopy[j] = lcopy[j - 1u];
                j--;
            }
            lcopy[j] = key;
        }
        uint32_t idx = (lcnt * 95u) / 100u;
        if (idx >= lcnt) idx = lcnt - 1u;
        out->p95_ms = (double)lcopy[idx] / 1000.0;
    }

    /* Read-only antenna/profiler snapshot for the analog-style HUD. Only atomic loads
     * of fields already published by the feeder/workers (no new locks, no I/O). */
    out->ant_valid = 1;
    out->active_ant = __atomic_load_n(&s->active_ant, __ATOMIC_RELAXED);
    if (out->active_ant < 0 || out->active_ant > 3) out->active_ant = -1;
    {
        uint32_t am = __atomic_load_n(&s->live_ant_mask, __ATOMIC_RELAXED) & 0x0fu;
        if (am == 0u && out->active_ant >= 0) am = 1u << (unsigned)out->active_ant;
        out->ant_mask = am;
    }
    out->ant_sides = (int)s->ant_sides;
    for (unsigned a = 0u; a < 4u; a++)
        out->ant_pwr[a] = __atomic_load_n(&s->prof_ant_pwr[a], __ATOMIC_RELAXED);
    out->nf_pwr = __atomic_load_n(&s->prof_nf_pwr, __ATOMIC_RELAXED);
}

const falcon_rx_transport_ops_t falcon_transport_sparrow2_sdr = {
    "sparrow2_sdr", sparrow2_open, sparrow2_read, sparrow2_close, sparrow2_format_stats,
    sparrow2_get_diag,
};
