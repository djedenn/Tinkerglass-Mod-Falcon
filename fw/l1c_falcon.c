/* SPDX-License-Identifier: MIT */
/*
 * l1c_falcon.c — Standalone RX-only Sparrow2 L1C firmware for Falcon FPV.
 *
 * Adapted from OpenOFDM/openofdm/fw/ant4w/hook/l1c_ofdm.c (MIT).
 * Supports native 10.000 MS/s (/16), 20.000 MS/s (/8), and diagnostic 15.360 MS/s (/16)
 * via Door 2 4x256 KiB 16-bit planar SHARERAM rings, centered LO (0 Hz default),
 * HW DCOC ON, ChFIR bypassed, G3 6-antenna side switch (op 24), and -DS2_BOARD_N3 seam.
 *
 * Strictly receive-only: zero TX registers, zero TX sequencer opcodes, zero .data.
 */
#define S2_CUSTOM_HARDFAULT 1
#include "s2/s2_crt0.h"
#include "s2/s2_cm7.h"
#include "s2/s2_build_info.h"
#include "s2/s2_l1c_amt.h"
#include "s2/s2_l1c_amt_lite.h"
#include "s2/falcon_l1c_abi.h"
#include "l1c/rfic_falcon.h"
#include "l1c/rxdfe_falcon.h"
#include "l1c/rfic_falcon.c"
#include "l1c/rxdfe_falcon.c"

__attribute__((used))
static const char g_l1c_build_tag[] = "S2BUILD:FALCON_RX_S1";

#define BAND4_LO_MIN_KHZ FALCON_L1C_BAND4_LO_MIN_KHZ
#define BAND4_LO_MAX_KHZ FALCON_L1C_BAND4_LO_MAX_KHZ
#define ADC_CLOCK_HZ     FALCON_L1C_ADC_CLK_HZ

__attribute__((section(".mailbox")))
static volatile struct s2_amt_lite_mailbox mailbox;
static uint32_t g_cfg_no_door2;
static uint32_t g_cfg_rate_mode;

static void clear_bytes(volatile uint8_t *data, size_t size)
{
    for (size_t i = 0u; i < size; i++) data[i] = 0u;
}

static uint32_t nco_step(int32_t offset_hz)
{
    uint32_t remainder = (uint32_t)(offset_hz < 0 ? -offset_hz : offset_hz);
    uint32_t step = 0u;
    for (unsigned bit = 0u; bit < 32u; bit++) {
        remainder <<= 1;
        step <<= 1;
        if (remainder >= ADC_CLOCK_HZ) {
            remainder -= ADC_CLOCK_HZ;
            step |= 1u;
        }
    }
    step += remainder >= ADC_CLOCK_HZ / 2u;
    return offset_hz < 0 ? 0u - step : step;
}

static uint32_t configure(uint32_t center_khz, uint32_t ant_arg, int32_t gain_db)
{
    uint32_t ant_mask = ant_arg & 0x0fu;
    uint32_t no_d2    = (ant_arg & S2_AMT_LITE_CFG_NO_DOOR2) ? 1u : 0u;
    int32_t lo_off_khz = s2_amt_lite_cfg_lo_off(ant_arg);
    if (lo_off_khz > 500 || lo_off_khz < -500) return S2_AMT_LITE_BAD_ARGUMENT;

    uint32_t lo_khz = (uint32_t)((int32_t)center_khz + lo_off_khz);
    if (lo_khz < BAND4_LO_MIN_KHZ || lo_khz > BAND4_LO_MAX_KHZ ||
        ant_mask == 0u || gain_db < -33 || gain_db > 45) {
        return S2_AMT_LITE_BAD_ARGUMENT;
    }
    if (!mailbox.calibration_valid) return S2_AMT_LITE_NO_CALIBRATION;

    struct falcon_l1c_rxdfe_cfg rcfg;
    uint32_t use_rate = (g_cfg_rate_mode <= FALCON_RATE_15M36) ? g_cfg_rate_mode : FALCON_RATE_10M0;
    if (falcon_l1c_rate_params(use_rate, &rcfg) != 0) {
        use_rate = FALCON_RATE_10M0;
        (void)falcon_l1c_rate_params(use_rate, &rcfg);
    }
    g_cfg_rate_mode = use_rate;
    g_cfg_no_door2  = no_d2;

    uint32_t divider = 0u, frac = 0u;
    if (falcon_l1c_band4_pll(lo_khz, mailbox.reference_trim, &divider, &frac) != 0) {
        return S2_AMT_LITE_BAD_ARGUMENT;
    }

    uint32_t channel = (lo_khz >= 5470000u) ? ((lo_khz - 5470000u) / 1000u) : 0u;
    uint32_t cap = falcon_l1c_lpf_cap(mailbox.rc_code, rcfg.lpf_mult);

    volatile struct s2_amt_lite_tune *tune = &mailbox.tune;
    tune->center_khz = center_khz;
    tune->lo_khz = lo_khz;
    tune->nf = S2_BAND4_NF_MIN_EXP + channel;
    tune->ant_mask = ant_mask;
    tune->gain_db = gain_db;
    tune->pll_integer = divider;
    tune->pll_fraction = frac;
    int32_t eff_lo_off_khz = (int32_t)lo_khz - (int32_t)center_khz;
    tune->nco_step = (eff_lo_off_khz == 0) ? 0u : nco_step(eff_lo_off_khz * 1000);
    tune->resampler_step = rcfg.d32;
    tune->lpf_cap = cap;
    tune->pll_words[0] = 0x0700u | (divider & 0xffu);
    tune->pll_words[1] = 0x0600u | ((divider >> 8) & 3u) | (((frac >> 16) & 0x3fu) << 2);
    tune->pll_words[2] = 0x0500u | ((frac >> 8) & 0xffu);
    tune->pll_words[3] = 0x0400u | (frac & 0xffu);
    tune->lpf_words[0] = 0x0780u;
    tune->lpf_words[1] = 0x783cu;
    tune->lpf_words[2] = 0x7c04u;
    tune->lpf_words[3] = 0x7700u | (cap & 0xffu);
    tune->lpf_words[4] = 0x7c00u;
    tune->lpf_words[5] = 0x7800u;
    mailbox.state = S2_AMT_LITE_PREPARED;
    return S2_AMT_LITE_OK;
}

static void discard_tune(void)
{
    clear_bytes((volatile uint8_t *)&mailbox.tune, sizeof(mailbox.tune));
    mailbox.door2_en          = 0u;
    mailbox.door2_ring_base   = 0u;
    mailbox.door2_lane_stride = 0u;
    mailbox.door2_ring_words  = 0u;
    mailbox.door2_wr0         = 0u;
    mailbox.state = S2_AMT_LITE_IDLE;
}

static void set_calibration(int32_t reference_trim, uint32_t rc_code)
{
    mailbox.reference_trim = reference_trim;
    mailbox.rc_code = rc_code;
    mailbox.calibration_valid = 1u;
    discard_tune();
}

static uint32_t dispatch(uint32_t op, uint32_t a0, uint32_t a1, uint32_t a2)
{
    switch (op) {
    case S2_AMT_LITE_QUERY:
        return S2_AMT_LITE_OK;
    case S2_AMT_LITE_SET_CALIBRATION:
        if (a1 > 31u || a2 != 0u || (int32_t)a0 < -10000000) return S2_AMT_LITE_BAD_ARGUMENT;
        set_calibration((int32_t)a0, a1);
        return S2_AMT_LITE_OK;
    case S2_AMT_LITE_MEASURE_RC: {
        if (a0 >= 2u || (int32_t)a1 < -10000000 || a2 != 0u) return S2_AMT_LITE_BAD_ARGUMENT;
        uint32_t rc_code = 0u;
        enum s2_amt_lite_status status = s2_amt_lite_measure_rc(a0, &rc_code);
        if (status == S2_AMT_LITE_OK) {
            set_calibration((int32_t)a1, rc_code);
        } else if (status == S2_AMT_LITE_TIMEOUT) {
            mailbox.calibration_valid = 0u;
            discard_tune();
        }
        return status;
    }
    case S2_AMT_LITE_CONFIGURE:
        if (mailbox.state == S2_AMT_LITE_RUNNING) {
            s2_amt_lite_rxdfe_stop();
            s2_amt_lite_rf_stop(mailbox.tune.ant_mask);
        }
        return configure(a0, a1, (int32_t)a2);
    case S2_AMT_LITE_START: {
        if (mailbox.state != S2_AMT_LITE_PREPARED) return S2_AMT_LITE_NOT_PREPARED;
        uint32_t rf_chk = 0u;
        enum s2_amt_lite_status st = s2_amt_lite_rf_start(&mailbox.tune, &rf_chk);
        mailbox.rf_reg_check = rf_chk;
        if (st != S2_AMT_LITE_OK) return st;
        st = s2_amt_lite_rxdfe_start(mailbox.tune.ant_mask, mailbox.tune.nco_step,
                                     mailbox.tune.resampler_step, g_cfg_rate_mode,
                                     g_cfg_no_door2 ? 0u : 1u);
        if (st != S2_AMT_LITE_OK) {
            s2_amt_lite_rf_stop(mailbox.tune.ant_mask);
            return st;
        }
        uint32_t d2_base = 0u, d2_stride = 0u, d2_words = 0u, d2_wr0 = 0u;
        mailbox.door2_en          = s2_amt_lite_rxdfe_door2_info(&d2_base, &d2_stride, &d2_words, &d2_wr0);
        mailbox.door2_ring_base   = d2_base;
        mailbox.door2_lane_stride = d2_stride;
        mailbox.door2_ring_words  = d2_words;
        mailbox.door2_wr0         = d2_wr0;
        cm7_dmb();
        mailbox.state = S2_AMT_LITE_RUNNING;
        return S2_AMT_LITE_OK;
    }
    case S2_AMT_LITE_STOP:
        if (mailbox.state == S2_AMT_LITE_RUNNING) {
            s2_amt_lite_rxdfe_stop();
            s2_amt_lite_rf_stop(mailbox.tune.ant_mask);
        }
        discard_tune();
        return S2_AMT_LITE_OK;
    case S2_AMT_LITE_SET_GAIN:
        if (mailbox.state != S2_AMT_LITE_RUNNING) return S2_AMT_LITE_NOT_PREPARED;
        return s2_amt_lite_rf_set_gain(a0, (int32_t)a1, (int32_t)a2);
    case S2_AMT_LITE_SET_NCO:
        if (mailbox.state != S2_AMT_LITE_RUNNING) return S2_AMT_LITE_NOT_PREPARED;
        mailbox.tune.nco_step = a0;
        s2_amt_lite_rxdfe_set_nco(a0);
        return S2_AMT_LITE_OK;
    case S2_AMT_LITE_ANT_SIDES:
        if (a0 > S2_ANT_SIDES_AS_WAS || a1 != 0u || a2 != 0u) return S2_AMT_LITE_BAD_ARGUMENT;
        s2_amt_lite_rf_set_sides(a0, mailbox.state == S2_AMT_LITE_RUNNING);
        return S2_AMT_LITE_OK;
    case FALCON_AMT_LITE_SET_RATE: {
        struct falcon_l1c_rxdfe_cfg rcfg;
        if (falcon_l1c_rate_params(a0, &rcfg) != 0) return S2_AMT_LITE_BAD_ARGUMENT;
        g_cfg_rate_mode = a0;
        return S2_AMT_LITE_OK;
    }
    default:
        return S2_AMT_LITE_BAD_COMMAND;
    }
}

void HardFault_Handler(void)
{
    mailbox.fault_cfsr = S2_REG32(0xe000ed28u);
    mailbox.fault_hfsr = S2_REG32(0xe000ed2cu);
    mailbox.state = S2_AMT_LITE_FAULT;
    cm7_dsb();
    for (;;) cm7_wfi();
}

int main(void)
{
    clear_bytes((volatile uint8_t *)&mailbox, sizeof(mailbox));
    g_cfg_rate_mode = FALCON_RATE_10M0;
    g_cfg_no_door2  = 0u;
    mailbox.version = S2_AMT_LITE_VERSION;
    s2_amt_lite_rf_set_sides(S2_ANT_SIDES_FOLD_OUT, 0);
    (void)s2_amt_lite_init_afe();
    cm7_dmb();
    mailbox.magic = S2_AMT_LITE_MAGIC;

    for (;;) {
        mailbox.heartbeat++;
        if (mailbox.state == S2_AMT_LITE_RUNNING) {
            uint32_t d2 = 0u, d3 = 0u, cur = 0u;
            s2_amt_lite_rxdfe_poll(&d2, &d3, &cur);
            mailbox.rxdfe_done_ant2 = d2;
            mailbox.rxdfe_done_ant3 = d3;
            mailbox.dma_cursor = cur;
        }
        uint32_t seq = mailbox.req_seq;
        if (seq == 0u || seq == mailbox.rsp_seq) continue;

        cm7_dmb();
        uint32_t op = mailbox.req_op;
        uint32_t a0 = mailbox.req_args[0];
        uint32_t a1 = mailbox.req_args[1];
        uint32_t a2 = mailbox.req_args[2];
        cm7_dmb();
        if (mailbox.req_seq != seq) continue;
        mailbox.rsp_status = dispatch(op, a0, a1, a2);
        cm7_dmb();
        mailbox.rsp_seq = seq;
    }
}
