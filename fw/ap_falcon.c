/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * ap_falcon.c — Standalone RX-only Sparrow2 AP (Cortex-M7) firmware for Falcon FPV Stage 1.
 *
 * Strictly receive-only:
 *   - No CP kick (cp_falcon.bin not required in L1C AMT Lite mode).
 *   - Zero TX hardware register access (address validator restricts R/W strictly to DSP DMEM
 *     0x72000000..0x7207ffff and SHARERAM 0x73000000..0x733fffff).
 *   - Hard-float FPv5-SP, D-cache clean/invalidate around SHARERAM DMA boundaries.
 *   - DWC3 USB 3.0 (1209:5332) bulk RPC + Stage 1 "FBS1" burst-gated DSP streamer.
 */
#include <stdint.h>
#include "s2/s2_crt0.h"
#include "s2/s2_cm7.h"
#include "s2/s2_hw.h"
#include "s2/s2_uart.h"
#include "s2/s2_dwc3.h"
#include "s2/s2_dsp.h"
#include "s2/s2_dsp_rpc.h"
#include "s2/s2_l1c_amt_lite.h"
#include "s2/s2_usb_proto.h"
#include "s2/falcon_l1c_abi.h"
#include "../src/falcon_dsp_proto.h"
#include "../src/falcon_stage1_squelch.h"
#include "../src/falcon_stage2a_phy.h"
#include "../src/falcon_ldpc_params.h"

#define S2_AP_CYC_PER_US          416u
#define FALCON_DSP_TIMEOUT_US     5000u
#define FALCON_USB_TX_TIMEOUT_US  4000u
#define FALCON_DDMA_MAX_CHUNK     16384u

#define S2_SDK_SCRATCH_SRAM     0x61180000u
#define S2_FALCON_USB_TX_BUF0   0x73300000u /* SHARERAM ping-pong TX slot 0 (128 KiB, non-cacheable) */
#define S2_FALCON_USB_TX_BUF1   0x73320000u /* SHARERAM ping-pong TX slot 1 (128 KiB, non-cacheable) */
#define S2_FALCON_DOOR2_BASE    0x73200000u
#define S2_FALCON_DOOR2_STRIDE  0x00040000u /* 256 KiB = 65,536 complex int16 samples */
#define S2_FALCON_DOOR2_WORDS   0x00010000u
#define S2_FALCON_DOOR2_WR_CNT  0x521100e4u
#define S2_FALCON_BB_TIMER0_VAL  0x52000028u
#define S2_FALCON_BB_TIMER0_LATCH 0x52000130u

/* DSP DMEM layout used by Stage 1 batch scanner & burst packer */
#define FDSP_DMEM_SCAN_A        0x00010000u /* 1024 * 4 = 4 KiB ping-pong scan buffer A */
#define FDSP_DMEM_SCAN_B        0x00011000u /* 1024 * 4 = 4 KiB ping-pong scan buffer B */
#define FDSP_DMEM_SCAN_OUT      0x00012000u /* 4 x 256 B = 1 KiB (16 x 16 B scan entries/ant) */
#define FDSP_DMEM_BATCH         0x00012800u /* OP_EXEC_BATCH descriptor array (up to 16 cmds) */
#define FDSP_DMEM_BURST_IN      0x00020000u /* up to 16320 * 4 = 65 KiB (single-ant pass) */
#define FDSP_DMEM_BURST_OUT     0x00038000u /* up to 16320 * 2 = 33 KiB (int8 packed) */
#define FDSP_DMEM_BURST_STATS   0x00044000u /* 32 B DC_STATS output */

/* Stage 2A DMEM layout (non-overlapping with 0x16000..0x18600 tables and 0x48000+ scratch) */
#define FDSP_DMEM_S2A_BATCH0    0x00013000u /* ping batch (up to 51 cmds = 1024 B) */
#define FDSP_DMEM_S2A_BATCH1    0x00013400u /* pong batch (up to 51 cmds = 1024 B) */
#define FDSP_DMEM_S2A_RAW       0x00020000u /* up to 4 * (896+16)*4 = 14,592 B (0x20000..0x23900) */
#define FDSP_DMEM_S2A_PRESTATS  0x00023C00u /* 4 x 64B aligned OP30 DC/peak/clip stats (0x23C00..0x23D00) */
#define FDSP_DMEM_S2A_PRE_IN    0x00024000u /* 4 KiB (64B-aligned) 4 syms x 4 ants x 64 samps for OP 33 */
#define FDSP_DMEM_S2A_ROT       0x00025400u /* 272 * 4 = 1,088 B per-sym Q15 CPE {cr,si} */
#define FDSP_DMEM_S2A_SFO       0x00025C00u /* 256 B (64B-aligned) 64-bin Q15 SFO {c,s} */
#define FDSP_DMEM_S2A_FFT       0x00028000u /* 4 KiB (16 x 64 complex int16) */
#define FDSP_DMEM_S2A_MRC       0x00029000u /* 1 KiB (4 x 64 complex int16) */
#define FDSP_DMEM_S2A_W         0x00029400u /* 1 KiB (4 x 64 complex int16) */
#define FDSP_DMEM_S2A_CFO       0x00029800u /* 272 B (256 B CFO + 16 B dc_iq[4]) */
#define FDSP_DMEM_S2A_CFG       0x00029C00u /* 448 B (64B aligned falcon_s2a_llr_cfg_t) */
#define FDSP_DMEM_S2A_Z         0x0002A000u /* 272 * 256 = 69,632 B (ends 0x3B000) */
#define FDSP_DMEM_S2A_LLR       0x0002A000u /* in-place safe (bytes_per_sym <= 208 < 256) */

/* Non-cacheable AP->DSP staging (0x73390000..0x7339FFFF inside R8; zero WB-WA RFO/clean!) */
#define S2A_SRAM_CFO            0x73390400u /* 272 B (512 B slot) */
#define S2A_SRAM_W              0x73390600u /* 1024 B */
#define S2A_SRAM_ROT            0x73390A00u /* max 272*4 = 1088 B (1536 B slot) */
#define S2A_SRAM_SFO            0x73391000u /* 256 B (512 B slot) */
#define S2A_SRAM_CFG            0x73391200u /* 448 B (512 B slot) */

/* WB-WA cacheable AP-read-only staging (MPU R11: 0x733A0000..0x733BFFFF, 128 KiB) */
#define S2A_SRAM_SCAN_OUT       0x733A0000u /* 4 x 256 B = 1 KiB */
#define S2A_SRAM_PRESTATS       0x733A0400u /* 4 x 64 B = 256 B OP30 output (zero DMEM reads!) */
#define S2A_SRAM_SCAN_OUT_20M   0x733A0800u /* up to 4 KiB (64 blks x 4 ants x 16 B) inside WB-WA R11 */
#define S2A_SRAM_FFT0           0x733A4000u /* 6 KiB contiguous (fits 8 KiB L1 D-cache!) */
#define S2A_SRAM_Z0             0x733A6000u /* 4 KiB (16 syms x 256 B) */
#define S2A_SRAM_Z1             0x733A7000u /* 4 KiB (16 syms x 256 B) */

static struct s2_dwc3_dev g_usb;
static uint32_t g_l1c_seq;
static uint32_t g_stream_stop;
static uint32_t g_stream_rate;
static uint16_t g_burst_seq;
static uint8_t  g_clip_mask;
static uint8_t  g_stream_gain_idx;
static uint32_t g_d2_ovr;
static uint32_t g_dsp_drop;
static uint32_t g_dsp_to;
static uint8_t  g_dsp_alive;
static uint8_t  g_gain_dirty;
static uint8_t  g_pending_gain_valid;
static uint32_t g_pending_gain_a0;
static uint32_t g_pending_gain_a1;
static uint32_t g_pending_gain_a2;
static uint32_t g_prof_dsp_us_sum;
static uint32_t g_prof_dsp_us_cnt;
static uint32_t g_prof_dsp_us_max;
static uint32_t g_prof_dsp_cyc_total;
static uint32_t g_prof_m7_us_sum;
static uint32_t g_prof_m7_us_cnt;
static uint32_t g_prof_m7_us_max;
static uint32_t g_prof_usb_us_sum;
static uint32_t g_prof_usb_us_cnt;
static uint32_t g_prof_usb_us_max;
static uint32_t g_usb_tx_t0;
static uint8_t  g_usb_tx_timing;
static uint32_t g_s2a_ok;
static uint32_t g_s2a_sig_f;
static uint32_t g_s2a_err_stf;
static uint32_t g_s2a_err_lsig;
static uint32_t g_s2a_err_htsig;
static uint32_t g_s2a_skip;
static uint32_t g_s2a_skip_catchup;
static uint32_t g_s2a_skip_pre;
static uint32_t g_s2a_skip_mid;
static uint32_t g_s2a_skip_wait;
static uint32_t g_s2a_hdd_shift;
static uint32_t g_s2a_hdd_cnt;
static falcon_s2a_sync_scratch_t g_s2a_scr;
static int16_t  g_s2a_pre[4][1280];     /* wrap-only copy buffer (up to 640 samps/ant) */
static uint32_t g_s2a_z_hdd_t[52][68];  /* transposed DTCM copy for PA-comp QPSK H_dd (<=272/4) */
static int16_t  g_s2a_pilots[272][8];
static int16_t  g_s2a_cfo_dtcm[136];
static int16_t  g_s2a_w_dtcm[4][128];
static int16_t  g_s2a_rot_dtcm[272 * 2];
static int16_t  g_s2a_sfo_dtcm[128];
static falcon_s2a_chest_t     g_s2a_chest;
static falcon_s2a_llr_cfg_t   g_s2a_cfg;
static falcon_s2a_cpe_state_t g_s2a_cpe;

/* Clean SDK MPU map matching Goggles 3 Sparrow2 verified layout
 * (clears all 16 regions first so no stale LK regions override lower entries;
 * adds WB-WA cacheable R11 [0x733A0000, 128K] staging and R12 [0x73200000, 1M] Door 2 rings;
 * TX_BUF0/1, DSP_BOOT/STAGE, L1C mbox, and DSP DMEM remain non-cacheable). */
static void falcon_mpu_init(void)
{
    cm7_dsb();
    S2_REG32(CM7_MPU_CTRL) = 0u;
    for (uint32_t r = 0u; r < 16u; r++) {
        S2_REG32(CM7_MPU_RNR)  = r;
        S2_REG32(CM7_MPU_RASR) = 0u;
    }
    /* R0: AP ITCM 0x00000000 (1 MiB, RX) */
    cm7_mpu_set_region(0u,  0x00000000u, CM7_RASR_SIZE_1M,   CM7_RASR_ATTR_ITCM_RX);
    /* R1: AP DTCM 0x20000000 (1 MiB, RW/XN) */
    cm7_mpu_set_region(1u,  0x20000000u, CM7_RASR_SIZE_1M,   CM7_RASR_ATTR_RAM_RW_XN);
    /* R2: Peripherals 0x40000000 (512 MiB, Device RW/XN) */
    cm7_mpu_set_region(2u,  0x40000000u, CM7_RASR_SIZE_512M, CM7_RASR_ATTR_DEV_RW_XN);
    /* R3: LK / IPC / NVRAM SRAM 0x61000000 (2 MiB, RW/XN) */
    cm7_mpu_set_region(3u,  0x61000000u, CM7_RASR_SIZE_2M,   CM7_RASR_ATTR_RAM_RW_XN);
    /* R4: CP ITCM 0x70000000 (1 MiB, RW/XN) */
    cm7_mpu_set_region(4u,  0x70000000u, CM7_RASR_SIZE_1M,   CM7_RASR_ATTR_RAM_RW_XN);
    /* R5: CP DTCM 0x70200000 (1 MiB, RW/XN) */
    cm7_mpu_set_region(5u,  0x70200000u, CM7_RASR_SIZE_1M,   CM7_RASR_ATTR_RAM_RW_XN);
    /* R6: L1C DTCM 0x71200000 (1 MiB, RW/XN) */
    cm7_mpu_set_region(6u,  0x71200000u, CM7_RASR_SIZE_1M,   CM7_RASR_ATTR_RAM_RW_XN);
    /* R7: DSP bus window 0x72000000 (512 KiB, RW/XN) */
    cm7_mpu_set_region(7u,  0x72000000u, CM7_RASR_SIZE_512K, CM7_RASR_ATTR_RAM_RW_XN);
    /* R8: Full SHARERAM 0x73000000 (4 MiB, non-cacheable RW/XN) */
    cm7_mpu_set_region(8u,  0x73000000u, CM7_RASR_SIZE_4M,   CM7_RASR_ATTR_RAM_RW_XN);
    /* R9: Cortex-M7 PPB 0xe0000000 (1 MiB, Strongly-ordered RW/XN) */
    cm7_mpu_set_region(9u,  0xe0000000u, CM7_RASR_SIZE_1M,   CM7_RASR_ATTR_PPB_RW_XN);
    /* R10: L1C ITCM 0x71000000 (1 MiB, non-cacheable RW/XN) */
    cm7_mpu_set_region(10u, 0x71000000u, CM7_RASR_SIZE_1M,   CM7_RASR_ATTR_RAM_RW_XN);
    /* R11: Stage 2A SHARERAM staging + smoke input 0x733A0000 (128 KiB, WB-WA cacheable, overrides R8) */
    cm7_mpu_set_region(11u, 0x733A0000u, CM7_RASR_SIZE_128K, CM7_RASR_ATTR_RAM_WBWA_XN);
    /* R12: Door 2 4x256 KiB rings 0x73200000 (1 MiB, WB-WA cacheable, overrides R8) */
    cm7_mpu_set_region(12u, 0x73200000u, CM7_RASR_SIZE_1M,   CM7_RASR_ATTR_RAM_WBWA_XN);
    S2_REG32(CM7_MPU_CTRL) = CM7_MPU_ENABLE | CM7_MPU_PRIVDEFENA;
    cm7_dsb();
    cm7_isb();
    cm7_icache_enable();
    cm7_dcache_enable();
}

static int addr_is_cached_shareram(uint32_t addr, uint32_t len)
{
    uint32_t end = addr + len;
    if (end < addr) return 0;
    if (addr < 0x73300000u && end > 0x73200000u) return 1;
    if (addr < 0x733C0000u && end > 0x733A0000u) return 1;
    return 0;
}

static int mem_range_rx_valid(uint32_t addr, uint32_t len, int is_write)
{
    if (len < 4u || len > 0x00040000u || (addr & 3u) != 0u || (len & 3u) != 0u) return 0;
    uint32_t end = addr + len;
    if (end < addr) return 0;
    /* DSP DMEM (512 KiB) */
    if (addr >= S2_DSP_MEM_GLOBAL && end <= S2_DSP_MEM_GLOBAL + S2_DSP_MEM_SIZE) return 1;
    /* SHARERAM only: writes restricted to staging/ring tail [0x73200000..0x73400000] */
    uint32_t sram_lo = is_write ? 0x73200000u : S2_SHARERAM_BASE;
    if (addr >= sram_lo && end <= S2_SHARERAM_BASE + S2_SHARERAM_SIZE) return 1;
    return 0;
}

static int read32_rx_valid(uint32_t addr)
{
    if ((addr & 3u) != 0u) return 0;
    /* Allow non-sensitive RAM/mailbox/RX/status reads only */
    if (addr >= S2_DSP_MEM_GLOBAL && addr < S2_DSP_MEM_GLOBAL + S2_DSP_MEM_SIZE) return 1;
    if (addr >= S2_SHARERAM_BASE && addr < S2_SHARERAM_BASE + S2_SHARERAM_SIZE) return 1;
    if (addr >= 0x71200000u && addr < 0x71200100u) return 1;
    if (addr == S2_FALCON_DOOR2_WR_CNT || addr == 0x5200c814u || addr == 0x5200c818u ||
        addr == 0x40005110u || addr == 0x40005114u || addr == S2_DSP_STALL_REG) return 1;
    return 0;
}

static void poll_midstream_cmd(void);

static void usb_note_tx_done(void)
{
    if (g_usb_tx_timing && !g_usb.ep1_in_busy) {
        uint32_t dt_us = (uint32_t)(cm7_cycles() - g_usb_tx_t0) / S2_AP_CYC_PER_US;
        g_prof_usb_us_sum += dt_us;
        g_prof_usb_us_cnt++;
        if (dt_us > g_prof_usb_us_max) g_prof_usb_us_max = dt_us;
        g_usb_tx_timing = 0u;
    }
}

static int usb_wait_tx_idle(void)
{
    uint32_t t0 = cm7_cycles();
    uint32_t to_cyc = FALCON_USB_TX_TIMEOUT_US * S2_AP_CYC_PER_US;
    uint32_t iter = 0u;
    while (g_usb.ep1_in_busy && g_usb.configured && !g_stream_stop) {
        if ((uint32_t)(cm7_cycles() - t0) >= to_cyc) break;
        if ((++iter & 0x0fu) == 0u) poll_midstream_cmd();
        else {
            (void)s2_dwc3_poll(&g_usb);
            usb_note_tx_done();
        }
    }
    usb_note_tx_done();
    if (g_usb.ep1_in_busy || !g_usb.configured) {
        if (g_usb.ep1_in_busy) {
            s2_dwc3_stop_ep_if_active(3u, &g_usb.ep1_in_rsc);
            g_usb.ep1_in_busy = 0u;
        }
        g_usb_tx_timing = 0u;
        return -2;
    }
    return 0;
}

static int usb_kick_tx_async(uint32_t axi_addr, uint32_t len)
{
    if (usb_wait_tx_idle() != 0) return -2;
    if (s2_dwc3_bulk_tx_start(&g_usb, axi_addr, len) != 0) return -1;
    g_usb_tx_t0 = cm7_cycles();
    g_usb_tx_timing = 1u;
    return 0;
}

static int usb_send_sync(uint32_t axi_addr, uint32_t len)
{
    uint32_t sent = 0u;
    while (sent < len) {
        uint32_t rem = len - sent;
        uint32_t chunk = (rem > 0x00040000u) ? 0x00040000u : rem;
        if (usb_kick_tx_async(axi_addr + sent, chunk) != 0) return -1;
        if (usb_wait_tx_idle() != 0) return -2;
        sent += chunk;
    }
    return 0;
}

static int usb_recv_sync(uint32_t axi_addr, uint32_t len)
{
    uint32_t got = 0u;
    while (got < len) {
        uint32_t rem = len - got;
        uint32_t chunk = (rem > 16384u) ? 16384u : rem;
        if (s2_dwc3_bulk_rx_start(&g_usb, axi_addr + got, chunk) != 0) return -1;
        uint32_t spins = 40000000u;
        while (g_usb.ep1_out_busy && g_usb.configured && --spins) {
            (void)s2_dwc3_poll(&g_usb);
        }
        if (g_usb.ep1_out_busy || !g_usb.configured || !g_usb.ep1_out_done) return -2;
        g_usb.ep1_out_done = 0u;
        uint32_t n = g_usb.ep1_out_len;
        if (n == 0u) return -3;
        got += (n > rem) ? rem : n;
    }
    cm7_dsb();
    return 0;
}

static void send_rsp(const struct s2_usb_rsp *r)
{
    volatile uint8_t *dst = g_usb.dma->bulk_tx_buf;
    const uint8_t *src = (const uint8_t *)r;
    for (uint32_t i = 0u; i < sizeof(*r); i++) dst[i] = src[i];
    cm7_dsb();
    (void)usb_send_sync((uint32_t)(uintptr_t)dst, (uint32_t)sizeof(*r));
}

static uint32_t l1c_rpc(uint32_t op, uint32_t a0, uint32_t a1, uint32_t a2, uint32_t *out_state)
{
    volatile struct s2_amt_lite_mailbox *lm =
        (volatile struct s2_amt_lite_mailbox *)(uintptr_t)FALCON_L1C_MBOX_GLOBAL;
    if (lm->magic != S2_AMT_LITE_MAGIC) {
        if (out_state) *out_state = S2_AMT_LITE_FAULT;
        return S2_AMT_LITE_UNAVAILABLE;
    }
    uint32_t seq = ++g_l1c_seq;
    if (seq == 0u) seq = ++g_l1c_seq;
    lm->req_op = op;
    lm->req_args[0] = a0;
    lm->req_args[1] = a1;
    lm->req_args[2] = a2;
    cm7_dmb();
    lm->req_seq = seq;
    cm7_dmb();
    for (uint32_t i = 0u; i < 4000000u; i++) {
        if (lm->rsp_seq == seq) {
            cm7_dmb();
            if (out_state) *out_state = lm->state;
            return lm->rsp_status;
        }
        cm7_nop();
    }
    if (out_state) *out_state = lm->state;
    return S2_AMT_LITE_TIMEOUT;
}

/* Async DSP kick/wait split (adapted from openofdm fw/ant4w/hook/ap_ofdm.c). */
static int dsp_kick_async(uint32_t op, uint32_t a0, uint32_t a1, uint32_t a2, uint32_t a3,
                          uint32_t *out_t0_cyc)
{
    volatile struct s2_dsp_rpc_mbox *mb = s2_dsp_rpc_mbox();
    if (mb->magic != FALCON_DSP_MAGIC_READY) {
        g_dsp_alive = 0u;
        return -1;
    }
    if (mb->cmd_op != 0u) {
        g_dsp_to++;
        g_dsp_alive = 0u;
        return -4;
    }
    uint32_t t0 = cm7_cycles();
    mb->a0 = a0;
    mb->a1 = a1;
    mb->a2 = a2;
    mb->a3 = a3;
    mb->status = 0u;
    cm7_dsb();
    mb->cmd_op = op;
    cm7_dsb();
    if (out_t0_cyc) *out_t0_cyc = t0;
    return 0;
}

static int dsp_wait_done(uint32_t t0_cyc, uint32_t *out_a4, uint32_t *out_stat)
{
    volatile struct s2_dsp_rpc_mbox *mb = s2_dsp_rpc_mbox();
    uint32_t to_cyc = FALCON_DSP_TIMEOUT_US * S2_AP_CYC_PER_US;
    uint32_t iter = 0u;
    for (;;) {
        if (mb->cmd_op == 0u) {
            cm7_dmb();
            uint32_t dt_cyc = (uint32_t)(cm7_cycles() - t0_cyc);
            uint32_t dt_us = dt_cyc / S2_AP_CYC_PER_US;
            g_prof_dsp_cyc_total += dt_cyc;
            g_prof_dsp_us_sum += dt_us;
            g_prof_dsp_us_cnt++;
            if (dt_us > g_prof_dsp_us_max) g_prof_dsp_us_max = dt_us;
            g_dsp_alive = 1u;
            if (out_a4) *out_a4 = mb->a4;
            if (out_stat) *out_stat = mb->status;
            return (mb->status == FALCON_DSP_STATUS_OK) ? 0 : -2;
        }
        if ((uint32_t)(cm7_cycles() - t0_cyc) >= to_cyc) break;
        if ((++iter & 0x3fu) == 0u) poll_midstream_cmd();
    }
    g_dsp_to++;
    g_dsp_alive = 0u;
    return -3;
}

static int dsp_call_sync(uint32_t op, uint32_t a0, uint32_t a1, uint32_t a2, uint32_t a3,
                         uint32_t *out_a4, uint32_t *out_stat)
{
    uint32_t t0 = 0u;
    int rc = dsp_kick_async(op, a0, a1, a2, a3, &t0);
    if (rc != 0) return rc;
    return dsp_wait_done(t0, out_a4, out_stat);
}

static int ddma_in_chunked(uint32_t ext_addr, uint32_t dmem_addr, uint32_t nbytes)
{
    uint32_t off = 0u;
    while (off < nbytes) {
        uint32_t chunk = nbytes - off;
        if (chunk > FALCON_DDMA_MAX_CHUNK) chunk = FALCON_DDMA_MAX_CHUNK;
        if (dsp_call_sync(FALCON_DSP_OP_DDMA_IN, ext_addr + off, dmem_addr + off, chunk, 0u, 0, 0) != 0)
            return -1;
        off += chunk;
    }
    return 0;
}

static int ddma_in_ring(uint32_t ant, uint32_t start_w0, uint32_t n_samps, uint32_t dst_dmem)
{
    uint32_t w0 = start_w0 & (S2_FALCON_DOOR2_WORDS - 1u);
    uint32_t n1 = S2_FALCON_DOOR2_WORDS - w0;
    if (n1 > n_samps) n1 = n_samps;
    uint32_t n2 = n_samps - n1;
    uint32_t base = S2_FALCON_DOOR2_BASE + ant * S2_FALCON_DOOR2_STRIDE;
    if (ddma_in_chunked(base + w0 * 4u, dst_dmem, n1 * 4u) != 0) return -1;
    if (n2 > 0u) {
        if (ddma_in_chunked(base, dst_dmem + n1 * 4u, n2 * 4u) != 0) return -1;
    }
    return 0;
}

static int ddma_out_chunked(uint32_t dmem_addr, uint32_t ext_addr, uint32_t nbytes)
{
    uint32_t off = 0u;
    while (off < nbytes) {
        uint32_t chunk = nbytes - off;
        if (chunk > FALCON_DDMA_MAX_CHUNK) chunk = FALCON_DDMA_MAX_CHUNK;
        if (dsp_call_sync(FALCON_DSP_OP_DDMA_OUT, dmem_addr + off, ext_addr + off, chunk, 0u, 0, 0) != 0)
            return -1;
        off += chunk;
    }
    return 0;
}

static void poll_midstream_cmd(void)
{
    (void)s2_dwc3_poll(&g_usb);
    usb_note_tx_done();
    if (!g_usb.ep1_out_done) return;
    g_usb.ep1_out_done = 0u;
    if (g_usb.ep1_out_len >= sizeof(struct s2_usb_cmd)) {
        struct s2_usb_cmd mc;
        const volatile uint8_t *src = g_usb.dma->bulk_rx_buf;
        uint8_t *dst = (uint8_t *)&mc;
        for (uint32_t i = 0u; i < sizeof(mc); i++) dst[i] = src[i];
        if (mc.magic == S2_USB_PROTO_MAGIC) {
            if (mc.op == S2_USB_OP_FALCON_STOP || mc.op == S2_USB_OP_DSP_HALT) {
                g_stream_stop = 1u;
            } else if (mc.op == S2_USB_OP_SET_GAIN) {
                g_pending_gain_a0 = mc.a0;
                g_pending_gain_a1 = mc.a1;
                g_pending_gain_a2 = mc.a2;
                g_pending_gain_valid = 1u;
            } else if (mc.op == S2_USB_OP_AMT_LITE && mc.a0 == S2_AMT_LITE_ANT_SIDES) {
                (void)l1c_rpc(S2_AMT_LITE_ANT_SIDES, mc.a1, 0u, 0u, 0);
            }
        }
    }
    (void)s2_dwc3_bulk_rx_arm(&g_usb, 1024u);
}

/* Update per-antenna clipping exclusion mask (s2_auto_fe.h hysteresis: >=50% excl, <25% re-admit) */
static uint8_t update_clip_mask(uint8_t ant_mask, const uint8_t clip_pct[4], const uint32_t ac_en[4])
{
    uint32_t max_e = 0u;
    for (unsigned a = 0u; a < 4u; a++) {
        if ((ant_mask & (1u << a)) && ac_en[a] > max_e) max_e = ac_en[a];
    }
    uint32_t min_other_e = max_e >> 6; /* 1/64 power */
    uint8_t cm = g_clip_mask & ant_mask;
    for (unsigned a = 0u; a < 4u; a++) {
        if (!(ant_mask & (1u << a))) continue;
        if (cm & (1u << a)) {
            if (clip_pct[a] < FALCON_DSP_CLIP_READMIT_PCT) cm &= (uint8_t)~(1u << a);
        } else if (clip_pct[a] >= FALCON_DSP_CLIP_EXCL_PCT) {
            int have_other = 0;
            for (unsigned b = 0u; b < 4u; b++) {
                if (b == a || !(ant_mask & (1u << b))) continue;
                if (clip_pct[b] < FALCON_DSP_CLIP_EXCL_PCT && ac_en[b] >= min_other_e) {
                    have_other = 1;
                    break;
                }
            }
            if (have_other) cm |= (uint8_t)(1u << a);
        }
    }
    uint8_t valid = ant_mask & (uint8_t)~cm;
    if (valid == 0u) valid = ant_mask;
    g_clip_mask = cm;
    return valid;
}

static void send_keepalive(uint32_t ant_mask, uint32_t bw_mhz, uint32_t fmt,
                           const falcon_s1_sq_t *sq, uint32_t *tx_slot,
                           uint32_t *last_tx_cyc, uint32_t *last_ka_cyc,
                           uint32_t *win_pwr_sum, uint32_t *win_pwr_cnt,
                           uint8_t win_clip_max[4], uint32_t win_ant_pwr_sum[4],
                           uint32_t *win_burst_pwr_max,
                           uint32_t *win_b_cnt, uint32_t win_b_ant_sum[4])
{
    uint32_t tx_axi = (*tx_slot) ? S2_FALCON_USB_TX_BUF1 : S2_FALCON_USB_TX_BUF0;
    falcon_dsp_burst_hdr_t ka;
    falcon_dsp_prof_t prof;
    falcon_dsp_s2a_prof_t s2ap;
    uint32_t now_cyc = cm7_cycles();
    uint32_t dsp_alive = (g_dsp_alive && s2_dsp_rpc_mbox()->magic == FALCON_DSP_MAGIC_READY) ? 1u : 0u;
    uint32_t wcnt = *win_pwr_cnt;
    uint32_t bpmax = win_burst_pwr_max ? *win_burst_pwr_max : 0u;

    int s2a_mode = (fmt == FALCON_DSP_FMT_S2A_LLR4 || fmt == FALCON_DSP_FMT_S2A_LLR8);
    ka.magic     = FALCON_DSP_PKT_MAGIC;
    ka.seq       = g_burst_seq++;
    ka.ant_mask  = (uint8_t)ant_mask;
    ka.bw_mhz    = (uint8_t)bw_mhz;
    ka.n_samps   = 0u;
    ka.fmt       = (uint8_t)((fmt == FALCON_DSP_FMT_INT16) ? FALCON_DSP_FMT_INT16 : FALCON_DSP_FMT_INT8);
    ka.gain_idx  = g_stream_gain_idx;
    ka.ts_ticks  = S2_REG32(S2_FALCON_DOOR2_WR_CNT);
    ka.rxdfe_pwr = (bpmax > 0u) ? bpmax : (wcnt ? ((*win_pwr_sum / wcnt) << 4) : 0u);
    ka.flags     = FALCON_DSP_FLAG_KEEPALIVE |
                   FALCON_DSP_FLAG_KA_PROF |
                   ((bpmax > 0u) ? FALCON_DSP_FLAG_KA_BURST_PWR : 0u) |
                   (s2a_mode ? (FALCON_DSP_FLAG_STAGE2A_HOOK | FALCON_DSP_FLAG_KA_S2A_PROF) : 0u) |
                   (g_stream_rate == FALCON_RATE_15M36 ? FALCON_DSP_FLAG_RATE_15M36 : 0u) |
                   (dsp_alive ? FALCON_DSP_FLAG_DSP_ALIVE : 0u) |
                   ((g_d2_ovr & 0xffffu) << FALCON_DSP_FLAG_D2_OVR_SHIFT);
    ka.shift[0] = (uint8_t)(g_dsp_drop & 0xffu);
    ka.shift[1] = (uint8_t)((g_dsp_drop >> 8) & 0xffu);
    ka.shift[2] = (uint8_t)(g_s2a_sig_f & 0xffu);
    ka.shift[3] = (uint8_t)((g_s2a_sig_f >> 8) & 0xffu);
    for (unsigned a = 0u; a < 4u; a++) {
        ka.clip_pct[a] = win_clip_max[a];
    }

    int tx_ready = (usb_wait_tx_idle() == 0);
    uint32_t d_avg = g_prof_dsp_us_cnt ? (g_prof_dsp_us_sum / g_prof_dsp_us_cnt) : 0u;
    uint32_t d_max = g_prof_dsp_us_max;
    uint32_t u_avg = g_prof_usb_us_cnt ? (g_prof_usb_us_sum / g_prof_usb_us_cnt) : 0u;
    uint32_t u_max = g_prof_usb_us_max;
    prof.dsp_us_avg = (uint16_t)(d_avg > 0xffffu ? 0xffffu : d_avg);
    prof.dsp_us_max = (uint16_t)(d_max > 0xffffu ? 0xffffu : d_max);
    prof.usb_us_avg = (uint16_t)(u_avg > 0xffffu ? 0xffffu : u_avg);
    prof.usb_us_max = (uint16_t)(u_max > 0xffffu ? 0xffffu : u_max);
    prof.dsp_to     = (uint16_t)(g_dsp_to & 0xffffu);
    prof.sq_hits    = (uint16_t)(sq->sq_hits & 0xffffu);
    prof.nf_pwr     = falcon_s1_sq_nf_pwr(sq);
    uint32_t bc_n = win_b_cnt ? *win_b_cnt : 0u;
    for (unsigned a = 0u; a < 4u; a++) {
        if (bc_n > 0u && win_b_ant_sum) {
            prof.ant_pwr[a] = (win_b_ant_sum[a] / bc_n) << 4;
        } else {
            prof.ant_pwr[a] = wcnt ? ((win_ant_pwr_sum[a] / wcnt) << 4) : 0u;
        }
    }

    uint32_t m7_avg = g_prof_m7_us_cnt ? (g_prof_m7_us_sum / g_prof_m7_us_cnt) : 0u;
    uint32_t m7_max = g_prof_m7_us_max;
    s2ap.m7_us_avg   = (uint16_t)(m7_avg > 0xffffu ? 0xffffu : m7_avg);
    s2ap.m7_us_max   = (uint16_t)(m7_max > 0xffffu ? 0xffffu : m7_max);
    s2ap.err_stf     = (uint16_t)(g_s2a_err_stf & 0xffffu);
    s2ap.err_lsig    = (uint16_t)(g_s2a_err_lsig & 0xffffu);
    s2ap.err_htsig   = (uint16_t)(g_s2a_err_htsig & 0xffffu);
    s2ap.s2a_skip       = (uint16_t)(g_s2a_skip & 0xffffu);
    s2ap.skip_catchup   = (uint8_t)(g_s2a_skip_catchup & 0xffu);
    s2ap.skip_pre_stale = (uint8_t)(g_s2a_skip_pre & 0xffu);
    s2ap.skip_mid_stale = (uint8_t)(g_s2a_skip_mid & 0xffu);
    s2ap.skip_wait_to   = (uint8_t)(g_s2a_skip_wait & 0xffu);

    if (tx_ready) {
        volatile uint8_t *hdst = (volatile uint8_t *)(uintptr_t)tx_axi;
        const uint8_t *hsrc = (const uint8_t *)&ka;
        const uint8_t *psrc = (const uint8_t *)&prof;
        for (uint32_t i = 0u; i < FALCON_DSP_HDR_SIZE; i++) hdst[i] = hsrc[i];
        for (uint32_t i = 0u; i < FALCON_DSP_PROF_SIZE; i++) hdst[FALCON_DSP_HDR_SIZE + i] = psrc[i];
        uint32_t total_len = FALCON_DSP_HDR_SIZE + FALCON_DSP_PROF_SIZE;
        if (s2a_mode) {
            const uint8_t *ssrc = (const uint8_t *)&s2ap;
            for (uint32_t i = 0u; i < FALCON_DSP_S2A_PROF_SIZE; i++) {
                hdst[total_len + i] = ssrc[i];
            }
            total_len += FALCON_DSP_S2A_PROF_SIZE;
        }
        cm7_dsb();
        if (usb_kick_tx_async(tx_axi, total_len) != 0) g_dsp_drop++;
        (*tx_slot) ^= 1u;
    }
    *last_tx_cyc = now_cyc;
    *last_ka_cyc = now_cyc;
    *win_pwr_sum = 0u;
    *win_pwr_cnt = 0u;
    if (win_burst_pwr_max) *win_burst_pwr_max = 0u;
    if (win_b_cnt) *win_b_cnt = 0u;
    for (unsigned a = 0u; a < 4u; a++) {
        win_clip_max[a] = 0u;
        win_ant_pwr_sum[a] = 0u;
        if (win_b_ant_sum) win_b_ant_sum[a] = 0u;
    }
    g_prof_dsp_us_sum = 0u;
    g_prof_dsp_us_cnt = 0u;
    g_prof_dsp_us_max = 0u;
    g_prof_m7_us_sum = 0u;
    g_prof_m7_us_cnt = 0u;
    g_prof_m7_us_max = 0u;
    g_prof_usb_us_sum = 0u;
    g_prof_usb_us_cnt = 0u;
    g_prof_usb_us_max = 0u;
    g_usb_tx_t0 = 0u;
    g_usb_tx_timing = 0u;
}

static void s2a_copy_u32(void *dst, const void *src, uint32_t nwords)
{
    uint32_t *d = (uint32_t *)dst;
    const uint32_t *s = (const uint32_t *)src;
    uint32_t i = 0u;
    for (; i + 4u <= nwords; i += 4u) {
        uint32_t v0 = s[i + 0u], v1 = s[i + 1u], v2 = s[i + 2u], v3 = s[i + 3u];
        d[i + 0u] = v0;
        d[i + 1u] = v1;
        d[i + 2u] = v2;
        d[i + 3u] = v3;
    }
    for (; i < nwords; i++) d[i] = s[i];
}

static void s2a_extract_z_bank(uint32_t z_sram, uint32_t sym0, uint32_t n_sym,
                               int need_hdd, uint32_t hdd_shift)
{
    uint32_t mask = (1u << hdd_shift) - 1u;
    for (uint32_t j = 0u; j < n_sym; j++) {
        uint32_t m = sym0 + j;
        const int16_t *zp = (const int16_t *)(uintptr_t)(z_sram + j * 256u);
        for (uint32_t i = 0u; i < 4u; i++) {
            uint32_t b = (uint32_t)k_s2a_pilot_idx[i];
            g_s2a_pilots[m][2u * i + 0u] = zp[2u * b + 0u];
            g_s2a_pilots[m][2u * i + 1u] = zp[2u * b + 1u];
        }
        falcon_s2a_cpe_step_sym(&g_s2a_cpe, m, g_s2a_pilots[m]);
        if (need_hdd && (m & mask) == 0u) {
            uint32_t hi = m >> hdd_shift;
            if (hi < 68u) {
                const uint32_t *zp32 = (const uint32_t *)(const void *)zp;
                for (uint32_t ti = 0u; ti < 52u; ti++) {
                    g_s2a_z_hdd_t[ti][hi] = zp32[(uint32_t)k_s2a_data_idx_52[ti]];
                }
                if (hi + 1u > g_s2a_hdd_cnt) g_s2a_hdd_cnt = hi + 1u;
            }
        }
    }
}

/* Minimal Door-2 stale recovery: advance past ONE burst (~12,288 samps) or just enough
 * to bring ring age down to ~32,768 (2.12 ms margin below 54k, <= 2 packets inside RS(48,58)). */
static uint32_t s2a_stale_advance_rd(uint32_t wr0_base, uint32_t wr_now, uint32_t start_wr,
                                     uint32_t bw_mhz)
{
    const uint32_t safe_age = (bw_mhz == 20u) ? 24576u : 32768u;
    uint32_t min_rd = start_wr + 12288u;
    uint32_t safe_rd = wr0_base + (((wr_now - wr0_base) - safe_age) & ~63u);
    uint32_t target = ((int32_t)(safe_rd - min_rd) > 0) ? safe_rd : min_rd;
    uint32_t max_rd = wr0_base + (((wr_now - wr0_base) - 2048u) & ~63u);
    if ((int32_t)(target - max_rd) > 0) target = max_rd;
    return wr0_base + (((target - wr0_base) + 63u) & ~63u);
}

static void s2a_record_m7_prof(uint32_t t_m7_0, uint32_t dsp_cyc_0, uint32_t wait_cyc,
                               uint32_t *out_m7_us, uint32_t *out_dsp_us,
                               uint32_t *out_wall_us)
{
    uint32_t tot_cyc = (uint32_t)(cm7_cycles() - t_m7_0);
    uint32_t active_cyc = (tot_cyc > wait_cyc) ? (tot_cyc - wait_cyc) : 0u;
    uint32_t dsp_cyc = (uint32_t)(g_prof_dsp_cyc_total - dsp_cyc_0);
    uint32_t m7_cyc = (active_cyc > dsp_cyc) ? (active_cyc - dsp_cyc) : 0u;
    uint32_t m7_us = m7_cyc / S2_AP_CYC_PER_US;
    uint32_t dsp_us = dsp_cyc / S2_AP_CYC_PER_US;
    uint32_t wall_us = active_cyc / S2_AP_CYC_PER_US;
    g_prof_m7_us_sum += m7_us;
    g_prof_m7_us_cnt++;
    if (m7_us > g_prof_m7_us_max) g_prof_m7_us_max = m7_us;
    if (out_m7_us) *out_m7_us = m7_us;
    if (out_dsp_us) *out_dsp_us = dsp_us;
    if (out_wall_us) *out_wall_us = wall_us;
}

static __attribute__((noinline)) int s2a_sync_preamble_cm7(const int16_t *const pre_iq[4],
                                                           uint32_t pre_n,
                                                           uint8_t valid_mask,
                                                           uint8_t bw_mhz,
                                                           const falcon_dsp_blk_stats_t *pre_stats,
                                                           falcon_s2a_sync_scratch_t *scr,
                                                           falcon_s2a_sync_t *out,
                                                           int compute_pa,
                                                           uint32_t *out_best_ia)
{
    return falcon_s2a_sync_preamble_core(pre_iq, pre_n, valid_mask, bw_mhz,
                                         pre_stats, scr, out, compute_pa, out_best_ia);
}

static int s2a_wait_door2(uint32_t target_wr, uint32_t timeout_us, uint32_t *io_wait_cyc)
{
    if ((int32_t)(S2_REG32(S2_FALCON_DOOR2_WR_CNT) - target_wr) >= 0) return 0;
    uint32_t t0 = cm7_cycles();
    uint32_t to_cyc = timeout_us * S2_AP_CYC_PER_US;
    uint32_t iter = 0u;
    while ((int32_t)(S2_REG32(S2_FALCON_DOOR2_WR_CNT) - target_wr) < 0) {
        if (g_stream_stop) {
            if (io_wait_cyc) *io_wait_cyc += (uint32_t)(cm7_cycles() - t0);
            return 1;
        }
        if ((uint32_t)(cm7_cycles() - t0) >= to_cyc) {
            if (io_wait_cyc) *io_wait_cyc += (uint32_t)(cm7_cycles() - t0);
            return -2;
        }
        if ((++iter & 0x3fu) == 0u) poll_midstream_cmd();
    }
    if (io_wait_cyc) *io_wait_cyc += (uint32_t)(cm7_cycles() - t0);
    return 0;
}

/* Process one burst through Stage 2A (OP 33 -> OP 34 -> OP 35) and emit "FBL2".
 * Uses WB-WA cached Door 2 & SHARERAM staging, DTCM staging for CFO/W/ROT/SFO,
 * and 2-bank overlapped DSP/AP execution. When early_start != 0, waits on Door 2
 * for preamble (start_wr + 1024) and each Pass-1 chunk as symbols arrive live.
 * When dry_run_tx != 0, writes FBL2 header+payload to S2_FALCON_USB_TX_BUF0 without USB TX kick.
 * Returns: 1 = handled (FBL2 emitted or invalid/trunc dropped), 0 = fallback to Stage 1 FBS1,
 *         -2 = stale burst skipped/timeout (g_s2a_skip++), -1 = DSP/USB error. */
static int process_s2a_burst_ex(uint8_t valid_mask, uint32_t bw_mhz, uint32_t llr_fmt,
                                uint32_t wr0_base, uint32_t start_wr, uint32_t emit_n,
                                uint32_t burst_start_ts, uint32_t b_max_pwr,
                                uint32_t *tx_slot, uint32_t *out_consumed,
                                uint32_t d2_base, uint32_t d2_stride, uint32_t d2_words,
                                int dry_run_tx, int early_start,
                                uint32_t out_ant_pwr[4], uint8_t out_clip_pct[4],
                                uint32_t *out_max_pwr,
                                uint32_t *out_m7_us, uint32_t *out_dsp_us,
                                falcon_s2a_smoke_prof_t *out_prof)
{
    uint32_t t_m7_0 = cm7_cycles();
    uint32_t dsp_cyc_0 = g_prof_dsp_cyc_total;
    uint32_t wait_cyc = 0u;
    if (out_consumed) *out_consumed = 0u;
    if (out_max_pwr) *out_max_pwr = 0u;
    if (out_ant_pwr) {
        out_ant_pwr[0] = 0u; out_ant_pwr[1] = 0u; out_ant_pwr[2] = 0u; out_ant_pwr[3] = 0u;
    }
    if (out_clip_pct) {
        out_clip_pct[0] = 0u; out_clip_pct[1] = 0u; out_clip_pct[2] = 0u; out_clip_pct[3] = 0u;
    }
    if (out_prof) {
        out_prof->cp_us = 0u; out_prof->sy_us = 0u; out_prof->sg_us = 0u; out_prof->dt_us = 0u;
        out_prof->m7_us = 0u; out_prof->dsp_us = 0u; out_prof->n_syms = 0u; out_prof->wall_us = 0u;
    }
    const uint32_t stale_lim = (bw_mhz == 20u) ? FALCON_S2A_STALE_20M : FALCON_S2A_STALE_10M;
    const uint32_t stale_mid_lim = (bw_mhz == 20u) ? FALCON_S2A_STALE_MID_20M : FALCON_S2A_STALE_MID;
    uint32_t w0 = (start_wr - wr0_base) & (d2_words - 1u);
    uint32_t pre_n = (emit_n > 896u) ? 896u : emit_n;
    uint32_t sync_n = (pre_n > 512u) ? 512u : pre_n;
    if (sync_n < 320u || valid_mask == 0u) {
        g_s2a_sig_f++;
        g_s2a_err_stf++;
        s2a_record_m7_prof(t_m7_0, dsp_cyc_0, wait_cyc, out_m7_us, out_dsp_us, 0);
        return 1;
    }

    if (early_start && !dry_run_tx) {
        int wrc = s2a_wait_door2(start_wr + 1024u, 5000u, 0);
        if (wrc != 0) {
            if (wrc == -2) { g_s2a_skip++; g_s2a_skip_wait++; }
            s2a_record_m7_prof(t_m7_0, dsp_cyc_0, wait_cyc, out_m7_us, out_dsp_us, 0);
            return (wrc == -2) ? -2 : 1;
        }
        /* Restart timer after preamble arrival wait so m7_us/wall_us measure active decode */
        t_m7_0 = cm7_cycles();
        dsp_cyc_0 = g_prof_dsp_cyc_total;
    }

    /* Kick silicon OP_DC_STATS(30) + DDMA_OUT to WB-WA S2A_SRAM_PRESTATS first so it
     * overlaps cleanly with Door 2 DCIMVAC / wrap-copy below (ZERO direct DMEM reads!). */
    uint32_t dsp_sy_0 = g_prof_dsp_cyc_total;
    int bpre_kicked = 0;
    uint32_t bpre_t0 = 0u;
    if ((sync_n & 15u) == 0u && (w0 & 3u) == 0u && (d2_words & 3u) == 0u) {
        volatile struct s2_dsp_batch_cmd *bpre =
            (volatile struct s2_dsp_batch_cmd *)(uintptr_t)(S2_DSP_MEM_GLOBAL + FDSP_DMEM_S2A_BATCH0);
        uint32_t nbp = 0u;
        for (uint32_t a = 0u; a < 4u; a++) {
            if (!(valid_mask & (1u << a))) continue;
            uint32_t base_ext = d2_base + a * d2_stride;
            uint32_t dst_ant = FDSP_DMEM_S2A_RAW + a * 2048u;
            uint32_t n1 = d2_words - w0;
            if (n1 > sync_n) n1 = sync_n;
            uint32_t n2 = sync_n - n1;
            bpre[nbp].op = FALCON_DSP_OP_DDMA_IN;
            bpre[nbp].a0 = base_ext + w0 * 4u;
            bpre[nbp].a1 = dst_ant;
            bpre[nbp].a2 = n1 * 4u;
            bpre[nbp].a3 = 0u;
            nbp++;
            if (n2 > 0u) {
                bpre[nbp].op = FALCON_DSP_OP_DDMA_IN;
                bpre[nbp].a0 = base_ext;
                bpre[nbp].a1 = dst_ant + n1 * 4u;
                bpre[nbp].a2 = n2 * 4u;
                bpre[nbp].a3 = 0u;
                nbp++;
            }
            bpre[nbp].op = FALCON_DSP_OP_DC_STATS;
            bpre[nbp].a0 = dst_ant;
            bpre[nbp].a1 = FDSP_DMEM_S2A_PRESTATS + a * 64u;
            bpre[nbp].a2 = sync_n;
            bpre[nbp].a3 = FALCON_DSP_CLIP_THR_12B;
            nbp++;
        }
        if (nbp > 0u) {
            bpre[nbp].op = FALCON_DSP_OP_DDMA_OUT;
            bpre[nbp].a0 = FDSP_DMEM_S2A_PRESTATS;
            bpre[nbp].a1 = S2A_SRAM_PRESTATS;
            bpre[nbp].a2 = 256u;
            bpre[nbp].a3 = 0u;
            nbp++;
            cm7_dsb();
            if (dsp_kick_async(FALCON_DSP_OP_EXEC_BATCH, FDSP_DMEM_S2A_BATCH0, nbp, 0u, 0u, &bpre_t0) != 0) {
                s2a_record_m7_prof(t_m7_0, dsp_cyc_0, wait_cyc, out_m7_us, out_dsp_us, 0);
                return -1;
            }
            bpre_kicked = 1;
        }
    }

    /* Phase cp: invalidate sync_n samples (<=512/ant) in WB-WA Door 2/smoke window
     * overlapped with bpre DSP execution. */
    const int16_t *pre_ptrs[4] = { 0, 0, 0, 0 };
    if (w0 + sync_n <= d2_words) {
        for (uint32_t a = 0u; a < 4u; a++) {
            if (!(valid_mask & (1u << a))) continue;
            uint32_t addr = d2_base + a * d2_stride + w0 * 4u;
            cm7_dcache_invalidate_range(addr, sync_n * 4u);
            pre_ptrs[a] = (const int16_t *)(uintptr_t)addr;
        }
    } else {
        uint32_t n1 = d2_words - w0;
        uint32_t n2 = sync_n - n1;
        for (uint32_t a = 0u; a < 4u; a++) {
            if (!(valid_mask & (1u << a))) continue;
            uint32_t base = d2_base + a * d2_stride;
            cm7_dcache_invalidate_range(base + w0 * 4u, n1 * 4u);
            s2a_copy_u32(g_s2a_pre[a], (const void *)(uintptr_t)(base + w0 * 4u), n1);
            cm7_dcache_invalidate_range(base, n2 * 4u);
            s2a_copy_u32(g_s2a_pre[a] + n1 * 2u, (const void *)(uintptr_t)base, n2);
            pre_ptrs[a] = g_s2a_pre[a];
        }
    }
    uint32_t t_cp_end = cm7_cycles();

    falcon_dsp_blk_stats_t pre_stats[4];
    int pre_stats_valid = 0;
    for (uint32_t a = 0u; a < 4u; a++) {
        pre_stats[a].ac_energy = 0u;
        pre_stats[a].dc_i = 0;
        pre_stats[a].dc_q = 0;
        pre_stats[a].peak = 0u;
        pre_stats[a].clip_cnt = 0u;
        pre_stats[a].shift = 0u;
        pre_stats[a].corr_re = 0;
        pre_stats[a].corr_im = 0;
    }
    if (bpre_kicked) {
        if (dsp_wait_done(bpre_t0, 0, 0) != 0) {
            s2a_record_m7_prof(t_m7_0, dsp_cyc_0, wait_cyc, out_m7_us, out_dsp_us, 0);
            return -1;
        }
        cm7_dcache_invalidate_range(S2A_SRAM_PRESTATS, 256u);
        uint32_t n_div = sync_n >> 6;
        uint32_t p_max_pwr = 0u;
        for (uint32_t a = 0u; a < 4u; a++) {
            if (!(valid_mask & (1u << a))) continue;
            const falcon_dsp_blk_stats_t *bst =
                (const falcon_dsp_blk_stats_t *)(uintptr_t)(S2A_SRAM_PRESTATS + a * 64u);
            pre_stats[a].ac_energy = bst->ac_energy;
            pre_stats[a].dc_i = bst->dc_i;
            pre_stats[a].dc_q = bst->dc_q;
            pre_stats[a].peak = bst->peak;
            pre_stats[a].clip_cnt = bst->clip_cnt;
            uint32_t apwr = n_div ? ((bst->ac_energy / n_div) << 4) : 0u;
            uint32_t cpct = (bst->clip_cnt * 100u) / sync_n;
            if (cpct > 100u) cpct = 100u;
            if (out_ant_pwr) out_ant_pwr[a] = apwr;
            if (out_clip_pct) out_clip_pct[a] = (uint8_t)cpct;
            if (apwr > p_max_pwr) p_max_pwr = apwr;
        }
        if (out_max_pwr) *out_max_pwr = p_max_pwr;
        if (p_max_pwr > 0u) b_max_pwr = p_max_pwr;
        pre_stats_valid = 1;
    }

    /* Phase sy: preamble sync, CFO, per-ant DC & clip% (lazy 2-ant fast path; kurtosis
     * deferred to overlap with bc0 DSP wait below). Poll USB first so completed async TX
     * from the previous burst is timed/reaped before M7 sync runs. */
    if (!dry_run_tx) poll_midstream_cmd();
    falcon_s2a_sync_t sync;
    uint32_t best_ia = 0u;
    if (s2a_sync_preamble_cm7(pre_ptrs, sync_n, valid_mask, (uint8_t)bw_mhz,
                              pre_stats_valid ? pre_stats : NULL,
                              &g_s2a_scr, &sync, 0, &best_ia) != 0) {
        g_s2a_sig_f++;
        g_s2a_err_stf++;
        s2a_record_m7_prof(t_m7_0, dsp_cyc_0, wait_cyc, out_m7_us, out_dsp_us, 0);
        return 1;
    }
    uint32_t t_sy_end = cm7_cycles();
    uint32_t dsp_sy_cyc = g_prof_dsp_cyc_total - dsp_sy_0;
    uint32_t dsp_sg_0 = g_prof_dsp_cyc_total;

    /* Phase sg: direct Door 2 -> DSP preamble EXEC_BATCH via OP 33 CP_STRIP_4X4 (zero M7 PRE_IN copy!) */
    uint32_t t_ltf1 = sync.t_ltf1;
    uint32_t t_ltf_win = (t_ltf1 >= 2u) ? (t_ltf1 - 2u) : t_ltf1;
    uint32_t t_lsig  = t_ltf1 + 142u;
    uint32_t t_hs1   = t_ltf1 + 222u;
    uint32_t t_hs2   = t_ltf1 + 302u;
    uint32_t t_htltf = t_ltf1 + 462u;
    uint32_t t_data0 = t_ltf1 + 542u;
    (void)pre_n;
    if (t_htltf + 64u > emit_n) {
        g_s2a_sig_f++;
        g_s2a_err_htsig++;
        s2a_record_m7_prof(t_m7_0, dsp_cyc_0, wait_cyc, out_m7_us, out_dsp_us, 0);
        return 1;
    }
    if (!dry_run_tx &&
        (uint32_t)(S2_REG32(S2_FALCON_DOOR2_WR_CNT) - start_wr) >= stale_lim) {
        g_s2a_skip++;
        g_s2a_skip_pre++;
        s2a_record_m7_prof(t_m7_0, dsp_cyc_0, wait_cyc, out_m7_us, out_dsp_us, 0);
        return -2;
    }

    falcon_s2a_build_cfo_vec(sync.dphi_rad, g_s2a_cfo_dtcm);
    falcon_s2a_pack_dc_iq(&sync, g_s2a_cfo_dtcm + 128);
    s2a_copy_u32((void *)(uintptr_t)S2A_SRAM_CFO, g_s2a_cfo_dtcm, 68u);

    uint32_t w_pre = (w0 + t_ltf_win) & (d2_words - 1u);
    uint32_t sub0  = w_pre & 3u;
    uint32_t w_al  = w_pre & ~3u;
    uint32_t span_samps = (t_htltf + 64u) - t_ltf_win;
    uint32_t n_xfer = (span_samps + sub0 + 15u) & ~15u;
    const uint32_t pre_stride_b = 784u * 4u; /* 3136 B (64B-aligned); 4x = 12544 B <= 16384 B RAW */

    volatile struct s2_dsp_batch_cmd *bc0 =
        (volatile struct s2_dsp_batch_cmd *)(uintptr_t)(S2_DSP_MEM_GLOBAL + FDSP_DMEM_S2A_BATCH0);
    uint32_t nb0 = 0u;
    bc0[nb0].op = FALCON_DSP_OP_DDMA_IN;
    bc0[nb0].a0 = S2A_SRAM_CFO;
    bc0[nb0].a1 = FDSP_DMEM_S2A_CFO;
    bc0[nb0].a2 = 272u;
    bc0[nb0].a3 = 0u;
    nb0++;
    for (uint32_t a = 0u; a < 4u; a++) {
        if (!(valid_mask & (1u << a))) continue;
        uint32_t base_ext = d2_base + a * d2_stride;
        uint32_t n1 = d2_words - w_al;
        if (n1 > n_xfer) n1 = n_xfer;
        uint32_t n2 = n_xfer - n1;
        bc0[nb0].op = FALCON_DSP_OP_DDMA_IN;
        bc0[nb0].a0 = base_ext + w_al * 4u;
        bc0[nb0].a1 = FDSP_DMEM_S2A_RAW + a * pre_stride_b;
        bc0[nb0].a2 = n1 * 4u;
        bc0[nb0].a3 = 0u;
        nb0++;
        if (n2 > 0u) {
            bc0[nb0].op = FALCON_DSP_OP_DDMA_IN;
            bc0[nb0].a0 = base_ext;
            bc0[nb0].a1 = FDSP_DMEM_S2A_RAW + a * pre_stride_b + n1 * 4u;
            bc0[nb0].a2 = n2 * 4u;
            bc0[nb0].a3 = 0u;
            nb0++;
        }
    }
    const uint32_t pre_s_enc = (((pre_stride_b >> 4) & 0xfffffu) << FALCON_S2A_FFT_STRIDE_SHIFT) |
                               (sync.in_shift & FALCON_S2A_FFT_SHIFT_MASK) |
                               FALCON_S2A_FFT_CP_STRIP_4X4;
    static const uint32_t k_pre_out_off[4] = { 0u, 1024u, 2048u, 5120u };
    static const uint32_t k_pre_out_len[4] = { 1024u, 1024u, 3072u, 1024u };
    const uint32_t pre_rels[4] = { 0u, 64u, t_lsig - t_ltf_win, t_htltf - t_ltf_win };
    for (uint32_t j = 0u; j < 4u; j++) {
        uint32_t tot = pre_rels[j] + sub0;
        bc0[nb0].op = FALCON_DSP_OP_FFT64_4ANT;
        bc0[nb0].a0 = FDSP_DMEM_S2A_RAW + (tot & ~3u) * 4u;
        bc0[nb0].a1 = FDSP_DMEM_S2A_FFT;
        bc0[nb0].a2 = FDSP_DMEM_S2A_CFO;
        bc0[nb0].a3 = pre_s_enc | ((tot & FALCON_S2A_FFT_OFF_MASK) << FALCON_S2A_FFT_OFF_SHIFT);
        nb0++;
        bc0[nb0].op = FALCON_DSP_OP_DDMA_OUT;
        bc0[nb0].a0 = FDSP_DMEM_S2A_FFT;
        bc0[nb0].a1 = S2A_SRAM_FFT0 + k_pre_out_off[j];
        bc0[nb0].a2 = k_pre_out_len[j];
        bc0[nb0].a3 = 0u;
        nb0++;
    }
    cm7_dsb();
    uint32_t sg_t0 = 0u;
    if (dsp_kick_async(FALCON_DSP_OP_EXEC_BATCH, FDSP_DMEM_S2A_BATCH0, nb0, 0u, 0u, &sg_t0) != 0) {
        s2a_record_m7_prof(t_m7_0, dsp_cyc_0, wait_cyc, out_m7_us, out_dsp_us, 0);
        return -1;
    }
    /* Overlap PA-compression kurtosis check (0-wait-state DTCM) with sg DSP FFT batch! */
    sync.pa_comp = falcon_s2a_compute_kurtosis_from_scr(&g_s2a_scr, best_ia, sync.t_ltf1, sync_n);
    sync.pa_valid = 1u;
    if (dsp_wait_done(sg_t0, 0, 0) != 0) {
        s2a_record_m7_prof(t_m7_0, dsp_cyc_0, wait_cyc, out_m7_us, out_dsp_us, 0);
        return -1;
    }
    cm7_dcache_invalidate_range(S2A_SRAM_FFT0, 6144u);

    const int16_t (*y_ltf1)[128]  = (const int16_t (*)[128])(uintptr_t)(S2A_SRAM_FFT0 + 0u);
    const int16_t (*y_ltf2)[128]  = (const int16_t (*)[128])(uintptr_t)(S2A_SRAM_FFT0 + 1024u);
    const int16_t (*y_lsig)[128]  = (const int16_t (*)[128])(uintptr_t)(S2A_SRAM_FFT0 + 2048u);
    const int16_t (*y_hs1)[128]   = (const int16_t (*)[128])(uintptr_t)(S2A_SRAM_FFT0 + 3072u);
    const int16_t (*y_hs2)[128]   = (const int16_t (*)[128])(uintptr_t)(S2A_SRAM_FFT0 + 4096u);
    const int16_t (*y_htltf)[128] = (const int16_t (*)[128])(uintptr_t)(S2A_SRAM_FFT0 + 5120u);

    if (falcon_s2a_est_lltf_ex(y_ltf1, y_ltf2, valid_mask, sync.dphi_rad, sync.clip_pct, &g_s2a_chest) != 0) {
        g_s2a_sig_f++;
        g_s2a_err_stf++;
        s2a_record_m7_prof(t_m7_0, dsp_cyc_0, wait_cyc, out_m7_us, out_dsp_us, 0);
        return 1;
    }
    uint8_t lsig_rate = 0u;
    uint16_t lsig_len = 0u;
    float dn_lsig = (float)(t_lsig - t_ltf_win) * sync.dphi_rad;
    if (falcon_s2a_decode_lsig_mrc(y_lsig, &g_s2a_chest, dn_lsig, &lsig_rate, &lsig_len) != 0) {
        g_s2a_sig_f++;
        g_s2a_err_lsig++;
        s2a_record_m7_prof(t_m7_0, dsp_cyc_0, wait_cyc, out_m7_us, out_dsp_us, 0);
        return 1;
    }
    uint8_t mcs = 0u, cbw40 = 0u, ldpc = 0u;
    uint16_t ht_len = 0u;
    int hrc = falcon_s2a_decode_htsig_mrc(y_hs1, y_hs2, &g_s2a_chest,
                                          (float)(t_hs1 - t_ltf_win) * sync.dphi_rad,
                                          (float)(t_hs2 - t_ltf_win) * sync.dphi_rad,
                                          &mcs, &ht_len, &cbw40, &ldpc);
    if (hrc < 0) {
        g_s2a_sig_f++;
        g_s2a_err_htsig++;
        s2a_record_m7_prof(t_m7_0, dsp_cyc_0, wait_cyc, out_m7_us, out_dsp_us, 0);
        return 1;
    }
    /* Unsupported mode (legacy 11a, MCS outside 1..4, CBW40): clean Stage 1 FBS1 fallback */
    if (hrc == 0 || mcs < 1u || mcs > 4u || cbw40 != 0u) {
        s2a_record_m7_prof(t_m7_0, dsp_cyc_0, wait_cyc, out_m7_us, out_dsp_us, 0);
        return 0;
    }

    uint32_t n_syms = 0u;
    if (ldpc != 0u) {
        falcon_ldpc_params_t lp;
        if (falcon_ldpc_mcs_params(mcs, ht_len, &lp) == 0) {
            n_syms = lp.n_sym;
        }
    } else {
        uint32_t n_dbps = (mcs == 1u) ? 52u : (mcs == 2u) ? 78u : (mcs == 3u) ? 104u : 156u;
        n_syms = (16u + (uint32_t)ht_len * 8u + 6u + n_dbps - 1u) / n_dbps;
    }
    if (n_syms == 0u || n_syms > 272u || t_data0 + (n_syms - 1u) * 80u + 64u > emit_n) {
        g_s2a_sig_f++;
        g_s2a_err_htsig++;
        s2a_record_m7_prof(t_m7_0, dsp_cyc_0, wait_cyc, out_m7_us, out_dsp_us, 0);
        return 1;
    }

    int pa_comp = (int)sync.pa_comp;
    int16_t snr_q4 = 0;
    if (falcon_s2a_refine_htltf_and_build_cfg(&g_s2a_chest, y_htltf,
                                              (float)(t_htltf - t_ltf_win) * sync.dphi_rad,
                                              mcs, (uint8_t)llr_fmt, pa_comp,
                                              g_s2a_w_dtcm,
                                              &g_s2a_cfg, &snr_q4) != 0) {
        g_s2a_sig_f++;
        g_s2a_err_htsig++;
        s2a_record_m7_prof(t_m7_0, dsp_cyc_0, wait_cyc, out_m7_us, out_dsp_us, 0);
        return 1;
    }
    s2a_copy_u32((void *)(uintptr_t)S2A_SRAM_W, g_s2a_w_dtcm, 256u);
    cm7_dsb();
    uint32_t t_sg_end = cm7_cycles();
    uint32_t dsp_sg_cyc = g_prof_dsp_cyc_total - dsp_sg_0;
    uint32_t dsp_dt_0 = g_prof_dsp_cyc_total;

    /* Phase dt: 2-bank overlapped Pass 1 (skip clip-excluded ants; prepend W on c==0) */
    uint32_t bytes_per_sym = (mcs >= 3u) ? 104u : 52u;
    if (llr_fmt == FALCON_DSP_LLR_FMT_INT8) bytes_per_sym <<= 1;
    const uint8_t mrc_mask = g_s2a_chest.active_mask;
    const int need_hdd = (pa_comp && mcs <= 2u && n_syms >= 16u);
    const uint32_t hdd_shift = (n_syms >= 96u) ? 2u : (n_syms >= 48u) ? 1u : 0u;
    g_s2a_hdd_shift = hdd_shift;
    g_s2a_hdd_cnt = 0u;
    falcon_s2a_cpe_init(&g_s2a_cpe, sync.dphi_rad, g_s2a_cfg.pilot_base);

    uint32_t n_chunks = (n_syms + 15u) >> 4;
    int prev_valid = 0;
    uint32_t prev_t0 = 0u, prev_sym0 = 0u, prev_syms = 0u, prev_bank = 0u;
    for (uint32_t c = 0u; c < n_chunks; c++) {
        uint32_t sym0 = c << 4;
        uint32_t data_rel = t_data0 + sym0 * 80u;
        uint32_t sym_wr = start_wr + data_rel;
        uint32_t chunk_syms = n_syms - sym0;
        if (chunk_syms > 16u) chunk_syms = 16u;
        uint32_t need_samps = (chunk_syms - 1u) * 80u + 64u;
        if (!dry_run_tx) {
            poll_midstream_cmd();
            if (g_stream_stop) {
                if (prev_valid) (void)dsp_wait_done(prev_t0, 0, 0);
                s2a_record_m7_prof(t_m7_0, dsp_cyc_0, wait_cyc, out_m7_us, out_dsp_us, 0);
                return 1;
            }
            if ((uint32_t)(S2_REG32(S2_FALCON_DOOR2_WR_CNT) - sym_wr) >= stale_mid_lim) {
                if (prev_valid) (void)dsp_wait_done(prev_t0, 0, 0);
                g_s2a_skip++;
                g_s2a_skip_mid++;
                s2a_record_m7_prof(t_m7_0, dsp_cyc_0, wait_cyc, out_m7_us, out_dsp_us, 0);
                return -2;
            }
        }
        uint32_t bank = c & 1u;
        uint32_t batch_dmem = bank ? FDSP_DMEM_S2A_BATCH1 : FDSP_DMEM_S2A_BATCH0;
        uint32_t z_sram     = bank ? S2A_SRAM_Z1 : S2A_SRAM_Z0;
        uint32_t w_start = (w0 + data_rel) & (d2_words - 1u);
        uint32_t sub_off = w_start & 3u;
        uint32_t w_aligned = w_start & ~3u;
        uint32_t n_xfer = (need_samps + sub_off + 15u) & ~15u; /* 64B-aligned stride_b for vlddw/ld2dw */
        uint32_t stride_b = n_xfer * 4u;

        volatile struct s2_dsp_batch_cmd *bc =
            (volatile struct s2_dsp_batch_cmd *)(uintptr_t)(S2_DSP_MEM_GLOBAL + batch_dmem);
        uint32_t nb = 0u;
        if (c == 0u) {
            bc[nb].op = FALCON_DSP_OP_DDMA_IN;
            bc[nb].a0 = S2A_SRAM_W;
            bc[nb].a1 = FDSP_DMEM_S2A_W;
            bc[nb].a2 = 1024u;
            bc[nb].a3 = 0u;
            nb++;
        }
        for (uint32_t a = 0u; a < 4u; a++) {
            if (!(mrc_mask & (1u << a))) continue;
            uint32_t base_ext = d2_base + a * d2_stride;
            uint32_t n1 = d2_words - w_aligned;
            if (n1 > n_xfer) n1 = n_xfer;
            uint32_t n2 = n_xfer - n1;
            bc[nb].op = FALCON_DSP_OP_DDMA_IN;
            bc[nb].a0 = base_ext + w_aligned * 4u;
            bc[nb].a1 = FDSP_DMEM_S2A_RAW + a * stride_b;
            bc[nb].a2 = n1 * 4u;
            bc[nb].a3 = 0u;
            nb++;
            if (n2 > 0u) {
                bc[nb].op = FALCON_DSP_OP_DDMA_IN;
                bc[nb].a0 = base_ext;
                bc[nb].a1 = FDSP_DMEM_S2A_RAW + a * stride_b + n1 * 4u;
                bc[nb].a2 = n2 * 4u;
                bc[nb].a3 = 0u;
                nb++;
            }
        }
        uint32_t f33 = FALCON_S2A_FFT_CP_STRIP_4X4 |
                       ((sub_off & FALCON_S2A_FFT_OFF_MASK) << FALCON_S2A_FFT_OFF_SHIFT) |
                       (((stride_b >> 4) & 0xfffffu) << FALCON_S2A_FFT_STRIDE_SHIFT) |
                       (sync.in_shift & FALCON_S2A_FFT_SHIFT_MASK);
        for (uint32_t sb = 0u; sb * 4u < chunk_syms; sb++) {
            uint32_t n_sub = chunk_syms - sb * 4u;
            if (n_sub > 4u) n_sub = 4u;
            uint32_t raw_sb = FDSP_DMEM_S2A_RAW + sb * 4u * 80u * 4u;
            uint32_t z_sb   = FDSP_DMEM_S2A_Z + (sym0 + sb * 4u) * 256u;
            bc[nb].op = FALCON_DSP_OP_FFT64_4ANT;
            bc[nb].a0 = raw_sb;
            bc[nb].a1 = FDSP_DMEM_S2A_FFT;
            bc[nb].a2 = FDSP_DMEM_S2A_CFO;
            bc[nb].a3 = f33;
            nb++;
            bc[nb].op = FALCON_DSP_OP_MRC4;
            bc[nb].a0 = FDSP_DMEM_S2A_FFT;
            bc[nb].a1 = FDSP_DMEM_S2A_W;
            bc[nb].a2 = z_sb;
            bc[nb].a3 = n_sub;
            nb++;
        }
        bc[nb].op = FALCON_DSP_OP_DDMA_OUT;
        bc[nb].a0 = FDSP_DMEM_S2A_Z + sym0 * 256u;
        bc[nb].a1 = z_sram;
        bc[nb].a2 = chunk_syms * 256u;
        bc[nb].a3 = 0u;
        nb++;
        cm7_dsb();
        if (prev_valid) {
            if (dsp_wait_done(prev_t0, 0, 0) != 0) {
                s2a_record_m7_prof(t_m7_0, dsp_cyc_0, wait_cyc, out_m7_us, out_dsp_us, 0);
                return -1;
            }
        }
        if (early_start && !dry_run_tx) {
            int wrc = s2a_wait_door2(start_wr + data_rel + need_samps + 16u, 5000u, &wait_cyc);
            if (wrc != 0) {
                if (wrc == -2) { g_s2a_skip++; g_s2a_skip_wait++; }
                s2a_record_m7_prof(t_m7_0, dsp_cyc_0, wait_cyc, out_m7_us, out_dsp_us, 0);
                return (wrc == -2) ? -2 : 1;
            }
            if ((uint32_t)(S2_REG32(S2_FALCON_DOOR2_WR_CNT) - sym_wr) >= stale_mid_lim) {
                g_s2a_skip++;
                g_s2a_skip_mid++;
                s2a_record_m7_prof(t_m7_0, dsp_cyc_0, wait_cyc, out_m7_us, out_dsp_us, 0);
                return -2;
            }
        }
        uint32_t cur_t0 = 0u;
        if (dsp_kick_async(FALCON_DSP_OP_EXEC_BATCH, batch_dmem, nb, 0u, 0u, &cur_t0) != 0) {
            s2a_record_m7_prof(t_m7_0, dsp_cyc_0, wait_cyc, out_m7_us, out_dsp_us, 0);
            return -1;
        }
        if (prev_valid) {
            uint32_t pz_sram = prev_bank ? S2A_SRAM_Z1 : S2A_SRAM_Z0;
            cm7_dcache_invalidate_range(pz_sram, prev_syms * 256u);
            s2a_extract_z_bank(pz_sram, prev_sym0, prev_syms, need_hdd, hdd_shift);
        }
        prev_valid = 1;
        prev_t0 = cur_t0;
        prev_sym0 = sym0;
        prev_syms = chunk_syms;
        prev_bank = bank;
    }
    if (prev_valid) {
        if (dsp_wait_done(prev_t0, 0, 0) != 0) {
            s2a_record_m7_prof(t_m7_0, dsp_cyc_0, wait_cyc, out_m7_us, out_dsp_us, 0);
            return -1;
        }
        uint32_t pz_sram = prev_bank ? S2A_SRAM_Z1 : S2A_SRAM_Z0;
        cm7_dcache_invalidate_range(pz_sram, prev_syms * 256u);
        s2a_extract_z_bank(pz_sram, prev_sym0, prev_syms, need_hdd, hdd_shift);
    }

    int use_sfo = falcon_s2a_cpe_finish(&g_s2a_cpe, n_syms, mcs, pa_comp,
                                        g_s2a_rot_dtcm, g_s2a_sfo_dtcm);
    if (need_hdd) {
        falcon_s2a_refine_hdd_sfo_t(g_s2a_z_hdd_t, g_s2a_hdd_cnt, n_syms, mcs, pa_comp,
                                    g_s2a_rot_dtcm, g_s2a_sfo_dtcm, &use_sfo);
    }
    uint32_t rot_xfer = (n_syms * 4u + 15u) & ~15u;
    s2a_copy_u32((void *)(uintptr_t)S2A_SRAM_ROT, g_s2a_rot_dtcm, rot_xfer >> 2);
    if (use_sfo) {
        s2a_copy_u32((void *)(uintptr_t)S2A_SRAM_SFO, g_s2a_sfo_dtcm, 64u);
    }
    g_s2a_cfg.ext_rot_addr = FDSP_DMEM_S2A_ROT;
    g_s2a_cfg.sfo_addr = use_sfo ? FDSP_DMEM_S2A_SFO : 0u;
    s2a_copy_u32((void *)(uintptr_t)S2A_SRAM_CFG, &g_s2a_cfg, sizeof(g_s2a_cfg) >> 2);
    cm7_dsb();

    /* Merged Pass 2: DDMA_IN(ROT, [SFO], CFG) -> OP 35 chunks -> DDMA_OUT(tx_axi) */
    uint32_t pay_bytes = n_syms * bytes_per_sym;
    uint32_t pay_xfer = (pay_bytes + 15u) & ~15u;
    uint32_t tx_axi = dry_run_tx ? S2_FALCON_USB_TX_BUF0 :
                      ((*tx_slot) ? S2_FALCON_USB_TX_BUF1 : S2_FALCON_USB_TX_BUF0);
    volatile struct s2_dsp_batch_cmd *bc2 =
        (volatile struct s2_dsp_batch_cmd *)(uintptr_t)(S2_DSP_MEM_GLOBAL + FDSP_DMEM_S2A_BATCH0);
    uint32_t nb2 = 0u;
    bc2[nb2].op = FALCON_DSP_OP_DDMA_IN; bc2[nb2].a0 = S2A_SRAM_ROT; bc2[nb2].a1 = FDSP_DMEM_S2A_ROT; bc2[nb2].a2 = rot_xfer; bc2[nb2].a3 = 0u; nb2++;
    if (use_sfo) {
        bc2[nb2].op = FALCON_DSP_OP_DDMA_IN; bc2[nb2].a0 = S2A_SRAM_SFO; bc2[nb2].a1 = FDSP_DMEM_S2A_SFO; bc2[nb2].a2 = 256u; bc2[nb2].a3 = 0u; nb2++;
    }
    bc2[nb2].op = FALCON_DSP_OP_DDMA_IN; bc2[nb2].a0 = S2A_SRAM_CFG; bc2[nb2].a1 = FDSP_DMEM_S2A_CFG; bc2[nb2].a2 = sizeof(g_s2a_cfg); bc2[nb2].a3 = 0u; nb2++;
    for (uint32_t sym0 = 0u; sym0 < n_syms; sym0 += 64u) {
        uint32_t chunk = n_syms - sym0;
        if (chunk > 64u) chunk = 64u;
        bc2[nb2].op = FALCON_DSP_OP_LLR_DEMAP;
        bc2[nb2].a0 = FDSP_DMEM_S2A_Z + sym0 * 256u;
        bc2[nb2].a1 = FDSP_DMEM_S2A_LLR + sym0 * bytes_per_sym;
        bc2[nb2].a2 = FDSP_DMEM_S2A_CFG;
        bc2[nb2].a3 = (sym0 << 8) | (chunk & 0xffu);
        nb2++;
    }
    for (uint32_t off = 0u; off < pay_xfer; ) {
        uint32_t chunk = pay_xfer - off;
        if (chunk > FALCON_DDMA_MAX_CHUNK) chunk = FALCON_DDMA_MAX_CHUNK;
        bc2[nb2].op = FALCON_DSP_OP_DDMA_OUT;
        bc2[nb2].a0 = FDSP_DMEM_S2A_LLR + off;
        bc2[nb2].a1 = tx_axi + FALCON_DSP_LLR_HDR_SIZE + off;
        bc2[nb2].a2 = chunk;
        bc2[nb2].a3 = 0u;
        nb2++;
        off += chunk;
    }
    cm7_dsb();
    uint32_t p2_t0 = 0u;
    if (dsp_kick_async(FALCON_DSP_OP_EXEC_BATCH, FDSP_DMEM_S2A_BATCH0, nb2, 0u, 0u, &p2_t0) != 0) {
        s2a_record_m7_prof(t_m7_0, dsp_cyc_0, wait_cyc, out_m7_us, out_dsp_us, 0);
        return -1;
    }

    /* Overlap FBL2 header build & prior USB TX wait while DSP executes Pass 2! */
    int any_clip = 0;
    for (uint32_t a = 0u; a < 4u; a++) {
        if ((valid_mask & (1u << a)) && sync.clip_pct[a] >= FALCON_DSP_CLIP_EXCL_PCT) {
            any_clip = 1;
            break;
        }
    }
    uint32_t n_act_mrc = falcon_dsp_popcount8(mrc_mask);
    falcon_dsp_llr_hdr_t lh;
    lh.magic    = FALCON_DSP_LLR_MAGIC;
    lh.seq      = g_burst_seq++;
    lh.flags    = (uint16_t)(((g_dsp_alive && s2_dsp_rpc_mbox()->magic == FALCON_DSP_MAGIC_READY)
                                ? FALCON_LLR_FLAG_DSP_ALIVE : 0u) |
                             (ldpc ? FALCON_LLR_FLAG_LDPC : 0u) |
                             (n_act_mrc >= 2u ? FALCON_LLR_FLAG_MRC4 : 0u) |
                             (pa_comp ? FALCON_LLR_FLAG_PA_COMP : 0u) |
                             (any_clip ? FALCON_LLR_FLAG_CLIP : 0u) |
                             ((g_d2_ovr & 0xffu) << FALCON_LLR_FLAG_D2_OVR_SHIFT));
    lh.bw_mhz   = (uint8_t)bw_mhz;
    lh.mcs      = mcs;
    lh.ant_mask = mrc_mask;
    lh.llr_fmt  = (uint8_t)llr_fmt;
    lh.n_syms   = (uint16_t)n_syms;
    lh.ht_len   = ht_len;
    lh.gain_db  = (int16_t)(35 - 2 * (int32_t)g_stream_gain_idx);
    lh.snr_q4   = snr_q4;
    lh.cfo_hz   = sync.cfo_hz;
    lh.pwr      = b_max_pwr;
    lh.ts_ticks = burst_start_ts;

    int usb_rc = 0;
    if (!dry_run_tx) {
        uint32_t u_t0 = cm7_cycles();
        usb_rc = usb_wait_tx_idle();
        wait_cyc += (uint32_t)(cm7_cycles() - u_t0);
    }
    int dsp_rc = dsp_wait_done(p2_t0, 0, 0);
    if (dsp_rc != 0 || usb_rc != 0) {
        s2a_record_m7_prof(t_m7_0, dsp_cyc_0, wait_cyc, out_m7_us, out_dsp_us, 0);
        return -1;
    }
    if (out_consumed) *out_consumed = t_data0 + n_syms * 80u;

    volatile uint8_t *hdst = (volatile uint8_t *)(uintptr_t)tx_axi;
    const uint8_t *hsrc = (const uint8_t *)&lh;
    for (uint32_t i = 0u; i < FALCON_DSP_LLR_HDR_SIZE; i++) hdst[i] = hsrc[i];
    cm7_dsb();
    if (!dry_run_tx) {
        if (usb_kick_tx_async(tx_axi, FALCON_DSP_LLR_HDR_SIZE + pay_bytes) != 0) {
            g_dsp_drop++;
            s2a_record_m7_prof(t_m7_0, dsp_cyc_0, wait_cyc, out_m7_us, out_dsp_us, 0);
            return -1;
        }
        (*tx_slot) ^= 1u;
    }
    g_s2a_ok++;
    uint32_t t_end = cm7_cycles();
    uint32_t m7_us = 0u, dsp_us = 0u, wall_us = 0u;
    s2a_record_m7_prof(t_m7_0, dsp_cyc_0, wait_cyc, &m7_us, &dsp_us, &wall_us);
    if (out_m7_us) *out_m7_us = m7_us;
    if (out_dsp_us) *out_dsp_us = dsp_us;
    if (out_prof) {
        uint32_t sg_tot = (uint32_t)(t_sg_end - t_sy_end);
        uint32_t sg_m7  = (sg_tot > dsp_sg_cyc) ? (sg_tot - dsp_sg_cyc) : 0u;
        uint32_t dt_tot = (uint32_t)(t_end - t_sg_end);
        if (dt_tot > wait_cyc) dt_tot -= wait_cyc; else dt_tot = 0u;
        uint32_t dt_dsp = (uint32_t)(g_prof_dsp_cyc_total - dsp_dt_0);
        uint32_t dt_m7  = (dt_tot > dt_dsp) ? (dt_tot - dt_dsp) : 0u;
        uint32_t sy_tot = (uint32_t)(t_sy_end - t_cp_end);
        uint32_t sy_m7  = (sy_tot > dsp_sy_cyc) ? (sy_tot - dsp_sy_cyc) : 0u;
        out_prof->cp_us  = (uint16_t)((uint32_t)(t_cp_end - t_m7_0) / S2_AP_CYC_PER_US);
        out_prof->sy_us  = (uint16_t)(sy_m7 / S2_AP_CYC_PER_US);
        out_prof->sg_us  = (uint16_t)(sg_m7 / S2_AP_CYC_PER_US);
        out_prof->dt_us  = (uint16_t)(dt_m7 / S2_AP_CYC_PER_US);
        out_prof->m7_us  = (uint16_t)(m7_us > 0xffffu ? 0xffffu : m7_us);
        out_prof->dsp_us = (uint16_t)(dsp_us > 0xffffu ? 0xffffu : dsp_us);
        out_prof->n_syms = (uint16_t)n_syms;
        out_prof->wall_us = (uint16_t)(wall_us > 0xffffu ? 0xffffu : wall_us);
    }
    return 1;
}

static int process_s2a_burst(uint8_t valid_mask, uint32_t bw_mhz, uint32_t llr_fmt,
                             uint32_t wr0_base, uint32_t start_wr, uint32_t emit_n,
                             uint32_t burst_start_ts, uint32_t b_max_pwr,
                             uint32_t *tx_slot, uint32_t *out_consumed,
                             int early_start, uint32_t out_ant_pwr[4],
                             uint8_t out_clip_pct[4], uint32_t *out_max_pwr)
{
    return process_s2a_burst_ex(valid_mask, bw_mhz, llr_fmt, wr0_base, start_wr, emit_n,
                                burst_start_ts, b_max_pwr, tx_slot, out_consumed,
                                S2_FALCON_DOOR2_BASE, S2_FALCON_DOOR2_STRIDE,
                                S2_FALCON_DOOR2_WORDS, 0, early_start,
                                out_ant_pwr, out_clip_pct, out_max_pwr, 0, 0, 0);
}

/* Stage 1 / Stage 2A autonomous burst-gated Door 2 -> CEVA-XC DSP -> ping-pong USB 3.0 ("FBS1" / "FBL2")
 * Uses strictly linear, wrap-free synchronous DDMA (<= 16 KiB/chunk) + OP_SQUELCH_SCAN +
 * Stage 2A (OP 33..35 4-ant MRC + soft-LLR) or Stage 1 (OP_DC_STATS + OP_PACK_I8). */
static void run_falcon_stream(uint32_t ant_mask, uint32_t bw_mhz, uint32_t gain_idx, uint32_t fmt)
{
    if (ant_mask == 0u) ant_mask = 0x0fu;
    ant_mask &= 0x0fu;
    if (bw_mhz != 20u) bw_mhz = 10u;
    if (fmt != FALCON_DSP_FMT_INT16 &&
        fmt != FALCON_DSP_FMT_S2A_LLR4 &&
        fmt != FALCON_DSP_FMT_S2A_LLR8) {
        fmt = FALCON_DSP_FMT_INT8;
    }
    const int s2a_en = (fmt == FALCON_DSP_FMT_S2A_LLR4 || fmt == FALCON_DSP_FMT_S2A_LLR8);
    const uint32_t llr_fmt = (fmt == FALCON_DSP_FMT_S2A_LLR8)
        ? FALCON_DSP_LLR_FMT_INT8 : FALCON_DSP_LLR_FMT_PACK4;
    const uint32_t fbs1_fmt = (fmt == FALCON_DSP_FMT_INT16)
        ? FALCON_DSP_FMT_INT16 : FALCON_DSP_FMT_INT8;

    volatile struct s2_amt_lite_mailbox *lm =
        (volatile struct s2_amt_lite_mailbox *)(uintptr_t)FALCON_L1C_MBOX_GLOBAL;
    const uint32_t wr0_base = lm->door2_wr0;
    const uint32_t stale_lim = (bw_mhz == 20u) ? FALCON_S2A_STALE_20M : FALCON_S2A_STALE_10M;
    const uint32_t catchup_thr = (bw_mhz == 20u) ? FALCON_S2A_CATCHUP_THR_20M : FALCON_S2A_CATCHUP_THR;
    const uint32_t catchup_burst_thr = (bw_mhz == 20u) ? FALCON_S2A_CATCHUP_BURST_THR_20M : FALCON_S2A_CATCHUP_BURST_THR;
    const uint32_t catchup_keep = (bw_mhz == 20u) ? FALCON_S2A_CATCHUP_KEEP_20M : FALCON_S2A_CATCHUP_KEEP;
    uint32_t rd_cnt = wr0_base;
    uint32_t last_rewind_rd = wr0_base - 1u;
    uint32_t burst_start_ts = 0u;
    uint32_t last_tx_cyc = cm7_cycles();
    uint32_t last_ka_cyc = last_tx_cyc;
    uint32_t last_s2a_ok_cyc = last_tx_cyc;
    int      have_last_ok = 0;
    uint32_t last_ok_ant_pwr[4] = { 0u, 0u, 0u, 0u };
    uint8_t  last_ok_clip[4]    = { 0u, 0u, 0u, 0u };
    uint32_t win_pwr_sum = 0u;
    uint32_t win_pwr_cnt = 0u;
    uint32_t win_burst_pwr_max = 0u;
    uint32_t win_b_cnt = 0u;
    uint32_t win_b_ant_sum[4] = { 0u, 0u, 0u, 0u };
    uint32_t gain_blank_t0 = 0u;
    int      gain_blanking = 0;
    uint8_t  win_clip_max[4] = { 0u, 0u, 0u, 0u };
    uint32_t win_ant_pwr_sum[4] = { 0u, 0u, 0u, 0u };
    uint32_t b_pwr_sum[4]  = { 0u, 0u, 0u, 0u };
    uint32_t b_clip_sum[4] = { 0u, 0u, 0u, 0u };
    uint32_t b_blk_cnt     = 0u;
    uint32_t armed_pwr[4]  = { 0u, 0u, 0u, 0u };
    uint8_t  armed_clip[4] = { 0u, 0u, 0u, 0u };
    uint32_t tx_slot = 0u;
    int s2a_burst_done = 0;
    int s2a_bypass_burst = 0;
    int s2a_just_decoded = 0;
    uint32_t s2a_consec_stf_fail = 0u;
    g_stream_stop = 0u;
    g_clip_mask = 0u;
    g_stream_gain_idx = (uint8_t)(gain_idx & 0xffu);
    g_d2_ovr = 0u;
    g_dsp_drop = 0u;
    g_dsp_to = 0u;
    g_s2a_ok = 0u;
    g_s2a_sig_f = 0u;
    g_s2a_err_stf = 0u;
    g_s2a_err_lsig = 0u;
    g_s2a_err_htsig = 0u;
    g_s2a_skip = 0u;
    g_s2a_skip_catchup = 0u;
    g_s2a_skip_pre = 0u;
    g_s2a_skip_mid = 0u;
    g_s2a_skip_wait = 0u;
    g_dsp_alive = (s2_dsp_rpc_mbox()->magic == FALCON_DSP_MAGIC_READY) ? 1u : 0u;
    g_gain_dirty = 0u;
    g_pending_gain_valid = 0u;
    g_prof_dsp_us_sum = 0u;
    g_prof_dsp_us_cnt = 0u;
    g_prof_dsp_us_max = 0u;
    g_prof_dsp_cyc_total = 0u;
    g_prof_m7_us_sum = 0u;
    g_prof_m7_us_cnt = 0u;
    g_prof_m7_us_max = 0u;
    g_prof_usb_us_sum = 0u;
    g_prof_usb_us_cnt = 0u;
    g_prof_usb_us_max = 0u;
    g_usb_tx_t0 = 0u;
    g_usb_tx_timing = 0u;

    /* List active antennas for linear scan batch */
    uint8_t act_ants[4];
    uint32_t n_act = 0u;
    for (uint8_t a = 0u; a < 4u; a++) {
        if (ant_mask & (1u << a)) act_ants[n_act++] = a;
    }
    if (n_act == 0u) return;

    /* Ping-pong 128 KiB SHARERAM TX slots below 0x73340000 DSP boot */
    const uint32_t max_burst = (fmt == FALCON_DSP_FMT_INT16) ? 8128u : 16320u;
    const uint32_t min_emit  = 896u;
    const uint32_t batch_blks  = 16u;
    falcon_s1_sq_t sq;
    falcon_s1_sq_init(&sq, max_burst, min_emit);

    (void)s2_dwc3_bulk_rx_arm(&g_usb, 1024u);

    while (!g_stream_stop && g_usb.configured) {
        poll_midstream_cmd();
        if (g_stream_stop) break;

        if (!sq.in_burst && g_pending_gain_valid) {
            uint32_t ga0 = g_pending_gain_a0;
            uint32_t ga1 = g_pending_gain_a1;
            uint32_t ga2 = g_pending_gain_a2;
            g_pending_gain_valid = 0u;
            (void)l1c_rpc(S2_AMT_LITE_SET_GAIN, ga0, ga1, ga2, 0);
            int32_t gdb = (int32_t)ga1;
            int32_t d = (35 - gdb + 1) / 2;
            if (d < 0) d = 0;
            if (d > 43) d = 43;
            g_stream_gain_idx = (uint8_t)d;
            g_gain_dirty = 1u;
        }

        if (gain_blanking && (uint32_t)(cm7_cycles() - gain_blank_t0) >= (40u * 416000u)) {
            gain_blanking = 0;
        }

        if (g_gain_dirty) {
            g_gain_dirty = 0u;
            falcon_s1_sq_reseed(&sq);
            b_blk_cnt = 0u;
            s2a_burst_done = 0;
            s2a_bypass_burst = 0;
            s2a_just_decoded = 0;
            s2a_consec_stf_fail = 0u;
            have_last_ok = 0;
            win_pwr_sum = 0u;
            win_pwr_cnt = 0u;
            win_burst_pwr_max = 0u;
            win_b_cnt = 0u;
            gain_blank_t0 = cm7_cycles();
            gain_blanking = 1;
            for (unsigned a = 0u; a < 4u; a++) {
                b_pwr_sum[a] = 0u;
                b_clip_sum[a] = 0u;
                win_clip_max[a] = 0u;
                win_ant_pwr_sum[a] = 0u;
                win_b_ant_sum[a] = 0u;
            }
        }

        uint32_t now_cyc = cm7_cycles();
        if ((!sq.in_burst && (uint32_t)(now_cyc - last_tx_cyc) >= (25u * 416000u)) ||
            (!sq.in_burst && (uint32_t)(now_cyc - last_ka_cyc) >= (250u * 416000u))) {
            send_keepalive(ant_mask, bw_mhz, fmt, &sq, &tx_slot, &last_tx_cyc, &last_ka_cyc,
                           &win_pwr_sum, &win_pwr_cnt, win_clip_max, win_ant_pwr_sum,
                           &win_burst_pwr_max, &win_b_cnt, win_b_ant_sum);
            if (g_stream_stop || !g_usb.configured) break;
        }

        uint32_t wr_cnt = S2_REG32(S2_FALCON_DOOR2_WR_CNT);
        int32_t avail_s = (int32_t)(wr_cnt - rd_cnt);
        if (avail_s >= (int32_t)FALCON_S2A_OVR_THR) {
            g_d2_ovr++;
            rd_cnt = wr0_base + (((wr_cnt - wr0_base) - 2048u) & ~63u);
            last_rewind_rd = rd_cnt - 1u;
            if (s2a_en) falcon_s1_sq_require_quiet(&sq);
            else        falcon_s1_sq_reseed(&sq);
            b_blk_cnt = 0u;
            s2a_burst_done = 0;
            s2a_bypass_burst = 0;
            s2a_consec_stf_fail = 0u;
            s2a_just_decoded = 0;
            for (unsigned a = 0u; a < 4u; a++) {
                b_pwr_sum[a] = 0u;
                b_clip_sum[a] = 0u;
            }
            continue;
        }
        if (s2a_en && avail_s > 0 &&
            ((!sq.in_burst && (uint32_t)avail_s > catchup_thr) ||
             (uint32_t)avail_s > catchup_burst_thr)) {
            g_s2a_skip++;
            g_s2a_skip_catchup++;
            rd_cnt = wr0_base + (((wr_cnt - wr0_base) - catchup_keep) & ~63u);
            last_rewind_rd = rd_cnt - 1u;
            falcon_s1_sq_require_quiet(&sq);
            b_blk_cnt = 0u;
            s2a_burst_done = 0;
            s2a_bypass_burst = 0;
            s2a_just_decoded = 0;
            for (unsigned a = 0u; a < 4u; a++) {
                b_pwr_sum[a] = 0u;
                b_clip_sum[a] = 0u;
            }
            continue;
        }

        uint32_t scan_blks = (s2a_en && s2a_just_decoded && !sq.in_burst) ? 8u : batch_blks;
        uint32_t scan_in_dmem  = FDSP_DMEM_SCAN_A;
        uint32_t scan_out_dmem = FDSP_DMEM_SCAN_OUT;
        uint32_t scan_out_sram = S2A_SRAM_SCAN_OUT;
        uint8_t  scan_ants[4];
        uint32_t scan_n_act = n_act;
        for (uint32_t i = 0u; i < n_act; i++) scan_ants[i] = act_ants[i];

        if (s2a_en && bw_mhz == 20u && !sq.in_burst) {
            if (sq.armed) {
                scan_blks = 8u;
            } else if (avail_s >= (int32_t)(4096u + 64u)) {
                scan_blks     = 64u;
                scan_in_dmem  = FDSP_DMEM_S2A_RAW;
                scan_out_dmem = FDSP_DMEM_S2A_FFT;
                scan_out_sram = S2A_SRAM_SCAN_OUT_20M;
            } else if (avail_s >= (int32_t)(2048u + 64u)) {
                scan_blks     = 32u;
                scan_out_sram = S2A_SRAM_SCAN_OUT_20M;
            } else {
                continue;
            }
            if (!sq.armed && sq.warmup_blks == 0u && n_act > 2u && have_last_ok &&
                (uint32_t)(now_cyc - last_s2a_ok_cyc) < (250u * 416000u)) {
                uint8_t top2 = falcon_dsp_select_tx_ants((uint8_t)ant_mask,
                                                         last_ok_ant_pwr,
                                                         last_ok_clip, 0u, 0);
                uint32_t nt = 0u;
                uint8_t tmp_ants[4];
                for (uint8_t a = 0u; a < 4u; a++) {
                    if (top2 & (1u << a)) tmp_ants[nt++] = a;
                }
                if (nt == 2u) {
                    scan_ants[0] = tmp_ants[0];
                    scan_ants[1] = tmp_ants[1];
                    scan_n_act   = 2u;
                }
            }
        }
        const uint32_t scan_samps = scan_blks * FALCON_DSP_SQ_BLOCK;
        if (avail_s < (int32_t)(scan_samps + 64u)) {
            continue;
        }
        s2a_just_decoded = 0;
        cm7_dsb();

        /* Linear wrap-free synchronous DDMA_IN(a3=0) -> OP_SQUELCH_SCAN -> DDMA_OUT(scan_out_sram) */
        uint32_t idx0 = (rd_cnt - wr0_base) & (S2_FALCON_DOOR2_WORDS - 1u);
        uint32_t sn1 = S2_FALCON_DOOR2_WORDS - idx0;
        if (sn1 > scan_samps) sn1 = scan_samps;
        uint32_t sn2 = scan_samps - sn1;
        volatile struct s2_dsp_batch_cmd *bc =
            (volatile struct s2_dsp_batch_cmd *)(uintptr_t)(S2_DSP_MEM_GLOBAL + FDSP_DMEM_BATCH);
        uint32_t nb = 0u;
        for (uint32_t i = 0u; i < scan_n_act; i++) {
            uint32_t base_ext = S2_FALCON_DOOR2_BASE + (uint32_t)scan_ants[i] * S2_FALCON_DOOR2_STRIDE;
            bc[nb].op = FALCON_DSP_OP_DDMA_IN;
            bc[nb].a0 = base_ext + idx0 * 4u;
            bc[nb].a1 = scan_in_dmem;
            bc[nb].a2 = sn1 * 4u;
            bc[nb].a3 = 0u; /* synchronous linear DMA */
            nb++;
            if (sn2 > 0u) {
                bc[nb].op = FALCON_DSP_OP_DDMA_IN;
                bc[nb].a0 = base_ext;
                bc[nb].a1 = scan_in_dmem + sn1 * 4u;
                bc[nb].a2 = sn2 * 4u;
                bc[nb].a3 = 0u;
                nb++;
            }
            bc[nb].op = FALCON_DSP_OP_SQUELCH_SCAN;
            bc[nb].a0 = scan_in_dmem;
            bc[nb].a1 = scan_out_dmem + i * (scan_blks * 16u);
            bc[nb].a2 = scan_blks;
            bc[nb].a3 = FALCON_DSP_CLIP_THR_12B;
            nb++;
        }
        uint32_t scan_out_bytes = scan_n_act * scan_blks * 16u;
        bc[nb].op = FALCON_DSP_OP_DDMA_OUT;
        bc[nb].a0 = scan_out_dmem;
        bc[nb].a1 = scan_out_sram;
        bc[nb].a2 = scan_out_bytes;
        bc[nb].a3 = 0u;
        nb++;
        cm7_dsb();
        if (dsp_call_sync(FALCON_DSP_OP_EXEC_BATCH, FDSP_DMEM_BATCH, nb, 0u, 0u, 0, 0) != 0) {
            g_dsp_drop++;
            rd_cnt += scan_samps;
            continue;
        }
        cm7_dcache_invalidate_range(scan_out_sram, scan_out_bytes);

        /* Walk all scan_blks x 64-sample scan results from WB-WA D-cache (zero DMEM reads!) */
        int rewound = 0;
        for (uint32_t b = 0u; b < scan_blks && !g_stream_stop; b++) {
            uint32_t blk_pwr[4] = { 0u, 0u, 0u, 0u };
            uint32_t ac_en[4] = { 0u, 0u, 0u, 0u };
            uint8_t  clip_pct[4] = { 0u, 0u, 0u, 0u };
            uint32_t max_en = 0u, max_pwr = 0u, max_corr = 0u;
            uint32_t weak_thr = sq.noise_est * 2u + 6u;
            for (uint32_t i = 0u; i < scan_n_act; i++) {
                uint32_t a = scan_ants[i];
                const falcon_dsp_scan_blk_t *sb =
                    (const falcon_dsp_scan_blk_t *)(uintptr_t)(
                        scan_out_sram + i * (scan_blks * 16u) + b * 16u);
                uint32_t pwr = sb->mean_pwr;
                uint32_t en  = sb->ac_en;
                uint32_t cp  = sb->clip_pct;
                uint32_t cm  = sb->corr_mag;
                if (cp > 100u) cp = 100u;
                blk_pwr[a] = pwr;
                ac_en[a] = en;
                clip_pct[a] = (uint8_t)cp;
                if (en > max_en) max_en = en;
                if (pwr > max_pwr) max_pwr = pwr;
                if (en > weak_thr && cm > max_corr) max_corr = cm;
                if ((uint8_t)cp > win_clip_max[a]) win_clip_max[a] = (uint8_t)cp;
                if (win_pwr_cnt < 16384u) win_ant_pwr_sum[a] += (pwr >> 4);
            }
            if (win_pwr_cnt < 16384u) {
                win_pwr_sum += (max_pwr >> 4);
                win_pwr_cnt++;
            }

            int started = 0;
            uint32_t emit_n = 0u;
            uint32_t prev_armed = sq.armed;
            int emit = falcon_s1_sq_step(&sq, max_en, max_corr, &started, &emit_n);
            if (!sq.in_burst && sq.armed && !prev_armed) {
                for (unsigned a = 0u; a < 4u; a++) {
                    armed_pwr[a]  = blk_pwr[a] >> 4;
                    armed_clip[a] = clip_pct[a];
                }
            }
            if (started) {
                S2_REG32(S2_FALCON_BB_TIMER0_LATCH) |= 1u;
                cm7_dsb();
                burst_start_ts = S2_REG32(S2_FALCON_BB_TIMER0_VAL);
                if (!s2a_en && !gain_blanking && max_pwr > win_burst_pwr_max) {
                    win_burst_pwr_max = max_pwr;
                }
                if (prev_armed) {
                    for (unsigned a = 0u; a < 4u; a++) {
                        b_pwr_sum[a]  = armed_pwr[a] + (blk_pwr[a] >> 4);
                        b_clip_sum[a] = (uint32_t)armed_clip[a] + (uint32_t)clip_pct[a];
                    }
                    b_blk_cnt = 2u;
                } else {
                    for (unsigned a = 0u; a < 4u; a++) {
                        b_pwr_sum[a]  = blk_pwr[a] >> 4;
                        b_clip_sum[a] = (uint32_t)clip_pct[a];
                    }
                    b_blk_cnt = 1u;
                }
                if (s2a_en) {
                    /* Early-Start Stage 2A: skip payload OP_SQUELCH_SCAN entirely by decoding
                     * live from start_wr and advancing rd_cnt directly past consumed samples. */
                    uint32_t blk_rd = rd_cnt + (b + 1u) * FALCON_DSP_SQ_BLOCK;
                    uint32_t start_wr = blk_rd - sq.burst_samps;
                    uint32_t wr_now = S2_REG32(S2_FALCON_DOOR2_WR_CNT);
                    if ((uint32_t)(wr_now - start_wr) >= stale_lim) {
                        g_s2a_skip++;
                        g_s2a_skip_pre++;
                        rd_cnt = s2a_stale_advance_rd(wr0_base, wr_now, start_wr, bw_mhz);
                        last_rewind_rd = rd_cnt - 1u;
                        falcon_s1_sq_require_quiet(&sq);
                        b_blk_cnt = 0u;
                        s2a_burst_done = 0;
                        s2a_bypass_burst = 0;
                        for (unsigned a = 0u; a < 4u; a++) {
                            b_pwr_sum[a] = 0u;
                            b_clip_sum[a] = 0u;
                        }
                        rewound = 1;
                        break;
                    }

                    uint32_t cur_ant_pwr[4];
                    uint32_t cur_ac_en[4];
                    uint8_t  cur_clip[4];
                    uint32_t cur_max_pwr = 0u;
                    for (unsigned a = 0u; a < 4u; a++) {
                        uint32_t mp = b_blk_cnt ? ((b_pwr_sum[a] / b_blk_cnt) << 4) : blk_pwr[a];
                        uint8_t  cp_a = b_blk_cnt ? (uint8_t)(b_clip_sum[a] / b_blk_cnt) : clip_pct[a];
                        if (scan_n_act < n_act && mp == 0u && have_last_ok && (ant_mask & (1u << a))) {
                            mp = last_ok_ant_pwr[a];
                            cp_a = last_ok_clip[a];
                        }
                        cur_ant_pwr[a] = mp;
                        cur_ac_en[a]   = mp >> 4;
                        cur_clip[a]    = cp_a;
                        if (mp > cur_max_pwr) cur_max_pwr = mp;
                    }
                    uint8_t valid_mask = update_clip_mask((uint8_t)ant_mask, cur_clip, cur_ac_en);
                    uint32_t err_stf_before = g_s2a_err_stf;
                    uint32_t ok_before = g_s2a_ok;
                    uint32_t consumed = 0u;
                    uint32_t p_ant_pwr[4] = { 0u, 0u, 0u, 0u };
                    uint8_t  p_clip[4]    = { 0u, 0u, 0u, 0u };
                    uint32_t p_max_pwr    = 0u;
                    int s2a_rc = process_s2a_burst(valid_mask, bw_mhz, llr_fmt,
                                                   wr0_base, start_wr, 24576u,
                                                   burst_start_ts, cur_max_pwr, &tx_slot, &consumed,
                                                   1, p_ant_pwr, p_clip, &p_max_pwr);

                    /* Feed OP_DC_STATS(512) stats into keepalive / AGC / clip-mask only for
                     * decoded bursts outside gain-change blanking (never let noise sq_hits set
                     * FALCON_DSP_FLAG_KA_BURST_PWR or stale gain-switch spikes leak into keepalive). */
                    if (p_max_pwr > 0u && !gain_blanking) {
                        uint32_t p_ac_en[4];
                        for (unsigned a = 0u; a < 4u; a++) p_ac_en[a] = p_ant_pwr[a] >> 4;
                        if (s2a_rc == 1 && g_s2a_ok > ok_before) {
                            if (p_max_pwr > win_burst_pwr_max) win_burst_pwr_max = p_max_pwr;
                            for (unsigned a = 0u; a < 4u; a++) {
                                if (p_clip[a] > win_clip_max[a]) win_clip_max[a] = p_clip[a];
                                if (win_b_cnt < 4096u) win_b_ant_sum[a] += p_ac_en[a];
                                if (win_pwr_cnt < 16384u) win_ant_pwr_sum[a] += p_ac_en[a] * 8u;
                            }
                            if (win_b_cnt < 4096u) win_b_cnt++;
                            if (win_pwr_cnt < 16384u) {
                                win_pwr_sum += (p_max_pwr >> 4) * 8u;
                                win_pwr_cnt += 8u;
                            }
                        }
                        (void)update_clip_mask((uint8_t)ant_mask, p_clip, p_ac_en);
                    }

                    if (s2a_rc == 1 && g_s2a_ok > ok_before) {
                        s2a_consec_stf_fail = 0u;
                        s2a_just_decoded = 1;
                        last_tx_cyc = cm7_cycles();
                        if (p_max_pwr > 0u && !gain_blanking) {
                            last_s2a_ok_cyc = last_tx_cyc;
                            have_last_ok = 1;
                            for (unsigned a = 0u; a < 4u; a++) {
                                last_ok_ant_pwr[a] = p_ant_pwr[a];
                                last_ok_clip[a]    = p_clip[a];
                            }
                        }
                        if ((uint32_t)(last_tx_cyc - last_ka_cyc) >= (250u * 416000u)) {
                            send_keepalive(ant_mask, bw_mhz, fmt, &sq, &tx_slot, &last_tx_cyc, &last_ka_cyc,
                                           &win_pwr_sum, &win_pwr_cnt, win_clip_max, win_ant_pwr_sum,
                                           &win_burst_pwr_max, &win_b_cnt, win_b_ant_sum);
                        }
                        uint32_t adv = (consumed + 63u) & ~63u;
                        rd_cnt = start_wr + adv;
                        last_rewind_rd = rd_cnt - 1u;
                        uint32_t dec_en = (p_max_pwr > 0u) ? (p_max_pwr >> 4) : (cur_max_pwr >> 4);
                        falcon_s1_sq_after_decode(&sq, dec_en);
                        b_blk_cnt = 0u;
                        s2a_burst_done = 0;
                        s2a_bypass_burst = 0;
                        for (unsigned a = 0u; a < 4u; a++) {
                            b_pwr_sum[a] = 0u;
                            b_clip_sum[a] = 0u;
                        }
                        rewound = 1;
                        break;
                    } else if (s2a_rc == 1) {
                        /* Signal failure: gentle noise-floor lift after 4 consec STF failures
                         * so elevated noise/CW interference self-heals instead of flooding M7.
                         * Drain the burst without blind +192 rewind so tails never re-trigger. */
                        if (g_s2a_err_stf > err_stf_before) {
                            s2a_consec_stf_fail++;
                            if (s2a_consec_stf_fail >= 4u) {
                                uint32_t cap_en = (max_en > 512u) ? 512u : max_en;
                                falcon_s1_sq_note_stf_fail(&sq, cap_en);
                            }
                        }
                        s2a_burst_done = 1;
                    } else if (s2a_rc == 0) {
                        /* Unsupported mode: let squelch finish this burst and emit Stage 1 FBS1. */
                        s2a_bypass_burst = 1;
                        s2a_burst_done = 0;
                    } else if (s2a_rc == -2) {
                        uint32_t wr_chk = S2_REG32(S2_FALCON_DOOR2_WR_CNT);
                        rd_cnt = s2a_stale_advance_rd(wr0_base, wr_chk, start_wr, bw_mhz);
                        last_rewind_rd = rd_cnt - 1u;
                        falcon_s1_sq_require_quiet(&sq);
                        b_blk_cnt = 0u;
                        s2a_burst_done = 0;
                        s2a_bypass_burst = 0;
                        for (unsigned a = 0u; a < 4u; a++) {
                            b_pwr_sum[a] = 0u;
                            b_clip_sum[a] = 0u;
                        }
                        rewound = 1;
                        break;
                    } else {
                        g_dsp_drop++;
                        s2a_burst_done = 1;
                    }
                }
            } else if (sq.in_burst && sq.quiet_run == 0u) {
                if (max_pwr > win_burst_pwr_max) win_burst_pwr_max = max_pwr;
                for (unsigned a = 0u; a < 4u; a++) {
                    b_pwr_sum[a]  += (blk_pwr[a] >> 4);
                    b_clip_sum[a] += (uint32_t)clip_pct[a];
                }
                b_blk_cnt++;
            } else if (!sq.in_burst && !emit) {
                s2a_burst_done = 0;
                s2a_bypass_burst = 0;
                if (b_blk_cnt > 0u) {
                    b_blk_cnt = 0u;
                    for (unsigned a = 0u; a < 4u; a++) {
                        b_pwr_sum[a] = 0u;
                        b_clip_sum[a] = 0u;
                    }
                }
            }
            if (emit) {
                if (s2a_en && s2a_burst_done) {
                    if (emit_n >= max_burst) {
                        uint32_t cap_en = (max_en > 512u) ? 512u : max_en;
                        falcon_s1_sq_note_stf_fail(&sq, cap_en);
                    }
                    s2a_burst_done = 0;
                    s2a_bypass_burst = 0;
                    b_blk_cnt = 0u;
                    for (unsigned a = 0u; a < 4u; a++) {
                        b_pwr_sum[a] = 0u;
                        b_clip_sum[a] = 0u;
                    }
                    continue;
                }
                int skip_s2a_emit = (s2a_en && s2a_bypass_burst);
                s2a_burst_done = 0;
                s2a_bypass_burst = 0;
                uint32_t b_ant_pwr[4];
                uint32_t b_ac_en[4];
                uint8_t  b_clip[4];
                uint32_t b_max_pwr = 0u;
                for (unsigned a = 0u; a < 4u; a++) {
                    if (b_blk_cnt > 0u) {
                        uint32_t mp = (b_pwr_sum[a] / b_blk_cnt) << 4;
                        b_ant_pwr[a] = mp;
                        b_ac_en[a]   = mp >> 4;
                        b_clip[a]    = (uint8_t)(b_clip_sum[a] / b_blk_cnt);
                    } else {
                        b_ant_pwr[a] = blk_pwr[a];
                        b_ac_en[a]   = ac_en[a];
                        b_clip[a]    = clip_pct[a];
                    }
                    if (b_ant_pwr[a] > b_max_pwr) b_max_pwr = b_ant_pwr[a];
                    if (b_clip[a] > win_clip_max[a]) win_clip_max[a] = b_clip[a];
                    b_pwr_sum[a] = 0u;
                    b_clip_sum[a] = 0u;
                }
                b_blk_cnt = 0u;
                if (b_max_pwr > win_burst_pwr_max) win_burst_pwr_max = b_max_pwr;

                uint32_t blk_rd = rd_cnt + (b + 1u) * FALCON_DSP_SQ_BLOCK;
                uint32_t start_wr = blk_rd - emit_n;
                uint32_t wr_now = S2_REG32(S2_FALCON_DOOR2_WR_CNT);
                uint32_t d2_backlog = wr_now - rd_cnt;
                uint32_t burst_stale = s2a_en ? stale_lim : FALCON_DSP_D2_STALE_LIMIT;
                if ((uint32_t)(wr_now - start_wr) >= burst_stale) {
                    if (s2a_en) {
                        g_s2a_skip++;
                        g_s2a_skip_pre++;
                        if ((uint32_t)(wr_now - rd_cnt) > catchup_thr) {
                            rd_cnt = wr0_base + (((wr_now - wr0_base) - catchup_keep) & ~63u);
                            last_rewind_rd = rd_cnt - 1u;
                            falcon_s1_sq_require_quiet(&sq);
                            rewound = 1;
                            break;
                        }
                    } else {
                        g_dsp_drop++;
                    }
                    continue;
                }

                uint8_t valid_mask = update_clip_mask((uint8_t)ant_mask, b_clip, b_ac_en);
                if (s2a_en && !skip_s2a_emit) {
                    uint32_t consumed = 0u;
                    int s2a_rc = process_s2a_burst(valid_mask, bw_mhz, llr_fmt,
                                                   wr0_base, start_wr, emit_n,
                                                   burst_start_ts, b_max_pwr, &tx_slot, &consumed,
                                                   0, 0, 0, 0);
                    if (s2a_rc == 1) {
                        last_tx_cyc = cm7_cycles();
                        if ((uint32_t)(last_tx_cyc - last_ka_cyc) >= (250u * 416000u)) {
                            send_keepalive(ant_mask, bw_mhz, fmt, &sq, &tx_slot, &last_tx_cyc, &last_ka_cyc,
                                           &win_pwr_sum, &win_pwr_cnt, win_clip_max, win_ant_pwr_sum,
                                           &win_burst_pwr_max, &win_b_cnt, win_b_ant_sum);
                        }
                        if (consumed >= 560u && consumed + 560u < emit_n) {
                            uint32_t off_rw = (consumed >= 64u) ? ((consumed - 64u) & ~63u) : 0u;
                            uint32_t new_rd = start_wr + off_rw;
                            uint32_t wr_chk = S2_REG32(S2_FALCON_DOOR2_WR_CNT);
                            if ((int32_t)(new_rd - last_rewind_rd) > 0 &&
                                (uint32_t)(wr_chk - new_rd) < stale_lim) {
                                last_rewind_rd = new_rd;
                                rd_cnt = new_rd;
                                sq.in_burst = 0u;
                                sq.burst_samps = 0u;
                                sq.quiet_run = 0u;
                                sq.armed = 0u;
                                sq.pre_avail = 64u;
                                rewound = 1;
                                break;
                            }
                        }
                        continue;
                    }
                    if (s2a_rc == -2) {
                        continue;
                    }
                    if (s2a_rc < 0) {
                        g_dsp_drop++;
                        continue;
                    }
                    /* s2a_rc == 0: unsupported mode/MCS/LDPC -> fall through to Stage 1 FBS1 fallback */
                }
                uint8_t tx_mask = falcon_dsp_select_tx_ants(valid_mask, b_ant_pwr, b_clip, d2_backlog, 0);
                if (tx_mask == 0u) tx_mask = valid_mask;
                uint32_t tx_axi = tx_slot ? S2_FALCON_USB_TX_BUF1 : S2_FALCON_USB_TX_BUF0;
                falcon_dsp_burst_hdr_t hdr;
                hdr.magic    = FALCON_DSP_PKT_MAGIC;
                hdr.seq      = g_burst_seq++;
                hdr.ant_mask = tx_mask;
                hdr.bw_mhz   = (uint8_t)bw_mhz;
                hdr.n_samps  = (uint16_t)emit_n;
                hdr.fmt      = (uint8_t)fbs1_fmt;
                hdr.gain_idx = g_stream_gain_idx;
                hdr.ts_ticks = burst_start_ts;
                hdr.rxdfe_pwr = b_max_pwr;
                hdr.flags    = (g_stream_rate == FALCON_RATE_15M36 ? FALCON_DSP_FLAG_RATE_15M36 : 0u) |
                               (fbs1_fmt == FALCON_DSP_FMT_INT16 ? FALCON_DSP_FLAG_DIAG_RAW16 : 0u) |
                               ((g_dsp_alive && s2_dsp_rpc_mbox()->magic == FALCON_DSP_MAGIC_READY)
                                    ? FALCON_DSP_FLAG_DSP_ALIVE : 0u) |
                               ((g_d2_ovr & 0xffffu) << FALCON_DSP_FLAG_D2_OVR_SHIFT);
                for (unsigned a = 0u; a < 4u; a++) {
                    hdr.shift[a] = 0u;
                    hdr.clip_pct[a] = b_clip[a];
                }

                uint32_t w0 = (start_wr - wr0_base) & (S2_FALCON_DOOR2_WORDS - 1u);
                uint32_t pay_off = 0u;
                uint32_t burst_max_pwr = b_max_pwr;
                int burst_ok = 1;

                for (unsigned a = 0u; a < 4u; a++) {
                    if (!(tx_mask & (1u << a))) continue;
                    poll_midstream_cmd();
                    if (g_stream_stop) { burst_ok = 0; break; }
                    if (ddma_in_ring(a, w0, emit_n, FDSP_DMEM_BURST_IN) != 0) {
                        burst_ok = 0; g_dsp_drop++; break;
                    }
                    if ((uint32_t)(S2_REG32(S2_FALCON_DOOR2_WR_CNT) - start_wr) >= S2_FALCON_DOOR2_WORDS) {
                        burst_ok = 0; g_dsp_drop++; break;
                    }
                    uint32_t sh = 0u;
                    if (dsp_call_sync(FALCON_DSP_OP_DC_STATS, FDSP_DMEM_BURST_IN,
                                      FDSP_DMEM_BURST_STATS, emit_n, FALCON_DSP_CLIP_THR_12B, &sh, 0) != 0) {
                        burst_ok = 0; g_dsp_drop++; break;
                    }
                    volatile const falcon_dsp_blk_stats_t *bs =
                        (volatile const falcon_dsp_blk_stats_t *)(uintptr_t)(S2_DSP_MEM_GLOBAL + FDSP_DMEM_BURST_STATS);
                    hdr.shift[a] = (uint8_t)(sh & 0x0fu);
                    hdr.clip_pct[a] = (uint8_t)((bs->clip_cnt * 100u) / emit_n);
                    uint32_t n_div = emit_n >> 6;
                    uint32_t ant_pwr = n_div ? ((bs->ac_energy / n_div) << 4) : 0u;
                    if (ant_pwr > burst_max_pwr) burst_max_pwr = ant_pwr;

                    if (fbs1_fmt == FALCON_DSP_FMT_INT8) {
                        uint32_t nbytes = 0u;
                        if (dsp_call_sync(FALCON_DSP_OP_PACK_I8, FDSP_DMEM_BURST_IN,
                                          FDSP_DMEM_BURST_OUT, emit_n, sh, &nbytes, 0) != 0 ||
                            ddma_out_chunked(FDSP_DMEM_BURST_OUT,
                                             tx_axi + FALCON_DSP_HDR_SIZE + pay_off,
                                             emit_n * 2u) != 0) {
                            burst_ok = 0; g_dsp_drop++; break;
                        }
                        pay_off += emit_n * 2u;
                    } else {
                        if (ddma_out_chunked(FDSP_DMEM_BURST_IN,
                                             tx_axi + FALCON_DSP_HDR_SIZE + pay_off,
                                             emit_n * 4u) != 0) {
                            burst_ok = 0; g_dsp_drop++; break;
                        }
                        pay_off += emit_n * 4u;
                    }
                }

                if (burst_ok && !g_stream_stop && usb_wait_tx_idle() == 0) {
                    hdr.gain_idx = g_stream_gain_idx;
                    hdr.rxdfe_pwr = burst_max_pwr;
                    hdr.flags = (hdr.flags & ~FALCON_DSP_FLAG_DSP_ALIVE) |
                                ((g_dsp_alive && s2_dsp_rpc_mbox()->magic == FALCON_DSP_MAGIC_READY)
                                     ? FALCON_DSP_FLAG_DSP_ALIVE : 0u);
                    volatile uint8_t *hdst = (volatile uint8_t *)(uintptr_t)tx_axi;
                    const uint8_t *hsrc = (const uint8_t *)&hdr;
                    for (uint32_t i = 0u; i < FALCON_DSP_HDR_SIZE; i++) hdst[i] = hsrc[i];
                    cm7_dsb();
                    if (usb_kick_tx_async(tx_axi, FALCON_DSP_HDR_SIZE + pay_off) != 0) g_dsp_drop++;
                    tx_slot ^= 1u;
                    last_tx_cyc = cm7_cycles();
                    if ((uint32_t)(last_tx_cyc - last_ka_cyc) >= (250u * 416000u)) {
                        send_keepalive(ant_mask, bw_mhz, fmt, &sq, &tx_slot, &last_tx_cyc, &last_ka_cyc,
                                       &win_pwr_sum, &win_pwr_cnt, win_clip_max, win_ant_pwr_sum,
                                       &win_burst_pwr_max, &win_b_cnt, win_b_ant_sum);
                    }
                }
            }
        }
        if (!rewound) rd_cnt += scan_samps;
    }
    (void)usb_wait_tx_idle();
}

static void handle_usb_cmd(const struct s2_usb_cmd *c)
{
    struct s2_usb_rsp rsp;
    rsp.magic     = S2_USB_PROTO_MAGIC;
    rsp.op        = c->op;
    rsp.status    = 0u;
    rsp.v0        = 0u;
    rsp.v1        = 0u;
    rsp.v2        = 0u;
    rsp.v3        = 0u;
    rsp.extra_len = 0u;

    if (c->magic != S2_USB_PROTO_MAGIC) {
        rsp.status = 0xe0000001u;
        send_rsp(&rsp);
        return;
    }

    switch (c->op) {
    case S2_USB_OP_PING: {
        volatile struct s2_amt_lite_mailbox *lm =
            (volatile struct s2_amt_lite_mailbox *)(uintptr_t)FALCON_L1C_MBOX_GLOBAL;
        rsp.v0 = S2_REG32(CM7_SCB_CPUID);
        rsp.v1 = g_usb.gsnpsid;
        rsp.v2 = (g_usb.speed << 16) | ((lm->magic == S2_AMT_LITE_MAGIC) ? 1u : 0u);
        rsp.v3 = (lm->magic == S2_AMT_LITE_MAGIC) ? lm->heartbeat : 0u;
        send_rsp(&rsp);
        break;
    }
    case S2_USB_OP_READ32:
        if (!read32_rx_valid(c->a0)) {
            rsp.status = 0xe0000005u;
        } else {
            rsp.v0 = S2_REG32(c->a0);
        }
        send_rsp(&rsp);
        break;
    case S2_USB_OP_MEM_WRITE: {
        uint32_t dst_addr = c->a0, len = c->a1;
        if (!mem_range_rx_valid(dst_addr, len, 1)) {
            rsp.status = 0xe0000005u;
            send_rsp(&rsp);
            break;
        }
        rsp.v0 = dst_addr;
        rsp.v1 = len;
        send_rsp(&rsp);
        if (usb_recv_sync(S2_SDK_SCRATCH_SRAM, len) == 0) {
            volatile const uint32_t *src = (volatile const uint32_t *)(uintptr_t)S2_SDK_SCRATCH_SRAM;
            volatile uint32_t *dst       = (volatile uint32_t *)(uintptr_t)dst_addr;
            for (uint32_t i = 0u; i < (len >> 2); i++) dst[i] = src[i];
            if (addr_is_cached_shareram(dst_addr, len)) {
                cm7_dcache_clean_range(dst_addr, len);
            }
            cm7_dsb();
            rsp.status = 0u;
            rsp.v0 = len;
            rsp.v1 = dst_addr;
        } else {
            rsp.status = 0xe0000120u;
        }
        send_rsp(&rsp);
        break;
    }
    case S2_USB_OP_MEM_READ: {
        uint32_t src_addr = c->a0, len = c->a1;
        if (!mem_range_rx_valid(src_addr, len, 0)) {
            rsp.status = 0xe0000005u;
            send_rsp(&rsp);
            break;
        }
        if (addr_is_cached_shareram(src_addr, len)) {
            cm7_dcache_invalidate_range(src_addr, len);
        }
        volatile const uint32_t *src = (volatile const uint32_t *)(uintptr_t)src_addr;
        volatile uint32_t *dst       = (volatile uint32_t *)(uintptr_t)S2_SDK_SCRATCH_SRAM;
        for (uint32_t i = 0u; i < (len >> 2); i++) dst[i] = src[i];
        cm7_dsb();
        rsp.v0 = src_addr;
        rsp.v1 = len;
        rsp.extra_len = len;
        send_rsp(&rsp);
        (void)usb_send_sync(S2_SDK_SCRATCH_SRAM, len);
        break;
    }
    case S2_USB_OP_AMT_LITE: {
        uint32_t lstate = 0u;
        rsp.status = l1c_rpc(c->a0, c->a1, c->a2, c->a3, &lstate);
        rsp.v0 = lstate;
        volatile struct s2_amt_lite_mailbox *lm =
            (volatile struct s2_amt_lite_mailbox *)(uintptr_t)FALCON_L1C_MBOX_GLOBAL;
        rsp.v1 = lm->door2_en;
        rsp.v2 = lm->door2_wr0;
        rsp.v3 = lm->dma_cursor;
        send_rsp(&rsp);
        break;
    }
    case S2_USB_OP_SET_GAIN: {
        uint32_t lstate = 0u;
        rsp.status = l1c_rpc(S2_AMT_LITE_SET_GAIN, c->a0, c->a1, c->a2, &lstate);
        rsp.v0 = lstate;
        send_rsp(&rsp);
        break;
    }
    case S2_USB_OP_DSP_BOOT: {
        uint32_t boot_cyc = 0u;
        int rc = s2_dsp_rpc_boot((const uint8_t *)0, 0u, (const uint8_t *)0, 0u, &boot_cyc);
        g_dsp_alive = (rc == 0 && s2_dsp_rpc_mbox()->magic == FALCON_DSP_MAGIC_READY) ? 1u : 0u;
        rsp.status = (rc == 0) ? 0u : 0xe0000100u;
        rsp.v0 = s2_dsp_rpc_mbox()->magic;
        rsp.v1 = boot_cyc;
        send_rsp(&rsp);
        break;
    }
    case S2_USB_OP_DSP_CALL: {
        uint32_t a4 = 0u, dstat = 0u;
        uint32_t t0 = cm7_cycles();
        int rc = dsp_call_sync(c->a0, c->a1, c->a2, c->a3, 0u, &a4, &dstat);
        rsp.status = (rc == 0) ? 0u : (0xe0000110u | (uint32_t)(-rc));
        rsp.v0 = cm7_cycles() - t0;
        rsp.v1 = dstat;
        rsp.v2 = s2_dsp_rpc_mbox()->magic;
        rsp.v3 = a4;
        send_rsp(&rsp);
        break;
    }
    case S2_USB_OP_DSP_HALT:
        g_stream_stop = 1u;
        s2_dsp_halt();
        rsp.v0 = S2_REG32(S2_DSP_STALL_REG);
        send_rsp(&rsp);
        break;
    case S2_USB_OP_FALCON_SET_RATE: {
        uint32_t lstate = 0u;
        rsp.status = l1c_rpc(FALCON_AMT_LITE_SET_RATE, c->a0, 0u, 0u, &lstate);
        if (rsp.status == S2_AMT_LITE_OK) g_stream_rate = c->a0;
        rsp.v0 = g_stream_rate;
        send_rsp(&rsp);
        break;
    }
    case S2_USB_OP_FALCON_STOP:
        g_stream_stop = 1u;
        rsp.status = 0u;
        send_rsp(&rsp);
        break;
    case S2_USB_OP_FALCON_STREAM:
        send_rsp(&rsp);
        run_falcon_stream(c->a0, c->a1, c->a2, c->a3);
        break;
    case S2_USB_OP_FALCON_S2A_SMOKE: {
        uint8_t sm_mask = (uint8_t)(c->a0 ? (c->a0 & 0x0fu) : 0x0fu);
        uint32_t sm_bw = (c->a1 == 20u) ? 20u : 10u;
        uint32_t sm_len = c->a2;
        if (sm_len < 320u || sm_len > FALCON_S2A_SMOKE_WORDS) sm_len = FALCON_S2A_SMOKE_WORDS;
        uint32_t sm_fmt = (c->a3 == FALCON_DSP_LLR_FMT_INT8)
            ? FALCON_DSP_LLR_FMT_INT8 : FALCON_DSP_LLR_FMT_PACK4;
        uint32_t tx_slot = 0u, consumed = 0u, m7_us = 0u, dsp_us = 0u;
        falcon_s2a_smoke_prof_t prof;
        g_s2a_ok = 0u;
        g_s2a_sig_f = 0u;
        g_s2a_err_stf = 0u;
        g_s2a_err_lsig = 0u;
        g_s2a_err_htsig = 0u;
        g_s2a_skip = 0u;
        g_s2a_skip_catchup = 0u;
        g_s2a_skip_pre = 0u;
        g_s2a_skip_mid = 0u;
        g_s2a_skip_wait = 0u;
        g_dsp_alive = (s2_dsp_rpc_mbox()->magic == FALCON_DSP_MAGIC_READY) ? 1u : 0u;
        int rc = process_s2a_burst_ex(sm_mask, sm_bw, sm_fmt, 0u, 0u, sm_len,
                                      0u, 5000u, &tx_slot, &consumed,
                                      FALCON_S2A_SMOKE_BASE, FALCON_S2A_SMOKE_STRIDE,
                                      FALCON_S2A_SMOKE_WORDS, 1, 0, 0, 0, 0, &m7_us, &dsp_us, &prof);
        volatile uint32_t *pdst = (volatile uint32_t *)(uintptr_t)FALCON_S2A_SMOKE_PROF_ADDR;
        const uint32_t *psrc = (const uint32_t *)&prof;
        for (uint32_t i = 0u; i < (sizeof(prof) >> 2); i++) pdst[i] = psrc[i];
        pdst[4] = S2_REG32(CM7_SCB_CCR);
        cm7_dsb();
        rsp.status = (rc == 1 && g_s2a_ok == 1u) ? 0u : 0xe0000130u;
        rsp.v0 = (m7_us & 0xffffu) | ((dsp_us & 0xffffu) << 16);
        rsp.v1 = (g_s2a_ok & 0xffffu) | ((g_s2a_sig_f & 0xffffu) << 16);
        rsp.v2 = (g_s2a_err_stf & 0xffu) | ((g_s2a_err_lsig & 0xffu) << 8) |
                 ((g_s2a_err_htsig & 0xffu) << 16);
        rsp.v3 = S2_FALCON_USB_TX_BUF0;
        send_rsp(&rsp);
        break;
    }
    default:
        rsp.status = 0xe0000002u;
        send_rsp(&rsp);
        break;
    }
}

int main(void)
{
    g_l1c_seq = 0u;
    g_stream_stop = 0u;
    g_stream_rate = FALCON_RATE_10M0;
    g_burst_seq = 0u;
    g_clip_mask = 0u;

    falcon_mpu_init();
    cm7_fpu_enable();
    cm7_dwt_init();

    s2_uart_puts("\n=== Falcon FPV ap_falcon (RX-only USB 3.0 1209:5332 + DSP Stage 1) ===\n");
    (void)s2_dwc3_init(&g_usb, S2_DWC3_DMA_POOL_BASE);

    for (;;) {
        (void)s2_dwc3_poll(&g_usb);
        if (g_usb.configured) {
            if (!g_usb.ep1_out_busy && !g_usb.ep1_out_done) {
                (void)s2_dwc3_bulk_rx_arm(&g_usb, 1024u);
            }
            if (g_usb.ep1_out_done) {
                g_usb.ep1_out_done = 0u;
                if (g_usb.ep1_out_len >= sizeof(struct s2_usb_cmd)) {
                    struct s2_usb_cmd cmd;
                    const volatile uint8_t *src = g_usb.dma->bulk_rx_buf;
                    uint8_t *dst = (uint8_t *)&cmd;
                    for (uint32_t i = 0u; i < sizeof(cmd); i++) dst[i] = src[i];
                    handle_usb_cmd(&cmd);
                }
                (void)s2_dwc3_bulk_rx_arm(&g_usb, 1024u);
            }
        }
    }
}
