# Extending Falcon for Tinkerglass

This guide documents the pluggable seams in `tinkerglass-mod-falcon` so contributors can add
alternative 802.11n RX protocols, optimize the ARM64 NEON OFDM decoder, or evaluate future
goggles platforms without breaking the **OpenIPC Mario AIO + DJI Goggles 3** baseline or the I12
safety guards.

## 1. Receiver Pipeline and Pluggable Seams

```text
falcon_rx_transport_t  (src/falcon_rx_transport.h)
  sparrow2_sdr | usb_bulk | tcp_bridge | flc_replay | devourer_usb (stub)
        |
        +--> [sparrow2_sdr] Custom CEVA-XC DSP receiver (4-antenna MRC + FBL2 soft-LLR, 10/20 MS/s)
        |         -> ARM64 NEON 802.11n QC-LDPC (+ BCC/11a fallback)
        |         |
        |         v  on_mpdu (ofdm_mpdu_cb)
        v
falcon_core            (src/falcon_core.h + third_party/falcon-link v2)
  SBI walk -> RS FEC -> H.265 AU assembly + VPS/SPS/PPS cache + TLM2 + MSP OSD
        |
        v
falcon_au_worker.h     (12-slot elevated-priority submit queue)
        |
        +--> falcon_video_out  (src/falcon_video_out.h -> VC8000D/VIDEO0 or mock sink)
        +--> falcon_hud        (src/falcon_hud.h -> tg_popup overlay card)
```

### Transport Seam (`src/falcon_rx_transport.h`)

Every input source implements `falcon_rx_transport_ops_t` and registers in
`src/falcon_rx_transport.c`:

```c
typedef struct falcon_rx_transport_ops {
    const char *name;
    int  (*open)(falcon_rx_transport_t *t, falcon_rx_transport_opts_t *opts);
    int  (*read)(falcon_rx_transport_t *t, uint8_t *buf, size_t cap, size_t *len,
                 uint32_t *ts_ms, int timeout_ms);
    void (*close)(falcon_rx_transport_t *t);
    int  (*format_stats)(falcon_rx_transport_t *t, char *out, size_t cap);
    void (*get_diag)(falcon_rx_transport_t *t, falcon_rx_transport_diag_t *out);
} falcon_rx_transport_ops_t;
```

- `read()` returns `1` with a raw packet (`<= FALCON_RX_MAX_PACKET`, 65536 B), `0` on idle
  timeout, or `-1` on EOF/error.
- Optional `get_diag()` fills `falcon_rx_transport_diag_t` (`p95_ms`, `fcs_ok_pct`, `cpu_pct`,
  `mrc_retries`, `mrc_recovered`, `hdd_skipped`, `ring_drop`, `reorder_drop`, `gain_db`,
  `agc_en`, `clip`) for the on-goggles `osd_diag` HUD line.
- Keep `sparrow2_sdr` as the default `rx_source` so Mario AIO + Goggles 3 users need zero extra
  configuration.

## 2. Adding Alternative 802.11n RX Protocols (WFB-NG, OpenHD, RubyFPV)

**Do not fork `third_party/falcon-link/`.** It is synced unmodified from `falcon-fpv` via
`scripts/sync_falcon_libs.sh` and pinned in `third_party/falcon-link/FALCON_PIN.txt`.

To add a sibling 802.11n protocol parser alongside `falcon-link` v2:

1. Reuse the existing `src/ofdm/` demodulator unchanged. Its output callback in
   `src/ofdm/ofdm_types.h` yields decoded MPDUs with metadata:
   ```c
   typedef void (*ofdm_mpdu_cb)(const uint8_t *psdu, size_t len,
                                const ofdm_pkt_meta_t *meta, void *user);
   ```
   Set `ofdm_cfg_t.mac_filter = 0` (or add a protocol-selected MAC/header filter) so non-Falcon
   802.11n frames are not dropped before reaching the parser.
2. Put the new protocol decoder (for example WFB-NG FEC/RTP, OpenHD, or RubyFPV framing) in its
   own module that consumes MPDUs and emits complete Annex-B H.265 access units (`on_au`).
3. Feed those access units straight into the existing `falcon_au_worker.h` /
   `falcon_video_out_submit()` sink (`src/falcon_video_out.h`), preserving lazy SPS-driven
   resolution parsing (`<= 1920x1080`) and clean VIDEO0 ownership.
4. Expose the protocol as an explicit option rather than changing the default `sparrow2_sdr` /
   `g3_sdr_1080` Mario AIO path.

Note: Artosyn `AR8030` links are **not** 802.11n Wi-Fi (they use a proprietary TDD/LDPC
baseband), so they cannot plug into `src/ofdm/` directly.

## 3. ARM64 NEON OFDM & CPU Optimization Workflow

The Goggles 3 CPU target is **4x ARM Cortex-A55 @ 1.20 GHz**, compiled with
`-O3 -march=armv8.2-a+dotprod+fp16`. Rule 1 (`g3_sdr_1080`, 10 MHz MCS2 LDPC) is live-verified
at 99.995% FCS, 0 display errors, 0 `au_gap` steady state and ~2.5 ms p95; focus now is VTX
H.265 encoder tuning (`qpDelta`/`gopSize`/`roiQp`, remaining 1 s CBR keyframe pulsing),
outdoor flight/range testing, live Mario AIO PA `txp` calibration for `10 MHz MCS3/MCS4`
`1080p@100` (fused OP35 16-QAM implemented/CevaSim-verified) and future `20 MHz`
out-of-ring/sliced DSP research.

Use the offline benchmark and regression suite before opening an optimization PR:

```sh
# 1. Host unit, fuzz, synthetic MCS1-MCS4/11a, MRC and real-capture checks
FALCON_SRC="/path/to/falcon-fpv" tests/run_host_tests.sh /path/to/golden_g3_sdr.flc
tests/run_ofdm_and_cap_tests.sh

# 2. Cross-compile ARM64 benchmark & verify NEON codegen + 0 TEXTREL
scripts/build_arm64_tools.sh
```

- `ofdm_stage_stats_t` (`src/ofdm/ofdm_types.h`) reports per-stage nanoseconds: `ns_squelch`,
  `ns_resample`, `ns_fft_eq`, `ns_viterbi`, and `ns_mac`.
- `falcon_ofdm_bench` accepts real `.iq` captures (for example `build/mario_g3sdr_g0.iq` and
  `build/mario_5600_g0.iq`) with `--phy auto`, `--ant best|auto`, `--ant-pair A,B`,
  `--threads N`, and `--add-noise-snr DB`.
- Maintain **zero FCS regression** on all synthetic and real captures, keep clean-capture CPU
  overhead under threshold, and verify `scripts/build_arm64_tools.sh` emits real `sdot`
  (`>= 48`) and `sqrdmlah`/`sqrdmlsh` (`>= 144`) instructions with `0 TEXTREL`.

## 4. Future Goggles Platforms & Experimental Modules (Mandatory Safety Gates)

Future goggles targets (such as DJI Goggles N3 once upstream Tinkerglass stabilizes) and
experimental link features (bidirectional `alink` / on-demand IDR — prefer **ELRS Backpack**
to preserve RX-only safety; custom Sparrow2 CP/DSP offload only if RAM-only safety holds) must
pass every invariant below:

1. **RX-only I12 radio path:** keep the I12 loader and all ten `01.00.1600` firmware-word
   guards. The mod boots its own strictly RX-only RAM images (`l1c_falcon.bin`, `ap_falcon.bin`,
   `assets/dsp_falcon_s1.bin` custom CEVA-XC DSP receiver) and falls back to the unmodified AP-only
   `radio_hook.bin`, resolved at runtime from the installed `analog` mod (`>=0.3.0 <1.0.0`).
   Never bundle `radio_hook.bin` and never perform TX writes.
2. **All 10 `01.00.1600` firmware-word guards** in `tools/falcon_iq_cap/iq_cap_safety.*` and
   `iq_cap_radio.c`, `FILES_FLYING` startup refusal, guardian child restoring `radio_stock(1)`
   + `gfsk_back()` on parent death, and thermal watchdog restoring stock O4 at SoC `>= 82 C`.
3. **Zero `dji_glasses` hooks** and no writes/remounts to `/system` or `/vendor`.
4. **`core.display` GUI lease always releases** on normal exit, Back button, and crash.
5. **ELF and manifest limits:** ELF64 AArch64 PIE, `0 TEXTREL`, `NEEDED` subset of
   `{libc.so, libdl.so, libm.so, liblog.so}`, `< 3 MiB` binary size, and `mod.json` Schema 3
   compact size `<= 12 KiB`. Validate with `pnpm tg dev pack --dir="..."` from a Tinkerglass
   checkout before any RAM-only device preview.
