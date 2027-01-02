# Changelog

All notable changes to Falcon for Tinkerglass are documented in this file. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/). Version numbers are recorded here,
in release tags and in `mod.json`; product branding uses the project name only.

## [Unreleased]

Entries below the first item describe earlier iterations during this unreleased cycle; preset
values, setting counts and binary sizes cited there may be superseded by the top entry.

### Changed

- **Analog-style antenna-strength HUD when `osd_diag=0`:** `osd_diag=1` keeps the Falcon
  diagnostic bar; `osd_diag=0` now draws a Tinkerglass `analog`-style strip at the top of the
  overlay card with all four live Sparrow2 antenna bars (gain/noise compensated across AGC
  steps), channel/frequency, 10/20 MHz, SNR, FCS link quality and active/MRC antenna
  indicators; waiting/no-signal shows `NO SIG`. The 53x20 MSP DisplayPort OSD stays below it.
  Ported from Tinkerglass `mods/analog` (AGPL-3.0-or-later; renderer from AnalG3N by yi5);
  zero DSP/firmware changes.

- **Docs truth sync for custom DSP receiver + QC-LDPC status:** README, AGENTS.md,
  CONTRIBUTING.md, DAY1_GOGGLES3_BRINGUP.md, EXTENDING.md and `mod.json` now describe the
  live-verified configuration: custom RX-only CEVA-XC DSP receiver (4-antenna coherent MRC +
  soft-LLR `FBL2` + native zero-resample `10/20 MS/s`) + ARM64 NEON IEEE 802.11n QC-LDPC on
  `10 MHz MCS2 LDPC`
  (`g3_sdr_1080`: `1920x1080@60`, `4,800 kbps`, `RS(48,58)`, `txp=35`) at `99.995%` FCS,
  0 display errors, 0 `au_gap` steady state, `~2.5 ms` p95, clean stock O4 restore. Preset
  tables list all seven `g3_sdr*` profiles (`bw_mhz=10`, `ldpc=1`, `stbc=0`, 1 slice,
  `minQp=20`, `maxQp=42`, `noiseLevel=0`, `schema_ver=5`); settings tables list all 11 keys;
  packed `falcon_rx` size is quoted approximately (`~330 KiB`); roadmap lists the current
  next steps (VTX H.265 tuning, outdoor flight/range testing, live Mario AIO PA `txp`
  calibration for `10 MHz MCS3/MCS4` `1080p@100`, future `20 MHz` out-of-ring/sliced DSP
  research).

- **Public launch docs, roadmap, CONTRIBUTING and site (Super Early Beta):**
  - Added the same Super Early Beta banner, goal/vision, compatibility split and two-tier
    roadmap as `falcon-fpv`; rewrote `CONTRIBUTING.md` around where help is needed most
    (stock-OpenIPC migration testers, ARM64 NEON/DSP optimizers, OpenIPC/OpenHD/Ruby/Artosyn
    developers, Falcon Studio C++/ImGui/Linux/macOS devs, safety/docs reviewers) and the I12 /
    zero-brick safety rules.
  - Commands use `pnpm tg ...` from the Tinkerglass checkout (the checkout has no `./tg`
    script; `pnpm tg` runs `bin/tg.js`). Packed `falcon_rx` is 327,352 bytes (`~320 KiB`),
    AArch64 PIE, `0 TEXTREL`, NEEDED `libdl.so`, `libm.so`, `libc.so`; the latest receiver
    additions are per-burst 4-antenna non-clipping selection diversity + MRC backup,
    unconditional raw-ADC two-look clip-guarded AGC, the 12-slot elevated-priority AU worker,
    the VIDEO0 `-1001` fix and the **Reset Optimal** menu action (`--reset-defaults`).

- **Live G3 SDR 60/90 fps regression lock (schema v4 TX profile sync):**
  - README preset table synced to the restored TX profiles: `g3_sdr`/`g3_sdr_lr`
    `minQp=20`/`maxQp=42`, `noiseLevel=0`; `g3_sdr_1080` `4500 kbps`, GOP 0.75 s,
    `roiQp=-4`/`qpDelta=-4`, `minQp=20`/`maxQp=42`, `noiseLevel=0`, RS(48,58).
  - Added `[LIVE-REG]` continuous 60 fps `g3_sdr_1080` (80 KB multi-wave IDRs) and 90 fps
    `g3_sdr` (45 KB multi-wave IDRs) end-to-end host tests with mixed full/short P-frames
    (dynamic effective `k`), the real TX interleaver, RTL8812AU 15 ms TXDMA lifetime model
    and wire-airtime pacer: unpaced reproduces `idr=0/aus=0/wait_idr~N/blocks_dropped>0`;
    paced proves `dropped=0`, 100% IDR recovery, 0 false resets, 59.8 fps @ 3.9% loss
    (60 fps stream) and 10/10 IDR @ 90 fps.

- **Publish-ready hardening & Tinkerglass `analog v0.7.0` compatibility:**
  - `mod.json`: widened `requires.analog` to `">=0.3.0 <1.0.0"`, bumped `core.display` to
    `"^1.1.0"`, aligned `channel` to Sparrow2 Band-4 (`94..165`), added `sdr_agc` (0..1,
    default 1) and clamped `sdr_gain_db` to `-20..31`; 9 settings total.
  - `falcon_video_hw.c` (`BUG-1` / `BUG-13`): kept `ret_thread` joinable on Android so
    `falcon_hw_try_recover()` waits cleanly before reopening `/dev/vdec0`; added callback drain
    and `reopen_cancelled` guard.
  - `falcon_core.c` (`EN-2` / `BUG-2` / `BUG-15`): raised `FALCON_CORE_REORDER_SLOTS` `7 -> 16`;
    guarded `falcon_core_finish()` with `feed_depth` and `rq_count > 0`; fixed signed delta check
    so forward 32-bit `block_id` wrap (`0xFFFFFFFF -> 0`) never triggers a false reboot reset.
  - Safety & robustness (`G3-1`, `BUG-3/4/5/7/14`): removed `/data/local/tmp/radio_hook.bin`
    fallback on Android production builds; clarified `iq_cap_radio.c` comment (stage load order
    preserved); wired `sp2_usb_feeder_thread()` `stop_sig` to `s->stop_sig`; clamped manual
    `sdr_gain_db` to `-20..31`; made `overflow_drops` atomic and preserved after `stop()`;
    closed `pf[1].fd` on error path in `falcon_key.c`.

- **Final flight-ready pass (`FALCON_FEC_MAX_K=56`, raw-ADC two-look AGC, unified watchdog,
  AU worker now 12-slot):**
  - Synced `third_party/falcon-link` (`FALCON_FEC_MAX_K=56`, `FALCON_FEC_MAX_N=64`,
    `RS(48,58)`/`RS(48,53)` support).
  - **Sub-second level-driven AGC (`src/sparrow2_ctrl.h`):** `100 ms` eval (`50 ms` fast
    attack & sub-0 dB fade), deadband `rms 18..46, peak < 94`, clip backoff `-3/-4 dB` with
    `1.5 s` hold cleared immediately if `peak < 60` for `>= 200 ms`, fast climb `+4 dB / 150 ms`
    below `0 dB` (and `+2 dB / 200 ms` `0..+31 dB`) on `>= 250 ms` silence OR weak bursts
    (`rms < 12, peak < 58`), and `+2 dB / 250 ms` after 2 moderate-weak windows.
  - **Unified non-looping watchdog (`src/falcon_watchdog.h`):** Decouples UI idle banner
    (`> 2000 ms`) from destructive resets; gates stall resets behind a shared `>= 5000 ms`
    cooldown requiring `>= 64` advancing `subblocks_valid` (never raw `records`).
  - **AU-submit worker thread (`src/falcon_au_worker.h`, now 12-slot elevated-priority):** Moves blocking
    `falcon_video_out_submit()` off the main RX loop onto a dedicated thread with reusable
    buffers, atomic `falcon_video_out` stats, oldest-queued drop + single IDR relock on
    overflow, and clean drain/join before `falcon_video_out_close()`.
  - **`sparrow2_sdr` pipeline:** `SP2_BURST_SLOTS=48` burst queue, `SP2_RETRY_GUARD_DEPTH=14`,
    48-slot transport reorder ring, `FALCON_CORE_REORDER_SLOTS=16`; burst-gated gapless AGC
    (later refined to unconditional raw-ADC two-look clip-guarded AGC `-20..+31 dB`),
    clip-avoiding auto-antenna promotion (now per-burst 4-antenna non-clipping selection
    diversity + MRC backup), `fcs_bad` CRC16 salvage, forward
    32-bit `block_id` wrap-safe VTX-reboot auto-reconnect, and a persistent 2 s stalled-AU
    watchdog when `records`/`fcs_ok` advance.

- **Quad-ready hardening (`sparrow2_sdr` + `falcon_core`):**
  - **Burst-gated gapless AGC (`-20..+31 dB`):** Samples only burst-active IQ inside
    `sp2_on_burst_common()` (never idle inter-burst noise gaps); deadband `rms 16..46, peak < 94`
    holds rock-steady (0 writes). Clip backoff steps `-3` / `-4 dB` (never `-15 dB`) with a
    5 s post-clip climb hold-off; weak climb requires 3 consecutive windows at `>= 400 ms`;
    no-signal climb waits `>= 1.0 s` silent. Window resets only on actual AGC eval ticks.
  - **Clip-avoiding auto-antenna promotion:** If primary clips (`peak >= 104`) while another
    antenna is clean (`peak < 95`, `rms >= 12`), promotes the clean antenna after 2 windows
    with anti-flap cooldown even when `sdr_agc=0`.
  - **`SP2_BURST_SLOTS` `32 -> 48`** (retry guard kept at 14) to eliminate stray OS-jitter
    `ring_drop`.
  - **VTX-reboot / LiPo-swap auto-reconnect:** Added `falcon_core_reset_video()`, triggered
    automatically on backward `block_id` jumps or RS parity `(n-k)` changes without requiring
    a timestamp reset, plus the persistent 2 s stalled-AU watchdog.

- **Receiver CPU/quality:** coarse idle squelch fast path (16 probes/block, raw-tail preroll
  rebuild, no idle history copies), direct worker decode from owned burst_q slots (removes
  the second full-burst copy), CPU-load guard now gates both H_dd and MRC/secondary retries
  at 37.5% queue depth with `hdd_skip` in live stats, anti-clipping antenna/pair scoring
  (`peak >= 110` penalty) and HUD `CLIP` badge, burst-wide linear pilot CPE fit for 16-QAM
  (QPSK keeps the 5-symbol MA), and precomputed R=1/2 Viterbi branch-metric tables for
  ARM64 NEON + host. Hook lookup resolves `<mods>/analog/assets/radio_hook.bin` relative to
  `/proc/self/exe` before the vendor path and reports real `ENOENT` + `analog mod missing`
  instead of `Permission denied`; the unmodified AP-only hook is never bundled and never
  transmits.

### Added

- **10 MHz HT-MF MCS3 (16-QAM 1/2) and MCS4 (16-QAM 3/4) decoding** in `src/ofdm/`:
  IEEE 802.11n 52-tone 16-QAM deinterleaver (`N_cbps=208, N_bpsc=4, N_col=13, s=2`),
  32-bit widening ARM64 NEON `|H[k]|^2`-weighted soft-LLR demapper with per-tone inner/outer
  bound and 1/sqrt(10) scaling, retry-only 16-QAM `H_dd` hard slicing `{-3,-1,+1,+3}`, and
  retry-only 2-antenna coherent MRC for 16-QAM; automatic HT-SIG MCS 1..4 dispatch. Synthetic
  generator (`scripts/ofdm_forensics.py --mcs 3|4 --amp-scale`) + ASan/UBSan proofs
  (80/80 clean and 60/60 low-amplitude MCS3/MCS4, MRC gain, 3T speed, 208-bit deinterleaver
  test).
- Native 16-QAM presets: `g3_sdr_1080p100` (10 MHz MCS3, 6000 kbps CBR, 1 slice, GOP 0.5 s,
  `qpDelta=-6`, `txp=10`), `g3_sdr_1080p100_hq` (10 MHz MCS4, 8400 kbps CBR, 2 slices,
  `qpDelta=-6`, `txp=8`) and `g3_sdr_1080p90` (MCS3 fallback, 6200 kbps CBR, 2 slices,
  `qpDelta=-7`, `txp=10`).
- On-goggles live diagnostics HUD (`osd_diag`, default `1` in `mod.json`): compact second line
  `VTX/DEC FPS | RES | MCS | kbps | p95_ms | drop | fcs% | mrc | VTX_C` via a structured
  `falcon_rx_transport_diag_t` API; startup archives the previous log as
  `falcon.last.log` so exit summaries survive reboots/reconnects.
- `falcon_core` artifact guard: a single damaged picture resumes at the next clean picture;
  four consecutive damaged pictures or a block gap `>= 8` trigger a clean IDR re-lock
  (`video_damage_idr_relocks`); golden replay expectations updated (280 AUs, 12 IDR,
  2,914,640 bytes).
- SDK 1.5.0 overlay HUD (`falcon_hud.c`): `tg_popup.h` card with TLM2 status bar, 53x20 MSP
  DisplayPort overlay toggled by `osd_enabled`, and `Waiting for Falcon signal...` idle card;
  GUI lease at `alpha=255 keys=158` keeps the card visible above VIDEO0.
- `usb_bulk` transport over Tinkerglass `tg_stream.h` link stream `"falcon"`
  (`run/falcon/stream.sock`), sharing the `tcp_bridge` frame format and re-arming after
  session end.
- Live settings reload from `TG_CONFIG_FILE` (channel, bandwidth, `sdr_agc`, `sdr_gain_db`,
  `sdr_ant`, preset, OSD, `osd_diag`, receiver source) with active-config logging; automatic
  loop/pacing for `$TG_RUN_DIR/demo.flc`.
- `scripts/make_demo_flc.py` Day-1 demo extractor and `docs/DAY1_GOGGLES3_BRINGUP.md`.
- Host fuzz tests (corrupt `.flc`, `tcp_bridge`, `usb_bulk`, malformed H.265/MSP, hostile
  headers, demo loop), `tests/host_sdk/`, and `.github/workflows/ci.yml` with `mod.json`
  Schema 3 validation.
- `scripts/sync_falcon_libs.sh --check` drift check; hardened `falcon-link` synced from
  `falcon-fpv` (RS null/API guards, fixed-k payload validation, `.flc` trailing-header check).

### Fixed

- **Real-RF 16-QAM (`MCS3`/`MCS4`) decode and live stability fixes** proven on captured
  `live_mcs3.iq` / `live_mcs4.iq` and `live_mcs3_falcon.log`:
  - Added kurtosis-gated memoryless AM-AM/AM-PM PA post-distortion (`compute_burst_kurtosis` +
    `apply_pa_postdistort` using the Q15 sin/cos LUT) in `src/ofdm/ofdm_rx.c` for PA-saturated
    16-QAM bursts (linear OFDM untouched).
  - Rewrote 16-QAM `compute_hdd_from_derotated` in `src/ofdm/ofdm_fft_eq.c` to 2-iteration
    52-tone DD-CPE + exact LS `H_dd` normalization (`sum(sr^2+si^2)`), fixed `mrc_hdd_refine`
    normalization, added per-burst 16-QAM amplitude calibration + 5-tap de-ramped phase
    smoothing, and switched 16-QAM soft-LLR demapping (NEON + C11 fallback) from linear scale
    5.0 to exact max-log scale 3.0 (`bnd=6.0`).
  - Unrolled ARM64 NEON `ofdm_viterbi_decode_r12_ex` in `src/ofdm/ofdm_viterbi.c` to 6 info
    bits/iteration (zero new `tbl`/`uminv` stalls).
  - `SP2_BURST_SLOTS` `24 -> 32 -> 48`, `SP2_REORDER_SLOTS` `16 -> 48`, CPU-load guard
    (`ofdm_rx_set_retry_budget`) skipping expensive MRC/secondary retries at `>= 50%` burst
    queue depth (`mrc_skip=` in the 5 s stats line), and recovery thresholds tuned to
    `FALCON_CORE_LARGE_GAP_BLOCKS=8` / `consec_damaged_pics>=4`.
  - Added stress/regression tests: PA-compressed + `±15%` LTF/data gain offset MCS3/MCS4, 78%
    duty-cycle squelch burst separation, CPU-guarded `mrc_skip`, 1,250 bursts/s 3T reorder
    bounds, and 1080p100 2-slice 1%/3%/5% loss recovery.

### Changed

- Documentation refresh: expanded README status and safety sections, synced tuned preset targets
  (`g3_sdr_1080p100` 6000 kbps / 1 slice / `txp=10`, `g3_sdr_1080p100_hq` 8400 kbps / 2 slices /
  `txp=8`, `g3_sdr_1080p90` 6200 kbps / 2 slices / `txp=10`), added WSL2
  `usbipd --auto-attach` / `pnpm tg adb` / `adb.exe` diagnostic note, added `AGENTS.md`,
  `CONTRIBUTING.md`, `SECURITY.md`, `THIRD_PARTY_NOTICES.md` and GitHub issue/PR templates.
- RAM-only device instructions use `pnpm tg dev push falcon analog --preview` from a Tinkerglass
  checkout (mod names, never a directory path; the checkout has no `./tg` script).
- `scripts/sync_falcon_libs.sh` and `tests/run_host_tests.sh` now take an explicit path (or
  `FALCON_SRC` / `FALCON_GOLDEN`) instead of embedding a local checkout path; `FALCON_PIN.txt`
  records the upstream repo name without a machine-specific path.
- Packed `falcon_rx` measured at 327,352 bytes (`~320 KiB`), ELF64 AArch64 PIE, `0 TEXTREL`,
  `NEEDED` subset of `{libc.so, libdl.so, libm.so, liblog.so}`.

## [0.1.0] - 2026-12-17

### Added

- Initial alpha scaffold: Schema 3 tinkerglass mod `falcon` for DJI Goggles 3 (`zv902`,
  firmware `>=1.0.1600 <2.0.0`, `AGPL-3.0-or-later`), requiring `core.display ^1.0.0`.
- Transport-independent receiver core: SBI sub-block walk, RS FEC recovery, Annex-B H.265
  access-unit assembly, 36-byte `TLM2` telemetry decode and 53x20 MSP DisplayPort OSD canvas.
- Transport adapters: working `flc_replay` (FLC2 captures) and `tcp_bridge` (big-endian
  length-prefixed SBI frames, default `127.0.0.1:47800`); `devourer_usb` and `sparrow2_sdr`
  stubs returning `ENOTSUP`.
- VC8000D HEVC decode and VIDEO0 plane scan-out path, mock video sink for `-DTG_HOST`/`-N`,
  `core.display` GUI-hide lease, and Back-key watcher.
- Frozen `third_party/falcon-link` synced from Falcon FPV with `FALCON_PIN.txt`, sync script
  and host test suite (`-DTG_HOST`).
- Five mod settings (`channel`, `bw_mhz`, `preset`, `osd_enabled`, `rx_source`) and generated
  `gen/tg_falcon_contract.h` from `contract.json`.
