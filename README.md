# Falcon for Tinkerglass

> [!WARNING]
> **NOT FLYABLE — SUPER EARLY BETA — READ FIRST**
>
> - **Falcon FPV is currently NOT FLYABLE.** Do not fly a quad you care about on this build yet.
> - **Honest current state:** Live-verified on DJI Goggles 3 (`zv902`, firmware `01.00.1600`):
>   custom RX-only CEVA-XC DSP receiver (4-antenna coherent MRC + soft-LLR `FBL2` + native
>   zero-resample `10/20 MS/s`) + ARM64 NEON IEEE 802.11n QC-LDPC on **10 MHz MCS2 LDPC** (`g3_sdr_1080`:
>   `1920x1080@60`, `4,800 kbps`, `RS(48,58)`, `txp=35`) with `99.995%` FCS pass, `0` display
>   errors, `0` `au_gap` in steady state, `~2.5 ms` p95 decode latency, clean stock DJI O4 restore.
>   Bench/walk-around work is on OpenIPC Mario AIO (`SSC338Q` + `RTL8812AU`) with Goggles 3 and/or
>   Falcon Studio (Windows); nothing else is validated.
> - **Next steps:** (1) VTX H.265 encoder tuning (`qpDelta`/`gopSize`/`roiQp` to eliminate the
>   remaining 1-second CBR keyframe pulsing), (2) outdoor flight and range testing, (3) live
>   Mario AIO PA `txp` calibration for `10 MHz MCS3/MCS4` `1080p@100` (fused `OP 35` 16-QAM is
>   implemented and CevaSim-verified, pending hardware PA sweep), and (4) future `20 MHz`
>   out-of-ring / sliced DSP research.
> - **Untested stock migration:** first-time flashing from a **stock OpenIPC** image to Falcon
>   is **not yet end-to-end verified** on a fresh board (existing OTA tests are
>   Falcon-to-Falcon). Do not flash a quad you rely on without a recovery plan.
> - **Contributors welcome:** opened early so the community can help expand hardware support,
>   optimize performance and refine it together — see [CONTRIBUTING.md](CONTRIBUTING.md) and
>   [docs/EXTENDING.md](docs/EXTENDING.md).

Native DJI Goggles 3 receiver mod for Falcon FPV, built for Tinkerglass on firmware
`01.00.1600`.

Standalone Schema 3 mod (`id: falcon`, `version: 0.1.0`, `AGPL-3.0-or-later`) for `zv902`
goggles on firmware `>=1.0.1600 <2.0.0`, SDK `^1.5.0`, requiring `core.display ^1.1.0` and
`analog >=0.3.0 <1.0.0`. It receives `falcon-link` v2 SBI packets (live Sparrow2 SDR,
Tinkerglass USB link stream, TCP bridge, or `.flc` replay), recovers RS blocks, assembles
Annex-B H.265 access units, submits them to the goggles' `VIDEO0` plane through the VC8000D
hardware decoder, decodes `TLM2` telemetry and stream-2 MSP DisplayPort OSD, and draws a
`tg_popup` overlay card (TLM2 status bar, 53x20 MSP OSD, waiting/alert card). It hooks nothing
in `dji_glasses`: the Sparrow2 path boots strictly RX-only RAM images (custom CEVA-XC DSP
receiver, DSP IQ front-end and bare-metal `l1c`/`ap`) with automatic fallback to the unmodified
`analog` `radio_hook.bin` (never bundled), plus a **Reset Optimal** menu action.

## Goal

Build a **simple, non-tinkery open digital FPV video system** with **native DJI Goggles 3
compatibility using NO external module or adapter** (running on the goggles' own onboard
hardware) and **wide VTX hardware compatibility** across the open FPV ecosystem.

## Live Demo (VTX → DJI Goggles 3)

<p align="center">
  <a href="docs/media/falcon_goggles3_demo.mp4">
    <img src="docs/media/falcon_goggles3_demo.webp" alt="Falcon FPV 1080p@60 live on DJI Goggles 3 from an OpenIPC Mario AIO VTX" width="520">
  </a>
</p>

Through-the-lens capture on DJI Goggles 3 (`01.00.1600`, RAM-only) receiving live `1080p@60`
(`g3_sdr_1080`, 10 MHz MCS2 LDPC, ch 149) from an OpenIPC Mario AIO VTX with no external receiver
module. Click the preview to open the full 30 fps MP4
([docs/media/falcon_goggles3_demo.mp4](docs/media/falcon_goggles3_demo.mp4)).

## Compatibility and Roadmap

**Working today:** OpenIPC Mario AIO (`falcon-air` + Waybeam, 10 MHz 802.11n OFDM) → DJI
Goggles 3 (`tinkerglass-mod-falcon`) and Falcon Studio (Windows). Nothing else is tested
hardware today.

### Next Steps (current priorities)

1. **VTX H.265 encoder tuning:** tune `qpDelta`/`gopSize`/`roiQp` to eliminate the remaining
   1-second CBR keyframe pulsing.
2. **Outdoor flight and range testing:** validate link stability outside the bench and measure
   range/wall penetration.
3. **Live PA `txp` calibration for `10 MHz MCS3/MCS4` `1080p@100`:** fused `OP 35` 16-QAM is
   already implemented and CevaSim-verified; Mario AIO PA `txp` calibration is pending.
4. **Future `20 MHz` research:** out-of-ring / sliced DSP work for higher-bitrate `20 MHz`
   operation, only if RAM-only safety holds.

### Other Longer-Term R&D (some ideas may be discarded if unsafe or impractical)

- **Stock-OpenIPC → Falcon one-click migration + verified microSD recovery** on fresh boards.
- **Bidirectional link** (`alink` adaptive bitrate + on-demand IDR): the preferred I12 RX-only
  path is **ELRS Backpack**; an experimental DSP uplink only if proven safe.
- **Broader Wi-Fi VTX and protocol support:** more OpenIPC boards (`SSC338Q`, `SSC30KQ`,
  `GK7205V300`, `RTL8812EU`/`BU`) and receiver-side adapters for **OpenHD / WFB-NG / RubyFPV**.
- **Artosyn (`AR8030`) VTX support:** separate TDD/LDPC radio/DSP path or external VRX; not
  native 802.11n.

## Status

| Component | State | Notes |
|---|---|---|
| `sparrow2_sdr` transport (default) | Live onboard Sparrow2 SDR | Custom RX-only CEVA-XC DSP receiver (4-antenna coherent MRC + soft-LLR `FBL2` + native zero-resample 10/20 MS/s) plus ARM64 NEON IEEE 802.11n QC-LDPC and legacy BCC/11a fallback. Live-verified on Goggles 3: 10 MHz MCS2 LDPC (`g3_sdr_1080`, `1920x1080@60`, 4,800 kbps, RS(48,58), `txp=35`) at 99.995% FCS pass, 0 display errors, 0 `au_gap` in steady state, ~2.5 ms p95 decode latency, clean stock O4 restore. IQ8X4 4-antenna capture, 48-slot burst queue (`SP2_RETRY_GUARD_DEPTH=14`), 48-slot transport reorder ring, `FALCON_CORE_REORDER_SLOTS=16`, 12-slot AU worker, unified non-looping watchdog, two-look clip-guarded AGC (`-20..+31 dB`), eager per-picture AU flush, 32-bit `block_id` wrap, I12 safety guards/guardian + thermal watchdog. |
| `usb_bulk` transport | Working | Tinkerglass SDK 1.5.0 link stream (`$TG_RUN_ROOT/falcon/stream.sock`) fed by core.link over USB `links-v1` (`0x2CA3:0x0020`, ff/54/01), zero adb. |
| `tcp_bridge` transport | Working | Length-prefixed SBI frames over TCP (`127.0.0.1:47800`; `-p`, `-A`, `-1`). Falcon Studio forwards with `--g3-bridge host:port`. |
| `flc_replay` transport | Working | Replays FLC2 `.flc` captures record by record (`-f FILE`, `-L` loop, `-r` pacing); `$TG_RUN_DIR/demo.flc` loops by default. |
| `devourer_usb` | Stub | Fails cleanly with `ENOTSUP` (external RTL8812AU over OTG is future work). |
| ARM64 `VIDEO0` H.265 submitter | Working on Goggles 3 (RAM-only) | VC8000D HEVC decode and VIDEO0 scan-out; `1280x720` centred 1:1, `1920x1080` native fullscreen at `+0+0`. |
| `TLM2`, MSP OSD, overlay HUD | Working | 36-byte big-endian `TLM2`, 53x20 MSP DisplayPort canvas, `tg_popup` card with dirty-skip updates. `osd_diag=1` draws the Falcon diagnostic line (VTX/DEC FPS, RES, MCS, kbps, p95, drop, FCS %, MRC, VTX temp); `osd_diag=0` draws the Tinkerglass `analog`-style 4-antenna strength strip (live Sparrow2 antenna bars, channel/frequency, 10/20 MHz, SNR, FCS link, MRC/AUTO) with the MSP OSD below it. |
| `core.display` GUI lease | Working on Goggles 3 (RAM-only) | `flock` on `$TG_RUN_ROOT/display/gui_hide` at `alpha=255 keys=158`, waits for `display/gui_hidden`; stock UI returns on exit/Back/crash. |
| Menu | Working | `Falcon` (`falcon_rx -b`) and **Reset Optimal** action (`falcon_rx --reset-defaults`). |

## Presets and Target Sizes

The receiver reads the exact `(width, height)` from the H.265 SPS (`<= 1920x1080` panel
maximum). The `preset` setting is a hint for the TX profile shown in the UI/logs.
`g3_sdr_1080` is the recommended default and live-verified `1080p@60` profile.
All seven `g3_sdr*` presets use `bw_mhz=10`, `ldpc=1`, `stbc=0`, 1 slice, `minQp=20`,
`maxQp=42`, `noiseLevel=0`, and `schema_ver=5`.

| Preset | Goggles 3 expected stream | TX profile | Status |
|---|---|---|---|
| `g3_sdr_lr` | `1280x720@60` | 10 MHz MCS1 LDPC, 3200 kbps CBR, GOP 0.5 s, `roiQp=-5`, `qpDelta=-6`, RS(30,36), `txp=40` | Long range |
| `g3_sdr` | `1280x720@100` (`1728x816@100` IMX415) | 10 MHz MCS2 LDPC, 5200 kbps CBR, GOP 0.5 s, `roiQp=-5`, `qpDelta=-5`, RS(30,35), `txp=35` | Working |
| `g3_sdr_race` | `1280x720@100` | 10 MHz MCS2 LDPC, 5200 kbps CBR, GOP 0.5 s, `roiQp=-5`, `qpDelta=-5`, RS(30,35), `txp=35` | Working |
| `g3_sdr_1080` | `1920x1080@60` native 1:1 fullscreen (`+0+0`, 60-on-100 Hz OLED) | 10 MHz MCS2 LDPC, 4800 kbps CBR, GOP 0.75 s, `roiQp=-4`, `qpDelta=-4`, RS(48,58), `txp=35` | **Recommended default; live-verified** |
| `g3_sdr_1080p90` | `1920x1080@90` | 10 MHz MCS3 LDPC, 6200 kbps CBR, GOP 0.5 s, `roiQp=-5`, `qpDelta=-6`, RS(40,46), `txp=18` | PA-sweep pending |
| `g3_sdr_1080p100` | `1920x1080@100` | 10 MHz MCS3 LDPC, 6400 kbps CBR, GOP 0.5 s, `roiQp=-5`, `qpDelta=-6`, RS(40,46), `txp=18` | PA-sweep pending |
| `g3_sdr_1080p100_hq` | `1920x1080@100` | 10 MHz MCS4 LDPC, 7500 kbps CBR, GOP 0.5 s, `roiQp=-5`, `qpDelta=-6`, RS(40,46), `txp=15` | PA-sweep pending |
| `racing` | `1280x720@120` (`1728x816@120` IMX415) | 20 MHz MCS2 LDPC, 8192 kbps | Legacy 20 MHz |
| `balanced` | `1920x1080@90` | 20 MHz MCS2 LDPC, 10240 kbps | Legacy 20 MHz |
| `detail` | `2560x1440@60` (`2816x1584@60`) | Rejected safely on the 1080p panel | Legacy 20 MHz |
| `long_range` | `1280x720@60` (`1728x816@60`) | 10 MHz MCS1 LDPC, 2200 kbps, RS(8,12) | Legacy |

## Settings (`mod.json`)

Schema 3, SDK `^1.5.0`, `core.display ^1.1.0`, `analog >=0.3.0 <1.0.0`, zero preload hooks,
11 settings; menu entries `Falcon` (`falcon_rx -b`, priority 180) and **Reset Optimal**
(`falcon_rx --reset-defaults`, priority 185).

| Key | Type | Default | Notes |
|---|---|---|---|
| `channel` | int 94..165 | `149` | Sparrow2 Band-4 5 GHz channel (`5470..5825 MHz`). |
| `bw_mhz` | enum `10` / `20` | `10` | Sparrow2 SDR baseband width. |
| `sdr_agc` | int 0..1 | `1` | Unconditional raw-ADC two-look clip-guarded AGC (`-20..+31 dB`, fast gain off). |
| `sdr_gain_db` | int -20..31 | `-5` | Initial / manual gain (dB), clamped to `-20..+31 dB`. |
| `sdr_ant` | int -1..3 | `-1` | `-1` = per-burst 4-ant non-clipping diversity; `0..3` = manual primary antenna. |
| `sdr_engine` | enum | `auto` | `auto` (custom CEVA-XC DSP receiver -> DSP IQ front-end -> legacy `radio_hook.bin`), `dsp_s2a`, `dsp`, `legacy`. |
| `ant_sides` | enum | `foldout` | Goggles 3 6-antenna side switch: `foldout` (external) or `forehead` (headband). |
| `preset` | enum (11 presets) | `g3_sdr_1080` | Target TX preset hint; see the preset table above. |
| `osd_enabled` | bool | `true` | Parse stream-2 MSP DisplayPort payloads into the 53x20 canvas. |
| `osd_diag` | int 0..1 | `1` | `1` = compact Falcon diagnostics line on the HUD card (`VTX_FPS/DEC_FPS \| RES \| MCS \| kbps \| p95_ms \| drop \| fcs% \| mrc \| VTX_C`). `0` = Tinkerglass `analog`-style 4-antenna strength HUD (channel/frequency, 10/20 MHz, SNR, FCS link, active/MRC) fed live from Sparrow2 `ant_pwr`/`nf_pwr`/`gain_db`. |
| `rx_source` | enum | `sparrow2_sdr` | `sparrow2_sdr`, `usb_bulk`, `tcp_bridge`, `flc_replay`, `rtl8812au`. |

`falcon_rx` CLI: `-t NAME` transport, `-f FILE` capture/source, `-p PORT` TCP port, `-A` bind
all interfaces, `-L` loop, `-r` realtime pacing, `-s WxH` override decoder size, `-N` null
video sink, `-1` exit on first client disconnect, `-b` Back-key watcher, `-l FILE` log path,
`--reset-defaults` (write optimal G3 SDR defaults to `TG_CONFIG_FILE` and exit), `--help`.
Settings are re-read from `TG_CONFIG_FILE` while running and applied live. On startup the
previous session log is archived as `falcon.last.log`. `falcon_rx` never touches USB
gadget/ADB (`usb_bulk` only listens on its own `stream.sock`; `sparrow2_sdr` uses only the
Sparrow2 SDR device).

## I12 Safety Guarantees (Sparrow2 SDR)

- `tools/falcon_iq_cap/iq_cap_radio.c` and `iq_cap_safety.*` keep the verified I12 loader, all
  10 `01.00.1600` firmware-word guards and zero TX writes. The mod boots its own strictly RX-only
  RAM images (`l1c_falcon.bin`, `ap_falcon.bin`, `assets/dsp_falcon_s1.bin` custom CEVA-XC DSP
  receiver) with automatic fallback to the unmodified AP-only `radio_hook.bin`; the hook resolves from the
  `analog` mod (`<mods>/analog/assets/radio_hook.bin`) and is never bundled in this repository
  or package.
- Refuses to start while `FILES_FLYING` exists or the analog `service.lock` is held.
- Dedicated guardian child ignores termination signals while the parent lives and
  unconditionally runs `radio_stock(1)` plus `gfsk_back()` on parent death or crash.
- Watchdog restores stock O4 on `FILES_FLYING` or SoC temperature `>= 82 C` (two consecutive
  samples), with warnings from `75 C`; telemetry reports temperature in `TLM2`.
- USB URB buffers are freed only after closing the fd; zero writes to `/system` or `/vendor`.

## Zero-Brick Policy and Binary Limits

- `core.display` GUI lease is always released; overlay lock dropped with the process.
- Host tests and `pnpm tg dev pack` are offline operations. Never persist-install before the
  RAM-only run and lease-release path are verified.
- Packed `falcon_rx` is approximately `~330 KiB`, ELF64 AArch64 PIE, `NEEDED` `libdl.so`,
  `libm.so`, `libc.so`, zero `TEXTREL`, well under 3 MiB, with real `sdot` and
  `sqrdmlah`/`sqrdmlsh` instructions from `-march=armv8.2-a+dotprod+fp16`. Approximate size is
  intentionally quoted; re-measure after changes instead of hard-coding exact bytes.

## Host Testing

No hardware is required (`-DTG_HOST`, `-Wall -Wextra -Werror`, ASan/UBSan):

```sh
scripts/sync_falcon_libs.sh --check "/path/to/falcon-fpv"
tests/run_host_tests.sh /path/to/golden_g3_sdr.flc   # or FALCON_GOLDEN=...
tests/run_ofdm_and_cap_tests.sh
scripts/build_arm64_tools.sh
```

- `run_host_tests.sh` builds `build/falcon_host_tests` and `build/falcon_rx_host` and covers
  TLM2/RS, MSP OSD, AU assembly, H.265 SPS, 1/2/4-slice IDR AUs, damaged-picture drop/recovery,
  fuzzing, GUI lease/key guard, HUD rendering, `falcon.last.log` archiving, VIDEO0 ownership,
  DSP IQ front-end squelch/AGC, custom CEVA-XC DSP receiver FBL2/LLR and 10 MHz 802.11n LDPC/RS
  paths, and the Sparrow2 3T ordered pipeline (including 1,250 bursts/s reorder/drop bounds).
- Expected golden (`golden_g3_sdr.flc`): 4484 records, 2397 video blocks, 1379 slices,
  280 H.265 AUs (12 IDR, 2,914,640 bytes), 48 TLM2 blocks, 0 fatal; `wait_idr=56`, `relocks=4`,
  `ref_gap=11`.
- `run_ofdm_and_cap_tests.sh` adds 100% `fcs_ok` checks on synthetic captures (MCS1–MCS4,
  legacy 11a), AWGN/multipath MRC sensitivity, 3T host speedup proofs and real-capture retry
  proofs on `build/mario_5600_g0.iq` and `build/mario_g3sdr_g0.iq`.
- `scripts/build_arm64_tools.sh` cross-compiles `falcon_ofdm_bench` and `falcon_iq_cap` with
  Android NDK 27 and verifies PIE, `NEEDED`, zero `TEXTREL`, `sdot` and `sqrdmlah`/`sqrdmlsh`.

## Building and Packaging (ARM64)

From a Tinkerglass checkout with Node >= 24, pnpm and Android NDK (r25+). The checkout has no
`./tg` script: `pnpm tg` runs its `bin/tg.js` (`package.json` `"tg"` script).

```sh
pnpm install
pnpm tg dev pack --dir="/path/to/tinkerglass-mod-falcon"
```

Output: `out/tinkerglass-mod.zip` with `files/mods/falcon/bin/falcon_rx`. `pnpm tg dev pack`
also regenerates `gen/tg_falcon_contract.h` from `contract.json`; commit that header with
contract changes.

## Live Goggles 3 and Falcon Studio Setup

1. Start the Mario AIO on LiPo with the updated VTX firmware; select `g3_sdr_1080` in Falcon
   Studio (`1080p60`, the recommended default).
2. On the goggles, open **More → tinkerglass → Mods → Falcon** and tap **Reset Optimal** if the
   settings are not already on the G3 SDR defaults. Default `rx_source=sparrow2_sdr` tunes
   channel 149 / 10 MHz (`sdr_ant=-1` auto diversity).
3. Optional Studio bridge: `.\studio\build\falcon-studio.exe --g3-bridge usb` (or
   `--g3-bridge 127.0.0.1:47800` with `adb forward tcp:47800 tcp:47800` and `rx_source=tcp_bridge`).
4. `Live Monitor` shows resolution, FPS, bitrate, FEC recovery, VTX temperature and pipeline
   latency; `pnpm tg logs --mod=falcon` prints the 5 s stats line (`fcs_ok`, `fcs_bad`, `ant`,
   `ring_drop`, `p95_ms`, `hdd_pct`, `temp`).

Full hardware checklist: [docs/DAY1_GOGGLES3_BRINGUP.md](docs/DAY1_GOGGLES3_BRINGUP.md).
RAM-only preview from a Tinkerglass checkout (pass mod names, not a directory path):

```sh
pnpm tg dev push falcon analog --preview
pnpm tg dev open falcon
pnpm tg logs --mod=falcon
```

WSL2 USB/ADB diagnostics: attach from Windows PowerShell (Admin) with
`usbipd attach --wsl --busid <BUSID> --auto-attach`; inside WSL2 `lsusb` shows `2ca3:0020` and
`pnpm tg adb devices` lists the goggles. Never run the Windows `adb.exe` server and WSL2 `adb`
against the same device at once.

## Syncing `falcon-link`

`third_party/falcon-link` is copied unmodified from Falcon FPV (`libs/falcon-link`):

```sh
scripts/sync_falcon_libs.sh /path/to/falcon-fpv
scripts/sync_falcon_libs.sh --check "/path/to/falcon-fpv"
```

Do not fork protocol code here; change upstream and re-run the sync.

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md) for where help is needed most (stock-OpenIPC migration
testers, ARM64 NEON/DSP optimizers, OpenIPC/OpenHD/WFB-NG/Ruby/Artosyn developers, Studio
Linux/macOS devs, safety/docs reviewers), exact commands and the I12 / zero-brick rules.
Architecture extension seams (alternative 802.11n protocols, NEON benchmarking and future
goggles platforms) are documented in [docs/EXTENDING.md](docs/EXTENDING.md).

## License

AGPL-3.0-or-later (see [LICENSE](LICENSE)). `third_party/falcon-link` is GPL-2.0 (see
`FALCON_PIN.txt`). GUI-lease and VIDEO0/HAL patterns are adapted from
`tinkerglass-mod-pcdisplay` (AGPL-3.0-or-later, Copyright (c) 2026 Zuim). The `osd_diag=0`
analog-style antenna-strength HUD is ported from Tinkerglass `mods/analog`
(AGPL-3.0-or-later; its renderer is from AnalG3N by yi5). See [NOTICE](NOTICE) and
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md). Not affiliated with, authorized, or endorsed
by DJI.
