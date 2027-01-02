# Contributing to Falcon for Tinkerglass

Thanks for helping improve the DJI Goggles 3 receiver for Falcon FPV. Falcon FPV is **NOT
FLYABLE — Super Early Beta** and is being released early on purpose: the FPV community can
expand hardware compatibility, tune performance and refine it together. This project values
direct, verifiable work over volume.

Live-verified on DJI Goggles 3: custom RX-only CEVA-XC DSP receiver (4-antenna coherent MRC +
soft-LLR `FBL2` + native zero-resample `10/20 MS/s`) + ARM64 NEON IEEE 802.11n QC-LDPC on
`10 MHz MCS2 LDPC` (`g3_sdr_1080`: `1920x1080@60`, `4,800 kbps`, `RS(48,58)`, `txp=35`) with
`99.995%` FCS, 0 display errors, 0 `au_gap` steady state, `~2.5 ms` p95 and clean stock O4
restore. Next steps: (1) VTX H.265 tuning (`qpDelta`/`gopSize`/`roiQp`, remaining 1 s CBR
keyframe pulsing), (2) outdoor flight/range testing, (3) live Mario AIO PA `txp` calibration
for `10 MHz MCS3/MCS4` `1080p@100` (fused OP35 16-QAM implemented/CevaSim-verified), and
(4) future `20 MHz` out-of-ring/sliced DSP research. See
[docs/EXTENDING.md](docs/EXTENDING.md) for the pluggable seams (`falcon_rx_transport_t`,
`ofdm/` `on_mpdu`, `falcon_video_out`).

## Where Help Is Needed Most

You do not need to touch the whole stack to be useful. These are the tracks that move the
project forward right now:

1. **Stock-OpenIPC migration testers.** First-time flashing from a stock OpenIPC image to
   Falcon firmware is **not yet end-to-end verified** on a fresh board (the OTA tests we have
   are Falcon-to-Falcon). If you have a spare Mario AIO (SSC338Q + RTL8812AU), test the
   documented migration path with a backup/recovery plan, verify microSD recovery, and report
   exact steps, logs and failure modes. Never test on a production quad.
2. **ARM64 NEON / DSP optimizers.** This mod pairs a strictly RX-only CEVA-XC DSP receiver
   (4-antenna coherent MRC + soft-LLR `FBL2` + native zero-resample `10/20 MS/s`) with an ARM64
   NEON IEEE 802.11n QC-LDPC decoder on the Goggles 3. Help tune per-burst 4-antenna
   diversity, the clip-guarded AGC, VTX H.265 encoder tradeoffs (`qpDelta`/`gopSize`/`roiQp`)
   and RTL8812AU PA `txp` calibration for `10 MHz MCS3/MCS4` `1080p@100` (fused OP35 16-QAM
   is implemented and CevaSim-verified, pending an on-hardware PA sweep).
   `tests/run_ofdm_and_cap_tests.sh` and `falcon_ofdm_bench` exist for exactly this work.
3. **OpenIPC, OpenHD, WFB-NG, RubyFPV and Artosyn developers.** Help add pluggable 802.11n RX
   protocol adapters for OpenHD / WFB-NG / RubyFPV VTXs sharing the same radio layer, support
   more OpenIPC SoCs/radios (`RTL8812EU`/`BU`, RunCam WiFiLink, etc.) and work the longer-term
   Artosyn `AR8030` track (the separate AR8030 TDD/LDPC receiver path is not 802.11n).
4. **Falcon Studio C++/ImGui, Linux and macOS developers.** The desktop ground station and
   protocol bridge live in `falcon-fpv`. Help with Linux/macOS builds, full
   Betaflight/INAV/ArduPilot MSP DisplayPort HD OSD, on-goggles DVR and zero-tinker UI polish.
5. **Safety and documentation reviewers.** Audit the I12 Sparrow2 safety invariants, the
   `core.display` lease and overlay locks, and the claims in README, docs and the website. If a
   number, command or path does not match the code or a reproducible test, that is a valid bug
   report.

Roadmap context lives in [README.md](README.md#compatibility-and-roadmap): the current next
steps (VTX H.265 tuning, outdoor flight/range testing, live PA `txp` calibration for
`1080p@100`, future `20 MHz` research) plus longer-term R&D where some ideas may be discarded
if they turn out to be unsafe or impractical.

## AI-Assisted and AI-Generated Contributions

- AI-generated code, documentation and tests are explicitly allowed and welcome.
- A large portion of Falcon FPV and this mod was developed with AI assistance by design, to
  iterate faster, keep the architecture cleaner and build stronger automated test coverage.
- The quality bar applies equally to human and AI work. Every pull request must:
  - actually compile and pass the relevant checks (host tests via `tests/run_host_tests.sh`
    and, for manifest/build changes, `pnpm tg dev pack --dir="..."` from a Tinkerglass
    checkout);
  - state clearly what was tested and where (host tests with `-DTG_HOST`, offline pack,
    RAM-only device run with `pnpm tg dev push falcon analog --preview`, or persistent install
    after verification) and on which exact hardware/firmware;
  - preserve the safety invariants listed below;
  - contain zero unverified claims, dead code or filler comments. If you did not run on
    goggles, say so.

You are responsible for understanding and reviewing everything you submit, including code
suggested by an AI tool.

## I12 and Zero-Brick Safety Rules for Pull Requests

Falcon for Tinkerglass runs on the goggles' Maruko / Sparrow2 hardware and shares the analog
radio path. Every pull request must keep these invariants intact:

- **Zero `dji_glasses` hooks.** No hooks, constructors, LD_PRELOAD tricks or modifications to
  stock goggle services. Follow the non-invasive `tinkerglass-mod-pcdisplay` pattern: a
  Schema 3 binary launched from the mods menu.
- **`core.display` GUI lease always releases.** `falcon_gui_lease.c` holds `flock(LOCK_EX)` on
  `$TG_RUN_ROOT/display/gui_hide` with the fixed-length line `<pid> alpha=255 keys=158`, waits
  for `display/gui_hidden`, and releases on normal exit, Back or crash. Never add a path that
  exits without releasing the lease. The overlay card lock is held only by `falcon_hud.c`.
- **RAM-only testing first.** During development use
  `pnpm tg dev push falcon analog --preview` from the Tinkerglass checkout (mod names, never a
  directory path). Never touch `/system` or `/vendor`, never remount them, never disable or
  bypass `dm-verity`, and never install persistently until the RAM-only workflow is verified.
  No flashing or persistent installs in automated sessions or CI.
- **RX-only I12 radio path.** Keep the I12 loader and all ten `01.00.1600` firmware-word guards
  intact. The mod boots its own strictly RX-only RAM images (`l1c_falcon.bin`, `ap_falcon.bin`,
  `assets/dsp_falcon_s1.bin` custom CEVA-XC DSP receiver) with automatic fallback to the unmodified
  AP-only `radio_hook.bin`, which is resolved from the `analog` mod and is never bundled in
  this repository or its package. Zero TX writes. The guardian must restore stock O4 on parent
  death/crash, and the thermal watchdog must restore stock O4 on `FILES_FLYING` or
  SoC `>= 82 C`.
- **Schema 3 manifest and ELF rules.** Link only `libdl.so`, `libm.so` and `libc.so` (the
  manifest's `libs` are `dl` and `m`); no `TEXTREL`; stay well under the 3 MiB manifest limit
  (packed `falcon_rx` is approximately `~330 KiB`, AArch64 PIE; re-measure after changes).
  Keep `mod.json` schema 3 fields (compact JSON <= 12 KiB) and the `falcon_rx` build
  source/include list accurate; `gen/tg_falcon_contract.h` is generated from `contract.json`.
- **No protocol fork.** `third_party/falcon-link/` is read-only upstream. Wire-format changes
  start in `falcon-fpv` (`docs/GOGGLES3_CONTRACT.md`), followed by a pin sync here with
  `scripts/sync_falcon_libs.sh <path-to-falcon-fpv>` (or `FALCON_SRC=...`; add `--check` to
  verify zero drift). Commit the updated `FALCON_PIN.txt` with the copied sources.
- **No leaked machine data.** Never commit local paths, usernames, hostnames, serial numbers,
  personal captures or keys.

## Before You Start

- Open an issue for larger behavior changes before writing code.
- Wire protocol changes belong in `falcon-fpv` first (`docs/GOGGLES3_CONTRACT.md`), followed by
  a pin sync here with `scripts/sync_falcon_libs.sh <path-to-falcon-fpv>`.
- Do not edit `third_party/falcon-link/` by hand and do not hand-edit
  `gen/tg_falcon_contract.h`; regenerate it through `pnpm tg dev build` / `pnpm tg dev pack`
  from a Tinkerglass checkout.
- Do not commit `build/`, `out/`, `*.zip`, object files, binaries, logs, captures with personal
  data, or local toolchain paths. `.gitignore` covers the usual build outputs.
- Never include device unlock material, personal captures or keys in issues.

## Local Verification

Host tests (requires `gcc`; no NDK and no goggles):

```sh
tests/run_host_tests.sh /path/to/golden_g3_sdr.flc
# or: FALCON_GOLDEN=/path/to/golden_g3_sdr.flc tests/run_host_tests.sh
```

The golden capture is a frozen FLC2 `.flc` file; in a Falcon FPV workspace it is
`out/golden_g3_sdr.flc`. Host tests cover TLM2 + RS(1,2), the 53x20 MSP DisplayPort canvas,
H.265 AU assembly with RS(8,10) recovery and mid-block loss, transport mapping and `ENOTSUP`
stubs, `tcp_bridge` framing/partial-read/disconnect, and golden replay through `flc_replay` +
`falcon-link` + mock VIDEO0 sink.

Additional offline checks:

```sh
scripts/sync_falcon_libs.sh --check "/path/to/falcon-fpv"
tests/run_ofdm_and_cap_tests.sh
scripts/build_arm64_tools.sh        # needs Android NDK r25+; verifies PIE, sdot, sqrdmlah
```

ARM64 pack (from a Tinkerglass checkout with Node >= 24, pnpm and Android NDK r25+; the
checkout has no `./tg` script — `pnpm tg` runs `bin/tg.js`):

```sh
pnpm install
pnpm tg dev pack --dir="/path/to/tinkerglass-mod-falcon"
```

`pnpm tg dev pack --dir="..."` verifies the Schema 3 manifest, generated contract header,
ARM64 NDK build and ELF limits offline, and writes `out/tinkerglass-mod.zip`. Device runs use
`pnpm tg dev push falcon analog --preview` (RAM-only, run from a Tinkerglass checkout with mod
names, never a directory path) when goggles are attached; do not attempt persistent installs
in automated environments.

Documentation-only changes: verify every command, flag, path and expected number against the
source and the output of the host tests.

## Branching and Commits

- Branch from `main`, for example `docs/status-table` or `fix/tcp-bridge-partial-read`.
- Keep commits focused with imperative messages that say what changed and why, for example
  `transport: reject tcp frames whose length is not a multiple of 256` or
  `docs: correct golden replay access-unit count`.
- Do not mix formatting-only rewrites with behavior changes.
- Rebase or merge `main` before requesting review.

## Pull Request Checklist

The pull request template asks for a summary, test commands and results, hardware state
(offline host test, pack only, RAM-only device run or persistent install), safety checks and an
AI-assistance disclosure. Fill it out honestly; pull requests that cannot state what was tested
will be sent back for details.

## Reporting Security and Safety Issues

Do not post exploit details or partition-modification instructions in a public issue. Follow
[SECURITY.md](SECURITY.md).

## License

By contributing, you agree that your contributions are licensed under the GNU Affero General
Public License v3.0 or later, the same license as this repository ([LICENSE](LICENSE)).
