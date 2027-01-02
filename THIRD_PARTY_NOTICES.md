# Third-Party Notices

Falcon for Tinkerglass is licensed under the GNU Affero General Public License v3.0 or later
(see [LICENSE](LICENSE)). The project adapts or copies the components below; each remains
under its own license and copyright.

## Copied source

| Component | Source | License | Notes |
|---|---|---|---|
| falcon-link (`third_party/falcon-link/`) | https://github.com/djedenn/falcon-fpv (`libs/falcon-link`) | GPL-2.0 | Pure C11 wire library copied unmodified: `include/falcon_link.h`, `src/falcon_link.c`, `src/crc16.c`, `src/rs_gf256.c`. Pinned commit `098f9bc45fa6ae5b197331b1375a8c94c9531332`; commit date and per-file SHA-256 are in `third_party/falcon-link/FALCON_PIN.txt`. Copyright (C) 2026 Falcon Project Contributors. |
| CEVA-XC DSP SDK (`dsp/sdk/`) | OpenOFDM / `tinkerglass-mod-open-ofdm` | MIT / AGPL-3.0-or-later | Copied verbatim (`ceva_asm.py`, `ceva_sim.py`, `dsp_container.py`, `dsp_kernels.py`) and used by `dsp/build_falcon_dsp.py` (`dsp/s2a_kernels.py`) to build strictly RX-only DSP IQ front-end and custom CEVA-XC DSP receiver firmware (`assets/dsp_boot.bin`, `assets/dsp_falcon_s1.bin`: 4-antenna coherent MRC + soft-LLR `FBL2`, native zero-resample 10/20 MS/s). Credited to **earlynerd** (`0x796935`), **OpenOFDM** contributors, and **bkleiner**. |
| Sparrow2 S2 headers & N3 table (`fw/s2/`, `fw/l1c/rfic_n3.h`) | OpenOFDM (`fw/ant4w/hook/s2`, `fw/ant4u/hook/l1c`) | MIT / AGPL-3.0-or-later | Copied and pruned to strictly RX-only subsets (TX registers and forbidden-address helpers removed). Credited to **earlynerd** and **OpenOFDM** contributors. |

## Adapted patterns

| Component | Source | License | Notes |
|---|---|---|---|
| toolya / Tinkerglass platform | https://toolya.dev | Platform terms apply | Mandatory AGPL Section 7(b) notice: **toolya — https://toolya.dev**. Manifest schema, generated contract header, dev tooling (`pnpm tg dev pack`, `push`, `open`, `logs`), and platform headers (`tg_contract.h`, `tg_status.h`). |
| Sparrow2 RX-only firmware (`fw/l1c_falcon.c`, `fw/ap_falcon.c`, `fw/l1c/{rxdfe,rfic}_falcon.{c,h}`, `fw/s2/falcon_l1c_abi.h`) | OpenOFDM, `tinkerglass-mod-open-ofdm`, `tinkerglass-mod-fpvos` | MIT / AGPL-3.0-or-later | Adapted strictly RX-only (zero TX registers, zero TX sequencer opcodes, zero `cp_falcon.bin`). Adds native 10.00 / 20.00 MS/s Door 2 rings, 15.36 MS/s diagnostic rate, G3 6-antenna side switch, v0.2.3 LNA IOMUX fix, and `-DS2_BOARD_N3` seam. Credited to **earlynerd**, **OpenOFDM** contributors, **bkleiner**, **lukdmine**, and **E420Z**. |
| Two-look AGC, clip exclusion & loader (`src/sparrow2_rx_gain.h`, `src/sparrow2_s2_loader.{c,h}`) | `tinkerglass-mod-fpvos`, OpenOFDM | MIT / AGPL-3.0-or-later | `RXDFE_POWER` two-look AGC, `>=50% / <25%` clipping hysteresis, 10-word `01.00.1600` guard, startup DSP self-test (custom CEVA-XC DSP receiver -> DSP IQ front-end -> unmodified `radio_hook.bin` fallback), and thread/IRQ pinning (OpenOFDM PR #24). Credited to **bkleiner**, **earlynerd**, **OpenOFDM** contributors, **lukdmine**, and **E420Z**. |
| tinkerglass-mod-pcdisplay | tinkerglass (`mods/pcdisplay`) | AGPL-3.0-or-later | GUI-hide lease (`core.display` `gui_hide`/`gui_hidden`), VC8000D/VIDEO0 duss HAL call sequence and Back-key watcher are adapted from PC Display. Copyright (c) 2026 Zuim. |
| Tinkerglass `mods/analog` reception HUD (`src/falcon_hud_analog.[ch]`) | tinkerglass (`mods/analog`: `view/hud.c`, `view/g3_analog_hud.h`) | AGPL-3.0-or-later | Analog-style antenna-strength HUD ported for Falcon's `osd_diag=0` overlay strip: centered pill geometry and colours, DJI italic stroke font, slanted 4-bar meters, bar thresholds (-55/-65/-75/-85 dB), dB settling and quality/weak-signal rules. The renderer (`view/g3_analog_hud.h`) is from AnalG3N by yi5 (https://codeberg.org/yi5/AnalG3N), used under AGPL-3.0-or-later with the author's permission. Adapted for Falcon's fixed overlay card and live Sparrow2 4-antenna profiler data. Copyright (c) Tinkerglass / analog contributors. |

## Related projects not bundled here

The following projects are credited for the Falcon FPV ecosystem and wire-format design. They
are not vendored in this repository:

- **OpenIPC** and the Mario AIO / SSC338Q platform work.
- **analog mod** (`mods/analog/assets/radio_hook.bin`): unmodified AP-only I12 hook that
  `sparrow2_sdr` resolves at runtime from the installed analog mod; it is never bundled in
  this repository or its package, and Falcon never transmits through it on the mod's behalf.
- **waybeam** (OpenIPC, MIT): Star6E H.265 encoder whose 4-slice CBR output and `frame-shm`
  pipeline define the air stream.
- **devourer** (OpenIPC, GPL-2.0): userspace RTL8812AU driver planned for the `devourer_usb`
  transport phase.
- **libsalvage** (OpenIPC, MIT): partial-slice salvage used in the Falcon Studio ground
  pipeline; the Goggles 3 mod assembles complete access units in `falcon_core`.
- **SDL3** (zlib), **Dear ImGui** (MIT), **FFmpeg** (GPL/LGPL), **nlohmann/json** (MIT) and
  **libusb** (LGPL-2.1): used by Falcon Studio on the ground station, not by this mod.

## Trademarks

Not affiliated with, authorized, or endorsed by DJI. DJI, Goggles 3, and related product names
are trademarks of SZ DJI Technology Co., Ltd.
