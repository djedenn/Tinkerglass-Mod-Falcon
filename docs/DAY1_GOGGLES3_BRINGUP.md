# Day-1 Goggles 3 Bring-Up Checklist

Hardware state assumed here: DJI Goggles 3 on firmware `01.00.1600`, Tinkerglass SDK `1.5.0`
(`links-v1`, `tg_stream.h`), and Mario AIO (SSC338Q) with a LiPo for the gated flash step. Live
video can arrive on the goggles' onboard Sparrow2 SDR with no PC adapter; an optional PC with
Falcon Studio handles the USB/TCP G3 bridge or RTL8812AU diagnostics. Steps 1-2 are RAM-only;
only step 3 writes flash, and only to the Mario AIO rootfs partition.

## 0. Host artifacts (PC)

From the Falcon FPV checkout (`falcon-fpv`):

```sh
python3 "../tinkerglass-mod-falcon/scripts/make_demo_flc.py" out/golden_g3_sdr.flc out/demo.flc
# Verifies first AU starts on an IDR slice with VPS+SPS+PPS+IDR NALs
```

From your Tinkerglass checkout (`/path/to/tinkerglass`):

```sh
pnpm tg dev pack --dir="/path/to/tinkerglass-mod-falcon"
# -> out/tinkerglass-mod.zip with files/mods/falcon/bin/falcon_rx (AArch64 PIE, << 3 MiB)
```

## 1. Confirm firmware, RAM preview, and hardware VIDEO0 demo loop

On the PC with the goggles attached over USB:

```sh
adb shell getprop ro.dji.build.version   # expect 01.00.1600 (or check Settings -> About)
cd /path/to/tinkerglass
pnpm tg dev push falcon analog --preview          # RAM-only preview (run from the tinkerglass checkout, no directory path)
adb push out/demo.flc /data/tinkerglass/run/falcon/demo.flc
pnpm tg config falcon rx_source=flc_replay
pnpm tg config falcon osd_enabled=1
pnpm tg config falcon osd_diag=1
pnpm tg config falcon channel=149
pnpm tg config falcon bw_mhz=10
pnpm tg config falcon preset=g3_sdr_1080
```

Launch Falcon from the goggles menu: `More -> tinkerglass -> Mods -> Falcon` (or `pnpm tg dev open falcon`).
Follow logs with `pnpm tg logs -f --mod=falcon`; expect:

- `falcon_rx starting: transport=flc_replay ... video=auto(SPS,<=1920x1080)`
- `video: opened VIDEO0+VC8000D 1728x816 from SPS (1:1 centred +96+132)` (or exact stream size)
- `HUD overlay card: .../display/overlay`
- `TLM2 ch=149 ...`

Verify on the OLEDs, then press Back once (a 1.5 s hold also exits):

- `demo.flc` loops smoothly at real-time paced cadence on hardware `VIDEO0` with no decoder errors.
- The splash card shows the Obsidian/Crimson card with the embedded Falcon logo while waiting for
  signal; if a stream exceeds `1920x1080` or changes resolution mid-session, an alert card warns
  cleanly without opening or unsafely tearing down VC8000D.
- The live overlay bar shows the mini Falcon logo + `FALCON | FPS 68.x | LOSS 0.1% | VTX 46C | CH 149 10MHz`;
  `USB_SAFE` appears when telemetry reports `FALCON_RF_STATE_USB_SAFE_OFF`.
- With `osd_diag=1` (default) the live bar adds a second line
  `<VTX>/<DEC> | 1920x1080 | MCS2 | 4800k | p95 2.5ms | drop 0 | fcs 99.995% | mrc 4/4 | 46C`
  (DEC fps, resolution, MCS, kbps, p95 latency, drops, FCS %, MRC retries/recoveries, VTX C).
- The previous session log is kept at `/data/tinkerglass/run/falcon/falcon.last.log`; its
  `summary:` lines show the last exit even after reboots/reconnects.
- Opening the Tinkerglass console/menu (`ui_busy`) and pressing Back closes the menu WITHOUT
  killing `falcon_rx`.
- Back (when Tinkerglass UI is not busy) exits and the stock UI returns.
- Switching `osd_enabled` from the settings page toggles the 53x20 MSP DisplayPort overlay on/off;
  `osd_diag` toggles the diagnostics line live.

Remove the RAM preview when done with this step: `pnpm tg dev push --undo`.

## 2. Live RF: Mario AIO -> Goggles 3 onboard Sparrow2 SDR (or Studio USB bridge)

Re-install the RAM preview (`pnpm tg dev push falcon analog --preview`, from the tinkerglass
checkout with mod names only). The default receiver is the
live onboard Sparrow2 SDR (`rx_source=sparrow2_sdr`, channel 149, 10 MHz, `sdr_ant=-1` auto
diversity); no PC adapter or adb is required. Alternatively use the Tinkerglass USB bridge
path: set `rx_source=usb_bulk` (SDK 1.5.0 `tg_stream.h` link stream `"falcon"` on
`stream.sock`, zero `adb` needed), switch the goggles into Tinkerglass USB mode (`links-v1`,
`0x2CA3:0x0020`, `ff/54/01`), launch Falcon, then on the PC:

```powershell
# Direct USB (zero adb):
cd "<path-to-falcon-fpv>"
.\studio\build\falcon-studio.exe --g3-bridge usb

# Optional TCP fallback (for host tests or adb forward):
adb forward tcp:47800 tcp:47800
.\studio\build\falcon-studio.exe --g3-bridge 127.0.0.1:47800
```

The same toggle and mode selector (`USB Direct` / `TCP`) live in Studio `Settings -> Goggles 3 Bridge`
(saved to `studio_prefs.json`); the Live Monitor telemetry drawer shows `G3 Bridge` mode, status,
and sent/queued/dropped counts. Falcon Studio's G3 USB sender strictly filters `0x2CA3:0x0020`
(`ff/54/01`) and never touches any `0x0BDA:*` RTL8812AU adapter.

Power the Mario AIO on LiPo (bench RF enabled in Studio), select `g3_sdr_1080`
(1920x1080@60 native fullscreen, 10 MHz MCS2 LDPC, 4800 kbps, RS(48,58), txp 35; the
live-verified default), `g3_sdr` (1280x720@100, 10 MHz MCS2 LDPC, 5200 kbps, RS(30,35),
txp 35), `g3_sdr_race` (1280x720@100, 10 MHz MCS2 LDPC, 5200 kbps, RS(30,35), txp 35),
`g3_sdr_lr` (1280x720@60, 10 MHz MCS1 LDPC, 3200 kbps, RS(30,36), txp 40),
`g3_sdr_1080p90` (1920x1080@90, 10 MHz MCS3 LDPC, 6200 kbps, RS(40,46), txp 18),
`g3_sdr_1080p100` (1920x1080@100, 10 MHz MCS3 LDPC, 6400 kbps, RS(40,46), txp 18) or
`g3_sdr_1080p100_hq` (1920x1080@100, 10 MHz MCS4 LDPC, 7500 kbps, RS(40,46), txp 15);
the 1080p90/1080p100 profiles use fused OP35 16-QAM and are pending a live PA `txp` sweep.
All seven `g3_sdr*` profiles use 1 slice, `minQp=20`, `maxQp=42`, `noiseLevel=0`; streams
> `1920x1080` such as `detail` are safely rejected on the OLEDs. Verify live H.265 video,
`TLM2` bar, zero `G3 Frames` dropped, and `pnpm tg logs --mod=falcon` showing
`sdr: ant=... fcs_ok=... ring_drop=0 ... mrc_retry=... mrc_ok=... temp=...`
and no `transport error`.

## 3. Safe LiPo flash of the verified Mario AIO rootfs

Run only after steps 1-2 pass. Confirm `firmware/out/rootfs.squashfs.ssc338q` matches the SHA-256
in `firmware/out/falcon-release.json`.

1. Attach the LiPo to the Mario AIO and leave VTX RF off (`USB_SAFE_OFF`).
2. In Falcon Studio open `Advanced -> Firmware`, pick `rootfs.squashfs.ssc338q`, tick the LiPo
   confirmation, and start the flash. Studio streams the image to `/api/v1/ota`; the safety
   validator blocks the U-Boot range (`0x00000-0x50000`), enforces `kRootfsMaxSize` and checks SHA-256.
3. Wait for the VTX reboot and confirm `/api/status` reports healthy after the flash.

## 4. Hardware verification gate and optional next-phase fixtures

- Goggles 3 + Mario AIO RF validation of the current build: confirm `g3_sdr` (1280x720@100
  centered), `g3_sdr_1080` (1920x1080@60 native `+0+0` fullscreen; live-verified at `99.995%`
  FCS, 0 display errors, 0 `au_gap` steady state, `~2.5 ms` p95, clean stock O4 restore),
  `g3_sdr_race` (720p100) and `g3_sdr_lr` (MCS1) show live H.265 on `VIDEO0`, zero `G3 Frames`
  dropped, valid `TLM2` temperature, and `sdr: ant=... fcs_ok=... mrc_retry=... mrc_ok=...
  ring_drop=0 ...` logs. At range, watch `mrc_ok` rise when the primary antenna starts failing
  FCS; confirm latency with a phone high-speed camera against a 1 ms counter/stopwatch on
  screen. Next: tune VTX H.265 encoder (`qpDelta`/`gopSize`/`roiQp`) for the remaining 1 s CBR
  keyframe pulsing, run outdoor flight/range testing, and sweep Mario AIO PA `txp` for
  `10 MHz MCS3/MCS4` `1080p@100`.
- Confirm VC8000D handles post-gap P-frame resumption without an IDR re-lock (the host drop-replay
  path verifies AU integrity; the hardware decoder is the remaining gate).
- Optional Goggles 3 USB-C OTG RTL8812AU enumeration (`devourer_usb` stub): attach the adapter
  through USB-C OTG with a powered hub/LiPo; `pnpm tg dev shell "ls -l /sys/bus/usb/devices"` must list
  `0bda:8812` (or `0bda:881a`) readable by the mods.
- Optional fixture refresh: capture a 5-second volatile `OpenDJI` Sparrow2 `10 MHz` `.iq` recording
  to PC storage (RAM-only on the goggles, no flash writes) for offline NEON OFDM benchmark and
  diversity regression runs.
