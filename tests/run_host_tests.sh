#!/usr/bin/env bash
# Host pipeline, fuzz and demo-loop tests for tinkerglass-mod-falcon (-DTG_HOST): no goggles, no NDK.
#
#   tests/run_host_tests.sh [path/to/golden_g3_sdr.flc]
#   FALCON_GOLDEN=/path/to/golden_g3_sdr.flc tests/run_host_tests.sh
#
# Builds falcon_host_tests and the host falcon_rx binary under -Wall -Wextra -Werror + ASan/UBSan.
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/.." && pwd)"
OUT="${FALCON_BUILD_DIR:-$REPO/build}"
mkdir -p "$OUT"
CC="${HOST_CC:-gcc}"
GOLDEN="${1:-${FALCON_GOLDEN:-}}"
SAN_FLAGS="${HOST_SAN_FLAGS:--O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer}"

if [ -n "$GOLDEN" ] && [ ! -f "$GOLDEN" ]; then
  echo "golden capture not found: $GOLDEN" >&2
  exit 1
fi

FL="$REPO/third_party/falcon-link"
SDK="$REPO/tests/host_sdk"
CFLAGS=(-std=gnu11 -DTG_HOST -Wall -Wextra -Werror $SAN_FLAGS)
CORE_SRCS=(
  "$REPO/src/falcon_core.c"
  "$REPO/src/falcon_h265_sps.c"
  "$REPO/src/falcon_rx_transport.c"
  "$REPO/src/transport_flc.c"
  "$REPO/src/transport_tcp.c"
  "$REPO/src/transport_usb.c"
  "$REPO/src/transport_sparrow2_sdr.c"
  "$REPO/src/sparrow2_s2_loader.c"
  "$REPO/src/transport_stubs.c"
  "$REPO/src/ofdm/ofdm_tables.c"
  "$REPO/src/ofdm/ofdm_squelch.c"
  "$REPO/src/ofdm/ofdm_resample.c"
  "$REPO/src/ofdm/ofdm_fft_eq.c"
  "$REPO/src/ofdm/ofdm_viterbi.c"
  "$REPO/src/ofdm/ofdm_ldpc.c"
  "$REPO/src/ofdm/ofdm_rx.c"
  "$REPO/tools/falcon_iq_cap/iq_cap_safety.c"
  "$REPO/tools/falcon_iq_cap/iq_cap_radio.c"
  "$REPO/src/falcon_gui_lease.c"
  "$REPO/src/falcon_key.c"
  "$REPO/src/falcon_hud.c"
  "$REPO/src/falcon_hud_analog.c"
  "$REPO/src/falcon_video_out.c"
  "$FL/src/falcon_link.c" "$FL/src/crc16.c" "$FL/src/rs_gf256.c"
)

V02="${FALCON_SRC:-${FALCON_V02_DIR:-$REPO/../falcon-fpv}}"
TX_FLAGS=()
TX_OBJS=()
if [ -f "$V02/air/falcon-air/src/tx_worker.c" ]; then
  TX_FLAGS+=(-DFALCON_HAVE_TX_WORKER=1 -I"$V02/air/falcon-air/src" -I"$V02/third_party/waybeam/src" -I"$V02/third_party/waybeam/include" -I"$V02/third_party/waybeam/lib")
  for src in \
    "$V02/air/falcon-air/src/tx_worker.c" \
    "$V02/third_party/waybeam/src/venc_frame_ring.c" \
    "$V02/third_party/waybeam/src/h26x_util.c"; do
    obj="$OUT/tx_$(basename "$src" .c).o"
    "$CC" -std=gnu11 -DTG_HOST $SAN_FLAGS -D_GNU_SOURCE \
      -I"$V02/air/falcon-air/src" -I"$V02/libs/falcon-link/include" \
      -I"$V02/third_party/waybeam/src" -I"$V02/third_party/waybeam/include" -I"$V02/third_party/waybeam/lib" \
      -I"$FL/include" -c "$src" -o "$obj"
    TX_OBJS+=("$obj")
  done
fi

"$CC" "${CFLAGS[@]}" "${TX_FLAGS[@]}" -I"$REPO/src" -I"$REPO/src/ofdm" -I"$REPO/tools/falcon_iq_cap" -I"$FL/include" -I"$SDK" \
  -o "$OUT/falcon_host_tests" \
  "${CORE_SRCS[@]}" \
  "$REPO/src/falcon_video_hw.c" \
  "$REPO/tests/test_host.c" \
  "${TX_OBJS[@]}" \
  -lpthread -lm

"$CC" "${CFLAGS[@]}" -I"$REPO/src" -I"$REPO/src/ofdm" -I"$REPO/tools/falcon_iq_cap" -I"$REPO/gen" -I"$FL/include" -I"$SDK" \
  -o "$OUT/falcon_rx_host" \
  "$REPO/src/falcon_rx_main.c" \
  "${CORE_SRCS[@]}" \
  -lpthread -lm

if [ -n "$GOLDEN" ] && command -v python3 >/dev/null 2>&1; then
  python3 "$REPO/scripts/make_demo_flc.py" "$GOLDEN" "$OUT/demo.flc"
  export FALCON_DEMO="$OUT/demo.flc"
else
  unset FALCON_DEMO
fi

"$OUT/falcon_host_tests" "$GOLDEN"
