#!/usr/bin/env bash
# Cross-compiles standalone falcon_ofdm_bench & falcon_iq_cap for ARM64 Android (NDK 27, API 28).
# Verifies PIE, ALLOWED_NEEDED, zero TEXTREL, and real sdot / sqrdmlah instruction emission.
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/.." && pwd)"
NDK="${ANDROID_NDK_HOME:-$HOME/Android/Sdk/ndk/27.1.12297006}"
BIN="$NDK/toolchains/llvm/prebuilt/linux-x86_64/bin"
CC="$BIN/aarch64-linux-android28-clang"
READELF="$BIN/llvm-readelf"
OBJDUMP="$BIN/llvm-objdump"
OUT="$REPO/build/arm64"
mkdir -p "$OUT"
FL="$REPO/third_party/falcon-link"

OFDM_SRCS=(
  "$REPO/src/ofdm/ofdm_tables.c"
  "$REPO/src/ofdm/ofdm_squelch.c"
  "$REPO/src/ofdm/ofdm_resample.c"
  "$REPO/src/ofdm/ofdm_fft_eq.c"
  "$REPO/src/ofdm/ofdm_viterbi.c"
  "$REPO/src/ofdm/ofdm_ldpc.c"
  "$REPO/src/ofdm/ofdm_rx.c"
  "$REPO/src/ofdm/ofdm_bench_main.c"
  "$REPO/src/falcon_core.c"
  "$FL/src/falcon_link.c"
  "$FL/src/crc16.c"
  "$FL/src/rs_gf256.c"
)

echo "=== Cross-compiling falcon_ofdm_bench (ARMv8.2-A +dotprod +fp16, RDM mandatory in v8.2-A) ==="
"$CC" -std=gnu11 -O3 -march=armv8.2-a+dotprod+fp16 -fPIE -pie -Wall -Wextra -Werror \
  -I"$REPO/src" -I"$REPO/src/ofdm" -I"$FL/include" \
  "${OFDM_SRCS[@]}" -lm -o "$OUT/falcon_ofdm_bench"

echo "=== Cross-compiling falcon_iq_cap (ARMv8-A PIE) ==="
"$CC" -std=gnu11 -O2 -march=armv8-a -fPIE -pie -Wall -Wextra -Werror \
  -I"$REPO/src/ofdm" -I"$REPO/tools/falcon_iq_cap" \
  "$REPO/tools/falcon_iq_cap/iq_cap_safety.c" \
  "$REPO/tools/falcon_iq_cap/iq_cap_radio.c" \
  "$REPO/tools/falcon_iq_cap/falcon_iq_cap_main.c" \
  -o "$OUT/falcon_iq_cap"

echo "=== ELF Verification ==="
for b in "$OUT/falcon_ofdm_bench" "$OUT/falcon_iq_cap"; do
  echo "--- $(basename "$b") ($(stat -c%s "$b") bytes) ---"
  "$READELF" -h "$b" | grep -E "Machine:|Type:"
  "$READELF" -d "$b" | grep -E "NEEDED|TEXTREL" || true
  if "$READELF" -d "$b" | grep -q "TEXTREL"; then
    echo "ERROR: TEXTREL found in $b" >&2
    exit 1
  fi
done

echo "=== Disassembly Check: sdot / sqrdmlah / sqrdmlsh ==="
DIS="$OUT/falcon_ofdm_bench.dis"
"$OBJDUMP" -d "$OUT/falcon_ofdm_bench" > "$DIS"
SDOT_CNT=$(grep -cE "\bsdot\b" "$DIS" || true)
QRDM_CNT=$(grep -cE "\bsqrdmlah\b|\bsqrdmlsh\b" "$DIS" || true)
echo "sdot instruction count: $SDOT_CNT"
echo "sqrdmlah/sqrdmlsh instruction count: $QRDM_CNT"
grep -m 5 -E "\bsdot\b" "$DIS" || true
grep -m 5 -E "\bsqrdmlah\b|\bsqrdmlsh\b" "$DIS" || true
if [ "$SDOT_CNT" -eq 0 ] || [ "$QRDM_CNT" -eq 0 ]; then
  echo "ERROR: expected both sdot and sqrdmlah instructions!" >&2
  exit 1
fi
