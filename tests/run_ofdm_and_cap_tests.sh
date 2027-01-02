#!/usr/bin/env bash
# Runs existing falcon_rx host tests, OFDM unit tests, falcon_iq_cap safety tests,
# synthetic 15.36 MS/s ht10 & 11a10 generation/forensics, and end-to-end bench verification.
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(cd "$HERE/.." && pwd)"
OUT="$REPO/build"
mkdir -p "$OUT"
FL="$REPO/third_party/falcon-link"
CC="${HOST_CC:-gcc}"
SAN="-O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer"

echo "=== 1. Existing falcon_rx host regression suite ==="
DEFAULT_GOLDEN="${FALCON_SRC:-$REPO/../falcon-fpv}/out/golden_g3_sdr.flc"
if [ -n "${FALCON_GOLDEN:-}" ]; then
  "$HERE/run_host_tests.sh" "$FALCON_GOLDEN"
elif [ -f "$DEFAULT_GOLDEN" ]; then
  "$HERE/run_host_tests.sh" "$DEFAULT_GOLDEN"
else
  echo "[SKIP] golden capture $DEFAULT_GOLDEN not present; running host suite without golden replay"
  "$HERE/run_host_tests.sh"
fi

OFDM_SRCS=(
  "$REPO/src/ofdm/ofdm_tables.c"
  "$REPO/src/ofdm/ofdm_squelch.c"
  "$REPO/src/ofdm/ofdm_resample.c"
  "$REPO/src/ofdm/ofdm_fft_eq.c"
  "$REPO/src/ofdm/ofdm_viterbi.c"
  "$REPO/src/ofdm/ofdm_ldpc.c"
  "$REPO/src/ofdm/ofdm_rx.c"
)
FALCON_CORE_SRCS=(
  "$REPO/src/falcon_core.c"
  "$FL/src/falcon_link.c"
  "$FL/src/crc16.c"
  "$FL/src/rs_gf256.c"
)

echo "=== 2. Compile & run ASan/UBSan unit tests ==="
$CC -std=gnu11 -Wall -Wextra -Werror $SAN \
  -I"$REPO/src" -I"$REPO/src/ofdm" -I"$FL/include" \
  "${OFDM_SRCS[@]}" "$FL/src/falcon_link.c" "$FL/src/crc16.c" "$FL/src/rs_gf256.c" \
  "$REPO/tests/test_ofdm.c" -lm -lpthread -o "$OUT/falcon_ofdm_tests"
"$OUT/falcon_ofdm_tests"

$CC -std=gnu11 -Wall -Wextra -Werror $SAN \
  -I"$REPO/src/ofdm" -I"$REPO/tools/falcon_iq_cap" \
  "$REPO/tools/falcon_iq_cap/iq_cap_safety.c" "$REPO/tests/test_iq_cap.c" \
  -o "$OUT/falcon_iq_cap_tests"
"$OUT/falcon_iq_cap_tests"

echo "=== 3. Compile falcon_ofdm_bench (ASan + O3) ==="
$CC -std=gnu11 -Wall -Wextra -Werror $SAN \
  -I"$REPO/src" -I"$REPO/src/ofdm" -I"$FL/include" \
  "${OFDM_SRCS[@]}" "${FALCON_CORE_SRCS[@]}" "$REPO/src/ofdm/ofdm_bench_main.c" \
  -lm -lpthread -o "$OUT/falcon_ofdm_bench_san"

$CC -std=gnu11 -Wall -Wextra -Werror -O3 \
  -I"$REPO/src" -I"$REPO/src/ofdm" -I"$FL/include" \
  "${OFDM_SRCS[@]}" "${FALCON_CORE_SRCS[@]}" "$REPO/src/ofdm/ofdm_bench_main.c" \
  -lm -lpthread -o "$OUT/falcon_ofdm_bench"

echo "=== 4. Generate synthetic 15.36 MS/s FIQ1 captures (ht10 & 11a10) ==="
mkdir -p "$OUT"
if [ ! -s "$OUT/demo.flc" ]; then
  echo "[INFO] $OUT/demo.flc absent; generating synthetic FLC2 demo capture"
  python3 "$REPO/scripts/make_synth_demo.py" "$OUT/demo.flc"
fi
python3 "$REPO/scripts/ofdm_forensics.py" --synth \
  --flc "$OUT/demo.flc" --out "$OUT/synth_ht10.iq" \
  --phy ht10 --snr 22 --cfo-ppm 8 --multipath 0.10 --duty 0.68 --max-packets 140 --seed 42
python3 "$REPO/scripts/ofdm_forensics.py" --synth \
  --flc "$OUT/demo.flc" --out "$OUT/synth_11a10.iq" \
  --phy 11a10 --snr 22 --cfo-ppm -8 --multipath 0.10 --duty 0.68 --max-packets 140 --seed 43
python3 "$REPO/scripts/ofdm_forensics.py" --synth \
  --flc "$OUT/demo.flc" --out "$OUT/synth_ht10_mcs1.iq" \
  --phy ht10 --mcs 1 --snr 22 --cfo-ppm 8 --multipath 0.10 --duty 0.68 --max-packets 60 --seed 45
# 16-QAM MCS3 (R=1/2) & MCS4 (R=3/4): clean, low-amplitude (best-ant RMS ~18) and AWGN MRC pair.
python3 "$REPO/scripts/ofdm_forensics.py" --synth \
  --flc "$OUT/demo.flc" --out "$OUT/synth_ht10_mcs3.iq" \
  --phy ht10 --mcs 3 --snr 28 --cfo-ppm 8 --multipath 0.10 --duty 0.68 --max-packets 80 --seed 53
python3 "$REPO/scripts/ofdm_forensics.py" --synth \
  --flc "$OUT/demo.flc" --out "$OUT/synth_ht10_mcs4.iq" \
  --phy ht10 --mcs 4 --snr 28 --cfo-ppm 8 --multipath 0.10 --duty 0.68 --max-packets 80 --seed 54
python3 "$REPO/scripts/ofdm_forensics.py" --synth \
  --flc "$OUT/demo.flc" --out "$OUT/synth_ht10_mcs3_low.iq" \
  --phy ht10 --mcs 3 --snr 22 --cfo-ppm 8 --multipath 0.10 --duty 0.68 --max-packets 60 --seed 63 --amp-scale 31
python3 "$REPO/scripts/ofdm_forensics.py" --synth \
  --flc "$OUT/demo.flc" --out "$OUT/synth_ht10_mcs4_low.iq" \
  --phy ht10 --mcs 4 --snr 22 --cfo-ppm 8 --multipath 0.10 --duty 0.68 --max-packets 60 --seed 64 --amp-scale 31
python3 "$REPO/scripts/ofdm_forensics.py" --synth \
  --flc "$OUT/demo.flc" --out "$OUT/synth_mcs3_mrc_awgn.iq" \
  --phy ht10 --mcs 3 --snr 8 --cfo-ppm 8 --multipath 0.10 --duty 0.68 --max-packets 60 --seed 73 \
  --ant-gains 1,1,0.05,0.05 --ant-snr-off 0,0,-40,-40 --ant-phases-deg 0,90,180,270
python3 "$REPO/scripts/ofdm_forensics.py" --synth \
  --flc "$OUT/demo.flc" --out "$OUT/synth_mcs4_mrc_awgn.iq" \
  --phy ht10 --mcs 4 --snr 14 --cfo-ppm 8 --multipath 0.10 --duty 0.68 --max-packets 60 --seed 74 \
  --ant-gains 1,1,0.05,0.05 --ant-snr-off 0,0,-40,-40 --ant-phases-deg 0,90,180,270
# Equal-SNR independent-noise 2-antenna capture for the coherent MRC sensitivity proof.
python3 "$REPO/scripts/ofdm_forensics.py" --synth \
  --flc "$OUT/demo.flc" --out "$OUT/synth_mrc_awgn.iq" \
  --phy ht10 --snr 9 --cfo-ppm 8 --multipath 0.10 --duty 0.68 --max-packets 60 --seed 48 \
  --ant-gains 1,1,1,1 --ant-snr-off 0,0,0,0 --ant-phases-deg 0,90,180,270

echo "=== 5. Forensics inspect ==="
python3 "$REPO/scripts/ofdm_forensics.py" --inspect "$OUT/synth_ht10.iq"
python3 "$REPO/scripts/ofdm_forensics.py" --inspect "$OUT/synth_11a10.iq"
python3 "$REPO/scripts/ofdm_forensics.py" --inspect "$OUT/synth_ht10_mcs1.iq"
python3 "$REPO/scripts/ofdm_forensics.py" --inspect "$OUT/synth_ht10_mcs3.iq"
python3 "$REPO/scripts/ofdm_forensics.py" --inspect "$OUT/synth_ht10_mcs4.iq"
python3 "$REPO/scripts/ofdm_forensics.py" --inspect "$OUT/synth_ht10_mcs3_low.iq" | grep -E 'ant2|best_ant'
python3 "$REPO/scripts/ofdm_forensics.py" --inspect "$OUT/synth_ht10_mcs4_low.iq" | grep -E 'ant2|best_ant'

echo "=== 6. End-to-end ASan/UBSan decode (100% fcs_ok, single + auto diversity) ==="
for spec in "$OUT/synth_ht10.iq:140" "$OUT/synth_11a10.iq:140" "$OUT/synth_ht10_mcs1.iq:60" \
            "$OUT/synth_ht10_mcs3.iq:80" "$OUT/synth_ht10_mcs4.iq:80" \
            "$OUT/synth_ht10_mcs3_low.iq:60" "$OUT/synth_ht10_mcs4_low.iq:60"; do
  iq="${spec%:*}"; want="${spec##*:}"
  out=$("$OUT/falcon_ofdm_bench_san" "$iq" --phy auto --ant best --threads 1)
  echo "$out"
  echo "$out" | grep -q "fcs_ok=${want} " || { echo "ERROR: $iq best fcs_ok != $want" >&2; exit 1; }
  out=$("$OUT/falcon_ofdm_bench_san" "$iq" --phy auto --ant auto --threads 1)
  echo "$out"
  echo "$out" | grep -q "fcs_ok=${want} " || { echo "ERROR: $iq auto fcs_ok != $want" >&2; exit 1; }
done

echo "=== 6b. -545 kHz Sparrow2 LO offset alias test & falcon_rx sparrow2_sdr end-to-end ==="
python3 "$REPO/scripts/ofdm_forensics.py" --synth \
  --flc "$OUT/demo.flc" --out "$OUT/synth_ht10_cfo545.iq" \
  --phy ht10 --snr 24 --cfo-ppm -94.865 --multipath 0.05 --duty 0.68 --max-packets 30 --seed 44
out=$("$OUT/falcon_ofdm_bench_san" "$OUT/synth_ht10_cfo545.iq" --phy auto --ant best --threads 1)
echo "$out"
echo "$out" | grep -q "fcs_ok=30 " || { echo "ERROR: cfo545 fcs_ok != 30" >&2; exit 1; }
out=$("$OUT/falcon_ofdm_bench_san" "$OUT/synth_ht10_cfo545.iq" --phy auto --ant auto --threads 1)
echo "$out"
echo "$out" | grep -q "fcs_ok=30 " || { echo "ERROR: cfo545 auto fcs_ok != 30" >&2; exit 1; }
"$OUT/falcon_rx_host" -t sparrow2_sdr -f "$OUT/synth_ht10.iq" -N -l -

echo "=== 7. Host -O3 throughput benchmarks (1T & 2T) ==="
"$OUT/falcon_ofdm_bench" "$OUT/synth_ht10.iq" --phy auto --ant best --threads 1 --max-speed --iters 4
"$OUT/falcon_ofdm_bench" "$OUT/synth_ht10.iq" --phy auto --ant best --threads 2 --max-speed --iters 4
"$OUT/falcon_ofdm_bench" "$OUT/synth_11a10.iq" --phy auto --ant best --threads 1 --max-speed --iters 4
"$OUT/falcon_ofdm_bench" "$OUT/synth_11a10.iq" --phy auto --ant best --threads 2 --max-speed --iters 4
echo "=== 7a. 16-QAM MCS3 (6.2 Mbps target) / MCS4 (8.4 Mbps target) 1T & 3T speed ==="
mcs3_1t=$("$OUT/falcon_ofdm_bench" "$OUT/synth_ht10_mcs3.iq" --phy auto --ant best --threads 1 --max-speed --iters 8)
mcs3_3t=$("$OUT/falcon_ofdm_bench" "$OUT/synth_ht10_mcs3.iq" --phy auto --ant best --threads 3 --max-speed --iters 8)
mcs4_1t=$("$OUT/falcon_ofdm_bench" "$OUT/synth_ht10_mcs4.iq" --phy auto --ant best --threads 1 --max-speed --iters 8)
mcs4_3t=$("$OUT/falcon_ofdm_bench" "$OUT/synth_ht10_mcs4.iq" --phy auto --ant best --threads 3 --max-speed --iters 8)
echo "$mcs3_1t" | grep -E '^PERF|^PHY'
echo "$mcs3_3t" | grep -E '^PERF|^PHY'
echo "$mcs4_1t" | grep -E '^PERF|^PHY'
echo "$mcs4_3t" | grep -E '^PERF|^PHY'
python3 - "$mcs3_3t" "$mcs4_3t" "$OUT/falcon_ofdm_bench" <<'PY'
import os, re, sys
def g(s, k):
    m = re.search(k + r"=([0-9.]+)", s)
    return float(m.group(1)) if m else 0.0
def gi(s, k):
    m = re.search(k + r"=(\d+)", s)
    return int(m.group(1)) if m else -1
def truthy(name):
    return os.environ.get(name, "").strip().lower() in ("1", "true", "yes", "on")
bench_bin = sys.argv[3]
instrumented = False
try:
    with open(bench_bin, "rb") as f:
        blob = f.read()
    instrumented = (b"__asan_init" in blob) or (b"__ubsan_handle" in blob)
except OSError:
    pass
slow_ok = (truthy("CI") or truthy("GITHUB_ACTIONS") or
           bool(os.environ.get("ASAN_OPTIONS")) or bool(os.environ.get("UBSAN_OPTIONS")) or
           instrumented)
for name, s, mbps in (("MCS3", sys.argv[1], 6.2), ("MCS4", sys.argv[2], 8.4)):
    sp = g(s, "speedup")
    cpu = g(s, "cpu")
    bursts = g(s, "bursts")  # 8 iterations of the 80-packet capture
    fcs_ok = gi(s, "fcs_ok")
    fcs_bad = gi(s, "fcs_bad")
    functional_ok = int(bursts) > 0 and fcs_ok == int(bursts) and fcs_bad == 0
    # packets/sec at the target payload rate (each 5-subblock air packet = 1280 B = 10.24 kbit)
    pps = mbps * 1e6 / (1280.0 * 8.0)
    load_1c = pps * (cpu / bursts) if bursts > 0 else 0.0  # CPU-seconds per signal second
    print(f"[{name}-SPEED] target {mbps:.1f} Mbps -> {pps:.0f} air bursts/s | 3T host speedup={sp:.2f}x RT | "
          f"host 1-core-equiv load at target={load_1c*100:.1f}% ({load_1c/3.0*100:.1f}% of 3T capacity) | "
          f"functional fcs_ok={fcs_ok} fcs_bad={fcs_bad} bursts={int(bursts)}")
    if not functional_ok:
        print(f"ERROR: {name} functional decode/CRC check failed "
              f"(bursts={int(bursts)} fcs_ok={fcs_ok} fcs_bad={fcs_bad})", file=sys.stderr)
        sys.exit(1)
    if sp < 1.0:
        if slow_ok:
            print(f"[WARN] {name} 3T speedup below 1.0x real time in CI/sanitizer environment; "
                  "functional decode/CRC passed, not failing build")
        else:
            print(f"ERROR: {name} 3T speedup below 1.0x real time", file=sys.stderr)
            sys.exit(1)
PY
echo "=== 7a2. 2-antenna Coherent MRC SNR gain on 16-QAM MCS3 & MCS4 ==="
for spec in "$OUT/synth_mcs3_mrc_awgn.iq:3" "$OUT/synth_mcs4_mrc_awgn.iq:4"; do
  iq="${spec%:*}"; m="${spec##*:}"
  s=$("$OUT/falcon_ofdm_bench" "$iq" --ant 0 --threads 1)
  p=$("$OUT/falcon_ofdm_bench" "$iq" --ant-pair 0,1 --threads 1)
  echo "$s" | grep '^PHY'
  echo "$p" | grep '^PHY'
  python3 - "$s" "$p" "$m" <<'PY'
import re, sys
s, p, m = sys.argv[1:4]
sf = int(re.search(r"fcs_ok=(\d+)", s).group(1))
mf = int(re.search(r"fcs_ok=(\d+)", p).group(1))
mrc_retry = int(re.search(r"mrc_retry=(\d+)", p).group(1))
mrc_ok = int(re.search(r"mrc_ok=(\d+)", p).group(1))
print(f"[MCS{m}-MRC] single fcs_ok={sf} | 2-ant MRC fcs_ok={mf} mrc_retry={mrc_retry} mrc_ok={mrc_ok}")
if not (mf > sf and mrc_ok > 0 and mrc_retry >= mrc_ok):
    print(f"ERROR: MCS{m} coherent 2-antenna MRC did not show the required sensitivity gain", file=sys.stderr)
    sys.exit(1)
PY
done

echo "=== 7b. Coherent 2-antenna MRC AWGN + multipath sensitivity proof (equal antennas) ==="
single_out=$("$OUT/falcon_ofdm_bench" "$OUT/synth_mrc_awgn.iq" --ant 0 --threads 1)
mrc_out=$("$OUT/falcon_ofdm_bench" "$OUT/synth_mrc_awgn.iq" --ant-pair 0,1 --threads 1)
echo "$single_out"
echo "$mrc_out"
python3 - "$single_out" "$mrc_out" <<'PY'
import re, sys
single, mrc = sys.argv[1], sys.argv[2]
sf = int(re.search(r"fcs_ok=(\d+)", single).group(1))
mf = int(re.search(r"fcs_ok=(\d+)", mrc).group(1))
mok = int(re.search(r"mrc_ok=(\d+)", mrc).group(1))
print(f"[MRC] single fcs_ok={sf} | 2-ant MRC fcs_ok={mf} (mrc_ok={mok})")
if mf < sf + 20 or mf < 35 or mok == 0:
    print("ERROR: coherent 2-antenna MRC did not show the required sensitivity gain", file=sys.stderr)
    sys.exit(1)
PY

echo "=== 7c. Clean-capture CPU overhead (primary fast path, zero retries) ==="
clean_single=$("$OUT/falcon_ofdm_bench" "$OUT/synth_ht10.iq" --ant 0 --threads 1 --iters 8)
clean_auto=$("$OUT/falcon_ofdm_bench" "$OUT/synth_ht10.iq" --ant auto --threads 1 --iters 8)
python3 - "$clean_single" "$clean_auto" <<'PY'
import re, sys
s, a = sys.argv[1], sys.argv[2]
def cpu(x): return float(re.search(r"cpu=([0-9.]+) s", x).group(1))
sc, ac = cpu(s), cpu(a)
over = (ac - sc) / sc if sc > 0 else 1.0
print(f"[MRC-CPU] clean single cpu={sc:.3f}s auto cpu={ac:.3f}s overhead={over*100:.2f}%")
if over >= 0.04:
    print("ERROR: diversity/MRC clean-capture CPU overhead >= 4%", file=sys.stderr)
    sys.exit(1)
PY

echo "=== 7d. Test C: MCS1 squelch/MRC sensitivity + non-Falcon/no spurious mrc_retry ==="
python3 "$REPO/scripts/ofdm_forensics.py" --synth \
  --flc "$OUT/demo.flc" --out "$OUT/synth_mcs1_snr10.iq" \
  --phy ht10 --mcs 1 --snr 10 --cfo-ppm 8 --multipath 0.05 --duty 0.68 --max-packets 60 --seed 45
python3 "$REPO/scripts/ofdm_forensics.py" --synth \
  --flc "$OUT/demo.flc" --out "$OUT/synth_mcs1_snr8.iq" \
  --phy ht10 --mcs 1 --snr 8 --cfo-ppm 8 --multipath 0.05 --duty 0.68 --max-packets 60 --seed 45
python3 "$REPO/scripts/ofdm_forensics.py" --synth \
  --flc "$OUT/demo.flc" --out "$OUT/synth_nonfalcon.iq" \
  --phy ht10 --snr 22 --cfo-ppm 8 --multipath 0.10 --duty 0.68 --max-packets 30 --seed 46 \
  --mac-sa 02:11:22:33:44:55
mcs10_single=$("$OUT/falcon_ofdm_bench" "$OUT/synth_mcs1_snr10.iq" --ant 0 --threads 1)
mcs10_mrc=$("$OUT/falcon_ofdm_bench" "$OUT/synth_mcs1_snr10.iq" --ant-pair 0,1 --threads 1)
mcs8_single=$("$OUT/falcon_ofdm_bench" "$OUT/synth_mcs1_snr8.iq" --ant 0 --threads 1)
mcs8_mrc=$("$OUT/falcon_ofdm_bench" "$OUT/synth_mcs1_snr8.iq" --ant-pair 0,1 --threads 1)
nonfalcon=$("$OUT/falcon_ofdm_bench" "$OUT/synth_nonfalcon.iq" --ant-pair 0,1 --threads 1)
echo "$mcs10_single"
echo "$mcs10_mrc"
echo "$mcs8_single"
echo "$mcs8_mrc"
echo "$nonfalcon"
python3 - "$mcs10_single" "$mcs10_mrc" "$mcs8_single" "$mcs8_mrc" "$nonfalcon" <<'PY'
import re, sys
def f(s, k):
    m = re.search(k + r"=(\d+)", s)
    return int(m.group(1)) if m else -1
s10, m10, s8, m8, nf = sys.argv[1:6]
checks = [
    f(s10, "fcs_ok") == 60 and f(s10, "fcs_bad") == 0,
    f(s10, "mrc_retry") == 0,
    f(m10, "fcs_ok") == 60 and f(m10, "mrc_retry") == f(m10, "mrc_ok") and f(m10, "mrc_ok") > 0,
    f(m8, "fcs_ok") > f(s8, "fcs_ok"),
    f(m8, "mrc_retry") == f(m8, "mrc_ok") and f(m8, "mrc_ok") > 0,
    f(nf, "mac_drop") == 30 and f(nf, "mac_ok") == 0 and f(nf, "svc_bad") == 0
    and f(nf, "ant_retry") == 0 and f(nf, "mrc_retry") == 0,
]
print(f"[MCS1-MRC] snr10 single fcs_ok={f(s10, 'fcs_ok')} mrc_retry={f(s10, 'mrc_retry')} | "
      f"pair fcs_ok={f(m10, 'fcs_ok')} mrc_retry={f(m10, 'mrc_retry')} mrc_ok={f(m10, 'mrc_ok')}")
print(f"[MCS1-MRC] snr8 single fcs_ok={f(s8, 'fcs_ok')} | pair fcs_ok={f(m8, 'fcs_ok')} "
      f"mrc_retry={f(m8, 'mrc_retry')} mrc_ok={f(m8, 'mrc_ok')}")
print(f"[NON-FALCON] mac_drop={f(nf, 'mac_drop')} mac_ok={f(nf, 'mac_ok')} "
      f"ant_retry={f(nf, 'ant_retry')} mrc_retry={f(nf, 'mrc_retry')} svc_bad={f(nf, 'svc_bad')}")
if not all(checks):
    print(f"ERROR: Test C failed checks={checks}", file=sys.stderr)
    sys.exit(1)
print("[PASS] Test C: MCS1 10 dB single 60/60 (no truncation), MRC retry==ok, "
      "non-Falcon mac_drop 30/30 + 0 ant/mrc retry")
PY

echo "=== 8. Retry-only 2nd-antenna diversity proof (real captures) ==="
for spec in "$OUT/mario_g3sdr_g0.iq:2" "$OUT/mario_5600_g0.iq:2"; do
  iq="${spec%:*}"; base_ant="${spec##*:}"
  if [ ! -f "$iq" ]; then
    echo "[SKIP] $iq not present"
    continue
  fi
  base=$("$OUT/falcon_ofdm_bench" "$iq" --ant "$base_ant" --threads 1 --iters 4)
  auto=$("$OUT/falcon_ofdm_bench" "$iq" --ant auto --threads 1 --iters 4)
  echo "--- $iq (baseline --ant $base_ant vs --ant auto) ---"
  echo "$base"
  echo "$auto"
  python3 - "$base" "$auto" <<'PY'
import re, sys
base, auto = sys.argv[1], sys.argv[2]
def parse(s):
    fcs = int(re.search(r"fcs_ok=(\d+)", s).group(1))
    cpu = float(re.search(r"cpu=([0-9.]+) s", s).group(1))
    return fcs, cpu
b_fcs, b_cpu = parse(base)
a_fcs, a_cpu = parse(auto)
overhead = (a_cpu - b_cpu) / b_cpu if b_cpu > 0 else 1.0
print(f"[DIV] baseline fcs_ok={b_fcs} cpu={b_cpu:.3f}s | auto fcs_ok={a_fcs} cpu={a_cpu:.3f}s | overhead={overhead*100:.2f}%")
if not (a_fcs > b_fcs):
    print("ERROR: diversity auto fcs_ok did not improve over baseline", file=sys.stderr)
    sys.exit(1)
if overhead >= 0.05:
    print("ERROR: diversity CPU overhead >= 5%", file=sys.stderr)
    sys.exit(1)
PY
done

echo "=== 8b. Real .iq additive-AWGN MRC sweep (3..12 dB) ==="
found_real=0
tot_single=0
tot_mrc=0
for iq in "$OUT/mario_5600_g0.iq" "$OUT/mario_g3sdr_g0.iq"; do
  if [ ! -f "$iq" ]; then
    echo "[SKIP] $iq not present"
    continue
  fi
  found_real=1
  for snr in 3 6 9 12; do
    single_out=$("$OUT/falcon_ofdm_bench" "$iq" --ant 2 --threads 1 --add-noise-snr "$snr")
    mrc_out=$("$OUT/falcon_ofdm_bench" "$iq" --ant-pair 2,1 --threads 1 --add-noise-snr "$snr")
    sf=$(echo "$single_out" | sed -n 's/.*fcs_ok=\([0-9]*\).*/\1/p')
    mf=$(echo "$mrc_out" | sed -n 's/.*fcs_ok=\([0-9]*\).*/\1/p')
    echo "[AWGN] $(basename "$iq") +noise@${snr}dB: single fcs_ok=$sf | pair 2,1 MRC fcs_ok=$mf"
    tot_single=$((tot_single + sf))
    tot_mrc=$((tot_mrc + mf))
  done
done
if [ "$found_real" -eq 1 ]; then
  echo "[AWGN] sweep totals: single=$tot_single MRC=$tot_mrc"
  if [ "$tot_mrc" -le "$tot_single" ]; then
    echo "ERROR: real-capture AWGN sweep shows no MRC sensitivity win" >&2
    exit 1
  fi
fi

echo "=== 9. PA-compressed (+/-15% LTF/data offset) MCS3 & MCS4 + 78% duty squelch ==="
python3 "$REPO/scripts/ofdm_forensics.py" --synth \
  --flc "$OUT/demo.flc" --out "$OUT/synth_mcs3_pa_p15.iq" \
  --phy ht10 --mcs 3 --snr 28 --cfo-ppm 8 --multipath 0.08 --duty 0.68 \
  --pa-compress 0.65 --data-gain 1.15 --max-packets 60 --seed 83
python3 "$REPO/scripts/ofdm_forensics.py" --synth \
  --flc "$OUT/demo.flc" --out "$OUT/synth_mcs4_pa_m15.iq" \
  --phy ht10 --mcs 4 --snr 30 --cfo-ppm 8 --multipath 0.08 --duty 0.68 \
  --pa-compress 0.35 --data-gain 0.85 --max-packets 60 --seed 84
python3 "$REPO/scripts/ofdm_forensics.py" --synth \
  --flc "$OUT/demo.flc" --out "$OUT/synth_mcs3_duty78.iq" \
  --phy ht10 --mcs 3 --snr 26 --cfo-ppm 8 --multipath 0.08 --duty 0.78 \
  --max-packets 60 --seed 93
python3 "$REPO/scripts/ofdm_forensics.py" --synth \
  --flc "$OUT/demo.flc" --out "$OUT/synth_mcs4_duty78.iq" \
  --phy ht10 --mcs 4 --snr 28 --cfo-ppm 8 --multipath 0.08 --duty 0.78 \
  --max-packets 60 --seed 94

for spec in "$OUT/synth_mcs3_pa_p15.iq:54" "$OUT/synth_mcs4_pa_m15.iq:54"; do
  iq="${spec%:*}"; min_ok="${spec##*:}"
  out=$("$OUT/falcon_ofdm_bench_san" "$iq" --phy auto --ant best --threads 1)
  echo "$out" | grep -E '^PHY'
  got=$(echo "$out" | sed -n 's/.*fcs_ok=\([0-9]*\).*/\1/p')
  if [ "${got:-0}" -lt "$min_ok" ]; then
    echo "ERROR: $iq fcs_ok=$got < $min_ok" >&2
    exit 1
  fi
  echo "[PASS] PA+offset $(basename "$iq"): fcs_ok=$got/60 (>= $min_ok)"
done

for iq in "$OUT/synth_mcs3_duty78.iq" "$OUT/synth_mcs4_duty78.iq"; do
  out=$("$OUT/falcon_ofdm_bench_san" "$iq" --phy auto --ant best --threads 1)
  echo "$out" | grep -E '^PHY'
  echo "$out" | grep -q "bursts=60 ovf=0 " || { echo "ERROR: $iq burst separation failed" >&2; exit 1; }
  echo "$out" | grep -q "fcs_ok=60 " || { echo "ERROR: $iq duty78 fcs_ok != 60" >&2; exit 1; }
  echo "[PASS] duty=78% $(basename "$iq"): bursts=60 ovf=0 fcs_ok=60/60"
done
