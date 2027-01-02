#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""
build_fw.py — Build RX-only Sparrow2 firmware & Stage 1 CEVA-XC DSP images.

Uses Android NDK LLVM (clang, ld.lld, llvm-objcopy) + stdlib Python 3.14 (dsp/build_falcon_dsp.py).
Builds:
  - assets/dsp_boot.bin        (<= 1024 B)
  - assets/dsp_falcon_s1.bin   (<= 262144 B)
  - build/fw/l1c_falcon.bin    (<= 65536 B, G3 zv902, soft-float M7)
  - build/fw/l1c_falcon_n3.bin (<= 65536 B, N3 zv300 compile seam dry-run)
  - build/fw/ap_falcon.bin     (<= 196608 B, hard-float FPv5-SP M7; packaged via mod.json build.images)
"""
from __future__ import annotations

import os
from pathlib import Path
import struct
import subprocess
import sys

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
BUILD_FW = REPO / "build" / "fw"
ASSETS = REPO / "assets"


def find_ndk_bin() -> Path:
    candidates = []
    env_ndk = os.environ.get("ANDROID_NDK_HOME")
    if env_ndk:
        candidates.append(Path(env_ndk))
    sdk_ndk = Path.home() / "Android" / "Sdk" / "ndk"
    if sdk_ndk.is_dir():
        candidates.extend(sorted(sdk_ndk.iterdir(), reverse=True))
    for ndk in candidates:
        b = ndk / "toolchains" / "llvm" / "prebuilt" / "linux-x86_64" / "bin"
        if (b / "clang").is_file() and (b / "ld.lld").is_file() and (b / "llvm-objcopy").is_file():
            return b
    raise RuntimeError("Android NDK LLVM toolchain not found (set ANDROID_NDK_HOME)")


def run(cmd: list[str]) -> None:
    res = subprocess.run(cmd, check=False)
    if res.returncode != 0:
        raise RuntimeError(f"Command failed ({res.returncode}): {' '.join(cmd)}")


def check_vtor(bin_path: Path, expect_sp: int, expect_vtor_lo: int, expect_vtor_hi: int, max_bytes: int) -> int:
    data = bin_path.read_bytes()
    if len(data) == 0 or len(data) > max_bytes:
        raise RuntimeError(f"{bin_path.name}: size {len(data)} outside (0, {max_bytes}]")
    sp, pc = struct.unpack_from("<II", data, 0)
    if expect_sp and sp != expect_sp:
        raise RuntimeError(f"{bin_path.name}: SP {sp:#010x} != {expect_sp:#010x}")
    if not (expect_vtor_lo <= (pc & ~1) < expect_vtor_hi) or (pc & 1) == 0:
        raise RuntimeError(f"{bin_path.name}: invalid Reset_Handler PC {pc:#010x}")
    return len(data)


def compile_m7(
    ndk_bin: Path,
    src: Path,
    ld: Path,
    out_prefix: Path,
    extra_cflags: list[str],
    max_bytes: int,
    expect_sp: int,
    vtor_lo: int,
    vtor_hi: int,
) -> int:
    obj = out_prefix.with_suffix(".o")
    elf = out_prefix.with_suffix(".elf")
    binp = out_prefix.with_suffix(".bin")
    cc = str(ndk_bin / "clang")
    lld = str(ndk_bin / "ld.lld")
    objcopy = str(ndk_bin / "llvm-objcopy")
    cflags = [
        "--target=armv7em-none-eabi",
        "-mcpu=cortex-m7",
        "-mthumb",
        "-ffreestanding",
        "-fno-builtin",
        "-std=gnu11",
        "-Wall",
        "-Wextra",
        "-Werror",
        "-Wno-unused-function",
        "-I" + str(HERE),
        "-I" + str(REPO / "src"),
        *extra_cflags,
    ]
    run([cc, *cflags, "-c", "-o", str(obj), str(src)])
    run([lld, "-T", str(ld), "-o", str(elf), str(obj)])
    run([objcopy, "-O", "binary", str(elf), str(binp)])
    return check_vtor(binp, expect_sp, vtor_lo, vtor_hi, max_bytes)


def main() -> int:
    BUILD_FW.mkdir(parents=True, exist_ok=True)
    ASSETS.mkdir(parents=True, exist_ok=True)
    ndk_bin = find_ndk_bin()

    # 1. Build Stage 1 DSP image
    run([sys.executable, str(REPO / "dsp" / "build_falcon_dsp.py"),
         "-o", str(ASSETS / "dsp_falcon_s1.bin"),
         "--boot-out", str(ASSETS / "dsp_boot.bin")])

    # 2. Build G3 L1C (soft-float)
    l1c_sz = compile_m7(
        ndk_bin,
        HERE / "l1c_falcon.c",
        HERE / "l1c_falcon.ld",
        BUILD_FW / "l1c_falcon",
        ["-mfloat-abi=soft", "-O2"],
        max_bytes=65536,
        expect_sp=0x2006F000,
        vtor_lo=0x00000000,
        vtor_hi=0x0004C800,
    )

    # 3. Build N3 L1C dry-run seam check (-DS2_BOARD_N3)
    l1c_n3_sz = compile_m7(
        ndk_bin,
        HERE / "l1c_falcon.c",
        HERE / "l1c_falcon.ld",
        BUILD_FW / "l1c_falcon_n3",
        ["-mfloat-abi=soft", "-O2", "-DS2_BOARD_N3"],
        max_bytes=65536,
        expect_sp=0x2006F000,
        vtor_lo=0x00000000,
        vtor_hi=0x0004C800,
    )

    # 4. Build AP (hard-float FPv5-SP)
    ap_sz = compile_m7(
        ndk_bin,
        HERE / "ap_falcon.c",
        HERE / "ap_falcon.ld",
        BUILD_FW / "ap_falcon",
        ["-mfloat-abi=hard", "-mfpu=fpv5-sp-d16", "-O3"],
        max_bytes=196608,
        expect_sp=0x2006E500,
        vtor_lo=0x00000400,
        vtor_hi=0x00057000,
    )
    print(f"=== Falcon RX-Only Firmware Sizes ===")
    print(f"  dsp_boot.bin      : {(ASSETS / 'dsp_boot.bin').stat().st_size:6d} B /   1024 B max")
    print(f"  dsp_falcon_s1.bin : {(ASSETS / 'dsp_falcon_s1.bin').stat().st_size:6d} B / 262144 B max")
    print(f"  l1c_falcon.bin    : {l1c_sz:6d} B /  65536 B max (G3 zv902)")
    print(f"  l1c_falcon_n3.bin : {l1c_n3_sz:6d} B /  65536 B max (N3 zv300 dry-run)")
    print(f"  ap_falcon.bin     : {ap_sz:6d} B / 196608 B max (FPv5-SP hard-float)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
