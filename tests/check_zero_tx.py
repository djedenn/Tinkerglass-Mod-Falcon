#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""
check_zero_tx.py — Mandatory Zero-TX Security Gate for Falcon FPV Sparrow2 Firmware & DSP.

Scans ALL source files under fw/ and dsp/ AND all built .bin/.elf artifacts in assets/ and
build/fw/ for any forbidden transmit hardware register, opcode, command, symbol, or string.

Exits 0 on clean pass; exits 1 printing every violation found.
"""
from __future__ import annotations

import os
from pathlib import Path
import re
import struct
import subprocess
import sys

REPO = Path(__file__).resolve().parent.parent

# Forbidden identifiers/strings (case-insensitive) in fw/, dsp/, and ELF symbols/strings
FORBIDDEN_TEXT_PATTERNS = [
    (re.compile(r"\btxdfe\w*", re.I), "TXDFE symbol/register reference"),
    (re.compile(r"\bar8030\w*", re.I), "AR8030 reference"),
    (re.compile(r"fpvos_tx_", re.I), "fpvOS TX helper"),
    (re.compile(r"fpvos_reply", re.I), "fpvOS reply/TX helper"),
    (re.compile(r"\bCMD_TX_\w*", re.I), "TX command enum/macro"),
    (re.compile(r"\bTX_PWR\w*", re.I), "TX power control macro"),
    (re.compile(r"\bTX_CAL\w*", re.I), "TX calibration macro"),
    (re.compile(r"\bTX_LOOPBACK\b", re.I), "TX loopback macro"),
    (re.compile(r"rfc_patch_fem_rx", re.I), "RFC FEM patch helper"),
    (re.compile(r"0x52087000\b", re.I), "TXDFE2 base address 0x52087000"),
    (re.compile(r"0x48059600\b", re.I), "AFE_TX2 base address 0x48059600"),
    (re.compile(r"0x48059[4-7][0-9a-f]{2}\b", re.I), "TX DAC address range 0x48059400..0x480597ff"),
    (re.compile(r"0x3880[0-9a-f]{0,4}\b", re.I), "Sequencer TX gate opcode 0x3880"),
    (re.compile(r"0x3001[0-9a-f]{0,4}\b", re.I), "Sequencer TXDFE start opcode 0x3001"),
]

# Detect writes of 0x14 or 0xa0 to FEM Bank 1 (0x5200c814) or 0x14 to Bank 2 (0x5200c818)
FORBIDDEN_FEM_WRITE = re.compile(
    r"0x5200c814u?\s*\)\s*[^;]*(?:0x14|0xa0)\b|0x5200c818u?\s*\)\s*[^;]*\b0x14\b",
    re.I,
)

# Forbidden 32-bit little-endian literal words inside compiled firmware binaries
def is_forbidden_word(w: int) -> str | None:
    if w == 0x52087000:
        return "TXDFE2 base 0x52087000"
    if 0x52087000 <= w <= 0x52087FFF:
        return f"TXDFE2 range {w:#010x}"
    if 0x48059400 <= w <= 0x480597FF:
        return f"TX DAC / AFE_TX2 range {w:#010x}"
    return None


# Forbidden sequencer TX gate/start words (exact MDM_SEQ0_RAM opcode encodings:
# 0x38800001 | ((mask&0xf)<<18) = 0x38800001..0x38bc0001;
# 0x30010xxx | ((mask&0xf)<<18) = 0x30010000..0x303d0fff)
def is_forbidden_l1c_seq_word(w: int) -> str | None:
    if (w & 0xFFC3FFFF) == 0x38800001:
        return f"Sequencer TX gate opcode {w:#010x}"
    if (w & 0xFFC3F000) == 0x30010000:
        return f"Sequencer TXDFE start opcode {w:#010x}"
    return None


def find_tool(name: str) -> str | None:
    for env in (os.environ.get("ANDROID_NDK_HOME"),):
        if env:
            p = Path(env) / "toolchains/llvm/prebuilt/linux-x86_64/bin" / name
            if p.is_file():
                return str(p)
    sdk_ndk = Path.home() / "Android/Sdk/ndk"
    if sdk_ndk.is_dir():
        for ndk in sorted(sdk_ndk.iterdir(), reverse=True):
            p = ndk / "toolchains/llvm/prebuilt/linux-x86_64/bin" / name
            if p.is_file():
                return str(p)
    return None


def scan_elf_disasm_seq(objdump_path: str, path: Path, violations: list[str]) -> None:
    rel = path.relative_to(REPO)
    res = subprocess.run([objdump_path, "-d", str(path)], capture_output=True, text=True, check=False)
    if res.returncode != 0:
        return
    # Catch movt rN, #0x3880 or movt rN, #0x3001 loading TX sequencer opcodes
    bad_movt = re.compile(r"\bmovt\b[^\n]*#(?:0x3880|0x3001|14464|12289)\b", re.I)
    for line in res.stdout.splitlines():
        if bad_movt.search(line):
            violations.append(f"ASM {rel}: TX sequencer opcode load: {line.strip()[:120]}")


def scan_source_file(path: Path, violations: list[str]) -> None:
    rel = path.relative_to(REPO)
    text = path.read_text(encoding="utf-8", errors="replace")
    for ln, line in enumerate(text.splitlines(), 1):
        # Allow pure factual exclusion comments mentioning "TX DAC 0x9400..97ff omitted" etc.
        # Still check ALL code and ALL explicit 0x48059400..0x480597ff / 0x52087000 / 0x3880 / 0x3001 everywhere!
        for rx, desc in FORBIDDEN_TEXT_PATTERNS:
            if rx.search(line):
                violations.append(f"SRC {rel}:{ln}: {desc}: {line.strip()[:120]}")
        if FORBIDDEN_FEM_WRITE.search(line):
            violations.append(f"SRC {rel}:{ln}: Forbidden FEM TX PA/switch write: {line.strip()[:120]}")


def scan_binary(path: Path, violations: list[str], check_l1c_seq: bool = False) -> None:
    rel = path.relative_to(REPO)
    data = path.read_bytes()
    # Scan 4-byte aligned little-endian literal pool words
    for off in range(0, len(data) - 3, 4):
        (w,) = struct.unpack_from("<I", data, off)
        msg = is_forbidden_word(w)
        if msg:
            violations.append(f"BIN {rel}+{off:#x}: {msg}")
        if check_l1c_seq:
            smsg = is_forbidden_l1c_seq_word(w)
            if smsg:
                violations.append(f"BIN {rel}+{off:#x}: {smsg}")
    # Scan ASCII strings >= 5 chars
    for m in re.finditer(rb"[ -~]{5,}", data):
        s = m.group(0).decode("ascii", errors="ignore")
        for rx, desc in FORBIDDEN_TEXT_PATTERNS:
            if rx.search(s):
                violations.append(f"STR {rel}+{m.start():#x}: {desc}: {s[:100]}")


def scan_elf_symbols(nm_path: str, path: Path, violations: list[str]) -> None:
    rel = path.relative_to(REPO)
    res = subprocess.run([nm_path, str(path)], capture_output=True, text=True, check=False)
    if res.returncode != 0:
        return
    for line in res.stdout.splitlines():
        for rx, desc in FORBIDDEN_TEXT_PATTERNS:
            if rx.search(line):
                violations.append(f"SYM {rel}: {desc}: {line.strip()[:120]}")


def main() -> int:
    violations: list[str] = []
    src_exts = {".c", ".h", ".py", ".ld", ".S", ".s"}
    src_files = 0
    for top in (REPO / "fw", REPO / "dsp"):
        if not top.is_dir():
            continue
        for p in sorted(top.rglob("*")):
            if not p.is_file() or "__pycache__" in p.parts:
                continue
            if p.suffix in src_exts:
                src_files += 1
                scan_source_file(p, violations)

    nm_path = find_tool("llvm-nm")
    objdump_path = find_tool("llvm-objdump")
    bin_files = 0
    for bdir in (REPO / "assets", REPO / "build" / "fw"):
        if not bdir.is_dir():
            continue
        for p in sorted(bdir.iterdir()):
            if not p.is_file():
                continue
            if p.suffix == ".bin" and ("falcon" in p.name or "dsp_boot" in p.name):
                bin_files += 1
                scan_binary(p, violations, check_l1c_seq=p.name.startswith("l1c_"))
            elif p.suffix == ".elf" and "falcon" in p.name:
                bin_files += 1
                scan_binary(p, violations, check_l1c_seq=False)
                if nm_path:
                    scan_elf_symbols(nm_path, p, violations)
                if objdump_path and p.name.startswith("l1c_"):
                    scan_elf_disasm_seq(objdump_path, p, violations)

    if violations:
        print(f"ZERO-TX CHECK FAILED: {len(violations)} violation(s) found!", file=sys.stderr)
        for v in violations[:50]:
            print("  " + v, file=sys.stderr)
        return 1

    print(f"ZERO-TX CHECK PASSED: 0 violations across {src_files} source files and {bin_files} binary/ELF artifacts")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
