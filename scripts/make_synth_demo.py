#!/usr/bin/env python3
"""Generate a synthetic FLC2 demo capture when no golden capture is available.

Creates a deterministic, loopable FLC2 v1 capture with enough IDR-aligned video
records for scripts/ofdm_forensics.py --synth and host replay tests on a fresh
CI checkout (no build/demo.flc from a golden capture).

Usage:
  scripts/make_synth_demo.py build/demo.flc [--records 160]
"""
import argparse
import os
import struct
import sys

SUBBLOCK = 256
HDR = 12
PAYLOAD = 242
MAGIC = 0xFA1C
PROTO_VER = 2
STREAM_VIDEO = 0
FLAG_IDR = 0x02
FLAG_SOF = 0x04
FLAG_EOF = 0x08


def crc16_ccitt(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


class BitWriter:
    def __init__(self):
        self.bits = []

    def put(self, value, count):
        for shift in range(count - 1, -1, -1):
            self.bits.append((value >> shift) & 1)

    def ue(self, value):
        code_num = value + 1
        nbits = code_num.bit_length()
        self.bits.extend([0] * (nbits - 1))
        self.put(code_num, nbits)

    def to_bytes(self):
        out = bytearray()
        for i in range(0, len(self.bits), 8):
            chunk = self.bits[i:i + 8]
            byte = 0
            for bit in chunk:
                byte = (byte << 1) | bit
            byte <<= 8 - len(chunk)
            out.append(byte)
        return bytes(out)


def build_sps_annexb(pic_w, pic_h):
    w = BitWriter()
    w.put(0, 4)             # vps_id
    w.put(0, 3)             # max_sub_layers_minus1
    w.put(1, 1)             # temporal_id_nesting_flag
    w.put(0, 2)             # general_profile_space
    w.put(0, 1)             # general_tier_flag
    w.put(1, 5)             # general_profile_idc = Main
    w.put(0x60000000, 32)   # compat flags
    w.put(0, 32)
    w.put(0, 16)            # constraint flags (48 bits)
    w.put(120, 8)           # level 4.0
    w.ue(0)                 # sps_id
    w.ue(1)                 # chroma_format_idc = 4:2:0
    w.ue(pic_w)
    w.ue(pic_h)
    w.put(0, 1)             # conformance_window_flag
    w.ue(0)
    w.ue(0)                 # bit_depth_luma/chroma - 8
    w.put(1, 1)             # rbsp trailing
    rbsp = w.to_bytes()

    out = bytearray(b"\x00\x00\x00\x01" + bytes([33 << 1, 0x01]))
    zeros = 0
    for byte in rbsp:
        if zeros >= 2 and byte <= 3:
            out.append(0x03)
            zeros = 0
        out.append(byte)
        zeros = zeros + 1 if byte == 0 else 0
    return bytes(out)


def build_idr_slice():
    vps = bytes([0, 0, 0, 1, (32 << 1), 1, 0xAA, 0xBB])
    pps = bytes([0, 0, 0, 1, (34 << 1), 1, 0xCC, 0xDD])
    sps = build_sps_annexb(1728, 816)
    idr = bytes([0, 0, 0, 1, (19 << 1), 1, 0x80]) + bytes([0x42]) * 60
    return vps + sps + pps + idr


def make_subblock(stream, flags, block_id, sub_idx, k, n, valid_len, payload):
    ver_flags = (PROTO_VER << 4) | (flags & 0x0F)
    hdr = struct.pack(">HBBIBBBB", MAGIC, ver_flags, stream, block_id,
                      sub_idx, k, n, valid_len)
    body = (payload[:valid_len] + bytes(PAYLOAD))[:PAYLOAD]
    crc = crc16_ccitt(hdr + body)
    subblock = hdr + body + struct.pack(">H", crc)
    assert len(subblock) == SUBBLOCK
    return subblock


def prng_fill(seed, n):
    out = bytearray()
    x = seed & 0xFFFFFFFF
    for _ in range(n):
        x ^= (x << 13) & 0xFFFFFFFF
        x ^= x >> 17
        x ^= (x << 5) & 0xFFFFFFFF
        out.append(x & 0xFF)
    return bytes(out)


def build_records(count):
    slice_payload = build_idr_slice()
    if len(slice_payload) > PAYLOAD:
        raise ValueError(f"synthetic slice too large: {len(slice_payload)}")
    # 4-subblock (1024 B) video blocks give realistic multi-symbol air packets while
    # keeping enough margin for the MCS1 retry/sensitivity checks on synthetic captures.
    k = 4
    block_len = k * PAYLOAD
    records = []
    for i in range(count):
        flags = FLAG_IDR | FLAG_SOF | FLAG_EOF
        filler = prng_fill(0xA5A50001 ^ ((i + 1) * 2654435761), block_len - len(slice_payload))
        block_payload = slice_payload + filler
        record = bytearray()
        for sub_idx in range(k):
            chunk = block_payload[sub_idx * PAYLOAD:(sub_idx + 1) * PAYLOAD]
            record += make_subblock(STREAM_VIDEO, flags, i + 1, sub_idx, k, k,
                                    len(chunk), chunk)
        records.append((i * 10, bytes(record)))
    return records


def main():
    ap = argparse.ArgumentParser(description="Generate a synthetic FLC2 demo capture")
    ap.add_argument("output")
    ap.add_argument("--records", type=int, default=160,
                    help="number of FLC2 records (default 160; >=140 for synth captures)")
    args = ap.parse_args()
    if args.records < 1:
        print("make_synth_demo: --records must be positive", file=sys.stderr)
        return 2

    records = build_records(args.records)
    out_dir = os.path.dirname(os.path.abspath(args.output))
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
    with open(args.output, "wb") as f:
        f.write(b"FLC2" + struct.pack(">HHII", 1, 0, len(records), 0))
        for ts, payload in records:
            f.write(struct.pack(">II", len(payload), ts))
            f.write(payload)
    print(f"[demo] synthetic output={args.output} records={len(records)} "
          f"bytes={os.path.getsize(args.output)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
