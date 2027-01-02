#!/usr/bin/env python3
"""Extract a compact IDR-aligned demo snippet from a Falcon FLC2 capture.

The output is a valid FLC2 v1 container (same frozen layout as the input) that starts on an
H.265 IDR picture boundary and ends right before a later IDR picture, so falcon_rx can loop
it forever (EOF -> BOF) without waiting for a keyframe. Timestamps are rebased to 0 ms.

Usage:
  scripts/make_demo_flc.py <golden.flc> <demo.flc> [--target-ms 2000] [--max-bytes 1572864]
"""
import argparse
import os
import struct
import sys

SUBBLOCK = 256
HDR = 12
PAYLOAD = 242
FLAG_IDR = 0x02
FLAG_SOF = 0x04


def crc16_ccitt(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def parse_flc(path):
    with open(path, "rb") as f:
        raw = f.read()
    if len(raw) < 16 or raw[:4] != b"FLC2":
        raise ValueError(f"{path}: not an FLC2 capture")
    version, _reserved, count, _reserved2 = struct.unpack(">HHII", raw[4:16])
    if version != 1:
        raise ValueError(f"{path}: unsupported FLC2 version {version}")
    off = 16
    records = []
    for i in range(count):
        if off + 8 > len(raw):
            raise ValueError(f"{path}: truncated record header at record {i}")
        length, ts = struct.unpack(">II", raw[off:off + 8])
        off += 8
        if length == 0 or off + length > len(raw):
            raise ValueError(f"{path}: bad record length {length} at record {i}")
        records.append((ts, raw[off:off + length]))
        off += length
    if off != len(raw):
        raise ValueError(f"{path}: {len(raw) - off} trailing bytes after {count} records")
    return records


def sbi_info(sb):
    if len(sb) < SUBBLOCK:
        return None
    if (sb[0] << 8 | sb[1]) != 0xFA1C or (sb[2] >> 4) != 2:
        return None
    stream, block_id = sb[3], int.from_bytes(sb[4:8], "big")
    sub_idx, k, n, valid_len = sb[8], sb[9], sb[10], sb[11]
    if k == 0 or n < k or k > 32 or n > 64 or sub_idx >= n or valid_len > PAYLOAD:
        return None
    if crc16_ccitt(sb[:HDR + PAYLOAD]) != (sb[HDR + PAYLOAD] << 8 | sb[HDR + PAYLOAD + 1]):
        return None
    return stream, block_id, sub_idx, sb[2] & 0x0F


def record_subblocks(payload):
    for off in range(0, len(payload) - (len(payload) % SUBBLOCK), SUBBLOCK):
        yield sbi_info(payload[off:off + SUBBLOCK])


def write_flc(path, records):
    header = b"FLC2" + struct.pack(">HHII", 1, 0, len(records), 0)
    with open(path, "wb") as f:
        f.write(header)
        for ts, payload in records:
            f.write(struct.pack(">II", len(payload), ts))
            f.write(payload)


def main():
    ap = argparse.ArgumentParser(description="Make an IDR-aligned loopable demo .flc")
    ap.add_argument("source")
    ap.add_argument("output")
    ap.add_argument("--target-ms", type=int, default=2000)
    ap.add_argument("--max-bytes", type=int, default=1572864, help="default 1.5 MiB")
    args = ap.parse_args()

    try:
        records = parse_flc(args.source)
    except (OSError, ValueError) as exc:
        print(f"make_demo_flc: {exc}", file=sys.stderr)
        return 2
    if not records:
        print("make_demo_flc: source capture is empty", file=sys.stderr)
        return 2

    # First slice (sub_idx 0, SOF + IDR) of every IDR access unit, grouped into pictures.
    slice_starts = []
    for ri, (ts, payload) in enumerate(records):
        for info in record_subblocks(payload):
            if info is None:
                continue
            stream, block_id, sub_idx, flags = info
            if stream == 0 and sub_idx == 0 and (flags & FLAG_IDR) and (flags & FLAG_SOF):
                slice_starts.append((ri, ts, block_id))
                break
    clusters = []
    for start in slice_starts:
        if clusters:
            prev = clusters[-1][-1]
            if start[1] - prev[1] <= 20 and 0 <= start[2] - prev[2] < 32:
                clusters[-1].append(start)
                continue
        clusters.append([start])
    if len(clusters) < 2:
        print("make_demo_flc: need at least two IDR pictures to cut an IDR-aligned span", file=sys.stderr)
        return 2

    boundaries = [c[0][0] for c in clusters]
    prefix = [0]
    for _ts, payload in records:
        prefix.append(prefix[-1] + len(payload) + 8)
    first_ts = clusters[0][0][1]

    best = None
    for i in range(len(clusters)):
        for j in range(i + 1, len(clusters)):
            nbytes = (prefix[boundaries[j]] - prefix[boundaries[i]]) + 16
            if nbytes > args.max_bytes:
                break
            duration = clusters[j][0][1] - clusters[i][0][1]
            score = (abs(duration - args.target_ms), nbytes)
            if best is None or score < best[0]:
                best = (score, i, j, duration, nbytes)
    if best is None:
        print(f"make_demo_flc: no IDR-aligned span fits --max-bytes {args.max_bytes}", file=sys.stderr)
        return 2
    _score, i, j, duration, nbytes = best
    start, end = boundaries[i], boundaries[j]
    ts0 = records[start][0]
    snippet = []
    last_ts = 0
    for ts, payload in records[start:end]:
        new_ts = max(0, ts - ts0)
        if new_ts < last_ts:
            new_ts = last_ts
        last_ts = new_ts
        snippet.append((new_ts, payload))

    # Verify the cut starts on an IDR slice with VPS+SPS+PPS+IDR in the first video block stream.
    first_info = None
    for info in record_subblocks(snippet[0][1]):
        if info is not None and info[0] == 0 and (info[3] & FLAG_IDR) and (info[3] & FLAG_SOF):
            first_info = info
            break
    if first_info is None:
        print("make_demo_flc: internal error: snippet does not start on an IDR slice", file=sys.stderr)
        return 2

    # Inspect the first video slice payload bytes for Annex-B VPS(32), SPS(33), PPS(34), IDR(19/20).
    nal_types = set()
    first_video = bytearray()
    first_idr_id = first_info[1]
    seen_chunks = {}
    for _ts, payload in snippet:
        for off in range(0, len(payload) - (len(payload) % SUBBLOCK), SUBBLOCK):
            sb = payload[off:off + SUBBLOCK]
            info = sbi_info(sb)
            if info is None or info[0] != 0:
                continue
            _st, bid, sidx, _fl = info
            if bid == first_idr_id and sidx not in seen_chunks:
                vlen = sb[11]
                seen_chunks[sidx] = sb[HDR:HDR + vlen]
                if len(seen_chunks) == sb[9]:
                    for idx in range(sb[9]):
                        first_video.extend(seen_chunks[idx])
                    break
        if first_video:
            break
    buf = bytes(first_video)
    pos = 0
    while pos + 4 < len(buf):
        sc = 0
        if buf[pos:pos + 3] == b"\x00\x00\x01":
            sc = 3
        elif buf[pos:pos + 4] == b"\x00\x00\x00\x01":
            sc = 4
        if sc:
            ns = pos + sc
            if ns < len(buf):
                nal_types.add((buf[ns] >> 1) & 0x3F)
            pos = ns + 1
        else:
            pos += 1
    has_ps = all(t in nal_types for t in (32, 33, 34))
    has_idr_nal = (19 in nal_types or 20 in nal_types)
    if not (has_ps and has_idr_nal):
        print(f"make_demo_flc: WARNING first IDR block missing VPS/SPS/PPS/IDR NALs (found {sorted(nal_types)}); "
              "verify full first AU in falcon_host_tests", file=sys.stderr)

    tlm = 0
    for _ts, payload in snippet:
        for info in record_subblocks(payload):
            if info is not None and (info[0] == 1 or (info[3] & 0x01)):
                tlm += 1
                break

    out_dir = os.path.dirname(os.path.abspath(args.output))
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
    write_flc(args.output, snippet)
    total = os.path.getsize(args.output)
    if total > args.max_bytes:
        print("make_demo_flc: output exceeded byte limit", file=sys.stderr)
        return 2
    print(f"[demo] source={args.source} output={args.output} records={len(snippet)} bytes={total} "
          f"duration_ms={duration} idr_start_block={first_info[1]} first_nals={sorted(nal_types)} "
          f"telemetry_records={tlm}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
