#!/usr/bin/env python3
"""Decode a ride log of rt-core (src/services/log_format.h, vehicle-defs D-154).

Written from the format description, not from the C code, so it also checks the documentation:
ctest runs it on a file of the C writer. Prints CSV records on stdout and a summary on stderr.
A cut file or a bad block is normal after a power loss: the block is skipped and counted.
A file that was not closed keeps its preallocated size, so the data ends at the first block that
starts with zeros (the end mark of the card port) or belongs to another session or an earlier place.

Usage: ride_log_dump.py [--summary] [--expect-clean] FILE
  --expect-clean  exit 1 unless every block is valid, in order, and the last one is flagged
"""
import argparse
import struct
import sys
import zlib

BLOCK = 4096
HEADER = struct.Struct("<4sHHIIIIIB3x")
TYPES = {1: "meta", 2: "did", 3: "derived", 4: "ride", 5: "epoch"}


def records(block, used):
    pos = HEADER.size
    end = HEADER.size + used
    while pos < end:
        rtype, length, stamp = struct.unpack_from("<BBI", block, pos)
        payload = block[pos + 6:pos + 6 + length]
        pos += 6 + length
        if rtype == 1:
            yield stamp, "meta", (payload.decode("ascii"),)
        elif rtype == 2:
            yield stamp, "did", struct.unpack("<HBf", payload)
        elif rtype == 3:
            yield stamp, "derived", struct.unpack("<HBBf", payload)
        elif rtype == 4:
            yield stamp, "ride", struct.unpack("<HBBBf", payload)
        elif rtype == 5:
            yield stamp, "epoch", struct.unpack("<HB", payload)
        # an unknown type is skipped by its length


def blocks(data):
    """(index, header fields or None, block) of every whole block; None: not a valid block."""
    for i in range(len(data) // BLOCK):
        block = data[i * BLOCK:(i + 1) * BLOCK]
        magic, hlen, used, session, seq, first_ms, dropped, table, flags = HEADER.unpack_from(block)
        if magic == bytes(4):
            return
        ok = (magic == b"RLG1" and hlen == HEADER.size and used <= BLOCK - 4 - HEADER.size
              and zlib.crc32(block[:-4]) == struct.unpack("<I", block[-4:])[0])
        yield i, {"used": used, "session": session, "seq": seq, "first_ms": first_ms, "dropped": dropped,
                  "table": table, "last": bool(flags & 1)} if ok else None, block


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("file")
    ap.add_argument("--summary", action="store_true", help="no records on stdout")
    ap.add_argument("--expect-clean", action="store_true")
    args = ap.parse_args()
    with open(args.file, "rb") as f:
        data = f.read()
    counts = dict.fromkeys(TYPES.values(), 0)
    bad, order_ok, last, dropped, session, count = 0, True, False, 0, None, 0
    for i, head, block in blocks(data):
        if head is not None:
            session = head["session"] if session is None else session
            if head["session"] != session or head["seq"] < i:
                break
        count = i + 1
        if head is None:
            bad += 1
            continue
        order_ok = order_ok and head["seq"] == i
        last, dropped = head["last"], head["dropped"]
        for stamp, name, values in records(block, head["used"]):
            counts[name] += 1
            if not args.summary:
                print(stamp, name, *values, sep=",")
    tail = len(data) % BLOCK
    unused = len(data) // BLOCK - count
    print(f"{count} blocks, {bad} bad, {tail} B cut, dropped {dropped}, "
          f"closed {last}, records {counts}, {unused} unused blocks", file=sys.stderr)
    clean = data and not bad and not tail and not unused and order_ok and last and counts["meta"] == 1 and counts["did"] > 0
    return 1 if args.expect_clean and not clean else 0


if __name__ == "__main__":
    sys.exit(main())
