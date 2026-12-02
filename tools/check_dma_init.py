#!/usr/bin/env python3
"""Check the machine code of dma_region_init() in a linked CubeMX image (T13a, safety review MAJOR-1).

The ECC initialisation of the DMA region must write every 32-bit word once. At -Os the compiler
turns a plain zeroing loop into a call of memset(), which newlib-nano implements with byte
stores (strb): partial-word writes to ECC RAM. The loop therefore stores through a volatile
pointer. This gate disassembles dma_region_init() and fails unless it
  1. contains no call (bl/blx/b to a symbol) of memset / memclr / __aeabi_memset / __aeabi_memclr,
  2. contains no byte or halfword store (strb / strh, with or without .w): the function's only
     stores are the zeroing loop and full-word register writes (RCC, MPU), so any sub-word store
     means partial ECC writes,
  3. contains a 32-bit store (str / str.w) and
  4. references the region base 0x30000000 (literal pool word).
Checks 3 and 4 alone cannot tell a byte loop from a word loop (the RCC/MPU register writes and
the region-1 base compare satisfy them), so check 2 is the one that proves word stores.
"""
import argparse
import re
import subprocess
import sys


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("elf", nargs="+")
    ap.add_argument("--objdump", default="arm-none-eabi-objdump")
    args = ap.parse_args()
    rc = 0
    for elf in args.elf:
        out = subprocess.run([args.objdump, "-d", "--disassemble=dma_region_init", elf], check=True,
                             capture_output=True, text=True).stdout
        body = [ln for ln in out.splitlines() if re.match(r"\s+[0-9a-f]+:\s", ln)]
        if not body:
            print(f"error: {elf}: dma_region_init not found", file=sys.stderr)
            rc = 1
            continue
        text = "\n".join(body)
        errs = []
        if re.search(r"\b(bl|blx|b|b\.w)\s+[0-9a-f]+ <(memset|memclr|__aeabi_memset\d*|__aeabi_memclr\d*)", text):
            errs.append("calls memset/memclr (byte-wise stores, ECC partial writes)")
        if re.search(r"\tstr[bh](\.w)?\s", text):
            errs.append("has byte/halfword stores (strb/strh: partial ECC writes)")
        if not re.search(r"\tstr(\.w)?\s", text):
            errs.append("has no 32-bit str")
        if not re.search(r"\b30000000\b", text):
            errs.append("does not reference the region base 0x30000000")
        for e in errs:
            print(f"error: {elf}: dma_region_init {e}", file=sys.stderr)
        if errs:
            rc = 1
        else:
            print(f"ok: dma_region_init in {elf} has only 32-bit stores, no memset call")
    return rc


if __name__ == "__main__":
    sys.exit(main())
