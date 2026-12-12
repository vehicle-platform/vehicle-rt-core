#!/usr/bin/env python3
"""Check the machine code of the boot-time RAM clears, dma_region_init() and axi_sram_init(), in a
linked CubeMX image (T13a, safety review MAJOR-1; AXI SRAM since T13c slice 2).

The ECC initialisation of the DMA region must write every 32-bit word once. At -Os the compiler
turns a plain zeroing loop into a call of memset(), which newlib-nano implements with byte
stores (strb): partial-word writes to ECC RAM. The loop therefore stores through a volatile
pointer. AXI SRAM has ECC over 64-bit words, so axi_sram_init() must store doublewords (strd). This
gate disassembles each function and fails unless it
  1. contains no call (bl/blx/b to a symbol) of memset / memclr / __aeabi_memset / __aeabi_memclr,
  2. contains no byte or halfword store (strb / strh, with or without .w): the function's only
     stores are the zeroing loop and full-word register writes (RCC, MPU), so any sub-word store
     means partial ECC writes,
  3. contains a whole-ECC-word store (str / str.w, strd for AXI SRAM) and
  4. references the region base (literal pool word).
Checks 3 and 4 alone cannot tell a byte loop from a word loop (the RCC/MPU register writes and
the region-1 base compare satisfy them), so check 2 is the one that proves word stores.
"""
import argparse
import re
import subprocess
import sys


# function, region base, the store that writes one whole ECC word, its name
CLEARS = [
    ("dma_region_init", "30000000", r"\tstr(\.w)?\s", "32-bit str"),
    ("axi_sram_init", "24000000", r"\tstrd\s", "64-bit strd"),
]


def check(objdump, elf, func, base, store, store_name):
    out = subprocess.run([objdump, "-d", f"--disassemble={func}", elf], check=True,
                         capture_output=True, text=True).stdout
    body = [ln for ln in out.splitlines() if re.match(r"\s+[0-9a-f]+:\s", ln)]
    if not body:
        return ["not found"]
    text = "\n".join(body)
    errs = []
    if re.search(r"\b(bl|blx|b|b\.w)\s+[0-9a-f]+ <(memset|memclr|__aeabi_memset\d*|__aeabi_memclr\d*)", text):
        errs.append("calls memset/memclr (byte-wise stores, ECC partial writes)")
    if re.search(r"\tstr[bh](\.w)?\s", text):
        errs.append("has byte/halfword stores (strb/strh: partial ECC writes)")
    if not re.search(store, text):
        errs.append(f"has no {store_name}")
    if not re.search(rf"\b(0x)?{base}\b", text):
        errs.append(f"does not reference the region base 0x{base}")
    return errs


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("elf", nargs="+")
    ap.add_argument("--objdump", default="arm-none-eabi-objdump")
    args = ap.parse_args()
    rc = 0
    for elf in args.elf:
        for func, base, store, store_name in CLEARS:
            errs = check(args.objdump, elf, func, base, store, store_name)
            for e in errs:
                print(f"error: {elf}: {func} {e}", file=sys.stderr)
            if errs:
                rc = 1
            else:
                print(f"ok: {func} in {elf} clears with {store_name} only, no memset call")
    return rc


if __name__ == "__main__":
    sys.exit(main())
