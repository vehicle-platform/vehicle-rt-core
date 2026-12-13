#!/usr/bin/env python3
"""Check where the ride log card (RTCORE_LOG_CARD, D-154) ended up in a linked CubeMX image.

The linker fragment User/axi_sram.ld places the log task stack right above the derived task stack
and the log's buffers and state in AXI SRAM. A renamed attribute or object file would let an object
fall back into DTCM, next to the safety tasks, without a link error (safety review m6).
Usage: check_log_card_layout.py --nm arm-none-eabi-nm ELF...
"""
import argparse
import subprocess
import sys

AXI_START, AXI_END = 0x24000000, 0x24080000
# The derived task stack is the first 4 KiB of AXI SRAM, the log task stack the next 4 KiB.
LOG_STACK = 0x24001000
# State that must be in AXI SRAM: (symbol, needs 32-byte alignment for the DMA)
IN_AXI = [("log_ring", True), ("bounce", True), ("volume", False), ("file", False), ("end_mark", False),
          ("sd_stats", False), ("ring", False)]


def symbols(nm, elf):
    out = subprocess.run([nm, elf], check=True, capture_output=True, text=True).stdout
    found = {}
    for line in out.splitlines():
        p = line.split()
        if len(p) == 3:
            found.setdefault(p[2], []).append(int(p[0], 16))
    return found


def check(nm, elf):
    sym = symbols(nm, elf)
    errors = []
    if sym.get("log_stack") != [LOG_STACK]:
        errors.append(f"{elf}: log_stack at {sym.get('log_stack')}, expected 0x{LOG_STACK:08x}")
    for name, aligned in IN_AXI:
        for addr in sym.get(name, [None]):
            if addr is None:
                errors.append(f"{elf}: symbol {name} missing")
            elif not AXI_START <= addr < AXI_END:
                errors.append(f"{elf}: {name} at 0x{addr:08x}, outside AXI SRAM")
            elif aligned and addr % 32:
                errors.append(f"{elf}: {name} at 0x{addr:08x}, not on a cache line")
    return errors


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--nm", default="arm-none-eabi-nm")
    ap.add_argument("elf", nargs="+")
    args = ap.parse_args()
    errors = [e for elf in args.elf for e in check(args.nm, elf)]
    for e in errors:
        print(f"::error::{e}")
    if not errors:
        print(f"ok: log card layout in {len(args.elf)} image(s)")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
