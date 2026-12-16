#!/usr/bin/env python3
"""Check where the vibration task (RTCORE_VIB, T88, D-156) ended up in a linked CubeMX image.

The linker fragment User/axi_sram.ld places the vibration task stack (4 KiB) right above the log task
stack, and the task's state (two feature cores, the spark core, the snapshot) in AXI SRAM, away from the
safety tasks. A renamed object file or section would let the data fall back into DTCM without a link
error (the same hazard as tools/check_log_card_layout.py).
Usage: check_vib_layout.py --nm arm-none-eabi-nm ELF...
"""
import argparse
import subprocess
import sys

AXI_START, AXI_END = 0x24000000, 0x24080000
STACK_BYTES = 0x1000
# State that must be in AXI SRAM (file-local symbols of features/vibration/vib_task.c).
IN_AXI = ["vib_cores", "vib_spark", "vib_slots", "vib_snap", "vib_feat", "vib_counters"]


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
    end = sym.get("__axi_vib_stack_end", [None])[0]
    stack = sym.get("vib_stack", [None])
    if end is None or stack != [end - STACK_BYTES]:
        errors.append(f"{elf}: vib_stack at {stack}, expected the 4 KiB below __axi_vib_stack_end ({end})")
    elif sym.get("__axi_log_stack_end", [None])[0] != stack[0]:
        errors.append(f"{elf}: vib_stack is not right above the log task stack")
    for name in IN_AXI:
        for addr in sym.get(name, [None]):
            if addr is None:
                errors.append(f"{elf}: symbol {name} missing")
            elif not AXI_START <= addr < AXI_END:
                errors.append(f"{elf}: {name} at 0x{addr:08x}, outside AXI SRAM")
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
        print(f"ok: vibration task layout in {len(args.elf)} image(s)")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
