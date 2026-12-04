#!/usr/bin/env python3
"""Fail when a linked image uses more of a memory region than its budget (T13b slice 2, T89).

Usage: check_size_budget.py [--budgets tools/size_budgets.json] [--readelf arm-none-eabi-readelf] ELF...

The usage is taken from the ELF program headers, not from the linker's own region names, so the
split SRAM1..SRAM4 of the H743 is checked even though the generated linker script merges D2 into
one region. RAM is counted by run address (VirtAddr + MemSiz, so .bss, .noinit and the NOLOAD
heap/stack reserve count); flash is counted by load address (PhysAddr + FileSiz, so the .data
initialisers count). A segment that lies in no listed region is an error (an unaccounted
memory). The budgets live in tools/size_budgets.json and nowhere else.
"""
import argparse
import json
import os
import re
import subprocess
import sys


def segments(readelf, elf):
    out = subprocess.run([readelf, "-l", "-W", elf], check=True, capture_output=True, text=True).stdout
    segs = []
    for line in out.splitlines():
        m = re.match(r"^\s*LOAD\s+0x[0-9a-f]+\s+(0x[0-9a-f]+)\s+(0x[0-9a-f]+)\s+(0x[0-9a-f]+)\s+(0x[0-9a-f]+)", line)
        if m:
            virt, phys, filesz, memsz = (int(g, 16) for g in m.groups())
            segs.append((virt, phys, filesz, memsz))
    return segs


def region_of(regions, addr):
    for r in regions:
        if r["origin"] <= addr < r["origin"] + r["size"]:
            return r
    return None


def usage(regions, segs):
    used = {r["name"]: 0 for r in regions}
    errors = []
    for virt, phys, filesz, memsz in segs:
        if memsz:
            r = region_of(regions, virt)
            if r is None:
                errors.append(f"segment at 0x{virt:08x} (0x{memsz:x} bytes) is in no listed region")
            else:
                used[r["name"]] += memsz
                if virt + memsz > r["origin"] + r["size"]:
                    errors.append(f"segment at 0x{virt:08x} runs past the end of {r['name']}")
        # load image: a segment whose load address is not its run address occupies flash
        if filesz and phys != virt:
            r = region_of(regions, phys)
            if r is None:
                errors.append(f"load image at 0x{phys:08x} (0x{filesz:x} bytes) is in no listed region")
            else:
                used[r["name"]] += filesz
    return used, errors


def load_budgets(path):
    with open(path, encoding="utf-8") as f:
        data = json.load(f)
    regions = []
    for r in data["regions"]:
        reg = {"name": r["name"], "origin": int(r["origin"], 16), "size": int(r["size"]), "budget": int(r["budget"])}
        if reg["budget"] > reg["size"]:
            raise SystemExit(f"error: budget of {reg['name']} exceeds the region size")
        regions.append(reg)
    return regions


def check(regions, readelf, elf):
    used, errors = usage(regions, segments(readelf, elf))
    lines = []
    for r in regions:
        u = used[r["name"]]
        lines.append(f"  {r['name']:<9} {u:>8} / {r['budget']:>8} B budget ({100.0 * u / r['budget']:5.1f} %), region {r['size']} B")
        if u > r["budget"]:
            errors.append(f"{elf}: {r['name']} uses {u} B, budget {r['budget']} B (over by {u - r['budget']} B)")
    return lines, errors


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("elf", nargs="+")
    ap.add_argument("--budgets", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "size_budgets.json"))
    ap.add_argument("--readelf", default="arm-none-eabi-readelf")
    args = ap.parse_args()
    regions = load_budgets(args.budgets)
    failed = False
    for elf in args.elf:
        lines, errors = check(regions, args.readelf, elf)
        print(elf)
        print("\n".join(lines))
        for e in errors:
            print("error: " + e, file=sys.stderr)
            failed = True
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
