#!/usr/bin/env python3
"""Check the DMA buffer section of a linked CubeMX image against the MPU region constants (T13a).

Four things must agree: the constants in cubemx/User/dma_region.h, the linker fragment
cubemx/User/dma_buffer.ld, the generated MPU region in cubemx/Src/main.c (region 1) and the
linked ELF. Exit 1 on any disagreement. Needs only `arm-none-eabi-nm` and `arm-none-eabi-objdump`.

Checks:
  1. header: base and size are present; size is a power of two >= 32; base is aligned to the size;
     the region lies inside D2 SRAM1 (0x30000000, 128 KiB).
  2. linker fragment: its literals (section address, pad size) equal the header constants.
  3. main.c: MPU_Config() programs region 1 with the same base and the matching MPU_REGION_SIZE_*,
     TEX level 1, full access, non-cacheable, non-bufferable, shareable, execute never.
  4. ELF: `.dma_buffer` exists, starts at the base, is exactly `size` long, and no other allocated
     section overlaps it; .data/.bss/._user_heap_stack stay in DTCM (0x20000000, 128 KiB), i.e.
     nothing a DMA stream cannot reach was moved by accident and nothing else sits in the region.
"""
import argparse
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
HEADER = ROOT / "cubemx" / "User" / "dma_region.h"
LDFRAG = ROOT / "cubemx" / "User" / "dma_buffer.ld"
MAIN_C = ROOT / "cubemx" / "Src" / "main.c"

D2_SRAM1 = (0x30000000, 0x20000)
DTCM = (0x20000000, 0x20000)
MPU_SIZE_FIELD = {  # HAL MPU_REGION_SIZE_* -> bytes
    "MPU_REGION_SIZE_4KB": 4 << 10, "MPU_REGION_SIZE_8KB": 8 << 10, "MPU_REGION_SIZE_16KB": 16 << 10,
    "MPU_REGION_SIZE_32KB": 32 << 10, "MPU_REGION_SIZE_64KB": 64 << 10, "MPU_REGION_SIZE_128KB": 128 << 10,
}


def fail(msg):
    print(f"error: {msg}", file=sys.stderr)
    return 1


def header_constants():
    text = HEADER.read_text()
    base = re.search(r"#define\s+RTCORE_DMA_REGION_BASE\s+(0x[0-9A-Fa-f]+)UL", text)
    size = re.search(r"#define\s+RTCORE_DMA_REGION_SIZE\s+(0x[0-9A-Fa-f]+)UL", text)
    if not base or not size:
        raise SystemExit(fail(f"RTCORE_DMA_REGION_BASE/SIZE not found in {HEADER}"))
    return int(base.group(1), 16), int(size.group(1), 16)


def check_header(base, size):
    errs = 0
    if size < 32 or size & (size - 1):
        errs += fail(f"size {size:#x} is not a power of two >= 32")
    elif base % size:
        errs += fail(f"base {base:#x} is not aligned to the size {size:#x}")
    if not (D2_SRAM1[0] <= base and base + size <= D2_SRAM1[0] + D2_SRAM1[1]):
        errs += fail("the region is not inside D2 SRAM1 (0x30000000, 128 KiB)")
    return errs


def check_fragment(base, size):
    text = LDFRAG.read_text()
    body = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    errs = 0
    sect = re.search(r"\.dma_buffer\s+(0x[0-9A-Fa-f]+)\s*\(NOLOAD\)", body)
    pad = re.search(r"__dma_buffer_start\s*\+\s*(0x[0-9A-Fa-f]+)\s*;", body)
    if not sect or int(sect.group(1), 16) != base:
        errs += fail(f"{LDFRAG.name}: section address is not the header base {base:#x}")
    if not pad or int(pad.group(1), 16) != size:
        errs += fail(f"{LDFRAG.name}: pad size is not the header size {size:#x}")
    for a in re.findall(r"ASSERT\(([^;]*?),\s*\"", body, flags=re.S):
        for lit in re.findall(r"0x[0-9A-Fa-f]+", a):
            if int(lit, 16) not in (base, size, size - 1):
                errs += fail(f"{LDFRAG.name}: ASSERT literal {lit} matches neither base nor size")
    return errs


def check_main(base, size):
    text = MAIN_C.read_text().replace("\r", "")
    m = re.search(r"void MPU_Config\(void\)\s*\{(.*?)\n\}", text, flags=re.S)
    if not m:
        return fail("MPU_Config() not found in Src/main.c")
    body = m.group(1)
    # Walk the assignments in order; each HAL_MPU_ConfigRegion snapshots the struct.
    state, regions = {}, {}
    for line in body.splitlines():
        a = re.match(r"\s*MPU_InitStruct\.(\w+)\s*=\s*([^;]+);", line)
        if a:
            state[a.group(1)] = a.group(2).strip()
        elif "HAL_MPU_ConfigRegion" in line and "Number" in state:
            regions[state["Number"]] = dict(state)
    r = regions.get("MPU_REGION_NUMBER1")
    if r is None:
        return fail("MPU_Config() does not configure MPU_REGION_NUMBER1 (the DMA region)")
    errs = 0
    want = {
        "Enable": "MPU_REGION_ENABLE", "TypeExtField": "MPU_TEX_LEVEL1",
        "AccessPermission": "MPU_REGION_FULL_ACCESS", "DisableExec": "MPU_INSTRUCTION_ACCESS_DISABLE",
        "IsShareable": "MPU_ACCESS_SHAREABLE", "IsCacheable": "MPU_ACCESS_NOT_CACHEABLE",
        "IsBufferable": "MPU_ACCESS_NOT_BUFFERABLE", "SubRegionDisable": "0x0",
    }
    for k, v in want.items():
        if r.get(k) != v:
            errs += fail(f"MPU region 1 {k} is {r.get(k)}, expected {v}")
    if int(r.get("BaseAddress", "-1"), 0) != base:
        errs += fail(f"MPU region 1 base {r.get('BaseAddress')} is not the header base {base:#x}")
    if MPU_SIZE_FIELD.get(r.get("Size", "")) != size:
        errs += fail(f"MPU region 1 size {r.get('Size')} is not the header size {size:#x}")
    return errs


def elf_sections(objdump, elf):
    out = subprocess.run([objdump, "-h", elf], check=True, capture_output=True, text=True).stdout
    secs = {}
    lines = out.splitlines()
    for i, line in enumerate(lines):
        p = line.split()
        if len(p) >= 7 and p[0].isdigit() and "ALLOC" in lines[i + 1]:
            secs[p[1]] = (int(p[3], 16), int(p[2], 16))  # name -> (vma, size)
    return secs


def check_elf(nm, objdump, elf, base, size):
    errs = 0
    secs = elf_sections(objdump, elf)
    if ".dma_buffer" not in secs:
        return fail(f"{elf}: no .dma_buffer section (linker fragment not applied)")
    vma, sz = secs[".dma_buffer"]
    if vma != base or sz != size:
        errs += fail(f".dma_buffer is {vma:#x}+{sz:#x}, expected {base:#x}+{size:#x}")
    for name, (v, s) in secs.items():
        if name != ".dma_buffer" and s and v < base + size and base < v + s:
            errs += fail(f"section {name} ({v:#x}+{s:#x}) overlaps the DMA region")
    for name in (".data", ".bss", "._user_heap_stack"):
        if name in secs:
            v, s = secs[name]
            if not (DTCM[0] <= v and v + s <= DTCM[0] + DTCM[1]):
                errs += fail(f"{name} ({v:#x}+{s:#x}) left DTCM")
    syms = {}
    for line in subprocess.run([nm, elf], check=True, capture_output=True, text=True).stdout.splitlines():
        p = line.split()
        if len(p) == 3:
            syms[p[2]] = int(p[0], 16)
    if syms.get("__dma_buffer_start") != base or syms.get("__dma_buffer_end") != base + size:
        errs += fail("__dma_buffer_start/__dma_buffer_end do not match the header")
    if syms.get("__dma_buffer_used_end", base) > base + size:
        errs += fail("DMA buffers exceed the region")
    return errs


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("elf", nargs="?", help="linked image; without it only the sources are checked")
    ap.add_argument("--nm", default="arm-none-eabi-nm")
    ap.add_argument("--objdump", default="arm-none-eabi-objdump")
    args = ap.parse_args()
    base, size = header_constants()
    errs = check_header(base, size) + check_fragment(base, size) + check_main(base, size)
    if args.elf:
        errs += check_elf(args.nm, args.objdump, args.elf, base, size)
    if errs:
        return 1
    print(f"ok: DMA region {base:#x}+{size:#x}: header, linker fragment, MPU_Config region 1"
          + (f" and {args.elf} agree" if args.elf else " agree (no image given)"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
