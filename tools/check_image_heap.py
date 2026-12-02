#!/usr/bin/env python3
"""Fail if a linked firmware image contains a heap (invariant 5: no dynamic memory on the MCU).

Runs `arm-none-eabi-nm` on the ELF and looks at the defined symbols.

Forbidden (exit 1): the C library heap (malloc, free, calloc, realloc, memalign, their
reentrant `_r` forms, `__malloc_*`) and the `_sbrk` / `_sbrk_r` / `sbrk` break functions. The
image links cubemx/User/sbrk_fail.c (an `_sbrk` that always fails); even that must not be
reachable, so any `_sbrk` symbol in the image means something calls into the C library heap.
The generated `__sbrk_heap_end` (Src/sysmem.c) must be absent too: it proves the generated
newlib heap is not linked.

Also forbidden since T13a (exit 1): the FreeRTOS heap allocator (`pvPortMalloc`, `vPortFree`,
`xPortGetFreeHeapSize`, `xPortGetMinimumEverFreeHeapSize`). The image builds with
configSUPPORT_DYNAMIC_ALLOCATION 0 and without heap_4.c (cubemx/CMakeLists.txt,
Inc/FreeRTOSConfig.h USER CODE Defines), so any of these symbols means a heap_N.c or a dynamic
FreeRTOS object came back. `--allow-freertos-heap` turns that part into a note again (only for
checking an old image).
"""
import argparse
import re
import subprocess
import sys

FORBIDDEN = re.compile(
    r"^(malloc|free|calloc|realloc|reallocf|memalign|aligned_alloc|posix_memalign|valloc|pvalloc"
    r"|mallinfo|mallopt|malloc_usable_size|malloc_trim|malloc_stats|_malloc_r|_free_r|_calloc_r|_realloc_r|_reallocf_r"
    r"|_memalign_r|_mallinfo_r|_malloc_trim_r|_valloc_r|_pvalloc_r|_mallopt_r|_malloc_usable_size_r|_Znwj|_Znaj|_ZdlPv|_ZdaPv|_ZdlPvj|_ZdaPvj"
    r"|_sbrk|_sbrk_r|sbrk|__sbrk_heap_end|__malloc_[A-Za-z_]+|_malloc_[A-Za-z_]+)$"
)
FREERTOS_HEAP = re.compile(r"^(pvPortMalloc|vPortFree|xPortGetFreeHeapSize|xPortGetMinimumEverFreeHeapSize)$")


def defined_symbols(nm, elf):
    out = subprocess.run([nm, "--defined-only", elf], check=True, capture_output=True, text=True).stdout
    names = []
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 3:
            names.append(parts[2])
    return names


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("elf")
    ap.add_argument("--nm", default="arm-none-eabi-nm")
    ap.add_argument("--allow-freertos-heap", action="store_true",
                    help="only report pvPortMalloc/vPortFree (heap_4 and friends) instead of failing")
    args = ap.parse_args()

    names = defined_symbols(args.nm, args.elf)
    if not names:
        print(f"error: no symbols read from {args.elf}", file=sys.stderr)
        return 2
    bad = sorted({n for n in names if FORBIDDEN.match(n)})
    rtos = sorted({n for n in names if FREERTOS_HEAP.match(n)})
    for n in bad:
        print(f"error: heap symbol linked: {n}", file=sys.stderr)
    for n in rtos:
        level = "note (allowed by --allow-freertos-heap)" if args.allow_freertos_heap else "error"
        print(f"{level}: FreeRTOS heap symbol linked: {n}", file=sys.stderr)
    if bad or (rtos and not args.allow_freertos_heap):
        return 1
    print(f"ok: no malloc/free/_sbrk/pvPortMalloc in {args.elf} ({len(names)} symbols checked)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
