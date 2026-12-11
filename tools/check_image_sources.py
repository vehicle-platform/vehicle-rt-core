#!/usr/bin/env python3
"""Fail when the CubeMX image does not build every portable source the host libraries build.

src/CMakeLists.txt lists the portable code (vehicle_rtcore_logic, vehicle_rtcore_fw); the H743
image (cubemx/CMakeLists.txt) compiles the same files with its own target. A file added to the
libraries but not to the image would link on the host and fail (or be silently missing) on the
target. Files the image deliberately leaves out are listed in NOT_IN_IMAGE with the reason.
Usage: check_image_sources.py [repo root]
"""
import re
import sys
from pathlib import Path

# Not part of the image: the derived-signal task is a later T13c slice.
NOT_IN_IMAGE_PREFIX = ("features/derived/",)


def block(text: str, name: str) -> str:
    m = re.search(r"add_library\(" + name + r" STATIC\n(.*?)\n\)", text, re.S)
    if not m:
        sys.exit(f"cannot find add_library({name}) in src/CMakeLists.txt")
    return m.group(1)


def main() -> int:
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent.parent
    src = (root / "src/CMakeLists.txt").read_text()
    image = (root / "cubemx/CMakeLists.txt").read_text()
    wanted = set()
    for lib in ("vehicle_rtcore_logic", "vehicle_rtcore_fw"):
        for line in block(src, lib).splitlines():
            f = line.strip()
            if f.endswith(".c") and not f.startswith("#"):
                wanted.add(f)
    have = set(re.findall(r"^\s*\.\./src/(\S+\.c)\s*$", image, re.M))
    missing = sorted(f for f in wanted - have if not f.startswith(NOT_IN_IMAGE_PREFIX))
    for f in missing:
        print(f"::error::src/{f} is built by src/CMakeLists.txt but not by cubemx/CMakeLists.txt")
    extra = sorted(f for f in have - wanted if not (root / "src" / f).exists())
    for f in extra:
        print(f"::error::cubemx/CMakeLists.txt lists a missing file src/{f}")
    return 1 if (missing or extra) else 0


if __name__ == "__main__":
    sys.exit(main())
