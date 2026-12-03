#!/usr/bin/env python3
"""Runs clang-tidy (.clang-tidy) on our sources: what `cmake --build build --target tidy` starts.

    python tools/dev/tidy.py <build folder> --cmake <exe> --clang-tidy <exe> [--ninja <exe>]

Visual Studio builds write no compile_commands.json, and clang-tidy cannot read MSVC's precompiled headers, so this
configures <build folder>/tidy without them (Ninja, else Makefiles), with the build's own settings, and reads the commands
there. Nothing is compiled or installed. The compiler must be in the environment (the target's is). Each warning is
printed once, and the exit code is 1 if there are any.
"""

import argparse
import json
import os
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]  # this file is tools/dev/tidy.py
# The build's cache entries that the tidy configure shares.
SHARED = ("BOX3DDOP_CORE_ONLY", "BOX3DDOP_DEBUG", "BOX3DDOP_DOUBLE_PRECISION", "BOX3D_DIR", "Houdini_DIR",
          "CMAKE_C_COMPILER", "CMAKE_CXX_COMPILER")
DIAGNOSTIC = re.compile(r"^.+:\d+:\d+: (warning|error): ")


def configure(build, cmake, ninja):
    """Configures <build>/tidy and returns it."""
    cache = {}
    for line in (build / "CMakeCache.txt").read_text(encoding="utf-8", errors="replace").splitlines():
        m = re.match(r"^([^#/:][^:]*):[A-Z]+=(.*)$", line)
        if m:
            cache[m.group(1)] = m.group(2)
    folder = build / "tidy"
    cmd = [cmake, "-S", str(ROOT), "-B", str(folder), "-G", "Ninja" if ninja else "Unix Makefiles",
           "-DCMAKE_BUILD_TYPE=Release", "-DBOX3DDOP_PCH=OFF", "-DBOX3DDOP_MAKE_HDA=OFF"]
    if ninja:
        cmd.append(f"-DCMAKE_MAKE_PROGRAM={ninja}")
    cmd += [f"-D{k}={cache[k]}" for k in SHARED if cache.get(k) and not cache[k].endswith("-NOTFOUND")]
    r = subprocess.run(cmd, capture_output=True, text=True, errors="replace")
    if r.returncode:
        sys.exit(f"tidy: the configure of {folder} failed\n{r.stdout}{r.stderr}")
    return folder


def our_sources(folder):
    """The .cpp files under src/ and tests/ in the compile commands."""
    found = set()
    for entry in json.loads((folder / "compile_commands.json").read_text(encoding="utf-8")):
        path = Path(entry["directory"], entry["file"]).resolve()
        if any(top in path.parents for top in (ROOT / "src", ROOT / "tests")) and path.suffix == ".cpp":
            found.add(path)
    return sorted(found)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("build", type=Path)
    ap.add_argument("--cmake", default="cmake")
    ap.add_argument("--clang-tidy", default="clang-tidy")
    ap.add_argument("--ninja", default="")
    args = ap.parse_args()

    folder = configure(args.build.resolve(), args.cmake, args.ninja)
    files = our_sources(folder)
    if not files:
        sys.exit("tidy: no sources in the compile commands")

    def check(path):
        return path, subprocess.run([args.clang_tidy, "-p", str(folder), "--quiet", str(path)], cwd=ROOT,
                                    capture_output=True, text=True, errors="replace")

    seen = set()
    failed = False
    with ThreadPoolExecutor(os.cpu_count() or 4) as pool:
        for path, r in pool.map(check, files):
            show = False
            for line in r.stdout.splitlines():
                if DIAGNOSTIC.match(line):  # a header's is found again in every file that includes it
                    key = line.replace("\\", "/")
                    show = key not in seen
                    seen.add(key)
                if show:
                    print(line)
            if r.returncode and not any(DIAGNOSTIC.match(line) for line in r.stdout.splitlines()):
                print(f"{path}: clang-tidy failed\n{r.stderr}")
                failed = True
            sys.stdout.flush()
    print(f"tidy: {len(files)} files, {len(seen)} warning(s)")
    return 1 if seen or failed else 0


if __name__ == "__main__":
    sys.exit(main())
