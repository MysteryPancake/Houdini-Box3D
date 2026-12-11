#!/usr/bin/env python3
"""Cross-platform launcher: finds Houdini, then runs the Houdini checks, the example scenes or the core tests.

    python tools/dev/b3d.py hfs                    print the Houdini install used
    python tools/dev/b3d.py test [args]            hython tests/houdini/run_tests.py [args]   (test.bat)
    python tools/dev/b3d.py examples [args]        hython tools/examples/make_examples.py [args] (make_examples.bat)
    python tools/dev/b3d.py bench [args]           hython tests/houdini/bench.py [args]       (bench.bat)
    python tools/dev/b3d.py ctest [args]           ctest --test-dir build [args] (-C <the configuration built last> on Visual Studio)

Houdini is the install the plugin was built with when the user passed it (-DHoudini_DIR in build/CMakeCache.txt, or
-DHoudini_ROOT), else the install $Houdini_ROOT (<HFS>/toolkit/cmake) names, else $HFS, if it has the HDK
(toolkit/cmake), else the cached Houdini_DIR, else the one cmake/HoudiniInstall.cmake finds (the build's own search,
run with cmake -P). The checks and scenes load the plugin from the dso folder: build it first (build.sh / build.bat).
"""

import os
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]  # this file is tools/dev/b3d.py


def is_hfs(path):
    return bool(path) and os.path.isdir(os.path.join(path, "toolkit", "cmake"))


def cached_hfs():
    """The install the plugin was built with, and whether the user picked it (-DHoudini_DIR, or -DHoudini_ROOT) rather
    than the build's search caching it: Houdini_DIR in build/CMakeCache.txt is <HFS>/toolkit/cmake. (None, False) when
    there is none."""
    try:
        text = (ROOT / "build" / "CMakeCache.txt").read_text(encoding="utf-8", errors="replace")
    except OSError:
        return None, False
    match = re.search(r"^Houdini_DIR:[A-Z]+=(.+)$", text, re.MULTILINE)
    if not match:
        return None, False
    value = match.group(1).strip()
    parents = Path(value).parents
    # A failed configure caches Houdini_DIR-NOTFOUND, which has no parents.
    if value.endswith("-NOTFOUND") or len(parents) < 2:
        return None, False
    path = str(parents[1])
    if not is_hfs(path):
        return None, False
    auto = re.search(r"^B3DOP_AUTO_HOUDINI_DIR:[A-Z]+=(.*)$", text, re.MULTILINE)
    # No such line: a cache from an older CMakeLists.txt, which takes its Houdini_DIR as the search's own.
    if bool(auto) and auto.group(1).strip() != value:
        return path, True
    # A Houdini_ROOT the build was given (-DHoudini_ROOT) ranks above $Houdini_ROOT and $HFS in the configure.
    root = re.search(r"^Houdini_ROOT:[A-Z]+=(.+)$", text, re.MULTILINE)
    return path, bool(root) and os.path.isfile(os.path.join(root.group(1).strip(), "HoudiniConfig.cmake"))


def searched_hfs():
    """The install cmake/HoudiniInstall.cmake finds, for when there is no build folder (a build elsewhere)."""
    try:
        result = subprocess.run(["cmake", "-P", str(ROOT / "cmake" / "PrintHoudiniInstall.cmake")],
                                capture_output=True, text=True)
    except OSError:
        print("cmake is not on PATH: without a configured build/ folder here, the install search runs with it.",
              file=sys.stderr)
        return None
    if result.returncode != 0:
        print("ERROR: the install search failed (cmake -P cmake/PrintHoudiniInstall.cmake):\n" + result.stderr,
              file=sys.stderr)
        return None
    match = re.search(r"^-- HFS=(.+)$", result.stdout, re.MULTILINE)
    path = match.group(1).strip() if match else None
    return path if is_hfs(path) else None


def find_hfs():
    # As cmake/HoudiniFind.cmake: a Houdini_DIR the user picked wins over HFS, one the build's search cached does not.
    cached, user_given = cached_hfs()
    if cached and user_given:
        return cached
    # $Houdini_ROOT (<HFS>/toolkit/cmake) comes before HFS in the configure (find_package checks it first).
    root = os.environ.get("Houdini_ROOT")
    root_parents = Path(root).parents if root else []
    env = str(root_parents[1]) if len(root_parents) >= 2 and is_hfs(str(root_parents[1])) else os.environ.get("HFS")
    if not is_hfs(env):
        return cached or searched_hfs()
    # hython from another install than the build's would load a plugin built for that one, or none.
    if cached and os.path.normcase(os.path.realpath(env)) != os.path.normcase(os.path.realpath(cached)):
        print(f'WARNING: HFS (or Houdini_ROOT) is "{env}", but the plugin in build/ was built with "{cached}".\n'
              "         Rebuild from this shell (build.sh / build.bat), or unset HFS and Houdini_ROOT to use that"
              " install.",
              file=sys.stderr)
    return env


def ctest_config():
    """The Visual Studio configuration whose core test exes were built last (build.bat builds Release or
    RelWithDebInfo), or None for a single-configuration build."""
    if not (ROOT / "build" / "Box3DDOP.sln").exists():
        return None
    newest = {}
    for config in ("Release", "RelWithDebInfo"):
        times = [p.stat().st_mtime for p in (ROOT / "build" / config).glob("b3dop_core_*.exe")]
        if times:
            newest[config] = max(times)
    return max(newest, key=newest.get) if newest else "Release"


def hython(hfs):
    exe = os.path.join(hfs, "bin", "hython.exe" if sys.platform == "win32" else "hython")
    return exe if os.path.exists(exe) else None


def run(cmd):
    print(" ".join(cmd), flush=True)
    env = dict(os.environ)
    # Houdini uses %HOME% as its preferences folder when it is set (Git Bash sets it), which would look for
    # the plugin in C:\Users\<you>\houdiniX.Y instead of Documents\houdiniX.Y.
    if sys.platform == "win32" and "HOUDINI_USER_PREF_DIR" not in env:
        env.pop("HOME", None)
    try:
        return subprocess.call(cmd, cwd=ROOT, env=env)
    except KeyboardInterrupt:
        return 130


def main(argv):
    if not argv or argv[0] not in ("hfs", "test", "examples", "bench", "ctest"):
        print(__doc__)
        return 0 if not argv else 2
    cmd, rest = argv[0], argv[1:]
    if cmd == "ctest":
        config = ctest_config()
        extra = ["-C", config] if config else []
        return run(["ctest", "--test-dir", "build", "--output-on-failure", *extra, *rest])
    hfs = find_hfs()
    if not hfs:
        print("ERROR: could not find a Houdini install with the HDK.\n"
              "Run from Houdini's command line tools (or `source houdini_setup`), or set HFS.", file=sys.stderr)
        return 1
    print("Using Houdini:", hfs)
    os.environ["HFS"] = hfs  # the checks and benchmarks read it
    if cmd == "hfs":
        return 0
    exe = hython(hfs)
    if not exe:
        print(f"ERROR: hython not found in {hfs}/bin", file=sys.stderr)
        return 1
    script = {"test": "tests/houdini/run_tests.py", "bench": "tests/houdini/bench.py"}.get(
        cmd, "tools/examples/make_examples.py")
    return run([exe, script, *rest])


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
