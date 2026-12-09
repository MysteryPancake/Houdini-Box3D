# Debugging

Stepping through the plugin in a debugger, and the debug logging. Building and testing: [build.md](build.md). Index and
rules: [CLAUDE.md](../../CLAUDE.md).

## Build configurations

* Release and RelWithDebInfo only: there is no Debug path.
* RelWithDebInfo is the debugging build: optimised like Release but with a PDB (Release writes none) and Box3D's
  `B3_ENABLE_ASSERT`. Locals can still be optimised out. To step through one file unoptimised, put
  `#pragma optimize("", off)` at its top while debugging.
* `build.bat relwithdebinfo` (`BUILD_TYPE=RelWithDebInfo ./build.sh` on Linux) builds it,
  `build.bat debug relwithdebinfo` adds the logging. Both configurations write to the same `houdiniX.Y/dso`, so the
  last build wins: build Release again before timing anything. The PDB lands next to `Box3DDOP.dll`, where Visual
  Studio finds it. The core tests run with `ctest --test-dir build -C RelWithDebInfo`;
  `python tools/dev/b3d.py ctest` picks the configuration whose test exes were built last.
* `Box3DWorld::create` installs an assert handler that counts the assert and carries on (Box3D's default breaks
  into the debugger and kills Houdini). A breakpoint in `assertHandler` (`Box3DWorld.cpp`) stops on the first Box3D
  assert, with the condition, file and line in its arguments. Inputs Box3D asserts on (non-finite velocities,
  gravity) are sanitized in the core.

## Visual Studio (Windows)

* Close Houdini, then `build.bat relwithdebinfo`.
* Debug under Visual Studio with Debug > Attach to Process on `houdinifx.exe` (the symbols load from the PDB beside
  the DLL), or start Houdini from a prompt with
  `devenv /debugexe "C:\Program Files\Side Effects Software\Houdini <version>\bin\houdinifx.exe"`.
  The solver cooks on Houdini's worker threads: Debug > Windows > Threads / Parallel Stacks show them.
* `HOUDINI_DSO_ERROR=1` says why a plugin failed to load.
* One Houdini check in the debugger: `run_tests.py` runs each test in a child hython (`run_isolated`), so debug
  the child directly, with no `HOME` in the environment (see "Commands" in [CLAUDE.md](../../CLAUDE.md)):
  `devenv /debugexe "<hfs>\bin\hython.exe" tests\houdini\run_tests.py --child <test> --hips <dir> --result-file <file>`
  (any writable `<dir>` and `<file>`). `test.bat` and `tools/dev/b3d.py` do not start the debugger.
* The C++ tests are ordinary executables: set one as the startup project in `build/Box3DDOP.sln` (they build in
  RelWithDebInfo too), or `devenv /debugexe build\RelWithDebInfo\b3dop_core_<name>.exe`.

## Linux (gdb)

`BUILD_TYPE=RelWithDebInfo ./build.sh`, then `gdb $HFS/bin/houdini-bin` and `run -foreground`. Use the gcc version named
in the Houdini download, and never link an allocator (Houdini overrides malloc).

## Debug logging (`Box3DDebug.h`)

`B3D_DEBUG_LOG` for one-off events (rebuilds, bodies added / removed, fallbacks); `B3D_DEBUG_LOG_VERBOSE` per step,
printed only with `BOX3DDOP_VERBOSE=1`; `B3D_DEBUG_LOG_IF(cond, ...)` always when `cond`, else only when verbose. All
compile to nothing without `BOX3DDOP_DEBUG`. Output: stderr, `[b3dop]`; `run_tests.py` drops a test's stderr, so set
`BOX3DDOP_TEST_LOG=1` to print its `[b3dop]` lines. Other environment variables of debug builds (the header lists
them): `BOX3DDOP_REQUESTED_CACHE` (what `getRequestedCacheSubclass` returns) and `BOX3DDOP_VERIFY_READBACK=1`
([write-back.md](write-back.md)).
