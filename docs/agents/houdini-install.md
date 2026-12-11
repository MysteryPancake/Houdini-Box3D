# Houdini install and compiler

Which Houdini install the build and the test scripts use, and the compiler check. The rest of the build:
[build.md](build.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

## The build's choice (`cmake/HoudiniFind.cmake`)

* `Houdini_DIR` as given, else `Houdini_ROOT` (variable, then environment; find_package checks it first, policy
  CMP0074) when it holds `HoudiniConfig.cmake` (one without it neither drops the cache nor turns the search off),
  else `$HFS` if it has `toolkit/cmake` (one without it is unset for the configure), else `CMAKE_PREFIX_PATH` (cache
  or environment) and after it, as a `HINTS` path, the install `b3dop_find_houdini_install`
  (`cmake/HoudiniInstall.cmake`) finds.
* That search: on Windows the registry's active version, else the newest of the registry's installs and
  `Program Files\Side Effects Software`; `/opt/hfs*` on Linux, `/Applications/Houdini` on macOS (newest by the last
  `x.y.z` in the install's own folder name, never a parent's (macOS: the `Houdini<version>` folder above
  `Frameworks`), else its last `x.y`, compared with `VERSION_GREATER`: `/opt/hfs22.0` is older than
  `/opt/hfs22.0.508`). With none found and no `CMAKE_PREFIX_PATH` the configure stops and says to set `HFS` or
  `Houdini_ROOT`.
* A cached `Houdini_DIR` without `HoudiniConfig.cmake` (gone, or a wrong `-DHoudini_DIR`) is dropped with a warning
  before anything else reads it. One is also dropped when `Houdini_ROOT` or `HFS` names another install and the
  search itself cached it (`B3DOP_AUTO_HOUDINI_DIR`, empty when the user passed `-DHoudini_DIR` or set it in a cache
  editor to another value). One the user picked that way wins over both.
* A saved cache without `B3DOP_CACHE_MARK` (cached by every configure; `CMAKE_CACHEFILE_DIR` marks a saved cache)
  comes from an older `CMakeLists.txt`: its `Houdini_DIR`, with no `B3DOP_AUTO_HOUDINI_DIR`, is taken as the
  search's own (`B3DOP_OLD_CACHE`).
* `BOX3DDOP_HYTHON` is found again whenever `Houdini_DIR` changes (`B3DOP_HYTHON_HOUDINI_DIR`), unless the user
  passed it (`-DBOX3DDOP_HYTHON`: any value on the first configure, later one that is not `B3DOP_AUTO_HYTHON`; in an
  older cache one outside the `bin` folder of its saved `Houdini_DIR`, `B3DOP_OLD_HOUDINI_DIR`). After
  `find_package` the configure sets `HFS` to the install found, for the install's own tools, and the asset step runs
  hython with that `HFS`.

## The compiler

`b3dop_check_houdini_compiler` (`cmake/HoudiniCompiler.cmake`) runs the install's `hcustom --output_compiler_range`
and compares its min / max with `CMAKE_CXX_COMPILER_VERSION` (major.minor). A major version outside the range stops
the configure on MSVC; a minor one outside it, and any difference on gcc, warns; other compilers (clang-cl, clang,
Apple clang) are not checked. `-DBOX3DDOP_SKIP_COMPILER_CHECK=ON` skips it, as does a missing `hcustom` or output
that does not parse.

## The test scripts

* They have no search of their own: `cmake/HoudiniInstall.cmake` is the only one.
* Order: `Houdini_DIR` (`<HFS>/toolkit/cmake`) in `build/CMakeCache.txt` when the user passed it (it is not
  `B3DOP_AUTO_HOUDINI_DIR`; a cache with no `B3DOP_AUTO_HOUDINI_DIR` line counts as the search's, as in
  `cmake/HoudiniFind.cmake`) or the build was given a `Houdini_ROOT` (cached, holding `HoudiniConfig.cmake`: the configure
  ranks it above `$Houdini_ROOT` and `$HFS`), else the install `$Houdini_ROOT` (`<HFS>/toolkit/cmake`) names, else
  `$HFS`, if it has `toolkit/cmake`, else that cached `Houdini_DIR`, else (no such cache, e.g. a build in another
  folder) the install `cmake -P cmake/PrintHoudiniInstall.cmake` prints, which is that same search (and needs `cmake`
  on `PATH`: without it, or when that `cmake` fails, they say so and print its error).
* When `$Houdini_ROOT` or `$HFS` wins over a cached `Houdini_DIR` of another install they warn: hython would load a
  plugin built for another Houdini, or none.
* `test.bat`, `bench.bat` and `make_examples.bat` call `tools\find_houdini.bat`; `python tools/dev/b3d.py` is the
  cross-platform launcher with the same lookup. Those two lookups repeat each other: change both together.
* `cmake_houdini_install` (`tests/cmake/test_houdini_install.cmake`) covers the search's version sorting in CTest
  ([build.md](build.md), "Tests").
