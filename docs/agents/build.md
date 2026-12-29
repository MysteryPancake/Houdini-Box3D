# Build, tests, debug, package

How the project is built, tested and packaged. The digital assets' own notes are in [assets.md](assets.md),
[solver-sop.md](solver-sop.md), [solver-sop-ui.md](solver-sop-ui.md),
[solver-sop-constraints.md](solver-sop-constraints.md),
[constraint-properties.md](constraint-properties.md) and [configure.md](configure.md). Index and rules:
[CLAUDE.md](../../CLAUDE.md).

## Build system

* `BOX3DDOP_CORE_ONLY=ON` builds only `box3d`, `b3dop_core` and the tests, then `return()`s before any HDK use.
* Otherwise `find_package(Houdini)` (which install: see the Houdini bullet below) and `houdini_configure_target`,
  which builds the plugin into `~/houdiniX.Y/dso` (`Documents/houdiniX.Y/dso` on Windows; close Houdini to overwrite
  it there).
* Post-build steps:
  * `package/box3d.svg` to `<dso>/../config/Icons/DOP_<node name>.svg` for every node in `BOX3DDOP_NODES` (Houdini's
    default icon name is `<TABLE>_<name>`; renaming a node means renaming its icon). The three SOP assets reuse DOP
    icons (`ICON` in their scripts), so they are not in the list.
  * The digital assets (`BOX3DDOP_MAKE_HDA`, default ON), with hython (found at `${Houdini_DIR}/../../bin` or
    `$HFS/bin`), into `<dso>/../otls/`: one `tools/assets/make_assets.py` run (one hython session) builds
    `tools/assets/make_packed_object.py` (`box3d_packedobject.hda`), `tools/assets/make_configure_sop.py` (`box3d_configure.hda`),
    `tools/assets/make_constraint_properties_sop.py` (`box3d_constraint_properties.hda`), then `tools/assets/make_solver_sop.py`
    (`box3d_solver_sop.hda`, which contains the Packed Object). It is the custom target `Box3DAssets` (part of ALL),
    re-run when the plugin relinks or any `tools/assets/make_*.py` / `b3d_*.py` changes; a stamp file in the build folder
    records it (OUTPUT cannot hold the dso-relative path). Any problem in an asset
    (`b3d_hda.AssetError`, [assets.md](assets.md)) or help card fails the build (the plugin is already installed by
    then, and the asset's file from an earlier build stays), and one that is missing fails the package. Without hython a configure warning names the command to run by
    hand. The assets copy parameters from the plugin just built
    ([assets.md](assets.md)).
* Warnings: `b3dop_warnings(target)` adds `-Wall -Wextra -Wshadow -Wconversion` (`/W4` on MSVC) to our targets, never to
  Box3D; Houdini's headers are system includes. `BOX3DDOP_WARNINGS_AS_ERRORS` (default OFF, on in CI) adds `-Werror` /
  `/WX`.
* `BOX3DDOP_PCH` (default ON) precompiles the HDK and standard headers most plugin files include
  (`target_precompile_headers` on `Box3DDOP`: no Box3D headers, no `UT_DSOVersion.h`); turn it off if a header ever
  needs a different include order.
* The `tidy` target runs clang-tidy (`.clang-tidy`) on `src/` and `tests/` with `tools/dev/tidy.py`: Visual Studio builds
  write no `compile_commands.json`, so it configures `build/tidy` (Ninja, no precompiled headers) and reads that one. It
  fails on any warning; the plugin's files need an HDK build. One file, after that, from a Visual Studio prompt:
  `clang-tidy -p build/tidy <file>`. `format` / `format-check` targets run clang-format; `.githooks/pre-commit` checks staged files once enabled
  (`git config core.hooksPath .githooks`).
* CI (`.github/workflows/ci.yml`): format check (clang-format 19.1.5, Visual Studio 2022's), `tools/dev/check_docs.py`,
  core-only build and `ctest` on Linux and Windows, clang-tidy on the core and the C++ tests on Linux (pinned in the
  workflow). No HDK, so no plugin build: only the local `tidy` target checks the Houdini-side files.
* `BOX3DDOP_DEBUG` (default OFF) defines `BOX3DDOP_DEBUG=1` for the plugin and `b3dop_core`; with it off nothing writes
  to stdout / stderr. The value is cached in `build/`: reconfigure or delete `build/` to clear a stale ON.
* `BOX3D_DIR` (default `extern/box3d`) points at Box3D's `CMakeLists.txt`.
* Worlds alive at once are capped by Box3D's `B3_MAX_WORLDS`, the 16-bit id limit (the fork allocates world storage in
  pages as worlds are created). Rebuilds keep old worlds alive while cached frames share them; `Box3DWorld::create`
  checks the count itself (Box3D would assert), and a failed rebuild fails the solve (`reportWorldCreationFailure`
  names the limit). The id limit is far above what memory allows, so how many old worlds stay alive (and their bodies)
  is bounded only by the DOP cache.
* `BOX3DDOP_DOUBLE_PRECISION` (default ON) sets Box3D's `BOX3D_DOUBLE_PRECISION` (large world mode: world
  positions are double, everything else float). Positions cross the core's boundary as `double[3]` in both modes, so
  OFF builds too (CI builds both). How the plugin keeps the precision: [double-precision.md](double-precision.md).
* Release or RelWithDebInfo only (`build.bat relwithdebinfo`, `./build.sh relwithdebinfo`); why not Debug, and
  stepping through the plugin in Visual Studio or gdb: [debugging.md](debugging.md).
* Linux follows SideFX's HDK CMake route (`Box3DDOP.so`, no `lib` prefix, into `$HOME/houdiniX.Y/dso`).
* Single-config generators default to `CMAKE_BUILD_TYPE=Release` when none is given.
* `cmake -S . -B build` then `cmake --build build --config Release` is the whole build; on Windows a new `build/` is
  configured with the generator and platform `build.bat` names (without them CMake takes the newest Visual Studio,
  or ARM64 on an ARM host). The configure does the setup itself:
  * Houdini (which install) and the compiler check against it: [houdini-install.md](houdini-install.md).
  * The Box3D submodule: `git submodule update --init --recursive` when the default `extern/box3d/CMakeLists.txt` is
    missing (not when `BOX3D_DIR` points elsewhere).
* `build.sh` and `build.bat` are shortcuts for those two commands, with `debug` for `BOX3DDOP_DEBUG=ON` (they configure
  on every run so a plain build clears a stale ON), `relwithdebinfo` for that configuration (also `BUILD_TYPE` on
  `build.sh`), `--parallel`, and a wipe of `build/` if the repository moved (`build/.configured_from`, rewritten every
  build; CMake refuses a cache from another folder). Any other argument is an error. They do not look for Houdini.
* `python tools/dev/b3d.py test|examples|bench|ctest|hfs` is the cross-platform launcher: it finds Houdini, then runs
  hython on `tests/houdini/run_tests.py`, `tools/examples/make_examples.py` or `tests/bench/bench.py`, or runs
  `ctest`. `test.bat`, `make_examples.bat` and `bench.bat` call it, so they need `python` on `PATH`. The lookup:
  [houdini-install.md](houdini-install.md).


## Example scenes

`tools/examples/make_examples.py` (or `make_examples.bat`; `--check` also simulates each and prints timings) builds the demo
scenes listed in its docstring into `examples/<number>_<name>.hip` (`examples/` is git-ignored and holds only what it and the tests build), each one geometry object of ordinary SOPs
feeding a Box3D Solver SOP, with a sticky note saying what to try. Not part of the build or the tests. It also builds the
ports of Box3D's own samples (`tools/examples/box3d_samples/`, into `examples/<category>/`):
[sample-ports.md](sample-ports.md). Names pick a scene, a sample category or `category/sample` (wildcards
allowed), `--list` lists them, and `--samples` / `--no-samples` keep only the samples / only the scenes. The helpers
both share are in `tools/examples/scene_kit.py`.

## Tests

Houdini checks: `hython tests/houdini/run_tests.py` (test names, `--list`, `--failed`, `--info`, `--repeat N`,
`--update-baseline`), or `test.bat` on Windows. Each test builds its scene from scratch in its own hython process (a
crash, or no result after 30 minutes, is reported as CRASH; an exception as ERROR), prints PASS / FAIL / INFO, and
saves the scene to `examples/tests/<test>.hip` (`--hips` for another folder) tidied for opening by hand (`review.py`, with a sticky
note holding the test's docstring and results, so write docstrings for a reader of the scene, and the solvers' collision
shape guides on). `packed_boxes` draws a piece whose collider is a sphere or capsule fitted to its box as that shape
(`fitted_round_shape`); hand-set shapes (`bullet_autofit` 0) stay boxes, shown by the guide. A test that clears or
deletes its scene when done (several runs, or a large one) calls `b3dtest.keep_scene()` first: the first copy it keeps,
on its first frame, is the scene saved. SETUP means the script
guessed a node or parameter name wrong; the message lists the real ones. The last status of each test is in
`tests/houdini/out/last_results.json`.

In Git Bash run hython with `HOME` unset (`unset HOME`): Houdini takes `HOME` as its preferences folder, so the plugin
and assets in `Documents/houdiniX.Y` are not found and every test reports SETUP or a missing node type (`test.bat`
does this itself).

Tests are in `tests/houdini/checks_*.py` by area, each module with a `TESTS` dict listed in `MODULES`
(`run_tests.py`); helpers in `b3dtest.py`. The exit code is 1 if anything failed, errored or crashed. A test
function can carry `.env` (environment for its process, e.g. `HOUDINI_MAXTHREADS=1`). When a check settles an item in
[status.md](status.md), delete the item.

`baseline` (`checks_regress.py`) compares one fixed mixed scene on frame 48 with `tests/houdini/baseline.json` (1e-3).
After an intended change of behaviour, or of `baseline_scene`, re-record it with `--update-baseline`.
It is recorded with the default double-precision world (`BOX3DDOP_DOUBLE_PRECISION`): the scene is chaotic, so a
single-precision build ends the chain and pile up to about 0.1 m away and fails it, and must be compared with a
baseline recorded with that build.

Tests of the Solver SOP: [sop-tests.md](sop-tests.md).
The `checks_bullet_*.py` modules run one scene in Box3D and in RBD Bullet Solver and compare the numbers (`solver_for`).
`python -I tests/python/test_harness.py` needs no Houdini: it loads the Houdini checks against a stand-in `hou` and
checks that every module is registered and every test named and documented, lint (pyflakes, if installed), the pure
helpers, that the docs name tests that exist, `baseline.json`, and that no file mixes line endings.

Core tests (`ctest`; each `tests/core_<name>.cpp` is `b3dop_core_<name>`, see `cmake/CoreTests.cmake`): smoke, physics
(handle API, shapes, mass, setters, CCD, filtering, forces, ...), mesh, heightfield, ground, quadrics, joints,
sidefx, glue, rbdobject, worlds, breakrules, taskrunner and threads (`[workers] ...` arguments; threads fails if 1 vs N workers
differ by more than 1e-4). The file's header comment says what it covers. The physics cases are in `core_physics.cpp`
(case list and `main`), `core_physics_shapes.cpp` and `core_physics_bodies.cpp`, declared in `PhysicsCases.h`.

`cmake_houdini_install` (`tests/cmake/test_houdini_install.cmake`, `cmake -P`) runs the install search's version
sorting and `toolkit/cmake` check (`b3dop_pick_houdini_install`) against fake folders, so CI covers it without a
Houdini. The registry, `/opt/hfs*` and `/Applications` lookups need a real machine.

Benchmarks: [benchmarks.md](benchmarks.md).

Debug logging and debuggers: [debugging.md](debugging.md).

## Package

`install()` rules and CPack (zip) lay out a Houdini package: `Box3D.json` (from `package/Box3D.json.in`, enabled only
for the Houdini major.minor it was built with) and `Box3D/dso`, `Box3D/config/Icons`, `Box3D/otls`, `Box3D/help`.
