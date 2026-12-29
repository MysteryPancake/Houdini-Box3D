# CLAUDE.md

Technical notes for AI agents (and humans) working on this codebase: how the code works and why. Build and usage
instructions for users are in `README.md`; the user reference (attributes, shapes, joints) is in `docs/*.md`.

## What this is

A Houdini DOP plugin (HDK, C++17) wrapping [Box3D](https://github.com/erincatto/box3d) (Erin Catto's 3D rigid
body engine, C17, a git submodule in `extern/box3d`). It registers these `SIM_Data` classes:

| DOP name | Class | Role |
|---|---|---|
| Box3D Solver | `SIM_SolverBox3D` | Multi-object solver: one call per timestep with all its objects |
| Box3D Data | `SIM_Box3DData` | Per-object defaults (fallbacks for missing point attributes) |
| (hidden) Box3D World | `SIM_Box3DWorld` | Holds the live Box3D world; not a DOP node |
| Box3D <Type> Constraint Relationship | `SIM_Box3DConRel<Type>` | One per joint type: the joint's settings, named by `constraint_name` in a Constraint Network |
| Box3D Packed Object | (digital asset) | RBD Packed Object for Box3D: a SOP stage writes its settings as point attributes, built by `tools/assets/make_packed_object.py` |
| Box3D Solver (SOP) | (digital asset) | SOP wrapping a DOP network with the nodes above, built by `tools/assets/make_solver_sop.py` |
| Box3D Configure (SOP) | (digital asset) | Box3D Data's settings as point attributes, built by `tools/assets/make_configure_sop.py` |
| Box3D Constraint Properties (SOP) | (digital asset) | Joint settings as primitive attributes, built by `tools/assets/make_constraint_properties_sop.py` |

Design goals: Box3D's native performance (handle-based hot paths, no per-body hash lookups, threaded per-point passes
where safe) and Houdini Bullet behaviour (same attribute names and rules, as documented on the RBD Packed Object
page). The exception is sleeping and enabling, which follow Box3D's own model (`enablesleep`, `awake`, `enabled`; see
"Sleep and enable state"); Bullet's `bullet_want_deactivate`, `bullet_sleeping`, `bullet_ignore` and
`min_activation_impulse` are not read.

The code is largely LLM-written by an author still learning the HDK. Treat HDK usage with healthy skepticism.
No TODO or "unverified" notes in code comments, the README or other docs (see Documentation below).

## Documentation

Docs split by reader: `README.md` and `docs/*.md` are for people using the plugin in Houdini, `docs/agents/` is how the
code works. Before editing any of them read [docs/agents/doc-rules.md](docs/agents/doc-rules.md): the README rules are
hard limits (short, no implementation detail, the top part is the author's), and agent docs describe how the code works
now, not its history. What is unverified, broken or still to do lives only in `status*.md` and `todo.md`.

## Where to look

Load only the file for the area you are changing.

| File | Covers |
|---|---|
| [docs/agents/doc-rules.md](docs/agents/doc-rules.md) | Rules for editing the README, `docs/` and these notes |
| [docs/agents/layout.md](docs/agents/layout.md), [layout-solver.md](docs/agents/layout-solver.md) | File-by-file source layout (`src/solver/` in the second), the network dump tool |
| [docs/agents/layout-tests.md](docs/agents/layout-tests.md) | File-by-file layout of `tests/` |
| [docs/agents/build.md](docs/agents/build.md) | CMake options, build scripts, tests, the package |
| [docs/agents/houdini-install.md](docs/agents/houdini-install.md) | Which Houdini the build and test scripts use, the compiler check |
| [docs/agents/debugging.md](docs/agents/debugging.md) | RelWithDebInfo, Visual Studio and gdb, debug logging |
| [docs/agents/benchmarks.md](docs/agents/benchmarks.md) | The benchmarks: Box3D Solver DOP and SOP against Bullet, scenarios, options |
| [docs/agents/core.md](docs/agents/core.md) | `b3dop::Box3DWorld`: handle API, mass, filtering, settings |
| [docs/agents/core-shapes.md](docs/agents/core-shapes.md) | `Box3DWorld` shapes, hull cache, meshes, ground; `Box3DShapes.h`, `Box3DMath.h` |
| [docs/agents/solver-state.md](docs/agents/solver-state.md) | The shared world state (`SIM_Box3DWorld`, `Box3DSharedState`) |
| [docs/agents/solver.md](docs/agents/solver.md) | The solver step: order, substeps, forces, Glue and joint stages |
| [docs/agents/perf-monitor.md](docs/agents/perf-monitor.md) | The solver's Performance Monitor stages and how to name new ones |
| [docs/agents/solver-sync.md](docs/agents/solver-sync.md) | `syncObject`, the skip fingerprint, threading |
| [docs/agents/write-back.md](docs/agents/write-back.md) | `writeResultsBack`: point attributes, packed transforms, the mirror |
| [docs/agents/bodies.md](docs/agents/bodies.md) | Mid-simulation updates, building shapes, the rest transform |
| [docs/agents/double-precision.md](docs/agents/double-precision.md) | What stays exact far from the world origin |
| [docs/agents/body-features.md](docs/agents/body-features.md) | Per-attribute features: sleep, CCD, locks, filters, impacts, ... |
| [docs/agents/source-following.md](docs/agents/source-following.md) | Animated, launched and `deforming` pieces following their source SOP |
| [docs/agents/touch-data.md](docs/agents/touch-data.md) | Add Touch Data: `touchids` and its siblings from begin / end touch events |
| [docs/agents/sticky.md](docs/agents/sticky.md) | Sticky collisions: contact points that stick pieces, written as Glue lines |
| [docs/agents/pins.md](docs/agents/pins.md) | Pins (`__pin`): constraint lines from the world, as Bullet's pin solver |
| [docs/agents/motion-limits.md](docs/agents/motion-limits.md) | Drag, speed and acceleration limit attributes, Box3D's wind, and on Glue as One Body |
| [docs/agents/forces-affectors.md](docs/agents/forces-affectors.md) | Force DOPs, point `force` / `torque` |
| [docs/agents/static-colliders.md](docs/agents/static-colliders.md) | Static Object colliders: meshes, moving and deforming ones, height fields, particles, ground |
| [docs/agents/whole-object.md](docs/agents/whole-object.md) | RBD Object style bodies (one body per DOP object) |
| [docs/agents/agent-ragdolls.md](docs/agents/agent-ragdolls.md) | Crowd agents as ragdolls: bodies per rig transform, the arrays written back |
| [docs/agents/agent-ragdolls-bullet.md](docs/agents/agent-ragdolls-bullet.md) | What Bullet does with ragdoll agents, where ours differ, the tests |
| [docs/agents/joints.md](docs/agents/joints.md) | Joint types, settings table, `Box3DWorld` joint API |
| [docs/agents/joint-networks.md](docs/agents/joint-networks.md) | Constraint relationship nodes, networks, the fingerprint |
| [docs/agents/joint-breaking.md](docs/agents/joint-breaking.md) | Joints after the step: write-back, `next_constraint_name`, Break Thresholds |
| [docs/agents/joint-live-frames.md](docs/agents/joint-live-frames.md) | Live and local frames on the networks, upstream edits, moving world anchors |
| [docs/agents/joints-sidefx.md](docs/agents/joints-sidefx.md) | SideFX data (Glue, Hard, Spring, Soft, Cone Twist) mapped to joints |
| [docs/agents/glue-impulse.md](docs/agents/glue-impulse.md) | Glue's bond graph, break estimate, hits, spread and break |
| [docs/agents/cone-twist-motor.md](docs/agents/cone-twist-motor.md) | SideFX Cone Twist motors (crowd ragdoll motors and stiffness) |
| [docs/agents/glue-compound.md](docs/agents/glue-compound.md) | Glue as One Body (`gluecompound`) |
| [docs/agents/reference.md](docs/agents/reference.md) | Parameters, point attributes, node warnings, unsupported features |
| [docs/agents/assets.md](docs/agents/assets.md) | The digital assets' shared notes |
| [docs/agents/packed-object.md](docs/agents/packed-object.md) | Box3D Packed Object asset |
| [docs/agents/solver-sop.md](docs/agents/solver-sop.md) | Solver SOP: inner DOP network, collision, ground, forces |
| [docs/agents/solver-sop-io.md](docs/agents/solver-sop-io.md) | Solver SOP: input preparation, World Scale, guide |
| [docs/agents/solver-sop-outputs.md](docs/agents/solver-sop-outputs.md) | Solver SOP: the outputs and `box3d_move_pieces` |
| [docs/agents/solver-sop-emit.md](docs/agents/solver-sop-emit.md) | Solver SOP: Emit RBDs and Replicate RBDs |
| [docs/agents/solver-sop-ui.md](docs/agents/solver-sop-ui.md) | Solver SOP: parameter tabs, Visualization, Output, viewer state |
| [docs/agents/solver-sop-constraints.md](docs/agents/solver-sop-constraints.md) | Solver SOP: joint settings, Break Thresholds, constraint attribute updates |
| [docs/agents/constraint-properties.md](docs/agents/constraint-properties.md) | Box3D Constraint Properties asset |
| [docs/agents/configure.md](docs/agents/configure.md) | Box3D Configure asset |
| [docs/agents/status.md](docs/agents/status.md), [status-areas.md](docs/agents/status-areas.md) | Unverified |
| [docs/agents/todo.md](docs/agents/todo.md) | TODO, features to add to the Box3D fork |
| [docs/agents/sop-tests.md](docs/agents/sop-tests.md) | Writing Houdini tests on the Solver SOP, and what stays on the DOP |
| [docs/agents/piece-settings.md](docs/agents/piece-settings.md) | A piece's own shape, density, surface and filter; per-triangle mesh materials |
| [docs/agents/sample-ports.md](docs/agents/sample-ports.md), [code](docs/agents/sample-ports-code.md), [bodies](docs/agents/sample-ports-bodies.md) | Box3D's samples as example scenes: what is not ported, mapping a sample, checking a port, the helpers |

**Values that live in code stay in code.** Defaults, counts, thresholds and sizes are not copied into the docs: name
the constant or table and its file (`kMinParallelPoints` in `Box3DSolverInternal.h`, `kPropAttribNames` in
`Box3DAttribNames.h`). A number in a doc is only for a measurement or a fact about Box3D / Houdini that the code does
not hold. `python tools/dev/check_docs.py` checks that the `k...` constants and the relative links the docs mention exist.

## Layout

The full file-by-file map is [docs/agents/layout.md](docs/agents/layout.md) (the solver:
[layout-solver.md](docs/agents/layout-solver.md), the tests:
[layout-tests.md](docs/agents/layout-tests.md)). In short:

* `src/core/` is Houdini-free (built as `b3dop_core`, covered by the C++ tests); `Box3DWorld` wraps one Box3D world.
* `src/dop/` holds the `SIM_Data` classes: the solver node, Box3D Data, the constraint relationship nodes.
* `src/sop/` holds the hidden SOP the Solver SOP asset moves its Geometry output with.
* `src/solver/` is the solver's step: Houdini data into the world (point and object sync, shapes, forces, affectors)
  and the results back out. Joints are in `joints/`, glued groups in `compound/`. `Box3DState.h` is the shared state;
  `Box3DSolverInternal.h` what most of the solver's parts share.
* `tools/` holds a folder per job: `assets/` (`make_*.py` build the four
  digital assets), `examples/` (`make_examples.py`, with `scene_kit.py` and `box3d_samples/`, builds the example scenes
  into `examples/`, a git-ignored folder holding only its output, the tests' saved scenes in `examples/tests/` and the benchmarks'
  in `examples/bench/`) and `dev/` (`check_docs.py` checks the docs against
  the code; `tidy.py` is the `tidy` target; `b3d.py` is the cross-platform launcher).
* `tests/core_*.cpp` are the C++ tests (`ctest`); `tests/houdini/` the Houdini checks (`test.bat`, `run_tests.py`);
  `tests/bench/` the benchmarks (`bench.py`).

Layering (keep it):

1. Everything in `src/core/` knows nothing about Houdini, so the tests run without Houdini.
2. `SIM_*` files never include Box3D headers; they use `b3dop::Box3DWorld`.
3. `box3d` is linked `PRIVATE` into `b3dop_core`, so its defines (notably `BOX3D_DOUBLE_PRECISION`) cannot leak into
   plugin code.

## Commands (Windows)

* Build: `build.bat` (add `debug` for debug logging, `relwithdebinfo` for a debugger build:
  [debugging.md](docs/agents/debugging.md)), or `cmake -S . -B build` then `cmake --build build --config Release`
  (`--target Box3DDOP` for the plugin alone). Close Houdini first. The plugin lands in
  `C:\Users\<you>\Documents\houdini22.0\dso` and the assets in `...\otls`.
* C++ tests: `ctest --test-dir build -C Release`.
* Houdini checks: `test.bat <names>` (`test.bat --list` for the names; with none it runs everything, which is slow).
  `python -I tests/python/test_harness.py` needs no Houdini.
* Benchmarks: `python tools/dev/b3d.py bench <scenario>[:key=value,...] --kinds box3d,box3dsop` (scenarios and options: benchmarks.md).
* Docs: `python tools/dev/check_docs.py`. clang-tidy: `cmake --build build --target tidy`.

**`HOME` decides where Houdini looks.** On Windows Houdini uses `%HOME%` as its preferences folder when it is set, and
Git Bash sets it. Then Houdini (the plugin install, `hython`) uses `C:\Users\<you>\houdini22.0`, where the plugin is
not, and creates that folder. The symptoms are a plugin built into `C:\Users\<you>\houdini22.0` instead of
`Documents\houdini22.0`, `hython` failing with "Invalid node type name" for `box3d_*` nodes, and the asset build
warning that no node types exist. The CMake files (configure and the asset step, so `build.bat` and `build.sh`
need not), `test.bat` and `tools/dev/b3d.py` drop `HOME` themselves, so use them. Never start `hython` directly from
Git Bash: run `env -u HOME hython ...`, or `subprocess` with `HOME` removed from the environment. If a
`C:\Users\<you>\houdini22.0` folder appears, something ran Houdini with `HOME` set: delete the folder and find what did.

## Conventions and gotchas

* A `SIM_DopDescription` must live in zero-filled static memory (a function-local static, or placement new into a
  static buffer as `SIM_Box3DConRel::describe` does), never on the heap: heap ones crash Houdini 22 now and then in
  `SIM_DopDescription::computeLiveInput` (a member its constructor leaves unset).
* Box3D headers only in the `Box3DWorld*.cpp` files, `Box3DWorldInternal.h`, `Box3DWorldHulls.h` and
  (`math_functions.h` alone) `Box3DSideFX.cpp`; `UT/UT_DSOVersion.h` only in `SIM_Box3DRegister.cpp`; new `SIM_Data`
  classes registered in `initializeSIM`.
* The solver's parts live in `namespace box3dsolver`; what one part uses from another is declared in the header named
  after the file that defines it (`Box3DSticky.cpp`: `Box3DSticky.h`; default arguments there, not on the definitions).
  `Box3DSolverInternal.h` is only for what most parts use, as an edit to it rebuilds them all; joints and compounds have
  `*Internal.h` headers of their own. Small Houdini helpers used by several files go in `Box3DHoudiniUtil.h`, Houdini-free math (`kDegToRad`, `quatsDiffer`, `xformPoint`) in `Box3DMath.h`,
  shape math and hashing in `Box3DShapes.h`.
* A step's warnings are counted in `Box3DSharedState::diagnostics` (`add( Warning::... )`; their texts are one table
  in `Box3DDiagnostics.cpp`) and shown when the step ends, on the solver's node (first object, no prefix). Errors and
  one-off messages go through `SIM_SolverBox3D::message`.
* A `thread_local` is never captured by a lambda: naming it inside one that runs on the TBB pool (`UTparallelFor`,
  `box3dParallelFor`) gives each worker its own, empty one, which crashes or reads nothing. The scratch vectors
  kept between steps are `thread_local`, so bind a reference or pointer on the calling thread first
  (`std::vector<T>& v = vStore;`, `T* const data = v.data();`) and use that in the lambda; `Box3DWriteBack.cpp` has
  the pattern. Pass such a vector as a parameter to a helper for the same reason.
* VEX: `setpointattrib` / `setprimattrib` with a mode ("mult", "add") gives a float to only the first component of a
  vector attribute, and misbehaves on some (an impact's `position`). Scale a vector by reading it, multiplying and
  setting it again (or a `v@` binding where the attribute always exists); floats are fine in "mult".
* Anything kept in the world must be reconstructible from point attributes, or a scrub / reload loses it.
* Hull keys must always imply identical body-local points (`createHullWithKey` trusts them).
* Sanitize every new input path: Box3D asserts on non-unit quaternions and negative material values.
* Row-vector matrices on the Houdini side; never mix with column-vector math.
* Style: Box3D's own (`extern/box3d/.clang-format`: Microsoft based, tabs, 120 columns, spaces inside parentheses,
  includes regrouped), copied into the root `.clang-format`. Run `clang-format -i` (19.1.5, as Visual Studio 2022
  ships and CI pins) on every `.cpp` / `.h` file you create or change under `src/` and `tests/` before finishing,
  and don't hand-format or hand-align around it. A comment about one include goes after it on its line, so
  regrouping carries it along. Before committing, format the code with `cmake --build build --target format`; CI checks it
  with `--target format-check`. Never format `extern/` (it has its own `.clang-format`). Keep comments
  inside macros on their own line: a trailing comment after a `\` continuation gets wrapped into the macro. A
  comment too long to sit after its code goes on its own line above it.
* Casts: `static_cast<T>(x)`, never `T(x)` or `(T)x` (clang-tidy's `google-readability-casting`).
* Before finishing a change: the core builds with no warnings (`-Wall -Wextra -Wshadow -Wconversion`, MSVC `/W4`),
  `ctest` passes, `cmake --build build --target tidy` shows nothing in the files you touched (clang-tidy, `.clang-tidy`), and
  `python tools/dev/check_docs.py` passes. CI (`.github/workflows/ci.yml`) runs the same checks, clang-tidy only on
  the core and the C++ tests (the rest needs an HDK). Text files are UTF-8 with LF line endings (`.editorconfig`).
