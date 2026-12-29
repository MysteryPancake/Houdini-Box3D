# Source layout

Where each file lives and what it holds; `src/solver/`: [layout-solver.md](layout-solver.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

```
CMakeLists.txt        Options and the targets b3dop_core and Box3DDOP (plugin); includes the cmake/ modules
cmake/                CodeQuality.cmake: format and tidy targets; CoreTests.cmake: the core test exes;
                      HoudiniFind.cmake: which Houdini; Assets.cmake: the digital assets; Packaging.cmake: install
                      rules and the zip; HoudiniInstall.cmake: finds the Houdini install when HFS is not set;
                      HoudiniCompiler.cmake: compiler range check; PrintHoudiniInstall.cmake: prints that install
                      for the test launchers
build.sh / build.bat  Shortcuts for the two cmake commands (debug and RelWithDebInfo options, stale build/ reset)
test.bat              Runs the Houdini checks (tests/houdini/run_tests.py) with hython (Windows)
bench.bat             Runs the benchmarks (tests/bench/bench.py) with hython (Windows)
make_examples.bat     Builds the example scenes (tools/examples/make_examples.py) with hython (Windows)
extern/box3d/         Box3D submodule, the author's fork (MysteryPancake/Box3D-Fork; static lib, EXCLUDE_FROM_ALL)
src/                  The include root: includes are written "core/Box3DWorld.h" (bare name within a folder)
  core/               Houdini-free; built as b3dop_core and covered by the tests
    Box3DMath.h         Header-only: unit constants, finite checks, small copies, 3-vector and quaternion
                        helpers, xformPoint
    Box3DShapes.h       Header-only: shape math, packed-prim matrices, hashing
    Box3DQuadrics.h     Header-only: surface points for Houdini's quadric primitives (Sphere, Tube, Circle,
                        Metaball)
    Box3DJoints.h       Header-only: joint types, JointSettings, the joint parameter table
    Box3DSideFX.h/.cpp  SideFX's Glue / Hard / Spring / Bullet Soft / Cone Twist data -> Box3D joints
                        (mapping, frame offsets)
    Box3DGlue.h         Header-only: SideFX Glue's impulse model (spread over bonds, half-life, break on
                        strength or on a contact estimate)
    Box3DMotionMath.h   Header-only: drag and speed limits of the POP-style attributes (implicit drag, clamps)
    Box3DBreakRules.h   Header-only: a Break Thresholds entry, its frame rules and Variance
    Box3DGlueEstimateMath.h Header-only: the impulse estimate Bullet breaks glue on, per contact point
    Box3DCompound.h     Header-only: glue components (union-find), merging pieces into one body and splitting
                        its velocity
    Box3DCpu.h/.cpp     Physical performance core count (the solver's Threads default)
    Box3DRbdObject.h    Header-only: an RBD Object's own mass / friction / bounce / Bullet Data shape ->
                        whole-object settings
    Box3DWorld.h/.cpp   Pimpl wrapper over one b3World: the world's life (create, step), bodies and their
                        properties, mass, transforms, lazy poses; defines TaskRunner
    Box3DWorldShapes.cpp  Box3DWorld's shapes: box / sphere / capsule / cylinder / hull / mesh / height field,
                        copying and destroying them, outlines, filters, bounds
    Box3DWorldHulls.cpp   Hulls and fits: building a hull from points, the fit cache, pruning, statistics
    Box3DWorldContacts.cpp  Contact impulses and points, impulse / hit / move events
    Box3DWorldJoints.cpp  Box3DWorld's joint methods
    Box3DWorldInternal.h  The world's private state (Impl) and the conversions the Box3DWorld*.cpp files share
    Box3DWorldHulls.h     The process-wide hull and fit caches (HullLibrary, FitLibrary) and hull-building helpers.
                        With the Box3DWorld*.cpp files and Box3DSideFX.cpp (for <box3d/math_functions.h>) the only
                        files that include Box3D headers
    Box3DAffectorMath.h Header-only: affector (Static Object) transform math
    Box3DDebug.h        B3D_DEBUG_LOG / counters, compiled out unless BOX3DDOP_DEBUG (args still type-checked,
                        never evaluated)
  dop/                Houdini SIM_Data classes: the nodes and the world cache
    SIM_Box3DWorld.*    SIM_Data owning the shared world state (the rebuildable cache); the state itself is
                        solver/Box3DState.h
    SIM_Box3DData.*     Default-settings DOP node
    SIM_Box3DConRel.*   Box3D <Type> Constraint Relationship DOP nodes (one per joint type), parameters from
                        the table
    SIM_Box3DParms.h    Box3DParms: builds a node's parameter templates (tabs or simple folders, ranges, menus)
                        from a table
    SIM_SolverBox3D.*   The solver node: parameters, node messages and the solve loop (the parts are in solver/)
    SIM_Box3DRegister.cpp  initializeSIM() and newSopOperator(); includes UT_DSOVersion.h (exactly once, keep it here)
  sop/                SOPs only the assets use
    SOP_Box3DMovePieces.*  box3d_move_pieces: the Solver SOP's Geometry output
  solver/             Houdini data -> the Box3D world, the step and its write-back: layout-solver.md
examples/             Not in git: made by make_examples.py, holding only the example scenes it builds and cache/,
                      plus tests/: each Houdini check's saved scene (run_tests.py), and bench/: bench.py --hip's
                      scenes, Box3D and Bullet side by side
package/              Box3D.json.in: the Houdini package file the build configures; box3d.svg: the node icon, which
                      the build copies to config/Icons as DOP_<node name>.svg for every node
tools/                A folder per job:
  assets/             make_assets.py (the four asset builders in one hython, as the build does),
                      make_packed_object.py, make_configure_sop.py, make_constraint_properties_sop.py and
                      make_solver_sop.py (the assets; its inner builders are b3d_solver_*.py, the SOPs' viewer
                      states b3d_*_state.py, read as text by the builders, the assets' help cards
                      b3d_*_help.py, and make_dop_help.py for the compiled DOP nodes), b3d_hda.py (helpers the
                      builders share), b3d_prepare.py (input packing), b3d_materials.py, b3d_settings.py,
                      b3d_layouts.py (node placement), b3d_notes.py (sticky note sizes, also for the examples
                      and the checks' saved scenes)
  examples/           make_examples.py (the example scenes; its helpers scene_kit.py, and box3d_samples/: Box3D's
                      samples as scenes, a module per sample file)
  dev/                b3d.py (takes Houdini from HFS, the build's CMake cache or the install search; runs the checks,
                      examples, benchmarks or ctest on any OS), check_docs.py, tidy.py (the `tidy` target),
                      houdini_network_dump.py (dumps a node's networks to text),
                      agent_oracle.py (dumps what a solver does to the agents of SideFX's crowd ragdoll examples)
docs/agents/          Technical notes by area; CLAUDE.md is the index ("Where to look")
docs/images/          The README's pictures (bench.py redraws benchmark.svg)
tests/                The C++ and Houdini tests, and the benchmarks (layout-tests.md)
```

## Network dump

`tools/dev/houdini_network_dump.py` is not part of the build: run it in Houdini (Python Source Editor, a shelf tool, or
`main(node_path, out_path)` in hython) to write a node and everything inside it to a text file: the HDA's interface
and text sections, a hierarchy tree, and per network an ASCII layout, boxes, notes, wiring and each node's
non-default parameters (VEX, expressions, references). It dumps an unlocked temporary copy (`WORK_ON_COPY`), so the
scene's assets stay locked. This is how RBD Bullet Solver's and RBD Configure's packing were read for
`b3d_prepare.py`.
