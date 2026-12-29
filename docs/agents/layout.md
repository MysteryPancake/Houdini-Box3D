# Source layout

Where each file lives and what it holds. Index and rules: [CLAUDE.md](../../CLAUDE.md).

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
  solver/             Houdini data -> the Box3D world, the step and its write-back, used by the solver
    Box3DState.h           Box3DSharedState: the world, mirrors, sync and write-back scratch, and each feature's
                           state (solver-state.md)
    Box3DStepOptions.h     The solver's parameters and the step's times, filled once per step
    Box3D<Feature>State.h  A feature's part of the state: Glue, Impact, Motion, Pin, ShapeExport, Source, Sticky,
                           Touch (joints' and compounds' are in their folders)
    Box3DMemory.h          What the memory estimate is added up with
    Box3DBodyState.h       The body mirror and its map, per-object sync records, point slots and writes,
                           affector bodies
    Box3DAttribNames.h     The point attributes the solver reads, by name (PointAttrs and the prop markers come
                           from it)
    Box3DSparsePoints.h    Settings kept for the points that have them (motion limits, sticky, pins): read again when
                           the attributes' data ids change, found by point offset
    Box3DSolverInternal.h  What most of the solver's parts share (namespace box3dsolver): Escape checks, parallel
                           loops, PointAttrs
    Box3D<Part>.h          What Box3D<Part>.cpp declares for the other parts (also in box3dsolver)
    Box3DPointWrite.h      What the files writing point attributes after the step share (point offsets, runs by object)
    Box3DSourceSync.cpp    Animated and deforming bodies following their source SOP (`followSourceSops`)
    Box3DShapeBuild.cpp    Packed primitives, collision source geometry (pieces, summary cache), buildShapes
    Box3DPointSync.cpp     One body per point: point state, fingerprint, the slot passes, syncObject
    Box3DPointShapes.cpp   A point's shape plan (`planShapes`): size keys, primitive overrides, shape signature
    Box3DPointBody.cpp     Body settings (dynamic props, mass, type), what a changed setting does, making a body
    Box3DWholeObject.cpp   One body per DOP object (RBD Object etc.): sync and Position write-back
    Box3DAgent.cpp         Crowd agent ragdolls: a body per rig transform, the per-transform arrays
    Box3DWriteBack.cpp     After the step: writeResultsBack (awake bodies and whole objects back to their points)
    Box3DImpacts.cpp       After the step: Impacts data (collectImpacts, recordImpacts)
    Box3DPostStep.cpp      After the step: queued point writes, merged move events, aging, dead points
    Box3DForces.cpp        Force DOPs and point force / torque
    Box3DMotion.cpp        Drag and speed limit attributes: `refreshMotion`, `applySpeedLimits`, `clearMotionInputs`
    Box3DPieceNames.cpp    A piece's `name` as the lines the solver adds name it (sticky, pins)
    Box3DPins.cpp          After the step: `__pin` lines on the networks and pinned pieces stopped (`updatePins`)
    Box3DDiagnostics.cpp   A step's warnings: the counts the parts add to and the table of their texts
    Box3DGuide.cpp         The solver's guide geometry: every body's collision shapes
    Box3DContactExport.cpp Export Contact Points: the last step's manifold points as data on each object
    Box3DGlueEstimate.cpp  Glue's break estimate for a step's contacts (what Bullet breaks glue on)
    Box3DGlueFilter.cpp    No contacts between the pieces of a glue group (`applyGlueNoCollide`)
    Box3DAffectors.*       Affector objects (Static Object DOP etc.) -> static colliders
    Box3DPointAffectors.cpp Affectors that are points only (POP particles) -> a sphere per point
    Box3DHoudiniUtil.h     Shared Houdini helpers: writable geometry, object by id, 4x4 to array, Euler to
                           quaternion, options of SIM data by name (box3dDataOption), the threaded loop
                           (box3dParallelFor)
    Box3DHoudiniTasks.h    TaskRunner on Houdini's TBB pool (UT_TaskGroup). Only SIM_Box3DWorld.cpp includes it
    joints/             Constraint networks and their joints
      Box3DJointState.h      Joint entries (and what few joints keep) and their table, Glue nodes, constraint kinds
                             and networks
      Box3DJointSync.*       Constraint networks -> Box3D joints: the pass that makes, updates and removes joints,
                             `syncJoints`, the Glue lists
      Box3DJointRead.cpp     Reading a network: its fingerprint, settings and SideFX attributes, the
                             table of constraint kinds
      Box3DJointAnchors.cpp  Where a joint's anchors are (point / vertex / fragment anchors, rest frames)
      Box3DJointSyncInternal.h  What those three share (namespace `jointsync`); the network access, sticky and pins
                             use it too
      Box3DJointBreak.cpp    After the step: Glue, breaking, feedback and live frames written onto the networks
      Box3DJointThresholds.cpp  Break Thresholds: a network's entries from its SOP, the primitives they take
      Box3DJointNetwork.*    What every reader and writer of networks shares (sticky and pins too): attribute names,
                             network geometry, what the next sync makes of our writes, the lines the solver appends
    compound/           Glued groups run as one body (`gluecompound`)
      Box3DCompoundState.h   Compound members and the compound (glued groups run as one body)
      Box3DCompoundSync.*    Glued groups as one compound body (`gluecompound`): merge, dissolve, shrink,
                             `syncCompounds` (the public functions are declared in the .h)
      Box3DCompoundPieces.cpp  Per-step piece queries: moves, live poses, glue hits, state and force for Force DOPs
      Box3DCompoundJoints.cpp  Joints on parked pieces, copied onto their compounds (`carryCompoundJoints`)
      Box3DCompoundInternal.h  What those three share (namespace `compoundsync`); the glue estimate and sticky use it too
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
