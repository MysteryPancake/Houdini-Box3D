# Porting Box3D's samples to example scenes

How Box3D's own samples (`extern/box3d/samples`) become Houdini scenes built by `tools/examples/make_examples.py`. A
builder is registered per ported sample (`SAMPLES` in `box3d_samples/common.py`, `make_examples.py --list`); each
builder's `# Port notes:` comment says what differs from the sample. Index and rules: [CLAUDE.md](../../CLAUDE.md).

## The samples

* Each sample is a `Sample` subclass in `samples/sample_<file>.cpp`, registered by a static
  `RegisterSample( category, name, Create )` (`sample.cpp`). The app's menu groups by the category string, which
  matches the file (`sample_joint.cpp` is "Joints"), except Raycast Vehicle: category "Vehicle", in `sample_issues.cpp`.
* Shared scene builders live in `extern/box3d/shared/` (C): `benchmarks.c` (pyramids, rain, washer, junkyard, village,
  trees, spinner, sleep), `human.c` (the ragdoll), `mesh_drop.c`, `determinism.c`, `ghost_collisions.c`.
* A sample builds its world in its constructor; `Step()` may script it per step (kinematic targets, forces, spawning);
  `UpdateGui()` sliders and `Keyboard()` change it live; `Render()` draws readouts. Box3D's sample app steps at 60 Hz
  with 4 substeps (`SampleContext` in `sample.h`) and gravity (0, -10, 0) (`b3DefaultWorldDef`).
  `AddGroundBox( extent )` is a static box whose top is at y = 0: the Solver SOP's Ground Box in the ports (`Bodies.ground`).
* 213 registrations, two of them compiled out (`#if 0`: Benchmark / Large World's first copy, Ragdoll / Pose) and one
  only with `BOX3D_INTERNAL_BENCHMARKS` (Benchmark / SAT vs GJK).

## What is not ported

Every sample that simulates something is ported, apart from those [todo.md](todo.md) lists to port. The rest have no
builder, by reason:

* No simulation, only queries or geometry tools: all of Collision, Manifold, Geometry, Tree and Replay; Benchmark's
  Height Field, Hull and SAT vs GJK (the last only with `BOX3D_INTERNAL_BENCHMARKS`); Bodies / Cast; Mesh's Height
  Field, Viewer and Creation Benchmark; Issues' Hull Crash and Thin Slab Hull.
* Sensors, the character mover and the tire joint (not supported on purpose: [reference.md](reference.md)): Benchmark /
  Sensor, all of Character, Events' Sensor Visit and Sensor Hits, Vehicle / Wagon.
* Keyboard control: Events / Contact, Compound / Village, Raycast Vehicle.
* World queries during the run: Determinism / Query Spawn.
* Compiled out of Box3D (`#if 0`): Benchmark / Large World's first copy, Ragdoll / Pose.

## Common patterns

* A kinematic body is an animated piece; a body of several shapes is named pieces of one
  `concave` packed shape (`Bodies.parts`: capsule and sphere parts by `bullet_georep`, a part's density by
  `densityscale`); a scripted step is keyed parameters, a
  SOP Solver writing point attributes, or pieces appearing at a frame; an explosion is starting `v` / `w`
  (`Bodies.explode`); a baked static compound is a `compound` body of named pieces (`baked_compound` in `compound.py`), meshes aside; a sample where nothing moves until you
  Shift-click in its window fires the app's balls by Emit RBDs (`launcher` in `compound.py`); a wind that changes
  each step is a step script writing `wind`. Per-triangle mesh materials are named pieces
  of the mesh with their own `friction` / `tangentvelocity` ([piece-settings.md](piece-settings.md)): Box3D sets them
  by built-triangle number, which a program linked with Box3D maps back to the source's faces (Conveyor Mesh).
* Readouts the samples draw (energy, ghost counts, hashes, profile counters) are not reproduced. The port notes (below)
  say what is dropped; the sticky note says what to look at instead. Contact points a sample draws are the Solver SOP's Show Contact Points (`contact_points`).

## The notes

A scene's sticky note is for the person opening it: `finish(about=..., try_=...)` says in plain language what the scene
shows and what to try, with no function names, attribute jargon or Box3D source files. How the port differs from the
sample, and how closely it follows Box3D (the comparison in "Checking a port"), is for maintainers: a `# Port notes:` comment above
the sample's `finish` call. Notes several samples share are comment blocks named like their old constants
(`RAGDOLL_PORTED` in `ragdoll.py`), which the samples' comments refer to.

## Output layout

* `examples/<category>/<sample>.hip`, both snake case from the registration
  (`stacking/card_house.hip`, `joints/ball_and_chain.hip`, `issues/sbox_mover.hip`, `robustness/high_mass_ratio_1.hip`).
  The category folder is the menu's, so the folders read like Box3D's sample browser; with Raycast Vehicle not ported,
  category and source file agree. Names repeated across categories (Mesh Drop in Benchmark, Continuous, Determinism)
  stay apart by folder. The category folders sit beside `cache/`, a name no Box3D category has.
* The nine existing scenes are `examples/<number>_<name>.hip`; data the builds make or copy goes in `examples/cache/`.
* Failed builds save `<sample>_FAILED.hip` as the scenes do.

## Code organisation

The modules and helpers (`scene_kit.py`, `box3d_samples/`, `common.py`, `human.py`) and the build command:
[sample-ports-code.md](sample-ports-code.md).

## Checking a port

A port is checked against Box3D itself: a small C program linked with `build/box3d/src/Release/box3d.lib` (compiled
with `NDEBUG`) builds the sample as its C++ does, steps it at 60 Hz with 4 substeps and prints the same measurements
as a hython script reading the scene's DOP object each frame (rest heights, rebound peaks, distances travelled).
The port notes state only what that comparison showed.

* The program needs `/MD` (the library's runtime). A packed point's `P` is the body origin
  (`b3Body_GetPosition`, not the centre of mass), and frame f is the state after f - 1 steps.
* `b3MakeQuatFromAxisAngle` uses approximate sine and cosine (`b3ComputeCosSin`): its quaternion for -1.15 pi about y is
  0.19 degrees off the exact one, which moves a large turned body's far parts by 0.2 m. The ports use the exact angle; the
  checking program uses it too (its own `sin` and `cos` for the quaternion), or the two scenes differ in where things are.
* Ties between contact points can go the other way in Houdini (Hollow Box: one of four side cylinders drifts down
  where Box3D's drifts up), as the hull's vertex order differs; the port notes say so.

## Mapping a sample

* Bodies: static -> `active 0`; kinematic -> an animated piece (`active 0`, `animated 1`,
  a stream whose VEX poses it by `@Time`: the pose at T is Box3D's after the step ending at T); dynamic -> `active 1`. `linearVelocity` /
  `angularVelocity` -> `v` / `w`; `gravityScale`, `linearDamping`, `angularDamping`, `enableSleep`, `isAwake`,
  `isEnabled`, `allowFastRotation`, `fixedRotation`, `enableContactRecycling` -> `gravityscale`, `lineardamping`,
  `angulardamping`, `enablesleep`, `awake`, `enabled`, `fastrotation`, `fixedrotation`, `contactrecycling`; `isBullet`
  -> `fastobject`;
  `safetyFactor` -> `ccdthreshold`. Box3D's default density is `BOX3D_MATERIAL`'s.
* Materials: `friction`, `restitution`, `rollingResistance`, `tangentVelocity` -> `friction`, `bounce`,
  `rollingresistance`, `tangentvelocity`. Filters: `categoryBits`, `maskBits`, `groupIndex` -> `collision_categorybits`,
  `collision_maskbits`, `collision_groupindex`.
* Joints: one network polyline per joint, each end at its frame's world position (the same point but for a distance
  joint's anchors), `orient` the frames' rotation on both ends (a revolute turns about the frame's z, a prismatic
  slides along x, as in Box3D); frames that start apart (`localFrameA` and `localFrameB` not meeting, as the
  ragdoll's) give each end its own (`orient_b`, and a position of its own). Frames that differ only by a free turn (the wheel's spin axis) make the same joint.
  A joint to the sample's ground or mesh body names that body (`ground0`, `drum`), not the world, when its other body
  touches it: a joint's bodies do not collide (Door's bottom edge, Spinner's paddle ends).
  One relationship node per distinct setting (`joints.node`: its Data Name its own name), which `finish` puts on the
  Solver SOP's own settings when its type is used once and on the lines as primitive attributes otherwise
  ([sample-ports-code.md](sample-ports-code.md)), or primitive attributes named like the parameters (Attributes Replace Values). `hertz` is
  Stiffness, angles and angular velocities in degrees, `constraintHertz` -> `constraint_stiffness`,
  `forceThreshold` / `torqueThreshold` -> Breakable (Box3D only reports them; the samples destroy the joint).
  A sample's joint sliders and checkboxes are the node's parameters, set to the sample's starting values.
* World: `subStepCount` -> Constraint Iterations (Substeps stays 1: one Box3D step a frame; Hinge Joint Motors and Bricard
  Linkage use 16, which lets a joint's 240 Hz Constraint Stiffness stand); `b3World_SetGravity` -> Gravity;
  `SetContactTuning` -> the contact parameters; restitution threshold -> Bounce Threshold; Isotropic Inertia Tolerance -> Near-Sphere Tolerance; contact recycle distance -> Contact Recycle
  Distance. Joint tuning has no world setting: Constraint Stiffness per node.
* GUI sliders: the defaults are baked in; the one worth playing with becomes a spare parameter on the pieces' object, as
  Count in `scene_many_bodies`. Radio buttons that pick a body are `Bodies.choice`: a stream per option (`merged=False`)
  into a Switch SOP read from a menu on the geometry object's Sample tab (Mesh's Shape). Parameters a sample changes at a
  time become keyframes (`finish(keys=...)`; joint settings are live); a joint setting it changes every step, a
  primitive attribute on the network (`finish(network_vex=...)`).
* Sticky note: what the sample shows, `Box3D sample <Category> / <Name> (samples/sample_<file>.cpp)`, what was
  changed for the port, and what to try.
