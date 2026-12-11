# Benchmarks

`tests/bench/bench.py` and its scenes. How the project is built and tested: [build.md](build.md). The Solver SOP the
`box3dsop` kind runs: [solver-sop.md](solver-sop.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

`hython tests/bench/bench.py` (or `bench.bat`, or `python tools/dev/b3d.py bench`) times scenes in the Box3D Solver
DOP (`box3d`), the Box3D Solver SOP (`box3dsop`), RBD Bullet Solver (`bullet`, a DOP) and RBD Bullet Solver SOP
(`bulletsop`); `--kinds` picks. Everywhere they are named, the four are Box3D (DOP), Box3D (SOP), Bullet (DOP) and
Bullet (SOP) (`KIND_NAMES` in `bench_chart.py`). It is not part of `run_tests.py` and nothing in it passes or fails. `--list` names the scenarios (`bench_scenes.py`: pile,
edit, collider, animated, joints, wall, fracture, breaking, objects, static, churn, hulls, features, concave,
heightfield, forces, particles, emission, agents, sticky, pins), each with
parameters (`name:key=value,...`) and a default sweep.

* `box3dsop` runs the same scene through the asset (`sop_scene` in `bench_scenes.py`): a geo object of Object Merges
  of the scene's SOPs on the asset's inputs, the settings the DOP scenes put on DOP nodes set the way a user would in
  the SOP workflow: Box3D Configure for a piece's body and shape (the collider mesh's Static / Concave, the wall's
  ball velocity), Box3D Constraint Properties for Box3D's joint types (the joint's type and Breakable), the asset's
  own parameters for SideFX's joints (Glue Strength, Rest Length) and for the solver's settings (Substeps, ...).
  Static colliders and the ground are the Collision input (Collision Type Static), animated ones too (Animated, a
  wrangle on the input moves them), the static grid Collide As Static Object. Its frame is the SOP cook, so the
  difference to `box3d` is what the asset adds: the input preparation, Transform Pieces onto the pieces, the
  constraint outputs and Break Thresholds (on, as the asset ships; `breaks 0` turns them off). `bench.py` prints it
  after the runs ("SOP against DOP": median ms per frame per phase, `box3dsop` over `box3d` and `bulletsop` over
  `bullet`). A scene that edits the DOP network itself has no SOP form, so `edit`, `objects`, `churn` and `forcedop`
  run in the DOP solvers only (as does `agents`), and `emission` and `pins` in the SOPs only.
* `bulletsop` runs the same scenes through the same `sop_scene` (RBD Bullet Solver SOP takes the same four inputs).
  What Box3D Configure and Box3D Constraint Properties set is not applied to it: the ball's `v` is an attribute on the
  geometry as in the DOP scene, the collider meshes get Collision Geometry Representation Concave, and the heightfield
  is its Ground (Height Field), as it has no Collide As Static Object. The Box3D-only joints and settings
  (`BOX3D_KINDS`) are not run in it. Its Collision Type is `collision_initialstate`, `usespring` turns on Spring.
  Its Hard gets the Hard DOP node's CFM and ERP (`BULLET_SOP_JOINTS`): the SOP's 1 holds nothing.
* In `joints` both SOPs get the DOP node's Soft and Cone Twist settings (`SOP_DOP_DEFAULTS`). Cone Twist lines are
  `constraint_type` all: Bullet makes no joint otherwise. Soft's Distance Threshold is raised so no SOP breaks it.
* The chart (`bench_chart.py`) draws a bar per solver form a scenario ran in (the four of `KIND_NAMES`), averaged
  over the variants that ran all of them.
* Each scenario's `sweep` is sized for a Bullet frame of about 0.1 s in every variant, so the bars share a reference. The
  figure is the chart's (median frame), which falls on the edge between the fall and the settled pile in a 120-frame
  pile: keep box piles at 80 or 240 frames. How a solver scales with size is a run of its own (`pile:n=60000`).
* Each run is its own hython process: frames 1..N timed as `setFrame` plus the DOP cook, grouped into the scene's
  phases (median, p95, max per frame), then Reset Simulation and frame 2 again (`rewind`: the world rebuild; the
  forced `cook` is what makes it re-solve). Frame 1 is its own `first` phase: the scene's SOPs cook there and Box3D
  builds nothing yet (new objects are solved from frame 2).
* `hou.perfMon` records the solvers' stages (`Pre-Solve/...`, `Stepping Simulation/...`, `Post-Solve/...` are nested
  under the solver node; Bullet has none, only its node time), the time of every DOP node and, for a SOP
  solver, of every node directly in it (`sop:`). Stepping
  Simulation/Box3D Step is the time of Box3D's `world.step` (`solver.md`); the rest of the solver's stages are the
  plugin's own code, the part to optimise. A frame's total minus its nodes is the DOP engine.
* Results go to `tests/bench/out/results/<scenario>.json` (`store`), written after every run of a solver: the
  latest record of each variant, kind and `--threads`, so a run replaces only what it ran. `sweep` in a record is
  whether its variant is in the scenario's current sweep (run without `--threads`): only those are charted, and they are
  dropped when the sweep no longer has them. `latest.svg` is redrawn from every file and copied to
  `docs/images/benchmark.svg` (`README_CHART`), the README's chart. The ratio per phase to the replaced results is printed
  after the runs; `--compare` takes a file or a folder (a copy of `results/`) instead.
* `--repeat N` keeps the median run, `--threads N` sets `HOUDINI_MAXTHREADS`, `--budget` caps a run.
* `--hip` also saves each variant to `examples/bench/<scenario>_<key>-<value>.hip` (`--hip-only`: that and no timing),
  from one more hython child (`write_hip`): the scene built once per solver, objects named `box3d_...` / `bullet_...`
  (`b3dtest.OBJ_PREFIX`), each solver's in a network box, only the object showing the simulation displayed, and each
  solver's moved along +X (`tx`) past the previous one's frame-1 width. It is saved on frame 1 with no simulation cache.
* `fracture` is a Voronoi-fractured cube (Points from Volume) glued by the fracture's own constraints, dropped on the
  ground, in the DOP solvers (Assemble packs the pieces, a Constraint Network holds the Glue) and through the Box3D
  Solver SOP (`box3dsop`) or the RBD Bullet Solver SOP (`bulletsop`) (`sep`: smaller is more
  pieces). A SOP's frame time includes its Break Thresholds (`breaks 0` leaves them out), and with `updates 1` its
  Enable Attribute Update from SOPs (a SOP Solver over the whole network each step).
* `wall`'s ball is one of the bricks' pieces in every kind, as the Solver SOP has a single pieces object: with the
  simulation cache on, writing back the awake ball alone copies the whole wall's geometry (Copying Geometry), which a
  ball of its own would not.
* `breaking` is the fracture scene with a Glue Strength the landing breaks. Equal Strengths do not break equally in the
  two solvers ([todo.md](todo.md)), so the sweep has a Strength that breaks part of it and one that breaks every line.
* `concave` is a pile of jacks (three unconnected bars, a hull each). `heightfield`'s Static Object needs Mode Height
  Field for Bullet: without it the boxes fall through; Box3D reads the height volume either way. `forces` puts POP
  nodes before the solver (`POPS` in `bench_scenes.py`), in the Solver SOPs' `dopnet/FORCES` (Bullet's is `dopnet/forces`).
* `particles` drops a pile onto a floor of POP particles (point affectors, born once on frame 1 by a POP Source) with
  no ground under it; `drift` moves them every step. Both piles rest on them at the same height, but only Box3D's is
  carried along by drifting ones (Bullet's stays where it landed), so the `drift` bars differ in work. DOP solvers only.
* `emission` is Emit RBDs in both Solver SOPs, its emitters 4 m apart and moved every frame so the pile stays below
  them. `agents` is SideFX's PinnedRagdolls example (`load_crowd_example` in `b3dtest.py`) with a grid of agents instead of its line and
  no pins: Crowd Source places an agent per point only when its points input has no primitives (else it scatters).
* `sticky` is a pile whose pieces ask for sticky collisions (`minstickycollisionimpulse` 0), in all four kinds: the
  cost of collecting contacts and writing Glue lines each step ([sticky.md](sticky.md)). A Glue line between two boxes
  far from the pile gives the network a Glue kind. Bullet's own sticking is its solver's Sticky Collisions toggle (set on
  the DOP node, and on the solver inside the Bullet SOP). Both write about a line per piece at `points 1`: Box3D about a
  tenth more, as it sticks side contacts too (mostly speculative ones, with no penetration) where Bullet sticks only the
  stacking ones. Every piece, the ground and the Glue line's boxes need distinct names: a line names its anchors, and
  two pieces of one name are one anchor. The sweep leaves out the `impulse -1` baseline: without sticking Bullet churns
  the pile and is several times slower at the same `n`.
* `pins` is a pile with a share of its pieces pinned (`__pin`, [pins.md](pins.md)), in the two Solver SOPs only, as
  Bullet's pin solver lives in its SOP. A point wrangle on the pieces' input sets `__pin`: `mode hold` pins the same
  pieces from frame 1 (lines made once, then held: the velocity pass and the skipped plan), `mode waves` pins each
  piece for part of every period at its own offset (lines added and released every frame). In `waves` the Box3D SOP
  has Override Attributes from SOP on, which Bullet's has by default, so both read the animated attribute.
* `objects` is the whole-object path (RBD Objects from an RBD Point Object), `static` a pile on a Static Object
  (`motion` none / move / deform), `churn` bodies dying (Enable Aging, every piece carrying an `id`: the solver would make
  one, but the scene sets its own) and, with `births 1`,
  appearing each frame (a SOP Solver; Box3D only). A scene built through a Solver SOP (`box3dsop`, `bulletsop`) times
  the SOP cook (`Scene.sop`), with the inner DOP network as `dop`. `stage_times` then also lists
  each node directly in the asset as `sop:<name>` (`sop:dopnet` is the DOP network whole), so the asset's own SOP
  nodes show in the stage list. The Performance Monitor's tree follows node paths, not the cook order: a node's time includes
  its children (a subnet's contents) but not the nodes it pulls from, so the `sop:` rows add up to the asset's cook.
* Copy to Points takes no point attributes onto packed copies unless `targetattribs` / `applyattribs1` are set
  (`copy_packed`): without it every body is named by number and dynamic, and a constraint network matches nothing. A
  new attribute a scene sets on its pieces goes in that list. Merging pieces with others that have an attribute the
  pieces lack gives them 0 of it (`active` too: `sticky` sets it on its own).
* A SideFX Hard / Soft / Spring node's Rest Length defaults to 1: anchors that start closer are pulled to it, which
  whips a chain of 0.5 m links across the scene in both solvers (Box3D harder). The `joints` scenes set it to 0.
* A scratch file named like a standard module (`types.py`) next to a hython script crashes hython at startup.
