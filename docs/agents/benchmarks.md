# Benchmarks

`tests/houdini/bench.py` and its scenes. How the project is built and tested: [build.md](build.md). The Solver SOP the
`box3dsop` kind runs: [solver-sop.md](solver-sop.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

`hython tests/houdini/bench.py` (or `bench.bat`, or `python tools/dev/b3d.py bench`) times scenes in the Box3D Solver
DOP (`box3d`), the Box3D Solver SOP (`box3dsop`) and RBD Bullet Solver (`bullet`, a DOP; `--kinds` picks); it is
not part of `run_tests.py` and nothing in it passes or fails. `--list` names the scenarios (`bench_scenes.py`: pile,
edit, collider, animated, joints, wall, fracture, breaking, objects, static, churn, hulls, features, concave,
heightfield, forces, particles, emission, agents), each with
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
  after the runs ("SOP against DOP": median ms per frame per phase, `box3dsop` over `box3d`). A scene that edits the
  DOP network itself has no SOP form, so `edit`, `objects`, `churn` and `forcedop` run in the DOP solvers only (as
  does `agents`).
* The chart (`bench_chart.py`) draws Bullet, Box3D and Box3D SOP bars per scenario. A scenario without `bullet`
  (`emission`) is marked (SOP): its Bullet is `bulletsop` and it has no Box3D DOP bar.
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
* Results go to `tests/houdini/out/bench/results/<scenario>.json` (`store`), written after every run of a solver: the
  latest record of each variant, kind and `--threads`, so a run replaces only what it ran. `sweep` in a record is
  whether its variant is in the scenario's current sweep (run without `--threads`): only those are charted, and they are
  dropped when the sweep no longer has them. `latest.svg` is redrawn from every file and copied to
  `images/benchmark.svg` (`README_CHART`), the README's chart. The ratio per phase to the replaced results is printed
  after the runs; `--compare` takes a file or a folder (a copy of `results/`) instead.
* `--repeat N` keeps the median run, `--threads N` sets `HOUDINI_MAXTHREADS`, `--budget` caps a run.
* `--hip` also saves each variant to `examples/bench/<scenario>_<key>-<value>.hip` (`--hip-only`: that and no timing),
  from one more hython child (`write_hip`): the scene built once per solver, objects named `box3d_...` / `bullet_...`
  (`b3dtest.OBJ_PREFIX`), each solver's in a network box, only the object showing the simulation displayed, and each
  solver's moved along +X (`tx`) past the previous one's frame-1 width. It is saved on frame 1 with no simulation cache.
* `fracture` is a Voronoi-fractured cube (Points from Volume) glued by the fracture's own constraints, dropped on the
  ground, in the DOP solvers (Assemble packs the pieces, a Constraint Network holds the Glue) and through the Box3D
  Solver SOP (`box3dsop`) or the RBD Bullet Solver SOP (`bulletsop`, not in its default kinds) (`sep`: smaller is more
  pieces). A SOP's frame time includes its Break Thresholds (`breaks 0` leaves them out), and with `updates 1` its
  Enable Attribute Update from SOPs (a SOP Solver over the whole network each step).
* `wall`'s ball is one of the bricks' pieces in every kind, as the Solver SOP has a single pieces object: with the
  simulation cache on, writing back the awake ball alone copies the whole wall's geometry (Copying Geometry), which a
  ball of its own would not.
* `breaking` is the fracture scene with a Glue Strength the landing breaks. Equal Strengths do not break equally in the
  two solvers ([todo.md](todo.md)), so the sweep has a Strength that breaks part of it and one that breaks every line.
* `concave` is a pile of jacks (three unconnected bars, a hull each). `heightfield`'s Static Object needs Mode Height
  Field for Bullet: without it the boxes fall through; Box3D reads the height volume either way. `forces` puts POP
  nodes before the solver (`POPS` in `bench_scenes.py`), in the Solver SOP's `dopnet/FORCES`.
* `particles` drops a pile onto a floor of POP particles (point affectors, born once on frame 1 by a POP Source) with
  no ground under it; `drift` moves them every step. Both piles rest on them at the same height, but only Box3D's is
  carried along by drifting ones (Bullet's stays where it landed), so the `drift` bars differ in work. DOP solvers only.
* `emission` is Emit RBDs in both Solver SOPs, its emitters 4 m apart and moved every frame so the pile stays below
  them. `agents` is SideFX's PinnedRagdolls example (`agent_oracle.load`) with a grid of agents instead of its line and
  no pins: Crowd Source places an agent per point only when its points input has no primitives (else it scatters).
* `objects` is the whole-object path (RBD Objects from an RBD Point Object), `static` a pile on a Static Object
  (`motion` none / move / deform), `churn` bodies dying (Enable Aging, every piece carrying an `id`: the solver would make
  one, but the scene sets its own) and, with `births 1`,
  appearing each frame (a SOP Solver; Box3D only). A scene built through the Solver SOP (`box3dsop`, and `bulletsop` in
  `fracture`) times the SOP cook (`Scene.sop`), with the inner DOP network as `dop`. `stage_times` then also lists
  each node directly in the asset as `sop:<name>` (`sop:dopnet` is the DOP network whole), so the asset's own SOP
  nodes show in the stage list. The Performance Monitor's tree follows node paths, not the cook order: a node's time includes
  its children (a subnet's contents) but not the nodes it pulls from, so the `sop:` rows add up to the asset's cook.
* Copy to Points takes no point attributes onto packed copies unless `targetattribs` / `applyattribs1` are set
  (`copy_packed`): without it every body is named by number and dynamic, and a constraint network matches nothing.
* A SideFX Hard / Soft / Spring node's Rest Length defaults to 1: anchors that start closer are pulled to it, which
  whips a chain of 0.5 m links across the scene in both solvers (Box3D harder). The `joints` scenes set it to 0.
* A scratch file named like a standard module (`types.py`) next to a hython script crashes hython at startup.
