# Status: unverified

What is unverified: here for the general items, [status-areas.md](status-areas.md) for Bullet comparisons, whole objects
and the assets. What is still to do: [todo.md](todo.md). Index and rules: [CLAUDE.md](../../CLAUDE.md). Keep each
item to a line or two; remove it once settled (the test that settles it is the record, not these files).

Last full run (Houdini 22.0.502, MSVC, the Box3D fork): every check passes, `baseline` included. Changes since have
been checked one test at a time under 22.0.508, with no full run. The INFO results are not pass marks.
What no script checks: Escape mid-step, the viewport, motion blur, how greyed-out parameters look.

## Unverified

* Cone Twist motor ([cone-twist-motor.md](cone-twist-motor.md)): Bullet's swing motor toward 60 degrees under 120 degree
  limits stalls at 4 to 6 degrees after three frames (Max Impulse 0.05, no gravity) where Box3D's carries on: why is
  not known.

**Not yet run in Houdini**

* Double precision ([bodies.md](bodies.md), "Double precision"): `far_world`, `far_world_joints` and `far_world_static`
  match the scene at the origin at x 1e6 and 5e6 (a box on a convex and a concave ground, joints of every type to a
  static piece or the world, Glue, a polygon Static Object collider still and moving). Not run far from the origin: Static Object
  colliders that are height fields, particles or a ground, nested packed pieces and the `pivot` rest path. RBD Packed
  Object's own `update_pivot` wrangle rounds `P` to float (VEX precision Auto), so use the Box3D Packed Object (its
  wranglers are 64-bit) for far scenes.

* A deforming collider's kept tree ([core-shapes.md](core-shapes.md), "Meshes"): `kMaxRefitCostRatio` is not tuned on a
  character or cloth, and its scrub drift is measured in the core only, not in Houdini.

* Static `compound` bodies (`createCompoundShape`, `addCompounds`): checked by `core_baked_compound`, the Compound samples
  (Simple, Spheres, Hulls, Tile Floor) and the Houdini checks `shape_kinds`, `compound_surface_midsim`,
  `compound_retype` (a packed point turning static and moving), `compound_rbd_object` (an RBD Object with its own Bullet
  Data, and with Box3D Data's Default Shape Compound, static and changing Body Type) and `default_shape_menus`. Not run:
  a compound with mesh children (the solver makes none).

* Packed Object Initial Object Type (`initialstate`): not checked are the Solver SOP's collision object (Custom) and the
  Pieces tab's Body Type greying out with the menu (hython's `Parm.isDisabled()` never evaluates conditionals: Auto
  Fit's reads False too, so only the UI shows it).

* Constraint Properties Use VEXpressions (`run_vexpressions`): not checked are the snippet menu
  (`vexpressionmenu.buildSnippetMenu` with our own key lists nothing unless snippets are saved under it) and the type
  folders' layout.
* Constraint Properties against RBD Constraint Properties: Bullet has no `next_<setting>` attributes, only
  `next_constraint_name` and `next_constraint_type`: the next type's settings are the type's own folder, under the
  plain names and with its scaling, where ours writes separate `next_<setting>` attributes with no scaling (the Box3D
  solver reads those). Bullet scales one integer, Glue's `propagationiterations`; ours has no integer scaling (Bullet
  scales no toggles or vectors). Randomize and Variance are on the Weld's two stiffnesses only, where Bullet has them
  on Glue Strength.
* The group / attribute menus beside the fields (`MENU_SOURCE` in `b3d_hda.py`, lists covered by `asset_menus`). Not
  checked: a multi-name field toggling picks in and out (a click), the menus on the Solver SOP's nested nodes, and the
  node's output (Inspector Attributes).

* Animated bodies following their source SOP (`followSourceSops`; `animated_follows_source` matches Bullet's P, `orient`,
  packed transform, `pscale` and collider size with source `orient` / `pscale`, 200 pieces, a Start Frame of 5 and
  a source that never moves). The Solver SOP's collider follows too: its context geometry
  resolves to a SOP node inside the asset (`solver_sop_animated_collision`).
* A Solver SOP piece whose input SOP moves: the Geometry and Proxy outputs match RBD Bullet Solver SOP for kinematic
  and dynamic pieces (`solver_sop_moving_input`). Still different for an `animated` piece with `deforming`
  (`solver_sop_moving_deforming`): Bullet's body stays put and Box3D's follows (both draw the current input).
* `deforming` pieces taking their input's shape (`solver_sop_deforming_geometry`): Bullet also moves `pivot` and
  `P` to the new centre of mass, Box3D to the input's point, so the two differ for a lopsided change of shape.
  A moving static concave piece gives what rests on it no velocity (not compared with Bullet), and after a world
  rebuild a moving static piece's first step has none either (its body is made static, and retyped the step after).
* `deforming` set only inside the simulation (a SOP Solver), not on the Solver SOP's input: the body takes its source's
  place, but the Geometry and Proxy outputs read the input's flag and draw the piece offset by the source's motion.
  Not compared with Bullet.
* No test changes a source's wiring alone (checked once by hand). A reload of a source-moved static piece has not been
  run in Houdini.
* Set late, a `deforming` piece whose source changed shape alone (not moved) is not taken until the source changes
  again (`solver_sop_deforming_late_bullet` covers a moved one only).

* A box landing flat at speed tips slightly in Box3D and Bullet's does not: a 1 m cube dropped 2.5 (about 7 m/s)
  tilts up to 0.95 degrees on the bounce and ends about 0.1 to the side (Bullet: 0.32 degrees, 0.002), glued or not,
  packed or RBD Object, any thread count, with or without bounce, Continuous Collision or contact recycling; dropped
  0.1 it lands level in both. It grows with the overlap a fast landing makes (a lower Overlap Push Speed halves it), so
  it is Box3D's contact solve, which works a manifold's points one after another (`contact_solver_wide.inl`), not the
  wrapper. `bullet_computecom_cases`' glued chunk ends 1.5 degrees from Bullet's after landing, on the DOP and the
  Solver SOP; its allowance there is 2 degrees.

**Build**
* Linux plugin build (only the core builds in CI): `build.sh`, gcc warnings in `src/dop` / `src/solver`, the dso and
  icon copies, `hython tests/houdini/run_tests.py`.
* The Houdini-side files (`src/dop`, `src/solver`, `src/sop`) have been through clang-cl with `-Wall -Wextra -Wshadow
  -Wconversion` on Windows (no warnings but `-Wsign-conversion` ones in `SOP_Box3DMovePieces.cpp`, `Box3DAgent.cpp` and
  `Box3DJointRead.cpp`, which gcc's `-Wconversion` does not enable in C++), not through GCC.
* The Threads default (`performanceCoreCount`) on macOS (`hw.perflevel0`) and ARM Linux (`cpu_capacity`).

**Houdini behaviour**
* Escape mid-step: the step is discarded and re-cooked, earlier frames stay cached, the re-cook rebuilds once.
* Data ids surviving the DOP copy between timesteps (the sync skip; debug log `scan skipped`); our own writes not
  looking like edits (debug log `full scan, changed:`).
* `SourceSummaryCache`: a packed source edited in place without bumping its data ids would give a stale hull. hython
  cannot make one (an edit through a SOP gives a new unique id: `source_edit_hull`).
* Box3D's tasks on Houdini's TBB pool with several DOP networks or threaded SOPs cooking at once.
* The ground guide (`build_ground_guide`, test `solver_sop_ground_guide` checks the geometry): not seen in a viewport,
  so whether the ground box is drawn solid and transparent like the collider geometry under `gl_wireframe` -1.
* Box3D Data's Default Shape menu and the Packed Object / Configure menus built from it, opened in Houdini's UI
  (`default_shape_menus` checks their entries and what Plane and Cylinder write).
* `bullet_georep` `plane` on a packed piece (`ShapeType::Plane`, `buildShapes`): `bullet_plane_piece` has a box rest
  on it at the piece's height (through the piece's origin, +Y, as a Ground Plane). A box dropped on it in Bullet fell
  through, so there is nothing to compare against. A piece turning moving mid-simulation rebuilds as a box.
* Ground: a tilted ground (a Ground Plane DOP, or a Static Object set to Implicit Plane: `static_implicit_plane`) has a large
  broad-phase box, so every body in the world keeps a cheap contact with it. A box in a 90 degree trough of two
  grounds with the default friction wedges slightly high (`ground_plane`: 0.82 against 0.71), and sits flat with a
  friction of 0.2.

**Geometry and constraints outputs** (`SOP_Box3DMovePieces`, tests `solver_sop_fast_transform`,
`solver_sop_move_pieces_kept`, `solver_sop_fast_constraints`)
* The viewport redrawing during playback: the node manages its own data ids, and the tests read geometry in hython only.
* The constraints output's fast path is checked on Distance lines, a network with a line of every joint type
  (`solver_sop_fast_constraints`) and the benchmarks' Glue networks, not on ones edited by Constraint Properties.

**Box3D Configure** (`tools/assets/make_configure_sop.py`, tests `configure`, `configure_packs`)
* The packing (`b3d_prepare.py`): Transfer Groups carrying primitive groups onto the pieces, the Assembles' path /
  fragment parameters from the asset, geometry-only and proxy-only inputs.
* The group selection button, labels hidden on the checkboxes.
* The viewport bar and the state load in Houdini. Not checked: the Visualize colours, the histogram's contents on real
  pieces, the Output SOP with index -1 and the callbacks that switch to it.

**Data hint for Box3D Data** (`initializeSIM`, test `no_subdata_warnings`)
* Hints are for the exact types Houdini reports for the Geometry (`SIM_SopGeometry`, `SIM_GeometryCopy`). Not known:
  whether a hint on one type is also found for a subclass, so a Static Object's or another cached Geometry may need its
  own.

**Box3D Constraint Properties** (`tools/assets/make_constraint_properties_sop.py`, test `constraint_properties`)
* The viewer state (`b3d_constraint_properties_state.py`: selector, rotation handle, hotkeys, HUD, guides) is written
  from a dump of RBD Constraint Properties and never run in a viewport. Only its stash and network are checked
  (`constraint_properties_edit`). Not known: whether the selector picks a line with a click and with a box, whether the
  handle's Euler order matches the stored quaternion on every rotation, the guide colours and size.
* Not done: the wheel edits only the spherical joint's `motor_velocity` (the other motor
  settings are multiplying floats), and Toggle Motor does not cover the Wheel joint's spin motor.
