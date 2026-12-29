# Box3D Solver SOP asset: network

The SOP's inner DOP network, inputs, collision, ground, forces, input preparation and outputs. Its parameters, tabs and
viewer state: [solver-sop-ui.md](solver-sop-ui.md). Its break thresholds:
[solver-sop-constraints.md](solver-sop-constraints.md). The Packed Object it contains:
[assets.md](assets.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

## Box3D Solver SOP asset

`tools/assets/make_solver_sop.py <out.hda> [<packedobject.hda>]` builds `box3d_solver` in the SOP table (the DOP of the same
name is another table), after the Packed Object, which it installs first. The module docstring draws the network. Four
inputs (Geometry, Constraints, Proxy, Collision) and four outputs (Geometry, Constraints, Proxy, Simulation Points).
* A SOP-level DOP network whose inputs 0-2 are the simulated pieces (Geometry, or Proxy when connected), Constraints
  and Collision, read inside by the objects' Geometry Source (`CONTEXT_GEOMETRY`: First and Third Context Geometry, as
  RBD Bullet Solver's, the SOP Path empty). Pieces and collision are Box3D Packed Objects, Use Object Transform off
  (SOP space). Unconnected inputs are switched out by point count, so an empty input counts as unconnected everywhere
  alike: SOP Switches with the input's `IN_*` null as spare input and `npoints(-1) > 0`, DOP Switches with
  `npoints(opinputpath("..", i)) > 0` (the DOP network's inputs; collision also needs Enable Collision Geometry), as
  RBD Bullet Solver does.
* Ground Collision (`b3d_solver_ground.py`, Collision tab, a collapsible folder with Ground Type as its header, as RBD
  Bullet Solver's): `useground` None / Ground Box / Height Field drives a DOP Switch (`switch_ground`) over a Null, a
  Ground Plane (Position `ground_pos` x World Scale, Rotation `ground_rot`) and a Static Object (SOP Path the
  `GROUND_HEIGHTFIELD` null, Use Deforming Geometry `ground_animategeo`, Collision Detection Volume, Mode
  Heightfield). The SOP side is an Object Merge of the Height Field parameter (`groundheightfield`, set after the
  promotion by `finish_ground`), a HeightField Transform for World Scale and a Switch. A Box3D Data (`ground_data`,
  Set Initial) after the Switch takes Friction, Bounce, Rolling Resistance and Conveyor Velocity from the Physical
  folder (`ground_*`, templates cloned from the node, Conveyor Velocity scaled by World Scale). Both go through a
  Merge with the pieces (mutual affectors) and arrive as affectors ([static-colliders.md](static-colliders.md)): the
  Ground Box (a Ground Plane DOP) as a ground box, the Static Object as a height field. The box's Size is the solver's
  `groundsize` (Box Size), pulled out of the DOP's Advanced tab into this folder after Rotation (`add_ground_size` in
  `make_solver_sop.py`, shown for Ground Box) and scaled by World Scale (`SCALED_SETTINGS`). The guide (RBD Bullet
  Solver's, read from its dump; `build_ground_guide`): a Ground Box is the Ground Plane DOP's display grid (DOP Import
  `import_ground_plane` of the object `groundplane`, Geometry Data Path `DisplayGeometry`, scaled back by
  `unscale_ground_plane`) merged (`merge_ground_box`) with the collision box on top (`ground_box`, Size and Position /
  Rotation read from the outer parameters, top face on y = 0, then `pose_ground_box`, in the inputs' units, not
  dimmed). Show Ground as (`shadeground`: Solid, Wireframe, default Wireframe) picks polygons or lines for both
  (`switch_ground_plane_style` / `ground_plane_lines`, `switch_ground_style` / `ground_box_edges`). A Height Field is
  the DOP Import `import_ground_field` of the same object (Geometry Data Path `Geometry`), scaled back by a
  HeightField Transform. Then `switch_ground_guide` on `useground * showground` and `switchif_beforestart_ground`,
  into `merge_guide` (so `guide_wireframe` applies to it as to the rest). Show Ground and Show Ground as are the
  Visualization tab's Ground folder (`ground_visualization`). No Collision Padding or Dynamic Friction Scale (nothing
  in Box3D). Tests `solver_sop_ground`, `solver_sop_ground_guide`.
* Collision: Default Shape Convex Hull. Collision Type (Static, Animated default, Deforming) drives Body Type
  (Kinematic unless Static) and the collision Packed Object's Overwrite Attributes from SOP (on unless Static), so the
  SOP is re-imported each step and the solver turns pose changes into kinematic targets; Deforming also sets
  `deforming` on the colliders (`collision_deforming`, an Attribute Create behind `switch_collision_deforming`, which
  also takes it to put 0 over the input's own). Both are the Packed Object's own
  parameters, so the nested asset stays locked. A point with `active = 0` and no `animated` stays static.
* Collide As (`collisionsource`: Packed Pieces, Static Object): a `switch` (`collision_source`) between the
  `collision` Packed Object and a Static Object (`collision_static`, SOP Path the `COLLISION_STATIC` null) through a
  Box3D Data (`collision_static_data`, Set Initial). The null follows `collision_unpack` (an Unpack SOP, since
  affectors ignore packed primitives) on the World Scale'd Collision input, also the DOP network's fourth input
  (`DOP_STATIC`): the `use_collision` Switch counts that input's primitives (a height field has no points) instead of
  the packed collision's points. `switch_collision_static` leaves the null empty unless Enable Collision Geometry is on
  and Collide As is Static Object, since the DOP network cooks all its inputs every frame. `switch_collision_packed`
  empties the packed collision the other way round.
  Use Deforming Geometry follows Collision Type Deforming only; Animated does not move a Static Object.
  The collider's Material settings (`GROUND_MATERIAL`) link to both Box3D Data nodes; Shape and
  Contacts are disabled for a Static Object. Static Object keeps its default Collision Detection (a height field and a
  mesh both arrive as affectors, [static-colliders.md](static-colliders.md)). Test `solver_sop_collision_static`.
* The constraints are the pieces object's `ConstraintGeometry`, as a Constraint Network DOP with Attach Internal
  Constraints to Object (RBD Bullet Solver's) makes it, but from a SOP Geometry DOP of our own (`constraint_geometry`,
  Data Name `ConstraintGeometry`, SOP Path the second context geometry, Set Initial unless Overwrite with SOP): the
  Constraint Network's attached mode is that node plus a Modify Data that sets `enablematchbyattrib` /
  `matchbyattrib` (which Box3D does not read) on the geometry every step, and so copies the whole network each step
  under the simulation cache (about 0.7 ms on 7500 joints). The relationships are attached to it as its data, where
  the solver looks for them (`networkKinds`). Only the pieces go
  through it, the collision object is merged after (a line naming a collision piece still holds: Box3D makes its joint
  and reads it for Break Thresholds, where the RBD Bullet Solver ignores such a line and gives it no feedback, a kept
  difference; `solver_sop_constraints_collision_bullet`): a second object would get its own copy and make every joint twice.
  Every relationship in `RELATIONSHIPS` (ours and SideFX's) is merged into it with default Data Names, so any
  `constraint_name` finds one. Their parameters are not promoted: set values per primitive (floats multiply the
  node's). The network is made when the Constraints input has points or the pieces have a `__pin` point attribute
  (`use_constraints`, so a pin has Glue, Hard and Soft data to name; [pins.md](pins.md)), and while Overwrite with SOP
  is on, Emit RBDs is off and something is wired into Constraints, so that an input emptied during the simulation drops
  the constraints, as RBD Bullet Solver's does (`bullet_glue_materials`).
  The Constraints output shows the network once it has primitives, the pins' lines included.
* Emit RBDs (`useemission`, Solver tab after Solve on Creation Frame; `b3d_solver_emit.py`, whose docstring has the
  scheme), as RBD Bullet Solver's: every step adds the input pieces again, renamed with the frame (`SUFFIX`), unless
  their `rbdbullet_emit` is 0. SOP side, `emit_flag` / `rename_emitted` before the age stage (the creation frame's
  pieces are renamed too) and `rename_emitted_constraints`. In the DOP network four SOP Solvers on the pieces object
  (`group` pieces) merge this step's additions into Geometry (`EMIT_PIECES_VEX`: `b3d_settings.REST_VEX`, a new `id`
  past the largest when the pieces have ids), ConstraintGeometry (`EMIT_CONSTRAINTS_VEX`: constraints whose two points
  name a piece emitted this step) and EmittedGeometry / EmittedProxy, the render pieces as they were when emitted (from the `EMIT_GEOMETRY`
  / `EMIT_PROXY` nulls; SOP Geometry DOPs `emitted_*` attach the creation frame's), each skipping what is already
  there. Those nulls take the current frame's input (`names_now_*`, `emit_now_*`), not the Start Frame's that the
  outputs move (`at_start_*`): a piece that enters the input on a later frame is drawn, as Bullet's (the late piece of
  `solver_sop_emit_bullet`). Each solver has an Enable Solver in `emission_before` (Multiple Solver input 1, before PRESOLVE: Solve on
  Creation Frame on) and in `emission_after` (after Add Active Age: off), as Bullet's pre- and post-solve emission.
  The Geometry / Proxy outputs merge the non-emitting render pieces with the stored ones (`switch_emit_*`) before
  `remove_deleted_*`. Which render pieces emit is read from the flags as of the Start Frame (`at_start_emit_flags`,
  through the same `deforming` switch as the render pieces; Bullet's `copy_rbdbullet_emit` sits before its
  `timeshift1`), so one that emitted then and has left the input since is drawn once, as its emitted copy
  (`solver_sop_left_input_bullet`). As Bullet's, Overwrite with SOP, Enable Attribute Update and the breaks' Update from Input are
  greyed out while it is on, and their expressions in the network ignore them then (a value already on stays set).
  Override Attributes from SOP is off then too, unlike Bullet's: it matches the pieces by name, which emission
  changes every frame. Not built: Emission Cache Memory. Tests `solver_sop_emit_bullet`, and with World Scale `solver_sop_emit_scale_bullet`, with Global Substeps and Replicate RBDs `solver_sop_emit_combined_bullet`.
* Replicate RBDs (`replicate`, on Emit RBDs' row; same module), as RBD Bullet Solver's, for pieces copied during the
  simulation: output side only. `set_sourcename` writes `__sourcename` before the DOP network; the simulation points
  keep it and `__restxform`, then `rename_copies` names the n-th point sharing a name `<name>_r<n>` (the Simulation
  Points output and every Transform Pieces use these). `replica_points` makes a point per copy, named after its source,
  at the origin with `__restxform` (else identity) as `transform`; `replicate_<kind>` (Copy to Points, Piece Attribute
  `name`) copies the source's render piece onto it, renamed by `rename_replicas_<kind>`, before `remove_deleted_*`.
  Tests `solver_sop_replicate_bullet`, and with World Scale `solver_sop_replicate_scale_bullet`.
* Python expressions in the cooking network are avoided (Python is slow in Houdini). Left: the input preparation's
  `switch_prepared` (`ALREADY_PREPARED_EXPR`), and the Relationship Name of the SOP Solver DOPs'
  `relationship_geometry` (Houdini's own default, untouched).
* Forces: a DOP subnet `FORCES` (the asset's dive target and an editable node: the `DiveTarget` and `EditableNodes`
  sections) with `subnetoutput` nodes `PRESOLVE` and `POSTSOLVE` (Output Index 0 and 1), nothing wired in, PRESOLVE
  left and POSTSOLVE right with a sticky note on each outer side (`FORCES_NOTES`), the subnet's inputs moved above.
  Not `output`: in DOPs that is the Output DOP that saves to disk. A DOP subnet always shows four outputs. A Multiple
  Solver takes the objects and runs PRESOLVE, the Box3D Solver, POSTSOLVE. A POP Force on PRESOLVE
  writes `force`, applied and cleared by the solver in the same step; on POSTSOLVE it is applied the next step (see
  [forces-affectors.md](forces-affectors.md)). Force DOPs (Gravity, Wind, ...) wired there do nothing, as in RBD Bullet
  Solver SOP: a Multiple Solver input attaches them under `Solver/Forces`, which neither solver reads, and Houdini warns
  "attached to an unexpected parent data". Use POP Forces here, or the Box3D Solver DOP in a DOP network for Force DOPs. With nothing wired in, the usual case, the asset and its DOP nodes have no warning. Test `solver_sop_forces`.
