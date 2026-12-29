# Box3D Solver SOP asset: Emit and Replicate RBDs

The rest of the network: [solver-sop.md](solver-sop.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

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
