# Moving the Houdini tests onto the Box3D Solver SOP

A working checklist for finding behaviour the SOP adds on top of the DOP solver. Delete it when the work is done.

Classified by reading the test code. None of the ports has been tried, so expect some tests to change category.

| | Tests |
|---|---|
| Already on the SOP | 167 |
| To work through (phases 3 to 6, some only partly) | 135 |
| Redundant with a SOP test | 2 |
| Stay on the DOP | 77 |
| No simulation, nothing to move | 16 |
| **Total** | **397** |

Marks: no mark is a straight port. **CARE**: the SOP does something differently, so this is a likely place for bugs.
**PARTIAL**: only some cases can move, the rest stay in the same test on the DOP.

## How to port

* `sop_net` (`checks_sop_common.py`) builds a `SopNet`, which goes where the test has its DOP network: `step` and the
  current readers work on it unchanged.
* **Set joints up with their constraint properties node**: `sop_net(..., joints={type: settings})`, settings named as on
  the DOP node (`joint_properties` for several types in one network). Box3D's types get a Box3D Constraint Properties,
  Glue / Hard / Soft an RBD Constraint Properties, Cone Twist an RBD Cone Twist Constraint Properties. Spring has no
  node: use the asset's parameters (`parms={"spring_strength": ...}`), also when the test is about a node's own value.
* Keep test names. Give each shared helper a `kind` argument (`"sop"` or `"dop"`), as `hanging_pair` has, and have
  ported tests pass `PORTED`.
* `sop_joints` takes a DOP test's relationship nodes (`conrels`) and line attributes, and decides between the properties
  node and the asset's parameters. Pass `on_solver=True` when the lines must keep what they have or lack (a
  `strength` added by a wrangle, no `constraint_type`): a properties node writes over it.
* `sop_glue` is the Glue scenes' SOP form (boxes, lines by piece index, Strength). `set_solver` sets a solver
  parameter on either kind of network.
* `BOX3D_TEST_KIND=dop` runs the ported tests on the DOP. If a failing one then passes, the SOP is the cause. Diff the
  two runs' output too: a difference inside a test's tolerance shows only there.
* In tests against Bullet, move only the Box3D side. Bullet stays as the reference.
* Every frame a `SopNet` checks the Geometry, Simulation Points and Constraints outputs against the simulation
  (`check_outputs`, `check_constraints_output`), so the output path is covered without changing a test's readers.
* **Set the pieces up with Box3D Configure wherever possible.** `configured_boxes` takes `packed_boxes`' arguments and
  writes the settings through a Configure node. Attributes Configure has no setting for stay on a wrangle.
* Keep an attribute on a wrangle (`packed_boxes`) when the attribute itself is what the test checks: missing or
  out-of-range values (Configure clamps the on / off ones), changes during the simulation, or RBD Configure's output.
* Configure packs, so those inputs **skip the SOP's input preparation**, as `packed_boxes`' do. `unpacked(path)` makes
  the SOP prepare them, but only `v w active animated deforming` and the Override Attributes list survive its packing,
  so tests that set other point attributes can only run packed.

What `match_dop_defaults` sets back, so it does not read as a bug: Pieces Bounce (0.25 on the SOP) and Group
Connected, the Glue / Hard / Soft / Spring defaults, the Spring's Data Name, and Break Thresholds off.

Still to handle in a test itself:

* Constraints are read once. Later changes need Enable Attribute Update from SOPs or Overwrite with SOP.
* Broken constraints leave the Constraints output unless Export Broken Constraints is on.
* One pieces object and one ground. Force DOPs do nothing (POP forces go through `FORCES`).

## Found so far

- [x] **Bug:** RBD Cone Twist Constraint Properties' limits were lost: the asset's Cone Twist values were SideFX's own
      (Max Out Rotation 180, ...), which the node's attributes multiply. Fixed with RBD Bullet Solver's defaults; test
      `solver_sop_cone_twist_properties_bullet`.
- [x] **Bug:** with Emit RBDs on, unpacked input lost `rbdbullet_emit` 0 in packing, so every piece emitted. Fixed in
      `b3d_solver_network.py`; test `solver_sop_emit_unpacked_bullet`.
- [x] **Bug:** with unpacked input, a point attribute listed in Override Attributes from SOP was lost in packing.
      Fixed in `b3d_solver_network.py`; test `solver_sop_override_attributes_bullet`.
- [x] **Bug:** unpacked collision input kept `v w active animated deforming`, so an `active` collider fell (Bullet's
      keeps none). Fixed; test `solver_sop_unpacked_collision_attributes_bullet`.
- [x] The Constraints output carried `__primid` and `box3d_breaks`. Fixed; test
      `solver_sop_constraint_attributes_bullet`.
- [x] **Bug:** the Constraints output's `distance` was the anchors' distance, not how far beyond `restlength` (RBD
      Bullet Solver's). Fixed; test `solver_sop_constraint_distance_bullet`.
- [x] **Bug:** an unset `restlength` (`kUnsetFloat`) made the Distance Threshold break the line at once. Fixed; same
      test.
- [x] A bare Hard line (no `cfm` / `erp` attributes) does not hold on RBD Bullet Solver SOP (both settings are 1), and
      does on ours. A Hard line that both get takes `HARD_HOLDS` (`checks_sop_common.py`).

## Phase 0: helpers (done)

- [x] `sop_net`, `SopNet`, `match_dop_defaults`, `check_outputs`, `configured_boxes` and `unpacked` in
      `checks_sop_common.py`
- [x] `solver_sop_matches_dop`: the `baseline` scene in the DOP and the SOP, packed, through Box3D Configure and
      unpacked. Identical on every frame.
- [x] `solver_sop_joints_match_dop`: every joint type with a properties node, against the same settings on its DOP node.
      Identical on every frame.

## Phase 1: joints and constraints (done)

Every number these print is the same on the DOP and the SOP.

- [x] `joint_revolute_limit`
- [x] `joint_revolute_motor`
- [x] `joint_attributes_replace`
- [x] `weld_hold_separation`
- [x] `joint_prismatic_limit`
- [x] `joint_spring_rest_length`
- [x] `joint_breakable`
- [x] `joint_switch_attribute`
- [x] `negative_never_values`
- [x] `joint_types`
- [x] `anchor_positions`
- [x] `sidefx_soft`
- [x] `sidefx_hard`
- [x] `sidefx_hard_all`
- [x] `breaking`
- [x] `attribute_multiplies`
- [x] `next_constraint`
- [x] `next_settings`
- [x] `unset_attributes`
- [x] `feedback`
- [x] `feedback_many` (the benchmarks already build a `box3dsop` scene)
- [x] `constraint_type_ignored_warning`
- [x] `world_constraint` (close to `solver_sop_world_anchor`)
- [x] `bullet_joint_rest`
- [x] `bullet_joint_rest_held`
- [x] `bullet_joint_angle`
- [x] `bullet_joint_feedback`
- [x] `bullet_hard_rest_zero`
- [x] `bullet_hard_collisions`
- [x] `bullet_hard_pendulum`
- [x] `bullet_soft_spring_hz`
- [x] `bullet_soft_coincident_anchors`
- [x] `bullet_position_rest_length`
- [x] `bullet_spring_cap`
- [x] `bullet_cone_twist_goal`
- [x] `bullet_cone_twist_goal_apart`
- [x] `bullet_cone_twist_goal_frames`
- [x] `bullet_cone_twist_goal_world`
- [x] `bullet_cone_twist_rest_length`
- [x] `bullet_cone_twist_motor`
- [x] `bullet_cone_twist_motor_clamp`
- [x] `bullet_cone_twist_motor_mirror`
- [x] `bullet_cone_twist_motor_world`
- [x] `bullet_anchor_id`
- [x] `bullet_anchor_id_cases`
- [x] `bullet_anchor_id_settle`

## Phase 2: Glue (done)

- [x] `sidefx_glue`
- [x] `sidefx_hard_untyped`
- [x] `sticky_collisions`
- [x] `glue_impact`
- [x] `glue_impact_scale`
- [x] `glue_impact_trace`
- [x] `glue_strength_attribute`
- [x] `glue_global_iterations`
- [x] `glue_group_contacts`
- [x] `glue_break_substeps`
- [x] `glue_break_match`
- [x] `glue_compound_break`
- [x] `glue_compound_load`
- [x] `glue_compound_vs_welds`
- [x] `glue_compound_sleep`
- [x] `glue_compound_beam`
- [x] `glue_shared_ground`
- [x] `glue_group_no_contacts`
- [x] `glue_compound_touch`
- [x] `glue_compound_guide`
- [x] `glue_compound_impacts`
- [x] `glue_compound_id`
- [x] `glue_compound_many_groups`
- [x] `wind_glue_compound`
- [x] `piece_shapes_glue`
- [x] `bullet_glue_materials`
- [x] `bullet_glue_inertial_load`

## Phase 3: plain scenes (pieces, solver settings, outputs)

- [ ] `friction_slope`
- [ ] `ccd`
- [ ] `sleep`
- [ ] `rolling_resistance`
- [ ] `shape_types`
- [ ] `autofit_bullet`
- [ ] `network`
- [ ] `pscale` (CARE: loose points through input preparation)
- [ ] `written_velocity`
- [ ] `impacts`
- [ ] `impacts_substeps`
- [ ] `impacts_threads`
- [ ] `touch_data` (CARE: ids differ with a ground)
- [ ] `touch_data_ended`
- [ ] `mass_written`
- [ ] `aging`
- [ ] `aging_vs_pop`
- [ ] `aging_vs_pop_keep`
- [ ] `aging_vs_pop_noreap`
- [ ] `point_force`
- [ ] `point_forces_many`
- [ ] `friction_mixing`
- [ ] `bounce_mixing`
- [ ] `bullet_mixing`
- [ ] `bounce_heights`
- [ ] `determinism_repeat` (the SOP has its own Reset Simulation)
- [ ] `determinism_threads`
- [ ] `substeps_fps`
- [ ] `scale`
- [ ] `single_thread`
- [ ] `large_scene`
- [ ] `parallel_matches_serial` (the benchmarks' `box3dsop` kind)
- [ ] `cache` (CARE: the SOP's Cache Simulation and Cache Memory)
- [ ] `messages` (CARE: does the warning reach the SOP node)
- [ ] `messages_clear` (CARE: as above, and constraint reload)
- [ ] `bad_input` (CARE, high value: empty, zero-size, infinite and duplicate names through preparation and outputs)
- [ ] `point_order`
- [ ] `duplicate_name_point_order` (CARE: names through preparation)
- [ ] `duplicate_id_first_point_wins`
- [ ] `name_fusion_probe` (CARE: shared names)
- [ ] `deleted_points_without_id` (CARE: how pieces are born on the SOP)
- [ ] `edited_source`
- [ ] `dead_with_network`
- [ ] `piece_friction`
- [ ] `piece_settings_instances`
- [ ] `piece_filters`
- [ ] `piece_mesh_materials`
- [ ] `wind_force`
- [ ] `shape_kinds`
- [ ] `baseline` (should match `baseline.json`: `solver_sop_matches_dop` shows the SOP gives the DOP's result)
- [ ] `bullet_accel_limits`
- [ ] `bullet_impact_normal`
- [ ] `bullet_impact_fresh`

## Phase 4: packed geometry and shapes

- [ ] `rest_reset`
- [ ] `offset_pivot`
- [ ] `packed_disk`
- [ ] `packed_alembic`
- [ ] `odd_packed_contents`
- [ ] `packed_tube_taper`
- [ ] `mirrored_piece`
- [ ] `source_edit_hull`
- [ ] `instances_differ`
- [ ] `animated_follows_source`
- [ ] `animated_reordered_source`
- [ ] `animated_scale_follows_source`
- [ ] `deforming_concave_piece` (CARE)
- [ ] `box3d_data_hand_set_shape` (settings on the Pieces tab)
- [ ] `packed_object_attributes` (PARTIAL: the simulation moves, the Packed Object stage check stays)
- [ ] `packed_object_deforming` (PARTIAL, as above)
- [ ] `packed_object_hand_set_shape` (PARTIAL, as above)
- [ ] `collision_masks`
- [ ] `collision_shapes_mesh`
- [ ] `collision_shapes_follow`
- [ ] `tapered_tube_hull`
- [ ] `piece_shapes`
- [ ] `piece_shapes_paths` (PARTIAL: the connected case)
- [ ] `unpacked_geometry` (CARE: the SOP packs it, so compare with the RBD Bullet Solver SOP)
- [ ] `unpacked_geometry_bullet` (CARE, as above)
- [ ] `unpacked_geometry_match` (CARE, as above)
- [ ] `bullet_rest_convention`
- [ ] `bullet_shape_attributes`
- [ ] `bullet_shape_position`
- [ ] `bullet_shape_probe`
- [ ] `bullet_primr_order`
- [ ] `bullet_primr_through`
- [ ] `bullet_primt_primr`
- [ ] `bullet_cylinder`
- [ ] `bullet_plane_piece`
- [ ] `bullet_autofit_irregular`
- [ ] `bullet_autofit_valid`
- [ ] `bullet_primitive_types` (PARTIAL: the packed half)
- [ ] `bullet_group_connected`
- [ ] `bullet_group_connected_shared_source`
- [ ] `bullet_computecom`

## Phase 5: colliders and ground

- [ ] `heightfield_flat` (CARE: object transforms arrive baked into the Collision input)
- [ ] `heightfield_terrain` (CARE, as above, including the sheared case)
- [ ] `heightfield_animated` (CARE, as above)
- [ ] `winding` (the grid as Collide As Static Object)
- [ ] `ground_plane_size`
- [ ] `ground_plane` (PARTIAL: the SOP has one ground)
- [ ] `new_objects` (PARTIAL: no object creation frame)
- [ ] `deforming_static`
- [ ] `animated_static` (PARTIAL: the Transform SOP case)
- [ ] `static_material` (PARTIAL: the Collision tab's friction in place of the Static Object's)

## Phase 6: changes mid-simulation

These mostly edit points each step with a SOP Solver DOP. Add a helper that wires one into `FORCES` (`PRESOLVE` runs
before the solver, `POSTSOLVE` after). For kinematic movers, also try animated input geometry, which is how a SOP user
would do it.

- [ ] `body_types`
- [ ] `velocity_edit`
- [ ] `sop_solver_edit`
- [ ] `attribute_toggles`
- [ ] `time_scale_kinematic`
- [ ] `kinematic_anchor`
- [ ] `glue_compound_kinematic`
- [ ] `glue_kinematic_hit`
- [ ] `mirrored_midsim` (CARE)
- [ ] `collision_shapes_remove`
- [ ] `compound_surface_midsim`
- [ ] `compound_retype`
- [ ] `concave_static_mesh`
- [ ] `piece_density_rebuild`
- [ ] `wind_lift_targetv` (a real POP Wind could replace the edit)
- [ ] `sidefx_spring_mass`
- [ ] `moving_world_anchor` (CARE: constraint updates)
- [ ] `joint_animated_setting` (CARE: constraint updates)
- [ ] `joint_keyed_midsim` (CARE: a keyed relationship setting may not be re-read on the SOP)
- [ ] `bullet_kinematic_push`
- [ ] `bullet_rest_rescan`
- [ ] `bullet_mirror_flip`
- [ ] `bullet_drag_limits`
- [ ] `bullet_glue_drag_limits`
- [ ] `bullet_hull_inertia` (one case is already on the SOP)
- [ ] `bullet_computecom_cases`
- [ ] `bullet_deforming_hand_set`

Hardest, try last: these save a checkpoint and reload, inside the asset's locked network.

- [ ] `saved_cache`
- [ ] `sop_solver_edit_reload`
- [ ] `position_rest_rebuild`
- [ ] `moving_collider_rebuild`

## Already on the SOP

Everything in `checks_sop.py`, `checks_sop_collision.py` and `checks_sop_constraints.py` (77), plus:
`configure`, `configure_packs`, `configure_initial_state`, `configure_use_bounds`, `configure_emit`,
`configure_speed_limit`, `configure_pin`, `no_subdata_warnings`, `solver_sop_world_scale_wind`, `far_world`,
`far_world_joints`, `far_world_static`, `glue_fracture_vs_bullet`, `solver_sop_matches_dop`.

## Redundant (a SOP test already covers it)

`solve_first_frame` (see `solver_sop_solve_first_frame_bullet`), `internal_constraints` (the SOP always attaches them).

## Stay on the DOP

* **RBD Objects (the SOP has packed pieces only):** `bullet_rbd_box_settle`, `bullet_rbd_pivot`,
  `bullet_rbd_pivot_far`, `bullet_rbd_pivot_concave`, `bullet_rbd_object_hull`, `bullet_rbd_object_hand_set`,
  `bullet_rbd_object_autofit`, `bullet_kinematic_object_push`, `bullet_inactive_push`, `anchor_id`,
  `rbd_first_frames`, `rbd_initial_motion`, `rbd_object_transform`, `other_rbd_objects`, `rbd_object_active`,
  `rbd_object_kinematic_pushes`, `rbd_object_moved_at_rest`, `rbd_object_inertia_type`,
  `rbd_object_inertia_bullet`, `two_rbd`, `rbd_defaults`, `static_rbd_object_mesh`, `static_rbd_object_retype`,
  `piece_shapes_object_density`, `compound_rbd_object`
* **Crowd agents (need the Crowd Solver):** `agent_bodies_bullet`, `agent_bodies_partial`, `agent_joints_bullet`,
  `agent_pose_box3d`, `agent_pose_parallel`, `agent_joints_parallel`, `agent_rebuild`, `agent_anchor_local`,
  `agent_anchor_no_body`, `agent_not_ragdoll`, `agent_partial_bullet`, `agent_update_xform`, `agent_leave_ragdoll`,
  `agent_crowd_changes`, `agent_shapes_bullet`
* **Force DOPs:** `gravity_dop`, `force_dops_many_and_sampled`, `force_dops_threadsafe`,
  `force_dops_sampled_parallel`, `bullet_force_sampling`
* **The Packed Object asset or its stage:** `rbd_packed_attributes`, `box3d_packed_object`,
  `packed_object_initial_state`, `packed_object_initial_bullet`, `packed_object_initial_type`,
  `packed_object_use_transform`, `packed_object_overwrite_from_sop`, `packed_object_display_geometry`,
  `packed_object_geometry_source`, `data_under_geometry`, `bullet_rest_mismatch`
* **Other DOP features (several objects, relationships, other solvers, rewiring):** `nodes`,
  `static_implicit_plane`, `data_change_midsim`, `data_under_geometry_objects`, `static_object_transform`,
  `contact_guide`, `dop_import`, `collider_friction_edit`, `other_solver`, `affector_relationships`,
  `point_affectors`, `point_object_bullet`, `rewire_midsim`, `cross_object_constraint`, `remove_world_object`,
  `memory_estimate`, `bullet_late_joint`, `bullet_late_joint_anchor_id`
* **DOP node UI:** `ui`, `default_shape_menus`, `tab_submenu`

## No simulation

`constraint_properties`, `constraint_properties_edit`, `constraint_properties_scaling`,
`constraint_properties_proxy_transfer`, `constraint_properties_closest_surface`, `constraint_properties_next`,
`constraint_properties_switches`, `constraint_properties_vexpressions`, `constraint_properties_collisions`,
`bullet_constraint_properties_scaling`, `configure_material_preset`, `configure_var`, `configure_units`,
`configure_sticky`, `configure_group_patterns`, `asset_menus`
