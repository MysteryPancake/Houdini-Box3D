# Box3D Solver SOP asset: inputs, World Scale and the guide

Input preparation, World Scale, Solve on Creation Frame and the guide geometry. The outputs:
[solver-sop-outputs.md](solver-sop-outputs.md). The inner network, collision, ground and forces:
[solver-sop.md](solver-sop.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

* Input preparation (`tools/assets/b3d_prepare.py`, shared with Box3D Configure): node for node RBD Bullet Solver's
  Housekeeping (pack mode, `prepare_pieces` after `sim_source`), Collisions (collision mode, `prepare_collision`) and
  Housecleaning (names mode, `names_geometry` / `names_proxy`) boxes, read from a `houdini_network_dump.py` dump.
  Packed primitives are found by shape (one point, not a polygon, alone in its connectivity class: SideFX's own test)
  and split off; packed pieces are named on their points before the merge, the rest assembled by `name` (connectivity
  when unnamed). The Assembles use Bullet's settings (`prepare_input` here: Create Path Attribute, `PACK_PATH`;
  collision mode `COLLISION_PREFIX`, Connect Inside Edges off). Packing carries only the point attributes in
  `PACK_TRANSFER_ATTRIBS` onto the pieces. The simulation pieces also keep the Override Attributes from SOP list
  (`overwriteattributes`, whether or not the toggle is on) and, while Emit RBDs is on, `rbdbullet_emit` (without it
  every piece would count as emitting). Assembled colliders take no point attributes, as Bullet's (an `active` there
  would make the collider fall; test `solver_sop_unpacked_collision_attributes_bullet`). The list's default is
  Bullet's but for `__guide_*`, which serves its guide solver; `__pin` is ours ([pins.md](pins.md)). The rest and the `orient` / `pscale` / `scale` bake
  happen in the Box3D Packed Objects' SOP stage, as RBD Packed Object does them inside RBD Bullet Solver. The
  collision then takes its rest from a Time Shift to the asset's Start Frame (`collision_rest`, `COLLISION_REST_VEX`,
  as RBD Bullet Solver's collision repack), so an animated collider re-imported every step keeps its starting
  `restxform` and gets `orient` as the rotation since. `switch_collision_rest` (a Switch, which cooks only the input
  it takes) passes the collision without that wrangle once the Start Frame has gone, unless Collision Type is
  Deforming: `restxform`, `pivot` and `orient` are read only when the collision object is made, and an Animated collider
  follows its packed transform and `name` ([source-following.md](source-following.md)). Box3D Configure's pack mode differs only in Split's Delete
  Unused Groups (on, as RBD Configure's; `remove_unused_groups`). In the Solver SOP an input that is packed and named
  already skips all of it (`switch_prepared`, `ALREADY_PREPARED_EXPR`; test `solver_sop_prepared_input`): moving colliders
  would go through every node each frame.
* World Scale (`WORLD_SCALE_TOGGLE` / `WORLD_SCALE`, first on the Solver tab; Bullet's usescale / Bullet World Scale):
  Transform SOPs scale every input (`world_scale_*`; the before-start outputs pass the unscaled inputs), each behind a
  Switch (`switch_<name>`) that takes it only while scaling (a Transform by 1 still copies every point);
  `scale_attributes` (`SCALE_ATTRIBS_VEX`) then divides `density` by the cube and scales the
  hand-set `bullet_prim*` sizes, `sleepthreshold` and `tangentvelocity` (Bullet leaves those), the one-time inputs
  (a vector read and set again: `setpointattrib`'s "mult" takes a float for the first component only). `w` is not
  touched, as the Transform leaves it too (test `solver_sop_world_scale_attribs`).
  What a POP may write each step stays in the scene's units and the solver scales it as it reads it
  ([motion-limits.md](motion-limits.md), [forces-affectors.md](forces-affectors.md)): `force` and `torque` (the
  scale and its square), the drag, speed limits and wind attributes. `scale_solver` gives the Box3D Solver its
  `worldscale` parameter (not promoted) from World Scale, or 1 while it is off. Not a POP Wrangle after PRESOLVE: it
  reads attributes only through `@` bindings, which add them to every point, and `dragexp` has no default to add.
  `scale_settings` turns the channel references in
  `SCALED_SETTINGS` (lengths and speeds of the solver, the pieces' and collider's Box3D Data) into reference x scale.
  The outputs come back through `unscale_*` (Transform SOPs; `UNSCALE_*_VEX` for the simulation points, the
  constraints' `force` / `distance` / `torque` and the impact records). Every wrangle sits behind a Switch
  (`SCALE_ACTIVE`), so World Scale 1 costs nothing. Joints: `scale_joint_settings` makes each inner relationship
  setting with a length or force in it its value x scale^power (`JOINT_SCALE_POWERS`, which must hold every float
  setting of our nodes, `JOINT_SCALE_BY_NODE`, `SIDEFX_SCALE_POWERS`), Set Initial. Float primitive attributes
  multiply those, so they follow. `scale_constraint_attribs` (`SCALE_CONSTRAINTS_VEX`) scales what replaces a setting
  (`linear_velocity`) and `auto_restlength`. Tests `solver_sop_world_scale_forces`, `solver_sop_world_scale_drag`,
  `solver_sop_world_scale_wind`.
* Solve on Creation Frame, as RBD Bullet Solver: `solvefirstframe` on the Solver tab (before Cache Simulation) is
  linked to the pieces' Packed Object, and `collision_solvefirstframe` (Advanced > Collision, as RBD Bullet Solver's)
  to the collider's. The collider's has a default expression `ch("solvefirstframe")`, so it follows the first until
  set on its own. The build checks both links.
* Collision shapes (the asset's Guide Geometry, node `GUIDE_GEO`, set as `guide=GUIDE_GEO` in the definition's extra
  info): DOP Import (`import_shapes`, the pieces object, Geometry Data Path `SHAPES_DATA`, `POINTS_TOGGLES`) ->
  `tint_shapes` (`SHAPES_TINT_VEX`, Shape Color) -> `unscale_shapes` -> `switch_show_shapes` (the solver's
  `exportshapes`, promoted to Output > Visualization as Show Collision Shapes; empty input when off, so nothing cooks)
  -> `switchif_beforestart_shapes` -> `merge_guide`. The constraint lines (`false_color_value` (the chosen float's
  absolute value as `__fc`, read through a Bindings-tab variable named by `FALSE_COLOR_BOUND`; Attributes to Create is
  `__fc`, as a bound attribute that is missing would be created otherwise) -> `false_color_top` (Attribute Promote,
  max) -> `false_color_constraints` (`FALSE_COLOR_VEX`, blue to red) -> `false_color_drop`, behind
  `switch_false_color`) are drawn plain. With Show Guides (`SHOW_GUIDES`, off, as Bullet's) `switch_thick_constraints`
  takes `constraint_guide_radius` (point `guide_radius` = `GUIDE_RADIUS` x the type's `<name>_guidescale`, by
  `constraint_name` against `<name>_dataname`) -> `constraint_guide_wire` (PolyWire) instead (the wire is far slower
  than the plain lines on a large network). The impact points (`color_impacts`, a Color SOP, the `IMPACTS` records)
  are two more guide inputs behind `SHOW_CONSTRAINTS` / `SHOW_IMPACTS` switches. Contact points: `import_contacts`
  (the pieces object's `CONTACTS_DATA`) -> `unscale_contacts` / `unscale_contact_values` (`UNSCALE_CONTACTS_VEX`) ->
  `draw_contacts` (`CONTACTS_DRAW_VEX`: red if it pushed, yellow if speculative, a line against `N`, Normal Length long or with Scale by Impulse `impulse` x Impulse Scale, none where `impulse` is 0) ->
  `switch_show_contacts` -> `switchif_beforestart_contacts`; the inner `exportcontacts` is on only while it is drawn. The collider's shapes are a second
  import (`import_collision_shapes`, `tint_collision_shapes` with `COLLISION_COLOR`, `SHOW_COLLISION_SHAPES` behind
  `usecollisions`), also merged; the inner solver's `exportshapes` is an expression on either toggle. The external
  collision geometry joins it as in RBD Bullet Solver's guide: DOP Import of the `collision` object
  (`import_collision_geo`) -> `dim_collision_geo` (`COLLISION_GUIDE_VEX`) -> `unscale_collision_geo` ->
  `switch_show_collision_geo` (`usecollisions` && Show Geometry, `SHOW_COLLISION`, on) ->
  `switchif_beforestart_collision_geo`. `merge_guide` -> `guide_wireframe` (`gl_wireframe`) -> `GUIDE_GEO`.
