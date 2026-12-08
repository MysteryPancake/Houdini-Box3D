# Box3D Solver SOP asset: inputs and outputs

Input preparation, the outputs, World Scale, Solve on Creation Frame and the guide geometry. The inner network, collision, ground
and forces: [solver-sop.md](solver-sop.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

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
  follows its packed transform and `name` ([body-features.md](body-features.md)). Box3D Configure's pack mode differs only in Split's Delete
  Unused Groups (on, as RBD Configure's; `remove_unused_groups`). In the Solver SOP an input that is packed and named
  already skips all of it (`switch_prepared`, `ALREADY_PREPARED_EXPR`; test `solver_sop_prepared_input`): moving colliders
  would go through every node each frame.
* Simulation Points: DOP Import of the pieces object, Fetch Geometry (`POINTS_TOGGLES`), primitives removed (an Add
  SOP's Delete Geometry But Keep the Points, found by `POINTS_ONLY_PARM`; a `removeprim` wrangle only if not), point
  attributes cut to `POINTS_KEEP` plus the asset's `transferattributes`. `scale` is Bullet's, `pscale` times `scale`
  against rest: `switch_fold_pscale` (`FOLD_PSCALE_VEX`, right after the DOP Import and only while the pieces have a
  `pscale`) folds the one into the other, which the Geometry output needs too, since the Packed Object baked both into
  the simulated piece and not into the input. `pscale` keeps its value for Transfer Attributes, so the points each
  Transform Pieces takes have it divided back out of `scale` (`unfold_pscale`); `add_scale` (`ADD_SCALE_VEX`) gives 1 to points without one, on this output
  alone. A piece that follows its input is simulated without its `pscale` and has a `scale` of 1, as
  Bullet's (test `solver_sop_points_scale_bullet`). Not Create Points to Represent Objects, which
  RBD Bullet Solver's `dopimport` uses and which does make a point per piece for ours too, with Bullet's `P`, `v`,
  `w`, `orient`, `pivot`, `name` and `scale`: it drops `restxform` and `id`, and is no faster. The fetch is a shared copy
  of the object's geometry (0.02 ms for 10000 pieces), where the points import builds them (1.4 ms), and the whole
  asset frame of 10000 falling pieces took 12.2 ms with the fetch and 13.6 with the points. So the asset does not copy
  it. `points_only` and `sim_points` after it are
  not free: about 0.6 ms each a frame for 8,500 pieces, 1.2 ms each for 22,000, so the Geometry output's fast path
  does not go through them (below). The points carry Bullet's rest convention ([bodies.md](bodies.md), "Rest
  transform").
* Geometry and Proxy outputs: Transform Pieces of the named Geometry / simulated source onto the simulation points by
  `name`, no rest input, the source as of the Start Frame (`rest_source`: a Time Shift, and while the input has a
  `deforming` attribute, the current frame's primitives for the pieces that have it set, put back in order
  (`deforming_pieces`, which matches the two frames' pieces by `name`), as Bullet's `timeshift1` /
  `solver_deforming_geo`; a piece that followed and was released without deforming (`kSourceReleased`) draws the Start
  Frame's, as the current input holds motion its point already has. So does one whose change the solver refused
  (`box3d_sourcerefused`), its point's `pivot` and `orient` taken against `box3d_startrest` (`refused_points`); tests `solver_sop_moving_deforming`, `solver_sop_deforming_topology`;
  the points carry the motion since then, so an input that moves itself would move twice; test
  `solver_sop_moving_input`; an animated, inactive piece with `deforming` follows its input in Box3D, so `drawn_points` holds its
  point still (pivot, no turn, no scale) while the pieces have `active`, `animated` and `deforming`: `hold_move_points` and `hold_sim_points`,
  test `solver_sop_moving_deforming`), as RBD Bullet Solver: points only, so it builds each transform from `pivot`, `orient` and `P`
  (on a one-vertex primitive's point it would use the packed transform instead). Before it, `remove_deleted_*`
  (`REMOVE_DELETED_VEX`, Bullet's `remove_deleted`) drops pieces the solver deleted: no simulation point of their
  name, and for Geometry, one in what was simulated (`simulated_render`: the Proxy output's pieces before their own
  `remove_deleted`, else the Geometry's, as Bullet's input 2). Those come from the same frame as the pieces they are
  checked against, so a piece in the input on the Start Frame that leaves it later and dies leaves the output (test
  `solver_sop_left_input_bullet`). Transform Pieces is the asset's largest cost (nearly all in its name matching), so
  the Geometry output goes through a faster node (`fast_transform`): the plugin's hidden SOP `box3d_move_pieces` (node
  `move_pieces_geometry`, `src/sop/SOP_Box3DMovePieces.cpp`). Transform Pieces is its fourth input (fallback), which it
  cooks only for what it cannot do itself (`refusal` there lists the conditions; its Attributes to Copy references
  Transform Pieces' list) and passes on, with a node message naming the reason. The check is C++, not a Switch
  expression: Python costs about 0.3 ms a frame there, and VEX cannot count primitive types without visiting each one.
  The Proxy output always takes Transform Pieces.
* Render pieces with `name` on both primitives and points, as Bullet's: before they are moved, each attribute's empty
  names are filled from the other (`fill_names`), and afterwards the point's goes onto the primitives, so the outputs
  have no point `name` (`names_to_prims`; test `solver_sop_both_names_bullet`). Both sit behind a Switch on having both
  (`BOTH_NAMES_EXPR`).
* `box3d_move_pieces`: inputs the named pieces at rest, the simulation points, `simulated_render` and the fallback.
  The points are the DOP Import's (`import_points`, through `switch_fold_pscale`), not `sim_points`: it reads only `P`, `name`, `orient`, `pivot`, `scale`, `v`
  and `w`, which the DOP Import has in the same point order, so `points_only` and `sim_points` cook only for the
  Simulation Points output (or Transform Pieces). With Replicate RBDs on, a Switch (`MOVE_POINTS`) gives it
  `sim_points` instead, whose copies are renamed; the fallback check reads the same Switch. It deletes what
  `REMOVE_DELETED_VEX` would, then moves each point by its piece (its `name`, else its first primitive's): `P`, `w`,
  `v`, point and vertex `N`, point quaternions (`qpiece * q`, the piece's quaternion taken from its rotation matrix,
  which gives Transform Pieces' sign), and a packed piece's 3x3 transform. A point `scale` is applied about the pivot
  before the rotation, as Transform Pieces does (normals by its inverse, keeping their length; quaternions untouched by
  it); a scale that is zero or negative takes the fallback, which leaves normals or quaternions its own way there. An empty `name` is a name here too (the
  simulation has a piece of it), where Transform Pieces leaves those pieces at rest (test
  `solver_sop_move_pieces_names`). Its Constraint Network toggle (`constraints`) is the constraints output's mode
  (below).
  * The moved geometry is kept between cooks (`myKept`) and shared into `gdp`, which Houdini hands over empty while
    later nodes hold the last one. It is rebuilt when the pieces, the simulated pieces (detail id and meta cache count)
    or the points' names change. Otherwise only pieces whose simulation point changed are written, always from the rest
    input, so nothing drifts. Deleting moves offsets, so `myInPoint` and its siblings map the output's to the input's.
    It costs the moved attributes' memory (and packed pieces are copied) until the node is unloaded (`unloadData`),
    deleted or takes its fallback (`releaseKept`).
  * It manages its own data ids: at rest none changes.
  * Tests `solver_sop_fast_transform`, `solver_sop_move_pieces_kept` and `solver_sop_move_pieces_scale` (against
    Transform Pieces, under 1e-5; the second with deleted pieces, rest, jumps in time and a changed source).
  * Median asset frame: 17,000 packed pieces at rest 2.1 ms, a falling Voronoi fracture of 14,000 glued pieces about 52.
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
* Constraints output: DOP Import of the pieces object, Geometry Data Path `ConstraintGeometry`, nothing transformed,
  packed or tagged (`CONSTRAINTS_TOGGLES`), so it carries `broken`, `force` and the rest. The solver does not move its
  points, so a Transform Pieces onto the simulation points carries them with their pieces; world-anchored points
  (`name` empty or `-1`) keep theirs. Anchors on collision pieces are carried by a second pass
  (`move_collision_anchors`: `box3d_move_pieces` by the collision object's points, bare points, which Transform Pieces
  needs in the fallback; a name a piece also has stays the piece's), where the joints hold them. RBD Bullet Solver joins
  no constraint to a collision piece and leaves them. Its Switch takes it only for packed colliders that can move or are
  scaled (test `solver_sop_constraints_collision_bullet`). A source-moved `deforming` piece's rest moves with it
  ([body-features.md](body-features.md)), so its anchors get the joints' `current_P` instead
  (`deforming_anchors`; test `solver_sop_deforming_geometry`). Export Broken Constraints (`KEEP_BROKEN`, Constraints tab after Break
  Thresholds, off) removes the `broken` group's primitives first, as RBD Bullet Solver's `switchif_keepbroken`.
  `delete_internal_constraint_attribs` drops `__` primitive attributes, as Bullet's `attribdelete_primid`, and the
  Break Thresholds entries (`box3d_breaks`); test `solver_sop_constraint_attributes_bullet`.
  `distance_beyond_rest` (`BEYOND_REST_VEX`) takes `restlength` off `distance`, as Bullet's `scale_attribs`: the output
  and its false colour only, the network inside keeps the anchors' distance. Test
  `solver_sop_constraint_distance_bullet`.
  * As for the Geometry output, Transform Pieces (`transform_constraints`, then `reset_world_anchors`, which puts the
    world anchors back; both paths scale the anchors by the points' `scale`, as the joints do, `scaledToPiece`) is the fallback of a faster node: `box3d_move_pieces` with Constraint Network on
    (`MOVE_CONSTRAINTS`), which takes it for anything it does not handle (`refusal`). In that mode nothing is
    deleted, points named `""` or `-1` never get a piece, so they stay, `v` is added and `w` neither added nor written
    (Transform Pieces copies no attribute there). The network comes from the DOP every frame, so it is rebuilt every
    cook: 6 ms a frame for 102,000 Glue lines on 14,000 pieces, against 22 for Transform Pieces and
    `reset_world_anchors` (and their 224 ms on the first frames). Test `solver_sop_fast_constraints` (P, v and
    quaternion attributes against Transform Pieces, under 1e-5, with both kinds of world anchor).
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
* Before the Start Frame the Geometry, Constraints and Proxy outputs are the inputs (`before_start`, RBD Bullet
  Solver's `switchif_beforestart`, here a Switch: a Switch If copies the geometry). With no Proxy
  input the Proxy output is empty at every frame, as RBD Bullet Solver's (`switch_proxy_connected`, on
  `npoints` of the input; the geometry is simulated then but not repeated there).
