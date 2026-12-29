# Box3D Solver SOP asset: outputs

Geometry, Constraints, Proxy and Simulation Points. The inputs, World Scale and the guide:
[solver-sop-io.md](solver-sop-io.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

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
* Constraints output: DOP Import of the pieces object, Geometry Data Path `ConstraintGeometry`, nothing transformed,
  packed or tagged (`CONSTRAINTS_TOGGLES`), so it carries `broken`, `force` and the rest. The solver does not move its
  points, so a Transform Pieces onto the simulation points carries them with their pieces; world-anchored points
  (`name` empty or `-1`) keep theirs. Anchors on collision pieces are carried by a second pass
  (`move_collision_anchors`: `box3d_move_pieces` by the collision object's points, bare points, which Transform Pieces
  needs in the fallback; a name a piece also has stays the piece's), where the joints hold them. RBD Bullet Solver joins
  no constraint to a collision piece and leaves them. Its Switch takes it only for packed colliders that can move or are
  scaled (test `solver_sop_constraints_collision_bullet`). A source-moved `deforming` piece's rest moves with it
  ([source-following.md](source-following.md)), so its anchors get the joints' `current_P` instead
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
* Before the Start Frame the Geometry, Constraints and Proxy outputs are the inputs (`before_start`, RBD Bullet
  Solver's `switchif_beforestart`, here a Switch: a Switch If copies the geometry). With no Proxy
  input the Proxy output is empty at every frame, as RBD Bullet Solver's (`switch_proxy_connected`, on
  `npoints` of the input; the geometry is simulated then but not repeated there).
