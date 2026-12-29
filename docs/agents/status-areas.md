# Status: unverified, by area

Unverified items for Bullet comparisons, whole objects and the digital assets. The general ones: [status.md](status.md).
What is still to do: [todo.md](todo.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

## Unverified

**Bullet semantics not compared**
* The extra `restRotation` split per packed point in every full scan (the rest convention matches Bullet:
  `bullet_rest_convention`, `bullet_rest_rescan`).
* A new piece with a restxform that agrees with its packed transform, `orient` and `pivot` but has moved since
  rest (a world rebuilt mid-simulation): Box3D keeps the rest. Bullet remakes the rest of every new piece from
  them (`bullet_rest_mismatch`), which would put it where the piece is; whether Bullet rebuilds a moved piece that
  way is not compared.
* Solve on Creation Frame on the SOP's collider (`solver_sop_solve_first_frame_bullet`): a box on a collider lifted
  0.5 a frame ends at 1.1 to 2.3 in Box3D (it clips into the collider: fork list) and at 1.0 in Bullet.
* Hand-set shapes: `bullet_primS`, `bullet_primR` (XYZ Euler degrees), `bullet_radius` and `bullet_length` match
  (`bullet_shape_attributes`, `bullet_primr_order`). Kept differences (`bullet_shape_position`, `bullet_shape_probe`):
  Bullet drops a dynamic hand-set piece's x and z (to 0 plus `bullet_primT`'s), takes the height from `bullet_primT`'s
  y and finds a static piece away from the origin at the origin, where Box3D keeps the shape on the piece with
  `bullet_primT` as an offset (copying Bullet would move every hand-set piece to the world origin). Bullet's dynamic
  box rests lower by the shape's vertical half extent as first turned. Not understood: with `bullet_primR` 30 0 60 the
  piece fell through the ground in Bullet (`bullet_primr_through`: other angles end 0.14 to 0.47 below it, Box3D
  always at 0.10). A tilted box's top is a corner the plate test stops on roughly, so that case is not compared.
  `bullet_autofit_valid`, `deforming` and AutoFit on RBD Objects match (`bullet_autofit_valid`,
  `bullet_deforming_hand_set`, `bullet_rbd_object_autofit`). On irregular pieces (`bullet_autofit_irregular`) a fitted
  sphere differs (todo.md), and Bullet's wedge never moves with a fitted box or capsule (INFO, no message).
* Impacts: a box landing and resting for 3 s has Box3D records on 13 frames (at most 8 on one), Bullet's on 49 (at
  most 40) because Bullet keeps writing contacts at rest (`bullet_impact_fresh`). Whether a fresh `SIM_Impacts` each
  step suits Houdini's impact tools is open.
* Whole RBD Object pivot (`wholeObjectPose`, tests `hull_centroid`, `bullet_rbd_pivot`, `bullet_rbd_pivot_far`):
  Bullet's `p` is 0.03 off the hull centroid Box3D gives for boxes (an L: (0.205, 0.795) against (0.238, 0.762); the
  same moved 5 in x, and for a T), unexplained.
* Cone Twist's ends: Bullet's goal is point 1 and its constrained end point 0, and the plugin turns a piece the same
  way (`bullet_cone_twist_goal_frames`: limits 0, Allow Initial Violation off, one end's frame turned). Kept
  differences:
  * A world anchor on point 0 with Max Out Rotation different from Max Up Rotation: Bullet's ellipse is in the body's
    frame, the joint's is in the world's (`swapEnds`, [joints-sidefx.md](joints-sidefx.md)). Measured against
    Bullet with the world as point 0: locked cone and twist (all limits 0) with either end's frame turned, and a motor
    target of 30 degrees about the up and twist axes, also on a mirrored piece. A non-zero twist range or circular cone limit is not measured.
  * Allow Initial Violation of Limits (`computeinitialerror`, Houdini's default is on) is not read: Bullet leaves a piece
    that starts outside its limits where it is and lets it move back in, where ours pulls it to the limit at once.
  * A spinning piece (`bullet_cone_twist_goal`): matches with Max Twist 180 and anchors at one point. With the default
    Max Twist 0 it matches to frame 24 and then differs. With the anchors apart and Rest Length 0
    (`bullet_cone_twist_goal_apart`, INFO) each solver closes the gap with a jerk and they differ from the first frames,
    cause not found.
* Unpacked geometry (`unpacked_geometry_bullet`, `unpacked_geometry_match`): kept differences, as the HDK's
  `SIM_BulletState` shows. Bullet reads only packed primitives and warns ("does not contain any primitive types
  supported by the solver") only when the geometry has none, so an object of polygons only, or of loose points only,
  gets the message in both, and loose polygons or points beside a packed piece get no message and are ignored. Ours
  warns about the loose polygons and simulates the loose points.

**Box3D Solver SOP** (`tools/assets/make_solver_sop.py`, `tests/houdini/checks_sop*.py`)
* Collision Type Animated / Deforming: whether the Packed Object's Overwrite Attributes from SOP (SOP Geometry's Set
  Always) re-imports every step (the build prints which menus it drives), and the solver's cost of a full rescan of
  the collider each step.
* The Solver SOP's Collide As Static Object, Constraints tab, help card and Set Always settings: unchecked are the
  Static Object's default Collision Detection on a mesh (distance field cost), the help card's look in Houdini's help
  browser (its wiki markup parses with `bookish.wiki.wikipages.parse_to_root` in hython), and whether every setting
  tolerates being re-applied each step.
* `anchor_id`: matches Bullet for ids 0 to 7 and vertex ids up to 23, on Assemble's fragments and the Pack SOP's own
  geometry, with a piece turned before the start (`bullet_anchor_id_cases`). A joint made after its piece fell or spun
  (the network's activation) acts as Bullet's: Hard pulls the piece back to its rest anchors and Glue holds it where it
  is (`bullet_late_joint`), also Glue with an `anchor_id` (`bullet_late_joint_anchor_id`). A known difference (`bullet_anchor_id_settle`, INFO): Hard (all, Rest Length 0)
  with an `anchor_id` on a free box's end brings the anchors only half way together in Bullet (B at (1, 4, 0) with A's
  anchor there ends at (1.25, 4.25, 0.25), not (1.5, 4.5, 0.5)), where Box3D goes all the way; P anchors, and an
  `anchor_id` on the fixed end, agree. It fits Bullet moving the id anchor with the piece twice over, the anchor at
  its point's rest position plus twice the piece's displacement, so a pure shift settles where
  (anchor A + the piece's start - the id point's offset from it) / 2 is (checked for ids 0 and 7, three starts and A
  anchors, within 0.02 where nothing collides; from frame 2 the piece swings back and forth before it settles). That is
  not physical, so Box3D's anchor, which follows the piece, is left as it is. Collisions between the pair muddle it
  (disable them to see it).
* Anchors on scaled pieces, known differences from RBD Bullet Solver:
  * An `anchor_id` on a `pscale` 2 piece: Bullet scales the geometry point again (4 times the unscaled offset), ours
    stays on the point.
  * An animated piece with `pscale` that follows its input: Bullet still has the scaled anchor on frame 2, ours is
    unscaled from the start. With `deforming` too and a still input, Bullet keeps `scale` 2 and the scaled anchor,
    ours has `scale` 1 and the unscaled one.
  * A following piece whose input changes size later: our joint keeps the anchor it was made with, while the
    Constraints output scales it with the point. Not compared with Bullet.
* The break estimate on a held compound (`glue_compound_static_break`; a box dropped on one piece): a two piece chain
  from the static piece gave 0.87 to 0.9 of Bullet's breaking Strength. A glued two box chunk dropped on a held piece
  of its mass, and of a tenth of it, broke at 1.5 and 1.7 of Bullet's Strength (1.14 on plain static ground), and
  resting on them at 0.85 and 0.91. A box dropped 3.5 m onto a held piece broke at 0.88 of Bullet's. A box resting
  or dropped on the holder, static or animated but not moving, gave 0.97 to 1.01. Not compared with a moving holder.
* Held compounds (pieces glued to a static or animated one, [glue-compound.md](glue-compound.md)): not run with Add
  Touch Data, contact points, the collision guide, an animated piece driven by its input geometry, or on a large scene.
  No test covers them with Add Impact Data or sticky collisions, nor a holder retyped or with `fixedrotation`.
* Joints carried by a compound ([glue-compound.md](glue-compound.md); `glue_compound_joints` covers a Box3D Spherical
  to the world and a Weld inside a group or to a cut-off piece): not run with a Cone Twist motor, a moving world
  anchor, a Distance that measured its rest length, a joint between two compounds, a held compound, Break Thresholds,
  or a world rebuilt mid-simulation. Not compared with Bullet.
  No test covers a joint that keeps its group on welds by Collide Connected, a retyped far end, or the readings
  after the last compound dissolves.
* Glue's break estimate (`core/Box3DGlueEstimateMath.h`, `Box3DGlueEstimate.cpp`; tests `glue_break_match`,
  `glue_break_substeps`, `glue_fracture_vs_bullet`, `glue_impact_trace`; how it works:
  [glue-impulse.md](glue-impulse.md)), after the HDK's `SIM_BulletState` (`preBreakGlue`, `updateGlue`). Not
  matching Bullet (measured 2026-12-10):
  * A box dropped on a glued pair or row holds from 0.93 to 1.0 of Bullet's Strength. A pair at 2.4e4, just under
    Box3D's holding Strength, breaks a frame late at Substeps 2 and not at 4 (`glue_row_scene`, no test).
  * `glue_fracture_vs_bullet` (2026-12-29), bonds broken against Bullet's at Strength 100 / 300 / 1000, by Substeps:
    * 3 (what the test sets): 0.72 / 0.69 / 1.08 on welds, 0.80 / 0.76 / 1.00 as one body.
    * 2 (the default): 0.93 / 1.20 / 1.64 on welds, 1.05 / 1.34 / 1.97 as one body, so strong glue breaks too easily.
  * `bullet_glue_corner`: 54 / 42 / 12 / 0 bonds broken against Bullet's 54 / 47 / 12 / 0.
  * `bullet_glue_materials`: bounce 0.63 against 0.69.
  * A toppled glued column as one body (`glue_compound_kinematic`, INFO) breaks all three bonds by frame 14, Bullet
    by frame 48 (two by 24). On welds the counts on frames 2, 24 and 48 match.
  * How much a heavy landing breaks follows how fast the solver stops the group, so Substeps in both (`bench.py
    breaking`, Glue as One Body, bonds broken at `sep` 0.085 / 0.0415, 2026-12-11): Box3D 4207 / 41683 at 3 Substeps
    and 2247 / 23950 at 10; Bullet 7100 / 71497 at 3 and 3915 / 33118 at 10 (its default). At 3, Box3D's
    group is still falling after the landing frame's steps and takes a third frame of hits.
  * Cost: the look-ahead (Updating Contacts, a second pair finding over every moving shape) is about 1 ms a frame in
    `wall:w=210,h=105,compound=1` and 5 to 7 ms in the falling `fracture:sep=0.0415,compound=1`.
* What the precompiled headers (`BOX3DDOP_PCH`) save: not measured.
