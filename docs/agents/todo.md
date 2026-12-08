# TODO

What is still to do, and what to add to the Box3D fork. Keep each item to a line or two; remove it once done. What is
unverified: [status.md](status.md), [status-areas.md](status-areas.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

* Glue's frame cost on a 3200 brick wall (`bench.py wall:w=80,h=40`, Glue as One Body on; 4.5 ms on 2026-12-04):
  of Updating Constraint States' 0.7 to 0.85 ms, Advancing Glue is 0.11 to 0.13 (below); Writing Joints is
  [joint-live-frames.md](joint-live-frames.md)'s "Cost". Glue Hits as a compound (two `collectGlueHits` calls a
  frame, Substeps 2) on `wall:w=210,h=105,compound=1` (22050 pieces, 2026-12-04) is 0.2 ms a frame at rest and 0.8
  during the hit, against a 3.4 to 4.5 ms Box3D step. Without Glue as One Body, Applying Glue Materials (the merge
  of the whole group's pieces and a pass over every node's body) on `wall:w=210,h=105,compound=0` (2026-12-05) is
  0.2 ms a frame in the debris phase, 0 while the wall is hit. Pre-Solve's Estimating Glue Breaks (the trial step,
  `estimateGlueBreaks`) is not measured on these walls yet. On
  welds `Glue Hits` is 0.65 a frame (it was 1.5 with a record per contact point: 12500 points a call to convert and
  look up twice each) from the per-pair records of `getContactImpulseSums`.
  Advancing Glue on that wall (6280 bonds; the bond list is kept between frames, `glueMirror`, and the
  spread goes from the nodes with hits, `GlueGraph`) is 0.11 to 0.13 ms a frame awake, of which the
  spread is a few microseconds. What is left passes over every bond: the decay and break test, and the
  copy back (0.03).
* Writing Joints on a fracture with Glue as One Body (`bench.py fracture:sep=0.0415,compound=1`, 13984 pieces, 101913
  bonds on 13984 anchor points, all inside one moving compound, 2026-12-04): 4.0 ms a frame against an 11 ms Box3D
  step. Checking Quiet Joints 0.9 (marking the moved bodies 0.19 of it), Live Frames and Feedback 2.2, Copying
  Geometry 0.8 (Houdini's). What is left of the per-joint pass is reading each bond's entry and finding its compound
  (`compoundBondReady`); the anchors are placed once per point.
* On welds, glued pieces bounce less than Bullet's at the default Substeps
  ([joints-sidefx.md](joints-sidefx.md) has the numbers): `bullet_glue_materials` runs that drop at Substeps 2.
* `glue_compound_kinematic`, toppled case (INFO): a kinematic piece hitting a column of 4 glued boxes breaks the bonds on
  welds as Bullet's do (2 by frame 24, the third on 41 against Bullet's 42), but as one body all 3 on frame 14. Not
  traced.
* Point affectors answer nothing back: Bullet writes `Feedback` impacts onto the particles (a POP object with a
  Collide Relationship the box affects), which Box3D does not, and its box ends slower than ours after a row of moving
  particles hits it (`point_affectors`: 5.1 m against 7.5 m): Bullet's particles are not infinite mass. Cost
  (`bench.py particles`, 3468 boxes, 2026-12-04): 9 ms a frame on 5929 still particles against Bullet's 170, 20 to 31
  on 23409 against 361. The pile on still particles stays dear after it lands
  (`bench.py particles:n=3468,frames=160`, box3d: 948 of 3468 boxes still moving at frame 160 with kinematic particles,
  396 with static ones, the pile not asleep in either): the bumpy floor keeps some columns rocking awake. Not looked at
  further.
* Glue's break timing against Bullet's (breaks before the step, Box3D after it; `glue_row_scene`, Glue as One Body on).
  A pair landing from 1, 3 or 6 breaks on the same frame in both, at every Strength tried, and its pose shows nothing of
  the late break (two free boxes sink into the ground just as far). A box dropped 4 on a pair or a row of 4 breaks one
  frame later in Box3D at Substeps 2 (24 against 23 at Strengths 1.2e4 and 2.4e4) and on the same frame at Substeps 4
  for the pair at 1.2e4 (not at 2.4e4, nor for the row). The cause is not where in the frame the bond breaks: the
  falling box is still in free fall (v.y -9.0) at the end of frame 23 with its bottom 0.14 into the pair, Box3D making no
  contact between two dynamic bodies until the next step's pair update, so no hit exists to break on before frame 24
  (Substeps 4 gets within the contact margin one substep earlier). Breaking between substeps would not move it; the
  contact has to be predicted before the step (a shape cast of each moving glued body) or found by an overlap query after it. At Strengths so low that the weight breaks the bonds
  (3e3), Bullet breaks them on frame 2 to 4 and Box3D on 7 to 10, a different cause: Bullet estimates every contact of
  the group each frame (a resting body's gravity step is its speed), where Box3D estimates only hits and counts the rest by
  their real impulse.
* Bounding Box Inertia ([body-features.md](body-features.md)): a Glue as One Body compound takes the true inertia of
  its merged shapes, where Bullet's chunk sums the pieces' box inertias, so a glued group spins more freely than
  Bullet's. `kBulletInertiaPad` is a fixed length, as Bullet's margin is: a tetrahedron matches at 0.2, 1 and 5 times the
  size (within 1.2%), but the pad that would match an icosahedron is 0.115 against the tetrahedron's 0.08, so it is 14%
  off at 0.2 m, 3% at 1 m and 1% at 5 m (`bullet_hull_inertia`); what sets the difference between hulls is not known.
* Whole objects and Bounding Box Inertia: a disc RBD Object's inertia is 7% below Bullet's with the toggle on (the
  pad is Bullet's for a hull; `rbd_object_inertia_bullet`). RBD State's Use Bounding Box inertia has no pad, so it
  is 14% below that, where Bullet ignores the menu.
* Quadric primitives (how they are sampled: [bodies.md](bodies.md)): a denser sphere mesh (Polygon Mesh, NURBS) rests
  at 0.46 to 0.48 where Bullet rests at 0.499, because a Box3D hull keeps about 44 vertices and loses the poles
  (keeping the farthest point per direction rested lower: a 38-vertex ball tips onto a face). Volumes: Bullet's packed
  one falls through, its RBD Object stays at 2, Box3D's falls.
* Objects solved by another solver: only RBD Bullet Solver's are tried (`other_solver`: packed ones are ignored as
  colliders, polygon ones push Box3D bodies one way). Vellum, FLIP and the rest are not.
* Height fields: holes from a mask layer, height fields on points.
* RBD Objects: `densityscale` changes the mass but not the centre of mass, which stays the geometry's
  centre of mass (`objectCentreOfMass`, Bullet's rule; `piece_shapes_object_density`).
* A dynamic RBD Object with Geometry Representation Concave and no `name` is one hull: Bullet collides it as its
  polygons, so a ball dropped into an open tray reaches the floor there and rests on the rim here
  (`bullet_rbd_object_hull`). Box3D collides meshes only on static bodies, so the node warns instead
  (`kSingleConcavePieceNote`); a decomposition into convex pieces would be needed.
* Bullet writes a packed piece's `P` at its shape's centre (its `pivot` intrinsic moves there: a fitted sphere's
  centre, a hull's centre of mass); the Box3D Solver keeps `P` at the pivot, so `P` differs for a piece whose shape is
  off-centre, though the bodies move alike (`bullet_autofit_irregular` compares a sphere's centre height instead).
* Agent ragdolls ([agent-ragdolls.md](agent-ragdolls.md): bodies, joints and their motors, the per-transform arrays and the
  agent's pose are built; the PinnedRagdolls ragdolls hang from their pinned hand as Bullet's do). Not done, in order:
  1. The gap to Bullet (PinnedRagdolls; the Box3D Solver's Gravity at 0, as the example has a Gravity DOP, which
     `agent_oracle.load` does): the bodies are 0.02 from Bullet's with its motors off on average after 4 frames, 0.05
     after 9 and 0.11 after 12 (0.03, 0.08 and 0.12 with the example's motors on in both), then 0.15 to 0.27 to frame 48 as
     the swinging ragdolls part. The first step solves no joint, as Bullet's. Left:
     joints that start outside their limits (the wrists' twist 41 and 22 degrees against 5, the shoulders' 41 against
     20) are eased in by Bullet over about ten frames (soft: `bias_factor` 0.3, `cfm` 0.2, `softness`, the solver's
     `globalcfm` 0.025, none read) and put back in one step by Box3D. A softer joint (`constraintStiffness` 1 to 10 Hz
     on Cone Twist) softens the point constraint too, so the ragdolls stretch off the pin. A separate softness for the
     spherical joint's limits alone, tried in the fork at 1 to 8 Hz, is closer to Bullet on frames 2 to 4 and further
     from frame 9 on (0.15 against 0.106 at 12, 0.33 to 0.38 against 0.27 at 24), so it was not kept. Bullet's five
     agents swing apart unevenly (agent 2 is 0.67 to 0.98 from its neighbours' bodies on frames 15 to 30) and Box3D's
     identically, so they come within 0.18 of each other (frame 24) and touch. Against round cones the elliptical ones
     halve the gap to frame 9 (0.106 against 0.123 at 12) and let the knees bend as Bullet's do (22 to 28 degrees by
     frame 12 against 5); after frame 16 neither is closer. With the motors on, the legs' motors move Box3D's bodies
     1.5 to 2 times as far as Bullet's by frame 6 (the feet 0.18 and 0.23 against 0.11 and 0.16, each solver's
     motors on against off), though a joint's motor alone matches Bullet's (`bullet_cone_twist_motor`); turning off
     the motor's torque cap or the joints' cone and twist limits changes nothing.
  2. Sheared transforms (a non-uniform scale above rotated transforms: `MASTER` scaled (1, 1.6, 1), rows up to 64
     degrees apart). The hull is the sheared shape; Bullet's capsule masses are 0.2 to 3.5% above ours, in no relation
     to the matrix found, and with the pins removed the bodies are 0.16 from Bullet's on frame 6 against 0.07 unsheared
     (0.09 for a uniform scale of 1.6). How Bullet fits a capsule to a sheared matrix is not known. Custom shapes:
     Bullet samples their volume (a tetrahedron's mass 0.71 to 0.98 of the density times its volume as it grows, a
     cone's 1.03 to 1.08, its centre 0.5 units off the centroid), so ours, exact, are only near.
  Cost (`bench.py agents`, 324 agents of 15 bodies, 2026-12-05): 31.5 ms a frame once landed against Bullet's 117, of
  which the Crowd Solver is 11 and the Box3D Solver node 14.2: Box3D Step 7.7, Updating Constraints 1.6 (Reading
  Networks), Applying Forces 1.4, Writing Back / Agents 2.0 (0.95 of it Houdini's own transform calls on the calling
  thread, 0.55 the array writes), Driving Joints 0.45, Updating Bodies 0.44. Frame 2, which builds the world, takes 1.4
  s. Larger crowds are untimed.
  Tests so far are `agent_*`; the rest go in `checks_agent.py`.
* Point affectors (particles) in a rebuilt world start at their new places, without the step's velocity; mesh colliders
  start at their earlier pose (`usePreviousPose`).
* Constraint networks: the `anchor_pid` / `anchor_vid` matching. A missing
  `constraint_type` is `position` for Hard, Soft and Spring (`sidefx_hard_untyped`).
* SideFX constraint data not mapped: Soft plasticity, Cone Twist's cones wider than 90 degrees, softness, translation
  ranges and its motor's soft-constraint and position targets ([cone-twist-motor.md](cone-twist-motor.md)), Hard's
  angular motors. Bullet makes no Cone Twist joint for a line whose `constraint_type` is missing or `position` (only
  `rotation` and `all`); the plugin makes one for any.
* Slider Constraint Relationship (`sliderconrel`, Bullet's `btSliderConstraint`: a slide range along the first anchor's x and
  a rotation limit about it, nothing else free) is not read. A slide range of 0 is a revolute joint and a rotation limit
  of 0 a prismatic one; both free (a cylinder) has no Box3D joint. Nothing in Houdini creates one but the node itself.
* A moving `concave` body packed as one fragment by another attribute is one hull: `collectFragmentPiece` treats a
  fragment as one piece, where a static mesh's pieces go by primitive `name` inside it
  ([piece-settings.md](piece-settings.md)).
* Force DOPs: Circle and Sphere of Drag, Fan and Impulse on the thread pool (their own circle formulas, not in the
  HDK headers), and Reference Frame's (the default by its header, no check: it needs a moving frame object).
* Sticky collisions ([sticky.md](sticky.md)): `collision_vel`, `collision_relvel` and `numstickycollisionobjects` are
  not written; pieces of a Glue as One Body compound and agents
  cannot stick; a network that reimports its SOP every step overwrites the lines; `stickycollisionignore` matches
  object names only; Box3D also sticks side contacts (mostly speculative, no penetration) that Bullet does not,
  about a tenth more lines on the `sticky` benchmark's pile.
  Add Touch Data is object-level, so Box3D Configure has no per-group switch for it.
* Box3D Solver SOP:
  * Emit RBDs (`b3d_solver_emit.py`): untested with
    Deforming pieces (whose Packed Object reads the whole SOP every step, which would drop the emitted pieces). With
    Global Substeps both solvers emit once per substep and agree (`solver_sop_emit_combined_bullet`); the scene has to
    throw the copies a box length a substep, or they collide as they appear. Cost (`bench.py emission`, 144 a frame, 8640 pieces by frame 60,
    2026-12-04): 50 ms a frame once full against the RBD Bullet Solver SOP's 190, of which the SOP Solvers that keep
    the emitted pieces (`emit_geometry` 14, `emit_pieces` 8) are more than the Box3D Solver node (14).
  * Break Thresholds (`b3d_solver_breaks.py`): `angle` matches Bullet's for a freely spinning piece, and `torque` is
    Bullet's quantity (the force's moment about the first piece's centre, `bullet_joint_feedback`), so the Torque
    Threshold breaks on the same frames (`solver_sop_break_angle_torque_bullet`, INFO). A Hard (all) line reads only
    part of the load when its two pieces touch (7.3 N for a hanging 1 kg piece, 6.9 N with the anchor at the fixed
    piece's centre): Box3D reads the joint's own force, and friction at their shared face carries the rest. With
    Disable Collisions on it reads the weight, and Bullet's reads the weight either way, being the pieces' net force
    (`bullet_hard_collisions`). The Angle and Torque thresholds of a Soft line on a spinning box break on the
    same frames in both with Rest Length 0, and Bullet's Soft Stiffness is the frequency in Hz that the mapping takes it
    for (`bullet_soft_spring_hz`), and with the default Rest Length of 1 and the anchors at one point the Angle
    Threshold of 0.2 goes on frame 3 in both (the anchors' shift is aimed again each frame as Bullet's is:
    `bullet_soft_coincident_anchors`); the later frames' angle runs 0.50 / 0.42 on frame 5. Their cost on the
    13984-piece fracture (`fracture:sep=0.0415,compound=1`, 2026-12-04) is 2.15 ms a frame of a 37 ms frame. Enable
    Attribute Update from SOPs (`updates=1`) makes it 38 ms against 30 without, the RBD Bullet Solver SOP's 187: its
    SOP Solver is 7.4 and the value hashes ([joint-networks.md](joint-networks.md)) 1.3. The Force Threshold
    breaks a Soft line on the same frames as Bullet's (`solver_sop_break_force_bullet`: both read 4200 N on frame 2
    and 11000 N at the peak of a hanging 1000 kg box), but a Glue's `force` differs: Bullet's is the difference of its
    pieces' forces times their mean mass (4903 for that box), Box3D's the joint's (9807), and a Hard line reads 0 in
    Bullet. Not there: plastic flow, the VEX snippet.
* Glue as one body (`gluecompound`, `Box3DCompound*.cpp`, how it works: glue-compound.md; on by default, so the
  glue tests run it; `glue_compound_break`, `glue_compound_load`, `glue_compound_vs_welds`, `glue_compound_beam`,
  `glue_compound_sleep`, `glue_compound_id`, `glue_compound_kinematic`, `glue_compound_many_groups`,
  `glue_compound_guide`, `glue_compound_impacts` and `core_compound` check it). Not covered: pieces with another
  joint or a custom inertia (they stay on welds, as does their whole group), a group changed only by editing a piece's settings
  while it never merged (it is worked out again when the Glue graph or the bodies change).

## From upstream Box3D

In the engine, not yet in the plugin.

* Tire joint (`b3TireJoint`, experimental upstream; `docs/simulation.md` "Tire Joint"): a wheel with no wheel body. A
  joint type is not enough: each step the solver would cast each wheel, move the contact (`b3TireJoint_SetContact`) and
  remake the joint, carrying its impulses, when the ground body changes.
* Max Spring Torque on revolute joints (`b3RevoluteJointDef::maxSpringTorque`): `max_spring_torque` is the motor
  joint's only. Its default of 0 would turn a revolute spring off, where Box3D's revolute default is no limit.
* Example ports: Vehicle / Wagon (`shared/wagon.c`: tire, motion lock and parallel joints, steered by keyboard, so it
  needs the tire joint and a scripted drive), Robustness / Hinge Joint Motors and Bricard Linkage (stiff revolute
  joints at 16 substeps), Issues / Bollard Twist Spring (spherical joint springs with twist limits).

## Box3D fork (`extern/box3d`)

Features to add in the fork. Once one exists, the wrapper maps it and the entry leaves this list.

* **Parallel joint orbit.** A parallel joint with a twist limit orbited at about 72°: not understood.
* **Clipping into a fast kinematic collider.** A box resting on a collider lifted 0.5 a frame sinks into it instead of
  riding on top (`solver_sop_solve_first_frame_bullet`, INFO).
* **Level landings.** A box landing flat at speed tips up to about a degree, where Bullet's stays level (status.md):
  the manifold's points are solved in order. Alternating the order each pass, or solving a face contact's points
  together, would keep it level.
* **Wide cones.** `b3SphericalJoint_SetConeLimit` and `SetConeLimits` assert each angle is at most 90°: Cone Twist's
  wider cones need that lifted.

Workarounds in the wrapper that the engine could own, roughly by value:

* **A hull build that always succeeds.** `b3CreateHull` fails when the vertex, face or edge limits are exceeded, or
  the hull is thin (thinner than the larger of `B3_LINEAR_SLOP` and 0.1% of its largest extent), so
  `createHullWithKey` retries smaller vertex budgets (a triangulated hull hits the half-edge limit well below the
  vertex limit), and `fitShapeOriented` and `hullCentroid` use the same ladder (`kHullBudgets`). Wanted: simplify until it fits, or say which limit failed.
* **Mass overrides that persist.** Houdini's point is the centre of mass. `applyMassByHandle` therefore moves the
  centre to the body origin (parallel axis theorem by hand), scales the inertia or installs an explicit one with
  `b3Body_SetMassData`, and must run again after every shape change or type change, before the next step. Wanted: a
  body-level override (centre at origin, inertia scale, explicit inertia) that survives
  `b3Body_ApplyMassFromShapes`.
* **Events across steps.** Box3D clears move, joint, hit and impulse events at the start of each `b3World_Step`, so
  with Substeps the solver merges them after every step (`brokenThisFrame`, `st.moves`, `hitPairs`, `collectImpacts`
  appending). Impacts come from the fork's contact impulse events (`getContactImpulseEvents`). A `b3ContactHitEvent`
  has the approach speed but no impulse, so with Impact Min Speed on a record is kept only when its body pair also had
  a hit event (`updateHitEvents`, `hadHitEvent`). Wanted: events that accumulate until cleared, so the per-step
  merging goes.
* **Live contact recycling flag.** `b3Body_EnableContactRecycling` only reaches contacts made afterwards (`contact.c`
  sets the flag at creation), so `setContactRecyclingByHandle` disables and enables the body (`rebuildContacts`).
  That wakes the touching bodies and zeroes the body's velocity, which the wrapper saves and restores. Wanted: the
  setter updates existing contacts. `setSurfaceByHandle` rebuilds after a rolling resistance or tangent velocity
  change too. The material itself needs no rebuild (the shape setters invalidate recycling and
  `b3UpdateConvexContact` and the mesh contact update re-read it), but sleeping bodies resting on the changed body do
  not update their contacts: the rebuild is what wakes them (a conveyor turned on under resting boxes). Waking the
  touching bodies alone would do.
* **Generic joint.** No 6-DOF joint with a lock, limit, spring and motor per axis, so SideFX Hard, Soft, Spring and
  Cone Twist are approximated by weld, distance, motor and spherical joints (`Box3DSideFX.cpp`,
  [joints-sidefx.md](joints-sidefx.md)): Hard's rotation is a motor joint with a stiff angular spring because Box3D
  has no rigid rotation-only joint, and Cone Twist loses its translation ranges and motors. One joint with per-axis
  settings would remove the mapping and the unmapped list above.
* **Anchor DOF attributes.** RBD Bullet Solver reads two point attributes of a constraint network's anchors, `condof`
  (an int: the number of DOFs the anchor constrains, 3 a point, 2 a line, 1 a plane, 0 none) and `condir` (a vector: the
  line's direction or the plane's normal), and Box3D ignores both (every case below is a plain point joint). On a Hard
  `position` line with the attribute on both points, a box hung from a pivot 0.5 from its centre: `condof` 2 with `condir`
  y falls straight (a line along y), with x slides along x (y and z held) and with z hangs; 1 with y slides in the plane
  (x to 27 in 2 s, y held), with x falls; 0 falls. Only the second anchor's counts when the first is a point (first 2,
  second 3 hangs as with none; first 3, second 2 slides). With one point carrying `condof` and the other not the
  missing one reads 0, so the joint is free. `all` with `condof` 2 on `condir` z swings (the rotation about z freed) and
  the `rotation` type holds nothing in either: not worked out. No Box3D joint is a line or a plane (a prismatic one also
  locks the turn, a point joint turns freely), so this needs the generic joint above; `condof` 3 and a hinge about an axis
  (revolute) are already joints. Probes only, no test.
* **Joints to the world.** `b3CreateJoint` needs two valid, different bodies, so a null `BodyHandle` uses
  `Impl::anchorAt`, a shapeless static body per `Impl::kAnchorCell` cell made on first use. Wanted: a null body means the world.
* **Checks that survive Release.** Box3D checks most inputs with asserts, which a Release build compiles out, so every
  entry point cleans its input first: mesh vertices and indices, height field size and scale, hull points,
  quaternions (`sanitizeQuat`), negative material values, rolling resistance, tangent velocity. Wanted: validation
  that clamps or fails in every build.
* **Mixing modes in the engine.** Friction and restitution mixing are context-free callbacks, so each rule is its own
  function (`frictionRule`, `restitutionRule`) called through a pointer per contact. An enum on `b3WorldDef` would
  avoid the call.
* **Wheel angular separation.** `b3Joint_GetAngularSeparation` is a todo that asserts for wheel joints, so
  `jointFeedback` returns 0.
