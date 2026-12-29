# TODO

What is still to do, and what to add to the Box3D fork. Keep each item to a line or two; remove it once done. What is
unverified: [status.md](status.md), [status-areas.md](status-areas.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

## Glue and joints

* Breaking bonds, or sticky lines appended, every frame makes the Glue graph and the groups whole each time
  (`bench.py wall:w=210,h=105,compound=1,strength=10000`): only an incremental path would take that away. The sticky
  case (joint table, graph, `planGroups`, `applyGlueNoCollide`) is not measured.
* Advancing Glue still passes over every bond each frame: the decay and break test, and the copy back.
* Writing Joints still reads each bond's entry and finds its compound (`compoundBondReady`), on a fracture inside one
  moving compound (`bench.py fracture:sep=0.0415,compound=1`).
* Sticky lines landing on a pile glued to the ground with Glue as One Body rebuild its held compound: the cost of a large
  one is not measured.
* `glue_compound_kinematic`, toppled case (INFO): as one body all 3 bonds break on frame 14, later in Bullet and on
  welds. Not traced.
* Glue as One Body ([glue-compound.md](glue-compound.md)) leaves a whole group on welds when a piece has a SideFX Spring, a
  re-aimed joint, or a joint with Collide Connected off to a body outside the group.
* A group that never merged is worked out again only when the Glue graph or the bodies change, not when a piece's
  settings alone are edited.
* Constraint networks: the `anchor_pid` / `anchor_vid` matching. A missing `constraint_type` is `position` for Hard, Soft
  and Spring (`sidefx_hard_untyped`).
* SideFX constraint data not mapped: Soft plasticity, Hard's angular motors, Cone Twist's cones wider than 90 degrees,
  softness and translation ranges, its motor's soft-constraint and position targets
  ([cone-twist-motor.md](cone-twist-motor.md)).
* Bullet makes no Cone Twist joint for a line whose `constraint_type` is missing or `position` (only `rotation` and
  `all`); the plugin makes one for any.
* Slider Constraint Relationship (`sliderconrel`, `btSliderConstraint`) is not read. A slide range of 0 is a revolute joint
  and a rotation limit of 0 a prismatic one; both free (a cylinder) has no Box3D joint. Only the node itself makes one.
* Break Thresholds: no plastic flow and no VEX snippet. A Hard (all) line whose pieces touch reads only part of the
  load, as friction at the shared face carries the rest: Disable Collisions on reads it all, as Bullet's does either way
  (`bullet_hard_collisions`).
* The Force Threshold on Glue differs: Bullet's `force` is the difference of its pieces' forces times their mean mass
  (half of Box3D's for a hanging box). Bullet's is 0 on a Hard line (`solver_sop_break_force_bullet`).

## Bodies and shapes

* Bounding Box Inertia ([body-features.md](body-features.md)): `kBulletInertiaPad` fits a tetrahedron at any size, but an
  icosahedron is 14% off at 0.2 m (`bullet_hull_inertia`). What sets the difference between hulls is not known.
* Bounding Box Inertia on whole objects: a disc is 7% below Bullet's (`rbd_object_inertia_bullet`). RBD State's own Use
  Bounding Box has no pad, so it is 14% below that, where Bullet ignores the menu.
* A dense sphere mesh (Polygon Mesh, NURBS) rests at 0.46 to 0.48, Bullet's at 0.499: a Box3D hull keeps about 44 vertices
  and loses the poles. Keeping the farthest point per direction rested lower.
* Volumes: Bullet's packed one falls through, its RBD Object stays at 2, Box3D's falls.
* Height fields: holes from a mask layer, height fields on points.
* RBD Objects: `densityscale` changes the mass but not the centre of mass, which stays the geometry's
  (`objectCentreOfMass`, Bullet's rule; `piece_shapes_object_density`).
* A dynamic RBD Object with Geometry Representation Concave and no `name` is one hull, with a warning
  (`kSingleConcavePieceNote`), where Bullet collides its polygons (`bullet_rbd_object_hull`): Box3D collides meshes only on
  static bodies, so it needs a decomposition into convex pieces.
* A moving `concave` body packed as one fragment by another attribute is one hull (`collectFragmentPiece`), where a static
  mesh's pieces go by primitive `name` inside it ([piece-settings.md](piece-settings.md)).
* Bullet writes a packed piece's `P` at its shape's centre and moves its `pivot` there; ours stays at the pivot, so `P`
  differs for an off-centre shape, though the bodies move alike (`bullet_autofit_irregular`).

## Affectors, forces, sticky

* Point affectors answer nothing back: Bullet writes `Feedback` impacts onto the particles, which are not infinite
  mass there, so its box ends slower after a row of particles hits it (`point_affectors`).
* A pile on still particles stays partly awake after it lands (`bench.py particles:n=3468,frames=160`): the bumpy floor
  keeps some columns rocking.
* Point affectors in a rebuilt world start at their new places, without the step's velocity; mesh colliders start at
  their earlier pose (`usePreviousPose`).
* Objects solved by another solver: only RBD Bullet Solver's are tried (`other_solver`: packed ones are ignored as
  colliders, polygon ones push Box3D bodies one way). Vellum, FLIP and the rest are not.
* Force DOPs: Circle and Sphere of Drag, Fan and Impulse on the thread pool (their own circle formulas, not in the HDK
  headers), and Reference Frame's (the default by its header, no check: it needs a moving frame object).
* Sticky collisions ([sticky.md](sticky.md)) do not write `collision_vel`, `collision_relvel` and
  `numstickycollisionobjects`; pieces of a Glue as One Body compound and agents cannot stick.
* Sticky collisions: a network that reimports its SOP every step overwrites the lines, `stickycollisionignore` matches
  object names only, and Box3D also sticks side contacts that Bullet does not (mostly speculative, about a tenth more).
* Add Touch Data is object-level, so Box3D Configure has no per-group switch for it.

## Agent ragdolls

What differs, measured: [agent-ragdolls-bullet.md](agent-ragdolls-bullet.md). Tests go in `checks_agent.py`.

1. The gap to Bullet on PinnedRagdolls: joints that start outside their limits, and the legs' motors. `load_crowd_example`
   sets the Box3D Solver's Gravity to 0, as the example has a Gravity DOP.
2. Sheared transforms and Custom shapes: Bullet's masses and centres.
3. Crowds larger than `bench.py agents`' 324 agents are untimed.

## Box3D Solver SOP

* Emit RBDs is untested with Deforming pieces: their Packed Object reads the whole SOP every step, which would drop the
  emitted pieces.
* Emit RBDs with Global Substeps emits once per substep, as Bullet's (`solver_sop_emit_combined_bullet`): a scene has to
  throw the copies a box length a substep, or they collide as they appear.

## Box3D fork (`extern/box3d`)

Features to add in the fork. Once one exists, the wrapper maps it and the entry leaves this list.

* **Parallel joint orbit.** A parallel joint with a twist limit orbited at about 72 degrees: not understood.
* **Clipping into a fast kinematic collider.** A box resting on a collider lifted 0.5 a frame sinks into it instead of
  riding on top (`solver_sop_solve_first_frame_bullet`, INFO).
* **Level landings.** A box landing flat at speed tips up to about a degree ([status.md](status.md)), as a manifold's points
  are solved in order. Alternating the order, or solving a face contact's points together, would keep it level.
* **Wide cones.** `b3SphericalJoint_SetConeLimit` and `SetConeLimits` assert each angle is at most 90 degrees.

Workarounds in the wrapper that the engine could own, roughly by value:

* **A hull build that always succeeds.** `b3CreateHull` fails past its vertex, face or edge limits or on a thin hull, so
  `createHullWithKey`, `fitShapeOriented` and `hullCentroid` retry smaller budgets (`kHullBudgets`). Wanted: simplify until
  it fits, or say which limit failed.
* **Mass overrides that persist.** `applyMass` moves the centre of mass, scales or replaces the inertia by hand and must
  run again after every shape or type change, before the next step. Wanted: a body-level override that survives
  `b3Body_ApplyMassFromShapes`.
* **Events across steps.** Box3D clears its events at the start of each `b3World_Step`, so with Substeps the solver merges
  them after every step (`joints.brokenThisFrame`, `st.moves`, `hitPairs`, `collectImpacts`). Wanted: events that
  accumulate until cleared.
* **Hit events with an impulse.** `b3ContactHitEvent` has the approach speed but no impulse, so with Impact Min Speed on a
  record is kept only when its body pair also had a hit event (`updateHitEvents`, `hadHitEvent`).
* **Live contact recycling flag.** `b3Body_EnableContactRecycling` reaches only later contacts, so `setContactRecycling`
  disables and enables the body (`rebuildContacts`), which wakes its neighbours and has to save its velocity.
* **Waking on a surface change.** `setSurface` rebuilds the contacts too, though the material is re-read without it: the
  rebuild is what wakes resting bodies (a conveyor turned on under boxes). Waking the touching bodies alone would do.
* **Generic joint.** No 6-DOF joint with a lock, limit, spring and motor per axis, so SideFX Hard, Soft, Spring and Cone
  Twist are approximated ([joints-sidefx.md](joints-sidefx.md)): Hard's rotation is a motor joint with a stiff spring,
  Cone Twist loses its translation ranges and motors, and the anchors' `condof` / `condir` are ignored.
* **Joints to the world.** `b3CreateJoint` needs two valid, different bodies, so a null `BodyHandle` uses `Impl::anchorAt`, a
  shapeless static body per `Impl::kAnchorCell` cell. Wanted: a null body means the world.
* **Checks that survive Release.** Box3D checks most inputs with asserts, so every entry point cleans its input first
  (meshes, height fields, hull points, `sanitizeQuat`, negative materials). Wanted: validation that clamps or fails in
  every build.
* **Mixing modes in the engine.** Friction and restitution mixing are callbacks called through a pointer per contact
  (`frictionRule`, `restitutionRule`). An enum on `b3WorldDef` would avoid the call.
* **Wheel angular separation.** `b3Joint_GetAngularSeparation` asserts for wheel joints, so `jointFeedback` returns 0.
