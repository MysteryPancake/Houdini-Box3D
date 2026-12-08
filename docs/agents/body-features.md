# Bodies: per-attribute features

What each point attribute does to a body (sleep, CCD, locks, filters, impacts, ...). How a point becomes a body and how it
is updated: [bodies.md](bodies.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

## Per-attribute features

* **Centre of mass** (`computecom`, default on as Bullet's): `applyBodyMass` ->
  `applyMassByHandle(comAtOrigin = !computecom)` after creation, rebuild, retype to dynamic and mass changes. On,
  Box3D keeps the shapes' own centre of mass and the point (the body origin, a packed point's pivot) orbits it;
  velocity is the centre's. Off, the centre is moved to the point. Bullet moves the point to the centre of mass and
  writes `pivot` instead; the packed transform (where the geometry is), `v` and `w` agree, also with a joint, point
  forces and Glue (`bullet_computecom`, `bullet_computecom_cases`). Whole objects always move it (`wholeObjectPose`
  handles RBD State's own `computecom`).
* **Mass** (`computemass`, `density`, `inertialtensorstiffness`): `boxDensity` = density with computemass, else
  mass / volume. With computemass the mass is written to `mass` on creation, rebuild or change.
* **Bounding Box Inertia** (solver parameter `boundsinertia`, `Box3DSharedState::shapeBoundsInertia` ->
  `BodyProps::shapeBoundsInertia`, Advanced › Mass & Inertia, off by default in the DOP and the Solver SOP): Bullet takes a convex hull's inertia
  from the solid box over its bounding box plus the collision margin, which is much larger than the hull's own, so
  its pieces spin more slowly. With the toggle on `applyBodyMass` gives a body whose shapes are hulls (or several
  shapes) that box's inertia: `Box3DWorld::boundsInertiaExtentsByHandle` measures the shapes' extents in the rest
  frame (`restRot`) plus `kBulletInertiaPad`, and `boundsInverseInertiaIn` turns the box's tensor back into the
  body's axes. Whole objects take it too (`syncWholeObject` sets `shapeBoundsInertia`; RBD State's own Use Bounding Box
  inertia, `whole-object.md`, replaces it, and the RBD Bullet Solver reads neither that nor Compute Inertial Tensor:
  `rbd_object_inertia_bullet`). Left out are a body of one box (a hull of six perpendicular faces), sphere or capsule, a mesh, and bodies with a custom inertia. Measured against Bullet in `bullet_hull_inertia` (a tetrahedron
  within 1% and an icosahedron within 4% at 1 m, the tetrahedron within 1.2% from 0.2 to 5 times that size and the
  icosahedron 14% off at 0.2). The pieces of a Glue as One Body compound keep the true inertia of the
  merged shapes (`compoundsync::eligible` does not look at the flag), where Bullet sums its pieces' box inertias.
* **CCD threshold** (`ccdthreshold`) -> `b3BodyDef::safetyFactor` (Box3D's name; negatives keep the default).
* **Fast rotation** (`fastrotation`) -> `allowFastRotation`; without it Box3D caps spin at `B3_MAX_ROTATION` per Box3D
  step (the DOP step over Substeps).
* **Fixed rotation** (`fixedrotation`) -> `b3BodyDef::fixedRotation`, live through `b3Body_SetFixedRotation`: a zero
  inverse inertia and the angular velocity held at zero, kept through `b3Body_SetMassData`. Box3D also zeroes the spin
  a kinematic target asks for, so an animated piece with it on keeps its orientation. Body-level for Glue as One Body
  (`sameBodyLevel`). Box3D's own; Bullet has no such attribute.
* **Collision filtering** (`collision_categorybits`, `collision_maskbits` read as `GA_ROHandleID` so `-1` means every bit;
  `collision_groupindex`) -> the shapes' filter. Affector bodies use the defaults. Bullet's `collisiongroup` /
  `collisionignore` names become these bits in the Box3D Solver SOP (`collision_names` in `b3d_prepare.py`, a subnet
  on the pieces and on the colliders: an Attribute Promote (unique) per geometry, `used_groups` joins the names once,
  and the point wrangle `COLLISION_NAMES_VEX` sets each point's bits, so both sides number the groups alike): bit 0 is
  no group, groups take bits 1 to 30 in sorted order, a piece's mask lacks the groups its pattern matches. Box3D
  collides two bodies only when each mask has the other's category, but Bullet does when either piece's pattern leaves
  the other's group alone (`SIM_BulletRigidBody::checkCollideWithOverride`, in the HDK's `SIM_SolverBullet`), so
  only both ignoring each other stops them: `used_groups` also writes `__allows` (per group, the groups some of its
  pieces leave alone, over the pieces and the colliders) and the wrangle adds the groups whose pieces allow its own
  to its mask. A group whose pieces have different patterns lets all of them in. Ignoring one piece by name (rather
  than a group) and ignoring a DOP object by name are not representable.
* **Animated** (`animated` with `active = 0`): kinematic; a pose edit becomes
  `setTargetTransformByHandle(cur, stepDt)` and a step without one zeroes the velocity, on the thread pool for awake
  bodies with nothing else to apply (solver-sync.md, pass 1c). Only `v` and `w` are written back, the velocity the
  target asked for ([write-back.md](write-back.md); Box3D's `w` is a small-angle one, about 1% low at 30 degrees a
  step; `solver_sop_animated_velocity_bullet`). A dynamic body made animated again loses its velocity.
* **Static** (`active = 0`, not `animated`): `v` and `w` are zeroed after the step whenever the sync reads any
  (`kStill`), so also one written again each step, and a piece made active starts from what is written that step
  (`solver_sop_static_velocity_bullet`). A piece static only for want of a shape keeps them.
* **Launch** (`solver_sop_animated_launch_bullet`): a piece animated ever since the object's first step (marked
  `kAnimatedFromStart` in `box3d_wasanimated`) takes the source SOP's `v` / `w` of that step when it is first made
  active, each only where the SOP has it, over a velocity set inside the solver too (`writeLaunches`), as Bullet's.
  Without the attribute it keeps the animation's velocity. Found only on a walk of the followers.
  A piece that becomes animated mid-simulation (no mark yet, `Box3DSourceFollower::joined`) goes to its source's pose
  even when the source is still, moved there as a target (`solver_sop_animated_joins_bullet`).
* **Source following**: an object
  with `SourceObject` data follows its source SOP (`followSourceSops`, Box3DSourceSync.cpp, as RBD Bullet Solver):
  before the sync, each such piece (inactive with `animated`; or every piece of a Kinematic Box3D Data) whose pose in that SOP at the step's end
  changed since it was last read (`Box3DSourcePiece::pose`; the first read compares with a step earlier, for
  the velocity; on the object's first step, by its creation time, every piece is written even when its source is
  still, as Bullet's; a state rebuilt later (a reloaded checkpoint) does not, so it leaves edits since alone,
  `sop_solver_edit_reload`. A moving piece read for the first time has its body, once the sync made it there, put
  back where the piece was a step earlier with its pose as the target (`startSourceVelocities`), so that step has
  the animation's velocity; in a world rebuilt mid-simulation it is put back already before the joints are made
  (`placeSourceStarts`), since their anchors were written there (`moving_collider_rebuild`); only `animated` pieces get it and the `v` / `w` write-back, not the other pieces of a
  Kinematic Box3D Data) gets P and `orient` (since rest) written as an edit, matched by `name`
  (looked up again only for the points whose name changed: `Box3DSourceCache`, test `animated_reordered_source`). The
  followers are found again only when `followersKey` (point counts, data ids of `name`, `restxform`, `active`,
  `animated`) changes. An active piece is never followed, whatever its `animated` (test
  `solver_sop_active_animated_bullet`). The step's own writes renew those ids, so `recordFollowersKeyAfterWrites` records the key again with the
  sync fingerprints, unless points were deleted (the counts differ) or a new `restxform` was written (`forgetFollowers`).
  The SOP object's transform applies when the data's `usetransform` is on. The piece's packed transform becomes the source
  primitive's, as Bullet's: the new absolute rotation, so it is drawn as posed, and the source's row lengths, which
  size the shapes (a convex or concave piece is rebuilt). On the first step they replace a `pscale` the packed object
  baked in at creation, so a piece made with `pscale` 2 collides at its source's size from then on, and the point's
  `pscale` goes to 1, as Bullet writes it (`animated_follows_source` compares the 3x3, `pscale` and the collider's
  size). A changed source scale (`animated_scale_follows_source`) is also written to the point's `scale`
  (against its `restxform`, added at 1 on every point when the first one changes), as Bullet's; a `scale` the points
  already have is corrected to that on the same writes. A static SOP leaves
  other edits (a SOP Solver) alone. Each call finds a SOP path once (`FoundSops`: an RBD Point Object's objects all
  name one SOP), and an object whose geometry has no `restxform` (an RBD Object's) is passed over before the rest is
  read (0.35 ms a step for the 1536 objects of `bench.py objects`).
* **Deforming followers** also take their source piece's geometry and packed pivot when posed, and are posed when
  these change alone (`writeFollowerShapes`); their `restxform` and `pivot` stay.
* **Deforming pieces** without `animated` (static or dynamic) take their source piece's geometry in the same pass
  whenever its pose, points, wiring or packed pivot change (`writeDeforms`, `packedShapeSignature`), as RBD Bullet
  Solver: `restxform` and `pivot` become the source's now, `P` moves by what `pivot` did, `orient`, `pscale` and
  `scale` stay. One that has just stopped following (`kSourceFollowed` in `box3d_sourcestate`) has made no motion of
  its own, so it is put at its source with `orient`, `pscale` and `scale` reset. One that stopped following without
  deforming is marked `kSourceReleased`: deforming later, it stays where it is, its `orient` taken against the new
  rest. An inactive one its source has moved is kinematic from then on (`kSourceDeformMoved`, read by `readSlot` and,
  in a world made anew, `addBody`; a mesh, baked compound or plane stays static), so it carries what rests on it from
  its second move. A body made for a piece first read while moving (the object's first step, a rebuilt world) starts
  that step where the piece was, its pose as the target (`startSourceVelocities`, as a follower), so it carries from
  the first; its point is not marked `box3d_wasanimated` (`deformDriven`), so `animated` given later
  still sends it to its source. One first read after the object's first step is also written if its rest is not where
  the source has it (`restIsStale`): `deforming` was set after the source had moved. A `name` that two points of the
  object or of the source have, or a source packed as another primitive type, is not taken: it is retried and
  reported every step, even once the source stands still, and its point marked `box3d_sourcerefused` (the Solver SOP's outputs,
  [solver-sop-io.md](solver-sop-io.md)). Geometry read whole every step (a Solver SOP Deforming collider: `reimported`
  in the SourceObject data, [assets.md](assets.md)) is left to the import. A live joint on such a piece goes with it, on purpose: RBD Bullet Solver keeps the anchor at its
  authored place, as does a joint made here afterwards. With `deforming` on the Proxy input only, the Geometry output
  stays at its start place in both solvers. Tests `solver_sop_deforming_geometry`, `solver_sop_deforming_handover`, `solver_sop_deforming_shared_name`,
  `solver_sop_deforming_late_bullet`, `solver_sop_deforming_refused`, `solver_sop_deforming_fragments`,
  `solver_sop_deforming_rebuild`, `packed_object_deforming_keyed_off`.
* **Drag and speed limits** (`airresist` ... `angaccelmax`): [motion-limits.md](motion-limits.md).
* **Fast object** (`fastobject`): Box3D's `isBullet`, renamed (Houdini's `isbullet` means something else).
* **Sleep and enable** (`enablesleep`, `awake`, `enabled`, Box3D's own model):
  * `enablesleep` and `enabled` are live settings; toggling `enabled` is `b3Body_Enable` / `Disable` (expensive). A
    disabled body has no move events, so it is not written back.
  * `awake` is state: `isAwake` at creation, then edge-triggered. `Box3DBodyMirror::awake` is the attribute as last read
    or written; a `checkProps` scan that finds a different value treats it as a user write (wake or sleep), and the
    write-back writes the attribute only when a move event disagrees with the mirror.
  * `sleepByHandle` sleeps the whole island and Box3D may refuse; the next move event then writes `awake = 1` back.
  * Forced sleep also sleeps touching bodies, but Box3D reports no move events for them, so their `awake` stays 1
    until they wake and sleep normally.
* **Contact recycling** (`contactrecycling`): per-body flag; the distance is world-wide
  (`WorldSettings::contactRecycleDistance`, set after `b3CreateWorld`). A pair recycles only if both bodies have the
  flag. Existing contacts keep the flag they were made with, so `setContactRecyclingByHandle` rebuilds an awake dynamic
  body's contacts (disable + enable, velocity saved and restored).
* **Rolling resistance and conveyor velocity** (`rollingresistance`, `tangentvelocity`): the shapes' surface
  material (negatives become 0). Tangent velocity is shape-local, so friction must be above 0. Live changes
  (`setSurfaceByHandle`) also rebuild the body's contacts, because Box3D skips material updates on recycled contacts.
  Affector meshes keep these out of their signature, so an animated belt speed updates the shapes, not the mesh.
* **Impacts** (Box3D Data Add Impact Data): `recordImpacts` records Box3D's contact impulse events of the step (one
  per manifold point, in the awake set) for both bodies whose object asks (the sleeping side too, unless it is an
  asleep dynamic body), as a fresh `SIM_Impacts` each step (`addPointImpact`, normal pointing at the body that gets
  the impact; no Feedback data). `collectImpacts` decides each event's records (up to four: each awake side, itself
  and the other body) in a parallel pass, with the merge key and the earlier step's hit it joins (Substeps), then
  appends them in event order serially, so the records do not depend on the threads. `addPointImpact` is most of the
  cost, so a frame's time grows with the manifold points in contact: it appends to sixteen arrays and the arrays
  start empty each step, so about half of its 113 ns a record (3,468-box pile) is the arrays growing. An object with
  `kImpactChunkRecords` records or more per task is written in parallel (`writeImpactRecords`): the first range goes
  into its `SIM_Impacts`, the others into throwaway sub-data of it, at most `kImpactMaxChunks` ranges, and the
  sub-data are merged in with `mergeImpacts` (a bulk copy, but each merge regrows the destination, which is why more
  ranges stop paying: 79 ns a record with 2 ranges, 55 with 4, 52 with 8). The merge is in range order, so the records
  are the serial ones (test `impacts_threads`). A glued piece run in a compound gets its records too
  ([glue-compound.md](glue-compound.md)).
* **Touch data** (Add Touch Data): per-point touch attributes from Box3D's begin / end touch events, in [touch-data.md](touch-data.md).
* **Dead** (`dead`): never stamped, so the body goes. With Reap Dead Points the point is queued as a `Box3DDeletion`;
  `deleteDeadPoints` resolves all queued points before deleting any, then bumps data ids and forces a scan. A packed
  point goes with its primitive, a loose point alone; a polygon's point (which aging can mark dead) is kept.
* **Aging** (solver Enable Aging): `age += dt` on every point (not on the creation frame without Solve On Creation
  Frame), and with a `life` attribute `dead = 1` once `age > life`, a life of 0 or less included (no `life` never
  dies), as RBD Bullet Solver (`solver_sop_aging_bullet`) and, for a positive life, POP (`aging_vs_pop*`). Reap Dead
  Points is on by default, as Bullet always deletes dead points; Reap At Frame End deletes in the same step, else the
  next sync does. The Solver SOP's age stage (an Attribute Create with Write Values off) gives the pieces `age` 0
  before the first step. Constraint primitives age too (`ageConstraints` in `Box3DJointBreak.cpp` adds the time step
  to their `age`, `create_constraint_age` makes it 0 on the first frame, `life` is ignored:
  `solver_sop_constraint_aging_bullet`). Parallel past `kMinParallelPoints`.
* **Active age** (Solver SOP only, `tools/assets/b3d_solver_activeage.py`; Add Active Age Attribute and Just Activated under
  Output > Attributes, on while Enable Aging is): RBD Bullet Solver's two wranglers, not C++. A SOP stage before the
  DOP network gives the pieces their first `active_age` (one time step if active) and Just Activated group or attribute;
  a Geometry Wrangle DOP behind an Enable Solver DOP in the Multiple Solver, bound to its own geometry, adds the time
  step while `active` is 1 (missing counts as 1) and resets it to 0 otherwise. Test `solver_sop_active_age_bullet`.
* **Time Scale**: Box3D steps by `stepDt = dt * timescale`.

**Point writes after the step** (`Box3DPointWrite`: `kAutofitValid`, `kMass`, `kRest`): grouped per object
(`forEachObjectRun`), offsets via `resolvePointOffsets`, then `noteOwnWrite`.

**Rest transform**: [bodies.md](bodies.md).
