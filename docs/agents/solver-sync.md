# Solver: sync, skip fingerprint, threading

The per-object sync pass, the skip fingerprint and threading. The step order:
[solver.md](solver.md). What the sync does to a body: [bodies.md](bodies.md). Index and rules:
[CLAUDE.md](../../CLAUDE.md).

## syncObject (per object)

`syncObject` is the driver; the passes are helpers in `Box3DPointSync.cpp`: `collectSlots`, `readSlots` / `readSlot`,
`planSlots`, `reserveMirror`, `ApplyPass` (pass 2) and `NameIndex` (the `name` map for joint anchors). A cancel in
`planSlots` or `ApplyPass::run` makes `syncObject` return early.

1. Read-locks the `SIM_Geometry` (objects without one are skipped). `PointAttrs` binds
   `id, active, v, w, orient, restxform`.
2. Box3D Data: body type and `BodyProps` (its values that change existing bodies), plus Add Impact Data.
3. **Skip check** (see below). On a skip, the object's entries are counted and nothing per point runs.
4. Otherwise binds the remaining attributes and builds the `ScanContext` (world, geometry, attributes, node settings,
   shape sources, georep lookup) that the per-point helpers take.
5. **Pass 1** (`collectSlots`: offsets, parallel above `kMinParallelCollect` points when the point map is trivial,
   offset = point number, else a serial walk; `resolveAutoIds`: the solver's own ids read in parallel from the same
   count into a compact list, which the serial repeat check walks; `readSlots`: parallel above `kMinParallelReadPlain`
   points, `kMinParallelReadPacked` with primitives): per point body id (`id`, else the point number = its position in
   the walk), key, `getPackedInfo` (with the 3x3's row scale, kept for the write-back), `readPointState` (a packed
   point's `restxform` rotation is split once and kept on its slot, `Box3DRestCache`, until the attribute's data id
   changes), `active`, the mirror entry (read only), and whether it needs shapes built: new body, or a rebuild
   (`deforming`, `bullet_autofit_valid == 0`, convex / concave scale change). **Pass 1b** (`planSlots`; parallel, chunks
   of `kPlanChunk` with an Escape check between): `planShapes` for those points, into a per-scan plan list
   (`Box3DPointSlot::plan`). Hull building, the slow part of a rebuild, happens here; `ShapeSources`, `GeorepLookup`
   (mutexes) and Box3DWorld's hull calls are thread-safe. Bodies planned from one source share their `BuiltShapes`
   (`ShapePlan::built`, a reference count, not a copy), and a new packed body's rest is worked out here too (`RestInit`,
   `computeRestInit`; the array is not cleared first, so the threads that fill it first touch its pages) so pass 2 only
   copies it. The slots that need a plan are found in parallel (`slotsNeedingPlans`). Pass 2 takes the plans
   (`takePlan`). **Pass 1c** (`stampQuietSlots`; parallel): reads the settings (`SlotPlans::props`) of the points that
   need them (new, rebuilt, every one when a settings marker changed), and stamps the entry of every point with nothing
   to apply (it owns the entry: same offset and id; pose, type and settings equal the mirror's; not kinematic,
   deforming, dead or a problem point), so pass 2 only lists it. A duplicate `id` never qualifies, so the entry stays
   with the point that last owned it. An animated kinematic body that is settled the same way except for its pose gets
   its target set here (`driveSlot`: the target, or the velocity cleared when it stops), and is listed by pass 2 the
   same way. Box3D's target call takes no lock: on an awake body it reads that body and writes its velocity, so distinct
   bodies run in parallel (`setAwakeTargetTransformByHandle`, `clearVelocityByHandle`, which never wakes a body). An
   asleep or disabled body would have to wake, which moves bodies between Box3D's solver sets, so it stays with pass 2.
6. **Pass 2** (`ApplyPass`; serial, in body id order, point order for equal ids, so the bodies are created in the same
   order whatever order the points are in and the result does not depend on it, test `point_order`; the `name` index
   still takes the first point in point order, sorted in `NameIndex::finish`, test `duplicate_name_point_order`):
   duplicate `id` -> counted, first wins (test `duplicate_id_first_point_wins`); non-finite `P` -> counted, its body
   removed; `dead` -> queued for deletion, its body removed; unknown key -> `addPointBody`; known key ->
   `updateExistingBody`: mid-simulation updates (shape rebuild, then settings), type change (`wantedType`), then the
   animated target or an external edit (`poseDiffers`, eps 1e-5, q and -q equal -> `setTransformByHandle` only if the
   place differs (`placeDiffers`: a `v` / `w` edit alone is not a move), then `setVelocityByHandle`). Both paths then
   share one tail: point bookkeeping and stamp, queued point writes, the object's body list. When the scan has at
   least `kMinBulkCreate` points and the mirror holds at most a quarter as many bodies (a first frame, a rebuild),
   pass 2 runs between `beginBulkCreate` / `endBulkCreate` (a scope guard in `syncObject`): the new bodies'
   broad-phase proxies are built into the tree at the end, one build instead of one insertion each (fork:
   `extern/box3d/CLAUDE.md`; test `bulk_create`). A scan adding a few bodies to a large world inserts as before.
7. Records the fingerprint; problems (failed bodies, duplicate ids, bad P), deforming bodies and driven animated bodies
   keep the object scanning.

## Ids

A body's key is `(object id, id)`. A point's `id` is its attribute, and an object that has none is given one, as RBD
Bullet Solver does (the geometry it writes back has an `id` of the point numbers), so deleting points leaves every other
body its own. The first full scan of an object without `id`
keys by point number as before (`Box3DObjectSync::idsCreate`); `writeAutoIds`, before the points are deleted, writes the
`id` attribute (default -1) of those numbers and the detail attribute `kAutoIdName`, the next unused id. The detail
attribute is what marks the ids as the solver's own, because a VEX-made `id` also defaults to -1. For such an object
`resolveAutoIds` (between `collectSlots` and `readSlots`) treats a point at -1 or repeating an earlier point's id (a new
point from a SOP Solver, a copied piece) as new: it takes `nextAutoId` and is queued in `Box3DObjectSync::idWrites`.
A user's own `id` is never changed, and a duplicate there is still counted (test `duplicate_id_first_point_wins`). Test
`deleted_points_without_id` (with and without points added later, against ids of 4 to 8 and the next two).

## Skipping the sync scan

`Box3DObjectSync::fp` (`Box3DSyncFingerprint`): point count and offset range (plain points only; packed topology is
assumed fixed, a new instance gets a new `id`), data ids of `P`, `orient`, `v`, `w`, `id`, `active`, the node body
type, and the **prop markers**: data ids of `kPropAttribNames` (the attributes that change settings, ask for rebuilds
or rename pieces, looked up by name; the table is in `Box3DAttribNames.h` and `Box3DSyncFingerprint::kNumPropIds` is
its length), the primitive list's data id (`primitiveListDataId`: packed transforms are intrinsics; bumping it is up
to whoever edits a primitive, so an edit that does not is picked up on the next scan) and the node's `BodyProps` and
Add Impact Data. The fingerprint keeps the node's `BodyProps` itself (`nodeProps`) and compares it with
`BodyProps::operator==` (two NaNs are equal, so an unchanged NaN setting still skips), so there is no hand-kept field
list and no hash collision. Equal fingerprint -> skip.

* Recorded at the end of a scan and again at the end of a step that wrote the object's geometry (`noteOwnWrite`, then
  `recordFingerprintsAfterWrites` once per object after every write lock is released, since releasing may bump ids). A
  debug log showing `full scan, changed: ...` every step means something else touches the geometry after the solver.
* `forceScan` keeps an object scanning after a write the scan must act on (`active = 1`, `dead = 1`, deleted points).
* Records of objects not seen are erased, so a returning object scans. A fresh world starts without records.
* Debug builds log `sync: N of M object(s) unchanged, scan skipped` when objects are skipped.
* Whole objects skip on their own markers: [whole-object.md](whole-object.md).

## writeResultsBack

The write-back after the step (`Box3DWriteBack.cpp`): [write-back.md](write-back.md).

## Threading

Box3D starts no threads of its own: every world gets a `Box3DHoudiniTasks` (`b3dop::TaskRunner` over `UT_TaskGroup`,
each task in a `UT_TaskScope`), so all worlds share Houdini's TBB pool. Safe because tasks carry their worker index,
the stepping thread runs solver worker 0 (which can finish alone, so a busy pool cannot deadlock), and `step` runs
inside `tbb::this_task_arena::isolate`. Without a runner (the tests) Box3D uses its own pool. Driving the step with
`b3World_BeginStep` / `ContinueStep` over the same runner gave the same step time (piles of 4000 and 30000 boxes), so
the callbacks stay.

Worker count: `autothreads` (off by default) = `UT_Thread::getNumProcessors()`, else `threads` (default
`defaultWorkerCount()`, `Box3DCpu.h`: physical performance cores), never above Houdini's count; a change rebuilds the
world.

The step's own per-body passes run in parallel too: `mergeMoveEvents` (a frame's first step's events are the moves,
their bodies noting a slot only if a later step needs it, `moveSlotsPending`; a later step with the same bodies in the
same order replaces them without touching a body, else events are sorted into overwrite / new slot / no entry and
slots numbered by a serial pass), `collectMovedBodies` and `resolvePointOffsets` (stored offsets checked in parallel,
only the moved points looked up serially), with `kCheapGrain` tasks. The shape-type (`GeorepLookup`), source-summary
and fit lookups of the parallel shape pre-pass keep each thread's last hit, so the threads do not all take the same
shared lock per point. `planShapes` keeps each thread's last build (`ShapeMemo`: keyed by the source's shared
implementation, shape type, packed scale and pivot, pscale / scale, autofit, static, the primitive overrides; valid
for one scan, the `georep.generation`), so the instances of one packed source build their shapes once (test
`instances_differ`). A `thread_local` scratch vector must be bound to a reference before a lambda uses it: each worker
thread has its own copy. Those scratch vectors are also why the whole solve (`solveObjectsSubclass`, which runs
`solveStep`) and the collision guide build run inside `UTisolate`: a thread waiting in a parallel loop then runs only
that loop's tasks, so another world's solve cannot start on it mid-wait and overwrite a buffer the first still reads.
Test `parallel_matches_serial` compares one thread with all. The plugin's loops use
`UTparallelFor` past thresholds (`kMinParallelPoints` and neighbours, `kMinParallelForces` for Force DOPs, in
`Box3DSolverInternal.h`; overridable from the environment in debug builds); parallel lambdas only read shared data or
write their own element. The world and mirror are touched in serial passes; the shared-state mutex is held for the
whole step.
