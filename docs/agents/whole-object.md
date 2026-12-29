# Whole-object bodies

RBD Object style bodies: one body per DOP object. Index and rules: [CLAUDE.md](../../CLAUDE.md).

## Whole-object bodies (`syncWholeObject`)

The older RBD workflow: each DOP object (RBD Object, RBD Point Object, RBD Fractured Object's pieces) is one rigid body,
its state in the object's `Position` data instead of point attributes.

* Which objects (`isWholeObject`): the object has a `SIM_ColliderLabel` at `SIM_COLLIDERS_DATANAME` ("Colliders") whose
  label is not `SIM_COLLIDERLABEL_PACKEDOBJECT` ("PackedObject"). RBD Packed Object and RBD Object both attach the label
  (checked in Houdini); an Empty Object + SOP Geometry has none and stays per point. No user switch, as in Bullet.
* Pose: RBD Object's RBD State (an `RBD_State`, a `SIM_Motion`) is attached as `Position` (checked), and the object's
  Geometry data has `positionpath = ../Position`. `readWholePose` reads any `SIM_Position` there: pivot (object
  space), the world position of the pivot through `getTransform` (so the translation convention does not matter on
  read), orientation, and velocity / angular velocity (radians; `SIM_Motion::getAngularVelocity`) of a `SIM_Motion`.
  The body origin is the pivot, and `applyBodyMass` moves the centre of mass there, as for points. No Position data
  (only until the first write-back): the object where its geometry is, about the centre of its object-space bounding
  box, zero velocity.
* Object space = the geometry through its own transform (`SIM_Geometry::getTransform`; scale / shear baked into the
  shape points). Shapes (`buildWholeObjectShapes`) from Box3D Data's Default Shape / Create Convex Hull per Set of
  Connected Primitives: box / sphere / capsule fitted to all points (`fitShapeOriented`, as for points; see
  bodies.md), convex one hull (or per connected set), concave one hull per primitive `name` (or per connected set; a moving one of a single piece
  gets `kSingleConcavePieceNote`), or, on a static body, one triangle mesh of the polygons (winding flipped as for packed pieces; none: hulls); unkeyed
  hulls (by content); `none` or no points: shapeless static, carrying on
  with its velocity once it has shapes, as in Bullet (`shapeless_object`). The shape signature (`wholeObjectShapeSig`: geometry
  identity, P / primitive list data ids, counts, own transform, pivot, shape settings, whether the body is static)
  changing rebuilds the shapes on the same body. A body becoming static is retyped before the rebuild (a mesh needs
  it); one leaving static is rebuilt as hulls first (`updateWholeObjectBody`). Tests `static_rbd_object_mesh`,
  `static_rbd_object_retype`.
* Settings (`readDynamicProps` with unbound point attributes; changes go through `applyPropChanges`, read on every scan):
  Box3D Data whenever it is attached. Without it, the RBD Object's own data (`readRbdObjectSettings`, then
  `b3dop::rbdObjectSetup` over Box3D Data's defaults; option names from a Houdini 22.0 probe, read by name with
  `box3dDataOption` since none of the classes is in the HDK):
  * RBD State (`Position`, `RBD_State`): `computemass`, `density`, `mass` (the parameter, not a computed mass: Box3D
    computes density x volume from its shapes as for points), `inertialtensorstiffness` (the inertia scale). With
    `computeinertialtensor` on and `computeinertialtensortype` at Use Bounding Box (index 1, or a token containing
    "box" / "bound"), the inertia is that of a solid box with the mass and the geometry's object-space bounding box
    (`BodyProps::boundsInertia`, applied in `applyBodyMass`; the extents are measured again only when the geometry or
    its transform changes, `Box3DWholeObjectCache::boundsKey`); the scale still applies. `computeinertialtensor` off keeps
    the computed inertia (the RBD Bullet Solver reads neither the toggle nor the type, so its inertia does not change
    with them; the solver's Bounding Box Inertia gives the shapes Bullet's box inertia,
    [body-features.md](body-features.md); `rbd_object_inertia_bullet`). The node has no tensor parameter. Glue options
    are not read. `computecom` on (the default): the pivot is the geometry's centre of mass (`objectCentreOfMass`),
    as Bullet takes it: with Concave the centre of volume of its polygons taken as a closed mesh (`meshVolumeCentroid`;
    a polygon-less or open mesh falls through); with a hull per connected set the hulls' centroids weighted by their
    volumes (`Box3DWorld::hullCentroid`'s volume out-parameter); otherwise the centroid of the convex hull of all the
    object-space points. Each falls back to the next, the last to the bounding box centre, because Houdini's solvers
    fill `p` in themselves and it is (0, 0, 0) until then (the body would otherwise spin about the world origin, away
    from the shape; `bullet_rbd_box_settle`, `bullet_rbd_pivot`). Recomputed only when the geometry or its transform
    changes (`Box3DWholeObjectCache::pivotKey`). `computecom` off: `p`, read through
    `getPivot`.
  * `SolverParms` (`ActiveValue`, Create Active Object): off makes the body static (`rbdObjectSetup`), as `active = 0`
    does on a point. Read every step, so toggling retypes the body. In practice Houdini does not give the solver an
    object with it off (a Static Object does not reach `syncWholeObject` either): it is an affector, a static collider
    that follows its Position as a kinematic body ([static-colliders.md](static-colliders.md)).
  * `PhysicalParms` (`SIM_PhysicalParms`): `friction`, `bounce`. `dynamicfriction`, `bounceforward`, `temperature`
    have no Box3D equivalent.
  * `Geometry/BulletData` (`SIM_BulletData`): `bullet_georep` (unknown names, and plane: the default shape),
    `bullet_groupconnected`, `bullet_autofit`; with AutoFit off a box / sphere / capsule is built from `bullet_primS`
    (half extents, as for points), `bullet_primT` (offset from the pivot), `bullet_primR` (Euler XYZ degrees),
    `bullet_radius`, `bullet_length` instead of being fitted (`wholeObjectShapes`; the spec is in the shape
    signature). Padding / shrink and Bullet's sleep options stay unread (see "Not supported on purpose" in
    [reference.md](reference.md)); `bullet_add_impact` is not read either, so Impacts stay opt-in through Box3D Data.
    Values Box3D cannot use (non-positive mass / density / inertia, negative friction / bounce, non-finite) keep Box3D
    Data's defaults. Houdini's RBD Object defaults match Box3D Data's (`nodeBodyDefaults`: density 1000 with Compute
    Mass, so a 1 m box is 1000 kg; friction 1; bounce 0.5; a convex hull). Body type is the node's, or static with
    Create Active Object off (no `animated`).
* Mirror: one entry, key `makeBodyKey(objectId, kWholeObjectId = -1)`, `Box3DBodyKind::WholeObject`, `pivot`, no point
  (`pointOff` -1, `pointIndex` -1 in Impacts).
  `Box3DObjectSync::wholeObject` makes aging and point `force` / `torque` skip the object; Force DOPs still apply.
  Joint anchors name the object (Anchors: an object with one body).
* Skip (`wholeObjectMarks`, `Box3DObjectSync::wholeMarks`): the unique ids (`dataMark`; Houdini gives a data a new one
  on every non-const access) of the Geometry and Box3D Data, or without it SolverParms, PhysicalParms and BulletData,
  with `geometryIdentity`, the geometry's own transform and the solver's Bounding Box Inertia. Those equal, and the
  Position data the one the mirror agrees with (`positionMark`: read by the last scan or written since), the scan is
  skipped and the entry stays live under `liveStamp`, as a skipped point object's. A driven kinematic body keeps
  scanning, so its velocity is cleared. Debug builds log `scan skipped`.
* Edits: Position data other than the one the mirror agrees with and differing from the mirror (`poseDiffers`), or a new
  pivot, teleports a static or dynamic body and wakes it (`b3Body_SetTransform` does not), as an edited point does. Test
  `rbd_object_moved_at_rest`. A kinematic one (a Kinematic Box3D Data) gets `setTargetTransform(cur, stepDt)`
  instead, so it pushes what it touches, and its velocity is cleared on the first step without an edit (`driven`), as an
  `animated` point. It is not written back. Test `rbd_object_kinematic_pushes`, against Bullet
  `bullet_kinematic_object_push`.
* Write-back (`writeWholeObjects` in `Box3DWriteBack.cpp`, from `writeResultsBack`'s move events), in three serial
  passes, timed apart. `wholeObjectPosition`: the `SIM_PositionSimple` at `Position` (created as a `SIM_Motion` if
  missing; other `SIM_Position` kinds are left alone with a warning); `setWholeObjectPivot`; `setWholeObjectPose`:
  orientation, translation, then velocities when it is a `SIM_Motion` (RBD State stays an RBD State). SIM data setters
  are not known to be safe on several threads, so none runs in parallel. The translation is first written as "pivot
  displacement" (rotate about the pivot, then translate); if `getTransform` does not then put the pivot on the body, it
  is rewritten as the pivot's world position. The mirror takes the data read back as the next scan reads it (float
  storage, with the mirror's pivot), so a node that touches the data without moving it is not an edit, and
  `positionMark` the data's id. Double-precision setters (`setPosition(UT_Vector3D)`). Cost on `objects` (1536 RBD
  Objects): Taking Data 4.8 ms a frame, Houdini's copy-on-write of the data the simulation cache shares with the
  previous frame (0.28 with Cache Simulation off); Setting Values 1.3, Houdini's option setters and the read-back.
* HDK, from the reference: `SIM_ColliderLabel::getColliderLabel` (`GETSET_DATA_FUNCS_S`), `SIM_COLLIDERS_DATANAME`,
  `SIM_COLLIDERLABEL_PACKEDOBJECT`, `SIM_POSITION_DATANAME`; `SIM_Position::getPivot` / `getOrientation` /
  `getTransform`; `SIM_PositionSimple` `Position` / `Pivot` (V3) and `Orientation` (Q) GETSET; `SIM_Motion` (a
  `SIM_PositionSimple`) `Velocity` GETSET, `setAngularVelocity` / `getAngularVelocity` in radians;
  `SIM_Geometry::getTransform`; the GETSET float / double overloads from `SIM_OptionsUser.h`.
