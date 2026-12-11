# Bodies: updates, features, shapes

How a point becomes a body and how it changes mid-simulation. Step order: [solver.md](solver.md). Index and rules:
[CLAUDE.md](../../CLAUDE.md).

## Mid-simulation updates

Target behaviour is Houdini's Bullet solver. A new body is built from the same readers, so an untouched point compares
equal to what its body was built with.

* **Settings** (`readDynamicProps` -> `applyPropChanges`): the effective values (attribute, else Box3D Data) in
  `b3dop::BodyProps`, compared with `entry->props`; only setters for what differs run. Compared only when
  `checkProps` (prop markers changed, none recorded yet, or deforming bodies). Mass settings go through
  `applyBodyMass`, the same as a fresh build.
* **Shape rebuild** (`rebuildPointShapes`): on `deforming` (every step), `bullet_autofit_valid == 0` (once), a
  size-key change beyond 1e-4 relative for convex / concave (`autoScale`; packed row lengths or `pscale * scale`), or
  a concave body changing between static and not, or a packed piece whose 3x3 turned mirrored or back
  (`mirrored_midsim`). `planShapes` gives a `shapeSignature`; equal means nothing is touched, otherwise shapes are
  replaced on the same body (handle, pose, velocity kept), the mass reapplied and the body woken. No usable shape
  leaves it `shapeless`, hence static.
* Editing `bullet_georep`, `bullet_groupconnected`, `bullet_prim*` or the node's shape settings alone does nothing (as
  in Bullet); they apply at creation or a rebuild. After a build with `bullet_autofit_valid = 0` the solver writes 1;
  fitted sizes are not written into `bullet_prim*`.
* A point's `bullet_autofit` and `bullet_groupconnected` win over Box3D Data's settings, both ways, as Bullet's do over
  the object's (`bullet_group_connected` measures the second); both are in the shape memo key in `planShapes`.
* **`id`** is the identity key, no special values (no `id = -1` rebuild trick), except in an object whose ids are the
  solver's own (it has the `box3d_autoid` detail attribute): there a point at -1 or repeating an id is new
  ([solver-sync.md](solver-sync.md), "Ids").

## Building shapes (`addPointBody`, `planShapes`, `buildShapes`)

* Unpacked geometry: a point on a primitive that is not packed (`Box3DPointSlot::unpackedPrim`, set in `readSlot`)
  gets no body, and a body it had is removed. An object with such points and no packed point is not simulated at all
  (a warning naming it, with RBD Bullet Solver's wording and severity: `Warning::UnsupportedObject`); with packed
  points too, a warning (`Warning::UnpackedPrimPoints`). Loose points (no vertex) stay bodies, a Box3D extension
  (`pscale` / `bullet_georep` points; tests `pscale`, `messages`) where Bullet gives its unsupported-geometry warning
  (`unpacked_geometry_bullet`). RBD Point Object is not this path: it makes whole objects (`other_rbd_objects`).
  Either message repeats: an unsupported object leaves `syncObject` early with `canSkip` false, and unpacked points
  count in `problemCount`. Tests `unpacked_geometry`, `unpacked_geometry_bullet`.

* Defaults: `nodeBodyDefaults()` (Box3DWorld.h), Bullet's RBD values, also for objects without Box3D Data.
  `BodySettings()` keeps the core's own values for direct use of `Box3DWorld`.
* Type: `wantedType` (active -> node type; inactive -> static, or kinematic if animated; shapeless -> static).
* `createBodyWithShapes` (shared with whole objects) makes the body, adds the shapes, applies the mass, then the initial
  `v` / `w` (after the mass; not for static, animated or not-awake bodies). The mirror entry is inserted first and
  becomes the body's user data; it is erased if the body cannot be built.
* `buildShapes`, in order:
  1. Packed point: its geometry as `PieceGroup`s via `ShapeSources` (cached per source detail, and per
     `(source, first primitive)` for fragments, for one `syncObject`).
  2. Concave on a body that will be static (`Box3DPointSlot::staticBody`): one triangle mesh of the packed polygons
     (`staticMeshPiece`, `innerTriangles`), winding flipped from Houdini's, with a material slot per triangle and a
     mesh shape per filter ([piece-settings.md](piece-settings.md)); static RBD Objects too. The mirror keeps
     `concave`, `plannedStatic` and `meshShapes`. Becoming static retypes before the rebuild; leaving static rebuilds as
     hulls first, and a body with a mesh is never retyped away from static. No polygons: hulls.
  2b. `compound` (`ShapeType::Compound`) on a static body: the pieces of step 3 become the children of baked compounds
     (`markCompound` sets `BuiltShapes::compound`, `addCompounds` makes one compound per distinct filter). A moving
     `compound` is `concave`. Mesh children are in the core API only: the solver builds hulls and primitives.
  3. Convex / concave hulls: `pieceFromPoints` with a `packedHullKey`, `findHull` first, points only on a miss, else a
     fitted box with a note. Convex merges all pieces unless hull-per-connected; concave is one hull per piece, or per
     connected set with hull-per-connected. There a piece's first primitive may set `kPieceShapeAttrib` (fitted by
     `fittedPiece`: `fitShapeOriented` along the piece), `kPieceDensityScaleAttrib` (the body's `totalVolume`
     counts each piece times it, so a set `mass` is shared by weight) and its own surface and filter
     ([piece-settings.md](piece-settings.md)). A merged `convex` hull uses none of them.
  4. Box / sphere / capsule with autofit: `fitShapeOriented` (below).
  5. Nothing usable: `makeShapeSpec(pscale * scale)`, plus `applyPrimOverrides` only with autofit off (RBD Packed
     Object writes default `bullet_primS` / `bullet_radius` onto every point).
* Packed points sharing a `name` are separate bodies, as in Bullet (`name_fusion_probe`); Bullet's only coupling, the
  first point's starting `v`, is not copied.
* Notes become one node warning per kind, on the step a shape is built.
* A rebuild adds all of a body's shapes or none (`addAllShapes`): a body is never left with some of them. When it gets
  none it is static until a later rebuild gives it shapes (`Warning::PointFallback`).
* Point attributes win over Box3D Data, as in Bullet. `noteOverriddenData` lists the attributes present that replace
  a Box3D Data value changed from its default (`nodeBodyDefaults`; once per object, `overridesReported`): a value left
  at its default is not reported, so the Box3D Packed Object's attributes over its default Box3D Data are not.

**AutoFit** (`fitShapeOriented`, also for whole objects): the smallest box among the body axes and, from a throwaway
hull, each face normal paired with each of its edges. A turned frame must beat the body axes by `kTurnedFitGain`;
`canonicalFrame` picks the equivalent frame closest to them. In that frame (`fitShapeInFrame`, Box3DShapes.h), as
measured against Bullet (`autofit_bullet`): box = the bounds; sphere = `ritterSphere` of the points, whatever the frame (Houdini's bounding sphere, as Bullet's
AutoFit takes it: not the smallest, and off the bounds' centre on an irregular piece; `bullet_autofit_irregular`);
capsule = along the axis nearest body Y, radius through the farthest point from it, caps ending at the bounds. Fits
are cached process-wide by point content and shape type (`FitLibrary`, Box3DWorldHulls.h), so instances of one piece fit
once. A packed instance of a source with a summary is looked up first by `packedFitKey` (the summary's group hash,
pivot, scale and type: `findFit` / `storeFit`), before its points are moved into body space and hashed, as the hulls
are. `fitShapeToPoints` (body axes) is the fallback when a piece cannot be hulled.

**Explicit primitives** (autofit off, `box` / `sphere` / `capsule`): `bullet_primS` = box half extents,
`bullet_radius`, `bullet_length` = capsule straight part, `bullet_primT` = offset, `bullet_primR` = XYZ Euler degrees.
Box3D Data has them as parameters of the same names (`BodySettings::prim`, read by `readPrimOverrides` under the point
attributes): a value left at its default is not set, so pscale and scale still size the shape.
A rotated box is an 8-corner hull. The rotation order and length meaning live only in `applyPrimOverrides`.

**Pieces and packed geometry.** Pieces are grouped by primitive `name` (unnamed share one); `finishPieces` sorts,
dedupes, reads and hashes them. Packed fragments share one source detail, read with `GU_PackedFragment::detailPtr()`
(not `getPackedDetail()`, whose detail does not match `getPrimitiveRange()`); a fragment is keyed by its first
primitive. The pivot is `getPivot`; the body origin is the point's `P`. Packed rotation is read from
`getFullTransform4` and written with `setLocalTransform` through `splitPackedMatrix` / `composePackedMatrix` (HDK
quaternions; shear dropped). A packed primitive inside a source contributes its own points, carried into the source's
space by `(p - pivot) * M + P` (`appendNestedPacked`, recursive); its own point is not a collision point. Quadric
primitives (Sphere, Tube, Circle, Metaball) have one point and a transform, so `appendQuadricSamples` adds points on
their surface (`Box3DQuadrics.h`, sized like Bullet's, `bullet_primitive_types`), in double about their own point. A
Tube's rings come from its transform and `GEO_PrimTube::getTaper` (the ring at local y 0.5 has radius `taper`, the
other 1). A Sphere or Metaball that is a piece's only primitive and uniformly scaled is a real Box3D sphere (`NamedPiece::sphereValid`). A flat piece that cannot be hulled (a Circle as polygons)
becomes a box `kFlatHalfThickness` thick. Nested packs and quadrics are read the same way for Hull per Connected
pieces.

## Rest transform

Packed points follow Bullet's convention: `restxform` (4x4, the packed transform at rest; all zero =
unset), `pivot` (P at rest) and `orient` = the rotation since rest, so Transform Pieces needs no rest input. Bodies
stay absolute inside: `readPointState` reads `restRotation(restxform) * orient` (`box3dRestToAbsolute`) once restxform
is set, else the packed rotation; the write-back writes `orient` with `box3dAbsoluteToRest` from the entry's `restRot`
and the packed transform as before. A new packed body (`computeRestInit`) keeps an incoming restxform whose rotation
times `orient` is the packed rotation and whose rest position is `pivot` (`kRestAgreement`), so a world rebuilt
mid-simulation keeps its rest. Otherwise, or with none, it is made as Bullet's (`bulletRest`, `bullet_rest_mismatch`):
the body starts at the packed rotation (`repose`, set on the slot before `addBody`), the rest is the packed transform
with `orient` undone about `pivot` (P without one), stored as float before `restRot` is split from it, and `kRest`
writes it with `pivot` as P at rest; `orient` is kept. Resetting the rest when an object is created is the object's
job (the Box3D Packed Object's SOP stage, [assets.md](assets.md)). Editing only a packed transform after
rest is ignored, as in Bullet: edit `orient` / `P`. Only its mirror is kept: the sign of the 3x3's determinant,
written back as a flip of the third row whichever row was flipped, with the hull rebuilt (`mirrored_midsim`). Bullet
drops the mirror too (`bullet_mirror_flip`). `restPos` (the packed pivot through restxform) is where the body's origin
was at rest; joints map authored anchors with it ([joints.md](joints.md)).

## Double precision

Box3D's world positions are double (`BOX3DDOP_DOUBLE_PRECISION`, [build.md](build.md)), and the plugin keeps a
64-bit `P` in full; a 32-bit `P` rounds positions to float on the attribute only.
* `P` is read and written as double (`box3dPos`, `getPos3D`, `GA_RWHandleV3D` in the write-back), as are joint anchors
  and `current_P`, which is created 64-bit beside a 64-bit `P` (`writeJointResults`).
* The write-back's mirror predicts what `P` holds: `storedPosition( ..., exact )`, exact when `box3dP64`.
* Source points become floats relative to an origin, so a model far from the world origin keeps its shape:
  `box3dPieceOrigin` (with a 64-bit `P` the piece's or mesh's first point, else zero, which leaves float scenes' points
  as read). `NamedPiece::origin` (`setOrigin`) and `MeshPiece::origin` hold it; packed paths pass `pivot - origin` to
  `packedPointsToBodyLocal`, whole objects add it back before their transform. It is in each piece's hash, so a hull
  key still implies identical points.
* Static Object meshes sit where their origin lands (`meshBodyPosition`, `Box3DAffectorBody::meshOrigin`), baked or
  not; a height mesh is relative to its first vertex.
* With a 64-bit `P` the rest position (`computeRestInit`) is `P` for a rest made now, else the `pivot` attribute (`P` at
  rest, written 64-bit) where it agrees with the float `restxform`; joint anchors are not rounded (`asStored`), and an
  existing 32-bit `current_P` is widened (`ensurePointFloat`).
* Joints and static colliders far from the origin (`far_world_joints`, `far_world_static`): joints of every type, to a piece or to the
  world, are as exact as at the origin (the world end sits on a static anchor body of the `Impl::kAnchorCell` cell its frame is in:
  `Impl::anchorAt`, [joints.md](joints.md)).
* Still float: the packed pivot (the HDK stores it as float, and it is only ever subtracted), velocities, local frames
  (`local_P`), `SIM_Impacts` positions and the guide geometry.
