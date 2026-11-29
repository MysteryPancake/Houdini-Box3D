# Per-piece settings

How a piece of a packed body carries its own shape, density, surface and collision filter, and how a static mesh
carries them per triangle. The core side: [core.md](core.md), "Shape overrides". Index and rules:
[CLAUDE.md](../../CLAUDE.md).

## Reading them

* Primitive attributes inside the packed geometry (`kPieceSourceAttribs`, `Box3DAttribNames.h`): `bullet_georep`,
  `densityscale`, and the body's own `friction`, `bounce`, `rollingresistance`, `tangentvelocity` and `collision_*`
  names. `PieceAttrs` (`Box3DShapeBuild.cpp`) reads them from each piece's first primitive into
  `NamedPiece::settings` (a `PieceSettings`: the shape and a `b3dop::ShapeOverrides`); `Piece::own` carries the
  overrides to `addShapes`. Only primitives inside are read, never points.
* Checked in hython (Houdini 22.0): RBD Configure always packs and writes its `friction`, `bounce` and `density` on the
  packed points, leaving only `P` and `name` inside; values set by hand on unpacked geometry stay inside after Pack,
  Assemble or RBD Bullet Solver's packing (which moves only `v w`), points on points and primitives on primitives, as
  with the Solver SOP (`PACK_TRANSFER_ATTRIBS`). So nothing RBD Configure writes becomes a piece value.
* A piece's value replaces the body's, one field at a time. `densityscale` stays a multiplier: a body's set `mass` is
  shared among its pieces by weight (`totalVolume`), which an absolute density could not honour.
* `SourceSummary::pieceSettings` keeps them for the summary path, `sourceIdentity` and `wholeObjectShapeSig` add the
  attributes' data ids, and `shapeSignature` hashes them (not hull keys, which are geometry only), so a triggered
  rebuild takes an edit. Editing them alone does nothing, as for `bullet_georep`.

## Pinning and notes

* A piece value pins its field: later edits to the body's attribute and glue averaging pass it by (the core's
  setters leave a set field alone). A primitive attribute is on every primitive once it exists, so a piece meant to
  follow its body still pins the body's value.
* Node notes: a field every piece setting it holds at its body's value (`pieceRepeatsBody`, `kPieceRepeatsBodyNote`),
  the sign of an attribute left over from upstream; settings on a merged `convex` hull, which uses none
  (`kMergedPieceSettingsNote`); past `kMaxMeshMaterialSlots` distinct mesh materials (`kMeshSlotsCappedNote`).

## Static meshes

* A static `concave` body is one triangle mesh ([bodies.md](bodies.md), step 2 of `buildShapes`). `box3dTriangulate`
  gives each triangle's primitive and `assignMeshSettings` its piece, by primitive `name` inside a fragment too (a mesh
  packed by another attribute keeps its pieces' names). Friction, bounce and tangent velocity become a material slot
  per triangle (`MeshPiece::slot` / `slots`, the core's `MeshMaterials`), equal settings sharing one; rolling
  resistance gets none, as Box3D uses only the moving shape's in a mesh contact. Box3D averages a contact's friction,
  restitution and tangent velocity over the triangles it touches.
* A filter cannot be per triangle: `addMeshPieces` makes one mesh shape per distinct filter (`MeshPiece::group` /
  `filters`), each with its filter as the piece's own.

## Not done

* Explicit per-piece sizes (`bullet_autofit` 0 with `bullet_prim*` on a piece): Bullet has none and no sample needs
  them. Body-local space is `(p - pivot) * S` (`packedPointsToBodyLocal`), so a piece turned by `bullet_primR` under a
  non-uniform packed scale would be sheared.
* Sensor pieces: Box3D's `isSensor` would be cheap per shape, but nothing reports sensor events yet
  ([todo.md](todo.md), "Sticky collisions").
