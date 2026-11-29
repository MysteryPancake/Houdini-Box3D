# Per-piece settings: plan

Not started. A piece of a packed body carrying its own surface material and collision filter, as it already carries
its own shape and density ([bodies.md](bodies.md), "Pieces and packed geometry"), then per-triangle materials on static
meshes. Listed in [todo.md](todo.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

## Where pieces stand

* A body has a shape per piece when it is a moving `concave` one, or a `convex` one with a hull per connected set
  (`mergeAll` false in `buildShapes`, `Box3DShapeBuild.cpp`). `PieceAttrs` reads `bullet_georep` and `densityscale`
  from each piece's first primitive, and `Piece::densityScale` reaches `createShape` / `createHullShape`. A merged
  `convex` body is one hull, a static `concave` one is one triangle mesh and a plain point is one shape, so none of
  them can differ per piece.
* `shapeDefFor` (`Box3DWorldShapes.cpp`) gives every shape the body's material and filter, and `setMaterialByHandle`,
  `setSurfaceByHandle` and `setFilterByHandle` set every shape again. A piece's own value would be overwritten by the
  next change of the body's, or by `applyGlueMaterials` averaging a glued group.
* A shape's density scale is its `userData` (`densityScaleTag`, `Box3DWorldInternal.h`); `copyShapesByHandle` copies
  it, so Glue as One Body compounds keep it.
* `shapeSignature` (`Box3DPointShapes.cpp`) hashes hull ids and shape specs but not the density scale, so a triggered
  rebuild after a change to `densityscale` alone is skipped.
* `SourceSummary` keeps each piece's shape and density scale in parallel vectors (`pieceShapes`,
  `pieceDensityScales`).

## Decisions

* A piece's value replaces the body's, one field at a time; missing means the body's. `densityscale` stays a
  multiplier, as a body's set `mass` is shared among its pieces by weight (`totalVolume`), which an absolute density
  could not honour. Friction, bounce and filter bits have no such total.
* A piece's attribute has the body's name (`kPropAttribNames`): on the body's point it is the body's, on a primitive
  inside the packed geometry the piece's, as a material inside packed geometry beats the packed primitive's. Only
  primitives inside are read, never points, on the grounds that RBD Configure on unpacked geometry leaves point
  `bounce` and `density` inside the pieces, which must not become per-piece values (checked first, phase 2.1).
* A piece value pins that field: later edits to the body's attribute and glue averaging no longer reach it. A
  leftover attribute from upstream in the pipeline would therefore pin pieces without anyone seeing it, hence the
  note in phase 2.6.
* Editing them alone does nothing, as for `bullet_georep` ([bodies.md](bodies.md), "Mid-simulation updates"): they
  apply at creation or a shape rebuild, which they take part in through `shapeSignature`.
* A mesh with several materials takes a body-wide change through Box3D's per-slot setter
  (`b3Shape_SetMeshMaterial`), not a shape rebuild (phase 3).

## Attributes

Primitive attributes on the packed geometry, read from each piece's first primitive as `PieceAttrs` reads the others:

| Attribute | Type | Meaning |
|---|---|---|
| `friction`, `bounce`, `rollingresistance` | float | The piece's own surface |
| `tangentvelocity` | vector | Conveyor velocity, in body axes as the body's |
| `collision_categorybits`, `collision_maskbits`, `collision_groupindex` | int | The piece's filter |

Box3D scales rolling resistance by a radius: a sphere's or capsule's, a quarter of a hull's inner radius in a convex
contact. A mesh's own rolling resistance is never used, only the moving shape's (`b3UpdateConvexContact` in
`contact.c`, the mesh contact update in `mesh_contact.c`). New values are cleaned as the body's are (`nonNegOr`,
`cleanTangent`): Box3D's input checks are asserts that Release drops.

## Phase 1: per-shape overrides in the core

1. `ShapeOverrides` in `Box3DWorld.h`: a bitmask of what is set, friction, restitution, rolling resistance, tangent
   velocity, the three filter fields and the density scale.
2. A shape's `userData` points to an interned `ShapeOverrides` in a per-world pool (`Impl::shapeTags`, freed with the
   world) instead of `densityScaleTag`; null is none. Memory is per distinct combination, not per shape.
   `shapeDensityScale` reads the pool's entry; `copyShapesByHandle` already copies the pointer.
3. `shapeDefFor` takes the overrides: the body's values fill the fields a piece leaves unset.
4. `setMaterialByHandle`, `setSurfaceByHandle` and `setFilterByHandle` leave a shape's overridden fields alone, so glue
   averaging and attribute changes still reach the rest. Check while there whether `setSurfaceByHandle`'s contact
   rebuild is needed (todo.md, "Live contact recycling flag"): each manifold update reads friction, restitution,
   rolling resistance and tangent velocity from the shapes again (`b3UpdateConvexContact`), and the shape setters
   invalidate contact recycling.
5. Tests (`tests/physics_shapes.cpp`): an overridden friction survives `setMaterialByHandle`; the density scale still
   reaches the mass; a piece whose mask leaves out a category passes through a body of it while its sibling does not; a
   compound copy keeps the overrides.

## Phase 2: reading the attributes for moving pieces

1. First, from a network dump: which of these attributes RBD Configure and RBD Bullet Solver's own packing leave on
   primitives inside packed geometry ([status-areas.md](status-areas.md), "Settings on unpacked input"). If any are
   primitives, the decision to read primitives under the body's names needs revisiting before going on.
2. `PieceAttrs` reads them into a `PieceSettings` on `NamedPiece`, with the shape and density scale folded into it;
   `Piece` carries it to `Box3DPointBody.cpp`.
3. `sourceIdentity` adds the new names to its attribute list, and `SourceSummary` replaces its parallel vectors with
   one `std::vector<PieceSettings>`, or the summary path (no geometry read) loses them.
4. Settings stay out of hull keys (hulls are geometry only) and go into `shapeSignature`, the density scale with them,
   so a rebuild takes them.
5. `buildWholeObjectShapes` reads them too, so RBD Object pieces match.
6. Node notes: settings on a merged `convex` body (one hull, so unused), and a count of pieces whose value equals their
   body's at creation (the sign of a leftover attribute rather than a chosen one).
7. Houdini checks (`checks_geometry.py`): one piece with high friction stops on a slope while the other slides; piece
   filters; a second instance of the source (the summary path) keeps the settings; a rebuild after a `densityscale`
   edit takes the new mass.

## Phase 3: per-triangle materials on static meshes

Last, as Conveyor Mesh and Conveyor Circuit already work with one static piece per material
([sample-port-table-a.md](sample-port-table-a.md)); this makes them one mesh each.

1. Box3D bakes `b3MeshDef::materialIndices` (a `uint8_t` per triangle) into the mesh and takes the table per shape
   (`b3ShapeDef::materials`). Mesh contacts average friction, restitution and tangent velocity over the triangles a
   contact touches; rolling resistance has no per-triangle value (see Attributes).
2. `box3dTriangulate` (`Box3DHoudiniUtil.h`) gives no triangle's primitive: it gains that output, so `innerTriangles`
   can cache a per-triangle piece index with the triangles. `MeshPiece` gains the per-triangle material index and the table (0
   the body's base, pieces with settings from 1).
3. `createMeshShape` adds the indices to its key and, like `xyz` and `tris`, stores them in `SharedMesh` and compares
   them on a hash match. Instances with the same indices and different material values still share one mesh.
4. More distinct materials than a `uint8_t` indexes merge, with a note.
5. A filter cannot be per triangle: a mesh whose pieces have different filters is one mesh shape per distinct filter.
6. `b3Shape_SetFriction`, `b3Shape_SetRestitution` and `b3Shape_SetSurfaceMaterial` set only `materials[0]`
   (`shape.c`), so `setMaterialByHandle` and `setSurfaceByHandle` set every slot a piece left to the body through
   `b3Shape_GetMeshMaterialCount`, `b3Shape_GetMeshSurfaceMaterial` and `b3Shape_SetMeshMaterial`.

## Phase 4: samples and docs

* Conveyor Circuit and Conveyor Mesh use per-triangle materials instead of one static piece per material; Compound and
  Falling Trees use piece materials where Box3D's samples set them.
* Docs: `shapes.md` and `attributes.md` (a row each for the user), `bodies.md`, `core-shapes.md`, the sample tables.
  Then delete this file and its todo.md line.

## Left out

* Explicit per-piece sizes (`bullet_autofit` 0 with `bullet_prim*` on a piece). No sample needs them and Bullet has
  none. Body-local space is `(p - pivot) * S` (`packedPointsToBodyLocal`), so a piece turned by `bullet_primR` under a
  non-uniform packed scale would be sheared, not a box or capsule.
* Sensors. A sensor is Box3D's `isSensor` on a shape, so a sensor piece is cheap, but nothing reports sensor events
  yet (todo.md, "Sticky collisions"). That needs its own design (for example an array attribute of the overlapping ids
  each frame).
