# Static Object colliders

Objects the solver is not given that affect solved ones (Static Object, Ground Plane, particles). Forces:
[forces-affectors.md](forces-affectors.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

`Box3DAffectors.cpp` (`syncAffectorBodies`, after the objects, mutex held). Objects the solver is not given but that
affect a solved object through a collision relationship become static bodies: a height field if the geometry has one,
else a triangle mesh of its polygons. Each relationship the solved objects are
in is read once (its affector group, `gatherAffectors`): asking every object for its `getConstAffectors` walked the
relationship's whole group each time, which cost 60 ms a step for 2000 RBD Objects.

* Gather: affectors of every solved object through its Collide relationships (`kCollideRelationship`; RBD Bullet Solver
  takes the same: Source, Target, Group, Empty, Pump, Sink and Initial Overlap relationships, and a Collide one pointing
  the other way, give no collision in either, `affector_relationships`), deduplicated, solved objects skipped. State:
  `Box3DSharedState::affectors` (object id -> `Box3DAffectorBody`); a world rebuild starts empty, unseen ones are
  destroyed.
* Transform: `SIMgetGeometryTransform`. Static Object's Use Object Transform (off by default) gives the whole world
  matrix, scale and shear included; OBJ Path drives the Position data (translation and rotation only, so an
  object-level scale is lost). With neither, the collider stays in SOP space. Geometry edits only arrive with Use
  Deforming Geometry.
* Material (`affectorBodySettings`): a Box3D Data on the affector, else its `PhysicalParms` Friction / Bounce, else
  `nodeBodyDefaults()`. Bodies start static.
* Moving: a mesh affector whose pose changes (`Box3DAffectorBody::movable`: a rigid transform, not a height field or
  ground) is retyped kinematic on its first move and driven by `setTargetTransformByHandle(pose, stepDt)` each change,
  so it pushes what it touches, as Bullet does; the velocity is cleared on the first step without one (`driven`).
  Height fields and grounds are teleported (`setTransformByHandle`). An inactive RBD Object (Create Active Object off)
  is one of these. Tests `bullet_inactive_push` (a box carried at 2
  and 10 m/s as Bullet does), `rbd_object_active`.
  A new mesh is built at its pose before the step (`usePreviousPose`), as `current_P` is, and driven from there (test
  `moving_collider_rebuild`).
* Points moved rigidly (`followRigidMove`; a Transform SOP under Use Deforming Geometry): a mesh built again for a new
  P keeps its points (`captureBuiltPoints`); a later change of P alone (same `meshTopology`) that every point fits
  (`rigidFromThreePoints`) goes before the object's transform (`meshMove`) and the body is driven as above. Test
  `animated_static`.
* Points changed otherwise (a Deforming collider): the mesh is built again each step, a refit of the last one
  ([core-shapes.md](core-shapes.md), "Meshes"). `triangulate` keeps the triangles and each vertex's point
  (`Box3DAffectorBody::triangulation`) while `meshTopology` holds, so a step reads only the new P
  (`box3dGatherPoints`). Test `deforming_static`.
* A failed build keeps handle 0 until the signature changes (one warning per step).
* Core: `createMeshShape` (static or kinematic bodies) / `createHeightFieldShape` (static only). Box3D keeps pointers
  to the mesh and height-field data, so `Impl::bodyGeometry` owns them until the body, its shapes or the world go.

**Meshes.** Polygons fan-triangulated; Houdini front faces are clockwise and Box3D's one-sided meshes want
counter-clockwise, so triangles are flipped. A rotation + positive per-axis scale
(`decomposeScaledRigid`, Box3DAffectorMath.h) goes to the body pose and the mesh scale (`setMeshScaleByHandle`), so an
animated transform never rebuilds the mesh; shear or a mirror is baked into the vertices. Either way the body sits
where the mesh's origin lands ([bodies.md](bodies.md), "Double precision"). Signature: P and
primitive-list data ids, counts, friction / bounce (test `collider_friction_edit`), and the matrix when baked.

**Height fields** (`findHeightVolume`, `prepareHeightField`, `buildHeightFieldBody`). The float `GEO_PrimVolume`
named `height` that is one voxel thick (with no `name` attribute, the first such volume); other primitives are ignored.
* Samples at the voxel centres (`indexToPos`); heights along the thin axis of `getTransform()`, normalised, in world
  units (the volume's own scale on that axis does not scale them; an object transform does).
* Box3D's field has columns along x, heights up y, rows along z, its corner at the body origin: the volume's
  (e1, up, e2), or (e2, up, e1) with the heights transposed when that is mirrored (a HeightField SOP's is). Frame times
  object transform through `decomposeScaledRigid`: pose to the body, scale into the field's scale (in the signature,
  since a field cannot rescale in place). Shear falls back to the field's triangles (`buildHeightMesh`) as a mesh.
* Heights are re-read and hashed only when `geometryIdentity(gdp, true)` changes (`heightSource` / `heightHash`).
* Box3D quantises heights to 16 bits over the field's own range (1.5 cm steps over 1000 m). `holes` exists in the core
  but is unused here.

**Point affectors** (`syncPointSpheres`, Box3DPointAffectors.cpp). An affector with points and no primitives (POP
particles) is a sphere per point, keyed by `id` (else the point number) in `Box3DAffectorBody::spheres`: at the point's
position through the object's transform, radius `pscale` (`kMinPointRadius` when it has none or less; `scale` is
ignored), as RBD Bullet Solver sizes them. A still particle is a static body: a kinematic one links every body it
touches into one island, so a pile on a floor of them stays awake long after it settles (in `bench.py
particles:n=3468,frames=160` 948 boxes still move at frame 160 with kinematic spheres, 396 with static ones). A moved particle is retyped kinematic and gets
`setTargetTransformByHandle` over the step, so it pushes what it touches; a stopped one has its velocity cleared, and
the next step it has not moved it is static again. A new `pscale` rebuilds the sphere, and a dead particle (`dead`, or
gone from the geometry) loses its body. Material as for any affector. One way: the particles are infinite mass, so a box
they hit is carried at their speed (Bullet's ends slower: 7.5 m against 5.1 m in `point_affectors`), and nothing is
written back to them (Bullet writes `Feedback` impacts onto them). Test `point_affectors`.

**Ground planes** (`isGroundPlane`). An affector whose `Volume` data is a `SIM_SDF` in Implicit Plane mode
(`kImplicitPlaneMode`, the SDF Representation menu's index, which a Ground Plane DOP sets) becomes a static ground box
(`groundSpec(settings.ground)`, the solver's Box Size) whose top is the object's own `y = 0`, facing +y,
instead of a mesh of its guide grid. Pose and scale come from `SIMgetGeometryTransform` as for any affector, but only
the pose is used; a sheared transform fails the ground. Several Ground Plane DOPs give several grounds, each its own
body. Material as above (Box3D Data, else the Ground Plane's Physical tab). The signature is the material and the
size, so moving or turning the ground only moves its body. The object needs no geometry. A Static Object DOP with its Mode set to Implicit Plane takes this path too, placed by
its object transform. Tests `ground_plane`, `static_implicit_plane`.

Not done: SDF / volume collision, mask holes, per-pair collider selection.
