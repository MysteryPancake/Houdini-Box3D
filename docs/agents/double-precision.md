# Double precision

What stays exact far from the world origin. How bodies are read: [bodies.md](bodies.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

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
