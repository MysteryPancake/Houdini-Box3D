# Touch data

Box3D Data's Add Touch Data (`Box3DTouches.cpp`): what each piece touches, written on its point. Other per-attribute
features: [body-features.md](body-features.md).

`touchcount`, `touchids`, `touchbegan` and `touchended` go on the points of objects that ask (`kTouchIdsName` and its
siblings; array attributes, `GA_RWHandleIA`). Every shape is made
with `enableContactEvents`, so Box3D pushes a begin or end event whenever a contact starts or stops touching (a push per
change, read only while some object asks). `collectTouches` appends them after every Box3D step (Box3D clears them each
step; the end events include contacts destroyed between steps, one side of which may be a deleted shape: handle 0).
A begin event with such a side is dropped: `collideMarked` made the contact and a Glue break destroyed it before the
step. The events only say which bodies changed: `recordTouches` reads each such body's touching contacts
(`Box3DWorld::touchingByHandle`, Box3D's own touching flag, speculative points included), so the written set is what
Box3D has now whatever happened (a rebuilt world, a deleted body, the option switched on mid-run). A glued piece is
read through its compound's body and told apart by the shape (`PieceResolver`); a body with no user data that is not a
compound (ground, collider) is id -1. Per piece, with `prev` its set at the end of the last frame (`Box3DTouchState`; the
first time, read from its `touchids`, so a reloaded scene carries on): `touchbegan` = now - prev, `touchended` =
prev - now, and both also hold a pair with a begin and an end event in the frame (Substeps, or a contact Box3D
rebuilt because the body's shapes, filter or type changed: a `deforming` piece reports its pairs in both every frame). A piece with nothing new is
not written, and one with a began / ended list is looked at again the next frame to clear it. Objects that stop asking
lose the attributes. Whole objects have no points and are left out; `id`s are `Box3DBodyMirror::pointId`, so two
objects' pieces with the same `id` look alike. Tests: `touch_events` (core), `touch_data` (Houdini).
