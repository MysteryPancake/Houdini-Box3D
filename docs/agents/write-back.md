# Solver: write-back

`writeResultsBack`: the bodies' results into the objects after the step. The sync that reads them again, its skip
fingerprint and threading: [solver-sync.md](solver-sync.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

## writeResultsBack

`SIM_SolverBox3D::writeResultsBack` is the driver (it owns the node messages); the work is in `Box3DWriteBack.cpp`:
`collectMovedBodies`, `writeWholeObjects`, then per object `writeObjectResults` (`BodyWriter`: `writePoint` for one
body's attributes and mirror, `writePacked` for its packed transform).

0. Move events (read once into `st.moves` right after the step; impacts use them too): every awake body, its transform
   and its velocities (a body falling asleep appears once more, with zero velocity). Live dynamic entries become
   items, and animated ones whose velocity differs from their mirror's (`velocityOnly`: `v` / `w` and the mirror's,
   never the pose, which their point holds). Items point at their move event rather than copying it; `awake` changes are noted. A compound's piece takes
   its compound's velocity (`glued.lin` / `glued.ang`). Items are grouped per object.
1. `box3dWritableGeometry`: a plain `SIM_Geometry` (RBD Packed Object) is replaced once by a `SIM_GeometryCopy`
   (`SIM_DATA_RETURN_EXISTING | SIM_DATA_ADOPT_EXISTING_ON_DELETE`).
2. `ensureResultAttribs` creates `v`, `w`, `orient` (a new `orient` is set to identity).
3. `resolvePointOffsets`: the stored offset if it still names the point (in range, same id / number), else by id.
4. Two parallel passes, so the Performance Monitor shows them apart: `hardenWrittenPages` first when parallel
   (offsets bucketed per page, see `hardenWrittenPages`; one full call when nearly all buckets are hit). The first
   pass writes each body's attributes and its mirror; the second (only when the geometry has primitives) computes
   the new packed 3x3 (the row scale the sync stored, the new rotation: no matrix decomposition) and sets it on the
   body's own primitive (`setLocalTransform` + `transformDirty`). The mirror holds what the geometry now holds without
   reading it back (`storedPosition`, exact for a 64-bit `P`; `sanitizeQuat` of the written rotation). It must agree
   with `readPointState` within `poseDiffers`' tolerances (1e-5; q and -q equal), or our write looks like an external
   edit; a packed transform's float round trip stays well inside them. `BOX3DDOP_VERIFY_READBACK=1` re-reads and
   logs `READBACK MISMATCH` when `poseDiffers` would see a difference. Afterwards one `getPrimitiveList().bumpDataId()` (the HDK leaves marking
   intrinsics dirty to the caller). A point no longer on a packed primitive is counted as unmatched.
5. The items are reset in `collectMovedBodies`' parallel pass (`writeItems` is only resized), so a step does not
   rewrite them all on one thread.

Static bodies are not written here (the sync queues zero `v` / `w` for them, `kStill`); of several points sharing an
`id`, only the first.

**Cost.** With the simulation cache on, the first writable access to an object's Geometry makes Houdini copy the
previous frame's geometry (about 2.4 ms for 30000 packed bodies, in `box3dWritableGeometry`); it is Houdini's, and
gone with Cache Simulation off. Doing it on a pool task during `b3World_Step` was slower than the copy.
