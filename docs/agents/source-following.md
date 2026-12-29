# Bodies following their source SOP

Animated, launched and `deforming` pieces, posed and shaped by the SOP they came from (`Box3DSourceSync.cpp`). The other
per-attribute features: [body-features.md](body-features.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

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
  the first; its point is not marked `box3d_wasanimated` (`Box3DFollows::Source`), so `animated` given later
  still sends it to its source. One first read after the object's first step is also written if its rest is not where
  the source has it (`restIsStale`): `deforming` was set after the source had moved. A `name` that two points of the
  object or of the source have, or a source packed as another primitive type, is not taken: it is retried and
  reported every step, even once the source stands still, and its point marked `box3d_sourcerefused` (the Solver SOP's outputs,
  [solver-sop-outputs.md](solver-sop-outputs.md)). Geometry read whole every step (a Solver SOP Deforming collider: `reimported`
  in the SourceObject data, [packed-object.md](packed-object.md)) is left to the import. A live joint on such a piece goes with it, on purpose: RBD Bullet Solver keeps the anchor at its
  authored place, as does a joint made here afterwards. With `deforming` on the Proxy input only, the Geometry output
  stays at its start place in both solvers. Tests `solver_sop_deforming_geometry`, `solver_sop_deforming_handover`, `solver_sop_deforming_shared_name`,
  `solver_sop_deforming_late_bullet`, `solver_sop_deforming_refused`, `solver_sop_deforming_fragments`,
  `solver_sop_deforming_rebuild`, `packed_object_deforming_keyed_off`.
