# Joint live frames

What `writeJointResults` and `writeMadeJoints` write onto a written network after each step (`current_*`, `local_*`,
`auto_restlength`), how
an upstream edit of the anchors is told from it, and moving world anchors. Networks, nodes and the rest of the
after-step write-back: [joint-networks.md](joint-networks.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

**Houdini** (`Box3DJointSync.cpp`, `Box3DJointBreak.cpp`):
* **Live frames** (written networks): after every step `writeJointResults` sets each live joint's anchor points'
  `current_P` / `current_orient` to where its frames are now (`liveJointState`: body pose times local frame; a world
  end does not move). `P` / `orient` are never written: the Constraint Network DOP documents `P` as the
  anchor's initial world position, and Houdini's constraint guide moves each anchor with its piece itself, so a live
  `P` would be drawn twice as far (`anchor_positions` checks both). `NetworkReader::frame` reads `current_*` when
  written (a zero `current_orient`, the value of a point added later, means not written), else `P` / `orient`. The
  network data is cached with each timestep (SIM_GeometryCopy), so a world rebuilt mid-simulation makes its joints
  from the cached `current_*` against the cached body poses, which gives exactly the same local frames as continuing
  (`tests/core_joints.cpp` compares a rebuilt world with the original).
  * **Local frames** (`local_P` / `local_orient`, point attributes, the names SideFX's Constraint Network uses for an
    anchor in its transform's local space): a joint made from `P` / `orient` saves the frames Box3D keeps
    (`jointLocalFrames`: relative to the piece, position in its axes, in scene units) after the step. A joint made
    later (a world rebuilt mid-simulation) is made from them (`createJoint(..., framesAreLocal)`) when they still
    agree with the live values: `localToWorld(body, local)` must land on the point's `current_P` / `current_orient`
    (1e-5 relative, quaternion dot 1 - 1e-6), which holds when all three were written after the same step and fails
    for a renamed, moved or new anchor (a zero `local_orient` means none). This makes rebuilds exact (float world
    positions lose about a float step at the coordinates' size per rebuild; `asLocalFrame` only renormalises a
    quaternion). The live `current_*` are still read: to make new joints and to see edits.
  * Edits: the entry remembers the authored anchors it was made from (`authA` / `authB`) and what it wrote (`wroteA` /
    `wroteB`, or for a bond placed per point, `wroteAtPoint`, the network's `pointWritten`), as stored in float. A
    reprocessed network whose `P` / `orient` differ from the first, or whose `current_*` differ from the second
    (1e-5 relative; q and -q equal), was edited upstream (a SOP Solver): the joint is remade from the authored `P` /
    `orient` (an edit of the authored anchors made just before a world rebuild is not seen: the rebuild trusts
    `current_*`). The signature therefore leaves the frames out for written networks; a
    network that could not be written (`writable` false) keeps the frames in its signature, so editing them remakes
    the joint. An edit of only a world end's `P` / `orient` (an animated world anchor, written networks) is not a
    remake: `followWorldAnchor` moves the joint once onto a shapeless kinematic body of its own
    (`Box3DJointEntry::anchorBody`), and `driveWorldAnchors` gives that body the anchor as its target every frame, so
    it moves there over the frame's steps with that velocity (`moving_world_anchor`). Bullet gives its anchor no
    velocity, so a joint dragged along by one trails less here. `jointLocalFramesOf` keeps that end's saved local
    frames relative to the world.
  * A distance joint made with a negative rest length gets the anchors' distance at that moment written to the
    `auto_restlength` primitive attribute (created with default -1), so a rebuild keeps the rest length instead of
    the current, stretched distance. Not `restlength`: that attribute multiplies the node's value, and -1 times the
    distance would be negative again. It is only read while the joint's rest length is negative.
  * Our writes bump `current_P` / `current_orient` (in the network fingerprint), so the fingerprint is re-recorded after
    the write and an unchanged network still skips. Writing happens every step except for a network whose joints are all
    quiet (`markQuietJoints`: bodies at rest and already written, or broken joints with their last values written); with
    nothing broken and no Enable Aging it is left alone (no write lock, new data ids or fingerprint).
  * Whether a body moved is a flag per `b3dop::bodySlot` in `Box3DSharedState::movedBodies`, set once a frame by
    `markMovedBodies` from the move events (`st.moves`, not fallen asleep) and, for each compound whose body moved, on
    its parked pieces (a compound at rest is passed over whole). So the per-joint check asks Box3D nothing and a bond
    inside a compound needs no `compoundOf` lookup. A body woken after the steps (a joint breaking) has no flag; it
    has not moved, so its joints' values hold.
  * A bond inside a compound joins two parked bodies, which are not kept where their pieces are. Its anchors do not
    move in the compound body's space while the compound and the joint last (members keep `lp` / `lq`, `shrink` keeps
    the body's origin), so `compoundBondReady` reads them there once (`jointWorldFramesAt` at the members' placement,
    less the SideFX offset) into `Box3DJointEntry::keptA` / `keptB`. They are placed with the compound's
    `livePose` once per anchor point, by the bond that writes the point (a fracture's point anchors about 15 bonds),
    and the bonds keep no copy: what the point holds is `Box3DJointNetwork::pointWritten`, by point offset (a point
    that no longer holds it, renumbered upstream, is compared with the bond's own anchor, `compoundAnchorNow`). The
    bond's compound comes from `compoundOfPiece` (`Box3DSharedState::glueSlots`, brought up to date by
    `markMovedBodies`; see [glue-compound.md](glue-compound.md)), never a pointer kept on the bond: the kept anchors
    hold while the compound's `Box3DCompound::serial` and the joint handle match what they were read for (`keptSerial`,
    `keptJoint`), so a
    dissolved compound, one made in its place or a remade joint is never trusted, whatever `markCompoundBonds` did. A
    re-aimed joint reads them every frame.
  * Every other live joint is placed the same way, from its bodies' poses: `liveJointState` keeps each end's local
    frame in `keptA` / `keptB` (`keptSerial` 0; a still world end's frame in world space, Box3D's anchor body never
    moving), read from Box3D once per joint handle, or every frame for a re-aimed joint, whose frame A moves. Each
    frame it places them (`b3dop::placedFrame`) with the pose from the body's move event, which `markMovedBodies`
    indexes by slot (`Box3DSharedState::movePose`; a body with none, at rest or static, is asked once per joint end),
    and asks Box3D only for the readings (`Box3DWorld::jointForces`). A remade joint (next constraint, a moving world
    anchor's body) has a new handle, so its frames are read again.
  * Both passes are bound by memory, not by Box3D. `Box3DSharedState::joints` is a `Box3DJointTable`: entries in
    blocks, never moved (pointers to them are joint user data and fill the Glue and network lists), a network's made
    one after another in primitive order. `Box3DJointEntry` is aligned to a cache line and holds everything the quiet
    check reads in its first line (`glueImpact` and `anchorBody` too, not in `Box3DJointExtra`), then what
    `writeJointResults` reads and writes, so both passes walk memory in order.
  * Cost: `markQuietJoints` also sums up what the others will write (`JointsToWrite`: how many, which types' readings,
    an `impact`, a joint with local frames or a rest length to save). Every attribute is then made serially and the
    joints written in one parallel pass (`writeJointResults`, above `kMinParallelJoints`): each places its frames
    (above), reads its readings and writes its own entry, points and primitive. The rare
    once-per-joint writes (`writeMadeJoints`: `local_*`, `auto_restlength`) are a serial pass that runs only when some
    joint has one. Primitives are found through the topology (`PrimExists`): asking for a `GA_Primitive` makes every
    primitive object of a network copied for writing. Each network's entries are kept in primitive order
    (`refreshNetworkEntries`), so each thread writes neighbouring primitives: a third of the pass on a 100,000-joint
    fracture. The lists are made again only after the sync erased joints or read a network whole; the joints of
    appended lines alone (sticky collisions) are merged in (`addNetworkEntries`).
  * Measured (Performance Monitor sub-stages, `perf-monitor.md`; CPU cycles per part counted once, 2026-12-06): on
    `bench.py fracture:sep=0.0415,compound=0` (101,913 bonds) Placing Joints is 5.7 ms of the stage's 6.6 to 7.5,
    about 2,700 cycles a joint on 16 threads: placing the frames 1,050 (the entry's lines and the poses, not the
    maths), `jointForces` 640, the primitive writes 770, finding the points 150, claiming them 100. `sticky:points=4`
    and `wall:w=210,h=105,compound=0` cost the same per joint; Writing Anchors is about 1.1 ms on sticky (173,000
    points) and 0.5 on the wall. `writeMadeJoints` walks only the joints `markQuietJoints` listed
    (`JointsToWrite::made`), and only a bond placed per point writes `pointWritten`, so sticky's new lines each frame
    and its unshared points cost little there.
  * A Constraint Network with Overwrite with SOP re-imports the SOP every step, dropping `current_*`: the joints
    carry on (their signature leaves the frames out), but a world rebuilt from a cached frame other than the first
    makes them from the authored anchors there.
