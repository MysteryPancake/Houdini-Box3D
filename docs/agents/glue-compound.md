# Glue as One Body

`gluecompound` (on by default; `Box3DCompound*.cpp`): a group of pieces joined by Glue bonds runs as one Box3D body.
Bonds, breaking and hits: [glue-impulse.md](glue-impulse.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

## Which groups merge

`syncCompounds` runs after `syncJoints`. A group merges only when every piece is a plain dynamic body (`eligible`) or
holds the group (`holds`: a static or animated piece, below). Otherwise the whole group stays on welds, as it does for:

* A SideFX Spring (Hz from its pieces' masses) or a re-aimed joint on a piece (not `carriable`).
* A joint with Collide Connected off, or a Filter, from a piece to a body outside the group (`filtersBodies`: a copy
  would stop the whole compound colliding with it). Test `glue_compound_joints`.
* Two animated pieces, or one and a static one, which may move apart.

## The body

* Each piece keeps its own body, disabled (`parkPieces`): Box3D parks a disabled body's joints, so the welds sleep and
  the per-point sync, mirror and joints stay as they are. The compound body carries copies of the pieces' shapes
  (`copyShapes`) and takes their velocity (`mergePieces`).
* Its mass and inertia are summed from the pieces' own (`applyMemberMass`, so a piece's inertia scale and custom or
  bounding box inertia count; test `glue_compound_inertia`), a large compound in blocks of `kMassBlock` on several
  threads. Setting it gives the body its extents too, so `applyMassFromShapes` runs only for a body given no mass (a
  held one). The body-level settings and the material are the pieces'
  combined (`mergedBodyProps` in `core/Box3DCompound.h`, kept as `Box3DCompound::bodyProps`; test
  `glue_compound_settings`).
* `buildCompound` reads the pieces and moves their hulls on all threads (`bakeShapes`), then adds the shapes.
  When much of the world merges (`kMinBulkMerge`), `mergeNewGroups` builds every body inside one `beginBulkCreate`
  before parking any piece: removing a proxy would put the waiting ones in the tree at once.
* The parked bodies are lazy (`setLazyPose`, [core.md](core.md)): their transforms are not set each step, and whatever
  reads one through the world API (`installPoseRefresher`: compound pose * the piece's offset) or enables it finds it
  where its piece is.

## Keeping up with the bonds

* `syncCompounds` does nothing while `glue.topologyVersion` ([glue-impulse.md](glue-impulse.md)), `bodyVersion` and the
  switch hold and no scan changed a piece (checked, by `resolveMembers`, only after a full scan, a body added or
  removed, or a retype: bonds breaking changes no piece). Else it unions the bonds into components (`planGroups`) and makes the
  compounds match (`keepShrinkOrDissolve`, `mergeNewGroups`), then lists each member's glue node and the nodes in no
  compound again (`indexGlueNodes`).
* A compound that is still its group stays. One that lost pieces keeps its body for the largest group left (`shrink`):
  the pieces that leave are enabled where the compound has them, their shapes are destroyed together
  (`destroyShapeRanges`, the fork's `b3DestroyShapes`), and the body takes the velocity of the rest,
  `v + w x (new centre - old centre)`, so the contacts of the pieces that stay survive. The pieces that left may form
  new compounds.
* A compound is dissolved whole when a piece is removed, rebuilt, changed (`shapes.sig`, `props`) or edited by another
  node (`Box3DGluedPiece::State::Edited`, set where the sync sees the edit), when its group gains a piece, or when less than half of it
  stays together. Its pieces are enabled where it left them.
* A contact is given to a piece by its shape: `shapeMembers` (`memberOfHit`: shape key -> member, sorted, made when
  first needed and again when the body's shape count changes or a key is missing; `shrink` clears it).

## Held compounds

Glued to a static or animated piece, the other pieces run as a static or kinematic compound, as Bullet's
glued-to-ground: it does not bend, and one piece is enough for it.

* The holder is no member and keeps its own enabled body, so its sync, joints and contacts are as ever. The compound
  body has the holder's type and is built at its pose. Static pieces hold a group together; the compound follows the
  first by key. `Box3DCompound::holding` lists every holder, so activating any of them regroups.
* `driveHeldCompounds`, after every `syncCompounds`, gives a kinematic one the target the animated piece got and moves a
  static one when its piece moved. When `startSourceVelocities` puts animated pieces back a step,
  `restartHeldCompounds` takes the kinematic ones with them. A holder with `fixedrotation` does not turn with its point,
  so the compound is aimed at the holder body's rotation.
* A retype changes neither the glue graph nor the body set, so a step with one bumps `glue.topologyVersion` and sets
  `compound.groupsRecheck`: a group left on welds by its anchors is looked at again.
* It has no mass of its own (`applyMassFromShapes` still gives it its extents, without which a turning kinematic body
  looks still to Box3D and sleeps), takes no `fixedrotation`, drag or speed limit, and releases its pieces awake and at
  rest.
* A static one gives no move events, so its pieces are written once, as asleep (`writePieces`), with an event of the
  compound's own so that `markMovedBodies` has its bonds' anchors written again. A static body is never awake: its
  contacts are read for hits and the estimate while anything is, leaving out sleeping bodies, whose impulses are stale.
* Its bonds to the holders read as bonds inside a compound. The break estimate takes it as its members' body, not an
  immovable one ([glue-impulse.md](glue-impulse.md)).
* Tests `glue_compound_static`, `glue_compound_static_break`, `glue_compound_animated`, `glue_compound_holder_edits`.

## Other joints on a piece

`carryCompoundJoints` (in `syncCompounds`, when `compound.version` or `compound.otherJointsMade` moved, and after a retype)
copies a joint that is not a bond onto the compound's body, its local frames moved by the member's `lp` / `lq`
(`Box3DJointEntry::carried`, user data the entry, so it breaks it).

* Readings, motors and setting updates go to the copy (`activeJoint`); the write-back places the joint's own frames with
  the piece's pose.
* Both ends in one compound, or neither end moving: no copy, readings zero (`carriesNothing`).
* A joint that cannot be carried, made on a piece already parked, has its group worked out again at once.

## Contacts inside a group

* No contacts inside a glue group, with the switch on or off (`applyGlueNoCollide`, `Box3DGlueFilter.cpp`, after
  `syncCompounds`): every dynamic body of a group, and each compound of it, gets the group's number
  (`Box3DWorld::setNoCollideGroups`, [core.md](core.md)), as Bullet's glue cluster is one rigid body. So pieces on welds
  do not touch each other, bonded or not. A bond broken before the step takes effect in that step, any other break from
  the next frame. Test `glue_group_no_contacts`.
* Static and kinematic pieces have no number and join nothing: Bullet holds structures glued to one ground rigid, but
  welds bend, and the structures would pass through each other (`glue_shared_ground`). A held compound has no number
  either. A dynamic piece collides with a static one of its group unless bonded to it.
* `stableGroupNumbers` keeps the number with the largest part when a group splits, so only the smaller parts are
  filtered again, whichever of them came loose.

## Step and write-back

* After the step `expandCompoundMoves` adds a move event per piece (compound pose * offset, velocity `pieceVelocity`
  kept on the entry as `glued.lin` / `glued.ang`), so the write-back is the usual one.
* A bond inside a compound (`Box3DJointEntry::inCompound`, set by `markCompoundBonds`) writes force, torque, distance
  and angle as zero once and `impact` when it changed. Its anchors are kept in the compound's space
  (`compoundBondReady`), so its live frames never read the parked bodies
  ([joint-live-frames.md](joint-live-frames.md)). A bond from a held compound to its holder is `inCompound` too, but the
  holder is in no compound, so `compoundBondReady` refuses it and `liveJointState` reads the parked piece's pose.
* A piece's force and torque go to the compound about its centre of mass (`compoundPieceForce`); a Force DOP reads its
  state from the compound (`compoundPieceState`).
* Impact data is made for pieces too: a compound's body has no entry, so `attributeCompoundEvents` (`Box3DImpacts.cpp`)
  points each event's user data at the piece whose shape the point is on (`ContactImpulse::shapeA` / `shapeB` against
  `shapeKeys` and the members' shape ranges) before the records are planned. The Impact Min Speed filter still
  asks about the compound's own body. The collision guide follows the pieces as well (tests `glue_compound_impacts`,
  `glue_compound_guide`).
* `compound_id` (`queueCompoundIds`, with the solver's Write Compound IDs on): each member's point shows the lowest
  point id in its compound, queued as a point write before `writePointAttrs` (`Box3DPointWrite::kCompound`; the
  attribute defaults to -1) and set back to -1 when the piece leaves (`glued.idShown` on the entry, `compound.idKeys`
  the pieces showing one).
