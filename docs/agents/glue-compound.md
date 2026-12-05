# Glue as One Body

`gluecompound`: a glued group runs as one Box3D body. The Glue model itself: [joints-sidefx.md](joints-sidefx.md).
Index and rules: [CLAUDE.md](../../CLAUDE.md).

* **Glue as One Body** (`gluecompound`, on by default; `Box3DCompoundSync.cpp`, with `Box3DCompoundSplit.cpp`
  and `Box3DCompoundPieces.cpp`): after `syncJoints`, a group of bonded
  pieces runs as one Box3D body that carries copies of the pieces' shapes (`copyShapesByHandle`, mass from the shapes,
  velocity from `mergePieces`). Each piece keeps its own body, disabled: Box3D parks a disabled body's joints, so the
  welds sleep and the per-point sync, mirror and joints stay as they are. A group merges only when every piece is a
  plain dynamic body with the default inertia and the same body-level settings (`sameBodyLevel`) and no other joint
  touches it. `buildCompound` reads the pieces and moves their hulls on all threads (`bakeShapesByHandle`), then adds
  the shapes; `parkPieces` disables the pieces. When much of the world merges (`kMinBulkMerge`), `mergeNewGroups`
  builds every body inside one `beginBulkCreate` before parking any piece: removing a proxy would put the waiting ones
  in the tree at once. After the step `expandCompoundMoves` adds a move event per piece (compound pose * offset, velocity
  `pieceVelocity` kept on the entry as `glueLin` / `glueAng`), so the write-back is the usual one. The parked bodies
  are lazy (`setLazyPose`, see core.md): their transforms are not set each step, and whatever reads one through the
  world API (`installPoseRefresher`: compound pose * the piece's offset) or enables it finds it where its piece is. A
  bond inside a compound writes its live frames from the compound's pose and never reads the parked bodies: its
  anchors are kept in the compound's space (`compoundBondReady`, see [joint-live-frames.md](joint-live-frames.md)).
  `collectGlueHits` walks the compounds (`addCompoundGlueHits`): a sleeping one is passed over whole, an awake one
  reads only its contacts (`contactImpulsesByShapeKey`, never its list of shapes) and finds each touched shape's
  member in `shapeMembers` (shape key -> member, sorted, made when first needed and again when the body's shape count
  changes or a key is missing; `shrink` clears it). The glue nodes outside compounds (`looseGlueNodes`) follow. A
  body's glue node, compound and member are read from `Box3DSharedState::glueSlots` (per `b3dop::bodySlot`;
  `glueNodeIndex`, `compoundOfPiece`), kept between frames and made again by `refreshGlueSlots` only when
  `compoundsVersion` (bumped wherever `compoundOf` changes) or `glueNodesVersion` (the glue graph rebuilt) moved; a
  slot two handles claim falls back to the hash maps. With `gluecompoundload` above 0 every piece is visited, and its
  hits are at least `gluecompoundload * pieceLoad`
  (`core/Box3DCompound.h`): mass times the change of the piece's velocity over the step, from the compound's motion
  before it (`stepPre`, taken by `recordCompoundMotion`) and after, so a body stopped at one point loads the pieces
  away from it too (rotation), and a steady load such as weight loads nothing. The break test is the same. Bonds break
  once a frame (`advanceGlue`, `jointsAfterStep`); `syncCompounds` then works out the groups again. The compound keeps
  its body for the largest group of pieces left when pieces are taken out (`shrink`: the pieces that leave are enabled
  where the compound has them, their shapes are destroyed with `destroyShapeRangesByHandle`, and the body takes the
  velocity of the rest, `v + w x (new centre - old centre)`, so the contacts of the pieces that stay survive); the
  pieces that left may form new compounds. A group is dissolved whole when a piece is removed, rebuilt, changed
  (`shapeSig`, `props`) or edited by another node (`glueEdited`, set where the sync sees the edit), or when less than
  half of it stays together; its pieces are enabled where the compound left them and the groups are worked out again.
  * No contacts inside a glue group, with the switch on or off (`applyGlueNoCollide`, `Box3DGlueFilter.cpp`, after
    `syncCompounds`): every dynamic body of a group, and each compound of it, gets the group's number
    (`Box3DWorld::setNoCollideGroups`, [core.md](core.md)), as Bullet's glue cluster is one rigid body. So pieces on
    welds do not touch each other, bonded or not. Static and kinematic pieces have no
    number and join nothing: Bullet holds structures glued to one ground rigid, but welds bend, and the structures
    would pass through each other (`glue_shared_ground`). A dynamic piece collides with a static one of its group
    unless bonded to it. `stableGroupNumbers` keeps the number with the largest part when a group splits, so the smaller
    parts are filtered again, whichever of them came loose. It runs when the bonds or a body's type changed, or a
    compound's body has no number. While bonds are only added (`glueCutVersion` and the body set unchanged), it joins
    the numbers of each new bond's two dynamic pieces in place (`joinNoCollideGroups`: the larger group keeps its own,
    from `glueNoCollideOf` / `glueNoCollideMembers`) and gives only the bodies that changed theirs
    (`updateNoCollideGroups`). A bond that breaks takes effect from the next frame. Test `glue_group_no_contacts`.
  * Contacts inside a glue group are no hits either (`glueSameGroup`, `addCompoundGlueHits`, `collectGlueHits`; this group
    does join through static pieces). Bonds that break (`jointsAfterStep`) are taken out of
    the glue lists in place (`removeGlueBonds`: `glueRemoved` -> swapped out of `glueBonds`, the nodes' `partners` /
    `bonds` and `glueSignature`), so a frame with a few breaks costs a few bonds, not the scene. Bonds of joints made
    from appended lines alone (`jointsAppended`) are put in the same way (`addGlueBonds`: new nodes at the end, their
    nodes into `glueTouched`, the bodies of a joint that is not a bond into `tiedBodies`), and `glueGrown` makes
    `settledWithoutRegrouping` skip its shortcuts for breaks, since a new bond can join components. Nodes left without
    bonds stay until a quarter of them have, then the lists are rebuilt (`glueFull`, also set when a joint that is not
    a bond breaks). `syncCompounds` then works out again only the components the broken bonds were in (`reachFrom`
    over the nodes' bonds, from `glueTouched`), using `tiedBodies` and the body's user data (`compoundPiece`) in place
    of the whole-scene tables; a rebuilt graph, a changed body set or a dissolved compound regroups everything.
    The components are kept between frames (`Box3DGlueSets`, `Box3DCompoundSets.cpp`), each marked blocked when it can
    never be one compound (a static, tied or ineligible piece, pieces unlike). A frame that only adds bonds
    (`onlyBondsAdded`) joins their sets (`joinAddedBonds`) instead of walking the graph: a join into a blocked set ends
    there (a compound in it is dissolved), and only a changed set that can be a compound is walked. So sticky lines
    landing on a pile glued to the ground cost the new bonds, not the pile. Every way the components change keeps the
    sets current; a scanned object clears them until the next full regrouping. Bonds broken
    inside a compound take `splitOffSmallPieces` first: searches from the broken bonds' nodes run in turn
    (`planSmallSplit`) until one is left growing, so the cost follows the pieces that came loose, not the compound's
    size. They leave through `shrink` and groups of two or more merge. It gives the nodes back to the way above when a
    search leaves the compound, the part that stays is not the biggest or is under two pieces, or the body cannot be
    read. A piece's force and torque go to the compound about its centre of mass (`compoundPieceForce`); a Force DOP
    reads its state from the compound (`compoundPieceState`). A bond inside a compound (`Box3DJointEntry::inCompound`,
    set by `markCompoundBonds`) writes force, torque, distance and angle as zero once and `impact` when it changed.
    Live frames and readings are written in one parallel pass ([joint-live-frames.md](joint-live-frames.md), "Cost"),
    and `advanceGlue` builds the bond list and writes impacts back in parallel. Impacts data is made for pieces too: a
    compound's body has no entry, so
    `attributeCompoundEvents` (`Box3DImpacts.cpp`) points each event's user data at the piece whose shape the point is
    on (`ContactImpulse::shapeA` / `shapeB` against `shapeKeysByHandle` and the members' shape ranges) before the
    records are planned; the Impact Min Speed filter still asks about the compound's own body. The collision guide
    follows the pieces as well (tests `glue_compound_impacts`, `glue_compound_guide`).
* `compound_id` (`queueCompoundIds`, with the solver's Write Compound IDs on): each member's point shows the lowest
  point id in its compound, queued as a point write before `writePointAttrs` (`Box3DPointWrite::kCompound`; the
  attribute defaults to -1) and set back to -1 when the piece leaves (`compoundShown` on the entry, `compoundIdKeys`
  the pieces showing one).
