# Sticky collisions

`minstickycollisionimpulse` and its siblings (`Box3DSticky.cpp`): a piece sticks to what it hits, as RBD Bullet Solver's
sticky collisions. Index and rules: [CLAUDE.md](../../CLAUDE.md).

* **Settings.** `refreshMotion` calls `readStickyOf` under the geometry lock it already holds: it reads
  `minstickycollisionimpulse` (0 or more asks), `maxstickycollisionobjects`, `maxstickycollisionpoints` (at least 1)
  and `stickycollisionignore` per object into `Box3DObjectSync::sticky` (`Box3DStickyEntry`, sorted by point offset),
  again only when the attributes' data ids or the point count change (`pointAttribSignature`, as the motion limits).
  `refreshSticky` then sets `sticky.any`. A whole object has no points and never asks. Box3D Configure writes them
  (`OFF_VALUES` gives the points outside an entry's group -1).
* **Finding contacts.** `collectSticky` runs after every Box3D step, only while `sticky.any`: for each awake asking piece
  `manifoldPoints` gives its contact points, and a point whose `impulse` (Box3D's total normal impulse of that
  step) reaches the piece's minimum becomes a `Box3DStickyHit` in `st.sticky.hits`, decided in that step (below). A
  contact point is decided once a frame (`sticky.slots`: contact, manifold, point and asking piece), in the first step
  that reaches the minimum (the last step's slots are not kept: no later step reads them). The impulse of one step
  counts, so Substeps make the same landing a smaller impulse per step, and a sleeping piece, not solved in the step,
  has none. `findStickyHits` reads the pieces in blocks of
  `kStickyBlock` on many threads, each block its own hit list, joined in block order, so the hits come in the same
  order on any number of threads. The Box3D fork's contact impulse events would visit each contact once, but carry no
  contact id, manifold, point index or separation for the slot and `collision_depth`. The other side is a piece
  (its body user data), a static collider (an affector body, named) or the ground (any other static body: the world).
  A glued compound's body has no user data, so the piece is found by the point's shape (`memberOfHit`), for the other
  side and for asking pieces in a compound, whose points are those of its body (read on the solve thread, after the
  loose pieces). A static compound is never awake: a held one is read while anything is, leaving out the points with
  sleeping bodies. The weld joins the contact's bodies (`Box3DStickyHit::body` / `other`), so the compound's, not a
  parked piece's.
* **Deciding.** `decideHits`, in `collectSticky` after each step, sorts the step's hits by pair and impulse (a parallel
  sort, ties by the hit's place, so the order is the same on any number of threads), drops the same point seen from
  both sides, and counts what the networks already hold (`countExistingLines`: the lines of
  `stickycollisions` not in `broken`, their anchors resolved as the joint sync does, so a rebuilt or scrubbed world
  counts the same). The count is kept in `st.sticky.counts`, the frame's lines added to it as they are decided, and
  made again only after an edit: `beginSticky` compares `stickyStateKey` (the data ids of the networks' sticky lines,
  `broken` group and `name`, and the body version) with the one `writeSticky` took after the solver's own writes at
  the end of the last frame, every frame: the solver writes the networks on frames without hits too, and those writes
  add no line. A frame in which a joint broke, or with no point asking (`sticky.any`, which `refreshSticky` sets just
  before), drops the count. Per pair, the asking piece's rules decide: an ignore pattern (`multiMatch`, against the
  other's object name), the most other pieces (a new pair needs each side's count, where it asks, below its maximum)
  and the most lines per pair. A pair whose network writeSticky cannot write to (`writableNetworkGeometry`) is
  `Warning::StickyNoNetwork`, so every line taken is written and counted. Each line taken is a `Box3DStickyLine` in
  `st.sticky.lines`. Everything a pair needs that the counts do not change (its distinct points, rules, ignore, lines
  so far, network and names) is read on many threads (`StickyPair`, above `kMinParallelStickyPairs` pairs); the
  counts, `writableNetworkGeometry` (asked once per network in the step), the welds and the lines are then taken in
  pair order on the solve thread, so the lines are the same on any number of threads. The object names are made on the
  frame's first hit and kept for its later steps (`sticky.objectNames`); a piece's name is `Box3DObjectSync::byName`
  reversed (`preparePieceNames` into `pieceNames`, `Box3DPieceNames.cpp`, made again only when `nameSig` changes).
* **Welding in the step.** A line decided before the frame's last step is welded at once (`Box3DStickyLine::weld`: a
  rigid Box3D weld of `defaultJointSettings`, no user data, frames at the contact point), so the pieces hold through
  the frame's later steps. One from the last step needs none: no step runs before the next sync. Body A is the line's
  first anchor, so the weld's frames are its anchors'. A weld does not collide connected, so Box3D drops the pair's
  other contacts: the pair sticks at the points that touch in the step it is welded in, and a later corner of a tilted
  landing makes no line (`maxstickycollisionpoints` counts points touching together). After the frame the welds move
  to `st.sticky.welds`, and `dropStickyWelds` destroys them, without waking their bodies, right after the next
  `syncJoints`, whose joints from the lines hold the pieces from then on. Each frame `beginSticky` clears the frame's
  hits, slots, lines and the names below.
* **Writing the lines.** `writeSticky`, after `jointsAfterStep`, writes the frame's lines. Each is a two-point primitive
  of `GU_PrimPoly` with `constraint_name` Glue, `strength` -1 (a negative attribute wins in `combineGlueStrength`: it
  never breaks) and `collision_depth` / `impulse` / `pos` / `normal`, in `stickycollisions` and `newstickycollisions`
  (which the next frame's write, or a clear, destroys). The normal points from the first point's side into the second's,
  whichever piece read the contact (`decideHits`; `sticky_unequal_minimums`).
* **Reading only the new lines.** When the network is as its fingerprint says and `writeLines` adds no attribute (the
  other lines would read it), `writeSticky` lists the new primitives in `Box3DJointNetwork::appended` and records the
  fingerprint after its write. The next `processNetwork` with no reason for a full read reads only those
  (`NetworkPass::runAppended`), their joints stamped with the network's `liveStamp`, and Break Thresholds test every
  line as after any change. Their Glue bonds have the glue graph made again, as any change to the
  bonds does ([glue-impulse.md](glue-impulse.md)). Otherwise the whole network is read, the appended lines with it.
* **Anchors.** Each point holds the piece's `name` from `Box3DObjectSync::byName` reversed (`pieceName`; a piece that
  is not the first with its name, or has none, makes no line: `Warning::StickyNoName`; a whole object body uses its
  object's name), the collider's object name, or "" for the world. A name is looked up across every object, so pieces
  in different objects that share one (a ground and another piece both named `piece0`) are one anchor: a line to one
  resolves to the other, and its pair is not the one counted, so `maxstickycollisionpoints` stops limiting it.
  `P` is each anchor at rest (`restAnchor`: the contact point taken back to where that spot of the piece started, as
  every line's `P` is, so the Constraints output draws it on the piece; the contact point itself on a collider or the
  ground), with an identity `orient`. `current_P` / `current_orient` are the weld's two frames
  after the steps (`jointWorldFrames`), or the contact point with an identity rotation for a line with no weld.
  `current_*` makes the joint sync take the frames as they are rather than move them from rest
  (joint-live-frames.md), so the Glue joint made from the line holds the pieces exactly as the weld did, and nothing
  is kept in the world: a scrub or reload sticks the same pieces.
* **Network.** `pickNetwork`: with Use Internal Constraint Networks (`stickyinternal`) and both pieces in one object,
  that object's internal network; else the relationship named by External Constraint Network (`stickynetwork`, empty:
  the lowest key found); else the asking piece's internal one. It needs a Glue kind (`kinds`, by data name `Glue`),
  else `Warning::StickyNoNetwork`. A write whose lines must be read with the rest (see "Reading only the new lines")
  zeroes the network's `fingerprint` and `valueKnown`; the other writes record the fingerprint again, unless a full
  read is still to come.
* **Not done:** see [todo.md](todo.md). Tests: `sticky_collisions`, `configure_sticky`.
