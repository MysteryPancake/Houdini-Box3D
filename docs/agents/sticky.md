# Sticky collisions

`minstickycollisionimpulse` and its siblings (`Box3DSticky.cpp`): a piece sticks to what it hits, as RBD Bullet Solver's
sticky collisions. Index and rules: [CLAUDE.md](../../CLAUDE.md).

* **Settings.** `refreshMotion` calls `readStickyOf` under the geometry lock it already holds: it reads
  `minstickycollisionimpulse` (0 or more asks), `maxstickycollisionobjects`, `maxstickycollisionpoints` (at least 1)
  and `stickycollisionignore` per object into `Box3DObjectSync::sticky` (`Box3DStickyEntry`, sorted by point offset),
  again only when the attributes' data ids or the point count change (`stickySignature`, as the motion limits).
  `refreshSticky` then sets `anySticky`. A whole object has no points and never asks. Box3D Configure writes them
  (`OFF_VALUES` gives the points outside an entry's group -1).
* **Finding contacts.** `collectSticky` runs after every Box3D step, only while `anySticky`: for each asking piece
  `manifoldPointsByHandle` gives its contact points, and a point whose `impulse` (Box3D's total normal impulse of that
  step) reaches the piece's minimum becomes a `Box3DStickyHit` in `st.stickyHits`. One contact point seen again in a
  later step of the frame (`stickySlots`: contact, manifold, point and asking piece) keeps its strongest reading. The
  impulse of one step counts, so Substeps make the same landing a smaller impulse per step. The other side is a piece
  (its body user data), a static collider (an affector body, named) or the ground (any other static body: the world).
  A glued compound's body has no user data to tell its pieces by, so contacts with it are skipped.
* **Making the lines.** `writeSticky`, after `jointsAfterStep`, sorts the hits by pair and impulse, drops the same
  point seen from both sides, and counts what the networks already hold (`countExistingLines`: the lines of
  `stickycollisions` not in `broken`, their anchors resolved as the joint sync does, so a rebuilt or scrubbed world
  counts the same). The count is kept in `st.stickyCounts` and made again only when `stickyStateKey` (the data ids of
  the networks' sticky lines, `broken` group and `name`, and the body version) changes; the lines written here are added
  to it. Per pair, the asking piece's rules decide: an ignore pattern (`multiMatch`, against the other's object name),
  the most other pieces (a new pair needs each side's count, where it asks, below its maximum) and the most lines per
  pair. Each line is a two-point primitive of `GU_PrimPoly` with `constraint_name` Glue, `strength` -1 (a negative
  attribute wins in `combineGlueStrength`: it never breaks) and `collision_depth` / `impulse` / `pos` / `normal`, in
  `stickycollisions` and `newstickycollisions` (which the next frame's write, or a clear, destroys).
* **Anchors.** Each point holds the piece's `name` from `Box3DObjectSync::byName` reversed (`PieceNames`; a piece that
  is not the first with its name, or has none, makes no line: `StickyStats::noName`; a whole object body uses its
  object's name), the collider's object name, or "" for the world, and `P` / `current_P` at the contact point with an
  identity `orient` / `current_orient`. `current_*` makes the joint sync take the frames as they are rather than move
  them from rest (joint-live-frames.md). The weld is then Glue's, made by the next step's sync from the line, so
  nothing is kept in the world: a scrub or reload sticks the same pieces.
* **Network.** `pickNetwork`: with Use Internal Constraint Networks (`stickyinternal`) and both pieces in one object,
  that object's internal network; else the relationship named by External Constraint Network (`stickynetwork`, empty:
  the lowest key found); else the asking piece's internal one. It needs a Glue kind (`kinds`, by data name `Glue`),
  else `StickyStats::noNetwork`. A write that adds lines zeroes the network's `fingerprint` and `valueKnown` so the
  next sync reads it; the write that only drops last frame's `newstickycollisions` records the fingerprint again.
* **Not done:** see [todo.md](todo.md). Tests: `sticky_collisions`, `configure_sticky`.
