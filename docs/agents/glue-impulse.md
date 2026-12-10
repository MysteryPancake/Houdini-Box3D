# Glue's impulse bookkeeping

How the solver keeps Glue's bonds and gathers their hits each frame. The Glue model itself (spread, decay, break,
the break estimate): [joints-sidefx.md](joints-sidefx.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

* `advanceGlue` spreads over a copy of the bonds (`glueMirror`, with a flag that none carries an impact, which is what
  makes a quiet frame idle) kept between frames: it is made again only when `glueEpoch` moved, so anything that adds,
  removes, breaks or remakes a bond or sets its Glue settings or impact must call `touchGlueBonds`.
* With the mirror goes `glueGraph` (`GlueGraph`: each node's bonds and share total), so a round carries only the bonds
  with an end that has an impulse (a wall at rest: its base row), in bond order, giving the full pass's bits; mixed
  iterations, or a round where those are many, pass over every bond. Only its bond and node counts are checked, so
  whoever keeps one clears it with the bonds it was built from.
* `impact` is written to the primitives and read back when a joint is remade, and a decayed `impact` under
  `kGlueImpactFloor` is 0, so a quiet frame is idle.
* The bonds are listed by `syncJoints`'s removal loop (no pass of their own). The hits of single bodies come from the
  step's impulse events in one pass (`collectGlueHits`; the events are on while there are glued bodies), read as one record per
  body pair (`getContactImpulseSums`) with both bodies' node and group looked up once per pair;
  `contactImpulseByHandle` agrees with them for awake bodies in `core_compound`. A compound's pieces take theirs from
  `contactImpulsesByShapeKey`.
