# Glue's bonds and breaking

How the solver keeps Glue's bonds and breaks them. The model is Houdini-free: spread, decay and the break test in
`core/Box3DGlue.h` (`tests/core_glue.cpp`), the estimate's formula in `core/Box3DGlueEstimateMath.h`. A Glue constraint
as a joint: [joints-sidefx.md](joints-sidefx.md). A group as one body: [glue-compound.md](glue-compound.md). Index and
rules: [CLAUDE.md](../../CLAUDE.md).

## A frame

```
syncJoints, syncCompounds, applyGlueNoCollide   the graph, and the groups' bodies, as the bonds are
estimateGlueBreaks, advanceGlue( dt, true )     decay each bond, spread the estimates, queue the bonds that break
breakGlueBeforeStep                             destroy them, so the steps run without them
after each Box3D step: collectGlueHits          the impulse each glued piece took
advanceGlue( 0, false )                         the hits make each bond's `impact`; queue the bonds over their Strength
jointsAfterStep                                 write every broken bond (the `broken` group, `next_constraint_name`)
```

There are two sources, as in Bullet. The estimate only breaks. `impact` is made of the real hits, which are several
times smaller than the estimate of a landing, as Bullet's `impact` is (`glue_impact_trace`).

## The graph

* `buildGlueGraph` lists the nodes (bodies with a bond) and bonds again after any change, and bumps
  `glueTopologyVersion`: from every live joint in `syncJoints` (when a network was read again or went away, or lines
  were appended). When joints only broke, the graph is made from the bonds left (`dropBrokenGlueBonds`, in `syncJoints`
  and `breakGlueBeforeStep`) without walking the joint table.
* A retype and a joint no compound can carry bump the version too. The compounds, the no-collide numbers
  ([glue-compound.md](glue-compound.md)) and each node's group (`refreshGlueGroups`) follow it.
* Glue to the world is not a bond (Bullet does not support it either).

## The break estimate

`estimateGlueBreaks` (`Box3DGlueEstimate.cpp`) gives each glued body an estimate from its contacts as the frame begins.

* The carrier body of each piece with a bond (its own, or its compound's) is marked (`setPreCollideByHandle`,
  `setGlueMarks`). `Box3DWorld::collideMarked` (the fork's `b3World_Collide`, looking a frame ahead: a body that would
  reach them within it has its contact now, at its separation now) updates their contacts at the transforms the frame
  begins with.
* `closingPointsByHandle` reads each manifold point with its closing speed: the two bodies' velocities, each at its own
  point (apart for a swept contact), plus a frame of each awake dynamic body's gravity (Bullet's gravity step, so
  resting weight counts).
* A point that closes, and is within what it closes in a frame, gives (1 + e v) v / d (`glueContactEstimate`): e the two
  restitutions multiplied, d the two bodies' impulse denominators at the point (`GlueBody`, from each body's pose and
  mass data).
* A compound's body is its whole group's, as Bullet's cluster, and so is a welded piece's: the mass of its group's
  enabled dynamic pieces summed (`weldedBodyOf`, `mergeInBlocks`, `glue_disabled_mass`), the speeds its own
  (`glue_compound_vs_welds`). A compound's shapes' owners come from its sorted shape table (`memberOfHit`, shared with
  `addCompoundGlueHits`).
* A held compound is estimated as its members would be, free and falling (`Box3DCompound::memberMass`,
  `GlueBody::fall`, `glueApproach`): its pieces' mass sets the impulse, as in Bullet (`glue_compound_static_break`). So
  the weight of a body resting on a held piece cancels in the estimate (both fall alike) and counts only through the
  step's impulses.
* A static or animated piece takes no estimate, only the step's impulses, as Bullet's affectors.
* Nothing runs, and the marks are cleared, when no bond can still break. Nothing runs while no body is awake
  (`anyAwake`; the marks stay).
* How close the Strength that holds comes to Bullet's: [status-areas.md](status-areas.md).

## Hits

* `collectGlueHits` adds the normal impulse the glued bodies' contacts carried: the step's impulse events (on while
  there are glued bodies), read in one pass as one record per body pair (`getContactImpulseSums`;
  `contactImpulseByHandle` agrees with them for awake bodies in `core_compound`). A compound's pieces take theirs from
  `addCompoundGlueHits` (`contactImpulsesByShapeKey`), then the nodes in no compound (`looseGlueNodes`) take the rest.
* Left out: contacts between glued neighbours or within one group (`glueSameGroup`, which joins through static pieces
  too), and a moving kinematic body's (`glueIgnoresContact`: Bullet's Glue counts nothing of a SOP Solver's pusher at
  any speed, a kinematic body at rest being a ground, `glue_kinematic_hit`).
* A resting body's weight counts, as in Bullet. A hanging piece has no contacts and holds at any Strength
  (`sidefx_glue`); a landing is a hit (`glue_impact`).

## Spread and break

* `advanceGlue` decays each bond's `impact` by `impulse_halflife`, spreads the values over the bonds (shares: the node
  itself 1, each bond its Propagation Rate, `propagationiterations` rounds) and queues a bond whose impact plus its two
  nodes' results passes its Strength (< 0 never).
* A negative iteration count is the global one: the network's `propagate_iteration` detail attribute
  (`NetworkReader::glueIterations`), one round without it. The most iterations of any bond set the rounds.
* It works on a copy of the bonds (`glueMirror`) kept between frames and made again only when `glueEpoch` moved, so
  anything that adds, removes, breaks or remakes a bond, or sets its Glue settings or impact, must call
  `touchGlueBonds`. With a flag that no bond carries an impact, a frame with no hit does nothing.
* With the copy goes `glueGraph` (`GlueGraph`: each node's bonds and share total), so a round carries only the bonds
  with an end that has an impulse (a wall at rest: its base row), in bond order, giving the full pass's bits. With mixed
  iterations, or many such bonds, a round passes over every bond. Only its bond and node counts are checked, so whoever
  keeps one clears it with the bonds it was built from.
* `impact` is written to the primitives and read back when a joint is remade. A decayed `impact` under
  `kGlueImpactFloor` is 0.
