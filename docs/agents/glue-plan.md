# Glue simplification plan

A working plan, not a description of the code: delete this file once the work is done and the other agent docs
describe the new code. Drafted 2026-12-09. Index and rules: [CLAUDE.md](../../CLAUDE.md).

## Why

Glue's core model (`glueAdvance`, `core/Box3DGlue.h`: hits, spread, decay, break) is a faithful port of Bullet's and
is small. Most of the code around it comes from three things Bullet never needed:

* Two modes. A group runs as one compound body (Glue as One Body) only when every piece passes `eligible`,
  `sameBodyLevel` and `tiedBodies`; otherwise it runs on welds. Welds then need code to act like one body: no-collide
  groups, averaged materials, merged mass in the break estimate.
* Two impulse sources. Real contact impulses after each Box3D step (`collectGlueHits`, two paths: contact events for
  loose pieces, per-shape contacts for compounds) build `impact`. A separate trial step (`Box3DWorldTrial.cpp`,
  `estimateGlueBreaks`) predicts the next frame with its own collision pass to break early, as Bullet does. Glue
  Inertial Load (`pieceLoad`) was an earlier stand-in for that estimate (its test, `bullet_glue_inertial_load`, says
  so).
* Caches with their own invalidation: about 20 change flags in `Box3DState.h` (`glueEpoch`, `glueSignature`,
  `glueCutVersion`, `glueNodesVersion`, `compoundsVersion`, `glueGrown`, `glueFull`, ...).

Bullet's design is one path: a glued group is one rigid compound; before each step it estimates the impulse at the
group's contacts, gives it to the piece touched, spreads, decays and breaks, rebuilds the compounds, then steps.

## Phase 0: baseline

Run the glue tests that compare against Bullet before changing anything, and keep their numbers:
`glue_impact_trace`, `glue_break_match`, `glue_break_substeps`, `glue_row_threshold`, `glue_fracture_vs_bullet`,
`bullet_glue_inertial_load`, `bullet_glue_materials`, `glue_shared_ground`, and the `glue_compound_*` tests.
Benchmark the 22050-piece wall (`wall:w=210,h=105,compound=1`) and the 13984-piece fracture
(`fracture:sep=0.0415,compound=1`) only with the author's OK (slow).

## Phase 1: one impulse source, Bullet's order

Box3D's step runs in stages (find pairs, narrow phase, solve: `b3World_Step` in `physics_world.c`). A hook between
collision and solving does not work: the world is locked during the step, so a bond over strength cannot shrink its
compound before the solve, and `normalVelocity` is filled when the solve is prepared (`contact_solver.c`), not in
collision. The pre-solve callback gets only a point and a normal. So the estimate runs before the step instead.

1. Fork (`extern/box3d`):
   * A body flag the plugin sets on compound bodies and loose glued pieces, cleared when a body leaves every group.
   * `b3World_Collide`: runs pair finding as usual (pairs must stay current for the next step), then the narrow phase
     only for contacts with at least one marked body. The extra pass then costs in proportion to the glued bodies,
     not the scene.
   * A core test that a contact updated early leaves the same manifold and warm starting as one only the step
     updates.
   * Breaking on the proper frame. A fast body that reaches a glued group within the step has no contact before the
     step, because both of the limits that would find it are fixed sizes: the fat AABB margin (`shape->aabbMargin`,
     `B3_AABB_MARGIN_FRACTION`) for the pair, and `B3_SPECULATIVE_DISTANCE` for the manifold points. For contacts with
     a marked body only:
     - pair finding uses AABBs swept by each body's motion over the step, so the pair exists before they touch;
     - the manifold keeps points out to the closing speed * dt instead of the constant, so the pre-step estimate
       sees the hit, and the solver stops the body at the surface instead of letting it sink in (today 0.14 into
       the pair in `glue_row_scene`).
     Scenes without glue keep Box3D's constants. Risk to check: a wider speculative range can stop a body on a
     corner it would have missed (the reason Box3D keeps the range small), so test glancing hits past a glued group.
2. Plugin, before each Box3D step, only while some bond can still break (`glueCanBreakEpoch`; no glue, all
   Strengths < 0 or all bonds broken: nothing runs):
   * call `b3World_Collide`, read the contacts of the glued bodies;
   * per point, closing speed from the body velocities at the anchors plus gravity * dt (Bullet's gravity step, so
     resting weight counts), impulse estimate `(1 + e) v / d` (formula kept from `core/Box3DGlueEstimate.h`), given to
     the piece whose shape it touched;
   * `glueAdvance`, break, shrink compounds, then step.
3. Remove: `Box3DWorldTrial.cpp` and `tests/core_trial.cpp`, the prediction in `estimateGlueBreaks`, both paths of
   `collectGlueHits`, Glue's use of `getContactImpulseSums` and `contactImpulsesByShapeKey` (Impacts keeps its own).
4. If `bullet_glue_inertial_load` passes with load 0, remove Glue Inertial Load (`gluecompoundload`, `pieceLoad`,
   `recordCompoundMotion`, `stepPre` / `stepPost`, the parameter and its docs).
5. Check `glue_impact_trace`: `impact` now comes from the estimate. If it no longer matches Bullet's trace, find out
   why before adding the real impulses back.

Fixes: resting weight at low Strengths (Bullet breaks on frame 2 to 4, Box3D 7 to 10 now), and a box dropped on a
glued pair or row breaking one frame late at Substeps 2 (`glue_row_scene`: frame 24 against Bullet's 23 at Strengths
1.2e4 and 2.4e4). Done when both break on Bullet's frame.

## Phase 2: compounds for nearly every glued group

| Blocker today | Compound handles it by |
|---|---|
| Different damping, gravity scale, sleep / CCD flags (`sameBodyLevel`) | Mass-weighted averages; on/off flags on if any piece has them |
| A static or kinematic piece | The whole compound is static or kinematic until that bond breaks (Bullet's glued-to-ground; removes the `glue_shared_ground` workaround) |
| Inertia scale, custom inertia, bounding box inertia | Compound mass data from the pieces' inertias (closes the Bounding Box Inertia todo) |
| Another joint on a piece (`tiedBodies`) | The joint attached to the compound body with the piece's offset, re-attached on shrink. Hardest case: welds may stay for it alone |
| Mesh, shapeless, whole-object pieces | Stay on welds (rare) |

Then welds are a plain fallback (and the Glue as One Body switch when off), with no Bullet emulation: remove the weld
branch of `applyGlueMaterials`, the merged-mass path for welds in the estimate, and the weld bounce notes. Keep
`applyGlueNoCollide`. Glue as One Body stays.

## Phase 3: one topology version

Replace the change flags with one `glueTopologyVersion`. When it moves: union-find over all live bonds, then compare
the components with the compounds (unchanged keeps its compound, a part shrinks it, a new one is built).

Remove: `Box3DGlueSets` (`onlyBondsAdded`, `joinAddedBonds`), `splitOffSmallPieces` / `planSmallSplit`,
`stillJoined` and the `reachFrom` regrouping, `glueSlots`, the in-place `removeGlueBonds` / `addGlueBonds`,
`joinNoCollideGroups`, `glueMaterialPieces`.

Keep: `shrink` keeping contacts, bulk creation, lazy parked poses, the idle check in `glueAdvance`. Add an incremental
path back only where the benchmark shows the full pass is a noticeable share of the Box3D step.

## Phase 4: docs

Rewrite `glue-impulse.md`, `glue-compound.md` and the Glue part of `joints-sidefx.md` to describe the new code; remove
the todo items the phases closed; `python tools/dev/check_docs.py`. Delete this file.

## Decisions

1. A fast hit must break on Bullet's frame: the swept pairs and speed-based speculative range go in phase 1.
2. Glue Inertial Load is removed if phase 1 passes its test without it.
3. Welds stop emulating Bullet (no averaged materials) once they are only a fallback.
