# Glue simplification plan

A working plan, not a description of the code: delete this file once the work is done and the other agent docs
describe the new code. Drafted 2026-12-09. Index and rules: [CLAUDE.md](../../CLAUDE.md).

## Why

Glue's core model (`glueAdvance`, `core/Box3DGlue.h`: hits, spread, decay, break) is a faithful port of Bullet's and
is small. Most of the code around it comes from two things Bullet never needed:

* Two modes. A group runs as one compound body (Glue as One Body) only when every piece passes `eligible`,
  `sameBodyLevel` and `tiedBodies`; otherwise it runs on welds. Welds then need code to act like one body: no-collide
  groups, averaged materials, merged mass in the break estimate.
* Caches with their own invalidation: about 20 change flags in `Box3DState.h` (`glueEpoch`, `glueSignature`,
  `glueCutVersion`, `glueNodesVersion`, `compoundsVersion`, `glueGrown`, `glueFull`, ...).

Bullet's design is one path: a glued group is one rigid compound; before each step it estimates the impulse at the
group's contacts, gives it to the piece touched, spreads, decays and breaks, rebuilds the compounds, then steps.

## Phase 0: baseline

Run the glue tests that compare against Bullet before changing anything, and keep their numbers:
`glue_impact_trace`, `glue_break_match`, `glue_break_substeps`, `glue_fracture_vs_bullet`,
`bullet_glue_corner`, `bullet_glue_materials`, `glue_shared_ground`, and the `glue_compound_*` tests.
Benchmark the 22050-piece wall (`wall:w=210,h=105,compound=1`) and the 13984-piece fracture
(`fracture:sep=0.0415,compound=1`) only with the author's OK (slow).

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

* Welds stop emulating Bullet (no averaged materials) once they are only a fallback.
