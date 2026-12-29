# Source layout: `src/solver/`

The rest of the repo: [layout.md](layout.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

```
  solver/             Houdini data -> the Box3D world, the step and its write-back, used by the solver
    Box3DState.h           Box3DSharedState: the world, mirrors, sync and write-back scratch, and each feature's
                           state (solver-state.md)
    Box3DStepOptions.h     The solver's parameters and the step's times, filled once per step
    Box3D<Feature>State.h  A feature's part of the state: Glue, Impact, Motion, Pin, ShapeExport, Source, Sticky,
                           Touch (joints' and compounds' are in their folders)
    Box3DMemory.h          What the memory estimate is added up with
    Box3DBodyState.h       The body mirror and its map, per-object sync records, point slots and writes,
                           affector bodies
    Box3DAttribNames.h     The point attributes the solver reads, by name (PointAttrs and the prop markers come
                           from it)
    Box3DSparsePoints.h    Settings kept for the points that have them (motion limits, sticky, pins): read again when
                           the attributes' data ids change, found by point offset
    Box3DSolverInternal.h  What most of the solver's parts share (namespace box3dsolver): Escape checks, parallel
                           loops, PointAttrs
    Box3D<Part>.h          What Box3D<Part>.cpp declares for the other parts (also in box3dsolver)
    Box3DPointWrite.h      What the files writing point attributes after the step share (point offsets, runs by object)
    Box3DSourceSync.cpp    Animated and deforming bodies following their source SOP (`followSourceSops`)
    Box3DShapeBuild.cpp    Packed primitives, collision source geometry (pieces, summary cache), buildShapes
    Box3DPointSync.cpp     One body per point: point state, fingerprint, the slot passes, syncObject
    Box3DPointShapes.cpp   A point's shape plan (`planShapes`): size keys, primitive overrides, shape signature
    Box3DPointBody.cpp     Body settings (dynamic props, mass, type), what a changed setting does, making a body
    Box3DWholeObject.cpp   One body per DOP object (RBD Object etc.): sync and Position write-back
    Box3DAgent.cpp         Crowd agent ragdolls: a body per rig transform, the per-transform arrays
    Box3DWriteBack.cpp     After the step: writeResultsBack (awake bodies and whole objects back to their points)
    Box3DImpacts.cpp       After the step: Impacts data (collectImpacts, recordImpacts)
    Box3DPostStep.cpp      After the step: queued point writes, merged move events, aging, dead points
    Box3DForces.cpp        Force DOPs and point force / torque
    Box3DMotion.cpp        Drag and speed limit attributes: `refreshMotion`, `applySpeedLimits`, `clearMotionInputs`
    Box3DPieceNames.cpp    A piece's `name` as the lines the solver adds name it (sticky, pins)
    Box3DPins.cpp          After the step: `__pin` lines on the networks and pinned pieces stopped (`updatePins`)
    Box3DDiagnostics.cpp   A step's warnings: the counts the parts add to and the table of their texts
    Box3DGuide.cpp         The solver's guide geometry: every body's collision shapes
    Box3DContactExport.cpp Export Contact Points: the last step's manifold points as data on each object
    Box3DGlueEstimate.cpp  Glue's break estimate for a step's contacts (what Bullet breaks glue on)
    Box3DGlueFilter.cpp    No contacts between the pieces of a glue group (`applyGlueNoCollide`)
    Box3DAffectors.*       Affector objects (Static Object DOP etc.) -> static colliders
    Box3DPointAffectors.cpp Affectors that are points only (POP particles) -> a sphere per point
    Box3DHoudiniUtil.h     Shared Houdini helpers: writable geometry, object by id, 4x4 to array, Euler to
                           quaternion, options of SIM data by name (box3dDataOption), the threaded loop
                           (box3dParallelFor)
    Box3DHoudiniTasks.h    TaskRunner on Houdini's TBB pool (UT_TaskGroup). Only SIM_Box3DWorld.cpp includes it
    joints/             Constraint networks and their joints
      Box3DJointState.h      Joint entries (and what few joints keep) and their table, Glue nodes, constraint kinds
                             and networks
      Box3DJointSync.*       Constraint networks -> Box3D joints: the pass that makes, updates and removes joints,
                             `syncJoints`, the Glue lists
      Box3DJointRead.cpp     Reading a network: its fingerprint, settings and SideFX attributes, the
                             table of constraint kinds
      Box3DJointAnchors.cpp  Where a joint's anchors are (point / vertex / fragment anchors, rest frames)
      Box3DJointSyncInternal.h  What those three share (namespace `jointsync`); the network access, sticky and pins
                             use it too
      Box3DJointBreak.cpp    After the step: Glue, breaking, feedback and live frames written onto the networks
      Box3DJointThresholds.cpp  Break Thresholds: a network's entries from its SOP, the primitives they take
      Box3DJointNetwork.*    What every reader and writer of networks shares (sticky and pins too): attribute names,
                             network geometry, what the next sync makes of our writes, the lines the solver appends
    compound/           Glued groups run as one body (`gluecompound`)
      Box3DCompoundState.h   Compound members and the compound (glued groups run as one body)
      Box3DCompoundSync.*    Glued groups as one compound body (`gluecompound`): merge, dissolve, shrink,
                             `syncCompounds` (the public functions are declared in the .h)
      Box3DCompoundPieces.cpp  Per-step piece queries: moves, live poses, glue hits, state and force for Force DOPs
      Box3DCompoundJoints.cpp  Joints on parked pieces, copied onto their compounds (`carryCompoundJoints`)
      Box3DCompoundInternal.h  What those three share (namespace `compoundsync`); the glue estimate and sticky use it too
```
