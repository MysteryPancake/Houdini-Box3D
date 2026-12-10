# Performance Monitor events

The solver's stages in Houdini's Performance Monitor. The step itself: [solver.md](solver.md). Index and rules:
[CLAUDE.md](../../CLAUDE.md).

Each stage is a `UT_PerfMonAutoSolveEvent(this, "<category>}/{<stage>")` (names written out in
`SIM_SolverBox3D.cpp`; Houdini wraps a name in braces and nests at a `/` outside them). The Stats view then shows
`{Category}` > `{Stage}`, as Bullet's Pre-Solve / Stepping Simulation / Post-Solve. A plain `A/B` or `A/{B}` gives
unbalanced braces. Each category also gets an empty event of its own (`"Pre-Solve"`, `"Stepping Simulation"`,
`"Post-Solve"`) where its phase starts in `solveObjectsSubclass`: a nested name alone leaves `{Category}` without an
event, and Houdini 22.0.508 crashed in `FUSE_Performance::handleHipClearEvent` on the next scene clear after a profile
was recorded and the Performance Monitor closed. The same holds at every level: each ancestor of a nested name must be an event the
solver opens (a sub-stage's parent stage already is one), so a new nested event needs its parents opened too.
Sub-stages are written out with their whole path (opening an event inside another does not nest them). In order:
* Pre-Solve: Rebuilding World; Updating Animated Objects (`followSourceSops`: Finding Pieces, only when the list of
  followers is made again, Reading Source SOPs, Writing Poses); Updating Bodies (`syncObject`: Checking Changes, Reading
  Points (Collecting Slots, Resolving Ids, Reading Slots), Planning Shapes, Checking Unchanged Points, which also sets
  awake animated bodies' targets, Applying to Box3D); Updating Colliders (Triangulating, Building Shapes); Removing
  Bodies; Updating Constraints (Reading Networks, which makes the joints, Updating Glue Graph,
  Dropping Sticky Welds (only with welds to drop), Planning Groups, Merging Groups, Applying Glue Materials, Filtering
  Glue Contacts); Driving Joints (motors, re-aimed joints, moving world anchors); Updating Motion Limits (the drag, wind
  and limit attributes); Estimating Glue Breaks (`estimateGlueBreaks`: Preparing, the glue groups and compounds;
  Group Bodies; Marking Bodies; Updating Contacts, `collideMarked`; Reading Points, `closingPointsByHandle`;
  Estimating, the per-point impulses and each group's merged body), Advancing Glue, Breaking Glue (only
  with bonds to break); Updating Sticky
  Collisions (and which points have a `__pin`).
* Stepping Simulation: Applying Forces (per object: Reading Point Forces, Applying Point Forces for an object of point
  forces alone, else Reading Bodies, Evaluating Forces, Applying to Box3D; Clearing Point Forces, Recording Clears),
  Glue Hits (`collectGlueHits`, while there are glued bodies: Preparing, Contact Events, Compound Pieces, Loose Pieces),
  Sticky Collisions (`collectSticky`, only while a point asks: Finding Contacts, Deciding, only for a step with hits,
  with its Counting Lines, Sorting Hits, Reading Pairs and Making Lines (Copying Geometry: `writableNetworkGeometry`,
  once per network a pair goes to)), Reading Moves, Collecting Contacts (the per-step contacts for Recording
  Impacts), Merging Moves (with Substeps above 1) and Box3D Step, the measured `world.step` (`stepWorld`), so Box3D's
  time shows apart from the plugin's own stages. Each opens once per substep.
* Post-Solve: Exporting Simulation Results (Compound Pieces, Writing Ids, Writing Back: Collecting Moves, Whole Objects
  (Taking Data, Setting Pivots, Setting Values), Copying Geometry (`box3dWritableGeometry`), Writing Points (Locking
  Geometry, Finding Points, Hardening Pages, Writing Attributes, Writing Packed Transforms, Releasing Geometry), Agents;
  Writing Points opens per object, and Hardening Pages only for a parallel write); Updating Constraint States (Advancing
  Glue, the frame's hits; Writing Joints, `jointsAfterStep`: Checking Quiet Joints, Listing Joints (`refreshNetworkEntries`, only after
  the joints changed), Copying Geometry, Live Frames and Feedback (Saving Local Frames, only when a joint has local
  frames or a rest length to save; Making Attributes; Hardening Pages, only for a parallel write; Placing Joints, the
  per-joint pass; Writing Anchors, the per-point pass), Break
  Thresholds, Hashing Values; Writing Sticky Collisions; Updating Pins); Recording Impacts (Writing Records); Recording Touches;
  Exporting Contact Points; Updating Points (Writing Attributes, Aging, Deleting Dead Points); Exporting Collision
  Shapes; Estimating Memory (`claimMemory`; most solves keep the last estimate). The two exports show with their toggles
  on.
* Copying Geometry and most of Hardening Pages are the simulation cache's: the DOP network's cache keeps the last
  frame's geometry, so a writable one is a copy. With Cache Simulation off both go to nearly nothing (17,328-box pile,
  falling: Copying Geometry 2.4 ms a frame on, 0.003 off; Hardening Pages 0.23 against 0.04).

Events open per step, object, network or collider, never per point, joint or RBD Object, and only on the solve thread.
An event costs about 2 µs to open and close while a profile records, charged to its parent stage, so a per-object event
is opened only on the per-point path: on `bench.py objects` (1536 RBD Objects) one per object in Applying Forces read
2.7 ms there, and nothing outside a profile.
Functions outside the solver class take it as a `solver` argument (`syncObject` from `StepProgress::solver`). Box3D's
own per-part step timing (`Box3DWorld::stepProfile`, `b3World_GetProfile`) is not reported to the monitor: an overridden
event adds its time to the solver node's, so the parts would count the step twice (a negative
event cancelling them was rejected).
