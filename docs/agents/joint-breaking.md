# Joints after the step

What is written back onto the constraint networks, broken joints, `next_constraint_name` and Break Thresholds
(`Box3DJointBreak.cpp`, `Box3DJointThresholds.cpp`). Reading the networks: [joint-networks.md](joint-networks.md).
Index and rules: [CLAUDE.md](../../CLAUDE.md).

* After the step (`jointsAfterStep`): broken joints are destroyed and flagged (never remade, even if the primitive
  changes), and written back through the relationship's `getGeometry()` (non-const: a `SIM_GeometryCopy`) or the
  object's ConstraintGeometry (made a `SIM_GeometryCopy` once, like the object geometry): the `broken` primitive
  group, then `force` / `torque` (magnitudes; `torque` is `JointFeedback::forceMoment`, the force's moment about body
  A's centre, zero for the world, as Bullet's), `distance` / `angle` (the anchors' distance, the angle since rest
  above, in radians, the Constraint Network DOP's names and units) and the per-type `current_*` readings (degrees)
  every step. The fingerprint is re-recorded after the write so it is not seen as an edit. A network that re-imports
  its SOP every step (Overwrite with SOP) overwrites the group; `Box3DJointEntry::broken` still holds until a world
  rebuild. `Box3DJointNetwork::writable` is false when the last write found no geometry; such a network keeps its
  frames in the joint signature (see below).
* `next_constraint_name`: a broken joint whose primitive has one is not marked broken. Its `constraint_name` is set to
  it and the attribute cleared (so it switches once), its local frames (read before it was destroyed) put through the
  bodies' poses give the anchors' `current_P` / `current_orient` (`switchFrames`: written by `writeJointResults` as if
  the joint were live), and the fingerprint is zeroed so the next sync reprocesses the network and makes the new joint
  from the saved local frames, exactly where the previous one was. It also takes its next settings
  (`applyNextSettings`): every primitive attribute `next_<setting>` that is set (a number above kUnsetFloat, a toggle
  or integer of 0 or more, a non-empty string) becomes `<setting>` (made with every other primitive "not set" if the
  geometry has none) and is cleared; `next_constraint_type` becomes `constraint_type` (written by hand: Constraint
  Properties does not edit SideFX constraints). `constraint_type` itself is read for SideFX data only.
* Break Thresholds (`Box3DJointThresholds.cpp`, the Solver SOP's:
  [solver-sop-constraints.md](solver-sop-constraints.md)): each network keeps the node that made its geometry
  (`creatorId`, read with the geometry). Each step `refreshNetworkBreaks` evaluates that node's `soppath` (a Constraint
  Network DOP's SOP import) at the step's end (`Box3DBreakClock`, set by the solver: the frame, At Frame's window of
  half a DOP step), cooks that SOP and reads its kBreakEntries detail attribute (one dictionary per entry) into
  `Box3DJointNetwork::breaks`, read again only when its hash changes. That SOP is only cooked when the network's own
  geometry has the attribute (`present`, set by the sync), so a network without entries costs nothing. After a network's
  results are written, `findThresholdBreaks` tests the primitives as Bullet's break wrangle does, from the readings just
  written (`angle`, `distance` + `restlength`, `force`, `impact`, `torque`), the entries in order (a switched constraint can be
  taken by a later entry under its new name and next settings, `restlength` and the scale attributes read from their
  `next_` attributes when set; a switch with no next name deletes). Names match as patterns (`multiMatch`), worked out
  once per string in the table; an entry's Group (`BreakRule::group`) is parsed once a step with `GOP_Manager` on the
  geometry as it is, and an entry with one makes `testAll` true. Only the primitives of joints that are not quiet are tested, since a quiet joint's
  readings did not change, unless `testAll` (the entries changed, the network's geometry changed upstream, At Frame or
  From Frame comes up this step, or an entry reads the live input): then every primitive not in `broken`, and a network
  with nothing else to write is first tested under a read lock and only copied for writing when something breaks. Update
  from Input reads the attribute from the same cooked SOP, matched by kPrimId. `applyThresholdBreaks` breaks a taken
  joint as a Breakable one, then switches the primitive to its next constraint (anchors written where its frames were)
  or adds it to `broken`, or both when a later entry takes it after the switch (Delete Constraints: the Solver SOP's
  output removes the group unless Export Broken Constraints is on).
