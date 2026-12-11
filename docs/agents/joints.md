# Joints

Constraint networks and our joint nodes. SideFX constraint data and Glue: [joints-sidefx.md](joints-sidefx.md); Glue
as One Body: [glue-compound.md](glue-compound.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

## Joints

Box3D's joints, set up the way Houdini's old constraint system is: a **Constraint Network** DOP holds the network
geometry, and constraint relationship nodes wired into its second input hold the settings, one node per kind of
constraint, named by the primitives' `constraint_name`. Here those nodes are ours, one per Box3D joint type, with
Box3D's own settings and defaults. SideFX's own constraint data (Glue, Hard, Spring, Bullet Soft, Cone Twist) is
mapped onto Box3D joints, approximately ([joints-sidefx.md](joints-sidefx.md)). `constraint_type` (position / rotation
/ all) is read for SideFX data only; for our nodes the joint type decides what is constrained, on purpose (a generic
joint in the fork would be needed to honour it), and a `position` or `rotation` on one warns
(`Warning::ConstraintTypeIgnored`, test `constraint_type_ignored_warning`). Character-mover joints (mover, pogo) and
the tire joint are left out ([reference.md](reference.md), "Not supported on purpose").

Naming: attributes holding the state at the initial pose are called `rest*` (`restlength`), or are Houdini's own (a
network point's `P` / `orient`: the anchor's initial world frame, never written); attributes the solver keeps current
are `current_*` (`current_P` / `current_orient` on network points, and the per-type readings). The solver writes no
attribute it does not read itself, except feedback (`force`, `distance`, `torque`, `angle`, `current_*`), as the
Bullet solver does.

**Core** (`Box3DJoints.h`, `Box3DWorld`, tested in `tests/core_joints.cpp`):
* `JointType` (weld, spherical, revolute, prismatic, distance, motor, parallel, wheel, filter, motionlock) and
  `JointSettings`: every setting of every type in Box3D units (radians, rad/s, Hz). Box3D's FLT_MAX caps are negative
  values here (unlimited): break thresholds, parallel `maxTorque`, revolute `maxSpringTorque` (the motor joint
  shares it, where a negative value is no torque), distance `maxLength`, `maxTensionForce`,
  `maxCompressionForce` (Box3D's signed `lowerSpringForce` / `upperSpringForce`, renamed so the sign cannot be got
  wrong). Distance `restLength < 0` (`restlength`) = the anchors' distance when the joint is made. Weld:
  `enableLinearSpring` / `enableAngularSpring` (off = rigid; Box3D's own rule is "hertz 0 = rigid", which reads
  backwards with the name stiffness). Every Box3D "hertz" is called stiffness.
* `jointParams()`: one row per setting (attribute / parameter name, label, kind, joint types using it, member pointer,
  help). The constraint relationship nodes, the primitive attribute reader and `sameJointSettings` are all driven by
  it. `angleTypes` marks a Float that is an angle for some types only (`motor_speed`: revolute deg/s, prismatic and
  distance units/s). `Rotation` is Euler XYZ degrees in Houdini and a quaternion in the core. `enabledBy` names the
  toggle that switches a setting on (spring, motor, limit values); `jointParamDisableWhen(p, type)` turns it into the
  node's disable-when string, following chains (steering limits need Steering) and skipping toggles the type lacks
  (the parallel joint's spring and the motor joint's springs have none). Only the UI uses it: a disabled parameter is
  still read, and its primitive attribute still overrides it. `jointParamUiOrder(type)` is the order the node shows:
  table order, but each gated setting moves to just below its toggle, so a toggle only greys out the block under it.
  Reordering is safe (parameters are saved by name); keep always-on settings out of a toggle's block (why `restlength`
  is near the top). `jointParamIndices(type)` is the table filtered to the rows a type uses (built once, table order);
  `sameJointSettings` runs for every joint every step and walks only those rows. Per-type loops over the table should
  use it.
* `Box3DWorld::defaultJointSettings(type)` copies `b3Default*JointDef`. The nodes start from
  `nodeJointDefaults(type, ...)` over it, since Box3D's spring stiffness, motor effort and limits are 0 (a toggle
  would do nothing, or lock a limit at 0..0). Springs start at Bullet Soft's 10 Hz, damping ratio 1. Only the node UI
  uses these.
* Switches for "never / unlimited" (`JointParam::neverWhenOff`: Breakable, Set Rest Length, Limit Spring Force, Limit
  Max Length, Limit Torque, Limit Spring Torque): ordinary toggle settings in `jointParams()`, so each is a primitive
  attribute, in the fingerprint and `sameJointSettings`, as Bullet's Enable Plasticity. The settings they gate name them
  in `enabledBy`. `resolveJointToggles(s, type)` writes -1 into those while the switch is off (`jointToggleGates`); the
  sync runs it after `applyOverrides`, so the node's or the line's switch and value both count and a line can turn a
  limit on or off. The node's `settings()` leaves the values as they are.
* `jointParamRange(p, type)`: each float's slider; a hard 0 minimum where the core (Box3DWorldJoints.cpp) would clamp
  anyway, and on revolute `max_spring_torque`, where a negative value means unlimited. `motor_speed` has an angle range
  on revolute and a linear one elsewhere.
* Houdini units in one place: `jointParamSize` (1 or 3 values), `setJointParam` (Houdini values -> settings: degrees
  -> radians, toggles, Euler rotations through a caller-supplied converter, `box3dEulerToQuat`) and `getJointParam`
  (the inverse, for node defaults). Used by the nodes and by the primitive overrides (for everything but floats,
  which multiply); a test round-trips every setting.
* `createJoint(type, bodyA, bodyB, frameA, frameB, settings, userData)`: frames are world space (anchor P + orient)
  and converted to each body's local frame from its current transform (`toLocal`). The sync passes authored anchors
  (world space at rest) through `restToNow` first: each moved with its packed body since rest (restxform rotation and
  rest position, `Box3DBodyMirror::restPos`), as Bullet maps anchors through restxform, so a joint made after its
  pieces moved (a new primitive, a remake after an upstream edit) lands where the anchor sits on the piece now. Live
  frames (`current_*`) and saved local frames are already current and skip it; the world, affectors, whole objects and
  plain points are unchanged.
  Before that, `scaledToPiece` scales an anchor's offset from a packed piece's rest position by
  `Box3DBodyMirror::anchorScale`, as RBD Bullet Solver (`solver_sop_scaled_anchors_bullet`): the point's `pscale`
  times `scale` where the packed transform has it on top of the rest as the body is made (`b3dop::scaleBaked`; a
  packed object bakes it in, a plain SOP Geometry does not), else 1, as on an animated piece that follows its source.
  `box3d_anchorscale` keeps it for a kinematic piece (the input's size replaces what it was worked out from) and for a
  scaled one whose `restxform` was replaced, as some negative scales' are. An `anchor_id`, read from the scaled geometry, is not
  scaled again. A null BodyHandle is the world: a shapeless static body made on first use for each
  `Impl::kAnchorCell` cell a world frame is in (`Impl::anchorAt`, the origin's cell at the origin; not in `bodyCount`), so the
  frame is a small float offset from it far from the origin. A world end's frames in this API stay world frames
  (`jointLocalFrames` adds the anchor body's position back). Settings are clamped first (`sanitized`) to what Box3D asserts on:
  non-negative stiffness / damping / caps, ordered limits, cone angles 0..pi/2, revolute target -pi..pi, finite
  vectors, unit quaternions (the test checks `assertCount` does not move in a RelWithDebInfo build). `maxSpringTorque`
  is not clamped there: the motor joint clamps it where it is created and updated, and revolute reads a negative value
  as unlimited. Filter joints always have `collideConnected` off.
* Motion Lock (`b3MotionLockJointDef`, settings `lockLinearX/Y/Z`, `lockAngularXY`; node parameters `lock_x`,
  `lock_y`, `lock_z`, `lock_angular_xy`) replaces Box3D's removed per-body motion locks, so there is no `lock_linear`
  / `lock_angular` point attribute. The locks are along frame A's axes; a world-anchored line (empty name on one end)
  with an identity `orient` locks world axes. The node defaults to the three position locks.
* `updateJoint` pushes every setting of the type through Box3D's setters (all are live) and wakes the bodies.
  Bodies, frames and type cannot change live: the caller recreates the joint.
* `jointFeedback`: constraint force / torque (vectors), linear / angular separation, and per-type readings named
  `current_*` (plus `motor_torque`, `motor_force`, `spin_torque`; `jointFeedbackExtras` in `Box3DJoints.h` names them
  per type) so no reading shares a name with a setting (a test checks). `jointForces` reads only what the joint holds
  (force, torque and the per-type readings) for the write-back, which places the frames itself from the bodies' poses
  (`placedFrame`, [joint-live-frames.md](joint-live-frames.md)). Box3D's
  `b3Joint_GetAngularSeparation` compares the bodies' rotations, not the joint frames
  (`relQ = inv(qA) * qB` in joint.c), so a held joint between bodies that started rotated reports a non-zero angle.
  The `angle` attribute is therefore the plugin's own (`angleSinceRest`): the bodies' relative rotation since rest
  (`Box3DJointEntry::restRotA` / `B`: a packed body's restxform rotation, else its rotation when the joint was made,
  identity for the world), as Bullet. Box3D's value is only the fallback when a body's pose cannot be read.
  For wheel joints Box3D's angular separation is a `// todo` that asserts, so it is reported as 0.
* Breaking: Box3D raises a joint event when force / torque passes the threshold (solver.c) but does not break the
  joint; `brokenJoints` returns the events' user data and the caller destroys them. `b3DestroyBody` destroys a
  body's joints, so handles can go stale: `isJointValid` before use.
