# Agent ragdolls: Bullet's behaviour and the tests

What the Box3D Solver does: [agent-ragdolls.md](agent-ragdolls.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

## What Bullet does (measured, Houdini 22.0, the PinnedRagdolls and PartialRagdolls examples)

* The DOP object's geometry holds the agent primitives with their full rig; the Crowd Solver runs before the rigid body
  solver in the Multiple Solver.
* Per agent point, one array element per rig transform (index = the rig's transform index; zero where there is no body):
  `pivot_agent` (vec3, the body's centre of mass when made, constant), `trans_agent` (vec3, centre now minus
  `pivot_agent`), `orient_agent` (quaternion, rotation since then), `v_agent` / `w_agent` (vec3 world velocities),
  `mass_agent`, `active_agent` (int, 1 simulated, 0 follows the animation), in the simulation's space: a packed
  piece's `pivot` / `P` / `orient` convention. Also `bullet_updateagentxform` (1), `ragdoll_stiffness`,
  `ragdoll_motorstrength`, `state`, per-shape overrides `bullet_primT_agent` / `S` / `R`, `bullet_radius_agent`,
  `bullet_length_agent` (empty by default), and the sticky collision and sleeping arrays.
* Bullet writes the posed agent itself: the agent point's `P` / `orient` follow the Hips body and every other
  transform's local transform changes so that each joint stays rigidly attached to its body (the offset from a body's
  centre to its joint's origin, in the joint's axes, stays constant).
* PartialRagdolls changes `active_agent` mid-simulation (a crowd trigger and state transition).

## Where the ragdolls still differ (PinnedRagdolls)

* The bodies drift from Bullet's by 0.02 on average after 4 frames, 0.05 after 9 and 0.11 after 12 with its motors off,
  then 0.15 to 0.27 to frame 48 as the swinging ragdolls part. Bullet's five agents swing apart unevenly and Box3D's
  identically, so Box3D's come within 0.18 of each other (frame 24) and touch.
* Joints that start outside their limits (the wrists' twist 41 and 22 degrees against 5, the shoulders' 41 against 20)
  are eased in by Bullet over about ten frames (`bias_factor`, `cfm`, `softness`, the solver's `globalcfm`: none read)
  and put back in one step by Box3D. A softer joint (`constraintStiffness`) softens the point constraint too, so the
  ragdolls stretch off the pin. A separate softness for the spherical joint's limits alone is closer on frames 2 to 4 and
  further from frame 9 on, so the fork has none.
* With the motors on, the legs' motors move Box3D's bodies 1.5 to 2 times as far as Bullet's by frame 6, though a joint's
  motor alone matches (`bullet_cone_twist_motor`). The motor's torque cap and the joints' limits are not the cause.
* Sheared transforms (a non-uniform scale above rotated transforms): the hull is the sheared shape. Bullet's capsule
  masses are 0.2 to 3.5% above ours, in no relation to the matrix found, and the bodies are 0.16 from Bullet's on frame 6
  against 0.07 unsheared. How Bullet fits a capsule to a sheared matrix is not known.
* Custom shapes: Bullet samples their volume (a tetrahedron's mass 0.71 to 0.98 of density times volume as it grows, a
  cone's 1.03 to 1.08, its centre 0.5 units off the centroid), so ours, exact, are only near.

## Checking it

`tools/dev/agent_oracle.py [bullet|box3d] [PinnedRagdolls|PartialRagdolls] frames...` dumps the arrays of the first
agent for either solver (the Box3D Solver takes the place of the example's Bullet solver in its Multiple Solver,
with its own Gravity at 0: the example's Gravity DOP is the gravity). Tests (their limits are in `checks_agent.py`):
`agent_bodies_bullet` (frame 1: the same rig transforms have bodies, with Bullet's masses and centres of mass),
`agent_shapes_bullet` (the same with every shape a box, a sphere, then a Custom tetrahedron and cone: Bullet samples a
custom shape's volume, so its masses and the cone's centre are only near ours),
`agent_bodies_partial` (40 frames: 15 bodies an agent throughout, the flips of `active_agent` do not break it),
`agent_joints_bullet` (PinnedRagdolls: the bodies near Bullet's on frame 6; on frames 24 and 48 the pinned hand, the
ragdoll's centre and its spread against Bullet's), `agent_pose_box3d` (the posed joints are where the arrays say, the
agent's point has moved), `agent_rebuild` (the world rebuilt from a checkpoint at frame 15: `pivot_agent` kept, the
bodies on frame 30 near a straight run's, Warm Starting off in both), `agent_anchor_local` (moving the
anchors' `P` changes nothing, moving their `local_P` moves the bodies as in Bullet), `agent_anchor_no_body` (a Pin to the rig's root
makes no joint, with the warning) and `agent_not_ragdoll` (an agent out of the ragdoll state gets no body, and a Pin to it makes no joint) and
`agent_partial_bullet` (PartialRagdolls: the animated bodies on Bullet's, and the parts turned ragdoll near Bullet's),
`agent_pose_parallel` and `agent_joints_parallel` (those two with `BOX3DDOP_MIN_PARALLEL_AGENTS` and `_MOTORS` at 1,
so the agents are posed and the motors driven on the thread pool; a debug build only reads them),
`agent_update_xform` (`bullet_updateagentxform` 0 keeps the agents' points) and `agent_leave_ragdoll` (agents leaving
the ragdoll state: all animated, their bodies follow the animation; no longer ragdolls, their bodies go and their
arrays stay as last written, as Bullet's) and `agent_crowd_changes` (an agent leaving the crowd leaves the others as
they were; agents joining get their bodies on that frame and move as Bullet's).
