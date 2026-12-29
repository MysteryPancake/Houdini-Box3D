# Agent ragdolls

Crowd agents (`GU_Agent` primitives with a `active_agent` array) as one body per rig transform, as the RBD Bullet Solver
does for SideFX's crowd ragdolls. Bodies, their joints and motors ([cone-twist-motor.md](cone-twist-motor.md)), the
per-transform arrays and the agent's pose are built; what is left: [todo.md](todo.md), "Agent ragdolls". What Bullet does and the tests:
[agent-ragdolls-bullet.md](agent-ragdolls-bullet.md). Index and
rules: [CLAUDE.md](../../CLAUDE.md).

## What the solver does (`Box3DAgent.cpp`)

* A point whose primitive is a `GU_Agent` (`isAgentPrim`, checked only when the geometry has agents:
  `hasAgentPrims`; `Box3DPointSlot::agent`, set in `readSlot`) gets no body of its own, like a point of an unpacked
  primitive, as Bullet makes none, and an object with one never skips its scan (`Box3DObjectSync::anyAgents`). It is a
  ragdoll agent when its `active_agent` int array has elements (`isRagdollAgent`, `Box3DPointKind::AgentRagdoll`);
  one that is not gets no bodies at all, and its name goes in `Box3DObjectSync::agentsNotRagdoll`.
* `syncAgentBodies` runs after the apply pass of `syncObject`. For each ragdoll agent it takes the first collision layer's
  shape bindings (`GU_AgentLayer::ShapeBinding`, one body per transform that has one) and makes the body once: a hull of
  the shape's geometry (in the transform's own space) through the transform's world matrix M times the transpose of the
  body's rotation R (`splitPackedMatrix`'s), so the hull keeps the matrix's scale (the agent's units), shear and
  mirroring (a Sphere primitive stays round, sized by the matrix's first row), posed at R and the agent primitive's
  own transform, origin at the shape's centre as Bullet puts `pivot_agent` (`shapeCentre`): the point of a lone Tube
  or Sphere primitive (a capsule, a sphere), else the centroid of the convex hull of its points, packed geometry
  unpacked (`geometryCentreOfMass`: a box's centre; a Custom shape's), else, flat, its bounding box centre. The
  centres are found once per agent, with its rest. Its rest (`pivot`, `restRot`, what the arrays and the pose measure
  from) is the rig's at rest: `Box3DAgentRest`, made once per agent by `restOfAgent` from the pose when its
  first bodies are made, or, when the point's arrays describe the pose it has now (a reloaded or rebuilt simulation),
  by moving each transform back by its body's motion since rest (the inverse of `poseAgent`); the bodies then also
  start at `v_agent` / `w_agent`. An agent that stops being a ragdoll loses its rest. Its `BodyProps` are the agent
  point's (`readDynamicProps`),
  with the mass the density times the shape's own volume (the primitives' `calcVolume` summed, so a closed polygon
  mesh's faces add up to its volume, times M's determinant; the hull's when that is not within `kMinVolumeOfHull` to
  `kMaxVolumeOfHull` of it, as for faces that close no volume or wind both ways; for the layer's capsule, a Tube with a
  `tubeCapt` attribute, times `kAgentMassScale`, which is what Bullet's `mass_agent` comes to) spread over the hull.
* A scan in which nothing changed does no per-transform work. `Box3DAgentRest` keeps the rig's parents, the transforms
  with a shape (read again only when the first collision layer or the shape library is another, by address: the
  rest holds both as `layerHold`, `libHold`, so no other can take an address) and the names the agent holds in the
  object's maps. The transforms' world matrices, the shapes'
  geometry and the point's body properties are read only when a body is made or followed (a kinematic one), and the
  agents' records (`Box3DObjectSync::agents`) keep their storage from one scan to the next.
* Bodies are mirror entries of kind `Box3DBodyKind::AgentTransform`, no point (`pointOff` -1) and the id `kAgentIdBase + point id *
  kAgentTransforms + transform` in the object's key space. Each scan stamps them, so they go when their agent does, and
  retypes a body when its `active_agent` element flips. A 0 is a transform that follows the animation: a kinematic
  body (`followAnimation`) driven each scan to where the agent's pose has its shape now
  (`setTargetTransform` over the step), so it moves with the animation's velocity as Bullet's does, the
  ragdoll's joints hang from it, and a body turned dynamic carries on from the animated pose with that velocity; a
  body just turned kinematic drops the velocity it had as a ragdoll (else it would coast on it for a step). Else the
  node's type.
* `writeAgentArrays` (called from `writeResultsBack` on every way out, so also on a frame where nothing moved) writes
  per agent point the arrays Bullet writes, one element per rig transform and zeros where there is no body:
  `pivot_agent` (the body's centre at rest), `trans_agent` (centre now minus that), `orient_agent` (rotation since
  rest: `box3dAbsoluteToRest`), `v_agent`, `w_agent` and `mass_agent`. Move events of agent bodies
  (animated, kinematic ones too) update the mirror's pose there (`collectMovedBodies`, `kAgent`).
* Joints: a constraint network names its anchors `<agent name>/<rig transform>` (the agent primitive's `name`, else
  its point's; `anchor_type` agent) and the solver finds them in `Box3DObjectSync::agentByName`: a transform with a body
  maps to it, one without to the body of its closest ancestor transform that has one (the Agent Constraint Network's
  Cone Twist lines join a body to its parent transform, which may have none). `syncAgentBodies` keeps that map, `agentRest`
  and `agentWithoutBody` between scans and changes an agent's names (`Box3DAgentRest::names`, made once) only for a
  transform whose body changed; an agent it did not update in a scan, or that is gone, gives its names back
  (`releaseAgentNames`). Of two agents with one name the first to register keeps it, and the other tries again
  each scan. `Anchors::resolve` looks there first for a name with a slash. A transform with no
  body on or above it (the rig's root and what hangs from it beside the first body) is in
  `Box3DObjectSync::agentWithoutBody`: a constraint naming it, or any transform of an agent that is not a ragdoll,
  makes no joint (`agentAnchors`, warned once), as Bullet makes none. An agent that left the ragdoll state (its
  arrays still list bodies: `Box3DObjectSync::agentsLeftRagdoll`) drops its constraints without the warning, and so
  does one that left the crowd (its point went: `Box3DObjectSync::agentsGone` on that scan, which each network that
  names it remembers in `Box3DJointNetwork::agentsGone`; an agent of that name coming back resolves again). An agent
  anchor is where
  Bullet has it (`resolveEnds`): its `local_P` through its transform's world matrix at rest (`Box3DAgentRest::world`,
  by name in `Box3DObjectSync::agentRest`), its frame the transform's rotation (`Box3DAgentRest::frames`, the matrix's
  rotation as `splitPackedMatrix` splits it) turned by its `local_orient`; its `P` is not read, and each is read on its own:
  without `local_P` the anchor is at `P`, without `local_orient` its frame is the transform's rotation. Those two are the anchor's place in the
  transform, so an agent end is never given saved local frames (`agentEndA` / `agentEndB` on the entry: not written
  after the step, not used to remake the joint). A mirrored rig transform (the mocap biped's left arm: a negative
  determinant) is that rotation with its z row negated (`Box3DAgentFrame::mirrored`, `AnchorBody::mirrored`), so the
  `local_orient` turn is mirrored to (-x, -y, z, w) and `specFor` negates the z of that end's Cone Twist axes, which
  are in the transform's own space. A ragdoll's first step solves none of its joints, as Bullet's: a joint with
  an end on a body made this step (`Box3DBodyMirror::agentFreshStamp`, not one rebuilt from its arrays) is a Filter
  joint for that step, so the two bodies, which may overlap, do not push apart, and the network is read again on the
  next (`Box3DJointNetwork::retryNextStep`), which makes the real joint. The Cone Twist data
  then maps as for any anchors ([joints-sidefx.md](joints-sidefx.md)), and a Pin
  from a transform to a Static Object is an ordinary Hard line. The two ends of a joint are bodies of one ragdoll, so
  their collisions follow the data's Disable Collisions.
* The pose (after the arrays, in the same write lock, in three parts: `prepareAgentPose` hardens the agent and reads
  its Houdini transforms, the local ones only for an agent with a transform that has no simulated body; `poseAgent` is
  the arithmetic, on the thread pool from `kMinParallelAgents` agents (`minParallelAgents`); `applyAgentPose` writes the point and the
  agent's transforms): a body's transform moves rigidly with it, so a
  simulated body's transform is its rest world matrix (`Box3DAgentRest::world`, in
  `Box3DObjectSync::agentRestWorld`) with its origin put where the body's centre plus the rest offset turned by `orient_agent` lands and its axes
  turned by it. The root body (no simulated ancestor) gives the agent point's `P` / `orient` when nothing above it has
  a body (the Hips) and the point's `bullet_updateagentxform` is not 0 (the Crowd Solver writes 1 for a whole ragdoll,
  0 for a partial one, and Bullet leaves the agent's transform alone at 0): the agent's transform is the one that
  keeps the root's transform where the agent has it, and the point's `orient` is its rotation. Every other simulated body's transform is placed in that space, a transform with
  no simulated body keeps its local transform under its parent (`GU_Agent::setWorldTransforms`), and with no
  simulated body at all nothing is written, so an animated agent keeps its animation. This reproduces Bullet's pose
  exactly from the same arrays (its joints' origins equal the arrays' prediction to 1e-4).
* Warnings: `Warning::AgentNoShapes` (no collision layer, shape library or bound shape) and `Warning::AgentNoBody`
  (a transform whose body could not be made, or an agent whose transforms could not be computed). Both repeat
  every step.
