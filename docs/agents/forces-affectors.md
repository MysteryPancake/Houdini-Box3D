# Forces

External forces (Force DOPs, point `force` / `torque`). Static Object colliders: [static-colliders.md](static-colliders.md).
Index and rules: [CLAUDE.md](../../CLAUDE.md).

## External forces (`applyExternalForces`)

Runs after `syncFromGeometry` and the last cancel check, before the step, when `useforces` is on. Same lookup as
Houdini's `SIM_SolverHair`: `obj->forEachConstSubData(collector, SIM_DataFilterByType("SIM_Force"), SIM_FORCES_DATANAME,
SIM_DataFilterNone())` with a `SIM_EachDataCallback` (`ForceCollector`) that casts each sub-data to `SIM_Force`.

Only objects with force DOPs or non-zero point forces are visited, and only their own bodies
(`Box3DObjectSync::bodies`, rebuilt by each full scan and kept while the object is skipped): skip bodies that are not
`dynamic()`, are not `props.enabled`, or are asleep while `forceswake` is off. For each remaining body one
`bodyStateByHandle` call reads awake, mass, world centre of mass and `v` / `w` (it replaces four separate calls; with
only point forces and no Force DOP just `isAwakeByHandle` is read, and only when `forceswake` is off). Mass, centre of
mass and velocities go into `SIM_Force::getForce(object, pos, vel, angvel, mass, force, torque)` for every force on
the object, summed, and the sum goes in through `applyForceByHandle` (`b3Body_ApplyForceToCenter` +
`b3Body_ApplyTorque`).

* Box3D adds `invMass * force` and `invInertiaWorld * torque` in every substep's velocity integration
  (`b3IntegrateVelocitiesTask`) and zeroes both when the step finishes, so they are per-step: never carry them over, and
  a rebuilt world has none. `Box3DWorld` does not track them.
* Box3D ignores a force on a body that is not in the awake set. `wake = false` (the default) therefore skips sleeping
  bodies, which is what keeps gravity-like forces from holding resting bodies awake; `forceswake` passes `wake = true`.
* Non-finite sums are skipped and counted (`ForceStats::nonFinite`, one node warning). `applyForceByHandle` also
  sanitizes (`finiteVec3`) because Box3D asserts on non-finite vectors.
* Substeps (the solver's, whole Box3D steps) apply the forces again before each step, so a force is evaluated once per
  step. The point `force` / `torque` the first step read and cleared are applied again in the others
  (`PointForceCarry`), so the frame's force acts in every step. What stays constant is Box3D's own Constraint
  Iterations inside a step (`subStepCount`): no hook runs between them.
* An object with only point forces (no Force DOP, drag, wind, compound or acceleration limit on the solver, `wake`
  off) from `kMinParallelForces` bodies goes through `applyPointForcesParallel` instead: one pass on the pool where
  each body finds its point force, checks it is awake and enabled and adds the force to Box3D
  (`b3Body_ApplyForceToCenter` / `b3Body_ApplyTorque` with `wake` off write only the body's own sim, so bodies are
  independent). A force that ended wakes its body in a serial pass before it, as that changes Box3D and
  can wake the sleeping bodies it touches. Applying Forces takes 0.40 ms a frame on the 3888-box pile
  (`bench.py forces:n=3888,pops=force`).
* Evaluation (`applyToObjectBodies`) is three phases per object: read each body's state (serial, it reads Box3D),
  evaluate the forces, apply the sums. The apply is one pass per body that checks the sums and calls Box3D; with no
  compound piece (its force goes to its compound, which pieces share) and no acceleration limit (`noteAccelForce`)
  it runs on the pool from `kMinParallelForces` bodies when `wake` is off (a wake moves bodies between Box3D's
  sets), else a serial first pass does that bookkeeping and the Box3D calls follow, on the pool when no piece is
  involved. Bodies are found in `os.bodies` in point order, so `PointForceCursor` walks the sorted point forces along
  with them rather than searching for each. From `kMinParallelForces` bodies, the forces whose
  `SIM_ForceResolver` reports `threadsafe()` are evaluated on the TBB pool (`evaluateResolvers`: each range of 64
  bodies takes its own `copy()` of the resolvers, as the header asks) when sampled at a point, or over a circle or
  sphere that the resolver's point call gives (`resolvedSampling`, below). Everything else stays serial: another
  force's circle or sphere, and a custom Force DOP, whose generic resolver is not thread-safe. Below the threshold all
  forces are serial. A debug build logs each force's verdict when
  it splits them (`force <type>: ... parallel` / `serial`), which `force_dops_threadsafe` reads
  (`BOX3DDOP_MIN_PARALLEL_FORCES` lowers the count). In Houdini 22.0.508 Gravity, Drag, Fan, Impulse, Point, Reference
  Frame and Uniform go to the pool at a point, Magnet, Vex and Vortex do not (resolver not thread-safe), Buoyancy and
  Field are not sampled at a point.
* Circle and Sphere on the pool (`resolvedSampling`, matched by exact data type): `SIM_ForceUniform` and
  `SIM_ForcePoint` keep `SIM_Force`'s default, the point force and torque times the circle's area or the sphere's
  volume (their headers say so), so the resolver's point sample is scaled (`scaleToSampling`, the same radius as
  `sampleForce`); `SIM_ForceGravity` ignores the shape, so its circle and sphere are its point. The body extents are
  read serially first (`readExtent`). `force_dops_sampled_parallel` checks the two paths give the same v and w; the
  other forces' circles stay serial ([todo.md](todo.md)). On the 3468-box pile (`bench.py
  pile:n=3468,frames=80,uniform=circle`, 2026-12-04) Applying Forces during the fall is 1.2 ms a frame on the pool
  for Circle and Sphere, against 2.7 and 2.2 through `SIM_Force`'s own calls and 0.8 to 1.0 at a point.
* Gravity Force DOP + the solver's `gravity` add up (both are applied). `gravityscale` only scales the solver's gravity.
* Sampling: each force is sampled as its own Sample Mode asks (`SIM_Force::getOptimalForceSampling`, a point unless
  the Force DOP is set otherwise). Sphere: `getForceOnSphere` with the radius of a sphere of the same volume as the
  body's bounding box. Circle: the force's direction comes from a point sample, then `getForceOnCircle` with the
  radius of a circle of the same area as the box seen along that direction. The box is `Box3DWorld::extentByHandle`
  (world axes, so a turned body counts larger; read only when a force asks). A body with no shapes falls back to the
  point sample. Not used: `getPointForces`. RBD Bullet Solver ignores Sample Mode and samples every force at a point,
  so a force set to Circle or Sphere is stronger here than in Bullet (`bullet_force_sampling`).
* `useforces` / `forceswake` are plain options read each step; nothing is stored in the world, so they need no rebuild.

## Force and torque point attributes

`applyExternalForces` also reads per-point `force` / `torque` (V3) attributes from each object's geometry into a short
list of the non-zero ones (times the solver's World Scale, and its square for the torque), sorted by offset (a parallel read keeps each range's list in order and joins the lists by
their first offset), adds them to the Force DOP result for
the same body, applies the sum, then zeroes the ones it read (a write lock, followed by `noteOwnWrite`, so the next
sync does not see the clear as an external edit). Zeroing is needed because nothing else clears `force` without a POP
Solver. The POP Force node must run before this solver. The attributes' data ids right after the clear (or after a
read found them all zero) are kept in `Box3DObjectSync::forceId / torqueId`; while they are unchanged nothing new was
written and the read is skipped.

A body that got a point force last step (`Box3DBodyMirror::pointForced`) and gets none now is woken once: a sleeping
body's joints read as they were, so it would keep what it read under the force. An object with such a body is visited
even when it has no forces (`Box3DObjectSync::pointForcedAny`). Not covered: a Force DOP that ends (a sleeping body is
not evaluated, so its end is not seen) and pieces of a compound.
