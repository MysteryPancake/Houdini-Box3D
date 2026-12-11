# Drag, speed limits and wind

The POP-style drag, speed limit and acceleration limit point attributes RBD Bullet Solver reads, Box3D's own wind, and
how a Glue as One Body compound takes them. The other per-attribute features: [body-features.md](body-features.md).
Index and rules: [CLAUDE.md](../../CLAUDE.md).

* **Drag and speed limits** (`airresist`, `spinresist`, `drag`, `dragexp`, `targetv`, `targetw`, `speedmin`,
  `speedmax`, `spinmin`, `spinmax`; `Box3DMotion.cpp`, maths in `core/Box3DMotionMath.h`): what RBD Bullet Solver reads
  from POP-style attributes (`SIM_BulletRigidBody::applyDrag` / `clampSpeed`). `refreshMotion` reads them once a frame, when
  their data ids or the point count change, into `Box3DObjectSync::motion` (the points with any, by offset; not
  prop markers, since a POP node may write them every step). Drag goes in `applyToObjectBodies` (`addDrag`), last, on
  the sum of the Force DOPs and point forces, so it needs Use Force DOPs: applied implicitly as Bullet does by default
  (the velocity the body would have after the step, with gravity, is slowed by `applyImplicitDrag`, and the force that
  gives the change is the drag; spin works on the world inertia, `Box3DWorld::inertiaWorldByHandle`). Every Box3D step
  of a frame applies it, so the result depends on Substeps as Bullet's does on its own. `airresist`, `spinresist`,
  `targetv` and `targetw` are inputs for one step: `clearMotionInputs` zeroes them after the frame, as Bullet's
  `clearForces`. The limits clamp the move events after every Box3D step (`applySpeedLimits`) and the body, so a body
  gains up to a step's gravity over its limit within the step. RBD Objects get none, as in Bullet. A Glue as One Body
  compound takes its pieces' combined, as Bullet's glue cluster (`refreshCompoundMotion`, each frame: drag, exponent
  and targets weighted by mass, the largest minimum, the smallest maximum), its drag applied after the force pass on
  the forces its pieces put on it (`applyCompoundDrag`), its limits on its body's move events; its pieces take none of
  their own. `accelmax` / `angaccelmax` limit the change a step's constraints make (`applyAccelLimits`, after the step,
  before the speed limits; `clampConstraintChange`): Box3D has no separate constraint change, so it is the velocity
  after the step less what the one before it (`beginAccelLimits`) would be with only gravity, the forces the force
  pass put on the body (`noteAccelForce`) and Box3D's damping over the step's solver substeps (`undisturbedVelocity`),
  shortened to the limit times the step; only the velocity carried on changes, as Bullet's. Joints are limited as
  contacts are, and a compound takes its pieces' smallest limit, as Bullet's chunk. Under the Solver SOP's World
  Scale the attributes stay in the scene's units, whoever writes them (a POP each step too), and `readMotion` reads
  them through the Box3D Solver's World Scale parameter (`Box3DSharedState::worldScale`, set from the asset's by
  `scale_solver`; part of `motionSignature`): `airresist` times scale^(1 - `dragexp`) (the drag's deceleration is
  `airresist` x speed^`dragexp`, so a speed the scale times larger takes that much less), `targetv`, the speed limits
  and `accelmax` times the scale (a limit off at -1 stays off), and `spinresist`, the spin limits and `targetw` as they
  are, since a spin is not scaled. Tests `bullet_drag_limits`, `bullet_glue_drag_limits`, `bullet_accel_limits`,
  `glue_break_motion_limits` (the frame a bond breaks),
  `solver_sop_speed_limit_bullet`, `solver_sop_pop_drag_bullet`, `solver_sop_world_scale_speed_limit`,
  `solver_sop_world_scale_drag`, `core_motion`.
* **Wind** (`wind`, `windlift`, `airdensity`, `windmaxspeed`; Box3D Data's Wind folder for points without the last
  three; the solver's `ambientwind`): Box3D's own wind, not a Bullet feature, through the fork's `b3Shape_ComputeWind`
  (`Box3DWorld::computeWindByHandle`, [core.md](core.md)). `refreshMotion` reads it with the drag into `MotionParams`;
  the attributes persist (`clearMotionInputs` leaves them) and Box3D Data's values are part of the signature. The air
  is `Box3DSharedState::ambientWind` (set each frame) plus `wind`; with no `wind` attribute a point with lift takes
  `targetv` (POP Wind's), and one without lift none, so POP Wind's own drag is not counted twice. `addWind` adds it to
  the job's force in `applyToObjectBodies`, after the Force DOPs and before the drag (which sees it as a force), on the
  TBB pool from `kMinParallelForces` bodies (it only reads the world); it is applied as a Force DOP's is, so it needs
  Use Force DOPs and wakes bodies only with `forceswake`. Box3D's own drag argument stays 1, every sample's value. A
  Glue as One Body compound: `refreshCompoundMotion` weights the density by every piece's mass (pieces without wind
  thin it) and the rest by the mass of the pieces with wind; `applyCompoundWind` applies it on the compound's own
  shapes before `applyCompoundDrag`, counted in `pieceForce`. RBD Objects get none. Under the Solver SOP's World
  Scale `readMotion` reads `airdensity` (and Box3D Data's, `windDefaults`) divided by the scale's cube and `wind` and
  `windmaxspeed` (Box3D Data's too) times the scale; Ambient Wind is scaled by the asset. Tests `wind_force`,
  `wind_lift_targetv`, `wind_glue_compound`, `solver_sop_world_scale_wind`, core `wind`.
