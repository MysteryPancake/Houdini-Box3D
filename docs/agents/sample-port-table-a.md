# Box3D samples: verdicts, Benchmark to Ghost

One row per registered sample: **built** (ported: `make_examples.py` builds it), **now** (portable
as the plugin is), **work** (portable with the workaround named), **no** (not portable, and why). The plan: [sample-port-plan.md](sample-port-plan.md); the helpers named here that are still to write: [todo.md](todo.md). The
rest of the samples: [sample-port-table-b.md](sample-port-table-b.md). "Readout dropped" means the sample also draws
numbers the port does not reproduce.

## Benchmark (`sample_benchmark.cpp`, `shared/benchmarks.c`)

| Sample | Verdict | What it uses / why |
|---|---|---|
| Large Pyramid | built | Box pyramid on a ground box, no sleeping |
| Wide Pyramid | built | Stepped pyramid of boxes |
| Many Pyramids | built | A field of small pyramids, no sleeping |
| Rain | built | `Humans` ragdolls dropped in groups onto a grid and torus floor, every group in the scene from the start and enabled at its frame (`enabled`, `born`), the oldest column removed when it is replaced (`dead`, `dies`): `step_script`; the joints looped in VEX (`Humans.lines_vex`) |
| Large World (first) | no | Compiled out (`#if 0`) |
| Joint Grid | built | Spheres joined in a grid by spherical joints (`network_sop` VEX) |
| Falling Boxes | built | Box hulls falling on a ground box |
| Candy Cups | built | A tapered Tube SOP hull with PolyFill caps (`Bodies.cup`), many copies |
| Explosion | built | `b3World_Explode` on hull cylinders over a walled grid mesh, the Explode button before the first frame: starting `v` / `w` (`Bodies.explode`, its `explosionScale` 2 the Shape Scale) |
| Height Field | no | Ray and shape casts over a height field; nothing moves |
| Falling Trees | built | 50 trees of 22 cylinder hulls each (`Bodies.parts`) toppling onto a wave mesh, their `v` from the hulls' centre of mass; the Height Field checkbox and finer grids dropped |
| Mesh Drop | built | Boxes on a static wave mesh, starting velocities from `rand` |
| Village | built | `CreateVillage`: one baked compound of the tiles, capsule and sphere props on a turned static body (`polygons(turn=)`) with the 36 wave patches as separate static meshes, 4900 spheres, capsules and cubes dropped from 2 to 6 m, every 20th shot down at 80 m/s; the cast curtain (queries) dropped |
| Sensor | no | Sensor shapes and events, custom filter callback |
| Washer | built | Kinematic drum of 40 hulls spun at a constant rate: an animated `concave` piece |
| Large World | built | Static floor boxes, a sphere dropped every few steps: the debug build's sizes (`STATIC_FLOOR_*` in `benchmark.py`), spheres emitted (`emit`) |
| Hull | no | Hull build timing, no simulation |
| Chains | built | Capsule chains (spherical joints, springs, friction motors) on a wave mesh; Box3D's wind on the last link (`airdensity`, `windlift`, `windmaxspeed`), its noise a step script writing `wind` (`wind_step`) |
| Destruction | built | A 20 x 20 x 20 box grid, half its cells empty (`rand`), exploded as made (`Bodies.explode`) and replaced every 140 steps: Emit RBDs and `life` (Enable Aging) |
| Junkyard | built | Kinematic cylinder pushed round a circle (`SetTargetTransform`) through 10584 rocks (`rock_points`): an animated stream |
| Convex Pile | built | Hulls of 32 random points (`complex_hull_points`) |
| Spinner | built | Inward cylinder mesh, paddle on a revolute motor to the mesh's body |
| Sleep | built | Ten pyramids, the first asleep one woken each step: `step_script` writing `awake` where the sample makes and destroys a filter joint (a pyramid sleeps a step sooner each round) |
| SAT vs GJK | no | Only with `BOX3D_INTERNAL_BENCHMARKS`; collision timing, no simulation |

## Bodies (`sample_bodies.cpp`)

| Sample | Verdict | What it uses / why |
|---|---|---|
| Body Type | built | Jointed platform and bodies whose type (`Bodies.menu`) and `enabled` are set before the run; kinematic is an animated stream, the platform's bounce path worked out in VEX |
| Spinning Book | built | Boxes spun about each axis, no gravity (`w`, `gravityscale`) |
| Gyroscopic Torque | built | Cylinder plus box in one body (`Bodies.parts`) |
| Gyroscopic Precession | built | Spinning tops (one hull), `fastrotation`, rolling resistance; readout dropped |
| Spinning Capsule | built | Spinning capsule; Near-Sphere Tolerance; readout dropped |
| Weeble | built | Custom mass data (low centre): `computecom` 0 with the point at the centre; starts at Teleport's pose (Start menu), Explode dropped |
| Disable | built | Welded capsule chain from a kinematic link, an impulse every step (`step_script` writing `force`), `enabled` toggles |
| Cast | no | Body ray, shape and mover casts |
| Kinematic | built | Kinematic box on a path after a delay (`SetTargetTransform`): an animated stream |
| Fixed Rotation | built | A capsule pushed out of a static post without turning (`fixedrotation`), no gravity |
| Class Ring | built | 24 capsule pieces (`capsule` VEX) and a sphere gem at twice the density on one body (`bullet_georep`, `densityscale`); Substeps 16 and Constraint Iterations 8 as its 960 Hz, `fastrotation` |
| Offset Kinematic | built | Kinematic box spinning about an offset centre: an animated stream with the point at the centre |

## Character (`sample_character.cpp`)

| Sample | Verdict | What it uses / why |
|---|---|---|
| CapsulePlane | no | Mover plane solver (`b3World_CollideMover`, `b3SolvePlanes`) |
| MoverOverlap | no | Mover overlap queries |
| Geometric Mover | no | Keyboard character mover |
| Dynamic Mover | no | Keyboard character mover with sensors |
| Rigid Body | no | Keyboard-driven rigid body character, ray and shape casts |

## Collision (`sample_collision.cpp`)

All **no**: they show queries or narrow-phase tools, not a simulation.

| Sample | Why |
|---|---|
| Ray Curtain | Ray casts against moving shapes |
| Cast World | World ray and shape casts |
| Mesh Scale | Casts against a scaled mesh |
| Shape Cast | Shape casts |
| Overlap World | Overlap queries |
| Long Ray Cast | Long ray casts |
| Initial Overlap | Shape cast from inside a mesh |
| Shape Cast Debug | `b3ShapeCast` |
| Encroach Cast | `b3ShapeCast` |
| Distance Debug | `b3ShapeDistance` |
| Shape Distance | `b3ShapeDistance` |
| Time of Impact | `b3TimeOfImpact` |
| Capsule Cast Ray | Body ray cast |
| Hull 2D | 2D hull simplification |

## Compound (`sample_compound.cpp`)

| Sample | Verdict | What it uses / why |
|---|---|---|
| Simple | built | A baked compound of one offset box hull (`compound` body, `baked_compound`); Contact Recycle Distance 0 |
| Spheres | built | A baked compound of spheres: a Sphere primitive per piece of one `compound` body; the app's Shift-click balls (`launcher`) |
| Hulls | built | A baked compound of turned box hulls: a hull per piece of one `compound` body; the app's Shift-click balls (`launcher`) |
| Tile Floor | built | A baked compound of 2500 tiles: a box hull per piece of one `compound` body, a ball dropped on them |
| Mesh Tile | built | Compound of box meshes: separate static `concave` bodies (the solver's compound has no mesh children); the app's Shift-click balls (`launcher`) |
| Village | no | Keyboard character mover and compound queries |

## Continuous (`sample_continuous.cpp`)

| Sample | Verdict | What it uses / why |
|---|---|---|
| Thin Wall | built | Fast sphere, capsule and box against a thin wall (`v`, `w`) |
| Bounce House | built | Ball bouncing inside four static walls (hulls of one body: four static boxes), `bounce`, no gravity |
| Spinning Stick | built | Fast spinning stick, its spin a random vector (`rand`) |
| Bullet vs Stack | built | A `fastobject` sphere fired into a stack by key: emitted at a frame with its `v` (`emit`) |
| Needle Mesh | built | A thin plate thrown onto four needle meshes (open cones) |
| Mesh Drop | built | `mesh_drop.c`'s 1024 bodies on a walled wave mesh: one generation, a fixed seed (`rand`), the Shape menu; readouts dropped |
| Rough Mesh Drop | built | Same, rough mesh |
| Hump Mesh | built | A thin plate thrown onto the ridge of a custom mesh |
| Is Fast | built | Long boxes spinning in the air under the fast-body test (its capsule option is off) |
| Stall | built | A rock (`hull_points`) fired into a dense torus mesh, `fastobject`; Launch as one every second (`emit`) |
| Safety Factor | built | `ccdthreshold`; readout dropped |

## Determinism (`sample_determinism.cpp`, `shared/determinism.c`)

| Sample | Verdict | What it uses / why |
|---|---|---|
| Falling Ragdolls | built | `Humans` groups on grid and torus meshes; the hash check dropped |
| Wave Pile | built | Spheres, capsules, boxes and rocks (`rock_points`) on a wave height field (`height_field`), jitter and rotations from `rand`; the hash check dropped |
| Query Spawn | no | Spawn points come from world queries during the run |
| Mesh Drop | built | `stability.c`'s thin boxes on a wave mesh (`thin_box_drop`, as Benchmark's); the hash check dropped |

## Events (`sample_events.cpp`)

| Sample | Verdict | What it uses / why |
|---|---|---|
| Sensor Visit | no | Sensor events destroy what enters |
| Hit | built | A welded tower of capsule parts (`capsule_shape`); hit events as Impacts (Add Impact Data, Impact Min Speed 1), the first 32 records kept by a Solver SOP (`_hit_markers`) |
| Move | built | A pole spun about its foot; move events as its colour by the written-back `awake`, a SOP Solver after the Box3D Solver (`_after_step`) |
| Joint | built | Distance, prismatic, revolute and weld joints with Break Force / Torque (Breakable); motor and wheel compiled out |
| Contact | no | Keyboard player absorbing bodies on contact begin events |
| Persistent Contact | built | A ball rolling over a grid mesh, its one contact's points and impulses drawn (`contact_points`, Scale by Impulse); the begin / end events that pick the contact not needed |
| Sensor Hits | no | Sensors on moving bodies |

## Geometry (`sample_geometry.cpp`)

All **no**: hull building and mass properties drawn, no simulation (Box Hull, Hull, Hull Reduction, Hull Transform,
Capsule Mass).

## Ghost (`sample_ghost.cpp`, `shared/ghost_collisions.c`)

All **built**: the probes cross custom meshes (VEX) as in Box3D, the Probe combo and sliders on the Sample tab
(`ghost.py`'s `probe`), one run each, and every contact point drawn (`contact_points`: Show Contact Points,
[solver-sop-io.md](solver-sop-io.md)), where a ghost shows as a leaning normal. The ghost-manifold counts, energy readouts and the
probes' relaunches are not reproduced.

| Sample | What it uses |
|---|---|
| Crest Ladder | A probe sliding over nine crest angles of a grid mesh |
| Hub Peak | A probe across a fan apex (peak, pit or saddle); the Heading menu picks one of the eight runs |
| Saddle Vertex | A probe dropped once on a ridge and gully fan's hub |
| Diagonal Roll | A sphere rolling 50 m through grid vertices over gentle crests |
| Fine Mesh Load | A box and a capsule sliding over a fine flat mesh, or a pile of 4096 boxes on a wavy one (the Mode menu); timings dropped, run once |
| Scenarios | `ghost_collisions.c`'s nine grounds in one scene (the Scene and Body menus; Internal's larger bodies a second set of streams in the Body switch); Mirror, Height Field and Speculative dropped |
| Conveyor Circuit | The generated track as one static mesh whose pieces carry the belt materials (`friction`, `tangentvelocity`); bodies by Emit RBDs; Box3D's recycling of fallen bodies dropped |
