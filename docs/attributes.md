# Point attributes

[Back to the README](../README.md)

All are optional except `P`. A missing one uses the Box3D Data value. Every step the solver writes `P`, `orient`, `v` and `w` back to the moving points. Most can change mid-simulation, but collision shapes are kept once built.

| Attribute | Type | Meaning |
|---|---|---|
| `P` | vector | Position (required) |
| `orient` | quaternion | Rotation. On packed pieces, the rotation since the start, as Bullet |
| `restxform`, `pivot` | matrix / vector | Packed pieces: the transform and position at the start. Set for you |
| `v` / `w` | vector | Linear / angular velocity (radians/s) |
| `id` | int | Stable point id. Without one the solver makes it (from the point numbers, as RBD Bullet Solver does), so deleting points does not change which body is which |
| `active` | int | `0` = static, with `v` / `w` set to zero |
| `animated` | int | With `active = 0`: follows its animation and pushes what it touches. Switched on mid-simulation, the piece jumps to its animation. If animated from the start, making it active launches it with the input's `v` / `w` |
| `enabled` | int | `0` = left out of the simulation |
| `awake` | int | `0` = asleep. Sets the starting state, and is updated as the body sleeps |
| `dead` | int | Nonzero = remove the body. With Reap Dead Points (on by default), the point is deleted too |
| `age` / `life` | float | With Enable Aging: `dead` once `age` passes `life`, so a `life` of 0 dies on the first step. No `life` attribute never dies |
| `active_age` | float | Solver SOP with Add Active Age Attribute: the time the piece has been active, 0 while it is not |
| `rbdbullet_emit` | int | Solver SOP with Emit RBDs: `0` = simulate the piece once instead of adding it again every frame |
| `mass`, `computemass`, `density` | float / int | Mass, or `computemass` = 1 for `density` × volume |
| `computecom` | int | 1 spins a piece about its shape's centre of mass, 0 about its point |
| `inertialtensorstiffness` | float | Scales how hard the body is to spin |
| `friction`, `bounce` | float | Grip and bounciness |
| `rollingresistance` | float | Resistance to rolling, 0 to 1 |
| `tangentvelocity` | vector | Conveyor belt velocity, in the body's own axes |
| `lineardamping`, `angulardamping` | float | Drag on movement and spin |
| `gravityscale` | float | Multiplies gravity. Negative floats upward |
| `enablesleep` | int | `0` = never sleeps |
| `sleepthreshold` | float | Speed below which the body may sleep |
| `ccdthreshold` | float | How far it may move in one step, as a fraction of its thinnest size, before fast-motion collision is used |
| `fastobject` | int | Nonzero = can't pass through other moving bodies |
| `fastrotation` | int | Nonzero = no spin speed limit (round pieces only) |
| `fixedrotation` | int | Nonzero = never turns. It still moves and collides, but keeps its orientation, animated pieces too |
| `contactrecycling` | int | `0` = never recycle this body's contacts |
| `collision_categorybits`, `collision_maskbits`, `collision_groupindex` | int | Collision filtering (below) |
| `bullet_georep` | string | Collision shape (see [Shapes](shapes.md)) |
| `bullet_groupconnected` | int | `1` = one hull per set of connected primitives, `0` = one hull for the piece. Wins over Box3D Data's Hull per Connected |
| `bullet_autofit`, `bullet_primS`, `bullet_radius`, `bullet_length`, `bullet_primT`, `bullet_primR` | various | Hand-set box, sphere or capsule |
| `bullet_georep`, `densityscale` | string / float | Primitive attributes inside a `concave` piece: each named part's own shape and density (see [Shapes](shapes.md)) |
| `friction`, `bounce`, `rollingresistance`, `tangentvelocity`, `collision_*` | various | Primitive attributes inside a `concave` piece: that part's own value in place of the point's |
| `pscale` / `scale` | float / vector | Size of the shape on plain points. On packed pieces, a Box3D Packed Object bakes it into the piece |
| `touchcount`, `touchids`, `touchbegan`, `touchended` | int / int arrays | Written with Add Touch Data on Box3D Data (Solver SOP: list them in Transfer Attributes). `touchids` holds the `id` of every piece the body touches (-1 for what has no point, such as a collision mesh), `touchbegan` and `touchended` those that started or stopped touching this frame, and `touchcount` how many it touches. A pair that touched and separated inside one frame (Substeps) is in both, and so is a pair whose contact was rebuilt, as for a piece with `deforming` on or a changed filter. Touching is Box3D's own, so it starts a hair before bodies meet. `id`s are not told apart between objects |
| `minstickycollisionimpulse`, `maxstickycollisionobjects`, `maxstickycollisionpoints`, `stickycollisionignore` | float / int / int / string | Sticky collisions (Box3D Configure's Sticky Collisions). A piece with a minimum impulse of 0 or more sticks to what it hits when a contact pushes with at least that impulse. Also the most other pieces it sticks to (0: any), the most constraints per pair (default 1) and object name patterns it never sticks to. The constraints are Glue lines added to a constraint network ([Joints](joints.md)) |
| `__pin` | int | Holds the piece where it is, as RBD Bullet Solver's pinning: `1` Glue (keeps its rotation), `2` Hard (eases back to its rest rotation), `3` Soft (snaps back to it). `0` releases it. Needs a unique point `name` and a constraint network ([Joints](joints.md)) |
| `deforming` | int | Nonzero = rebuild the collision shape every step. A packed piece also takes its shape and position from its SOP when they change, which needs a unique `name` |
| `bullet_autofit_valid` | int | `0` = rebuild the collision shape once |
| `force` / `torque` | vector | Applied for one step, then cleared |
| `airresist`, `spinresist` | float | Drag on movement / spin (what POP Drag writes). One step, then cleared, so write them every step |
| `targetv`, `targetw` | vector | The velocity / spin the drag slows the body towards. One step, then cleared |
| `drag`, `dragexp` | float | `drag` multiplies both resists (default 1). `dragexp`: 1 is linear drag, 2 quadratic (default), clamped to 1 to 2 |
| `speedmin`, `speedmax`, `spinmin`, `spinmax` | float | Limits on speed and spin. Below 0 or missing: none. A resting body is never started. Applied after each step, so a body can be a little over its limit within one |
| `accelmax`, `angaccelmax` | float | The most collisions and constraints may change the velocity / spin, per second. Below 0 or missing: none. As in Bullet, only the velocity carried on is limited: a landing piece still stops, but keeps its downward `v` |
| `airdensity`, `wind`, `windlift`, `windmaxspeed` | float / vector / float / float | Box3D's wind. `airdensity` above 0 turns it on: the air's mass per cubic unit, its value for real air given on Box3D Data's Air Density. `wind` is the air's velocity, added to the solver's Ambient Wind. Without `wind`, a body with `windlift` takes `targetv` as the air, so POP Wind gives it lift. `windmaxspeed` caps the air's speed. Box3D Data's Wind folder holds the defaults for `airdensity`, `windlift` and `windmaxspeed` |

**Collision filtering.** Two bodies in the same nonzero `collision_groupindex` always collide if it's positive, never if it's negative. Otherwise they collide when each one's `collision_maskbits` shares a bit with the other's `collision_categorybits`. For example `i@collision_groupindex = -1` for pieces that never hit each other, or `i@collision_categorybits = 2` with `i@collision_maskbits = ~2` for debris that ignores other debris. Static Object colliders use every bit.
