# Things to know

[Back to the README](../README.md)

- Drag and speed limit attributes on glued pieces run as one body (Glue as One Body) act as in Bullet: the chunk takes its pieces' drag averaged by mass, the lowest of their speed caps and the highest of their minimum speeds.
- Box3D's wind (`airdensity`) adds to POP Wind's drag rather than replacing it. Set POP Wind's Air Resistance to 0 to use Box3D's wind alone.
- Bullet's `collisiongroup` and `collisionignore` work on the Box3D Solver SOP, for up to 30 groups, as in Bullet: two pieces collide unless each ignores the other's group. Ignoring a single piece by name is not supported.
- Sticky collisions need a constraint network with Glue data and pieces with a unique point `name`. The pieces stick from the substep they hit in, and the Glue line appears at the end of that frame.
- A `__pin` takes hold one frame after it is set and lets go one frame after it is cleared, as with Bullet. With Overwrite with SOP on, a pinned piece slowly sinks, as in Bullet.
- Glued pieces run as one body (Glue as One Body) share their damping, gravity scale and sleep and CCD settings. Numbers are averaged by mass, and `enablesleep`, `fastobject`, `fastrotation` or `fixedrotation` on any piece applies to all of them.
- Glued pieces that don't run as one body (Glue as One Body off, or a group with a Spring constraint, or a constraint with Collide Connected off to something outside the group) keep their own friction and bounce, and their bonds hold at a much lower Strength than in Bullet.
- Pieces glued to a static or animated piece are held rigid and move with it until the bonds break, as with Bullet. A group glued to two animated pieces, or to an animated and a static one, can bend.
- Active pieces in the same glued group do not collide with each other until their bonds break, as with Bullet.
- Bullet's collision padding and solver settings (ERP, CFM, iterations) are ignored. Use Substeps and the contact settings instead. Substeps 1 at 24 fps gives soft contacts. Use 3 or more for strong glue, which breaks more easily than in Bullet at the default of 2.
- `bullet_want_deactivate`, `bullet_sleeping`, `bullet_ignore` and `min_activation_impulse` are not read. Use `enablesleep`, `awake` and `enabled` instead.
- Points sharing a `name` are separate bodies, as with Bullet.
- Sleeping a body also sleeps the bodies touching it.
- Solve On Creation Frame works as with Bullet: off, a new object starts moving one frame after it appears.
- As with Bullet, a Box3D Packed Object bakes `orient`, `pscale` and `scale` into the pieces when its object is created. A negative `pscale` or `scale` mirrors a piece along each negative axis, where Bullet mirrors all three axes or none. Constraint anchors are scaled with their pieces, so draw them on the unscaled ones. The Box3D Solver SOP's World Scale simulates the scene scaled, for pieces far from 1 unit. Joint settings and PRESOLVE forces are scaled with it, so enter real values.
- Packed pieces brought in without a packed object (a plain SOP Geometry DOP) read `orient` as the turn since rest, as with Bullet. Constraint anchors drawn on pieces with a non-zero `orient` are then turned by it, so use a Box3D or RBD Packed Object, which resets the rest.
- Show Collision Shapes and Show Contact Points are in Guide Options on the solver (turn on Show Guide too; Show Contact Points needs Export Contact Points on the Visualization tab). On the Box3D Solver SOP they are Show Collision Shape and Show Contact Points in Visualization.
- Show Contact Points on the Box3D Solver SOP's Visualization tab draws every contact point, with its `N`, `separation` and `impulse`. Red points pushed, yellow ones are only close.
- The Box3D Solver SOP's Ground Collision makes a Ground Box, a very wide and deep box (Position, Rotation, Size), or a Height Field ground (with Use Deforming Geometry). Friction, Bounce, Rolling Resistance and Conveyor Velocity are under Physical. Show Ground on the Visualization tab draws it, solid or wireframe.
- An unpacked collider that turns or scales during the simulation needs Collision Type Deforming on the Box3D Solver SOP. Animated keeps its first shape, as with Bullet.
- The Box3D Solver SOP's Advanced tab sets each constraint type's values, under Constraints.
- A constraint line that names a piece of the Collision input holds on the Box3D Solver SOP, and its Break Thresholds read it. Bullet ignores such a line.
- A constraint anchored to the world can be animated: its piece is carried along smoothly at the anchor's speed. Bullet drags it behind instead.
- Break Thresholds on the Box3D Solver SOP's Constraints tab break constraints past an `angle`, `distance`, `force`, `impact` or `torque`, or at a chosen frame, as in RBD Bullet Solver, for the constraints in each entry's Group. Only SideFX Glue has an `impact`. A Glue's `force` is its joint's, which is about twice Bullet's, and a Hard constraint reads a force only in Box3D. Plastic flow and the VEX snippet are not there.
- On the Box3D Solver SOP, Collide As Static Object makes the Collision input one static mesh, or a height field. It uses the Material settings.
- On the Box3D Solver SOP, Override Attributes from SOP (Properties tab) copies the listed attributes (active, animated, deforming and `__pin` by default) from the pieces every step, so changes to them reach the simulation. It costs time, so it is off by default.
- Positions are simulated in double precision. For scenes far from the origin, give the pieces' `P` 64-bit precision (Attribute Cast) to keep it, and use the Box3D Packed Object or the Box3D Solver SOP, not RBD Packed Object, which rounds P to float.
