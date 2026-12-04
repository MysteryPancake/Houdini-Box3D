# Static Objects

[Back to the README](../README.md)

A **Static Object** collides with solved objects through a collision relationship, as with Bullet. Its geometry can be polygons or a height field (a HeightField SOP's `height` layer).

- **Moving it:** set its OBJ Path to follow an animated object (position and rotation only). Use Object Transform also passes scale and shear, but only once.
- **Editing it mid-simulation:** turn on Use Deforming Geometry. Geometry that only moves and turns (a Transform SOP) is followed as a moving object, which is much faster than a changing shape.
- **Pushing things:** an animated polygon Static Object (or an RBD Object with Create Active Object off) pushes what it touches. Height fields and Ground Planes don't push.
- **Particles:** a POP object (points, no polygons) that affects a solved object, for example on the left of a Merge, is a sphere per particle with the radius `pscale` (a point when it has none), moving with it. It pushes and holds up what it touches, one way: the particles feel nothing back, and carry what they hit along at their speed.
- **Ground Plane:** a Ground Plane DOP is a very wide, deep box whose top is at its Position and Rotation, facing up. Its size is the solver's Box Size (x, depth, z, default 1000, 10, 1000). Nothing collides past its edge. Use several for slopes and troughs. Friction and Bounce come from its Physical tab, or from a Box3D Data. A Static Object with its Mode set to Implicit Plane is the same ground, placed by its object's transform.
- **Conveyor belts:** Conveyor Velocity on a Box3D Data attached to it carries what sits on it (needs friction).
