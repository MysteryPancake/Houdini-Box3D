# Joints

[Back to the README](../README.md)

Joints use Houdini's **Constraint Network** DOP: wire Box3D Constraint Relationship nodes into its second input. Each two-point line is one joint:

- `constraint_name` names a relationship's Data Name (by default its type: `Weld`, `Revolute`, ...).
- Each end's `name` picks a piece (empty = the world). Its `P` and `orient` set where the joint is and which way its axes point, on the pieces as they were at the start (like Bullet).
- Weld's Hold Separation keeps the pieces as far apart as they start, for anchors at the pieces' centres (Connect Adjacent Pieces). Off, the weld pulls the anchors together.
- **Motion Lock** holds a piece to a point, line or plane of its first anchor's frame, and can keep it from tilting. It replaces Box3D's per-body axis locks.
- **Write Compound IDs** (Forces tab, Glue folder, off by default) writes `compound_id` on the points of glued pieces that move as one body: the lowest point number in the group (-1: not in one). A static or animated piece holding the group shows -1.

## Constraint attributes

What the solver reads from the constraint network and writes back onto it.

| Attribute | Class | What it does |
|---|---|---|
| `constraint_name` | primitive | The relationship node whose settings the joint uses, by Data Name |
| `name`, `P`, `orient` | point | The piece each end holds (empty: the world), and where the joint is and which way its axes point at the start |
| `anchor_id`, `anchor_type` | point | Puts the end on that point of the piece's own geometry instead of at `P`. `anchor_type` `vertex` (or 1) reads it as a vertex. -1: use `P` |
| Any node parameter (`stiffness`, `target_angle`, ...) | primitive | That joint's own value. Floats multiply the node's value, others replace it. With the node's Attributes Replace Values on, floats are the value (angles in degrees) |
| `next_constraint_name`, `next_<parameter>` | primitive | A joint that breaks switches to this node and takes these values instead of breaking |
| `constraint_type` | primitive | SideFX constraints only: `position`, `rotation` or `all`, as in Bullet |
| `propagate_iteration` | detail | SideFX Glue: the propagation rounds for bonds whose count is negative |
| `force`, `torque`, `distance`, `angle` | primitive | Written each step. `angle` is in radians, the pieces' rotation relative to each other since the start. As in Bullet, `torque` is the force's moment about the first piece's centre, and on the Box3D Solver SOP's Constraints output `distance` is how far past `restlength` the anchors are |
| `broken` | primitive group | Written: the joints that broke (with Breakable, past their Break Force or Torque, or Glue past its Strength) |
| `impact` | primitive | Written, SideFX Glue: the impulse the bond's hits have built up, fading over time |
| `stickycollisions`, `newstickycollisions` | primitive group | Written by sticky collisions: all their Glue lines, and those made this frame |
| `collision_depth`, `collision_impulse`, `collision_pos`, `collision_normal` | primitive | Written on a sticky collision's line: the contact's depth, impulse, position and normal. The normal points from the line's first point toward its second. `strength` is -1, so it never breaks |
| `age` | primitive | Written with the solver's Enable Aging: grows by the time step |
| `current_P`, `current_orient`, `local_P`, `local_orient` | point | Written: where each end is now, in the world and on its piece |
| `auto_restlength` | primitive | Written: the length a distance joint with a negative Rest Length started at |

- A setting is read again every frame. Animate one in the network's SOPs (a wrangle using `@Frame`) to change a joint as it runs.
- A float of -3.4e38 or a toggle of -1 means not set: the node's value is kept. **Box3D Constraint Properties** writes these for the lines it does not edit. It can also scale a number by an attribute of the constraint or of the pieces at its two ends (a setting's Scaling and Attribute, Geometry Attribute Transfer).
