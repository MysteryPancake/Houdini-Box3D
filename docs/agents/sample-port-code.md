# Box3D sample ports: the code

The modules and helpers that build the sample ports. The plan, output layout and how a port is checked:
[sample-port-plan.md](sample-port-plan.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

* `tools/examples/scene_kit.py`: the helpers `make_examples.py` and the samples share (`Pieces`, `mk`, `network_sop`,
  `build_dops`, `tidy`, ...).
* `tools/examples/box3d_samples/`: one module per Box3D source file (`stacking.py` for `sample_stacking.cpp`), one builder
  per sample, registered by `@sample(category, name, source, frames)` in `common.py` (`SAMPLES`, keyed
  `category/sample`). `__init__.py` imports the modules. Not-portable samples get no builder; the tables are their record.
* `box3d_samples/common.py`:
  * `start_scene` (`FPS`, Box3D's step rate) and `box3d_world(solver)`, applied by `finish`: Box3D's sample settings
    where the solver's own differ (`BOX3D_SOLVER`): one Box3D step per frame, so a sample's step counts are frame
    numbers; `b3DefaultWorldDef`'s gravity and contact tuning; friction mixing
    geometric mean and bounce mixing maximum (Box3D's default callbacks); Bounding Box Inertia off.
  * `Bodies`: the geometry object of a sample's bodies. Shapes in Box3D's terms: `box(hx, hy, hz)` (half extents),
    `sphere(r)` (a Sphere primitive, a true sphere), `capsule(h, r)` (along y, a polymesh sphere whose halves two
    Transform SOPs move apart; VEX `along_x` turns it to Box3D's x; set by hand with `bullet_autofit` 0, as AutoFit can
    tilt it), `cylinder(height, radius, y_offset, sides)` (a capped Tube SOP: `b3CreateCylinder`'s points at exact
    angles, where Box3D's approximate sines are within 0.1 degrees; collided as their hull),
    `shifted(shape, offset, rotate)` (a shape off its body's origin: `b3MakeOffsetBoxHull`, a capsule along z). `stream`
    copies a shape onto the bodies its VEX makes (`body(p, q)`, `static_body(p, q)`), each packed with its pivot at the
    point, so the point is Box3D's body origin; `polygons` packs per-name polygons into hull bodies (`points` adds a
    body's points, `face` a polygon on their numbers; `prism`, `hull_points`: `b3CreateHull` of a point set;
    `capsule(name, a, c, r)`: a capsule's polygons that fit back exactly as a `bullet_georep` capsule); `mesh`
    makes static `concave` bodies from a list of SOPs, or from VEX with `MESH_FUNCTIONS` (`tri` in Box3D's winding,
    `welded` for a triangle soup). The SOPs come from `src/mesh.c`'s builders made of Houdini's own nodes:
    `grid_mesh` and `wave_mesh` (a triangulated Grid SOP, its cells split along the diagonal Box3D uses; the wave's
    heights a wrangle with Box3D's sines), `box_mesh` (a Box SOP through Divide; `inward` reversed, for
    `b3CreateHollowBoxMesh`), `torus_mesh` (a Torus SOP), and the samples' own `drum_mesh` (Tube and PolyFill) and
    `cone_mesh` (a Tube with no top radius, fused at the tip). Each takes the body's `scale`, `turn` (axis and angle,
    as `b3MakeQuatFromAxisAngle` turns, about x, y or z) and `offset`, and ends in a Name SOP that names it as one body
    and shows its Box3D call as the node's comment. Faces share their points: a mesh's triangles share vertices and
    edges as Box3D's do, and a hull's faces are one connected piece (the Box3D Solver SOP re-assembles separate faces
    into a body of many hulls).
    `ground(extent)` is `AddGroundBox`. Every point carries `BOX3D_MATERIAL` (Box3D's shape material defaults) and the
    sample's own attributes with their defaults, so no stream is filled in with 0 by the Merge; a stream's defaults
    must be among them.
  * VEX `cossin` and `axis_angle` are `b3ComputeCosSin` and `b3MakeQuatFromAxisAngle`, approximation included (40
    degrees comes out as 40.149): with exact angles bodies start in other places than Box3D's (Inclined Plane's boxes
    2 cm higher, enough to tumble the one that holds in Box3D).
  * `finish`: the network (`motion_locks` for `Sample::LockMotion`), the DOP network, `box3d_world`, the notes. With
    `emit=True` a Box3D Solver SOP with Emit RBDs replaces the DOP network, for samples that make bodies during the
    run: bodies whose `rbdbullet_emit` is `Every(n)` (1 on frames 1, 1 + n, ...) are made again then, the rest once.
    `statics`: Static Objects merged in, such as `height_field` (a HeightField SOP placed as Box3D places a field, its
    corner sample at the body's position).
  * More shapes: `Bodies.hull(points)` (one point set copied onto several bodies), `Bodies.compound(boxes)` (box
    hulls on one moving body: named pieces of one packed shape, `concave`; `Bodies.parts` for any hulls, capsules and
    spheres, with a density scale per part), `Bodies.mesh_file` (a mesh from
    `extern/box3d/data/meshes`, copied to `examples/cache` and read `$HIP`-relative, as `LoadTempMesh` reads it, its
    `weldTolerance` a Fuse; only its triangles, as Box3D's loader skips other faces (a Blast, when the file has
    any), so `pieces` VEX numbers triangles as Box3D's `materialIndices` do; `rotation` turns it as its body,
    `mirror` names three Sample-tab toggles that each scale it by -1 along an axis (a Switch to a Reverse SOP on
    an odd count, as Box3D reverses a reflected mesh's triangles), `pieces` VEX names its primitives as pieces
    with their own materials, `path` reads a geometry the builder wrote with `cache_geometry` instead;
    `polygons(pack_by=...)` packs bodies by another attribute, so `name` can name the pieces inside). A hull's points come from a program
    linked with Box3D when Box3D builds them (GMod Wheel
    Stack), printed to full precision: `num` writes 9 significant digits, and rounded points can change a hull's faces.
  * The samples' random numbers (`shared/utils.h`), two ways. In VEX, `RANDOM_FUNCTIONS` (in `VEX_FUNCTIONS`):
    `random_int`, `random_int_range`, `random_float_range`, `random_vec3`, `random_quat`, XorShift32 with `shl` /
    `shrz` on a seed each call moves on, equal to Box3D's to the bit (VEX ints are 32 bits; `vex_seed` writes a seed
    above 2^31); a stream that only places bodies runs it itself (Mesh Drop, Tile Floor, Wave Pile, Conveyor Circuit,
    Destruction). In Python, `XorShift` (`vec3`, `quat`, `int_range`) and `random_vec3`, where the builder needs the
    numbers itself (a launcher's targets, hull corners, ragdoll spots);
  * `box_impulse`: the velocity a `b3Body_ApplyLinearImpulse` before the first step gives a box;
    `complex_hull_points` (`b3CreateComplexHull`), `rock_points` (`b3CreateRock`), `cos_sin` and `f32`, for points a
    builder lists.
  * `finish(step=vex)`: `step_script`, a sample's `Step()` before `b3World_Step` (a SOP Solver ahead of the Box3D
    Solver in a Multiple Solver; a changed `v` / `w` is an edit). `Bodies.slider` / `toggle` / `menu`: a sample's GUI controls, read by the streams' VEX.
    `wind_step`: the step script writing `wind` as Wind's and Chains' `Step()` do, their noise from `random_vec3`, run
    from the first call each frame; its `lag` is whether the sample applies the wind before its world step (Chains) or after it, for the next (Wind).
  * A step script keeps state between steps in point attributes it writes (s&box Ghost Collisions' `walkdirx`, its
    turn direction), declared among the stream's defaults; live sliders are read by absolute path (`chf("/obj/<tag>_bodies/...")`).
  * Bodies that come and go with joints (Rain): `finish(emit=True)` takes no joints, so every body is in the scene
    from the start, `enabled` 0 until its frame (the step script sets it), then `dead` when it is replaced.
    `Humans(..., extra={attribute: [per person]})` writes such attributes on each bone; `Humans.lines_vex()` is the
    crowd's joints as one VEX loop for `network_sop`, which a call per joint (thousands) would be too much code for VEX to compile.
  * `events.py`'s `_after_step`: `step_script` with the Multiple Solver's order turned round, for what a `Step()` reads
    from the step just taken (Move colours by the written-back `awake`); `_hit_markers`: an object keeping a run's
    first Impacts records (DOP Import Records in a Solver SOP), as Hit keeps its first hit events.
  * `finish(keys=...)` (`key_parm`): a relationship node's parameter keyed, each key held until the next, for a key the
    sample's `Step()` presses (Driving's throttle and steering). Its operation menu (`parmop_<name>`) goes to Set
    Always: at Set Initial, as the nodes start, the joint keeps the first frame's value.
  * `finish(network_vex=...)`: a primitive wrangle (`joint_settings`) after the network's lines, writing settings as
    attributes named like the node's parameters (the node's Attributes Replace Values on), for one the sample's `Step()`
    changes every step (Wind Flap's `target_angle`, by `@Frame`).
  * A `Step()` that sets something after `Sample::Step()` (the world step) sets it for the next step: Wind and Wind Flap
    lag one frame more than Chains, whose `Step()` sets it first.
  * `Bodies.explode`: `b3World_Explode` before the first step, a wrangle (`EXPLODE_VEX`) adding each box, sphere,
    capsule or hull body's push to its `v` / `w` (Box3D's to float rounding); its settings are on the Sample tab,
    `shape_scale` (Shape Scale) every shape's `explosionScale`. A hull's mass, inertia, nearest point and projected area
    come from its polygons in an Unpack of the bodies, each polygon named for its body (Attribute Promote).
  * `Bodies.far(offset)`: a World sample's base. `finish` moves the bodies, and the joint network with them, by
    `far_shift`: an Attribute Cast to a 64-bit `P` and a Python SOP adding the offset in double, after the scene is
    built about the origin in float (the sample's offsets from its base are floats too).
  * `benchmark.py`'s `thin_box_drop` and `wave_drop_mesh`: the thin boxes and wave mesh of `CreateMeshDropBenchmark`
    and `stability.c`'s `CreateMeshDrop` (Benchmark, Determinism and World's mesh drops).
  * `contact_points(tag, dop)`: a sample's drawn contact points. Export Contact Points on the solver and an object
    `<tag>_contacts` fetching the pieces' Box3DContacts data (DOP Import), a ball at each point (red if it pushed,
    yellow if speculative) and a line against `N`, Normal Length long or, with Scale by Impulse, its impulse (the
    object's Contacts tab).
  * `ghost.py`'s `probe`: `GhostSample::CreateProbe`, a stream per Probe combo shape (`Bodies.choice`) placed by the
    sample's VEX; `GRID_TRIANGLES` and `UP_TRIANGLES` are `AddGrid`'s and `AddUpTriangle`'s triangles for mesh VEX,
    `next_units` the samples' `NextUnit` jitter. `GHOST_PROFILE`, `GHOST_GROUND` and `GHOST_LAUNCH` are
    `ghost_collisions.c`'s profiles, meshes (`AddStrip`, `AddRail`, `AddGrid`) and `LaunchGhostBody` in VEX
    (Scenarios).
  * `network_sop` takes a VEX string calling `joint(...)` in place of lines, for thousands of joints (Joint Grid).
  * `human.py`: `shared/human.c`'s ragdoll. `Humans(bodies, [(position, groupIndex)], frictionTorque, hertz,
    dampingRatio)` makes a stream per bone for every person; `nodes()` / `lines()` are its joints for `finish`,
    `motor_nodes()` each node's share of the friction torque (for keys), `poses()` the bones' starting poses. Capsules
    off the body's axes are `bullet_primT` / `bullet_primR` (`capsule_shape`). The calf (shin and foot capsules, the
    foot at half density) is `Bodies.parts` of two capsule parts. A foot welded on instead flexes: Box3D caps a joint's
    Constraint Stiffness at a quarter of the substep rate (60 Hz here).
* `make_examples.py` builds the scenes and then the samples; names select a category (`stacking`), one sample
  (`stacking/card_house`) or a scene, with wildcards. `--samples` keeps only the samples, `--no-samples` only the
  scenes, `--list` lists them. `--check` simulates each.
