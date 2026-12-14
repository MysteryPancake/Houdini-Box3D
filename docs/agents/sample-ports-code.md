# Box3D sample ports: the code

The modules and helpers that build the sample ports. The plan, output layout and how a port is checked:
[sample-ports.md](sample-ports.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

* `tools/examples/scene_kit.py`: the helpers `make_examples.py` and the samples share (`Pieces`, `make_points`, `network_sop`,
  `tidy`, ...), with `sim_geo`, `solver_sop` and `apply_joint_settings`: the 9 numbered scenes and the samples are each one
  simulation geometry object (`<tag>_sim`, the scene's name for the numbered ones) holding the bodies, the joints and the Box3D
  Solver SOP, plus a `<tag>_terrain` object when the ground is a height field.
  * Layout: `tidy` (from `finish` / `finish_scene`) lays out every network under `/obj` with `layout_scene`, and
    `make_examples.py` runs it again just before each save, so an object or node a builder makes after `finish` (the
    Hit sample's `hit_impacts`) is laid out too and the sticky notes sit left of their network.
  * Body settings are written by Box3D Configure, never by a wrangle: `configure(parent, name, source, entries)` makes
    the node with one entry per `(group, {point attribute: value})`, ticking only the settings an entry names, and
    `configure_settings` maps the attributes to its parameters (`active` / `animated` Body Type, `bullet_georep` Default
    Shape, `awake` Start Asleep inverted; the rest by name, `CONFIGURE_SAME`). A value can be an `Expr` (an HScript
    expression, so a Sample-tab parameter drives it). The point wrangle that places the bodies writes only what Configure
    does not: position, name, orientation, colour, velocities (`v`, `w`), and `rbdbullet_emit`, `born`, `dies` and `life`.
* `tools/examples/box3d_samples/`: one module per Box3D source file (`stacking.py` for `sample_stacking.cpp`), one builder
  per sample, registered by `@sample(category, name, source, frames)` in `common.py` (`SAMPLES`, keyed
  `category/sample`). `__init__.py` imports the modules. Not-portable samples get no builder; the tables are their record.
* `box3d_samples/common.py`:
  * `start_scene` (`FPS`, Box3D's step rate) and `box3d_world(solver)`, applied by `finish`: Box3D's sample settings
    where the solver's own differ (`BOX3D_SOLVER`): one Box3D step per frame, so a sample's step counts are frame
    numbers; `b3DefaultWorldDef`'s gravity and contact tuning; friction mixing
    geometric mean and bounce mixing maximum (Box3D's default callbacks); Bounding Box Inertia off.
  * `sim_geo(tag)`: a sample's simulation geometry object, `<tag>_sim`. The bodies (`Bodies`), the joints
    (`network_sop(..., parent=)`) and the Box3D Solver SOP are nodes in it, with no Object Merge between them, so the
    Sample tab's parameters, the joints' wrangles and the solver sit in one network.
  * `terrain_geo(tag)`: a height field's own geometry object, `<tag>_terrain`, which `height_field` builds in. The Solver
    SOP outputs only the bodies it simulates, so a field inside `<tag>_sim` would collide unseen; `tidy`'s `shown` keeps
    both objects displayed (`finish` and `finish_scene(also_shown=)` pass it), and the solver's Height Field parameter
    points into the terrain object.
  * `Bodies`: a sample's bodies, nodes of that object. Shapes in Box3D's terms: `box(hx, hy, hz)` (half extents),
    `sphere(r)` (a Sphere primitive, a true sphere), `capsule(h, r)` (along y, a polymesh sphere whose halves two
    Transform SOPs move apart; VEX `along_x` turns it to Box3D's x; set by hand with `bullet_autofit` 0, as AutoFit can
    tilt it), `cylinder(height, radius, y_offset, sides)` (a capped Tube SOP: `b3CreateCylinder`'s points at exact
    angles, where Box3D's approximate sines are within 0.1 degrees; collided as their hull),
    `cup(radius1, height1, radius2, height2, sides)` (a Tube SOP with a radius at each end, its caps PolyFill fans),
    `shifted(shape, offset, rotate)` (a shape off its body's origin: `b3MakeOffsetBoxHull`, a capsule along z). `stream`
    copies a shape onto the bodies' points, each packed with its pivot at the point, so the point is Box3D's body
    origin, then a Box3D Configure writes their settings: the shape, Body Type (the static and kinematic bodies are point
    groups, whose entries come after the first), the sample's attributes (`Bodies(attribs)` and the stream's keywords)
    and `groups={point group or pattern: settings}` for bodies that differ (a group the VEX makes with
    `i@group_name = 1`, or a pattern such as `@name=box3`). The points are made by nodes, as `make_points` in
    `scene_kit.py` does: a Point Generate of `count` points from the geometry object's one-point Add SOP (`one_point`),
    or an Add SOP when `count` lists positions, then a point wrangle runs the stream's VEX on each point from its
    `@ptnum`: `v@P`, `p@orient`, `v@Cd`, `s@name`, `v@v`, `v@w` and the sample's attributes, which the wrangle's first
    lines set to their defaults, so the Merge never fills one in with 0 (`i@group_static = 1` and
    `i@group_kinematic = 1` make a body static or kinematic). `count` is an int or an HScript expression of a Sample-tab
    parameter or `$F` (0 or 1 for a body that appears on one frame), `vex` a list of `(count, vex)` parts for a stream
    that is several blocks of points, `drop` a group of points Blast deletes (Destruction's empty cells). `each={attribute:
    [value per body]}` is for values that change from body to body (a ramp of bounce): one entry per distinct value,
    its Group the point numbers. `hscript(slider())` turns a Sample-tab control into an `Expr` for a setting.
    `polygons` packs per-name polygons into hull bodies in the Configure itself (`points` adds a
    body's points, `face` a polygon on their numbers; `prism`, `hull_points`: `b3CreateHull` of a point set;
    `capsule(name, a, c, r)`: a capsule's polygons that fit back exactly as a `bullet_georep` capsule); `mesh`
    makes static `concave` bodies from a list of SOPs, or from VEX with `MESH_FUNCTIONS` (`tri` in Box3D's winding,
    `welded` for a triangle soup). The SOPs come from `src/mesh.c`'s builders made of Houdini's own nodes:
    `grid_mesh` and `wave_mesh` (a triangulated Grid SOP, its cells split along the diagonal Box3D uses; the wave's
    heights a wrangle with Box3D's sines), `surface_mesh` (the same Grid, its size, cell counts and split
    (`diagonals`: Grid's Triangles, Reverse Triangles or Alternating Triangles) HScript expressions of Sample-tab
    parameters, its heights a point wrangle: Diagonal Roll's crests, Fine Mesh Load's grids), `box_mesh` (a Box SOP through Divide; `inward` reversed, for
    `b3CreateHollowBoxMesh`), `torus_mesh` (a Torus SOP), and the samples' own `drum_mesh` (Tube and PolyFill) and
    `cone_mesh` (a Tube with no top radius, fused at the tip). Each takes the body's `scale`, `turn` (axis and angle,
    as `b3MakeQuatFromAxisAngle` turns, about x, y or z) and `offset`, and ends in a Name SOP that names it as one body
    and shows its Box3D call as the node's comment. Faces share their points: a mesh's triangles share vertices and
    edges as Box3D's do, and a hull's faces are one connected piece (the Box3D Solver SOP re-assembles separate faces
    into a body of many hulls).
    `ground(extent)` is `AddGroundBox`: the Solver SOP's Ground Box (Ground Type, `groundsize`, the sample's friction,
    bounce and rolling resistance on its Physical settings), no body in the bodies. It stays a static body (`ground0`)
    when `named` (Door: the hinges name it, as a joint's two bodies do not collide), when the sample sets filter
    attributes (`GROUND_FILTER_ATTRIBS`: the Ground Box has Box3D Data's own filter), or in a `far` scene (the box
    stays at the origin); a ground that is not a square slab is its own `stream` (Sleep). Every stream's Configure ticks `BOX3D_MATERIAL` (Box3D's shape material defaults) and the
    sample's own attributes with their defaults, so no stream is filled in with 0 by the Merge; a stream's defaults
    must be among them.
  * Samples use Houdini's own VEX (`sin`, `cos`, `quaternion(angle, axis)`, `rand`, `fit01`,
    `sample_orientation_uniform`) and Python's `math`, not Box3D's approximations or random numbers: matching Box3D
    exactly matters when a sample is first ported, not afterwards. Bodies start near where Box3D's do, not on the same
    bits, so a sample that depends on the exact start (Inclined Plane's holding box) can differ.
  * `finish`: the Box3D Solver SOP in the `<tag>_sim` object: the bodies' `OUT_bodies` wired into its first input, the
    network (`motion_locks` for `Sample::LockMotion`) into its second, `box3d_world`, the notes, an Output SOP `OUT`
    after it; it returns the SOP. With `emit=True` Emit RBDs is on, for samples that make bodies during the
    run: bodies whose `rbdbullet_emit` is `Every(n)` (1 on frames 1, 1 + n, ...) are made again then, the rest once.
    `statics`: a `height_field` (a HeightField SOP in the `<tag>_terrain` object, placed as Box3D places a field, its
    corner sample at the body's position).
  * More shapes: `Bodies.hull(points)` (one point set copied onto several bodies), `Bodies.compound(boxes)` (box
    hulls on one moving body: named pieces of one packed shape, `concave`; `Bodies.parts` for any hulls, capsules and
    spheres, with a density scale per part), `Bodies.mesh_file` (a mesh from
    `extern/box3d/data/meshes`, copied to `examples/cache` and read `$HIP`-relative, as `LoadTempMesh` reads it, its
    `weldTolerance` a Fuse; its quads and larger faces triangulated, as Box3D's loader does (a Divide, when the file
    has any), so `pieces` VEX numbers triangles as Box3D's `materialIndices` do; `rotation` turns it as its body,
    `mirror` names three Sample-tab toggles that each scale it by -1 along an axis (a Switch to a Reverse SOP on
    an odd count, as Box3D reverses a reflected mesh's triangles), `pieces` VEX names its primitives as pieces
    with their own materials, `path` reads a geometry the builder wrote with `cache_geometry` instead;
    `polygons(pack_by=...)` packs bodies by another attribute, so `name` can name the pieces inside; `polygons(turn=(axis, radians))`
    turns the packed bodies, their polygons staying in the body's own frame: a static compound turned as Box3D's body is, `baked_compound`'s
    `named_vex` adds primitive VEX such as a piece's own `bullet_georep`). A hull's points come from a program
    linked with Box3D when Box3D builds them (GMod Wheel
    Stack), printed to full precision: `num` writes 9 significant digits, and rounded points can change a hull's faces.
  * Random numbers: in VEX, `rand(index)` of the body's number (a vector or vector4 where assigned to one), with
    `fit01` for a range and `sample_orientation_uniform(rand3)` for a uniform rotation; a stream that only
    places bodies does it itself (Mesh Drop, Tile Floor, Wave Pile, Destruction). In Python, `Rng` (`vec3`, `quat`,
    `float`, a fixed seed), where the builder needs the numbers itself (a ragdoll's spots, Mesh Tile's heights);
  * Compound pieces (`compound.py`): a shape (Box, Sphere, Tube) Copied to Points, the points from `piece_points` (Point
    Generate and a wrangle that names them) or a Grid SOP of points, `copied_pieces` (Copy to Points unpacked, the
    point's `name` promoted to the primitive) and `baked_compound` (pieces into one `compound` body). `launcher` takes
    the pieces' points as its targets. Village's tiles, props and wave patches are one Grid sorted into point groups by a
    wrangle and kept by Blast SOPs; Gear Lift's disks and axle are Tube SOPs, its teeth one tapered Box SOP Copied to a
    ring of points, its stairwell an Add SOP polygon through PolyExtrude and Divide (`extruded_polygon`, which also makes Washer's wall
    and paddle, Copied to rings of points as pieces of the kinematic drum's `concave` shape). Arch's stones are the
    quads Skin joins between two Add SOP curves, each PolyExtruded as its own stone. `hull_points`, `prism` and `capsule`
    stay for the hulls and capsule sets no node makes (Continuous' rock, Issues' hulls, Bands);
  * `box_impulse`: the velocity a `b3Body_ApplyLinearImpulse` before the first step gives a box;
    `complex_hull_points` and `rock_points`, for points a builder lists.
  * `finish(step=vex)`: `step_script`, a sample's `Step()` before `b3World_Step` (a SOP Solver in the Solver SOP's
    FORCES subnet on PRESOLVE, ahead of the Box3D Solver in its Multiple Solver; `after_step` is POSTSOLVE; a changed `v` / `w` is an edit). `Bodies.slider` / `toggle` / `menu`: a sample's GUI controls, read by the streams' VEX.
    `wind_step`: the step script writing `wind` as Wind's and Chains' `Step()` do, their noise from `rand`, run
    from the first call each frame; its `lag` is whether the sample applies the wind before its world step (Chains) or after it, for the next (Wind).
  * A step script keeps state between steps in point attributes it writes (s&box Ghost Collisions' `walkdirx`, its
    turn direction), declared among the stream's defaults; live sliders are read by absolute path (`chf("/obj/<tag>_sim/...")`).
  * Bodies that come and go with joints (Rain): Emit RBDs makes bodies again but not their joints, so every body is in the scene
    from the start, `enabled` 0 until its frame (the step script sets it), then `dead` when it is replaced.
    `Humans(..., extra={attribute: [per person]})` writes such attributes on each bone (Configure's by `each`, the rest by the stream's VEX); `Humans.network()` makes the crowd's
    joints from the bones' own points, so any number of people costs the same few nodes.
  * `finish(after_step=vex)`: the same on POSTSOLVE, for what a `Step()` reads from the step just taken (Move colours by
    the written-back `awake`). `events.py`'s `_hit_markers`: an object keeping a run's first Impacts records (DOP Import
    Records of the SOP's `dopnet`, in a Solver SOP), as Hit keeps its first hit events.
  * Joints: the Solver SOP has one relationship node per joint type, its Data Name the lines' `constraint_name`. The
    settings of the `joints` list are written onto the lines by Box3D Constraint Properties nodes (`constraint_properties`
    in `scene_kit.py`, run by `apply_joint_settings`), one per joint, chained from the network's lines (output 1 of
    each is the next one's input) into the Solver SOP's second input. Each is in Edit mode, its Constraint Group
    `@constraint_name=<name>`, its Constraint Type the joint's and every setting the sample names ticked. The first
    joint of a type gives the SOP its Data Name; the nodes of the others also write that name onto their lines
    (Constraint Name), and the type's Attributes Replace Values is on, so the attributes are the values. A joint with
    no settings and the type's name needs no node. The switches (Breakable, Limit Max Length ...) are settings like the
    others: ticked with their value, and the settings they gate count only while the switch is on. SideFX's types (Glue) are not on the
    node: the building scene uses SideFX's RBD Constraint Properties (`glue_properties`, Edit) for the glue's name and
    Strength, and `apply_joint_settings` would give such a type the SOP's own parameters (`_joint_settings`), or
    primitive attributes of a wrangle (`_joint_wrangle`, `joint_types`) when the type's nodes differ.
  * `finish(keys=...)`: a setting keyed, each key held until the next, for a key the sample's `Step()` presses
    (Driving's throttle and steering): keyframes with a constant expression on the setting's parameter of the joint's
    Constraint Properties node, with Overwrite with SOP on (the input read again every step).
  * `finish(network_vex=...)`: a primitive wrangle (`joint_settings`) after the network's lines, writing settings as
    attributes named like the setting (the type's Attributes Replace Values on), for one the sample's `Step()`
    changes every step (Wind Flap's `target_angle`, by `@Frame`); Overwrite with SOP is on.
  * A `Step()` that sets something after `Sample::Step()` (the world step) sets it for the next step: Wind and Wind Flap
    lag one frame more than Chains, whose `Step()` sets it first.
  * `Bodies.explode`: `b3World_Explode` before the first step, a wrangle (`EXPLODE_VEX`) adding each box, sphere,
    capsule or hull body's push to its `v` / `w` (Box3D's to float rounding); its settings are on the Sample tab,
    `shape_scale` (Shape Scale) every shape's `explosionScale`. A hull's mass, inertia, nearest point and projected area
    come from its polygons in an Unpack of the bodies, each polygon named for its body (Attribute Promote).
  * `Bodies.far(offset)`: a World sample's base. `finish` moves the bodies, and the joint network with them, by
    `far_shift` (the joints' nodes named `joints_...`): an Attribute Cast to a 64-bit `P` and a 64-bit Attribute Wrangle adding the offset in double, after the scene is
    built about the origin in float (the sample's offsets from its base are floats too).
  * `benchmark.py`'s `thin_box_drop` and `wave_drop_mesh`: the thin boxes and wave mesh of `CreateMeshDropBenchmark`
    and `stability.c`'s `CreateMeshDrop` (Benchmark, Determinism and World's mesh drops).
  * `contact_points(sop)`: a sample's drawn contact points: the Solver SOP's Show Contact Points (a red point where a
    contact pushed, yellow where it is speculative, a line against `N` Normal Length long, or with `by_impulse` its
    impulse times Impulse Scale long).
  * `ghost.py`'s `probe`: `GhostSample::CreateProbe`, a stream per Probe combo shape (`Bodies.choice`) placed by the
    sample's VEX; `GHOST_LAUNCH` is `ghost_collisions.c`'s `LaunchGhostBody` in VEX (Scenarios), reading the profiles
    from `profile_vex()`. The meshes are nodes: `profile_line` (Add SOP: the profile, a line per edge) and `cut_profile`
    (Resample the edges into cells no longer than the Cell Size, a Group Expression and Blast SOP keeping each shared
    point once) are `AddStrip`; `strip_surface` and `rail_surface` (`AddGrid`, `AddRail`) lay a Grid SOP over the
    profile, its Diagonals menu the Grid's Triangles, Reverse Triangles and Alternating Triangles, and a point wrangle
    moves each column (row for Rail) onto its profile point. `cut_profile`'s `tolerance` widens the cell a little so a
    ridge a hair over two cells is cut in two as `AddStrip`'s `ceil( length / cell - tolerance )` does; `horizontal`
    measures the edges along x (Crest Ladder). `fan_mesh` is `HubPeak` and `SaddleVertex`: a Grid SOP of spokes by
    rings, a point wrangle moving each to its ring and spoke (angles jittered from `next_units`, the samples'
    `NextUnit`), a Fuse SOP closing the seam and apex and a Reverse SOP. `ghost_profile(scene)` is the profile table
    (`GhostGround`'s) and `ground_meshes` the Scenarios' ground and PEEL's mesh, each a Switch SOP picked by Scene.
  * `Bodies.joint_lines(tag, source, constraint_name, own_orient=, own_position=)` (also on `Pieces`, from `JointNetworks` in
    `scene_kit.py`): joints from points, in place of `lines` (`finish(network=)`): `joint_points` runs a point wrangle on a stream's points (`Bodies.stream_points[tag]`, or an Add
    SOP of corners through `make_points`) that sets `name_a`, `orient` (and `orient_b`, `pos_b`, the second end's own frame and
    position) and moves each point to its joint, with a Blast SOP for the points that have none (a chain's top link).
    `joint_lines` copies a two-point Line SOP of no length onto them, so a joint's line follows the bodies and needs no loop.
    Without a `constraint_name` each point's own `constraint_name` picks the node (an Attribute Promote makes it the line's),
    so one network holds joints of several nodes. Hinge Joint Motors, Bricard Linkage, Bollard Twist Spring, Joint Grid
    (an up set and a left set, merged), Chains, Wind, Bridge (the joints along the deck copied onto a point at each side),
    every ragdoll crowd and the Bridge and Chains scene (`bridge_chain`: a Line SOP bent into a parabola by a wrangle and
    Resampled into equal links gives the hinge points, the planks sit between them) use it; `network_sop` stays for the few joints
    a sample places by hand. `Bodies.integer` is `slider` for an int; `hscript(integer(...))` as a stream's count makes a Count slider
    (one stream whose shape is a unit box scaled by each point's `v@scale`, as Cylinder Stack's).
  * `human.py`: `shared/human.c`'s ragdoll. `Humans(bodies, [(position, groupIndex)], frictionTorque, hertz,
    dampingRatio)` makes a stream per bone for every person; `nodes()` / `network()` are its joints for `finish`
    (`network(upright=quaternion)` adds a joint from the world to each bone), `motor_nodes()` each node's share of the
    friction torque (for keys). Capsules
    off the body's axes are `bullet_primT` / `bullet_primR` (`capsule_shape`). The calf (shin and foot capsules, the
    foot at half density) is `Bodies.parts` of two capsule parts. A foot welded on instead flexes: Box3D caps a joint's
    Constraint Stiffness at a quarter of the substep rate (60 Hz here).
* `make_examples.py` builds the scenes and then the samples; names select a category (`stacking`), one sample
  (`stacking/card_house`) or a scene, with wildcards. `--samples` keeps only the samples, `--no-samples` only the
  scenes, `--list` lists them. `--check` simulates each.
