# Box3D sample ports: bodies, shapes and meshes

How a sample's bodies are made (`tools/examples/box3d_samples/common.py` unless another file is named). The scenes, joints
and step scripts: [sample-ports-code.md](sample-ports-code.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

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
  as `b3MakeQuatFromAxisAngle` turns, about x, y or z) and `offset`, and ends in a Name SOP that names it as one body.
  Faces share their points: a mesh's triangles share vertices and edges as Box3D's do, and a hull's faces are one
  connected piece (the Box3D Solver SOP re-assembles separate faces into a body of many hulls).
  `ground(extent)` is `AddGroundBox`: the Solver SOP's Ground Box (Ground Type, `groundsize`, the sample's friction,
  bounce and rolling resistance on its Physical settings), no body in the bodies. `extent` is one number or (x, z),
  the box centred on `centre` (x, z). It stays a static body (`ground0`)
  when `named` (Door: the hinges name it, as a joint's two bodies do not collide), when the sample sets filter
  attributes (`GROUND_FILTER_ATTRIBS`: the Ground Box has Box3D Data's own filter), or in a `far` scene (the box
  stays at the origin). Every stream's Configure ticks `BOX3D_MATERIAL` (Box3D's shape material defaults) and the
  sample's own attributes with their defaults, so no stream is filled in with 0 by the Merge; a stream's defaults
  must be among them.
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
* `Bodies.explode`: `b3World_Explode` before the first step, a wrangle (`EXPLODE_VEX`) adding each box, sphere,
  capsule or hull body's push to its `v` / `w` (Box3D's to float rounding); its settings are on the Sample tab,
  `shape_scale` (Shape Scale) every shape's `explosionScale`. A hull's mass, inertia, nearest point and projected area
  come from its polygons in an Unpack of the bodies, each polygon named for its body (Attribute Promote).
* `benchmark.py`'s `thin_box_drop` and `wave_drop_mesh`: the thin boxes and wave mesh of `CreateMeshDropBenchmark`
  and `stability.c`'s `CreateMeshDrop` (Benchmark, Determinism and World's mesh drops).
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
