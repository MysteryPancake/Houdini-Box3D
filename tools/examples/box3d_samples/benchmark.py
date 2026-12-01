"""Box3D's Benchmark samples (samples/sample_benchmark.cpp, shared/benchmarks.c): the pyramids, the falling boxes, the
candy cups, the convex pile, the joint grid, the mesh drop, the spinner, and the washer and junkyard with their
kinematic bodies as animated pieces. Each is the C++ loop in VEX, at the sizes Box3D's release build uses."""

import math

from .common import (MESH_FUNCTIONS, POLYGON_FUNCTIONS, VEX_FUNCTIONS, Bodies, XorShift, complex_hull_points, cos_sin,
                     create, f32, finish, num, rock_points, sample, set_parm, vec, vex_seed, wind_step)
from .human import Humans
from .joints import node
from .ragdoll import RAGDOLL_PORTED

SOURCE = "sample_benchmark.cpp"

NO_SLEEP = ("the sample turns sleeping off for the world (b3World_EnableSleeping): enablesleep 0 on every body, "
            "so nothing falls asleep and the step time stays the worst case.")


@sample("Benchmark", "Large Pyramid", SOURCE, frames=600)
def large_pyramid(s):
    count = 100
    b = Bodies(s.tag, {"enablesleep": 0})
    b.ground(400.0, note="b3MakeBoxHull( 400, 1, 400 ) at (0, -1, 0): the same as Sample::AddGroundBox( 400 )")
    b.stream("boxes", b.box("boxes", 0.5, 0.5, 0.5), f"""\
// A pyramid of unit boxes, {count} on the bottom row: {count * (count + 1) // 2} bodies.
float h = 0.5, shift = h;
for (int i = 0; i < {count}; ++i) {{
    float y = (2.0 * i + 1.0) * shift;
    for (int j = i; j < {count}; ++j) {{
        float x = (i + 1.0) * shift + 2.0 * (j - i) * shift - h * {count};
        body(set(x, y, 0.0), identity);
    }}
}}
""", cd=(0.9, 0.6, 0.2), note="density 100", density=100.0)
    return finish(s, b, about=f"""\
A pyramid of {count * (count + 1) // 2} unit boxes ({count} on the bottom row), the stacking solver's worst
case: the pile is stable only if the contact solver converges. Box3D's own comment: the 80 box version
falls over after 1000 steps.""", ported=NO_SLEEP, try_="raise count in benchmark.py, or the density.")


@sample("Benchmark", "Wide Pyramid", SOURCE, frames=600)
def wide_pyramid(s):
    height = 15
    b = Bodies(s.tag)
    b.ground(100.0)
    b.stream("boxes", b.box("boxes", 0.975, 0.975, 0.975), f"""\
// A stepped pyramid of 2 m boxes (each 0.975 half extent), {height} layers, every other layer shifted half a box
// and 0.5 m apart vertically.
int height = {height};
float boxSize = 2.0, separation = 0.5, half = 0.5 * boxSize;
for (int i = 0; i < height; ++i)
    for (int j = i / 2; j < height - (i + 1) / 2; ++j)
        for (int k = i / 2; k < height - (i + 1) / 2; ++k) {{
            float x = -height + boxSize * j + ((i & 1) ? half : 0.0);
            float y = 1.0 + (boxSize + separation) * i;
            float z = -height + boxSize * k + ((i & 1) ? half : 0.0);
            body(set(x, y, z), identity);
        }}
""", cd=(0.9, 0.6, 0.2))
    return finish(s, b, about="""\
A stepped pyramid of 2 m boxes, 15 layers, each 0.5 m above the one below and one box narrower on every side
(every other layer shifted half a box), which fall onto each other and settle.""")


@sample("Benchmark", "Many Pyramids", SOURCE, frames=600)
def many_pyramids(s):
    base, extent, rows, columns = 10, 0.5, 14, 14
    ground = extent * columns * (base + 1.0)
    b = Bodies(s.tag, {"enablesleep": 0})
    b.ground(ground)
    b.stream("boxes", b.box("boxes", extent, extent, extent), f"""\
// {rows} x {columns} pyramids of {base} boxes on the bottom row, {rows * columns * base * (base + 1) // 2} bodies.
int baseCount = {base};
float extent = {num(extent)}, groundExtent = {num(ground)};
float baseWidth = 2.0 * extent * baseCount;
float baseZ = -groundExtent + 2.0 * extent;
float deltaZ = 2.0 * (groundExtent - 2.0 * extent) / ({rows} - 1.0);
for (int row = 0; row < {rows}; ++row) {{
    for (int column = 0; column < {columns}; ++column) {{
        float centerX = -groundExtent + column * (baseWidth + 2.0 * extent) + 2.0 * extent;
        for (int i = 0; i < baseCount; ++i) {{
            float y = (2.0 * i + 1.0) * extent;
            for (int j = i; j < baseCount; ++j) {{
                float x = (i + 1.0) * extent + 2.0 * (j - i) * extent + centerX - 0.5;
                body(set(x, y, baseZ), identity);
            }}
        }}
    }}
    baseZ += deltaZ;
}}
""", cd=(0.9, 0.6, 0.2), note="density 100, no sleeping", density=100.0)
    return finish(s, b, about=f"""\
A {rows} x {columns} field of small pyramids ({base} boxes on the bottom row), {rows * columns * base * (base + 1) // 2}
boxes on one ground box: many separate islands, which Box3D solves in parallel.""", ported=NO_SLEEP)


@sample("Benchmark", "Joint Grid", SOURCE, frames=300)
def joint_grid(s):
    n = 100
    b = Bodies(s.tag, {"enablesleep": 0, "collision_categorybits": 2, "collision_maskbits": -3})
    b.stream("balls", b.sphere("balls", 0.4), f"""\
// A {n} x {n} grid of spheres hanging in the xy plane: column k at x = k, row i at y = -i. The top row
// (i = 0) is static.
for (int k = 0; k < {n}; ++k)
    for (int i = 0; i < {n}; ++i) {{
        vector p = set(float(k), -float(i), 0.0);
        if (i == 0) static_body(p, identity); else body(p, identity);
    }}
""", cd=(0.4, 0.65, 0.9), note="radius 0.4, category 2 and mask ~2: the spheres never collide with each other",
             collision_categorybits=2, collision_maskbits=-3, enablesleep=0)
    joint_vex = f"""\
// A spherical joint from each sphere to the one above it (half a unit up) and to the one to its left (half a unit
// left), where their surfaces would touch: the anchors of b3SphericalJointDef at (0, -0.5, 0) / (0, 0.5, 0) and
// (0.5, 0, 0) / (-0.5, 0, 0).
for (int k = 0; k < {n}; ++k)
    for (int i = 0; i < {n}; ++i) {{
        string name = sprintf("balls%d", k * {n} + i);
        if (i > 0) {{
            vector p = set(float(k), -float(i) + 0.5, 0.0);
            joint(sprintf("balls%d", k * {n} + i - 1), p, name, p, "grid");
        }}
        if (k > 0) {{
            vector p = set(float(k) - 0.5, -float(i), 0.0);
            joint(sprintf("balls%d", (k - 1) * {n} + i), p, name, p, "grid");
        }}
    }}
"""
    return finish(s, b, about=f"""\
A {n} x {n} cloth of spheres joined by {2 * n * (n - 1)} spherical joints, hung from its top row (static): a
swinging net, with no ground. A heavy joint benchmark in Box3D, so the scene is slow to play back.""",
                  ported="the spheres never collide with each other (category 2, mask ~2), as in the sample.",
                  try_="a smaller grid: n in benchmark.py.",
                  joints=[node("spherical", "grid")], lines=[joint_vex])


@sample("Benchmark", "Falling Boxes", SOURCE, frames=400)
def falling_boxes(s):
    n = 50
    b = Bodies(s.tag)
    b.ground(100.0)
    b.stream("boxes", b.box("boxes", 0.5, 0.5, 0.5), f"""\
// {n} layers of 8 x 8 boxes spaced 2 m apart, the lowest 2.5 m up, all falling at once.
float a = 0.5;
for (int i = 0; i < {n}; ++i)
    for (int j = 0; j < 8; ++j)
        for (int k = 0; k < 8; ++k)
            body(set(-16.0 * a + 4.0 * a * j, 4.0 * a * i + 5.0 * a, -16.0 * a + 4.0 * a * k), identity);
""", cd=(0.9, 0.6, 0.2))
    return finish(s, b, about=f"""\
{n * 64} unit boxes in a grid of 8 x 8 columns {n} high, all dropped at once, which land on each other and
the ground in one tumbling pile.""")


@sample("Benchmark", "Candy Cups", SOURCE, frames=600)
def candy_cups(s):
    sides, radius1, height1, radius2, height2 = 8, 0.6, 0.0, 0.95, 1.0
    points = []
    for i in range(sides):
        c, sn = cos_sin(i * 2.0 * math.pi / sides)
        points.append((f32(radius1 * c), f32(height1), f32(radius1 * sn)))
        points.append((f32(radius2 * c), f32(height2), f32(radius2 * sn)))
    b = Bodies(s.tag)
    b.ground(60.0)
    b.stream("cups", b.hull("cups", points, note="CreateConvex( 0.6, 0, 0.95, 1 ): a ring of 8 points of radius 0.6 "
                                                  "at the body's origin and one of radius 0.95 a metre above"),
             """\
// 16 layers of 16 x 16 cups 2.5 m apart, one metre a layer.
for (int i = 0; i < 16; ++i)
    for (int j = 0; j < 16; ++j)
        for (int k = 0; k < 16; ++k)
            body(set(-10.0 + 2.5 * j, 1.0 * i, -10.0 + 2.5 * k), identity);
""", cd=(0.85, 0.45, 0.3))
    return finish(s, b, about="""\
4096 small convex cups (a hull of two octagons, 0.6 and 0.95 in radius, a metre apart) in 16 layers a metre
apart, which fall into one pile: a test of many small hulls.""")


@sample("Benchmark", "Convex Pile", SOURCE, frames=600)
def convex_pile(s):
    points = complex_hull_points(2.0)
    b = Bodies(s.tag)
    b.ground(250.0)
    b.stream("rocks", b.hull("rocks", points, note="b3CreateComplexHull( 2 ): the hull of 32 points of radius 2 "
                                                   "from a fixed LCG (seed 42), the same for every rock"),
             """\
// 80 layers of 8 x 8 rocks, 4 m apart: a grid tall enough to collapse into a pile.
float amplitude = 2.0, scatter = 2.0 * amplitude;
for (int layer = 0; layer < 80; ++layer)
    for (int z = 0; z < 8; ++z)
        for (int x = 0; x < 8; ++x)
            body(set((x - 4.0) * scatter, amplitude + 2.0 * amplitude * layer, (z - 4.0) * scatter), identity);
""", cd=(0.55, 0.6, 0.65))
    return finish(s, b, about="""\
5120 large convex rocks (each the hull of 32 random points on a sphere of radius 2, the same rock every
time) stacked 80 layers high in a grid and dropped to collapse into one pile. Ported from PEEL.""")


def thin_box_drop(b, grid, first, spacing):
    """The thin boxes CreateMeshDropBenchmark and stability.c's CreateMeshDrop throw onto their wave mesh: a grid x
    grid square `spacing` apart from `first` along x and z, 5 m up, each with random starting velocities. They collide
    with the mesh only (collision_categorybits 2, collision_maskbits 1)."""
    b.stream("boxes", b.box("boxes", 0.02, 0.2, 0.04), f"""\
// A {grid} x {grid} grid {num(spacing)} m apart over the mesh, 5 m up, each with random starting velocities: per body
// RandomVec3Uniform( -1, 1 ) then ( -5, 5 ), the samples' generator from seed 3963634789 (the g_randomSeed both mesh
// drops set).
int seed = {vex_seed(3963634789)}, index = 0;
for (int i = 0; i < {grid}; ++i) for (int j = 0; j < {grid}; ++j) {{
    int pt = body(set({num(first)} + {num(spacing)} * i, 5.0, {num(first)} + {num(spacing)} * j), identity);
    setpointattrib(0, "v", pt, random_vec3(seed, {{-1, -1, -1}}, {{1, 1, 1}}));
    setpointattrib(0, "w", pt, random_vec3(seed, {{-5, -5, -5}}, {{5, 5, 5}}));
    setpointattrib(0, "Cd", pt, hsvtorgb(set(index / {float(grid * grid)}, 0.55, 0.95)));
    index += 1;
}}
""", note="b3MakeBoxHull( 0.02, 0.2, 0.04 ), rolling resistance 0.1", rollingresistance=0.1, collision_categorybits=2,
             collision_maskbits=1)


def wave_drop_mesh(b, cells):
    """The mesh both mesh drops throw their boxes on: b3CreateWaveMesh( cells, cells, 1, 0.5, 0.1, 0.2 ), collision
    category 1."""
    b.mesh("wave", [b.wave_mesh("wave", cells, cells, 1.0, 0.5, 0.1, 0.2,
                                note=f"b3CreateWaveMesh( {cells}, {cells}, 1, 0.5, 0.1, 0.2 ): a {cells} m square "
                                     "wave mesh centred on the origin.")], collision_categorybits=1)


MESH_DROP_ATTRIBS = {"collision_categorybits": -1, "collision_maskbits": -1, "rollingresistance": 0.0}


@sample("Benchmark", "Mesh Drop", SOURCE, frames=300)
def mesh_drop(s):
    cells, border, grid = 120, 10, 100
    spacing = (cells - 2 * border) / grid
    b = Bodies(s.tag, MESH_DROP_ATTRIBS)
    wave_drop_mesh(b, cells)
    # Centred over the mesh, a 10 m border left.
    thin_box_drop(b, grid, 0.5 * spacing * (1 - grid), spacing)
    return finish(s, b, about=f"""\
{grid * grid} thin boxes thrown down from 5 m with random velocities onto a {cells} m wave mesh. They do not
collide with each other, only with the mesh: a test of many small bodies against one large mesh. None
should fall through it (below y = -1).""")


TREE_COUNT = 50  # CreateTrees' bodyCount in the release build (BENCHMARK_DEBUG 0)


@sample("Benchmark", "Falling Trees", SOURCE, frames=600)
def falling_trees(s):
    # CreateTrees100: a tree is 22 six-sided cylinders stacked up one body, each 0.95 the radius of the one below.
    hulls, y, r, length = [], 1.0, 0.75, 1.5
    for _ in range(22):
        hulls.append((length + 2.0 * r, r, y - r))
        y += length + 2.0 * r
        r *= 0.95
    # b3Body_ApplyMassFromShapes: the hulls' centre of mass, on the body's y axis (a hexagonal prism's volume is
    # 3 sqrt(3) / 2 r^2 h, at its middle).
    volume = sum(h * rad * rad for h, rad, _ in hulls)
    centre_y = sum(h * rad * rad * (y0 + 0.5 * h) for h, rad, y0 in hulls) / volume
    b = Bodies(s.tag, {"sleepthreshold": 0.05})
    b.mesh("ground", [b.wave_mesh("ground", 150, 200, 1.0, 0.4, 0.05, 0.1,
                                  note="b3CreateWaveMesh( 150, 200, 1, 0.4, 0.05, 0.1 ): a 150 x 200 m wave mesh, "
                                       "0.4 m high")])
    shape = b.parts("trees", [(f"hull{i}", b.cylinder(f"trees_hull{i}", h, rad, y0, 6))
                              for i, (h, rad, y0) in enumerate(hulls)])
    b.stream("trees", shape, f"""\
// {TREE_COUNT} trees in a row along z, 3 m apart from z = -70, each standing on its body's origin 1 m up and
// already falling: spun about z at 0.25 to 0.5 rad/s, every other one the other way, its base at rest (v is
// the spin times the centre of mass's {num(centre_y)} m above the origin).
float spin = -0.5;
for (int i = 0; i < {TREE_COUNT}; ++i) {{
    int pt = body(set(0.0, 1.0, -70.0 + 3.0 * i), identity);
    float w = (0.5 + 0.5 * i / {TREE_COUNT}.0) * spin;
    setpointattrib(0, "w", pt, set(0.0, 0.0, w));
    setpointattrib(0, "v", pt, set(-w * {num(centre_y)}, 0.0, 0.0));
    spin = -spin;
}}
""", cd=(0.45, 0.7, 0.35), note="22 hulls b3CreateCylinder( l + 2r, r, y - r, 6 ) on one body, density 1, "
                                "friction 0.9, rolling resistance 0.05, sleep threshold 0.2",
             density=1.0, friction=0.9, rollingresistance=0.05, sleepthreshold=0.2)
    return finish(s, b, about=f"""\
{TREE_COUNT} trees, each a stack of 22 six-sided cylinders on one body (54 m tall, thinner towards the top),
in a row on a wave mesh, already toppling sideways about their bases, every other one the other way and
the later ones faster. They crash down across the mesh and roll to a stop: many hulls per body, and long
bodies touching a mesh over many triangles.""",
                  ported="""\
each tree is the 22 hulls as named pieces of one packed shape (bullet_georep concave: Bodies.parts). The
sample's Height Field checkbox (the same waves as a height field) and its 50 and 25 cm grids are left
out: this is its starting 100 cm wave mesh. Against Box3D (the sample stepped by a program linked with
Box3D) the trees fall the same way to within 1 mm for the first second; as they land a few roll off
differently, so at rest half are within 5 cm of Box3D's and the furthest 2.2 m away. All are asleep
on frame 524 (Box3D's on 402).""",
                  try_="give the trees more spin: the 0.5 in trees_points.")


@sample("Benchmark", "Spinner", SOURCE, frames=600)
def spinner(s):
    radius, half_depth, y_center, segments = 12.0, 1.0, 12.0, 90
    half_length = 0.5 * radius
    b = Bodies(s.tag, {"enablesleep": 1})
    b.mesh("drum", [b.drum_mesh("drum", radius, half_depth, segments, offset=(0.0, y_center, 0.0),
                                note=f"CreateInwardCylinderMesh( {num(radius)}, {num(half_depth)}, {num(y_center)}, "
                                     f"{segments} ), friction 0.1: an inward facing cylinder capped on both ends, axis "
                                     "along z. Every triangle faces the axis, which holds the contents in.")],
           friction=0.1)
    b.stream("paddle", b.box("paddle", 0.3, half_length + 0.1, half_depth + 0.1),
             f"body({{0, {num(y_center - half_length)}, 0}}, identity);", cd=(0.9, 0.6, 0.2),
             note="a bar 12.2 m long on a motor at its middle, friction 0, no sleeping", friction=0.0, enablesleep=0)
    b.stream("balls", b.sphere("balls", 0.2), f"""\
// 1500 small balls in a grid from the cylinder's low side, filling z, then x, then y, as the sample does.
float spacing = 0.55, yStart = 2.0, radius = 0.2;
float chordHalfWidth = sqrt({num(radius * radius)} - ({num(y_center)} - yStart) * ({num(y_center)} - yStart));
float xLimit = chordHalfWidth - 2.0 * spacing, zLimit = {num(half_depth)} - 2.0 * radius;
float x = -xLimit, y = yStart, z = -zLimit;
for (int i = 0; i < 1500; ++i) {{
    body(set(x, y, z), identity);
    z += spacing;
    if (z > zLimit) {{
        z = -zLimit;
        x += spacing;
        if (x > xLimit) {{
            x = -xLimit;
            y += spacing;
        }}
    }}
}}
""", cd=(0.4, 0.65, 0.9), note="radius 0.2, density 0.25, friction 0.1, bounce 0.1", density=0.25, friction=0.1,
             bounce=0.1)
    return finish(s, b, about="""\
A paddle on a motor (8 rad/s, unlimited torque) churning 1500 small balls inside a closed cylinder of
radius 12, which is a mesh with its triangles facing the axis. The paddle's tip scrapes the floor.""",
                  ported="the motor joins the paddle to the drum's body, as in the sample, not to the world: a "
                         "joint's bodies do not collide, and the paddle is longer and wider than the drum (its "
                         "ends would catch on the floor and caps).",
                  try_="lower Max Motor Torque on the motor node until the balls stall the paddle.",
                  joints=[node("revolute", "motor", enable_motor=1, motor_speed=math.degrees(8.0),
                               max_motor_torque=1.0e9)],
                  lines=[("drum", (0, y_center - half_length, 0), "paddle0", (0, y_center - half_length, 0), "motor")])


@sample("Benchmark", "Washer", SOURCE, frames=900)
def washer(s):
    grid, a = 20, 0.2
    b = Bodies(s.tag, {"animated": 0})
    b.ground(60.0)
    drum = create(b.geo, "attribwrangle", "drum_shape")
    set_parm(drum, "class", 0)
    set_parm(drum, "snippet", VEX_FUNCTIONS + POLYGON_FUNCTIONS + MESH_FUNCTIONS + """\
// CreateWasher's drum in its body's frame: a ring of 36 wall hulls between radii 16 and 18, 20 m deep along z, each
// spanning 10 degrees (a tenth of that past each end, so neighbours overlap), and 4 paddles between radii 14 and 16
// on every ninth. Each hull is b3CreateHull of 8 points, a named piece of one packed shape (bullet_georep concave).
float r0 = 14.0, r1 = 16.0, r2 = 18.0;
vector nd = {0, 0, -10}, pd = {0, 0, 10};
float angle = PI / 18.0;
vector4 q = axis_angle({0, 0, 1}, angle), qo = axis_angle({0, 0, 1}, 0.1 * angle);
vector u1 = {1, 0, 0};
for (int i = 0; i < 36; ++i) {
    vector u2 = i == 35 ? set(1.0, 0.0, 0.0) : qrotate(q, u1);
    vector a1 = qrotate(qinvert(qo), u1), a2 = qrotate(qo, u2);
    hull_points(sprintf("wall%d", i), array(nd + r1 * a1, nd + r2 * a1, nd + r1 * a2, nd + r2 * a2,
                                            pd + r1 * a1, pd + r2 * a1, pd + r1 * a2, pd + r2 * a2));
    if (i % 9 == 0)
        hull_points(sprintf("paddle%d", i / 9), array(nd + r0 * u1, nd + r1 * u1, nd + r0 * u2, nd + r1 * u2,
                                                       pd + r0 * u1, pd + r1 * u1, pd + r0 * u2, pd + r1 * u2));
    u1 = u2;
}
""")
    b.stream("drum", (drum, "concave"), """\
// The kinematic drum (active 0, animated 1): it starts at (0, 21, 0) turning at 25 degrees a second about z, with a
// small drift of (0.001, -0.002, 0) m/s, and nothing changes its velocity. A kinematic body has no mass, so it turns
// about its origin.
int pt = static_body({0, 21, 0} + {0.001, -0.002, 0} * @Time, quaternion(radians(25.0) * @Time, {0, 0, 1}));
setpointattrib(0, "animated", pt, 1);
""", cd=(0.55, 0.6, 0.65), note="40 hulls on one kinematic body", animated=1)
    b.stream("cubes", b.box("cubes", a, a, a), f"""\
// A {grid} x {grid} x {grid} block of cubes {num(4 * a)} m apart inside the drum.
for (int i = 0; i < {grid}; ++i)
    for (int j = 0; j < {grid}; ++j)
        for (int k = 0; k < {grid}; ++k)
            body(set({num(-2 * a * grid)} + {num(4 * a)} * i, {num(-2 * a * grid + 21)} + {num(4 * a)} * j,
                     {num(-2 * a * grid)} + {num(4 * a)} * k), identity);
""", cd=(0.85, 0.45, 0.3), note=f"b3MakeBoxHull( {num(a)}, {num(a)}, {num(a)} )")
    return finish(s, b, about=f"""\
A washing machine: {grid ** 3} small cubes tumbling in a kinematic drum of 40 hulls (a ring of walls and four
paddles) that turns at 25 degrees a second about z. The paddles lift the cubes, which fall back as they pass
the top: a test of many contacts against one moving body of many shapes.""",
                  ported="""\
the drum is an animated piece (active 0, animated 1) whose pose drum_points sets from the time, as Box3D's
kinematic body moves at its starting velocities. Its 40 hulls are named pieces of one packed shape
(bullet_georep concave). The drum is open at both ends, as in Box3D: cubes that reach an end fall out.
The pile tumbles as Box3D's does, not body for body: after 15 s 2780 cubes are out of the drum (Box3D:
2787) and their mean height is 11.4 m (11.1).""",
                  try_="turn it faster: the 25 in drum_points (and restart).")


@sample("Benchmark", "Junkyard", SOURCE, frames=900)
def junkyard(s):
    layers, radius = 24, 35.0
    b = Bodies(s.tag, {"animated": 0})
    b.ground(120.0)
    b.stream("walls_x", b.box("walls_x", 1.0, 8.0, 50.0), "static_body({-50, 7, 0}, identity);\n"
             "static_body({50, 7, 0}, identity);", cd=(0.55, 0.6, 0.65),
             note="four walls around the yard (in Box3D offset box hulls on the ground body)")
    b.stream("walls_z", b.box("walls_z", 50.0, 8.0, 1.0), "static_body({0, 7, -50}, identity);\n"
             "static_body({0, 7, 50}, identity);", cd=(0.55, 0.6, 0.65))
    b.stream("rocks", b.hull("rocks", rock_points(1.5), note="b3CreateRock( 1.5 ): the hull of 10 points on a "
                                                            "Fibonacci lattice, the same for every rock"),
             f"""\
// {layers} layers of 21 x 21 rocks, 4 m apart, from 25 m up.
for (int y = 0; y < {layers}; ++y)
    for (int x = 0; x <= 20; ++x)
        for (int z = 0; z <= 20; ++z)
            body(set(-40.0 + 4.0 * x, 4.0 * y + 25.0, -40.0 + 4.0 * z), identity);
""", cd=(0.6, 0.5, 0.4))
    b.stream("pusher", b.cylinder("pusher", 24.0, 4.0, 0.0, 16), f"""\
// The kinematic pusher (active 0, animated 1): a cylinder of radius 4 and 24 high, moved each step by
// b3Body_SetTargetTransform round a circle of radius {num(radius)} at -6 degrees a second (StepJunkyard), without
// turning. The pose at time T is the one set for the step ending at T.
float degrees = -6.0 * @Time;
vector2 cs = cossin(radians(degrees));
int pt = static_body(set({num(radius)} * cs[0], 0.0, {num(radius)} * cs[1]), identity);
setpointattrib(0, "animated", pt, 1);
""", cd=(0.75, 0.55, 0.85), note="b3CreateCylinder( 24, 4, 0, 16 ) on a kinematic body", animated=1)
    return finish(s, b, about=f"""\
A junkyard: {layers * 21 * 21} rocks dropped into a walled yard, where a tall kinematic cylinder ploughs
round a circle of radius {num(radius)} through the pile at 6 degrees a second (a turn a minute). A test of
a large pile of hulls pushed by a moving body.""",
                  ported="""\
the pusher is an animated piece (active 0, animated 1) posed from pusher_points, as the sample's
b3Body_SetTargetTransform each step. The pile settles as Box3D's does, not body for body: after 15 s the
rocks' mean height is 8.55 m (Box3D: 8.63), and 23 have been thrown over the walls (Box3D: 19).""",
                  try_="fewer layers (the layers count in benchmark.py) for a lighter scene.")


@sample("Benchmark", "Chains", SOURCE, frames=600)
def chains(s):
    grid, links, extent = 25, 4, 0.25
    b = Bodies(s.tag, {"enablesleep": 0, "airdensity": 0.0, "windlift": 0.0, "windmaxspeed": 10.0,
                       "wind": (0.0, 0.0, 0.0)})
    b.mesh("wave", [b.wave_mesh("wave", 80, 80, 1.0, 0.5, 0.05, 0.01,
                                note="b3CreateWaveMesh( 80, 80, 1, 0.5, 0.05, 0.01 ): an 80 m square wave mesh "
                                     "centred on the origin.")])
    b.stream("links", b.capsule("links", extent, 0.125), f"""\
// {grid} x {grid} chains 2 m apart, each {links} capsule links hanging down from y = 3.5: the top link static, the
// others dynamic. Chain c's links are chain<c>_0 (top) to chain<c>_{links - 1}; the bottom one takes the wind.
for (int row = 0; row < {grid}; ++row)
    for (int column = 0; column < {grid}; ++column)
        for (int i = 0; i < {links}; ++i) {{
            vector p = set(-{grid}.0 + 2.0 * row, (1.0 - 2.0 * i) * {num(extent)} + 3.0, -{grid}.0 + 2.0 * column);
            int pt = i == 0 ? static_body(p, identity) : body(p, identity);
            setpointattrib(0, "name", pt, sprintf("chain%d_%d", row * {grid} + column, i));
            if (i == {links - 1}) {{  // b3Shape_ApplyWind( shape, wind, 1, 1, 20 ): Box3D's wind with lift
                setpointattrib(0, "airdensity", pt, 1.225);
                setpointattrib(0, "windlift", pt, 1.0);
                setpointattrib(0, "windmaxspeed", pt, 20.0);
                setpointattrib(0, "Cd", pt, {{0.9, 0.6, 0.2}});
            }}
        }}
""", cd=(0.6, 0.62, 0.66), note=f"b3Capsule {{ (0, -{num(extent)}, 0), (0, {num(extent)}, 0), 0.125 }}")
    joints = f"""\
// A spherical joint between each pair of links in a chain, where they meet (frame A 0.25 below the upper link's
// centre, frame B 0.25 above the lower one's).
for (int c = 0; c < {grid * grid}; ++c) {{
    vector top = set(-{grid}.0 + 2.0 * (c / {grid}), 3.0, -{grid}.0 + 2.0 * (c % {grid}));
    for (int i = 1; i < {links}; ++i)
        joint(sprintf("chain%d_%d", c, i - 1), top + set(0, 0.5 - 0.5 * i, 0), sprintf("chain%d_%d", c, i),
              top + set(0, 0.5 - 0.5 * i, 0), "links");
}}
"""
    step = wind_step("20.0", s.frames, lag=1, about="""\
// Chains' Step(): before each step the wind on every chain's bottom link, 20 m/s along x plus a noise. The step
// that makes frame F is Step() call F - 1.""")
    return finish(s, b, about=f"""\
{grid * grid} short chains of {links} capsules hanging from static top links over a wave mesh, the joints
spherical with a soft spring (1 Hz) and a friction motor (1 N m). A 20 m/s wind that wanders a little
blows on each chain's bottom link (orange) only: Box3D's wind with lift (airdensity 1.225, windlift 1,
windmaxspeed 20). The springs keep the chains hanging nearly straight: the bottom links swing about
18 cm downwind, then settle 7 cm out, nudged about by the wind's noise. No sleeping.""",
                  ported="""\
the sample's wind noise (its random numbers) is listed in the step script, which writes the wind
before each step. The bottom links follow Box3D's (the sample stepped by a program linked with Box3D)
to 0.01 mm through frame 600.""",
                  try_="a stronger wind: speed in the step wrangle of step_script (inside the DOP network), with a "
                       "higher windmaxspeed on the bottom links in links_points, which caps the air's speed at 20.",
                  joints=[node("spherical", "links", enable_spring=1, stiffness=1.0, damping_ratio=0.7,
                               enable_motor=1, max_motor_torque=1.0)],
                  lines=[joints], step=step)


@sample("Benchmark", "Explosion", SOURCE, frames=300)
def explosion(s):
    n = 16
    b = Bodies(s.tag)
    b.mesh("ground", [b.grid_mesh("ground", 40, 40, 1.0, note="b3CreateGridMesh( 40, 40, 1 ): a flat 40 x 40 mesh at "
                                  "y = 0, walled by four box hulls on the same static body.")])
    b.stream("walls_x", b.box("walls_x", 20.0, 1.0, 0.1), "static_body({0, 1, -20}, identity);\n"
             "static_body({0, 1, 20}, identity);", cd=(0.55, 0.6, 0.65),
             note="b3MakeTransformedBoxHull( 20, 1, 0.1 ) at z = -20 and 20, on the mesh's body in Box3D")
    b.stream("walls_z", b.box("walls_z", 0.1, 1.0, 20.0), "static_body({-20, 1, 0}, identity);\n"
             "static_body({20, 1, 0}, identity);", cd=(0.55, 0.6, 0.65))
    b.stream("cylinders", b.cylinder("cylinders", 0.5, 0.2, 0.0, 15), f"""\
// A {2 * n + 1} x {2 * n + 1} grid of upright cylinders 1 m apart, standing on the mesh.
for (int i = -{n}; i <= {n}; ++i)
    for (int k = -{n}; k <= {n}; ++k)
        body(set(i, 0.0, k), identity);
""", cd=(0.9, 0.6, 0.2), note="b3CreateCylinder( 0.5, 0.2, 0, 15 ): 15 sides, which Box3D picks over 16 to avoid "
                              "manifold degeneracies")
    b.explode((0.0, -4.0, 0.0), 16.0, 0.0, 1000.0, shape_scale=2.0)
    return finish(s, b, about=f"""\
{(2 * n + 1) ** 2} small cylinders (hulls of 15 sides) standing in a grid on a walled grid mesh, blown upward by
an explosion 4 m under the middle of the floor: every cylinder within 16 m of it gets a push of 1000 N s per
square metre it shows the blast, twice over (each shape's explosionScale is 2), away from the blast through
its nearest point. The middle ones fly highest; they rain back down and scatter against the walls.""",
                  ported="""\
the sample waits for its Explode button; here it goes off before the first frame (the explode wrangle in
the bodies object gives each cylinder the push b3World_Explode would, from its polygons: Box3D's hull
mass, nearest point and projected area). The cylinders stand at rest on the floor, as when the button
is pressed. The Magnitude slider is Impulse per Area. The pushes are Box3D's (the sample stepped by a
program linked with Box3D) within 1 mm/s and 1% of the spin; the middle cylinders follow Box3D's to
2 mm, and the others part from it as they hit each other in the air, landing up to 1 m away.""",
                  try_="the Explosion settings on the bodies object's Sample tab: raise Impulse per Area (the "
                       "slider goes to 2000), move the Centre up into the grid, or add a Falloff.")



DESTRUCTION_GRID = 20  # m_gridCount in the release build (m_small false)
DESTRUCTION_EXTENT = 2.5  # m_extent
DESTRUCTION_EVERY = 140  # spawnStep


@sample("Benchmark", "Destruction", SOURCE, frames=600)
def destruction(s):
    n, every = DESTRUCTION_GRID, DESTRUCTION_EVERY
    a = DESTRUCTION_EXTENT / n
    rng = XorShift()  # the first batch's size, for the note
    first_count = sum(rng.int_range(1, 2) != 1 for _ in range(n ** 3))
    b = Bodies(s.tag, {"rbdbullet_emit": 0, "life": 1.0e6})
    b.mesh("ground", [b.grid_mesh("ground", 40, 40, 1.0, note="b3CreateGridMesh( 40, 40, 1 ): a flat 40 x 40 mesh at "
                                                             "y = 0")])
    b.stream("boxes", b.box("boxes", 0.8 * a, 0.8 * a, 0.8 * a), f"""\
// Spawn(): a {n} x {n} x {n} grid of boxes {num(2 * a)} m apart standing on the mesh, each cell left empty where
// RandomIntRange( 1, 2 ) is 1, made again every {every} steps with new cells: the samples' generator runs on through
// every spawn, so batch b starts {n ** 3} b numbers in. The first batch is the scene's bodies, on the first frame
// (rbdbullet_emit 0: the solver makes them once); the next are added on frames {1 + every}, {1 + 2 * every}, ... where
// Emit RBDs makes them (rbdbullet_emit 1). A batch lives {every} steps (life), so the last batch is gone as the next
// is made, as the sample's DestroyBodies().
void spawn(int batch; int emit) {{
    int seed = 12345;
    for (int skip = 0; skip < batch * {n ** 3}; ++skip)
        random_int(seed);
    for (int i = 0; i < {n}; ++i)
        for (int j = 0; j < {n}; ++j)
            for (int k = 0; k < {n}; ++k) {{
                if (random_int_range(seed, 1, 2) == 1)
                    continue;
                vector p = set(2.0 * i - {n} + 1.0, 2.0 * j + 1.0, 2.0 * k - {n} + 1.0) * {num(a)};
                setpointattrib(0, "rbdbullet_emit", body(p, {{0, 0, 0, 1}}), emit);
            }}
}}
int frame = int(@Frame) - 1;
if (frame == 0)
    spawn(0, 0);
else if (frame % {every} == 0)
    spawn(frame / {every}, 1);
""", cd=(0.9, 0.6, 0.2), note=f"b3MakeBoxHull( {num(0.8 * a)} ): boxes 0.2 m across, a new batch every {every} frames",
             life=(every - 0.5) / 60.0)
    b.explode((0.0, 2.0 * DESTRUCTION_EXTENT, 0.0), DESTRUCTION_EXTENT, 0.5 * DESTRUCTION_EXTENT, 1000.0)
    return finish(s, b, about=f"""\
A {DESTRUCTION_EXTENT * 2:g} m cube of {first_count} small boxes (a {n} x {n} x {n} grid with about half its
cells empty) standing on a grid mesh, blown apart as it is made by an explosion 5 m up, over its top: full
strength within 2.5 m, fading to nothing 1.25 m further. Every {every} steps the boxes are removed and a new
cube, with other cells empty, is made and blown up again: Box3D's benchmark of making, exploding and removing
thousands of bodies at once.""",
                  ported=f"""\
the first batch is the scene's bodies; the later ones are emitted by the Box3D Solver SOP's Emit RBDs
(their boxes' rbdbullet_emit 1 on their frame). Every batch is removed by the solver's aging (Enable
Aging, Output tab): a box's life is {every} steps less half of one, so a batch dies as the next is made. The
explosion is the explode wrangle in the bodies object, giving each batch's boxes the push b3World_Explode
gives them as they are made. The spawn and destroy timings the sample prints are dropped. Against Box3D
(the sample stepped by a program linked with Box3D) each batch has the same boxes and the same pushes, to
0.01 mm/s; the boxes follow Box3D's to 3 cm for the first 10 frames of a batch, then part from it as
thousands of them collide (after a second, half are within 15 to 35 cm of Box3D's).""",
                  try_="the Explosion settings on the bodies object's Sample tab: more Impulse per Area, or the "
                       "Centre lower, into the cube.",
                  emit=True, solver={"enableaging": 1})

# shared/benchmarks.c's Static Floor sizes in the debug build (BENCHMARK_DEBUG): the release build's floor is
# 1000 x 1000 boxes (a million static bodies), its spheres 100, one every 5 steps.
STATIC_FLOOR_CELL_SIZE, STATIC_FLOOR_GRID, STATIC_FLOOR_SPHERES, STATIC_FLOOR_DROP_INTERVAL = 10.0, 32, 16, 8


@sample("Benchmark", "Large World", SOURCE, frames=300)
def large_world(s):
    cell, grid, spheres, interval = STATIC_FLOOR_CELL_SIZE, STATIC_FLOOR_GRID, STATIC_FLOOR_SPHERES, \
        STATIC_FLOOR_DROP_INTERVAL
    half_span = 0.5 * cell * grid
    side = math.ceil(math.sqrt(spheres))
    inset = 0.1 * 2.0 * half_span
    usable = 2.0 * half_span - 2.0 * inset
    drops = []
    for k in range(spheres):
        x = -half_span + inset + (k % side + 0.5) * (usable / side)
        z = -half_span + inset + (k // side + 0.5) * (usable / side)
        # StepLargeWorld before step number interval * (k + 1): made after that many steps, the frame after them.
        drops.append((interval * (k + 1) + 1, (x, 1.5, z)))
    b = Bodies(s.tag, {"rbdbullet_emit": 0})
    b.stream("floor", b.box("floor", 0.5 * cell, 0.25, 0.5 * cell), f"""\
// A {grid} x {grid} floor of static boxes, a body each, {num(cell)} m square and 0.5 m thick, their middles at y = 0.
for (int i = 0; i < {grid}; ++i)
    for (int j = 0; j < {grid}; ++j)
        static_body(set({num(-half_span)} + (i + 0.5) * {num(cell)}, 0.0, {num(-half_span)} + (j + 0.5) * {num(cell)}),
                    identity);
""", cd=(0.55, 0.6, 0.65), note="invokeContactCreation on each (the solver's statics act so)")
    frames = ", ".join(str(f) for f, _ in drops)
    points = ", ".join(vec(p) for _, p in drops)
    b.stream("spheres", b.sphere("spheres", 0.5), f"""\
// StepLargeWorld: a sphere every {interval} steps, {spheres} in all, on a {side} x {side} grid over the floor's
// inner 80%, 1.5 m up. Each appears on its frame, where Emit RBDs makes it (rbdbullet_emit 1).
int frames[] = array({frames});
vector at[] = array({points});
foreach (int i; int f; frames)
    if (int(@Frame) == f) body(at[i], identity);
""", cd=(0.85, 0.45, 0.3), rbdbullet_emit=1)
    return finish(s, b, about=f"""\
A floor of {grid * grid} static boxes, a body each ({grid} x {grid}, {num(cell)} m square), with a sphere dropped
onto it every {interval} steps until there are {spheres}. Box3D's benchmark of a broad phase filled with static
shapes once (every one asks for contacts when made, invokeContactCreation) and then seeing only a few moving
bodies each step. Each sphere falls 1 m and comes to rest on its box.""",
                  ported=f"""\
the floor and the drops are the sample's debug-build sizes ({grid} x {grid} boxes, {spheres} spheres every
{interval} steps); its release build has a million floor boxes and 100 spheres, one every 5 steps.
The Box3D Solver SOP's Emit RBDs makes each sphere on the frame after StepLargeWorld adds it; each comes
to rest on its box at y = 0.75.""",
                  try_=f"a larger floor: STATIC_FLOOR_GRID in benchmark.py ({grid} now), and see how the solve time "
                       "changes with the static count.",
                  emit=True)


SLEEP_PYRAMIDS = 10  # SLEEP_PYRAMID_COUNT
SLEEP_BASE = 20  # CreateSleep's baseCount in the release build (BENCHMARK_DEBUG 0)


@sample("Benchmark", "Sleep", SOURCE, frames=900)
def sleep(s):
    per_pyramid = SLEEP_BASE * (SLEEP_BASE + 1) // 2
    base_width = float(SLEEP_BASE)  # 2 * extent * baseCount, extent 0.5
    pitch = base_width + 4.0
    span = pitch * (SLEEP_PYRAMIDS - 1)
    b = Bodies(s.tag, {"awake": 1, "sleepthreshold": 0.05})
    b.stream("ground", b.box("ground", 0.5 * span + base_width, 1.0, 4.0), "static_body({0, -1, 0}, identity);",
             cd=(0.35, 0.36, 0.38), note=f"b3MakeBoxHull( {num(0.5 * span + base_width)}, 1, 4 ) at (0, -1, 0): "
                                         "a long ground under the row of pyramids")
    b.stream("boxes", b.box("boxes", 0.5, 0.5, 0.5), f"""\
// CreateSleepPyramid: {SLEEP_PYRAMIDS} pyramids of unit boxes in a row along x, {SLEEP_BASE} on the bottom row
// ({per_pyramid} bodies each), {num(pitch)} m apart. Each pyramid's first box (bottom left) is its body A.
for (int k = 0; k < {SLEEP_PYRAMIDS}; ++k) {{
    float centre_x = {num(-0.5 * span)} + k * {num(pitch)} - {num(0.5 * base_width)};
    for (int i = 0; i < {SLEEP_BASE}; ++i)
        for (int j = i; j < {SLEEP_BASE}; ++j)
            body(set((i + 1.0) * 0.5 + (j - i) + centre_x, (2.0 * i + 1.0) * 0.5, 0.0), identity);
}}
""", cd=(0.9, 0.6, 0.2), note="sleep threshold 1 m/s", sleepthreshold=1.0)
    return finish(s, b, about=f"""\
A stress test of waking and sleeping: {SLEEP_PYRAMIDS} pyramids of {per_pyramid} unit boxes in a row, each its
own island once it settles. Every step the sample wakes the first pyramid it finds asleep (by its bottom
left box), so as soon as a pyramid falls asleep it is woken again and has to settle back to sleep. All ten
fall asleep together after half a second, then are woken one a step, and so on round: watch the boxes'
awake attribute in the Geometry Spreadsheet.""",
                  ported="""\
the sample wakes a pyramid by making a filter joint between its bottom left box and the box above it
and destroying it at once (which also makes Box3D split the island again). Here step_script (in the DOP
network, a SOP Solver before the Box3D Solver) sets awake 1 on that box, which wakes its island the same
way, before the step, as StepSleep does. Against Box3D (the sample stepped by a program linked with
Box3D) every pyramid falls asleep on frame 31 and the wakes come in the same order, but a pyramid woken
here sleeps again a step sooner: 290 wakes in 900 frames against Box3D's 281. Box3D woken by
b3Body_SetAwake instead of the joint does the same as here, wake for wake. The boxes stay within 3 mm
of Box3D's.""",
                  try_="watch the step time in the Performance Monitor as pyramids sleep and wake.",
                  step=f"""\
// StepSleep: the first pyramid whose body A (its first box) the last step left asleep is woken, one per step.
if (startswith(s@name, "boxes")) {{
    int index = atoi(s@name[5:]);
    if (index % {per_pyramid} == 0) {{
        int first = -1;
        for (int k = 0; k < {SLEEP_PYRAMIDS} && first < 0; ++k) {{
            int a = findattribval(0, "point", "name", sprintf("boxes%d", k * {per_pyramid}));
            if (point(0, "awake", a) == 0) first = k;
        }}
        if (first == index / {per_pyramid}) i@awake = 1;
    }}
}}""")


RAIN_GRID_SIZE = 15.0  # RAIN_GRID_SIZE
RAIN_GRID_COUNT = 10  # RAIN_GRID_COUNT in the release build
RAIN_GROUP_SIZE = 3  # RAIN_GROUP_SIZE in the release build
RAIN_DELAY = 0x2F  # StepRain's delay, a mask on the step count
RAIN_FRAMES = 600
NEVER = 1 << 30


def rain_people(frames):
    """StepRain's groups: the call at step count s (when s & delay is 0) makes a column of groups, the next free column
    for the first RAIN_GRID_COUNT calls and then the oldest, destroyed first. Returns [(position, groupIndex, born,
    dies)], the frames the bodies are enabled and removed on: the call at step count s comes before the step that
    makes frame s + 2."""
    n = RAIN_GRID_COUNT
    span = RAIN_GRID_SIZE * n
    calls = [s for s in range(frames - 1) if s & RAIN_DELAY == 0]
    people = []
    for k, s in enumerate(calls):
        column = k if k < n else (k - n) % n
        for row in range(n):
            for i in range(RAIN_GROUP_SIZE):
                position = (-0.5 * span + RAIN_GRID_SIZE * (column + 0.5) + 0.75 * i, 20.0,
                            -0.5 * span + RAIN_GRID_SIZE * (row + 0.5))
                dies = calls[k + n] + 2 if k + n < len(calls) else NEVER
                people.append((position, row * n + column, s + 2, dies))
    return calls, people


@sample("Benchmark", "Rain", SOURCE, frames=RAIN_FRAMES)
def rain(s):
    n, size = RAIN_GRID_COUNT, RAIN_GRID_SIZE
    calls, people = rain_people(RAIN_FRAMES)
    b = Bodies(s.tag, {"collision_groupindex": 0, "enabled": 1, "born": 0, "dies": NEVER})
    cells = ", ".join(vec((-0.5 * size * n + size * (i + 0.5), 0.0, -0.5 * size * n + size * (j + 0.5)))
                      for i in range(n) for j in range(n))
    grid = b.grid_mesh("grid", 8 * n, 8 * n, size / 8.0, note=f"{n * n} copies of b3CreateGridMesh( 8, 8, "
                       f"{num(size / 8.0)} ), side by side as the cells' bodies are: one {8 * n} x {8 * n} grid")
    torus = b.torus_mesh("torus", 16, 16, 0.25 * size, 1.0, note="b3CreateTorusMesh( 16, 16, 3.75, 1 ): a ring "
                         "standing in the xy plane, half under the floor")
    centres = create(b.geo, "attribwrangle", "cell_centres")
    set_parm(centres, "class", 0)
    set_parm(centres, "snippet", f"vector at[] = array({cells});\nforeach (vector p; at) addpoint(0, p);\n")
    copies = create(b.geo, "copytopoints", "tori")
    copies.setInput(0, torus)
    copies.setInput(1, centres)
    ring = create(b.geo, "name", "tori_named")
    ring.setInput(0, copies)
    set_parm(ring, "name1", "grid")  # one body with the grid
    b.mesh("floor", [grid, ring], note="each cell is a static body with a grid and a torus mesh shape; here one "
           "body of them all")
    crowd = Humans(b, [(p, g) for p, g, _, _ in people], friction_torque=5.0, hertz=1.0, damping_ratio=0.7,
                   extra={"born": [t for _, _, t, _ in people], "dies": [t for _, _, _, t in people],
                          "enabled": [int(t == 2) for _, _, t, _ in people]})
    return finish(s, b, about=f"""\
Ragdolls rain onto a floor of {n} x {n} cells, each a grid mesh with a torus ring half buried in it. Every
{RAIN_DELAY + 1} steps or so (steps 0, 16, 64, 80, ...) a column of {n} groups of {RAIN_GROUP_SIZE} ragdolls
({n * RAIN_GROUP_SIZE} people) is made 20 m up, a column further along each time. Once every column has one, each new
column replaces the one made {n} drops ago, whose ragdolls are removed first. Box3D's benchmark of making
and destroying jointed bodies while a crowd of them piles up.""",
                  ported=RAGDOLL_PORTED + f"""
The ragdolls are all in the scene from the start, left out of the simulation (enabled 0, 20 m up) until the
frame their column is made on, and removed (dead) when it is replaced: step_script sets enabled and dead from
each body's born and dies frames, as the sample's StepRain makes and destroys them before a step. The
{len(people)} people ({len(people) * 12} bones) of the {len(calls)} drops in {RAIN_FRAMES} frames are all there. The floor's cells
are one static body. The joint tuning line the sample has is commented out. Against Box3D (the sample
stepped by a program linked with Box3D) the ragdolls are made on the same frames and follow it to 1 cm
while they fall (until frame 100 for the first column, 420 for the first replacement); once they land on
the rings they part from it, as in Falling Ragdolls.""",
                  try_="scrub past frame 322, when the first column is replaced; the joint nodes' Max Motor Torque "
                       "and Stiffness are live as in the Ragdoll samples.",
                  joints=crowd.nodes(), lines=[crowd.lines_vex()], step="""\
// StepRain: a column is made (its ragdolls enabled) or destroyed (dead) before the step that makes this frame.
if (int(rint(@Frame)) >= i@born) i@enabled = 1;
if (int(rint(@Frame)) >= i@dies) i@dead = 1;
""")
