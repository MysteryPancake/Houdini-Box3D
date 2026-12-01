"""Box3D's Benchmark samples (samples/sample_benchmark.cpp, shared/benchmarks.c): the pyramids, the falling boxes, the
candy cups, the convex pile, the joint grid, the mesh drop, the spinner, and the washer and junkyard with their
kinematic bodies as animated pieces. Each is the C++ loop in VEX, at the sizes Box3D's release build uses."""

import math

from .common import (MESH_FUNCTIONS, POLYGON_FUNCTIONS, VEX_FUNCTIONS, Bodies, complex_hull_points, create, finish, num,
                     rock_points, sample, set_parm, vec, wind_step)
from .compound import baked_compound
from .human import Humans
from .joints import node

SOURCE = "sample_benchmark.cpp"

# NO_SLEEP: the sample turns sleeping off for the world (b3World_EnableSleeping): enablesleep 0 on every body, so
# nothing falls asleep and the step time stays the worst case.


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
    # Port notes: (see NO_SLEEP)
    return finish(s, b, about=f"""\
A pyramid of {count * (count + 1) // 2} unit boxes ({count} on the bottom row). It only stays up if the solver
copes with a tall stack, so it is a hard stacking test. Sleeping is off, so it keeps working the whole time.""")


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
A stepped pyramid of 2 m boxes, 15 layers high, each layer one box narrower than the one below. The boxes fall
onto each other and settle.""")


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
    # Port notes: (see NO_SLEEP)
    return finish(s, b, about=f"""\
A {rows} x {columns} field of small pyramids ({rows * columns * base * (base + 1) // 2} boxes in all) on one
ground. Each pyramid is its own island, so the solver can work on them in parallel. Sleeping is off.""")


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
    # Port notes: the spheres never collide with each other (category 2, mask ~2), as in the sample.
    return finish(s, b, about=f"""\
A {n} x {n} net of spheres joined by {2 * n * (n - 1)} ball joints, hung from its top row, which is held in
place, with no ground. It swings like a cloth. It is a heavy test for joints, so playback is slow.""",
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
{n * 64} boxes in a grid of 8 x 8 columns {n} high, all dropped at once. They land on each other and the ground
in one tumbling pile.""")


@sample("Benchmark", "Candy Cups", SOURCE, frames=600)
def candy_cups(s):
    sides, radius1, height1, radius2, height2 = 8, 0.6, 0.0, 0.95, 1.0
    points = []
    for i in range(sides):
        c, sn = math.cos(i * 2.0 * math.pi / sides), math.sin(i * 2.0 * math.pi / sides)
        points.append((radius1 * c, height1, radius1 * sn))
        points.append((radius2 * c, height2, radius2 * sn))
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
4096 small cup-shaped convex pieces in 16 layers, dropped into one pile. A test of many small convex shapes.""")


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
5120 large rock-shaped pieces (every rock is the same shape) stacked 80 layers high and dropped into one pile.
Based on a benchmark from PEEL.""")


def thin_box_drop(b, grid, first, spacing):
    """The thin boxes CreateMeshDropBenchmark and stability.c's CreateMeshDrop throw onto their wave mesh: a grid x
    grid square `spacing` apart from `first` along x and z, 5 m up, each with random starting velocities. They collide
    with the mesh only (collision_categorybits 2, collision_maskbits 1)."""
    b.stream("boxes", b.box("boxes", 0.02, 0.2, 0.04), f"""\
// A {grid} x {grid} grid {num(spacing)} m apart over the mesh, 5 m up, each with random starting velocities: v within
// 1 m/s and w within 5 rad/s on each axis (rand() of the body's index).
int index = 0;
for (int i = 0; i < {grid}; ++i) for (int j = 0; j < {grid}; ++j) {{
    int pt = body(set({num(first)} + {num(spacing)} * i, 5.0, {num(first)} + {num(spacing)} * j), identity);
    vector r = rand(index), s = rand(index + 0.5);  // three random numbers each
    setpointattrib(0, "v", pt, 2.0 * r - 1.0);
    setpointattrib(0, "w", pt, 10.0 * s - 5.0);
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
{grid * grid} thin boxes thrown down onto a {cells} m wave-shaped mesh. They only collide with the mesh, not
with each other, so this tests many small bodies against one large mesh. None should fall through it.""")


VILLAGE_GRID, VILLAGE_TILE, VILLAGE_BODY_GRID = 100, 4.0, 70  # CreateVillage's release sizes (BENCHMARK_DEBUG 0)

# The village's static body is turned about y by -1.15 pi, exactly (Box3D's b3MakeQuatFromAxisAngle uses approximate sines
# and is 0.19 degrees off, which moves the far tiles by 0.2 m): the tiles and props are laid out in the body's frame, the
# wave patches (separate bodies) in the world's.
VILLAGE_TURN = ((0.0, 1.0, 0.0), -1.15 * math.pi)
VILLAGE_FRAME = """// The compound's body at the origin, turned -1.15 pi about y: pieces are laid out in its frame.
vector4 frame = quaternion(-1.15 * PI, {0, 1, 0});
float half_span = 0.5 * %s * %s;
""" % (num(VILLAGE_TILE), VILLAGE_GRID)


@sample("Benchmark", "Village", SOURCE, frames=600)
def village(s):
    grid, tile, body_grid = VILLAGE_GRID, VILLAGE_TILE, VILLAGE_BODY_GRID
    b = Bodies(s.tag)
    baked_vex = VILLAGE_FRAME + f"""\
// The compound's tiles: a {grid} x {grid} grid of {num(tile)} x 1 x {num(tile)} boxes (their tops at y = 0), the tile
// at (i, j) taking a wave patch instead when i and j are both 8 mod 16 (those are the separate wave meshes). Every
// 8th tile of the rest also carries a prop: a sphere of radius 0.5 or, alternately, a capsule of radius 0.25 two metres
// long along x.
for (int i = 0; i < {grid}; ++i) {{
    float x = -half_span + (i + 0.5) * {num(tile)};
    for (int j = 0; j < {grid}; ++j) {{
        float z = -half_span + (j + 0.5) * {num(tile)};
        if (i % 16 == 8 && j % 16 == 8) continue;
        int tile_index = i * {grid} + j;
        vector c = set(x, -0.5, z);
        vector e = set({num(0.5 * tile)}, 0.5, {num(0.5 * tile)});
        prism(sprintf("tile%d", tile_index), array(
            c + set(-e.x, -e.y, -e.z), c + set(e.x, -e.y, -e.z),
            c + set(e.x, -e.y, e.z), c + set(-e.x, -e.y, e.z),
            c + set(-e.x, e.y, -e.z), c + set(e.x, e.y, -e.z),
            c + set(e.x, e.y, e.z), c + set(-e.x, e.y, e.z)));
        if (tile_index % 8 != 0) continue;
        if ((tile_index / 8) & 1) {{
            float radius = 0.25;
            capsule(sprintf("capsule%d", tile_index), set(x - 1.0, radius, z),
                    set(x + 1.0, radius, z), radius);
        }} else {{
            float radius = 0.5;
            int pt = addpoint(0, set(x, radius, z));
            int pr = addprim(0, "sphere", pt);
            setprimintrinsic(0, "transform", pr, matrix3(set(radius, 0, 0, 0, radius, 0, 0, 0, radius)));
            setprimattrib(0, "name", pr, sprintf("sphere%d", tile_index));
        }}
    }}
}}
"""
    baked_compound(b, "village", baked_vex, note="CreateVillage's baked compound of hulls, capsules and spheres on a "
                   "static body turned -1.15 pi about y; the wave meshes are separate static bodies", cd=(0.55, 0.6, 0.65),
                   turn=VILLAGE_TURN, named_vex="// The capsule props' polygons are fitted back as capsules.\n"
                             's@bullet_georep = startswith(s@name, "capsule") ? "capsule" : "";')
    b.mesh("waves", VILLAGE_FRAME + f"""\
// The compound's wave patches, b3CreateWaveMesh( 8, 8, {num(tile / 8.0)}, 0.25, 0.25, 0.25 ), one at every tile with i
// and j both 8 mod 16, in the compound's frame and turned by it: one static body each.
int cells = 8;
float cell = {num(tile / 8.0)};
float omega = 2.0 * PI * 0.25 * cell;
for (int i = 8; i < {grid}; i += 16) {{
    for (int j = 8; j < {grid}; j += 16) {{
        vector centre = set(-half_span + (i + 0.5) * {num(tile)}, 0.0, -half_span + (j + 0.5) * {num(tile)});
        string nm = sprintf("wave%d", i * {grid} + j);
        vector p[];
        for (int ix = 0; ix <= cells; ++ix)
            for (int iz = 0; iz <= cells; ++iz)
                push(p, qrotate(frame, centre + set((ix - 0.5 * cells) * cell, 0.25 * sin(omega * ix) * sin(omega * iz),
                                                    (iz - 0.5 * cells) * cell)));
        int q[] = points(p);
        for (int ix = 0; ix < cells; ++ix)
            for (int iz = 0; iz < cells; ++iz) {{
                int i1 = iz + (cells + 1) * ix, i2 = i1 + 1, i3 = i2 + cells + 1, i4 = i3 - 1;
                tri(nm, q[i1], q[i2], q[i3]);
                tri(nm, q[i3], q[i4], q[i1]);
            }}
    }}
}}
""", cd=(0.45, 0.5, 0.55), note="the compound's 36 wave patches as static meshes")
    spacing = 1.6
    offset = 0.5 * spacing * (1 - body_grid)
    # The three shapes alternate by body number, so each stream loops over every body and makes its third.
    loop = f"""\
// {body_grid * body_grid} bodies on a {body_grid} x {body_grid} grid {num(spacing)} m apart, the first body at
// {num(offset)}, 2 to 6 m up, spinning at up to 2 rad/s about each axis; every 20th starts at 20 m going down at 80 m/s
// (fast enough to need continuous collision). Body n has the shape n % 3: sphere, capsule, cube.
for (int index = 0; index < {body_grid * body_grid}; ++index) {{
    if (index % 3 != SHAPE) continue;
    float y = fit01(rand(index), 2.0, 6.0);
    vector v = 0;
    if (index % 20 == 0) {{ y = 20.0; v = {{0, -80, 0}}; }}
    int pt = body(set({num(offset)} + {num(spacing)} * (index / {body_grid}), y,
                      {num(offset)} + {num(spacing)} * (index % {body_grid})), ORIENT);
    setpointattrib(0, "v", pt, v);
    setpointattrib(0, "w", pt, fit01(rand(index + 0.37), -2.0, 2.0));
}}
"""

    def shape_loop(k, orient):
        return loop.replace("SHAPE", str(k)).replace("ORIENT", orient)
    b.stream("spheres", b.sphere("spheres", 0.3), shape_loop(0, "identity"), cd=(0.9, 0.6, 0.2))
    b.stream("capsules", b.capsule("capsules", 0.3, 0.2), shape_loop(1, "along_x(identity)"), cd=(0.4, 0.65, 0.9))
    b.stream("cubes", b.box("cubes", 0.3, 0.3, 0.3), shape_loop(2, "identity"), cd=(0.5, 0.8, 0.5))
    # Port notes: Box3D's compound has four child kinds; the plugin's takes hulls and primitives, so the 36 wave
    # patches (its mesh children) are separate static mesh bodies at the same places. The cast curtain (world shape
    # casts against the compound, drawn in the sample and counted) is not reproduced. The sample's random numbers are
    # Houdini's `rand`, so the starting heights and spins differ from Box3D's. The compound is turned by the exact -1.15
    # pi: Box3D's b3MakeQuatFromAxisAngle is 0.19 degrees off it, which moves the tiles 0.2 m at 60 m out and so changes
    # which shots land near a seam. Against Box3D stepped by a program linked with it (from the same starting poses and
    # spins, and the exact turn there too) 4885 of 4900 bodies are within 10 cm at frame 60, 4753 at frame 150 and 4400
    # at frame 600 (median error 5 mm), and every body rests at the same height (spheres and cubes at 0.3, capsules on
    # their side at 0.2). The rest is float rounding of the turned tiles, which a few shots landing on a seam turn into
    # a different bounce.
    return finish(s, b, about=f"""\
A village of {grid * grid} tiles, a {grid * tile:.0f} m square of box tiles with small waved patches, spheres and capsule
rails standing on it, as one fixed compound turned about its centre. {body_grid * body_grid} spheres, capsules and cubes
rain onto it from 2 to 6 m up, and every 20th is shot down from 20 m at 80 m/s to test fast bodies against the
compound.""",
                  try_="watch the shots that hit a sphere prop or a wave patch; the sample's cast curtain over the village "
                       "is not part of this scene.")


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
    # Port notes: each tree is the 22 hulls as named pieces of one packed shape (bullet_georep concave: Bodies.parts).
    # The sample's Height Field checkbox (the same waves as a height field) and its 50 and 25 cm grids are left out:
    # this is its starting 100 cm wave mesh. Against Box3D (the sample stepped by a program linked with Box3D) the
    # trees fall the same way to within 1 mm for the first second; as they land a few roll off differently, so at rest
    # half are within 5 cm of Box3D's and the furthest 2.2 m away. All are asleep on frame 524 (Box3D's on 402).
    return finish(s, b, about=f"""\
{TREE_COUNT} tall trees (each a stack of cylinders on one body) stand in a row on a wave mesh, already toppling
sideways. They crash down across the mesh and roll to a stop.""")


@sample("Benchmark", "Spinner", SOURCE, frames=600)
def spinner(s):
    radius, half_depth, y_center, segments = 12.0, 1.0, 12.0, 90
    half_length = 0.5 * radius
    b = Bodies(s.tag, {"enablesleep": 1})
    b.mesh("drum", [b.drum_mesh("drum", radius, half_depth, segments, offset=(0.0, y_center, 0.0),
                                note=f"CreateInwardCylinderMesh( {num(radius)}, {num(half_depth)}, {num(y_center)}, "
                                     f"{segments} ), friction 0.1: an inward facing cylinder capped on both ends, axis "
                                     "along z. Every triangle faces the axis, which holds the contents in.")],
           friction=0.1, alpha=0.5)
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
    # Port notes: the motor joins the paddle to the drum's body, as in the sample, not to the world: a joint's bodies
    # do not collide, and the paddle is longer and wider than the drum (its ends would catch on the floor and caps).
    return finish(s, b, about="""\
A paddle driven by a motor churns 1500 small balls inside a closed drum. The paddle's tip scrapes the floor.""",
                  try_="lower Max Motor Torque in the Box3D Solver's Revolute settings (Advanced tab, Constraints) until the balls stop the paddle.",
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
vector4 q = quaternion(angle, {0, 0, 1}), qo = quaternion(0.1 * angle, {0, 0, 1});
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
    # Port notes: the drum is an animated piece (active 0, animated 1) whose pose drum_points sets from the time, as
    # Box3D's kinematic body moves at its starting velocities. Its 40 hulls are named pieces of one packed shape
    # (bullet_georep concave). The drum is open at both ends, as in Box3D: cubes that reach an end fall out. The pile
    # tumbles as Box3D's does, not body for body: after 15 s 2780 cubes are out of the drum (Box3D: 2787) and their
    # mean height is 11.4 m (11.1).
    return finish(s, b, about=f"""\
A washing machine: {grid ** 3} small cubes tumble in a drum (a ring of walls and four paddles) that turns
slowly. The paddles lift the cubes and drop them again as they pass the top.""",
                  try_="change the 25 (degrees a second) in drum_points to turn the drum faster, then restart.")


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
int pt = static_body(set({num(radius)} * cos(radians(degrees)), 0.0, {num(radius)} * sin(radians(degrees))), identity);
setpointattrib(0, "animated", pt, 1);
""", cd=(0.75, 0.55, 0.85), note="b3CreateCylinder( 24, 4, 0, 16 ) on a kinematic body", animated=1)
    # Port notes: the pusher is an animated piece (active 0, animated 1) posed from pusher_points, as the sample's
    # b3Body_SetTargetTransform each step. The pile settles as Box3D's does, not body for body: after 15 s the rocks'
    # mean height is 8.55 m (Box3D: 8.63), and 23 have been thrown over the walls (Box3D: 19).
    return finish(s, b, about=f"""\
A walled yard with {layers * 21 * 21} rocks piled in it, and a tall cylinder that slowly ploughs a circle
through the pile.""")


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
    # Port notes: the sample's wind noise (its random numbers) is listed in the step script, which writes the wind
    # before each step. The bottom links follow Box3D's (the sample stepped by a program linked with Box3D) to 0.01 mm
    # through frame 600.
    return finish(s, b, about=f"""\
{grid * grid} short chains of {links} capsules hang over a wave mesh. A 20 m/s wind that wanders a little blows
on the bottom link of each chain (orange), so the chains swing downwind, then settle a little way out, nudged by
the gusts.""",
                  try_="""\
make the wind stronger: raise the speed in the wrangle inside step_script (in the Box3D Solver's FORCES subnet) and windmaxspeed
in links_points.""",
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
    # Port notes: the sample waits for its Explode button; here it goes off before the first frame (the explode
    # wrangle in the geometry object gives each cylinder the push b3World_Explode would, from its polygons: Box3D's hull
    # mass, nearest point and projected area). The cylinders stand at rest on the floor, as when the button is
    # pressed. The Magnitude slider is Impulse per Area. The pushes are Box3D's (the sample stepped by a program
    # linked with Box3D) within 1 mm/s and 1% of the spin; the middle cylinders follow Box3D's to 2 mm, and the others
    # part from it as they hit each other in the air, landing up to 1 m away.
    return finish(s, b, about=f"""\
{(2 * n + 1) ** 2} small cylinders stand in a grid on a walled floor. An explosion under the middle of the floor
throws them upward: the middle ones fly highest, then they rain back down and scatter against the walls.""",
                  try_="""\
on the geometry object's Sample tab, raise Impulse per Area, move the explosion's Centre, or add a Falloff.""")



DESTRUCTION_GRID = 20  # m_gridCount in the release build (m_small false)
DESTRUCTION_EXTENT = 2.5  # m_extent
DESTRUCTION_EVERY = 140  # spawnStep


@sample("Benchmark", "Destruction", SOURCE, frames=600)
def destruction(s):
    n, every = DESTRUCTION_GRID, DESTRUCTION_EVERY
    a = DESTRUCTION_EXTENT / n
    b = Bodies(s.tag, {"rbdbullet_emit": 0, "life": 1.0e6})
    b.mesh("ground", [b.grid_mesh("ground", 40, 40, 1.0, note="b3CreateGridMesh( 40, 40, 1 ): a flat 40 x 40 mesh at "
                                                             "y = 0")])
    b.stream("boxes", b.box("boxes", 0.8 * a, 0.8 * a, 0.8 * a), f"""\
// Spawn(): a {n} x {n} x {n} grid of boxes {num(2 * a)} m apart standing on the mesh, each cell left empty where
// a random number is under a half, made again every {every} steps with new cells (rand() of the cell's number, which
// goes on through every batch). The first batch is the scene's bodies, on the first frame
// (rbdbullet_emit 0: the solver makes them once); the next are added on frames {1 + every}, {1 + 2 * every}, ... where
// Emit RBDs makes them (rbdbullet_emit 1). A batch lives {every} steps (life), so the last batch is gone as the next
// is made, as the sample's DestroyBodies().
void spawn(int batch; int emit) {{
    int cell = batch * {n ** 3};
    for (int i = 0; i < {n}; ++i)
        for (int j = 0; j < {n}; ++j)
            for (int k = 0; k < {n}; ++k) {{
                if (rand(cell++) < 0.5)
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
    # Port notes: the first batch is the scene's bodies; the later ones are emitted by the Box3D Solver SOP's Emit
    # RBDs (their boxes' rbdbullet_emit 1 on their frame). Every batch is removed by the solver's aging (Enable Aging,
    # Output tab): a box's life is {every} steps less half of one, so a batch dies as the next is made. The explosion
    # is the explode wrangle in the geometry object, giving each batch's boxes the push b3World_Explode gives them as
    # they are made. The spawn and destroy timings the sample prints are dropped. Against Box3D (the sample stepped by
    # a program linked with Box3D) each batch has the same boxes and the same pushes, to 0.01 mm/s; the boxes follow
    # Box3D's to 3 cm for the first 10 frames of a batch, then part from it as thousands of them collide (after a
    # second, half are within 15 to 35 cm of Box3D's).
    return finish(s, b, about=f"""\
A {DESTRUCTION_EXTENT * 2:g} m cube of about {n ** 3 // 2} small boxes is blown apart by an explosion just above it.
Every {every} frames the boxes are removed and a new cube is made and blown up again: a test of making and
removing thousands of bodies at once.""",
                  try_="""\
on the geometry object's Sample tab, raise Impulse per Area or lower the explosion's Centre into the cube.""",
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
    # Port notes: the floor and the drops are the sample's debug-build sizes ({grid} x {grid} boxes, {spheres} spheres
    # every {interval} steps); its release build has a million floor boxes and 100 spheres, one every 5 steps. The
    # Box3D Solver SOP's Emit RBDs makes each sphere on the frame after StepLargeWorld adds it; each comes to rest on
    # its box at y = 0.75.
    return finish(s, b, about=f"""\
A floor of {grid * grid} fixed boxes ({grid} x {grid}) with a sphere dropped on it every {interval} frames until
there are {spheres}. It tests a world full of fixed shapes where only a few bodies move. Each sphere falls 1 m
and comes to rest on its box.""",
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
    # Port notes: the sample wakes a pyramid by making a filter joint between its bottom left box and the box above it
    # and destroying it at once (which also makes Box3D split the island again). Here step_script (in the Solver SOP's
    # FORCES subnet, a SOP Solver before the Box3D Solver) sets awake 1 on that box, which wakes its island the same way, before the
    # step, as StepSleep does. Against Box3D (the sample stepped by a program linked with Box3D) every pyramid falls
    # asleep on frame 31 and the wakes come in the same order, but a pyramid woken here sleeps again a step sooner:
    # 290 wakes in 900 frames against Box3D's 281. Box3D woken by b3Body_SetAwake instead of the joint does the same
    # as here, wake for wake. The boxes stay within 3 mm of Box3D's.
    return finish(s, b, about=f"""\
A stress test of sleeping and waking: {SLEEP_PYRAMIDS} pyramids of {per_pyramid} boxes in a row. Each pyramid
falls asleep once it settles, and every frame one sleeping pyramid is woken again, so they keep settling and
falling asleep in turn. Watch the boxes' awake attribute in the Geometry Spreadsheet.""",
                  try_="watch the step time in the Performance Monitor as the pyramids sleep and wake.",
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
    # Port notes: (see RAGDOLL_PORTED in ragdoll.py) The ragdolls are all in the scene from the start, left out of the
    # simulation (enabled 0, 20 m up) until the frame their column is made on, and removed (dead) when it is replaced:
    # step_script sets enabled and dead from each body's born and dies frames, as the sample's StepRain makes and
    # destroys them before a step. The {len(people)} people ({len(people) * 12} bones) of the {len(calls)} drops in
    # {RAIN_FRAMES} frames are all there. The floor's cells are one static body. The joint tuning line the sample has
    # is commented out. Against Box3D (the sample stepped by a program linked with Box3D) the ragdolls are made on the
    # same frames and follow it to 1 cm while they fall (until frame 100 for the first column, 420 for the first
    # replacement); once they land on the rings they part from it, as in Falling Ragdolls.
    return finish(s, b, about=f"""\
Ragdolls rain onto a floor of {n} x {n} cells, each with a ring half buried in it. Every {RAIN_DELAY + 1} frames
or so a new column of ragdolls is dropped from 20 m up, further along each time. Once every column has been
dropped, each new column replaces the oldest one. A test of making and removing jointed bodies while a crowd of
them piles up.""",
                  try_="""\
scrub past frame 322, when the first column is replaced. The joints' max_motor_torque and stiffness can be
changed in the joint_types wrangle of the geometry object (restart).""",
                  joints=crowd.nodes(), lines=[crowd.lines_vex()], step="""\
// StepRain: a column is made (its ragdolls enabled) or destroyed (dead) before the step that makes this frame.
if (int(rint(@Frame)) >= i@born) i@enabled = 1;
if (int(rint(@Frame)) >= i@dies) i@dead = 1;
""")
