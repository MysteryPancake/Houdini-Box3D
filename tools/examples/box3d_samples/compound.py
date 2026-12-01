"""Box3D's Compound samples (samples/sample_compound.cpp): baked compounds of static shapes.

Box3D bakes many shapes into one compound shape on one static body (b3CreateBakedCompoundShape). A static body of
bullet_georep "compound" is the plugin's: each named piece of its packed geometry is a child of one baked compound.
"""

import math

from .common import (MESH_FUNCTIONS, POLYGON_FUNCTIONS, VEX_FUNCTIONS, Bodies, Every, Rng, create, finish, num, sample,
                     set_parm, vec)

SOURCE = "sample_compound.cpp"

PI = math.pi

# Where the sample's camera starts, SetView( 45, 30, 45, origin ): 45 m out at 45 degrees yaw and 30 degrees pitch.
EYE = (45.0 * math.sin(math.radians(45.0)) * math.cos(math.radians(30.0)), 45.0 * math.sin(math.radians(30.0)),
       45.0 * math.cos(math.radians(45.0)) * math.cos(math.radians(30.0)))


def rotate(q, v):
    """v turned by the unit quaternion q (x, y, z, w)."""
    x, y, z, w = q
    tx = 2.0 * (y * v[2] - z * v[1])
    ty = 2.0 * (z * v[0] - x * v[2])
    tz = 2.0 * (x * v[1] - y * v[0])
    return (v[0] + w * tx + (y * tz - z * ty), v[1] + w * ty + (z * tx - x * tz), v[2] + w * tz + (x * ty - y * tx))


def baked_compound(b, tag, vex, note, named_vex="", **kwargs):
    """A static body of bullet_georep "compound": the named pieces the VEX builds (hull_points(), prism(), a Sphere
    primitive named per piece) are the children of ONE baked compound, as b3CreateBakedCompoundShape's. A second
    wrangle labels every polygon body = tag, which packs them into one body, their `name` staying each piece's
    (named_vex: more primitive VEX for that wrangle, such as a piece's own bullet_georep)."""
    build = create(b.geo, "attribwrangle", f"{tag}_pieces")
    set_parm(build, "class", 0)  # detail: the code adds the points and polygons
    set_parm(build, "snippet", f"// {note}\n" + VEX_FUNCTIONS + POLYGON_FUNCTIONS + MESH_FUNCTIONS + vex.strip() + "\n")
    named = create(b.geo, "attribwrangle", f"{tag}_named")
    named.setInput(0, build)
    set_parm(named, "class", 1)  # primitives
    set_parm(named, "snippet", f's@body = "{tag}";\n' + named_vex)
    return b.polygons(tag, "", active=0, rep="compound", source=named, pack_by="body", **kwargs)


def launcher(b, targets, speed, every=30):
    """The sample app's Shift-click launcher (Sample::MouseDown): a ball of radius 0.25 at four times the default
    density, isBullet, fired at `speed` (20 m/s times the sample's m_launchSpeedScale) from the camera. Fired every
    `every` frames (finish(emit=True)) at each of `targets` in turn, aimed so gravity brings it onto the target."""
    listed = ", ".join(vec(t) for t in targets)
    b.stream("ball", b.sphere("ball", 0.25), f"""\
// Shot n (one every {every} frames) flies at targets[n % {len(targets)}] at {num(speed)} m/s from the sample's camera,
// aimed above it by the drop over the flight.
vector targets[] = array({listed});
int shot = (int(@Frame) - 1) / {every};
vector eye = {vec(EYE)};
vector target = targets[shot % len(targets)];
vector origin = eye + 2.0 * normalize(target - eye);  // the pick ray's origin plus twice its direction
float t = distance(origin, target) / {num(speed)};
int pt = body(origin, identity);
setpointattrib(0, "v", pt, (target - origin) / t + set(0.0, 5.0 * t, 0.0));
""", cd=(0.85, 0.45, 0.3), note="launched balls: density 4000 (4 x Box3D's default), fastobject (isBullet)",
             density=4000.0, fastobject=1, rbdbullet_emit=Every(every))


# LAUNCHER_PORT: the sample has nothing that moves: you Shift-click in its window to fire balls at the compound. Here
# a ball (radius 0.25, four times the default density, fastobject as isBullet) is fired from where the sample's camera
# starts every half second at each piece in turn, by the Box3D Solver SOP's Emit RBDs.


@sample("Compound", "Simple", SOURCE, frames=120)
def simple(s):
    b = Bodies(s.tag)
    # b3MakeBoxHull( 4, 0.5, 4 ) at (1, -0.5, 0) on a static body at (2, -1, 0) turned 45 degrees about y, as its
    # eight corners in world space.
    q = (0.0, math.sin(0.125 * PI), 0.0, math.cos(0.125 * PI))
    corners = [tuple(c + t for c, t in zip(rotate(q, (1.0 + sx * 4.0, -0.5 + sy * 0.5, sz * 4.0)), (2.0, -1.0, 0.0)))
               for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
    baked_compound(b, "slab", f'hull_points("slab", array({", ".join(vec(c) for c in corners)}));',
                   note="a baked compound of one offset box hull on a static body at (2, -1, 0) turned 45 degrees",
                   cd=(0.55, 0.6, 0.65))
    b.stream("ball", b.sphere("ball", 0.25), "body({0, 2, 0}, identity);", cd=(0.85, 0.45, 0.3))
    # Port notes: the compound's one box hull is placed in world space (the body's origin is the compound's centre:
    # the same collision). Contact Recycle Distance is 0 as in the sample; its tree height readout is dropped.
    return finish(s, b, about="""\
A box (8 x 1 x 8) fixed on a body turned 45 degrees, as a baked compound of one hull, with a small ball dropped on it
from 3 m. The ball lands on the top of the slab and stays there.""",
                  try_="move the ball towards the slab's corner in ball_points, so it lands across the edge.",
                  solver={"contactrecycledistance": 0.0})


@sample("Compound", "Spheres", SOURCE, frames=600)
def spheres(s):
    rng = Rng(12345)
    h = 10.0
    balls = []
    for _ in range(20):
        centre = rng.vec3((-h, -h, -h), (h, h, h))
        balls.append((centre, rng.float(0.01 * h, 0.05 * h)))
    b = Bodies(s.tag, {"fastobject": 0, "rbdbullet_emit": 0})
    listed = ", ".join(f"{num(c[0])}, {num(c[1])}, {num(c[2])}, {num(r)}" for c, r in balls)
    baked_compound(b, "spheres", f"""\
// 20 spheres at random spots within 10 m of the origin, radius 0.1 to 0.5, as (x, y, z, radius): Sphere primitives,
// each a piece of the compound.
float balls[] = array({listed});
for (int i = 0; i < len(balls); i += 4) {{
    int pt = addpoint(0, set(balls[i], balls[i + 1], balls[i + 2]));
    int pr = addprim(0, "sphere", pt);
    matrix3 m = ident();
    scale(m, set(balls[i + 3], balls[i + 3], balls[i + 3]));
    setprimintrinsic(0, "transform", pr, m);
    setprimattrib(0, "name", pr, sprintf("sphere%d", i / 4));
}}
""", note="a compound of 20 spheres floating in a 20 m cube", cd=(0.55, 0.6, 0.65))
    launcher(b, [c for c, _ in balls], speed=100.0)
    # Port notes: the 20 spheres are the pieces of one baked compound on one static body. (see LAUNCHER_PORT)
    return finish(s, b, about="""\
20 fixed spheres scattered through a 20 m cube, with no ground, as one baked compound. Balls are fired at them every
half second: they stop against the spheres and drop away.""",
                  emit=True)


@sample("Compound", "Hulls", SOURCE, frames=600)
def hulls(s):
    rng = Rng(12345)
    h = 10.0
    boxes = []
    for _ in range(20):
        extents = tuple(rng.float(0.01 * h, 0.05 * h) for _ in range(3))
        centre = rng.vec3((-h, -h, -h), (h, h, h))
        boxes.append((extents, centre, rng.quat()))
    b = Bodies(s.tag, {"fastobject": 0, "rbdbullet_emit": 0})
    lines = []
    for i, (e, c, q) in enumerate(boxes):
        corners = [rotate(q, (sx * e[0], sy * e[1], sz * e[2])) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
        listed = ", ".join(vec(tuple(c[k] + p[k] for k in range(3))) for p in corners)
        lines.append(f'hull_points("hull{i}", array({listed}));')
    baked_compound(b, "hulls", "// 20 boxes of RandomFloatRange( 0.1, 0.5 ) half extents at RandomVec3( -10, 10 ), turned by "
                               "RandomQuat(): the sample's random numbers in its order.\n" + "\n".join(lines),
                   note="a compound of 20 box hulls floating in a 20 m cube", cd=(0.55, 0.6, 0.65))
    launcher(b, [c for _, c, _ in boxes], speed=100.0)
    # Port notes: the 20 boxes are the pieces of one baked compound on one static body. (LAUNCHER_PORT, noted above)
    return finish(s, b, about="""\
20 fixed boxes of random sizes and turns scattered through a 20 m cube, with no ground, as one baked compound. Balls
are fired at them every half second: they glance off or stop against the boxes and drop away.""",
                  emit=True)


@sample("Compound", "Tile Floor", SOURCE, frames=180)
def tile_floor(s):
    a, grid = 4.0, 50
    b = Bodies(s.tag)
    baked_compound(b, "tiles", f"""\
// A 50 x 50 grid of 8 x 4 x 8 boxes on a static body at (-2, 1, -3): tile (i, j) at ((2i - 50) a, y, (2j - 50) a),
// a = 4, y = a * a random height from -0.5 to 0.25 (rand() of the tile's number). Each box is a piece of the compound.
for (int i = 0; i < {grid}; ++i) for (int j = 0; j < {grid}; ++j) {{
    float y = fit01(rand(i * {grid} + j), -0.5, 0.25) * {num(a)};
    vector c = set((2.0 * i - {grid}) * {num(a)} - 2.0, y + 1.0, (2.0 * j - {grid}) * {num(a)} - 3.0);
    vector e = set({num(a)}, {num(0.5 * a)}, {num(a)});
    prism(sprintf("tile%d", i * {grid} + j), array(c + set(-e.x, -e.y, -e.z), c + set(e.x, -e.y, -e.z),
                                                    c + set(e.x, -e.y, e.z), c + set(-e.x, -e.y, e.z),
                                                    c + set(-e.x, e.y, -e.z), c + set(e.x, e.y, -e.z),
                                                    c + set(e.x, e.y, e.z), c + set(-e.x, e.y, e.z)));
}}
""", note="2500 boxes in one baked compound: a floor of tiles at uneven heights", cd=(0.55, 0.6, 0.65))
    b.stream("ball", b.sphere("ball", 0.25), "body({3, 12, 0}, identity);", cd=(0.85, 0.45, 0.3))
    # Port notes: the tiles are the 2500 pieces of one baked compound on one static body. The byte count and tree
    # readouts are dropped.
    return finish(s, b, about="""\
A floor of 2500 box-shaped tiles at uneven heights, 400 m across, as one baked compound, with a small ball dropped on
it from 12 m. It lands on one tile and rests there.""",
                  try_="drop more balls over the floor: add bodies to ball_points.")


@sample("Compound", "Mesh Tile", SOURCE, frames=600)
def mesh_tile(s):
    rng = Rng(12345)
    a, grid = 4.0, 2
    tiles = []
    for i in range(grid):
        for j in range(grid):
            tiles.append(((2.0 * i - grid) * a, rng.float(-0.5, 0.25) * a, (2.0 * j - grid) * a))
    b = Bodies(s.tag, {"fastobject": 0, "rbdbullet_emit": 0})
    b.mesh("tiles", [b.box_mesh(f"tile{k}", (0.0, 0.0, 0.0), (4.0, 2.0, 4.0), offset=t,
                                note=f"b3CreateBoxMesh( 0, (4, 2, 4) ), tile {k} of a 2 x 2 grid, at y = "
                                     "a random -0.5 to 0.25 a.")
                     for k, t in enumerate(tiles)], cd=(0.55, 0.6, 0.65))
    launcher(b, [(t[0], t[1] + 0.5 * a, t[2]) for t in tiles], speed=100.0)
    # Port notes: the four meshes are static mesh bodies (Box3D: one compound of four mesh instances on one static
    # body); the solver's compound takes hulls and primitives only. (see LAUNCHER_PORT)
    return finish(s, b, about="""\
Four box-shaped meshes at uneven heights, with no ground. Balls fired at the tops of the boxes skid across them
and fall off the far side.""",
                  emit=True)
