"""Box3D's Compound samples (samples/sample_compound.cpp): baked compounds of static shapes.

Box3D bakes many shapes into one compound shape on one static body (b3CreateBakedCompoundShape). A static body of
bullet_georep "compound" is the plugin's: each named piece of its packed geometry is a child of one baked compound.
The pieces are ordinary SOPs: a shape (Box, Sphere) Copied to Points, the points made by nodes.
"""

import math

import hou

from .common import Bodies, Every, Rng, create, finish, make_points, num, sample, set_menu_token, set_parm, vec

SOURCE = "sample_compound.cpp"

PI = math.pi

# Where the sample's camera starts, SetView( 45, 30, 45, origin ): 45 m out at 45 degrees yaw and 30 degrees pitch.
EYE = (45.0 * math.sin(math.radians(45.0)) * math.cos(math.radians(30.0)), 45.0 * math.sin(math.radians(30.0)),
       45.0 * math.cos(math.radians(45.0)) * math.cos(math.radians(30.0)))


def baked_compound(b, tag, source, note, named_vex="", **kwargs):
    """A static body of bullet_georep "compound": the named pieces of `source` (a SOP of polygons or Sphere primitives,
    each named by its `name` primitive attribute) are the children of ONE baked compound, as
    b3CreateBakedCompoundShape's. A primitive wrangle labels every piece body = tag, which packs them into one body,
    their `name` staying each piece's (named_vex: more primitive VEX for that wrangle, such as a piece's own
    bullet_georep)."""
    named = create(b.geo, "attribwrangle", f"{tag}_named")
    named.setInput(0, source)
    set_parm(named, "class", 1)  # primitives
    set_parm(named, "snippet", f"// {note}\n" + f's@body = "{tag}";\n' + named_vex)
    return b.polygons(tag, "", active=0, rep="compound", source=named, pack_by="body", **kwargs)


def piece_points(b, tag, count, vex, note=""):
    """The points of one kind of piece, made by nodes (Point Generate, or an Add SOP when `count` lists positions), then
    a point wrangle that names each `<tag><n>` and runs `vex` (position, `orient`, `scale`, `pscale`)."""

    def header(offset, number):
        return f's@name = sprintf("{tag}%d", @ptnum + {offset});'

    return make_points(b.geo, tag, [(count, vex)], header, note)


def copied_pieces(b, tag, shape, points):
    """`shape` (a SOP of polygons, or a Sphere primitive) copied onto `points`, unpacked, each copy a piece named by its
    point's `name` (Attribute Promote makes it a primitive attribute)."""
    copy = create(b.geo, "copytopoints", f"{tag}_copy")
    copy.setInput(0, shape)
    copy.setInput(1, points)
    set_parm(copy, ["pack", "packgeo"], 0)
    set_parm(copy, "targetattribs", 1)
    set_parm(copy, "applyattribs1", "name")
    named = create(b.geo, "attribpromote", f"{tag}_piece_names")
    named.setInput(0, copy)
    set_parm(named, "inname", "name")
    set_menu_token(named, "inclass", "point")
    set_menu_token(named, "outclass", "primitive")
    set_menu_token(named, "method", "first")
    set_parm(named, "deletein", 1)
    return named


def extruded_polygon(b, tag, corners, z, dist):
    """A convex solid made by nodes: an Add SOP's closed polygon through `corners` ((x, y) pairs, counter-clockwise seen
    from +z, so its normal points to -z) at height `z`, PolyExtrude `dist` along the normal (front, back and sides),
    and Divide into triangles. Returns the Divide SOP."""
    loop = create(b.geo, "add", f"{tag}_loop")
    set_parm(loop, "points", len(corners))
    for k, (x, y) in enumerate(corners):
        for axis, value in zip("xyz", (x, y, z)):
            set_parm(loop, f"pt{k}{axis}", float(value))
    set_parm(loop, "prim0", " ".join(str(k) for k in range(len(corners))))  # one polygon through every point
    set_parm(loop, "closed0", 1)
    extrude = create(b.geo, "polyextrude", f"{tag}_extrude")
    extrude.setInput(0, loop)
    set_parm(extrude, "dist", dist)
    for side in ("front", "back", "side"):
        set_parm(extrude, f"output{side}", 1)
    triangles = create(b.geo, "divide", f"{tag}_triangles")
    triangles.setInput(0, extrude)
    set_parm(triangles, "removesh", 0)
    set_parm(triangles, "convex", 1)
    set_parm(triangles, "numsides", 3)
    return triangles


def launcher(b, targets, speed, every=30):
    """The sample app's Shift-click launcher (Sample::MouseDown): a ball of radius 0.25 at four times the default
    density, isBullet, fired at `speed` (20 m/s times the sample's m_launchSpeedScale) from the camera. Fired every
    `every` frames (finish(emit=True)) at each of `targets` in turn, aimed so gravity brings it onto the target.
    targets: a list of positions, or a SOP whose points are them (the pieces' own points)."""
    if isinstance(targets, hou.Node):
        aims = 'vector target = point(1, "P", shot % npoints(1));'
        where = "the points of the second input"
    else:
        aims = f"vector targets[] = array({', '.join(vec(t) for t in targets)});\n"
        aims += "vector target = targets[shot % len(targets)];"
        where = f"targets[n % {len(targets)}]"
    b.stream("ball", b.sphere("ball", 0.25), f"""\
// Shot n (one every {every} frames) flies at {where} at {num(speed)} m/s from the sample's camera,
// aimed above it by the drop over the flight.
int shot = (int(@Frame) - 1) / {every};
vector eye = {vec(EYE)};
{aims}
vector origin = eye + 2.0 * normalize(target - eye);  // the pick ray's origin plus twice its direction
float t = distance(origin, target) / {num(speed)};
v@P = origin;
v@v = (target - origin) / t + set(0.0, 5.0 * t, 0.0);
""", cd=(0.85, 0.45, 0.3), note="launched balls: density 4000 (4 x Box3D's default), fastobject (isBullet)",
             density=4000.0, fastobject=1, rbdbullet_emit=Every(every))
    if isinstance(targets, hou.Node):
        b.stream_points["ball"].setInput(1, targets)


# LAUNCHER_PORT: the sample has nothing that moves: you Shift-click in its window to fire balls at the compound. Here
# a ball (radius 0.25, four times the default density, fastobject as isBullet) is fired from where the sample's camera
# starts every half second at each piece in turn, by the Box3D Solver SOP's Emit RBDs.

# PIECES_PORT: the pieces are a Box or Sphere SOP Copied to Points, the points made by nodes and placed by a point
# wrangle from Houdini's `rand`, not Box3D's random numbers, so the layout differs from the sample's.


@sample("Compound", "Simple", SOURCE, frames=120)
def simple(s):
    b = Bodies(s.tag)
    # b3MakeBoxHull( 4, 0.5, 4 ) at (1, -0.5, 0) on a static body at (2, -1, 0) turned 45 degrees about y: the box
    # placed in the body's frame, then turned and moved with the body.
    slab, _ = b.box("slab", 4.0, 0.5, 4.0)
    set_parm(slab, "t", (1.0, -0.5, 0.0))
    piece = b._mesh_piece("slab", slab, "b3MakeBoxHull( 4, 0.5, 4 ) at (1, -0.5, 0), on a body at (2, -1, 0) turned 45 "
                          "degrees about y.", turn=((0.0, 1.0, 0.0), 0.25 * PI), offset=(2.0, -1.0, 0.0))
    baked_compound(b, "slab", piece, note="a baked compound of one offset box hull on a static body at (2, -1, 0) "
                   "turned 45 degrees", cd=(0.55, 0.6, 0.65))
    b.stream("ball", b.sphere("ball", 0.25), "v@P = {0, 2, 0};", cd=(0.85, 0.45, 0.3))
    # Port notes: the compound's one box hull is a Box SOP turned and moved with the body's transform (the body's
    # origin is the compound's centre: the same collision). Contact Recycle Distance is 0 as in the sample; its tree
    # height readout is dropped.
    return finish(s, b, about="""\
A box (8 x 1 x 8) fixed on a body turned 45 degrees, as a baked compound of one hull, with a small ball dropped on it
from 3 m. The ball lands on the top of the slab and stays there.""",
                  try_="move the ball towards the slab's corner in ball_points, so it lands across the edge.",
                  solver={"contactrecycledistance": 0.0})


@sample("Compound", "Spheres", SOURCE, frames=600)
def spheres(s):
    b = Bodies(s.tag, {"fastobject": 0, "rbdbullet_emit": 0})
    points = piece_points(b, "spheres", 20, """\
// 20 spheres at random spots within 10 m of the origin, radius 0.1 to 0.5 (rand() of the sphere's number).
vector r = rand(@ptnum);
v@P = fit01(r, {-10, -10, -10}, {10, 10, 10});
f@pscale = fit01(rand(@ptnum + 0.5), 0.1, 0.5);
""", note="Copy to Points makes each point a sphere of radius pscale")
    ball, _ = b.sphere("spheres_unit", 1.0)
    baked_compound(b, "spheres", copied_pieces(b, "spheres", ball, points),
                   note="a compound of 20 spheres floating in a 20 m cube: Sphere primitives, each a piece of the "
                        "compound", cd=(0.55, 0.6, 0.65))
    launcher(b, points, speed=100.0)
    # Port notes: the 20 spheres are the pieces of one baked compound on one static body. (see PIECES_PORT and
    # LAUNCHER_PORT)
    return finish(s, b, about="""\
20 fixed spheres scattered through a 20 m cube, with no ground, as one baked compound. Balls are fired at them every
half second: they stop against the spheres and drop away.""",
                  try_="change the points' placement in spheres_points, or the Count on spheres_generate.",
                  emit=True)


@sample("Compound", "Hulls", SOURCE, frames=600)
def hulls(s):
    b = Bodies(s.tag, {"fastobject": 0, "rbdbullet_emit": 0})
    points = piece_points(b, "hulls", 20, """\
// 20 boxes at random spots within 10 m of the origin, each side 0.2 to 1 m, turned at random (rand() of the box's
// number).
vector r = rand(@ptnum);
v@P = fit01(r, {-10, -10, -10}, {10, 10, 10});
vector extent = rand(@ptnum + 0.25);
v@scale = 2.0 * fit01(extent, {0.1, 0.1, 0.1}, {0.5, 0.5, 0.5});
vector u = rand(@ptnum + 0.5);
p@orient = sample_orientation_uniform(u);
""", note="Copy to Points scales the unit box by scale and turns it by orient")
    box, _ = b.box("hulls_unit", 0.5, 0.5, 0.5)
    baked_compound(b, "hulls", copied_pieces(b, "hulls", box, points),
                   note="a compound of 20 box hulls floating in a 20 m cube", cd=(0.55, 0.6, 0.65))
    launcher(b, points, speed=100.0)
    # Port notes: the 20 boxes are the pieces of one baked compound on one static body. (see PIECES_PORT and
    # LAUNCHER_PORT)
    return finish(s, b, about="""\
20 fixed boxes of random sizes and turns scattered through a 20 m cube, with no ground, as one baked compound. Balls
are fired at them every half second: they glance off or stop against the boxes and drop away.""",
                  try_="change the placement in hulls_points, or the Count on hulls_generate.",
                  emit=True)


@sample("Compound", "Tile Floor", SOURCE, frames=180)
def tile_floor(s):
    a, grid = 4.0, 50
    b = Bodies(s.tag)
    # Tile (i, j) at ((2i - 50) a - 2, y, (2j - 50) a - 3): a Grid SOP of points 2 a apart.
    layout = create(b.geo, "grid", "tiles_grid")
    set_menu_token(layout, "type", "points")
    set_menu_token(layout, "orient", "zx")
    set_parm(layout, "size", (2.0 * a * (grid - 1), 2.0 * a * (grid - 1)))
    set_parm(layout, "rows", grid)
    set_parm(layout, "cols", grid)
    set_parm(layout, "t", (-a - 2.0, 0.0, -a - 3.0))  # the middle of tiles 0 to 49: (49 - 50) a - 2 and (49 - 50) a - 3
    points = create(b.geo, "attribwrangle", "tiles_points")
    points.setInput(0, layout)
    set_parm(points, "snippet", f"""\
// Each tile sits on a point of the Grid, at a random height of -0.5 to 0.25 a, plus 1 (rand() of the tile's number).
s@name = sprintf("tile%d", @ptnum);
@P.y = fit01(rand(@ptnum), -0.5, 0.25) * {num(a)} + 1.0;
""")
    box, _ = b.box("tiles_unit", a, 0.5 * a, a)
    baked_compound(b, "tiles", copied_pieces(b, "tiles", box, points),
                   note="2500 boxes in one baked compound: a floor of tiles at uneven heights", cd=(0.55, 0.6, 0.65))
    b.stream("ball", b.sphere("ball", 0.25), "v@P = {3, 12, 0};", cd=(0.85, 0.45, 0.3))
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
