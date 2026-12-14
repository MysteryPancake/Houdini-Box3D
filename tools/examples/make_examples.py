"""Builds example scenes that show what the Box3D solver can do, for new users to open and play.

Run from the repository root with the plugin built and installed (build.bat):

    hython tools/examples/make_examples.py              # everything: the scenes and Box3D's samples
    hython tools/examples/make_examples.py building stacking restitution/varying   # some of them
    hython tools/examples/make_examples.py "stacking/*" "*card*"                   # wildcards
    hython tools/examples/make_examples.py --list       # list the names (with others: what they pick)
    hython tools/examples/make_examples.py --no-samples # only the scenes below
    hython tools/examples/make_examples.py --samples    # only Box3D's samples, ported (box3d_samples/)
    hython tools/examples/make_examples.py --check      # also simulate each scene and print timings

A name picks a scene, a sample category (every sample in it) or one category/sample. "shapes" is both a scene and
a category, so it builds both; add --samples or --no-samples to pick one.

On Windows, make_examples.bat (in the repository root) finds Houdini and runs this.

Each scene is saved to examples/<number>_<name>.hip (the folder is made when needed). Open one and press play: a sticky
note in /obj says what it shows and what to try. Every scene is one geometry object: ordinary SOPs
(Box, Copy to Points, Attribute Wrangle; the building also RBD Material Fracture) building the bodies and
their joints, feeding a Box3D Solver SOP (built with the plugin) in that same object, so it doubles as a template.

Box3D's samples go to examples/<category>/<sample>.hip instead, one scene per sample
of Box3D's sample app that ports (docs/agents/sample-ports.md says which), the Box3D Solver set as
that app runs (60 fps).

Scenes:
  shapes          the collision shapes: box, sphere, capsule and convex hull
  many_bodies     40,000 boxes poured into a bin; Rows / Columns / Layers on the geometry change the count
  building        breaking constraints: a concrete building (RBD Material Fracture) glued together, hit by a ball
  bridge_chain    constraints: a hinged rope bridge (revolute) and a swinging chain (spherical)
  wrecking_ball   a ball on a rigid rope (distance joint) swinging into a brick wall
  paddle_mixer    a motor: a paddle driven by a revolute motor churning a tank of balls
  forces          a Fan Force DOP and a POP Force (in a Multiple Solver) pushing a field of boxes
  terrain         a height-field collider: bodies tumbling down hills made with a HeightField SOP
  car_park        every joint type at once: a car towing a trailer through a car park entrance
"""

import argparse
import fnmatch
import hashlib
import math
import os
import sys
import time

sys.dont_write_bytecode = True
# This folder, for scene_kit and box3d_samples also when this file is loaded by path (tests/houdini/checks_glue.py).
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import hou  # noqa: E402

from scene_kit import (  # noqa: E402  (the helpers the scenes share with box3d_samples)
    Pieces, SetupError, configure, cooked_geometry, create, display, finish_scene, ground, layout_scene, make_points, network_sop, num,
    place_above, quat_about, rainbow, set_parm, set_token, solver_sop, terrain_geo, vec)

# examples/ at the repository root holds only what this builds (the scenes, and cache/), and is git-ignored.
OUT_DIR = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "examples"))


# ---------------------------------------------------------------------------
# Scenes. Each builds into an empty scene and returns (the Box3D Solver SOP, frames).
# ---------------------------------------------------------------------------


def scene_shapes():
    p = Pieces("shapes")
    ground(p)
    kinds = [("boxes", "box"), ("spheres", "sphere"), ("capsules", "capsule"),
             ("dodecahedra", "convexhull"), ("teapots", "convexhull")]
    shapes = [p.shape_box("boxes", (0.8, 0.8, 0.8)), p.shape_sphere("spheres", 0.45),
              p.shape_tube("capsules", 0.25, 1.0), p.shape_platonic("dodecahedra", "4", 0.5),
              p.shape_platonic("teapots", "6", 0.45)]
    for k, ((tag, rep), shape) in enumerate(zip(kinds, shapes)):
        cd = rainbow(k / len(kinds))
        vex = f"""\
// 12 x 12 x 3 bodies of one shape, in layers: ptnum counts layers, then columns, then rows.
int layer = @ptnum % 3;
int j = (@ptnum / 3) % 12;
int i = @ptnum / 36;
v@P = set((i - 5.5) * 1.6 + 0.1 * layer, {num(1.0 + k * 3 * 1.4)} + layer * 1.4, (j - 5.5) * 1.6);
// tumble a little
p@orient = quaternion(0.3 * (i + j + layer), {{0.6, 0.0, 0.8}});
s@name = sprintf("{tag}%d_%d_%d", i, j, layer);
v@Cd = {vec(cd)};
"""
        p.stream(tag, shape, vex, 12 * 12 * 3, f"{tag}: Default Shape '{rep}', fitted to the shape (Auto Fit on)",
                 georep=rep)
    p.finish()
    sop = solver_sop(p)
    note = f"""SHAPES: {p.count - 1} bodies in five shapes fall onto a static floor.

A Box3D Configure after each shape's Copy to Points picks its collision shape (Default
Shape): box, sphere, capsule, convex hull (the dodecahedra and teapots). Auto Fit fits it
to the piece.

To see what the solver collides, turn on Show Collision Shape on the Box3D Solver's
Visualization tab: cyan outlines, dimmed when a body is asleep.

Try: change the shapes (the *_shape nodes) in shapes_sim, or tick Friction or Bounce in a
*_configure node."""
    return finish_scene(sop, 240, note)


def scene_many_bodies():
    p = Pieces("many_bodies")
    ground(p, 80.0)
    for tag, size, pos in (("wall_left", (1, 6, 62), (-30.5, 3, 0)), ("wall_right", (1, 6, 62), (30.5, 3, 0)),
                           ("wall_back", (62, 6, 1), (0, 3, -30.5)), ("wall_front", (62, 6, 1), (0, 3, 30.5))):
        p.boxes(tag, size, f"v@P = {vec(pos)};\nv@Cd = {{0.45, 0.47, 0.5}};", note="a static wall of the bin", active=0)
    geo = p.geo
    # A "Count" tab on the object, read by the boxes' wrangle with chi("../rows") etc.
    folder = hou.FolderParmTemplate("count", "Count")
    for n, label, default in (("rows", "Rows (x)", 40), ("columns", "Columns (z)", 40), ("layers", "Layers (y)", 25)):
        folder.addParmTemplate(hou.IntParmTemplate(n, label, 1, default_value=(default,), min=1, max=80))
    group = geo.parmTemplateGroup()
    group.append(folder)
    geo.setParmTemplateGroup(group)
    vex = """\
// A lattice of Rows x Columns x Layers boxes, from the spare parameters on this object: ptnum counts along x, then
// z, then up.
int nx = chi("../rows");
int nz = chi("../columns");
int ny = chi("../layers");
int i = @ptnum % nx;
int j = (@ptnum / nx) % nz;
int k = @ptnum / (nx * nz);
float pitch = 1.1;
vector jitter = 0.1 * (vector(rand(set(i, j, k) + 0.5)) - 0.5);
v@P = set((i - (nx - 1) * 0.5) * pitch, 1.0 + k * pitch, (j - (nz - 1) * 0.5) * pitch) + jitter;
p@orient = quaternion(radians(20.0 * rand(@ptnum + 0.1)), normalize(vector(rand(@ptnum + 0.2)) - 0.5));
v@Cd = hsvtorgb(set(0.55 + 0.35 * k / max(ny - 1, 1), 0.6, 0.95));
s@name = sprintf("box%d", @ptnum);
"""
    p.stream("boxes", p.shape_box("boxes", (0.8, 0.8, 0.8)), vex, 'ch("../rows") * ch("../columns") * ch("../layers")',
             "the boxes")
    p.finish()
    sop = solver_sop(p)
    note = f"""MANY BODIES: {p.count - 5} boxes poured into a bin.

Box3D is built for scenes like this: it runs the contact solver on all your cores and
puts resting bodies to sleep. The first frame builds the bodies; after that each frame
only steps the world.

Try: select many_bodies_sim and change Rows / Columns / Layers (up to 50 x 50 fits the bin)
and see how the time per frame grows. Windows > Performance Monitor shows where the time
goes, stage by stage. On the Box3D Solver: Substeps trades speed for stiffer stacks, and
Allow Sleeping turns sleeping off. With Bullet the same scene is usually much slower."""
    return finish_scene(sop, 360, note)


def cached_fracture(geo, source, snippet):
    """A File SOP named `fracture` that reads the fractured `source`. The Material Fracture is slow on the
    building, so its output is written once to examples/cache (keyed by what it fractures) and read from then on:
    every build after the first, and the checks that rebuild the scene, skip it. Delete the folder to refracture."""
    key = hashlib.md5(snippet.encode("utf-8")).hexdigest()[:12]
    path = os.path.join(OUT_DIR, "cache", f"building_fracture_{key}.bgeo.sc").replace("\\", "/")
    if not os.path.exists(path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        build = create(geo, "rbdmaterialfracture", "fracture_build")
        build.setInput(0, source)
        tmp = path + ".tmp.bgeo.sc"
        build.geometry().saveToFile(tmp)
        os.replace(tmp, path)  # a cook that was interrupted leaves no half-written cache
        build.destroy()
    reader = create(geo, "file", "fracture")
    set_parm(reader, ["file"], path)
    return reader


def scene_building(start_x=-32.0):
    p = Pieces("building")
    ground(p, 80.0)
    geo = p.geo

    # --- The building, from Box SOPs only: per floor a slab and the walls, split into panels.
    # Parts touch but never overlap (overlapping convex hulls would push apart on frame 1).
    floors, width, storey, slab, wall, bays = 8, 12.0, 3.0, 0.3, 0.4, 3
    half = width / 2
    parts = []  # (centre, size)
    for f in range(floors):
        base = f * storey
        parts.append(((0.0, base + slab / 2, 0.0), (width, slab, width)))
        h = storey - slab
        y = base + slab + h / 2
        for b in range(bays):  # walls along x (front / back), full width, split into bays
            length = width / bays
            x = -half + length * (b + 0.5)
            for z in (-half + wall / 2, half - wall / 2):
                parts.append(((x, y, z), (length, h, wall)))
        inner = width - 2 * wall
        for b in range(bays):  # walls along z (sides), between the front and back walls
            length = inner / bays
            z = -half + wall + length * (b + 0.5)
            for x in (-half + wall / 2, half - wall / 2):
                parts.append(((x, y, z), (wall, h, length)))
    parts.append(((0.0, floors * storey + slab / 2, 0.0), (width, slab, width)))  # the roof
    unit = create(geo, "box", "building_unit_box")  # a 1 m polygon box, scaled per part
    set_parm(unit, "size", (1.0, 1.0, 1.0))
    sizes = ", ".join(vec(size) for _, size in parts)
    layout = make_points(
        geo, "building_parts", [([centre for centre, _ in parts], f"vector sizes[] = array({sizes});\nv@scale = sizes[@ptnum];")],
        lambda offset, number: "", "One point per building part (slab or wall panel) at its centre, and its size as "
                                   "'scale', which Copy to Points applies to the unit box.")
    copies = create(geo, "copytopoints", "building_copy")
    copies.setInput(0, unit)
    copies.setInput(1, layout)
    set_parm(copies, ["pack", "packgeo"], 0)
    named = create(geo, "attribwrangle", "name_parts")
    named.setInput(0, copies)
    set_parm(named, "class", 1)  # primitives
    set_parm(named, "snippet", "// Each copy is a 6-face box: name every part, so each is fractured on its own.\n"
                               's@name = sprintf("part%d", @primnum / 6);')
    fracture = cached_fracture(geo, named, repr(parts))
    # Concrete (the default material) breaks every named part into chunks. Box3D Configure packs the chunks by their
    # name and gives them their settings: dynamic, concrete density, a convex hull each.
    pieces = configure(geo, "piece_configure", fracture,
                       [("", {"active": 1, "density": 2400.0, "bullet_georep": "convexhull", "bullet_autofit": 1})])
    body = create(geo, "attribwrangle", "piece_colour")
    body.setInput(0, pieces)
    set_parm(body, "snippet", """// Each chunk a slightly different grey concrete.
float shade = 0.62 + 0.12 * rand(@ptnum + 0.5);
v@Cd = set(shade, shade * 0.98, shade * 0.93);
""")
    p.merge.setInput(len(p.merge.inputs()), body)

    # --- Glue between touching pieces, across cracks and between parts.
    connect = create(geo, "connectadjacentpieces", "connect_pieces")
    connect.setInput(0, fracture, 0)
    # RBD Constraint Properties (Edit) makes every line a glue bond: it writes constraint_name, which picks the Glue
    # settings on the Box3D Solver by their Data Name, and the bond's Strength, which multiplies the Solver's.
    strength = 3.0e5
    glue_lines = create(geo, "rbdconstraintproperties", "glue_properties")
    glue_lines.setInput(1, connect)
    set_parm(glue_lines, "action", 0)  # Edit: only what is ticked
    set_parm(glue_lines, "doconstrainttype", 1)
    set_parm(glue_lines, "constrainttype", 0)  # Glue
    set_parm(glue_lines, "doconstraintname", 1)
    set_parm(glue_lines, "constraintname", "Glue")
    set_parm(glue_lines, "doglue_strength", 1)
    set_parm(glue_lines, "glue_strength", strength)
    # A tap, not the object's output: OUT, an Output SOP, follows the solver (one output index per network).
    constraints = create(geo, "null", "OUT_constraints")
    constraints.setInput(0, glue_lines, 1)  # output 1 is the constraints

    # --- A heavy ball thrown at the third floor.
    radius, speed, target_y = 1.5, 30.0, 7.5
    flight = (half - start_x) / speed
    start_y = target_y + 0.5 * 9.80665 * flight * flight  # falls to the third floor by the time it arrives
    p.stream("ball", p.shape_sphere("ball", radius, freq=4),
             f"v@P = {vec((start_x, start_y, 0.0))};\nv@Cd = {{0.2, 0.2, 0.22}};",
             note="the ball: steel density, so about 110 tonnes", density=8000.0, georep="sphere")
    p.finish(
        "// The ball is thrown at the building (the solver keeps the points' v).\n"
        f'v@v = s@name == "ball" ? {vec((speed, 0, 0))} : {{0, 0, 0}};')

    sop = solver_sop(p, network=constraints.path())
    pieces = p.count - 2  # the ground and the ball
    bonds = len(cooked_geometry(constraints).prims())
    note = f"""BUILDING: an {floors}-storey concrete building in {pieces} pieces, held by {bonds}
glue bonds, hit by a 110-tonne ball.

building_sim makes the floors and wall panels from Box SOPs, RBD Material Fracture
(Concrete) breaks each one into chunks, and Connect Adjacent Pieces joins every pair of
touching chunks with a line: one glue bond each.

Breaking: the Glue Strength ({strength:g}) on glue_properties (RBD Constraint Properties) sets how much impulse
from hits a bond takes before it breaks. At this Strength the building
stops the ball; a lower one lets it plow in.

Try: lower Glue Strength on glue_properties for a weaker building, raise it for one that only
dents; change the ball's speed or height in the pieces' wrangles; on 'fracture', change
the number of chunks."""
    return finish_scene(sop, 240, note)


def bridge_deck(p, span=14.0, links=16, height=5.0, sag=3.44):
    """The hinge points of a sagging bridge, as nodes: a Line SOP across the span bent into a parabola by a point
    wrangle (`sag` deep in the middle, deep enough to take up the slack of `links` one-metre planks) and a Resample SOP
    cutting it into `links` segments of equal length, so it has links + 1 points from post to post. Returns the
    Resample SOP."""
    line = create(p.geo, "line", "bridge_curve")
    set_parm(line, "origin", (-span / 2, height, 0.0))
    set_parm(line, "dir", (1.0, 0.0, 0.0))
    set_parm(line, "dist", span)
    set_parm(line, "points", 200)
    bend = create(p.geo, "attribwrangle", "bridge_sag")
    bend.setInput(0, line)
    set_parm(bend, "snippet", f"""// A parabola, {num(sag)} m lower in the middle than at the posts.
@P.y = {num(height)} - {num(sag)} * (1.0 - pow(2.0 * @P.x / {num(span)}, 2));
""")
    hinges = create(p.geo, "resample", "bridge_hinges")
    hinges.setInput(0, bend)
    set_parm(hinges, "dolength", 0)
    set_parm(hinges, "dosegs", 1)
    set_parm(hinges, "segs", links)
    return hinges


def scene_bridge_chain():
    p = Pieces("bridge_chain")
    ground(p)
    # Rope bridge: planks hinged to each other and to two static posts (revolute joints turn
    # about the joint's z axis, which runs across the bridge here).
    planks, height = 16, 5.0
    deck = bridge_deck(p, links=planks, height=height)
    p.boxes("posts", (1.0, height, 2.0),
            's@name = @ptnum == 0 ? "post_left" : "post_right";\nv@Cd = {0.5, 0.35, 0.25};',
            [(-7.5, height / 2, 0), (7.5, height / 2, 0)], "static posts", active=0)
    # Each plank is centred between two hinges and turned to the chord between them; the last hinge has no plank
    # after it.
    between = create(p.geo, "attribwrangle", "plank_places")
    between.setInput(0, deck)
    set_parm(between, "snippet", """// The plank after this hinge: centred between it and the next, along the chord.
vector next = point(0, "P", @ptnum + 1);
v@dir = next - @P;
@P = (@P + next) / 2;
if (@ptnum == npoints(0) - 1) i@group_last = 1;
""")
    places = create(p.geo, "blast", "plank_places_without_last")
    places.setInput(0, between)
    set_parm(places, "group", "last")
    set_token(places, "grouptype", "points")
    p.boxes("planks", (0.92, 0.1, 1.6),
            "// Each plank lies along the sagging curve: its angle about z.\n"
            's@name = sprintf("plank%d", @ptnum);\n'
            "p@orient = quaternion(atan2(v@dir.y, v@dir.x), {0, 0, 1});\n"
            "v@Cd = {0.75, 0.6, 0.4};", places, "bridge planks, laid along the sagging curve")
    # The hinges are the deck's points: each joins the plank before it (the left post for the first) to the plank
    # after it (the right post for the last).
    hinges = p.joint_points("bridge", deck, """// The revolute hinge at this point of the curve, joining the body before it to the body at it.
s@name = @ptnum == npoints(0) - 1 ? "post_right" : sprintf("plank%d", @ptnum);
s@name_a = @ptnum == 0 ? "post_left" : sprintf("plank%d", @ptnum - 1);
s@constraint_name = "hinges";
p@orient = {0, 0, 0, 1};
""")
    # 20 layers of 12 crates (6 across, 2 deep), each layer 0.8 higher and shifted a little
    ncrates = 240
    p.boxes("crates", (0.6, 0.6, 0.6), """\
// Each layer is 6 across and 2 deep; the crates are shifted a little and each turned a different amount about y.
int i = @ptnum;
v@P = set(-5 + 2 * (i % 6) + 0.1 * frac(i * 0.618), 8 + (i / 12) * 0.8,
          -0.35 + 0.7 * ((i / 6) % 2) + 0.05 * frac(i * 0.37));
p@orient = quaternion(i, {0, 1, 0});
s@name = sprintf("crate%d", i);
v@Cd = hsvtorgb(set(i / 240.0, 0.65, 0.95));
""", ncrates, "crates dropped onto the bridge")

    # Chain: links joined end to end by spherical joints, pinned to the world at one end,
    # starting straight out so it swings down into a small tower.
    chains, n, pitch = 4, 24, 0.5
    p.boxes("links", (0.44, 0.12, 0.12), f"""\
// Chain c, link i: a row along x at the chain's pivot (-6, 13, -6 - 3 c).
int c = @ptnum / {n};
int i = @ptnum % {n};
v@P = set(-6.0 + (i + 0.5) * {num(pitch)}, 13.0, -6.0 - 3.0 * c);
s@name = sprintf("link%d_%d", c, i);
v@Cd = {{0.8, 0.8, 0.85}};
""", chains * n, "chain links, four chains side by side")
    # A ball joint at the start of each link: its own point moved back half a link, joining it to the link before
    # (the world for the first).
    ball_joints = p.joint_points("chain", p.stream_points["links"], f"""// The ball joint at the start of this link.
s@name_a = @ptnum % {n} == 0 ? "" : sprintf("link%d_%d", @ptnum / {n}, @ptnum % {n} - 1);
@P.x -= {num(pitch / 2)};
s@constraint_name = "ball_joints";
""")
    p.boxes("tower", (1, 1, 1), """\
// Three boxes stacked in front of each chain's pivot.
int c = @ptnum / 3;
int k = @ptnum % 3;
v@P = set(-7.5, 0.5 + k * 1.001, -6.0 - 3.0 * c);
s@name = sprintf("tower%d_%d", c, k);
v@Cd = hsvtorgb(set(0.6 + k * 0.1, 0.65, 0.95));
""", chains * 3, "a small tower in each chain's path")

    p.finish()
    all_joints = create(p.geo, "merge", "joint_points")
    all_joints.setInput(0, hinges)
    all_joints.setInput(1, ball_joints)
    network = p.joint_lines("bridge_chain", all_joints)
    sop = solver_sop(p, network=network, joints=[("box3d_revoluteconrel", "hinges", {}, "hinges"),
                                                 ("box3d_sphericalconrel", "ball_joints", {}, "ball_joints")])
    note = f"""BRIDGE AND CHAINS: {p.count - 1} bodies, {planks + 1 + chains * n} of them joined by constraints.

The bridge's hinge points are a Line SOP bent into a parabola (bridge_sag) and cut into
equal lengths by Resample (bridge_hinges); the planks sit between them. Each joint is a
polyline (bridge_chain_line) copied onto a point that holds the body before it (name_a) and
the body at it (name); an empty name pins to the world. The polyline's constraint_name picks which of the Box3D Solver's joint settings it uses:
  - the bridge planks use 'hinges', the Revolute settings (hinges turning about the
    joint's z axis);
  - the chain links use 'ball_joints', the Spherical settings, in four chains side by side.
The crates dropped onto the bridge are free bodies.

Try: in the solver's Revolute settings, turn on Enable Spring or limits; turn on Breakable
for the Spherical joints with a low Break Force and the chain snaps when it hits the tower."""
    return finish_scene(sop, 240, note)


def scene_wrecking_ball():
    p = Pieces("wrecking_ball")
    ground(p)
    rows, per_row, depth = 30, 24, 3
    per_pair = 2 * per_row - 1  # an even row of 24 bricks, then an odd one of 23, offset half a brick
    bricks = depth * rows // 2 * per_pair
    p.boxes("bricks", (0.5, 0.5, 1.0), f"""\
// Depth d, row, brick i: the rows alternate between {per_row} bricks and {per_row - 1} (offset half a brick).
int d = @ptnum / {bricks // depth};
int m = @ptnum % {bricks // depth};
int odd = m % {per_pair} >= {per_row};
int row = 2 * (m / {per_pair}) + odd;
int i = m % {per_pair} - odd * {per_row};
float z = (i - {(per_row - 1) / 2}) * 1.002 + odd * 0.5;
float shade = 0.85 + 0.15 * ((i * 7 + row * 3 + d * 2) % 5) / 4.0;
v@P = set(1.5 + d * 0.501, 0.25 + row * 0.501, z);
s@name = sprintf("brick%d_%d_%d", d, row, i);
v@Cd = set(0.7, 0.32, 0.22) * shade;
""", bricks, "a running-bond brick wall, three bricks thick")
    pivot, ball_start = (0.0, 14.0, 0.0), (-9.0, 14.0, 0.0)
    p.stream("ball", p.shape_sphere("ball", 1.0, freq=4),
             f"v@P = {vec(ball_start)};\nv@Cd = {{0.2, 0.2, 0.22}};",
             note="the wrecking ball: steel density, so about 33 tonnes", density=8000.0, georep="sphere")
    p.finish()
    network = network_sop("wrecking_network", [("", pivot, "ball", ball_start, "rope")], parent=p.geo)
    sop = solver_sop(p, network=network, joints=[("box3d_distanceconrel", "rope", {}, "rope")])
    note = f"""WRECKING BALL: a {bricks}-brick wall and a heavy ball on a rigid rope.

The rope is one Distance joint between the world (empty name) and the ball:
it keeps the starting distance between its two ends (9 m) and lets the ball swing freely.
The ball's density point attribute (8000) makes it much heavier than the bricks.

Try: in the solver's Distance settings, turn on Enable Spring for a bungee; change the
ball's start height in wrecking_ball_sim; add Weld lines and weld the bricks together."""
    return finish_scene(sop, 240, note)


def scene_paddle_mixer():
    p = Pieces("paddle_mixer")
    ground(p, 60.0)
    # Tank inside: 2 * half_x wide (x), 2 * half_z deep (z), `height` tall. The paddle turns about z
    # through the hub, so it must clear the floor and the side walls: hub height > half its length.
    half_x, half_z, height, wall = 8.0, 5.75, 22.0, 0.3
    paddle = (2 * half_x - 3.0, 0.6, 2 * half_z - 0.5)  # length (x), thickness, depth (z)
    hub = (0.0, paddle[0] / 2 + 0.3, 0.0)
    outer_x = half_x + wall
    tank = [("tank_left", (wall, height, 2 * half_z), (-half_x - wall / 2, height / 2, 0)),
            ("tank_right", (wall, height, 2 * half_z), (half_x + wall / 2, height / 2, 0)),
            ("tank_back", (2 * outer_x, height, wall), (0, height / 2, -half_z - wall / 2)),
            ("tank_front", (2 * outer_x, height, wall), (0, height / 2, half_z + wall / 2))]
    for tag, size, pos in tank:
        p.boxes(tag, size, f"v@P = {vec(pos)};\nv@Cd = {{0.55, 0.65, 0.75}};", note="a static wall of the tank", active=0)
    p.boxes("paddle", paddle, f"v@P = {vec(hub)};\nv@Cd = {{0.9, 0.5, 0.15}};",
            note="the paddle, hinged to the world at its middle")
    radius, pitch = 0.17, 0.4
    nx = int((2 * half_x - 0.4) / pitch)
    nz = int((2 * half_z - 0.4) / pitch)
    y0 = hub[1] + paddle[1] / 2 + 0.3
    ny = int((height - 1.0 - y0) / pitch)
    vex = f"""\
// Balls in a lattice above the paddle, filling the tank: ptnum counts along x, then z, then up.
int nx = {nx};
int nz = {nz};
int i = @ptnum % nx;
int j = (@ptnum / nx) % nz;
int k = @ptnum / (nx * nz);
v@P = set((i - (nx - 1) * 0.5) * {num(pitch)}, {num(y0)} + k * {num(pitch)}, (j - (nz - 1) * 0.5) * {num(pitch)});
v@P += 0.02 * (vector(rand(@ptnum)) - 0.5);
s@name = sprintf("ball%d", @ptnum);
v@Cd = hsvtorgb(set(rand(@ptnum + 0.3), 0.6, 0.95));
"""
    p.stream("balls", p.shape_sphere("balls", radius, freq=2), vex, nx * nz * ny, "the balls", georep="sphere")
    p.finish(
        "// See-through front wall (packed primitives draw with their point's Alpha).\n"
        'f@Alpha = s@name == "tank_front" ? 0.15 : 1.0;')
    network = network_sop("mixer_network", [("", hub, "paddle", hub, "motor_hinge")], parent=p.geo)
    speed = 60.0
    sop = solver_sop(p, network=network, joints=[
        ("box3d_revoluteconrel", "motor_hinge",
         {"enable_motor": 1, "motor_speed": speed, "max_motor_torque": 1.0e9}, "motor_hinge")])
    note = f"""PADDLE MIXER: a motor-driven paddle churning {p.count - 6} balls.

The paddle ({paddle[0]:g} m long) is hinged to the world by a Revolute joint (axis
along z, out of the tank) with Enable Motor on: Motor Speed {speed:g} degrees/second, and Max
Motor Torque high enough to push through hundreds of tonnes of balls. The front wall is
drawn see-through.

Try: in motor_hinge_properties (a Box3D Constraint Properties node), lower Max Motor Torque until the balls stall the
paddle, reverse Motor Speed, or turn on Enable Limit to make it rock between two angles. In
this script, half_x / half_z / height size the tank and the ball count follows."""
    return finish_scene(sop, 480, note)


def scene_forces():
    p = Pieces("forces")
    ground(p, 80.0)
    # Light boxes (density 50, so about 1.4 kg each) on the ground, in a square field.
    rows, size, pitch = 40, 0.3, 0.55
    vex = f"""\
// A {rows} x {rows} field of light boxes resting on the ground, coloured by position.
int i = @ptnum % {rows};
int j = @ptnum / {rows};
v@P = set((i - ({rows} - 1) * 0.5) * {num(pitch)}, {num(size / 2 + 0.001)}, (j - ({rows} - 1) * 0.5) * {num(pitch)});
s@name = sprintf("box%d", @ptnum);
v@Cd = hsvtorgb(set(0.08 + 0.5 * j / ({rows} - 1.0), 0.7, 0.95));
"""
    p.stream("boxes", p.shape_box("boxes", (size, size, size)), vex, rows * rows, "the boxes", density=50.0)
    p.finish()
    sop = solver_sop(p, parms={"forceswake": 1})  # resting boxes wake up when a force reaches them

    # The solver's FORCES subnet runs before each Box3D step (PRESOLVE): a POP Wrangle blows a fan's push into each
    # piece's `force` point attribute, and a POP Force adds turbulence to it. The Box3D Solver applies `force` for
    # one step and then clears it.
    half = (rows - 1) * pitch / 2
    forces = sop.node("dopnet/FORCES")
    fan = forces.createNode("popwrangle", "fan_force")
    set_parm(fan, "snippet", f"""\
// A fan blowing from the left of the field: a push along its direction that fades with distance and off its axis.
vector origin = {vec((-half - 4.0, 0.5, 0.0))};
vector direction = normalize({vec((1.0, 0.35, 0.0))});
vector r = @P - origin;
float distance = length(r);
float on_axis = smooth(0.6, 0.9, dot(r, direction) / max(distance, 0.001));
v@force += direction * 26.0 * exp(-distance / 12.0) * on_axis;
""")
    popforce = forces.createNode("popforce", "pop_turbulence")
    popforce.setInput(0, fan)
    set_parm(popforce, "amp", 8.0)
    set_parm(popforce, "swirlsize", 2.0)
    forces.node("PRESOLVE").setInput(0, popforce)
    place_above(forces, "PRESOLVE", [popforce, fan])  # not layoutChildren: the asset's own FORCES layout stays

    note = f"""FORCES: {p.count - 1} light boxes pushed by a fan and a POP force.

fan_force (POP Wrangle, in the Box3D Solver's FORCES subnet on PRESOLVE): blows from the
left edge of the field, writing a push into each box's 'force' point attribute.

pop_turbulence (POP Force, after it): adds noise to the same 'force' attribute. The
Box3D Solver applies 'force' (and 'torque') for one step and then clears it, so the
forces don't pile up.

Forces Wake Bodies is on, so boxes that have fallen asleep wake when a force reaches them.

Try: change the fan's origin, direction or strength in its snippet; raise the POP Force's
Amplitude, or set its Force for a steady push; dive into the solver and add a POP Wrangle
for a vortex or an explosion."""
    return finish_scene(sop, 240, note)


def scene_terrain():
    p = Pieces("terrain")
    # The terrain: a HeightField SOP whose height layer a Volume Wrangle shapes into hills
    # sloping down towards +x. It is an object of its own (terrain_terrain), shown beside the bodies' (terrain_sim):
    # the Solver SOP draws only its bodies.
    terrain = terrain_geo("terrain")
    hf = create(terrain, "heightfield", "heightfield")
    set_parm(hf, "size", (60.0, 60.0))
    set_parm(hf, "gridspacing", 0.4)
    hills = create(terrain, "volumewrangle", "hills")
    hills.setInput(0, hf)
    set_parm(hills, "snippet", """\
// Rolling hills on a slope that falls towards +x (the height layer, in metres).
@height = 3.0 * sin(@P.x * 0.16) * cos(@P.z * 0.13)
        + 1.2 * sin(@P.x * 0.45 + @P.z * 0.3)
        - 0.12 * @P.x;""")
    out_terrain = create(terrain, "output", "OUT_terrain")
    out_terrain.setInput(0, hills)
    display(out_terrain)
    cooked_geometry(out_terrain)

    kinds = [("boxes", "box"), ("spheres", "sphere"), ("capsules", "capsule")]
    shapes = [p.shape_box("boxes", (0.8, 0.8, 0.8)), p.shape_sphere("spheres", 0.45),
              p.shape_tube("capsules", 0.25, 1.0)]
    for k, ((tag, rep), shape) in enumerate(zip(kinds, shapes)):
        cd = rainbow(k / len(kinds))
        vex = f"""\
// 10 x 10 bodies of one shape high above the slope: ptnum counts columns, then rows.
int i = @ptnum / 10;
int j = @ptnum % 10;
v@P = set(-18.0 + (i - 4.5) * 2.0 + {num(0.6 * k)}, {num(12.0 + k * 2.5)} + 0.3 * ((i + j) % 3), (j - 4.5) * 2.0);
// tumble a little
p@orient = quaternion(0.4 * (i + 2 * j + {k}), {{0.6, 0.0, 0.8}});
s@name = sprintf("{tag}%d_%d", i, j);
v@Cd = {vec(cd)};
"""
        p.stream(tag, shape, vex, 100, f"{tag}: Default Shape '{rep}'", georep=rep)
    p.finish()
    # The solver's Ground Type Height Field: the pieces collide with a Box3D height field made from the height layer.
    sop = solver_sop(p, ground_field=out_terrain.path())

    note = f"""TERRAIN: {p.count} bodies tumble down hills made with a HeightField SOP.

The Box3D Solver's Ground Type is Height Field, reading OUT_terrain, whose geometry is a
height field (a 2D volume named 'height'). The solver turns it into a Box3D height field:
the same grid and heights, no polygons needed.

Try: change the hills wrangle, or add a HeightField Noise or HeightField Erode SOP before
OUT_terrain; set the ground's Friction or Bounce in the solver's Collision tab."""
    return finish_scene(sop, 240, note, also_shown=[terrain])


def named(names, cd):
    """The point wrangle of a stream whose bodies are named one by one (its positions are the Add SOP's): each point
    takes its name from the list, and the stream's colour."""
    if len(names) == 1:
        return f's@name = "{names[0]}";\nv@Cd = {vec(cd)};'
    listed = ", ".join(f'"{name}"' for name in names)
    return f"string names[] = array({listed});\ns@name = names[@ptnum];\nv@Cd = {vec(cd)};"


def scene_car_park():
    """Every Box3D joint type, each doing the job it is made for. The car drives along +x."""
    # Grip: rubber wheels on a rough road (friction 1.0 for the ground, 1.2 for the wheels), slippery plastic bollards
    # (0.2), everything else in between. Little bounce (Box3D Data's default is 0.5). Each stream's Configure sets them.
    p = Pieces("car_park", friction=0.6, bounce=0.1)
    ground(p, 80.0, friction=1.0)
    up = quat_about((1, 0, 0), -math.pi / 2)  # a joint frame whose z axis points up (world y)
    wheel_axes = quat_about((0, 0, 1), math.pi / 2)  # x up (suspension, steering), z along the axle
    backward = quat_about((0, 1, 0), -math.pi / 2)  # z along -x, down the trailer's drawbar
    lines = []  # (piece A, anchor A, piece B, anchor B, constraint_name[, orient])

    # --- The car: a body (one convex hull around chassis and cabin) on four wheels.
    x0 = -14.0  # the car's centre
    body_y, wheel_r, wheel_w = 0.75, 0.34, 0.2
    wheel_y = math.hypot(wheel_r, wheel_w / 2) + 0.002  # the fitted sphere just encloses the tube
    p.stream("car_body", p.shape_parts("car_body", [((4.0, 0.55, 1.7), (0, 0, 0)),
                                                    ((2.2, 0.55, 1.5), (-0.2, 0.55, 0))]),
             named(["car_body"], (0.75, 0.12, 0.1)), [(x0, body_y, 0)],
             "the car's body: chassis and cabin, about 900 kg", density=150.0, georep="convexhull")
    car_wheels, car_wheel_names = [], []
    for tag, dx in (("f", 1.35), ("r", -1.35)):
        for side, z in (("l", 0.95), ("r", -0.95)):
            name = f"wheel_{tag}{side}"
            centre = (x0 + dx, wheel_y, z)
            car_wheels.append(centre)
            car_wheel_names.append(name)
            lines.append(("car_body", centre, name, centre, "front_wheels" if tag == "f" else "rear_wheels",
                          wheel_axes))
    p.stream("car_wheels", p.shape_wheel("car_wheels", wheel_r, wheel_w), named(car_wheel_names, (0.12, 0.12, 0.13)),
             car_wheels, "the car's wheels (sphere shapes: they roll smoothly)", density=300.0, georep="sphere", friction=1.2)

    # Tow bar under the rear bumper, bolted (welded) to the car; the hitch ball is on its end.
    towbar = (x0 - 1.75, 0.42, 0.0)
    hitch = (x0 - 1.9, 0.5, 0.0)
    p.boxes("tow_bar", (0.5, 0.1, 0.1), named(["tow_bar"], (0.3, 0.3, 0.32)), [towbar],
            "the tow bar, a separate steel part bolted under the car", density=7800.0)
    lines.append(("car_body", towbar, "tow_bar", towbar, "bolted"))

    # --- The trailer: bed, side rails and a drawbar whose coupler sits on the hitch ball, tucked
    # under the car's bumper (so the car's and the trailer's shapes overlap there).
    tx = x0 - 4.7  # the bed's centre
    p.stream("trailer", p.shape_parts("trailer", [((2.6, 0.15, 1.6), (0, 0, 0)),
                                                  ((2.6, 0.25, 0.06), (0, 0.2, 0.77)),
                                                  ((2.6, 0.25, 0.06), (0, 0.2, -0.77)),
                                                  ((1.6, 0.12, 0.12), (2.1, -0.22, 0))]),
             named(["trailer"], (0.35, 0.45, 0.6)), [(tx, 0.75, 0)],
             "the trailer: bed, rails and drawbar in one convex hull", density=120.0, georep="convexhull")
    lines.append(("tow_bar", hitch, "trailer", hitch, "hitch_ball", backward))
    lines.append(("car_body", hitch, "trailer", hitch, "no_collide"))
    trailer_r, trailer_w = 0.29, 0.16
    trailer_y = math.hypot(trailer_r, trailer_w / 2) + 0.002
    trailer_wheels, trailer_wheel_names = [], []
    for side, z in (("l", 0.95), ("r", -0.95)):
        centre = (tx - 0.2, trailer_y, z)
        trailer_wheels.append(centre)
        trailer_wheel_names.append(f"trailer_wheel_{side}")
        lines.append(("trailer", centre, f"trailer_wheel_{side}", centre, "trailer_wheels", wheel_axes))
    p.stream("trailer_wheels", p.shape_wheel("trailer_wheels", trailer_r, trailer_w),
             named(trailer_wheel_names, (0.12, 0.12, 0.13)), trailer_wheels, "the trailer's wheels", density=300.0, georep="sphere", friction=1.2)
    # A tall crate strapped down on the bed (welded): too tall for the height bar.
    crate_size = (1.3, 1.8, 1.3)
    bed_top = 0.825
    p.boxes("crate", crate_size, named(["crate"], (0.7, 0.52, 0.3)), [(tx, bed_top + crate_size[1] / 2 + 0.002, 0)],
            "the load, strapped to the trailer", density=100.0)
    lines.append(("trailer", (tx, bed_top, 0), "crate", (tx, bed_top, 0), "bolted"))

    # --- A camera drone following the car: a motor joint to the car body holds it above the
    # trailer with capped force (its thrust); a parallel joint to the world keeps it level (its
    # flight controller) and leaves it free to turn about the vertical.
    drone = (x0 - 4.0, 5.0, 0.0)
    p.stream("drone", p.shape_parts("drone", [((0.6, 0.12, 0.6), (0, 0, 0))]
                                    + [((0.28, 0.03, 0.28), (sx * 0.3, 0.08, sz * 0.3))
                                       for sx in (-1, 1) for sz in (-1, 1)]),
             named(["drone"], (0.15, 0.15, 0.17)), [drone],
             "a camera drone, about 10 kg", density=70.0)
    lines.append(("car_body", drone, "drone", drone, "drone_follow"))
    lines.append(("", drone, "drone", drone, "drone_level", up))

    # --- The entrance: two spring-loaded swing gates on static posts (revolute, axis up).
    xg, post_z = -8.0, 1.7
    p.boxes("gate_posts", (0.2, 1.5, 0.2),
            named([f"gate_post_{n}" for n in "lr"], (0.5, 0.5, 0.52)),
            [(xg, 0.75, post_z), (xg, 0.75, -post_z)], "static gate posts", active=0)
    p.boxes("gates", (0.12, 1.0, 1.55),
            named([f"gate_{n}" for n in "lr"], (0.92, 0.92, 0.9)),
            [(xg, 0.75, 0.85), (xg, 0.75, -0.85)], "the gate leaves", density=150.0)
    for n, s in (("l", 1), ("r", -1)):
        hinge = (xg, 0.75, s * 1.62)
        lines.append((f"gate_post_{n}", hinge, f"gate_{n}", hinge, "gate_hinges", up))

    # --- A height bar hung on two chains from a static gantry (distance joints used as chains).
    xc, beam_y, bar_y = 0.0, 3.5, 2.35
    p.boxes("gantry_posts", (0.25, beam_y - 0.15, 0.25),
            named([f"gantry_post_{n}" for n in "lr"], (0.5, 0.5, 0.52)),
            [(xc, (beam_y - 0.15) / 2, 2.3), (xc, (beam_y - 0.15) / 2, -2.3)], "static gantry posts", active=0)
    p.boxes("gantry_beam", (0.3, 0.3, 4.85), named(["gantry"], (0.5, 0.5, 0.52)), [(xc, beam_y, 0)],
            "the static gantry beam", active=0)
    p.boxes("height_bar", (0.12, 0.12, 3.2), named(["height_bar"], (0.95, 0.8, 0.1)), [(xc, bar_y, 0)],
            "the hanging height bar: the car fits under it, the crate does not", density=300.0)
    chain = (beam_y - 0.15) - (bar_y + 0.06)
    for z in (1.3, -1.3):
        lines.append(("gantry", (xc, beam_y - 0.15, z), "height_bar", (xc, bar_y + 0.06, z), "chains"))

    # --- Flexible lane bollards on the centre line: a sprung ball joint at the base (spherical)
    # lets each bend any way and stands it back up; the twist limit keeps it from spinning on its
    # base, as a bolted-down one cannot (twisted far round, the spring's way back is ambiguous).
    bollards = []
    for i, xb in enumerate((5.0, 6.5, 8.0)):
        bollards.append((xb, 0.46, 0))
        base = (xb, 0.09, 0)  # the centre of the capsule's bottom cap: it pivots without digging in
        lines.append(("", base, f"bollard{i}", base, "bollard_base", up))
    p.stream("bollards", p.shape_tube("bollards", 0.08, 0.9), named([f"bollard{i}" for i in range(3)], (1.0, 0.45, 0.05)),
             bollards, "flexible bollards", density=400.0, georep="capsule", friction=0.2)

    # --- A spring buffer stop at the end of the road: a plate sliding along x (prismatic).
    xs = 16.15
    p.boxes("buffer_block", (0.6, 1.4, 3.0), named(["buffer_block"], (0.45, 0.45, 0.47)), [(xs + 1.45, 0.7, 0)],
            "the static concrete block behind the buffer", active=0)
    p.boxes("buffer_plate", (0.3, 1.0, 2.6), named(["buffer_plate"], (0.95, 0.75, 0.1)), [(xs, 0.7, 0)],
            "the buffer plate", density=300.0)
    lines.append(("buffer_block", (xs, 0.7, 0), "buffer_plate", (xs, 0.7, 0), "buffer_slide"))

    p.finish()
    network = network_sop("car_park_network", lines, parent=p.geo)

    def rel(kind, name, comment, **parms):
        """One joint type's settings; the lines' constraint_name is `name`. The comment is the note's line for it."""
        del comment
        return (f"box3d_{kind}conrel", name, parms, name)

    suspension = dict(enable_suspension_spring=1, suspension_stiffness=5.0, suspension_damping_ratio=0.7,
                      enable_suspension_limit=1, lower_suspension_limit=-0.15, upper_suspension_limit=0.15)
    joints = [
        rel("wheel", "front_wheels", "Wheel: suspension + steering (held straight)",
            **suspension, enable_steering=1, steering_stiffness=10.0, steering_damping_ratio=0.7,
            target_steering_angle=0.0, max_steering_torque=500.0, enable_steering_limit=1,
            lower_steering_limit=-35.0, upper_steering_limit=35.0),
        rel("wheel", "rear_wheels", "Wheel: suspension + spin motor (rear-wheel drive)",
            **suspension, enable_spin_motor=1, spin_speed=-450.0, max_spin_torque=600.0),
        rel("wheel", "trailer_wheels", "Wheel: suspension only, free rolling", **suspension),
        rel("weld", "bolted", "Weld: tow bar bolted to the car, crate strapped to the trailer"),
        rel("spherical", "hitch_ball", "Spherical: tow ball, cone and twist limits stop jackknifing",
            enable_cone_limit=1, cone_angle=60.0, enable_twist_limit=1, lower_twist_angle=-15.0,
            upper_twist_angle=15.0),
        rel("filter", "no_collide", "Filter: car body and trailer overlap at the hitch, never collide"),
        rel("motor", "drone_follow", "Motor: drone holds its place over the trailer, capped thrust",
            linear_stiffness=1.0, linear_damping_ratio=0.5, angular_stiffness=0.0, angular_damping_ratio=0.0,
            max_spring_force=200.0, max_spring_torque=0.0, max_velocity_force=0.0, max_velocity_torque=0.0),
        rel("parallel", "drone_level", "Parallel: keeps the drone level, free to turn about the vertical",
            stiffness=2.0, damping_ratio=1.0),
        rel("revolute", "gate_hinges", "Revolute: self-closing spring hinges",
            enable_spring=1, stiffness=1.0, damping_ratio=0.3, target_angle=0.0,
            enable_limit=1, lower_angle=-100.0, upper_angle=100.0),
        rel("distance", "chains", "Distance: chains, slack up to their length",
            enable_spring=1, stiffness=0.0, enable_limit=1, min_length=0.0, limit_max_length=1,
            max_length=chain),
        rel("spherical", "bollard_base", "Spherical: sprung rubber base, bends up to 85 degrees, no spinning",
            enable_spring=1, stiffness=3.0, damping_ratio=0.3, enable_cone_limit=1, cone_angle=85.0,
            enable_twist_limit=1, lower_twist_angle=-10.0, upper_twist_angle=10.0),
        rel("prismatic", "buffer_slide", "Prismatic: buffer plate slides along the road on a spring",
            enable_spring=1, stiffness=2.0, damping_ratio=0.5, target_translation=0.0,
            enable_limit=1, lower_translation=-0.05, upper_translation=1.0),
    ]
    sop = solver_sop(p, network=network, joints=joints)

    note = f"""CAR PARK: every Box3D joint type, each doing its real-world job. A car towing a
trailer drives through a car park entrance and into a buffer stop.

  Wheel      the car's and trailer's wheels: suspension spring and limits; the rear
             wheels have a spin motor (the drive), the front ones steering.
  Weld       parts fixed together: the tow bar bolted to the car, the crate strapped
             to the trailer.
  Spherical  the tow ball (cone and twist limits stop the trailer jackknifing or
             rolling over), and the rubber base of each flexible bollard: it bends
             any way when the car runs it over and its spring stands it back up.
  Filter     the trailer's coupler tucks under the car's bumper: their shapes overlap,
             so a filter joint stops them colliding (no other effect).
  Motor      the camera drone: a spring holds it at its place over the trailer, with
             Max Spring Force (200 N) as its thrust, so it lags and sways.
  Parallel   the drone's flight controller: keeps it level, free to turn about the
             vertical.
  Revolute   the entrance gates: spring hinges that swing shut behind the trailer.
  Distance   the chains of the height bar: slack (Enable Spring with Stiffness 0) up
             to Max Length ({chain:.2f} m). The car fits under; the crate knocks the bar.
  Prismatic  the buffer stop: the plate slides along the road only, on a spring,
             within its limits.

constraint_lines holds one line per joint; its constraint_name picks the joint's settings
(a Box3D Constraint Properties node per name writes them onto its lines) and its orient sets the joint's axes (a hinge
turns about z, a slider moves along x, a wheel's suspension runs along x).

Try: delete no_collide's lines (the overlap shoves the car's tail up and it barely moves);
in front_wheels_properties set Target Steering Angle to 10; drop Max Spring Force in
drone_follow_properties below the drone's weight (about 80 N); turn Enable Spring off in
chains_properties (rigid rods); make Spin Speed more negative in rear_wheels_properties to
drive faster."""
    return finish_scene(sop, 360, note, note_size=(11, 9))


SCENES = {
    "shapes": scene_shapes,
    "many_bodies": scene_many_bodies,
    "building": scene_building,
    "bridge_chain": scene_bridge_chain,
    "wrecking_ball": scene_wrecking_ball,
    "paddle_mixer": scene_paddle_mixer,
    "forces": scene_forces,
    "terrain": scene_terrain,
    "car_park": scene_car_park,
}


def check(dop, frames):
    """Simulates the scene and reports timing and solver messages. dop: the DOP network, or a solver SOP."""
    if isinstance(dop, hou.SopNode):
        def advance():
            dop.geometry()
        nodes = [dop]
    else:
        def advance():
            dop.simulation().objects()
        nodes = dop.children()
    start = time.time()
    hou.setFrame(1)
    advance()
    first = time.time() - start
    start = time.time()
    for f in range(2, frames + 1):
        hou.setFrame(f)
        advance()
    per = (time.time() - start) / max(frames - 1, 1)
    msgs = []
    for node in nodes:
        for get in ("errors", "warnings"):
            try:
                msgs += getattr(node, get)()
            except hou.Error:
                pass
    hou.setFrame(1)
    return f"first frame {first:.2f} s, then {per * 1000:.1f} ms per frame" + (
        "; messages: " + " | ".join(msgs) if msgs else "")


def jobs(args, ap):
    """(label, output path, build) for each scene to make: the scenes, then the Box3D samples, cut to what the names
    pick. A name matches a scene, a sample category or a "category/sample" key, and may use wildcards (* ? [...])."""
    found = []
    if not args.samples:
        found += [(name, os.path.join(OUT_DIR, f"{number:02d}_{name}.hip"), build)
                  for number, (name, build) in enumerate(SCENES.items(), 1)]
    if not args.no_samples:
        import box3d_samples  # the Box3D sample ports; imported here, as it needs hou and the plugin's nodes

        def runner(s):
            return lambda: (box3d_samples.start_scene(), s.build(s))[1]

        found += [(s.key, os.path.join(OUT_DIR, *s.key.split("/")) + ".hip", runner(s))
                  for s in box3d_samples.SAMPLES.values()]
    if not args.names:
        return found

    def picks(name, label):
        return fnmatch.fnmatchcase(label, name) or fnmatch.fnmatchcase(label.split("/")[0], name)

    unknown = [n for n in args.names if not any(picks(n, label) for label, _, _ in found)]
    if unknown:
        ap.error(f"no example matches {unknown} (--list shows the names)")
    return [job for job in found if any(picks(n, job[0]) for n in args.names)]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("names", nargs="*", help="what to build (default: everything): scene names, sample categories "
                                             "or category/sample names, wildcards allowed")
    only = ap.add_mutually_exclusive_group()
    only.add_argument("--samples", action="store_true", help="only the Box3D sample ports")
    only.add_argument("--no-samples", action="store_true", help="only the scenes, not the Box3D sample ports")
    ap.add_argument("--list", action="store_true", help="list what the other arguments pick, and exit")
    ap.add_argument("--check", action="store_true", help="simulate each scene and print timings")
    args = ap.parse_args()
    if args.list:
        for name, path, _build in jobs(args, ap):
            print(f"  {name:40s} {os.path.relpath(path)}")
        return 0
    failed = False
    for name, path, build in jobs(args, ap):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        hou.hipFile.clear(suppress_save_prompt=True)
        hou.hipFile.setName(path.replace("\\", "/"))  # $HIP is the scene's folder while it is built ($HIP-relative files)
        try:
            dop, frames = build()
        except SetupError as e:
            # Saved anyway, so the broken node can be opened and looked at.
            bad = path.replace(".hip", "_FAILED.hip")
            hou.hipFile.save(bad.replace("\\", "/"))
            print(f"  FAILED {name} (saved as {os.path.relpath(bad)}): {e}")
            failed = True
            continue
        layout_scene()  # whatever the builder made after finish_scene()
        hou.hipFile.save(path.replace("\\", "/"))
        line = f"  saved  {os.path.relpath(path)}"
        if args.check:
            line += "  (" + check(dop, frames) + ")"
        print(line)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
