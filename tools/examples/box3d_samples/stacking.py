"""Box3D's Stacking samples (samples/sample_stacking.cpp). Each wrangle is the sample's C++ loop in VEX."""

from .common import Bodies, box_impulse, create, finish, motion_locks, num, sample, set_menu_token, set_parm, vec

SOURCE = "sample_stacking.cpp"


@sample("Stacking", "Card House", SOURCE, frames=300)
def card_house(s):
    b = Bodies(s.tag, {"friction": 0.6, "rollingresistance": 0.0})
    b.ground(10.0)
    # Five rows (From PEEL), the first 5 pairs of leaning cards wide and each next one pair fewer, a row a part of the
    # stream: each pair is a flat card across its top (but the last pair's), then its two leaning cards.
    rows = []
    for row in range(5):
        pairs = 5 - row
        rows.append((3 * pairs - 1, f"""\
// Row {row}: {pairs} pairs of leaning cards, a flat card across the top of each pair but the last.
int pairs = {pairs};
int pair = @ptnum / 3;
int slot = @ptnum % 3;
if (pair == pairs - 1) slot += 1;  // the last pair has no flat card
float z = {num(0.175 * row)} + pair * 0.35;
float y = {num(0.18 + row * 0.37)};
if (slot == 0) {{
    v@P = set(z + 0.25, y + 0.185, 0.0);
    p@orient = quaternion(0.5 * PI, {{0, 0, 1}});
}} else if (slot == 1) {{
    v@P = set(z, y, 0.0);
    p@orient = quaternion(radians(-25.0), {{0, 0, 1}});
}} else {{
    v@P = set(z + 0.175, y, 0.0);
    p@orient = quaternion(radians(25.0), {{0, 0, 1}});
}}
"""))
    b.stream("cards", b.box("cards", 0.001, 0.2, 0.1), rows, cd=(0.9, 0.88, 0.8),
             note="b3MakeBoxHull( 0.001, 0.2, 0.1 ) cards", friction=0.7, rollingresistance=0.05)
    return finish(s, b, about="""\
A card house built of thin cards leaning in pairs, with a flat card across the top of each pair. It stands on
friction and a little rolling resistance alone.""",
                  try_="lower the cards' friction in cards_points and watch the house come down.")


@sample("Stacking", "Sphere Stack", SOURCE, frames=300)
def sphere_stack(s):
    b = Bodies(s.tag)
    b.ground(15.0)
    b.stream("spheres", b.sphere("spheres", 0.5), """\
// 30 spheres one above the other, a radius apart: they fall into a column and topple.
float r = 0.5;
v@P = set(0.0, 1.5 * r + 3.0 * r * @ptnum, 0.0);
""", 30, cd=(0.85, 0.45, 0.3), rollingresistance=0.1)
    return finish(s, b, about="Spheres dropped one above the other in a column. Lined up exactly, they land on each "
                              "other and balance.",
                  try_="offset one sphere a little in x in spheres_points: the column no longer balances.")


@sample("Stacking", "Capsule Stack", SOURCE, frames=300)
def capsule_stack(s):
    b = Bodies(s.tag, {"fixedrotation": 0})
    b.ground(40.0)
    b.stream("capsules", b.capsule("capsules", 1.0, 0.5), """\
// 20 capsules lying along x, one above the other.
float r = 0.5;
v@P = set(0.0, 1.5 * r + 2.0 * r * @ptnum, 0.0);
p@orient = along_x(p@orient);
""", 20, cd=(0.4, 0.65, 0.9), note="b3Capsule { (-1, 0, 0), (1, 0, 0), 0.5 }: built along y, turned to x",
             fixedrotation=1)
    lines = motion_locks([(f"capsules{i}", (0.0, 0.75 + i, 0.0)) for i in range(20)])
    # Port notes: a Box3D Motion Lock to the world locks z, as the sample's joint does; e_fixedRotation is the
    # fixedrotation point attribute.
    return finish(s, b, about="""\
A stack of capsules, one above the other. A motion lock holds each in the xy plane and stops it turning, which
keeps the stack level.""",
                  try_="""\
set fixedrotation to 0 in capsules_points: the stack still stands, but the capsules settle a little off level.""",
                  joints=[("box3d_motionlockconrel", "lock_plane",
                           {"lock_x": 0, "lock_y": 0, "lock_z": 1, "lock_angular_xy": 0}, "motionlock")],
                  lines=lines)


@sample("Stacking", "Single Box", SOURCE, frames=120)
def single_box(s):
    b = Bodies(s.tag)
    b.ground(20.0)
    b.stream("cube", b.box("cube", 0.5, 0.5, 0.5), "v@P = {0, 2.5, 0};  // b3MakeCubeHull( 0.5 ), dropped 2 m (the sample starts it resting)",
             cd=(0.9, 0.6, 0.2))
    # Port notes: the sample prints the cube's position; select it in the viewport to read it.
    return finish(s, b, about="""\
A single cube dropped onto the ground. It should land and then stay exactly still: the simplest check that a
resting body does not jitter.""")


@sample("Stacking", "Cylinder", SOURCE, frames=300)
def cylinder(s):
    b = Bodies(s.tag)
    b.ground(10.0)
    b.stream("cylinder", b.cylinder("cylinder", 1.0, 0.25, 0.0, 12), "v@P = {0, 2, 0};",
             cd=(0.5, 0.75, 0.45), note="b3CreateCylinder( 1, 0.25, 0, 12 ): its base at the body's origin",
             rollingresistance=0.05)
    return finish(s, b, about="A cylinder with flat sides dropped on its end. It is a test of how a faceted hull rests "
                              "on its flat face.",
                  try_="""\
give it a spin: add v@w = {0, 5, 0}; in cylinder_points.""")


@sample("Stacking", "Cylinder Stack", SOURCE, frames=300)
def cylinder_stack(s):
    b = Bodies(s.tag)
    b.ground(10.0)
    b.stream("cylinders", b.cylinder("cylinders", 1.0, 0.5, 0.0, 15), """\
// Ten cylinders stacked on their ends, each scaled by one of four scales (b3CreateTransformedHullShape).
// Copy to Points scales each copy by the point's scale; the mirrors (negative scales) change nothing here.
vector scales[] = array({1, 1, 1}, {0.75, 1, 1}, {1.2, 1, 0.9}, {0.9, 0.9, 0.9});
v@P = set(0.0, 1.1 * @ptnum, 0.0);
v@scale = scales[@ptnum % 4];
""", 10, cd=(0.5, 0.75, 0.45), note="b3CreateCylinder( 1, 0.5, 0, 15 )")
    return finish(s, b, about="""\
Cylinders stacked on their ends, each copy at a different scale, so neighbouring contacts do not line up. Watch how
the stack settles.""")


@sample("Stacking", "Box Stack", SOURCE, frames=600)
def box_stack(s):
    b = Bodies(s.tag)
    b.ground(40.0)
    b.stream("cubes", b.box("cubes", 0.5, 0.5, 0.5), """\
// 40 cubes, a quarter of their size apart: they fall onto each other into one tall stack.
float a = 0.5;
v@P = set(0.0, 1.5 * a + 2.5 * a * @ptnum, 0.0);
""", 40, cd=(0.9, 0.6, 0.2), rollingresistance=0.1)
    return finish(s, b, about="A tall column of cubes dropped one onto another. It stays standing.",
                  try_="lower Constraint Iterations on the Box3D Solver to 1 and watch the stack sway.")


@sample("Stacking", "Jenga Stack", SOURCE, frames=600)
def jenga_stack(s):
    b = Bodies(s.tag)
    b.ground(20.0)
    b.stream("blocks", b.box("blocks", 1.0, 0.1, 0.1), """\
// 30 layers of two blocks, each layer turned 90 degrees from the one below.
float h = 1.0;
float r = 0.1;
int i = @ptnum / 2;
float sign = @ptnum % 2 == 0 ? 1.0 : -1.0;  // the two blocks of a layer sit on either side
float alpha = (i & 1) == 1 ? 0.0 : 0.5 * PI;
float x = (i & 1) == 0 ? h - 2.0 * r : 0.0;
float z = (i & 1) == 0 ? 0.0 : h - 2.0 * r;
v@P = set(sign * x, (2.1 * i + 0.5) * r, sign * z);
p@orient = quaternion(alpha, {0, 1, 0});
""", 60, cd=(0.85, 0.7, 0.45), rollingresistance=0.05)
    # Port notes: the sample's Capsule option (capsule blocks) is not built; this is its default, Hull.
    return finish(s, b, about="A Jenga tower: layers of two blocks, each layer crossing the one below.",
                  try_="swap a block out of a middle layer in blocks_points.")


@sample("Stacking", "Dominoes", SOURCE, frames=900)
def dominoes(s):
    half, density = (0.2, 0.8, 0.05), 1000.0
    v, w = box_impulse(half, density, (0.0, 0.0, 25.0), (0.0, 0.8, 0.0))
    b = Bodies(s.tag)
    b.ground(80.0)
    b.stream("dominoes", b.box("dominoes", *half), f"""\
// 30 rings of dominoes, one every 2 degrees, each ring spiralling in a little so its last domino
// stands inside its first. The first domino of each ring is pushed over.
int ring = @ptnum / 181;
float alpha = 2.0 * (@ptnum % 181);
float radius = 7.0 + 1.1 * ring;
float c = cos(radians(alpha));
float sn = sin(radians(alpha));
vector normal = set(c, 0.0, sn);
v@P = set(radius * c, 0.8, radius * sn) - alpha / 630.0 * normal;
p@orient = quaternion(-radians(alpha), {{0, 1, 0}});
v@Cd = hsvtorgb(set(ring / 30.0, 0.55, 0.95));
if (alpha == 0.0) {{
    // b3Body_ApplyLinearImpulse( (0, 0, 25) ) at its top, as the velocity it gives
    v@v = {vec(v)};
    v@w = {vec(w)};
}}
""", 30 * 181, note="b3MakeBoxHull( 0.2, 0.8, 0.05 ) dominoes")
    # Port notes: the sample's push is b3Body_ApplyLinearImpulse( (0, 0, 25) ) at the domino's top; here it is the
    # velocity that gives (v {num(v[2])} along z, w {num(w[0])} about x).
    return finish(s, b, about="""\
Rings of dominoes, each ring spiralling in so its last domino stands inside its first. The first domino of each ring
is pushed over and the fall runs round the ring.""",
                  try_="use fewer dominoes (lower the count in dominoes_generate) for a quicker scene.")


@sample("Stacking", "Wedge", SOURCE, frames=240)
def wedge(s):
    b = Bodies(s.tag)
    b.ground(20.0)
    b.polygons("wedge", """\
// b3CreateHull of six points, the body at (0, 1, 0): a flat top 2 x 0.2 and an edge 1 long below it.
vector o = {0, 1, 0};
vector v[] = array({-1.0, 1.0, -0.1}, {1.0, 1.0, -0.1}, {-1.0, 1.0, 0.1}, {1.0, 1.0, 0.1},
                   {-0.5, 0.5, 0.0}, {0.5, 0.5, 0.0});
foreach (int i; vector p; v) v[i] = p + o;
int q[] = points(v);
face("wedge", array(q[0], q[2], q[3], q[1]));
face("wedge", array(q[0], q[1], q[5], q[4]));
face("wedge", array(q[3], q[2], q[4], q[5]));
face("wedge", array(q[0], q[4], q[2]));
face("wedge", array(q[1], q[3], q[5]));
""", cd=(0.85, 0.55, 0.3))
    return finish(s, b, about="A wedge dropped with its lower edge on the ground. It tips over onto one of its "
                              "sloped faces.")


@sample("Stacking", "Arch", SOURCE, frames=600)
def arch(s):
    ps1 = [(16.0, 0.0), (14.93803712795643, 5.133601056842984), (13.79871746027416, 10.24928069555078),
           (12.56252963284711, 15.34107019122473), (11.20040987372525, 20.39856541571217),
           (9.66521217819836, 25.40369899225096), (7.87179930638133, 30.3179337000085),
           (5.635199558196225, 35.03820717801641), (2.405937953536585, 39.09554102558315)]
    ps2 = [(24.0, 0.0), (22.33619528222415, 6.02299846205841), (20.54936888969905, 12.00964361211476),
           (18.60854610798073, 17.9470321677465), (16.46769273811807, 23.81367936585418),
           (14.05325025774858, 29.57079353071012), (11.23551045834022, 35.13775818285372),
           (7.752568160730571, 40.30450679009583), (3.016931552701656, 44.28891593799322)]

    b = Bodies(s.tag)
    b.ground(40.0)
    # The arch's stones: the quads between an inner (ps1) and an outer (ps2) curve, each extruded 1 deep, the whole
    # scaled by 0.25. Each curve is an Add SOP polyline over both halves (the left half's mirrored points
    # from the bottom up, then the right half's from the top down, so the keystone is one more quad across the top),
    # Skin joins the two into 17 quads and PolyExtrude makes each its own stone (a hull, as b3CreateHull of its 8 corners).
    curves = []
    for tag, half in (("inner", ps1), ("outer", ps2)):
        corners = [(-x, y) for x, y in half] + [(x, y) for x, y in reversed(half)]
        curve = create(b.geo, "add", f"arch_{tag}")
        set_parm(curve, "points", len(corners))
        for k, (x, y) in enumerate(corners):
            for axis, value in zip("xyz", (x, y, 0.0)):
                set_parm(curve, f"pt{k}{axis}", float(value))
        set_parm(curve, "prim0", " ".join(str(k) for k in range(len(corners))))  # one open polyline
        set_parm(curve, "closed0", 0)
        curves.append(curve)
    profiles = create(b.geo, "merge", "arch_curves")
    for i, curve in enumerate(curves):
        profiles.setInput(i, curve)
    skin = create(b.geo, "skin", "arch_skin")
    skin.setInput(0, profiles)
    set_menu_token(skin, "surftype", "quads")
    scaled = create(b.geo, "xform", "arch_scaled")
    scaled.setInput(0, skin)
    set_parm(scaled, "scale", 0.25)
    named = create(b.geo, "attribwrangle", "arch_stone_names")
    named.setInput(0, scaled)
    set_parm(named, "class", 1)
    set_parm(named, "snippet", """// Left to right: the left side's stones from the bottom up (left0 ...), the keystone, then the right side's
// from the top down (right7 ... right0).
int n = nprimitives(0) / 2;
s@name = @primnum < n ? sprintf("left%d", @primnum) : @primnum == n ? "keystone" : sprintf("right%d", 2 * n - @primnum);
""")
    extrude = create(b.geo, "polyextrude", "arch_stones")
    extrude.setInput(0, named)
    set_menu_token(extrude, "splittype", "elements")  # each quad its own solid, along its normal (-z)
    set_parm(extrude, "dist", 1.0)
    for side in ("front", "back", "side"):
        set_parm(extrude, f"output{side}", 1)
    centred = create(b.geo, "xform", "arch_centred")  # the extrusion runs from z = 0 to -1 (the quads' normal): 0.5 deep each way
    centred.setInput(0, extrude)
    set_parm(centred, "t", (0.0, 0.0, 0.5))
    b.polygons("stones", "", source=centred, cd=(0.72, 0.66, 0.58), density=200.0)
    b.stream("blocks", b.box("blocks", 2.0, 0.5, 0.5), f"""\
// Four blocks stacked on the keystone.
float top = {num(ps2[8][1] * 0.25)};
v@P = set(0.0, 0.5 + top + 1.0 * @ptnum, 0.0);
""", 4, cd=(0.6, 0.55, 0.5), density=200.0)
    return finish(s, b, about="""\
A free-standing stone arch with blocks stacked on its keystone. Nothing holds the stones together but friction and
their own weight.""",
                  try_="lower friction in stones_attributes, or raise Substeps if the stones creep.")


@sample("Stacking", "Double Domino", SOURCE, frames=300)
def double_domino(s):
    half, density = (0.125, 0.5, 0.25), 4.0
    v, w = box_impulse(half, density, (0.2, 0.0, 0.0), (0.0, 0.5, 0.0))
    b = Bodies(s.tag)
    b.ground(20.0)
    b.stream("dominoes", b.box("dominoes", *half), f"""\
// 15 dominoes 1.01 apart, the first pushed over.
v@P = set(-0.5 * 15 + 1.01 * @ptnum, 0.5, 0.0);
if (@ptnum == 0) {{
    // b3Body_ApplyLinearImpulse( (0.2, 0, 0) ) at its top, as the velocity it gives
    v@v = {vec(v)};
    v@w = {vec(w)};
}}
""", 15, cd=(0.9, 0.85, 0.75), density=density, friction=0.6)
    # Port notes: the push is the velocity b3Body_ApplyLinearImpulse gives the first domino.
    return finish(s, b, about="A row of light dominoes, the first pushed over. A push at the top of one topples the "
                              "next.")


@sample("Stacking", "Pyramid2D", SOURCE, frames=600)
def pyramid_2d(s):
    a, size = 0.25, 12
    b = Bodies(s.tag)
    b.ground(1000.0)
    b.stream("boxes", b.box("boxes", a, a, a), f"""\
// A pyramid 12 boxes wide in the xy plane.
float a = {num(a)};
int size = {size};
// Row r has size - r boxes: take the rows off ptnum until it falls inside one.
int row = 0;
int column = @ptnum;
while (column >= size - row) {{
    column -= size - row;
    row++;
}}
v@P = set((-10.0 + 2.0 * column + row) * a, (1.5 + 2.5 * row) * a, 0.0);
""", size * (size + 1) // 2, cd=(0.9, 0.6, 0.2))
    centres = []
    for row in range(size):
        for column in range(size - row):
            centres.append((f"boxes{len(centres)}", ((-10.0 + 2.0 * column + row) * a, (1.5 + 2.5 * row) * a, 0.0)))
    # Port notes: the lock is a Box3D Motion Lock relationship (Lock Z and Lock Tilt) from each box to the world, one
    # network line per box.
    return finish(s, b, about="""\
A pyramid of boxes kept flat. Each box is held in one plane and can turn only about z, so the pile behaves like a
stack in two dimensions.""",
                  try_="turn Lock Tilt off on lock_plane and see the boxes topple out of the plane.",
                  joints=[("box3d_motionlockconrel", "lock_plane",
                           {"lock_x": 0, "lock_y": 0, "lock_z": 1, "lock_angular_xy": 1}, "motionlock")],
                  lines=motion_locks(centres))


@sample("Stacking", "Edge Crossing", SOURCE, frames=300)
def edge_crossing(s):
    b = Bodies(s.tag)
    b.ground(40.0)

    def row_of(row, flat, drop):
        """A part: one row (z -2, 0, 2) of a stick (`flat`, lying) with a stick dropped across it (`drop`) at 21
        angles about a tilted axis, the part's sticks of this shape in order."""
        per = int(flat) + int(drop)
        lines = [f"// Row {row}: " + " and ".join(name for name, on in (("the flat stick", flat), ("the dropped stick", drop))
                                                  if on) + " of each of 21 angles.",
                 f"int angle_number = @ptnum / {per};",
                 "float angle = -PI + angle_number * 0.1 * PI;",
                 "vector h = {0.2, 0.02, 0.04};",
                 "vector axis = normalize({0.1, 0.9, 0.0});",
                 f"float flatY = {'h.z' if row == 1 else 'h.y'};",
                 f"v@P = set(-10.0 + angle_number, flatY, {num(-2.0 + 2.0 * row)});"]
        if flat and drop:
            lines.append("if (@ptnum % 2 == 1) {")
        if drop:
            lines += ["    " * (flat and drop) + "v@P.y = 20.0 * flatY;",
                      "    " * (flat and drop) + "p@orient = quaternion(angle, axis);"]
        if flat and drop:
            lines.append("}")
        return 21 * per, "\n".join(lines)

    b.stream("box1", b.box("box1", 0.2, 0.02, 0.04), [row_of(0, True, True), row_of(2, True, False)],
             cd=(0.9, 0.6, 0.2), note="b3MakeBoxHull( 0.2, 0.02, 0.04 ) sticks")
    b.stream("box2", b.box("box2", 0.2, 0.04, 0.02), [row_of(1, True, True), row_of(2, False, True)],
             cd=(0.4, 0.65, 0.9), note="b3MakeBoxHull( 0.2, 0.04, 0.02 ) sticks")
    return finish(s, b, about="""\
Thin sticks dropped across other thin sticks at many angles, in rows: a test of edge-on-edge contact. Each pair
should settle crossed, without jitter.""")
