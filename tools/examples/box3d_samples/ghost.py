"""Box3D's Ghost samples (samples/sample_ghost.cpp): the probe samples (Crest Ladder, Hub Peak, Saddle Vertex,
Diagonal Roll) and Conveyor Circuit."""

import math

import hou

from .common import Bodies, cache_geometry, contact_points, finish, num, sample

SOURCE = "sample_ghost.cpp"
B3_PI = 3.14159265359

# --- GhostSample's probes and ground meshes ---------------------------------------------------------------------------

# The Probe combo (s_probeShapeNames): box and cylinder slide without friction, sphere and capsule roll.
PROBES = [("box", "Box"), ("cylinder", "Cylinder"), ("sphere", "Sphere"), ("capsule", "Capsule")]
PROBE_COLOURS = {"box": (0.9, 0.6, 0.2), "cylinder": (0.5, 0.75, 0.45), "sphere": (0.85, 0.45, 0.3),
                 "capsule": (0.4, 0.65, 0.9)}

PROBE_VEX = """\
// GhostSample::CreateProbe( shape, p, d, yaw_degrees, speed ): a body moving at speed along the horizontal direction
// d, turned about y to face it (b3MakeQuatFromAxisAngle); a box or cylinder also turned by the yaw, a sphere or capsule
// given the spin that rolls it at that speed.
vector4 heading = axis_angle({0, 1, 0}, atan2(-d.z, d.x));
vector4 q = ROLLER ? heading : qmultiply(heading, axis_angle({0, 1, 0}, yaw_degrees * PI / 180.0));
int pt = body(p, q);
setpointattrib(0, "v", pt, speed * d);
if (ROLLER) setpointattrib(0, "w", pt, speed / RADIUS * cross({0, 1, 0}, d));
"""


def probe(b, place, default="box", after=""):
    """The sample's probe, its shape the Probe menu on the bodies object (a stream per shape, Bodies.choice). place:
    VEX setting `p`, `d`, `yaw_degrees` and `speed` for CreateProbe (RADIUS is the shape's GetProbeRadius); after: VEX
    run once the probe's point `pt` (turned by `q`) is made. Contact recycling and sleeping off, as CreateProbe makes
    it."""
    shapes = {
        "box": (b.box("box", 0.4, 0.2, 0.4), "b3MakeBoxHull( 0.4, 0.2, 0.4 )"),
        "cylinder": (b.cylinder("cylinder", 0.4, 0.4, -0.2, 16),
                     "b3CreateCylinder( 0.4, 0.4, -0.2, 16 ): centred on the body's origin"),
        "sphere": (b.sphere("sphere", 0.25), "radius 0.25"),
        # Turned +90 degrees about x: the capsule's first end (its -y) goes to -z, as Box3D's (0, 0, -0.4).
        "capsule": (b.shifted(b.capsule("capsule", 0.4, 0.2), (0.0, 0.0, 0.0), rotate=(90.0, 0.0, 0.0)),
                    "b3Capsule { (0, 0, -0.4), (0, 0, 0.4), 0.2 }: across the way it rolls"),
    }
    streams = []
    for token, label in PROBES:
        roller = token in ("sphere", "capsule")
        radius = 0.25 if token == "sphere" else 0.2
        shape, note = shapes[token]
        vex = (f"#define ROLLER {int(roller)}\n#define RADIUS {num(radius)}\n" + place.strip() + "\n" + PROBE_VEX
               + after)
        streams.append((token, label, b.stream(token, shape, vex, cd=PROBE_COLOURS[token], note=note, merged=False,
                                               friction=0.6 if roller else 0.0, contactrecycling=0, enablesleep=0)))
    b.choice("probe", "Probe", streams, default=[t for t, _ in PROBES].index(default))


def probe_bodies(s):
    """The bodies object of a probe sample: the attributes CreateProbe sets, with Box3D's defaults for the mesh."""
    return Bodies(s.tag, {"contactrecycling": 1, "enablesleep": 1})


# AddGrid's triangles over the vertices `q` (points(p)) of an xs by zs grid, vertex (i, j) at q[i * len(zs) + j], rows
# along x: a cell's diagonal from (i, j) to (i + 1, j + 1) (Along +x+z), from (i, j + 1) to (i + 1, j) (Along +x-z) or
# the two in turn (Alternate), by `mode` (the Diagonals combo).
GRID_TRIANGLES = """\
int stride = len(zs);
for (int i = 0; i < len(xs) - 1; ++i) for (int j = 0; j < stride - 1; ++j) {
    int a = q[i * stride + j], b = q[i * stride + j + 1], c = q[(i + 1) * stride + j + 1], d = q[(i + 1) * stride + j];
    if (mode == 0 || (mode == 2 && ((i + j) & 1) == 0)) { tri("ground", a, b, c); tri("ground", c, d, a); }
    else { tri("ground", a, b, d); tri("ground", b, c, d); }
}
"""

# AddUpTriangle over a list of corner triples `corners` of the vertices `p` (points `q`): each wound to face up.
UP_TRIANGLES = """\
for (int t = 0; t < len(corners); t += 3) {
    int a = corners[t], b = corners[t + 1], c = corners[t + 2];
    if (cross(p[b] - p[a], p[c] - p[a]).y < 0.0) tri("ground", q[a], q[c], q[b]);
    else tri("ground", q[a], q[b], q[c]);
}
"""

DIAGONALS = [("forward", "Along +x+z"), ("backward", "Along +x-z"), ("alternate", "Alternate")]


def next_units(count, state=12345):
    """NextUnit( state ) `count` times from the samples' fixed seed: the jitter of a fan's angles (Hub Peak, Saddle
    Vertex). Exact: a 24-bit integer over 2^24."""
    units = []
    for _ in range(count):
        state = (1664525 * state + 1013904223) & 0xFFFFFFFF
        units.append((state >> 8) / 16777216.0)
    return units


GHOST_PORTED = ("the ghost-manifold counts, energy loss and vertical-velocity plot the sample draws are not "
                "reproduced; the contacts object draws every contact point and its normal (the solver's Export "
                "Contact Points), so a ghost shows as a line leaning off the face under the probe")
PROBE_TRY = "Probe on the bodies object's Sample tab picks a box, cylinder, sphere or capsule; restart the simulation."


@sample("Ghost", "Crest Ladder", SOURCE, frames=870)
def crest_ladder(s):
    b = probe_bodies(s)
    cell = b.slider("cell_size", "Cell Size", 0.25, 0.1, 1.0, "The mesh's cell size along x and z (m).")
    mode = b.menu("diagonals", "Diagonals", DIAGONALS, default=2, help_text="Which way each grid cell is split.")
    b.mesh("ground", f"""\
// CrestLadder::BuildGround: roof ridges of crest angles 1 to 20 degrees, each 1.5 up and 1.5 down, 2.5 of flat between,
// 5 of flat before and after, 4 wide: a grid of AddGrid's whose rows meet every corner.
float cell = {cell};
int mode = {mode};
float angles[] = array(1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 8.0, 12.0, 20.0);
float cx[] = array(0.0), cy[] = array(0.0);
float x = 5.0;
foreach (float angle; angles) {{
    float rise = 1.5 * tan(0.5 * angle * PI / 180.0);
    push(cx, x); push(cy, 0.0);
    push(cx, x + 1.5); push(cy, rise);
    push(cx, x + 3.0); push(cy, 0.0);
    x += 3.0 + 2.5;
}}
push(cx, x + 5.0); push(cy, 0.0);
float xs[], ys[];
for (int k = 0; k + 1 < len(cx); ++k) {{
    int count = max(1, int(ceil((cx[k + 1] - cx[k]) / cell - 0.001)));
    for (int n = 0; n < count; ++n) {{
        float t = float(n) / float(count);
        push(xs, cx[k] + t * (cx[k + 1] - cx[k]));
        push(ys, cy[k] + t * (cy[k + 1] - cy[k]));
    }}
}}
push(xs, cx[-1]); push(ys, cy[-1]);
int zcount = max(1, int(ceil(4.0 / cell - 0.001)));
float zs[];
for (int n = 0; n <= zcount; ++n) push(zs, -2.0 + 4.0 * float(n) / float(zcount));
vector p[];
for (int n = 0; n < len(xs); ++n) foreach (float z; zs) push(p, set(xs[n], ys[n], z));
int q[] = points(p);
""" + GRID_TRIANGLES)
    speed = b.slider("speed", "Speed", 4.0, 0.5, 15.0, "The probe's starting speed (m/s).")
    yaw = b.slider("yaw", "Yaw", 0.0, 0.0, 45.0, "A box or cylinder's turn about y from the way it moves (degrees).")
    probe(b, f"""\
// Launch: at x = 2, just above the flat lead-in, moving along +x.
vector p = set(2.0, RADIUS + 0.01, 0.0), d = {{1, 0, 0}};
float yaw_degrees = {yaw}, speed = {speed};
""")
    dop, frames = finish(s, b, about="""\
A probe slid along a triangle mesh over nine roof ridges whose crest angles run 1, 2, 3, 4, 5, 6, 8, 12
and 20 degrees, with flat runs between. The angles straddle the cutoffs where engines that keep one convex
flag per edge stop smoothing the crest (about 5 degrees in Jolt and PhysX); Box3D stores each edge's
angle. The default box slides without friction at 4 m/s, so any energy lost or any hop at a crest is the
collision with the ridge, not friction.""",
                         ported=f"""\
the box follows Box3D's (the sample stepped by a program linked with Box3D) to 4 cm through frame
300 and 0.3 m by frame 600, ending at nearly the same speed (3.42 m/s against 3.38); past the 12 and 20
degree crests it starts turning about y in both, the other way here. The run ends at x = 56.5, where the
sample launches the probe again; {GHOST_PORTED}.""",
                         try_=PROBE_TRY + " Diagonals and Cell Size rebuild the mesh.")
    contact_points(s.tag, dop)
    return dop, frames


@sample("Ghost", "Hub Peak", SOURCE, frames=180)
def hub_peak(s):
    b = probe_bodies(s)
    hub = b.menu("hub", "Hub", [("peak", "Peak"), ("pit", "Pit"), ("saddle", "Saddle")],
                 help_text="A cone up, a cone down, or three ridges and three valleys.")
    fan = b.menu("fan", "Fan", [("6", "6"), ("12", "12"), ("24", "24"), ("48", "48")], default=1,
                 help_text="How many triangles share the apex.")
    slope = b.slider("slope", "Slope", 10.0, 1.0, 20.0, "The cone's slope (degrees).")
    jitter = b.slider("jitter", "Jitter", 0.3, 0.0, 0.45, "How unevenly the spokes are spaced.")
    units = ", ".join(num(u) for u in next_units(48))
    b.mesh("ground", f"""\
// HubPeak::BuildGround: a cone of radius 3 in a flat disc of radius 10, rings 1 apart, every ring the same `fan`
// spokes, their angles jittered by NextUnit from a fixed seed (so slivers meet at the apex); AddUpTriangle winds each
// triangle to face up.
int fans[] = array(6, 12, 24, 48);
int n = fans[{fan}], hub = {hub};
float slope = tan({slope} * PI / 180.0), jitter = {jitter};
float units[] = array({units});
float angles[];
for (int i = 0; i < n; ++i) push(angles, 2.0 * PI * (float(i) + jitter * (units[i] - 0.5)) / float(n));
vector p[];
for (int k = 0; k <= 10; ++k) for (int i = 0; i < (k ? n : 1); ++i) {{
    float r = k, angle = k ? angles[i] : 0.0, h = 0.0;
    if (r < 3.0) {{
        if (hub == 0) h = slope * (3.0 - r);
        else if (hub == 1) h = -slope * (3.0 - r);
        else h = slope * r * (1.0 - r / 3.0) * cos(3.0 * angle);
    }}
    push(p, set(r * cos(angle), h, r * sin(angle)));
}}
int q[] = points(p);
int corners[];
for (int i = 0; i < n; ++i) push(corners, array(0, 1 + i, 1 + (i + 1) % n));
for (int k = 1; k < 10; ++k) {{
    int inner = 1 + (k - 1) * n, outer = inner + n;
    for (int i = 0; i < n; ++i) {{
        int a = inner + i, b = inner + (i + 1) % n, c = outer + (i + 1) % n, d = outer + i;
        if ((i + k) & 1) push(corners, array(a, b, c, a, c, d));
        else push(corners, array(a, b, d, b, c, d));
    }}
}}
""" + UP_TRIANGLES)
    heading = b.menu("heading", "Heading", [(str(45 * i), f"{45 * i} deg") for i in range(8)],
                     help_text="Which way the probe crosses the apex: the sample tries the eight in turn.")
    speed = b.slider("speed", "Speed", 5.0, 0.5, 15.0, "The probe's starting speed (m/s).")
    yaw = b.slider("yaw", "Yaw", 0.0, 0.0, 45.0, "A box or cylinder's turn about y from the way it moves (degrees).")
    offset = b.slider("offset", "Offset", 0.0, 0.0, 0.5, "How far the probe's path passes beside the apex (m).")
    probe(b, f"""\
// Launch: 6.5 from the apex, heading through it (plus Offset to the side), just above the flat disc.
float angle = {heading} * 2.0 * PI / 8.0;
vector d = set(cos(angle), 0.0, sin(angle));
vector p = -6.5 * d + {offset} * set(-d.z, 0.0, d.x);
p.y = RADIUS + 0.01;
float yaw_degrees = {yaw}, speed = {speed};
""")
    dop, frames = finish(s, b, about="""\
A cone apex shared by 6 to 48 triangles at uneven angles, so some triangles near the apex are slivers.
Every spoke is a crest whose angle shrinks as the fan grows, and the apex is a vertex many triangles
claim: where engines differ most. The default box slides without friction at 5 m/s over a 10 degree peak
of 12 triangles, through the apex, and off the far side.""",
                         ported=f"""\
the box follows Box3D's (the sample stepped by a program linked with Box3D) to 5 cm through frame 120
and leaves the peak at the same speed (4.54 m/s), drifting 0.34 m to the side by frame 180 against
Box3D's 0.40. The sample crosses along eight headings in turn, relaunching after each; here Heading
picks one, and the run ends where the sample's does. {GHOST_PORTED}.""",
                         try_=PROBE_TRY + " Hub (Pit, Saddle), Fan, Slope and Jitter rebuild the mesh.")
    contact_points(s.tag, dop)
    return dop, frames


@sample("Ghost", "Saddle Vertex", SOURCE, frames=240)
def saddle_vertex(s):
    b = probe_bodies(s)
    spokes = b.menu("spokes", "Spokes", [("4", "4"), ("6", "6"), ("8", "8"), ("12", "12")], default=1,
                    help_text="How many spokes meet at the hub, ridges and gullies in turn.")
    slope = b.slider("slope", "Slope", 20.0, 5.0, 30.0, "How steeply the fan falls from the hub (degrees).")
    gully = b.slider("gully", "Gully", 12.0, 0.0, 40.0, "How much steeper the gullies are than the ridges (degrees).")
    jitter = b.slider("jitter", "Jitter", 0.0, 0.0, 0.45, "How unevenly the spokes are spaced.")
    units = ", ".join(num(u) for u in next_units(12))
    hub = f"1.5 * tan(({slope} + {gully}) * PI / 180.0)"
    b.mesh("ground", f"""\
// SaddleVertex::BuildGround: one fan of radius 1.5 about a hub, its spokes ridges (even) and gullies (odd); the lowest
// gully end at y = 0. AddUpTriangle winds each triangle to face up.
int counts[] = array(4, 6, 8, 12);
int n = counts[{spokes}];
float slope = {slope}, gully = {gully}, jitter = {jitter};
float units[] = array({units});
float hub = {hub};
vector p[] = array(set(0.0, hub, 0.0));
for (int i = 0; i < n; ++i) {{
    float angle = 2.0 * PI * (float(i) + jitter * (units[i] - 0.5)) / float(n);
    float elevation = (i & 1) ? -(slope + gully) : gully - slope;
    push(p, set(1.5 * cos(angle), hub + 1.5 * tan(elevation * PI / 180.0), 1.5 * sin(angle)));
}}
int q[] = points(p);
int corners[];
for (int i = 0; i < n; ++i) push(corners, array(0, 1 + i, 1 + (i + 1) % n));
""" + UP_TRIANGLES)
    upright = b.toggle("upright", "Upright", help_text="Stand a capsule on its end and a box or cylinder on its side.")
    drop = b.slider("drop_height", "Drop Height", 1.0, 0.0, 2.0, "How far above the hub the probe starts (m).")
    offset = b.slider("offset", "Offset", 0.0, 0.0, 0.5, "How far beside the hub the probe starts, along x (m).")
    yaw = b.slider("yaw", "Yaw", 0.0, 0.0, 45.0, "A box or cylinder's turn about y (degrees).")
    probe(b, f"""\
// Launch: dropped from rest over the hub.
vector p = set({offset}, {hub} + 0.5 + {drop}, 0.0), d = {{1, 0, 0}};
float yaw_degrees = {yaw}, speed = 0.0;
""", default="sphere", after=f"""\
// Upright: turned a quarter turn about x first (b3Body_SetTransform after the body is made).
if ({upright}) setpointattrib(0, "orient", pt, qmultiply(axis_angle({{1, 0, 0}}, 0.5 * PI), q));
""")
    dop, frames = finish(s, b, about="""\
A single fan whose spokes are ridges and gullies in turn, so the hub where they meet is a saddle-like
vertex: every triangle has a concave gully edge, yet every spoke runs downhill. A sphere dropped on the
hub should come to rest on it, held by the vertex: Box3D tests a normal there against the whole fan, not
only the edges of the triangle that reports it. Gullies much steeper than the slope lift the ridges above
the hub and leave no direction that holds it.""",
                         ported="""\
the sphere comes to rest on the hub at Box3D's height (1.1923, the sample stepped by a program linked
with Box3D). The sample drops the probe again every 240 steps and counts held, fell through or rolled
off; here it is dropped once. The cone of normals and the outcome counts it draws are not reproduced.""",
                         try_="Gully at 40 (restart the simulation): the ridges rise above the hub and the sphere "
                              "rolls off down a gully, as in Box3D. "
                              + PROBE_TRY)
    contact_points(s.tag, dop)
    return dop, frames


@sample("Ghost", "Diagonal Roll", SOURCE, frames=630)
def diagonal_roll(s):
    b = probe_bodies(s)
    wave = b.toggle("wave", "Wave", default=True, help_text="Raise the grid into crests along x + z.")
    amplitude = b.slider("amplitude", "Amplitude", 0.1, 0.0, 0.5, "The crests' height (m).")
    wavelength = b.slider("wavelength", "Wavelength", 6.0, 1.0, 10.0, "The distance between crests (m).")
    cell = b.slider("cell_size", "Cell Size", 0.25, 0.2, 1.0, "The mesh's cell size (m).")
    mode = b.menu("diagonals", "Diagonals", DIAGONALS, default=1, help_text="Which way each grid cell is split.")
    height = (f"({wave} ? {amplitude} * sin(2.0 * PI * (x + z) / (sqrt(2.0) * {wavelength})) : 0.0)")
    b.mesh("ground", f"""\
// DiagonalRoll::BuildGround: a 40 x 40 grid (AddGrid) with a vertex at the origin, raised into gentle crests along
// x + z = constant.
float cell = {cell};
int mode = {mode};
int half = max(1, int(20.0 / cell + 0.5));
float xs[];
for (int i = 0; i <= 2 * half; ++i) push(xs, -20.0 + 40.0 * float(i) / float(2 * half));
float zs[] = xs;
vector p[];
foreach (float x; xs) foreach (float z; zs) push(p, set(x, {height}, z));
int q[] = points(p);
""" + GRID_TRIANGLES)
    speed = b.slider("speed", "Speed", 5.0, 0.5, 15.0, "The probe's starting speed (m/s).")
    heading = b.slider("heading", "Heading", 45.0, 0.0, 45.0, "The probe's heading from +x towards +z (degrees).")
    offset = b.slider("offset", "Offset", 0.0, 0.0, 0.5, "How far beside the line through the origin it runs (m).")
    probe(b, f"""\
// Launch: 25 back from the origin along the heading (plus Offset to the side), just above the mesh.
float angle = {heading} * PI / 180.0;
vector d = set(cos(angle), 0.0, sin(angle));
vector p = -25.0 * d + {offset} * set(-d.z, 0.0, d.x);
float x = p.x, z = p.z;
p.y = {height} + RADIUS + 0.01;
float yaw_degrees = 0.0, speed = {speed};
""", default="sphere")
    dop, frames = finish(s, b, about="""\
A long run through grid vertices: at the default 45 degree heading the sphere's path crosses a vertex in
every cell and runs along the cells' diagonals, over gentle crests. It should roll straight along the
heading line at about 5 m/s; any sideways drift or hop is the collision with the triangles' edges and
vertices.""",
                         ported=f"""\
the sphere follows Box3D's (the sample stepped by a program linked with Box3D) to 6 cm over the first
47 m (frame 600), both within 3 cm of the heading line. The run ends after 50 m, where the sample
launches the probe again; {GHOST_PORTED}.""",
                         try_="Diagonals at Along +x+z, Wave off, or a probe of another shape (restart the "
                              "simulation). " + PROBE_TRY)
    contact_points(s.tag, dop)
    return dop, frames


@sample("Ghost", "Fine Mesh Load", SOURCE, frames=540)
def fine_mesh_load(s):
    b = Bodies(s.tag, {"contactrecycling": 1, "enablesleep": 1})
    load = b.menu("mode", "Mode", [("large", "Large Bodies"), ("pile", "Pile")],
                  help_text="Two large bodies sliding over a fine flat mesh, or a pile of small boxes on a wavy one.")
    cell = b.menu("cell_size", "Cell Size", [("0.1", "0.1 m"), ("0.25", "0.25 m"), ("0.5", "0.5 m")],
                  help_text="The flat mesh's cell size (Large Bodies).")
    speed = b.slider("speed", "Speed", 3.0, 0.0, 10.0, "The large bodies' starting speed along x (m/s).")
    b.mesh("ground", f"""\
// FineMeshLoad::Build: Large Bodies, a flat 32 x 20 grid of `cell` cells; Pile, a 20 x 20 grid of 80 cells a side
// raised by 0.3 sin(kx) sin(kz), k = 2 pi / 4. AddGrid with the diagonals alternating.
int load = {load};
float cells[] = array(0.1, 0.25, 0.5);
float cell = cells[{cell}];
int mode = 2;
float xs[], zs[];
vector p[];
if (load == 0) {{
    int xcount = int(32.0 / cell + 0.5), zcount = int(20.0 / cell + 0.5);
    for (int i = 0; i <= xcount; ++i) push(xs, -16.0 + 32.0 * float(i) / float(xcount));
    for (int j = 0; j <= zcount; ++j) push(zs, -10.0 + 20.0 * float(j) / float(zcount));
    foreach (float x; xs) foreach (float z; zs) push(p, set(x, 0.0, z));
}} else {{
    for (int i = 0; i <= 80; ++i) push(xs, -10.0 + 20.0 * float(i) / 80.0);
    zs = xs;
    float k = 2.0 * PI / 4.0;
    foreach (float x; xs) foreach (float z; zs) push(p, set(x, 0.3 * sin(k * x) * sin(k * z), z));
}}
int q[] = points(p);
""" + GRID_TRIANGLES)
    large = f"""\
// LaunchLarge: frictionless, sleep and contact recycling off, moving along x at Speed (Large Bodies only).
if ({load} == 0) {{
    int pt = body(POSITION, TURN);
    setpointattrib(0, "v", pt, set({speed}, 0.0, 0.0));
}}
"""
    b.stream("big_box", b.box("big_box", 2.0, 0.5, 2.0),
             large.replace("POSITION", "{-13, 0.5, -5}").replace("TURN", "identity"),
             cd=(0.9, 0.6, 0.2), note="b3MakeBoxHull( 2, 0.5, 2 ): a 4 m box over about 3200 triangles at 0.1 m",
             friction=0.0, enablesleep=0, contactrecycling=0)
    # Built along y and its body turned a quarter turn about x, which puts it along z: the capsule is symmetric, so
    # it moves as Box3D's capsule along z on an unturned body.
    b.stream("long_capsule", b.capsule("long_capsule", 2.5, 0.5),
             large.replace("POSITION", "{-13, 0.5, 5}").replace("TURN", "axis_angle({1, 0, 0}, 0.5 * PI)"),
             cd=(0.4, 0.65, 0.9), note="b3Capsule { (0, 0, -2.5), (0, 0, 2.5), 0.5 }: 6 m long, across the way it "
                                       "slides", friction=0.0, enablesleep=0, contactrecycling=0)
    walls = f"""\
// CreatePile's walls: one static body of four b3MakeOffsetBoxHull boxes round the wavy grid, a static body each here.
vector walls[] = array(AT);
if ({load} == 1) foreach (vector at; walls) static_body(at, identity);
"""
    b.stream("walls_x", b.box("walls_x", 10.5, 1.5, 0.5), walls.replace("AT", "{0, 1, -10.5}, {0, 1, 10.5}"),
             cd=(0.45, 0.5, 0.55), note="b3MakeOffsetBoxHull( 10.5, 1.5, 0.5, (0, 1, +-10.5) )")
    b.stream("walls_z", b.box("walls_z", 0.5, 1.5, 10.5), walls.replace("AT", "{-10.5, 1, 0}, {10.5, 1, 0}"),
             cd=(0.45, 0.5, 0.55), note="b3MakeOffsetBoxHull( 0.5, 1.5, 10.5, (+-10.5, 1, 0) )")
    b.stream("pile", b.box("pile", 0.1, 0.1, 0.1), f"""\
// CreatePile: 64 x 64 boxes 0.3 apart, 1.5 up, box `index` turned 0.37 index radians about (1, 2, 3).
if ({load} == 1) {{
    float spacing = 0.3, start = -0.5 * spacing * 63.0;
    vector axis = normalize({{1, 2, 3}});
    for (int i = 0; i < 64; ++i) for (int j = 0; j < 64; ++j) {{
        int index = 64 * i + j;
        body(set(start + spacing * i, 1.5, start + spacing * j), axis_angle(axis, 0.37 * float(index)));
    }}
}}
""", cd=(0.85, 0.45, 0.3), note="b3MakeBoxHull( 0.1, 0.1, 0.1 )")
    dop, frames = finish(s, b, about="""\
A load test for collision against fine meshes. Large Bodies: a 4 m box and a 6 m capsule slide without
friction over a flat mesh of 0.1 m cells, so each touches thousands of triangles at once; on a flat
mesh no contact should tip or lift them. Pile: 4096 small boxes dropped onto a wavy mesh inside four
walls. The sample times the step and the collision and counts manifolds, contact points and ghosts.""",
                         ported="""\
the contacts object draws the contact points (the solver's Export Contact Points), which is what the
sample's manifold and point counts count; the timings and ghost counts are not reproduced (the solver
node's Performance Monitor events time the step). The sample launches the large bodies again once both
pass x = 13; here they run once. Against the sample stepped by a program linked with Box3D: the box ends
within 2 cm of Box3D's after its 27 m slide and the capsule within 12 cm, both drifting the same way;
the pile settles at the same mean height (6.5 cm), the boxes landing within 4 cm of Box3D's.""",
                         try_="Mode at Pile, or Cell Size at 0.5 m (restart the simulation).", note_size=(10, 5))
    contact_points(s.tag, dop, radius=0.03, normal_length=0.3)
    return dop, frames


# --- Scenarios (shared/ghost_collisions.c) ----------------------------------------------------------------------------

SCENES = [("flat", "Flat"), ("concave", "Concave"), ("cliff", "Cliff"), ("crest", "Crest"), ("bumps", "Bumps"),
          ("internal", "Internal"), ("chamfer", "Chamfer"), ("rail", "Rail"), ("beams", "Beams")]
INTERNAL, RAIL = 5, 7
# The PEEL InternalEdges presets (s_peelPresets): column count, x scale, start.
PEEL_PRESETS = [("4.1:-55", (4, 0.1, -55.0)), ("4.1:-54", (4, 0.1, -54.0)), ("4.01:-55", (4, 0.01, -55.0)),
                ("16.01:-54", (16, 0.01, -54.0))]
GHOST_BODIES = [("box", "Box"), ("hcapsule", "H Capsule"), ("vcapsule", "V Capsule"), ("sphere", "Sphere"),
                ("cylinder", "Cylinder")]

# CreateGhostGround's profile: the ground's section in the xy-plane (in zy for Rail), as two arrays px, py; h the
# ground's half length along x, hw its half width. Reads `scene`.
GHOST_PROFILE = """\
float h = scene == 7 ? 10.0 : 20.0, hw = scene == 7 ? 6.0 : 3.0;
float px[], py[];
float chamfer = 0.05, drop = 0.05 / 1.5;  // GHOST_CHAMFER_WIDTH, GHOST_CHAMFER_DROP: a 34 degree chamfer
if (scene == 1) {  // Concave: an 8 degree slope down onto the flat
    push(px, -h); push(py, h * tan(8.0 * PI / 180.0));
    push(px, 0.0); push(py, 0.0);
    push(px, h); push(py, 0.0);
} else if (scene == 2) {  // Cliff: a 3 m vertical drop
    push(px, -h); push(py, 3.0);
    push(px, 0.0); push(py, 3.0);
    push(px, 0.0); push(py, 0.0);
    push(px, h); push(py, 0.0);
} else if (scene == 3) {  // Crest: 1 m up over 10 m and down again
    push(px, -h); push(py, 0.0);
    push(px, -10.0); push(py, 0.0);
    push(px, 0.0); push(py, 1.0);
    push(px, 10.0); push(py, 0.0);
    push(px, h); push(py, 0.0);
} else if (scene == 4) {  // Bumps: folds of a few degrees
    for (int i = 0; i <= 80; ++i) {
        float x = -h + 0.5 * i;
        push(px, x); push(py, x < -10.0 ? 0.0 : 0.05 * (1.0 - cos(PI * x)));
    }
} else if (scene == 5) {  // Internal: PEEL's curved mesh, 32 rows 4 m apart, each step up 1.25 times the last
    for (int i = 31; i >= 0; --i) { push(px, 62.0 - 4.0 * i); push(py, 1.0 + 0.1 * pow(1.25, float(i))); }
} else if (scene == 6) {  // Chamfer: flat tops at y = 0, a chamfered notch every metre
    push(px, -h); push(py, 0.0);
    for (int i = 0; i < 30; ++i) {
        float x = -8.0 + i;
        push(px, x); push(py, 0.0);
        push(px, x + chamfer); push(py, -drop);
        push(px, x + 2.0 * chamfer); push(py, -drop);
        push(px, x + 3.0 * chamfer); push(py, 0.0);
    }
    push(px, h); push(py, 0.0);
} else if (scene == 7) {  // Rail: the section in zy, floor, inner wall, top, outer skirt
    push(px, -hw); push(py, 0.0);
    push(px, 0.0); push(py, 0.0);
    push(px, 0.0); push(py, 0.35);
    push(px, 0.08); push(py, 0.35);
    push(px, 0.08); push(py, -0.4);
} else if (scene == 8) {  // Beams: 20 beams with chamfered tops over 0.8 m pits
    push(px, -h); push(py, 0.0);
    for (int i = 0; i + 1 < 20; ++i) {
        float left = -8.0 + 0.75 * i + 0.4, right = -8.0 + 0.75 * (i + 1);
        push(px, left - chamfer); push(py, 0.0);
        push(px, left); push(py, -drop);
        push(px, left); push(py, -0.8);
        push(px, right); push(py, -0.8);
        push(px, right); push(py, -drop);
        push(px, right + chamfer); push(py, 0.0);
    }
    push(px, h); push(py, 0.0);
} else {  // Flat
    push(px, -h); push(py, 0.0);
    push(px, h); push(py, 0.0);
}
"""

# AddStrip, AddRail and AddGrid: the profile cut into cells, extruded across (along x for Rail), each grid cell two
# triangles in Box3D's winding, the diagonals alternating (not for Internal). Mirror is left out: it builds the same
# world triangles.
GHOST_GROUND = """\
int segments(float dx; float dy; float cell) { return max(1, int(ceil(sqrt(dx * dx + dy * dy) / cell - 0.01))); }
if (GUARD) return;  // the other mesh's scenes
float cell = CELL;
int scene = SCENE;
""" + GHOST_PROFILE + """\
int count = len(px);
vector p[];
int rows, stride;
if (scene == 7) {  // AddRail: the section's rows, each a line of points along x
    int xcount = max(1, int(ceil(2.0 * h / cell - 0.01)));
    stride = xcount + 1;
    for (int k = 0; k < count; ++k) {
        int n = k + 1 < count ? segments(px[k + 1] - px[k], py[k + 1] - py[k], cell) : 1;
        for (int s = 0; s < n; ++s) {
            float t = k + 1 < count ? float(s) / float(n) : 0.0;
            float z = k + 1 < count ? px[k] + t * (px[k + 1] - px[k]) : px[k];
            float y = k + 1 < count ? py[k] + t * (py[k + 1] - py[k]) : py[k];
            for (int j = 0; j <= xcount; ++j) push(p, set(-h + 2.0 * h * float(j) / float(xcount), y, z));
        }
    }
} else {  // AddGrid of the profile (cut into cells by AddStrip, but for Internal): lines of points across z
    float sx[], sy[];
    float width = hw;
    int zcount;
    if (scene == 5) {
        int columns[] = array(4, 4, 4, 16);
        float scales[] = array(0.1, 0.1, 0.01, 0.01);
        zcount = columns[PRESET] - 1;
        width = 20.0 * scales[PRESET] * zcount;
        sx = px; sy = py;
    } else {
        push(sx, px[0]); push(sy, py[0]);
        for (int k = 0; k + 1 < count; ++k) {
            int n = segments(px[k + 1] - px[k], py[k + 1] - py[k], cell);
            for (int s = 1; s <= n; ++s) {
                float t = float(s) / float(n);
                push(sx, px[k] + t * (px[k + 1] - px[k])); push(sy, py[k] + t * (py[k + 1] - py[k]));
            }
        }
        zcount = max(1, int(ceil(2.0 * hw / cell - 0.01)));
    }
    stride = zcount + 1;
    for (int i = 0; i < len(sx); ++i)
        for (int j = 0; j <= zcount; ++j) push(p, set(sx[i], sy[i], -width + 2.0 * width * float(j) / float(zcount)));
}
rows = len(p) / stride;
int q[] = points(p);
for (int i = 0; i + 1 < rows; ++i) for (int j = 0; j + 1 < stride; ++j) {
    int a = q[i * stride + j], b = q[i * stride + j + 1], c = q[(i + 1) * stride + j + 1], d = q[(i + 1) * stride + j];
    int odd = (i + j) & 1;
    if (scene == 7) {
        if (odd) { tri("ground", a, d, b); tri("ground", d, c, b); }
        else { tri("ground", a, d, c); tri("ground", c, b, a); }
    } else if (odd && scene != 5) { tri("ground", a, b, d); tri("ground", b, c, d); }
    else { tri("ground", a, b, c); tri("ground", c, d, a); }
}
"""

# LaunchGhostBody: where the body starts, turned and moving. PEEL drops a larger body from rest (Internal); Rail drops
# it across the rail top pitched 60 degrees; the rest start at x = -16 on the profile, turned to its slope, sliding
# along it.
GHOST_LAUNCH = """\
int scene = SCENE;
""" + GHOST_PROFILE + """\
float yaw_degrees = YAW, speed = SPEED, friction = FRICTION;
vector4 yaw = axis_angle({0, 1, 0}, yaw_degrees * PI / 180.0);
vector p, v = 0;
vector4 q;
if (scene == 5) {
    float starts[] = array(-55.0, -54.0, -55.0, -54.0);
    p = set(starts[PRESET], 80.0, 0.0);
    q = yaw;
} else if (scene == 7) {
    p = {-5.3, 0.8, -0.15};
    q = qmultiply(axis_angle({0, 0, 1}, 60.0 * PI / 180.0), yaw);
    v = set(speed, 0.0, 0.0);
} else {
    int k = 0;
    for (int i = 0; i + 1 < len(px); ++i) if (px[i] <= -16.0 && -16.0 < px[i + 1]) { k = i; break; }
    vector2 a = set(px[k], py[k]), b = set(px[k + 1], py[k + 1]);
    vector2 d = (b - a) / length(b - a), n = set(-d.y, d.x);
    float y = a.y + (-16.0 - a.x) * d.y / d.x;
    float lift = LIFT + 0.01;
    p = set(-16.0 + lift * n.x, y + lift * n.y, 0.0);
    q = qmultiply(axis_angle({0, 0, 1}, atan2(d.y, d.x)), yaw);
    v = set(speed * d.x, speed * d.y, 0.0);
}
int pt = body(p, q);
setpointattrib(0, "v", pt, v);
setpointattrib(0, "friction", pt, friction);
setpointattrib(0, "fixedrotation", pt, FIXED);
"""


@sample("Ghost", "Scenarios", SOURCE, frames=600)
def scenarios(s):
    b = Bodies(s.tag, {"contactrecycling": 1, "enablesleep": 1, "fixedrotation": 0})
    scene = b.menu("scene", "Scene", SCENES, help_text="The ground the body slides over.")
    preset = b.menu("preset", "Preset", [(t, t) for t, _ in PEEL_PRESETS],
                    help_text="Internal only: PEEL's InternalEdges mesh, columns.scale:start.")
    cell = b.slider("cell_size", "Cell Size", 0.25, 0.1, 1.0, "The mesh's cell size (m).")
    speed = b.slider("speed", "Speed", 6.0, 0.0, 15.0, "The body's starting speed (m/s).")
    yaw = b.slider("yaw", "Yaw", 0.0, 0.0, 45.0, "The body's turn about y from the way it moves (degrees).")
    friction = b.slider("friction", "Friction", 0.0, 0.0, 1.0, "The body's friction.")
    fixed = b.toggle("fixed_rotation", "Fixed Rotation", help_text="Keep the body from turning (fixedrotation).")
    ground = GHOST_GROUND.replace("CELL", cell).replace("PRESET", preset).replace("SCENE", scene)
    b.mesh("ground", ground.replace("GUARD", f"{scene} == {INTERNAL}"),
           note="CreateGhostGround: the scene's profile as one mesh (b3MeshDef identifyEdges, welded at 1 mm)")
    b.mesh("peel_mesh", ground.replace("GUARD", f"{scene} != {INTERNAL}"),
           note="Internal: PEEL's mesh, frictionless", friction=0.0)
    b.stream("peel_floor", b.box("peel_floor", 140.0, 1.0, 30.0),
             f"if ({scene} == {INTERNAL}) static_body({{65, -1, 0}}, identity);", cd=(0.35, 0.36, 0.38),
             note="Internal: b3MakeOffsetBoxHull( 140, 1, 30, (65, -1, 0) ), the plane under PEEL's mesh")

    def shapes(peel):
        r, half, ball, box = (1.0, 2.0, 1.0, 1.0) if peel else (0.2, 0.4, 0.25, 0.2)
        tag = "peel_" if peel else ""
        return {
            "box": (b.box(f"{tag}box", box if peel else 0.4, box, box if peel else 0.4), box),
            "hcapsule": (b.shifted(b.capsule(f"{tag}hcapsule", half, r), (0.0, 0.0, 0.0), rotate=(90.0, 0.0, 0.0)),
                         box),
            "vcapsule": (b.capsule(f"{tag}vcapsule", half, r), half + r),
            "sphere": (b.sphere(f"{tag}sphere", ball), ball),
            "cylinder": (b.cylinder(f"{tag}cylinder", 2.0, 1.0, -1.0, 16) if peel
                         else b.cylinder("cylinder", 0.4, 0.4, -0.2, 16), box),
        }

    colours = {"box": (0.9, 0.6, 0.2), "hcapsule": (0.4, 0.65, 0.9), "vcapsule": (0.55, 0.5, 0.85),
               "sphere": (0.85, 0.45, 0.3), "cylinder": (0.5, 0.75, 0.45)}
    streams = {}
    for peel in (False, True):
        for token, (shape, lift) in shapes(peel).items():
            vex = (GHOST_LAUNCH.replace("SCENE", scene).replace("PRESET", preset).replace("YAW", yaw)
                   .replace("SPEED", speed).replace("FRICTION", friction).replace("FIXED", fixed)
                   .replace("LIFT", num(lift)))
            name = f"peel_{token}" if peel else f"slider_{token}"
            streams[(peel, token)] = b.stream(name, shape, vex, cd=colours[token], merged=False,
                                              note="LaunchGhostBody: sleep and contact recycling off",
                                              contactrecycling=0, enablesleep=0)
    switch = b.choice("body", "Body", [(t, label, streams[(False, t)]) for t, label in GHOST_BODIES])
    for i, (token, _) in enumerate(GHOST_BODIES):  # Internal's larger bodies: inputs 5 to 9
        switch.setInput(len(GHOST_BODIES) + i, streams[(True, token)])
    switch.parm("input").setExpression(f'ch("../body") + {len(GHOST_BODIES)} * (ch("../scene") == {INTERNAL})')
    dop, frames = finish(s, b, about="""\
Ghost collisions: a body sliding over a finely cut mesh is pushed by a triangle's inner edge or vertex
as if it were a wall. Each scene is a profile (flat, a concave kink, a cliff, a crest, gentle bumps, PEEL's
curved Internal Edges mesh, chamfered notches, a conveyor side rail, s&box beams over pits) extruded and
cut into small cells. The body slides along it without friction and should cross every inner edge
without a hop, a snag or a sideways kick. The sample marks each ghost manifold: a normal outside the
span of the face normals under the body.""",
                         ported="""\
the contacts object draws every contact point with its normal (the solver's Export Contact Points), so a
ghost shows as a line leaning off the face normals; the sample's own ghost test, its markers and counts
are not reproduced. The body is launched once (the sample relaunches it at the far end). Against the
sample's own scene code (ghost_collisions.c, stepped by a program linked with Box3D) the body follows
Box3D's to 1 mm on Flat, Rail and Beams (box), to 3 cm on Crest (sphere), and on Internal to 0.2 m after
it has slid 250 m at 38 m/s. Left out:
Mirror (the world triangles are the same), Height Field (the ground as height fields) and Speculative
(the shape's speculative contact switch, which the plugin does not have; it is on, the sample's
default).""",
                         try_="Scene and Body on the bodies object's Sample tab (restart the simulation). Beams: "
                              "Fixed Rotation on and Speed 8, as the sample sets them. Internal: a larger body "
                              "dropped from 80 m, its Preset the mesh.", note_size=(10, 6))
    contact_points(s.tag, dop, radius=0.04)
    return dop, frames


class ConveyorCircuitTrack:
    """ConveyorCircuit's track (CreateCircuit and the functions it calls), in Python: the stations along the loop, the
    cross section swept along them and each triangle's material. Its constants are the sample's."""

    SLIDE_MATERIAL = 1
    FIRST_BELT_MATERIAL = 2
    YAW_BINS = 128
    SLIDE_SEGMENT = 3
    PROFILE_SEGMENTS = 7
    FLOOR_SEGMENT = 3
    RADIUS = 4.5
    STRAIGHT = 16.0
    HALF_WIDTH = 1.0
    RAIL_HEIGHT = 0.35
    RAIL_THICKNESS = 0.08
    SKIRT_DEPTH = 0.4
    BASE_HEIGHT = 1.0
    LIFT_HEIGHT = 5.0
    BUMP_START, BUMP_END, BUMP_LENGTH, BUMP_HEIGHT = 5.0, 11.0, 1.0, 0.06
    ESCALATOR_RISE = 1.5
    STEP_LENGTH, STEP_HEIGHT = 1.5, 0.15
    DROP_LENGTH = 2.5
    TROUGH_BLEND = 2.0
    FLOOR_ARC = 55.0 * B3_PI / 180.0
    BANK = 20.0 * B3_PI / 180.0
    BANK_RAMP = 0.2
    CELL = 0.4
    BELT_SPEED = 5.0
    SLIDE_FRICTION = 0.01

    def __init__(self):
        self.segments = [(self.STRAIGHT, 0.0), (2.0 * B3_PI * self.RADIUS * 2.5, 1.0 / self.RADIUS),
                         (self.STRAIGHT, 0.0), (2.0 * B3_PI * self.RADIUS * 1.5, 1.0 / self.RADIUS)]
        self.start = []
        self.total = 0.0
        for length, _ in self.segments:
            self.start.append(self.total)
            self.total += length

    @staticmethod
    def smooth(x):
        x = min(max(x, 0.0), 1.0)
        return x * x * (3.0 - 2.0 * x)

    def height(self, s):
        lift0, lift1, slide0 = self.start[1], self.start[2], self.start[self.SLIDE_SEGMENT]
        if s < lift0:
            if self.BUMP_START <= s <= self.BUMP_END:
                return 0.5 * self.BUMP_HEIGHT * (1.0 - math.cos(2.0 * B3_PI * (s - self.BUMP_START) / self.BUMP_LENGTH))
            return 0.0
        if s < lift1:
            return self.LIFT_HEIGHT * self.smooth((s - lift0) / (lift1 - lift0))
        if s < slide0:
            t, length, blend = s - lift1, slide0 - lift1, self.TROUGH_BLEND
            grade = self.ESCALATOR_RISE / (length - blend)
            h = self.LIFT_HEIGHT
            if t < blend:
                h += 0.5 * grade * t * t / blend
            elif t < length - blend:
                h += grade * (t - 0.5 * blend)
            else:
                r = length - t
                h += self.ESCALATOR_RISE - 0.5 * grade * r * r / blend
            steps = int((length - 2.0 * blend) / self.STEP_LENGTH)
            step0 = 0.5 * (length - steps * self.STEP_LENGTH)
            if step0 <= t <= step0 + steps * self.STEP_LENGTH:
                h += 0.5 * self.STEP_HEIGHT * (1.0 - math.cos(2.0 * B3_PI * (t - step0) / self.STEP_LENGTH))
            return h
        u = (s - slide0) / self.segments[self.SLIDE_SEGMENT][0]
        h = self.LIFT_HEIGHT * (1.0 - 1.5 * u + 0.5 * u * u * u)
        x = (s - slide0) / self.DROP_LENGTH
        if x < 1.0:
            h += self.ESCALATOR_RISE * (1.0 - math.sin(0.5 * B3_PI * x))
        return h

    def trough(self, s):
        slide0 = self.start[self.SLIDE_SEGMENT]
        if s >= slide0:
            return 1.0
        entry = (s - (slide0 - self.TROUGH_BLEND)) / self.TROUGH_BLEND
        leave = 1.0 - s / self.TROUGH_BLEND
        return self.smooth(max(entry, leave))

    def bank(self, s):
        slide0 = self.start[self.SLIDE_SEGMENT]
        if s < slide0:
            return 0.0
        u = (s - slide0) / self.segments[self.SLIDE_SEGMENT][0]
        return self.BANK * self.smooth(min(u, 1.0 - u) / self.BANK_RAMP)

    def profile(self, segment, alpha, trough):
        inner, outer = self.HALF_WIDTH, self.HALF_WIDTH + self.RAIL_THICKNESS
        channel = [(-outer, -self.SKIRT_DEPTH), (-outer, self.RAIL_HEIGHT), (-inner, self.RAIL_HEIGHT), (-inner, 0.0),
                   (inner, 0.0), (inner, self.RAIL_HEIGHT), (outer, self.RAIL_HEIGHT), (outer, -self.SKIRT_DEPTH)]
        corners = [(-outer, -self.SKIRT_DEPTH), (-outer, inner), (-inner, inner), (0.0, 0.0), (0.0, 0.0),
                   (inner, inner), (outer, inner), (outer, -self.SKIRT_DEPTH)]
        a, b = channel[segment], channel[segment + 1]
        p = (a[0] + alpha * (b[0] - a[0]), a[1] + alpha * (b[1] - a[1]))
        if self.FLOOR_SEGMENT - 1 <= segment <= self.FLOOR_SEGMENT + 1:
            angles = [-0.5 * B3_PI, -self.FLOOR_ARC, self.FLOOR_ARC, 0.5 * B3_PI]
            i = segment - (self.FLOOR_SEGMENT - 1)
            angle = angles[i] + alpha * (angles[i + 1] - angles[i])
            q = (inner * math.sin(angle), inner * (1.0 - math.cos(angle)))
        else:
            ta, tb = corners[segment], corners[segment + 1]
            q = (ta[0] + alpha * (tb[0] - ta[0]), ta[1] + alpha * (tb[1] - ta[1]))
        return (p[0] + trough * (q[0] - p[0]), p[1] + trough * (q[1] - p[1]))

    def profile_length(self, segment, trough):
        length, a = 0.0, self.profile(segment, 0.0, trough)
        for i in range(1, 9):
            b = self.profile(segment, i / 8.0, trough)
            length += math.hypot(b[0] - a[0], b[1] - a[1])
            a = b
        return length

    def centre(self, s):
        x, z, yaw, remaining = -0.5 * self.STRAIGHT, -self.RADIUS, 0.0, s
        for length, k in self.segments:
            if remaining <= 0.0:
                break
            ds = min(remaining, length)
            if k == 0.0:
                x += ds * math.cos(yaw)
                z += ds * math.sin(yaw)
            else:
                yaw1 = yaw + k * ds
                x += (math.sin(yaw1) - math.sin(yaw)) / k
                z -= (math.cos(yaw1) - math.cos(yaw)) / k
                yaw = yaw1
            remaining -= ds
        return (x, self.BASE_HEIGHT + self.height(s), z)

    def material(self, index):
        """MakeMaterial: (friction, tangent velocity)."""
        if index == 0:
            return 0.2, (0.0, 0.0, 0.0)
        if index == self.SLIDE_MATERIAL:
            return self.SLIDE_FRICTION, (0.0, 0.0, 0.0)
        yaw = -B3_PI + 2.0 * B3_PI * (index - self.FIRST_BELT_MATERIAL) / self.YAW_BINS
        return 0.8, (self.BELT_SPEED * math.cos(yaw), 0.0, self.BELT_SPEED * math.sin(yaw))

    def build(self):
        """(vertices, triangles in Box3D's winding, each triangle's material index). The last row of CreateCircuit's
        repeats the first station and welds to it: here it is the first row."""
        count = max(32, int(math.ceil(self.total / self.CELL)))
        dist = [self.total * k / count for k in range(count)]
        stations = [self.centre(s) for s in dist]
        troughs = [self.trough(s) for s in dist]
        lat, ups, tans = [], [], []
        for k in range(count):
            nxt, prv = stations[(k + 1) % count], stations[(k + count - 1) % count]
            t = _normalize(_sub(nxt, prv))
            lateral = _normalize(_cross(t, (0.0, 1.0, 0.0)))
            up = _cross(lateral, t)
            bank = self.bank(dist[k])
            c, s = math.cos(bank), math.sin(bank)
            tans.append(t)
            lat.append(_add(_scale(lateral, c), _scale(up, -s)))
            ups.append(_add(_scale(up, c), _scale(lateral, s)))
        columns = []
        for j in range(self.PROFILE_SEGMENTS):
            length = max(self.profile_length(j, 0.0), self.profile_length(j, 1.0))
            columns.append(max(1, int(math.ceil(length / self.CELL - 0.01))))
        stride = sum(columns) + 1
        verts = []
        for k in range(count):
            c, l, u, tr = stations[k], lat[k], ups[k], troughs[k]
            p = self.profile(0, 0.0, tr)
            verts.append(_add(c, _add(_scale(l, p[0]), _scale(u, p[1]))))
            for j in range(self.PROFILE_SEGMENTS):
                for i in range(1, columns[j] + 1):
                    p = self.profile(j, i / columns[j], tr)
                    verts.append(_add(c, _add(_scale(l, p[0]), _scale(u, p[1]))))
        slide0 = self.start[self.SLIDE_SEGMENT]
        tris, mats = [], []
        for k in range(count):
            column = 0
            for j in range(self.PROFILE_SEGMENTS):
                material = 0
                if dist[k] >= slide0 and self.FLOOR_SEGMENT - 1 <= j <= self.FLOOR_SEGMENT + 1:
                    material = self.SLIDE_MATERIAL
                elif dist[k] < slide0 and j == self.FLOOR_SEGMENT:
                    d = _sub(stations[(k + 1) % count], stations[k])
                    yaw = math.atan2(d[2], d[0])
                    b = int(math.floor((yaw + B3_PI) / (2.0 * B3_PI) * self.YAW_BINS + 0.5))
                    material = self.FIRST_BELT_MATERIAL + b % self.YAW_BINS
                for i in range(columns[j]):
                    a = k * stride + column
                    b, cc, d = a + 1, a + stride + 1, a + stride
                    corners = [a, b, cc, cc, d, a] if not (k + column) & 1 else [a, b, d, b, cc, d]
                    # Row `count` is row 0 (the welded seam).
                    corners = [v % (count * stride) for v in corners]
                    expected = _cross(_sub(verts[b % (count * stride)], verts[a]), tans[k])
                    for n in (0, 3):
                        v1, v2, v3 = (verts[corners[n + m]] for m in range(3))
                        reversed_ = _dot(_cross(_sub(v2, v1), _sub(v3, v1)), expected) < 0.0
                        tri = (corners[n], corners[n + 2], corners[n + 1]) if reversed_ else tuple(corners[n:n + 3])
                        tris.append(tri)
                        mats.append(material)
                    column += 1
        return verts, tris, mats


def _add(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _sub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _scale(a, s):
    return (a[0] * s, a[1] * s, a[2] * s)


def _dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _normalize(a):
    n = math.sqrt(_dot(a, a))
    return _scale(a, 1.0 / n) if n > 0.0 else a


def conveyor_circuit_geometry(track):
    """The track as a hou.Geometry: one polygon per triangle in Houdini's winding (the solver turns a static mesh's
    polygons back to Box3D's), each named for its material (rails, slide, belt<bin>) with that material's friction and
    tangentvelocity, the pieces of one mesh."""
    verts, tris, mats = track.build()
    geo = hou.Geometry()
    geo.createPoints([hou.Vector3(v) for v in verts])
    geo.createPolygons([(a, c, b) for a, b, c in tris])
    geo.addAttrib(hou.attribType.Prim, "name", "")
    geo.addAttrib(hou.attribType.Prim, "friction", 0.0)
    geo.addAttrib(hou.attribType.Prim, "tangentvelocity", (0.0, 0.0, 0.0))
    names, friction, tangent = [], [], []
    for m in mats:
        f, t = track.material(m)
        names.append("rails" if m == 0 else ("slide" if m == track.SLIDE_MATERIAL else f"belt{m - 2}"))
        friction.append(f)
        tangent.extend(t)
    geo.setPrimStringAttribValues("name", names)
    geo.setPrimFloatAttribValues("friction", friction)
    geo.setPrimFloatAttribValues("tangentvelocity", tangent)
    return geo, len(tris), len(set(mats))


@sample("Ghost", "Conveyor Circuit", SOURCE, frames=2400)
def conveyor_circuit(s):
    track = ConveyorCircuitTrack()
    geo, tri_count, material_count = conveyor_circuit_geometry(track)
    path = cache_geometry("conveyor_circuit.bgeo.sc", geo)
    b = Bodies(s.tag, {"tangentvelocity": (0.0, 0.0, 0.0), "enablesleep": 1, "rbdbullet_emit": 0})
    b.ground(30.0)
    b.mesh_file("circuit", "", path=path, friction=0.2)
    spawn = track.centre(3.0)
    shapes = {"boxes": b.box("boxes", 0.4, 0.15, 0.25), "capsules": b.capsule("capsules", 0.3, 0.15),
              "spheres": b.sphere("spheres", 0.25), "cylinders": b.cylinder("cylinders", 0.4, 0.25, -0.2, 16)}
    colours = {"boxes": (0.9, 0.6, 0.2), "capsules": (0.3, 0.7, 0.9), "spheres": (0.8, 0.3, 0.4),
               "cylinders": (0.5, 0.8, 0.4)}
    for k, kind in enumerate(shapes):
        turn = "along_x(q)" if kind == "capsules" else "q"
        b.stream(kind, shapes[kind], f"""\
// SpawnBody every 15 steps up to 120 bodies: box, capsule, sphere, cylinder in turn (this stream: every fourth from
// body {k}), each at GetSpawnPosition (3 m along the loop, 1.2 above it, RandomFloatRange( -0.6, 0.6 ) to the side)
// turned by RandomQuat(), from the samples' generator. Body n appears on frame 15 (n + 1) + 1, where Emit RBDs makes
// it (rbdbullet_emit 1).
int frame = int(@Frame) - 1, n = frame / 15 - 1;
if (frame % 15 == 0 && n >= 0 && n < 120 && n % 4 == {k}) {{
    int seed = 12345;
    float lateral;
    vector4 q;
    for (int i = 0; i <= n; ++i) {{
        lateral = random_float_range(seed, -0.6, 0.6);
        q = random_quat(seed);
    }}
    body(set({spawn[0]!r}, {spawn[1]!r} + 1.2, {spawn[2]!r} + lateral), {turn});
}}
""", cd=colours[kind], friction=0.6, rollingresistance=0.3, enablesleep=0, rbdbullet_emit=1)
    return finish(s, b, about=f"""\
A closed conveyor loop as one static triangle mesh ({tri_count} triangles): a belt channel with rails that
climbs a spiral lift and a stepped escalator, then a banked slide trough back down. The belt floor's
triangles carry a moving surface along the track ({material_count} materials in Box3D, a belt direction per
128th of a turn): here each material is a piece of the mesh (belt0 ... belt127, slide, rails) with its own
friction and tangentvelocity, made back into one mesh with a material per triangle. A box, capsule, sphere
or cylinder is dropped on the belt every 15 steps, up to 120.""",
                  ported="""\
the track is Box3D's (13794 triangles, the same count) and the bodies spawn where Box3D's do: the
first ones follow Box3D's (the sample stepped by a program linked with Box3D) to 10 cm through frame
300, then part as the piles on the belt settle differently. Box3D drops a body that falls off the
track back in at the start; here it stays on the ground (one by frame 1200 in both). The
ghost-collision counts the sample draws are not reproduced.""",
                  try_="slow the belt: BELT_SPEED in ghost.py's ConveyorCircuitTrack.", emit=True)
