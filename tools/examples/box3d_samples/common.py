"""What the Box3D sample ports share: the registry, the solver set up as Box3D's sample app runs, and
Bodies, the geometry object holding a sample's bodies.

A sample builder is a function decorated with @sample(category, name, source, frames). It takes the
Sample record, builds the scene into an empty file and returns (dopnet, frames), as make_examples.py's
scenes do. The plan, and which samples are ported: docs/agents/sample-ports.md.
"""

import math
import os
import re
import random
import shutil

import hou

from scene_kit import (Expr, JointNetworks, SetupError, apply_joint_settings, configurable, configure,
                       cooked_geometry, create, display, fit_note, make_points, network_sop, num, place_above,
                       set_parm, sim_geo, terrain_geo, tidy, vec, SOLVER_INPUT_COLORS)
from b3dtest import set_menu_token  # on the path once scene_kit is imported

# ---------------------------------------------------------------------------
# Registry
# ---------------------------------------------------------------------------

SAMPLES = {}  # "category/sample" (snake case) -> Sample, in registration order


def snake(text):
    """'Card House' -> 'card_house', 'HighMassRatio1' -> 'high_mass_ratio_1', 's&box mover' -> 'sbox_mover'."""
    text = text.replace("&", "")
    text = re.sub(r"(?<=[a-z])(?=[A-Z0-9])|(?<=[0-9])(?=[A-Z][a-z])", " ", text)
    return re.sub(r"[^a-z0-9]+", "_", text.lower()).strip("_")


class Sample:
    def __init__(self, category, name, source, frames, build):
        self.category, self.name, self.source, self.frames, self.build = category, name, source, frames, build
        self.key = f"{snake(category)}/{snake(name)}"
        self.tag = snake(name)


def sample(category, name, source, frames=600):
    """Registers a builder for the Box3D sample `category` / `name` in samples/`source`. frames: how long the
    scene plays (at 60 fps, one frame per Box3D step)."""

    def register(build):
        s = Sample(category, name, source, frames, build)
        if s.key in SAMPLES:
            raise ValueError(f"two builders for {s.key}")
        SAMPLES[s.key] = s
        return build

    return register


# ---------------------------------------------------------------------------
# The world as Box3D's samples run it
# ---------------------------------------------------------------------------

FPS = 60  # Box3D's sample app steps at 60 Hz with 4 substeps (SampleContext in samples/sample.h)
GRAVITY = (0.0, -10.0, 0.0)  # b3DefaultWorldDef

# Solver parameters for Box3D's b3DefaultWorldDef and sample settings, where the solver's own defaults differ:
# contact hertz / damping ratio / push speed, friction mixing geometric mean (index 0) and restitution
# mixing maximum (index 2) as Box3D's default callbacks, and the true inertia of hulls (Bullet's bounding
# box inertia off).
BOX3D_SOLVER = {
    "substeps": 1,
    "solverpasses": 4,
    "contactstiffness": 30.0,
    "contactdamping": 10.0,
    "contactpushspeed": 3.0,
    "frictionmixing": 0,
    "restitutionmixing": 2,
    "boundsinertia": 0,
}

# Box3D's shape defaults (b3DefaultShapeDef / b3DefaultSurfaceMaterial), written on every body so the solver's
# own defaults never stand in for them.
BOX3D_MATERIAL = {"friction": 0.6, "bounce": 0.0, "rollingresistance": 0.0, "density": 1000.0}


def start_scene():
    """An empty scene at Box3D's step rate."""
    hou.setFps(FPS)


def box3d_world(solver, gravity=GRAVITY, **parms):
    """Sets the Box3D Solver as Box3D's sample app runs: one Box3D step of 4 substeps per frame at 60 fps,
    Box3D's gravity, contact tuning and mixing rules. parms: other solver parameters (a sample's own)."""
    for name, value in {**BOX3D_SOLVER, "gravity": tuple(gravity), **parms}.items():
        set_parm(solver, name, value)


# ---------------------------------------------------------------------------
# Bodies
# ---------------------------------------------------------------------------

# Every body's point carries these: Copy to Points moves them onto the packed copy. orient is not among them: the copy
# is already turned by it. The body's shape, type and material are not attributes of the point: a Box3D Configure after
# the copy writes them (scene_kit.configure).
BODY_ATTRIBUTES = ["name", "Cd"]
# The point groups a stream's bodies can be put in (`i@group_static = 1`), for the Configure entries that name them.
BODY_GROUPS = ("static", "kinematic")


def hscript(channel):
    """A Sample-tab parameter's VEX channel call (what slider(), toggle() and menu() return: `chi("../enable")`) as the
    HScript expression a Box3D Configure setting takes, so the parameter drives the setting."""
    return Expr(channel.replace("chi(", "ch("))


def point_numbers(numbers):
    """Point numbers as a point group pattern: runs as ranges ('0-4 7 9-10')."""
    runs, numbers = [], sorted(numbers)
    for n in numbers:
        if runs and n == runs[-1][1] + 1:
            runs[-1][1] = n
        else:
            runs.append([n, n])
    return " ".join(str(a) if a == b else f"{a}-{b}" for a, b in runs)


# What a Ground Box takes from a sample's attributes (the Solver SOP's Physical settings), and the filter attributes it
# does not take.
GROUND_MATERIAL = ("friction", "bounce", "rollingresistance", "tangentvelocity")
GROUND_FILTER_ATTRIBS = ("collision_categorybits", "collision_maskbits", "collision_groupindex")


class Every(int):
    """An int attribute that is 1 on frames 1, 1 + n, 1 + 2n, ... and 0 between: `rbdbullet_emit` for bodies a sample
    fires again every n steps (finish's Emit RBDs). Every(0) is never: a body made once."""

    def vex(self):
        return f"(int(@Frame) - 1) % {int(self)} == 0" if self else "0"


def vex_literal(value):
    """(VEX type prefix, literal) for an attribute default."""
    if isinstance(value, Every):
        return "i", value.vex()
    if isinstance(value, bool) or isinstance(value, int):
        return "i", str(int(value))
    if isinstance(value, float):
        return "f", num(value)
    if isinstance(value, (tuple, list)) and len(value) == 3:
        return "v", vec(value)
    raise SetupError(f"no VEX type for the attribute default {value!r}")


VEX_FUNCTIONS = """\
// Box3D capsules here run along the body's x; Houdini's run along y. This turns one built along y to x.
vector4 along_x(vector4 q) { return qmultiply(q, quaternion(radians(-90.0), {0, 0, 1})); }
"""


def vex_functions(*snippets):
    """VEX_FUNCTIONS when one of the snippets calls along_x: a wrangle never carries a function it does not use."""
    return VEX_FUNCTIONS if any("along_x(" in snippet for snippet in snippets) else ""


POLYGON_FUNCTIONS = """\
// points(positions): adds one point per position; their point numbers, in order, for face() and tri(). A body's faces
// are built on its points, so they share them as one connected piece (the Box3D Solver SOP re-assembles faces that
// do not into a body of many hulls), and a mesh's triangles share vertices and edges as Box3D's do.
function int[] points(vector p[]) {
    int ids[];
    foreach (vector q; p) push(ids, addpoint(0, q));
    return ids;
}
// face(name, pts): one polygon of the body `name` through the given point numbers.
void face(string nm; int pts[]) {
    int pr = addprim(0, "poly", pts);
    setprimattrib(0, "name", pr, nm);
}
// prism(name, positions): the hull of a ring of n points and the ring above it (points 0..n-1, then n..2n-1).
void prism(string nm; vector p[]) {
    int q[] = points(p);
    int n = len(p) / 2;
    int bottom[];
    int top[];
    for (int i = 0; i < n; i++) {
        push(bottom, q[n - 1 - i]);
        push(top, q[n + i]);
    }
    face(nm, bottom);
    face(nm, top);
    for (int i = 0; i < n; i++) {
        int j = (i + 1) % n;
        face(nm, array(q[i], q[j], q[n + j], q[n + i]));
    }
}
// capsule(name, a, c, r): b3Capsule { a, c, r } as polygons of the body `name`: at each end a ring on the cylinder and
// rings at 30 and 60 degrees on the cap, 16 around, and the pole. Every ring point is r from the axis and the poles r
// past the ends, so a piece fitted as a capsule (bullet_georep) is exactly this one.
void capsule(string nm; vector a; vector c; float r) {
    vector d = normalize(c - a);
    vector side = abs(d.x) < 0.9 ? set(1.0, 0.0, 0.0) : set(0.0, 1.0, 0.0);
    vector u = normalize(cross(d, side));
    vector w = cross(d, u);
    float lat[] = array(60.0, 30.0, 0.0, 0.0, 30.0, 60.0);
    vector p[];
    for (int k = 0; k < 6; ++k) {
        vector o = k < 3 ? a : c;
        float sgn = k < 3 ? -1.0 : 1.0;
        float la = radians(lat[k]);
        for (int j = 0; j < 16; ++j) {
            float t = 2.0 * PI * j / 16.0;
            push(p, o + sgn * r * sin(la) * d + r * cos(la) * (cos(t) * u + sin(t) * w));
        }
    }
    push(p, a - r * d);
    push(p, c + r * d);
    int q[] = points(p);
    for (int j = 0; j < 16; ++j) {
        int j2 = (j + 1) % 16;
        for (int k = 0; k < 5; ++k)
            face(nm, array(q[16 * k + j], q[16 * k + j2], q[16 * (k + 1) + j2], q[16 * (k + 1) + j]));
        face(nm, array(q[96], q[j2], q[j]));
        face(nm, array(q[97], q[80 + j], q[80 + j2]));
    }
}
addprimattrib(0, "name", "");
"""

# Static triangle meshes built in VEX (b3CreateMesh), for Bodies.mesh; src/mesh.c's shape builders are SOPs
# (Bodies.grid_mesh, ...). A triangle is given in Box3D's order: counter-clockwise seen from the side it collides on.
# Houdini's front faces are clockwise, and the solver flips Houdini's triangles back, so tri() adds (a, c, b).
MESH_FUNCTIONS = """\
// tri(name, a, b, c): one triangle of the mesh `name` through three point numbers, in Box3D's winding.
void tri(string nm; int a; int b; int c) { face(nm, array(a, c, b)); }
// welded(positions, tolerance): b3MeshDef's weldVertices for a triangle soup (three positions a triangle): one point
// per position, those within the tolerance of an earlier one sharing its point. The point number of each corner.
function int[] welded(vector p[]; float tol) {
    vector seen[];
    int ids[];
    int corner[];
    foreach (vector q; p) {
        int found = -1;
        for (int i = 0; i < len(seen) && found < 0; ++i)
            if (distance(seen[i], q) <= tol) found = ids[i];
        if (found < 0) {
            found = addpoint(0, q);
            push(seen, q);
            push(ids, found);
        }
        push(corner, found);
    }
    return corner;
}
// hull_points(name, positions): the convex hull of a point set (b3CreateHull), as triangles: every triple of points
// with all the others on one side. A face with more than three points (within 1e-5 of its plane) is a fan from its
// lowest point over its boundary edges. For small sets (tens of points). Only the points on the hull are added.
void hull_points(string nm; vector p[]) {
    int n = len(p);
    int v[];
    resize(v, n);
    foreach (int i; int x; v) v[i] = -1;
    for (int i = 0; i < n; ++i) {
        for (int j = i + 1; j < n; ++j) {
            for (int k = j + 1; k < n; ++k) {
                vector nrm = cross(p[j] - p[i], p[k] - p[i]);
                if (length(nrm) < 1e-12) continue;
                nrm = normalize(nrm);
                int above = 0;
                int below = 0;
                int keep = 1;
                // The side of the edge j-k that point i is on, within the face's plane: a boundary edge has every
                // point of the face on that side.
                float side_i = dot(cross(p[k] - p[j], p[i] - p[j]), nrm);
                for (int m = 0; m < n && keep; ++m) {
                    if (m == i || m == j || m == k) continue;
                    float d = dot(nrm, p[m] - p[i]);
                    if (d > 1e-5) above++;
                    else if (d < -1e-5) below++;
                    else if (m < i || dot(cross(p[k] - p[j], p[m] - p[j]), nrm) * side_i < 0.0) keep = 0;
                }
                if (!keep || (above && below)) continue;
                int corners[] = array(i, j, k);
                foreach (int c; corners) {
                    if (v[c] < 0) v[c] = addpoint(0, p[c]);
                }
                // Facing away from the others.
                if (above) tri(nm, v[i], v[k], v[j]);
                else tri(nm, v[i], v[j], v[k]);
            }
        }
    }
}
"""


EXPLODE_VEX = """\
// b3World_Explode before the first step: each dynamic body (active 1) of one box, sphere, capsule or hull shape
// (bullet_georep) gets the push Box3D's explosion gives it, added to its v and w. The shape is sized as the solver
// sizes it: with AutoFit the packed geometry's bounds (a box is the bounds, a sphere their half width, a capsule along
// y within them), without it bullet_primS / bullet_radius / bullet_length about bullet_primT. A hull (convexhull) is
// its polygons, read from the unpacked bodies (input 1, each polygon named for its body). Unscaled bodies.
// The Explosion controls are on the geometry object's Sample tab.

// The body's attributes, read with point(), not @ bindings: a binding would add the ones a body lacks (mass,
// computemass ...) to every body, at 0. point() reads 0 for a missing one; those whose default is not 0 are checked.
int active = 1;
int autofit = 1;
int computemass = 1;
float density = 1000.0;
if (haspointattrib(0, "active")) active = point(0, "active", @ptnum);
if (haspointattrib(0, "bullet_autofit")) autofit = point(0, "bullet_autofit", @ptnum);
if (haspointattrib(0, "computemass")) computemass = point(0, "computemass", @ptnum);
if (haspointattrib(0, "density")) density = point(0, "density", @ptnum);
float mass = point(0, "mass", @ptnum);
float prim_radius = point(0, "bullet_radius", @ptnum);
float prim_length = point(0, "bullet_length", @ptnum);
vector prim_s = point(0, "bullet_primS", @ptnum);
vector prim_t = point(0, "bullet_primT", @ptnum);
string rep = point(0, "bullet_georep", @ptnum);
if (!chi("../explode") || active == 0) return;
vector centre = chv("../explode_centre");
float radius = ch("../explode_radius");
float falloff = ch("../explode_falloff");
float per_area = ch("../explode_impulse") * ch("../explode_scale");

if (rep == "convexhull") {
    // The hull's polygons in world space, the same body as Box3D's frame: everything below is world space.
    string body = point(0, "name", @ptnum);
    int faces[] = findattribval(1, "prim", "name", body);
    if (len(faces) == 0) {
        warning("explode: %s has no polygons in the unpacked bodies: not pushed", body);
        return;
    }
    // b3ComputeHullMass: the volume, centroid and inertia of the fans from a point inside (o), per tetrahedron
    // (o, a, b, c) its volume det / 6, first moment det / 24 (a + b + c), second moment det / 120 (aa' + bb' + cc' +
    // ss'), s = a + b + c, relative to o.
    vector o = 0;
    int count = 0;
    foreach (int f; faces) {
        foreach (int pt; primpoints(1, f)) {
            o += point(1, "P", pt);
            count++;
        }
    }
    o /= count;
    float volume = 0.0;
    vector first = 0;
    matrix3 second = 0;
    foreach (int f; faces) {
        int pts[] = primpoints(1, f);
        vector a = point(1, "P", pts[0]) - o;
        for (int k = 1; k + 1 < len(pts); ++k) {
            vector b = point(1, "P", pts[k]) - o;
            vector c = point(1, "P", pts[k + 1]) - o;
            vector s = a + b + c;
            float det = dot(a, cross(b, c));
            volume += det / 6.0;
            first += det / 24.0 * s;
            second += det / 120.0 * (outerproduct(a, a) + outerproduct(b, b) + outerproduct(c, c) + outerproduct(s, s));
        }
    }
    if (volume < 0.0) {  // the faces wound the other way
        volume = -volume;
        first = -first;
        second = -second;
    }
    vector offset = first / volume;
    vector com = o + offset;
    float m = density * volume;
    matrix3 moment = density * second - m * outerproduct(offset, offset);  // about the centre of mass
    matrix3 unit = ident();
    float diagonal = getcomp(moment, 0, 0) + getcomp(moment, 1, 1) + getcomp(moment, 2, 2);
    matrix3 inertia = unit * diagonal - moment;
    if (computemass == 0) {  // a set mass: the inertia scaled with it
        inertia *= mass / m;
        m = mass;
    }

    // b3ShapeDistance from the explosion: 0 inside the hull (every face's plane has it on the centre's side), else
    // the nearest point of the nearest face (its plane's foot when that is inside the face, else the nearest edge).
    int inside = 1;
    float best = 1e30;
    vector closest = com;
    foreach (int f; faces) {
        int pts[] = primpoints(1, f);
        vector p[];
        foreach (int pt; pts) {
            vector q = point(1, "P", pt);
            push(p, q);
        }
        int n = len(p);
        vector nrm = normalize(cross(p[1] - p[0], p[2] - p[0]));
        if (dot(nrm, centre - p[0]) * dot(nrm, com - p[0]) < 0.0) inside = 0;
        vector foot = centre - dot(centre - p[0], nrm) * nrm;
        int within = 1;
        for (int k = 0; k < n; ++k)
            if (dot(cross(p[(k + 1) % n] - p[k], foot - p[k]), nrm) < 0.0) within = 0;
        if (within) {
            if (distance(centre, foot) < best) {
                best = distance(centre, foot);
                closest = foot;
            }
        } else {
            for (int k = 0; k < n; ++k) {
                vector e = p[(k + 1) % n] - p[k];
                vector q = p[k] + clamp(dot(centre - p[k], e) / dot(e, e), 0.0, 1.0) * e;
                if (distance(centre, q) < best) {
                    best = distance(centre, q);
                    closest = q;
                }
            }
        }
    }
    float gap = inside ? 0.0 : best;
    if (inside) closest = com;
    if (gap > radius + falloff) return;
    vector dir = closest - centre;
    dir = length2(dir) > 100.0 * 1.4210855e-14 ? normalize(dir) : {1, 0, 0};

    // b3ComputeHullProjectedArea: the area of the faces turned toward the push, along it (half of all faces' |n.d|
    // for a closed hull).
    float area = 0.0;
    foreach (int f; faces) {
        int pts[] = primpoints(1, f);
        vector a = point(1, "P", pts[0]);
        vector fan = 0;
        for (int k = 1; k + 1 < len(pts); ++k)
            fan += 0.5 * cross(point(1, "P", pts[k]) - a, point(1, "P", pts[k + 1]) - a);
        area += 0.5 * abs(dot(fan, dir));
    }
    float scale = (gap > radius && falloff > 0.0) ? clamp((radius + falloff - gap) / falloff, 0.0, 1.0) : 1.0;
    vector impulse = per_area * area * scale * dir;
    v@v += impulse / m;
    v@w += cross(closest - com, impulse) * invert(inertia);
    return;
}

int pr = pointprims(0, @ptnum)[0];
matrix xform = primintrinsic(0, "packedfulltransform", pr);
matrix3 rot = (matrix3)xform;  // the body's axes (rows)
vector c = (centre - @P) * transpose(rot);  // the explosion in the body's frame
float b[] = primintrinsic(0, "packedbounds", pr);
vector lo = set(b[0], b[2], b[4]);
vector hi = set(b[1], b[3], b[5]);
int fit = autofit != 0;

// The shape: its centre of mass, the point of its core nearest the explosion, its rounding radius (sphere, capsule).
vector com = fit ? 0.5 * (lo + hi) : prim_t;
vector half = 0.5 * (hi - lo);
vector near;
float rounding = 0.0;
float h = 0.0;
if (rep == "box") {
    if (!fit) half = prim_s;
    near = clamp(c, com - half, com + half);
} else if (rep == "sphere") {
    rounding = fit ? half.x : prim_radius;
    near = com;
} else if (rep == "capsule") {
    rounding = fit ? max(half.x, half.z) : prim_radius;
    h = fit ? half.y - rounding : 0.5 * prim_length;  // half the straight part, along y
    near = com + set(0.0, clamp(c.y - com.y, -h, h), 0.0);
} else {
    string body = point(0, "name", @ptnum);
    warning("explode: %s is %s, not box, sphere or capsule: not pushed", body, rep);
    return;
}

// b3ShapeDistance: the closest point of the shape (its centre when the explosion is inside it).
vector gap = c - near;
float distance = max(length(gap) - rounding, 0.0);
if (distance > radius + falloff) return;
vector closest = distance > 0.0 ? near + rounding * normalize(gap) : com;
vector dir = closest - c;
dir = length2(dir) > 100.0 * 1.4210855e-14 ? normalize(dir) : {1, 0, 0};

// b3GetShapeProjectedArea along the push, and the falloff past the radius.
float area;
if (rep == "box")
    area = 4.0 * (half.y * half.z * abs(dir.x) + half.x * half.z * abs(dir.y) + half.x * half.y * abs(dir.z));
else if (rep == "sphere")
    area = PI * rounding * rounding;
else
    area = PI * rounding * rounding + 2.0 * rounding * length(cross(set(0.0, 2.0 * h, 0.0), dir));
float scale = (distance > radius && falloff > 0.0) ? clamp((radius + falloff - distance) / falloff, 0.0, 1.0) : 1.0;
vector impulse = per_area * area * scale * dir;

// The body's mass and principal inertia as Box3D computes them (b3ComputeHullMass, ...SphereMass, ...CapsuleMass).
float m;
vector inertia;
if (rep == "box") {
    m = density * 8.0 * half.x * half.y * half.z;
    inertia = m / 3.0 * set(half.y * half.y + half.z * half.z, half.x * half.x + half.z * half.z,
                            half.x * half.x + half.y * half.y);
} else if (rep == "sphere") {
    m = density * 4.0 / 3.0 * PI * pow(rounding, 3);
    inertia = 0.4 * m * rounding * rounding * {1, 1, 1};
} else {
    float height = 2.0 * h;
    float r2 = rounding * rounding;
    float cylinder = density * PI * r2 * height;
    float ball = density * 4.0 / 3.0 * PI * r2 * rounding;
    float across = cylinder * (3.0 * r2 + height * height) / 12.0 + 0.4 * ball * r2
                   + 0.125 * ball * (3.0 * rounding + 2.0 * height) * height;
    m = cylinder + ball;
    inertia = set(across, 0.5 * cylinder * r2 + 0.4 * ball * r2, across);
}
if (computemass == 0) {  // a set mass: the inertia scaled with it
    inertia *= mass / m;
    m = mass;
}
v@v += impulse / m * rot;
v@w += cross(closest - com, impulse) / inertia * rot;
"""


class Bodies(JointNetworks):
    """A sample's rigid bodies, nodes of its geometry object (sim_geo). Each stream is one shape copied onto points made
    by nodes (Point Generate, or an Add SOP), a point wrangle setting each body's attributes from its @ptnum. Every
    point carries the same attributes (`attribs` with Box3D's material defaults), so the Merge never fills one in
    with 0."""

    def __init__(self, tag, attribs=None):
        self.tag = tag
        self.geo = sim_geo(tag)
        self.merge = create(self.geo, "merge", "all_bodies")
        self.attribs = {**BOX3D_MATERIAL, **(attribs or {})}
        self.streams = []  # (point wrangle or packed output, finish callback)
        self.stream_points = {}  # stream tag -> its points' node (before the copy), for joints placed from the bodies
        self.count = 0
        self.explosion = None  # explode()'s settings
        self.offset = None  # far()'s world offset
        self.ground_box = None  # ground()'s Ground Box: its size, the height of its top and its material

    # --- shapes (SOPs), in Box3D's terms -------------------------------------------------------

    def box(self, tag, hx, hy, hz):
        """b3MakeBoxHull( hx, hy, hz ): a box of half extents hx, hy, hz."""
        box = create(self.geo, "box", f"{tag}_shape")
        set_parm(box, "size", (2.0 * hx, 2.0 * hy, 2.0 * hz))
        return box, "box"

    def sphere(self, tag, radius):
        """A sphere of the radius about the body's origin: a Sphere primitive, which is a true sphere."""
        sph = create(self.geo, "sphere", f"{tag}_shape")
        set_parm(sph, "rad", (radius, radius, radius))
        return sph, "sphere"

    def capsule(self, tag, half_length, radius):
        """b3Capsule { (0, -h, 0), (0, h, 0), r }: along y, as the solver's capsules run (along_x turns it to x).
        Set by hand (bullet_autofit 0, bullet_radius, bullet_length, bullet_primT), not fitted: AutoFit can pick a
        frame a little off the axis and make it fatter. The geometry is the same capsule, for display."""
        # A polymesh with even rows has no ring on the equator: it is sized so the two rings nearest it are at the
        # radius (cols a multiple of 4 puts points on the axes), and its halves moved apart so the poles end at h + r
        # (a capsule too short for that has its poles pulled in instead).
        rows = 10
        rad = radius / math.cos(math.pi / (2 * (rows - 1)))
        shift = radius + half_length - rad
        sph = create(self.geo, "sphere", f"{tag}_ball")
        _set_type(sph, "polymesh")
        set_parm(sph, "rad", (rad, rad if shift > 0.0 else radius + half_length, rad))
        set_parm(sph, "rows", rows)
        set_parm(sph, "cols", 16)
        shape = sph
        if shift > 0.0:
            for half, group, dy in (("top", "@P.y>0", shift), ("shape", "@P.y<0", -shift)):
                move = create(self.geo, "xform", f"{tag}_{half}")
                move.setInput(0, shape)
                set_parm(move, "group", group)
                set_menu_token(move, "grouptype", "points")
                set_parm(move, "t", (0.0, dy, 0.0))
                shape = move
        return shape, "capsule", {"bullet_autofit": 0, "bullet_radius": float(radius),
                                    "bullet_length": 2.0 * half_length, "bullet_primT": (0.0, 0.0, 0.0)}

    def compound(self, tag, boxes):
        """Several box hulls on one body (b3CreateHullShape called more than once): boxes is
        [(part name, (hx, hy, hz), centre in the body's frame)]. Each part is a named piece inside the packed shape;
        bullet_georep "concave" gives a moving body one hull per named piece."""
        merge = create(self.geo, "merge", f"{tag}_shape")
        for i, (part, half, centre) in enumerate(boxes):
            box = create(self.geo, "box", f"{tag}_{part}")
            set_parm(box, "size", tuple(2.0 * h for h in half))
            set_parm(box, "t", tuple(centre))
            named = create(self.geo, "name", f"{tag}_{part}_named")
            named.setInput(0, box)
            set_parm(named, "name1", part)
            merge.setInput(i, named)
        return merge, "concave"

    def parts(self, tag, parts):
        """Several shapes on one body (b3Create*Shape called more than once): parts is [(part name, shape)] or
        [(part name, shape, density scale)], each shape from box(), capsule(), sphere(), cylinder(), hull() or
        shifted() of one of them. As compound(): named pieces of one packed shape, bullet_georep "concave". A capsule
        or sphere part is fitted as one (its pieces' bullet_georep), not hulled; a density scale (densityscale)
        makes that part's density the body's times it."""
        merge = create(self.geo, "merge", f"{tag}_shape")
        for i, (part, (sop, rep, *_), *scale) in enumerate(parts):
            if rep not in ("box", "convexhull", "capsule", "sphere"):
                raise SetupError(f"{tag}: part {part!r} is a {rep}, which cannot share a body")
            lines = [f's@name = "{part}";']
            if rep in ("capsule", "sphere"):
                lines.append(f's@bullet_georep = "{rep}";')
            lines.append(f"f@densityscale = {num(scale[0] if scale else 1.0)};")
            named = create(self.geo, "attribwrangle", f"{tag}_{part}_named")
            named.setInput(0, sop)
            set_parm(named, "class", 1)  # primitives
            set_parm(named, "snippet", "\n".join(lines))
            merge.setInput(i, named)
        return merge, "concave"

    def hull(self, tag, points, note=""):
        """b3CreateHull( points ): the hull of a point set in the body's frame (hull_points), collided as its convex
        hull. For a hull several bodies share; one body's own hull can be polygons() with hull_points()."""
        build = create(self.geo, "attribwrangle", f"{tag}_shape")
        set_parm(build, "class", 0)
        listed = ", ".join(vec(p) for p in points)
        set_parm(build, "snippet", (f"// {note}\n" if note else "") + POLYGON_FUNCTIONS
                 + MESH_FUNCTIONS + f"vector p[] = array({listed});\nhull_points(\"hull\", p);\n")
        return build, "convexhull"

    def cylinder(self, tag, height, radius, y_offset=0.0, sides=12):
        """b3CreateCylinder( height, radius, yOffset, sides ): a prism of `sides` sides along y, from y_offset
        to y_offset + height in the body's frame, collided as its convex hull."""
        # A capped Tube SOP: b3CreateCylinder's points, a ring from +x, at exact angles (Box3D's b3ComputeCosSin is
        # within 0.1 degrees of them).
        tube = create(self.geo, "tube", f"{tag}_shape")
        set_menu_token(tube, "type", "poly")
        set_parm(tube, "rad", (radius, radius))
        set_parm(tube, "height", float(height))
        set_parm(tube, "rows", 2)
        set_parm(tube, "cols", int(sides))
        set_parm(tube, "cap", 1)
        set_parm(tube, "t", (0.0, y_offset + 0.5 * height, 0.0))
        return tube, "convexhull"

    def cup(self, tag, radius1, height1, radius2, height2, sides):
        """CreateConvex( radius1, height1, radius2, height2 ): a ring of `sides` points of radius1 at height1 and one
        of radius2 at height2 in the body's frame, collided as their convex hull. A Tube SOP with a different radius
        at each end, its two caps triangle fans from their centres (PolyFill)."""
        tube = create(self.geo, "tube", f"{tag}_tube")
        set_menu_token(tube, "type", "poly")
        set_parm(tube, "rad", (radius2, radius1))  # (top, bottom)
        set_parm(tube, "height", float(height2 - height1))
        set_parm(tube, "rows", 2)
        set_parm(tube, "cols", int(sides))
        set_parm(tube, "t", (0.0, 0.5 * (height1 + height2), 0.0))
        caps = create(self.geo, "polyfill", f"{tag}_shape")
        caps.setInput(0, tube)
        set_menu_token(caps, "fillmode", "trifan")
        return caps, "convexhull"

    # --- static meshes: src/mesh.c's builders as SOPs, for mesh() -------------------------------

    def _mesh_piece(self, name, sop, scale=1.0, turn=None, offset=(0.0, 0.0, 0.0), inward=False):
        """A mesh builder's last nodes: scaled by `scale` (b3CreateMeshShape's scale), turned by `turn` (axis, radians:
        b3MakeQuatFromAxisAngle, its axis x, y or z) and moved by `offset` (the static body's rotation and position),
        reversed if `inward`, its primitives named `name` (one static body)."""
        last = sop
        if inward:
            last = create(self.geo, "reverse", f"{name}_inward")
            last.setInput(0, sop)
        if scale != 1.0 or turn or any(offset):
            place = create(self.geo, "xform", f"{name}_placed")
            place.setInput(0, last)
            set_parm(place, "scale", float(scale))
            if turn:
                axis, angle = turn
                if sorted(abs(a) for a in axis) != [0.0, 0.0, 1.0]:
                    raise SetupError(f"{name}: a mesh turns about x, y or z, not {axis}")
                set_parm(place, "r", tuple(a * math.degrees(angle) for a in axis))
            set_parm(place, "t", tuple(offset))
            last = place
        named = create(self.geo, "name", f"{name}_named")
        named.setInput(0, last)
        set_parm(named, "name1", name)
        return named

    def _grid(self, name, x_count, z_count, cell):
        grid = create(self.geo, "grid", f"{name}_grid")
        set_menu_token(grid, "orient", "zx")
        set_menu_token(grid, "surftype", "triangles")  # each cell split corner (0, 0) to (1, 1), as Box3D splits it
        set_parm(grid, "size", (cell * x_count, cell * z_count))
        set_parm(grid, "cols", int(x_count) + 1)
        set_parm(grid, "rows", int(z_count) + 1)
        return grid

    def grid_mesh(self, name, x_count, z_count, cell, **place):
        """b3CreateGridMesh( xCount, zCount, cellWidth ): a flat triangulated Grid SOP centred on the origin.
        place: _mesh_piece's scale, turn and offset."""
        return self._mesh_piece(name, self._grid(name, x_count, z_count, cell), **place)

    def wave_mesh(self, name, x_count, z_count, cell, amplitude, row_frequency, column_frequency, **place):
        """b3CreateWaveMesh( xCount, zCount, cellWidth, amplitude, rowFrequency, columnFrequency ): the grid with
        each point raised by Box3D's sines of its row and column."""
        grid = self._grid(name, x_count, z_count, cell)
        wave = create(self.geo, "attribwrangle", f"{name}_wave")
        wave.setInput(0, grid)
        set_parm(wave, "snippet", f"""\
// The heights of b3CreateWaveMesh( {x_count}, {z_count}, {num(cell)}, {num(amplitude)}, {num(row_frequency)}, \
{num(column_frequency)} ): the Grid's points run along x, then z.
int ix = @ptnum % {int(x_count) + 1};
int iz = @ptnum / {int(x_count) + 1};
float omega_x = 2.0 * PI * {num(column_frequency)} * {num(cell)};
float omega_z = 2.0 * PI * {num(row_frequency)} * {num(cell)};
@P.y = {num(amplitude)} * sin(omega_x * ix) * sin(omega_z * iz);
""")
        return self._mesh_piece(name, wave, **place)

    def surface_mesh(self, name, width, depth, x_count, z_count, diagonals=0, height="", **place):
        """A triangulated Grid SOP of width by depth about the origin, `x_count` by `z_count` cells, its points raised
        by the VEX `height` (a float expression of x and z), for a mesh whose size or shape a Sample-tab parameter
        sets. width, depth, x_count, z_count and diagonals take a number or an HScript expression (a slider's
        `ch("../cell_size")`); diagonals is how each cell is split: 0 from its corner (0, 0) to (1, 1), 1 the other
        way, 2 alternating (the Diagonals combo). place: _mesh_piece's scale, turn and offset."""
        grid = create(self.geo, "grid", f"{name}_grid")
        set_menu_token(grid, "orient", "zx")
        # A slider's or menu's channel as VEX reads it (`chi(`) is `ch(` in HScript.
        def hs(value):
            return str(value).replace("chi(", "ch(")

        # Grid's cols and rows count points, a cell more than the cells.
        for parm, value in (("sizex", width), ("sizey", depth), ("cols", f"({x_count}) + 1"),
                            ("rows", f"({z_count}) + 1")):
            grid.parm(parm).setExpression(hs(value), hou.exprLanguage.Hscript)
        # Grid's Triangles, Reverse Triangles and Alternating Triangles are the three splits.
        splits = ("triangles", "revtriangles", "alttriangles")
        if isinstance(diagonals, str):
            grid.parm("surftype").setExpression(f"3 + 3 * ({hs(diagonals)} == 1) + 2 * ({hs(diagonals)} == 2)",
                                                hou.exprLanguage.Hscript)
        else:
            set_menu_token(grid, "surftype", splits[diagonals])
        last = grid
        if height:
            last = create(self.geo, "attribwrangle", f"{name}_height")
            last.setInput(0, grid)
            set_parm(last, "snippet", f"float x = @P.x;\nfloat z = @P.z;\n@P.y = {height};\n")
        return self._mesh_piece(name, last, **place)

    def box_mesh(self, name, centre, extent, inward=False, **place):
        """b3CreateBoxMesh( center, extent ): a Box SOP of half extents `extent` about `centre`, triangulated;
        inward is b3CreateHollowBoxMesh (the triangles reversed)."""
        box = create(self.geo, "box", f"{name}_box")
        set_parm(box, "size", tuple(2.0 * e for e in extent))
        set_parm(box, "t", tuple(centre))
        tris = create(self.geo, "divide", f"{name}_triangles")
        tris.setInput(0, box)
        return self._mesh_piece(name, tris, inward=inward, **place)

    def torus_mesh(self, name, radial, tubular, radius, thickness, **place):
        """b3CreateTorusMesh( radialResolution, tubularResolution, radius, thickness ): a triangulated Torus SOP
        about the z axis, `radial` rings around its tube and `tubular` around the ring."""
        torus = create(self.geo, "torus", f"{name}_torus")
        set_menu_token(torus, "type", "poly")
        set_menu_token(torus, "orient", "z")
        set_menu_token(torus, "surftype", "triangles")
        set_parm(torus, "rad", (radius, thickness))
        set_parm(torus, "rows", int(radial))
        set_parm(torus, "cols", int(tubular))
        return self._mesh_piece(name, torus, **place)

    def drum_mesh(self, name, radius, half_depth, segments, **place):
        """A cylinder mesh along z facing inwards, capped at both ends (the Spinner's CreateInwardCylinderMesh): a
        triangulated Tube SOP of `segments` sides, its caps fans from their centres (PolyFill), reversed."""
        tube = create(self.geo, "tube", f"{name}_tube")
        set_menu_token(tube, "type", "poly")
        set_menu_token(tube, "orient", "z")
        set_menu_token(tube, "surftype", "triangles")
        set_parm(tube, "rad", (radius, radius))
        set_parm(tube, "height", 2.0 * half_depth)
        set_parm(tube, "rows", 2)
        set_parm(tube, "cols", int(segments))
        caps = create(self.geo, "polyfill", f"{name}_caps")
        caps.setInput(0, tube)
        set_menu_token(caps, "fillmode", "trifan")
        return self._mesh_piece(name, caps, inward=True, **place)

    def cone_mesh(self, name, height, radius, slices, **place):
        """An open cone mesh, its base a ring of `slices` points of the radius at y = 0 and its tip `height` above
        (the Needle Mesh's CreateNeedle): a Tube SOP with no top radius, its tip points fused into one."""
        tube = create(self.geo, "tube", f"{name}_tube")
        set_menu_token(tube, "type", "poly")
        set_parm(tube, "rad", (0.0, radius))  # (top, bottom)
        set_parm(tube, "height", float(height))
        set_parm(tube, "rows", 2)
        set_parm(tube, "cols", int(slices))
        set_parm(tube, "t", (0.0, 0.5 * height, 0.0))
        tip = create(self.geo, "fuse", f"{name}_tip")
        tip.setInput(0, tube)
        return self._mesh_piece(name, tip, **place)

    # --- streams ---------------------------------------------------------------------------------

    def _check_defaults(self, defaults):
        """A stream's defaults must be sample attributes: one only some bodies had would be 0 on the rest."""
        for name in defaults:
            if name not in self.attribs:
                raise SetupError(f"{self.tag}: stream default {name!r} is not one of the sample's attributes "
                                 f"{sorted(self.attribs)}: add it to Bodies(attribs=...)")

    def _entries(self, rep, prim, defaults, groups=None, each=None, kinds=()):
        """A stream's Box3D Configure entries (scene_kit.configure): the settings of every body (its shape `rep`, the
        sample's attributes with this stream's `defaults`, `prim` for a shape set by hand), then one entry for each
        kind of body the stream's VEX makes (static, kinematic), `groups` ({point group or pattern: settings}) and
        `each` ({attribute: value for each body, by its number in the stream}), where a later entry wins."""
        self._check_defaults(defaults)
        values = {name: value for name, value in {**self.attribs, **defaults}.items() if configurable(name)}
        entries = [("", {"active": 1, "bullet_georep": rep, "bullet_autofit": 1, **values, **prim})]
        for kind in kinds:
            entries.append((kind, {"active": 0} if kind == "static" else {"active": 0, "animated": 1}))
        entries += list((groups or {}).items())
        for name, per_body in (each or {}).items():
            numbers = {}
            for i, value in enumerate(per_body):
                numbers.setdefault(value, []).append(i)
            entries += [(point_numbers(n), {name: value}) for value, n in numbers.items()]
        return entries

    def _header(self, tag, cd, defaults):
        """The point wrangle's first lines, for every part of a stream: the attributes each body's point has before
        the sample's VEX changes them (a name numbered across the stream, no turn, the stream's colour, at rest, and
        the sample's attributes Box3D Configure does not write, at their defaults), so the Merge never fills one in
        with 0."""
        self._check_defaults(defaults)
        extras = "\n".join(f"{t}@{name} = {lit};" for name, value in {**self.attribs, **defaults}.items()
                           if not configurable(name) for t, lit in [vex_literal(value)])

        def header(offset, number):
            index = "@ptnum" if offset == 0 else f"@ptnum + {offset}"
            return f"""\
s@name = sprintf("{tag}%d", {index});
p@orient = {{0, 0, 0, 1}};
v@Cd = {vec(cd)};
v@v = {{0, 0, 0}};
v@w = {{0, 0, 0}};
{extras}"""

        return header

    def stream(self, tag, shape, vex, count=1, cd=(0.7, 0.7, 0.7), note="", merged=True, groups=None, each=None,
               drop=None, **defaults):
        """Copies `shape` (from box(), sphere(), ...) onto the bodies' points, then a Box3D Configure writes their
        settings. The points are made by nodes, `count` of them (an int, an HScript expression, or a list of positions;
        or `vex` a list of (count, vex) parts for a stream of several), and a point wrangle running `vex` sets
        each one from its @ptnum: `v@P`, `p@orient`, `v@Cd`, `s@name`, `v@v`, `v@w` and the sample's attributes
        (starting from the defaults above). `i@group_static = 1` or `i@group_kinematic = 1` makes it a static or
        kinematic body. defaults: this stream's values of the sample's attributes (friction=0.7, ...). merged False:
        left out of the bodies, for choice(). groups: {a point group the VEX puts bodies in (`i@group_name = 1`), or
        a group pattern (`@name=box3`): the settings of those bodies, as attributes}. each: {attribute: [value for
        body 0, body 1, ...]}, values that differ from body to body. drop: a point group the VEX puts points in
        (`i@group_empty = 1`) that no body is made for: a Blast SOP deletes them before the copy."""
        sop, rep, *rest = shape
        prim = rest[0] if rest else {}  # a shape set by hand: its bullet_* attributes
        parts = vex if isinstance(vex, list) else [(count, vex)]
        text = "\n".join(v for _, v in parts)
        parts = [(n, vex_functions(v) + v) for n, v in parts]
        kinds = [group for group in BODY_GROUPS if f"group_{group}" in text]
        entries = self._entries(rep, prim, defaults, groups, each, kinds)
        pts = make_points(self.geo, tag, parts, self._header(tag, cd, defaults), note)
        self.stream_points[tag] = pts
        if drop:
            blast = create(self.geo, "blast", f"{tag}_without_{drop}")
            blast.setInput(0, pts)
            set_parm(blast, "group", drop)
            set_menu_token(blast, "grouptype", "points")
            pts = blast
        copy = create(self.geo, "copytopoints", f"{tag}_copy")
        copy.setInput(0, sop)
        copy.setInput(1, pts)
        set_parm(copy, ["pack", "packgeo"], 1)
        # The packed pivot is the body's origin: at the point, as Box3D's body position, not the shape's centroid
        # (a cylinder's base, an offset box: b3MakeOffsetBoxHull, shifted()).
        set_parm(copy, "pivot", 0)
        set_parm(copy, "targetattribs", 1)
        extras = [name for name, value in {**self.attribs, **defaults}.items() if not configurable(name)]
        point_groups = [group for group, _ in entries if group.isidentifier()]
        set_parm(copy, "applyattribs1", " ".join(BODY_ATTRIBUTES + ["v", "w"] + extras + point_groups))
        cfg = configure(self.geo, f"{tag}_configure", copy, entries)
        if merged:
            self.merge.setInput(len(self.merge.inputs()), cfg)
        return cfg

    def choice(self, tag, label, options, default=0):
        """One of several streams (made with merged=False), picked by a menu on the bodies' object: a sample's
        radio buttons. options: [(token, menu label, stream)]. A Switch SOP reads the menu, so changing it
        rebuilds the bodies (restart the simulation to see the new one)."""
        switch = create(self.geo, "switch", f"{tag}_choice")
        for i, (_, _, node) in enumerate(options):
            switch.setInput(i, node)
        self._sample_parms([hou.MenuParmTemplate(tag, label, [t for t, _, _ in options],
                                                 [lab for _, lab, _ in options], default_value=default)])
        switch.parm("input").setExpression(f'ch("../{tag}")')
        self.merge.setInput(len(self.merge.inputs()), switch)
        return switch

    def polygons(self, tag, vex, cd=(0.7, 0.7, 0.7), active=1, note="", rep="convexhull", v=(0.0, 0.0, 0.0),
                 w=(0.0, 0.0, 0.0), source=None, pack_by="name", turn=None, groups=None, **defaults):
        """Bodies whose shapes are polygons the VEX builds (b3CreateHull of a point set): points(positions) adds a
        body's points, face(name, point numbers) a polygon of the body `name` on them, prism(name, positions) and
        hull_points(name, positions) a whole hull (MESH_FUNCTIONS has the mesh builders). Each name is packed into
        one body (by the Box3D Configure that gives it its settings), collided as its convex hull (rep "concave": see
        mesh). v, w: every body's starting velocities. source: a SOP with the named polygons in place of the VEX
        (mesh_file). pack_by: the primitive attribute naming each body, when `name` names pieces inside it (a mesh's
        per-triangle materials): a Pack packs by it first. turn: (axis, radians), x, y or z: the bodies' rotation
        (b3MakeQuatFromAxisAngle, a static body's `rotation`), the polygons staying in the body's own frame. groups:
        {point group or pattern: settings}, as stream's."""
        build = source
        if build is None:
            build = create(self.geo, "attribwrangle", f"{tag}_polygons")
            set_parm(build, "class", 0)
            set_parm(build, "snippet", (f"// {note}\n" if note else "") + vex_functions(vex) + POLYGON_FUNCTIONS
                     + MESH_FUNCTIONS + vex.strip() + "\n")
        if pack_by != "name":
            # The bodies are named by another attribute: packed by it, which becomes each body's name.
            pack = create(self.geo, "pack", f"{tag}_pack")
            pack.setInput(0, build)
            set_parm(pack, ["packbyname"], 1)
            set_parm(pack, ["nameattribute"], pack_by)
            set_parm(pack, ["transfer_attributes", "transferattributes", "transferattribs", "transfer"], pack_by)
            named = create(self.geo, "attribpromote", f"{tag}_named")
            named.setInput(0, pack)
            set_parm(named, "inname", pack_by)
            set_menu_token(named, "inclass", "primitive")
            set_menu_token(named, "outclass", "point")
            set_menu_token(named, "method", "first")
            set_parm(named, "useoutname", 1)
            set_parm(named, "outname", "name")
            set_parm(named, "deletein", 1)
            build = named
        entries = self._entries(rep, {}, defaults, groups)
        entries[0][1]["active"] = int(active)
        last = configure(self.geo, f"{tag}_configure", build, entries)
        if turn:
            axis, angle = turn
            if sorted(abs(a) for a in axis) != [0.0, 0.0, 1.0]:
                raise SetupError(f"{tag}: bodies turn about x, y or z, not {axis}")
            turned = create(self.geo, "xform", f"{tag}_turn")
            turned.setInput(0, last)
            set_parm(turned, "r", tuple(a * math.degrees(angle) for a in axis))
            last = turned
        colour = create(self.geo, "color", f"{tag}_colour")
        colour.setInput(0, last)
        set_parm(colour, "color", tuple(cd))
        last = colour
        # What Box3D Configure does not write: velocities, and the sample's attributes it has no setting for.
        extras = {name: value for name, value in {**self.attribs, **defaults}.items() if not configurable(name)}
        lines = []
        if any(v):
            lines.append(f"v@v = {vec(v)};")
        if any(w):
            lines.append(f"v@w = {vec(w)};")
        for name, value in extras.items():
            t, lit = vex_literal(value)
            lines.append(f"{t}@{name} = {lit};")
        if lines:
            attrs = create(self.geo, "attribwrangle", f"{tag}_attributes")
            attrs.setInput(0, last)
            set_parm(attrs, "snippet", "// Velocity and the attributes Box3D Configure has no setting for.\n"
                     + "\n".join(lines))
            last = attrs
        self.merge.setInput(len(self.merge.inputs()), last)
        return last

    def mesh(self, tag, shapes, cd=(0.45, 0.5, 0.55), note="", alpha=None, **defaults):
        """Static triangle meshes (b3CreateMeshShape on a static body), each name one static body of bullet_georep
        "concave": the solver makes one Box3D mesh of its triangles. shapes: a list of SOPs from the mesh builders
        (grid_mesh, wave_mesh, box_mesh, torus_mesh, drum_mesh, cone_mesh), or VEX building other meshes with
        points() and tri(), welded() (a triangle soup) (MESH_FUNCTIONS). alpha: the mesh is drawn see-through, to
        show what is inside: set on its points before Box3D Configure packs it (a packed point's Alpha is not
        drawn)."""
        if alpha is not None and isinstance(shapes, str):
            shapes += f"\nf@Alpha = {num(alpha)};  // see-through"
        if isinstance(shapes, str):
            return self.polygons(tag, shapes, cd=cd, active=0, note=note, rep="concave", **defaults)
        source = shapes[0]
        if len(shapes) > 1:
            source = create(self.geo, "merge", f"{tag}_meshes")
            for i, sop in enumerate(shapes):
                source.setInput(i, sop)
        if alpha is not None:
            see = create(self.geo, "attribwrangle", f"{tag}_alpha")
            see.setInput(0, source)
            set_parm(see, "snippet", "// See-through: kept inside the packed mesh.\n" f"f@Alpha = {num(alpha)};")
            source = see
        return self.polygons(tag, "", cd=cd, active=0, rep="concave", source=source, **defaults)

    def mesh_file(self, tag, file_name, scale=1.0, z_up=False, weld=0.0, offset=(0.0, 0.0, 0.0),
                  rotation="{0, 0, 0, 1}", cd=(0.45, 0.5, 0.55), pieces="", path=None, mirror=None, **defaults):
        """A static triangle mesh read from one of Box3D's mesh files (extern/box3d/data/meshes, copied to
        examples/cache), as the samples' LoadTempMesh reads it: positions times scale, (y, z, x) for a z-up file,
        turned by rotation (a VEX quaternion, as the body's rotation) and moved by offset. weld: b3MeshDef's
        weldTolerance, a Fuse of the points within it (Box3D's weldVertices). pieces: VEX over the primitives,
        before the move (the file's own space, `rotation` defined), setting s@name per piece and the pieces'
        own attributes (friction, tangentvelocity, ...): per-triangle materials of the one mesh. path: a geometry
        the builder wrote (cache_geometry) in place of a Box3D mesh file, its primitives already named as pieces.
        Box3D's loader triangulates the file's other faces (tinyobj's triangulate, with earcut): a Divide does the
        same, so `pieces` counts triangles as Box3D numbers them (its materialIndices). mirror: the names of three toggles (toggle()), each a scale of
        -1 along its axis when on (the mesh shape's scale, in the body's axes); an odd number on reverses the faces,
        as Box3D does for a reflecting scale."""
        read = create(self.geo, "file", f"{tag}_file")
        set_parm(read, "file", path or cached_mesh_file(file_name))
        last = read
        if path is None and _has_non_triangles(file_name):
            divide = create(self.geo, "divide", f"{tag}_triangles")
            divide.setInput(0, last)
            set_parm(divide, "removesh", 0)
            set_parm(divide, "convex", 1)
            set_parm(divide, "numsides", 3)
            last = divide
        if pieces:
            split = create(self.geo, "attribwrangle", f"{tag}_pieces")
            split.setInput(0, last)
            set_parm(split, "class", 1)  # primitives
            set_parm(split, "snippet", vex_functions(pieces) + f"vector4 rotation = {rotation};\n" + pieces.strip() + "\n")
            last = split
        place = create(self.geo, "attribwrangle", f"{tag}_placed")
        place.setInput(0, last)
        axes = "set(@P.y, @P.z, @P.x)" if z_up else "@P"
        flip, flip_note = "", ""
        if mirror:
            flip = " * set(" + ", ".join(f'chi("../{name}") ? -1 : 1' for name in mirror) + ")"
            flip_note = "// The mesh shape's scale: -1 along each axis whose mirror toggle (Sample tab) is on.\n"
        set_parm(place, "snippet", f"// LoadTempMesh( \"{file_name}\", scale {num(scale)}, zUp "
                                   f"{int(z_up)} )\nvector4 rotation = {rotation};\n{flip_note}"
                                   f"@P = qrotate(rotation, {axes} * {num(scale)}{flip}) + {vec(offset)};")
        last = place
        if mirror:
            reverse = create(self.geo, "reverse", f"{tag}_reversed")
            reverse.setInput(0, last)
            reflected = create(self.geo, "switch", f"{tag}_reflected")
            reflected.setInput(0, last)
            reflected.setInput(1, reverse)
            reflected.parm("input").setExpression("(" + " + ".join(f'ch("../{name}")' for name in mirror) + ") % 2")
            last = reflected
        if weld > 0.0:
            fuse = create(self.geo, "fuse", f"{tag}_welded")
            fuse.setInput(0, last)
            set_parm(fuse, ["tol3d", "dist"], float(weld))
            last = fuse
        named_pieces = bool(pieces or path)
        if named_pieces:  # the pieces keep their own names: the body's is another attribute
            named = create(self.geo, "attribwrangle", f"{tag}_named")
            named.setInput(0, last)
            set_parm(named, "class", 1)  # primitives
            set_parm(named, "snippet", f's@body = "{tag}";')
        else:
            named = create(self.geo, "name", f"{tag}_named")
            named.setInput(0, last)
            set_parm(named, "name1", tag)
        return self.polygons(tag, "", cd=cd, active=0, rep="concave", source=named,
                             pack_by="body" if named_pieces else "name", **defaults)

    def shifted(self, shape, offset, rotate=None):
        """A shape (from box(), capsule(), ...) moved by offset in the body's frame, after turning it by rotate
        (XYZ Euler degrees, about its centre): a shape not centred on its body's origin
        (b3Capsule { (0, 0, 0), (0, 1, 0), r }). The point stays the body's origin."""
        sop, rep, *rest = shape
        move = create(self.geo, "xform", f"{sop.name()}_moved")
        move.setInput(0, sop)
        set_parm(move, "t", tuple(offset))
        if rotate:
            set_parm(move, "r", tuple(rotate))
        if rest:  # a shape set by hand: its bullet_primT and bullet_primR (it starts centred)
            prim = {**rest[0], "bullet_primT": tuple(offset)}
            if rotate:
                prim["bullet_primR"] = tuple(rotate)
            return move, rep, prim
        if rotate and rep in ("box", "sphere", "capsule"):
            raise SetupError("shifted: a fitted box / sphere / capsule is fitted along the body's axes; turn the body")
        return move, rep

    def ground(self, extent, note="", named=False, half_height=1.0, top=0.0, centre=(0.0, 0.0), **defaults):
        """Sample::AddGroundBox( extent ): a static box of half extents (x, half_height, z) whose top is at `top`
        (y = 0), centred on `centre` (x, z); extent is one number for x and z, or (x, z). It is the Box3D Solver
        SOP's Ground Box (Size 2 * x by 2 * half_height by 2 * z), with the sample's material on the ground's Physical
        settings, unless `named`: then a static body named `ground<n>` that joints can name (Door's hinges), or when
        the sample's filter attributes would apply to the ground (the Ground Box has Box3D Data's own filter)."""
        values = {**self.attribs, **defaults}
        x, z = (extent, extent) if isinstance(extent, (int, float)) else extent
        cx, cz = centre
        if named or any(name in values for name in GROUND_FILTER_ATTRIBS):
            return self.stream("ground", self.box("ground", x, half_height, z),
                               f"v@P = {{{num(cx)}, {num(top - half_height)}, {num(cz)}}};\ni@group_static = 1;",
                               cd=(0.35, 0.36, 0.38),
                               note=note or f"Sample::AddGroundBox( {num(x)} ): the static ground, its top at "
                                            f"y = {num(top)}", **defaults)
        self.ground_box = {"extent": extent, "half_height": half_height, "note": note,
                           "size": (2.0 * x, 2.0 * half_height, 2.0 * z), "top": top, "centre": (cx, cz),
                           **{name: values[name] for name in GROUND_MATERIAL if name in values}}
        return None

    def _sample_parms(self, templates):
        """Adds parameters to the Sample tab of the geometry object (made on first use)."""
        group = self.geo.parmTemplateGroup()
        folder = group.findFolder("Sample")
        if folder is None:
            group.append(hou.FolderParmTemplate("sample", "Sample", templates))
        else:
            for template in templates:
                group.appendToFolder(folder, template)
        self.geo.setParmTemplateGroup(group)

    def slider(self, name, label, default, lo, hi, help_text=""):
        """A sample's slider: a float on the Sample tab. Returns the VEX that reads it in a stream (restart the
        simulation after changing it)."""
        self._sample_parms([hou.FloatParmTemplate(name, label, 1, default_value=(default,), min=lo, max=hi,
                                                  help=help_text or None)])
        return f'ch("../{name}")'

    def integer(self, name, label, default, lo, hi, help_text=""):
        """A sample's integer slider: an int on the Sample tab. Returns the VEX that reads it in a stream (restart the
        simulation after changing it); hscript() turns it into an expression, for a stream's count."""
        self._sample_parms([hou.IntParmTemplate(name, label, 1, default_value=(default,), min=lo, max=hi,
                                                help=help_text or None)])
        return f'chi("../{name}")'

    def toggle(self, name, label, default=False, help_text=""):
        """A sample's checkbox: a toggle on the Sample tab. Returns the VEX that reads it in a stream (restart the
        simulation after changing it)."""
        self._sample_parms([hou.ToggleParmTemplate(name, label, default_value=default, help=help_text or None)])
        return f'chi("../{name}")'

    def menu(self, name, label, items, default=0, help_text=""):
        """A sample's radio buttons read by the streams' VEX (choice() picks between streams instead): a menu on the
        Sample tab, items [(token, label)]. Returns the VEX that reads its index (restart the simulation after
        changing it)."""
        self._sample_parms([hou.MenuParmTemplate(name, label, [t for t, _ in items], [lab for _, lab in items],
                                                 default_value=default, help=help_text or None)])
        return f'chi("../{name}")'

    def explode(self, centre, radius, falloff, impulse_per_area, shape_scale=1.0):
        """b3World_Explode( b3ExplosionDef ) before the first step: a wrangle after the bodies' merge adds the push
        to each dynamic box, sphere, capsule and hull body's v and w (EXPLODE_VEX). Its settings are on the Sample tab.
        shape_scale: every shape's b3ShapeDef::explosionScale."""
        self.explosion = (centre, radius, falloff, impulse_per_area, shape_scale)

    def _explosion(self, source):
        centre, radius, falloff, impulse_per_area, shape_scale = self.explosion
        folder = hou.FolderParmTemplate("explosion", "Explosion", [
            hou.ToggleParmTemplate("explode", "Explode at Start", default_value=True,
                                   help="Push the bodies apart before the first frame, as the sample's Explode."),
            hou.FloatParmTemplate("explode_centre", "Centre", 3, default_value=centre),
            hou.FloatParmTemplate("explode_radius", "Radius", 1, default_value=(radius,), min=0.0,
                                  help="Bodies within this distance get the full push."),
            hou.FloatParmTemplate("explode_falloff", "Falloff", 1, default_value=(falloff,), min=0.0,
                                  help="Beyond the radius the push fades to nothing over this distance."),
            hou.FloatParmTemplate("explode_impulse", "Impulse per Area", 1, default_value=(impulse_per_area,),
                                  min=0.0, max=100000.0,
                                  help="Push on each square metre of a body facing the explosion."),
            hou.FloatParmTemplate("explode_scale", "Shape Scale", 1, default_value=(shape_scale,), min=0.0,
                                  help="Every shape's explosionScale in Box3D: a multiplier on its push.")],
            folder_type=hou.folderType.Simple)
        self._sample_parms([folder])
        # The hulls' polygons in world space, each named for its body (Unpack leaves the name on the points).
        unpack = create(self.geo, "unpack", "explode_unpacked")
        unpack.setInput(0, source)
        set_parm(unpack, "transfer_attributes", "name")
        named = create(self.geo, "attribpromote", "explode_faces_named")
        named.setInput(0, unpack)
        set_parm(named, "inname", "name")
        set_menu_token(named, "inclass", "point")
        set_menu_token(named, "outclass", "primitive")
        set_menu_token(named, "method", "first")
        wrangle = create(self.geo, "attribwrangle", "explode")
        wrangle.setInput(0, source)
        wrangle.setInput(1, named)
        set_parm(wrangle, "snippet", EXPLODE_VEX)
        return wrangle

    def far(self, offset):
        """Moves every body by `offset` (a World sample's base, b3OffsetPos) with a 64-bit P: the streams build
        the scene about the origin in float, as the sample's offsets from its base are; an Attribute Cast makes P
        64-bit and a Python SOP adds the offset in double, so each body sits where Box3D's does to the last bit."""
        self.offset = tuple(float(c) for c in offset)

    def finish(self):
        """Shows the merged bodies; returns the SOP path. Checks every body has a name. A Ground Box in a far()
        scene becomes a body that moves with the others (the Ground Box stays at the origin)."""
        if self.ground_box and self.offset:
            box, self.ground_box = self.ground_box, None
            self.ground(box["extent"], note=box["note"], named=True, half_height=box["half_height"], top=box["top"],
                        centre=box["centre"], **{k: v for k, v in box.items() if k in GROUND_MATERIAL})
        # A tap, not the object's output: OUT, an Output SOP, follows the solver (one output index per network).
        null = create(self.geo, "null", "OUT_bodies")
        last = self._explosion(self.merge) if self.explosion else self.merge
        null.setInput(0, far_shift(last, self.offset) if self.offset else last)
        null.setColor(hou.Color(SOLVER_INPUT_COLORS[0]))
        display(null)
        geo = cooked_geometry(null)
        self.count = len(geo.points())
        unnamed = sum(1 for pt in geo.points() if not pt.attribValue("name"))
        if unnamed:
            raise SetupError(f"{null.path()}: {unnamed} bodies have no name (an attribute lost when packing?)")
        return null.path()


def far_shift(source, offset, prefix=""):
    """Bodies.far's move: an Attribute Cast making P 64-bit after `source` and an Attribute Wrangle at 64-bit VEX
    precision adding `offset` in double. The nodes' names start with `prefix`, for a second move in the same network.
    Returns the wrangle."""
    parent = source.parent()
    cast = create(parent, "attribcast", f"{prefix}P_64bit")
    cast.setInput(0, source)
    set_parm(cast, "numcasts", 1)
    set_parm(cast, "class1", "point")
    set_parm(cast, "attribs1", "P")
    set_parm(cast, "precision1", "fpreal64")
    shift = create(parent, "attribwrangle", f"{prefix}far_offset")
    shift.setInput(0, cast)
    set_parm(shift, "class", "point")
    set_parm(shift, "vex_precision", "64")  # Auto would round P to float
    set_parm(shift, "snippet", "// b3OffsetPos( base, p ): every point moved by the sample's base, in double.\n"
             f"v@P += {{{offset[0]!r}, {offset[1]!r}, {offset[2]!r}}};\n")
    return shift


def _set_type(node, token="poly"):
    """Sets a Sphere or Tube SOP's Primitive Type (poly: Polygon, polymesh: Polygon Mesh)."""
    p = node.parm("type")
    items = list(p.menuItems())
    p.set(items.index(token) if p.parmTemplate().type() == hou.parmTemplateType.Menu else token)


# ---------------------------------------------------------------------------
# Finishing a sample
# ---------------------------------------------------------------------------


def motion_locks(names_and_points, constraint_name="motionlock"):
    """Network lines holding each body (name, position) to the world: Sample::LockMotion's motion lock joint,
    its frame the world axes."""
    return [("", p, n, p, constraint_name) for n, p in names_and_points]


def step_script(sop, vex, after=False):
    """A sample's Step() as a SOP Solver in the Solver SOP's FORCES subnet: `vex` runs over the bodies' points before
    each Box3D step (on PRESOLVE), or after it with `after` (POSTSOLVE), as another step of the Multiple Solver. The
    solver takes a changed v / w as an edit and sets the body's velocity before it steps."""
    forces = sop.node("dopnet/FORCES")
    ss = create(forces, "sopsolver", "step_script")
    wrangle = ss.createNode("attribwrangle", "step")
    set_parm(wrangle, "snippet", "// The sample's Step(), " + ("after" if after else "before") + " each Box3D step.\n"
             + vex.strip() + "\n")
    out = next((c for c in ss.children() if c.type().name() == "output"), None)
    if out is None:
        raise SetupError(f"{ss.path()}: no Output SOP inside the SOP Solver")
    wrangle.setInput(0, out.input(0))
    out.setInput(0, wrangle)
    ss.setName("after_step" if after else "step_script")
    output_name = "POSTSOLVE" if after else "PRESOLVE"
    forces.node(output_name).setInput(0, ss)
    place_above(forces, output_name, [ss])  # not layoutChildren: the asset's own FORCES layout stays
    # The wrangle takes the Output's place in the SOP Solver, the Output one row down.
    x, y = out.position()
    wrangle.setPosition(hou.Vector2(x, y))
    out.setPosition(hou.Vector2(x, y - 1.5))
    return ss


# The solver's settings are Box3D's sample app's: 60 fps with Substeps 1 and Constraint Iterations 4 (one Box3D step of
# 4 substeps a frame), gravity -10, Box3D's contact settings and friction / bounce mixing, Bounding Box Inertia off.
SOLVER_NOTE = "The Box3D Solver matches Box3D's own sample app, so the scene behaves just like it does there."


def finish(s, bodies, about, try_="", joints=None, lines=None, solver=None, gravity=GRAVITY,
           note_width=10.0, emit=False, statics=(), step=None, keys=None, network_vex=None, after_step=None,
           transfer="", network=None):
    """The scene around the bodies: the sample's one geometry object (sim_geo) holding the bodies, the joints and a Box3D
    Solver SOP (the bodies in, the joints in its second input, the simulated bodies out), set as Box3D runs, the frame
    range and the notes. Returns (the solver SOP, frames).
    joints: [(relationship type, node name, {setting: value}, constraint_name)] for the network `lines`
    (network_sop's (name_a, pos_a, name_b, pos_b, constraint_name[, orient])): each joint's settings are written onto
    its lines by a Box3D Constraint Properties node (apply_joint_settings). emit: Emit RBDs on, for samples that make
    bodies again during the run (their `rbdbullet_emit`: Every). statics: the SOP path of a height field
    (height_field), the SOP's Ground Type Height Field with Box3D's material. step, after_step: VEX run over the
    bodies' points before / after each Box3D step (step_script), for a sample whose Step() sets v, w, force, awake,
    enabled or dead. keys: {(constraint name, setting): [(frame, value)]}, keyframes held until the next (a key the
    sample's Step() presses). network_vex: a primitive wrangle after the network's lines, for joint settings as
    primitive attributes named like the setting (with the node's attributes_replace setting): a setting the sample's
    Step() changes every step, by @Frame. transfer: attributes the output bodies take from the simulation (a step script
    that colours them: the Solver SOP's Transfer to Geometry list). network: the path of a SOP making the lines
    (Bodies.joint_lines), in place of `lines`."""
    source = hou.node(bodies.finish())
    keys = keys or {}
    sim = bodies.geo
    sop = create(sim, "box3d_solver", "box3d_solver")
    sop.setInput(0, source)
    set_parm(sop, "useemission", int(emit))
    if lines or network:
        network_out = network or network_sop(f"{s.tag}_network", lines, parent=sim)
        if network_vex:
            lines_node = hou.node(network_out)
            settings = create(lines_node.parent(), "attribwrangle", "joint_settings")
            settings.setInput(0, lines_node)
            set_parm(settings, "class", 1)  # primitives: one per joint
            set_parm(settings, "snippet", network_vex.strip() + "\n")
            network_out = settings.path()
        if bodies.offset:  # the joints' anchors move with the bodies, in double
            shifted = far_shift(hou.node(network_out), bodies.offset, prefix="joints_")
            network_out = shifted.path()
        network_node, output = apply_joint_settings(sop, hou.node(network_out), joints, keys)
        if network_vex or keys:
            set_parm(sop, "constraint_reloadfromsops", 1)  # settings that change every step: the input read again
        sop.setInput(1, network_node, output)
    ground = bodies.ground_box
    if ground:
        set_parm(sop, "useground", 1)
        set_parm(sop, "groundsize", ground["size"])
        set_parm(sop, "ground_pos", (ground["centre"][0], ground["top"], ground["centre"][1]))
    if statics:
        if len(statics) > 1 or ground:
            raise SetupError(f"{s.tag}: the Solver SOP's ground is a Ground Box or one height field")
        set_parm(sop, "useground", 2)
        set_parm(sop, "groundheightfield", statics[0])
    if ground or statics:
        material = {**BOX3D_MATERIAL, **(ground or bodies.attribs)}
        for name in ("friction", "bounce", "rollingresistance"):
            set_parm(sop, f"ground_{name}", float(material[name]))
        set_parm(sop, "ground_tangentvelocity", tuple(material.get("tangentvelocity", (0.0, 0.0, 0.0))))
    else:
        set_parm(sop, "useground", 0)
    if step:
        step_script(sop, step)
    if after_step:
        step_script(sop, after_step, after=True)
    if transfer:
        set_parm(sop, "transferattributes", f"age w {transfer}")
    box3d_world(sop, gravity=gravity, **(solver or {}))
    out = create(sim, "output", "OUT")
    out.setInput(0, sop)
    display(out)
    terrain = [hou.node(path).parent() for path in statics]  # the height field's object, shown beside the bodies'
    tidy(s.frames, _note_text(s, about, try_), sim, note_width=note_width, shown=[sim, *terrain])
    inner = sim.findStickyNote("how_it_works")
    if inner is not None:
        fit_note(inner, 6.0,
                 "The Box3D Solver SOP simulates the bodies you build in this object, and its joints too, in the "
                 "second input, when it has them. Its Collision tab holds the ground; the other tabs hold the world "
                 "settings.\n\n" + SOLVER_NOTE)
    return sop, s.frames


def contact_points(sop, normal_length=0.5, by_impulse=False, impulse_scale=1.0):
    """The sample's contact points drawn as it draws them: the Solver SOP's Show Contact Points (Visualization tab), a
    red point where a contact pushed and a yellow one where it is only speculative, each with a line against its
    normal `normal_length` long, or with `by_impulse` its impulse (N s) times `impulse_scale` long."""
    set_parm(sop, "exportcontacts", 1)
    set_parm(sop, "contactnormallength", normal_length)
    set_parm(sop, "contactbyimpulse", int(by_impulse))
    set_parm(sop, "contactimpulsescale", impulse_scale)


def _flow(text):
    """A paragraph as one line: the sticky note wraps it to its own width."""
    return " ".join(text.split())


def _note_text(s, about, try_):
    """The scene's sticky note: what the scene shows, then what to try. For the person opening the scene: no code, no
    Box3D source names, and no measurements unless the number is the point. How the port differs from the sample, and
    how closely it follows it, goes in a code comment above the sample's finish() call."""
    text = _flow(about)
    if try_:
        hint = _flow(try_)
        first = hint.split()[0]
        # A sentence after "You can": its first word goes lowercase, unless it is all caps (an acronym or a name).
        if hint[:1].isupper() and not first.isupper():
            hint = hint[0].lower() + hint[1:]
        text += f"\n\nYou can {hint}"
    return text


class Rng(random.Random):
    """Python's generator with the helpers the builders use for points laid out in Python (a fixed seed, so a rebuilt
    scene is the same). The VEX streams use rand() instead."""

    def float(self, lo, hi):
        return self.uniform(lo, hi)

    def vec3(self, lo, hi):
        """A point with each coordinate between lo and hi (numbers, or a tuple per axis)."""
        lo3 = lo if isinstance(lo, (tuple, list)) else (lo, lo, lo)
        hi3 = hi if isinstance(hi, (tuple, list)) else (hi, hi, hi)
        return tuple(self.uniform(a, b) for a, b in zip(lo3, hi3))

    def quat(self):
        """A uniform random rotation, as (x, y, z, w)."""
        q = [self.gauss(0.0, 1.0) for _ in range(4)]
        length = math.sqrt(sum(c * c for c in q))
        return tuple(c / length for c in q)


def wind_step(speed, frames, lag, about):
    """A step script (finish(step=...)) writing `wind` on every point as Wind's and Chains' Step() make it: speed
    (a VEX expression) along x times its direction plus m_noise, which starts at 0 and each step moves 0.05 of the way
    to a new random vector within 0.3 (VEX rand(), run from the first call each frame).
    lag: the step that makes frame F takes Step() call F - lag; before call 1 there is no wind. frames: the noise
    stops changing after that many calls. about: the VEX comment heading it."""
    return f"""{about.strip()}
// The noise before this Step() call: 0 before the first, then each call moves it 0.05 of the way to a new random
// vector within 0.3 of 0 on each axis (rand() of the call number).
float speed = {speed};
vector direction = speed == 0.0 ? {{0, 0, 0}} : set(sign(speed), 0, 0);
int call = int(rint(@Frame)) - {lag};
vector noise = 0;
for (int i = 1; i < min(call, {frames}); ++i)
{{
    vector r = rand(i);
    noise = lerp(noise, 0.6 * r - 0.3, 0.05);
}}
v@wind = call < 1 ? {{0, 0, 0}} : abs(speed) * (direction + noise);
"""


def rock_points(radius):
    """A rock: 10 points on a Fibonacci lattice over a sphere of the radius."""
    phi = (1.0 + math.sqrt(5.0)) / 2.0
    points = []
    for i in range(10):
        z = 1.0 - (2.0 * i + 1.0) / 10
        rxy = math.sqrt(1.0 - z * z)
        turn = 2.0 * math.pi * i / phi
        points.append((radius * rxy * math.cos(turn), radius * rxy * math.sin(turn), radius * z))
    return points


def complex_hull_points(radius):
    """A complex hull: 32 points in random directions on a sphere of the radius (a fixed seed)."""
    rng = Rng(42)
    points = []
    for _ in range(32):
        p = [rng.gauss(0.0, 1.0) for _ in range(3)]
        length = math.sqrt(sum(c * c for c in p))
        points.append(tuple(radius * c / length for c in p))
    return points


REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))


def _has_non_triangles(file_name):
    """Whether one of Box3D's mesh files has a face of other than three points."""
    with open(os.path.join(REPO, "extern", "box3d", "data", "meshes", file_name), encoding="utf-8") as f:
        return any(line.startswith("f ") and len(line.split()) != 4 for line in f)


def cached_mesh_file(file_name):
    """Copies extern/box3d/data/meshes/<file_name> to examples/cache (once) and returns the path a sample scene
    reads it by, relative to the scene (examples/<category>/<sample>.hip), so the examples folder can move."""
    source = os.path.join(REPO, "extern", "box3d", "data", "meshes", file_name)
    cache = os.path.join(REPO, "examples", "cache")
    os.makedirs(cache, exist_ok=True)
    target = os.path.join(cache, file_name)
    if not os.path.exists(target):
        shutil.copyfile(source, target)
    return f"$HIP/../cache/{file_name}"


def cache_geometry(file_name, geometry):
    """Saves a hou.Geometry a builder made (a mesh it generates) to examples/cache and returns the path a sample scene
    reads it by, as cached_mesh_file's."""
    cache = os.path.join(REPO, "examples", "cache")
    os.makedirs(cache, exist_ok=True)
    geometry.saveToFile(os.path.join(cache, file_name))
    return f"$HIP/../cache/{file_name}"


def height_field(tag, columns, rows, scale, origin=(0.0, 0.0, 0.0), heights=""):
    """A Box3D height field (b3CreateGrid( rows, columns, scale ) and the like) as a HeightField SOP in the sample's
    terrain object (terrain_geo, shown beside the simulation's, since the Solver SOP draws only its bodies), for
    finish(statics=...): samples `scale.x` apart (scale.z must
    match: a height field's voxels are square) with sample (0, 0) at `origin`, the static body's position, as Box3D
    puts the field's corner at its body. heights: VEX setting @height from the sample's position (@P), times scale.y;
    none for a flat field."""
    if abs(scale[0] - scale[2]) > 1e-9:
        raise SetupError(f"{tag}: a height field's x and z spacing must match ({scale})")
    geo = terrain_geo(tag)
    hf = create(geo, "heightfield", "heightfield")
    set_parm(hf, "gridspacing", float(scale[0]))
    set_parm(hf, "sizex", columns * scale[0])
    set_parm(hf, "sizey", rows * scale[2])
    set_parm(hf, "tx", origin[0] + 0.5 * (columns - 1) * scale[0])
    set_parm(hf, "ty", float(origin[1]))
    set_parm(hf, "tz", origin[2] + 0.5 * (rows - 1) * scale[2])
    last = hf
    if heights:
        wr = create(geo, "volumewrangle", "heights")
        wr.setInput(0, hf)
        set_parm(wr, "snippet", heights.strip() + f"\n@height *= {num(scale[1])};")
        last = wr
    out = create(geo, "output", "OUT_heightfield")
    out.setInput(0, last)
    display(out)
    cooked_geometry(out)
    return out.path()


def box_impulse(half, density, impulse, offset):
    """(v, w) of an unrotated box of half extents `half` after b3Body_ApplyLinearImpulse( impulse ) at
    `offset` from its centre: what the sample does before its first step, as the body's starting velocity."""
    hx, hy, hz = half
    mass = density * 8.0 * hx * hy * hz
    inertia = (mass * (hy * hy + hz * hz) / 3.0, mass * (hx * hx + hz * hz) / 3.0, mass * (hx * hx + hy * hy) / 3.0)
    rx, ry, rz = offset
    jx, jy, jz = impulse
    torque = (ry * jz - rz * jy, rz * jx - rx * jz, rx * jy - ry * jx)
    return tuple(j / mass for j in impulse), tuple(t / i for t, i in zip(torque, inertia))

