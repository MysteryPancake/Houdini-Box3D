"""What the Box3D sample ports share: the registry, the solver set up as Box3D's sample app runs, and
Bodies, the geometry object holding a sample's bodies.

A sample builder is a function decorated with @sample(category, name, source, frames). It takes the
Sample record, builds the scene into an empty file and returns (dopnet, frames), as make_examples.py's
scenes do. The plan, and which samples are ported: docs/agents/sample-port-plan.md.
"""

import math
import os
import re
import shutil
import struct

import hou

from scene_kit import (SetupError, build_dops, cooked_geometry, create, display, fix_constraint_names, network_sop,
                       num, set_parm, tidy, vec)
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

# Every body's point carries these (besides the sample's material attributes): Copy to Points moves them onto
# the packed copy. orient is not among them: the copy is already turned by it.
BODY_ATTRIBUTES = ["name", "active", "bullet_georep", "bullet_autofit", "Cd"]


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


RANDOM_FUNCTIONS = """\
// The samples' random numbers (shared/utils.h) as Box3D computes them, to the bit: XorShift32 on `seed`, which each
// call moves on (VEX passes it by reference). VEX ints are 32 bits, and shrz is C's unsigned right shift. A seed
// above 2^31 is written as its signed 32-bit value (vex_seed). random_quat needs cossin (VEX_FUNCTIONS).
int random_int(int seed) {
    seed ^= shl(seed, 13);
    seed ^= shrz(seed, 17);
    seed ^= shl(seed, 5);
    return seed & 32767;  // RandomInt: x % ( RAND_LIMIT + 1 )
}
// RandomIntRange( lo, hi ): lo to hi, both included.
int random_int_range(int seed; int lo; int hi) { return lo + random_int(seed) % (hi - lo + 1); }
// RandomFloatRange( lo, hi ).
float random_float_range(int seed; float lo; float hi) {
    float r = random_int(seed);
    r /= 32767.0;
    return (hi - lo) * r + lo;
}
// RandomVec3( lo, hi ) (RandomVec3Uniform: a float for both): x, then y, then z.
vector random_vec3(int seed; vector lo; vector hi) {
    float x = random_float_range(seed, lo.x, hi.x);
    float y = random_float_range(seed, lo.y, hi.y);
    float z = random_float_range(seed, lo.z, hi.z);
    return set(x, y, z);
}
// RandomQuat(): Shoemake's uniform rotation, its angles through b3ComputeCosSin.
vector4 random_quat(int seed) {
    float u1 = random_float_range(seed, 0.0, 1.0);
    float u2 = random_float_range(seed, 0.0, 2.0 * 3.14159265359);
    float u3 = random_float_range(seed, 0.0, 2.0 * 3.14159265359);
    float a = sqrt(1.0 - u1), b = sqrt(u1);
    vector2 cs2 = cossin(u2), cs3 = cossin(u3);
    vector4 q;
    q.x = a * cs2[1]; q.y = a * cs2[0]; q.z = b * cs3[1]; q.w = b * cs3[0];
    return q;
}
"""


def vex_seed(seed):
    """A g_randomSeed as the VEX int that holds its 32 bits (RANDOM_FUNCTIONS)."""
    return seed - (1 << 32) if seed >= 1 << 31 else seed


VEX_FUNCTIONS = """\
// b3ComputeCosSin( radians ): Box3D's (cos, sin), a rational approximation normalised to length 1. Not exact (40
// degrees through b3MakeQuatFromAxisAngle is 40.149), so the samples' rotations use it to start where Box3D's do.
vector2 cossin(float radians) {
    float x = radians - 2.0 * PI * rint(radians / (2.0 * PI));  // b3UnwindAngle
    float pi2 = PI * PI;
    float c, s, y, y2;
    if (x < -0.5 * PI) { y = x + PI; y2 = y * y; c = -(pi2 - 4.0 * y2) / (pi2 + y2); }
    else if (x > 0.5 * PI) { y = x - PI; y2 = y * y; c = -(pi2 - 4.0 * y2) / (pi2 + y2); }
    else { y2 = x * x; c = (pi2 - 4.0 * y2) / (pi2 + y2); }
    if (x < 0.0) { y = x + PI; s = -16.0 * y * (PI - y) / (5.0 * pi2 - 4.0 * y * (PI - y)); }
    else s = 16.0 * x * (PI - x) / (5.0 * pi2 - 4.0 * x * (PI - x));
    float m = sqrt(s * s + c * c);
    vector2 cs = m > 0.0 ? set(c / m, s / m) : set(0.0, 0.0);
    return cs;
}
// b3MakeQuatFromAxisAngle( axis, angle ): a rotation of about angle radians about axis, as Box3D makes it.
vector4 axis_angle(vector axis; float angle) {
    vector2 cs = cossin(0.5 * angle);
    vector a = normalize(axis);
    vector4 q;
    q.x = cs[1] * a.x; q.y = cs[1] * a.y; q.z = cs[1] * a.z; q.w = cs[0];
    return q;
}
// Box3D capsules here run along the body's x; Houdini's run along y. This turns one built along y to x.
vector4 along_x(vector4 q) { return qmultiply(q, quaternion(radians(-90.0), {0, 0, 1})); }
""" + RANDOM_FUNCTIONS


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
    int bottom[], top[];
    for (int i = 0; i < n; i++) { push(bottom, q[n - 1 - i]); push(top, q[n + i]); }
    face(nm, bottom); face(nm, top);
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
    vector u = normalize(cross(d, side)), w = cross(d, u);
    float lat[] = array(60.0, 30.0, 0.0, 0.0, 30.0, 60.0);
    vector p[];
    for (int k = 0; k < 6; ++k) {
        vector o = k < 3 ? a : c;
        float sgn = k < 3 ? -1.0 : 1.0, la = radians(lat[k]);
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
    int ids[], corner[];
    foreach (vector q; p) {
        int found = -1;
        for (int i = 0; i < len(seen) && found < 0; ++i)
            if (distance(seen[i], q) <= tol) found = ids[i];
        if (found < 0) { found = addpoint(0, q); push(seen, q); push(ids, found); }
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
    for (int i = 0; i < n; ++i) for (int j = i + 1; j < n; ++j) for (int k = j + 1; k < n; ++k) {
        vector nrm = cross(p[j] - p[i], p[k] - p[i]);
        if (length(nrm) < 1e-12) continue;
        nrm = normalize(nrm);
        int above = 0, below = 0, keep = 1;
        // The side of the edge j-k that point i is on, within the face's plane: a boundary edge has every point of
        // the face on that side.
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
        foreach (int c; corners) if (v[c] < 0) v[c] = addpoint(0, p[c]);
        if (above) tri(nm, v[i], v[k], v[j]); else tri(nm, v[i], v[j], v[k]);  // facing away from the others
    }
}
"""


EXPLODE_VEX = """\
// b3World_Explode before the first step: each dynamic body (active 1) of one box, sphere, capsule or hull shape
// (bullet_georep) gets the push Box3D's explosion gives it, added to its v and w. The shape is sized as the solver
// sizes it: with AutoFit the packed geometry's bounds (a box is the bounds, a sphere their half width, a capsule along
// y within them), without it bullet_primS / bullet_radius / bullet_length about bullet_primT. A hull (convexhull) is
// its polygons, read from the unpacked bodies (input 1, each polygon named for its body). Unscaled bodies.
// The Explosion controls are on the bodies object's Sample tab.

// The body's attributes, read with point(), not @ bindings: a binding would add the ones a body lacks (mass,
// computemass ...) to every body, at 0. point() reads 0 for a missing one; those whose default is not 0 are checked.
int active = 1, autofit = 1, computemass = 1;
float density = 1000.0;
if (haspointattrib(0, "active")) active = point(0, "active", @ptnum);
if (haspointattrib(0, "bullet_autofit")) autofit = point(0, "bullet_autofit", @ptnum);
if (haspointattrib(0, "computemass")) computemass = point(0, "computemass", @ptnum);
if (haspointattrib(0, "density")) density = point(0, "density", @ptnum);
float mass = point(0, "mass", @ptnum), prim_radius = point(0, "bullet_radius", @ptnum);
float prim_length = point(0, "bullet_length", @ptnum);
vector prim_s = point(0, "bullet_primS", @ptnum), prim_t = point(0, "bullet_primT", @ptnum);
string rep = point(0, "bullet_georep", @ptnum);
if (!chi("../explode") || active == 0) return;
vector centre = chv("../explode_centre");
float radius = ch("../explode_radius"), falloff = ch("../explode_falloff");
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
    foreach (int f; faces) foreach (int pt; primpoints(1, f)) { o += point(1, "P", pt); count++; }
    o /= count;
    float volume = 0.0;
    vector first = 0;
    matrix3 second = 0;
    foreach (int f; faces) {
        int pts[] = primpoints(1, f);
        vector a = point(1, "P", pts[0]) - o;
        for (int k = 1; k + 1 < len(pts); ++k) {
            vector b = point(1, "P", pts[k]) - o, c = point(1, "P", pts[k + 1]) - o, s = a + b + c;
            float det = dot(a, cross(b, c));
            volume += det / 6.0;
            first += det / 24.0 * s;
            second += det / 120.0 * (outerproduct(a, a) + outerproduct(b, b) + outerproduct(c, c) + outerproduct(s, s));
        }
    }
    if (volume < 0.0) { volume = -volume; first = -first; second = -second; }  // the faces wound the other way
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
        foreach (int pt; pts) { vector q = point(1, "P", pt); push(p, q); }
        int n = len(p);
        vector nrm = normalize(cross(p[1] - p[0], p[2] - p[0]));
        if (dot(nrm, centre - p[0]) * dot(nrm, com - p[0]) < 0.0) inside = 0;
        vector foot = centre - dot(centre - p[0], nrm) * nrm;
        int within = 1;
        for (int k = 0; k < n; ++k)
            if (dot(cross(p[(k + 1) % n] - p[k], foot - p[k]), nrm) < 0.0) within = 0;
        if (within) {
            if (distance(centre, foot) < best) { best = distance(centre, foot); closest = foot; }
        } else {
            for (int k = 0; k < n; ++k) {
                vector e = p[(k + 1) % n] - p[k];
                vector q = p[k] + clamp(dot(centre - p[k], e) / dot(e, e), 0.0, 1.0) * e;
                if (distance(centre, q) < best) { best = distance(centre, q); closest = q; }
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
        vector a = point(1, "P", pts[0]), fan = 0;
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
vector lo = set(b[0], b[2], b[4]), hi = set(b[1], b[3], b[5]);
int fit = autofit != 0;

// The shape: its centre of mass, the point of its core nearest the explosion, its rounding radius (sphere, capsule).
vector com = fit ? 0.5 * (lo + hi) : prim_t, half = 0.5 * (hi - lo), near;
float rounding = 0.0, h = 0.0;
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
    float height = 2.0 * h, r2 = rounding * rounding;
    float cylinder = density * PI * r2 * height, ball = density * 4.0 / 3.0 * PI * r2 * rounding;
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


class Bodies:
    """The geometry object holding a sample's rigid bodies. Each stream is one shape copied onto the points
    its VEX makes: body(p, q) adds a dynamic body, static_body(p, q) a static one, each returning its point for
    setpointattrib calls (friction, v, ...). Every point carries the same attributes (`attribs` with
    Box3D's material defaults), so the Merge never fills one in with 0."""

    def __init__(self, tag, attribs=None):
        self.tag = tag
        self.geo = create(hou.node("/obj"), "geo", f"{tag}_bodies")
        for child in self.geo.children():
            child.destroy()
        self.merge = create(self.geo, "merge", "all_bodies")
        self.attribs = {**BOX3D_MATERIAL, **(attribs or {})}
        self.streams = []  # (point wrangle or packed output, finish callback)
        self.count = 0
        self.explosion = None  # explode()'s settings
        self.offset = None  # far()'s world offset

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
        _comment(shape, f"A capsule of radius {num(radius)}: the ball's halves pulled apart along y, the poles at "
                        f"{num(radius + half_length)}.")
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
            named = create(self.geo, "attribwrangle", f"{tag}_{part}_named")
            named.setInput(0, box)
            set_parm(named, "class", 1)  # primitives
            set_parm(named, "snippet", f's@name = "{part}";')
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
        set_parm(build, "snippet", (f"// {note}\n" if note else "") + VEX_FUNCTIONS + POLYGON_FUNCTIONS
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
        _comment(tube, f"b3CreateCylinder( {num(height)}, {num(radius)}, {num(y_offset)}, {sides} )")
        return tube, "convexhull"

    # --- static meshes: src/mesh.c's builders as SOPs, for mesh() -------------------------------

    def _mesh_piece(self, name, sop, note, scale=1.0, turn=None, offset=(0.0, 0.0, 0.0), inward=False):
        """A mesh builder's last nodes: scaled by `scale` (b3CreateMeshShape's scale), turned by `turn` (axis, radians:
        b3MakeQuatFromAxisAngle, its axis x, y or z) and moved by `offset` (the static body's rotation and position),
        reversed if `inward`, its primitives named `name` (one static body). The note goes on the Name SOP."""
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
                set_parm(place, "r", tuple(a * box3d_degrees(angle) for a in axis))
            set_parm(place, "t", tuple(offset))
            last = place
        named = create(self.geo, "name", f"{name}_named")
        named.setInput(0, last)
        set_parm(named, "name1", name)
        _comment(named, note)
        return named

    def _grid(self, name, x_count, z_count, cell):
        grid = create(self.geo, "grid", f"{name}_grid")
        set_menu_token(grid, "orient", "zx")
        set_menu_token(grid, "surftype", "triangles")  # each cell split corner (0, 0) to (1, 1), as Box3D splits it
        set_parm(grid, "size", (cell * x_count, cell * z_count))
        set_parm(grid, "cols", int(x_count) + 1)
        set_parm(grid, "rows", int(z_count) + 1)
        return grid

    def grid_mesh(self, name, x_count, z_count, cell, note="", **place):
        """b3CreateGridMesh( xCount, zCount, cellWidth ): a flat triangulated Grid SOP centred on the origin.
        place: _mesh_piece's scale, turn and offset."""
        return self._mesh_piece(name, self._grid(name, x_count, z_count, cell), note, **place)

    def wave_mesh(self, name, x_count, z_count, cell, amplitude, row_frequency, column_frequency, note="", **place):
        """b3CreateWaveMesh( xCount, zCount, cellWidth, amplitude, rowFrequency, columnFrequency ): the grid with
        each point raised by Box3D's sines of its row and column."""
        grid = self._grid(name, x_count, z_count, cell)
        wave = create(self.geo, "attribwrangle", f"{name}_wave")
        wave.setInput(0, grid)
        set_parm(wave, "snippet", VEX_FUNCTIONS + f"""\
// The heights of b3CreateWaveMesh( {x_count}, {z_count}, {num(cell)}, {num(amplitude)}, {num(row_frequency)}, \
{num(column_frequency)} ): the Grid's points run along x, then z.
int ix = @ptnum % {int(x_count) + 1}, iz = @ptnum / {int(x_count) + 1};
float omega_x = 2.0 * PI * {num(column_frequency)} * {num(cell)};
float omega_z = 2.0 * PI * {num(row_frequency)} * {num(cell)};
@P.y = {num(amplitude)} * cossin(omega_x * ix)[1] * cossin(omega_z * iz)[1];
""")
        return self._mesh_piece(name, wave, note, **place)

    def box_mesh(self, name, centre, extent, inward=False, note="", **place):
        """b3CreateBoxMesh( center, extent ): a Box SOP of half extents `extent` about `centre`, triangulated;
        inward is b3CreateHollowBoxMesh (the triangles reversed)."""
        box = create(self.geo, "box", f"{name}_box")
        set_parm(box, "size", tuple(2.0 * e for e in extent))
        set_parm(box, "t", tuple(centre))
        tris = create(self.geo, "divide", f"{name}_triangles")
        tris.setInput(0, box)
        return self._mesh_piece(name, tris, note, inward=inward, **place)

    def torus_mesh(self, name, radial, tubular, radius, thickness, note="", **place):
        """b3CreateTorusMesh( radialResolution, tubularResolution, radius, thickness ): a triangulated Torus SOP
        about the z axis, `radial` rings around its tube and `tubular` around the ring."""
        torus = create(self.geo, "torus", f"{name}_torus")
        set_menu_token(torus, "type", "poly")
        set_menu_token(torus, "orient", "z")
        set_menu_token(torus, "surftype", "triangles")
        set_parm(torus, "rad", (radius, thickness))
        set_parm(torus, "rows", int(radial))
        set_parm(torus, "cols", int(tubular))
        return self._mesh_piece(name, torus, note, **place)

    def drum_mesh(self, name, radius, half_depth, segments, note="", **place):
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
        return self._mesh_piece(name, caps, note, inward=True, **place)

    def cone_mesh(self, name, height, radius, slices, note="", **place):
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
        return self._mesh_piece(name, tip, note, **place)

    # --- streams ---------------------------------------------------------------------------------

    def _check_defaults(self, defaults):
        """A stream's defaults must be sample attributes: one only some bodies had would be 0 on the rest."""
        for name in defaults:
            if name not in self.attribs:
                raise SetupError(f"{self.tag}: stream default {name!r} is not one of the sample's attributes "
                                 f"{sorted(self.attribs)}: add it to Bodies(attribs=...)")

    def _declarations(self, defaults):
        self._check_defaults(defaults)
        return "\n".join(f'addpointattrib(0, "{name}", {vex_literal(value)[1]});'
                         for name, value in {**self.attribs, **defaults}.items())

    def stream(self, tag, shape, vex, cd=(0.7, 0.7, 0.7), note="", merged=True, **defaults):
        """Copies `shape` (from box(), sphere(), ...) onto the bodies the VEX makes. defaults: this stream's
        values of the sample's attributes (friction=0.7, ...). merged False: left out of the bodies, for choice()."""
        sop, rep, *rest = shape
        prim = rest[0] if rest else {}  # a shape set by hand: its bullet_* attributes
        prim_sets = "".join(f'    setpointattrib(0, "{k}", pt, {vex_literal(v)[1]});\n' for k, v in prim.items())
        prim_decls = "".join(f'addpointattrib(0, "{k}", {vex_literal(v)[1]});\n'
                             for k, v in prim.items() if k != "bullet_autofit")
        pts = create(self.geo, "attribwrangle", f"{tag}_points")
        set_parm(pts, "class", 0)  # detail: the code adds the points
        prelude = f"""\
#define TAG "{tag}"
#define REP "{rep}"
// One Box3D body: a point at p turned by q, with this stream's shape (bullet_georep REP).
int add_body(vector p; vector4 q; int act) {{
    int pt = addpoint(0, p);
    setpointattrib(0, "name", pt, sprintf("%s%d", TAG, pt));
    setpointattrib(0, "orient", pt, q);
    setpointattrib(0, "Cd", pt, {vec(cd)});
    setpointattrib(0, "active", pt, act);
    setpointattrib(0, "bullet_georep", pt, REP);
{prim_sets}    return pt;
}}
int body(vector p; vector4 q) {{ return add_body(p, q, 1); }}   // dynamic
int static_body(vector p; vector4 q) {{ return add_body(p, q, 0); }}  // static (active 0)
{VEX_FUNCTIONS}
addpointattrib(0, "name", "");
vector4 identity = {{0, 0, 0, 1}};  // a typed variable: set() with four floats could also be a matrix2
addpointattrib(0, "orient", identity);
setattribtypeinfo(0, "point", "orient", "quaternion");
addpointattrib(0, "Cd", {vec(cd)});
addpointattrib(0, "active", 1);
addpointattrib(0, "bullet_georep", REP);
addpointattrib(0, "bullet_autofit", 1);
{prim_decls}addpointattrib(0, "v", {{0, 0, 0}});
addpointattrib(0, "w", {{0, 0, 0}});
{self._declarations(defaults)}
"""
        set_parm(pts, "snippet", (f"// {note}\n" if note else "") + prelude + "\n" + vex.strip() + "\n")
        copy = create(self.geo, "copytopoints", f"{tag}_copy")
        copy.setInput(0, sop)
        copy.setInput(1, pts)
        set_parm(copy, ["pack", "packgeo"], 1)
        # The packed pivot is the body's origin: at the point, as Box3D's body position, not the shape's centroid
        # (a cylinder's base, an offset box: b3MakeOffsetBoxHull, shifted()).
        set_parm(copy, "pivot", 0)
        set_parm(copy, "targetattribs", 1)
        set_parm(copy, "applyattribs1", " ".join(BODY_ATTRIBUTES + ["v", "w"] + list(self.attribs)
                                                 + [k for k in prim if k not in BODY_ATTRIBUTES]))
        if merged:
            self.merge.setInput(len(self.merge.inputs()), copy)
        return copy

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
                 w=(0.0, 0.0, 0.0), source=None, pack_by="name", **defaults):
        """Bodies whose shapes are polygons the VEX builds (b3CreateHull of a point set): points(positions) adds a
        body's points, face(name, point numbers) a polygon of the body `name` on them, prism(name, positions) and
        hull_points(name, positions) a whole hull (MESH_FUNCTIONS has the mesh builders). Each name is packed into
        one body, collided as its convex hull (rep "concave": see mesh). v, w: every body's starting velocities.
        source: a SOP with the named polygons in place of the VEX (mesh_file). pack_by: the primitive attribute
        naming each body, when `name` names pieces inside it (a mesh's per-triangle materials)."""
        build = source
        if build is None:
            build = create(self.geo, "attribwrangle", f"{tag}_polygons")
            set_parm(build, "class", 0)
            set_parm(build, "snippet", (f"// {note}\n" if note else "") + VEX_FUNCTIONS + POLYGON_FUNCTIONS
                     + MESH_FUNCTIONS + vex.strip() + "\n")
        pack = create(self.geo, "pack", f"{tag}_pack")
        pack.setInput(0, build)
        set_parm(pack, ["packbyname"], 1)
        set_parm(pack, ["nameattribute"], pack_by)
        set_parm(pack, ["transfer_attributes", "transferattributes", "transferattribs", "transfer"], pack_by)
        attrs = create(self.geo, "attribwrangle", f"{tag}_attributes")
        attrs.setInput(0, pack)
        lines = ["// The body attributes every stream has, on each packed body's point (at its centroid).",
                 "int prims[] = pointprims(0, @ptnum);",
                 f's@name = prim(0, "{pack_by}", prims[0]);',
                 f"i@active = {int(active)};",
                 f's@bullet_georep = "{rep}";',
                 "i@bullet_autofit = 1;",
                 f"v@Cd = {vec(cd)};",
                 f"v@v = {vec(v)};",
                 f"v@w = {vec(w)};"]
        self._check_defaults(defaults)
        for name, value in {**self.attribs, **defaults}.items():
            t, lit = vex_literal(value)
            lines.append(f"{t}@{name} = {lit};")
        set_parm(attrs, "snippet", "\n".join(lines))
        last = attrs
        if pack_by != "name":  # only these bodies have it: the Merge would warn of a mismatch
            drop = create(self.geo, "attribdelete", f"{tag}_drop_{pack_by}")
            drop.setInput(0, attrs)
            set_parm(drop, "primdel", pack_by)
            last = drop
        self.merge.setInput(len(self.merge.inputs()), last)
        return last

    def mesh(self, tag, shapes, cd=(0.45, 0.5, 0.55), note="", **defaults):
        """Static triangle meshes (b3CreateMeshShape on a static body), each name one static body of bullet_georep
        "concave": the solver makes one Box3D mesh of its triangles. shapes: a list of SOPs from the mesh builders
        (grid_mesh, wave_mesh, box_mesh, torus_mesh, drum_mesh, cone_mesh), or VEX building other meshes with
        points() and tri(), welded() (a triangle soup) (MESH_FUNCTIONS)."""
        if isinstance(shapes, str):
            return self.polygons(tag, shapes, cd=cd, active=0, note=note, rep="concave", **defaults)
        source = shapes[0]
        if len(shapes) > 1:
            source = create(self.geo, "merge", f"{tag}_meshes")
            for i, sop in enumerate(shapes):
                source.setInput(i, sop)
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
        Box3D's loader keeps only a file's triangles: a Blast drops its other faces, so `pieces` counts triangles
        as Box3D numbers them (its materialIndices). mirror: the names of three toggles (toggle()), each a scale of
        -1 along its axis when on (the mesh shape's scale, in the body's axes); an odd number on reverses the faces,
        as Box3D does for a reflecting scale."""
        read = create(self.geo, "file", f"{tag}_file")
        set_parm(read, "file", path or cached_mesh_file(file_name))
        last = read
        if path is None and _has_non_triangles(file_name):
            blast = create(self.geo, "blast", f"{tag}_triangles")
            blast.setInput(0, last)
            set_parm(blast, "group", "@intrinsic:vertexcount!=3")
            set_parm(blast, "grouptype", 4)  # primitives
            _comment(blast, "Box3D's OBJ loader (samples/mesh_loader.cpp) skips every face but triangles.")
            last = blast
        if pieces:
            split = create(self.geo, "attribwrangle", f"{tag}_pieces")
            split.setInput(0, last)
            set_parm(split, "class", 1)  # primitives
            set_parm(split, "snippet", VEX_FUNCTIONS + f"vector4 rotation = {rotation};\n" + pieces.strip() + "\n")
            last = split
        place = create(self.geo, "attribwrangle", f"{tag}_placed")
        place.setInput(0, last)
        axes = "set(@P.y, @P.z, @P.x)" if z_up else "@P"
        flip, flip_note = "", ""
        if mirror:
            flip = " * set(" + ", ".join(f'chi("../{name}") ? -1 : 1' for name in mirror) + ")"
            flip_note = "// The mesh shape's scale: -1 along each axis whose mirror toggle (Sample tab) is on.\n"
        set_parm(place, "snippet", VEX_FUNCTIONS + f"// LoadTempMesh( \"{file_name}\", scale {num(scale)}, zUp "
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
            _comment(reflected, "An odd number of mirrored axes turns the faces inside out: reversed back, as Box3D "
                                "reverses a mesh shape's triangles when its scale reflects.")
            last = reflected
        if weld > 0.0:
            fuse = create(self.geo, "fuse", f"{tag}_welded")
            fuse.setInput(0, last)
            set_parm(fuse, ["tol3d", "dist"], float(weld))
            last = fuse
        named = create(self.geo, "attribwrangle", f"{tag}_named")
        named.setInput(0, last)
        set_parm(named, "class", 1)  # primitives
        named_pieces = bool(pieces or path)
        set_parm(named, "snippet", f's@body = "{tag}";' if named_pieces else f's@name = "{tag}";')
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

    def ground(self, extent, note="", **defaults):
        """Sample::AddGroundBox( extent ): a static box of half extents (extent, 1, extent) whose top is y = 0."""
        return self.stream("ground", self.box("ground", extent, 1.0, extent),
                           "static_body({0, -1, 0}, identity);", cd=(0.35, 0.36, 0.38),
                           note=note or f"Sample::AddGroundBox( {num(extent)} ): the static ground, its top at y = 0",
                           **defaults)

    def _sample_parms(self, templates):
        """Adds parameters to the Sample tab of the bodies object (made on first use)."""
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
        """Shows the merged bodies; returns the SOP path. Checks every body has a name."""
        null = create(self.geo, "null", "OUT_bodies")
        last = self._explosion(self.merge) if self.explosion else self.merge
        null.setInput(0, far_shift(last, self.offset) if self.offset else last)
        display(null)
        geo = cooked_geometry(null)
        self.count = len(geo.points())
        unnamed = sum(1 for pt in geo.points() if not pt.attribValue("name"))
        if unnamed:
            raise SetupError(f"{null.path()}: {unnamed} bodies have no name (an attribute lost when packing?)")
        return null.path()


def far_shift(source, offset):
    """Bodies.far's move: an Attribute Cast making P 64-bit after `source` and a Python SOP adding `offset` in
    double (hou.Vector3 is double). Returns the Python SOP."""
    parent = source.parent()
    cast = create(parent, "attribcast", "P_64bit")
    cast.setInput(0, source)
    set_parm(cast, "numcasts", 1)
    set_parm(cast, "class1", "point")
    set_parm(cast, "attribs1", "P")
    set_parm(cast, "precision1", "fpreal64")
    shift = create(parent, "python", "far_offset")
    shift.setInput(0, cast)
    set_parm(shift, "python", f"""\
# b3OffsetPos( base, p ): every point moved by the sample's base in double (P is 64-bit, as is hou.Vector3).
geo = hou.pwd().geometry()
offset = hou.Vector3({tuple(offset)!r})
geo.setPointFloatAttribValues("P", [c for pt in geo.points() for c in pt.position() + offset])
""")
    return shift


def _set_type(node, token="poly"):
    """Sets a Sphere or Tube SOP's Primitive Type (poly: Polygon, polymesh: Polygon Mesh)."""
    p = node.parm("type")
    items = list(p.menuItems())
    p.set(items.index(token) if p.parmTemplate().type() == hou.parmTemplateType.Menu else token)


def _comment(node, text):
    """Shows `text` as the node's comment in the network (a shape's Box3D call, where VEX would have a comment)."""
    if text:
        node.setComment(text)
        node.setGenericFlag(hou.nodeFlag.DisplayComment, True)


def box3d_degrees(radians):
    """The angle b3MakeQuatFromAxisAngle( axis, radians ) turns by, in degrees: its half angle through
    b3ComputeCosSin, so not exact (VEX axis_angle)."""
    c, s = cos_sin(0.5 * radians)
    return math.degrees(2.0 * math.atan2(s, c))


# ---------------------------------------------------------------------------
# Finishing a sample
# ---------------------------------------------------------------------------


def motion_locks(names_and_points, constraint_name="motionlock"):
    """Network lines holding each body (name, position) to the world: Sample::LockMotion's motion lock joint,
    its frame the world axes."""
    return [("", p, n, p, constraint_name) for n, p in names_and_points]


def key_parm(node, parm_name, frames):
    """Keyframes [(frame, value)] on node's parameter, each held until the next (constant()): a sample's key held
    down or a setting its Step() changes at a time. Its operation menu goes to Set Always, as Houdini sets it when
    a key is made by hand: at Set Initial the data keeps the first frame's value."""
    parm = node.parm(parm_name) if node is not None else None
    if parm is None:
        raise SetupError(f"{node.path() if node else '?'}: no parameter {parm_name} to key")
    set_menu_token(node, f"parmop_{parm_name}", "always")
    parm.deleteAllKeyframes()
    for frame, value in frames:
        key = hou.Keyframe()
        key.setFrame(frame)
        key.setValue(value)
        key.setExpression("constant()", hou.exprLanguage.Hscript)
        parm.setKeyframe(key)


def step_script(dop, solver_node, vex):
    """A sample's Step() before b3World_Step: a SOP Solver running `vex` over the bodies' points, then the Box3D
    Solver, in a Multiple Solver. The solver takes a changed v / w as an edit and sets the body's velocity before it
    steps."""
    ss = create(dop, "sopsolver", "step_script")
    wrangle = ss.createNode("attribwrangle", "step")
    set_parm(wrangle, "snippet", "// The sample's Step(), before each Box3D step.\n" + vex.strip() + "\n")
    out = next((c for c in ss.children() if c.type().name() == "output"), None)
    if out is None:
        raise SetupError(f"{ss.path()}: no Output SOP inside the SOP Solver")
    wrangle.setInput(0, out.input(0))
    out.setInput(0, wrangle)
    multi = create(dop, "multisolver", "step_then_solve")
    multi.setInput(0, solver_node.inputs()[0])
    multi.setInput(1, ss)
    for node in solver_node.outputs():
        for i, upstream in enumerate(node.inputs()):
            if upstream == solver_node:
                node.setInput(i, multi)
    solver_node.setInput(0, None)
    multi.setInput(2, solver_node)
    return ss


SOLVER_NOTE = ("The solver runs as Box3D's sample app: 60 fps with Substeps 1 and Constraint Iterations 4 (one Box3D "
               "step of 4 substeps a frame), gravity -10, Box3D's contact settings and friction / bounce mixing, "
               "Bounding Box Inertia off.")


def finish(s, bodies, about, ported="", try_="", joints=None, lines=None, solver=None, gravity=GRAVITY,
           note_size=(10, 6), emit=False, statics=(), step=None, keys=None, network_vex=None):
    """The DOP network around the bodies, the solver set as Box3D runs, the frame range and the notes.
    joints: [(relationship type, node name, {parm: value}, constraint_name)] for the network `lines`
    (network_sop's (name_a, pos_a, name_b, pos_b, constraint_name[, orient])). emit: a Box3D Solver SOP with Emit RBDs
    in place of the DOP network, for samples that make bodies again during the run (their `rbdbullet_emit`: Every).
    statics: SOP paths of colliders (height_field) for Static Object DOPs merged in, with Box3D's material.
    step: VEX run over the bodies' points before each Box3D step (step_script), for a sample whose Step() sets
    v, w, force, awake, enabled or dead. keys: {(relationship node name, parm): [(frame, value)]}, keyframes held
    until the next (a key the sample's Step() presses: joint settings are live). network_vex: a primitive wrangle
    after the network's lines, for joint settings as primitive attributes named like the node's parameters (the
    node's Attributes Replace Values on): a setting the sample's Step() changes every step, by @Frame."""
    if emit:
        if lines or step:
            raise SetupError(f"{s.tag}: emit takes no joints or step script")
        return _finish_emit(s, bodies, _note_text(s, about, ported, try_), solver, gravity, note_size)
    path = bodies.finish()
    network, joint_nodes, wanted = None, None, {}
    if lines:
        network = network_sop(f"{s.tag}_network", lines)
        joint_nodes = []
        for type_name, node_name, parms, cname in joints:
            joint_nodes.append((type_name, node_name, parms))
            wanted[cname] = node_name
    network_out = network
    if network and network_vex:
        lines_node = hou.node(network)
        settings = create(lines_node.parent(), "attribwrangle", "joint_settings")
        settings.setInput(0, lines_node)
        set_parm(settings, "class", 1)  # primitives: one per joint
        set_parm(settings, "snippet", network_vex.strip() + "\n")
        display(settings)
        network_out = settings.path()
    if network and bodies.offset:  # the joints' anchors move with the bodies, in double
        shifted = far_shift(hou.node(network_out), bodies.offset)
        display(shifted)
        network_out = shifted.path()
    dop, solver_node, data_names = build_dops(f"{s.tag}_sim", path, joints=joint_nodes, network_path=network_out)
    if network:
        fix_constraint_names(network, data_names, wanted)
    for (node_name, parm_name), frames in (keys or {}).items():
        key_parm(dop.node(node_name), parm_name, frames)
    if statics:
        merge = create(dop, "merge", "with_colliders")
        merge.setInput(0, solver_node.inputs()[0])
        for i, sop_path in enumerate(statics):
            static = create(dop, "staticobject", f"collider{i}")
            set_parm(static, "soppath", sop_path)
            set_parm(static, "friction", BOX3D_MATERIAL["friction"])
            set_parm(static, "bounce", BOX3D_MATERIAL["bounce"])
            merge.setInput(i + 1, static)
        solver_node.setInput(0, merge)
    if step:
        step_script(dop, solver_node, step)
    box3d_world(solver_node, gravity=gravity, **(solver or {}))
    tidy(s.frames, _note_text(s, about, ported, try_), dop, note_size=note_size)
    inner = dop.findStickyNote("how_it_works")  # tidy's note in the DOP network (a sticky note is not a node)
    if inner is not None:
        inner.setText(inner.text() + "\n\n" + SOLVER_NOTE)
        inner.setSize(hou.Vector2(6, 3.5))
    return dop, s.frames


CONTACT_COLOUR_VEX = """\
// One of the solver's contact points (Export Contact Points: the Box3DContacts data, one point per manifold point of
// the last Box3D step): red where it pushed this step, yellow where it is only speculative.
v@Cd = f@impulse > 0 ? {1, 0.1, 0} : {1, 0.85, 0};
"""

CONTACT_LINES_VEX = """\
// A line from each contact point in the direction the contact pushes the piece (against N, which points from the
// piece into what it touches): Normal Length long, or with Scale by Impulse its impulse (N s) times Impulse Scale.
float len = chi("../by_impulse") ? f@impulse * chf("../impulse_scale") : chf("../normal_length");
if (len > 0) {
    int q = addpoint(0, v@P - v@N * len);
    setpointattrib(0, "Cd", q, v@Cd);
    addprim(0, "polyline", @ptnum, q);
}
"""


def contact_points(tag, dop, radius=0.05, normal_length=0.5, by_impulse=False, impulse_scale=1.0):
    """The sample's contact points drawn as it draws them: Export Contact Points on the solver (its Visualization
    tab) and an object `<tag>_contacts` importing the pieces' Box3DContacts data (a DOP Import, Fetch Geometry),
    a ball of `radius` at each point (CONTACT_COLOUR_VEX) and a line (CONTACT_LINES_VEX). The line's settings are
    on the object's Contacts tab."""
    set_parm(dop.node("box3d_solver"), "exportcontacts", 1)
    geo = create(hou.node("/obj"), "geo", f"{tag}_contacts")
    for child in geo.children():
        child.destroy()
    group = geo.parmTemplateGroup()
    group.append(hou.FolderParmTemplate("contacts", "Contacts", [
        hou.FloatParmTemplate("normal_length", "Normal Length", 1, default_value=(normal_length,), min=0.0, max=2.0,
                              help="The length of each point's line, in the direction the contact pushes."),
        hou.ToggleParmTemplate("by_impulse", "Scale by Impulse", default_value=by_impulse,
                               help="Make each line its point's impulse long instead (N s, times Impulse Scale)."),
        hou.FloatParmTemplate("impulse_scale", "Impulse Scale", 1, default_value=(impulse_scale,), min=0.0,
                              max=10.0, help="Metres of line per N s of impulse, with Scale by Impulse.")]))
    geo.setParmTemplateGroup(group)
    fetch = create(geo, "dopimport", "contact_points")
    set_parm(fetch, "doppath", dop.path())
    set_parm(fetch, "objpattern", "pieces")
    set_menu_token(fetch, "importstyle", "fetch")  # Fetch Geometry: the data itself, not the object's geometry
    set_parm(fetch, "geodatapath", "Box3DContacts")
    for toggle in ("pack", "adddopobjectpath", "doposxform", "dogeoxform", "keepworldspacepos"):
        set_parm(fetch, toggle, 0)
    colour = create(geo, "attribwrangle", "colour")
    colour.setInput(0, fetch)
    set_parm(colour, "snippet", CONTACT_COLOUR_VEX)
    lines = create(geo, "attribwrangle", "lines")
    lines.setInput(0, colour)
    set_parm(lines, "snippet", CONTACT_LINES_VEX)
    ball = create(geo, "sphere", "ball")
    ball.parmTuple("rad").set((radius, radius, radius))
    balls = create(geo, "copytopoints", "balls")
    balls.setInput(0, ball)
    balls.setInput(1, colour)
    both = create(geo, "merge", "balls_and_lines")
    both.setInput(0, balls)
    both.setInput(1, lines)
    display(both)
    geo.layoutChildren()
    return geo


def _note_text(s, about, ported, try_):
    text = f"{s.name.upper()}\nBox3D sample {s.category} / {s.name} (extern/box3d/samples/{s.source})\n\n" \
           f"{about.strip()}"
    if ported:
        text += f"\n\nPort: {ported.strip()}"
    if try_:
        text += f"\n\nTry: {try_.strip()}"
    return text


def _finish_emit(s, bodies, text, solver, gravity, note_size):
    """finish with emit: the bodies into a Box3D Solver SOP with Emit RBDs on. Each frame it adds the bodies whose
    `rbdbullet_emit` is 1 again as new ones (renamed `<name>_<frame * 100>`); those at 0 are made once, on the first
    frame. Returns (the solver SOP, frames)."""
    path = bodies.finish()
    sim = create(hou.node("/obj"), "geo", f"{s.tag}_sim")
    for child in sim.children():
        child.destroy()
    source = create(sim, "object_merge", "bodies")
    set_parm(source, "objpath1", path)
    sop = create(sim, "box3d_solver", "box3d_solver")
    sop.setInput(0, source)
    set_parm(sop, "useemission", 1)
    set_parm(sop, "useground", 0)  # the sample's own ground body, if it has one
    box3d_world(sop, gravity=gravity, **(solver or {}))
    out = create(sim, "null", "OUT")
    out.setInput(0, sop)
    display(out)
    tidy(s.frames, text, sim, note_size=note_size, shown=[sim])
    inner = sim.findStickyNote("how_it_works")
    if inner is not None:
        inner.setText("The Box3D Solver SOP simulates the bodies from the bodies object, with Emit RBDs on (Solver "
                      "tab): every frame it adds the bodies whose rbdbullet_emit is 1 again, as new bodies, which is "
                      "how this scene fires more of them during the run. Bodies at 0 are made once.\n\n" + SOLVER_NOTE)
        inner.setSize(hou.Vector2(6, 3.5))
    return sop, s.frames


class XorShift:
    """The samples' random numbers (shared/utils.h's RandomFloatRange, mesh_drop.c's own copy): XorShift32 from a
    seed. Every Sample's constructor sets the global one to RAND_SEED, 12345."""

    def __init__(self, seed=12345):
        self.state = seed

    def float(self, lo, hi):
        x = self.state
        x ^= (x << 13) & 0xFFFFFFFF
        x ^= x >> 17
        x ^= (x << 5) & 0xFFFFFFFF
        self.state = x
        return (hi - lo) * ((x % 32768) / 32767.0) + lo

    def int_range(self, lo, hi):
        """RandomIntRange( lo, hi ): lo to hi, both included."""
        x = self.state
        x ^= (x << 13) & 0xFFFFFFFF
        x ^= x >> 17
        x ^= (x << 5) & 0xFFFFFFFF
        self.state = x
        return lo + (x % 32768) % (hi - lo + 1)

    def vec3(self, lo, hi):
        """RandomVec3( lo, hi ), or RandomVec3Uniform when lo and hi are numbers."""
        lo3 = lo if isinstance(lo, (tuple, list)) else (lo, lo, lo)
        hi3 = hi if isinstance(hi, (tuple, list)) else (hi, hi, hi)
        return tuple(self.float(a, b) for a, b in zip(lo3, hi3))

    def quat(self):
        """RandomQuat(): Shoemake's uniform rotation, its angles through b3ComputeCosSin. As (x, y, z, w)."""
        pi = f32(3.14159265359)  # B3_PI
        u1 = self.float(0.0, 1.0)
        u2 = self.float(0.0, 2.0 * pi)
        u3 = self.float(0.0, 2.0 * pi)
        a, b = math.sqrt(1.0 - u1), math.sqrt(u1)
        c2, s2 = cos_sin(u2)
        c3, s3 = cos_sin(u3)
        return (a * s2, a * c2, b * s3, b * c3)


def wind_step(speed, frames, lag, about):
    """A step script (finish(step=...)) writing `wind` on every point as Wind's and Chains' Step() make it: speed
    (a VEX expression) along x times its direction plus m_noise, which starts at 0 and each step moves 0.05 of the way
    to a new RandomVec3( -0.3, 0.3 ) of the samples' generator (VEX_FUNCTIONS' random_vec3, run from the first call
    each frame).
    lag: the step that makes frame F takes Step() call F - lag; before call 1 there is no wind. frames: the noise
    stops changing after that many calls. about: the VEX comment heading it."""
    return f"""{about.strip()}
{VEX_FUNCTIONS}
// m_noise before this Step() call: 0 before the first, then each call moves it 0.05 of the way (b3Lerp) to a new
// RandomVec3( -0.3, 0.3 ) of Box3D's random numbers, from RAND_SEED.
float speed = {speed};
vector direction = speed == 0.0 ? {{0, 0, 0}} : set(sign(speed), 0, 0);
int call = int(rint(@Frame)) - {lag}, seed = 12345;
vector noise = 0;
for (int i = 1; i < min(call, {frames}); ++i)
    noise = (1.0 - 0.05) * noise + 0.05 * random_vec3(seed, {{-0.3, -0.3, -0.3}}, {{0.3, 0.3, 0.3}});
v@wind = call < 1 ? {{0, 0, 0}} : abs(speed) * (direction + noise);
"""


def random_vec3(count, lo, hi, seed=12345):
    """The first `count` RandomVec3( lo, hi ) of the samples' generator."""
    rng = XorShift(seed)
    return [rng.vec3(lo, hi) for _ in range(count)]


def f32(x):
    """x rounded to a 32-bit float, as Box3D's computations hold it."""
    return struct.unpack("f", struct.pack("f", x))[0]


def cos_sin(radians):
    """b3ComputeCosSin( radians ) as (cos, sin): the VEX `cossin` above, for hulls whose points the builder lists."""
    x = radians - 2.0 * math.pi * round(radians / (2.0 * math.pi))
    pi2 = math.pi * math.pi
    if x < -0.5 * math.pi:
        y = x + math.pi
        c = -(pi2 - 4.0 * y * y) / (pi2 + y * y)
    elif x > 0.5 * math.pi:
        y = x - math.pi
        c = -(pi2 - 4.0 * y * y) / (pi2 + y * y)
    else:
        c = (pi2 - 4.0 * x * x) / (pi2 + x * x)
    if x < 0.0:
        y = x + math.pi
        s = -16.0 * y * (math.pi - y) / (5.0 * pi2 - 4.0 * y * (math.pi - y))
    else:
        s = 16.0 * x * (math.pi - x) / (5.0 * pi2 - 4.0 * x * (math.pi - x))
    m = math.hypot(s, c)
    return (c / m, s / m) if m > 0.0 else (0.0, 0.0)


def rock_points(radius):
    """b3CreateRock( radius )'s 10 points (src/hull.c): a Fibonacci lattice, its turns at b3ComputeCosSin, in float."""
    phi = f32((1.0 + f32(math.sqrt(5.0))) / 2.0)
    dc, ds = (f32(x) for x in cos_sin(f32(f32(2.0 * f32(math.pi)) / phi)))
    c, sn = 1.0, 0.0
    points = []
    for i in range(10):
        z = f32(1.0 - f32((2.0 * i + 1.0) / 10))
        rxy = f32(math.sqrt(f32(1.0 - f32(z * z))))
        points.append((f32(f32(radius * rxy) * c), f32(f32(radius * rxy) * sn), f32(radius * z)))
        c, sn = f32(f32(dc * c) - f32(ds * sn)), f32(f32(ds * c) + f32(dc * sn))
    return points


def complex_hull_points(radius):
    """b3CreateComplexHull( radius )'s 32 points (src/hull.c): directions from a fixed LCG (seed 42)."""
    state = 42
    points = []
    for _ in range(32):
        while True:
            p = []
            for _ in range(3):
                state = (state * 2147001325 + 715136305) & 0xFFFFFFFF
                p.append((state & 0xFFFF) / 65535.0 - 0.5)
            length_squared = sum(c * c for c in p)
            if length_squared <= 0.25:
                break
        length = math.sqrt(length_squared)
        points.append(tuple(f32(radius * c / length) for c in p))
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
    """A Box3D height field (b3CreateGrid( rows, columns, scale ) and the like) as a HeightField SOP in its own
    geometry object, for finish(statics=...): samples `scale.x` apart (scale.z must match: a height field's voxels
    are square) with sample (0, 0) at `origin`, the static body's position, as Box3D puts the field's corner at its
    body. heights: VEX setting @height from the sample's position (@P), times scale.y; none for a flat field."""
    if abs(scale[0] - scale[2]) > 1e-9:
        raise SetupError(f"{tag}: a height field's x and z spacing must match ({scale})")
    geo = create(hou.node("/obj"), "geo", f"{tag}_heightfield")
    for child in geo.children():
        child.destroy()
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
    out = create(geo, "null", "OUT_heightfield")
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

