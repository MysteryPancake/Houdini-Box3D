"""Box3D's Ghost samples (samples/sample_ghost.cpp): Conveyor Circuit."""

import math

import hou

from .common import Bodies, XorShift, cache_geometry, cos_sin, finish, sample

SOURCE = "sample_ghost.cpp"
B3_PI = 3.14159265359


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


def random_quat(rng):
    """RandomQuat (shared/utils.h): Shoemake's method with b3ComputeCosSin."""
    u1 = rng.float(0.0, 1.0)
    u2 = rng.float(0.0, 2.0 * B3_PI)
    u3 = rng.float(0.0, 2.0 * B3_PI)
    c2, s2 = cos_sin(u2)
    c3, s3 = cos_sin(u3)
    a, b = math.sqrt(1.0 - u1), math.sqrt(u1)
    return (a * s2, a * c2, b * s3, b * c3)


@sample("Ghost", "Conveyor Circuit", SOURCE, frames=2400)
def conveyor_circuit(s):
    track = ConveyorCircuitTrack()
    geo, tri_count, material_count = conveyor_circuit_geometry(track)
    path = cache_geometry("conveyor_circuit.bgeo.sc", geo)
    b = Bodies(s.tag, {"tangentvelocity": (0.0, 0.0, 0.0), "enablesleep": 1, "rbdbullet_emit": 0})
    b.ground(30.0)
    b.mesh_file("circuit", "", path=path, friction=0.2)
    # SpawnBody every 15 steps up to 120 bodies: box, capsule, sphere, cylinder in turn, each at GetSpawnPosition
    # (3 m along the loop, 1.2 above it, a random lateral offset) with RandomQuat, from the samples' generator.
    rng = XorShift()
    spawn = track.centre(3.0)
    kinds = {"boxes": [], "capsules": [], "spheres": [], "cylinders": []}
    order = ["boxes", "capsules", "spheres", "cylinders"]
    for i in range(120):
        lateral = rng.float(-0.6, 0.6)
        q = random_quat(rng)
        p = (spawn[0], spawn[1] + 1.2, spawn[2] + lateral)
        kinds[order[i % 4]].append((15 * (i + 1) + 1, p, q))
    shapes = {"boxes": b.box("boxes", 0.4, 0.15, 0.25), "capsules": b.capsule("capsules", 0.3, 0.15),
              "spheres": b.sphere("spheres", 0.25), "cylinders": b.cylinder("cylinders", 0.4, 0.25, -0.2, 16)}
    colours = {"boxes": (0.9, 0.6, 0.2), "capsules": (0.3, 0.7, 0.9), "spheres": (0.8, 0.3, 0.4),
               "cylinders": (0.5, 0.8, 0.4)}
    for kind, spawns in kinds.items():
        frames = ", ".join(str(f) for f, _, _ in spawns)
        points = ", ".join("{%r, %r, %r}" % p for _, p, _ in spawns)
        quats = ", ".join("{%r, %r, %r, %r}" % q for _, _, q in spawns)
        turn = "along_x(q[i])" if kind == "capsules" else "q[i]"
        b.stream(kind, shapes[kind], f"""\
// Each body appears on its spawn frame, where Emit RBDs makes it (rbdbullet_emit 1).
int frames[] = array({frames});
vector p[] = array({points});
vector4 q[] = array({quats});
foreach (int i; int f; frames)
    if (int(@Frame) == f) body(p[i], {turn});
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
