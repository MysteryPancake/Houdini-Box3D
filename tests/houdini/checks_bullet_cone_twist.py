"""Box3D against RBD Bullet Solver on Cone Twist: which end is its goal, its Rest Length and its motors."""

import math

import hou
from b3dtest import (append_sop, close, create, display, finish, new_dopnet, new_geo, packed_boxes, packed_object,
                     packed_positions, packed_transform, Result, set_parm, SetupError, solver_for, step)
from checks_bullet_common import CENTRES, joint_run, KINDS, rotation_angle, SHARED
from checks_constraints import hanging_pair
from checks_sop_common import PORTED, sop_joints


CONE_TWIST_LINE = {"constraint_type": "all"}  # Bullet makes a Cone Twist joint only for rotation or all
# Bullet keeps a Cone Twist's anchors Rest Length apart (default 1); no contact between the pair.
CONE_TWIST_NO_REST = {"restlength": 0.0, "disablecollisions": 1}


def test_bullet_cone_twist_goal():
    """A piece spinning on a SideFX Cone Twist, both anchors at one point: the hanging piece spinning about y, once not
    turned and once turned 45 degrees about z, how far it turns in 2 s in Box3D and in Bullet. Which end is the goal
    is bullet_cone_twist_goal_frames: with the frames the same at both ends these scenes cannot say. The line's
    `constraint_type` is `all` (Bullet makes no Cone Twist joint for a line without one), Rest Length 0
    (bullet_cone_twist_rest_length), collisions off, Max Twist 180 (the node's default 0 locks the twist: the two
    then spin the same to about frame 24 and apart after it). INFO when Bullet's piece fell freely (centres over 10
    apart: its joint did not hold, so there is nothing to compare), else turns within 15 degrees."""
    results = []
    for label, rotate in (("not turned", (0.0, 0.0, 0.0)), ("turned 45 deg about z", (0.0, 0.0, 45.0))):
        d = {kind: joint_run("cone_goal", kind, "conetwistconrel", CONE_TWIST_LINE, rotate, SHARED, (0.0, 3.0, 0.0),
                             conrel_parms=dict(CONE_TWIST_NO_REST, max_twist=180.0))
             for kind in KINDS}
        held = d["bullet"][0] < 10.0
        ok = abs(d["box3d"][1] - d["bullet"][1]) < 15.0 and close(d["box3d"][0], d["bullet"][0], 0.15)
        status = Result.INFO if not held else (Result.PASS if ok else Result.FAIL)
        results.append(Result("bullet_cone_twist_goal", status,
                              f"Cone Twist at (0.25, 3, 0), Max Twist 180, hanging piece {label} and spinning 3 rad/s about y: "
                              f"Box3D distance {d['box3d'][0]:.3f}, turned {d['box3d'][1]:.0f} deg; Bullet distance "
                              f"{d['bullet'][0]:.3f}, turned {d['bullet'][1]:.0f} deg"
                              + ("" if held else " (Bullet's piece fell freely)")))
    return results


APART = ((0.0, 3.5, 0.0), (0.5, 2.5, 0.0))  # the fixed piece's bottom face and the hanging piece's top face


def test_bullet_cone_twist_goal_apart():
    """A piece spinning on a SideFX Cone Twist with the two anchors apart (the bottom of the fixed piece and the top of the
    hanging one) and Rest Length 0, so the joint has to bring the anchors together: the hanging piece not turned and then
    turned 45 degrees about z, spinning about y, distance and turn after 2 s in both solvers. The line's
    `constraint_type` is `all`, collisions off. A report (INFO), not a check: each solver closes the 1.12 gap with a large jerk (by frame
    6 the piece has turned 47 degrees about z one way in Box3D and 117 the other way in Bullet) and they differ from the
    first frames, with Max Twist 0 or 180, so the two cannot be compared (INFO too when Bullet's piece fell freely)."""
    results = []
    for label, rotate in (("not turned", (0.0, 0.0, 0.0)), ("turned 45 deg about z", (0.0, 0.0, 45.0))):
        d = {kind: joint_run("cone_goal_apart", kind, "conetwistconrel", CONE_TWIST_LINE, rotate, APART, (0.0, 3.0, 0.0),
                             conrel_parms=CONE_TWIST_NO_REST)
             for kind in KINDS}
        held = d["bullet"][0] < 10.0
        results.append(Result("bullet_cone_twist_goal_apart", Result.INFO,
                              f"Cone Twist between (0, 3.5, 0) and (0.5, 2.5, 0), hanging piece {label} and spinning "
                              f"3 rad/s about y: Box3D distance {d['box3d'][0]:.3f}, turned {d['box3d'][1]:.0f} deg; "
                              f"Bullet distance {d['bullet'][0]:.3f}, turned {d['bullet'][1]:.0f} deg"
                              + ("" if held else " (Bullet's piece fell freely)")))
    return results


def test_bullet_cone_twist_rest_length():
    """A SideFX Cone Twist at its default Rest Length of 1, against RBD Bullet Solver: the hanging piece of the goal
    tests, not turned and not spinning, with its anchors apart (APART, 1.12 apart) and at one point between the pieces
    (SHARED). Bullet keeps the anchors the Rest Length apart, as it does a Hard joint's: distances after 2 s within 0.1.
    Anchors at one point are INFO: Bullet opens that gap as the piece sags (not at all while a motor holds the joint),
    and the plugin keeps such anchors together (docs/agents/joints-sidefx.md)."""
    results = []
    for label, anchors in (("anchors 1.12 apart", APART), ("anchors at one point", SHARED)):
        d = {kind: joint_run(f"cone_rest_{len(results)}", kind, "conetwistconrel", CONE_TWIST_LINE, (0.0, 0.0, 0.0),
                             anchors, (0.0, 0.0, 0.0)) for kind in KINDS}
        ok = close(d["box3d"][0], d["bullet"][0], 0.1)
        status = Result.INFO if anchors is SHARED else (Result.PASS if ok else Result.FAIL)
        results.append(Result("bullet_cone_twist_rest_length", status,
                              f"Cone Twist, Rest Length 1, {label}: centre distance after 2 s Box3D {d['box3d'][0]:.3f}, "
                              f"Bullet {d['bullet'][0]:.3f} (start 2.06)"))
    return results


def turn_vector(r):
    """The turn of a row-vector rotation matrix `r` as axis * angle (degrees), so its sign is seen."""
    angle = rotation_angle([[1, 0, 0], [0, 1, 0], [0, 0, 1]], r)
    axis = (r[1][2] - r[2][1], r[2][0] - r[0][2], r[0][1] - r[1][0])
    length = math.sqrt(sum(c * c for c in axis))
    return tuple(0.0 for _ in axis) if length < 1e-9 else tuple(c / length * angle for c in axis)


def cone_frames_run(tag, kind, conrel_parms, anchors=SHARED, frames=48, spin=(0.0, 0.0, 0.0), world_end=None):
    """The hanging piece of the Cone Twist goal tests (not turned at the start): how it has turned since frame 1 after
    `frames`, as axis * angle (turn_vector)."""
    fixed = {"active": 0, "w": (0.0, 0.0, 0.0)}
    hang = {"active": 1, "w": tuple(spin)}
    pieces = [{"size": (1, 1, 1), "center": CENTRES[0], "attrs": fixed},
              {"size": (1, 1, 1), "center": CENTRES[1], "attrs": hang}]
    def unname(path):
        # the line's end `world_end` (0 or 1) gets no object name: an anchor fixed in the world, the hanging piece the
        # other end (the one with a name)
        if world_end is None:
            return path

        def clear(node):
            set_parm(node, ["class"], "point")
            set_parm(node, ["snippet"], 'string hang = point(0, "name", 1); '
                                        f's@name = (@ptnum == {world_end}) ? "" : hang;')

        return append_sop(path, "attribwrangle", clear)

    dop, names = hanging_pair(f"{tag}_{kind}", None, line_attrs=CONE_TWIST_LINE, conrels=[("conetwistconrel", conrel_parms)],
                              solver_kind=kind, pieces=pieces, anchors=anchors, keep_velocity=True, network_edit=unname,
                              kind=PORTED)
    track = step(dop, frames, lambda sim, f: (packed_transform(sim, "pieces", names[1]), packed_positions(sim, "pieces")[names[1]]))
    return turn_vector(track[frames][0]), tuple(track[frames][1])


def test_bullet_cone_twist_goal_frames():
    """Which end of a SideFX Cone Twist is its goal, from the frames. The two ends differ only in the frame their axes
    give, so one end's frame is turned and the limits (Max Twist, Max Out, Max Up) are all 0 and Allow Initial Violation
    of Limits is off: the piece's turn relative to the other is locked to what the frames make it. The hanging piece, not
    turned at the start, ends turned 60 degrees about x one way when the goal's frame is the one turned (goal_up_axis 60
    degrees about the twist axis), the other way when the constrained end's is (constrained_up_axis), and not at all
    when both are or neither is: the signed turn after 1 s in both solvers, Box3D's within 10 degrees of Bullet's. Bullet
    takes point 0 as the constrained end and point 1 as the goal (SIM_BulletState, SIM_BulletConstraint in the HDK).
    With Allow Initial Violation of Limits on (Houdini's default, INFO) Bullet leaves the piece where it is, which the
    plugin does not read (docs/agents/status-areas.md)."""
    up = (0.0, math.cos(math.radians(60.0)), math.sin(math.radians(60.0)))
    locked = dict(CONE_TWIST_NO_REST, max_twist=0.0, max_out_rotation=0.0, max_up_rotation=0.0, computeinitialerror=0)
    cases = [("goal frame turned", dict(locked, goal_up_axis=up), Result.PASS),
             ("constrained frame turned", dict(locked, constrained_up_axis=up), Result.PASS),
             ("both turned", dict(locked, goal_up_axis=up, constrained_up_axis=up), Result.PASS),
             ("neither turned (control)", dict(locked), Result.PASS),
             ("goal frame turned, Allow Initial Violation of Limits on", dict(locked, computeinitialerror=1, goal_up_axis=up),
              Result.INFO)]
    results = []
    fmt = lambda v: "(" + ", ".join(f"{c:+.1f}" for c in v) + ")"  # noqa: E731
    for i, (label, parms, kind_of_result) in enumerate(cases):
        got = {kind: cone_frames_run(f"cone_frames_{i}", kind, parms) for kind in KINDS}
        worst = max(abs(a - b) for a, b in zip(got["box3d"][0], got["bullet"][0]))
        status = Result.INFO if kind_of_result == Result.INFO else (Result.PASS if worst < 10.0 else Result.FAIL)
        results.append(Result("bullet_cone_twist_goal_frames", status,
                              f"{label}: turn after 1 s (degrees about x, y, z) Box3D {fmt(got['box3d'][0])}, Bullet "
                              f"{fmt(got['bullet'][0])}"))
    return results


def test_bullet_cone_twist_goal_world():
    """Which end of a SideFX Cone Twist is its goal when one end is an anchor fixed in the world (a point with no object
    name), the locked frames of bullet_cone_twist_goal_frames. Bullet keeps the object as its first body whichever point
    it is on, so the constrained axes are the object's and the goal axes the world's, also when the world is point 0.
    The hanging piece, with the world as point 1 and as point 0, goal frame turned and then constrained frame turned
    (60 degrees about the twist axis): the signed turn after 1 s in both solvers, Box3D's within 10 degrees of Bullet's
    in all four cases. Then Rest Length 1 with the world's anchor above the piece's, as point 0 and as point 1, the
    piece's position after 2 s within 0.1 of Bullet's. The piece hangs without turning, so this says the gap is
    held, not which frame the shift is fixed in (Bullet shifts its first body's anchor, the piece's; the core test in
    tests/core_sidefx.cpp checks `offsetOnB`)."""
    up = (0.0, math.cos(math.radians(60.0)), math.sin(math.radians(60.0)))
    locked = dict(CONE_TWIST_NO_REST, max_twist=0.0, max_out_rotation=0.0, max_up_rotation=0.0, computeinitialerror=0)
    results = []
    fmt = lambda v: "(" + ", ".join(f"{c:+.1f}" for c in v) + ")"  # noqa: E731
    for world_end in (1, 0):
        for label, parms in (("goal frame turned", dict(locked, goal_up_axis=up)),
                             ("constrained frame turned", dict(locked, constrained_up_axis=up))):
            got = {kind: cone_frames_run(f"cone_world_{world_end}_{label[:4]}", kind, parms, world_end=world_end)
                   for kind in KINDS}
            worst = max(abs(a - b) for a, b in zip(got["box3d"][0], got["bullet"][0]))
            results.append(Result("bullet_cone_twist_goal_world", Result.PASS if worst < 10.0 else Result.FAIL,
                                  f"world anchor is point {world_end}, {label}: turn after 1 s (degrees about x, y, z) "
                                  f"Box3D {fmt(got['box3d'][0])}, Bullet {fmt(got['bullet'][0])}"))
    for world_end in (0, 1):
        anchors = APART if world_end == 0 else (APART[1], APART[0])  # the world's anchor is the fixed piece's bottom face
        got = {kind: cone_frames_run(f"cone_world_rest_{world_end}", kind,
                                     {"restlength": 1.0, "disablecollisions": 1}, anchors, 48, world_end=world_end)
               for kind in KINDS}
        off = max(abs(a - b) for a, b in zip(got["box3d"][1], got["bullet"][1]))
        results.append(Result("bullet_cone_twist_goal_world", Result.PASS if off < 0.1 else Result.FAIL,
                              f"world anchor is point {world_end}, Rest Length 1: piece after 2 s at {fmt(got['box3d'][1])} "
                              f"in Box3D, {fmt(got['bullet'][1])} in Bullet"))
    return results


def cone_twist_motor_run(tag, kind, line, frames, gravity=False, anchor=(1.0, 2.0, 0.0), limits=(120.0, 120.0, 120.0),
                         mirror=(), conrel_parms=None, world_end=None):
    """A 1 m box turning about `anchor` on a SideFX Cone Twist (constraint_type all, collisions off, `limits` the Max
    Twist, Max Out and Max Up in degrees) to a fixed box, its motor set by the line's attributes `line` (a 4-tuple is a
    quaternion); `mirror` the pieces (0 the fixed one, 1 the turning one) whose packed transform is mirrored in x;
    `world_end` 0: the line's first point has no object name (an anchor fixed in the world) and the fixed piece takes
    no part: the box's turn since frame 1 as a quaternion (x, y, z, w with w >= 0), per frame in `frames`."""
    pieces = [{"size": (1, 1, 1), "center": (0, 2, 0), "attrs": {"active": 0}},
              {"size": (1, 1, 1), "center": (1, 2, 0), "attrs": {"active": 1}}]
    path, names = packed_boxes(f"{tag}_{kind}_pieces", pieces)
    if mirror:
        # `name` is a point attribute: read it through the primitive's point.
        tests = " || ".join(f'nm == "{names[i]}"' for i in mirror)

        def flip(node):
            set_parm(node, ["class"], "primitive")
            set_parm(node, ["snippet"], 'string nm = point(0, "name", primpoint(0, @primnum, 0)); '
                                        f"if ({tests}) setprimintrinsic(0, \"transform\", @primnum, "
                                        "set(-1, 0, 0, 0, 1, 0, 0, 0, 1) * matrix3(primintrinsic(0, \"transform\", @primnum)));")

        path = append_sop(path, "attribwrangle", flip)
        flipped = sorted(pr.points()[0].attribValue("name") for pr in hou.node(path).geometry().prims()
                         if hou.Matrix3(pr.intrinsicValue("transform")).determinant() < 0.0)
        if flipped != sorted(names[i] for i in mirror):
            raise SetupError(f"{path}: mirrored pieces {flipped}, expected {[names[i] for i in mirror]}")
    settings = dict({"max_twist": limits[0], "max_out_rotation": limits[1], "max_up_rotation": limits[2],
                     "disablecollisions": 1}, **(conrel_parms or {}))
    geo = new_geo(f"{tag}_{kind}_network")
    wr = create(geo, "attribwrangle", "network")
    set_parm(wr, ["class"], 0)
    code = ["int a = addpoint(0, set(%r, %r, %r));\nint b = addpoint(0, set(%r, %r, %r));" % (anchor + anchor),
            f'addpointattrib(0, "name", "");\nsetpointattrib(0, "name", a, "{"" if world_end == 0 else names[0]}"); '
            f'setpointattrib(0, "name", b, "{names[1]}");',
            'int pr = addprim(0, "polyline", a, b);',
            'addprimattrib(0, "constraint_name", "");\nsetprimattrib(0, "constraint_name", pr, "ConeTwist");',
            'addprimattrib(0, "constraint_type", "");\nsetprimattrib(0, "constraint_type", pr, "all");']
    for attr, value in line.items():
        if isinstance(value, tuple):
            # (a vector4 variable: set() of four floats is ambiguous for setprimattrib)
            code.append('{ vector4 q = set(%r, %r, %r, %r);\naddprimattrib(0, "%s", {0, 0, 0, 0});\n'
                        'setprimattrib(0, "%s", pr, q); }' % (value + (attr, attr)))
        elif isinstance(value, int):
            code.append(f'addprimattrib(0, "{attr}", 0); setprimattrib(0, "{attr}", pr, {value});')
        else:
            code.append(f'addprimattrib(0, "{attr}", 0.0); setprimattrib(0, "{attr}", pr, {value!r});')
    set_parm(wr, ["snippet"], "\n".join(code))
    display(wr)
    down = (0.0, -9.80665 if gravity else 0.0, 0.0)
    if kind == "box3d" and PORTED == "sop":
        dop = sop_joints(f"{tag}_{kind}", path, wr.path(), [("conetwistconrel", settings)],
                         dict(line, constraint_type="all"), gravity=down)
    else:
        dop = new_dopnet(f"{tag}_{kind}")
        obj = packed_object(dop, "pieces", path)
        conetwist = create(dop, "conetwistconrel", "conetwist")
        for parm, value in settings.items():
            set_parm(conetwist, [parm], value)
        net = create(dop, "constraintnetwork", "constraint_network")
        net.setInput(0, obj)
        net.setInput(1, conetwist)
        set_parm(net, ["soppath"], wr.path())
        if kind == "box3d":
            last = solver_for(kind, dop, net, gravity=down)
        else:
            last = create(dop, "bulletrbdsolver", "bullet_solver")
            last.setInput(0, net)
            if gravity:
                grav = create(dop, "gravity", "gravity")
                grav.setInput(0, last)
                last = grav
        finish(dop, last)

    def sample(sim, f):
        geo = sim.findObject("pieces").geometry()
        pt = next(p for p in geo.points() if p.attribValue("name") == names[1])
        return hou.Quaternion(pt.attribValue("orient"))

    track = step(dop, max(frames), sample)
    out = {}
    for f in frames:
        d = track[f] * track[1].conjugate()
        out[f] = d if d[3] >= 0.0 else hou.Quaternion(-d[0], -d[1], -d[2], -d[3])
    return out


def test_bullet_cone_twist_motor():
    """A SideFX Cone Twist's motor, set by line attributes as the Crowd Solver sets a ragdoll's, against RBD Bullet
    Solver (docs/agents/cone-twist-motor.md): a box turning about its centre, no gravity, to a fixed target (30 degrees
    about the up axis, Correction Time 0.8: the node's 0.2 times the line's 4), to a moving one (from 45 degrees about
    the twist axis to 30, Correction Time 0.2) and to one moving away (twist from 30 to 15 degrees: Bullet still lands
    on it), and a pendulum under gravity (hinged at a box edge) held by a Target Current Pose motor of Max Impulse 0.06
    (Bullet's holds from about 0.05; 0.02 does not). Turns within 1 degree of Bullet's on frames 2, 3, 5 and 9 (the
    pendulum: frames 5 to 13, both held within 5 degrees or both not)."""
    def turn(deg, axis):
        h = math.radians(deg) / 2.0
        v = [0.0, 0.0, 0.0]
        v[axis] = math.sin(h)
        return tuple(v) + (math.cos(h),)

    def angle_between(a, b):
        d = a * b.conjugate()
        return math.degrees(2.0 * math.acos(min(1.0, abs(d[3]))))

    base = {"motor_enabled": 1, "motor_hastargetprev": 1, "motor_maximpulse": 1e6, "motor_cfm": 0.0}
    cases = [("fixed", dict(base, motor_target=turn(30, 2), motor_targetprev=turn(30, 2), motor_erp=4.0)),
             ("moving", dict(base, motor_target=turn(30, 0), motor_targetprev=turn(45, 0), motor_erp=1.0)),
             ("away", dict(base, motor_target=turn(15, 0), motor_targetprev=turn(30, 0), motor_erp=1.0))]
    frames = (2, 3, 5, 9)
    rows, problems = [], []
    for name, line in cases:
        runs = {kind: cone_twist_motor_run(f"ct_motor_{name}", kind, line, frames) for kind in KINDS}
        worst = max(angle_between(runs["box3d"][f], runs["bullet"][f]) for f in frames)
        rows.append(f"{name}: within {worst:.2f} deg (frame 9 Box3D "
                    f"{math.degrees(2 * math.acos(min(1.0, runs['box3d'][9][3]))):.1f}, Bullet "
                    f"{math.degrees(2 * math.acos(min(1.0, runs['bullet'][9][3]))):.1f})")
        if worst > 1.0:
            problems.append(f"{name}: {worst:.2f} deg from Bullet's")
    hold = {"motor_enabled": 1, "motor_targetcurrentpose": 1, "motor_erp": 0.0, "motor_cfm": 0.01}
    for impulse in (0.02, 0.06):
        runs = {kind: cone_twist_motor_run(f"ct_motor_hold{int(impulse * 100)}", kind,
                                           dict(hold, motor_maximpulse=impulse), (5, 9, 13), gravity=True,
                                           anchor=(0.5, 2.0, 0.0)) for kind in KINDS}
        swung = {kind: math.degrees(2 * math.acos(min(1.0, runs[kind][13][3]))) for kind in KINDS}
        rows.append(f"pendulum held by Max Impulse {impulse}: frame 13 Box3D {swung['box3d']:.1f} deg, Bullet "
                    f"{swung['bullet']:.1f}")
        if (swung["box3d"] < 5.0) != (swung["bullet"] < 5.0):
            problems.append(f"Max Impulse {impulse}: Box3D swung {swung['box3d']:.1f} deg, Bullet {swung['bullet']:.1f}")
    return [Result("bullet_cone_twist_motor", Result.FAIL if problems else Result.PASS,
                   "; ".join(rows) + (f"; PROBLEMS: {'; '.join(problems)}" if problems else ""))]


def cone_turn(deg, axis):
    """A turn of `deg` degrees about `axis` (a unit 3-tuple) as an (x, y, z, w) quaternion."""
    h = math.radians(deg) / 2.0
    return tuple(math.sin(h) * a for a in axis) + (math.cos(h),)


def quat_degrees(q):
    """How far a unit hou.Quaternion turns, in degrees."""
    return math.degrees(2.0 * math.acos(min(1.0, abs(q[3]))))


def test_bullet_cone_twist_motor_clamp():
    """A SideFX Cone Twist motor whose fixed target lies past the joint's limits, against RBD Bullet Solver: Bullet's
    help says the target is clamped to them (the twist to Max Twist, a swing to the Max Out / Max Up ellipse), as the
    plugin does (docs/agents/cone-twist-motor.md). A box turning about its centre, no gravity, Correction Time 0.8, to
    60 degrees about the twist axis with Max Twist 30, about the up axis with Max Up 30, and about (0, 1, 1) with Max
    Out 20 and Max Up 40 (the ellipse). Turns within 2 degrees of Bullet's on frames 3, 9 and 24."""
    base = {"motor_enabled": 1, "motor_hastargetprev": 1, "motor_maximpulse": 1e6, "motor_cfm": 0.0, "motor_erp": 4.0}
    diag = (0.0, math.sqrt(0.5), math.sqrt(0.5))
    cases = [("twist 60, Max Twist 30", (1.0, 0.0, 0.0), (30.0, 120.0, 120.0)),
             ("up 60, Max Up 30", (0.0, 0.0, 1.0), (120.0, 120.0, 30.0)),
             ("swing 60 about (0, 1, 1), Max Out 20, Max Up 40", diag, (120.0, 20.0, 40.0))]
    frames = (3, 9, 24)
    results = []
    for i, (label, axis, limits) in enumerate(cases):
        target = cone_turn(60.0, axis)
        line = dict(base, motor_target=target, motor_targetprev=target)
        runs = {kind: cone_twist_motor_run(f"ct_clamp_{i}", kind, line, frames, limits=limits) for kind in KINDS}
        worst = max(quat_degrees(runs["box3d"][f] * runs["bullet"][f].conjugate()) for f in frames)
        results.append(Result("bullet_cone_twist_motor_clamp", Result.PASS if worst < 2.0 else Result.FAIL,
                              f"{label}: within {worst:.2f} deg of Bullet's; turned by frame 24 Box3D "
                              f"{quat_degrees(runs['box3d'][24]):.1f}, Bullet {quat_degrees(runs['bullet'][24]):.1f} deg"))
    return results


def test_bullet_cone_twist_motor_world():
    """A SideFX Cone Twist's motor with the world as the line's first point (an anchor with no object name), against RBD
    Bullet Solver: Bullet keeps the body as its first one, so the plugin swaps the ends and inverts the motor's target
    (docs/agents/cone-twist-motor.md). A box turning about its centre, no gravity, limits 120 degrees, Correction Time
    0.8, to 30 degrees about the up axis and about the twist axis, with the turning piece also mirrored (its packed
    transform mirrored in x). Turns within 2 degrees of Bullet's on frames 3, 9 and 24."""
    base = {"motor_enabled": 1, "motor_hastargetprev": 1, "motor_maximpulse": 1e6, "motor_cfm": 0.0, "motor_erp": 4.0}
    frames = (3, 9, 24)
    results = []
    for axis_label, axis, mirror in (("up", (0.0, 0.0, 1.0), ()), ("twist", (1.0, 0.0, 0.0), ()),
                                     ("up, turning piece mirrored", (0.0, 0.0, 1.0), (1,)),
                                     ("twist, turning piece mirrored", (1.0, 0.0, 0.0), (1,))):
        target = cone_turn(30.0, axis)
        line = dict(base, motor_target=target, motor_targetprev=target)
        runs = {kind: cone_twist_motor_run(f"ct_world_{len(results)}", kind, line, frames, mirror=mirror, world_end=0)
                for kind in KINDS}
        worst = max(quat_degrees(runs["box3d"][f] * runs["bullet"][f].conjugate()) for f in frames)
        fmt = {kind: "(" + ", ".join(f"{c:+.3f}" for c in runs[kind][24]) + ")" for kind in KINDS}
        results.append(Result("bullet_cone_twist_motor_world", Result.PASS if worst < 2.0 else Result.FAIL,
                              f"world as point 0, 30 deg about {axis_label}: within {worst:.2f} deg of Bullet's; turn on "
                              f"frame 24 Box3D {fmt['box3d']}, Bullet {fmt['bullet']}"))
    return results


def test_bullet_cone_twist_motor_mirror():
    """A SideFX Cone Twist motor on a joint mirrored at one end only (that piece's packed transform mirrored in x), against
    RBD Bullet Solver: the plugin turns a mirrored end's frame half a turn about its y axis (motorMirroredA / B), measured
    only with both ends mirrored (PinnedRagdolls' left arm). A box turning about its centre, no gravity, limits 120
    degrees, Correction Time 0.8, to 30 degrees about the up axis and about the twist axis, with the turning piece
    mirrored and then the fixed one. Turns within 2 degrees of Bullet's on frames 3, 9 and 24."""
    base = {"motor_enabled": 1, "motor_hastargetprev": 1, "motor_maximpulse": 1e6, "motor_cfm": 0.0, "motor_erp": 4.0}
    frames = (3, 9, 24)
    results = []
    for end, mirror in (("turning piece mirrored", (1,)), ("fixed piece mirrored", (0,))):
        for axis_label, axis in (("up", (0.0, 0.0, 1.0)), ("twist", (1.0, 0.0, 0.0))):
            target = cone_turn(30.0, axis)
            line = dict(base, motor_target=target, motor_targetprev=target)
            tag = f"ct_mirror_{mirror[0]}_{axis_label}"
            runs = {kind: cone_twist_motor_run(tag, kind, line, frames, mirror=mirror) for kind in KINDS}
            worst = max(quat_degrees(runs["box3d"][f] * runs["bullet"][f].conjugate()) for f in frames)
            fmt = {kind: "(" + ", ".join(f"{c:+.3f}" for c in runs[kind][24]) + ")" for kind in KINDS}
            results.append(Result("bullet_cone_twist_motor_mirror", Result.PASS if worst < 2.0 else Result.FAIL,
                                  f"{end}, 30 deg about {axis_label}: within {worst:.2f} deg of Bullet's; turn on frame 24 "
                                  f"Box3D {fmt['box3d']}, Bullet {fmt['bullet']}"))
    return results


TESTS = {
    "bullet_cone_twist_goal_apart": test_bullet_cone_twist_goal_apart,
    "bullet_cone_twist_rest_length": test_bullet_cone_twist_rest_length,
    "bullet_cone_twist_goal_frames": test_bullet_cone_twist_goal_frames,
    "bullet_cone_twist_goal_world": test_bullet_cone_twist_goal_world,
    "bullet_cone_twist_goal": test_bullet_cone_twist_goal,
    "bullet_cone_twist_motor": test_bullet_cone_twist_motor,
    "bullet_cone_twist_motor_clamp": test_bullet_cone_twist_motor_clamp,
    "bullet_cone_twist_motor_mirror": test_bullet_cone_twist_motor_mirror,
    "bullet_cone_twist_motor_world": test_bullet_cone_twist_motor_world,
}
