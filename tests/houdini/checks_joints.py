"""Joint node toggles (limit, motor, prismatic limit, spring rest length, Breakable), a setting animated on the
network, negative "never" values, and each joint type's springs, limits and force caps."""

import math

import hou

from b3dtest import (
    close,
    display,
    find_network_geometry,
    packed_positions,
    point_attributes,
    Result,
    set_parm,
    step,
)
from checks_constraints import FACE, hanging_pair
from checks_sop_common import PORTED, set_solver


# ---------------------------------------------------------------------------
# Joint node toggles: limit, motor, prismatic limit, spring rest length, Breakable
# ---------------------------------------------------------------------------


def swing_angle(pos):
    """Angle (degrees) of the hanging piece's centroid about the anchor FACE, from +x: 0 at the
    start, -90 hanging straight down."""
    return math.degrees(math.atan2(pos[1] - FACE[1], pos[0] - FACE[0]))


def test_joint_revolute_limit():
    """A revolute joint (hinge about z) holding a piece out sideways: with Enable Limit and the
    node's default limits (+-45) it stops swinging at 45 degrees; without, it swings down past 80."""
    rows, ok = [], True
    for limit in (0, 1):
        dop, names = hanging_pair(f"revolute_limit{limit}", None, kind=PORTED,
                                  conrels=[("box3d_revoluteconrel", {"enable_limit": limit})])
        joint = dop.node("joint0")
        lo, hi = joint.parm("lower_angle").eval(), joint.parm("upper_angle").eval()
        track = step(dop, 72, lambda sim, f: swing_angle(packed_positions(sim, "pieces")[names[1]]))
        lowest = min(track.values())
        if limit:
            good = close(lowest, -45.0, 5.0)
            rows.append(f"limit on (node limits {lo:g} to {hi:g}): lowest angle {lowest:.1f} (expected -45)")
        else:
            good = lowest < -80.0
            rows.append(f"limit off: lowest angle {lowest:.1f} (expected below -80)")
        ok = ok and good
    return [Result("joint_revolute_limit", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def test_joint_attributes_replace():
    """A `lower_angle` primitive attribute of 0.5 on a revolute joint with Enable Limit (node limits +-45):
    by Houdini's rule it multiplies, so the piece stops at -22.5 degrees. With Attributes Replace Values on
    it is the limit itself, 0.5 degrees, so the piece hardly swings down."""
    rows, ok = [], True
    for replace in (0, 1):
        dop, names = hanging_pair(f"attributes_replace{replace}", None, line_attrs={"lower_angle": 0.5},
                                  kind=PORTED,
                                  conrels=[("box3d_revoluteconrel", {"enable_limit": 1,
                                                                     "attributes_replace": replace})])
        track = step(dop, 72, lambda sim, f: swing_angle(packed_positions(sim, "pieces")[names[1]]))
        lowest = min(track.values())
        expected = 0.5 if replace else -22.5
        good = close(lowest, expected, 3.0)
        rows.append(f"replace {'on' if replace else 'off'}: lowest angle {lowest:.1f} (expected {expected:g})")
        ok = ok and good
    return [Result("joint_attributes_replace", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def test_joint_animated_setting():
    """A joint setting animated in the network SOP: a revolute joint's `target_angle` primitive attribute (Attributes
    Replace Values on, a stiff spring, no gravity) is 0 up to frame 24 and 60 degrees after. The piece holds still,
    then turns to 60 degrees: the setting is read again each frame and the joint follows it. The Solver SOP reads its
    constraints once, as RBD Bullet Solver's: it follows with Overwrite with SOP on, and with Enable Attribute Update
    from SOPs listing target_angle; with neither the piece stays where it is."""

    def animate(network):
        wr = hou.node(network).parent().createNode("attribwrangle", "animated_target")
        wr.setInput(0, hou.node(network))
        set_parm(wr, ["class"], 1)
        set_parm(wr, ["snippet"], "f@target_angle = @Frame < 25 ? 0.0 : 60.0;")
        display(wr)
        return wr.path()

    # (label, the Solver SOP's parameters, the angle expected on frame 96)
    cases = [("", {}, 60.0)]
    if PORTED == "sop":
        cases = [("Overwrite with SOP", {"constraint_reloadfromsops": 1}, 60.0),
                 ("Enable Attribute Update from SOPs", {"enable_constraintupdates": 1,
                                                        "constraint_attributes": "target_angle"}, 60.0),
                 ("neither", {}, 0.0)]
    results = []
    for i, (label, parms, want) in enumerate(cases):
        dop, names = hanging_pair(f"joint_animated_setting{i}", None, gravity=(0, 0, 0), network_edit=animate,
                                  kind=PORTED,
                                  conrels=[("box3d_revoluteconrel", {"enable_spring": 1, "stiffness": 4.0,
                                                                     "damping_ratio": 1.0, "attributes_replace": 1})])
        for parm, value in parms.items():
            set_solver(dop, parm, value)
        track = step(dop, 96, lambda sim, f: swing_angle(packed_positions(sim, "pieces")[names[1]]))
        ok = abs(track[24]) < 0.5 and close(track[96], want, 2.0)
        results.append(Result("joint_animated_setting", Result.PASS if ok else Result.FAIL,
                              f"{label + ': ' if label else ''}angle {track[24]:.2f} at frame 24 (expected 0), "
                              f"{track[96]:.2f} at 96 (expected {want:g})"))
    return results


def test_joint_revolute_motor():
    """A revolute motor at 90 deg/s (the node's default Max Motor Torque) spins a 1 kg piece at
    pi/2 rad/s after 2 s, no gravity; with the motor off it stays still."""
    rows, ok = [], True
    for motor in (0, 1):
        dop, names = hanging_pair(f"revolute_motor{motor}", None, gravity=(0, 0, 0), kind=PORTED,
                                  conrels=[("box3d_revoluteconrel", {"enable_motor": motor, "motor_speed": 90.0})],
                                  packed_parms={"computemass": 0, "mass": 1.0})
        torque = dop.node("joint0").parm("max_motor_torque").eval()
        track = step(dop, 48, lambda sim, f: point_attributes(sim, "pieces", names[1], ["w"])["w"])
        wz = abs(track[48][2])
        if motor:
            good = close(wz, math.pi / 2, 0.05 * math.pi / 2)
            rows.append(f"motor on (Max Motor Torque {torque:g}): |w.z| {wz:.3f} rad/s (expected 1.571)")
        else:
            good = wz < 0.01
            rows.append(f"motor off: |w.z| {wz:.3f} rad/s (expected 0)")
        ok = ok and good
    return [Result("joint_revolute_motor", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def test_joint_prismatic_limit():
    """A prismatic joint (slide along x) with gravity along +x: with Enable Limit (-0.5 to 0.5) the
    piece slides 0.5 and stops; without, it slides about 10 in 2 s. It stays at y = 2 either way."""
    rows, ok = [], True
    for limit in (0, 1):
        dop, names = hanging_pair(f"prismatic_limit{limit}", None, gravity=(5, 0, 0), kind=PORTED,
                                  conrels=[("box3d_prismaticconrel", {"enable_limit": limit,
                                                                      "lower_translation": -0.5,
                                                                      "upper_translation": 0.5})])
        track = step(dop, 48, lambda sim, f: packed_positions(sim, "pieces")[names[1]])
        dx, y = track[48][0] - 1.0, track[48][1]
        good = close(y, 2.0, 0.02) and (close(dx, 0.5, 0.05) if limit else dx > 5.0)
        rows.append(f"limit {'on' if limit else 'off'}: slid {dx:.3f} (expected {'0.5' if limit else 'about 10'}), "
                    f"y {y:.3f}")
        ok = ok and good
    return [Result("joint_prismatic_limit", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def test_joint_spring_rest_length():
    """A distance joint between two centroids 1 apart, with Enable Spring (node defaults) and Set
    Rest Length 2, no gravity: the free piece settles 2 from the fixed one. With Set Rest Length off
    it keeps the starting 1."""
    rows, ok = [], True
    pieces = [{"size": (1, 1, 1), "center": (0, 2, 0), "attrs": {"active": 0}},
              {"size": (1, 1, 1), "center": (1, 2, 0), "attrs": {"active": 1}}]
    for set_rest in (0, 1):
        dop, names = hanging_pair(f"spring_rest{set_rest}", None, gravity=(0, 0, 0), pieces=pieces, kind=PORTED,
                                  anchors=((0, 2, 0), (1, 2, 0)),
                                  conrels=[("box3d_distanceconrel", {"enable_spring": 1, "set_rest_length": set_rest,
                                                                     "restlength": 2.0})],
                                  packed_parms={"computemass": 0, "mass": 1.0})
        joint = dop.node("joint0")
        hz, ratio = joint.parm("stiffness").eval(), joint.parm("damping_ratio").eval()
        track = step(dop, 72, lambda sim, f: packed_positions(sim, "pieces"))
        d = (track[72][names[1]] - track[72][names[0]]).length()
        want = 2.0 if set_rest else 1.0
        good = close(d, want, 0.03)
        rows.append(f"Set Rest Length {'on' if set_rest else 'off'}: distance {d:.3f} after 3 s (expected {want:g}; "
                    f"stiffness {hz:g} Hz, damping ratio {ratio:g})")
        ok = ok and good
    return [Result("joint_spring_rest_length", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def test_joint_breakable():
    """A weld with Breakable on and the node's default thresholds holds a 1 kg piece and breaks
    under a 1000 kg one; with Breakable off the 1000 kg piece holds."""
    rows, ok = [], True
    for mass, breakable, want in ((1.0, 1, "held"), (1000.0, 1, "broke"), (1000.0, 0, "held")):
        dop, names = hanging_pair(f"breakable_{int(mass)}_{breakable}", "Weld", kind=PORTED,
                                  conrels=[("box3d_weldconrel", {"breakable": breakable})],
                                  packed_parms={"computemass": 0, "mass": mass})
        joint = dop.node("joint0")
        force, torque = joint.parm("force_threshold").eval(), joint.parm("torque_threshold").eval()
        y = step(dop, 24, lambda sim, f: packed_positions(sim, "pieces"))[24][names[1]][1]
        got = "held" if y > 1.9 else "broke"
        ok = ok and got == want
        rows.append(f"{mass:g} kg, Breakable {'on' if breakable else 'off'}: {got} (expected {want})")
    return [Result("joint_breakable", Result.PASS if ok else Result.FAIL,
                   "; ".join(rows) + f". Default thresholds: force {force:g}, torque {torque:g}")]


def test_joint_switch_attribute():
    """The switches (Breakable ...) are primitive attributes too: a line's `breakable` 1 on a node with Breakable off
    makes the joint breakable (the 1000 kg piece breaks at the node's default thresholds), `breakable` 0 on a node
    with it on makes it hold, and a `force_threshold` alone on a node with it off is not used (the joint holds)."""
    rows, ok = [], True
    cases = ((0, {"breakable": 1}, "broke"), (1, {"breakable": 0}, "held"), (0, {"force_threshold": 1.0}, "held"),
             (1, {}, "broke"))
    for i, (node_switch, line, want) in enumerate(cases):
        dop, names = hanging_pair(f"switch_attribute{i}", "Weld", line_attrs=line, kind=PORTED,
                                  conrels=[("box3d_weldconrel", {"breakable": node_switch,
                                                                 "attributes_replace": 1})],
                                  packed_parms={"computemass": 0, "mass": 1000.0})
        y = step(dop, 24, lambda sim, f: packed_positions(sim, "pieces"))[24][names[1]][1]
        got = "held" if y > 1.9 else "broke"
        ok = ok and got == want
        rows.append(f"node Breakable {node_switch}, line {line or 'nothing'}: {got} (expected {want})")
    return [Result("joint_switch_attribute", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


# ---------------------------------------------------------------------------
# Negative "never" values, as primitive attributes use them
# ---------------------------------------------------------------------------


def test_negative_never_values():
    """Break Force / Torque of -1 with Breakable on (never) keep a weld holding a 1000 kg piece; the
    parameters must accept -1 rather than clamping it to 0 (which breaks at once). On the Solver SOP both
    ways of setting them: Box3D Constraint Properties, and the Solver SOP's own parameters."""
    results = []
    never = {"breakable": 1, "force_threshold": -1.0, "torque_threshold": -1.0}
    thresholds = ("force_threshold", "torque_threshold")
    ways = ("on the lines", "on the Solver SOP") if PORTED == "sop" else ("on the node",)
    for way in ways:
        tag = "never_values" + ("_solver" if way == "on the Solver SOP" else "")
        # An unrelated line attribute puts sop_joints' settings on the Solver SOP.
        attrs = {"unused": 0} if way == "on the Solver SOP" else None
        dop, names = hanging_pair(tag, "Weld", conrels=[("box3d_weldconrel", never)], line_attrs=attrs, kind=PORTED,
                                  packed_parms={"computemass": 0, "mass": 1000.0})
        y = step(dop, 24, lambda sim, f: packed_positions(sim, "pieces"))[24][names[1]][1]
        if way == "on the lines":
            prim = find_network_geometry(dop.simulation()).prims()[0]
            read_back = tuple(prim.attribValue(name) for name in thresholds)
        else:
            read_back = tuple(dop.node("joint0").parm(name).eval() for name in thresholds)
        ok = y > 1.9 and read_back == (-1.0, -1.0)
        results.append(Result("negative_never_values", Result.PASS if ok else Result.FAIL,
                              f"Breakable on, thresholds set to -1 {way}: read back as {read_back}; the 1000 kg piece "
                              f"{'held' if y > 1.9 else 'fell'} (y={y:.2f})"
                              + ("" if read_back == (-1.0, -1.0) else ". The parameter clamps -1 to 0")))
    return results


def test_weld_hold_separation():
    """A Weld whose anchors are the two pieces' own centroids, 1 apart, no gravity. With Hold Separation on
    the pieces stay 1 apart (the anchors' offset is kept) and do not turn; the unheld Weld pulls the
    anchors together instead, so that distance is only reported."""
    rows, ok = [], True
    for hold in (1, 0):
        dop, names = hanging_pair(f"weld_hold{hold}", "Weld", conrels=[("box3d_weldconrel", {"hold_separation": hold})],
                                  kind=PORTED,
                                  gravity=(0, 0, 0), anchors=((0.0, 2.0, 0.0), (1.0, 2.0, 0.0)))
        track = step(dop, 48, lambda sim, f: packed_positions(sim, "pieces") if f == 48 else None)[48]
        a, b = track[names[0]], track[names[1]]
        gap = math.dist(a, b)
        if hold:
            good = close(gap, 1.0, 0.03)
            ok = ok and good
        rows.append(f"Hold Separation {'on' if hold else 'off'}: pieces {gap:.3f} apart after 2 s"
                    f"{' (expected 1)' if hold else ''}")
    return [Result("weld_hold_separation", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


# ---------------------------------------------------------------------------
# Each type's springs, limits and caps. One free 1 kg piece on a fixed one, the joint at the free piece's centre so
# that a force along an axis turns nothing. Expected values: 1 s of motion is 23 steps of 1/24 s (T), a spring of f Hz
# sags g / (2 pi f)^2 and a cube of side 1 has an inertia of 1/6. Sleeping is off: the slow motions would stop.
# ---------------------------------------------------------------------------

CENTRE = ((1.0, 2.0, 0.0), (1.0, 2.0, 0.0))
KG = {"computemass": 0, "mass": 1.0, "enablesleep": 0}
T = 23.0 / 24.0
SLOW = 0.5  # Hz: soft enough to see, a sag of about 0.5 under a gravity of 5
SAG = 5.0 / (2.0 * math.pi * SLOW) ** 2


def run_joint(tag, node_type, settings, gravity=(0, 0, 0), frames=24, spin=None, anchors=CENTRE):
    """The free piece on each frame: [(offset from its start, {"w", "orient"})]. spin: its starting w."""
    pieces = [{"size": (1, 1, 1), "center": (x, 2, 0),
               "attrs": dict(KG, active=x, w=spin if spin and x else (0.0, 0.0, 0.0))} for x in (0, 1)]
    dop, names = hanging_pair(tag, None, pieces=pieces, anchors=anchors, gravity=gravity, kind=PORTED,
                              conrels=[(node_type, settings)], keep_velocity=True)

    def sample(sim, f):
        pos = packed_positions(sim, "pieces")[names[1]]
        return (pos - hou.Vector3(1, 2, 0), point_attributes(sim, "pieces", names[1], ["w", "orient"]))

    track = step(dop, frames, sample)
    return [track[f] for f in sorted(track)]


def turned(sample, axis):
    """Degrees turned about the world axis (0, 1, 2) by a piece turning about that axis only."""
    q = sample[1]["orient"]
    return math.degrees(2.0 * math.atan2(q[axis], q[3]))


def check_cases(name, cases):
    """cases: [(label, value, expected, tolerance)] -> one Result."""
    ok = all(close(value, want, tol) for _, value, want, tol in cases)
    return [Result(name, Result.PASS if ok else Result.FAIL,
                   "; ".join(f"{label} {value:.3f} (expected {want:.3g} +- {tol:g})"
                             for label, value, want, tol in cases))]


def test_joint_motion_lock_axes():
    """A Motion Lock with one of Lock X, Y, Z on and gravity (5, 5, 5): the piece stays where it is along that axis and
    falls freely, about 2.3 in 1 s, along the other two."""
    cases = []
    for axis, letter in enumerate("xyz"):
        locks = {f"lock_{other}": int(other == letter) for other in "xyz"}
        end = run_joint(f"motion_lock_{letter}", "box3d_motionlockconrel", locks, gravity=(5, 5, 5))[-1][0]
        free = 0.5 * 5.0 * T * T
        for other in range(3):
            cases.append((f"Lock {letter.upper()}: moved in {'xyz'[other]}", end[other],
                          0.0 if other == axis else free, 0.03 if other == axis else 0.15))
    return check_cases("joint_motion_lock_axes", cases)


def test_joint_constraint_stiffness():
    """A rigid Weld whose anchors start 1 apart, no gravity: Constraint Stiffness and Damping Ratio set how fast it
    pulls them together. At the node's defaults the gap is closed within 6 frames, at 5 Hz less of it, less still with a
    damping ratio of 10, and at 0.5 Hz almost none."""
    anchors = ((0.0, 2.0, 0.0), (1.0, 2.0, 0.0))

    def closed(tag, settings):
        return -run_joint(tag, "box3d_weldconrel", settings, frames=7, anchors=anchors)[-1][0][0]

    default = closed("cstiff_default", {})
    medium = closed("cstiff_medium", {"constraint_stiffness": 5.0, "constraint_damping_ratio": 2.0})
    damped = closed("cstiff_damped", {"constraint_stiffness": 5.0, "constraint_damping_ratio": 10.0})
    soft = closed("cstiff_soft", {"constraint_stiffness": 0.5, "constraint_damping_ratio": 2.0})
    ok = default > 0.98 and soft < 0.05 and soft < damped < 0.8 * medium and medium < 0.9
    return [Result("joint_constraint_stiffness", Result.PASS if ok else Result.FAIL,
                   f"of a gap of 1 closed after 6 frames: node defaults {default:.3f} (expected 1), 5 Hz {medium:.3f} "
                   f"(under 0.9), 5 Hz with damping ratio 10 {damped:.3f} (under 0.8 times that), 0.5 Hz {soft:.3f} "
                   f"(under 0.05)")]


def test_joint_soft_springs():
    """A Weld's linear spring and a Motor joint's, 0.5 Hz under gravity 5: with a damping ratio of 1 each sags to
    about 0.5, with 0 it swings to about twice that. A Motor joint's Max Spring Force of 2 cannot hold the piece."""
    cases = []
    for node_type, extra in (("box3d_weldconrel", {"enable_linear_spring": 1}),
                             ("box3d_motorconrel", {"max_spring_force": 1000.0})):
        short = node_type.split("_")[1].replace("conrel", "")
        for ratio, want, tol in ((1.0, SAG, 0.08), (0.0, 2.0 * SAG, 0.2)):
            settings = dict(extra, linear_stiffness=SLOW, linear_damping_ratio=ratio)
            track = run_joint(f"{short}_spring{int(ratio)}", node_type, settings, gravity=(0, -5, 0), frames=48)
            cases.append((f"{short}, damping ratio {ratio:g}: deepest sag", max(-p[1] for p, _ in track), want, tol))
    weak = run_joint("motor_spring_capped", "box3d_motorconrel",
                     {"linear_stiffness": 4.0, "linear_damping_ratio": 1.0, "max_spring_force": 2.0},
                     gravity=(0, -5, 0))[-1][0]
    cases.append(("motor, Max Spring Force 2: sag after 1 s", -weak[1], 0.5 * 3.0 * T * T, 0.15))
    return check_cases("joint_soft_springs", cases)


def test_joint_motor_turning():
    """A Motor joint's Angular Velocity of 90 degrees a second turns the piece at that rate. Its angular spring holds
    a piece out sideways (a torque of 2.5 about the anchor) with a Max Spring Torque of 1000 and not with 0.5."""
    w = run_joint("motor_angular", "box3d_motorconrel",
                  {"angular_velocity": (0.0, 0.0, 90.0), "max_velocity_torque": 100.0})[-1][1]["w"]
    angles = {}
    for torque in (1000.0, 0.5):
        angles[torque] = turned(run_joint(f"motor_torque{int(torque)}", "box3d_motorconrel",
                                          {"linear_stiffness": 8.0, "linear_damping_ratio": 1.0,
                                           "max_spring_force": 1000.0, "angular_stiffness": 8.0,
                                           "angular_damping_ratio": 1.0, "max_spring_torque": torque},
                                          gravity=(0, -5, 0), anchors=(FACE, FACE))[-1], 2)
    ok = close(w[2], math.pi / 2, 0.08) and abs(angles[1000.0]) < 10.0 and angles[0.5] < -45.0
    return [Result("joint_motor_turning", Result.PASS if ok else Result.FAIL,
                   f"Angular Velocity 90 deg/s: w.z {w[2]:.3f} (expected 1.571); droop with Max Spring Torque 1000: "
                   f"{angles[1000.0]:.1f} deg (under 10), with 0.5: {angles[0.5]:.1f} (below -45)")]


def test_joint_parallel_torque():
    """A piece spinning at 1 rad/s about x on a Parallel joint, no gravity: the spring stops it tilting. With Limit
    Torque and a Max Torque of 0.05 it tilts on, about 47 degrees in 1 s."""
    cases = []
    for limit, want, tol in ((0, 0.0, 10.0), (1, math.degrees(T - 0.5 * 0.3 * T * T), 2.0)):
        end = run_joint(f"parallel_torque{limit}", "box3d_parallelconrel",
                        {"stiffness": 4.0, "damping_ratio": 1.0, "limit_torque": limit, "max_torque": 0.05},
                        spin=(1.0, 0.0, 0.0))[-1]
        cases.append((f"Limit Torque {limit}: tilt", turned(end, 0), want, tol))
    return check_cases("joint_parallel_torque", cases)


def test_joint_revolute_spring_torque():
    """A Revolute joint's spring holds a piece out sideways (a torque of 2.5 about the anchor). Max Spring Torque 0.5
    only counts with Limit Spring Torque on, where the spring cannot hold it."""
    angles = {}
    for limit in (0, 1):
        angles[limit] = turned(run_joint(f"revolute_spring_torque{limit}", "box3d_revoluteconrel",
                                         {"enable_spring": 1, "stiffness": 8.0, "damping_ratio": 1.0,
                                          "limit_spring_torque": limit, "max_spring_torque": 0.5},
                                         gravity=(0, -5, 0), anchors=(FACE, FACE))[-1], 2)
    ok = abs(angles[0]) < 10.0 and angles[1] < -45.0
    return [Result("joint_revolute_spring_torque", Result.PASS if ok else Result.FAIL,
                   f"droop with Max Spring Torque 0.5: Limit Spring Torque off {angles[0]:.1f} deg (under 10), "
                   f"on {angles[1]:.1f} (below -45)")]


def test_joint_spherical_motor_limits():
    """A Spherical joint's motor, no gravity. Motor Velocity 90 deg/s about the anchor's z turns about 86 degrees in
    1 s; with Enable Twist Limit it stops at Upper Twist Angle 30, or backwards at Lower Twist Angle -20. With an
    Elliptical Cone of 40 by 15 degrees, a motor swinging toward x stops at 40 and toward y at 15."""
    motor = {"enable_motor": 1, "max_motor_torque": 100.0}
    twist = {"enable_twist_limit": 1, "lower_twist_angle": -20.0, "upper_twist_angle": 30.0}
    cone = {"enable_cone_limit": 1, "elliptical_cone": 1, "cone_angle": 40.0, "cone_angle_y": 15.0}
    cases = []
    # (label, extra settings, motor velocity, axis read, expected degrees)
    for i, (label, extra, velocity, axis, want) in enumerate((
            ("no limit", {}, (0, 0, 90), 2, 90.0 * T),
            ("upper twist 30", twist, (0, 0, 90), 2, 30.0),
            ("lower twist -20", twist, (0, 0, -90), 2, -20.0),
            ("cone toward x (about y) 40", cone, (0, 90, 0), 1, 40.0),
            ("cone toward y (about x) 15", cone, (90, 0, 0), 0, 15.0))):
        settings = dict(motor, motor_velocity=tuple(float(v) for v in velocity), **extra)
        end = run_joint(f"spherical_motor{i}", "box3d_sphericalconrel", settings)[-1]
        cases.append((f"{label}: turned", turned(end, axis), want, 3.0))
    return check_cases("joint_spherical_motor_limits", cases)


def test_joint_prismatic_target():
    """A Prismatic joint, no gravity: its spring slides the piece to Target Translation 0.3. A motor at 1 unit/s with a
    Max Motor Force of 0.5 only gets the 1 kg piece about 0.23 in 1 s, with 100 about 0.96."""
    end = run_joint("prismatic_target", "box3d_prismaticconrel",
                    {"enable_spring": 1, "stiffness": 4.0, "damping_ratio": 1.0, "target_translation": 0.3})[-1][0]
    cases = [("Target Translation 0.3: slid", end[0], 0.3, 0.02)]
    for force, want in ((0.5, 0.25 * T * T), (100.0, T)):
        end = run_joint(f"prismatic_force{int(force)}", "box3d_prismaticconrel",
                        {"enable_motor": 1, "motor_speed": 1.0, "max_motor_force": force})[-1][0]
        cases.append((f"Max Motor Force {force:g}: slid", end[0], want, 0.06))
    return check_cases("joint_prismatic_target", cases)


def test_joint_distance_caps():
    """A Distance joint, anchors 1 apart on the two centres. With a spring of 0 Hz and Min Length 0.4, gravity pulls the
    piece in to 0.4. A stiff spring holds against gravity 5, but not with Max Tension Force 2 (pulled away) or Max
    Compression Force 2 (pushed in), about 0.3 in half a second. A motor with Max Motor Force 0.5 lengthens it about 0.23
    in 1 s."""
    anchors = ((0.0, 2.0, 0.0), (1.0, 2.0, 0.0))

    def length(tag, settings, gravity=(0, 0, 0), frames=24):
        return 1.0 + run_joint(tag, "box3d_distanceconrel", settings, gravity=gravity, frames=frames,
                               anchors=anchors)[-1][0][0]

    loose = {"enable_spring": 1, "stiffness": 0.0}
    cases = [("Min Length 0.4: length", length("distance_min", dict(loose, enable_limit=1, min_length=0.4),
                                               gravity=(-5, 0, 0)), 0.4, 0.03)]
    free = 0.5 * 3.0 * (11.0 / 24.0) ** 2  # 5 of gravity less 2 of spring force, over 11 steps
    for cap, tension, compression, gravity, want in (
            ("no cap, pulled", 1000.0, 1000.0, 5, 1.0), ("Max Tension Force 2", 2.0, 1000.0, 5, 1.0 + free),
            ("no cap, pushed", 1000.0, 1000.0, -5, 1.0), ("Max Compression Force 2", 1000.0, 2.0, -5, 1.0 - free)):
        settings = {"enable_spring": 1, "stiffness": 6.0, "damping_ratio": 1.0, "limit_spring_force": 1,
                    "max_tension_force": tension, "max_compression_force": compression}
        got = length(f"distance_cap{int(tension)}_{int(compression)}_{gravity + 5}", settings,
                     gravity=(gravity, 0, 0), frames=12)
        cases.append((f"{cap}: length", got, want, 0.05 if cap.startswith("Max") else 0.02))
    got = length("distance_motor", dict(loose, enable_motor=1, motor_speed=1.0, max_motor_force=0.5))
    cases.append(("Max Motor Force 0.5: length", got, 1.0 + 0.25 * T * T, 0.06))
    return check_cases("joint_distance_caps", cases)


def test_joint_wheel_suspension():
    """A Wheel joint's suspension (along the anchor's x) under gravity 5 along it: a 0.5 Hz spring settles about 0.5
    along, swinging to twice that with a damping ratio of 0. With Enable Suspension Spring off, Enable Suspension Limit
    stops it at the upper limit 0.2, or with gravity the other way at the lower limit -0.3."""
    cases = []
    spring = {"enable_suspension_spring": 1, "suspension_stiffness": SLOW}
    for ratio, want, tol in ((1.0, SAG, 0.08), (0.0, 2.0 * SAG, 0.2)):
        track = run_joint(f"wheel_suspension{int(ratio)}", "box3d_wheelconrel",
                          dict(spring, suspension_damping_ratio=ratio), gravity=(5, 0, 0), frames=48)
        cases.append((f"damping ratio {ratio:g}: furthest", max(p[0] for p, _ in track), want, tol))
    limits = {"enable_suspension_spring": 0, "enable_suspension_limit": 1, "lower_suspension_limit": -0.3, "upper_suspension_limit": 0.2}
    for gravity, want in ((5, 0.2), (-5, -0.3)):
        end = run_joint(f"wheel_limit{gravity + 5}", "box3d_wheelconrel", limits, gravity=(gravity, 0, 0))[-1][0]
        cases.append((f"limit, gravity {gravity}: slid", end[0], want, 0.02))
    return check_cases("joint_wheel_suspension", cases)


def test_joint_wheel_spin_steering():
    """A Wheel joint, no gravity. A spin motor with Max Spin Torque 0.1 reaches only about 0.6 rad/s in 1 s. Steering
    (about the anchor's x) goes to Target Steering Angle 30; a Max Steering Torque of 0.01 or a Steering Stiffness of
    0.1 Hz leaves it far short; a damping ratio of 0 overshoots; the steering limits stop it at 10 and -15."""
    w = run_joint("wheel_spin", "box3d_wheelconrel",
                  {"enable_spin_motor": 1, "spin_speed": 360.0, "max_spin_torque": 0.1})[-1][1]["w"]
    cases = [("Max Spin Torque 0.1: w.z", w[2], 0.6 * T, 0.05)]
    steer = {"enable_steering": 1, "steering_stiffness": 4.0, "steering_damping_ratio": 1.0,
             "max_steering_torque": 100.0, "target_steering_angle": 30.0}
    limit = {"enable_steering_limit": 1, "lower_steering_limit": -15.0, "upper_steering_limit": 10.0}

    def run(tag, **changes):
        return [turned(s, 0) for s in run_joint(tag, "box3d_wheelconrel", dict(steer, **changes))]

    cases.append(("target 30: angle", run("steer")[-1], 30.0, 2.0))
    cases.append(("Max Steering Torque 0.01: angle", run("steer_weak", max_steering_torque=0.01)[-1],
                  math.degrees(0.5 * 0.06 * T * T), 1.0))
    wt = 2.0 * math.pi * 0.1 * T
    cases.append(("Steering Stiffness 0.1: angle", run("steer_soft", steering_stiffness=0.1)[-1],
                  30.0 * (1.0 - (1.0 + wt) * math.exp(-wt)), 1.5))
    bouncy = max(run("steer_undamped", steering_stiffness=1.0, steering_damping_ratio=0.0))
    cases.append(("damping ratio 0: furthest", bouncy, 60.0, 10.0))
    cases.append(("upper limit 10: angle", run("steer_upper", **limit)[-1], 10.0, 1.5))
    cases.append(("lower limit -15: angle", run("steer_lower", target_steering_angle=-30.0, **limit)[-1], -15.0, 1.5))
    return check_cases("joint_wheel_spin_steering", cases)


TESTS = {
    "joint_revolute_limit": test_joint_revolute_limit,
    "joint_revolute_motor": test_joint_revolute_motor,
    "joint_attributes_replace": test_joint_attributes_replace,
    "joint_animated_setting": test_joint_animated_setting,
    "weld_hold_separation": test_weld_hold_separation,
    "joint_prismatic_limit": test_joint_prismatic_limit,
    "joint_spring_rest_length": test_joint_spring_rest_length,
    "joint_breakable": test_joint_breakable,
    "joint_switch_attribute": test_joint_switch_attribute,
    "negative_never_values": test_negative_never_values,
    "joint_motion_lock_axes": test_joint_motion_lock_axes,
    "joint_constraint_stiffness": test_joint_constraint_stiffness,
    "joint_soft_springs": test_joint_soft_springs,
    "joint_motor_turning": test_joint_motor_turning,
    "joint_parallel_torque": test_joint_parallel_torque,
    "joint_revolute_spring_torque": test_joint_revolute_spring_torque,
    "joint_spherical_motor_limits": test_joint_spherical_motor_limits,
    "joint_prismatic_target": test_joint_prismatic_target,
    "joint_distance_caps": test_joint_distance_caps,
    "joint_wheel_suspension": test_joint_wheel_suspension,
    "joint_wheel_spin_steering": test_joint_wheel_spin_steering,
}
