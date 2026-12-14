"""The Box3D Solver SOP's World Scale: forces, speed limits, drag, attributes and outputs."""

import math

import hou
from b3dtest import create, GROUND, packed_boxes, Result, set_parm
from checks_sop_common import named_positions, play, solver_sop


def test_solver_sop_world_scale_forces():
    """A POP Wrangle on FORCES' PRESOLVE writing force and torque in real units (Gravity 0) moves and turns a box the
    same under World Scale 1, 10 and 0.1 (the solver reads forces times the scale, torques times its square)."""
    got = {}
    for k in (1.0, 10.0, 0.1):
        pieces, names = packed_boxes(f"sop_scale_force_pieces_{str(k).replace('.', '_')}",
                                     [{"size": (1, 1, 1), "center": (0, 3, 0)}])
        sop = solver_sop(f"sop_scale_force_{str(k).replace('.', '_')}", geometry=pieces)
        set_parm(sop, ["gravity"], (0.0, 0.0, 0.0))
        set_parm(sop, ["usescale"], 1 if k != 1.0 else 0)
        set_parm(sop, ["scale"], k)
        forces = sop.node("dopnet/FORCES")
        wr = create(forces, "popwrangle", "push")
        set_parm(wr, ["snippet"], "v@force = {5000, 0, 0};\nv@torque = {0, 0, 300};")
        forces.node("PRESOLVE").setInput(0, wr)

        def sample(s, f):
            if f != 24:
                return None
            pt = s.geometry(3).points()[0]
            q = pt.attribValue("orient")
            return pt.position()[0], 2.0 * math.degrees(math.acos(min(1.0, abs(q[3]))))

        got[k] = play(sop, 24, sample)[24]
    base = got[1.0]
    ok = base is not None and base[0] > 0.01 and base[1] > 0.5 and all(
        got[k] is not None and abs(got[k][0] - base[0]) < 0.01 * base[0] + 1e-3
        and abs(got[k][1] - base[1]) < 0.02 * base[1] + 0.05 for k in (10.0, 0.1))
    return [Result("solver_sop_world_scale_forces", Result.PASS if ok else Result.FAIL,
                   "x moved and degrees turned after 1 s: " + ", ".join(
                       f"World Scale {k}: {got[k][0]:.4f} / {got[k][1]:.3f}" if got[k] else f"{k}: None" for k in got)
                   + " (expected the same in each, both above 0)")]


def test_solver_sop_world_scale_speed_limit():
    """A speedmax on the input points is in scene units under World Scale (`scale_attributes` scales it, as Bullet's
    scale_density_and_attribs): a box falling freely with speedmax 3 falls at 3 m/s with World Scale 1, 10 and 0.1
    (within 0.2 m/s: Box3D clamps after its step)."""
    got = {}
    for k in (1.0, 10.0, 0.1):
        tag = str(k).replace(".", "_")
        pieces, names = packed_boxes(f"sop_scale_limit_pieces_{tag}", [
            {"size": (1, 1, 1), "center": (0, 1000, 0), "attrs": {"active": 1, "speedmax": 3.0}}])
        sop = solver_sop(f"sop_scale_limit_{tag}", geometry=pieces)
        set_parm(sop, ["usescale"], 1 if k != 1.0 else 0)
        set_parm(sop, ["scale"], k)
        track = play(sop, 36, lambda s, f: named_positions(s.geometry(3)).get(names[0]) if f >= 35 else None)
        got[k] = abs(track[36][1] - track[35][1]) * hou.fps() if track[35] and track[36] else None
    ok = all(v is not None and abs(v - 3.0) < 0.2 for v in got.values())
    return [Result("solver_sop_world_scale_speed_limit", Result.PASS if ok else Result.FAIL,
                   "falls at " + ", ".join(f"World Scale {k}: {v if v is None else round(v, 3)} m/s"
                                           for k, v in got.items()) + " (expected 3 in each)")]


def test_solver_sop_world_scale_drag():
    """The drag and speed limit a POP writes on FORCES' PRESOLVE are in scene units under World Scale (the solver
    reads `airresist` times scale^(1 - dragexp), `targetv` and `speedmax` times scale): a box moving at 20 with no
    gravity, slowed by a POP Wrangle writing airresist 500 (a target velocity of 5 in the third case, a speedmax of 3
    and no drag in the fourth) every step, has the same speed after 1 s with World Scale 1, 10 and 0.1, for the
    quadratic and the linear drag. Without the scaling the speeds differ by the scale."""
    rows, ok = [], True
    for label, exponent, target, limit in (("quadratic", 2.0, None, None), ("linear", 1.0, None, None),
                                           ("quadratic to a target", 2.0, 5.0, None),
                                           ("speed limit", 2.0, None, 3.0)):
        got = {}
        for k in (1.0, 10.0, 0.1):
            tag = f"{str(k).replace('.', '_')}_{int(exponent)}_{int(target or 0)}_{int(limit or 0)}"
            pieces, names = packed_boxes(f"sop_scale_drag_pieces_{tag}", [{
                "size": (1, 1, 1), "center": (0, 1000, 0),
                "attrs": {"active": 1, "v": (20.0, 0.0, 0.0), "dragexp": exponent}}])
            sop = solver_sop(f"sop_scale_drag_{tag}", geometry=pieces)
            set_parm(sop, ["gravity"], (0.0, 0.0, 0.0))
            set_parm(sop, ["usescale"], 1 if k != 1.0 else 0)
            set_parm(sop, ["scale"], k)
            forces = sop.node("dopnet/FORCES")
            wr = create(forces, "popwrangle", "drag")
            set_parm(wr, ["snippet"], ("f@speedmax = %g;" % limit if limit else "f@airresist = 500;")
                     + (f"v@targetv = {{{target}, 0, 0}};" if target else ""))
            forces.node("PRESOLVE").setInput(0, wr)
            speed = play(sop, 24, lambda s, f: s.geometry(3).points()[0].attribValue("v") if f == 24 else None)[24]
            got[k] = speed[0] if speed else None
        base = got[1.0]
        good = base is not None and 1.0 < base < 19.0 and all(
            got[k] is not None and abs(got[k] - base) < 0.03 * base for k in (10.0, 0.1))
        ok = ok and good
        rows.append(f"{label}: speed after 1 s " + ", ".join(
            f"World Scale {k}: {v if v is None else round(v, 3)}" for k, v in got.items()))
    return [Result("solver_sop_world_scale_drag", Result.PASS if ok else Result.FAIL,
                   "; ".join(rows) + " (expected the same in each, below 19)")]


def test_solver_sop_world_scale_attribs():
    """`scale_attributes` scales every component of the vector point attributes it handles, and leaves the angular
    velocity alone: at World Scale 10 and 0.1 `tangentvelocity` (1, 2, 3), `bullet_primS` (0.5, 1, 0.25) and
    `bullet_primT` (0.1, 0.2, 0.3) come out times the scale (a float multiplies only a vector's first component in
    setpointattrib), `w` stays (4, 5, 6), and `density` (1000), `sleepthreshold` (0.05), `bullet_radius` (0.5) and
    `bullet_length` (2) come out divided by the cube and times the scale."""
    attrs = {"active": 1, "tangentvelocity": (1.0, 2.0, 3.0), "bullet_primS": (0.5, 1.0, 0.25),
             "bullet_primT": (0.1, 0.2, 0.3), "w": (4.0, 5.0, 6.0), "density": 1000.0, "sleepthreshold": 0.05,
             "bullet_radius": 0.5, "bullet_length": 2.0}
    rows, ok = [], True
    for k in (10.0, 0.1):
        tag = str(k).replace(".", "_")
        pieces, names = packed_boxes(f"sop_scale_attribs_pieces_{tag}", [
            {"size": (1, 1, 1), "center": (0, 1000, 0), "attrs": attrs}])
        sop = solver_sop(f"sop_scale_attribs_{tag}", geometry=pieces)
        set_parm(sop, ["usescale"], 1)
        set_parm(sop, ["scale"], k)
        hou.setFrame(2)
        point = sop.node("scale_attributes").geometry().points()[0]
        want = {"tangentvelocity": tuple(c * k for c in (1.0, 2.0, 3.0)),
                "bullet_primS": tuple(c * k for c in (0.5, 1.0, 0.25)),
                "bullet_primT": tuple(c * k for c in (0.1, 0.2, 0.3)), "w": (4.0, 5.0, 6.0),
                "density": 1000.0 / k ** 3, "sleepthreshold": 0.05 * k, "bullet_radius": 0.5 * k,
                "bullet_length": 2.0 * k}
        bad = []
        for name, expected in want.items():
            got = point.attribValue(name)
            got = tuple(got) if isinstance(expected, tuple) else (got,)
            expected = expected if isinstance(expected, tuple) else (expected,)
            if not all(abs(a - b) <= 1e-5 * max(1.0, abs(b)) for a, b in zip(got, expected)):
                bad.append(f"{name} {got} (expected {expected})")
        ok = ok and not bad
        rows.append(f"World Scale {k:g}: " + ("all as expected" if not bad else "; ".join(bad)))
    return [Result("solver_sop_world_scale_attribs", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def test_solver_sop_world_scale_outputs():
    """The outputs are in the input's units under World Scale 10 and 0.1, in every component: a box thrown with `v`
    (1, 2, 3) and no gravity keeps that `v` and its `pivot` (the rest position) stays at its centre (3, 4, 5) on the
    simulation points; a box dropped on the ground gives impact records whose `position` is the scene's (on the
    ground under the 1 m box: y about 0, x and z within 0.5)."""
    rows, ok = [], True
    for k in (10.0, 0.1):
        tag = str(k).replace(".", "_")
        pieces, names = packed_boxes(f"sop_scale_out_pieces_{tag}", [
            {"size": (1, 1, 1), "center": (3.0, 4.0, 5.0), "attrs": {"active": 1, "v": (1.0, 2.0, 3.0)}}])
        sop = solver_sop(f"sop_scale_out_{tag}", geometry=pieces)
        set_parm(sop, ["gravity"], (0.0, 0.0, 0.0))
        set_parm(sop, ["usescale"], 1)
        set_parm(sop, ["scale"], k)

        def sample(s, f):
            if f != 6:
                return None
            pt = s.geometry(3).points()[0]
            return tuple(pt.attribValue("v")), tuple(pt.attribValue("pivot"))

        v, pivot = play(sop, 6, sample)[6]
        bad = [f"{name} {got} (expected {want})" for name, got, want in (("v", v, (1.0, 2.0, 3.0)),
                                                                          ("pivot", pivot, (3.0, 4.0, 5.0)))
               if not all(abs(a - b) < 0.02 * max(1.0, abs(b)) for a, b in zip(got, want))]
        pieces, names = packed_boxes(f"sop_scale_imp_pieces_{tag}", [{"size": (1, 1, 1), "center": (0, 1.0, 0)}])
        ground, _ = packed_boxes(f"sop_scale_imp_ground_{tag}", [GROUND])
        sop = solver_sop(f"sop_scale_imp_{tag}", geometry=pieces, collision=ground)
        set_parm(sop, ["addimpact"], 1)
        set_parm(sop, ["usescale"], 1)
        set_parm(sop, ["scale"], k)
        impacts = sop.node("IMPACTS")
        records = play(sop, 24, lambda s, f: [tuple(p.attribValue("position")) for p in impacts.geometry().points()]
                       if impacts is not None and f > 1 else [])
        found = [pos for frame in records.values() for pos in frame]
        if not found:
            bad.append("no impact records")
        elif any(abs(pos[0]) > 0.7 or abs(pos[1]) > 0.1 or abs(pos[2]) > 0.7 for pos in found):
            worst = max(found, key=lambda pos: max(abs(c) for c in pos))
            bad.append(f"impact position {worst} (expected within the box's 1 m square on the ground)")
        ok = ok and not bad
        rows.append(f"World Scale {k:g}: " + ("all as expected" if not bad else "; ".join(bad)))
    return [Result("solver_sop_world_scale_outputs", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def test_solver_sop_world_scale():
    """World Scale (RBD Bullet Solver's Bullet World Scale) leaves results in scene units: a box dropped
    from y = 3 is at the same height after 0.5 s with World Scale 1, 10 and 0.1 (free fall: gravity
    follows the scale), and rests on the ground at y = 0.5 after 3 s; the simulation points come back
    unscaled."""
    pieces, names = packed_boxes("sop_scale_pieces", [{"size": (1, 1, 1), "center": (0, 3, 0)}])
    ground, _ = packed_boxes("sop_scale_ground", [GROUND])
    got = {}
    for k in (1.0, 10.0, 0.1):
        sop = solver_sop(f"sop_world_scale_{str(k).replace('.', '_')}", geometry=pieces, collision=ground)
        set_parm(sop, ["usescale"], 1 if k != 1.0 else 0)
        set_parm(sop, ["scale"], k)

        def sample(s, f):
            if f not in (12, 72):
                return None
            return named_positions(s.geometry(3)).get(names[0])

        track = play(sop, 72, sample)
        got[k] = (track[12][1] if track[12] else None, track[72][1] if track[72] else None)
    base = got[1.0][0]
    falls = [got[k][0] for k in (10.0, 0.1)]
    rests = [got[k][1] for k in got]
    ok = base is not None and all(f is not None and abs(f - base) < 1e-3 for f in falls) and \
        all(r is not None and abs(r - 0.5) < 0.05 for r in rests)
    return [Result("solver_sop_world_scale", Result.PASS if ok else Result.FAIL,
                   "height after 0.5 s / 3 s: " + ", ".join(
                       f"World Scale {k}: {got[k][0]:.4f} / {got[k][1]:.3f}" if None not in got[k] else f"{k}: None"
                       for k in got) + " (expected the same fall in each, resting at 0.5)")]


TESTS = {
    "solver_sop_world_scale": test_solver_sop_world_scale,
    "solver_sop_world_scale_forces": test_solver_sop_world_scale_forces,
    "solver_sop_world_scale_speed_limit": test_solver_sop_world_scale_speed_limit,
    "solver_sop_world_scale_drag": test_solver_sop_world_scale_drag,
    "solver_sop_world_scale_attribs": test_solver_sop_world_scale_attribs,
    "solver_sop_world_scale_outputs": test_solver_sop_world_scale_outputs,
}
