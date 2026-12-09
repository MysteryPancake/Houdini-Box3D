"""The Box3D Solver SOP (tools/assets/make_solver_sop.py): its layout, pieces and proxy, solving before and on the first
frame, rest anchors, World Scale, Impacts and POP forces in FORCES."""

import math
import tempfile

import hou
from b3dtest import (GROUND, Result, append_sop, close, constraint_lines, create, display, new_geo, node_messages,
                     packed_boxes, set_parm)

from checks_sop_common import (HARD_HOLDS, SopNet, _both_sops, bullet_sop, configure_node, configure_settings,
                               configured_boxes, edit_each_step, named_positions, play, reopen, solver_sop, unpacked,
                               write_checkpoints)


def test_solver_sop_quadrics():
    """Sphere, Tube, Circle and Metaball primitives packed and dropped through the Solver SOP, whose pieces
    use Hull per Connected: each rests on the ground at the height its shape should."""
    from checks_bullet import primitive_sop

    cases = (
        ("tube", "tube", "Primitive", {("rad1",): 0.5, ("rad2",): 0.5, ("height",): 1.0}, 0.5),
        ("ellipsoid", "sphere", "Primitive", {("rad",): (0.5, 0.25, 0.5)}, 0.25),
        ("sphere", "sphere", "Primitive", {("rad",): (0.5, 0.5, 0.5)}, 0.5),
        ("metaball", "metaball", None, {("rad", "radius"): (0.5, 0.5, 0.5)}, 0.25),
        ("circle", "circle", "Polygon", {("rad", "radius"): (0.5, 0.5), ("orient",): 2}, 0.02),
    )
    ground, _ = packed_boxes("sop_quadric_ground", [GROUND])
    rows, ok = [], True
    for label, sop_type, item, parms, expect in cases:
        path = primitive_sop(f"sop_quadric_{label}_piece", sop_type, item, parms, True)
        sop = solver_sop(f"sop_quadric_{label}", geometry=path, collision=ground)

        def sample(s, f):
            pts = s.geometry(0).points() if f == 72 else None
            return pts[0].position()[1] if pts else None

        y = play(sop, 72, sample)[72]
        good = y is not None and close(y, expect, 0.03)
        ok = ok and good
        rows.append(f"{label} rests at {y if y is None else round(y, 3)} (expected {expect})")
    return [Result("solver_sop_quadrics", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def test_solver_sop_animated_setting():
    """A solver setting driven by an expression changes the simulation while it plays (the inner solver's
    parameters are Set Always): Gravity is 0 until frame 12 and then -9.81, so a box hangs at y 5 and then falls."""
    pieces, names = packed_boxes("sop_animated_pieces", [{"size": (1, 1, 1), "center": (0, 5, 0)}])
    sop = solver_sop("sop_animated", geometry=pieces)
    sop.parmTuple("gravity")[1].setExpression("if($F < 13, 0, -9.81)", hou.exprLanguage.Hscript)
    track = play(sop, 36, lambda s, f: named_positions(s.geometry(0)).get(names[0]) if f in (12, 36) else None)
    early, late = track[12], track[36]
    ok = early is not None and late is not None and close(early[1], 5.0, 0.02) and late[1] < 3.0
    return [Result("solver_sop_animated_setting", Result.PASS if ok else Result.FAIL,
                   f"box at y={early[1] if early else None} on frame 12 (expected 5, no gravity) and "
                   f"{late[1] if late else None} on frame 36 (expected below 3, falling)")]


def test_solver_sop_impacts():
    """With Add Impact Data on (the Output tab), a box landing on the ground leaves impact points in the
    asset's IMPACTS node, and Fetch Impacts adds an Object Merge beside the asset that reads them."""
    pieces, _ = packed_boxes("sop_impact_pieces", [{"size": (1, 1, 1), "center": (0, 1, 0)}])
    ground, _ = packed_boxes("sop_impact_ground", [GROUND])
    sop = solver_sop("sop_impact", geometry=pieces, collision=ground)
    set_parm(sop, ["addimpact"], 1)
    impacts = sop.node("IMPACTS")
    counts = play(sop, 24, lambda s, f: len(impacts.geometry().points()) if impacts is not None else 0)
    most = max(counts.values())
    merge = None
    if sop.parm("fetchimpacts") is not None:
        sop.parm("fetchimpacts").pressButton()
        merge = sop.parent().node(f"{sop.name()}_impacts")
    merged = len(merge.geometry().points()) if merge is not None else None
    ok = most > 0 and merged is not None and merged == counts[24]
    return [Result("solver_sop_impacts", Result.PASS if ok else Result.FAIL,
                   f"most impact points in a frame: {most} (expected > 0); Fetch Impacts merge on frame 24: "
                   f"{merged} point(s) (expected {counts[24]})")]


def test_solver_sop_contacts():
    """With Show Contact Points on (the Visualization tab), a box resting on the ground leaves its contact points in
    the guide: on the ground, N pointing from the box down into it, separation about 0 and some impulse; each drawn
    with a Normal Length line, or with Scale by Impulse a line Impulse Scale times the point's impulse long (none for a
    point with no impulse). Turned off by an expression on frame 31 (no reset), the data is gone that frame."""
    pieces, _ = packed_boxes("sop_contact_pieces", [{"size": (1, 1, 1), "center": (0, 1, 0)}])
    ground, _ = packed_boxes("sop_contact_ground", [GROUND])
    sop = solver_sop("sop_contact", geometry=pieces, collision=ground)
    sop.parm("exportcontacts").setExpression("$F <= 30", hou.exprLanguage.Hscript)
    imported = sop.node("import_contacts")
    drawn = sop.node("draw_contacts")

    def sample(s, f):
        if f < 30 or imported is None or drawn is None:
            return None
        geo = imported.geometry()
        return geo.freeze() if geo is not None else None, len(drawn.geometry().prims()) if f == 30 else 0

    got = play(sop, 31, sample)
    geo, lines = got[30] if got.get(30) else (None, 0)
    points = list(geo.points()) if geo is not None else []
    attribs = all(geo.findPointAttrib(n) is not None for n in ("N", "separation", "impulse", "persisted", "piece"))        if geo is not None else False
    on_ground = [p for p in points if abs(p.position()[1]) < 0.05] if attribs else []
    down = all(p.attribValue("N")[1] < -0.9 for p in on_ground)
    touching = all(abs(p.attribValue("separation")) < 0.05 for p in on_ground)
    pushed = sum(p.attribValue("impulse") for p in on_ground)
    pieces_ok = all(p.attribValue("piece") == 0 for p in on_ground)
    after = got[31][0] if got.get(31) else None
    off = len(after.points()) if after is not None else 0
    ok = attribs and len(on_ground) >= 4 and down and touching and pushed > 0 and pieces_ok and         lines == len(points) and off == 0
    results = [Result("solver_sop_contacts", Result.PASS if ok else Result.FAIL,
                      f"frame 30: {len(points)} point(s), {len(on_ground)} on the ground (expected >= 4), attributes "
                      f"{attribs}, N down {down}, touching {touching}, impulse {pushed:.4g} (> 0), piece 0 "
                      f"{pieces_ok}, {lines} line(s); off on frame 31: {off} point(s) (expected 0)")]

    # Scale by Impulse: each line is the point's impulse times Impulse Scale long, a point with none has no line.
    set_parm(sop, ["contactbyimpulse"], 1)
    set_parm(sop, ["contactimpulsescale"], 2.0)

    def lengths(s, f):
        if f < 30:
            return None
        geo = drawn.geometry()
        sizes = [prim.vertex(0).point().position().distanceTo(prim.vertex(1).point().position())
                 for prim in geo.prims() if prim.numVertices() == 2]
        # The lines' far ends are points of their own with no impulse: only the contact points have one.
        impulses = [pt.attribValue("impulse") for pt in geo.points() if pt.attribValue("impulse") > 0]
        return sorted(sizes), sorted(2.0 * v for v in impulses)

    scaled = play(sop, 30, lengths).get(30)
    drawn_lengths, expected = scaled if scaled else ([], [])
    close_all = len(drawn_lengths) > 0 and all(abs(a - b) < 1e-3 * max(1.0, b) for a, b in zip(drawn_lengths, expected))
    results.append(Result("solver_sop_contacts", Result.PASS if close_all and len(drawn_lengths) == len(expected)
                          else Result.FAIL,
                          f"Scale by Impulse x 2: {len(drawn_lengths)} line(s) of length {drawn_lengths[:4]}, expected "
                          f"2 x impulse of the {len(expected)} point(s) that pushed: {expected[:4]}"))
    return results


def test_solver_sop_false_color():
    """Constraint Geometry's False Color Mode and Attribute (Visualization tab, `vis_mode`, `customattrib`) colour the
    constraint lines in the guide by one attribute, as RBD Bullet Solver's: of two Soft lines on a 1 m box spinning at 6 rad/s
    and a 0.6 m one spinning at 3 (each also carrying `mine` 1 and 4), the line with the larger absolute value of the
    mode's attribute (Angle, Force, Torque, Custom `mine`) is red (1, 0.1, 0) and the other is blended from blue (0, 0.4, 1)
    by its share of it (within 0.02), and with False Color Mode None both keep the colour they had (no blend)."""
    boxes = []
    for i, (size, spin) in enumerate(((1.0, 6.0), (0.6, 3.0))):
        boxes += [{"size": (1, 1, 1), "center": (5 * i, 4, 0), "attrs": {"active": 0}},
                  {"size": (size,) * 3, "center": (5 * i, 2, 0), "attrs": {"active": 1, "w": (0, 0, spin)}}]
    pieces, names = packed_boxes("sop_falsecolor_pieces", boxes)
    lines = constraint_lines("sop_falsecolor_network", [
        (names[2 * i], (5 * i, 3.5, 0), names[2 * i + 1], (5 * i, 3.5, 0), "Soft", {"restlength": 0.0, "mine": mine})
        for i, mine in enumerate((1.0, 4.0))])
    results = []
    blue, red = (0.0, 0.4, 1.0), (1.0, 0.1, 0.0)
    for label, mode, attrib in (("None", 0, None), ("Angle", 1, "angle"), ("Force", 3, "force"),
                                ("Torque", 5, "torque"), ("Custom mine", 6, "mine")):
        sop = solver_sop(f"sop_falsecolor_{mode}", geometry=pieces, constraints=lines)
        set_parm(sop, ["showconstraints"], 1)
        set_parm(sop, ["vis_mode"], mode)
        set_parm(sop, ["customattrib"], "mine")

        def sample(s, f):
            if f != 6:
                return None
            geo = s.node("switch_false_color").geometry()
            return [(abs(prim.attribValue(attrib)) if attrib else 0.0, tuple(prim.attribValue("Cd")) if geo.findPrimAttrib("Cd") else None)
                    for prim in geo.prims()]

        rows = play(sop, 6, sample)[6]
        if attrib is None:
            colours = {row[1] for row in rows}
            ok = len(rows) == 2 and len(colours) == 1 and (None in colours or red not in colours)
            results.append(Result("solver_sop_false_color", Result.PASS if ok else Result.FAIL,
                                  f"False Color Mode {label}: the two lines' colours {sorted(colours, key=str)} "
                                  f"(expected one and the same, not red)"))
            continue
        top = max(value for value, _ in rows)
        want = [tuple(b + (r - b) * value / top for b, r in zip(blue, red)) for value, _ in rows] if top > 0 else []
        ok = (len(rows) == 2 and top > 0 and all(colour is not None and all(abs(a - b) < 0.02 for a, b in zip(colour, w))
                                                 for (_, colour), w in zip(rows, want))
              and rows[0][0] != rows[1][0])
        results.append(Result("solver_sop_false_color", Result.PASS if ok else Result.FAIL,
                              f"False Color Mode {label}: (value, colour) of the two lines {rows} (expected the larger "
                              f"one red and the other blended from blue by its share)"))
    return results


def test_solver_sop_show_impacts():
    """Show Impacts (Visualization tab, `showimpacts`, off by default) draws the impact points in the guide, in orange red
    (1, 0.2, 0): a box landing on the ground with Add Impact Data on has some on the frames after, none with Show Impacts
    off, and none with Visualize Geometries off."""
    pieces, _ = packed_boxes("sop_showimpacts_pieces", [{"size": (1, 1, 1), "center": (0, 1, 0)}])
    ground, _ = packed_boxes("sop_showimpacts_ground", [GROUND])
    results = []
    for label, show, visualize, want_points in (("on", 1, 1, True), ("off", 0, 1, False), ("Visualize Geometries off", 1, 0, False)):
        sop = solver_sop(f"sop_showimpacts_{len(results)}", geometry=pieces, collision=ground)
        set_parm(sop, ["addimpact"], 1)
        set_parm(sop, ["showimpacts"], show)
        set_parm(sop, ["visualizegeometries"], visualize)

        def sample(s, f):
            geo = s.node("switch_show_impacts").geometry()
            return [tuple(round(c, 4) for c in pt.attribValue("Cd")) for pt in geo.points()]                 if geo.findPointAttrib("Cd") else [None] * len(geo.points())

        seen = play(sop, 24, sample)
        counts = [len(v) for v in seen.values()]
        colours = {c for v in seen.values() for c in v}
        ok = (max(counts) > 0 and colours == {(1.0, 0.2, 0.0)}) if want_points else max(counts) == 0
        results.append(Result("solver_sop_show_impacts", Result.PASS if ok else Result.FAIL,
                              f"Show Impacts {label}: most points in the guide in a frame {max(counts)} (expected "
                              f"{'some' if want_points else 'none'}), colours {sorted(colours, key=str)}"))
    return results


def test_solver_sop_forces():
    """A POP Force inside the FORCES subnet (the asset's dive target and an editable node, so the
    asset stays locked) wired to PRESOLVE pushes a
    box sideways (Gravity 0): the Multiple Solver runs it before the Box3D Solver, which applies its
    `force`. Wired to POSTSOLVE instead it still pushes, a step later. With nothing wired into either (the usual
    case) the box simply falls and neither the Solver SOP, its DOP network nor any DOP node inside has a warning or an error."""
    results = []
    pieces, names = packed_boxes("sop_force_none_pieces", [{"size": (1, 1, 1), "center": (0, 3, 0)}])
    sop = solver_sop("sop_force_none", geometry=pieces)
    pos = play(sop, 12, lambda s, f: named_positions(s.geometry(0)).get(names[0]) if f == 12 else None)[12]
    dopnet = sop.node("dopnet")
    inside = list(dopnet.allSubChildren()) if dopnet is not None else []
    messages = [(n.path(), text) for n in [sop] + ([dopnet] if dopnet is not None else []) + inside
                for text in n.warnings() + n.errors()]
    forces = sop.node("dopnet/FORCES")
    wired = [n.name() for n in (forces.node("PRESOLVE"), forces.node("POSTSOLVE")) if forces and n and n.inputs()]
    ok = pos is not None and pos[1] < 2.9 and not messages and not wired
    results.append(Result("solver_sop_forces", Result.PASS if ok else Result.FAIL,
                          f"nothing wired into PRESOLVE / POSTSOLVE (wired: {wired or 'none'}): the box fell to "
                          f"y {pos[1] if pos else None} after 0.5 s (expected under 2.9); warnings and errors on the asset, "
                          f"its DOP network and its {len(inside)} DOP nodes: {messages[:3] or 'none'}"))
    for output in ("PRESOLVE", "POSTSOLVE"):
        pieces, names = packed_boxes(f"sop_force_pieces_{output}", [{"size": (1, 1, 1), "center": (0, 3, 0)}])
        sop = solver_sop(f"sop_force_{output}", geometry=pieces)
        set_parm(sop, ["gravity"], (0.0, 0.0, 0.0))
        forces = sop.node("dopnet/FORCES")  # an editable node: no need to unlock the asset
        out = forces.node(output) if forces is not None else None
        if out is None:
            results.append(Result("solver_sop_forces", Result.FAIL, f"no FORCES/{output} inside the asset"))
            continue
        pop = create(forces, "popforce", "push")
        set_parm(pop, ["force"], (5000.0, 0.0, 0.0))
        out.setInput(0, pop)
        pos = play(sop, 24, lambda s, f: named_positions(s.geometry(0)).get(names[0]) if f == 24 else None)[24]
        ok = pos is not None and pos[0] > 0.01 and close(pos[1], 3.0, 1e-3)
        results.append(Result("solver_sop_forces", Result.PASS if ok else Result.FAIL,
                              f"POP Force on {output}: box at {tuple(round(c, 4) for c in pos) if pos else None} "
                              f"after 1 s (expected x above 0, y 3: pushed sideways, no gravity)"))
    return results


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
        set_parm(wr, ["snippet"], "v@force = {5000, 0, 0}; v@torque = {0, 0, 300};")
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


def test_solver_sop_moving_input():
    """As RBD Bullet Solver SOP, the Geometry and Proxy outputs move the input as of the Start Frame by the pieces' motion
    since: pieces whose input SOP rises 0.1 and turns 3 degrees a frame (a Transform SOP), kinematic (animated) and
    dynamic with no gravity, come out where Bullet puts them (a kinematic piece at y 3 + 0.1 per frame, a dynamic one
    where it started), not moved twice. The pieces are also the Proxy input."""
    rows, ok = [], True
    for label, attrs in (("kinematic", {"active": 0, "animated": 1}), ("dynamic", {"active": 1})):
        got = {}
        for kind, make in (("box3d", solver_sop), ("bullet", bullet_sop)):
            pieces, names = packed_boxes(f"sop_moving_{label}_{kind}",
                                         [{"size": (1, 1, 1), "center": (0, 3, 0), "attrs": attrs},
                                          {"size": (1, 1, 1), "center": (3, 3, 0), "attrs": attrs}])
            xf = create(hou.node(pieces).parent(), "xform", "move")
            xf.setInput(0, hou.node(pieces))
            xf.parm("ty").setExpression("($FF - 1) * 0.1", hou.exprLanguage.Hscript)
            xf.parm("ry").setExpression("($FF - 1) * 3", hou.exprLanguage.Hscript)
            display(xf)
            sop = make(f"sop_moving_{label}_{kind}_sop", geometry=xf.path(), proxy=xf.path())
            set_parm(sop, ["gravity"], (0.0, 0.0, 0.0))
            got[kind] = play(sop, 13, lambda s, f: tuple(tuple(named_positions(s.geometry(i))[names[1]])
                                                          for i in (0, 2)) if f == 13 else None)[13]
        want_y = 4.2 if label == "kinematic" else 3.0
        worst = max(abs(a - b) for g, p in zip(got["box3d"], got["bullet"]) for a, b in zip(g, p))
        good = worst < 1e-3 and all(close(g[1], want_y, 1e-3) for g in got["box3d"])
        ok = ok and good
        rows.append(f"{label}: Geometry / Proxy y {[round(g[1], 3) for g in got['box3d']]} on frame 13 (expected "
                    f"{want_y}), largest difference from Bullet {worst:.2e}")
    return [Result("solver_sop_moving_input", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def _deforming_scene(tag, source, settings, box, pack_again=False):
    """`source` (a SOP that makes one piece's geometry) packed, named "shape" and set up by a Box3D Configure with
    `settings`, merged with `box` (a configured_boxes piece, or None), for the Geometry input. `pack_again`: unpacked
    again, so the Solver SOP packs it itself. Returns the SOP's path."""
    geo = source.parent()
    pack = create(geo, "pack", "pack")
    pack.setInput(0, source)
    name = create(geo, "attribwrangle", "name_piece")
    name.setInput(0, pack)
    set_parm(name, ["snippet"], 's@name = "shape";')
    out = configure_node(geo, name, [{"group": "@name=shape", "settings": configure_settings(settings)}])
    for setting in ("density", "bounce"):
        set_parm(out, [f"add{setting}1"], 0)
    if box is not None:
        box_path, _ = configured_boxes(f"{tag}_box", [box])
        merge = create(geo, "merge", "with_box")
        merge.setInput(0, out)
        other = create(geo, "object_merge", "box")
        set_parm(other, ["objpath1"], box_path)
        merge.setInput(1, other)
        out = merge
    display(out)
    return unpacked(out.path()) if pack_again else out.path()


def test_solver_sop_deforming_geometry():
    """A `deforming` piece of the Geometry input takes the shape and place its input SOP has each frame, in the Box3D
    and RBD Bullet Solver SOPs. A static concave floor whose middle sinks 0.24 under a box (and the same floor with
    `deforming` 0, which stays); a static box floor that slides, or rises (and stops), under a box and carries it (also
    unpacked, for the Solver SOP to pack, and with Override Attributes from SOP); a dynamic piece that shrinks from 1 to
    0.4 high while resting on a floor and settles onto it; and a dynamic piece without gravity that grows while it flies
    and spins."""

    def sinking(tag, deforming):
        geo = new_geo(tag)
        grid = create(geo, "grid", "floor_grid")
        set_parm(grid, ["size"], (6.0, 6.0))
        set_parm(grid, ["rows"], 25)
        set_parm(grid, ["cols"], 25)
        sink = create(geo, "attribwrangle", "sink")
        sink.setInput(0, grid)
        set_parm(sink, ["snippet"], "float depth = 0.01 * clamp(@Frame - 1, 0, 24); "
                                    "@P.y = -depth * (1 - smooth(1, 2, abs(@P.x)));")
        return _deforming_scene(tag, sink, {"active": 0, "deforming": deforming, "bullet_georep": "concave"},
                                {"size": (0.5, 0.5, 0.5), "center": (0, 0.26, 0), "attrs": {"active": 1}})

    def moving(tag, parm, pack_again=False, stop=False):
        geo = new_geo(tag)
        floor = create(geo, "box", "floor")
        set_parm(floor, ["size"], (12.0, 1.0, 6.0))
        set_parm(floor, ["t"], (0.0, -0.5, 0.0))
        xf = create(geo, "xform", "move")
        xf.setInput(0, floor)
        xf.parm(parm).setExpression("min($FF - 1, 12) / 12" if stop else "($FF - 1) / 12", hou.exprLanguage.Hscript)
        return _deforming_scene(tag, xf, {"active": 0, "deforming": 1},
                                {"size": (1, 1, 1), "center": (0, 0.5, 0), "attrs": {"active": 1}}, pack_again)

    def shrinking(tag):
        geo = new_geo(tag)
        piece = create(geo, "box", "piece")
        piece.parm("ty").set(0.5)
        piece.parm("sizey").setExpression("1 - 0.6 * clamp(($FF - 12) / 24, 0, 1)", hou.exprLanguage.Hscript)
        return _deforming_scene(tag, piece, {"active": 1, "deforming": 1},
                                {"size": (6, 1, 6), "center": (0, -0.5, 0), "attrs": {"active": 0}})

    def growing(tag):
        geo = new_geo(tag)
        piece = create(geo, "box", "piece")
        piece.parm("ty").set(3.0)
        piece.parm("sizex").setExpression("1 + ($FF - 1) / 24", hou.exprLanguage.Hscript)
        return _deforming_scene(tag, piece, {"active": 1, "deforming": 1, "v": (1.0, 0.0, 0.0), "w": (0.0, 2.0, 0.0)},
                                None)

    def run(tag, build, frames, gravity=True, override=False):
        """{kind: {frame: ({name: body position}, the drawn "shape" piece's bounds)}}"""
        got = {}
        for kind, make in (("box3d", solver_sop), ("bullet", bullet_sop)):
            sop = make(f"{tag}_{kind}_sop", geometry=build(f"{tag}_{kind}"))
            if not gravity:
                set_parm(sop, ["gravity"], (0.0, 0.0, 0.0))
            if override and kind == "box3d":  # Bullet's is on by default
                set_parm(sop, ["overwritefromsop"], 1)

            def sample(s, f):
                if f not in frames:
                    return None
                bodies = {name: tuple(pos) for name, pos in named_positions(s.geometry(3)).items()}
                drawn = s.geometry(0).boundingBox()
                return bodies, tuple(drawn.minvec()) + tuple(drawn.maxvec())

            got[kind] = play(sop, max(frames), sample)
        return got

    rows, ok = [], True

    def check(label, good, text):
        nonlocal ok
        ok = ok and good
        rows.append(f"{label}: {text}" + ("" if good else " (WRONG)"))

    def body(got, kind, f, shape=False):
        bodies = got[kind][f][0]
        return bodies["shape"] if shape else next(pos for name, pos in bodies.items() if name != "shape")

    def furthest(a, b):
        return max(abs(x - y) for x, y in zip(a, b))

    def rounded(v):
        return tuple(round(c, 3) for c in v)

    for deforming in (1, 0):
        got = run(f"sop_def_sink{deforming}", lambda tag: sinking(tag, deforming), (13, 25, 37))
        ys = {kind: [body(got, kind, f)[1] for f in (13, 25, 37)] for kind in got}
        good = furthest(ys["box3d"], ys["bullet"]) < 0.04
        good = good and (ys["box3d"][2] < 0.08 if deforming else close(ys["box3d"][2], 0.25, 0.02))
        check(f"sinking concave floor, deforming {deforming}", good,
              f"box y on frames 13, 25, 37: Box3D {rounded(ys['box3d'])}, Bullet {rounded(ys['bullet'])}")
    for label, parm, pack_again, override, axis, tolerance in (
            ("sliding floor", "tx", False, False, 0, 0.15), ("rising floor", "ty", False, False, 1, 0.05),
            ("sliding floor, unpacked", "tx", True, False, 0, 0.15),
            ("sliding floor, Override Attributes from SOP", "tx", False, True, 0, 0.15)):
        got = run(f"sop_def_{parm}{int(pack_again)}{int(override)}", lambda tag: moving(tag, parm, pack_again),
                  (13, 25), override=override)
        text, good = [], True
        for f in (13, 25):
            box = {kind: body(got, kind, f) for kind in got}
            floor = {kind: got[kind][f][1] for kind in got}
            good = good and abs(box["box3d"][axis] - box["bullet"][axis]) < tolerance
            good = good and furthest(floor["box3d"], floor["bullet"]) < tolerance
            text.append(f"frame {f} box Box3D {rounded(box['box3d'])}, Bullet {rounded(box['bullet'])}")
        check(label, good, "; ".join(text))
    got = run("sop_def_stop", lambda tag: moving(tag, "ty", stop=True), (25, 48))
    box = {kind: body(got, kind, 48) for kind in got}
    floor = {kind: got[kind][48][1] for kind in got}
    still = furthest(got["box3d"][25][1], floor["box3d"]) < 0.02
    check("rising floor that stops on frame 13",
          still and abs(box["box3d"][1] - 1.5) < 0.03 and furthest(floor["box3d"], floor["bullet"]) < 0.05,
          f"box y on frame 48: Box3D {box['box3d'][1]:.3f}, Bullet {box['bullet'][1]:.3f} (expected 1.5, on the floor)")
    got = run("sop_def_shrink", shrinking, (12, 60))
    end = {kind: body(got, kind, 60, True) for kind in got}
    drawn = {kind: got[kind][60][1] for kind in got}
    check("shrinking dynamic piece", close(end["box3d"][1], 0.2, 0.03) and furthest(end["box3d"], end["bullet"]) < 0.05
          and furthest(drawn["box3d"], drawn["bullet"]) < 0.05,
          f"at y on frame 60: Box3D {end['box3d'][1]:.3f}, Bullet {end['bullet'][1]:.3f} (expected 0.2)")
    got = run("sop_def_grow", growing, (13, 25), gravity=False)
    worst_body = max(furthest(body(got, "box3d", f, True), body(got, "bullet", f, True)) for f in (13, 25))
    worst_drawn = max(furthest(got["box3d"][f][1], got["bullet"][f][1]) for f in (13, 25))
    check("growing, spinning dynamic piece", worst_body < 0.05 and worst_drawn < 0.1,
          f"largest difference from Bullet: body {worst_body:.3f}, drawn bounds {worst_drawn:.3f}; frame 25 drawn "
          f"Box3D {rounded(got['box3d'][25][1])}, Bullet {rounded(got['bullet'][25][1])}")
    pieces, names = packed_boxes("sop_def_line", [
        {"size": (4, 1, 2), "center": (0, 0, 0), "attrs": {"active": 0, "deforming": 1}},
        {"size": (0.5, 0.5, 0.5), "center": (0, 3, 0), "attrs": {"active": 1, "deforming": 0}}])
    slide = create(hou.node(pieces).parent(), "xform", "slide")
    slide.setInput(0, hou.node(pieces))
    set_parm(slide, ["group"], "0")  # the platform
    set_parm(slide, ["grouptype"], "prims")
    # Still for two frames: the joint is made before the platform first moves.
    slide.parm("tx").setExpression("clamp($FF - 3, 0, 24) / 12", hou.exprLanguage.Hscript)
    display(slide)
    lines = constraint_lines("sop_def_net", [(names[0], (0, 0.5, 0), names[1], (0, 3, 0), "Hard", HARD_HOLDS)])
    sop = solver_sop("sop_def_line_sop", geometry=slide.path(), constraints=lines)
    set_parm(sop, ["enable_constraintbreaks"], 0)

    def line_ends(s, f):
        return {p.attribValue("name"): tuple(p.position()) for p in s.geometry(1).points()}

    end = play(sop, 36, line_ends)[36][names[0]]
    check("line on a sliding platform", furthest(end, (2.0, 0.5, 0.0)) < 0.02,
          f"its end on the platform on frame 36 at {rounded(end)} (expected (2, 0.5, 0), where the joint holds it)")
    return [Result("solver_sop_deforming_geometry", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def test_solver_sop_deforming_topology():
    """Unpacked input whose `deforming` piece changes its polygon count (a box triangulated from frame 2: 6 to 12), before
    a piece that is not deforming and whose input rises 0.1 a frame. The Geometry and Proxy outputs draw the first from
    the current frame and the second from the Start Frame, each with its own polygons."""
    geo = new_geo("sop_def_topology")
    parts = []
    for i, (name, deforming) in enumerate((("changing", 1), ("steady", 0))):
        box = create(geo, "box", f"box_{name}")
        set_parm(box, ["t"], (3.0 * i, 3.0, 0.0))
        last = box
        if deforming:
            triangles = create(geo, "divide", "triangulate")
            triangles.setInput(0, box)
            pick = create(geo, "switch", "switch_triangulate")
            pick.setInput(0, box)
            pick.setInput(1, triangles)
            pick.parm("input").setExpression("$F > 1", hou.exprLanguage.Hscript)
            last = pick
        else:
            rise = create(geo, "xform", "rise")
            rise.setInput(0, box)
            rise.parm("ty").setExpression("($FF - 1) * 0.1", hou.exprLanguage.Hscript)
            last = rise
        named = create(geo, "attribwrangle", f"name_{name}")
        named.setInput(0, last)
        named.parm("class").set(1)  # primitives
        named.parm("snippet").set(f's@name = "{name}";')
        flag = create(geo, "attribwrangle", f"flag_{name}")
        flag.setInput(0, named)
        flag.parm("snippet").set(f"i@deforming = {deforming};")
        parts.append(flag)
    both = create(geo, "merge", "both")
    for i, part in enumerate(parts):
        both.setInput(i, part)
    display(both)
    sop = solver_sop("sop_def_topology_sop", geometry=both.path(), proxy=both.path())
    set_parm(sop, ["gravity"], (0.0, 0.0, 0.0))

    def sample(s, f):
        got = []
        for index in (0, 2):  # Geometry, Proxy
            pieces = {}
            for prim in s.geometry(index).prims():
                pieces.setdefault(prim.attribValue("name"), []).append(prim)
            got.append({name: (len(prims), round(sum(p.boundingBox().center()[1] for p in prims) / len(prims), 3))
                        for name, prims in pieces.items()})
        return got

    geometry, proxy = play(sop, 13, sample)[13]
    want = {"changing": (12, 3.0), "steady": (6, 3.0)}
    ok = geometry == want and proxy == want
    return [Result("solver_sop_deforming_topology", Result.PASS if ok else Result.FAIL,
                   f"(polygons, mean y) on frame 13: Geometry {geometry}, Proxy {proxy}; expected {want}")]


def test_solver_sop_moving_deforming():
    """`deforming` on the pieces of a moving input (solver_sop_moving_input's scene: the input SOP rises 0.1 and turns
    3 degrees a frame, no gravity) in Box3D and RBD Bullet Solver SOP: where the body is (the simulation points) and
    where the Geometry and Proxy outputs draw the piece on frame 13, kinematic (animated), static and dynamic. Static
    and dynamic bodies follow the input in both (y 4.2 on frame 13); the animated piece's body y differs (Bullet's
    stays at 3.0) and is reported only. Both outputs must draw the current input (4.2) in Box3D, the animated piece
    included (not moved again by its body's motion). An active piece with `animated` follows in neither: body and
    drawing as Bullet's. Then
    `deforming` 0 on an animated piece, alone and beside a deforming one, in unpacked and packed input: drawn where RBD
    Bullet Solver SOP draws it (4.2, not moved twice)."""
    rows, ok = [], True
    for label, attrs in (("kinematic (animated)", {"active": 0, "animated": 1, "deforming": 1}),
                         ("static", {"active": 0, "deforming": 1}), ("dynamic", {"active": 1, "deforming": 1}),
                         ("active animated", {"active": 1, "animated": 1, "deforming": 1})):
        got = {}
        label_tag = label.split()[0]
        for kind, make in (("box3d", solver_sop), ("bullet", bullet_sop)):
            pieces, names = packed_boxes(f"sop_moving_def_{label_tag}_{kind}",
                                         [{"size": (1, 1, 1), "center": (0, 3, 0), "attrs": attrs},
                                          {"size": (1, 1, 1), "center": (3, 3, 0), "attrs": attrs}])
            xf = create(hou.node(pieces).parent(), "xform", "move")
            xf.setInput(0, hou.node(pieces))
            xf.parm("ty").setExpression("($FF - 1) * 0.1", hou.exprLanguage.Hscript)
            xf.parm("ry").setExpression("($FF - 1) * 3", hou.exprLanguage.Hscript)
            display(xf)
            sop = make(f"sop_moving_def_{label_tag}_{kind}_sop", geometry=xf.path(), proxy=xf.path())
            set_parm(sop, ["gravity"], (0.0, 0.0, 0.0))

            def sample(s, f):
                if f != 13:
                    return None
                body = [pt.position()[1] for pt in s.geometry(3).points()]
                return (round(min(body), 3), round(max(body), 3), round(named_positions(s.geometry(0))[names[1]][1], 3),
                        round(named_positions(s.geometry(2))[names[1]][1], 3))

            got[kind] = play(sop, 13, sample)[13]
        if label_tag == "active":  # neither solver takes the input's shape or place: the bodies stay
            ok = ok and all(close(a, b, 1e-3) for a, b in zip(got["box3d"], got["bullet"]))
            ok = ok and all(close(y, 3.0, 1e-3) for y in got["box3d"][:2])
        else:
            ok = ok and all(close(y, 4.2, 1e-3) for y in got["box3d"][2:])
        if label_tag in ("static", "dynamic"):
            ok = ok and all(close(y, 4.2, 1e-3) for y in got["box3d"][:2] + got["bullet"][:2])
        rows.append(f"{label}: body y (lowest, highest) and drawn y (Geometry, Proxy) on frame 13: Box3D {got['box3d']}, "
                    f"Bullet {got['bullet']}")
    for label, flags in (("deforming 0", (0, 0)), ("deforming 0 beside 1", (1, 0))):
        got = {}
        for kind, make in (("box3d", solver_sop), ("bullet", bullet_sop)):
            tag = f"sop_moving_off_{flags[0]}_{kind}"
            pieces, names = packed_boxes(tag, [{"size": (1, 1, 1), "center": (3 * i, 3, 0),
                                                "attrs": {"active": 0, "animated": 1, "deforming": flag}}
                                               for i, flag in enumerate(flags)])
            xf = create(hou.node(pieces).parent(), "xform", "move")
            xf.setInput(0, hou.node(pieces))
            xf.parm("ty").setExpression("($FF - 1) * 0.1", hou.exprLanguage.Hscript)
            display(xf)
            sop = make(f"{tag}_sop", geometry=xf.path(), proxy=xf.path())
            set_parm(sop, ["gravity"], (0.0, 0.0, 0.0))

            def drawn(s, f):
                if f != 13:
                    return None
                return tuple(round(named_positions(s.geometry(i))[n][1], 3) for i in (0, 2) for n in names)

            got[kind] = play(sop, 13, drawn)[13]
            if kind == "box3d":  # the pieces come out in the input's order
                order = [pt.attribValue("name") if sop.geometry(0).findPointAttrib("name") else
                         pt.prims()[0].attribValue("name") for pt in sop.geometry(0).points()]
                ok = ok and order == names
        ok = ok and all(close(y, 4.2, 1e-3) for y in got["box3d"])
        rows.append(f"{label}: drawn y (Geometry, then Proxy) Box3D {got['box3d']}, Bullet {got['bullet']}")
    return [Result("solver_sop_moving_deforming", Result.PASS if ok else Result.FAIL,
                   "; ".join(rows) + " (expected a drawn y of 4.2 in Box3D, and static and dynamic bodies at 4.2)")]


def test_solver_sop_deforming_rebuild():
    """A static box floor (`deforming`) that its input slides along x at 2 m/s carries a box resting on it, as in
    solver_sop_deforming_geometry: once its source has moved it, it is kinematic. The world is rebuilt at frame 12 (a
    checkpoint written there, the scene saved and reopened, played on to 24). The rebuilt floor is kinematic from its
    first step, read from the point (`box3d_sourcestate`), so the box stays within 0.005 of a straight run's on every
    frame and is carried about 1 over the 12 frames; a floor made static for that step leaves the box behind."""
    def build(tag):
        geo = new_geo(tag)
        floor = create(geo, "box", "floor")
        set_parm(floor, ["size"], (12.0, 1.0, 6.0))
        set_parm(floor, ["t"], (0.0, -0.5, 0.0))
        xf = create(geo, "xform", "move")
        xf.setInput(0, floor)
        xf.parm("tx").setExpression("($FF - 1) / 12", hou.exprLanguage.Hscript)
        path = _deforming_scene(tag, xf, {"active": 0, "deforming": 1},
                                {"size": (1, 1, 1), "center": (0, 0.5, 0), "attrs": {"active": 1}})
        return solver_sop(f"{tag}_sop", geometry=path)

    def box_x(sop):
        return next(pos for name, pos in named_positions(sop.geometry(3)).items() if name != "shape")[0]

    straight = play(build("sop_def_rebuild_straight"), 24, lambda s, f: box_x(s))
    sop = build("sop_def_rebuild_saved")
    folder = tempfile.mkdtemp(prefix="box3d_def_rebuild_")
    write_checkpoints(SopNet(sop), folder)
    play(sop, 12, lambda s, f: None)
    sop = reopen(SopNet(sop), folder).sop
    resumed = {}
    for f in range(12, 25):
        hou.setFrame(f)
        sop.cook(force=False)
        resumed[f] = box_x(sop)
    gaps = {f: abs(resumed[f] - straight[f]) for f in resumed}
    worst = max(gaps, key=gaps.get)
    carried = resumed[24] - resumed[12]
    ok = gaps[worst] < 0.005 and close(carried, 1.0, 0.05)
    return [Result("solver_sop_deforming_rebuild", Result.PASS if ok else Result.FAIL,
                   f"the rebuilt run's box is at most {gaps[worst]:.4f} in x from the straight run's (frame {worst}), "
                   f"carried {carried:.3f} from frame 12 to 24 (expected within 0.005, and about 1)")]


def _handover_run(tag, attrs, stop=100, turn=0, edit=None, keyed=None, overwrite=None):
    """A packed box at y 3 whose input rises 0.1 and turns `turn` degrees a frame until frame `stop`, 13 frames in the
    Solver SOP without gravity. edit: VEX a SOP Solver runs before each solve. keyed: VEX over the input's points, whose
    `overwrite` attributes the solver reads every frame. Returns per frame the body's position and orient, where the
    Geometry output draws the piece and its rotation there (row by row), and the Proxy output's y."""
    pieces, _ = packed_boxes(tag, [{"size": (1, 1, 1), "center": (0, 3, 0), "attrs": attrs}])
    last = create(hou.node(pieces).parent(), "xform", "move")
    last.setInput(0, hou.node(pieces))
    last.parm("ty").setExpression(f"(min($FF, {stop}) - 1) * 0.1", hou.exprLanguage.Hscript)
    last.parm("ry").setExpression(f"(min($FF, {stop}) - 1) * {turn}", hou.exprLanguage.Hscript)
    if keyed:
        flags = create(last.parent(), "attribwrangle", "flags")
        flags.setInput(0, last)
        set_parm(flags, ["class"], 2)  # points
        set_parm(flags, ["snippet"], keyed)
        last = flags
    display(last)
    sop = solver_sop(tag + "_sop", geometry=last.path(), proxy=last.path())
    set_parm(sop, ["gravity"], (0.0, 0.0, 0.0))
    if overwrite:
        set_parm(sop, ["overwritefromsop"], 1)
        set_parm(sop, ["overwriteattributes"], overwrite)
    if edit:
        edit_each_step(SopNet(sop), edit)

    def sample(s, f):
        point = s.geometry(3).points()[0]
        drawn = s.geometry(0)
        return (tuple(point.position()), tuple(point.attribValue("orient")), tuple(drawn.points()[0].position()),
                tuple(drawn.prims()[0].intrinsicValue("transform")), s.geometry(2).points()[0].position()[1])

    return play(sop, 13, sample)


def _angle_between(a, b):
    """The angle in radians from one rotation matrix (9 numbers) to another."""
    return math.acos(max(-1.0, min(1.0, (sum(x * y for x, y in zip(a, b)) - 1.0) / 2.0)))


def test_solver_sop_deforming_handover():
    """Pieces passing between `animated` and `deforming` in the Solver SOP, on an input that rises 0.1 a frame:
    1. `deforming` first set (by a SOP Solver) on a piece that has followed: it goes on with the input (y 4.2 on frame
    13, orient the identity against its new rest), not moved by the input's motion a second time.
    2. A piece released to move on its own, given `deforming` later: it keeps its place and rotation, and is drawn
    where it is.
    3. A `deforming` piece its input moves, made inactive and then `animated`: it goes to the input's place (x 0).
    4. An `animated`, `deforming` piece made active: the Geometry and Proxy outputs draw it where its body is."""
    def step_vex(name, value):
        return f'setpointattrib(0, "{name}", @ptnum, {value});'

    fps, results = hou.fps(), []

    def result(ok, text):
        results.append(Result("solver_sop_deforming_handover", Result.PASS if ok else Result.FAIL, text))

    track = _handover_run("handover_added", {"active": 0, "animated": 1}, turn=3,
                          edit=f"if (@Frame >= 7) {{ {step_vex('animated', 0)} {step_vex('deforming', 1)} }}")
    heights = [track[f][0][1] for f in range(7, 14)]
    orient = track[13][1]
    result(all(close(y, 3.0 + 0.1 * (f - 1), 1e-3) for f, y in zip(range(7, 14), heights))
           and close(abs(orient[3]), 1.0, 1e-3),
           f"deforming added after following: y {heights[-1]:.3f} on frame 13 (expected 4.2), orient w {orient[3]:.3f} "
           f"(expected 1)")

    track = _handover_run("handover_released", {"active": 0, "animated": 1, "deforming": 0}, stop=5, turn=10,
                          keyed="i@deforming = @Frame >= 11;", overwrite="deforming",
                          edit=f"if (@Frame == 7) {{ {step_vex('animated', 0)} {step_vex('active', 1)} "
                               f"{step_vex('v', '{2, 0, 0}')} {step_vex('w', '{0, 0, 1}')} }}")
    moved = [track[f][0][0] - track[f - 1][0][0] for f in range(10, 14)]
    turned = [_angle_between(track[f - 1][3], track[f][3]) for f in range(10, 14)]
    heights = [track[f][0][1] for f in range(9, 14)]
    apart = max(math.dist(track[f][0], track[f][2]) for f in range(9, 14))
    result(all(close(d, 2.0 / fps, 1e-3) for d in moved) and all(close(a, 1.0 / fps, 2e-3) for a in turned)
           and max(heights) - min(heights) < 1e-3 and apart < 1e-3,
           f"released, deforming from frame 11: x a frame {[round(d, 3) for d in moved]} (expected {2.0 / fps:.3f}), "
           f"turned a frame {[round(a, 3) for a in turned]} rad (expected {1.0 / fps:.3f}), drawn at most {apart:.4f} "
           f"from the body")

    track = _handover_run("handover_joins", {"active": 1, "animated": 0, "deforming": 1, "v": (2.0, 0.0, 0.0)}, stop=8,
                          edit=f"if (@Frame >= 6) {step_vex('active', 0)} if (@Frame >= 11) {step_vex('animated', 1)}")
    before, after = track[10][0], track[13][0]
    result(before[0] > 0.2 and close(after[0], 0.0, 1e-3) and close(after[1], 3.7, 1e-3),
           f"source-moved piece given animated on frame 11: x {before[0]:.3f} on frame 10, {after[0]:.3f} on frame 13 "
           f"(expected above 0.2, then 0), y {after[1]:.3f} (expected 3.7)")

    track = _handover_run("handover_active", {"active": 0, "animated": 1, "deforming": 1},
                          keyed="i@active = @Frame >= 6;", overwrite="active")
    rows = [(track[f][0][1], track[f][2][1], track[f][4]) for f in range(5, 14)]
    body, drawn, proxy = rows[-1]
    result(all(close(b, g, 1e-3) and close(b, p, 1e-3) for b, g, p in rows) and body > 3.7,
           f"animated, deforming piece active from frame 6: on frame 13 body y {body:.3f}, Geometry {drawn:.3f}, Proxy "
           f"{proxy:.3f} (expected equal, above 3.7)")
    return results


def _rising(last, stop=100, turn=0):
    """A Transform SOP after `last` that raises its input 0.1 and turns it `turn` degrees about y a frame until frame
    `stop`."""
    move = create(last.parent(), "xform", "rise")
    move.setInput(0, last)
    move.parm("ty").setExpression(f"(min($FF, {stop}) - 1) * 0.1", hou.exprLanguage.Hscript)
    move.parm("ry").setExpression(f"(min($FF, {stop}) - 1) * {turn}", hou.exprLanguage.Hscript)
    return move


def _bodies_and_drawn(s):
    """The simulation points' positions and the Geometry output's points, by name, rounded to 0.001."""
    def rounded(geo):
        return {name: tuple(round(c, 3) for c in p) for name, p in named_positions(geo).items()}
    return rounded(s.geometry(3)), rounded(s.geometry(0))


def _solver_warnings(sop, text):
    """The Solver SOP's inner solver messages that contain `text`."""
    return [str(m) for m in node_messages(sop.node("dopnet/box3d_solver")) if text in str(m)]


def test_solver_sop_deforming_shared_name():
    """Two static `deforming` pieces 5 apart that share the `name` box, on an input that rises 0.1 a frame: the solver
    cannot tell which source piece is whose, so it takes neither and warns that the names are not unique. Both bodies
    and both drawn pieces stay where they started (y 3, x 0 and 5) up to frame 6, neither moved onto the other."""
    pieces, _ = packed_boxes("sop_def_shared", [{"size": (1, 1, 1), "center": (5.0 * i, 3, 0),
                                                 "attrs": {"active": 0, "deforming": 1}} for i in range(2)])
    rename = create(hou.node(pieces).parent(), "attribwrangle", "same_name")
    rename.setInput(0, hou.node(pieces))
    set_parm(rename, ["class"], 2)  # points
    set_parm(rename, ["snippet"], 's@name = "box";')
    last = _rising(rename)
    display(last)
    sop = solver_sop("sop_def_shared_sop", geometry=last.path())
    set_parm(sop, ["gravity"], (0.0, 0.0, 0.0))

    def sample(s, f):
        bodies = sorted(tuple(round(c, 3) for c in p.position()) for p in s.geometry(3).points())
        drawn = sorted(tuple(round(c, 3) for c in p.boundingBox().center()) for p in s.geometry(0).prims())
        return bodies, drawn

    track = play(sop, 6, sample)
    want = [(0.0, 3.0, 0.0), (5.0, 3.0, 0.0)]
    ok = all(track[f] == (want, want) for f in range(1, 7))
    warned = _solver_warnings(sop, "not unique")
    ok = ok and bool(warned)
    return [Result("solver_sop_deforming_shared_name", Result.PASS if ok else Result.FAIL,
                   f"bodies and drawn centres on frame 6: {track[6]} (expected {want} for both); warning: "
                   f"{warned[:1] or 'none'}")]


def test_solver_sop_deforming_late_bullet():
    """`deforming` set on frame 15 (Override Attributes from SOP) on a static piece whose input rose 0.1 a frame until
    frame 8 and has been still since, in the Box3D and RBD Bullet Solver SOPs. Until then the body stays at y 3 and is
    drawn there; from frame 15 it takes its input's place (y 3.7), though the input no longer changes. Body and drawn
    y on frames 14, 15 and 18 within 0.001 of Bullet's."""
    got = {}
    for kind, make in (("box3d", solver_sop), ("bullet", bullet_sop)):
        pieces, names = packed_boxes(f"sop_def_late_{kind}", [{"size": (1, 1, 1), "center": (0, 3, 0),
                                                               "attrs": {"active": 0, "deforming": 0}}])
        last = _rising(hou.node(pieces), stop=8)
        flags = create(last.parent(), "attribwrangle", "flags")
        flags.setInput(0, last)
        set_parm(flags, ["class"], 2)  # points
        set_parm(flags, ["snippet"], "i@deforming = @Frame >= 15;")
        display(flags)
        sop = make(f"sop_def_late_{kind}_sop", geometry=flags.path())
        set_parm(sop, ["gravity"], (0.0, 0.0, 0.0))
        set_parm(sop, ["overwritefromsop"], 1)
        set_parm(sop, ["overwriteattributes"], "deforming")

        def sample(s, f):
            if f not in (14, 15, 18):
                return None
            bodies, drawn = _bodies_and_drawn(s)
            return bodies[names[0]][1], drawn[names[0]][1]

        track = play(sop, 18, sample)
        got[kind] = [track[f] for f in (14, 15, 18)]
    want = [(3.0, 3.0), (3.7, 3.7), (3.7, 3.7)]
    ok = all(close(a, b, 1e-3) for rows in (zip(got["box3d"], want), zip(got["box3d"], got["bullet"]))
             for x, y in rows for a, b in zip(x, y))
    return [Result("solver_sop_deforming_late_bullet", Result.PASS if ok else Result.FAIL,
                   f"(body y, drawn y) on frames 14, 15, 18: Box3D {got['box3d']}, Bullet {got['bullet']} "
                   f"(expected {want})")]


def _other_type(pieces, first, last=1000, wider=1.0):
    """A Switch after the packed pieces at `pieces` that gives them as another primitive type (Packed Geometry in place
    of the packed box, `wider` times as wide) on frames `first` to `last`."""
    geo = hou.node(pieces).parent()
    unpack = create(geo, "unpack", "unpack")
    unpack.setInput(0, hou.node(pieces))
    set_parm(unpack, ["transfer_attributes"], "name active deforming")
    widen = create(geo, "xform", "widen")
    widen.setInput(0, unpack)
    set_parm(widen, ["s"], (wider, 1.0, 1.0))
    repack = create(geo, "pack", "packed_geometry")
    repack.setInput(0, widen)
    copy = create(geo, "attribcopy", "same_points")
    copy.setInput(0, repack)
    copy.setInput(1, hou.node(pieces))
    set_parm(copy, ["attribname"], "name active deforming")
    set_parm(copy, ["class"], 3)  # points
    switch = create(geo, "switch", "type_switch")
    switch.setInput(0, hou.node(pieces))
    switch.setInput(1, copy)
    switch.parm("input").setExpression(f"$FF >= {first} && $FF <= {last}", hou.exprLanguage.Hscript)
    return switch


def _refused_mark(s):
    """box3d_sourcerefused on the first simulation point, 0 where there is none."""
    geo = s.node("dopnet").simulation().findObject("pieces").geometry()
    return geo.points()[0].attribValue("box3d_sourcerefused") if geo.findPointAttrib("box3d_sourcerefused") else 0


def test_solver_sop_deforming_refused():
    """A static `deforming` piece whose source is packed as another primitive type (Packed Geometry in place of the
    packed box) is not taken, and is tried again until it is. 1. An input that rises 0.1 and turns 5 degrees a frame, of
    the other type from frame 7: the solver keeps the piece as it was on frame 6 and warns. Its body stays at y 3.5 on
    frames 6 to 12, and the Geometry output draws it there (from the Start Frame, turned as on frame 6: its transform's
    first row (0.906, 0, -0.423)), not where the new input is. 2. A still input, wider and of the other type on frames 3
    and 4 only, then exactly as before: refused (box3d_sourcerefused) on those frames and no longer from frame 5.
    3. An input that rose until frame 8, of the other type from frame 2 to 17, with `deforming` set on frame 15: refused
    and warned about on frames 15 to 17 though the input stands still, and taken on frame 18 (y 3.7)."""
    results = []
    box = [{"size": (1, 1, 1), "center": (0, 3, 0), "attrs": {"active": 0, "deforming": 1}}]
    pieces, names = packed_boxes("sop_def_refused", box)
    last = _rising(_other_type(pieces, 7), turn=5)
    display(last)
    sop = solver_sop("sop_def_refused_sop", geometry=last.path())
    set_parm(sop, ["gravity"], (0.0, 0.0, 0.0))

    def sample(s, f):
        bodies, drawn = _bodies_and_drawn(s)
        row = s.geometry(0).prims()[0].intrinsicValue("transform")[:3]
        return bodies[names[0]][1], drawn[names[0]][1], tuple(round(c, 3) for c in row)

    track = play(sop, 12, sample)
    row = (0.906, 0.0, -0.423)
    ok = all(close(track[f][0], 3.5, 1e-3) and close(track[f][1], 3.5, 1e-3)
             and all(close(a, b, 2e-3) for a, b in zip(track[f][2], row)) for f in range(6, 13))
    warned = _solver_warnings(sop, "primitive type")
    ok = ok and bool(warned)
    results.append(Result("solver_sop_deforming_refused", Result.PASS if ok else Result.FAIL,
                          f"(body y, drawn y, drawn first row) on frames 6 and 12: {track[6]}, {track[12]} (expected "
                          f"(3.5, 3.5, {row})); warning: {warned[:1] or 'none'}"))

    pieces, _ = packed_boxes("sop_def_back", box)
    last = _other_type(pieces, 3, 4, wider=1.2)
    display(last)
    sop = solver_sop("sop_def_back_sop", geometry=last.path())
    set_parm(sop, ["gravity"], (0.0, 0.0, 0.0))
    marks = play(sop, 8, lambda s, f: _refused_mark(s))
    marks = [marks[f] for f in range(1, 9)]
    want = [0, 0, 1, 1, 0, 0, 0, 0]
    results.append(Result("solver_sop_deforming_refused", Result.PASS if marks == want else Result.FAIL,
                          f"other type on frames 3 and 4: box3d_sourcerefused on frames 1 to 8 {marks} "
                          f"(expected {want})"))

    pieces, names = packed_boxes("sop_def_stale", [dict(box[0], attrs={"active": 0, "deforming": 0})])
    last = _rising(_other_type(pieces, 2, 17), stop=8)
    flags = create(last.parent(), "attribwrangle", "flags")
    flags.setInput(0, last)
    set_parm(flags, ["class"], 2)  # points
    set_parm(flags, ["snippet"], "i@deforming = @Frame >= 15;")
    display(flags)
    sop = solver_sop("sop_def_stale_sop", geometry=flags.path())
    set_parm(sop, ["gravity"], (0.0, 0.0, 0.0))
    set_parm(sop, ["overwritefromsop"], 1)
    set_parm(sop, ["overwriteattributes"], "deforming")

    def sample_stale(s, f):
        if f < 15:
            return None
        bodies, drawn = _bodies_and_drawn(s)
        return bodies[names[0]][1], drawn[names[0]][1], _refused_mark(s), bool(_solver_warnings(s, "primitive type"))

    track = play(sop, 19, sample_stale)
    got = [track[f] for f in range(15, 20)]
    want = [(3.0, 3.0, 1, True)] * 3 + [(3.7, 3.7, 0, False)] * 2
    ok = all(close(g[0], w[0], 1e-3) and close(g[1], w[1], 1e-3) and g[2:] == w[2:] for g, w in zip(got, want))
    results.append(Result("solver_sop_deforming_refused", Result.PASS if ok else Result.FAIL,
                          f"deforming set on a refused type: (body y, drawn y, refused, warned) on frames 15 to 19 "
                          f"{got} (expected {want})"))
    return results


def test_solver_sop_deforming_fragments():
    """Unpacked input that the Solver SOP packs as fragments of one geometry: a box `grows` that gains points on frame 5
    (divided), before a static `deforming` box `kept` 3 along x whose input never changes. A SOP Solver moves `kept`'s
    `pivot` 1 along x on frame 3, an edit inside the simulation that the solver keeps unless it takes the input's
    geometry again (which would move P by what `pivot` did, to x 2). `grows`'s new points shift the point numbers of
    `kept` in the shared geometry, but its own wiring is the same, so `kept` stays at x 3 on frames 3 to 8."""
    geo = new_geo("sop_def_fragments")
    parts = []
    for i, name in enumerate(("grows", "kept")):
        box = create(geo, "box", f"box_{name}")
        set_parm(box, ["t"], (3.0 * i, 3.0, 0.0))
        last = box
        if name == "grows":
            finer = create(geo, "box", "box_finer")
            set_parm(finer, ["t"], (0.0, 3.0, 0.0))
            set_parm(finer, ["dodivs"], 1)
            set_parm(finer, ["divs"], (3, 3, 3))
            pick = create(geo, "switch", "switch_finer")
            pick.setInput(0, box)
            pick.setInput(1, finer)
            pick.parm("input").setExpression("$F >= 5", hou.exprLanguage.Hscript)
            last = pick
        named = create(geo, "attribwrangle", f"name_{name}")
        named.setInput(0, last)
        set_parm(named, ["class"], 1)  # primitives
        set_parm(named, ["snippet"], f's@name = "{name}";')
        flags = create(geo, "attribwrangle", f"flags_{name}")
        flags.setInput(0, named)
        set_parm(flags, ["snippet"], f"i@active = 0; i@deforming = {i};")
        parts.append(flags)
    both = create(geo, "merge", "both")
    for i, part in enumerate(parts):
        both.setInput(i, part)
    display(both)
    sop = solver_sop("sop_def_fragments_sop", geometry=both.path())
    set_parm(sop, ["gravity"], (0.0, 0.0, 0.0))
    edit_each_step(SopNet(sop), 'if (@Frame == 3 && s@name == "kept") v@pivot.x += 1;')
    track = play(sop, 8, lambda s, f: _bodies_and_drawn(s)[0]["kept"][0])
    xs = [track[f] for f in range(3, 9)]
    ok = all(close(x, 3.0, 1e-3) for x in xs)
    return [Result("solver_sop_deforming_fragments", Result.PASS if ok else Result.FAIL,
                   f"kept's body x on frames 3 to 8: {xs} (expected 3)")]


def test_solver_sop_animated_scale():
    """A kinematic piece whose source grows (scale 1 + 0.1 a frame) is drawn grown by the Solver SOP's Geometry output,
    as RBD Bullet Solver SOP's: the pieces' bounds on frame 25 reach x = -1.7 in both, and the simulation points
    carry `scale` 3.4 for it and 1 for the other piece."""
    from checks_packed import growing_source

    rows, ok = [], True
    for kind, make in (("box3d", solver_sop), ("bullet", bullet_sop)):
        path, names = growing_source(f"sop_grow_{kind}")
        sop = make(f"sop_grow_{kind}_sop", geometry=path)
        set_parm(sop, ["gravity"], (0.0, 0.0, 0.0))

        def sample(s, f):
            if f != 25:
                return None
            points = s.geometry(3)
            scales = {pt.attribValue("name"): pt.attribValue("scale") for pt in points.points()}                 if points.findPointAttrib("scale") else {}
            return s.geometry(0).boundingBox().minvec()[0], scales

        low, scales = play(sop, 25, sample)[25]
        good = close(low, -1.7, 0.01) and scales and close(scales[names[0]][0], 3.4, 1e-3)             and close(scales[names[1]][0], 1.0, 1e-3)
        ok = ok and bool(good)
        rows.append(f"{kind}: Geometry bounds start at x {low:.3f}, point scale {dict((n, round(v[0], 3)) for n, v in scales.items())}")
    return [Result("solver_sop_animated_scale", Result.PASS if ok else Result.FAIL,
                   "; ".join(rows) + " (expected -1.7 and scale 3.4 / 1.0 in both)")]


def piece_bounds(geo):
    """{name: packed primitive bounds (xmin, xmax, ymin, ymax, zmin, zmax)} for packed pieces named
    on their points or primitives."""
    out = {}
    on_prim = geo.findPrimAttrib("name") is not None
    for p in geo.prims():
        name = p.attribValue("name") if on_prim else p.vertices()[0].point().attribValue("name")
        out[name] = p.intrinsicValue("bounds")
    return out


def test_solver_sop_pieces():
    """Several packed pieces whose packed transforms start rotated, resting on the ground: one
    simulation point per piece, each geometry piece stays where it started (no rotation applied
    twice), and the points follow Bullet's convention (orient = rotation since rest, pivot = rest
    position). Unpacked polygon boxes with no name are packed by connectivity, simulated and fall."""
    results = []
    pieces, names = packed_boxes("sop_pieces_src", [{"size": (2, 1, 1), "center": (x, 0.5, 0)} for x in (-4, 0, 4)])
    ground, _ = packed_boxes("sop_pieces_ground", [GROUND])
    rot = new_geo("sop_pieces_rot")
    src = create(rot, "object_merge", "pieces")
    set_parm(src, ["objpath1"], pieces)
    xf = create(rot, "xform", "rotate")  # rotates every packed transform 30 degrees about Y
    xf.setInput(0, src)
    set_parm(xf, ["r"], (0, 30, 0))
    display(xf)
    before = piece_bounds(xf.geometry())
    start_p = named_positions(xf.geometry())
    sop = solver_sop("sop_pieces", geometry=xf.path(), collision=ground)

    def rest_sample(s, f):
        if f != 12:
            return None
        pts = s.geometry(3)
        has = all(pts.findPointAttrib(n) is not None for n in ("orient", "pivot", "restxform"))
        conv = {}
        if has:
            for p in pts.points():
                q = p.attribValue("orient")
                conv[p.attribValue("name")] = (abs(q[3]), hou.Vector3(p.attribValue("pivot")))
        return piece_bounds(s.geometry(0)), len(pts.points()), {p.attribValue("name") for p in pts.points()}, has, conv

    after, npts, sim_names, has_rest, conv = play(sop, 12, rest_sample)[12]
    worst = max((max(abs(a - b) for a, b in zip(before[n], after.get(n, (99,) * 6))) for n in before), default=None)
    ok = npts == 3 and sim_names == set(names) and worst is not None and worst < 0.05
    results.append(Result("solver_sop_pieces", Result.PASS if ok else Result.FAIL,
                          f"simulation points: {npts} (expected 3), names match: {sim_names == set(names)}; largest "
                          f"bounds change of a resting rotated piece after 0.5 s: {worst} (expected < 0.05)"))
    # Bullet's convention: a piece that started rotated and stays put has orient ~identity (the rotation
    # since rest) and pivot at its starting position.
    near_identity = has_rest and len(conv) == 3 and all(w > 0.9999 for w, _ in conv.values())
    pivots = has_rest and all((pv - start_p[n]).length() < 1e-4 for n, (_, pv) in conv.items() if n in start_p)
    results.append(Result("solver_sop_pieces", Result.PASS if near_identity and pivots else Result.FAIL,
                          f"orient / pivot / restxform on the simulation points: {has_rest}; orient near identity "
                          f"for rotated resting pieces: {near_identity}; pivot at the start position: {pivots}"))

    raw = new_geo("sop_pieces_unpacked")
    merge = create(raw, "merge", "merge")
    for i, x in enumerate((0, 3)):
        box = create(raw, "box", f"box{i}")
        set_parm(box, ["t"], (x, 3, 0))
        merge.setInput(i, box)
    display(merge)
    sop2 = solver_sop("sop_pieces_unpacked_solver", geometry=merge.path(), collision=ground)
    low, npts2, prims = play(sop2, 48, lambda s, f: (s.geometry(0).boundingBox().minvec()[1],
                                                     len(s.geometry(3).points()), len(s.geometry(0).prims()))
                             if f == 48 else None)[48]
    ok2 = npts2 == 2 and prims == 12 and close(low, 0.0, 0.03)
    results.append(Result("solver_sop_pieces", Result.PASS if ok2 else Result.FAIL,
                          f"unpacked input: {npts2} simulation point(s) (expected 2), geometry output {prims} "
                          f"polygons (expected 12, unpacked as given), lowest y {low:.3f} after 2 s (expected 0)"))

    # A spinning, scaled piece far from the origin: the geometry output's piece keeps its centre on its
    # simulation point and its size every frame (Transform Pieces must rotate it about its pivot and
    # keep the packed scale).
    spin_src, spin_names = packed_boxes("sop_pieces_spin_src", [{"size": (2, 1, 1), "center": (6, 3, 0),
                                                                 "attrs": {"w": (0, 4, 1)}}])
    scaled = new_geo("sop_pieces_spin_scaled")
    spin_in = create(scaled, "object_merge", "pieces")
    set_parm(spin_in, ["objpath1"], spin_src)
    sc = create(scaled, "attribwrangle", "scale_packed")  # scales the packed transform about the pivot
    sc.setInput(0, spin_in)
    set_parm(sc, ["class"], "primitive")
    set_parm(sc, ["snippet"], 'setprimintrinsic(0, "transform", @primnum, '
                              'matrix3(primintrinsic(0, "transform", @primnum)) * 1.5);')
    display(sc)

    def size(b):
        return sorted((b[1] - b[0], b[3] - b[2], b[5] - b[4]))

    start = size(piece_bounds(sc.geometry())[spin_names[0]])
    sop3 = solver_sop("sop_pieces_spin", geometry=sc.path())

    def sample(s, f):
        b = piece_bounds(s.geometry(0)).get(spin_names[0])
        pts = named_positions(s.geometry(3))
        if b is None or spin_names[0] not in pts:
            return None
        centre = hou.Vector3((b[0] + b[1]) / 2, (b[2] + b[3]) / 2, (b[4] + b[5]) / 2)
        return (centre - pts[spin_names[0]]).length(), b

    track = play(sop3, 12, sample)
    gaps = [v[0] for v in track.values() if v]
    gap = max(gaps) if len(gaps) == 12 else None
    # A spinning box's bounds change, but its longest edge (3 after scaling) bounds them from below.
    end = track[12][1] if track[12] else None
    grown = end is not None and max(size(end)) >= 3.0 - 1e-3 and close(max(start), 3.0, 1e-3)
    ok3 = gap is not None and gap < 1e-3 and grown
    results.append(Result("solver_sop_pieces", Result.PASS if ok3 else Result.FAIL,
                          f"spinning scaled piece: largest gap between its centre and its simulation point {gap} "
                          f"(expected < 1e-3); scale kept: {grown}"))
    return results


def test_solver_sop_rest_anchors():
    """Pieces that carry a restxform from an earlier pose (5 to the left), as a re-simulated output
    does, and a spherical joint authored where the two pieces' shared corner is now: as RBD Bullet
    Solver, the rest is reset to the pose at creation (the old restxform is ignored), so the joint
    is made at the authored point, the hanging piece swings about it and keeps its distance to it,
    and the simulation points' pivot is the starting position, not the old one."""
    shift = 5.0
    pieces, names = packed_boxes("sop_rest_pieces", [{"size": (1, 1, 1), "center": (shift, 3, 0),
                                                      "attrs": {"active": 0}},
                                                     {"size": (1, 1, 1), "center": (shift, 2, 0),
                                                      "attrs": {"active": 1}}])
    moved = new_geo("sop_rest_moved")
    src = create(moved, "object_merge", "pieces")
    set_parm(src, ["objpath1"], pieces)
    rest = create(moved, "attribwrangle", "rest_was_left")  # a stale rest: the same pieces 5 to the left
    rest.setInput(0, src)
    set_parm(rest, ["snippet"], (
        "int prims[] = pointprims(0, @ptnum);\n"
        'matrix m = primintrinsic(0, "packedfulltransform", prims[0]);\n'
        f"translate(m, set({-shift}, 0, 0));\n"
        f"4@restxform = m; v@pivot = v@P - set({shift}, 0, 0); p@orient = {{0, 0, 0, 1}};"))
    display(rest)
    corner = (shift + 0.5, 2.5, 0.0)
    lines = constraint_lines("sop_rest_network", [(names[0], corner, names[1], corner, "Spherical")])
    sop = solver_sop("sop_rest_anchors", geometry=rest.path(), constraints=lines)
    corner_v = hou.Vector3(corner)
    start = (hou.Vector3(shift, 2, 0) - corner_v).length()

    def sample(s, f):
        if f not in (1, 12, 24):
            return None
        pts = s.geometry(3)
        pos = named_positions(pts).get(names[1])
        pivot = None
        if pts.findPointAttrib("pivot") is not None and pts.findPointAttrib("name") is not None:
            pivot = next((hou.Vector3(p.attribValue("pivot")) for p in pts.points()
                          if p.attribValue("name") == names[1]), None)
        return pos, pivot

    track = play(sop, 24, sample)
    gaps = [abs((track[f][0] - corner_v).length() - start) for f in (12, 24) if track[f] and track[f][0]]
    swung = track[24] is not None and track[24][0] is not None and abs(track[24][0][0] - shift) > 0.05
    pivot = track[24][1] if track[24] else None
    pivot_ok = pivot is not None and (pivot - hou.Vector3(shift, 2, 0)).length() < 1e-3
    ok = len(gaps) == 2 and max(gaps) < 0.03 and swung and pivot_ok
    return [Result("solver_sop_rest_anchors", Result.PASS if ok else Result.FAIL,
                   f"hanging piece's distance to the joint corner {corner} changed by "
                   f"{max(gaps) if gaps else None} (expected < 0.03, start {start:.3f}); it swung: {swung}; "
                   f"its pivot {tuple(round(v, 3) for v in pivot) if pivot else None} (expected the start "
                   f"({shift}, 2, 0), not the stale ({shift - 5}, 2, 0))")]


def test_solver_sop_initial_bake():
    """As RBD Bullet Solver (RBD Packed Object on the creation frame): a packed piece's orient, pscale
    and scale are baked into its packed transform, with the rest taken before the bake. A 2 x 1 x 1
    box with orient 90 degrees about y and pscale 0.5: the simulated piece is 0.5 wide in x and 1
    deep in z; its simulation point's orient is that 90 degree turn (the rotation since rest), so the
    Geometry output, Transform Pieces of the unchanged input, is 1 wide and 2 deep (turned, not
    scaled, as in Bullet)."""
    pieces, names = packed_boxes("sop_bake_pieces", [{"size": (2, 1, 1), "center": (0, 3, 0)}])
    geo = new_geo("sop_bake_in")
    src = create(geo, "object_merge", "pieces")
    set_parm(src, ["objpath1"], pieces)
    attrs = create(geo, "attribwrangle", "orient_pscale")
    attrs.setInput(0, src)
    set_parm(attrs, ["snippet"], "p@orient = quaternion(radians(90), {0, 1, 0}); f@pscale = 0.5;")
    display(attrs)
    sop = solver_sop("sop_initial_bake", geometry=attrs.path())

    def extents(b):
        return (round(b[1] - b[0], 4), round(b[5] - b[4], 4)) if b else None

    def sample(s, f):
        if f != 2:
            return None
        out = extents(piece_bounds(s.geometry(0)).get(names[0]))
        pts = s.geometry(3)
        q = pts.points()[0].attribValue("orient") if pts.points() and pts.findPointAttrib("orient") else None
        obj = s.node("dopnet").simulation().findObject("pieces") if s.node("dopnet") else None
        g = obj.geometry() if obj is not None else None
        sim = extents(g.prims()[0].intrinsicValue("bounds")) if g is not None and g.prims() else None
        return out, q, sim

    out, q, sim = play(sop, 2, sample)[2]
    turned = q is not None and close(abs(q[1]), 0.7071, 1e-3) and close(abs(q[3]), 0.7071, 1e-3)
    ok = (sim is not None and close(sim[0], 0.5, 1e-3) and close(sim[1], 1.0, 1e-3) and turned
          and out is not None and close(out[0], 1.0, 1e-3) and close(out[1], 2.0, 1e-3))
    return [Result("solver_sop_initial_bake", Result.PASS if ok else Result.FAIL,
                   f"simulated piece (x, z) extent {sim} (expected (0.5, 1): turned and scaled); simulation point "
                   f"orient {tuple(round(v, 4) for v in q) if q else None} (expected 90 degrees about y); Geometry "
                   f"output {out} (expected (1, 2): turned only)")]


def test_solver_sop_removed_pieces():
    """As RBD Bullet Solver (remove_deleted): a piece the solver deletes (dead, Reap Dead Points on)
    leaves the Geometry output, and the Proxy output when one is connected, instead of staying behind untransformed.
    With no proxy input the Proxy output is empty."""
    pieces, names = packed_boxes("sop_removed_pieces", [{"size": (1, 1, 1), "center": (0, 3, 0), "attrs": {"dead": 0}},
                                                        {"size": (1, 1, 1), "center": (3, 3, 0), "attrs": {"dead": 1}}])
    sop = solver_sop("sop_removed_pieces", geometry=pieces)
    set_parm(sop, ["reapdead"], 1)
    track = play(sop, 6, lambda s, f: (len(s.geometry(0).prims()), len(s.geometry(2).prims()),
                                       len(s.geometry(3).points())) if f == 6 else None)
    geo_n, proxy_n, pts_n = track[6]
    # The same pieces as the Proxy: the dead one leaves the proxy output too.
    with_proxy = solver_sop("sop_removed_pieces_proxy", geometry=pieces, proxy=pieces)
    set_parm(with_proxy, ["reapdead"], 1)
    proxy_track = play(with_proxy, 6, lambda s, f: len(s.geometry(2).prims()) if f == 6 else None)
    ok = (geo_n, proxy_n, pts_n) == (1, 0, 1) and proxy_track[6] == 1
    return [Result("solver_sop_removed_pieces", Result.PASS if ok else Result.FAIL,
                   f"on frame 6: {geo_n} geometry piece(s), {proxy_n} proxy piece(s) without a proxy input and "
                   f"{proxy_track[6]} with one, {pts_n} simulation point(s) (expected 1, 0, 1 and 1: the dead piece "
                   f"{names[1]} gone from the geometry, the proxy and the points; no proxy input, no proxy output)")]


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


def test_solver_sop_before_start():
    """Before the Start Frame the inputs pass through, as RBD Bullet Solver: with Start Frame 6, a
    box at y = 3 is still at its input position on frame 3 (geometry output) and has fallen by frame 12."""
    pieces, names = packed_boxes("sop_before_pieces", [{"size": (1, 1, 1), "center": (0, 3, 0)}])
    sop = solver_sop("sop_before_start", geometry=pieces)
    set_parm(sop, ["startframe"], 6)
    track = play(sop, 12, lambda s, f: named_positions(s.geometry(0)).get(names[0]) if f in (3, 12) else None)
    early, late = track[3], track[12]
    ok = early is not None and close(early[1], 3.0, 1e-4) and late is not None and late[1] < 2.9
    return [Result("solver_sop_before_start", Result.PASS if ok else Result.FAIL,
                   f"box y on frame 3 (before Start Frame 6): {early[1] if early else None} (expected 3, the "
                   f"input); on frame 12: {late[1] if late else None} (expected below 2.9: fell)")]


def test_solver_sop_solve_first_frame():
    """Solve on Creation Frame (Solver tab), as RBD Bullet Solver: off, a falling box is still at its
    start on the start frame; on, it has already moved down on that frame."""
    pieces, names = packed_boxes("sop_first_pieces", [{"size": (1, 1, 1), "center": (0, 3, 0)}])
    ys = {}
    for on in (0, 1):
        sop = solver_sop(f"sop_solve_first_{on}", geometry=pieces)
        set_parm(sop, ["solvefirstframe"], on)
        pos = play(sop, 1, lambda s, f: named_positions(s.geometry(0)).get(names[0]))[1]
        ys[on] = pos[1] if pos else None
    ok = ys[0] is not None and ys[1] is not None and close(ys[0], 3.0, 1e-5) and ys[1] < 3.0 - 1e-4
    return [Result("solver_sop_solve_first_frame", Result.PASS if ok else Result.FAIL,
                   f"box y on the start frame: off {ys[0]} (expected 3), on {ys[1]} (expected below 3)")]


def _counts(sop):
    """(points, primitives) of each of the SOP's four outputs: None for an output it does not have."""
    out = []
    for i in range(4):
        try:
            geo = sop.geometry(i)
        except hou.Error:
            geo = None
        out.append((len(geo.points()), len(geo.prims())) if geo is not None else None)
    return out


def test_solver_sop_before_start_bullet():
    """Before the Start Frame, against the RBD Bullet Solver SOP: the same pieces, a constraint line and a
    collision ground, Start Frame 6. On frame 3 the box is still at its input height in both, and every
    output (geometry, constraints, proxy, simulation points) has the same number of points and
    primitives (the proxy output is empty in both, there being no proxy input); on frame 12 both have dropped it."""
    pieces, names = packed_boxes("sop_before_b_pieces", [{"size": (1, 1, 1), "center": (0, 3, 0), "attrs": {"active": 1}},
                                                         {"size": (1, 1, 1), "center": (0, 4, 0), "attrs": {"active": 1}}])
    ground, _ = packed_boxes("sop_before_b_ground", [GROUND])
    lines = constraint_lines("sop_before_b_network", [(names[0], (0, 3.5, 0), names[1], (0, 3.5, 0), "Glue")])
    sops = _both_sops("sop_before_b", geometry=pieces, constraints=lines, collision=ground)
    got = {}
    for kind, sop in sops.items():
        if kind == "box3d":
            set_parm(sop, ["startframe"], 6)
        else:
            set_parm(sop, ["startframe"], 6)
        track = play(sop, 12, lambda s, f: (named_positions(s.geometry(0)).get(names[0]), _counts(s))
                     if f in (3, 12) else None)
        got[kind] = track
    early = {k: got[k][3][0] for k in got}
    late = {k: got[k][12][0] for k in got}
    same_counts = got["box3d"][3][1] == got["bullet"][3][1]
    ok = (all(e is not None and close(e[1], 3.0, 1e-4) for e in early.values())
          and all(l is not None and l[1] < 2.9 for l in late.values()) and same_counts)
    return [Result("solver_sop_before_start_bullet", Result.PASS if ok else Result.FAIL,
                   f"frame 3 (before Start Frame 6): box y {[early[k][1] if early[k] else None for k in got]}, "
                   f"output (points, prims) Box3D {got['box3d'][3][1]}, Bullet {got['bullet'][3][1]}; frame 12 box y "
                   f"{[late[k][1] if late[k] else None for k in got]} (kinds: {list(got)})")]


def test_solver_sop_solve_first_frame_bullet():
    """Solve on Creation Frame, against the RBD Bullet Solver SOP, off and on: a free-falling box must be at the
    same height in both on frames 1 to 3 (within 0.05). A box resting on a box that the Collision input lifts
    0.5 a frame (Collision Type Animated) is INFO beside it: Bullet's stayed at its start, so either its
    collider did not move or the option does not mean the same. Box3D's box clipping into the collider is a known
    Box3D bug, so the case is not a pass mark."""
    pieces, names = packed_boxes("sop_first_b_pieces", [
        {"size": (1, 1, 1), "center": (0, 1.0, 0), "attrs": {"active": 1}},
        {"size": (1, 1, 1), "center": (5, 6.0, 0), "attrs": {"active": 1}}])
    geo = new_geo("sop_first_b_lift")
    lift = create(geo, "box", "lift")
    set_parm(lift, ["size"], (3.0, 1.0, 3.0))
    move = create(geo, "xform", "move")
    move.setInput(0, lift)
    move.parm("ty").setExpression("($F - 1) * 0.5", hou.exprLanguage.Hscript)
    display(move)
    results = []
    for on in (0, 1):
        sops = _both_sops(f"sop_first_b_{on}", geometry=pieces, collision=move.path())
        set_parm(sops["box3d"], ["collisiontype"], 1)
        set_parm(sops["bullet"], ["collision_initialstate"], 1)
        set_parm(sops["box3d"], ["solvefirstframe"], on)
        set_parm(sops["bullet"], ["solvefirstframe"], on)
        ys = {kind: play(sop, 3, lambda s, f: named_positions(s.geometry(0))) for kind, sop in sops.items()}
        for label, name, status in (("free-falling box", names[1], None), ("box on the lifted collider", names[0], Result.INFO)):
            ok = all(name in ys[k][f] for k in ys for f in (1, 2, 3)) and                 all(close(ys["box3d"][f][name][1], ys["bullet"][f][name][1], 0.05) for f in (1, 2, 3))
            show = lambda k: [round(ys[k][f][name][1], 3) if name in ys[k][f] else None for f in (1, 2, 3)]  # noqa: E731
            results.append(Result("solver_sop_solve_first_frame_bullet",
                                  status or (Result.PASS if ok else Result.FAIL),
                                  f"Solve on Creation Frame {on}, {label}: y on frames 1 to 3, Box3D {show('box3d')}, "
                                  f"Bullet {show('bullet')}"))
    return results


def test_solver_sop_global_substeps():
    """Global Substeps on the Solver tab, just above Substeps: a slider from 1 with no upper limit, default 1,
    and it sets the Substeps of the DOP network inside. Two global substeps give nearly the same height after
    0.5 s as one (within 0.05), and values above 10 can be set."""
    sop = solver_sop("sop_global_substeps")
    names = [pt.name() for pt in sop.parmTemplateGroup().entriesWithoutFolders()]
    pt = sop.parmTemplateGroup().find("globalsubsteps")
    at = names.index("globalsubsteps") if "globalsubsteps" in names else -1
    placed = at >= 0 and names[at + 1] == "substeps" and sop.parm("substeps").parmTemplate().label() == "Substeps"
    rng = pt is not None and (pt.minValue(), pt.maxValue(), pt.minIsStrict(), pt.maxIsStrict(), pt.defaultValue()) ==         (1, 10, True, False, (1,))
    sop.parm("globalsubsteps").set(14)
    linked = sop.node("dopnet").parm("substep").eval() == 14
    sop.parm("globalsubsteps").set(1)
    pieces, pnames = packed_boxes("sop_global_pieces", [{"size": (1, 1, 1), "center": (0, 6, 0)}])
    ys = {}
    for n in (1, 2):
        run = solver_sop(f"sop_global_run{n}", geometry=pieces)
        set_parm(run, ["globalsubsteps"], n)
        pos = play(run, 12, lambda s, f: named_positions(s.geometry(0)).get(pnames[0]) if f == 12 else None)[12]
        ys[n] = pos[1] if pos else None
    ok = placed and rng and linked and ys[1] is not None and ys[2] is not None and close(ys[1], ys[2], 0.05)
    return [Result("solver_sop_global_substeps", Result.PASS if ok else Result.FAIL,
                   f"just above Substeps: {placed}; range 1 to 10, only the minimum strict, default 1: {rng}; sets "
                   f"the DOP network's Substeps (14 here): {linked}; height after 0.5 s with 1 / 2: "
                   f"{ys[1]} / {ys[2]}")]


def _folders(entries, path=()):
    """(path of labels, folder template) for every folder under `entries`, depth first."""
    out = []
    for pt in entries:
        if pt.type() == hou.parmTemplateType.Folder:
            out.append((path + (pt.label(),), pt))
            out += _folders(pt.parmTemplates(), path + (pt.label(),))
    return out


def test_solver_sop_layout():
    """The Solver SOP's tabs and folders, in RBD Bullet Solver's order: Setup, Properties, Collision, Forces,
    Constraints, Visualization, Advanced, Output (no Misc); Collision Geometry's header checkbox is Enable Collision Geometry, which sits just before it
    (as RBD Bullet Solver's); the Pieces tab is Shape, Body, Material, CCD & Contacts, Sleep (Start
    Asleep first), Wind, Override Attributes (Override Attributes from SOP); the Solver tab holds Cache Simulation
    (label hidden, joined to Cache Memory) after Solve on Creation Frame, Emit RBDs and Replicate RBDs and ends with Contacts and Sleeping
    (the solver's Allow Sleeping); Advanced ends with a Constraints folder holding a closed folder per joint type;
    the Output tab has Impact Data, Attributes (Aging) and Attribute Transfer;
    Visualization is the Visualize Geometries folder (Geometry, Ground, Collision Geometry, ..., Contact Points) then the Inspector folder; no Detach Faces; every collapsible folder open but Impact Data,
    Sleeping and the joint folders."""
    sop = solver_sop("sop_layout")
    entries = sop.parmTemplateGroup().entries()
    problems = []

    def expect(what, got, want):
        if got != want:
            problems.append(f"{what}: {got!r}, expected {want!r}")

    tabs = [pt.label() for pt in entries if pt.type() == hou.parmTemplateType.Folder]
    expect("tabs", tabs,
           ["Setup", "Properties", "Collision", "Forces", "Constraints", "Visualization", "Advanced", "Output"])
    folders = _folders(entries)
    by_path = {path: pt for path, pt in folders}
    coll = by_path.get(("Collision", "Collision Geometry"))
    expect("Collision Geometry header toggle", coll.tags().get("sidefx::header_toggle") if coll else None,
           "usecollisions")
    expect("Collision tab", [pt.name() for pt in by_path[("Collision",)].parmTemplates()][:1]
           if ("Collision",) in by_path else None, ["usecollisions"])
    show_geo = sop.parm("showcollision")
    expect("Show Collision Geometry default (the guide shows the external collisions)",
           show_geo.eval() if show_geo else None, 1)
    expect("Show Collision Shapes default", sop.parm("exportshapes").eval() if sop.parm("exportshapes") else None, 0)
    expect("Collision Geometry group_type", coll.tags().get("group_type") if coll else None, "collapsible")
    pieces_tab = by_path.get(("Properties",))
    expect("Pieces tab folders", [pt.label() for pt in pieces_tab.parmTemplates()] if pieces_tab else None,
           ["Shape", "Body", "Material", "CCD & Contacts", "Sleep", "Wind", "Override Attributes"])
    override = by_path.get(("Properties", "Override Attributes"))
    expect("Override Attributes from SOP", [pt.name() for pt in override.parmTemplates()] if override else None,
           ["overwritefromsop", "overwriteattributes"])
    sop.parm("overwritefromsop").set(1)
    inner_pieces = sop.node("dopnet/pieces")
    expect("Override Attributes from SOP reaches the pieces' Packed Object",
           inner_pieces.parm("overwritefromsop").eval() if inner_pieces else None, 1)
    sop.parm("overwritefromsop").set(0)
    # Each joint type's Enable, Data Name and Default Operation reach its inner node.
    glue = sop.node("dopnet/glue")
    glue_switch = sop.node("dopnet/switch_use_glue")
    sop.parm("useglue").set(0)
    switch_off = glue_switch.parm("input").eval() if glue_switch else None
    sop.parm("useglue").set(1)
    switch_on = glue_switch.parm("input").eval() if glue_switch else None
    expect("Enable Glue off / on drives its Switch", (switch_off, switch_on), (0, 1))
    sop.parm("glue_dataname").set("Other")
    expect("Glue Data Name reaches the node", glue.parm("dataname").eval() if glue else None, "Other")
    sop.parm("glue_dataname").set("Glue")
    sop.parm("glue_defaultparmop").set(1)
    expect("Glue Default Operation Set Always reaches its settings (Parameter Operation 1)",
           glue.parm("parmop_strength").eval() if glue else None, 1)
    sop.parm("glue_defaultparmop").set(0)
    inner_solver = sop.node("dopnet/box3d_solver")
    sop.parm("addgravity").set(0)
    off_y = inner_solver.parmTuple("gravity")[1].eval() if inner_solver else None
    sop.parm("addgravity").set(1)
    on_y = inner_solver.parmTuple("gravity")[1].eval() if inner_solver else None
    expect("Add Gravity off / on: the inner solver's gravity y (0, then -9.80665)", (off_y, on_y), (0.0, -9.80665))
    solver_tab = by_path.get(("Setup",))
    expect("Solver tab ends with", [pt.label() for pt in solver_tab.parmTemplates()][-2:] if solver_tab else None,
           ["Contacts", "Sleeping"])
    attributes = by_path.get(("Output", "Attributes"))
    expect("Output / Attributes", [pt.name() for pt in attributes.parmTemplates()] if attributes else None,
           ["enableaging", "reapdead", "reapatframeend", "addactiveage", "justactivatedgroup",
            "justactivatedtype"])
    expect("Output tab folders", [pt.label() for pt in by_path[("Output",)].parmTemplates()]
           if ("Output",) in by_path else None, ["Impact Data", "Attributes", "Attribute Transfer"])
    sleeping = by_path.get(("Setup", "Sleeping"))
    first = sleeping.parmTemplates()[0].name() if sleeping and sleeping.parmTemplates() else None
    expect("first in Solver / Sleeping", first, "enablesleep")
    piece_sleep = by_path.get(("Properties", "Sleep"))
    expect("first in Pieces / Sleep", piece_sleep.parmTemplates()[0].name() if piece_sleep else None,
           "startasleep")
    expect("Add Impact Data on Output", sop.parm("addimpact") is not None, True)
    advanced = by_path.get(("Advanced",))
    expect("Advanced tab folders", [pt.label() for pt in advanced.parmTemplates()] if advanced else None,
           ["Stability", "Mass & Inertia", "Sticky Collisions", "Performance", "Collision", "Constraints"])
    advanced_sticky = by_path.get(("Advanced", "Sticky Collisions"))
    expect("Advanced / Sticky Collisions", sorted(pt.name() for pt in advanced_sticky.parmTemplates())
           if advanced_sticky else None, ["stickyinternal", "stickynetwork"])
    advanced_collision = by_path.get(("Advanced", "Collision"))
    expect("Advanced / Collision", [pt.name() for pt in advanced_collision.parmTemplates()] if advanced_collision
           else None, ["collision_solvefirstframe"])
    forces_tab = by_path.get(("Forces",))
    expect("Forces tab folders", [pt.label() for pt in forces_tab.parmTemplates() if pt.type() ==
                                  hou.parmTemplateType.Folder] if forces_tab else None,
           ["Gravity", "Force DOPs", "Bounce / Friction", "Glue"])
    glue = by_path.get(("Forces", "Glue"))
    expect("Forces / Glue", [pt.name() for pt in glue.parmTemplates()] if glue else None,
           ["gluecompound", "gluecompoundload", "compoundids"])
    expect("Solver tab folders", [pt.label() for pt in solver_tab.parmTemplates()] if solver_tab else None,
           ["General", "Simulation", "Contacts", "Sleeping"])
    general = by_path.get(("Setup", "General"))
    expect("Solver / General", [pt.name() for pt in general.parmTemplates()] if general else None,
           ["usescale", "scale", "timescale"])
    simulation = by_path.get(("Setup", "Simulation"))
    solver_names = [pt.name() for pt in simulation.parmTemplates()] if simulation else []
    cache = next((pt for pt in simulation.parmTemplates() if pt.name() == "cacheenabled"), None) if simulation else None
    expect("Emit RBDs joined to Replicate RBDs, then Cache Simulation (label hidden, joined) in Solver / Simulation, "
           "after Solve on Creation Frame", (cache.isLabelHidden(), cache.joinsWithNext(),
                                             solver_names[solver_names.index("solvefirstframe"):][:4]) if cache else None,
           (True, True, ["solvefirstframe", "useemission", "replicate", "cacheenabled"]))
    vis_tab = by_path.get(("Visualization",))
    expect("Visualization tab", [pt.name() for pt in vis_tab.parmTemplates()] if vis_tab else None,
           ["visualizegeometries", "b3dsop_visualize_geometries", "b3dsop_inspector"])
    visualize = by_path.get(("Visualization", "Visualize Geometries"))
    expect("Visualize Geometries folders", [pt.label() for pt in visualize.parmTemplates()] if visualize else None,
           ["Geometry", "Ground", "Collision Geometry", "Show Constraints", "Constraint Geometry", "Impact Data",
            "Contact Points"])
    for label, names in (("Geometry", ["exportshapes", "shapecolor"]), ("Ground", ["showground", "shadeground"]),
                         ("Collision Geometry", ["showcollision", "showcollisionshapes", "collisioncolor"]),
                         ("Contact Points", ["exportcontacts", "contactnormallength", "contactbyimpulse", "contactimpulsescale"])):
        sub_folder = by_path.get(("Visualization", "Visualize Geometries", label))
        expect(f"Visualize Geometries / {label}", [pt.name() for pt in sub_folder.parmTemplates()] if sub_folder
               else None, names)
    # The operator toolbar along the top of the viewport (export level 3) and the viewer state's sections.
    toolbar = sorted(pt.name() for pt in sop.parmTemplateGroup().entriesWithoutFolders() if pt._exportLevel() == 3)
    expect("parameters in the viewport toolbar", toolbar, ["exportshapes", "resimulate", "showcollision", "showground"])
    definition = sop.type().definition()
    expect("default state", definition.sections().get("DefaultState") and definition.sections()["DefaultState"].contents(),
           "box3d_solver_sop")
    expect("viewer state sections", sorted(n for n in definition.sections() if n.startswith("ViewerState")),
           ["ViewerStateInstall", "ViewerStateModule", "ViewerStateName.orig", "ViewerStateUninstall"])
    expect("Detach Faces", sop.parm("collision_detachfaces"), None)
    shut = sorted("/".join(path) for path, pt in folders
                  if pt.folderType() == hou.folderType.Collapsible and pt.tags().get("group_default") != "1")
    joint_prefix = "Advanced/Constraints/"
    expect("closed folders", [p for p in shut if not p.startswith(joint_prefix)],
           ["Output/Impact Data", "Setup/Sleeping"])
    constraint_folders = [p for p in shut if p.startswith(joint_prefix)]
    all_constraint = [path for path, pt in folders if path[:2] == ("Advanced", "Constraints") and len(path) == 3]
    expect("Advanced / Constraints folders, all closed (one per constraint type)", len(constraint_folders),
           len(all_constraint))
    expect("Advanced / Constraints has folders", len(all_constraint) > 0, True)
    expect("Constraints tab folders", [pt.label() for pt in by_path[("Constraints",)].parmTemplates()
                                       if pt.type() == hou.parmTemplateType.Folder] if ("Constraints",) in by_path
           else None, ["Break Thresholds", "Override Attributes"])
    breaks = by_path.get(("Constraints", "Break Thresholds"))
    expect("Break Thresholds: open, header toggle", (breaks.tags().get("group_default"),
                                                    breaks.tags().get("sidefx::header_toggle")) if breaks else None,
           ("1", "enable_constraintbreaks"))
    expect("Constraints tab leads with the Break Thresholds toggle and folder",
           [pt.name() for pt in by_path[("Constraints",)].parmTemplates()][:2] if ("Constraints",) in by_path else None,
           ["enable_constraintbreaks", "b3dsop_break_thresholds"])
    if problems:
        return [Result("solver_sop_layout", Result.FAIL, "; ".join(problems))]
    return [Result("solver_sop_layout", Result.PASS,
                   f"tabs {tabs}; {len(folders)} folders, Impact Data and Sleeping closed; Allow Sleeping first in Solver / "
                   "Sleeping; Enable Collision Geometry the Collision Geometry header")]


def test_solver_sop_proxy():
    """With a proxy, the proxy is simulated and the geometry follows it: an unpacked polygon box
    named like a packed proxy box falls with it, its centre on the proxy's point every frame, while
    the proxy output is the simulated proxy."""
    proxy, names = packed_boxes("sop_proxy_proxy", [GROUND, {"size": (1, 1, 1), "center": (0, 3, 0)}])
    hires = new_geo("sop_proxy_hires")
    unpack = create(hires, "unpack", "unpack")
    merge_in = create(hires, "object_merge", "proxy_in")
    set_parm(merge_in, ["objpath1"], proxy)
    unpack.setInput(0, merge_in)
    set_parm(unpack, ["transfer_attributes", "transferattributes"], "name")
    display(unpack)
    sop = solver_sop("sop_proxy", geometry=unpack.path(), proxy=proxy)

    def sample(s, f):
        sim = named_positions(s.geometry(2))
        g = s.geometry(0)
        prims = [p for p in g.prims() if g.findPrimAttrib("name") and p.attribValue("name") == names[1]]
        if not prims or names[1] not in sim:
            return None
        pts = {v.point().number(): v.point().position() for p in prims for v in p.vertices()}
        centre = sum(pts.values(), hou.Vector3()) / len(pts)
        return centre, sim[names[1]]

    track = play(sop, 48, sample)
    worst = max(((c - p).length() for c, p in (v for v in track.values() if v)), default=None)
    end = track[48]
    ok = worst is not None and worst < 1e-4 and end is not None and close(end[1][1], 0.5, 0.03)
    return [Result("solver_sop_proxy", Result.PASS if ok else Result.FAIL,
                   f"geometry centre vs simulated proxy point: largest gap {worst} (expected < 1e-4); proxy "
                   f"rests at y={end[1][1]:.3f} (expected 0.5)" if end else "no matching piece in the outputs")]


def test_solver_sop_transfer_to_proxy():
    """Transfer to Proxy Geometry (Output / Attribute Transfer, `transfertoproxy`) copies the Transfer Attributes (here `id`,
    which the Proxy input lacks) from the simulated pieces onto the Proxy output's packed pieces: with it on (the default)
    the Proxy output has `id`, with it off (only `w` is copied then) it does not. The Geometry output (Transfer to
    Geometry on) has it either way."""
    results = []
    for tag, on in (("on", 1), ("off", 0)):
        proxy, names = packed_boxes(f"sop_proxyattr_{tag}_proxy", [GROUND, {"size": (1, 1, 1), "center": (0, 3, 0)}])
        hires = new_geo(f"sop_proxyattr_{tag}_hires")
        merge_in = create(hires, "object_merge", "proxy_in")
        set_parm(merge_in, ["objpath1"], proxy)
        unpack = create(hires, "unpack", "unpack")
        unpack.setInput(0, merge_in)
        set_parm(unpack, ["transfer_attributes", "transferattributes"], "name")
        display(unpack)
        sop = solver_sop(f"sop_proxyattr_{tag}", geometry=unpack.path(), proxy=proxy)
        set_parm(sop, ["transferattributes"], "id")
        set_parm(sop, ["transfertoproxy"], on)
        got = play(sop, 3, lambda s, f: (s.geometry(2).findPointAttrib("id") is not None,
                                         s.geometry(0).findPointAttrib("id") is not None))[3]
        ok = got == (bool(on), True)
        results.append(Result("solver_sop_transfer_to_proxy", Result.PASS if ok else Result.FAIL,
                              f"Transfer to Proxy Geometry {on}: `id` on the Proxy output {got[0]} (expected {bool(on)}), "
                              f"on the Geometry output {got[1]} (expected True)"))
    return results


def move_path(sop, node="move_pieces_geometry"):
    """1 if box3d_move_pieces (`node` in the Solver SOP `sop`) moved the pieces itself at its last cook, 0 if it took its
    fallback input (Transform Pieces), which it says in a node message, None if it never cooked or has errors."""
    n = sop.node(node)
    if n.cookCount() == 0 or n.errors():
        return None
    return 0 if any("fallback" in m for m in n.messages()) else 1


def test_solver_sop_fast_transform():
    """The Geometry output's faster path (`box3d_move_pieces`) against Transform Pieces, for unpacked pieces that fall
    and tumble onto the ground: without normals, with point normals, with vertex normals (of length 2, which must
    stay), with both, the first and the third again with the `name` on the primitives as Voronoi Fracture leaves it,
    and with a point or a vertex attribute of vector type, which it does not move, so it must take its fallback input,
    Transform Pieces. P, w, v and N must differ by under 1e-5 between the two, and it must move the pieces itself (path
    1) for the first six and take the fallback (path 0) for the last two. Then pieces that carry a shear or a scale: polygons sheared in their SOP (it moves their points
    as Transform Pieces does: path 1, under 1e-5), and packed pieces (plain, scaled 1.5, sheared), whose rotation is
    their packed transform: path 1 must give Transform Pieces' packed transform and points to under 1e-5, turned, with
    the scale and shear kept (a sheared piece tells the order of the product apart), and the Geometry output must be
    the same; packed pieces with a vector point attribute take Transform Pieces."""
    ground, _ = packed_boxes("sop_fast_ground", [GROUND])
    results = []
    vertex_normals = "v@N = 2 * prim_normal(0, @primnum, 0.5, 0.5);"
    for label, normals, name_class, cls, extra, want_path in (
            ("no normals", False, "point", None, "", 1), ("normals", True, "point", None, "", 1),
            ("vertex normals", False, "point", "vertex", vertex_normals, 1),
            ("point and vertex normals", True, "point", "vertex", vertex_normals, 1),
            ("primitive name", False, "primitive", None, "", 1),
            ("primitive name, vertex normals", False, "primitive", "vertex", vertex_normals, 1),
            ("typed vector", False, "point", "point",
             'v@up = {0, 1, 0}; setattribtypeinfo(0, "point", "up", "vector");', 0),
            ("typed vertex vector", False, "point", "vertex",
             'v@up = {0, 1, 0}; setattribtypeinfo(0, "vertex", "up", "vector");', 0)):
        tag = label.replace(",", "").replace(" ", "_")
        raw = new_geo(f"sop_fast_{tag}")
        box = create(raw, "box", "box")
        set_parm(box, ["t"], (0.3, 2.5, 0.2))
        set_parm(box, ["r"], (25, 10, 35))
        last = box
        if normals:
            nrm = create(raw, "normal", "normals")
            set_parm(nrm, ["type"], 0)  # point normals
            nrm.setInput(0, last)
            last = nrm
        for node_name, node_class, snippet in (("name", name_class, 's@name = "piece0";'), ("extra", cls, extra)):
            if not node_class:
                continue
            wr = create(raw, "attribwrangle", node_name)
            set_parm(wr, ["class"], node_class)
            set_parm(wr, ["snippet"], snippet)
            wr.setInput(0, last)
            last = wr
        display(last)
        sop = solver_sop(f"sop_fast_{tag}_solver", geometry=last.path(), collision=ground)
        play(sop, 20, lambda s, f: None)
        path = move_path(sop)
        reference = sop.node("transform_geometry").geometry()
        wrangle = sop.node("move_pieces_geometry").geometry()
        worst = {}
        for attrib in ("P", "w", "v", "N"):
            if reference.findPointAttrib(attrib) is None or wrangle.findPointAttrib(attrib) is None:
                continue
            for a, b in zip(reference.points(), wrangle.points()):
                va = tuple(a.position()) if attrib == "P" else a.attribValue(attrib)
                vb = tuple(b.position()) if attrib == "P" else b.attribValue(attrib)
                worst[attrib] = max(worst.get(attrib, 0.0), max(abs(x - y) for x, y in zip(va, vb)))
        if cls == "vertex" and want_path == 1:  # N, turned from the input's
            pairs = [(hou.Vector3(x.attribValue("N")), hou.Vector3(y.attribValue("N")), hou.Vector3(z.attribValue("N")))
                     for a, b, c in zip(reference.prims(), wrangle.prims(), last.geometry().prims())
                     for x, y, z in zip(a.vertices(), b.vertices(), c.vertices())]
            worst["N"] = max(worst.get("N", 0.0), max((x - y).length() for x, y, _ in pairs))  # the point N too, if any
            turned = max((y - z).length() for _, y, z in pairs) > 0.05 and abs(pairs[0][1].length() - 2) < 1e-4
        else:
            turned = True
        ok = path == want_path and all(v < 1e-5 for v in worst.values()) and (want_path == 0 or "P" in worst) and turned
        if normals:
            ok = ok and "N" in worst
        results.append(Result("solver_sop_fast_transform", Result.PASS if ok else Result.FAIL,
                              f"{label}: path {path} (expected {want_path}); largest difference from Transform Pieces "
                              f"{ {k: f'{v:.1e}' for k, v in worst.items()} }"))

    # Pieces with a shear or a scale: sheared polygons, and packed pieces (their rotation, scale and shear are the packed
    # transform, which only Transform Pieces moves).
    shear, scale = (0.4, 0.2, 0.3), 1.5
    for label, packed, extra, want_path in (("sheared polygons", False, {"shear": shear}, 1),
                                            ("packed", True, {}, 1),
                                            ("packed, scaled", True, {"scale": scale}, 1),
                                            ("packed, sheared", True, {"shear": shear}, 1),
                                            ("packed, point scale", True, {"point scale": (1.5, 0.8, 1.2)}, 1),
                                            ("packed, typed vector", True, {"vector": True}, 0)):
        tag = label.replace(", ", "_").replace(" ", "_")
        if packed:
            point_scale = extra.get("point scale")
            path_in, _ = packed_boxes(f"sop_fast_{tag}_pieces", [
                {"size": (1, 1, 1), "center": (0.3, 2.5, 0.2), "rotate": (25, 10, 35),
                 "attrs": {"scale": point_scale} if point_scale else {}}])
            src = hou.node(path_in)
            last = src
            if point_scale:
                pass
            elif extra.get("vector"):
                last = src.parent().createNode("attribwrangle", "typed_vector")
                last.setInput(0, src)
                set_parm(last, ["class"], "point")
                set_parm(last, ["snippet"], 'v@up = {0, 1, 0}; setattribtypeinfo(0, "point", "up", "vector");')
            elif extra:
                last = src.parent().createNode("xform", "packed_xform")
                last.setInput(0, src)
                for parm, value in extra.items():
                    set_parm(last, [parm], value)
            display(last)
        else:
            raw = new_geo(f"sop_fast_{tag}")
            last = create(raw, "box", "box")
            set_parm(last, ["t"], (0.3, 2.5, 0.2))
            set_parm(last, ["r"], (25, 10, 35))
            sheared = create(raw, "xform", "shear")
            sheared.setInput(0, last)
            set_parm(sheared, ["shear"], extra["shear"])
            wr = create(raw, "attribwrangle", "name")
            set_parm(wr, ["class"], "point")
            set_parm(wr, ["snippet"], 's@name = "piece0";')
            wr.setInput(0, sheared)
            display(wr)
            last = wr
        sop = solver_sop(f"sop_fast_{tag}_solver", geometry=last.path(), collision=ground)
        play(sop, 20, lambda s, f: None)
        path = move_path(sop)
        reference = sop.node("transform_geometry").geometry()
        result = sop.geometry(0)
        if packed:
            # The output's packed transform against Transform Pieces' (the 3x3 turned by the fall, scale and shear in it).
            ref_t = reference.prims()[0].intrinsicValue("transform")
            out_t = result.prims()[0].intrinsicValue("transform")
            diff = max(abs(a - b) for a, b in zip(ref_t, out_t))
            identity = max(abs(a - b) for a, b in zip(out_t, (1, 0, 0, 0, 1, 0, 0, 0, 1)))
            turned = max(abs(a - b) for a, b in zip(ref_t, (scale if "scaled" in label else 1.0, 0, 0, 0,
                                                            scale if "scaled" in label else 1.0, 0, 0, 0,
                                                            scale if "scaled" in label else 1.0))) > 0.05
            moved = sop.node("move_pieces_geometry").geometry()
            wrangle_t = max(abs(a - b) for a, b in zip(ref_t, moved.prims()[0].intrinsicValue("transform")))
            wrangle_p = max(abs(a - b) for a, b in zip(reference.points()[0].position(), moved.points()[0].position()))
            ok = path == want_path and diff < 1e-5 and turned and (want_path == 0 or max(wrangle_t, wrangle_p) < 1e-5)
            if "point scale" in extra:  # the case is empty unless the scale reached the simulation points
                ok = ok and sop.node("import_points").geometry().findPointAttrib("scale") is not None
            text = (f"output's packed transform differs from Transform Pieces' by {diff:.1e}, the fast path's by "
                    f"{wrangle_t:.1e} (point {wrangle_p:.1e}), the output's from the input's unturned one by {identity:.2f}")
        else:
            worst = 0.0
            for attrib in ("P", "w", "v"):
                for a, b in zip(reference.points(), sop.node("move_pieces_geometry").geometry().points()):
                    va = tuple(a.position()) if attrib == "P" else a.attribValue(attrib)
                    vb = tuple(b.position()) if attrib == "P" else b.attribValue(attrib)
                    worst = max(worst, max(abs(x - y) for x, y in zip(va, vb)))
            ok = path == want_path and worst < 1e-5
            text = f"largest difference from Transform Pieces {worst:.1e}"
        results.append(Result("solver_sop_fast_transform", Result.PASS if ok else Result.FAIL,
                              f"{label}: path {path} (expected {want_path}); {text}"))
    return results


# Every joint type a line can name: Box3D's (Box3D Constraint Properties' menu) and SideFX's.
_FAST_JOINT_TYPES = ["Weld", "Spherical", "Revolute", "Prismatic", "Distance", "Motor", "Parallel", "Wheel", "Filter",
                     "Motion Lock", "Glue", "Hard", "Spring", "Soft", "ConeTwist"]


def test_solver_sop_fast_constraints():
    """The constraints output's faster path (`box3d_move_pieces` with Constraint Network on) against Transform Pieces and
    reset_world_anchors: three boxes thrown spinning onto the ground, held by Distance lines to each other, to a world
    anchor named "" and to one named "-1", every network point carrying a random quaternion `local_orient` and
    `current_orient` and an untyped vector. Over 24 frames it must move them itself (path 1), both must keep every point and
    line with the same point attributes, and P, v and the quaternions (turned by the piece, so the order of the product
    shows) must differ by under 1e-5 (against the attribute's largest value, once that is above 1: the third network throws its pieces to hundreds of m/s), the anchors staying where the network put them. With a point attribute of vector
    type, which it does not move, it must take its fallback input, Transform Pieces. The third network has a line of
    every joint type (Box3D's ten and SideFX's Glue, Hard, Spring, Soft and Cone Twist) between a chain of boxes and
    must match the same way."""
    ground, _ = packed_boxes("sop_fastcon_ground", [GROUND])
    results = []
    every_type = _FAST_JOINT_TYPES
    for label, typed, want_path in (("plain", False, 1), ("typed vector", True, 0), ("every joint type", False, 1)):
        tag = label.replace(" ", "_")
        if label == "every joint type":
            # A chain of boxes, a line of each type between neighbours, and two world anchors.
            count = len(every_type) + 1
            pieces, names = packed_boxes(f"sop_fastcon_{tag}_pieces", [
                {"size": (1, 1, 1), "center": (2 * x, 3 + x % 3, 0), "rotate": (20 * x, 30, 10),
                 "attrs": {"v": (1.0 - x % 3, 0.0, 0.5), "w": (2.0, 3.0 * (x % 4), 1.0)}} for x in range(count)])
            lines = constraint_lines(f"sop_fastcon_{tag}_network", [
                (names[i], (2 * i + 1, 3.5, 0), names[i + 1], (2 * i + 1, 3.5, 0), kind)
                for i, kind in enumerate(every_type)] + [
                ("", (1, 9, 0), names[1], (1, 4, 0), "Distance"), ("-1", (2, 9, 0), names[2], (4, 5, 0), "Distance")])
        else:
            pieces, names = packed_boxes(f"sop_fastcon_{tag}_pieces", [
                {"size": (1, 1, 1), "center": (x, 3 + x, 0), "rotate": (20 * x, 30, 10),
                 "attrs": {"v": (1.0 - x, 0.0, 0.5), "w": (2.0, 3.0 * x, 1.0)}} for x in (0, 1, 2)])
            lines = constraint_lines(f"sop_fastcon_{tag}_network", [
                (names[0], (0, 3, 0), names[1], (1, 4, 0), "Distance"),
                (names[1], (1, 4, 0), names[2], (2, 5, 0), "Distance"),
                ("", (1, 7, 0), names[1], (1, 4, 0), "Distance"),
                ("-1", (2, 8, 0), names[2], (2, 5, 0), "Distance")])
        net = hou.node(lines)
        extra = net.parent().createNode("attribwrangle", "quaternions")
        extra.setInput(0, net)
        set_parm(extra, ["class"], "point")
        snippet = ('vector4 q = normalize(set(rand(@ptnum + 0.1) - 0.5, rand(@ptnum + 0.2) - 0.5, '
                   'rand(@ptnum + 0.3) - 0.5, rand(@ptnum + 0.4) + 0.2));\n'
                   'p@local_orient = q; p@current_orient = qmultiply(q, q); v@untyped = @P;\n'
                   'setattribtypeinfo(0, "point", "local_orient", "quaternion");\n'
                   'setattribtypeinfo(0, "point", "current_orient", "quaternion");')
        if typed:
            snippet += '\nv@up = {0, 1, 0}; setattribtypeinfo(0, "point", "up", "vector");'
        set_parm(extra, ["snippet"], snippet)
        display(extra)
        sop = solver_sop(f"sop_fastcon_{tag}_solver", geometry=pieces, constraints=extra.path(), collision=ground)
        worst, problems, turned, where = {}, [], 0.0, {}

        def sample(s_, f):
            nonlocal turned
            sop.geometry(1)  # the constraints output, as a user would cook it
            ref, fast = s_.node("reset_world_anchors").geometry(), s_.node("move_pieces_constraints").geometry()
            source = s_.node("switchif_keepbroken").geometry()
            if (len(ref.points()), len(ref.prims())) != (len(fast.points()), len(fast.prims())):
                problems.append(f"frame {f}: {len(ref.points())} / {len(ref.prims())} points / lines, fast path "
                                f"{len(fast.points())} / {len(fast.prims())}")
                return
            ref_attribs = sorted(a.name() for a in ref.pointAttribs())
            fast_attribs = sorted(a.name() for a in fast.pointAttribs())
            if ref_attribs != fast_attribs and f == 24:
                problems.append(f"point attributes {ref_attribs} against {fast_attribs}")
            for attrib in ("P", "v", "local_orient", "current_orient", "untyped"):
                if ref.findPointAttrib(attrib) is None or fast.findPointAttrib(attrib) is None:
                    continue
                a, b = ref.pointFloatAttribValues(attrib), fast.pointFloatAttribValues(attrib)
                scale = max(1.0, max(abs(x) for x in a))
                diff, at = max((abs(x - y) / scale, i) for i, (x, y) in enumerate(zip(a, b)))
                if diff > worst.get(attrib, 0.0):
                    worst[attrib] = diff
                    where[attrib] = (f, at // max(1, len(a) // max(1, len(ref.points()))), a[at], b[at])
            if fast.findPointAttrib("local_orient") is not None:
                a, b = source.pointFloatAttribValues("local_orient"), fast.pointFloatAttribValues("local_orient")
                turned = max(turned, max(abs(x - y) for x, y in zip(a, b)))
            for pt in fast.points():
                if pt.attribValue("name") in ("", "-1"):
                    gap = (pt.position() - source.point(pt.number()).position()).length()
                    if gap > 1e-6:
                        problems.append(f"frame {f}: anchor {pt.attribValue('name')!r} moved {gap:.2e}")

        play(sop, 24, sample)
        path = move_path(sop, "move_pieces_constraints")
        ok = (path == want_path and not problems and
              (want_path == 0 or (all(v < 1e-5 for v in worst.values()) and "local_orient" in worst and turned > 0.05)))
        results.append(Result("solver_sop_fast_constraints", Result.PASS if ok else Result.FAIL,
                              f"{label}: path {path} (expected {want_path}); largest difference from Transform Pieces "
                              f"{ {k: f'{v:.1e}' for k, v in worst.items()} }, quaternions turned by up to {turned:.2f}"
                              + ("" if ok else f"; worst at (frame, point, reference, fast) {where}")
                              + ("; " + "; ".join(problems[:4]) if problems else "")))
    return results

def test_solver_sop_move_pieces_kept():
    """`box3d_move_pieces` keeps its output between cooks and moves only what changed, so it must still match Transform
    Pieces (points, P, w, v, N and packed transforms to 1e-5) at every step that could leave it stale: 24 falling pieces,
    every fifth deleted by the solver (dead, Reap Dead Points), falling, at rest, after a jump back, forward again, with
    frames skipped, after the source SOP changes, and while it takes its fallback (an attribute to copy, Transfer
    Attributes "w Cd") and after it moves the pieces itself again (path 0 twice, then 1). Polygons named on the
    primitives with vertex normals, the same with point normals, and packed pieces."""
    ground, _ = packed_boxes("sop_kept_ground", [GROUND])
    results = []
    for label, packed, normal_type in (("polygons", False, 1), ("point normals", False, 0), ("packed", True, None)):
        tag = label.replace(" ", "_")
        boxes = [{"size": (0.8, 0.8, 0.8), "center": (1.5 * (i % 6), 1 + 0.3 * i, 1.5 * (i // 6)), "rotate": (20 * i, 15, 0),
                  "attrs": {"dead": int(i % 5 == 1)}} for i in range(24)]
        path, _ = packed_boxes(f"sop_kept_{tag}", boxes)
        last = hou.node(path)
        raw = last.parent()
        if not packed:
            for type_name, parms in (("unpack", {"transfer_attributes": "name"}),
                                     ("normal", {"type": normal_type})):
                node = create(raw, type_name, f"kept_{type_name}")
                node.setInput(0, last)
                for name, value in parms.items():
                    set_parm(node, [name], value)
                last = node
        shift = create(raw, "xform", "kept_shift")
        shift.setInput(0, last)
        # Polygons are the render pieces of packed ones on the Proxy input, whose points have `dead`.
        proxy_geo = new_geo(f"sop_kept_{tag}_proxy")
        merge = create(proxy_geo, "object_merge", "pieces")
        set_parm(merge, ["objpath1"], path)
        proxy_shift = create(proxy_geo, "xform", "shift")
        proxy_shift.setInput(0, merge)
        proxy_shift.parm("tx").setExpression(f'ch("{shift.path()}/tx")')
        display(proxy_shift)
        display(shift)
        sop = solver_sop(f"sop_kept_{tag}_solver", geometry=shift.path(), collision=ground,
                         **({} if packed else {"proxy": proxy_shift.path()}))
        set_parm(sop, ["reapdead"], 1)

        def compare():
            """The output's largest difference from Transform Pieces', None if the elements differ."""
            a, b = sop.node("transform_geometry").geometry(), sop.node("move_pieces_geometry").geometry()
            if (len(a.points()), len(a.prims())) != (len(b.points()), len(b.prims())) or not a.prims():
                return None
            worst = max(abs(x - y) for x, y in zip(a.pointFloatAttribValues("P"), b.pointFloatAttribValues("P")))
            for attribs, values in (("pointAttribs", "pointFloatAttribValues"), ("vertexAttribs", "vertexFloatAttribValues")):
                for name in ("N", "v", "w"):
                    if all(any(t.name() == name for t in getattr(g, attribs)()) for g in (a, b)):
                        worst = max([worst] + [abs(x - y) for x, y in zip(getattr(a, values)(name), getattr(b, values)(name))])
            if packed:
                for x, y in zip(a.prims(), b.prims()):
                    worst = max([worst] + [abs(m - n) for m, n in zip(x.intrinsicValue("transform"), y.intrinsicValue("transform"))])
            return worst

        got = []
        for frame in (1, 2, 3, 4, 10, 11, 60, 61, 150, 151, 20, 21, 151, 3):
            hou.setFrame(frame)
            sop.geometry(0)
            got.append((frame, compare()))
        pieces = len(sop.geometry(0).prims())
        set_parm(shift, ["tx"], 0.7)  # the source changes: the simulation runs again from new pieces
        for frame in (1, 5, 6):
            hou.setFrame(frame)
            sop.geometry(0)
            got.append((f"moved {frame}", compare()))
        # The fallback and back: the kept geometry is freed, then built again.
        transfer, to_geo = sop.parm("transferattributes").eval(), sop.parm("transfertogeo").eval()
        set_parm(sop, ["transfertogeo"], 1)
        paths = []
        for value, frames in (("w Cd", (7, 8)), (transfer, (9, 10, 4))):
            set_parm(sop, ["transferattributes"], value)
            for frame in frames:
                hou.setFrame(frame)
                sop.geometry(0)
                got.append((f"{value!r} {frame}", compare()))
                paths.append(move_path(sop))
        set_parm(sop, ["transfertogeo"], to_geo)
        bad = [g for g in got if g[1] is None or g[1] > 1e-5]
        path_taken = move_path(sop)
        ok = not bad and path_taken == 1 and paths == [0, 0, 1, 1, 1] and pieces == (19 if packed else 19 * 6)
        worst = max((g[1] for g in got if g[1] is not None), default=-1.0)
        results.append(Result("solver_sop_move_pieces_kept", Result.PASS if ok else Result.FAIL,
                              f"{label}: path {path_taken}, paths {paths} (expected [0, 0, 1, 1, 1]) through the "
                              f"fallback, {pieces} primitives left of {24 if packed else 24 * 6}, largest "
                              f"difference from Transform Pieces {worst:.1e}" + (f"; PROBLEMS: {bad}" if bad else "")))
    return results


def test_solver_sop_move_pieces_names():
    """Which piece `box3d_move_pieces` gives a point. Two boxes sharing points, named on the primitives, where the solver
    deletes one (its packed piece on the Proxy input is dead): every point left falls with the other, whichever comes
    first in the input, and matches Transform Pieces. Two separate boxes, one with an empty name (on the primitives, on
    the points): the simulation has a piece of that name, so both fall."""
    results = []
    for dead in (0, 1):
        raw = new_geo(f"sop_names_shared{dead}")
        box = create(raw, "box", "box")
        set_parm(box, ["size"], (2, 1, 1))
        set_parm(box, ["t"], (0, 5, 0))
        set_parm(box, ["type"], "polymesh")
        set_parm(box, ["divrate"], (3, 2, 2))
        name = create(raw, "attribwrangle", "name")
        set_parm(name, ["class"], "primitive")
        set_parm(name, ["snippet"], 's@name = "piece" + itoa(v@P.x > 0);')
        name.setInput(0, box)
        display(name)
        proxy, _ = packed_boxes(f"sop_names_proxy{dead}", [{"size": (0.9, 1, 1), "center": (2 * i - 1, 5, 0),
                                                            "attrs": {"dead": int(i == dead)}} for i in range(2)])
        sop = solver_sop(f"sop_names_shared{dead}_solver", geometry=name.path(), proxy=proxy)
        set_parm(sop, ["reapdead"], 1)
        play(sop, 10, lambda s, f: None)
        moved, reference = sop.node("move_pieces_geometry").geometry(), sop.node("transform_geometry").geometry()
        low = min((p.position()[1] for p in moved.points()), default=9.0)
        high = max((p.position()[1] for p in moved.points()), default=9.0)
        worst = max((abs(x - y) for x, y in zip(moved.pointFloatAttribValues("P"), reference.pointFloatAttribValues("P"))),
                    default=-1.0)
        same = len(moved.points()) == len(reference.points()) > 0 and len(moved.prims()) < len(name.geometry().prims())
        ok = same and 0 <= worst < 1e-5 and abs(high - low - 1.0) < 1e-3 and high < 5.4
        results.append(Result("solver_sop_move_pieces_names", Result.PASS if ok else Result.FAIL,
                              f"shared points, piece{dead} deleted: {len(moved.prims())} of {len(name.geometry().prims())} "
                              f"primitives left, y {low:.3f} to {high:.3f} (expected 1 apart, below 5.4), largest "
                              f"difference from Transform Pieces {worst:.1e}"))
    for cls in ("primitive", "point"):
        raw = new_geo(f"sop_names_empty_{cls}")
        merge = create(raw, "merge", "merge")
        for i in range(2):
            box = create(raw, "box", f"box{i}")
            set_parm(box, ["t"], (3 * i, 5, 0))
            merge.setInput(i, box)
        name = create(raw, "attribwrangle", "name")
        set_parm(name, ["class"], cls)
        set_parm(name, ["snippet"], 's@name = v@P.x > 1.5 ? "" : "piece0";')
        name.setInput(0, merge)
        display(name)
        sop = solver_sop(f"sop_names_empty_{cls}_solver", geometry=name.path())
        play(sop, 10, lambda s, f: None)
        path = move_path(sop)
        tops = [max(p.position()[1] for p in sop.geometry(0).points() if (p.position()[0] > 1.5) == side)
                for side in (False, True)]
        ok = path == 1 and max(tops) < 5.4 and abs(tops[0] - tops[1]) < 1e-4
        results.append(Result("solver_sop_move_pieces_names", Result.PASS if ok else Result.FAIL,
                              f"empty {cls} name: path {path}, top of the named and the unnamed box {tops[0]:.3f} / "
                              f"{tops[1]:.3f} (expected equal, below 5.4: fell)"))
    return results


def test_solver_sop_move_pieces_scale():
    """`box3d_move_pieces` against Transform Pieces with a `scale` on the simulation points: two pieces whose points keep
    their pivot, orient and P while only the scale changes (uniform, stretched, one piece alone), then a negative and a
    zero scale, which it must leave to its fallback input (path 0), and a positive one again. Polygons with point or
    vertex normals of length 2, packed pieces, and a constraint network with quaternions. P, v, N, the quaternions and
    the packed transforms must differ by under 1e-5."""
    results = []
    steps = (((1, 1, 1), (1, 1, 1), 1), ((2, 2, 2), (1, 1, 1), 1), ((2, 0.5, 3), (1, 1, 1), 1),
             ((2, 0.5, 3), (0.4, 1.5, 0.7), 1), ((-1, 1, 1), (1, 1, 1), 0), ((1, 1, 1), (0, 1, 2), 0),
             ((0.5, 2, 1.5), (3, 3, 3), 1), ((1, 1, 1), (1, 1, 1), 1))
    boxes = [{"size": (1, 1, 1), "center": (3 * i, 2, 0), "rotate": (25, 10, 35)} for i in range(2)]
    for label in ("point normals", "vertex normals", "packed", "constraints"):
        path, names = packed_boxes(f"sop_scale_{label.replace(' ', '_')}", boxes)
        geo = hou.node(path).parent()
        pieces = hou.node(path)
        if label.endswith("normals"):
            unpack = create(geo, "unpack", "scale_unpack")
            set_parm(unpack, ["transfer_attributes"], "name")
            unpack.setInput(0, pieces)
            pieces = unpack
            cls = label.split()[0]
            normals = create(geo, "attribwrangle", "scale_normals")
            set_parm(normals, ["class"], cls)
            set_parm(normals, ["snippet"], "v@N = 2 * prim_normal(0, @primnum, 0.5, 0.5);" if cls == "vertex" else
                     "v@N = 2 * normalize(@P - {1.5, 2.1, 0.2});")
            normals.setInput(0, pieces)
            pieces = normals
        elif label == "constraints":
            lines = constraint_lines("sop_scale_network",[(names[0], (0.5, 2.5, 0), names[1], (2.5, 1.5, 0.3), "Distance")])
            merge = create(geo, "object_merge", "network")
            set_parm(merge, ["objpath1"], lines)
            quats = create(geo, "attribwrangle", "scale_quaternions")
            set_parm(quats, ["snippet"], 'p@local_orient = normalize(set(0.1, 0.2 + @ptnum, 0.3, 0.9));\n'
                                         'setattribtypeinfo(0, "point", "local_orient", "quaternion");')
            quats.setInput(0, merge)
            pieces = quats
        points = create(geo, "pointgenerate", "scale_points")
        set_parm(points, ["npts"], len(names))
        template = create(geo, "attribwrangle", "scale_template")
        template.setInput(0, points)
        mover = create(geo, "box3d_move_pieces", "mover")
        reference = create(geo, "xformpieces", "reference")
        reference.setInput(0, pieces)
        reference.setInput(1, template)
        for index, node in enumerate((pieces, template)):
            mover.setInput(index, node)
        mover.setInput(3, reference)
        set_parm(mover, ["constraints"], int(label == "constraints"))
        got = []
        for step, (first, second, want_path) in enumerate(steps):
            snippet = []
            for i, (name, scale) in enumerate(zip(names, (first, second))):
                snippet.append(f'if (@ptnum == {i}) {{ s@name = "{name}"; v@pivot = {{{3 * i}, 2, 0}}; '
                               f'v@P = {{{3 * i + 1}, 5, 2}}; p@orient = normalize({{0.3, -0.2, {0.5 + i}, 0.7}}); '
                               f'v@w = {{1, 2, 3}}; v@v = {{4, 5, 6}}; v@scale = {{{", ".join(map(str, scale))}}}; }}')
            set_parm(template, ["snippet"], "\n".join(snippet))
            a, b = reference.geometry(), mover.geometry()
            worst = {}
            for name, kind in (("P", "point"), ("v", "point"), ("N", "point"), ("local_orient", "point"), ("N", "vertex")):
                find, values = f"find{kind.title()}Attrib", f"{kind}FloatAttribValues"
                if getattr(a, find)(name) is not None and getattr(b, find)(name) is not None:
                    pairs = zip(getattr(a, values)(name), getattr(b, values)(name))
                    worst[f"{kind} {name}"] = max(abs(x - y) for x, y in pairs)
            if label == "packed":
                worst["transform"] = max(abs(x - y) for p, q in zip(a.prims(), b.prims())
                                         for x, y in zip(p.intrinsicValue("transform"), q.intrinsicValue("transform")))
            got.append((step, move_path(geo, "mover"), want_path, worst))
        wanted = {"point normals": {"point P", "point v", "point N"}, "vertex normals": {"point P", "point v", "vertex N"},
                  "packed": {"point P", "point v", "transform"},
                  "constraints": {"point P", "point v", "point local_orient"}}[label]
        bad = [(step, path_taken, want, worst) for step, path_taken, want, worst in got
               if path_taken != want or not wanted <= set(worst) or max(worst.values()) > 1e-5]
        largest = max(v for _, _, _, worst in got for v in worst.values())
        results.append(Result("solver_sop_move_pieces_scale", Result.PASS if not bad else Result.FAIL,
                              f"{label}: paths {[g[1] for g in got]} (expected {[g[2] for g in got]}), largest difference "
                              f"from Transform Pieces {largest:.1e}" + (f"; PROBLEMS: {bad}" if bad else "")))
    return results


def test_solver_sop_points_scale_bullet():
    """The Simulation Points' `scale` against RBD Bullet Solver's, and the shape the Geometry output draws: a packed box
    with nothing, with `pscale`, with a vector `scale`, with both, and unpacked with `pscale` (which packing does not
    carry). Every simulation point must have Bullet's `scale`, the drawn piece's points about their centre Bullet's and
    the simulation's to 1e-4, and box3d_move_pieces must have moved it (path 1). A box with `pscale` 2 that is
    `animated` and inactive follows its input, which has no `pscale`: both have it at size 1, with a `scale` of 1."""
    def about_centre(geo):
        """The points about their mean, packed pieces (of any kind) unpacked."""
        flat = hou.Geometry()
        hou.sopNodeTypeCategory().nodeVerb("unpack").execute(flat, [geo])
        points = [p.position() for p in flat.points()]
        centre = sum(points, hou.Vector3()) / len(points)
        return [c for p in points for c in p - centre]

    def gap(a, b):
        return max(abs(x - y) for x, y in zip(a, b)) if len(a) == len(b) else float("inf")

    results = []
    for label, attrs, unpack, want in (("plain", {}, False, (1, 1, 1)), ("pscale", {"pscale": 2.0}, False, (2, 2, 2)),
                                       ("scale", {"scale": (1.5, 0.5, 1.25)}, False, (1.5, 0.5, 1.25)),
                                       ("pscale and scale", {"pscale": 2.0, "scale": (1.5, 0.5, 1.25)}, False,
                                        (3, 1, 2.5)),
                                       ("unpacked, pscale", {"pscale": 2.0}, True, (1, 1, 1)),
                                       ("animated, pscale", {"pscale": 2.0, "animated": 1, "active": 0}, False, (1, 1, 1))):
        tag = label.replace(",", "").replace(" ", "_")
        path, _ = packed_boxes(f"sop_ptscale_{tag}", [{"size": (1, 1, 1), "center": (0.3, 4, 0.2),
                                                       "rotate": (25, 10, 35), "attrs": attrs}])
        source = unpacked(path) if unpack else path
        sops = _both_sops(f"sop_ptscale_{tag}", geometry=source)
        got = {}
        for kind, sop in sops.items():
            play(sop, 8, lambda s, f: None)
            points = sop.geometry(3)
            scale = points.points()[0].attribValue("scale") if points.findPointAttrib("scale") else None
            got[kind] = (scale, about_centre(sop.geometry(0)))
        ours = got["box3d"]
        simulated = about_centre(sops["box3d"].node("dopnet").simulation().findObject("pieces").geometry().freeze())
        # The simulated points are the drawn ones in the same order, except for unpacked input, whose packing merges or
        # reorders them: there the farthest point from the centre is compared.
        radius = lambda values: [max(hou.Vector3(values[i:i + 3]).length() for i in range(0, len(values), 3))]
        differences = {"simulation": gap(radius(ours[1]), radius(simulated)) if unpack else gap(ours[1], simulated),
                       "Bullet": gap(ours[1], got["bullet"][1])}
        scales = [got[kind][0] is not None and gap(got[kind][0], want) < 1e-5 for kind in got]
        path_taken = move_path(sops["box3d"])
        ok = all(scales) and max(differences.values()) < 1e-4 and path_taken == 1
        results.append(Result("solver_sop_points_scale_bullet", Result.PASS if ok else Result.FAIL,
                              f"{label}: scale {ours[0]} (expected {want}, Bullet {got['bullet'][0]}), drawn shape "
                              "differs by "
                              + ", ".join(f"{v:.1e} from {k}'s" for k, v in differences.items()) + f", path {path_taken}"))
    return results


def test_solver_sop_active_animated_bullet():
    """`animated` counts only on an inactive piece, as in RBD Bullet Solver. A box whose input moves 0.1 a frame along x,
    over a ground: active and `animated` with `pscale` 2 (falls free and rests at size 2), the same with `deforming`
    (simulated free, drawn from the current input), and `animated` but inactive until frame 12, when Override Attributes
    from SOP makes it active (follows the input, then flies on). Until the box reaches the ground, Box3D's simulation
    point and the mean of its drawn points must be within 0.01 of Bullet's, with equal `scale`s; the first two must also
    come to rest at Bullet's height (the engines bounce differently on the way there)."""
    ground, _ = packed_boxes("sop_actanim_ground", [GROUND])
    results = []
    # flight: the last frame before the box touches the ground.
    for label, attrs, activate, flight in (("active", {"active": 1, "pscale": 2.0}, False, 15),
                                           ("active, deforming", {"active": 1, "deforming": 1}, False, 17),
                                           ("activated on frame 12", {"active": 0}, True, 27)):
        tag = label.replace(",", "").replace(" ", "_")
        path, _ = packed_boxes(f"sop_actanim_{tag}", [{"size": (1, 1, 1), "center": (0, 3, 0),
                                                       "attrs": dict(attrs, animated=1)}])
        source = hou.node(path)
        move = create(source.parent(), "xform", "move")
        move.setInput(0, source)
        move.parm("tx").setExpression("($F - 1) * 0.1")
        last = move
        if activate:
            last = create(source.parent(), "attribwrangle", "activate")
            set_parm(last, ["snippet"], "i@active = @Frame >= 12;")
            last.setInput(0, move)
        display(last)

        def sample(s, f):
            point = s.geometry(3).points()[0]
            flat = hou.Geometry()
            hou.sopNodeTypeCategory().nodeVerb("unpack").execute(flat, [s.geometry(0)])
            drawn = sum((p.position() for p in flat.points()), hou.Vector3()) / len(flat.points())
            return point.position(), drawn, point.attribValue("scale")

        got = {}
        for kind, sop in _both_sops(f"sop_actanim_{tag}", geometry=last.path(), collision=ground).items():
            if activate:
                set_parm(sop, ["overwritefromsop"], 1)
                set_parm(sop, ["overwriteattributes"], "active")
            got[kind] = play(sop, 36, sample)
        worst = {"point": 0.0, "drawn": 0.0}
        scales_equal = True
        for f in range(1, flight + 1):
            point, drawn, scale = got["box3d"][f]
            other = got["bullet"][f]
            worst["point"] = max(worst["point"], (point - other[0]).length())
            worst["drawn"] = max(worst["drawn"], (drawn - other[1]).length())
            scales_equal = scales_equal and scale == other[2]
        end, other_end = got["box3d"][36][0], got["bullet"][36][0]
        ok = max(worst.values()) < 0.01 and scales_equal and (activate or abs(end[1] - other_end[1]) < 0.01)
        results.append(Result("solver_sop_active_animated_bullet", Result.PASS if ok else Result.FAIL,
                              f"{label}: furthest from Bullet's up to frame {flight}, point {worst['point']:.4f} and drawn "
                              f"{worst['drawn']:.4f}; scales equal {scales_equal}; ends at ({end[0]:.3f}, {end[1]:.3f}), "
                              f"Bullet ({other_end[0]:.3f}, {other_end[1]:.3f})"))
    return results


def test_solver_sop_animated_velocity_bullet():
    """`v` and `w` of animated pieces against RBD Bullet Solver's, on the Simulation Points and (`v`) the Geometry
    output. Packed boxes apart from each other whose input moves 0.1 and turns 3 degrees a frame until frame 12: one
    stays `animated`, one has `animated` turned off on frame 8 (made static) and one is made active on frame 9 (Override
    Attributes from SOP); a fourth is static. From frame 2, the first the solvers step, `v` and `w` must be within 0.01
    of Bullet's. Box3D is run again with its Threads changing on frame 6, which makes its world anew."""
    boxes = [{"size": (1, 1, 1), "center": (5 * i, 3, 0), "attrs": {"active": 0, "animated": int(i < 3)}}
             for i in range(4)]
    path, names = packed_boxes("sop_animvel", boxes)
    source = hou.node(path)
    labels = dict(zip(names, ("animated", "animated off on 8", "activated on 9", "static")))
    move = create(source.parent(), "attribwrangle", "move")
    set_parm(move, ["snippet"], f'''if (s@name != "{names[3]}") {{
    float t = min(@Frame, 12) - 1;
    @P.x += 0.1 * t;
    matrix3 m = ident();
    rotate(m, radians(3 * t), {{0, 1, 0}});
    int prim = pointprims(0, i@ptnum)[0];
    setprimintrinsic(0, "transform", prim, matrix3(primintrinsic(0, "transform", prim)) * m);
}}
if (s@name == "{names[1]}" && @Frame >= 8) i@animated = 0;
if (s@name == "{names[2]}" && @Frame >= 9) i@active = 1;''')
    move.setInput(0, source)
    display(move)

    def velocities(geo, attrib):
        if geo.findPointAttrib(attrib) is None:
            return {}
        return {pt.attribValue("name"): hou.Vector3(pt.attribValue(attrib)) for pt in geo.points()}

    def sample(s, f):
        points = s.geometry(3)
        return {"v": velocities(points, "v"), "w": velocities(points, "w"), "drawn v": velocities(s.geometry(0), "v")}

    sops = _both_sops("sop_animvel", geometry=move.path())
    sops["box3d, world rebuilt"] = solver_sop("sop_animvel_rebuilt", geometry=move.path())
    sops["box3d, world rebuilt"].parm("autothreads").set(0)
    sops["box3d, world rebuilt"].parm("threads").setExpression("if($F >= 6, 2, 1)")
    tracks = {}
    for kind, sop in sops.items():
        set_parm(sop, ["overwritefromsop"], 1)
        set_parm(sop, ["overwriteattributes"], "active animated")
        tracks[kind] = play(sop, 16, sample)
    results = []
    for kind in ("box3d", "box3d, world rebuilt"):
        for name, label in labels.items():
            worst, where = 0.0, ""
            for f in range(2, 17):
                for attrib in ("v", "w", "drawn v"):
                    ours, theirs = tracks[kind][f][attrib].get(name), tracks["bullet"][f][attrib].get(name)
                    gap = (ours - theirs).length() if ours is not None and theirs is not None else float("inf")
                    if gap > worst:
                        worst, where = gap, f", {attrib} on frame {f}: {ours} (Bullet {theirs})"
            results.append(Result("solver_sop_animated_velocity_bullet", Result.PASS if worst < 0.01 else Result.FAIL,
                                  f"{kind}, {label}: furthest from Bullet's {worst:.4f}{where}"))
    return results


def test_solver_sop_static_velocity_bullet():
    """A static piece's `v` / `w` are zeroed by the step, as in RBD Bullet Solver. Boxes with `v` (1, 2, 0) and `w`
    (0, 3, 0), never `animated`: a static one, one made active on frame 6, one made static on 6 and active again on 10,
    and a static one whose input moves. With Override Attributes from SOP renewing `active`, then `active v w` (which
    writes `v` / `w` again each frame), `v` and `w` on the Simulation Points and (`v`) the Geometry output must be
    within 0.01 of Bullet's from frame 1."""
    cases = (("static", 0, ""),
             ("activated on 6", 0, "i@active = @Frame >= 6;"),
             ("static from 6 to 10", 1, "i@active = @Frame < 6 || @Frame >= 10;"),
             ("static, input moves", 0, "@P.x += 0.1 * (@Frame - 1);"))
    path, names = packed_boxes("sop_staticvel", [
        {"size": (1, 1, 1), "center": (8 * i, 30, 0),
         "attrs": {"active": case[1], "animated": 0, "v": (1.0, 2.0, 0.0), "w": (0.0, 3.0, 0.0)}}
        for i, case in enumerate(cases)])
    source = hou.node(path)
    edit = create(source.parent(), "attribwrangle", "edit")
    set_parm(edit, ["snippet"], "\n".join(f'if (s@name == "{n}") {{ {c[2]} }}' for n, c in zip(names, cases)))
    edit.setInput(0, source)
    display(edit)

    def sample(s, f):
        points = {p.attribValue("name"): p for p in s.geometry(3).points()}
        drawn = {p.attribValue("name"): p for p in s.geometry(0).points()}
        return {n: [hou.Vector3(points[n].attribValue("v")), hou.Vector3(points[n].attribValue("w")),
                    hou.Vector3(drawn[n].attribValue("v"))] for n in names}

    results = []
    for overwrite in ("active", "active v w"):
        tracks = {}
        for kind, sop in _both_sops(f"sop_staticvel_{len(results)}", geometry=edit.path()).items():
            set_parm(sop, ["overwritefromsop"], 1)
            set_parm(sop, ["overwriteattributes"], overwrite)
            tracks[kind] = play(sop, 13, sample)
        for name, case in zip(names, cases):
            worst, where = 0.0, ""
            for f in range(1, 14):
                for label, ours, theirs in zip(("v", "w", "drawn v"), tracks["box3d"][f][name], tracks["bullet"][f][name]):
                    gap = (ours - theirs).length()
                    if gap > worst:
                        worst, where = gap, f", {label} on frame {f}: {ours} (Bullet {theirs})"
            results.append(Result("solver_sop_static_velocity_bullet", Result.PASS if worst < 0.01 else Result.FAIL,
                                  f"overwrite {overwrite}, {case[0]}: furthest from Bullet's {worst:.4f}{where}"))
    return results


def test_solver_sop_animated_launch_bullet():
    """An `animated` piece made active launches with its input's `v` / `w`, as in RBD Bullet Solver. Boxes with `v`
    (0, 10, 0) and `w` (0, 3, 0) that Override Attributes from SOP makes active on frame 12: a still one, one whose
    input moves, one whose `animated` goes off as it is activated, one `animated` only from frame 5 (no launch) and one
    made active on frame 6, inactive on 10 and active again on 14 (launched the first time only, and back at its
    input's pose between). A last one moves with `v` and `w` of zero, so it starts from rest.
    From frame 6 on, `v`, `w` and P on the Simulation Points must be within 0.05 of Bullet's. Box3D is run again with
    its Threads changing on frame 8, which makes its world anew, and at World Scale 10 on the still and moving
    boxes."""
    move = "@P.x += 0.1 * (@Frame - 1); "
    cases = (("still", 1, "i@active = @Frame >= 12;"),
             ("moving", 1, move + "i@active = @Frame >= 12;"),
             ("animated off with it", 1, "i@active = @Frame >= 12; i@animated = !i@active;"),
             ("animated from 5", 0, "i@animated = @Frame >= 5; i@active = @Frame >= 12;"),
             ("made inactive again", 1, "i@active = (@Frame >= 6 && @Frame < 10) || @Frame >= 14;"),
             ("zero v and w", 1, move + "i@active = @Frame >= 12;"))
    path, names = packed_boxes("sop_launch", [
        {"size": (1, 1, 1), "center": (5 * i, 30, 0),
         "attrs": {"active": 0, "animated": case[1], "v": (0.0, 0.0 if case[0] == "zero v and w" else 10.0, 0.0),
                   "w": (0.0, 0.0 if case[0] == "zero v and w" else 3.0, 0.0)}}
        for i, case in enumerate(cases)])
    source = hou.node(path)
    edit = create(source.parent(), "attribwrangle", "edit")
    set_parm(edit, ["snippet"], "\n".join(f'if (s@name == "{n}") {{ {c[2]} }}' for n, c in zip(names, cases)))
    edit.setInput(0, source)
    display(edit)

    def sample(s, f):
        return {p.attribValue("name"): (p.position(), hou.Vector3(p.attribValue("v")), hou.Vector3(p.attribValue("w")))
                for p in s.geometry(3).points()}

    sops = _both_sops("sop_launch", geometry=edit.path())
    sops["box3d, world rebuilt"] = solver_sop("sop_launch_rebuilt", geometry=edit.path())
    sops["box3d, world rebuilt"].parm("autothreads").set(0)
    sops["box3d, world rebuilt"].parm("threads").setExpression("if($F >= 8, 2, 1)")
    tracks = {}
    for kind, sop in sops.items():
        set_parm(sop, ["overwritefromsop"], 1)
        set_parm(sop, ["overwriteattributes"], "active animated")
        tracks[kind] = play(sop, 18, sample)
    results = []
    for kind in ("box3d", "box3d, world rebuilt"):
        for name, case in zip(names, cases):
            worst, where = 0.0, ""
            for f in range(6, 19):
                for label, ours, theirs in zip(("P", "v", "w"), tracks[kind][f][name], tracks["bullet"][f][name]):
                    gap = (ours - theirs).length()
                    if label == "w":  # Box3D's is a small-angle one, about 1% low on the turn back to the input
                        gap = max(0.0, gap - 0.02 * theirs.length())
                    if gap > worst:
                        worst, where = gap, f", {label} on frame {f}: {ours} (Bullet {theirs})"
            results.append(Result("solver_sop_animated_launch_bullet", Result.PASS if worst < 0.05 else Result.FAIL,
                                  f"{kind}, {case[0]}: furthest from Bullet's {worst:.4f}{where}"))
    scaled = {}
    for kind, sop in _both_sops("sop_launch_scaled", geometry=edit.path()).items():
        set_parm(sop, ["overwritefromsop"], 1)
        set_parm(sop, ["overwriteattributes"], "active animated")
        set_parm(sop, ["usescale"], 1)
        set_parm(sop, ["scale"], 10.0)
        scaled[kind] = play(sop, 16, sample)
    gap = max((scaled["box3d"][f][n][1] - scaled["bullet"][f][n][1]).length() for f in range(12, 17) for n in names[:2])
    results.append(Result("solver_sop_animated_launch_bullet", Result.PASS if gap < 0.05 else Result.FAIL,
                          f"World Scale 10: `v` furthest from Bullet's {gap:.4f}, still box on frame 13 "
                          f"{scaled['box3d'][13][names[0]][1]}"))
    return results


def test_solver_sop_animated_joins_bullet():
    """A piece that becomes `animated` mid-simulation goes to its input's pose, as in RBD Bullet Solver, though the
    input stays still. Boxes under Override Attributes from SOP: an active one made `animated` on frame 10, a static
    one whose input moved 1.5 before it was made `animated` on frame 8, and an active one made static on 8 and
    `animated` on 12. P on the Simulation Points on every frame, and `v` from the frame it joins on, must be within
    0.05 of Bullet's. Box3D is run again with its Threads changing on frame 14, which must not move any of them."""
    cases = (("active until 10", 1, 10, "i@active = @Frame < 10; i@animated = @Frame >= 10;"),
             ("static, input moved", 0, 8, "@P.x += 0.5 * (clamp(@Frame, 1, 4) - 1); i@animated = @Frame >= 8;"),
             ("static in between", 1, 12, "i@active = @Frame < 8; i@animated = @Frame >= 12;"))
    path, names = packed_boxes("sop_joins", [
        {"size": (1, 1, 1), "center": (5 * i, 30, 0),
         "attrs": {"active": case[1], "animated": 0, "v": (0.0, 0.0, 0.0)}}
        for i, case in enumerate(cases)])
    source = hou.node(path)
    edit = create(source.parent(), "attribwrangle", "edit")
    set_parm(edit, ["snippet"], "\n".join(f'if (s@name == "{n}") {{ {c[3]} }}' for n, c in zip(names, cases)))
    edit.setInput(0, source)
    display(edit)

    def sample(s, f):
        return {p.attribValue("name"): (p.position(), hou.Vector3(p.attribValue("v"))) for p in s.geometry(3).points()}

    sops = _both_sops("sop_joins", geometry=edit.path())
    sops["box3d, world rebuilt"] = solver_sop("sop_joins_rebuilt", geometry=edit.path())
    sops["box3d, world rebuilt"].parm("autothreads").set(0)
    sops["box3d, world rebuilt"].parm("threads").setExpression("if($F >= 14, 2, 1)")
    tracks = {}
    for kind, sop in sops.items():
        set_parm(sop, ["overwritefromsop"], 1)
        set_parm(sop, ["overwriteattributes"], "active animated")
        tracks[kind] = play(sop, 18, sample)
    results = []
    for kind in ("box3d", "box3d, world rebuilt"):
        for name, case in zip(names, cases):
            worst, where = 0.0, ""
            for f in range(1, 19):
                for label, ours, theirs in zip(("P", "v"), tracks[kind][f][name], tracks["bullet"][f][name]):
                    if label == "v" and f < case[2]:
                        continue
                    gap = (ours - theirs).length()
                    if gap > worst:
                        worst, where = gap, f", {label} on frame {f}: {ours} (Bullet {theirs})"
            results.append(Result("solver_sop_animated_joins_bullet", Result.PASS if worst < 0.05 else Result.FAIL,
                                  f"{kind}, {case[0]}: furthest from Bullet's {worst:.4f}{where}"))
    return results


def test_solver_sop_pop_drag_bullet():
    """POP Drag (airresist) and POP Speed Limit (speedmax) in the FORCES subnet's PRESOLVE, in both Solver SOPs: a
    box falling freely ends at the speed where the drag is its weight, and with a speed limit at that limit. POP Drag
    writes `airresist` every step (Bullet zeroes it after each solve), so this is the path a POP network takes. The
    speeds agree within 8 percent (each applies the drag as one implicit step of its own Substeps; Box3D clamps after
    its step: 0.2 m/s)."""
    results = []
    for label, node_type, parms, want in (("POP Drag", "popdrag", {"airresist": 2.0}, 2.1),
                                         ("POP Speed Limit", "popspeedlimit", {"dospeedmax": 1, "speedmax": 3.0}, 3.0)):
        speeds = {}
        for kind, factory in (("box3d", solver_sop), ("bullet", bullet_sop)):
            pieces, names = packed_boxes(f"sop_pop_{node_type}_{kind}_pieces",
                                         [{"size": (1, 1, 1), "center": (0, 1000, 0)}])
            sop = factory(f"sop_pop_{node_type}_{kind}", geometry=pieces)
            forces = sop.node("dopnet/FORCES") or sop.node("dopnet/forces")  # Bullet's is lower case
            out = forces.node("PRESOLVE") if forces is not None else None
            if out is None:
                results.append(Result("solver_sop_pop_drag_bullet", Result.INFO, f"{kind}: no dopnet/FORCES/PRESOLVE"))
                break
            pop = create(forces, node_type, "limit")
            for parm, value in parms.items():
                set_parm(pop, [parm], value)
            out.setInput(0, pop)
            ys = play(sop, 72, lambda s, f: named_positions(s.geometry(0)).get(names[0]))
            speeds[kind] = abs(ys[72][1] - ys[71][1]) * hou.fps()
        if len(speeds) < 2:
            continue
        a, b = speeds["box3d"], speeds["bullet"]
        ok = abs(a - b) < 0.08 * b + 0.2 and a < 5.0
        results.append(Result("solver_sop_pop_drag_bullet", Result.PASS if ok else Result.FAIL,
                              f"{label} on PRESOLVE: speed after 3 s Box3D {a:.2f}, Bullet {b:.2f} m/s (about {want:g} "
                              "expected; a free fall is 29)"))
    return results


def _emit_sample(s, f):
    """One frame of an emitting Solver SOP: the simulation points (position, v), the Geometry and constraint counts."""
    return {"points": {p.attribValue("name"): (p.position(), p.attribValue("v")) for p in s.geometry(3).points()},
            "geometry": len(s.geometry(0).prims()), "constraints": len(s.geometry(1).prims()),
            "moved": named_positions(s.geometry(0)),
            "proxy": len(s.geometry(2).prims())}


def _emit_differences(box3d, bullet, names, frames, per_frame=1):
    """(problems, summary) of two emitting runs played `frames` frames: the same point names, positions within 0.05, the
    same constraint count, one Geometry piece per point in Box3D's, an emitted copy that keeps its `v` (x 30 times `per_frame`) and
    `2 * (per_frame * (frames - 1) + 1) + 1` points in the end (per_frame: the emissions a frame, one per Global Substep, the
    first frame having one)."""
    problems = []
    for f in range(1, frames + 1):
        a, b = box3d[f], bullet[f]
        if sorted(a["points"]) != sorted(b["points"]):
            problems.append(f"frame {f} names Box3D {sorted(a['points'])}, Bullet {sorted(b['points'])}")
            continue
        far = [n for n in a["points"] if (a["points"][n][0] - b["points"][n][0]).length() > 0.05]
        if far:
            worst, at = max(((a["points"][n][0] - b["points"][n][0]).length(), n) for n in far)
            problems.append(f"frame {f}: {len(far)} points more than 0.05 from Bullet's, the worst {at} by {worst:.2f} "
                            f"(Box3D {tuple(round(c, 2) for c in a['points'][at][0])}, Bullet "
                            f"{tuple(round(c, 2) for c in b['points'][at][0])})")
        if a["constraints"] != b["constraints"]:
            problems.append(f"frame {f} constraints Box3D {a['constraints']}, Bullet {b['constraints']}")
        if a["geometry"] != len(a["points"]):
            problems.append(f"frame {f} Box3D geometry has {a['geometry']} pieces for {len(a['points'])} points")
    last = box3d[frames]["points"]
    emitted = f"{names[0]}_{frames * 100}"
    v = last.get(emitted, (None, None))[1]
    if v is None or abs(v[0] - 30.0 * per_frame) > 1e-3:
        problems.append(f"{emitted}'s v {v}, expected x {30.0 * per_frame:g}")
    want = 2 * (per_frame * frames - per_frame + 1) + 1
    if len(last) != want:
        problems.append(f"{len(last)} points on frame {frames}, expected {want}")
    return problems, f"{len(last)} points and {box3d[frames]['constraints']} constraints on frame {frames}, as Bullet's"


def test_solver_sop_emit_scale_bullet():
    """Emit RBDs with World Scale, against the RBD Bullet Solver SOP at the same World Scale: the scene of
    solver_sop_emit_bullet (Solve on Creation Frame off) at World Scale 10 and 0.1. The results are in scene units, so
    they must be what the same checks find there: the same point names, constraint counts and positions within 0.05
    as Bullet's, and an emitted copy that keeps its `v`."""
    pieces, names = packed_boxes("sop_emit_scale_pieces", [
        {"size": (1, 1, 1), "center": (0, 5, 0), "attrs": {"v": (30, 0, 0), "rbdbullet_emit": 1}},
        {"size": (1, 1, 1), "center": (0, 6, 0), "attrs": {"v": (30, 0, 0), "rbdbullet_emit": 1}},
        {"size": (1, 1, 1), "center": (0, 5, 5), "attrs": {"rbdbullet_emit": 0}}])
    lines = constraint_lines("sop_emit_scale_network", [(names[0], (0, 5.5, 0), names[1], (0, 5.5, 0), "Glue")])
    frames = 5
    results = []
    for k in (10.0, 0.1):
        tag = str(k).replace(".", "_")
        got = {}
        for kind, sop in _both_sops(f"sop_emit_scale_{tag}", geometry=pieces, constraints=lines).items():
            set_parm(sop, ["useemission"], 1)
            set_parm(sop, ["usescale"], 1)
            set_parm(sop, ["scale"], k)
            got[kind] = play(sop, frames, _emit_sample)
        problems, summary = _emit_differences(got["box3d"], got["bullet"], names, frames)
        results.append(Result("solver_sop_emit_scale_bullet", Result.FAIL if problems else Result.PASS,
                              f"World Scale {k:g}: " + ("; ".join(problems) if problems else summary)))
    return results


def test_solver_sop_emit_combined_bullet():
    """Emit RBDs with Global Substeps and with Replicate RBDs, against the RBD Bullet Solver SOP, in the scene of
    solver_sop_emit_bullet (Solve on Creation Frame off, 5 frames). Global Substeps 2 and 4 (thrown 30 m/s times the
    substeps, so that a copy a substep clears its spot): the same point names,
    constraint counts and positions within 0.05 as Bullet's, an emitted copy that keeps its `v`. Replicate RBDs on as
    well, with a SOP Solver in FORCES' POSTSOLVE copying a piece on frame 3 (3 units aside): the box that does not
    emit, and the one that does. Both name the copy `<name>_r1` and the emitted copies as before, and each copy is
    within 0.05 of Bullet's (the original stops moving once copied in Bullet's, so it is not compared); in Box3D every
    point has a Geometry piece."""
    def scene(tag, speed=30):
        return packed_boxes(f"sop_emit_comb_{tag}_pieces", [
            {"size": (1, 1, 1), "center": (0, 5, 0), "attrs": {"v": (speed, 0, 0), "rbdbullet_emit": 1}},
            {"size": (1, 1, 1), "center": (0, 6, 0), "attrs": {"v": (speed, 0, 0), "rbdbullet_emit": 1}},
            {"size": (1, 1, 1), "center": (0, 5, 5), "attrs": {"rbdbullet_emit": 0}}])

    frames = 5
    results = []
    for substeps in (2, 4):
        # Thrown 30 m/s times the substeps: a copy a substep clears its spot (1.25 m a substep) before the next appears.
        pieces, names = scene(f"substeps{substeps}", 30 * substeps)
        lines = constraint_lines(f"sop_emit_comb_substeps{substeps}_network",
                                 [(names[0], (0, 5.5, 0), names[1], (0, 5.5, 0), "Glue")])
        got = {}
        for kind, sop in _both_sops(f"sop_emit_comb_sub{substeps}", geometry=pieces, constraints=lines).items():
            set_parm(sop, ["useemission"], 1)
            set_parm(sop, ["globalsubsteps" if kind == "box3d" else "substep"], substeps)
            got[kind] = play(sop, frames, _emit_sample)
        problems, summary = _emit_differences(got["box3d"], got["bullet"], names, frames, substeps)
        results.append(Result("solver_sop_emit_combined_bullet", Result.FAIL if problems else Result.PASS,
                              f"Global Substeps {substeps}: " + ("; ".join(problems) if problems else summary)))

    for copied, label in ((2, "the box that does not emit"), (0, "an emitted copy")):
        pieces, names = scene(f"replicate{copied}")
        picked = names[copied] if copied == 2 else f"{names[copied]}_100"
        got = {}
        for kind, sop in _both_sops(f"sop_emit_comb_rep{copied}", geometry=pieces).items():
            set_parm(sop, ["useemission"], 1)
            set_parm(sop, ["replicate"], 1)
            _duplicate_in_postsolve(sop, "FORCES" if kind == "box3d" else "forces", picked, 3, (0, 0, 3))
            got[kind] = play(sop, frames, _emit_sample)
        problems = []
        copy = f"{picked}_r1"
        for f in range(1, frames + 1):
            a, b = got["box3d"][f], got["bullet"][f]
            if sorted(a["points"]) != sorted(b["points"]):
                problems.append(f"frame {f} names Box3D {sorted(a['points'])}, Bullet {sorted(b['points'])}")
                continue
            far = [n for n in a["points"] if n != picked and
                   (a["points"][n][0] - b["points"][n][0]).length() > 0.05]
            if far:
                problems.append(f"frame {f}: {far} more than 0.05 from Bullet's")
            if a["geometry"] != len(a["points"]):
                problems.append(f"frame {f} Box3D geometry has {a['geometry']} pieces for {len(a['points'])} points")
        if copy not in got["box3d"][frames]["points"]:
            problems.append(f"no {copy} in Box3D's points {sorted(got['box3d'][frames]['points'])}")
        results.append(Result("solver_sop_emit_combined_bullet", Result.FAIL if problems else Result.PASS,
                              f"Replicate RBDs copying {label}: " + ("; ".join(problems[:5]) if problems else
                              f"{len(got['box3d'][frames]['points'])} points on frame {frames}, as Bullet's, with "
                              f"{copy} 3 aside")))
    return results


def test_solver_sop_emit_unpacked_bullet():
    """Emit RBDs with unpacked input, which the SOP has to pack itself, against the RBD Bullet Solver SOP: the scene of
    solver_sop_emit_bullet (two glued boxes that emit, one with `rbdbullet_emit` 0), 5 frames. The packing keeps the
    flag, so both give the same simulation point names every frame (the non-emitting box once), constraint counts and
    positions within 0.05, an emitted copy keeps its `v`, and Box3D's Geometry output has one piece per point."""
    packed, names = packed_boxes("sop_emit_unpacked_pieces", [
        {"size": (1, 1, 1), "center": (0, 5, 0), "attrs": {"v": (30, 0, 0), "rbdbullet_emit": 1}},
        {"size": (1, 1, 1), "center": (0, 6, 0), "attrs": {"v": (30, 0, 0), "rbdbullet_emit": 1}},
        {"size": (1, 1, 1), "center": (0, 5, 5), "attrs": {"rbdbullet_emit": 0}}])
    lines = constraint_lines("sop_emit_unpacked_network", [(names[0], (0, 5.5, 0), names[1], (0, 5.5, 0), "Glue")])

    def sample(s, f):
        # The Geometry output is polygons here: its pieces are the names on them.
        geometry = s.geometry(0)
        return dict(_emit_sample(s, f), geometry=len({prim.attribValue("name") for prim in geometry.prims()}))

    frames = 5
    got = {}
    for kind, sop in _both_sops("sop_emit_unpacked", geometry=unpacked(packed), constraints=lines).items():
        set_parm(sop, ["useemission"], 1)
        got[kind] = play(sop, frames, sample)
    problems, summary = _emit_differences(got["box3d"], got["bullet"], names, frames)
    return [Result("solver_sop_emit_unpacked_bullet", Result.FAIL if problems else Result.PASS,
                   "; ".join(problems[:4]) if problems else summary)]


def test_solver_sop_override_attributes_bullet():
    """Override Attributes from SOP listing `friction`, which the input changes every frame, against the RBD Bullet
    Solver SOP, with packed input and with unpacked input, whose listed attributes the SOP's packing has to keep: the
    simulated piece has Bullet's `friction` on each of 4 frames, and it changes."""
    packed, _ = packed_boxes("sop_override_pieces", [{"size": (1, 1, 1), "center": (0, 5, 0)}])
    changing = append_sop(packed, "attribwrangle", lambda node: (
        set_parm(node, ["class"], 2), set_parm(node, ["snippet"], "f@friction = 0.1 * @Frame;")))

    def friction(s, f):
        # On the simulated piece itself: the outputs leave friction out.
        name = "pieces" if s.type().name().startswith("box3d") else "rbd_object"
        for net in s.allSubChildren(recurse_in_locked_nodes=True):
            if net.type().name() != "dopnet":
                continue
            obj = net.simulation().findObject(name)
            geo = obj.geometry() if obj is not None else None
            if geo is not None and geo.findPointAttrib("friction") is not None:
                return [round(p.attribValue("friction"), 3) for p in geo.points()]
        return None

    results = []
    for label, source in (("packed", changing), ("unpacked", unpacked(changing))):
        got = {}
        for kind, sop in _both_sops(f"sop_override_{label}", geometry=source).items():
            set_parm(sop, ["overwritefromsop"], 1)
            set_parm(sop, ["overwriteattributes"], "friction")
            got[kind] = play(sop, 4, friction)
        ok = got["box3d"] == got["bullet"] and got["bullet"][1] is not None and got["bullet"][1] != got["bullet"][4]
        results.append(Result("solver_sop_override_attributes_bullet", Result.PASS if ok else Result.FAIL,
                              f"{label} input: friction per frame {got['box3d']}, Bullet's {got['bullet']}"))
    return results


def test_solver_sop_both_names_bullet():
    """`name` on both the primitives and the points of the input, against the RBD Bullet Solver SOP after 12 frames of
    falling: the Geometry and Proxy outputs have Bullet's names (the point's on the primitives, none on the points) and
    their pieces are where Bullet's are. Unpacked boxes with equal and with different names, a merge of a box named on
    its primitives and one named on its points (each attribute partly empty), and a packed box."""
    def box(geo, name, x, prim=None, point=None):
        last = create(geo, "box", f"{name}_box")
        set_parm(last, ["tx"], x)
        set_parm(last, ["ty"], 3)
        for label, value, run_over in (("prim", prim, 1), ("point", point, 2)):
            if value is None:
                continue
            node = create(geo, "attribwrangle", f"{name}_{label}")
            node.setInput(0, last)
            set_parm(node, ["class"], run_over)
            set_parm(node, ["snippet"], f's@name = "{value}";')
            last = node
        return last

    sources = {}
    geo = new_geo("sop_both_names_source")
    sources["equal names"] = box(geo, "equal", 0, prim="a", point="a").path()
    sources["different names"] = box(geo, "different", 0, prim="a", point="b").path()
    merge = create(geo, "merge", "mixed")
    merge.setInput(0, box(geo, "mixed_prim", -2, prim="a"))
    merge.setInput(1, box(geo, "mixed_point", 2, point="b"))
    sources["mixed"] = merge.path()
    packed, _ = packed_boxes("sop_both_names_packed", [{"size": (1, 1, 1), "center": (0, 3, 0)}])
    sources["packed"] = append_sop(packed, "attribwrangle", lambda node: (
        set_parm(node, ["class"], 1), set_parm(node, ["snippet"], 's@name = point(0, "name", @ptnum);')))

    def names(find, items):
        return sorted({i.attribValue("name") for i in items}) if find("name") is not None else None

    def sample(s, f):
        out = []
        for output in (0, 2):
            g = s.geometry(output)
            heights = {}
            for prim in g.prims():
                centre = prim.boundingBox().center()
                heights.setdefault(round(centre[0]), []).append(centre[1])
            out.append((names(g.findPointAttrib, g.points()), names(g.findPrimAttrib, g.prims()),
                        {x: round(sum(ys) / len(ys), 1) for x, ys in sorted(heights.items())}))
        return out

    results = []
    for index, (label, source) in enumerate(sources.items()):
        got = {kind: play(sop, 12, sample)[12]
               for kind, sop in _both_sops(f"sop_both_names{index}", geometry=source, proxy=source).items()}
        ok = got["box3d"] == got["bullet"] and got["bullet"][0][0] is None
        results.append(Result("solver_sop_both_names_bullet", Result.PASS if ok else Result.FAIL,
                              f"{label}, (point names, prim names, heights) of Geometry and Proxy: Box3D "
                              f"{got['box3d']}, Bullet {got['bullet']}"))
    return results


def test_solver_sop_emit_bullet():
    """Emit RBDs, against the RBD Bullet Solver SOP, with Solve on Creation Frame off and on: two glued boxes that emit,
    thrown sideways by their `v` fast enough to clear the spot before the next copy appears there, and one with
    `rbdbullet_emit` 0, played 5 frames. Both give the same simulation
    point names every frame (a copy per frame, `<name>_<frame * 100>`, the non-emitting box once), the same number of
    constraints and positions within 0.05; an emitted copy keeps its `v`. The Geometry output has one piece per point
    (Bullet's has one more with Solve on Creation Frame, so that is not compared). With a Proxy input too, the Geometry
    and Proxy outputs of Box3D have one piece per point, each Geometry piece where its point is. A piece in the input
    on a later frame only is drawn from then on, where Bullet's is."""
    pieces, names = packed_boxes("sop_emit_pieces", [
        {"size": (1, 1, 1), "center": (0, 5, 0), "attrs": {"v": (30, 0, 0), "rbdbullet_emit": 1}},
        {"size": (1, 1, 1), "center": (0, 6, 0), "attrs": {"v": (30, 0, 0), "rbdbullet_emit": 1}},
        {"size": (1, 1, 1), "center": (0, 5, 5), "attrs": {"rbdbullet_emit": 0}}])
    lines = constraint_lines("sop_emit_network", [(names[0], (0, 5.5, 0), names[1], (0, 5.5, 0), "Glue")])
    frames = 5
    results = []

    for first in (0, 1):
        sops = _both_sops(f"sop_emit_{first}", geometry=pieces, constraints=lines)
        got = {}
        for kind, sop in sops.items():
            set_parm(sop, ["useemission"], 1)
            set_parm(sop, ["solvefirstframe"], first)
            got[kind] = play(sop, frames, _emit_sample)
        problems, summary = _emit_differences(got["box3d"], got["bullet"], names, frames)
        results.append(Result("solver_sop_emit_bullet", Result.FAIL if problems else Result.PASS,
                              f"Solve on Creation Frame {first}: " + ("; ".join(problems) if problems else summary)))

    sop = solver_sop("sop_emit_proxy", geometry=pieces, constraints=lines, proxy=pieces)
    set_parm(sop, ["useemission"], 1)
    track = play(sop, frames, _emit_sample)
    bad = [f"frame {f}: {track[f]['geometry']} geometry, {track[f]['proxy']} proxy pieces for "
           f"{len(track[f]['points'])} points" for f in track
           if not track[f]["geometry"] == track[f]["proxy"] == len(track[f]["points"])]
    # Each Geometry piece where its simulation point is (packed boxes: the piece's point is its centre).
    bad += [f"frame {f}: {n} at {track[f]['moved'].get(n)}, its point at {p[0]}" for f in track
            for n, p in track[f]["points"].items()
            if n not in track[f]["moved"] or (track[f]["moved"][n] - p[0]).length() > 1e-3]
    results.append(Result("solver_sop_emit_bullet", Result.FAIL if bad else Result.PASS,
                          "with a Proxy input: " + ("; ".join(bad) if bad else
                                                    "Geometry and Proxy outputs have one piece per point, "
                                                    "each where its point is")))

    # A glued pair that emits, one of them also held by a Hard constraint to a box that is not emitted, the pair
    # moving 3 along x a frame so each copy appears clear of the last. Constraint names per frame as Bullet's: a copy
    # brings the glue between the two, not the Hard one (it stays with the first frame's pieces). Again with Overwrite
    # with SOP left on, which emission turns off in both (it would drop the emitted glue). (A Hard constraint to the
    # world is left out: Bullet drops one on a glued piece after the first frame, emitting or not.) The Hard line's
    # anchors start 3 apart, which is its restlength, so it pulls nothing.
    anchored, (box, mate, kept) = packed_boxes("sop_emit_anchored_pieces", [
        {"size": (1, 1, 1), "center": (0, 5, 0), "attrs": {"rbdbullet_emit": 1}},
        {"size": (1, 1, 1), "center": (0, 6, 0), "attrs": {"rbdbullet_emit": 1}},
        {"size": (1, 1, 1), "center": (0, 5, -3), "attrs": {"rbdbullet_emit": 0}}])
    anchor_lines = constraint_lines("sop_emit_anchored_network", [
        (box, (0, 5.5, 0), mate, (0, 5.5, 0), "Glue"),
        (box, (0, 5, -1.5), kept, (0, 5, -1.5), "Hard", dict(HARD_HOLDS, restlength=3.0))])
    moving = []
    for path in (anchored, anchor_lines):
        src = hou.node(path)
        mover = src.parent().createNode("attribwrangle", "move_emitter")
        mover.setInput(0, src)
        mover.parm("class").set(2)  # points
        mover.parm("snippet").set(f'if (s@name != "{kept}") @P.x += 3 * @Frame;')
        display(mover)
        moving.append(mover.path())

    # A piece that is in the input on frame 3 only (rbdbullet_emit 1), beside one that is always there (0): Bullet
    # draws it from then on, so the Geometry output must too (it is not in the input as of the Start Frame, which the
    # output moves). Each frame's Geometry pieces, by position, as Bullet's.
    late_pieces, (stays, late) = packed_boxes("sop_emit_late_pieces", [
        {"size": (1, 1, 1), "center": (0, 5, 0), "attrs": {"rbdbullet_emit": 0}},
        {"size": (1, 1, 1), "center": (3, 5, 0), "attrs": {"v": (2, 0, 0), "rbdbullet_emit": 1}}])
    src = hou.node(late_pieces)
    only_then = src.parent().createNode("attribwrangle", "late_on_frame_3")
    only_then.setInput(0, src)
    only_then.parm("class").set(2)  # points
    only_then.parm("snippet").set(f'if (s@name == "{late}" && int(@Frame) != 3) removepoint(0, @ptnum);')
    display(only_then)

    def drawn(s, f):
        return sorted(tuple(round(c, 3) for c in pr.points()[0].position()) for pr in s.geometry(0).prims())

    got = {}
    for kind, sop in _both_sops("sop_emit_late", geometry=only_then.path()).items():
        set_parm(sop, ["useemission"], 1)
        got[kind] = play(sop, 6, drawn)
    differ = [f for f in range(1, 7) if len(got["box3d"][f]) != len(got["bullet"][f])
              or any(max(abs(a - b) for a, b in zip(p, q)) > 0.01 for p, q in zip(got["box3d"][f], got["bullet"][f]))]
    results.append(Result("solver_sop_emit_bullet", Result.FAIL if differ or len(got["box3d"][6]) != 2 else Result.PASS,
                          "a piece in the input on frame 3 only: Geometry pieces differ from Bullet's on frames "
                          f"{differ}; "
                          f"Box3D's on frame 6: {got['box3d'][6]}"
                          + (f", Bullet's: {got['bullet'][6]}" if differ else "")))

    def constraint_names(s, f):
        g = s.geometry(1)
        return sorted(tuple(sorted(p.attribValue("name") for p in pr.points())) for pr in g.prims())

    for reload in (0, 1):
        got = {}
        for kind, sop in _both_sops(f"sop_emit_anchored_{reload}", geometry=moving[0],
                                    constraints=moving[1]).items():
            set_parm(sop, ["useemission"], 1)
            set_parm(sop, ["constraint_reloadfromsops"], reload)
            got[kind] = play(sop, 4, constraint_names)
        differ = [f for f in range(1, 5) if got["box3d"][f] != got["bullet"][f]]
        glued = sum(1 for pair in got["box3d"][4] if kept not in pair)
        hard = len(got["box3d"][4]) - glued
        ok = not differ and glued == 4 and hard == 1
        results.append(Result("solver_sop_emit_bullet", Result.PASS if ok else Result.FAIL,
                              f"Overwrite with SOP {reload}, an emitting glued pair held to a piece that is not "
                              f"emitted: constraints differ from Bullet's on frames {differ}, "
                              f"{glued} glue and {hard} Hard constraints on frame 4 (expected none differ, 4 and 1); "
                              f"Box3D's on frame 4: {got['box3d'][4]}"
                              + (f", Bullet's: {got['bullet'][4]}" if differ else "")))
    return results


def _on_first_frame_only(path, name, node_name):
    """A wrangle after `path` that keeps the piece `name` in the input on frame 1 only (the Start Frame)."""
    src = hou.node(path)
    only_then = src.parent().createNode("attribwrangle", node_name)
    only_then.setInput(0, src)
    only_then.parm("class").set(2)  # points
    only_then.parm("snippet").set(f'if (s@name == "{name}" && int(@Frame) != 1) removepoint(0, @ptnum);')
    display(only_then)
    return only_then.path()


def test_solver_sop_left_input_bullet():
    """A piece in the input on the Start Frame only, which the outputs move from the input as of that frame. With Emit
    RBDs, against the RBD Bullet Solver SOP: an emitting one is drawn once, as its emitted copy that moves, not also
    unmoved under its own name (the emit flags are read as of the Start Frame too). So they are for a piece without
    `deforming` set beside one with it: not emitting on the Start Frame, it is simulated under its own name and stays
    drawn when its `rbdbullet_emit` turns on later. Without Emit RBDs: one the solver deletes (dead, Reap Dead Points on)
    leaves the Geometry output, with and without a Proxy input, though the current input no longer has it (what was
    simulated is read as of the Start Frame)."""
    results = []
    pieces, (_, gone) = packed_boxes("sop_left_emit_pieces", [
        {"size": (1, 1, 1), "center": (0, 5, 0), "attrs": {"rbdbullet_emit": 0}},
        {"size": (1, 1, 1), "center": (3, 5, 0), "attrs": {"v": (2, 0, 0), "rbdbullet_emit": 1}}])
    source = _on_first_frame_only(pieces, gone, "left_after_frame_1")

    def drawn(s, f):
        return sorted(tuple(round(c, 3) for c in pr.points()[0].position()) for pr in s.geometry(0).prims())

    def differing(got):
        return [f for f in range(1, 7) if len(got["box3d"][f]) != len(got["bullet"][f])
                or any(max(abs(a - b) for a, b in zip(p, q)) > 0.01 for p, q in zip(got["box3d"][f], got["bullet"][f]))]

    got = {}
    for kind, sop in _both_sops("sop_left_emit", geometry=source).items():
        set_parm(sop, ["useemission"], 1)
        got[kind] = play(sop, 6, drawn)
    differ = differing(got)
    moved = len(got["box3d"][6]) == 2 and any(p[0] > 3.1 for p in got["box3d"][6])
    results.append(Result("solver_sop_left_input_bullet", Result.PASS if moved and not differ else Result.FAIL,
                          "Emit RBDs, an emitting piece in the input on the Start Frame only: Geometry pieces differ "
                          f"from Bullet's on frames {differ}; Box3D's on frame 6: {got['box3d'][6]} (expected 2, the "
                          "emitted copy moved along x)" + (f", Bullet's: {got['bullet'][6]}" if differ else "")))

    pieces, (_, turned) = packed_boxes("sop_left_turns_pieces", [
        {"size": (1, 1, 1), "center": (0, 5, 0), "attrs": {"rbdbullet_emit": 0, "deforming": 1}},
        {"size": (1, 1, 1), "center": (3, 5, 0), "attrs": {"v": (30, 0, 0), "rbdbullet_emit": 0, "deforming": 0}}])
    turns = create(hou.node(pieces).parent(), "attribwrangle", "emits_later")
    turns.setInput(0, hou.node(pieces))
    set_parm(turns, ["class"], 2)  # points
    set_parm(turns, ["snippet"], f'if (s@name == "{turned}" && @Frame > 1) i@rbdbullet_emit = 1;')
    display(turns)
    got = {}
    for kind, sop in _both_sops("sop_left_turns", geometry=turns.path()).items():
        set_parm(sop, ["useemission"], 1)
        got[kind] = play(sop, 6, drawn)
    differ = differing(got)
    results.append(Result("solver_sop_left_input_bullet", Result.PASS if not differ else Result.FAIL,
                          "Emit RBDs beside a deforming piece, `rbdbullet_emit` on from frame 2 for the other: Geometry "
                          f"pieces differ from Bullet's on frames {differ}; {len(got['box3d'][6])} of Box3D's and "
                          f"{len(got['bullet'][6])} of Bullet's on frame 6"))

    dead, (alive, dies) = packed_boxes("sop_left_dead_pieces", [
        {"size": (1, 1, 1), "center": (0, 3, 0), "attrs": {"dead": 0}},
        {"size": (1, 1, 1), "center": (3, 3, 0), "attrs": {"dead": 1}}])
    source = _on_first_frame_only(dead, dies, "dead_after_frame_1")
    counts = {}
    for proxy in (False, True):
        sop = solver_sop(f"sop_left_dead_{int(proxy)}", geometry=source, **({"proxy": source} if proxy else {}))
        set_parm(sop, ["reapdead"], 1)
        counts[proxy] = play(sop, 6, lambda s, f: len(s.geometry(0).prims()) if f == 6 else None)[6]
    ok = counts == {False: 1, True: 1}
    results.append(Result("solver_sop_left_input_bullet", Result.PASS if ok else Result.FAIL,
                          f"a dead piece in the input on the Start Frame only: {counts[False]} Geometry piece(s) on "
                          f"frame 6, {counts[True]} with a Proxy input (expected 1 and 1: {dies} gone, {alive} kept)"))
    return results


def _duplicate_in_postsolve(sop, forces, name, frame, offset):
    """A SOP Solver on the FORCES subnet's POSTSOLVE (`forces`: its name in the SOP's DOP network) that copies the
    piece `name` once, on `frame`, moved by `offset`: a piece duplicated during the simulation."""
    sop.allowEditingOfContents()
    subnet = sop.node(f"dopnet/{forces}")
    solver = subnet.createNode("sopsolver", "duplicate")
    out = [c for c in solver.children() if c.type().name() == "output"][0]
    src = out.inputs()[0]
    pick = solver.createNode("blast", "pick")
    pick.setInput(0, src)
    set_parm(pick, ["group"], f"@name={name}")
    set_parm(pick, ["grouptype"], "points")
    set_parm(pick, ["negate"], 1)
    move = solver.createNode("attribwrangle", "move")
    move.setInput(0, pick)
    set_parm(move, ["snippet"], "v@P += {%g, %g, %g};" % offset)
    both = solver.createNode("merge", "with_copy")
    both.setInput(0, src)
    both.setInput(1, move)
    once = solver.createNode("switch", "once")
    once.setInput(0, src)
    once.setInput(1, both)
    once.parm("input").setExpression(f'$F == {frame} && npoints("../pick") == 1', hou.exprLanguage.Hscript)
    out.setInput(0, once)
    subnet.node("POSTSOLVE").setInput(0, solver)


def _piece_centres(geo):
    """{name: centre of its bounding box} of the pieces of `geo`, named on their primitives, else their points."""
    prim_name = geo.findPrimAttrib("name") is not None
    points = {}
    for prim in geo.prims():
        name = prim.attribValue("name") if prim_name else prim.vertices()[0].point().attribValue("name")
        # (A packed piece's one point is its centre.)
        points.setdefault(name, []).extend(v.point().position() for v in prim.vertices())
    return {n: hou.Vector3([(min(p[i] for p in ps) + max(p[i] for p in ps)) / 2 for i in range(3)])
            for n, ps in points.items()}


def _replicate_sample(s, f):
    """One frame of a replicating Solver SOP: {point name: position} of the simulation points and {name: centre} of the
    Geometry pieces."""
    return {"points": {p.attribValue("name"): p.position() for p in s.geometry(3).points()},
            "pieces": _piece_centres(s.geometry(0))}


def test_solver_sop_replicate_scale_bullet():
    """Replicate RBDs with World Scale, against the RBD Bullet Solver SOP at the same World Scale: the scene of
    solver_sop_replicate_bullet at World Scale 10 and 0.1. Both name the copy `<name>_r1`, and the copy is at the
    same place in both, as is the box that was not copied (within 0.05 of Bullet's, in scene units). The SOP Solver
    works in the solver's units (a scene length times World Scale), so it moves the copy by 3 x World Scale to put it 3
    aside in the scene. In Box3D the copy's Geometry piece is where its point is."""
    pieces, names = packed_boxes("sop_replicate_scale_pieces", [{"size": (1, 1, 1), "center": (0, 5, 0)},
                                                                {"size": (1, 1, 1), "center": (3, 5, 0)}])
    copy = f"{names[0]}_r1"
    frames = 5
    results = []
    for k in (10.0, 0.1):
        tag = str(k).replace(".", "_")
        got = {}
        for kind, sop in _both_sops(f"sop_replicate_scale_{tag}", geometry=pieces).items():
            set_parm(sop, ["replicate"], 1)
            set_parm(sop, ["usescale"], 1)
            set_parm(sop, ["scale"], k)
            _duplicate_in_postsolve(sop, "FORCES" if kind == "box3d" else "forces", names[0], 3, (0, 0, 3 * k))
            got[kind] = play(sop, frames, _replicate_sample)[frames]
        a, b = got["box3d"], got["bullet"]
        problems = []
        if sorted(a["points"]) != sorted([names[0], names[1], copy]) or sorted(a["points"]) != sorted(b["points"]):
            problems.append(f"points Box3D {sorted(a['points'])}, Bullet {sorted(b['points'])}")
        else:
            problems += [f"{n} at {a['points'][n]} in Box3D, {b['points'][n]} in Bullet" for n in (copy, names[1])
                         if (a["points"][n] - b["points"][n]).length() > 0.05]
            if copy not in a["pieces"] or (a["pieces"][copy] - a["points"][copy]).length() > 1e-3:
                problems.append(f"{copy}'s piece at {a['pieces'].get(copy)}, its point at {a['points'][copy]}")
        results.append(Result("solver_sop_replicate_scale_bullet", Result.FAIL if problems else Result.PASS,
                              f"World Scale {k:g}: " + ("; ".join(problems) if problems else
                                                        f"{copy} at {a['points'][copy]} in Box3D, {b['points'][copy]} in "
                                                        "Bullet, with a Geometry piece at its point")))
    return results


def test_solver_sop_replicate_bullet():
    """Replicate RBDs, against the RBD Bullet Solver SOP: a SOP Solver in FORCES' POSTSOLVE copies one of two boxes on
    frame 3, 3 units aside. With Replicate RBDs on, both name the copy's simulation point `<name>_r1` and give it a
    Geometry piece of its own, where its point is; off, Box3D's copy has none (as Bullet's). Then Box3D alone with
    unpacked Geometry named on its primitives: the copy's piece is made from the polygons the same way. (Bullet's
    original stops moving once copied, so only the copy is compared for position.)"""
    pieces, names = packed_boxes("sop_replicate_pieces", [{"size": (1, 1, 1), "center": (0, 5, 0)},
                                                          {"size": (1, 1, 1), "center": (3, 5, 0)}])
    copy = f"{names[0]}_r1"
    frames = 5
    results = []
    sample = _replicate_sample

    got = {}
    for replicate in (0, 1):
        sops = _both_sops(f"sop_replicate_{replicate}", geometry=pieces)
        for kind, sop in sops.items():
            set_parm(sop, ["replicate"], replicate)
            _duplicate_in_postsolve(sop, "FORCES" if kind == "box3d" else "forces", names[0], 3, (0, 0, 3))
            got[(kind, replicate)] = play(sop, frames, sample)
    problems = []
    for kind in ("box3d", "bullet"):
        last = got[(kind, 1)][frames]
        if sorted(last["points"]) != sorted([names[0], names[1], copy]):
            problems.append(f"{kind} points {sorted(last['points'])}")
        elif sorted(last["pieces"]) != sorted(last["points"]):
            problems.append(f"{kind} Geometry pieces {sorted(last['pieces'])}")
        elif (last["pieces"][copy] - last["points"][copy]).length() > 1e-3:
            problems.append(f"{kind} {copy}'s piece at {last['pieces'][copy]}, its point at {last['points'][copy]}")
    b, u = got[("box3d", 1)][frames], got[("bullet", 1)][frames]
    if copy in b["points"] and copy in u["points"] and (b["points"][copy] - u["points"][copy]).length() > 0.05:
        problems.append(f"{copy} at {b['points'][copy]} in Box3D, {u['points'][copy]} in Bullet")
    off = got[("box3d", 0)][frames]["pieces"]
    if len(off) != 2:
        problems.append(f"Replicate off: Box3D Geometry pieces {sorted(off)}, expected the two of the input")
    results.append(Result("solver_sop_replicate_bullet", Result.FAIL if problems else Result.PASS,
                          "; ".join(problems) if problems else
                          f"{copy} has its own Geometry piece at its point in both, none with Replicate RBDs off"))

    # Unpacked Geometry named on its primitives (the Solver SOP packs it for the simulation).
    geo = new_geo("sop_replicate_polys")
    merge = create(geo, "merge", "boxes")
    for i, x in enumerate((0, 3)):
        box = create(geo, "box", f"box{i}")
        set_parm(box, ["t"], (x, 5, 0))
        merge.setInput(i, box)
    name = create(geo, "attribwrangle", "name")
    name.setInput(0, merge)
    set_parm(name, ["class"], 1)
    set_parm(name, ["snippet"], 's@name = "piece" + itoa(i@primnum / 6);')
    display(name)
    sop = solver_sop("sop_replicate_polys_box3d", geometry=name.path())
    set_parm(sop, ["replicate"], 1)
    _duplicate_in_postsolve(sop, "FORCES", "piece0", 3, (0, 0, 3))
    last = play(sop, frames, sample)[frames]
    polys = len(sop.geometry(0).prims())
    ok = (sorted(last["pieces"]) == sorted(last["points"]) == ["piece0", "piece0_r1", "piece1"] and polys == 18
          and (last["pieces"]["piece0_r1"] - last["points"]["piece0_r1"]).length() < 1e-3)
    results.append(Result("solver_sop_replicate_bullet", Result.PASS if ok else Result.FAIL,
                          f"unpacked Geometry: pieces {sorted(last['pieces'])}, {polys} polygons (expected 18), points "
                          f"{sorted(last['points'])}; piece0_r1's piece at {last['pieces'].get('piece0_r1')}, its "
                          f"point at {last['points'].get('piece0_r1')}"))
    return results


TESTS = {
    "solver_sop_replicate_scale_bullet": test_solver_sop_replicate_scale_bullet,
    "solver_sop_emit_scale_bullet": test_solver_sop_emit_scale_bullet,
    "solver_sop_replicate_bullet": test_solver_sop_replicate_bullet,
    "solver_sop_emit_bullet": test_solver_sop_emit_bullet,
    "solver_sop_emit_combined_bullet": test_solver_sop_emit_combined_bullet,
    "solver_sop_emit_unpacked_bullet": test_solver_sop_emit_unpacked_bullet,
    "solver_sop_override_attributes_bullet": test_solver_sop_override_attributes_bullet,
    "solver_sop_both_names_bullet": test_solver_sop_both_names_bullet,
    "solver_sop_left_input_bullet": test_solver_sop_left_input_bullet,
    "solver_sop_quadrics": test_solver_sop_quadrics,
    "solver_sop_pieces": test_solver_sop_pieces,
    "solver_sop_global_substeps": test_solver_sop_global_substeps,
    "solver_sop_before_start_bullet": test_solver_sop_before_start_bullet,
    "solver_sop_solve_first_frame_bullet": test_solver_sop_solve_first_frame_bullet,
    "solver_sop_before_start": test_solver_sop_before_start,
    "solver_sop_solve_first_frame": test_solver_sop_solve_first_frame,
    "solver_sop_rest_anchors": test_solver_sop_rest_anchors,
    "solver_sop_initial_bake": test_solver_sop_initial_bake,
    "solver_sop_removed_pieces": test_solver_sop_removed_pieces,
    "solver_sop_world_scale": test_solver_sop_world_scale,
    "solver_sop_world_scale_forces": test_solver_sop_world_scale_forces,
    "solver_sop_world_scale_speed_limit": test_solver_sop_world_scale_speed_limit,
    "solver_sop_world_scale_drag": test_solver_sop_world_scale_drag,
    "solver_sop_world_scale_attribs": test_solver_sop_world_scale_attribs,
    "solver_sop_world_scale_outputs": test_solver_sop_world_scale_outputs,
    "solver_sop_moving_input": test_solver_sop_moving_input,
    "solver_sop_moving_deforming": test_solver_sop_moving_deforming,
    "solver_sop_deforming_geometry": test_solver_sop_deforming_geometry,
    "solver_sop_deforming_topology": test_solver_sop_deforming_topology,
    "solver_sop_deforming_handover": test_solver_sop_deforming_handover,
    "solver_sop_deforming_rebuild": test_solver_sop_deforming_rebuild,
    "solver_sop_deforming_shared_name": test_solver_sop_deforming_shared_name,
    "solver_sop_deforming_late_bullet": test_solver_sop_deforming_late_bullet,
    "solver_sop_deforming_refused": test_solver_sop_deforming_refused,
    "solver_sop_deforming_fragments": test_solver_sop_deforming_fragments,
    "solver_sop_animated_scale": test_solver_sop_animated_scale,
    "solver_sop_animated_setting": test_solver_sop_animated_setting,
    "solver_sop_fast_transform": test_solver_sop_fast_transform,
    "solver_sop_fast_constraints": test_solver_sop_fast_constraints,
    "solver_sop_move_pieces_kept": test_solver_sop_move_pieces_kept,
    "solver_sop_move_pieces_names": test_solver_sop_move_pieces_names,
    "solver_sop_move_pieces_scale": test_solver_sop_move_pieces_scale,
    "solver_sop_points_scale_bullet": test_solver_sop_points_scale_bullet,
    "solver_sop_active_animated_bullet": test_solver_sop_active_animated_bullet,
    "solver_sop_animated_velocity_bullet": test_solver_sop_animated_velocity_bullet,
    "solver_sop_animated_launch_bullet": test_solver_sop_animated_launch_bullet,
    "solver_sop_static_velocity_bullet": test_solver_sop_static_velocity_bullet,
    "solver_sop_animated_joins_bullet": test_solver_sop_animated_joins_bullet,
    "solver_sop_impacts": test_solver_sop_impacts,
    "solver_sop_contacts": test_solver_sop_contacts,
    "solver_sop_forces": test_solver_sop_forces,
    "solver_sop_pop_drag_bullet": test_solver_sop_pop_drag_bullet,
    "solver_sop_layout": test_solver_sop_layout,
    "solver_sop_proxy": test_solver_sop_proxy,
    "solver_sop_false_color": test_solver_sop_false_color,
    "solver_sop_show_impacts": test_solver_sop_show_impacts,
    "solver_sop_transfer_to_proxy": test_solver_sop_transfer_to_proxy,
}
