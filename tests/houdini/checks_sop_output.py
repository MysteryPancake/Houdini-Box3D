"""What the Box3D Solver SOP outputs and draws: Impacts, contacts, False Color, and POP forces in FORCES."""

import hou
from b3dtest import close, constraint_lines, create, GROUND, packed_boxes, Result, set_parm
from checks_sop_common import bullet_sop, named_positions, play, solver_sop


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


TESTS = {
    "solver_sop_impacts": test_solver_sop_impacts,
    "solver_sop_contacts": test_solver_sop_contacts,
    "solver_sop_forces": test_solver_sop_forces,
    "solver_sop_pop_drag_bullet": test_solver_sop_pop_drag_bullet,
    "solver_sop_false_color": test_solver_sop_false_color,
    "solver_sop_show_impacts": test_solver_sop_show_impacts,
}
