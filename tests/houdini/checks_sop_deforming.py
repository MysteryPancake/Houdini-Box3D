"""Input that changes while the Box3D Solver SOP plays: moving, deforming and rescaled pieces, and animated
settings."""

import math
import tempfile

import hou
from b3dtest import close, constraint_lines, create, display, new_geo, node_messages, packed_boxes, Result, set_parm
from checks_sop_common import (bullet_sop, configure_node, configure_settings, configured_boxes, edit_each_step,
                               HARD_HOLDS, named_positions, play, reopen, solver_sop, SopNet, unpacked,
                               write_checkpoints)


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
        set_parm(flags, ["snippet"], f"i@active = 0;\ni@deforming = {i};")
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


TESTS = {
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
}
