"""How points are matched to bodies and re-read from their sources: point order, ids, duplicate names and ids, deleted
points, an edited packed source, SOP Solver edits and attributes toggled mid-simulation."""

import tempfile

import hou
from b3dtest import (append_sop, box3d_packed_object, box3d_solver, close, constraint_lines, create, display, finish,
                     GROUND, multisolver, new_dopnet, new_geo, node_messages, object_bbox, packed_boxes, packed_object,
                     packed_positions, Result, set_menu_token, set_parm, solver_for, sop_solver, sop_solver_contents,
                     step)
from checks_common import first_frame
from checks_solver import max_difference
from checks_sop_common import (configured_boxes, edit_each_step, plain_scene, PORTED, reopen, solver_net, sop_joints,
                               write_checkpoints)


def test_point_order():
    """Reversing the point order upstream (Sort SOP), with and without `id`, gives every named
    piece the same result: bodies keep their identity. With `id` the result is exactly the same."""
    def pieces(with_id):
        # Resting pieces sliding apart at different speeds (no drop: tumbling turns tiny order
        # differences into visible ones).
        out = []
        for i in range(3):
            attrs = {"active": 1, "v": (1.0 + i, 0.0, 0.0)}
            if with_id:
                attrs["id"] = 10 + i
            out.append({"size": (0.5, 0.5, 0.5), "center": (3.0 * i, 0.25, 0), "attrs": attrs})
        return [dict(GROUND, attrs={"active": 0, "v": (0.0, 0.0, 0.0), **({"id": 99} if with_id else {})})] + out

    runs = {}
    for label, with_id, reverse in (("plain", False, False), ("reversed", False, True), ("plain+id", True, False),
                                    ("reversed+id", True, True)):
        tag = label.replace("+", "_")
        def sort(path):
            return append_sop(path, "sort", lambda n: set_menu_token(n, ["ptsort"], "rev"))

        specs = [dict(p, attrs=dict(p["attrs"], bounce=0.0)) for p in pieces(with_id)]
        dop, _ = plain_scene("order_" + tag, specs, edit=sort if reverse else None)
        runs[label] = step(dop, 48, lambda sim, f: packed_positions(sim, "pieces"))[48]
    diffs = {k: max_difference(runs[k], runs["plain"]) for k in ("reversed", "reversed+id")}
    with_id_diff = max_difference(runs["reversed+id"], runs["plain+id"])
    # Identity: every piece ends nearest its own unsorted result (the pieces end about 3 apart). Exact
    # equality is not expected without `id`: bodies are created in id order (the point number when there
    # is no `id`) and Box3D's results depend slightly on body order.
    def keeps_identity(run):
        for n, p in run.items():
            nearest = min(runs["plain"], key=lambda k: (runs["plain"][k] - p).length())
            if nearest != n:
                return False
        return True

    ok = all(keeps_identity(runs[k]) for k in ("reversed", "reversed+id"))
    # With `id` the bodies are created in id order, so the order of the points makes no difference at all.
    exact = with_id_diff < 1e-6

    def detail(run):
        return ", ".join(f"{n}: {tuple(round(c, 2) for c in runs['plain'][n])} -> {tuple(round(c, 2) for c in run[n])}"
                         for n in sorted(run) if (run[n] - runs["plain"][n]).length() >= 1e-3)

    results = [Result("point_order", Result.PASS if ok else Result.FAIL,
                      "every piece keeps its identity when the points are reversed, with and without id"
                      if ok else f"a piece swapped identity: {detail(runs['reversed'])}"),
               Result("point_order", Result.PASS if exact else Result.FAIL,
                      f"with id, reversing the points changes a piece by {with_id_diff:.2e} (expected none)")]
    results.append(Result("point_order", Result.INFO,
                          f"order sensitivity: largest per-piece difference from the unsorted run, reversed "
                          f"{diffs['reversed']:.2e}, reversed with id {diffs['reversed+id']:.2e} (against the same "
                          f"points with id unreversed: {with_id_diff:.2e})"
                          + (f" ({detail(runs['reversed'])})" if diffs["reversed"] >= 1e-3 else "")))
    return results


def test_edited_source():
    """A convex-hull piece whose source box is resized from 1 to 2 between two runs in one session
    rests 2 tall on the second run (no stale hull from the cache)."""
    geo = new_geo("edited_piece")
    box = create(geo, "box")
    asm = create(geo, "assemble")
    asm.setInput(0, box)
    set_parm(asm, ["pack_geo"], 1)
    xf = create(geo, "xform")
    xf.setInput(0, asm)
    set_parm(xf, ["t"], (0, 3, 0))
    display(xf)
    dop = solver_net("edited", xf.path(), ground={}, data={"defaultshape": 2})  # Convex Hull
    first = step(dop, 72, lambda sim, f: object_bbox(sim, "pieces"))[72]
    set_parm(box, ["size"], (2, 2, 2))
    second = step(dop, 72, lambda sim, f: object_bbox(sim, "pieces"))[72]
    h1, h2 = first[1][1] - first[0][1], second[1][1] - second[0][1]
    top2 = second[1][1]
    ok = close(h1, 1.0, 0.03) and close(h2, 2.0, 0.05) and close(top2, 2.0, 0.05)
    return [Result("edited_source", Result.PASS if ok else Result.FAIL,
                   f"first run rests {h1:.3f} tall; after resizing the source to 2, {h2:.3f} tall with its top at "
                   f"{top2:.3f} (expected 1, then 2 and 2)")]


def test_sop_solver_edit():
    """A SOP Solver (after the Box3D Solver in a Multiple Solver) moves a resting piece 5 along x at
    frame 12: the body teleports there and stays (the solver picked the edit up instead of writing
    its old pose back)."""
    dop, names = plain_scene("sopedit", [GROUND, {"size": (1, 1, 1), "center": (0, 0.5, 0)}])
    edit = edit_each_step(dop, f'if (s@name == "{names[1]}" && abs(@Frame - 12) < 0.5) @P.x += 5;', after=True)
    contents = sop_solver_contents(edit)
    track = step(dop, 24, lambda sim, f: packed_positions(sim, "pieces")[names[1]])
    x11, x13, x24, y24 = track[11][0], track[13][0], track[24][0], track[24][1]
    ok = close(x11, 0.0, 0.05) and close(x13, 5.0, 0.05) and close(x24, 5.0, 0.05) and close(y24, 0.5, 0.05)
    return [Result("sop_solver_edit", Result.PASS if ok else Result.FAIL,
                   f"x: {x11:.2f} on frame 11, {x13:.2f} on frame 13, {x24:.2f} on frame 24 (expected 0, 5, 5); "
                   f"resting at y={y24:.2f}" + ("" if ok else f". SOP Solver contents: {contents}"))]


def test_sop_solver_edit_reload():
    """An animated piece (`animated` 1) whose source SOP never moves, in a Box3D Packed Object, moved 5 along x by a
    SOP Solver (after the Box3D Solver) on frame 8; a checkpoint written each frame to 12, the scene saved and
    reopened (the solver rebuilds its world from the checkpoint) and played on to 16. The edit stands: x 5 on frames
    8 to 16. The solver writes a piece from its source on the object's first step even when the source is still;
    a world rebuilt later reads every piece for the first time too, and must not write it back (it did: x 0 from
    frame 13)."""
    path, names = (configured_boxes if PORTED == "sop" else packed_boxes)(
        "reload_edit_pieces", [{"size": (1, 1, 1), "center": (0, 0, 0), "attrs": {"active": 0, "animated": 1}}])
    dop = solver_net("reload_edit", path, gravity=(0, 0, 0), box3d_object=True)
    edit = edit_each_step(dop, f'if (s@name == "{names[0]}" && abs(@Frame - 8) < 0.5) @P.x += 5;', after=True)
    contents = sop_solver_contents(edit)
    folder = tempfile.mkdtemp(prefix="box3d_reload_edit_")
    write_checkpoints(dop, folder)
    first = step(dop, 12, lambda sim, f: packed_positions(sim, "pieces")[names[0]][0])
    dop = reopen(dop, folder)
    resumed = {}
    for f in range(12, 17):
        hou.setFrame(f)
        resumed[f] = packed_positions(dop.simulation(), "pieces")[names[0]][0]
    ok = (close(first[7], 0.0, 1e-3) and all(close(first[f], 5.0, 1e-3) for f in range(8, 13))
          and all(close(x, 5.0, 1e-3) for x in resumed.values()))
    return [Result("sop_solver_edit_reload", Result.PASS if ok else Result.FAIL,
                   f"x: {first[7]:.2f} on frame 7, {first[8]:.2f} on frame 8, {first[12]:.2f} on frame 12; reopened "
                   f"from the checkpoint: " + ", ".join(f"{x:.2f}" for x in resumed.values()) + " on frames 12 to 16 "
                   "(expected 0, then 5 from frame 8 on)" + ("" if ok else f". SOP Solver contents: {contents}"))]


def test_attribute_toggles():
    """A piece held in the air with active = 0 is switched to active = 1 at frame 12 by a SOP
    Solver: it starts falling then, in Box3D and in Bullet. Also (Box3D only) awake 0 -> 1."""
    results, falls = [], {}
    held = {"size": (1, 1, 1), "center": (0, 3, 0), "attrs": {"active": 0}}
    for kind in ("box3d", "bullet"):
        if kind == "box3d":
            dop, names = plain_scene("toggle_box3d", [held])
            edit_each_step(dop, "if (@Frame >= 12) i@active = 1;", after=True)
        else:
            path, names = packed_boxes("toggle_bullet", [held])
            dop = new_dopnet("toggle_bullet")
            obj = packed_object(dop, "pieces", path)
            flip = sop_solver(dop, "if (@Frame >= 12) i@active = 1;")
            last = create(dop, "gravity", "gravity")
            last.setInput(0, multisolver(dop, obj, [create(dop, "bulletrbdsolver", "bullet_solver"), flip]))
            finish(dop, last)
        track = step(dop, 24, lambda sim, f: packed_positions(sim, "pieces")[names[0]][1])
        falls[kind] = first_frame(track, lambda y: y < 2.99)
    ok = falls["box3d"] is not None and 12 <= falls["box3d"] <= 14 and falls["bullet"] is not None \
        and abs(falls["box3d"] - falls["bullet"]) <= 1
    results.append(Result("attribute_toggles", Result.PASS if ok else Result.FAIL,
                          f"active 0 -> 1 at frame 12: first frame lower in Box3D {falls['box3d']}, in Bullet "
                          f"{falls['bullet']}"))

    dop, names = plain_scene("toggle_awake", [{"size": (1, 1, 1), "center": (0, 3, 0), "attrs": {"awake": 0}}])
    edit_each_step(dop, "if (@Frame >= 12) i@awake = 1;", after=True)
    track = step(dop, 24, lambda sim, f: packed_positions(sim, "pieces")[names[0]][1])
    fell = first_frame(track, lambda y: y < 2.99)
    results.append(Result("attribute_toggles", Result.PASS if fell is not None and 12 <= fell <= 14 else Result.FAIL,
                          f"awake 0 -> 1 at frame 12 (Box3D): first frame lower {fell} (expected 12-14)"))
    return results


def _pair_scene(tag, kind, pieces, rename, frames, keep_velocity=False):
    """Simulates `pieces` (packed_boxes specs) with Box3D or Bullet after renaming the pieces whose
    index is in `rename` to "pair". Returns {frame: [(name, P, v, w, mass) per point, in point
    order]} and the solver's messages."""
    ported = kind == "box3d" and PORTED == "sop"
    path, names = (configured_boxes if ported else packed_boxes)(f"pair_{tag}_{kind}", pieces)
    targets = " || ".join(f's@name == "{names[i]}"' for i in rename)
    prev = hou.node(path)
    wr = create(prev.parent(), "attribwrangle", "rename")
    wr.setInput(0, prev)
    set_parm(wr, ["snippet"], f'if ({targets}) s@name = "pair";')
    display(wr)
    if kind == "box3d":
        dop = solver_net(f"pair_{tag}_{kind}", wr.path())
        solver = dop.node("box3d_solver")
    else:
        dop = new_dopnet(f"pair_{tag}_{kind}")
        obj = packed_object(dop, "pieces", wr.path(), keep_velocity=keep_velocity)
        solver = solver_for(kind, dop, obj)
        finish(dop, solver)
    msgs = []

    def attr(pt, geo, name, default):
        return pt.attribValue(name) if geo.findPointAttrib(name) is not None else default

    def sample(sim, f):
        if f == frames:
            msgs.extend(node_messages(solver))
        o = sim.findObject("pieces")
        geo = o.geometry() if o is not None else None
        if geo is None:
            return []
        return [(attr(pt, geo, "name", ""), pt.position(), attr(pt, geo, "v", (0, 0, 0)),
                 attr(pt, geo, "w", (0, 0, 0)), attr(pt, geo, "mass", None)) for pt in geo.points()]

    return step(dop, frames, sample), msgs


def _fmt(v):
    return "(" + ", ".join(f"{x:.2f}" for x in v) + ")"


def _pair_points(sample):
    return [p for p in sample if p[0] == "pair"]


def test_name_fusion_probe():
    """Two packed points renamed to the same `name`. Bullet is said
    to solve same-named packed primitives as one object; measured on 22.0.502 it does not (they land
    separately and keep their own mass and active), but both start with the first point's velocity.
    For Bullet and Box3D, reports: (1) a pair dropped one end first: whether the two points keep
    their 3.2 spacing (one rigid object) or
    land separately (2.0 apart); (2) different v on the two points (up 2 on the left one only):
    which velocity the pair ends up with, and whether it spins (both moving at the average with
    a spin = momentum combined); (3) different density: the mass written on each point; (4) one
    point active 0, the other 1: whether the pair stays put, falls or splits.

    PASS for Box3D, whose points are separate bodies: (1) both lie on the ground at the end (y 0.5 within 0.02); (2) free
    fall from each one's own v, so the left is 2 faster up on frame 12 as on frame 1 (within 0.01) and neither turns; (3)
    each its own mass (within 0.1%); (4) the static one stays at 3 (within 0.001) and the other falls below 0 in the
    second (free fall is 4.9). Bullet's line is a report (INFO)."""
    results = []
    box = {"size": (1, 1, 1)}
    for kind in ("bullet", "box3d"):
        label = "Bullet" if kind == "bullet" else "Box3D"
        notes, checks = [], []

        # (1) one end first
        pieces = [GROUND, dict(box, center=(-1, 3, 0)), dict(box, center=(1, 5.5, 0))]
        track, msgs = _pair_scene("tilt", kind, pieces, [1, 2], 72)
        spans = []
        for f in (1, 24, 48, 72):
            pts = _pair_points(track[f])
            spans.append(f"{(pts[0][1] - pts[1][1]).length():.2f}" if len(pts) == 2 else f"{len(pts)} pt(s)")
        pts = _pair_points(track[72])
        notes.append(f"dropped one end first: spacing on frames 1, 24, 48, 72 = {spans} (3.2 kept = one "
                     f"object; 2.0 = landed separately); at rest {[_fmt(p[1]) for p in pts]}")
        checks.append(len(pts) == 2 and all(close(p[1][1], 0.5, 0.02) for p in pts))

        # (2) different velocities, high in the air (no contact in 12 frames)
        pieces = [dict(box, center=(-1, 20, 0), attrs={"v": (0.0, 2.0, 0.0)}),
                  dict(box, center=(1, 20, 0), attrs={"v": (0.0, 0.0, 0.0)})]
        track, _ = _pair_scene("vel", kind, pieces, [0, 1], 12, keep_velocity=True)
        pts = _pair_points(track[12])
        f1 = _pair_points(track[1])
        notes.append("left point v (0, 2, 0), right (0, 0, 0): on frame 1 v "
                     f"{[_fmt(p[2]) for p in f1]}; on frame 12 v {[_fmt(p[2]) for p in pts]}, "
                     f"w {[_fmt(p[3]) for p in pts]}, spacing "
                     f"{(pts[0][1] - pts[1][1]).length():.2f} (start 2.00)" if len(pts) == 2 else
                     f"velocity case: {len(pts)} pair point(s) on frame 12")

        checks.append(len(pts) == len(f1) == 2 and all(close(a[2][1] - b[2][1], 2.0, 0.01) for a, b in (f1, pts))
                      and all(hou.Vector3(p[3]).length() < 0.001 for p in pts))

        # (3) different density
        pieces = [dict(box, center=(-1, 20, 0), attrs={"density": 1000.0}),
                  dict(box, center=(1, 20, 0), attrs={"density": 4000.0})]
        track, _ = _pair_scene("mass", kind, pieces, [0, 1], 3)
        pts = _pair_points(track[3])
        notes.append(f"density 1000 / 4000: mass on the points {[p[4] for p in pts]} (1000 / 4000 = each "
                     f"its own; 5000 on both = combined)")

        checks.append(len(pts) == 2 and all(p[4] is not None and close(p[4], m, 0.001 * m)
                                            for p, m in zip(pts, (1000.0, 4000.0))))

        # (4) one static, one active
        pieces = [dict(box, center=(-1, 3, 0), attrs={"active": 0}),
                  dict(box, center=(1, 3, 0), attrs={"active": 1})]
        track, _ = _pair_scene("active", kind, pieces, [0, 1], 24)
        pts = _pair_points(track[24])
        notes.append(f"left active 0, right active 1: y after 1 s {[round(p[1][1], 2) for p in pts]} (both 3 = "
                     f"static wins; both lower = active wins; 3 and lower = split)")

        checks.append(len(pts) == 2 and close(pts[0][1][1], 3.0, 0.001) and pts[1][1][1] < 0.0)

        status = Result.INFO if kind == "bullet" else Result.PASS if all(checks) else Result.FAIL
        results.append(Result("name_fusion_probe", status,
                              f"{label}: " + "; ".join(notes) + (f"; messages {sorted(set(msgs))}" if msgs else "")))
    return results


def held_by_duplicate_name(order):
    """Two dynamic pieces named `dup` (ids 20 at x 1 and 10 at x -1, as the points `order` lists them) and a fixed
    piece welded to `dup`: the id of the piece the weld holds (it stays up while the other falls)."""
    box = {"size": (1, 1, 1)}
    spots = {20: dict(box, center=(1, 2, 0), attrs={"id": 20, "active": 1}),
             10: dict(box, center=(-1, 2, 0), attrs={"id": 10, "active": 1})}
    pieces = [dict(box, center=(0, 2, 0), attrs={"id": 30, "active": 0})] + [spots[i] for i in order]
    path, names = packed_boxes("dup_names_" + "_".join(map(str, order)), pieces)
    path = append_sop(path, "attribwrangle", lambda n: (set_parm(n, ["class"], 2),
                                                         set_parm(n, ["snippet"], 'if (@ptnum >= 1) s@name = "dup";')))
    tag = "dup_names_" + "_".join(map(str, order))
    network = constraint_lines(tag + "_network", [(names[0], (0.5, 2, 0), "dup", (0.5, 2, 0), "Weld")])
    if PORTED == "sop":
        dop = sop_joints(tag, path, network, [("box3d_weldconrel", {})])
    else:
        dop = new_dopnet(tag)
        obj = box3d_packed_object(dop, "pieces", path)
        node = create(dop, "box3d_weldconrel", "joint")
        net = create(dop, "constraintnetwork", "constraint_network")
        net.setInput(0, obj)
        set_parm(net, ["soppath"], network)
        net.setInput(1, node)
        finish(dop, box3d_solver(dop, net))

    def heights(sim, f):
        geo = sim.findObject("pieces").geometry()
        return {int(pt.attribValue("id")): pt.position()[1] for pt in geo.points()}

    last = step(dop, 24, heights)[24]
    return max((20, 10), key=lambda i: last[i]), last


def test_duplicate_name_point_order():
    """Joint anchors that name two pieces sharing a `name` take the first one in point order, whatever the ids are (the
    pieces are created in id order, so this must not follow it)."""
    results = []
    for order in ((20, 10), (10, 20)):
        held, heights = held_by_duplicate_name(order)
        results.append(Result("duplicate_name_point_order", Result.PASS if held == order[0] else Result.FAIL,
                              f"points listed as ids {order}: the weld holds id {held} (expected {order[0]}, the "
                              f"first point); heights {{id: y}} {({k: round(v, 2) for k, v in heights.items()})}"))
    return results


def duplicate_id_run(xs):
    """Ground (id 99), two boxes sharing id 7 at the x positions `xs` (in point order), then a box with id 1, so the ids
    are out of order and pass 2 sorts. Returns (x of the box that fell, node messages)."""
    box = {"size": (1, 1, 1)}
    pieces = [dict(GROUND, attrs={"id": 99, "active": 0}),
              dict(box, center=(xs[0], 3, 0), attrs={"id": 7, "active": 1}),
              dict(box, center=(xs[1], 3, 0), attrs={"id": 7, "active": 1}),
              dict(box, center=(10, 3, 0), attrs={"id": 1, "active": 1})]
    tag = "dup_ids_" + "_".join(str(int(x)) for x in xs)
    dop, _ = plain_scene(tag, pieces)
    solver = dop.node("box3d_solver")

    def heights(sim, f):
        geo = sim.findObject("pieces").geometry()
        return {round(pt.position()[0]): pt.position()[1] for pt in geo.points()}

    last = step(dop, 12, heights)[12]
    fell = [x for x in (round(xs[0]), round(xs[1])) if last[x] < 2.5]
    return fell, last, node_messages(solver)


def test_duplicate_id_first_point_wins():
    """Two points with one `id` are one body: the first in point order is simulated (it falls) and the other is left
    where it is, whichever order the ids are in (pass 2 visits them in id order, point order for equal ids). The
    solver warns about the duplicate."""
    results = []
    for xs in ((0.0, 3.0), (3.0, 0.0)):
        fell, last, msgs = duplicate_id_run(xs)
        dup_warned = any("share an `id`" in m for m in msgs)
        ok = fell == [round(xs[0])] and last[10] < 2.5 and dup_warned
        results.append(Result("duplicate_id_first_point_wins", Result.PASS if ok else Result.FAIL,
                              f"duplicates listed at x {xs}: the box that fell {fell} (expected [{round(xs[0])}]); heights "
                              f"{ {k: round(v, 2) for k, v in last.items()} }; duplicate warning "
                              f"{'yes' if dup_warned else 'no'}"))
    return results


def deleted_points_run(births):
    """Four big boxes that die at 0.1 s, four small ones that live, and a static ground, none with an `id`; the
    solver's aging deletes the dead points, which renumbers every point after them. births: a SOP Solver adds two
    small boxes at frames 30 and 31. Returns ({name: (y, id)} at frame 90, the id attribute's presence)."""
    pieces = []
    for i in range(8):
        attrs = {"life": 0.1 if i < 4 else 1.0e6, "age": 0.0}
        size = (0.2, 0.2, 0.2) if i >= 4 else (1, 1, 1)
        pieces.append(dict(size=size, center=(3.0 * i, 3.0, 0.0), attrs=attrs))
    pieces.append(dict(size=(40, 1, 10), center=(10.0, -0.5, 0.0), attrs={"life": 1.0e6, "age": 0.0, "active": 0}))
    tag = f"deleted_no_id_{int(births)}"
    path, _ = packed_boxes(tag + "_pieces", pieces)
    if not births:
        # Births stay on the DOP: the Solver SOP's Geometry output only moves the pieces its input has.
        dop = solver_net(tag, path, parms={"enableaging": 1, "reapdead": 1})
    else:
        dop = new_dopnet(tag)
        pieces_obj = packed_object(dop, "pieces", path, keep_velocity=True)
        solver = box3d_solver(dop, None)
        set_parm(solver, ["enableaging"], 1)
        set_parm(solver, ["reapdead"], 1)
        ss = create(dop, "sopsolver", "emit")
        out = [c for c in ss.children() if c.type().name() == "output"][0]
        src = ss.createNode("attribwrangle", "new_points")
        set_parm(src, ["class"], 0)
        set_parm(src, ["snippet"], (
            'addpointattrib(0, "name", "");\naddpointattrib(0, "life", 1.0e6);\naddpointattrib(0, "age", 0.0);\n'
            'addpointattrib(0, "active", 1);\n'
            'if (int(@Frame) == 30 || int(@Frame) == 31) { int pt = addpoint(0, set(30.0 + @Frame, 3.0, 2.0));\n'
            'setpointattrib(0, "name", pt, sprintf("new%d", int(@Frame))); }'))
        box = ss.createNode("box", "new_box")
        set_parm(box, ["size"], (0.2, 0.2, 0.2))
        copy = ss.createNode("copytopoints", "new_bodies")
        copy.setInput(0, box)
        copy.setInput(1, src)
        set_parm(copy, ["pack"], 1)
        set_parm(copy, ["targetattribs"], 1)
        set_parm(copy, ["applyattribs1"], "name life age active")
        both = ss.createNode("merge", "with_new")
        both.setInput(0, out.input(0))
        both.setInput(1, copy)
        out.setInput(0, both)
        finish(dop, multisolver(dop, pieces_obj, [ss, solver]))
    out = {}

    def read(sim, f):
        geo = sim.findObject("pieces").geometry()
        has = geo.findPointAttrib("id") is not None
        out.clear()
        for pt in geo.points():
            out[pt.attribValue("name")] = (pt.position()[1], int(pt.attribValue("id")) if has else None)
        return has

    return out, step(dop, 90, read)[90]


def test_deleted_points_without_id():
    """Bodies of pieces with no `id` keep their own when the points before them are deleted (the dead big boxes), as
    in RBD Bullet Solver, which makes an `id` of the point numbers: the small boxes come to rest on the ground at
    0.1 (Box3D keyed by point number alone put the ground's shape on a small box and let them fall through). The
    solver makes the `id` too, and a point added later takes a new one."""
    results = []
    for births in (False, True):
        rest, has = deleted_points_run(births)
        small = [rest.get(f"piece{i}", (None, None)) for i in range(4, 8)]
        ground = rest.get("piece8", (None, None))
        ids = [v[1] for v in rest.values()]
        ok = (all(v[0] is not None and abs(v[0] - 0.1) < 0.02 for v in small) and ground[0] is not None
              and abs(ground[0] + 0.5) < 1e-3 and has and len(set(ids)) == len(ids)
              and [v[1] for v in small] == [4, 5, 6, 7] and ground[1] == 8)
        if births:
            new = [rest.get("new30"), rest.get("new31")]
            ok = ok and all(v is not None and v[1] not in range(9) for v in new)
        results.append(Result("deleted_points_without_id", Result.PASS if ok else Result.FAIL,
                              f"births {births}: heights and ids {({k: (round(v[0], 3), v[1]) for k, v in rest.items()})}; "
                              f"id attribute {'made' if has else 'missing'}"))
    return results


TESTS = {
    "name_fusion_probe": test_name_fusion_probe,
    "point_order": test_point_order,
    "duplicate_name_point_order": test_duplicate_name_point_order,
    "duplicate_id_first_point_wins": test_duplicate_id_first_point_wins,
    "deleted_points_without_id": test_deleted_points_without_id,
    "edited_source": test_edited_source,
    "sop_solver_edit": test_sop_solver_edit,
    "sop_solver_edit_reload": test_sop_solver_edit_reload,
    "attribute_toggles": test_attribute_toggles,
}
