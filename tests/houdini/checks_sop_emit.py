"""Pieces added to the Box3D Solver SOP mid-simulation (emitting, replicating, its left input), against the RBD
Bullet Solver."""

import hou
from b3dtest import append_sop, constraint_lines, create, display, new_geo, packed_boxes, Result, set_parm
from checks_sop_common import _both_sops, HARD_HOLDS, named_positions, play, solver_sop, unpacked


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
}
