"""Box3D against RBD Bullet Solver on joints: anchors on pieces that have already turned, joints made late,
Hard and Soft / Spring behaviour, feedback attributes and Constraint Properties' scaling."""

import math

import hou
from b3dtest import (box3d_solver, close, constraint_lines, create, display, find_network_geometry, finish, new_dopnet,
                     new_geo, node_messages, packed_boxes, packed_object, packed_positions, packed_transform, Result,
                     set_menu_token, set_parm, solver_for, step)
from checks_bullet_common import CENTRES, feedback_run, G, joint_run, KINDS, SHARED
from checks_constraints import hanging_pair
from checks_sop_common import PORTED, sop_joints


def anchor_id_run(kind, k, anchor_type):
    """Two fixed boxes, A at (0, 4, 0) and B at (2, 4, 0), no gravity, joined by a SideFX Hard constraint: A's anchor at
    A's centre, B's anchor at the decoy P (3, 4, 1) with `anchor_id` k (and `anchor_type` when given). Neither can
    move (a heavy B was not enough: a joint's position correction moves a body at the same speed whatever its
    mass), so the solver's `distance` feedback (the gap between the two anchors) on frame 2, if it writes one for
    two fixed bodies, is the anchors' starting gap: |B's anchor - (0, 4, 0)|."""
    def edit(path):
        net = hou.node(path)
        wr = create(net.parent(), "attribwrangle", "anchor_ids")
        wr.setInput(0, net)
        set_parm(wr, ["class"], 0)
        code = f'addpointattrib(0, "anchor_id", -1);\nsetpointattrib(0, "anchor_id", 1, {k});'
        if anchor_type:
            code += f' addpointattrib(0, "anchor_type", "");\n setpointattrib(0, "anchor_type", 1, "{anchor_type}");'
        set_parm(wr, ["snippet"], code)
        display(wr)
        return wr.path()

    pieces = [{"size": (1, 1, 1), "center": (0, 4, 0), "attrs": {"active": 0}},
              {"size": (1, 1, 1), "center": (2, 4, 0), "attrs": {"active": 0}}]
    dop, _ = hanging_pair(f"anchor_id_{kind}_{k}_{anchor_type or 'point'}", None,
                              line_attrs={"constraint_type": "position"}, conrels=[("hardconrel", {})],
                              solver_kind=kind, pieces=pieces, anchors=((0, 4, 0), (3, 4, 1)),
                              gravity=(0, 0, 0), network_edit=edit, kind=PORTED)
    if kind == "bullet":
        set_parm(dop.node("gravity"), ["force"], (0, 0, 0))

    def gap(sim, f):
        geo = find_network_geometry(sim)
        prims = list(geo.prims()) if geo is not None else []
        return prims[0].attribValue("distance") if prims and geo.findPrimAttrib("distance") else None

    value = step(dop, 2, gap)[2]
    solver = dop.node("box3d_solver") if kind == "box3d" else None  # the one inside, on the Solver SOP
    return value, (node_messages(solver) if solver is not None else [])


def test_bullet_anchor_id():
    """What a point anchor (`anchor_id`) on a packed piece means in Bullet. Box B's anchor has P (3, 4, 1) and an
    anchor_id; both boxes are fixed, so the `distance` the solver reports on frame 2 (if it reports one) is how far
    B's anchor starts from A's anchor (0, 4, 0). That gap says which point Bullet took: P itself (the id ignored:
    3.16); point k of B's own box; point k of the object's points (one per piece: A is point 0, B point 1; for k 5
    B's); or point k of the unpacked geometry (box A's points 0 to 7, then B's). Reports Bullet's and Box3D's gap
    (Box3D's less the Rest Length 1) and the readings each fits (0.05). Bullet fits `B's own point`: the id picks a point of the
    piece's own geometry; Box3D reads it too. Passes when both fit B's own point. For ids 0 and 5, each as a point and as a vertex."""
    box = create(new_geo("anchor_id_ref"), "box")
    geometry = box.geometry()
    box_points = [pt.position() for pt in geometry.points()]
    box_vertices = [v.point().position() for pr in geometry.prims() for v in pr.vertices()]
    a_anchor, b_centre, a_centre = hou.Vector3(0, 4, 0), hou.Vector3(2, 4, 0), hou.Vector3(0, 4, 0)
    results = []
    for k in (0, 5):
        for anchor_type in (None, "vertex"):
            runs = {kind: anchor_id_run(kind, k, anchor_type) for kind in KINDS}
            got = {kind: run[0] for kind, run in runs.items()}
            pts = box_vertices if anchor_type else box_points
            readings = {
                "P (id ignored)": hou.Vector3(3, 4, 1),
                "B's own point": b_centre + pts[k],
                "object point k": a_centre if k == 0 else b_centre,
                "unpacked point k": (pts[k] + a_centre) if k < 8 else (pts[k - 8] + b_centre),
            }
            fits = {}
            # `distance` is the gap between the anchors in both.
            rest = {"bullet": 0.0, "box3d": 0.0}
            for kind, gap in got.items():
                fits[kind] = [name for name, pos in readings.items()
                              if gap is not None and abs((pos - a_anchor).length() - rest[kind] - gap) < 0.05]                     or ["none"]
            what = f"anchor_id {k}" + (f", anchor_type {anchor_type}" if anchor_type else "")
            fmt = lambda g: "n/a" if g is None else f"{g:.3f}"  # noqa: E731
            wanted = ", ".join(f"{name} {(pos - a_anchor).length():.3f}" for name, pos in readings.items())
            both = fits["bullet"] == fits["box3d"] == ["B's own point"]
            results.append(Result("bullet_anchor_id", Result.PASS if both else Result.FAIL,
                                  f"{what}: gap {fmt(got['bullet'])} in Bullet (fits {fits['bullet']}), "
                                  f"{fmt(got['box3d'])} in Box3D (fits {fits['box3d']}); the readings give {wanted}"
                                  + (f"; Box3D messages {runs['box3d'][1]}" if runs["box3d"][1] else "")))
    return results


_ANCHOR_RUNS = [0]


def pack_sop_boxes(name, rotates):
    """Two fixed 1 m boxes at (0, 4, 0) and (2, 4, 0) packed by the Pack SOP (each its own packed geometry, not the
    fragments of one source that Assemble makes), turned by `rotates`, named piece0 and piece1."""
    geo = new_geo(name)
    both = create(geo, "merge")
    for i, (centre, rotate) in enumerate(zip(((0, 4, 0), (2, 4, 0)), rotates)):
        box = create(geo, "box", f"box{i}")
        set_parm(box, ["size"], (1, 1, 1))
        pack = create(geo, "pack", f"pack{i}")
        pack.setInput(0, box)
        move = create(geo, "xform", f"move{i}")
        move.setInput(0, pack)
        set_parm(move, ["r"], tuple(rotate))
        set_parm(move, ["t"], centre)
        tag = create(geo, "attribwrangle", f"name{i}")
        tag.setInput(0, move)
        set_parm(tag, ["class"], 2)
        set_parm(tag, ["snippet"], f's@name = "piece{i}"; i@active = 0;')
        both.setInput(i, tag)
    display(both)
    return both.path(), ["piece0", "piece1"]


def anchor_gap(kind, k, anchor_type, packing="assemble", rotates=((0, 0, 0), (0, 0, 0))):
    """anchor_id_run's scene with the pieces packed by `packing` (assemble: fragments of one source; pack: the Pack
    SOP's own geometry) and turned by `rotates` before the start: the `distance` between the two anchors on frame 2."""
    _ANCHOR_RUNS[0] += 1
    tag = f"anchor_cases_{_ANCHOR_RUNS[0]}"
    if packing == "assemble":
        pieces = [{"size": (1, 1, 1), "center": (0, 4, 0), "rotate": rotates[0], "attrs": {"active": 0}},
                  {"size": (1, 1, 1), "center": (2, 4, 0), "rotate": rotates[1], "attrs": {"active": 0}}]
        path, names = packed_boxes(tag + "_pieces", pieces)
    else:
        path, names = pack_sop_boxes(tag + "_pieces", rotates)
    network = constraint_lines(tag + "_network", [(names[0], (0, 4, 0), names[1], (3, 4, 1), "Hard",
                                                   {"constraint_type": "position"})])
    ids = create(hou.node(network).parent(), "attribwrangle", "anchor_ids")
    ids.setInput(0, hou.node(network))
    set_parm(ids, ["class"], 0)
    code = f'addpointattrib(0, "anchor_id", -1);\nsetpointattrib(0, "anchor_id", 1, {k});'
    if anchor_type:
        code += f' addpointattrib(0, "anchor_type", "");\n setpointattrib(0, "anchor_type", 1, "{anchor_type}");'
    set_parm(ids, ["snippet"], code)
    display(ids)
    if kind == "box3d" and PORTED == "sop":
        dop = sop_joints(tag, path, ids.path(), [("hardconrel", {})], {"constraint_type": "position"}, gravity=(0, 0, 0))
    else:
        dop = new_dopnet(tag)
        obj = packed_object(dop, "pieces", path)
        joint = create(dop, "hardconrel", "joint0")
        net = create(dop, "constraintnetwork", "constraint_network")
        net.setInput(0, obj)
        set_parm(net, ["soppath"], ids.path())
        net.setInput(1, joint)
        if kind == "box3d":
            last = box3d_solver(dop, net, gravity=(0, 0, 0))
        else:
            last = create(dop, "bulletrbdsolver", "bullet_solver")
            last.setInput(0, net)
        finish(dop, last)

    def gap(sim, f):
        geo = find_network_geometry(sim)
        prims = list(geo.prims()) if geo is not None else []
        return prims[0].attribValue("distance") if prims and geo.findPrimAttrib("distance") else None

    return step(dop, 2, gap)[2]


def test_bullet_anchor_id_cases():
    """`anchor_id` beyond bullet_anchor_id's ids 0 and 5, against Bullet: each point id 1 to 7 (but 5) and vertex ids 1, 3, 12 and
    23 on boxes packed by Assemble; ids on boxes packed by the Pack SOP (not fragments of one source), as points 0, 3 and
    7 and as vertex 5; and B turned 45 degrees about z and (30, 20, 10), A turned 45, both packings, before the start
    (the anchor is authored at the rest pose, so the piece having moved is a conversion, `nowToRest`). The `distance`
    between the two anchors on frame 2 agrees within 0.05 in every case (it ranges 1.66 to 2.60 with the id and 1.90
    to 2.18 once B has turned)."""
    cases = [(f"Assemble point {k}", dict(k=k, anchor_type=None)) for k in (1, 2, 3, 4, 6, 7)]
    cases += [(f"Assemble vertex {k}", dict(k=k, anchor_type="vertex")) for k in (1, 3, 12, 23)]
    cases += [(f"Pack SOP point {k}", dict(k=k, anchor_type=None, packing="pack")) for k in (0, 3, 7)]
    cases += [("Pack SOP vertex 5", dict(k=5, anchor_type="vertex", packing="pack"))]
    turned = ((0, 0, 0), (0, 0, 45))
    cases += [(f"Assemble point {k}, B turned 45", dict(k=k, anchor_type=None, rotates=turned)) for k in (0, 3, 5)]
    cases += [("Assemble point 3, B turned (30, 20, 10)", dict(k=3, anchor_type=None, rotates=((0, 0, 0), (30, 20, 10)))),
              ("Pack SOP point 3, B turned 45", dict(k=3, anchor_type=None, packing="pack", rotates=turned)),
              ("Assemble point 3, A turned 45", dict(k=3, anchor_type=None, rotates=((0, 0, 45), (0, 0, 0))))]
    rows, bad = [], []
    for label, kw in cases:
        got = {kind: anchor_gap(kind, **kw) for kind in KINDS}
        same = all(v is not None for v in got.values()) and abs(got["box3d"] - got["bullet"]) < 0.05
        rows.append(f"{label} {got['box3d']:.3f} / {got['bullet']:.3f}" if all(v is not None for v in got.values())
                    else f"{label} {got}")
        if not same:
            bad.append(label)
    return [Result("bullet_anchor_id_cases", Result.PASS if not bad else Result.FAIL,
                   "anchor gap, Box3D / Bullet: " + "; ".join(rows) + (f". Differing: {bad}" if bad else ""))]


def late_joint_run(kind, conrel, line_type, start, spin=(0.0, 0.0, 0.0), parms=None, frames=36, anchor_id=None):
    """A fixed box at (0, 4, 0) and a free one at (1, 4, 0) (falling, and spinning at `spin`) joined at their shared face by a
    constraint network that only turns on at frame `start` (its activation): where the free box is on frames `start` and
    `start` + 25 and the last frame. `line_type`: the line's constraint_type (None for Glue). `anchor_id`: on the free box's
    anchor (a point of its own geometry; its P then at (3, 4, 1), a decoy)."""
    tag = f"late_joint_{kind}_{conrel}_{start}_{abs(hash((spin, anchor_id))) % 999}"
    pieces = [{"size": (1, 1, 1), "center": (0, 4, 0), "attrs": {"active": 0, "w": (0.0, 0.0, 0.0)}},
              {"size": (1, 1, 1), "center": (1, 4, 0), "attrs": {"active": 1, "w": tuple(spin)}}]
    path, names = packed_boxes(tag + "_pieces", pieces)
    dop = new_dopnet(tag)
    obj = packed_object(dop, "pieces", path, keep_velocity=True)
    joint = create(dop, conrel, "joint0")
    for name, value in (parms or {}).items():
        set_parm(joint, [name], value)
    line = (names[0], (1, 4, 0), names[1], (3, 4, 1) if anchor_id is not None else (1, 4, 0),
            "Hard" if conrel == "hardconrel" else "Glue")
    if line_type:
        line += ({"constraint_type": line_type},)
    network = constraint_lines(tag + "_network", [line])
    if anchor_id is not None:
        ids = create(hou.node(network).parent(), "attribwrangle", "anchor_ids")
        ids.setInput(0, hou.node(network))
        set_parm(ids, ["class"], 0)
        set_parm(ids, ["snippet"], f'addpointattrib(0, "anchor_id", -1);\nsetpointattrib(0, "anchor_id", 1, {anchor_id});')
        display(ids)
        network = ids.path()
    net = create(dop, "constraintnetwork", "constraint_network")
    net.setInput(0, obj)
    set_parm(net, ["soppath"], network)
    net.setInput(1, joint)
    net.parm("activation").setExpression(f"$FF >= {start}", hou.exprLanguage.Hscript)
    if kind == "box3d":
        last = box3d_solver(dop, net)
    else:
        solver = create(dop, "bulletrbdsolver", "bullet_solver")
        solver.setInput(0, net)
        last = create(dop, "gravity", "gravity")
        last.setInput(0, solver)
    finish(dop, last)
    track = step(dop, frames, lambda sim, f: packed_positions(sim, "pieces")[names[1]])
    return [(track[f][0], track[f][1]) for f in (start, start + 25, frames)]


def hard_rest_run(kind, rest, anchors, frames=48):
    """A fixed box at (0, 4, 0) and a free one at (1, 4, 0), no gravity, joined by SideFX Hard (all) with Rest Length
    `rest` between `anchors`: where the free box is on the last frame."""
    dop, names = hanging_pair(
        f"hard_rest_zero_{kind}_{str(rest).replace('.', '_').replace('-', 'm')}", "Hard",
        conrels=[("hardconrel", {"restlength": rest})], solver_kind=kind, anchors=anchors,
        line_attrs={"constraint_type": "all"}, gravity=(0, 0, 0), kind=PORTED,
        pieces=[{"size": (1, 1, 1), "center": (0, 4, 0), "attrs": {"active": 0}},
                {"size": (1, 1, 1), "center": (1, 4, 0), "attrs": {"active": 1}}])
    if kind == "bullet" and dop.node("gravity") is not None:
        set_parm(dop.node("gravity"), ["force"], (0, 0, 0))
    return tuple(step(dop, frames, lambda sim, f: packed_positions(sim, "pieces")[names[1]])[frames])


def test_bullet_hard_rest_zero():
    """SideFX Hard (all) with a Rest Length of 0 (or below it) brings its anchors together, as a small positive one brings
    them that far apart: anchors 0.87 apart (the fixed box's at (1, 4, 0), the free box's at its corner (0.5, 3.5, -0.5))
    end on top of each other, the free box moving to (1.5, 4.5, 0.5), in Bullet and in Box3D, for Rest Lengths 0 and -1.
    A Rest Length of 0.3 ends 0.3 apart (the box at (1.3, 4.3, 0.3)). Box3D held the anchors where they were for a Rest
    Length of 0, which Bullet does not. Passes when the box is within 0.05 of Bullet's."""
    rows, ok = [], True
    apart = ((1, 4, 0), (0.5, 3.5, -0.5))
    for rest, want in ((0.0, (1.5, 4.5, 0.5)), (-1.0, (1.5, 4.5, 0.5)), (0.3, (1.3, 4.3, 0.3))):
        got = {kind: hard_rest_run(kind, rest, apart) for kind in KINDS}
        good = all(max(abs(a - b) for a, b in zip(v, want)) < 0.05 for v in got.values())
        ok = ok and good
        fmt = lambda p: "(%.2f, %.2f, %.2f)" % p  # noqa: E731
        rows.append(f"Rest Length {rest:g}: Box3D {fmt(got['box3d'])}, Bullet {fmt(got['bullet'])} (expected {fmt(want)})")
    return [Result("bullet_hard_rest_zero", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def anchor_id_settle(kind, id_a, id_b, a_pos, b_pos, b_centre, frames=80):
    """Where a free box B ends when SideFX Hard (all, Rest Length 0, collisions disabled, no gravity) joins it to a fixed box A
    at (0, 4, 0), the anchors being `a_pos` / `b_pos` (a decoy where an `anchor_id` is set on that end)."""
    tag = f"anchor_settle_{kind}_{id_a}_{id_b}_{abs(hash((a_pos, b_pos, b_centre))) % 9999}"
    pieces = [{"size": (1, 1, 1), "center": (0, 4, 0), "attrs": {"active": 0}},
              {"size": (1, 1, 1), "center": b_centre, "attrs": {"active": 1}}]
    path, names = packed_boxes(tag + "_pieces", pieces)
    network = constraint_lines(tag + "_network", [(names[0], a_pos, names[1], b_pos, "Hard",
                                                   {"constraint_type": "all"})])
    ids = create(hou.node(network).parent(), "attribwrangle", "anchor_ids")
    ids.setInput(0, hou.node(network))
    set_parm(ids, ["class"], 0)
    code = 'addpointattrib(0, "anchor_id", -1);'
    for point, value in ((0, id_a), (1, id_b)):
        if value is not None:
            code += f' setpointattrib(0, "anchor_id", {point}, {value});'
    set_parm(ids, ["snippet"], code)
    display(ids)
    hard = {"restlength": 0.0, "disablecollisions": 1}
    if kind == "box3d" and PORTED == "sop":
        dop = sop_joints(tag, path, ids.path(), [("hardconrel", hard)], {"constraint_type": "all"}, gravity=(0, 0, 0))
    else:
        dop = new_dopnet(tag)
        joint = create(dop, "hardconrel", "joint0")
        for parm, value in hard.items():
            set_parm(joint, [parm], value)
        net = create(dop, "constraintnetwork", "constraint_network")
        net.setInput(0, packed_object(dop, "pieces", path))
        set_parm(net, ["soppath"], ids.path())
        net.setInput(1, joint)
        if kind == "box3d":
            last = box3d_solver(dop, net, gravity=(0, 0, 0))
        else:
            last = create(dop, "bulletrbdsolver", "bullet_solver")
            last.setInput(0, net)
        finish(dop, last)
    return tuple(step(dop, frames, lambda sim, f: packed_positions(sim, "pieces")[names[1]])[frames])


def test_bullet_anchor_id_settle():
    """Where a free box ends when its anchor has an `anchor_id`, against Bullet, which differs. A fixed box A and a free
    box B joined by SideFX Hard (all, Rest Length 0, collisions off, no gravity). With plain P anchors both bring the anchors
    together: A's at its corner (-0.5, 3.5, -0.5) and B's at B's corner (1.5, 3.5, -0.5) leave B at (0, 4, 0), and an
    `anchor_id` 0 on A's end (B's P at its centre) leaves it at A's corner (-0.5, 3.5, -0.5): they agree. An `anchor_id` 0 on
    B's end (A's anchor at the box centre it starts from or from 2 away) leaves Bullet's B only half way: (1.25, 4.25, 0.25)
    for B at (1, 4, 0) and A's anchor (1, 4, 0), against the full (1.5, 4.5, 0.5) of Box3D (the anchor on B's corner at the
    other's anchor). Seen for ids 0 and 7, sizes 0.5 to 2 and a turned B. It fits Bullet moving the id anchor with the piece
    twice over (its point's rest position plus twice the piece's displacement): the box settles at (A's anchor + where it
    started - the id point's offset from its centre) / 2, which Box3D's anchor following the piece does not do. PASS: with
    a Rest Length of 0 the anchors meet, so Box3D's B is where that puts its centre in all four, and Bullet's too in the
    first two (within 0.02: Box3D settles within 0.005). Bullet's place in the other two is only reported."""
    cases = (
        ("P anchors at the corners", dict(id_a=None, id_b=None, a_pos=(-0.5, 3.5, -0.5), b_pos=(1.5, 3.5, -0.5),
                                          b_centre=(2, 4, 0)), (0, 4, 0), KINDS),
        ("id 0 on A, B's P at its centre", dict(id_a=0, id_b=None, a_pos=(9, 9, 9), b_pos=(2, 4, 0), b_centre=(2, 4, 0)),
         (-0.5, 3.5, -0.5), KINDS),
        ("id 0 on B, B at (1, 4, 0)", dict(id_a=None, id_b=0, a_pos=(1, 4, 0), b_pos=(9, 9, 9), b_centre=(1, 4, 0)),
         (1.5, 4.5, 0.5), ("box3d",)),
        ("id 0 on B, B at (2, 4, 0)", dict(id_a=None, id_b=0, a_pos=(0, 4, 0), b_pos=(9, 9, 9), b_centre=(2, 4, 0)),
         (0.5, 4.5, 0.5), ("box3d",)),
    )
    rows, ok = [], True
    for label, kw, met, settles in cases:
        got = {kind: anchor_id_settle(kind, **kw) for kind in KINDS}
        ok = ok and all(close(a, b, 0.02) for kind in settles for a, b in zip(got[kind], met))
        fmt = lambda p: "(%.2f, %.2f, %.2f)" % p  # noqa: E731
        rows.append(f"{label}: Box3D {fmt(got['box3d'])}, Bullet {fmt(got['bullet'])}, "
                    f"the anchors meet at {fmt(met)}")
    return [Result("bullet_anchor_id_settle", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def test_bullet_late_joint():
    """A joint made after its pieces moved, against Bullet: a free box falling for 9 frames (and spinning) before a network
    that turns on at frame 10 joins it to a fixed one at their shared face. SideFX Hard (all and position, Rest Length 0)
    takes its anchors as authored, at rest, so the box is pulled back to y 4 within a few frames in both (the anchors are
    on the piece's rest pose: `nowToRest` / `restToNow`); SideFX Glue holds the pieces where they are when it is made, so
    the box stays at y 3.45 in both (3.54 and x 1.2 when spinning). Passes when each box's place is within 0.06 of
    Bullet's on frames 10 and 35."""
    cases = (
        ("Hard all, Rest Length 0", dict(conrel="hardconrel", line_type="all", parms={"restlength": 0.0})),
        ("Hard position, Rest Length 0", dict(conrel="hardconrel", line_type="position", parms={"restlength": 0.0})),
        ("Hard all, spinning", dict(conrel="hardconrel", line_type="all", parms={"restlength": 0.0}, spin=(0, 0, 3))),
        ("Glue", dict(conrel="glueconrel", line_type=None, parms={"strength": 1e12})),
        ("Glue, spinning", dict(conrel="glueconrel", line_type=None, parms={"strength": 1e12}, spin=(0, 0, 3))),
    )
    rows, ok = [], True
    for label, kw in cases:
        got = {kind: late_joint_run(kind, start=10, **kw) for kind in KINDS}
        worst = max(abs(a - b) for pa, pb in zip(got["box3d"], got["bullet"]) for a, b in zip(pa, pb))
        ok = ok and worst < 0.06
        fmt = lambda track: " ".join(f"({x:.2f}, {y:.2f})" for x, y in track)  # noqa: E731
        rows.append(f"{label}: frames 10, 35, 36 Box3D {fmt(got['box3d'])}, Bullet {fmt(got['bullet'])}")
    return [Result("bullet_late_joint", Result.PASS if ok else Result.FAIL, "; ".join(rows) + " (expected within 0.06)")]


def test_bullet_late_joint_anchor_id():
    """`anchor_id` on a Glue made after its piece moved, against Bullet: bullet_late_joint's scene (a free box falling, and
    spinning, until a network turns on at frame 10) with the box's anchor on a point of its own geometry (ids 0, 3 and 5,
    its P a decoy at (3, 4, 1)). Glue holds the box where it is, whichever point the anchor is: within 0.06 of Bullet's
    on frames 10 and 35. Hard (all) is not compared: with an `anchor_id` on a free box even a Hard made on frame 1 ends
    at (1.25, 4.25) in Bullet (ids 0 and 3) and (1.5, 4.5) in Box3D, where the anchors' own P agree (bullet_hard_rest_zero)."""
    cases = [(f"Glue, id {k}", dict(conrel="glueconrel", line_type=None, parms={"strength": 1e12}, anchor_id=k))
             for k in (0, 3, 5)]
    cases.append(("Glue, spinning, id 3", dict(conrel="glueconrel", line_type=None, parms={"strength": 1e12},
                                               spin=(0, 0, 3), anchor_id=3)))
    rows, ok = [], True
    for label, kw in cases:
        got = {kind: late_joint_run(kind, start=10, **kw) for kind in KINDS}
        worst = max(abs(a - b) for pa, pb in zip(got["box3d"], got["bullet"]) for a, b in zip(pa, pb))
        ok = ok and worst < 0.06
        fmt = lambda track: " ".join(f"({x:.2f}, {y:.2f})" for x, y in track)  # noqa: E731
        rows.append(f"{label}: frames 10, 35, 36 Box3D {fmt(got['box3d'])}, Bullet {fmt(got['bullet'])}"
                    f"{'' if worst < 0.06 else ' (DIFFERENT)'}")
    return [Result("bullet_late_joint_anchor_id", Result.PASS if ok else Result.FAIL,
                   "; ".join(rows) + " (expected within 0.06)")]


def test_bullet_joint_rest():
    """Joints from authored anchors on a piece that starts turned 30 degrees about z: SideFX Hard
    (constraint_type all) with the anchors at the two centroids, held distance and how far the
    piece turned in 2 s in Box3D and in Bullet. This is where the anchors' rest-to-now conversion
    (restToNow) and the `angle` since rest show. Both solvers pull the pieces to the 1.0 rest length
    (the 2.06 start is not held, with `all` or `position`), so the boxes touch and the turn is
    contact noise: distances within 0.1, turns within 15 degrees. With both anchors at one point
    between the pieces (INFO), Hard's default Rest Length of 1 holds them 1 apart, so the centres end
    past 2.06 (bullet_soft_coincident_anchors)."""
    results = []
    d = {kind: joint_run("joint_rest", kind, "hardconrel", {"constraint_type": "all"}, (0.0, 0.0, 30.0),
                         CENTRES, (0.0, 0.0, 0.0)) for kind in KINDS}
    ok = close(d["box3d"][0], d["bullet"][0], 0.1) and abs(d["box3d"][1] - d["bullet"][1]) < 15.0
    results.append(Result("bullet_joint_rest", Result.PASS if ok else Result.FAIL,
                          f"Hard (all), anchors at the centroids, hanging piece turned 30 deg at the start: distance "
                          f"after 2 s Box3D {d['box3d'][0]:.3f}, Bullet {d['bullet'][0]:.3f} (start 2.06); turned "
                          f"{d['box3d'][1]:.0f} / {d['bullet'][1]:.0f} deg"))
    d = {kind: joint_run("joint_rest_shared", kind, "hardconrel", {"constraint_type": "position"},
                         (0.0, 0.0, 30.0), SHARED, (0.0, 0.0, 0.0)) for kind in KINDS}
    results.append(Result("bullet_joint_rest", Result.INFO,
                          f"Hard, both anchors at (0.25, 3, 0), hanging piece turned 30 deg: distance after 2 s "
                          f"Box3D {d['box3d'][0]:.3f}, Bullet {d['bullet'][0]:.3f} (the anchors held Rest Length 1 "
                          f"apart); turned {d['box3d'][1]:.0f} / {d['bullet'][1]:.0f} deg"))
    return results


def test_bullet_joint_rest_held():
    """The joint-rest case with a start that can be held: SideFX Hard (constraint_type all), anchors at
    the two centroids, Rest Length set to the 2.06 start distance, hanging piece turned 30 degrees about z.
    Nothing pulls the boxes together, so both solvers should keep the distance near the start and turn
    by about the same angle: distances within 0.1 of the start and of each other, turns within 10 degrees."""
    start = math.dist(CENTRES[0], CENTRES[1])
    d = {kind: joint_run("joint_rest_held", kind, "hardconrel", {"constraint_type": "all"}, (0.0, 0.0, 30.0),
                         CENTRES, (0.0, 0.0, 0.0), conrel_parms={"restlength": start}) for kind in KINDS}
    ok = (all(close(d[k][0], start, 0.1) for k in KINDS) and close(d["box3d"][0], d["bullet"][0], 0.1)
          and abs(d["box3d"][1] - d["bullet"][1]) < 10.0)
    return [Result("bullet_joint_rest_held", Result.PASS if ok else Result.FAIL,
                   f"Hard (all), Rest Length {start:.3f}, hanging piece turned 30 deg: distance after 2 s Box3D "
                   f"{d['box3d'][0]:.3f}, Bullet {d['bullet'][0]:.3f} (start {start:.3f}); turned "
                   f"{d['box3d'][1]:.0f} / {d['bullet'][1]:.0f} deg")]


JOINT_ANGLE_CASES = (
    # label, the hanging piece's own rotation in degrees, its initial spin (radians/s)
    ("turned 30 degrees about z, spinning about y", (0.0, 0.0, 30.0), (0.0, 2.0, 0.0)),
    ("turned 40 degrees about x, spinning about z", (40.0, 0.0, 0.0), (0.0, 0.0, 2.0)),
    ("turned (20, 35, 10), not spinning", (20.0, 35.0, 10.0), (0.0, 0.0, 0.0)),
)


def test_bullet_joint_angle():
    """The `angle` since rest of a joint made on a piece that starts turned: SideFX Hard (constraint_type
    all) with the anchors at the two centroids and Rest Length set to the start distance (so nothing
    pulls the boxes together), the hanging piece turned and spinning at the start. Distance after 2 s
    within 0.1 of the start and of Bullet's, and the turn since frame 1 within 10 degrees of Bullet's."""
    start = math.dist(CENTRES[0], CENTRES[1])
    results = []
    for i, (label, rotate, spin) in enumerate(JOINT_ANGLE_CASES):
        d = {kind: joint_run(f"joint_angle_{i}", kind, "hardconrel", {"constraint_type": "all"}, rotate, CENTRES,
                             spin, conrel_parms={"restlength": start}) for kind in KINDS}
        ok = (all(close(d[k][0], start, 0.1) for k in KINDS) and close(d["box3d"][0], d["bullet"][0], 0.1)
              and abs(d["box3d"][1] - d["bullet"][1]) < 10.0)
        results.append(Result("bullet_joint_angle", Result.PASS if ok else Result.FAIL,
                              f"Hard (all), Rest Length {start:.3f}, hanging piece {label}: distance after 2 s Box3D "
                              f"{d['box3d'][0]:.3f}, Bullet {d['bullet'][0]:.3f}; turned {d['box3d'][1]:.0f} / "
                              f"{d['bullet'][1]:.0f} deg"))
    return results


def test_bullet_joint_feedback():
    """The feedback attributes of a SideFX Hard line against the RBD Bullet Solver, with values known from physics.
    (1) `angle` since rest, PASS or FAIL: the hanging piece spins freely at 2 rad/s about z on a position-only Hard line
    between the two centroids (a rod, so the swing does not turn it), so it has turned 2 * t radians in both.
    (2) `torque` of a 1 kg cantilever (fixed piece at x 0, hanging piece's centre at x 1, Rest Length 0 so nothing pulls
    it), as Bullet's: the line's force (the weight, 9.81 N) taken about the fixed piece's centre, no couple, so 9.81 times
    the anchor's x (0.5 at the shared face, 0 at the fixed piece's centre, 1 at the hanging piece's). Box3D's native Weld
    and Bullet's Hard must read it. INFO: the Hard (all) readings of both."""
    results = []
    start = math.dist(CENTRES[0], CENTRES[1])
    pieces = [{"size": (1, 1, 1), "center": CENTRES[0], "attrs": {"active": 0}},
              {"size": (1, 1, 1), "center": CENTRES[1], "attrs": {"active": 1, "w": (0.0, 0.0, 2.0)}}]
    frames = (7, 13, 25)  # 0.25, 0.5 and 1 s after frame 1
    got = {kind: feedback_run("fb_angle", kind, "hardconrel", {"constraint_type": "position"}, max(frames),
                              pieces=pieces, anchors=CENTRES, conrel_parms={"restlength": start}) for kind in KINDS}
    rows, ok = [], True
    for f in frames:
        want = 2.0 * (f - 1) / 24.0
        vals = {k: (got[k][f] or {}).get("angle") for k in KINDS}
        rows.append(f"frame {f}: expected {want:.3f} rad, Box3D {vals['box3d']:.3f}, Bullet {vals['bullet']:.3f}"
                    if None not in vals.values() else f"frame {f}: {vals}")
        ok = ok and all(v is not None and close(abs(v), want, 0.05 * want) for v in vals.values())
    results.append(Result("bullet_joint_feedback", Result.PASS if ok else Result.FAIL,
                          "angle of a freely spinning piece (2 rad/s about z): " + "; ".join(rows)))

    mass = {"computemass": 0, "mass": 1.0}
    rows, hard_rows, ok = [], [], True
    for label, point in (("the shared face", (0.5, 2.0, 0.0)), ("the fixed piece's centre", (0.0, 2.0, 0.0)),
                         ("the hanging piece's centre", (1.0, 2.0, 0.0))):
        want = G * point[0]  # the weight's moment about the fixed piece's centre (no couple)
        weld = feedback_run("fb_cantilever_weld", "box3d", "box3d_weldconrel", None, 36, packed_parms=mass,
                            anchors=(point, point))[36]
        hard = {kind: feedback_run("fb_cantilever", kind, "hardconrel", {"constraint_type": "all"}, 36,
                                   packed_parms=mass, anchors=(point, point), conrel_parms={"restlength": 0.0})[36]
                for kind in KINDS}
        torque = {"Box3D Weld": weld and weld["torque"], "Bullet Hard": hard["bullet"] and hard["bullet"]["torque"]}
        ok = ok and all(v is not None and abs(v - want) < 0.05 * G for v in torque.values())
        rows.append(f"anchor at {label}: expected {want:.2f}, Box3D Weld {torque['Box3D Weld']:.2f} "
                    f"(force {weld['force']:.2f}), Bullet Hard {torque['Bullet Hard']:.2f}")
        hard_rows.append(f"{label}: Box3D {hard['box3d']['force']:.2f} / {hard['box3d']['torque']:.2f}, "
                         f"Bullet {hard['bullet']['force']:.2f} / {hard['bullet']['torque']:.2f}")
    results.append(Result("bullet_joint_feedback", Result.PASS if ok else Result.FAIL,
                          "torque of a 1 kg cantilever (Rest Length 0) on frame 36, the weight's moment about the fixed "
                          "piece's centre, as Bullet's: " + "; ".join(rows)))
    results.append(Result("bullet_joint_feedback", Result.INFO,
                          "Hard (all) force / torque of the same cantilever (the weight is 9.81 N): Box3D's Hard reads "
                          "less than the weight, which Bullet's does not, because the two pieces touch "
                          "(bullet_hard_collisions): " + "; ".join(hard_rows)))
    return results


def soft_spring_run(kind, hz, mass):
    """A 1 m box hanging from a fixed one on a position-only Bullet Soft line (Rest Length 1.5, damping ratio 0.05, the
    anchors at the two centres, 2 apart so the spring starts stretched) for 4 s at 24 per second: (the time between the
    first two peaks of its height, the mean length of the spring between the first peak and trough)."""
    pieces = [{"size": (1, 1, 1), "center": (0, 4, 0), "attrs": {"active": 0}},
              {"size": (1, 1, 1), "center": (0, 2, 0), "attrs": {"active": 1}}]
    dop, names = hanging_pair(f"soft_spring_{kind}_{int(hz)}_{int(mass)}", None,
                              line_attrs={"constraint_type": "position"},
                              conrels=[("bulletsoftconrel", {"stiffness": hz, "dampingratio": 0.05, "restlength": 1.5})],
                              solver_kind=kind, pieces=pieces, anchors=((0, 4, 0), (0, 2, 0)),
                              packed_parms={"computemass": 0, "mass": mass}, kind=PORTED)
    track = step(dop, 96, lambda sim, f: packed_positions(sim, "pieces")[names[1]][1])
    ys = [track[f] for f in range(1, 97)]
    peaks = [i for i in range(1, len(ys) - 1) if ys[i] >= ys[i - 1] and ys[i] > ys[i + 1]]
    troughs = [i for i in range(1, len(ys) - 1) if ys[i] <= ys[i - 1] and ys[i] < ys[i + 1]]
    if len(peaks) < 2 or not troughs:
        return None, None
    return (peaks[1] - peaks[0]) / 24.0, 4.0 - 0.5 * (ys[peaks[0]] + ys[troughs[0]])


def test_soft_spring_hz():
    """Bullet Soft's Stiffness is a frequency in Hz, as the Box3D mapping takes it. A box hanging on a position-only Soft
    line, Stiffness 1 and 2, 1 kg and 10 kg: in both solvers the height oscillates with a period of 1 / Stiffness
    seconds (within 0.05 s, whatever the mass) and the spring's mean length is its Rest Length plus g / (2 pi f)^2
    (within 0.08 m)."""
    rows, ok = [], True
    for hz in (1.0, 2.0):
        for mass in (1.0, 10.0):
            want_period = 1.0 / hz
            want_length = 1.5 + G / (2.0 * math.pi * hz) ** 2
            seen = {kind: soft_spring_run(kind, hz, mass) for kind in KINDS}
            for kind, (period, length) in seen.items():
                good = (period is not None and abs(period - want_period) < 0.05
                        and abs(length - want_length) < 0.08)
                ok = ok and good
            rows.append(f"Stiffness {hz:g}, {mass:g} kg: " + ", ".join(
                f"{kind} {seen[kind][0]:.2f} s / {seen[kind][1]:.2f} m" if seen[kind][0] is not None
                else f"{kind} no oscillation" for kind in KINDS) + f" (expected {want_period:.2f} s / {want_length:.2f} m)")
    return [Result("bullet_soft_spring_hz", Result.PASS if ok else Result.FAIL, "period / mean length: " + "; ".join(rows))]


def soft_start_run(kind, rest):
    """A box hanging under gravity from a position-only Bullet Soft line (Stiffness 10, damping ratio 1) whose two anchors
    start at one point (the fixed box's bottom face): how far below the fixed anchor the box's anchor is on frames 1, 2,
    3, 4, 6, 8, 12 and 24."""
    pieces = [{"size": (1, 1, 1), "center": (0, 4, 0), "attrs": {"active": 0}},
              {"size": (1, 1, 1), "center": (0, 2, 0), "attrs": {"active": 1}}]
    anchor = (0, 3.5, 0)
    dop, _names = hanging_pair(f"soft_start_{kind}_{int(rest)}", None, line_attrs={"constraint_type": "position"},
                               conrels=[("bulletsoftconrel", {"stiffness": 10.0, "dampingratio": 1.0,
                                                              "restlength": rest})],
                               solver_kind=kind, pieces=pieces, anchors=(anchor, anchor),
                               packed_parms={"computemass": 0, "mass": 1.0}, keep_velocity=True, kind=PORTED)
    first = {}

    def below(sim, f):
        x = sim.findObject("pieces").geometry().prims()[1].fullTransform()
        if f == 1:
            first["inverse"] = x.inverted()
        return anchor[1] - ((hou.Vector3(anchor) * first["inverse"]) * x)[1]

    track = step(dop, 24, below)
    return [track[f] for f in (1, 2, 3, 4, 6, 8, 12, 24)]


def test_soft_coincident_anchors():
    """A Soft line whose anchors start at one point, with a Rest Length of 1, against Bullet. A hanging box falls until
    its anchor is the Rest Length below the fixed one and stays there (1.00 within 0.02 on frames 12 and 24 in both).
    The spring has no direction while the anchors are exactly together, so Bullet applies none on the first step and
    the box gets there one frame later, in Box3D too: its joint is aimed along the anchors' line again each frame
    (0.00 on frame 2 in both). With Rest Length 0 neither moves the anchors apart."""
    frames = (1, 2, 3, 4, 6, 8, 12, 24)
    got = {(kind, rest): soft_start_run(kind, rest) for kind in KINDS for rest in (1.0, 0.0)}
    ok = all(abs(got[kind, 1.0][i] - 1.0) < 0.02 for kind in KINDS for i in (6, 7)) and all(
        abs(v) < 0.01 for kind in KINDS for v in got[kind, 0.0])
    fmt = lambda values: ", ".join(f"{v:.2f}" for v in values)
    return [Result("bullet_soft_coincident_anchors", Result.PASS if ok else Result.FAIL,
                   f"Rest Length 1, the box's anchor below the fixed one on frames {list(frames)}: Box3D "
                   f"{fmt(got['box3d', 1.0])}; Bullet {fmt(got['bullet', 1.0])} (expected 1.00 by frames 12 and 24); "
                   f"Rest Length 0: Box3D {fmt(got['box3d', 0.0])}; Bullet {fmt(got['bullet', 0.0])} (expected 0.00)"),
            Result("bullet_soft_coincident_anchors", Result.PASS if all(abs(got[k, 1.0][1]) < 0.02 for k in KINDS)
                   else Result.FAIL,
                   f"on frame 2 the box is {got['box3d', 1.0][1]:.2f} m below in Box3D and {got['bullet', 1.0][1]:.2f} in "
                   "Bullet (its spring has no direction on the first step)")]


def position_rest_run(kind, conrel_type, conrel_parms, rest=2.0, reverse=False, together=False):
    """A 1 m box beside a fixed one (their centres 2 apart along x, the anchors at the centres) on a position-only
    SideFX line with a Rest Length of 2, so nothing pulls them together. Gravity is across the line, so a radial
    spring or distance joint lets the box swing down, and a pin or spring at the offset point (Bullet's anchor
    shifted by the Rest Length along a direction fixed in the fixed box) holds it there. The box's centre after 2 s."""
    fixed = {"size": (1, 1, 1), "center": (0, 4, 0), "attrs": {"active": 0}}
    free = {"size": (1, 1, 1), "center": (2, 4, 0), "attrs": {"active": 1}}
    # reverse: the line starts at the free box (its anchor is the shifted one). together: both anchors at one point.
    pieces, anchors = ([free, fixed], ((2, 4, 0), (0, 4, 0))) if reverse else ([fixed, free], ((0, 4, 0), (2, 4, 0)))
    if together:
        anchors = ((1, 4, 0), (1, 4, 0))
    parms = dict(conrel_parms, restlength=rest)
    tag = f"position_rest_{conrel_type}_{kind}_{int(rest * 10)}_{int(reverse)}{int(together)}"
    dop, names = hanging_pair(tag, None, line_attrs={"constraint_type": "position"},
                              conrels=[(conrel_type, parms)], solver_kind=kind, pieces=pieces, anchors=anchors,
                              packed_parms={"computemass": 0, "mass": 1.0}, kind=PORTED)
    free_name = names[0] if reverse else names[1]

    def sample(sim, f):
        centre = packed_positions(sim, "pieces")[free_name]
        if not together:
            return centre
        # The box's anchor (1 from its centre), where the line holds it: it swings about it.
        return centre + hou.Vector3(-1, 0, 0) * hou.Matrix3(packed_transform(sim, "pieces", free_name))

    return step(dop, 48, sample)[48]


def test_bullet_position_rest_length():
    """Position-only Hard, Soft and Spring lines with a Rest Length, against Bullet. Bullet shifts the anchor of
    the first piece by the Rest Length along the direction between the anchors at rest, fixed in that piece's
    frame (SIM_BulletConstraint's simSetRestLength), and pins or springs the other anchor to the shifted point in all
    three axes. A box hanging beside a fixed one, anchors at the centres and the Rest Length their distance, stays
    where it is; a distance joint or radial spring lets it swing under the fixed anchor. Passes when Box3D's
    box is within 0.3 of Bullet's after 2 s."""
    cases = (("hard", "hardconrel", {}),
             ("soft", "bulletsoftconrel", {"stiffness": 4.0, "dampingratio": 1.0}),
             ("spring", "springconrel", {"strength": 400.0, "damping": 40.0}))
    # (label, Rest Length, the line starts at the free box, both anchors at one point): the rest length that holds
    # the box where it is, and one that pulls it in, with the line either way round (the box ends at rest, so the
    # positions are compared), and the anchors together (no direction at rest: the box hangs 1 below the anchor and
    # swings about it, so its anchor's position is compared); then the line reversed with the rest length that holds it,
    # which swings, as INFO.
    settled = (("", 2.0, False, False), (", pulled in (1)", 1.0, False, False),
               (", pulled in, line reversed", 1.0, True, False), (", anchors together (1)", 1.0, False, True))
    swinging = ((", line reversed", 2.0, True, False),)

    def run(conrel_type, parms, rest, reverse, together):
        return {kind: position_rest_run(kind, conrel_type, parms, rest, reverse, together) for kind in KINDS}

    def show(got):
        return (f"box at {tuple(round(v, 2) for v in got['box3d'])} in Box3D, "
                f"{tuple(round(v, 2) for v in got['bullet'])} in Bullet")

    rows, info, ok = [], [], True
    for label, conrel_type, parms in cases:
        for extra, rest, reverse, together in settled:
            got = run(conrel_type, parms, rest, reverse, together)
            ok = ok and (got["box3d"] - got["bullet"]).length() < 0.3
            rows.append(f"{label}{extra}: {show(got)}")
        for extra, rest, reverse, together in swinging:
            info.append(f"{label}{extra}: {show(run(conrel_type, parms, rest, reverse, together))}")
    return [Result("bullet_position_rest_length", Result.PASS if ok else Result.FAIL,
                   "; ".join(rows) + " (started at (2, 4, 0); expected within 0.3 of each other)"),
            Result("bullet_position_rest_length", Result.INFO,
                   "; ".join(info) + " (a swinging box, not compared)")]


def spring_sag_run(kind, strength, damping, substeps):
    """A 1 kg box hanging from a fixed one on a position-only SideFX Spring (rest length 0, both anchors at the point
    between them): how far the box's centre sits below where it started (mean over the last second of 4)."""
    pieces = [{"size": (1, 1, 1), "center": (0, 4, 0), "attrs": {"active": 0}},
              {"size": (1, 1, 1), "center": (0, 2, 0), "attrs": {"active": 1}}]
    anchor = (0, 3, 0)
    dop, names = hanging_pair(f"spring_sag_{kind}_{int(strength)}_{substeps}", None,
                              line_attrs={"constraint_type": "position"},
                              conrels=[("springconrel", {"strength": strength, "damping": damping, "restlength": 0.0})],
                              solver_kind=kind, pieces=pieces, anchors=(anchor, anchor),
                              packed_parms={"computemass": 0, "mass": 1.0}, kind=PORTED)
    if kind == "box3d" and PORTED == "sop":
        solver = dop.sop
    else:
        solver = next(n for n in dop.children()
                      if n.type().name() in ("bulletrbdsolver", "box3d_solver", "box3dsolver"))
    set_parm(solver, ["substeps"], substeps)
    track = step(dop, 96, lambda sim, f: packed_positions(sim, "pieces")[names[1]][1])
    return 2.0 - sum(track[f] for f in range(73, 97)) / 24.0


def test_bullet_spring_cap():
    """Bullet's Spring (btGeneric6DofSpring2Constraint) caps its stiffness at m / (16 dt^2) and its damping at m / dt,
    dt being the frame time over Bullet's Substeps, and Box3D's mapping does not (a Box3D spring is implicit, stable at
    any frequency, and a cap taken from our Substeps would be far softer than Bullet's at its default of 10). A 1 kg box
    hangs on a Spring with Strength k and a critical Damping: the sag is m g / k below the cap, and m g / cap above it
    (Substeps 1: cap 36, so a Strength of 1000 sags 0.27 m, not 0.0098; Substeps 4: cap 576, 0.017 m). Measured: Bullet
    sags 0.26 and 0.017 there, Box3D 0.0098. PASS: Box3D sags Hooke's m g / k at every stiffness, within 2% (0.5% off at a Strength of 20, where the
    box is still settling). Bullet's sag is only reported."""
    rows, ok = [], True
    for substeps in (1, 4):
        for k in (20.0, 1000.0):
            c = 2.0 * math.sqrt(k)
            got = {kind: spring_sag_run(kind, k, c, substeps) for kind in KINDS}
            ok = ok and close(got["box3d"], G / k, 0.02 * G / k)
            rows.append(f"Substeps {substeps}, Strength {k:g}, Damping {c:.1f}: sag Box3D {got['box3d']:.4f}, Bullet "
                        f"{got['bullet']:.4f} (Hooke's {G / k:.4f})")
    return [Result("bullet_spring_cap", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def hard_pendulum_run(tag, kind, rest, anchor_a, anchor_b, hang_x):
    """A 1 m box at (hang_x, 2, 0) beside a fixed one at the origin, joined by a SideFX Hard (position) constraint from
    `anchor_a` on the fixed box to `anchor_b` on it, with Rest Length `rest`: per frame its centre (x, y) and its tilt
    about z in degrees."""
    pieces = [{"size": (1, 1, 1), "center": (0, 2, 0), "attrs": {"active": 0}},
              {"size": (1, 1, 1), "center": (hang_x, 2, 0), "attrs": {"active": 1}}]
    path, names = packed_boxes(tag + "_pieces", pieces)
    lines = constraint_lines(tag + "_network", [(names[0], anchor_a, names[1], anchor_b, "Hard",
                                                 {"constraint_type": "position"})])
    if kind == "box3d" and PORTED == "sop":
        dop = sop_joints(tag, path, lines, [("hardconrel", {"restlength": rest})], {"constraint_type": "position"})
    else:
        dop = new_dopnet(tag)
        obj = packed_object(dop, "pieces", path)
        hard = create(dop, "hardconrel", "hard")
        set_parm(hard, ["restlength"], rest)
        net = create(dop, "constraintnetwork", "constraint_network")
        net.setInput(0, obj)
        set_parm(net, ["soppath"], lines)
        net.setInput(1, hard)
        finish(dop, solver_for(kind, dop, net))

    def sample(sim, f):
        p = packed_positions(sim, "pieces")[names[1]]
        r = packed_transform(sim, "pieces", names[1])
        return p[0], p[1], math.degrees(math.atan2(r[0][1], r[0][0]))

    return step(dop, 12, sample)


def test_bullet_hard_pendulum():
    """A SideFX Hard (position) constraint as a pendulum, in both solvers: a 1 m box pinned at the middle of its left
    face, half a unit clear of a fixed box, swinging down from level. Once as a pin (Rest Length 0, the anchors
    together) and once with Bullet's rest offset (Rest Length 1, the anchors 1 apart: anchor A shifted onto B). Until
    the box can reach the fixed one (frame 12) it is the same pendulum in both. Passes when Box3D's centre is within
    0.02 and its tilt within 2 degrees of Bullet's on every frame. (Anchors that start together with a Rest Length
    are left out: the gap opens along whichever way each solver's first frame sags, see joints-sidefx.md.)"""
    cases = (("a pin", 0.0, (1.0, 2, 0), (1.0, 2, 0), 1.5),
             ("rest length 1", 1.0, (0.5, 2, 0), (1.5, 2, 0), 2.0))
    rows, ok = [], True
    for i, (label, rest, a, b, x) in enumerate(cases):
        got = {kind: hard_pendulum_run(f"hard_pendulum_{i}_{kind}", kind, rest, a, b, x) for kind in KINDS}
        worst_p = max(math.hypot(got["box3d"][f][0] - got["bullet"][f][0], got["box3d"][f][1] - got["bullet"][f][1])
                      for f in range(1, 13))
        worst_t = max(abs(got["box3d"][f][2] - got["bullet"][f][2]) for f in range(1, 13))
        ok = ok and worst_p < 0.02 and worst_t < 2.0
        bx, by, bt = got["box3d"][12]
        rows.append(f"{label}: on frame 12 Box3D ({bx:.2f}, {by:.2f}) {bt:.0f} deg, Bullet ({got['bullet'][12][0]:.2f}, "
                    f"{got['bullet'][12][1]:.2f}) {got['bullet'][12][2]:.0f} deg; largest differences {worst_p:.3f} "
                    f"and {worst_t:.1f} deg")
    return [Result("bullet_hard_pendulum", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


# Each SOP's setting under test: (node type, Constraint Type token, setting's parameter, attribute it writes).
SCALING_SOPS = {"bullet": ("rbdconstraintproperties", "soft", "soft_stiffness", "stiffness"),
                "box3d": ("box3d_constraint_properties", "0", "weld_linear_stiffness", "linear_stiffness")}
# label, line ends' names, transfer mode token (Closest 0, Min 1, Max 3, Average 2), scaling token (Scale by Attribute
# 1, Scale by Value 2, Scale by Both 3). The clusters' lines name proxy pieces: RBD Constraint Properties resolves a
# cluster only through the Proxy, and with a Proxy every end must name a proxy piece.
SCALING_CASES = (
    ("two pieces, Closest", ("p0", "p2"), "0", "1"),
    ("two pieces, Max", ("p0", "p2"), "3", "1"),
    ("clusters, Closest", ("A", "B"), "0", "1"),
    ("clusters, Min", ("A", "B"), "1", "1"),
    ("clusters, Max", ("A", "B"), "3", "1"),
    ("clusters, Average", ("A", "B"), "2", "1"),
    ("Scale by Value", ("p0", "p2"), "0", "2"),
    ("Scale by Both, clusters, Max", ("A", "B"), "3", "3"),
)


def test_bullet_constraint_properties_scaling():
    """Box3D Constraint Properties' scaling against RBD Constraint Properties' (SOPs only, Set mode): the Weld's Linear
    Stiffness against Soft's Stiffness, each scaled by the pieces' point attribute `s` through Geometry Attribute Transfer
    (Cluster Attribute `parentpiece`), by the line's own attribute (Scale by Value) and by both. Four packed pieces: p0
    (s 1) and p1 (s 3) of cluster A, p2 (s 5) and p3 (s 9) of cluster B, `name` and `parentpiece` on their points and
    primitives (Bullet's node reads them from primitives only); the clusters' lines name the pieces A and B of a Proxy
    (Bullet's node resolves a cluster only through one). A line's ends sit on p0 and p3. The written value over the
    node's, within 1e-4 of Bullet's."""
    pieces = [{"size": (1, 1, 1), "center": (x, 0, 0), "attrs": {"s": sv, "parentpiece": cl}}
              for x, sv, cl in ((-3.0, 1.0, "A"), (-1.5, 3.0, "A"), (1.5, 5.0, "B"), (3.0, 9.0, "B"))]
    pieces_path, names = packed_boxes("cp_scaling_pieces", pieces)
    # The proxy pieces the clusters' lines name, each standing for the Geometry pieces of its cluster.
    proxy_path, _ = packed_boxes("cp_scaling_proxy", [
        {"size": (2.5, 1, 1), "center": (-2.25, 0, 0), "attrs": {"name": "A", "parentpiece": "A"}},
        {"size": (2.5, 1, 1), "center": (2.25, 0, 0), "attrs": {"name": "B", "parentpiece": "B"}}])
    rename = {"p0": names[0], "p2": names[2]}
    results = []
    for i, (label, ends, transfer, scaling) in enumerate(SCALING_CASES):
        a, b = (rename.get(e, e) for e in ends)
        net_path = constraint_lines(f"cp_scaling_net_{i}", [(a, (-3.0, 0.0, 0.0), b, (3.0, 0.0, 0.0), "Line",
                                                             {"stiffness": 2.0, "linear_stiffness": 2.0})])
        ratio = {}
        for kind, (type_name, ctype, setting, attrib) in SCALING_SOPS.items():
            geo = new_geo(f"cp_scaling_{i}_{kind}")
            inputs = []
            for k, path in enumerate((pieces_path, net_path, proxy_path) if "A" in ends else (pieces_path, net_path)):
                om = create(geo, "object_merge")
                set_parm(om, ["objpath1"], hou.node(path).parent().path())
                inputs.append(om)
                if k == 1:
                    continue
                # RBD Constraint Properties reads a piece's `name` and cluster attribute from its primitive only.
                prim_name = create(geo, "attribpromote")
                prim_name.setInput(0, om)
                set_parm(prim_name, ["inname"], "name parentpiece")
                set_menu_token(prim_name, ["inclass"], "point")
                set_menu_token(prim_name, ["outclass"], "primitive")
                set_parm(prim_name, ["deletein"], 0)
                inputs[k] = prim_name
            cp = create(geo, type_name)
            for k, node in enumerate(inputs):
                cp.setInput(k, node)
            set_menu_token(cp, ["action"], cp.parm("action").menuItems()[1])  # Set
            set_menu_token(cp, ["constrainttype"], ctype)
            set_menu_token(cp, [setting + "scaling"], scaling)
            set_parm(cp, [setting + "attribute"], "s" if scaling != "2" else attrib)
            set_parm(cp, ["clusterattrib"], "parentpiece")
            set_menu_token(cp, ["transfermode"], transfer)
            display(cp)
            out = cp.geometry(1)  # the Constraint Geometry output
            prims = out.prims()
            value = prims[0].attribValue(attrib) if prims and out.findPrimAttrib(attrib) else None
            ratio[kind] = None if value is None else value / cp.parm(setting).eval()
        ok = ratio["bullet"] is not None and ratio["box3d"] is not None and abs(ratio["bullet"] - ratio["box3d"]) < 1e-4
        fmt = {k: "n/a" if v is None else f"{v:.4f}" for k, v in ratio.items()}
        results.append(Result("bullet_constraint_properties_scaling", Result.PASS if ok else Result.FAIL,
                              f"{label}: value over the node's Box3D {fmt['box3d']}, Bullet {fmt['bullet']}"))
    return results


TESTS = {
    "bullet_joint_angle": test_bullet_joint_angle,
    "bullet_joint_feedback": test_bullet_joint_feedback,
    "bullet_soft_spring_hz": test_soft_spring_hz,
    "bullet_soft_coincident_anchors": test_soft_coincident_anchors,
    "bullet_constraint_properties_scaling": test_bullet_constraint_properties_scaling,
    "bullet_anchor_id": test_bullet_anchor_id,
    "bullet_anchor_id_cases": test_bullet_anchor_id_cases,
    "bullet_hard_rest_zero": test_bullet_hard_rest_zero,
    "bullet_anchor_id_settle": test_bullet_anchor_id_settle,
    "bullet_late_joint": test_bullet_late_joint,
    "bullet_late_joint_anchor_id": test_bullet_late_joint_anchor_id,
    "bullet_joint_rest": test_bullet_joint_rest,
    "bullet_hard_pendulum": test_bullet_hard_pendulum,
    "bullet_spring_cap": test_bullet_spring_cap,
    "bullet_position_rest_length": test_bullet_position_rest_length,
    "bullet_joint_rest_held": test_bullet_joint_rest_held,
}
