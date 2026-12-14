"""Constraint and whole-object checks: breaking and the broken group, attributes multiplying the
node's values, next_constraint_name, feedback attributes, centroid anchors, Hard / Spring compared
with Bullet; RBD Object first-frame drift, initial velocity and spin, Use Object Transform, other
RBD object types, an RBD Object's Create Active Object, inertia type and a Position edit at rest, a Box3D Data change
mid-simulation, a Static Object's object transform, dead pieces in a network and Attach Internal Constraints."""

import math

import hou

from b3dtest import (
    box_sop,
    four_points_at_height,
    GROUND,
    box3d_data,
    box3d_solver,
    centroid,
    close,
    constraint_lines,
    create,
    display,
    find_network_geometry,
    finish,
    ground_object,
    merge,
    new_dopnet,
    new_geo,
    node_messages,
    packed_boxes,
    packed_object,
    packed_positions,
    parm_value,
    point_attributes,
    rbd_object,
    Result,
    set_expression,
    set_parm,
    SetupError,
    single_object_geo,
    solver_for,
    step,
    whole_object_points,
    set_menu_token,
)
from checks_sop_common import configured_boxes, data_name, edit_each_step, PORTED, set_solver, sop_joints, SopNet

FACE = (0.5, 2, 0)  # the shared face of the fixed piece (0, 2, 0) and the hanging one (1, 2, 0)


def hanging_pair(name, joints, line_attrs=None, conrels=None, gravity=None, solver_kind="box3d",
                 pieces=None, anchors=None, data_parms=None, keep_velocity=False, network_edit=None,
                 net_parms=None, packed_parms=None, kind="dop", on_solver=False, world_anchor=False):
    """A piece hanging off a fixed one through a constraint network line.
    joints: constraint_name of the line (None: the first joint node's Data Name). conrels:
    [(node type, {parm: value})] wired into the network (merged if several). Returns (dop, piece
    names). data_parms: Box3D Data parameters for the pieces (Box3D solver only). network_edit:
    called with the network's SOP path, returns the path to use (to add SOPs after it).
    net_parms: Constraint Network parameters ({candidate names tuple: value}).
    kind "sop": the Box3D side runs on the Solver SOP (sop_joints) and a SopNet stands for dop, the pieces set up by a
    Box3D Configure, which packed_parms go through too. data_parms and net_parms are DOP only. on_solver: sop_joints'.
    Bullet stays a DOP. world_anchor: there is one piece, and the line's first end is the world."""
    pieces = pieces or [
        {"size": (1, 1, 1), "center": (0, 2, 0), "attrs": {"active": 0}},
        {"size": (1, 1, 1), "center": (1, 2, 0), "attrs": {"active": 1}},
    ]
    pa, pb = anchors or (FACE, FACE)
    if kind == "sop" and solver_kind == "box3d":
        if data_parms or net_parms:
            raise SetupError("hanging_pair: data_parms and net_parms have no Solver SOP form")
        pieces = [dict(piece, attrs=dict(piece.get("attrs", {}), **(packed_parms or {}))) for piece in pieces]
        path, names = configured_boxes(name + "_pieces", pieces)
        if joints is None:
            joints = data_name(conrels[0][0])
        ends = [""] + names if world_anchor else names
        line = (ends[0], pa, ends[1], pb, joints) + ((line_attrs,) if line_attrs else ())
        network_path = constraint_lines(name + "_network", [line])
        if network_edit:
            network_path = network_edit(network_path)
        return sop_joints(name, path, network_path, conrels or (), line_attrs, gravity=gravity,
                          on_solver=on_solver), names
    dop = new_dopnet(name)
    path, names = packed_boxes(name + "_pieces", pieces)
    obj = packed_object(dop, "pieces", path, keep_velocity=keep_velocity, **(packed_parms or {}))
    if data_parms and solver_kind == "box3d":
        obj = box3d_data(dop, obj, "data", **data_parms)
    nodes = []
    for i, (type_name, parms) in enumerate(conrels or []):
        node = create(dop, type_name, f"joint{i}")
        for parm, value in parms.items():
            set_parm(node, [parm], value)
        nodes.append(node)
    if joints is None:
        joints = parm_value(nodes[0], ["dataname", "data_name", "DataName"])
    ends = [""] + names if world_anchor else names
    line = (ends[0], pa, ends[1], pb, joints) + ((line_attrs,) if line_attrs else ())
    network_path = constraint_lines(name + "_network", [line])
    if network_edit:
        network_path = network_edit(network_path)
    net = create(dop, "constraintnetwork", "constraint_network")
    net.setInput(0, obj)
    set_parm(net, ["soppath", "constraintsoppath", "geosoppath"], network_path)
    for names_tuple, value in (net_parms or {}).items():
        set_parm(net, list(names_tuple), value)
    if len(nodes) == 1:
        net.setInput(1, nodes[0])
    elif nodes:
        net.setInput(1, merge(dop, nodes, "joints"))
    last = solver_for(solver_kind, dop, net, gravity=gravity)
    finish(dop, last)
    return dop, names


# ---------------------------------------------------------------------------
# Breaking, the broken group, and no leak into earlier cached frames
# ---------------------------------------------------------------------------


def broken_count(sim):
    geo = find_network_geometry(sim)
    if geo is None:
        return None
    grp = geo.findPrimGroup("broken")
    return len(grp.prims()) if grp is not None else 0


def test_breaking():
    """A Breakable weld with a tiny Break Force breaks at once: the piece falls, its line joins the
    `broken` group, and scrubbing back to frame 1 shows it unbroken (no leak into cached frames)."""
    dop, names = hanging_pair("breaking", "Weld", kind=PORTED,
                              conrels=[("box3d_weldconrel", {"breakable": 1, "force_threshold": 1e-3})])
    track = step(dop, 24, lambda sim, f: (packed_positions(sim, "pieces"), broken_count(sim)))
    if track[24][1] is None:
        raise SetupError("could not find the constraint network geometry in the simulation")
    hou.setFrame(1)
    back = broken_count(dop.simulation())
    y = track[24][0][names[1]][1]
    ok = y < 1.5 and track[24][1] == 1 and back == 0
    results = [Result("breaking", Result.PASS if ok else Result.FAIL,
                      f"piece at y={y:.2f} on frame 24 (fell = below 1.5); broken lines: {track[24][1]} on frame 24, "
                      f"{back} after scrubbing back to frame 1 (expected 1 and 0)")]
    if PORTED == "sop":
        hou.setFrame(24)
        dop.simulation()
        left = len(dop.sop.geometry(1).prims())
        set_parm(dop.sop, ["constraint_keepbroken"], 1)
        dop.simulation()
        group = dop.sop.geometry(1).findPrimGroup("broken")
        kept = len(group.prims()) if group is not None else 0
        results.append(Result("breaking", Result.PASS if left == 0 and kept == 1 else Result.FAIL,
                              f"Constraints output on frame 24: {left} lines (expected 0), {kept} in `broken` with "
                              "Export Broken Constraints on (expected 1)"))
    return results


def test_attribute_multiplies():
    """A float primitive attribute multiplies the node's value: Break Force 1e9 on the node times
    force_threshold 1e-12 on the line breaks the joint, while the node's 1e9 alone holds it (Break Torque is out of
    reach in both, as its default breaks the hanging weld by itself)."""
    ys = {}
    for kind, attrs in (("alone", None), ("times", {"force_threshold": 1e-12})):
        dop, names = hanging_pair("multiply_" + kind, "Weld", line_attrs=attrs, kind=PORTED,
                                  conrels=[("box3d_weldconrel", {"breakable": 1, "force_threshold": 1e9,
                                                                 "torque_threshold": 1e12})])
        ys[kind] = step(dop, 24, lambda sim, f: packed_positions(sim, "pieces"))[24][names[1]][1]
    ok = ys["alone"] > 1.5 and ys["times"] < 1.5
    return [Result("attribute_multiplies", Result.PASS if ok else Result.FAIL,
                   f"piece at y={ys['alone']:.2f} with the node's 1e9 alone (expected held) and y={ys['times']:.2f} "
                   f"with 1e-12 on the line (expected fell: 1e9 x 1e-12 used as the break force)")]


def test_unset_attributes():
    """A line attribute at "not set" (Box3D Constraint Properties writes it on lines it does not edit: a float at
    -3.4028235e38) keeps the node's value instead of multiplying it. A Breakable weld with Break Force 1e-3 (Break
    Torque out of reach) still breaks with force_threshold unset, and the other way round with torque_threshold. Controls:
    with both out of reach and nothing on the line the weld holds, and a real factor 1e-12 on a Break Force of 1e9 breaks it."""
    unset = -3.4028235e38
    far = 1e12
    rows, ok = [], True
    for label, node, attrs, falls in (
            ("both out of reach", {"force_threshold": far, "torque_threshold": far}, None, False),
            ("force_threshold 1e-12 on 1e9", {"force_threshold": 1e9, "torque_threshold": far},
             {"force_threshold": 1e-12}, True),
            ("force_threshold unset on 1e-3", {"force_threshold": 1e-3, "torque_threshold": far},
             {"force_threshold": unset}, True),
            ("torque_threshold unset on 1e-3", {"force_threshold": far, "torque_threshold": 1e-3},
             {"torque_threshold": unset}, True)):
        dop, names = hanging_pair("unset_" + label.replace(" ", "_"), "Weld", line_attrs=attrs, kind=PORTED,
                                  conrels=[("box3d_weldconrel", dict(node, breakable=1))])
        y = step(dop, 24, lambda sim, f: packed_positions(sim, "pieces"))[24][names[1]][1]
        good = (y < 1.5) == falls
        ok = ok and good
        rows.append(f"{label}: y={y:.2f} ({'fell' if y < 1.5 else 'held'}, expected {'fell' if falls else 'held'})")
    return [Result("unset_attributes", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def test_next_constraint():
    """A breaking weld with next_constraint_name = spherical becomes a ball joint at the same
    place: the piece swings but stays 0.5 from the anchor, and the line's constraint_name changes."""
    dop, names = hanging_pair(
        "next_constraint", "Weld", line_attrs={"next_constraint_name": "Spherical"}, kind=PORTED,
        conrels=[("box3d_weldconrel", {"breakable": 1, "force_threshold": 1e-3}), ("box3d_sphericalconrel", {})])

    def sample(sim, f):
        geo = find_network_geometry(sim)
        prim = geo.prims()[0] if geo is not None and geo.prims() else None
        attrs = {}
        if prim is not None:
            for a in ("constraint_name", "next_constraint_name"):
                if geo.findPrimAttrib(a) is not None:
                    attrs[a] = prim.attribValue(a)
        return packed_positions(sim, "pieces"), attrs

    track = step(dop, 36, sample)
    pos = track[36][0][names[1]]
    dist = (pos - hou.Vector3(FACE)).length()
    attrs = track[36][1]
    ok = pos[1] < 1.9 and close(dist, 0.5, 0.05) and attrs.get("constraint_name") == "Spherical" \
        and not attrs.get("next_constraint_name")
    return [Result("next_constraint", Result.PASS if ok else Result.FAIL,
                   f"piece at y={pos[1]:.2f} (swung = below 1.9), {dist:.3f} from the anchor (expected 0.5); "
                   f"line attributes on frame 36: {attrs}")]


def test_next_settings():
    """A breaking weld that switches to a spherical joint also takes its next settings: next_enable_cone_limit 1 and
    next_cone_angle 0.25 become enable_cone_limit and cone_angle on the line and are cleared (not set again), so the
    ball joint is made with them."""
    dop, _ = hanging_pair(
        "next_settings", "Weld", kind=PORTED,
        line_attrs={"next_constraint_name": "Spherical", "next_enable_cone_limit": 1, "next_cone_angle": 0.25},
        conrels=[("box3d_weldconrel", {"breakable": 1, "force_threshold": 1e-3}), ("box3d_sphericalconrel", {})])

    def sample(sim, f):
        geo = find_network_geometry(sim)
        prim = geo.prims()[0] if geo is not None and geo.prims() else None
        attrs = {}
        if prim is not None:
            for a in ("constraint_name", "enable_cone_limit", "cone_angle", "next_enable_cone_limit",
                      "next_cone_angle"):
                if geo.findPrimAttrib(a) is not None:
                    attrs[a] = prim.attribValue(a)
        return attrs

    attrs = step(dop, 36, sample)[36]
    ok = (attrs.get("constraint_name") == "Spherical" and attrs.get("enable_cone_limit") == 1
          and close(attrs.get("cone_angle", -1.0), 0.25, 1e-4) and attrs.get("next_enable_cone_limit", 0) < 0
          and attrs.get("next_cone_angle", 0.0) <= -3.0e38)
    return [Result("next_settings", Result.PASS if ok else Result.FAIL,
                   f"line attributes on frame 36: {attrs} (expected spherical, enable_cone_limit 1, cone_angle 0.25 and "
                   f"the next ones cleared)")]


def test_feedback():
    """The solver writes force, torque, distance and angle onto a holding weld's line."""
    dop, _ = hanging_pair("feedback", "Weld", conrels=[("box3d_weldconrel", {})], kind=PORTED,
                          packed_parms={"computemass": 0, "mass": 1.0})

    def sample(sim, f):
        geo = find_network_geometry(sim)
        if geo is None or not geo.prims():
            return None
        prim = geo.prims()[0]
        return {a: (prim.attribValue(a) if geo.findPrimAttrib(a) is not None else None)
                for a in ("force", "torque", "distance", "angle")}

    vals = step(dop, 24, sample)[24]
    if vals is None:
        raise SetupError("could not find the constraint network geometry in the simulation")
    missing = [a for a, v in vals.items() if v is None]
    if missing:
        return [Result("feedback", Result.FAIL, f"line attributes on frame 24: {vals}; missing {missing}")]
    # A 1 kg piece hanging off the weld: the joint carries its weight (m g) and holds (distance ~0).
    force, dist = abs(vals["force"]), abs(vals["distance"])
    ok = close(force, 9.80665, 0.25 * 9.80665) and dist < 0.01
    return [Result("feedback", Result.PASS if ok else Result.FAIL,
                   f"line attributes on frame 24: {vals} (expected force about 9.8 N for 1 kg, distance near 0)")]


def test_feedback_many():
    """Feedback and live anchors on a network of 400 Hard lines (many joints are written in parallel): 400 boxes
    hanging each from a fixed one carry the same weight, so every line's `force` is within 2% of the others', its
    `distance` is near 0 and every point has a current_orient (not the unwritten 0 0 0 0)."""
    from bench_scenes import SCENARIOS

    scenario = SCENARIOS["joints"]
    kind = "box3dsop" if PORTED == "sop" else "box3d"
    scene = scenario.build(kind, dict(scenario.defaults, type="weld", layout="pairs", n=800, frames=30))
    prims = []

    def sample(sim, f):
        nonlocal prims
        geo = find_network_geometry(sim)
        if geo is None or f != 30:
            return None
        prims = [(pr.attribValue("force"), pr.attribValue("distance")) for pr in geo.prims()]
        unwritten = sum(1 for pt in geo.points() if pt.attribValue("current_orient") == (0.0, 0.0, 0.0, 0.0))
        return unwritten

    net = SopNet(scene.sop) if PORTED == "sop" else scene.dop
    unwritten = step(net, 30, sample)[30]
    if not prims:
        raise SetupError("could not find the constraint network geometry in the simulation")
    forces = [f for f, _ in prims]
    mean = sum(forces) / len(forces)
    ok = (len(prims) == 400 and mean > 100.0 and max(forces) - min(forces) < 0.02 * mean
          and max(abs(d) for _, d in prims) < 0.01 and unwritten == 0)
    return [Result("feedback_many", Result.PASS if ok else Result.FAIL,
                   f"{len(prims)} lines (expected 400): force {min(forces):.1f} to {max(forces):.1f} N (mean {mean:.1f}, "
                   f"expected all within 2%), largest distance {max(abs(d) for _, d in prims):.4f} (expected under 0.01), "
                   f"{unwritten} points without current_orient (expected 0)")]


def test_anchor_id():
    """anchor_id on a whole object: a Weld between a world anchor at (0, 4, 0) and point 0 (or vertex 0) of an RBD
    Object box, whose anchor's own P is far away (50, 50, 50), pulls that point of the box to the world anchor, so
    the box ends at (0, 4, 0) minus the point's offset from the box's centre. Without anchor_id the weld would go
    to P instead."""
    results = []
    box_path = box_sop("anchor_id_box", (0, 3, 0))
    box_geo = hou.node(box_path).geometry()
    for label, kind_attrs, vertex in (("point 0", None, False), ("vertex 0", "vertex", True)):
        dop = new_dopnet(f"anchor_id_{label.split()[0]}")
        obj = rbd_object(dop, "box", box_path)
        node = create(dop, "box3d_weldconrel", "joint0")
        network_path = constraint_lines(f"anchor_id_{label.split()[0]}_network",
                                        [("", (0, 4, 0), "box", (50, 50, 50), parm_value(node, ["dataname", "data_name"]))])
        net_geo = hou.node(network_path).parent()
        wr = create(net_geo, "attribwrangle", "anchor_ids")
        wr.setInput(0, hou.node(network_path))
        set_parm(wr, ["class"], 0)
        code = 'if (!haspointattrib(0, "anchor_id")) addpointattrib(0, "anchor_id", -1);\nsetpointattrib(0, "anchor_id", 1, 0);'
        if kind_attrs:
            code += ' addpointattrib(0, "anchor_type", "");\n setpointattrib(0, "anchor_type", 1, "vertex");'
        set_parm(wr, ["snippet"], code)
        display(wr)
        net = create(dop, "constraintnetwork", "constraint_network")
        net.setInput(0, obj)
        set_parm(net, ["soppath", "constraintsoppath", "geosoppath"], wr.path())
        net.setInput(1, node)
        finish(dop, box3d_solver(dop, net, gravity=(0, 0, 0)))
        point = box_geo.iterPoints()[0].position() if not vertex else \
            box_geo.prim(0).vertex(0).point().position()
        want = hou.Vector3(0, 4, 0) - (point - hou.Vector3(0, 3, 0))
        track = step(dop, 48, lambda sim, f: centroid(whole_object_points(sim, "box")))
        got = track[48]
        results.append(Result("anchor_id", Result.PASS if (got - want).length() < 0.1 else Result.FAIL,
                              f"Weld to {label}: box centre ends at {tuple(round(c, 2) for c in got)} "
                              f"(expected {tuple(round(c, 2) for c in want)}; its anchor's P was (50, 50, 50))"))
    return results


def sidefx_compare(kind, conrel_type, line_attrs, spin=None, anchors=None, conrel_parms=None, box3d_on="dop",
                   on_solver=False):
    """A piece 2 below a fixed one, held by a SideFX constraint with anchors at the centroids,
    in Box3D and in Bullet. Returns {solver: (centroid distance, rotation angle in degrees)}
    after 2 s. spin: initial w (rad/s) of the hanging piece. anchors: (fixed, hanging) anchor
    positions (default: the centroids). conrel_parms: the relationship node's parameters.
    box3d_on, on_solver: hanging_pair's kind and on_solver."""
    from b3dtest import packed_transform
    out = {}
    for solver_kind in ("box3d", "bullet"):
        hang = {"active": 1, "w": tuple(spin)} if spin else {"active": 1}
        fixed = {"active": 0, "w": (0.0, 0.0, 0.0)} if spin else {"active": 0}
        pieces = [{"size": (1, 1, 1), "center": (0, 4, 0), "attrs": fixed},
                  {"size": (1, 1, 1), "center": (0.5, 2, 0), "attrs": hang}]
        dop, names = hanging_pair(f"{kind}_{solver_kind}{'_spin' if spin else ''}", None, line_attrs=line_attrs,
                                  conrels=[(conrel_type, conrel_parms or {})], solver_kind=solver_kind,
                                  pieces=pieces, kind=box3d_on, on_solver=on_solver,
                                  anchors=anchors or ((0, 4, 0), (0.5, 2, 0)), keep_velocity=bool(spin))

        def sample(sim, f):
            return packed_positions(sim, "pieces"), packed_transform(sim, "pieces", names[1])

        track = step(dop, 48, sample)
        r = track[48][1]
        trace = r[0][0] + r[1][1] + r[2][2]
        angle = math.degrees(math.acos(max(-1.0, min(1.0, (trace - 1) / 2))))
        out[solver_kind] = ((track[48][0][names[1]] - track[48][0][names[0]]).length(), angle)
    return out


def test_sidefx_hard():
    """SideFX Hard constraint (constraint_type position, no restlength) compared with Bullet: the
    distance it holds between a fixed piece and one hanging about 2.06 below it."""
    d = sidefx_compare("hard", "hardconrel", {"constraint_type": "position"}, box3d_on=PORTED)
    ok = close(d["box3d"][0], d["bullet"][0], 0.1)
    return [Result("sidefx_hard", Result.PASS if ok else Result.FAIL,
                   f"held distance after 2 s: Box3D {d['box3d'][0]:.3f}, Bullet {d['bullet'][0]:.3f} (start 2.06)")]


def test_sidefx_hard_all():
    """SideFX Hard constraint with constraint_type 'all', compared with Bullet: does Bullet's 'all'
    also use the rest length (1 by default), or hold the starting offset like Box3D's (2.06)?"""
    d = sidefx_compare("hard_all", "hardconrel", {"constraint_type": "all"}, box3d_on=PORTED)
    ok = close(d["box3d"][0], d["bullet"][0], 0.1)
    return [Result("sidefx_hard_all", Result.PASS if ok else Result.FAIL,
                   f"held distance after 2 s: Box3D {d['box3d'][0]:.3f}, Bullet {d['bullet'][0]:.3f} (start 2.06; "
                   "1.0 = the default rest length)")]


def spring_mass_run(change):
    """A 1 kg piece hanging 1 below a fixed one by a SideFX Spring (Hooke's constant 200, damping 60, rest
    length 0, no collision between the two), anchors at the centres, in Box3D. With `change` its mass
    becomes 4 kg on frame 13 (a SOP Solver writes `mass`). Returns its height after 5 s."""
    pieces = [{"size": (1, 1, 1), "center": (0, 4, 0), "attrs": {"active": 0}},
              {"size": (1, 1, 1), "center": (0, 3, 0), "attrs": {"active": 1}}]
    dop, names = hanging_pair(
        f"spring_mass_{int(change)}", None, pieces=pieces, anchors=((0, 4, 0), (0, 3, 0)), kind=PORTED,
        line_attrs={"constraint_type": "position"}, packed_parms={"computemass": 0, "mass": 1.0},
        conrels=[("springconrel", {"strength": 200.0, "damping": 60.0, "restlength": 0.0, "disablecollisions": 1})])
    if change:
        edit_each_step(dop, f'if (@Frame > 12 && s@name == "{names[1]}") f@mass = 4.0;')
    return step(dop, 120, lambda sim, f: packed_positions(sim, "pieces")[names[1]][1] if f == 120 else None)[120]


def test_sidefx_spring_mass():
    """A SideFX Spring's stiffness is Hooke's constant, so it must not change when a piece's mass does (Box3D's
    own springs are set by frequency: the wrapper recomputes it from the masses). A 1 kg piece hangs from
    a spring of constant 200 and sits mg/k = 0.049 below the spring's end; when its mass becomes 4 kg it
    settles 4 x as far (0.196). With a frequency left at the 1 kg value it would not move."""
    g, k = 9.81, 200.0
    still = spring_mass_run(False)
    heavier = spring_mass_run(True)
    want_still, want_heavier = 4.0 - 1.0 * g / k, 4.0 - 4.0 * g / k
    ok = close(still, want_still, 0.03) and close(heavier, want_heavier, 0.03)
    return [Result("sidefx_spring_mass", Result.PASS if ok else Result.FAIL,
                   f"hanging piece at y {still:.3f} with 1 kg (expected {want_still:.3f}), {heavier:.3f} after its "
                   f"mass becomes 4 kg (expected {want_heavier:.3f}; {still:.3f} means the spring kept its 1 kg "
                   "frequency)")]


# ---------------------------------------------------------------------------
# Whole objects (RBD Object)
# ---------------------------------------------------------------------------


def test_rbd_first_frames():
    """An RBD Object whose geometry sits away from the origin, with no gravity or velocity, does not
    drift or jump on its first frames (position write-back convention)."""
    dop = new_dopnet("rbd_drift")
    obj = rbd_object(dop, "box", box_sop("rbd_drift_box", (3, 2, -1)))
    finish(dop, box3d_solver(dop, obj, gravity=(0, 0, 0)))
    track = step(dop, 12, lambda sim, f: centroid(whole_object_points(sim, "box")))
    drift = max((track[f] - hou.Vector3(3, 2, -1)).length() for f in track)
    return [Result("rbd_first_frames", Result.PASS if drift < 1e-4 else Result.FAIL,
                   f"largest distance from its start over 12 frames: {drift:.2e}")]


def test_rbd_initial_motion():
    """An RBD Object's initial velocity (1, 0, 0) and angular velocity (0, 90, 0) apply: after 1 s it
    moved 1 in x and turned 90 degrees about y (if the angular velocity is in degrees per second)."""
    dop = new_dopnet("rbd_motion")
    obj = rbd_object(dop, "box", box_sop("rbd_motion_box", (0, 0, 0), size=(2, 0.5, 0.5)),
                     vel=(1, 0, 0), angvel=(0, 90, 0))
    finish(dop, box3d_solver(dop, obj, gravity=(0, 0, 0)))

    def sample(sim, f):
        o = sim.findObject("box")
        return centroid(whole_object_points(sim, "box")), o.transform()

    track = step(dop, 25, sample)
    c, m = track[25]
    angle = math.degrees(math.atan2(-m.at(0, 2), m.at(0, 0)))
    ok_v = close(c[0], 1.0, 0.03)
    results = [Result("rbd_initial_motion", Result.PASS if ok_v else Result.FAIL,
                      f"moved {c[0]:.3f} in x after 1 s (expected 1.0)")]
    results.append(Result("rbd_initial_motion", Result.PASS if close(angle, 90.0, 3.0) else Result.FAIL,
                          f"turned {angle:.1f} degrees about y (expected 90 for 90 deg/s)"))
    return results


def test_rbd_object_transform():
    """Use Object Transform on an RBD Object whose geo object is scaled 2x: the unit box behaves
    as a 2-unit box (rests 2 tall)."""
    geo = new_geo("scaled_box")
    box = create(geo, "box")
    display(box)
    set_parm(geo, ["s"], (2, 2, 2))
    set_parm(geo, ["t"], (0, 3, 0))
    dop = new_dopnet("rbd_scaled")
    obj = rbd_object(dop, "box", box.path())
    set_parm(obj, ["usetransform"], 1)
    ground_path, _ = packed_boxes("rbd_scaled_ground", [GROUND])
    finish(dop, box3d_solver(dop, merge(dop, [packed_object(dop, "ground", ground_path), obj])))
    track = step(dop, 144, lambda sim, f: whole_object_points(sim, "box"))
    pts = track[144]
    lo, hi = min(p[1] for p in pts), max(p[1] for p in pts)
    speed = max((a - b).length() for a, b in zip(track[144], track[143])) * hou.fps()
    ok = close(lo, 0.0, 0.03) and close(hi, 2.0, 0.05)
    return [Result("rbd_object_transform", Result.PASS if ok else Result.FAIL,
                   f"after 6 s spans y {lo:.3f} to {hi:.3f} (expected 0 to 2; 2.06 would be a 2-unit box tilted "
                   f"about 2 deg), fastest point moving {speed:.3f}/s")]


def test_other_rbd_objects():
    """RBD Point Object and RBD Fractured Object simulate with the Box3D Solver (their objects
    fall)."""
    results = []
    for type_name, label in (("rbdpointobject", "RBD Point Object"), ("rbdfracturedobject", "RBD Fractured Object")):
        dop = new_dopnet(type_name)
        if type_name == "rbdpointobject":
            build = four_points_at_height
        else:
            def build(geo):
                a = create(geo, "box")
                b = create(geo, "box")
                xb = create(geo, "xform")
                xb.setInput(0, b)
                set_parm(xb, ["t"], (2, 0, 0))
                m = create(geo, "merge")
                m.setInput(0, a)
                m.setInput(1, xb)
                xf = create(geo, "xform")
                xf.setInput(0, m)
                set_parm(xf, ["t"], (0, 3, 0))
                wr = create(geo, "attribwrangle")
                wr.setInput(0, xf)
                set_parm(wr, ["class"], 1)
                set_parm(wr, ["snippet"], 's@name = "piece" + itoa(@primnum / 6);')
                return wr
        try:
            obj = create(dop, type_name, "objects")
        except SetupError as e:
            results.append(Result("other_rbd_objects", Result.INFO, f"{label}: not available ({e})"))
            continue
        set_parm(obj, ["soppath"], single_object_geo(type_name + "_geo", build))
        if type_name == "rbdpointobject":
            # Each point instances this geometry (else its objects have none to collide with).
            # Geometry Path is ignored while the menu beside it (usegeo) is 0, Use Point Value.
            set_parm(obj, ["usegeo"], 1)
            set_parm(obj, ["geopath", "instancepath", "geometrypath", "instance"],
                     single_object_geo("point_instance_box", lambda geo: create(geo, "box")))
        finish(dop, box3d_solver(dop, obj))

        def heights(sim, f):
            out = []
            for o in sim.objects():
                xform = o.transform()
                geo = o.geometry()
                pts = geo.points() if geo is not None else []
                if pts:
                    out.append(min((p.position() * xform)[1] for p in pts))
            return out

        track = step(dop, 24, heights)
        n = len(track[24])
        if type_name == "rbdpointobject" and n == 0:
            sim = dop.simulation()
            objs = sim.objects()
            kinds = sorted({k for o in objs for k in o.subData().keys()})
            # Every non-empty string parameter, to see which one RBD Point Object reads its points from.
            strings = {}
            for p in obj.parms():
                try:
                    if p.parmTemplate().type() == hou.parmTemplateType.String and p.evalAsString():
                        strings[p.name()] = p.evalAsString()
                except hou.Error:
                    pass
            # Errors and warnings on the node and anything inside it (it is a digital asset).
            problems = []
            for n in [obj] + list(obj.allSubChildren()):
                try:
                    for m in list(n.errors()) + list(n.warnings()):
                        problems.append(f"{n.name()}: {m.strip()[:150]}")
                except hou.Error:
                    pass
            results.append(Result("other_rbd_objects", Result.INFO,
                                  f"{label}: {len(objs)} object(s) in the simulation, none with geometry; their data: "
                                  f"{kinds}. Its string parameters: {strings}. Node errors / warnings: "
                                  f"{problems[:4] or 'none'}"))
            continue
        fell = n > 0 and len(track[1]) == n and all(b < a - 0.5 for a, b in zip(track[1], track[24]))
        results.append(Result("other_rbd_objects", Result.PASS if fell else Result.FAIL,
                              f"{label}: {n} object(s) with geometry; lowest points {[round(y, 2) for y in track[1]]} "
                              f"on frame 1, {[round(y, 2) for y in track[24]]} on frame 24"))
    return results


def test_rbd_object_active():
    """An RBD Object with Create Active Object off (SolverParms ActiveValue) is a static body: it
    stays where it is, while the same object with it on falls. No Box3D Data on either."""
    results = []
    heights = {}
    for label, active in (("active", 1), ("inactive", 0)):
        dop = new_dopnet(f"rbd_{label}")
        obj = rbd_object(dop, "box", box_sop(f"rbd_{label}_box", (0, 3, 0)))
        set_parm(obj, ["active"], active)  # Create Active Object
        finish(dop, box3d_solver(dop, obj))
        track = step(dop, 24, lambda sim, f: centroid(whole_object_points(sim, "box"))[1])
        heights[label] = track[24]
    ok = close(heights["inactive"], 3.0, 0.01) and heights["active"] < 2.5
    results.append(Result("rbd_object_active", Result.PASS if ok else Result.FAIL,
                          f"after 1 s the box is at y {heights['active']:.3f} with Create Active Object on "
                          f"(falls) and {heights['inactive']:.3f} off (expected 3.0)"))
    return results


def test_rbd_object_kinematic_pushes():
    """An RBD Object with a Kinematic Box3D Data and its Position animated (a Position DOP at Set Always, 2 m/s
    along x) drives as a kinematic body: it carries a dynamic box in front of it at the same speed (gravity and
    Bounce off), the box staying about 1 m ahead of it and moving at about 2 m/s, with no solver message."""
    dop = new_dopnet("rbd_kinematic_pushes")
    pusher = rbd_object(dop, "pusher", box_sop("rbd_kinematic_pusher", (0, 0, 0)))
    data = box3d_data(dop, pusher, "pusher_data", bodytype=1, bounce=0.0)
    mover = create(dop, "position", "mover")
    mover.setInput(0, data)
    set_menu_token(mover, ["parmop_t"], "always")
    mover.parm("tx").setExpression("($FF-1)/$FPS*2")
    box = rbd_object(dop, "box", box_sop("rbd_kinematic_box", (1.2, 0, 0)))
    set_parm(box, ["bounce"], 0.0)
    solver = box3d_solver(dop, merge(dop, [mover, box]), gravity=(0, 0, 0))
    finish(dop, solver)

    def sample(sim, f):
        return (centroid(whole_object_points(sim, "pusher"))[0], centroid(whole_object_points(sim, "box"))[0])

    track = step(dop, 25, sample)
    (px, bx), (_, bx_prev) = track[25], track[24]
    speed = (bx - bx_prev) * hou.fps()
    msgs = node_messages(solver)
    ok = close(px, 2.0, 0.05) and close(bx - px, 1.0, 0.1) and close(speed, 2.0, 0.3) and not msgs
    return [Result("rbd_object_kinematic_pushes", Result.PASS if ok else Result.FAIL,
                   f"after 1 s the kinematic pusher is at x {px:.2f} (expected 2.0) and the box {bx - px:.2f} ahead of it "
                   f"(expected 1.0), moving at {speed:.2f} m/s (expected 2.0); messages {msgs or 'none'}")]


def test_rbd_object_moved_at_rest():
    """An RBD Object resting on the ground (its scans skipped, nothing having changed) is lifted on frame 60 alone
    by a Position DOP (Set Always, active only then): its Position data is no longer the one the solver wrote, so
    the body is moved up 3 m there, and it falls back by frame 96, with no solver message."""
    dop = new_dopnet("rbd_moved_at_rest")
    box = rbd_object(dop, "box", box_sop("rbd_moved_at_rest_box", (0, 0.5, 0)))
    mover = create(dop, "position", "mover")
    mover.setInput(0, box)
    set_menu_token(mover, ["parmop_t"], "always")
    set_parm(mover, ["t"], (0, 3, 0))
    mover.parm("activation").setExpression("$F==60")
    ground_path, _ = packed_boxes("rbd_moved_at_rest_ground", [GROUND])
    solver = box3d_solver(dop, merge(dop, [packed_object(dop, "ground", ground_path), mover]))
    finish(dop, solver)
    track = step(dop, 96, lambda sim, f: centroid(whole_object_points(sim, "box"))[1])
    msgs = node_messages(solver)
    rest, lifted, back = track[59], track[60], track[96]
    ok = close(rest, 0.5, 0.02) and lifted > 2.9 and close(back, 0.5, 0.02) and not msgs
    return [Result("rbd_object_moved_at_rest", Result.PASS if ok else Result.FAIL,
                   f"centre y {rest:.3f} on frame 59 (expected 0.5, resting), {lifted:.3f} on frame 60 (expected "
                   f"above 2.9, lifted), {back:.3f} on frame 96 (expected 0.5, landed again); messages "
                   f"{msgs or 'none'}")]


def _inertia_node(dop, upstream, name):
    """The RBD Object has no inertia parameters: they belong to the RBD State data. Looks for a
    DOP node type that has computeinertialtensortype (tried on a throw-away node, so the search
    does not guess a name), wires the first match after `upstream` and returns (node, tried).
    Returns (None, tried) when no node type has it."""
    tried = []
    cat = hou.dopNodeTypeCategory()
    names = sorted(n for n in cat.nodeTypes() if any(k in n.lower() for k in ("rbd", "state", "inertia", "motion")))
    for type_name in names:
        probe = None
        try:
            probe = dop.createNode(type_name, f"probe_{type_name}"[:40])
            if probe.parm("computeinertialtensortype") is not None:
                probe.destroy()
                node = dop.createNode(type_name, name)
                node.setInput(0, upstream)
                return node, tried
            tried.append(type_name)
        except hou.Error:
            tried.append(f"{type_name} (cannot create)")
        finally:
            if probe is not None:
                try:
                    probe.destroy()
                except hou.Error:
                    pass
    return None, tried


def _disc_sop(name):
    """A SOP object holding a flat 12-sided disc (radius 0.5, height 0.2, centre at y 0.1)."""

    def build(geo):
        tube = create(geo, "tube")
        # The default Primitive Type is Primitive: one quadric primitive on one point, which has
        # no extent as far as the points go (mass 8e-6, a bounding box of 0)
        set_menu_token(tube, ["type"], "poly")
        set_parm(tube, ["rad"], (0.5, 0.5))
        set_parm(tube, ["height"], 0.2)
        set_parm(tube, ["cap"], 1)
        xf = create(geo, "xform")
        xf.setInput(0, tube)
        set_parm(xf, ["t"], (0, 0.1, 0))
        return xf

    return single_object_geo(name, build)


def _position_options(sim_object, key):
    """The options of the object's Position data whose name contains `key`, for a failure message."""
    try:
        data = sim_object.findSubData("Position")
        opts = data.options()
        return {n: opts.field(n) for n in opts.fieldNames() if key in n.lower()}
    except Exception as e:  # diagnostics only
        return f"could not read: {e}"


def test_rbd_object_inertia_type():
    """An RBD Object's RBD State has Compute Inertial Tensor (computeinertialtensor) and a type
    menu, Use Volume / Use Bounding Box (computeinertialtensortype). A flat disc spinning about
    its axis on the ground is slowed by friction in proportion to its inertia: the bounding box
    of the disc (1 x 0.2 x 1) is a solid box with a third more inertia than the disc itself, so
    with Use Bounding Box it turns about a third further before friction stops it. The RBD Object
    node has no such parameters, so they are set on the node that has computeinertialtensortype
    (found by _inertia_node). Also checks that Compute Inertial Tensor off keeps the volume
    inertia. The solver's Bounding Box Inertia is off here (it would give the disc a box's inertia in each case)."""
    results = []
    turned = {}
    seen = {}
    cases = (("volume", "sdf", 1), ("bounds", "bbox", 1), ("bounds_but_off", "bbox", 0))  # Use Volume, Use Bounding Box
    for label, token, compute in cases:
        dop = new_dopnet(f"rbd_inertia_{label}")
        obj = rbd_object(dop, "disc", _disc_sop(f"rbd_inertia_{label}_disc"), angvel=(0, 573, 0))
        holder = obj if obj.parm("computeinertialtensortype") is not None else None
        if holder is None:
            holder, tried = _inertia_node(dop, obj, "inertia_state")
        if holder is None:
            results.append(Result("rbd_object_inertia_type", Result.INFO,
                                  f"no node type has computeinertialtensortype; tried: {tried}"))
            return results
        set_menu_token(holder, ["computeinertialtensortype"], token)
        set_parm(holder, ["computeinertialtensor"], compute)
        # The object already has its RBD State: only Set Always changes it.
        for name in ("parmop_computeinertialtensortype", "parmop_computeinertialtensor"):
            set_menu_token(holder, [name], "always")
        solver = box3d_solver(dop, merge(dop, [ground_object(dop), holder]))
        set_parm(solver, ["boundsinertia"], 0)  # the solver's own box inertia would hide the difference
        finish(dop, solver)

        def sample(sim, f):
            node = sim.findObject("disc")
            if f == 1:
                seen[label] = _position_options(node, "inertial")
            m = node.transform()
            return math.degrees(math.atan2(-m.at(0, 2), m.at(0, 0)))

        turned[label] = abs(step(dop, 37, sample)[37])
    vol, box, off = turned["volume"], turned["bounds"], turned["bounds_but_off"]
    ok = vol > 20.0 and box > 1.15 * vol and close(off, vol, 0.1 * vol)
    results.append(Result("rbd_object_inertia_type", Result.PASS if ok else Result.FAIL,
                          f"the disc turned {vol:.1f} degrees with Use Volume, {box:.1f} with Use Bounding Box "
                          f"(expected about a third more) and {off:.1f} with Use Bounding Box but Compute Inertial "
                          f"Tensor off (expected the same as Use Volume)"
                          + ("" if ok else f". Inertia options on the object's Position data on frame 1: {seen}. "
                             "If Use Bounding Box shows a different value than Use Volume but the result is the "
                             "same, rebuild the plugin (build.bat) or the solver is not reading it")))
    return results


def _drag_spin_loss(kind, label, token, compute, frames=30, bounds=True):
    """How much of its spin a flat disc RBD Object (10 rad/s about its axis, no gravity, no ground) has lost after `frames`
    frames under a Drag force on its angular velocity (Scale Torque 1, Ignore Mass), on the Box3D Solver ("box3d") or the
    RBD Bullet Solver ("bullet") with RBD State's Compute Inertial Tensor `compute` and its type `token`: the torque is
    the same, so the loss goes with the inverse of the inertia the solver gives the disc (rad/s). `bounds`: the Box3D
    Solver's Bounding Box Inertia."""
    name = f"rbd_inertia_bullet_{label}_{kind}"
    dop = new_dopnet(name)
    obj = rbd_object(dop, "disc", _disc_sop(f"{name}_disc"), angvel=(0, 573, 0))
    set_parm(obj, ["bounce"], 0.0)
    holder = obj if obj.parm("computeinertialtensortype") is not None else _inertia_node(dop, obj, "inertia_state")[0]
    if holder is None:
        return None
    set_menu_token(holder, ["computeinertialtensortype"], token)
    set_parm(holder, ["computeinertialtensor"], compute)
    for parm in ("parmop_computeinertialtensortype", "parmop_computeinertialtensor"):
        set_menu_token(holder, [parm], "always")
    drag = create(dop, "drag", "drag")
    drag.setInput(0, holder)
    set_parm(drag, ["torquescale"], 1.0)
    set_parm(drag, ["ignoremass"], 1)
    if kind == "box3d":
        last = box3d_solver(dop, drag, gravity=(0, 0, 0))
        set_parm(last, ["boundsinertia"], int(bounds))
    else:
        last = create(dop, "bulletrbdsolver", "bullet_solver")
        last.setInput(0, drag)
    finish(dop, last)

    def angle(sim, f):
        m = sim.findObject("disc").transform()
        return math.atan2(-m.at(0, 2), m.at(0, 0))

    track = step(dop, frames, angle)
    turn = (track[frames] - track[frames - 1] + math.pi) % (2 * math.pi) - math.pi
    return 10.0 - abs(turn) * hou.fps()


def test_rbd_object_inertia_bullet():
    """RBD State's Compute Inertial Tensor and its type, and the solver's Bounding Box Inertia, against the RBD Bullet
    Solver: a flat disc RBD Object spinning freely loses spin under an angular Drag force in proportion to the inverse of
    the inertia the solver gives it. Bullet loses the same with Compute Inertial Tensor on (Use Volume or Use Bounding
    Box) and off, so it does not read either; Box3D's off run is the same as its Use Volume one. Bullet gives the disc the
    inertia of the box over it plus its margin, as it does a hull: with Bounding Box Inertia on (whole
    objects too) the loss is within 15% of Bullet's, and with it off Box3D's own, smaller inertia loses over 40% more.
    PASS when Bullet's four runs agree within 1%, Box3D's off run matches its Use Volume one and those two bounds hold."""
    cases = (("volume", "sdf", 1), ("volume_off", "sdf", 0), ("bounds", "bbox", 1), ("bounds_off", "bbox", 0))
    loss = {kind: {label: _drag_spin_loss(kind, label, token, compute) for label, token, compute in cases}
            for kind in ("bullet", "box3d")}
    plain = _drag_spin_loss("box3d", "plain", "sdf", 1, bounds=False)
    if plain is None or any(v is None for kind in loss.values() for v in kind.values()):
        return [Result("rbd_object_inertia_bullet", Result.INFO, "no node type has computeinertialtensortype")]
    bullet, ours = loss["bullet"], loss["box3d"]
    base = bullet["volume"]
    same_bullet = base > 0 and all(abs(v - base) <= 0.01 * base for v in bullet.values())
    same_off = abs(ours["volume_off"] - ours["volume"]) <= 0.01 * ours["volume"] and abs(
        ours["bounds_off"] - ours["volume"]) <= 0.01 * ours["volume"]
    near = abs(ours["volume"] - base) <= 0.15 * base
    apart = plain > 1.4 * base
    ok = same_bullet and same_off and near and apart
    return [Result("rbd_object_inertia_bullet", Result.PASS if ok else Result.FAIL,
                   "spin lost in rad/s (of 10) after 1.25 s: " + ", ".join(
                       f"{kind} {label} {v:.3f}" for kind in loss for label, v in loss[kind].items())
                   + f", Box3D with Bounding Box Inertia off {plain:.3f} (expected Bullet's four alike, Box3D's two off runs "
                   "the same as its Use Volume one, that one within 15% of Bullet's and the one with the toggle off over "
                   "1.4 times Bullet's)"),
            Result("rbd_object_inertia_bullet", Result.INFO,
                   f"inertia of the disc relative to Box3D's with Bounding Box Inertia on (loss ratio): Bullet "
                   f"{ours['volume'] / base:.2f}, Box3D's own computed {ours['volume'] / plain:.2f}, Box3D Use Bounding "
                   f"Box {ours['volume'] / ours['bounds']:.2f}")]


def test_data_change_midsim():
    """Changing Box3D Data's Friction mid-simulation (its parmop_friction menu at Set Always)
    updates an existing body: an RBD Object box sliding with friction 0 stops once friction
    becomes 1 at frame 13. (A whole object: RBD Packed Object would override friction with its
    own point attribute.)"""
    dop = new_dopnet("friction_change")
    obj = rbd_object(dop, "box", box_sop("friction_box", (0, 0.5, 0)), vel=(5, 0, 0))
    data = box3d_data(dop, obj, "data", bounce=0.0)
    set_expression(data, ["friction"], "if($F < 13, 0, 1)")
    target = data.parm("parmop_friction")
    if target is None:
        ops = ", ".join(p.name() for p in data.parms() if p.name().startswith("parmop"))
        raise SetupError(f"no parmop_friction on Box3D Data; operation menus: {ops}")
    set_menu_token(data, ["parmop_friction"], "always")
    ground_path, _ = packed_boxes("friction_ground", [dict(GROUND, attrs={"active": 0})])
    ground = packed_object(dop, "ground", ground_path, friction=1.0)
    finish(dop, box3d_solver(dop, merge(dop, [ground, data])))
    track = step(dop, 40, lambda sim, f: centroid(whole_object_points(sim, "box")))
    v12 = (track[12][0] - track[11][0]) * hou.fps()
    v40 = (track[40][0] - track[39][0]) * hou.fps()
    ok = v12 > 4.0 and v40 < 0.5
    return [Result("data_change_midsim", Result.PASS if ok else Result.FAIL,
                   f"speed {v12:.2f} on frame 12 (friction 0) and {v40:.2f} on frame 40 (friction 1 from frame 13; "
                   "parmop_friction = Set Always; ground friction 1)")]


def test_data_under_geometry_objects():
    """Box3D Data applied to a Static Object and to an RBD Object lands under the object's
    Geometry (Geometry/Box3DData) and is read: Gravity Scale 0 on an RBD Object keeps it in
    place, and Bounce on a Static Object grid (and on the box) decides whether a dropped RBD
    Object box rebounds (1) or stays down (0)."""
    results = []
    # RBD Object: Gravity Scale 0 holds the box where it starts, 1 lets it fall.
    held = {}
    found = {}
    for label, scale in (("held", 0.0), ("free", 1.0)):
        dop = new_dopnet(f"data_geometry_{label}")
        obj = rbd_object(dop, "box", box_sop(f"data_geometry_{label}_box", (0, 3, 0)))
        data = box3d_data(dop, obj, "data", gravityscale=scale)
        finish(dop, box3d_solver(dop, data))

        def sample(sim, f):
            box = sim.findObject("box")
            sub = box.findSubData("Geometry/Box3DData") if box is not None else None
            found[label] = sub is not None
            return centroid(whole_object_points(sim, "box"))[1]

        held[label] = step(dop, 24, sample)[24]
    ok = (close(held["held"], 3.0, 0.01) and held["free"] < 2.5
          and found.get("held") and found.get("free"))
    results.append(Result("data_under_geometry_objects", Result.PASS if ok else Result.FAIL,
                          f"after 1 s the box is at y {held['held']:.3f} with Gravity Scale 0 (expected 3.0) "
                          f"and {held['free']:.3f} with 1; Geometry/Box3DData present: {found}"))
    # Static Object: the grid's Box3D Data Bounce decides the rebound of a box that has its own Bounce set alike.
    peaks = {}
    for label, bounce in (("bouncy", 1.0), ("dead", 0.0)):
        geo = new_geo(f"data_geometry_grid_{label}")
        grid = create(geo, "grid")
        set_parm(grid, ["size"], (10, 10))
        display(grid)
        dop = new_dopnet(f"data_geometry_static_{label}")
        static = create(dop, "staticobject", "collider")
        set_parm(static, ["soppath"], grid.path())
        static_data = box3d_data(dop, static, "static_data", bounce=bounce)
        obj = rbd_object(dop, "box", box_sop(f"data_geometry_static_{label}_box", (0, 3, 0)))
        box_data = box3d_data(dop, obj, "box_data", bounce=bounce)
        finish(dop, box3d_solver(dop, merge(dop, [static_data, box_data])))
        track = step(dop, 72, lambda sim, f: centroid(whole_object_points(sim, "box"))[1])
        # The lowest frame is the landing: the highest point after it is the rebound.
        landing = min(range(1, 73), key=lambda f: track[f])
        peaks[label] = max(track[f] for f in range(landing, 73))
    ok = peaks["bouncy"] > peaks["dead"] + 0.5
    results.append(Result("data_under_geometry_objects", Result.PASS if ok else Result.FAIL,
                          f"rebound height after landing: {peaks['bouncy']:.3f} with Bounce 1 and "
                          f"{peaks['dead']:.3f} with Bounce 0 on the Static Object and the box (expected 1 well above 0)"))
    return results


def test_static_object_transform():
    """A Static Object with Use Object Transform, whose geo object is moved up 1: a box lands on the
    moved grid (rests at y = 1.5)."""
    geo = new_geo("raised_grid")
    grid = create(geo, "grid")
    set_parm(grid, ["size"], (10, 10))
    display(grid)
    set_parm(geo, ["t"], (0, 1, 0))
    dop = new_dopnet("static_transform")
    static = create(dop, "staticobject", "collider")
    set_parm(static, ["soppath"], grid.path())
    set_parm(static, ["usetransform"], 1)
    path, names = packed_boxes("static_transform_box", [{"size": (1, 1, 1), "center": (0, 3, 0)}])
    finish(dop, box3d_solver(dop, merge(dop, [packed_object(dop, "box", path), static])))
    y = step(dop, 72, lambda sim, f: packed_positions(sim, "box"))[72][names[0]][1]
    return [Result("static_object_transform", Result.PASS if close(y, 1.5, 0.03) else Result.FAIL,
                   f"box rests at y={y:.3f} (expected 1.5 on the grid moved up 1)")]


def test_constraint_type_ignored_warning():
    """constraint_type is read for SideFX data only: on a line that names one of our nodes, `position` or `rotation` earns a
    solver warning (the joint type decides what is constrained), `all` and no attribute do not, and the joint holds
    in every case."""
    results = []
    for label, attrs, expect_warning in (("none", None, False), ("all", {"constraint_type": "all"}, False),
                                         ("position", {"constraint_type": "position"}, True),
                                         ("rotation", {"constraint_type": "rotation"}, True)):
        dop, names = hanging_pair(f"conn_type_{label}", "Weld", conrels=[("box3d_weldconrel", {})], line_attrs=attrs,
                                  kind=PORTED)
        # On the Solver SOP, the warning has to reach the node the user sees.
        solver = dop.sop if PORTED == "sop" else dop.node("box3d_solver")
        track = step(dop, 12, lambda sim, f: (packed_positions(sim, "pieces")[names[1]][1], node_messages(solver)))
        held = abs(track[12][0] - 2.0) < 0.1
        warned = any("constraint_type" in m for f in track for m in track[f][1])
        ok = held and warned == expect_warning
        results.append(Result("constraint_type_ignored_warning", Result.PASS if ok else Result.FAIL,
                              f"constraint_type {label}: warned {warned} (expected {expect_warning}), hanging piece "
                              f"at y {track[12][0]:.2f} (held at 2)"))
    return results


def test_moving_world_anchor():
    """A world anchor that moves (the constraint geometry's world point animated): the joint is not remade, its
    world end goes onto a kinematic body moved there over the frame, with the velocity that takes. A packed box
    welded (Box3D Weld) to a world anchor 1 above it that moves along x at 2 m/s for 1 s, then stops, under gravity,
    with Substeps 1 and 4: the box keeps pace (within 0.02 of the anchor, v.x 2 within 0.05 at frame 24), stops with
    it (v.x within 0.05 of 0 and within 0.02 of x 2 at frame 48), falls asleep once it has stopped (`awake` 0 at
    frame 72: a still anchor's body is not woken every frame), and the two Substeps agree within 0.01. The Solver SOP
    reads its constraints once, so it has Overwrite with SOP on."""
    rows, ok, ends = [], True, {}
    for substeps in (1, 4):
        tag = f"moving_world_anchor_{substeps}"
        def animate(network):
            lines = hou.node(network)
            mover = lines.parent().createNode("attribwrangle", "move_world_anchor")
            mover.setInput(0, lines)
            set_parm(mover, ["snippet"], 'if (s@name == "") @P.x += 2.0 * min(@Time, 1.0);')
            display(mover)
            return mover.path()

        dop, names = hanging_pair(tag, None, kind=PORTED, network_edit=animate, conrels=[("box3d_weldconrel", {})],
                                  pieces=[{"size": (1, 1, 1), "center": (0, 3, 0),
                                           "attrs": {"active": 1, "awake": 1}}],
                                  anchors=((0, 4, 0), (0, 4, 0)), world_anchor=True)
        set_solver(dop, "substeps", substeps)
        if PORTED == "sop":
            set_solver(dop, "constraint_reloadfromsops", 1)

        def sample(sim, f):
            g = find_network_geometry(sim)
            ax = next((pt.position()[0] for pt in g.points() if pt.attribValue("name") == ""), float("nan"))
            x = packed_positions(sim, "pieces")[names[0]][0]
            attrs = point_attributes(sim, "pieces", names[0], ["v", "awake"])
            v = attrs["v"] or (float("nan"),)  # the Solver SOP's pieces have no v on the first frame
            return x, x - ax, v[0], attrs["awake"]

        t = step(dop, 72, sample)
        good = (abs(t[13][1]) < 0.02 and abs(t[24][1]) < 0.02 and abs(t[24][2] - 2.0) < 0.05
                and abs(t[48][2]) < 0.05 and abs(t[48][0] - 2.0) < 0.02 and t[72][3] == 0)
        ok = ok and good
        ends[substeps] = (t[24][0], t[48][0])
        rows.append(f"Substeps {substeps}: box less anchor x {t[13][1]:+.3f} and {t[24][1]:+.3f} at frames 13 and 24, "
                    f"v.x {t[24][2]:.3f} at 24; at 48 x {t[48][0]:.3f}, v.x {t[48][2]:+.3f}; awake {t[72][3]} at 72")
    same = all(abs(a - b) < 0.01 for a, b in zip(ends[1], ends[4]))
    ok = ok and same
    rows.append(f"Substeps 1 and 4 agree: {same}")
    return [Result("moving_world_anchor", Result.PASS if ok else Result.FAIL,
                   "; ".join(rows) + " (expected within 0.02 of the anchor, v.x 2 while it moves, 0 at x 2 after and asleep by 72)")]


# ---------------------------------------------------------------------------
# Dead pieces named by a constraint network (status: dead deletion)
# ---------------------------------------------------------------------------


def test_dead_with_network():
    """With Enable Aging, a welded piece whose life runs out is marked dead (or deleted) while the
    constraint network still names it: no errors from the solver."""
    pieces = [{"size": (1, 1, 1), "center": (0, 2, 0), "attrs": {"active": 0, "life": 0.0, "age": 0.0}},
              {"size": (1, 1, 1), "center": (1, 2, 0), "attrs": {"active": 1, "life": 0.25, "age": 0.0}}]
    dop, names = hanging_pair("dead_network", "Weld", conrels=[("box3d_weldconrel", {})], pieces=pieces, kind=PORTED)
    nodes = [dop.node("box3d_solver")] + ([dop.sop] if isinstance(dop, SopNet) else [])
    set_solver(dop, "enableaging", 1)
    errors = []

    def sample(sim, f):
        errors.extend(m for node in nodes for m in node.errors())
        return point_attributes(sim, "pieces", names[1], ["name", "dead"])

    track = step(dop, 24, sample)
    last = track[24]
    state = "deleted" if last is None or last.get("name") != names[1] else f"dead={last.get('dead')}"
    return [Result("dead_with_network", Result.FAIL if errors else Result.PASS,
                   f"the welded piece is {state} on frame 24; solver errors: {errors or 'none'}")]


# ---------------------------------------------------------------------------
# Attach Internal Constraints to Object (status: ConstraintGeometry on the object)
# ---------------------------------------------------------------------------


def test_internal_constraints():
    """A Constraint Network with Attach Internal Constraints to Object on: the weld still holds."""
    dop, names = hanging_pair(
        "internal", "Weld", conrels=[("box3d_weldconrel", {})],
        net_parms={("attachinternal", "internalconstraints", "useinternal", "attachtoobject",
                    "attachinternalconstraints"): 1})
    y = step(dop, 48, lambda sim, f: packed_positions(sim, "pieces"))[48][names[1]][1]
    return [Result("internal_constraints", Result.PASS if close(y, 2.0, 0.05) else Result.FAIL,
                   f"welded piece at y={y:.3f} (2.0 = held)")]


TESTS = {
    "breaking": test_breaking,
    "moving_world_anchor": test_moving_world_anchor,
    "anchor_id": test_anchor_id,
    "sidefx_spring_mass": test_sidefx_spring_mass,
    "attribute_multiplies": test_attribute_multiplies,
    "next_constraint": test_next_constraint,
    "next_settings": test_next_settings,
    "unset_attributes": test_unset_attributes,
    "feedback": test_feedback,
    "feedback_many": test_feedback_many,
    "constraint_type_ignored_warning": test_constraint_type_ignored_warning,
    "sidefx_hard": test_sidefx_hard,
    "sidefx_hard_all": test_sidefx_hard_all,
    "rbd_first_frames": test_rbd_first_frames,
    "rbd_initial_motion": test_rbd_initial_motion,
    "rbd_object_transform": test_rbd_object_transform,
    "other_rbd_objects": test_other_rbd_objects,
    "rbd_object_active": test_rbd_object_active,
    "rbd_object_kinematic_pushes": test_rbd_object_kinematic_pushes,
    "rbd_object_moved_at_rest": test_rbd_object_moved_at_rest,
    "rbd_object_inertia_type": test_rbd_object_inertia_type,
    "rbd_object_inertia_bullet": test_rbd_object_inertia_bullet,
    "data_change_midsim": test_data_change_midsim,
    "data_under_geometry_objects": test_data_under_geometry_objects,
    "static_object_transform": test_static_object_transform,
    "dead_with_network": test_dead_with_network,
    "internal_constraints": test_internal_constraints,
}
