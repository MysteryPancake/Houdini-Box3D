"""Box3D against RBD Bullet Solver on RBD Objects (one body per DOP object): hulls, hand-set shapes, Auto Fit,
pivots and a box settling."""

import hou
from b3dtest import (box_sop, centroid, close, create, display, finish, ground_object, merge, new_dopnet, new_geo,
                     node_messages, rbd_object, Result, set_parm, single_object_geo, solver_for, step,
                     whole_object_points)
from checks_bullet_common import KINDS, primitive_sop


def rbd_box_trace(kind, frames=240, offset=(0.0, 0.0, 0.0)):
    """A 1 m polygon box dropped from y 2 as a whole RBD Object onto the ground: its mean point height per
    frame, and the messages of the solver."""
    tag = f"rbd_box_{kind}"
    sop_path = primitive_sop(tag, "box", None, {("size",): (1.0, 1.0, 1.0)}, False)
    set_parm(hou.node(sop_path), ["t"], (offset[0], 2.0 + offset[1], offset[2]))
    dop = new_dopnet(tag)
    obj = rbd_object(dop, "obj", sop_path)
    ground = ground_object(dop, tag + "_ground")
    solver = solver_for(kind, dop, merge(dop, [ground, obj]))
    finish(dop, solver)

    def sample(sim, f):
        pts = whole_object_points(sim, "obj")
        return sum(p[1] for p in pts) / len(pts) if pts else None

    return step(dop, frames, sample), node_messages(solver)


def test_bullet_rbd_box_settle():
    """Whole RBD Object box dropped from y 2, once above the origin and once 5 m away in x and z (the object's
    pivot is not at the origin then). Bullet is at rest (0.500) from about frame 30 on. Prints each solver's
    height at several frames and its movement over frames 109 to 120, and passes when both have stopped there
    (under 0.005) at the same height (within 0.01)."""
    results = []
    for label, offset in (("at the origin", (0.0, 0.0, 0.0)), ("offset 5 in x and z", (5.0, 0.0, 5.0))):
        got = {kind: rbd_box_trace(kind, 120, offset) for kind in KINDS}
        marks = (30, 60, 90, 120)
        rows, final, moving = [], {}, {}
        for kind in KINDS:
            track = got[kind][0]
            tail = [track[f] for f in range(109, 121) if track[f] is not None]
            final[kind] = track[120]
            moving[kind] = (max(tail) - min(tail)) if tail else None
            text = ", ".join(f"{f}: {track[f]:.3f}" for f in marks if track[f] is not None)
            rows.append(f"{kind} [{text}] moved {moving[kind]:.4f} over frames 109 to 120"
                        if moving[kind] is not None else f"{kind}: nothing left")
        ok = (all(final[k] is not None and moving[k] < 0.005 for k in KINDS)
              and abs(final["box3d"] - final["bullet"]) < 0.01)
        results.append(Result("bullet_rbd_box_settle", Result.PASS if ok else Result.FAIL,
                              f"{label}: " + "; ".join(rows)))
    return results


def rbd_state_pivot(sim, obj_name="obj"):
    """The pivot `p` of an object's Position data (RBD State), or None."""
    obj = sim.findObject(obj_name)
    pos = obj.findSubData("Position") if obj is not None else None
    if pos is None:
        return None
    options = pos.record("Options")
    return tuple(options.field("p")) if "p" in options.fieldNames() else None


def pivot_boxes(boxes):
    """A SOP object of the given boxes ((size, centre) each) merged and moved up 3: its xform node's path."""
    geo = new_geo("rbd_pivot_geo")
    merged = create(geo, "merge")
    for i, (size, centre) in enumerate(boxes):
        b = create(geo, "box")
        set_parm(b, ["size"], size)
        set_parm(b, ["t"], centre)
        merged.setInput(i, b)
    xf = create(geo, "xform")
    xf.setInput(0, merged)
    set_parm(xf, ["t"], (0.0, 3.0, 0.0))
    display(xf)
    return xf.path()


def pivot_cone():
    """A 4-sided cone (base radius 1, height 2; the tube's first radius is its top, so the apex points down) moved up 3: its xform node's path."""
    geo = new_geo("rbd_pivot_cone_geo")
    tube = create(geo, "tube")
    set_parm(tube, ["type"], 1)  # Polygon
    set_parm(tube, ["rad"], (1.0, 0.0))
    set_parm(tube, ["height"], 2.0)
    set_parm(tube, ["cols"], 4)
    set_parm(tube, ["cap"], 1)
    xf = create(geo, "xform")
    xf.setInput(0, tube)
    set_parm(xf, ["t"], (0.0, 3.0, 0.0))
    display(xf)
    return xf.path()


def test_bullet_rbd_pivot():
    """What pivot (RBD State `p`) an RBD Object gets with Compute Center of Mass on, in Bullet and in Box3D,
    for shapes where the candidate answers differ (positions are relative to the object, which is 3 m up):
    a single box; a 3 x 1 x 1 box with a 1 x 2 x 1 box on its right end; a 1 m box and a 2 m box 4 m apart; a
    cone. Reports `p` after the first step in both against the bounding box centre, the point mean, the
    volume centroid and the convex hull's centroid. Passes when Box3D's is within 0.06 of Bullet's (Bullet's
    is about 0.03 off the hull centroid for the boxes)."""
    cases = [
        ("one box", pivot_boxes([((1.0, 1.0, 1.0), (0.0, 0.0, 0.0))]),
         {"box centre": (0.0, 0.0, 0.0)}),
        ("L", pivot_boxes([((3.0, 1.0, 1.0), (0.0, 0.0, 0.0)), ((1.0, 2.0, 1.0), (1.0, 1.5, 0.0))]),
         {"bounding box centre": (0.0, 1.0, 0.0), "point mean": (0.5, 0.75, 0.0),
          "volume centroid": (0.4, 0.6, 0.0), "hull centroid": (0.238, 0.762, 0.0)}),
        ("two apart", pivot_boxes([((1.0, 1.0, 1.0), (-2.0, 0.0, 0.0)), ((2.0, 2.0, 2.0), (2.0, 0.5, 0.0))]),
         {"bounding box centre": (0.25, 0.5, 0.0), "point mean": (0.0, 0.25, 0.0),
          "volume centroid": (1.556, 0.389, 0.0), "hull centroid": (0.800, 0.401, 0.0)}),
        ("cone", pivot_cone(),
         {"bounding box centre": (0.0, 0.0, 0.0), "hull centroid": (0.0, 0.5, 0.0)}),
    ]
    fmt = lambda v: "n/a" if v is None else "(" + ", ".join(f"{c:.3f}" for c in v) + ")"  # noqa: E731
    results = []
    for label, path, candidates in cases:
        got = {}
        for kind in KINDS:
            tag = f"rbd_pivot_{label.replace(' ', '_')}_{kind}"
            dop = new_dopnet(tag)
            obj = rbd_object(dop, "obj", path)
            ground = ground_object(dop, tag + "_ground")
            finish(dop, solver_for(kind, dop, merge(dop, [ground, obj])))
            got[kind] = step(dop, 3, lambda sim, f: rbd_state_pivot(sim))[3]
        rel = {k: None if v is None else (v[0], v[1] - 3.0, v[2]) for k, v in got.items()}
        ok = (rel["bullet"] is not None and rel["box3d"] is not None
              and max(abs(a - b) for a, b in zip(rel["bullet"], rel["box3d"])) < 0.06)
        results.append(Result("bullet_rbd_pivot", Result.PASS if ok else Result.FAIL,
                              f"{label}: p relative to the object: Bullet {fmt(rel['bullet'])}, Box3D "
                              f"{fmt(rel['box3d'])}; candidates: "
                              + ", ".join(f"{name} {fmt(c)}" for name, c in candidates.items())))
    return results


def test_bullet_rbd_pivot_far():
    """The RBD Object pivot (`p`) for shapes away from the origin, where the 0.03 gap to Bullet shows or
    not: the L of bullet_rbd_pivot moved 5 along x, and a T (a 3 x 1 x 1 bar with a 1 x 2 x 1 box centred
    under it), both with Compute Center of Mass on. Passes when Box3D's `p` is within 0.06 of Bullet's
    in every component, as it is taken straight from the state (not relative to the object)."""
    cases = [
        ("L moved 5 in x", pivot_boxes([((3.0, 1.0, 1.0), (5.0, 0.0, 0.0)), ((1.0, 2.0, 1.0), (6.0, 1.5, 0.0))])),
        ("T", pivot_boxes([((3.0, 1.0, 1.0), (0.0, 0.0, 0.0)), ((1.0, 2.0, 1.0), (0.0, -1.5, 0.0))])),
    ]
    fmt = lambda v: "n/a" if v is None else "(" + ", ".join(f"{c:.3f}" for c in v) + ")"  # noqa: E731
    results = []
    for label, path in cases:
        got = {}
        for kind in KINDS:
            tag = f"rbd_pivot_far_{label.split()[0]}_{kind}"
            dop = new_dopnet(tag)
            obj = rbd_object(dop, "obj", path)
            ground = ground_object(dop, tag + "_ground")
            finish(dop, solver_for(kind, dop, merge(dop, [ground, obj])))
            got[kind] = step(dop, 3, lambda sim, f: rbd_state_pivot(sim))[3]
        ok = (got["bullet"] is not None and got["box3d"] is not None
              and max(abs(a - b) for a, b in zip(got["bullet"], got["box3d"])) < 0.06)
        results.append(Result("bullet_rbd_pivot_far", Result.PASS if ok else Result.FAIL,
                              f"{label}: p Bullet {fmt(got['bullet'])}, Box3D {fmt(got['box3d'])}"))
    return results


def test_bullet_rbd_pivot_concave():
    """The RBD Object pivot (`p`, Compute Center of Mass on) of objects collided as more than one convex piece, in
    Bullet and in Box3D: the L and the T of bullet_rbd_pivot / _far with Geometry Representation Concave, and with Convex
    Hull and Create Convex Hull per Set of Connected Primitives (each box its own hull). Concave takes the
    centre of volume of the polygons, a hull per connected set the volume-weighted centroid of the hulls
    (objectCentreOfMass). Passes when Box3D's `p` is within 0.06 of Bullet's."""
    shapes = [("L", lambda: pivot_boxes([((3.0, 1.0, 1.0), (0.0, 0.0, 0.0)), ((1.0, 2.0, 1.0), (1.0, 1.5, 0.0))])),
              ("T", lambda: pivot_boxes([((3.0, 1.0, 1.0), (0.0, 0.0, 0.0)), ((1.0, 2.0, 1.0), (0.0, -1.5, 0.0))]))]
    reps = [("Concave", {"bullet_georep": "concave"}),
            ("hull per connected set", {"bullet_georep": "convexhull", "bullet_groupconnected": 1})]
    fmt = lambda v: "n/a" if v is None else "(" + ", ".join(f"{c:.3f}" for c in v) + ")"  # noqa: E731
    results = []
    for label, build in shapes:
        path = build()
        for rep_label, parms in reps:
            got = {}
            for kind in KINDS:
                tag = f"rbd_pivot_concave_{label}_{len(results)}_{kind}"
                dop = new_dopnet(tag)
                obj = rbd_object(dop, "obj", path)
                for parm, value in parms.items():
                    set_parm(obj, [parm], value)
                ground = ground_object(dop, tag + "_ground")
                finish(dop, solver_for(kind, dop, merge(dop, [ground, obj])))
                got[kind] = step(dop, 3, lambda sim, f: rbd_state_pivot(sim))[3]
            rel = {k: None if v is None else (v[0], v[1] - 3.0, v[2]) for k, v in got.items()}
            ok = (rel["bullet"] is not None and rel["box3d"] is not None
                  and max(abs(a - b) for a, b in zip(rel["bullet"], rel["box3d"])) < 0.06)
            results.append(Result("bullet_rbd_pivot_concave", Result.PASS if ok else Result.FAIL,
                                  f"{label}, {rep_label}: p relative to the object Bullet {fmt(rel['bullet'])}, Box3D "
                                  f"{fmt(rel['box3d'])}"))
    return results


def open_tray(geo):
    """A 4 x 2 x 4 box without its top, both sides of each face (checks_geometry's tray), standing on y 0."""
    box = create(geo, "box")
    set_parm(box, ["size"], (4, 2, 4))
    set_parm(box, ["t"], (0, 1, 0))
    open_top = create(geo, "attribwrangle")
    open_top.setInput(0, box)
    set_parm(open_top, ["class"], 1)
    set_parm(open_top, ["snippet"], 'vector c = primuv(0, "P", @primnum, {0.5, 0.5, 0});\nif (c.y > 1.9) removeprim(0, @primnum, 1);')
    flip = create(geo, "reverse")
    flip.setInput(0, open_top)
    both = create(geo, "merge")
    both.setInput(0, open_top)
    both.setInput(1, flip)
    return both


def tray_ball_run(tag, kind, georep, frames=72):
    """A dynamic RBD Object tray (open_tray) on the ground and a 0.5 radius polygon ball RBD Object dropped into it
    from y 4, neither with Box3D Data, the tray's Geometry Representation `georep`: the ball's lowest point and the
    tray's on the last frame."""
    def ball(geo):
        sph = create(geo, "sphere")
        set_parm(sph, ["type"], 1)  # polygon
        set_parm(sph, ["rad"], (0.5, 0.5, 0.5))
        set_parm(sph, ["t"], (0, 4, 0))
        return sph

    dop = new_dopnet(f"{tag}_{kind}")
    tray = rbd_object(dop, "tray", single_object_geo(f"{tag}_{kind}_tray", open_tray))
    set_parm(tray, ["bullet_georep"], georep)
    ball_obj = rbd_object(dop, "ball", single_object_geo(f"{tag}_{kind}_ball", ball))
    set_parm(ball_obj, ["bullet_georep"], "sphere")
    ground = ground_object(dop, f"{tag}_{kind}_ground")
    solver = solver_for(kind, dop, merge(dop, [ground, tray, ball_obj]))
    finish(dop, solver)
    seen = []  # the node's messages on every frame: a shape note shows on the step the shape is built
    def sample(sim, f):
        seen.extend(node_messages(solver))
        return (min(p[1] for p in whole_object_points(sim, "ball")), min(p[1] for p in whole_object_points(sim, "tray")))
    low = step(dop, frames, sample)
    return low[frames], seen


def test_bullet_rbd_object_hull():
    """RBD Objects with no Box3D Data collide as their convex hull (the RBD Object's default Geometry Representation)
    or, with Concave, as their polygons: a ball dropped into a dynamic open tray standing on the ground, in Box3D and in
    Bullet. A hull holds the ball on the rim (lowest point 2), the polygons let it reach the floor (0). The ball's and
    the tray's lowest points after 3 s within 0.1 of Bullet's. Concave is INFO: Box3D collides triangle meshes only
    on static bodies, so a moving one of a single piece is one hull; the solver node warns of it (checked)."""
    results = []
    for georep in ("convexhull", "concave"):
        runs = {kind: tray_ball_run(f"rbd_hull_{georep}", kind, georep) for kind in KINDS}
        got = {kind: run[0] for kind, run in runs.items()}
        warned = any("one convex hull" in m for m in runs["box3d"][1])
        results.append(Result("bullet_rbd_object_hull", Result.PASS if warned == (georep == "concave") else Result.FAIL,
                              f"tray {georep}: the solver warns that a moving concave object of one piece is one hull: "
                              f"{warned}"))
        ok = all(close(got["box3d"][i], got["bullet"][i], 0.1) for i in range(2))
        # Concave is a kept difference (Box3D has no moving triangle mesh): INFO, with the warning checked above.
        status = Result.PASS if ok else (Result.INFO if georep == "concave" else Result.FAIL)
        results.append(Result("bullet_rbd_object_hull", status,
                              f"tray {georep}: ball's lowest point after 3 s Box3D {got['box3d'][0]:.3f}, Bullet "
                              f"{got['bullet'][0]:.3f}; tray's Box3D {got['box3d'][1]:.3f}, Bullet {got['bullet'][1]:.3f}"))
    return results


RBD_HAND_SET_CASES = (
    # label, RBD Object parameters (Auto Fit off), on a 1 m polygon box dropped from y 2
    ("box, bullet_primS (0.5, 0.5, 0.5)", {"bullet_georep": "box", "bullet_primS": (0.5, 0.5, 0.5)}),
    ("box, bullet_primS (0.5, 1, 0.5)", {"bullet_georep": "box", "bullet_primS": (0.5, 1.0, 0.5)}),
    ("box, bullet_primS (1, 1, 1)", {"bullet_georep": "box", "bullet_primS": (1.0, 1.0, 1.0)}),
    ("box, bullet_primT (0, 0.3, 0)", {"bullet_georep": "box", "bullet_primS": (0.5, 0.5, 0.5),
                                       "bullet_primT": (0.0, 0.3, 0.0)}),
    ("box, bullet_primT (1, 0, 0)", {"bullet_georep": "box", "bullet_primS": (0.5, 0.5, 0.5),
                                     "bullet_primT": (1.0, 0.0, 0.0)}),
    ("sphere, bullet_radius 0.8", {"bullet_georep": "sphere", "bullet_radius": 0.8}),
)
RBD_HAND_SET_ROLLS = ("sphere, bullet_radius 0.8",)  # compared in height only
RBD_HAND_SET_KEPT = ("box, bullet_primT (1, 0, 0)",)  # Bullet drops primT's x and z (bullet_shape_position): INFO


def rbd_object_rest(tag, kind, sop_path, parms, frames=72, lift=None):
    """An RBD Object (no Box3D Data) from `sop_path` with its own parameters `parms`, dropped on the ground, `lift` its
    Position parameter: the mean of its points (x, y, z) on the last frame."""
    dop = new_dopnet(f"{tag}_{kind}")
    obj = rbd_object(dop, "obj", sop_path)
    if lift is not None:
        set_parm(obj, ["t", "position"], tuple(lift))
    for parm, value in parms.items():
        set_parm(obj, [parm], value)
    ground = ground_object(dop, f"{tag}_{kind}_ground", bounce=0.0)
    set_parm(obj, ["bounce"], 0.0)
    finish(dop, solver_for(kind, dop, merge(dop, [ground, obj])))
    return step(dop, frames, lambda sim, f: centroid(whole_object_points(sim, "obj")))[frames]


def test_bullet_rbd_object_hand_set():
    """What `bullet_primS`, `bullet_primT` and `bullet_radius` mean on an RBD Object with Auto Fit off (the
    attributes' meaning on packed pieces: bullet_shape_attributes, bullet_shape_position): a 1 m polygon box at the
    origin, the RBD Object's Position lifting it to y 2, no bounce, in Box3D and in Bullet. Box3D takes `bullet_primS`
    as half extents and `bullet_primT` as an offset from the pivot. The geometry is at the object's origin, because
    Bullet puts a hand-set shape there and not on the pivot (as it does a packed piece's: bullet_shape_position); a box
    built 2 above it sinks into the ground in Bullet. Where the box's points end after 3 s within 0.05 of Bullet's (a
    sphere rolls: its height only). A sideways `bullet_primT` is INFO: Bullet drops its x and z, as on a packed piece,
    which the plugin keeps as an offset."""
    path = box_sop("rbd_hand_set_box", (0.0, 0.0, 0.0))
    results = []
    for i, (label, parms) in enumerate(RBD_HAND_SET_CASES):
        got = {kind: rbd_object_rest(f"rbd_hand_set_{i}", kind, path, dict(parms, bullet_autofit=0), lift=(0, 2, 0))
               for kind in KINDS}
        axes = (1,) if label in RBD_HAND_SET_ROLLS else (0, 1, 2)
        ok = max(abs(got["box3d"][k] - got["bullet"][k]) for k in axes) < 0.05
        fmt = {kind: "(" + ", ".join(f"{c:.3f}" for c in got[kind]) + ")" for kind in KINDS}
        status = Result.INFO if label in RBD_HAND_SET_KEPT else (Result.PASS if ok else Result.FAIL)
        results.append(Result("bullet_rbd_object_hand_set", status,
                              f"{label}: the box's centre after 3 s Box3D {fmt['box3d']}, Bullet {fmt['bullet']}"))
    return results


def turned_box_sop(name, size, rotate, center):
    """A SOP object holding one polygon box of `size` turned by `rotate` (degrees) and moved to `center`."""
    def build(geo):
        box = create(geo, "box")
        set_parm(box, ["size"], tuple(size))
        set_parm(box, ["r"], tuple(rotate))
        set_parm(box, ["t"], tuple(center))
        return box

    return single_object_geo(name, build)


def test_bullet_rbd_object_autofit():
    """Auto Fit on an RBD Object (no Box3D Data): a 1 x 2 x 0.6 polygon box turned 30 degrees about z, dropped from y
    3 with no bounce, collided as a fitted box, sphere and capsule, in Box3D and in Bullet (the fit on packed pieces:
    docs/agents/bodies.md, AutoFit). Its centre after 3 s within 0.05 of Bullet's in height (a sphere and capsule roll,
    so x and z are reported only)."""
    path = turned_box_sop("rbd_autofit_box", (1.0, 2.0, 0.6), (0.0, 0.0, 30.0), (0.0, 3.0, 0.0))
    results = []
    for georep in ("box", "sphere", "capsule"):
        got = {kind: rbd_object_rest(f"rbd_autofit_{georep}", kind, path, {"bullet_georep": georep, "bullet_autofit": 1})
               for kind in KINDS}
        ok = close(got["box3d"][1], got["bullet"][1], 0.05)
        fmt = {kind: "(" + ", ".join(f"{c:.3f}" for c in got[kind]) + ")" for kind in KINDS}
        results.append(Result("bullet_rbd_object_autofit", Result.PASS if ok else Result.FAIL,
                              f"fitted {georep}: the box's centre after 3 s Box3D {fmt['box3d']}, Bullet {fmt['bullet']}"))
    return results


TESTS = {
    "bullet_rbd_pivot_far": test_bullet_rbd_pivot_far,
    "bullet_rbd_pivot_concave": test_bullet_rbd_pivot_concave,
    "bullet_rbd_object_hull": test_bullet_rbd_object_hull,
    "bullet_rbd_object_hand_set": test_bullet_rbd_object_hand_set,
    "bullet_rbd_object_autofit": test_bullet_rbd_object_autofit,
    "bullet_rbd_box_settle": test_bullet_rbd_box_settle,
    "bullet_rbd_pivot": test_bullet_rbd_pivot,
}
