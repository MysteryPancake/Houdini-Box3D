"""Saved caches and world rebuilds: checkpoints written to disk, the .hip reopened and the simulation continued, which
has to match a straight run."""

import os
import tempfile

import hou
from b3dtest import (append_sop, box3d_solver, constraint_lines, create, display, finish, merge, new_dopnet, new_geo,
                     packed_boxes, packed_object, packed_positions, Result, set_expression, set_parm, step)
from checks_constraints import hanging_pair
from checks_solver import max_difference, stack_scene
from checks_sop_common import configured_boxes, PORTED, reopen, sop_joints, write_checkpoints


def test_saved_cache():
    """Write checkpoints to disk while playing to frame 24, save and reopen the .hip, then play on
    from frame 24 to 36: the result matches a straight run."""
    dop, _ = stack_scene("straight", kind=PORTED)
    straight = step(dop, 36, lambda sim, f: packed_positions(sim, "pieces"))

    folder = tempfile.mkdtemp(prefix="box3d_cache_")
    dop2, _ = stack_scene("saved", kind=PORTED)
    write_checkpoints(dop2, folder)
    step(dop2, 24, lambda sim, f: None)
    written = [f for f in os.listdir(folder) if f.endswith(".sim")]
    dop2 = reopen(dop2, folder)
    resumed = {}
    for f in range(24, 37):
        hou.setFrame(f)
        resumed[f] = packed_positions(dop2.simulation(), "pieces")
    d24, d36 = max_difference(resumed[24], straight[24]), max_difference(resumed[36], straight[36])
    ok = written and d36 < 1e-2
    return [Result("saved_cache", Result.PASS if ok else Result.FAIL,
                   f"{len(written)} checkpoint file(s) written; after reopening: frame 24 differs by {d24:.2e}, "
                   f"frame 36 by {d36:.2e} from a straight run")]


def position_rest_scene(tag, conrel_type, parms, together=False):
    """A free box swinging from a position-only SideFX line with a Rest Length of 2, the line starting at the free
    box (its anchor is the shifted one, so the pin's direction is fixed in a piece that turns), the anchors 2 apart; with
    `together` both anchors at one point and a Rest Length of 1 (the pin is aimed again each frame). Returns (dop, the
    free box's name)."""
    pieces = [{"size": (1, 1, 1), "center": (2, 4, 0), "attrs": {"active": 1}},
              {"size": (1, 1, 1), "center": (0, 4, 0), "attrs": {"active": 0}}]
    dop, names = hanging_pair(tag, None, line_attrs={"constraint_type": "position"},
                              conrels=[(conrel_type, dict(parms, restlength=1.0 if together else 2.0))], pieces=pieces,
                              anchors=((1, 4, 0), (1, 4, 0)) if together else ((2, 4, 0), (0, 4, 0)),
                              packed_parms={"computemass": 0, "mass": 1.0}, kind=PORTED)
    return dop, names[0]


def rebuilt_run(dop, start, end, sample):
    """{frame: sample(simulation)} from `start` to `end`, the world rebuilt at `start`: a checkpoint is written there, the
    scene saved and reopened (`dop` is gone after this)."""
    folder = tempfile.mkdtemp(prefix="box3d_rebuilt_")
    write_checkpoints(dop, folder)
    step(dop, start, lambda sim, f: None)
    dop = reopen(dop, folder)
    found = {}
    for f in range(start, end + 1):
        hou.setFrame(f)
        found[f] = sample(dop.simulation())
    return found


def test_moving_collider_rebuild():
    """A packed box welded (Box3D Weld) to a collider that moves along x at 2 m/s, the world rebuilt mid-simulation
    (rebuilt_run) at frame 20 and played on to 48. The rebuilt collider starts the step where it was before it and is
    driven on from there, so the weld gets the same frames and the box stays within 0.005 of a straight run's on every
    frame. The collider is a Static Object in a DOP network (OBJ Path), and in the Solver SOP a packed piece in the
    Collision input (Collision Type Animated) moved by a Transform SOP, which was a frame behind from then on."""
    def sop_scene(tag):
        collider, _ = packed_boxes(f"moving_collider_{tag}_collider", [
            {"size": (1, 1, 1), "center": (0, 0, 0), "attrs": {"name": "collider", "active": 0, "animated": 1}}])
        moving = append_sop(collider, "xform", lambda n: set_expression(n, ["tx"], "2 * $T"))
        path, names = configured_boxes(f"moving_collider_{tag}_pieces", [{"size": (1, 1, 1), "center": (0, 3, 0)}])
        lines = constraint_lines(f"moving_collider_{tag}_network", [("collider", (0, 1, 0), names[0], (0, 1, 0), "Weld")])
        net = sop_joints(f"moving_collider_{tag}", path, lines, [("box3d_weldconrel", {})])
        incoming = create(net.sop.parent(), "object_merge", "collider")
        set_parm(incoming, ["objpath1"], moving)
        net.sop.setInput(3, incoming)
        set_parm(net.sop, ["collisiontype"], 1)  # Animated
        return net, names[0]

    def scene(tag):
        geo = new_geo(f"moving_collider_{tag}_grid")
        display(create(geo, "box"))
        set_expression(geo, ["tx"], "2 * $T")
        path, names = packed_boxes(f"moving_collider_{tag}_pieces", [{"size": (1, 1, 1), "center": (0, 3, 0)}])
        dop = new_dopnet(f"moving_collider_{tag}")
        static = create(dop, "staticobject", "collider")
        set_parm(static, ["soppath"], geo.node("box1").path())
        set_parm(static, ["usetransform"], 0)
        set_parm(static, ["objpath", "obj_path"], geo.path())
        weld = create(dop, "box3d_weldconrel", "weld")
        lines = constraint_lines(f"moving_collider_{tag}_network", [("collider", (0, 1, 0), names[0], (0, 1, 0), "Weld")])
        net = create(dop, "constraintnetwork", "constraint_network")
        net.setInput(0, merge(dop, [packed_object(dop, "pieces", path), static]))
        set_parm(net, ["soppath", "constraintsoppath", "geosoppath"], lines)
        net.setInput(1, weld)
        finish(dop, box3d_solver(dop, net))
        return dop, names[0]

    cases = [("Static Object", scene)]
    if PORTED == "sop":
        cases.append(("packed piece in the Collision input", sop_scene))
    results = []
    for i, (label, make) in enumerate(cases):
        dop, name = make(f"straight{i}")
        straight = step(dop, 48, lambda sim, f: packed_positions(sim, "pieces")[name])
        dop, name = make(f"saved{i}")
        resumed = rebuilt_run(dop, 20, 48, lambda sim: packed_positions(sim, "pieces")[name])
        gaps = {f: (resumed[f] - straight[f]).length() for f in resumed}
        worst = max(gaps, key=gaps.get)
        x, y = straight[48][0], straight[48][1]
        ok = gaps[worst] < 0.005 and x > 3.5 and y > 2.9
        results.append(Result("moving_collider_rebuild", Result.PASS if ok else Result.FAIL,
                              f"{label}: the rebuilt run is at most {gaps[worst]:.4f} from the straight one (frame "
                              f"{worst}), {gaps[48]:.4f} at 48; the box is then at x {x:.2f}, y {y:.2f} (expected "
                              "carried to about 3.9, at 3)"))
    return results


def test_position_rest_rebuild():
    """A position-only SideFX joint with a Rest Length shifts its first anchor along the direction between the anchors at
    rest, fixed in that piece. The world is rebuilt mid-simulation (a checkpoint written at frame 20, the scene saved and
    reopened, played on to 48) while the box swings and turns: the joint made again from the live anchors must pin the
    same point, so the box ends where a straight run's does (within 0.005; made from the live anchors it was 0.009 off for a
    Soft and 0.018 for a Spring)."""
    rows, ok = [], True
    cases = (("hard", "hardconrel", {}), ("soft", "bulletsoftconrel", {"stiffness": 4.0, "dampingratio": 1.0}),
             ("spring", "springconrel", {"strength": 400.0, "damping": 40.0}))
    for label, conrel_type, parms, together in [(*c, t) for t in (False, True) for c in cases]:
        label = label + (" (anchors together)" if together else "")
        tag = label.split()[0] + ("_together" if together else "")
        dop, name = position_rest_scene(f"rest_straight_{tag}", conrel_type, parms, together)
        straight = step(dop, 48, lambda sim, f: packed_positions(sim, "pieces")[name])
        dop2, name = position_rest_scene(f"rest_saved_{tag}", conrel_type, parms, together)
        resumed = rebuilt_run(dop2, 20, 48, lambda sim: packed_positions(sim, "pieces")[name])
        moved = (straight[20] - straight[1]).length()
        off = (resumed[48] - straight[48]).length()
        ok = ok and off < 0.005 and moved > 0.5
        rows.append(f"{label}: the box had moved {moved:.2f} by frame 20; frame 48 differs from the straight run by "
                    f"{off:.3f} (at {tuple(round(v, 2) for v in resumed[48])})")
    return [Result("position_rest_rebuild", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


TESTS = {
    "saved_cache": test_saved_cache,
    "position_rest_rebuild": test_position_rest_rebuild,
    "moving_collider_rebuild": test_moving_collider_rebuild,
}
