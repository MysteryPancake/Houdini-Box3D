"""Box3D against RBD Bullet Solver on motion and contact: impacts, kinematic and inactive pieces pushing others,
drag and acceleration limits, forces and Glue."""

import math

import hou
from b3dtest import (box3d_data, box3d_solver, box_sop, centroid, close, constraint_lines, create, display, finish,
                     GROUND, ground_object, keep_scene, merge, multisolver, new_dopnet, packed_boxes, packed_object,
                     packed_positions, packed_transform, point_attributes, rbd_object, Result, set_menu_token, set_parm,
                     solver_for, sop_solver, step, whole_object_points)
from checks_bullet_common import feedback_run, G, KINDS, rotation_angle
from checks_constraints import broken_count
from checks_output import impact_records
from checks_sop_common import configured_boxes, edit_each_step, plain_scene, PORTED, set_solver, sop_glue, sop_joints


def impact_switches(*nodes):
    """Names of the toggles with 'impact' in their name on `nodes`, to turn Impacts data on."""
    found = []
    for node in nodes:
        for parm in node.parms():
            name = parm.name().lower()
            if "impact" in name and "parmop" not in name and \
                    parm.parmTemplate().type() == hou.parmTemplateType.Toggle:
                found.append((node, parm.name()))
    return found


def impact_scene(tag, kind):
    """A 1 kg box dropped on the ground with Impacts on, in Box3D or Bullet: (its network, the object's name, the
    Bullet toggles turned on)."""
    piece = {"size": (1, 1, 1), "center": (0, 1.5, 0), "attrs": {"computemass": 0, "mass": 1.0, "bounce": 0.0}}
    if kind == "box3d":
        net, _ = plain_scene(tag, [piece], ground={"bounce": 0.0}, data={"addimpact": 1})
        return net, "pieces", []
    path, _ = packed_boxes(tag + "_piece", [piece])
    dop = new_dopnet(tag)
    obj = packed_object(dop, "piece", path)
    ground = ground_object(dop, tag + "_ground", bounce=0.0)
    last = solver_for(kind, dop, merge(dop, [ground, obj]))
    solver = next(n for n in dop.children() if n.type().name() == "bulletrbdsolver")
    switches = impact_switches(obj, solver)
    for node, name in switches:
        set_parm(node, [name], 1)
    finish(dop, last)
    return dop, "piece", [name for _, name in switches]


def first_impact(kind):
    """The first Impacts record of a 1 kg box dropped on the ground (Add Impact Data on), or None
    with the reason: (frame, record, note)."""
    dop, obj, switches = impact_scene(f"impact_normal_{kind}", kind)
    note = "" if kind == "box3d" else f"switches turned on: {switches or 'none found'}"
    track = step(dop, 30, lambda sim, f: impact_records(sim, obj))
    frame = next((f for f in sorted(track) if track[f]), None)
    return (frame, track[frame][0], note) if frame is not None else (None, None, note)


def vector_field(record, word):
    """The first field whose name contains `word`, if it is a 3-vector: (name, value)."""
    for name, value in record.items():
        if word not in name.lower():
            continue
        try:
            vec = tuple(float(c) for c in value)  # a tuple, or a hou.Vector3
        except (TypeError, ValueError):
            continue
        if len(vec) == 3:
            return name, vec
    return None, None


def test_bullet_impact_normal():
    """The direction of the impact normal in Impacts data, for a box landing on the ground, in
    Box3D and in Bullet: the same way up or down (dot product above 0.9). The RBD Bullet Solver has no
    Impacts parameter, so this turns on any toggle with 'impact' in its name on the RBD Packed Object
    and the solver. INFO when Bullet writes no impacts that way or either has no normal."""
    recs, notes = {}, {}
    for kind in KINDS:
        _, rec, notes[kind] = first_impact(kind)
        recs[kind] = rec
    if recs["bullet"] is None or recs["box3d"] is None:
        return [Result("bullet_impact_normal", Result.INFO,
                       f"no impacts in 30 frames: Box3D {'yes' if recs['box3d'] else 'no'}, Bullet "
                       f"{'yes' if recs['bullet'] else 'no'} ({notes['bullet']}). Bullet has to be given Impacts "
                       "data some other way")]
    normals = {kind: vector_field(recs[kind], "normal") for kind in KINDS}
    if any(v[0] is None for v in normals.values()):
        return [Result("bullet_impact_normal", Result.INFO,
                       f"no normal field: Box3D fields {sorted(recs['box3d'])}, Bullet {sorted(recs['bullet'])}")]
    a, b = normals["box3d"][1], normals["bullet"][1]
    la, lb = math.sqrt(sum(c * c for c in a)), math.sqrt(sum(c * c for c in b))
    dot = sum(x * y for x, y in zip(a, b)) / (la * lb) if la > 1e-9 and lb > 1e-9 else float("nan")
    return [Result("bullet_impact_normal", Result.PASS if dot > 0.9 else Result.FAIL,
                   f"Box3D {normals['box3d'][0]} {tuple(round(c, 3) for c in a)}, Bullet {normals['bullet'][0]} "
                   f"{tuple(round(c, 3) for c in b)}, dot {dot:.2f}")]


def kinematic_push(kind, mover_first=True):
    """A piece with animated = 1 moved along x at 1 unit/s by a SOP Solver, pushing a box that sits
    1.6 away: (the kinematic piece's x, the box's x) after 2 s. mover_first: the SOP Solver comes
    before the physics solver in the Multiple Solver (else after it)."""
    pieces = [GROUND,
              {"size": (1, 1, 1), "center": (0, 0.5, 0), "attrs": {"active": 0, "animated": 1}},
              {"size": (1, 1, 1), "center": (1.6, 0.5, 0), "attrs": {"active": 1, "animated": 0}}]
    tag = f"kinematic_push_{kind}{'' if mover_first else '_after'}"
    if kind == "box3d":
        dop, names = plain_scene(tag, pieces)
        edit_each_step(dop, f'if (s@name == "{names[1]}") @P.x = @Time;', after=not mover_first)
    else:
        path, names = packed_boxes(tag, pieces)
        dop = new_dopnet(tag)
        obj = packed_object(dop, "pieces", path)
        mover = sop_solver(dop, f'if (s@name == "{names[1]}") @P.x = @Time;')
        physics = create(dop, "bulletrbdsolver", "bullet_solver")
        last = create(dop, "gravity", "gravity")
        last.setInput(0, multisolver(dop, obj, [mover, physics] if mover_first else [physics, mover]))
        finish(dop, last)
    final = step(dop, 49, lambda sim, f: packed_positions(sim, "pieces"))[49]
    return final[names[1]][0], final[names[2]][0]


def test_bullet_kinematic_push():
    """An animated = 1 piece (active = 0) moved by a SOP Solver pushes a free box, in Box3D and in
    Bullet: both follow the animation (x about 2 after 2 s, within 0.05) and push the box within
    0.3 of each other. Bullet is tried with the SOP Solver before and after it in the Multiple
    Solver, and the one that follows the animation is used."""
    t = 48 / hou.fps()
    box3d = kinematic_push("box3d")
    tried = {}
    for first in (True, False):
        tried[first] = kinematic_push("bullet", mover_first=first)
        if close(tried[first][0], t, 0.05):
            break
    bullet = tried[first]
    order = "before" if first else "after"
    ok = close(box3d[0], t, 0.05) and close(bullet[0], t, 0.05) and close(box3d[1], bullet[1], 0.3)
    tried_text = ", ".join(f"{'before' if k else 'after'}: kinematic x {v[0]:.2f}" for k, v in tried.items())
    return [Result("bullet_kinematic_push", Result.PASS if ok else Result.FAIL,
                   f"after {t:.2f} s: kinematic piece x Box3D {box3d[0]:.2f}, Bullet {bullet[0]:.2f} (animation "
                   f"{t:.2f}, SOP Solver {order} the Bullet solver); pushed box x Box3D {box3d[1]:.2f}, Bullet "
                   f"{bullet[1]:.2f}. Bullet tried: {tried_text}")]


def inactive_push(kind, bounce=None, speed=2.0, frames=25):
    """An RBD Object moved along x at `speed` by a Position DOP (Set Always), with a free RBD Object box 0.7 ahead
    of its face and no gravity: per frame, the pusher's and the box's centre x. kind "bullet": Create Active
    Object off in the RBD Bullet Solver; "box3d": the same in the Box3D Solver (a static collider); "kinematic":
    a Kinematic Box3D Data on it in the Box3D Solver. bounce: both objects' Bounce (None: the default)."""
    tag = f"inactive_push_{kind}" + ("" if bounce is None else f"_b{bounce}")
    dop = new_dopnet(tag)
    pusher = rbd_object(dop, "pusher", box_sop(f"{tag}_pusher", (0, 0, 0)))
    box = rbd_object(dop, "box", box_sop(f"{tag}_box", (1.2, 0, 0)))
    if bounce is not None:
        for node in (pusher, box):
            set_parm(node, ["bounce"], bounce)
    moved = pusher
    if kind == "kinematic":
        moved = box3d_data(dop, pusher, "pusher_data", bodytype=1, **({} if bounce is None else {"bounce": bounce}))
    else:
        set_parm(pusher, ["active"], 0)
    mover = create(dop, "position", "mover")
    mover.setInput(0, moved)
    set_menu_token(mover, ["parmop_t"], "always")
    mover.parm("tx").setExpression(f"($FF-1)/$FPS*{speed}")
    both = merge(dop, [mover, box])
    if kind == "bullet":
        last = create(dop, "bulletrbdsolver", "bullet_solver")  # no Gravity DOP after it
        last.setInput(0, both)
    else:
        last = box3d_solver(dop, both, gravity=(0, 0, 0))
    finish(dop, last)
    return step(dop, frames, lambda sim, f: (centroid(whole_object_points(sim, "pusher"))[0],
                                              centroid(whole_object_points(sim, "box"))[0]))


def _inactive_summary(kind, bounce, speed=2.0):
    runs = {k: inactive_push(k, bounce, speed) for k in (kind, "bullet")}
    out = {}
    for k, track in runs.items():
        (px, bx), (_, bx_prev) = track[25], track[24]
        out[k] = (px, bx, (bx - bx_prev) * hou.fps())
    text = ", ".join(f"{k}: pusher x {v[0]:.2f}, box x {v[1]:.2f}, box speed {v[2]:.2f}" for k, v in out.items())
    text += ". Box x by frame 5, 10, 15, 20, 25: " + "; ".join(
        f"{k} {[round(runs[k][f][1], 2) for f in (5, 10, 15, 20, 25)]}" for k in runs)
    return out[kind], out["bullet"], text


def test_bullet_kinematic_object_push():
    """A whole RBD Object with a Kinematic Box3D Data and an animated Position (a Position DOP at Set Always,
    2 m/s along x, no gravity) pushes a free box as Bullet's inactive RBD Object does. With Bounce 0 on both,
    after 1 s each pusher follows the animation (x 2, within 0.05), the box is within 0.2 of the same place and
    its speed within 0.3 m/s. With the default Bounce (0.5) the result is INFO."""
    a, b, text = _inactive_summary("kinematic", 0.0)
    ok = (close(a[0], 2.0, 0.05) and close(b[0], 2.0, 0.05) and close(a[1], b[1], 0.2)
          and close(a[2], b[2], 0.3))
    return [Result("bullet_kinematic_object_push", Result.PASS if ok else Result.FAIL,
                   f"Bounce 0, after 1 s ({text}); pusher expected at x 2.0"),
            Result("bullet_kinematic_object_push", Result.INFO,
                   f"default Bounce, after 1 s ({_inactive_summary('kinematic', None)[2]})")]


def test_bullet_inactive_push():
    """An RBD Object with Create Active Object off and an animated Position (a Position DOP at Set Always, no
    gravity, Bounce 0) carries a free box in front of it in Box3D as in Bullet, at 2 m/s and at 10 m/s: after
    1 s each pusher is on its animation (within 0.05), the box within 0.3 of where Bullet's is and its speed
    within 0.6 m/s. In Box3D it is a static collider driven as a kinematic body once it moves."""
    results = []
    for speed in (2.0, 10.0):
        a, b, text = _inactive_summary("box3d", 0.0, speed)
        ok = (close(a[0], speed, 0.05) and close(b[0], speed, 0.05) and close(a[1], b[1], 0.3)
              and close(a[2], b[2], 0.6))
        results.append(Result("bullet_inactive_push", Result.PASS if ok else Result.FAIL,
                              f"{speed:g} m/s, after 1 s ({text})"))
    return results


def test_bullet_hard_collisions():
    """Why Box3D's Hard (all) `force` reads less than the weight where Bullet's does not. A 1 kg cantilever (fixed piece
    at x 0, hanging piece's centre at x 1, Rest Length 0, weight 9.81 N) on a Hard line, its anchors at the shared face
    and at the fixed piece's centre, with Disable Collisions off (the default) and on. Box3D reads the joint's own force:
    with collisions off the pieces touch and friction at their shared face carries part of the weight, so it reads
    less (between 3 and 9 N), and with them on the pieces do not touch and it reads the weight (within 0.3 N). Bullet
    reads the weight either way (its `force` is the pieces' net force, not the joint's load)."""
    mass = {"computemass": 0, "mass": 1.0}
    rows, ok = [], True
    for label, point in (("the shared face", (0.5, 2.0, 0.0)), ("the fixed piece's centre", (0.0, 2.0, 0.0))):
        got = {}
        for kind in KINDS:
            for disabled in (0, 1):
                run = feedback_run("hard_collisions", kind, "hardconrel", {"constraint_type": "all"}, 36,
                                   packed_parms=mass, anchors=(point, point),
                                   conrel_parms={"restlength": 0.0, "disablecollisions": disabled})[36]
                got[kind, disabled] = run["force"] if run else None
        good = (None not in got.values() and 3.0 < got["box3d", 0] < 9.0 and close(got["box3d", 1], G, 0.3)
                and close(got["bullet", 0], G, 0.3) and close(got["bullet", 1], G, 0.3))
        ok = ok and good
        rows.append(f"anchor at {label}: Box3D {got['box3d', 0]:.2f} N with collisions between the pieces, "
                    f"{got['box3d', 1]:.2f} with them disabled; Bullet {got['bullet', 0]:.2f} and {got['bullet', 1]:.2f}")
    return [Result("bullet_hard_collisions", Result.PASS if ok else Result.FAIL,
                   "Hard (all) force of a 1 kg cantilever on frame 36 (the weight is 9.81 N; expected Box3D between 3 and "
                   "9 with collisions and the weight without, Bullet the weight): " + "; ".join(rows))]


PER_STEP_MOTION = ("airresist", "spinresist", "targetv", "targetw")  # zeroed after each solve, as `force`


def motion_run(kind, attrs, frames=72, spin=None, once=False):
    """One 1 kg box falling freely (nothing under it) with the drag / limit point attributes `attrs` (and an initial
    spin about z if `spin`), for `frames` frames at 24 per second: (its vertical speed, its spin about z) over the
    last frame, both as magnitudes. airresist, spinresist, targetv and targetw are inputs for one step in Bullet (it
    zeroes them after each solve, as `force`), so a SOP Solver writes them before the solver every frame, as a POP
    Drag would; the others are on the point."""
    # once: the attributes are on the point from the start and nothing writes them again.
    stays = {k: v for k, v in attrs.items() if once or k not in PER_STEP_MOTION}
    each = {k: v for k, v in attrs.items() if not once and k in PER_STEP_MOTION}
    piece = {"size": (1, 1, 1), "center": (0, 1000, 0), "attrs": dict(stays, active=1)}
    if spin is not None:
        piece["attrs"]["w"] = (0.0, 0.0, spin)
    vex = "".join(f"v@{k} = set({', '.join(str(c) for c in v)});" if isinstance(v, tuple) else f"f@{k} = {v};"
                  for k, v in each.items())
    if kind == "box3d":
        piece["attrs"].update(computemass=0, mass=1.0)
        dop, names = plain_scene(f"motion_{kind}", [piece])
        if each:
            edit_each_step(dop, vex)
    else:
        path, names = packed_boxes(f"motion_{kind}_pieces", [piece])
        dop = new_dopnet(f"motion_{kind}")
        obj = packed_object(dop, "pieces", path, keep_velocity=spin is not None, computemass=0, mass=1.0)
        if each:
            writer = sop_solver(dop, vex)
            last = create(dop, "gravity", "gravity")
            last.setInput(0, multisolver(dop, obj, [writer, create(dop, "bulletrbdsolver", "bullet_solver")]))
        else:
            last = solver_for(kind, dop, obj)
        finish(dop, last)

    def sample(sim, f):
        return packed_positions(sim, "pieces")[names[0]][1], packed_transform(sim, "pieces", names[0])

    track = step(dop, frames, sample)
    dy = abs(track[frames][0] - track[frames - 1][0]) * 24.0
    turned = rotation_angle(track[frames - 1][1], track[frames][1]) * 24.0 * math.pi / 180.0
    return dy, turned


def test_bullet_drag_limits():
    """The drag and speed limit point attributes (airresist, spinresist, drag, dragexp, targetv, speedmax, spinmax), as
    RBD Bullet Solver reads them, in both solvers. A 1 kg box falling freely: quadratic drag (airresist 2) ends at the
    speed where the drag is the weight, sqrt(g / 2); linear drag (dragexp 1, airresist 4) at g / 4; `drag` scales the
    resist (airresist 2, drag 2: sqrt(g / 4)); a target velocity moves the end speed to it plus that; speedmax caps
    the fall; a spinning box slowed by spinresist and capped by spinmax. airresist, spinresist, targetv and targetw are
    one-step inputs (Bullet zeroes them after each solve, as `force`), written every frame. Both solvers apply the drag
    as one implicit step of their own Substeps (Bullet 10, Box3D 2 here), so their end speeds differ by what that step
    size gives (up to 6 percent here, both below the formula). speedmax is applied after Box3D's step, so the speed the
    frame averages is a little over it (the gravity gained in a step, 0.2 m/s here). Passes when both solvers agree
    within 5 percent (0.2 m/s for the cap, 0.1 rad/s for the spin) and Box3D is within 8 percent of the formula."""
    g = G
    cases = (
        ("quadratic drag", {"airresist": 2.0}, None, math.sqrt(g / 2.0), "fall"),
        ("linear drag", {"airresist": 4.0, "dragexp": 1.0}, None, g / 4.0, "fall"),
        ("drag scales the resist", {"airresist": 2.0, "drag": 2.0}, None, math.sqrt(g / 4.0), "fall"),
        ("target velocity", {"airresist": 2.0, "targetv": (0.0, -3.0, 0.0)}, None, 3.0 + math.sqrt(g / 2.0), "fall"),
        ("speedmax", {"speedmax": 3.0}, None, 3.0, "fall"),
        ("spin drag", {"spinresist": 3.0}, 6.0, None, "spin"),
        ("spinmax", {"spinmax": 2.0}, 6.0, 2.0, "spin"),
    )
    rows, ok = [], True
    for label, attrs, spin, want, kind_of in cases:
        got = {kind: motion_run(kind, attrs, spin=spin) for kind in KINDS}
        if kind_of == "spin":
            a, b = got["box3d"][1], got["bullet"][1]
            good = abs(a - b) < 0.1 and (want is None or abs(a - want) < 0.1)
            rows.append(f"{label}: spin Box3D {a:.2f}, Bullet {b:.2f} rad/s" + (f" (expected {want:g})" if want else ""))
        else:
            a, b = got["box3d"][0], got["bullet"][0]
            good = abs(a - b) < 0.05 * max(b, 1e-6) + (0.2 if label == "speedmax" else 0.02)
            if kind_of == "fall" and want is not None:
                good = good and abs(a - want) < 0.08 * want
            rows.append(f"{label}: speed Box3D {a:.3f}, Bullet {b:.3f} m/s" + (f" (formula {want:.3f})" if want else ""))
        ok = ok and good
    # airresist on the point from the start, never written again: zeroed after the first solve in both, so the box
    # falls freely (about g * 3 s = 29 m/s) but for the first frame.
    once = {kind: motion_run(kind, {"airresist": 2.0}, once=True)[0] for kind in KINDS}
    good = all(v > 20.0 for v in once.values())
    ok = ok and good
    rows.append(f"airresist set once: speed Box3D {once['box3d']:.1f}, Bullet {once['bullet']:.1f} m/s (free fall: it is "
                "cleared after the first solve)")
    return [Result("bullet_drag_limits", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def accel_run(tag, kind, attrs, spin=False, frames=9):
    """A 1 m box with `attrs` (accelmax / angaccelmax) on ground of friction 1 and no bounce: landing (moving down at
    10 m/s from just above it) or, with `spin`, resting on it and spinning at 20 rad/s about y. Each frame's v.y and
    y (landing) or w.y (spinning) as the solver writes them."""
    box = {"size": (1, 1, 1), "center": (0, 0.5 if spin else 0.6, 0),
           "attrs": dict(attrs, active=1, bounce=0.0, friction=1.0 if spin else 0.5,
                         **({"w": (0.0, 20.0, 0.0)} if spin else {"v": (0.0, -10.0, 0.0)}))}
    ground = dict(GROUND, attrs=dict({k: -1.0 for k in attrs}, active=0, bounce=0.0, friction=1.0))
    if kind == "box3d":
        dop, names = plain_scene(tag, [box, ground])
    else:
        path, names = packed_boxes(tag + "_pieces", [box, ground])
        dop = new_dopnet(tag)
        finish(dop, solver_for(kind, dop, packed_object(dop, "pieces", path, keep_velocity=True)))

    def sample(sim, f):
        a = point_attributes(sim, "pieces", names[0], ["v", "w"])
        return a["w"][1] if spin else (a["v"][1], packed_positions(sim, "pieces")[names[0]][1])

    return step(dop, frames, sample)


def accel_damped_run(tag, attrs, spin):
    """Box3D only (Bullet reads no damping): a box falling freely with Box3D Data's Linear Damping 2, or spinning at 20
    rad/s about y with Angular Damping 2 and no gravity, with `attrs`. Its v.y or w.y after 1 s."""
    box = {"size": (1, 1, 1), "center": (0, 100, 0),
           "attrs": dict(attrs, active=1, **({"w": (0.0, 20.0, 0.0)} if spin else {}))}
    box["attrs"].update({"angulardamping": 2.0} if spin else {"lineardamping": 2.0})
    dop, names = plain_scene(tag, [box], gravity=(0, 0, 0) if spin else None)
    a = step(dop, 24, lambda sim, f: point_attributes(sim, "pieces", names[0], ["v", "w"]) if f == 24 else None)[24]
    return a["w"][1] if spin else a["v"][1]


def accel_joint_run(tag, kind, limit):
    """A box hanging beside a fixed one by a SideFX Hard (position) constraint, swinging down, with accelmax `limit`
    on it: its v.y on frames 18 and 24."""
    pieces = [{"size": (1, 1, 1), "center": (0, 2, 0), "attrs": {"active": 0, "accelmax": -1.0}},
              {"size": (1, 1, 1), "center": (1, 2, 0), "attrs": {"active": 1, "accelmax": limit}}]
    ported = kind == "box3d" and PORTED == "sop"
    path, names = (configured_boxes if ported else packed_boxes)(tag + "_pieces", pieces)
    lines = constraint_lines(tag + "_network", [(names[0], (0.5, 2, 0), names[1], (0.5, 2, 0), "Hard",
                                                 {"constraint_type": "position"})])
    if ported:
        dop = sop_joints(tag, path, lines, [("hardconrel", {})], {"constraint_type": "position"})
    else:
        dop = new_dopnet(tag)
        obj = packed_object(dop, "pieces", path)
        hard = create(dop, "hardconrel", "hard")
        net = create(dop, "constraintnetwork", "constraint_network")
        net.setInput(0, obj)
        set_parm(net, ["soppath", "constraintsoppath", "geosoppath"], lines)
        net.setInput(1, hard)
        finish(dop, solver_for(kind, dop, net))
    t = step(dop, 24, lambda sim, f: point_attributes(sim, "pieces", names[1], ["v"])["v"][1]
             if f in (18, 24) else None)
    return t[18], t[24]


def accel_chunk_run(tag, kind, light, heavy):
    """Two boxes glued side by side (1000 and 3000 kg, accelmax `light` and `heavy`) landing at 10 m/s: the chunk's
    v.y on frames 6 and 10."""
    base = {"active": 1, "density": 1000.0, "bounce": 0.0, "friction": 0.5, "v": (0.0, -10.0, 0.0)}
    pieces = [{"size": (1, 1, 1), "center": (-0.5, 0.6, 0), "attrs": dict(base, accelmax=light)},
              {"size": (1, 1, 1), "center": (0.5, 0.6, 0), "attrs": dict(base, accelmax=heavy, density=3000.0)},
              dict(GROUND, attrs=dict(base, active=0, accelmax=-1.0, v=(0.0, 0.0, 0.0)))]
    ported = kind == "box3d" and PORTED == "sop"
    path, names = (configured_boxes if ported else packed_boxes)(tag + "_pieces", pieces)
    lines = constraint_lines(tag + "_network", [(names[0], (0, 0.6, 0), names[1], (0, 0.6, 0), "Glue")])
    if ported:
        dop = sop_joints(tag, path, lines, [("glueconrel", {"strength": 1e12})])
    else:
        dop = new_dopnet(tag)
        obj = packed_object(dop, "pieces", path, keep_velocity=True)
        glue = create(dop, "glueconrel", "glue")
        set_parm(glue, ["strength"], 1e12)
        net = create(dop, "constraintnetwork", "constraint_network")
        net.setInput(0, obj)
        set_parm(net, ["soppath", "constraintsoppath", "geosoppath"], lines)
        net.setInput(1, glue)
        finish(dop, solver_for(kind, dop, net))
    t = step(dop, 10, lambda sim, f: point_attributes(sim, "pieces", names[0], ["v"])["v"][1]
             if f in (6, 10) else None)
    return t[6], t[10]


def test_bullet_accel_limits():
    """accelmax and angaccelmax (the most the constraints may change a body's velocity / spin, per second), as RBD
    Bullet Solver: after the step, so the step's motion is kept and only the velocity carried on is changed. A box
    landing at 10 m/s with accelmax 1, 10 and 100: the ground still holds it (y 0.5), but its v.y loses at most
    accelmax / 24 per frame to the contact (with 1 it keeps falling faster on paper; with 100 it reaches 0 within a few
    frames). A box spinning at 20 rad/s on rough ground with angaccelmax 1 and 10: friction slows it by at most
    angaccelmax / 24 per frame (without a limit it loses about 1.7 a frame). Then: Box3D's own damping is unchanged by
    the limits (it is no constraint), a box swinging on a Hard constraint is limited as in Bullet, and a glued chunk
    takes its pieces' smallest accelmax, as Bullet's. Passes when Box3D's v.y on frames 6 and 8
    is within 0.15 of Bullet's, its box within 0.01 of y 0.5 on frame 8, and its w.y on frame 9 within 0.1 (0.3 without
    a limit, the control: plain friction, which differs a little between the solvers), the damped velocities with and
    without the limits within 0.01, and the jointed box's and the chunk's v.y within 0.15 of Bullet's."""
    rows, ok = [], True
    for limit in (1.0, 10.0, 100.0):
        got = {kind: accel_run(f"accel_land_{int(limit)}_{kind}", kind, {"accelmax": limit}) for kind in KINDS}
        a, b = got["box3d"], got["bullet"]
        good = all(abs(a[f][0] - b[f][0]) < 0.15 for f in (6, 8)) and abs(a[8][1] - 0.5) < 0.01
        ok = ok and good
        rows.append(f"landing, accelmax {limit:g}: v.y on frames 6 and 8 Box3D {a[6][0]:.2f} {a[8][0]:.2f}, Bullet "
                    f"{b[6][0]:.2f} {b[8][0]:.2f}; Box3D's box at y {a[8][1]:.3f}")
    for limit in (None, 1.0, 10.0):
        attrs = {} if limit is None else {"angaccelmax": limit}
        got = {kind: accel_run(f"accel_spin_{int(limit or 0)}_{kind}", kind, attrs, spin=True) for kind in KINDS}
        a, b = got["box3d"][9], got["bullet"][9]
        ok = ok and abs(a - b) < (0.3 if limit is None else 0.1)
        rows.append(f"spinning, angaccelmax {'none' if limit is None else f'{limit:g}'}: w.y on frame 9 Box3D {a:.2f}, "
                    f"Bullet {b:.2f}")
    # Damping is not the constraints' change: Box3D's own damping (Bullet reads none) is the same with the limits.
    for spin, attrs, label in ((False, {"accelmax": 1.0}, "fall v.y"), (True, {"angaccelmax": 1.0}, "spin w.y")):
        free = accel_damped_run(f"accel_damped_{int(spin)}_free", {}, spin)
        held = accel_damped_run(f"accel_damped_{int(spin)}_held", attrs, spin)
        ok = ok and abs(free - held) < 0.01
        rows.append(f"Box3D damping, {label} after 1 s: {free:.3f} without the limit, {held:.3f} with it")
    # A joint's change is limited as a contact's.
    got = {kind: accel_joint_run(f"accel_joint_{kind}", kind, 2.0) for kind in KINDS}
    ok = ok and all(abs(a - b) < 0.15 for a, b in zip(got["box3d"], got["bullet"]))
    rows.append(f"hanging by a Hard constraint, accelmax 2: v.y on frames 18 and 24 Box3D "
                f"{got['box3d'][0]:.2f} {got['box3d'][1]:.2f}, Bullet {got['bullet'][0]:.2f} {got['bullet'][1]:.2f}")
    # A glued chunk takes its pieces' smallest limit, whichever piece has it.
    for light, heavy in ((5.0, 50.0), (50.0, 5.0)):
        got = {kind: accel_chunk_run(f"accel_chunk_{int(light)}_{kind}", kind, light, heavy) for kind in KINDS}
        ok = ok and all(abs(a - b) < 0.15 for a, b in zip(got["box3d"], got["bullet"]))
        rows.append(f"glued chunk landing, accelmax {light:g} / {heavy:g}: v.y on frames 6 and 10 Box3D "
                    f"{got['box3d'][0]:.2f} {got['box3d'][1]:.2f}, Bullet {got['bullet'][0]:.2f} "
                    f"{got['bullet'][1]:.2f}")
    return [Result("bullet_accel_limits", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def glued_motion_run(tag, kind, a, b, spin=None, frames=96):
    """Two 1 m boxes glued side by side (a Strength nothing breaks: in Box3D one Glue as One Body compound), the first
    1000 kg, the second 3000 kg, with the drag / limit point attributes `a` and `b`. Falling freely, or with `spin`
    about y and no gravity: (the fall speed, the spin) over the last frame. The one-step inputs are written every
    frame by a SOP Solver, as in motion_run."""
    def split(attrs):
        return ({k: v for k, v in attrs.items() if k not in PER_STEP_MOTION},
                {k: v for k, v in attrs.items() if k in PER_STEP_MOTION})
    (stay_a, each_a), (stay_b, each_b) = split(a), split(b)
    base = {"active": 1, "density": 1000.0}
    pieces = [{"size": (1, 1, 1), "center": (-0.5, 1000, 0), "attrs": dict(base, **stay_a)},
              {"size": (1, 1, 1), "center": (0.5, 1000, 0), "attrs": dict(base, **stay_b, density=3000.0)}]
    if spin is not None:
        for p in pieces:
            p["attrs"]["w"] = (0.0, spin, 0.0)
    def assign(k, v):
        return f"v@{k} = set({', '.join(str(c) for c in v)}); " if isinstance(v, tuple) else f"f@{k} = {v}; "

    def edits(names):
        return "".join(f'if (s@name == "{n}") {{ ' + "".join(assign(k, v) for k, v in d.items()) + "}\n"
                       for n, d in ((names[0], each_a), (names[1], each_b)) if d)

    if kind == "box3d" and PORTED != "dop":
        dop, names = sop_glue(tag, pieces, [(0, (0, 1000, 0), 1, (0, 1000, 0))], 1e12)
        if spin is not None:
            set_solver(dop, "gravity", (0, 0, 0))
        if edits(names):
            edit_each_step(dop, edits(names))
        return _glued_motion(dop, names, frames)
    path, names = packed_boxes(tag + "_pieces", pieces)
    dop = new_dopnet(tag)
    obj = packed_object(dop, "pieces", path, keep_velocity=spin is not None)
    glue = create(dop, "glueconrel", "glue")
    set_parm(glue, ["strength"], 1e12)
    net = create(dop, "constraintnetwork", "constraint_network")
    net.setInput(0, obj)
    set_parm(net, ["soppath", "constraintsoppath", "geosoppath"],
             constraint_lines(tag + "_network", [(names[0], (0, 1000, 0), names[1], (0, 1000, 0), "Glue")]))
    net.setInput(1, glue)
    vex = edits(names)
    if kind == "box3d":
        solver = box3d_solver(dop, None if vex else net, gravity=(0, 0, 0) if spin is not None else None)
        last = multisolver(dop, net, [sop_solver(dop, vex), solver]) if vex else solver
    else:
        solver = create(dop, "bulletrbdsolver", "bullet_solver")
        if vex:
            last = multisolver(dop, net, [sop_solver(dop, vex), solver])
        else:
            solver.setInput(0, net)
            last = solver
        if spin is None:
            gravity = create(dop, "gravity", "gravity")
            gravity.setInput(0, last)
            last = gravity
    finish(dop, last)
    return _glued_motion(dop, names, frames)


def _glued_motion(dop, names, frames):
    """glued_motion_run's result: the first piece's (fall speed, spin) over the last frame."""
    track = step(dop, frames, lambda sim, f: (packed_positions(sim, "pieces")[names[0]],
                                              packed_transform(sim, "pieces", names[0])))
    fall = abs(track[frames][0][1] - track[frames - 1][0][1]) * 24.0
    turned = rotation_angle(track[frames - 1][1], track[frames][1]) * 24.0 * math.pi / 180.0
    return fall, turned


def test_bullet_glue_drag_limits():
    """The drag and speed limit attributes on a glued chunk, which Bullet runs as one body: two boxes glued side by
    side, 1000 and 3000 kg, each with its own values. Bullet's chunk takes the drag weighted by mass, the smallest
    maximum and the largest minimum (airresist 4000 on the light box ends the fall at sqrt(4000 g / 1000), on the heavy
    one at sqrt(4000 g / 3000); speedmax 3 and 6 cap it at 3 either way; spinmax 1 and 3 at 1; spinmin 2 and 4 hold
    it at 4; dragexp, drag, targetv, targetw and spinresist are weighted by mass: dragexp 1 and 2 with airresist 4000 on
    both, drag 2 on the light box, a target velocity on the light box and 3 and 6, spinresist on the light and the heavy
    box, a target spin on the heavy box and 1 and 3 and 3 and 1). Box3D's Glue as One Body compound takes the same.
    A combined spinresist of 0.6 or more (1 and 0.5 give 0.625) leaves Bullet's spin all but gone after 4 s (0.008)
    and Box3D's at 0.355, the implicit step being Bullet's 10 Substeps against Box3D's 2, so the values keep it lighter.
    Passes when Box3D is within 5 percent of Bullet's end
    fall speed under drag, 0.2 of its capped speed (speedmax is applied after Box3D's step, as in bullet_drag_limits)
    and 0.1 rad/s of its spin."""
    cases = (
        ("airresist on the light box", {"airresist": 4000.0}, {}, None, "drag"),
        ("airresist on the heavy box", {}, {"airresist": 4000.0}, None, "drag"),
        ("speedmax 3 and 6", {"speedmax": 3.0}, {"speedmax": 6.0}, None, "cap"),
        ("speedmax 6 and 3", {"speedmax": 6.0}, {"speedmax": 3.0}, None, "cap"),
        ("spinmax 1 and 3", {"spinmax": 1.0}, {"spinmax": 3.0}, 6.0, "spin"),
        ("spinmin 2 and 4", {"spinmin": 2.0}, {"spinmin": 4.0}, 0.5, "spin"),
        ("dragexp 1 on the light box, 2 on the heavy", {"airresist": 4000.0, "dragexp": 1.0},
         {"airresist": 4000.0, "dragexp": 2.0}, None, "drag"),
        ("dragexp 1 on both", {"airresist": 4000.0, "dragexp": 1.0}, {"airresist": 4000.0, "dragexp": 1.0}, None,
         "drag"),
        ("drag 2 on the light box only", {"airresist": 4000.0, "drag": 2.0}, {"airresist": 4000.0, "drag": 1.0}, None,
         "drag"),
        ("targetv on the light box", {"airresist": 4000.0, "targetv": (0.0, -3.0, 0.0)}, {"airresist": 4000.0}, None,
         "drag"),
        ("targetv 3 and 6", {"airresist": 4000.0, "targetv": (0.0, -3.0, 0.0)},
         {"airresist": 4000.0, "targetv": (0.0, -6.0, 0.0)}, None, "drag"),
        ("spinresist 1 on the light box", {"spinresist": 1.0}, {}, 6.0, "spin"),
        ("spinresist 0.25 on the heavy box", {}, {"spinresist": 0.25}, 6.0, "spin"),
        ("targetw on the heavy box", {"spinresist": 300.0}, {"spinresist": 300.0, "targetw": (0.0, 2.0, 0.0)}, 6.0,
         "spin"),
        ("targetw 1 and 3", {"spinresist": 300.0, "targetw": (0.0, 1.0, 0.0)},
         {"spinresist": 300.0, "targetw": (0.0, 3.0, 0.0)}, 6.0, "spin"),
        ("targetw 3 and 1", {"spinresist": 300.0, "targetw": (0.0, 3.0, 0.0)},
         {"spinresist": 300.0, "targetw": (0.0, 1.0, 0.0)}, 6.0, "spin"),
    )
    rows, ok = [], True
    for i, (label, a, b, spin, what) in enumerate(cases):
        got = {kind: glued_motion_run(f"glue_motion_{i}_{kind}", kind, a, b, spin=spin) for kind in KINDS}
        if what == "spin":
            x, y = got["box3d"][1], got["bullet"][1]
            good = abs(x - y) < 0.1
            rows.append(f"{label}: spin Box3D {x:.3f}, Bullet {y:.3f} rad/s")
        else:
            x, y = got["box3d"][0], got["bullet"][0]
            good = abs(x - y) < (0.05 * y if what == "drag" else 0.2)
            rows.append(f"{label}: fall Box3D {x:.3f}, Bullet {y:.3f} m/s")
        ok = ok and good
    return [Result("bullet_glue_drag_limits", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def impact_track(kind, frames=90):
    """first_impact's scene (a 1 kg box dropped on the ground, Impacts on) over `frames` frames: {frame: (the
    simulation time, the records' time fields, the number of records)}."""
    dop, obj, _ = impact_scene(f"impact_fresh_{kind}", kind)

    def sample(sim, f):
        records = impact_records(sim, obj)
        times = [v for r in records for n, v in r.items() if "time" in n.lower() and isinstance(v, (int, float))]
        return sim.time(), times, len(records)

    return step(dop, frames, sample)


def test_bullet_impact_fresh():
    """Impacts data is fresh each step, which is how SIM_Impacts is meant to be used: a box dropped on the
    ground and left to rest for 3 s. Box3D's records on a frame must not be older than two frames (their
    time field, when they have one), and it must record on the landing frame. Bullet's record count per
    frame and the frames it records on are INFO beside it (Bullet needs its Impacts toggle found by name,
    see bullet_impact_normal)."""
    track = {kind: impact_track(kind) for kind in KINDS}
    frames = {kind: [f for f in sorted(t) if t[f][2]] for kind, t in track.items()}
    stale = [f for f, (now, times, _) in track["box3d"].items() if any(now - x > 2.0 / hou.fps() + 1e-6 for x in times)]
    has_time = any(t[1] for t in track["box3d"].values())
    ok = bool(frames["box3d"]) and not stale
    lines = []
    for kind in KINDS:
        most = max((t[2] for t in track[kind].values()), default=0)
        lines.append(f"{kind}: records on {len(frames[kind])} of {len(track[kind])} frames, first {frames[kind][:1]}, "
                     f"at most {most} per frame")
    return [Result("bullet_impact_fresh", Result.PASS if ok else Result.FAIL,
                   "; ".join(lines) + (f"; Box3D records older than 2 frames on frames {stale}" if stale else "")
                   + ("" if has_time else "; Box3D records have no time field, so their age was not checked"))]


def corner_cube_run(kind, strength, frames=36):
    """A 3 x 3 x 3 block of 1 m boxes glued to their neighbours (54 bonds), turned so a corner points down, its centre
    at y 4.5 over the ground, at Glue Strength `strength`: the bonds broken on the last frame."""
    turn = hou.hmath.buildRotate((45.0, 0.0, 35.264))
    centre = hou.Vector3(0.0, 4.5, 0.0)
    place = lambda v: hou.Vector3(v) * turn + centre  # noqa: E731
    cells = [(x, y, z) for x in (-1, 0, 1) for y in (-1, 0, 1) for z in (-1, 0, 1)]
    pieces = [{"size": (1, 1, 1), "center": tuple(place(c)), "rotate": (45.0, 0.0, 35.264), "attrs": {"active": 1}}
              for c in cells]
    pieces.append(dict(GROUND, attrs={"active": 0}))
    tag = f"glue_corner_{kind}_{int(strength)}"
    index = {c: i for i, c in enumerate(cells)}
    bonds = []
    for c, i in index.items():
        for axis in range(3):
            n = list(c)
            n[axis] += 1
            j = index.get(tuple(n))
            if j is not None:
                mid = tuple(place([(a + b) / 2.0 for a, b in zip(c, n)]))
                bonds.append((i, mid, j, mid))
    if kind == "box3d" and PORTED == "sop":
        dop, _ = sop_glue(tag, pieces, bonds, strength)
    else:
        path, names = packed_boxes(tag + "_pieces", pieces)
        dop = new_dopnet(tag)
        obj = packed_object(dop, "pieces", path)
        glue = create(dop, "glueconrel", "glue")
        set_parm(glue, ["strength"], strength)
        net = create(dop, "constraintnetwork", "constraint_network")
        net.setInput(0, obj)
        lines = [(names[a], pa, names[b], pb, "Glue") for a, pa, b, pb in bonds]
        set_parm(net, ["soppath", "constraintsoppath", "geosoppath"], constraint_lines(tag + "_network", lines))
        net.setInput(1, glue)
        finish(dop, solver_for(kind, dop, net))
    broken = step(dop, frames, lambda sim, f: broken_count(sim) if f == frames else None)[frames]
    keep_scene()
    for node in [n for n in hou.node("/obj").children() if n.name().startswith(tag)]:
        node.destroy()
    return broken


def test_bullet_glue_corner():
    """Glue against Bullet's on a block landing on a corner: a 3 x 3 x 3 glued block dropped corner first, at Strengths
    from 1e3 to 1e6, the bonds broken after 1.5 s in Bullet and in Box3D. Bullet breaks glue on an impulse estimate at
    every contact of the glued body, which Box3D's estimate follows. Passes when, at the highest Strength that Bullet's
    block breaks at, Box3D's breaks too, and at a Strength 10 times that one, Box3D's breaks no more than Bullet's (which
    then breaks none or few)."""
    strengths = (1e3, 1e4, 1e5, 1e6)
    rows = {kind: {st: corner_cube_run(kind, st) for st in strengths} for kind in ("bullet", "box3d")}
    broke = [st for st in strengths if (rows["bullet"][st] or 0) > 0]
    text = "; ".join(f"Strength {st:g}: Bullet {rows['bullet'][st]}, Box3D {rows['box3d'][st]}" for st in strengths)
    if not broke:
        return [Result("bullet_glue_corner", Result.INFO, text + " (Bullet's block breaks at none)")]
    top = max(broke)
    above = top * 10.0
    ok = (rows["box3d"][top] or 0) > 0 and (above not in rows["bullet"]
                                            or (rows["box3d"][above] or 0) <= max(rows["bullet"][above] or 0, 2))
    return [Result("bullet_glue_corner", Result.PASS if ok else Result.FAIL,
                   text + f" (bonds broken of 54; Bullet's highest breaking Strength {top:g})")]


def test_bullet_force_sampling():
    """A Force DOP's Sample Mode in both solvers. A Drag Force DOP (Scale Force 100) on a 2 x 2 x 2 box going 10 m/s along x, once per
    mode: RBD Bullet Solver samples every force at a point, so it slows the box the same with Point, Circle and Sphere;
    the Box3D Solver uses the mode, so Circle and Sphere (the force over the body's size) slow it more than Point, and
    its Point matches Bullet's. Passes when Bullet's three agree within 1 percent, the two Points within 5 percent, and
    Box3D's Circle and Sphere are more than 1.5 times its Point (the ratios in the message)."""
    lost = {}
    for kind in KINDS:
        for mode, label in ((1, "Point"), (2, "Circle"), (3, "Sphere")):
            tag = f"force_sampling_{kind}_{label.lower()}"
            path, names = packed_boxes(tag, [{"size": (2, 2, 2), "center": (0, 50, 0),
                                              "attrs": {"v": (10.0, 0.0, 0.0)}}])
            dop = new_dopnet(tag)
            obj = packed_object(dop, "piece", path, keep_velocity=True)
            solver = box3d_solver(dop, obj, gravity=(0, 0, 0)) if kind == "box3d" else solver_for(kind, dop, obj)
            drag = create(dop, "drag", "drag_force")
            drag.setInput(0, solver)
            set_parm(drag, ["samplemode"], mode)
            # At the default scale a step's change to v is a few float steps at 10 m/s: rounding hides the match.
            set_parm(drag, ["forcescale"], 100.0)
            finish(dop, drag)
            vx = step(dop, 7, lambda sim, f: point_attributes(sim, "piece", names[0], ["v"]))[7]["v"][0]
            lost[kind, label] = 10.0 - vx
    point = {kind: lost[kind, "Point"] for kind in KINDS}
    if min(point.values()) <= 1e-6:
        return [Result("bullet_force_sampling", Result.FAIL,
                       f"the drag barely slowed the box at Point: Box3D {point['box3d']:.2e}, "
                       f"Bullet {point['bullet']:.2e} m/s")]
    ratio = {(kind, label): lost[kind, label] / point[kind] for kind in KINDS for label in ("Circle", "Sphere")}
    bullet_same = all(abs(ratio["bullet", label] - 1.0) < 0.01 for label in ("Circle", "Sphere"))
    points_match = abs(point["box3d"] - point["bullet"]) < 0.05 * point["bullet"]
    box3d_sampled = all(ratio["box3d", label] > 1.5 for label in ("Circle", "Sphere"))
    ok = bullet_same and points_match and box3d_sampled
    return [Result("bullet_force_sampling", Result.PASS if ok else Result.FAIL,
                   f"speed lost at Point: Box3D {point['box3d']:.5f}, Bullet {point['bullet']:.5f} m/s; "
                   f"Circle and Sphere over Point: Bullet {ratio['bullet', 'Circle']:.2f} and "
                   f"{ratio['bullet', 'Sphere']:.2f} (expected 1), Box3D {ratio['box3d', 'Circle']:.2f} and "
                   f"{ratio['box3d', 'Sphere']:.2f} (expected over 1.5)")]


def glued_slabs_run(tag, kind, compound, bottom, top, ground, lift=0.0, v0=0.0, frames=72, substeps=None):
    """Two 2 x 0.5 x 2 slabs stacked and glued (a Strength nothing breaks), so only the bottom one touches the
    ground; `bottom`, `top`, `ground`: point attributes. Starts `lift` above the ground moving at v0 along x. The
    bottom slab's position per frame. compound, substeps: the Box3D Solver's Glue as One Body and Substeps."""
    slab = (2.0, 0.5, 2.0)
    pieces = [{"size": slab, "center": (0, 0.25 + lift, 0), "attrs": dict(bottom, active=1, v=(v0, 0.0, 0.0))},
              {"size": slab, "center": (0, 0.75 + lift, 0), "attrs": dict(top, active=1, v=(v0, 0.0, 0.0))},
              dict(GROUND, attrs=dict(ground, active=0))]
    mid = (0, 0.5 + lift, 0)
    solver_parms = {"gluecompound": int(compound), "bouncethreshold": 0.1}
    if substeps:
        solver_parms["substeps"] = substeps
    if kind == "box3d" and PORTED == "sop":
        dop, names = sop_glue(tag, pieces, [(0, mid, 1, mid)], 1e12, parms=solver_parms)
    else:
        path, names = packed_boxes(tag + "_pieces", pieces)
        dop = new_dopnet(tag)
        obj = packed_object(dop, "pieces", path, keep_velocity=True)
        glue = create(dop, "glueconrel", "glue")
        set_parm(glue, ["strength"], 1e12)
        net = create(dop, "constraintnetwork", "constraint_network")
        net.setInput(0, obj)
        set_parm(net, ["soppath", "constraintsoppath", "geosoppath"],
                 constraint_lines(tag + "_network", [(names[0], mid, names[1], mid, "Glue")]))
        net.setInput(1, glue)
        solver = solver_for(kind, dop, net)
        if kind == "box3d":
            for parm, value in solver_parms.items():
                set_parm(solver, [parm], value)
        finish(dop, solver)
    return step(dop, frames, lambda sim, f: packed_positions(sim, "pieces")[names[0]])


def test_bullet_glue_materials():
    """A glued chunk's friction and bounce. Bullet runs a glue cluster as one body with the pieces' friction and bounce
    weighted by their mass, so a chunk of two stacked slabs (bottom friction 0.2 / bounce 0.2, top 1.0 / 0.8 and 3
    times as dense) slides and bounces with 0.8 and 0.65, not with the bottom slab's values, though only that one
    touches the ground. Friction from how far it slides from 3 m/s on ground of friction 1, bounce from its rebound
    dropped 2 m on ground of bounce 1. Box3D gives the same average to the one body of Glue as One Body (on welds each
    piece keeps its own, so it is not run). Then two slabs side by side, glued, sliding, with the bond taken out of the
    network mid-slide: each slab
    goes back to its own friction (the slippery one slides on, the grippy one stops), so they end where Bullet's do.
    Passes when each Box3D run is within 0.05 of Bullet's friction, 0.08 of its bounce (Bullet's bounce reads a little
    over the rule, as in bullet_mixing) and 0.05 of where its slabs end."""
    runs = (("bullet", False), ("box3d", True))
    base = {"density": 1000.0}
    bottom, top = dict(base, friction=0.2, bounce=0.2), dict(base, friction=1.0, bounce=0.8, density=3000.0)
    v0, height = 3.0, 2.0

    def friction(kind, compound):
        t = glued_slabs_run(f"glue_mat_slide_{kind}_{int(compound)}", kind, compound, dict(bottom, bounce=0.0),
                            dict(top, bounce=0.0), dict(base, friction=1.0, bounce=0.0), v0=v0)
        d = t[72][0]
        return v0 * v0 / (2 * G * d) if d > 1e-6 else float("inf")

    def bounce(kind, compound):
        t = glued_slabs_run(f"glue_mat_drop_{kind}_{int(compound)}", kind, compound, dict(bottom, friction=0.5),
                            dict(top, friction=0.5), dict(base, friction=0.5, bounce=1.0), lift=height)
        y = {f: p[1] - 0.25 for f, p in t.items()}
        frames = sorted(y)
        impact = next((f for f in frames[1:] if y[f] > y[f - 1] + 1e-5), None)
        if impact is None:
            return 0.0
        return math.sqrt(max(max(y[f] for f in frames if impact <= f <= impact + 40), 0.0) / height)

    def apart(kind, compound):
        """Two slabs side by side, glued, sliding along +x at 4 m/s (friction 0.2 in front, 1.0 and 3 times as dense
        behind), the bond taken out of the network from frame 7: where each ends on frame 48."""
        tag = f"glue_mat_apart_{kind}_{int(compound)}"
        slab = (1.0, 0.5, 2.0)
        moving = dict(base, bounce=0.0, active=1, v=(4.0, 0.0, 0.0))
        pieces = [
            {"size": slab, "center": (0.5, 0.25, 0), "attrs": dict(moving, friction=0.2)},
            {"size": slab, "center": (-0.5, 0.25, 0), "attrs": dict(moving, friction=1.0, density=3000.0)},
            dict(GROUND, attrs=dict(base, bounce=0.0, friction=1.0, active=0, v=(0.0, 0.0, 0.0)))]
        mid = (0, 0.25, 0)

        def cut_from_frame_7(network):
            lines = hou.node(network)
            cut = lines.parent().createNode("attribwrangle", "cut")
            cut.setInput(0, lines)
            set_parm(cut, ["class"], 1)
            set_parm(cut, ["snippet"], "if (@Frame >= 7) removeprim(0, @primnum, 1);")
            display(cut)
            return cut.path()

        if kind == "box3d" and PORTED == "sop":
            # The Solver SOP reads its constraints once unless Overwrite with SOP is on.
            dop, names = sop_glue(tag, pieces, [(0, mid, 1, mid)], 1e12, network_edit=cut_from_frame_7,
                                  parms={"gluecompound": int(compound), "constraint_reloadfromsops": 1})
        else:
            path, names = packed_boxes(tag + "_pieces", pieces)
            dop = new_dopnet(tag)
            obj = packed_object(dop, "pieces", path, keep_velocity=True)
            glue = create(dop, "glueconrel", "glue")
            set_parm(glue, ["strength"], 1e12)
            lines = constraint_lines(tag + "_network", [(names[0], mid, names[1], mid, "Glue")])
            net = create(dop, "constraintnetwork", "constraint_network")
            net.setInput(0, obj)
            set_parm(net, ["soppath", "constraintsoppath", "geosoppath"], cut_from_frame_7(lines))
            net.setInput(1, glue)
            solver = solver_for(kind, dop, net)
            if kind == "box3d":
                set_parm(solver, ["gluecompound"], int(compound))
            finish(dop, solver)
        end = step(dop, 48, lambda sim, f: packed_positions(sim, "pieces") if f == 48 else None)[48]
        return end[names[0]][0], end[names[1]][0]

    mu = {(k, c): friction(k, c) for k, c in runs}
    e = {(k, c): bounce(k, c) for k, c in runs}
    x = {(k, c): apart(k, c) for k, c in runs}
    ref = ("bullet", False)
    ok = all(abs(mu[r] - mu[ref]) < 0.05 and abs(e[r] - e[ref]) < 0.08
             and all(abs(a - b) < 0.05 for a, b in zip(x[r], x[ref])) for r in runs[1:])

    def name(r):
        return "Bullet" if r == ref else "Box3D"

    return [Result("bullet_glue_materials", Result.PASS if ok else Result.FAIL,
                   "friction " + ", ".join(f"{name(r)} {mu[r]:.3f}" for r in runs) + " (mass-weighted 0.80); bounce "
                   + ", ".join(f"{name(r)} {e[r]:.3f}" for r in runs) + " (mass-weighted 0.65); bond removed "
                   "mid-slide, where the slippery and grippy slabs end: "
                   + ", ".join(f"{name(r)} {x[r][0]:.2f} and {x[r][1]:.2f}" for r in runs)
                   + " (expected within 0.05 of Bullet: each slab back on its own friction)")]


TESTS = {
    "bullet_glue_materials": test_bullet_glue_materials,
    "bullet_glue_corner": test_bullet_glue_corner,
    "bullet_force_sampling": test_bullet_force_sampling,
    "bullet_hard_collisions": test_bullet_hard_collisions,
    "bullet_impact_fresh": test_bullet_impact_fresh,
    "bullet_drag_limits": test_bullet_drag_limits,
    "bullet_glue_drag_limits": test_bullet_glue_drag_limits,
    "bullet_accel_limits": test_bullet_accel_limits,
    "bullet_impact_normal": test_bullet_impact_normal,
    "bullet_kinematic_push": test_bullet_kinematic_push,
    "bullet_kinematic_object_push": test_bullet_kinematic_object_push,
    "bullet_inactive_push": test_bullet_inactive_push,
}
