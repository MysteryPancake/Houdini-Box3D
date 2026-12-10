"""Glue as One Body in Houdini: `compound_id`, a kinematic piece pushing, carrying and toppling glued pieces, and many
small compounds at once. The C++ side of the first of these is `core_compound`; these run the whole solver."""

import itertools
import math
import time

import hou
from b3dtest import (
    box3d_data,
    GROUND,
    constraint_lines,
    create,
    find_network_geometry,
    finish,
    multisolver,
    new_dopnet,
    new_geo,
    packed_boxes,
    packed_object,
    packed_positions,
    Result,
    set_parm,
    solver_for,
    sop_solver,
    step,
)
from checks_constraints import broken_count, hanging_pair
from checks_output import impact_records
from checks_sop_common import configured_boxes, data_name, edit_each_step, PORTED, set_solver, sop_glue, sop_joints

_COUNTER = itertools.count()


def tag(prefix):
    return f"{prefix}_{next(_COUNTER)}"


def glue_scene(name, pieces, lines, strength, compound=True, keep_velocity=False, packed_parms=None, impacts=False,
               export_shapes=False, touch=False, kind="dop"):
    """A DOP network of packed boxes joined by Glue lines. pieces: as packed_boxes. lines: (piece index, point, piece
    index, point) each, the Glue's Strength `strength`. compound: the solver's Glue as One Body. impacts: Add Impact Data
    on the pieces. export_shapes: the solver's Export Collision Shapes. touch: Add Touch Data on the pieces. kind "sop": in
    the Solver SOP (sop_glue), where a SopNet stands for dop and packed_parms are point attributes. Returns (dop, piece
    names)."""
    if kind == "sop":
        parms = {"gluecompound": 1 if compound else 0}
        for parm, on in (("addimpact", impacts), ("touchevents", touch), ("exportshapes", export_shapes)):
            if on:
                parms[parm] = 1
        return sop_glue(name, pieces, lines, strength, parms=parms, piece_attrs=packed_parms)
    dop = new_dopnet(name)
    path, names = packed_boxes(name + "_pieces", pieces)
    obj = packed_object(dop, "pieces", path, keep_velocity=keep_velocity, **(packed_parms or {}))
    if impacts or touch:
        obj = box3d_data(dop, obj, "data", addimpact=1 if impacts else 0, touchevents=1 if touch else 0)
    glue = create(dop, "glueconrel", "glue")
    set_parm(glue, ["strength"], strength)
    spec = [(names[a], pa, names[b], pb, "Glue") for a, pa, b, pb in lines]
    net = create(dop, "constraintnetwork", "constraint_network")
    net.setInput(0, obj)
    set_parm(net, ["soppath", "constraintsoppath", "geosoppath"], constraint_lines(name + "_network", spec))
    net.setInput(1, glue)
    solver = solver_for("box3d", dop, net)
    set_parm(solver, ["gluecompound"], 1 if compound else 0)
    if export_shapes:
        set_parm(solver, ["exportshapes"], 1)
    finish(dop, solver)
    return dop, names


def kinematic_glue_scene(kind, name, pieces, lines, strength, mover_x, compound=True):
    """glue_scene with the last piece's x set to the VEX expression `mover_x` every step by a SOP Solver: on the ported
    solver (any kind but bullet; compound: Glue as One Body), or on RBD Bullet Solver, a DOP network with the SOP Solver
    after it. Returns (net, piece names)."""
    if kind != "bullet":
        dop, names = glue_scene(name, pieces, lines, strength, compound=compound, kind=PORTED)
        edit_each_step(dop, f'if (s@name == "{names[-1]}") @P.x = {mover_x};')
        return dop, names
    dop = new_dopnet(name)
    path, names = packed_boxes(name + "_pieces", pieces)
    obj = packed_object(dop, "pieces", path)
    glue = create(dop, "glueconrel", "glue")
    set_parm(glue, ["strength"], strength)
    net = create(dop, "constraintnetwork", "constraint_network")
    net.setInput(0, obj)
    set_parm(net, ["soppath", "constraintsoppath", "geosoppath"], constraint_lines(
        name + "_network", [(names[a], pa, names[b], pb, "Glue") for a, pa, b, pb in lines]))
    net.setInput(1, glue)
    mover = sop_solver(dop, f'if (s@name == "{names[-1]}") @P.x = {mover_x};')
    last = create(dop, "gravity", "gravity")
    last.setInput(0, multisolver(dop, net, [create(dop, "bulletrbdsolver", "bullet_solver"), mover]))
    finish(dop, last)
    return dop, names


def compound_ids(sim, f):
    """The `compound_id` of every point of the pieces object, in point order (None: the attribute does not exist)."""
    geo = sim.findObject("pieces").geometry()
    if geo.findPointAttrib("compound_id") is None:
        return None
    return [p.attribValue("compound_id") for p in geo.points()]


def test_glue_compound_id():
    """`compound_id` on the points of glued pieces run as one body, with Write Compound IDs on: the lowest point number
    in the compound for each piece of it (a row of 3 boxes glued together reads 0, 0, 0) and -1 for a loose one (a
    fourth box) and the ground. Off, the attribute does not exist. A 1000 kg box thrown at 10 m/s into a pair of glued
    boxes (a Strength of 2e4, which the resting pair holds) finds them in one compound before it arrives and leaves
    them in it: the hit does not break the bond. With a Strength of 1e3 the resting pair's own
    weight is a hit that breaks the bond, so they read -1 throughout."""
    rows, ok = [], True
    row = [{"size": (1, 1, 1), "center": (0.5 + i, 0.5, 0), "attrs": {"active": 1}} for i in range(3)]
    loose = {"size": (1, 1, 1), "center": (8.5, 0.5, 0), "attrs": {"active": 1}}
    lines = [(0, (1.0, 0.5, 0.0), 1, (1.0, 0.5, 0.0)), (1, (2.0, 0.5, 0.0), 2, (2.0, 0.5, 0.0))]
    for on in (True, False):
        dop, _names = glue_scene(tag("glue_cid"), row + [loose, GROUND], lines, 1e12, kind=PORTED)
        set_solver(dop, "compoundids", 1 if on else 0)
        got = step(dop, 6, compound_ids)[6]
        good = got is None if not on else got is not None and got[:5] == [0, 0, 0, -1, -1]
        ok = ok and good
        rows.append(f"{'on' if on else 'off'}: {got} ({'ok' if good else 'wrong'})")
    pieces = [{"size": (1, 1, 1), "center": (1.5, 0.5, 0), "attrs": {"active": 1}},
              {"size": (1, 1, 1), "center": (2.5, 0.5, 0), "attrs": {"active": 1}},
              {"size": (1, 1, 1), "center": (-4.5, 0.5, 0), "attrs": {"v": (10.0, 0.0, 0.0)}}, GROUND]
    for strength, want in ((2e4, [0, 0]), (1e3, [-1, -1])):
        dop, _names = glue_scene(tag("glue_cid_hit"), pieces, [(0, (2.0, 0.5, 0.0), 1, (2.0, 0.5, 0.0))], strength,
                                 keep_velocity=True, kind=PORTED)
        set_solver(dop, "compoundids", 1)
        track = step(dop, 24, compound_ids)
        before = track[4][:2] if track[4] else None
        after = track[24][:2] if track[24] else None
        good = before == want and after == want
        ok = ok and good
        rows.append(f"hit pair at Strength {strength:g}: {before} on frame 4, {after} on frame 24 "
                    f"({'ok' if good else 'wrong'}; expected {want} on both)")
    return [Result("glue_compound_id", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def pusher_run(strength, compound, frames, speed):
    """A row of 4 glued boxes (1000 kg each) on the ground and a kinematic piece (animated, moved along x at `speed` by a
    SOP Solver) 2.5 m behind it. Returns (the row's x on the last frame, the kinematic piece's x, broken lines)."""
    pieces = [dict(GROUND, attrs={"active": 0, "animated": 0})]
    pieces += [{"size": (1, 1, 1), "center": (float(i), 0.5, 0), "attrs": {"active": 1, "animated": 0}}
               for i in range(4)]
    pieces += [{"size": (1, 1, 1), "center": (-2.5, 0.5, 0), "attrs": {"active": 0, "animated": 1}}]
    lines = [(1 + i, (i + 0.5, 0.5, 0.0), 2 + i, (i + 0.5, 0.5, 0.0)) for i in range(3)]
    dop, names = glue_scene(tag("glue_pusher"), pieces, lines, strength, compound=compound, kind=PORTED)
    edit_each_step(dop, f'if (s@name == "{names[5]}") @P.x = -2.5 + {speed} * @Time;')

    def look(sim, f):
        if f != frames:
            return None
        pos = packed_positions(sim, "pieces")
        return [pos[n][0] for n in names[1:5]], pos[names[5]][0], broken_count(sim) or 0

    return step(dop, frames, look)[frames]


def topple_run(kind, speed):
    """A kinematic piece (animated, moved along x at `speed`) hits the top of a column of 4 glued boxes (Strength 5e3,
    whose resting weight breaks one bond in Bullet), `kind` compound (Glue as One Body), welds (it off) or bullet (RBD Bullet Solver).
    Returns {frame: bonds broken} for frames 2, 24 and 48, "all" (the first frame all 3 are broken, or None) and "pos"
    (the boxes' x and y on frame 24)."""
    pieces = [dict(GROUND, attrs={"active": 0, "animated": 0})]
    pieces += [{"size": (1, 1, 1), "center": (0.0, 0.5 + i, 0), "attrs": {"active": 1, "animated": 0}}
               for i in range(4)]
    pieces += [{"size": (1, 1, 1), "center": (-2.5, 3.5, 0), "attrs": {"active": 0, "animated": 1}}]
    lines = [(1 + i, (0.0, 1.0 + i, 0.0), 2 + i, (0.0, 1.0 + i, 0.0)) for i in range(3)]
    dop, names = kinematic_glue_scene(kind, tag(f"glue_topple_{kind}"), pieces, lines, 5e3,
                                      f"-2.5 + {speed} * @Time", compound=kind == "compound")

    def look(sim, f):
        pos = packed_positions(sim, "pieces")
        return broken_count(sim) or 0, [(pos[n][0], pos[n][1]) for n in names[1:5]] if f == 24 else None

    track = step(dop, 48, look)
    out = {f: track[f][0] for f in (2, 24, 48)}
    out["all"] = next((f for f in sorted(track) if track[f][0] >= 3), None)
    out["pos"] = track[24][1]
    return out


def test_glue_compound_kinematic():
    """A kinematic piece (animated, moved along x at 3 m/s by a SOP Solver) and glued pieces, with Glue as One Body on
    and off. (1) It pushes a row of 4 glued boxes (1000 kg each) standing on the ground. At a Strength that never breaks
    them the row is pushed along as one: after 2 s the first box is 1 m ahead of the pusher and the others 1 m apart
    (within 0.3), nothing breaks, and the two modes agree within 0.3. At a Strength of 1 the pusher, which has no
    momentum limit, breaks every bond in both modes (it does not stall against the compound, nor is it thrown back: it
    keeps the animation within 0.05), and every box ends ahead of it, the mean of the row within 1.5 m between the
    modes. (2) Two boxes glued in a row to a kinematic piece: a bond to a body that does not simulate has a side that
    never moves, so the group is not made one body, and the boxes are carried: the first is 1 m and the second 2 m from
    the kinematic piece (within 0.3), nothing breaks. (3) The piece hits the top of a column of 4 glued boxes (a Strength
    of 5e3, at which the resting weight breaks one bond by frame 2): as one body one bond goes by frame 2, as RBD Bullet
    Solver's does; on welds, where a piece's hits are its own and not the group's, two by frame 24 and the third by 48.
    When all 3 go as one body is INFO."""
    original = hou.fps()
    hou.setFps(24)
    results = []
    speed, frames = 3.0, 48
    try:
        # (1) pushed
        runs = {(label, compound): pusher_run(strength, compound, frames, speed)
                for label, strength in (("strong", 1e12), ("weak", 1.0)) for compound in (True, False)}
        want_pusher = -2.5 + speed * ((frames - 1) / hou.fps())  # @Time of the last frame
        rows, ok = [], True
        for label in ("strong", "weak"):
            (on, p_on, b_on), (off, p_off, b_off) = runs[(label, True)], runs[(label, False)]
            good = abs(p_on - want_pusher) < 0.05 and abs(p_off - want_pusher) < 0.05
            if label == "strong":
                good = good and b_on == 0 and b_off == 0
                for row, pusher in ((on, p_on), (off, p_off)):
                    good = good and all(abs(row[i] - (row[0] + i)) < 0.3 for i in range(4))
                    good = good and abs(row[0] - (pusher + 1.0)) < 0.3
                good = good and all(abs(a - b) < 0.3 for a, b in zip(on, off))
            else:
                good = good and b_on == 3 and b_off == 3
                good = good and min(on) > p_on and min(off) > p_off
                good = good and abs(sum(on) / 4 - sum(off) / 4) < 1.5
            ok = ok and good
            rows.append(f"{label}: one body row {[round(x, 2) for x in on]}, pusher {p_on:.2f}, {b_on} broken; welds row "
                        f"{[round(x, 2) for x in off]}, pusher {p_off:.2f}, {b_off} broken ({'ok' if good else 'WRONG'})")
        results.append(Result("glue_compound_kinematic", Result.PASS if ok else Result.FAIL,
                              "pushed: " + "; ".join(rows)))

        # (2) carried
        pieces = [dict(GROUND, attrs={"active": 0, "animated": 0}),
                  {"size": (1, 1, 1), "center": (0.0, 0.5, 0), "attrs": {"active": 0, "animated": 1}},
                  {"size": (1, 1, 1), "center": (1.0, 0.5, 0), "attrs": {"active": 1, "animated": 0}},
                  {"size": (1, 1, 1), "center": (2.0, 0.5, 0), "attrs": {"active": 1, "animated": 0}}]
        lines = [(1, (0.5, 0.5, 0.0), 2, (0.5, 0.5, 0.0)), (2, (1.5, 0.5, 0.0), 3, (1.5, 0.5, 0.0))]
        rows, ok = [], True
        for compound in (True, False):
            dop, names = glue_scene(tag("glue_carry"), pieces, lines, 1e12, compound=compound, kind=PORTED)
            edit_each_step(dop, f'if (s@name == "{names[1]}") @P.x = {speed} * @Time;')

            def look(sim, f, names=names):
                if f != frames:
                    return None
                pos = packed_positions(sim, "pieces")
                return pos[names[1]][0], pos[names[2]][0], pos[names[3]][0], broken_count(sim) or 0

            k, b, c, broken = step(dop, frames, look)[frames]
            want = speed * (frames - 1) / hou.fps()
            good = abs(k - want) < 0.05 and abs(b - k - 1.0) < 0.3 and abs(c - k - 2.0) < 0.3 and broken == 0
            ok = ok and good
            rows.append(f"{'one body' if compound else 'welds'}: kinematic {k:.2f} (animation {want:.2f}), boxes "
                        f"{b - k:+.2f} and {c - k:+.2f} from it, {broken} broken ({'ok' if good else 'WRONG'})")
        results.append(Result("glue_compound_kinematic", Result.PASS if ok else Result.FAIL,
                              "carried: " + "; ".join(rows)))

        # (3) toppled
        runs = {kind: topple_run(kind, speed) for kind in ("compound", "welds", "bullet")}
        welds, bullet, compound = runs["welds"], runs["bullet"], runs["compound"]
        ok = compound[2] == bullet[2] and welds[24] == 2 and welds[48] == 3
        results.append(Result("glue_compound_kinematic", Result.PASS if ok else Result.FAIL,
                              f"toppled: broken on frame 2 as one body {compound[2]} (RBD Bullet Solver {bullet[2]}); on "
                              f"welds on frame 2 {welds[2]}, 24 {welds[24]}, 48 {welds[48]} (RBD Bullet Solver "
                              f"{bullet[2]}, {bullet[24]}, {bullet[48]}; expected Bullet's count on frame 2 as one body, "
                              f"and 2 and 3 on welds by frames 24 and 48)"))
        gap = max(max(abs(a - b) for a, b in zip(p, q)) for p, q in zip(compound["pos"], welds["pos"]))
        results.append(Result("glue_compound_kinematic", Result.INFO,
                              f"toppled, as one body: broken on frame 2 {compound[2]}, 24 {compound[24]}, 48 {compound[48]} "
                              f"(first frame with all 3: {compound['all']}, welds {welds['all']}), the boxes differ from the "
                              f"welds' by at most {gap:.3f} m on frame 24"))
    finally:
        hou.setFps(original)
    return results


def kinematic_hit_broken(kind, strength, speed):
    """Glue bonds broken on frame 40 when a kinematic piece (animated, moved along x at `speed` by a SOP Solver) pushes two
    glued boxes standing in a row (1 kg each) end-on, in Box3D (`kind` box3d, Glue as One Body on) or RBD Bullet Solver."""
    pieces = [dict(GROUND, attrs={"active": 0, "animated": 0}),
              {"size": (1, 1, 1), "center": (0.0, 0.5, 0), "attrs": {"active": 1, "animated": 0}},
              {"size": (1, 1, 1), "center": (1.0, 0.5, 0), "attrs": {"active": 1, "animated": 0}},
              {"size": (1, 1, 1), "center": (-2.5, 0.5, 0), "attrs": {"active": 0, "animated": 1}}]
    dop, _names = kinematic_glue_scene(kind, tag(f"glue_kinhit_{kind}"), pieces,
                                       [(1, (0.5, 0.5, 0.0), 2, (0.5, 0.5, 0.0))], strength,
                                       f"-2.5 + {speed} * @Time")
    return step(dop, 40, lambda sim, f: (broken_count(sim) or 0) if f == 40 else None)[40]


def test_glue_kinematic_hit():
    """RBD Bullet Solver's Glue counts nothing of a kinematic piece's push, however fast: a piece moved along x by a SOP Solver
    into two glued boxes (1 kg each) breaks their bond at a Strength of 4e3 and not at 8e3, at 3 and at 6 m/s alike. Box3D
    does the same (it leaves a kinematic body's contacts out of the hits and the estimate), where counting them broke
    the bond up to 2e4 at 3 m/s and up to 1e5 at 6."""
    original = hou.fps()
    hou.setFps(24)
    rows, ok = [], True
    try:
        for speed in (3.0, 6.0):
            for strength, want in ((4e3, 1), (8e3, 0)):
                got = {kind: kinematic_hit_broken(kind, strength, speed) for kind in ("box3d", "bullet")}
                good = got["box3d"] == want and got["bullet"] == want
                ok = ok and good
                rows.append(f"{speed:g} m/s, Strength {strength:g}: broken Box3D {got['box3d']}, Bullet {got['bullet']}"
                            f"{'' if good else ' (WRONG)'}")
    finally:
        hou.setFps(original)
    return [Result("glue_kinematic_hit", Result.PASS if ok else Result.FAIL,
                   "; ".join(rows) + " (expected 1 at 4e3 and 0 at 8e3 in both)")]


def test_glue_compound_many_groups():
    """Many small glued groups at once. 400 groups of 3 boxes (1000 kg each, Glue between neighbours, a Strength that never
    breaks them) on a 20 x 20 grid 4 m apart, dropped 1.5 m on the ground without bounce, with Glue as One Body on and
    off. With it on every group is its own compound (Write Compound IDs shows `compound_id`: 400 different numbers, the
    three pieces of a group sharing theirs) and with it off none is. Both ways every box lands on the ground and
    stays where its group put it (y 0.5 and its x within 0.05 of the start, nothing broken) and the two modes agree
    within 0.05. INFO: the seconds each took from frame 2 to 36."""
    original = hou.fps()
    hou.setFps(24)
    side, per, frames = 20, 3, 36
    pieces = [{"size": (100, 1, 100), "center": (0, -0.5, 0), "attrs": {"active": 0}}]
    lines = []
    for gz in range(side):
        for gx in range(side):
            x0, z0 = 4.0 * (gx - side / 2), 4.0 * (gz - side / 2)
            first = len(pieces)
            for k in range(per):
                pieces.append({"size": (1, 1, 1), "center": (x0 + k, 2.0, z0), "attrs": {"active": 1}})
            lines += [(first + k, (x0 + k + 0.5, 2.0, z0), first + k + 1, (x0 + k + 0.5, 2.0, z0))
                      for k in range(per - 1)]
    results, seconds = {}, {}
    try:
        for compound in (True, False):
            dop, names = glue_scene(tag("glue_groups"), pieces, lines, 1e12, compound=compound,
                                    packed_parms={"bounce": 0.0}, kind=PORTED)
            set_solver(dop, "compoundids", 1)

            marks = {}

            def look(sim, f, marks=marks):
                marks[f] = time.time()
                if f != frames:
                    return None
                geo = sim.findObject("pieces").geometry()
                ids = ({pt.attribValue("name"): pt.attribValue("compound_id") for pt in geo.points()}
                       if geo.findPointAttrib("compound_id") is not None else {})
                return packed_positions(sim, "pieces"), ids, broken_count(sim) or 0

            names = names[1:]  # the boxes, the ground being first
            results[compound] = step(dop, frames, look)[frames]
            # From frame 1 on: the first cook compiles the VEX that builds the pieces and lines (a line per piece), whose
            # time is the same in both modes but is paid only by the first, the compiled code being cached.
            seconds[compound] = marks[frames] - marks[1]
    finally:
        hou.setFps(original)
    rows, ok = [], True
    for compound in (True, False):
        pos, ids, broken = results[compound]
        landed = all(abs(pos[n][1] - 0.5) < 0.05 for n in names)
        in_place = True
        for g in range(side * side):
            for k in range(per):
                x0 = 4.0 * (g % side - side / 2)
                in_place = in_place and abs(pos[names[g * per + k]][0] - (x0 + k)) < 0.05
        group_ids = [{ids.get(names[g * per + k]) for k in range(per)} for g in range(side * side)]
        if compound:
            shared = all(len(s) == 1 and None not in s and next(iter(s)) >= 0 for s in group_ids)
            distinct = len({next(iter(s)) for s in group_ids if len(s) == 1})
            grouped = shared and distinct == side * side
        else:
            grouped = all(v < 0 for v in ids.values())
        good = len(names) == side * side * per and landed and in_place and broken == 0 and grouped
        ok = ok and good
        rows.append(f"{'one body' if compound else 'welds'}: {len(names)} pieces, landed {landed}, in place {in_place}, "
                    f"{broken} broken, ids as expected {grouped} ({'ok' if good else 'WRONG'})")
    gap = max(abs(results[True][0][n][i] - results[False][0][n][i]) for n in names for i in range(3))
    ok = ok and gap < 0.05
    rows.append(f"the two modes differ by at most {gap:.3f} m (expected under 0.05)")
    return [Result("glue_compound_many_groups", Result.PASS if ok else Result.FAIL, "; ".join(rows)),
            Result("glue_compound_many_groups", Result.INFO,
                   f"frames 2 to {frames} took {seconds[True]:.2f} s as one body each and {seconds[False]:.2f} s on welds"
                   + (" (cooking and checking the Solver SOP's outputs included)" if PORTED == "sop" else ""))]


def landing_row(name, compound, **scene):
    """A row of 3 glued boxes (a Strength that never breaks them) dropped 1 m onto the ground."""
    pieces = [{"size": (1, 1, 1), "center": (float(i), 1.5, 0), "attrs": {"active": 1}} for i in range(3)]
    pieces.append(dict(GROUND, attrs={"active": 0}))
    lines = [(i, (i + 0.5, 1.5, 0.0), i + 1, (i + 0.5, 1.5, 0.0)) for i in range(2)]
    return glue_scene(tag(name), pieces, lines, 1e12, compound=compound, packed_parms={"bounce": 0.0}, kind=PORTED,
                      **scene)


def test_glue_compound_guide():
    """The collision guide (Export Collision Shapes: the Solver SOP's guide geometry, or on the DOP a DOP Import of
    `Box3DShapes`) follows glued pieces run as one body as it does welds: a row of 3 boxes landing on the ground has the same 24 polygons (4 bodies of 6
    faces) in both modes on every frame, and the top of the lines is half a box above the highest piece (within
    1e-3) on frames 6 (falling), 14 and 30 (landed)."""
    rows, ok = [], True
    for compound in (True, False):
        dop, _names = landing_row("glue_guide", compound, export_shapes=True)
        if PORTED == "sop":
            imp = dop.sop.node("GUIDE_GEO")
        else:
            geo = new_geo(tag("glue_guide_read"))
            imp = create(geo, "dopimport", "import_shapes")
            set_parm(imp, ["doppath"], dop.path())
            set_parm(imp, ["objpattern"], "pieces")
            set_parm(imp, ["geodatapath"], "Box3DShapes")
        step(dop, 30, lambda sim, f: None)
        seen = []
        for f in (6, 14, 30):
            hou.setFrame(f)
            lines = imp.geometry()
            top = max(pt.position()[1] for pt in lines.points())
            body = dop.simulation().findObject("pieces").geometry()
            highest = max(pt.position()[1] for pt in body.points() if pt.position()[1] > 0.0)
            good = len(lines.prims()) == 24 and abs(top - (highest + 0.5)) < 1e-3
            ok = ok and good
            seen.append(f"frame {f}: {len(lines.prims())} polygons, top {top:.3f} against {highest + 0.5:.3f}")
        rows.append(f"{'one body' if compound else 'welds'}: " + "; ".join(seen))
    return [Result("glue_compound_guide", Result.PASS if ok else Result.FAIL,
                   "; ".join(rows) + " (expected 24 polygons and the top half a box above the highest piece)")]


def test_glue_compound_impacts():
    """Add Impact Data on glued pieces: a row of 3 boxes landing on the ground records impacts on every piece's point
    (and the ground's) both as welds and run as one body, where each record is the piece the contact was on. What the
    pieces take from the ground adds up to about the same in both (within 10%: how a rigid body shares the landing
    between its pieces differs from welds, so the pieces' own shares are not compared)."""
    totals, points = {}, {}
    for compound in (True, False):
        dop, _names = landing_row("glue_impacts", compound, impacts=True)
        track = step(dop, 30, lambda sim, f: impact_records(sim, "pieces"))
        records = [r for f in sorted(track) for r in track[f]]
        points[compound] = sorted({r["ptnum"] for r in records})
        # The ground is point 3: what the three pieces took from it.
        totals[compound] = sum(r["impulse"] for r in records if r["ptnum"] in (0, 1, 2) and r["otherobjptnum"] == 3)
    ok = (all(points[c] == [0, 1, 2, 3] for c in points) and totals[False] > 0
          and abs(totals[True] - totals[False]) < 0.1 * totals[False])
    return [Result("glue_compound_impacts", Result.PASS if ok else Result.FAIL,
                   f"records on points {points[True]} as one body and {points[False]} as welds (expected 0 to 3 in both); "
                   f"the pieces took {totals[True]:.0f} N*s from the ground as one body and {totals[False]:.0f} as welds "
                   f"(expected within 10%)")]


def test_glue_compound_touch():
    """Add Touch Data on a row of 3 glued boxes landing on the ground (point 3): as one body and as welds every box
    ends up touching just the ground (a glued compound's pieces are told apart by their shapes), and the landing
    frame is in the same place within one frame."""
    rows, ok, landed = [], True, {}
    for compound in (True, False):
        dop, _names = landing_row("glue_touch", compound, touch=True)

        def sample(sim, f):
            geo = sim.findObject("pieces").geometry()
            if geo.findPointAttrib("touchids") is None:
                return None
            return [tuple(p.attribValue("touchids")) for p in geo.points()[:3]]

        track = step(dop, 30, sample)
        landed[compound] = next((f for f in sorted(track) if track[f] and all(t == (3,) for t in track[f])), None)
        final = track[30]
        good = landed[compound] is not None and final is not None and all(t == (3,) for t in final)
        ok = ok and good
        rows.append(f"{'one body' if compound else 'welds'}: every box touches the ground from frame {landed[compound]}, "
                    f"frame 30 {final} ({'ok' if good else 'wrong'}; expected (3,) each)")
    ok = ok and None not in landed.values() and abs(landed[True] - landed[False]) <= 1
    return [Result("glue_compound_touch", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def test_glue_break_touch():
    """Add Touch Data when a hit breaks glue before the step: a 1000 kg box (point 2) moving down at 10 m/s starts 1 cm
    above one of two glued boxes resting on the ground (point 3), so the first frame's estimate makes the contact and
    breaks the bond. No piece's `touchbegan` or `touchended` holds -1 for the compound shapes the break destroyed:
    every contact is with a piece."""
    pieces = [{"size": (1, 1, 1), "center": (0, 0.5, 0), "attrs": {"active": 1}},
              {"size": (1, 1, 1), "center": (1, 0.5, 0), "attrs": {"active": 1}},
              {"size": (1, 1, 1), "center": (0, 1.51, 0), "attrs": {"active": 1, "v": (0.0, -10.0, 0.0)}},
              dict(GROUND, attrs={"active": 0})]
    dop, _names = glue_scene(tag("glue_break_touch"), pieces, [(0, (0.5, 0.5, 0), 1, (0.5, 0.5, 0))], 5e3,
                             keep_velocity=True, touch=True, kind=PORTED)

    def sample(sim, f):
        geo = sim.findObject("pieces").geometry()
        lists = []
        if geo.findPointAttrib("touchids"):
            lists = [(tuple(p.attribValue("touchbegan")), tuple(p.attribValue("touchended"))) for p in geo.points()]
        return lists, broken_count(sim) or 0

    track = step(dop, 12, sample)
    broke = next((f for f in sorted(track) if track[f][1] >= 1), None)
    false_ids = {f: track[f][0] for f in sorted(track) if any(-1 in ids for pair in track[f][0] for ids in pair)}
    touched = any(2 in began for f in track for began, _ended in track[f][0][:2])
    ok = broke is not None and touched and not false_ids
    return [Result("glue_break_touch", Result.PASS if ok else Result.FAIL,
                   f"bond broken on frame {broke}; the falling box touched a glued one: {touched}; frames with -1 in "
                   f"(touchbegan, touchended) per point: {false_ids}")]


def test_glue_group_no_contacts():
    """Pieces of one glue group do not touch each other, bonded or not. Box 1 on box 0 and a tall box 2 beside them, with
    bonds from 2 to each (0 and 1 share a face and are not bonded), fall onto the ground (point 3) as one body and on
    welds. At a Strength that never breaks, no box ever touches another. At one the landing breaks, both bonds go and
    boxes 0 and 1 touch within a frame of that: box 1 bounces off box 0 and never sinks more than 0.1 into it."""
    rows, ok = [], True
    for compound in (True, False):
        for strength in (1e12, 10.0):
            lift = 2.0
            pieces = [{"size": (1, 1, 1), "center": (0, 0.5 + lift, 0), "attrs": {"active": 1}},
                      {"size": (1, 1, 1), "center": (0, 1.5 + lift, 0), "attrs": {"active": 1}},
                      {"size": (1, 2, 1), "center": (1, 1.0 + lift, 0), "attrs": {"active": 1}},
                      dict(GROUND, attrs={"active": 0})]
            lines = [(i, (0.5, 0.5 + i + lift, 0), 2, (0.5, 0.5 + i + lift, 0)) for i in (0, 1)]
            dop, names = glue_scene(tag("glue_no_contacts"), pieces, lines, strength, compound=compound, touch=True,
                                    kind=PORTED)

            def sample(sim, f):
                geo = sim.findObject("pieces").geometry()
                touched = [(), (), ()]
                if geo.findPointAttrib("touchids"):
                    touched = [tuple(p.attribValue("touchids")) for p in geo.points()[:3]]
                return touched, packed_positions(sim, "pieces"), broken_count(sim)

            track = step(dop, 48, sample)
            inside = [f for f in sorted(track) if any(i in (0, 1, 2) for ids in track[f][0] for i in ids)]
            landed = any(3 in ids for f in track for ids in track[f][0])
            _touched, pos, broken = track[48]
            gap = sum((a - b) ** 2 for a, b in zip(pos[names[0]], pos[names[1]])) ** 0.5
            mode = "one body" if compound else "welds"
            if strength > 1e6:
                good = landed and not inside and broken == 0 and abs(gap - 1.0) < 0.02
                rows.append(f"{mode}, held: boxes touching each other on frames {inside}, {broken} broken, boxes 0 and 1 "
                            f"{gap:.3f} apart (expected none, 0 and 1)")
            else:
                broke = next((f for f in sorted(track) if track[f][2] == 2), None)
                met = next((f for f in sorted(track) if 1 in track[f][0][0]), None)
                nearest = min(sum((p - q) ** 2 for p, q in zip(track[f][1][names[0]], track[f][1][names[1]])) ** 0.5
                              for f in track)
                good = None not in (broke, met) and broke <= met <= broke + 1 and nearest > 0.9
                rows.append(f"{mode}, broken: both bonds gone on frame {broke}, boxes 0 and 1 touch from frame {met}, at "
                            f"least {nearest:.3f} apart (expected at most a frame later, over 0.9)")
            ok = ok and good
    return [Result("glue_group_no_contacts", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def test_glue_shared_ground():
    """Two towers of 6 boxes glued to one static ground piece, 1.3 apart, and a ball thrown at the first, at a Strength
    that never breaks. As one body (Glue as One Body) both are held rigid, as Bullet holds them: neither top moves. On
    Box3D's welds they bend, and they collide: the second top stays over 0.5 ahead of the first along x (the hard hit
    squeezes them; towers that do not collide swap places, to -0.28)."""
    ground = {"size": (6, 1, 2), "center": (0.5, 0.5, 0), "attrs": {"active": 0, "v": (0.0, 0.0, 0.0)}}
    still = {"active": 1, "v": (0.0, 0.0, 0.0)}
    pieces, lines = [ground], []
    for t, x in enumerate((0.0, 1.3)):
        first = 1 + 6 * t
        pieces += [{"size": (1, 1, 1), "center": (x, 1.5 + i, 0), "attrs": dict(still)} for i in range(6)]
        lines += [(0 if i == 0 else first + i - 1, (x, 1 + i, 0), first + i, (x, 1 + i, 0)) for i in range(6)]
    pieces.append({"size": (2, 2, 2), "center": (-8, 6.5, 0), "attrs": {"active": 1, "v": (30.0, 0.0, 0.0)}})
    rows, ok = [], True
    for compound in (True, False):
        dop, names = glue_scene(tag("glue_shared_ground"), pieces, lines, -1, compound=compound, keep_velocity=True,
                                kind=PORTED)
        track = step(dop, 36, lambda sim, f: packed_positions(sim, "pieces"))
        a, b = names[6], names[12]
        ahead = min(track[f][b][0] - track[f][a][0] for f in track)
        bent = max(abs(track[f][n][0] - x) for f in track for n, x in ((a, 0.0), (b, 1.3)))
        good = bent < 0.001 if compound else ahead > 0.5 and bent > 0.3
        ok = ok and good
        rows.append(f"{'one body' if compound else 'welds'}: a top moved {bent:.3f} along x, the second at least "
                    f"{ahead:.3f} ahead (expected {'under 0.001' if compound else 'over 0.3 and over 0.5'})")
    return [Result("glue_shared_ground", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def held_run(label, strengths):
    """A static box with two boxes glued out from it along x, under gravity, and a box with none thrown along z into the
    one the breakable bond holds. strengths: the Strength of the bond to the static box and of the one between the two
    (-1 never breaks): one of them is -1. Returns {frame: (bonds broken, [y of the two], [vy of the two], compound_id
    of the three)}."""
    pieces = [{"size": (1, 1, 1), "center": (i, 0, 0), "attrs": {"active": 1 if i else 0, "gravityscale": 1.0}}
              for i in range(3)]
    hit = 2.0 if strengths[0] < 0 else 1.0
    pieces.append({"size": (1, 1, 1), "center": (hit, 0, -13),
                   "attrs": {"active": 1, "gravityscale": 0.0, "v": (0.0, 0.0, 30.0)}})
    path, names = configured_boxes(tag(label) + "_pieces", pieces)
    network = constraint_lines(tag(label) + "_network", [
        (names[i], (i + 0.5, 0, 0), names[i + 1], (i + 0.5, 0, 0), "Glue", {"strength": s})
        for i, s in enumerate(strengths)])
    net = sop_joints(tag(label), path, network, [("glueconrel", {"strength": 1.0})], line_attrs={"strength": 1.0},
                     parms={"gluecompound": 1})
    set_solver(net, "compoundids", 1)

    def look(sim, f):
        points = sim.findObject("pieces").geometry().points()
        by_name = {p.attribValue("name"): p for p in points}
        ids = compound_ids(sim, f)
        return (broken_count(sim) or 0, [by_name[n].position()[1] for n in names[1:3]],
                [by_name[n].attribValue("v")[1] for n in names[1:3]], ids[:3] if ids else None)

    return step(net, 20, look)


def test_glue_compound_static():
    """Pieces glued to a static one run as one static body (compound_id) and do not sag: a static box with two boxes
    glued out from it along x. A box thrown into the far one breaks only the outer bond: the near box stays exactly
    where it was, a static body of its own piece, and the far one falls. With the bond to the static box the one that
    breaks, the pair comes away as one dynamic body and falls at gravity."""
    original = hou.fps()
    hou.setFps(24)
    try:
        outer = held_run("held_outer", (-1.0, 1.0))
        inner = held_run("held_inner", (1.0, -1.0))
    finally:
        hou.setFps(original)
    frame = 9.80665 / 24
    start = outer[6]
    still = max(abs(y) for run in (outer, inner) for y in run[6][1])
    near = abs(outer[20][1][0])
    far = (outer[20][2][1] - outer[16][2][1]) / (-4 * frame)
    pair = [(b - a) / (-4 * frame) for a, b in zip(inner[16][2], inner[20][2])]
    ok = (start[0] == 0 and start[3] == [-1, 1, 1] and inner[6][3] == [-1, 1, 1] and still < 1e-6
          and outer[20][0] == 1 and outer[20][3] == [-1, 1, -1] and near < 1e-6 and abs(far - 1) < 0.02
          and inner[20][0] == 1 and inner[20][3] == [-1, 1, 1] and all(abs(g - 1) < 0.02 for g in pair))
    return [Result("glue_compound_static", Result.PASS if ok else Result.FAIL,
                   f"held: compound_id {start[3]}, sag {still:.2g} on frame 6; outer bond broken: {outer[20][0]} bond, "
                   f"compound_id {outer[20][3]}, the near box moved {near:.2g}, the far one falls at {far:.2f} of "
                   f"gravity; inner bond broken: {inner[20][0]} bond, compound_id {inner[20][3]}, the pair falls at "
                   f"{', '.join(f'{g:.2f}' for g in pair)} of gravity (expected [-1, 1, 1], then [-1, 1, -1] with the "
                   f"near box unmoved and the far one at 1, and [-1, 1, 1] with both at 1)")]


def test_glue_compound_static_break():
    """A box dropped on a static box with a piece glued to it breaks the glue at Strengths near Bullet's. On the piece,
    the held compound is estimated as its own pieces, so their mass counts: at ten times the density it takes more. On
    the static box itself there is no estimate, only the step's impulses, as in Bullet. Box3D runs the pair as a held
    compound: compound_id -1 on the static box and the dropped one, 1 on the held piece."""
    def holds(kind, density, drop_x, strength):
        pieces = [{"size": (1, 1, 1), "center": c, "attrs": {"active": a, "density": d}}
                  for c, a, d in (((0, 2, 0), 0, 1000), ((1, 2, 0), 1, density), ((drop_x, 4, 0), 1, 1000))]
        dop, names = hanging_pair(tag(f"held_{kind}"), None, conrels=[("glueconrel", {"strength": strength})],
                                  pieces=pieces, keep_velocity=True, solver_kind=kind)
        if kind == "box3d":
            set_solver(dop, "compoundids", 1)
        track = step(dop, 30, lambda sim, f: (packed_positions(sim, "pieces")[names[1]][1], compound_ids(sim, f)))
        if kind == "box3d":
            ids.append(track[4][1])  # before the box lands
        return track[30][0] > 1.9

    ids, results = [], []
    for on, density, drop_x, strengths in (("held piece", 1000, 1.2, (4000, 8000)),
                                           ("held piece", 10000, 1.2, (8000, 14000)),
                                           ("static box", 1000, -0.2, (4000, 8000))):
        ids.clear()
        got = {kind: [holds(kind, density, drop_x, s) for s in strengths] for kind in ("bullet", "box3d")}
        ok = got["bullet"] == [False, True] and got["box3d"] == [False, True] and ids == [[-1, 1, -1]] * 2
        results.append(Result("glue_compound_static_break", Result.PASS if ok else Result.FAIL,
                              f"drop on the {on}, held density {density}, holds at {strengths[0]} and {strengths[1]}: "
                              f"Bullet {got['bullet']}, Box3D {got['box3d']} (expected [False, True] in both), "
                              f"compound_id before the drop {ids} (expected [-1, 1, -1] in both)"))
    return results


def test_glue_compound_animated():
    """Pieces glued to an animated one run as one kinematic body, which follows it: a SOP Solver turns an animated box
    about the vertical at 2 rad/s for a second and then stops it, with two boxes glued out from it along x under
    gravity. Both stay in their places beside it, 1 and 2 m out, without lag or sag, and stop when it does."""
    original = hou.fps()
    hou.setFps(24)
    try:
        pieces = [{"size": (1, 1, 1), "center": (i, 0, 0),
                   "attrs": {"active": 0 if i == 0 else 1, "animated": 1 if i == 0 else 0, "v": (0.0, 0.0, 0.0),
                             "w": (0.0, 0.0, 0.0)}}
                  for i in range(3)]
        lines = [(i, (i + 0.5, 0, 0), i + 1, (i + 0.5, 0, 0)) for i in range(2)]
        net, names = glue_scene(tag("glue_animated"), pieces, lines, -1)
        set_solver(net, "compoundids", 1)
        edit_each_step(net, f'''if (s@name == "{names[0]}") {{
            vector4 turn = quaternion(2.0 * min(@Time, 1.0), {{0, 1, 0}});
            setpointattrib(0, "orient", @ptnum, turn);
            matrix3 xform = qconvert(turn);
            setprimintrinsic(0, "transform", pointprims(0, @ptnum)[0], xform);
        }}''')

        def look(sim, f):
            pos = packed_positions(sim, "pieces")
            points = sim.findObject("pieces").geometry().points()
            v = {p.attribValue("name"): hou.Vector3(p.attribValue("v")) for p in points}
            return [pos[n] for n in names[1:3]], [v[n] for n in names[1:3]], compound_ids(sim, f)

        track = step(net, 36, look)
    finally:
        hou.setFps(original)
    off, turned = 0.0, 0.0
    for f, (pos, _v, _ids) in track.items():
        angle = math.atan2(-pos[1][2], pos[1][0])
        turned = max(turned, angle)
        for radius, at in zip((1.0, 2.0), pos):
            off = max(off, math.dist(at, (radius * math.cos(angle), 0.0, -radius * math.sin(angle))))
    moving = track[12][1][1].length()
    stopped = max(v.length() for v in track[36][1])
    ids = track[12][2][:3] if track[12][2] else None
    ok = ids == [-1, 1, 1] and off < 0.01 and abs(turned - 2.0) < 0.1 and abs(moving - 4.0) < 0.2 and stopped < 0.01
    return [Result("glue_compound_animated", Result.PASS if ok else Result.FAIL,
                   f"compound_id {ids}; the boxes at most {off:.4f} from their places, turned {turned:.2f} rad; the far "
                   f"one moves at {moving:.2f} m/s on frame 12 and {stopped:.3f} m/s on frame 36 (expected [-1, 1, 1], "
                   f"under 0.01, 2, 4 and 0)")]


def test_glue_compound_holder_edits():
    """The static piece of a static body edited mid-simulation, a static box with two boxes glued out from it: moved up
    by a SOP Solver, the two follow at once. Set active, the three come away as one dynamic body and fall at gravity,
    and set static again they stop and are held where they were. With a second static box at the other end, setting
    that one active leaves it held with the two."""
    original = hou.fps()
    hou.setFps(24)
    try:
        pieces = [{"size": (1, 1, 1), "center": (i, 0, 0), "attrs": {"active": 1 if i else 0}} for i in range(3)]
        lines = [(i, (i + 0.5, 0, 0), i + 1, (i + 0.5, 0, 0)) for i in range(2)]

        def run(label, vex):
            net, names = glue_scene(tag(label), pieces, lines, -1)
            set_solver(net, "compoundids", 1)
            edit_each_step(net, vex.replace("FIRST", names[0]))

            def look(sim, f):
                pos = packed_positions(sim, "pieces")
                ids = compound_ids(sim, f)
                return [pos[n][1] for n in names], ids[:3] if ids else None

            return step(net, 18, look)

        moved = run("holder_moved", 'if (s@name == "FIRST" && @Frame >= 6) @P.y = 0.5;')
        freed = run("holder_freed", 'if (s@name == "FIRST") i@active = @Frame >= 6 && @Frame < 12;')
        row = [{"size": (1, 1, 1), "center": (i, 0, 0), "attrs": {"active": 1 if i in (1, 2) else 0}} for i in range(4)]
        ends = [(i, (i + 0.5, 0, 0), i + 1, (i + 0.5, 0, 0)) for i in range(3)]
        net, names = glue_scene(tag("holder_second"), row, ends, -1)
        set_solver(net, "compoundids", 1)
        edit_each_step(net, f'if (s@name == "{names[3]}" && @Frame >= 6) i@active = 1;')
        second = step(net, 18, lambda sim, f: ([packed_positions(sim, "pieces")[n][1] for n in names],
                                               compound_ids(sim, f)))
    finally:
        hou.setFps(original)
    off = max(abs(y - 0.5) for y in moved[18][0])
    low = freed[14][0]
    still = max(abs(a - b) for a, b in zip(freed[18][0], low))
    together = max(low) - min(low)
    ids = [freed[9][1], freed[18][1]]
    ok = (moved[18][1] == [-1, 1, 1] and off < 1e-4 and ids[0] is not None and min(ids[0]) >= 0
          and len(set(ids[0])) == 1 and ids[1][0] == -1 and ids[1][1] == ids[1][2] > 0 and low[2] < -0.3
          and together < 0.01 and still < 1e-4)
    sag = max(abs(y) for y in second[18][0])
    row_ids = second[18][1][:4] if second[18][1] else None
    ok = ok and sag < 1e-4 and row_ids is not None and row_ids[0] == -1 and len(set(row_ids[1:])) == 1 \
        and row_ids[1] >= 0
    return [Result("glue_compound_holder_edits", Result.PASS if ok else Result.FAIL,
                   f"moved up 0.5: the three at most {off:.4g} from it, compound_id {moved[18][1]}; set active: "
                   f"compound_id {ids[0]}, down to {low[2]:.2f} within {together:.4g} of each other; static again: "
                   f"compound_id {ids[1]}, moved {still:.4g} since; the second end activated: compound_id {row_ids}, "
                   f"sag {sag:.4g} (expected [-1, 1, 1] at 0; one id for all three, fallen over 0.3 together; "
                   f"[-1, n, n] and unmoved; [-1, n, n, n] and no sag)")]


def hit_glue_run(label, n, strengths, attrs, frames=8):
    """`n` boxes glued in a row along x with no gravity, the point attributes `attrs` on each, hit on the second from
    the end at -x by a free box coming along z at 30 m/s. strengths: each bond's `strength` (-1 never breaks). Returns
    {frame: (bonds broken, [v of each glued box])}."""
    pieces = [{"size": (1, 1, 1), "center": (i, 0, 0), "attrs": dict(attrs, active=1)} for i in range(n)]
    pieces.append({"size": (1, 1, 1), "center": (1, 0, -3), "attrs": {"active": 1, "v": (0.0, 0.0, 30.0)}})
    path, names = configured_boxes(tag(label) + "_pieces", pieces)
    network = constraint_lines(tag(label) + "_network",
                               [(names[i], (i + 0.5, 0, 0), names[i + 1], (i + 0.5, 0, 0), "Glue", {"strength": s})
                                for i, s in enumerate(strengths)])
    net = sop_joints(tag(label), path, network, [("glueconrel", {"strength": 1.0})], line_attrs={"strength": 1.0},
                     gravity=(0, 0, 0), parms={"gluecompound": 1})

    def look(sim, f):
        points = sim.findObject("pieces").geometry().points()
        v = {p.attribValue("name"): hou.Vector3(p.attribValue("v")) for p in points}
        return broken_count(sim) or 0, [v[name] for name in names[:n]]

    return step(net, frames, look)


def test_glue_break_motion_limits():
    """The speed and acceleration limits of glued pieces hold on the frame a hit breaks their bonds, with Glue as One
    Body: the break comes before the step, so the bodies it makes need their limits that same frame. (1) A row of 4 boxes
    whose middle bond alone can break (`speedmax` 1, `spinmax` 0) splits into two compounds, and no box is ever faster
    than 1 m/s. (2) A pair (`accelmax` 24, 1 m/s a frame at 24 fps) comes apart into single boxes, and no box's velocity
    ever changes by more than 1 m/s in a frame."""
    original = hou.fps()
    hou.setFps(24)
    try:
        split = hit_glue_run("limit_split", 4, (-1.0, 1.0, -1.0), {"speedmax": 1.0, "spinmax": 0.0})
        apart = hit_glue_run("limit_apart", 2, (1.0,), {"accelmax": 24.0, "angaccelmax": 0.0})
    finally:
        hou.setFps(original)
    speed = max(v.length() for _, velocities in split.values() for v in velocities)
    change = max((b - a).length() for f in apart if f - 1 in apart for a, b in zip(apart[f - 1][1], apart[f][1]))
    broke = (split[max(split)][0], apart[max(apart)][0])
    ok = broke == (1, 1) and 0.5 < speed < 1.01 and 0.5 < change < 1.01
    return [Result("glue_break_motion_limits", Result.PASS if ok else Result.FAIL,
                   f"bonds broken {broke[0]} and {broke[1]} (expected 1 and 1); the split row's fastest box {speed:.2f} "
                   f"m/s, the pair's largest change in a frame {change:.2f} m/s (expected 0.5 to 1.01)")]


def test_glue_compound_settings():
    """Pieces whose body settings differ still run as one body, which takes their mass-weighted gravity scale: 3 boxes
    of equal mass glued in a row with `gravityscale` 0, 0 and 1.5 fall together at half of gravity. A box thrown into
    the third one breaks the bond that holds it (the other never breaks): the pair that stays then keeps its velocity (a
    gravity scale of 0, on the body it kept), and the third box falls at 1.5 times gravity."""
    original = hou.fps()
    hou.setFps(24)
    try:
        pieces = [{"size": (1, 1, 1), "center": (i, 0, 0), "attrs": {"active": 1, "gravityscale": scale}}
                  for i, scale in enumerate((0.0, 0.0, 1.5))]
        pieces.append({"size": (1, 1, 1), "center": (2, 0, -13),
                       "attrs": {"active": 1, "gravityscale": 0.5, "v": (0.0, 0.0, 30.0)}})
        path, names = configured_boxes(tag("settings") + "_pieces", pieces)
        network = constraint_lines(tag("settings") + "_network", [
            (names[i], (i + 0.5, 0, 0), names[i + 1], (i + 0.5, 0, 0), "Glue", {"strength": s})
            for i, s in enumerate((-1.0, 1.0))])
        net = sop_joints(tag("settings"), path, network, [("glueconrel", {"strength": 1.0})],
                         line_attrs={"strength": 1.0}, parms={"gluecompound": 1})

        def look(sim, f):
            points = sim.findObject("pieces").geometry().points()
            v = {p.attribValue("name"): p.attribValue("v")[1] for p in points}
            return broken_count(sim) or 0, [v[name] for name in names[:3]]

        track = step(net, 20, look)
    finally:
        hou.setFps(original)
    frame = 9.80665 / 24  # a frame of gravity
    before = [(b - a) / (4 * -frame) for a, b in zip(track[2][1], track[6][1])]
    after = [(b - a) / (4 * -frame) for a, b in zip(track[16][1], track[20][1])]
    broke = (track[6][0], track[20][0])
    ok = (broke == (0, 1) and all(abs(g - 0.5) < 0.02 for g in before)
          and all(abs(g - want) < 0.02 for g, want in zip(after, (0.0, 0.0, 1.5))))
    return [Result("glue_compound_settings", Result.PASS if ok else Result.FAIL,
                   f"bonds broken {broke[0]} on frame 6 and {broke[1]} on frame 20 (expected 0 and 1); the boxes fall "
                   f"at {', '.join(f'{g:.2f}' for g in before)} of gravity before the hit (expected 0.5 each) and "
                   f"{', '.join(f'{g:.2f}' for g in after)} after (expected 0, 0 and 1.5)")]


def test_glue_compound_inertia():
    """Pieces with their own inertia (`inertialtensorstiffness` 5) run as one body, which turns with the sum of their
    inertias: 3 boxes of 1000 kg glued in a row, a `torque` of 900 about z on the first, spin up at 900 / 4500 rad/s2
    (each box's own 5000 / 6, plus 2000 for the outer boxes' distance from the centre). A box thrown into the third one
    breaks the bond that holds it, and the pair that stays, on the body it kept, spins up at 900 / (13000 / 6)."""
    original = hou.fps()
    hou.setFps(24)
    try:
        pieces = [{"size": (1, 1, 1), "center": (i, 0, 0),
                   "attrs": {"active": 1, "gravityscale": 0.0, "inertialtensorstiffness": 5.0,
                             "w": (0.0, 0.0, 0.0)}} for i in range(3)]
        pieces.append({"size": (1, 1, 1), "center": (2, 0, -13),
                       "attrs": {"active": 1, "gravityscale": 0.0, "inertialtensorstiffness": 1.0,
                                 "w": (0.0, 0.0, 0.0), "v": (0.0, 0.0, 30.0)}})
        path, names = configured_boxes(tag("inertia") + "_pieces", pieces)
        network = constraint_lines(tag("inertia") + "_network", [
            (names[i], (i + 0.5, 0, 0), names[i + 1], (i + 0.5, 0, 0), "Glue", {"strength": s})
            for i, s in enumerate((-1.0, 1.0))])
        net = sop_joints(tag("inertia"), path, network, [("glueconrel", {"strength": 1.0})],
                         line_attrs={"strength": 1.0}, parms={"gluecompound": 1})
        set_solver(net, "compoundids", 1)
        edit_each_step(net, f'if (s@name == "{names[0]}") v@torque = {{0, 0, 900}};')

        def look(sim, f):
            points = sim.findObject("pieces").geometry().points()
            w = {p.attribValue("name"): p.attribValue("w")[2] for p in points}
            ids = compound_ids(sim, f)  # points in the pieces' order
            return broken_count(sim) or 0, [w[n] for n in names[:2]], ids[:3] if ids else None

        track = step(net, 20, look)
    finally:
        hou.setFps(original)
    before = [(b - a) / (4 / 24) for a, b in zip(track[2][1], track[6][1])]
    after = [(b - a) / (4 / 24) for a, b in zip(track[16][1], track[20][1])]
    broke = (track[6][0], track[20][0])
    ids = (track[6][2], track[20][2])
    want = (900.0 / 4500.0, 900.0 / (13000.0 / 6.0))
    ok = (broke == (0, 1) and ids == ([0, 0, 0], [0, 0, -1]) and all(abs(a - want[0]) < 0.005 for a in before)
          and all(abs(a - want[1]) < 0.005 for a in after))
    return [Result("glue_compound_inertia", Result.PASS if ok else Result.FAIL,
                   f"bonds broken {broke[0]} and {broke[1]} (expected 0 and 1), compound_id {ids[0]} and {ids[1]}; "
                   f"spin-up {', '.join(f'{a:.3f}' for a in before)} rad/s2 before the hit (expected {want[0]:.3f}) and "
                   f"{', '.join(f'{a:.3f}' for a in after)} after (expected {want[1]:.3f})")]


def joint_run(label, joint, conrel, compound=True, frames=24, strengths=(-1.0, -1.0), hit=False):
    """Three boxes glued in a row along x (`strengths`: the two bonds', -1 never breaks), hung from the world at the top
    far corner of the first by a line of constraint_name `joint` (conrel: its relationship node and settings), and a
    Weld from the first to the third (Collide Connected on: it spans two groups once a bond breaks). hit: a 1000 kg box with no gravity thrown along z at 30 m/s
    into the first, which it reaches on frame 2. Returns ({frame: (bonds broken, {name: P}, {name: v}, compound_id of
    the three, {constraint_name: (force, distance)} of the two lines)}, piece names)."""
    pieces = [{"size": (1, 1, 1), "center": (i, 0, 0), "attrs": {"active": 1}} for i in range(3)]
    if hit:
        pieces.append({"size": (1, 1, 1), "center": (0, 0, -2.5),
                       "attrs": {"active": 1, "gravityscale": 0.0, "v": (0.0, 0.0, 30.0)}})
    path, names = configured_boxes(tag(label) + "_pieces", pieces)
    names = names[:3]
    lines = [(names[i], (i + 0.5, 0, 0), names[i + 1], (i + 0.5, 0, 0), "Glue", {"strength": s})
             for i, s in enumerate(strengths)]
    lines.append(("", (-0.5, 0.5, 0.5), names[0], (-0.5, 0.5, 0.5), joint, {"strength": 1.0}))
    lines.append((names[0], (1, 0, 0), names[2], (1, 0, 0), "Weld", {"strength": 1.0}))
    network = constraint_lines(tag(label) + "_network", lines)
    net = sop_joints(tag(label), path, network, [("glueconrel", {"strength": 1.0}), conrel,
                                               ("box3d_weldconrel", {"collide_connected": 1})],
                     line_attrs={"strength": 1.0}, parms={"gluecompound": 1 if compound else 0})
    set_solver(net, "compoundids", 1)

    def look(sim, f):
        pieces_geo = sim.findObject("pieces").geometry()
        points = {p.attribValue("name"): p for p in pieces_geo.points()}
        has_v = pieces_geo.findPointAttrib("v") is not None
        ids = compound_ids(sim, f)
        geo = find_network_geometry(sim)
        readings = {}
        for prim in geo.prims() if geo is not None else ():
            name = prim.attribValue("constraint_name")
            if name != "Glue":
                readings[name] = tuple(prim.attribValue(a) if geo.findPrimAttrib(a) else None
                                       for a in ("force", "distance"))
        velocity = {n: points[n].attribValue("v") if has_v else (0.0, 0.0, 0.0) for n in names}
        return (broken_count(sim) or 0, {n: points[n].position() for n in names}, velocity, ids[:3] if ids else None,
                readings)

    return step(net, frames, look), names


def test_glue_compound_joints():
    """A glued group with another joint on a piece still runs as one body: three boxes glued in a row, hung from the
    world at a corner of the first by a Box3D Spherical joint, with a Weld between the first and the third. As one body
    (one compound_id) the row swings as on welds (the third box within 2 cm of where the welds have it on frame 24), the
    spherical joint holds its anchors together and reads the row's pull, and the Weld, inside the body, reads 0. With a
    Break Force below the row's weight the joint breaks at once and the row falls at gravity, still one body. A SideFX
    Spring in its place keeps the row on welds (no compound_id): its stiffness follows its pieces' masses. A box
    thrown into the first piece breaks its bond: the joint, back on the first piece's own body, still holds it, and the
    Weld, now between it and the other two as one body, holds them 2 apart."""
    original = hou.fps()
    hou.setFps(24)
    try:
        spherical = ("box3d_sphericalconrel", {})
        one, names = joint_run("joints_one", "Spherical", spherical)
        welds, _ = joint_run("joints_welds", "Spherical", spherical, compound=False)
        broken, _ = joint_run("joints_break", "Spherical",
                              ("box3d_sphericalconrel", {"breakable": 1, "force_threshold": 1e3}), frames=12)
        spring, _ = joint_run("joints_spring", data_name("springconrel"), ("springconrel", {}), frames=4)
        cut, _ = joint_run("joints_cut", "Spherical", spherical, strengths=(1.0, -1.0), hit=True)
    finally:
        hou.setFps(original)
    end = one[24]
    gap = (end[1][names[2]] - welds[24][1][names[2]]).length()
    swung = end[1][names[2]][1] < -0.5
    force, distance = end[4].get("Spherical", (None, None))
    weld_force = end[4].get("Weld", (None, None))[0]
    cut_distance = cut[24][4].get("Spherical", (None, None))[1]
    cut_weld = cut[24][4].get("Weld", (None, None))[0]
    cut_span = (cut[24][1][names[2]] - cut[24][1][names[0]]).length()
    frame = 9.80665 / 24
    fall = [(b - a) / (4 * -frame) for a, b in zip((broken[6][2][n][1] for n in names),
                                                   (broken[10][2][n][1] for n in names))]
    ok = (end[0] == 0 and end[3] == [0, 0, 0] and swung and gap < 0.02 and force is not None and force > 1e3
          and distance is not None and distance < 0.01 and weld_force == 0.0
          and broken[12][0] == 1 and broken[12][3] == [0, 0, 0] and all(abs(g - 1) < 0.02 for g in fall)
          and spring[4][3] in (None, [-1, -1, -1])
          and cut[24][0] == 1 and cut[24][3] == [-1, 1, 1] and cut_distance is not None and cut_distance < 0.01
          and cut_weld is not None and cut_weld > 1e3 and abs(cut_span - 2.0) < 0.01)
    return [Result("glue_compound_joints", Result.PASS if ok else Result.FAIL,
                   f"hung: compound_id {end[3]}, the third box at y {end[1][names[2]][1]:.2f}, {gap:.3f} from the welds' "
                   f"on frame 24 (expected under 0.02), the spherical joint's force {force} and distance {distance} "
                   f"(expected over 1e3 and under 0.01), the inner Weld's force {weld_force} (expected 0); Break Force "
                   f"1e3: {broken[12][0]} broken, compound_id {broken[12][3]}, falling at "
                   f"{', '.join(f'{g:.2f}' for g in fall)} of gravity (expected 1, [0, 0, 0] and 1 each); a Spring: "
                   f"compound_id {spring[4][3]} (expected none, or [-1, -1, -1]); the first bond cut by a hit: "
                   f"{cut[24][0]} broken, compound_id {cut[24][3]}, the spherical joint's distance {cut_distance}, the "
                   f"Weld's force {cut_weld}, the first and third boxes {cut_span:.4f} apart on frame 24 (expected 1, "
                   f"[-1, 1, 1], under 0.01, over 1e3 and 2)")]


TESTS = {
    "glue_compound_joints": test_glue_compound_joints,
    "glue_compound_static": test_glue_compound_static,
    "glue_compound_static_break": test_glue_compound_static_break,
    "glue_compound_holder_edits": test_glue_compound_holder_edits,
    "glue_compound_animated": test_glue_compound_animated,
    "glue_compound_inertia": test_glue_compound_inertia,
    "glue_compound_settings": test_glue_compound_settings,
    "glue_break_motion_limits": test_glue_break_motion_limits,
    "glue_shared_ground": test_glue_shared_ground,
    "glue_group_no_contacts": test_glue_group_no_contacts,
    "glue_compound_touch": test_glue_compound_touch,
    "glue_break_touch": test_glue_break_touch,
    "glue_compound_guide": test_glue_compound_guide,
    "glue_compound_impacts": test_glue_compound_impacts,
    "glue_compound_id": test_glue_compound_id,
    "glue_compound_kinematic": test_glue_compound_kinematic,
    "glue_kinematic_hit": test_glue_kinematic_hit,
    "glue_compound_many_groups": test_glue_compound_many_groups,
}
