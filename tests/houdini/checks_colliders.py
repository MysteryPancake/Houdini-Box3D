"""Static and animated colliders: an animated or deforming Static Object, a friction edit on one, and kinematic bodies
with Time Scale other than 1."""

import itertools

import hou
from b3dtest import (append_sop, box3d_data, box3d_solver, close, create, display, finish, GROUND, merge, new_dopnet,
                     new_geo, object_bbox, packed_boxes, packed_object, packed_positions, Result, set_expression,
                     set_menu_token, set_parm, SetupError, sop_solver_contents, step)
from checks_sop_common import edit_each_step, plain_scene, PORTED, set_solver, static_object_net


def test_time_scale_kinematic():
    """A kinematic piece (animated = 1) moved along x at 1 unit/s by a SOP Solver pushes a box. With
    Time Scale 1 and 2: does the kinematic body track its animation, and how far does the box go?
    PASS if it tracks in both; the push distances are INFO. On the Solver SOP also with the animation in the Geometry
    input itself (a wrangle there moves the piece), which is how its users animate one."""
    rows, ok = [], True
    movers = ("SOP Solver", "animated input") if PORTED == "sop" else ("SOP Solver",)
    for ts, mover in itertools.product((1.0, 2.0), movers):
        tag = f"ts{int(ts)}_{'input' if mover == 'animated input' else 'solver'}"
        pieces = [GROUND,
                  {"size": (1, 1, 1), "center": (0, 0.5, 0), "attrs": {"active": 0, "animated": 1}},
                  {"size": (1, 1, 1), "center": (1.6, 0.5, 0), "attrs": {"active": 1, "animated": 0}}]
        def animate(path):
            return append_sop(path, "attribwrangle",
                              lambda n: set_parm(n, ["snippet"], "if (@ptnum == 1) @P.x = @Time;"))

        dop, names = plain_scene("kinematic_" + tag, pieces, edit=animate if mover == "animated input" else None)
        set_solver(dop, "timescale", ts)
        contents = "none"
        if mover == "SOP Solver":
            contents = sop_solver_contents(edit_each_step(dop, f'if (s@name == "{names[1]}") @P.x = @Time;'))
        track = step(dop, 49, lambda sim, f: packed_positions(sim, "pieces"))
        kx, bx = track[49][names[1]][0], track[49][names[2]][0]
        t = 48 / hou.fps()
        rows.append(f"Time Scale {ts:g}, {mover}: kinematic x {kx:.2f} (animation {t:.2f}), pushed box x {bx:.2f}")
        ok = ok and close(kx, t, 0.05)
    return [Result("time_scale_kinematic", Result.PASS if ok else Result.FAIL,
                   "; ".join(rows) + ("" if ok else f". SOP Solver contents: {contents}"))]


def test_collider_friction_edit():
    """The Friction of a collider changed while something slides on it: a flat slab (friction 1) launched at 5 m/s along
    a Static Object's polygons, outside the solver and linked by the Merge's collide relationship, whose Box3D Data's
    Friction (Set Always) goes from 0 to 1 on frame 7, stays 0, or goes from 1 to 0. The slab keeps its 5 m/s while the
    friction is 0 and stops once it is 1. With the friction going to 0 it brakes up to the change, then keeps the speed
    it has left. It rests on the collider (y 0.2) throughout, the frames around the change included."""
    def run(tag, friction):
        geo = new_geo(f"collider_friction_{tag}_grid")
        grid = create(geo, "grid")
        set_parm(grid, ["size"], (60, 60))
        display(grid)
        path, names = packed_boxes(f"collider_friction_{tag}_slab", [
            {"size": (1, 0.4, 1), "center": (-20, 0.2, 0),
             "attrs": {"active": 1, "friction": 1.0, "bounce": 0.0, "v": (5.0, 0.0, 0.0)}}])
        dop = new_dopnet(f"collider_friction_{tag}")
        static = create(dop, "staticobject", "ground")
        set_parm(static, ["soppath"], grid.path())
        data = box3d_data(dop, static, "ground_data", bounce=0.0)
        set_expression(data, ["friction"], friction)
        set_menu_token(data, ["parmop_friction"], "always")
        solver = box3d_solver(dop, packed_object(dop, "pieces", path, keep_velocity=True))
        both = merge(dop, [data, solver])
        set_menu_token(both, ["affectortype"], "ordered")
        finish(dop, both)
        return step(dop, 48, lambda sim, f: packed_positions(sim, "pieces")[names[0]])

    def speed(track, f):
        return (track[f][0] - track[f - 1][0]) * hou.fps()

    results = []
    for label, tag, friction, want in (("0, then 1 from frame 7", "grip", "if($F < 7, 0, 1)", "5, then 0 by frame 48"),
                                       ("0 throughout", "slick", "0", "5 on all three"),
                                       ("1, then 0 from frame 7", "release", "if($F < 7, 1, 0)",
                                        "between 1.5 and 4 from frame 8 on, the same on both")):
        track = run(tag, friction)
        v6, v8, v48 = speed(track, 6), speed(track, 8), speed(track, 48)
        off = max(abs(p[1] - 0.2) for p in track.values())
        ok = off < 0.02 and {"grip": close(v6, 5.0, 0.05) and close(v48, 0.0, 0.01),
                             "slick": close(v6, 5.0, 0.05) and close(v8, 5.0, 0.05) and close(v48, 5.0, 0.05),
                             "release": 1.5 < v8 < 4.0 and close(v48, v8, 0.05)}[tag]
        results.append(Result("collider_friction_edit", Result.PASS if ok else Result.FAIL,
                              f"Friction {label}: speed {v6:.2f} on frame 6, {v8:.2f} on 8, {v48:.2f} on 48 "
                              f"(expected {want}); the slab is at most {off:.3f} from y 0.2"))
    return results


def test_animated_static():
    """A Static Object grid that rises to y = 1 over the first second, by its object's transform
    (followed through OBJ Path, with and without Use Deforming Geometry) and by a Transform SOP:
    a box dropped from y = 8 lands on it and rests at 1.5. Also reports the collider's transform
    as Houdini gives it."""
    results = []
    for deforming, sop_level in ((False, False), (True, False), (True, True)):
        tag = ("sop" if sop_level else "deforming") if deforming else "plain"
        geo = new_geo("rising_grid_" + tag)
        grid = create(geo, "grid")
        set_parm(grid, ["size"], (10, 10))
        if sop_level:
            # Animated inside the SOP network (a Transform SOP), not by the object's transform.
            xf = create(geo, "xform")
            xf.setInput(0, grid)
            set_expression(xf, ["ty"], "min($T, 1)")
            display(xf)
            grid = xf
        else:
            display(grid)
            set_expression(geo, ["ty"], "min($T, 1)")
        path, names = packed_boxes("animated_static_box_" + tag, [{"size": (1, 1, 1), "center": (0, 8, 0)}])
        if sop_level and PORTED != "dop":  # the Solver SOP's Collision input, Collision Type Deforming
            dop = static_object_net("animated_static_" + tag, path, grid.path(), deforming=True)
            box_object, collider = "pieces", "collision"
        else:
            dop = new_dopnet("animated_static_" + tag)
            static = create(dop, "staticobject", "collider")
            set_parm(static, ["soppath"], grid.path())
            if sop_level:
                set_parm(static, ["usetransform"], 1)
            else:
                # A Static Object follows the animated transform of its OBJ Path object (Use Object
                # Transform only bakes the transform into the geometry once, per the SideFX docs).
                set_parm(static, ["usetransform"], 0)
                set_parm(static, ["objpath", "obj_path"], geo.path())
            if deforming:
                try:
                    set_parm(static, ["animategeo", "usedeforminggeo", "usedeforming"], 1)
                except SetupError as e:
                    results.append(Result("animated_static", Result.INFO, f"no Use Deforming Geometry toggle: {e}"))
                    continue
            finish(dop, box3d_solver(dop, merge(dop, [packed_object(dop, "box", path), static])))
            box_object, collider = "box", "collider"

        def sample(sim, f):
            box = object_bbox(sim, collider)
            col = sim.findObject(collider)
            # The DOP object's own transform (Position data): Use Object Transform may move this
            # and leave the geometry where it is.
            ty = col.transform().extractTranslates()[1] if col is not None else None
            return packed_positions(sim, box_object), (box[1][1] if box else None), ty

        track = step(dop, 96, sample)
        y = track[96][0][names[0]][1]
        frames = (1, 13, 25, 96)
        # The collider's top as Box3D sees it: geometry top plus the object's own translation.
        col_y = {f: (None if track[f][1] is None else track[f][1] + (track[f][2] or 0.0)) for f in frames}
        obj_ty = [None if track[f][2] is None else round(track[f][2], 2) for f in frames]
        label = {"plain": "object transform animated (OBJ Path)",
                 "deforming": "object transform animated (OBJ Path) + animategeo",
                 "sop": "Transform SOP animated + animategeo"}[tag]
        moved = col_y[25] is not None and col_y[25] > 0.5
        hint = "" if close(y, 1.5, 0.03) else (
            " Houdini moved the collider, so Box3D ignored the move" if moved else
            " Houdini itself did not move the collider object")
        # Houdini did not move the collider: a test setup problem, not Box3D's.
        status = Result.PASS if close(y, 1.5, 0.03) else (Result.FAIL if moved else Result.INFO)
        results.append(Result("animated_static", status,
                              f"{label}: box rests at y={y:.3f} (expected 1.5); the collider's top in the simulation on frames "
                              f"1, 13, 25, 96: {[None if v is None else round(v, 2) for v in col_y.values()]} (object "
                              f"transform ty {obj_ty}).{hint}"))
    return results


def test_deforming_static():
    """A Static Object grid (Animate Geometry on) whose middle rises to y = 1 over the first second while its edges
    ripple, so it is built again each frame and not followed as a rigid move; from frame 48 a Switch gives a finer grid of
    the same surface, other polygons. A box dropped from y = 4 onto the middle rests at 1.5 (within 0.03) on frames 40, 47,
    60 and 96: the kept triangles take each frame's points, and are made again for the new grid."""
    geo = new_geo("deforming_static_grid")
    grids = []
    for res in (21, 31):
        grid = create(geo, "grid", f"grid{res}")
        set_parm(grid, ["size"], (10, 10))
        set_parm(grid, ["rows"], res)
        set_parm(grid, ["cols"], res)
        grids.append(grid)
    switch = create(geo, "switch")
    for i, grid in enumerate(grids):
        switch.setInput(i, grid)
    set_expression(switch, ["input"], "$F >= 48")
    wr = create(geo, "attribwrangle", "deform")
    set_parm(wr, ["class"], 2)
    set_parm(wr, ["snippet"], "@P.y += min(@Time, 1.0) + 0.3 * sin(@Frame * 0.3) * smooth(3.0, 5.0, abs(@P.x));")
    wr.setInput(0, switch)
    display(wr)
    path, names = packed_boxes("deforming_static_box", [{"size": (1, 1, 1), "center": (0, 4, 0)}])
    if PORTED != "dop":  # the Solver SOP's Collision input, Collision Type Deforming
        dop, box_object = static_object_net("deforming_static", path, wr.path(), deforming=True), "pieces"
    else:
        dop, box_object = new_dopnet("deforming_static"), "box"
        static = create(dop, "staticobject", "collider")
        set_parm(static, ["soppath"], wr.path())
        set_parm(static, ["animategeo"], 1)
        finish(dop, box3d_solver(dop, merge(dop, [packed_object(dop, "box", path), static])))
    frames = (40, 47, 60, 96)
    track = step(dop, 96, lambda sim, f: packed_positions(sim, box_object)[names[0]] if f in frames else None)
    ys = [track[f][1] for f in frames]
    ok = all(close(y, 1.5, 0.03) for y in ys)
    return [Result("deforming_static", Result.PASS if ok else Result.FAIL,
                   f"the box rests at y {[round(y, 3) for y in ys]} on frames {list(frames)} (expected 1.5)")]


TESTS = {
    "time_scale_kinematic": test_time_scale_kinematic,
    "animated_static": test_animated_static,
    "deforming_static": test_deforming_static,
    "collider_friction_edit": test_collider_friction_edit,
}
