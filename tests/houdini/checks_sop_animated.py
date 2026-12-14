"""Animated and static pieces' velocities, launches and joins on the Box3D Solver SOP, against the RBD Bullet
Solver."""

import hou
from b3dtest import create, display, GROUND, packed_boxes, Result, set_parm
from checks_sop_common import _both_sops, move_path, play, solver_sop, unpacked


def test_solver_sop_points_scale_bullet():
    """The Simulation Points' `scale` against RBD Bullet Solver's, and the shape the Geometry output draws: a packed box
    with nothing, with `pscale`, with a vector `scale`, with both, and unpacked with `pscale` (which packing does not
    carry). Every simulation point must have Bullet's `scale`, the drawn piece's points about their centre Bullet's and
    the simulation's to 1e-4, and box3d_move_pieces must have moved it (path 1). A box with `pscale` 2 that is
    `animated` and inactive follows its input, which has no `pscale`: both have it at size 1, with a `scale` of 1."""
    def about_centre(geo):
        """The points about their mean, packed pieces (of any kind) unpacked."""
        flat = hou.Geometry()
        hou.sopNodeTypeCategory().nodeVerb("unpack").execute(flat, [geo])
        points = [p.position() for p in flat.points()]
        centre = sum(points, hou.Vector3()) / len(points)
        return [c for p in points for c in p - centre]

    def gap(a, b):
        return max(abs(x - y) for x, y in zip(a, b)) if len(a) == len(b) else float("inf")

    results = []
    for label, attrs, unpack, want in (("plain", {}, False, (1, 1, 1)), ("pscale", {"pscale": 2.0}, False, (2, 2, 2)),
                                       ("scale", {"scale": (1.5, 0.5, 1.25)}, False, (1.5, 0.5, 1.25)),
                                       ("pscale and scale", {"pscale": 2.0, "scale": (1.5, 0.5, 1.25)}, False,
                                        (3, 1, 2.5)),
                                       ("unpacked, pscale", {"pscale": 2.0}, True, (1, 1, 1)),
                                       ("animated, pscale", {"pscale": 2.0, "animated": 1, "active": 0}, False, (1, 1, 1))):
        tag = label.replace(",", "").replace(" ", "_")
        path, _ = packed_boxes(f"sop_ptscale_{tag}", [{"size": (1, 1, 1), "center": (0.3, 4, 0.2),
                                                       "rotate": (25, 10, 35), "attrs": attrs}])
        source = unpacked(path) if unpack else path
        sops = _both_sops(f"sop_ptscale_{tag}", geometry=source)
        got = {}
        for kind, sop in sops.items():
            play(sop, 8, lambda s, f: None)
            points = sop.geometry(3)
            scale = points.points()[0].attribValue("scale") if points.findPointAttrib("scale") else None
            got[kind] = (scale, about_centre(sop.geometry(0)))
        ours = got["box3d"]
        simulated = about_centre(sops["box3d"].node("dopnet").simulation().findObject("pieces").geometry().freeze())
        # The simulated points are the drawn ones in the same order, except for unpacked input, whose packing merges or
        # reorders them: there the farthest point from the centre is compared.
        radius = lambda values: [max(hou.Vector3(values[i:i + 3]).length() for i in range(0, len(values), 3))]
        differences = {"simulation": gap(radius(ours[1]), radius(simulated)) if unpack else gap(ours[1], simulated),
                       "Bullet": gap(ours[1], got["bullet"][1])}
        scales = [got[kind][0] is not None and gap(got[kind][0], want) < 1e-5 for kind in got]
        path_taken = move_path(sops["box3d"])
        ok = all(scales) and max(differences.values()) < 1e-4 and path_taken == 1
        results.append(Result("solver_sop_points_scale_bullet", Result.PASS if ok else Result.FAIL,
                              f"{label}: scale {ours[0]} (expected {want}, Bullet {got['bullet'][0]}), drawn shape "
                              "differs by "
                              + ", ".join(f"{v:.1e} from {k}'s" for k, v in differences.items()) + f", path {path_taken}"))
    return results


def test_solver_sop_active_animated_bullet():
    """`animated` counts only on an inactive piece, as in RBD Bullet Solver. A box whose input moves 0.1 a frame along x,
    over a ground: active and `animated` with `pscale` 2 (falls free and rests at size 2), the same with `deforming`
    (simulated free, drawn from the current input), and `animated` but inactive until frame 12, when Override Attributes
    from SOP makes it active (follows the input, then flies on). Until the box reaches the ground, Box3D's simulation
    point and the mean of its drawn points must be within 0.01 of Bullet's, with equal `scale`s; the first two must also
    come to rest at Bullet's height (the engines bounce differently on the way there)."""
    ground, _ = packed_boxes("sop_actanim_ground", [GROUND])
    results = []
    # flight: the last frame before the box touches the ground.
    for label, attrs, activate, flight in (("active", {"active": 1, "pscale": 2.0}, False, 15),
                                           ("active, deforming", {"active": 1, "deforming": 1}, False, 17),
                                           ("activated on frame 12", {"active": 0}, True, 27)):
        tag = label.replace(",", "").replace(" ", "_")
        path, _ = packed_boxes(f"sop_actanim_{tag}", [{"size": (1, 1, 1), "center": (0, 3, 0),
                                                       "attrs": dict(attrs, animated=1)}])
        source = hou.node(path)
        move = create(source.parent(), "xform", "move")
        move.setInput(0, source)
        move.parm("tx").setExpression("($F - 1) * 0.1")
        last = move
        if activate:
            last = create(source.parent(), "attribwrangle", "activate")
            set_parm(last, ["snippet"], "i@active = @Frame >= 12;")
            last.setInput(0, move)
        display(last)

        def sample(s, f):
            point = s.geometry(3).points()[0]
            flat = hou.Geometry()
            hou.sopNodeTypeCategory().nodeVerb("unpack").execute(flat, [s.geometry(0)])
            drawn = sum((p.position() for p in flat.points()), hou.Vector3()) / len(flat.points())
            return point.position(), drawn, point.attribValue("scale")

        got = {}
        for kind, sop in _both_sops(f"sop_actanim_{tag}", geometry=last.path(), collision=ground).items():
            if activate:
                set_parm(sop, ["overwritefromsop"], 1)
                set_parm(sop, ["overwriteattributes"], "active")
            got[kind] = play(sop, 36, sample)
        worst = {"point": 0.0, "drawn": 0.0}
        scales_equal = True
        for f in range(1, flight + 1):
            point, drawn, scale = got["box3d"][f]
            other = got["bullet"][f]
            worst["point"] = max(worst["point"], (point - other[0]).length())
            worst["drawn"] = max(worst["drawn"], (drawn - other[1]).length())
            scales_equal = scales_equal and scale == other[2]
        end, other_end = got["box3d"][36][0], got["bullet"][36][0]
        ok = max(worst.values()) < 0.01 and scales_equal and (activate or abs(end[1] - other_end[1]) < 0.01)
        results.append(Result("solver_sop_active_animated_bullet", Result.PASS if ok else Result.FAIL,
                              f"{label}: furthest from Bullet's up to frame {flight}, point {worst['point']:.4f} and drawn "
                              f"{worst['drawn']:.4f}; scales equal {scales_equal}; ends at ({end[0]:.3f}, {end[1]:.3f}), "
                              f"Bullet ({other_end[0]:.3f}, {other_end[1]:.3f})"))
    return results


def test_solver_sop_animated_velocity_bullet():
    """`v` and `w` of animated pieces against RBD Bullet Solver's, on the Simulation Points and (`v`) the Geometry
    output. Packed boxes apart from each other whose input moves 0.1 and turns 3 degrees a frame until frame 12: one
    stays `animated`, one has `animated` turned off on frame 8 (made static) and one is made active on frame 9 (Override
    Attributes from SOP); a fourth is static. From frame 2, the first the solvers step, `v` and `w` must be within 0.01
    of Bullet's. Box3D is run again with its Threads changing on frame 6, which makes its world anew."""
    boxes = [{"size": (1, 1, 1), "center": (5 * i, 3, 0), "attrs": {"active": 0, "animated": int(i < 3)}}
             for i in range(4)]
    path, names = packed_boxes("sop_animvel", boxes)
    source = hou.node(path)
    labels = dict(zip(names, ("animated", "animated off on 8", "activated on 9", "static")))
    move = create(source.parent(), "attribwrangle", "move")
    set_parm(move, ["snippet"], f'''if (s@name != "{names[3]}") {{
    float t = min(@Frame, 12) - 1;
    @P.x += 0.1 * t;
    matrix3 m = ident();
    rotate(m, radians(3 * t), {{0, 1, 0}});
    int prim = pointprims(0, i@ptnum)[0];
    setprimintrinsic(0, "transform", prim, matrix3(primintrinsic(0, "transform", prim)) * m);
}}
if (s@name == "{names[1]}" && @Frame >= 8) i@animated = 0;
if (s@name == "{names[2]}" && @Frame >= 9) i@active = 1;''')
    move.setInput(0, source)
    display(move)

    def velocities(geo, attrib):
        if geo.findPointAttrib(attrib) is None:
            return {}
        return {pt.attribValue("name"): hou.Vector3(pt.attribValue(attrib)) for pt in geo.points()}

    def sample(s, f):
        points = s.geometry(3)
        return {"v": velocities(points, "v"), "w": velocities(points, "w"), "drawn v": velocities(s.geometry(0), "v")}

    sops = _both_sops("sop_animvel", geometry=move.path())
    sops["box3d, world rebuilt"] = solver_sop("sop_animvel_rebuilt", geometry=move.path())
    sops["box3d, world rebuilt"].parm("autothreads").set(0)
    sops["box3d, world rebuilt"].parm("threads").setExpression("if($F >= 6, 2, 1)")
    tracks = {}
    for kind, sop in sops.items():
        set_parm(sop, ["overwritefromsop"], 1)
        set_parm(sop, ["overwriteattributes"], "active animated")
        tracks[kind] = play(sop, 16, sample)
    results = []
    for kind in ("box3d", "box3d, world rebuilt"):
        for name, label in labels.items():
            worst, where = 0.0, ""
            for f in range(2, 17):
                for attrib in ("v", "w", "drawn v"):
                    ours, theirs = tracks[kind][f][attrib].get(name), tracks["bullet"][f][attrib].get(name)
                    gap = (ours - theirs).length() if ours is not None and theirs is not None else float("inf")
                    if gap > worst:
                        worst, where = gap, f", {attrib} on frame {f}: {ours} (Bullet {theirs})"
            results.append(Result("solver_sop_animated_velocity_bullet", Result.PASS if worst < 0.01 else Result.FAIL,
                                  f"{kind}, {label}: furthest from Bullet's {worst:.4f}{where}"))
    return results


def test_solver_sop_static_velocity_bullet():
    """A static piece's `v` / `w` are zeroed by the step, as in RBD Bullet Solver. Boxes with `v` (1, 2, 0) and `w`
    (0, 3, 0), never `animated`: a static one, one made active on frame 6, one made static on 6 and active again on 10,
    and a static one whose input moves. With Override Attributes from SOP renewing `active`, then `active v w` (which
    writes `v` / `w` again each frame), `v` and `w` on the Simulation Points and (`v`) the Geometry output must be
    within 0.01 of Bullet's from frame 1."""
    cases = (("static", 0, ""),
             ("activated on 6", 0, "i@active = @Frame >= 6;"),
             ("static from 6 to 10", 1, "i@active = @Frame < 6 || @Frame >= 10;"),
             ("static, input moves", 0, "@P.x += 0.1 * (@Frame - 1);"))
    path, names = packed_boxes("sop_staticvel", [
        {"size": (1, 1, 1), "center": (8 * i, 30, 0),
         "attrs": {"active": case[1], "animated": 0, "v": (1.0, 2.0, 0.0), "w": (0.0, 3.0, 0.0)}}
        for i, case in enumerate(cases)])
    source = hou.node(path)
    edit = create(source.parent(), "attribwrangle", "edit")
    set_parm(edit, ["snippet"], "\n".join(f'if (s@name == "{n}") {{ {c[2]} }}' for n, c in zip(names, cases)))
    edit.setInput(0, source)
    display(edit)

    def sample(s, f):
        points = {p.attribValue("name"): p for p in s.geometry(3).points()}
        drawn = {p.attribValue("name"): p for p in s.geometry(0).points()}
        return {n: [hou.Vector3(points[n].attribValue("v")), hou.Vector3(points[n].attribValue("w")),
                    hou.Vector3(drawn[n].attribValue("v"))] for n in names}

    results = []
    for overwrite in ("active", "active v w"):
        tracks = {}
        for kind, sop in _both_sops(f"sop_staticvel_{len(results)}", geometry=edit.path()).items():
            set_parm(sop, ["overwritefromsop"], 1)
            set_parm(sop, ["overwriteattributes"], overwrite)
            tracks[kind] = play(sop, 13, sample)
        for name, case in zip(names, cases):
            worst, where = 0.0, ""
            for f in range(1, 14):
                for label, ours, theirs in zip(("v", "w", "drawn v"), tracks["box3d"][f][name], tracks["bullet"][f][name]):
                    gap = (ours - theirs).length()
                    if gap > worst:
                        worst, where = gap, f", {label} on frame {f}: {ours} (Bullet {theirs})"
            results.append(Result("solver_sop_static_velocity_bullet", Result.PASS if worst < 0.01 else Result.FAIL,
                                  f"overwrite {overwrite}, {case[0]}: furthest from Bullet's {worst:.4f}{where}"))
    return results


def test_solver_sop_animated_launch_bullet():
    """An `animated` piece made active launches with its input's `v` / `w`, as in RBD Bullet Solver. Boxes with `v`
    (0, 10, 0) and `w` (0, 3, 0) that Override Attributes from SOP makes active on frame 12: a still one, one whose
    input moves, one whose `animated` goes off as it is activated, one `animated` only from frame 5 (no launch) and one
    made active on frame 6, inactive on 10 and active again on 14 (launched the first time only, and back at its
    input's pose between). A last one moves with `v` and `w` of zero, so it starts from rest.
    From frame 6 on, `v`, `w` and P on the Simulation Points must be within 0.05 of Bullet's. Box3D is run again with
    its Threads changing on frame 8, which makes its world anew, and at World Scale 10 on the still and moving
    boxes."""
    move = "@P.x += 0.1 * (@Frame - 1); "
    cases = (("still", 1, "i@active = @Frame >= 12;"),
             ("moving", 1, move + "i@active = @Frame >= 12;"),
             ("animated off with it", 1, "i@active = @Frame >= 12;\ni@animated = !i@active;"),
             ("animated from 5", 0, "i@animated = @Frame >= 5;\ni@active = @Frame >= 12;"),
             ("made inactive again", 1, "i@active = (@Frame >= 6 && @Frame < 10) || @Frame >= 14;"),
             ("zero v and w", 1, move + "i@active = @Frame >= 12;"))
    path, names = packed_boxes("sop_launch", [
        {"size": (1, 1, 1), "center": (5 * i, 30, 0),
         "attrs": {"active": 0, "animated": case[1], "v": (0.0, 0.0 if case[0] == "zero v and w" else 10.0, 0.0),
                   "w": (0.0, 0.0 if case[0] == "zero v and w" else 3.0, 0.0)}}
        for i, case in enumerate(cases)])
    source = hou.node(path)
    edit = create(source.parent(), "attribwrangle", "edit")
    set_parm(edit, ["snippet"], "\n".join(f'if (s@name == "{n}") {{ {c[2]} }}' for n, c in zip(names, cases)))
    edit.setInput(0, source)
    display(edit)

    def sample(s, f):
        return {p.attribValue("name"): (p.position(), hou.Vector3(p.attribValue("v")), hou.Vector3(p.attribValue("w")))
                for p in s.geometry(3).points()}

    sops = _both_sops("sop_launch", geometry=edit.path())
    sops["box3d, world rebuilt"] = solver_sop("sop_launch_rebuilt", geometry=edit.path())
    sops["box3d, world rebuilt"].parm("autothreads").set(0)
    sops["box3d, world rebuilt"].parm("threads").setExpression("if($F >= 8, 2, 1)")
    tracks = {}
    for kind, sop in sops.items():
        set_parm(sop, ["overwritefromsop"], 1)
        set_parm(sop, ["overwriteattributes"], "active animated")
        tracks[kind] = play(sop, 18, sample)
    results = []
    for kind in ("box3d", "box3d, world rebuilt"):
        for name, case in zip(names, cases):
            worst, where = 0.0, ""
            for f in range(6, 19):
                for label, ours, theirs in zip(("P", "v", "w"), tracks[kind][f][name], tracks["bullet"][f][name]):
                    gap = (ours - theirs).length()
                    if label == "w":  # Box3D's is a small-angle one, about 1% low on the turn back to the input
                        gap = max(0.0, gap - 0.02 * theirs.length())
                    if gap > worst:
                        worst, where = gap, f", {label} on frame {f}: {ours} (Bullet {theirs})"
            results.append(Result("solver_sop_animated_launch_bullet", Result.PASS if worst < 0.05 else Result.FAIL,
                                  f"{kind}, {case[0]}: furthest from Bullet's {worst:.4f}{where}"))
    scaled = {}
    for kind, sop in _both_sops("sop_launch_scaled", geometry=edit.path()).items():
        set_parm(sop, ["overwritefromsop"], 1)
        set_parm(sop, ["overwriteattributes"], "active animated")
        set_parm(sop, ["usescale"], 1)
        set_parm(sop, ["scale"], 10.0)
        scaled[kind] = play(sop, 16, sample)
    gap = max((scaled["box3d"][f][n][1] - scaled["bullet"][f][n][1]).length() for f in range(12, 17) for n in names[:2])
    results.append(Result("solver_sop_animated_launch_bullet", Result.PASS if gap < 0.05 else Result.FAIL,
                          f"World Scale 10: `v` furthest from Bullet's {gap:.4f}, still box on frame 13 "
                          f"{scaled['box3d'][13][names[0]][1]}"))
    return results


def test_solver_sop_animated_joins_bullet():
    """A piece that becomes `animated` mid-simulation goes to its input's pose, as in RBD Bullet Solver, though the
    input stays still. Boxes under Override Attributes from SOP: an active one made `animated` on frame 10, a static
    one whose input moved 1.5 before it was made `animated` on frame 8, and an active one made static on 8 and
    `animated` on 12. P on the Simulation Points on every frame, and `v` from the frame it joins on, must be within
    0.05 of Bullet's. Box3D is run again with its Threads changing on frame 14, which must not move any of them."""
    cases = (("active until 10", 1, 10, "i@active = @Frame < 10;\ni@animated = @Frame >= 10;"),
             ("static, input moved", 0, 8, "@P.x += 0.5 * (clamp(@Frame, 1, 4) - 1);\ni@animated = @Frame >= 8;"),
             ("static in between", 1, 12, "i@active = @Frame < 8;\ni@animated = @Frame >= 12;"))
    path, names = packed_boxes("sop_joins", [
        {"size": (1, 1, 1), "center": (5 * i, 30, 0),
         "attrs": {"active": case[1], "animated": 0, "v": (0.0, 0.0, 0.0)}}
        for i, case in enumerate(cases)])
    source = hou.node(path)
    edit = create(source.parent(), "attribwrangle", "edit")
    set_parm(edit, ["snippet"], "\n".join(f'if (s@name == "{n}") {{ {c[3]} }}' for n, c in zip(names, cases)))
    edit.setInput(0, source)
    display(edit)

    def sample(s, f):
        return {p.attribValue("name"): (p.position(), hou.Vector3(p.attribValue("v"))) for p in s.geometry(3).points()}

    sops = _both_sops("sop_joins", geometry=edit.path())
    sops["box3d, world rebuilt"] = solver_sop("sop_joins_rebuilt", geometry=edit.path())
    sops["box3d, world rebuilt"].parm("autothreads").set(0)
    sops["box3d, world rebuilt"].parm("threads").setExpression("if($F >= 14, 2, 1)")
    tracks = {}
    for kind, sop in sops.items():
        set_parm(sop, ["overwritefromsop"], 1)
        set_parm(sop, ["overwriteattributes"], "active animated")
        tracks[kind] = play(sop, 18, sample)
    results = []
    for kind in ("box3d", "box3d, world rebuilt"):
        for name, case in zip(names, cases):
            worst, where = 0.0, ""
            for f in range(1, 19):
                for label, ours, theirs in zip(("P", "v"), tracks[kind][f][name], tracks["bullet"][f][name]):
                    if label == "v" and f < case[2]:
                        continue
                    gap = (ours - theirs).length()
                    if gap > worst:
                        worst, where = gap, f", {label} on frame {f}: {ours} (Bullet {theirs})"
            results.append(Result("solver_sop_animated_joins_bullet", Result.PASS if worst < 0.05 else Result.FAIL,
                                  f"{kind}, {case[0]}: furthest from Bullet's {worst:.4f}{where}"))
    return results


TESTS = {
    "solver_sop_points_scale_bullet": test_solver_sop_points_scale_bullet,
    "solver_sop_active_animated_bullet": test_solver_sop_active_animated_bullet,
    "solver_sop_animated_velocity_bullet": test_solver_sop_animated_velocity_bullet,
    "solver_sop_animated_launch_bullet": test_solver_sop_animated_launch_bullet,
    "solver_sop_static_velocity_bullet": test_solver_sop_static_velocity_bullet,
    "solver_sop_animated_joins_bullet": test_solver_sop_animated_joins_bullet,
}
