"""How the Box3D Solver SOP moves its Geometry output: the fast paths for transforms and constraints, and the Move
Pieces SOP."""

import hou
from b3dtest import constraint_lines, create, display, GROUND, new_geo, packed_boxes, Result, set_parm
from checks_sop_common import move_path, play, solver_sop


def test_solver_sop_fast_transform():
    """The Geometry output's faster path (`box3d_move_pieces`) against Transform Pieces, for unpacked pieces that fall
    and tumble onto the ground: without normals, with point normals, with vertex normals (of length 2, which must
    stay), with both, the first and the third again with the `name` on the primitives as Voronoi Fracture leaves it,
    and with a point or a vertex attribute of vector type, which it does not move, so it must take its fallback input,
    Transform Pieces. P, w, v and N must differ by under 1e-5 between the two, and it must move the pieces itself (path
    1) for the first six and take the fallback (path 0) for the last two. Then pieces that carry a shear or a scale: polygons sheared in their SOP (it moves their points
    as Transform Pieces does: path 1, under 1e-5), and packed pieces (plain, scaled 1.5, sheared), whose rotation is
    their packed transform: path 1 must give Transform Pieces' packed transform and points to under 1e-5, turned, with
    the scale and shear kept (a sheared piece tells the order of the product apart), and the Geometry output must be
    the same; packed pieces with a vector point attribute take Transform Pieces."""
    ground, _ = packed_boxes("sop_fast_ground", [GROUND])
    results = []
    vertex_normals = "v@N = 2 * prim_normal(0, @primnum, 0.5, 0.5);"
    for label, normals, name_class, cls, extra, want_path in (
            ("no normals", False, "point", None, "", 1), ("normals", True, "point", None, "", 1),
            ("vertex normals", False, "point", "vertex", vertex_normals, 1),
            ("point and vertex normals", True, "point", "vertex", vertex_normals, 1),
            ("primitive name", False, "primitive", None, "", 1),
            ("primitive name, vertex normals", False, "primitive", "vertex", vertex_normals, 1),
            ("typed vector", False, "point", "point",
             'v@up = {0, 1, 0};\nsetattribtypeinfo(0, "point", "up", "vector");', 0),
            ("typed vertex vector", False, "point", "vertex",
             'v@up = {0, 1, 0};\nsetattribtypeinfo(0, "vertex", "up", "vector");', 0)):
        tag = label.replace(",", "").replace(" ", "_")
        raw = new_geo(f"sop_fast_{tag}")
        box = create(raw, "box", "box")
        set_parm(box, ["t"], (0.3, 2.5, 0.2))
        set_parm(box, ["r"], (25, 10, 35))
        last = box
        if normals:
            nrm = create(raw, "normal", "normals")
            set_parm(nrm, ["type"], 0)  # point normals
            nrm.setInput(0, last)
            last = nrm
        for node_name, node_class, snippet in (("name", name_class, 's@name = "piece0";'), ("extra", cls, extra)):
            if not node_class:
                continue
            wr = create(raw, "attribwrangle", node_name)
            set_parm(wr, ["class"], node_class)
            set_parm(wr, ["snippet"], snippet)
            wr.setInput(0, last)
            last = wr
        display(last)
        sop = solver_sop(f"sop_fast_{tag}_solver", geometry=last.path(), collision=ground)
        play(sop, 20, lambda s, f: None)
        path = move_path(sop)
        reference = sop.node("transform_geometry").geometry()
        wrangle = sop.node("move_pieces_geometry").geometry()
        worst = {}
        for attrib in ("P", "w", "v", "N"):
            if reference.findPointAttrib(attrib) is None or wrangle.findPointAttrib(attrib) is None:
                continue
            for a, b in zip(reference.points(), wrangle.points()):
                va = tuple(a.position()) if attrib == "P" else a.attribValue(attrib)
                vb = tuple(b.position()) if attrib == "P" else b.attribValue(attrib)
                worst[attrib] = max(worst.get(attrib, 0.0), max(abs(x - y) for x, y in zip(va, vb)))
        if cls == "vertex" and want_path == 1:  # N, turned from the input's
            pairs = [(hou.Vector3(x.attribValue("N")), hou.Vector3(y.attribValue("N")), hou.Vector3(z.attribValue("N")))
                     for a, b, c in zip(reference.prims(), wrangle.prims(), last.geometry().prims())
                     for x, y, z in zip(a.vertices(), b.vertices(), c.vertices())]
            worst["N"] = max(worst.get("N", 0.0), max((x - y).length() for x, y, _ in pairs))  # the point N too, if any
            turned = max((y - z).length() for _, y, z in pairs) > 0.05 and abs(pairs[0][1].length() - 2) < 1e-4
        else:
            turned = True
        ok = path == want_path and all(v < 1e-5 for v in worst.values()) and (want_path == 0 or "P" in worst) and turned
        if normals:
            ok = ok and "N" in worst
        results.append(Result("solver_sop_fast_transform", Result.PASS if ok else Result.FAIL,
                              f"{label}: path {path} (expected {want_path}); largest difference from Transform Pieces "
                              f"{ {k: f'{v:.1e}' for k, v in worst.items()} }"))

    # Pieces with a shear or a scale: sheared polygons, and packed pieces (their rotation, scale and shear are the packed
    # transform, which only Transform Pieces moves).
    shear, scale = (0.4, 0.2, 0.3), 1.5
    for label, packed, extra, want_path in (("sheared polygons", False, {"shear": shear}, 1),
                                            ("packed", True, {}, 1),
                                            ("packed, scaled", True, {"scale": scale}, 1),
                                            ("packed, sheared", True, {"shear": shear}, 1),
                                            ("packed, point scale", True, {"point scale": (1.5, 0.8, 1.2)}, 1),
                                            ("packed, typed vector", True, {"vector": True}, 0)):
        tag = label.replace(", ", "_").replace(" ", "_")
        if packed:
            point_scale = extra.get("point scale")
            path_in, _ = packed_boxes(f"sop_fast_{tag}_pieces", [
                {"size": (1, 1, 1), "center": (0.3, 2.5, 0.2), "rotate": (25, 10, 35),
                 "attrs": {"scale": point_scale} if point_scale else {}}])
            src = hou.node(path_in)
            last = src
            if point_scale:
                pass
            elif extra.get("vector"):
                last = src.parent().createNode("attribwrangle", "typed_vector")
                last.setInput(0, src)
                set_parm(last, ["class"], "point")
                set_parm(last, ["snippet"], 'v@up = {0, 1, 0};\nsetattribtypeinfo(0, "point", "up", "vector");')
            elif extra:
                last = src.parent().createNode("xform", "packed_xform")
                last.setInput(0, src)
                for parm, value in extra.items():
                    set_parm(last, [parm], value)
            display(last)
        else:
            raw = new_geo(f"sop_fast_{tag}")
            last = create(raw, "box", "box")
            set_parm(last, ["t"], (0.3, 2.5, 0.2))
            set_parm(last, ["r"], (25, 10, 35))
            sheared = create(raw, "xform", "shear")
            sheared.setInput(0, last)
            set_parm(sheared, ["shear"], extra["shear"])
            wr = create(raw, "attribwrangle", "name")
            set_parm(wr, ["class"], "point")
            set_parm(wr, ["snippet"], 's@name = "piece0";')
            wr.setInput(0, sheared)
            display(wr)
            last = wr
        sop = solver_sop(f"sop_fast_{tag}_solver", geometry=last.path(), collision=ground)
        play(sop, 20, lambda s, f: None)
        path = move_path(sop)
        reference = sop.node("transform_geometry").geometry()
        result = sop.geometry(0)
        if packed:
            # The output's packed transform against Transform Pieces' (the 3x3 turned by the fall, scale and shear in it).
            ref_t = reference.prims()[0].intrinsicValue("transform")
            out_t = result.prims()[0].intrinsicValue("transform")
            diff = max(abs(a - b) for a, b in zip(ref_t, out_t))
            identity = max(abs(a - b) for a, b in zip(out_t, (1, 0, 0, 0, 1, 0, 0, 0, 1)))
            turned = max(abs(a - b) for a, b in zip(ref_t, (scale if "scaled" in label else 1.0, 0, 0, 0,
                                                            scale if "scaled" in label else 1.0, 0, 0, 0,
                                                            scale if "scaled" in label else 1.0))) > 0.05
            moved = sop.node("move_pieces_geometry").geometry()
            wrangle_t = max(abs(a - b) for a, b in zip(ref_t, moved.prims()[0].intrinsicValue("transform")))
            wrangle_p = max(abs(a - b) for a, b in zip(reference.points()[0].position(), moved.points()[0].position()))
            ok = path == want_path and diff < 1e-5 and turned and (want_path == 0 or max(wrangle_t, wrangle_p) < 1e-5)
            if "point scale" in extra:  # the case is empty unless the scale reached the simulation points
                ok = ok and sop.node("import_points").geometry().findPointAttrib("scale") is not None
            text = (f"output's packed transform differs from Transform Pieces' by {diff:.1e}, the fast path's by "
                    f"{wrangle_t:.1e} (point {wrangle_p:.1e}), the output's from the input's unturned one by {identity:.2f}")
        else:
            worst = 0.0
            for attrib in ("P", "w", "v"):
                for a, b in zip(reference.points(), sop.node("move_pieces_geometry").geometry().points()):
                    va = tuple(a.position()) if attrib == "P" else a.attribValue(attrib)
                    vb = tuple(b.position()) if attrib == "P" else b.attribValue(attrib)
                    worst = max(worst, max(abs(x - y) for x, y in zip(va, vb)))
            ok = path == want_path and worst < 1e-5
            text = f"largest difference from Transform Pieces {worst:.1e}"
        results.append(Result("solver_sop_fast_transform", Result.PASS if ok else Result.FAIL,
                              f"{label}: path {path} (expected {want_path}); {text}"))
    return results


# Every joint type a line can name: Box3D's (Box3D Constraint Properties' menu) and SideFX's.
_FAST_JOINT_TYPES = ["Weld", "Spherical", "Revolute", "Prismatic", "Distance", "Motor", "Parallel", "Wheel", "Filter",
                     "Motion Lock", "Glue", "Hard", "Spring", "Soft", "ConeTwist"]


def test_solver_sop_fast_constraints():
    """The constraints output's faster path (`box3d_move_pieces` with Constraint Network on) against Transform Pieces and
    reset_world_anchors: three boxes thrown spinning onto the ground, held by Distance lines to each other, to a world
    anchor named "" and to one named "-1", every network point carrying a random quaternion `local_orient` and
    `current_orient` and an untyped vector. Over 24 frames it must move them itself (path 1), both must keep every point and
    line with the same point attributes, and P, v and the quaternions (turned by the piece, so the order of the product
    shows) must differ by under 1e-5 (against the attribute's largest value, once that is above 1: the third network throws its pieces to hundreds of m/s), the anchors staying where the network put them. With a point attribute of vector
    type, which it does not move, it must take its fallback input, Transform Pieces. The third network has a line of
    every joint type (Box3D's ten and SideFX's Glue, Hard, Spring, Soft and Cone Twist) between a chain of boxes and
    must match the same way."""
    ground, _ = packed_boxes("sop_fastcon_ground", [GROUND])
    results = []
    every_type = _FAST_JOINT_TYPES
    for label, typed, want_path in (("plain", False, 1), ("typed vector", True, 0), ("every joint type", False, 1)):
        tag = label.replace(" ", "_")
        if label == "every joint type":
            # A chain of boxes, a line of each type between neighbours, and two world anchors.
            count = len(every_type) + 1
            pieces, names = packed_boxes(f"sop_fastcon_{tag}_pieces", [
                {"size": (1, 1, 1), "center": (2 * x, 3 + x % 3, 0), "rotate": (20 * x, 30, 10),
                 "attrs": {"v": (1.0 - x % 3, 0.0, 0.5), "w": (2.0, 3.0 * (x % 4), 1.0)}} for x in range(count)])
            lines = constraint_lines(f"sop_fastcon_{tag}_network", [
                (names[i], (2 * i + 1, 3.5, 0), names[i + 1], (2 * i + 1, 3.5, 0), kind)
                for i, kind in enumerate(every_type)] + [
                ("", (1, 9, 0), names[1], (1, 4, 0), "Distance"), ("-1", (2, 9, 0), names[2], (4, 5, 0), "Distance")])
        else:
            pieces, names = packed_boxes(f"sop_fastcon_{tag}_pieces", [
                {"size": (1, 1, 1), "center": (x, 3 + x, 0), "rotate": (20 * x, 30, 10),
                 "attrs": {"v": (1.0 - x, 0.0, 0.5), "w": (2.0, 3.0 * x, 1.0)}} for x in (0, 1, 2)])
            lines = constraint_lines(f"sop_fastcon_{tag}_network", [
                (names[0], (0, 3, 0), names[1], (1, 4, 0), "Distance"),
                (names[1], (1, 4, 0), names[2], (2, 5, 0), "Distance"),
                ("", (1, 7, 0), names[1], (1, 4, 0), "Distance"),
                ("-1", (2, 8, 0), names[2], (2, 5, 0), "Distance")])
        net = hou.node(lines)
        extra = net.parent().createNode("attribwrangle", "quaternions")
        extra.setInput(0, net)
        set_parm(extra, ["class"], "point")
        snippet = ('vector4 q = normalize(set(rand(@ptnum + 0.1) - 0.5, rand(@ptnum + 0.2) - 0.5, '
                   'rand(@ptnum + 0.3) - 0.5, rand(@ptnum + 0.4) + 0.2));\n'
                   'p@local_orient = q;\np@current_orient = qmultiply(q, q);\nv@untyped = @P;\n'
                   'setattribtypeinfo(0, "point", "local_orient", "quaternion");\n'
                   'setattribtypeinfo(0, "point", "current_orient", "quaternion");')
        if typed:
            snippet += '\nv@up = {0, 1, 0};\nsetattribtypeinfo(0, "point", "up", "vector");'
        set_parm(extra, ["snippet"], snippet)
        display(extra)
        sop = solver_sop(f"sop_fastcon_{tag}_solver", geometry=pieces, constraints=extra.path(), collision=ground)
        worst, problems, turned, where = {}, [], 0.0, {}

        def sample(s_, f):
            nonlocal turned
            sop.geometry(1)  # the constraints output, as a user would cook it
            ref, fast = s_.node("reset_world_anchors").geometry(), s_.node("move_pieces_constraints").geometry()
            source = s_.node("switchif_keepbroken").geometry()
            if (len(ref.points()), len(ref.prims())) != (len(fast.points()), len(fast.prims())):
                problems.append(f"frame {f}: {len(ref.points())} / {len(ref.prims())} points / lines, fast path "
                                f"{len(fast.points())} / {len(fast.prims())}")
                return
            ref_attribs = sorted(a.name() for a in ref.pointAttribs())
            fast_attribs = sorted(a.name() for a in fast.pointAttribs())
            if ref_attribs != fast_attribs and f == 24:
                problems.append(f"point attributes {ref_attribs} against {fast_attribs}")
            for attrib in ("P", "v", "local_orient", "current_orient", "untyped"):
                if ref.findPointAttrib(attrib) is None or fast.findPointAttrib(attrib) is None:
                    continue
                a, b = ref.pointFloatAttribValues(attrib), fast.pointFloatAttribValues(attrib)
                scale = max(1.0, max(abs(x) for x in a))
                diff, at = max((abs(x - y) / scale, i) for i, (x, y) in enumerate(zip(a, b)))
                if diff > worst.get(attrib, 0.0):
                    worst[attrib] = diff
                    where[attrib] = (f, at // max(1, len(a) // max(1, len(ref.points()))), a[at], b[at])
            if fast.findPointAttrib("local_orient") is not None:
                a, b = source.pointFloatAttribValues("local_orient"), fast.pointFloatAttribValues("local_orient")
                turned = max(turned, max(abs(x - y) for x, y in zip(a, b)))
            for pt in fast.points():
                if pt.attribValue("name") in ("", "-1"):
                    gap = (pt.position() - source.point(pt.number()).position()).length()
                    if gap > 1e-6:
                        problems.append(f"frame {f}: anchor {pt.attribValue('name')!r} moved {gap:.2e}")

        play(sop, 24, sample)
        path = move_path(sop, "move_pieces_constraints")
        ok = (path == want_path and not problems and
              (want_path == 0 or (all(v < 1e-5 for v in worst.values()) and "local_orient" in worst and turned > 0.05)))
        results.append(Result("solver_sop_fast_constraints", Result.PASS if ok else Result.FAIL,
                              f"{label}: path {path} (expected {want_path}); largest difference from Transform Pieces "
                              f"{ {k: f'{v:.1e}' for k, v in worst.items()} }, quaternions turned by up to {turned:.2f}"
                              + ("" if ok else f"; worst at (frame, point, reference, fast) {where}")
                              + ("; " + "; ".join(problems[:4]) if problems else "")))
    return results


def test_solver_sop_move_pieces_kept():
    """`box3d_move_pieces` keeps its output between cooks and moves only what changed, so it must still match Transform
    Pieces (points, P, w, v, N and packed transforms to 1e-5) at every step that could leave it stale: 24 falling pieces,
    every fifth deleted by the solver (dead, Reap Dead Points), falling, at rest, after a jump back, forward again, with
    frames skipped, after the source SOP changes, and while it takes its fallback (an attribute to copy, Transfer
    Attributes "w Cd") and after it moves the pieces itself again (path 0 twice, then 1). Polygons named on the
    primitives with vertex normals, the same with point normals, and packed pieces."""
    ground, _ = packed_boxes("sop_kept_ground", [GROUND])
    results = []
    for label, packed, normal_type in (("polygons", False, 1), ("point normals", False, 0), ("packed", True, None)):
        tag = label.replace(" ", "_")
        boxes = [{"size": (0.8, 0.8, 0.8), "center": (1.5 * (i % 6), 1 + 0.3 * i, 1.5 * (i // 6)), "rotate": (20 * i, 15, 0),
                  "attrs": {"dead": int(i % 5 == 1)}} for i in range(24)]
        path, _ = packed_boxes(f"sop_kept_{tag}", boxes)
        last = hou.node(path)
        raw = last.parent()
        if not packed:
            for type_name, parms in (("unpack", {"transfer_attributes": "name"}),
                                     ("normal", {"type": normal_type})):
                node = create(raw, type_name, f"kept_{type_name}")
                node.setInput(0, last)
                for name, value in parms.items():
                    set_parm(node, [name], value)
                last = node
        shift = create(raw, "xform", "kept_shift")
        shift.setInput(0, last)
        # Polygons are the render pieces of packed ones on the Proxy input, whose points have `dead`.
        proxy_geo = new_geo(f"sop_kept_{tag}_proxy")
        merge = create(proxy_geo, "object_merge", "pieces")
        set_parm(merge, ["objpath1"], path)
        proxy_shift = create(proxy_geo, "xform", "shift")
        proxy_shift.setInput(0, merge)
        proxy_shift.parm("tx").setExpression(f'ch("{shift.path()}/tx")')
        display(proxy_shift)
        display(shift)
        sop = solver_sop(f"sop_kept_{tag}_solver", geometry=shift.path(), collision=ground,
                         **({} if packed else {"proxy": proxy_shift.path()}))
        set_parm(sop, ["reapdead"], 1)

        def compare():
            """The output's largest difference from Transform Pieces', None if the elements differ."""
            a, b = sop.node("transform_geometry").geometry(), sop.node("move_pieces_geometry").geometry()
            if (len(a.points()), len(a.prims())) != (len(b.points()), len(b.prims())) or not a.prims():
                return None
            worst = max(abs(x - y) for x, y in zip(a.pointFloatAttribValues("P"), b.pointFloatAttribValues("P")))
            for attribs, values in (("pointAttribs", "pointFloatAttribValues"), ("vertexAttribs", "vertexFloatAttribValues")):
                for name in ("N", "v", "w"):
                    if all(any(t.name() == name for t in getattr(g, attribs)()) for g in (a, b)):
                        worst = max([worst] + [abs(x - y) for x, y in zip(getattr(a, values)(name), getattr(b, values)(name))])
            if packed:
                for x, y in zip(a.prims(), b.prims()):
                    worst = max([worst] + [abs(m - n) for m, n in zip(x.intrinsicValue("transform"), y.intrinsicValue("transform"))])
            return worst

        got = []
        for frame in (1, 2, 3, 4, 10, 11, 60, 61, 150, 151, 20, 21, 151, 3):
            hou.setFrame(frame)
            sop.geometry(0)
            got.append((frame, compare()))
        pieces = len(sop.geometry(0).prims())
        set_parm(shift, ["tx"], 0.7)  # the source changes: the simulation runs again from new pieces
        for frame in (1, 5, 6):
            hou.setFrame(frame)
            sop.geometry(0)
            got.append((f"moved {frame}", compare()))
        # The fallback and back: the kept geometry is freed, then built again.
        transfer, to_geo = sop.parm("transferattributes").eval(), sop.parm("transfertogeo").eval()
        set_parm(sop, ["transfertogeo"], 1)
        paths = []
        for value, frames in (("w Cd", (7, 8)), (transfer, (9, 10, 4))):
            set_parm(sop, ["transferattributes"], value)
            for frame in frames:
                hou.setFrame(frame)
                sop.geometry(0)
                got.append((f"{value!r} {frame}", compare()))
                paths.append(move_path(sop))
        set_parm(sop, ["transfertogeo"], to_geo)
        bad = [g for g in got if g[1] is None or g[1] > 1e-5]
        path_taken = move_path(sop)
        ok = not bad and path_taken == 1 and paths == [0, 0, 1, 1, 1] and pieces == (19 if packed else 19 * 6)
        worst = max((g[1] for g in got if g[1] is not None), default=-1.0)
        results.append(Result("solver_sop_move_pieces_kept", Result.PASS if ok else Result.FAIL,
                              f"{label}: path {path_taken}, paths {paths} (expected [0, 0, 1, 1, 1]) through the "
                              f"fallback, {pieces} primitives left of {24 if packed else 24 * 6}, largest "
                              f"difference from Transform Pieces {worst:.1e}" + (f"; PROBLEMS: {bad}" if bad else "")))
    return results


def test_solver_sop_move_pieces_names():
    """Which piece `box3d_move_pieces` gives a point. Two boxes sharing points, named on the primitives, where the solver
    deletes one (its packed piece on the Proxy input is dead): every point left falls with the other, whichever comes
    first in the input, and matches Transform Pieces. Two separate boxes, one with an empty name (on the primitives, on
    the points): the simulation has a piece of that name, so both fall."""
    results = []
    for dead in (0, 1):
        raw = new_geo(f"sop_names_shared{dead}")
        box = create(raw, "box", "box")
        set_parm(box, ["size"], (2, 1, 1))
        set_parm(box, ["t"], (0, 5, 0))
        set_parm(box, ["type"], "polymesh")
        set_parm(box, ["divrate"], (3, 2, 2))
        name = create(raw, "attribwrangle", "name")
        set_parm(name, ["class"], "primitive")
        set_parm(name, ["snippet"], 's@name = "piece" + itoa(v@P.x > 0);')
        name.setInput(0, box)
        display(name)
        proxy, _ = packed_boxes(f"sop_names_proxy{dead}", [{"size": (0.9, 1, 1), "center": (2 * i - 1, 5, 0),
                                                            "attrs": {"dead": int(i == dead)}} for i in range(2)])
        sop = solver_sop(f"sop_names_shared{dead}_solver", geometry=name.path(), proxy=proxy)
        set_parm(sop, ["reapdead"], 1)
        play(sop, 10, lambda s, f: None)
        moved, reference = sop.node("move_pieces_geometry").geometry(), sop.node("transform_geometry").geometry()
        low = min((p.position()[1] for p in moved.points()), default=9.0)
        high = max((p.position()[1] for p in moved.points()), default=9.0)
        worst = max((abs(x - y) for x, y in zip(moved.pointFloatAttribValues("P"), reference.pointFloatAttribValues("P"))),
                    default=-1.0)
        same = len(moved.points()) == len(reference.points()) > 0 and len(moved.prims()) < len(name.geometry().prims())
        ok = same and 0 <= worst < 1e-5 and abs(high - low - 1.0) < 1e-3 and high < 5.4
        results.append(Result("solver_sop_move_pieces_names", Result.PASS if ok else Result.FAIL,
                              f"shared points, piece{dead} deleted: {len(moved.prims())} of {len(name.geometry().prims())} "
                              f"primitives left, y {low:.3f} to {high:.3f} (expected 1 apart, below 5.4), largest "
                              f"difference from Transform Pieces {worst:.1e}"))
    for cls in ("primitive", "point"):
        raw = new_geo(f"sop_names_empty_{cls}")
        merge = create(raw, "merge", "merge")
        for i in range(2):
            box = create(raw, "box", f"box{i}")
            set_parm(box, ["t"], (3 * i, 5, 0))
            merge.setInput(i, box)
        name = create(raw, "attribwrangle", "name")
        set_parm(name, ["class"], cls)
        set_parm(name, ["snippet"], 's@name = v@P.x > 1.5 ? "" : "piece0";')
        name.setInput(0, merge)
        display(name)
        sop = solver_sop(f"sop_names_empty_{cls}_solver", geometry=name.path())
        play(sop, 10, lambda s, f: None)
        path = move_path(sop)
        tops = [max(p.position()[1] for p in sop.geometry(0).points() if (p.position()[0] > 1.5) == side)
                for side in (False, True)]
        ok = path == 1 and max(tops) < 5.4 and abs(tops[0] - tops[1]) < 1e-4
        results.append(Result("solver_sop_move_pieces_names", Result.PASS if ok else Result.FAIL,
                              f"empty {cls} name: path {path}, top of the named and the unnamed box {tops[0]:.3f} / "
                              f"{tops[1]:.3f} (expected equal, below 5.4: fell)"))
    return results


def test_solver_sop_move_pieces_scale():
    """`box3d_move_pieces` against Transform Pieces with a `scale` on the simulation points: two pieces whose points keep
    their pivot, orient and P while only the scale changes (uniform, stretched, one piece alone), then a negative and a
    zero scale, which it must leave to its fallback input (path 0), and a positive one again. Polygons with point or
    vertex normals of length 2, packed pieces, and a constraint network with quaternions. P, v, N, the quaternions and
    the packed transforms must differ by under 1e-5."""
    results = []
    steps = (((1, 1, 1), (1, 1, 1), 1), ((2, 2, 2), (1, 1, 1), 1), ((2, 0.5, 3), (1, 1, 1), 1),
             ((2, 0.5, 3), (0.4, 1.5, 0.7), 1), ((-1, 1, 1), (1, 1, 1), 0), ((1, 1, 1), (0, 1, 2), 0),
             ((0.5, 2, 1.5), (3, 3, 3), 1), ((1, 1, 1), (1, 1, 1), 1))
    boxes = [{"size": (1, 1, 1), "center": (3 * i, 2, 0), "rotate": (25, 10, 35)} for i in range(2)]
    for label in ("point normals", "vertex normals", "packed", "constraints"):
        path, names = packed_boxes(f"sop_scale_{label.replace(' ', '_')}", boxes)
        geo = hou.node(path).parent()
        pieces = hou.node(path)
        if label.endswith("normals"):
            unpack = create(geo, "unpack", "scale_unpack")
            set_parm(unpack, ["transfer_attributes"], "name")
            unpack.setInput(0, pieces)
            pieces = unpack
            cls = label.split()[0]
            normals = create(geo, "attribwrangle", "scale_normals")
            set_parm(normals, ["class"], cls)
            set_parm(normals, ["snippet"], "v@N = 2 * prim_normal(0, @primnum, 0.5, 0.5);" if cls == "vertex" else
                     "v@N = 2 * normalize(@P - {1.5, 2.1, 0.2});")
            normals.setInput(0, pieces)
            pieces = normals
        elif label == "constraints":
            lines = constraint_lines("sop_scale_network",[(names[0], (0.5, 2.5, 0), names[1], (2.5, 1.5, 0.3), "Distance")])
            merge = create(geo, "object_merge", "network")
            set_parm(merge, ["objpath1"], lines)
            quats = create(geo, "attribwrangle", "scale_quaternions")
            set_parm(quats, ["snippet"], 'p@local_orient = normalize(set(0.1, 0.2 + @ptnum, 0.3, 0.9));\n'
                                         'setattribtypeinfo(0, "point", "local_orient", "quaternion");')
            quats.setInput(0, merge)
            pieces = quats
        points = create(geo, "pointgenerate", "scale_points")
        set_parm(points, ["npts"], len(names))
        template = create(geo, "attribwrangle", "scale_template")
        template.setInput(0, points)
        mover = create(geo, "box3d_move_pieces", "mover")
        reference = create(geo, "xformpieces", "reference")
        reference.setInput(0, pieces)
        reference.setInput(1, template)
        for index, node in enumerate((pieces, template)):
            mover.setInput(index, node)
        mover.setInput(3, reference)
        set_parm(mover, ["constraints"], int(label == "constraints"))
        got = []
        for step, (first, second, want_path) in enumerate(steps):
            snippet = []
            for i, (name, scale) in enumerate(zip(names, (first, second))):
                snippet.append(f'if (@ptnum == {i}) {{ s@name = "{name}";\nv@pivot = {{{3 * i}, 2, 0}};\n'
                               f'v@P = {{{3 * i + 1}, 5, 2}};\np@orient = normalize({{0.3, -0.2, {0.5 + i}, 0.7}});\n'
                               f'v@w = {{1, 2, 3}};\nv@v = {{4, 5, 6}};\nv@scale = {{{", ".join(map(str, scale))}}}; }}')
            set_parm(template, ["snippet"], "\n".join(snippet))
            a, b = reference.geometry(), mover.geometry()
            worst = {}
            for name, kind in (("P", "point"), ("v", "point"), ("N", "point"), ("local_orient", "point"), ("N", "vertex")):
                find, values = f"find{kind.title()}Attrib", f"{kind}FloatAttribValues"
                if getattr(a, find)(name) is not None and getattr(b, find)(name) is not None:
                    pairs = zip(getattr(a, values)(name), getattr(b, values)(name))
                    worst[f"{kind} {name}"] = max(abs(x - y) for x, y in pairs)
            if label == "packed":
                worst["transform"] = max(abs(x - y) for p, q in zip(a.prims(), b.prims())
                                         for x, y in zip(p.intrinsicValue("transform"), q.intrinsicValue("transform")))
            got.append((step, move_path(geo, "mover"), want_path, worst))
        wanted = {"point normals": {"point P", "point v", "point N"}, "vertex normals": {"point P", "point v", "vertex N"},
                  "packed": {"point P", "point v", "transform"},
                  "constraints": {"point P", "point v", "point local_orient"}}[label]
        bad = [(step, path_taken, want, worst) for step, path_taken, want, worst in got
               if path_taken != want or not wanted <= set(worst) or max(worst.values()) > 1e-5]
        largest = max(v for _, _, _, worst in got for v in worst.values())
        results.append(Result("solver_sop_move_pieces_scale", Result.PASS if not bad else Result.FAIL,
                              f"{label}: paths {[g[1] for g in got]} (expected {[g[2] for g in got]}), largest difference "
                              f"from Transform Pieces {largest:.1e}" + (f"; PROBLEMS: {bad}" if bad else "")))
    return results


TESTS = {
    "solver_sop_fast_transform": test_solver_sop_fast_transform,
    "solver_sop_fast_constraints": test_solver_sop_fast_constraints,
    "solver_sop_move_pieces_kept": test_solver_sop_move_pieces_kept,
    "solver_sop_move_pieces_names": test_solver_sop_move_pieces_names,
    "solver_sop_move_pieces_scale": test_solver_sop_move_pieces_scale,
}
