"""A packed body's pieces with their own surface and collision filter (primitive attributes inside the packed geometry
under the body's names), on moving pieces and on a static mesh, and their density scale through a shape rebuild; bodies
that lose their shapes and get them back."""

from b3dtest import (
    Result,
    box3d_solver,
    create,
    display,
    finish,
    merge,
    new_dopnet,
    new_geo,
    node_messages,
    packed_boxes,
    packed_positions,
    point_attributes,
    rbd_object,
    set_parm,
    step,
)
from checks_sop_common import configured_boxes, edit_each_step, solver_net, sop_glue

_QUADS = (0, 2, 3, 1, 4, 5, 7, 6, 0, 1, 5, 4, 2, 6, 7, 3, 0, 4, 6, 2, 1, 3, 7, 5)


def _cubes_vex(cubes):
    """VEX for a detail wrangle: cubes as (name, centre, half size, {primitive attribute: value}). Every cube must give
    a value for every attribute any cube has: an attribute is on every primitive once it exists."""
    lines = []
    names = []
    for _, _, _, attrs in cubes:
        for a, v in attrs.items():
            if a not in names:
                names.append(a)
                default = "0.0" if isinstance(v, float) else "0"
                lines.append(f'addprimattrib(0, "{a}", {default});')
    lines.append('addprimattrib(0, "name", "");')
    for i, (name, c, h, attrs) in enumerate(cubes):
        lines.append(f"int pts{i}[];")
        for k in range(8):
            p = (c[0] + (h if k & 1 else -h), c[1] + (h if k & 2 else -h), c[2] + (h if k & 4 else -h))
            lines.append(f"push(pts{i}, addpoint(0, set({p[0]!r}, {p[1]!r}, {p[2]!r})));")
        for q in range(6):
            idx = ", ".join(f"pts{i}[{_QUADS[4 * q + j]}]" for j in range(4))
            lines.append(f"{{ int f = addprim(0, \"poly\", array({idx}));\nsetprimattrib(0, \"name\", f, \"{name}\");")
            for a in names:
                lines.append(f'  setprimattrib(0, "{a}", f, {attrs[a]!r});')
            lines.append("}")
    return "\n".join(lines)


def _body(geo, label, cubes, point_vex):
    """One packed primitive holding `cubes` (_cubes_vex) as named pieces of a concave body; point_vex sets its point
    (P and the rest). Returns the SOP."""
    build = create(geo, "attribwrangle", label + "_pieces")
    set_parm(build, ["class"], 0)
    set_parm(build, ["snippet"], _cubes_vex(cubes))
    pack = create(geo, "pack", label + "_pack")
    pack.setInput(0, build)
    body = create(geo, "attribwrangle", label + "_body")
    body.setInput(0, pack)
    set_parm(body, ["snippet"], f's@name = "{label}"; s@bullet_georep = "concave"; ' + point_vex)
    return body


def _slide(tag, copies=1, runs=1):
    """How far a cube sliding at 3 m/s along x on the ground travels in 48 frames, for a cube with no piece attributes
    ("plain") and one whose piece has friction 0 ("slick"), both with the point friction RBD Packed Object writes (1).
    copies: the slick cube's packed geometry copied onto that many points (instances of one source). runs: the scene
    simulated that many times in fresh solver nodes; later runs find the source's summary and hulls already cached, so
    they build the pieces without reading the geometry. {(run, point name): distance}, and the solver's messages."""
    geo = new_geo(tag + "_geo")
    plain = _body(geo, "plain", [("cube", (0.0, 0.0, 0.0), 0.2, {})], "@P = {0, 0.21, -2};\nv@v = {3, 0, 0};")
    slick = _body(geo, "slick", [("cube", (0.0, 0.0, 0.0), 0.2, {"friction": 0.0})],
                  "@P = {0, 0.21, 0};\nv@v = {3, 0, 0};")
    last = slick
    if copies > 1:
        spots = create(geo, "attribwrangle", "spots")
        set_parm(spots, ["class"], 0)
        set_parm(spots, ["snippet"], "\n".join(f"addpoint(0, set(0, 0.21, {2 * k}));" for k in range(copies)))
        copy = create(geo, "copytopoints::2.0", "instances")
        copy.setInput(0, slick)
        copy.setInput(1, spots)
        names = create(geo, "attribwrangle", "instance_names")
        names.setInput(0, copy)
        set_parm(names, ["snippet"], 's@name = sprintf("slick%d", @ptnum);\nv@v = {3, 0, 0};')
        last = names
    both = merge(geo, [plain, last], "bodies")
    display(both)
    out, messages = {}, []
    for run in range(runs):
        dop = solver_net(f"{tag}_{run}", both.path(), ground={})
        solver = dop.node("box3d_solver")
        track = step(dop, 48, lambda sim, f: packed_positions(sim, "pieces") if f in (1, 48) else None)
        start, end = track[1] or {}, track[48] or {}
        for name, p in end.items():
            if name in start:
                out[(run, name)] = p[0] - start[name][0]
        messages += node_messages(solver)
    return out, messages


def test_piece_friction():
    """A piece's own friction replaces its point's: of two cubes sliding at 3 m/s with point friction 1, the one whose
    piece has friction 0 keeps sliding (over 4 m in 2 s) and the plain one stops within 1 m."""
    moved, messages = _slide("piece_friction")
    plain, slick = moved.get((0, "plain")), moved.get((0, "slick"))
    ok = plain is not None and slick is not None and plain < 1.0 and slick > 4.0
    return [Result("piece_friction", Result.PASS if ok else Result.FAIL,
                   f"plain cube moved {plain}, slick piece {slick} (expected under 1 and over 4)"
                   + (f"; messages: {messages}" if messages else ""))]


def test_piece_settings_instances():
    """Instances of one source keep their pieces' settings, and so does a later simulation that builds the pieces from
    the source's cached summary without reading the geometry: three copies of the slick cube all slide, in both runs."""
    moved, messages = _slide("piece_instances", copies=3, runs=2)
    slick = {k: v for k, v in moved.items() if k[1].startswith("slick")}
    ok = len(slick) == 6 and all(v > 4.0 for v in slick.values())
    rows = [f"run {r} {n}: {v:.2f}" for (r, n), v in sorted(slick.items())]
    return [Result("piece_settings_instances", Result.PASS if ok else Result.FAIL,
                   "slick copies moved " + ", ".join(rows) + " (expected 6, each over 4)"
                   + (f"; messages: {messages}" if messages else ""))]


def test_piece_filters():
    """A piece's own collision mask: a body of two cubes 1 apart, one above the other, falls onto a static bar of
    category 2. When the lower cube's mask leaves out category 2 it passes through the bar and the upper one comes to
    rest on it, so the body rests 1 lower than a body whose pieces both collide."""
    tag = "piece_filters"
    geo = new_geo(tag + "_geo")
    bodies = []
    for label, x, lower_mask in (("ghost", 0.0, -3), ("solid", 1.0, -1)):
        cubes = [("lower", (0.0, 0.0, 0.0), 0.2, {"collision_maskbits": lower_mask}),
                 ("upper", (0.0, 1.0, 0.0), 0.2, {"collision_maskbits": -1})]
        bodies.append(_body(geo, label, cubes, f"@P = {{{x}, 3.0, 0}};"))
    both = merge(geo, bodies, "bodies")
    display(both)
    bar_path, _ = packed_boxes(tag + "_bar", [{"size": (4.0, 0.1, 2.0), "center": (0.5, 2.0, 0.0),
                                               "attrs": {"active": 0, "collision_categorybits": 2}}])
    dop = solver_net(tag, both.path(), collision=bar_path)
    end = step(dop, 72, lambda sim, f: packed_positions(sim, "pieces") if f == 72 else None)[72] or {}
    ghost, solid = end.get("ghost"), end.get("solid")
    drop = (solid[1] - ghost[1]) if ghost and solid else float("nan")
    ok = abs(drop - 1.0) < 0.1 and solid is not None and solid[1] > 2.0
    return [Result("piece_filters", Result.PASS if ok else Result.FAIL,
                   f"solid body at y {solid[1] if solid else None}, ghost {ghost[1] if ghost else None}: "
                   f"{drop:.3f} lower (expected 1.0)")]


def test_piece_density_rebuild():
    """A rebuild takes a piece's new density scale: a cube with no gravity whose piece's densityscale goes from 1 to 3
    at frame 10 (its packed geometry swapped for one with the new scale, bullet_autofit_valid 0) is pushed by a force
    of 192 N for frames 12 to 19. At 192 kg it reaches 1/3 m/s; if the rebuild were skipped (the shapes are otherwise
    identical) its shape would keep the old scale and it would reach 1 m/s at 64 kg."""
    tag = "piece_density_rebuild"
    geo = new_geo(tag + "_geo")
    light = _body(geo, "light", [("cube", (0.0, 0.0, 0.0), 0.2, {"densityscale": 1.0})], "@P = {0, 2, 0};")
    heavy = _body(geo, "heavy", [("cube", (0.0, 0.0, 0.0), 0.2, {"densityscale": 3.0})], "@P = {0, 2, 0};")
    display(light)
    dop = solver_net(tag, light.path(), gravity=(0.0, 0.0, 0.0), data={"computemass": 1, "density": 1000.0})
    # At frame 10 the SOP Solver puts the heavy source's packed primitive in place of the light one, keeping the
    # point's attributes, and asks for a rebuild once; from frame 12 to 19 it pushes.
    swap = edit_each_step(dop, "v@force = (@Frame >= 12 && @Frame < 20) ? {192, 0, 0} : {0, 0, 0};", name="swap")
    inner = swap.node("edit")
    heavy_in = create(swap, "object_merge", "heavy_source")
    set_parm(heavy_in, ["objpath1"], heavy.path())
    keep = create(swap, "attribcopy", "keep_point")
    keep.setInput(0, heavy_in)
    keep.setInput(1, inner.input(0))
    set_parm(keep, ["attribname"], "*")
    set_parm(keep, ["copyp"], 1)
    flag = create(swap, "attribwrangle", "rebuild_once")
    flag.setInput(0, keep)
    set_parm(flag, ["snippet"], "i@bullet_autofit_valid = 0;")
    pick = create(swap, "switch", "at_frame_10")
    pick.setInput(0, inner.input(0))
    pick.setInput(1, flag)
    pick.parm("input").setExpression("$F == 10")
    inner.setInput(0, pick)
    track = step(dop, 22, lambda sim, f: point_attributes(sim, "pieces", None, ["v", "mass"]) if f == 22 else None)
    last = track[22] or {}
    v, mass = last.get("v"), last.get("mass")
    speed = v[0] if v else float("nan")
    ok = abs(speed - 1.0 / 3.0) < 0.02
    return [Result("piece_density_rebuild", Result.PASS if ok else Result.FAIL,
                   f"speed {speed:.3f} m/s after the push (expected 0.333 at 192 kg, 1.0 at 64), mass written {mass}")]


def _mesh_materials_run(fragments):
    """piece_mesh_materials' scene, the floor packed whole (fragments False) or by a `body` attribute into a packed
    fragment, its pieces still named inside. (text, ok)."""
    tag = "piece_mesh_materials_" + ("fragment" if fragments else "packed")
    geo = new_geo(tag + "_geo")
    grid = create(geo, "grid", "strips")
    set_parm(grid, ["size"], (12.0, 6.0))
    set_parm(grid, ["rows"], 4)
    set_parm(grid, ["cols"], 2)
    pieces = create(geo, "attribwrangle", "strip_settings")
    pieces.setInput(0, grid)
    set_parm(pieces, ["class"], 1)
    set_parm(pieces, ["snippet"], """
s@body = "floor";
s@name = @P.z < -1 ? "slick" : (@P.z > 1 ? "hole" : "grip");
f@friction = s@name == "slick" ? 0.0 : 1.0;
i@collision_categorybits = s@name == "hole" ? 2 : -1;
""")
    pack = create(geo, "pack", "floor_pack")
    pack.setInput(0, pieces)
    if fragments:
        set_parm(pack, ["packbyname"], 1)
        set_parm(pack, ["nameattribute"], "body")
    floor = create(geo, "attribwrangle", "floor_point")
    floor.setInput(0, pack)
    set_parm(floor, ["snippet"], 's@name = "floor";\ns@bullet_georep = "concave";\ni@active = 0;')
    display(floor)
    kinds = {p.type().name() for p in floor.geometry().prims()}
    cubes_path, names = configured_boxes(tag + "_cubes", [
        {"size": (0.5, 0.5, 0.5), "center": (-4.0, 0.25, -2.0), "attrs": {"v": (3.0, 0.0, 0.0), "collision_maskbits": -1}},
        {"size": (0.5, 0.5, 0.5), "center": (-4.0, 0.25, 0.0), "attrs": {"v": (3.0, 0.0, 0.0), "collision_maskbits": -1}},
        {"size": (0.5, 0.5, 0.5), "center": (0.0, 1.0, 2.0), "attrs": {"collision_maskbits": -3}},
        {"size": (0.5, 0.5, 0.5), "center": (2.0, 1.0, 0.0), "attrs": {"collision_maskbits": -3}}])
    dop = solver_net(tag, cubes_path, collision=floor.path())
    solver = dop.node("box3d_solver")
    track = step(dop, 48, lambda sim, f: packed_positions(sim, "pieces") if f in (1, 48) else None)
    start, end = track[1] or {}, track[48] or {}
    got = [end.get(n) for n in names]
    label = f"{'fragment' if fragments else 'packed geometry'} ({', '.join(sorted(kinds))})"
    if not all(g is not None for g in got):
        return f"{label}: cubes missing: {end}", False
    slid = got[0][0] - start[names[0]][0]
    held = got[1][0] - start[names[1]][0]
    ok = slid > 4.0 and held < 1.0 and got[2][1] < -1.0 and abs(got[3][1] - 0.25) < 0.05
    messages = node_messages(solver)
    return (f"{label}: on slick moved {slid:.2f}, on grip {held:.2f} (expected over 4, under 1); masked cube over hole "
            f"at y {got[2][1]:.2f} (expected below -1), over grip {got[3][1]:.3f} (expected 0.25)"
            + (f"; messages: {messages}" if messages else "")), ok


def test_piece_mesh_materials():
    """A static concave body (one triangle mesh) whose pieces have their own friction and filter: a grid of three strips
    along x, "slick" (friction 0), "grip" (1) and "hole" (collision category 2). Cubes sliding at 3 m/s along x: the one
    on slick keeps going, the one on grip stops. A cube whose mask leaves out category 2 falls through hole and lands on
    grip, so the mesh is split by filter while slick and grip share one mesh with a material per triangle. Packed whole
    and as a packed fragment (Pack by another attribute), whose primitives' names are still the pieces."""
    rows, ok = [], True
    for fragments in (False, True):
        text, good = _mesh_materials_run(fragments)
        rows.append(text)
        ok = ok and good
    return [Result("piece_mesh_materials", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def test_shapeless_pieces():
    """Moving pieces whose shapes go (`bullet_georep` "none" for frames 10 to 19) and come back are static meanwhile, with
    `v` and `w` zeroed, and start from rest, as in Bullet. No gravity, v 1 along x. Alone: given the same shape, another
    one, never one, and a `v` of 2 up on the frame the shape comes back, which it takes. Three pieces in a row glued
    together, the first or the first and last without a shape: the whole row stops, and stays at rest and straight. Glue
    as One Body off and on."""
    tag = "shapeless_pieces"
    results = []
    alone = {"same": ("convexhull", 0.0), "other": ("sphere", 0.0), "never": ("none", 0.0), "pushed": ("convexhull", 2.0)}
    vex = 'if (@name == "%s" && @Frame >= 10 && @Frame <= 20) {{ i@bullet_autofit_valid = 0; {} }}'
    shape = 's@bullet_georep = @Frame < 20 ? "none" : "%s";'
    attrs = {"bullet_georep": "convexhull", "active": 1, "v": (1.0, 0.0, 0.0)}
    for compound in (0, 1):
        pieces = [{"size": (1, 1, 1), "center": (0, 0, 4 * i + 4), "attrs": attrs} for i in range(len(alone))]
        pieces += [{"size": (1, 1, 1), "center": (x, 0, -4 * row), "attrs": attrs} for row in (0, 1) for x in range(3)]
        n = len(alone)
        lines = [(n + 3 * row + x, (x + 0.5, 0, -4 * row), n + 3 * row + x + 1, (x + 0.5, 0, -4 * row))
                 for row in (0, 1) for x in (0, 1)]
        net, names = sop_glue(f"{tag}_{compound}", pieces, lines, -1.0,
                              parms={"gluecompound": compound, "gravity": (0.0, 0.0, 0.0)})
        edits = [vex.format(shape % back + (" if (@Frame == 20) v@v = {0, 2, 0};" if up else "")) % name
                 for name, (back, up) in zip(names, alone.values())]
        edits += [vex.format(shape % "convexhull") % names[i] for i in (n, n + 3, n + 5)]
        edit_each_step(net, "\n".join(edits))
        track = step(net, 30, lambda sim, f: {p: point_attributes(sim, "pieces", p, ["P", "v", "w"]) for p in names}
                     if f in (1, 9, 15, 30) else None)
        # Everything moves 8 steps before the gap; only the pushed piece moves after it, 11 steps.
        groups = [(case, [i], up) for i, (case, (_, up)) in enumerate(alone.items())]
        groups += [("glued, end", [n, n + 1, n + 2], 0.0), ("glued, both ends", [n + 3, n + 4, n + 5], 0.0)]
        for case, members, up in groups:
            off = max(abs(track[30][names[i]]["P"][k] - track[1][names[i]]["P"][k] - want) for i in members
                      for k, want in enumerate((8 / 24.0, up * 11 / 24.0, 0.0)))
            gap = max(abs(c) for i in members for a in ("v", "w") for c in track[15][names[i]][a])
            end = [track[30][names[i]] for i in members]
            speed = max(abs(c - want) for e in end for a, goal in (("v", (0.0, up, 0.0)), ("w", (0.0, 0.0, 0.0)))
                        for c, want in zip(e[a], goal))
            ok = off < 0.01 and gap < 0.01 and speed < 0.01
            results.append(Result(tag, Result.PASS if ok else Result.FAIL,
                                  f"Glue as One Body {compound}, {case}: {off:.3f} from where it should end, v / w off by "
                                  f"{gap:.3f} in the gap and {speed:.3f} at the end (expected 0)"))
    return results


def test_shapeless_object():
    """An RBD Object whose geometry is empty for frames 10 to 19 is held still and then carries on at its speed (v 1
    along x, no gravity), as in Bullet."""
    moved = {}
    for kind in ("box3d", "bullet"):
        tag = f"shapeless_object_{kind}"
        geo = new_geo(tag)
        box = create(geo, "box")
        empty = create(geo, "switch")
        empty.setInput(0, box)
        empty.setInput(1, create(geo, "add"))
        empty.parm("input").setExpression("$F >= 10 && $F < 20")
        display(empty)
        dop = new_dopnet(tag + "_dop")
        obj = rbd_object(dop, "obj", empty.path(), vel=(1, 0, 0))
        set_parm(obj, ["animategeo"], 1)
        if kind == "box3d":
            finish(dop, box3d_solver(dop, obj, gravity=(0, 0, 0)))
        else:
            solver = create(dop, "bulletrbdsolver", "bullet_solver")
            solver.setInput(0, obj)
            finish(dop, solver)
        x = step(dop, 30, lambda sim, f: sim.findObject("obj").findSubData("Position").options().field("t")[0])
        moved[kind] = (x[19] - x[1], x[30] - x[1])
    want = (8 / 24.0, 19 / 24.0)
    ok = all(abs(a - b) < 0.01 for got in moved.values() for a, b in zip(got, want))
    return [Result("shapeless_object", Result.PASS if ok else Result.FAIL,
                   "; ".join(f"{k}: moved {a:.3f} by frame 19, {b:.3f} by 30" for k, (a, b) in moved.items())
                   + f" (expected {want[0]:.3f}, {want[1]:.3f})")]


TESTS = {
    "piece_friction": test_piece_friction,
    "piece_settings_instances": test_piece_settings_instances,
    "piece_filters": test_piece_filters,
    "piece_density_rebuild": test_piece_density_rebuild,
    "piece_mesh_materials": test_piece_mesh_materials,
    "shapeless_pieces": test_shapeless_pieces,
    "shapeless_object": test_shapeless_object,
}
