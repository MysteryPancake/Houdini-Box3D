"""Objects and forces acting on the solver's bodies from outside it: affector relationships, objects solved by another
solver, and point affectors."""

import hou
from b3dtest import (box3d_packed_object, box3d_solver, box_sop, bullet_solver, close, create, display, finish, GROUND,
                     merge, new_dopnet, new_geo, node_messages, packed_boxes, packed_object, packed_positions,
                     plain_points, rbd_object, Result, set_expression, set_menu_token, set_parm, SetupError, step)


def test_other_solver():
    """Objects solved by RBD Bullet Solver beside a Box3D Solver's, which sees them only as affectors: they are static
    polygon colliders for Box3D, one-way, and packed ones have no usable collision geometry. (1) A packed Bullet box
    dropped onto a Box3D box on a Box3D ground: Bullet does not see the Box3D ground or box, so the box falls
    through both (below y -10 after 3 s), the Box3D box does not move (within 0.05 of its start) and the Box3D Solver
    says that the affector has no usable collision geometry. (2) A polygon box solved by Bullet as an RBD Object, with no
    gravity, moving along x at 4 m/s into the Box3D box: it keeps its speed (the animation, within 0.05 after 3 s) and
    pushes the Box3D box ahead of it, which rests against its front face (1 m ahead of its centre, within 0.1) on the
    ground, with no message."""
    results = []
    path_b, names_b = packed_boxes("other_box3d", [GROUND, {"size": (1, 1, 1), "center": (0, 0.5, 0)}])
    path_a, names_a = packed_boxes("other_bullet", [{"size": (1, 1, 1), "center": (0, 4, 0)}])
    dop = new_dopnet("other_solver")
    b = packed_object(dop, "box3d_obj", path_b)
    a = packed_object(dop, "bullet_obj", path_a)
    b_solver = box3d_solver(dop, b)
    a_chain = bullet_solver(dop, a)
    finish(dop, merge(dop, [a_chain, b_solver], "both"))
    msgs = []

    def sample(sim, f):
        msgs.extend(node_messages(b_solver))
        return packed_positions(sim, "bullet_obj"), packed_positions(sim, "box3d_obj")

    track = step(dop, 72, sample)
    ya = track[72][0][names_a[0]][1]
    pb = track[72][1][names_b[1]]
    warned = any("no usable collision geometry" in m for m in msgs)
    ok = ya < -10.0 and abs(pb[0]) < 0.05 and close(pb[1], 0.5, 0.05) and abs(pb[2]) < 0.05 and warned
    results.append(Result("other_solver", Result.PASS if ok else Result.FAIL,
                          f"packed: Bullet box at y={ya:.2f} (expected below -10: it fell through); Box3D box at "
                          f"({pb[0]:.2f}, {pb[1]:.2f}) (expected its start (0, 0.5)); warned: {warned} (expected True)"))

    path_b, names_b = packed_boxes("other_poly_box3d", [GROUND, {"size": (1, 1, 1), "center": (0, 0.5, 0)}])
    dop = new_dopnet("other_solver_polygon")
    b = packed_object(dop, "box3d_obj", path_b)
    a = rbd_object(dop, "poly_obj", box_sop("other_poly", (-3, 0.5, 0)), vel=(4, 0, 0))
    b_solver = box3d_solver(dop, b)
    a_chain = bullet_solver(dop, a)
    set_parm(a_chain, ["forcey"], 0.0)  # Bullet's gravity off: the box moves along x
    finish(dop, merge(dop, [a_chain, b_solver], "both"))
    msgs = []

    def sample_polygon(sim, f):
        msgs.extend(node_messages(b_solver))
        return (sim.findObject("poly_obj").transform().extractTranslates()[0],
                packed_positions(sim, "box3d_obj")[names_b[1]])

    track = step(dop, 72, sample_polygon)
    x, pb = track[72]
    want = 4.0 * 71 / hou.fps()  # the box's translation on the last frame
    ahead = pb[0] - (-3.0 + want)  # the Box3D box's centre from the polygon box's
    ok = (abs(x - want) < 0.05 and abs(ahead - 1.0) < 0.1 and close(pb[1], 0.5, 0.05) and not msgs)
    results.append(Result("other_solver", Result.PASS if ok else Result.FAIL,
                          f"polygon: Bullet box moved {x:.2f} (expected {want:.2f}); the Box3D box is {ahead:.2f} ahead of "
                          f"its centre (expected 1.0) at y={pb[1]:.3f} (expected 0.5); messages: {sorted(set(msgs)) or 'none'} "
                          f"(expected none)"))
    return results


def affector_scene(kind, tag, rel_type, reverse, mutual):
    """A packed box above a polygon Static Object ground that is not given to the solver: only the relationship
    `rel_type` (a node type) links them, with the box affected by the ground (`reverse`: the other way round) and
    Make Mutual as `mutual`. `kind`: box3d or bullet (with Gravity). Returns (dop, piece name)."""
    path, names = packed_boxes(f"affector_{kind}_{tag}", [{"size": (1, 1, 1), "center": (0, 2, 0)}])
    geo = new_geo(f"affector_ground_{kind}_{tag}")
    slab = create(geo, "box", "ground")
    set_parm(slab, ["size"], (20, 1, 20))
    set_parm(slab, ["t"], (0, -0.5, 0))
    display(slab)
    dop = new_dopnet(f"affector_{kind}_{tag}")
    static = create(dop, "staticobject", "ground")
    set_parm(static, ["soppath"], slab.path())
    if kind == "bullet":
        piece = packed_object(dop, "box", path)
        solver = create(dop, "bulletrbdsolver", "solver")
        solver.setInput(0, piece)
        gravity = create(dop, "gravity", "gravity")
        gravity.setInput(0, solver)
        solved = gravity
    else:
        solved = box3d_solver(dop, box3d_packed_object(dop, "box", path))
    both = merge(dop, [solved, static], "both")
    rel = create(dop, rel_type, "rel")
    rel.setInput(0, both)
    set_parm(rel, ["affected"], "ground" if reverse else "box")
    set_parm(rel, ["affectors"], "box" if reverse else "ground")
    if mutual:
        set_parm(rel, ["makemutual"], 1)
    finish(dop, rel)
    return dop, names[0]


def test_affector_relationships():
    """RBD Bullet Solver and the Box3D Solver import affectors alike: a Static Object that is not given to the solver
    holds a box up only through a Collide Relationship with the box affected by it (or Make Mutual on), and not through
    any other relationship type (Source, Target, Group, Empty, Pump, Sink, Initial Overlap) nor a Collide
    Relationship the other way round: both land on it (y 0.5) or both fall through (below -5), in each case."""
    cases = [("colliderel", False, 0), ("colliderel", True, 0), ("colliderel", True, 1), ("colliderel", False, 1),
             ("sourcerel", False, 0), ("targetrel", False, 0), ("grouprel", False, 0), ("emptyrel", False, 0),
             ("pumprel", False, 0), ("sinkrel", False, 0), ("initialoverlaprel", False, 0), ("sourcerel", False, 1)]
    rows, ok = [], True
    for i, (rel_type, reverse, mutual) in enumerate(cases):
        ends = {}
        for kind in ("box3d", "bullet"):
            dop, name = affector_scene(kind, str(i), rel_type, reverse, mutual)
            y = step(dop, 48, lambda sim, f: (packed_positions(sim, "box") or {}).get(name))[48][1]
            ends[kind] = "lands" if close(y, 0.5, 0.05) else ("falls" if y < -5.0 else f"y {y:.2f}")
        want = "lands" if rel_type == "colliderel" and (not reverse or mutual) else "falls"
        good = ends["box3d"] == ends["bullet"] == want
        ok = ok and good
        rows.append(f"{rel_type}{' reversed' if reverse else ''}{' mutual' if mutual else ''}: Box3D {ends['box3d']}, "
                    f"Bullet {ends['bullet']}")
    return [Result("affector_relationships", Result.PASS if ok else Result.FAIL,
                   "; ".join(rows) + " (expected both to land with a Collide Relationship the box is affected by or "
                   "Make Mutual, else both to fall)")]


def particle_scene(kind, tag, points, gravity, life=100.0, box_y=3.0, wrangle=None):
    """A packed box (`box`, at `box_y`) and a POP object (`particles`) born on the first frame from `points` (a SOP
    path), in a Merge whose default Left Inputs Affect Right Inputs makes the particles affect the box: the box is
    solved by the Box3D Solver (`kind` box3d) or RBD Bullet Solver (with Gravity when `gravity`; the Box3D solver's
    gravity is off otherwise). `wrangle` is VEX for a POP Wrangle after the source. Returns (dop, the box's name)."""
    path, names = packed_boxes(f"particle_box_{kind}_{tag}", [{"size": (1, 1, 1), "center": (0, box_y, 0)}])
    dop = new_dopnet(f"particle_{kind}_{tag}")
    if kind == "bullet":
        solver = create(dop, "bulletrbdsolver", "rbd")
        solver.setInput(0, packed_object(dop, "box", path))
        solved = solver
        if gravity:
            pull = create(dop, "gravity", "gravity")
            pull.setInput(0, solver)
            solved = pull
    else:
        solved = box3d_solver(dop, box3d_packed_object(dop, "box", path), gravity=None if gravity else (0, 0, 0))
    particles = create(dop, "popobject", "particles")
    pop = create(dop, "popsolver", "pop_solver")
    pop.setInput(0, particles)
    source = create(dop, "popsource", "source")
    set_menu_token(source, ["emittype"], "allpoint")
    try:
        set_menu_token(source, ["usecontextgeo"], "none")
    except SetupError:
        pass
    set_parm(source, ["soppath"], points)
    set_parm(source, ["life"], life)
    set_parm(source, ["lifevar"], 0.0)
    set_menu_token(source, ["jitterbirthtime"], "none")
    set_parm(source, ["constantactivate"], 0)
    set_expression(source, ["impulseactiveate"], "$SF == 1")
    set_parm(source, ["inheritattrib"], "v pscale")
    last = source
    if wrangle:
        last = create(dop, "popwrangle", "wrangle")
        last.setInput(0, source)
        set_parm(last, ["snippet"], wrangle)
    pop.setInput(1, last)
    finish(dop, merge(dop, [pop, solved], "both"))
    return dop, names[0]


def test_point_affectors():
    """POP particles, which are points with no primitives, are spheres of radius `pscale` (a piece of 0.005 without
    one; `scale` is ignored) to the Box3D Solver as to RBD Bullet Solver, through the Merge's Collide relationship: a
    box dropped on a layer of them comes to rest where Bullet's does (within 0.02, on a layer with and without `pscale`),
    falls through it once the particles have died (both below y = -5 by frame 72), and a row of them moving at 6 m/s
    pushes a box along x (more than 0.5 by frame 30, in both)."""
    results = []
    layers = (("pscale 0.25", -0.25, 0.25, 0.5), ("pscale 0.5", -0.5, 0.5, 0.5), ("no pscale", -1.0, None, -0.5))
    for label, y, pscale, want in layers:
        ends = {}
        for kind in ("box3d", "bullet"):
            grid = [{"P": (0.3 * i - 1.5, y, 0.3 * j - 1.5), **({"pscale": pscale} if pscale else {})}
                    for i in range(11) for j in range(11)]
            dop, name = particle_scene(kind, f"layer{abs(hash(label)) % 1000}", plain_points(
                f"particle_layer_{kind}_{abs(hash(label)) % 1000}", grid), True)
            ends[kind] = step(dop, 120, lambda sim, f: packed_positions(sim, "box")[name][1] if f == 120 else None)[120]
        ok = close(ends["box3d"], ends["bullet"], 0.02) and close(ends["bullet"], want, 0.02)
        results.append(Result("point_affectors", Result.PASS if ok else Result.FAIL,
                               f"{label}: box rests at y {ends['box3d']:.3f} in Box3D, {ends['bullet']:.3f} in Bullet "
                               f"(expected {want}, within 0.02 of each other)"))
    falls = {}
    for kind in ("box3d", "bullet"):
        grid = [{"P": (0.3 * i - 1.5, -0.25, 0.3 * j - 1.5), "pscale": 0.25} for i in range(11) for j in range(11)]
        dop, name = particle_scene(kind, "dies", plain_points(f"particle_dies_{kind}", grid), True, life=1.0)
        falls[kind] = step(dop, 72, lambda sim, f: packed_positions(sim, "box")[name][1])
    held = all(falls[k][18] > 0.0 for k in falls)
    gone = all(falls[k][72] < -5.0 for k in falls)
    results.append(Result("point_affectors", Result.PASS if held and gone else Result.FAIL,
                          f"particles that live 1 s: box y on frame 18 Box3D {falls['box3d'][18]:.2f}, Bullet "
                          f"{falls['bullet'][18]:.2f} (expected above 0, held up); on frame 72 Box3D "
                          f"{falls['box3d'][72]:.1f}, Bullet {falls['bullet'][72]:.1f} (expected below -5: they died)"))
    pushed = {}
    for kind in ("box3d", "bullet"):
        row = [{"P": (-3, 0.1 * i - 0.3, 0.0), "v": (6.0, 0.0, 0.0), "pscale": 0.1} for i in range(7)]
        dop, name = particle_scene(kind, "push", plain_points(f"particle_push_{kind}", row), False, box_y=0.0)
        pushed[kind] = step(dop, 30, lambda sim, f: packed_positions(sim, "box")[name][0] if f == 30 else None)[30]
    ok = all(v > 0.5 for v in pushed.values())
    results.append(Result("point_affectors", Result.PASS if ok else Result.FAIL,
                          f"particles moving at 6 m/s: box x after 30 frames Box3D {pushed['box3d']:.2f}, Bullet "
                          f"{pushed['bullet']:.2f} (expected more than 0.5 in both: Box3D's moving spheres carry it at "
                          f"their speed, Bullet's end slower)"))
    # Still until frame 24, then moving: the particles change from static to kinematic bodies and carry the box
    row = [{"P": (-1.5, 0.1 * i - 0.3, 0.0), "pscale": 0.1} for i in range(7)]
    dop, name = particle_scene("box3d", "starts", plain_points("particle_starts_box3d", row), False, box_y=0.0,
                               wrangle="if (@Frame >= 25) v@v = {6, 0, 0};")
    xs = step(dop, 48, lambda sim, f: packed_positions(sim, "box")[name][0])
    ok = abs(xs[20]) < 0.01 and xs[48] > 0.5
    results.append(Result("point_affectors", Result.PASS if ok else Result.FAIL,
                          f"particles still until frame 24, then 6 m/s: box x {xs[20]:.3f} on frame 20 (expected 0), "
                          f"{xs[48]:.2f} on frame 48 (expected more than 0.5)"))
    return results


TESTS = {
    "other_solver": test_other_solver,
    "affector_relationships": test_affector_relationships,
    "point_affectors": test_point_affectors,
}
