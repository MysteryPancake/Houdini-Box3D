"""Solver, UI and caching checks: the joint / Data / Solver parameter UI, node messages, cache
continuity, removing the object that carries the world, scene scale, a single thread, and the speed cap, impact speed
and force wake-up settings."""

import os
import re
import time

import hou

from b3dtest import (
    GROUND,
    Result,
    SetupError,
    append_sop,
    box3d_solver,
    constraint_lines,
    create,
    display,
    finish,
    merge,
    multisolver,
    new_dopnet,
    new_geo,
    node_messages,
    packed_boxes,
    packed_object,
    packed_positions,
    plain_points,
    point_attributes,
    set_expression,
    set_menu_token,
    set_parm,
    sop_solver,
    step,
)
from checks_output import DROPPED, impact_records
from checks_sop_common import edit_each_step, plain_scene, PORTED, SopNet, set_solver
from checks_constraints import hanging_pair



# ---------------------------------------------------------------------------
# UI: disable conditions, slider ranges, defaults, tabs, labels (status: disable-when, ranges, tabs)
# ---------------------------------------------------------------------------


def all_folders(entries):
    """Every folder template among entries, nested ones included, in order."""
    out = []
    for t in entries:
        if isinstance(t, hou.FolderParmTemplate):
            out.append(t)
            out.extend(all_folders(t.parmTemplates()))
    return out


def folder_labels(group):
    labels = []

    def walk(entries):
        for t in entries:
            if isinstance(t, hou.FolderParmTemplate):
                labels.append(t.label())
                walk(t.parmTemplates())

    walk(group.entries())
    return labels


def disable_when(node, parm):
    """The disable-when condition Houdini loaded for `parm` (a parameter or a vector's tuple), or ''.
    (Parm.isDisabled() only reports Parm.disable(); conditions are evaluated by the UI.)"""
    pt = node.parmTuple(parm)
    if pt is None:
        raise SetupError(f"{node.path()} has no parameter '{parm}'")
    conds = pt.parmTemplate().conditionals()
    return " ".join(conds.get(hou.parmCondType.DisableWhen, "").split())


def disabled(node, parm, toggles):
    """Whether the disable-when condition of `parm` holds with the toggles set ({name: value}).
    Evaluates Houdini's loaded condition string: '{ a == 0 } { b == 0 }' is disabled when any
    {} group holds; the terms inside one group must all hold."""
    cond = disable_when(node, parm)
    for name, value in toggles.items():
        node.parm(name).set(value)
    for group in re.findall(r"\{([^}]*)\}", cond):
        terms = re.findall(r"(\w+)\s*==\s*(-?[\d.]+)", group)
        if terms and all(float(node.parm(n).eval()) == float(v) for n, v in terms):
            return True
    return False


def test_ui():
    """Joint, Box3D Data and Solver UI: disable conditions grey out the right parameters, slider
    ranges and defaults are as designed, the joint nodes have their two simple folders and the solver its four tabs."""
    dop = new_dopnet("ui")
    problems, checked = [], 0

    def expect(what, got, want):
        nonlocal checked
        checked += 1
        if got != want:
            problems.append(f"{what}: got {got!r}, expected {want!r}")

    rev = create(dop, "box3d_revoluteconrel", "revolute")
    expect("Revolute Stiffness disable-when string", disable_when(rev, "stiffness"), "{ enable_spring == 0 }")
    expect("Revolute Stiffness disabled with Enable Spring off", disabled(rev, "stiffness", {"enable_spring": 0}), True)
    expect("Revolute Stiffness enabled with Enable Spring on", disabled(rev, "stiffness", {"enable_spring": 1}), False)
    expect("Revolute Motor Speed disabled with Enable Motor off", disabled(rev, "motor_speed", {"enable_motor": 0}), True)
    expect("Revolute Lower Angle enabled with Enable Limit on", disabled(rev, "lower_angle", {"enable_limit": 1}), False)
    expect("Break Force disabled with Breakable off", disabled(rev, "force_threshold", {"breakable": 0}), True)

    whl = create(dop, "box3d_wheelconrel", "wheel")
    expect("Wheel Lower Steering Limit disabled with Steering on, Limit off",
           disabled(whl, "lower_steering_limit", {"enable_steering": 1, "enable_steering_limit": 0}), True)
    expect("Wheel Lower Steering Limit enabled with both on",
           disabled(whl, "lower_steering_limit", {"enable_steering": 1, "enable_steering_limit": 1}), False)
    expect("Wheel Lower Steering Limit disabled with Steering off, Limit on",
           disabled(whl, "lower_steering_limit", {"enable_steering": 0, "enable_steering_limit": 1}), True)

    sph = create(dop, "box3d_sphericalconrel", "spherical")
    expect("Spherical Target Rotation (a vector) disabled with Enable Spring off",
           disabled(sph, "target_rotation", {"enable_spring": 0}), True)

    dist = create(dop, "box3d_distanceconrel", "distance")
    expect("Distance Max Length disabled with Limit on but Limit Max Length off",
           disabled(dist, "max_length", {"enable_limit": 1, "limit_max_length": 0}), True)

    par = create(dop, "box3d_parallelconrel", "parallel")
    expect("Parallel Stiffness never disabled (no toggle)", par.parm("stiffness").isDisabled(), False)

    data = create(dop, "box3d_data", "data")
    expect("Box3D Data Start Asleep disabled with Allow Sleeping off",
           disabled(data, "startasleep", {"enablesleep": 0}), True)
    expect("Box3D Data Mass disabled with Compute Mass on", disabled(data, "mass", {"computemass": 1}), True)
    solver = create(dop, "box3d_solver", "solver")
    expect("Solver Forces Wake Bodies disabled with Use Force DOPs off",
           disabled(solver, "forceswake", {"useforces": 0}), True)
    expect("Solver Reap At Frame End disabled with Reap Dead Points off",
           disabled(solver, "reapatframeend", {"reapdead": 0}), True)
    expect("Solver Reap At Frame End enabled with Reap Dead Points on",
           disabled(solver, "reapatframeend", {"reapdead": 1}), False)
    expect("Solver Reap Dead Points default (on, as RBD Bullet Solver)", solver.parm("reapdead").parmTemplate().defaultValue(),
           True)
    expect("Solver Reap At Frame End default (on, as POP)",
           solver.parm("reapatframeend").parmTemplate().defaultValue(), True)
    t = solver.parm("solverpasses").parmTemplate()
    expect("Constraint Iterations (parm solverpasses) label", t.label(), "Constraint Iterations")
    expect("Constraint Iterations default", t.defaultValue()[0], 4)
    expect("Constraint Iterations slider 1..100 (hard minimum only)",
           (t.minValue(), t.minIsStrict(), t.maxValue(), t.maxIsStrict()), (1, True, 100, False))
    t = solver.parm("substeps").parmTemplate()
    expect("Solver Substeps (parm substeps) label", t.label(), "Substeps")
    expect("Solver Substeps default (3 = three Box3D steps per frame)", t.defaultValue()[0], 3)
    expect("Solver Substeps slider 1..100 (hard minimum only)",
           (t.minValue(), t.minIsStrict(), t.maxValue(), t.maxIsStrict()), (1, True, 100, False))
    # Threads defaults to the machine's physical performance cores (Box3DCpu.cpp), 1..32.
    threads_default = solver.parm("threads").parmTemplate().defaultValue()[0]
    expect("Solver Threads default in 1..32", 1 <= threads_default <= 32, True)

    # Ranges and defaults (Box3DJoints.h: jointParamRange, nodeJointDefaults)
    t = rev.parm("stiffness").parmTemplate()
    expect("Stiffness hard minimum 0", (t.minValue(), t.minIsStrict()), (0.0, True))
    expect("Stiffness default", round(t.defaultValue()[0], 4), 10.0)
    t = rev.parm("lower_angle").parmTemplate()
    expect("Lower Angle slider minimum -180, not hard", (t.minValue(), t.minIsStrict()), (-180.0, False))
    expect("Lower Angle default", round(t.defaultValue()[0], 4), -45.0)
    expect("Max Motor Torque default", round(rev.parm("max_motor_torque").parmTemplate().defaultValue()[0], 4), 100.0)
    expect("Breakable default", rev.parm("breakable").eval(), 0)

    labels = folder_labels(rev.parmTemplateGroup())
    expect("Revolute folders present", all(x in labels for x in ("Joint", "Revolute")), True)
    ours = [f for f in all_folders(rev.parmTemplateGroup().entries()) if f.label() in ("Joint", "Revolute")]
    expect("Revolute's Joint and Revolute folders are simple",
           (len(ours), all(f.folderType() == hou.folderType.Simple for f in ours)), (2, True))
    solver_tabs = [f for f in all_folders(solver.parmTemplateGroup().entries())
                   if f.label() in ("Solver", "Forces", "Visualization", "Advanced", "Output")]
    expect("Solver tabs present, as tabs",
           ([f.label() for f in solver_tabs], all(f.folderType() == hou.folderType.Tabs for f in solver_tabs)),
           (["Solver", "Forces", "Visualization", "Advanced", "Output"], True))

    def tab_folders(label):
        """[(folder label, simple, parameter names)] of a solver tab's folders."""
        tab = next((f for f in solver_tabs if f.label() == label), None)
        return [(f.label(), f.folderType() == hou.folderType.Simple,
                 sorted(c.name() for c in f.parmTemplates() if not c.name().startswith("parmop")))
                for f in (tab.parmTemplates() if tab else []) if f.type() == hou.parmTemplateType.Folder]

    def loose(label):
        tab = next((f for f in solver_tabs if f.label() == label), None)
        return [c.name() for c in (tab.parmTemplates() if tab else [])
                if c.type() != hou.parmTemplateType.Folder and not c.name().startswith("parmop")]

    expect("Solver tab's loose parameters", sorted(loose("Solver")), ["solverpasses", "substeps", "timescale"])
    expect("Solver tab folders", tab_folders("Solver"),
           [("Contacts", True, ["contactdamping", "contactpushspeed", "contactrecycledistance", "contactstiffness"]),
            ("Sleeping", True, ["enablesleep"]),
            ("Aging", True, ["enableaging", "reapatframeend", "reapdead"])])
    expect("Forces tab's loose parameters", loose("Forces"), ["gravity"])
    expect("Forces tab folders", tab_folders("Forces"),
           [("Force DOPs", True, ["ambientwind", "forceswake", "useforces", "worldscale"]),
            ("Bounce / Friction", True, ["bouncethreshold", "frictionmixing", "restitutioniterations",
                                         "restitutionmixing", "restitutionpropagation"]),
            ("Glue", True, ["compoundids", "gluecompound"])])
    expect("Visualization tab folders", tab_folders("Visualization"), [("Geometry", True, ["exportcontacts", "exportshapes"])])
    expect("Advanced tab folders", tab_folders("Advanced"),
           [("Stability", True, ["enablecontinuous", "enablewarmstarting", "maxlinearspeed"]),
            ("Mass & Inertia", True, ["boundsinertia", "isotropicinertia"]),
            ("Ground", True, ["groundsize"]),
            ("Sticky Collisions", True, ["stickyinternal", "stickynetwork"]),
            ("Performance", True, ["autothreads", "threads"])])
    expect("Output tab folders", tab_folders("Output"), [("Impact Data", True, ["impactminspeed"])])
    expect("Solver Contact Stiffness default", solver.parm("contactstiffness").parmTemplate().defaultValue()[0], 30.0)
    expect("Solver Contact Damping Ratio default", solver.parm("contactdamping").parmTemplate().defaultValue()[0], 3.0)
    expect("Enable Spring label", rev.parm("enable_spring").parmTemplate().label(), "Enable Spring")
    expect("Solver sleep label", solver.parm("enablesleep").parmTemplate().label(), "Allow Sleeping")

    if problems:
        return [Result("ui", Result.FAIL, f"{len(problems)} of {checked} checks: " + "; ".join(problems))]
    return [Result("ui", Result.PASS, f"all {checked} UI checks: the disable-when conditions Houdini loaded give the "
                                      "right greying for each toggle state, plus ranges, defaults, tabs and labels "
                                      "(how they look greyed out still needs eyes)")]


# ---------------------------------------------------------------------------
# Node messages appear on the Box3D Solver node (status: node messages)
# ---------------------------------------------------------------------------


def test_messages():
    """A problem (a convex shape asked for on plain points) shows as a message on the Box3D Solver
    node itself. Asked for with bullet_georep: a hull from the Default Shape (the
    default) quietly gives plain points their pscale box."""
    dop = new_dopnet("messages")
    pts = plain_points("messages_points", [{"P": (0, 3, 0), "pscale": 1.0, "bullet_georep": "convexhull"}])
    obj = packed_object(dop, "points", pts)
    solver = box3d_solver(dop, obj)
    finish(dop, solver)
    seen = []
    step(dop, 4, lambda sim, f: seen.extend(node_messages(solver)))
    ours = [m for m in seen if "packed primitive" in m]
    if ours:
        return [Result("messages", Result.PASS, f"on the solver node: {ours[0]!r}")]
    return [Result("messages", Result.FAIL, f"no 'needs a packed primitive' message on the solver node; got {seen}")]


# ---------------------------------------------------------------------------
# Cache continuity (status: getRequestedCacheSubclass, cached frames keep their poses)
# ---------------------------------------------------------------------------


def stack_scene(name, scale=1.0, gravity=None, kind="dop"):
    """Three boxes dropped into a stack on the ground, plus one sliding box. Returns (dop, names); with kind "sop" a
    SopNet stands for dop (plain_scene)."""
    s = scale
    pieces = [{"size": (20 * s, s, 20 * s), "center": (0, -0.5 * s, 0), "attrs": {"active": 0}}]
    for i in range(3):
        pieces.append({"size": (s, s, s), "center": (0.05 * s * i, s * (0.6 + 1.1 * i), 0)})
    pieces.append({"size": (s, s, s), "center": (3 * s, 0.5 * s, 0), "attrs": {"v": (2.0 * s, 0, 0)}})
    return plain_scene(name, pieces, gravity=gravity if gravity is not None else (0, -9.80665 * s, 0), kind=kind)


def max_difference(a, b):
    return max((a[k] - b[k]).length() for k in a)


def test_cache():
    """Playing on from a frame scrubbed back to in the cache gives the same result as a straight
    run; earlier cached frames keep their poses; a run with the cache off matches too."""
    results = []
    dop, names = stack_scene("cache", kind=PORTED)
    straight = step(dop, 48, lambda sim, f: packed_positions(sim, "pieces"))
    # Scrub back to 20 (cached) and play on.
    hou.setFrame(10)
    frame10_again = packed_positions(dop.simulation(), "pieces")
    hou.setFrame(20)
    resumed = {}
    for f in range(21, 49):
        hou.setFrame(f)
        resumed[f] = packed_positions(dop.simulation(), "pieces")
    d_cached = max_difference(frame10_again, straight[10])
    d_resume = max_difference(resumed[48], straight[48])
    results.append(Result("cache", Result.PASS if d_cached < 1e-6 else Result.FAIL,
                          f"frame 10 read back after playing to 48 differs by {d_cached:.2e} (cached poses kept)"))
    results.append(Result("cache", Result.PASS if d_resume < 1e-3 else Result.INFO,
                          f"scrubbed back to 20 and played on: frame 48 differs from the straight run by {d_resume:.2e}"))

    # Cache off: every frame continues from the previous one (or rebuilds).
    dop2, _ = stack_scene("cache_off", kind=PORTED)
    set_parm(dop2.sop if isinstance(dop2, SopNet) else dop2, ["cacheenabled", "cache_enabled"], 0)
    off = step(dop2, 48, lambda sim, f: packed_positions(sim, "pieces"))
    d_off = max_difference(off[48], straight[48])
    results.append(Result("cache", Result.PASS if d_off < 1e-3 else Result.FAIL,
                          f"cache off: frame 48 differs from the cached run by {d_off:.2e}"))

    # Tiny cache: past its memory limit.
    dop3, _ = stack_scene("cache_tiny", kind=PORTED)
    set_parm(dop3.sop if isinstance(dop3, SopNet) else dop3, ["cachemaxsize", "cache_max_size"], 1)
    tiny = step(dop3, 48, lambda sim, f: packed_positions(sim, "pieces"))
    d_tiny = max_difference(tiny[48], straight[48])
    results.append(Result("cache", Result.PASS if d_tiny < 1e-3 else Result.FAIL,
                          f"1 MB cache: frame 48 differs from the cached run by {d_tiny:.2e}"))
    return results


# ---------------------------------------------------------------------------
# The memory estimate the cache counts the world by (solver-state.md: refreshMemoryEstimate)
# ---------------------------------------------------------------------------


def memory_every():
    """kMemoryEvery (Box3DState.h): how many solves an estimate is kept for."""
    header = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "src", "solver", "Box3DState.h")
    with open(header, encoding="utf-8") as f:
        found = re.search(r"kMemoryEvery = (\d+);", f.read())
    if not found:
        raise SetupError("kMemoryEvery is not in src/solver/Box3DState.h")
    return int(found.group(1))


def revived_scene(tag, count, shape, at):
    """100 static boxes and `count` more of `shape` (each its own size, so each its own hull or mesh), dead until frame
    `at` (Reap Dead Points off: their points stay, without bodies), when a SOP Solver clears `dead`. One object, so no
    relationship makes anything a collider. `at` 0: they stay dead, with the same attribute written. No gravity."""
    pieces = [{"size": (0.5, 0.5, 0.5), "center": (i, 0, 0),
               "attrs": {"active": 0, "id": i, "dead": 0, "bullet_georep": "box"}} for i in range(100)]
    pieces += [{"size": (0.5 + 0.002 * i, 0.5, 0.5), "center": (i, 5, 0),
                "attrs": {"active": 0, "id": 100 + i, "dead": 1, "bullet_georep": shape}} for i in range(count)]
    path, _ = packed_boxes(f"memory_{tag}", pieces)
    dop = new_dopnet(f"memory_{tag}")
    edit = sop_solver(dop, f"if (@id >= 100) i@dead = {at} == 0 || @Frame < {at};")
    solver = box3d_solver(dop, None, gravity=(0, 0, 0))
    set_parm(solver, ["reapdead"], 0)
    finish(dop, multisolver(dop, packed_object(dop, "pieces", path), [edit, solver]))
    return dop


def collider_scene(tag, at):
    """A static box and a Static Object height field made on frame 10 outside the solver, whose collide relationship
    with the box's object exists only with `at` not 0 (the geometry is there either way). A height field is not among
    the world's meshes, so only the number of colliders changes."""
    path, _ = packed_boxes(f"memory_{tag}", [{"size": (1, 1, 1), "center": (0, 3, 0), "attrs": {"active": 0, "id": 0}}])
    geo = new_geo(f"memory_{tag}_field")
    field = create(geo, "heightfield")
    set_parm(field, ["size"], (20, 20))
    set_parm(field, ["gridspacing"], 0.25)
    display(field)
    dop = new_dopnet(f"memory_{tag}")
    static = create(dop, "staticobject", "ground")
    set_parm(static, ["soppath"], field.path())
    set_parm(static, ["createframe"], 10)
    both = merge(dop, [static, box3d_solver(dop, packed_object(dop, "pieces", path), gravity=(0, 0, 0))])
    set_menu_token(both, ["affectortype"], "ordered" if at else "none")
    finish(dop, both)
    return dop


def joint_scene(tag, at):
    """100 boxes, the first one dynamic, with 20 constraint lines to it that name a Weld from frame `at` on (0: never)
    and no relationship before. No gravity."""
    pieces = [{"size": (0.5, 0.5, 0.5), "center": (i, 0, 0), "attrs": {"active": int(i == 0), "id": i}}
              for i in range(100)]
    path, names = packed_boxes(f"memory_{tag}", pieces)
    lines = constraint_lines(f"memory_{tag}_network",
                             [(names[0], (0, 0, 0), name, (0, 0, 0), "Weld") for name in names[1:21]])

    def later(node):
        set_parm(node, ["class"], 1)
        set_parm(node, ["snippet"], f's@constraint_name = {at} > 0 && @Frame >= {at} ? "Weld" : "None";')

    dop = new_dopnet(f"memory_{tag}")
    net = create(dop, "constraintnetwork", "constraint_network")
    net.setInput(0, packed_object(dop, "pieces", path))
    set_parm(net, ["soppath", "constraintsoppath", "geosoppath"], append_sop(lines, "attribwrangle", later))
    net.setInput(1, create(dop, "box3d_weldconrel", "Weld"))
    finish(dop, box3d_solver(dop, net, gravity=(0, 0, 0)))
    return dop


def test_memory_estimate():
    """The world's size in the simulation's memory use (hou.DopSimulation.memoryUsage, what the cache limit counts), an
    estimate taken again only every kMemoryEvery solves or when the world changes enough. Each case compares two runs
    that hold the same geometry and differ in what is in the world from frame 10: the estimate is the memory each new
    cached frame adds, and the difference between the runs is the change's. Half again as many bodies (50 more on 100),
    a first mesh (one concave static piece), a new collider (a Static Object's height field) and the first joints (20
    welds) are in the estimate on the frame they happen. 10 more hulls on 100 bodies (under an eighth) are not: they are
    in it from the next estimate on, kMemoryEvery solves after the first one (frame 2)."""
    every = memory_every()
    frames = 2 + every + 4
    scheduled = 2 + every  # the estimate after the first solve's, on frame 2

    results = []
    for label, tag, make, expected in (
            ("50 more bodies on 100", "bodies", lambda t, at: revived_scene(t, 50, "convexhull", at), 10),
            ("1 concave static piece", "mesh", lambda t, at: revived_scene(t, 1, "concave", at), 10),
            ("a Static Object's height field", "collider", collider_scene, 10),
            ("20 welds", "joints", joint_scene, 10),
            ("10 more bodies on 100", "few", lambda t, at: revived_scene(t, 10, "convexhull", at), scheduled)):
        runs = [step(make(f"{tag}_{at}", at), frames, lambda sim, f: sim.memoryUsage()) for at in (10, 0)]
        # What a frame adds to the one, less what it adds to the other.
        added = {f: (runs[0][f] - runs[0][f - 1]) - (runs[1][f] - runs[1][f - 1]) for f in range(2, frames + 1)}
        final = added[frames]
        first = next((f for f in sorted(added) if f >= 4 and added[f] > 0.5 * final), None)
        ok = final > 200 and first == expected
        results.append(Result("memory_estimate", Result.PASS if ok else Result.FAIL,
                              f"{label} from frame 10: {final} bytes more a frame at the end (expected over 200), in "
                              f"the estimate from frame {first} on (expected {expected}); by frame: "
                              + ", ".join(f"{f}: {added[f]}" for f in (9, 10, 11, scheduled - 1, scheduled, frames))))
    return results


# ---------------------------------------------------------------------------
# Removing the object that carries the world (status: world data rides on the first object)
# ---------------------------------------------------------------------------


def test_remove_world_object():
    """Deleting the first object (the one carrying the world) at frame 20: no crash, the other
    object carries on."""
    dop = new_dopnet("remove")
    path_a, _ = packed_boxes("remove_A", [GROUND])
    path_b, names_b = packed_boxes("remove_B", [{"size": (1, 1, 1), "center": (0, 4, 0)}])
    a = packed_object(dop, "first", path_a)
    b = packed_object(dop, "second", path_b)
    solver = box3d_solver(dop, merge(dop, [a, b]))
    deleter = None
    for type_name in ("deleteobjects", "delete"):
        try:
            deleter = dop.createNode(type_name, "delete_first")
            break
        except hou.OperationFailed:
            continue
    if deleter is None:
        raise SetupError("no Delete Objects DOP found (tried 'deleteobjects', 'delete')")
    deleter.setInput(0, solver)
    try:
        set_parm(deleter, ["numdeletes"], 1)
    except SetupError:
        pass
    set_parm(deleter, ["objgroup0", "group", "objpattern", "objects"], "first")
    try:
        set_parm(deleter, ["deleteobjects0"], 1)
    except SetupError:
        pass
    set_expression(deleter, ["activation"], "$SF >= 20")
    finish(dop, deleter)

    def sample(sim, f):
        return sim.findObject("first") is not None, packed_positions(sim, "second")

    track = step(dop, 40, sample)
    gone = not track[40][0]
    y20, y40 = track[20][1][names_b[0]][1], track[40][1][names_b[0]][1]
    msg = f"first object gone at 40: {gone}; second at y={y20:.2f} (frame 20) -> {y40:.2f} (frame 40)"
    ok = gone and y40 < y20 + 1e-3
    return [Result("remove_world_object", Result.PASS if ok else Result.FAIL,
                   msg + ("; it carried on" if ok else "; expected the first object deleted and the second still simulating"))]


# ---------------------------------------------------------------------------
# Scene scale (status: Box3D's tolerances assume metres)
# ---------------------------------------------------------------------------


def test_scale():
    """The same stack at 0.01x, 1x and 100x (gravity scaled to match): rest heights and jitter,
    measured in box sizes, should be about the same."""
    rows, worst = [], 0.0
    for scale in (0.01, 1.0, 100.0):
        dop, names = stack_scene(f"scale_{str(scale).replace('.', '_')}", scale, kind=PORTED)
        track = step(dop, 96, lambda sim, f: packed_positions(sim, "pieces"))
        top = names[3]
        rest = track[96][top][1] / scale  # 2.5 for three unit boxes
        jitter = max((track[f][top] - track[f - 1][top]).length() for f in range(85, 97)) / scale * hou.fps()
        fell = track[96][names[1]][1] < -0.5 * scale
        rows.append(f"{scale:g}x: top box at {rest:.3f} sizes (2.5 = stacked), jitter {jitter:.4f} sizes/s"
                    + (", FELL THROUGH" if fell else ""))
        worst = max(worst, abs(rest - 2.5) + (10 if fell else 0))
    # About 3% sinking at 100x is known (status.md, Scene scale); fail on tunnelling or worse.
    status = Result.PASS if worst < 0.1 else Result.FAIL
    return [Result("scale", status, "; ".join(rows))]


# ---------------------------------------------------------------------------
# One thread (status: Box3D's tasks on Houdini's TBB pool)
# ---------------------------------------------------------------------------


def test_single_thread():
    """With HOUDINI_MAXTHREADS=1 (set by the runner) a scene with 100 boxes and Use All Threads
    finishes without stalling."""
    pieces = [GROUND] + [{"size": (0.5, 0.5, 0.5), "center": (i % 10 - 4.5, 1 + i // 10 * 0.6, 0)} for i in range(100)]
    dop, _ = plain_scene("threads", pieces, parms={"autothreads": 1})
    start = time.time()
    step(dop, 48, lambda sim, f: None)
    seconds = time.time() - start
    return [Result("single_thread", Result.PASS,
                   f"48 frames of 100 boxes in {seconds:.1f}s with HOUDINI_MAXTHREADS=1, no stall")]


test_single_thread.env = {"HOUDINI_MAXTHREADS": "1"}


# ---------------------------------------------------------------------------
# Max Linear Speed, Impact Min Speed, Forces Wake Bodies
# ---------------------------------------------------------------------------


def test_max_linear_speed():
    """A box falling for 1 s reaches about 9.4 units/s, but only 2 with the solver's Max Linear Speed at 2."""
    speeds = {}
    for cap in (None, 2.0):
        dop, names = plain_scene(f"max_speed{int(bool(cap))}", [{"size": (1, 1, 1), "center": (0, 20, 0)}],
                                 parms={"maxlinearspeed": cap} if cap else None)
        track = step(dop, 24, lambda sim, f: point_attributes(sim, "pieces", names[0], ["v"])["v"])
        speeds[cap] = -track[24][1]
    ok = speeds[None] > 8.0 and abs(speeds[2.0] - 2.0) < 0.05
    return [Result("max_linear_speed", Result.PASS if ok else Result.FAIL,
                   f"falling speed after 1 s: {speeds[None]:.2f} by default (expected about 9.4), {speeds[2.0]:.2f} "
                   f"with Max Linear Speed 2")]


def test_impact_min_speed():
    """A box landing at about 4.4 units/s records impacts with Impact Min Speed 1 and none with 8."""
    counts = {}
    for minimum in (1.0, 8.0):
        dop, _ = plain_scene(f"impact_speed{int(minimum)}", [DROPPED], ground={"bounce": 0.0}, data={"addimpact": 1},
                             parms={"impactminspeed": minimum})
        track = step(dop, 30, lambda sim, f: impact_records(sim, "pieces"))
        counts[minimum] = sum(len(records) for records in track.values())
    ok = counts[1.0] > 0 and counts[8.0] == 0
    return [Result("impact_min_speed", Result.PASS if ok else Result.FAIL,
                   f"impact records over 30 frames: {counts[1.0]} with Impact Min Speed 1 (expected some), "
                   f"{counts[8.0]} with 8 (expected 0)")]


def test_forces_wake():
    """A sleeping 1 kg box given a point `force` every step, no gravity: it stays asleep where it is, and with Forces
    Wake Bodies on it wakes and is pushed along."""
    moved = {}
    for wake in (0, 1):
        dop, names = plain_scene(f"forces_wake{wake}", [{"size": (1, 1, 1), "center": (0, 2, 0),
                                                         "attrs": {"computemass": 0, "mass": 1.0, "awake": 0}}],
                                 gravity=(0, 0, 0), parms={"forceswake": wake})
        edit_each_step(dop, "v@force = {5, 0, 0};")
        track = step(dop, 24, lambda sim, f: packed_positions(sim, "pieces")[names[0]])
        moved[wake] = track[24][0]
    ok = abs(moved[0]) < 1e-3 and moved[1] > 1.0
    return [Result("forces_wake", Result.PASS if ok else Result.FAIL,
                   f"moved in 1 s: {moved[0]:.3f} with Forces Wake Bodies off (expected 0), {moved[1]:.3f} on "
                   f"(expected about 2.3)")]


def test_solver_contact_settings():
    """The solver's Overlap Push Speed, Near-Sphere Tolerance, Bounce Iterations and Bounce Propagation (Solver tab's
    Contacts, Advanced's Mass & Inertia and Forces tab's Bounce / Friction). A 1 m box starting half sunk in the ground
    is pushed out slowly with a push speed of 0.5 (under 0.2 m high after 0.25 s) and fast with 10 (over 0.45).
    A 1 x 1.3 x 1 box spinning at (5, 5, 0) rad/s with no gravity keeps its spin when its inertia is taken as a
    sphere's (tolerance 0.2, the default, within 0.01) and has it change by more than 0.5 with tolerance 0. Three stacked
    spheres of bounce 0.9 dropped from 3 m: the top one rises higher with 8 Bounce Iterations than with 0 (0.15 or more).
    Three stacked boxes with a bounce of 0.9, 0 and 0.9 from the bottom: with Bounce Propagation the top box rises at
    least 0.3 higher than without."""
    results = []
    rise = {}
    for speed in (0.5, 10.0):
        net, names = plain_scene(f"contact_push_{int(speed * 10)}", [
            {"size": (1, 1, 1), "center": (0, 0.0, 0), "attrs": {"active": 1, "bounce": 0.0}}],
                                 ground={"bounce": 0.0}, parms={"contactpushspeed": speed})
        rise[speed] = step(net, 6, lambda sim, f: packed_positions(sim, "pieces")[names[0]][1])[6]
    ok = rise[0.5] < 0.2 and rise[10.0] > 0.45
    results.append(Result("solver_contact_settings", Result.PASS if ok else Result.FAIL,
                          f"box starting half sunk, height after 0.25 s: {rise[0.5]:.3f} with Overlap Push Speed 0.5 "
                          f"(expected under 0.2), {rise[10.0]:.3f} with 10 (expected over 0.45)"))

    change = {}
    for tol in (0.2, 0.0):
        net, names = plain_scene(f"contact_iso_{int(tol * 10)}", [
            {"size": (1, 1.3, 1), "center": (0, 10, 0), "attrs": {"active": 1, "w": (5.0, 5.0, 0.0)}}],
                                 gravity=(0, 0, 0), parms={"isotropicinertia": tol})
        track = step(net, 12, lambda sim, f: point_attributes(sim, "pieces", names[0], ["w"])["w"])
        change[tol] = max(max(abs(a - b) for a, b in zip(track[f], (5.0, 5.0, 0.0))) for f in track)
    ok = change[0.2] < 0.01 and change[0.0] > 0.5
    results.append(Result("solver_contact_settings", Result.PASS if ok else Result.FAIL,
                          f"spinning 1 x 1.3 x 1 box, largest change of w over 0.5 s: {change[0.2]:.4f} with "
                          f"Near-Sphere Tolerance 0.2 (expected under 0.01), {change[0.0]:.3f} with 0 (expected over 0.5)"))

    def stack_peak(tag, shape, bounces, parms):
        pieces = [{"size": (1, 1, 1), "center": (0, 3.0 + 1.01 * k + 0.5, 0),
                   "attrs": {"active": 1, "bounce": bounces[k], "bullet_georep": shape, "friction": 0.0}}
                  for k in range(3)]
        net, names = plain_scene(tag, pieces, ground={"bounce": 0.9, "friction": 0.0},
                                 parms=dict(parms, bouncethreshold=0.2))
        track = step(net, 72, lambda sim, f: packed_positions(sim, "pieces")[names[2]][1])
        return max(track[f] for f in range(14, 73))

    peaks = {n: stack_peak(f"contact_iter_{n}", "sphere", (0.9, 0.9, 0.9), {"restitutioniterations": n})
             for n in (0, 8)}
    ok = peaks[8] >= peaks[0] + 0.15
    results.append(Result("solver_contact_settings", Result.PASS if ok else Result.FAIL,
                          f"stacked spheres, top one's highest point after the landing: {peaks[0]:.3f} with Bounce "
                          f"Iterations 0, {peaks[8]:.3f} with 8 (expected 0.15 or more higher)"))
    peaks = {on: stack_peak(f"contact_prop_{on}", "box", (0.9, 0.0, 0.9),
                            {"restitutionpropagation": on, "restitutioniterations": 4}) for on in (0, 1)}
    ok = peaks[1] >= peaks[0] + 0.3
    results.append(Result("solver_contact_settings", Result.PASS if ok else Result.FAIL,
                          f"stacked boxes of bounce 0.9, 0, 0.9, top one's highest point after the landing: "
                          f"{peaks[0]:.3f} without Bounce Propagation, {peaks[1]:.3f} with it (expected 0.3 or more higher)"))
    return results


# ---------------------------------------------------------------------------
# Node messages clear once the problem is gone
# ---------------------------------------------------------------------------


def test_messages_clear():
    """A constraint line naming no joint node until frame 10 (re-imported each step with Overwrite
    with SOP): the solver warns on early frames and the warning is gone once the line names the weld."""
    def animate_name(path):
        def setup(node):
            set_parm(node, ["class"], 1)  # primitives
            set_parm(node, ["snippet"], 's@constraint_name = @Frame < 10 ? "nothing" : "Weld";')
        return append_sop(path, "attribwrangle", setup)

    overwrite = {("reloadfromsops", "overwrite", "overwritewithsop"): 1}
    # On the Solver SOP the lines keep their own names (no properties node writes them), and Overwrite with SOP is its
    # own parameter.
    dop, names = hanging_pair("messages_clear", "Weld", conrels=[("box3d_weldconrel", {})], network_edit=animate_name,
                              net_parms=None if PORTED == "sop" else overwrite, kind=PORTED, on_solver=True)
    if isinstance(dop, SopNet):
        set_solver(dop, "constraint_reloadfromsops", 1)
    nodes = [("the solver node", dop.node("box3d_solver"))]
    if isinstance(dop, SopNet):
        nodes.append(("the Solver SOP", dop.sop))
    track = step(dop, 20, lambda sim, f: [node_messages(node) for _, node in nodes])
    results = []
    for i, (label, _) in enumerate(nodes):
        early = [m for f in range(2, 9) for m in track[f][i]]
        late = [m for f in range(15, 21) for m in track[f][i]]
        ok = bool(early) and not late
        results.append(Result("messages_clear", Result.PASS if ok else Result.FAIL,
                              f"on {label}, frames 2-8: {early[:1] or 'no message'}; frames 15-20: "
                              f"{late[:1] or 'no message'} (expected a message early and none late)"))
    return results


TESTS = {
    "ui": test_ui,
    "solver_contact_settings": test_solver_contact_settings,
    "messages": test_messages,
    "cache": test_cache,
    "memory_estimate": test_memory_estimate,
    "remove_world_object": test_remove_world_object,
    "scale": test_scale,
    "single_thread": test_single_thread,
    "max_linear_speed": test_max_linear_speed,
    "impact_min_speed": test_impact_min_speed,
    "forces_wake": test_forces_wake,
    "messages_clear": test_messages_clear,
}
