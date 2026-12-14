"""The scenes bench.py times, in Box3D and (where there is an equivalent) in RBD Bullet Solver.

Each scenario is a function `build(kind, p) -> Scene` that builds one scene in a fresh hip file, `kind` being
"box3d" (the Box3D Solver DOP), "box3dsop" (the Box3D Solver SOP asset), "bullet" (RBD Bullet Solver, a DOP) or
"bulletsop" (RBD Bullet Solver SOP) and `p` its parameters (the scenario's DEFAULTS, overridden from the command line).
The same DOP graph is built for the DOP solvers wherever the node types exist in both, so the numbers compare. The SOP
kinds feed the same geometry to the SOP's inputs instead (they take the same four), with the settings the DOP scenes put
on DOP nodes set by the Box3D asset's own companions (Box3D Configure for the pieces' settings, Box3D Constraint
Properties for the joints'), by attributes on the geometry where Bullet reads them, or on the SOP's parameters, so the
difference between a solver's DOP and SOP kind is what the SOP adds.

A scene reports its frame count and phases (frame ranges timed apart, so a settled pile is not averaged with
its fall). `SCENARIOS` is the registry bench.py reads: name -> Scenario."""

import math

import hou

from b3dtest import (
    box3d_data,
    box3d_solver,
    bullet_solver,
    configure_node,
    create,
    display,
    finish,
    GROUND,
    load_crowd_example,
    merge,
    multisolver,
    new_dopnet,
    new_geo,
    packed_boxes,
    packed_object,
    parm_value,
    set_expression,
    set_menu_token,
    set_parm,
    SetupError,
    sop_solver,
)


class Scene:
    def __init__(self, dop, frames, phases, sop=None):
        self.dop = dop
        self.frames = frames
        self.phases = phases  # [(label, first frame, last frame)]
        # A SOP to cook each frame instead of the DOP network (the Box3D Solver SOP, whose inner DOP network is `dop`)
        self.sop = sop


# Every solver a scenario can run in: the Box3D Solver DOP and SOP, RBD Bullet Solver (a DOP) and its SOP.
SOP = "box3dsop"
BULLET_SOP = "bulletsop"
ALL_KINDS = ("box3d", SOP, "bullet", BULLET_SOP)
DOP_KINDS = ("box3d", "bullet")  # a scene the SOPs cannot take: they have no DOP network of their own to edit
SOP_KINDS = (SOP, BULLET_SOP)
BOX3D_KINDS = ("box3d", SOP)  # a setting Bullet has no equivalent of


# Every sweep is sized so that Bullet takes about 0.1 s a frame in each variant (the chart's figure: the median frame,
# bench_chart.seconds_per_frame), so the scenarios share a reference. A box pile is slow until it has landed (about frame 60
# to 75) and far cheaper after it, so a run of 120 frames has its median on that edge, where it is mostly noise: box
# piles run 80 frames (the median is the fall) or 240 (the settled pile).


class Scenario:
    def __init__(self, build, doc, defaults, sweep=(), kinds=ALL_KINDS, kinds_for=None):
        self.build = build
        self.doc = doc
        self.defaults = defaults
        self.sweep = list(sweep) or [{}]  # parameter overrides run when the scenario is named without any
        self.kinds = kinds
        self.kinds_for = kinds_for  # p -> kinds, when the parameters decide


SCENARIOS = {}


def scenario(name, doc, defaults, sweep=(), kinds=ALL_KINDS, kinds_for=None):
    def register(fn):
        SCENARIOS[name] = Scenario(fn, doc, defaults, sweep, kinds, kinds_for)
        return fn

    return register


# ---------------------------------------------------------------------------
# Shared pieces
# ---------------------------------------------------------------------------


def copy_packed(geo, shape, points):
    """Copy to Points packing `shape` onto `points`, carrying the points' body attributes (name, active, ...) onto the
    packed copies: Copy to Points takes none unless told to."""
    copy = create(geo, "copytopoints")
    copy.setInput(0, shape)
    copy.setInput(1, points)
    set_parm(copy, ["pack", "packgeo"], 1)
    set_parm(copy, ["targetattribs"], 1)
    set_parm(copy, ["applyattribs1"], "name active animated v w orient pscale life age id "
             "bullet_georep bullet_groupconnected rbdbullet_emit minstickycollisionimpulse maxstickycollisionobjects "
             "maxstickycollisionpoints stickycollisionignore")
    display(copy)
    return copy


def solver_opts(kind, dop, solver, p):
    """The solver parameters a scenario sweeps (Box3D only, except substeps where Bullet has the parameter)."""
    if kind == "box3d":
        for key, names in (("substeps", ["substeps"]), ("passes", ["solverpasses"]), ("sleep", ["enablesleep"]),
                           ("exportshapes", ["exportshapes"]), ("compound", ["gluecompound"]),
                           ("compoundids", ["compoundids"]), ("impacts_guide", ["showshapes"])):
            if p.get(key) is not None:
                set_parm(solver, names, p[key])
    else:
        bullet = next(n for n in dop.children() if n.type().name() == "bulletrbdsolver")
        if p.get("substeps") is not None and bullet.parm("substeps") is not None:
            bullet.parm("substeps").set(p["substeps"])


def make_solver(kind, dop, upstream, p):
    """The solver wired to `upstream`: (the last node to feed the Output, the solver node)."""
    if kind == "box3d":
        gravity = (0, 0, 0) if p.get("forcedop") else None
        solver = box3d_solver(dop, upstream, gravity=gravity)
        last = solver
        if p.get("forcedop"):  # gravity as a Force DOP, as Bullet has it
            last = create(dop, "gravity", "gravity_force")
            last.setInput(0, solver)
    else:
        last = bullet_solver(dop, upstream)
        solver = next(n for n in dop.children() if n.type().name() == "bulletrbdsolver")
    if p.get("uniform"):  # a weak Uniform Force sampled as Point, Circle or Sphere: the cost of each Sample Mode
        force = create(dop, "uniformforce", "uniform_force")
        force.setInput(0, last)
        set_parm(force, ["force"], (1.0, 0.0, 0.0))
        set_parm(force, ["parmop_samplemode"], 1)  # Set Always
        set_parm(force, ["samplemode"], ("point", "circle", "sphere").index(p["uniform"]) + 1)
        last = force
    solver_opts(kind, dop, solver, p)
    return last, solver


# Scenario parameter -> Solver SOP parameter, per SOP kind: the settings solver_opts gives the DOP solver (the Box3D
# SOP's names are its own, promoted from the inner solver; Bullet has only substeps there), and `breaks` for the SOP's
# Break Thresholds (Enable Break Thresholds, default on: it is part of what the asset does, so it stays on unless a
# scene asks).
SOP_OPTIONS = {
    SOP: (("substeps", "substeps"), ("passes", "solverpasses"), ("sleep", "enablesleep"),
          ("exportshapes", "exportshapes"), ("compound", "gluecompound"), ("compoundids", "compoundids"),
          ("impacts", "addimpact"), ("breaks", "enable_constraintbreaks")),
    BULLET_SOP: (("substeps", "substeps"), ("breaks", "enable_constraintbreaks")),
}
SOLVER_SOPS = {SOP: "box3d_solver", BULLET_SOP: "rbdbulletsolver"}  # SOP kind -> its node type
# Collision Type of the Collision input (0 static, 1 animated, 2 deforming) in each SOP
COLLISION_TYPE_PARMS = {SOP: "collisiontype", BULLET_SOP: "collision_initialstate"}

# Box3D Constraint Properties' Constraint Type menu, by the joint type's name in JOINT_TYPES
CONSTRAINT_TYPE_MENU = {"weld": 0, "spherical": 1, "revolute": 2, "prismatic": 3, "distance": 4}


def sop_scene(kind, tag, p, frames, phases, geometry=None, constraints=None, collision=None, configure=None,
              joint=None, edits=None, collision_type=None, settings=None, box3d=None, bullet=None, optional=None):
    """The scene through a Solver SOP (`kind` SOP, the Box3D Solver SOP, or BULLET_SOP, RBD Bullet Solver SOP), in a geo
    object of its own: its inputs are Object Merges of SOP paths (geometry, constraints, collision; None leaves one
    unconnected). The result's `sop` is the solver, `dop` its inner DOP network.
    configure: {input number: entries} puts a Box3D Configure on that input (configure_node). Box3D only: Bullet gets
    the same settings from attributes on the geometry, or from `bullet`.
    joint: (a joint type of CONSTRAINT_TYPE_MENU, {Constraint Properties parameter: value}) puts a Box3D Constraint
    Properties on the constraints, which writes the joint's type and settings; SideFX's joints have no Constraint
    Properties, so their settings go to the solver (`settings`). Box3D's joints only (Bullet has none).
    edits: {input number: VEX}, a point wrangle run over that input every frame.
    collision_type: the Collision input's type, 0 static, 1 animated, 2 deforming (COLLISION_TYPE_PARMS).
    settings: {solver parameter: value} for either SOP, set after the scenario parameters that SOP_OPTIONS maps; box3d
    and bullet: the same, only for that solver's SOP; optional: like settings, but only the parameters the solver has."""
    geo = new_geo(tag + "_sop")
    solver = create(geo, SOLVER_SOPS[kind], SOLVER_SOPS[kind])
    for i, path in enumerate((geometry, constraints, None, collision)):
        if path is None:
            continue
        node = create(geo, "object_merge", f"input{i}")
        set_parm(node, ["objpath1"], path)
        if edits and edits.get(i):
            wrangle = create(geo, "attribwrangle", f"move_input{i}")
            wrangle.setInput(0, node)
            set_parm(wrangle, ["class"], 2)
            set_parm(wrangle, ["snippet"], edits[i])
            node = wrangle
        if configure and configure.get(i) and kind == SOP:
            node = configure_node(geo, node, configure[i], f"configure_input{i}")
        output = 0
        if i == 1 and joint is not None and kind == SOP:
            props = create(geo, "box3d_constraint_properties", "constraint_properties")
            props.setInput(1, node)
            set_parm(props, ["constrainttype"], CONSTRAINT_TYPE_MENU[joint[0]])
            for name, value in joint[1].items():
                set_parm(props, [name], value)
            node, output = props, 1  # its second output is the constraints
        solver.setInput(i, node, output)
    for key, parm in SOP_OPTIONS[kind]:
        if p.get(key) is not None:
            set_parm(solver, [parm], p[key])
    if collision_type is not None:
        set_parm(solver, [COLLISION_TYPE_PARMS[kind]], collision_type)
    for parm, value in {**(settings or {}), **((box3d if kind == SOP else bullet) or {})}.items():
        set_parm(solver, [parm], value)
    for parm, value in (optional or {}).items():
        if solver.parm(parm) is not None:
            solver.parm(parm).set(value)
    display(solver)
    inner = [c for c in solver.allSubChildren() if c.type().name() == "dopnet"]
    if not inner:
        raise SetupError(f"{solver.path()} has no DOP network inside")
    return Scene(inner[0], frames, phases, sop=solver)


def lattice_geo(tag, nx, ny, nz, shape="box", size=0.8, extra=""):
    """A SOP object of packed shapes on a jittered nx x ny x nz lattice, named p0, p1, ...: (the packed SOP's path,
    count). shape: box, jack (three crossed bars, not connected to each other), or a polygon sphere of rows x cols given as
    "sphere:8x12" (a convex hull of about that many points). extra: VEX run for each point (`pt` is its number, `n` its body number)."""
    geo = new_geo(tag)
    pts = create(geo, "attribwrangle", "lattice")
    set_parm(pts, ["class"], 0)
    set_parm(pts, ["snippet"], (
        'addpointattrib(0, "name", "");\nint n = 0;\n'
        f"for (int k = 0; k < {ny}; k++) for (int j = 0; j < {nz}; j++) for (int i = 0; i < {nx}; i++) {{\n"
        f"  vector p = set(i - {nx} * 0.5 + 0.5, 0.6 + k * 1.05, j - {nz} * 0.5 + 0.5) "
        "+ 0.05 * (rand(set(i, j, k)) - 0.5);\n"
        '  int pt = addpoint(0, p);\n  setpointattrib(0, "name", pt, sprintf("p%d", n));\n'
        f"  {extra}\n  n++;\n}}"))
    if shape.startswith("sphere"):
        rows, cols = (int(v) for v in (shape.split(":")[1] if ":" in shape else "8x12").split("x"))
        src = create(geo, "sphere")
        set_menu_token(src, ["type"], "polymesh")
        set_parm(src, ["rad"], (size / 2,) * 3)
        set_parm(src, ["rows"], rows)
        set_parm(src, ["cols"], cols)
    elif shape == "jack":
        src = create(geo, "merge", "jack")
        for axis in range(3):
            bar = create(geo, "box", f"bar{axis}")
            set_parm(bar, ["size"], tuple(size if k == axis else 0.2 * size for k in range(3)))
            src.setInput(axis, bar)
    else:
        src = create(geo, "box")
        set_parm(src, ["size"], (size,) * 3)
    copy = copy_packed(geo, src, pts)
    return copy.path(), nx * ny * nz


def pile_dims(n, ny=12):
    side = max(1, math.ceil(math.sqrt(n / ny)))
    return side, ny, side


def ground_for(tag, nx, nz, **attrs):
    """A static ground box wider than the lattice: its packed SOP's path."""
    width = max(40.0, 2.0 * max(nx, nz) + 6.0)
    path, _ = packed_boxes(tag, [dict(GROUND, size=(width, 1, width), attrs=dict(GROUND["attrs"], **attrs))])
    return path


def phases_for(frames):
    """A lattice pile is still creeping at frame 121 and mostly asleep by 240: `asleep` is the frames after that."""
    if frames > 260:
        return [("fall", 2, 48), ("pile", 49, 120), ("settling", 121, 240), ("asleep", 241, frames)]
    return [("fall", 2, 48), ("pile", 49, 120), ("settled", 121, frames)]


# ---------------------------------------------------------------------------
# Rigid bodies
# ---------------------------------------------------------------------------


def pile_kinds(p):
    return DOP_KINDS if p.get("forcedop") or p.get("uniform") else ALL_KINDS  # Force DOPs do nothing in the Solver SOP


@scenario("pile", "N boxes (or sphere hulls) dropped in a lattice onto a ground box: the fall, the pile, then the "
          "settled scene (the cost of a scene where nothing moves). Options: shape box|sphere:RxC, layers (12), substeps, "
          "passes, sleep, forcedop (not in the Solver SOP), uniform point|circle|sphere (a weak Uniform Force DOP "
          "with that Sample Mode; not in the Solver SOP), impacts, exportshapes.",
          {"n": 20000, "frames": 240, "shape": "box"},
          sweep=[{"n": 17328}],
          kinds_for=pile_kinds)
def scene_pile(kind, p):
    n = int(p["n"])
    nx, ny, nz = pile_dims(n, int(p.get("layers", 12)))
    path, _ = lattice_geo("pile_pieces", nx, ny, nz, p["shape"], 0.8 if p["shape"] == "box" else 0.9)
    if kind in SOP_KINDS:  # the ground on the Collision input, Static: it never moves
        return sop_scene(kind, "pile", p, int(p["frames"]), phases_for(int(p["frames"])), geometry=path,
                         collision=ground_for("pile_ground", nx, nz), collision_type=0)
    dop = new_dopnet("pile")
    pieces = packed_object(dop, "pieces", path)
    if p.get("impacts") and kind == "box3d":
        pieces = box3d_data(dop, pieces, "data", addimpact=1)
    ground = packed_object(dop, "ground", ground_for("pile_ground", nx, nz))
    last, _ = make_solver(kind, dop, merge(dop, [pieces, ground]), p)
    finish(dop, last)
    return Scene(dop, int(p["frames"]), phases_for(int(p["frames"])))


EDITS = {"none": None, "touch_v": "v@v = v@v;", "damp_v": "v@v *= 0.999;", "touch_P": "@P = @P;"}


@scenario("edit", "A pile with a SOP Solver before the physics solver that writes every point's v each step: touch_v "
          "writes the same value (does the skip survive?), damp_v changes it, none is the control (same Multiple "
          "Solver, no edit).",
          {"n": 20000, "frames": 240, "edit": "none"},
          sweep=[{"n": 3468, "frames": 80, "edit": e} for e in ("none", "touch_v", "damp_v")],
          kinds=DOP_KINDS)
def scene_edit(kind, p):
    n = int(p["n"])
    nx, ny, nz = pile_dims(n)
    dop = new_dopnet("edit")
    path, _ = lattice_geo("edit_pieces", nx, ny, nz)
    objs = merge(dop, [packed_object(dop, "pieces", path),
                       packed_object(dop, "ground", ground_for("edit_ground", nx, nz))])
    code = EDITS[p["edit"]]
    movers = [sop_solver(dop, code)] if code else []
    if kind == "box3d":
        physics = box3d_solver(dop, None)
        last = multisolver(dop, objs, movers + [physics])
    else:
        physics = create(dop, "bulletrbdsolver", "bullet_solver")
        last = create(dop, "gravity", "gravity")
        last.setInput(0, multisolver(dop, objs, movers + [physics]))
    finish(dop, last)
    return Scene(dop, int(p["frames"]), phases_for(int(p["frames"])))


def collider_mesh(nx, nz, res, attrs_vex):
    """A packed R x R grid with noise, a SOP's path: `attrs_vex` is the point wrangle that names and sets it."""
    geo = new_geo("collider_mesh")
    grid = create(geo, "grid")
    size = max(20.0, 2.0 * max(nx, nz))
    set_parm(grid, ["size"], (size, size))
    set_parm(grid, ["rows"], res)
    set_parm(grid, ["cols"], res)
    noise = create(geo, "attribwrangle", "noise")
    noise.setInput(0, grid)
    set_parm(noise, ["class"], 2)  # points: @P is a point attribute
    set_parm(noise, ["snippet"], "@P.y = 0.15 * noise(@P * 0.7);")
    pack = create(geo, "pack")
    pack.setInput(0, noise)
    attrs = create(geo, "attribwrangle", "attrs")
    attrs.setInput(0, pack)
    set_parm(attrs, ["snippet"], attrs_vex)
    display(attrs)
    return attrs.path()


def collider_mover():
    """The kinematic box swept back and forth: (its SOP path, its piece name). Named, so it is told from the ground
    where both are one input."""
    path, _ = packed_boxes("collider_mover", [
        {"size": (4, 1, 4), "center": (0, 1.0, 0), "attrs": {"active": 0, "animated": 1, "name": "mover"}}])
    return path, "mover"


COLLIDER_SWEEP = 'if (s@name == "{name}") @P.x = sin(@Time * 2.0) * 3.0;'


def collider_sop(kind, p, pieces, nx, nz):
    """The collider scene through a Solver SOP: the collider is the Collision input. The mesh is static, a concave
    shape made by Box3D Configure (Body Type Static, Default Shape Concave) or by Bullet's Collision Geometry
    Representation; the mover shares the input with the ground, Collision Type Animated, a wrangle on the input moving
    it every frame."""
    frames = int(p["frames"])
    phases = [("fall", 2, 48), ("after", 49, frames)]
    if p["type"] == "mesh":
        mesh = collider_mesh(nx, nz, int(p["res"]), 's@name = "mesh";')
        return sop_scene(kind, "collider", p, frames, phases, geometry=pieces, collision=mesh,
                         configure={3: [{"settings": {"bodytype": 0, "defaultshape": 3}}]},
                         collision_type=0, bullet={"collision_bullet_georep": "concave"})
    mover, mover_name = collider_mover()
    both = new_geo("collider_both")
    joined = create(both, "merge", "ground_and_mover")
    for i, source in enumerate((ground_for("collider_ground", nx, nz, name="ground"), mover)):
        node = create(both, "object_merge", f"source{i}")
        set_parm(node, ["objpath1"], source)
        joined.setInput(i, node)
    display(joined)
    return sop_scene(kind, "collider", p, frames, phases, geometry=pieces, collision=joined.path(),
                     edits={3: COLLIDER_SWEEP.format(name=mover_name)}, collision_type=1)


@scenario("collider", "A pile dropped onto a big static triangle mesh (bullet_georep concave, R x R grid with "
          "noise), or onto a kinematic box swept back and forth (animated) with the pile around it. In the Solver SOP "
          "the mesh is a Collision input that Box3D Configure makes a static concave one, and the sweep a wrangle "
          "moving the kinematic box on the Collision input.",
          {"n": 8000, "frames": 120, "type": "mesh", "res": 400},
          sweep=[{"type": "mesh", "res": 200, "n": 3174, "frames": 80},
                 {"type": "mesh", "res": 350, "n": 1944, "frames": 80},
                 {"type": "animated", "n": 3174, "frames": 80}])
def scene_collider(kind, p):
    n = int(p["n"])
    nx, ny, nz = pile_dims(n, 6)
    path, _ = lattice_geo("collider_pieces", nx, ny, nz)
    if kind in SOP_KINDS:
        return collider_sop(kind, p, path, nx, nz)
    dop = new_dopnet("collider")
    objs = [packed_object(dop, "pieces", path)]
    if p["type"] == "mesh":
        mesh = collider_mesh(nx, nz, int(p["res"]), 's@name = "mesh";\ni@active = 0;\ni@animated = 0; '
                             's@bullet_georep = "concave";\nv@v = {0, 0, 0};\nv@w = {0, 0, 0};')
        objs.append(packed_object(dop, "mesh", mesh))
        merged = merge(dop, objs)
        last, _ = make_solver(kind, dop, merged, p)
    else:
        objs.append(packed_object(dop, "ground", ground_for("collider_ground", nx, nz)))
        mover_path, mover_name = collider_mover()
        objs.append(packed_object(dop, "mover", mover_path))
        merged = merge(dop, objs)
        # By the piece's name, not the SOP Solver's Group: a Group of "mover" matches no object and leaves it still
        mover = sop_solver(dop, COLLIDER_SWEEP.format(name=mover_name))
        if kind == "box3d":
            physics = box3d_solver(dop, None)
            last = multisolver(dop, merged, [mover, physics])
        else:
            physics = create(dop, "bulletrbdsolver", "bullet_solver")
            last = create(dop, "gravity", "gravity")
            last.setInput(0, multisolver(dop, merged, [mover, physics]))
    finish(dop, last)
    return Scene(dop, int(p["frames"]), [("fall", 2, 48), ("after", 49, int(p["frames"]))])


@scenario("animated", "N kinematic boxes (animated 1) moved by a SOP Solver every step, with 200 dynamic boxes "
          "falling onto them: the cost of following animated pieces. In the Solver SOP the kinematic boxes are the "
          "Collision input (Collision Type Animated), moved by a wrangle on it.",
          {"n": 5000, "frames": 96},
          sweep=[{"n": 24400}])
def scene_animated(kind, p):
    n = int(p["n"])
    side = max(1, math.ceil(math.sqrt(n)))
    geo = new_geo("animated_geo")
    pts = create(geo, "attribwrangle", "points")
    set_parm(pts, ["class"], 0)
    set_parm(pts, ["snippet"], (
        'addpointattrib(0, "name", "");\naddpointattrib(0, "active", 0);\naddpointattrib(0, "animated", 1);\n'
        f"for (int i = 0; i < {n}; i++) {{ int pt = addpoint(0, set((i % {side}) * 1.2 - {side} * 0.6, 1.0, "
        f"(i / {side}) * 1.2 - {side} * 0.6));\n setpointattrib(0, \"name\", pt, sprintf(\"a%d\", i)); }}"))
    box = create(geo, "box")
    set_parm(box, ["size"], (1.0, 0.5, 1.0))
    copy = copy_packed(geo, box, pts)
    drops_path, _ = lattice_geo("animated_drops", 14, 15, 1, size=0.5)
    move = "if (i@animated == 1) @P.y = 1.0 + 0.3 * sin(@Time * 3.0 + @ptnum * 0.1);"
    if kind in SOP_KINDS:
        return sop_scene(kind, "animated", p, int(p["frames"]), [("fall", 2, 48), ("after", 49, int(p["frames"]))],
                         geometry=drops_path, collision=copy.path(), edits={3: move}, collision_type=1)
    dop = new_dopnet("animated")
    objs = merge(dop, [packed_object(dop, "movers", copy.path()),
                       packed_object(dop, "drops", drops_path)])
    mover = sop_solver(dop, move)
    try:
        set_parm(mover, ["group", "objects"], "movers")
    except SetupError:
        pass
    if kind == "box3d":
        physics = box3d_solver(dop, None)
        last = multisolver(dop, objs, [mover, physics])
    else:
        physics = create(dop, "bulletrbdsolver", "bullet_solver")
        last = create(dop, "gravity", "gravity")
        last.setInput(0, multisolver(dop, objs, [mover, physics]))
    finish(dop, last)
    return Scene(dop, int(p["frames"]), [("fall", 2, 48), ("after", 49, int(p["frames"]))])


# ---------------------------------------------------------------------------
# Constraints
# ---------------------------------------------------------------------------

# type -> (constraint node, its parameters, primitive attributes on every line, solvers that have it)
JOINT_TYPES = {
    "glue": ("glueconrel", {"strength": 1e12}, {}, ALL_KINDS),
    "hard_pos": ("hardconrel", {}, {"constraint_type": "position"}, ALL_KINDS),
    "hard_all": ("hardconrel", {}, {"constraint_type": "all"}, ALL_KINDS),
    "spring": ("springconrel", {}, {}, ALL_KINDS),
    "soft": ("bulletsoftconrel", {}, {}, ALL_KINDS),
    # Bullet makes no joint for a Cone Twist line without constraint_type all
    "conetwist": ("conetwistconrel", {}, {"constraint_type": "all"}, ALL_KINDS),
    "weld": ("box3d_weldconrel", {}, {}, BOX3D_KINDS),
    "weld_breakable": ("box3d_weldconrel", {"breakable": 1, "force_threshold": 1e9, "torque_threshold": 1e9}, {},
                       BOX3D_KINDS),
    "spherical": ("box3d_sphericalconrel", {}, {}, BOX3D_KINDS),
    "revolute": ("box3d_revoluteconrel", {}, {}, BOX3D_KINDS),
    "prismatic": ("box3d_prismaticconrel", {}, {}, BOX3D_KINDS),
    "distance": ("box3d_distanceconrel", {}, {}, BOX3D_KINDS),
}

# type -> (the joint's name in the Solver SOP's parameters (`<name>_strength`, `<name>_dataname`), its Data Name, which
# a line's constraint_name has to match). Box3D's own joints are written by Box3D Constraint Properties (a type of
# CONSTRAINT_TYPE_MENU, whose menu has the same names), SideFX's have no such node and are set on the solver.
SOP_JOINTS = {
    "glue": ("glue", "Glue"), "hard_pos": ("hard", "Hard"), "hard_all": ("hard", "Hard"),
    "spring": ("spring", "Spring"), "soft": ("soft", "Soft"), "conetwist": ("conetwist", "ConeTwist"),
    "weld": ("weld", "Weld"), "weld_breakable": ("weld", "Weld"), "spherical": ("spherical", "Spherical"),
    "revolute": ("revolute", "Revolute"), "prismatic": ("prismatic", "Prismatic"), "distance": ("distance", "Distance"),
}


def layout_vex(layout, n, length=20):
    """(the points' VEX, the links' VEX) for `layout`: chains (`length` hanging links each), grid (a pinned-corner sheet
    with a joint to every neighbour) or pairs (one fixed box and one hanging from it). The links' VEX calls
    link(i, j, position) once per joint."""
    if layout == "chains":
        count = max(1, n // length)
        bodies = (f"for (int c = 0; c < {count}; c++) for (int l = 0; l < {length}; l++) "
                  "{ int pt = addpoint(0, set(c * 1.0, 40.0 - l * 0.5, 0));\n"
                  f'setpointattrib(0, "name", pt, sprintf("p%d", c * {length} + l));\n'
                  'setpointattrib(0, "active", pt, l == 0 ? 0 : 1); }')
        links = (f"for (int c = 0; c < {count}; c++) for (int l = 0; l < {length - 1}; l++) "
                 f"link(c * {length} + l, c * {length} + l + 1, set(c * 1.0, 40.0 - l * 0.5 - 0.25, 0));")
        return bodies, links
    if layout == "grid":
        side = max(2, round(math.sqrt(n)))
        bodies = (f"for (int a = 0; a < {side}; a++) for (int b = 0; b < {side}; b++) "
                  "{ int pt = addpoint(0, set(a * 0.5, 6.0, b * 0.5));\n"
                  f'setpointattrib(0, "name", pt, sprintf("p%d", a * {side} + b));\n'
                  f"setpointattrib(0, \"active\", pt, ((a == 0 || a == {side - 1}) && (b == 0 || b == {side - 1})) "
                  "? 0 : 1); }")
        links = (f"for (int a = 0; a < {side}; a++) for (int b = 0; b < {side}; b++) {{\n"
                 f"  if (a + 1 < {side}) link(a * {side} + b, (a + 1) * {side} + b, set(a * 0.5 + 0.25, 6.0, b * 0.5));\n"
                 f"  if (b + 1 < {side}) link(a * {side} + b, a * {side} + b + 1, set(a * 0.5, 6.0, b * 0.5 + 0.25));\n}}")
        return bodies, links
    if layout == "pairs":
        pairs = max(1, n // 2)
        side = max(1, math.ceil(math.sqrt(pairs)))
        bodies = (f"for (int k = 0; k < {pairs}; k++) {{ vector o = set((k % {side}) * 1.5, 6.0, (k / {side}) * 1.5);\n"
                  "int a = addpoint(0, o);\nint b = addpoint(0, o - {0, 0.5, 0});\n"
                  'setpointattrib(0, "name", a, sprintf("p%d", 2 * k));\nsetpointattrib(0, "active", a, 0);\n'
                  'setpointattrib(0, "name", b, sprintf("p%d", 2 * k + 1)); }')
        links = (f"for (int k = 0; k < {pairs}; k++) link(2 * k, 2 * k + 1, "
                 f"set((k % {side}) * 1.5, 5.75, (k / {side}) * 1.5));")
        return bodies, links
    raise SetupError(f"unknown joint layout {layout}")


def joint_scene_geo(tag, layout, n, line_attrs, constraint_name, dynamic, length=20):
    """(the bodies' packed SOP path, the constraint network's SOP path, the body count)."""
    bodies_vex, links_vex = layout_vex(layout, n, length)
    geo = new_geo(tag + "_bodies")
    pts = create(geo, "attribwrangle", "points")
    set_parm(pts, ["class"], 0)
    set_parm(pts, ["snippet"], 'addpointattrib(0, "name", "");\naddpointattrib(0, "active", 1);\n' + bodies_vex)
    box = create(geo, "box")
    set_parm(box, ["size"], (0.4, 0.4, 0.4))
    copy = copy_packed(geo, box, pts)
    net_geo = new_geo(tag + "_network")
    net = create(net_geo, "attribwrangle", "network")
    set_parm(net, ["class"], 0)
    extra_decl = "".join(f'addprimattrib(0, "{k}", "");' for k in line_attrs)
    extra_set = "".join(f'setprimattrib(0, "{k}", pr, "{v}");' for k, v in line_attrs.items())
    set_parm(net, ["snippet"], (
        'addpointattrib(0, "name", "");\naddprimattrib(0, "constraint_name", "");' + extra_decl + "\n"
        "void link(int i; int j; vector pos) {\n"
        "  int p0 = addpoint(0, pos);\n  int p1 = addpoint(0, pos);\n"
        '  setpointattrib(0, "name", p0, sprintf("p%d", i));\n  setpointattrib(0, "name", p1, sprintf("p%d", j));\n'
        f'  int pr = addprim(0, "polyline", p0, p1);\n  setprimattrib(0, "constraint_name", pr, "{constraint_name}");'
        f"{extra_set}\n}}\n" + links_vex))
    out = net
    if dynamic:  # the geometry changes every frame, so the solver has to read the whole network again
        stamp = create(net_geo, "attribwrangle", "stamp")
        stamp.setInput(0, net)
        set_parm(stamp, ["class"], 0)
        set_parm(stamp, ["snippet"], "f@stamp = @Frame;")
        out = stamp
    display(out)
    return copy.path(), out.path()


def joint_kinds(p):
    return JOINT_TYPES[p["type"]][3]


# RBD Bullet Solver SOP's own settings per SideFX joint. Its Hard CFM / ERP are 1 (line attributes multiply them),
# which holds nothing, so they get the Hard DOP node's values.
BULLET_SOP_JOINTS = {
    "hard": {"hard_cfm": 0.0, "hard_erp": 0.2},
    "spring": {"usespring": 1},
}


# The SideFX joints whose Solver SOP settings differ enough from the DOP node's to change the scene: name -> DOP node.
SOP_DOP_DEFAULTS = {"soft": "bulletsoftconrel", "conetwist": "conetwistconrel"}


def set_dop_defaults(solver, name):
    """Gives a Solver SOP's `name` joint the DOP node's values, but for Rest Length (the scenario's). The SOPs' own are
    factors of line attributes, mostly 1: a Soft too weak to hold a chain, a 1 degree cone and, in Bullet's, soft Cone
    Twist limits too weak to hold a body."""
    templates = hou.nodeType(hou.dopNodeTypeCategory(), SOP_DOP_DEFAULTS[name]).parmTemplateGroup()
    numbers = (hou.parmTemplateType.Float, hou.parmTemplateType.Int, hou.parmTemplateType.Toggle,
               hou.parmTemplateType.Menu)
    for template in templates.entriesWithoutFolders():
        parm = solver.parmTuple(f"{name}_{template.name()}")
        if parm is not None and template.type() in numbers and template.name() != "restlength":
            default = template.defaultValue()
            parm.set(default if isinstance(default, tuple) else (default,))


def joints_sop(kind, p, parms, line_attrs):
    """The joints scene through a Solver SOP: the same bodies and lines (named for the joint's Data Name), the joint
    written by Box3D Constraint Properties (Box3D's joints: its Constraint Type and the settings the DOP node is
    given) or the solver's own parameters (SideFX's, which Constraint Properties does not have; Bullet's SOP has them
    all, Spring and Slider behind a toggle), Rest Length 0 as the DOP scene sets it. Soft and Cone Twist get the DOP node's values."""
    name, data_name = SOP_JOINTS[p["type"]]
    bodies, network = joint_scene_geo("joints", p["layout"], int(p["n"]), line_attrs, data_name, int(p["dynamic"]),
                                      int(p["length"]))
    joint = (name, dict(parms)) if name in CONSTRAINT_TYPE_MENU else None
    # the solver's parameters carry the joint's name: its Rest Length where it has one, and a SideFX joint's settings
    settings = {} if joint else {f"{name}_{k}": v for k, v in parms.items()}
    if name == "soft":
        # A Soft grid's corner joints stretch past the SOPs' default Distance Threshold of 1, which drops the sheet
        # (the DOP scene breaks nothing). The thresholds are still checked, and never passed.
        settings["constraint_distancethreshold1"] = 1e9
    frames = int(p["frames"])
    scene = sop_scene(kind, "joints", p, frames, [("moving", 2, 24), ("settling", 25, 100), ("settled", 101, frames)],
                      geometry=bodies, constraints=network, joint=joint, settings=settings,
                      bullet=BULLET_SOP_JOINTS.get(name),
                      optional={f"{name}_restlength": float(p["restlength"])})
    if name in SOP_DOP_DEFAULTS:
        set_dop_defaults(scene.sop, name)
    return scene


@scenario("joints", "One joint type on a layout: chains (`length` hanging links each), grid (a sheet pinned at its corners, "
          "a joint to every neighbour) or pairs (independent fixed + hanging boxes). Options: type (glue, hard_pos, "
          "hard_all, spring, soft, conetwist run in both solvers; weld, weld_breakable, spherical, revolute, "
          "prismatic, distance in the Box3D solvers only), layout, n (bodies), length (chain links), restlength (SideFX nodes; 0 holds the anchors where they are), dynamic 1 (network rewritten every frame). In the Solver SOP "
          "Box3D's own joints go through Box3D Constraint Properties, SideFX's are set on the solver, breaks 0 turns its "
          "Break Thresholds off.",
          {"type": "hard_all", "layout": "chains", "n": 20000, "frames": 200, "dynamic": 0, "length": 20, "restlength": 0.0},
          sweep=[{"layout": "chains", "n": 11200}, {"layout": "grid", "n": 3249}, {"layout": "pairs", "n": 15000}],
          kinds_for=joint_kinds)
def scene_joints(kind, p):
    node_type, parms, line_attrs, _ = JOINT_TYPES[p["type"]]
    if kind in SOP_KINDS:
        return joints_sop(kind, p, parms, line_attrs)
    dop = new_dopnet("joints")
    conrel = create(dop, node_type, "joint0")
    for name, value in parms.items():
        set_parm(conrel, [name], value)
    # SideFX's Rest Length defaults to 1: anchors that start closer are pulled apart to it, which tears a chain
    # with 0.5 links apart in both solvers. 0 holds the anchors where they start.
    if conrel.parm("restlength") is not None:
        conrel.parm("restlength").set(float(p["restlength"]))
    cname = parm_value(conrel, ["dataname", "data_name", "DataName"], "joint0")
    bodies, network = joint_scene_geo("joints", p["layout"], int(p["n"]), line_attrs, cname, int(p["dynamic"]),
                                       int(p["length"]))
    obj = packed_object(dop, "pieces", bodies)
    net = create(dop, "constraintnetwork", "constraint_network")
    net.setInput(0, obj)
    set_parm(net, ["soppath", "constraintsoppath", "geosoppath"], network)
    net.setInput(1, conrel)
    last, _ = make_solver(kind, dop, net, p)
    finish(dop, last)
    frames = int(p["frames"])
    return Scene(dop, frames, [("moving", 2, 24), ("settling", 25, 100), ("settled", 101, frames)])


# ---------------------------------------------------------------------------
# Glue, compounds, fracture
# ---------------------------------------------------------------------------


@scenario("wall", "A brick wall (W x H bricks) glued to each neighbour, a heavy box thrown at it: at rest, the hit, the "
          "debris. Options: w, h, strength (Glue; the default holds the wall intact, a low one makes it fall apart by itself), group (bricks per glued block; 0 = one block), compound 0|1 (Box3D's "
          "Glue as One Body).",
          {"w": 80, "h": 40, "strength": 1e8, "group": 0, "frames": 120},
          sweep=[{"w": 210, "h": 105, "compound": 1}, {"w": 210, "h": 105, "compound": 0},
                 {"w": 130, "h": 65, "group": 5, "compound": 1}])
def scene_wall(kind, p):
    return build_wall(kind, p)


def build_wall(kind, p):
    """The brick wall of `wall`: bricks glued to each neighbour (SideFX Glue)."""
    w, h, group = int(p["w"]), int(p["h"]), int(p["group"])
    sop = kind in SOP_KINDS
    dop = None if sop else new_dopnet("wall")
    geo = new_geo("wall_bricks")
    pts = create(geo, "attribwrangle", "points")
    set_parm(pts, ["class"], 0)
    set_parm(pts, ["snippet"], (
        'addpointattrib(0, "name", "");\naddpointattrib(0, "active", 1);\n'
        f"for (int a = 0; a < {w}; a++) for (int b = 0; b < {h}; b++) {{ "
        f"int pt = addpoint(0, set(a * 1.0 - {w} * 0.5, 0.25 + b * 0.5, 0));\n"
        f'setpointattrib(0, "name", pt, sprintf("p%d", a * {h} + b)); }}'))
    box = create(geo, "box")
    set_parm(box, ["size"], (1.0, 0.5, 0.5))
    copy = copy_packed(geo, box, pts)
    glue = None if sop else create(dop, "glueconrel", "glue")
    if glue is not None:
        set_parm(glue, ["strength"], float(p["strength"]))
    net_geo = new_geo("wall_network")
    net = create(net_geo, "attribwrangle", "network")
    set_parm(net, ["class"], 0)
    skip_h = f"&& (a + 1) % {group} != 0" if group else ""
    skip_v = f"&& (b + 1) % {group} != 0" if group else ""
    cname = "Glue" if sop else parm_value(glue, ["dataname", "data_name", "DataName"], "Glue")
    set_parm(net, ["snippet"], (
        'addpointattrib(0, "name", "");\naddprimattrib(0, "constraint_name", "");\n'
        "void link(int i; int j; vector pos) {\n"
        "  int p0 = addpoint(0, pos);\n  int p1 = addpoint(0, pos);\n"
        '  setpointattrib(0, "name", p0, sprintf("p%d", i));\n  setpointattrib(0, "name", p1, sprintf("p%d", j));\n'
        f'  int pr = addprim(0, "polyline", p0, p1);\n  setprimattrib(0, "constraint_name", pr, "{cname}");\n}}\n'
        f"for (int a = 0; a < {w}; a++) for (int b = 0; b < {h}; b++) {{\n"
        f"  if (a + 1 < {w} {skip_h}) link(a * {h} + b, (a + 1) * {h} + b, set(a * 1.0 - {w} * 0.5 + 0.5, 0.25 + b * 0.5, 0));\n"
        f"  if (b + 1 < {h} {skip_v}) link(a * {h} + b, a * {h} + b + 1, set(a * 1.0 - {w} * 0.5, 0.5 + b * 0.5, 0));\n}}"))
    display(net)
    # `wait` frames of the wall standing before the ball arrives (30 m/s is 1.25 m a frame)
    wait = int(p.get("wait", 0))
    ball_center = (0, h * 0.25, 25 + 1.25 * wait)
    frames = int(p["frames"])
    phases = ([("rest", 2, 15), ("stand", 16, 15 + wait), ("hit", 16 + wait, 40 + wait),
               ("debris", 41 + wait, frames)] if wait else [("rest", 2, 15), ("hit", 16, 40), ("debris", 41, frames)])
    # The ball joins the bricks in one object in every kind, as the Solver SOP has a single pieces object: written
    # back alone, the ball still makes the cache copy the whole wall's geometry. In the Box3D SOP Box3D Configure gives
    # it its velocity, in the others it is the ball's v.
    ball_attrs = {"active": 1} if kind == SOP else {"active": 1, "v": (0.0, 0.0, -30.0)}
    ball_path, ball_names = packed_boxes("wall_ball", [{"size": (2, 2, 2), "center": ball_center,
                                                        "attrs": ball_attrs}])
    pieces = new_geo("wall_pieces")
    joined = create(pieces, "merge", "bricks_and_ball")
    for i, source in enumerate((copy.path(), ball_path)):
        node = create(pieces, "object_merge", f"source{i}")
        set_parm(node, ["objpath1"], source)
        joined.setInput(i, node)
    display(joined)
    if sop:  # the ground collides
        return sop_scene(kind, "wall", p, frames, phases, geometry=joined.path(), constraints=net.path(),
                         collision=ground_for("wall_ground", w, w),
                         configure={0: [{"group": f"@name={ball_names[0]}", "settings": {"v": (0.0, 0.0, -30.0)}}]},
                         collision_type=0, settings={"glue_strength": float(p["strength"])})
    bricks = packed_object(dop, "bricks", joined.path(), keep_velocity=True)
    ground = packed_object(dop, "ground", ground_for("wall_ground", w, w))
    cnet = create(dop, "constraintnetwork", "constraint_network")
    cnet.setInput(0, merge(dop, [bricks, ground]))
    set_parm(cnet, ["soppath", "constraintsoppath", "geosoppath"], net.path())
    cnet.setInput(1, glue)
    last, _ = make_solver(kind, dop, cnet, p)
    finish(dop, last)
    return Scene(dop, frames, phases)


@scenario("fracture", "A cube fractured by Voronoi Fracture (Points from Volume, Particle Separation `sep`), every piece glued to "
          "its neighbours by the fracture's own constraints, dropped on the ground: the pieces go through the Box3D "
          "Solver DOP or RBD Bullet Solver (packed by Assemble, a Constraint Network with a Glue node) or through the "
          "Solver SOPs (box3dsop, bulletsop), whose Break Thresholds are in their frame time. Options: sep (smaller = more pieces), strength (Glue; the default holds "
          "the cube whole), compound 0|1 (Box3D's Glue as One Body), breaknames (the Solver SOP's Break Thresholds' "
          "Constraint Names; `Glue` makes the break check look at every constraint), updates 1 (the Solver SOPs' Enable "
          "Attribute Update from SOPs, copying `strength` onto every constraint each step).",
          {"sep": 0.1, "strength": 1e9, "compound": 1, "frames": 60, "breaknames": ""},
          sweep=[{"sep": 0.0415, "compound": 1}, {"sep": 0.0415, "compound": 0}])
def scene_fracture(kind, p):
    geo = new_geo("fracture")
    box = create(geo, "box", "box")
    xf = create(geo, "xform", "xf")
    xf.setInput(0, box)
    set_parm(xf, ["rx"], 45)
    set_parm(xf, ["ty"], 3)
    pfv = create(geo, "pointsfromvolume", "pfv")
    pfv.setInput(0, xf)
    set_parm(pfv, ["jitterscale"], 1.0)
    set_parm(pfv, ["particlesep"], float(p["sep"]))
    fracture = create(geo, "voronoifracture", "fracture")
    fracture.setInput(0, xf)
    fracture.setInput(1, pfv)
    # Voronoi's constraints have no constraint_name or strength: every solver gets the same. The DOP solvers read the
    # strength from the Glue node, the Solver SOPs from the lines (it multiplies the solver's Glue Strength, 1).
    glue = create(geo, "attribwrangle", "glue_name")
    glue.setInput(0, fracture, 1)
    set_parm(glue, ["class"], "primitive")
    frames = int(p["frames"])
    phases = [("fall", 2, 18), ("land", 19, 40), ("settled", 41, frames)]
    if kind in SOP_KINDS:
        set_parm(glue, ["snippet"], 's@constraint_name = "Glue";\nf@strength = %r;' % float(p["strength"]))
        solver = create(geo, "box3d_solver" if kind == SOP else "rbdbulletsolver", "solver")
        solver.setInput(0, fracture, 0)
        solver.setInput(1, glue)
        display(solver)
        set_parm(solver, ["useground"], 1)
        if kind == SOP and p.get("compound") is not None:
            set_parm(solver, ["gluecompound"], p["compound"])
        if p.get("breaks") is not None:  # SOP_OPTIONS' Break Thresholds toggle: this scene makes its own solver
            set_parm(solver, ["enable_constraintbreaks"], p["breaks"])
        if p.get("breaknames"):
            set_parm(solver, ["constraint_names1"], str(p["breaknames"]))
        if p.get("updates"):  # Enable Attribute Update from SOPs: a SOP Solver over the whole network every step
            set_parm(solver, ["enable_constraintupdates"], 1)
            set_parm(solver, ["constraint_attributes"], "strength")
        inner = [c for c in solver.allSubChildren() if c.type().name() == "dopnet"]
        if not inner:
            raise SetupError("the solver SOP has no DOP network inside")
        return Scene(inner[0], frames, phases, sop=solver)
    set_parm(glue, ["snippet"], 's@constraint_name = "Glue";')
    asm = create(geo, "assemble", "pieces")
    asm.setInput(0, fracture, 0)
    set_parm(asm, ["pack_geo", "packgeo", "pack"], 1)
    display(asm)
    dop = new_dopnet("fracture")
    pieces = packed_object(dop, "pieces", asm.path())
    ground = packed_object(dop, "ground", ground_for("fracture_ground", 1, 1))
    conrel = create(dop, "glueconrel", "glue")
    set_parm(conrel, ["strength"], float(p["strength"]))
    net = create(dop, "constraintnetwork", "constraint_network")
    net.setInput(0, merge(dop, [pieces, ground]))
    set_parm(net, ["soppath", "constraintsoppath", "geosoppath"], glue.path())
    net.setInput(1, conrel)
    last, _ = make_solver(kind, dop, net, p)
    finish(dop, last)
    return Scene(dop, frames, phases)


@scenario("breaking", "`fracture` with a Glue Strength the landing breaks, so the cube comes apart: constraints breaking, "
          "Glue as One Body splitting up, the broken lines written back. At Strength 100 it breaks partly (at their default "
          "substeps Box3D breaks somewhat more of it than Bullet), at 1 every piece comes loose in both.",
          {"sep": 0.085, "strength": 100.0, "compound": 1, "frames": 60, "breaknames": ""},
          sweep=[{"compound": 1}, {"compound": 0}, {"strength": 1.0, "sep": 0.108}])
def scene_breaking(kind, p):
    return scene_fracture(kind, p)


def merge_sops(tag, paths):
    """A SOP object that merges the SOPs at `paths`: its merge's path."""
    geo = new_geo(tag)
    joined = create(geo, "merge", "merged")
    for i, source in enumerate(paths):
        node = create(geo, "object_merge", f"source{i}")
        set_parm(node, ["objpath1"], source)
        joined.setInput(i, node)
    display(joined)
    return joined.path()


@scenario("sticky", "A pile of N boxes dropped onto the ground whose pieces stick to what they hit "
          "(minstickycollisionimpulse): each landing makes Glue lines in the solver's constraint network. Options: "
          "impulse (the least impulse that sticks; -1 is off, the baseline), points (the most lines per pair), "
          "objects (the most other pieces a piece sticks to; 0 is any number). The network holds one Glue line between "
          "two boxes far from the pile, so it has a Glue kind to write to. Bullet's sticking is its Sticky Collisions "
          "toggle, which the scene turns on where the impulse is 0 or more. Box3D also sticks some side contacts that "
          "Bullet does not (about a tenth more lines), so the work is close, not equal. `impulse=-1` is the baseline without sticking, in which Bullet is "
          "several times slower (the pile keeps churning), so it wants a smaller n.",
          {"n": 24000, "frames": 80, "impulse": 0.0, "points": 1, "objects": 0},
          sweep=[{}, {"n": 19000, "points": 4}])
def scene_sticky(kind, p):
    n, frames = int(p["n"]), int(p["frames"])
    impulse, points, objects = float(p["impulse"]), int(p["points"]), int(p["objects"])
    nx, ny, nz = pile_dims(n)
    # What every piece carries (the box pieces' own, as Box3D Configure writes them); the ground and the two boxes of the
    # Glue line never ask
    never = {"minstickycollisionimpulse": -1.0, "maxstickycollisionpoints": 1, "stickycollisionignore": ""}
    # (`active` is set: merged with the anchors, which have it, a piece without it would be 0)
    path, _ = lattice_geo("sticky_pieces", nx, ny, nz, extra=(
        'setpointattrib(0, "active", pt, 1);\n'
        f'setpointattrib(0, "minstickycollisionimpulse", pt, {impulse!r});\n'
        f'setpointattrib(0, "maxstickycollisionpoints", pt, {points});\n'
        f'setpointattrib(0, "maxstickycollisionobjects", pt, {objects});\n'
        'setpointattrib(0, "stickycollisionignore", pt, "");'))
    width = max(40.0, 2.0 * max(nx, nz) + 6.0)
    ax, az = -(width / 2 - 2.0), -(width / 2 - 2.0)
    anchors, names = packed_boxes("sticky_anchors", [
        {"size": (1, 1, 1), "center": (ax, 0.5, az), "attrs": dict(never, active=0, name="anchor0")},
        {"size": (1, 1, 1), "center": (ax + 1, 0.5, az), "attrs": dict(never, active=1, name="anchor1")}])
    net_geo = new_geo("sticky_network")
    net = create(net_geo, "attribwrangle", "network")
    set_parm(net, ["class"], 0)
    where = f"set({ax + 0.5!r}, 0.5, {az!r})"
    set_parm(net, ["snippet"], (
        'addpointattrib(0, "name", "");\naddprimattrib(0, "constraint_name", "");\n'
        f"int p0 = addpoint(0, {where});\nint p1 = addpoint(0, {where});\n"
        f'setpointattrib(0, "name", p0, "{names[0]}"); setpointattrib(0, "name", p1, "{names[1]}");\n'
        'int pr = addprim(0, "polyline", p0, p1);\nsetprimattrib(0, "constraint_name", pr, "Glue");'))
    display(net)
    pieces = merge_sops("sticky_all", [path, anchors])
    # (named: two pieces with one name are one anchor, and a line to the ground would end at the other)
    ground = ground_for("sticky_ground", nx, nz, name="ground", **never)
    phases = [("fall", 2, 48), ("pile", 49, frames)]
    if kind in SOP_KINDS:
        scene = sop_scene(kind, "sticky", p, frames, phases, geometry=pieces, constraints=net.path(),
                          collision=ground, collision_type=0)
        if kind == BULLET_SOP and impulse >= 0:  # the toggle is on the solver inside the SOP
            set_parm(scene.dop.node("bulletrbdsolver1"), ["stickycollisions"], 1)
        return scene
    dop = new_dopnet("sticky")
    cnet = create(dop, "constraintnetwork", "constraint_network")
    cnet.setInput(0, merge(dop, [packed_object(dop, "pieces", pieces), packed_object(dop, "ground", ground)]))
    set_parm(cnet, ["soppath", "constraintsoppath", "geosoppath"], net.path())
    glue = create(dop, "glueconrel", "glue")
    set_parm(glue, ["strength"], 1e7)
    cnet.setInput(1, glue)
    last, solver = make_solver(kind, dop, cnet, p)
    if kind == "bullet" and impulse >= 0:
        set_parm(solver, ["stickycollisions"], 1)
    finish(dop, last)
    return Scene(dop, frames, phases)


PIN_TYPES = {"glue": 1, "hard": 2, "soft": 3}  # `__pin`'s values, as Bullet's pin solver reads them


@scenario("pins", "A pile of N boxes dropped onto the ground, a fraction of them pinned (`__pin`): each pin is a "
          "constraint line from the world in the solver's network, and a held piece has its velocity zeroed every step. "
          "Options: type glue|hard|soft, frac (the share of pieces pinned), mode hold (the same pieces pinned from frame "
          "1: lines made once, then only held) or waves (each piece pinned for `hold` frames of every `period`, at its "
          "own offset: lines made and released every frame, with Override Attributes from SOP on in the Box3D SOP, as "
          "Bullet's has it by default). Solver SOPs only: RBD Bullet Solver's pin solver is in its SOP.",
          {"n": 4000, "frames": 80, "type": "hard", "frac": 0.25, "mode": "hold", "period": 24, "hold": 12},
          sweep=[{}, {"mode": "waves"}],
          kinds=SOP_KINDS)
def scene_pins(kind, p):
    n, frames = int(p["n"]), int(p["frames"])
    pin, frac = PIN_TYPES[p["type"]], float(p["frac"])
    nx, ny, nz = pile_dims(n)
    path, _ = lattice_geo("pins_pieces", nx, ny, nz)
    chosen = f"rand(@ptnum + 0.5) < {frac!r}"
    if p["mode"] == "waves":
        period, hold = int(p["period"]), int(p["hold"])
        snippet = (f"int k = int(rand(@ptnum + 0.25) * {period});\n"
                   f"i@__pin = {chosen} && (int(@Frame) + k) % {period} < {hold} ? {pin} : 0;")
    else:  # not time dependent: the wrangle cooks once
        snippet = f"i@__pin = {chosen} ? {pin} : 0;"
    return sop_scene(kind, "pins", p, frames, [("fall", 2, 48), ("pile", 49, frames)], geometry=path,
                     collision=ground_for("pins_ground", nx, nz), collision_type=0, edits={0: snippet},
                     box3d={"overwritefromsop": 1} if p["mode"] == "waves" else None)


# ---------------------------------------------------------------------------
# Paths the pile scenes do not take
# ---------------------------------------------------------------------------


def ground_grid(tag, size, res=2):
    """A SOP grid (size x size, res x res points), as a static collider's geometry: its path."""
    geo = new_geo(tag)
    grid = create(geo, "grid")
    set_parm(grid, ["size"], (size, size))
    set_parm(grid, ["rows"], res)
    set_parm(grid, ["cols"], res)
    display(grid)
    return grid.path()


@scenario("objects", "N RBD Objects, one DOP object each (an RBD Point Object instancing a box on every point of a "
          "lattice), dropped onto a Static Object grid: the whole-object path, which the packed-point scenes never "
          "take. Per-object overhead shows here, not in the pile.",
          {"n": 2000, "frames": 120},
          sweep=[{"n": 1536}],
          kinds=DOP_KINDS)
def scene_objects(kind, p):
    n = int(p["n"])
    nx, ny, nz = pile_dims(n, ny=6)
    dop = new_dopnet("objects")
    geo = new_geo("objects_points")
    pts = create(geo, "attribwrangle", "lattice")
    set_parm(pts, ["class"], 0)
    set_parm(pts, ["snippet"], (
        f"for (int k = 0; k < {ny}; k++) for (int j = 0; j < {nz}; j++) for (int i = 0; i < {nx}; i++)\n"
        f"  addpoint(0, set(i - {nx} * 0.5 + 0.5, 0.6 + k * 1.05, j - {nz} * 0.5 + 0.5) "
        "+ 0.05 * (rand(set(i, j, k)) - 0.5));"))
    display(pts)
    box_geo = new_geo("objects_box")
    box = create(box_geo, "box")
    set_parm(box, ["size"], (0.8, 0.8, 0.8))
    display(box)
    objs = create(dop, "rbdpointobject", "objects")
    set_parm(objs, ["soppath"], pts.path())
    set_parm(objs, ["usegeo"], 1)
    set_parm(objs, ["geopath", "instancepath", "geometrypath", "instance"], box.path())
    ground = create(dop, "staticobject", "ground")
    set_parm(ground, ["soppath"], ground_grid("objects_ground", max(40.0, 2.0 * max(nx, nz) + 6.0)))
    last, _ = make_solver(kind, dop, merge(dop, [objs, ground]), p)
    finish(dop, last)
    return Scene(dop, int(p["frames"]), phases_for(int(p["frames"])))


@scenario("static", "A pile of N boxes dropped onto a Static Object made of SOP geometry (a noisy grid, res x res): "
          "motion none (still), move (the object's transform moves each frame) or deform (the geometry itself "
          "changes each frame, Animate Geometry on). Box3D builds the collider again when its shape changes (a rigid "
          "move is followed). In the Solver SOPs the grid is the Collision input (Box3D: Collide As Static Object; "
          "Bullet: a concave shape): Collision Type Static for none and Deforming for the others (a Transform SOP "
          "moves it for move).",
          {"n": 8000, "res": 200, "motion": "none", "frames": 120},
          sweep=[{"motion": "none", "n": 3468, "frames": 80}, {"motion": "move", "n": 3468, "frames": 80},
                 {"motion": "deform", "n": 5292, "frames": 80}])
def scene_static(kind, p):
    n, res, motion = int(p["n"]), int(p["res"]), p["motion"]
    nx, ny, nz = pile_dims(n)
    dop = None if kind in SOP_KINDS else new_dopnet("static")
    path, _ = lattice_geo("static_pieces", nx, ny, nz)
    pieces = None if kind in SOP_KINDS else packed_object(dop, "pieces", path)
    width = max(40.0, 2.0 * max(nx, nz) + 6.0)
    geo = new_geo("static_collider")
    grid = create(geo, "grid")
    set_parm(grid, ["size"], (width, width))
    set_parm(grid, ["rows"], res)
    set_parm(grid, ["cols"], res)
    wr = create(geo, "attribwrangle", "noise")
    set_parm(wr, ["class"], 2)
    # `deform` makes the surface ripple with the frame; the others hold it still
    ripple = " * sin(@Frame * 0.3)" if motion == "deform" else ""
    set_parm(wr, ["snippet"], f"@P.y += 0.3 * (noise(@P * 0.4) - 0.3){ripple};")
    wr.setInput(0, grid)
    display(wr)
    if kind in SOP_KINDS:
        collider = wr
        if motion == "move":
            collider = create(geo, "xform", "move")
            collider.setInput(0, wr)
            set_expression(collider, ["ty"], "0.4 * sin($FF * 0.2)")
            display(collider)
        return sop_scene(kind, "static", p, int(p["frames"]), phases_for(int(p["frames"])), geometry=path,
                         collision=collider.path(), collision_type=0 if motion == "none" else 2,
                         box3d={"collisionsource": 1}, bullet={"collision_bullet_georep": "concave"})
    ground = create(dop, "staticobject", "collider")
    set_parm(ground, ["soppath"], wr.path())
    if motion == "move":
        set_parm(ground, ["usetransform"], 1)
        set_expression(geo, ["ty"], "0.4 * sin($FF * 0.2)")
    elif motion == "deform":
        set_parm(ground, ["animategeo"], 1)
    last, _ = make_solver(kind, dop, merge(dop, [pieces, ground]), p)
    finish(dop, last)
    return Scene(dop, int(p["frames"]), phases_for(int(p["frames"])))


@scenario("churn", "A pile that loses and gains bodies every frame: `rate` boxes die each frame (Enable Aging with a "
          "staggered `life`, Reap Dead Points) and, with births 1, `rate` new boxes are made each frame by a SOP "
          "Solver. The cost of removing and creating bodies in a running scene. Box3D only.",
          {"n": 8000, "rate": 80, "births": 0, "frames": 100},
          sweep=[{"rate": 0}, {"rate": 80}, {"rate": 80, "births": 1}, {"rate": 400, "births": 1}],
          kinds=("box3d",))
def scene_churn(kind, p):
    n, rate, births = int(p["n"]), int(p["rate"]), int(p["births"])
    nx, ny, nz = pile_dims(n)
    dop = new_dopnet("churn")
    # piece number i dies on frame 2 + i // rate: its life, at 24 frames a second (a rate of 0 kills none)
    life_of = f"(2.0 + floor(n / {rate}.0)) / 24.0" if rate else "1.0e6"
    # An `id` keeps a body its own when the points around it die (without one the point number is the body, and every
    # death renumbers the points after it).
    life = ('addpointattrib(0, "life", 1.0e6);\naddpointattrib(0, "age", 0.0);\naddpointattrib(0, "id", 0); '
            f'setpointattrib(0, "life", pt, {life_of});\nsetpointattrib(0, "id", pt, n);')
    path, _ = lattice_geo("churn_pieces", nx, ny, nz, extra=life)
    pieces = packed_object(dop, "pieces", path)
    ground = packed_object(dop, "ground", ground_for("churn_ground", nx, nz, life=1.0e6, age=0.0))
    upstream = merge(dop, [pieces, ground])
    if births:
        ss = create(dop, "sopsolver", "emit")
        outs = [c for c in ss.children() if c.type().name() == "output"]
        if not outs:
            raise SetupError("the SOP Solver has no Output SOP to add births in front of")
        out = outs[0]
        src = ss.createNode("attribwrangle", "new_points")
        set_parm(src, ["class"], 0)
        set_parm(src, ["snippet"], (
            'addpointattrib(0, "name", "");\naddpointattrib(0, "active", 1);\naddpointattrib(0, "life", 1.0e6);\n'
            'addpointattrib(0, "age", 0.0);\naddpointattrib(0, "id", 0);\n'
            'if (npoints("op:../dop_geometry") > 50) '
            f"for (int i = 0; i < {rate}; i++) {{ "
            f"int pt = addpoint(0, set(({nx} - 2) * (rand(set(@Frame, i, 1)) - 0.5), {ny} + 6.0, "
            f"({nz} - 2) * (rand(set(@Frame, i, 2)) - 0.5)));\n"
            'setpointattrib(0, "name", pt, sprintf("n%d_%d", int(@Frame), i));\n'
            f'setpointattrib(0, "id", pt, 1000000 + int(@Frame) * {max(rate, 1)} + i);\n'
            f'setpointattrib(0, "life", pt, {max(1, n // max(rate, 1))} / 24.0); }}'))
        box = ss.createNode("box", "new_box")
        set_parm(box, ["size"], (0.8, 0.8, 0.8))
        copy = ss.createNode("copytopoints", "new_bodies")
        copy.setInput(0, box)
        copy.setInput(1, src)
        set_parm(copy, ["pack", "packgeo"], 1)
        set_parm(copy, ["targetattribs"], 1)
        set_parm(copy, ["applyattribs1"], "name active life age id")
        mrg = ss.createNode("merge", "with_new")
        mrg.setInput(0, out.input(0))
        mrg.setInput(1, copy)
        out.setInput(0, mrg)
        try:
            set_parm(ss, ["group", "objects"], "pieces")
        except SetupError:
            pass
    solver = box3d_solver(dop, None if births else upstream)
    set_parm(solver, ["enableaging"], 1)
    set_parm(solver, ["reapdead"], 1)
    finish(dop, multisolver(dop, upstream, [ss, solver]) if births else solver)
    frames = int(p["frames"])
    return Scene(dop, frames, [("fall", 2, 30), ("churn", 31, frames)])


# ---------------------------------------------------------------------------
# Shapes and features, as variants of the pile
# ---------------------------------------------------------------------------


@scenario("hulls", "The pile with convex hull pieces of different sizes (a polygon sphere of rows x cols points), "
          "for the cost of building and stepping hulls: look at `first` / frame 2 and Pre-Solve.",
          {"n": 2000, "frames": 120},
          sweep=[{"shape": "sphere:6x8", "n": 1200}, {"shape": "sphere:12x16", "n": 588},
                 {"shape": "sphere:24x32", "n": 176, "layers": 11}])
def scene_hulls(kind, p):
    return scene_pile(kind, p)


def feature_kinds(p):
    if p.get("forcedop"):
        return DOP_KINDS
    # Bullet has no such setting
    return BOX3D_KINDS if any(p.get(k) is not None for k in ("impacts", "exportshapes", "sleep")) else ALL_KINDS


@scenario("features", "The pile with one setting changed: Add Impact Data, Export Collision Shapes, gravity as a "
          "Force DOP (not in the Solver SOP), Substeps 4 (a larger pile: Bullet steps it faster), sleeping off. Box3D "
          "only where Bullet has no such setting.",
          {"n": 20000, "frames": 120, "shape": "box"},
          sweep=[{"n": 3468, "frames": 80, **setting}
                 for setting in ({}, {"impacts": 1}, {"exportshapes": 1}, {"forcedop": 1}, {"sleep": 0})]
          + [{"n": 6912, "frames": 80, "substeps": 4}],
          kinds_for=feature_kinds)
def scene_features(kind, p):
    return scene_pile(kind, p)


@scenario("concave", "A pile of jacks (three crossed bars) whose bodies have several hulls each: `georep` concave or "
          "compound, with bullet_groupconnected 1 (a hull per bar).",
          {"n": 588, "frames": 120, "georep": "concave"},
          sweep=[{"n": 588}])
def scene_concave(kind, p):
    n, frames = int(p["n"]), int(p["frames"])
    nx, ny, nz = pile_dims(n)
    path, _ = lattice_geo("concave_pieces", nx, ny, nz, "jack", 0.9, extra=(
        f'setpointattrib(0, "bullet_georep", pt, "{p["georep"]}"); setpointattrib(0, "bullet_groupconnected", pt, 1);'))
    if kind in SOP_KINDS:
        return sop_scene(kind, "concave", p, frames, phases_for(frames), geometry=path,
                         collision=ground_for("concave_ground", nx, nz), collision_type=0)
    dop = new_dopnet("concave")
    ground = packed_object(dop, "ground", ground_for("concave_ground", nx, nz))
    last, _ = make_solver(kind, dop, merge(dop, [packed_object(dop, "pieces", path), ground]), p)
    finish(dop, last)
    return Scene(dop, frames, phases_for(frames))


@scenario("heightfield", "A pile of N boxes dropped onto a HeightField (hills, one voxel per `spacing`), a Static Object in the "
          "DOP solvers, the Collision input (Collide As Static Object) in the Box3D Solver SOP and the Ground (Height "
          "Field) in RBD Bullet Solver SOP.",
          {"n": 2700, "spacing": 0.25, "frames": 80})
def scene_heightfield(kind, p):
    n, frames = int(p["n"]), int(p["frames"])
    nx, ny, nz = pile_dims(n)
    path, _ = lattice_geo("heightfield_pieces", nx, ny, nz)
    width = max(40.0, 2.0 * max(nx, nz) + 6.0)
    geo = new_geo("heightfield_ground")
    field = create(geo, "heightfield")
    set_parm(field, ["size"], (width, width))
    set_parm(field, ["gridspacing"], float(p["spacing"]))
    hills = create(geo, "volumewrangle", "hills")
    hills.setInput(0, field)
    set_parm(hills, ["snippet"], "@height = 0.5 * (sin(@P.x * 0.5) * cos(@P.z * 0.5) - 1);")
    display(hills)
    if kind == SOP:
        return sop_scene(kind, "heightfield", p, frames, phases_for(frames), geometry=path, collision=hills.path(),
                         collision_type=0, box3d={"collisionsource": 1})
    if kind == BULLET_SOP:  # Bullet's SOP takes a height field as its ground, not on the Collision input
        return sop_scene(kind, "heightfield", p, frames, phases_for(frames), geometry=path,
                         bullet={"useground": 2, "heighfield": hills.path()})
    dop = new_dopnet("heightfield")
    ground = create(dop, "staticobject", "ground")
    set_parm(ground, ["soppath"], hills.path())
    set_parm(ground, ["usetransform"], 1)
    set_menu_token(ground, ["mode"], "heightfield")  # Bullet falls through without it
    last, _ = make_solver(kind, dop, merge(dop, [packed_object(dop, "pieces", path), ground]), p)
    finish(dop, last)
    return Scene(dop, frames, phases_for(frames))


# ---------------------------------------------------------------------------
# Forces, emission, agents
# ---------------------------------------------------------------------------

# `pops` -> the POP nodes before the solver: (node type, its parameters)
POPS = {
    "force": [("popforce", {"force": (4.0, 0.0, 0.0), "amp": 5.0})],
    "wind": [("popwind", {"wind": (5.0, 0.0, 0.0), "airresist": 1.0, "amp": 3.0})],
    "drag": [("popdrag", {"airresist": 1.0}), ("popdragspin", {"spinresist": 1.0})],
}


@scenario("forces", "A pile of N boxes with POP nodes before the solver (the Solver SOPs' are in their FORCES, wired to "
          "PRESOLVE): `pops` force (POP Force with noise), wind (POP Wind with noise) or drag (POP Drag and POP Drag "
          "Spin).",
          {"n": 3468, "pops": "force", "frames": 80},
          sweep=[{"pops": "force", "n": 3888}, {"pops": "wind", "n": 3888}, {"pops": "drag", "n": 3468}])
def scene_forces(kind, p):
    n, frames = int(p["n"]), int(p["frames"])
    nx, ny, nz = pile_dims(n)
    path, _ = lattice_geo("forces_pieces", nx, ny, nz)

    def pop_nodes(parent):
        nodes = []
        for node_type, parms in POPS[p["pops"]]:
            node = create(parent, node_type)
            for name, value in parms.items():
                set_parm(node, [name], value)
            nodes.append(node)
        return nodes

    ground = ground_for("forces_ground", nx, nz)
    if kind in SOP_KINDS:
        scene = sop_scene(kind, "forces", p, frames, phases_for(frames), geometry=path, collision=ground,
                          collision_type=0)
        forces = scene.sop.node("dopnet/FORCES" if kind == SOP else "dopnet/forces")
        last = None
        for node in pop_nodes(forces):
            if last is not None:
                node.setInput(0, last)
            last = node
        forces.node("PRESOLVE").setInput(0, last)
        return scene
    dop = new_dopnet("forces")
    objs = merge(dop, [packed_object(dop, "pieces", path), packed_object(dop, "ground", ground)])
    pops = pop_nodes(dop)
    if kind == "box3d":
        last = multisolver(dop, objs, pops + [box3d_solver(dop, None)])
    else:
        last = create(dop, "gravity", "gravity")
        last.setInput(0, multisolver(dop, objs, pops + [create(dop, "bulletrbdsolver", "bullet_solver")]))
    finish(dop, last)
    return Scene(dop, frames, phases_for(frames))


def particle_floor(tag, width, spacing, radius, drift):
    """A SOP object of loose points (no primitives) on a square `width` across, `spacing` apart, their tops at y 0:
    (its path, the point count). pscale is the sphere's radius to both solvers, v (`drift` along x) their speed."""
    geo = new_geo(tag)
    res = max(2, math.ceil(width / spacing) + 1)
    grid = create(geo, "grid")
    set_parm(grid, ["size"], ((res - 1) * spacing,) * 2)
    set_parm(grid, ["rows"], res)
    set_parm(grid, ["cols"], res)
    points = create(geo, "add", "points_only")
    points.setInput(0, grid)
    set_parm(points, ["keep"], 1)
    attrs = create(geo, "attribwrangle", "attrs")
    attrs.setInput(0, points)
    set_parm(attrs, ["class"], 2)
    set_parm(attrs, ["snippet"], f"@P.y = {-radius!r};\nf@pscale = {radius!r};\nv@v = set({float(drift)!r}, 0, 0);")
    display(attrs)
    return attrs.path(), res * res


@scenario("particles", "A pile of N boxes dropped onto a floor of POP particles (points of a POP object, which the "
          "solvers take as spheres of radius pscale through the Merge's Collide relationship), no ground under them: "
          "the cost of thousands of point affectors. Options: spacing (between particles; smaller = more of them), "
          "radius (their pscale; at least half the spacing leaves no gaps), drift (their speed along x, so they move "
          "every step and carry the pile). DOP solvers only.",
          {"n": 3468, "spacing": 0.25, "radius": 0.25, "drift": 0.0, "frames": 80},
          sweep=[{"n": 1728, "spacing": 0.25}, {"n": 1728, "spacing": 0.25, "drift": 0.5},
                 {"n": 768, "spacing": 0.125, "radius": 0.125}],
          kinds=DOP_KINDS)
def scene_particles(kind, p):
    n, frames = int(p["n"]), int(p["frames"])
    nx, ny, nz = pile_dims(n)
    path, _ = lattice_geo("particles_pieces", nx, ny, nz)
    floor, _ = particle_floor("particles_floor", max(nx, nz) + 2.0, float(p["spacing"]), float(p["radius"]),
                              float(p["drift"]))
    dop = new_dopnet("particles")
    solved, _ = make_solver(kind, dop, packed_object(dop, "pieces", path), p)
    particles = create(dop, "popobject", "particles")
    pop = create(dop, "popsolver", "pop_solver")
    pop.setInput(0, particles)
    source = create(dop, "popsource", "source")  # every point born once, on the first frame, living past the run
    set_menu_token(source, ["emittype"], "allpoint")
    try:
        set_menu_token(source, ["usecontextgeo"], "none")
    except SetupError:
        pass
    set_parm(source, ["soppath"], floor)
    set_parm(source, ["life"], 1.0e4)
    set_parm(source, ["lifevar"], 0.0)
    set_menu_token(source, ["jitterbirthtime"], "none")
    set_parm(source, ["constantactivate"], 0)
    set_expression(source, ["impulseactiveate"], "$SF == 1")
    set_parm(source, ["inheritattrib"], "v pscale")
    pop.setInput(1, source)
    # Left Inputs Affect Right Inputs, the Merge's default: the particles collide with the pieces, one way
    finish(dop, merge(dop, [pop, solved], "particles_affect_pieces"))
    return Scene(dop, frames, phases_for(frames))


@scenario("emission", "Emit RBDs in the Solver SOPs (Box3D's and RBD Bullet Solver SOP): `rate` boxes thrown down at the "
          "ground every frame, so the last frame has rate x frames of them.",
          {"rate": 144, "frames": 60},
          kinds=SOP_KINDS)
def scene_emission(kind, p):
    rate, frames = int(p["rate"]), int(p["frames"])
    side = max(1, math.ceil(math.sqrt(rate)))
    # 24 m/s down is 1 m a frame, clear of the next frame's boxes, and 4 m apart the pile stays well below the emitters
    path, _ = lattice_geo("emission_source", side, 1, side, extra=(
        'setpointattrib(0, "P", pt, p * {4, 1, 4} + {0, 12, 0});\nsetpointattrib(0, "v", pt, {0, -24, 0}); '
        'setpointattrib(0, "rbdbullet_emit", pt, 1);'))
    geo = new_geo("emission")
    source = create(geo, "object_merge", "source")
    set_parm(source, ["objpath1"], path)
    solver = create(geo, "box3d_solver" if kind == SOP else "rbdbulletsolver", "solver")
    move = create(geo, "attribwrangle", "move_emitters")
    move.setInput(0, source)
    set_parm(move, ["class"], 2)
    set_parm(move, ["snippet"], "@P += (rand(@Frame) - 0.5) * {3, 0, 3};")
    solver.setInput(0, move)
    set_parm(solver, ["useground"], 1)
    set_parm(solver, ["useemission"], 1)
    display(solver)
    inner = [c for c in solver.allSubChildren() if c.type().name() == "dopnet"]
    if not inner:
        raise SetupError("the solver SOP has no DOP network inside")
    return Scene(inner[0], frames, [("start", 2, frames // 2), ("full", frames // 2 + 1, frames)], sop=solver)


@scenario("agents", "N crowd agents as ragdolls, dropped on the ground: SideFX's PinnedRagdolls example (27 bodies an "
          "agent) with a grid of agents and without its pins. Needs the Houdini examples.",
          {"n": 324, "frames": 80},
          kinds=DOP_KINDS)
def scene_agents(kind, p):
    n, frames = int(p["n"]), int(p["frames"])
    try:
        crowd, sim = load_crowd_example("PinnedRagdolls", kind)
        source, align = crowd.node("crowdsource"), crowd.node("align_agents")
        side = max(1, math.ceil(math.sqrt(n)))
        grid = create(crowd, "grid", "agent_points")
        set_menu_token(grid, ["orient"], "xy")  # align_agents lays the agents, and the grid, down along Z
        set_parm(grid, ["size"], ((side - 1) * 2.2 or 1.0,) * 2)
        set_parm(grid, ["rows"], side)
        set_parm(grid, ["cols"], side)
        points = create(crowd, "add", "points_only")  # Crowd Source scatters on a surface, and places one agent per point
        points.setInput(0, grid)
        set_parm(points, ["keep"], 1)
        source.setInput(1, points)
        set_parm(align, ["rx"], -90)
        set_parm(align, ["ty"], 3)
        crowd.node("EXTERNAL_CONSTRAINTS").setInput(0, create(crowd, "null", "no_pins"))
    except (hou.Error, AttributeError, StopIteration) as e:
        raise SetupError(f"the PinnedRagdolls example: {e}") from e
    return Scene(sim, frames, [("fall", 2, 24), ("landed", 25, frames)])
