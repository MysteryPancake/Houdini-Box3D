"""Helpers for the Houdini checks in run_tests.py: build small scenes from scratch, step them,
read results back. Runs inside hython (Houdini's Python); needs the Box3D plugin in the dso
folder (build.bat puts it there)."""

import math
import os
import re
import sys
import tempfile

import hou


class SetupError(Exception):
    """The scene could not be built (a node type or parameter name not found). Not a test
    failure: the message says what to fix in this script."""


class Result:
    PASS, FAIL, INFO, ERROR, SETUP, CRASH = "PASS", "FAIL", "INFO", "ERROR", "SETUP", "CRASH"

    def __init__(self, test, status, message):
        self.test, self.status, self.message = test, status, message


def hython_path():
    """The hython a runner starts its child processes with: the one in HFS, else this one."""
    hfs = os.environ.get("HFS")
    if hfs:
        for exe in ("hython.exe", "hython"):
            path = os.path.join(hfs, "bin", exe)
            if os.path.exists(path):
                return path
    return sys.executable


# ---------------------------------------------------------------------------
# Nodes and parameters
# ---------------------------------------------------------------------------


def create(parent, type_name, name=None):
    try:
        return parent.createNode(type_name, name) if name else parent.createNode(type_name)
    except hou.OperationFailed as e:
        raise SetupError(f"cannot create a '{type_name}' node in {parent.path()}: {e}")


# Every parameter set_parm has set in this process, as (node path, parameter name): checked at the end
# of the test by disabled_parm_notes().
_SET_PARMS = []


def _record(node, name):
    _SET_PARMS.append((node.path(), name))
    return name


def disabled_parm_notes():
    """Messages for parameters set_parm set that are still disabled once the test is built.
    Houdini ignores a disabled parameter (e.g. RBD Point Object's Geometry Path while its Use /
    Override menu is on Use Point Value), so setting it does nothing."""
    notes = []
    for path, name in dict.fromkeys(_SET_PARMS):
        parm = hou.parm(f"{path}/{name}")
        if parm is None:
            parm = (hou.parmTuple(f"{path}/{name}") or [None])[0]
        try:
            if parm is not None and parm.isDisabled():
                notes.append(f"{path}/{name}")
        except hou.Error:
            pass
    return notes


def set_parm(node, names, value):
    """Sets the first of `names` that exists. A tuple value sets a parameter tuple. Raises
    SetupError listing the node's parameters if none exists, so a wrong guess is easy to fix.
    A parameter that is disabled when the test finishes is reported (disabled_parm_notes)."""
    if isinstance(names, str):
        names = [names]
    for n in names:
        if isinstance(value, (tuple, list)):
            pt = node.parmTuple(n)
            if pt is not None and len(pt) == len(value):
                pt.deleteAllKeyframes()
                pt.set(value)
                return _record(node, n)
        else:
            p = node.parm(n)
            if p is not None:
                p.deleteAllKeyframes()  # a default expression (e.g. $FSTART) would otherwise win
                p.set(value)
                return _record(node, n)
            pt = node.parmTuple(n)
            if pt is not None and len(pt) == 1:
                pt.set((value,))
                return _record(node, n)
    available = ", ".join(sorted({pt.name() for pt in node.parmTuples()}))
    raise SetupError(
        f"{node.path()} ({node.type().name()}): no parameter named {' / '.join(names)}. "
        f"Its parameters are: {available}"
    )


def set_menu_token(node, names, token):
    """Sets the first of the menus `names` that exists to its item `token`. Raises SetupError listing
    the items if it has no such item."""
    for n in [names] if isinstance(names, str) else names:
        p = node.parm(n)
        if p is None:
            continue
        items = list(p.menuItems())
        if token not in items:
            raise SetupError(f"{node.path()}: menu '{n}' has no item '{token}'; items: {items}")
        p.deleteAllKeyframes()
        p.set(items.index(token) if p.parmTemplate().type() == hou.parmTemplateType.Menu else token)
        return n
    set_parm(node, names, 0)  # raises with the parameter list


def set_expression(node, names, expr):
    """Sets an HScript expression on the first of `names` that exists."""
    for n in [names] if isinstance(names, str) else names:
        p = node.parm(n)
        if p is not None:
            p.setExpression(expr, hou.exprLanguage.Hscript)
            return n
    set_parm(node, names, 0)  # raises with the parameter list


def parm_value(node, name):
    """The value of the parameter `name`; SetupError if the node has none."""
    p = node.parm(name)
    if p is None:
        raise SetupError(f"{node.path()} ({node.type().name()}): no parameter named {name}")
    return p.eval()


def display(node):
    node.setDisplayFlag(True)
    if hasattr(node, "setRenderFlag"):
        node.setRenderFlag(True)


def vex_value(v):
    if isinstance(v, str):
        return "s", f'"{v}"'
    if isinstance(v, bool) or isinstance(v, int):
        return "i", str(int(v))
    if isinstance(v, float):
        return "f", repr(v)
    if isinstance(v, (tuple, list)) and len(v) == 3:
        return "v", "set(%r, %r, %r)" % tuple(float(x) for x in v)
    raise ValueError(f"unsupported attribute value {v!r}")


# ---------------------------------------------------------------------------
# The scene saved for review
# ---------------------------------------------------------------------------


# The copy keep_scene made in this test, else empty: run_tests.py saves it as the test's .hip.
KEPT = []


def keep_scene():
    """For a test that clears or deletes its scene when done (several runs, or a large one): keeps a copy of the scene
    now, on its first frame (reopened, it cooks no further), as the .hip run_tests.py saves for review. The first copy
    in a test is the one kept; an empty scene is not kept."""
    if KEPT or not hou.node("/obj").children():
        return
    path = os.path.join(tempfile.mkdtemp(prefix="box3d_kept_"), "kept.hip")
    frame = hou.frame()
    hou.setFrame(hou.playbar.frameRange()[0])
    try:
        hou.hipFile.save(path, save_to_recent_files=False)
        KEPT.append(path)
    finally:
        hou.setFrame(frame)


# ---------------------------------------------------------------------------
# Geometry (SOP objects under /obj)
# ---------------------------------------------------------------------------


# Put before the names of the objects new_geo and new_dopnet make: bench.py builds one scene per solver into one hip
# file, "box3d_" and "bullet_".
OBJ_PREFIX = ""


def new_geo(name):
    geo = create(hou.node("/obj"), "geo", OBJ_PREFIX + name)
    for child in geo.children():  # some versions start a geo object with a File SOP
        child.destroy()
    return geo


# What a piece gets for an attribute it doesn't set (Bullet's meaning of a missing attribute).
ATTR_DEFAULTS = {"active": 1, "animated": 0, "v": (0.0, 0.0, 0.0), "w": (0.0, 0.0, 0.0), "life": 0.0, "age": 0.0}


def fitted_round_shape(pc):
    """What a box piece's sphere or capsule collider is when fitted to the box (bullet_georep sphere or capsule, Auto Fit
    on, as a missing bullet_autofit is): ("sphere", radius) or ("capsule", radius, half length of its straight part,
    box axis it runs along), else None. The fit (docs/agents/bodies.md, AutoFit): a sphere is centred on the bounds,
    through the farthest point (a corner); a capsule runs along the box axis nearest +Y, its radius through the
    farthest point from that axis, its caps ending at the bounds."""
    attrs = pc.get("attrs", {})
    rep, size = attrs.get("bullet_georep"), [0.5 * float(v) for v in pc["size"]]
    if rep not in ("sphere", "capsule") or not attrs.get("bullet_autofit", 1):
        return None
    if rep == "sphere":
        return ("sphere", math.sqrt(sum(v * v for v in size)))
    turn = hou.hmath.buildRotate(tuple(pc.get("rotate", (0, 0, 0))))
    axis = max(range(3), key=lambda k: abs(turn.at(k, 1)))
    radius = math.sqrt(sum(size[k] ** 2 for k in range(3) if k != axis))
    return ("capsule", radius, max(size[axis] - radius, 0.0), axis)


def _piece_geometry(geo, i, pc):
    """A piece's geometry: its box, or for a fitted sphere or capsule collider (fitted_round_shape) a mesh of that
    shape, which fits to the same collider, so the scene shows what the piece collides as."""
    shape = fitted_round_shape(pc)
    if shape is None:
        box = create(geo, "box", f"box{i}")
        set_parm(box, ["size"], tuple(pc["size"]))
        return box
    ball = create(geo, "sphere", f"{shape[0]}{i}")
    set_menu_token(ball, ["type"], "polymesh")
    # Few points, so the fit's hull of them is exact: cols a multiple of 4 puts points on the box's axes.
    set_parm(ball, ["cols"], 16)
    if shape[0] == "sphere":
        # Odd rows: the poles and the equator are on the sphere, so it fits to the same radius.
        set_parm(ball, ["rad"], (shape[1],) * 3)
        set_parm(ball, ["rows"], 25)
        return ball
    # Even rows, so no ring is on the equator and the two halves move apart alike. The rings nearest it are the
    # farthest from the axis: the sphere is sized for them to be at the radius, and moved apart for the caps to end
    # where the fitted capsule's do.
    rows = 10
    near = math.pi / (2 * (rows - 1))
    rad = shape[1] / math.cos(near)
    shift = max(shape[1] + shape[2] - rad, 0.0)
    set_parm(ball, ["rad"], (rad,) * 3)
    set_parm(ball, ["rows"], rows)
    stretch = create(geo, "attribwrangle", f"capsule_length{i}")
    stretch.setInput(0, ball)
    # The sphere's poles are on y: turned onto the capsule's axis (axes in cyclic order, a rotation, so the faces
    # still face out), each half moved out and the poles held at the caps' ends (for a short capsule the sized
    # sphere alone would reach past them).
    axis = "xyz"[shape[3]]
    end = shape[1] + shape[2]
    set_parm(stretch, ["snippet"], f"vector p = @P;\n@P = set(0, 0, 0);\n"
                                   f"@P.{axis} = sign(p.y) * min(abs(p.y) + {shift!r}, {end!r});\n"
                                   f"@P.{'xyz'[(shape[3] + 1) % 3]} = p.z;\n@P.{'xyz'[(shape[3] + 2) % 3]} = p.x;")
    return stretch


def packed_boxes(name, pieces, unwritten=()):
    """A SOP object of packed boxes, one packed primitive (and point) per piece.
    pieces: list of dicts with size (x, y, z), center (x, y, z), optional rotate (degrees) and
    attrs {point attribute: value}. A piece whose collider is a sphere or capsule fitted to its box is drawn as that
    shape (fitted_round_shape), which fits to the same collider. unwritten: attrs that something else will write
    (they still choose the geometry). Returns (sop_path, piece_names) with piece_names[i] the `name` of pieces[i]."""
    geo = new_geo(name)
    merge = create(geo, "merge")
    for i, pc in enumerate(pieces):
        box = _piece_geometry(geo, i, pc)
        xf = create(geo, "xform", f"place{i}")
        xf.setInput(0, box)
        set_parm(xf, ["r"], tuple(pc.get("rotate", (0, 0, 0))))
        set_parm(xf, ["t"], tuple(pc["center"]))
        merge.setInput(i, xf)
    asm = create(geo, "assemble")
    asm.setInput(0, merge)
    set_parm(asm, ["pack_geo"], 1)

    # Assemble names pieces itself; match them to our pieces by nearest centre.
    points = [(pt.attribValue("name"), pt.position()) for pt in asm.geometry().points()]
    if len(points) != len(pieces):
        raise SetupError(f"{asm.path()} made {len(points)} packed pieces, expected {len(pieces)}")
    names = []
    for pc in pieces:
        c = hou.Vector3(pc["center"])
        names.append(min(points, key=lambda p: (p[1] - c).length())[0])

    # Every piece gets every attribute any piece sets: VEX creates an attribute on all points
    # with a 0 default, so a value set on one piece alone would silently give the others 0
    # (active = 0 makes them static).
    attr_names = []
    for pc in pieces:
        for attr in pc.get("attrs", {}):
            if attr not in attr_names and attr not in unwritten:
                attr_names.append(attr)
    lines = []
    for pc, nm in zip(pieces, names):
        sets = []
        for attr in attr_names:
            val = pc.get("attrs", {}).get(attr, ATTR_DEFAULTS.get(attr))
            if val is None:
                raise ValueError(f"piece {nm} has no value for '{attr}' and there is no default for it")
            t, text = vex_value(val)
            sets.append(f"{t}@{attr} = {text};")
        if sets:
            lines.append(f'if (s@name == "{nm}") {{ {" ".join(sets)} }}')
    out = asm
    if lines:
        wr = create(geo, "attribwrangle", "attributes")
        wr.setInput(0, asm)
        set_parm(wr, ["snippet"], "\n".join(lines))
        out = wr
    display(out)
    return out.path(), names


def configure_node(geo, upstream, entries, name="configure"):
    """A Box3D Configure after `upstream`. entries: [{"group": pattern or "", settings: {name: value}}]; a setting is
    ticked (add<name>#) and given its value (a tuple for a vector)."""
    cfg = create(geo, "box3d_configure", name)
    cfg.setInput(0, upstream)
    set_parm(cfg, ["attributes"], len(entries))
    for i, entry in enumerate(entries, start=1):
        set_parm(cfg, [f"enable{i}"], 1)
        if entry.get("group"):
            set_parm(cfg, [f"group{i}"], entry["group"])
        for setting, value in entry["settings"].items():
            set_parm(cfg, [f"add{setting}{i}"], 1)
            set_parm(cfg, [f"{setting}{i}"], value)
    return cfg


def plain_points(name, points):
    """A SOP object of loose points (no primitives). points: list of {attribute: value} with P."""
    geo = new_geo(name)
    wr = create(geo, "attribwrangle", "points")
    set_parm(wr, ["class"], 0)  # run over detail
    lines = []
    for pt in points:
        lines.append("{ int p = addpoint(0, %s);" % vex_value(pt["P"])[1])
        for attr, val in pt.items():
            if attr == "P":
                continue
            t, text = vex_value(val)
            # The default's type decides the attribute's type: 0.0, not 0, for a float.
            default = {"s": '""', "i": "0", "f": "0.0", "v": "{0,0,0}"}[t]
            lines.append(f'  addpointattrib(0, "{attr}", {default});\nsetpointattrib(0, "{attr}", p, {text}); ')
        lines.append("}")
    set_parm(wr, ["snippet"], "\n".join(lines))
    display(wr)
    return wr.path()


def constraint_lines(name, lines):
    """A constraint network: lines is a list of (name_a, pos_a, name_b, pos_b, constraint_name)
    with an optional sixth item, {primitive attribute: value} for that line."""
    geo = new_geo(name)
    wr = create(geo, "attribwrangle", "network")
    set_parm(wr, ["class"], 0)
    code = ['addpointattrib(0, "name", "");\naddprimattrib(0, "constraint_name", "");']
    declared = set()
    for line in lines:
        for attr, val in (line[5] if len(line) > 5 else {}).items():
            if attr not in declared:
                t = vex_value(val)[0]
                default = {"s": '""', "i": "0", "f": "0.0", "v": "{0,0,0}"}[t]
                code.append(f'addprimattrib(0, "{attr}", {default});')
                declared.add(attr)
    for line in lines:
        na, pa, nb, pb, cname = line[:5]
        extra = "".join(f' setprimattrib(0, "{attr}", pr, {vex_value(val)[1]});'
                        for attr, val in (line[5] if len(line) > 5 else {}).items())
        code.append(
            "{ int a = addpoint(0, %s);\nint b = addpoint(0, %s);" % (vex_value(pa)[1], vex_value(pb)[1])
            + f' setpointattrib(0, "name", a, "{na}"); setpointattrib(0, "name", b, "{nb}");'
            + f' int pr = addprim(0, "polyline", a, b);\n setprimattrib(0, "constraint_name", pr, "{cname}");'
            + extra + " }"
        )
    set_parm(wr, ["snippet"], "\n".join(code))
    display(wr)
    return wr.path()


def single_object_geo(name, nodes):
    """A SOP object from a chain built by `nodes(geo)`, which returns the output node."""
    geo = new_geo(name)
    out = nodes(geo)
    display(out)
    return out.path()


# ---------------------------------------------------------------------------
# DOP networks
# ---------------------------------------------------------------------------


def new_dopnet(name="dop"):
    return create(hou.node("/obj"), "dopnet", OBJ_PREFIX + name)


def packed_object(dop, name, sop_path, keep_velocity=False, **parms):
    """An RBD Packed Object. keep_velocity: keep the points' v / w (else RBD Packed Object
    replaces them with its own initial velocity). parms: its own parameters, e.g. mass=1.0,
    computemass=0: RBD Packed Object writes these onto every point as attributes, which
    override Box3D Data (see test rbd_packed_attributes)."""
    obj = create(dop, "rbdpackedobject", name)
    set_parm(obj, ["soppath"], sop_path)
    if keep_velocity:
        set_parm(obj, ["inheritvelocity"], 1)
    for parm, value in parms.items():
        set_parm(obj, [parm], value)
    return obj


def four_points_at_height(geo, y=3):
    """A 2 x 2 grid of points, 10 apart, at height `y` (an RBD Point Object's source; the wrangle runs over
    points so it has an input: a detail wrangle with no input made no objects). Returns the last node."""
    grid = create(geo, "grid")
    set_parm(grid, ["size"], (10, 10))
    set_parm(grid, ["rows"], 2)
    set_parm(grid, ["cols"], 2)
    wr = create(geo, "attribwrangle")
    wr.setInput(0, grid)
    set_parm(wr, ["class"], 2)
    set_parm(wr, ["snippet"], f"@P.y = {y};")
    return wr


def box_sop(name, center, size=(1, 1, 1)):
    """A SOP object holding one box of `size` moved to `center`; returns its path."""

    def build(geo):
        box = create(geo, "box")
        set_parm(box, ["size"], tuple(size))
        xf = create(geo, "xform")
        xf.setInput(0, box)
        set_parm(xf, ["t"], tuple(center))
        return xf

    return single_object_geo(name, build)


# A static ground box, 20 x 1 x 20, with its top face at y = 0.
GROUND = {"size": (20, 1, 20), "center": (0, -0.5, 0), "attrs": {"active": 0}}


def ground_object(dop, name="ground", **parms):
    """A static packed ground box (GROUND). parms: RBD Packed Object parameters, e.g. bounce=0.0
    (its default 0.5 is written onto the point)."""
    path, _ = packed_boxes(name + "_geo", [GROUND])
    return packed_object(dop, name, path, **parms)


def box3d_packed_object(dop, name, sop_path, **parms):
    """A Box3D Packed Object (the asset tools/assets/make_packed_object.py builds): the packed geometry
    without RBD Packed Object's stamped attributes; parms: its parameters (Box3D Data's, e.g.
    friction=0.0). Inherit Velocity is off on the asset, so it is switched on here (the points' own v / w are
    used, as the tests that give points a velocity expect) unless `parms` sets it. SetupError if the asset
    is not installed."""
    obj = create(dop, "box3d_packedobject", name)
    set_parm(obj, ["soppath"], sop_path)
    parms = {"inheritvelocity": 1, **parms}
    if "bodytype" in parms or "deforming" in parms:  # their own values: Initial Object Type Custom
        set_parm(obj, ["initialstate"], "custom")
    for parm, value in parms.items():
        set_parm(obj, [parm], value)
    return obj


def rbd_object(dop, name, sop_path, vel=None, angvel=None):
    obj = create(dop, "rbdobject", name)
    set_parm(obj, ["soppath"], sop_path)
    if vel is not None:
        set_parm(obj, ["vel"], tuple(vel))
    if angvel is not None:
        set_parm(obj, ["angvel"], tuple(angvel))
    return obj


def box3d_data(dop, upstream, name, **parms):
    """A Box3D Data node applied to the objects coming from upstream."""
    data = create(dop, "box3d_data", name)
    data.setInput(0, upstream)
    for parm, value in parms.items():
        set_parm(data, [parm], value)
    return data


def merge(dop, nodes, name="merge"):
    m = create(dop, "merge", name)
    for i, n in enumerate(nodes):
        m.setInput(i, n)
    return m


def box3d_solver(dop, upstream, gravity=None, name="box3d_solver"):
    """A Box3D Solver; upstream None makes one to wire into a Multiple Solver."""
    solver = create(dop, "box3d_solver", name)
    if upstream is not None:
        solver.setInput(0, upstream)
    if gravity is not None:
        set_parm(solver, ["gravity"], tuple(gravity))
    return solver


def bullet_solver(dop, upstream):
    solver = create(dop, "bulletrbdsolver", "bullet_solver")
    solver.setInput(0, upstream)
    grav = create(dop, "gravity", "gravity")
    grav.setInput(0, solver)
    return grav


def solver_for(kind, dop, upstream, **box3d_parms):
    """The Box3D Solver (kind "box3d"; box3d_parms: box3d_solver's, e.g. gravity=) or RBD Bullet
    Solver (any other kind) wired to `upstream`, for tests that run both."""
    return box3d_solver(dop, upstream, **box3d_parms) if kind == "box3d" else bullet_solver(dop, upstream)


def multisolver(dop, upstream, solvers, name="multisolver"):
    """A Multiple Solver: objects from upstream, solved by `solvers` (nodes with no object input)
    in order."""
    ms = create(dop, "multisolver", name)
    ms.setInput(0, upstream)
    for i, s in enumerate(solvers):
        ms.setInput(i + 1, s)
    return ms


def sop_solver(dop, vex, name="sop_solver"):
    """A SOP Solver DOP whose SOP network runs `vex` over the points each step (after its
    default contents). @Frame and @Time are the current frame and time."""
    ss = create(dop, "sopsolver", name)
    wr = ss.createNode("attribwrangle", "edit")
    set_parm(wr, ["snippet"], vex)
    # An Output SOP decides what the network returns (over the display flag): go in front of it.
    outputs = [c for c in ss.children() if c.type().name() == "output"]
    if outputs:
        out = outputs[0]
        wr.setInput(0, out.input(0))
        out.setInput(0, wr)
        return ss
    last = ss.displayNode()
    if last is None:
        kids = ", ".join(f"{c.name()} ({c.type().name()})" for c in ss.children())
        raise SetupError(f"{ss.path()}: no Output or display node inside to add a wrangle to (children: {kids})")
    wr.setInput(0, last)
    display(wr)
    return ss


def sop_solver_contents(ss):
    """What is inside a SOP Solver DOP, for messages."""
    return ", ".join(f"{c.name()} ({c.type().name()}){' [display]' if c.isDisplayFlagSet() else ''}"
                     for c in ss.children())


def append_sop(sop_path, type_name, setup=None):
    """Adds a SOP after the one at sop_path (in the same object), shows it and returns its path.
    setup(node) sets its parameters."""
    prev = hou.node(sop_path)
    node = create(prev.parent(), type_name)
    node.setInput(0, prev)
    if setup:
        setup(node)
    display(node)
    return node.path()


def finish(dop, last):
    out = create(dop, "output", "output")
    out.setInput(0, last)
    display(out)
    return out


def threshold(breaks, lo, hi, rounds=12):
    """The strength at which `breaks(strength)` flips from True to False, by bisection in log space (None: it does
    not flip between lo and hi)."""
    if not breaks(lo) or breaks(hi):
        return None
    for _ in range(rounds):
        mid = (lo * hi) ** 0.5
        if breaks(mid):
            lo = mid
        else:
            hi = mid
    return hi


def step(dop, frames, sample):
    """Plays frames 1..frames in order; sample(sim, frame) is stored per frame."""
    out = {}
    for f in range(1, frames + 1):
        hou.setFrame(f)
        sim = dop.simulation()
        sim.objects()  # makes sure this frame is cooked
        out[f] = sample(sim, f)
    return out


def node_messages(node):
    msgs = []
    for get in ("errors", "warnings", "messages"):
        try:
            msgs.extend(getattr(node, get)())
        except Exception:
            pass
    return msgs


# ---------------------------------------------------------------------------
# Reading results
# ---------------------------------------------------------------------------


def packed_positions(sim, obj_name):
    """{piece name: world position} of a packed / points object, or None if absent."""
    obj = sim.findObject(obj_name)
    if obj is None:
        return None
    geo = obj.geometry()
    if geo is None:
        return {}
    has_name = geo.findPointAttrib("name") is not None
    return {
        (pt.attribValue("name") if has_name else str(pt.number())): pt.position() for pt in geo.points()
    }


def point_attributes(sim, obj_name, point_name=None, names=None):
    """{attribute: value} of one point of a DOP object's geometry as the solver sees it (the
    point named point_name, else the first). names: only these attributes (missing ones are
    reported as None); default all."""
    obj = sim.findObject(obj_name)
    geo = obj.geometry() if obj is not None else None
    if geo is None or not geo.points():
        return None
    pt = geo.points()[0]
    if point_name is not None and geo.findPointAttrib("name") is not None:
        pt = next((p for p in geo.points() if p.attribValue("name") == point_name), pt)
    attrs = {a.name(): a for a in geo.pointAttribs()}
    wanted = names if names is not None else sorted(attrs)
    return {n: (pt.attribValue(attrs[n]) if n in attrs else None) for n in wanted}


def whole_object_points(sim, obj_name):
    """World positions of a whole object's (RBD Object) geometry points, or None if absent."""
    obj = sim.findObject(obj_name)
    if obj is None:
        return None
    xform = obj.transform()
    return [pt.position() * xform for pt in obj.geometry().points()]


def packed_transform(sim, obj_name, piece_name=None):
    """The 3x3 rotation / scale rows of a packed piece (row vectors), or None."""
    obj = sim.findObject(obj_name)
    geo = obj.geometry() if obj is not None else None
    if geo is None:
        return None
    prims = list(geo.prims())
    if piece_name is not None and geo.findPointAttrib("name") is not None:
        for pr in prims:
            pts = pr.points()
            if pts and pts[0].attribValue("name") == piece_name:
                prims = [pr]
                break
    if not prims:
        return None
    m = prims[0].intrinsicValue("packedfulltransform")
    return [list(m[0:3]), list(m[4:7]), list(m[8:11])]


def det3(r):
    return (r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1])
            - r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0])
            + r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0]))


def object_bbox(sim, obj_name):
    """(min, max) world corners of a DOP object's geometry (packed transforms included)."""
    obj = sim.findObject(obj_name)
    geo = obj.geometry() if obj is not None else None
    if geo is None:
        return None
    bb = geo.boundingBox()
    return bb.minvec(), bb.maxvec()


def find_network_geometry(sim):
    """The constraint network geometry as the solver left it (primitives with constraint_name): on a relationship, or
    on an object itself, as the Solver SOP attaches it."""
    for rel in sim.relationships():
        candidates = [rel]
        try:
            candidates += list(rel.findAllSubData("*", recurse=True).values())
        except Exception:
            pass
        for d in candidates:
            try:
                g = d.geometry()
            except Exception:
                continue
            if g is not None and g.findPrimAttrib("constraint_name") is not None:
                return g
    for obj in sim.objects():
        if obj.findSubData("ConstraintGeometry") is not None:
            g = obj.geometry("ConstraintGeometry")
            if g is not None and g.findPrimAttrib("constraint_name") is not None:
                return g
    return None


def centroid(points):
    n = len(points)
    return hou.Vector3(sum(p[0] for p in points) / n, sum(p[1] for p in points) / n, sum(p[2] for p in points) / n)


def velocity(track, f, axis):
    """Finite-difference velocity of a {frame: Vector3} track at frame f, in units per second."""
    return (track[f][axis] - track[f - 1][axis]) * hou.fps()


def close(a, b, tol):
    return math.isfinite(a) and abs(a - b) <= tol


# ---------------------------------------------------------------------------
# SideFX's crowd examples
# ---------------------------------------------------------------------------


CROWD_EXAMPLES = os.path.join(os.environ.get("HFS", ""), "houdini", "help", "examples", "nodes", "dop", "crowdsolver")


def retarget_paths(top, original):
    """Points the paths inside `top` that name `original` (the example's own node, /obj/<Example>1) at `top` itself,
    wherever they are: a string parameter's value (also inside backticks) or any parameter's expression (ch(),
    chs(), op: paths). A second copy in the same scene is named <Example>2, and without this it reads the first copy's
    nodes: its pin goal (an Object Merge into its own object) then stays where the first copy is when the copy is
    moved. A parameter that cannot be set (locked) is left as it is."""
    if top.path() == original:
        return
    # (not a longer name that starts the same, /obj/<Example>10)
    pattern = re.compile(re.escape(original) + r"(?![\w.])")
    for node in top.allSubChildren():
        for parm in node.parms():
            try:
                keys = parm.keyframes()
                if keys:
                    for key in keys:
                        if key.isExpressionSet() and pattern.search(key.expression()):
                            key.setExpression(pattern.sub(top.path(), key.expression()), key.expressionLanguage())
                            parm.setKeyframe(key)
                elif parm.parmTemplate().type() == hou.parmTemplateType.String:
                    raw = parm.unexpandedString()
                    if pattern.search(raw):
                        parm.set(pattern.sub(top.path(), raw))
            except hou.Error:
                continue


def load_crowd_example(example, solver):
    """SideFX's crowd ragdoll example `example` (PinnedRagdolls, PartialRagdolls): its crowd geometry object
    and its DOP network, with the solver `solver` ("bullet" or "box3d"). Needs the examples in the Houdini install."""
    path = os.path.join(CROWD_EXAMPLES, example + ".hda")
    hou.hda.installFile(path)
    # (named as the example's own node: its Object Merges refer to /obj/<Example>1 by path)
    top = hou.node("/obj").createNode(example, example + "1")
    top.allowEditingOfContents()  # (some examples keep their DOP network inside the locked asset)
    retarget_paths(top, "/obj/" + example + "1")
    crowd = next(c for c in top.children() if c.type().name() == "geo" and c.node("sim") is not None)
    sim = crowd.node("sim")
    if solver == "box3d":
        multi = next(c for c in sim.children() if c.type().name() == "multisolver")
        bullet = next(c for c in sim.children() if c.type().name() == "bulletrbdsolver")
        mine = sim.createNode("box3d_solver", "box3d_solver")
        # The example's Gravity DOP is the gravity: the solver's own would double it.
        mine.parmTuple("gravity").set((0.0, 0.0, 0.0))
        for i, node in enumerate(multi.inputs()):
            if node == bullet:
                multi.setInput(i, mine)
    return crowd, sim
