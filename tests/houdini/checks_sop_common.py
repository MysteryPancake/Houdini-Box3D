"""Helpers the checks_sop* modules share: building a Solver SOP, playing it, reading positions. And for the tests that
run on either solver node: SopNet, a Solver SOP standing where a test has its DOP network."""

import math
import os

import hou
from b3dtest import (append_sop, box3d_data, box3d_packed_object, box3d_solver, box_sop, configure_node,
                     constraint_lines, create, display, find_network_geometry, finish, GROUND, ground_object, merge,
                     multisolver, new_dopnet, new_geo, packed_boxes, packed_object, set_parm, SetupError, sop_solver)

# Which solver node a ported test's Box3D side runs on. BOX3D_TEST_KIND=dop reruns them on the DOP, to tell whether the
# Solver SOP is the cause of a failure.
PORTED = os.environ.get("BOX3D_TEST_KIND", "sop")

# The Solver SOP's constraint folders (its parameters are <name>_<setting>): RELATIONSHIPS in
# tools/assets/b3d_solver_common.py.
RELATIONSHIPS = ("weld", "spherical", "revolute", "prismatic", "distance", "motor", "parallel", "wheel", "filter",
                 "motionlock", "glue", "hard", "spring", "soft", "conetwist")


def solver_sop(name, geometry=None, constraints=None, proxy=None, collision=None):
    """A geo object holding a Box3D Solver SOP; each input is a SOP path (Object Merge) or None.
    Returns the solver SOP."""
    geo = new_geo(name)
    solver = create(geo, "box3d_solver", "box3d_solver")
    for i, path in enumerate((geometry, constraints, proxy, collision)):
        if path is None:
            continue
        merge = create(geo, "object_merge", f"input{i}")
        set_parm(merge, ["objpath1"], path)
        solver.setInput(i, merge)
    display(solver)
    return solver


def play(sop, frames, sample):
    """Plays frames 1..frames in order (the simulation needs every frame); sample(sop, f) per frame."""
    out = {}
    for f in range(1, frames + 1):
        hou.setFrame(f)
        sop.cook(force=False)
        out[f] = sample(sop, f)
    return out


def named_positions(geo):
    has_name = geo.findPointAttrib("name") is not None
    return {(pt.attribValue("name") if has_name else str(pt.number())): pt.position() for pt in geo.points()}


# For a Hard line that both Solver SOPs get: RBD Bullet Solver SOP's Hard CFM and ERP are 1 (the attributes multiply
# them), which holds nothing. These are the Hard DOP node's own values; the Box3D solver reads neither.
HARD_HOLDS = {"cfm": 0.0, "erp": 0.2}


def bullet_sop(name, geometry=None, constraints=None, proxy=None, collision=None):
    """solver_sop's scene with the RBD Bullet Solver SOP (rbdbulletsolver) in place of ours: same inputs,
    same order. SetupError if the node does not exist."""
    geo = new_geo(name)
    solver = create(geo, "rbdbulletsolver", "rbdbulletsolver")
    for i, path in enumerate((geometry, constraints, proxy, collision)):
        if path is None:
            continue
        merge = create(geo, "object_merge", f"input{i}")
        set_parm(merge, ["objpath1"], path)
        solver.setInput(i, merge)
    display(solver)
    return solver


def _both_sops(name, **inputs):
    """{"box3d": our Solver SOP, "bullet": RBD Bullet Solver SOP} on the same inputs."""
    return {"box3d": solver_sop(f"{name}_box3d", **inputs), "bullet": bullet_sop(f"{name}_bullet", **inputs)}


# ---------------------------------------------------------------------------
# The Solver SOP in place of a test's DOP network
# ---------------------------------------------------------------------------


class OutputMismatch(Exception):
    """A Solver SOP output does not show what its own simulation holds."""


class SopNet:
    """A Box3D Solver SOP where a test has its DOP network: b3dtest.step and the readers of a simulation (object
    "pieces") work on it unchanged, node(name) finds the nodes inside ("box3d_solver", "pieces", "weld"), and every
    simulation() checks the SOP's outputs against it (check_outputs, check_constraints_output)."""

    def __init__(self, sop):
        self.sop = sop
        self.dopnet = sop.node("dopnet")
        self.aliases = {}  # a DOP test's node names (sop_joints: "joint0")
        # False where a per-step edit mirrors a packed transform: Transform Pieces moves the Geometry output by the
        # points, which do not have the mirror.
        self.check_geometry = True

    def node(self, name):
        return self.dopnet.node(self.aliases.get(name, name))

    def simulation(self):
        self.sop.cook(force=False)
        sim = self.dopnet.simulation()
        sim.objects()
        check_outputs(self.sop, sim, geometry=self.check_geometry)
        check_constraints_output(self.sop, sim)
        return sim


BOX3D_JOINTS = RELATIONSHIPS[:10]  # Box3D's own, in the order of Box3D Constraint Properties' Constraint Type menu
RBD_JOINTS = ("glue", "hard", "soft")  # RBD Constraint Properties' Constraint Type menu
# RBD Constraint Properties' parameters for DOP settings not named <type>_<setting>, and its Degrees of Freedom menu.
RBD_RENAMED = {"impulse_halflife": "glue_halflife", "propagate_rate": "glue_propagationrate",
               "propagationiterations": "glue_propagationiterations", "numiterations": "constraintiterations"}
RBD_DOF = ("all", "position", "rotation")


def joint_properties(lines_path, kind, settings, group=""):
    """The constraint properties node a Solver SOP user sets joints up with, after the constraint network at lines_path,
    for the lines in `group`: Box3D Constraint Properties for Box3D's joints, RBD Constraint Properties for Glue, Hard
    and Soft, RBD Cone Twist Constraint Properties for Cone Twist (Spring has none). `settings` are named as on the type's
    DOP node; a Hard or Soft's "constraint_type" goes here too (position without one, as a line that has none), the node
    writing its own over the lines'. Returns (the path of the constraints it writes, the settings it has no parameter
    for)."""
    source = hou.node(lines_path)
    geo = source.parent()
    box3d, rbd, cone = kind in BOX3D_JOINTS, kind in RBD_JOINTS, kind == "conetwist"
    if not (box3d or rbd or cone):
        raise SetupError(f"no constraint properties node for {kind}: set it with the Solver SOP's parameters")
    type_name = ("box3d_constraint_properties" if box3d else "rbdconstraintproperties" if rbd
                 else "rbdconetwistconstraintproperties")
    props = create(geo, type_name, f"{kind}_properties")
    props.setInput(1, source)
    if box3d:  # its Constraint Name does not follow the type
        set_parm(props, ["constrainttype"], BOX3D_JOINTS.index(kind))
        solver_parms = hou.nodeType(hou.sopNodeTypeCategory(), "box3d_solver").parmTemplateGroup()
        set_parm(props, ["constraintname"], solver_parms.find(f"{kind}_dataname").defaultValue()[0])
    elif rbd:
        set_parm(props, ["constrainttype"], RBD_JOINTS.index(kind))
        settings = dict(settings)
        set_parm(props, ["constraintdof"], RBD_DOF.index(settings.pop("constraint_type", "position")))
        if "disablecollisions" in settings:
            set_parm(props, ["collisions"], int(not settings.pop("disablecollisions")))
    else:  # unlike the others its defaults are not the DOP node's (45 degree swings, soft), so those first
        dop_type = hou.nodeType(hou.dopNodeTypeCategory(), "conetwistconrel")
        for template in dop_type.parmTemplateGroup().entriesWithoutFolders():
            if props.parmTuple(template.name()) is not None:
                default = template.defaultValue()
                props.parmTuple(template.name()).set(default if isinstance(default, tuple) else (default,))
    if group:
        set_parm(props, ["group" if cone else "constraintgroup"], group)
    left = {}
    for name, value in settings.items():
        for parm in (RBD_RENAMED.get(name) if rbd else None, f"{kind}_{name}", name):
            if parm and props.parmTuple(parm) is not None:
                set_parm(props, [parm], value)
                break
        else:
            left[name] = value
    out = create(geo, "null", f"{kind}_constraints")
    out.setInput(0, props, 1)  # its second output
    display(out)
    return out.path(), left


def sop_net(name, pieces, constraints=None, gravity=None, parms=None, joints=None):
    """A SopNet of the SOP paths `pieces` and `constraints`, with the DOP nodes' defaults (match_dop_defaults).
    parms: the asset's parameters, e.g. {"substeps": 1}. joints: {joint type: settings}, put on the constraints by its
    properties node (joint_properties) so that each value is the joint's, as on its DOP node: a Box3D type has Attributes
    Replace Values on; for a SideFX one the Solver SOP's value is 1 wherever the node writes a number, which multiplies
    it. A setting the properties node lacks (Rest Length of a Hard or Soft) goes on the Solver SOP. With several types,
    give each its own lines with joint_properties' group instead."""
    on_solver, multiplied = {}, []
    if joints:
        if len(joints) != 1:
            raise SetupError("sop_net: one joint type for all lines; chain joint_properties with groups for more")
        for kind, settings in joints.items():
            constraints, left = joint_properties(constraints, kind, settings)
            on_solver = {f"{kind}_{setting}": value for setting, value in left.items()}
            if kind not in BOX3D_JOINTS:
                written = hou.node(constraints).geometry()
                multiplied = [f"{kind}_{a.name()}" for a in written.primAttribs()
                              if a.dataType() == hou.attribData.Float and a.size() == 1]
    sop = solver_sop(name, geometry=pieces, constraints=constraints)
    match_dop_defaults(sop)
    for kind in joints or {}:
        if kind in BOX3D_JOINTS and sop.parm(f"{kind}_attributes_replace") is not None:  # Filter has no numbers
            set_parm(sop, [f"{kind}_attributes_replace"], 1)
    for parm in multiplied:
        if sop.parm(parm) is not None:
            set_parm(sop, [parm], 1.0)
    for parm, value in on_solver.items():
        set_parm(sop, [parm], value)
    if gravity is not None:
        set_parm(sop, ["gravity"], tuple(gravity))
    for parm, value in (parms or {}).items():
        set_parm(sop, [parm], value)
    return SopNet(sop)


# Relationship DOP node type: the Solver SOP's constraint folder for it.
JOINT_NODES = {f"box3d_{name}conrel": name for name in BOX3D_JOINTS}
JOINT_NODES.update(glueconrel="glue", hardconrel="hard", bulletsoftconrel="soft", springconrel="spring",
                   conetwistconrel="conetwist")


def data_name(node_type):
    """The default Data Name of a relationship DOP node type, which a line's constraint_name matches."""
    templates = hou.nodeType(hou.dopNodeTypeCategory(), node_type).parmTemplateGroup()
    return templates.find("dataname").defaultValue()[0]


def sop_joints(name, pieces, lines, conrels=(), line_attrs=None, gravity=None, parms=None, on_solver=False):
    """sop_net for a test written with relationship DOP nodes. conrels: [(node type, {parm: value})], line_attrs: what the
    test's lines carry. One joint type goes through its constraint properties node (sop_net's joints). The settings are
    the Solver SOP's parameters instead where the lines' attributes are what the test checks (anything but a SideFX
    line's constraint_type, or any with on_solver: a properties node writes over them), where several types are wired in,
    and for Spring, which has no properties node. The
    network's node("joint<i>") is the Solver SOP's relationship node for conrels[i]."""
    joints = [(JOINT_NODES[type_name], dict(settings)) for type_name, settings in conrels]
    line_attrs = line_attrs or {}
    on_lines = None
    if len(joints) == 1 and not on_solver:
        kind, settings = joints[0]
        sidefx = kind in RBD_JOINTS or kind == "conetwist"
        checked = set(line_attrs) - ({"constraint_type"} if sidefx else set())
        if kind != "spring" and not checked and "attributes_replace" not in settings:
            if kind in RBD_JOINTS and "constraint_type" in line_attrs:
                settings = dict(settings, constraint_type=line_attrs["constraint_type"])
            on_lines = {kind: settings}
    if on_lines is None:
        asset_parms = {f"{kind}_{setting}": value for kind, settings in joints for setting, value in settings.items()}
        parms = dict(asset_parms, **(parms or {}))
    net = sop_net(name, pieces, lines, gravity=gravity, parms=parms, joints=on_lines)
    net.aliases = {f"joint{i}": kind for i, (kind, _) in enumerate(joints)}
    return net


def sop_glue(name, pieces, lines, strength, settings=None, parms=None, piece_attrs=None, network_edit=None):
    """A SopNet of packed boxes joined by Glue lines: the Solver SOP form of the Glue scenes. pieces: as packed_boxes,
    set up by a Box3D Configure; piece_attrs go on every one of them, as an RBD Packed Object's parameters do. lines:
    (piece index, point, piece index, point). The Glue's Strength and `settings` go through RBD Constraint Properties.
    network_edit: called with the lines' SOP path, returns the path to use. parms: the Solver SOP's. Returns (net, piece
    names)."""
    pieces = [dict(piece, attrs=dict(piece.get("attrs", {}), **(piece_attrs or {}))) for piece in pieces]
    path, names = configured_boxes(name + "_pieces", pieces)
    network = constraint_lines(name + "_network", [(names[a], pa, names[b], pb, "Glue") for a, pa, b, pb in lines])
    if network_edit:
        network = network_edit(network)
    glue = dict({"strength": strength}, **(settings or {}))
    return sop_joints(name, path, network, [("glueconrel", glue)], parms=parms), names


def set_solver(net, parm, value):
    """Sets a Box3D Solver parameter of a test's network: on the Solver SOP for a SopNet, else on the DOP node."""
    set_parm(net.sop if isinstance(net, SopNet) else net.node("box3d_solver"), [parm], value)


def solver_net(tag, sop_path, ground=None, gravity=None, parms=None, data=None, collision=None, box3d_object=False,
               kind=PORTED):
    """The Box3D side of a plain scene: the packed pieces at sop_path as object "pieces", in the Solver SOP (a SopNet),
    or with kind "dop" an RBD Packed Object keeping the points' v and w. Either has node("box3d_solver"). ground: None,
    or the settings ({"bounce": 0.0}) of a static ground box (GROUND) that is no piece of it: the Solver SOP's Collision
    input, else a packed object of its own. parms: the solver's. data: Box3D Data's for the pieces, which on the Solver
    SOP are its own parameters (Add Impact Data, Add Touch Data, Start Asleep ...). collision: the SOP path of static
    packed colliders (active 0) in place of the ground box. box3d_object: the DOP's pieces are a Box3D Packed Object
    (what the Solver SOP's are), with `data` as its parameters."""
    if kind == "dop":
        dop = new_dopnet(tag)
        if box3d_object:
            obj = box3d_packed_object(dop, "pieces", sop_path, **(data or {}))
        else:
            obj = packed_object(dop, "pieces", sop_path, keep_velocity=True)
        parms = dict(parms or {})
        if "solvefirstframe" in parms:  # the object's on the DOP
            set_parm(obj, ["solvefirstframe"], parms.pop("solvefirstframe"))
        if "startframe" in parms:  # the network's on the DOP
            set_parm(dop, ["startframe"], parms.pop("startframe"))
        if data and not box3d_object:
            obj = box3d_data(dop, obj, "data", **data)
        if ground is not None:
            obj = merge(dop, [ground_object(dop, tag + "_ground", **ground), obj])
        if collision is not None:
            obj = merge(dop, [packed_object(dop, "collision", collision), obj])
        solver = box3d_solver(dop, obj, gravity=gravity)
        for parm, value in parms.items():
            set_parm(solver, [parm], value)
        finish(dop, solver)
        return dop
    settings = dict(data or {}, **(parms or {}))
    net = sop_net(tag, sop_path, gravity=gravity, parms=settings)
    if ground is not None:
        collision = box_sop(tag + "_ground", GROUND["center"], GROUND["size"])
    if collision is not None:
        collider = create(net.sop.parent(), "object_merge", "collider")
        set_parm(collider, ["objpath1"], collision)
        net.sop.setInput(3, collider)
        set_parm(net.sop, ["collisiontype"], 0)  # Static
        for name, value in (ground or {}).items():
            set_parm(net.sop, ["collision_" + name], value)
    return net


def edit_each_step(net, vex, after=False, name="sop_solver"):
    """A SOP Solver running `vex` over the points every step, before the Box3D Solver, or after it (`after`). On a SopNet
    it goes in the asset's FORCES (PRESOLVE or POSTSOLVE). On a DOP network whose output is the Box3D Solver on its
    objects it goes in a Multiple Solver with it. Returns the SOP Solver."""
    if isinstance(net, SopNet):
        net.sop.allowEditingOfContents()
        forces = net.node("FORCES")
        edit = sop_solver(forces, vex, name)
        forces.node("POSTSOLVE" if after else "PRESOLVE").setInput(0, edit)
        return edit
    out = net.node("output")
    solver = out.inputs()[0]
    objects = solver.inputs()[0]
    solver.setInput(0, None)
    edit = sop_solver(net, vex, name)
    out.setInput(0, multisolver(net, objects, [solver, edit] if after else [edit, solver]))
    return edit


def write_checkpoints(net, folder):
    """Makes net's DOP network write a checkpoint of every frame into `folder`: for a SopNet the Solver SOP's inner one
    (the asset unlocked, as it has no parameters for this)."""
    if isinstance(net, SopNet):
        net.sop.allowEditingOfContents()
    dop = net.dopnet if isinstance(net, SopNet) else net
    set_parm(dop, ["explicitcache", "savecheckpoints"], 1)
    set_parm(dop, ["explicitcachename", "checkpointname"], os.path.join(folder, "ckpt.$SF.sim").replace("\\", "/"))
    try:
        set_parm(dop, ["explicitcachensteps", "checkpointtrail"], 1)
    except SetupError:
        pass  # optional: how often to write a checkpoint


def reopen(net, folder):
    """Saves the scene into `folder`, loads it again and returns the network (or SopNet) in it."""
    hip = os.path.join(folder, "saved.hip")
    path = (net.sop if isinstance(net, SopNet) else net).path()
    hou.hipFile.save(hip)
    hou.hipFile.load(hip, suppress_save_prompt=True)
    if not isinstance(net, SopNet):
        return hou.node(path)
    again = SopNet(hou.node(path))
    again.aliases, again.check_geometry = net.aliases, net.check_geometry
    return again


def static_object_net(tag, pieces, collider, deforming=False):
    """A SopNet of the packed pieces at `pieces` with the SOP at `collider` as the Collision input, Collide As Static
    Object. Its object's transform comes with the geometry (the Object Merge's Into This Object). deforming: Collision
    Type Deforming, which a Static Object needs to follow an input that moves or changes; else Static."""
    net = solver_net(tag, pieces, collision=collider, kind="sop")
    set_parm(net.sop.parent().node("collider"), ["xformtype"], 1)
    set_parm(net.sop, ["collisionsource"], 1)
    if deforming:
        set_parm(net.sop, ["collisiontype"], 2)
    return net


def shape_import(name, net):
    """Turns Export Collision Shapes on and returns a DOP Import of what the network's object "pieces" exports
    (`Box3DShapes`)."""
    set_solver(net, "exportshapes", 1)
    geo = new_geo(name)
    imp = create(geo, "dopimport", "import_shapes")
    set_parm(imp, ["doppath"], (net.dopnet if isinstance(net, SopNet) else net).path())
    set_parm(imp, ["objpattern"], "pieces")
    set_parm(imp, ["geodatapath"], "Box3DShapes")
    return imp


def plain_scene(tag, pieces, ground=None, gravity=None, parms=None, data=None, edit=None, kind=PORTED):
    """solver_net of packed boxes (`pieces`: packed_boxes specs, whose attrs hold what an RBD Packed Object's parameters
    would write), set up by a Box3D Configure on the Solver SOP. edit: called with their SOP path, returns the one to
    simulate. Returns (net, piece names)."""
    path, names = (packed_boxes if kind == "dop" else configured_boxes)(tag + "_pieces", pieces)
    if edit:
        path = edit(path)
    return solver_net(tag, path, ground=ground, gravity=gravity, parms=parms, data=data, kind=kind), names


def match_dop_defaults(sop):
    """Where the Solver SOP's defaults are its own, sets the DOP nodes' (read off the nodes inside the asset), so a test
    moved onto the SOP keeps its numbers: Pieces Bounce and Group Connected, the SideFX constraints' settings and the
    Spring's Data Name. And Break Thresholds off, which a DOP network has none of."""
    inner = [("pieces", "", ("bounce", "hullperconnected"))] + [(name, name + "_", None) for name in RELATIONSHIPS]
    for node_name, prefix, only in inner:
        node = sop.node(f"dopnet/{node_name}")
        if node is None:
            raise SetupError(f"{sop.path()} has no dopnet/{node_name}")
        for parm in node.parms():
            outer = sop.parm(prefix + parm.name())
            if outer is None or parm.name() == "defaultparmop" or (only and parm.name() not in only):
                continue
            default = parm.parmTemplate().defaultValue()
            if isinstance(default, tuple):
                default = default[parm.componentIndex()]
            if outer.eval() != default:
                outer.set(default)
    set_parm(sop, ["enable_constraintbreaks"], 0)


# Box3D Configure's Collision Shape menu, as bullet_georep values: GEOREP_VALUES in tools/assets/b3d_settings.py.
GEOREP_VALUES = ("box", "sphere", "convexhull", "concave", "capsule", "none", "plane", "cylinder", "compound")
STATIC, KINEMATIC, DYNAMIC = range(3)  # its Body Type menu
# Point attributes it writes from a setting of another name, and those it writes from a setting of the same name.
RENAMED_SETTINGS = {"bullet_autofit": "autofit", "bullet_groupconnected": "hullperconnected"}
SAME_SETTINGS = (
    "bullet_primS", "bullet_radius", "bullet_length", "bullet_primT", "bullet_primR", "computemass", "mass", "density",
    "computecom", "inertialtensorstiffness", "gravityscale", "bounce", "friction", "rollingresistance",
    "tangentvelocity", "lineardamping", "angulardamping", "ccdthreshold", "fastobject", "contactrecycling",
    "enablesleep", "sleepthreshold", "airdensity", "windlift", "windmaxspeed", "v", "enabled", "deforming",
    "fastrotation", "fixedrotation", "speedmin", "speedmax", "spinmin", "spinmax", "accelmax", "angaccelmax",
    "collisiongroup", "collisionignore", "collision_categorybits", "collision_maskbits", "collision_groupindex",
    "rbdbullet_emit", "minstickycollisionimpulse", "maxstickycollisionobjects", "maxstickycollisionpoints",
    "stickycollisionignore")
# Every attribute Box3D Configure can write.
CONFIGURABLE = set(SAME_SETTINGS) | set(RENAMED_SETTINGS) | {"bullet_georep", "active", "animated", "awake", "w"}


def configure_settings(attrs):
    """packed_boxes attrs of CONFIGURABLE as Box3D Configure {setting: value}."""
    settings = {}
    if "active" in attrs or "animated" in attrs:
        body = KINEMATIC if attrs.get("animated") else DYNAMIC if attrs.get("active", 1) else STATIC
        settings["bodytype"] = body
    for name, value in attrs.items():
        if name == "bullet_georep":
            settings["defaultshape"] = GEOREP_VALUES.index(value)
        elif name == "awake":
            settings["startasleep"] = int(not value)
        elif name == "w":
            settings["w"] = tuple(math.degrees(c) for c in value)  # Configure's is in degrees a second
        elif name not in ("active", "animated"):
            settings[RENAMED_SETTINGS.get(name, name)] = value
    return settings


def configured_boxes(name, pieces):
    """packed_boxes with the pieces set up by a Box3D Configure, as a Solver SOP user does it: one entry per set of equal
    settings, its Group those pieces, writing only what the pieces set (not the Density and Bounce a new entry has
    ticked). An attribute Configure has no setting for stays packed_boxes' own. Returns (sop_path, piece_names)."""
    path, names = packed_boxes(name, pieces, unwritten=CONFIGURABLE)
    groups = {}
    for piece, piece_name in zip(pieces, names):
        settings = configure_settings({k: v for k, v in piece.get("attrs", {}).items() if k in CONFIGURABLE})
        if settings:
            groups.setdefault(tuple(sorted(settings.items())), []).append(piece_name)
    if not groups:
        return path, names
    source = hou.node(path)
    entries = [{"group": " ".join(f"@name={n}" for n in members), "settings": dict(key)}
               for key, members in groups.items()]
    cfg = configure_node(source.parent(), source, entries)
    for i, entry in enumerate(entries, start=1):
        for setting in ("density", "bounce"):
            if setting not in entry["settings"]:
                set_parm(cfg, [f"add{setting}{i}"], 0)
    display(cfg)
    return cfg.path(), names


def unpacked(sop_path):
    """The packed pieces at sop_path as plain polygons carrying their attributes, so that the Solver SOP has to pack and
    name them itself (packed and named input skips its preparation). Its packing carries only the point attributes in
    PACK_TRANSFER_ATTRIBS (tools/assets/b3d_solver_network.py) and those listed in Override Attributes from SOP, as RBD
    Bullet Solver's does: a test that sets others on its pieces can only run packed. Returns the new SOP's path."""
    return append_sop(sop_path, "unpack", lambda node: set_parm(node, ["transfer_attributes"], "*"))


def _points_by_name(geo):
    """{name: point} of geometry with `name` on its points; a name on several points is left out."""
    if geo.findPointAttrib("name") is None:
        return {}
    found = {}
    for pt in geo.points():
        name = pt.attribValue("name")
        found[name] = None if name in found else pt
    return {name: pt for name, pt in found.items() if pt is not None}


def _packed_transform(point):
    """The full transform of the packed primitive on `point`, or None."""
    for prim in point.prims():
        try:
            return prim.intrinsicValue("packedfulltransform")
        except hou.OperationFailed:
            pass
    return None


def _centroids(geo):
    """{name: mean point position} of every named piece of `geo`, packed ones unpacked."""
    verb = hou.sopNodeTypeCategory().nodeVerb("unpack")
    verb.setParms({"transfer_attributes": "name"})
    flat = hou.Geometry()
    verb.execute(flat, [geo])
    on_prims = flat.findPrimAttrib("name") is not None
    points = {}
    if on_prims:
        for prim in flat.prims():
            points.setdefault(prim.attribValue("name"), {}).update({v.point().number(): v.point().position()
                                                                    for v in prim.vertices()})
    elif flat.findPointAttrib("name") is not None:
        for pt in flat.points():
            points.setdefault(pt.attribValue("name"), {})[pt.number()] = pt.position()
    return {name: sum(found.values(), hou.Vector3()) / len(found) for name, found in points.items()}


def _differs(a, b, tolerance):
    return any(abs(x - y) > tolerance * max(1.0, abs(x)) for x, y in zip(a, b))


def check_outputs(sop, sim, tolerance=1e-4, geometry=True):
    """Raises OutputMismatch unless, on this frame, every simulated piece is on the Solver SOP's outputs as the
    simulation has it: the Geometry output's packed pieces (position and transform; unpacked ones by their points'
    mean) and the Simulation Points (position, orient, pivot, v, w). Pieces sharing a name are not compared, nor is
    anything with World Scale (the simulation is then in other units). Of the Geometry output's `deforming` pieces that
    are not animated only the position is: it draws their input. geometry False: the Simulation Points only."""
    obj = sim.findObject("pieces")
    simulated = obj.geometry() if obj is not None else None
    if simulated is None or sop.parm("scale").eval() != 1.0:
        return
    wanted = _points_by_name(simulated)
    where = f"frame {hou.frame():g}"

    points_out = sop.geometry(3)
    got = _points_by_name(points_out)
    shared = [a for a in ("orient", "pivot", "v", "w")
              if simulated.findPointAttrib(a) is not None and points_out.findPointAttrib(a) is not None]
    for name, pt in wanted.items():
        other = got.get(name)
        if other is None:
            raise OutputMismatch(f"{where}: no piece '{name}' in the Simulation Points")
        for label, a, b in [("P", pt.position(), other.position())] + \
                           [(x, pt.attribValue(x), other.attribValue(x)) for x in shared]:
            if _differs(a, b, tolerance):
                raise OutputMismatch(f"{where}: Simulation Points '{name}' has {label} {tuple(b)}, "
                                     f"the simulation {tuple(a)}")

    if not geometry:
        return
    geometry = sop.geometry(0)
    drawn = _points_by_name(geometry)
    packed = {name: _packed_transform(pt) for name, pt in drawn.items()}
    centroids = None
    flags = [simulated.findPointAttrib(a) is not None for a in ("deforming", "animated")]
    for name, pt in wanted.items():
        other, full = drawn.get(name), _packed_transform(pt)
        if flags[0] and pt.attribValue("deforming") and not (flags[1] and pt.attribValue("animated")):
            # Drawn from its input (now, or at the Start Frame), whose transform is not the simulation's: its place is.
            if other is None or _differs(pt.position(), other.position(), tolerance):
                raise OutputMismatch(f"{where}: Geometry output deforming piece '{name}' at "
                                     f"{other and tuple(other.position())}, the simulation at {tuple(pt.position())}")
            continue
        if other is not None and packed[name] is not None and full is not None:
            if _differs(pt.position(), other.position(), tolerance) or _differs(full, packed[name], tolerance):
                raise OutputMismatch(f"{where}: Geometry output piece '{name}' at {tuple(other.position())} with "
                                     f"transform {packed[name]}, the simulation at {tuple(pt.position())} with {full}")
            continue
        if centroids is None:
            centroids = _centroids(simulated), _centroids(geometry)
        a, b = centroids[0].get(name), centroids[1].get(name)
        if a is None or b is None or _differs(a, b, tolerance):
            raise OutputMismatch(f"{where}: Geometry output piece '{name}' centred on {b and tuple(b)}, "
                                 f"the simulation's on {a and tuple(a)}")


def check_constraints_output(sop, sim, tolerance=1e-3):
    """Raises OutputMismatch unless, on this frame, the Constraints output holds the simulation's constraints: the broken
    ones left out unless Export Broken Constraints is on, each with its constraint_name, force, torque and angle, and
    each unbroken line's anchors on pieces and packed colliders (not anchor_id ones) at the simulation's current_P, which
    a broken line has none of, nor one the solver has not written (current_orient all zero), nor one with a piece that is
    gone (deleted: its joint is, so current_P stays where it was). Nothing is compared with World Scale."""
    network = find_network_geometry(sim)
    if network is None or sop.parm("scale").eval() != 1.0:
        return
    broken = network.findPrimGroup("broken")
    gone = {prim.number() for prim in broken.prims()} if broken is not None else set()
    keep = sop.parm("constraint_keepbroken").eval()
    wanted = [prim for prim in network.prims() if keep or prim.number() not in gone]
    out = sop.geometry(1)
    where = f"frame {hou.frame():g}"
    if len(out.prims()) != len(wanted):
        raise OutputMismatch(f"{where}: {len(out.prims())} constraints on the Constraints output, "
                             f"{len(wanted)} in the simulation")
    names = [a for a in ("constraint_name", "force", "torque", "angle")
             if network.findPrimAttrib(a) is not None and out.findPrimAttrib(a) is not None]
    anchored = (network.findPointAttrib("current_P") is not None and network.findPointAttrib("anchor_id") is None
                and network.findPointAttrib("current_orient") is not None
                and network.findPointAttrib("name") is not None)
    present = {"", "-1"}
    pieces = sim.findObject("pieces")
    moved_names = set()  # of the bodies the output carries anchors with
    if anchored:
        carriers = [pieces]
        if not sop.parm("collisionsource").eval():  # packed colliders (a Static Object's anchors are left)
            carriers.append(sim.findObject("collision"))
        for obj in carriers:
            geo = obj.geometry() if obj is not None else None
            if geo is not None and geo.findPointAttrib("name") is not None:
                moved_names.update(geo.pointStringAttribValues("name"))
    if anchored:
        for obj in sim.objects():
            geo = obj.geometry()
            if geo is not None and geo.findPointAttrib("name") is not None:
                present.update(geo.pointStringAttribValues("name"))
    for i, (prim, other) in enumerate(zip(wanted, out.prims())):
        for attr in names:
            a, b = prim.attribValue(attr), other.attribValue(attr)
            if a != b and (isinstance(a, str) or _differs((a,), (b,), tolerance)):
                raise OutputMismatch(f"{where}: Constraints output line {i} has {attr} {b}, the simulation {a}")
        if (not anchored or prim.number() in gone
                or any(v.point().attribValue("name") not in present for v in prim.vertices())):
            continue
        for vertex, moved in zip(prim.vertices(), other.vertices()):
            point = vertex.point()
            if point.attribValue("name") not in moved_names or not any(point.attribValue("current_orient")):
                continue
            a, b = point.attribValue("current_P"), moved.point().position()
            if _differs(a, b, tolerance):
                raise OutputMismatch(f"{where}: Constraints output line {i} anchor at {tuple(b)}, the simulation's "
                                     f"current_P {a}")


def move_path(sop, node="move_pieces_geometry"):
    """1 if box3d_move_pieces (`node` in the Solver SOP `sop`) moved the pieces itself at its last cook, 0 if it took its
    fallback input (Transform Pieces), which it says in a node message, None if it never cooked or has errors."""
    n = sop.node(node)
    if n.cookCount() == 0 or n.errors():
        return None
    return 0 if any("fallback" in m for m in n.messages()) else 1
