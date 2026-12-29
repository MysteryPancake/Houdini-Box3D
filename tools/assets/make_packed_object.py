"""Builds the Box3D Packed Object digital asset (a DOP) with hython.

    hython tools/assets/make_packed_object.py <output .hda>

The build runs this after compiling the plugin (cmake/Assets.cmake, BOX3DDOP_MAKE_HDA), writing
houdiniX.Y/otls/box3d_packedobject.hda next to the plugin's dso folder. The plugin must already be
installed: the asset contains a Box3D Data node, and its parameters are copied from it.

What it is: RBD Packed Object for Box3D. Like it, a SOP stage inside the object
(create_attributes, as RBD Packed Object's create_or_overwrite_attributes) prepares the SOP
geometry when the object is created:

    Empty Object -> SOP Geometry (create_attributes/OUT) -> Box3D Data -> visualize_hires
                    ^ Rendering Parameters Volatile          -> Collider Label (output)
    create_attributes: Object Merge of the SOP Path -> setup_defaults -> create_name
                       -> [creation frame] setup_velocities -> set_rest -> initial_transform -> apply_initial_xform -> setup_deforming -> OUT

setup_velocities writes Velocity / Angular Velocity as v / w on the creation frame, unless Inherit
Velocity keeps the points' own (off by default, as RBD Packed Object's; the Box3D Solver SOP turns it on
for its pieces so Box3D Configure's Initial State reaches the simulation). Deforming writes the deforming
attribute, as RBD Packed Object's Create Deforming Objects: the solver then gives the pieces their source's shapes.

setup_defaults writes each per-body setting whose value differs from Box3D Data's default as a
point attribute (b3d_settings.packed_defaults_vex), unless the points already have it, so a point
attribute still wins and untouched settings write nothing. set_rest resets the rest and bakes
orient / pscale / scale, on the creation frame only (b3d_settings.REST_VEX; stamped $SF / $OBJCF,
as RBD Packed Object). The inner Box3D Data holds only the object-level settings
(b3d_settings.SKIP), channel references to the asset's; its other values stay at the defaults, so
a missing attribute means the default. Settings change mid-simulation through the attributes (a
SOP Solver, POP Wrangle), not through the asset's parameters.

Display Geometry, as RBD Packed Object: Simulation shows the object's geometry (Rendering Parameters
Volatile); Render hides it and the SOP Guide visualize_hires draws Render SOP Path instead, its pieces
moved by the simulated points with the same name (Transform Pieces, once per object the asset made).
Collider Label PackedObject, as RBD Packed Object: other solvers collide with the object as packed
pieces, and the Box3D Solver keeps it one body per point.

Its parameters: the Object tab (object name, creation frame, solve on creation frame, Geometry Source, SOP path,
object transform, overwrite from SOP, deforming, Add Impact Data, display geometry), Initial State (with
Start Asleep), then every Box3D Data folder as a tab. The asset is listed under Box3D in the Tab menu.

Any problem is an error that names what is missing or wrong (b3d_hda.AssetError), and the script exits 1.
"""

import os
import sys

import hou

# No __pycache__ next to the scripts (they are imported from this folder).
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import b3d_hda  # noqa: E402  (beside this script)
import b3d_settings  # noqa: E402
from b3d_packed_object_help import HELP_CARD  # noqa: E402
from b3d_hda import (AssetError, connect, expect, find_node, find_parm, find_tuple, pull, set_named,  # noqa: E402
                     set_parm, switch, value_templates, without_parmops, wrangle)

TYPE_NAME = "box3d_packedobject"
LABEL = "Box3D Packed Object"
ICON = "DOP_box3d_packedobject"  # config/Icons/DOP_box3d_packedobject.svg, installed by the build

# Parameters promoted from the inner Empty Object and SOP Geometry, under their own names.
OBJECT_NAME, SOP_PATH, USE_TRANSFORM = "objname", "soppath", "usetransform"
OBJECT_PARMS = [
    ("emptyobject", OBJECT_NAME),
    ("emptyobject", "solvefirstframe"),
    ("geometry", SOP_PATH),
    ("geometry", USE_TRANSFORM),
]

OVERWRITE_FROM_SOP = "overwritefromsop"  # RBD Packed Object's Overwrite Attributes from SOP
OVERWRITE_ATTRIBS = "overwriteattributes"  # the attributes it copies from the SOP each step (RBD Packed Object's)
OVERWRITE_DEFAULT = "active animated deforming"
DEFORMING = "deforming"  # the pieces' shapes follow the SOP (RBD's Create Deforming Objects)
# Initial Object Type, as RBD Packed Object's: one menu for Body Type and Deforming. Custom leaves them to their own
# parameters. The stage reads the two effective (hidden) parameters, which follow the menu.
INITIAL_TYPE = "initialstate"
INITIAL_ITEMS = ("active", "static", "animatedstatic", "deformingstatic", "deformingactive", "custom")
INITIAL_LABELS = ("Create Active Objects", "Create Static Objects", "Create Animated Static Objects",
                  "Create Deforming Static Objects", "Create Deforming Active Objects", "Custom")
EFFECTIVE_BODY, EFFECTIVE_DEFORM = "effectivebodytype", "effectivedeforming"
# Geometry Source, as RBD Packed Object's: the SOP Path, or the DOP network's first to fourth input. The stage reads
# the hidden path this gives (EFFECTIVE_SOP).
GEO_SOURCE, EFFECTIVE_SOP = "geosource", "effectivesoppath"
GEO_SOURCES = (("sop", "SOP"), ("first", "First Context Geometry"), ("second", "Second Context Geometry"),
               ("third", "Third Context Geometry"), ("fourth", "Fourth Context Geometry"))
# Body Type's menu is Static 0, Kinematic 1, Dynamic 2: Active and Deforming Active are Dynamic, Animated Static is
# Kinematic, the others Static.
BODY_FROM_TYPE = (f'if(ch("{INITIAL_TYPE}") == 5, ch("bodytype"), '
                  f'if(ch("{INITIAL_TYPE}") == 0 || ch("{INITIAL_TYPE}") == 4, 2, if(ch("{INITIAL_TYPE}") == 2, 1, 0)))')
DEFORM_FROM_TYPE = (f'if(ch("{INITIAL_TYPE}") == 5, ch("{DEFORMING}"), '
                    f'ch("{INITIAL_TYPE}") == 3 || ch("{INITIAL_TYPE}") == 4)')
# Hidden, set by the Solver SOP for a Deforming collider: the whole SOP is read again every step.
REIMPORT_SOP = "reimportsop"

# Initial State, as RBD Packed Object's (same names).
POS, ROT = "t", "r"
INHERIT_PIVOT, PIVOT = "inheritpivot", "p"
VEL, ANGVEL, INHERIT_VEL = "vel", "angvel", "inheritvelocity"

# initial_transform, on the creation frame after set_rest (a point wrangle: a point matrix attribute, which the
# Transform by Attribute after it applies to the point and its packed primitive, as RBD Packed Object's
# set_rest_and_initial_xform): Position and Rotation as a transform about the piece's pivot. The pivot, as RBD's
# no_custom_pivot / setup_packed_attribs: the point's own `pivot` from before set_rest (input 1; set_rest writes P
# there for the Solver SOP's Transform Pieces), else its position while Inherit Pivot is on, else Pivot.
INITIAL_XFORM_VEX = """vector pivot = haspointattrib(1, "pivot") ? point(1, "pivot", i@ptnum)
             : (chi("../../%s") ? v@P : chv("../../%s"));
4@__initialxform = maketransform(XFORM_SRT, XFORM_XYZ, chv("../../%s"), chv("../../%s"), {1, 1, 1}, pivot);
""" % (INHERIT_PIVOT, PIVOT, POS, ROT)

STAGE = "create_attributes"  # the SOP stage (a DOP SOP network), as RBD Packed Object's
NO_SOURCE = "NO_SOURCE"  # an empty SOP in the stage (whole_sop)
HIRES = "visualize_hires"  # the SOP Guide drawing the render geometry, as RBD Packed Object's

# Box3D Data's Add Impact Data, which the asset shows on the Shape tab, as RBD Packed Object does with its shape
# settings (Box3D Data has it under CCD & Contacts).
IMPACT_TOGGLE = "addimpact"

# Display Geometry / Render SOP Path, as RBD Packed Object's (same names, so its expressions carry over).
DISPLAY, DISPLAY_GEO, RENDER_PATH = "display", "displaygeo", "rendergeopath"


def whole_sop(up):
    """Whether the whole SOP is read again every step, for a node `up` ("../" per level) below the asset: Read SOP
    Every Step, or Deforming on loose points, as the solver takes a source's shapes only into packed primitives."""
    # An empty SOP while Deforming is off: HScript's && and if() evaluate both sides, and counting the source's points
    # would cook it every step.
    sop = f'ifs(ch("{up}{EFFECTIVE_DEFORM}"), chsop("{up}{EFFECTIVE_SOP}"), "{up}{STAGE}/{NO_SOURCE}")'
    return f'ch("{up}{REIMPORT_SOP}") || (npoints({sop}) > 0 && nprims({sop}) == 0)'


def initial_state_templates():
    """The Initial State tab, as RBD Packed Object's: Position and Rotation (the whole object, moved before it is
    created), Pivot, Velocity and Angular Velocity."""
    inherit = f"{{ {INHERIT_VEL} == 1 }}"
    return [
        hou.FloatParmTemplate(POS, "Position", 3, default_value=(0, 0, 0),
                              help="Moves every piece by this much when the object is created."),
        hou.FloatParmTemplate(ROT, "Rotation", 3, default_value=(0, 0, 0),
                              help="Turns every piece about its pivot, in degrees, when the object is created."),
        hou.ToggleParmTemplate(INHERIT_PIVOT, "Inherit Pivot from Point Position", default_value=True,
                               help="The Rotation parameter turns each piece about its own position. When this is off, it turns about Pivot."),
        hou.FloatParmTemplate(PIVOT, "Pivot", 3, default_value=(0, 0, 0), disable_when=f"{{ {INHERIT_PIVOT} == 1 }}",
                              help="The point Rotation turns the pieces about, when not inherited."),
        hou.FloatParmTemplate(VEL, "Velocity", 3, default_value=(0, 0, 0), disable_when=inherit,
                              help="The pieces' starting velocity, in units per second."),
        hou.FloatParmTemplate(ANGVEL, "Angular Velocity", 3, default_value=(0, 0, 0), disable_when=inherit,
                              help="The pieces' starting spin, in degrees per second about each world axis."),
        hou.ToggleParmTemplate(INHERIT_VEL, "Inherit Velocity from Point Velocity", default_value=False,
                               help="Keeps the points' own v and w (Box3D Configure's Initial State). When this is off, they're replaced by Velocity and Angular Velocity."),
    ]


def display_templates():
    """Display Geometry (toggle and Simulation / Render menu on one row) and Render SOP Path."""
    toggle = hou.ToggleParmTemplate(DISPLAY, "Display Geometry", default_value=True, join_with_next=True)
    toggle.hideLabel(True)
    menu = hou.MenuParmTemplate(
        DISPLAY_GEO, "Display Geometry", ("simgeo", "rendergeo"), ("Simulation Geometry", "Render Geometry"),
        default_value=0, disable_when=f"{{ {DISPLAY} == 0 }}",
        help="Render Geometry draws the Render SOP Path's pieces, moved with the simulated ones and matched by name.")
    path = hou.StringParmTemplate(
        RENDER_PATH, "Render SOP Path", 1, default_value=("",), string_type=hou.stringParmType.NodeReference,
        disable_when=f"{{ {DISPLAY} == 0 }}", help="Hi-res geometry to draw in place of the simulated pieces.")
    path.setConditional(hou.parmCondType.HideWhen, f"{{ {DISPLAY_GEO} != rendergeo }}")
    path.setTags({"opfilter": "!!SOP!!", "oprelative": "."})
    return [toggle, menu, path]


def build_hires(guide):
    """The SOP Guide's network, as RBD Packed Object's visualize_hires: for each object this asset made
    (a For-Each over createdObjects(), the iteration from the metadata Block Begin), Transform Pieces
    moves the Render SOP Path's pieces by the matching simulated points, matched by name. The
    references to the asset's parameters are set by wire_hires."""
    for child in guide.children():
        child.destroy()
    meta = guide.createNode("block_begin", "repeat_begin1_metadata1")
    begin = guide.createNode("block_begin", "repeat_begin1")
    fetch = guide.createNode("object_merge", "fetch_hires_geo")
    points = guide.createNode("dopimport", "fetch_transforms")
    pieces = guide.createNode("xformpieces", "transformpieces1")
    end = guide.createNode("block_end", "repeat_end1")
    connect(pieces, [fetch, points])
    end.setInput(0, pieces)
    py = hou.exprLanguage.Python
    set_parm(meta, "method", "metadata")
    set_parm(meta, "blockpath", "../repeat_end1")
    set_parm(begin, "blockpath", "../repeat_end1")
    set_parm(end, "itermethod", "count")
    set_parm(end, "method", "merge")
    set_parm(end, "blockpath", "../repeat_begin1")
    set_parm(end, "iterations", expr='len(hou.node("../..").createdObjects())', lang=py)
    set_parm(points, "doppath", expr='hou.node("..").simulation().dopNetNode().path()', lang=py)
    set_parm(points, "objpattern", lang=py, expr=(
        'node = hou.node("../..")\n'
        'iteration = hou.node("../repeat_begin1_metadata1").geometry().intAttribValue("iteration")\n'
        "\n"
        "return node.createdObjects()[iteration].objid()"))
    set_parm(points, "importstyle", "points")
    set_parm(points, "donotsim", 1)
    end.setDisplayFlag(True)
    end.setRenderFlag(True)
    b3d_hda.tidy(guide)


def wire_hires(asset):
    """Display Geometry's references: Rendering Parameters Volatile shows the simulation geometry, the
    SOP Guide the render geometry, and the guide's Object Merge reads Render SOP Path (Use Object
    Transform as the stage's)."""
    show = f'ch("../{DISPLAY}") && ch("../{DISPLAY_GEO}") == '
    set_parm(find_node(asset, "renderparmsvolatile"), "display", expr=show + "0")
    guide = find_node(asset, HIRES)
    set_parm(guide, "showguide", expr=show + "1")
    fetch = find_node(guide, "fetch_hires_geo")
    set_parm(fetch, "objpath1", f'`chsop("../../{RENDER_PATH}")`')
    set_parm(fetch, "xformtype", expr=f'ch("../../{USE_TRANSFORM}")')


def link(inner, outer, name):
    """Makes every component of inner's parameter tuple `name` a channel reference to outer's."""
    for p in find_tuple(inner, name):
        p.set(find_parm(outer, p.name()))  # a hou.Parm value: a channel reference


def edit_template(entries, name, change):
    """`entries` with `change(template)` applied to the template called `name`, folders included (a copy)."""
    out = []
    for pt in entries:
        pt = pt.clone()
        if pt.type() == hou.parmTemplateType.Folder:
            pt.setParmTemplates(edit_template(pt.parmTemplates(), name, change))
        elif pt.name() == name:
            change(pt)
        out.append(pt)
    return out


def build_stage(sub, rows):
    """The SOP stage inside the asset (STAGE), as RBD Packed Object's create_or_overwrite_attributes:
    Object Merge of the asset's SOP Path -> setup_defaults -> create_name -> set_rest on the creation
    frame only, with setup_velocities (switch_first_frame on the stamped $SF / $OBJCF) -> setup_deforming
    -> OUT. The references to the asset's parameters are set by wire_stage once the asset has them.
    Returns OUT."""
    net = sub.createNode("sopnet", STAGE)
    merge = net.createNode("object_merge", "object_merge")
    # Default Shape as bullet_georep, where it is not Box3D Data's own default and the points have none. (A string's
    # default is not applied to existing points, so the value is written, by a node the Switch skips otherwise.)
    georeps = " ".join(b3d_settings.GEOREP_VALUES)
    shape = b3d_hda.attribute_create(net, "setup_shape", [
        ("bullet_georep", "string", [f'strsplit("{georeps}", " ", ch("../../defaultshape"))'])])
    shape.setInput(0, merge)
    default_shape = next(b3d_settings.literal(pt, "i") for pt, kind in rows if kind == "bullet_georep")
    shape_on = switch(
        net, "switch_shape", [merge, shape],
        f'ch("../../defaultshape") != {default_shape} && !haspointattrib(opinputpath(".", 0), "bullet_georep")')
    defaults = wrangle(net, "setup_defaults", [shape_on],
                       b3d_settings.packed_defaults_vex(rows, "../..", {"bodytype": EFFECTIVE_BODY}), run_over="detail")
    name = wrangle(net, "create_name", [defaults], b3d_settings.NAME_VEX)
    name.addSpareParmTuple(hou.StringParmTemplate("objname", "Object Name", 1))
    # Velocity and Angular Velocity (degrees per second, written as radians) as v and w on the creation frame, unless
    # the points' own v / w are inherited (then the node is skipped, so nothing is added). Before the initial
    # transform, as RBD Packed Object's setup_velocities, so Rotation turns them with the piece.
    velocities = b3d_hda.attribute_create(net, "setup_velocities", [
        ("v", "vector", [f'ch("../../{VEL}{axis}")' for axis in "xyz"]),
        ("w", "vector", [f'rad(ch("../../{ANGVEL}{axis}"))' for axis in "xyz"])])
    velocities.setInput(0, name)
    start_velocity = switch(net, "switch_velocities", [name, velocities], f'!ch("../../{INHERIT_VEL}")')
    rest = wrangle(net, "set_rest", [start_velocity], b3d_settings.REST_VEX, double=True)
    # Initial State's Position and Rotation, per piece about its pivot, after the rest is recorded. The Transform by
    # Attribute turns the points' vectors too (v, w, orient), as RBD Packed Object's apply_initial_xform. Its second
    # input has the points' own pivot, before set_rest writes P there.
    place = wrangle(net, "initial_transform", [rest, name], INITIAL_XFORM_VEX, double=True)
    apply = net.createNode("xformbyattrib", "apply_initial_xform")
    apply.setInput(0, place)
    apply.parm("xformattrib").set("__initialxform")
    net.createNode("null", NO_SOURCE)
    stamps = net.createNode("null", "STAMPS")
    for parm, key in (("frame", "SF"), ("objcf", "OBJCF"), ("objid", "OBJID")):
        stamps.addSpareParmTuple(hou.FloatParmTemplate(parm, key, 1))
        set_parm(stamps, parm, expr=f'stamp("..", "{key}", -1)')
    # After the creation frame: the object's own simulated geometry (SIM_GEO) with the listed attributes copied from
    # the SOP by point name (Overwrite Attributes from SOP, as RBD Packed Object's copy_attribs), unless the whole SOP
    # is read again (a Deforming collider).
    sim = net.createNode("object_merge", "SIM_GEO")
    copy = net.createNode("attribcopy", "copy_attribs")
    connect(copy, [sim, name])
    copy.parm("matchbyattribute").set(1)
    copy.parm("attributetomatch").set("name")
    copy.parm("class").set(3)  # points
    later = switch(net, "switch_reimport", [copy, name])  # its expression: wire_stage
    first = switch(net, "switch_first_frame", [later, apply], 'ch("../STAMPS/frame") == ch("../STAMPS/objcf")')
    # On every import: the deforming attribute, so the solver rebuilds the shapes (skipped when it is off).
    deforming = b3d_hda.attribute_create(net, "setup_deforming", [("deforming", "int", ["1"])])
    deforming.setInput(0, first)
    deform_on = switch(net, "switch_deforming", [first, deforming], f'ch("../../{EFFECTIVE_DEFORM}")')
    out = net.createNode("output", "OUT")
    out.setInput(0, deform_on)
    out.setDisplayFlag(True)
    out.setRenderFlag(True)
    b3d_hda.tidy(net)
    return out


def wire_stage(asset):
    """The stage's references to the asset's parameters: the Object Merge's path (the effective one) and transform
    (Use Object Transform: Into This Object, the DOP network's space, so world space), and the name prefix."""
    stage = find_node(asset, STAGE)
    merge = find_node(stage, "object_merge")
    set_parm(merge, "objpath1", f'`chsop("../../{EFFECTIVE_SOP}")`')
    set_parm(merge, "xformtype", expr=f'ch("../../{USE_TRANSFORM}")')
    set_parm(find_node(asset, "source_transform"), "valvaluef0", expr=f'ch("../{USE_TRANSFORM}")')
    set_parm(find_node(asset, "save_source_geo"), "objpath", expr=f'chsop("../{EFFECTIVE_SOP}")')
    set_parm(find_node(stage, "SIM_GEO"), "objpath1", '../../..:`ch("../STAMPS/objid")`')
    set_parm(find_node(stage, "copy_attribs"), "attribname", f'`chs("../../{OVERWRITE_ATTRIBS}")`')
    set_parm(find_node(stage, "switch_reimport"), "input", expr=whole_sop("../../"))
    set_parm(find_node(asset, "source_reimported"), "valvaluef0", expr=whole_sop("../"))
    set_parm(find_node(stage, "create_name"), "objname", expr=f'chs("../../{OBJECT_NAME}")')


def stamp_sop_geometry(geo):
    """SOP Geometry reads the stage, stamping $SF and $OBJCF for its creation-frame switch, as RBD
    Packed Object's geometry node. Its own Use Object Transform stays off: the stage has no object
    (Houdini 22's SOP Geometry has no OBJ Path to name one), and the Object Merge applies the
    transform."""
    set_parm(geo, "soppath", f"../{STAGE}/OUT")
    set_parm(geo, "usetransform", 0)
    set_parm(geo, "numstamps", 3)
    for i, key in enumerate(("SF", "OBJCF", "OBJID"), start=1):
        set_parm(geo, f"stampname{i}", key)
        set_parm(geo, f"stampvalue{i}", expr=f"${key}")


def wire_overwrite(asset):
    """Every Parameter Operation of the inner SOP Geometry (and its Default Operation): Set Always
    while Overwrite Attributes from SOP is on or the whole SOP is read (whole_sop), else Set Initial."""
    geo = find_node(asset, "geometry")
    ops = [p for p in geo.parms() if p.name().startswith("parmop") or p.name() == "defaultparmop"]
    if not ops:
        raise AssetError(f"{geo.path()} has no Parameter Operation menus for Overwrite Attributes from SOP")
    reimport = f'ch("../{OVERWRITE_FROM_SOP}") || {whole_sop("../")}'
    for p in ops:
        b3d_hda.menu_token_expr(p, reimport, "always", "initial")


def add_display(sub, geo, data):
    """After Box3D Data, as RBD Packed Object: Rendering Parameters Volatile on the SOP Geometry (shown
    with Display Geometry: Simulation), the SOP Guide drawing the render geometry (Render), then the
    Collider Label, which is the asset's output."""
    renderparms = sub.createNode("renderparmsvolatile", "renderparmsvolatile")
    geo.setInput(1, renderparms)
    guide = sub.createNode("sopguide", HIRES)
    guide.setInput(0, data)
    set_parm(guide, "wireframe", 0)
    build_hires(guide)
    # PackedObject: other solvers (FLIP, Vellum, Pyro) collide with it as packed pieces, and the
    # Box3D Solver keeps syncing it per point (any other label makes one body, see isWholeObject).
    label = sub.createNode("colliderlabel", "colliderlabel")
    label.setInput(0, guide)
    set_parm(label, "colliderlabel", "PackedObject")
    label.setDisplayFlag(True)


def build(out_path):
    """Builds and checks the asset, then puts it at `out_path` (left as it was if either fails)."""
    b3d_hda.install_checked(out_path, make)
    print(f"Box3D Packed Object asset: {os.path.normpath(out_path)}")


def make(out_path):
    """The asset in the new file `out_path`, checked."""
    hou.hipFile.clear(suppress_save_prompt=True)
    dopnet = hou.node("/obj").createNode("dopnet", "build")
    sub = dopnet.createNode("subnet", TYPE_NAME)

    obj = sub.createNode("emptyobject", "emptyobject")
    geo = b3d_hda.create(sub, ["sopgeo", "sopgeometry"], "geometry")
    geo.setInput(0, obj)
    # The SOP's path as the object's SourceObject data, on the creation frame, as RBD Packed Object's save_source_geo.
    source_link = sub.createNode("linktosourceobject", "save_source_geo")
    # ... with whether Use Object Transform is on, for the solver's read of the SOP's object transform.
    source_flag = sub.createNode("modifydata", "source_transform")
    source_flag.setInput(0, source_link)
    set_parm(source_flag, "dataname", "SourceObject")
    set_parm(source_flag, "nummods", 1)
    set_parm(source_flag, "valname0", "usetransform")
    set_parm(source_flag, "valtype0", "float")
    attach = sub.createNode("applydata", "applydata1")
    connect(attach, [geo, source_flag])
    set_parm(attach, "activation", expr="$SF == $OBJCF")
    # Whether the whole SOP is read again, kept up to date every step: the solver then leaves the `deforming` pieces to
    # the import (followSourceSops).
    reimported = sub.createNode("modifydata", "source_reimported")
    reimported.setInput(0, attach)
    set_parm(reimported, "dataname", "SourceObject")
    set_parm(reimported, "nummods", 1)
    set_parm(reimported, "valname0", "reimported")
    set_parm(reimported, "valtype0", "float")
    data = sub.createNode("box3d_data", "box3d_data")
    data.setInput(0, reimported)
    add_display(sub, geo, data)

    # The parameters: the Object tab, then each Box3D Data folder as a tab.
    inner = {"emptyobject": obj, "geometry": geo}
    promoted = []  # (inner node, template)
    for node_name, name in OBJECT_PARMS:
        pt = find_tuple(inner[node_name], name).parmTemplate()
        if name == OBJECT_NAME and pt.type() == hou.parmTemplateType.String:
            pt.setDefaultValue(("$OS",))
        promoted.append((inner[node_name], pt))

    # Creation Frame: Empty Object has none; like RBD Packed Object, the object is created on the
    # step its Activation is true, here only on that simulation frame.
    # Defaults to the DOP network's Start Frame, as RBD Packed Object's.
    create_frame = hou.FloatParmTemplate(
        "createframe", "Creation Frame", 1, default_value=(1.0,),
        default_expression=('ch(opcreator(".")+"/startframe")',),
        default_expression_language=(hou.scriptLanguage.Hscript,),
        help="The frame on which the object is created.")
    sim_frame = hou.ToggleParmTemplate(
        "usesimframe", "Creation Frame Specifies Simulation Frame", default_value=False,
        help="When this is on, Creation Frame counts simulation frames ($SF, from the Start Frame). Otherwise it's the scene frame.")
    set_parm(obj, "activation", expr='if(ch("../usesimframe"), $SF, $FF) == ch("../createframe")')

    # Overwrite Attributes from SOP, as RBD Packed Object's: SOP Geometry imports the SOP once on the
    # creation frame (Set Initial) or every step (Set Always), so an animated or deforming SOP reaches
    # the simulation. Wired to the inner SOP Geometry's operations below (wire_overwrite).
    overwrite = hou.ToggleParmTemplate(
        OVERWRITE_FROM_SOP, "Overwrite Attributes from SOP", default_value=False, join_with_next=True,
        help="Copies the listed attributes from the SOP onto the pieces every step, so changes to them reach the simulation. When this is off, each is read once when the object is created.")
    overwrite.hideLabel(True)
    overwrite_attribs = hou.StringParmTemplate(
        OVERWRITE_ATTRIBS, "Overwrite Attributes from SOP", 1, default_value=(OVERWRITE_DEFAULT,),
        disable_when=f"{{ {OVERWRITE_FROM_SOP} == 0 }}",
        help="The point attributes copied from the SOP each step, matched by name. Wildcards work.")
    b3d_hda.attrib_menu(overwrite_attribs, classes="point", source=f"parm:{EFFECTIVE_SOP}")
    reimport = hou.ToggleParmTemplate(REIMPORT_SOP, "Read SOP Every Step", default_value=False,
                                      help="Reads the whole SOP again every step (Deforming colliders).")
    reimport.hide(True)
    deforming = hou.ToggleParmTemplate(
        DEFORMING, "Deforming", default_value=False,
        help="The pieces take their shapes and places from the SOP whenever those change.")

    # Initial Object Type: Body Type and Deforming follow it, unless it is Custom (then they are the user's).
    initial_type = hou.MenuParmTemplate(
        INITIAL_TYPE, "Initial Object Type", INITIAL_ITEMS, INITIAL_LABELS, default_value=0,
        help="What kind of object the pieces are made as. Body Type and Deforming follow it, and Custom lets you set them yourself. A point's own active, animated or deforming attribute still wins.")
    deforming.setConditional(hou.parmCondType.DisableWhen, f"{{ {INITIAL_TYPE} != custom }}")
    effective_body = hou.IntParmTemplate(EFFECTIVE_BODY, "Body Type", 1, default_value=(2,),
                                         default_expression=(BODY_FROM_TYPE,),
                                         default_expression_language=(hou.scriptLanguage.Hscript,))
    effective_deform = hou.IntParmTemplate(EFFECTIVE_DEFORM, "Deforming", 1, default_value=(0,),
                                           default_expression=(DEFORM_FROM_TYPE,),
                                           default_expression_language=(hou.scriptLanguage.Hscript,))
    effective_body.hide(True)
    effective_deform.hide(True)

    # Each Box3D Data folder becomes a tab. Its parameters outside the folders are DOP's own data
    # settings (Activation, Group, Data Name ...): not promoted, so the inner node keeps the values a
    # Box3D Data starts with (copied, their template defaults could differ, e.g. an empty Group).
    tabs = []
    for i, entry in enumerate(without_parmops(data.parmTemplateGroup().entries())):
        if entry.type() == hou.parmTemplateType.Folder:
            tabs.append(hou.FolderParmTemplate(f"b3dpo_tab{i}", entry.label(), entry.parmTemplates(),
                                               folder_type=hou.folderType.Tabs))
    tabs = edit_template(tabs, "bodytype", lambda pt: pt.setConditional(
        hou.parmCondType.DisableWhen, f"{{ {INITIAL_TYPE} != custom }}"))
    # Box3D Data's Add Impact Data moves from CCD & Contacts to the Shape tab, as RBD Packed Object has it with its
    # shape settings (still linked / written by name, wherever it sits). Start Asleep stays in the Sleep tab.
    object_level = [pt for pt in value_templates(tabs) if pt.name() in b3d_settings.SKIP]
    tab_folders, moved = pull(tabs, lambda pt: pt.name() == IMPACT_TOGGLE)
    tabs = [t for t in tab_folders if t.parmTemplates()]
    shape_tab = next((t for t in tabs if t.label() == "Shape"), None)
    if not moved or shape_tab is None:
        raise AssetError(f"{data.path()} has no {IMPACT_TOGGLE} or no Shape folder for the Shape tab")
    shape_tab.setParmTemplates(list(shape_tab.parmTemplates()) + moved)
    names = [pt for _, pt in promoted]
    names[1:1] = [create_frame, sim_frame]
    names += [initial_type, overwrite, overwrite_attribs, reimport, deforming, effective_body, effective_deform]
    # Geometry Source above SOP Path, which only the SOP choice uses. The stage reads the path the choice gives.
    geo_source = hou.MenuParmTemplate(
        GEO_SOURCE, "Geometry Source", tuple(token for token, _ in GEO_SOURCES),
        tuple(label for _, label in GEO_SOURCES), default_value=0,
        help="Where the pieces come from. The SOP Path, or the geometry wired into the DOP network's first to fourth input.")
    effective_sop = hou.StringParmTemplate(
        EFFECTIVE_SOP, "SOP Path", 1, default_value=("",),
        default_expression=(f'ifs(ch("{GEO_SOURCE}") == 0, chs("{SOP_PATH}"), '
                            f'dopcontextgeo(".", ch("{GEO_SOURCE}") - 1))',),
        default_expression_language=(hou.scriptLanguage.Hscript,))
    effective_sop.hide(True)
    at = next(i for i, pt in enumerate(names) if pt.name() == SOP_PATH)
    names[at].setConditional(hou.parmCondType.DisableWhen, f"{{ {GEO_SOURCE} != sop }}")
    names[at:at] = [geo_source]
    names.append(effective_sop)
    names += display_templates()
    group = hou.ParmTemplateGroup()
    group.append(hou.FolderParmTemplate("b3dpo_object", "Object", names, folder_type=hou.folderType.Tabs))
    group.append(hou.FolderParmTemplate("initial_state", "Initial State",
                                        initial_state_templates(),
                                        folder_type=hou.folderType.Tabs))
    for tab in tabs:
        group.append(tab)
    rows = [r for _, rs in b3d_settings.settings(data) for r in rs]

    # The SOP stage, read by SOP Geometry (whose SOP Path and Use Object Transform are no longer the
    # asset's: the stage reads them).
    build_stage(sub, rows)
    stamp_sop_geometry(geo)
    promoted = [(node, pt) for node, pt in promoted if pt.name() not in (SOP_PATH, USE_TRANSFORM)]
    b3d_hda.tidy(sub)

    asset = b3d_hda.create_asset(sub, out_path, TYPE_NAME, LABEL, 0, 0)
    definition = asset.type().definition()
    definition.setParmTemplateGroup(group)
    definition.setIcon(ICON)
    b3d_hda.set_tab_submenu(definition)
    b3d_hda.add_python_module(definition)
    definition.setComment("Packed geometry as a Box3D object, like RBD Packed Object. Settings that differ "
                          "from Box3D Data's defaults become point attributes, and a point's own attribute wins.")
    definition.addSection("Help", HELP_CARD)  # the help card (F1 on the node)

    asset.allowEditingOfContents()
    wire_stage(asset)
    wire_hires(asset)
    wire_overwrite(asset)
    for node, pt in promoted:
        link(node, asset, pt.name())
    inner_data = asset.node("box3d_data")
    for pt in object_level:
        link(inner_data, asset, pt.name())
    # The linked parameters' operations: a new data node starts at Use Default, and only an edit by
    # hand (or hou.Parm.set) switches it to Set Initial; a channel reference does not, so without
    # this the inner node would keep its built-in defaults whatever the asset's values.
    b3d_hda.set_operations(inner_data, "initial")
    definition.updateFromNode(asset)
    definition.save(out_path, asset)
    check(out_path, dopnet)


def point_values(sop, names):
    """The `names` attributes of the first point of the SOP `sop`, None for one it has not."""
    geo = sop.geometry()
    expect(geo is not None and geo.points(), f"check: {sop.path()} has no points ({sop.errors()})")
    return {n: geo.points()[0].attribValue(n) if geo.findPointAttrib(n) else None for n in names}


def check(out_path, dopnet):
    """On a fresh instance of the saved asset: Friction 0.25 and Kinematic become point attributes
    (friction, active, animated), Bounce left at its default writes none, a point's own friction is
    kept, Add Impact Data reaches the inner Box3D Data, and Initial State / Deforming write v, w and
    deforming."""
    hou.hda.installFile(out_path, force_use_assets=True)
    sop = hou.node("/obj").createNode("geo", "probe_geo")
    for child in sop.children():
        child.destroy()
    box = sop.createNode("box", "box")
    pack = sop.createNode("pack", "pack")
    pack.setInput(0, box)
    pack.setDisplayFlag(True)
    probe = dopnet.createNode(TYPE_NAME, "probe")
    for name, value in ((SOP_PATH, pack.path()), ("friction", 0.25), (INITIAL_TYPE, "custom"), ("bodytype", 1),
                        ("defaultshape", 1), (IMPACT_TOGGLE, 1)):
        set_named(probe, name, value)
    out = find_node(probe, f"{STAGE}/OUT")
    got = point_values(out, ("friction", "active", "animated", "bounce", "name", "bullet_georep"))
    expect(got["friction"] is not None and abs(got["friction"] - 0.25) <= 1e-6 and got["active"] == 0
           and got["animated"] == 1,
           f"check: friction / active / animated on the points {got}, expected 0.25 / 0 / 1")
    expect(got["bullet_georep"] == "sphere",
           f"check: Default Shape Sphere wrote bullet_georep {got['bullet_georep']!r}, expected 'sphere'")
    expect(got["bounce"] is None, "check: bounce left at its default was written as an attribute")
    expect(got["name"], "check: the points got no name")
    expect(find_parm(find_node(probe, "box3d_data"), IMPACT_TOGGLE).eval() == 1,
           "check: Add Impact Data does not reach the inner Box3D Data")
    check_display(probe)
    check_overwrite(probe)
    # A point's own friction is kept.
    attr = wrangle(sop, "own_friction", [pack], "f@friction = 0.75;")
    attr.setDisplayFlag(True)
    set_named(probe, SOP_PATH, attr.path())
    own = point_values(out, ("friction",))["friction"]
    expect(own is not None and abs(own - 0.75) <= 1e-6, f"check: a point's own friction 0.75 came out as {own}")
    # Initial State: with Inherit Velocity on no v is written, Velocity / Angular Velocity once it is off (its default);
    # Deforming writes deforming and does not re-import (RBD Packed Object's does not).
    set_parm(probe, INHERIT_VEL, 1)
    expect(point_values(out, ("v",))["v"] is None, "check: Inherit Velocity on still wrote v (it should add nothing)")
    for name, value in ((INHERIT_VEL, 0), (INITIAL_TYPE, "custom"), (DEFORMING, 1), (VEL, (1, 2, 3)),
                        (ANGVEL, (180, 0, 0))):
        set_named(probe, name, value)
    got = point_values(out, ("v", "w", "deforming"))
    expect(got["v"] is not None and max(abs(x - y) for x, y in zip(got["v"], (1, 2, 3))) <= 1e-5,
           f"check: Velocity (1, 2, 3) wrote v {got['v']}")
    expect(got["w"] is not None and abs(got["w"][0] - 3.14159265) <= 1e-4,
           f"check: Angular Velocity 180 degrees per second wrote w {got['w']}, expected pi radians")
    expect(got["deforming"] == 1, f"check: Deforming wrote deforming {got['deforming']}, expected 1")
    expect(import_operation(probe).evalAsString() == "initial",
           "check: Deforming re-imports the SOP (Set Always); the solver follows the source itself")
    sop.destroy()


def check_display(probe):
    """Display Geometry: Simulation shows the object's geometry, Render the SOP Guide; the collider label."""
    shown, guide = find_parm(find_node(probe, "renderparmsvolatile"), "display"), find_node(probe, HIRES)
    seen = []
    for value in (0, 1):
        set_parm(probe, DISPLAY_GEO, value)
        seen.append((shown.eval(), find_parm(guide, "showguide").eval()))
    set_parm(probe, DISPLAY_GEO, 0)
    expect(seen == [(1, 0), (0, 1)],
           f"check: Display Geometry Simulation / Render gives (geometry shown, guide shown) {seen}, "
           "expected (1, 0) / (0, 1)")
    expect(find_parm(find_node(probe, "colliderlabel"), "colliderlabel").eval() == "PackedObject",
           "check: the Collider Label is not 'PackedObject' (the solver would treat the object as one body)")


def import_operation(probe):
    """The first Parameter Operation menu of the inner SOP Geometry."""
    ops = [p for p in find_node(probe, "geometry").parms() if p.name().startswith("parmop")]
    expect(ops, "check: no Parameter Operation menus on the SOP Geometry")
    return ops[0]


def check_overwrite(probe):
    """Overwrite Attributes from SOP: the inner SOP Geometry's operations follow it (Set Initial off, Always on)."""
    seen = []
    for value in (0, 1):
        set_parm(probe, OVERWRITE_FROM_SOP, value)
        seen.append(import_operation(probe).evalAsString())
    set_parm(probe, OVERWRITE_FROM_SOP, 0)
    expect(seen == ["initial", "always"],
           f"check: Overwrite Attributes from SOP off / on gives {seen}, expected Set Initial / Set Always")


def main():
    if len(sys.argv) != 2:
        print(__doc__)
        return 0
    build(sys.argv[1])
    return 0


if __name__ == "__main__":
    sys.exit(main())
