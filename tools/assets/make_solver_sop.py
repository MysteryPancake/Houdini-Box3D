"""Builds the Box3D Solver SOP digital asset (a SOP, like RBD Bullet Solver) with hython.

    hython tools/assets/make_solver_sop.py <output .hda> [<box3d_packedobject .hda>]

The build runs this after make_packed_object.py (cmake/Assets.cmake, BOX3DDOP_MAKE_HDA), writing
houdiniX.Y/otls/box3d_solver_sop.hda. The plugin and the Box3D Packed Object asset must exist: the
asset contains a Box3D Solver DOP and two Box3D Packed Objects, and their parameters are copied
from them. Pass the Box3D Packed Object .hda to install it first (the build does).

Inputs:

    0  Geometry      pieces, packed or not. Simulated, unless a proxy is connected
    1  Constraints   constraint network (two-point lines); its subnet input is coloured pink
    2  Proxy         pieces simulated in place of Geometry; Geometry follows them
    3  Collision     colliders, static, animated or deforming (Collision Type)

Unpacked inputs are packed by `name` (by connectivity when nothing is named), as RBD Bullet Solver.

Outputs: 0-2 as the inputs (moved by the simulation), 3 Simulation Points (one point per piece),
The collision shapes are the asset's Guide Geometry (GUIDE_GEO), not an output.

Inside:

    IN_* nulls -> sim_source (Proxy when it has points, else Geometry) -> prepare_pieces (pack mode)
      -> dopnet (SOP-level DOP network); IN_collision -> prepare_collision (pack mode) -> collision_rest
      (rest from a Time Shift to the start frame) -> dopnet input 2
      dopnet: pieces (Box3D Packed Object, Geometry Source: First Context Geometry)
              -> constraint_geometry (SOP Geometry DOP, the pieces' ConstraintGeometry from the Second
                 Context Geometry, only when input 1 has points, or is wired with Overwrite with SOP on and Emit RBDs
                 off; every Box3D and SideFX constraint relationship merged into it as its data)
              collision (Box3D Packed Object, convex hulls, Geometry Source: Third Context Geometry, only when Use External
                         Collisions is on and input 3 has points; Collision Type Animated / Deforming: Kinematic and re-imported every step, else Static)
                         merged in after the constraint network
              -> multisolver (FORCES/PRESOLVE, box3d_solver, FORCES/POSTSOLVE) -> output
              FORCES: DOP subnet, the asset's dive target, with subnet outputs PRESOLVE (output 0) and
                      POSTSOLVE (output 1) for POP forces and other microsolvers run before / after
                      the Box3D Solver
    import_points (DOP Import, Fetch Geometry of the pieces) -> pscale folded into scale -> points_only ->
      sim_points (one point per piece, Bullet's P / orient / pivot / restxform) -> simulation points output (given a
      scale where there is none), and Transform Pieces
      (no rest) onto names_geometry and names_proxy (names mode) -> geometry, proxy outputs; the geometry
      output's faster box3d_move_pieces reads the imported points (sim_points with Replicate RBDs on)
    import_constraints (DOP Import of the pieces' ConstraintGeometry) -> switchif_keepbroken (broken
      removed unless Export Broken Constraints) -> Transform Pieces onto the simulation points (world
      anchors reset), or box3d_move_pieces with Constraint Network on -> constraints output
    Geometry, constraints and proxy outputs: the inputs before the Start Frame (switchif_beforestart*); the
      proxy output is empty with no Proxy input (switch_proxy_connected)
    import_impacts (DOP Import Records of the pieces' Impacts) -> IMPACTS null, merged out by Fetch Impacts
    import_shapes (DOP Import of the objects' Box3DShapes data, written by the solver's Export Collision
      Shapes) -> tint_shapes (Shape Color) -> switch_show_shapes -> GUIDE_GEO

Its parameters: Reset Simulation and Start Frame above the tabs; then the tabs Setup (here Solver: a General
folder with World Scale and Time Scale, a Simulation folder with the solver's own settings, Solve on Creation Frame
and Cache Simulation joined to Cache Memory (MB),
then its contact settings in a Contacts folder, and the closed Sleeping (Allow Sleeping)
folder), Properties (here Pieces: Box3D Packed Object's Box3D Data folders for the simulated pieces: Shape, Body,
Material, CCD & Contacts, Sleep, with Override Attributes from SOP), Collision (a Collision
Geometry folder whose header toggle is Enable Collision Geometry, holding Collision Type and the
collider's Shape, Material and Contacts settings, collision_* names), Forces (a Gravity folder with Add Gravity as its header checkbox;
Force DOPs and Bounce / Friction folders), Constraints (Break Thresholds and Export Broken Constraints), Visualization (Show Collision Shape and Shape Color; the collider's Show Geometry,
Show Collision Shape and Color), Advanced (Stability, Sticky Collisions, Performance and Collision folders, and Constraints with a folder per joint type), and Output, always last (Impact Data with
Fetch Impacts, Attributes with Aging, Transfer Attributes and Transfer to Geometry / Proxy Geometry). Every folder is open
except Impact Data and Sleeping and the joint folders. Each inner parameter is a channel reference to the outer
one.
A Box3D Data parameter whose name the solver already uses gets a "piece_" prefix.

Any problem is an error that names what is missing or wrong (b3d_hda.AssetError), and the script exits 1.
"""

import os
import sys

import hou

# No __pycache__ next to the scripts (they are imported from this folder).
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import b3d_hda  # noqa: E402  (beside this script)
from b3d_hda import (AssetError, channel_reference, expect, find_node, find_parm, find_tuple, labels,  # noqa: E402
                     pull, set_parm, value_templates, without_parmops)
from b3d_solver_common import (  # noqa: E402
    DOP_WORLD_SCALE,
    GLOBAL_SUBSTEPS,
    CACHE_ENABLED,
    EMIT,
    REPLICATE,
    OVERWRITE_FROM_SOP,
    OVERWRITE_ATTRIBS,
    OVERWRITE_DEFAULT,
    CACHE_MEMORY,
    COLLISION_TYPE,
    as_collapsible,
    collapsible,
    COLLIDER_DROPPED,
    COLLIDER_FOLDERS,
    COLLIDER_RELABEL,
    COLLISION_SOURCE,
    DIVE_TARGET,
    CONTEXT_GEOMETRY,
    DOP_COLLISION,
    DOP_PIECES,
    DOPNET_PARMS,
    drop_templates,
    flatten_folders,
    FETCH_GEOMETRY,
    FETCH_IMPACTS,
    group_tab,
    ICON,
    IMPACT_SPEED,
    IMPACT_TOGGLE,
    INITIAL_TYPE,
    USE_GROUND,
    IMPACTS,
    INPUT_LABELS,
    LABEL,
    OUTPUT_LABELS,
    PACKED_OBJECT,
    row_of,
    PIECES_DROPPED,
    rename_templates,
    GUIDE_GEO,
    SHAPE_CONVEX,
    SHAPES_COLOR,
    SHAPES_TOGGLE,
    SHOW_COLLISION,
    SHOW_COLLISION_SHAPES,
    SHOW_CONSTRAINTS,
    FALSE_COLOR_MODE,
    FALSE_COLOR_ATTRIB,
    SHOW_IMPACTS,
    CONTACTS_TOGGLE,
    CONTACT_NORMAL_LENGTH,
    CONTACT_BY_IMPULSE,
    CONTACT_IMPULSE_SCALE,
    VISUALIZE,
    SHOW_GUIDES,
    GUIDE_RADIUS,
    COLLISION_COLOR,
    AGING_PARMS,
    ADD_GRAVITY,
    START_ASLEEP,
    STATIC_COLLIDER_FOLDERS,
    STATIC_DATA,
    solver_folders,
    SOLVER_FOLDERS,
    START_FRAME,
    TRANSFER_ATTRIBUTES,
    TRANSFER_ATTRIBUTES_DEFAULT,
    TRANSFER_TO,
    TYPE_NAME,
    USE_COLLISIONS,
)
from b3d_solver_activeage import active_age_templates  # noqa: E402
from b3d_solver_updates import reload_template, update_folder, wire_constraint_updates  # noqa: E402
from b3d_solver_breaks import break_items  # noqa: E402
from b3d_solver_constraints import constraint_items, finish_constraints  # noqa: E402
from b3d_solver_help import HELP_CARD  # noqa: E402

STATE_NAME = "box3d_solver_sop"  # no dot: the viewer state's hotkey context is built from it
STATE_FILE = "b3d_solver_state.py"  # the viewer state's source, beside this script
from b3d_solver_ground import (  # noqa: E402
    finish_ground,
    GROUND_DATA,
    GROUND_MATERIAL,
    GROUND_SIZE,
    GROUND_ROT,
    ground_items,
    ground_visualization,
)
from b3d_solver_network import (  # noqa: E402
    build_network,
    finish_false_color,
    KEEP_BROKEN,
    scale_joint_settings,
    scale_settings,
    scale_solver,
    SOLVE_FIRST,
    SOLVE_FIRST_PARM,
    COLLISION_SOLVE_FIRST,
    WORLD_SCALE,
    WORLD_SCALE_TOGGLE,
)


# Nodes inside whose errors and warnings show on the asset (b3d_hda.set_message_nodes): the solver, which says
# when constraints name no joint type or no piece. Not the packing steps: their cleanup nodes warn about
# attributes and groups that are not there, on every cook.
MESSAGE_NODES = ["dopnet/box3d_solver"]
DOP_SUBSTEPS = "substep"

# Create Convex Hull per Set of Connected Primitives defaults on for the pieces and the collider, as RBD Bullet
# Solver sets bullet_groupconnected on its objects: pieces sharing a `name` are packed together and must not merge
# into one hull. The Pieces and Collision tabs' checkboxes (prefixed or not) are linked to the inner objects.
HULL_PER_CONNECTED = "hullperconnected"


# Pieces settings whose default on the SOP is RBD Bullet Solver's, not Box3D Data's (Bounce: 0.25, as RBD Configure).
PIECE_DEFAULTS = {"bounce": 0.25}


def default_hull_per_connected(templates):
    """`templates` with the Hull per Connected toggle (under its own or a prefixed name) defaulting on, and the
    settings in PIECE_DEFAULTS at the SOP's own defaults."""
    out = list(templates)
    for t in out:
        if t.type() == hou.parmTemplateType.Toggle and t.name().endswith(HULL_PER_CONNECTED):
            t.setDefaultValue(True)
        elif t.name() in PIECE_DEFAULTS:
            t.setDefaultValue((PIECE_DEFAULTS[t.name()],))
    return out



def labelled(folders, label, owner):
    """The folder called `label` among the templates `folders`, which come from the node `owner`."""
    for f in folders:
        if f.type() == hou.parmTemplateType.Folder and f.label() == label:
            return f
    raise AssetError(f"{owner.path()} has no {label} folder; its folders: {[f.label() for f in folders]}")


def index_of(templates, name):
    """Where the parameter `name` is among `templates`."""
    for i, pt in enumerate(templates):
        if pt.name() == name:
            return i
    raise AssetError(f"no {name} among the settings {[pt.name() for pt in templates]}")


def inner_links(sub, node, names):
    """Links of `node`'s parameters to the asset's, from (inner tuple name, outer tuple name) pairs, as (the node's path
    relative to `sub`, inner name, outer name): paths, since the subnet node is replaced by the asset instance."""
    path = sub.relativePathTo(node)
    return [(path, inner, outer) for inner, outer in names]


def own_names(templates):
    """The parameters under `templates` as (name, name) pairs, for inner_links."""
    return [(pt.name(), pt.name()) for pt in value_templates(templates)]


def data_folders(packed):
    """A Box3D Packed Object's Box3D Data folders. Found by content (folders holding parameters its
    inner Box3D Data has), not by name: Houdini merges adjacent tabs into one folder set and renames
    all but the first (b3dpo_object_1 ...), and Object and Initial State come before them."""
    names = {pt.name() for pt in find_node(packed, "box3d_data").parmTuples()}
    found = [e for e in packed.parmTemplateGroup().entries()
             if e.type() == hou.parmTemplateType.Folder and e.label() not in ("Object", "Initial State")
             and any(pt.name() in names for pt in value_templates(e.parmTemplates()))]
    if not found:
        raise AssetError(f"no Box3D Data folders on {packed.path()}")
    return found


class SolverTabs:
    """The Box3D Solver DOP's own tabs, by label, pulled apart by parameter name: Contacts, Sleeping and Aging become
    folders at the end of the Solver tab, Bounce / Friction goes to Forces, Impact Min Speed and Export Collision Shapes
    to Output and Visualization. Its Collision, Aging and Output tabs end up empty and are dropped, so the SOP's
    Collision tab is only about the Collision input."""

    def __init__(self, solver):
        parms = solver.parmTemplateGroup()
        parms.remove(DOP_WORLD_SCALE)  # the asset's (scale_solver), so not promoted
        self.path = solver.path()
        self.tabs = {t.label(): list(t.parmTemplates()) for t in solver_folders(without_parmops(parms.entries()))}
        if not self.tabs:
            raise AssetError(f"no parameter folders found on {self.path}")

    def names(self):
        """Every setting on the tabs, as (name, name) pairs."""
        return own_names([pt for contents in self.tabs.values() for pt in contents])

    def take(self, names):
        """The settings called `names`, taken off the tabs."""
        taken = []
        for label, contents in self.tabs.items():
            self.tabs[label], got = pull(contents, lambda pt: pt.name() in names)
            taken += got
        missing = set(names) - {pt.name() for pt in taken}
        if missing:
            raise AssetError(f"{self.path} has no {', '.join(sorted(missing))}")
        return taken

    def tab(self, label):
        """What is left of the tab `label`, taken off the tabs."""
        contents = drop_templates(self.tabs.pop(label, []), set())
        if not contents:
            raise AssetError(f"{self.path} has no {label} tab, or nothing is left on it")
        return contents

    def rest(self):
        """The other tabs that have something left, as (label, contents)."""
        left = [(label, drop_templates(contents, set())) for label, contents in self.tabs.items()]
        return [(label, contents) for label, contents in left if contents]


# The Solver and Pieces tabs are labelled as RBD Bullet Solver's Setup and Properties.
TAB_LABELS = {"Solver": "Setup", "Pieces": "Properties"}


def build(out_path, packed_hda=None):
    """Builds and checks the asset, then puts it at `out_path` (left as it was if either fails)."""
    b3d_hda.install_checked(out_path, lambda path: make(path, packed_hda))
    print(f"Box3D Solver SOP asset: {os.path.normpath(out_path)}")


def make(out_path, packed_hda):
    """The asset in the new file `out_path`, checked."""
    sub = new_subnet(packed_hda)
    group, links, constraint_links = interface(sub, *build_network(sub))
    asset = b3d_hda.create_asset(sub, out_path, TYPE_NAME, LABEL, 1, 4)
    definition = asset.type().definition()
    set_up_definition(asset, definition, group)
    asset.allowEditingOfContents()
    wire(asset, links, constraint_links)
    definition.updateFromNode(asset)
    set_guide_geometry(definition)
    definition.save(out_path, asset)
    # Labels last, saved without the node so nothing regenerates the DialogScript over them.
    b3d_hda.edit_dialog_script(definition, INPUT_LABELS, OUTPUT_LABELS)
    definition.save(out_path)

    check(out_path)


def new_subnet(packed_hda):
    """The empty subnet the asset is made from, in a new scene with the Box3D Packed Object asset installed."""
    hou.hipFile.clear(suppress_save_prompt=True)
    # After the clear, not before: clearing drops a file installed with installFile when an earlier build in the
    # same session uninstalled it (b3d_hda.install_checked, which installs the Packed Object's file, does),
    # which leaves the type uncreatable in the network.
    if packed_hda:
        hou.hda.installFile(packed_hda, force_use_assets=True)
    if hou.nodeType(hou.dopNodeTypeCategory(), PACKED_OBJECT) is None:
        raise AssetError(f"the {PACKED_OBJECT} asset is not installed (build it with make_packed_object.py)")
    geo = hou.node("/obj").createNode("geo", "build")
    for child in geo.children():
        child.destroy()
    return geo.createNode("subnet", TYPE_NAME)


def interface(sub, dopnet, solver, pieces):
    """The asset's parameters: Reset Simulation and Start Frame above the tabs, then the tabs in RBD Bullet Solver's
    order, any other tab of the solver's before Visualization, and Output always last. Returns (the
    ParmTemplateGroup, the links to the inner nodes, those of the constraint relationships among them)."""
    collision, ground = find_node(dopnet, "collision"), find_node(dopnet, GROUND_DATA)
    solver_tabs = SolverTabs(solver)
    links = inner_links(sub, solver, solver_tabs.names())
    top, cache_items = dopnet_items(dopnet)
    links += inner_links(sub, dopnet, own_names(top + cache_items) + [(DOP_SUBSTEPS, GLOBAL_SUBSTEPS)])
    links += inner_links(sub, pieces, [(SOLVE_FIRST_PARM, SOLVE_FIRST)])
    links += inner_links(sub, collision, [(SOLVE_FIRST_PARM, COLLISION_SOLVE_FIRST)])

    solver_folder_items = [collapsible(f"b3dsop_{label.lower()}", label, solver_tabs.take(names), open_folder=is_open)
                           for label, names, is_open in SOLVER_FOLDERS]
    aging, speed, size, shapes, contacts = [solver_tabs.take(names) for names in (
        AGING_PARMS, (IMPACT_SPEED,), (GROUND_SIZE,), (SHAPES_TOGGLE,), (CONTACTS_TOGGLE,))]

    collider_items, collider_links = collider_folders(sub, collision, find_node(dopnet, STATIC_DATA))
    ground_folder, ground_links = ground_items(ground)
    add_ground_size(ground_folder, size)
    constraint_folders, constraint_links = constraint_items(dopnet, sub)
    links += collider_links + ground_links + constraint_links

    tabs = [("Solver", group_tab("Solver", solver_tab(solver_tabs.tab("Solver"), cache_items) + solver_folder_items)),
            ("Collision", collision_tab(collider_items, ground_folder)),
            ("Forces", group_tab("Forces", forces_tab(solver_tabs.tab("Forces")))),
            ("Constraints", constraints_tab())]
    advanced = group_tab("Advanced", advanced_tab(solver_tabs.tab("Advanced"), constraint_folders))
    tabs += [(label, group_tab(label, contents)) for label, contents in solver_tabs.rest()]

    # A Box3D Data setting with the name of one of the asset's other parameters gets a prefix.
    taken = {outer for _, _, outer in links} | {TRANSFER_ATTRIBUTES} | {name for name, _ in TRANSFER_TO.values()}
    taken.update(name for _, contents in tabs + [("Advanced", advanced)] for name, _ in own_names(contents))
    pieces_items, impact, pieces_links = pieces_tab(sub, pieces, taken)
    links += pieces_links
    tabs.insert(1, ("Pieces", pieces_items))
    tabs += [("Visualization", visualization_tab(shapes[0], contacts[0])), ("Advanced", advanced),
             ("Output", output_tab(impact, speed, aging))]

    group = hou.ParmTemplateGroup()
    for pt in top:
        group.append(pt)
    for i, (label, contents) in enumerate(tabs):
        group.append(hou.FolderParmTemplate(f"b3dsop_tab{i}", TAB_LABELS.get(label, label), contents,
                                            folder_type=hou.folderType.Tabs))
    names = [pt.name() for pt in group.entriesWithoutFolders()]
    clashes = sorted({name for name in names if names.count(name) > 1})
    if clashes:
        raise AssetError(f"parameter names used twice on the asset: {clashes}")
    return group, links, constraint_links


def dopnet_items(dopnet):
    """What the DOP network's own parameters give: (Reset Simulation and Start Frame, above the tabs; Cache Simulation
    and Cache Memory, for the Solver tab)."""
    find_parm(dopnet, "resimulate")
    reset = hou.ButtonParmTemplate(
        "resimulate", "Reset Simulation",
        script_callback="kwargs['node'].node('dopnet').parm('resimulate').pressButton()",
        script_callback_language=hou.scriptLanguage.Python,
        help="Clears the cached sim and runs it again from the start frame.")
    b3d_hda.show_in_toolbar(reset)  # as RBD Bullet Solver's
    start_frame, cache_toggle = [find_tuple(dopnet, name).parmTemplate() for name in DOPNET_PARMS]
    # Cache Simulation as RBD Bullet Solver's: a checkbox with its label hidden, joined to Cache Memory (MB), which
    # it enables (any checkbox the DOP network has on that row is left out).
    cache_memory = [pt for pt in row_of(dopnet, CACHE_MEMORY) if pt.type() != hou.parmTemplateType.Toggle]
    if not cache_memory:
        raise AssetError(f"{dopnet.path()} has no parameter {CACHE_MEMORY}; its parameters: {labels(dopnet)}")
    cache_toggle.hideLabel(True)
    cache_toggle.setJoinWithNext(True)
    for pt in cache_memory:
        own = pt.conditionals().get(hou.parmCondType.DisableWhen, "")
        pt.setConditional(hou.parmCondType.DisableWhen, f"{own} {{ {CACHE_ENABLED} == 0 }}".strip())
    return [reset, start_frame], [cache_toggle] + cache_memory


def solver_tab(items, cache_items):
    """The Solver tab's General folder (World Scale, Time Scale) and Simulation folder: the solver's other settings
    `items` with Global Substeps, then Solve on Creation Frame, Emit RBDs, Replicate RBDs and `cache_items`."""
    # World Scale (RBD Bullet Solver's usescale / Bullet World Scale).
    use_scale = hou.ToggleParmTemplate(WORLD_SCALE_TOGGLE, "Use World Scale", default_value=False,
                                       join_with_next=True,
                                       help="Simulates the scene scaled by World Scale.")
    use_scale.hideLabel(True)
    world_scale = hou.FloatParmTemplate(
        WORLD_SCALE, "World Scale", 1, default_value=(1.0,), min=0.01, max=100.0, min_is_strict=True,
        help="Scales the inputs by this for the simulation and the outputs back. Use it when pieces are "
             "much smaller or larger than about 1 unit.")
    world_scale.setConditional(hou.parmCondType.DisableWhen, f"{{ {WORLD_SCALE_TOGGLE} == 0 }}")
    items = list(items)
    general = [use_scale, world_scale, items.pop(index_of(items, "timescale"))]

    # Slider 1 to 10, no upper limit when typed. Above the DOP's Substeps.
    global_substeps = hou.IntParmTemplate(
        GLOBAL_SUBSTEPS, "Global Substeps", 1, default_value=(1,), min=1, max=10, min_is_strict=True,
        max_is_strict=False,
        help="Splits each time step into this many smaller ones. Raise it for fast or fine motion.")
    at = index_of(items, "substeps")
    items[at].setLabel("Substeps")
    items.insert(at, global_substeps)
    # As on RBD Bullet Solver's first tab, linked to the pieces' Packed Object. The collider's is on Advanced.
    solve_first = hou.ToggleParmTemplate(
        SOLVE_FIRST, "Solve on Creation Frame", default_value=False,
        help="Simulates the pieces on the frame they appear. When this is off, they start moving one frame later.")
    # Emit RBDs (b3d_solver_emit.py) and Replicate RBDs on one row, as RBD Bullet Solver's.
    emit = hou.ToggleParmTemplate(
        EMIT, "Emit RBDs", default_value=False, join_with_next=True,
        help="Adds the input pieces again every frame, renamed with the frame. Pieces whose rbdbullet_emit "
             "attribute is 0 are added once.")
    replicate = hou.ToggleParmTemplate(
        REPLICATE, "Replicate RBDs", default_value=False,
        help="Gives pieces copied during the simulation their own geometry in the outputs. A copy sharing a name "
             "gets _r and a number.")
    return [collapsible("b3dsop_general", "General", general),
            collapsible("b3dsop_simulation", "Simulation", items + [solve_first, emit, replicate] + cache_items)]


def collider_folders(sub, collision, static_data):
    """The collider's Shape, Material and CCD & Contacts folders, every name prefixed (they would clash with the
    pieces' and the solver's), Default Shape defaulting to Convex Hull, and their links to the `collision` object. The
    Static Object's Box3D Data (`static_data`) takes the same Material settings (friction, bounce ...)."""
    tabs = [t for t in data_folders(collision) if t.label() in COLLIDER_FOLDERS]
    if len(tabs) != len(COLLIDER_FOLDERS):
        raise AssetError(f"{collision.path()} has the folders {[t.label() for t in tabs]}, expected {COLLIDER_FOLDERS}")
    tabs = drop_templates(tabs, COLLIDER_DROPPED)
    renames = {pt.name(): f"collision_{pt.name()}" for pt in value_templates(tabs)}
    folders = []
    for i, tab in enumerate(rename_templates(tabs, renames)):
        templates = default_hull_per_connected(tab.parmTemplates())
        for t in templates:
            if t.name() == "collision_defaultshape":
                t.setDefaultValue(list(t.menuItems()).index(SHAPE_CONVEX))
        label = COLLIDER_RELABEL.get(tab.label(), tab.label())
        folder = hou.FolderParmTemplate(f"b3dsop_collider{i}", label, templates, folder_type=hou.folderType.Simple)
        # Disabled with Enable Collision Geometry off. Shape and Contacts are for packed pieces: off for a Static
        # Object too (the groups OR together).
        off = f"{{ {USE_COLLISIONS} == 0 }}"
        if folder.label() in STATIC_COLLIDER_FOLDERS:
            off += f" {{ {COLLISION_SOURCE} == 1 }}"
        folder.setConditional(hou.parmCondType.DisableWhen, off)
        folder.setTags({**folder.tags(), "group_type": "simple"})
        folders.append(folder)
    links = inner_links(sub, collision, renames.items())
    links += inner_links(sub, static_data, [(old, new) for old, new in renames.items() if old in GROUND_MATERIAL])
    return folders, links


def collision_tab(collider_items, ground_folder):
    """The Collision tab: one open Collision Geometry folder with Enable Collision Geometry as its header checkbox, laid
    out as RBD Bullet Solver's (the toggle just before the folder, drawn in its header; the collider's folders
    `collider_items` inside it), then Ground Collision with Ground Type in its header."""
    use_collisions = hou.ToggleParmTemplate(
        USE_COLLISIONS, "Enable Collision Geometry", default_value=True,
        help="Collides the pieces with the Collision input. When this is off, the Collision input is ignored.")
    source = hou.MenuParmTemplate(
        COLLISION_SOURCE, "Collide As", ("0", "1"),  # numeric tokens: the conditions compare numbers
        menu_labels=("Packed Pieces", "Static Object"), default_value=0,
        help="With Packed Pieces, each piece is a body, as the Geometry input. With Static Object, the whole input is one static mesh, or a height field if it has one. It's only for colliders that never move.")
    animated = hou.MenuParmTemplate(
        COLLISION_TYPE, "Collision Type", ("static", "animated", "deforming"),
        menu_labels=("Static", "Animated", "Deforming"), default_value=1,
        help="With Static, the collision stays where it starts. With Animated, it follows its animation and pushes what it hits. With Deforming, it does the same but rebuilds the shape every step (slower). A Static Object only follows Deforming.")
    for pt in (source, animated):
        pt.setConditional(hou.parmCondType.DisableWhen, f"{{ {USE_COLLISIONS} == 0 }}")
    return [use_collisions,
            collapsible("b3dsop_collision_geometry", "Collision Geometry", [source, animated] + collider_items,
                        header_toggle=USE_COLLISIONS),
            ground_folder]


def add_ground_size(ground_folder, size):
    """The ground box's Size (`size`, the solver's Box Size) in Ground Collision, after Rotation, for a Ground Box."""
    for pt in size:
        pt.setLabel("Size")
        pt.setConditional(hou.parmCondType.HideWhen, f"{{ {USE_GROUND} != 1 }}")
    items = list(ground_folder.parmTemplates())
    at = index_of(items, GROUND_ROT) + 1
    ground_folder.setParmTemplates(items[:at] + size + items[at:])


def forces_tab(items):
    """The solver's Forces settings with Gravity in a folder of its own, Add Gravity as its header checkbox (the toggle
    just before the folder). Off, it multiplies Gravity by 0 (add_gravity_switch), as RBD Bullet Solver's."""
    at = index_of(items, "gravity")
    items[at].setConditional(hou.parmCondType.DisableWhen, f"{{ {ADD_GRAVITY} == 0 }}")
    add_gravity = hou.ToggleParmTemplate(
        ADD_GRAVITY, "Add Gravity", default_value=True,
        help="When this is off, gravity is off, but Force DOPs still work.")
    add_gravity.hideLabel(True)  # as RBD Bullet Solver's
    gravity = collapsible("b3dsop_gravity", "Gravity", [items[at]], header_toggle=ADD_GRAVITY)
    return items[:at] + [add_gravity, gravity] + items[at + 1:]


def constraints_tab():
    """The Constraints tab: Break Thresholds, attribute updates and Export Broken Constraints."""
    keep_broken = hou.ToggleParmTemplate(
        KEEP_BROKEN, "Export Broken Constraints", default_value=False,
        help="Keeps broken constraints in the Constraint Geometry output. When this is off, they're removed.")
    return break_items() + [update_folder(), keep_broken]


def advanced_tab(items, constraint_folders):
    """The solver's Advanced settings, their folders apart (group_tab groups them by name), then the collider's Solve on
    Creation Frame under Collision and the joint types' settings under Constraints, as RBD Bullet Solver's."""
    # Follows the first tab's one (a channel reference) until it is set on its own.
    solve_first = hou.ToggleParmTemplate(
        COLLISION_SOLVE_FIRST, "Solve on Creation Frame", default_value=False,
        default_expression=f'ch("{SOLVE_FIRST}")', default_expression_language=hou.scriptLanguage.Hscript,
        help="Simulates the colliders on the frame they appear. Follows the Solver tab's setting until changed.")
    return flatten_folders(items) + [
        collapsible("b3dsop_advanced_collision", "Collision", [solve_first]),
        collapsible("b3dsop_advanced_constraints", "Constraints", [reload_template()] + constraint_folders)]


def pieces_tab(sub, pieces, taken):
    """The Pieces tab: the Box3D Data folders of the Packed Object `pieces` (Shape, Body, Material, CCD & Contacts,
    Sleep), each an open collapsible folder, then Override Attributes. A setting whose name is in `taken` is renamed.
    Returns (the tab's contents; Add Impact Data, for the Output tab; the links)."""
    moved = {name: find_tuple(pieces, name).parmTemplate() for name in (IMPACT_TOGGLE, START_ASLEEP, INITIAL_TYPE)}
    tabs = drop_templates(data_folders(pieces), PIECES_DROPPED)
    # Add Impact Data (the Shape tab) and Start Asleep (the Sleep tab) come out of the Packed Object's folders: Start
    # Asleep leads the Sleep folder, Add Impact Data goes to the Output tab. Initial Object Type (its Object tab) leads
    # the Body folder: Body Type follows it.
    tabs, _ = pull(tabs, lambda pt: pt.name() in (IMPACT_TOGGLE, START_ASLEEP))
    for label, name in (("Body", INITIAL_TYPE), ("Sleep", START_ASLEEP)):
        folder = labelled(tabs, label, pieces)
        folder.setParmTemplates([moved[name]] + list(folder.parmTemplates()))
    settings = value_templates(tabs) + [moved[IMPACT_TOGGLE]]
    renames = {pt.name(): f"piece_{pt.name()}" for pt in settings if pt.name() in taken}
    if renames:
        print(f"make_solver_sop: Pieces parameters renamed (the asset has the same names): {renames}")
    links = inner_links(sub, pieces, [(pt.name(), renames.get(pt.name(), pt.name())) for pt in settings])
    impact = rename_templates([moved[IMPACT_TOGGLE]], renames)[0]
    items = [as_collapsible(hou.FolderParmTemplate(f"b3dsop_pieces{i}", tab.label(),
                                                   default_hull_per_connected(tab.parmTemplates()),
                                                   folder_type=hou.folderType.Simple))
             for i, tab in enumerate(rename_templates(tabs, renames))]
    links += inner_links(sub, pieces, [(name, name) for name in (OVERWRITE_FROM_SOP, OVERWRITE_ATTRIBS)])
    return items + [override_folder()], impact, links


def override_folder():
    """Override Attributes from SOP, as RBD Bullet Solver's Pieces tab has it: the Packed Object's toggle that reads the
    SOP again every step (off by default as the Packed Object's), and the attributes it copies."""
    override = hou.ToggleParmTemplate(
        OVERWRITE_FROM_SOP, "Override Attributes from SOP", default_value=False,
        disable_when=f"{{ {EMIT} == 1 }}",
        help="Copies the listed attributes from the pieces every step, so ones that change over time (such as active) reach the simulation. When this is off, each is read once when a piece appears. It costs time every step. It's off while emitting.")
    attribs = hou.StringParmTemplate(
        OVERWRITE_ATTRIBS, "Attributes", 1, default_value=(OVERWRITE_DEFAULT,),
        disable_when=f"{{ {OVERWRITE_FROM_SOP} == 0 }} {{ {EMIT} == 1 }}",
        help="The point attributes copied each step, matched by name. Wildcards work.")
    b3d_hda.attrib_menu(attribs, 0, "point")
    # A simple folder, the toggle's label hidden and joined to the attributes, as RBD Bullet Solver's
    override.hideLabel(True)
    override.setJoinWithNext(True)
    return hou.FolderParmTemplate("b3dsop_override", "Override Attributes", [override, attribs],
                                  folder_type=hou.folderType.Simple)


def set_up_definition(asset, definition, group):
    """The asset's parameters `group`, icon, menus, viewer state, help card and dive target."""
    definition.setParmTemplateGroup(group)
    definition.setMaxNumOutputs(4)
    definition.setIcon(ICON)
    b3d_hda.set_tab_submenu(definition)
    b3d_hda.add_python_module(definition)
    b3d_hda.add_viewer_state(definition, STATE_NAME, STATE_FILE)
    # A new node starts at the scene's first frame, as RBD Bullet Solver's.
    definition.addSection("OnCreated", f"opparm $arg1 {START_FRAME} ( $FSTART )")
    definition.setComment("Packed pieces simulated with Box3D, like RBD Bullet Solver. Geometry, "
                          "constraints, proxy and collision go in, and geometry, constraints, proxy and "
                          "simulation points come out.")
    definition.addSection("Help", HELP_CARD)
    # Diving into the asset lands in FORCES (the DiveTarget section holds the relative path), and
    # FORCES is an editable node, so forces can be added without unlocking the asset (the
    # EditableNodes section: space-separated relative paths).
    definition.addSection("DiveTarget", DIVE_TARGET)
    definition.addSection("EditableNodes", DIVE_TARGET)
    b3d_hda.set_message_nodes(asset, MESSAGE_NODES)


def wire(asset, links, constraint_links):
    """The inner nodes' references to the asset's parameters, which exist by now: `links`, then the expressions that do
    more than follow one parameter."""
    wire_constraint_updates(asset)
    for inner_path, inner_name, outer_name in links:
        link(find_node(asset, inner_path), inner_name, asset, outer_name)
    # Override Attributes from SOP matches the pieces by name, and Emit RBDs renames the input's every frame, so nothing
    # would match: off while emitting, whatever the greyed-out toggle holds.
    set_parm(find_node(asset, "dopnet/pieces"), OVERWRITE_FROM_SOP,
             expr=f'ch("../../{OVERWRITE_FROM_SOP}") && !ch("../../{EMIT}")')
    solver = find_node(asset, "dopnet/box3d_solver")
    # The solver exports the shapes while either Show Collision Shape is on (the pieces' or the collider's).
    set_parm(solver, SHAPES_TOGGLE, expr=f'ch("../../{VISUALIZE}") && (ch("../../{SHAPES_TOGGLE}") || '
                                         f'ch("../../{SHOW_COLLISION_SHAPES}"))')
    # The contact points are written only while they are drawn.
    set_parm(solver, CONTACTS_TOGGLE, expr=f'ch("../../{VISUALIZE}") && ch("../../{CONTACTS_TOGGLE}")')
    finish_ground(asset)
    finish_constraints(asset, constraint_links)
    finish_false_color(asset)
    scale_settings(asset)
    scale_joint_settings(asset)
    scale_solver(asset)
    add_gravity_switch(asset)
    # Set Always, not Set Initial: the solver's settings are read every step, so an animated one (Gravity keyed
    # or driven by an expression) changes the simulation while it plays.
    b3d_hda.set_operations(solver, "always")


def set_guide_geometry(definition):
    """The Node tab's Guide Geometry: `guide=GUIDE_GEO` in the definition's extra info (as RBD Bullet
    Solver's), keeping any other entries."""
    kept = [t for t in definition.extraInfo().split() if not t.startswith("guide=")]
    definition.setExtraInfo(" ".join(kept + [f"guide={GUIDE_GEO}"]))


def output_tab(impact, speed, aging):
    """The Output tab's contents: Impact Data (a closed collapsible folder, `impact` its header toggle,
    then `speed` and Fetch Impacts), Attributes (`aging`: Enable Aging and its Reap options), Attribute Transfer."""
    fetch = hou.ButtonParmTemplate(
        "fetchimpacts", "Fetch Impacts", script_callback=FETCH_IMPACTS,
        script_callback_language=hou.scriptLanguage.Python,
        help="Adds an Object Merge beside this node with the pieces' impacts as points.")
    for pt in speed + [fetch]:
        pt.setConditional(hou.parmCondType.DisableWhen, f"{{ {impact.name()} == 0 }}")
    transfer = hou.StringParmTemplate(
        TRANSFER_ATTRIBUTES, "Transfer Attributes", 1, default_value=(TRANSFER_ATTRIBUTES_DEFAULT,),
        help="Point attributes copied from the simulation onto Simulation Points, and onto the pieces as ticked below.")
    b3d_hda.attrib_menu(transfer, 0, "point", extra="age v w")
    to = [hou.ToggleParmTemplate(name, label, default_value=True,
                                 help=f"Copies Transfer Attributes onto the {label[12:]} output. When this is off, only w is copied.")
          for name, label in TRANSFER_TO.values()]
    return [collapsible("b3dsop_impacts", "Impact Data", [impact] + speed + [fetch], open_folder=False,
                        header_toggle=impact.name()),
            collapsible("b3dsop_attributes", "Attributes", aging + active_age_templates()),
            collapsible("b3dsop_transfer", "Attribute Transfer", [transfer] + to)]


def visualization_tab(show, show_contacts):
    """The Visualization tab's contents, laid out as RBD Bullet Solver's: a Visualize Geometries folder holding
    Geometry (`show`: the solver's Export Collision Shapes as Show Collision Shape, and Shape Color), Ground and
    Collision Geometry (Show Geometry, Show Collision Shape and Color for the collider), Constraint Geometry, Impact
    Data and Contact Points (contact_items), then the Inspector folder."""
    show.setLabel("Show Collision Shape")
    show.setHelp("Draws the pieces' collision shapes in the viewport. It costs time every step.")
    color = hou.FloatParmTemplate(
        SHAPES_COLOR, "Shape Color", 3, default_value=(0.2, 0.8, 1.0), min=0.0, max=1.0,
        naming_scheme=hou.parmNamingScheme.RGBA, look=hou.parmLook.ColorSquare,
        help="Colour of the pieces' collision shapes.")
    color.setConditional(hou.parmCondType.DisableWhen, f"{{ {show.name()} == 0 }}")
    # The external collision geometry, as RBD Bullet Solver's Collision Geometry > Show Geometry (on).
    geo = hou.ToggleParmTemplate(
        SHOW_COLLISION, "Show Geometry", default_value=True,
        help="Draws the external collision geometry in the viewport.")
    geo.setConditional(hou.parmCondType.DisableWhen, f"{{ {USE_COLLISIONS} == 0 }}")
    # The collider's own shapes and their colour, as RBD Bullet Solver's Show Collision Shape and Color there.
    cshapes = hou.ToggleParmTemplate(
        SHOW_COLLISION_SHAPES, "Show Collision Shape", default_value=False,
        help="Draws the external collision geometry's collision shapes in the viewport. It costs time every step.")
    cshapes.setConditional(hou.parmCondType.DisableWhen, f"{{ {USE_COLLISIONS} == 0 }}")
    ccolor = hou.FloatParmTemplate(
        COLLISION_COLOR, "Color", 3, default_value=(0.0, 0.0, 1.0), min=0.0, max=1.0,
        naming_scheme=hou.parmNamingScheme.RGBA, look=hou.parmLook.ColorSquare,
        help="Colour of the external collision geometry's collision shapes.")
    ccolor.setConditional(hou.parmCondType.DisableWhen, f"{{ {USE_COLLISIONS} == 0 }} {{ {SHOW_COLLISION_SHAPES} == 0 }}")
    b3d_hda.show_in_toolbar(geo, show)  # the bar along the top of the viewport, as RBD Bullet Solver's toggles
    # The constraint lines with False Color Mode, and the impact points, as RBD Bullet Solver's Show Constraints,
    # Constraint Geometry and Impact Data > Show Impacts (guides are drawn only while their toggle is on).
    show_constraints = hou.ToggleParmTemplate(
        SHOW_CONSTRAINTS, "Show Constraints", default_value=False,
        help="Draws the constraint lines in the viewport. It costs time every step with many constraints.")
    mode = hou.MenuParmTemplate(
        FALSE_COLOR_MODE, "False Color Mode", tuple(str(i) for i in range(7)),
        menu_labels=("None", "Angle", "Distance", "Force", "Impact", "Torque", "Custom Attribute"), default_value=0,
        help="Colours the constraint lines from blue to red by this value, scaled by the largest one.")
    mode.setConditional(hou.parmCondType.DisableWhen, f"{{ {SHOW_CONSTRAINTS} == 0 }}")
    custom = hou.StringParmTemplate(
        FALSE_COLOR_ATTRIB, "Attribute", 1, default_value=("",),
        help="The float primitive attribute to colour by.")
    b3d_hda.attrib_menu(custom, 1, "prim", toggle=False, numeric=True, skip="angle distance force impact torque")
    custom.setConditional(hou.parmCondType.DisableWhen, f"{{ {SHOW_CONSTRAINTS} == 0 }}")
    custom.setConditional(hou.parmCondType.HideWhen, f"{{ {FALSE_COLOR_MODE} != 6 }}")
    guides = hou.ToggleParmTemplate(
        SHOW_GUIDES, "Show Guides", default_value=False,
        help="Draws the constraint lines as thick wires. Slow with many constraints, so off draws plain lines.")
    guides.setConditional(hou.parmCondType.DisableWhen, f"{{ {SHOW_CONSTRAINTS} == 0 }}")
    radius = hou.FloatParmTemplate(
        GUIDE_RADIUS, "Guide Radius", 1, default_value=(0.05,), min=0.0, max=1.0, min_is_strict=True,
        help="The constraint wires' thickness. Each constraint type's Guide Scale (Advanced > Constraints) multiplies it.")
    radius.setConditional(hou.parmCondType.DisableWhen, f"{{ {SHOW_CONSTRAINTS} == 0 }}")
    radius.setConditional(hou.parmCondType.HideWhen, f"{{ {SHOW_GUIDES} == 0 }}")
    constraint_folder = collapsible("b3dsop_vis_constraint_geometry", "Constraint Geometry",
                                    [mode, custom, guides, radius], header_toggle=SHOW_CONSTRAINTS)
    impacts = hou.ToggleParmTemplate(
        SHOW_IMPACTS, "Show Impacts", default_value=False,
        help="Draws the impact points in the viewport. Needs Add Impact Data on the Output tab.")
    impacts.setConditional(hou.parmCondType.DisableWhen, "{ addimpact == 0 }")
    impact_folder = collapsible("b3dsop_vis_impact_data", "Impact Data", [impacts])
    # Visualize Geometries has Visualize Geometries as its header checkbox (the toggle just before the folder). Its
    # folders grey out while it is off, added to each folder's own Disable When.
    inner = [collapsible("b3dsop_vis_geometry", "Geometry", [show, color]),
             ground_visualization(),
             collapsible("b3dsop_vis_collision_geometry", "Collision Geometry", [geo, cshapes, ccolor]),
             constraint_folder, impact_folder,
             collapsible("b3dsop_vis_contact_points", "Contact Points", contact_items(show_contacts))]
    for folder in inner:
        own = folder.conditionals().get(hou.parmCondType.DisableWhen, "")
        folder.setConditional(hou.parmCondType.DisableWhen, f"{own} {{ {VISUALIZE} == 0 }}".strip())
    master = hou.ToggleParmTemplate(
        VISUALIZE, "Visualize Geometries", default_value=True,
        help="When this is off, every guide is hidden in the viewport. Each one's own checkbox is kept.")
    # Show Constraints, the Constraint Geometry folder's header checkbox, sits just before that folder.
    inner.insert(inner.index(constraint_folder), show_constraints)
    visualize = collapsible("b3dsop_visualize_geometries", "Visualize Geometries", inner, header_toggle=VISUALIZE)
    return [master, visualize, inspector_folder()]


def contact_items(show_contacts):
    """The Contact Points folder's contents: the solver's Export Contact Points as Show Contact Points
    (`show_contacts`), Normal Length, and Scale by Impulse with Impulse Scale."""
    show_contacts.setLabel("Show Contact Points")
    show_contacts.setHelp("Draws every contact point of the last step, red where it pushed and yellow where it's "
                          "only speculative. It costs time every step.")
    normal_length = hou.FloatParmTemplate(
        CONTACT_NORMAL_LENGTH, "Normal Length", 1, default_value=(0.1,), min=0.0, max=1.0,
        help="Length of the line drawn at each contact point, in the direction it pushes its piece. When it's 0, only points are drawn.")
    normal_length.setConditional(hou.parmCondType.DisableWhen,
                                 f"{{ {CONTACTS_TOGGLE} == 0 }} {{ {CONTACT_BY_IMPULSE} == 1 }}")
    by_impulse = hou.ToggleParmTemplate(
        CONTACT_BY_IMPULSE, "Scale by Impulse", default_value=False,
        help="Draws each line as long as its point's impulse (N s) times Impulse Scale, instead of Normal Length. The harder a contact pushed, the longer its line. Points with no impulse get no line.")
    by_impulse.setConditional(hou.parmCondType.DisableWhen, f"{{ {CONTACTS_TOGGLE} == 0 }}")
    impulse_scale = hou.FloatParmTemplate(
        CONTACT_IMPULSE_SCALE, "Impulse Scale", 1, default_value=(1.0,), min=0.0, max=10.0,
        help="Length of line per N s of impulse, with Scale by Impulse.")
    impulse_scale.setConditional(hou.parmCondType.DisableWhen,
                                 f"{{ {CONTACTS_TOGGLE} == 0 }} {{ {CONTACT_BY_IMPULSE} == 0 }}")
    return [show_contacts, normal_length, by_impulse, impulse_scale]


def inspector_folder():
    """The Inspector folder, as RBD Bullet Solver's: what the state's inspector (key 5) prints next to the cursor."""
    attribs = hou.StringParmTemplate(
        "inspectorattribs", "Attributes", 1, default_value=("* ^P ^pivot ^rest ^N ^scale ^orient ^xform ^path",),
        help="The attributes the inspector shows for the piece under the cursor.")
    b3d_hda.attrib_menu(attribs, classes="point prim", source="output")
    size = hou.IntParmTemplate("inspectorfontsize", "Font Size", 1, default_value=(3,), min=1, max=10,
                               help="The inspector's text size. The mouse wheel changes it.")
    precision = hou.IntParmTemplate("inspectorprecision", "Float Precision", 1, default_value=(6,), min=0, max=10,
                                    help="Decimals shown for numbers. Ctrl and the mouse wheel change it.")
    folder = b3d_hda.collapsible("b3dsop_inspector", "Inspector", [attribs, size, precision])
    folder.setTags({**folder.tags(), "sidefx::header_parm": "inspectorattribs"})
    return folder


def add_gravity_switch(asset):
    """The inner solver's Gravity times Add Gravity (0 or 1), after World Scale's own factor."""
    for p in find_tuple(find_node(asset, "dopnet/box3d_solver"), "gravity"):
        p.setExpression(f'({channel_reference(p)}) * ch("../../{ADD_GRAVITY}")', hou.exprLanguage.Hscript)


def link(inner, inner_name, outer, outer_name):
    """Every component of inner's tuple `inner_name` a channel reference to outer's `outer_name`."""
    src, dst = find_tuple(inner, inner_name), find_tuple(outer, outer_name)
    if len(src) != len(dst):
        raise AssetError(f"cannot link {inner.path()}/{inner_name} to {outer.path()}/{outer_name}: "
                         f"{len(src)} and {len(dst)} components")
    for s, d in zip(src, dst):
        s.set(d)  # a hou.Parm value: a channel reference


def check(out_path):
    """On a fresh instance of the saved asset: the links hold, the labels are there."""
    hou.hda.installFile(out_path, force_use_assets=True)
    geo = hou.node("/obj").createNode("geo", "probe_geo")
    probe = geo.createNode(TYPE_NAME, "probe")
    check_definition(probe)
    check_links(probe)
    check_world_scale(probe)
    check_network(probe)
    geo.destroy()


def check_definition(probe):
    """The dive target, labels, outputs, guide and tabs."""
    definition = probe.type().definition()
    dive = definition.sections()["DiveTarget"].contents().strip()
    expect(dive == DIVE_TARGET, f"check: the dive target is {dive!r}, expected {DIVE_TARGET}")
    expect(find_node(probe, DIVE_TARGET).isEditable(),
           f"check: {DIVE_TARGET} is not editable inside a locked instance (EditableNodes section)")
    labels_now = list(probe.inputLabels())
    expect(labels_now[:4] == INPUT_LABELS, f"check: input labels are {labels_now}, expected {INPUT_LABELS}")
    outputs = len(probe.outputConnectors())
    expect(outputs == 4, f"check: the asset has {outputs} outputs, expected 4")
    find_node(probe, GUIDE_GEO)
    expect(f"guide={GUIDE_GEO}" in definition.extraInfo().split(),
           f"check: the asset's extra info is {definition.extraInfo()!r}: Guide Geometry is not {GUIDE_GEO}")
    tabs = [f.label() for f in probe.parmTemplateGroup().entries() if f.type() == hou.parmTemplateType.Folder]
    expect(tabs and tabs[-1] == "Output", f"check: the asset's tabs are {tabs}: Output is not last")
    expect(find_parm(probe, SHOW_COLLISION).eval() == 1, f"check: {SHOW_COLLISION} is not on by default")
    for name in (CACHE_MEMORY, KEEP_BROKEN, "fetchimpacts", SHAPES_COLOR + "r"):
        find_parm(probe, name)


def check_links(probe):
    """A few inner parameters follow the asset's."""
    for outer, inner_path, inner_name in ((SHAPES_TOGGLE, "dopnet/box3d_solver", SHAPES_TOGGLE),
                                          (SHOW_COLLISION_SHAPES, "dopnet/box3d_solver", SHAPES_TOGGLE),
                                          (SOLVE_FIRST, "dopnet/pieces", SOLVE_FIRST_PARM),
                                          (COLLISION_SOLVE_FIRST, "dopnet/collision", SOLVE_FIRST_PARM)):
        p, q = find_parm(probe, outer), find_parm(find_node(probe, inner_path), inner_name)
        p.set(1)
        expect(q.eval() == 1, f"check: {inner_path}/{inner_name} does not follow the asset's {outer}")
        p.set(0)
    for outer, inner_path, inner_name in (("friction", "dopnet/pieces", "friction"),
                                          ("collision_friction", "dopnet/collision", "friction"),
                                          ("weld_torque_threshold", "dopnet/weld", "torque_threshold"),
                                          ("collision_friction", "dopnet/collision_static_data", "friction"),
                                          ("collision_bounce", "dopnet/collision_static_data", "bounce"),
                                          ("substeps", "dopnet/box3d_solver", "substeps"),
                                          (GLOBAL_SUBSTEPS, "dopnet", DOP_SUBSTEPS)):
        p, q = find_parm(probe, outer), find_parm(find_node(probe, inner_path), inner_name)
        p.set(p.eval() * 0.5 + 0.125 if p.parmTemplate().type() == hou.parmTemplateType.Float else p.eval() + 1)
        expect(abs(q.eval() - p.eval()) <= 1e-6,
               f"check: {inner_path}/{inner_name} reads {q.eval()} after setting the asset's {outer} to {p.eval()}")


def check_world_scale(probe):
    """The inner settings at World Scale 2 against scale 1: gravity doubles, the pieces' density is an eighth, and of
    the joint settings a length doubles, a torque is four times, an angular speed stays (Prismatic's Motor Speed is a
    length per second)."""
    # Gravity by its y, the component that is not 0 by default.
    scaled = [(find_tuple(find_node(probe, path), name), ratio) for path, name, ratio in (
        ("dopnet/box3d_solver", "gravity", 2.0), ("dopnet/pieces", "density", 0.125),
        ("dopnet/distance", "max_length", 2.0), ("dopnet/weld", "torque_threshold", 4.0),
        ("dopnet/revolute", "motor_speed", 1.0), ("dopnet/prismatic", "motor_speed", 2.0),
        ("dopnet/glue", "strength", 2.0))]
    parms = [(pt[min(1, len(pt) - 1)], ratio) for pt, ratio in scaled]
    at1 = [p.eval() for p, _ in parms]
    set_parm(probe, WORLD_SCALE_TOGGLE, 1)
    set_parm(probe, WORLD_SCALE, 2.0)
    for (p, ratio), value in zip(parms, at1):
        expect(abs(p.eval() - value * ratio) <= 1e-6 * max(1.0, abs(value)),
               f"check: at World Scale 2 {p.path()} reads {p.eval()}, expected {value * ratio}")
    set_parm(probe, WORLD_SCALE_TOGGLE, 0)


def check_network(probe):
    """The nodes other parts rely on by name, and their settings."""
    for path in ("import_points", "import_constraints"):
        style = find_parm(find_node(probe, path), "importstyle").evalAsString()
        expect(style == FETCH_GEOMETRY, f"check: {path}'s Import Style is {style!r}, expected {FETCH_GEOMETRY!r}")
    points = find_node(probe, "sim_points")
    prims = len(points.geometry().prims()) if points.geometry() is not None else 0
    expect(prims == 0, f"check: sim_points has {prims} primitive(s); expected points only")
    expect(TRANSFER_ATTRIBUTES_DEFAULT in find_parm(points, "ptdel").eval(),
           f"check: sim_points does not keep the asset's {TRANSFER_ATTRIBUTES}")
    for path in (IMPACTS, "switchif_beforestart", "switchif_keepbroken", "prepare_pieces/output0",
                 "prepare_collision/output0", "names_geometry/output0", "names_proxy/output0"):
        find_node(probe, path)
    for path, index in (("dopnet/pieces", DOP_PIECES), ("dopnet/collision", DOP_COLLISION)):
        source, want = find_parm(find_node(probe, path), "geosource").evalAsString(), CONTEXT_GEOMETRY[index]
        expect(source == want, f"check: {path}'s Geometry Source is {source!r}, expected {want!r}")


def main():
    if len(sys.argv) not in (2, 3):
        print(__doc__)
        return 0
    build(sys.argv[1], sys.argv[2] if len(sys.argv) == 3 else None)
    return 0


if __name__ == "__main__":
    sys.exit(main())
