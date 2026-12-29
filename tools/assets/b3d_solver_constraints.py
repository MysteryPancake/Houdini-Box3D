"""Box3D Solver SOP: the Constraints tab, the relationship nodes' own settings on the asset.

Each relationship in the DOP network (every Box3D joint type, SideFX Glue, Hard, Spring, Soft and Cone Twist) gets a
closed folder holding its settings, named <relationship>_<setting> (weld_force_threshold). A float primitive
attribute multiplies the node's value, as on the nodes themselves ("Attributes Replace Values" is promoted too).
Each folder also has Guide Scale (the type's constraint lines' share of Guide Radius) and leads with Enable (a Switch in front of the node in the DOP network, off leaves the type out), Data Name
(the node's, which `constraint_name` finds it by) and Default Operation (Set Initial, Always or Never, applied to
every setting the folder drives). World Scale wraps the settings (scale_joint_settings in b3d_solver_network.py)."""

import re

import hou

import b3d_hda
from b3d_hda import AssetError, collapsible, find_parm, set_parm, value_templates, without_parmops
from b3d_solver_common import RELATIONSHIPS, rename_templates

# Settings whose default on this tab is RBD Bullet Solver's own, not the DOP node's (SideFX's Glue node has
# Strength 10000 and Impulse Half-life 0.1, its SOP has 1 and 1): a float attribute multiplies the setting, so what
# RBD Constraint Properties or RBD Cone Twist Constraint Properties write is the value only where the setting is 1.
# A number stands for every component of its setting.
SOP_DEFAULTS = {
    ("glue", "strength"): 1.0, ("glue", "impulse_halflife"): 1.0,
    ("hard", "cfm"): 1.0, ("hard", "erp"): 1.0,
    ("soft", "stiffness"): 1.0, ("soft", "angularstiffness"): 1.0,
    ("soft", "plasticthreshold"): 1.0, ("soft", "angularplasticthreshold"): 1.0,
    ("spring", "damping"): 1.0,
    ("conetwist", "enablesoft"): 1,
    **{("conetwist", setting): 1.0 for setting in (
        "max_twist", "max_out_rotation", "max_up_rotation", "angularlimitstiffness", "angularlimitdampingratio",
        "cfm", "bias_factor", "twisttranslationrange", "outtranslationrange", "uptranslationrange",
        "positionlimitstiffness", "positionlimitdampingratio", "positioncfm", "positionerp",
        "motor_targetangularstiffness", "motor_targetpositionstiffness", "motor_erp", "motor_cfm")},
}
# The same for a folder's Data Name: RBD Bullet Solver calls the Spring "Spring" (SideFX's node "ConRelSpring").
SOP_DATA_NAMES = {"spring": "Spring"}


def folder_label(node):
    """'Box3D Weld Constraint Relationship' -> 'Weld'."""
    label = node.type().description()
    label = re.sub(r"^Box3D\s+", "", label)
    return re.sub(r"\s+Constraint Relationship$", "", label)


def is_setting(node, pt):
    """A setting the simulation reads: one with a Parameter Operation menu (parmop_<name>). SideFX's guide and
    display parameters (colour, radius, show link, guide_*) have none and are left off."""
    return node.parm(f"parmop_{pt.name()}") is not None and not pt.name().lower().startswith("guide")


def node_settings(node):
    """The value templates holding `node`'s settings: those in its parameter folders (a DOP data node's own
    parameters, Activation and Data Name, sit outside them) that `is_setting` accepts."""
    found = [pt for e in without_parmops(node.parmTemplateGroup().entries())
             if e.type() == hou.parmTemplateType.Folder
             for pt in value_templates(e.parmTemplates()) if is_setting(node, pt)]
    if not found:
        raise AssetError(f"{node.path()} has no settings in parameter folders for the Constraints tab")
    return found


def enable_name(name):
    """The Enable toggle of relationship `name` (use_<name> in b3d_solver_dops.py's Switch)."""
    return f"use{name}"


def guide_scale_name(name):
    return f"{name}_guidescale"


def default_op_name(name):
    return f"{name}_defaultparmop"


def head_templates(node, name):
    """Enable, Data Name and Default Operation of relationship `name`, and the links of the last two."""
    enable = hou.ToggleParmTemplate(
        enable_name(name), "Enable", default_value=True,
        help="When this is off, the constraint type is left out of the simulation.")
    own_name = find_parm(node, "dataname").eval()
    data_name = b3d_hda.menu_script(hou.StringParmTemplate(
        f"{name}_dataname", "Data Name", 1, default_value=(SOP_DATA_NAMES.get(name, own_name),),
        help="The name `constraint_name` uses to pick this type."), "buildConstraintNameMenu(kwargs, 1)",
        toggle=False)
    data_name.setJoinWithNext(True)  # one row with Default Operation, as RBD Bullet Solver's
    default_op = hou.MenuParmTemplate(
        default_op_name(name), "Default Operation", ("0", "1", "2"),
        menu_labels=("Set Initial", "Set Always", "Set Never"), default_value=0,
        help="With Set Initial, the values are applied when a constraint is created. With Set Always, they're applied every step, so animated values work. With Set Never, they're ignored.")
    default_op.hideLabel(True)
    guide_scale = hou.FloatParmTemplate(
        guide_scale_name(name), "Guide Scale", 1, default_value=(1.0,), min=0.0, max=10.0, min_is_strict=True,
        help="Multiplies Guide Radius for this type's constraint lines with Show Constraints.")
    links = [("dataname", data_name.name()), ("defaultparmop", default_op.name())]
    return [enable, data_name, default_op, guide_scale], links


def constraint_items(dopnet, sub):
    """The Constraints tab's folders and the links [(inner path relative to `sub`, inner name, outer name)]."""
    folders, links = [], []
    for _, name in RELATIONSHIPS:
        node = b3d_hda.find_node(dopnet, name)
        found = node_settings(node)
        for pt in found:
            value = SOP_DEFAULTS.get((name, pt.name()))
            if value is None:
                continue
            if pt.type() == hou.parmTemplateType.Toggle:
                pt.setDefaultValue(bool(value))
            else:
                pt.setDefaultValue((value,) * pt.numComponents())
        renames = {pt.name(): f"{name}_{pt.name()}" for pt in found}
        head, head_links = head_templates(node, name)
        # Enable is the folder's header checkbox; the rest greys out while it is off.
        contents = head + rename_templates(found, renames)
        for pt in contents[1:]:  # added to a setting's own Disable When, not replacing it
            own = pt.conditionals().get(hou.parmCondType.DisableWhen, "")
            pt.setConditional(hou.parmCondType.DisableWhen, f"{own} {{ {enable_name(name)} == 0 }}".strip())
        folders.append(collapsible(f"b3dsop_con_{name}", folder_label(node), contents, open_folder=False,
                                   header_toggle=enable_name(name)))
        links += [(sub.relativePathTo(node), old, new) for old, new in renames.items()]
        links += [(sub.relativePathTo(node), old, new) for old, new in head_links]
    return folders, links


def finish_constraints(asset, links):
    """Every inner setting the Constraints tab drives follows its folder's Default Operation (a channel reference
    does not switch a DOP data node off Use Default, so each setting's Parameter Operation is set from it: the
    menu's items are initial, always, never, default)."""
    for inner_path, inner_name, outer in links:
        if inner_name in ("dataname", "defaultparmop"):
            continue
        node = b3d_hda.find_node(asset, inner_path)
        relationship = inner_path.rsplit("/", 1)[-1]
        set_parm(node, f"parmop_{inner_name}",
                 expr=f'ch("{node.relativePathTo(asset)}/{default_op_name(relationship)}")')
