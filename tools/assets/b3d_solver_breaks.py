"""Box3D Solver SOP: Break Thresholds, on the Constraints tab.

RBD Bullet Solver breaks constraints in a SOP Solver after its solver (`Constraint_Solver`): a primitive wrangle, run
once for each break entry in a loop, over the object's ConstraintGeometry deletes the primitives whose `impact`, `force`, `distance`, `torque` or `angle` passes a
threshold, or switches them to their `next_constraint_name`. Box3D does the same in its solver, after the step, for
Angle, Distance, Force, Impact and Torque and for At Frame, on the constraints in each entry's Group (the Force of a
Glue is its joint's, not Bullet's, see docs/notes.md). Impact is the one that breaks SideFX Glue the way Houdini does: the solver writes
`impact` on Glue, see docs/agents/joints-sidefx.md.

The parameters follow Bullet's names (`breaks`, `constraint_names#`, `constraint_mode#`, `constraint_useimpact#`,
`constraint_impactthreshold#` ...) and its rules: a threshold is multiplied by World Scale, "Scale by Attribute"
multiplies it by that primitive attribute (`strength` breaks Glue relative to its own strength), and Variance
scatters it per constraint. `store_primid`, the last SOP in front of the DOP network's constraints input, writes the
entries as the `box3d_breaks` detail attribute (an array of dictionaries, ENTRIES_VEX, World Scale and the Start Frame
applied); the solver reads it from that SOP each step (src/solver/joints/Box3DJointThresholds.cpp), so no SOP Solver imports
and rewrites the constraint geometry."""

import hou

import b3d_hda
from b3d_hda import collapsible
from b3d_solver_common import EMIT, START_FRAME, WORLD_SCALE, WORLD_SCALE_TOGGLE

BREAKS = "breaks"  # the number of break entries (a multiparm block)
BREAKS_TOGGLE = "enable_constraintbreaks"
# The thresholds, in the order Bullet checks them: (key, label, default threshold, default on, scaled by World Scale,
# what the threshold is compared against). Bullet multiplies Distance and Force by World Scale, not Angle or Torque.
THRESHOLDS = (
    ("angle", "Angle", 0.0, False, False, "Break a constraint whose angle (radians, since the start) passes this."),
    ("distance", "Distance", 1.0, True, True,
     "Break a constraint whose anchors are further apart than this, beyond its Rest Length."),
    ("force", "Force", 0.0, False, True,
     "Break a constraint whose force (the joint's own force) passes this."),
    ("impact", "Impact", 0.0, False, True,
     "Break a constraint whose impact passes this. A Glue's impact is the impulse it has taken from hits."),
    ("torque", "Torque", 0.0, False, False, "Break a constraint whose torque passes this."),
)

# Every parameter name this adds on the asset (checked against the others: names must be unique).
BREAK_PARMS = [BREAKS_TOGGLE, BREAKS] + [
    f"constraint_{p}#" for p in ("names", "group", "mode", "usefromframe", "fromframe", "relfromframe", "useatframe", "atframe",
                                 "relatframe")] + [
    n for key, *_ in THRESHOLDS
    for n in (f"constraint_use{key}#", f"constraint_{key}threshold#", f"constraint_scale{key}#",
              f"constraint_use{key}var#", f"constraint_{key}var#", f"constraint_{key}attrib#",
              f"constraint_{key}attribupdate#")]

# Appended to `store_primid` (a primitive wrangle): its first primitive writes the entries as the detail attribute
# the solver reads (kBreakEntries in src/solver/joints/Box3DJointNetwork.h), one dictionary each, with the keys
# Box3DJointThresholds.cpp's readRule reads. While Break Thresholds are off it removes the attribute, so one the input
# brings (another Solver SOP's constraints output) does not break anything.
# Update from Input never while emitting: the asset greys it out then, but one already on would still apply.
ENTRIES_VEX = f'''
// Break Thresholds, for the Box3D solver: one dictionary per entry. Nested, so the other primitives skip the channels.
if (i@primnum == 0)
{{
if (!chi("../{BREAKS_TOGGLE}") || chi("../{BREAKS}") <= 0)
    removedetailattrib(0, "box3d_breaks");
else
{{
    float ws = chi("../{WORLD_SCALE_TOGGLE}") ? chf("../{WORLD_SCALE}") : 1.0;
    float start = chf("../{START_FRAME}");
    int emit = chi("../{EMIT}");
    string keys[] = {{"angle", "distance", "force", "impact", "torque"}};
    int scaled[] = {{SCALED}};
    dict entries[];
    for (int i = 1; i <= chi("../{BREAKS}"); i++)
    {{
        string at = "../constraint_";
        dict d;
        d["names"] = chs(sprintf("%snames%d", at, i));
        d["group"] = chs(sprintf("%sgroup%d", at, i));
        d["mode"] = chi(sprintf("%smode%d", at, i));
        d["useatframe"] = chi(sprintf("%suseatframe%d", at, i));
        d["atframe"] = chf(sprintf("%satframe%d", at, i)) + chi(sprintf("%srelatframe%d", at, i)) * start;
        d["usefromframe"] = chi(sprintf("%susefromframe%d", at, i));
        d["fromframe"] = chf(sprintf("%sfromframe%d", at, i)) + chi(sprintf("%srelfromframe%d", at, i)) * start;
        for (int k = 0; k < len(keys); k++)
        {{
            string key = keys[k];
            d["use_" + key] = chi(sprintf("%suse%s%d", at, key, i));
            d[key] = chf(sprintf("%s%sthreshold%d", at, key, i)) * (scaled[k] ? ws : 1.0);
            float var = -1.0;
            if (chi(sprintf("%suse%svar%d", at, key, i)))
                var = chf(sprintf("%s%svar%d", at, key, i));
            string attrib = "";
            if (chi(sprintf("%sscale%s%d", at, key, i)))
                attrib = chs(sprintf("%s%sattrib%d", at, key, i));
            d["var_" + key] = var;
            d["attrib_" + key] = attrib;
            d["update_" + key] = chi(sprintf("%s%sattribupdate%d", at, key, i)) && !emit;
        }}
        append(entries, d);
    }}
    setdetailattrib(0, "box3d_breaks", entries);
}}
}}
'''.replace("SCALED", ", ".join("1" if t[4] else "0" for t in THRESHOLDS))


def break_items():
    """The parameters for the Constraints tab: the header toggle and the Break Thresholds folder (a multiparm block)."""
    on = f"{{ {BREAKS_TOGGLE} == 0 }}"

    def toggle(name, label, default=False, join=False, hidden=False, help=None):
        pt = hou.ToggleParmTemplate(name, label, default_value=default, help=help)
        pt.setJoinWithNext(join)
        if hidden:
            pt.hideLabel(True)
        return pt

    def when(pt, *conditions, kind=hou.parmCondType.DisableWhen):
        pt.setConditional(kind, " ".join(f"{{ {c} }}" for c in conditions))
        return pt

    names = hou.StringParmTemplate(
        "constraint_names#", "Constraint Names", 1, default_value=("Soft Hard",),
        help="The constraint types to break, by Data Name, separated by spaces. Glue is the only type with an impact.")
    b3d_hda.menu_script(names, "buildConstraintNameMenu(kwargs, 1)")
    group = hou.StringParmTemplate(
        "constraint_group#", "Group", 1, default_value=("",),
        help="Only break constraints in this primitive group (a name, a range or an expression such as "
             "`@strength>2`), worked out on the live constraints each step. Empty takes every constraint named above.")
    b3d_hda.group_menu(group, 1, "prim")
    mode = hou.MenuParmTemplate(
        "constraint_mode#", "Mode", ("0", "1"), menu_labels=("Delete Constraints", "Switch to Next Constraint"),
        default_value=0, help="Delete the constraint, or give it its next_constraint_name (deleted if it has none).")
    # As RBD Bullet Solver lays them out: a checkbox with no label joined to its float, which keeps its label.
    use_at = toggle("constraint_useatframe#", "At Frame", join=True, hidden=True,
                    help="Break the constraints at this frame.")
    at_frame = when(hou.FloatParmTemplate("constraint_atframe#", "At Frame", 1, default_value=(0.0,)),
                    "constraint_useatframe# == 0")
    at_frame.setJoinWithNext(True)
    rel_at = when(toggle("constraint_relatframe#", "Relative to Start Frame"), "constraint_useatframe# == 0")

    use_from = toggle("constraint_usefromframe#", "From Frame", join=True, hidden=True,
                      help="Only break constraints from this frame on.")
    from_frame = when(hou.FloatParmTemplate("constraint_fromframe#", "From Frame", 1, default_value=(0.0,)),
                      "constraint_usefromframe# == 0")
    from_frame.setJoinWithNext(True)
    rel_from = when(toggle("constraint_relfromframe#", "Relative to Start Frame"), "constraint_usefromframe# == 0")

    items = [names, group, mode, use_at, at_frame, rel_at, use_from, from_frame, rel_from]
    for key, label, default, on_by_default, _scaled, help_text in THRESHOLDS:
        off = f"constraint_use{key}# == 0"
        use = toggle(f"constraint_use{key}#", f"{label} Threshold", default=on_by_default, join=True, hidden=True)
        threshold = when(hou.FloatParmTemplate(f"constraint_{key}threshold#", f"{label} Threshold", 1,
                                               default_value=(default,), min=0.0, help=help_text), off)
        threshold.setJoinWithNext(True)
        scaling = when(hou.MenuParmTemplate(
            f"constraint_scale{key}#", "Scaling", ("0", "1"), menu_labels=("No Scaling", "Scale by Attribute"),
            default_value=0, help="Multiply the threshold by a primitive attribute (strength, for a threshold "
                                  "relative to each glue's own strength)."), off)
        scaling.hideLabel(True)
        scaling.setJoinWithNext(True)
        use_var = when(toggle(f"constraint_use{key}var#", "Var", hidden=True,
                              help="Scatter the threshold per constraint."), off)
        variance = when(hou.FloatParmTemplate(f"constraint_{key}var#", f"{label} Variance", 1, default_value=(0.1,),
                                              min=0.0, max=1.0),
                        off, f"constraint_use{key}var# == 0", kind=hou.parmCondType.HideWhen)
        attrib = when(b3d_hda.attrib_menu(
                          hou.StringParmTemplate(f"constraint_{key}attrib#", f"{label} Attribute", 1,
                                                 default_value=("",)),
                          1, "prim", toggle=False, numeric=True),
                      off, f"constraint_scale{key}# == 0", kind=hou.parmCondType.HideWhen)
        # Update from Input on the Attribute's row, as RBD Bullet Solver's
        attrib.setJoinWithNext(True)
        update = when(toggle(f"constraint_{key}attribupdate#", "Update from Input",
                             help="Read the attribute from the live Constraints input every step, so one that changes "
                                  "over time moves the threshold. Off: its value when the constraint was made."),
                      off, f"constraint_scale{key}# == 0", kind=hou.parmCondType.HideWhen)
        when(update, f"{EMIT} == 1")  # off while emitting, as RBD Bullet Solver's
        items += [use, threshold, scaling, use_var, variance, attrib, update]

    block = hou.FolderParmTemplate(BREAKS, "Number of Breaks", items,
                                   folder_type=hou.folderType.TabbedMultiparmBlock, default_value=1)
    folder = collapsible("b3dsop_break_thresholds", "Break Thresholds", [block], header_toggle=BREAKS_TOGGLE)
    folder.setConditional(hou.parmCondType.DisableWhen, on)
    header = hou.ToggleParmTemplate(BREAKS_TOGGLE, "Enable Break Thresholds", default_value=True,
                                    help="Break constraints that pass a threshold, as RBD Bullet Solver's "
                                         "Break Thresholds. Off costs nothing.")
    return [header, folder]


def add_break_entries(primid):
    """Appends ENTRIES_VEX to `primid`, the primitive wrangle that stores each constraint's number (`__primid`)."""
    primid.parm("snippet").set(primid.parm("snippet").eval() + ENTRIES_VEX)
