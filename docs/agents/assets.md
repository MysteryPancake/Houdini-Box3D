# Digital assets: shared notes

What every SOP / DOP asset shares. The Box3D Packed Object: [packed-object.md](packed-object.md). How the build runs the scripts: [build.md](build.md).
Index and rules: [CLAUDE.md](../../CLAUDE.md).

## Shared by the assets

Group and attribute fields have the little menu beside them (RBD's do): `b3d_hda.group_menu` / `attrib_menu` /
`menu_script` set a Python menu script on the template that calls `kwargs["node"].hm().buildGroupMenu`
(`buildAttribMenu`, `buildConstraintNameMenu`, `buildCollisionGroupMenu`) in `MENU_SOURCE`, which `add_python_module`
puts in every asset's PythonModule. They list the groups or attributes of an input's geometry (or of the SOP a
parameter names, or the node's own output) and toggle each pick in a list. Fields with it: the Packed Object's and the
Solver SOP's Overwrite Attributes, Transfer Attributes, False Color Attribute, Inspector Attributes, Break Thresholds'
Constraint Names and Scale by Attribute, each type's Data Name; Configure's Group, Transfer Attributes, Collision
Group and Collision Ignore (both list the input's `collisiongroup` values and the other enabled entries' Collision
Groups; Ignore leaves out its own entry's); Constraint Properties' Constraint Group, Group 1 and Group 2.

Every asset has a help card (F1 on the node): `HELP_CARD` in `tools/assets/b3d_<asset>_help.py` (Houdini wiki markup),
added by its builder as the definition's `Help` section. The compiled DOP nodes (Box3D Solver, Box3D Data, the
constraint relationships) have no definition to hold one: `tools/assets/make_dop_help.py`, run by `make_assets.py` after the
assets, writes `help/nodes/dop/<node>.txt` next to `otls/`, where Houdini looks on HOUDINI_PATH. Only the intros are
written there (`SOLVER`, `DATA`, `JOINTS`); the parameters, folders and help come from the registered node types.

Every SOP asset gets a `PythonModule` (`b3d_hda.add_python_module`) that starts with RBD's network editor hooks
(`nodegraphvellumutils`, imported when the UI is available) and defines `isVellumNode()` returning true, which the
viewer reads to connect a new node's inputs automatically, as RBD's SOPs do.

Node layout: small networks (the packing subnets, the Packed Object's stage) use `b3d_hda.tidy` (rows by longest path
from the inputs, hidden stops for wires that skip rows, barycenter ordering plus adjacent swaps to cut crossings,
columns centred under the inputs with room for each name, unwired nodes in a column on the right). The Box3D Solver
SOP, its DOP network and Box3D Configure use `b3d_hda.layout` with the tables in `tools/assets/b3d_layouts.py`: rows of
labelled network boxes, flow down the page, each box laid out by `tidy` (or a grid). A node the table does not name
goes in an "Other" box and the build prints it, so a new node needs a line there. The FORCES subnet keeps its own
layout (`layout_forces`).

All four assets list themselves under Box3D in the Tab menu (`b3d_hda.set_tab_submenu`: a Tools.shelf section as
SideFX's, `doptoolutils` / `soptoolutils.genericTool`).

Problems fail the build: a missing node type, parameter, menu item or folder, or a failed `check` of a fresh instance,
raises `b3d_hda.AssetError`, and `make_assets.py` names the asset and exits 1. Every builder goes through
`b3d_hda.install_checked`: it builds and checks in a temporary folder, and replaces the file in `otls` only once the check
passes, so a failed asset leaves the installed one as it was (the DOP help cards are all made before the first is
written). `b3d_hda.warn` prints and carries on. It is
only for a problem that leaves a fully working asset: a node in no box of `b3d_layouts.py` (put in one named Other), and
an Add SOP without the points-only toggle (`keep_points` in `b3d_solver_network.py`, a wrangle instead).
Shared node steps are in `b3d_hda.py` too: `wrangle`, `switch`, `connect`, `set_parm`.

Traps it handles:
* SideFX parameters and menu items are set by name and token (`set_named`, `set_menu`, `b3d_hda.set_token`), never by
  label. Our own menus' tokens are the item numbers (`Box3DParms::menu`). Our folders are found by label: their switcher
  names are numbered.
* Empty Object has no creation frame: its Activation is `if(ch("../usesimframe"), $SF, $FF) == ch("../createframe")`
  (Creation Frame Specifies Simulation Frame, off by default, as RBD Packed Object's).
* The inner Box3D Data's `parmop_*` are set to Set Initial: a new data node starts at Use Default, and only an edit (not
  a channel reference) switches it, so the linked object-level settings would otherwise keep their built-in values.
* Box3D Data's own DOP settings outside its folders (Activation, Group, Data Name) are not promoted: promoted copies
  kept it from attaching.
* A second Box3D Data after the asset only changes Set Always parameters (Set Initial applies when the data is
  created, and the asset's already has been), and only for settings the asset left at their defaults.
