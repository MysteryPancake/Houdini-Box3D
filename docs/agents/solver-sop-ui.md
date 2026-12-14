# Box3D Solver SOP asset: parameters, viewer

The Solver SOP's parameter tabs, Output tab, viewer state and messages. Its constraint settings, Break Thresholds and
constraint attribute updates: [solver-sop-constraints.md](solver-sop-constraints.md). Its network:
[solver-sop.md](solver-sop.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

`tools/assets/make_solver_sop.py` and the `b3d_solver_*.py` modules build these.

* Help card: `HELP_CARD` (`b3d_solver_help.py`, Houdini wiki markup) as the definition's `Help` section.
* The Solver and Pieces tabs are labelled Setup and Properties (`TAB_LABELS`), as RBD Bullet Solver's; the code and
  these docs call them Solver and Pieces.
* Output tab, as RBD Bullet Solver's: Impact Data, a closed collapsible folder whose header toggle is the pieces' Add
  Impact Data (`sidefx::header_toggle`), with the solver's Impact Min Speed and Fetch Impacts; Transfer Attributes,
  with Transfer to Geometry / Proxy Geometry choosing each Transform Pieces' Attributes to Copy as RBD Bullet
  Solver's: the list while on, else `w` (`copy_attributes`, `TRANSFER_TO`); Transform Pieces' Point Velocities stay at
  their defaults. Fetch Impacts makes (or reuses) an Object Merge of the asset's `IMPACTS` null beside the asset, fed
  by a DOP Import Records of the pieces' `Impacts` data (its parameters set by name).
* Parameters: Reset Simulation and Start Frame above the tabs, then the solver's tabs (folders found under its Data
  Options, a tab of simple folders kept whole; Guide Options skipped). Tab order, as RBD Bullet Solver's: Solver,
  Pieces, Collision, Forces, Constraints, any other solver tabs, Visualization (`visualization_tab`: a Visualize
  Geometries folder (header checkbox `VISUALIZE`, on: it gates every guide's Switch and greys out the folders, added
  to their own Disable When) with Geometry (Show Collision Shape, Shape Color), Ground and Collision Geometry (Show
  Geometry, Show Collision Shape, Color), Show Constraints (`SHOW_CONSTRAINTS`, off), Constraint Geometry (False Color
  Mode `FALSE_COLOR_MODE`, Attribute, Show Guides `SHOW_GUIDES`, Guide Radius), Impact Data (Show Impacts, off), Contact Points (Show Contact Points,
  the solver's `CONTACTS_TOGGLE`, off; Normal Length `CONTACT_NORMAL_LENGTH`, Scale by Impulse `CONTACT_BY_IMPULSE`, Impulse Scale `CONTACT_IMPULSE_SCALE`), then Inspector, as RBD Bullet Solver's; its Display Visualization Geometry master toggle, Show Active / Sleeping
  colouring and the constraint guide folders have no counterpart), then Advanced and Output always last; the solver's
  parameters are regrouped by name (`SOLVER_FOLDERS`, `IMPACT_SPEED`, `SHAPES_TOGGLE`, `CONTACTS_TOGGLE`, pulled with `pull`), whichever
  DOP tab holds them: the DOP's tabs and folders follow this layout (Contacts, Sleeping and Aging folders on the
  Solver tab, Force DOPs, Bounce / Friction and Glue on Forces, Stability, Mass & Inertia and Performance on Advanced), so only
  Contacts and Sleeping are rebuilt (Sleeping closed), Aging is pulled (`AGING_PARMS`) into Output's Attributes
  folder, Forces keeps the DOP's folders as they are, Advanced is flattened and regrouped by `TAB_GROUPS`, and DOP
  tabs left empty (Visualization, Output) are dropped. Solver: a General folder (World Scale, Time Scale), a
  Simulation folder (the solver's own settings, Solve on Creation Frame, Emit RBDs joined to Replicate RBDs, Cache
  Simulation with its label hidden, joined to Cache Memory (MB), which it disables when off), then Contacts and
  Sleeping. Cache Memory is the inner DOP network's value with the parameters on its row (`row_of`, `CACHE_MEMORY`).
  Advanced is Stability (warm starting, continuous, speed limit), Mass & Inertia (bounding box inertia, near-sphere tolerance), Sticky Collisions (External Constraint Network, Use Internal Constraint Networks), Performance (threads), Collision (the collider's Solve on Creation Frame) and
  Constraints (a closed folder per joint type). Collision: one Collision Geometry folder whose header checkbox is Use
  External Collisions (`usecollisions`, placed just before the folder, as RBD Bullet Solver's), holding Collision Type
  and the collision object's Shape, Material and CCD & Contacts folders (`COLLIDER_FOLDERS`, all named `collision_*`),
  the last cut to Contact Recycling as Contacts (`COLLIDER_DROPPED`: the rest does nothing for a Static / Kinematic
  body). Pieces: the pieces' Box3D Data folders (Shape, Body, Material, CCD & Contacts, Sleep, Wind) without their Allow
  Sleeping (`PIECES_DROPPED`; `drop_templates`), then an Override Attributes simple folder holding Override Attributes
  from SOP (`overwritefromsop`, label hidden, joined to Attributes, off, linked to the pieces' Packed Object, which
  then reads the SOP every step; the collision's is driven by Collision Type), the solver's Allow Sleeping is in the
  Solver tab's Sleeping folder instead (one switch for every body); names the solver also uses would get `piece_`.
  Conditions are rewritten with the names (the pieces' Start Asleep and Sleep Threshold grey out with the solver's
  Allow Sleeping). Inner solver `parmop_*` set to Set Always (the solver reads its settings every step, so an animated
  one acts mid-simulation; test `solver_sop_animated_setting`). The pieces' and collider's Box3D Data, the
  relationships and the ground stay Set Initial. Inside each tab the settings sit in collapsible folders, as RBD
  Bullet Solver's (`TAB_GROUPS`, `group_tab`) and with its tags (`group_type`, `group_default`,
  `sidefx::header_toggle`), every one open except Output's Impact Data, the Solver tab's Sleeping and the joint
  folders; Collision is one Collision Geometry folder with the collider's folders simple inside it (each disabled with
  Enable Collision Geometry off), Pieces is Shape, Body, Material, CCD & Contacts, Sleep and Wind (the Packed Object's Start
  Asleep, taken out of its Sleep tab and put first, `moved_settings`), and Add Impact Data (taken out of its Shape
  tab) is on Output. Test `solver_sop_layout`.
* Viewer state (`tools/assets/b3d_solver_state.py`, `STATE_NAME` / `STATE_FILE`, installed by `b3d_hda.add_viewer_state`),
  RBD Bullet Solver's trimmed: an Option Menu with Output for View Flags (Geometry / Constraint / Proxy,
  `setOutputForViewFlag`) and an inspector, hotkeys 1 to 5 and the HUD lines for them. The inspector prints the
  attributes of the primitive under the cursor (`inspectorattribs`, `inspectorfontsize`, `inspectorprecision` in the
  Visualization tab's Inspector folder) from the viewed output's geometry. RBD's false-colour constraint info,
  histogram and guide capture are not copied. The state name has no dot: its hotkey context is built from it.
  `b3d_hda.show_in_toolbar` puts Reset Simulation, Show Geometry, Show Collision Shape and Show Ground in the
  viewport's toolbar (export level 3, as RBD's toggles), and an `OnCreated` section sets Start Frame to `$FSTART` on a
  new node.
* Message Nodes (Node tab of the Type Properties, the `MessageNodes` section: relative paths, space separated) are
  set by `b3d_hda.set_message_nodes` so a warning from inside shows on the asset: the Solver SOP's `dopnet/box3d_solver`
  and Box3D Constraint Properties' `warn_if_no_constraints` (`MESSAGE_NODES`). Box3D Configure has none: only its own
  packing and cleanup nodes warn ("no match for name", "'__packed' is not a valid group", ...), on every cook, and
  listing them would show that noise. Only the node's own messages show, not its children's, so a subnet is no use.
  A group delete warns when its group is missing; `removeprimgroup` in a wrangle does not.
* Input / output labels are written into the DialogScript after the last `updateFromNode` (no hou setter). Wire
  colours come from the subnet's indirect input nodes and the OUT_* nodes (`INPUT_COLORS`: the constraints input
  pink); the IN_* nulls take their input's colour too (`NULL_COLORS`: packed geometry white, constraints pink).
