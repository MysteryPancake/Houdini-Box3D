# Box3D Solver SOP asset: constraint settings and thresholds

The Solver SOP's joint settings (Advanced > Constraints), Break Thresholds and constraint attribute updates. Its other
parameters and viewer state: [solver-sop-ui.md](solver-sop-ui.md). Its network: [solver-sop.md](solver-sop.md). Index
and rules: [CLAUDE.md](../../CLAUDE.md).

`tools/assets/make_solver_sop.py` and the `b3d_solver_*.py` modules build these.

* Advanced > Constraints (`b3d_solver_constraints.py`, as RBD Bullet Solver's joint settings): every relationship in
  `RELATIONSHIPS` gets a closed folder with its settings (those in the node's parameter folders, else all but
  `DATA_PARMS`, that have a `parmop_*` menu: SideFX's colour, radius, link and `guide_*` display settings have none
  and stay off), named `<node>_<setting>`, linked to the inner node and Set Initial (`finish_constraints`).
  `scale_joint_settings` wraps the existing channel reference instead of replacing it, so World Scale multiplies the
  promoted value. Each folder leads with Enable (`use<name>`, read by a Switch `switch_use_<name>` in front of the
  relationship node), Data Name (the node's `dataname`, which `constraint_name` matches) and Default Operation
  (`<name>_defaultparmop`, linked to the node's and driving each promoted setting's `parmop_*` menu: 0 initial, 1
  always, 2 never, so a Set Always one acts every step; a keyed setting left at Set Initial is read once, as RBD Bullet
  Solver SOP's). `SOP_DEFAULTS` gives the SideFX types' settings RBD Bullet
  Solver's defaults (its SOP uses 1 where SideFX's nodes have their own), `SOP_DATA_NAMES` its Spring
  (named `Spring`; every relationship is enabled by default), `PIECE_DEFAULTS` the Pieces Bounce (0.25). A float
  attribute multiplies the setting in both solvers, so what a `strength` attribute, RBD Constraint Properties or RBD
  Cone Twist Constraint Properties writes means the same in each (`solver_sop_cone_twist_properties_bullet`). So a Cone
  Twist line with no limit attributes has 1 degree limits, Bullet's; one with no `constraint_type` too, from which
  Bullet makes no joint and the plugin does.
* Break Thresholds (`b3d_solver_breaks.py`, first on the Constraints tab, then Export Broken Constraints): RBD Bullet
  Solver's `Constraint_Solver` for the Angle, Distance, Force, Impact and Torque Thresholds, At Frame and each entry's
  Group (not its Plastic Flow Thresholds or VEX snippet). Data Defaults are RBD Bullet Solver's (enabled, Constraint Names `Soft Hard`, only the Distance Threshold on at 1, no Scale
  Attribute), so a Soft or Hard constraint stretched past its Rest Length by 1 breaks in both. The parameters are
  Bullet's names (`enable_constraintbreaks`, the `breaks` multiparm, `constraint_names#`,
  `constraint_group#`, `constraint_mode#`, `constraint_usefromframe#`, `constraint_useatframe#`, and per key in `THRESHOLDS` `constraint_use<key>#`,
  `constraint_<key>threshold#`, `constraint_scale<key>#`, `constraint_use<key>var#`, `constraint_<key>attribupdate#`).
  The C++ solver tests them after its step ([joint-networks.md](joint-networks.md)): on the `joints` bench scene
  (15,000 pairs) its Break Thresholds stage is about 0.15 ms a frame. `store_primid` (the
  primitive wrangle that writes `__primid`, the last SOP before the DOP network's constraints input) has
  `ENTRIES_VEX` appended (`add_break_entries`): its first primitive writes the entries as the kBreakEntries detail
  attribute, one dictionary each, with World Scale (Distance, Force and Impact), Relative to Start Frame and Emit (no
  Update from Input while emitting) applied; while Break Thresholds are off it removes one the input brings. The
  solver finds that SOP through the SOP Path of the node that made the network (`constraint_geometry`,
  `networkSourceGeometry`) and cooks it at the step's time, so an animated entry applies when it changes, and Update
  from Input reads the attribute from it. Names match as patterns, as the `@constraint_name=`
  group Bullet's wrangle uses. The Group is passed as its string and parsed in C++ on the constraints each step
  (`GOP_Manager::parsePrimitiveGroups`: names, ranges and `@attribute` expressions), as Bullet's wrangle runs over its
  group; an entry whose group has an `@` expression tests every constraint each step (`BreakRule::groupIsDynamic`), since the group can hold others once an attribute changes.
  Enable Attribute Update from SOPs runs after the solver, so a threshold scaled by an attribute it copies breaks a frame after Bullet's (`solver_sop_constraint_updates_bullet`). Variance draws from a
  hash of `__primid` (`breakVarianceFactor`), not VEX `rand`, so which constraints break differs from Bullet's. Tests
  `solver_sop_break_impact_bullet`, `solver_sop_break_atframe_bullet`, `solver_sop_break_distance_bullet`,
  `solver_sop_break_attrib_update_bullet`, `solver_sop_break_variance_bullet`, `solver_sop_break_force_bullet`, `solver_sop_break_scale_bullet` (against
  the RBD Bullet Solver SOP), `solver_sop_break_group` (also against it), `solver_sop_break_next_settings`,
  `solver_sop_break_names_match` and the INFO `solver_sop_break_angle_torque_bullet`.
* Constraint attribute updates (`tools/assets/b3d_solver_updates.py`, as RBD Bullet Solver's): the Constraints tab's Override
  Attributes folder (`enable_constraintupdates` with its label hidden, joined to `constraint_attributes`, then
  `constraint_attribgroup`) runs a SOP Solver DOP (`constraint_updates`) over the ConstraintGeometry behind an Enable
  Solver DOP, after the Box3D Solver: an Attribute Copy SOP copies the listed attributes from `live_constraints` (an Object
  Merge of the DOP network's constraints input) matched by `__primid`, onto the Group's constraints. Overwrite with
  SOP (`constraint_reloadfromsops`, Advanced > Constraints) drives `constraint_geometry`'s Default Operation (Set
  Always: read the whole input again every step) and greys the update out. Test `solver_sop_constraint_updates_bullet`.
