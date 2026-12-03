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
  always, 2 never, so a Set Always one acts every step). `SOP_DEFAULTS` gives Glue, Hard, Soft and Spring settings RBD
  Bullet Solver's defaults (its SOP uses 1 where SideFX's nodes have their own: Glue Strength and Half-life 1, Soft
  stiffness and thresholds 1, Spring damping 1, Hard CFM and ERP 1), `SOP_DATA_NAMES` its Spring
  (named `Spring`; every relationship is enabled by default), `PIECE_DEFAULTS` the Pieces Bounce (0.25): a `strength` attribute multiplies the setting in
  both solvers, so the same scene breaks at the same impulse (`glue_fracture_vs_bullet`). Cone Twist keeps the node's
  defaults: Bullet makes no joint from them on a line without `constraint_type` rotation or all
  (`bullet_cone_twist_goal`), so there is nothing to match.
* Break Thresholds (`b3d_solver_breaks.py`, first on the Constraints tab, then Export Broken Constraints): RBD Bullet
  Solver's `Constraint_Solver` for the Angle, Distance, Impact and Torque Thresholds and At Frame. Data Defaults are
  RBD Bullet Solver's (enabled, Constraint Names `Soft Hard`, only the Distance Threshold on at 1, no Scale
  Attribute), so a Soft or Hard constraint stretched past its Rest Length by 1 breaks in both. A SOP Solver DOP
  (`constraint_breaks`, Name `ConstraintGeometry`) loops over the entries as Bullet's does: `break_begin` (Fetch
  Feedback), `break_metadata` (the `iteration`), `break_end` (Count = `breaks`), inside Block Begin / End Compile
  nodes (`break_compile_begin`, `break_compile_live`, `break_compile_end`; compiled it costs a third of what it does
  uncompiled, 1.9 against 6.5 ms a frame on the `fracture` bench scene with `breaknames=Glue`, so every constraint is
  looked at). `switch_break_matches` goes around the loop while no entry names a constraint in the geometry (the
  detail wrangle `break_matches`, `MATCH_VEX`; a name that is not a plain word may be a pattern and always runs it).
  It reads the simulated constraints, not the input, so switched, updated and emitted names count. The SOP Solver's
  import and rewrite remain: on the `fracture` bench scene (102,000 Glue lines) a frame is 65.7 ms skipping, 67.9
  looping and 61.4 with Break Thresholds off. Testing the thresholds in the C++ solver after its write-back instead
  was tried and dropped: no clear gain on that scene (the frame differences were within run-to-run noise), for a hidden
  solver DOP string the asset fills from its multiparm by a Python expression (a SIM_Data has no multiparms) and a
  one-frame lag behind Enable Attribute Update from SOPs. Test `solver_sop_break_names_match`.
  The primitive wrangle `break_constraints` (`BREAK_VEX`) deletes the primitives whose `impact` passes an
  entry's threshold, or switches them to `next_constraint_name`. The entries run in order, so a constraint one
  switches to another name can be taken by a later one, as Bullet's. The entry's settings are spare parameters of the
  wrangle (`break_spare_parms`: `constraint_<name>` is the asset's `constraint_<name>#` of `iteration + 1`), read
  through its spare input, the metadata block: `detail(-1, "iteration", 0)` (a node path is an error inside a compiled
  block). Its Group (`GROUP_EXPRESSION`: Hscript on the wrangle's spare `names_raw` / `names`, no Python, which is
  slow) is the entry's names as one `@constraint_name=a,b` pattern, so the match is exact, as Bullet's, and happens
  natively (string work in VEX per primitive is slow: `tolower`
  alone cost 340 ms a frame on 45,000 primitives). The parameters are Bullet's names (`enable_constraintbreaks`, the
  `breaks` multiparm, `constraint_names#`, `constraint_mode#`, `constraint_usefromframe#`, `constraint_useatframe#`,
  and per key in `THRESHOLDS` `constraint_use<key>#`, `constraint_<key>threshold#`, `constraint_scale<key>#`,
  `constraint_use<key>var#`) and rules (Distance and Impact thresholds x World Scale, x the `strength` attribute with
  Scale by Attribute (with Update from Input, `constraint_<key>attribupdate#`, the same constraint's value in the live
  Constraints input: `live_constraints`, an Object Merge of the DOP network's constraints input, through
  `break_compile_live` and `break_live` as the wrangle's third input, found by `__primid`, which `store_primid` writes
  on the input), scattered by Variance with `__primid` else the primitive number; Distance compares against threshold
  + `restlength`; At Frame's window is 0.5 / Global Substeps). The SOP Solver is the Multiple Solver's last input,
  behind an Enable Solver DOP (`enable_constraint_breaks`, on while Break Thresholds are on and the Constraints input
  has points: the compiled loop costs about a millisecond a step over nothing): off, the constraint geometry is not
  imported, because a rewrite changes its data ids and the solver then reads the whole network again each step. Test
  `solver_sop_break_impact_bullet`, `solver_sop_break_atframe_bullet`, `solver_sop_break_distance_bullet`,
  `solver_sop_break_attrib_update_bullet`, `solver_sop_break_variance_bullet`, `solver_sop_break_scale_bullet` (against
  the RBD Bullet Solver SOP), `solver_sop_break_next_settings` and
  the INFO `solver_sop_break_angle_torque_bullet`.
* Constraint attribute updates (`tools/assets/b3d_solver_updates.py`, as RBD Bullet Solver's): the Constraints tab's Override
  Attributes folder (`enable_constraintupdates` with its label hidden, joined to `constraint_attributes`, then
  `constraint_attribgroup`) runs a SOP Solver DOP (`constraint_updates`) over the ConstraintGeometry behind an Enable
  Solver DOP, before the breaks: an Attribute Copy SOP copies the listed attributes from `live_constraints` (an Object
  Merge of the DOP network's constraints input) matched by `__primid`, onto the Group's constraints. Overwrite with
  SOP (`constraint_reloadfromsops`, Advanced > Constraints) drives the Constraint Network's Reload from SOPs (read the
  whole input again every step) and greys the update out. Test `solver_sop_constraint_updates_bullet`.
