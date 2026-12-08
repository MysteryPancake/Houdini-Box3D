# Status: untested settings

Node settings that no Houdini test sets. A setting not listed here is set by some test, not necessarily checked well.
Remove one once a test sets it. Other unverified items: [status.md](status.md), [status-areas.md](status-areas.md).
Index and rules: [CLAUDE.md](../../CLAUDE.md).

## Solver (DOP and SOP)

* Set in the C++ tests only: `contactpushspeed`, `contactrecycledistance`, `restitutionpropagation`,
  `restitutioniterations`, `isotropicinertia`.
* Set by no test: `stickynetwork`, `stickyinternal`.

## Box3D Data and the Solver SOP's Pieces tab

* Not set as parameters (several are tested as point attributes): `bullet_radius`, `bullet_length`, `bullet_primT`,
  `bullet_primR`, `computecom`, `lineardamping`, `angulardamping`, `ccdthreshold`, `fastobject`, `contactrecycling`,
  `startasleep`, `sleepthreshold`, `windlift`, `windmaxspeed`.
* `box3d_data_hand_set_shape` uses a Box3D Data DOP only with `BOX3D_TEST_KIND=dop`.

## Solver SOP only

* Collision tab: `collision_defaultshape`, `collision_autofit`, `collision_hullperconnected`, the `collision_bullet_*`
  shape settings, `collision_rollingresistance`, `collision_tangentvelocity`, `collision_lineardamping`,
  `collision_angulardamping`, `collision_contactrecycling`.
* Break Thresholds: variance (except Distance), attribute scaling for Force, Angle and Torque, Relative to Start Frame.
* Visualization: `vis_mode`, `customattrib`, `showimpacts`, the Inspector.
* Output: `transfertoproxy`.

## Box3D Configure

* `nameprefix`, `createpath`, `createpackedfragments`, `bboxr`.
