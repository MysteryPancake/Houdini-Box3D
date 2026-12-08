# Status: untested settings

Node settings that no Houdini test sets. A setting not listed here is set by some test, not necessarily checked well.
Remove one once a test sets it. Other unverified items: [status.md](status.md), [status-areas.md](status-areas.md).
Index and rules: [CLAUDE.md](../../CLAUDE.md).

## Joints (DOP nodes, Solver SOP, Box3D Constraint Properties)

A `*` marks a setting the C++ tests do not set either.

* All types: `constraint_stiffness`, `constraint_damping_ratio` (the C++ tests set them on a Wheel only).
* Wheel: `enable_suspension_spring`, `suspension_stiffness`, `suspension_damping_ratio`*, `enable_suspension_limit`*,
  `lower_suspension_limit`*, `upper_suspension_limit`*, `steering_stiffness`*, `steering_damping_ratio`*,
  `target_steering_angle`*, `max_steering_torque`, `upper_steering_limit`, `max_spin_torque`.
* Spherical: `elliptical_cone`, `cone_angle_y`, `enable_twist_limit`, `lower_twist_angle`, `upper_twist_angle`,
  `motor_velocity`*.
* Distance: `min_length`*, `max_tension_force`, `max_compression_force`*, `max_motor_force`*.
* Prismatic: `target_translation`*, `max_motor_force`*.
* Motor: `linear_stiffness`, `linear_damping_ratio`, `angular_velocity`*, `max_spring_force`, `max_spring_torque`.
* Motion Lock: `lock_x`, `lock_y`, `lock_z`.
* Parallel: `limit_torque`*, `max_torque`.
* Weld: `linear_damping_ratio`.

## Solver (DOP and SOP)

* Set in the C++ tests only: `contactpushspeed`, `contactrecycledistance`, `restitutionpropagation`,
  `restitutioniterations`, `maxlinearspeed`, `isotropicinertia`, `impactminspeed`.
* Set by no test: `forceswake`, `stickynetwork`, `stickyinternal`.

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
