# Houdini tests on the Solver SOP

Conventions for a test whose Box3D side runs on the Box3D Solver SOP. Running tests: [build.md](build.md), "Tests". The
helpers are in `tests/houdini/checks_sop_common.py`, and their docstrings say what each does.

## Writing one

* A simulation test runs on the SOP unless it needs something only a DOP network has (below).
* `sop_net` (or `solver_net`, `sop_joints`, `sop_glue`, `static_object_net`) returns a `SopNet`, which stands where a DOP
  network would: `step` and the simulation readers work on it unchanged. Every frame it also checks the SOP's outputs
  against the simulation.
* A shared scene helper takes a `kind` argument (`"sop"` or `"dop"`) that defaults to `PORTED`.
* `BOX3D_TEST_KIND=dop` runs those tests on the DOP. A failure that passes there is the SOP's. Diff the two runs' output
  too: a difference inside a test's tolerance shows only there.
* Set joints up with their constraint properties node (`joint_properties`), and pieces with Box3D Configure
  (`configured_boxes`). Keep an attribute on a wrangle (`packed_boxes`) when the attribute itself is what the test
  checks: missing or out-of-range values, changes during the simulation, or RBD Configure's output.
* In a test against Bullet, only the Box3D side takes these helpers. Bullet stays the reference.

## What differs from a DOP network

* The SOP has defaults of its own, which `match_dop_defaults` sets back.
* Constraints are read once. A later change needs Enable Attribute Update from SOPs or Overwrite with SOP.
* Broken constraints leave the Constraints output unless Export Broken Constraints is on.
* There is one pieces object and one ground, and Force DOPs do nothing (POP forces go in the asset's `FORCES`).
* The ground and colliders are made after the pieces. A DOP merge with the ground first makes contacts in another order,
  so the two kinds can differ in impact record counts and last digits.

## What stays on the DOP

RBD Objects, crowd agents, Force DOPs, the Box3D Packed Object, several objects or other solvers, rewiring a network,
DOP node UI, OBJ Path transforms, pieces born mid-simulation (the Geometry output only moves the pieces its input has),
loose points (neither Solver SOP simulates them) and what a DOP solver says about unpacked geometry.
