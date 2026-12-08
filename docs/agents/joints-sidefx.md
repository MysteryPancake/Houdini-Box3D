# SideFX constraint data and Glue

Glue, Hard, Spring, Bullet Soft and Cone Twist mapped onto Box3D joints. Joint nodes, networks and live frames:
[joints.md](joints.md). Index and rules: [CLAUDE.md](../../CLAUDE.md).

**SideFX constraint data** (`core/Box3DSideFX.*`, tested in `tests/core_sidefx.cpp`; read in `Box3DJointRead.cpp`):
* Found by data type among the same subdata as our nodes (`networkKinds`): `SIM_ConRelGlue`, `SIM_ConRelHard`,
  `SIM_ConRelSpring`, `SIM_ConRelBulletSoft`, `SIM_ConRelConeTwist` (names from a Houdini 22.0 probe; their default
  Data Names are Glue, Hard, ConRelSpring, Soft, ConeTwist). Only Hard and Spring have HDK headers, so all five are read
  the same way, by name (`box3dDataOption` in `Box3DHoudiniUtil.h`: `dynamic_cast` to `SIM_OptionsUser`, polymorphic
  through its virtual destructor, and `importOption`, else `SIM_Query::getFieldFloat("Options", 0, name)`, scalars
  only), per option in `sideFXParams()`. Option names are the node
  parameter names, from the same probe. `Box3DJointKind` holds the SideFX type and options instead of a joint type.
* Per primitive: matching primitive attributes modify the options (floats multiply, ints / vectors replace, except
  Glue's `strength`, which follows Bullet's `getStrength`: a negative node Strength takes the attribute as it is, a
  negative attribute wins, `combineGlueStrength`; our `jointParams` overrides are not applied), `constraint_type` is read (missing, empty or unknown: position, as
  SideFX's help says and Bullet does: `sidefx_hard_untyped`), then `mapSideFX` picks the joint:
  * Glue: rigid weld holding the pieces where they are (when it is made: a network that turns on after its pieces
    moved holds them there, its frame offsets taken from the anchors moved with their pieces, `nowA` / `nowB` in
    `specFor`; Hard (all) takes the authored anchors at rest instead and pulls the pieces back, as Bullet's:
    `bullet_late_joint`), never colliding, never broken by force or torque. It breaks on
    the impulse of the hits it takes, as the Glue help describes Bullet's (`core/Box3DGlue.h`, Houdini-free,
    `tests/core_glue.cpp`): after every Box3D step `collectGlueHits` adds the normal impulse of each glued body's
    contacts (not its glued neighbours', nor its own glue group's: see `glueSameGroup`,
    [glue-compound.md](glue-compound.md); nor a moving kinematic body's, `glueIgnoresContact`: Bullet's Glue counts nothing of a
    SOP Solver's pusher at any speed (a kinematic body at rest is a ground, as the Solver SOP's collision pieces are), the bond of a pair it hits holding from the same Strength at 3 and at 6 m/s, so
    neither the hits nor the estimate take it, `glue_kinematic_hit`) to its hits; at the end of the frame `advanceGlue` spreads them over the
    bonds (`impulse` shares: itself 1, each bond its Propagation Rate, `propagationiterations` rounds), adds the two
    bodies' results to the bond's `impact` after it decayed by `impulse_halflife`, and queues a bond over its Strength
    (< 0 never) for `jointsAfterStep`, which breaks it with the force ones (the `broken` group,
    `next_constraint_name`). A bond also breaks when its decayed `impact` plus the spread break estimate passes the
    Strength (below), and keeps that as its `impact`. How the frame keeps the bonds and gathers the hits:
    [glue-impulse.md](glue-impulse.md). Every contact counts, a resting body's weight included, as in Bullet (a deliberate match: only the contacts inside a
    glue group are left out). A hanging piece has no contacts and holds at any Strength (`sidefx_glue`); a landing is
    a hit (`glue_impact`). `impact` matches Bullet's own (peak within ~20%, the same decay: `glue_impact_trace`).
    * The break estimate (`estimateGlueBreaks`, `Box3DGlueEstimate.cpp`, once a frame in Pre-Solve; the maths in
      `core/Box3DGlueEstimate.h`, checked in `tests/core_glue.cpp`): Bullet breaks glue before its step, on an impulse
      estimate at every point where a trial step has the glued body (the pieces of a group merged into one rigid body)
      sink into something, (1 + e v) v / d, summed per piece and spread like hits. The trial is
      `Box3DWorld::trialContacts` (`Box3DWorldTrial.cpp`, `tests/core_trial.cpp`): every awake dynamic body moved a
      whole frame (`stepDt`) on with its velocity and gravity, each group's shapes (its pieces, or the compound body
      that carries them) collided there with Box3D's manifold functions against the shapes near them (hulls, spheres,
      capsules, meshes, height fields and baked compounds; a capsule against a mesh or height field triangle by
      triangle), the rest moved too, so a falling box reaches a resting group. Pairs that cannot collide (filters,
      no-collide groups, a joint without Collide Connected) are left out. Groups that share their carriers (a compound
      with pieces of several groups) are tried once. A group is searched within the fastest point speed as the frame
      begins (`fastestPointSpeed`: the last frame's `moves` and `Box3DWorld::speedSetSinceStep`, what the sync gave
      since, noted only while the last frame had glue or the world is new: `setTrackSetSpeeds`); when no two bodies could close faster than Box3D's hit threshold (`hitSpeedThreshold`), nothing is
      tried. v is the closing speed at the point; only points that close faster than that threshold without the
      frame's gravity (`TrialContact::ownApproach`) count, the slower ones being a body at rest, left to their real
      impulse, and pairs that cannot are not collided. e is the two
      restitutions multiplied; d is the group's impulse denominator at the point (`GlueBody`, from `mergePieces` of the
      pieces' poses and mass data, so a compound and welds are the same) plus the other body's. A compound's body has
      no entry, so its shapes' owners come from `shapeKeysByHandle` and the members' shape ranges; a contact with a
      dynamic body that is neither a piece nor has an entry is left to its real impulse. Only groups with a bond left
      are tried, and nothing when no bond can still break. How close the Strength that holds comes to Bullet's
      (`glue_break_match`, `glue_break_substeps`, and an edge landing of a fractured block):
      [status-areas.md](status-areas.md).
    * A negative iteration count is the global one (the `propagate_iteration`
    detail attribute of the network, read by `NetworkReader::glueIterations`; one round without it); the most
    iterations of any bond set the rounds.
    * Material: Bullet runs a glue group as one body with the pieces' friction and bounce weighted by their mass, so
      `applyGlueMaterials` (`Box3DGlueMaterial.cpp`, after `syncCompounds`) gives every dynamic piece of a group and
      each compound of it that average, in both modes; a piece that leaves every group gets its own back. It runs only
      when the bonds, the compounds or the bodies changed (`bullet_glue_materials`). A frame where only bonds broke
      (no compound, no body changed) works from what the last full pass read of each piece (`glueMaterialPieces`) and
      sets only the materials whose average moved, so it asks Box3D for nothing else.
    * On welds (`gluecompound` off) the same material does not give the same rebound: Box3D's bounce passes solve
      contacts and no joints, so only the pieces touching something bounce and the welds hand it on afterwards, and the
      rebound falls as Substeps rise. Two stacked slabs averaging bounce 0.65 dropped 2 m come back at 0.68 of the
      impact speed at Substeps 2, 0.51 at 3 and 0.14 at 10; one body stays near 0.63 (Bullet 0.69). Bounce Iterations
      and Bounce Propagation do not change it.
  * Glue as One Body (`gluecompound`) and no contacts inside a glue group: [glue-compound.md](glue-compound.md).
  * Hard: all -> rigid weld with the anchors kept the rest length apart (as Bullet does; with none, 0 or below, the anchors are
    brought together: `bullet_hard_rest_zero`); position -> spherical joint (Bullet's pin: see "Position with a rest length" below), or a rigid
    distance joint at the rest length when the rest anchors coincide; rotation -> motor joint, angular spring only at 60 Hz / ratio 2 with
    unlimited torque (Box3D has no rigid rotation-only joint). CFM, ERP, iterations and the angular motors are ignored.
  * Bullet Soft: stiffness is already Hz. all -> motor joint with linear and angular springs (enableangular picks the
    angular stiffness / damping), frames offset by the rest length; position -> linear-only motor joint (offset as below; a sprung distance joint
    when the rest anchors coincide, and a plain linear motor joint when the rest length is ~0); rotation -> angular-only motor joint. Plasticity is ignored.
  * Spring: as Soft, after converting Hooke's constant and absolute damping per joint: Hz = sqrt(k / m) / 2 pi,
    ratio = c / (2 sqrt(k m)), with m the reduced mass of the dynamic bodies (one dynamic body: its mass) for the
    linear spring, and the mean principal inertia the same way for the angular one. The masses it was made from are kept
    (`massDependent`, `massA` / `massB` on the entry); `syncJoints` compares them with the bodies' now each step and
    reprocesses a network whose Spring's masses changed, so its Hz and ratio follow (`sidefx_spring_mass`).
  * Position with a rest length (Hard, Soft, Spring): Bullet shifts anchor A by the rest length along the direction
    between the anchors at rest, fixed in A's frame (`simSetRestLength`), and pins (Hard) or springs (Soft, Spring) anchor
    B to that point in all three axes, so it is not a distance: a box beside the fixed one with the rest length their
    distance stays where it is (`bullet_position_rest_length`). `SideFXJoint::offsetOnA` shifts anchor A's frame by all
    of the separation (the all mode splits it between both frames, which is the same while the pieces are locked to each
    other, but a position-only joint lets B turn about its anchor). The rest anchors on top of each other have no
    direction, and Bullet takes the current one, each frame, with its three rows holding the anchors' relative velocity: a
    box hung from the shared point opens a gap under its weight and ends the rest length along it, not swinging
    about the point. Those joints (`SideFXJoint::reaim`, from `SideFXContext::anchorDistance`, the authored anchors'
    distance, so the choice does not change as the pieces move) are the same Spherical or linear Motor joint, with no shift
    while the anchors are within `kSideFXAimMinDistance`, and `reaimJoints` (`Box3DJointSync.cpp`, before the steps;
    `Box3DWorld::reaimJointFrameA`) aims frame A's shift along the anchors' line again each frame, updating the entry's
    `adjA` so the written anchors stay the anchors. A joint made later (a rebuilt world) starts from the anchors as
    they are (`bullet_soft_coincident_anchors`, `bullet_position_rest_length`, `position_rest_rebuild`). Which way that
    gap opens comes from the first frame's sag, which differs between the solvers, so a swinging piece then moves
    differently in each; a pin, or a rest offset fixed at rest, swings as Bullet's (`bullet_hard_pendulum`).
  * Cone Twist: spherical joint with an elliptical cone (the fork's `coneAngleY`; `ellipticalCone` in
    `JointSettings` when the two differ). Bullet twists about x, Box3D about z, so each frame is turned so z = the twist
    axis and x = the up axis (constrained axes on point 0, goal axes on point 1). Max Up Rotation is the turn about the
    up axis, so it limits the swing toward y (`coneAngleY`) and Max Out Rotation the swing toward x (`coneAngle`). Bullet's
    first body is point 0's (the constrained end) and its second point 1's (the goal), as here
    (`bullet_cone_twist_goal_frames`). With the world as point 0 and a body as point 1 Bullet keeps the body as its
    first one, so the body has the constrained axes and the world the goal axes: `SideFXContext::swapEnds`, set in
    `specFor`, gives frame A (the world) the goal axes, moves the Rest Length shift onto frame B (`offsetOnB`) and
    inverts the motor's target (`bullet_cone_twist_goal_world`, `bullet_cone_twist_motor_world`). Houdini's default
    Max Twist is 0, a locked twist. The
    agent ragdolls' elbows (Max Up 52.5, Max Out 0) bend toward the out axis in Bullet as this has them. Each is clamped
    to Box3D's 90 degree maximum; 180 or more is no limit on that side (90), and the cone is off when both are
    (Houdini's default). Twist limit +-Max Twist (180 or more: none). Rest Length: anchors that start apart are kept
    that far apart, anchor A's frame shifted as a Hard position joint's (`offsetOnA`, `bullet_cone_twist_rest_length`);
    anchors at one point stay together, where Bullet's gap opens as the piece sags and not while a motor holds the
    joint (re-aiming would jump to it at once). Softness, the soft-constraint options and translation ranges are
    ignored. Its motor: [cone-twist-motor.md](cone-twist-motor.md). Bullet makes no joint for a Cone Twist line whose
    `constraint_type` is missing or `position`; the plugin makes one for any.
  * Hard / Spring / Soft / Cone Twist: Collide Connected = !disablecollisions.
* **Frame offsets**: a SideFX joint's frames need not sit on its anchors. `sideFXFrameOffsets` gives each anchor an
  offset in its own axes (`adjA` / `adjB` on `Box3DJointEntry`): a rotation (cone twist) and/or a shift along the
  anchor line so the frames meet when the anchors are `separation` apart (Soft / Spring / Hard all with a rest
  length), or are as far apart as now (`holdSeparation`: Glue; anchors from Connect Adjacent
  Pieces sit at the centroids, and a plain weld there would pull the pieces together). The joint is made from
  `applyFrameOffset(anchor, adj)`; `writeJointResults` and the `next_constraint_name` switch write
  `removeFrameOffset(frame, adj)` back as `current_P` / `current_orient`, so the anchors stay anchors, and `local_P` /
  `local_orient` hold the joint's own frames (compared with the offset anchors in `localFrameAgrees`). Offsets are
  fixed when the joint is made; their inputs (rotations, separation, the hold flag, not the anchor positions) are in
  the joint signature. Our Weld's Hold Separation (`JointSettings::holdSeparation`, `hold_separation`, not a Box3D
  setting) gets Glue's hold offsets in `specFor`. Identity offsets (our other nodes) bypass the math.
