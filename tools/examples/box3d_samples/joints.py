"""Box3D's Joints samples (samples/sample_joint.cpp). A joint is a constraint network line between two bodies' anchors
(an empty name is the world, Box3D's static ground body), its settings a Box3D relationship node's parameters: the
sample's sliders and checkboxes, live in Houdini as they are in the sample app."""

import math

from .common import (VEX_FUNCTIONS, Bodies, box_impulse, create, finish, height_field, make_points, motion_locks,
                     num, rock_points, sample, set_menu_token, set_parm, vec)
from .compound import copied_pieces

SOURCE = "sample_joint.cpp"

H = math.sqrt(0.5)
Z_TO_Y = (-H, 0.0, 0.0, H)  # b3ComputeQuatBetweenUnitVectors( z, y ): a quarter turn about -x
X_TO_Y = (0.0, 0.0, H, H)  # ( x, y ): about z
Y_TO_Z = (H, 0.0, 0.0, H)  # ( y, z ): about x
Y_TO_X = (0.0, 0.0, -H, H)  # ( y, x ): about -z

# The joints' settings are written by Box3D Constraint Properties nodes (one per joint, named <joint>_properties).
TRY_NODE = "in the {kind} joint's Box3D Constraint Properties node, {what}."


def node(kind, name, **parms):
    """A Box3D <kind> relationship node named `name`, its Data Name (the lines' constraint_name) its name too: nodes
    of one type would otherwise share the type's default Data Name, and all their lines one node's settings."""
    return (f"box3d_{kind}conrel", name, {"dataname": name, **parms}, name)


@sample("Joints", "Distance Joint", SOURCE, frames=300)
def distance_joint(s):
    count, length = 1, 1.0
    b = Bodies(s.tag, {"angulardamping": 0.0})
    b.ground(20.0)
    b.stream("balls", b.sphere("balls", 0.25), f"""\
// {count} sphere(s) of radius 0.25 a joint length apart along x, 20 m up: DistanceJoint's Count {count}.
v@P = set({num(length)} * (@ptnum + 1), 20, 0);
""", count, cd=(0.85, 0.45, 0.3), density=20.0, angulardamping=1.0)
    lines = [("" if i == 0 else f"balls{i - 1}", (length * i, 20.0, 0.0), f"balls{i}", (length * (i + 1), 20.0, 0.0),
              "rods") for i in range(count)]
    return finish(s, b, about="""\
A ball hangs on a 1 m distance joint to the world, started level: a rigid pendulum. The joint's spring and limit
are off.""",
                  try_=TRY_NODE.format(kind='Distance', what='turn on Enable Spring or Enable Limit'),
                  joints=[node("distance", "rods", stiffness=5.0, damping_ratio=0.5, limit_spring_force=1,
                               max_tension_force=2000.0, max_compression_force=100.0, min_length=1.0,
                               limit_max_length=1, max_length=1.0)],
                  lines=lines)


@sample("Joints", "Filter", SOURCE, frames=120)
def filter_joint(s):
    b = Bodies(s.tag)
    b.ground(20.0)
    b.stream("boxes", b.box("boxes", 0.5, 0.5, 0.5), "// Two cubes side by side.", [(2, 4, 0), (-2, 4, 0)],
             cd=(0.9, 0.6, 0.2))
    return finish(s, b, about="""\
Two cubes joined by a filter joint. It holds nothing, it only stops the pair colliding with each other. They
fall side by side onto the ground.""",
                  try_="move one cube over the other in boxes_positions: they pass through each other.",
                  joints=[node("filter", "no_collision")], lines=[("boxes0", (2, 4, 0), "boxes1", (-2, 4, 0),
                                                                   "no_collision")])


@sample("Joints", "Motor Joint", SOURCE, frames=600)
def motor_joint(s):
    b = Bodies(s.tag, {"animated": 0, "collision_maskbits": -1})
    b.ground(20.0)
    speed = b.slider("speed", "Speed", 1.0, -5.0, 5.0,
                     "How fast the target runs along its path (the sample's Speed slider, which starts at 0). "
                     "Restart the simulation after changing it.")
    b.stream("target", b.sphere("target", 0.1), f"""\
// The kinematic target (active 0, animated 1), moved each step by b3Body_SetTargetTransform along a figure of eight
// in the xy plane, turning about z. The sample advances its time by Speed each step before setting the target, so the
// pose at time T is the path at Speed * T. It collides with nothing (collision_maskbits 0): the sample's has no shape.
float t = {speed} * @Time;
v@P = set(6.0 * sin(2.0 * t), 10.0 + 4.0 * sin(t), 0.0);
p@orient = quaternion(2.0 * t, {{0, 0, 1}});
i@group_kinematic = 1;
""", cd=(0.75, 0.55, 0.85), note="a small ball to show the target; the sample's target body has no shape",
             collision_maskbits=0)
    b.stream("box", b.box("box", 1.0, 0.25, 0.25), "v@P = {0, 10, 0};", cd=(0.9, 0.6, 0.2),
             note="b3MakeBoxHull( 1, 0.25, 0.25 ): 500 kg")
    b.stream("spring_box", b.box("spring_box", 0.5, 0.5, 0.5), "v@P = {-2, 2, 0};", cd=(0.4, 0.65, 0.9),
             note="held in the air at its starting pose by a motor joint to the world at its corner (-1.75, 2.25, 0)")
    # Port notes: the target is an animated piece (active 0, animated 1) posed from target_points, and the sample's
    # Speed slider (0 when the sample starts: nothing moves until you drag it) is Speed on the geometry object's Sample
    # tab, set to 1 here. The force and torque readout is dropped. From frame 30 on both boxes are where Box3D's are,
    # to a millimetre; on the first frames the chasing box starts a little slower.
    return finish(s, b, about="""\
A box chases a moving target. The target (the small ball) runs along a figure of eight, turning as it goes. The
box is joined to it by a motor joint that pulls the box's position and rotation towards the target's, so it
follows with a lag and swings at the turns. A second box near the ground hangs in the air on a stiffer motor
joint to the world, which holds it where it started.""",
                  try_="""\
set Speed to 3 on the geometry object's Sample tab (and restart), or lower max_spring_force and max_spring_torque
for the chase joint, in chase_properties (a Box3D Constraint Properties node), so the box falls behind and sags.""",
                  joints=[node("motor", "chase", linear_stiffness=4.0, linear_damping_ratio=0.7, angular_stiffness=4.0,
                               angular_damping_ratio=0.7, max_spring_force=400000.0, max_spring_torque=500000.0),
                          node("motor", "hold", collide_connected=1, linear_stiffness=7.5, linear_damping_ratio=0.7,
                               angular_stiffness=7.5, angular_damping_ratio=0.7, max_spring_force=200000.0,
                               max_spring_torque=10000.0)],
                  lines=[("target0", (0, 10, 0), "box0", (0, 10, 0), "chase"),
                         ("", (-1.75, 2.25, 0), "spring_box0", (-1.75, 2.25, 0), "hold")])


@sample("Joints", "Top Down Friction", SOURCE, frames=300)
def top_down_friction(s):
    b = Bodies(s.tag, {"gravityscale": 1.0})
    b.stream("walls_x", b.box("walls_x", 10.0, 0.5, 4.0), "i@group_static = 1;", [(0, 0, 0), (0, 20, 0)], cd=(0.55, 0.6, 0.65),
             note="a closed square in xy, open in z: four box hulls on one static body in Box3D")
    b.stream("walls_y", b.box("walls_y", 0.5, 10.0, 4.0), "i@group_static = 1;", [(-10, 10, 0), (10, 10, 0)], cd=(0.55, 0.6, 0.65))
    # Body k of the grid is a capsule when k % 4 is 0, a sphere when 1, a cube otherwise: each stream's bodies, by
    # their number in it, and the grid body that is.
    grid = [("capsules", b.capsule("capsules", 0.25, 0.25), 25, "4 * @ptnum", "p@orient = along_x(p@orient);",
             (0.4, 0.65, 0.9), "b3Capsule { (-0.25, 0, 0), (0.25, 0, 0), 0.25 }: built along y, turned to x"),
            ("spheres", b.sphere("spheres", 0.35), 25, "4 * @ptnum + 1", "", (0.85, 0.45, 0.3), "radius 0.35"),
            ("cubes", b.box("cubes", 0.35, 0.35, 0.35), 50, "4 * (@ptnum / 2) + 2 + @ptnum % 2", "", (0.9, 0.6, 0.2),
             "b3MakeBoxHull( 0.35, 0.35, 0.35 )")]
    for tag, shape, number, body_k, turn, colour, what in grid:
        b.stream(tag, shape, f"""\
// The {tag} of a 10 x 10 grid 1 m apart in the xy plane, row by row from (-5, 15): body k is a capsule when k % 4
// is 0, a sphere when 1, a cube otherwise.
int k = {body_k};
v@P = set(-5.0 + k % 10, 15.0 - k / 10, 0.0);
{turn}
""", number, cd=colour, note=f"{what}, restitution 0.8, gravity scale 0", bounce=0.8, gravityscale=0.0)
    b.explode((0.0, 10.0, 0.0), 10.0, 5.0, 10000.0)
    counts, lines = {}, []
    for k in range(100):
        tag = grid[min(k % 4, 2)][0]
        counts[tag] = counts.get(tag, -1) + 1
        p = (-5.0 + k % 10, 15.0 - k // 10, 0.0)
        lines.append(("", p, f"{tag}{counts[tag]}", p, "friction"))
    # Port notes: the sample's Explode button is pressed before the first frame: the explode wrangle in the bodies
    # object gives each body the push b3World_Explode would. Without it nothing moves.
    return finish(s, b, about="""\
A top-down view (look along -z): 100 capsules, spheres and cubes with no gravity in a closed square. Each is on
a motor joint to the world that slows its movement and spin to zero, like friction against a floor. An explosion
in the middle blows them apart; they bounce off the walls and are slowed to a stop by the motors.""",
                  try_="""\
change the Explosion settings on the geometry object's Sample tab, or lower Max Velocity Force and Max Velocity
Torque in friction_properties (a Box3D Constraint Properties node) so they slide further.""",
                  joints=[node("motor", "friction", collide_connected=1, max_velocity_force=1000.0,
                               max_velocity_torque=1000.0)], lines=lines)


@sample("Joints", "Prismatic", SOURCE, frames=300)
def prismatic(s):
    b = Bodies(s.tag, {"gravityscale": 1.0})
    b.ground(20.0)
    b.stream("box", b.box("box", 0.5, 1.5, 0.25), """\
v@P = {0, 4, 0};
v@v = {10, 0, 0};  // a push along the slider, so it moves (the sample starts at rest)
""", cd=(0.9, 0.6, 0.2), note="no gravity", gravityscale=0.0)
    return finish(s, b, about="""\
A box hangs from a prismatic joint to the world, 5.5 m up, free to slide along x, with no gravity. It starts with a
push along the slider, and the joint's spring pulls it back and forth between its limits.""",
                  try_=TRY_NODE.format(kind='Prismatic',
                                       what='turn on Enable Motor or Enable Limit, or set Target Translation'),
                  joints=[node("prismatic", "slider", constraint_stiffness=120.0, enable_spring=1, stiffness=2.0,
                               damping_ratio=0.7, max_motor_force=20.0, motor_speed=0.0, lower_translation=-1.0,
                               upper_translation=1.0)],
                  lines=[("", (0, 5.5, 0), "box0", (0, 5.5, 0), "slider")])


@sample("Joints", "Spherical", SOURCE, frames=300)
def spherical(s):
    b = Bodies(s.tag, {"gravityscale": 1.0})
    b.ground(20.0)
    b.stream("box", b.box("box", 0.5, 1.5, 0.25), """\
v@P = {0, 4, 0};
v@w = {6, 0, 9};  // a spin, so it moves (the sample starts at rest)
""", cd=(0.9, 0.6, 0.2), note="density 100, no gravity", density=100.0, gravityscale=0.0)
    return finish(s, b, about="""\
A box hangs from a ball joint to the world, with no gravity. It starts with a spin, and the joint's spring pulls it
back towards where it started, so it wobbles and twists about its joint.""",
                  try_=TRY_NODE.format(kind='Spherical',
                                       what='turn on Enable Motor or the cone and twist limits, '
                                            'or set Target Rotation'),
                  joints=[node("spherical", "ball_joint", enable_spring=1, stiffness=2.0, damping_ratio=0.7,
                               cone_angle=30.0, lower_twist_angle=-35.0, upper_twist_angle=35.0,
                               max_motor_torque=20.0)],
                  lines=[("", (0, 5.5, 0), "box0", (0, 5.5, 0), "ball_joint")])


@sample("Joints", "Spherical Motor Frame", SOURCE, frames=480)
def spherical_motor_frame(s):
    b = Bodies(s.tag, {"gravityscale": 1.0})
    b.ground(20.0)
    turn = vec4(Y_TO_X)
    b.stream("base", b.box("base", 1.4, 0.3, 0.3), f"v@P = {{0, 2, 0}};\np@orient = {turn};\ni@group_static = 1;", cd=(0.55, 0.6, 0.65),
             note="the neck, turned so its x is down (kinematic in the sample, its spin speed 0)")
    head = b.compound("head", [("skull", (0.5, 0.5, 0.5), (0, 0, 0)), ("nose", (0.1, 0.1, 0.25), (0, 0, 0.75))])
    b.stream("head", head,
             f"v@P = {{0, 4, 0}};\np@orient = {turn};", cd=(0.9, 0.6, 0.2),
             note="a cube and a nose (b3MakeOffsetBoxHull): two hulls on one body, no gravity", gravityscale=0.0)
    # Port notes: the neck is a static body: the sample's is kinematic, spun by its Base Speed slider (0 at the
    # start). The head's two hulls are named pieces of one packed shape (bullet_georep concave).
    return finish(s, b, about="""\
A head on a ball joint to a neck. A motor turns the head about the z axis of the neck's frame, which points the
way the nose points, so the head spins steadily about its nose.""",
                  try_=TRY_NODE.format(kind='Spherical',
                                       what='change Motor Velocity: another axis, or several at once'),
                  joints=[node("spherical", "neck_joint", enable_motor=1,
                               motor_velocity=(0.0, 0.0, math.degrees(1.0)), max_motor_torque=1000.0)],
                  lines=[("base0", (0, 4, 0), "head0", (0, 4, 0), "neck_joint", Y_TO_X)])


@sample("Joints", "Parallel Spring", SOURCE, frames=300)
def parallel_spring(s):
    b = Bodies(s.tag)
    b.ground(20.0)
    b.stream("walls_x", b.box("walls_x", 20.0, 5.0, 0.1), "i@group_static = 1;", [(0, 4, -20), (0, 4, 20)], cd=(0.55, 0.6, 0.65),
             note="four static walls (in Box3D box hulls on one static body at (0, -1, 0))")
    b.stream("walls_z", b.box("walls_z", 0.1, 5.0, 20.0), "i@group_static = 1;", [(-20, 4, 0), (20, 4, 0)], cd=(0.55, 0.6, 0.65))
    b.stream("box", b.box("box", 0.5, 1.5, 0.25), "v@P = {0, 4, 0};\np@orient = quaternion(0.25 * PI, {1, 0, 0});",
             cd=(0.9, 0.6, 0.2), note="tilted 45 degrees about x")
    return finish(s, b, about="""\
A tilted box on a parallel joint to the world: a spring holds its axis at the angle it started at. It falls to
the ground and lands still tilted, its axis kept parallel as it slides. Walls keep it in.""",
                  try_=TRY_NODE.format(kind='Parallel', what='change Limit Torque')
                       + ' Throw it: set v@v in box_points.',
                  joints=[node("parallel", "keep_tilt", stiffness=10.0, damping_ratio=0.7, max_torque=5000.0,
                               collide_connected=1)],
                  lines=[("", (0, -1, 0), "box0", (0, 4, 0), "keep_tilt", Z_TO_Y)])


@sample("Joints", "Revolute", SOURCE, frames=300)
def revolute(s):
    b = Bodies(s.tag)
    b.ground(20.0)
    b.stream("box", b.box("box", 0.5, 1.5, 0.25), """\
v@P = {0, 4, 0};
v@w = {0, 0, 3};  // a push, so it swings (the sample starts at rest)
""", cd=(0.9, 0.6, 0.2))
    return finish(s, b, about="""\
A box hangs from a hinge (a revolute joint) to the world at its top, turning about z. It starts with a push and
swings back and forth, held in by the joint's spring and limits.""",
                  try_=TRY_NODE.format(kind='Revolute', what='turn on Enable Motor, Enable Spring or Enable Limit')
                       + ' For a harder swing, change w in box_points.',
                  joints=[node("revolute", "hinge", stiffness=2.0, damping_ratio=0.7, limit_spring_torque=1,
                               max_spring_torque=50000.0, max_motor_torque=5000.0, motor_speed=0.0,
                               lower_angle=-35.0, upper_angle=35.0)],
                  lines=[("", (0, 5.5, 0), "box0", (0, 5.5, 0), "hinge")])


@sample("Joints", "Weld", SOURCE, frames=300)
def weld(s):
    b = Bodies(s.tag, {"gravityscale": 1.0})
    b.ground(20.0)
    b.stream("box", b.box("box", 0.5, 1.5, 0.25), """\
v@P = {0, 4, 0};
v@w = {10, 0, 0};  // a kick, so it wobbles (the sample starts at rest)
""", cd=(0.9, 0.6, 0.2), note="no gravity", gravityscale=0.0)
    return finish(s, b, about="""\
A box welded to the world at its top, with no gravity: rigid in position, with a spring in its rotation. It starts
with a kick and wobbles back and forth about the weld.""",
                  try_=TRY_NODE.format(kind='Weld', what='turn on Enable Linear Spring, or change the angular spring')
                       + ' For a harder kick, change w in box_points.',
                  joints=[node("weld", "weld", constraint_stiffness=240.0, enable_angular_spring=1,
                               angular_stiffness=2.0, angular_damping_ratio=0.7)],
                  lines=[("", (0, 5.5, 0), "box0", (0, 5.5, 0), "weld")])


@sample("Joints", "Wheel", SOURCE, frames=240)
def wheel(s):
    b = Bodies(s.tag)
    b.ground(20.0)
    b.stream("wheel", b.cylinder("wheel", 0.25, 0.4, 0.0, 12), f"v@P = {{0, 2, 0}};\np@orient = {vec4(Y_TO_Z)};",
             cd=(0.3, 0.3, 0.32), note="b3CreateCylinder( 0.25, 0.4, 0, 12 ), its axis turned to z")
    # Port notes: the joint's frames are one orientation on both ends; Box3D's differ by a turn about the spin axis,
    # which is free.
    return finish(s, b, about="""\
A wheel on a wheel joint to the world: its suspension runs up and down and it spins about z. The suspension
spring, limit, spin motor and steering all start off, so the wheel slides down its free suspension onto the
ground.""",
                  try_=TRY_NODE.format(kind='Wheel',
                                       what='turn on Enable Suspension Spring, Enable Spin Motor or Enable Steering'),
                  joints=[node("wheel", "wheel_joint", collide_connected=1, enable_suspension_spring=0,
                               suspension_stiffness=2.0, suspension_damping_ratio=0.7, lower_suspension_limit=-1.0,
                               upper_suspension_limit=1.0, max_spin_torque=20.0, spin_speed=0.0,
                               steering_stiffness=1.0, steering_damping_ratio=0.7, max_steering_torque=20.0,
                               lower_steering_limit=-45.0, upper_steering_limit=45.0)],
                  lines=[("", (0, 2, 0), "wheel0", (0, 2, 0), "wheel_joint", X_TO_Y)])


@sample("Joints", "Ball and Chain", SOURCE, frames=480)
def ball_and_chain(s):
    links, extent, radius = 32, 0.5, 2.0
    b = Bodies(s.tag)
    b.stream("links", b.capsule("links", extent, 0.125), f"""\
// {links} capsule links along x from the world anchor at the origin.
v@P = set({num(extent)} * (1 + 2 * @ptnum), 0, 0);
p@orient = along_x(p@orient);
""", links, cd=(0.6, 0.62, 0.66), note="b3Capsule { (-0.5, 0, 0), (0.5, 0, 0), 0.125 }: built along y, turned to x")
    ball_x = (1.0 + 2.0 * links) * extent + radius - extent
    b.stream("ball", b.sphere("ball", radius), f"v@P = {{{num(ball_x)}, 0, 0}};", cd=(0.85, 0.45, 0.3))
    lines = [("" if i == 0 else f"links{i - 1}", (2 * extent * i, 0, 0), f"links{i}", (2 * extent * i, 0, 0),
              "chain") for i in range(links)]
    lines.append((f"links{links - 1}", (2 * extent * links, 0, 0), "ball0", (2 * extent * links, 0, 0), "chain"))
    return finish(s, b, about=f"""\
A chain of {links} capsule links held at one end by the world, with a heavy ball on the other end, started
straight out along x. A little friction in the joints damps the swing.""",
                  try_=TRY_NODE.format(kind='Spherical', what='raise or lower Max Motor Torque (0 is a free chain)'),
                  joints=[node("spherical", "chain", enable_motor=1, max_motor_torque=10.0)], lines=lines)


@sample("Joints", "Bridge", SOURCE, frames=480)
def bridge(s):
    count, a = 150, 0.125
    xbase = -160.0 * a
    b = Bodies(s.tag, {"lineardamping": 0.0, "angulardamping": 0.0})
    b.ground(60.0)
    b.stream("planks", b.box("planks", a, 0.125, 0.5), f"""\
// {count} planks 0.25 wide, 20 m up, edge to edge along x.
v@P = set({num(xbase)} + {num(a)} * (1 + 2 * @ptnum), 20, 0);
""", count, cd=(0.65, 0.5, 0.35), density=20.0, lineardamping=0.1, angulardamping=0.1)
    # A ball joint between each pair of planks at its edge, and one from the last plank to the world: each plank's own
    # point moved to its left edge (the world for the first plank's), and the last plank's to its right edge. The
    # joints are made along the deck's middle, then copied onto a point at each side.
    planks = b.stream_points["planks"]
    between = b.joint_points("deck", planks, f"""// The joint at this plank's left edge, to the plank before it (the world for the first).
s@name_a = @ptnum == 0 ? "" : sprintf("planks%d", @ptnum - 1);
@P.x -= {num(a)};
""")
    ends = b.joint_points("deck_end", planks, f"""// The joint at the last plank's right edge, to the world.
s@name_a = s@name;
s@name = "";
@P.x += {num(a)};
if (@ptnum != npoints(0) - 1) i@group_other = 1;
""", drop="other")
    along = create(b.geo, "merge", "deck_joint_points")
    along.setInput(0, between)
    along.setInput(1, ends)
    sides = create(b.geo, "add", "deck_sides")  # a point at each side of the deck
    set_parm(sides, "points", 2)
    set_parm(sides, "pt0z", -0.5)
    set_parm(sides, "pt1z", 0.5)
    both = create(b.geo, "copytopoints", "deck_sides_joint_points")
    both.setInput(0, along)
    both.setInput(1, sides)
    set_parm(both, ["pack", "packgeo"], 0)
    return finish(s, b, about=f"""\
A rope bridge of {count} planks, each joined to the next by two ball joints (one at each side), with the ends
held by the world. Springs keep the planks level with each other and the joints are very stiff, so the bridge
sags little.""",
                  try_=TRY_NODE.format(kind='Spherical', what='turn the spring off, or lower Constraint Stiffness'),
                  joints=[node("spherical", "deck_joints", constraint_stiffness=1000.0, enable_spring=1,
                               stiffness=2.0, damping_ratio=1.0)],
                  network=b.joint_lines("deck", both, "deck_joints"))


@sample("Joints", "Fold Out", SOURCE, frames=480)
def fold_out(s):
    half, spacing = 2.0, 1.0
    b = Bodies(s.tag)
    b.ground(20.0)
    b.stream("boards", b.box("boards", half, 0.1, 0.25), f"""\
// Six boards 4 m long, stacked {num(spacing)} apart, each hinged to the one below at alternate ends.
v@P = set(0, {num(0.5 * spacing)} + @ptnum * {num(spacing)}, 0);
""", 6, cd=(0.65, 0.5, 0.35), density=2000.0)
    lines = []
    for i in range(6):
        x = half if i & 1 else -half
        p = (x, 0.5 * spacing + i * spacing - 0.5 * spacing, 0.0)
        lines.append(("" if i == 0 else f"boards{i - 1}", p, f"boards{i}", p, "hinges", Z_TO_Y))
    return finish(s, b, about="""\
Six boards stacked in the air, each hinged to the one below at alternate ends. The hinges are upright, so
gravity cannot turn them. Their motors turn every hinge slowly, so the boards fold out like a fan.""",
                  try_=TRY_NODE.format(kind='Revolute', what='set Motor Speed to 0 to hold the boards still'),
                  joints=[node("revolute", "hinges", constraint_stiffness=240.0, enable_motor=1,
                               max_motor_torque=1000.0, motor_speed=30.0)], lines=lines)


@sample("Joints", "Door", SOURCE, frames=300)
def door(s):
    half, density, magnitude = (0.75, 1.5, 0.1), 1000.0, 50000.0
    v, w = box_impulse(half, density, (0.0, 0.0, -magnitude), (0.75, 0.0, 0.0))
    b = Bodies(s.tag, {"gravityscale": 1.0})
    b.ground(20.0, named=True)  # the hinges name it: a joint's two bodies do not collide
    b.stream("door", b.box("door", *half), f"""\
// The door: 1.5 x 3 x 0.2 m, 900 kg, its bottom edge on the ground. It starts with the velocity the sample's Impulse
// button gives it: {num(magnitude)} N s along -z at the middle of its free edge (b3Body_ApplyLinearImpulse).
v@P = {{0, 1.5, 0}};
v@v = {vec(v)};
v@w = {vec(w)};
""", cd=(0.6, 0.45, 0.3), note="density 1000, gravity scale 2", density=density, gravityscale=2.0)
    hinge = node("revolute", "hinges", constraint_stiffness=120.0, constraint_damping_ratio=0.0, enable_limit=1,
                 lower_angle=-90.0, upper_angle=90.0, enable_spring=1, stiffness=1.0, damping_ratio=0.5,
                 max_motor_torque=100.0, motor_speed=0.0)
    lines = [("ground0", (-0.75, y, 0), "door0", (-0.75, y, 0), "hinges", Z_TO_Y) for y in (0.0, 3.0)]
    # Port notes: the Impulse button is the door's starting v and w (box_impulse); the hinges join the door to the
    # ground body as in the sample, so its bottom edge does not rub on the ground. The translation error readout is
    # not drawn.
    return finish(s, b, about="""\
A heavy door hangs on two hinges along its left edge, with a spring that swings it shut and a limit of 90
degrees either way. It is hit at its free edge, which slams it against the limit. The stiff hinges keep the door
on them.""",
                  try_=TRY_NODE.format(kind='Revolute',
                                       what='change Constraint Stiffness or Constraint Damping Ratio, '
                                            'or turn off Enable Limit')
                       + ' For one hinge only, delete the top line in the constraint_lines wrangle. For a harder blow, scale v@v and v@w '
                         'in door_points.',
                  joints=[hinge], lines=lines)


@sample("Joints", "Motion Lock Joint", SOURCE, frames=300)
def motion_lock_joint(s):
    presets = [("point_point", 1, 1, 1, 0), ("point_line_x", 0, 1, 1, 0), ("point_plane_xz", 0, 1, 0, 0),
               ("planar_xy", 0, 0, 1, 1)]
    b = Bodies(s.tag, {"enablesleep": 1, "computemass": 1, "mass": 0.0})
    b.ground(20.0)
    b.stream("boxes", b.box("boxes", 1.0, 0.5, 0.25), """\
// Four boxes 4 m up, each held by a different motion lock to the world at its centre.
v@P = set(-9.0 + 6.0 * @ptnum, 4, 0);
""", 4, cd=(0.9, 0.6, 0.2), enablesleep=0)
    b.stream("platform", b.box("platform", 2.0, 0.05, 0.5), "v@P = {0, 8, 6};", cd=(0.55, 0.6, 0.65),
             note="mass 1 (b3Body_SetMassData; the inertia scaled with it)", enablesleep=0, computemass=0, mass=1.0)
    b.stream("ball", b.sphere("ball", 0.5), "v@P = {0, 9, 6};", cd=(0.85, 0.45, 0.3),
             note="mass 10", enablesleep=0, computemass=0, mass=10.0)
    joints = [node("motionlock", name, collide_connected=1, lock_x=x, lock_y=y, lock_z=z, lock_angular_xy=r)
              for name, x, y, z, r in presets]
    joints.append(node("motionlock", "spin_z", lock_x=1, lock_y=1, lock_z=1, lock_angular_xy=1))
    lines = [("", (-9.0 + 6.0 * i, 4, 0), f"boxes{i}", (-9.0 + 6.0 * i, 4, 0), presets[i][0]) for i in range(4)]
    lines.append(("", (0, 8, 6), "platform0", (0, 8, 6), "spin_z"))
    # Port notes: the sample's L key pushes the four boxes (impulse (5, 5, 5), angular (2, 2, 2)); Try gives them that
    # as a starting v and w.
    return finish(s, b, about="""\
Motion locks, each holding a box to the world in its own way, left to right: at a point (it can only turn), on a
line along x (it slides along x), on a plane (it can move across it) and planar (it moves in a plane and turns
only about z). A thin platform behind them can only spin about z, and a 10 kg ball drops onto it.""",
                  try_="""\
push the boxes: set v to {5, 5, 5} and w to {2, 2, 2} in boxes_points. Or drop the ball off centre.""",
                  joints=joints, lines=lines)


# LOCKED_JOINTS_PORTED: the sample's lock checkboxes are the locks' lock_x, lock_y and lock_z (primitive attributes a
# Box3D Constraint Properties node writes), its Rotation menu at free. Spin z is lock_angular_xy on those lines; spin x or y needs the lock lines' orient turned so their z is along
# that axis (as Thin Wall Push Out's), and fixed is fixedrotation 1 in boxes_points (see Fixed Rotation). The force
# and torque thresholds the sample sets are not read by it, so Breakable stays off. The L key's impulse: Try.


@sample("Joints", "Locked Joints", SOURCE, frames=300)
def locked_joints(s):
    kinds = ["distance", "motor", "prismatic", "revolute", "weld", "wheel"]
    xs = [-12.5 + 5.0 * i for i in range(len(kinds))]
    b = Bodies(s.tag, {"angulardamping": 0.0, "enablesleep": 1})
    b.ground(20.0)
    b.stream("boxes", b.box("boxes", 1.0, 1.0, 0.5), f"""\
// Six boxes 10 m up, 5 m apart along x, one per joint type: {", ".join(kinds)}.
v@P = set(-12.5 + 5.0 * @ptnum, 10, 0);
v@w = {{1, 0.5, 1.5}};  // a spin, so they move (the sample starts them at rest)
""", len(kinds), cd=(0.9, 0.6, 0.2), note="density 1, angular damping 0.5, never sleeping", density=1.0, angulardamping=0.5,
             enablesleep=0)
    joints = [node("distance", "distance", collide_connected=1),
              node("motor", "motor", collide_connected=1, max_spring_force=1000.0, max_spring_torque=20.0),
              node("prismatic", "prismatic", collide_connected=1),
              node("revolute", "revolute", collide_connected=1),
              node("weld", "weld", collide_connected=1, enable_angular_spring=1, angular_stiffness=2.0,
                   angular_damping_ratio=0.5),
              node("wheel", "wheel", collide_connected=1, enable_suspension_spring=1, suspension_stiffness=1.0,
                   suspension_damping_ratio=0.7, enable_suspension_limit=1, lower_suspension_limit=-1.0,
                   upper_suspension_limit=1.0, enable_spin_motor=1, max_spin_torque=10.0,
                   spin_speed=math.degrees(1.0)),
              node("motionlock", "locks", collide_connected=1, lock_x=1, lock_y=1, lock_z=1, lock_angular_xy=0)]
    # The distance joint hangs the box 2 m below a world anchor above its top face; the motor joint's frames are at
    # its centre; the others are at the middle of its left face (x - 1), their frames the world axes.
    lines = [("", (xs[0], 13.0, 0.0), "boxes0", (xs[0], 11.0, 0.0), "distance"),
             ("", (xs[1], 10.0, 0.0), "boxes1", (xs[1], 10.0, 0.0), "motor")]
    lines += [("", (xs[i] - 1.0, 10.0, 0.0), f"boxes{i}", (xs[i] - 1.0, 10.0, 0.0), kinds[i]) for i in range(2, 6)]
    lines += motion_locks([(f"boxes{i}", (xs[i], 10.0, 0.0)) for i in range(6)], "locks")
    # Port notes: (see LOCKED_JOINTS_PORTED)
    return finish(s, b, about="""\
Boxes held in the air by joints, each also held at its centre by a motion lock that stops it moving but lets it
turn, so they stay where they are, turning in place. With Lock Y set to 0 in locks_properties, each box drops as far as its own joint
lets it: the motor box falls to the ground, the wheel box sags and tilts, the revolute and weld boxes dip a
little, and the distance and prismatic boxes hold.""",
                  try_="set Lock Y to 0 in locks_properties (a Box3D Constraint Properties node): the boxes drop as far as their joints let them.",
                  joints=joints, lines=lines)


# DRIVING_PORTED: the sample drives by keyboard (W / S throttle, A / D steering, in its third-person view); here the
# keys are keyframes on the wheel joints' Box3D Constraint Properties nodes (the lines carry the settings, read
# again every step), held until the next as a key is: the rear wheels' spin_speed is -30 rad/s
# (W, the sample's Speed slider of 30) from frame 60 to 420, and the front wheels' target_steering_angle -45 degrees
# (D) from frame 180 to 252. Without the keys, as the sample starts, the
# car stands still. The wave height field is a HeightField SOP on a Static Object (collider0). The speed and joint
# readouts are not drawn. The chassis follows Box3D's path to within 4 cm over the 47 m it drives.

# Driving's front and rear wheel joints: b3WheelJointDef as the sample fills it (the slider defaults).
DRIVING_WHEEL = dict(enable_suspension_spring=1, suspension_stiffness=4.0, suspension_damping_ratio=0.7,
                     enable_suspension_limit=1, lower_suspension_limit=-0.2, upper_suspension_limit=0.2,
                     max_spin_torque=5.0, spin_speed=0.0, steering_stiffness=10.0, steering_damping_ratio=0.7,
                     max_steering_torque=5.0, target_steering_angle=0.0, enable_steering_limit=1,
                     lower_steering_limit=-45.0, upper_steering_limit=45.0)


@sample("Joints", "Driving", SOURCE, frames=540)
def driving(s):
    # b3CreateWave( 50, 50, (4, 2, 4), 0.02, 0.04 ) on a static body at (-20, 0, -20): heights sin(2 pi 0.02 row)
    # times sin(2 pi 0.04 column), at b3ComputeCosSin, times 2; rows run along z, columns along x.
    field = height_field(s.tag, 50, 50, (4.0, 2.0, 4.0), origin=(-20.0, 0.0, -20.0), heights=VEX_FUNCTIONS + """\
int column = int(rint((@P.x + 20.0) / 4.0));
int row = int(rint((@P.z + 20.0) / 4.0));
@height = sin(2.0 * PI * 0.02 * row) * sin(2.0 * PI * 0.04 * column);
""")
    b = Bodies(s.tag, {"fastrotation": 0})
    b.stream("chassis", b.box("chassis", 2.0, 0.5, 1.0), "v@P = {0, 2.5, 0};", cd=(0.85, 0.3, 0.25),
             note="b3MakeBoxHull( 2, 0.5, 1 ), density 0.5", density=0.5)
    wheel_vex = f"""\
// The four wheels, their axles along z (the body's y turned to z): front left, front right, rear left, rear right.
// Every wheel shape names its bodies wheels0 to wheels3, so the joints find them whichever the Wheels menu picks.
vector at[] = array(set(1.5, 2, 0.8), set(1.5, 2, -0.8), set(-1.5, 2, 0.8), set(-1.5, 2, -0.8));
v@P = at[@ptnum];
p@orient = {vec4(Y_TO_Z)};
s@name = sprintf("wheels%d", @ptnum);
"""
    wheel = dict(cd=(0.2, 0.2, 0.22), merged=False, density=2.0, friction=3.0, fastrotation=1)
    shapes = [("sphere", "Sphere", b.sphere("sphere", 0.4), "a sphere of radius 0.4"),
              ("capsule", "Capsule", b.capsule("capsule", 0.125, 0.4), "b3Capsule { (0, -0.125, 0), (0, 0.125, 0), "
                                                                       "0.4 }"),
              ("cylinder", "Cylinder", b.cylinder("cylinder", 0.375, 0.4, -0.1875, 16),
               "b3CreateCylinder( 0.375, 0.4, -0.1875, 16 ): the Sides slider at 16")]
    b.choice("wheels", "Wheels", [(token, label, b.stream(token, shape, wheel_vex, 4, note=f"{note}; density 2, "
                                                          "friction 3, fastrotation", **wheel))
                                  for token, label, shape, note in shapes])
    speed = -math.degrees(30.0)  # the rear wheels' Spin Speed while W is held: -Speed rad/s
    front = node("wheel", "front_wheels", enable_spin_motor=0, enable_steering=1, **DRIVING_WHEEL)
    rear = node("wheel", "rear_wheels", enable_spin_motor=1, enable_steering=0, **DRIVING_WHEEL)
    lines = [("chassis0", p, f"wheels{i}", p, "front_wheels" if i < 2 else "rear_wheels", X_TO_Y)
             for i, p in enumerate([(1.5, 2.0, 0.8), (1.5, 2.0, -0.8), (-1.5, 2.0, 0.8), (-1.5, 2.0, -0.8)])]
    lines.append(("", (-20.0, 0.0, -20.0), "chassis0", (0.0, 2.5, 0.0), "upright", Z_TO_Y))
    # Port notes: (see DRIVING_PORTED)
    return finish(s, b, about="""\
A car on a rolling height field: a box chassis on four wheel joints with springs and travel limits. The front
wheels steer, the rear ones are driven by motors, and a soft joint keeps the chassis upright. The car drives off
along x, turns right onto +z, drives on and brakes from frame 420.""",
                  try_="""\
change the keys on the Spin Speed in rear_wheels_properties and the Target Steering Angle in
front_wheels_properties, or pick another
Wheels shape on the geometry object's Sample tab (restart).""",
                  joints=[front, rear, node("parallel", "upright", collide_connected=1, stiffness=0.5,
                                            damping_ratio=1.0)],
                  lines=lines, statics=[field],
                  keys={("rear_wheels", "spin_speed"): [(1, 0.0), (60, speed), (420, 0.0)],
                        ("front_wheels", "target_steering_angle"): [(1, 0.0), (180, -45.0), (252, 0.0)]})


# Gear Lift's stairwell: GearLift::CreateMesh's silhouette, a closed loop in xy extruded from z = -2 to 2.
STAIRWELL = [(-11.3, -0.2167), (9.3375, -0.2167), (9.3375, 7.1917), (8.8083, 7.1917), (8.8083, 0.3125),
             (0.3417, 0.3125), (0.3417, 0.8417), (-0.1875, 0.8417), (-0.1875, 1.3708), (-0.7167, 1.3708),
             (-0.7167, 1.9), (-1.2458, 1.9), (-1.2458, 2.4292), (-1.775, 2.4292), (-1.775, 2.9583),
             (-2.3042, 2.9583), (-2.3042, 3.4875), (-2.8333, 3.4875), (-2.8333, 4.0167), (-3.3625, 4.0167),
             (-3.3625, 4.5458), (-3.8917, 4.5458), (-3.8917, 5.075), (-4.4208, 5.075), (-4.4208, 5.6042),
             (-4.95, 5.6042), (-4.95, 6.1333), (-5.4792, 6.1333), (-5.4792, 6.6625), (-6.0083, 6.6625),
             (-6.0083, 7.1917), (-11.3, 7.1917)]
GEAR = dict(radius=1.0, half_depth=0.125, z=1.5, axle_radius=0.2, tooth_half_width=0.11, tooth_half_height=0.09,
            tooth_radius=0.03, sides=24, axle_sides=12)
GEAR_LINKS, LINK_HALF, DOOR_HALF_HEIGHT = 40, 0.07, 1.5


def _gear_shape(b, tag, tooth_centre_radius):
    """GearLift::BuildGearBody's shapes in the body's frame, as named pieces of one packed shape (concave): a disk at
    each depth and the axle between them (Tube SOPs), and a ring of 16 tapered teeth at each depth (one tooth, a Box
    SOP narrowed at its tip, copied onto a ring of points)."""
    g = GEAR
    z, hd = g["z"], g["half_depth"]
    pieces = create(b.geo, "merge", f"{tag}_pieces")

    def tube(name, radius, z0, z1, sides):
        """MakeZCylinder( radius, zMin, zMax, sides ): a capped Tube SOP along z, named as one piece."""
        cylinder = create(b.geo, "tube", f"{tag}_{name}_tube")
        set_menu_token(cylinder, "type", "poly")
        set_menu_token(cylinder, "orient", "z")
        set_parm(cylinder, "rad", (radius, radius))
        set_parm(cylinder, "height", z1 - z0)
        set_parm(cylinder, "rows", 2)
        set_parm(cylinder, "cols", sides)
        set_parm(cylinder, "cap", 1)
        set_parm(cylinder, "t", (0.0, 0.0, 0.5 * (z0 + z1)))
        piece = create(b.geo, "name", f"{tag}_{name}")
        piece.setInput(0, cylinder)
        set_parm(piece, "name1", name)
        pieces.setInput(len(pieces.inputs()), piece)

    tube("disk_near", g["radius"], -z - hd, -z + hd, g["sides"])
    tube("disk_far", g["radius"], z - hd, z + hd, g["sides"])
    tube("axle", g["axle_radius"], -z, z, g["axle_sides"])
    # AddTeeth( centerRadius, zCenter ): a tooth 2 x tooth_half_width deep radially, its base 2 x tooth_half_height wide
    # and its tip 2 x (tooth_half_height - tooth_radius): a box whose far end is narrowed.
    hx, base, tip = g["tooth_half_width"], g["tooth_half_height"], g["tooth_half_height"] - g["tooth_radius"]
    tooth = create(b.geo, "box", f"{tag}_tooth_box")
    set_parm(tooth, "size", (2.0 * hx, 2.0 * base, 2.0 * hd))
    taper = create(b.geo, "attribwrangle", f"{tag}_tooth")
    taper.setInput(0, tooth)
    set_parm(taper, "class", 2)  # points
    set_parm(taper, "snippet", f"// The tooth's tip (its +x end) is narrower than its base.\nif (@P.x > 0) @P.y *= {num(tip / base)};")
    ring = make_points(b.geo, f"{tag}_teeth", [(32, f"""\
// 16 teeth at each depth, turned i / 16 of a turn about z: the first 16 at z = -{num(z)} (near), the rest at z = {num(z)}.
int side = @ptnum / 16;
int i = @ptnum % 16;
float angle = i * 2.0 * PI / 16.0;
v@P = set({num(tooth_centre_radius)} * cos(angle), {num(tooth_centre_radius)} * sin(angle), side ? {num(z)} : -{num(z)});
p@orient = quaternion(angle, {{0, 0, 1}});
s@name = sprintf("tooth_%s%d", side ? "far" : "near", i);
""")], lambda offset, number: "")
    pieces.setInput(len(pieces.inputs()), copied_pieces(b, f"{tag}_teeth", taper, ring))
    named = create(b.geo, "attribwrangle", f"{tag}_parts")
    named.setInput(0, pieces)
    set_parm(named, "class", 1)  # primitives
    set_parm(named, "snippet", "f@densityscale = 1.0;")
    return named, "concave"


# GEAR_LIFT_PORTED: the stairwell's mesh (the silhouette extruded, its caps the triangles earcut makes in the sample)
# and its back wall are two static bodies where Box3D puts both shapes on one; the gears' disks, axle and 32 teeth are
# named pieces of one packed shape. The sample's Motor checkbox and Max Torque and Speed sliders are the driver_shaft
# lines' enable_motor, max_motor_torque and motor_speed. The gears turn as Box3D's do to 0.1 degrees, and the gate
# follows Box3D's to within 15 cm (both stop it 6.5 m up). The rocks start where Box3D's do and part ways as they
# tumble: by frame 900, 14 have rolled past the gate in Box3D, 22 here.


@sample("Joints", "Gear Lift", SOURCE, frames=900)
def gear_lift(s):
    g = GEAR
    b = Bodies(s.tag)
    b.ground(20.0)
    loop = ", ".join(f"{{{num(x)}, {num(y)}, 0}}" for x, y in STAIRWELL)
    # GearLift::CreateMesh: the silhouette of a stairwell, a closed loop in xy, extruded from z = -2 to 2, its solid
    # inside the loop: an Add SOP's closed polygon at z = 2 (its normal points to -z), PolyExtrude 4 m along it (front,
    # back and sides) and Divide into triangles.
    loop = create(b.geo, "add", "stairwell_loop")
    set_parm(loop, "points", len(STAIRWELL))
    for k, (x, y) in enumerate(STAIRWELL):
        for axis, value in zip("xyz", (x, y, 2.0)):
            set_parm(loop, f"pt{k}{axis}", float(value))
    set_parm(loop, "prim0", " ".join(str(k) for k in range(len(STAIRWELL))))  # one polygon through every point
    set_parm(loop, "closed0", 1)
    extrude = create(b.geo, "polyextrude", "stairwell_extrude")
    extrude.setInput(0, loop)
    set_parm(extrude, "dist", 4.0)
    for side in ("front", "back", "side"):
        set_parm(extrude, f"output{side}", 1)
    triangles = create(b.geo, "divide", "stairwell_triangles")
    triangles.setInput(0, extrude)
    set_parm(triangles, "removesh", 0)
    set_parm(triangles, "convex", 1)
    set_parm(triangles, "numsides", 3)
    b.mesh("stairwell", [b._mesh_piece("stairwell", triangles, "the stairwell: a static triangle mesh "
                                       "(b3CreateMeshShape on a static body at the origin)")], cd=(0.56, 0.74, 0.56))
    xs, ys = [x for x, _ in STAIRWELL], [y for _, y in STAIRWELL]
    half = (0.5 * (max(xs) - min(xs)), 0.5 * (max(ys) - min(ys)), 0.05)
    centre = (0.5 * (max(xs) + min(xs)), 0.5 * (max(ys) + min(ys)), -2.05)
    b.stream("back_wall", b.box("back_wall", *half), f"v@P = {vec(centre)};\ni@group_static = 1;", cd=(0.56, 0.74, 0.56),
             note="the back wall: a 0.1 m box behind the far side of the stairwell over its whole extent (in Box3D an "
                  "offset box hull on the stairwell's body)")
    driver_at, follower_at = (-4.25, 9.75, 0.0), (-2.25, 10.75, 0.0)
    gears = [("driver", driver_at, g["radius"] + g["tooth_half_height"], "driven by its motor"),
             ("follower", follower_at, g["radius"] + g["tooth_half_width"], "turned by the driver")]
    for tag, at, tooth, what in gears:
        b.stream(tag, _gear_shape(b, tag, tooth), f"v@P = {vec(at)};", cd=(0.55, 0.27, 0.07),
                 note=f"the {tag} gear, {what}: a disk and 16 teeth at z = -1.5 and 1.5 and an axle between them, "
                      "friction 0.1", friction=0.1)
    attach = (follower_at[0] + g["radius"] + 2.0 * g["tooth_half_width"] + g["tooth_radius"], follower_at[1])
    door_at = (attach[0], attach[1] - (2.0 * GEAR_LINKS * LINK_HALF + DOOR_HALF_HEIGHT), 0.0)
    b.stream("links", b.capsule("links", LINK_HALF, 0.05), f"""\
// Two chains of {GEAR_LINKS} capsule links hanging from the follower's rim at x = {num(attach[0])}, one at each gear's
// depth (links0 to links{GEAR_LINKS - 1} at z = -1.5, then z = 1.5), the first link's top at y = {num(attach[1])}.
float depths[] = array(-{num(g["z"])}, {num(g["z"])});
int i = @ptnum % {GEAR_LINKS};
v@P = set({num(attach[0])}, {num(attach[1] - LINK_HALF)} - {num(2.0 * LINK_HALF)} * i, depths[@ptnum / {GEAR_LINKS}]);
""", 2 * GEAR_LINKS, cd=(0.69, 0.77, 0.87), note="b3Capsule { (0, -0.07, 0), (0, 0.07, 0), 0.05 }")
    b.stream("door", b.box("door", 0.05, DOOR_HALF_HEIGHT, 1.95), f"v@P = {vec(door_at)};",
             cd=(0.0, 0.55, 0.55), note="the gate: b3MakeBoxHull( 0.05, 1.5, 1.95 ), half the default density, "
                                        "friction 0.1", density=500.0, friction=0.1)
    b.stream("rocks", b.hull("rocks", rock_points(0.3), "b3CreateRock( 0.3 )"), """\
// CreateDebris: 120 rocks behind the gate on the stairs, 12 columns 0.3 m apart from x = -5, each 10 rocks 0.2 m apart
// up from 6.5 - 0.25 i, each with a random z, rotation and colour (rand() of the rock's number).
vector colours[] = array({0.502, 0.502, 0.502}, {0.863, 0.863, 0.863}, {0.827, 0.827, 0.827}, {0.467, 0.533, 0.6},
                         {0.663, 0.663, 0.663});
int n = @ptnum;
int i = n / 10;
int j = n % 10;  // the column, and the rock in it
float z = fit01(rand(n), -1.65, 0.35);
vector u = rand(n + 0.3);
v@P = set(-5.0 + 0.3 * i, 6.5 - 0.25 * i + 0.2 * j, z);
p@orient = sample_orientation_uniform(u);
v@Cd = colours[int(rand(n + 0.6) * 5)];
""", 120, cd=(0.5, 0.5, 0.5), note="rolling resistance 0.3", rollingresistance=0.3)
    turn45 = (0.0, 0.0, math.sin(0.125 * math.pi), math.cos(0.125 * math.pi))  # 45 degrees about z: the follower shaft's frame
    lines = [("", driver_at, "driver0", driver_at, "driver_shaft"),
             ("", follower_at, "follower0", follower_at, "follower_shaft", turn45, (0.0, 0.0, 0.0, 1.0))]
    for k, z in enumerate((-g["z"], g["z"])):
        for i in range(GEAR_LINKS):
            pivot = (attach[0], attach[1] - 2.0 * LINK_HALF * i, z)
            above = "follower0" if i == 0 else f"links{k * GEAR_LINKS + i - 1}"
            lines.append((above, pivot, f"links{k * GEAR_LINKS + i}", pivot, "chain_links"))
        pivot = (door_at[0], door_at[1] + DOOR_HALF_HEIGHT, z)
        lines.append((f"links{k * GEAR_LINKS + GEAR_LINKS - 1}", pivot, "door0", pivot, "door_hinges"))
    lines.append(("", door_at, "door0", door_at, "gate_slide", X_TO_Y))
    # Port notes: (see GEAR_LIFT_PORTED)
    return finish(s, b, about="""\
A gear train lifting a gate. The driver gear's motor turns it slowly. Its teeth turn the follower the other way,
and the follower winds up two chains hanging from its rim, which lift the gate. A limit on the follower stops
the train after about 12 s, with the gate 3 m up. 120 rocks dropped on the stairs behind the gate settle on the
steps; as it rises a few roll on under it into the basin.""",
                  try_=TRY_NODE.format(kind='driver_shaft Revolute',
                                       what='change Motor Speed (a positive speed lowers a raised gate) or Max Motor Torque, '
                                            'or turn off Enable Motor'),
                  joints=[node("revolute", "driver_shaft", enable_motor=1, max_motor_torque=30000.0,
                               motor_speed=math.degrees(-0.3)),
                          node("revolute", "follower_shaft", enable_motor=1, max_motor_torque=0.5, enable_limit=1,
                               lower_angle=-54.0, upper_angle=144.0),
                          node("revolute", "chain_links", enable_motor=1, max_motor_torque=0.05),
                          node("revolute", "door_hinges", enable_motor=1, max_motor_torque=50.0),
                          node("prismatic", "gate_slide", collide_connected=1, enable_motor=1,
                               max_motor_force=200.0)],
                  lines=lines)


def vec4(q):
    return "{" + ", ".join(num(c) for c in q) + "}"
