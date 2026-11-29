"""Box3D's Shapes samples (samples/sample_shapes.cpp)."""

import math

import hou

from .common import VEX_FUNCTIONS, Bodies, cos_sin, finish, num, sample, wind_step

SOURCE = "sample_shapes.cpp"


@sample("Shapes", "Inclined Plane", SOURCE, frames=480)
def inclined_plane(s):
    b = Bodies(s.tag)
    b.ground(50.0)
    b.stream("plane", b.box("plane", 16.0, 0.5, 10.0), "static_body({0, 7.5, -5}, axis_angle({1, 0, 0}, radians(40.0)));",
             cd=(0.55, 0.6, 0.65), note="a static slope tilted 40 degrees, friction 1", friction=1.0)
    b.stream("boxes", b.box("boxes", 1.0, 1.0, 1.0), """\
// Five boxes on the slope, their friction rising: 0.04, 0.16, 0.36, 0.64, 1.0.
for (int index = 0; index < 5; ++index) {
    int pt = body(set(-10.0 + 5.0 * index, 14.25, -10.6), axis_angle({1, 0, 0}, radians(40.0)));
    setpointattrib(0, "friction", pt, (index + 1) * (index + 1) * 0.04);
    setpointattrib(0, "Cd", pt, hsvtorgb(set(index / 5.0, 0.6, 0.95)));
}
""")
    return finish(s, b, about="""\
Five boxes on a 40 degree slope of friction 1, their own friction 0.04 to 1. Friction is mixed as the
geometric mean (0.2, 0.4, 0.6, 0.8, 1): below tan(40) = 0.84 a box slides, so only the last one holds.""",
                  ported="""\
the rotations are Box3D's own (b3MakeQuatFromAxisAngle approximates: its 40 degrees is 40.149), so
the boxes start 4.9 cm above the slope as in Box3D. With an exact 40 they start 7.1 cm up, land
harder, and the last box tumbles.""")


@sample("Shapes", "Rolling Resistance", SOURCE, frames=600)
def rolling_resistance(s):
    b = Bodies(s.tag)
    b.ground(80.0)
    b.stream("plane", b.box("plane", 32.0, 0.5, 15.0), "static_body({0, 2, -20}, axis_angle({1, 0, 0}, radians(10.0)));",
             cd=(0.55, 0.6, 0.65), note="a static slope tilted 10 degrees")
    b.stream("spheres", b.sphere("spheres", 1.0), """\
// Five balls rolling down the slope, rolling resistance 0, 0.05 ... 0.2.
for (int index = 0; index < 5; ++index) {
    int pt = body(set(-25.0 + 5.0 * index, 8.0, -24.0), identity);
    setpointattrib(0, "rollingresistance", pt, 0.05 * index);
}
""", cd=(0.85, 0.45, 0.3))
    b.stream("capsules", b.capsule("capsules", 1.0, 0.5), """\
// Five capsules lying along x, rolling resistance 0, 0.05 ... 0.2.
for (int index = 0; index < 5; ++index) {
    int pt = body(set(2.0 + 5.0 * index, 8.0, -24.0), along_x(identity));
    setpointattrib(0, "rollingresistance", pt, 0.05 * index);
}
""", cd=(0.4, 0.65, 0.9), note="b3Capsule { (-1, 0, 0), (1, 0, 0), 0.5 }: built along y, turned to x")
    return finish(s, b, about="""\
Balls and capsules roll down a gentle slope with rolling resistance rising from 0 (left) to 0.2: the
more resistance, the sooner each stops.""")


@sample("Shapes", "High Resistance", SOURCE, frames=360)
def high_resistance(s):
    b = Bodies(s.tag)
    b.ground(50.0)
    b.stream("capsules", b.capsule("capsules", 1.0, 0.5), """\
// Ten upright capsules tipped 30 degrees, rolling resistance 0, 0.2 ... 1.8.
for (int index = 0; index < 10; ++index) {
    int pt = body(set(-22.0 + 5.0 * index, 1.5, 0.0), axis_angle({0, 0, 1}, radians(30.0)));
    setpointattrib(0, "rollingresistance", pt, 0.2 * index);
}
""", cd=(0.4, 0.65, 0.9), note="b3Capsule { (0, -1, 0), (0, 1, 0), 0.5 }")
    return finish(s, b, about="""\
Ten tilted capsules fall over and roll, with rolling resistance up to 1.8. High values should stop them
without making them jump or stick upright.""")


@sample("Shapes", "Isotropic Friction", SOURCE, frames=300)
def isotropic_friction(s):
    b = Bodies(s.tag)
    b.ground(100.0)
    b.stream("boxes", b.box("boxes", 1.0, 1.0, 1.0), """\
// 32 boxes on a circle of radius 15, each thrown outwards at 25 m/s and turned to face its direction.
for (int index = 0; index < 32; ++index) {
    float alpha = PI / 16.0 * index;
    vector2 cs = cossin(alpha);  // b3ComputeCosSin
    float c = cs[0], sn = cs[1];
    int pt = body(set(15.0 * c, 1.0, 15.0 * sn), axis_angle({0, 1, 0}, -alpha));
    setpointattrib(0, "v", pt, set(25.0 * c, 0.0, 25.0 * sn));
    setpointattrib(0, "Cd", pt, hsvtorgb(set(index / 32.0, 0.6, 0.95)));
}
""")
    return finish(s, b, about="""\
32 boxes slide outwards in every direction at the same speed. Friction does not depend on direction, so
they all stop on one circle.""")


@sample("Shapes", "Slide Twist", SOURCE, frames=360)
def slide_twist(s):
    b = Bodies(s.tag)
    b.ground(50.0)
    b.stream("plane", b.box("plane", 10.0, 0.5, 10.0), "static_body({0, 4, 0}, axis_angle({1, 0, 0}, radians(20.0)));",
             cd=(0.55, 0.6, 0.65), note="a static slope tilted 20 degrees")
    b.stream("box", b.box("box", 1.0, 0.5, 1.0), """\
// A flat box on the slope, spinning about the slope's normal at 25 rad/s.
vector4 q = axis_angle({1, 0, 0}, radians(20.0));
int pt = body({0, 5, 0}, q);
setpointattrib(0, "w", pt, 25.0 * qrotate(q, {0, 1, 0}));
""", cd=(0.9, 0.6, 0.2), friction=0.3)
    return finish(s, b, about="""\
A box dropped spinning fast (25 rad/s about the slope's normal) onto a 20 degree slope. Box3D's own
comment asks what this sample is for; the box spins down and stays about where it lands.""")


STATIC_INVOKE_PORTED = """\
the static sphere is emitted on frame 21 by the Box3D Solver SOP's Emit RBDs. A static shape the
plugin makes during the run finds its contacts at once, as the sample's Invoke: the ball is pushed out
at Box3D's contact push speed (3 m/s) and rests against the post at x = 1, on the same frames as Box3D's
Invoke run. The sample's default, Passive, leaves the ball inside the post, where it falls asleep. The
Invoke / Passive choice and the Create / Destroy buttons are dropped."""


@sample("Shapes", "Static Invoke", SOURCE, frames=240)
def static_invoke(s):
    b = Bodies(s.tag, {"rbdbullet_emit": 0})
    b.ground(20.0)
    b.stream("ball", b.sphere("ball", 0.5), "body({0.25, 1, 0}, identity);", cd=(0.85, 0.45, 0.3),
             note="radius 0.5, rolling resistance 0.2", rollingresistance=0.2)
    b.stream("post", b.sphere("post", 0.5), """\
// The static sphere the sample makes after its 20th step, inside the ball's lower half: only on frame 21, where
// Emit RBDs adds it (rbdbullet_emit 1), and kept from then on.
if (int(@Frame) == 21) static_body({0, 0.5, 0}, identity);
""", cd=(0.55, 0.6, 0.65), note="a static sphere of radius 0.5, made on frame 21", rbdbullet_emit=1)
    return finish(s, b, about="""\
A static body made in the middle of a simulation. A ball drops onto the ground, and after 20 steps a
static sphere appears overlapping it. Box3D does not look for contacts on a new static shape unless its
shape asks it to (invokeContactCreation, the sample's Invoke button): Passive, the default, waits for a
body moving near it to find the pair, and a ball already at rest there is never pushed out.""",
                  ported=STATIC_INVOKE_PORTED,
                  try_="make the post on another frame (the 21 in post_points): earlier, while the ball still "
                       "falls, or later, once it rests.",
                  emit=True)


@sample("Shapes", "Conveyor Belt", SOURCE, frames=360)
def conveyor_belt(s):
    b = Bodies(s.tag, {"tangentvelocity": (0.0, 0.0, 0.0)})
    b.ground(20.0)
    b.stream("belt", b.box("belt", 10.0, 0.25, 2.0), "static_body({-5, 5, 0}, axis_angle({0, 1, 0}, 0.2));",
             cd=(0.3, 0.3, 0.32), note="a static platform whose surface moves at 2 m/s along its own x",
             friction=0.8, tangentvelocity=(2.0, 0.0, 0.0))
    b.stream("boxes", b.box("boxes", 0.5, 0.5, 0.5), """\
for (int i = 0; i < 5; ++i)
    body(set(-10.0 + 2.0 * i, 7.0, 0.0), identity);
""", cd=(0.9, 0.6, 0.2))
    return finish(s, b, about="""\
A conveyor belt: the platform does not move, but its surface does (tangentvelocity (2, 0, 0) in its own
axes, friction 0.8). Boxes dropped on it ride off the end.""",
                  try_="reverse the belt: tangentvelocity -2 in belt_points.")


# The Conveyor Mesh sample's belt triangles: Box3D sets materialIndices by the built mesh's triangle numbers, so these
# are those triangles' centroids in the file's space (data/meshes/conveyor.obj built as its CreateMeshData builds it,
# median split and a 0.002 weld, by a program linked with Box3D), and their material slot.
CONVEYOR_TRIANGLES = [
    ((2.017051, 1.0, -12.886178), 1), ((5.521616, 1.0, -11.656709), 1),
    ((8.084002, 1.0, -11.416421), 2), ((11.413096, 1.0, -12.058487), 2),
    ((12.110044, 1.0, -3.804824), 3), ((14.312653, 1.0, 2.938384), 3),
    ((7.912236, 1.0, 11.516490), 4), ((11.160281, 1.0, 12.329412), 4),
    ((1.682033, 1.0, 12.531090), 5), ((5.267647, 1.0, 11.416127), 5),
    ((0.069409, 1.0, -4.732876), 6), ((-1.999254, 1.0, 2.552658), 6),
]
# m_velocities: each slot's belt direction (the material's tangentVelocity is twice it), slot 0 still.
CONVEYOR_VELOCITIES = [(0.0, 0.0, 0.0), (0.7, 0.0, -0.2), (0.6, 0.0, 0.4), (0.0, 0.0, 1.3), (-0.6, 0.0, 0.4),
                       (-0.75, 0.0, -0.4), (0.0, 0.0, -1.3)]


@sample("Shapes", "Conveyor Mesh", SOURCE, frames=900)
def conveyor_mesh(s):
    b = Bodies(s.tag, {"tangentvelocity": (0.0, 0.0, 0.0)})
    b.ground(20.0)
    centres = ", ".join("{%s, %s, %s}" % c for c, _ in CONVEYOR_TRIANGLES)
    slots = ", ".join(str(k) for _, k in CONVEYOR_TRIANGLES)
    velocities = ", ".join("{%s, %s, %s}" % v for v in CONVEYOR_VELOCITIES)
    b.mesh_file("conveyor", "conveyor.obj", weld=0.002, offset=(0.0, 0.5, 6.0),
                rotation="axis_angle({0, 1, 0}, 0.5 * PI)", friction=0.8, pieces=f"""// Each triangle's material slot (CONVEYOR_TRIANGLES, by centroid): a piece per slot, its belt velocity twice
// m_velocities, turned with the mesh (tangentvelocity is in the body's axes, and the mesh's points are placed
// in the world).
vector centres[] = array({centres});
int slots[] = array({slots});
vector velocities[] = array({velocities});
vector c = {{0, 0, 0}};
int pts[] = primpoints(0, @primnum);
foreach (int pt; pts) c += point(0, "P", pt);
c /= len(pts);
int slot = 0;
foreach (int i; vector t; centres)
    if (distance(t, c) < 0.01) slot = slots[i];
s@name = sprintf("belt%d", slot);
v@tangentvelocity = qrotate(rotation, 2.0 * velocities[slot]);
""")
    b.stream("cylinders", b.cylinder("cylinders", 0.3, 0.15, 0.0, 32), """// Twenty 32-sided cylinders in a row beside the belt's start.
for (int i = 0; i < 20; ++i)
    body(set(-8.5 + 0.9 * i, 1.5, -5.5), identity);
""", cd=(0.9, 0.6, 0.2))
    return finish(s, b, about="""A conveyor loop as one static triangle mesh (conveyor.obj) whose belt triangles carry their own moving
surface: Box3D gives the mesh seven materials and sets a material per triangle. Here each material is a
piece of the mesh (its primitives named belt0 ... belt6) with its own tangentvelocity, all friction 0.8;
the solver turns them back into one mesh with a material per triangle. Cylinders dropped beside it are
carried round where they land on a belt triangle.""",
                  ported="""\
the cylinders' positions match Box3D's (the sample stepped by a program linked with Box3D) to 1 cm
through frame 180, and within 15 cm at frames 600 and 900, after they have ridden the loop.""",
                  try_="change a belt's speed in conveyor_pieces (the velocities array).")


@sample("Shapes", "Wind", SOURCE, frames=600)
def wind(s):
    radius = 0.1
    b = Bodies(s.tag, {"gravityscale": 1.0, "enablesleep": 1, "airdensity": 0.0, "windlift": 0.0,
                       "wind": (0.0, 0.0, 0.0)})
    b.ground(20.0)
    b._sample_parms([hou.IntParmTemplate("count", "Count", 1, default_value=(10,), min=1, max=60,
                                         help="How many links (the sample's Count slider). Restart the simulation "
                                              "after changing it."),
                     hou.FloatParmTemplate("windspeed", "Wind", 1, default_value=(6.0,), min=-50.0, max=50.0,
                                           help="The wind along x (the sample's Wind slider), live.")])
    chain = f"""\
// Count links in a row along x at y = 2, each 2 r long, named link0, link1, ... for the joints.
for (int i = 0; i < chi("../count"); ++i) {{
    int pt = body(set((2.0 * i + 1.0) * {num(radius)}, 2, 0), identity);
    setpointattrib(0, "name", pt, sprintf("link%d", i));
}}
"""
    link = dict(cd=(0.9, 0.6, 0.2), merged=False, density=20.0, gravityscale=0.5, enablesleep=0, airdensity=1.225,
                windlift=0.75)
    shapes = [("circle", "Circle", b.sphere("sphere", radius), f"b3Sphere {{ 0, {num(radius)} }}"),
              ("capsule", "Capsule", b.shifted(b.capsule("capsule", radius, 0.5 * radius), (0.0, 0.0, 0.0),
                                               (0.0, 0.0, 90.0)),
               f"b3Capsule {{ (-{num(radius)}, 0, 0), ({num(radius)}, 0, 0), {num(0.5 * radius)} }}"),
              ("box", "Box", b.box("box", 1.25 * radius, 0.75 * radius, 0.125 * radius),
               f"b3MakeBoxHull( {num(1.25 * radius)}, {num(0.75 * radius)}, {num(0.125 * radius)} )")]
    b.choice("shape", "Shape", [(token, label, b.stream(token, shape, chain, note=f"{note}, density 20; "
                                                        "gravityscale 0.5, no sleeping, Box3D's wind (airdensity "
                                                        "1.225, windlift 0.75)", **link))
                                for token, label, shape, note in shapes], default=2)
    step = wind_step(f'ch("{b.geo.path()}/windspeed")', s.frames, lag=2, about="""\
// Wind's Step(): after each step it sets the wind for the next one: the Wind slider's speed times its direction plus
// a noise. So the step that makes frame F takes the wind of Step() call F - 2, and the first step has none.""")
    joints = f"""\
// A spherical joint from the world to link0's end at (0, 2, 0), then one between each pair of links where they meet.
for (int i = 0; i < chi("{b.geo.path()}/count"); ++i) {{
    vector p = set(2.0 * i * {num(radius)}, 2, 0);
    joint(i == 0 ? "" : sprintf("link%d", i - 1), p, sprintf("link%d", i), p, "links");
}}
"""
    return finish(s, b, about="""\
A chain of ten small plates on spherical joints, held to the world at one end, in a wind along x
(6 m/s) that wanders a little: Box3D's wind with lift (airdensity 1.225, windlift 0.75) on every link,
at half gravity. The chain sags, then the wind lifts it out downwind, where it flutters like a flag.""",
                  ported="""\
the sample's wind noise (its random numbers) is listed in the step script, which writes each link's
wind before the step. The links follow Box3D's (the sample stepped by a program linked with Box3D) to
0.01 mm through frame 600, with each Shape.""",
                  try_="the Shape (Circle, Capsule, Box), Count and Wind on the bodies object's Sample tab; Wind is "
                       "live, Shape and Count need a restart.",
                  joints=[("box3d_sphericalconrel", "links", {"dataname": "links"}, "links")], lines=[joints],
                  step=step)


@sample("Shapes", "Wind Drop", SOURCE, frames=600)
def wind_drop(s):
    b = Bodies(s.tag, {"gravityscale": 1.0, "airdensity": 0.0, "windlift": 0.0})
    b.ground(15.0)
    b.stream("plate", b.box("plate", 0.4, 0.01, 0.4), "body({0, 10, 0}, axis_angle({1, 0, 0}, 0.25));",
             cd=(0.9, 0.6, 0.2), note="b3MakeBoxHull( 0.4, 0.01, 0.4 ), density 2, tipped 0.25 rad about x",
             density=2.0, gravityscale=0.5, airdensity=1.225, windlift=4.0)
    return finish(s, b, about="""\
A thin plate dropped through still air (Box3D's wind with no wind: airdensity 1.225, windlift 4).
The air under it lifts the tilted side, so it glides, flips and flutters down instead of falling
straight. Half gravity (gravityscale 0.5) gives it time.""",
                  ported="""\
the plate's path matches Box3D's (the sample stepped by a program linked with Box3D) through frame 90
and to 3 mm at frame 180. A fluttering plate magnifies small differences, so the two drift
apart after that: 10 cm at frame 240, 0.7 m (mostly sideways) at frame 600.""",
                  try_="windlift 0 on the plate: it falls with drag only. Or the solver's Ambient Wind for a breeze.")


@sample("Shapes", "Wind Flap", SOURCE, frames=600)
def wind_flap(s):
    a = 0.4
    c, sn = cos_sin(0.05)  # b3MakeQuatFromAxisAngle( x, 0.1 ): the wings' tilt in their hulls, as Box3D makes it
    tilt = math.degrees(2.0 * math.atan2(sn, c))
    b = Bodies(s.tag, {"airdensity": 0.0, "windlift": 0.0})
    b.ground(50.0)
    wing = b.shifted((b.box("wing", 2.0 * a, 0.01, a)[0], "convexhull"), (0.0, 0.0, 0.0), (tilt, 0.0, 0.0))
    wind = dict(cd=(0.9, 0.6, 0.2), density=5.0, airdensity=1.225, windlift=2.0)
    note = (f"b3MakeTransformedBoxHull( {num(2.0 * a)}, 0.01, {num(a)} ) turned 0.1 rad about x, density 5; "
            "Box3D's wind with no wind (airdensity 1.225, windlift 2)")
    b.stream("left_wing", wing, f"body({{{num(-2.0 * a)}, 20, 0}}, identity);", note=note, **wind)
    b.stream("right_wing", wing, f"body({{{num(2.0 * a)}, 20, 0}}, identity);", note=note, **wind)
    b.stream("torso", b.shifted(b.capsule("torso", a, 0.25 * a), (0.0, 0.0, 0.0), (90.0, 0.0, 0.0)),
             "body({0, 20, 0}, identity);", cd=(0.35, 0.45, 0.8),
             note=f"b3Capsule {{ (0, 0, -{num(a)}), (0, 0, {num(a)}), {num(0.25 * a)} }}, density 10", density=10.0)
    hinge = dict(enable_spring=1, stiffness=6.0, damping_ratio=0.5, enable_limit=1, lower_angle=-30.0,
                 upper_angle=30.0)
    # One node for both hinges, Attributes Replace Values on: each line's target_angle (flap_vex) is its value.
    joints = [("box3d_revoluteconrel", "hinges", {"dataname": "hinges", "attributes_replace": 1, **hinge}, "hinges"),
              ("box3d_filterconrel", "wings_apart", {"dataname": "wings_apart"}, "wings_apart")]
    centre = (0.0, 20.0, 0.0)
    lines = [("torso0", centre, "left_wing0", centre, "hinges"),
             ("torso0", centre, "right_wing0", centre, "hinges"),
             ("left_wing0", (-2.0 * a, 20.0, 0.0), "right_wing0", (2.0 * a, 20.0, 0.0), "wings_apart")]
    flap_vex = VEX_FUNCTIONS + """\
// Wind Flap's Step(): after each step b3RevoluteJoint_SetTargetAngle( b3Sin( 10 t ) ) for the next one, the left
// wing's hinge +, the right's -. So the step that makes frame F runs at t = (F - 3) / 60 (0 for the first two).
// b3Sin is Box3D's approximate sine (cossin); target_angle is in degrees, as the node's Target Angle.
float t = max(@Frame - 3.0, 0.0) / 60.0;
float angle = degrees(cossin(10.0 * t)[1]);
if (s@constraint_name == "hinges")
    f@target_angle = point(0, "name", primpoint(0, @primnum, 1)) == "left_wing0" ? angle : -angle;
"""
    return finish(s, b, about="""\
A bird: a capsule body with two thin wings on revolute joints at its centre (hinged about z, 6 Hz
springs, limits of 30 degrees either way), dropped from 20 m. Each step the springs' target angle is
sin(10 t) radians, opposite on the two wings, so they flap about 1.6 times a second. The wings have
Box3D's wind with no wind (airdensity 1.225, windlift 2): the still air pushes back on them, the body
has none. A filter joint keeps the wings from colliding with each other.""",
                  ported="""\
the target angle is a target_angle primitive attribute on the hinges' lines (joint_settings in the
network, with the hinges node's Attributes Replace Values on): Box3D's approximate sine of 10 t in
degrees, a step behind as the sample sets it after each step, negative on the right wing.
The bodies follow Box3D's (the sample stepped by a program linked with Box3D) to 0.5 mm through
frame 90, 4 mm at frame 300 and 8 mm at frame 600 (with the wind off, the flapping matches to
0.01 mm).""",
                  try_="windlift 0 on the wings (left_wing_points, right_wing_points), or the 10 in "
                       "joint_settings (the flapping rate).",
                  joints=joints, lines=lines, network_vex=flap_vex)
