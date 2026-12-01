"""Box3D's Bodies samples (samples/sample_bodies.cpp)."""

import math

from .common import (POLYGON_FUNCTIONS, VEX_FUNCTIONS, Bodies, create, finish, hscript, num,
                     sample, set_parm, vec)
from .joints import node

SOURCE = "sample_bodies.cpp"


# BODY_TYPE_PORTED: the Type buttons are the Type menu and Enable the Enable toggle on the geometry object's Sample tab,
# set before the simulation starts where the sample switches them while it runs. Kinematic bodies are animated pieces
# (active 0, animated 1); the platform's path is worked out in platform_points. With each Type, and with Enable off,
# the bodies are where Box3D's are to a few millimetres over 10 s, but the capsule, which starts 5 cm into the ground,
# is pushed out 3 mm the other way along x.

# DISABLE_PORTED: the sample's Enable Link and Enable Ball checkboxes are toggles on the geometry object's Sample tab
# (the enabled attribute), set before the simulation starts. The push each step is a step script setting the third
# link's force to 6 N (0.1 N s over a 1/60 s step). With either setting the bodies are where Box3D's are, to a tenth
# of a millimetre.


@sample("Bodies", "Body Type", SOURCE, frames=600)
def body_type(s):
    b = Bodies(s.tag, {"animated": 0, "enabled": 1, "gravityscale": 1.0})
    b.ground(20.0)
    kind = b.menu("body_type", "Type", [("static", "Static"), ("kinematic", "Kinematic"), ("dynamic", "Dynamic")],
                  default=2, help_text="The type of the platform, the right post, the right crate, the debris and "
                                       "the floater (the sample's radio buttons). Restart the simulation after "
                                       "changing it.")
    enabled = b.toggle("enable", "Enable", True, "Off: the left post, the right crate and the floater are left out "
                                                 "of the simulation (b3Body_Disable). Restart after changing it.")
    switched = f"""\
// The sample's Type radio buttons (0 static, 1 kinematic, 2 dynamic) for the bodies it switches: they are in the point
// group `switched`, whose Body Type the Box3D Configure reads from the same menu.
#define KIND ({kind})
int kind = KIND;
int switched(vector p) {{
    return add_body(p, {{0, 0, 0, 1}}, "switched");
}}
"""
    switch = {"switched": {"bodytype": hscript(kind)}}
    b.stream("posts", b.box("posts", 0.5, 2.0, 0.5), switched + """\
int left = body({-2, 3, 0}, identity);  // always dynamic
setpointgroup(0, "left", left, 1);  // the one Enable switches off
switched({3, 3, 0});  // the right post
""", cd=(0.55, 0.6, 0.65), note="b3MakeBoxHull( 0.5, 2, 0.5 ), density 1: the two posts the platform hangs from",
             density=1.0, groups={**switch, "left": {"enabled": hscript(enabled)}})
    # b3MakeTransformedBoxHull( 0.5, 4, 0.5, { (4, 0, 0), a quarter turn about z } ): a bar 8 long along x, its middle
    # 4 to the right of the body's origin.
    b.stream("platform", b.shifted(b.box("platform", 4.0, 0.5, 0.5), (4.0, 0.0, 0.0)), switched + """\
// The platform's body origin is its left end. Kinematic, it slides along x at 3 m/s, turned back when past x = -14
// or 6 (checked before each step, as the sample's Step()): the pose after the steps up to this time.
vector p = {-4, 5, 0};
if (kind == 1) {
    float vx = -3.0;
    for (int i = 0; i < int(rint(@Time * 60.0)); ++i) {
        if ((p.x < -14.0 && vx < 0.0) || (p.x > 6.0 && vx > 0.0)) vx = -vx;
        p.x += vx / 60.0;
    }
}
switched(p);
""", cd=(0.65, 0.5, 0.35), note="density 2", density=2.0, groups=switch)
    b.stream("crates", b.box("crates", 0.75, 0.75, 0.75), switched + """\
body({-3, 8, 0}, identity);  // always dynamic
int right = switched({2, 8, 0});
setpointgroup(0, "right", right, 1);  // the one Enable switches off
""", cd=(0.9, 0.6, 0.2), note="b3MakeBoxHull( 0.75, 0.75, 0.75 ), density 2: payloads dropped on the platform",
             density=2.0, groups={**switch, "right": {"enabled": hscript(enabled)}})
    b.stream("debris", b.shifted(b.capsule("debris", 0.5, 0.25), (0.5, 0.0, 0.0), (0.0, 0.0, 90.0)),
             switched + "switched({8, 0.2, 0});", cd=(0.4, 0.65, 0.9),
             note="b3Capsule { (0, 0, 0), (1, 0, 0), 0.25 }, density 2, lying on the ground", density=2.0,
             groups=switch)
    b.stream("floater", b.shifted(b.sphere("floater", 0.25), (0.0, 0.5, 0.0)), switched + """\
switched({-8, 12, 0});
""", cd=(0.85, 0.45, 0.3), note="a sphere of radius 0.25 half a metre above its body's origin, density 2, gravity "
                                 "scale 0", density=2.0, gravityscale=0.0,
             groups={"switched": {"bodytype": hscript(kind), "enabled": hscript(enabled)}})
    hinge = node("revolute", "hinges", enable_motor=1, max_motor_torque=50.0, motor_speed=0.0)
    slide = node("prismatic", "slide", enable_motor=1, max_motor_force=1000.0, motor_speed=0.0, enable_limit=1,
                 lower_translation=-10.0, upper_translation=10.0)
    # Port notes: (see BODY_TYPE_PORTED)
    return finish(s, b, about="""\
A platform hangs from two posts on hinges and can slide along x. Two crates drop onto it, a capsule lies on the
ground and a ball floats with no gravity. On the geometry object's Sample tab you can make the platform, a post, a
crate, the capsule or the ball static, kinematic (moving along a set path: the platform slides back and forth)
or dynamic, and switch some of them off.""",
                  try_="""\
set Type to Kinematic on the geometry object's Sample tab and restart; then try unticking Enable.""",
                  joints=[hinge, slide],
                  lines=[("posts0", (-2, 5, 0), "platform0", (-2, 5, 0), "hinges"),
                         ("posts1", (3, 5, 0), "platform0", (3, 5, 0), "hinges"),
                         ("", (0, 5, 0), "platform0", (0, 5, 0), "slide")])


@sample("Bodies", "Spinning Book", SOURCE, frames=600)
def spinning_book(s):
    b = Bodies(s.tag, {"gravityscale": 1.0})
    b.ground(10.0)
    b.stream("books", b.box("books", 0.35, 0.08, 0.5), """\
// Three books floating 2 m up, each spun about one of its axes at 5 rad/s (0.01 about the others).
vector spins[] = array({5, 0.01, 0.01}, {0.01, 5, 0.01}, {0.01, 0.01, -5});
for (int i = 0; i < 3; ++i) {
    int pt = body(set(-2.0 + 2.0 * i, 2.0, 0.0), identity);
    setpointattrib(0, "w", pt, spins[i]);
}
""", cd=(0.85, 0.45, 0.3), note="b3MakeBoxHull( 0.35, 0.08, 0.5 ), gravity scale 0", gravityscale=0.0)
    return finish(s, b, about="""\
Three books (boxes with three different side lengths) spin in the air with no gravity, each about one of its own
axes. The centre and right books keep turning steadily. The left one, spinning about its middle axis, flips end
over end every few seconds (the tennis racket effect).""",
                  try_="give the centre book some spin about x too: change w in books_points.")


@sample("Bodies", "Gyroscopic Torque", SOURCE, frames=900)
def gyroscopic_torque(s):
    b = Bodies(s.tag, {"gravityscale": 1.0})
    b.ground(20.0)
    shape = b.parts("spinner", [("cylinder", b.cylinder("spinner_cylinder", 0.6, 0.15, 0.0, 32)),
                                ("bar", b.box("spinner_bar", 1.0, 0.05, 0.1))])
    b.stream("spinner", shape, """\
// A cylinder with a bar across its base, laid on its side (-90 degrees about x) 2 m up and spun at
// (0.01, 0.01, 10) rad/s: mostly about the world z, which is the cylinder's axis turned.
int pt = body({0, 2, 0}, quaternion(-0.5 * PI, {1, 0, 0}));
setpointattrib(0, "w", pt, {0.01, 0.01, 10});
""", cd=(0.4, 0.65, 0.9), note="b3CreateCylinder( 0.6, 0.15, 0, 32 ) and b3MakeBoxHull( 1, 0.05, 0.1 ) on one body; "
                               "gravity scale 0", gravityscale=0.0)
    # Port notes: the body's two hulls are named pieces of one packed shape (bullet_georep concave: Bodies.parts). The
    # point is Box3D's body origin, at the base of the cylinder; the centre of mass is above it. It flips on the same
    # frames as Box3D's for 8 s, then its spin runs a few degrees ahead (27 at 15 s).
    return finish(s, b, about="""\
The Dzhanibekov effect: a cylinder with a bar across one end spins in the air with no gravity. The spin is
unstable, so about every 2 s the body flips end over end and carries on spinning the other way up.""",
                  try_="""\
spin it about another axis (w in spinner_points): about the cylinder's own axis it spins steadily.""")


def _top_points():
    """The spinning top's hull points: a 7-sided rim of radius 2 at height 2, and the tip at the body origin."""
    segments, r, h = 7, 2.0, 2.0
    rim = [(r * math.cos(2.0 * math.pi * i / segments), h, r * math.sin(2.0 * math.pi * i / segments))
           for i in range(segments)]
    return rim + [(0.0, 0.0, 0.0)]


@sample("Bodies", "Gyroscopic Precession", SOURCE, frames=900)
def gyroscopic_precession(s):
    b = Bodies(s.tag, {"fastrotation": 0})
    b.ground(40.0)
    top = b.hull("tops", _top_points(), note="b3CreateHull of a 7-sided rim of radius 2 at height 2 and the tip "
                                             "at the body origin")
    b.stream("tops", top, """\
// 8 x 8 tops 6 m apart, tilted 15 degrees about z, their tips 2 m up, each spun at 75 rad/s about its own axis.
vector4 q = quaternion(15.0 * PI / 180.0, {0, 0, 1});
vector spin = qrotate(q, {0, 75, 0});
for (int x = 0; x < 8; ++x)
    for (int z = 0; z < 8; ++z) {
        int pt = body(set((x - 4) * 6.0, 2.0, (z - 4) * 6.0), q);
        setpointattrib(0, "w", pt, spin);
        setpointattrib(0, "Cd", pt, hsvtorgb(set((8 * x + z) / 64.0, 0.55, 0.95)));
    }
""", note="rolling resistance 0.1; fastrotation 1, as the spin is past Box3D's speed cap", rollingresistance=0.1,
             fastrotation=1)
    # Port notes: the sample's readout (the first top's precession rate against the heavy top formula) is dropped.
    # fastrotation lifts Box3D's cap on how far a body turns in a step (45 degrees: 47 rad/s here), as the sample's
    # allowFastRotation.
    return finish(s, b, about="""\
64 spinning tops dropped onto their tips, each tilted 15 degrees. Instead of falling over, each top's axis
slowly circles the vertical (precession) with a small wobble. Rolling resistance at the tip slowly slows the
spin, so the tilt grows.""",
                  try_="set fastrotation to 0 in tops_points to limit how fast the tops can spin.")


@sample("Bodies", "Spinning Capsule", SOURCE, frames=600)
def spinning_capsule(s):
    b = Bodies(s.tag)
    b.ground(20.0)
    b.stream("capsule", b.capsule("capsule", 2.0, 0.2), """\
// A capsule 4 m long standing on its lower cap, tilted 15 degrees about z, spun at 20 rad/s about its own axis.
vector4 q = quaternion(15.0 * PI / 180.0, {0, 0, 1});
vector axis = qrotate(q, {0, 1, 0});
int pt = body({0, 0.2, 0} + 2.0 * axis, q);
setpointattrib(0, "w", pt, 20.0 * axis);
""", cd=(0.4, 0.65, 0.9), note="b3Capsule { (0, -2, 0), (0, 2, 0), 0.2 }")
    # Port notes: the sample's Length slider (4) is the capsule's size in capsule_shape and capsule_points; its
    # Tolerance slider is the solver's Near-Sphere Tolerance. The readouts (anisotropy, tilt, spin) are dropped.
    return finish(s, b, about="""\
A long thin capsule stood on its end and spun fast about its own axis. A thin rod has so little resistance to
turning about its axis that the spin cannot hold it up, so it falls over and rolls away.""",
                  try_="""\
set Near-Sphere Tolerance on the solver (Advanced) to 1: the capsule is then treated like a sphere and keeps
standing and circling.""")


@sample("Bodies", "Weeble", SOURCE, frames=600)
def weeble(s):
    b = Bodies(s.tag, {"computecom": 1})
    b.ground(30.0)
    # b3Capsule { (0, -1), (0, 1), 1 } on a body whose centre of mass is set 1.5 below its origin: the point (the
    # centre of mass here) is 1.5 below the capsule's middle, with computecom 0.
    shape = b.shifted(b.capsule("weeble", 1.0, 1.0), (0.0, 1.5, 0.0))
    note = "the point is the centre of mass, 1.5 below the capsule's middle (computecom 0); rolling resistance 0.1"
    flipped = b.stream("weeble_flipped", shape, """\
// The sample's Teleport button: the body's origin at (0, 5, 0), turned 0.95 * 180 degrees about z.
vector4 q = quaternion(0.95 * PI, {0, 0, 1});
body({0, 5, 0} + qrotate(q, {0, -1.5, 0}), q);
""", cd=(0.85, 0.45, 0.3), note=note, merged=False, rollingresistance=0.1, computecom=0)
    upright = b.stream("weeble_upright", shape, """\
// As the sample starts: the body's origin at (0, 3, 0), upright.
body({0, 1.5, 0}, identity);
""", cd=(0.85, 0.45, 0.3), note=note, merged=False, rollingresistance=0.1, computecom=0)
    b.choice("start", "Start", [("teleported", "Teleported (upside down)", flipped),
                                ("upright", "Upright, as the sample starts", upright)])
    # Port notes: Box3D's body origin is the capsule's middle and its centre of mass is moved; here the point is the
    # centre of mass (computecom 0 puts the centre at the point, with the inertia moved to it as the sample's
    # b3Steiner does), and the capsule is drawn 1.5 above it. The scene starts from the Teleport pose (Start on the
    # geometry object's Sample tab); the Explode button is dropped.
    return finish(s, b, about="""\
A weeble: a capsule with its centre of mass set low, so it always rights itself. It starts nearly upside down,
lands on its head, rolls upright and keeps rocking.""",
                  try_="""\
set Start to Upright on the geometry object's Sample tab and restart: it drops 1 m and stays upright.""")


@sample("Bodies", "Disable", SOURCE, frames=300)
def disable(s):
    count, radius = 4, 0.1
    length = 5.0 * radius
    b = Bodies(s.tag, {"animated": 0, "enabled": 1})
    b.ground(20.0)
    link = b.toggle("enable_link", "Enable Link", True, "Off: the third link is left out of the simulation "
                                                       "(b3Body_Disable), with its joints. Restart after changing it.")
    ball = b.toggle("enable_ball", "Enable Ball", True, "Off: the ball is left out of the simulation.")
    b.stream("links", b.shifted(b.capsule("links", 0.5 * length, radius), (0.0, -0.5 * length, 0.0)), f"""\
// {count} capsule links hanging in a line, each from its body origin down {num(length)}: the first kinematic (an
// animated piece standing still), the rest dynamic, welded end to end.
for (int i = 0; i < {count}; ++i) {{
    vector p = set(0.0, ({count} - i) * {num(length)} + 1.0, 0.0);
    int pt = i == 0 ? kinematic_body(p, identity) : body(p, identity);
    if (i == 2) setpointgroup(0, "third", pt, 1);  // the link Enable Link switches off
}}
""", cd=(0.6, 0.62, 0.66), note=f"b3Capsule {{ (0, 0, 0), (0, -{num(length)}, 0), {num(radius)} }}",
             groups={"third": {"enabled": hscript(link)}})
    b.stream("ball", b.sphere("ball", 0.5), """\
body({3, 3, 0}, identity);
""", cd=(0.85, 0.45, 0.3), enabled=hscript(ball))
    lines = [(f"links{i - 1}", (0.0, (count - i) * length + 1.0, 0.0), f"links{i}",
              (0.0, (count - i) * length + 1.0, 0.0), "welds") for i in range(1, count)]
    # Port notes: (see DISABLE_PORTED)
    return finish(s, b, about="""\
A chain of four capsule links hangs from a first link that is held in place, welded end to end. A ball drops to
the ground beside it, and the third link is pushed up gently every step. Untick Enable Link and that link is
taken out of the simulation along with its joints, so the last link drops to the ground.""",
                  try_="untick Enable Link on the geometry object's Sample tab and restart.",
                  joints=[node("weld", "welds", enable_angular_spring=1, angular_stiffness=10.0,
                               angular_damping_ratio=1.0)],
                  lines=lines,
                  step='if (s@name == "links2") v@force = {0, 6, 0};')


@sample("Bodies", "Kinematic", SOURCE, frames=900)
def kinematic(s):
    b = Bodies(s.tag, {"animated": 0})
    b.ground(20.0)
    b.stream("mover", b.box("mover", 0.1, 1.0, 0.2), """\
// A kinematic body (active 0, animated 1) moved along a figure of eight, turning as it goes, after 2 s of
// waiting. Box3D sets the target at the start of a step and reaches it at the end, so the pose at time T is the
// path at T - one step - 2 s.
float amplitude = 2.0;
float t = max(@Time - 1.0 / 60.0 - 2.0, 0.0);
vector p = set(2.0 * amplitude * cos(t), amplitude * (sin(2.0 * t) + 1.0) + 1.0, 0.0);
kinematic_body(p, quaternion(2.0 * t, {0, 0, 1}));
""", cd=(0.75, 0.55, 0.85), note="b3MakeBoxHull( 0.1, 1, 0.2 ) on a kinematic body")
    # Port notes: the body is an animated piece (active 0, animated 1): its pose comes from mover_points at each
    # step's end time, and the solver sets the same target velocity. Its path is the sample's, a step and 2 s late.
    return finish(s, b, about="""\
A kinematic body: it follows a set path (a figure of eight, turning about z) and nothing can push it off course.
It pushes anything dynamic out of its way.""",
                  try_="drop something in its way, by adding another body to the geometry object.")


@sample("Bodies", "Fixed Rotation", SOURCE, frames=300)
def fixed_rotation(s):
    b = Bodies(s.tag, {"gravityscale": 1.0, "enablesleep": 1, "fixedrotation": 0})
    b.ground(20.0)
    # b3Capsule { (0, 0, 0), (0, 1, 0), r }: from the body origin up 1, so the capsule sits 0.5 above its point.
    b.stream("post", b.shifted(b.capsule("post", 0.5, 0.3), (0.0, 0.5, 0.0)), "static_body({0, 0.5, 0}, identity);",
             cd=(0.55, 0.6, 0.65), note="a static capsule of radius 0.3")
    b.stream("fixed", b.shifted(b.capsule("fixed", 0.5, 0.2), (0.0, 0.5, 0.0)), """\
// A capsule of radius 0.2 started 0.3 from the post's axis, overlapping it: the contacts push it out.
body({0.3, 0.5, 0}, identity);
""", cd=(0.9, 0.6, 0.2), note="no gravity, never sleeps, cannot turn (fixedrotation 1)",
             gravityscale=0.0, enablesleep=0, fixedrotation=1)
    # Port notes: fixedRotation is the fixedrotation point attribute.
    return finish(s, b, about="""\
A body that cannot turn starts overlapping a fixed post. It is pushed out sideways without turning until it just
touches the post, and stays there. No gravity, no sleeping.""",
                  try_="set fixedrotation to 0 in fixed_points: the capsule then turns as it is pushed out.")


def _ring_band(count=24, radius=1.0):
    """The Class Ring's band: count points on a circle of radius 0.9 r in the xy plane. Returns (vertices, tube
    radius)."""
    tube = 0.1 * radius
    vertices = [((radius - tube) * math.cos(2.0 * math.pi * i / count), (radius - tube) * math.sin(2.0 * math.pi * i / count), 0.0)
                for i in range(count)]
    return vertices, tube


@sample("Bodies", "Class Ring", SOURCE, frames=1200)
def class_ring(s):
    b = Bodies(s.tag, {"fastrotation": 0, "contactrecycling": 1})
    b.ground(100.0)
    vertices, tube = _ring_band()
    n = len(vertices)
    # The band: one capsule between each vertex and the next (the last one closes the loop, a little longer than the
    # rest, as b3ComputeCosSin's 15 degrees are not exact), named pieces fitted as capsules (bullet_georep).
    build = create(b.geo, "attribwrangle", "band")
    set_parm(build, "class", 0)
    listed = ", ".join(vec(v) for v in vertices)
    set_parm(build, "snippet", VEX_FUNCTIONS + POLYGON_FUNCTIONS + f"""\
// b3Capsule {{ v[i], v[i + 1], {num(tube)} }} for each of the {n} band vertices: the pieces band0 to band{n - 1}.
vector v[] = array({listed});
for (int i = 0; i < {n}; ++i) capsule(sprintf("band%d", i), v[i], v[(i + 1) % {n}], {num(tube)});
""")
    named = create(b.geo, "attribwrangle", "band_named")
    named.setInput(0, build)
    set_parm(named, "class", 1)  # primitives
    set_parm(named, "snippet", 's@bullet_georep = "capsule";\nf@densityscale = 1.0;')
    gem, _ = b.shifted(b.sphere("gem", 0.3), (0.0, -0.65, 0.0))
    gem_named = create(b.geo, "attribwrangle", "gem_named")
    gem_named.setInput(0, gem)
    set_parm(gem_named, "class", 1)
    set_parm(gem_named, "snippet", 's@name = "gem";\ns@bullet_georep = "sphere";\nf@densityscale = 2.0;')
    merge = create(b.geo, "merge", "ring_shape")
    merge.setInput(0, named)
    merge.setInput(1, gem_named)
    ring = (merge, "concave")
    b.stream("ring", ring, """\
// The ring standing on its edge (its centre 1 m up, the band in its xy plane), tilted 13 degrees about x and spun at
// 100 rad/s about its own (turned) y: a coin spun on a table, the gem at the bottom.
vector4 q = quaternion(13.0 * PI / 180.0, {1, 0, 0});
int pt = body({0, 1, 0}, q);
setpointattrib(0, "w", pt, qrotate(q, {0, 100, 0}));
""", cd=(0.85, 0.7, 0.3), note=f"{n} capsules of radius {num(tube)} around a circle of radius 0.9 (density 1) and a "
                              "sphere gem of radius 0.3 at (0, -0.65, 0) at density 2, on one body; allowFastRotation, "
                              "contact recycling off",
             density=1.0, fastrotation=1, contactrecycling=0)
    # Port notes: the ring is one body of named pieces: the 24 band capsules and the gem, each fitted as its own shape
    # (bullet_georep on band_named and gem_named), the gem's density twice the band's (densityscale 2). The sample
    # steps 16 times a frame (960 Hz) with 8 substeps, as the fast spin needs: the solver's Substeps 16 and Constraint
    # Iterations 8. The ring follows Box3D's to 0.1 mm for the first 30 frames. After that the spin is chaotic
    # (tilting Box3D's ring 0.01 degrees more moves it 0.7 m by frame 60), so the paths part, but Box3D's ring does
    # the same things: it turns gem up somewhere between frames 420 and 800 (with the tilt) and lies flat by frames
    # 1000 to 1150.
    return finish(s, b, about="""\
A class ring: a band of 24 capsules with a heavy gem, spun on its edge like a coin with the gem at the bottom.
It wanders across the ground, hopping now and then, and the spin carries the gem up: for a while the ring spins
gem up, upside down. Then it slows, falls over and lies flat with the gem on the ground.""",
                  try_="""\
lower Substeps on the solver to 1 and Constraint Iterations to 4: the ring rolls upright, slowing, and does not
turn over in the first 5 s.""",
                  solver={"substeps": 16, "solverpasses": 8})


@sample("Bodies", "Offset Kinematic", SOURCE, frames=600)
def offset_kinematic(s):
    b = Bodies(s.tag, {"animated": 0})
    b.ground(20.0)
    b.stream("box", b.box("box", 0.5, 0.5, 1.0), """\
// A kinematic box spinning at a constant (1, -1, 2) rad/s about its centre, (0.5, 3.5, 1): its body origin is
// (0, 3, 0), a corner of the box, and the sample moves the centre of mass to the box's middle.
vector w = {1, -1, 2};
float t = @Time;
kinematic_body({0.5, 3.5, 1}, quaternion(length(w) * t, normalize(w)));
""", cd=(0.75, 0.55, 0.85), note="b3MakeTransformedBoxHull( 0.5, 0.5, 1, offset (0.5, 0.5, 1) ) on a kinematic body")
    # Port notes: an animated piece (active 0, animated 1) with its point at the box's middle, turned by the spin
    # times the time. The body origin of the sample is not used: the point is where the box turns.
    return finish(s, b, about="""\
A kinematic box with a constant spin. Its origin is at a corner of the box, but it spins in place about its
middle, because that is where its centre of mass is.""")
