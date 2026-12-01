"""Box3D's Events samples (samples/sample_events.cpp) that have something to simulate."""

import math

import hou

from b3dtest import set_menu_token
from scene_kit import create, display, set_parm

from .common import Bodies, contact_points, finish, num, sample, step_script, vec
from .human import capsule_shape
from .joints import node

SOURCE = "sample_events.cpp"
HIT_EVENTS = 32  # HitEvent::e_maxEvents: the hit events the sample keeps


@sample("Events", "Joint", SOURCE, frames=300)
def joint(s):
    b = Bodies(s.tag, {"enablesleep": 1})
    b.ground(20.0)
    b.stream("boxes", b.box("boxes", 1.0, 1.0, 0.5), """\
// Four boxes 10 m up (the sample's motor and wheel joint boxes, at -7.5 and 12.5, are compiled out).
vector at[] = array({-12.5, 10, 0}, {-2.5, 10, 0}, {2.5, 10, 0}, {7.5, 10, 0});
foreach (vector p; at) body(p, identity);
""", cd=(0.9, 0.6, 0.2), note="density 1, sleep off", density=1.0, enablesleep=0)
    breaks = {"collide_connected": 1, "breakable": 1, "force_threshold": 3000.0, "torque_threshold": 10000.0}
    joints = [node("distance", "rope", **breaks), node("prismatic", "slider", **breaks),
              node("revolute", "hinge", **breaks),
              node("weld", "weld", enable_angular_spring=1, angular_stiffness=2.0, angular_damping_ratio=0.5,
                   **breaks)]
    lines = [("", (-12.5, 13, 0), "boxes0", (-12.5, 11, 0), "rope"),
             ("", (-3.5, 10, 0), "boxes1", (-3.5, 10, 0), "slider"),
             ("", (1.5, 10, 0), "boxes2", (1.5, 10, 0), "hinge"),
             ("", (6.5, 10, 0), "boxes3", (6.5, 10, 0), "weld")]
    # Port notes: Box3D's joint events become Breakable on the nodes: a broken line goes into the network's broken
    # group. The sample's motor and wheel joints are compiled out (#if 0), so the boxes are 10 m apart in two places.
    return finish(s, b, about="""\
Four boxes on breakable joints to the world: a distance joint at the top, a prismatic joint (slides along x), a
revolute joint at the left edge (swings down) and a weld with a spring in its rotation (sags and bounces). Each
joint breaks only past a very large force, which the boxes' weight never reaches, so nothing breaks until you
lower the limit.""",
                  try_="""\
lower Break Force in one of the joint types' settings in the Box3D Solver (Advanced tab, Constraints) below the box's weight (40 N) and that joint breaks.""",
                  joints=joints, lines=lines)


def _hit_markers(tag, sop):
    """HitEvent's markers: an object keeping the first HIT_EVENTS impact records of the run (a Solver SOP adding each
    frame's records from DOP Import Records to the last frame's), a yellow ball at each."""
    geo = create(hou.node("/obj"), "geo", f"{tag}_impacts")
    for child in geo.children():
        child.destroy()
    solver = create(geo, "solver", "first_hits")
    inner = solver.node("d/s")
    records = inner.createNode("dopimportrecords", "this_frame")
    for parm, value in (("doppath", sop.node("dopnet").path()), ("objpattern", "*"), ("datapath", "Impacts"),
                        ("record", "Impacts"), ("posfield", "position")):
        records.parm(parm).set(value)
    both = inner.createNode("merge", "kept_then_new")
    both.setInput(0, inner.node("Prev_Frame"))
    both.setInput(1, records)
    first = inner.createNode("blast", "first_ones")
    first.setInput(0, both)
    set_parm(first, "group", f"{HIT_EVENTS}-100000000")
    set_menu_token(first, "grouptype", "points")
    inner.node("OUT").setInput(0, first)
    inner.layoutChildren()
    ball = create(geo, "sphere", "marker")
    ball.parmTuple("rad").set((0.3, 0.3, 0.3))
    marks = create(geo, "copytopoints", "markers")
    marks.setInput(0, ball)
    marks.setInput(1, solver)
    colour = create(geo, "color", "yellow")
    colour.setInput(0, marks)
    colour.parmTuple("color").set((1.0, 0.9, 0.1))
    display(colour)
    geo.layoutChildren()


@sample("Events", "Hit", SOURCE, frames=600)
def hit(s):
    # HitEvent's chain: 22 capsules, each 0.95 the radius of the one below and leaning the other way, three to a
    # body; each body welded to the one below at the top of its last capsule, all spun about z at the origin.
    r, y, length, offset = 0.75, 0.75, 1.5, 0.05
    groups, capsules = [], []
    velocity_scale, weld_heights = 0.5, []
    for i in range(22):
        capsules.append(((offset, y, 0.0), (0.0, y + length, -offset), r))
        if (i + 1) % 3 == 0 or i == 21:
            groups.append((capsules, velocity_scale))
            capsules = []
            if i < 21:
                weld_heights.append(y + length + r)
                velocity_scale *= 0.75
        y += length + 2.0 * r
        r *= 0.95
        offset = -offset
    b = Bodies(s.tag)
    b.mesh("grid", [b.grid_mesh("grid", 20, 20, 8.0, note="b3CreateGridMesh( 20, 20, 8 ): a flat 160 x 160 mesh at "
                                                         "y = 0 (its six user materials only tag the hit events)")])
    for k, (caps, scale) in enumerate(groups):
        # b3Body_ApplyMassFromShapes: the capsules' centre of mass (a capsule's volume at its middle), the
        # velocity of a body spinning at -scale rad/s about z through the origin.
        volume, moment = 0.0, [0.0, 0.0, 0.0]
        for a, c, rad in caps:
            h = math.dist(a, c)
            vol = math.pi * rad * rad * h + 4.0 / 3.0 * math.pi * rad ** 3
            volume += vol
            for j in range(3):
                moment[j] += vol * 0.5 * (a[j] + c[j])
        centre = [m / volume for m in moment]
        v = (scale * centre[1], -scale * centre[0], 0.0)
        tag = f"tier{k}_"
        shape = b.parts(tag, [(f"capsule{j}", capsule_shape(b, f"{tag}capsule{j}", *cap))
                              for j, cap in enumerate(caps)])
        listed = "\n".join(f"// {{ {vec(a)}, {vec(c)}, {num(rad)} }}" for a, c, rad in caps)
        b.stream(tag, shape, f"""\
// Tier {k} of the chain: b3Capsule
{listed}
// on a body at the origin, spun at {num(scale)} rad/s about -z through it.
int pt = body({{0, 0, 0}}, identity);
setpointattrib(0, "v", pt, {vec(v)});
setpointattrib(0, "w", pt, {vec((0.0, 0.0, -scale))});
""", cd=(0.9, 0.6, 0.2) if k % 2 == 0 else (0.4, 0.65, 0.9), rollingresistance=0.2)
    lines = [(f"tier{k}_0", (0.0, h, 0.0), f"tier{k + 1}_0", (0.0, h, 0.0), "welds")
             for k, h in enumerate(weld_heights)]
    # Port notes: Box3D's hit events become Impacts: the pieces' Add Impact Data (Object tab) records the step's
    # contacts, with the solver's Impact Min Speed 1 (Box3D's hitEventThreshold). The impacts object keeps the first
    # 32 records of the run, as the sample keeps its first 32 events, and shows each as a yellow ball (first_hits: a
    # Solver SOP adding each frame's records, read by DOP Import Records, whose impulse and other fields are point
    # attributes). The tower follows Box3D's (the sample stepped by a program linked with Box3D) to 2 mm and falls
    # asleep on the same frame, 331. The first hits come on frame 250 in both: Box3D has 18 hit events in all (one per
    # pair of shapes), the records here one per contact point.
    sop, frames = finish(s, b, about="""\
A tower of 22 capsules, leaning a little, with every three welded into a body, starts spinning about its foot,
slower towards the top, so it topples, bends and slaps down onto a grid mesh. Every contact that hits faster
than 1 m/s is recorded as an impact and shown as a yellow ball.""",
                         try_="raise Impact Min Speed on the Box3D Solver to keep fewer, harder impacts.",
                         joints=[node("weld", "welds", enable_angular_spring=1, angular_stiffness=10.0,
                                      angular_damping_ratio=2.0)],
                         lines=lines, solver={"impactminspeed": 1.0})
    sop.parm("addimpact").set(1)
    _hit_markers(s.tag, sop)
    return sop, frames


@sample("Events", "Move", SOURCE, frames=300)
def move(s):
    b = Bodies(s.tag, {"awake": 1})
    b.ground(40.0)
    b.stream("pole", b.shifted(b.box("pole", 0.5, 10.0, 0.5), (0.0, 10.0, 0.0)), """\
// b3MakeTransformedBoxHull( 0.5, 10, 0.5, (0, 10, 0) ): a 20 m pole standing on its body's origin, 1 m up.
// It turns at 1 rad/s about z with its base at rest: v = (-10, 0, 0) at its middle, 10 m above the base.
int pt = body({0, 1, 0}, identity);
setpointattrib(0, "v", pt, {-10, 0, 0});
setpointattrib(0, "w", pt, {0, 0, 1});
""", cd=(0.9, 0.6, 0.2), note="the big box")
    # Port notes: the move events are the pole's points: a SOP Solver after each step (sleep_colour) colours it orange
    # while it moves and blue once the solver writes awake 0, when it has fallen asleep. The pole follows Box3D's (the
    # sample stepped by a program linked with Box3D) to 1 mm and falls asleep on the same frame, 132.
    sop, frames = finish(s, b, about="""\
A 20 m pole hangs 1 m above the ground, already swinging about its foot (the top moves at 20 m/s). It falls,
crashes down and comes to rest. It is orange while it moves and turns blue once it falls asleep.""",
                         try_="watch awake on the pole's point in the Geometry Spreadsheet as it settles.",
                         transfer="Cd", after_step="""// MoveEvent's Step() reads the move events: blue once the step left the body asleep.
@Cd = i@awake ? {0.9, 0.6, 0.2} : {0.3, 0.45, 0.9};
""")
    sop.node("dopnet/FORCES/after_step").setName("sleep_colour")
    return sop, frames


@sample("Events", "Persistent Contact", SOURCE, frames=840)
def persistent_contact(s):
    b = Bodies(s.tag)
    b.mesh("grid", [b.grid_mesh("grid", 20, 20, 2.0,
                                note="b3CreateGridMesh( 20, 20, 2 ): a flat 40 x 40 mesh at y = 0 (its two user "
                                     "materials unused)")])
    b.stream("ball", b.sphere("ball", 0.5), """\
// A ball of radius 0.5 dropped from 0.5 above the grid while moving along x at 4 m/s.
int pt = body({-18, 1, 0.5}, identity);
setpointattrib(0, "v", pt, {4, 0, 0});
""", cd=(0.85, 0.45, 0.3), note="density 20, rolling resistance 0.01", density=20.0, rollingresistance=0.01)
    # Port notes: the contact is drawn by the solver's Show Contact Points (Visualization tab): a red point where
    # a contact pushed, a yellow one at a speculative point, each with a line its impulse long (Scale by Impulse), as
    # the sample draws them. The ball has only this one
    # contact, so every point it exports is the sample's; the begin and end events that pick it are not needed. The
    # ball and its contact follow Box3D's (the sample stepped by a program linked with Box3D) to 1 mm through frame
    # 800: one point, its impulse the ball's weight over a step (1.745 N s). The impulse labels are not drawn: read
    # impulse on the solver's Contact Points guide.
    sop, frames = finish(s, b, about="""\
A heavy ball dropped onto a flat triangle mesh while moving sideways at 4 m/s. It skids, starts to roll and
rolls across the mesh's triangles. Its contact points are drawn every step, each with a line as long as the
force it pushes with: red where it pushes, yellow where it only might.""",
                         try_="turn Scale by Impulse off in the Box3D Solver's Visualization tab (Contact Points) to see "
                              "every point's direction instead.")
    contact_points(sop, by_impulse=True)
    return sop, frames
