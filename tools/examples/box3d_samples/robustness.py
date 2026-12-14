"""Box3D's Robustness samples (samples/sample_robustness.cpp, shared/overflow_color.c)."""

import math

from .common import Bodies, create, finish, hscript, make_points, num, sample, set_parm
from .joints import TRY_NODE, node

SOURCE = "sample_robustness.cpp"


@sample("Robustness", "HighMassRatio1", SOURCE, frames=600)
def high_mass_ratio_1(s):
    b = Bodies(s.tag)
    b.ground(50.0)
    b.stream("boxes", b.box("boxes", 1.0, 1.0, 1.0), """\
// Three pyramids of ten light boxes (density 1), each topped by a heavy box: density 100, 200, 300.
float extent = 1.0;
// Each pyramid is 55 boxes in rows of 10 down to 1: take the rows off the pyramid's own number until it falls inside one.
int j = @ptnum / 55;
int i = @ptnum % 55;
int count = 10;
float offset = -20.0 * extent + 2.0 * (count + 1.0) * extent * j;
float y = extent;
while (i >= count) {
    i -= count;
    --count;
    y += 2.0 * extent;
}
float coeff = i - 0.5 * count;
float yy = count == 1 ? y + 2.0 : y;
v@P = set(2.0 * coeff * extent + offset, yy, 0.0);
if (count == 1) v@Cd = {0.8, 0.25, 0.2};
""", 165, cd=(0.9, 0.75, 0.45),
             # The Box3D Configure's densities, by body: each pyramid's last body (the top one) is heavy.
             each={"density": [(j + 1.0) * 100.0 if count == 1 else 1.0
                               for j in range(3) for count in range(10, 0, -1) for _ in range(count)]})
    return finish(s, b, about="""\
Three pyramids of light boxes, each with a much denser box (100, 200 and 300 times as dense) dropped on top. A
weak solver lets the heavy box sink through.""")


@sample("Robustness", "Tiny Pyramid", SOURCE, frames=600)
def tiny_pyramid(s):
    b = Bodies(s.tag)
    b.ground(20.0)
    b.stream("boxes", b.box("boxes", 0.025, 0.025, 0.025), """\
// A pyramid 30 boxes wide of 5 cm boxes.
float e = 0.025;
int baseCount = 30;
// Row i has baseCount - i boxes: take the rows off ptnum until it falls inside one.
int i = 0;
int k = @ptnum;
while (k >= baseCount - i) {
    k -= baseCount - i;
    i++;
}
v@P = set((i + 1.0) * e + 2.0 * k * e - baseCount * e, (2.0 * i + 1.0) * e, 0.0);
""", 465, cd=(0.9, 0.6, 0.2))
    return finish(s, b, about="""\
A pyramid of 465 boxes only 5 cm across. Small bodies are harder to keep stacked, but it should stand.""")


@sample("Robustness", "Overlap Recovery", SOURCE, frames=300)
def overlap_recovery(s):
    b = Bodies(s.tag)
    b.ground(20.0)
    b.stream("boxes", b.box("boxes", 0.5, 0.5, 0.5), """\
// A pyramid four wide whose boxes overlap by a quarter of their size: the solver pushes them apart.
int baseCount = 4;
float overlap = 0.25;
float extent = 0.5;
float fraction = 1.0 - overlap;
// Row i has baseCount - i boxes: take the rows off ptnum until it falls inside one.
int i = 0;
int k = @ptnum;
while (k >= baseCount - i) {
    k -= baseCount - i;
    i++;
}
v@P = set(fraction * extent * (i - baseCount) + 2.0 * fraction * extent * k, extent + 2.0 * fraction * extent * i, 0.0);
""", 10, cd=(0.9, 0.6, 0.2), density=1.0)
    return finish(s, b, about="""\
Ten boxes that start overlapping by a quarter of their size. They are pushed apart no faster than the solver's
Overlap Push Speed (3 m/s), so they separate without flying off.""", try_="""\
raise Overlap Push Speed or Contact Stiffness on the Box3D Solver and watch the boxes jump apart.""")


@sample("Robustness", "Overflow Color Pile", SOURCE, frames=300)
def overflow_color_pile(s):
    b = Bodies(s.tag)
    b.ground(20.0)
    b.stream("hub", b.box("hub", 0.5, 2.5, 0.5), "v@P = {0, 2.5, 0};  // tall and heavy (density 50)",
             cd=(0.6, 0.6, 0.65), density=50.0)
    b.stream("neighbors", b.box("neighbors", 0.2, 0.2, 0.2), """\
// Five rings of five small boxes around the hub, each just touching it, alternate rings turned half a slot.
float half = 0.2;
float ringRadius = 0.5 + half - 0.03;
int ring = @ptnum / 5;
int slot = @ptnum % 5;
float thetaOffset = (ring & 1) ? PI / 5.0 : 0.0;
float theta = thetaOffset + 2.0 * PI * slot / 5.0;
v@P = set(ringRadius * cos(theta), half + 0.05 + 0.5 * ring, ringRadius * sin(theta));
v@Cd = hsvtorgb(set(ring / 5.0, 0.6, 0.95));
""", 25)
    # Port notes: the sample's overflow contact count is not shown.
    return finish(s, b, about="""\
A heavy post with 25 small boxes around it, all touching it from the first step. So many contacts on one body is
a special case for the solver. The pile should settle calmly.""")


@sample("Robustness", "Hinge Joint Motors", SOURCE, frames=300)
def hinge_joint_motors(s):
    max_count = 10
    b = Bodies(s.tag)
    count = b.integer("count", "Count", 5, 1, max_count,
                      "How many boxes are in the chain (restart the simulation after changing it).")
    b.stream("anchor", b.box("anchor", 1.0, 1.0, 1.0), """// The static box the chain hangs from, half extents 1.
v@P = {0, 1, 0};
i@group_static = 1;
""", cd=(0.55, 0.6, 0.65), note="b3MakeBoxHull( 1, 1, 1 ) on a static body at (0, 1, 0)")
    # Each box is 50% longer along z than the one before, so box i is half extents (1, 1, 1.5^(i+1)) and its centre
    # the sum of the two boxes' lengths further on: 5 * (1.5^(i+1) - 1). Its density gives it mass i + 1 (PEEL's).
    densities = [100.0 * (i + 1.0) / (8.0 * 1.5 ** (i + 1)) for i in range(max_count)]
    b.stream("boxes", b.box("boxes", 1.0, 1.0, 1.0), """// Box i: the unit box scaled to half extents (1, 1, 1.5^(i+1)), 2 m further along x than the box before.
float ez = pow(1.5, @ptnum + 1);
v@scale = set(1.0, 1.0, ez);
v@P = set(2.0 * (@ptnum + 1), 1.0, 5.0 * (ez - 1.0));
""", hscript(count), cd=(0.9, 0.6, 0.2), note="b3MakeBoxHull( 1, 1, 1.5^(i+1) ), mass i + 1", each={"density": densities})
    hinges = create(b.geo, "attribwrangle", "hinge_points")
    hinges.setInput(0, b.stream_points["boxes"])
    set_parm(hinges, "snippet", """// A hinge for each box, at the edge it shares with the box before (the anchor for the first box), its axis along x.
s@name_a = @ptnum == 0 ? "anchor0" : sprintf("boxes%d", @ptnum - 1);
v@P -= set(1.0, 0.0, v@scale.z);
p@orient = quaternion(dihedral({0, 0, 1}, {1, 0, 0}));
""")
    # Port notes: the boxes are one stream of Count points (an integer on the Sample tab, which the sample rebuilds
    # the chain for), the unit box scaled by each point's scale, and the hinges are the bodies' own points moved to
    # the shared edge. The motor's Speed and Torque are the hinges' Motor Speed (degrees per second) and Max Motor
    # Torque. The sample steps with 16 substeps, as its stiff joints need: Constraint Iterations 16, which makes
    # Constraint Stiffness 240 Hz the most the solver allows. The w readouts are not reproduced. The boxes follow
    # Box3D's (the sample stepped by a program linked with Box3D) to 1 mm through frame 300, five boxes.
    return finish(s, b, about="""A chain of boxes, each 50% longer than the one before, hinged edge to edge to a fixed box, in zero gravity. Every
hinge has a strong motor (1 rad/s) and the boxes get heavier along the chain, so the joints must be stiff to keep
the chain together as it winds round. This is how to tune Box3D for stiff joints: 16 substeps and a joint
stiffness of 240 Hz.""",
                  try_=TRY_NODE.format(kind='Revolute', what='change Motor Speed, Max Motor Torque or Constraint Stiffness'),
                  joints=[node("revolute", "hinges", constraint_stiffness=240.0, enable_motor=1, max_motor_torque=1000000.0,
                               motor_speed=math.degrees(1.0))],
                  network=b.joint_lines("hinges", hinges, "hinges"), gravity=(0.0, 0.0, 0.0),
                  solver={"solverpasses": 16})


@sample("Robustness", "Bricard Linkage", SOURCE, frames=600)
def bricard_linkage(s):
    a, h = 2.0, 0.1
    origin = (-0.5 * a, 4.0, -0.5 * a)
    # The six corners of a cube the bars run along, in a skew hexagon (the sample's own list).
    vertices = [(0, 0, 0), (a, 0, 0), (a, a, 0), (a, a, a), (0, a, a), (0, 0, a)]
    b = Bodies(s.tag, {"collision_groupindex": 0})
    b.ground(20.0)
    b.stream("bars", b.box("bars", 1.0, 1.0, 1.0), f"""// Bar i runs along the edge from corner i to corner i + 1: the unit box scaled to half {num(0.5 * a + h)} along the
// edge and {num(h)} across it, centred on the edge. Bar 0 is static.
float a = {num(a)};
float h = {num(h)};
vector p1 = v@P;
vector p2 = point(0, "P", (@ptnum + 1) % 6);
vector d = p2 - p1;
v@scale = set(d.x != 0.0 ? 0.5 * a + h : h, d.y != 0.0 ? 0.5 * a + h : h, d.z != 0.0 ? 0.5 * a + h : h);
v@P = {{{', '.join(num(c) for c in origin)}}} + 0.5 * (p1 + p2);
if (@ptnum == 0) i@group_static = 1;
""", vertices, cd=(0.9, 0.6, 0.2), note="b3MakeBoxHull( 1.1, 0.1, 0.1 ) and its turns along the cube's edges; collision group -1: "
                                         "the bars never touch each other", collision_groupindex=-1)
    hinges = make_points(b.geo, "hinges", [(vertices, f"""// A hinge at each corner, between the bar ending there and the bar starting there. Its axis is perpendicular to
// both bars: the cube's y, z or x in turn.
vector axes[] = array({{0, 1, 0}}, {{0, 0, 1}}, {{1, 0, 0}}, {{0, 1, 0}}, {{0, 0, 1}}, {{1, 0, 0}});
s@name = sprintf("bars%d", @ptnum);
s@name_a = sprintf("bars%d", (@ptnum + 5) % 6);
p@orient = quaternion(dihedral({{0, 0, 1}}, axes[@ptnum]));
v@P += {{{', '.join(num(c) for c in origin)}}};
""")], lambda offset, number: "", "the cube's corners, where the hinges are")
    # Port notes: one bar is static, the other five hinged round a closed loop whose constraints are redundant. The
    # bars are one stream on the cube's six corners (an Add SOP): each bar's point reads the next corner. The sample
    # steps with 16 substeps: Constraint Iterations 16, which lets Constraint Stiffness 240 Hz stand. The angle and
    # separation readouts are not reproduced. The bars follow Box3D's (the sample stepped by a program linked with
    # Box3D) to 2 mm through frame 600.
    return finish(s, b, about="""Six bars in a closed loop joined by six hinges, one bar fixed above the ground. Counting the hinges says the loop
cannot move at all, yet it does, because the hinge axes are arranged so their constraints repeat each other. A
solver that is not robust to redundant joints makes it lock up or shake.""",
                  try_=TRY_NODE.format(kind='Revolute', what='change Constraint Stiffness'),
                  joints=[node("revolute", "hinges", constraint_stiffness=240.0)],
                  network=b.joint_lines("hinges", hinges, "hinges"), solver={"solverpasses": 16})
