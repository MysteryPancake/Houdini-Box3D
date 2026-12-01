"""Box3D's Robustness samples (samples/sample_robustness.cpp, shared/overflow_color.c)."""

from .common import Bodies, finish, sample

SOURCE = "sample_robustness.cpp"


@sample("Robustness", "HighMassRatio1", SOURCE, frames=600)
def high_mass_ratio_1(s):
    b = Bodies(s.tag)
    b.ground(50.0)
    b.stream("boxes", b.box("boxes", 1.0, 1.0, 1.0), """\
// Three pyramids of ten light boxes (density 1), each topped by a heavy box: density 100, 200, 300.
float extent = 1.0;
// Each pyramid is 55 boxes in rows of 10 down to 1: take the rows off the pyramid's own number until it falls inside one.
int j = @ptnum / 55, i = @ptnum % 55;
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
int i = 0, k = @ptnum;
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
float overlap = 0.25, extent = 0.5;
float fraction = 1.0 - overlap;
// Row i has baseCount - i boxes: take the rows off ptnum until it falls inside one.
int i = 0, k = @ptnum;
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
int ring = @ptnum / 5, slot = @ptnum % 5;
float thetaOffset = (ring & 1) ? PI / 5.0 : 0.0;
float theta = thetaOffset + 2.0 * PI * slot / 5.0;
v@P = set(ringRadius * cos(theta), half + 0.05 + 0.5 * ring, ringRadius * sin(theta));
v@Cd = hsvtorgb(set(ring / 5.0, 0.6, 0.95));
""", 25)
    # Port notes: the sample's overflow contact count is not shown.
    return finish(s, b, about="""\
A heavy post with 25 small boxes around it, all touching it from the first step. So many contacts on one body is
a special case for the solver. The pile should settle calmly.""")
