"""Box3D's Issues samples (samples/sample_issues.cpp): scenes kept from bug reports."""

import math

import hou

from .common import Bodies, Every, finish, height_field, motion_locks, num, sample, vec
from .joints import node

SOURCE = "sample_issues.cpp"

# ConvexJitter's two hulls: the point sets in their source's axes (y and z swapped and scaled by 0.01 when used), the
# body positions (the same swap, plus 2 up) and rotations.
JITTER_STATIC = [(-44.8770714, -91.6598053, -1.92012548), (-92.5001831, 51.0151291, 15.8006573),
                 (-91.0282211, -9.44371605, 15.6148796), (90.2375641, 77.3870087, 15.9356089),
                 (-85.5353241, 91.3750992, -1.36629653), (88.9092178, -87.2975464, -1.86754704),
                 (83.7932816, -89.8572235, 15.4168339), (87.0243988, 88.9776535, -1.32423306),
                 (-91.6564941, -85.4949493, 15.3782759), (-90.2922516, -87.2074127, -1.92012548),
                 (-87.2944870, 89.9510498, 15.9215889), (79.2338104, 89.9690781, 15.9724140),
                 (-91.6744461, 81.0823212, -1.39959598), (90.3452759, -76.4459610, 15.4588966),
                 (-87.4021912, -89.2263107, 15.3677588), (76.3258057, 92.0059967, 1.82873762)]
JITTER_DYNAMIC = [(29.5, 17.1488495, 0.175081104), (29.5, -17.2990532, 0.125), (29.4840164, -17.3057766, 24.0200863),
                  (29.4840164, 17.1648350, 24.1781254), (-29.1345520, 17.5529804, 0.125),
                  (-29.1345520, 17.5529804, 23.7899799), (-29.1441040, 16.9679585, 24.375),
                  (-29.1345520, -17.2990532, 24.375), (-29.1345520, -17.2990532, 0.175081253),
                  (29.0720215, 17.5529785, 0.125), (29.0859070, 17.5629406, 23.8120594),
                  (29.1401348, -17.2990532, 24.375), (29.1123581, 16.9722290, 24.4027710),
                  (29.3944912, 17.2543602, 24.1206398), (-29.1345520, -17.2990532, 24.0759430),
                  (-29.1345520, -16.9722252, 24.4027710), (29.1123619, -16.9722271, 24.4027729),
                  (29.5, 17.3429642, 24.0)]


# GMod Wheel Stack's wheel: b3CreateHull of the vertices of its 37 piece hulls (s_metalWheel1Verts / Hulls in
# sample_issues.cpp), as Box3D builds it: these 64 points, printed by a program linked with Box3D to full float
# precision. The stack is that sensitive: rounded to 6 decimals, its faces change and it falls.
WHEEL_HULL = [
    (-0.49721697, -0.0847039968, -1.60001218e-05), (-0.000108003616, 0.0863350108, 0.497087955),
    (0.497002989, -0.0847039968, -2.89976597e-05), (-0.49721697, 0.0863349959, -1.60001218e-05),
    (0.497002989, 0.0863349959, -2.89976597e-05), (-0.000105001032, -0.0847039968, -0.497132987),
    (-0.000108003616, -0.0847039968, 0.497087955), (0.351408005, 0.0863349959, 0.351482987),
    (-0.351615012, 0.0863349959, -0.351534009), (-0.351617992, 0.0863349959, 0.351487011),
    (0.351404995, 0.0863349959, -0.351530999), (0.351402014, -0.0847039968, 0.351489007),
    (-0.351615012, -0.0847039968, -0.351534009), (-0.351617992, -0.0847039968, 0.351487011),
    (0.351404995, -0.0847039968, -0.351530999), (0.45916301, -0.0847039968, 0.190215006),
    (-0.459376007, 0.0863350108, -0.190259993), (0.190127, 0.0863349959, 0.459248006),
    (0.190130994, 0.0863349959, -0.459291995), (-0.190344006, 0.0863350108, 0.459246993),
    (-0.190340996, 0.0863350108, -0.459293008), (0.459163994, 0.0863349959, -0.190256998),
    (-0.459374011, 0.0863349959, 0.190219998), (-0.459376007, -0.0847039968, -0.190259993),
    (0.45916301, 0.0863350108, 0.190215006), (0.190130994, -0.0847039968, -0.459291995),
    (-0.190344006, -0.0847039968, 0.459246993), (-0.190340996, -0.0847039968, -0.459293008),
    (0.190127, -0.0847039968, 0.459248006), (0.459163994, -0.0847039968, -0.190256998),
    (-0.459374011, -0.0847039968, 0.190219998), (0.276071012, 0.0863349959, 0.413311005),
    (-0.487664998, 0.0863349959, -0.0970050022), (0.487453014, -0.0847039968, 0.0969519913),
    (-0.0970899984, 0.0863349959, 0.487536013), (-0.276288003, 0.0863349959, 0.413309008),
    (-0.413437992, 0.0863349959, -0.276203007), (0.0968730003, 0.0863349959, 0.487536013),
    (0.413224012, -0.0847039968, 0.276158988), (-0.276284993, 0.0863349959, -0.413354993),
    (-0.0970859975, 0.0863350108, -0.487581015), (-0.487664998, 0.0863349959, 0.0969569981),
    (0.0968680009, 0.0863350108, -0.487581998), (0.276066989, 0.0863349959, -0.413358003),
    (0.487452, 0.0863349959, -0.0970019996), (-0.413439989, 0.0863349959, 0.276156008),
    (0.413226008, 0.0863350108, -0.276199996), (-0.487664998, -0.0847039968, -0.0970050022),
    (0.487453014, 0.0863349959, 0.0969519913), (-0.0970899984, -0.0847039968, 0.487536013),
    (0.276071012, -0.0847039968, 0.413311005), (-0.276288003, -0.0847039968, 0.413309008),
    (-0.413437992, -0.0847039968, -0.276203007), (0.0968730003, -0.0847039968, 0.487536013),
    (-0.276284993, -0.0847039968, -0.413354993), (-0.0970859975, -0.0847039968, -0.487581015),
    (-0.487664998, -0.0847039968, 0.0969569981), (0.0968680009, -0.0847039968, -0.487581998),
    (0.276066989, -0.0847039968, -0.413358003), (0.487452, -0.0847039968, -0.0970019996),
    (-0.413439989, -0.0847039968, 0.276156008), (0.413226008, -0.0847039968, -0.276199996),
    (0.413224012, 0.0863349959, 0.276158988), (-0.000105001032, 0.0863350108, -0.497132987)
]


# s&box Ghost Collisions' floor as the sample's defaults make it (Fix Winding, Combine Chunks, Remesh with a 10 mm
# error, repeated): CreateFloorChunk's slabs, beams, chamfers and pits, welded and simplified by meshoptimizer into
# 100 vertices and 98 triangles (the sample's readout). Printed by a program holding the sample's floor code and
# meshoptimizer, vertices in metres (the source's inches times 0.0254) to full float precision; triangles index them
# in Box3D's winding.
FLOOR_VERTICES = [
    (-6.50239992, 0, -1.62559998), (-6.50239992, 0, 1.62559998), (-2.12089992, 0, -1.62559998),
    (-2.12089992, 0, 1.62559998), (6.50239992, 0, -1.62559998), (2.12089992, 0, -1.62559998),
    (2.12089992, 0, 1.62559998), (6.50239992, 0, 1.62559998), (-2.08279991, -0.0253999997, -1.62559998),
    (-2.08279991, -0.0253999997, 1.62559998), (-2.08279991, -0.609600008, -1.62559998),
    (-2.08279991, -0.609600008, 1.62559998), (-1.82879996, -0.609600008, -1.62559998),
    (-1.82879996, -0.0253999997, 1.62559998), (-1.82879996, -0.0253999997, -1.62559998),
    (-1.82879996, -0.609600008, 1.62559998), (-1.79069996, 0, -1.62559998), (-1.79069996, 0, 1.62559998),
    (-1.56209993, 0, 1.62559998), (-1.56209993, 0, -1.62559998), (-1.52399993, -0.0253999997, -1.62559998),
    (-1.52399993, -0.0253999997, 1.62559998), (-1.52399993, -0.609600008, -1.62559998),
    (-1.52399993, -0.609600008, 1.62559998), (-1.26999998, -0.609600008, -1.62559998),
    (-1.26999998, -0.0253999997, 1.62559998), (-1.26999998, -0.0253999997, -1.62559998),
    (-1.26999998, -0.609600008, 1.62559998), (-1.00329995, 0, -1.62559998), (-1.23189998, 0, -1.62559998),
    (-1.00329995, 0, 1.62559998), (-1.23189998, 0, 1.62559998), (-0.965200007, -0.0253999997, -1.62559998),
    (-0.965200007, -0.0253999997, 1.62559998), (-0.965200007, -0.609600008, -1.62559998),
    (-0.965200007, -0.609600008, 1.62559998), (-0.711199999, -0.609600008, -1.62559998),
    (-0.711199999, -0.609600008, 1.62559998), (-0.711199999, -0.0253999997, -1.62559998),
    (-0.711199999, -0.0253999997, 1.62559998), (-0.673099995, 0, -1.62559998), (-0.673099995, 0, 1.62559998),
    (-0.444499999, 0, -1.62559998), (-0.444499999, 0, 1.62559998), (-0.406399995, -0.0253999997, -1.62559998),
    (-0.406399995, -0.0253999997, 1.62559998), (-0.406399995, -0.609600008, -1.62559998),
    (-0.406399995, -0.609600008, 1.62559998), (-0.152400002, -0.609600008, -1.62559998),
    (-0.152400002, -0.609600008, 1.62559998), (-0.152400002, -0.0253999997, -1.62559998),
    (-0.152400002, -0.0253999997, 1.62559998), (-0.114299998, 0, -1.62559998), (-0.114299998, 0, 1.62559998),
    (0.114299998, 0, -1.62559998), (0.114299998, 0, 1.62559998), (0.152400002, -0.0253999997, -1.62559998),
    (0.152400002, -0.0253999997, 1.62559998), (0.152400002, -0.609600008, -1.62559998),
    (0.152400002, -0.609600008, 1.62559998), (0.406399995, -0.609600008, -1.62559998),
    (0.406399995, -0.609600008, 1.62559998), (0.406399995, -0.0253999997, -1.62559998),
    (0.406399995, -0.0253999997, 1.62559998), (0.444499999, 0, -1.62559998), (0.444499999, 0, 1.62559998),
    (0.673099995, 0, -1.62559998), (0.673099995, 0, 1.62559998), (0.711199999, -0.0253999997, -1.62559998),
    (0.711199999, -0.0253999997, 1.62559998), (0.711199999, -0.609600008, -1.62559998),
    (0.711199999, -0.609600008, 1.62559998), (0.965200007, -0.609600008, -1.62559998),
    (0.965200007, -0.609600008, 1.62559998), (0.965200007, -0.0253999997, -1.62559998),
    (0.965200007, -0.0253999997, 1.62559998), (1.00329995, 0, -1.62559998), (1.00329995, 0, 1.62559998),
    (1.23189998, 0, -1.62559998), (1.23189998, 0, 1.62559998), (1.26999998, -0.0253999997, -1.62559998),
    (1.26999998, -0.0253999997, 1.62559998), (1.26999998, -0.609600008, -1.62559998),
    (1.26999998, -0.609600008, 1.62559998), (1.52399993, -0.609600008, -1.62559998),
    (1.52399993, -0.0253999997, 1.62559998), (1.52399993, -0.0253999997, -1.62559998),
    (1.52399993, -0.609600008, 1.62559998), (1.79069996, 0, -1.62559998), (1.56209993, 0, -1.62559998),
    (1.79069996, 0, 1.62559998), (1.56209993, 0, 1.62559998), (1.82879996, -0.0253999997, -1.62559998),
    (1.82879996, -0.0253999997, 1.62559998), (1.82879996, -0.609600008, -1.62559998),
    (1.82879996, -0.609600008, 1.62559998), (2.08279991, -0.609600008, -1.62559998),
    (2.08279991, -0.609600008, 1.62559998), (2.08279991, -0.0253999997, 1.62559998),
    (2.08279991, -0.0253999997, -1.62559998)
]
FLOOR_TRIANGLES = [
    (0, 1, 2), (1, 3, 2), (4, 5, 6), (6, 7, 4), (8, 2, 3), (8, 3, 9), (10, 8, 9), (10, 9, 11), (12, 13, 14),
    (12, 15, 13), (12, 10, 15), (10, 11, 15), (16, 17, 18), (16, 18, 19), (14, 13, 17), (14, 17, 16), (20, 19, 18),
    (20, 18, 21), (22, 20, 21), (22, 21, 23), (24, 25, 26), (24, 27, 25), (24, 22, 27), (22, 23, 27), (28, 29, 30),
    (29, 31, 30), (26, 31, 29), (26, 25, 31), (32, 28, 30), (32, 30, 33), (34, 32, 33), (34, 33, 35), (36, 37, 38),
    (37, 39, 38), (34, 37, 36), (34, 35, 37), (40, 41, 42), (42, 41, 43), (38, 41, 40), (38, 39, 41), (44, 42, 45),
    (45, 42, 43), (46, 44, 45), (46, 45, 47), (48, 49, 50), (49, 51, 50), (48, 46, 49), (46, 47, 49), (52, 53, 54),
    (54, 53, 55), (50, 53, 52), (50, 51, 53), (56, 54, 57), (57, 54, 55), (58, 56, 59), (59, 56, 57), (60, 61, 62),
    (61, 63, 62), (58, 59, 61), (58, 61, 60), (64, 65, 66), (66, 65, 67), (62, 65, 64), (62, 63, 65), (68, 66, 69),
    (69, 66, 67), (70, 68, 69), (70, 69, 71), (72, 73, 74), (73, 75, 74), (72, 70, 73), (70, 71, 73), (76, 77, 78),
    (78, 77, 79), (74, 77, 76), (74, 75, 77), (80, 79, 81), (80, 78, 79), (82, 80, 81), (82, 81, 83), (84, 85, 86),
    (84, 87, 85), (82, 83, 87), (82, 87, 84), (88, 89, 90), (89, 91, 90), (86, 85, 89), (85, 91, 89), (92, 88, 90),
    (92, 90, 93), (94, 92, 95), (95, 92, 93), (96, 97, 98), (96, 98, 99), (96, 94, 97), (94, 95, 97), (99, 6, 5),
    (99, 98, 6)
]



def _jitter_hull(name, points, base, quat):
    """VEX for one ConvexJitter hull: its points swapped and scaled as the sample does, placed by the body's pose."""
    s = 0.01
    local = [(s * x, s * z, s * y) for x, y, z in points]
    pos = (s * base[0], s * base[2] + 2.0, s * base[1])
    return (f"vector {name}[] = array({', '.join(vec(p) for p in local)});\n"
            f"foreach (int i; vector p; {name}) {name}[i] = qrotate({vec(quat)}, p) + {vec(pos)};\n"
            f'hull_points("{name}", {name});\n')


@sample("Issues", "Crash", SOURCE, frames=240)
def crash(s):
    b = Bodies(s.tag)
    b.mesh("grid", [b.grid_mesh("grid", 20, 20, 2.0, offset=(0.0, -1.0, 0.0),
                                note="b3CreateGridMesh( 20, 20, 2 ) on a static body at (0, -1, 0): a flat 40 x 40 "
                                     "mesh at y = -1.")])
    b.stream("boxes", b.box("boxes", 0.5, 0.5, 0.5), "body({2, 4, 0}, identity);\nbody({-2, 4, 0}, identity);",
             cd=(0.9, 0.6, 0.2))
    return finish(s, b, about="""\
Two cubes 4 m apart welded together by a weld whose frames are at each cube's centre, so it pulls the
centres together: the cubes crash into each other, then fall onto a grid mesh as one. Adding this joint
mid-run once crashed Box3D.""",
                  ported="the sample adds the weld with its Add Joint button; here it is there from the start.",
                  joints=[node("weld", "pull_together")],
                  lines=[("boxes0", (2, 4, 0), "boxes1", (-2, 4, 0), "pull_together")])


@sample("Issues", "Multiple Prismatic", SOURCE, frames=240)
def multiple_prismatic(s):
    b = Bodies(s.tag)
    b.stream("boxes", b.box("boxes", 0.5, 0.5, 0.5), """\
// Six cubes in a column, each on a prismatic joint to the one below (the first to the world at the origin).
for (int i = 0; i < 6; ++i) body(set(0, 0.6 + 1.2 * i, 0), identity);
""", cd=(0.9, 0.6, 0.2))
    lines = [("" if i == 0 else f"boxes{i - 1}", (0, 1.2 * i, 0), f"boxes{i}", (0, 1.2 * i, 0), "sliders")
             for i in range(6)]
    return finish(s, b, about="""\
A column of six cubes, each sliding along x on the cube below (the first on the world), limited to
6 m either way, Constraint Stiffness 240. Gravity pulls across the sliders, so the column holds still.
The sample is for dragging the cubes with the mouse.""",
                  try_="push them: v {3, 0, 0} on one cube in boxes_points.",
                  joints=[node("prismatic", "sliders", constraint_stiffness=240.0, enable_limit=1,
                               lower_translation=-6.0, upper_translation=6.0)], lines=lines)


@sample("Issues", "Convex Jitter", SOURCE, frames=300)
def convex_jitter(s):
    b = Bodies(s.tag)
    b.ground(10.0)
    b.polygons("base", "// A static hull of 16 points from a game's level (b3CreateHull).\n"
               + _jitter_hull("base", JITTER_STATIC, (-459.292877, 217.398331, 1.00115335),
                              (0.0, -0.707106769, 0.0, 0.707106769)),
               cd=(0.55, 0.6, 0.65), active=0)
    b.polygons("crate", "// A dynamic hull of 18 points resting on it.\n"
               + _jitter_hull("crate", JITTER_DYNAMIC, (-402.321838, 157.310364, 16.8169250),
                              (0.0, -0.00152086187, 0.0, 0.999998868)),
               cd=(0.9, 0.6, 0.2), rollingresistance=0.1)
    return finish(s, b, about="""\
Two hulls from a game's level: a crate made of 18 points, nearly a box, resting on a static hull of
16 points. The crate used to jitter on it; it should settle and sleep.""")


@sample("Issues", "s&box mover", SOURCE, frames=240)
def sbox_mover(s):
    field = height_field(s.tag, 40, 40, (0.5, 1.0, 0.5), origin=(-10.0, 0.0, -10.0))
    b = Bodies(s.tag, {"fixedrotation": 0, "contactrecycling": 1})
    b.mesh("platform", """\
// b3CreatePlatformMesh( (0, 0.5, 0), 1, 2, 5 ) on a static body at the origin: a frustum 1 m high, 2 m across its
// top and 5 m across its base, sitting on the height field.
float ht = 1.0, hb = 2.5, hy = 0.5;
vector c = {0, 0.5, 0};
int p[] = points(array(set(ht, hy, ht) + c, set(-ht, hy, ht) + c, set(-hb, -hy, hb) + c, set(hb, -hy, hb) + c,
                       set(ht, hy, -ht) + c, set(-ht, hy, -ht) + c, set(-hb, -hy, -hb) + c, set(hb, -hy, -hb) + c));
int idx[] = array(0, 1, 3, 1, 2, 3, 0, 4, 1, 1, 4, 5, 0, 3, 7, 4, 0, 7,
                  4, 7, 5, 6, 5, 7, 1, 5, 2, 6, 2, 5, 3, 2, 7, 6, 7, 2);
for (int i = 0; i < len(idx); i += 3) tri("platform", p[idx[i]], p[idx[i + 1]], p[idx[i + 2]]);
""", cd=(0.55, 0.6, 0.65))
    b.stream("mover", b.box("mover", 0.25, 1.0, 0.25), "body({0, 3.5, 0}, identity);", cd=(0.9, 0.6, 0.2),
             note="b3MakeBoxHull( 0.25, 1, 0.25 ): a player-sized box that cannot turn and recycles no contacts",
             fixedrotation=1, contactrecycling=0)
    return finish(s, b, about="""\
A player body from the s&box game (a 2 m tall box that cannot turn, with contact recycling off) dropped
onto a platform mesh (a frustum 1 m high, 2 m across its top) standing on a flat height field. It lands on
the platform's top and stands there. The sample is for dragging the body over the platform's edges with
the mouse, where it once caught.""",
                  ported="the height field is a HeightField SOP on a Static Object (the collider0 node); the "
                         "sample's unused grid mesh is left out. It follows Box3D (a program linked with Box3D) to "
                         "1 mm on the platform, but stands 4 mm higher on the height field.",
                  try_="walk it off the edge: v {3, 0, 0} in mover_points. It slides off the top, down the slope "
                       "and stops on the field at x 3.1, as in Box3D.",
                  statics=[field])


@sample("Issues", "Capsule Mesh", SOURCE, frames=240)
def capsule_mesh(s):
    b = Bodies(s.tag, {"fixedrotation": 0, "contactrecycling": 1, "enablesleep": 1})
    b.stream("ground", b.box("ground", 50.0, 0.1, 50.0), "static_body({0, 0, 0}, identity);", cd=(0.35, 0.36, 0.38),
             note="b3MakeBoxHull( 50, 0.1, 50 ): a static slab, its top at y = 0.1")
    b.mesh_file("building", "building.obj", weld=0.002, offset=(0.0, 0.1, 0.0))
    b.stream("capsule", b.capsule("capsule", 0.5, 0.3), "body({0, 4, 10}, identity);", cd=(0.85, 0.3, 0.85),
             note="b3Capsule { (0, -0.5, 0), (0, 0.5, 0), 0.3 }: upright, never turning or sleeping, friction 0.3",
             fixedrotation=1, enablesleep=0, contactrecycling=0, friction=0.3)
    return finish(s, b, about="""\
A player controller's body, an upright capsule that cannot turn and never sleeps, dropped beside a
building mesh (building.obj) on a slab. It lands and stands. The sample is for dragging it into the
building with the mouse, where a capsule once caught on the mesh.
Box3D's OBJ loader reads only the file's triangles, so the building's quads and larger faces (1808 of
its 2289 faces) are not part of the mesh, as in Box3D.""",
                  ported="the building is building.obj read by a File SOP, its other faces dropped "
                         "(building_triangles) and its points welded within 2 mm (building_welded), as Box3D's "
                         "loader does. The OBJ is copied to examples/cache. It follows Box3D (a program linked with "
                         "Box3D) to 1 mm, dropped and walked in.",
                  try_="walk it in: v {0, 0, -6} in capsule_points. It slides into the building's front and stops "
                       "against it at z 4.82, as in Box3D.")


@sample("Issues", "s&box Ghost Collisions", SOURCE, frames=600)
def sbox_ghost_collisions(s):
    inch = 0.0254  # the sample works in s&box's inches
    half_width, half_height = 16.0 * inch, 36.0 * inch
    b = Bodies(s.tag, {"enablesleep": 1, "fixedrotation": 0, "gravityscale": 1.0, "ccdthreshold": -1.0,
                       "walkdirx": 1.0, "walkdirz": 1.0})
    b.slider("walk_speed_x", "Walk Speed X (inch/s)", 350.0, 100.0, 400.0,
             help_text="How fast the character walks along x, as the sample's slider. Live: read every step.")
    b.slider("walk_speed_z", "Walk Speed Z (inch/s)", 20.0, 10.0, 100.0,
             help_text="How fast the character walks along z, as the sample's slider. Live: read every step.")
    corners = ", ".join(vec(p) for p in FLOOR_VERTICES)
    index_lines, line = [], ""
    for index in (n for triangle in FLOOR_TRIANGLES for n in triangle):
        if len(line) + len(f"{index}, ") > 110:
            index_lines.append(line.rstrip())
            line = ""
        line += f"{index}, "
    index_lines.append(line.rstrip().rstrip(","))
    indices = "\n    ".join(index_lines)
    b.mesh("floor", f"""\
// The sample's floor, one static body: slabs and chamfered beams over pits, every walkable vertex at y = 0, simplified
// by meshoptimizer ({len(FLOOR_VERTICES)} vertices, {len(FLOOR_TRIANGLES)} triangles; FLOOR_VERTICES, FLOOR_TRIANGLES).
int p[] = points(array({corners}));
int idx[] = array(
    {indices});
for (int i = 0; i < len(idx); i += 3) tri("floor", p[idx[i]], p[idx[i + 1]], p[idx[i + 2]]);
""", cd=(0.55, 0.6, 0.65))
    volume = 8.0 * half_width * half_height * half_width
    b.stream("character", b.box("character", half_width, half_height, half_width),
             f"body(set(-3.5, {num(half_height + 0.1)}, 0.0), identity);", cd=(0.9, 0.6, 0.2),
             note="b3MakeBoxHull( 16, 36, 16 inches ): 500 kg, friction 0, gravity scale 2.03, never turning or "
                  "sleeping, safetyFactor 0.05 (ccdthreshold)",
             density=500.0 / volume, friction=0.0, bounce=0.0, gravityscale=2.03, ccdthreshold=0.05,
             fixedrotation=1, enablesleep=0)
    return finish(s, b, about="""\
A player body from the s&box game (a 72 inch tall, 16 inch wide box of 500 kg that cannot turn or sleep, with
friction 0 and s&box's gravity) walked back and forth by setting its velocity, as the game does, over a floor
modelled on a map that ghosted badly: concrete slabs and nine chamfered beams over 24 inch pits. Every walkable
vertex is at y = 0, so there is nothing to climb: any upward speed while it walks is a ghost collision from the
hull's speculative contacts with the geometry below the plane. It drops 0.1 m, lands, and then walks the floor
at a vertical velocity of 0: the sample counts a launch above 0.5 m/s, and Box3D counts none.""",
                  ported="""\
the sample's Step() is step_script in the DOP network (a SOP Solver before the Box3D Solver): it turns the walk
at x +-3.5 and z +-0.5 and sets the horizontal velocity, keeping the vertical, before each step. The walk
speeds are live sliders on the bodies object's Sample tab. The floor is the sample's default (Fix Winding,
Combine Chunks, Remesh at 10 mm) baked: the 98 triangles meshoptimizer leaves (FLOOR_VERTICES). The
checkboxes, the simplify settings, the launch markers and the counters are dropped. It follows Box3D (a
program linked with Box3D) to a micrometre over 900 steps, turns included.""",
                  try_="watch v.y in the bodies' character_points while it walks: it stays 0. Change the walk speeds "
                       "(the bodies object's Sample tab) while it runs.",
                  step=f"""\
// Step(): turn at the ends of the walk, set the horizontal velocity and keep the vertical.
if (s@name == "character0") {{
    if (@P.x > 3.5) f@walkdirx = -1.0; else if (@P.x < -3.5) f@walkdirx = 1.0;
    if (@P.z > 0.5) f@walkdirz = -1.0; else if (@P.z < -0.5) f@walkdirz = 1.0;
    float speed_x = chf("/obj/{s.tag}_bodies/walk_speed_x") * 0.0254;
    float speed_z = chf("/obj/{s.tag}_bodies/walk_speed_z") * 0.0254;
    v@v = set(f@walkdirx * speed_x, @v.y, f@walkdirz * speed_z);
}}""")


@sample("Issues", "GMod Wheel Stack", SOURCE, frames=600)
def gmod_wheel_stack(s):
    height = 0.171
    spacing, start = height + 0.006, 0.5 * height + 0.004
    b = Bodies(s.tag)
    b.ground(10.0)
    b.stream("wheels", b.hull("wheels", WHEEL_HULL, note="the wheel: one hull of 64 points (WHEEL_HULL)"), f"""\
// 30 wheels lying flat, stacked {num(spacing)} apart.
for (int i = 0; i < 30; ++i) body(set(0.0, {num(start)} + i * {num(spacing)}, 0.0), identity);
""", cd=(0.6, 0.62, 0.66))
    return finish(s, b, about="""\
30 metal wheels (1 m across, 17 cm thick) stacked flat, from a game prop. Each wheel is one hull of 64
points wrapped around its 37-piece convex decomposition: Box3D's comment says the single hull simulates
better. It settles leaning a little (the top wheel about 0.35 m off-centre after 5 s) and falls asleep
standing, as in Box3D.""",
                  ported="the sample's profile readout is dropped. Contact Stiffness 240 on the solver is the "
                         "sample's b3World_SetContactTuning; Box3D caps it at an eighth of the substep rate, 30 Hz "
                         "at one step of 4 substeps a frame, so here it is 30 either way.",
                  try_="raise Constraint Iterations on the Box3D Solver (Box3D's substeps): the 240 Hz then "
                       "takes effect.",
                  solver={"contactstiffness": 240.0, "contactdamping": 10.0, "contactpushspeed": 3.0})


@sample("Issues", "Restitution Overshoot", SOURCE, frames=600)
def restitution_overshoot(s):
    b = Bodies(s.tag, {"ccdthreshold": -1.0})
    b.stream("floor", b.box("floor", 0.375, 0.25, 0.375), "static_body({0, -0.25, 0}, identity);",
             cd=(0.55, 0.6, 0.65), note="a small static block, its top at y = 0, narrower than the box")
    b.stream("cube", b.box("cube", 0.5, 0.5, 0.5), "body({0, 10, 0}, identity);", cd=(0.9, 0.6, 0.2),
             note="bounce 1, ccdthreshold 0.1 (Box3D's safetyFactor)", bounce=1.0, ccdthreshold=0.1)
    return finish(s, b, about="""\
A cube with bounce 1 dropped from 10 m onto a block smaller than itself. It once gained energy and
bounced higher than it fell; now each bounce stays at or below 10 m (some height turns into spin).""",
                  ported="""\
the sample's height and energy readouts are dropped: watch the cube's height (its point's P.y)
against the 10 m it started from.""")


@sample("Issues", "Slide Twist Off Center Shape", SOURCE, frames=360)
def slide_twist_off_center_shape(s):
    b = Bodies(s.tag)
    b.ground(50.0)
    b.stream("plane", b.box("plane", 10.0, 0.5, 10.0), "static_body({0, 4, 0}, axis_angle({1, 0, 0}, radians(20.0)));",
             cd=(0.55, 0.6, 0.65), note="a static slope tilted 20 degrees")
    b.stream("box", b.shifted(b.box("box", 1.0, 0.5, 1.0), (1.0, 0.5, 1.0)), """\
// b3MakeOffsetBoxHull( 1, 0.5, 1, (1, 0.5, 1) ): the box's centre 1.5 m from the body's origin, which is placed so
// the box starts where Slide Twist's does, spinning at 25 rad/s about the slope's normal.
vector4 q = axis_angle({1, 0, 0}, radians(20.0));
vector offset = qrotate(q, {1, 0.5, 1});
int pt = body(set(-offset.x, 5.0 - offset.y, -offset.z), q);
setpointattrib(0, "w", pt, 25.0 * qrotate(q, {0, 1, 0}));
""", cd=(0.9, 0.6, 0.2), friction=0.3)
    return finish(s, b, about="""\
Slide Twist with the box's shape off its body's origin: a flat box spinning at 25 rad/s on a 20 degree
slope. The body's origin is not its centre of mass, so this checks the spin is about the right point:
it should behave as Slide Twist's box does.""")


@sample("Issues", "Huge Box", SOURCE, frames=300)
def huge_box(s):
    b = Bodies(s.tag)
    b.ground(400.0)
    b.stream("cube", b.box("cube", 100.0, 100.0, 100.0), "body({0, 100, 0}, axis_angle({0, 0, 1}, 0.2));",
             cd=(0.9, 0.6, 0.2), note="b3MakeCubeHull( 100 ): a 200 m cube, tilted 0.2 rad")
    return finish(s, b, about="""\
A 200 m cube (8e9 kg) standing tilted on one edge. Its inertia tensor once overflowed; it should tip
onto its face and settle like a small one.""")


@sample("Issues", "Heightfield", SOURCE, frames=300)
def heightfield(s):
    field = height_field(s.tag, 100, 100, (1.0, 1.0, 1.0))
    b = Bodies(s.tag)
    b.stream("cylinder", b.cylinder("cylinder", 20.0, 5.0, -10.0, 24), """\
// b3CreateCylinder( 20, 5, -10, 24 ): 20 m long and 10 across, centred on the body, tilted 45 degrees about x.
body({50, 20, 50}, axis_angle({1, 0, 0}, 0.25 * PI));
""", cd=(0.5, 0.75, 0.45))
    return finish(s, b, about="""\
A large tilted cylinder dropped on a flat height field (b3CreateGrid: 100 x 100 samples 1 m apart, its
corner at the origin). Its bounds cover more than 512 of the field's triangles, which once broke the
contact; it should land, roll onto its side and settle.""",
                  ported="the height field is a HeightField SOP on a Static Object (the collider0 node).",
                  statics=[field])


@sample("Issues", "Thin Wall Push Out", SOURCE, frames=240)
def thin_wall_push_out(s):
    b = Bodies(s.tag, {"enablesleep": 1})
    start_x = b.slider("start_x", "Start X", 0.2, -0.6, 0.6,
                       help_text="Where the mover starts across the wall (inside is -x), as the sample's slider. "
                                 "Restart to see it.")
    b.ground(20.0)
    b.stream("wall", b.box("wall", 0.1, 1.5, 2.0), "static_body({0, 1.5, 0}, identity);", cd=(0.55, 0.6, 0.65),
             note="a static wall 0.2 thick: the room is on its -x side")
    b.stream("mover", b.box("mover", 0.5, 0.5, 0.5), f"""\
// A 1 m box dragged into the wall: it starts overlapping it, Start X across (Start X on the Sample tab).
body(set({start_x}, 1.5, 0.0), identity);
""", cd=(0.9, 0.6, 0.2), note="friction 0, never sleeping", friction=0.0, enablesleep=0)
    # Sample::LockMotion( linearY, e_spinY ): a motion lock whose frame has z along the world y, locking that
    # position and the tilt about the frame's x and y, so the mover slides on the floor plane and turns about y.
    # Its anchor stays at the default Start X: with x and z free, only its height matters.
    spin_y = (-math.sin(math.pi / 4.0), 0.0, 0.0, math.cos(math.pi / 4.0))
    lines = [("", (0.2, 1.5, 0.0), "mover0", (0.2, 1.5, 0.0), "motionlock", spin_y)]
    return finish(s, b, about="""\
The quasi-static push-out idiom (Box3D issue 135): zero a body's velocity every step, so only the
contact's push moves it out of the wall. The mover starts 0.2 past the wall's middle, and Box3D pushes it
along the shorter way out, through the wall to the outside (x 0.6, in 1/3 s, as in Box3D) instead of back
into the room (x -0.6).
Box3D's comment: this is how the separating axis works, not a bug.""",
                  ported="""\
the velocity is zeroed by step_script in the DOP network (a SOP Solver before the Box3D Solver), as the
sample's Step() does before b3World_Step. Gravity is off; a Box3D Motion Lock holds the height and the
tilt (Sample::LockMotion with linearY and e_spinY). The readouts and the Reset button are dropped.""",
                  try_="set Start X (the bodies object's Sample tab) below 0 and restart: the mover goes back into "
                       "the room. Bypass step_script: it keeps the push's speed (0.43 m/s) and slides away.",
                  gravity=(0.0, 0.0, 0.0),
                  joints=[("box3d_motionlockconrel", "lock_floor_plane",
                           {"lock_x": 0, "lock_y": 0, "lock_z": 1, "lock_angular_xy": 1}, "motionlock")],
                  lines=lines,
                  step='if (s@name == "mover0") {\n    v@v = {0, 0, 0};\n    v@w = {0, 0, 0};\n}')


@sample("Issues", "Rolling Deck", SOURCE, frames=1200)
def rolling_deck(s):
    b = Bodies(s.tag, {"animated": 0, "contactrecycling": 1, "enablesleep": 1})
    recycling = b.toggle("deck_recycling", "Deck Recycling",
                         help_text="Let the deck's contacts be recycled, as the sample's checkbox (restart to see it).")
    b.stream("deck", b.box("deck", 2.0, 0.25, 10.0), f"""\
// A kinematic deck (active 0, animated 1) at the origin, still for 1 s, then rolling 8 degrees each way about x
// every 6 s, eased in over the first quarter roll: the sample's RollAngle at the step's end time.
float t = @Time - 1.0, period = 6.0, angle = 0.0;
if (t > 0.0) {{
    float ease = 1.0;
    if (t < 0.25 * period) {{
        float u = t / (0.25 * period);
        ease = u * u * (3.0 - 2.0 * u);
    }}
    angle = ease * 8.0 * PI / 180.0 * sin(2.0 * PI * t / period);
}}
int pt = static_body({{0, 0, 0}}, axis_angle({{1, 0, 0}}, angle));
setpointattrib(0, "animated", pt, 1);
setpointattrib(0, "contactrecycling", pt, {recycling});  // Deck Recycling on the Sample tab
""", cd=(0.44, 0.5, 0.56), note="b3MakeBoxHull( 2, 0.25, 10 ) on a kinematic body, friction 1", friction=1.0,
             animated=1)
    b.stream("crates", b.box("crates", 0.5, 0.5, 0.5), """\
// Two crates on the deck 8 m either side of the roll axis: the orange one recycles its contacts, the blue one not.
for (int i = 0; i < 2; ++i) {
    int pt = body(set(0.0, 0.75, i == 0 ? 8.0 : -8.0), identity);
    setpointattrib(0, "contactrecycling", pt, i == 0);
    setpointattrib(0, "Cd", pt, i == 0 ? {1, 0.55, 0} : {0.12, 0.56, 1});
}
""", note="friction 1, never sleeping", friction=1.0, enablesleep=0)
    return finish(s, b, about="""\
Two crates on a rolling deck, one each side of the roll axis. A recycled contact keeps the normal and
anchors it was made with, fixed in the world, while the bodies turn less than 10 degrees and stay within
the Contact Recycle Distance. A crate rolling with the deck would then move straight up and down instead
of along its arc and walk off across the deck. Box3D's fix is to turn recycling off on the deck, which
stops it for every body on it: both crates ride with the deck.""",
                  ported="""\
the deck is an animated piece (active 0, animated 1) posed by the sample's roll angle; contactrecycling
is the sample's enableContactRecycling. The readouts (normal error, slide) are dropped.""",
                  try_="turn Deck Recycling on (the bodies object's Sample tab) and restart: the orange crate "
                       "walks 0.7 m out across the deck in 20 s, as in Box3D; the blue one rides with it.")


@sample("Issues", "Turning Platform", SOURCE, frames=1200)
def turning_platform(s):
    b = Bodies(s.tag, {"animated": 0, "contactrecycling": 1, "enablesleep": 1})
    recycling = b.toggle("platform_recycling", "Platform Recycling",
                         help_text="Let the platform's contacts be recycled, as the sample's checkbox (restart to "
                                   "see it).")
    b.stream("platform", b.box("platform", 4.0, 0.25, 1.5), f"""\
// A kinematic platform (active 0, animated 1) at the origin spinning about y at a constant 0.12 rad/s.
int pt = static_body({{0, 0, 0}}, quaternion(0.12 * @Time, {{0, 1, 0}}));
setpointattrib(0, "animated", pt, 1);
setpointattrib(0, "contactrecycling", pt, {recycling});  // Platform Recycling on the Sample tab
""", cd=(0.44, 0.5, 0.56), note="b3MakeBoxHull( 4, 0.25, 1.5 ) on a kinematic body", animated=1)
    b.stream("boxes", b.box("boxes", 0.25, 0.25, 0.25), """\
// Two 25 kg boxes 1.75 m either side of the axis, started at the platform's speed so nothing slips: the orange
// one recycles its contacts, the blue one not.
vector omega = {0, 0.12, 0};
for (int i = 0; i < 2; ++i) {
    vector p = set(i == 0 ? -1.75 : 1.75, 0.5, 0.0);
    int pt = body(p, identity);
    setpointattrib(0, "v", pt, cross(omega, p));
    setpointattrib(0, "w", pt, omega);
    setpointattrib(0, "contactrecycling", pt, i == 0);
    setpointattrib(0, "Cd", pt, i == 0 ? {1, 0.55, 0} : {0.12, 0.56, 1});
}
""", note="density 200 (25 kg), never sleeping", density=200.0, enablesleep=0)
    return finish(s, b, about="""\
Two boxes on a platform turning slowly about the vertical. A recycled contact keeps its anchors in the
world orientation they were made with, so friction holds a box to the platform's speed at a point up to
10 degrees behind it on the arc, and the box would spiral outwards. Box3D's fix is to turn recycling off
on the platform, which stops it for both boxes: they stay put.""",
                  ported="""\
the platform is an animated piece (active 0, animated 1) turned by 0.12 rad/s times the time;
contactrecycling is the sample's enableContactRecycling. The readouts (radius, slide) are dropped.""",
                  try_="turn Platform Recycling on (the bodies object's Sample tab) and restart: the orange box "
                       "drifts 0.4 m outwards in 20 s, as in Box3D; the blue one stays.")


@sample("Issues", "Translation Locked Platform", SOURCE, frames=150)
def translation_locked_platform(s):
    hou.setFps(50)  # context->hertz = 50: one Box3D step a frame
    half_height, radius, platform_y = 0.05, 0.5, 2.0
    b = Bodies(s.tag, {"density": 2.5, "gravityscale": 1.0, "enablesleep": 0, "computemass": 1, "mass": 0.0})
    b.ground(20.0)
    b.stream("platforms", b.box("platforms", 2.0, half_height, 0.5), f"""\
// Two 1 kg platforms 0.1 m thick at y = {num(platform_y)} without gravity: the left one static, the right one
// dynamic and held by a motion lock (its position, and its tilt about x and y: it can turn only about z).
static_body(set(-3, {num(platform_y)}, 0), identity);
body(set(3, {num(platform_y)}, 0), identity);
""", cd=(0.55, 0.6, 0.65), note="density 2.5 (1 kg)", gravityscale=0.0)
    b.stream("spheres", b.sphere("spheres", radius), f"""\
// A 10 kg sphere 0.1 m above each platform.
for (int i = 0; i < 2; ++i) body(set(i == 0 ? -3 : 3, {num(platform_y + half_height + radius + 0.1)}, 0), identity);
""", cd=(0.9, 0.6, 0.2), note="mass 10 (b3Body_SetMassData; the inertia scaled with it)", computemass=0,
             mass=10.0)
    return finish(s, b, about=f"""\
Two 10 kg spheres dropped onto 1 kg platforms 0.1 m thick: the left platform is static, the right one
dynamic, its position locked and its tilt about x and y locked, free to turn only about z. Resting on
top, a centre is {num(platform_y + half_height + radius)} m up. The left sphere rests there; the right one
settles at 2.539, 1.1 cm into its platform, which sags 2 mm under it: a mass ratio of 10 against a body
held only by a joint is soft. Both as in Box3D.""",
                  ported="""\
Sample::LockMotion's motion lock (linear x, y and z, e_spinZ) is a Box3D Motion Lock with
Lock X / Y / Z and Lock Angular XY. The sample runs at 50 Hz: the scene is at 50 fps, one Box3D step
a frame, with gravity -20. The gap readouts are dropped: compare the spheres' P.y. It follows Box3D
(a program linked with Box3D) to 1 mm.""",
                  try_="raise the spheres' mass in spheres_points (100, 1000).",
                  gravity=(0.0, -20.0, 0.0),
                  joints=[("box3d_motionlockconrel", "lock_platform",
                           {"lock_x": 1, "lock_y": 1, "lock_z": 1, "lock_angular_xy": 1}, "motionlock")],
                  lines=motion_locks([("platforms1", (3.0, platform_y, 0.0))]))


@sample("Issues", "Bullet Thin Plate", SOURCE, frames=240)
def bullet_thin_plate(s):
    b = Bodies(s.tag, {"fastobject": 0, "enablesleep": 1, "rbdbullet_emit": 0})
    b.stream("hull_plate", b.shifted(b.box("hull_plate", 5.0, 0.0125, 0.5), (0.0, -0.0125, 0.0)),
             "static_body({0, 1, -1}, identity);", cd=(0.55, 0.6, 0.65),
             note="a static plate 2.5 cm thick, its top at its body's origin (y = 1)", friction=0.0)
    b.mesh("mesh_plate", [b.box_mesh("mesh_plate", (0.0, -0.0125, 0.0), (5.0, 0.0125, 0.5), offset=(0.0, 1.0, 1.0),
                                     note="The same plate as a box mesh (b3CreateBoxMesh( (0, -0.0125, 0), "
                                          "(5, 0.0125, 0.5) ) on a body at (0, 1, 1)).")], friction=0.0)
    b.stream("bullets", b.sphere("bullets", 0.01), """\
// One 1 cm sphere over each plate, fired down at 300 m/s and sideways at 30 (fastobject: Box3D's isBullet), and
// again every 60 frames: rbdbullet_emit 1 on frames 1, 61, 121, ... (Emit RBDs).
for (int i = 0; i < 2; ++i) {
    int pt = body(set(-4.0, 3.0, i == 0 ? -1.0 : 1.0), identity);
    setpointattrib(0, "v", pt, {30, -300, 0});
}
""", cd=(0.85, 0.45, 0.3), friction=0.0, fastobject=1, enablesleep=0, rbdbullet_emit=Every(60))
    return finish(s, b, about="""\
Two 1 cm spheres fired at 300 m/s (5 m a frame, 200 times their size) at plates 2.5 cm thick: a
box hull on the left and a box mesh on the right. Both should stop on top of their plate and slide off
its end. A new pair is fired every second.""",
                  ported="""\
the Box3D Solver SOP's Emit RBDs fires the pairs (the spheres' rbdbullet_emit is 1 every 60 frames).
The sample removes the last pair when it fires; here they fall on. Its count of shots that cross is
dropped: watch for a sphere below its plate before x = 5.""",
                  try_="fire faster: v in bullets_points (Box3D's Max Linear Speed of 400 m/s caps it).",
                  emit=True)


@sample("Issues", "Static Load", SOURCE, frames=240)
def static_load(s):
    b = Bodies(s.tag, {"enabled": 1, "awake": 1})
    drop = b.slider("drop_height", "Drop Height", 3.0, 0.0, 10.0,
                    help_text="How far above the plate box A starts, as the sample's slider. Restart to see it.")
    b.toggle("sleep_b", "B Asleep", True,
                       "On: plate B is put to sleep as A is dropped, as a settled game object would be (the sample's "
                       "checkbox). Restart to see it.")
    b.stream("wall", b.box("wall", 0.25, 4.0, 3.0), "static_body({-4.25, 4, 0}, identity);", cd=(0.55, 0.6, 0.65),
             note="the wall: a static body (the weld to it lives in the game's code)")
    b.stream("table", b.box("table", 4.0, 1.0, 2.0), "static_body({0, 2, 0}, identity);", cd=(0.35, 0.36, 0.38),
             note="C: the static table top, 8 x 2 x 4, its top at y = 3")
    b.stream("plate", b.box("plate", 1.5, 0.15, 1.0), "body({1.5, 3.15, 0}, identity);", cd=(0.4, 0.65, 0.9),
             note="B: a plate 3 x 0.3 x 2 resting on the table, density 1000")
    b.stream("box", b.box("box", 1.0, 1.0, 1.0), f"""\
// A: a 2 m box Drop Height above the plate, left out of the simulation (enabled 0) until the sample's DropA()
// makes it, after 10 steps (step_script).
int pt = body(set(1.5, 3.3 + {drop} + 1.0, 0.0), identity);
setpointattrib(0, "enabled", pt, 0);
""", cd=(0.9, 0.6, 0.2), note="A: a 2 m box, density 1000 (8000 kg)")
    dop, frames = finish(s, b, about="""\
The load a static table feels. Plate B (1800 kg) rests on table C, which a game welds to a wall; after
10 steps box A (8000 kg) drops 3 m onto it, and B is put to sleep just before, as a settled game object
would be. A lands on B, which wakes, and both come to rest on C. The sample plots the force on C and
of A on B: the impact spike, then the resting weight (98 kN).""",
                         ported="""\
A is in the scene from the start but disabled (enabled 0); step_script (in the DOP network, a SOP
Solver before the Box3D Solver) enables it and puts B to sleep (awake 0, when B Asleep is on) before the
step after frame 11, as the sample's DropA() after its 10th step. Box3D's hit events and the contact
impulses the sample sums are Impacts (the pieces' Add Impact Data, Impact Min Speed 1 for Box3D's hit
threshold): each record's impulse is a manifold point's normal impulse for the step, once for each body.
The plots, the Pause On Impact and Drop Again buttons and the Include B checkbox are dropped. Against
Box3D (the sample stepped by a program linked with Box3D) the bodies match to the micrometre until A
lands on frame 59, where A's records sum to Box3D's impulse of A on B (75439 N s). A lands flat, a tie
between contact points that the box hull's vertex order breaks: A comes to rest 0.24 m from where
Box3D's does (Box3D's own, its boxes built from the same points in another order, 0.3 m away) and all
are asleep on frame 165 (Box3D's 171).""",
                         try_="raise Drop Height on the bodies object's Sample tab: a harder landing, bigger impulses in "
                              "the pieces' Impacts data (the Details View or the Geometry Spreadsheet).",
                         solver={"impactminspeed": 1.0},
                         step=f"""\
// DropA(), after the sample's 10th step: A joins the simulation and B is put to sleep.
if (int(@Frame) == 12) {{
    if (s@name == "box0") i@enabled = 1;
    if (s@name == "plate0" && chi("/obj/{s.tag}_bodies/sleep_b")) i@awake = 0;
}}""")
    dop.node("pieces").parm("addimpact").set(1)
    return dop, frames
