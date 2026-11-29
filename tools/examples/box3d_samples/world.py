"""Box3D's World samples (samples/sample_world.cpp): scenes built far from the world origin to show double precision.

Box3D's world positions are double. Each port builds its bodies about the origin and moves them to the sample's base
with a 64-bit P (Bodies.far), which the Box3D Packed Object and the solver keep in full: a 32-bit P would round
every body to the nearest metre at 1e7.
"""

from .benchmark import MESH_DROP_ATTRIBS, thin_box_drop, wave_drop_mesh
from .common import Bodies, finish, sample, vec
from .human import Humans
from .joints import node
from .ragdoll import RAGDOLL_PORTED, RAGDOLL_TRY, joint_attribs

SOURCE = "sample_world.cpp"

FRAME_IT = ("select the bodies object and press F in the viewport (with the mouse over it) to frame the scene, "
            "which sits {where} from the origin.")


@sample("World", "Far Stack", SOURCE, frames=300)
def far_stack(s):
    offset = 1.0e7  # m_offsetKilometers 10000, the double precision build's start
    b = Bodies(s.tag)
    b.ground(12.0, note="b3MakeBoxHull( 12, 1, 12 ) at base + (0, -1, 0): the static ground, its top at y = 0")
    b.stream("boxes", b.box("boxes", 0.5, 0.5, 0.5), """\
// Six unit boxes stacked from the ground, each skewed 2 cm along x the other way to the one below: a float build
// would drift rather than balance by luck.
for (int i = 0; i < 6; ++i)
    body(set(0.02 * (i & 1 ? 1.0 : -1.0), 0.5 + 1.0 * i, 0.0), identity);
""", cd=(0.9, 0.6, 0.2))
    b.far((offset, 0.0, 0.0))
    return finish(s, b, about="""\
A stack of six unit boxes, each skewed 2 cm the other way to the one below, on a ground box 10,000 km
along x. With double precision world positions it settles exactly as a stack at the origin does; a
float position there is a metre apart from the next, and the stack would snap to that grid and jitter.
The sample's buttons rebuild it at 0, 10, 100, 1000 or 10,000 km.""",
                  ported="""\
the bodies have a 64-bit P (an Attribute Cast and a Python SOP adding the offset in double, the
far_offset node), which the Box3D Packed Object and the solver keep. It matches Box3D's (the sample
built by a program linked with Box3D) to 0.1 mm at every frame and sleeps on frame 33 as Box3D's
does. The height readout is not drawn: the top box's P.y (5.492 in both) is it.""",
                  try_="another offset: far_offset's Python on the bodies object (0 for the origin). "
                       + FRAME_IT.format(where="10,000 km"))


@sample("World", "Far Motion Lock", SOURCE, frames=600)
def far_motion_lock(s):
    offset = 1.0e7  # m_offsetKilometers 10000, along x, y and z
    # (node, lock x, y, z, angular xy, the anchor on the box): line, plane, point at a corner, planar.
    presets = [("line", 1, 1, 0, 0, (0.0, 0.0, 0.0)), ("plane", 0, 1, 0, 0, (0.0, 0.0, 0.0)),
               ("corner", 1, 1, 1, 0, (0.5, 0.5, 0.5)), ("planar", 0, 0, 1, 1, (0.0, 0.0, 0.0))]
    b = Bodies(s.tag, {"enablesleep": 0})
    centres = [tuple(c - a for c, a in zip((-6.0 + 4.0 * i, 0.0, 0.0), local))
               for i, (*_, local) in enumerate(presets)]
    b.stream("boxes", b.box("boxes", 0.5, 0.5, 0.5), "// Four unit boxes, each held by its own motion lock.\n"
             + "".join(f"body({vec(c)}, identity);\n" for c in centres), cd=(0.9, 0.6, 0.2), note="no sleeping")
    b.far((offset, offset, offset))
    joints = [node("motionlock", name, lock_x=x, lock_y=y, lock_z=z, lock_angular_xy=r)
              for name, x, y, z, r, _ in presets]
    # Each lock from the world at its anchor (base + (-6 + 4 i, 0, 0)) to the box's point there.
    lines = [("", (-6.0 + 4.0 * i, 0.0, 0.0), f"boxes{i}", (-6.0 + 4.0 * i, 0.0, 0.0), name)
             for i, (name, *_) in enumerate(presets)]
    return finish(s, b, about="""\
Four boxes held by motion lock joints 10,000 km out along x, y and z, the joints' other body the world
origin, so each joint spans the whole distance. Left to right: on a line along z (it slides only
along z), on a plane (y held), at a point on its corner (it can only turn about it), and planar (z held,
turning only about z: it falls freely in x and y). A push of up to 2 N swings back and forth along x
and -z every step. Double precision keeps each lock's anchors exact, so their error stays at solver
noise: a float subtraction there would let gravity sag the boxes by up to half a metre.""",
                  ported="""\
the boxes and the joint network have a 64-bit P (the far_offset nodes), which the Box3D Packed Object,
the Constraint Network and the solver keep; the locks go to the world at their anchor, as Box3D's go
to a body at the origin. The push is a step script writing force (2 cos(step / 60) along x and -z),
the sample's b3Body_ApplyForceToCenter before each step. Every box follows Box3D's (the sample run by a
program linked with Box3D) to 1 micrometre through frame 600. The lock error readout is not drawn:
the held boxes' P stay on their lines and planes (within 0.1 mm in y, as Box3D's).""",
                  try_="lock and unlock axes on the line, plane, corner and planar nodes (live). "
                       + FRAME_IT.format(where="17,000 km"),
                  joints=joints, lines=lines,
                  step="// m_stepIndex counts the Step() calls before this one: frame F's step is call F - 2.\n"
                       "float push = 2.0 * cos((@Frame - 2) / 60.0);\nv@force = set(push, 0, -push);")


@sample("World", "Far Pyramid", SOURCE, frames=600)
def far_pyramid(s):
    offset, count = 1.0e7, 40
    b = Bodies(s.tag)
    b.ground(400.0, note="b3MakeBoxHull( 400, 1, 400 ) at base + (0, -1, 0)")
    b.stream("boxes", b.box("boxes", 0.5, 0.5, 0.5), f"""\
// A pyramid of unit boxes, {count} on the bottom row: {count * (count + 1) // 2} bodies.
float h = 0.5, shift = h;
for (int i = 0; i < {count}; ++i) {{
    float y = (2.0 * i + 1.0) * shift;
    for (int j = i; j < {count}; ++j) {{
        float x = (i + 1.0) * shift + 2.0 * (j - i) * shift - h * {count};
        body(set(x, y, 0.0), identity);
    }}
}}
""", cd=(0.9, 0.6, 0.2), note="density 100", density=100.0)
    b.far((offset, 0.0, 0.0))
    return finish(s, b, about=f"""\
A pyramid of {count * (count + 1) // 2} unit boxes ({count} on the bottom row) built 10,000 km along x. It
stands as the same pyramid does at the origin: the contact solver works on positions relative to
each body, which double precision world positions keep exact.""",
                  ported="the bodies have a 64-bit P (the far_offset node), which the Box3D Packed Object and the "
                         "solver keep. It matches Box3D's (the sample built by a program linked with Box3D) to 0.1 mm "
                         "at every frame and sleeps on frame 103 as Box3D's does.",
                  try_=FRAME_IT.format(where="10,000 km"))


@sample("World", "Far Ragdolls", SOURCE, frames=480)
def far_ragdolls(s):
    count, offset = 20, 1.0e6  # m_offsetKilometers 1000, along x
    b = Bodies(s.tag, joint_attribs())
    b.mesh("grid", [b.grid_mesh("grid", 20, 20, 1.0, offset=(0.0, -1.0, 0.0),
                                note="b3CreateGridMesh( 20, 20, 1 ) on a static body at base + (0, -1, 0): a flat "
                                     "20 x 20 mesh 1 m below the base.")])
    # Ragdoll i at base + (0.15 (i - 10), 2 + 0.25 i, 0.15 (10 - i)): a rising diagonal line, its groupIndex i.
    people = [((0.15 * (i - 0.5 * count), 2.0 + 0.25 * i, 0.15 * (0.5 * count - i)), i) for i in range(count)]
    crowd = Humans(b, people, friction_torque=10.0, hertz=0.5, damping_ratio=0.7)
    b.far((offset, 0.0, 0.0))
    return finish(s, b, about=f"""\
{count} ragdolls dropped in a rising diagonal line onto a grid mesh 1000 km along x: they fall one
after another into a heap. Friction motors of 10 N m and soft springs (0.5 Hz). The joints hold
their bones together there as at the origin: each joint works on its anchors relative to its bodies.""",
                  ported=RAGDOLL_PORTED + """
The bodies and the joint network have a 64-bit P (the far_offset nodes on the bodies and network
objects), which the Box3D Packed Object, the Constraint Network and the solver keep: the scene
moves exactly as it does with far_offset at 0, as Box3D's does at 1000 km and at the origin. The
ragdolls start 0.15 m apart, overlapping their neighbours, and the bodies are made bone by bone, not
ragdoll by ragdoll as in Box3D, so their contacts are solved in another order from the first step:
the heap parts from Box3D's (a program linked with Box3D), half its bones coming to rest over 0.6 m
from Box3D's, each bone as far from its parent as in Box3D to 2 cm.""",
                  try_=RAGDOLL_TRY + " " + FRAME_IT.format(where="1000 km"), joints=crowd.nodes(),
                  lines=crowd.lines())


@sample("World", "Far Mesh Drop", SOURCE, frames=360)
def far_mesh_drop(s):
    grid, offset = 20, 1.0e6  # m_offsetKilometers 1000, along x and z
    b = Bodies(s.tag, MESH_DROP_ATTRIBS)
    wave_drop_mesh(b, 40)
    thin_box_drop(b, grid, -0.25 * grid, 0.5)
    b.far((offset, 0.0, offset))
    return finish(s, b, about=f"""\
The Mesh Drop determinism scene 1000 km out along both x and z: {grid * grid} thin boxes thrown down with
random velocities onto a 40 m wave mesh, colliding with the mesh only. Continuous collision and the
contact solver work relative to each body, so the boxes settle as they do at the origin. The sample
reports a failure if any body still moves after 300 steps.""",
                  ported="""\
the boxes and the mesh have a 64-bit P (the far_offset node), which the Box3D Packed Object and the
solver keep; the mesh's triangles are made relative to its first point. The boxes land exactly as
in Determinism / Mesh Drop (the same scene at the origin) and all sleep by frame 221 (Box3D's 223,
at the origin too). The failure readout is not drawn: every box is asleep (v and w 0) by frame 300.""",
                  try_=FRAME_IT.format(where="1000 km"))
