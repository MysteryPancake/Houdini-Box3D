"""Box3D's Determinism samples (samples/sample_determinism.cpp, shared/determinism.c): the scenes the determinism checks
run, without the hash they print."""

from .benchmark import MESH_DROP_ATTRIBS, thin_box_drop, wave_drop_mesh
from .common import VEX_FUNCTIONS, Bodies, finish, height_field, num, rock_points, sample
from .human import Humans
from .ragdoll import RAGDOLL_PORTED, RAGDOLL_TRY, joint_attribs

SOURCE = "sample_determinism.cpp"

# shared/determinism.c / .h
GRID_SIZE = 15.0
RAGDOLL_GRID_COUNT = 2
RAGDOLL_GROUP_SIZE = 2


@sample("Determinism", "Falling Ragdolls", SOURCE, frames=600)
def falling_ragdolls(s):
    span = GRID_SIZE * RAGDOLL_GRID_COUNT
    half_rows = 4
    cell = GRID_SIZE / (2.0 * half_rows)
    b = Bodies(s.tag, joint_attribs())
    meshes, people = [], []
    for i in range(RAGDOLL_GRID_COUNT):
        for j in range(RAGDOLL_GRID_COUNT):
            n = i * RAGDOLL_GRID_COUNT + j
            at = (-0.5 * span + GRID_SIZE * (i + 0.5), 0.0, -0.5 * span + GRID_SIZE * (j + 0.5))
            note = f"On the static body at {at}" if n else "b3CreateGridMesh( 8, 8, 1.875 ) on a static body"
            meshes.append(b.grid_mesh(f"grid{n}", 2 * half_rows, 2 * half_rows, cell, offset=at,
                                      note=note + ": a flat 15 m square at y = 0."))
            meshes.append(b.torus_mesh(f"torus{n}", 16, 16, 0.25 * GRID_SIZE, 1.0, offset=at,
                                       note="b3CreateTorusMesh( 16, 16, 3.75, 1 ) on the same body: a ring standing "
                                            "in the xy plane, half under the floor."))
            # CreateGroup( i, j ): the group's two ragdolls 15 m up, 0.75 apart along x, its groupIndex i * 2 + j
            # (0 is no group, so the first group's bones can touch their own).
            x = -0.5 * span + GRID_SIZE * (j + 0.5)
            z = -0.5 * span + GRID_SIZE * (i + 0.5)
            for k in range(RAGDOLL_GROUP_SIZE):
                people.append(((x + 0.75 * k, 15.0, z), n))
    b.mesh("floors", meshes)
    crowd = Humans(b, people, friction_torque=5.0, hertz=1.0, damping_ratio=0.7)
    return finish(s, b, about=f"""\
{len(people)} ragdolls dropped from 15 m in {RAGDOLL_GRID_COUNT * RAGDOLL_GRID_COUNT} groups of {RAGDOLL_GROUP_SIZE}, \
one group over each of four 15 m floor meshes, each floor
with a ring mesh standing across it: they land on and around the rings and lie still. Friction motors of 5 N m,
1 Hz springs. The sample is a determinism check: once every body sleeps it hashes their transforms, which must
match on every platform and thread count.""",
                  ported=RAGDOLL_PORTED + """
The hash and the sleep step the sample prints are not reproduced: watch the ragdolls come to rest. They
follow Box3D's (shared/determinism.c run by a program linked with Box3D) to 1 mm while they fall; once
they land they part by up to 0.6 m, the same three coming to rest on the rings, and all sleep by
frame 400 (Box3D's step 298).""",
                  try_=RAGDOLL_TRY, joints=crowd.nodes(), lines=crowd.lines())


# CreateWavePile: a 5 x 5 grid of bodies, 4 layers.
WAVE_PILE_GRID = 5
WAVE_PILE_LAYERS = 4


@sample("Determinism", "Wave Pile", SOURCE, frames=400)
def wave_pile(s):
    count, spacing = 21, 1.7
    extent = 1.0 * (count - 1)
    # b3CreateWave( 21, 21, (1, 0.6, 1), 0.08, 0.06 ) on a static body at (-10, 0, -10), centring the field: heights
    # sin(2 pi 0.08 row) times sin(2 pi 0.06 column), at b3ComputeCosSin, times 0.6; rows run along z, columns along x.
    field = height_field(s.tag, count, count, (1.0, 0.6, 1.0), origin=(-0.5 * extent, 0.0, -0.5 * extent),
                         heights=VEX_FUNCTIONS + f"""\
int column = int(rint(@P.x + {num(0.5 * extent)})), row = int(rint(@P.z + {num(0.5 * extent)}));
@height = cossin(2.0 * PI * 0.08 * row)[1] * cossin(2.0 * PI * 0.06 * column)[1];
""")
    body_count = WAVE_PILE_LAYERS * WAVE_PILE_GRID * WAVE_PILE_GRID
    b = Bodies(s.tag, {"rollingresistance": 0.3})
    shapes = [("spheres", b.sphere("spheres", 0.5), "a sphere of radius 0.5", (0.8, 0.3, 0.4)),
              ("capsules", b.capsule("capsules", 0.3, 0.35), "b3Capsule { (0, -0.3, 0), (0, 0.3, 0), 0.35 }",
               (0.3, 0.7, 0.9)),
              ("boxes", b.box("boxes", 0.45, 0.3, 0.55), "b3MakeBoxHull( 0.45, 0.3, 0.55 )", (0.9, 0.6, 0.2)),
              ("rocks", b.hull("rocks", rock_points(0.55)), "b3CreateRock( 0.55 )", (0.6, 0.55, 0.5))]
    for k, (tag, shape, note, cd) in enumerate(shapes):
        b.stream(tag, shape, f"""\
// Bodies {k}, {k + 4}, {k + 8}, ... of the pile (the sample's index % 4 picks the shape): {WAVE_PILE_LAYERS} layers
// of a {WAVE_PILE_GRID} x {WAVE_PILE_GRID} grid {num(spacing)} apart, each body jittered by RandomVec3Uniform( -0.3,
// 0.3 ) and turned by RandomQuat(), the samples' generator from g_randomSeed 52977, run through every body.
int seed = 52977, index = 0;
for (int layer = 0; layer < {WAVE_PILE_LAYERS}; ++layer)
    for (int i = 0; i < {WAVE_PILE_GRID}; ++i)
        for (int j = 0; j < {WAVE_PILE_GRID}; ++j) {{
            vector jitter = random_vec3(seed, {{-0.3, -0.3, -0.3}}, {{0.3, 0.3, 0.3}});
            vector p = set({num(spacing)} * (i - 0.5 * {WAVE_PILE_GRID - 1}) + jitter.x,
                           2.5 + 1.6 * layer + 0.3 * jitter.y,
                           {num(spacing)} * (j - 0.5 * {WAVE_PILE_GRID - 1}) + jitter.z);
            vector4 q = random_quat(seed);
            if (index % 4 == {k})
                body(p, q);
            ++index;
        }}
""", cd=cd, note=f"{note}, rolling resistance 0.3")
    return finish(s, b, about=f"""\
{body_count} bodies (spheres, capsules, boxes and rocks in turn) dropped in {WAVE_PILE_LAYERS} jittered layers of \
{WAVE_PILE_GRID} x {WAVE_PILE_GRID} onto a
20 m wave height field, each turned at random. Rolling resistance 0.3 lets the pile come to rest
quickly. The sample is a determinism check: once every body sleeps it hashes their transforms.""",
                  ported="""\
the hash and the sleep step the sample prints are not reproduced: watch the pile settle. It
follows Box3D's (shared/determinism.c run by a program linked with Box3D) exactly while it falls
and to 2 cm on the first landings; then the tumbling pile parts (half the bodies end within 0.2 m of
Box3D's, ten over 1 m), at the same mean height to 1 cm, and all sleep by frame 275 (Box3D's 318).""",
                  try_="Rolling Resistance: the rollingresistance attribute on the streams (bodies object).",
                  statics=[field])


@sample("Determinism", "Mesh Drop", SOURCE, frames=300)
def mesh_drop(s):
    grid = 20
    b = Bodies(s.tag, MESH_DROP_ATTRIBS)
    wave_drop_mesh(b, 40)
    # CreateMeshDrop( world, origin 0 ): 0.5 * ( i - 0.5 * MESH_DROP_GRID_COUNT ) along x and z.
    thin_box_drop(b, grid, -0.25 * grid, 0.5)
    return finish(s, b, about=f"""\
{grid * grid} thin boxes thrown down from 5 m with random velocities onto a 40 m wave mesh. They do not
collide with each other, only with the mesh, and settle on it until all sleep. The sample is a
determinism check: once every body sleeps it hashes their transforms.""",
                  ported="""\
the hash and the sleep step the sample prints are not reproduced: watch the boxes settle. They
follow Box3D's (shared/stability.c run by a program linked with Box3D): half end within 0.2 mm of
Box3D's, the farthest 0.7 m, and all sleep by frame 221 (Box3D's 223).""")
