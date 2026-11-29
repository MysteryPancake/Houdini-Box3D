"""Box3D's Determinism samples (samples/sample_determinism.cpp, shared/determinism.c): the scenes the determinism checks
run, without the hash they print."""

from .common import Bodies, finish, sample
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
