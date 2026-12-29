"""Box3D Solver SOP: the inner SOP-level DOP network (build_dops, FORCES subnet)."""

import hou

import b3d_hda
from b3d_hda import connect, find_parm, set_menu, set_named, set_parm, switch
from b3d_solver_activeage import build_active_age_dop
from b3d_solver_emit import build_emission, emission_objects
from b3d_solver_updates import build_constraint_updates
from b3d_notes import fit_note
from b3d_solver_ground import build_ground_dops
from b3d_solver_common import (
    COLLISION_SOURCE,
    COLLISION_TYPE,
    CONSTRAINT_RELOAD,
    CONSTRAINTS,
    EMIT,
    CONTEXT_GEOMETRY,
    create,
    DOP_COLLISION,
    DOP_CONSTRAINTS,
    DOP_PIECES,
    DOP_STATIC,
    FORCES,
    FORCES_NOTES,
    FORCES_OUTPUTS,
    OVERWRITE_FROM_SOP,
    PACKED_OBJECT,
    PIN_ATTRIB,
    SHAPE_CONVEX,
    RELATIONSHIPS,
    BODY_KINEMATIC,
    BODY_STATIC,
    STATIC_DATA,
    STATIC_NULL,
    USE_COLLISIONS,
)


def packed_object(dopnet, name, context_input, object_name):
    obj = create(dopnet, PACKED_OBJECT, name)
    set_named(obj, "objname", object_name)
    set_menu(obj, "geosource", CONTEXT_GEOMETRY[context_input])  # the SOP Path stays empty, as RBD Bullet Solver's
    set_named(obj, "usetransform", 0)  # SOP space, like RBD Bullet Solver
    # One hull per connected set, as RBD Bullet Solver sets bullet_groupconnected on its objects:
    # pieces sharing a `name` are packed together and must not merge into one hull.
    set_named(obj, "hullperconnected", 1)
    # The Packed Object's own default is RBD's (off); the SOP keeps the points' own v and w, as RBD Bullet Solver does.
    set_named(obj, "inheritvelocity", 1)
    return obj


def animate_collision(collision):
    """Collision Type on the asset drives the collision object: Animated or Deforming make it Kinematic (the solver
    moves each body to its new pose), Static leaves it Static. Animated bodies follow the source SOP in the solver
    (the Packed Object's SourceObject data, followSourceSops); Deforming reads the whole SOP every step (Overwrite
    Attributes from SOP and Read SOP Every Step), as the shapes change. All are the Packed Object's own parameters:
    the nested asset stays locked."""
    set_parm(collision, "initialstate", "custom")  # Body Type below is ours
    b3d_hda.menu_token_expr(find_parm(collision, "bodytype"), f'ch("../../{COLLISION_TYPE}") > 0', BODY_KINEMATIC,
                            BODY_STATIC)
    for name in (OVERWRITE_FROM_SOP, "reimportsop"):
        set_parm(collision, name, expr=f'ch("../../{COLLISION_TYPE}") == 2')


def build_dops(dopnet):
    # Emit RBDs: the pieces object carries the emitted pieces' render geometry from its creation frame.
    pieces = emission_objects(dopnet, packed_object(dopnet, "pieces", DOP_PIECES, "pieces"))

    # Collision: packed colliders as convex hulls unless a point sets bullet_georep. Collision
    # Type Animated / Deforming: Kinematic (the solver moves each body to its new pose) and the SOP re-imported
    # every step; Static: Static, imported once.
    collision = packed_object(dopnet, "collision", DOP_COLLISION, "collision")
    set_menu(collision, "defaultshape", SHAPE_CONVEX)
    animate_collision(collision)

    # Collide As Static Object: the Collision input, unpacked, as one Static Object (polygons become one mesh,
    # a height field a height field), static. Only Deforming rebuilds it every step. A Box3D Data after it takes
    # the collider's Material settings.
    static = create(dopnet, "staticobject", "collision_static")
    set_parm(static, "object_name", "collision")
    set_parm(static, "soppath", f"../../{STATIC_NULL}")
    set_parm(static, "animategeo", expr=f'ch("../../{COLLISION_TYPE}") == 2')
    static_data = create(dopnet, "box3d_data", STATIC_DATA)
    static_data.setInput(0, static)
    b3d_hda.set_operations(static_data, "initial")
    collider = switch(dopnet, "collision_source", [collision, static_data], f'ch("../../{COLLISION_SOURCE}")')

    # Constraints: every supported relationship, the network from the second context geometry,
    # attached to the pieces object as its ConstraintGeometry (as RBD Bullet Solver does), so the
    # constraints output can DOP Import it. Only the pieces go through it: the collision object
    # would get its own copy and every joint would be made twice. Anchors naming collision pieces
    # still resolve (piece names are looked up in every object).
    # Each one behind a Switch on its Enable toggle (use<name> on the asset): off, nothing is merged for it.
    rels = []
    # A Switch's inputs close up when input 0 is empty, so the "off" input is a Null: input 1 is the relationship.
    no_relationship = create(dopnet, "null", "no_relationship")
    for type_names, name in RELATIONSHIPS:
        rel = create(dopnet, type_names, name)
        rels.append(switch(dopnet, f"switch_use_{name}", [no_relationship, rel], f'ch("../../use{name}")'))
    rel_merge = create(dopnet, "merge", "relationships")
    connect(rel_merge, rels)
    # What a Constraint Network DOP does with Attach Internal Constraints to Object, without its Modify Data, which
    # sets two options we never read on the ConstraintGeometry every step and so copies the whole network each step
    # under the simulation cache: a SOP Geometry DOP named ConstraintGeometry, the relationships attached as its data.
    network = create(dopnet, "sopgeo", "constraint_geometry")
    connect(network, [pieces, rel_merge])
    set_named(network, "dataname", "ConstraintGeometry")
    set_parm(network, "soppath", expr=f'dopcontextgeo(".", {DOP_CONSTRAINTS})')
    # Reload from SOPs is Overwrite with SOP (Set Always), off by default (Set Initial), as RBD Bullet Solver's: the
    # constraints are read once, so an attribute that changes on the input afterwards only reaches the simulation
    # through Update from Input or Enable Attribute Update from SOPs. Never while emitting (as RBD Bullet Solver's):
    # reading the input again drops the emitted constraints. The asset greys the toggle out then, but one already on
    # would still apply.
    set_parm(network, "defaultparmop", expr=f'ch("../../{CONSTRAINT_RELOAD}") && !ch("../../{EMIT}")')
    # Used while the network's constraints input has points (npoints(opinputpath("..", i)) > 0, as RBD Bullet Solver).
    # Also while the pieces have a `__pin`, with nothing wired into Constraints: the solver adds the pins' lines to the
    # ConstraintGeometry, whose Glue, Hard and Soft data make them into joints (RBD Bullet Solver's pin solver makes its
    # own ConstraintGeometry). And while Overwrite with SOP is on with something wired into Constraints: an input
    # emptied during the simulation has to replace the constraints read before, as RBD Bullet Solver's does. With
    # nothing wired there is no network, so sticky collisions warn instead of writing lines the next step drops.
    constrained = switch(
        dopnet, "use_constraints", [pieces, network],
        f'npoints(opinputpath("..", {DOP_CONSTRAINTS})) > 0 || '
        f'haspointattrib(opinputpath("..", {DOP_PIECES}), "{PIN_ATTRIB}") || '
        f'(ch("../../{CONSTRAINT_RELOAD}") && !ch("../../{EMIT}") && '
        f'strlen(opinputpath("../..", {CONSTRAINTS})) > 0)')

    both = create(dopnet, "merge", "pieces_and_collision")
    connect(both, [constrained, collider])
    # Enable Collision Geometry on, and the collision input has points (as RBD Bullet Solver), or, as a Static Object,
    # primitives (a height field has no points).
    objects = switch(
        dopnet, "use_collision", [constrained, both],
        f'ch("../../{USE_COLLISIONS}") && if(ch("../../{COLLISION_SOURCE}"), '
        f'nprims(opinputpath("..", {DOP_STATIC})) > 0, npoints(opinputpath("..", {DOP_COLLISION})) > 0)')

    # Forces: a FORCES subnet (the asset's dive target) with PRESOLVE and POSTSOLVE outputs, run by
    # a Multiple Solver around the Box3D Solver: PRESOLVE, Box3D Solver, POSTSOLVE. POP forces
    # wired to PRESOLVE write `force`, which the solver applies and clears in the same step.
    forces = build_forces(dopnet)
    solver = create(dopnet, "box3d_solver", "box3d_solver")
    multi = create(dopnet, "multisolver", "multisolver")
    # Ground Collision: None, a Ground Plane or a Static Object, merged with the pieces (mutual affectors).
    with_ground = create(dopnet, "merge", "objects_and_ground")
    with_ground.setInput(0, objects)
    with_ground.setInput(1, build_ground_dops(dopnet))
    # Emit RBDs: the new pieces join before the step with Solve on Creation Frame (so forces act on them too), else
    # after it (b3d_solver_emit.py).
    emit_before, emit_after = build_emission(dopnet)
    connect(multi, [
        with_ground, emit_before, (forces, FORCES_OUTPUTS.index("PRESOLVE")), solver,
        (forces, FORCES_OUTPUTS.index("POSTSOLVE")),
        build_active_age_dop(dopnet, "pieces"),  # Add Active Age Attribute, Just Activated
        emit_after,
        build_constraint_updates(dopnet)])  # Enable Attribute Update from SOPs
    out = create(dopnet, "output", "output")
    out.setInput(0, multi)
    out.setDisplayFlag(True)
    return solver


# The DOP node marking a subnet output (DOP_SubNetOutput). Not "output": in DOPs that is the Output
# DOP that saves the simulation to disk.
SUBNET_OUTPUT_TYPE = "subnetoutput"


def build_forces(dopnet):
    """The FORCES DOP subnet: one subnet-output node per FORCES_OUTPUTS entry, named after it, its
    Output Index its position, with nothing wired in. The user wires POP forces and other
    microsolvers into them."""
    forces = create(dopnet, "subnet", FORCES)
    for child in forces.children():
        child.destroy()
    outs = []
    for i, name in enumerate(FORCES_OUTPUTS):
        out = create(forces, SUBNET_OUTPUT_TYPE, name)
        outs.append(out)
        set_parm(out, "outputidx", i)
    layout_forces(forces, outs)
    return forces


def layout_forces(forces, outs):
    """PRESOLVE on the left, POSTSOLVE on the right, each with its sticky note on its outer side;
    the subnet's inputs moved up out of the way."""
    # Node names are drawn to the right of a node, so the right-hand note sits further out.
    gap_left, gap_right, spacing = 1.0, 3.0, 6.0
    for i, out in enumerate(outs):
        out.setPosition(hou.Vector2(i * spacing, 0.0))
    for i, item in enumerate(forces.indirectInputs()):
        item.setPosition(hou.Vector2(i * 1.5, 4.0))
    for i, (out, text) in enumerate(zip(outs, FORCES_NOTES)):
        note = forces.createStickyNote(f"{out.name().lower()}_note")
        fit_note(note, 4.5, text)
        w, h = note.size()[0], note.size()[1]
        nw, nh = out.size()[0], out.size()[1]
        x = out.position()[0] - gap_left - w if i == 0 else out.position()[0] + nw + gap_right
        note.setPosition(hou.Vector2(x, out.position()[1] + nh / 2 - h / 2))
