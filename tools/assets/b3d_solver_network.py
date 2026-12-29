"""Box3D Solver SOP: the inner SOP network (input preparation, scaling, start-frame switches, build_network)."""

import hou

import b3d_hda
import b3d_prepare
from b3d_hda import (AssetError, channel_reference, connect, find_node, find_tuple, layout, own_expression, set_menu,
                     set_named, set_operation, set_parm, switch, warn, wrangle)
from b3d_layouts import DOP_LAYOUT, SOLVER_LAYOUT
from b3d_solver_activeage import build_active_age_sop, build_age_sop, build_constraint_age_sop
from b3d_solver_breaks import add_break_entries
from b3d_solver_common import (
    COLLISION,
    COLLISION_SOURCE,
    COLLISION_TYPE,
    CONSTRAINTS,
    CONSTRAINTS_TOGGLES,
    copy_attributes,
    create,
    dop_import,
    DOP_COLLISION,
    DOP_CONSTRAINTS,
    DOP_PIECES,
    DOP_STATIC,
    DOP_WORLD_SCALE,
    EMIT,
    GEO,
    IMPACTS,
    INPUT_COLORS,
    NULL_COLORS,
    OVERWRITE_ATTRIBS,
    POINTS_KEEP,
    POINTS_TOGGLES,
    PROXY,
    RELATIONSHIPS,
    GUIDE_GEO,
    SHAPES_COLOR,
    SHAPES_DATA,
    SHAPES_TOGGLE,
    GROUND_OBJECT,
    SHADE_GROUND,
    SHOW_COLLISION,
    SHOW_COLLISION_SHAPES,
    SHOW_CONSTRAINTS,
    FALSE_COLOR_MODE,
    FALSE_COLOR_ATTRIB,
    SHOW_IMPACTS,
    CONTACTS_TOGGLE,
    CONTACTS_DATA,
    CONTACT_NORMAL_LENGTH,
    CONTACT_BY_IMPULSE,
    CONTACT_IMPULSE_SCALE,
    SHOW_GUIDES,
    GUIDE_RADIUS,
    COLLISION_COLOR,
    SHOW_GROUND,
    VISUALIZE,
    USE_GROUND,
    REPLICATE,
    STATIC_NULL,
    switch_on_spare_input,
    START_FRAME,
    ATTRIBS_TO_COPY,
    TRANSFER_ATTRIBUTES,
    TRANSFER_TO,
    USE_COLLISIONS,
    WORLD_SCALE,
    WORLD_SCALE_TOGGLE,
)
from b3d_solver_emit import (EMIT_ATTRIB, emit_constraints, emit_pieces, emit_render, replicate_points,
                             replicate_render, replicate_source)
from b3d_solver_ground import build_ground_sops
from b3d_solver_dops import build_dops


INPUT_NULLS = ["IN_geometry", "IN_constraints", "IN_proxy", "IN_collision"]
START_FRAME_EXPR = f'ch("../{START_FRAME}")'  # the asset's Start Frame, from a node directly inside it

# Input preparation (b3d_prepare.py, shared with Box3D Configure): pack mode for what is simulated,
# collision mode for the collision, names mode for the Geometry / Proxy outputs. The rest and the
# orient / pscale / scale bake happen in the Box3D Packed Objects, as in RBD Bullet Solver.
PACK_TRANSFER_ATTRIBS = "v w active animated deforming"  # onto assembled pieces' points


def prepare_input(sub, src, name, pack, collision=False):
    """b3d_prepare.prepare_input as this asset uses it, with RBD Bullet Solver's Assemble settings:
    Create Path Attribute on, Path Attribute op:<assemble>/pack when packing (Housekeeping,
    Collisions), v w transferred in names mode (Housecleaning). Packed pieces also keep the emit flag
    while Emit RBDs is on, and the attributes listed in Override Attributes from SOP. Assembled colliders
    take no point attributes (Collisions): an `active` among them would make the collider fall."""
    if pack:
        transfer = ""
        if not collision:
            transfer = (f'{PACK_TRANSFER_ATTRIBS}`ifs(ch("../../{EMIT}"), " {EMIT_ATTRIB}", "")` '
                        f'`chs("../../{OVERWRITE_ATTRIBS}")`')
        parms = {"createpath": 1, "path": b3d_prepare.PACK_PATH, "transfer_attributes": transfer}
    else:
        parms = {"createpath": 1, "transfer_attributes": "v w"}
    return b3d_prepare.prepare_input(sub, src, name, pack, assemble_parms=parms, collision=collision)


# The collision's rest from the start frame (input 1: the prepared collision there), as RBD Bullet
# Solver's collision repack does with a Time Shift: restxform stays the starting transform while an
# animated collider is re-imported every step, and orient is the rotation since (row-normalised
# rotations, mirrors flipped, as the solver splits packed matrices). Matched by name, else by number.
COLLISION_REST_VEX = """\
int rp = findattribval(1, "point", "name", s@name);
if (rp < 0) rp = i@ptnum;
int now[] = pointprims(0, i@ptnum);
int was[] = pointprims(1, rp);
if (len(now) != 1 || len(was) != 1) return;
// Both read as 4x4 first: matrix3(primintrinsic(...)) picks primintrinsic()'s matrix3 overload,
// which reads nothing from this 4x4 intrinsic.
matrix rest = primintrinsic(1, "packedfulltransform", was[0]);
matrix current = primintrinsic(0, "packedfulltransform", now[0]);
matrix3 m[] = array(matrix3(rest), matrix3(current));
matrix3 r[];
foreach (matrix3 a; m) {
    vector x = normalize(set(a.xx, a.xy, a.xz));
    vector y = normalize(set(a.yx, a.yy, a.yz));
    vector z = normalize(set(a.zx, a.zy, a.zz));
    if (determinant(a) < 0) z = -z;
    push(r, set(x, y, z));
}
4@restxform = rest;
v@pivot = point(1, "P", rp);
p@orient = quaternion(transpose(r[0]) * r[1]);
"""

# Solve on Creation Frame, as RBD Bullet Solver: solvefirstframe on the Solver tab drives the pieces' Packed Object,
# collision_solvefirstframe (Advanced > Collision, following the first by default) the collider's.
SOLVE_FIRST = "solvefirstframe"
COLLISION_SOLVE_FIRST = "collision_solvefirstframe"
SOLVE_FIRST_PARM = "solvefirstframe"  # the Box3D Packed Object's Solve on Creation Frame (Empty Object's)

# Export Broken Constraints (RBD Bullet Solver's constraint_keepbroken): off, broken constraints are
# removed from the constraints output.
KEEP_BROKEN = "constraint_keepbroken"

# Constraint points anchored to the world (no piece name) keep their imported position.
RESET_ANCHORS_VEX = "v@P = point(1, \"P\", i@ptnum);"

# Every primitive removed, its points kept: an Add SOP's Delete Geometry But Keep the Points (one
# bulk delete; removeprim per primitive is far slower on many pieces). The wrangle is the fallback
# when no such toggle is found.
POINTS_ONLY_PARM = "keep"  # Add SOP's Delete Geometry But Keep the Points
POINTS_ONLY_VEX = "removeprim(0, i@primnum, 0);"

# World Scale (RBD Bullet Solver's usescale / Bullet World Scale): the inputs are scaled by it for the
# simulation and every output scaled back, so pieces far from about 1 unit simulate at a size Box3D
# is tuned for. Lengths and speeds among the solver's and Box3D Data's settings follow it
# (SCALED_SETTINGS), densities by its cube, so masses stay the same. (The pieces' Air Density and Max Wind Speed
# are not among them: the solver reads those, point attributes and Box3D Data's alike, through its World Scale.)
SCALE_FACTOR = f'if(ch("../{WORLD_SCALE_TOGGLE}"), ch("../{WORLD_SCALE}"), 1)'  # from a node inside the asset
SCALE_ACTIVE = f'if(ch("../{WORLD_SCALE_TOGGLE}"), ch("../{WORLD_SCALE}") != 1, 0)'  # switches: input 1 when scaling
# (inner node relative to the asset, parameter tuple, power of the scale it follows).
SCALED_SETTINGS = [("dopnet/box3d_solver", n, 1) for n in
                   ("gravity", "maxlinearspeed", "contactpushspeed", "bouncethreshold",
                    "contactrecycledistance", "impactminspeed", "groundsize", "ambientwind")] + \
    [("dopnet/pieces", "density", -3)] + \
    [("dopnet/pieces", n, 1) for n in ("sleepthreshold", "tangentvelocity")] + \
    [("dopnet/collision", "tangentvelocity", 1), ("dopnet/collision_static_data", "tangentvelocity", 1),
     ("dopnet/ground_data", "tangentvelocity", 1)]
# (The collider's density and sleep threshold are not promoted: it is never dynamic.)

# World Scale on joints: the power of the scale each inner relationship setting follows. Masses stay
# the same, so lengths, linear speeds and forces follow the scale and torques its square, while
# angles, Hz and ratios keep their values. Float primitive attributes multiply these settings, so
# they follow too. Every float setting of Box3D's nodes is listed (the build fails otherwise), so a new
# setting in Box3DJoints.h needs a power here.
JOINT_SCALE_POWERS = {name: power for power, names in (
    (1, ("restlength", "min_length", "max_length", "lower_translation", "upper_translation",
         "target_translation", "lower_suspension_limit", "upper_suspension_limit", "linear_velocity",
         "force_threshold", "max_motor_force", "max_tension_force", "max_compression_force",
         "max_velocity_force", "max_spring_force")),
    (2, ("torque_threshold", "max_motor_torque", "max_velocity_torque", "max_spring_torque", "max_torque",
         "max_spin_torque", "max_steering_torque")),
    (0, ("constraint_stiffness", "constraint_damping_ratio", "stiffness", "damping_ratio", "linear_stiffness",
         "linear_damping_ratio", "angular_stiffness", "angular_damping_ratio", "target_rotation", "cone_angle", "cone_angle_y",
         "lower_twist_angle", "upper_twist_angle", "motor_velocity", "target_angle", "lower_angle",
         "upper_angle", "motor_speed", "angular_velocity", "suspension_stiffness", "suspension_damping_ratio",
         "spin_speed", "steering_stiffness", "steering_damping_ratio", "target_steering_angle",
         "lower_steering_limit", "upper_steering_limit")),
) for name in names}
# Motor Speed is degrees per second on a revolute joint, units per second on these.
JOINT_SCALE_BY_NODE = {("prismatic", "motor_speed"): 1, ("distance", "motor_speed"): 1}
# SideFX's nodes: only what the solver reads with a length or force in it. Glue's strength is an
# impulse; Spring's is Hooke's k, force per length, so it stays.
SIDEFX_SCALE_POWERS = {"glue": {"strength": 1}, "hard": {"restlength": 1}, "spring": {"restlength": 1},
                       "soft": {"restlength": 1}}
# The constraint input: the attributes that replace a setting instead of multiplying it (vectors), and
# the rest length the solver measured for a distance joint (auto_restlength, -1 = none yet).
SCALE_CONSTRAINTS_VEX = """\
float s = chf("scale");
if (hasprimattrib(0, "linear_velocity")) {
    vector lv = prim(0, "linear_velocity", i@primnum);
    setprimattrib(0, "linear_velocity", i@primnum, lv * s);
}
if (hasprimattrib(0, "auto_restlength")) {
    float r = prim(0, "auto_restlength", i@primnum);
    if (r >= 0) setprimattrib(0, "auto_restlength", i@primnum, r * s);
}
"""
# The pieces after packing (the Transform scaled P, v and the packed transforms, not w: an angular velocity does not
# change with the size): Bullet's scale_density_and_attribs (density / s^3, the speed and accel limits by s, which the
# solver does as it reads them), plus the hand-set shape sizes, the sleep threshold and the conveyor velocity. What a
# POP may write each step (force, torque, the drag, speed limits and wind) stays in the scene's units, and the Box3D
# Solver's World Scale parameter scales it as it reads it. Vectors are read and set again: a float given to
# setpointattrib's "mult" multiplies only a vector's first component, and a vector given to it multiplied an
# impact's `position` by the cube of the scale as well.
SCALE_ATTRIBS_VEX = """\
float s = chf("scale");
if (haspointattrib(0, "density")) setpointattrib(0, "density", i@ptnum, 1 / pow(s, 3), "mult");
foreach (string n; {"bullet_radius", "bullet_length", "sleepthreshold"})
    if (haspointattrib(0, n)) setpointattrib(0, n, i@ptnum, s, "mult");
foreach (string n; {"bullet_primS", "bullet_primT", "tangentvelocity"})
    if (haspointattrib(0, n)) {
        vector q = point(0, n, i@ptnum);
        setpointattrib(0, n, i@ptnum, q * s);
    }
"""
# Outputs scaled back (chf("scale") is 1 / World Scale): Bullet's scale_simpoints, scale_attribs and
# scale_impacts. Joint feedback: force and distance scale with length, torque with its square.
UNSCALE_POINTS_VEX = """\
float s = chf("scale");
v@P *= s;
// Not v@pivot / v@v: a binding creates its attribute even where it is never reached. Vectors are read and set
// again, not multiplied in place (see SCALE_ATTRIBS_VEX).
foreach (string n; {"pivot", "v"})
    if (haspointattrib(0, n)) {
        vector q = point(0, n, i@ptnum);
        setpointattrib(0, n, i@ptnum, q * s);
    }
"""
UNSCALE_CONSTRAINTS_VEX = """\
float s = chf("scale");
foreach (string n; {"force", "distance", "current_length", "current_translation", "current_speed",
                    "motor_force", "impact"})
    if (hasprimattrib(0, n)) setprimattrib(0, n, i@primnum, s, "mult");
foreach (string n; {"torque", "motor_torque", "spin_torque"})
    if (hasprimattrib(0, n)) setprimattrib(0, n, i@primnum, s * s, "mult");
if (hasprimattrib(0, "auto_restlength")) {
    float r = prim(0, "auto_restlength", i@primnum);
    if (r >= 0) setprimattrib(0, "auto_restlength", i@primnum, r * s);
}
"""
# The Constraints output's `distance`, as RBD Bullet Solver's (its scale_attribs): how far the anchors are beyond the
# line's `restlength`, the amount the Distance Threshold is compared with. Inside the network it stays the anchors'
# distance, as in DOPs. Not f@restlength: a binding creates its attribute.
BEYOND_REST_VEX = """\
if (!hasprimattrib(0, "distance")) return;
float r = prim(0, "restlength", i@primnum);
if (r > 0) {
    float d = prim(0, "distance", i@primnum);
    setprimattrib(0, "distance", i@primnum, d - min(r, d));
}
"""
UNSCALE_IMPACTS_VEX = """\
float s = chf("scale");
v@P *= s;
// Impact records always have `position`: the binding is safe, and setpointattrib's "mult" on it was wrong.
v@position *= s;
if (haspointattrib(0, "impulse")) setpointattrib(0, "impulse", i@ptnum, s, "mult");
"""

# Contact points: their lengths and impulses back to the input's units (P by the Transform before it).
UNSCALE_CONTACTS_VEX = """\
float s = chf("scale");
f@separation *= s;
f@impulse *= s;
"""

# Contact points in the guide: red where the point pushed this step, yellow where it is only speculative (no impulse),
# each with a line the Normal Length long in the direction it pushes its piece (against N, which points from the
# piece into what it touches), or with Scale by Impulse its impulse (N s) times Impulse Scale long: none for a point
# with no impulse.
CONTACTS_DRAW_VEX = f'''\
v@Cd = f@impulse > 0 ? {{1, 0.1, 0}} : {{1, 0.85, 0}};
float len = chf("../{CONTACT_NORMAL_LENGTH}");
if (chi("../{CONTACT_BY_IMPULSE}")) len = f@impulse * chf("../{CONTACT_IMPULSE_SCALE}");
if (len > 0) {{
    int q = addpoint(0, v@P - v@N * len);
    setpointattrib(0, "Cd", q, v@Cd);
    addprim(0, "polyline", @ptnum, q);
}}
'''

# Collision shapes: the Box3DShapes polylines (white, dimmed by body state) tinted by Shape Color.
SHAPES_TINT_VEX = f'''\
v@Cd *= set(ch("../{SHAPES_COLOR}r"), ch("../{SHAPES_COLOR}g"), ch("../{SHAPES_COLOR}b"));
'''

# False colour on the constraint lines in the guide, as RBD Bullet Solver's False Color Mode: the chosen attribute
# (a float on the primitives) scaled by its largest absolute value, blue to red. The value is copied to `__fc`, an
# Attribute Promote finds the largest into the detail `__fc_top`, then the colour is set. `f@fcvalue` is bound (the
# wrangle's Bindings tab) to the attribute the mode picks, FALSE_COLOR_BOUND: a missing one reads 0.
FALSE_COLOR_VALUE_VEX = "f@__fc = abs(f@fcvalue);\n"
FALSE_COLOR_BOUND = (  # Hscript, relative to the wrangle
    f'ifs(ch("../{FALSE_COLOR_MODE}") == 6, chs("../{FALSE_COLOR_ATTRIB}"), '
    f'ifs(ch("../{FALSE_COLOR_MODE}") == 1, "angle", ifs(ch("../{FALSE_COLOR_MODE}") == 2, "distance", '
    f'ifs(ch("../{FALSE_COLOR_MODE}") == 3, "force", ifs(ch("../{FALSE_COLOR_MODE}") == 4, "impact", '
    f'ifs(ch("../{FALSE_COLOR_MODE}") == 5, "torque", "__none"))))))')
FALSE_COLOR_VEX = '''\
float top = detail(0, "__fc_top");
vector colour = hasprimattrib(0, "Cd") ? prim(0, "Cd", i@primnum) : {1, 1, 1};
if (top > 0) colour = lerp({0, 0.4, 1}, {1, 0.1, 0}, f@__fc / top);
v@Cd = colour;
'''

# The constraint lines' radius in the guide: Guide Radius times the Guide Scale of the line's type (its
# `constraint_name` against each type's Data Name), set on the line's points (PolyWire reads it there).
def guide_radius_vex():
    lines = ["int prims[] = pointprims(0, i@ptnum);",
             'string cname = len(prims) && hasprimattrib(0, "constraint_name") ? '
             'prim(0, "constraint_name", prims[0]) : "";',
             "float scale = 1;"]
    for i, (_, name) in enumerate(RELATIONSHIPS):
        lines.append(f'{"if" if i == 0 else "else if"} (cname == chs("../{name}_dataname")) '
                     f'scale = ch("../{name}_guidescale");')
    lines.append(f'f@guide_radius = max(ch("../{GUIDE_RADIUS}") * scale, 0.0001);')
    return "\n".join(lines) + "\n"


# The collider's shapes: the same polylines tinted by the collision Color instead.
COLLISION_SHAPES_TINT_VEX = f'''v@Cd *= set(ch("../{COLLISION_COLOR}r"), ch("../{COLLISION_COLOR}g"), ch("../{COLLISION_COLOR}b"));
'''

# The collision object's own geometry in the guide, dimmed (Bullet's `@Cd *= 0.5`; grey when it has no Cd).
COLLISION_GUIDE_VEX = """\
v@Cd = hasprimattrib(0, "Cd") ? v@Cd * 0.5 : {0.5, 0.5, 0.5};
"""

# Pieces the solver deleted (dead, reaped) leave the Geometry / Proxy outputs: RBD Bullet Solver's
# remove_deleted, on the names-mode pieces (input 1: the simulation points; input 2, Geometry only:
# what was simulated, so pieces that never were, such as geometry without a proxy piece, stay).
# removeprim only runs for the deleted few.
REMOVE_DELETED_VEX = """\
string name = prim(0, "name", i@primnum);
if (name == "")
    name = point(0, "name", i@ptnum);
int del = findattribval(1, "point", "name", name) < 0;
if (npoints(2))
{
    int pt = findattribval(2, "prim", "name", name);
    if (pt < 0)
        pt = findattribval(2, "point", "name", name);
    del *= pt >= 0;
}
if (del) removeprim(0, i@primnum, 1);
"""

# With `deforming` on the input, only the pieces that have it set are drawn from the current frame, the others from the
# Start Frame, as RBD Bullet Solver's solver_deforming_geo (deforming_pieces). Pieces are matched by `name`, so a
# piece's primitive count may differ between the two. Each wrangle runs over one of the two (input 0, the other on
# input 1) and tags what stays with where it goes among the current frame's, which the merge of the two is sorted into.
# A piece the Start Frame does not have (born since) stays the current one. Two kinds the simulation's points (input 2)
# tell of are drawn from the Start Frame too: one that followed its input and was released without deforming (the
# solver's kSourceReleased, 3), as the current input holds the motion its points have, and one whose input's change the
# solver refused (box3d_sourcerefused).
DEFORMING_FUNCTIONS_VEX = """string piece_name(int g; int p)
{
    string name = "";
    if (hasprimattrib(g, "name"))
        name = prim(g, "name", p);
    if (name == "" && haspointattrib(g, "name"))
        name = point(g, "name", primpoint(g, p, 0));
    return name;
}
int first_prim(int g; string name)
{
    int p = findattribval(g, "prim", "name", name);
    if (p >= 0)
        return p;
    int pt = findattribval(g, "point", "name", name);
    if (pt < 0)
        return -1;
    int prims[] = pointprims(g, pt);
    return len(prims) > 0 ? prims[0] : -1;
}
int is_deforming(int g; int p)
{
    int deforming = 0;
    if (hasprimattrib(g, "deforming"))
        deforming = prim(g, "deforming", p);
    if (!deforming && haspointattrib(g, "deforming"))
        deforming = point(g, "deforming", primpoint(g, p, 0));
    return deforming;
}
int keeps_start(int g; string name)
{
    int pt = findattribval(g, "point", "name", name);
    if (pt < 0)
        return 0;
    int state = point(g, "box3d_sourcestate", pt);
    int refused = point(g, "box3d_sourcerefused", pt);
    return state == 3 || refused;
}
"""
CURRENT_DEFORMING_VEX = DEFORMING_FUNCTIONS_VEX + """string name = piece_name(0, i@primnum);
if (first_prim(1, name) >= 0 && (!is_deforming(0, first_prim(0, name)) || keeps_start(2, name)))
    removeprim(0, i@primnum, 1);
else
    i@__order = i@primnum;
"""
START_DEFORMING_VEX = DEFORMING_FUNCTIONS_VEX + """string name = piece_name(0, i@primnum);
int now = first_prim(1, name);
if ((now >= 0 ? is_deforming(1, now) : is_deforming(0, i@primnum)) && !keeps_start(2, name))
    removeprim(0, i@primnum, 1);
else
    i@__order = now >= 0 ? now : nprimitives(1) + i@primnum;
"""
ORDER_VEX = {"current": "i@__order = i@ptnum;",
             "start": DEFORMING_FUNCTIONS_VEX + """int prims[] = pointprims(0, i@ptnum);
if (len(prims) == 0)
{
    removepoint(0, i@ptnum);
    return;
}
int now = first_prim(1, piece_name(0, prims[0]));
i@__order = now >= 0 ? primpoint(1, now, 0) : npoints(1) + i@ptnum;
"""}

# An animated piece (inactive) with `deforming` follows its input, and the Geometry / Proxy outputs draw that input as of the current
# frame (rest_source), which already is where the body is. The points that move the pieces hold such a piece still (its
# pivot, no turn, no scale). Input 1 is `import_points`, which has the flags the simulation points do not; the simulation
# points' replicas (renamed copies) are found by no name there and move as before.
DRAWN_POINTS_VEX = """\
int src = findattribval(1, "point", "name", s@name);
if (src >= 0 && point(1, "animated", src) != 0 && point(1, "deforming", src) != 0 && point(1, "active", src) == 0)
{
    v@P = v@pivot;
    p@orient = {0, 0, 0, 1};
    if (haspointattrib(0, "scale"))
        setpointattrib(0, "scale", i@ptnum, {1, 1, 1});
}
"""


# A refused piece (box3d_sourcerefused) is drawn from the Start Frame's geometry, which `pivot` and `orient` against
# the rest taken since would misplace: both are taken against its box3d_startrest (all zero: none taken). Input 1:
# `import_points`.
REFUSED_VEX = """int src = findattribval(1, "point", "name", s@name);
if (src < 0 || !point(1, "box3d_sourcerefused", src))
    return;
matrix start = point(1, "box3d_startrest", src);
if (determinant(matrix3(start)) == 0)
    return;
matrix rest = point(1, "restxform", src);
v@pivot = set(start.wx, start.wy, start.wz);
p@orient = quaternion(transpose(polardecomp(matrix3(start))) * polardecomp(matrix3(rest)) * qconvert(p@orient));
"""


def refused_points(sub, points, import_points, name):
    """`points` with REFUSED_VEX, behind a Switch that takes the wrangle only while `import_points` has refused pieces.
    Returns the Switch."""
    place = wrangle(sub, f"refused_{name}", [points, import_points], REFUSED_VEX)
    return switch(sub, f"switch_refused_{name}", [points, place],
                  f'haspointattrib("../{import_points.name()}", "box3d_sourcerefused")')


def drawn_points(sub, points, import_points, name):
    """`points` (the simulation points, or `import_points` itself) as the Geometry and Proxy outputs move the pieces by:
    an animated, inactive piece with `deforming` is held still (DRAWN_POINTS_VEX). The wrangle sits behind a Switch that
    takes it only while `import_points` has all three attributes (no `active` is active), as scale_wrangle's: it copies every point.
    Refused pieces are then placed against their start rest (refused_points). Returns the last Switch."""
    hold = wrangle(sub, f"hold_{name}", [points, import_points], DRAWN_POINTS_VEX)
    pick = switch(sub, f"switch_hold_{name}", [points, hold],
                  " && ".join(f'haspointattrib("../{import_points.name()}", "{flag}")'
                              for flag in ("active", "animated", "deforming")))
    return refused_points(sub, pick, import_points, name)


# The simulation points' `scale` is the piece's `pscale` times `scale`, as RBD Bullet Solver's: the Box3D Packed Object
# baked both into the packed transform, and the outputs move the input's pieces, which have neither baked in. `pscale`
# keeps its value, for Transfer Attributes.
FOLD_PSCALE_VEX = """vector s = haspointattrib(0, "scale") ? vector(point(0, "scale", i@ptnum)) : {1, 1, 1};
setpointattrib(0, "scale", i@ptnum, s * float(point(0, "pscale", i@ptnum)));
"""
# Transform Pieces applies `pscale` times `scale`, so the points it moves by take `pscale` back out of `scale`.
UNFOLD_PSCALE_VEX = """vector s = vector(point(0, "scale", i@ptnum));
setpointattrib(0, "scale", i@ptnum, s / float(point(0, "pscale", i@ptnum)));
"""
# Every simulation point has a `scale`, as RBD Bullet Solver's. Only on that output: the others need none at 1.
ADD_SCALE_VEX = """setpointattrib(0, "scale", i@ptnum, {1, 1, 1});
"""


def fold_pscale(sub, import_points, suffix=""):
    """`import_points` with `pscale` folded into `scale` (FOLD_PSCALE_VEX), behind a Switch that takes the wrangle only
    while the pieces have a `pscale`: it copies every point. `suffix` ends the nodes' names. Returns the Switch."""
    fold = wrangle(sub, f"fold_pscale{suffix}", [import_points], FOLD_PSCALE_VEX)
    return switch(sub, f"switch_fold_pscale{suffix}", [import_points, fold],
                  f'haspointattrib("../{import_points.name()}", "pscale")')


def unfold_pscale(sub, points, name):
    """`points` as a Transform Pieces takes them (UNFOLD_PSCALE_VEX), behind a Switch that takes the wrangle only while
    they have a `pscale`, which the simulation points do when it is a Transfer Attribute. Returns the Switch."""
    unfold = wrangle(sub, f"unfold_pscale_{name}", [points], UNFOLD_PSCALE_VEX)
    return switch(sub, f"switch_unfold_pscale_{name}", [points, unfold],
                  f'haspointattrib("../{points.name()}", "pscale")')


def keep_points(sub, src, name):
    """`src`'s points without its primitives. Returns the node, `name`."""
    node = create(sub, "add", name)
    if node.parm(POINTS_ONLY_PARM) is not None:
        node.setInput(0, src)
        node.parm(POINTS_ONLY_PARM).set(1)
        return node
    warn(f"{node.path()}: no Delete Geometry But Keep the Points toggle; removing primitives in VEX, which is slower")
    node.destroy()
    return wrangle(sub, name, [src], POINTS_ONLY_VEX, run_over="primitive")


def before_start(sub, name, result, original):
    """RBD Bullet Solver's switchif_beforestart: `original` before the Start Frame, else `result`. A Switch: a Switch If
    copies its input, every packed piece with it."""
    return switch(sub, name, [result, original], f"$FF < {START_FRAME_EXPR}")


def build_ground_guide(sub, empty):
    """The ground in the viewport. A Ground Box is the Ground Plane DOP's DisplayGeometry (DOP Import, scaled back
    by World Scale) with the collision box on top (Size, Position and Rotation of Ground Collision, in the inputs'
    units); each is closed polygons while Show Ground as is Solid, or lines while Wireframe. A Height Field is the
    DOP Import of its geometry. Chosen by Ground Type and Show Ground, nothing before the Start Frame."""
    def ground_import(name, data_path):
        return dop_import(sub, name, GROUND_OBJECT, data_path, {"keepworldspacepos": False}, no_simulate=True)

    def solid_or_lines(source, lines_name, switch_name):
        lines = create(sub, "convertline", lines_name)
        lines.setInput(0, source)
        return switch(sub, switch_name, [source, lines], f'ch("../{SHADE_GROUND}")')

    # The box: its top face on the local plane y = 0, Size deep below it, then posed by Position / Rotation.
    box = create(sub, "box", "ground_box")
    for axis in "xyz":
        set_parm(box, f"size{axis}", expr=f'ch("../groundsize{axis}")')
    set_parm(box, "ty", expr='-ch("../groundsizey") / 2')
    pose = create(sub, "xform", "pose_ground_box")
    pose.setInput(0, box)
    for axis in "xyz":
        set_parm(pose, f"t{axis}", expr=f'ch("../ground_pos{axis}")')
        set_parm(pose, f"r{axis}", expr=f'ch("../ground_rot{axis}")')
    box_out = solid_or_lines(pose, "ground_box_edges", "switch_ground_style")

    plane = solid_or_lines(ground_import("import_ground_plane", "DisplayGeometry"), "ground_plane_lines",
                           "switch_ground_plane_style")
    plane_scaled = scale_xform(sub, "unscale_ground_plane", plane, inverse=True)
    plane_out = create(sub, "merge", "merge_ground_box")
    connect(plane_out, [plane_scaled, box_out])

    field = ground_import("import_ground_field", "Geometry")
    field_unscaled = create(sub, "heightfield_xform", "unscale_ground_field")
    field_unscaled.setInput(0, field)
    set_parm(field_unscaled, "scale", expr=f"1 / {SCALE_FACTOR}")
    field_out = switch(sub, "switch_unscale_ground_field", [field_unscaled, field],
                       f'if(ch("../{WORLD_SCALE_TOGGLE}"), ch("../{WORLD_SCALE}") == 1, 1)')

    choose = switch(sub, "switch_ground_guide", [empty, plane_out, field_out],
                    f'ch("../{USE_GROUND}") * ch("../{SHOW_GROUND}") * ch("../{VISUALIZE}")')
    return before_start(sub, "switchif_beforestart_ground", choose, empty)


# Transform Pieces is the largest cost of the asset's frame, almost all of it in the nodes that match the pieces to the
# points by name. For the usual case (the only attribute to copy is `w`) the plugin's own SOP, box3d_move_pieces
# (src/sop/SOP_Box3DMovePieces.cpp), gives the same result in one node, remove_deleted included. Transform Pieces is its
# fallback input, which it cooks only for what it cannot do itself (an `age` to copy, other Transfer Attributes, a point
# or vertex attribute of a type Transform Pieces would also move: its `refusal` lists the conditions). It checks the
# pieces before remove_deleted, so that one only cooks for Transform Pieces, and MOVE_POINTS, not sim_points, which
# only cook for the Simulation Points output: sim_points keeps the pieces object's `age` only while it is one of the
# attributes to copy, and always its `scale`.
MOVE_PIECES = "move_pieces_geometry"
MOVE_POINTS = "move_pieces_points"
# The same for the constraints output: box3d_move_pieces with Constraint Network on (nothing deleted, the world anchors
# that reset_world_anchors resets never moved), with reset_world_anchors as its fallback. Transform Pieces copies no
# attribute there (its Attributes to Copy is empty).
MOVE_CONSTRAINTS = "move_pieces_constraints"


def fast_transform(sub, pieces, solved_points, sim_points, simulated, xform):
    """The Geometry output: box3d_move_pieces, with Transform Pieces (`xform`) as its fallback input, cooked only when it
    is needed. `pieces`: the named pieces, before remove_deleted. box3d_move_pieces reads only the points' P, name,
    orient, pivot, scale, v and w, which the DOP Import has in sim_points' order, so it takes the DOP Import
    (`solved_points`: through fold_pscale) and points_only / sim_points do not cook for it (about 2 ms a frame for 20,000 pieces). With Replicate RBDs on it
    takes the simulation points (MOVE_POINTS, a Switch), whose copies are renamed, and either way through drawn_points.
    Returns box3d_move_pieces."""
    points = switch(sub, MOVE_POINTS, [solved_points, sim_points], f'ch("../{REPLICATE}")')
    move = create(sub, "box3d_move_pieces", MOVE_PIECES)
    connect(move, [pieces, drawn_points(sub, points, solved_points, "move_points"), simulated, xform])
    # The list Transform Pieces copies, which decides whether it is needed.
    set_named(move, ATTRIBS_TO_COPY, f'`chs("../{xform.name()}/{ATTRIBS_TO_COPY}")`')
    return move


# Render pieces named on both their primitives and their points, as RBD Bullet Solver's: update_name_to_pt and
# update_name_to_prims fill the empty names of each from the other before the pieces are moved (a merge of the two kinds
# leaves both partly empty), and attribpromote_name leaves the point's on the primitives afterwards.
BOTH_NAMES_EXPR = 'hasprimattrib(opinputpath(".", 0), "name") && haspointattrib(opinputpath(".", 0), "name")'
POINT_NAMES_FILL_VEX = 'int prims[] = pointprims(0, i@ptnum);\nif (len(prims) > 0) s@name = prim(0, "name", prims[0]);'
PRIM_NAMES_FILL_VEX = 'int pt = primpoint(0, i@primnum, 0);\nif (pt >= 0) s@name = point(0, "name", pt);'


def fill_names(sub, src, kind):
    """`src` with every empty point and primitive `name` filled from the other, where it has both. Returns the Switch."""
    last = src
    for label, run_over, grouptype, snippet in (("point", "point", "points", POINT_NAMES_FILL_VEX),
                                                ("prim", "primitive", "prims", PRIM_NAMES_FILL_VEX)):
        last = wrangle(sub, f"fill_{label}_names_{kind}", [last], snippet, run_over)
        last.parm("group").set('@name==""')
        set_menu(last, "grouptype", grouptype)
    return switch(sub, f"switch_fill_names_{kind}", [src, last], BOTH_NAMES_EXPR)


def names_to_prims(sub, moved, kind):
    """The moved pieces with one `name`, on the primitives, where they have both. Returns the Switch."""
    promote = create(sub, "attribpromote", f"promote_name_{kind}")
    promote.setInput(0, moved)
    set_menu(promote, "inclass", "point")
    set_menu(promote, "outclass", "primitive")
    set_named(promote, "inname", "name")
    return switch(sub, f"switch_promote_name_{kind}", [moved, promote], BOTH_NAMES_EXPR)


def deforming_pieces(sub, current, at_start, pieces, name):
    """`current` for the pieces with `deforming` set, `at_start` for the rest, in `current`'s order
    (CURRENT_DEFORMING_VEX). Both are named. `pieces`: the imported simulation points. Points no primitive uses are
    `current`'s. Returns the last node."""
    kept = []
    for label, source, other, snippet in (("current", current, at_start, CURRENT_DEFORMING_VEX),
                                          ("start", at_start, current, START_DEFORMING_VEX)):
        order = wrangle(sub, f"order_points_{label}_{name}", [source, other], ORDER_VEX[label])
        kept.append(wrangle(sub, f"pick_{label}_{name}", [order, other, pieces], snippet, run_over="primitive"))
    both = create(sub, "merge", f"merge_deforming_{name}")
    connect(both, kept)
    sort = create(sub, "sort", f"sort_deforming_{name}")
    sort.setInput(0, both)
    set_menu(sort, "ptsort", "attribute")
    set_menu(sort, "primsort", "attribute")
    set_named(sort, "pointattrib", "__order")
    set_named(sort, "primattrib", "__order")
    clean = create(sub, "attribdelete", f"delete_order_{name}")
    clean.setInput(0, sort)
    clean.parm("ptdel").set("__order")
    clean.parm("primdel").set("__order")
    return clean


def rest_source(sub, src, name, current, pieces):
    """What the Geometry / Proxy outputs move: the input as of the Start Frame (Time Shift), as RBD Bullet Solver's
    timeshift1, since the simulation points carry each piece's motion since then; an input that moves on its own would
    otherwise move twice (a kinematic piece drawn twice as far). The result is named, as `current` (`src` named) is, and
    while the input has a `deforming` attribute the pieces that have it set are the current frame's instead
    (deforming_pieces, with `pieces`, the imported simulation points), as Bullet's switchif_deforming.
    Returns the Switch."""
    at_start = create(sub, "timeshift", f"at_start_{name}")
    at_start.setInput(0, src)
    set_parm(at_start, "frame", expr=START_FRAME_EXPR)
    start_named = prepare_input(sub, at_start, f"names_{name}", pack=False)
    pick = switch(sub, f"switch_deforming_{name}", [start_named],
                  " || ".join(f'has{owner}attrib("../{src.name()}", "deforming")' for owner in ("point", "prim")))
    pick.setInput(1, deforming_pieces(sub, current, start_named, pieces, name))
    return pick


def scale_xform(sub, name, src, inverse=False):
    """A Transform SOP scaling `src` uniformly by the World Scale (or its inverse), and the Switch that uses it
    only while scaling. Returns the switch."""
    xf = create(sub, "xform", name)
    xf.setInput(0, src)
    set_parm(xf, "scale", expr=f"1 / {SCALE_FACTOR}" if inverse else SCALE_FACTOR)
    # Behind a Switch that takes it only while scaling (as scale_wrangle's): a Transform by 1 still copies every point.
    return switch(sub, f"switch_{name}", [src, xf], SCALE_ACTIVE)


def scale_wrangle(sub, name, src, snippet, inverse, run_over="point"):
    """A wrangle with a `scale` spare parameter (the World Scale, or its inverse) running `snippet`,
    and the Switch that uses it only while scaling, as Bullet's switch_scale*. Returns the switch."""
    wr = wrangle(sub, name, [src], snippet, run_over, double=True)  # as the move wrangles: P is scaled
    wr.addSpareParmTuple(hou.FloatParmTemplate(WORLD_SCALE, "Scale", 1, default_value=(1.0,)))
    set_parm(wr, WORLD_SCALE, expr=f"1 / {SCALE_FACTOR}" if inverse else SCALE_FACTOR)
    return switch(sub, f"switch_{name}", [src, wr], SCALE_ACTIVE)


def finish_false_color(asset):
    """False Color Mode's bound attribute (the asset's parameters must exist for the expression)."""
    set_parm(find_node(asset, "false_color_value"), "bindname1", expr=FALSE_COLOR_BOUND)


def asset_scale(node, asset):
    """The World Scale, or 1 while it is off, as HScript for the parameters of `node` anywhere inside the asset."""
    rel = node.relativePathTo(asset)
    return f'if(ch("{rel}/{WORLD_SCALE_TOGGLE}"), ch("{rel}/{WORLD_SCALE}"), 1)'


def scale_settings(asset):
    """SCALED_SETTINGS: each inner channel reference times the World Scale to its power."""
    for inner_path, name, power in SCALED_SETTINGS:
        inner = find_node(asset, inner_path)
        factor = asset_scale(inner, asset)
        for p in find_tuple(inner, name):
            scaled = factor if power == 1 else f"pow({factor}, {power})"
            p.setExpression(f"({channel_reference(p)}) * {scaled}", hou.exprLanguage.Hscript)


def scale_solver(asset):
    """The Box3D Solver DOP's World Scale: the asset's while it is on, else 1. The solver reads the point forces,
    the drag, speed limits and wind attributes through it (Box3DMotion.cpp, Box3DForces.cpp), so POPs write them in
    the scene's units."""
    solver = find_node(asset, "dopnet/box3d_solver")
    set_parm(solver, DOP_WORLD_SCALE, expr=asset_scale(solver, asset))


def scale_joint_settings(asset):
    """World Scale on the inner relationship nodes: each setting with a length or force in it becomes
    its value times the scale to its power (JOINT_SCALE_POWERS, SIDEFX_SCALE_POWERS), Set Initial so
    the expression is used. Box3D's nodes' float settings must all be classified."""
    for _, name in RELATIONSHIPS:
        node = find_node(asset, f"dopnet/{name}")
        box3d = node.type().name().startswith("box3d_")
        factor = asset_scale(node, asset)
        for pt in node.parmTemplateGroup().entriesWithoutFolders():
            pname = pt.name()
            if pt.type() != hou.parmTemplateType.Float or pname.startswith("parmop"):
                continue
            # (A setting on the Constraints tab is already a channel reference: the scale multiplies it.)
            if not box3d:
                power = SIDEFX_SCALE_POWERS.get(name, {}).get(pname, 0)
            elif (name, pname) in JOINT_SCALE_BY_NODE:
                power = JOINT_SCALE_BY_NODE[(name, pname)]
            elif pname in JOINT_SCALE_POWERS:
                power = JOINT_SCALE_POWERS[pname]
            else:
                raise AssetError(f"World Scale: {node.path()}/{pname} has no power in JOINT_SCALE_POWERS")
            if not power:
                continue
            for p in node.parmTuple(pname):
                expr = own_expression(p)
                base = f"({expr})" if expr else repr(p.eval())
                scaled = factor if power == 1 else f"pow({factor}, {power})"
                p.setExpression(f"{base} * {scaled}", hou.exprLanguage.Hscript)
            set_operation(node, pname, "initial")


# A collision point with a piece's name is dropped: the solver joins a constraint to the piece.
PIECE_NAMES_VEX = """if (findattribval(1, "point", "name", s@name) >= 0) removepoint(0, i@ptnum);
"""


def move_collision_anchors(sub, network):
    """`network` with its anchors on packed colliders moved with them, where the joints hold them (RBD Bullet Solver
    joins no constraint to a collision piece, and leaves them): box3d_move_pieces again, by the collision object's
    points, with Transform Pieces as its fallback input. Behind a Switch that takes it only for colliders that can move
    or are scaled. Returns the Switch."""
    colliders = dop_import(sub, "import_collision_points", "collision", toggles=POINTS_TOGGLES)
    own = wrangle(sub, "drop_piece_names", [], PIECE_NAMES_VEX)
    # Points alone: Transform Pieces would apply a target's packed primitive in place of its orient and pivot.
    connect(own, [keep_points(sub, colliders, "collision_points_only"), sub.node(MOVE_POINTS)])
    # Transform Pieces applies `pscale` itself, box3d_move_pieces takes it in `scale`.
    xform = create(sub, "xformpieces", "transform_collision_anchors")
    connect(xform, [network, own])
    move = create(sub, "box3d_move_pieces", "move_pieces_collision_anchors")
    connect(move, [network, fold_pscale(sub, own, "_collision")])
    move.setInput(3, xform)
    move.parm("constraints").set(1)
    source = '"../IN_collision"'
    scaled = " || ".join(f'haspointattrib({source}, "{name}")' for name in ("active", "pscale", "scale"))
    return switch(sub, "switch_collision_anchors", [network, move],
                  f'ch("../{USE_COLLISIONS}") && !ch("../{COLLISION_SOURCE}") && npoints({source}) > 0 && '
                  f'(ch("../{COLLISION_TYPE}") > 0 || {scaled})')


# A source-moved `deforming` piece's rest moves with it (followSourceSops), so Transform Pieces leaves its anchors
# where they were authored; its joints went with it, and `current_P` is where they hold it. Input 1: `import_points`.
# Points of broken lines alone have an old one.
DEFORMING_ANCHORS_VEX = """int piece = findattribval(1, "point", "name", s@name);
if (piece < 0 || !point(1, "deforming", piece))
    return;
if (haspointattrib(1, "animated") && point(1, "animated", piece))
    return;
vector4 live = point(0, "current_orient", i@ptnum);
if (length(live) == 0)
    return;
foreach (int p; pointprims(0, i@ptnum))
{
    if (!inprimgroup(0, "broken", p))
    {
        v@P = point(0, "current_P", i@ptnum);
        return;
    }
}
"""


def deforming_anchors(sub, network, pieces):
    """`network` with its anchors on source-moved pieces where the joints hold them (DEFORMING_ANCHORS_VEX). `pieces`:
    the imported simulation points, with `deforming`. Behind a Switch that takes it only while they have that and the
    network has the joints' `current_P`. Returns the Switch."""
    move = wrangle(sub, "move_deforming_anchors", [network, pieces], DEFORMING_ANCHORS_VEX)
    return switch(sub, "switch_deforming_anchors", [network, move],
                  f'haspointattrib("../{pieces.name()}", "deforming") && '
                  f'haspointattrib("../{network.name()}", "current_P")')


def collision_rest(sub, collision):
    """The prepared collision with its rest from the start frame (COLLISION_REST_VEX). Returns the
    node feeding the DOP network's collision input: a Switch that passes the collision as it is once the Start Frame
    has gone, unless Collision Type is Deforming. restxform, pivot and orient are read only when the collision object
    is made; an Animated collider's pose is read from its packed transform and name (the solver's followSourceSops), so
    the wrangle and the Time Shift would cook every frame for nothing."""
    at_start = create(sub, "timeshift", "collision_at_start")
    at_start.setInput(0, collision)
    set_parm(at_start, "frame", expr=START_FRAME_EXPR)
    rest = wrangle(sub, "collision_rest", [collision, at_start], COLLISION_REST_VEX)
    # Switch, not Switch If: it cooks only the input it takes.
    return switch(sub, "switch_collision_rest", [collision, rest],
                  f'ch("../{COLLISION_TYPE}") == 2 || $FF <= {START_FRAME_EXPR}')


# build_network, section by section. The order the nodes are made in is the order Houdini lists them in.


def input_nulls(sub):
    """The IN_* nulls under the subnet's inputs, in the inputs' colours."""
    ins = sub.indirectInputs()
    for i, rgb in INPUT_COLORS.items():
        ins[i].setColor(hou.Color(rgb))
    nulls = []
    for i, name in enumerate(INPUT_NULLS):
        null = create(sub, "null", name)
        null.setInput(0, ins[i])
        if i in NULL_COLORS:
            null.setColor(hou.Color(NULL_COLORS[i]))
        nulls.append(null)
    return nulls


def prepare_simulated(sub, nulls, scaled):
    """What goes into the simulation, packed and named. Returns (sim_source, the unpacked pieces; the pieces; their emit
    flags; the collision)."""
    # The proxy when connected, else the geometry (pack mode).
    sim_source = switch_on_spare_input(sub, "sim_source", [scaled[GEO], scaled[PROXY]], nulls[PROXY])
    sim_prepared = prepare_input(sub, sim_source, "prepare_pieces", pack=True)
    # Collision: packed and named, rest from the start frame.
    # Empty unless the colliders are packed pieces (not Collide As Static Object, nor with Enable Collision Geometry off):
    # the DOP network cooks all its inputs.
    use_packed = switch(sub, "switch_collision_packed", [],
                        f'ch("../{USE_COLLISIONS}") && !ch("../{COLLISION_SOURCE}")')
    # The null: nothing wired, empty geometry.
    connect(use_packed, [create(sub, "null", "no_collision_packed"), scaled[COLLISION]])
    collision_prepared = prepare_input(sub, use_packed, "prepare_collision", pack=True, collision=True)
    # Bullet's collisiongroup / collisionignore names as collision bits, numbered over both.
    pieces = b3d_prepare.collision_names(sub, "collision_names_pieces", sim_prepared, collision_prepared)
    collision = b3d_prepare.collision_names(sub, "collision_names_collision", collision_prepared, sim_prepared)
    pieces = scale_wrangle(sub, "scale_attributes", pieces, SCALE_ATTRIBS_VEX, inverse=False)
    # Emit RBDs: the emitting pieces renamed with the frame (b3d_solver_emit.py); emit_flags looks them up.
    pieces, emit_flags = emit_pieces(sub, pieces)
    # Replicate RBDs: each piece's name as __sourcename, which copies made in the simulation carry.
    return sim_source, replicate_source(sub, pieces), emit_flags, collision


def simulation_network(sub, scaled, pieces, emit_flags, collision):
    """The DOP network and the last nodes in front of its inputs, its context geometry four streams (read inside by
    Geometry Source, CONTEXT_GEOMETRY). Returns (the DOP network, the Box3D Solver DOP)."""
    dopnet = create(sub, "dopnet", "dopnet")
    dopnet.setInput(DOP_PIECES, build_active_age_sop(sub, build_age_sop(sub, pieces)))
    constraints = build_constraint_age_sop(sub, emit_constraints(sub, scale_wrangle(
        sub, "scale_constraint_attribs", scaled[CONSTRAINTS], SCALE_CONSTRAINTS_VEX, inverse=False,
        run_over="primitive"), emit_flags))
    add_break_entries(constraints)  # Break Thresholds: the solver reads them from here
    dopnet.setInput(DOP_CONSTRAINTS, constraints)
    dopnet.setInput(DOP_COLLISION, deforming_collision(sub, collision))
    dopnet.setInput(DOP_STATIC, static_collision(sub, scaled[COLLISION]))
    for child in dopnet.children():
        child.destroy()
    solver = build_dops(dopnet)
    layout(dopnet, DOP_LAYOUT)
    return dopnet, solver


def deforming_collision(sub, collision):
    """The packed collision with its rest, and with `deforming` while Collision Type is Deforming, so the solver
    rebuilds the colliders' shapes every step."""
    deforming = b3d_hda.attribute_create(sub, "collision_deforming", [
        ("deforming", "int", [f'ch("../{COLLISION_TYPE}") == 2'])])
    rest = collision_rest(sub, collision)
    deforming.setInput(0, rest)
    # 0 is what a missing one means, so it is only written for Deforming, or over the input's own.
    return switch(sub, "switch_collision_deforming", [rest, deforming],
                  f'ch("../{COLLISION_TYPE}") == 2 || haspointattrib(opinputpath(".", 0), "deforming")')


def static_collision(sub, collision):
    """Collide As Static Object: the Collision input unpacked, for the Static Object to read by path. Empty otherwise:
    the DOP network cooks all its inputs, and unpacking animated pieces every frame is slow."""
    unpacked = create(sub, "unpack", "collision_unpack")
    unpacked.setInput(0, collision)
    use_static = switch(sub, "switch_collision_static", [], f'ch("../{USE_COLLISIONS}") && ch("../{COLLISION_SOURCE}")')
    # The null: nothing wired, empty geometry.
    connect(use_static, [create(sub, "null", "no_collision_static"), unpacked])
    out = create(sub, "null", STATIC_NULL)
    out.setInput(0, use_static)
    return out


def simulation_points(sub):
    """The fourth output, as RBD Bullet Solver's: one point per piece with P, name, orient (the rotation since rest),
    pivot (the rest position), restxform (the packed transform at rest), v, w, id and the Transfer Attributes.
    Returns (the DOP Import; it with `pscale` folded in; the simulation points; Replicate RBDs' replica points)."""
    import_points = dop_import(sub, "import_points", "pieces", toggles=POINTS_TOGGLES)
    solved_points = fold_pscale(sub, import_points)
    points_only = keep_points(sub, solved_points, "points_only")
    sim_points = create(sub, "attribdelete", "sim_points")
    sim_points.setInput(0, points_only)
    sim_points.parm("ptdel").set(f'{POINTS_KEEP} `chs("../{TRANSFER_ATTRIBUTES}")` '
                                 f'`ifs(ch("../{REPLICATE}"), "__sourcename __restxform", "")`')
    set_named(sim_points, "negate", 1)  # Delete Non Selected
    # Replicate RBDs: the copies made in the simulation renamed <name>_r<n>, and a point per copy for its render piece.
    sim_points, replicas = replicate_points(sub, sim_points)
    return import_points, solved_points, sim_points, replicas


def moved_pieces(sub, nulls, scaled, sim_source, emit_flags, points):
    """Geometry and proxy follow the simulation points (`points`, from simulation_points), as RBD Bullet Solver:
    Transform Pieces by name with no rest input, each point's transform being its motion since rest (pivot, orient, P).
    Each output keeps its input's packing (names mode). Returns (geometry, proxy)."""
    import_points, solved_points, sim_points, replicas = points
    # Emit RBDs: the pieces' emit flags as of the frame the render pieces come from (b3d_solver_emit.emit_render).
    flags_rest = rest_source(sub, emit_flags, "emit_flags", emit_flags, import_points)
    named = {}
    held_points = unfold_pscale(sub, drawn_points(sub, sim_points, solved_points, "sim_points"), "drawn")
    for kind, src in (("geometry", scaled[GEO]), ("proxy", sim_source)):
        current = prepare_input(sub, src, f"names_now_{kind}", pack=False)
        rest = rest_source(sub, src, kind, current, import_points)
        # Emit RBDs: the emitting render pieces are the ones the simulation stored when each was emitted, from the
        # input of that frame.
        render = emit_render(sub, rest, current, emit_flags, flags_rest, kind)
        named[kind] = replicate_render(sub, fill_names(sub, render, kind), replicas, kind)  # a render piece per copy
    # What was simulated, for the Geometry output's remove_deleted: the proxy render pieces when a proxy is connected
    # (RBD Bullet Solver's input 2), from the same frame as the geometry's, so a piece that has left the input since
    # still counts; else the geometry's own.
    simulated = switch_on_spare_input(sub, "simulated_render", [named["geometry"], named["proxy"]], nulls[PROXY])
    outputs = []
    for kind, only_simulated in (("geometry", [simulated]), ("proxy", [])):
        removed = wrangle(sub, f"remove_deleted_{kind}", [named[kind], sim_points] + only_simulated,
                          REMOVE_DELETED_VEX, run_over="primitive")
        moved = create(sub, "xformpieces", f"transform_{kind}")
        connect(moved, [removed, held_points])
        copy_attributes(moved, TRANSFER_TO[f"transform_{kind}"][0])
        if kind == "geometry":
            moved = fast_transform(sub, named[kind], solved_points, sim_points, simulated, moved)
        outputs.append(scale_xform(sub, f"unscale_{kind}", names_to_prims(sub, moved, kind), inverse=True))
    return outputs


def solved_constraints(sub, nulls, sim_points, import_points):
    """The constraints as the solver left them: the network is attached to the pieces object (Attach Internal
    Constraints to Object) as its ConstraintGeometry data, imported as is, and its points moved with the pieces.
    Returns (the constraints for the guide, the constraints output)."""
    imported = dop_import(sub, "import_constraints", "pieces", "ConstraintGeometry", CONSTRAINTS_TOGGLES)
    # The solver does not move the network's points: Transform Pieces carries each point with the piece
    # its `name` names, and points anchored to the world (no name) keep their place, as RBD Bullet Solver. Those on
    # collision pieces are moved after (move_collision_anchors).
    # Export Broken Constraints off: the broken group's primitives removed first (as RBD Bullet Solver).
    blast_broken = create(sub, "blast", "blast_broken")
    blast_broken.setInput(0, imported)
    blast_broken.parm("group").set("broken")
    keep_broken = create(sub, "switchif", "switchif_keepbroken")
    connect(keep_broken, [blast_broken, imported])
    set_parm(keep_broken, "expr1", expr=f'ch("../{KEEP_BROKEN}")')
    xform = create(sub, "xformpieces", "transform_constraints")
    connect(xform, [keep_broken, unfold_pscale(sub, sim_points, "constraints")])
    reset_anchors = wrangle(sub, "reset_world_anchors", [xform, keep_broken], RESET_ANCHORS_VEX)
    reset_anchors.parm("group").set('@name=="-1" @name==""')
    reset_anchors.parm("grouptype").set("points")
    # The faster path, as the Geometry output's: Transform Pieces and reset_world_anchors are its fallback input.
    move = create(sub, "box3d_move_pieces", MOVE_CONSTRAINTS)
    connect(move, [keep_broken, sub.node(MOVE_POINTS)])
    move.setInput(3, reset_anchors)
    move.parm("constraints").set(1)
    anchored = deforming_anchors(sub, move_collision_anchors(sub, move), import_points)
    unscaled = scale_wrangle(sub, "unscale_constraint_attribs", anchored, UNSCALE_CONSTRAINTS_VEX, inverse=True,
                             run_over="primitive")
    # Also when the network holds lines with nothing wired into Constraints: the pins' (as RBD Bullet Solver's output).
    result = switch_on_spare_input(sub, "constraints_result", [nulls[CONSTRAINTS]], nulls[CONSTRAINTS],
                                   f'npoints(-1) > 0 || nprims("../{imported.name()}") > 0')
    beyond_rest = wrangle(sub, "distance_beyond_rest", [unscaled], BEYOND_REST_VEX, run_over="primitive")
    unscaled = scale_xform(sub, "unscale_constraints", beyond_rest, inverse=True)
    # The solver's own bookkeeping stays inside (RBD Bullet Solver's attribdelete_primid deletes every `__` primitive
    # attribute): `__primid` and the Break Thresholds entries, which a later DOP network would act on.
    clean = create(sub, "attribdelete", "delete_internal_constraint_attribs")
    clean.setInput(0, unscaled)
    clean.parm("primdel").set("__*")
    clean.parm("dtldel").set("box3d_breaks")
    result.setInput(1, clean)
    return unscaled, result


def solved_impacts(sub):
    """The pieces object's Impacts records as points (only when Add Impact Data is on and something pulls IMPACTS, e.g.
    the Object Merge Fetch Impacts makes)."""
    records = create(sub, "dopimportrecords", "import_impacts")
    set_named(records, "doppath", "../dopnet")
    set_named(records, "objpattern", "pieces")
    set_named(records, "datapath", "Impacts")
    set_named(records, "record", "Impacts")
    impacts = scale_wrangle(sub, "unscale_impacts", records, UNSCALE_IMPACTS_VEX, inverse=True)
    create(sub, "null", IMPACTS).setInput(0, impacts)
    return impacts


def guide_switch(sub, name, empty, *toggles):
    """A Switch for one part of the guide: `empty` unless Visualize Geometries and the asset's `toggles` are all on. The
    part is its input 1, which it does not cook otherwise."""
    return switch(sub, name, [empty], " && ".join(f'ch("../{toggle}")' for toggle in (VISUALIZE,) + toggles))


def build_guide(sub, constraints, impacts):
    """GUIDE_GEO, drawn in the viewport (the asset's Guide Geometry, not an output): every part of the Visualization
    tab, in wireframe, as Bullet's. Nothing before the Start Frame."""
    # Collision shapes: the shapes the solver exports as each object's Box3DShapes data
    # while Show Collision Shapes is on, world space like the simulation, so unscaled.
    imported = dop_import(sub, "import_shapes", "pieces", SHAPES_DATA, POINTS_TOGGLES)
    tint = wrangle(sub, "tint_shapes", [imported], SHAPES_TINT_VEX, run_over="primitive")
    unscaled = scale_xform(sub, "unscale_shapes", tint, inverse=True)
    empty = create(sub, "null", "no_shapes")  # nothing wired: empty geometry
    show = guide_switch(sub, "switch_show_shapes", empty, SHAPES_TOGGLE)
    show.setInput(1, unscaled)
    shapes = before_start(sub, "switchif_beforestart_shapes", show, empty)

    collision_shapes = collision_shapes_guide(sub, empty)
    contacts = contacts_guide(sub, empty)
    constraint_lines = constraints_guide(sub, constraints, empty)
    impact_points = impacts_guide(sub, impacts, empty)
    collision_geometry = collision_geometry_guide(sub, empty)

    guide = create(sub, "merge", "merge_guide")
    connect(guide, [collision_geometry, shapes, build_ground_guide(sub, empty), collision_shapes, constraint_lines,
                    impact_points, contacts])
    wire = create(sub, ["attribcreate::2.0", "attribcreate"], "guide_wireframe")
    wire.setInput(0, guide)
    wire.parm("name1").set("gl_wireframe")
    wire.parm("class1").set(0)  # detail
    wire.parm("type1").set(1)  # int
    wire.parm("value1v1").set(-1)
    create(sub, "null", GUIDE_GEO).setInput(0, wire)


def collision_shapes_guide(sub, empty):
    """The collider's shapes, apart (RBD Bullet Solver's Collision Geometry > Show Collision Shape and Color): the same
    import for the collision object, tinted by the collision Color, behind Enable Collision Geometry."""
    imported = dop_import(sub, "import_collision_shapes", "collision", SHAPES_DATA, POINTS_TOGGLES)
    tint = wrangle(sub, "tint_collision_shapes", [imported], COLLISION_SHAPES_TINT_VEX, run_over="primitive")
    show = guide_switch(sub, "switch_show_collision_shapes", empty, USE_COLLISIONS, SHOW_COLLISION_SHAPES)
    show.setInput(1, scale_xform(sub, "unscale_collision_shapes", tint, inverse=True))
    return before_start(sub, "switchif_beforestart_collision_shapes", show, empty)


def contacts_guide(sub, empty):
    """The contact points (Show Contact Points): the pieces' Box3DContacts data, written while the toggle is on. The
    collider's bodies are static or kinematic, so their contacts are on the pieces' object."""
    imported = dop_import(sub, "import_contacts", "pieces", CONTACTS_DATA, POINTS_TOGGLES)
    unscaled = scale_xform(sub, "unscale_contacts", imported, inverse=True)
    unscaled = scale_wrangle(sub, "unscale_contact_values", unscaled, UNSCALE_CONTACTS_VEX, inverse=True)
    draw = wrangle(sub, "draw_contacts", [unscaled], CONTACTS_DRAW_VEX)
    show = guide_switch(sub, "switch_show_contacts", empty, CONTACTS_TOGGLE)
    show.setInput(1, draw)
    return before_start(sub, "switchif_beforestart_contacts", show, empty)


def constraints_guide(sub, constraints, empty):
    """The constraint lines (RBD Bullet Solver's Show Constraints) with False Color Mode, thick with Show Guides."""
    value = wrangle(sub, "false_color_value", [constraints], FALSE_COLOR_VALUE_VEX, run_over="primitive")
    value.parm("bindings").set(1)
    value.parm("bindparm1").set("fcvalue")
    # Only the copy is made: a bound attribute that is missing is not created.
    value.parm("exportlist").set("__fc")
    top = create(sub, "attribpromote", "false_color_top")
    top.setInput(0, value)
    set_menu(top, "inclass", "primitive")
    set_menu(top, "outclass", "detail")
    set_menu(top, "method", "max")
    set_named(top, "inname", "__fc")
    set_named(top, "useoutname", 1)
    set_named(top, "outname", "__fc_top")
    set_named(top, "deletein", 0)
    color = wrangle(sub, "false_color_constraints", [top], FALSE_COLOR_VEX, run_over="primitive")
    drop = create(sub, "attribdelete", "false_color_drop")
    drop.setInput(0, color)
    set_named(drop, "primdel", "__fc")
    set_named(drop, "dtldel", "__fc_top")
    # Off (False Color Mode None) the lines keep the colour they came with.
    colored = switch(sub, "switch_false_color", [constraints, drop], f'ch("../{FALSE_COLOR_MODE}") > 0')
    # The lines are plain unless Show Guides is on: the radius per point and the wire (a tube round every line) are
    # made only then, as they cost far more than the lines (seconds a frame on tens of thousands of constraints).
    radius = wrangle(sub, "constraint_guide_radius", [colored], guide_radius_vex())
    wire = create(sub, "polywire", "constraint_guide_wire")  # thick lines, by each line's radius
    wire.setInput(0, radius)
    wire.parm("radius").set(1)
    wire.parm("usescaleattrib").set(1)
    wire.parm("scaleattrib").set("guide_radius")
    lines = switch(sub, "switch_thick_constraints", [colored, wire], f'ch("../{SHOW_GUIDES}")')
    show = guide_switch(sub, "switch_show_constraints", empty, SHOW_CONSTRAINTS)
    show.setInput(1, lines)
    return before_start(sub, "switchif_beforestart_constraint_guide", show, empty)


def impacts_guide(sub, impacts, empty):
    """The impact points (Show Impacts), red."""
    color = create(sub, "color", "color_impacts")
    color.setInput(0, impacts)
    set_menu(color, "class", "point")
    set_named(color, "color", (1.0, 0.2, 0.0))
    show = guide_switch(sub, "switch_show_impacts", empty, SHOW_IMPACTS)
    show.setInput(1, color)
    return before_start(sub, "switchif_beforestart_impact_guide", show, empty)


def collision_geometry_guide(sub, empty):
    """The external collision geometry, as RBD Bullet Solver's guide shows it (dopimport_collision, dimmed
    by half, behind Enable Collision Geometry and Show Collision Geometry; on by default)."""
    imported = dop_import(sub, "import_collision_geo", "collision", no_simulate=True)
    dim = wrangle(sub, "dim_collision_geo", [imported], COLLISION_GUIDE_VEX, run_over="primitive")
    show = guide_switch(sub, "switch_show_collision_geo", empty, USE_COLLISIONS, SHOW_COLLISION)
    show.setInput(1, scale_xform(sub, "unscale_collision_geo", dim, inverse=True))
    return before_start(sub, "switchif_beforestart_collision_geo", show, empty)


def output_nodes(sub, nulls, geometry, constraints, proxy, sim_points):
    """The OUT_* nodes. Before the Start Frame the inputs pass through, as RBD Bullet Solver (the proxy output shows the
    simulated proxy and the Proxy input before it)."""
    geometry = before_start(sub, "switchif_beforestart", geometry, nulls[GEO])
    constraints = before_start(sub, "switchif_beforestart_constraints", constraints, nulls[CONSTRAINTS])
    proxy = before_start(sub, "switchif_beforestart_proxy", proxy, nulls[PROXY])
    # With no Proxy input the Proxy output is empty, as RBD Bullet Solver's (the geometry is simulated then, but is
    # not repeated there).
    no_proxy = create(sub, "null", "no_proxy")  # nothing wired: empty geometry
    proxy = switch_on_spare_input(sub, "switch_proxy_connected", [no_proxy, proxy], nulls[PROXY])
    points = scale_wrangle(sub, "unscale_points", sim_points, UNSCALE_POINTS_VEX, inverse=True)
    add_scale = wrangle(sub, "add_scale", [points], ADD_SCALE_VEX)
    # The wrangle only without a `scale`: it copies every point.
    points = switch(sub, "switch_add_scale", [add_scale, points], f'haspointattrib("../{points.name()}", "scale")')
    for i, (name, src) in enumerate((("geometry", geometry), ("constraints", constraints), ("proxy", proxy),
                                     ("points", points))):
        out = create(sub, "output", f"OUT_{name}")
        out.setInput(0, src)
        out.parm("outputidx").set(i)
        if i in INPUT_COLORS:
            out.setColor(hou.Color(INPUT_COLORS[i]))
        if i == 0:
            out.setDisplayFlag(True)
            out.setRenderFlag(True)


def build_network(sub):
    """The asset's contents, inside the subnet `sub`. Returns the nodes whose parameters the
    asset promotes: (dopnet, solver, pieces)."""
    nulls = input_nulls(sub)
    # World Scale on every input, as RBD Bullet Solver's transform1 / 2 / 4 / 5 (the before-start
    # outputs pass the unscaled inputs).
    scaled = [scale_xform(sub, f"world_scale_{name[3:]}", null) for name, null in zip(INPUT_NULLS, nulls)]
    sim_source, pieces, emit_flags, collision = prepare_simulated(sub, nulls, scaled)
    build_ground_sops(sub)  # Ground Collision: the Height Field chain (the DOP network reads its end)
    dopnet, solver = simulation_network(sub, scaled, pieces, emit_flags, collision)

    points = simulation_points(sub)
    import_points, _, sim_points, _ = points
    geometry, proxy = moved_pieces(sub, nulls, scaled, sim_source, emit_flags, points)
    guide_constraints, constraints = solved_constraints(sub, nulls, sim_points, import_points)
    build_guide(sub, guide_constraints, solved_impacts(sub))
    output_nodes(sub, nulls, geometry, constraints, proxy, sim_points)
    layout(sub, SOLVER_LAYOUT)
    return dopnet, solver, dopnet.node("pieces")
