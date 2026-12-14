"""Box3D Solver SOP: the inner SOP network (input preparation, scaling, start-frame switches, build_network)."""

import hou

import b3d_hda
import b3d_prepare
from b3d_hda import layout, set_operation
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
    set_menu,
    set_named,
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
    FETCH_GEOMETRY,
    REPLICATE,
    set_toggles,
    STATIC_NULL,
    switch_on_spare_input,
    START_FRAME,
    ATTRIBS_TO_COPY,
    TRANSFER_ATTRIBUTES,
    TRANSFER_TO,
    USE_COLLISIONS,
    WORLD_SCALE,
    WORLD_SCALE_TOGGLE,
    warn,
)
from b3d_solver_emit import (EMIT_ATTRIB, emit_constraints, emit_pieces, emit_render, replicate_points,
                             replicate_render, replicate_source)
from b3d_solver_ground import build_ground_sops
from b3d_solver_dops import build_dops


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
    return b3d_prepare.prepare_input(sub, src, name, pack, warn, assemble_parms=parms, collision=collision)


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
# they follow too. Every float setting of Box3D's nodes is listed (the build warns otherwise), so a new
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
    place = create(sub, "attribwrangle", f"refused_{name}")
    place.setInput(0, points)
    place.setInput(1, import_points)
    place.parm("class").set("point")
    place.parm("snippet").set(REFUSED_VEX)
    pick = create(sub, "switch", f"switch_refused_{name}")
    pick.setInput(0, points)
    pick.setInput(1, place)
    pick.parm("input").setExpression(f'haspointattrib("../{import_points.name()}", "box3d_sourcerefused")',
                                     hou.exprLanguage.Hscript)
    return pick


def drawn_points(sub, points, import_points, name):
    """`points` (the simulation points, or `import_points` itself) as the Geometry and Proxy outputs move the pieces by:
    an animated, inactive piece with `deforming` is held still (DRAWN_POINTS_VEX). The wrangle sits behind a Switch that
    takes it only while `import_points` has all three attributes (no `active` is active), as scale_wrangle's: it copies every point.
    Refused pieces are then placed against their start rest (refused_points). Returns the last Switch."""
    hold = create(sub, "attribwrangle", f"hold_{name}")
    hold.setInput(0, points)
    hold.setInput(1, import_points)
    hold.parm("class").set("point")
    hold.parm("snippet").set(DRAWN_POINTS_VEX)
    pick = create(sub, "switch", f"switch_hold_{name}")
    pick.setInput(0, points)
    pick.setInput(1, hold)
    pick.parm("input").setExpression(
        " && ".join(f'haspointattrib("../{import_points.name()}", "{flag}")'
                    for flag in ("active", "animated", "deforming")), hou.exprLanguage.Hscript)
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
    fold = create(sub, "attribwrangle", f"fold_pscale{suffix}")
    fold.setInput(0, import_points)
    fold.parm("class").set("point")
    fold.parm("snippet").set(FOLD_PSCALE_VEX)
    pick = create(sub, "switch", f"switch_fold_pscale{suffix}")
    pick.setInput(0, import_points)
    pick.setInput(1, fold)
    pick.parm("input").setExpression(f'haspointattrib("../{import_points.name()}", "pscale")', hou.exprLanguage.Hscript)
    return pick


def unfold_pscale(sub, points, name):
    """`points` as a Transform Pieces takes them (UNFOLD_PSCALE_VEX), behind a Switch that takes the wrangle only while
    they have a `pscale`, which the simulation points do when it is a Transfer Attribute. Returns the Switch."""
    unfold = create(sub, "attribwrangle", f"unfold_pscale_{name}")
    unfold.setInput(0, points)
    unfold.parm("class").set("point")
    unfold.parm("snippet").set(UNFOLD_PSCALE_VEX)
    pick = create(sub, "switch", f"switch_unfold_pscale_{name}")
    pick.setInput(0, points)
    pick.setInput(1, unfold)
    pick.parm("input").setExpression(f'haspointattrib("../{points.name()}", "pscale")', hou.exprLanguage.Hscript)
    return pick


def keep_points(sub, src, name):
    """`src`'s points without its primitives. Returns the node, `name`."""
    node = create(sub, "add", name)
    node.setInput(0, src)
    if node.parm(POINTS_ONLY_PARM) is None or not set_named(node, POINTS_ONLY_PARM, 1):
        warn(f"{node.path()}: no Delete Geometry But Keep the Points toggle; removing primitives in VEX")
        node.destroy()
        node = create(sub, "attribwrangle", name)
        node.setInput(0, src)
        node.parm("class").set("primitive")
        node.parm("snippet").set(POINTS_ONLY_VEX)
    return node


def start_frame_expr(dopnet):
    """HScript for the asset's Start Frame from a node directly inside the asset (the promoted
    parameter has the DOP network's name), or None."""
    return f'ch("../{START_FRAME}")' if dopnet.parm(START_FRAME) is not None else None


def before_start(sub, dopnet, name, result, original):
    """RBD Bullet Solver's switchif_beforestart: `original` before the Start Frame, else `result`. A Switch: a Switch If
    copies its input, every packed piece with it."""
    sw = create(sub, "switch", name)
    sw.setInput(0, result)
    sw.setInput(1, original)
    start = start_frame_expr(dopnet)
    if start is None:
        warn(f"{sw.path()}: no Start Frame; the simulated result is shown always")
    else:
        sw.parm("input").setExpression(f"$FF < {start}", hou.exprLanguage.Hscript)
    return sw


def build_ground_guide(sub, dopnet, empty):
    """The ground in the viewport. A Ground Box is the Ground Plane DOP's DisplayGeometry (DOP Import, scaled back
    by World Scale) with the collision box on top (Size, Position and Rotation of Ground Collision, in the inputs'
    units); each is closed polygons while Show Ground as is Solid, or lines while Wireframe. A Height Field is the
    DOP Import of its geometry. Chosen by Ground Type and Show Ground, nothing before the Start Frame."""
    def ground_import(name, data_path):
        node = create(sub, "dopimport", name)
        node.parm("doppath").set("../dopnet")
        node.parm("objpattern").set(GROUND_OBJECT)
        set_menu(node, "importstyle", FETCH_GEOMETRY)
        set_named(node, "geodatapath", data_path)
        set_named(node, "donotsim", 1)
        set_named(node, "keepworldspacepos", 0)
        return node

    # The box: its top face on the local plane y = 0, Size deep below it, then posed by Position / Rotation.
    box = create(sub, "box", "ground_box")
    for i, axis in enumerate("xyz"):
        box.parm(f"size{axis}").setExpression(f'ch("../groundsize{axis}")', hou.exprLanguage.Hscript)
    box.parm("ty").setExpression('-ch("../groundsizey") / 2', hou.exprLanguage.Hscript)
    pose = create(sub, "xform", "pose_ground_box")
    pose.setInput(0, box)
    for axis in "xyz":
        pose.parm(f"t{axis}").setExpression(f'ch("../ground_pos{axis}")', hou.exprLanguage.Hscript)
        pose.parm(f"r{axis}").setExpression(f'ch("../ground_rot{axis}")', hou.exprLanguage.Hscript)
    try:
        lines = create(sub, "convertline", "ground_box_edges")
        lines.setInput(0, pose)
    except RuntimeError as e:
        warn(f"{e}; Show Ground as Wireframe draws the solid box")
        lines = pose
    style = create(sub, "switch", "switch_ground_style")
    style.setInput(0, pose)
    style.setInput(1, lines)
    style.parm("input").setExpression(f'ch("../{SHADE_GROUND}")', hou.exprLanguage.Hscript)
    box_out = style

    plane = ground_import("import_ground_plane", "DisplayGeometry")
    try:
        plane_lines = create(sub, "convertline", "ground_plane_lines")
        plane_lines.setInput(0, plane)
    except RuntimeError as e:
        warn(f"{e}; the ground plane is drawn solid whatever Show Ground as says")
        plane_lines = plane
    plane_style = create(sub, "switch", "switch_ground_plane_style")
    plane_style.setInput(0, plane)
    plane_style.setInput(1, plane_lines)
    plane_style.parm("input").setExpression(f'ch("../{SHADE_GROUND}")', hou.exprLanguage.Hscript)
    plane_scaled = scale_xform(sub, "unscale_ground_plane", plane_style, inverse=True)
    plane_out = create(sub, "merge", "merge_ground_box")
    plane_out.setInput(0, plane_scaled)
    plane_out.setInput(1, box_out)

    field = ground_import("import_ground_field", "Geometry")
    field_out = field
    try:
        xform = create(sub, "heightfield_xform", "unscale_ground_field")
        xform.setInput(0, field)
        if xform.parm("scale") is not None:
            xform.parm("scale").setExpression(f"1 / {SCALE_FACTOR}", hou.exprLanguage.Hscript)
        unscale = create(sub, "switch", "switch_unscale_ground_field")
        unscale.setInput(0, xform)
        unscale.setInput(1, field)
        unscale.parm("input").setExpression(
            f'if(ch("../{WORLD_SCALE_TOGGLE}"), ch("../{WORLD_SCALE}") == 1, 1)', hou.exprLanguage.Hscript)
        field_out = unscale
    except RuntimeError as e:
        warn(f"{e}; World Scale does not scale the ground height field in the viewport")

    choose = create(sub, "switch", "switch_ground_guide")
    choose.setInput(0, empty)
    choose.setInput(1, plane_out)
    choose.setInput(2, field_out)
    choose.parm("input").setExpression(f'ch("../{USE_GROUND}") * ch("../{SHOW_GROUND}") * ch("../{VISUALIZE}")', hou.exprLanguage.Hscript)
    return before_start(sub, dopnet, "switchif_beforestart_ground", choose, empty)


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
    points = create(sub, "switch", MOVE_POINTS)
    points.setInput(0, solved_points)
    points.setInput(1, sim_points)
    points.parm("input").setExpression(f'ch("../{REPLICATE}")', hou.exprLanguage.Hscript)
    move = create(sub, "box3d_move_pieces", MOVE_PIECES)
    points = drawn_points(sub, points, solved_points, "move_points")
    for i, node in enumerate((pieces, points, simulated, xform)):
        move.setInput(i, node)
    # The list Transform Pieces copies, which decides whether it is needed.
    set_named(move, ATTRIBS_TO_COPY, f'`chs("../{xform.name()}/{ATTRIBS_TO_COPY}")`')
    return move


# Render pieces named on both their primitives and their points, as RBD Bullet Solver's: update_name_to_pt and
# update_name_to_prims fill the empty names of each from the other before the pieces are moved (a merge of the two kinds
# leaves both partly empty), and attribpromote_name leaves the point's on the primitives afterwards.
BOTH_NAMES_EXPR = 'hasprimattrib(opinputpath(".", 0), "name") && haspointattrib(opinputpath(".", 0), "name")'
POINT_NAMES_FILL_VEX = 'int prims[] = pointprims(0, i@ptnum);\nif (len(prims) > 0) s@name = prim(0, "name", prims[0]);'
PRIM_NAMES_FILL_VEX = 'int pt = primpoint(0, i@primnum, 0);\nif (pt >= 0) s@name = point(0, "name", pt);'


def when_both_names(sub, name, src, result):
    """A Switch giving `result` instead of `src` while `src` has `name` on its primitives and its points."""
    pick = create(sub, "switch", name)
    pick.setInput(0, src)
    pick.setInput(1, result)
    pick.parm("input").setExpression(BOTH_NAMES_EXPR, hou.exprLanguage.Hscript)
    return pick


def fill_names(sub, src, kind):
    """`src` with every empty point and primitive `name` filled from the other, where it has both. Returns the Switch."""
    last = src
    for label, run_over, grouptype, snippet in (("point", "point", "points", POINT_NAMES_FILL_VEX),
                                                ("prim", "primitive", "prims", PRIM_NAMES_FILL_VEX)):
        fill = create(sub, "attribwrangle", f"fill_{label}_names_{kind}")
        fill.setInput(0, last)
        fill.parm("class").set(run_over)
        fill.parm("group").set('@name==""')
        set_menu(fill, "grouptype", grouptype)
        fill.parm("snippet").set(snippet)
        last = fill
    return when_both_names(sub, f"switch_fill_names_{kind}", src, last)


def names_to_prims(sub, moved, kind):
    """The moved pieces with one `name`, on the primitives, where they have both. Returns the Switch."""
    promote = create(sub, "attribpromote", f"promote_name_{kind}")
    promote.setInput(0, moved)
    set_menu(promote, "inclass", "point")
    set_menu(promote, "outclass", "primitive")
    set_named(promote, "inname", "name")
    return when_both_names(sub, f"switch_promote_name_{kind}", moved, promote)


def deforming_pieces(sub, current, at_start, pieces, name):
    """`current` for the pieces with `deforming` set, `at_start` for the rest, in `current`'s order
    (CURRENT_DEFORMING_VEX). Both are named. `pieces`: the imported simulation points. Points no primitive uses are
    `current`'s. Returns the last node."""
    kept = []
    for label, source, other, snippet in (("current", current, at_start, CURRENT_DEFORMING_VEX),
                                          ("start", at_start, current, START_DEFORMING_VEX)):
        order = create(sub, "attribwrangle", f"order_points_{label}_{name}")
        order.setInput(0, source)
        order.setInput(1, other)
        order.parm("class").set("point")
        order.parm("snippet").set(ORDER_VEX[label])
        pick = create(sub, "attribwrangle", f"pick_{label}_{name}")
        pick.setInput(0, order)
        pick.setInput(1, other)
        pick.setInput(2, pieces)
        pick.parm("class").set("primitive")
        pick.parm("snippet").set(snippet)
        kept.append(pick)
    both = create(sub, "merge", f"merge_deforming_{name}")
    for i, node in enumerate(kept):
        both.setInput(i, node)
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


def rest_source(sub, dopnet, src, name, current, pieces):
    """What the Geometry / Proxy outputs move: the input as of the Start Frame (Time Shift), as RBD Bullet Solver's
    timeshift1, since the simulation points carry each piece's motion since then; an input that moves on its own would
    otherwise move twice (a kinematic piece drawn twice as far). The result is named, as `current` (`src` named) is, and
    while the input has a `deforming` attribute the pieces that have it set are the current frame's instead
    (deforming_pieces, with `pieces`, the imported simulation points), as Bullet's switchif_deforming.
    Returns the Switch."""
    start = start_frame_expr(dopnet)
    if start is None:
        warn("no Start Frame on the DOP network: the Geometry output moves the current input")
        return current
    at_start = create(sub, "timeshift", f"at_start_{name}")
    at_start.setInput(0, src)
    if at_start.parm("frame") is None:
        warn(f"{at_start.path()} has no Frame: the Geometry output moves the current input")
        at_start.destroy()
        return current
    at_start.parm("frame").setExpression(start, hou.exprLanguage.Hscript)
    start_named = prepare_input(sub, at_start, f"names_{name}", pack=False)
    pick = create(sub, "switch", f"switch_deforming_{name}")
    pick.setInput(0, start_named)
    pick.setInput(1, deforming_pieces(sub, current, start_named, pieces, name))
    pick.parm("input").setExpression(
        " || ".join(f'has{owner}attrib("../{src.name()}", "deforming")' for owner in ("point", "prim")),
        hou.exprLanguage.Hscript)
    return pick


def scale_xform(sub, name, src, inverse=False):
    """A Transform SOP scaling `src` uniformly by the World Scale (or its inverse), and the Switch that uses it
    only while scaling. Returns the switch."""
    xf = create(sub, "xform", name)
    xf.setInput(0, src)
    p = xf.parm("scale")
    if p is None:
        warn(f"{xf.path()} has no Uniform Scale (scale); World Scale ignored there")
    else:
        p.setExpression(f"1 / {SCALE_FACTOR}" if inverse else SCALE_FACTOR, hou.exprLanguage.Hscript)
    # Behind a Switch that takes it only while scaling (as scale_wrangle's): a Transform by 1 still copies every point.
    sw = create(sub, "switch", f"switch_{name}")
    sw.setInput(0, src)
    sw.setInput(1, xf)
    sw.parm("input").setExpression(SCALE_ACTIVE, hou.exprLanguage.Hscript)
    return sw


def scale_wrangle(sub, name, src, snippet, inverse, run_over="point"):
    """A wrangle with a `scale` spare parameter (the World Scale, or its inverse) running `snippet`,
    and the Switch that uses it only while scaling, as Bullet's switch_scale*. Returns the switch."""
    wr = create(sub, "attribwrangle", name)
    wr.setInput(0, src)
    wr.parm("class").set(run_over)
    wr.addSpareParmTuple(hou.FloatParmTemplate(WORLD_SCALE, "Scale", 1, default_value=(1.0,)))
    wr.parm(WORLD_SCALE).setExpression(f"1 / {SCALE_FACTOR}" if inverse else SCALE_FACTOR,
                                       hou.exprLanguage.Hscript)
    wr.parm("snippet").set(snippet)
    wr.parm("vex_precision").set("64")  # as the move wrangles: P is scaled
    sw = create(sub, "switch", f"switch_{name}")
    sw.setInput(0, src)
    sw.setInput(1, wr)
    sw.parm("input").setExpression(SCALE_ACTIVE, hou.exprLanguage.Hscript)
    return sw


def finish_false_color(asset):
    """False Color Mode's bound attribute (the asset's parameters must exist for the expression)."""
    node = asset.node("false_color_value")
    if node is None:
        warn("no false_color_value: False Color Mode does nothing")
        return
    node.parm("bindname1").setExpression(FALSE_COLOR_BOUND, hou.exprLanguage.Hscript)


def scale_settings(asset):
    """SCALED_SETTINGS: each inner channel reference times the World Scale to its power."""
    for inner_path, name, power in SCALED_SETTINGS:
        inner = asset.node(inner_path)
        tup = inner.parmTuple(name) if inner is not None else None
        if tup is None:
            warn(f"World Scale: no {inner_path}/{name}; it is not scaled")
            continue
        rel = inner.relativePathTo(asset)
        factor = f'if(ch("{rel}/{WORLD_SCALE_TOGGLE}"), ch("{rel}/{WORLD_SCALE}"), 1)'
        for p in tup:
            try:
                expr = p.expression()
            except hou.OperationFailed:
                expr = None
            if not expr:
                warn(f"World Scale: {p.path()} is not a channel reference; it is not scaled")
                continue
            if power == 1:
                p.setExpression(f"({expr}) * {factor}", hou.exprLanguage.Hscript)
            else:
                p.setExpression(f"({expr}) * pow({factor}, {power})", hou.exprLanguage.Hscript)


def scale_solver(asset):
    """The Box3D Solver DOP's World Scale: the asset's while it is on, else 1. The solver reads the point forces,
    the drag, speed limits and wind attributes through it (Box3DMotion.cpp, Box3DForces.cpp), so POPs write them in
    the scene's units."""
    solver = asset.node("dopnet/box3d_solver")
    parm = solver.parm(DOP_WORLD_SCALE) if solver is not None else None
    if parm is None:
        warn(f"World Scale: no dopnet/box3d_solver/{DOP_WORLD_SCALE}; forces, drag, limits and wind are not scaled")
        return
    rel = solver.relativePathTo(asset)
    parm.setExpression(f'if(ch("{rel}/{WORLD_SCALE_TOGGLE}"), ch("{rel}/{WORLD_SCALE}"), 1)', hou.exprLanguage.Hscript)


def scale_joint_settings(asset):
    """World Scale on the inner relationship nodes: each setting with a length or force in it becomes
    its value times the scale to its power (JOINT_SCALE_POWERS, SIDEFX_SCALE_POWERS), Set Initial so
    the expression is used. Box3D's nodes' float settings must all be classified."""
    for _, name in RELATIONSHIPS:
        node = asset.node(f"dopnet/{name}")
        if node is None:
            continue
        box3d = node.type().name().startswith("box3d_")
        rel = node.relativePathTo(asset)
        factor = f'if(ch("{rel}/{WORLD_SCALE_TOGGLE}"), ch("{rel}/{WORLD_SCALE}"), 1)'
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
                warn(f"World Scale: {node.path()}/{pname} has no power in JOINT_SCALE_POWERS; it is not scaled")
                continue
            if not power:
                continue
            for p in node.parmTuple(pname):
                try:
                    expr = p.expression()
                except hou.OperationFailed:
                    expr = None
                base = f"({expr})" if expr else repr(p.eval())
                scaled = factor if power == 1 else f"pow({factor}, {power})"
                p.setExpression(f"{base} * {scaled}", hou.exprLanguage.Hscript)
            set_operation(node, pname, "initial", warn)


# A collision point with a piece's name is dropped: the solver joins a constraint to the piece.
PIECE_NAMES_VEX = """if (findattribval(1, "point", "name", s@name) >= 0) removepoint(0, i@ptnum);
"""


def move_collision_anchors(sub, network):
    """`network` with its anchors on packed colliders moved with them, where the joints hold them (RBD Bullet Solver
    joins no constraint to a collision piece, and leaves them): box3d_move_pieces again, by the collision object's
    points, with Transform Pieces as its fallback input. Behind a Switch that takes it only for colliders that can move
    or are scaled. Returns the Switch."""
    colliders = create(sub, "dopimport", "import_collision_points")
    colliders.parm("doppath").set("../dopnet")
    colliders.parm("objpattern").set("collision")
    set_menu(colliders, "importstyle", FETCH_GEOMETRY)
    set_toggles(colliders, POINTS_TOGGLES)
    own = create(sub, "attribwrangle", "drop_piece_names")
    # Points alone: Transform Pieces would apply a target's packed primitive in place of its orient and pivot.
    own.setInput(0, keep_points(sub, colliders, "collision_points_only"))
    own.setInput(1, sub.node(MOVE_POINTS))
    own.parm("class").set("point")
    own.parm("snippet").set(PIECE_NAMES_VEX)
    # Transform Pieces applies `pscale` itself, box3d_move_pieces takes it in `scale`.
    xform = create(sub, "xformpieces", "transform_collision_anchors")
    xform.setInput(0, network)
    xform.setInput(1, own)
    move = create(sub, "box3d_move_pieces", "move_pieces_collision_anchors")
    move.setInput(0, network)
    move.setInput(1, fold_pscale(sub, own, "_collision"))
    move.setInput(3, xform)
    move.parm("constraints").set(1)
    pick = create(sub, "switch", "switch_collision_anchors")
    pick.setInput(0, network)
    pick.setInput(1, move)
    source = '"../IN_collision"'
    scaled = " || ".join(f'haspointattrib({source}, "{name}")' for name in ("active", "pscale", "scale"))
    pick.parm("input").setExpression(
        f'ch("../{USE_COLLISIONS}") && !ch("../{COLLISION_SOURCE}") && npoints({source}) > 0 && '
        f'(ch("../{COLLISION_TYPE}") > 0 || {scaled})', hou.exprLanguage.Hscript)
    return pick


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
    move = create(sub, "attribwrangle", "move_deforming_anchors")
    move.setInput(0, network)
    move.setInput(1, pieces)
    move.parm("class").set("point")
    move.parm("snippet").set(DEFORMING_ANCHORS_VEX)
    pick = create(sub, "switch", "switch_deforming_anchors")
    pick.setInput(0, network)
    pick.setInput(1, move)
    pick.parm("input").setExpression(
        f'haspointattrib("../{pieces.name()}", "deforming") && haspointattrib("../{network.name()}", "current_P")',
        hou.exprLanguage.Hscript)
    return pick


def collision_rest(sub, dopnet, collision):
    """The prepared collision with its rest from the start frame (COLLISION_REST_VEX). Returns the
    node feeding the DOP network's collision input: a Switch that passes the collision as it is once the Start Frame
    has gone, unless Collision Type is Deforming. restxform, pivot and orient are read only when the collision object
    is made; an Animated collider's pose is read from its packed transform and name (the solver's followSourceSops), so
    the wrangle and the Time Shift would cook every frame for nothing."""
    at_start = create(sub, "timeshift", "collision_at_start")
    at_start.setInput(0, collision)
    p = at_start.parm("frame")
    if dopnet.parm(START_FRAME) is None or p is None:
        warn("no Start Frame on the DOP network or no Frame on the Time Shift: the collision's rest is "
             "its current transform")
    else:  # the asset's promoted Start Frame (same name as the DOP network's)
        p.setExpression(f'ch("../{START_FRAME}")', hou.exprLanguage.Hscript)
    rest = create(sub, "attribwrangle", "collision_rest")
    rest.setInput(0, collision)
    rest.setInput(1, at_start)
    rest.parm("snippet").set(COLLISION_REST_VEX)
    # Switch, not Switch If: it cooks only the input it takes.
    skip = create(sub, "switch", "switch_collision_rest")
    skip.setInput(0, collision)
    skip.setInput(1, rest)
    start = start_frame_expr(dopnet)
    if start is None:
        warn(f"{skip.path()}: no Start Frame; the collision's rest is made every frame")
        skip.parm("input").set(1)
    else:
        skip.parm("input").setExpression(f'ch("../{COLLISION_TYPE}") == 2 || $FF <= {start}',
                                         hou.exprLanguage.Hscript)
    return skip


def build_network(sub):
    """The asset's contents, inside the subnet `sub`. Returns the nodes whose parameters the
    asset promotes: (dopnet, solver, pieces)."""
    ins = sub.indirectInputs()
    for i, rgb in INPUT_COLORS.items():
        ins[i].setColor(hou.Color(rgb))
    nulls = []
    for i, name in enumerate(["IN_geometry", "IN_constraints", "IN_proxy", "IN_collision"]):
        n = create(sub, "null", name)
        n.setInput(0, ins[i])
        if i in NULL_COLORS:
            n.setColor(hou.Color(NULL_COLORS[i]))
        nulls.append(n)

    # World Scale on every input, as RBD Bullet Solver's transform1 / 2 / 4 / 5 (the before-start
    # outputs pass the unscaled inputs).
    scaled = [scale_xform(sub, f"world_scale_{n[3:]}", nulls[i]) for i, n in
              enumerate(["IN_geometry", "IN_constraints", "IN_proxy", "IN_collision"])]

    # What is simulated: the proxy when connected, else the geometry; packed and named (pack mode).
    sim_source = create(sub, "switch", "sim_source")
    sim_source.setInput(0, scaled[GEO])
    sim_source.setInput(1, scaled[PROXY])
    switch_on_spare_input(sim_source, nulls[PROXY])
    sim_prepared = prepare_input(sub, sim_source, "prepare_pieces", pack=True)
    # Collision: packed and named, rest from the start frame.
    # Empty unless the colliders are packed pieces (not Collide As Static Object, nor with Enable Collision Geometry off):
    # the DOP network cooks all its inputs.
    use_packed = create(sub, "switch", "switch_collision_packed")
    use_packed.setInput(0, create(sub, "null", "no_collision_packed"))  # nothing wired: empty geometry
    use_packed.setInput(1, scaled[COLLISION])
    use_packed.parm("input").setExpression(f'ch("../{USE_COLLISIONS}") && !ch("../{COLLISION_SOURCE}")',
                                           hou.exprLanguage.Hscript)
    collision_prepared = prepare_input(sub, use_packed, "prepare_collision", pack=True, collision=True)
    # Bullet's collisiongroup / collisionignore names as collision bits, numbered over both.
    sim_pieces = b3d_prepare.collision_names(sub, "collision_names_pieces", sim_prepared, collision_prepared, warn)
    collision_pieces = b3d_prepare.collision_names(sub, "collision_names_collision", collision_prepared,
                                                   sim_prepared, warn)
    sim_scaled = scale_wrangle(sub, "scale_attributes", sim_pieces, SCALE_ATTRIBS_VEX, inverse=False)
    # Emit RBDs: the emitting pieces renamed with the frame (b3d_solver_emit.py); emit_flags looks them up.
    sim_emitted, emit_flags = emit_pieces(sub, sim_scaled)
    # Replicate RBDs: each piece's name as __sourcename, which copies made in the simulation carry.
    sim_emitted = replicate_source(sub, sim_emitted)

    # Ground Collision: the Height Field chain (the DOP network reads its end).
    build_ground_sops(sub)

    # The DOP network, its context geometry three streams (read inside by Geometry Source, CONTEXT_GEOMETRY).
    dopnet = create(sub, "dopnet", "dopnet")
    dopnet.setInput(DOP_PIECES, build_active_age_sop(sub, build_age_sop(sub, sim_emitted)))
    constraints = build_constraint_age_sop(sub, emit_constraints(sub, scale_wrangle(
        sub, "scale_constraint_attribs", scaled[CONSTRAINTS], SCALE_CONSTRAINTS_VEX, inverse=False,
        run_over="primitive"), emit_flags))
    add_break_entries(constraints)  # Break Thresholds: the solver reads them from here
    dopnet.setInput(DOP_CONSTRAINTS, constraints)
    # Collision Type Deforming: the colliders' `deforming`, so the solver rebuilds their shapes every step.
    deforming = b3d_hda.attribute_create(sub, "collision_deforming", [
        ("deforming", "int", [f'ch("../{COLLISION_TYPE}") == 2'])], warn)
    rest = collision_rest(sub, dopnet, collision_pieces)
    deforming.setInput(0, rest)
    # 0 is what a missing one means, so it is only written for Deforming, or over the input's own.
    set_deforming = create(sub, "switch", "switch_collision_deforming")
    set_deforming.setInput(0, rest)
    set_deforming.setInput(1, deforming)
    set_deforming.parm("input").setExpression(
        f'ch("../{COLLISION_TYPE}") == 2 || haspointattrib(opinputpath(".", 0), "deforming")', hou.exprLanguage.Hscript)
    dopnet.setInput(DOP_COLLISION, set_deforming)
    # Collide As Static Object: the same input unpacked, for the Static Object to read by path. Empty otherwise: the DOP
    # network cooks all its inputs, and unpacking animated pieces every frame is slow.
    unpacked = create(sub, "unpack", "collision_unpack")
    unpacked.setInput(0, scaled[COLLISION])
    use_static = create(sub, "switch", "switch_collision_static")
    use_static.setInput(0, create(sub, "null", "no_collision_static"))  # nothing wired: empty geometry
    use_static.setInput(1, unpacked)
    use_static.parm("input").setExpression(f'ch("../{USE_COLLISIONS}") && ch("../{COLLISION_SOURCE}")',
                                           hou.exprLanguage.Hscript)
    create(sub, "null", STATIC_NULL).setInput(0, use_static)
    dopnet.setInput(DOP_STATIC, sub.node(STATIC_NULL))
    for child in dopnet.children():
        child.destroy()
    solver = build_dops(dopnet)
    layout(dopnet, DOP_LAYOUT)

    # Simulation points, the fourth output, as RBD Bullet Solver's: one point per piece with P, name,
    # orient (the rotation since rest), pivot (the rest position), restxform (the packed transform at
    # rest), v, w, id and the Transfer Attributes.
    import_points = create(sub, "dopimport", "import_points")
    import_points.parm("doppath").set("../dopnet")
    import_points.parm("objpattern").set("pieces")
    set_menu(import_points, "importstyle", FETCH_GEOMETRY)
    set_toggles(import_points, POINTS_TOGGLES)
    solved_points = fold_pscale(sub, import_points)
    points_only = keep_points(sub, solved_points, "points_only")
    sim_points = create(sub, "attribdelete", "sim_points")
    sim_points.setInput(0, points_only)
    sim_points.parm("ptdel").set(f'{POINTS_KEEP} `chs("../{TRANSFER_ATTRIBUTES}")` '
                                 f'`ifs(ch("../{REPLICATE}"), "__sourcename __restxform", "")`')
    if not set_named(sim_points, "negate", 1):  # Delete Non Selected
        # Without the inverse toggle the list would delete exactly what must stay: keep everything.
        sim_points.parm("ptdel").set("")
    # Replicate RBDs: the copies made in the simulation renamed <name>_r<n>, and a point per copy for its render piece.
    sim_points, replicas = replicate_points(sub, sim_points)

    # Geometry and proxy follow the simulation points, as RBD Bullet Solver: Transform Pieces by name
    # with no rest input, each point's transform being its motion since rest (pivot, orient, P). Each
    # output keeps its input's packing (names mode).
    # Emit RBDs: the pieces' emit flags as of the frame the render pieces come from (b3d_solver_emit.emit_render).
    flags_rest = rest_source(sub, dopnet, emit_flags, "emit_flags", emit_flags, import_points)
    named = {}
    held_points = unfold_pscale(sub, drawn_points(sub, sim_points, solved_points, "sim_points"), "drawn")
    for kind, src in (("geometry", scaled[GEO]), ("proxy", sim_source)):
        current = prepare_input(sub, src, f"names_now_{kind}", pack=False)
        rest = rest_source(sub, dopnet, src, kind, current, import_points)
        # Emit RBDs: the emitting render pieces are the ones the simulation stored when each was emitted, from the
        # input of that frame.
        render = emit_render(sub, rest, current, emit_flags, flags_rest, kind)
        named[kind] = replicate_render(sub, fill_names(sub, render, kind), replicas, kind)  # a render piece per copy
    # What was simulated, for the Geometry output's remove_deleted: the proxy render pieces when a proxy is connected
    # (RBD Bullet Solver's input 2), from the same frame as the geometry's, so a piece that has left the input since
    # still counts; else the geometry's own.
    simulated = create(sub, "switch", "simulated_render")
    simulated.setInput(0, named["geometry"])
    simulated.setInput(1, named["proxy"])
    switch_on_spare_input(simulated, nulls[PROXY])
    pieces_out = []
    for name in ("transform_geometry", "transform_proxy"):
        kind = name[len('transform_'):]
        removed = create(sub, "attribwrangle", f"remove_deleted_{kind}")
        removed.setInput(0, named[kind])
        removed.setInput(1, sim_points)
        if name == "transform_geometry":
            removed.setInput(2, simulated)
        removed.parm("class").set("primitive")
        removed.parm("snippet").set(REMOVE_DELETED_VEX)
        xform = create(sub, "xformpieces", name)
        xform.setInput(0, removed)
        xform.setInput(1, held_points)
        copy_attributes(xform, TRANSFER_TO[name][0])
        moved = (fast_transform(sub, named[kind], solved_points, sim_points, simulated, xform)
                 if name == "transform_geometry"
                 else xform)
        pieces_out.append(scale_xform(sub, f"unscale_{kind}", names_to_prims(sub, moved, kind), inverse=True))
    geo_out, proxy_out = pieces_out

    # Constraints as the solver left them: the network is attached to the pieces object
    # (Attach Internal Constraints to Object) as its ConstraintGeometry data, imported as is.
    import_con = create(sub, "dopimport", "import_constraints")
    import_con.parm("doppath").set("../dopnet")
    import_con.parm("objpattern").set("pieces")
    set_menu(import_con, "importstyle", FETCH_GEOMETRY)
    set_named(import_con, "geodatapath", "ConstraintGeometry")
    set_toggles(import_con, CONSTRAINTS_TOGGLES)
    # The solver does not move the network's points: Transform Pieces carries each point with the piece
    # its `name` names, and points anchored to the world (no name) keep their place, as RBD Bullet Solver. Those on
    # collision pieces are moved after (move_collision_anchors).
    # Export Broken Constraints off: the broken group's primitives removed first (as RBD Bullet Solver).
    blast_broken = create(sub, "blast", "blast_broken")
    blast_broken.setInput(0, import_con)
    blast_broken.parm("group").set("broken")
    keep_broken = create(sub, "switchif", "switchif_keepbroken")
    keep_broken.setInput(0, blast_broken)
    keep_broken.setInput(1, import_con)
    keep_broken.parm("expr1").setExpression(f'ch("../{KEEP_BROKEN}")', hou.exprLanguage.Hscript)
    con_xform = create(sub, "xformpieces", "transform_constraints")
    con_xform.setInput(0, keep_broken)
    con_xform.setInput(1, unfold_pscale(sub, sim_points, "constraints"))
    reset_anchors = create(sub, "attribwrangle", "reset_world_anchors")
    reset_anchors.setInput(0, con_xform)
    reset_anchors.setInput(1, keep_broken)
    reset_anchors.parm("group").set('@name=="-1" @name==""')
    reset_anchors.parm("grouptype").set("points")
    reset_anchors.parm("snippet").set(RESET_ANCHORS_VEX)
    # The faster path, as the Geometry output's: Transform Pieces and reset_world_anchors are its fallback input.
    move_con = create(sub, "box3d_move_pieces", MOVE_CONSTRAINTS)
    move_con.setInput(0, keep_broken)
    move_con.setInput(1, sub.node(MOVE_POINTS))
    move_con.setInput(3, reset_anchors)
    move_con.parm("constraints").set(1)
    anchored = deforming_anchors(sub, move_collision_anchors(sub, move_con), import_points)
    con_attribs = scale_wrangle(sub, "unscale_constraint_attribs", anchored, UNSCALE_CONSTRAINTS_VEX, inverse=True,
                                run_over="primitive")
    con_out = create(sub, "switch", "constraints_result")
    con_out.setInput(0, nulls[CONSTRAINTS])
    beyond_rest = create(sub, "attribwrangle", "distance_beyond_rest")
    beyond_rest.setInput(0, con_attribs)
    beyond_rest.parm("class").set("primitive")
    beyond_rest.parm("snippet").set(BEYOND_REST_VEX)
    con_unscaled = scale_xform(sub, "unscale_constraints", beyond_rest, inverse=True)
    # The solver's own bookkeeping stays inside (RBD Bullet Solver's attribdelete_primid deletes every `__` primitive
    # attribute): `__primid` and the Break Thresholds entries, which a later DOP network would act on.
    con_clean = create(sub, "attribdelete", "delete_internal_constraint_attribs")
    con_clean.setInput(0, con_unscaled)
    con_clean.parm("primdel").set("__*")
    con_clean.parm("dtldel").set("box3d_breaks")
    con_out.setInput(1, con_clean)
    switch_on_spare_input(con_out, nulls[CONSTRAINTS])
    # Also when the network holds lines with nothing wired into Constraints: the pins' (as RBD Bullet Solver's output).
    con_out.parm("input").setExpression(f'npoints(-1) > 0 || nprims("../{import_con.name()}") > 0',
                                        hou.exprLanguage.Hscript)

    # Impacts: the pieces object's Impacts records as points (only when Add Impact Data is on and
    # something pulls IMPACTS, e.g. the Object Merge Fetch Impacts makes).
    import_impacts = create(sub, "dopimportrecords", "import_impacts")
    set_named(import_impacts, "doppath", "../dopnet")
    set_named(import_impacts, "objpattern", "pieces")
    set_named(import_impacts, "datapath", "Impacts")
    set_named(import_impacts, "record", "Impacts")
    impacts_unscaled = scale_wrangle(sub, "unscale_impacts", import_impacts, UNSCALE_IMPACTS_VEX, inverse=True)
    create(sub, "null", IMPACTS).setInput(0, impacts_unscaled)

    # Collision shapes (the Guide Geometry, not an output): the shapes the solver exports as each object's Box3DShapes data
    # while Show Collision Shapes is on, world space like the simulation, so unscaled. Imported only
    # while the toggle is on (the Switch does not cook the other input). Nothing before the Start Frame.
    import_shapes = create(sub, "dopimport", "import_shapes")
    import_shapes.parm("doppath").set("../dopnet")
    import_shapes.parm("objpattern").set("pieces")
    set_menu(import_shapes, "importstyle", FETCH_GEOMETRY)
    set_named(import_shapes, "geodatapath", SHAPES_DATA)
    set_toggles(import_shapes, POINTS_TOGGLES)
    tint = create(sub, "attribwrangle", "tint_shapes")
    tint.setInput(0, import_shapes)
    tint.parm("class").set("primitive")
    tint.parm("snippet").set(SHAPES_TINT_VEX)
    unscaled_shapes = scale_xform(sub, "unscale_shapes", tint, inverse=True)
    no_shapes = create(sub, "null", "no_shapes")  # nothing wired: empty geometry
    show_shapes = create(sub, "switch", "switch_show_shapes")
    show_shapes.setInput(0, no_shapes)
    show_shapes.setInput(1, unscaled_shapes)
    show_shapes.parm("input").setExpression(f'ch("../{VISUALIZE}") && ch("../{SHAPES_TOGGLE}")', hou.exprLanguage.Hscript)
    shapes_out = before_start(sub, dopnet, "switchif_beforestart_shapes", show_shapes, no_shapes)

    # The collider's shapes, apart (RBD Bullet Solver's Collision Geometry > Show Collision Shape and Color): the same
    # import for the collision object, tinted by the collision Color, behind Enable Collision Geometry.
    import_cshapes = create(sub, "dopimport", "import_collision_shapes")
    import_cshapes.parm("doppath").set("../dopnet")
    import_cshapes.parm("objpattern").set("collision")
    set_menu(import_cshapes, "importstyle", FETCH_GEOMETRY)
    set_named(import_cshapes, "geodatapath", SHAPES_DATA)
    set_toggles(import_cshapes, POINTS_TOGGLES)
    ctint = create(sub, "attribwrangle", "tint_collision_shapes")
    ctint.setInput(0, import_cshapes)
    ctint.parm("class").set("primitive")
    ctint.parm("snippet").set(COLLISION_SHAPES_TINT_VEX)
    show_cshapes = create(sub, "switch", "switch_show_collision_shapes")
    show_cshapes.setInput(0, no_shapes)
    show_cshapes.setInput(1, scale_xform(sub, "unscale_collision_shapes", ctint, inverse=True))
    show_cshapes.parm("input").setExpression(f'ch("../{VISUALIZE}") && ch("../{USE_COLLISIONS}") && ch("../{SHOW_COLLISION_SHAPES}")',
                                             hou.exprLanguage.Hscript)
    cshapes_out = before_start(sub, dopnet, "switchif_beforestart_collision_shapes", show_cshapes, no_shapes)

    # The contact points (Show Contact Points): the pieces' Box3DContacts data, written while the toggle is on. The
    # collider's bodies are static or kinematic, so their contacts are on the pieces' object.
    import_contacts = create(sub, "dopimport", "import_contacts")
    import_contacts.parm("doppath").set("../dopnet")
    import_contacts.parm("objpattern").set("pieces")
    set_menu(import_contacts, "importstyle", FETCH_GEOMETRY)
    set_named(import_contacts, "geodatapath", CONTACTS_DATA)
    set_toggles(import_contacts, POINTS_TOGGLES)
    contacts_unscaled = scale_xform(sub, "unscale_contacts", import_contacts, inverse=True)
    contacts_unscaled = scale_wrangle(sub, "unscale_contact_values", contacts_unscaled, UNSCALE_CONTACTS_VEX,
                                      inverse=True)
    draw_contacts = create(sub, "attribwrangle", "draw_contacts")
    draw_contacts.setInput(0, contacts_unscaled)
    draw_contacts.parm("class").set("point")
    draw_contacts.parm("snippet").set(CONTACTS_DRAW_VEX)
    show_contacts = create(sub, "switch", "switch_show_contacts")
    show_contacts.setInput(0, no_shapes)
    show_contacts.setInput(1, draw_contacts)
    show_contacts.parm("input").setExpression(f'ch("../{VISUALIZE}") && ch("../{CONTACTS_TOGGLE}")',
                                              hou.exprLanguage.Hscript)
    contacts_out = before_start(sub, dopnet, "switchif_beforestart_contacts", show_contacts, no_shapes)

    # The constraint lines (RBD Bullet Solver's Show Constraints) with False Color Mode, and the impact points (Show
    # Impacts), each cooked only while its toggle is on.
    fc_value = create(sub, "attribwrangle", "false_color_value")
    fc_value.setInput(0, con_unscaled)
    fc_value.parm("class").set("primitive")
    fc_value.parm("snippet").set(FALSE_COLOR_VALUE_VEX)
    fc_value.parm("bindings").set(1)
    fc_value.parm("bindparm1").set("fcvalue")
    # Only the copy is made: a bound attribute that is missing is not created.
    fc_value.parm("exportlist").set("__fc")
    fc_top = create(sub, "attribpromote", "false_color_top")
    fc_top.setInput(0, fc_value)
    set_menu(fc_top, "inclass", "primitive")
    set_menu(fc_top, "outclass", "detail")
    set_menu(fc_top, "method", "max")
    set_named(fc_top, "inname", "__fc")
    set_named(fc_top, "useoutname", 1)
    set_named(fc_top, "outname", "__fc_top")
    set_named(fc_top, "deletein", 0)
    fc_color = create(sub, "attribwrangle", "false_color_constraints")
    fc_color.setInput(0, fc_top)
    fc_color.parm("class").set("primitive")
    fc_color.parm("snippet").set(FALSE_COLOR_VEX)
    fc_drop = create(sub, "attribdelete", "false_color_drop")
    fc_drop.setInput(0, fc_color)
    set_named(fc_drop, "primdel", "__fc")
    set_named(fc_drop, "dtldel", "__fc_top")
    # Off (False Color Mode None) the lines keep the colour they came with.
    false_color = create(sub, "switch", "switch_false_color")
    false_color.setInput(0, con_unscaled)
    false_color.setInput(1, fc_drop)
    false_color.parm("input").setExpression(f'ch("../{FALSE_COLOR_MODE}") > 0', hou.exprLanguage.Hscript)
    # The lines are plain unless Show Guides is on: the radius per point and the wire (a tube round every line) are
    # made only then, as they cost far more than the lines (seconds a frame on tens of thousands of constraints).
    guide_radius = create(sub, "attribwrangle", "constraint_guide_radius")
    guide_radius.setInput(0, false_color)
    guide_radius.parm("class").set("point")
    guide_radius.parm("snippet").set(guide_radius_vex())
    guide_wire = create(sub, "polywire", "constraint_guide_wire")  # thick lines, by each line's radius
    guide_wire.setInput(0, guide_radius)
    guide_wire.parm("radius").set(1)
    guide_wire.parm("usescaleattrib").set(1)
    guide_wire.parm("scaleattrib").set("guide_radius")
    thick = create(sub, "switch", "switch_thick_constraints")
    thick.setInput(0, false_color)
    thick.setInput(1, guide_wire)
    thick.parm("input").setExpression(f'ch("../{SHOW_GUIDES}")', hou.exprLanguage.Hscript)
    show_con = create(sub, "switch", "switch_show_constraints")
    show_con.setInput(0, no_shapes)
    show_con.setInput(1, thick)
    show_con.parm("input").setExpression(f'ch("../{VISUALIZE}") && ch("../{SHOW_CONSTRAINTS}")', hou.exprLanguage.Hscript)
    con_guide_out = before_start(sub, dopnet, "switchif_beforestart_constraint_guide", show_con, no_shapes)
    # The impact points in the guide: red.
    impact_color = create(sub, "color", "color_impacts")
    impact_color.setInput(0, impacts_unscaled)
    set_menu(impact_color, "class", "point")
    set_named(impact_color, "color", (1.0, 0.2, 0.0))
    show_impacts = create(sub, "switch", "switch_show_impacts")
    show_impacts.setInput(0, no_shapes)
    show_impacts.setInput(1, impact_color)
    show_impacts.parm("input").setExpression(f'ch("../{VISUALIZE}") && ch("../{SHOW_IMPACTS}")', hou.exprLanguage.Hscript)
    impacts_guide_out = before_start(sub, dopnet, "switchif_beforestart_impact_guide", show_impacts, no_shapes)

    # The external collision geometry, as RBD Bullet Solver's guide shows it (dopimport_collision, dimmed
    # by half, behind Enable Collision Geometry and Show Collision Geometry; on by default).
    import_cgeo = create(sub, "dopimport", "import_collision_geo")
    import_cgeo.parm("doppath").set("../dopnet")
    import_cgeo.parm("objpattern").set("collision")
    set_menu(import_cgeo, "importstyle", FETCH_GEOMETRY)
    set_named(import_cgeo, "donotsim", 1)
    dim = create(sub, "attribwrangle", "dim_collision_geo")
    dim.setInput(0, import_cgeo)
    dim.parm("class").set("primitive")
    dim.parm("snippet").set(COLLISION_GUIDE_VEX)
    show_cgeo = create(sub, "switch", "switch_show_collision_geo")
    show_cgeo.setInput(0, no_shapes)
    show_cgeo.setInput(1, scale_xform(sub, "unscale_collision_geo", dim, inverse=True))
    show_cgeo.parm("input").setExpression(f'ch("../{VISUALIZE}") && ch("../{USE_COLLISIONS}") && ch("../{SHOW_COLLISION}")',
                                          hou.exprLanguage.Hscript)
    cgeo_out = before_start(sub, dopnet, "switchif_beforestart_collision_geo", show_cgeo, no_shapes)

    # GUIDE_GEO, drawn in the viewport (the asset's Guide Geometry): both in wireframe, as Bullet's.
    guide = create(sub, "merge", "merge_guide")
    guide.setInput(0, cgeo_out)
    guide.setInput(1, shapes_out)
    guide.setInput(2, build_ground_guide(sub, dopnet, no_shapes))
    guide.setInput(3, cshapes_out)
    guide.setInput(4, con_guide_out)
    guide.setInput(5, impacts_guide_out)
    guide.setInput(6, contacts_out)
    wire = create(sub, ["attribcreate::2.0", "attribcreate"], "guide_wireframe")
    wire.setInput(0, guide)
    wire.parm("name1").set("gl_wireframe")
    wire.parm("class1").set(0)  # detail
    wire.parm("type1").set(1)  # int
    wire.parm("value1v1").set(-1)
    create(sub, "null", GUIDE_GEO).setInput(0, wire)

    # Before the Start Frame the inputs pass through, as RBD Bullet Solver (the proxy output shows the simulated
    # proxy and the Proxy input before it).
    geo_out = before_start(sub, dopnet, "switchif_beforestart", geo_out, nulls[GEO])
    con_out = before_start(sub, dopnet, "switchif_beforestart_constraints", con_out, nulls[CONSTRAINTS])
    proxy_out = before_start(sub, dopnet, "switchif_beforestart_proxy", proxy_out, nulls[PROXY])
    # With no Proxy input the Proxy output is empty, as RBD Bullet Solver's (the geometry is simulated then, but is
    # not repeated there).
    no_proxy = create(sub, "null", "no_proxy")  # nothing wired: empty geometry
    proxy_shown = create(sub, "switch", "switch_proxy_connected")
    proxy_shown.setInput(0, no_proxy)
    proxy_shown.setInput(1, proxy_out)
    switch_on_spare_input(proxy_shown, nulls[PROXY])
    proxy_out = proxy_shown
    points_out = scale_wrangle(sub, "unscale_points", sim_points, UNSCALE_POINTS_VEX, inverse=True)
    add_scale = create(sub, "attribwrangle", "add_scale")
    add_scale.setInput(0, points_out)
    add_scale.parm("class").set("point")
    add_scale.parm("snippet").set(ADD_SCALE_VEX)
    pick_scale = create(sub, "switch", "switch_add_scale")  # the wrangle only without one: it copies every point
    pick_scale.setInput(0, add_scale)
    pick_scale.setInput(1, points_out)
    pick_scale.parm("input").setExpression(f'haspointattrib("../{points_out.name()}", "scale")',
                                           hou.exprLanguage.Hscript)
    points_out = pick_scale
    for idx, src in enumerate([geo_out, con_out, proxy_out, points_out]):
        out = create(sub, "output", f"OUT_{['geometry', 'constraints', 'proxy', 'points'][idx]}")
        out.setInput(0, src)
        out.parm("outputidx").set(idx)
        if idx in INPUT_COLORS:
            out.setColor(hou.Color(INPUT_COLORS[idx]))
        if idx == 0:
            out.setDisplayFlag(True)
            out.setRenderFlag(True)
    layout(sub, SOLVER_LAYOUT)
    return dopnet, solver, dopnet.node("pieces")
