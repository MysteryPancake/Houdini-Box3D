"""Box3D against RBD Bullet Solver on packed pieces' shapes and mass: the rest convention (`orient` since rest),
the hand-set shape attributes, primitives, Auto Fit, Hull per Connected, centre of mass and inertia."""

import math

import hou
from b3dtest import (append_sop, box3d_data, box3d_solver, close, constraint_lines, create, display, finish, GROUND,
                     ground_object, merge, multisolver, new_dopnet, new_geo, node_messages, packed_boxes, packed_object,
                     packed_positions, packed_transform, point_attributes, rbd_object, Result, set_menu_token, set_parm,
                     SetupError, single_object_geo, solver_for, sop_solver, step, whole_object_points)
from checks_bullet_common import KINDS, offset_bar, primitive_sop, quat_angle, rotation_angle
from checks_sop_common import configured_boxes, edit_each_step, plain_scene, PORTED, solver_net, solver_sop, sop_joints


def compared_scene(tag, kind, sop_path):
    """The packed pieces at sop_path as object "pieces", keeping their points' v and w: the ported Box3D side
    (solver_net) for kind "box3d", else RBD Bullet Solver's DOP network."""
    if kind == "box3d":
        return solver_net(tag, sop_path)
    dop = new_dopnet(tag)
    finish(dop, solver_for(kind, dop, packed_object(dop, "pieces", sop_path, keep_velocity=True)))
    return dop


REST_CASES = (
    # label, the piece's own rotation in degrees (baked into its geometry), initial spin (radians/s)
    ("turned 30 degrees about z, spinning about y", (0.0, 0.0, 30.0), (0.0, 3.0, 0.0)),
    ("turned (20, 35, 10), spinning about x", (20.0, 35.0, 10.0), (3.0, 0.0, 0.0)),
    ("not turned, spinning about (1, 2, 0.5)", (0.0, 0.0, 0.0), (1.0, 2.0, 0.5)),
)


def free_fall(tag, kind, rotate, spin, frames=10):
    """A 0.6 x 0.4 x 0.8 piece high above the ground, turned and spinning, with nothing to touch for
    `frames` frames: its position, packed rotation and `orient` on the last one."""
    piece = {"size": (0.6, 0.4, 0.8), "center": (0, 20, 0), "rotate": rotate,
             "attrs": {"active": 1, "v": (1.0, 0.0, 0.0), "w": spin}}
    boxes = configured_boxes if kind == "box3d" and PORTED != "dop" else packed_boxes
    path, names = boxes(f"{tag}_{kind}_pieces", [piece])
    dop = compared_scene(f"{tag}_{kind}", kind, path)

    def sample(sim, f):
        attrs = point_attributes(sim, "pieces", names[0], ["orient"]) or {}
        return (packed_positions(sim, "pieces")[names[0]], packed_transform(sim, "pieces", names[0]),
                attrs.get("orient"))

    return step(dop, frames, sample)[frames]


def test_bullet_rest_convention():
    """A piece high in the air, already turned (the rotation is in its geometry, so its pivot and
    rest transform are the starting pose) and spinning, falls for 10 frames in Box3D and in Bullet.
    Nothing touches it, so position, the packed rotation and `orient` (the rotation since rest) all
    have to agree: position within 0.02, rotations within 3 degrees."""
    results = []
    for i, (label, rotate, spin) in enumerate(REST_CASES):
        got = {kind: free_fall(f"rest_{i}", kind, rotate, spin) for kind in KINDS}
        (pb, rb, ob), (pt, rt, ot) = got["box3d"], got["bullet"]
        dpos = (pb - pt).length()
        dpacked = rotation_angle(rb, rt)
        dorient = quat_angle(ob, ot) if ob is not None and ot is not None else None
        ok = dpos < 0.02 and dpacked < 3.0 and (dorient is None or dorient < 3.0)
        results.append(Result("bullet_rest_convention", Result.PASS if ok else Result.FAIL,
                              f"{label}: position differs by {dpos:.4f}, packed rotation by {dpacked:.2f} deg, "
                              f"orient by {'n/a' if dorient is None else f'{dorient:.2f} deg'} "
                              f"(orient: Box3D {ob}, Bullet {ot}; positions Box3D {tuple(pb)}, Bullet {tuple(pt)})"))
    return results


PLATE_HALF = 0.05
SHAPE_CASES = (
    # label, bullet_georep, primS (half extents), radius, length, primT (offset), primR (degrees)
    ("box, half extents 0.5 0.25 0.5", "box", (0.5, 0.25, 0.5), 0.5, 1.0, (0, 0, 0), (0, 0, 0)),
    ("box, half extents 0.5 0.25 0.5 offset up 0.3", "box", (0.5, 0.25, 0.5), 0.5, 1.0, (0, 0.3, 0), (0, 0, 0)),
    # Angles picked so that taking them as X, then Y, then Z gives a top of 0.26 and any other order
    # 0.57 to 0.67: the order shows. A turned box's top is a corner, which the plate stops on only
    # roughly (both solvers read 0.1 below the corner, Bullet by another 0.1 on 0 70 50), so the cases after
    # it turn the box by 90 degrees: the top is a flat face and the order shows in which face (XYZ: 0.30,
    # 0.30, 0.60; any other order gives 0.60 for the first two).
    ("box, half extents 0.6 0.1 0.3, bullet_primR 50 70 50", "box", (0.6, 0.1, 0.3), 0.5, 1.0, (0, 0, 0),
     (50, 70, 50)),
    ("box, half extents 0.6 0.1 0.3, bullet_primR 90 90 0", "box", (0.6, 0.1, 0.3), 0.5, 1.0, (0, 0, 0),
     (90, 90, 0)),
    ("box, half extents 0.6 0.1 0.3, bullet_primR 0 90 90", "box", (0.6, 0.1, 0.3), 0.5, 1.0, (0, 0, 0),
     (0, 90, 90)),
    ("box, half extents 0.6 0.1 0.3, bullet_primR 90 0 90", "box", (0.6, 0.1, 0.3), 0.5, 1.0, (0, 0, 0),
     (90, 0, 90)),
    ("sphere, bullet_radius 0.3", "sphere", (1, 1, 1), 0.3, 1.0, (0, 0, 0), (0, 0, 0)),
    ("capsule, radius 0.25 length 1 (bullet_length: straight part or total?)", "capsule", (1, 1, 1), 0.25, 1.0,
     (0, 0, 0), (0, 0, 0)),
    ("capsule, radius 0.25 length 1, bullet_primR 0 0 90", "capsule", (1, 1, 1), 0.25, 1.0, (0, 0, 0), (0, 0, 90)),
    ("capsule, radius 0.25 length 1, bullet_primR 0 0 45", "capsule", (1, 1, 1), 0.25, 1.0, (0, 0, 0), (0, 0, 45)),
    # Box3D takes a cylinder like a capsule: radius and length (the whole height, flat ends) along Y.
    # Whether Bullet's cylinder reads bullet_radius / bullet_length or bullet_primS is not known: the
    # second case sets both to the same cylinder, so the first one failing and it passing says which.
    ("cylinder, radius 0.25 length 1", "cylinder", (1, 1, 1), 0.25, 1.0, (0, 0, 0), (0, 0, 0)),
    ("cylinder, primS 0.25 0.5 0.25, radius 0.25 length 1", "cylinder", (0.25, 0.5, 0.25), 0.25, 1.0, (0, 0, 0),
     (0, 0, 0)),
    ("cylinder, radius 0.25 length 1, bullet_primR 0 0 90", "cylinder", (1, 1, 1), 0.25, 1.0, (0, 0, 0), (0, 0, 90)),
    ("cylinder, radius 0.25 length 1 offset up 0.3", "cylinder", (1, 1, 1), 0.25, 1.0, (0, 0.3, 0), (0, 0, 0)),
)


def shape_attrs(georep, prim_s, radius, length, prim_t, prim_r):
    return {"bullet_georep": georep, "bullet_autofit": 0, "bullet_autofit_valid": 1,
            "bullet_primS": tuple(float(v) for v in prim_s), "bullet_radius": float(radius),
            "bullet_length": float(length), "bullet_primT": tuple(float(v) for v in prim_t),
            "bullet_primR": tuple(float(v) for v in prim_r), "bounce": 0.0, "v": (0.0, 0.0, 0.0),
            "w": (0.0, 0.0, 0.0)}


# The ground in the tests that drop a hand-set piece: fitted to its own geometry (Auto Fit on), with the
# hand-set attributes (every piece needs them) at nothing: no offset, no turn.
FLAT_GROUND = dict(shape_attrs("box", (0.5, 0.5, 0.5), 0.5, 1.0, (0, 0, 0), (0, 0, 0)), active=0,
                   bullet_georep="box", bullet_autofit=1)


def shape_top(tag, kind, attrs, center=(0.0, 0.0, 0.0), frames=60):
    """Height of the top of a static hand-set shape above its piece's centre: a plate wider than the
    shape is dropped on it, and the first frame its fall stops is where it touched (no bounce; it
    may tip off later). NaN if the plate never stops."""
    plate = dict(attrs, active=1, bullet_georep="box", bullet_autofit=1)
    pieces = [{"size": (0.4, 1.2, 0.4), "center": center, "attrs": dict(attrs, active=0)},
              {"size": (3.0, 2 * PLATE_HALF, 3.0), "center": (center[0], 2.5, center[2]), "attrs": plate}]
    path, names = packed_boxes(f"{tag}_{kind}_pieces", pieces)
    dop = compared_scene(f"{tag}_{kind}", kind, path)
    ys = step(dop, frames, lambda sim, f: packed_positions(sim, "pieces")[names[1]][1])
    for f in range(3, frames + 1):
        fall, before = ys[f - 1] - ys[f], ys[f - 2] - ys[f - 1]
        if before > 1e-4 and fall < 0.5 * before:
            return ys[f] - PLATE_HALF - center[1]
    return float("nan")


def test_bullet_shape_attributes():
    """The hand-set shape attributes (bullet_autofit 0) against Bullet, by the height of the top of
    a static piece's shape (a plate dropped on it stops there): bullet_primS, bullet_primT, the
    order of bullet_primR's Euler angles (taken as XYZ), bullet_radius and bullet_length (taken as
    the capsule's straight part). The piece is at the origin (see bullet_shape_position for where
    Bullet puts a shape on a piece elsewhere). Top heights within 0.03."""
    results = []
    for i, (label, georep, prim_s, radius, length, prim_t, prim_r) in enumerate(SHAPE_CASES):
        attrs = shape_attrs(georep, prim_s, radius, length, prim_t, prim_r)
        top = {kind: shape_top(f"shape_attr_{i}", kind, attrs) for kind in KINDS}
        ok = close(top["box3d"], top["bullet"], 0.03)
        results.append(Result("bullet_shape_attributes", Result.PASS if ok else Result.FAIL,
                              f"{label}: top {top['box3d']:.3f} above the piece's centre in Box3D, "
                              f"{top['bullet']:.3f} in Bullet"))
    return results


def rotation(axis, degrees):
    c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
    return [[[1, 0, 0], [0, c, -s], [0, s, c]], [[c, 0, s], [0, 1, 0], [-s, 0, c]],
            [[c, -s, 0], [s, c, 0], [0, 0, 1]]][axis]


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


EULER_ORDERS = {"XYZ": (0, 1, 2), "XZY": (0, 2, 1), "YXZ": (1, 0, 2), "YZX": (1, 2, 0), "ZXY": (2, 0, 1),
                "ZYX": (2, 1, 0)}


def thin_axis_by_order(angles):
    """{name: the shape's thin (y) axis in body space} for bullet_primR `angles` taken in each Euler
    order, as column-vector rotations (first axis applied first: "XYZ") and as their transposes
    ("XYZ^T"). A shape lying on its large face has this axis pointing at the world's up."""
    out = {}
    for name, order in EULER_ORDERS.items():
        m = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
        for axis in order:
            m = matmul(rotation(axis, angles[axis]), m)
        out[name] = (m[0][1], m[1][1], m[2][1])
        out[name + "^T"] = (m[1][0], m[1][1], m[1][2])
    return out


def matching_orders(up, angles):
    """The Euler orders whose thin axis lines up with `up` (either way), best first."""
    found = [(abs(sum(a * b for a, b in zip(up, v))), n) for n, v in thin_axis_by_order(angles).items()]
    return [n for d, n in sorted(found, reverse=True) if d > 0.98]


def primr_rest(kind, prim_r, frames=120):
    """A 0.6 x 0.1 x 0.3 (half extents) hand-set box with bullet_primR `prim_r` dropped on the ground:
    (its height, the body-space direction of the world's up) once it has settled."""
    attrs = shape_attrs("box", (0.6, 0.1, 0.3), 0.5, 1.0, (0, 0, 0), prim_r)
    flat = FLAT_GROUND
    pieces = [dict(GROUND, attrs=flat), {"size": (1, 1, 1), "center": (0, 1.5, 0), "attrs": dict(attrs, active=1)}]
    tag = f"primr_{int(sum(prim_r))}_{prim_r[0]:g}_{kind}"
    path, names = packed_boxes(tag + "_pieces", pieces)
    dop = compared_scene(tag, kind, path)

    def sample(sim, f):
        rot = packed_transform(sim, "pieces", names[1])
        return packed_positions(sim, "pieces")[names[1]][1], (rot[0][1], rot[1][1], rot[2][1])

    return step(dop, frames, sample)[frames]


PROBE_CASES = (
    # label, half extents, bullet_primT, bullet_primR, the height the piece's point rests at: the shape's half height as it
    # lies on the ground, less bullet_primT's y (the tilted box falls flat)
    ("box 0.5 0.25 0.5", (0.5, 0.25, 0.5), (0, 0, 0), (0, 0, 0), 0.25),
    ("box 0.5 0.25 0.5, primT up 0.3", (0.5, 0.25, 0.5), (0, 0.3, 0), (0, 0, 0), -0.05),
    ("box 0.5 0.25 0.5, primT x 0.3", (0.5, 0.25, 0.5), (0.3, 0, 0), (0, 0, 0), 0.25),
    ("box 0.5 0.25 0.5, primT down 0.3", (0.5, 0.25, 0.5), (0, -0.3, 0), (0, 0, 0), 0.55),
    ("box 0.6 0.1 0.3", (0.6, 0.1, 0.3), (0, 0, 0), (0, 0, 0), 0.1),
    ("box 0.6 0.1 0.3, primR 0 0 90", (0.6, 0.1, 0.3), (0, 0, 0), (0, 0, 90), 0.6),
    ("box 0.6 0.1 0.3, primR 0 70 50", (0.6, 0.1, 0.3), (0, 0, 0), (0, 70, 50), 0.1),
    ("box 0.6 0.1 0.3, primT up 0.3, primR 0 0 90", (0.6, 0.1, 0.3), (0, 0.3, 0), (0, 0, 90), 0.3),
)


def probe_rest(kind, half, prim_t, prim_r, tag, frames=150):
    """A dynamic hand-set box dropped from (2, 1.5, 0) onto a ground piece: the piece's point after it
    settles, (x, y, z)."""
    attrs = shape_attrs("box", half, 0.5, 1.0, prim_t, prim_r)
    flat = FLAT_GROUND
    pieces = [dict(GROUND, attrs=flat),
              {"size": (1, 1, 1), "center": (2.0, 1.5, 0.0), "attrs": dict(attrs, active=1)}]
    path, names = packed_boxes(f"{tag}_{kind}_pieces", pieces)
    dop = compared_scene(f"{tag}_{kind}", kind, path)
    return tuple(step(dop, frames, lambda sim, f: packed_positions(sim, "pieces")[names[1]])[frames])


def test_bullet_shape_probe():
    """Where a dynamic hand-set box ends up relative to its piece's point, for different sizes,
    bullet_primT and bullet_primR, in Box3D and in Bullet: the piece's point after landing on the
    ground. PASS: Box3D's shape is on its piece with bullet_primT as an offset, so the point rests where PROBE_CASES
    says, within 0.02 (measured within 0.001), and an upright drop stays at x 2 (within 0.05). Bullet's place is only
    reported, as it differs: the shape's lowest point sits at y 0, so the point's height says where the shape is."""
    results = []
    for i, (label, half, prim_t, prim_r, height) in enumerate(PROBE_CASES):
        got = {kind: probe_rest(kind, half, prim_t, prim_r, f"probe_{i}") for kind in KINDS}
        fmt = lambda p: "(" + ", ".join(f"{c:.3f}" for c in p) + ")"  # noqa: E731
        diff = tuple(b - a for a, b in zip(got["box3d"], got["bullet"]))
        x, y, _ = got["box3d"]
        ok = close(y, height, 0.02) and (prim_r == (0, 70, 50) or close(x, 2.0, 0.05))  # the tilted box tumbles along x
        results.append(Result("bullet_shape_probe", Result.PASS if ok else Result.FAIL,
                              f"{label}: Box3D {fmt(got['box3d'])} (expected y {height:g}), Bullet {fmt(got['bullet'])}, "
                              f"Bullet minus Box3D {fmt(diff)}"))
    return results


def test_bullet_primr_order():
    """The order of bullet_primR's Euler angles, against Bullet, from how a thin box ends up: it lands
    on its large face, so the body-space direction of the world's up is the shape's thin axis,
    which depends on the order and not on how it fell (the turn about the vertical is free). The
    two solvers' directions agree to within 0.98 (a dot product, either way up). The message lists
    the Euler orders each one fits, as column-vector rotations and as their transposes (^T)."""
    results = []
    for prim_r in ((50, 70, 50), (0, 70, 50), (30, 0, 60), (0, 0, 0)):
        got = {kind: primr_rest(kind, prim_r) for kind in KINDS}
        (yb, ub), (yt, ut) = got["box3d"], got["bullet"]
        agree = abs(sum(a * b for a, b in zip(ub, ut)))
        ok = agree > 0.98
        status = Result.INFO if yt < -1.0 else (Result.PASS if ok else Result.FAIL)  # fell through: nothing to compare
        results.append(Result("bullet_primr_order", status,
                              f"bullet_primR {prim_r}: Box3D rests at y {yb:.3f} with up in the body at "
                              f"{tuple(round(c, 2) for c in ub)}, fits {matching_orders(ub, prim_r) or 'none'}; "
                              f"Bullet y {yt:.3f}, {tuple(round(c, 2) for c in ut)}, fits "
                              f"{matching_orders(ut, prim_r) or 'none'} (flat on the large face: y 0.1)"))
    return results


def test_bullet_shape_position():
    """Where a hand-set shape is: Bullet's static ones were seen at the world origin, whatever the
    piece's position (a plate dropped over a piece at x 3 landed on a shape at the origin). A static
    piece at (3, 1, 0) with a box of half extents 0.5 0.25 0.5: the top of the shape above the piece's
    centre (0.25 if it follows the piece). Then a dynamic piece with the same shape offset up 0.3
    (primT) dropped on the ground: where it rests (-0.05 if the offset is from the point; 0.25, the
    half height, if the shape is centred on the body as Bullet's centre of mass would be). PASS: Box3D
    keeps the shape on the piece with the offset, by design (status-areas.md): 0.25 and -0.05 within 0.02 (measured
    0.260 and -0.050: the plate has not quite settled on the frame its fall stops). Bullet puts a hand-set shape at the
    world origin and ignores primT's height, so its values are only reported."""
    results = []
    attrs = shape_attrs("box", (0.5, 0.25, 0.5), 0.5, 1.0, (0, 0, 0), (0, 0, 0))
    top = {kind: shape_top("shape_pos_static", kind, attrs, center=(3.0, 1.0, 0.0)) for kind in KINDS}
    results.append(Result("bullet_shape_position", Result.PASS if close(top["box3d"], 0.25, 0.02) else Result.FAIL,
                          f"static piece at (3, 1, 0): top {top['box3d']:.3f} above its centre in Box3D, "
                          f"{top['bullet']:.3f} in Bullet (NaN: the plate never stopped; 0.25 = the shape is "
                          f"on the piece)"))
    rest = {}
    offset = shape_attrs("box", (0.5, 0.25, 0.5), 0.5, 1.0, (0, 0.3, 0), (0, 0, 0))
    for kind in KINDS:
        pieces = [dict(GROUND, attrs=FLAT_GROUND),
                  {"size": (1, 1, 1), "center": (3.0, 1.5, 0.0), "attrs": dict(offset, active=1)}]
        path, names = packed_boxes(f"shape_pos_dynamic_{kind}_pieces", pieces)
        dop = compared_scene(f"shape_pos_dynamic_{kind}", kind, path)
        rest[kind] = step(dop, 72, lambda sim, f: packed_positions(sim, "pieces")[names[1]][1])[72]
    results.append(Result("bullet_shape_position", Result.PASS if close(rest["box3d"], -0.05, 0.02) else Result.FAIL,
                          f"dynamic piece with its box offset up 0.3: rests at y {rest['box3d']:.3f} in Box3D, "
                          f"{rest['bullet']:.3f} in Bullet (-0.05 = the offset is from the piece's centre)"))
    return results


def test_bullet_cylinder():
    """bullet_georep cylinder fitted to its geometry (Auto Fit on) against Bullet. A static piece of
    0.4 x 1.2 x 0.4 with a plate dropped on it: the top of the fitted cylinder (0.6 if its flat end
    sits on the bounds). A dynamic 0.6 x 1.0 x 0.3 piece dropped on the ground: where it rests (0.5
    standing on its flat end), whether the two solvers agree within 0.03. The hand-set cylinder is
    in bullet_shape_attributes."""
    results = []
    fit = dict(shape_attrs("cylinder", (1, 1, 1), 0.5, 1.0, (0, 0, 0), (0, 0, 0)), bullet_autofit=1)
    top = {kind: shape_top("cylinder_top", kind, fit) for kind in KINDS}
    results.append(Result("bullet_cylinder", Result.PASS if close(top["box3d"], top["bullet"], 0.03) else Result.FAIL,
                          f"static fitted cylinder: top {top['box3d']:.3f} above the piece's centre in Box3D, "
                          f"{top['bullet']:.3f} in Bullet"))
    rest = {}
    for kind in KINDS:
        pieces = [dict(GROUND, attrs=FLAT_GROUND),
                  {"size": (0.6, 1.0, 0.3), "center": (0.0, 2.0, 0.0), "attrs": dict(fit, active=1)}]
        path, names = packed_boxes(f"cylinder_rest_{kind}_pieces", pieces)
        dop = compared_scene(f"cylinder_rest_{kind}", kind, path)
        rest[kind] = step(dop, 120, lambda sim, f: packed_positions(sim, "pieces")[names[1]][1])[120]
    results.append(Result("bullet_cylinder", Result.PASS if close(rest["box3d"], rest["bullet"], 0.03) else Result.FAIL,
                          f"dynamic fitted cylinder: rests at y {rest['box3d']:.3f} in Box3D, "
                          f"{rest['bullet']:.3f} in Bullet"))
    return results


# SOPs with a Primitive Type menu: every item of it is tried (read from the menu, not listed here). SOP type,
# parameters, where the centre of a correctly sized shape rests (the ground is at y 0)
MENU_SOPS = (
    ("box", {("size",): (1.0, 1.0, 1.0)}, 0.5),
    ("sphere", {("rad",): (0.5, 0.5, 0.5)}, 0.5),
    ("tube", {("rad",): (0.5, 0.5), ("height",): 1.0}, 0.5),
    ("circle", {("rad",): (0.5, 0.5)}, 0.0),
)
# Primitives made by SOPs without such a menu: label, SOP type, parameters, rest height (None: unknown)
OTHER_SOPS = (
    ("metaball", "metaball", {("rad",): (0.5, 0.5, 0.5)}, 0.5),
    ("volume", "volume", {}, None),
)


def primitive_cases():
    """(label, SOP type, Primitive Type item or None, parameters, rest height) for every item of
    each menu in MENU_SOPS, then OTHER_SOPS. A SOP that cannot be made gives one case that says so."""
    cases = []
    probe = new_geo("prim_menu_probe")
    for sop_type, parms, ideal in MENU_SOPS:
        try:
            parm = create(probe, sop_type).parm("type")
            items = list(parm.menuLabels()) if parm is not None else [None]
        except (SetupError, hou.Error):
            items = [None]
        cases += [(f"{sop_type}, {item}" if item else sop_type, sop_type, item, parms, ideal) for item in items]
    cases += [(label, sop_type, None, parms, ideal) for label, sop_type, parms, ideal in OTHER_SOPS]
    return cases


def primitive_rest(tag, kind, sop_path, packed, frames=120):
    """Where a primitive dropped on the ground ends up: the height of its centre (a packed piece's
    point, or the mean of a whole object's points) on the last frame, whether it was still moving
    (more than 0.01 over the last 12 frames), and the solver's messages."""
    if kind == "box3d" and packed and PORTED != "dop":  # an RBD Object stays on the DOP
        dop, name = solver_net(tag, sop_path, ground={}), "pieces"
        solver = dop.sop
    else:
        dop, name = new_dopnet(tag), "obj"
        obj = packed_object(dop, "obj", sop_path) if packed else rbd_object(dop, "obj", sop_path)
        ground = ground_object(dop, tag + "_ground")
        solver = solver_for(kind, dop, merge(dop, [ground, obj]))
        finish(dop, solver)
    messages = []

    def sample(sim, f):
        messages.extend(node_messages(solver))
        if packed:
            pieces = packed_positions(sim, name)
            return next(iter(pieces.values()))[1] if pieces else None
        pts = whole_object_points(sim, "obj")
        return sum(p[1] for p in pts) / len(pts) if pts else None

    track = step(dop, frames, sample)
    tail = [track[f] for f in range(frames - 11, frames + 1) if track[f] is not None]
    return track[frames], bool(tail) and max(tail) - min(tail) > 0.01, messages


def test_bullet_primitive_types():
    """How Bullet and Box3D treat Houdini's non-polygon primitives: every Primitive Type of the Box,
    Sphere, Tube and Circle SOPs (the menus are read, so none is missed), a metaball and a volume,
    each dropped on the ground from y 2 as a packed piece (RBD Packed Object) and as a whole RBD
    Object. Reports the height each solver leaves the centre at (a correctly sized shape: 0.5 for
    the size 1 box and the radius 0.5 sphere, 0.5 for the height 1 tube, 0 for the flat circle),
    whether it fell through the ground or vanished, and the first message each node gave. PASS: the exact
    primitives (Primitive Type Primitive: a box, a sphere, a tube) rest at their half size in Box3D, within 0.01. The
    rest is a report (INFO) of what each solver makes of the other types, several of which are known to differ."""
    results = []
    for i, (label, sop_type, menu_item, parms, ideal) in enumerate(primitive_cases()):
        for packed in (True, False):
            route = "packed" if packed else "RBD Object"
            tag = f"prim_{i}_{'packed' if packed else 'rbd'}"
            try:
                sop_path = primitive_sop(tag, sop_type, menu_item, parms, packed)
                got = {kind: primitive_rest(f"{tag}_{kind}", kind, sop_path, packed) for kind in KINDS}
            except (SetupError, hou.Error) as e:
                results.append(Result("bullet_primitive_types", Result.INFO, f"{label}, {route}: could not run: {e}"))
                continue

            def show(kind):
                y, moving, messages = got[kind]
                if y is None:
                    return "nothing left"
                text = "fell through" if y < -1.0 else f"y {y:.3f}"
                text += " (still moving)" if moving else ""
                return text + (f" ({messages[0][:70]})" if messages else "")

            yb, yt = got["box3d"][0], got["bullet"][0]
            same = yb is not None and yt is not None and abs(yb - yt) < 0.05
            exact = menu_item == "Primitive" and ideal == 0.5
            status = Result.INFO if not exact else Result.PASS if yb is not None and close(yb, ideal, 0.01) else Result.FAIL
            hint = "" if ideal is None else f", a correctly sized shape rests at {ideal:g}"
            results.append(Result("bullet_primitive_types", status,
                                  f"{label}, {route}: Box3D {show('box3d')}, Bullet {show('bullet')}"
                                  f"{hint}; {'the same' if same else 'differ'}"))
    return results


def rescan_fall(kind, frames=10):
    """free_fall's first case with a SOP Solver writing a point attribute every step before the physics
    solver, so the points change between steps and the solver cannot skip its scan: (position, packed
    rotation, orient) after `frames` frames."""
    piece = {"size": (0.6, 0.4, 0.8), "center": (0, 20, 0), "rotate": REST_CASES[1][1],
             "attrs": {"active": 1, "v": (1.0, 0.0, 0.0), "w": REST_CASES[1][2]}}
    if kind == "box3d":
        dop, names = plain_scene("rescan_box3d", [piece])
        edit_each_step(dop, "f@scan_probe = @Frame;")
    else:
        path, names = packed_boxes(f"rescan_{kind}_pieces", [piece])
        dop = new_dopnet(f"rescan_{kind}")
        obj = packed_object(dop, "pieces", path, keep_velocity=True)
        toucher = sop_solver(dop, "f@scan_probe = @Frame;")
        last = create(dop, "gravity", "gravity")
        last.setInput(0, multisolver(dop, obj, [toucher, create(dop, "bulletrbdsolver", "bullet_solver")]))
        finish(dop, last)

    def sample(sim, f):
        attrs = point_attributes(sim, "pieces", names[0], ["orient"]) or {}
        return (packed_positions(sim, "pieces")[names[0]], packed_transform(sim, "pieces", names[0]),
                attrs.get("orient"))

    return step(dop, frames, sample)[frames]


def test_bullet_rest_rescan():
    """The rest rotation of a turned, spinning piece (the case of bullet_rest_convention) when the points
    are edited every step, so every step does the full scan that splits the rest rotation per point: Box3D
    gives the same position, rotation and `orient` as without the edits (within 0.001 and 1 degree), and
    the same as Bullet (0.02 and 3 degrees)."""
    got = {kind: rescan_fall(kind) for kind in KINDS}
    plain = free_fall("rescan_plain", "box3d", REST_CASES[1][1], REST_CASES[1][2])
    (pb, rb, ob), (pt, rt, ot), (pp, rp, op) = got["box3d"], got["bullet"], plain
    own = (pb - pp).length(), rotation_angle(rb, rp), quat_angle(ob, op) if ob is not None and op is not None else 0.0
    other = ((pb - pt).length(), rotation_angle(rb, rt),
             quat_angle(ob, ot) if ob is not None and ot is not None else 0.0)
    ok = own[0] < 0.001 and own[1] < 1.0 and own[2] < 1.0 and other[0] < 0.02 and other[1] < 3.0 and other[2] < 3.0
    return [Result("bullet_rest_rescan", Result.PASS if ok else Result.FAIL,
                   f"against the same run without edits: position {own[0]:.4f}, rotation {own[1]:.2f} deg, orient "
                   f"{own[2]:.2f} deg; against Bullet: {other[0]:.4f}, {other[1]:.2f} deg, {other[2]:.2f} deg")]


def mirror_flip_run(kind, row):
    """A piece high in the air with no velocity, its packed transform's first or third row flipped by a SOP Solver on
    frame 6, before the physics solver: its packed 3x3 on frame 10."""
    piece = {"size": (0.6, 0.4, 0.8), "center": (0, 20, 0), "attrs": {"active": 1}}
    if kind == "box3d":
        dop, names = plain_scene(f"mirror_flip_{kind}_{row}", [piece])
        dop.check_geometry = False  # the flip is on the packed transform only
        flip = edit_each_step(dop, "")
    else:
        path, names = packed_boxes(f"mirror_flip_{kind}_{row}_pieces", [piece])
        dop = new_dopnet(f"mirror_flip_{kind}_{row}")
        obj = packed_object(dop, "pieces", path)
        flip = sop_solver(dop, "")
        last = create(dop, "gravity", "gravity")
        last.setInput(0, multisolver(dop, obj, [flip, create(dop, "bulletrbdsolver", "bullet_solver")]))
        finish(dop, last)
    set_parm(flip.node("edit"), ["class"], "primitive")
    signs = "-1, 1, 1" if row == "first" else "1, 1, -1"
    set_parm(flip.node("edit"), ["snippet"], f"""
if (@Frame == 6) {{
    matrix3 s = set({signs.split(", ")[0]}, 0, 0, 0, {signs.split(", ")[1]}, 0, 0, 0, {signs.split(", ")[2]});
    setprimintrinsic(0, "transform", @primnum, s * matrix3(primintrinsic(0, "transform", @primnum)));
}}
""")
    return step(dop, 10, lambda sim, f: packed_transform(sim, "pieces", names[0]))[10]


def test_bullet_mirror_flip():
    """A packed piece whose transform is flipped mid-simulation, first row (an x mirror) and third row, in Box3D and
    in Bullet: the 3x3 each leaves on frame 10. Box3D takes the rotation from `orient`, so an edit of the packed
    transform alone keeps it and only the mirror's sign is kept, as the third row's flip. PASS: that matrix whichever row
    was flipped, within 0.001 (nothing turns the piece, so only rounding differs). Bullet drops the mirror: reported."""
    results = []
    for row in ("first", "third"):
        got = {kind: mirror_flip_run(kind, row) for kind in KINDS}
        fmt = {kind: "[" + " ".join(f"{v:+.2f}" for r in m for v in r) + "]" if m else None for kind, m in got.items()}
        ours = [v for r in got["box3d"] for v in r] if got["box3d"] else []
        ok = len(ours) == 9 and all(close(a, b, 0.001) for a, b in zip(ours, (1, 0, 0, 0, 1, 0, 0, 0, -1)))
        results.append(Result("bullet_mirror_flip", Result.PASS if ok else Result.FAIL,
                               f"{row} row flipped: Box3D {fmt['box3d']}, Bullet {fmt['bullet']}"))
    return results


REST_INPUT_CASES = (
    # label, the packed transform's XYZ rotation, restxform's (None: no restxform), orient's (degrees), the
    # `pivot` attribute (None: P), the packed transform's scale (a negative one mirrors it)
    ("consistent, fresh", (0, 0, 30), (0, 0, 30), (0, 0, 0), None, (1, 1, 1)),
    ("consistent, turned since rest", (0, 0, 30), (0, 0, 0), (0, 0, 30), None, (1, 1, 1)),
    ("packed transform behind orient", (0, 0, 0), (0, 0, 0), (0, 0, 30), None, (1, 1, 1)),
    ("packed transform ahead of orient", (0, 0, 30), (0, 0, 0), (0, 0, 0), None, (1, 1, 1)),
    ("no restxform, orient set", (0, 0, 0), None, (0, 0, 30), None, (1, 1, 1)),
    ("disagreeing, turns that do not commute", (40, 0, 0), (0, 0, 0), (0, 0, 30), None, (1, 1, 1)),
    ("disagreeing, pivot away from P", (0, 0, 0), (0, 0, 0), (0, 0, 30), (5, 5, 5), (1, 1, 1)),
    ("consistent, pivot away from P", (0, 0, 30), (0, 0, 30), (0, 0, 0), (5, 5, 5), (1, 1, 1)),
    ("no restxform, mirrored and scaled, pivot away from P", (40, 0, 0), None, (0, 0, 30), (5, 5, 5), (2, 1, -1)),
)


def rest_input_run(tag, kind, packed, rest, orient, pivot, scale):
    """One packed box at (2, 20, 1) made by a plain Empty Object and SOP Geometry (no packed object asset, so nothing
    resets the rest), with RBD Packed Object's point attributes, then the packed transform (scaled by `scale`),
    `restxform`, `orient` and `pivot` set as given. No gravity or spin. Frame 3: (packed 3x3 rows, restxform as 16 floats or None, orient,
    pivot)."""
    path, _ = packed_boxes(f"{tag}_{kind}_src", [{"size": (0.6, 0.4, 0.8), "center": (2, 20, 1)}])
    ref = new_dopnet(f"{tag}_{kind}_ref")
    stage = packed_object(ref, "pieces", path).node("create_or_overwrite_attributes/OUT")
    geo = new_geo(f"{tag}_{kind}_pieces")
    fetch = create(geo, "object_merge")
    set_parm(fetch, ["objpath1"], stage.path())
    pose = create(geo, "attribwrangle", "pose")
    pose.setInput(0, fetch)
    set_menu_token(pose, "class", "point")

    def quat(r):
        return f"eulertoquaternion(radians(set({r[0]}, {r[1]}, {r[2]})), XFORM_XYZ)"

    vex = [f"matrix3 m = qconvert({quat(packed)});", f"scale(m, set({scale[0]}, {scale[1]}, {scale[2]}));",
           'setprimintrinsic(0, "transform", @ptnum, m);',
           f"p@orient = {quat(orient)};",
           f"4@restxform = matrix(qconvert({quat(rest)}));" if rest is not None else 'removepointattrib(0, "restxform");']
    if pivot is not None:
        vex.append(f"v@pivot = set({pivot[0]}, {pivot[1]}, {pivot[2]});")
    set_parm(pose, ["snippet"], "\n".join(vex))
    display(pose)
    dop = new_dopnet(f"{tag}_{kind}")
    obj = create(dop, "emptyobject", "object")
    set_parm(obj, ["objname"], "pieces")
    sop = create(dop, "sopgeo", "geometry")
    sop.setInput(0, obj)
    set_parm(sop, ["soppath"], pose.path())
    last = sop
    if kind == "bullet":  # Bullet moves a packed piece only with Bullet Data
        last = create(dop, "bulletdata", "bulletdata")
        last.setInput(0, sop)
    label = create(dop, "colliderlabel", "label")
    label.setInput(0, last)
    set_parm(label, ["colliderlabel"], "PackedObject")
    if kind == "box3d":
        solver = box3d_solver(dop, label, gravity=(0, 0, 0))
    else:
        solver = create(dop, "bulletrbdsolver", "bullet_solver")
        solver.setInput(0, label)
    finish(dop, solver)

    def sample(sim, f):
        attrs = point_attributes(sim, "pieces", None, ["orient", "restxform", "pivot"]) or {}
        return packed_transform(sim, "pieces"), attrs.get("restxform"), attrs.get("orient"), attrs.get("pivot")

    return step(dop, 3, sample)[3]


def test_bullet_rest_mismatch():
    """A new packed piece whose packed transform, `restxform`, `orient` and `pivot` are set by hand, in Box3D and in
    Bullet with no packed object asset to reset the rest, on frame 3. Bullet keeps the packed pose and orient and
    makes the rest the packed transform (with its scale and mirror) with orient undone about `pivot`, writing `pivot`
    as P at rest. Box3D does the same unless restxform agrees with all of them (then it keeps it, so a world rebuilt
    mid-simulation keeps its rest). The packed rotation and orient within 0.1 degree, restxform within 0.001 and
    pivot within 0.001 of Bullet's."""
    results = []
    for i, (label, packed, rest, orient, pivot, scale) in enumerate(REST_INPUT_CASES):
        got = {kind: rest_input_run(f"rest_input_{i}", kind, packed, rest, orient, pivot, scale) for kind in KINDS}
        (pb, rb, ob, vb), (pt, rt, ot, vt) = got["box3d"], got["bullet"]
        dpacked = rotation_angle(pb, pt)
        dorient = quat_angle(ob, ot)
        drest = max(abs(x - y) for x, y in zip(rb, rt)) if rb is not None and rt is not None else float("inf")
        dpivot = math.dist(vb, vt)
        text = (f"{label}: against Bullet, packed rotation {dpacked:.2f} deg, orient {dorient:.2f} deg, restxform "
                f"{drest:.4f}, pivot {dpivot:.4f} (Box3D restxform translation "
                f"{tuple(round(c, 3) for c in rb[12:15]) if rb else None}, pivot {tuple(round(c, 3) for c in vb)}; "
                f"Bullet {tuple(round(c, 3) for c in rt[12:15]) if rt else None}, {tuple(round(c, 3) for c in vt)})")
        agrees = dpacked < 0.1 and dorient < 0.1 and drest < 1e-3 and dpivot < 1e-3
        results.append(Result("bullet_rest_mismatch", Result.PASS if agrees else Result.FAIL, text))
    return results


def hull_spin_run(kind, sop_path, name, frames=12, bounds=True, scale=1.0):
    """A 1 kg piece in free fall (gravity gives no torque) given a torque of (0, 0, scale squared) every frame by a SOP
    Solver, as a POP Force would (its inertia goes with the square of its size): the spin it has about z on the last
    frame, from how far it turned over that frame (rad/s). `bounds`: the Box3D Solver's Bounding Box Inertia."""
    tag, torque = f"hull_spin_{name}_{kind}_{int(bounds)}", f"v@torque = {{0, 0, {scale * scale}}};"
    if kind == "box3d" and PORTED != "dop":
        dop = solver_net(tag, sop_path, data={"computemass": 0, "mass": 1.0}, parms={"boundsinertia": int(bounds)})
        edit_each_step(dop, torque)
    else:
        dop = new_dopnet(tag)
        obj = packed_object(dop, "pieces", sop_path, computemass=0, mass=1.0)
        writer = sop_solver(dop, torque)
        if kind == "box3d":
            solver = box3d_solver(dop, None)
            set_parm(solver, ["boundsinertia"], int(bounds))
            last = multisolver(dop, obj, [writer, solver])
        else:
            last = create(dop, "gravity", "gravity")
            last.setInput(0, multisolver(dop, obj, [writer, create(dop, "bulletrbdsolver", "bullet_solver")]))
        finish(dop, last)
    track = step(dop, frames, lambda sim, f: packed_transform(sim, "pieces"))
    return rotation_angle(track[frames - 1], track[frames]) * math.pi / 180.0 * 24.0


def hull_piece_sop(label, scale=1.0):
    """A packed piece far above the origin: a box, or the platonic solid `label` (tetra, icosa), `scale` times its size."""
    tag = f"{label}_{str(scale).replace('.', '_')}"
    if label == "box":
        return packed_boxes(f"hull_spin_box_pieces_{tag}", [{"size": (scale, scale, scale), "center": (0, 1000, 0)}])[0]
    geo = new_geo(f"hull_spin_{tag}")
    src = create(geo, "platonic")
    set_parm(src, ["type"], {"tetra": 0, "icosa": 4}[label])
    size = create(geo, "xform")
    size.setInput(0, src)
    set_parm(size, ["scale"], scale)
    nm = create(geo, "attribwrangle", "name")
    nm.setInput(0, size)
    set_parm(nm, ["class"], 1)
    set_parm(nm, ["snippet"], 's@name = "piece";')
    asm = create(geo, "assemble")
    asm.setInput(0, nm)
    set_parm(asm, ["pack_geo"], 1)
    xf = create(geo, "xform")
    xf.setInput(0, asm)
    set_parm(xf, ["t"], (0.0, 1000.0, 0.0))
    display(xf)
    return xf.path()


def test_bullet_hull_inertia():
    """A torque on a 1 kg box, tetrahedron and icosahedron for 0.5 s, spin in Bullet against Box3D. Bullet takes a
    hull's inertia from the box over it (plus its margin), which Bounding Box Inertia on does too: PASS
    when the spins agree within 8% and a box (its own inertia is exact) within 3%, and with the toggle off the
    tetrahedron's spin differs from Bullet's by over 15% (a Box3D hull's own inertia is much smaller). The Solver SOP's
    Bounding Box Inertia is off by default. The same at 0.2 and 5 times the size (the torque goes with the square): the
    pad (`kBulletInertiaPad`) is a fixed length, as Bullet's margin is, and the tetrahedron stays within 8% at both
    sizes. The icosahedron's implied Bullet pad is 0.115 where the tetrahedron's is 0.08, so it is 3% off at 1 m and 1% at
    5 m, but 14% at 0.2 m: allowed up to 16% there."""
    rows, ok, off_apart = [], True, True
    for scale in (1.0, 0.2, 5.0):
        for label in ("box", "tetra", "icosa"):
            sop_path = hull_piece_sop(label, scale)
            bullet = hull_spin_run("bullet", sop_path, label, scale=scale)
            ours = hull_spin_run("box3d", sop_path, label, scale=scale)
            tol = 0.03 if label == "box" else (0.16 if label == "icosa" and scale < 0.5 else 0.08)
            ok = ok and abs(ours - bullet) <= tol * bullet
            text = f"{label} x{scale:g} Bullet {bullet:.3f} Box3D {ours:.3f}"
            if label == "tetra" and scale == 1.0:
                off = hull_spin_run("box3d", sop_path, label, bounds=False)
                off_apart = abs(off - bullet) > 0.15 * bullet
                text += f" (toggle off {off:.3f})"
            rows.append(text)
    sop = solver_sop("hull_inertia_sop")
    parm = sop.parm("boundsinertia")
    off_by_default = parm is not None and parm.eval() == 0
    rows.append(f"Solver SOP Bounding Box Inertia {'off' if off_by_default else 'missing or on'}")
    good = ok and off_apart and off_by_default
    return [Result("bullet_hull_inertia", Result.PASS if good else Result.FAIL, "spin about z in rad/s: " + "; ".join(rows))]


PRIMR_THROUGH_CASES = ((30, 0, 60), (30, 0, 0), (0, 0, 60), (30, 0, 30), (0, 0, 30), (0, 0, 45), (0, 30, 0),
                       (0, 60, 0))


def test_bullet_primr_through():
    """Which bullet_primR makes Bullet's hand-set box fall through the ground (30 0 60 did in
    bullet_primr_order): the same 0.6 x 0.1 x 0.3 box dropped on the ground with the angles on their own,
    in pairs and in the failing mix. Reports the height each solver rests at and whether it fell through
    (below -1). PASS: Box3D's box ends flat on its large face at every angle, y 0.1 (its half thickness) within 0.02.
    Bullet's heights are only reported: they narrow down what it does."""
    rows, ok = [], True
    for prim_r in PRIMR_THROUGH_CASES:
        got = {kind: primr_rest(kind, prim_r)[0] for kind in KINDS}
        ok = ok and close(got["box3d"], 0.1, 0.02)
        show = lambda y: "fell through" if y < -1.0 else f"y {y:.3f}"  # noqa: E731
        rows.append(f"primR {prim_r}: Box3D {show(got['box3d'])}, Bullet {show(got['bullet'])}")
    return [Result("bullet_primr_through", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


PRIMT_PRIMR_CASES = (
    # label, half extents, bullet_primT, bullet_primR
    ("box 0.6 0.1 0.3, primT up 0.3, primR 0 0 90", (0.6, 0.1, 0.3), (0, 0.3, 0), (0, 0, 90)),
    ("box 0.6 0.1 0.3, primT x 0.4, primR 0 0 90", (0.6, 0.1, 0.3), (0.4, 0, 0), (0, 0, 90)),
    ("box 0.6 0.1 0.3, primT (0.2, 0.3, -0.2), primR 90 90 0", (0.6, 0.1, 0.3), (0.2, 0.3, -0.2), (90, 90, 0)),
    ("box 0.5 0.25 0.5, primT down 0.2, primR 0 90 0", (0.5, 0.25, 0.5), (0, -0.2, 0), (0, 90, 0)),
)


def test_bullet_primt_primr():
    """bullet_primT together with bullet_primR on a static hand-set box at the origin: the height of its
    top (a plate dropped on it stops there), within 0.03 of Bullet's. The angles are multiples of 90
    degrees so the top is a flat face; the offset is applied to the turned shape in both."""
    results = []
    for i, (label, half, prim_t, prim_r) in enumerate(PRIMT_PRIMR_CASES):
        attrs = shape_attrs("box", half, 0.5, 1.0, prim_t, prim_r)
        top = {kind: shape_top(f"primt_primr_{i}", kind, attrs) for kind in KINDS}
        ok = close(top["box3d"], top["bullet"], 0.03)
        results.append(Result("bullet_primt_primr", Result.PASS if ok else Result.FAIL,
                              f"{label}: top {top['box3d']:.3f} above the piece's centre in Box3D, "
                              f"{top['bullet']:.3f} in Bullet"))
    return results


def irregular_piece_sop(name, which):
    """A SOP object holding one packed irregular piece at y 3, as a fractured piece is: "cone" (a 4-sided cone, apex
    down, base radius 1, height 2) or "wedge" (a 2 x 1 x 1 box with one top edge pulled in to a ridge, turned 20 degrees
    about x)."""
    def build(geo):
        if which == "cone":
            src = create(geo, "tube")
            set_parm(src, ["type"], 1)  # Polygon
            set_parm(src, ["rad"], (1.0, 0.0))
            set_parm(src, ["height"], 2.0)
            set_parm(src, ["cols"], 4)
            set_parm(src, ["cap"], 1)
        else:
            box = create(geo, "box")
            set_parm(box, ["size"], (2.0, 1.0, 1.0))
            src = create(geo, "attribwrangle")
            src.setInput(0, box)
            set_parm(src, ["snippet"], "if (@P.y > 0) @P.z = 0.25;\n@P = @P * qconvert(radians(set(20, 0, 0)));")
        asm = create(geo, "assemble")
        asm.setInput(0, src)
        set_parm(asm, ["pack_geo"], 1)
        xf = create(geo, "xform")
        xf.setInput(0, asm)
        set_parm(xf, ["t"], (0.0, 3.0, 0.0))
        attrs = create(geo, "attribwrangle")
        attrs.setInput(0, xf)
        return attrs

    return single_object_geo(name, build)


def packed_rest(tag, kind, sop_path, vex, frames=90, pose=False):
    """A packed piece from `sop_path` with `vex` run over its point (its shape attributes), dropped on the ground with
    no bounce: (its point's position on the first and the last frame, the solver's messages). `pose`: also the
    primitive's transform and `pivot` on the last frame."""
    wr = hou.node(sop_path)
    if kind == "box3d" and PORTED != "dop":
        set_parm(wr, ["snippet"], vex + " f@bounce = 0;")
        dop, name = solver_net(f"{tag}_{kind}", sop_path, ground={"bounce": 0.0}), "pieces"
        solver = dop.sop
    else:
        set_parm(wr, ["snippet"], vex)
        dop, name = new_dopnet(f"{tag}_{kind}"), "obj"
        obj = packed_object(dop, "obj", sop_path, bounce=0.0)
        ground = ground_object(dop, f"{tag}_{kind}_ground", bounce=0.0)
        solver = solver_for(kind, dop, merge(dop, [ground, obj]))
        finish(dop, solver)

    def sample(sim, f):
        pos = next(iter(packed_positions(sim, name).values()))
        if not pose or f != frames:
            return pos
        prim = sim.findObject(name).geometry().prims()[0]
        return pos, prim.intrinsicValue("packedfulltransform"), prim.intrinsicValue("pivot")

    track = step(dop, frames, sample)
    children = dop.dopnet.children() if name == "pieces" else dop.children()
    messages = node_messages(solver) + [m for n in children if n.type().name() == "bulletrbdsolver"
                                        for m in node_messages(n)]
    if pose:
        return track[1], track[frames][0], messages, track[frames][1], track[frames][2]
    return track[1], track[frames], messages


def ritter_sphere(points):
    """Houdini's bounding sphere (Bullet's AutoFit sphere): Ritter's algorithm from the first point, the farthest point
    (the first of equals) and the one farthest from that making the first sphere, then every point in reverse order
    growing it. (centre, radius)."""
    def dist(a, b):
        return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))

    def farthest(frm):
        best, best_d = frm, 0.0
        for pt in points:
            d = dist(frm, pt)
            if d > best_d:
                best, best_d = pt, d
        return best

    y = farthest(points[0])
    z = farthest(y)
    centre = [0.5 * (a + b) for a, b in zip(y, z)]
    radius = dist(y, z) / 2
    for pt in reversed(points):
        d = dist(centre, pt)
        if d > radius:
            grown = 0.5 * (radius + d)
            centre = [c + (q - c) * (grown - radius) / d for c, q in zip(centre, pt)]
            radius = grown
    return centre, radius


def test_bullet_autofit_irregular():
    """Auto Fit on irregular packed pieces (the shapes a fracture makes): a packed cone and a packed wedge dropped on
    the ground, collided as a fitted box, sphere and capsule, in Box3D and in Bullet. The piece's height after 90
    frames within 0.05 of Bullet's (x and z reported only: the round shapes roll). A fitted sphere's centre is not the
    piece's origin (Bullet's is Ritter's bounding sphere of the points, not about the bounds: ritter_sphere, which
    Bullet's own `pivot` must equal), and Bullet moves the point there while Box3D's stays at the pivot, so a sphere
    is compared by its centre's height (that point through the piece's transform). INFO when Bullet's piece never
    moved (nothing to compare), with its solver's messages."""
    results = []
    for which in ("cone", "wedge"):
        for georep in ("box", "sphere", "capsule"):
            got = {}
            for kind in KINDS:
                path = irregular_piece_sop(f"autofit_{which}_{georep}_{kind}_piece", which)
                got[kind] = packed_rest(f"autofit_{which}_{georep}", kind, path,
                                        f's@bullet_georep = "{georep}"; i@bullet_autofit = 1;', pose=True)
            # The points as the packed piece is made from them (the Assemble's input: the wrangle's, the Xform's and the
            # Assemble's inputs back from the attribute wrangle at `path`).
            src = hou.node(path).inputs()[0].inputs()[0].inputs()[0]
            centre, radius = ritter_sphere([tuple(pt.position()) for pt in src.geometry().points()])

            def height(kind):
                if georep != "sphere":
                    return got[kind][1][1]
                m = got[kind][3]
                return sum(c * m[4 * r + 1] for r, c in enumerate(centre)) + m[13]

            ok = close(height("box3d"), height("bullet"), 0.05)
            still = (got["bullet"][1] - got["bullet"][0]).length() < 1e-4
            fmt = {kind: "(" + ", ".join(f"{c:.3f}" for c in got[kind][1]) + ")" for kind in KINDS}
            status = Result.INFO if still else (Result.PASS if ok else Result.FAIL)
            note = f", the sphere's centre {height('box3d'):.3f} against {height('bullet'):.3f}" if georep == "sphere" else ""
            results.append(Result("bullet_autofit_irregular", status,
                                  f"{which}, fitted {georep}: the piece after 90 frames Box3D {fmt['box3d']}, "
                                  f"Bullet {fmt['bullet']}{note}"
                                  + (f" (Bullet's piece never moved; messages {got['bullet'][2] or 'none'})"
                                     if still else "")))
            if georep == "sphere" and not still:
                pivot = got["bullet"][4]
                same = max(abs(a - b) for a, b in zip(pivot, centre)) < 2e-3
                results.append(Result("bullet_autofit_irregular", Result.PASS if same else Result.FAIL,
                                      f"{which}: Bullet's sphere centre (its pivot) ({pivot[0]:.3f}, {pivot[1]:.3f}, "
                                      f"{pivot[2]:.3f}), ritter_sphere's ({centre[0]:.3f}, {centre[1]:.3f}, {centre[2]:.3f}), "
                                      f"radius {radius:.3f}"))
    return results


def origin_piece_run(tag, kind, attrs, ground_top, frames, edit_vex=None):
    """A packed 1 m box at the origin with the shape attributes `attrs`, over a static ground whose top is at
    `ground_top` (both in one RBD Packed Object, no bounce), `edit_vex` a SOP Solver's wrangle over the points before
    the physics: the box's height per frame. The box starts at the origin because Bullet builds a dynamic hand-set
    piece there (bullet_shape_position)."""
    # The ground needs every attribute the box has (packed_boxes): the box's, under FLAT_GROUND's, not deforming.
    ground_attrs = {**attrs, **FLAT_GROUND, "bounce": 0.0}
    if "deforming" in attrs:
        ground_attrs["deforming"] = 0
    ground = {"size": (20, 1, 20), "center": (0, ground_top - 0.5, 0), "attrs": ground_attrs}
    path, names = packed_boxes(f"{tag}_{kind}_pieces", [ground, {"size": (1, 1, 1), "center": (0, 0, 0), "attrs": attrs}])
    if kind == "box3d" and PORTED != "dop":
        net = solver_net(f"{tag}_{kind}", path)
        if edit_vex is not None:
            edit_each_step(net, edit_vex)
        return step(net, frames, lambda sim, f: packed_positions(sim, "pieces")[names[1]][1])
    dop = new_dopnet(f"{tag}_{kind}")
    obj = packed_object(dop, "pieces", path, keep_velocity=True, bounce=0.0)
    if edit_vex is None:
        finish(dop, solver_for(kind, dop, obj))
    else:
        edit = sop_solver(dop, edit_vex)
        physics = box3d_solver(dop, None) if kind == "box3d" else create(dop, "bulletrbdsolver", "bullet_solver")
        last = multisolver(dop, obj, [edit, physics])
        if kind != "box3d":
            grav = create(dop, "gravity", "gravity")
            grav.setInput(0, last)
            last = grav
        finish(dop, last)
    return step(dop, frames, lambda sim, f: packed_positions(sim, "pieces")[names[1]][1])


def test_bullet_autofit_valid():
    """`bullet_autofit_valid` on a packed 1 m box with a hand-set `bullet_primS` of (1, 1, 1), as an earlier fit
    would have left it, dropped from 2 above the ground with no bounce: Auto Fit on with valid 1 and 0 (Bullet's rule:
    1 trusts the stored values, 0 fits again), and Auto Fit off with valid 0. Its height above the ground after 90
    frames (0.5 fitted, 1.0 hand-set) within 0.03 of Bullet's."""
    cases = (("Auto Fit on, valid 1", 1, 1), ("Auto Fit on, valid 0", 1, 0), ("Auto Fit off, valid 0", 0, 0))
    results = []
    for label, autofit, valid in cases:
        attrs = dict(shape_attrs("box", (1.0, 1.0, 1.0), 0.5, 1.0, (0, 0, 0), (0, 0, 0)), bullet_autofit=autofit,
                     bullet_autofit_valid=valid)
        got = {kind: origin_piece_run(f"autofit_valid_{autofit}{valid}", kind, attrs, -2.0, 90)[90] + 2.0
               for kind in KINDS}
        ok = close(got["box3d"], got["bullet"], 0.03)
        results.append(Result("bullet_autofit_valid", Result.PASS if ok else Result.FAIL,
                              f"{label}: height above the ground after 90 frames Box3D {got['box3d']:.3f}, Bullet "
                              f"{got['bullet']:.3f} (0.5 fitted, 1.0 hand-set)"))
    return results


def test_bullet_deforming_hand_set():
    """`deforming` on a hand-set shape: a packed 1 m box resting on the ground with Auto Fit off and `bullet_primS`
    (0.5, 0.5, 0.5), whose `bullet_primS` a SOP Solver sets to (0.5, 1, 0.5) on frame 20, with `deforming` 0 and 1, in
    Box3D and in Bullet. The box's height above the ground on frame 60 (0.5 as made, 1.0 grown) within 0.03 of
    Bullet's in each."""
    # Only the box has `deforming`: the ground keeps its shape.
    grow = ('if (@Frame >= 20 && haspointattrib(0, "deforming") && i@active == 1) '
            'setpointattrib(0, "bullet_primS", @ptnum, set(0.5, 1.0, 0.5));')
    results = []
    for deforming in (0, 1):
        attrs = dict(shape_attrs("box", (0.5, 0.5, 0.5), 0.5, 1.0, (0, 0, 0), (0, 0, 0)), deforming=deforming)
        got = {kind: origin_piece_run(f"deforming_hand_set_{deforming}", kind, attrs, -0.5, 60, grow)[60] + 0.5
               for kind in KINDS}
        ok = close(got["box3d"], got["bullet"], 0.03)
        results.append(Result("bullet_deforming_hand_set", Result.PASS if ok else Result.FAIL,
                              f"deforming {deforming}: height above the ground on frame 60 Box3D {got['box3d']:.3f}, "
                              f"Bullet {got['bullet']:.3f} (0.5 as made, 1.0 grown)"))
    return results


def spin_reach(kind, computecom, frames=48):
    """(the furthest the bar's packed transform gets from the origin, where it ends) over `frames` frames with no
    gravity. The packed transform, not the point: Bullet moves the point to the centre of mass and writes
    `pivot`, Box3D keeps the point on the body origin, and the transform is what the geometry follows."""
    path, _ = offset_bar(f"computecom_{kind}_{computecom}_pieces")
    if kind == "box3d" and PORTED != "dop":  # what RBD Packed Object's parameters would write, on the point
        wr = hou.node(path)
        set_parm(wr, ["snippet"], wr.parm("snippet").eval() +
                 f" i@computecom = {computecom};\nv@w = set(0, radians(171.887), 0);")
        dop = solver_net(f"computecom_{kind}_{computecom}", path, gravity=(0, 0, 0))
    else:
        dop = new_dopnet(f"computecom_{kind}_{computecom}")
        finish(dop, solver_for(kind, dop, packed_object(dop, "pieces", path, computecom=computecom, angvely=171.887),
                              gravity=(0, 0, 0)))
    if kind != "box3d":
        set_parm(dop.node("gravity"), ["force"], (0, 0, 0))

    def where(sim, f):
        prim = sim.findObject("pieces").geometry().prims()[0]
        return hou.Vector3(prim.intrinsicValue("packedfulltransform")[12:15])

    track = step(dop, frames, where)
    return max(p.length() for p in track.values()), track[frames]


def test_bullet_computecom():
    """computecom on a point: a bar whose shape is 1 m from its point, spun at 3 rad/s (RBD Packed Object's angular velocity, which also writes computecom) with no gravity. On, the
    centre of mass stays fixed and the piece swings round it (furthest reach about 2); off, the point is the
    centre and stays at the origin. Box3D must do both and agree with Bullet (within 0.02)."""
    reach = {(kind, com): spin_reach(kind, com) for kind in KINDS for com in (1, 0)}
    results = []
    for com in (1, 0):
        (rb, eb), (rt, et) = reach[("box3d", com)], reach[("bullet", com)]
        apart = (eb - et).length()
        if com:
            ok = rb > 1.5 and close(rb, rt, 0.02) and apart < 0.02
        else:
            ok = rb < 0.02 and rt < 0.02
        results.append(Result("bullet_computecom", Result.PASS if ok else Result.FAIL,
                              f"computecom {com}: the bar's transform reaches {rb:.3f} from the origin in Box3D, "
                              f"{rt:.3f} in Bullet, and the two end {apart:.4f} apart (on: about 2 and agreeing; "
                              f"off: it stays put)"))
    return results


def com_bar_scene(tag, extra=None):
    """The offset bar (2 x 1 x 1, its point at the origin, its shape centred 1 m along x, named `bar` on its point),
    merged with packed boxes `extra` (packed_boxes specs). Returns (sop path, the extra pieces' names)."""
    geo = new_geo(tag)
    box = create(geo, "box", "bar")
    set_parm(box, ["size"], (2.0, 1.0, 1.0))
    set_parm(box, ["t"], (1.0, 0.0, 0.0))
    pack = create(geo, "pack", "pack")
    pack.setInput(0, box)
    set_parm(pack, ["pivot"], 0)  # origin: the point is not the shape's centre
    wr = create(geo, "attribwrangle", "attributes")
    wr.setInput(0, pack)
    set_parm(wr, ["class"], 2)
    set_parm(wr, ["snippet"], 's@name = "bar";\ni@active = 1;')
    last, names = wr, []
    if extra:
        path, names = packed_boxes(tag + "_extra", extra)
        source = create(geo, "object_merge", "extra")
        set_parm(source, ["objpath1"], path)
        last = create(geo, "merge", "both")
        last.setInput(0, wr)
        last.setInput(1, source)
    display(last)
    return last.path(), names


def com_bar_state(sim, f):
    """The bar's packed transform (position, 3x3 rotation), where its geometry is, and its v and w."""
    g = sim.findObject("pieces").geometry()
    i = next(k for k, p in enumerate(g.points()) if p.attribValue("name") == "bar")
    m = g.prims()[i].intrinsicValue("packedfulltransform")
    a = point_attributes(sim, "pieces", "bar", ["v", "w"])
    still = (0.0, 0.0, 0.0)  # the Solver SOP's pieces have no v and w on the first frame
    return (hou.Vector3(m[12:15]), [[m[r * 4 + c] for c in range(3)] for r in range(3)], a["v"] or still,
            a["w"] or still)


def _com_bar_net(tag, path, names, case, force):
    """com_bar_run's scene on the Solver SOP. What RBD Packed Object's parameters would write goes on the points."""
    attrs = "i@computecom = 1;"
    if case == "spin":
        attrs += " v@v = {1, 0, 0};\n v@w = set(0, radians(171.887), 0);"
    path = append_sop(path, "attribwrangle", lambda n: set_parm(n, ["snippet"], attrs))
    still = None if case in ("pin", "glue") else (0, 0, 0)
    if case == "pin":
        line = ("", (2, 0, 0), "bar", (2, 0, 0), "Hard", {"constraint_type": "position"})
        return sop_joints(tag, path, constraint_lines(tag + "_network", [line]), [("hardconrel", {"restlength": 0.0})],
                          {"constraint_type": "position"})
    if case == "glue":
        line = ("bar", (0, 0, 0), names[0], (0, 0, 0), "Glue")
        return sop_joints(tag, path, constraint_lines(tag + "_network", [line]), [("glueconrel", {"strength": 1e12})])
    dop = solver_net(tag, path, gravity=still)
    if case == "force":
        edit_each_step(dop, force)
    return dop


def com_bar_run(tag, kind, case):
    """The offset bar with computecom on, in `case`: "spin" (3 rad/s about y and 1 m/s along x, no gravity), "pin"
    (hanging from the world by a SideFX Hard pin at its far end), "glue" (glued to a box beside its point, dropped onto
    the ground), "force" (point force (0, 20000, 0) and torque (0, 0, 2000) every frame, no gravity)."""
    extra = None
    if case == "glue":
        extra = [{"size": (1, 1, 1), "center": (-0.5, 0, 0), "attrs": {"active": 1}},
                 dict(GROUND, center=(0, -3.5, 0), attrs={"active": 0})]
    path, names = com_bar_scene(tag + "_geo", extra)
    force = "v@force = {0, 20000, 0};\nv@torque = {0, 0, 2000};"
    if kind == "box3d" and PORTED != "dop":
        return step(_com_bar_net(tag, path, names, case, force), 36 if case == "glue" else 24, com_bar_state)
    dop = new_dopnet(tag)
    spin = {"angvely": 171.887, "vel": (1.0, 0.0, 0.0)} if case == "spin" else {}
    last = packed_object(dop, "pieces", path, computecom=1, **spin)
    if case in ("pin", "glue"):
        kind_node = create(dop, "hardconrel" if case == "pin" else "glueconrel", "joint")
        set_parm(kind_node, ["restlength"] if case == "pin" else ["strength"], 0.0 if case == "pin" else 1e12)
        net = create(dop, "constraintnetwork", "constraint_network")
        net.setInput(0, last)
        line = (("", (2, 0, 0), "bar", (2, 0, 0), "Hard", {"constraint_type": "position"}) if case == "pin"
                else ("bar", (0, 0, 0), names[0], (0, 0, 0), "Glue"))
        set_parm(net, ["soppath"], constraint_lines(tag + "_network", [line]))
        net.setInput(1, kind_node)
        last = net
    gravity = case in ("pin", "glue")
    writer = sop_solver(dop, force) if case == "force" else None
    if kind == "box3d":
        solver = box3d_solver(dop, None if writer else last, gravity=None if gravity else (0, 0, 0))
        last = multisolver(dop, last, [writer, solver]) if writer else solver
    else:
        solver = create(dop, "bulletrbdsolver", "bullet_solver")
        if writer:
            last = multisolver(dop, last, [writer, solver])
        else:
            solver.setInput(0, last)
            last = solver
        if gravity:
            pull = create(dop, "gravity", "gravity")
            pull.setInput(0, last)
            last = pull
    finish(dop, last)
    return step(dop, 36 if case == "glue" else 24, com_bar_state)


def test_bullet_computecom_cases():
    """computecom (on) with a velocity, a joint, Glue and forces, against Bullet: the offset bar (its point 1 m from its
    shape's centre; Bullet moves the point to the centre of mass, Box3D keeps it on the body origin, so the packed
    transform, which the geometry follows, is compared). Spinning at 3 rad/s while moving at 1 m/s: v and w are the
    centre's in both. Hanging by a pin at its far end, swinging. Pushed by a point force and twisted by a point torque:
    both act at the centre of mass. Glued to a box and dropped: the same through the fall. Passes when the transforms
    are within 0.01 and 0.2 degrees and v / w within 0.05 on every frame (the glued chunk to frame 12; after its
    landing within 0.15 and 2 degrees: any box landing flat at speed tips slightly in Box3D, glued or not, see
    status.md)."""
    rows, ok = [], True
    for case in ("spin", "pin", "force", "glue"):
        got = {kind: com_bar_run(f"com_{case}_{kind}", kind, case) for kind in KINDS}
        worst_p = worst_r = worst_v = 0.0
        late_p = late_r = 0.0
        for f in sorted(got["box3d"]):
            a, b = got["box3d"][f], got["bullet"][f]
            dp, dr = (a[0] - b[0]).length(), rotation_angle(a[1], b[1])
            dv = max((hou.Vector3(a[2]) - hou.Vector3(b[2])).length(), (hou.Vector3(a[3]) - hou.Vector3(b[3])).length())
            if case == "glue" and f > 12:
                late_p, late_r = max(late_p, dp), max(late_r, dr)
                continue
            worst_p, worst_r, worst_v = max(worst_p, dp), max(worst_r, dr), max(worst_v, dv)
        good = worst_p < 0.01 and worst_r < 0.2 and worst_v < 0.05 and late_p < 0.15 and late_r < 2.0
        ok = ok and good
        rows.append(f"{case}: largest differences {worst_p:.4f}, {worst_r:.2f} deg, v / w {worst_v:.3f}"
                    + (f" (after landing {late_p:.3f}, {late_r:.2f} deg)" if case == "glue" else ""))
    return [Result("bullet_computecom_cases", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def plane_rest(kind, georep, frames=90):
    """Height a 1 m box dropped from y 3 stops at, over a static piece at (0, 1, 0) whose shape is `georep`."""
    ground = {"size": (1, 1, 1), "center": (0, 1, 0),
              "attrs": {"active": 0, "bullet_georep": georep, "bullet_autofit": 1}}
    box = {"size": (1, 1, 1), "center": (0, 3, 0),
           "attrs": {"active": 1, "bullet_georep": "box", "bullet_autofit": 1}}
    path, names = packed_boxes(f"plane_{kind}_{georep}_pieces", [ground, box])
    dop = compared_scene(f"plane_{kind}_{georep}", kind, path)
    return step(dop, frames, lambda sim, f: packed_positions(sim, "pieces")[names[1]][1])[frames]


def test_bullet_plane_piece():
    """bullet_georep plane on a static packed piece: a ground (a wide, deep box) through the piece's point facing +y,
    so a 1 m box dropped on it rests at the piece's height plus 0.5 (1.5 here). As a box the piece would
    carry the box up to 2.0. Box3D must give 1.5; Bullet's result is INFO."""
    results = []
    got = {kind: plane_rest(kind, "plane") for kind in KINDS}
    asbox = plane_rest("box3d", "box")
    ok = close(got["box3d"], 1.5, 0.03) and close(asbox, 2.0, 0.03)
    results.append(Result("bullet_plane_piece", Result.PASS if ok else Result.FAIL,
                          f"box on a plane piece at y 1 rests at {got['box3d']:.3f} in Box3D (expected 1.5); on a box "
                          f"piece {asbox:.3f} (expected 2.0)"))
    results.append(Result("bullet_plane_piece", Result.INFO,
                          f"Bullet: the same box on a plane piece ends at y {got['bullet']:.3f}"))
    return results


BALL_RADIUS = 0.2 * math.sqrt(3.0)  # a sphere fitted to a 0.4 box passes through its corners


def _on_solver_sop(tag, geo, piece, balls, data=None):
    """The group_connected scenes on the Solver SOP, whose pieces are one input: the static SOP `piece` merged with
    `balls` (packed_boxes specs, made active), on a ground. Returns the balls' heights on frame 90."""
    balls = [dict(ball, attrs=dict(ball["attrs"], active=1)) for ball in balls]
    balls_path, names = configured_boxes(tag + "_balls", balls)
    # A Configure writes `active` as it is given, so the merge's default (0) reaches no ball.
    other = create(geo, "object_merge", "balls")
    set_parm(other, ["objpath1"], balls_path)
    both = create(geo, "merge", "with_balls")
    both.setInput(0, piece)
    both.setInput(1, other)
    display(both)
    net = solver_net(tag, both.path(), ground={}, data=data)
    pos = step(net, 90, lambda sim, f: packed_positions(sim, "pieces") if f == 90 else None)[90]
    return [pos[n][1] for n in names] if pos else [float("nan")] * len(names)


def _group_connected_ball(kind, option, attr):
    """The height a small ball comes to rest at after dropping on a static piece of two cubes 2 apart (one packed
    primitive). Hulled as one set the ball rests on the cubes' tops (1 + BALL_RADIUS); one hull per cube, it falls
    through the gap to the ground (BALL_RADIUS). option: the object's own setting (Box3D Data's Hull per Connected, RBD Packed Object's
    bullet_groupconnected), attr: the point's bullet_groupconnected (None: no attribute)."""
    tag = f"group_connected_{kind}_{option}_{attr}"
    geo = new_geo(tag + "_geo")
    cubes = []
    for x in (-1.5, 1.5):
        box = create(geo, "box")
        set_parm(box, ["size"], (1, 1, 1))
        move = create(geo, "xform")
        move.setInput(0, box)
        set_parm(move, ["t"], (x, 0.5, 0.0))
        cubes.append(move)
    both = create(geo, "merge")
    for i, c in enumerate(cubes):
        both.setInput(i, c)
    pack = create(geo, "pack")
    pack.setInput(0, both)
    set_parm(pack, ["packbyname"], 0)
    piece = create(geo, "attribwrangle", "piece")
    piece.setInput(0, pack)
    set_parm(piece, ["class"], 2)
    set_parm(piece, ["snippet"], 's@name = "piece";\ni@active = 0;' + ("" if attr is None else f" i@bullet_groupconnected = {attr};"))
    display(piece)
    ball = {"size": (0.4, 0.4, 0.4), "center": (0, 3, 0), "attrs": {"bullet_georep": "sphere"}}
    if kind == "box3d" and PORTED != "dop":
        return _on_solver_sop(tag, geo, piece, [ball], data={"hullperconnected": option})[0]
    ball_path, _ = packed_boxes(tag + "_ball", [ball])
    dop = new_dopnet(tag)
    obj = packed_object(dop, "piece", piece.path())
    if kind == "bullet":
        set_parm(obj, ["bullet_groupconnected"], option)
    else:
        obj = box3d_data(dop, obj, "piece_data", hullperconnected=option)
    ball = packed_object(dop, "ball", ball_path)
    finish(dop, solver_for(kind, dop, merge(dop, [ground_object(dop, tag + "_ground"), obj, ball])))
    track = step(dop, 90, lambda sim, f: packed_positions(sim, "ball") if f == 90 else None)
    pos = track[90]
    return next(iter(pos.values()))[1] if pos else float("nan")


def test_bullet_group_connected():
    """Hull per Connected as a point attribute, Box3D and Bullet on the same scene: the point's bullet_groupconnected
    decides whichever way the object's setting is, and the object's setting counts where the point has none."""
    cases = ((0, None), (1, None), (0, 1), (1, 0))
    rows, ok = [], True
    for option, attr in cases:
        through = bool(attr) if attr is not None else bool(option)
        got = {kind: _group_connected_ball(kind, option, attr) for kind in KINDS}
        want = BALL_RADIUS if through else 1.0 + BALL_RADIUS
        good = all(abs(y - want) < 0.05 for y in got.values())
        ok = ok and good
        rows.append(f"object {option}, point {attr}: ball rests at Box3D {got['box3d']:.3f}, Bullet {got['bullet']:.3f} "
                    f"(expected {want:.3f}, {'through the gap' if through else 'on top'})")
    return [Result("bullet_group_connected", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def _group_connected_pair(kind):
    """Two static pieces copied from one packed source (so they share its geometry), the first with
    bullet_groupconnected 1 and the second with 0, and a ball dropped on the middle of each: the heights the balls
    rest at, first then second."""
    tag = f"group_connected_pair_{kind}"
    geo = new_geo(tag + "_geo")
    cubes = []
    for x in (-1.5, 1.5):
        box = create(geo, "box")
        set_parm(box, ["size"], (1, 1, 1))
        move = create(geo, "xform")
        move.setInput(0, box)
        set_parm(move, ["t"], (x, 0.5, 0.0))
        cubes.append(move)
    both = create(geo, "merge")
    for i, c in enumerate(cubes):
        both.setInput(i, c)
    pack = create(geo, "pack")
    pack.setInput(0, both)
    set_parm(pack, ["packbyname"], 0)
    spots = create(geo, "add")
    set_parm(spots, ["points"], 2)
    for i, x in enumerate((-6.0, 6.0)):
        set_parm(spots, [f"usept{i}"], 1)
        set_parm(spots, [f"pt{i}"], (x, 0.0, 0.0))
    copies = create(geo, "copytopoints::2.0")
    copies.setInput(0, pack)
    copies.setInput(1, spots)
    piece = create(geo, "attribwrangle", "pieces")
    piece.setInput(0, copies)
    set_parm(piece, ["class"], 2)
    set_parm(piece, ["snippet"], 's@name = @ptnum == 0 ? "a" : "b";\ni@active = 0;\ni@bullet_groupconnected = @ptnum == 0;')
    display(piece)
    drops = [{"size": (0.4, 0.4, 0.4), "center": (x, 3, 0), "attrs": {"bullet_georep": "sphere"}} for x in (-6.0, 6.0)]
    if kind == "box3d" and PORTED != "dop":
        return _on_solver_sop(tag, geo, piece, drops)
    balls_path, names = packed_boxes(tag + "_balls", drops)
    dop = new_dopnet(tag)
    balls = packed_object(dop, "balls", balls_path)
    finish(dop, solver_for(kind, dop, merge(dop, [ground_object(dop, tag + "_ground"),
                                                   packed_object(dop, "pieces", piece.path()), balls])))
    track = step(dop, 90, lambda sim, f: packed_positions(sim, "balls") if f == 90 else None)
    pos = track[90]
    return [pos[n][1] for n in names] if pos else [float("nan")] * 2


def test_bullet_group_connected_shared_source():
    """Two pieces copied from one packed primitive, one with bullet_groupconnected 1 and one with 0, each get their
    own shapes: the ball dropped on the first falls through the gap and the one on the second rests on top. Box3D
    only: Bullet gives the second copy the first's shapes (both balls fall through), which is not matched."""
    got = _group_connected_pair("box3d")
    want = [BALL_RADIUS, 1.0 + BALL_RADIUS]
    ok = all(abs(y - w) < 0.05 for y, w in zip(got, want))
    return [Result("bullet_group_connected_shared_source", Result.PASS if ok else Result.FAIL,
                   f"balls rest at {[round(y, 3) for y in got]} (expected {[round(w, 3) for w in want]}: through the "
                   f"gap, then on top)")]


TESTS = {
    "bullet_group_connected_shared_source": test_bullet_group_connected_shared_source,
    "bullet_group_connected": test_bullet_group_connected,
    "bullet_computecom": test_bullet_computecom,
    "bullet_computecom_cases": test_bullet_computecom_cases,
    "bullet_plane_piece": test_bullet_plane_piece,
    "bullet_rest_rescan": test_bullet_rest_rescan,
    "bullet_mirror_flip": test_bullet_mirror_flip,
    "bullet_rest_mismatch": test_bullet_rest_mismatch,
    "bullet_primr_through": test_bullet_primr_through,
    "bullet_primt_primr": test_bullet_primt_primr,
    "bullet_autofit_irregular": test_bullet_autofit_irregular,
    "bullet_autofit_valid": test_bullet_autofit_valid,
    "bullet_deforming_hand_set": test_bullet_deforming_hand_set,
    "bullet_rest_convention": test_bullet_rest_convention,
    "bullet_shape_attributes": test_bullet_shape_attributes,
    "bullet_shape_position": test_bullet_shape_position,
    "bullet_cylinder": test_bullet_cylinder,
    "bullet_primr_order": test_bullet_primr_order,
    "bullet_shape_probe": test_bullet_shape_probe,
    "bullet_hull_inertia": test_bullet_hull_inertia,
    "bullet_primitive_types": test_bullet_primitive_types,
}
