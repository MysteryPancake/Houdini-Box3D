"""Helpers the checks_bullet_* modules share: building one scene per solver and comparing rotations.

Each checks_bullet_* test builds one scene per solver (solver_for) and compares the numbers. A disagreement is a FAIL
with both values in the message, so the first run says which side to change."""

import math

import hou
from b3dtest import (create, display, find_network_geometry, new_geo, packed_positions, packed_transform, set_parm,
                     SetupError, step)
from checks_constraints import hanging_pair
from checks_sop_common import PORTED


KINDS = ("box3d", "bullet")


def rotation_angle(a, b):
    """The angle in degrees of the rotation taking 3x3 row matrix `a` to `b`."""
    trace = sum(sum(a[i][k] * b[i][k] for k in range(3)) for i in range(3))
    return math.degrees(math.acos(max(-1.0, min(1.0, (trace - 1.0) / 2.0))))


def quat_angle(a, b):
    """The angle in degrees between two rotations given as (x, y, z, w) quaternions."""
    dot = abs(sum(x * y for x, y in zip(a, b)))
    return math.degrees(2.0 * math.acos(max(-1.0, min(1.0, dot))))


CENTRES = ((0.0, 4.0, 0.0), (0.5, 2.0, 0.0))  # the fixed piece and the hanging one, 2.06 apart
SHARED = ((0.25, 3.0, 0.0), (0.25, 3.0, 0.0))  # one point between them: the centres end up at most 2.06 apart


def joint_run(tag, kind, conrel_type, line_attrs, hang_rotate, anchors, spin, conrel_parms=None):
    """A piece hanging 2 below a fixed one through a SideFX constraint, the hanging piece turned by
    `hang_rotate` before the start: (centre distance, how far it turned since frame 1 in degrees)
    after 2 s."""
    hang = {"active": 1, "w": tuple(spin)}
    fixed = {"active": 0, "w": (0.0, 0.0, 0.0)}
    pieces = [{"size": (1, 1, 1), "center": CENTRES[0], "attrs": fixed},
              {"size": (1, 1, 1), "center": CENTRES[1], "rotate": hang_rotate, "attrs": hang}]
    dop, names = hanging_pair(f"{tag}_{kind}", None, line_attrs=line_attrs, conrels=[(conrel_type, dict(conrel_parms or {}))],
                              solver_kind=kind, pieces=pieces, anchors=anchors, keep_velocity=True, kind=PORTED)

    def sample(sim, f):
        return packed_positions(sim, "pieces"), packed_transform(sim, "pieces", names[1])

    track = step(dop, 48, sample)
    pos, rot = track[48]
    return (pos[names[1]] - pos[names[0]]).length(), rotation_angle(track[1][1], rot)


def set_type_exactly(node, label):
    """Sets the SOP's Primitive Type menu to the item named `label` (not just containing it: a
    sphere's 'Mesh' is not 'Polygon Mesh')."""
    parm = node.parm("type")
    if parm is None:
        raise SetupError(f"{node.path()} has no 'type' menu")
    labels = list(parm.menuLabels())
    for i, item in enumerate(labels):
        if item.lower() == label.lower():
            try:
                parm.set(i)
            except (TypeError, hou.OperationFailed):
                parm.set(parm.menuItems()[i])
            return
    raise SetupError(f"{node.path()}: no Primitive Type '{label}'; items: {labels}")


def primitive_sop(tag, sop_type, menu_item, parms, pack):
    """A SOP object holding one primitive at y 2 (packed with Assemble when `pack`)."""
    geo = new_geo(tag)
    src = create(geo, sop_type)
    if menu_item is not None:
        set_type_exactly(src, menu_item)
    for names, value in parms.items():
        set_parm(src, list(names), value)
    if pack:
        asm = create(geo, "assemble")
        asm.setInput(0, src)
        set_parm(asm, ["pack_geo", "packgeo", "pack"], 1)
        src = asm
    xf = create(geo, "xform")
    xf.setInput(0, src)
    set_parm(xf, ["t"], (0.0, 2.0, 0.0))
    display(xf)
    return xf.path()


FEEDBACK_ATTRS = ("force", "torque", "distance", "angle")
G = 9.80665


def feedback_run(tag, kind, conrel_type, line_attrs, frames, hang=None, pieces=None, anchors=None, packed_parms=None,
                 conrel_parms=None):
    """A hanging pair (hanging_pair) played for `frames`: {frame: {force, torque, distance, angle}} read from the
    constraint line's feedback attributes (None where the solver wrote none)."""
    dop, _names = hanging_pair(f"{tag}_{kind}", None, line_attrs=line_attrs, conrels=[(conrel_type, dict(conrel_parms or {}))],
                               solver_kind=kind, pieces=pieces, anchors=anchors, keep_velocity=True,
                               packed_parms=packed_parms, kind=PORTED)

    def sample(sim, f):
        geo = find_network_geometry(sim)
        if geo is None or not geo.prims():
            return None
        prim = geo.prims()[0]
        return {a: (prim.attribValue(a) if geo.findPrimAttrib(a) is not None else None) for a in FEEDBACK_ATTRS}

    return step(dop, frames, sample)


def offset_bar(name):
    """One packed bar (2 x 1 x 1) whose point is at the origin and whose shape is centred 1 m along x:
     Returns (sop path, piece name)."""
    geo = new_geo(name)
    box = create(geo, "box", "bar")
    set_parm(box, ["size"], (2.0, 1.0, 1.0))
    set_parm(box, ["t"], (1.0, 0.0, 0.0))
    pack = create(geo, "pack", "pack")
    pack.setInput(0, box)
    set_parm(pack, ["pivot"], 0)  # origin: the point is not the shape's centre
    wr = create(geo, "attribwrangle", "attributes")
    wr.setInput(0, pack)
    set_parm(wr, ["class"], 2)  # points: name and active are point attributes
    set_parm(wr, ["snippet"], "s@name = \"bar\"; i@active = 1;")
    display(wr)
    return wr.path(), "bar"
