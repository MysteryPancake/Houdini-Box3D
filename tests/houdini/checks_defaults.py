"""Box3D Data's settings, which are the Solver SOP's Properties tab (the same parameters), as the defaults for pieces
that carry no attribute for them: shape, damping, sleep, continuous collision and centre of mass. A piece with the
attribute keeps its own."""

import math

import hou
from b3dtest import Result, close, create, packed_positions, point_attributes, step
from checks_bullet_common import offset_bar
from checks_contact import SHAPES
from checks_sop_common import GEOREP_VALUES, plain_scene, shape_import, solver_net


def test_defaults_shape():
    """Box3D Data's Default Shape, Auto Fit, Box Size, Radius, Length, Offset and Rotation (Solver SOP's Properties /
    Shape) shape pieces with no `bullet_georep` or size attributes: each of `shape_types`' shapes, set by these parameters
    alone on a plain box, rests on the ground at the same height (box, sphere and capsule fitted, then sized by hand, the
    capsule standing with a straight part of 1.5 and lying down). Offset moves the shape in the body: a 0.5 x 0.25 x 0.5 box
    offset 0.3 up has its bottom 0.05 over the body's point, so the point rests 0.05 below the ground's top."""
    # A Length (or Radius, Box Size) left at its default stands for "not set" (the piece's own size), so the capsules take
    # a straight part of 1.5 where the shape_types table has the default 1: they stand 0.25 higher.
    cases = [(label, size, GEOREP_VALUES.index(rep), fit, prim_s, radius, 1.5 if rep == "capsule" and not fit else length,
              prim_r, (0.0, 0.0, 0.0), rest + 0.25 if rep == "capsule" and not fit and not prim_r[2] else rest)
             for label, size, rep, fit, prim_s, radius, length, prim_r, rest in SHAPES]
    cases.append(("box, bullet_primS 0.5 0.25 0.5 offset 0.3 up", (1, 1, 1), 0, 0, (0.5, 0.25, 0.5), 1.0, 1.0,
                  (0, 0, 0), (0.0, 0.3, 0.0), -0.05))
    results = []
    for i, (label, size, shape, fit, prim_s, radius, length, prim_r, offset, rest) in enumerate(cases):
        label = label.replace("length 1", "length 1.5")
        data = {"defaultshape": shape, "autofit": fit, "bullet_primS": prim_s, "bullet_radius": radius,
                "bullet_length": length, "bullet_primR": tuple(float(a) for a in prim_r), "bullet_primT": offset,
                "bounce": 0.0}
        net, names = plain_scene(f"defaults_shape_{i}", [{"size": size, "center": (0, 1.5, 0), "attrs": {"active": 1}}],
                                 ground={"bounce": 0.0}, data=data)
        y = step(net, 72, lambda sim, f: packed_positions(sim, "pieces")[names[0]][1])[72]
        results.append(Result("defaults_shape", Result.PASS if close(y, rest, 0.02) else Result.FAIL,
                              f"{label}: rests at y={y:.3f} (expected {rest:.3f})"))
    return results


def test_defaults_hull_per_connected():
    """Create Convex Hull per Set of Connected Primitives (Solver SOP's Properties / Shape, `hullperconnected`) for a
    piece of two separate boxes with Default Shape Convex Hull: on, one hull for each box (12 faces in Export Collision
    Shapes), off, one hull around both (6 faces)."""
    results = []
    for tag, per_connected, want in (("on", 1, 12), ("off", 0, 6)):
        geo = hou.node("/obj").createNode("geo", f"b3dtest_defaults_hull_{tag}_pieces")
        for child in geo.children():
            child.destroy()
        boxes = []
        for i, x in enumerate((-2.0, 2.0)):
            box = create(geo, "box", f"box{i}")
            box.parmTuple("t").set((x, 0, 0))
            boxes.append(box)
        merge = create(geo, "merge", "both")
        for i, box in enumerate(boxes):
            merge.setInput(i, box)
        pack = create(geo, "pack", "pack")
        pack.setInput(0, merge)
        wr = create(geo, "attribwrangle", "attributes")
        wr.setInput(0, pack)
        wr.parm("class").set(2)
        wr.parm("snippet").set('s@name = "pair";\ni@active = 1;')
        wr.setDisplayFlag(True)
        wr.setRenderFlag(True)
        net = solver_net(f"defaults_hull_{tag}", wr.path(), gravity=(0, 0, 0),
                         data={"defaultshape": 2, "autofit": 0, "hullperconnected": per_connected}, kind="sop")
        imp = shape_import(f"defaults_hull_{tag}_read", net)
        for f in (1, 2, 3):
            hou.setFrame(f)
            net.simulation()
        faces = len(imp.geometry().prims())
        results.append(Result("defaults_hull_per_connected", Result.PASS if faces == want else Result.FAIL,
                              f"two separate boxes, Hull per Connected {per_connected}: {faces} faces in Export "
                              f"Collision Shapes (expected {want})"))
    return results


def free_speed(tag, data, v=(5.0, 0.0, 0.0), w=(0.0, 0.0, 0.0), frames=24):
    """(v, w) of a box with `v` m/s and `w` rad/s and no gravity after `frames` frames; data: Box3D Data's settings."""
    attrs = {"active": 1, "v": v, "w": w}
    net, names = plain_scene(tag, [{"size": (1, 1, 1), "center": (0, 10, 0), "attrs": attrs}], gravity=(0, 0, 0),
                             data=data)
    got = step(net, frames, lambda sim, f: point_attributes(sim, "pieces", names[0], ["v", "w"]))[frames]
    return math.sqrt(sum(c * c for c in got["v"])), math.sqrt(sum(c * c for c in got["w"]))


def test_defaults_damping():
    """Box3D Data's Linear Damping and Angular Damping (Solver SOP's Properties / Material) slow a piece with none of its
    own: a 1 m box moving at 5 m/s and spinning at 3 rad/s with no gravity keeps both with no damping, and after 1 s
    with damping 2 has about exp(-2) = 0.14 of each (within 0.10 to 0.20)."""
    results = []
    for label, index, speed in (("Linear Damping", 0, 5.0), ("Angular Damping", 1, 3.0)):
        spin = (0.0, 3.0, 0.0) if index else (0.0, 0.0, 0.0)
        move = (0.0, 0.0, 0.0) if index else (5.0, 0.0, 0.0)
        damped = free_speed(f"defaults_damping_{index}", {"lineardamping" if index == 0 else "angulardamping": 2.0},
                            v=move, w=spin)
        kept = free_speed(f"defaults_damping_none_{index}", {}, v=move, w=spin)[index]
        got = damped[index]
        ratio = got / kept if kept else None
        ok = close(kept, speed, 0.05) and ratio is not None and 0.10 <= ratio <= 0.20
        results.append(Result("defaults_damping", Result.PASS if ok else Result.FAIL,
                              f"{label} 2: {got:.3f} after 1 s against {kept:.3f} with none, a ratio of "
                              f"{ratio and round(ratio, 3)} (expected {speed:g} without damping and 0.10 to 0.20)"))
    return results


def test_defaults_sleep():
    """Box3D Data's Start Asleep and Sleep Threshold (Solver SOP's Properties / Sleep) for pieces with no `awake` or
    `sleepthreshold`: with Start Asleep a box in the air stays put for a second (without it falls more than 3 m), and a
    box drifting at 0.3 m/s with no gravity is awake after 3 s at the default threshold but asleep with Sleep Threshold 1."""
    results = []
    heights = {}
    for asleep in (0, 1):
        net, names = plain_scene(f"defaults_asleep_{asleep}",
                                 [{"size": (1, 1, 1), "center": (0, 10, 0), "attrs": {"active": 1}}],
                                 data={"startasleep": asleep})
        heights[asleep] = step(net, 24, lambda sim, f: packed_positions(sim, "pieces")[names[0]][1])[24]
    ok = close(heights[1], 10.0, 0.01) and heights[0] < 6.5
    results.append(Result("defaults_sleep", Result.PASS if ok else Result.FAIL,
                          f"height after 1 s: {heights[0]:.3f} with Start Asleep off (expected below 6.5), "
                          f"{heights[1]:.3f} on (expected 10)"))
    awake = {}
    for threshold in (0.05, 1.0):
        net, names = plain_scene(f"defaults_sleepthreshold_{int(threshold * 100)}",
                                 [{"size": (1, 1, 1), "center": (0, 10, 0), "attrs": {"active": 1, "awake": 1, "v": (0.3, 0.0, 0.0)}}],
                                 gravity=(0, 0, 0), data={"sleepthreshold": threshold})
        awake[threshold] = step(net, 72, lambda sim, f: point_attributes(sim, "pieces", names[0], ["awake"])["awake"])[72]
    ok = awake[0.05] == 1 and awake[1.0] == 0
    results.append(Result("defaults_sleep", Result.PASS if ok else Result.FAIL,
                          f"awake after 3 s at 0.3 m/s: {awake[0.05]} with Sleep Threshold 0.05 (expected 1), "
                          f"{awake[1.0]} with 1 (expected 0)"))
    return results


def ccd_defaults_run(tag, data, frames=6):
    """(projectile x, wall x, the projectile's `fastobject`) after `frames` frames of a 0.2 m box fired at 200 m/s at a
    0.05 m thick static wall with no gravity, the solver's Continuous Collision on and the Box3D Data settings `data`."""
    pieces = [{"size": (0.05, 4, 4), "center": (0, 0, 0), "attrs": {"active": 0}},
              {"size": (0.2, 0.2, 0.2), "center": (-3, 0, 0), "attrs": {"active": 1, "v": (200.0, 0.0, 0.0)}}]
    net, names = plain_scene(tag, pieces, gravity=(0, 0, 0), parms={"enablecontinuous": 1}, data=data)

    def sample(sim, f):
        return packed_positions(sim, "pieces"), point_attributes(sim, "pieces", names[1], ["fastobject"])["fastobject"]

    pos, fast = step(net, frames, sample)[frames]
    return pos[names[1]][0], pos[names[0]][0], fast


def test_defaults_ccd():
    """Box3D Data's CCD Threshold and Fast Object (Solver SOP's Properties / CCD & Contacts) for a piece with neither
    attribute. With the solver's Continuous Collision on, a box fired at 200 m/s at a thin static wall is stopped by it
    at the default CCD Threshold but goes through with the threshold at 1000, a motion that never reaches it. Fast
    Object reaches the pieces as the default (the solver sees `fastobject` 1 with it on and none with it off); what it
    changes, passing a moving body, is not tested with it, since the one setting also makes the wall fast."""
    results = []
    px, wx, _ = ccd_defaults_run("defaults_ccd_default", {})
    results.append(Result("defaults_ccd", Result.PASS if px < wx else Result.FAIL,
                          f"static wall, default CCD Threshold: box x {px:.2f}, wall x {wx:.2f} (expected the box behind it)"))
    px, wx, _ = ccd_defaults_run("defaults_ccd_threshold", {"ccdthreshold": 1000.0})
    results.append(Result("defaults_ccd", Result.PASS if px > wx else Result.FAIL,
                          f"static wall, CCD Threshold 1000: box x {px:.2f}, wall x {wx:.2f} (expected the box past it)"))
    seen = {on: ccd_defaults_run(f"defaults_ccd_fast_{on}", {"fastobject": on})[2] for on in (1, 0)}
    results.append(Result("defaults_ccd", Result.PASS if seen[1] == 1 and not seen[0] else Result.FAIL,
                          f"fastobject on the simulated box: {seen[1]} with Fast Object on, {seen[0]} with it off "
                          "(expected 1, and 0 or none)"))
    return results


def test_defaults_contact_recycling():
    """Box3D Data's Contact Recycling (Solver SOP's Properties / CCD & Contacts) reaches the pieces with no
    `contactrecycling` of their own: the simulated pieces carry 0 with it off (with it on, the default, none is written),
    and a piece with its own keeps it."""
    results = []
    for label, data, attrs, want in (("on", {"contactrecycling": 1}, {}, None), ("off", {"contactrecycling": 0}, {}, 0),
                                     ("off, piece's own 1", {"contactrecycling": 0}, {"contactrecycling": 1}, 1)):
        net, names = plain_scene(f"defaults_recycling_{len(results)}", [
            {"size": (1, 1, 1), "center": (0, 1, 0), "attrs": dict({"active": 1}, **attrs)}], data=data)
        got = step(net, 3, lambda sim, f: point_attributes(sim, "pieces", names[0], ["contactrecycling"])
                   ["contactrecycling"])[3]
        results.append(Result("defaults_contact_recycling", Result.PASS if got == want else Result.FAIL,
                              f"Contact Recycling {label}: the piece's contactrecycling {got} (expected {want})"))
    return results


def test_defaults_computecom():
    """Box3D Data's Compute Center of Mass (Solver SOP's Properties / Body) for a piece with no `computecom`: a bar whose
    shape is 1 m from its point, spun at 3 rad/s with no gravity, swings round its centre of mass when on (its transform
    reaches about 2 m from the origin) and about its point when off (it stays put)."""
    results = []
    for com in (1, 0):
        path, _ = offset_bar(f"defaults_com_{com}_pieces")
        wr = hou.node(path)
        wr.parm("snippet").set(wr.parm("snippet").eval() + " v@w = set(0, radians(171.887), 0);")
        net = solver_net(f"defaults_com_{com}", path, gravity=(0, 0, 0), data={"computecom": com})

        def where(sim, f):
            prim = sim.findObject("pieces").geometry().prims()[0]
            return hou.Vector3(prim.intrinsicValue("packedfulltransform")[12:15])

        reach = max(p.length() for p in step(net, 48, where).values())
        ok = reach > 1.5 if com else reach < 0.02
        results.append(Result("defaults_computecom", Result.PASS if ok else Result.FAIL,
                              f"Compute Center of Mass {com}: the bar's transform reaches {reach:.3f} m from the origin "
                              f"(expected {'about 2' if com else 'about 0'})"))
    return results


TESTS = {
    "defaults_shape": test_defaults_shape,
    "defaults_hull_per_connected": test_defaults_hull_per_connected,
    "defaults_damping": test_defaults_damping,
    "defaults_sleep": test_defaults_sleep,
    "defaults_ccd": test_defaults_ccd,
    "defaults_contact_recycling": test_defaults_contact_recycling,
    "defaults_computecom": test_defaults_computecom,
}
