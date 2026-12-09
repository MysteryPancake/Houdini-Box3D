"""SideFX Glue and Hard in Box3D, compared with Bullet where it has the same: impacts, breaking, Glue as One Body,
Glue Inertial Load."""

import itertools

import hou
from b3dtest import (
    box3d_solver,
    GROUND,
    close,
    constraint_lines,
    create,
    keep_scene,
    display,
    find_network_geometry,
    finish,
    new_dopnet,
    new_geo,
    packed_boxes,
    packed_object,
    packed_positions,
    Result,
    set_parm,
    SetupError,
    solver_for,
    step,
    threshold,
)
from checks_constraints import broken_count, hanging_pair, sidefx_compare
from checks_sop_common import PORTED, set_solver, sop_glue


# ---------------------------------------------------------------------------
# SideFX Glue, Hard without constraint_type, Cone Twist: compared with Bullet
# ---------------------------------------------------------------------------


def test_sidefx_glue():
    """SideFX Glue holding a hanging piece, at several Strengths (1 to 1e7): its weight is no hit, so
    it holds at every strength, in Box3D and in Bullet (Glue breaks on the impulse of collisions
    only: see glue_impact)."""
    rows = []
    held = True
    for strength in (1.0, 100.0, 1e4, 1e7):
        out = {}
        for kind in ("box3d", "bullet"):
            tag = f"glue_{kind}_{int(strength)}"
            dop, names = hanging_pair(tag, None, conrels=[("glueconrel", {"strength": strength})], solver_kind=kind,
                                      kind=PORTED)
            y = step(dop, 24, lambda sim, f: packed_positions(sim, "pieces"))[24][names[1]][1]
            out[kind] = "held" if y > 1.9 else "broke"
        rows.append(f"strength {strength:g}: Box3D {out['box3d']}, Bullet {out['bullet']}")
        held = held and out["box3d"] == "held" and out["bullet"] == "held"
    return [Result("sidefx_glue", Result.PASS if held else Result.FAIL, "; ".join(rows) + " (expected held)")]


def glue_pair_run(kind, strength, height=3.0):
    """Two glued boxes dropped from `height` onto the ground: the landing is a hit. Returns the
    number of broken constraint lines on frame 48 (None when the solver reports no `broken` group)
    and whether the pair is still 1 apart."""
    pieces = [{"size": (1, 1, 1), "center": (0, height, 0), "attrs": {"active": 1}},
              {"size": (1, 1, 1), "center": (1, height, 0), "attrs": {"active": 1}},
              dict(GROUND, attrs={"active": 0})]
    tag = f"glue_impact_{kind}_{int(strength)}_{int(height * 10)}"
    dop, names = hanging_pair(tag, None, conrels=[("glueconrel", {"strength": strength})], solver_kind=kind,
                              pieces=pieces, anchors=((0, height, 0), (1, height, 0)), kind=PORTED)
    track = step(dop, 48, lambda sim, f: (packed_positions(sim, "pieces"), broken_count(sim) if f == 48 else None))
    pos, broke = track[48]
    apart = (pos[names[0]] - pos[names[1]]).length()
    return broke, apart


def test_glue_impact():
    """SideFX Glue breaks on the impulse of the hits it takes: two glued boxes dropped onto the ground
    (the landing is the hit) break at Strength 1 and hold at Strength 1e7, in Box3D (the weld is
    broken by the wrapper from the contact impulses, with the half-life and propagation). Bullet's
    outcome is reported beside it."""
    got = {}
    for strength in (1.0, 1e7):
        got[strength] = {kind: glue_pair_run(kind, strength) for kind in ("box3d", "bullet")}
    low, high = got[1.0]["box3d"][0], got[1e7]["box3d"][0]
    ok = low is not None and low >= 1 and high == 0
    rows = [f"Strength {st:g}: Box3D broken {r['box3d'][0]}, Bullet broken {r['bullet'][0]}"
            for st, r in got.items()]
    return [Result("glue_impact", Result.PASS if ok else Result.FAIL,
                   "; ".join(rows) + " (expected Box3D: broken at 1, none at 1e7)")]


def glue_strength_run(kind, node_strength, attribute):
    """glue_pair_run with a `strength` primitive attribute on the Glue line: broken lines on frame 48."""
    height = 3.0
    pieces = [{"size": (1, 1, 1), "center": (0, height, 0), "attrs": {"active": 1}},
              {"size": (1, 1, 1), "center": (1, height, 0), "attrs": {"active": 1}},
              dict(GROUND, attrs={"active": 0})]

    def add_strength(network):
        wr = hou.node(network).parent().createNode("attribwrangle", "line_strength")
        wr.setInput(0, hou.node(network))
        set_parm(wr, ["class"], 1)
        set_parm(wr, ["snippet"], f"f@strength = {attribute!r};")
        display(wr)
        return wr.path()

    tag = f"glue_strength_{kind}_{next(_GLUE_RUNS)}"
    dop, names = hanging_pair(tag, None, conrels=[("glueconrel", {"strength": node_strength})], solver_kind=kind,
                              pieces=pieces, anchors=((0, height, 0), (1, height, 0)), network_edit=add_strength,
                              kind=PORTED, on_solver=True)
    return step(dop, 48, lambda sim, f: broken_count(sim) if f == 48 else None)[48]


def test_glue_strength_attribute():
    """A Glue line's `strength` attribute against the node's Strength, as Bullet's getStrength: a negative node
    Strength takes the attribute as it is (-1 with 1 breaks a landing pair, as Strength 1 does), a negative
    attribute never breaks (even over a Strength of 1), and two negatives never break (not the positive product).
    Box3D must match the expectation; Bullet's outcome is reported beside it."""
    cases = (("node -1, attribute 1", -1.0, 1.0, True),
             ("node 1e7, attribute -1", 1e7, -1.0, False),
             ("node -1, attribute -1", -1.0, -1.0, False))
    rows, ok = [], True
    for label, node, attribute, breaks in cases:
        b3d = glue_strength_run("box3d", node, attribute)
        bullet = glue_strength_run("bullet", node, attribute)
        good = b3d is not None and (b3d >= 1) == breaks
        ok = ok and good
        rows.append(f"{label}: Box3D broken {b3d}, Bullet broken {bullet} (expected {'broken' if breaks else 'none'})")
    return [Result("glue_strength_attribute", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def test_glue_compound_break():
    """A row of 4 glued boxes (run as one body) dropped onto the ground with a Strength of 1: every bond
    breaks on the landing, and with a Strength of 1e7 none does."""
    weak = glue_row_run("box3d", 1.0, 48, n=4, height=3.0, kind=PORTED)[0]
    strong = glue_row_run("box3d", 1e7, 48, n=4, height=3.0, kind=PORTED)[0]
    ok = weak is not None and weak >= 3 and strong == 0
    return [Result("glue_compound_break", Result.PASS if ok else Result.FAIL,
                   f"broken at Strength 1: {weak}, at 1e7: {strong} (expected 3 and 0)")]


def test_glue_global_iterations():
    """A Glue's Propagation Iterations below 0 is the network's propagate_iteration detail attribute: a box dropped on
    the end of a row of 6 glued boxes (resting on the ground) breaks a different number of bonds with -1 and
    propagate_iteration 6 than with 1 round at some Strength (spreading the impulse further both reaches more bonds and
    dilutes it); -1 with the attribute 6 matches an explicit 6 at every Strength; -1 with no attribute is one round."""
    scene = dict(n=6, drop=4.0, kind=PORTED)
    rows = []
    differs = False
    same = True
    one_round = True
    for strength in (3e3, 5e3, 6e3, 8e3, 1e4, 1.5e4, 2.5e4):  # the break estimate set where the counts change
        one = glue_row_run("box3d", strength, 72, iterations=1, **scene)[0]
        global_six = glue_row_run("box3d", strength, 72, iterations=-1, global_iterations=6, **scene)[0]
        six = glue_row_run("box3d", strength, 72, iterations=6, **scene)[0]
        none = glue_row_run("box3d", strength, 72, iterations=-1, **scene)[0]
        differs = differs or global_six != one
        same = same and global_six == six
        one_round = one_round and none == one
        rows.append(f"Strength {strength:g}: 1 round {one}, -1 with attribute 6: {global_six}, 6: {six}, -1 alone: {none}")
    ok = differs and same and one_round
    return [Result("glue_global_iterations", Result.PASS if ok else Result.FAIL,
                   "; ".join(rows) + f" (expected a different count at some Strength: {differs}, -1 with 6 = 6: {same}, "
                   f"-1 alone = 1 round: {one_round})")]


def test_glue_compound_vs_welds():
    """Glue as One Body against the same scene on weld joints (the switch off): a row of 4 glued boxes landing from 3
    at a Strength that never breaks it stays one row on the ground (spacing 1, resting at y 0.5) in both, and the
    Strength at which it stops breaking agrees within a factor of 1.5 (Glue's break estimate, which the landing
    is judged on, is the same for both)."""
    rows, ok = [], True
    for compound in (True, False):
        dop = glue_row_scene(f"glue_vs_welds_{int(compound)}", "box3d", 1e12, n=4, height=3.0, compound=compound,
                             kind=PORTED)
        pos = step(dop, 72, lambda sim, f: packed_positions(sim, "pieces"))[72]
        row = [pos[k] for k in sorted(pos) if abs(pos[k][1] - 0.5) < 1.0 and pos[k][1] > 0]
        spacing = max(abs((row[i + 1] - row[i]).length() - 1.0) for i in range(len(row) - 1)) if len(row) > 1 else 9.0
        low = max(abs(p[1] - 0.5) for p in row) if row else 9.0
        good = len(row) == 4 and spacing < 0.05 and low < 0.02
        ok = ok and good
        rows.append(f"{'one body' if compound else 'welds'}: {len(row)} pieces, spacing off by {spacing:.3f}, "
                    f"height off by {low:.3f} (expected 4, under 0.05, under 0.02)")
    strength = {c: glue_row_threshold("box3d", 48, n=4, height=3.0, compound=c, kind=PORTED)
                for c in (True, False)}
    if None in strength.values():
        ok = False
        rows.append(f"no breaking threshold found: {strength}")
    else:
        ratio = strength[True] / strength[False]
        ok = ok and 1 / 1.5 <= ratio <= 1.5
        rows.append(f"Strength at which it stops breaking {strength[True]:.0f} as one body, {strength[False]:.0f} on welds "
                    f"(ratio {ratio:.2f}, expected 0.67 to 1.5)")
    return [Result("glue_compound_vs_welds", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def test_glue_group_contacts():
    """Weight on a piece of the same glue group is no hit. A box rests on two fixed supports, bonded to the first, and the
    supports are bonded to each other (all one group), at a Strength of 100 that any hit would break: it presses on the
    second support, which it is not bonded to, and nothing breaks and it stays put (a contact with a piece of its own
    group counted as a hit before, so a building of glued pieces broke up under its own weight in weld mode)."""
    tag = "glue_group_contacts"
    pieces = [{"size": (1, 1, 1), "center": (0, 0.5, 0), "attrs": {"active": 0}},
              {"size": (1, 1, 1), "center": (1, 0.5, 0), "attrs": {"active": 0}},
              {"size": (2, 1, 1), "center": (0.5, 1.5, 0), "attrs": {"active": 1}}]
    bonds = [(2, (0.0, 1.0, 0), 0, (0.0, 1.0, 0)), (0, (0.5, 0.5, 0), 1, (0.5, 0.5, 0))]
    if PORTED == "sop":
        dop, names = sop_glue(tag, pieces, bonds, 100.0)
    else:
        dop = new_dopnet(tag)
        path, names = packed_boxes(tag + "_pieces", pieces)
        obj = packed_object(dop, "pieces", path)
        glue = create(dop, "glueconrel", "glue")
        set_parm(glue, ["strength"], 100.0)
        lines = [(names[a], pa, names[b], pb, "Glue") for a, pa, b, pb in bonds]
        net = create(dop, "constraintnetwork", "constraint_network")
        net.setInput(0, obj)
        set_parm(net, ["soppath", "constraintsoppath", "geosoppath"], constraint_lines(tag + "_network", lines))
        net.setInput(1, glue)
        finish(dop, solver_for("box3d", dop, net))
    track = step(dop, 48, lambda sim, f: (packed_positions(sim, "pieces"), broken_count(sim)))
    pos, broken = track[48]
    y = pos[names[2]][1]
    ok = broken == 0 and abs(y - 1.5) < 0.05
    return [Result("glue_group_contacts", Result.PASS if ok else Result.FAIL,
                   f"{broken} bonds broken and the box at y {y:.2f} on frame 48 (expected 0 and 1.5)")]


def test_glue_compound_sleep():
    """Glued pieces run as one body sleep and wake as the pieces do with the switch off. A row of 3 boxes with an
    `awake` attribute, a box dropped on the first: with a Strength that never breaks them, the `awake` values over the
    first 72 frames are the same with the switch on and off, give or take 6 frames (asleep before the box lands, awake on
    landing, asleep again once settled). With a
    Strength of 1000 that breaks the bonds, all 3 are asleep before the landing, the first is awake after it and all
    are asleep again by frame 160 in both (the pieces of a dissolved or split compound can sleep again)."""
    def awake_track(compound, strength, frames):
        dop = glue_row_scene(f"glue_sleep_{int(compound)}_{int(strength)}", "box3d", strength, n=3, drop=4.0,
                             compound=compound, awake=True, kind=PORTED)

        def sample(sim, f):
            geo = sim.findObject("pieces").geometry()
            return tuple(pt.attribValue("awake") for pt in list(geo.points())[:3])

        return step(dop, frames, sample)

    rows, ok = [], True
    held = {c: awake_track(c, 1e12, 72) for c in (True, False)}
    # One rigid body settles a few frames sooner than glued pieces, which wobble first, so the final sleep comes a
    # few frames apart: a frame only differs when the other run has no such value within 6 frames.
    differ = [f for f in range(1, 73)
              if not any(held[False].get(g) == held[True][f] for g in range(f - 6, f + 7))]
    cycles = any(held[True][f] == (0, 0, 0) for f in range(1, 73)) and held[True][26] == (1, 1, 1)
    ok = ok and not differ and cycles
    rows.append(f"no break: frames where on and off differ {differ}, asleep then awake on landing: {cycles}")
    for compound in (True, False):
        t = awake_track(compound, 1e3, 160)
        good = t[22] == (0, 0, 0) and t[26][0] == 1 and t[160] == (0, 0, 0)
        ok = ok and good
        rows.append(f"bonds break, switch {'on' if compound else 'off'}: frame 22 {t[22]}, 26 {t[26]}, 160 {t[160]} "
                    f"(expected all 0, the hit piece 1, all 0)")
    return [Result("glue_compound_sleep", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def test_glue_compound_load():
    """Glue Inertial Load: a column of 6 glued boxes (run as one body) landing on its end breaks its bottom bond on
    a hard hit, but with the load on, the bonds up the column break too, as the whole body is slowed: at some
    Strength more bonds break with Glue Inertial Load 1 than with 0, and a load of 0 matches the default."""
    scene = dict(n=6, height=3.0, column=True, kind=PORTED)
    rows = []
    more = False
    same = True
    for strength in (1e2, 1e3, 3e3, 1e4, 3e4, 1e5):
        default = glue_row_run("box3d", strength, 48, **scene)[0]
        off = glue_row_run("box3d", strength, 48, load=0.0, **scene)[0]
        on = glue_row_run("box3d", strength, 48, load=1.0, **scene)[0]
        more = more or (on or 0) > (off or 0)
        same = same and default == off
        rows.append(f"Strength {strength:g}: default {default}, load 0: {off}, load 1: {on}")
    ok = more and same
    return [Result("glue_compound_load", Result.PASS if ok else Result.FAIL,
                   "; ".join(rows) + f" (expected more broken with load 1 at some Strength: {more}, "
                   f"load 0 = default: {same})")]


def glue_threshold(kind, height, lo=500.0, hi=1e7, rounds=7):
    """The Strength at which a glued pair dropped from `height` stops breaking on landing, found by
    bisection in log space between `lo` (must break) and `hi` (must hold). None if `lo` already
    holds or `hi` still breaks."""
    def breaks(strength):
        broke = glue_pair_run(kind, strength, height)[0]
        return broke is not None and broke >= 1

    return threshold(breaks, lo, hi, rounds)


def test_glue_impact_scale():
    """Whether Box3D's contact impulse is on Bullet's scale: the Strength at which a glued pair stops
    breaking when it lands, found by bisection (500 to 1e7), from two drop heights (3 and 6). They
    agree when the two solvers' thresholds are within a factor of 4 at both heights. The message
    gives the thresholds and their ratios: the same ratio at both heights is a constant factor
    between the impulses; a ratio that changes with the height is a different dependence on speed."""
    found = {height: {kind: glue_threshold(kind, height) for kind in ("box3d", "bullet")}
             for height in (3.0, 6.0)}
    rows = []
    ok = True
    for height, t in found.items():
        if t["box3d"] is None or t["bullet"] is None:
            ok = False
            rows.append(f"height {height:g}: Box3D {t['box3d']}, Bullet {t['bullet']} (no threshold in 500..1e7)")
            continue
        ratio = t["bullet"] / t["box3d"]
        ok = ok and 0.25 <= ratio <= 4.0
        rows.append(f"height {height:g}: Box3D holds from {t['box3d']:.0f}, Bullet from {t['bullet']:.0f} "
                    f"(Bullet / Box3D {ratio:.2f})")
    return [Result("glue_impact_scale", Result.PASS if ok else Result.FAIL,
                   "; ".join(rows) + " (expected a ratio within 0.25 to 4)")]


def glue_impact_series(kind, height, frames=36):
    """The Glue's `impact` attribute on every frame for a glued pair dropped from `height` with a Strength
    that never breaks it: {frame: impact}, or None for a frame with no such attribute."""
    pieces = [{"size": (1, 1, 1), "center": (0, height, 0), "attrs": {"active": 1}},
              {"size": (1, 1, 1), "center": (1, height, 0), "attrs": {"active": 1}},
              dict(GROUND, attrs={"active": 0})]
    dop, names = hanging_pair(f"glue_trace_{kind}_{int(height * 10)}", None,
                              conrels=[("glueconrel", {"strength": 1e12})], solver_kind=kind, pieces=pieces,
                              anchors=((0, height, 0), (1, height, 0)), kind=PORTED)

    def impact(sim, f):
        geo = find_network_geometry(sim)
        prims = list(geo.prims()) if geo is not None else []
        if not prims or geo.findPrimAttrib("impact") is None:
            return None
        return prims[0].attribValue("impact")

    return step(dop, frames, impact)


def test_glue_impact_trace():
    """The Glue `impact` attribute over time in Box3D and in Bullet for the same landing (the solver writes
    the bond's accumulated impulse there): its peak, the frame of the peak, and the values around it.
    They agree when the peaks are within a factor of 4. The series shows whether a difference is a scale
    (the same shape) or in how the impulse builds and decays."""
    rows, ok = [], True
    for height in (3.0, 6.0):
        series = {kind: glue_impact_series(kind, height) for kind in ("box3d", "bullet")}
        peaks = {}
        for kind, values in series.items():
            numeric = {f: v for f, v in values.items() if v is not None}
            if not numeric:
                rows.append(f"height {height:g}: {kind} wrote no impact attribute")
                ok = False
                continue
            frame = max(numeric, key=numeric.get)
            peaks[kind] = numeric[frame]
            around = ", ".join(f"{f}:{numeric.get(f, 0.0):.0f}" for f in range(max(1, frame - 2), frame + 5))
            rows.append(f"height {height:g} {kind}: peak {numeric[frame]:.0f} on frame {frame} (frames {around})")
        if len(peaks) == 2:
            ratio = peaks["bullet"] / peaks["box3d"] if peaks["box3d"] else float("inf")
            ok = ok and 0.25 <= ratio <= 4.0
            rows.append(f"height {height:g}: Bullet / Box3D peak {ratio:.2f}")
    return [Result("glue_impact_trace", Result.PASS if ok else Result.FAIL,
                   "; ".join(rows) + " (expected the peaks within a factor of 4)")]


def fracture_glue_left(kind, strength, frames=24, sep=0.15, tag="frac", lift=0.0, **solver_parms):
    """Glue bonds left on the last frame of a fractured cube dropped on a ground plane: a Box rotated 45
    degrees on x and lifted 3 (plus `lift`), Points from Volume (Jitter Scale 1, Particle Separation `sep`), Voronoi Fracture
    (the cube first, the points second) and the solver SOP with the fracture's two outputs (pieces and its own
    constraints, named Glue) as its inputs, ground plane on. `kind`: "box3d" (Solver SOP, solver_parms are its parameters) or
    "bullet" (RBD Bullet Solver SOP). The Glue Strength (a `strength` primitive attribute on the constraints) is `strength`. Returns (bonds left, bonds at the start)."""
    from checks_sop_common import play
    geo = new_geo(tag)
    try:
        box = create(geo, "box", "box")
        xf = create(geo, "xform", "xf")
        xf.setInput(0, box)
        set_parm(xf, ["rx"], 45)
        set_parm(xf, ["ty"], 3 + lift)
        pfv = create(geo, "pointsfromvolume", "pfv")
        pfv.setInput(0, xf)
        set_parm(pfv, ["jitterscale"], 1.0)
        set_parm(pfv, ["particlesep"], sep)
        fracture = create(geo, "voronoifracture", "fracture")
        fracture.setInput(0, xf)
        fracture.setInput(1, pfv)
        sop = create(geo, "box3d_solver" if kind == "box3d" else "rbdbulletsolver", "solver")
        sop.setInput(0, fracture, 0)
        # Voronoi's constraints have no constraint_name: the Bullet solver refuses them and ours ignores them, so
        # both get the same one-line name.
        glue = create(geo, "attribwrangle", "glue_name")
        glue.setInput(0, fracture, 1)
        set_parm(glue, ["class"], "primitive")
        set_parm(glue, ["snippet"], 's@constraint_name = "Glue"; f@strength = %r;' % float(strength))
        sop.setInput(1, glue)
        display(sop)
        set_parm(sop, ["useground"], 1)
        for parm, value in solver_parms.items():
            set_parm(sop, [parm], value)
        counts = play(sop, frames, lambda s, f: len(s.geometry(1).prims()) if f in (1, frames) else None)
    finally:
        keep_scene()
        geo.destroy()
    return counts[frames], counts[1]


def equivalent_strength(target, grid):
    """The strength at which a curve [(strength, bonds left)] (left rising with strength) reaches `target`
    bonds, interpolated in log space: None if the curve never gets there."""
    if grid and target <= grid[0][1]:
        return grid[0][0]
    for (s0, l0), (s1, l1) in zip(grid, grid[1:]):
        if l0 <= target <= l1:
            if l1 == l0:
                return s0
            t = (target - l0) / (l1 - l0)
            return s0 * (s1 / s0) ** t
    return None


# Drop heights added to fracture_glue_left's for test_glue_fracture_vs_bullet. The shattering is chaotic: lifts of
# 1e-4 to 1e-2 move the welds ratio at Bullet 100 between about 0.085 and 0.13, in single and double precision
# alike, so one landing per Strength says little; the mean over these does.
FRACTURE_LIFTS = (0.0, 1e-4, 3e-4, 1e-3)


def fracture_glue_left_mean(kind, strength, tag, **solver_parms):
    """fracture_glue_left's bonds left, averaged over the drop heights in FRACTURE_LIFTS."""
    counts = [fracture_glue_left(kind, strength, tag=f"{tag}_{i}", lift=lift, **solver_parms)[0]
              for i, lift in enumerate(FRACTURE_LIFTS)]
    return sum(counts) / len(counts)


def test_glue_fracture_vs_bullet():
    """A fractured cube shattering on the ground: the Glue Strength at which Box3D leaves as many bonds
    unbroken after the landing (frame 24) as Bullet does at 100, 300 and 1000, each count the mean over the slightly
    different drop heights in FRACTURE_LIFTS (a single landing is chaotic). Reported as Box3D's
    equivalent / Bullet's, both with Glue as One Body off (a weld per bond) and on (its default): a ratio of 1 is
    the same stiffness, below 1 is Box3D stiffer (it needs less Strength to hold as much). Passes (per mode) when all
    three are within 0.08 to 1.25. Both estimates come from a trial step that moves the block a whole frame on and
    collides it there (Box3D's in Box3DWorld::trialContacts); Box3D still holds better at low Strengths (see
    status-areas.md)."""
    bullet = {s: fracture_glue_left_mean("bullet", s, f"frac_bullet_{int(s)}") for s in (100.0, 300.0, 1000.0)}
    grid = (1.0, 3.0, 10.0, 30.0, 100.0, 300.0, 1000.0)
    results = []
    for compound in (0, 1):
        curve = [(s, fracture_glue_left_mean("box3d", s, f"frac_box3d_{compound}_{int(s)}", gluecompound=compound))
                 for s in grid]
        rows, ok = [], True
        for s, left in bullet.items():
            equivalent = equivalent_strength(left, curve)
            if equivalent is None:
                ok = False
                rows.append(f"Bullet {s:g} leaves {left:.0f}: Box3D never does (curve {[round(l) for _, l in curve]})")
                continue
            ratio = equivalent / s
            ok = ok and 0.08 <= ratio <= 1.25
            rows.append(f"Bullet {s:g} leaves {left:.0f}, Box3D does at {equivalent:.0f} (Box3D / Bullet {ratio:.2f})")
        label = "glue_fracture_vs_bullet" + ("" if compound else "_welds")
        results.append(Result(label, Result.PASS if ok else Result.FAIL,
                              f"Glue as One Body {'on' if compound else 'off'}: " + "; ".join(rows) +
                              " (expected Box3D / Bullet within 0.08 to 1.25)"))
    return results


def glue_beam_run(strength, compound, ball, frames=36):
    """A beam of 8 glued boxes (x 0 to 7, y 5) lying on a fixed block under its middle four, so its two ends overhang by 2
    and only the glue keeps them up, and with `ball` a heavy box falling at 30 m/s onto its right tip (x 7). Returns the
    beam's positions on the last frame, by box (index 0 is the left end)."""
    tag = f"glue_beam_{int(compound)}_{int(ball)}"
    pieces = [{"size": (4, 1, 1), "center": (3.5, 4, 0), "attrs": {"active": 0, "v": (0.0, 0.0, 0.0)}}]
    pieces += [{"size": (1, 1, 1), "center": (i, 5, 0), "attrs": {"active": 1, "v": (0.0, 0.0, 0.0)}} for i in range(8)]
    if ball:
        pieces.append({"size": (1.2, 1.2, 1.2), "center": (7, 8, 0), "attrs": {"active": 1, "v": (0.0, -30.0, 0.0)}})
    bonds = [(i, (i - 0.5, 5, 0), i + 1, (i - 0.5, 5, 0)) for i in range(1, 8)]
    if PORTED == "sop":
        dop, names = sop_glue(tag, pieces, bonds, strength, parms={"gluecompound": 1 if compound else 0})
    else:
        dop = new_dopnet(tag)
        path, names = packed_boxes(tag + "_pieces", pieces)
        obj = packed_object(dop, "pieces", path, keep_velocity=True)
        glue = create(dop, "glueconrel", "glue")
        set_parm(glue, ["strength"], strength)
        lines = [(names[a], pa, names[b], pb, "Glue") for a, pa, b, pb in bonds]
        net = create(dop, "constraintnetwork", "constraint_network")
        net.setInput(0, obj)
        set_parm(net, ["soppath", "constraintsoppath", "geosoppath"], constraint_lines(tag + "_network", lines))
        net.setInput(1, glue)
        solver = solver_for("box3d", dop, net)
        set_parm(solver, ["gluecompound"], 1 if compound else 0)
        finish(dop, solver)
    track = step(dop, frames, lambda sim, f: packed_positions(sim, "pieces") if f == frames else None)
    pos = track[frames]
    return [pos[n] for n in names[1:9]]


def test_glue_compound_beam():
    """A beam of 8 glued boxes lying on a fixed block under its middle four, its ends in the air with only the glue to
    hold them, stays as it is as one body or on welds, and when a heavy ball falls on its right tip the left end is
    still in the air where it is on welds. Without a ball no box is more than 0.1 from where it started after 36 frames
    (one body and welds); with it box 0 is within 0.3 of its place on welds and above y 4.5 in both."""
    strength = 2e5
    rows, ok = [], True
    for compound in (False, True):
        quiet = glue_beam_run(strength, compound, False)
        drift = max(((p[1] - 5.0) ** 2 + (p[0] - i) ** 2) ** 0.5 for i, p in enumerate(quiet))
        ok = ok and drift < 0.1
        rows.append(f"no ball, {'one body' if compound else 'welds'}: beam moved at most {drift:.3f}")
    welds = glue_beam_run(strength, False, True)
    body = glue_beam_run(strength, True, True)
    gap = sum((a - b) ** 2 for a, b in zip(welds[0], body[0])) ** 0.5
    ok = ok and gap < 0.3 and welds[0][1] > 4.5 and body[0][1] > 4.5
    rows.append(f"ball on the tip: left end at y {body[0][1]:.2f} as one body, {welds[0][1]:.2f} on welds ({gap:.3f} apart)")
    return [Result("glue_compound_beam", Result.PASS if ok else Result.FAIL,
                   "; ".join(rows) + " (expected under 0.1 and 0.1, then within 0.3 and above 4.5)")]


_GLUE_RUNS = itertools.count()


def glue_row_scene(tag, solver_kind, strength, n=2, height=3.0, drop=None, bounce=None, iterations=None,
                   global_iterations=None, column=False, load=None, compound=None, awake=False, substeps=None,
                   kind="dop"):
    """n glued boxes side by side. With drop=None they fall from `height` onto the ground (the landing is the hit).
    Otherwise they rest on it and a box is dropped from `drop` above the first one. bounce: RBD Packed Object's.
    iterations: the Glue's Propagation Iterations. global_iterations: the network's propagate_iteration detail attribute.
    column: the boxes stand one on another instead (the first lowest). load: the solver's Glue Inertial Load.
    compound: the solver's Glue as One Body (None: its default). awake: the pieces carry an `awake` point attribute.
    substeps: the solver's Substeps (None: its default). kind "sop": the Box3D side runs on the Solver SOP (sop_glue);
    Bullet stays a DOP."""
    y = height if drop is None else 0.5
    at = (lambda i: (0, y + i, 0)) if column else (lambda i: (i, y, 0))
    attrs = {"active": 1, "awake": 1} if awake else {"active": 1}
    pieces = [{"size": (1, 1, 1), "center": at(i), "attrs": dict(attrs)} for i in range(n)]
    if drop is not None:
        pieces.append({"size": (1, 1, 1), "center": (0, 1.5 + drop, 0), "attrs": dict(attrs)})
    pieces.append(dict(GROUND, attrs=dict(attrs, active=0)))
    mid = (lambda i: (0, y + i + 0.5, 0)) if column else (lambda i: (i + 0.5, y, 0))
    bonds = [(i, mid(i), i + 1, mid(i)) for i in range(n - 1)]

    def add_global_iterations(network):
        if global_iterations is None:
            return network
        wr = hou.node(network).parent().createNode("attribwrangle", "global_iterations")
        wr.setInput(0, hou.node(network))
        set_parm(wr, ["class"], 0)
        set_parm(wr, ["snippet"], f"i@propagate_iteration = {int(global_iterations)};")
        display(wr)
        return wr.path()

    solver_parms = {}
    if load is not None:
        solver_parms["gluecompoundload"] = load
    if compound is not None:
        solver_parms["gluecompound"] = 1 if compound else 0
    if kind == "sop" and solver_kind == "box3d":
        if substeps is not None:
            solver_parms["substeps"] = substeps
        return sop_glue(tag, pieces, bonds, strength, parms=solver_parms, network_edit=add_global_iterations,
                        settings={} if iterations is None else {"propagationiterations": iterations},
                        piece_attrs={} if bounce is None else {"bounce": bounce})[0]
    dop = new_dopnet(tag)
    path, names = packed_boxes(tag + "_pieces", pieces)
    obj = packed_object(dop, "pieces", path, **({} if bounce is None else {"bounce": bounce}))
    glue = create(dop, "glueconrel", "glue")
    set_parm(glue, ["strength"], strength)
    if iterations is not None:
        set_parm(glue, ["propagationiterations"], iterations)
    net = create(dop, "constraintnetwork", "constraint_network")
    net.setInput(0, obj)
    network = constraint_lines(tag + "_network", [(names[a], pa, names[b], pb, "Glue") for a, pa, b, pb in bonds])
    set_parm(net, ["soppath", "constraintsoppath", "geosoppath"], add_global_iterations(network))
    net.setInput(1, glue)
    solver = solver_for(solver_kind, dop, net)
    for parm, value in solver_parms.items():
        set_parm(solver, [parm], value)
    if substeps is not None:
        target = solver if solver_kind == "box3d" else next(n for n in dop.children()
                                                            if n.type().name() == "bulletrbdsolver")
        set_parm(target, ["substeps"], substeps)
    finish(dop, solver)
    return dop


def glue_row_run(solver_kind, strength, frames, **scene):
    """(broken constraint lines on the last frame, the largest `impact` any bond had) for a glue_row_scene."""
    tag = f"glue_match_{next(_GLUE_RUNS)}"
    dop = glue_row_scene(tag, solver_kind, strength, **scene)
    peak = [0.0]

    def sample(sim, f):
        geo = find_network_geometry(sim)
        if geo is not None and geo.findPrimAttrib("impact") is not None:
            for prim in geo.prims():
                peak[0] = max(peak[0], prim.attribValue("impact"))
        return broken_count(sim) if f == frames else None

    track = step(dop, frames, sample)
    keep_scene()  # the first run is the one saved for review
    for node in [n for n in hou.node("/obj").children() if n.name().startswith(tag)]:
        node.destroy()
    return track[frames], peak[0]


def glue_row_threshold(solver_kind, frames, lo=20.0, hi=1e9, rounds=8, **scene):
    """The Strength at which a glue_row_scene stops breaking, by bisection in log space (None: `lo` holds
    or `hi` still breaks)."""
    def breaks(strength):
        broke = glue_row_run(solver_kind, strength, frames, **scene)[0]
        return broke is not None and broke >= 1

    return threshold(breaks, lo, hi, rounds)


def bullet_landing_hold(n, height, bounce=None, mass=1000.0):
    """The Strength from which Bullet's Glue stops breaking for a row of `n` unit boxes (`mass` each) landing from
    `height` (their centres), by the model of SIM_BulletState::preBreakGlue / updateGlue (the HDK's SIM_SolverBullet):
    before the step the row is one rigid body moved to where the step ends, and each contact point under it gets
    the impulse (1 + e v) v / d, with v the speed it comes in at (the end of the first frame that reaches the ground),
    e the two restitutions multiplied (the default 0.5 each) and d the body's impulse denominator at the point (1 / M +
    x^2 / Izz + z^2 / Ixx for a face on the ground); each piece sums its points', the sums spread over the bonds as
    glueSpread does, and a bond's impact is its two ends'. The largest bond's is the Strength that holds."""
    restitution = (0.5 if bounce is None else bounce) ** 2
    g, dt = 9.80665, 1.0 / 24.0
    frames = 1
    while 0.5 * g * (frames * dt) ** 2 < height - 0.5 - 0.02:
        frames += 1
    v = g * frames * dt
    total = mass * n
    ixx, izz = total * 2.0 / 12.0, total * (n * n + 1.0) / 12.0
    hits = [0.0] * n
    for k in range(n):
        for x in (k - (n - 1) / 2.0 - 0.5, k - (n - 1) / 2.0 + 0.5):
            for z in (-0.5, 0.5):
                hits[k] += (1.0 + restitution * v) * v / (1.0 / total + x * x / izz + z * z / ixx)
    weight = [1.0 + (k > 0) + (k < n - 1) for k in range(n)]
    spread = [hits[k] / weight[k] for k in range(n)]
    for k in range(n - 1):
        spread[k] += hits[k + 1] / weight[k + 1]
        spread[k + 1] += hits[k] / weight[k]
    return max(spread[k] + spread[k + 1] for k in range(n - 1))


GLUE_MATCH_SCENES = [
    ("landing from 1", dict(n=2, height=1.0), 48),
    ("landing from 3", dict(n=2, height=3.0), 48),
    ("landing from 8", dict(n=2, height=8.0), 48),
    ("landing from 3, bounce 0.9", dict(n=2, height=3.0, bounce=0.9), 96),
    ("row of 4 landing from 3", dict(n=4, height=3.0), 48),
    ("box dropped 1 on a pair", dict(n=2, drop=1.0), 72),
    ("box dropped 4 on a pair", dict(n=2, drop=4.0), 72),
    ("box dropped 4 on a row of 4", dict(n=4, drop=4.0), 72),
]


def test_glue_break_match():
    """SideFX Glue in Box3D and Bullet over several kinds of hit: the largest `impact` a bond reaches (with
    a Strength that never breaks it), and the Strength at which the bonds stop breaking. The impacts must agree (Box3D
    from 0.5 to 2 times Bullet's), and so must the Strengths the bonds hold from (Box3D from 0.7 to 1.5 times Bullet's).
    Bullet holds from about its impact when something hits a resting glued pair, and from several times its impact when
    the glued pieces land themselves (more with speed and bounce): it breaks glue before the step on an estimate of the
    impulse at every contact point of the glued body (bullet_landing_hold, in the landing scenes' rows), which a landing
    makes several times the impulse the step then has. Box3D breaks on the same estimate (core/Box3DGlueEstimate.h)."""
    rows, ok = [], True
    for label, scene, frames in GLUE_MATCH_SCENES:
        got = {}
        for kind in ("bullet", "box3d"):
            peak = glue_row_run(kind, 1e12, frames, kind=PORTED, **scene)[1]
            got[kind] = (peak, glue_row_threshold(kind, frames, kind=PORTED, **scene))
        (pb, tb), (px, tx) = got["bullet"], got["box3d"]
        ratio = px / pb if pb else float("inf")
        ok = ok and 0.5 <= ratio <= 2.0
        holds = tx / tb if tb and tx else None
        ok = ok and holds is not None and 0.7 <= holds <= 1.5

        def per_peak(peak, threshold):
            return "none" if not threshold or not peak else f"{threshold:.0f} ({threshold / peak:.1f}x)"

        model = ""
        if "drop" not in scene and tb:
            predicted = bullet_landing_hold(scene["n"], scene["height"], scene.get("bounce"))
            model = f", Bullet's pre-break model {predicted:.0f} ({predicted / tb:.2f} of it)"
        rows.append(f"{label}: impact Bullet {pb:.0f}, Box3D {px:.0f}; holds from Bullet {per_peak(pb, tb)}{model}, "
                    f"Box3D {per_peak(px, tx)}")
    return [Result("glue_break_match", Result.PASS if ok else Result.FAIL,
                   "; ".join(rows) + " (expected Box3D's impacts from 0.5 to 2 times Bullet's, and the Strengths it holds "
                   "from 0.7 to 1.5 times)")]


def test_glue_break_substeps():
    """The Strength at which Glue stops breaking at Substeps 4 and 8, in Box3D and in Bullet (which estimates once a
    frame whatever the substeps are, SIM_BulletState::preBreakGlue): a landing and a box dropped on a row. The
    Strengths Box3D holds from must stay within 0.7 to 1.5 times Bullet's, as at the default (glue_break_match)."""
    scenes = [("landing from 3", dict(n=2, height=3.0), 48),
              ("row of 4 landing from 3", dict(n=4, height=3.0), 48),
              ("box dropped 1 on a pair", dict(n=2, drop=1.0), 72)]
    rows, ok = [], True
    for label, scene, frames in scenes:
        for substeps in (4, 8):
            held = {kind: glue_row_threshold(kind, frames, substeps=substeps, kind=PORTED, **scene)
                    for kind in ("bullet", "box3d")}
            ratio = held["box3d"] / held["bullet"] if held["bullet"] and held["box3d"] else None
            ok = ok and ratio is not None and 0.7 <= ratio <= 1.5
            peaks = {kind: glue_row_run(kind, 1e12, frames, substeps=substeps, kind=PORTED, **scene)[1]
                     for kind in held}
            rows.append(f"{label}, Substeps {substeps}: impact Bullet {peaks['bullet']:.0f}, Box3D {peaks['box3d']:.0f}; "
                        f"holds from Bullet {held['bullet']:.0f}, Box3D {held['box3d']:.0f}"
                        + ("" if ratio is None else f" ({ratio:.2f}x)"))
    return [Result("glue_break_substeps", Result.PASS if ok else Result.FAIL,
                   "; ".join(rows) + " (expected Box3D from 0.7 to 1.5 times Bullet's)")]


def test_sidefx_hard_untyped():
    """SideFX Hard, Bullet Soft and Spring constraints with no constraint_type attribute (taken as 'position', as Bullet
    does), piece spinning at the start: distance and rotation after 2 s in Box3D and in Bullet. PASS if they agree, and
    the untyped line matches an explicit 'position' one in both solvers (and so not 'all', which turns less). The
    Spring is stiff (5000, damping 200, rest length 0) so that it holds the piece."""
    results = []
    stiff = {"strength": 5000.0, "damping": 200.0, "restlength": 0.0}
    for name, conrel, angle_tol, parms in (("hard", "hardconrel", 15, None), ("soft", "bulletsoftconrel", 10, None),
                                           ("spring", "springconrel", 10, stiff)):
        spin = (0.0, 3.0, 0.0)
        # On the Solver SOP the untyped line takes the asset's parameters: a properties node would type it.
        d = sidefx_compare(f"{name}_untyped", conrel, {}, spin=spin, conrel_parms=parms, box3d_on=PORTED,
                           on_solver=True)
        p = sidefx_compare(f"{name}_position", conrel, {"constraint_type": "position"}, spin=spin, conrel_parms=parms,
                           box3d_on=PORTED)
        ok = (close(d["box3d"][0], d["bullet"][0], 0.1) and abs(d["box3d"][1] - d["bullet"][1]) < angle_tol
              and close(d["box3d"][0], p["box3d"][0], 0.01) and abs(d["box3d"][1] - p["box3d"][1]) < 1.0
              and abs(d["bullet"][1] - p["bullet"][1]) < 1.0)
        results.append(Result("sidefx_hard_untyped", Result.PASS if ok else Result.FAIL,
                              f"{name}: Box3D untyped distance {d['box3d'][0]:.3f}, turned {d['box3d'][1]:.0f} deg "
                              f"(explicit position {p['box3d'][0]:.3f}, {p['box3d'][1]:.0f} deg); Bullet untyped "
                              f"{d['bullet'][0]:.3f}, {d['bullet'][1]:.0f} deg (explicit position {p['bullet'][1]:.0f} deg)"))
    return results


def sticky_run(minimum, frames=60, substeps=None, **attrs):
    """A box thrown sideways onto the ground whose points ask for sticky collisions (`minstickycollisionimpulse` of
    `minimum`, off below 0), in a scene with a Glue network that holds two far-off pieces. Returns the box's x on the
    last frame and the sticky lines in the network then: (constraint_name, collision_impulse, strength,
    collision_pos) each. `substeps` sets the solver's."""
    def piece(center, active, **extra):
        return {"size": (1, 1, 1), "center": center,
                "attrs": dict({"active": active, "minstickycollisionimpulse": -1.0, "maxstickycollisionpoints": 1,
                               "stickycollisionignore": ""}, **extra)}

    pieces = [piece((0, 0.5, 8), 0), piece((1, 0.5, 8), 1),
              piece((0, 1.5, 0), 1, v=(4.0, 0.0, 0.0), minstickycollisionimpulse=minimum, **attrs),
              dict(GROUND, attrs={"active": 0, "minstickycollisionimpulse": -1.0, "maxstickycollisionpoints": 1,
                                  "stickycollisionignore": ""})]
    tag = f"sticky_{next(_GLUE_RUNS)}"
    dop, names = hanging_pair(tag, None, conrels=[("glueconrel", {"strength": 1e7})], pieces=pieces,
                              anchors=((0, 0.5, 8), (1, 0.5, 8)), keep_velocity=True, kind=PORTED)
    if substeps is not None:
        set_solver(dop, "substeps", substeps)

    def sample(sim, f):
        if f != frames:
            return None
        geo = find_network_geometry(sim)
        grp = geo.findPrimGroup("stickycollisions") if geo is not None else None
        lines = [(p.attribValue("constraint_name"), p.attribValue("collision_impulse"), p.attribValue("strength"),
                  tuple(p.attribValue("collision_pos")))
                 for p in grp.prims()] if grp is not None else []
        return packed_positions(sim, "pieces")[names[2]][0], lines

    return step(dop, frames, sample)[frames]


def test_sticky_collisions():
    """A box thrown onto the ground sticks where it lands when its point has `minstickycollisionimpulse` of 0 or more
    (a Glue line between the two pieces, in `stickycollisions`, with the contact's `collision_impulse` and a `strength`
    that never breaks), and slides on as usual when it is off or the minimum is more than the landing's impulse.
    `maxstickycollisionpoints` 4 gives a flat landing more than one line, and `stickycollisionignore` naming the
    object (the ground is in it) none. The box is welded in the Box3D step it lands in, so with 4 points it stays where
    its landing's contact points put it (their mean x, the box's centre then) instead of sliding on through the
    frame's later steps. Substeps 2 and the default Substeps 3 land before the frame's last step (Substeps 4 lands in
    it), so they would see a weld made a frame late."""
    off_x, off_lines = sticky_run(-1.0)
    on_x, on_lines = sticky_run(0.0)
    high_x, high_lines = sticky_run(1e6)
    many_x, many_lines = sticky_run(0.0, maxstickycollisionpoints=4)
    sub_x, sub_lines = sticky_run(0.0, substeps=4, maxstickycollisionpoints=4)
    third_x, third_lines = sticky_run(0.0, substeps=3, maxstickycollisionpoints=4)
    ignored_x, ignored_lines = sticky_run(0.0, stickycollisionignore="pieces")
    stuck = (on_x < off_x - 0.5 and len(on_lines) >= 1 and all(k == "Glue" and imp > 0.0 and st < 0.0
                                                               for k, imp, st, _ in on_lines))
    plain = len(off_lines) == 0 and len(high_lines) == 0 and abs(high_x - off_x) < 0.05
    limits = len(on_lines) == 1 and 1 < len(many_lines) <= 4 and len(ignored_lines) == 0 and abs(ignored_x - off_x) < 0.05
    # The same contact point over the steps of a frame is one line: the lines are at distinct places.
    spots = {tuple(round(c, 3) for c in pos) for _, _, _, pos in sub_lines}
    substepped = 1 <= len(sub_lines) <= 4 and len(spots) == len(sub_lines)

    def drift(x, lines):
        return abs(x - sum(pos[0] for _, _, _, pos in lines) / len(lines)) if lines else float("inf")

    sub_drift, many_drift = drift(sub_x, sub_lines), drift(many_x, many_lines)
    third_drift = drift(third_x, third_lines)
    in_step = sub_drift < 0.02 and many_drift < 0.02 and third_drift < 0.02
    return [Result("sticky_collisions",
                   Result.PASS if stuck and plain and limits and substepped and in_step else Result.FAIL,
                   f"off: x {off_x:.2f}, {len(off_lines)} line(s); minimum 0: x {on_x:.2f}, lines {on_lines}; "
                   f"minimum 1e6: x {high_x:.2f}, {len(high_lines)} line(s); 4 points: {len(many_lines)} line(s), "
                   f"{many_drift:.3f} from the landing; 4 substeps: {len(sub_lines)} line(s) at {len(spots)} place(s), "
                   f"{sub_drift:.3f} from the landing; 3 substeps: {third_drift:.3f} from the landing; "
                   f"ignored: {len(ignored_lines)} line(s), x {ignored_x:.2f} "
                   f"(expected sticking only at 0, one line by default, 2 to 4 with 4 points, the box within 0.02 of "
                   f"its landing, and the same slide as off otherwise)")]


def sticky_pair_run(minimum_a, minimum_b, frames=8):
    """Box A thrown off centre into box B with no gravity (at rest A's right face is at x 0.5 and B's left face at x 1),
    each asking for up to 4 sticky points from its own `minstickycollisionimpulse`. Returns per sticky line
    (collision_impulse, collision_normal's x, whether the first end is A's, A's end's P x, B's end's P x)."""
    def piece(center, minimum, active=1, v=(0.0, 0.0, 0.0)):
        return {"size": (1, 1, 1), "center": center,
                "attrs": {"active": active, "v": v, "minstickycollisionimpulse": minimum,
                          "maxstickycollisionpoints": 4, "stickycollisionignore": ""}}

    # The first two are the Glue line's far-off pieces; A comes before B, so it is the first to read their contacts.
    pieces = [piece((0, 0.5, 8), -1.0, active=0), piece((1, 0.5, 8), -1.0),
              piece((0, 3, 0), minimum_a, v=(4.0, 0.0, 0.0)), piece((1.5, 3.8, 0.6), minimum_b)]
    dop, names = hanging_pair(f"sticky_pair_{next(_GLUE_RUNS)}", None, conrels=[("glueconrel", {"strength": 1e7})],
                              pieces=pieces, anchors=((0, 0.5, 8), (1, 0.5, 8)), gravity=(0, 0, 0), keep_velocity=True,
                              kind=PORTED)

    def sample(sim, f):
        if f != frames:
            return None
        geo = find_network_geometry(sim)
        grp = geo.findPrimGroup("stickycollisions") if geo is not None else None
        lines = []
        for prim in grp.prims() if grp is not None else ():
            points = [vertex.point() for vertex in prim.vertices()]
            x = {point.attribValue("name"): point.position()[0] for point in points}
            lines.append((prim.attribValue("collision_impulse"), prim.attribValue("collision_normal")[0],
                          points[0].attribValue("name") == names[2], x[names[2]], x[names[3]]))
        return lines

    return step(dop, frames, sample)[frames]


def test_sticky_unequal_minimums():
    """Two boxes that both ask for sticky collisions, the first from a higher `minstickycollisionimpulse` than the
    second, so the second alone reads every contact point but the strongest. Every line still has one order:
    `collision_normal` points from its first end (the first box) into its second, and each end's `P` is on its own box's
    face at rest. On the Solver SOP the Constraints output must also draw every end on its box
    (check_constraints_output)."""
    levels = sorted({line[0] for line in sticky_pair_run(0.0, 0.0)})
    if len(levels) < 2:
        raise SetupError(f"the boxes' contact points need differing impulses, got {levels}")
    minimum = (levels[-1] + levels[-2]) / 2.0
    lines = sticky_pair_run(minimum, 0.0)
    second_only = sum(1 for line in lines if line[0] < minimum)
    ordered = all(first_is_a and normal > 0.9 for _, normal, first_is_a, _, _ in lines)
    on_faces = all(close(a, 0.5, 0.05) and close(b, 1.0, 0.05) for _, _, _, a, b in lines)
    shown = [(round(impulse), round(normal, 2), round(a, 2), round(b, 2)) for impulse, normal, _, a, b in lines]
    return [Result("sticky_unequal_minimums", Result.PASS if second_only and ordered and on_faces else Result.FAIL,
                   f"first box from {minimum:.0f}, second from 0: {len(lines)} line(s), {second_only} read by the second "
                   f"alone; (impulse, normal x, first box's P x, second's) {shown} (expected normal x 1, P x 0.5 and 1)")]


def sticky_networks_run(tag, sticky_network, use_internal, internal_on):
    """Where the sticky lines of a box thrown onto the ground go in a DOP network of one object with two Constraint Networks,
    `network_a` and `network_b`, each holding a Glue line between two far-off pieces, with the solver's External Constraint
    Network `sticky_network` and Use Internal Constraint Networks `use_internal`. internal_on: "none" (both networks
    external), "a" (Attach Internal Constraints to Object on `network_a` only) or "both". Returns {where: (lines, sticky
    lines)} for each external network (`network_a`) and the object's internal one (`pieces`), those that exist."""
    def piece(center, active, **extra):
        return {"size": (1, 1, 1), "center": center,
                "attrs": dict({"active": active, "minstickycollisionimpulse": -1.0, "maxstickycollisionpoints": 1,
                               "stickycollisionignore": ""}, **extra)}

    pieces = [piece((0, 0.5, 8), 0), piece((1, 0.5, 8), 1), piece((0, 0.5, 12), 0), piece((1, 0.5, 12), 1),
              piece((0, 1.5, 0), 1, v=(4.0, 0.0, 0.0), minstickycollisionimpulse=0.0),
              dict(GROUND, attrs={"active": 0, "minstickycollisionimpulse": -1.0, "maxstickycollisionpoints": 1,
                                  "stickycollisionignore": ""})]
    dop = new_dopnet(tag)
    path, names = packed_boxes(tag + "_pieces", pieces)
    last = packed_object(dop, "pieces", path, keep_velocity=True)
    for key, (a, b, z) in (("a", (0, 1, 8)), ("b", (2, 3, 12))):
        glue = create(dop, "glueconrel", f"glue_{key}")
        set_parm(glue, ["strength"], 1e7)
        lines = constraint_lines(f"{tag}_lines_{key}", [(names[a], (0, 0.5, z), names[b], (1, 0.5, z), "Glue")])
        net = create(dop, "constraintnetwork", f"network_{key}")
        net.setInput(0, last)
        set_parm(net, ["soppath", "constraintsoppath", "geosoppath"], lines)
        net.setInput(1, glue)
        if internal_on == "both" or (internal_on == "a" and key == "a"):
            set_parm(net, ["attachinternal", "internalconstraints", "useinternal", "attachtoobject",
                           "attachinternalconstraints"], 1)
        last = net
    solver = box3d_solver(dop, last)
    set_parm(solver, ["stickynetwork"], sticky_network)
    set_parm(solver, ["stickyinternal"], use_internal)
    finish(dop, solver)

    def sample(sim, f):
        if f != 40:
            return None
        found = {}
        for rel in sim.relationships():
            for data in [rel] + list(rel.findAllSubData("*", recurse=True).values()):
                try:
                    geo = data.geometry()
                except Exception:
                    continue
                if geo is not None and geo.findPrimAttrib("constraint_name") is not None:
                    group = geo.findPrimGroup("stickycollisions")
                    found[rel.name()] = (len(geo.prims()), len(group.prims()) if group is not None else 0)
                    break
        for obj in sim.objects():
            geo = obj.geometry("ConstraintGeometry") if obj.findSubData("ConstraintGeometry") is not None else None
            if geo is not None and geo.findPrimAttrib("constraint_name") is not None:
                group = geo.findPrimGroup("stickycollisions")
                found[obj.name()] = (len(geo.prims()), len(group.prims()) if group is not None else 0)
        return found

    return step(dop, 40, sample)[40]


def test_sticky_networks():
    """The Box3D Solver's External Constraint Network and Use Internal Constraint Networks (Advanced / Sticky Collisions)
    choose which network takes a sticky collision's Glue line, in a DOP network with two Constraint Networks: with a name
    the line goes into that network (`network_a`, then `network_b`) and the other has none, and with none into one of them.
    With Attach Internal Constraints to Object on `network_a` only, the line goes into the object's internal network when
    Use Internal Constraint Networks is on, whatever External Constraint Network says (`network_b`), and into `network_b`
    when it is off."""
    results = []

    def sticky(found, where):
        return found.get(where, (0, 0))[1]

    for label, name, internal, attach, want in (
            ("External Constraint Network network_a", "network_a", 1, "none", {"network_a": 1, "network_b": 0}),
            ("External Constraint Network network_b", "network_b", 1, "none", {"network_a": 0, "network_b": 1}),
            ("no External Constraint Network", "", 1, "none", None),
            ("internal on, network_a attached, External network_b", "network_b", 1, "a", {"pieces": 1, "network_b": 0}),
            ("internal off, network_a attached, External network_b", "network_b", 0, "a", {"pieces": 0, "network_b": 1})):
        found = sticky_networks_run(f"sticky_net_{len(results)}", name, internal, attach)
        got = {where: sticky(found, where) for where in ("network_a", "network_b", "pieces")}
        if want is None:  # one network, one line
            ok = sum(got.values()) == 1 and got["pieces"] == 0
        else:
            ok = all(got[where] == count for where, count in want.items()) and sum(got.values()) == sum(want.values())
        results.append(Result("sticky_networks", Result.PASS if ok else Result.FAIL,
                              f"{label}: sticky lines {got} (expected {want or 'one in one of the two networks'})"))
    return results


TESTS = {
    "sticky_collisions": test_sticky_collisions,
    "sticky_unequal_minimums": test_sticky_unequal_minimums,
    "sticky_networks": test_sticky_networks,
    "sidefx_glue": test_sidefx_glue,
    "glue_impact": test_glue_impact,
    "glue_strength_attribute": test_glue_strength_attribute,
    "glue_compound_break": test_glue_compound_break,
    "glue_compound_load": test_glue_compound_load,
    "glue_compound_vs_welds": test_glue_compound_vs_welds,
    "glue_group_contacts": test_glue_group_contacts,
    "glue_compound_sleep": test_glue_compound_sleep,
    "glue_impact_scale": test_glue_impact_scale,
    "glue_global_iterations": test_glue_global_iterations,
    "glue_impact_trace": test_glue_impact_trace,
    "glue_fracture_vs_bullet": test_glue_fracture_vs_bullet,
    "glue_break_substeps": test_glue_break_substeps,
    "glue_compound_beam": test_glue_compound_beam,
    "glue_break_match": test_glue_break_match,
    "sidefx_hard_untyped": test_sidefx_hard_untyped,
}
