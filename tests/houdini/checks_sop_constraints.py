"""The Box3D Solver SOP's constraints: Break Thresholds against RBD Bullet Solver, Export Broken Constraints, next
constraints, constraint settings and guide, the constraint output, and Enable Aging."""

import math

import hou
from b3dtest import append_sop, GROUND, Result, close, constraint_lines, create, keep_scene, packed_boxes, set_parm

from checks_sop_common import HARD_HOLDS, _both_sops, bullet_sop, named_positions, play, solver_sop


def test_solver_sop_constraint_settings():
    """The joint settings (Advanced, Constraints): a Weld's Torque Threshold on the node reaches the inner Weld node, and World Scale 2
    makes it four times as large there (a torque is the square of the scale). The asset has its help card."""
    sop = solver_sop("sop_constraints_tab")
    inner = sop.node("dopnet/weld")
    parm = sop.parm("weld_torque_threshold")
    if inner is None or parm is None or inner.parm("torque_threshold") is None:
        return [Result("solver_sop_constraint_settings", Result.FAIL,
                       "no weld_torque_threshold on the asset, or no inner dopnet/weld torque_threshold")]
    parm.set(5.0)
    plain = inner.parm("torque_threshold").eval()
    set_parm(sop, ["usescale"], 1)
    set_parm(sop, ["scale"], 2)
    scaled = inner.parm("torque_threshold").eval()
    ok = close(plain, 5.0, 1e-6) and close(scaled, 20.0, 1e-6)
    results = [Result("solver_sop_constraint_settings", Result.PASS if ok else Result.FAIL,
                      f"Weld Torque Threshold 5: inner {plain}, with World Scale 2 inner {scaled} (expected 5, 20)")]
    glue = [p.name() for p in sop.parms() if p.name().startswith("glue_")]
    results.append(Result("solver_sop_constraint_settings", Result.PASS if glue else Result.FAIL,
                          f"Glue settings on the Constraints tab: {glue[:6]}"))
    helped = "Help" in sop.type().definition().sections()
    results.append(Result("solver_sop_constraint_settings", Result.PASS if helped else Result.FAIL,
                          f"the asset has a Help section: {helped}"))
    return results


def test_solver_sop_keep_broken():
    """Export Broken Constraints, as RBD Bullet Solver: a glued pair (SideFX Glue far too weak to hold
    a landing) dropped onto the ground breaks on the landing (Glue breaks on hit impulse, so a pair that never hits
    anything holds); off, the constraints output drops it; on, it keeps it in the broken group."""
    pieces, names = packed_boxes("sop_broken_pieces", [{"size": (1, 1, 1), "center": (0, 2, 0), "attrs": {"active": 1}},
                                                       {"size": (1, 1, 1), "center": (0, 1, 0), "attrs": {"active": 1}}])
    ground, _ = packed_boxes("sop_broken_ground", [GROUND])
    lines = constraint_lines("sop_broken_network",
                             [(names[0], (0, 1.5, 0), names[1], (0, 1.5, 0), "Glue", {"strength": 1e-6})])
    results = []
    for keep in (0, 1):
        sop = solver_sop(f"sop_keep_broken_{keep}", geometry=pieces, constraints=lines, collision=ground)
        set_parm(sop, ["constraint_keepbroken"], keep)

        def sample(s, f):
            if f != 12:
                return None
            con = s.geometry(1)
            grp = con.findPrimGroup("broken")
            return len(con.prims()), len(grp.prims()) if grp else 0

        nprims, nbroken = play(sop, 12, sample)[12]
        ok = (nprims, nbroken) == ((1, 1) if keep else (0, 0))
        results.append(Result("solver_sop_keep_broken", Result.PASS if ok else Result.FAIL,
                              f"Export Broken Constraints {keep}: {nprims} constraint(s), {nbroken} broken on frame "
                              f"12 (expected {'1, 1' if keep else '0, 0'})"))
    return results


def _active_age_run(tag, bullet, as_attribute):
    """Two boxes far apart, one active from the start and one only from frame 6 (its `active` is set by a wrangle
    each step, read through Override Attributes from SOP), through the Solver SOP (bullet: RBD Bullet Solver SOP)
    with Add Active Age Attribute on and Just Activated named `fresh`. Returns {frame: {piece: (active_age, just
    activated)}} for frames 1 to 12, read from the simulation points."""
    pieces, names = packed_boxes(f"age_{tag}_pieces", [{"size": (1, 1, 1), "center": (0, 3, 0)},
                                                       {"size": (1, 1, 1), "center": (10, 3, 0)}])
    pieces = append_sop(pieces, "attribwrangle", lambda n: (
        set_parm(n, ["class"], "point"), set_parm(n, ["snippet"], "i@active = @ptnum == 0 || @Frame >= 6;")))
    sop = (bullet_sop if bullet else solver_sop)(f"age_{tag}", geometry=pieces)
    set_parm(sop, ["overwritefromsop"], 1)
    set_parm(sop, ["doage" if bullet else "enableaging"], 1)
    set_parm(sop, ["doactiveage" if bullet else "addactiveage"], 1)
    set_parm(sop, ["justactivatedgroup"], "fresh")
    set_parm(sop, ["justactivatedtype"], 1 if as_attribute else 0)
    set_parm(sop, ["transferattributes"], "age w active_age" + (" fresh" if as_attribute else ""))

    def sample(s, f):
        geo = s.geometry(3)
        found = {}
        for pt in geo.points():
            name = pt.attribValue("name")
            age = pt.attribValue("active_age") if geo.findPointAttrib("active_age") else None
            if as_attribute:
                fresh = pt.attribValue("fresh") if geo.findPointAttrib("fresh") else None
            else:
                group = geo.findPointGroup("fresh")
                fresh = int(group.contains(pt)) if group else None
            found[name] = (None if age is None else round(age, 4), fresh)
        return found

    return names, play(sop, 12, sample)


def test_solver_sop_active_age_bullet():
    """Add Active Age Attribute and Just Activated, against the RBD Bullet Solver SOP: a box active from the start and
    one made active on frame 6 have the same active_age (time active, 0 while inactive) and the same Just
    Activated membership on frames 1 to 12, as a point group and as an attribute."""
    results = []
    for as_attribute in (False, True):
        kind = "attribute" if as_attribute else "group"
        runs = {label: _active_age_run(f"{label}_{kind}", label == "bullet", as_attribute)
                for label in ("box3d", "bullet")}
        # The pieces are named in order of creation: compare by position in the sorted names.
        def series(label):
            names, track = runs[label]
            ordered = sorted(names)
            return {f: [track[f].get(n) for n in ordered] for f in track}
        mine, theirs = series("box3d"), series("bullet")
        same = mine == theirs
        sample_frames = (1, 5, 6, 7, 12)
        show = lambda d: {f: d[f] for f in sample_frames}  # noqa: E731
        results.append(Result("solver_sop_active_age_bullet", Result.PASS if same else Result.FAIL,
                              f"Just Activated as a {kind}, (active_age, just activated) per piece: Box3D "
                              f"{show(mine)}, Bullet {show(theirs)}"))
    return results


AGING_CASES = {
    "no life attribute": None,
    "life 0 and 0.25": "f@life = @ptnum == 0 ? 0.25 : 0.0;",
    "life 0.25 and -1": "f@life = @ptnum == 0 ? 0.25 : -1.0;",
    "life 100 on both": "f@life = 100.0;",
    "dead set on one": "i@dead = @ptnum == 1;",
}


def test_solver_sop_aging_bullet():
    """Enable Aging against the RBD Bullet Solver SOP's Age Attribute, on two boxes with different `life` / `dead`
    set on the input: with no life attribute nothing dies, a life of 0 or less dies on the first step, a life of
    0.25 on frame 8, a long life never, and a `dead` set by hand is deleted on the first step. `age` is there from
    frame 1 and grows alike. Compared: the frame each piece is gone on and (age, dead) of what is left on frames 1,
    2 and 12."""
    results = []
    for case, snippet in AGING_CASES.items():
        tag = "".join(ch for ch in case if ch.isalnum())
        pieces, names = packed_boxes(f"agecmp_{tag}_pieces", [{"size": (1, 1, 1), "center": (0, 3, 0)},
                                                             {"size": (1, 1, 1), "center": (10, 3, 0)}])
        if snippet:
            pieces = append_sop(pieces, "attribwrangle", lambda n, code=snippet: (
                set_parm(n, ["class"], "point"), set_parm(n, ["snippet"], code)))
        rows = {}
        for label in ("bullet", "box3d"):
            sop = (bullet_sop if label == "bullet" else solver_sop)(f"agecmp_{tag}_{label}", geometry=pieces)
            set_parm(sop, ["doage" if label == "bullet" else "enableaging"], 1)
            set_parm(sop, ["transferattributes"], "age life dead")

            def sample(s, f):
                geo = s.geometry(3)
                return {pt.attribValue("name"): (round(pt.attribValue("age"), 3) if geo.findPointAttrib("age") else None,
                                                 pt.attribValue("dead") if geo.findPointAttrib("dead") else None)
                        for pt in geo.points()}

            track = play(sop, 12, sample)
            gone = {n: next((f for f in sorted(track) if n not in track[f]), None) for n in names}
            rows[label] = (gone, track[1], track[2], track[12])
        results.append(Result("solver_sop_aging_bullet", Result.PASS if rows["box3d"] == rows["bullet"] else Result.FAIL,
                              f"{case}: (gone on, frame 1, frame 2, frame 12) Box3D {rows['box3d']}, "
                              f"Bullet {rows['bullet']}"))
    return results


def test_solver_sop_constraint_aging_bullet():
    """Enable Aging on constraints, against the RBD Bullet Solver SOP: a glued pair's constraint has `age` 0 on frame
    1 and the time step more each step, alike in both, and a `life` on the constraint changes nothing (it is not
    killed)."""
    pieces, names = packed_boxes("cage_pieces", [{"size": (1, 1, 1), "center": (0, 2, 0), "attrs": {"active": 1}},
                                                 {"size": (1, 1, 1), "center": (0, 1, 0), "attrs": {"active": 1}}])
    ground, _ = packed_boxes("cage_ground", [GROUND])
    results = []
    for case, extra in (("plain", {}), ("with_life", {"life": 0.25})):
        lines = constraint_lines(f"cage_net_{case}", [(names[0], (0, 1.5, 0), names[1], (0, 1.5, 0), "Glue",
                                                       dict({"strength": 1e6}, **extra))])
        rows = {}
        for label in ("bullet", "box3d"):
            sop = (bullet_sop if label == "bullet" else solver_sop)(f"cage_{case}_{label}", geometry=pieces,
                                                                    constraints=lines, collision=ground)
            set_parm(sop, ["doage" if label == "bullet" else "enableaging"], 1)

            def sample(s, f):
                geo = s.geometry(1)
                return [round(p.attribValue("age"), 4) if geo.findPrimAttrib("age") else None for p in geo.prims()]

            track = play(sop, 12, sample)
            rows[label] = {f: track[f] for f in (1, 2, 3, 8, 9, 12)}
        results.append(Result("solver_sop_constraint_aging_bullet",
                              Result.PASS if rows["box3d"] == rows["bullet"] and rows["box3d"][12] == [0.4583] else Result.FAIL,
                              f"constraint {case}, age by frame: Box3D {rows['box3d']}, Bullet {rows['bullet']}"))
    return results


def test_solver_sop_keep_broken_bullet():
    """Export Broken Constraints, against the RBD Bullet Solver SOP, on the scene of solver_sop_keep_broken (a
    glued pair dropped on the ground, Glue far too weak to hold the landing): with it off and on, the number of
    constraint primitives and of those in the `broken` group on frame 12 are the same in both."""
    pieces, names = packed_boxes("sop_broken_b_pieces", [{"size": (1, 1, 1), "center": (0, 2, 0), "attrs": {"active": 1}},
                                                         {"size": (1, 1, 1), "center": (0, 1, 0), "attrs": {"active": 1}}])
    ground, _ = packed_boxes("sop_broken_b_ground", [GROUND])
    lines = constraint_lines("sop_broken_b_network",
                             [(names[0], (0, 1.5, 0), names[1], (0, 1.5, 0), "Glue", {"strength": 1e-6})])
    results = []
    for keep in (0, 1):
        sops = _both_sops(f"sop_keep_broken_b{keep}", geometry=pieces, constraints=lines, collision=ground)
        set_parm(sops["box3d"], ["constraint_keepbroken"], keep)
        set_parm(sops["bullet"], ["constraint_keepbroken"], keep)

        def sample(s, f):
            if f != 12:
                return None
            con = s.geometry(1)
            grp = con.findPrimGroup("broken")
            return len(con.prims()), len(grp.prims()) if grp else 0

        got = {kind: play(sop, 12, sample)[12] for kind, sop in sops.items()}
        results.append(Result("solver_sop_keep_broken_bullet", Result.PASS if got["box3d"] == got["bullet"] else Result.FAIL,
                              f"Export Broken Constraints {keep}: (constraints, broken) on frame 12 Box3D "
                              f"{got['box3d']}, Bullet {got['bullet']}"))
    return results


def _world_scale_parms(scale):
    """The Solver SOP parameters for World Scale `scale` (off at 1)."""
    return {"usescale": 1, "scale": scale} if scale != 1.0 else {}


def _break_impact_held(kind, threshold, tag, strength=1e12, scale_by_strength=False, from_frame=None, scale=1.0):
    """Whether a SideFX Glue pair (Strength 1e12: it cannot break by itself) landing from 3 holds with an Impact
    Threshold of `threshold` on the Break Thresholds of the Box3D Solver SOP ("box3d") or the RBD Bullet Solver SOP
    ("bullet"): the constraint primitives left on frame 48. `strength`: the Glue's own (a line attribute);
    `scale_by_strength`: Scale by Attribute, the attribute `strength`; `from_frame`: the From Frame; `scale`: World Scale."""
    parms = dict(_world_scale_parms(scale), constraint_impactthreshold1=threshold)
    if from_frame is not None:
        parms.update({"constraint_usefromframe1": 1, "constraint_fromframe1": from_frame})
    if scale_by_strength:
        parms.update({"constraint_scaleimpact1": 1, "constraint_impactattrib1": "strength"})
    return _first_break(kind, tag, "Glue", ((0.5, 3, 0), (0.5, 3, 0)), hang={}, enable=("impact",), parms=parms,
                        line_attrs={"strength": strength}, frames=48, centers=((0, 3, 0), (1, 3, 0)), fixed=False,
                        ground=True) is None


def test_solver_sop_break_impact_bullet():
    """Break Thresholds, Impact Threshold (the Constraints tab), against the RBD Bullet Solver SOP: a glued pair
    landing from 3 breaks with a threshold of 5000 and holds with 2e6 in both; the threshold at which it stops
    breaking is found by bisection in each and must agree within a factor of 2. A threshold scaled by the
    `strength` attribute (Scale by Attribute) breaks a pair of Strength 1e7 (too strong to break itself) with a
    threshold of 0.001 and not with one of 0.1, in both. From Frame 100 holds the pair through frame 48, in both."""
    runs = iter(range(1000))
    tag = lambda: f"sop_break_{next(runs)}"  # noqa: E731
    problems, found = [], {}
    for kind in ("box3d", "bullet"):
        if _break_impact_held(kind, 5000.0, tag()):
            problems.append(f"{kind} held with a threshold of 5000")
        if not _break_impact_held(kind, 2e6, tag()):
            problems.append(f"{kind} broke with a threshold of 2e6")
        lo, hi = 5000.0, 2e6  # lo breaks it, hi holds it
        for _ in range(8):
            mid = (lo * hi) ** 0.5
            if _break_impact_held(kind, mid, tag()):
                hi = mid
            else:
                lo = mid
        found[kind] = hi
    ratio = found["bullet"] / found["box3d"]
    if not 0.5 <= ratio <= 2.0:
        problems.append(f"the thresholds differ by {ratio:.2f}x")
    for kind in ("box3d", "bullet"):  # From Frame 100: nothing breaks within the 48 frames played
        if not _break_impact_held(kind, 5000.0, tag(), from_frame=100):
            problems.append(f"{kind} broke before From Frame 100")
    for kind in ("box3d", "bullet"):  # Scale by Attribute: threshold x strength (1e7, too strong to break by itself)
        if _break_impact_held(kind, 0.001, tag(), strength=1e7, scale_by_strength=True):
            problems.append(f"{kind} held with a threshold of 0.001 x strength 1e7")
        if not _break_impact_held(kind, 0.1, tag(), strength=1e7, scale_by_strength=True):
            problems.append(f"{kind} broke with a threshold of 0.1 x strength 1e7")
    return [Result("solver_sop_break_impact_bullet", Result.FAIL if problems else Result.PASS,
                   f"pair stops breaking at an Impact Threshold of {found['box3d']:.0f} (Box3D) and "
                   f"{found['bullet']:.0f} (Bullet), Bullet / Box3D {ratio:.2f}" +
                   (f"; PROBLEMS: {'; '.join(problems)}" if problems else ""))]


def _survivors(kind, tag, count, parms, frames=8):
    """How many of `count` Hard lines are left after `frames` frames on the Box3D Solver SOP ("box3d") or the RBD Bullet
    Solver SOP ("bullet") with only the Distance Threshold on and `parms` set: each line holds a fixed box over a free
    one (5 apart from the next pair), its anchors 2 apart."""
    boxes = []
    for i in range(count):
        boxes += [{"size": (1, 1, 1), "center": (5 * i, 4, 0), "attrs": {"active": 0}},
                  {"size": (1, 1, 1), "center": (5 * i, 2, 0), "attrs": {"active": 1}}]
    pieces, pnames = packed_boxes(f"{tag}_pieces", boxes)
    lines = constraint_lines(f"{tag}_network", [(pnames[2 * i], (5 * i, 3.5, 0), pnames[2 * i + 1], (5 * i, 1.5, 0), "Hard",
                                                  HARD_HOLDS) for i in range(count)])
    sop = (solver_sop if kind == "box3d" else bullet_sop)(f"{tag}_{kind}", geometry=pieces, constraints=lines)
    set_parm(sop, ["enable_constraintbreaks"], 1)
    set_parm(sop, ["constraint_names1"], "Hard")
    for key in ("angle", "distance", "impact", "torque"):
        set_parm(sop, [f"constraint_use{key}1"], 1 if key == "distance" else 0)
    for name, value in parms.items():
        set_parm(sop, [name], value)
    return play(sop, frames, lambda s, f: len(s.geometry(1).prims()))[frames]


def test_solver_sop_break_variance_bullet():
    """Break Thresholds, Variance, against the RBD Bullet Solver SOP: 24 Hard constraints whose anchors start 2 apart with a
    Distance Threshold that has a Variance (each constraint's threshold times a number of its own from 1 - Variance to
    1 + Variance). A range wholly below the distance breaks every constraint (threshold 0.5, Variance 0.2), one wholly
    above it none (threshold 50, Variance 0.9) and one across it some but not all (threshold 2, Variance 0.9), in both. How
    many break is not compared (each draws its own numbers), only that it is some but not all."""
    count = 24
    problems, rows = [], []
    for threshold, variance, want in ((0.5, 0.2, "all"), (50.0, 0.9, "none"), (2.0, 0.9, "some")):
        left = {}
        for kind in ("box3d", "bullet"):
            parms = {"constraint_distancethreshold1": threshold, "constraint_usedistancevar1": 1,
                     "constraint_distancevar1": variance}
            left[kind] = _survivors(kind, f"sop_var_{kind}_{int(threshold * 10)}", count, parms)
            ok = {"all": left[kind] == 0, "none": left[kind] == count, "some": 0 < left[kind] < count}[want]
            if not ok:
                problems.append(f"{kind} with a threshold of {threshold} and Variance {variance}: {left[kind]} of "
                                f"{count} left, expected {want} broken")
        rows.append(f"threshold {threshold} Variance {variance}: left of {count} (Box3D / Bullet) "
                    f"{left['box3d']} / {left['bullet']}")
    return [Result("solver_sop_break_variance_bullet", Result.FAIL if problems else Result.PASS,
                   "; ".join(rows) + (f"; PROBLEMS: {'; '.join(problems)}" if problems else ""))]


def test_solver_sop_break_scale_bullet():
    """Break Thresholds with World Scale, against the RBD Bullet Solver SOP at the same World Scale (10 and 0.1): the
    Distance and Impact Thresholds are in scene units (the solver takes them times World Scale), so a Hard constraint 2
    apart breaks within 8 frames with a Distance Threshold of 0.2 and holds with 50, and a glued pair landing from 3
    breaks with an Impact Threshold of 5000 and holds with 2e6, in both. The Distance one goes on frames at most 1
    apart. A Variance of 0.9 on a threshold of 2 breaks some of 24 constraints and not all, in both."""
    problems, rows = [], []
    for k in (10.0, 0.1):
        tag = str(k).replace(".", "_")
        world = _world_scale_parms(k)
        for thr, want_break in ((0.2, True), (50.0, False)):
            gone = {kind: _first_break(kind, f"sop_scale_distance_{kind}{tag}_{int(thr * 10)}", "Hard",
                                       ((0, 3.5, 0), (0, 1.5, 0)), enable=("distance",), names="Hard", frames=8,
                                       parms=dict(world, constraint_distancethreshold1=thr))
                    for kind in ("box3d", "bullet")}
            rows.append(f"World Scale {k:g} Distance {thr}: gone on frame {gone['box3d']} / {gone['bullet']}")
            for kind, f in gone.items():
                if (f is not None) != want_break:
                    problems.append(f"{kind} at World Scale {k:g} with a Distance Threshold of {thr}: gone on {f}")
            if want_break and None not in gone.values() and abs(gone["box3d"] - gone["bullet"]) > 1:
                problems.append(f"World Scale {k:g} Distance {thr}: gone on {gone['box3d']} / {gone['bullet']}")
        for thr, want_break in ((5000.0, True), (2e6, False)):
            held = {kind: _break_impact_held(kind, thr, f"sop_scale_impact_{kind}{tag}_{int(thr)}", scale=k)
                    for kind in ("box3d", "bullet")}
            rows.append(f"World Scale {k:g} Impact {thr:g}: held (Box3D / Bullet) {held['box3d']} / {held['bullet']}")
            for kind, h in held.items():
                if h == want_break:
                    problems.append(f"{kind} at World Scale {k:g} with an Impact Threshold of {thr:g}: "
                                    f"{'held' if h else 'broke'}")
        left = {kind: _survivors(kind, f"sop_scale_var_{kind}{tag}", 24,
                                 dict(world, constraint_distancethreshold1=2.0, constraint_usedistancevar1=1,
                                      constraint_distancevar1=0.9)) for kind in ("box3d", "bullet")}
        rows.append(f"World Scale {k:g} Variance 0.9: left of 24 (Box3D / Bullet) {left['box3d']} / {left['bullet']}")
        for kind, n in left.items():
            if not 0 < n < 24:
                problems.append(f"{kind} at World Scale {k:g} with Variance 0.9: {n} of 24 left")
    return [Result("solver_sop_break_scale_bullet", Result.FAIL if problems else Result.PASS,
                   "; ".join(rows) + (f"; PROBLEMS: {'; '.join(problems)}" if problems else ""))]


def _first_break(kind, tag, cname, anchors, hang=None, enable=(), parms=None, names="Glue", line_attrs=None, frames=24,
                 centers=((0, 4, 0), (0, 2, 0)), fixed=True, ground=False, animate=None):
    """The first frame on which a two-piece scene (a fixed box over a free one, 2 apart) has no constraint left on
    the Break Thresholds of the Box3D Solver SOP ("box3d") or the RBD Bullet Solver SOP ("bullet"), None if it
    holds for `frames`. `anchors`: the two line points; `hang`: the free box's point attributes; `enable`: the
    thresholds to turn on (`parms` sets their values and the rest); every other one is off. `centers`: the boxes'
    centres; `fixed`: the first box is fixed; `ground`: a ground plane under them. A Hard line gets HARD_HOLDS."""
    line_attrs = dict(HARD_HOLDS if cname == "Hard" else {}, **(line_attrs or {}))
    pieces, pnames = packed_boxes(f"{tag}_pieces", [{"size": (1, 1, 1), "center": centers[0], "attrs": {"active": 0 if fixed else 1}},
                                                    {"size": (1, 1, 1), "center": centers[1],
                                                     "attrs": dict(hang or {}, active=1)}])
    collision = packed_boxes(f"{tag}_ground", [GROUND])[0] if ground else None
    lines = constraint_lines(f"{tag}_network", [(pnames[0], anchors[0], pnames[1], anchors[1], cname, line_attrs)])
    if animate:  # VEX run over the constraint lines every frame
        lines = append_sop(lines, "attribwrangle", lambda n: (set_parm(n, ["class"], "primitive"),
                                                              set_parm(n, ["snippet"], animate)))
    inputs = {"collision": collision} if ground else {}
    sop = (solver_sop if kind == "box3d" else bullet_sop)(f"{tag}_{kind}", geometry=pieces, constraints=lines,
                                                          **inputs)
    set_parm(sop, ["enable_constraintbreaks"], 1)
    set_parm(sop, ["constraint_names1"], names)
    for key in ("angle", "distance", "force", "impact", "torque"):
        set_parm(sop, [f"constraint_use{key}1"], 1 if key in enable else 0)
    for name, value in (parms or {}).items():
        set_parm(sop, [name], value)
    gone = []
    play(sop, frames, lambda s, f: None if s.geometry(1).prims() else gone.append(f))
    keep_scene()
    for node in [n for n in hou.node("/obj").children() if n.name().startswith(tag)]:
        node.destroy()
    return gone[0] if gone else None


# Break Thresholds scenes on the Box3D Solver SOP alone: a fixed box over a free one on a line `cname` (anchors together,
# so a Soft line has Rest Length 0), the free box set by `hang`, and the thresholds' peak readings in them (frames 2 to 16).
# key: (Constraint Names, free box's attributes, line attributes, frames, the reading's peak)
BREAK_SCENES = {
    "force": ("Hard", {}, {}, 8, 9806.65),
    "angle": ("Soft", {"w": (0, 0, 6)}, {"restlength": 0.0}, 16, 0.377),
    "torque": ("Soft", {"w": (0, 0, 6)}, {"restlength": 0.0}, 16, 2283.0),
}


def _destroy(tag):
    keep_scene()
    for node in [n for n in hou.node("/obj").children() if n.name().startswith(tag)]:
        node.destroy()


def _variance_survivors(tag, key, count, threshold, variance):
    """How many of `count` lines are left at the end of BREAK_SCENES[key] (impact: Glue pairs of Strength 1e12 landing from
    3 on a ground, 48 frames) with only that Threshold on, with `variance` on it: one scene of `count` copies, each 5 apart
    (3 apart landing)."""
    if key == "impact":
        cname, frames, spacing = "Glue", 48, 3
        boxes = []
        for i in range(count):
            boxes += [{"size": (1, 1, 1), "center": (spacing * i, 3, 0), "attrs": {"active": 1}},
                      {"size": (1, 1, 1), "center": (spacing * i + 1, 3, 0), "attrs": {"active": 1}}]
        pieces, pnames = packed_boxes(f"{tag}_pieces", boxes)
        lines = constraint_lines(f"{tag}_network", [(pnames[2 * i], (spacing * i + 0.5, 3, 0), pnames[2 * i + 1],
                                                      (spacing * i + 0.5, 3, 0), "Glue", {"strength": 1e12})
                                                     for i in range(count)])
        wide = dict(GROUND, size=(spacing * count + 20, 1, 20), center=(spacing * count / 2, -0.5, 0))
        collision = packed_boxes(f"{tag}_ground", [wide])[0]
    else:
        cname, hang, line_attrs, frames, _ = BREAK_SCENES[key]
        spacing = 5
        boxes = []
        for i in range(count):
            boxes += [{"size": (1, 1, 1), "center": (spacing * i, 4, 0), "attrs": {"active": 0}},
                      {"size": (1, 1, 1), "center": (spacing * i, 2, 0), "attrs": dict(hang, active=1)}]
        pieces, pnames = packed_boxes(f"{tag}_pieces", boxes)
        attrs = dict(HARD_HOLDS if cname == "Hard" else {}, **line_attrs)
        lines = constraint_lines(f"{tag}_network", [(pnames[2 * i], (spacing * i, 3.5, 0), pnames[2 * i + 1],
                                                      (spacing * i, 3.5, 0), cname, attrs) for i in range(count)])
        collision = None
    sop = solver_sop(f"{tag}_sop", geometry=pieces, constraints=lines, collision=collision)
    set_parm(sop, ["enable_constraintbreaks"], 1)
    set_parm(sop, ["constraint_names1"], cname)
    for other in ("angle", "distance", "force", "impact", "torque"):
        set_parm(sop, [f"constraint_use{other}1"], 1 if other == key else 0)
    for name, value in {f"constraint_{key}threshold1": threshold, f"constraint_use{key}var1": 1,
                        f"constraint_{key}var1": variance}.items():
        set_parm(sop, [name], value)
    left = play(sop, frames, lambda s, f: len(s.geometry(1).prims()))[frames]
    _destroy(tag)
    return left


def test_solver_sop_break_variance_keys():
    """Break Thresholds, Variance on the Force, Angle, Torque and Impact Thresholds (the Distance one is
    `solver_sop_break_variance_bullet`'s): 24 lines (12 landing Glue pairs for Impact) read the same value, and each
    threshold is scaled by a number of its own from 1 - Variance to 1 + Variance. A range wholly below the reading breaks
    every line (0.4 times the peak reading, Variance 0.2), one wholly above it none (1000 times the peak, Variance 0.5) and one across it some but not all (the peak, Variance 0.9). The peaks: a Hard line holding
    a 1000 kg box reads 9806.65 N, a Soft one on a box spinning at 6 rad/s 0.377 rad and 2283 N m, Glue pairs landing 19300."""
    peaks = {key: scene[4] for key, scene in BREAK_SCENES.items()}
    peaks["impact"] = 19300.0
    cases = (("all", 0.4, 0.2), ("none", 1000.0, 0.5), ("some", 1.0, 0.9))
    results = []
    for key, peak in peaks.items():
        count = 12 if key == "impact" else 24
        left = {}
        for label, scale, variance in cases:
            left[label] = _variance_survivors(f"sop_vark_{key}_{label}", key, count, peak * scale, variance)
        ok = left["all"] == 0 and left["none"] == count and 0 < left["some"] < count
        results.append(Result("solver_sop_break_variance_keys", Result.PASS if ok else Result.FAIL,
                              f"{key.capitalize()} Threshold, lines left of {count}: {left['all']} with {peaks[key] * 0.4:g} "
                              f"and Variance 0.2 (expected 0), {left['none']} with {peaks[key] * 1000:g} and 0.5 "
                              f"(expected {count}), {left['some']} with {peaks[key]:g} and 0.9 (expected some)"))
    return results


def test_solver_sop_break_attribute_scaling():
    """Break Thresholds, Scale by Attribute on the Force, Angle and Torque Thresholds (the Impact one is
    `solver_sop_break_impact_bullet`'s): a threshold that breaks a line goes on the same frame (within 1) when it is scaled
    by an attribute (`mult`, here 1) and holds the line for the whole run when the line's attribute is 100."""
    thresholds = {"force": 8000.0, "angle": 0.2, "torque": 1000.0}
    results = []
    for key, threshold in thresholds.items():
        cname, hang, line_attrs, frames, _ = BREAK_SCENES[key]
        if key == "force":  # a Hard line's force never changes: a Soft one's builds up over the run
            cname, line_attrs = "Soft", {"restlength": 0.0}
        gone = {}
        for label, scaled, mult in (("unscaled", 0, 1.0), ("scaled by 1", 1, 1.0), ("scaled by 100", 1, 100.0)):
            parms = {f"constraint_{key}threshold1": threshold, f"constraint_scale{key}1": scaled,
                     f"constraint_{key}attrib1": "mult"}
            gone[label] = _first_break("box3d", f"sop_scalek_{key}_{label.replace(' ', '_')}", cname,
                                       ((0, 3.5, 0), (0, 3.5, 0)), hang=hang, enable=(key,), parms=parms, names=cname,
                                       frames=frames, line_attrs=dict(line_attrs, mult=mult))
        base = gone["unscaled"]
        ok = (base is not None and gone["scaled by 1"] is not None and abs(gone["scaled by 1"] - base) <= 1
              and gone["scaled by 100"] is None)
        results.append(Result("solver_sop_break_attribute_scaling", Result.PASS if ok else Result.FAIL,
                              f"{key.capitalize()} Threshold {threshold:g}, gone on frame: {base} unscaled, "
                              f"{gone['scaled by 1']} scaled by an attribute of 1 (expected within 1 of it), "
                              f"{gone['scaled by 100']} scaled by 100 (expected none)"))
    return results


def test_solver_sop_break_relative_from_frame():
    """Break Thresholds, From Frame with Relative to Start Frame: a Hard line whose anchors are 2 apart, Distance Threshold
    0.2 (it would go on the first frame), with From Frame 5 goes on frame 5 or 6, also with a Start Frame of 3, and with
    Relative to Start Frame and a Start Frame of 3 on frame 8 or 9."""
    results = []
    for label, start, relative, want in (("Start Frame 1", 1, 0, 5), ("Start Frame 3", 3, 0, 5),
                                         ("Start Frame 3, relative", 3, 1, 8)):
        parms = {"constraint_distancethreshold1": 0.2, "constraint_usefromframe1": 1, "constraint_fromframe1": 5,
                 "constraint_relfromframe1": relative, "startframe": start}
        gone = _first_break("box3d", f"sop_relfrom_{start}{relative}", "Hard", ((0, 3.5, 0), (0, 1.5, 0)),
                            enable=("distance",), parms=parms, names="Hard", frames=16)
        results.append(Result("solver_sop_break_relative_from_frame",
                              Result.PASS if gone is not None and want <= gone <= want + 1 else Result.FAIL,
                              f"From Frame 5, {label}: gone on frame {gone} (expected {want} or {want + 1})"))
    return results


def test_solver_sop_break_atframe_bullet():
    """Break Thresholds, At Frame, against the RBD Bullet Solver SOP: a Glue too strong to break (Strength 1e12) with no
    threshold on goes at Frame 5 in both: the frame it is gone on differs by at most 1. Relative to Start Frame
    with a Start Frame of 3 moves that to 8. Nothing breaks before."""
    problems = []
    got = {}
    for kind in ("box3d", "bullet"):
        for rel, at in ((0, 5), (1, 5)):
            parms = {"constraint_useatframe1": 1, "constraint_atframe1": at, "constraint_relatframe1": rel}
            if rel:
                parms["startframe"] = 3
            got[kind, rel] = _first_break(kind, f"sop_atframe_{kind}{rel}", "Glue", ((0, 3.5, 0), (0, 3.5, 0)),
                                          parms=parms, line_attrs={"strength": 1e12})
    for rel, want in ((0, 5), (1, 8)):
        for kind in ("box3d", "bullet"):
            f = got[kind, rel]
            if f is None or not want <= f <= want + 1:
                problems.append(f"{kind} (relative {rel}) went on frame {f}, expected {want}")
    return [Result("solver_sop_break_atframe_bullet", Result.FAIL if problems else Result.PASS,
                   f"gone on frame (Box3D / Bullet): At Frame 5 {got['box3d', 0]} / {got['bullet', 0]}, relative to "
                   f"Start Frame 3 {got['box3d', 1]} / {got['bullet', 1]}" +
                   (f"; PROBLEMS: {'; '.join(problems)}" if problems else ""))]


def _break_to_next(tag, cname, names, line_attrs, anchors, frames):
    """A fixed box over a free one joined by a `cname` line with `line_attrs` (a next constraint among them) on the Box3D
    Solver SOP, Break Thresholds At Frame 5 in Switch to Next Constraint mode: (the line's attributes, the free box's
    position) on the last of `frames`."""
    pieces, pnames = packed_boxes(f"{tag}_pieces", [{"size": (1, 1, 1), "center": (0, 4, 0), "attrs": {"active": 0}},
                                                    {"size": (1, 1, 1), "center": (0, 2, 0), "attrs": {"active": 1}}])
    lines = constraint_lines(f"{tag}_network", [(pnames[0], anchors[0], pnames[1], anchors[1], cname, line_attrs)])
    sop = solver_sop(f"{tag}_sop", geometry=pieces, constraints=lines)
    set_parm(sop, ["enable_constraintbreaks"], 1)
    set_parm(sop, ["constraint_names1"], names)
    for key in ("angle", "distance", "impact", "torque"):
        set_parm(sop, [f"constraint_use{key}1"], 0)
    for name, value in {"constraint_useatframe1": 1, "constraint_atframe1": 5, "constraint_mode1": 1}.items():
        set_parm(sop, [name], value)

    def sample(s, f):
        if f != frames:
            return None
        con = s.geometry(1)
        prim = con.prims()[0] if con.prims() else None
        attrs = {a.name(): prim.attribValue(a.name()) for a in con.primAttribs()} if prim is not None else {}
        return attrs, named_positions(s.geometry(0)).get(pnames[1])

    return play(sop, frames, sample)[frames]


def test_solver_sop_break_next_settings():
    """The Solver SOP's break wrangle (Break Thresholds, At Frame 5, Switch to Next Constraint) gives a switching
    constraint its next settings: a Weld with next_constraint_name Spherical, next_enable_cone_limit 1 and
    next_cone_angle 0.25 is a Spherical line with enable_cone_limit 1 and cone_angle 0.25 once it has switched, and
    the next attributes are "not set" again."""
    attrs, _ = _break_to_next("sop_next_settings", "Weld", "Weld",
                              {"next_constraint_name": "Spherical", "next_enable_cone_limit": 1,
                               "next_cone_angle": 0.25}, ((0, 3.5, 0), (0, 3.5, 0)), 8)
    ok = (attrs.get("constraint_name") == "Spherical" and attrs.get("enable_cone_limit") == 1
          and close(attrs.get("cone_angle", -1.0), 0.25, 1e-4) and attrs.get("next_enable_cone_limit", 0) < 0
          and attrs.get("next_cone_angle", 0.0) <= -3.0e38 and not attrs.get("next_constraint_name"))
    return [Result("solver_sop_break_next_settings", Result.PASS if ok else Result.FAIL,
                   f"line attributes on frame 8: { {k: attrs.get(k) for k in ('constraint_name', 'enable_cone_limit', 'cone_angle', 'next_enable_cone_limit', 'next_cone_angle', 'next_constraint_name')} } "
                   f"(expected Spherical, 1, 0.25 and the next ones cleared)")]


def _hanging_force():
    """The force a Hard constraint reads on a box hanging 2 below a fixed one (its anchors together, between them) in
    the Box3D Solver SOP, with no thresholds on: the last of 8 frames."""
    pieces, pnames = packed_boxes("sop_force_probe_pieces",
                                  [{"size": (1, 1, 1), "center": (0, 4, 0), "attrs": {"active": 0}},
                                   {"size": (1, 1, 1), "center": (0, 2, 0), "attrs": {"active": 1}}])
    lines = constraint_lines("sop_force_probe_network", [(pnames[0], (0, 3.5, 0), pnames[1], (0, 3.5, 0), "Hard", {})])
    sop = solver_sop("sop_force_probe", geometry=pieces, constraints=lines)
    set_parm(sop, ["enable_constraintbreaks"], 0)

    def force(s, f):
        geo = s.geometry(1)
        return geo.prims()[0].attribValue("force") if geo.prims() and geo.findPrimAttrib("force") else None

    reading = play(sop, 8, force)
    keep_scene()
    for node in [n for n in hou.node("/obj").children() if n.name().startswith("sop_force_probe")]:
        node.destroy()
    return reading[8]


def test_solver_sop_break_force_bullet():
    """Break Thresholds, Force Threshold, against the RBD Bullet Solver SOP: a Soft constraint (Rest Length 0, anchors
    together) holding a box that hangs 2 below a fixed one reads the same force in both (about 4200 N on frame 2,
    11000 N at its peak), so the frame it goes on at thresholds of 5000, 8000 and 10500 agrees within 1 frame, and
    one of 12000 holds for 16 frames in both. Also at World Scale 0.1 and 10 (the threshold is in scene units, times
    World Scale). A Hard constraint, whose force Bullet reads as 0, breaks in Box3D alone with a threshold of a third
    of the box's weight and holds with three times it."""
    problems, rows = [], []
    for k in (1.0, 0.1, 10.0):
        tag = str(k).replace(".", "_")
        for thr in (5000.0, 8000.0, 10500.0, 12000.0):
            gone = {kind: _first_break(kind, f"sop_force_{kind}{tag}_{int(thr)}", "Soft", ((0, 3.5, 0), (0, 3.5, 0)),
                                       hang={}, enable=("force",), names="Soft", frames=16, line_attrs={"restlength": 0.0},
                                       parms=dict(_world_scale_parms(k), constraint_forcethreshold1=thr))
                    for kind in ("box3d", "bullet")}
            a, b = gone["box3d"], gone["bullet"]
            rows.append(f"scale {k}, {thr:.0f}: {a} / {b}")
            if (a is None) != (b is None) or (a is not None and abs(a - b) > 1) or (thr == 12000.0) != (a is None):
                problems.append(f"scale {k}, threshold {thr:.0f}: {a} / {b}")
    weight = _hanging_force()
    if not weight or weight <= 0.0:
        problems.append(f"the Hard constraint reads a force of {weight}")
    else:
        for factor, want_break in ((0.3, True), (3.0, False)):
            f = _first_break("box3d", f"sop_force_hard_{int(factor * 10)}", "Hard", ((0, 3.5, 0), (0, 3.5, 0)),
                             enable=("force",), names="Hard", frames=8, parms={"constraint_forcethreshold1": weight * factor})
            rows.append(f"Hard {factor} x weight {weight:.0f}: {f}")
            if (f is not None) != want_break:
                problems.append(f"Hard with {factor} x weight: {f}")
    return [Result("solver_sop_break_force_bullet", Result.FAIL if problems else Result.PASS,
                   "gone on frame (Box3D / Bullet): " + "; ".join(rows)
                   + (f"; PROBLEMS: {'; '.join(problems)}" if problems else ""))]


def test_solver_sop_break_group():
    """Break Thresholds, Group, against the RBD Bullet Solver SOP: two glued pairs (lines tagged 1 and 2, Strength
    1e12) with At Frame 3 on one entry take only the lines in its Group on frame 3, in both: empty and `*` take both,
    `@tag==2` and `@tag==1` take one, `@tag>5` neither, `0` the first primitive. Each change is made after the last
    run, with no reset."""
    def build(kind):
        boxes = []
        for i in range(2):
            x = 5.0 * i
            boxes += [{"size": (1, 1, 1), "center": (x, 4, 0), "attrs": {"active": 0}},
                      {"size": (1, 1, 1), "center": (x, 2, 0), "attrs": {"active": 1}}]
        pieces, names = packed_boxes(f"sop_break_group_{kind}_pieces", boxes)
        lines = constraint_lines(f"sop_break_group_{kind}_network",
                                 [(names[2 * i], (5.0 * i, 3.5, 0), names[2 * i + 1], (5.0 * i, 3.5, 0), "Glue",
                                   {"strength": 1e12, "tag": i + 1}) for i in range(2)])
        sop = (solver_sop if kind == "box3d" else bullet_sop)(f"sop_break_group_{kind}", geometry=pieces,
                                                              constraints=lines)
        set_parm(sop, ["enable_constraintbreaks"], 1)
        set_parm(sop, ["constraint_names1"], "Glue")
        for key in ("angle", "distance", "force", "impact", "torque"):
            set_parm(sop, [f"constraint_use{key}1"], 0)
        set_parm(sop, ["constraint_useatframe1"], 1)
        set_parm(sop, ["constraint_atframe1"], 3)
        return sop

    def remaining(sop, group):
        """The tags of the lines left on frame 8."""
        set_parm(sop, ["constraint_group1"], group)

        def tags(s, f):
            geo = s.geometry(1)
            if geo.findPrimAttrib("tag") is None:
                return None if geo.prims() else set()
            return {p.attribValue("tag") for p in geo.prims()}

        return play(sop, 8, tags)[8]

    problems, rows = [], []
    sops = {kind: build(kind) for kind in ("box3d", "bullet")}
    for group, want in (("", set()), ("*", set()), ("@tag==2", {1}), ("@tag==1", {2}), ("@tag>5", {1, 2}),
                        ("0", {2})):
        got = {kind: remaining(sop, group) for kind, sop in sops.items()}
        rows.append(f"'{group}': {sorted(got['box3d'] or [])} / {sorted(got['bullet'] or [])}")
        for kind, tags in got.items():
            if tags != want:
                problems.append(f"{kind} with group '{group}' kept {tags}, expected {want}")
    keep_scene()
    return [Result("solver_sop_break_group", Result.FAIL if problems else Result.PASS,
                   "lines kept (Box3D / Bullet): " + "; ".join(rows)
                   + (f"; PROBLEMS: {'; '.join(problems)}" if problems else ""))]


def test_solver_sop_break_names_match():
    """Break Thresholds match constraint names exactly or as patterns: on one Solver SOP with a Glue line, At Frame 5
    takes it when an entry names it (alone, after a name that is not there, as a pattern, in the second entry), and
    leaves it for other or no names. Each change is made after the last run, with no reset (a changed entry resets the
    simulation). A Weld line the first entry switches to Spherical on frame 5 is taken by the second on frame 8."""
    def build(tag, cname, attrs):
        pieces, names = packed_boxes(f"{tag}_pieces", [{"size": (1, 1, 1), "center": (0, 4, 0), "attrs": {"active": 0}},
                                                       {"size": (1, 1, 1), "center": (0, 2, 0), "attrs": {"active": 1}}])
        lines = constraint_lines(f"{tag}_network", [(names[0], (0, 3.5, 0), names[1], (0, 3.5, 0), cname, attrs)])
        sop = solver_sop(f"{tag}_sop", geometry=pieces, constraints=lines)
        set_parm(sop, ["breaks"], 2)
        for i, frame in ((1, 5), (2, 8)):
            for key in ("angle", "distance", "impact", "torque"):
                set_parm(sop, [f"constraint_use{key}{i}"], 0)
            set_parm(sop, [f"constraint_useatframe{i}"], 1)
            set_parm(sop, [f"constraint_atframe{i}"], frame)
        return sop

    def gone(sop, names1, names2):
        """The first frame without the line."""
        set_parm(sop, ["constraint_names1"], names1)
        set_parm(sop, ["constraint_names2"], names2)
        frames = play(sop, 10, lambda s, f: len(s.geometry(1).prims()))
        return next((f for f in sorted(frames) if not frames[f]), None)

    problems, got = [], []
    glue = build("sop_break_match", "Glue", {"strength": 1e12})
    for names1, names2, want in (("Soft Hard", "", None), ("Hard Glue", "", 5), ("", "", None), ("Hard", "Glue", 8),
                                 ("Hard", "Soft", None), ("Gl*", "", 5)):
        frame = gone(glue, names1, names2)
        got.append(f"'{names1}' / '{names2}': {frame}")
        if (frame is None) != (want is None) or (want and not want <= frame <= want + 1):
            problems.append(f"'{names1}' / '{names2}' went on frame {frame}, expected {want}")
    weld = build("sop_break_match_next", "Weld", {"next_constraint_name": "Spherical"})
    set_parm(weld, ["constraint_mode1"], 1)
    frame = gone(weld, "Weld", "Spherical")
    got.append(f"switched: {frame}")
    if frame is None or not 8 <= frame <= 9:
        problems.append(f"the switched line went on frame {frame}, expected 8")
    return [Result("solver_sop_break_names_match", Result.FAIL if problems else Result.PASS,
                   "gone on frame " + ", ".join(got) + (f"; PROBLEMS: {'; '.join(problems)}" if problems else ""))]


def test_solver_sop_next_constraint_type():
    """next_constraint_type reaches a SideFX-typed line. A SideFX Hard line holding a box by an anchor 1 beside its centre
    (constraint_type all: rigid) breaks at frame 5 and switches to Hard again. With next_constraint_type position it
    is made as a position-only joint, so the box swings about the anchor and ends further along x (1.7 against 1.0);
    with next_constraint_type all it stays rigid. The line has the next type afterwards (without one the type is cleared,
    which reads as position, as in Bullet)."""
    anchors = ((1, 3.5, 0), (1, 3.5, 0))
    base = {"constraint_type": "all", "next_constraint_name": "Hard"}
    swung_attrs, swung = _break_to_next("sop_next_type_a", "Hard", "Hard", dict(base, next_constraint_type="position"),
                                        anchors, 16)
    held_attrs, held = _break_to_next("sop_next_type_b", "Hard", "Hard", dict(base, next_constraint_type="all"), anchors,
                                      16)
    ok = (swung is not None and held is not None and swung[0] - held[0] > 0.3
          and swung_attrs.get("constraint_type") == "position" and not swung_attrs.get("next_constraint_type"))
    return [Result("solver_sop_next_constraint_type", Result.PASS if ok else Result.FAIL,
                   f"box centre x on frame 16 with next_constraint_type position {swung[0] if swung else None} "
                   f"(expected more than 0.3 above the held one: swung), with all {held[0] if held else None} (held); "
                   f"constraint_type after the switch {swung_attrs.get('constraint_type')!r}, "
                   f"next_constraint_type {swung_attrs.get('next_constraint_type')!r}")]


def test_solver_sop_break_distance_bullet():
    """Break Thresholds, Distance Threshold, against the RBD Bullet Solver SOP: a Hard constraint whose anchors start
    2 apart breaks within 8 frames with a threshold of 0.2 and holds for 8 frames with one of 50, in both: the
    threshold compares the anchors' distance, beyond the constraint's Rest Length."""
    problems, rows = [], []
    for kind in ("box3d", "bullet"):
        for thr, want_break in ((0.2, True), (50.0, False)):
            f = _first_break(kind, f"sop_distance_{kind}{int(thr * 10)}", "Hard", ((0, 3.5, 0), (0, 1.5, 0)),
                             enable=("distance",), parms={"constraint_distancethreshold1": thr}, names="Hard", frames=8)
            rows.append(f"{kind} {thr}: {f}")
            if (f is not None) != want_break:
                problems.append(f"{kind} with a threshold of {thr}: gone on {f}")
    return [Result("solver_sop_break_distance_bullet", Result.FAIL if problems else Result.PASS,
                   f"gone on frame: {', '.join(rows)}" + (f"; PROBLEMS: {'; '.join(problems)}" if problems else ""))]


def test_solver_sop_break_attrib_update_bullet():
    """Break Thresholds, Update from Input, against the RBD Bullet Solver SOP: a Hard constraint 2 apart with a
    Distance Threshold of 0.2 scaled by an attribute (`mystr`) that is 1000 until frame 5 and 1 from frame 6 on the
    Constraints input. With Update from Input off the value it had when the constraint was made counts, so it holds;
    on, the live value counts and it breaks soon after frame 6. The same in both."""
    problems, rows = [], []
    for update in (0, 1):
        got = {}
        for kind in ("box3d", "bullet"):
            got[kind] = _first_break(
                kind, f"sop_update_{kind}{update}", "Hard", ((0, 3.5, 0), (0, 1.5, 0)), enable=("distance",),
                parms={"constraint_distancethreshold1": 0.2, "constraint_scaledistance1": 1,
                       "constraint_distanceattrib1": "mystr", "constraint_distanceattribupdate1": update},
                names="Hard", line_attrs={"mystr": 1000.0}, frames=12, animate="f@mystr = @Frame < 6 ? 1000.0 : 1.0;")
        rows.append(f"Update from Input {update}: Box3D {got['box3d']}, Bullet {got['bullet']}")
        if update == 0 and (got["box3d"] is not None or got["bullet"] is not None):
            problems.append("a constraint broke with Update from Input off")
        if update == 1 and (got["box3d"] is None or got["bullet"] is None or abs(got["box3d"] - got["bullet"]) > 1
                            or got["box3d"] < 6):
            problems.append(f"with it on they went on {got['box3d']} / {got['bullet']}, expected the same frame from 6")
    return [Result("solver_sop_break_attrib_update_bullet", Result.FAIL if problems else Result.PASS,
                   "gone on frame: " + "; ".join(rows) + (f"; PROBLEMS: {'; '.join(problems)}" if problems else ""))]


def test_solver_sop_constraint_updates_bullet():
    """Enable Attribute Update from SOPs and Overwrite with SOP, against the RBD Bullet Solver SOP: the scene of
    solver_sop_break_attrib_update_bullet (a Distance Threshold of 0.2 scaled by `mystr`, 1000 until frame 5 and 1
    from frame 6 on the Constraints input, Update from Input off). Holds with neither; breaks soon after frame 6 with
    Enable Attribute Update from SOPs listing `mystr` or with Overwrite with SOP; holds again when the update's Group
    names no constraint. The same frame in both."""
    base = {"constraint_distancethreshold1": 0.2, "constraint_scaledistance1": 1, "constraint_distanceattrib1": "mystr",
            "constraint_distanceattribupdate1": 0}
    cases = (
        ("neither", {}, False),
        ("update listing mystr", {"enable_constraintupdates": 1, "constraint_attributes": "mystr"}, True),
        ("update listing mystr, group of none", {"enable_constraintupdates": 1, "constraint_attributes": "mystr",
                                                 "constraint_attribgroup": "@constraint_name=Nothing"}, False),
        ("update listing another attribute", {"enable_constraintupdates": 1, "constraint_attributes": "other"}, False),
    )
    problems, rows = [], []
    for i, (label, extra, breaks) in enumerate(cases):
        got = {}
        for kind in ("box3d", "bullet"):
            got[kind] = _first_break(
                kind, f"sop_cupd{i}_{kind}", "Hard", ((0, 3.5, 0), (0, 1.5, 0)), enable=("distance",),
                parms=dict(base, **extra), names="Hard", line_attrs={"mystr": 1000.0}, frames=12,
                animate="f@mystr = @Frame < 6 ? 1000.0 : 1.0;")
        rows.append(f"{label}: Box3D {got['box3d']}, Bullet {got['bullet']}")
        a, b = got["box3d"], got["bullet"]
        if (a is None) != (b is None) or (a is not None and abs(a - b) > 1) or (a is not None) != breaks:
            problems.append(f"{label}: {a} / {b}, expected {'a break from frame 6' if breaks else 'no break'} in both")
    # Overwrite with SOP: the constraints' own `mystr` on frame 9 (1000 when read once, 1 when read again every step)
    pieces, pnames = packed_boxes("sop_reload_pieces", [{"size": (1, 1, 1), "center": (0, 4, 0), "attrs": {"active": 0}},
                                                        {"size": (1, 1, 1), "center": (0, 2, 0), "attrs": {"active": 1}}])
    lines = constraint_lines("sop_reload_net", [(pnames[0], (0, 3.5, 0), pnames[1], (0, 1.5, 0), "Hard",
                                                 dict(HARD_HOLDS, mystr=1000.0))])
    lines = append_sop(lines, "attribwrangle", lambda n: (set_parm(n, ["class"], "primitive"), set_parm(
        n, ["snippet"], "f@mystr = @Frame < 6 ? 1000.0 : 1.0;")))
    for reload in (0, 1):
        seen = {}
        for kind in ("box3d", "bullet"):
            sop = (solver_sop if kind == "box3d" else bullet_sop)(f"sop_reload{reload}_{kind}", geometry=pieces,
                                                                  constraints=lines)
            set_parm(sop, ["enable_constraintbreaks"], 0)  # RBD Bullet Solver's is on by default
            set_parm(sop, ["constraint_reloadfromsops"], reload)
            seen[kind] = play(sop, 9, lambda s, f: [p.attribValue("mystr") for p in s.geometry(1).prims()])[9]
        rows.append(f"Overwrite with SOP {reload}: mystr on frame 9 Box3D {seen['box3d']}, Bullet {seen['bullet']}")
        if seen["box3d"] != seen["bullet"] or seen["box3d"] != [1.0 if reload else 1000.0]:
            problems.append(f"Overwrite with SOP {reload}: {seen['box3d']} / {seen['bullet']}")
    return [Result("solver_sop_constraint_updates_bullet", Result.FAIL if problems else Result.PASS,
                   "gone on frame: " + "; ".join(rows) + (f"; PROBLEMS: {'; '.join(problems)}" if problems else ""))]


def test_solver_sop_break_angle_torque_bullet():
    """Break Thresholds, Angle and Torque Threshold, against the RBD Bullet Solver SOP: a Soft constraint on a box
    spinning at 6 rad/s about z, its anchors at one point and Rest Length 0, thresholds from small to large. The frame
    it goes on is the same in both (within 1 frame; none in both for the largest). The second result is INFO: with the
    default Rest Length of 1 and the anchors still together, the Angle Threshold of 0.2 goes on frame 3 in both (the
    angle and the anchors' distance on frames 2, 5 and 8 are in the trace)."""
    rows, problems = [], []
    for key, values in (("angle", (0.01, 0.05, 0.2, 0.4)), ("torque", (100.0, 2000.0, 20000.0))):
        for value in values:
            got = {}
            for kind in ("box3d", "bullet"):
                got[kind] = _first_break(kind, f"sop_{key}_{kind}{int(value * 100)}", "Soft",
                                         ((0, 3.5, 0), (0, 3.5, 0)), hang={"w": (0, 0, 6)}, enable=(key,),
                                         parms={f"constraint_{key}threshold1": value}, names="Soft", frames=16,
                                         line_attrs={"restlength": 0.0})
            a, b = got["box3d"], got["bullet"]
            rows.append(f"{key} {value}: {a} / {b}")
            if (a is None) != (b is None) or (a is not None and abs(a - b) > 1):
                problems.append(f"{key} {value}: {a} / {b}")
    results = [Result("solver_sop_break_angle_torque_bullet", Result.FAIL if problems else Result.PASS,
                      "Rest Length 0, gone on frame (Box3D / Bullet): " + "; ".join(rows)
                      + (f"; PROBLEMS: {'; '.join(problems)}" if problems else ""))]
    # The same scene with the default Rest Length of 1 (no restlength attribute).
    default = {kind: _first_break(kind, f"sop_angle_default_{kind}", "Soft", ((0, 3.5, 0), (0, 3.5, 0)),
                                  hang={"w": (0, 0, 6)}, enable=("angle",), parms={"constraint_anglethreshold1": 0.2},
                                  names="Soft", frames=16) for kind in ("box3d", "bullet")}
    track = {}
    for kind in ("box3d", "bullet"):
        pieces, pnames = packed_boxes(f"sop_soft_trace_{kind}_pieces",
                                      [{"size": (1, 1, 1), "center": (0, 4, 0), "attrs": {"active": 0}},
                                       {"size": (1, 1, 1), "center": (0, 2, 0), "attrs": {"active": 1, "w": (0, 0, 6)}}])
        lines = constraint_lines(f"sop_soft_trace_{kind}_network",
                                 [(pnames[0], (0, 3.5, 0), pnames[1], (0, 3.5, 0), "Soft", {})])
        sop = (solver_sop if kind == "box3d" else bullet_sop)(f"sop_soft_trace_{kind}", geometry=pieces,
                                                              constraints=lines)
        set_parm(sop, ["enable_constraintbreaks"], 0)

        def read(s, f):
            geo = s.geometry(1)
            if f not in (2, 5, 8) or not geo.prims() or geo.findPrimAttrib("angle") is None:
                return None
            return geo.prims()[0].attribValue("angle"), geo.prims()[0].attribValue("distance")

        track[kind] = play(sop, 8, read)
    rows = [f"frame {f}: angle {track['box3d'][f][0]:.2f} / {track['bullet'][f][0]:.2f}, anchors "
            f"{track['box3d'][f][1]:.2f} / {track['bullet'][f][1]:.2f} apart" for f in (2, 5, 8)
            if track["box3d"].get(f) and track["bullet"].get(f)]
    results.append(Result("solver_sop_break_angle_torque_bullet", Result.INFO,
                          f"default Rest Length 1, Angle Threshold 0.2 gone on frame {default['box3d']} / "
                          f"{default['bullet']}; the Soft line on the same box (Box3D / Bullet): " + "; ".join(rows)))
    return results


def test_solver_sop_constraints():
    """A box welded to the world on the Constraints input (constraint_name Weld) stays put for 1 s,
    and the constraints output carries the solver's feedback (a force primitive attribute)."""
    pieces, names = packed_boxes("sop_weld_pieces", [{"size": (1, 1, 1), "center": (0, 3, 0)}])
    lines = constraint_lines("sop_weld_network", [("", (0, 3, 0), names[0], (0, 3, 0), "Weld")])
    sop = solver_sop("sop_weld", geometry=pieces, constraints=lines)

    def sample(s, f):
        if f != 24:
            return None
        con = s.geometry(1)
        return named_positions(s.geometry(0)).get(names[0]), con.findPrimAttrib("force") is not None, len(con.prims())

    pos, has_force, nprims = play(sop, 24, sample)[24]
    ok = pos is not None and close(pos[1], 3.0, 1e-3) and has_force and nprims == 1
    return [Result("solver_sop_constraints", Result.PASS if ok else Result.FAIL,
                   f"welded box y={pos[1] if pos else None} after 1 s (expected 3.0); constraints output: "
                   f"{nprims} primitive(s), force attribute {'present' if has_force else 'missing'}")]


def test_solver_sop_constraint_attributes_bullet():
    """The Constraints output keeps the input's attributes and none of the solver's own bookkeeping, as RBD Bullet
    Solver's: no `__` primitive attributes and no `box3d_breaks` detail attribute, while a Glue line's `myattr` and
    `force` are on it."""
    pieces, names = packed_boxes("sop_con_attrs_pieces", [{"size": (1, 1, 1), "center": (0, 5, 0)},
                                                          {"size": (1, 1, 1), "center": (0, 6, 0)}])
    lines = constraint_lines("sop_con_attrs_network", [(names[0], (0, 5.5, 0), names[1], (0, 5.5, 0), "Glue")])
    lines = append_sop(lines, "attribwrangle", lambda node: (
        set_parm(node, ["class"], 1), set_parm(node, ["snippet"], "f@myattr = 3;")))

    def sample(s, f):
        geo = s.geometry(1)
        prim = {a.name() for a in geo.primAttribs()}
        return (sorted(n for n in prim if n.startswith("__")),
                sorted(a.name() for a in geo.globalAttribs() if a.name().startswith(("__", "box3d"))),
                sorted(prim & {"myattr", "force", "constraint_name"}))

    got = {kind: play(sop, 3, sample)[3]
           for kind, sop in _both_sops("sop_con_attrs", geometry=pieces, constraints=lines).items()}
    ok = got["box3d"] == got["bullet"] == ([], [], ["constraint_name", "force", "myattr"])
    return [Result("solver_sop_constraint_attributes_bullet", Result.PASS if ok else Result.FAIL,
                   "(`__` primitive, internal detail, kept primitive attributes) on the Constraints output: Box3D "
                   f"{got['box3d']}, Bullet {got['bullet']}")]


def test_solver_sop_constraint_distance_bullet():
    """The Constraints output's `distance`, against the RBD Bullet Solver SOP: how far the anchors are beyond the line's
    `restlength` (0 when closer), the anchors' distance without one. Hard lines between two fixed boxes, anchors 1
    apart, with `restlength` 1, 0.4, 3 and none, also at World Scale 10. And on the Box3D Solver SOP a `restlength`
    that is not set (what Box3D Constraint Properties gives the lines it does not edit) counts as 0 for the Distance
    Threshold, so a Hard line with anchors 0.5 apart outlives the default threshold of 1."""
    pieces, names = packed_boxes("sop_con_dist_pieces",
                                 [{"size": (1, 1, 1), "center": (0, 4, 0), "attrs": {"active": 0}},
                                  {"size": (1, 1, 1), "center": (0, 2, 0), "attrs": {"active": 0}}])
    rows, problems = [], []
    for scale in (None, 10.0):
        for rest, want in ((1.0, 0.0), (0.4, 0.6), (3.0, 0.0), (None, 1.0)):
            tag = f"sop_con_dist_{int((rest or 0) * 10)}_{int(scale or 1)}"
            lines = constraint_lines(f"{tag}_network", [(names[0], (0, 3.5, 0), names[1], (0, 2.5, 0), "Hard",
                                                         {} if rest is None else {"restlength": rest})])
            got = {}
            for kind, sop in _both_sops(tag, geometry=pieces, constraints=lines).items():
                set_parm(sop, ["enable_constraintbreaks"], 0)
                for name, value in (_world_scale_parms(scale) if scale else {}).items():
                    set_parm(sop, [name], value)
                got[kind] = play(sop, 3, lambda s, f: s.geometry(1).prims()[0].attribValue("distance")
                                 if f == 3 else None)[3]
            label = f"restlength {rest}" + (f", World Scale {scale:g}" if scale else "")
            rows.append(f"{label}: {got['box3d']:.3f} / {got['bullet']:.3f}")
            if not all(close(v, want, 0.01) for v in got.values()):
                problems.append(f"{label}: expected {want}")
    lines = constraint_lines("sop_con_dist_unset_network", [(names[0], (0, 3.5, 0), names[1], (0, 3.0, 0), "Hard",
                                                             {"restlength": -3.4028235e38})])
    sop = solver_sop("sop_con_dist_unset", geometry=pieces, constraints=lines)
    left = play(sop, 8, lambda s, f: len(s.geometry(1).prims()))[8]
    rows.append(f"unset restlength under the default Distance Threshold: {left} line left")
    if left != 1:
        problems.append("a line with an unset restlength broke")
    return [Result("solver_sop_constraint_distance_bullet", Result.FAIL if problems else Result.PASS,
                   "`distance` (Box3D / Bullet): " + "; ".join(rows)
                   + (f"; PROBLEMS: {'; '.join(problems)}" if problems else ""))]


def test_solver_sop_cone_twist_properties_bullet():
    """RBD Cone Twist Constraint Properties on both Solver SOPs left at their defaults: a 20 degree Max Up / Out Rotation
    stops a hanging box 20 degrees down (within 1) in each, and every Glue, Hard, Spring, Soft and Cone Twist setting
    the two assets share has the same default (a float attribute multiplies it)."""
    pieces, names = packed_boxes("sop_cone_props_pieces",
                                 [{"size": (1, 1, 1), "center": (0, 2, 0), "attrs": {"active": 0}},
                                  {"size": (1, 1, 1), "center": (1.4, 2, 0), "attrs": {"active": 1}}])
    anchor = hou.Vector3(0.5, 2, 0)
    lines = constraint_lines("sop_cone_props_network", [(names[0], tuple(anchor), names[1], tuple(anchor), "ConeTwist")])
    source = hou.node(lines)
    props = create(source.parent(), "rbdconetwistconstraintproperties", "props")
    props.setInput(1, source)
    set_parm(props, ["max_out_rotation"], 20.0)
    set_parm(props, ["max_up_rotation"], 20.0)
    out = create(source.parent(), "null", "constraints")
    out.setInput(0, props, 1)

    def swing(s, f):
        d = named_positions(s.geometry(0))[names[1]] - anchor
        return math.degrees(math.atan2(-d[1], d[0]))

    sops = _both_sops("sop_cone_props", geometry=pieces, constraints=out.path())
    lowest = {kind: max(play(sop, 48, swing).values()) for kind, sop in sops.items()}
    prefixes = ("glue_", "hard_", "spring_", "soft_", "conetwist_")
    shared = [(p.eval(), sops["box3d"].parm(p.name()).eval(), p.name()) for p in sops["bullet"].parms()
              if p.name().startswith(prefixes) and sops["box3d"].parm(p.name()) is not None]
    differ = [f"{name} {ours} (Bullet {theirs})" for theirs, ours, name in shared if theirs != ours]
    ok = all(close(angle, 20.0, 1.0) for angle in lowest.values()) and len(shared) > 50 and not differ
    return [Result("solver_sop_cone_twist_properties_bullet", Result.PASS if ok else Result.FAIL,
                   f"lowest swing: Box3D {lowest['box3d']:.1f}, Bullet {lowest['bullet']:.1f} degrees (limit 20); "
                   f"{len(shared)} shared defaults, differing: {', '.join(differ) or 'none'}")]


def test_solver_sop_constraint_guide_radius():
    """Guide Radius and Guide Scale (the constraint lines in the viewport): a Weld line shown with Show
    Constraints has a radius of Guide Radius times its type's Guide Scale (0.05 by default; 0.15 with the Weld's
    Guide Scale 3; 0.1 with Guide Radius 0.1), on the line's points before the wire is made, and the wire in the
    asset's Guide Geometry is 0.2 thicker with Guide Scale 3 (the radius grows 0.1, twice that across)."""
    pieces, names = packed_boxes("sop_guide_radius_pieces", [{"size": (1, 1, 1), "center": (0, 3, 0)}])
    lines = constraint_lines("sop_guide_radius_network", [("", (3, 3, 0), names[0], (0, 3, 0), "Weld")])
    results = []
    thickness = {}
    for label, parms, want in (("defaults", {}, 0.05),
                               ("Weld Guide Scale 3", {"weld_guidescale": 3.0}, 0.15),
                               ("Guide Radius 0.1", {"showconstraintguidesradius": 0.1}, 0.1)):
        sop = solver_sop("sop_guide_radius_" + label.split()[0].lower(), geometry=pieces, constraints=lines)
        set_parm(sop, ["showconstraints"], 1)
        set_parm(sop, ["showconstraintguides"], 1)
        for name, value in parms.items():
            set_parm(sop, [name], value)

        def sample(s, f):
            if f != 3:
                return None
            node = s.node("constraint_guide_radius")
            geo = node.geometry() if node else None
            attr = geo.findPointAttrib("guide_radius") if geo else None
            radius = geo.points()[0].attribValue("guide_radius") if attr and geo.points() else None
            box = s.node("GUIDE_GEO").geometry().boundingBox()
            return radius, box.sizevec()[1]

        radius, height = play(sop, 3, sample)[3]
        thickness[label] = height
        ok = radius is not None and close(radius, want, 1e-4) and height > 0
        results.append(Result("solver_sop_constraint_guide_radius", Result.PASS if ok else Result.FAIL,
                              f"{label}: guide_radius on the line's points {radius} (expected {want}); wire thickness "
                              f"{height:.4f}"))
    # The wire's height is its diameter plus a little the polywire adds, so the changes are compared.
    grew = thickness["Weld Guide Scale 3"] - thickness["defaults"]
    results.append(Result("solver_sop_constraint_guide_radius", Result.PASS if close(grew, 0.2, 0.02) else Result.FAIL,
                          f"wire thickness grew {grew:.3f} with Weld Guide Scale 3 (expected 0.2: the radius grows "
                          f"from 0.05 to 0.15, twice that across)"))
    # Show Guides off: the line is drawn plain (a horizontal line has no height), with no wire made.
    sop = solver_sop("sop_guide_radius_plain", geometry=pieces, constraints=lines)
    set_parm(sop, ["showconstraints"], 1)
    plain = play(sop, 3, lambda s, f: s.node("GUIDE_GEO").geometry().boundingBox().sizevec()[1] if f == 3 else None)[3]
    results.append(Result("solver_sop_constraint_guide_radius", Result.PASS if plain < 0.01 else Result.FAIL,
                          f"Show Guides off: the line's height is {plain:.4f} (expected 0: a plain line, not a wire)"))
    return results


def test_solver_sop_speed_limit_bullet():
    """The speed and spin limits (speedmax, spinmax) on the input points reach the solver in both Solver SOPs: a box
    falling freely with speedmax 3 falls at 3 m/s and one spinning at 6 rad/s with spinmax 2 turns at 2, in Box3D
    and in Bullet (within 0.2 m/s and 0.1 rad/s: Box3D clamps after its step)."""
    pieces, names = packed_boxes("sop_limit_pieces", [
        {"size": (1, 1, 1), "center": (0, 1000, 0),
         "attrs": {"active": 1, "speedmax": 3.0, "spinmax": -1.0, "w": (0.0, 0.0, 0.0)}},
        {"size": (1, 1, 1), "center": (10, 1000, 0),
         "attrs": {"active": 1, "speedmax": -1.0, "spinmax": 2.0, "w": (0.0, 0.0, 6.0)}}])
    out = {}
    for label, sop in _both_sops("sop_limit", geometry=pieces).items():
        def sample(s, f):
            geo = s.geometry(0)
            return {pt.attribValue("name"): (pt.position()[1], pt.attribValue("w") if geo.findPointAttrib("w") else None)
                    for pt in geo.points()}

        track = play(sop, 36, sample)
        fall = abs(track[36][names[0]][0] - track[35][names[0]][0]) * hou.fps()
        spin = track[36][names[1]][1]
        out[label] = (fall, spin and math.sqrt(sum(c * c for c in spin)))
    ok = all(v[0] is not None and abs(v[0] - 3.0) < 0.2 and v[1] is not None and abs(v[1] - 2.0) < 0.1 for v in out.values())
    return [Result("solver_sop_speed_limit_bullet", Result.PASS if ok else Result.FAIL,
                   "; ".join(f"{k}: falls at {v[0]:.2f} m/s, spins at {v[1] if v[1] is None else round(v[1], 2)} rad/s"
                             for k, v in out.items()) + " (expected 3 and 2)")]


def test_solver_sop_scaled_anchors_bullet():
    """Joint anchors on scaled pieces against RBD Bullet Solver: a free box hanging from a fixed one by a Hard position
    line, with `pscale` 2 on the free box, a vector `scale` and an `orient` on it, and `pscale` 2 on the fixed one. Each
    anchor is authored on the unscaled piece, and both solvers scale its offset from the piece's P (before `orient`).
    The free box's P and the Constraints output's two points stay within 0.05 of Bullet's."""
    centre, fixed, offset = hou.Vector3(0, 4, 0), hou.Vector3(0, 8, 0), hou.Vector3(0.5, 0.3, 0.2)
    turn = hou.hmath.buildRotate((0, 90, 0))
    quat = ", ".join(str(v) for v in hou.Quaternion(turn))
    results = []
    for label, free_scale, fixed_scale, turned in (("pscale", (2, 2, 2), 1.0, False),
                                                   ("scale and orient", (1.5, 0.5, 2), 1.0, True),
                                                   ("fixed end", (1, 1, 1), 2.0, False)):
        tag = "sop_anchor_" + label.replace(" ", "_")
        free_attrs = {"active": 1, "scale": tuple(map(float, free_scale)), "pscale": 1.0}
        if label == "pscale":
            free_attrs.update(scale=(1.0, 1.0, 1.0), pscale=2.0)
        path, names = packed_boxes(tag + "_pieces", [
            {"size": (1, 1, 1), "center": tuple(centre), "attrs": free_attrs},
            {"size": (1, 1, 1), "center": tuple(fixed),
             "attrs": {"active": 0, "scale": (1.0, 1.0, 1.0), "pscale": fixed_scale}}])
        if turned:
            code = f'p@orient = {{0, 0, 0, 1}};\nif (s@name == "{names[0]}") p@orient = {{{quat}}};'
            path = append_sop(path, "attribwrangle", lambda node, code=code: set_parm(node, ["snippet"], code))
        # Where the scaled anchor of the free box is, and the fixed box's authored anchor that scales onto it.
        at = hou.Vector3([offset[k] * free_scale[k] for k in range(3)])
        at = centre + (at * turn if turned else at)
        network = constraint_lines(tag + "_network", [
            (names[0], tuple(centre + offset), names[1], tuple(fixed + (at - fixed) * (1.0 / fixed_scale)), "Hard",
             {"constraint_type": "position", "restlength": 0.0, **HARD_HOLDS})])

        def sample(sop, _f):
            return (named_positions(sop.geometry(3))[names[0]], [pt.position() for pt in sop.geometry(1).points()])

        got = {kind: play(sop, 36, sample)
               for kind, sop in _both_sops(tag, geometry=path, constraints=network).items()}
        piece = max((got["box3d"][f][0] - got["bullet"][f][0]).length() for f in got["box3d"])
        anchors = max((a - b).length() for f in got["box3d"] for a, b in zip(got["box3d"][f][1], got["bullet"][f][1]))
        ok = piece < 0.05 and anchors < 0.05
        results.append(Result("solver_sop_scaled_anchors_bullet", Result.PASS if ok else Result.FAIL,
                              f"{label}: furthest from Bullet over 36 frames, piece {piece:.4f}, "
                              f"Constraints output points {anchors:.4f}"))
    return results


TESTS = {
    "solver_sop_scaled_anchors_bullet": test_solver_sop_scaled_anchors_bullet,
    "solver_sop_break_variance_bullet": test_solver_sop_break_variance_bullet,
    "solver_sop_break_variance_keys": test_solver_sop_break_variance_keys,
    "solver_sop_break_attribute_scaling": test_solver_sop_break_attribute_scaling,
    "solver_sop_break_relative_from_frame": test_solver_sop_break_relative_from_frame,
    "solver_sop_break_scale_bullet": test_solver_sop_break_scale_bullet,
    "solver_sop_keep_broken_bullet": test_solver_sop_keep_broken_bullet,
    "solver_sop_break_impact_bullet": test_solver_sop_break_impact_bullet,
    "solver_sop_break_atframe_bullet": test_solver_sop_break_atframe_bullet,
    "solver_sop_break_distance_bullet": test_solver_sop_break_distance_bullet,
    "solver_sop_break_angle_torque_bullet": test_solver_sop_break_angle_torque_bullet,
    "solver_sop_break_attrib_update_bullet": test_solver_sop_break_attrib_update_bullet,
    "solver_sop_constraint_updates_bullet": test_solver_sop_constraint_updates_bullet,
    "solver_sop_keep_broken": test_solver_sop_keep_broken,
    "solver_sop_constraint_settings": test_solver_sop_constraint_settings,
    "solver_sop_constraint_guide_radius": test_solver_sop_constraint_guide_radius,
    "solver_sop_break_next_settings": test_solver_sop_break_next_settings,
    "solver_sop_break_names_match": test_solver_sop_break_names_match,
    "solver_sop_break_force_bullet": test_solver_sop_break_force_bullet,
    "solver_sop_break_group": test_solver_sop_break_group,
    "solver_sop_next_constraint_type": test_solver_sop_next_constraint_type,
    "solver_sop_active_age_bullet": test_solver_sop_active_age_bullet,
    "solver_sop_aging_bullet": test_solver_sop_aging_bullet,
    "solver_sop_speed_limit_bullet": test_solver_sop_speed_limit_bullet,
    "solver_sop_constraint_aging_bullet": test_solver_sop_constraint_aging_bullet,
    "solver_sop_constraints": test_solver_sop_constraints,
    "solver_sop_constraint_attributes_bullet": test_solver_sop_constraint_attributes_bullet,
    "solver_sop_constraint_distance_bullet": test_solver_sop_constraint_distance_bullet,
    "solver_sop_cone_twist_properties_bullet": test_solver_sop_cone_twist_properties_bullet,
}
