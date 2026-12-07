"""Pins (`__pin`, Box3DPins.cpp) on the Box3D Solver SOP: against the RBD Bullet Solver SOP's pin solver, and the
solver's own pin lines among other constraints, released and pinned again, and read again from the SOP every step."""

import math

import hou
from b3dtest import Result, append_sop, constraint_lines, keep_scene, packed_boxes, set_parm

from checks_sop_common import bullet_sop, play, solver_sop

PIN_FROM, PIN_TO = 13, 37  # the frames a pinned box has its `__pin` (to PIN_TO, not included)


def _pinned_box(name, snippet, attrs=None):
    """One packed box 10 up, thrown sideways and spinning, its `__pin` set every frame by `snippet` (VEX on its point).
    Returns the path of the SOP with the attribute."""
    path, _ = packed_boxes(name, [{"size": (1, 1, 1), "center": (0, 10, 0),
                                   "attrs": attrs or {"v": (2.0, 0.0, 0.0), "w": (0.0, 0.0, 3.0)}}])
    return append_sop(path, "attribwrangle", lambda n: set_parm(n, ["snippet"], snippet))


def _sample(sop, f):
    """(position, rotation from rest in degrees, live constraint lines) of the first simulation point."""
    points = sop.geometry(3).points()
    if not points:
        return None
    pt = points[0]
    q = pt.attribValue("orient") if sop.geometry(3).findPointAttrib("orient") else (0.0, 0.0, 0.0, 1.0)
    angle = math.degrees(2.0 * math.acos(min(1.0, abs(q[3]))))
    return (hou.Vector3(pt.position()), angle, len(sop.geometry(1).prims()))


def _sops(name, pieces):
    """{"box3d": ours, "bullet": RBD Bullet Solver SOP} on `pieces`, ours copying the attributes from SOP every step
    (Bullet's default, not ours)."""
    ours = solver_sop(f"{name}_box3d", geometry=pieces)
    set_parm(ours, ["overwritefromsop"], 1)
    return {"box3d": ours, "bullet": bullet_sop(f"{name}_bullet", geometry=pieces)}


def _pin_problems(kind, track, keeps_turn):
    """What is wrong with one run of a box pinned from PIN_FROM to PIN_TO: it moves on the frame it is pinned (the
    pin acts after that frame's step), then stays put, turned as it was (Glue) or back to its rest (Hard, Soft), with
    one constraint line; released, it stays one frame more, then falls from rest, without the line."""
    out = []
    held = track[PIN_FROM][0]
    if (held - track[PIN_FROM - 1][0]).length() < 1e-3:
        out.append(f"{kind} did not move on frame {PIN_FROM}")
    drift = max((track[f][0] - held).length() for f in range(PIN_FROM + 1, PIN_TO))
    if drift > 0.02:
        out.append(f"{kind} moved {drift:.4f} while pinned")
    turn = track[PIN_TO - 1][1]
    if keeps_turn and abs(turn - track[PIN_FROM][1]) > 3.0:
        out.append(f"{kind} turned from {track[PIN_FROM][1]:.1f} to {turn:.1f} degrees while Glue pinned")
    if not keeps_turn and turn > 3.0:
        out.append(f"{kind} is {turn:.1f} degrees from its rest at frame {PIN_TO - 1}, expected back at it")
    if track[(PIN_FROM + PIN_TO) // 2][2] != 1 or track[PIN_TO + 7][2] != 0:
        out.append(f"{kind} has {track[(PIN_FROM + PIN_TO) // 2][2]} constraint line(s) while pinned and "
                   f"{track[PIN_TO + 7][2]} after, expected 1 and 0")
    last = max(track)
    if (track[PIN_TO][0] - track[PIN_TO - 1][0]).length() > 0.02:
        out.append(f"{kind} moved on frame {PIN_TO}, where Bullet's pin still holds")
    if abs(track[last][0][0] - track[PIN_TO][0][0]) > 0.05:
        out.append(f"{kind} moved sideways after the release: it should fall from rest")
    return out


def test_solver_sop_pin_bullet():
    """`__pin` against the RBD Bullet Solver SOP's pin solver: a box thrown sideways and spinning is pinned on frame 13
    with 1 (Glue), 2 (Hard), 3 (Soft), or 1 that turns 2 on frame 25 (Bullet keeps the line it made), and released on
    frame 37. In both it moves on frame 13 and then stays put, a Glue pin keeping its turn and a Hard or Soft one turning
    it back to its rest, with its line in the Constraints output; released, it falls from rest the same distance (10%).
    The Solver SOP's default Break Thresholds (Distance, Soft and Hard) break none."""
    cases = [("glue", 1, True), ("hard", 2, False), ("soft", 3, False)]
    problems, rows = [], []
    frames = PIN_TO + 11
    for label, pin, keeps_turn in cases + [("switch", None, True)]:
        if pin is None:
            snippet = (f"i@__pin = @Frame < {PIN_FROM} || @Frame >= {PIN_TO} ? 0 : "
                       f"@Frame < {(PIN_FROM + PIN_TO) // 2} ? 1 : 2;")
        else:
            snippet = f"i@__pin = @Frame >= {PIN_FROM} && @Frame < {PIN_TO} ? {pin} : 0;"
        pieces = _pinned_box(f"sop_pin_{label}_pieces", snippet)
        falls = {}
        for kind, sop in _sops(f"sop_pin_{label}", pieces).items():
            track = play(sop, frames, _sample)
            if any(track[f] is None for f in track):
                problems.append(f"{label} {kind}: no simulation point")
                continue
            problems += [f"{label}: {p}" for p in _pin_problems(kind, track, keeps_turn)]
            falls[kind] = track[PIN_TO][0][1] - track[frames][0][1]
            rows.append(f"{label} {kind}: held turn {track[PIN_TO - 1][1]:.1f} deg, fell {falls[kind]:.3f}")
        if len(falls) == 2 and abs(falls["box3d"] - falls["bullet"]) > 0.1 * abs(falls["bullet"]):
            problems.append(f"{label}: fell {falls['box3d']:.3f} after the release, Bullet {falls['bullet']:.3f}")
    keep_scene()
    return [Result("solver_sop_pin_bullet", Result.FAIL if problems else Result.PASS,
                   "; ".join(rows) + (f"; PROBLEMS: {'; '.join(problems)}" if problems else ""))]


def test_solver_sop_pin_with_joints():
    """Pins among other constraints, pinned again: a box Welded under a still one, and a third box pinned (Hard) on
    frames 5-15, free on 16-25 and pinned again from 26. The Weld holds the whole time and never breaks; the pinned box
    stops, falls, and stops again (a new line: the released one stays broken), the Constraints output showing its
    line only while it is pinned."""
    pieces, names = packed_boxes("sop_pin_joints_pieces", [
        {"size": (1, 1, 1), "center": (0, 5, 0), "attrs": {"active": 0}},
        {"size": (1, 1, 1), "center": (0, 3.9, 0)},
        {"size": (1, 1, 1), "center": (4, 10, 0)}])
    pieces = append_sop(pieces, "attribwrangle", lambda n: set_parm(
        n, ["snippet"], f'i@__pin = s@name == "{names[2]}" && (@Frame >= 5 && @Frame < 16 || @Frame >= 26) ? 2 : 0;'))
    lines = constraint_lines("sop_pin_joints_network", [(names[0], (0, 4.45, 0), names[1], (0, 4.45, 0), "Weld")])
    sop = solver_sop("sop_pin_joints", geometry=pieces, constraints=lines)
    set_parm(sop, ["overwritefromsop"], 1)

    def sample(s, f):
        pos = {pt.attribValue("name"): hou.Vector3(pt.position()) for pt in s.geometry(3).points()}
        cons = s.geometry(1)
        weld_gone = not any(p.attribValue("constraint_name") == "Weld" for p in cons.prims())  # broken lines are removed
        return pos, len(cons.prims()), weld_gone

    track = play(sop, 40, sample)
    problems = []
    weld = max((track[f][0][names[1]] - hou.Vector3(0, 3.9, 0)).length() for f in track)
    if weld > 0.05:
        problems.append(f"the welded box moved {weld:.3f}")
    if any(track[f][2] for f in track):
        problems.append("the Weld line left the output (broken)")
    pinned = track[5][0][names[2]]
    for a, b, what in ((6, 15, "first pin"), (27, 40, "second pin")):
        start = track[a][0][names[2]]
        drift = max((track[f][0][names[2]] - start).length() for f in range(a, b + 1))
        if drift > 0.02:
            problems.append(f"the pinned box moved {drift:.4f} during the {what}")
    fell = track[16][0][names[2]][1] - track[25][0][names[2]][1]
    if fell < 0.3:
        problems.append(f"the released box fell {fell:.3f} on frames 16-25")
    counts = {f: track[f][1] for f in (10, 20, 30)}
    if counts != {10: 2, 20: 1, 30: 2}:
        problems.append(f"constraint lines on frames 10, 20, 30: {counts}, expected 2, 1, 2")
    return [Result("solver_sop_pin_with_joints", Result.FAIL if problems else Result.PASS,
                   f"weld moved {weld:.4f}; pinned at {tuple(round(c, 3) for c in pinned)}, fell {fell:.3f} while free; "
                   f"lines {counts}" + (f"; PROBLEMS: {'; '.join(problems)}" if problems else ""))]


def test_solver_sop_pin_reload_bullet():
    """Overwrite with SOP (constraints read again every step) and a pin: the network loses the pin's line every step,
    so the solver adds it again each frame. A box Hard pinned from the start, at rest, drifts no more than Bullet's (or
    1 mm) over 48 frames."""
    pieces = _pinned_box("sop_pin_reload_pieces", "i@__pin = 2;", attrs={"v": (0.0, 0.0, 0.0)})
    drift, problems = {}, []
    for kind, sop in _sops("sop_pin_reload", pieces).items():
        set_parm(sop, ["constraint_reloadfromsops"], 1)
        track = play(sop, 48, _sample)
        if any(track[f] is None for f in track):
            problems.append(f"{kind}: no simulation point")
            continue
        drift[kind] = (track[48][0] - track[2][0]).length()
    if "box3d" in drift and drift["box3d"] > max(1e-3, 2.0 * drift.get("bullet", 0.0)):
        problems.append(f"Box3D drifted {drift['box3d']:.5f}, Bullet {drift.get('bullet')}")
    return [Result("solver_sop_pin_reload_bullet", Result.FAIL if problems else Result.PASS,
                   "drift frames 2-48: " + ", ".join(f"{k} {v:.5f}" for k, v in drift.items())
                   + (f"; PROBLEMS: {'; '.join(problems)}" if problems else ""))]


TESTS = {
    "solver_sop_pin_bullet": test_solver_sop_pin_bullet,
    "solver_sop_pin_with_joints": test_solver_sop_pin_with_joints,
    "solver_sop_pin_reload_bullet": test_solver_sop_pin_reload_bullet,
}
