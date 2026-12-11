"""Aging compared with the POP Solver: the same age, gone on the same frame, with reaping on and off."""

from b3dtest import (close, create, finish, GROUND, new_dopnet, plain_points, point_attributes, Result, set_expression,
                     set_menu_token, set_parm, SetupError, step)
from checks_common import first_frame
from checks_sop_common import plain_scene


def _aging_pop_compare(tag, reap, frame_end):
    """A piece with life 0.5 in Box3D against a particle with life 0.5 in the POP Solver, with reaping
    and Reap At Frame End set to reap / frame_end on both. Returns the two per-frame tracks."""
    # The ground is in the same geometry, so it has a life too: long, as a piece with a life of 0 dies.
    ground = dict(GROUND, attrs=dict(GROUND["attrs"], life=1.0e6, age=0.0))
    # Solve on Creation Frame, like the POP Object here, whose particle is born and aged on frame 1.
    dop, names = plain_scene(f"age_box3d_{tag}", [ground, {"size": (1, 1, 1), "center": (0, 0.5, 0),
                                                           "attrs": {"active": 1, "life": 0.5, "age": 0.0}}],
                             parms={"solvefirstframe": 1, "enableaging": 1, "reapdead": int(reap),
                                    "reapatframeend": int(frame_end)})

    def piece(sim, f):
        # (age, dead) of the piece, or None once it is gone
        a = point_attributes(sim, "pieces", names[1], ["name", "dead", "age"])
        return (a["age"], a["dead"]) if a and a.get("name") == names[1] else None

    track = step(dop, 24, piece)

    pts = plain_points(f"age_pop_points_{tag}", [{"P": (0, 0, 0)}])
    pdop = new_dopnet(f"age_pop_{tag}")
    pobj = create(pdop, "popobject", "particles")
    psolver = create(pdop, "popsolver", "pop_solver")
    psolver.setInput(0, pobj)
    set_parm(psolver, ["doreapparticles"], int(reap))
    set_parm(psolver, ["reapatend"], int(frame_end))
    source = create(pdop, "popsource", "source")
    set_menu_token(source, ["emittype"], "allpoint")
    try:
        set_menu_token(source, ["usecontextgeo"], "none")  # Use Parameter Values
    except SetupError:
        pass
    set_parm(source, ["soppath"], pts)
    set_parm(source, ["life"], 0.5)
    set_parm(source, ["lifevar"], 0.0)
    # Jitter Birth Time: None, so the particle is born at the frame (no random sub-frame age).
    set_menu_token(source, ["jitterbirthtime"], "none")
    set_parm(source, ["constantactivate", "constantactivation"], 0)
    set_expression(source, ["impulseactiveate", "impulseactivate", "impulseactivation"], "$SF == 1")
    psolver.setInput(1, source)
    finish(pdop, psolver)

    def particle(sim, f):
        # (age, dead) of the particle, or None once it is gone
        obj = sim.findObject("particles")
        geo = obj.geometry() if obj is not None else None
        pts = geo.points() if geo is not None else ()
        if not pts:
            return None
        age = pts[0].attribValue("age") if geo.findPointAttrib("age") is not None else None
        dead = pts[0].attribValue("dead") if geo.findPointAttrib("dead") is not None else 0
        return age, dead

    return track, step(pdop, 24, particle)


def _aging_pop_result(name, reap, frame_end):
    track, ptrack = _aging_pop_compare(name, reap, frame_end)

    def fmt(v):
        if v is None:
            return "-"
        return f"{v[0]:.4f}" + (" dead" if v[1] else "")

    def gone(t):
        return first_frame({f: v for f, v in t.items() if f > 1}, lambda v: v is None)

    def dead_seen(t):
        return first_frame(t, lambda v: v is not None and v[1] == 1)

    # Every frame is compared; frames 1..15 and the last are printed (enough to see aging after death).
    rows, same = [], True
    for f in sorted(track):
        a, p = track.get(f), ptrack.get(f)
        if (a is None) != (p is None) or (a is not None and (not close(a[0], p[0], 1e-4) or bool(a[1]) != bool(p[1]))):
            same = False
        if f <= 15 or f == max(track):
            rows.append(f"{f}: {fmt(a)} / {fmt(p)}")
    # Reaping: both gone, on the same frame. Not reaping: neither ever gone.
    ok = same and gone(track) == gone(ptrack) and (gone(track) is not None) == reap
    mode = f"Reap At Frame End {'on' if frame_end else 'off'}" if reap else "reaping off"
    return [Result(name, Result.PASS if ok else Result.FAIL,
                   f"life 0.5 at 24 fps, {mode}: gone on frame "
                   f"{gone(track)} (Box3D) / {gone(ptrack)} (POP), dead seen on {dead_seen(track)} / "
                   f"{dead_seen(ptrack)}. Age per frame (Box3D / POP): " + ", ".join(rows))]


def test_aging_vs_pop():
    """Reaping with Reap At Frame End on, against POP (both solved on frame 1, no birth jitter): the same
    age every frame, and both gone on the frame they die, never seen dead."""
    return _aging_pop_result("aging_vs_pop", True, True)


def test_aging_vs_pop_keep():
    """Reaping with Reap At Frame End off, against POP: both kept one frame with dead = 1, then gone."""
    return _aging_pop_result("aging_vs_pop_keep", True, False)


def test_aging_vs_pop_noreap():
    """Reaping off on both, against POP: the dead piece is kept with dead = 1 on both, and its age
    after death (still growing or not) matches POP's on every frame."""
    return _aging_pop_result("aging_vs_pop_noreap", False, True)


TESTS = {
    "aging_vs_pop": test_aging_vs_pop,
    "aging_vs_pop_keep": test_aging_vs_pop_keep,
    "aging_vs_pop_noreap": test_aging_vs_pop_noreap,
}
