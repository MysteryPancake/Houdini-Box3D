"""Box3D's wind (the wind, windlift, airdensity and windmaxspeed point attributes, Box3D Data's defaults for them and
the solver's Ambient Wind): its force against the formula, POP Wind's targetv as the air for lift, a Glue as One Body
compound and the Solver SOP's World Scale."""

import hou
from b3dtest import (
    create,
    packed_boxes,
    packed_positions,
    Result,
    set_parm,
    step,
)
from checks_glue_compound import glue_scene
from checks_sop_common import edit_each_step, named_positions, plain_scene, play, PORTED, set_solver, solver_sop

RHO = 1.225  # Box3D's own air density (kg/m^3), what airdensity 1.225 matches
EARLY, LATE = 6, 12  # the frames whose velocities give the acceleration


def push(dynamic_pressure_area, mass):
    """The acceleration of a body of `mass` under a wind force 0.5 * rho * area * speed^2 (given as area * speed^2)."""
    return 0.5 * RHO * dynamic_pressure_area / mass


def acceleration(track, fps):
    """(x, y, z) acceleration from the velocities over frames EARLY and LATE (positions per frame in `track`)."""
    def vel(f):
        return [(track[f][i] - track[f - 1][i]) * fps for i in range(3)]
    a, b = vel(EARLY), vel(LATE)
    span = (LATE - EARLY) / fps
    return tuple((b[i] - a[i]) / span for i in range(3))


def wind_run(tag, attrs, solver_parms=None, data_parms=None, each=None, size=(1, 1, 1), rotate=(0, 0, 0), mass=100.0,
             popwind=None):
    """One box of `size` (`mass` kg, no gravity) with point attributes `attrs`: its acceleration (x, y, z) between frames
    EARLY and LATE. solver_parms: the Box3D Solver's; data_parms: a Box3D Data node's; each: VEX a SOP Solver runs ahead
    of the solver every frame (as a POP Wind writes targetv). popwind: the Wind Velocity of a POP Wind (Air Resistance
    1) wired into the Solver SOP's FORCES PRESOLVE."""
    piece = {"size": size, "center": (0, 10, 0), "rotate": rotate,
             "attrs": dict(attrs, active=1, computemass=0, mass=mass)}
    dop, names = plain_scene(f"wind_{tag}", [piece], gravity=(0, 0, 0), parms=solver_parms, data=data_parms)
    if each is not None:
        edit_each_step(dop, each)
    if popwind is not None:
        dop.sop.allowEditingOfContents()
        forces = dop.node("FORCES")
        wind = create(forces, "popwind", "wind")
        set_parm(wind, ["windx"], popwind[0])
        set_parm(wind, ["windy"], popwind[1])
        set_parm(wind, ["windz"], popwind[2])
        set_parm(wind, ["airresist"], 1.0)
        forces.node("PRESOLVE").setInput(0, wind)
    track = step(dop, LATE, lambda sim, f: tuple(packed_positions(sim, "pieces")[names[0]]))
    return acceleration(track, hou.fps())


def fmt(v):
    return "(" + ", ".join(f"{c:.4f}" for c in v) + ")"


def test_wind_force():
    """A 1 m cube of 100 kg, no gravity, in Box3D's wind: the solver's Ambient Wind of 6 m/s along x with airdensity
    1.225 pushes it at 0.5 * 1.225 * 1 * 36 / 100 = 0.22 m/s^2 (the face it shows the wind); Box3D Data's Air Density
    does the same for points without the attribute, and a point's airdensity 0 wins over it; airdensity 0 or Use
    Force DOPs off give no push; a point's wind (0, 0, 6) adds to the ambient wind, so the push is along x + z (a
    1000 kg box here, so its own speed takes almost nothing off the air's);
    windmaxspeed 3 caps the air's speed, a quarter of the push. Passes within 5 percent of the formula (the box's own
    speed, about 0.1 m/s by then, takes a little off the 6) and 1e-4 m/s^2 of no push."""
    ambient = {"ambientwind": (6.0, 0.0, 0.0)}
    full = push(36.0, 100.0)
    cases = (
        ("point airdensity", {"airdensity": RHO}, ambient, None, (full, 0, 0)),
        ("Box3D Data Air Density", {}, ambient, {"airdensity": RHO}, (full, 0, 0)),
        ("point airdensity 0 over Box3D Data", {"airdensity": 0.0}, ambient, {"airdensity": RHO}, (0, 0, 0)),
        ("no airdensity", {}, ambient, None, (0, 0, 0)),
        ("Use Force DOPs off", {"airdensity": RHO}, dict(ambient, useforces=0), None, (0, 0, 0)),
        # Seen along x + z the cube shows two faces at 45 degrees: area 2 cos 45, speed^2 72.
        ("point wind adds to ambient", {"airdensity": RHO, "wind": (0.0, 0.0, 6.0)}, ambient, None,
         (push(72.0 * 2 ** 0.5, 1000.0) / 2 ** 0.5, 0, push(72.0 * 2 ** 0.5, 1000.0) / 2 ** 0.5), 1000.0),
        ("windmaxspeed 3", {"airdensity": RHO, "windmaxspeed": 3.0}, ambient, None, (push(9.0, 100.0), 0, 0)),
    )
    rows, ok = [], True
    for i, (label, attrs, solver_parms, data_parms, want, *mass) in enumerate(cases):
        got = wind_run(f"force_{i}", attrs, solver_parms, data_parms, mass=mass[0] if mass else 100.0)
        good = all(abs(g - w) < max(0.05 * abs(w), 1e-4) for g, w in zip(got, want))
        ok = ok and good
        rows.append(f"{label}: {fmt(got)} m/s^2 (expected {fmt(want)})")
    return [Result("wind_force", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def test_wind_lift_targetv():
    """Lift without a wind attribute takes targetv as the air (what POP Wind writes, every frame): a 2 x 0.1 x 2 plate
    tilted 30 degrees about z, airdensity 1.225 and windlift 1, no gravity, moves the same with targetv (6, 0, 0)
    written every frame as with the point wind (6, 0, 0), and is pushed across the wind (y) as well as along it.
    Without lift, targetv is not the air (POP Wind's own drag already uses it): no push. Passes within 1 percent of the
    wind attribute's acceleration, a y push of at least a tenth of the x one, and 1e-4 m/s^2 of no push. On the Solver
    SOP also with a POP Wind (6, 0, 0) in its FORCES: it moves the plate as targetv (6, 0, 0) and airresist 100 (its
    Air Resistance 1 times the mass) written every step, within 1 percent."""
    plate = {"size": (2.0, 0.1, 2.0), "rotate": (0, 0, 30)}
    lifted = {"airdensity": RHO, "windlift": 1.0}
    by_wind = wind_run("lift_wind", dict(lifted, wind=(6.0, 0.0, 0.0)), **plate)
    by_targetv = wind_run("lift_targetv", lifted, each="v@targetv = {6, 0, 0};", **plate)
    no_lift = wind_run("lift_none", {"airdensity": RHO, "windlift": 0.0}, each="v@targetv = {6, 0, 0};", **plate)
    same = all(abs(a - b) < max(0.01 * abs(a), 1e-4) for a, b in zip(by_wind, by_targetv))
    across = abs(by_wind[1]) > 0.1 * abs(by_wind[0]) and by_wind[0] > 0
    still = all(abs(c) < 1e-4 for c in no_lift)
    ok = same and across and still
    results = [Result("wind_lift_targetv", Result.PASS if ok else Result.FAIL,
                      f"wind attribute {fmt(by_wind)}, targetv {fmt(by_targetv)} (expected the same, with a y push), "
                      f"targetv without lift {fmt(no_lift)} m/s^2 (expected none)")]
    if PORTED == "sop":
        popped = wind_run("lift_popwind", lifted, popwind=(6.0, 0.0, 0.0), **plate)
        by_hand = wind_run("lift_byhand", lifted, each="v@targetv = {6, 0, 0};\nf@airresist = 100;", **plate)
        ok = all(abs(a - b) < max(0.01 * abs(a), 1e-4) for a, b in zip(by_hand, popped)) and popped[0] > 0
        results.append(Result("wind_lift_targetv", Result.PASS if ok else Result.FAIL,
                              f"POP Wind in FORCES {fmt(popped)}, targetv and airresist by hand {fmt(by_hand)} m/s^2 "
                              "(expected the same, along x)"))
    return results


def test_wind_data_defaults():
    """Box3D Data's Lift and Max Wind Speed (Solver SOP's Properties / Wind) as the defaults for points without `windlift` /
    `windmaxspeed`, as the attributes are: Max Wind Speed 3 in an Ambient Wind of 6 m/s along x gives a quarter of the push
    of 6, within 5 percent; Lift 1 on the tilted plate of `wind_lift_targetv` with a point wind of (6, 0, 0) moves it as
    the `windlift` attribute does within 1 percent, with a push across the wind (y) of at least a tenth of the one along
    it, and with the default lift of 0 there is none (1e-4 m/s^2)."""
    ambient = {"ambientwind": (6.0, 0.0, 0.0)}
    capped = wind_run("data_maxspeed", {"airdensity": RHO}, ambient, {"windmaxspeed": 3.0})
    want = (push(9.0, 100.0), 0, 0)
    ok = all(abs(g - w) < max(0.05 * abs(w), 1e-4) for g, w in zip(capped, want))
    results = [Result("wind_data_defaults", Result.PASS if ok else Result.FAIL,
                      f"Max Wind Speed 3: {fmt(capped)} m/s^2 (expected {fmt(want)})")]
    plate = {"size": (2.0, 0.1, 2.0), "rotate": (0, 0, 30)}
    air = {"airdensity": RHO, "wind": (6.0, 0.0, 0.0)}
    by_attribute = wind_run("data_lift_attribute", dict(air, windlift=1.0), **plate)
    by_default = wind_run("data_lift_default", air, data_parms={"windlift": 1.0}, **plate)
    none = wind_run("data_lift_none", air, **plate)
    same = all(abs(a - b) < max(0.01 * abs(a), 1e-4) for a, b in zip(by_attribute, by_default))
    across = abs(by_default[1]) > 0.1 * abs(by_default[0]) and by_default[0] > 0
    still = abs(none[1]) < 1e-4
    results.append(Result("wind_data_defaults", Result.PASS if same and across and still else Result.FAIL,
                          f"Lift 1 {fmt(by_default)}, the windlift attribute {fmt(by_attribute)} (expected the same, with a "
                          f"y push), default lift 0 {fmt(none)} m/s^2 (expected no y push)"))
    return results


def glued_wind_run(tag, compound, density_b):
    """Two 1 m boxes of 100 kg glued side by side along x (nothing breaks them), airdensity 1.225 on the first and
    `density_b` on the second, in an Ambient Wind of 6 m/s along z, no gravity: their mean acceleration along z.
    compound: the solver's Glue as One Body."""
    pieces = [{"size": (1, 1, 1), "center": (-0.5, 10, 0), "attrs": {"active": 1, "airdensity": RHO}},
              {"size": (1, 1, 1), "center": (0.5, 10, 0), "attrs": {"active": 1, "airdensity": density_b}}]
    dop, names = glue_scene(tag, pieces, [(0, (0, 10, 0), 1, (0, 10, 0))], 1e12, compound=compound,
                            packed_parms={"computemass": 0, "mass": 100.0}, kind=PORTED)
    set_solver(dop, "gravity", (0.0, 0.0, 0.0))
    set_solver(dop, "ambientwind", (0.0, 0.0, 6.0))
    track = step(dop, LATE, lambda sim, f: tuple(
        sum(packed_positions(sim, "pieces")[n][i] for n in names) / 2.0 for i in range(3)))
    return acceleration(track, hou.fps())[2]


def test_wind_glue_compound():
    """Box3D's wind on a Glue as One Body compound: two glued 1 m boxes of 100 kg side by side, the wind along z on both
    their faces (area 2). With airdensity 1.225 on both, the compound takes their combined density on its own shapes,
    0.5 * 1.225 * 2 * 36 / 200 = 0.22 m/s^2, as the same boxes welded (Glue as One Body off). With airdensity on one
    box only, the compound takes the mass-weighted density (half) over both faces, which is what the one box takes
    welded: 0.11. Passes within 5 percent of the formula in each."""
    rows, ok = [], True
    for label, density_b, want in (("both", RHO, push(72.0, 200.0)), ("one", 0.0, push(36.0, 200.0))):
        for compound in (True, False):
            got = glued_wind_run(f"wind_glue_{label}_{int(compound)}", compound, density_b)
            good = abs(got - want) < 0.05 * want
            ok = ok and good
            rows.append(f"airdensity on {label}, {'one body' if compound else 'welds'}: {got:.4f} m/s^2 "
                        f"(expected {want:.4f})")
    return [Result("wind_glue_compound", Result.PASS if ok else Result.FAIL, "; ".join(rows))]


def test_solver_sop_world_scale_wind():
    """Box3D's wind is in scene units under the Solver SOP's World Scale (scale_attributes scales airdensity by the
    cube and wind and windmaxspeed with the length; Ambient Wind and Box3D Data's Air Density are scaled likewise): a
    1 m box of 10 kg, no gravity, in a point wind of 6 m/s along x with airdensity 1.225 and windmaxspeed 3 (so the
    push is 0.5 * 1.225 * 9 / 10 = 0.55 m/s^2 while the box is slower than 3 m/s), and the same with the solver's
    Ambient Wind and Air Density in place of the point's, at World Scale 1, 10 and 0.1. Passes within 5 percent."""
    want = push(9.0, 10.0)
    rows, ok = [], True
    for how in ("point", "parameters"):
        for k in (1.0, 10.0, 0.1):
            tag = f"{how}_{str(k).replace('.', '_')}"
            attrs = {"active": 1, "computemass": 0, "mass": 10.0, "windmaxspeed": 3.0}
            if how == "point":
                attrs.update(airdensity=RHO, wind=(6.0, 0.0, 0.0))
            pieces, names = packed_boxes(f"sop_scale_wind_pieces_{tag}",
                                         [{"size": (1, 1, 1), "center": (0, 10, 0), "attrs": attrs}])
            sop = solver_sop(f"sop_scale_wind_{tag}", geometry=pieces)
            set_parm(sop, ["gravity"], (0.0, 0.0, 0.0))
            set_parm(sop, ["usescale"], 1 if k != 1.0 else 0)
            set_parm(sop, ["scale"], k)
            if how == "parameters":
                set_parm(sop, ["ambientwind"], (6.0, 0.0, 0.0))
                set_parm(sop, ["airdensity"], RHO)
            track = play(sop, LATE, lambda s, f: tuple(named_positions(s.geometry(3)).get(names[0])))
            got = acceleration(track, hou.fps())[0]
            good = abs(got - want) < 0.05 * want
            ok = ok and good
            rows.append(f"{how}, World Scale {k:g}: {got:.4f}")
    return [Result("solver_sop_world_scale_wind", Result.PASS if ok else Result.FAIL,
                   "push along x " + ", ".join(rows) + f" m/s^2 (expected {want:.4f} in each)")]


TESTS = {
    "wind_force": test_wind_force,
    "wind_lift_targetv": test_wind_lift_targetv,
    "wind_data_defaults": test_wind_data_defaults,
    "wind_glue_compound": test_wind_glue_compound,
    "solver_sop_world_scale_wind": test_solver_sop_world_scale_wind,
}
