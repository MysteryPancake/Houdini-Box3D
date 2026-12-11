"""Timing runs of the Box3D Solver DOP and SOP and of RBD Bullet Solver and its SOP on the scenes in bench_scenes.py.
Not part of run_tests.py: nothing here passes or fails, and a run can take many minutes.

Run from the repository root, with the plugin built:

    hython tests/bench/bench.py --list
    hython tests/bench/bench.py pile                       # a scenario's default sweep, all four solvers
    hython tests/bench/bench.py pile:n=20000,frames=100    # one variant (any scenario parameter)
    hython tests/bench/bench.py joints:type=hard_all,layout=grid --kinds box3d,box3dsop --repeat 3
    hython tests/bench/bench.py pile --threads 1           # HOUDINI_MAXTHREADS=1, Box3D on all of them
    hython tests/bench/bench.py pile --compare D:/bench_before

Each scenario has its own results file, tests/bench/out/results/<scenario>.json: a run replaces only what it ran
(per variant and solver) and the chart, tests/bench/out/latest.svg (copied to docs/images/benchmark.svg for the
README), is redrawn from all of them, so one scenario can be run again on its own. Results are saved after every run of
a solver, so stopping a run keeps the rest.

The solvers (--kinds), shown as Box3D (DOP), Box3D (SOP), Bullet (DOP) and Bullet (SOP): box3d is the Box3D Solver
DOP in a DOP network, box3dsop the Box3D Solver SOP asset (the same geometry on its inputs, with Box3D Configure and
Box3D Constraint Properties for the settings the DOP scenes put on DOP nodes), bullet RBD Bullet Solver in a DOP
network and bulletsop RBD Bullet Solver SOP (the same inputs, its settings on its parameters or as attributes on the
geometry). A solver's SOP against its DOP is what the SOP adds, printed after the runs ("SOP against DOP").
A scenario is run in the kinds it has (`--list`): the SOPs have no equivalent of a Force DOP or a SOP Solver
between the objects and the solver, so `edit`, `objects`, `churn` and `forcedop` are DOP only, and so is `agents`;
`emission` is SOP only.

Each run is its own hython process (a fresh hip file, a cold start). It plays frames 1..N, timing every frame
(setFrame and the DOP cook, or the SOP cook for the SOP asset, as a user waits for it), then resets the simulation and
times frame 2 again (the world rebuild). Frames are grouped into the scene's phases and reported as median, 95th percentile and maximum per frame.
Houdini's Performance Monitor records the solvers' stages (Box3D's are Pre-Solve / Stepping Simulation /
Post-Solve, so what is not under `Box3D Step` is the plugin's own code) and each DOP node's time. For the SOP asset
the frame is the whole SOP cook: the stages are those of its inner DOP network, and each node directly in the asset is
listed as sop:<name> (its own SOP nodes, such as the outputs' Transform Pieces, and sop:dopnet, the DOP network whole).

Every run prints the ratio to the results it replaces; --compare names other ones (a scenario's file, or a folder such as
a copy of results/). A variant of your own (pile:n=60000) is saved in the scenario's file too but is not in the chart,
and neither is a run with --threads. bench_chart.py redraws a chart from saved results without Houdini. Timing is
noisy: use --repeat, keep other work off the machine, and treat under about 10% as noise.

--hip also saves each variant as a hip file to open and compare by eye: the scene built once per solver, side by side
(Box3D at the origin, the others along +X), in examples/bench/<scenario>_<key>-<value>.hip. --hip-only saves the hip files
and times nothing:

    hython tests/bench/bench.py pile:n=5000 --hip-only
"""

import argparse
import json
import os
import re
import shutil
import statistics
import subprocess
import sys
import tempfile
import time
import traceback

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(1, os.path.join(HERE, "..", "houdini"))  # b3dtest, the checks' helpers

import hou  # noqa: E402

import b3dtest  # noqa: E402
import bench_chart  # noqa: E402
import bench_scenes  # noqa: E402

OUT_DIR = os.path.join(HERE, "out")
HIP_DIR = os.path.normpath(os.path.join(HERE, "..", "..", "examples", "bench"))
# The README's chart: every latest.svg drawn is copied over it
README_CHART = os.path.normpath(os.path.join(HERE, "..", "..", "docs", "images", "benchmark.svg"))
KIND_NAMES = bench_chart.KIND_NAMES  # box3d -> "Box3D (DOP)", ...
SOP_OF = {"box3d": "box3dsop", "bullet": "bulletsop"}  # a solver's DOP kind -> its SOP kind
RESULTS_DIR = os.path.join(OUT_DIR, "results")  # <scenario>.json: the latest record of each variant and solver


# ---------------------------------------------------------------------------
# Parameters
# ---------------------------------------------------------------------------


def parse_value(text):
    try:
        return json.loads(text)
    except ValueError:
        return text


def parse_spec(token):
    """`name` or `name:key=value,key=value` -> (name, overrides or None)."""
    name, _, rest = token.partition(":")
    if name not in bench_scenes.SCENARIOS:
        raise SystemExit(f"unknown scenario {name}. Use --list.")
    if not rest:
        return name, None
    overrides = {}
    for item in rest.split(","):
        key, _, value = item.partition("=")
        overrides[key.strip()] = parse_value(value.strip())
    return name, overrides


def label_of(name, params, shown):
    return name + (":" + ",".join(f"{k}={params[k]}" for k in shown if k in params) if shown else "")


def hip_name(name, params, shown):
    """pile:n=5000 -> pile_n-5000.hip"""
    text = name + "".join(f"_{k}-{params[k]}" for k in shown if k in params)
    return re.sub(r"[^A-Za-z0-9_.-]+", "-", text) + ".hip"


# ---------------------------------------------------------------------------
# The child: one scene, one solver
# ---------------------------------------------------------------------------


def stage_times(stats, dop_path, sop_path=None):
    """{stage or node name: {frame: ms}} from a Performance Monitor stats tree: the solver's stages (nodes named
    {Category}/{Stage}, nested as the Bullet solver's are, keyed here as Category/Stage; Category alone is left out)
    and the time of each node directly in the DOP network (as node:<name>, children included). With sop_path (the
    Box3D Solver SOP), also each node directly in the asset as sop:<name>, children included: its own SOP nodes, and
    sop:dopnet, the inner DOP network as a whole. The tree follows the node paths, not the cook order, so a node's
    time is its own cook and its children's, never that of the nodes it pulls from."""
    out = {}

    def add(name, frames):
        per = out.setdefault(name, {})
        for frame, values in frames.items():
            per[int(frame)] = per.get(int(frame), 0.0) + float(values.get("Time", 0.0))

    def walk(node, chain):
        name = node.get("name", "")
        frames = node.get("stats", {}).get("0", {})
        path = node.get("path", "")
        braced = name.startswith("{") and name.endswith("}")
        if braced and name[1:].startswith("SIM_"):
            chain = []  # a solver's own node: its stages are below
        elif braced:
            chain = chain + [name[1:-1]]
            if "/" in name:  # a flat name {Category/Stage} (others' solvers)
                add(name.strip("{}"), frames)
            elif len(chain) >= 2:
                add("/".join(chain), frames)
        elif path.startswith(dop_path + "/") and "/" not in path[len(dop_path) + 1:]:
            add("node:" + name, frames)
        elif sop_path and path.startswith(sop_path + "/") and "/" not in path[len(sop_path) + 1:]:
            add("sop:" + name, frames)
        for child in node.get("children", []):
            walk(child, chain)

    walk(stats, [])
    return out


def run_child(spec, result_file):
    """Builds and plays one scene; writes a record (JSON) to result_file."""
    name, kind, params = spec["scenario"], spec["kind"], spec["params"]
    record = {"scenario": name, "kind": kind, "params": params, "threads": spec.get("threads")}
    try:
        hou.hipFile.clear(suppress_save_prompt=True)
        start = time.perf_counter()
        scene = bench_scenes.SCENARIOS[name].build(kind, dict(params))
        record["build_s"] = time.perf_counter() - start
        dop = scene.dop

        def cook():
            if scene.sop is not None:
                scene.sop.cook(force=False)
            else:
                dop.simulation().objects()

        if spec.get("threads"):
            for node in dop.children():
                if node.type().name() == "box3d_solver":
                    node.parm("autothreads").set(1)  # all of Houdini's threads, which HOUDINI_MAXTHREADS caps
        profile = None if spec.get("no_perfmon") else hou.perfMon.startProfile("bench")
        frames_ms, budget, begin = {}, spec["budget"], time.perf_counter()
        for frame in range(1, scene.frames + 1):
            t0 = time.perf_counter()
            hou.setFrame(frame)
            cook()
            frames_ms[frame] = (time.perf_counter() - t0) * 1000.0
            if time.perf_counter() - begin > budget:
                record["truncated"] = frame
                break
        record["frames_ms"] = frames_ms
        # Where each object ended up: a sanity check that the scene did what its docstring says.
        record["end"] = {}
        for obj in dop.simulation().objects():
            geo = obj.geometry()
            if geo is not None and geo.points():
                box = geo.boundingBox()
                positions = [pt.position() for pt in geo.points()]
                record["end"][obj.name()] = {"points": len(geo.points()), "min": list(box.minvec()),
                                             "max": list(box.maxvec()),
                                             "sum": [sum(p[k] for p in positions) for k in range(3)]}
        if profile is not None:
            profile.stop()
            record["stages"] = stage_times(profile.stats(), dop.path(),
                                           scene.sop.path() if scene.sop is not None else None)
        if not spec.get("no_rewind") and not record.get("truncated") and scene.frames >= 2:
            # Reset Simulation, then frame 1 and frame 2 again: new objects are only solved from frame 2, so that is
            # where the world is rebuilt (the SOPs stay cached). rewind_ms is that frame 2.
            hou.setFrame(1)
            cook()
            dop.parm("resimulate").pressButton()
            dop.cook(force=True)
            hou.setFrame(1)
            cook()
            t0 = time.perf_counter()
            hou.setFrame(2)
            cook()
            record["rewind_ms"] = (time.perf_counter() - t0) * 1000.0
        record["phases"] = [list(p) for p in scene.phases]
    except Exception:
        record["error"] = traceback.format_exc()
    with open(result_file, "w") as f:
        json.dump(record, f)
    return 0


def top_object(node):
    """The object under /obj that holds `node`."""
    while node.parent() is not None and node.parent().path() != "/obj":
        node = node.parent()
    return node


def write_hip(spec, result_file):
    """Builds the scene once per solver in spec["kinds"] into one hip file and saves it to spec["hip"]. Each solver's
    objects are named after it (b3dtest.OBJ_PREFIX) and boxed in the network; only the object showing the simulation
    is displayed, moved along +X to sit beside the previous solver's."""
    record = {"scenario": spec["scenario"], "params": spec["params"], "hip": spec["hip"]}
    try:
        hou.hipFile.clear(suppress_save_prompt=True)
        obj = hou.node("/obj")
        frames, right = 1, None
        for row, kind in enumerate(spec["kinds"]):
            before = set(obj.children())
            b3dtest.OBJ_PREFIX = kind + "_"
            try:
                scene = bench_scenes.SCENARIOS[spec["scenario"]].build(kind, dict(spec["params"]))
            finally:
                b3dtest.OBJ_PREFIX = ""
            frames = max(frames, scene.frames)
            made = [n for n in obj.children() if n not in before]
            shown = top_object(scene.sop if scene.sop is not None else scene.dop)
            # Width of the scene on frame 1: its source objects (pieces, ground, colliders) and the shown one's output.
            hou.setFrame(1)
            lo, hi = None, None
            for node in made:
                sop = node.displayNode() if node.type().name() == "geo" else None
                geo = sop.geometry() if sop is not None else None
                if geo is not None and geo.points():
                    box = geo.boundingBox()
                    lo = box.minvec()[0] if lo is None else min(lo, box.minvec()[0])
                    hi = box.maxvec()[0] if hi is None else max(hi, box.maxvec()[0])
            lo, hi = (lo, hi) if lo is not None else (-5.0, 5.0)
            tx = 0.0 if right is None else right + max(2.0, 0.15 * (hi - lo)) - lo
            right = tx + hi
            for node in made:
                node.setDisplayFlag(node == shown)
            shown.parm("tx").set(tx)
            for col, node in enumerate(made):
                node.setPosition(hou.Vector2(col * 3.0, -row * 2.5))
            netbox = obj.createNetworkBox(kind)
            netbox.setComment(KIND_NAMES.get(kind, kind))
            for node in made:
                netbox.addItem(node)
            netbox.fitAroundContents()
        hou.playbar.setFrameRange(1, frames)
        hou.playbar.setPlaybackRange(1, frames)
        hou.setFrame(1)
        os.makedirs(os.path.dirname(spec["hip"]), exist_ok=True)
        hou.hipFile.save(spec["hip"], save_to_recent_files=False)
    except Exception:
        record["error"] = traceback.format_exc()
    with open(result_file, "w") as f:
        json.dump(record, f)
    return 0


# ---------------------------------------------------------------------------
# The parent: spawn the runs, summarise
# ---------------------------------------------------------------------------


def hython_path():
    hfs = os.environ.get("HFS")
    if hfs:
        for exe in ("hython.exe", "hython"):
            path = os.path.join(hfs, "bin", exe)
            if os.path.exists(path):
                return path
    return sys.executable


def run_isolated(spec):
    fd, result_file = tempfile.mkstemp(suffix=".json")
    os.close(fd)
    os.remove(result_file)
    cmd = [hython_path(), os.path.abspath(__file__), "--child", json.dumps(spec), "--result-file", result_file]
    env = dict(os.environ)
    if spec.get("threads"):
        env["HOUDINI_MAXTHREADS"] = str(spec["threads"])
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, errors="replace", env=env,
                              timeout=spec["budget"] * 3 + 600)
        tail = "\n".join(((proc.stdout or "") + (proc.stderr or "")).strip().splitlines()[-8:])
    except subprocess.TimeoutExpired:
        return {**spec, "error": "no result (hang?)"}
    if not os.path.exists(result_file):
        return {**spec, "error": f"hython exited with code {proc.returncode} and no result:\n{tail}"}
    with open(result_file) as f:
        record = json.load(f)
    os.remove(result_file)
    return record


def percentile(values, q):
    values = sorted(values)
    return values[min(len(values) - 1, int(q * len(values)))]


def summarise(record):
    """Adds `phase_stats` ({label: median / p95 / max / mean / frames}) and `stage_means` ({stage: {label: ms}})."""
    if "error" in record or "frames_ms" not in record:
        return record
    frames = {int(f): ms for f, ms in record["frames_ms"].items()}
    record["first_ms"] = frames.get(1)
    stats, labels = {}, []
    # Frame 1 on its own: the scene's SOPs cook and the world is first built there.
    for label, lo, hi in [["first", 1, 1]] + record["phases"]:
        values = [ms for f, ms in frames.items() if lo <= f <= hi]
        if values:
            labels.append((label, lo, hi))
            stats[label] = {"median": statistics.median(values), "p95": percentile(values, 0.95),
                            "max": max(values), "mean": statistics.fmean(values), "frames": len(values)}
    record["phase_stats"] = stats
    means = {}
    for stage, per_frame in (record.get("stages") or {}).items():
        per_frame = {int(f): v for f, v in per_frame.items()}  # JSON keys are strings
        per_phase = {}
        for label, lo, hi in labels:
            values = [per_frame.get(f, 0.0) for f in range(lo, hi + 1) if f in frames]
            per_phase[label] = statistics.fmean(values) if values else 0.0
        means[stage] = per_phase
    record["stage_means"] = means
    return summarise_total(record)


def summarise_total(record):
    record["total_s"] = sum(float(v) for v in record["frames_ms"].values()) / 1000.0
    return record


def median_run(records):
    """The run with the median total time (a run that failed is never the one kept if another succeeded)."""
    good = [r for r in records if "error" not in r]
    if not good:
        return records[0]
    good.sort(key=lambda r: r["total_s"])
    return good[len(good) // 2]


def ms(value):
    return "     -" if value is None else f"{value:6.1f}" if value < 1000 else f"{value:6.0f}"


def print_record(record, show_stages):
    head = f"  {KIND_NAMES.get(record['kind'], record['kind']):12}"
    if "error" in record:
        print(f"{head} ERROR {record['error'].strip().splitlines()[-1] if record['error'].strip() else ''}")
        print("        " + record["error"].strip().replace("\n", "\n        "))
        return
    parts = [f"first {ms(record.get('first_ms'))}"]
    for label, s in record["phase_stats"].items():
        if label != "first":
            parts.append(f"{label} {ms(s['median'])} (p95 {ms(s['p95']).strip()}, max {ms(s['max']).strip()})")
    if record.get("rewind_ms") is not None:
        parts.append(f"rewind {ms(record['rewind_ms']).strip()}")
    if record.get("truncated"):
        parts.append(f"STOPPED at frame {record['truncated']} (budget)")
    print(head + "  " + " | ".join(parts) + "   [ms per frame]")
    if show_stages and record.get("stage_means"):
        labels = list(record["phase_stats"])
        rows = sorted(record["stage_means"].items(), key=lambda kv: -max(kv[1].values() or [0]))
        print("         stage (mean ms per frame)".ljust(60) + "".join(f"{lab:>10}" for lab in labels))
        for stage, per in rows:
            if max(per.values() or [0]) < 0.05:
                continue
            print("         " + stage.ljust(51) + "".join(f"{per.get(lab, 0):10.2f}" for lab in labels))


def key_of(record):
    return json.dumps([record["scenario"], record["params"], record["kind"], record.get("threads")], sort_keys=True)


def store(record):
    """Puts one record in its scenario's results file: it replaces the same variant in the same solver, and records of
    a sweep variant that the scenario no longer has are dropped. `sweep` is whether the record belongs to the sweep,
    which is what the chart draws."""
    name = record["scenario"]
    sc = bench_scenes.SCENARIOS[name]
    sweep = {json.dumps({**sc.defaults, **v}, sort_keys=True) for v in sc.sweep}

    def in_sweep(r):
        return not r.get("threads") and json.dumps(r["params"], sort_keys=True) in sweep

    record["sweep"] = in_sweep(record)
    path = os.path.join(RESULTS_DIR, name + ".json")
    kept = [r for r in bench_chart.load(path) if key_of(r) != key_of(record) and (not r.get("sweep") or in_sweep(r))]
    os.makedirs(RESULTS_DIR, exist_ok=True)
    with open(path + ".tmp", "w") as f:  # a run stopped while writing leaves the old file whole
        json.dump(kept + [record], f)
    os.replace(path + ".tmp", path)


def print_comparison(records, old, label):
    """new / old per phase, for the records that `old` has the same run of."""
    old = {key_of(r): r for r in old}
    if not any(key_of(r) in old for r in records):
        return
    print(f"\nAgainst {label} (new / old, per phase median; below 1 is faster)")
    for r in records:
        before = old.get(key_of(r))
        if not before or "phase_stats" not in r or "phase_stats" not in before:
            continue
        cells = []
        for label, s in r["phase_stats"].items():
            if label in before["phase_stats"] and before["phase_stats"][label]["median"] > 0:
                cells.append(f"{label} {s['median'] / before['phase_stats'][label]['median']:.2f}")
        shown = ",".join(f"{k}={v}" for k, v in r["params"].items())
        print(f"  {r['scenario']}:{shown} {r['kind']}: " + ", ".join(cells))


def sop_overhead(records):
    """[(label, [(phase, dop ms, sop ms)])] for every variant that ran in both a solver's DOP and its SOP (Box3D, Bullet),
    per phase (frame 1, the scene's phases) in median ms per frame, and `rewind` (the world rebuild)."""
    pairs = {}
    for r in records:
        for dop_kind, sop_kind in SOP_OF.items():
            if "phase_stats" in r and r["kind"] in (dop_kind, sop_kind):
                key = (r["scenario"], json.dumps(r["params"], sort_keys=True), r.get("threads"), dop_kind)
                pairs.setdefault(key, {})[r["kind"]] = r
    rows = []
    for (name, _, _, dop_kind), kinds in pairs.items():
        if len(kinds) != 2:
            continue
        dop, sop = kinds[dop_kind], kinds[SOP_OF[dop_kind]]
        cells = [(label, dop["phase_stats"][label]["median"], s["median"])
                 for label, s in sop["phase_stats"].items() if label in dop["phase_stats"]]
        if dop.get("rewind_ms") is not None and sop.get("rewind_ms") is not None:
            cells.append(("rewind", dop["rewind_ms"], sop["rewind_ms"]))
        shown = ",".join(f"{k}={v}" for k, v in sop["params"].items())
        rows.append((f"{name}:{shown}  [{KIND_NAMES[SOP_OF[dop_kind]]} / {KIND_NAMES[dop_kind]}]", cells))
    return rows


def print_sop_overhead(records):
    rows = sop_overhead(records)
    if not rows:
        return
    print("\nSOP against DOP: a solver's (SOP) / its (DOP), median ms per frame (above 1 is what the SOP adds)")
    for label, cells in rows:
        print(f"  {label}")
        print("    " + " | ".join(f"{phase} {dop:.1f} -> {sop:.1f} ms (x{sop / dop:.2f})" if dop > 0 else f"{phase} -"
                                  for phase, dop, sop in cells))


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("scenarios", nargs="*", help="scenario names, or name:key=value,... for one variant")
    parser.add_argument("--list", action="store_true")
    parser.add_argument("--kinds", help="solvers to run: box3d (Box3D DOP), box3dsop (Box3D SOP), bullet (Bullet DOP), "
                        "bulletsop (Bullet SOP) (default: the ones the scenario has)")
    parser.add_argument("--repeat", type=int, default=1, help="runs per variant; the median-total run is kept")
    parser.add_argument("--budget", type=float, default=600.0, help="seconds of stepping before a run stops early")
    parser.add_argument("--threads", type=int, help="HOUDINI_MAXTHREADS for the runs, Box3D on all of them")
    parser.add_argument("--no-stages", action="store_true", help="do not print the Performance Monitor stages")
    parser.add_argument("--no-perfmon", action="store_true", help="do not record the Performance Monitor")
    parser.add_argument("--no-rewind", action="store_true", help="skip the reset and second frame 1")
    parser.add_argument("--compare", help="results to compare with instead of the ones replaced: a file or a folder of them")
    parser.add_argument("--no-chart", action="store_true", help="do not draw the SVG bar chart")
    parser.add_argument("--hip", action="store_true",
                        help="also save each variant, both solvers side by side, to examples/bench/ as a hip file")
    parser.add_argument("--hip-only", action="store_true", help="save the hip files (--hip) and time nothing")
    parser.add_argument("--child", help=argparse.SUPPRESS)
    parser.add_argument("--result-file", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.child:
        spec = json.loads(args.child)
        return (write_hip if spec.get("hip") else run_child)(spec, args.result_file)
    if args.list:
        for name, sc in bench_scenes.SCENARIOS.items():
            kinds = ", ".join(sc.kinds) + (" (by its parameters)" if sc.kinds_for else "")
            print(f"{name:10} {sc.doc}\n{'':10} kinds {kinds}\n{'':10} defaults {sc.defaults}; sweep {sc.sweep}\n")
        return 0
    wanted = args.scenarios or list(bench_scenes.SCENARIOS)
    asked = [k for k in args.kinds.split(",") if k] if args.kinds else None
    records, hip_failed = [], False
    old = bench_chart.load(args.compare or RESULTS_DIR)
    if args.compare and not old:
        raise SystemExit(f"no results in {args.compare}")
    for token in wanted:
        name, overrides = parse_spec(token)
        sc = bench_scenes.SCENARIOS[name]
        variants = [overrides] if overrides is not None else sc.sweep
        for variant in variants:
            params = {**sc.defaults, **variant}
            shown = sorted(set(variant) | ({"n"} & set(params)))
            print(f"\n{label_of(name, params, shown)}", flush=True)
            available = sc.kinds_for(params) if sc.kinds_for else sc.kinds
            kinds = asked or list(available)
            if args.hip or args.hip_only:
                hip_kinds = [k for k in kinds if k in available]
                path = os.path.join(HIP_DIR, hip_name(name, params, shown))
                out = run_isolated({"hip": path, "scenario": name, "params": params, "kinds": hip_kinds,
                                    "budget": args.budget})
                if "error" in out:
                    hip_failed = True
                    print("  hip    ERROR\n        " + out["error"].strip().replace("\n", "\n        "))
                else:
                    print(f"  hip    {path}")
            for kind in kinds:
                if kind not in available or args.hip_only:
                    continue
                runs = []
                for _ in range(max(args.repeat, 1)):
                    spec = {"scenario": name, "kind": kind, "params": params, "threads": args.threads,
                            "budget": args.budget, "no_perfmon": args.no_perfmon, "no_rewind": args.no_rewind}
                    runs.append(summarise(run_isolated(spec)))
                record = median_run(runs)
                records.append(record)
                store(record)
                print_record(record, not args.no_stages)
                sys.stdout.flush()
    if args.hip_only:
        return 1 if hip_failed else 0
    print_sop_overhead(records)
    print(f"\nSaved to {RESULTS_DIR}")
    if not args.no_chart:
        chart = os.path.join(OUT_DIR, "latest.svg")
        if bench_chart.write(bench_chart.load(RESULTS_DIR), chart):
            shutil.copyfile(chart, README_CHART)
            print(f"Chart: {chart}, copied to {README_CHART}")
        else:
            print("No chart: it needs a sweep variant that ran in both Box3D and Bullet.")
    print_comparison(records, old, args.compare or "the results replaced")
    return 1 if hip_failed or any("error" in r for r in records) else 0


if __name__ == "__main__":
    sys.exit(main())
