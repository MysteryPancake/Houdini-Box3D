"""Checks of the Box3D plugin in Houdini, for items in "Unverified"
(docs/agents/status.md). Each test builds its own scene from scratch, simulates it and prints
PASS / FAIL (or INFO for comparisons that need a human verdict). The tests live in the
checks_*.py modules next to this file; this is the runner.

Run from the repository root, with the plugin built (build.bat copies it to the dso folder):

    hython tests/houdini/run_tests.py                 # every test
    hython tests/houdini/run_tests.py two_rbd network # some tests (names below)
    hython tests/houdini/run_tests.py --list
    hython tests/houdini/run_tests.py network --repeat 20   # for intermittent crashes
    hython tests/houdini/run_tests.py --failed        # only what failed (or never ran) last time
    hython tests/houdini/run_tests.py --failed --info # ... plus the INFO results
    hython tests/houdini/run_tests.py baseline --update-baseline  # record baseline.json again

On Windows, test.bat (in the repository root) finds Houdini and runs this.

Each test runs in its own hython process, so a crash (CRASH) doesn't stop the others. Each
test's scene is saved to examples/tests/<test>.hip to open and inspect afterwards (laid out,
spaced apart in the viewport and annotated with sticky notes: review.py), and each
test's latest result to tests/houdini/out/last_results.json (what --failed reads).
Exit code 1 if anything failed, errored or crashed.
"""

import argparse
import json
import os
import subprocess
import sys
import tempfile
import traceback

# No __pycache__ next to the scripts (b3dtest is imported from this folder). The child
# processes run this file too, so they inherit it.
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
# Some checks build the benchmarks' scenes (bench_scenes).
sys.path.insert(1, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "bench"))

import hou  # noqa: E402

import checks_affectors  # noqa: E402
import checks_agent  # noqa: E402
import checks_aging  # noqa: E402
import checks_assets  # noqa: E402
import checks_bullet_cone_twist  # noqa: E402
import checks_bullet_joints  # noqa: E402
import checks_bullet_motion  # noqa: E402
import checks_bullet_rbd_object  # noqa: E402
import checks_bullet_shapes  # noqa: E402
import checks_caches  # noqa: E402
import checks_colliders  # noqa: E402
import checks_constraints  # noqa: E402
import checks_contact  # noqa: E402
import checks_core  # noqa: E402
import checks_defaults  # noqa: E402
import checks_determinism  # noqa: E402
import checks_geometry  # noqa: E402
import checks_glue  # noqa: E402
import checks_glue_compound  # noqa: E402
import checks_heightfield  # noqa: E402
import checks_joints  # noqa: E402
import checks_mixing  # noqa: E402
import checks_output  # noqa: E402
import checks_packed  # noqa: E402
import checks_pieces  # noqa: E402
import checks_regress  # noqa: E402
import checks_robustness  # noqa: E402
import checks_solver  # noqa: E402
import checks_sop  # noqa: E402
import checks_sop_animated  # noqa: E402
import checks_sop_collision  # noqa: E402
import checks_sop_constraints  # noqa: E402
import checks_sop_deforming  # noqa: E402
import checks_sop_emit  # noqa: E402
import checks_sop_move_pieces  # noqa: E402
import checks_sop_output  # noqa: E402
import checks_sop_pins  # noqa: E402
import checks_sop_world_scale  # noqa: E402
import checks_sources  # noqa: E402
import checks_wind  # noqa: E402
import review  # noqa: E402
import b3dtest  # noqa: E402
from b3dtest import Result, SetupError  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
# Each test's saved scene, beside the example scenes (examples/ is git-ignored).
HIP_DIR = os.path.join(os.path.dirname(os.path.dirname(HERE)), "examples", "tests")

# Every test, in run order: module by module.
MODULES = [checks_core, checks_solver, checks_output, checks_packed, checks_pieces, checks_geometry,
           checks_constraints, checks_sources, checks_caches, checks_colliders, checks_affectors, checks_aging,
           checks_glue, checks_glue_compound, checks_joints, checks_mixing, checks_bullet_shapes,
           checks_bullet_rbd_object, checks_bullet_joints, checks_bullet_cone_twist, checks_bullet_motion,
           checks_determinism, checks_contact, checks_robustness, checks_heightfield, checks_sop,
           checks_sop_world_scale, checks_sop_deforming, checks_sop_move_pieces, checks_sop_emit,
           checks_sop_animated, checks_sop_output, checks_sop_constraints, checks_sop_pins, checks_sop_collision,
           checks_assets, checks_agent, checks_regress, checks_wind, checks_defaults]
TESTS = {}
for module in MODULES:
    for name, fn in module.TESTS.items():
        assert name not in TESTS, f"duplicate test name {name}"
        TESTS[name] = fn


def run_child(name, hip_dir, result_file):
    """Runs one test in this process and writes its results to result_file (JSON)."""
    hou.hipFile.clear(suppress_save_prompt=True)
    b3dtest.KEPT.clear()
    try:
        got = TESTS[name]()
    except SetupError as e:
        got = [Result(name, Result.SETUP, str(e))]
    except Exception:
        got = [Result(name, Result.ERROR, traceback.format_exc())]
    try:
        ignored = b3dtest.disabled_parm_notes()
        if ignored:
            got.append(Result(name, Result.INFO, "disabled parameters set by the test (Houdini ignores them): "
                              + ", ".join(ignored)))
    except Exception:
        traceback.print_exc()
    try:
        # A test that cleared its scene kept a copy of it (b3dtest.keep_scene): that is the one saved.
        if b3dtest.KEPT:
            hou.hipFile.load(b3dtest.KEPT[0], suppress_save_prompt=True, ignore_load_warnings=True)
    except hou.OperationFailed:
        traceback.print_exc()
    try:
        # Laid out, spaced and annotated for a person to open; never allowed to affect the result.
        review.tidy_for_review(name, TESTS[name], [(r.status, r.message) for r in got])
    except Exception:
        traceback.print_exc()
    try:
        hou.hipFile.save(os.path.join(hip_dir, f"{name}.hip"))
    except hou.OperationFailed:
        pass
    with open(result_file, "w") as f:
        json.dump([[r.status, r.message] for r in got], f)
    return 0


def hython_path():
    hfs = os.environ.get("HFS")
    if hfs:
        for exe in ("hython.exe", "hython"):
            path = os.path.join(hfs, "bin", exe)
            if os.path.exists(path):
                return path
    return sys.executable


def run_isolated(name, hip_dir):
    """Runs one test in a separate hython process. A crash (no results written) is reported as
    CRASH with the end of the process's output."""
    fd, result_file = tempfile.mkstemp(suffix=".json")
    os.close(fd)
    os.remove(result_file)
    cmd = [hython_path(), os.path.abspath(__file__), "--child", name, "--hips", hip_dir,
           "--result-file", result_file]
    env = dict(os.environ, **getattr(TESTS[name], "env", {}))  # e.g. HOUDINI_MAXTHREADS=1
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, errors="replace",
                              timeout=1800, env=env)
        output = (proc.stdout or "") + (proc.stderr or "")
        code = proc.returncode
        if os.environ.get("BOX3DDOP_TEST_LOG"):  # a debug build's [b3dop] lines, else dropped
            for line in output.splitlines():
                if line.startswith("[b3dop]"):
                    print(line, flush=True)
    except subprocess.TimeoutExpired:
        return [Result(name, Result.CRASH, "no result after 30 minutes (hang?)")]
    if not os.path.exists(result_file):
        tail = "\n".join(output.strip().splitlines()[-12:])
        return [Result(name, Result.CRASH, f"hython exited with code {code} and no result. End of its output:\n{tail}")]
    with open(result_file) as f:
        data = json.load(f)
    os.remove(result_file)
    return [Result(name, status, message) for status, message in data]


# Worst first: a test's overall status is the worst of its results.
SEVERITY = [Result.CRASH, Result.ERROR, Result.SETUP, Result.FAIL, Result.INFO, Result.PASS]
NEEDS_RERUN = {Result.CRASH, Result.ERROR, Result.SETUP, Result.FAIL}


def worst(statuses):
    return min(statuses, key=SEVERITY.index) if statuses else Result.PASS


def load_last(path):
    """{test name: overall status} from the last runs, or {} if there is none yet."""
    try:
        with open(path) as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}


def save_last(path, last):
    with open(path, "w") as f:
        json.dump(dict(sorted(last.items())), f, indent=1)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("tests", nargs="*", help="tests to run (default: all)")
    parser.add_argument("--list", action="store_true", help="list the tests and exit")
    parser.add_argument("--hips", default=HIP_DIR, help="folder for each test's saved .hip")
    parser.add_argument("--out", default=os.path.join(HERE, "out"),
                        help="folder for last_results.json (what --failed reads)")
    parser.add_argument("--repeat", type=int, default=1,
                        help="run the selected tests this many times (for intermittent crashes)")
    parser.add_argument("--failed", action="store_true",
                        help="run only the tests whose last result was FAIL, ERROR, SETUP or CRASH, and tests that "
                             "have never run")
    parser.add_argument("--info", action="store_true", help="with --failed: also the tests whose last result was INFO")
    parser.add_argument("--update-baseline", action="store_true",
                        help="the baseline test records its result as the new baseline.json instead of comparing "
                             "(after an intended change of behaviour)")
    parser.add_argument("--child", help=argparse.SUPPRESS)
    parser.add_argument("--result-file", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.child:
        return run_child(args.child, args.hips, args.result_file)
    if args.update_baseline:
        os.environ[checks_regress.UPDATE_ENV] = "1"  # the test processes inherit it
    if args.list:
        for module in MODULES:
            print(f"[{module.__name__}]")
            for name, fn in module.TESTS.items():
                print(f"  {name:22} {' '.join(fn.__doc__.split())}")
        return 0
    unknown = [t for t in args.tests if t not in TESTS]
    if unknown:
        print(f"unknown test(s): {', '.join(unknown)}. Use --list.")
        return 2
    os.makedirs(args.out, exist_ok=True)
    os.makedirs(args.hips, exist_ok=True)
    last_path = os.path.join(args.out, "last_results.json")
    last = load_last(last_path)

    selected = list(args.tests or TESTS)
    if args.failed:
        wanted = NEEDS_RERUN | ({Result.INFO} if args.info else set())
        selected = [t for t in selected if t not in last or last[t] in wanted]
        if not selected:
            print("Nothing to re-run: every test passed last time" + ("" if args.info else " (or was INFO; add --info)")
                  + ". Run without --failed for all of them.")
            return 0
        print(f"Re-running {len(selected)} test(s) that failed or never ran: {', '.join(selected)}", flush=True)

    results = []
    for run in range(1, max(args.repeat, 1) + 1):
        if args.repeat > 1:
            print(f"=== run {run} of {args.repeat}", flush=True)
        for name in selected:
            print(f"--- {name}", flush=True)
            got = run_isolated(name, args.hips)
            for r in got:
                print(f"  {r.status:5}  {r.message}", flush=True)
            results.extend(got)
            # Recorded as each test finishes, so an interrupted run still updates what it covered.
            # With --repeat, the worst of the repeats is kept.
            status = worst([r.status for r in got])
            if run > 1 and name in last:
                status = worst([status, last[name]])
            last[name] = status
            save_last(last_path, last)

    print("\nSummary")
    for status in (Result.PASS, Result.FAIL, Result.INFO, Result.SETUP, Result.ERROR, Result.CRASH):
        n = sum(r.status == status for r in results)
        if n:
            print(f"  {status:5} {n}")
    if any(r.status == Result.SETUP for r in results):
        print("\nSETUP means this script guessed a node or parameter name wrong for your Houdini version;"
              " the message lists the real names. It is not a plugin failure.")
    still = sorted(t for t, st in last.items() if st in NEEDS_RERUN and t in TESTS)
    if still:
        print(f"\nTo re-run what still fails: test.bat --failed   ({len(still)}: {', '.join(still)})")
    bad = any(r.status in NEEDS_RERUN for r in results)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
