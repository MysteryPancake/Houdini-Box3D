# Test layout

Where each file under `tests/` lives and what it holds. The rest of the tree: [layout.md](layout.md). Index and
rules: [CLAUDE.md](../../CLAUDE.md).

```
tests/
  core_*.cpp          One exe per area: smoke, physics (with physics_shapes.cpp and physics_bodies.cpp), mesh,
                      heightfield, ground, quadrics, threads, taskrunner, worlds, joints, glue, sidefx,
                      compound, rbdobject
  cmake/              test_houdini_install.cmake: the Houdini install search's version sorting against fake folders
                      (cmake -P)
  TestUtil.h, WorldTestUtil.h, KeyedWorld.h
                      Shared helpers: CHECK macro, box / joint / step helpers, a world keyed by caller ids
  houdini/            Houdini checks: run_tests.py (runner), checks_*.py (tests by area, listed in the runner's
                      MODULES; each opens with a docstring naming its area, and checks_sop*, checks_output,
                      checks_packed and checks_geometry share helpers in *_common.py), b3dtest.py (helpers),
                      review.py (tidies saved scenes), baseline.json; out/ holds last_results.json (git-ignored).
                      bench.py + bench_scenes.py: timing runs of Box3D (DOP, SOP) and Bullet, outside run_tests.py
                      (benchmarks.md); agent_oracle.py: dumps what a solver does to the agents of SideFX's crowd
                      ragdoll examples (todo.md, "Agent ragdolls")
  python/             test_harness.py: checks on the Houdini scripts that need no Houdini (stand-in `hou`)
```
