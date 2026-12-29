"""Dumps what a solver does to the agents of SideFX's crowd ragdoll examples (PinnedRagdolls, PartialRagdolls), frame by
frame: the per-transform arrays on the agent's point and the posed agent. The RBD Bullet Solver is the oracle for the
agent ragdoll support (docs/agents/agent-ragdolls-bullet.md).

    hython tools/dev/agent_oracle.py [bullet|box3d] [PinnedRagdolls|PartialRagdolls] [frames...]

`box3d` swaps the Box3D Solver in for the example's Bullet solver (in its Multiple Solver). Needs the examples in the
Houdini install (help/examples/nodes/dop/crowdsolver). Prints, per frame and for the first agent: its point's P and
orient, the posed hand transform, and per rig transform with a body: the arrays' pivot + trans (the body's centre of
mass), orient, v, w and mass."""

import os
import sys

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "tests", "houdini"))

import hou  # noqa: E402

from b3dtest import load_crowd_example  # noqa: E402


def chunks(values, size):
    values = list(values)
    return [tuple(round(x, 3) for x in values[i * size:(i + 1) * size]) for i in range(len(values) // size)]


def dump(example, solver, frames):
    crowd, sim = load_crowd_example(example, solver)
    for f in frames:
        hou.setFrame(f)
        obj = next((o for o in sim.simulation().objects()
                    if o.geometry() is not None and o.geometry().prims() and o.geometry().prims()[0].type().name() == "Agent"), None)
        if obj is None:
            print(f"frame {f}: no agent object")
            continue
        geo = obj.geometry()
        pt, prim = geo.points()[0], geo.prims()[0]
        rig = prim.rig()
        names = [rig.transformName(i) for i in range(rig.transformCount())]
        print(f"=== {solver} {example} frame {f}: {len(geo.points())} agents, agent 0 at "
              f"{tuple(round(c, 3) for c in pt.position())}, orient {tuple(round(c, 3) for c in pt.attribValue('orient'))}")
        arrays = {a: pt.attribValue(a) for a in ("trans_agent", "orient_agent", "pivot_agent", "v_agent", "w_agent",
                                                 "mass_agent", "active_agent") if geo.findPointAttrib(a) is not None}
        if not arrays.get("trans_agent"):
            print("  the per-transform arrays are empty")
            continue
        trans, orient = chunks(arrays["trans_agent"], 3), chunks(arrays["orient_agent"], 4)
        pivot, vel, ang = chunks(arrays["pivot_agent"], 3), chunks(arrays["v_agent"], 3), chunks(arrays["w_agent"], 3)
        mass, active = arrays["mass_agent"], arrays["active_agent"]
        for i, name in enumerate(names):
            if mass[i] <= 0:
                continue
            com = tuple(round(pivot[i][k] + trans[i][k], 3) for k in range(3))
            print(f"  {i:2d} {name[:30]:30s} active {active[i]} mass {mass[i]:6.2f} centre {com} orient {orient[i]} "
                  f"v {vel[i]} w {ang[i]}")


if __name__ == "__main__":
    args = sys.argv[1:]
    solver = args.pop(0) if args and args[0] in ("bullet", "box3d") else "bullet"
    example = args.pop(0) if args and not args[0].isdigit() else "PinnedRagdolls"
    dump(example, solver, [int(a) for a in args] or [1, 12])
