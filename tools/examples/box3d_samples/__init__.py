"""Box3D's own samples (extern/box3d/samples) as Houdini scenes, one module per sample source file.

make_examples.py builds them into examples/<category>/<sample>.hip.
Which samples port and how: docs/agents/sample-port-plan.md.
"""

from . import (benchmark, bodies, compound, continuous, determinism, events, ghost, issues, joints, mesh,  # register
               ragdoll, restitution, robustness, shapes, stacking, world)
from .common import SAMPLES, start_scene

__all__ = ["SAMPLES", "start_scene", "benchmark", "bodies", "compound", "continuous", "determinism", "events", "ghost",
           "issues", "joints", "mesh", "ragdoll", "restitution", "robustness", "shapes", "stacking", "world"]
