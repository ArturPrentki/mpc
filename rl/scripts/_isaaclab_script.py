"""Runs one of Isaac Lab's rsl_rl scripts with the go2_residual tasks registered."""

import os
import runpy
import sys

RL_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))


def run(name: str):
    sys.path.insert(0, RL_DIR)
    import go2_residual  # noqa: F401  (registers the gym ids; no Isaac imports)

    root = os.environ.get("ISAACLAB_PATH", "/workspace/isaaclab")
    script = os.path.join(root, "scripts", "reinforcement_learning", "rsl_rl", name)
    if not os.path.isfile(script):
        sys.exit(f"{script} not found: set ISAACLAB_PATH to the Isaac Lab checkout")
    sys.argv = [script] + sys.argv[1:]
    # run_path() does not do this; the scripts import cli_args.py next to them
    sys.path.insert(0, os.path.dirname(script))
    runpy.run_path(script, run_name="__main__")
