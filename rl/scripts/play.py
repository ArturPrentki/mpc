"""Play a checkpoint and export it to ONNX (Isaac Lab's rsl_rl play script).

    ./isaaclab.sh -p <repo>/rl/scripts/play.py --task Isaac-Go2-Residual-Play-v0 \
        --num_envs 16 --load_run <run dir name>

The script writes logs/rsl_rl/go2_residual/<run>/exported/policy.onnx; check it
with rl/scripts/check_policy.py before using it on the robot.
"""

from _isaaclab_script import run

if __name__ == "__main__":
    run("play.py")
