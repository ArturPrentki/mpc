"""Train the residual policy with Isaac Lab's rsl_rl train script.

    ./isaaclab.sh -p <repo>/rl/scripts/train.py --task Isaac-Go2-Residual-v0 \
        --headless --num_envs 512

All arguments are passed to Isaac Lab's scripts/reinforcement_learning/rsl_rl/train.py.
"""

from _isaaclab_script import run

if __name__ == "__main__":
    run("train.py")
