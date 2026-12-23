# Training container

One image with Isaac Lab, the controller bindings (`wbc_py`) and the
`go2_residual` task. It runs the same on a workstation, RDRC061, or any
machine with an NVIDIA RTX GPU. All commands below run from the repository
root.

## Host requirements

- NVIDIA driver, plus the NVIDIA Container Toolkit. Check with
  `docker run --rm --gpus all ubuntu nvidia-smi`.
- Docker with the compose plugin.
- Access to the base image. NVIDIA's Isaac Lab images are on `nvcr.io`; if
  the pull is refused, run `docker login nvcr.io` with an NGC API key. You can
  also build Isaac Lab's own image (`./docker/container.py start base` in an
  Isaac Lab checkout) and use it, or reuse the image of an existing Isaac Lab
  container (`docker ps --format '{{.Names}} {{.Image}}'`).

## Build

```bash
docker compose -f rl/docker/docker-compose.yml build
```

To use another base image (an Isaac Lab version tag, `isaac-lab-base`, ...):

```bash
ISAACLAB_BASE_IMAGE=isaac-lab-base docker compose -f rl/docker/docker-compose.yml build
```

The build compiles `wbc_py` and runs its tests: a broken build fails here,
not halfway through training. The first build pulls a large image (tens of
GB), so it takes a while.

## Run

Smoke test with the window (16 robots, 5 iterations):

```bash
xhost +local:
docker compose -f rl/docker/docker-compose.yml run --rm train rl/scripts/train.py --task Isaac-Go2-Residual-v0 --num_envs 16 --max_iterations 5
```

Training (headless; about 16 envs per CPU core, check with `nproc`):

```bash
docker compose -f rl/docker/docker-compose.yml run --rm train rl/scripts/train.py --task Isaac-Go2-Residual-v0 --headless --num_envs 128
```

For RL + WBC without the MPC, use `Isaac-Go2-Wbc-v0` instead (about 32 envs per
CPU core), see `docs/rl_wbc.md`.

Play, export to ONNX, then check the policy:

```bash
docker compose -f rl/docker/docker-compose.yml run --rm train rl/scripts/play.py --task Isaac-Go2-Residual-Play-v0 --num_envs 16 --load_run <run>
docker compose -f rl/docker/docker-compose.yml run --rm --entrypoint bash train -c '$ISAACLAB_PATH/isaaclab.sh -p rl/scripts/check_policy.py logs/rsl_rl/go2_residual/<run>/exported/policy.onnx --out logs/go2_policy_v1'
```

Shell inside the container:

```bash
docker compose -f rl/docker/docker-compose.yml run --rm --entrypoint bash train
```

Checkpoints, TensorBoard logs and exported policies go to `logs/` in the
repository on the host. `rl/` is mounted too, so you can edit the task
(rewards, randomization) without rebuilding, and so are the controller
settings in `src/go2_description/config`. Changes to
`src/whole_body_controller` or the URDF need a rebuild.

## Moving to another machine

Rebuild there from the repository, or move the image:

```bash
docker save go2-residual-rl:latest | gzip > go2-residual-rl.tar.gz
docker load < go2-residual-rl.tar.gz
```

Training needs no ROS and no robot. The container does not use
`ROS_DOMAIN_ID` or the Unitree network, so it can run next to the robot's
containers.
