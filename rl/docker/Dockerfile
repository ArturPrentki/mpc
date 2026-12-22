# Training image for the residual RL policy: Isaac Lab + this repository's
# controller bindings (wbc_py) + the go2_residual task.
#
# Build from the repository root (see rl/docker/README.md):
#   docker compose -f rl/docker/docker-compose.yml build
#
# BASE_IMAGE must be an Isaac Lab image with Isaac Lab at /workspace/isaaclab:
# NVIDIA's (nvcr.io/nvidia/isaac-lab:<tag>, see the Isaac Lab docs for current
# tags) or one built with Isaac Lab's own docker/container.py (isaac-lab-base).
ARG BASE_IMAGE=nvcr.io/nvidia/isaac-lab:2.1.0
FROM ${BASE_IMAGE}

ENV ISAACLAB_PATH=/workspace/isaaclab \
    ACCEPT_EULA=Y \
    PRIVACY_CONSENT=Y \
    OMNI_KIT_ACCEPT_EULA=YES \
    DEBIAN_FRONTEND=noninteractive

# Compiler for the C++ bindings (OSQP + osqp-eigen are fetched from GitHub)
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git && \
    rm -rf /var/lib/apt/lists/*

# Everything below uses Isaac Lab's Python
SHELL ["/bin/bash", "-c"]
# Keep Isaac Sim's numpy: nothing installed into its Python may upgrade it.
RUN ${ISAACLAB_PATH}/isaaclab.sh -p -c \
        "import numpy; print('numpy==' + numpy.__version__)" | grep '^numpy==' > /tmp/constraints.txt && \
    cat /tmp/constraints.txt && \
    ${ISAACLAB_PATH}/isaaclab.sh -p -m pip install --no-cache-dir -c /tmp/constraints.txt \
        "cmake>=3.25" ninja pybind11 scikit-build-core pyyaml onnxruntime pytest

# Pinocchio's C++ libraries (pip/cmeel) go into their own folder, NOT into
# Isaac Sim's site-packages: their boost package requires numpy >= 2. wbc_py
# links them (rpath), it never imports them.
ENV WBC_DEPS_PREFIX=/opt/wbc-deps
RUN ${ISAACLAB_PATH}/isaaclab.sh -p -m pip install --no-cache-dir \
        --target ${WBC_DEPS_PREFIX} libpinocchio cmeel-eigen cmeel-urdfdom-headers

# Only what training needs: the controller sources (bindings + tests), the
# robot description and config, and the RL task.
WORKDIR /workspace/mpc
COPY src/whole_body_controller src/whole_body_controller
COPY src/go2_description/config src/go2_description/config
COPY src/go2_description/urdf src/go2_description/urdf
COPY rl rl
COPY docs/rl_residual.md docs/rl_wbc.md docs/

RUN rm -rf src/whole_body_controller/python/build && \
    ${ISAACLAB_PATH}/isaaclab.sh -p -m pip install --no-cache-dir -c /tmp/constraints.txt \
        --no-build-isolation ./src/whole_body_controller/python && \
    rm -rf src/whole_body_controller/python/build

# Fails the build if the bindings or the stack wrapper are broken
RUN ${ISAACLAB_PATH}/isaaclab.sh -p -m pytest -q \
        src/whole_body_controller/python/tests rl/tests

# Logs land in /workspace/mpc/logs (mounted by docker-compose.yml)
ENTRYPOINT ["/bin/bash", "-c", "exec \"$ISAACLAB_PATH\"/isaaclab.sh -p \"$@\"", "--"]
CMD ["rl/scripts/train.py", "--task", "Isaac-Go2-Residual-v0", "--headless", "--num_envs", "128"]
