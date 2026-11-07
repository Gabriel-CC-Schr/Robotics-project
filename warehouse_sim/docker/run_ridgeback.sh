#!/usr/bin/env bash
# Usage: run_ridgeback.sh [warehouse|warehouse_obstacle_demo]
# Builds the image on first use, then launches the Clearpath robot from
# config/robot.yaml inside the chosen warehouse world.
set -e
SIM_DIR="$(cd "$(dirname "$0")/.." && pwd)"
IMAGE=warehouse-ridgeback
WORLD="${1:-warehouse}"

if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
    docker build -t "$IMAGE" "$SIM_DIR/docker"
fi

xhost +local:docker >/dev/null 2>&1 || true

GPU_ARGS=()
[ -e /dev/dri ] && GPU_ARGS=(--device /dev/dri)
TTY_ARGS=(-i)
[ -t 0 ] && TTY_ARGS=(-it)

# clearpath_gz writes generated files next to robot.yaml, so the config is
# copied into a writable directory instead of being used in place.
exec docker run --rm "${TTY_ARGS[@]}" \
    --name ridgeback-sim \
    --net host \
    -e DISPLAY="$DISPLAY" \
    -e QT_X11_NO_MITSHM=1 \
    -e GZ_SIM_RESOURCE_PATH=/warehouse_sim/worlds \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -v "$SIM_DIR":/warehouse_sim:ro \
    "${GPU_ARGS[@]}" \
    "$IMAGE" \
    bash -c "source /opt/ros/jazzy/setup.bash && \
             mkdir -p /root/clearpath && \
             cp /warehouse_sim/config/robot.yaml /root/clearpath/robot.yaml && \
             ros2 launch clearpath_gz simulation.launch.py \
                 setup_path:=/root/clearpath world:=$WORLD"
