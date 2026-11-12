#!/usr/bin/env bash
# Usage: run_robot.sh [clearpath|clearpath_original|ours|obstacle] [nav] [launch args...]
#
#   run_robot.sh                      project world (Clearpath's warehouse, worlds/clearpath_warehouse.sdf)
#   run_robot.sh nav rviz:=true       project world + AMCL + A* pathfinder + RViz
#   run_robot.sh clearpath_original   the unedited world from the clearpath_gz package
#   run_robot.sh ours                 our old warehouse (src/other_worlds)
#   run_robot.sh obstacle nav         our old warehouse with the cart + navigation
#
# With "nav", the packages in src/ (interfaces, mission, pathfinding) are
# built inside the container first; the build is cached in the Docker volume
# warehouse_robot_ws, so only the first build is slow.
# Second terminal into the running container:  jarvis shell
set -e
SIM_DIR="$(cd "$(dirname "$0")/.." && pwd)"
IMAGE=warehouse-ridgeback
# The world argument is optional: "run_robot.sh nav" or "run_robot.sh rviz:=true"
# use the project world (clearpath).
case "${1:-}" in
    ""|nav|*:=*) WORLD=clearpath ;;
    *) WORLD="$1"; shift ;;
esac
case "$WORLD" in
    clearpath|clearpath_original|ours|obstacle) ;;
    *) echo "run_robot.sh: unknown world '$WORLD' (use clearpath, clearpath_original, ours or obstacle)" >&2; exit 1 ;;
esac
NAV=false
if [ "${1:-}" = nav ]; then NAV=true; shift; fi

if ! docker image inspect "$IMAGE" >/dev/null 2>&1; then
    docker build -t "$IMAGE" "$SIM_DIR/docker"
fi

xhost +local:docker >/dev/null 2>&1 || true

GPU_ARGS=()
[ -e /dev/dri ] && GPU_ARGS=(--device /dev/dri)
TTY_ARGS=(-i)
[ -t 0 ] && TTY_ARGS=(-it)

exec docker run --rm "${TTY_ARGS[@]}" \
    --name ridgeback-sim \
    --net host \
    -e DISPLAY="$DISPLAY" \
    -e QT_X11_NO_MITSHM=1 \
    -e NAV="$NAV" \
    -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -v "$SIM_DIR":/warehouse_sim:ro \
    -v warehouse_robot_ws:/root/ws \
    "${GPU_ARGS[@]}" \
    "$IMAGE" \
    bash -c 'source /opt/ros/jazzy/setup.bash
             set -e
             mkdir -p /root/clearpath
             cp /warehouse_sim/config/robot.yaml /root/clearpath/robot.yaml
             if [ "$NAV" = true ]; then
                 if ! ros2 pkg prefix clearpath_nav2_demos >/dev/null 2>&1; then
                     echo "The Docker image is missing clearpath_nav2_demos (needed for AMCL)."
                     echo "Rebuild it once with:  jarvis rebuild   (or: docker build -t warehouse-ridgeback warehouse_sim/docker)"
                     exit 1
                 fi
                 rm -rf /root/ws/src && mkdir -p /root/ws/src
                 cp -r /warehouse_sim/src/interfaces /warehouse_sim/src/mission \
                       /warehouse_sim/src/pathfinding /root/ws/src/
                 cd /root/ws
                 colcon build --packages-select warehouse_interfaces warehouse_mission warehouse_pathfinding \
                     --event-handlers console_direct-
                 source /root/ws/install/setup.bash
             fi
             exec ros2 launch /warehouse_sim/launch/robot.launch.py \
                 setup_path:=/root/clearpath/ "$@"' \
    bash "world:=$WORLD" "nav:=$NAV" "$@"
