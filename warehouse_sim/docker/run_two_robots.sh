#!/usr/bin/env bash
set -e

SIM_DIR="$(cd "$(dirname "$0")/.." && pwd)"
IMAGE=warehouse-ridgeback

docker info >/dev/null 2>&1 || {
    echo "Docker is unavailable. Check the daemon and access permissions." >&2
    exit 1
}
docker image inspect "$IMAGE" >/dev/null 2>&1 || {
    echo "Missing image $IMAGE. Build it explicitly before launching." >&2
    exit 1
}

source "$SIM_DIR/docker/ensure_single_world.sh"
xhost +local:docker >/dev/null 2>&1 || true

GPU_ARGS=()
[ -e /dev/dri ] && GPU_ARGS=(--device /dev/dri)

TTY_ARGS=(-i)
[ -t 0 ] && TTY_ARGS=(-it)

exec docker run --rm "${TTY_ARGS[@]}" \
    --name ridgeback-two-robots \
    --net host \
    -e DISPLAY="${DISPLAY:-:0}" \
    -e QT_X11_NO_MITSHM=1 \
    -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -v "$SIM_DIR":/warehouse_sim:ro \
    -v warehouse_gazebo_fuel:/root/.gz/fuel \
    "${GPU_ARGS[@]}" \
    "$IMAGE" \
    bash -c '
        source /opt/ros/jazzy/setup.bash
        set -e
        python3 /warehouse_sim/docker/prepare_fuel.py "$@"
        python3 /warehouse_sim/docker/configure_controller_timeouts.py
        mkdir -p /root/clearpath1 /root/clearpath2
        cp /warehouse_sim/config/robot.yaml /root/clearpath1/robot.yaml
        cp /warehouse_sim/config/robot2.yaml /root/clearpath2/robot.yaml
        ros2 run clearpath_generator_common generate_description -s /root/clearpath1/
        ros2 run clearpath_generator_common generate_semantic_description -s /root/clearpath1/
        python3 /warehouse_sim/docker/generate_simulation_launch.py -s /root/clearpath1/
        ros2 run clearpath_generator_gz generate_param -s /root/clearpath1/

        ros2 run clearpath_generator_common generate_description -s /root/clearpath2/
        ros2 run clearpath_generator_common generate_semantic_description -s /root/clearpath2/
        python3 /warehouse_sim/docker/generate_simulation_launch.py -s /root/clearpath2/
        ros2 run clearpath_generator_gz generate_param -s /root/clearpath2/
        exec ros2 launch /warehouse_sim/launch/two_robot.launch.py \
            generate:=false \
            setup_path_1:=/root/clearpath1/ \
            setup_path_2:=/root/clearpath2/ \
            "$@"
    ' bash "$@"
