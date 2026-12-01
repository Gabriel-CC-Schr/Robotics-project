#!/usr/bin/env bash
# Host entry point: bash warehouse_sim/docker/checkpoint.sh COMMAND [arguments]
set -e
SIM_DIR="$(cd "$(dirname "$0")/.." && pwd)"

if [ "${1:-}" != --inside ]; then
    case "${1:-}" in
        start) shift; exec bash "$SIM_DIR/docker/run_two_robots.sh" "$@" ;;
        start-nav)
            shift
            launch_log_dir="${CHECKPOINT_LOG_DIR:-/tmp}"
            mkdir -p "$launch_log_dir"
            launch_log="$(mktemp "$launch_log_dir/checkpoint-launch-XXXXXXXX.log")"
            printf '%s\n' "$launch_log" > "$launch_log_dir/checkpoint-latest-launch.txt"
            echo "Launch log: $launch_log"
            set -o pipefail
            set +e
            bash "$SIM_DIR/docker/run_two_robots_nav.sh" mission:=false "$@" 2>&1 | tee "$launch_log"
            launch_status=$?
            exit "$launch_status"
            ;;
    esac
    containers=()
    while IFS= read -r name; do
        case "$name" in
            ridgeback-sim|ridgeback-two-robots|ridgeback-two-robots-nav) containers+=("$name") ;;
        esac
    done < <(docker ps --format '{{.Names}}')
    if [ "${1:-}" = stop ] && [ "${#containers[@]}" -eq 0 ]; then
        echo 'No project simulation container is running.'
        exit 0
    fi
    if [ "${#containers[@]}" -ne 1 ]; then
        echo 'Expected exactly one running Ridgeback simulation container. Run docker ps.' >&2
        exit 1
    fi
    if [ "${1:-}" = stop ]; then
        exec docker stop --timeout 20 "${containers[0]}"
    fi
    TTY_ARGS=(-i)
    [ -t 0 ] && TTY_ARGS=(-it)
    exec docker exec "${TTY_ARGS[@]}" "${containers[0]}" bash /warehouse_sim/docker/checkpoint.sh --inside "$@"
fi

shift
source /opt/ros/jazzy/setup.bash
if [ -f /root/ws/install/setup.bash ]; then source /root/ws/install/setup.bash; fi
command="${1:-help}"
shift || true

case "$command" in
    focus)
        case "${1:-}" in
            r100_0000|r100_0001) ;;
            *) echo 'Usage: checkpoint.sh focus r100_0000|r100_0001' >&2; exit 2 ;;
        esac
        exec timeout 15s gz service -s /gui/move_to \
            --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean \
            --timeout 8000 --req "data: \"$1/robot\""
        ;;
    models)
        echo '=== Gazebo world models ==='
        timeout 20s gz model --list || true
        for robot in r100_0000 r100_0001; do
            echo "=== $robot/robot actual Gazebo pose ==="
            timeout 20s gz model --model "$robot/robot" --pose || true
        done
        ;;
    check|nav-check)
        # Raw diagnostics, not an automatic milestone pass. Read controller states
        # and confirm advancing TF stamps; topic existence alone proves neither.
        ros2 node list
        for robot in r100_0000 r100_0001; do
            echo "=== $robot controllers ==="
            timeout 25s ros2 service call "/$robot/controller_manager/list_controllers" \
                controller_manager_msgs/srv/ListControllers '{}' || true
            for topic in sensors/lidar3d_0/points platform/odom; do
                echo "=== $robot $topic ==="
                timeout 15s ros2 topic echo --once --field header --qos-reliability best_effort \
                    "/$robot/$topic" || true
            done
            frame=odom
            if [ "$command" = nav-check ]; then
                frame=map
                echo "=== $robot AMCL and map server lifecycle ==="
                timeout 15s ros2 lifecycle get "/$robot/amcl" || true
                timeout 15s ros2 lifecycle get "/$robot/map_server" || true
                echo "=== $robot map ==="
                timeout 15s ros2 topic echo --once --field header \
                    --qos-durability transient_local "/$robot/map" nav_msgs/msg/OccupancyGrid || true
                ros2 action info "/$robot/navigate_to_pose"
            fi
            echo "=== $robot $frame to base_link; timeout after 8 seconds is expected ==="
            timeout 8s ros2 run tf2_ros tf2_echo "$frame" base_link --ros-args \
                -r "/tf:=/$robot/tf" -r "/tf_static:=/$robot/tf_static" \
                -p use_sim_time:=true || true
        done
        ;;
    tf-check)
        exec python3 /warehouse_sim/docker/inspect_tf.py
        ;;
    graph)
        for robot in r100_0000 r100_0001; do
            for topic in tf tf_static sensors/lidar3d_0/points sensors/lidar3d_0/flat_scan cmd_vel platform/cmd_vel; do
                echo "=== /$robot/$topic endpoints ==="
                ros2 topic info --verbose "/$robot/$topic" || true
            done
            ros2 action info "/$robot/navigate_to_pose" || true
        done
        ;;
    recover)
        for robot in r100_0000 r100_0001; do
            ros2 run controller_manager spawner \
                --controller-manager "/$robot/controller_manager" \
                --controller-manager-timeout 60 --switch-timeout 60 --service-call-timeout 90 \
                joint_state_broadcaster platform_velocity_controller \
                --ros-args -r "__ns:=/$robot"
        done
        ;;
    goal)
        if [ "$#" -ne 3 ]; then echo 'Usage: checkpoint.sh goal ROBOT X Y' >&2; exit 2; fi
        case "$1" in r100_0000|r100_0001) ;; *) echo 'Unknown robot' >&2; exit 2 ;; esac
        goal_json="$(python3 -c 'import json,sys,math; x,y=map(float,sys.argv[1:]); assert math.isfinite(x) and math.isfinite(y); print(json.dumps({"pose":{"header":{"frame_id":"map"},"pose":{"position":{"x":x,"y":y},"orientation":{"w":1.0}}}}))' "$2" "$3")"
        exec ros2 action send_goal --feedback "/$1/navigate_to_pose" nav2_msgs/action/NavigateToPose "$goal_json"
        ;;
    dispatcher)
        exec ros2 run warehouse_mission fleet_dispatcher --ros-args -p use_sim_time:=true
        ;;
    task)
        if [ "$#" -ne 3 ]; then echo 'Usage: checkpoint.sh task ITEM_ID X Y' >&2; exit 2; fi
        exec python3 /warehouse_sim/docker/submit_task.py "$@"
        ;;
    status)
        exec ros2 topic echo --full-length /fleet/status std_msgs/msg/String --qos-durability transient_local
        ;;
    status-once)
        exec timeout 20s ros2 topic echo --once --full-length /fleet/status std_msgs/msg/String --qos-durability transient_local
        ;;
    *)
        echo 'Commands: start, start-nav, stop, models, focus ROBOT, check, nav-check, graph, tf-check, recover, goal ROBOT X Y, dispatcher, task ITEM_ID X Y, status, status-once'
        exit 2
        ;;
esac
