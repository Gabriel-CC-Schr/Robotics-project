#!/usr/bin/env bash
# One-command native ROS 2 two-Ridgeback warehouse A* recording demo.
# Copy to the Robotics-project repository root, then:
#   bash run_two_robot_demo.sh on
#   bash run_two_robot_demo.sh off
#   bash run_two_robot_demo.sh off --setup-only
# This script starts Gazebo and one dispatcher, checks controllers, initializes
# both AMCL poses, waits for fleet availability, and optionally submits a task.
set -Ee -o pipefail
# Enable nounset after sourcing ROS setup files (some ROS hooks assume unset vars).

usage() {
  cat <<'EOF'
Usage: bash run_two_robot_demo.sh {on|off} [--setup-only] [--delay SECONDS]

  on            Use your four original hazard zones.
  off           Use zero hazard zones, same spawns and goal.
  --setup-only  Start and verify everything; do NOT submit a task.
  --delay N     Seconds to allow starting a screen recording (default: 15).

Close the prior Gazebo session and dispatcher first. Press Ctrl+C here to
stop all processes started by this script. Logs are kept in
warehouse_sim/hazard_demo/logs/.
EOF
}

if [[ ${1:-} == --help || ${1:-} == -h ]]; then usage; exit 0; fi
if [[ $# -lt 1 || ( ${1:-} != on && ${1:-} != off ) ]]; then usage >&2; exit 2; fi
MODE=$1; shift
SETUP_ONLY=0
DELAY=15
while (( $# )); do
  case "$1" in
    --setup-only) SETUP_ONLY=1; shift ;;
    --delay)
      [[ $# -ge 2 && $2 =~ ^[0-9]+$ ]] || { echo 'ERROR: --delay needs a nonnegative integer' >&2; exit 2; }
      DELAY=$2; shift 2 ;;
    *) echo "ERROR: unrecognized argument: $1" >&2; usage >&2; exit 2 ;;
  esac
done

HERE=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
cd "$HERE"
[[ -f warehouse_sim/launch/two_robot_nav.launch.py ]] || {
  echo 'ERROR: Put run_two_robot_demo.sh in the Robotics-project repository root.' >&2
  exit 1
}
[[ -f warehouse_sim/hazard_demo/selected_two_robot_flip.env ]] || {
  echo 'ERROR: selected_two_robot_flip.env is missing.' >&2; exit 1;
}
[[ -f warehouse_sim/hazard_demo/initialize_pair.py ]] || {
  echo 'ERROR: warehouse_sim/hazard_demo/initialize_pair.py is missing.' >&2; exit 1;
}
if [[ $MODE == on ]]; then
  ZONES="$HERE/warehouse_sim/hazard_demo/zones_from_mask.yaml"
  EXPECTED_ZONES=4
  EXPECTED_ROBOT=r100_0000
else
  ZONES="$HERE/warehouse_sim/hazard_demo/zones_none.yaml"
  EXPECTED_ZONES=0
  EXPECTED_ROBOT=r100_0001
fi
[[ -f $ZONES ]] || { echo "ERROR: zones YAML not found: $ZONES" >&2; exit 1; }
[[ -f /opt/ros/jazzy/setup.bash ]] || { echo 'ERROR: ROS 2 Jazzy setup missing' >&2; exit 1; }
[[ -f "$HOME/warehouse_ws/install/setup.bash" ]] || { echo 'ERROR: workspace setup missing' >&2; exit 1; }
[[ -f "$HOME/clearpath1/robot.yaml" && -f "$HOME/clearpath2/robot.yaml" ]] || {
  echo 'ERROR: Expected ~/clearpath1/robot.yaml and ~/clearpath2/robot.yaml' >&2; exit 1;
}
# shellcheck source=/dev/null
source /opt/ros/jazzy/setup.bash
# shellcheck source=/dev/null
source "$HOME/warehouse_ws/install/setup.bash"
unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
# shellcheck source=/dev/null
source warehouse_sim/hazard_demo/selected_two_robot_flip.env
set -u
for var in R1_X R1_Y R2_X R2_Y GOAL_X GOAL_Y; do
  [[ -n ${!var:-} ]] || { echo "ERROR: coordinate $var not set" >&2; exit 1; }
done

LOG_DIR="$HERE/warehouse_sim/hazard_demo/logs"
mkdir -p "$LOG_DIR"
STAMP=$(date +%Y%m%d-%H%M%S)
SIM_LOG="$LOG_DIR/one_command_${MODE}_${STAMP}_gazebo.log"
DISPATCH_LOG="$LOG_DIR/one_command_${MODE}_${STAMP}_dispatcher.log"
SIM_PID=''
DISPATCH_PID=''
cleanup() {
  local status=$?
  trap - EXIT INT TERM
  echo
  echo 'Shutting down this demo (logs are preserved)...'
  if [[ -n $DISPATCH_PID ]]; then
    kill -INT -- "-$DISPATCH_PID" 2>/dev/null || kill -INT "$DISPATCH_PID" 2>/dev/null || true
  fi
  if [[ -n $SIM_PID ]]; then
    kill -INT -- "-$SIM_PID" 2>/dev/null || kill -INT "$SIM_PID" 2>/dev/null || true
  fi
  sleep 2
  if [[ -n $DISPATCH_PID ]]; then
    kill -TERM -- "-$DISPATCH_PID" 2>/dev/null || true
    wait "$DISPATCH_PID" 2>/dev/null || true
  fi
  if [[ -n $SIM_PID ]]; then
    kill -TERM -- "-$SIM_PID" 2>/dev/null || true
    wait "$SIM_PID" 2>/dev/null || true
  fi
  echo "Gazebo log:     $SIM_LOG"
  echo "Dispatcher log: $DISPATCH_LOG"
  exit "$status"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

# Avoid running a second simulator or fleet dispatcher; do not kill existing ROS processes.
if pgrep -af '([r]os2 run warehouse_mission fleet_dispatcher|[/]warehouse_mission/fleet_dispatcher|[r]os2 launch .*two_robot_nav.launch.py)' > /dev/null; then
  echo 'ERROR: A two-robot launch or dispatcher already appears to be running.' >&2
  echo 'Stop the old demo before running this one.' >&2
  exit 1
fi
command -v setsid >/dev/null || { echo 'ERROR: setsid command missing' >&2; exit 1; }
command -v timeout >/dev/null || { echo 'ERROR: timeout command missing' >&2; exit 1; }

echo "=== Two-Ridgeback recording: hazards $MODE (zones=$EXPECTED_ZONES) ==="
echo "Robot 1 ($R1_X, $R1_Y) | Robot 2 ($R2_X, $R2_Y) | Goal ($GOAL_X, $GOAL_Y)"
echo "Expected selected robot: $EXPECTED_ROBOT (prediction; must verify live result)"
echo "Starting Gazebo; log: $SIM_LOG"
setsid ros2 launch "$HERE/warehouse_sim/launch/two_robot_nav.launch.py" \
  "setup_path_1:=$HOME/clearpath1/" "setup_path_2:=$HOME/clearpath2/" \
  generate:=false mission:=false nav_delay:=25.0 \
  "x1:=$R1_X" "y1:=$R1_Y" yaw1:=0.0 \
  "x2:=$R2_X" "y2:=$R2_Y" yaw2:=0.0 \
  "zones:=$ZONES" >"$SIM_LOG" 2>&1 &
SIM_PID=$!

require_alive() {
  kill -0 "$SIM_PID" 2>/dev/null || { echo 'ERROR: Gazebo launch stopped; check its log' >&2; tail -n 40 "$SIM_LOG"; exit 1; }
  if [[ -n $DISPATCH_PID ]]; then
    kill -0 "$DISPATCH_PID" 2>/dev/null || { echo 'ERROR: Dispatcher stopped; check its log' >&2; tail -n 40 "$DISPATCH_LOG"; exit 1; }
  fi
}

# Wait for a controller manager and its required controllers.
controllers() { timeout -k 2s 9s ros2 control list_controllers -c "/$1/controller_manager" 2>/dev/null || true; }
controller_active() { awk -v needle="$2" '$1==needle && $NF=="active" {found=1} END {exit !found}' <<< "$1"; }

for ROBOT in r100_0000 r100_0001; do
  echo "Waiting for $ROBOT controller manager..."
  READY=0
  for ((i=0;i<90;i++)); do
    require_alive
    DATA=$(controllers "$ROBOT")
    if grep -q 'joint_state_broadcaster\|platform_velocity_controller' <<<"$DATA"; then
      READY=1; break
    fi
    sleep 3
  done
  if (( !READY )); then echo "ERROR: $ROBOT controller manager not ready" >&2; exit 1; fi
  for CTRL in joint_state_broadcaster platform_velocity_controller; do
    DATA=$(controllers "$ROBOT")
    if controller_active "$DATA" "$CTRL"; then
      echo "$ROBOT $CTRL: active"
      continue
    fi
    echo "Recovering $ROBOT $CTRL..."
    if grep -Eq "^${CTRL}[[:space:]]" <<<"$DATA"; then
      timeout -k 2s 25s ros2 control set_controller_state "$CTRL" active \
        -c "/$ROBOT/controller_manager" || true
    else
      timeout -k 2s 45s ros2 run controller_manager spawner "$CTRL" \
        -c "/$ROBOT/controller_manager" --controller-manager-timeout 15 \
        --service-call-timeout 15 --switch-timeout 15 || true
    fi
    DATA=$(controllers "$ROBOT")
    if ! controller_active "$DATA" "$CTRL"; then
      echo "ERROR: $ROBOT controller $CTRL is not active; inspect Gazebo log" >&2
      exit 1
    fi
  done
done

# Wait for both pathfinders, required before the dispatcher can assign anything.
echo 'Waiting for both navigate_to_pose action servers...'
READY=0
for ((i=0;i<90;i++)); do
  require_alive
  ACTIONS=$(timeout -k 2s 12s ros2 action list -t 2>/dev/null || true)
  if grep -Fq '/r100_0000/navigate_to_pose [nav2_msgs/action/NavigateToPose]' <<<"$ACTIONS" && \
     grep -Fq '/r100_0001/navigate_to_pose [nav2_msgs/action/NavigateToPose]' <<<"$ACTIONS"; then
    READY=1; break
  fi
  sleep 3
done
if (( !READY )); then echo 'ERROR: both navigation action servers did not appear' >&2; exit 1; fi

# Check that both pathfinders actually loaded the selected zone file.
for ROBOT in r100_0000 r100_0001; do
  FILE=$(timeout -k 2s 12s ros2 param get "/$ROBOT/pathfinder" zones_file 2>/dev/null || true)
  [[ $FILE == *"$ZONES"* ]] || { echo "ERROR: $ROBOT zones_file mismatch: $FILE" >&2; exit 1; }
done
echo "Pathfinders confirmed: zones=$EXPECTED_ZONES"

echo 'Initializing both AMCL poses...'
if ! python3 warehouse_sim/hazard_demo/initialize_pair.py; then
  echo 'ERROR: AMCL initialization failed; check Gazebo log' >&2; exit 1
fi

echo "Starting A* dispatcher; log: $DISPATCH_LOG"
setsid ros2 run warehouse_mission fleet_dispatcher --ros-args \
  -p use_sim_time:=true -p selection_mode:=astar -p zone_world:=clearpath \
  "-p" "zones_file:=$ZONES" >"$DISPATCH_LOG" 2>&1 &
DISPATCH_PID=$!

# Do not dispatch until its static map has been built.
MAP_READY=0
for ((i=0;i<100;i++)); do
  require_alive
  if grep -q 'A\* dispatcher map ready:' "$DISPATCH_LOG"; then MAP_READY=1; break; fi
  sleep 2
done
if (( !MAP_READY )); then echo 'ERROR: A* dispatcher did not receive map' >&2; exit 1; fi

echo 'Waiting until BOTH robots are reported available by dispatcher...'
python3 - <<'PY'
import json, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String
rclpy.init()
node = Node('one_command_wait_fleet_ready')
state = None
def on_message(msg):
    global state
    try:
        state = json.loads(msg.data)
    except Exception:
        pass
node.create_subscription(String, '/fleet/status', on_message, QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL))
last = None
ok = False
try:
    until = time.monotonic() + 150
    while time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=2.0)
        if state is None:
            continue
        robots = state.get('robots') or {}
        simple = {r: (robots.get(r) or {}).get('state') for r in ('r100_0000', 'r100_0001')}
        if simple != last:
            print('Dispatcher robot availability:', simple, flush=True)
            last = simple
        if all(v == 'available' for v in simple.values()):
            ok = True; break
finally:
    node.destroy_node()
    rclpy.shutdown()
if not ok:
    print('ERROR: Robots did not become available. Check controller/AMCL/TF logs.', file=sys.stderr)
    sys.exit(1)
PY

if (( SETUP_ONLY )); then
  echo '=== READY: Gazebo + dispatcher running. No task was sent. ==='
  echo "Manually submit: python3 warehouse_sim/docker/submit_task.py demo-${MODE}-manual \"$GOAL_X\" \"$GOAL_Y\""
  echo 'Press Ctrl+C here to shut down Gazebo and dispatcher.'
  while :; do require_alive; sleep 5; done
fi

echo "=== READY: Starting the demo task in $DELAY seconds. Start screen recording now. ==="
for ((i=DELAY;i>0;i--)); do
  require_alive
  if (( i % 5 == 0 || i <= 3 )); then echo "Task in ${i}s..."; fi
  sleep 1
done
TASK_ID="video-${MODE}-$(date +%Y%m%d-%H%M%S)"
echo "Sending task $TASK_ID to ($GOAL_X, $GOAL_Y)..."
python3 warehouse_sim/docker/submit_task.py "$TASK_ID" "$GOAL_X" "$GOAL_Y"

echo "Watching /fleet/status for $TASK_ID (navigation can take several minutes)..."
python3 - "$TASK_ID" "$EXPECTED_ROBOT" <<'PY'
import json, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String
item, expected = sys.argv[1:3]
rclpy.init()
node = Node('one_command_watch_fleet_task')
latest = None
def on_message(msg):
    global latest
    try:
        latest = json.loads(msg.data)
    except Exception:
        pass
node.create_subscription(String, '/fleet/status', on_message, QoSProfile(
    depth=1, reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL))
last = None
result = 1
try:
    until = time.monotonic() + 690
    while time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=2.0)
        task = ((latest or {}).get('tasks') or {}).get(item)
        if not task:
            continue
        seen = (task.get('robot'), task.get('state'))
        if seen != last:
            print(f'{item}: robot={seen[0]}, state={seen[1]}, reason={task.get("reason", "")}', flush=True)
            last = seen
        if task.get('state') in {'succeeded', 'failed', 'rejected', 'canceled', 'uncertain'}:
            result = 0 if task.get('state') == 'succeeded' and task.get('robot') == expected else 1
            break
finally:
    node.destroy_node()
    rclpy.shutdown()
if result:
    print('Demo not verified successful. Review Gazebo and dispatcher logs.', file=sys.stderr)
else:
    print(f'=== SUCCESS: {expected} completed the {item} task ===')
sys.exit(result)
PY

echo 'Done. Press Ctrl+C to close the simulator/dispatcher, or inspect Gazebo now.'
while :; do require_alive; sleep 5; done
