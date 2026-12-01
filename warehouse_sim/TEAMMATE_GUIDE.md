# Checkpoint 2: teammate setup and testing

This is the entry point for reproducing the two-robot demonstration. Commands
run from the repository root in normal Ubuntu terminals. Replace the example
checkout directory with yours. Do not launch the older single-robot or native
workflow at the same time.

## What the project demonstrates

One Gazebo warehouse contains Ridgebacks `r100_0000` and `r100_0001`, initially
at map coordinates (0,0) and (2,0). Each robot has its own controllers, lidar,
localization, TF topics and NavigateToPose action server. The simulation clock
is shared intentionally. A dispatcher selects an available robot using
straight-line distance to a submitted item location, reserves it, sends a
navigation goal, and reports success or failure.

Verified on the original Ubuntu HP: a corrected fresh startup with both robots
visible, advancing TF, both individual goals, and dispatched `rehearsal-001`
at (0,4) succeeding with both robots subsequently available. Earlier live tests
also passed duplicate protection, outside-map failure/release and two overlapping
assignments to different robots. The automated suite passed 55 tests before
the documentation handoff. A second computer and a fully offline restart have
not yet been tested. Details: [CHECKPOINT_2.md](CHECKPOINT_2.md).

## Requirements and dependencies

| Requirement | Setup / purpose |
| --- | --- |
| Host | Ubuntu desktop with Bash, Git, Docker Engine and working graphical display. Tested on the HP Ubuntu setup; Ubuntu 24.04 is the intended reproduction environment. Windows, macOS and WSL display setups are not validated. |
| Docker access | `docker info` must succeed for your user without prefixing every helper with sudo. Docker daemon startup and user access are host setup tasks. |
| GUI | X11 socket `/tmp/.X11-unix`, a valid `DISPLAY`, and `xhost` (Ubuntu package `x11-xserver-utils`). A Wayland desktop needs working XWayland for this workflow. |
| Internet | Required for Git, first image build, and first download of missing Fuel models. |
| Resources | Tested with about 5.7 GiB RAM and a mechanical HDD, slower than real time. Close RViz and heavy applications; run one world only. Image/cache sizes vary; check `df -h` and `docker system df` for available disk space. |
| Container image | `warehouse-ridgeback`, built from [docker/Dockerfile](docker/Dockerfile). Base: `osrf/ros:jazzy-desktop-full`; additional apt packages: `ros-jazzy-clearpath-simulator`, `ros-jazzy-clearpath-nav2-demos`, `python3-colcon-common-extensions`. |
| Project packages | `warehouse_interfaces`, `warehouse_mission`, `warehouse_pathfinding`; built automatically inside Docker with sequential compilation. |
| ROS/Python dependencies | Declared in each package's `package.xml`, including rclpy, geometry/nav/sensor/std/action messages, Nav2 interfaces, tf2_ros, NumPy and PyYAML. These use the ROS image/apt environment, not a host pip-only requirements file. |

Host ROS installation or sourcing is unnecessary for the Docker demo commands.
Native ROS instructions in the older README are a separate, unverified workflow.
Image package versions and external models are not completely pinned; a newly
built image may differ from the original tested image.

## Get the correct branch and build once

New checkout:

```bash
git clone --branch santosh-two-robot-dispatcher --single-branch https://github.com/Gabriel-CC-Schr/Robotics-project.git
cd Robotics-project
git branch --show-current
git rev-parse --short HEAD
docker info --format '{{.ServerVersion}}'
docker ps --format '{{.Names}} {{.Status}}'
docker build -t warehouse-ridgeback warehouse_sim/docker
```

For an existing checkout, first save/review any local changes with `git status`.
On a clean working tree, fetch, switch to `santosh-two-robot-dispatcher`, and
update with `git pull --ff-only`. Do not reset or discard local work to update.
Do not use the older README's `warehouse-sim` branch for this checkpoint.

If Docker is stopped on Ubuntu with systemd:

```bash
sudo systemctl start docker.socket docker.service
docker info --format '{{.ServerVersion}}'
```

Build the image only once unless its dependencies/Dockerfile change. Editing
project Python, launch or configuration files does not require rebuilding it.

## Demonstration: three terminals, one running world

In every terminal, first `cd` to your clone's repository root. Commands in a
block are sequential; let each finish unless explicitly told to leave it running.

**Terminal 1 — start and leave running:**

```bash
bash warehouse_sim/docker/checkpoint.sh start-nav
```

The preparation step checks nine unique model assets before starting Gazebo.
On first use it downloads them sequentially; later it reuses the verified cache.
The runner builds the three project packages and starts the world, both robots,
AMCL and custom navigation. Mission managers are disabled for this dispatcher
demo. Allow the GUI to load; choose Wait if Ubuntu reports a slow window. Require
both robots to appear. A blinking cursor while a long-running command owns the
terminal is normal. Do not start a second world while waiting.

**Terminal 2 — readiness, then independent navigation:**

```bash
bash warehouse_sim/docker/checkpoint.sh nav-check | tee /tmp/checkpoint-readiness.txt
bash warehouse_sim/docker/checkpoint.sh tf-check | tee /tmp/checkpoint-tf.txt
```

For each robot require active velocity/joint-state controllers, lidar and
odometry messages, AMCL/map server `active [3]`, one navigation action server,
advancing `map -> odom -> base_link`, and connected static lidar frames. These
commands print diagnostics; an exit code of zero alone is not a readiness pass.
Initial discovery warnings may clear; persistent missing TF fails the check.
Each robot's TF topics are separate, so repeated frame IDs are intentional.
Gazebo diagnostic TF topics may have no samples; navigation TF must work.

Run the next two commands **one at a time**, waiting for `SUCCEEDED`:

```bash
bash warehouse_sim/docker/checkpoint.sh goal r100_0000 0 2 | tee /tmp/checkpoint-robot0-goal.txt
bash warehouse_sim/docker/checkpoint.sh goal r100_0001 2 2 | tee /tmp/checkpoint-robot1-goal.txt
```

Coordinates are metres in the saved map, with requested yaw zero. Observe the
intended robot moving while the other stays still. Require `error_code: 0` and
`Goal finished with status: SUCCEEDED`; spawning or accepting a goal is not enough.
To share just the ending, use `tail -40 /tmp/checkpoint-robot1-goal.txt`.

Then **leave this running in Terminal 2**:

```bash
bash warehouse_sim/docker/checkpoint.sh dispatcher 2>&1 | tee /tmp/checkpoint-dispatcher.log
```

**Terminal 3 — assign an item location:**

```bash
bash warehouse_sim/docker/checkpoint.sh status-once
bash warehouse_sim/docker/checkpoint.sh task demo-001 0 4
bash warehouse_sim/docker/checkpoint.sh status-once
```

Initial status should show both robots available. From the goal positions above,
robot 0 should be nearest. A `pending` or `navigating` acknowledgement confirms
receipt, not completion. Observe motion and query `status-once` again after it
stops. Require task `demo-001` to be `succeeded` and both robots `available`.
Success explicitly says no physical pickup occurred. Use a new item ID for each
new task; repeating a completed ID does not rerun it. Start exactly one dispatcher.

Optional negative/overlap checks are in [the runbook](CHECKPOINT_2.md).
Do not send manual goals to a robot already handling a dispatcher task.

## Cache files: what is shared and what stays local

Git includes the world/map files, configurations and all startup/preparation
code. It does not include the Docker image, generated workspace or downloaded
Fuel model files. No `/home/para` runtime directory is required on another laptop.

| Storage | Contents | Persistence |
| --- | --- | --- |
| `warehouse_gazebo_fuel` Docker volume | `/root/.gz/fuel` in the container; warehouse, shelf_big, shelf, Jersey Barrier, Chair, foldable_chair, Table, MaleVisitorOnPhone and Casual female | Local to that Docker daemon; survives normal container stop/removal. Each laptop normally downloads its own copy. |
| `warehouse_robot_ws` Docker volume | Built ROS workspace at `/root/ws` | Reused across navigation launches; sources recopied from this checkout. Do not share this compiled workspace across computers. |
| `/tmp/checkpoint-launch-*.log` on host | Startup output; latest path in `/tmp/checkpoint-latest-launch.txt` | Temporary; copy logs elsewhere before shutdown/reboot if needed. |

[prepare_fuel.py](docker/prepare_fuel.py) reads the selected world's include
URLs, deduplicates assets, validates model configuration/SDF/local referenced
files, and writes `.checkpoint-ready.json` receipts with file-size inventories.
This is structural validation, not a cryptographic content checksum. Incomplete
numeric model versions are moved into `.checkpoint-incomplete` rather than
deleted. Two bounded download attempts occur before launch fails clearly.
Do not delete Docker volumes or run volume-pruning commands as routine recovery.
Model versions are not pinned, so different first-download dates can yield
different external asset versions.

### Optional transfer for a teammate with unreliable internet

Normal downloads are simplest. Alternatively, after a successful preparation,
stop the simulation before exporting the model cache. These commands use an
already-present image and create the archive **outside the Git checkout**:

```bash
mkdir -p "$HOME/warehouse-cache-transfer"
docker run --rm --network none --entrypoint tar -v warehouse_gazebo_fuel:/fuel:ro warehouse-ridgeback -C /fuel -czf - . > "$HOME/warehouse-cache-transfer/warehouse-gazebo-fuel.tar.gz"
gzip -t "$HOME/warehouse-cache-transfer/warehouse-gazebo-fuel.tar.gz"
```

Transfer that archive to the same folder on the receiving laptop. With no
simulation running and a **new/empty** `warehouse_gazebo_fuel` volume, import:

```bash
docker volume create warehouse_gazebo_fuel
docker run --rm --network none --entrypoint tar -v warehouse_gazebo_fuel:/fuel -v "$HOME/warehouse-cache-transfer:/transfer:ro" warehouse-ridgeback -C /fuel -xzf /transfer/warehouse-gazebo-fuel.tar.gz
```

Keep the entire cache tree, including receipts. Do not unpack over a teammate's
existing cache without first preserving it. This transfer procedure is provided
for convenience but has not been rehearsed on another laptop. The image must
already exist there. A complete offline installation also needs the Docker image
transferred separately (`docker save`/`docker load`); a cache archive alone is
insufficient. Full offline operation has not been verified. Do not add these
large archives to Git.

## Recovery and stopping

| Symptom | Next step |
| --- | --- |
| Docker socket missing | Start Docker as above, then retry `docker info`. A permission error is a different host access issue. |
| Missing `warehouse-ridgeback` image | Run the explicit image build above; runners deliberately do not rebuild automatically. |
| Fuel download/preparation failure | Keep the error/log, restore network access and retry startup. Previously verified cached assets remain. |
| Repeated requests for world names / GUI closed | Inspect the earliest failure in the saved launch log. Stop the failed container before retrying; do not leave robot spawners waiting indefinitely. |
| Warehouse visible but robots invisible | Run `bash warehouse_sim/docker/checkpoint.sh models` to distinguish missing backend models from a GUI scene problem. Topic existence alone proves neither visibility nor spawning. |
| TF missing / controllers inactive | Save readiness/TF output; inspect the launch log. The runbook documents `recover` for controller activation. Do not add blanket TF prefixes or disable the EKF publisher. |
| Task acknowledged but still pending | Keep dispatcher running; query status again. If it fails, preserve its reason. Do not claim arrival from acknowledgement alone. |
| Shell shows `>` | The shell is waiting for an unfinished quote/command. Ctrl+C once cancels that incomplete input; copy the whole command again. |

After tasks finish, Ctrl+C in Terminal 2 stops the dispatcher. In Terminal 3:

```bash
bash warehouse_sim/docker/checkpoint.sh stop
docker ps --format '{{.Names}} {{.Status}}'
```

Wait for the GUI to close and verify no project container remains before another
startup. The stop helper uses a bounded Docker stop; repeated Ctrl+C in the GUI
launch terminal may be slow. Task records exist only in dispatcher memory: do
not restart it while work is in flight. A restart is not a safe task recovery.

## Tests, evidence and handoff

On a host that already has the ROS Jazzy Python dependencies installed:

```bash
source /opt/ros/jazzy/setup.bash
ROS_LOG_DIR=/tmp/warehouse-regression-logs PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s warehouse_sim/tests -v
```

These tests do not launch Gazebo and do not replace the live checks. Docker-only
teammates can run them inside the built image with the checkout mounted; host
ROS is not necessary:

```bash
docker run --rm --network none -v "$PWD:/repo:ro" warehouse-ridgeback bash -c 'source /opt/ros/jazzy/setup.bash && cd /repo && ROS_LOG_DIR=/tmp/warehouse-tests PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s warehouse_sim/tests -v'
```

The host test command was exercised; the Docker-only test command and cache
transfer instructions await teammate verification. Run tests with the simulator
stopped on a low-memory laptop.

Send the team your Git commit ID (`git rev-parse --short HEAD`), Ubuntu version,
Docker version, image ID (`docker image inspect warehouse-ridgeback --format
'{{.Id}}'`), readiness/TF logs, both goal endings, dispatcher status and a short
screen recording if possible. Record what moved and whether the other robot
stayed still. A different computer should repeat the required sequence before
class. A known-good screen recording is useful backup evidence for a slow live
demo; label it as a recording.

## Implementation map and limitations

- `docker/checkpoint.sh`: supported host command entry point, source setup and logs.
- `docker/run_two_robots_nav.sh`: one container, persistent volumes, conservative
  build, and launch; `ensure_single_world.sh` guards known project containers.
- `docker/configure_controller_timeouts.py`: adjusts installed Clearpath spawner
  timeouts inside the disposable container; refuses unknown launch structure.
- `docker/generate_simulation_launch.py`: reuses Clearpath generation and isolates
  Gazebo odometry TF on diagnostic topics. EKF owns navigation odom-to-base TF.
- `launch/two_robot*.launch.py`, `config/robot*.yaml`: identities, separate spawn
  poses and namespaces. `worlds/clearpath_warehouse.sdf` and
  `maps/warehouse_map_clean.yaml` select the checkpoint warehouse/map pair.
- `src/pathfinding`: Nav2 AMCL plus our custom A* planner/follower serving
  NavigateToPose. This does not start the full Nav2 planner/controller/BT stack.
- `src/mission/warehouse_mission/fleet_dispatcher.py`: per-robot TF listeners,
  nearest available selection, reservations, terminal result handling and status.
- `docker/submit_task.py`: retries the same request ID until acknowledged.

Current sensors are the configured Velodyne VLP-16 3D lidars (no 2D lidar).
Camera/AprilTags,
physical pickup/delivery and advanced traffic coordination are deferred.
Assignment uses straight-line distance, not shortest planned path; navigation
then checks reachability. There is no persistent task database, queue, automatic
reassignment, or general collision/deadlock guarantee. Uncertain remote goal
state retains a reservation instead of risking duplicate assignment. Short
overlapping routes worked, but arbitrary concurrent warehouse routes are unproven.
