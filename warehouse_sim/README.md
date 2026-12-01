# Warehouse environment — ROS 2 Jazzy / Gazebo Harmonic

**Checkpoint 2 teammates:** start with [TEAMMATE_GUIDE.md](TEAMMATE_GUIDE.md)
on branch `santosh-two-robot-dispatcher`. It covers requirements, Docker setup,
model caches, the verified two-robot demo and troubleshooting. The older
warehouse/Blender and single-robot workflows below remain available separately.

A **20 × 20 m warehouse**, with realistic _primitive-built_ industrial racks (posts, steel beams, decks, stored cartons), pallet loads, perimeter walls, pickup and delivery floor zones, and two test worlds. This package is a **first engineering prototype**, not a photorealistic final asset or a proven TIAGo/Nav2 demonstration.

## Contents

- `worlds/warehouse.sdf` — baseline warehouse.
- `worlds/warehouse_obstacle_demo.sdf` — same warehouse with a 2.0 × 0.8 m stationary red cart in the center cross aisle, intended for an obstacle scenario. This does **not** implement dynamic replanning; Nav2/perception integration is still required.
- `scripts/build_warehouse.py` — standard-library Python generator. Run it to regenerate the SDF worlds and manifest.
- `scripts/build_in_blender.py` — Blender Python script to rebuild an **editable** visual scene from the manifest; generates geometry in the open Blender session, not a prebuilt `.blend` binary.
- `geometry_manifest.json` — dimensions, positions and colors common to both Blender and Gazebo.
  Expect named models including `architecture`, `rack_01` through `rack_08`, `station_pickup_A`, `station_delivery_B`, and pallet groups. The server should run without needing external meshes or model paths.

## Working in Blender on Windows 11

1. Extract the complete `warehouse_sim` folder (retain its folder structure).
2. Open Blender > **Scripting**, open `scripts/build_in_blender.py` as an external script, then select **Run Script**.
3. If Blender cannot resolve `__file__`, edit `PROJECT_ROOT` in the script to an absolute directory such as `Path(r'C:\Users\yourname\Documents\warehouse_sim')`.
4. Inspect the named collections and save as `warehouse.blend`.
5. Edit the underlying `build_warehouse.py` configuration to change **both** Blender and Gazebo in sync; modifying only Blender will not update the Gazebo SDF automatically.

**Important:** The Blender scene is a companion _visualization and editing starting point_. The supplied Gazebo world uses native SDF box geometries for lightweight visuals and collision. The scene is **not** exported as a mesh by this package. If you remodel assets in Blender, you'll need to export the changed meshes and update the SDF references and collision shapes appropriately. This avoids falsely claiming that Blender models automatically transfer to Gazebo.

## Geometry and navigation design

- Floor top: z=0; perimeter x/y = ±10 m. West wall is 2 m tall for viewing; other walls are 6 m tall.
- 8 racks at x ∈ {-6, -2, 2, 6}, y ∈ {-3, 3}; each rack 0.85 × 2.5 m footprint, ~2.24 m tall.
- The central cross-aisle and long aisles remain connected; the center aisle is about 3.1 m wide between the racks at x=-2 and x=2.
- Colored station zones near (0,-7.65) and (0,7.65) have **no collision** and are flat, so they should not catch robot wheels.
- Static collision approximations match each rack component. If simulation is slow, consolidate nonessential details into simpler collision shapes later.
- This is a **3D Gazebo world, not a 2D Nav2 occupancy map**. A `.pgm`/`.yaml` navigation map and proper TIAGo sensor, localization and Nav2 stack are still needed.
- Confirm **robot footprint, turning radius, inflation radius, sensor height, and path clearance** before treating any route as navigable. Gazebo scene appearance alone does not prove navigation success.
- TIAGo tutorial material for ROS 2 Humble / Gazebo Classic may not work unchanged with your ROS 2 Jazzy / Gazebo Harmonic setup.

## Sharing between machines

Transfer the whole `warehouse_sim` folder through Blue (SCP) or your team repository. Relative files stay together. Do not copy only a screenshot or a Blender `.blend` file and expect Gazebo to work.

## Sharing changes with git (pull, commit, push)

The team repository is [Gabriel-CC-Schr/Robotics-project](https://github.com/Gabriel-CC-Schr/Robotics-project). The instructions below describe the older `warehouse-sim` workflow. For the current checkpoint use `santosh-two-robot-dispatcher` and the teammate guide; do not merge into `main` as part of setup.

First time only, get a copy of the repository and set your name:

```bash
git clone https://github.com/Gabriel-CC-Schr/Robotics-project.git
cd Robotics-project
git checkout warehouse-sim
git config --global user.name "Your Name"
git config --global user.email "you@example.com"
```

Every time you work:

```bash
# 1. Pull: get everyone else's latest changes before you start
git checkout warehouse-sim
git pull

# 2. Make your changes, then check what changed
git status
git diff

# 3. Commit: stage the files and describe the change
git add warehouse_sim/            # or list specific files
git commit -m "Short description of what you changed"

# 4. Push: send your commit to GitHub
git push
```

Then, to get the changes into `main`, open a pull request from `warehouse-sim` into `main` on GitHub (**Pull requests > New pull request**), or run `gh pr create --base main --head warehouse-sim`.

Tips:

- Always `git pull` before you start and again right before you push. If `git push` is rejected, someone pushed first: run `git pull`, fix any conflicts it reports, then `git push` again.
- If `git pull` reports a conflict, open the listed files, keep the right version between the `<<<<<<<` and `>>>>>>>` markers, delete the markers, then `git add <file>` and `git commit`.
- Don't commit generated or personal files: build outputs (`build/`, `install/`, `log/`), `__pycache__/`, or large `.blend` files unless the team agrees.
- If your work is unfinished but you need to pull, save it temporarily with `git stash`, run `git pull`, then `git stash pop`.

## Quick start (Ubuntu)

Clone the repo (or copy the whole `warehouse_sim` folder) anywhere, then from the repo root:

```bash
./warehouse_sim/bin/install.sh        # once: installs Gazebo and the jarvis command
source ~/.bashrc

jarvis                     # warehouse with the obstacle cart (same as `jarvis obstacle`)
jarvis ours                # our warehouse, no cart (same as `jarvis warehouse`)
jarvis --ogre              # add --render-engine ogre (needed on the college lab computers)
jarvis models              # in a second terminal: list models in the running sim
jarvis build               # regenerate the SDF worlds and geometry manifest
jarvis help
```

`install.sh` is safe to re-run. On Ubuntu 24.04 it installs ROS 2 Jazzy and Gazebo Harmonic from apt (sudo required). On other Ubuntu versions, which have no Jazzy packages, it installs Gazebo Harmonic into a micromamba env named `gz-harmonic`. Add `--docker` to also install Docker and build the Ridgeback image used by `jarvis robot`, or `--no-deps` to only install the `jarvis` command. `install.sh` skips the image if it already exists; run `jarvis rebuild` after changing `docker/Dockerfile`.

### Robot, navigation and deliveries

```bash
./warehouse_sim/bin/install.sh --docker
source ~/.bashrc
jarvis rebuild                          # only needed after docker/Dockerfile changes

jarvis robot ours nav rviz:=true        # our warehouse
jarvis robot obstacle nav rviz:=true    # our warehouse + red cart
jarvis robot clearpath nav rviz:=true   # Clearpath's warehouse (map: maps/warehouse_map.yaml)

# second terminal, once the robot is up:
jarvis deliver          # our worlds: pickup_A -> delivery_B (or: jarvis deliver PICKUP DROPOFF)
jarvis goal 4.0 0.0     # any world: drive to (x, y) on the map; optional third arg is yaw in radians
jarvis shell            # bash inside the robot container, ROS and our packages sourced

jarvis plan ours 0 -7.65 0 7.65     # offline A* (no ROS), saves plan.png in the current folder
```

`nav` builds `src/interfaces`, `src/mission` and `src/pathfinding` inside the container (cached in the `warehouse_robot_ws` Docker volume), then starts AMCL, the A* pathfinder and, in our worlds, the mission manager. See `src/pathfinding/README.md` for how the planner works.

### Two robots with jarvis

```bash
jarvis robots nav                        # terminal 1: two robots + navigation
jarvis goal robot1 2 0                   # terminal 2
jarvis goal robot2 -3 1.5 1.57           # optional yaw in radians
jarvis goal robot1 2 0 robot2 -3 1.5     # both drive at the same time
jarvis where robot2

jarvis robots nav x1:=-4.0 y1:=0.0 x2:=4.0 y2:=0.0   # spawn them 8 m apart instead
jarvis robots nav beams                  # also open RViz showing the 3D lidar beams
```

`jarvis robots nav` starts both robots in Clearpath's warehouse: `robot1` (`config/robot.yaml`, namespace `r100_0000`) at (0, 0) and `robot2` (`config/robot2.yaml`, namespace `r100_0001`) at (2, 0). Change the spawn poses with `x1:= y1:= yaw1:= x2:= y2:= yaw2:=`. Wait until both pathfinders are up before sending goals. Several goals in one command run at the same time, and Ctrl+C cancels all of them. A goal without a robot name goes to `robot1`. The robots don't avoid each other yet, so send them to goals whose paths don't cross. Build the Docker image first (`jarvis rebuild`); `jarvis robots` won't build it for you.

Add `beams` (works with `jarvis robot nav` too) to open an RViz window that shows what each Velodyne sees, for illustration: the 3D point cloud coloured by height, the flattened scan navigation uses (white dots), rays from each sensor to what it hits (red for robot1, blue for robot2) and each robot's planned path. It's for display only and doesn't affect navigation. The RViz window appears once navigation starts, about 20 seconds after Gazebo.

`jarvis` picks the first Gazebo it finds: `/opt/ros/jazzy`, then the `gz-harmonic` micromamba env, then Docker. Force one with `JARVIS_BACKEND=ros|mamba|docker`, and check the choice with `jarvis backend`. Only one world can run at a time; `jarvis` refuses to start a second one.

### Running the robot

`jarvis robot` (or `jarvis ridgeback`) runs the Clearpath robot described in `config/robot.yaml` (a Ridgeback `r100` with a Velodyne VLP-16 3D lidar). It runs in Docker because the Clearpath simulator packages are only available for ROS 2 Jazzy on Ubuntu 24.04. Install Docker and build the image once with `./warehouse_sim/bin/install.sh --docker`.

```bash
jarvis robot                         # robot in the obstacle world, no navigation
jarvis robot ours                    # robot in our warehouse without the cart
jarvis robot x:=-4.0 y:=0.0 yaw:=0.0 rviz:=true   # custom spawn pose, open RViz
```

The robot spawns in pickup zone A at (0, -7.65), facing the delivery zone, because the centre of the map is blocked by the cart in the obstacle world. Its ROS topics live under `/r100_0000/`, for example `sensors/lidar3d_0/points` (3D point cloud), `sensors/lidar3d_0/flat_scan` (the cloud flattened to a 2D scan for navigation; only while navigation runs), `sensors/imu_0/data` and `platform/odom`. To drive it from a second terminal:

```bash
jarvis shell
ros2 topic pub -r 10 /r100_0000/cmd_vel geometry_msgs/msg/TwistStamped '{twist: {linear: {x: 0.5}}}'
```

To change the robot (sensors, platform), edit `config/robot.yaml`; it is read on every launch. The launch file is `launch/robot.launch.py`.

Without jarvis, the equivalent manual command is:

```bash
source /opt/ros/jazzy/setup.bash
gz sim -r --render-engine ogre warehouse_sim/src/gazebo/worlds/warehouse_obstacle_demo.sdf
gz model --list            # in a second terminal
```

## Two robots on the HP

For Checkpoint 2 scope, verification evidence, startup recovery, and the current
demo procedure, use [CHECKPOINT_2.md](CHECKPOINT_2.md). The fresh-start two-robot
navigation and assignment sequence passed live; teammate-machine setup is unverified.

The two-robot runners use the existing `warehouse-ridgeback` Docker image.
They require an accessible Docker daemon and an image built beforehand; they
fail without starting a build when either is unavailable. Native Jazzy files
on the host do not change this choice. These commands do not enable Docker at
startup.

Docker runs share the persistent `warehouse_gazebo_fuel` model-cache volume.
The two-robot runners prepare and verify the selected world's Fuel models before
starting ROS or Gazebo. The initial preparation requires internet access and
prints progress for each asset; verified cached models are reused on subsequent
starts. A failed download stops preparation rather than leaving robot spawners
waiting for an unavailable world. Routine restarts retain this cache.

`bash warehouse_sim/docker/checkpoint.sh start-nav` automatically saves a unique
launch log and prints its path. `/tmp/checkpoint-latest-launch.txt` records the
latest path. `bash warehouse_sim/docker/checkpoint.sh stop` stops only the
identified project simulation container, avoiding long container-name commands.

From the team repository root, once Docker is available:

```bash
# Spawn only; no navigation.
./warehouse_sim/docker/run_two_robots.sh

# AMCL + custom A* navigation; initially disable deliveries during validation.
./warehouse_sim/docker/run_two_robots_nav.sh mission:=false
```

Both launch the editable `worlds/clearpath_warehouse.sdf`. Gazebo's file stem
(`world`) and the SDF world name used for sensor bridges (`world_name`, default
`warehouse`) are separate arguments. Spawn arguments `x1/y1/yaw1` and
`x2/y2/yaw2` also initialize the matching robot's localization. Navigation
accepts `map`, `nav_delay`, and `mission` overrides. The delay staggers startup;
motion still waits for map, fresh scan and TF data. Builds run sequentially with
one CMake build worker to reduce peak memory use.

Namespaces are `/r100_0000` and `/r100_0001`, each with its own `tf`, `tf_static`,
`navigate_to_pose`, `goal_pose`, and (when enabled) `deliver`. Set RViz's goal
tool topic to `/r100_0000/goal_pose` or `/r100_0001/goal_pose` to select a robot.
Use the selected namespace's TF topics for RViz as well.

`jarvis robots nav` starts the same runner, and `jarvis goal/where/deliver/shell`
work with whichever robot container is running; see
[Two robots with jarvis](#two-robots-with-jarvis).

The two-robot Docker runners use the EKF for `odom -> base_link`. Their launch
generation redirects each Gazebo odometry TF bridge to
`/<namespace>/simulation/ground_truth_tf` for diagnostics, keeping that optional
stream outside navigation TF. AMCL supplies `map -> odom`. A bridge publisher
endpoint alone does not establish that the simulator is sending transforms.

This workflow uses Nav2 AMCL and the NavigateToPose action interface, with our
own planner/follower; it does not launch the full Nav2 navigation stack. Do not
start a second navigation server for the same robot. A first fleet dispatcher
is available as `ros2 run warehouse_mission fleet_dispatcher`; it chooses by
straight-line distance. Live assignment success, failure/release, duplicate
protection and overlapping reservations have passed. Traffic coordination
is not implemented. See the checkpoint procedure before running the dispatcher.

Lightweight regression tests (no Gazebo, containers, or ROS graph required):

```bash
source /opt/ros/jazzy/setup.bash
ROS_LOG_DIR=/tmp/warehouse-regression-logs PYTHONDONTWRITEBYTECODE=1 \
  python3 -m unittest discover -s warehouse_sim/tests -v
```

Tests use installed ROS Python message/launch libraries and substitute the
unbuilt Deliver interface and action handles. They verify launch wiring, goal
isolation, cancellation, data freshness, blocked-route behavior, wrapper
preflight/arguments, and saved-map routes. They do not establish live controller
activation, AMCL convergence, collision clearance, or two-robot driving.

### HP baseline and first runtime milestone

Before starting anything, open an Ubuntu terminal on the HP (outside Codex's
sandbox) and run these read-only checks:

```bash
cd /home/para/robotics_project/team_repo
git branch --show-current
git status --short
systemctl is-enabled docker.service docker.socket
systemctl is-active docker.service docker.socket
docker info --format '{{.ServerVersion}}'
docker image inspect warehouse-ridgeback --format '{{.Id}} {{.Created}}'
docker ps --format '{{.Names}} {{.Status}}'
```

Expected branch: `santosh-two-robot-dispatcher`; keep the existing modified files.
Docker must answer and the image must exist before using a Docker runner. If
Docker is inactive, return this output before changing its service state. A
missing image, daemon connection failure, and a socket permission failure are
separate conditions; none should trigger an automatic build. Check that another
simulation is not already running before proceeding.

Once prerequisites are available, milestone 1 uses one robot without navigation
or a workspace build. In the first Ubuntu terminal:

```bash
set -o pipefail
./warehouse_sim/docker/run_robot.sh clearpath rviz:=false 2>&1 \
  | tee /tmp/warehouse-one-robot-launch.log
```

Expect one warehouse and one Ridgeback. Appearance alone is insufficient. In a
second terminal, enter the running container and check controller activation,
fresh sensor messages, and odometry TF:

```bash
docker exec -it ridgeback-sim bash
source /opt/ros/jazzy/setup.bash
ros2 control list_controllers -c /r100_0000/controller_manager
timeout 10s ros2 topic echo --once --qos-reliability best_effort \
  /r100_0000/sensors/lidar3d_0/points sensor_msgs/msg/PointCloud2
timeout 10s ros2 topic echo --once /r100_0000/platform/odom nav_msgs/msg/Odometry
timeout 10s ros2 run tf2_ros tf2_echo odom base_link --ros-args \
  -r /tf:=/r100_0000/tf -r /tf_static:=/r100_0000/tf_static \
  -p use_sim_time:=true
```

Both `joint_state_broadcaster` and `platform_velocity_controller` should be
`active`. Scan and odometry should arrive within ten seconds, with advancing
simulation timestamps. TF should print repeatedly; timeout exit code 124 is
expected for that continuously running command. If any check fails, return its
output and the last 80 lines of `/tmp/warehouse-one-robot-launch.log`. Do not
start a second simulation. Stop this launch with Ctrl+C in its first terminal
before moving to the two-robot milestone.

Historical HP logs contain a Gazebo GUI exit code 139 from a TurtleBot run;
this is not proof of a Clearpath or driver defect. The installed native stack
is Jazzy with Gazebo Sim 8.15.0 and Clearpath 2.9.4; native Nav2 bringup/AMCL
packages were absent during inspection. Container versions remain unverified.

### Native two-robot launch (college computer)

The source launch files now default to `~/clearpath1/` and `~/clearpath2/`,
with `generate:=true`. Each setup directory must already contain its own
`robot.yaml` with a distinct namespace. Generation updates derived Clearpath
files; it does not replace `robot.yaml`. Docker runners explicitly retain their
`/root/clearpath1/`, `/root/clearpath2/`, and `generate:=false` settings after
pre-generation.

After the source changes are present on the college machine, from an Ubuntu
terminal with no other simulation running:

```bash
cd /home/ee/robotics_project/team_repo/warehouse_sim
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch "$PWD/launch/two_robot.launch.py"
```

This is a source-file launch; the top-level two-robot launch files are not yet
installed as package launch files. Test spawning and both controller managers
before starting navigation. In a second sourced terminal:

```bash
ros2 control list_controllers -c /r100_0000/controller_manager
ros2 control list_controllers -c /r100_0001/controller_manager
```

Each must report active `platform_velocity_controller` and
`joint_state_broadcaster`. Entity creation alone does not pass this check. If
services remain unavailable, inspect the original college launch log before
changing controller-manager launch behavior:

```bash
rg -n -i -C 4 'gz_ros2_control|controller_manager|plugin|exception|error|failed' \
  ~/two_robot_native.log
```

Once controllers, sensors, odometry and independent movement pass, stop the
spawn-only launch before starting navigation. Rebuild the changed packages
with low parallelism, then launch once:

```bash
CMAKE_BUILD_PARALLEL_LEVEL=1 colcon build --symlink-install --executor sequential \
  --packages-select warehouse_pathfinding warehouse_mission
source install/setup.bash
ros2 launch "$PWD/launch/two_robot_nav.launch.py" mission:=false
```

Both robots still need live localization and navigation verification. Valid
static-map routes and passing unit tests do not establish these milestones.
Each robot uses a Velodyne VLP-16 3D lidar (the Hokuyo 2D lidar was removed);
AprilTag integration is deferred.
