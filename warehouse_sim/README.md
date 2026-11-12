# Warehouse environment — ROS 2 Jazzy / Gazebo Harmonic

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

The team repository is [Gabriel-CC-Schr/Robotics-project](https://github.com/Gabriel-CC-Schr/Robotics-project). Work happens on the `warehouse-sim` branch and is merged into `main` through pull requests.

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

`jarvis` picks the first Gazebo it finds: `/opt/ros/jazzy`, then the `gz-harmonic` micromamba env, then Docker. Force one with `JARVIS_BACKEND=ros|mamba|docker`, and check the choice with `jarvis backend`. Only one world can run at a time; `jarvis` refuses to start a second one.

### Running the robot

`jarvis robot` (or `jarvis ridgeback`) runs the Clearpath robot described in `config/robot.yaml` (a Ridgeback `r100` with a Hokuyo 2D lidar). It runs in Docker because the Clearpath simulator packages are only available for ROS 2 Jazzy on Ubuntu 24.04. Install Docker and build the image once with `./warehouse_sim/bin/install.sh --docker`.

```bash
jarvis robot                         # robot in the obstacle world, no navigation
jarvis robot ours                    # robot in our warehouse without the cart
jarvis robot x:=-4.0 y:=0.0 yaw:=0.0 rviz:=true   # custom spawn pose, open RViz
```

The robot spawns in pickup zone A at (0, -7.65), facing the delivery zone, because the centre of the map is blocked by the cart in the obstacle world. Its ROS topics live under `/r100_0000/`, for example `sensors/lidar2d_0/scan`, `sensors/imu_0/data` and `platform/odom`. To drive it from a second terminal:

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
