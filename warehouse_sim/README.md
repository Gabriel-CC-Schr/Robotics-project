# Warehouse environment — ROS 2 Jazzy / Gazebo Harmonic

A **20 × 20 m warehouse**, with realistic _primitive-built_ industrial racks (posts, steel beams, decks, stored cartons), pallet loads, perimeter walls, pickup and delivery floor zones, and two test worlds. This package is a **first engineering prototype**, not a photorealistic final asset or a proven TIAGo/Nav2 demonstration.

## Contents

- `worlds/warehouse.sdf` — baseline warehouse.
- `worlds/warehouse_obstacle_demo.sdf` — same warehouse with a 2.0 × 0.8 m stationary red cart in the center cross aisle, intended for an obstacle scenario. This does **not** implement dynamic replanning; Nav2/perception integration is still required.
- `scripts/build_warehouse.py` — standard-library Python generator. Run it to regenerate the SDF worlds and manifest.
- `scripts/build_in_blender.py` — Blender Python script to rebuild an **editable** visual scene from the manifest; generates geometry in the open Blender session, not a prebuilt `.blend` binary.
- `geometry_manifest.json` — dimensions, positions and colors common to both Blender and Gazebo.

## Run on Ubuntu lab machine

Copy the entire `warehouse_sim` directory to your Ubuntu home folder, e.g. `~/robotics_project/warehouse_sim/`. Then:

```bash
source /opt/ros/jazzy/setup.bash
gz sim -r --render-engine ogre ~/robotics_project/warehouse_sim/worlds/warehouse.sdf
```

The `--render-engine ogre` argument was required to render the scene on your college lab computer. Don't launch both worlds at the same time.

After launch, in a **second** terminal:

```bash
gz model --list
```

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

## You can run jarvis

```bash
source ~/.bashrc    ### this works on Gabriel computer

jarvis

jarvis obstacle
```
