# warehouse_pathfinding — A* pathfinding with blackout zones

## Nodes and topics (all inside the robot namespace `/r100_0000`)

| Name | Type | Direction |
|---|---|---|
| `map` | nav_msgs/OccupancyGrid | in (map_server from AMCL localization) |
| `sensors/lidar3d_0/flat_scan` | sensor_msgs/LaserScan | in (live obstacles, safety stop). The Velodyne's `sensors/lidar3d_0/points` flattened by `pointcloud_to_laserscan` (0.1–2.0 m above the floor), started by `pathfinding.launch.py` |
| `tf` `map → base_link` | TF | in (AMCL) |
| `goal_pose` | geometry_msgs/PoseStamped | in (RViz **2D Goal Pose**, set the tool topic to the selected robot's namespace) |
| `navigate_to_pose` | nav2_msgs/action/NavigateToPose | action server (same as Nav2) |
| `cmd_vel` | geometry_msgs/TwistStamped | out |
| `plan` | nav_msgs/Path | out (show in RViz) |
| `blackout_zones` | visualization_msgs/MarkerArray | out (show in RViz) |
| `speed_zones` | visualization_msgs/MarkerArray | out (amber outlines and speed labels in RViz) |
| `speed_zone_status` | std_msgs/String | out (latched JSON: enabled, containing zones, linear speed limit in m/s) |
| `pathfinding/costmap` | nav_msgs/OccupancyGrid | out (what the planner sees) |
| `initialpose` | geometry_msgs/PoseWithCovarianceStamped | out once (AMCL start) |

## How it plans

1. The map is max-pooled to `plan_resolution` (0.1 m). A cell counts as blocked
   if any cell inside it is.
2. Lethal cells are walls/racks, unknown (grey) cells, blackout zones, and live
   lidar hits. Each is grown by `robot_radius`, so the path keeps the robot's
   centre at least that far away.
3. Cells within a further `safety_margin` cost more, so A* prefers the middle
   of aisles.
4. 8-connected A* with a straight-line heuristic. Diagonal moves may not cut
   the corners of blocked cells.
5. A blocked start (for example from localization noise) may snap to a free
   cell within 0.6 m. A blocked goal is rejected instead of silently moved:
   the follower must reach the position that was actually requested.

## How it drives

The node uses pure-pursuit-style following with a 0.6 m lookahead. The
Ridgeback is holonomic, so it moves straight toward the lookahead point while
turning to face its direction of travel. Near the
goal it turns to the requested heading. Each cycle it checks the next 2.5 m of
path against the latest scan and replans if something is in the way. The goal
is aborted after `replan_timeout` seconds with no valid path.

A valid plan is not proof of motion. If the localized robot neither moves
`progress_distance` (0.10 m) nor turns `progress_yaw` (0.15 rad) within
`progress_timeout` (30 seconds), navigation aborts and stops. Successful
replanning does not reset this deadline. This detects a stationary robot;
it is not a fleet traffic or deadlock-resolution system.

Motion also requires a transformed lidar scan and `map -> base_link` TF newer
than `sensor_timeout` (default 1 second). Missing or stale data stops the robot;
it aborts after `replan_timeout` if the data does not recover. Scans are
transformed at their acquisition timestamp. A live obstacle blocking every
route causes a stop and retry, rather than following the static map through it.

## Pickup approach speed zone

`config/speed_zones.yaml` adds a configurable rectangle around pickup A, a
documented station between shelf rows. The example is 2 x 4 m, centred at
(-5, -13), and caps commanded linear speed at 0.30 m/s instead of the normal
configured maximum of 0.50 m/s. Its entire rectangle is clear floor on the saved
map. The approach route (-5, -9) to (-5, -17) crosses both boundaries.

The 0.30 m/s setting is a prototype tuning choice, 40% below the normal maximum.
It uses a documented low-speed reference point: [SICK's ISO 3691-4 guide,
page 13](https://www.sick.com/media/docs/2/02/402/e_guide_safely_designing_mobile_robots_en_im0112402.pdf#page=13)
describes 0.30 m/s for particular restricted areas with additional safeguards.
This open pickup aisle has not been established as that zone classification.
The setting and simulation tests do not establish compliance with that standard.

This is a demonstration policy for caution near pickup activity. It does not
detect people or infer hazardous areas. The rectangle tests the localized robot
centre, including its boundary. It is not a braking-distance or whole-body zone:
actual wheel speed can briefly differ while the controller responds. Verify
odometry as well as commands when evaluating a run.

The follower applies the limit to the magnitude of its XY velocity. Existing
slower goal-approach commands stay slower. Leaving every speed zone restores the
normal maximum; overlapping zones use the lowest limit. Blackout areas,
obstacle stops, stale-sensor stops, and planning constraints retain their existing
behavior. Rectangular zones are the supported shape in this first version.

Both the one-robot and two-robot navigation launches include the updated
pathfinding launch. Set `speed_zones:=/path/to/zones.yaml` to use another file.
Restart navigation after editing a zone file. A missing or malformed file is an
error; an empty world list intentionally configures no zones.

For a comparison, toggle the running robot's existing parameter:

```bash
ros2 param set /r100_0000/pathfinder speed_zones_enabled false
ros2 param set /r100_0000/pathfinder speed_zones_enabled true
```

The toggle is checked each following cycle. The latched `speed_zone_status`
updates when the applicable limit changes while following a goal; it reports the
command limit, not measured wheel speed. Start with
`speed_zones_enabled:=false` to disable the feature at launch. Entry and exit are
also logged as `Speed limit: ...`. Amber markers appear on `speed_zones`.

From `warehouse_sim`, after sourcing ROS Jazzy, run the focused checks with:

```bash
python3 -m unittest discover -s tests -p test_speed_zones.py -v
```

The one-robot headless Docker comparison used the same (-5, -9) to (-5, -17)
route for the original project code and the modified copy. Both navigation
actions succeeded. Both used the same Mac simulator profile: flattened laser
scans, optional duplicate raw-cloud processing disabled, and a 0.5 s controller
reference timeout. The observed results on the test Mac were:

| Version | Median odometry speed inside the marked area | Route wall time |
| --- | --- | --- |
| Original code, without the new feature | 0.50 m/s | 19.5 s |
| Current pickup zone enabled | 0.30 m/s | 24.6 s |

The modified robot resumed normal 0.50 m/s travel after exit. The observed added
trip time was about 5.1 s. An earlier 0.20 m/s trial took 31.8 s; that was a
previous tuning value, not the current default. These are individual simulation
runs, not averaged performance results or measurements on physical hardware.

A separate cancellation check requested a stop while the robot was travelling
steadily at 0.30 m/s inside the zone. In that trial, first rest was observed
about 0.47 s after the cancellation request, with about 0.10 m of additional
odometry displacement. Rest meant linear speed below 0.01 m/s and angular speed
below 0.03 rad/s, held for 0.3 s. The navigation action confirmed cancellation.
This checks the simulated command-to-rest response; it excludes person and
obstacle detection latency and does not validate a protective safety stop.

Zone decisions use AMCL's estimated map position. A comparison with Gazebo's
actual world coordinates showed arrival error in both versions: about 0.62 m
with the original code and 0.51 m with the 0.30 m/s feature. The offset can occur
without the new feature; its cause has not been isolated. Treat localization
and arrival accuracy as a separate limitation when choosing zone boundaries.

## Files

- `config/blackout_zones.yaml` — zones per world (`ours`, `clearpath`)
- `config/speed_zones.yaml` — pickup approach rectangle and its linear speed cap
- `config/pathfinder.yaml` — speeds, radius, tolerances
- `config/localization.yaml` — AMCL settings (Clearpath's r100 file with an omni motion model and the robot's own lidar hits ignored)
- `launch/pathfinding.launch.py` — AMCL + pathfinder + mission_manager
- `warehouse_pathfinding/planner.py` — cost grid + A* (no ROS imports)
- `warehouse_pathfinding/zones.py` — zone loading and point-in-zone tests
- `warehouse_pathfinding/speed_zones.py` — validated speed-zone loading and limit selection
- `warehouse_pathfinding/clean_map.py` — removes the fake trail speckles from a SLAM map (writes a new map)
- `warehouse_pathfinding/plan_offline.py` — plan without ROS and save a PNG

## Offline test (no ROS, just Python 3 + numpy + pyyaml)

```bash
jarvis plan ours 0 -7.65 0 7.65
# or, without jarvis:
cd warehouse_sim/src/pathfinding
python3 -m warehouse_pathfinding.plan_offline --world ours \
    --map ../navigation/maps/warehouse.yaml --start 0 -7.65 --goal 0 7.65 --out plan.png
```

Add `--no-zones` to compare the route without blackout zones.

## Using Nav2 instead

`src/bringup/launch/nav.launch.py` still starts the full Nav2 stack. Don't
run both at once: each serves `navigate_to_pose`. Nav2 does not know about
these blackout zones. To use them there, you would need a Nav2 keepout filter
mask.

## Troubleshooting: "Planning failed" / robot doesn't move

The error message says which case you're in:

- **"... even on the map alone. The robot thinks it is at (x, y)"**: check
  that pose with `jarvis where`.
  - If the pose is wrong, AMCL is mislocalized. In RViz, use **2D Pose
    Estimate** to click the real position and direction, then send the goal
    again.
  - If the pose is right, the spot or the goal is cut off on the map. This
    happens when it's in unscanned (grey) space or walled in. Run
    `jarvis plan clearpath X Y GX GY` and look at `plan.png`.
- **"live obstacles block the route"**: the map has a route, but current
  lidar hits close it. The robot stops and retries. Add
  `/r100_0000/pathfinding/costmap` in RViz to see what the planner sees: red
  cells are lidar hits. If they sit in the wrong place, the robot is
  mislocalized. If they surround the robot, verify the sensor transform and
  self-filter dimensions against the robot geometry before adjusting them.
- Spawn and goal must be on white (scanned) floor on the map. The area north of
  `shelf_big_3` (y > 9) was never scanned.
