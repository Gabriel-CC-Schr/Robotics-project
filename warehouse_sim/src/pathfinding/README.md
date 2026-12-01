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

## Files

- `config/blackout_zones.yaml` — zones per world (`ours`, `clearpath`)
- `config/pathfinder.yaml` — speeds, radius, tolerances
- `config/localization.yaml` — AMCL settings (Clearpath's r100 file with an omni motion model and the robot's own lidar hits ignored)
- `launch/pathfinding.launch.py` — AMCL + pathfinder + mission_manager
- `warehouse_pathfinding/planner.py` — cost grid + A* (no ROS imports)
- `warehouse_pathfinding/zones.py` — zone loading and point-in-zone tests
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
