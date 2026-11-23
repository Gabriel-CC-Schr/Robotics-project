# Checkpoint 2 progress and demonstration

Required scope: two robots in one Gazebo warehouse, independent navigation,
minimal item assignment, and a repeatable short demonstration. AprilTags,
Velodyne conversion, physical pickup/delivery and advanced traffic coordination
are deferred. Keep branch `santosh-two-robot-dispatcher` and all uncommitted work;
the user authorized a checkpoint commit/push to this branch. No reset or merge
is part of the handoff. Use Git history for the published commit identity.

## Current stopping point

The fresh start after the Fuel space-name correction succeeded. The user confirms
Gazebo now displays both robots. Current launch log: /tmp/checkpoint-launch-wbyoBqXe.log.
It verifies cached reuse of Warehouse, shelf_big and shelf from the previous
container, successful preparation of the other six assets (including Jersey
Barrier and Casual female), then World Fuel models ready. Thus all nine world
includes prepared, and cross-container reuse was demonstrated for three assets.
A full nine-asset offline restart has not been tested or claimed.

The same log reports three packages built in 7.22s, both entity creations,
automatic activation of all four controllers, both localization lifecycle managers
starting their bonds, both initial AMCL poses published, and both maps received
and processed by the pathfinders. Map preprocessing took 5.14/5.72s in this run.
Do not infer final goal readiness only from launch messages; check live TF/sensors.

Fresh live TF readiness has now passed: user-supplied tf-check shows both
map -> odom and odom -> base_link advancing around simulation seconds 68–71,
complete static base/chassis/lidar chains for both robots, EKF publish_tf true,
IMU publish_tf false, and Gazebo bridges isolated on diagnostic topics.
Together with current launch-log controller/map evidence, proceed to goals.

Fresh-run robot 0 goal (0,2) passed: user supplied action ID
e818abc393fd46bfb7d05baa550105c9, error_code 0 and SUCCEEDED, and observed
robot 0 moving while the other robot stayed still. Last feedback map position
was approximately (0.119, 1.907); this is a localization estimate, not a measured
Gazebo ground-truth arrival error.

Fresh-run robot 1 goal (2,2) also reached its destination per pathfinder log
at wall timestamp 1795427313.058379983; the user observed robot 1 moving.
Its CLI final result has not yet been pasted. Robot 0 also logged Goal reached
at 1795426716.714905945, matching the supplied SUCCEEDED action result.
Both independent goals have therefore been repeated after the corrected startup.

Fresh dispatcher rehearsal also passed. Initial status reported both robots
available and an empty task list. User submitted rehearsal-001 at (0,4):
r100_0000 was acknowledged pending, then fleet/status reported succeeded with
"Arrived at item location; no physical pickup performed". Both robots returned
to available. This completes the core startup -> independent goals -> assigned
item rehearsal after the startup correction. User has not supplied a separate
visual-motion report for this assigned task; success evidence is fleet/status.
Final presentation timing/review and teammate-machine verification remain.
User authorized a reviewed commit/push and a complete teammate handoff guide.
See TEAMMATE_GUIDE.md for portable setup, requirements, cache transfer and testing.
Startup evidence saved at /home/para/robotics_project/checkpoint_evidence/20261123-012808-cached-start-success.

The earlier independent navigation, assignment, duplicate, unreachable failure
and overlapping reservation tests remain verified from the original run. Code
and all uncommitted work remain on santosh-two-robot-dispatcher. The latest full
regression suite passed 55 tests. New model settings or an image rebuild were
not required for this successful preparation/startup.

Core required demonstration sequence now passed after a fresh corrected startup.
Use the evidence below instead of a numerical completion score. Remaining class
preparation is presentation review/timing; cross-machine setup is unverified.

## Requirement verification

| Requirement | Status and evidence |
| --- | --- |
| Two robots in one world | Live verified: both visible, distinct configs/serials and namespaces r100_0000/r100_0001; both controller managers report active velocity controller and joint-state broadcaster. |
| Topic and TF isolation | Listed lidar/velocity endpoints use the intended namespaces. Both TF trees include map -> odom -> base_link and complete static lidar chains. Gazebo TF bridges are on separate diagnostic topics. Shared /clock is intentional. |
| Independent navigation | Live verified in one world: robot 0 goal (0,2) and robot 1 goal (2,2) each returned SUCCEEDED/error_code 0. User observed motion and robot 0 staying still during robot 1 motion. Exact final ground-truth accuracy was not measured. |
| Minimal task assignment | Live verified: item-001 (0,4) selected robot 0, navigation accepted and succeeded, with observed movement. Selection uses straight-line distance among available robots with fresh map TF. |
| Busy state and duplicate protection | Live verified: repeating item-001 returned its existing success and duplicate_ignored. Both robots became available. busy-002 was assigned to robot 1 while busy-001 was still running on robot 0; both then succeeded. |
| Unreachable failure and release | Live verified: unreachable-001 (100,100) selected robot 1, failed with goal outside map, and released it. Both robots returned to available and prior success stayed recorded. |
| Repeatable class demonstration | Fresh corrected startup, TF readiness, both independent goals and dispatched rehearsal-001 arrival/release passed in sequence. Exact presentation timing and teammate-machine setup remain unverified. |
| Optional AprilTag arrival | Deferred; not a checkpoint prerequisite. |

This uses Nav2 AMCL and the NavigateToPose action interface with the existing
custom A* planner/follower. It does not start the full Nav2 planner/controller/BT
stack. Successful navigation reports arrival at a map pose, not physical pickup.
The two short overlapping paths passed; there is no general fleet traffic or
deadlock-resolution guarantee.

## Changes and test evidence

- Existing work was already aligned with this checkpoint: one-world/two-robot
  launches, per-robot localization/planning, saved maps and per-robot delivery
  managers. Initial baseline was 12 modified tracked files plus untracked tests.
  No AGENTS.md was found in the repository or ancestors during initial inspection.
- Startup: disposable-container Clearpath controller activation timeout 60s and
  service timeout 90s; runners refuse a second known project simulation container.
  Docker image is reused; package builds are sequential with one CMake worker.
  Persistent warehouse_gazebo_fuel volume and sequential preflight of Fuel models
  now precede two-robot ROS/Gazebo startup; live preparation of all nine assets
  and reuse of three cached assets passed in the latest startup.
- TF correction: disabling EKF TF removed the working odom -> base_link edge.
  Both configs now explicitly enable EKF TF. The two-robot Docker runners reuse
  Clearpath's generator via docker/generate_simulation_launch.py and redirect
  only Gazebo odometry bridge output to /<robot>/simulation/ground_truth_tf.
  Live checks confirm advancing EKF TF and no Gazebo bridge on navigation TF.
- Diagnostics: docker/checkpoint.sh, inspect_tf.py, full untruncated status,
  and a static TF subscription depth of 100 matching TransformListener.
- Assignment: warehouse_mission/fleet_dispatcher.py reuses the existing action
  servers, reserves before sending, excludes active robots, deduplicates IDs,
  and releases only on known terminal outcomes. An uncertain remote state keeps
  the reservation. No queue, automatic reassignment, persistence or path-cost
  comparison is implemented. Do not restart it while goals remain active.
- Delivery acknowledgement: docker/submit_task.py retries the same item ID until
  fleet/status contains it or 30 wall seconds expire. This replaces a one-shot
  publisher that initially printed a send without a recorded assignment. Receipt
  acknowledgement is separate from navigation success. Live acknowledgement and
  safe duplicate retries passed.
- Test record: baseline 23 tests; latest combined full suite 55 tests passed.
  Coverage includes launch wiring, planner behavior, cancellation, stale data,
  TF generation, reservations, failure/release, duplicate handling, acknowledged
  task submission, Fuel cache reuse/repair/failure, world overrides, single-world
  guards, stop targeting and launch logging/failure propagation. An offline native Fuel parser probe confirms space/percent-escape behavior. Download tests
  use fake transport; real Fuel/Docker preparation passed in the latest startup,
  with all nine assets prepared and both robots visible. Shell syntax
  and git diff --check also pass.
  The mission Python package build passed. The live start-nav run built/sourced
  the Docker workspace and both navigation servers ran successfully.
- Busy-test log timings: busy-001 assigned 1795418485.507 to robot 0, busy-002
  assigned 1795418503.303 to robot 1, first succeeded 1795418543.672, second
  succeeded 1795418547.533. The second assignment preceded the first completion
  by about 40 seconds. User observed both moving and stopping; pathfinder logs
  confirm Goal reached for each. This verifies overlapping reservations.
- Both pathfinders logged receipt of the 622x863 map and construction of 311x432
  planning grids. Some CLI map-header echoes were blank; map receipt is supported
  by the pathfinder logs and successful live navigation, not those empty echoes.
- Earlier 12-wall-second TF samples advanced roughly 3–4 simulation seconds.
  Startup, discovery and navigation can be slow; do not infer failure just from
  waiting. Missing joystick messages did not prevent these navigation tests.

## Clean startup and rehearsal

Use normal Ubuntu terminals from /home/para/robotics_project/team_repo. Helpers
source container ROS and workspace setup; no host ROS sourcing is needed. Keep
RViz and unnecessary applications closed on the 5.7 GiB HP. Only one world.

1. All tasks above have terminal results. Stop the dispatcher with Ctrl+C in
   Terminal 2, then stop the simulation with Ctrl+C in Terminal 1. Wait for both
   prompts. In Terminal 3 check Docker; if a project container remains, inspect
   it before restarting. Docker may need starting after a reboot.

```bash
cd /home/para/robotics_project/team_repo
docker info --format '{{.ServerVersion}}'
docker ps --format '{{.Names}} {{.Status}}'
```

If Docker is inactive, use `sudo systemctl start docker.socket docker.service`
and repeat the checks. This does not enable Docker at boot. The existing image
is warehouse-ridgeback, ID prefix 9e1ac8df9165. No rebuild is needed unless an
actual image dependency is missing; do not trigger an automatic image build.

2. Terminal 1, after confirming no simulation container remains. The helper
prints and automatically saves a unique log; no extra tee pipeline is needed:

```bash
cd /home/para/robotics_project/team_repo
bash warehouse_sim/docker/checkpoint.sh start-nav
```

First this prepares the world's Fuel models in persistent warehouse_gazebo_fuel.
On the first run, expect nine asset progress entries before Gazebo opens. Each
missing asset downloads sequentially and is verified; any failure stops startup
before ROS spawners can time out. Subsequent verified-cache runs skip downloads.
It then builds warehouse_interfaces, warehouse_mission and warehouse_pathfinding
conservatively inside Docker and starts one world and both navigation instances
with mission managers disabled. Wait for Gazebo; choose Wait for a slow-loading
GUI and click Play if paused. Require two distinct robots.

3. Terminal 2, while Terminal 1 stays running:

```bash
cd /home/para/robotics_project/team_repo
bash warehouse_sim/docker/checkpoint.sh nav-check | tee /tmp/checkpoint-rehearsal-readiness.txt
bash warehouse_sim/docker/checkpoint.sh tf-check | tee /tmp/checkpoint-rehearsal-tf.txt
```

Require both controllers active, sensor messages, AMCL/map-server active [3],
one navigation action server per namespace, and advancing map -> base_link near
(0,0)/(2,0). Require both static lidar chains. EKF publish_tf is true and IMU
publish_tf false; Gazebo bridges belong only on diagnostic topics. Empty Gazebo
diagnostic streams are acceptable. Initial TF lookup warnings can clear after
discovery; persistent missing transforms fail readiness. Raw diagnostics do not
assert a pass automatically. If map echoes are blank, check the launch log for
both pathfinder map-receipt lines; do not infer receipt from lifecycle state alone.

4. In Terminal 2, send goals sequentially. Wait for SUCCEEDED and observed motion
   on the intended robot before sending the next. The other robot must stay still.

```bash
bash warehouse_sim/docker/checkpoint.sh goal r100_0000 0 2 | tee /tmp/checkpoint-rehearsal-robot0.txt
bash warehouse_sim/docker/checkpoint.sh goal r100_0001 2 2 | tee /tmp/checkpoint-rehearsal-robot1.txt
```

Coordinates are metres in map, with yaw zero. They are not yellow-tape markers.
These short routes passed previously; (0,-2), (2,-2) and (0,8) are blocked on the
saved map and must not replace them. A final feedback sample precedes the result
and is not an exact final measured pose.

5. Terminal 2, after both goals pass, start exactly one dispatcher and leave it:

```bash
bash warehouse_sim/docker/checkpoint.sh dispatcher 2>&1 | tee /tmp/checkpoint-rehearsal-dispatcher.log
```

6. Terminal 3, first require both robot states available. Submit one item location
   without specifying a robot. After observing the selected robot stop, read the
   terminal task state and availability again.

```bash
cd /home/para/robotics_project/team_repo
bash warehouse_sim/docker/checkpoint.sh status-once
bash warehouse_sim/docker/checkpoint.sh task demo-001 0 4
bash warehouse_sim/docker/checkpoint.sh status-once
```

Expect robot 0 to be selected from positions near (0,2)/(2,2), then task demo-001
succeeded and both robots available. A pending/navigating acknowledgement is not
terminal success; wait and query status-once again. Status prints the entire
fleet/task snapshot. Use `status` for a continuous view and Ctrl+C only in that
viewer terminal. Record the complete results below. This required scenario is
the clean rehearsal; negative tests already passed in the earlier run.

## Optional checks and recovery

- Duplicate: repeat `task demo-001 0 4`; it must not start another navigation goal.
  Direct duplicate requests are ignored; the helper can report the existing task.
- Outside map: `task unreachable-demo 100 100`; expect failure and reservation
  release, usually after the 20s planning failure period plus CPU overhead.
- Busy test already passed from poses near (0,4)/(2,2): submit `task busy-001 0 6`
  then `task busy-002 2 4` back to back. Distinct robot assignments overlapped.
  Do not reuse these names as new tasks in the old dispatcher process.
- Failure log: `tail -80 "$(cat /tmp/checkpoint-latest-launch.txt)"` plus the
  dispatcher log. Inspect with graph/tf-check before changing namespaces or TF
  sources. If asset preparation stops, report the named model and error; it has
  not launched the simulation. Verified cached assets remain saved for retry.
- Robots invisible: keep the current launch running; use `bash
  warehouse_sim/docker/checkpoint.sh models` to list models and their world
  poses. Compare backend state with the GUI Entity Tree before changing spawn
  or rendering settings. A successful entity-creation log alone is not visual
  confirmation. `bash warehouse_sim/docker/checkpoint.sh focus r100_0000` requests
  camera focus via /gui/move_to; it does not move the robot. Inspect GUI output
  as well as the response. Do not move robot models by hand during navigation tests.
- Inactive controllers after loading/Play: capture logs, run `bash
  warehouse_sim/docker/checkpoint.sh recover`, then check again. Record manual
  intervention; it does not establish automatic startup reliability.
- A shell `>` prompt means unfinished quoting. Ctrl+C in that terminal, then use
  the helper commands. A blinking cursor in the dispatcher terminal is normal.
- Lost terminal: inspect docker ps and stop only the identified project container
  with docker stop NAME before starting another world. Never prune Docker or
  delete volumes as recovery. Never run a second navigation server for a robot.
- Shutdown stuck after Ctrl+C: repeated interrupts can be ignored by launch.
  From another terminal use `bash warehouse_sim/docker/checkpoint.sh stop`,
  then verify docker ps before restarting.
  Record whether this recovery was needed in the rehearsal results.
- Unconfirmed item delivery: inspect status and retry the same ID. For a known
  terminal item that should be a new task, use a new ID. Do not restart the
  dispatcher with uncertain/in-flight goals; stop the simulation first.

## Presentation outline

- Works: two namespaced Ridgebacks in one warehouse; each reaches a different
  goal. A submitted item location selects an available robot, tracks the task,
  and reports arrival or failure. Show the required sequence in steps 4–6.
- Explain: AMCL localizes against the saved map; our A* planner/follower serves
  NavigateToPose. Assignment currently uses straight-line distance. Busy robots
  are reserved; duplicate IDs do not create another goal. Outside-map tasks fail
  and release their robot. Success is arrival, not pickup.
- Incomplete: physical pickup/delivery, AprilTag confirmation, Velodyne conversion,
  shortest-planned-path assignment, persistent task storage and general fleet
  traffic/deadlock coordination. Tested short concurrent routes do not prove
  arbitrary collision-free traffic.
- Next checkpoint: planned-path costs and task persistence, traffic coordination,
  and the agreed Velodyne model/camera/AprilTag setup.

## Remaining verification

All nine Fuel assets prepared in a live Docker launch; three verified assets
were reused across containers, six downloaded successfully, and both robots are
visible. Fresh-start independent goals and dispatched rehearsal-001 success/release
passed in sequence. Review/time the short presentation; teammate setup is untested.
Full offline restart using all nine cached assets has not been tested. Runtime
commands run in normal Ubuntu terminals because Codex Docker access is blocked. Append its actual readiness, both action
results, observed robot behavior, item task result and any interventions here.
Historical logs and the prior detailed progress record are preserved at:

/home/para/robotics_project/checkpoint_evidence/20261122-232517-before-rehearsal
