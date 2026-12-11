# Navigation maneuver tests

This test set isolates propulsion, global path planning, local path following,
and complete obstacle avoidance. It is intentionally shorter than a GPS
shuttle run. Every execution produces per-scenario JSON plus suite-level
JUnit, JSON, and HTML reports.

## Run the complete set

Build and source the workspace, then run:

```bash
repository_root="$(git rev-parse --show-toplevel)"
cd "$repository_root/ros_ws"
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to karaburan_navigation_tests
source install/setup.bash
bash install/karaburan_navigation_tests/share/karaburan_navigation_tests/scripts/run_maneuver_tests.sh
```

Without an argument, the report is written to the standard flat directory
`<repository-root>/test-results-YYYYMMDDHHMMSS`. Pass a directory only to
override that location, for example in CI:

```bash
bash install/karaburan_navigation_tests/share/karaburan_navigation_tests/scripts/run_maneuver_tests.sh \
  "$RUNNER_TEMP/karaburan-maneuver-results"
```

Add one or more scenario names after the report directory for a quick focused
run. This is the preferred feedback loop while tuning a controller:

```bash
bash install/karaburan_navigation_tests/share/karaburan_navigation_tests/scripts/run_maneuver_tests.sh \
  "$repository_root/test-results-$(date +%Y%m%d%H%M%S)" \
  actuator_straight follow_straight
```

Each scenario gets a fresh headless Gazebo server. The dedicated world requests
four simulated seconds per wall-clock second. Actual acceleration depends on
the host CPU. RViz, Leaflet, recording, and physical instruments are disabled.
The script assigns each scenario a private ROS domain and Gazebo partition, so
a normal simulation can remain active without mixing clocks, topics, or world
services. Separate domains also prevent DDS discovery state from one fresh
simulator leaking into the next one.
Set `KARABURAN_TEST_DOMAIN_ID` or `KARABURAN_TEST_GZ_PARTITION` only when a CI
executor needs fixed identifiers.

## Results and diagnostics

The command exits with status `1` when any acceptance check fails, when a
runner crashes, or when a scenario does not write its result. The report
directory contains:

- `junit.xml`: one test case per scenario. CI systems display failed scenarios
  as red tests rather than treating a completed script as success.
- `summary.json`: a small suite summary suitable for automation.
- `report.html`: a self-contained `junit2html` report listing every test case,
  the exact failed acceptance checks, observed metrics, relevant log lines, and
  the names of the related artifacts.
- `<scenario>.svg`: a static plot of the actual XY trajectory and reference
  path, labelled with the scenario status and failed checks. Every plot is
  also embedded directly in the combined HTML report, for both passed and
  failed scenarios.
- `<scenario>.json`: the complete trace used to calculate the result.
- `<scenario>.launch.log` and `<scenario>.runner.log`: plain-text logs with ANSI
  terminal colour removed. The HTML report includes only relevant warning and
  error lines; the full logs remain available for deeper investigation.

Open `report.html` in a browser on the workstation used to inspect the test.
It has no external assets and does not need a running ROS graph or web server.

## Run every navigation test in one report

Run all manoeuvre scenarios and the normal `karaburan_navigation_tests`,
`navigation`, and `karaburan_simulation` package tests with one command:

```bash
bash install/karaburan_navigation_tests/share/karaburan_navigation_tests/scripts/run_simulation_tests.sh
```

By default this also discovers the repository root from the sourced ROS
workspace and creates exactly one flat directory there named
`test-results-YYYYMMDDHHMMSS`, for example
`test-results-20260821221557`. It contains one combined `report.html` and
`junit.xml`, plus the original JUnit files, embedded and standalone SVG plots,
JSON traces, and plain-text logs. No result subdirectories are created. A
failing test or missing result makes the command exit with status `1`.

Repeated simulator launches default to UDP transport to avoid stale Fast DDS
shared-memory state. Override the transport explicitly when investigating DDS:

```bash
FASTDDS_BUILTIN_TRANSPORTS=DEFAULT bash install/karaburan_navigation_tests/share/karaburan_navigation_tests/scripts/run_simulation_tests.sh
```

This changes only the test process transport, using the documented
[Fast DDS transport setting](https://fast-dds.docs.eprosima.com/en/2.14.x/fastdds/env_vars/env_vars.html).
Keep the failed startup log when retrying; a startup without a recorded
trajectory is not evidence that a navigation scenario passed.

## Scenarios and gates

The report separates three layers so a propulsion defect cannot be mistaken
for a route-planning defect:

- `actuator`: open-loop commands bypass Nav2 and validate simulation thrust.
- `controller`: a supplied local path validates tracking without global
  planning.
- `planner`: direct global-planning checks and complete obstacle execution.

- `actuator_straight`: three metres of open-loop forward thrust.
- `actuator_turn_left` and `actuator_turn_right`: symmetric steering signs.
- `follow_straight`: a three-metre path sent directly to `FollowPath`.
- `follow_arc_left` and `follow_arc_right`: five-metre-radius controller paths.
- `planner_direct`: six aligned 30-metre plans at representative headings,
  requested directly from `ComputePathToPose` without moving the boat. Every
  plan must be monotonic, cusp-free, within 0.5 metres of the straight line,
  and no more than 0.30 metres longer than that line. The 0.25-metre endpoint
  tolerance matches the planner tolerance and the 0.20-metre costmap grid;
  metre-scale lateral detours still fail independently.
  Each heading also gets an individual SVG, with the requested starting bow
  direction. Failed planner requests retain their diagnostics while the other
  headings continue to run.
- `planner_island`: plans a smooth, forward-only route around a 2.5-metre
  island and rejects loops, cusps, side changes, and excessive detours. The
  actual starting position and bow course are passed to the planner and
  checked against the returned departure. Course steps must remain within
  15 degrees over the existing 0.50-metre measurement spans.
- `planner_on_demand`: inserts an obstacle while the tight planner is absent,
  then requests two cold-start paths. Both paths must clear the obstacle and
  use fresh post-start sensor/map evidence. The native process must be reaped
  before each result. A canceled request and an intentionally invalid planner
  request must also finish with no remaining native process.
- `island_navigation`: sails that island route and checks endpoint,
  cross-track error, forward-only motion, efficiency, and heel angle.
- `open_obstacle_port` and `open_obstacle_starboard`: mirrored isolated blocks
  at 1.5 metres and an eight-metre navigation goal. Open water remains
  available around the block, so any reverse command fails the scenario.
  Every published plan is retained with its actual request pose. Its complete
  hull sweep must clear the block; a short correct departure chord cannot hide
  a path through the obstacle. Grey dashed lines in the SVG show plan history.
- `harbour_reverse_stern_port` and `harbour_reverse_stern_starboard`: mirrored
  C-shaped berths. A wall blocks straight reverse travel and one side wall
  blocks the wrong arc, so the stern must leave through the named side.
- `harbour_reverse_straight`: a symmetric U-shaped berth in which both arcs
  meet a side wall and straight reverse is the shortest clear departure.
- `harbour_dock_stern_port` and `harbour_dock_stern_starboard`: approach the
  mirrored berth from open water, turn approximately 90 degrees, and finish
  bow-first at the original berth pose.
- `harbour_dock_straight`: approaches the symmetric berth directly and must
  not introduce an unnecessary turn.

The open-water reports require forward-only travel, obstacle clearance, no
loop, reasonable path efficiency, decreasing goal distance, and successful
goal completion. The harbour reports isolate the initial departure. They
require one uninterrupted reverse segment and either a straight 2.8-metre
escape or the selected 2-metre-radius, 90-degree arc. The plot draws the quay
geometry and start/end bow headings, so a wrong stern direction is visible as
well as machine-verifiable. Docking checks use the complete padded Nav2 hull
footprint at every recorded pose, reject quay overlap, and require a
collision-free forward approach, final position, final heading, route
efficiency, and realistic heel. Every plot overlays sampled 0.56 x 0.30 metre
hull footprints so the centre line is not mistaken for the space occupied by
the boat. A non-finite Gazebo, sensor, or EKF pose terminates the action early
and fails as `finite_simulation_state`; invalid samples are not written into
JSON or SVG artifacts.

The simulated water surface uses a separate rendering visibility bit that the
GPU lidar excludes. Otherwise pitch can turn a cosmetic water-plane echo into
a false wall, including in the nominally empty-water planning tests. Recovery
preserves obstacle cells; ordinary scan raytracing clears observed free water.
Final bow alignment uses a bounded on-the-spot rotation and a progress checker
that counts angular movement as well as translation.

Global planning first tries a two-metre forward turning radius on a 0.10-metre
grid with 100 heading bins. If that geometry cannot find a route, the behaviour
tree tries the one-metre `/close_quarters/compute_path_to_pose` forward
planner before reverse recovery. That fallback retains the previous
0.20-metre search grid and 72 heading bins in a separate planner process:
Smac Hybrid [shares static search tables between plugins in one process](
https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_smac_planner/src/node_hybrid.cpp#L34-L41).
Both planners preserve their collision-checked primitives; the
post-smoother is disabled. This keeps broad island routes compatible with
tighter departures beside a quay or block. The finer global grid uses four
times as many cells as the previous 0.20-metre grid; runtime and memory on the
Pi 3 still need hardware measurement, including the second planner process.

The tight planner is started only when its action is called. A lightweight
coordinator shares the existing reverse-controller Python process; there is no
idle native tight planner, lifecycle-manager process, or additional Python
interpreter. Each request configures and activates an isolated native planner,
then stops and reaps it before returning success, failure, or cancellation.
Only one tight-planning request is accepted at a time; startup, sensor readiness,
and planning have a bounded 20-second wall deadline.

The coordinator retains lidar messages until their timestamped TF transform
arrives. It pairs the slower full costmap publications with preceding fresh
scans, requires at least two post-start scans and map frames, and verifies that
the latest marking endpoints are represented by occupied map cells. Empty
water scans remain valid; malformed or stale scans do not. Before publishing a
path, it independently checks the full padded hull sweep against the latest
laser endpoints. Raw startup paths stay on a private topic. The public action
endpoint remains `/close_quarters/compute_path_to_pose`; JSON diagnostics on
`/close_quarters/status` expose the generation, native PID, map evidence, and
final stopped state.

Each request also owns a temporary ROS I/O node and executor thread inside the
existing controller process. Cleanup stops and joins this executor before
destroying its subscriptions, TF listener and action client. This prevents a
canceled cold start from racing the long-lived coordinator's wait set. The
regression suite exercises blocked-callback cleanup and repeated cold restarts.
Scenario teardown also drains the complete launch process group so that a
Gazebo child cannot remain running after its launch parent exits.

## CI policy

The deterministic metric tests run in every normal `colcon test` and therefore
in the existing GitHub Actions job. They verify thresholds and ensure that a
recorded circle fails.

Every push also runs the complete Gazebo set in the `gazebo_simulation` job.
The job builds `docker/Dockerfile.ros-jazzy-simulation`, uses Mesa llvmpipe and
Xvfb for real software OpenGL rendering (including the GPU lidar), and requires
no host GPU. It uses four CPUs and an 8 GiB container limit on the public Linux
runner. A failed scenario or missing result fails the job. The single HTML
report, original and merged JUnit files, logs, and every passed/failed SVG are
uploaded together, including when tests fail. The ordinary package/lint job
continues to run separately.

Reproduce the GitHub environment from the repository root:

```bash
repository_root="$(git rev-parse --show-toplevel)"
docker build --pull -f docker/Dockerfile.ros-jazzy-simulation -t karaburan-simulation-test .
docker run --rm --init --cpus=4 --memory=8g --shm-size=512m \
  -v "$repository_root/simulation-results:/results" karaburan-simulation-test
```
