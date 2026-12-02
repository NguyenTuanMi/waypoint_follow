# Waypoint Follow (ROS 1 / Noetic)

This package sends a configured sequence of planar poses to the standard
`move_base` action server. Planning, obstacle avoidance, localization, and
low-level control remain the responsibility of the existing navigation stack.
The example coordinates are placeholders: replace them with verified free
space in the map used by your robot.

## Prerequisites before mapping or navigation

- **Robot and safety:** verify battery, emergency stop, drive motors, wheel
  encoders, brakes, and manual teleoperation. Keep a person at the emergency
  stop and test at low speed in a clear area.
- **Sensors and transforms:** confirm LiDAR/depth camera and odometry publish
  at expected rates; check sensor frame IDs, timestamps, TF connectivity, and
  that `map -> odom -> base_link` (or the robot's equivalent) is valid.
- **Software and network:** confirm ROS Noetic and message versions match,
  ROS master and topic connectivity work, clocks are synchronized, and
  `roswtf` reports no blocking issues.
- **Navigation data:** check the map is current and correctly scaled, the
  robot footprint/radius and inflation layer match the real platform, and
  localization is initialized with a plausible pose. Confirm the global and
  local costmaps are populated and the planner/controller are active.
- **Safe route:** use poses in the map frame and verify the full route and
  stopping distance against the map/costmap before enabling autonomous motion.

## Build and run in Docker

The host runs the ROS master, simulator, or rosbag; the container runs this
package. Docker Compose uses host networking so ROS 1 topic/action traffic can
cross the boundary.

1. Start `roscore` and your map/localization/robot bringup or simulator on the
   host. Ensure `move_base` is available on the ROS graph (normally as
   `/move_base`) and the container can reach the host's ROS master.
2. From this package directory, build the Noetic image:

   ```bash
   docker compose build
   ```

3. If the ROS master is not at `127.0.0.1`, export its reachable host URI before
   running the container:

   ```bash
   export ROS_MASTER_URI=http://<host-ip>:11311
   ```

4. Edit `config/waypoint_follow.yaml` to use five poses that are safe and
   reachable in the current map. `yaw` is radians in `map_frame`.
5. Launch:

   ```bash
   docker compose run --rm waypoint_follow roslaunch waypoint_follow waypoint_follow.launch
   ```

The package source is mounted read-only into the container. After changing
C++ code, rebuild the image with `docker compose build`; YAML edits take effect
on the next launch.

## Controller configuration and comparison

`move_base` must already be configured with a global planner, costmaps, robot
footprint, and the chosen local planner. The package includes example
parameters in `config/dwa_planner.yaml` and `config/teb_planner.yaml`; these
are starting points, not safe universal values. Configure `base_local_planner`
as `dwa_local_planner/DWAPlannerROS` for DWA or
`teb_local_planner/TebLocalPlannerROS` for TEB, then load the corresponding
file into the `move_base` private namespace before starting `move_base`.
For example, set `base_local_planner` in the `move_base` launch/configuration
to the matching plugin name, then load one parameter set:

```bash
rosparam load "$(rospack find waypoint_follow)/config/dwa_planner.yaml" /move_base
# Or use teb_planner.yaml for teb_local_planner/TebLocalPlannerROS.
```

The examples use the same nominal speed and goal tolerances to make a
comparison fair. First measure the robot's actual safe limits; then tune one
parameter group at a time:

1. Start with low maximum linear/angular velocities and accelerations.
2. Run the same route, map, initial pose, footprint, and obstacle setup for
   each controller, repeating trials at least three times.
3. Record completion/failure, collisions or near misses, time, path length,
   minimum obstacle clearance, and final position/yaw error.
4. Adjust DWA's simulation horizon and path/goal/obstacle cost biases, or TEB's
   obstacle, time-optimal, and kinematic weights. Change goal tolerances only
   to match the task's required accuracy.

DWA is widely used and straightforward to tune, but samples a finite set of
velocity commands and may be less smooth or struggle in tight geometry.
TEB optimizes a time-parameterized local trajectory and can handle kinematic
constraints and narrow passages well, but has more parameters and can be
sensitive to obstacle weights and initialization. Actual results depend on
the robot, costmaps, and environment; do not claim a controller is superior
without recording the trials.

## Design and failure behavior

The node validates its private `~waypoints` list at startup, waits up to
`~action_server_timeout` seconds for the configured action, and sends one
`MoveBaseGoal` at a time in the configured map frame. A waypoint is considered
reached only when `move_base` returns `SUCCEEDED`. A failed or timed-out goal
stops the sequence and exits non-zero. Set `goal_timeout` to a positive number
of seconds to bound each goal, or leave it at `0.0` to wait indefinitely.

## Scope

This package implements the waypoint node and its controller comparison
starting configurations (assignment Part B), with the prerequisite checklist
from Part A. The Part C bag simplifier is separate and needs the supplied
rosbag and its path topic/type to be implemented and validated meaningfully.