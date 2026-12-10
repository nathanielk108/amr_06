# Project Boomerang — integrated workspace

This combines Nathaniel's existing `boomarang` FastSLAM package with Luke's `navigation` and `object_detection` packages. Ewan's exploration and return-home planner are not yet supplied and have not been replaced with new algorithms. No mission can complete autonomously until those nodes are added. The project/package spelling `boomarang` is preserved.

## Build and launch

From a sourced ROS 2 environment, place this workspace on the companion laptop. From its root:

```bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
ros2 launch boomarang mission.launch.py
```

The launch file starts SLAM, the mission FSM, the path controller, the velocity gate and the existing pink detector. It does not launch the robot bringup. Bring up the robot and ensure its scan, odometry and camera topics are visible on the laptop first. Do not run another SLAM/localization stack publishing `map -> odom` or another application publishing the robot's `cmd_vel`.

Defaults: namespace `TTB06`, 30 seconds of exploration, return on target detection, 0.25 m/s maximum return speed. The fixed LiDAR mount uses the same transform as Luke's controller (`base_link <- rplidar_link`, +90 degree yaw, translation [-0.040, 0, 0.193] m). Verify that mount and those frame IDs before any movement; if the actual static TF is available and correct, use `fixed_lidar_transform:=false` for both nodes via launch. Only one transform is applied to each scan.

```bash
ros2 launch boomarang mission.launch.py exploration_seconds:=30.0 fixed_lidar_transform:=true
```

The detector defaults to the existing **provisional** model (not calibrated on the TurtleBot camera). Use a calibrated model when available, or disable detection during navigation tests:

```bash
ros2 launch boomarang mission.launch.py model_path:=/absolute/path/to/gaussian_model.yaml
ros2 launch boomarang mission.launch.py detector:=false
```

## Interfaces

All poses and planned paths use the frame `map`. The map topic remains `/map`, as in Nathaniel's original package. Robot-specific topics are namespaced. The following are the default fully qualified names:

| Topic | Type | Publisher | Subscriber |
|---|---|---|---|
| `/TTB06/scan` | sensor_msgs/LaserScan | TurtleBot | SLAM, motion controllers, gate |
| `/TTB06/odom` | nav_msgs/Odometry | TurtleBot | SLAM, path controller (frame discovery) |
| `/map` | nav_msgs/OccupancyGrid | SLAM | Ewan's planner/exploration, RViz |
| `/TTB06/estimated_pose` | geometry_msgs/PoseStamped | SLAM | FSM, path controller, Ewan, gate |
| `/TTB06/home_pose` | geometry_msgs/PoseStamped | SLAM | FSM, Ewan |
| `/TTB06/particles` | geometry_msgs/PoseArray | SLAM | RViz |
| `/TTB06/mission_state` | std_msgs/String | FSM | Ewan, path controller, gate |
| `/TTB06/exploration_cmd_vel` | geometry_msgs/Twist | Ewan's exploration node | Velocity gate |
| `/TTB06/planned_path` | nav_msgs/Path | Ewan's planner | Path controller |
| `/TTB06/return_cmd_vel` | geometry_msgs/Twist | Path controller | Velocity gate |
| `/TTB06/cmd_vel` | geometry_msgs/Twist | Velocity gate only | TurtleBot |
| `/TTB06/path_blocked` | std_msgs/Bool | Path controller | Ewan's planner |
| `/TTB06/path_complete` | std_msgs/Bool | Path controller | FSM |
| `/TTB06/target_detected` | std_msgs/Bool | Detector | FSM |
| `/TTB06/target_found` | std_msgs/Bool | FSM | Monitoring |

Map, home, mission state and target-found publishers are reliable and transient-local. Use matching subscription QoS for late joiners. The map contains `-1` unknown and `0..100` occupancy probabilities (not just binary 0/100). A conservative planner can treat known cells with occupancy <= 40 as traversable; inflate obstacles for the actual robot and controller clearance. Unknown space and uncertain cells should not be treated as free on return routes. The SLAM pose is propagated on new odometry messages between scan updates; the initial scan defines the home origin. No odometry reset is necessary. TF includes the existing robot TF tree plus SLAM's `map -> odom` correction.

## Ewan's remaining integration

- In EXPLORATION, publish obstacle-checked planar Twist commands on `exploration_cmd_vel` at 10 Hz or faster. Stop sending movement when the FSM leaves exploration or its heartbeat is lost. Never publish directly to `cmd_vel` with this launch running. The gate is not a collision avoidance algorithm; exploration must check scan validity and obstacle clearance.
- In RETURN_HOME, generate a path from the latest estimated pose to home in the current occupancy grid. Publish a reliable `nav_msgs/Path` on `planned_path` with `header.frame_id = "map"` and an increasing nonzero timestamp. Each waypoint must be expressed in the same frame, and the last waypoint should be the actual home pose. Send after the controller receives RETURN_HOME (e.g. repeat the route with fresh timestamps until the controller accepts it; identical routes do not reset progress). Use the latest pose/map and replan on `path_blocked=true`; if no safe path exists, publish an empty path to cancel motion and retry when the map permits. A different route clears the controller's obstruction request. Do not publish return velocity commands from the planner.
- Use the launch namespace or remap these topics when Ewan adds his package. There is no need to modify the SLAM algorithm or FSM for those interfaces.

## Motion handoff

The velocity gate is the sole publisher of robot `cmd_vel` during the integrated launch. It forwards only exploration commands in EXPLORATION and only the path controller's commands in RETURN_HOME. It discards cached commands on state transitions and publishes zero in IDLE, COMPLETE, and upon missing/stale state (>500 ms), selected command (>300 ms), estimated pose or scan (>500 ms). This is an additional receipt watchdog, not a substitute for the controller's scan validation, collision avoidance, hardware watchdog or physical emergency stop. Luke's existing direct-run path controller still defaults to `cmd_vel` for isolated tests; the launch overrides it to `return_cmd_vel`.

## Test in a supervised area

Before starting, check the streams and confirm that only the gate publishes the robot command topic:

```bash
ros2 topic hz /TTB06/estimated_pose
ros2 topic echo /TTB06/home_pose --qos-durability transient_local --once
ros2 topic echo /map --qos-durability transient_local --once --field info
ros2 topic info /TTB06/cmd_vel -v
ros2 topic echo /TTB06/mission_state
```

Use RViz with fixed frame `map` to display `/map`, `/TTB06/estimated_pose`, `/TTB06/particles`, the scan and TF. Confirm that the map and current pose agree before moving. The FSM will reject start until home and a fresh pose are available.

```bash
ros2 service call /TTB06/start_mission std_srvs/srv/Trigger '{}'
ros2 service call /TTB06/return_home std_srvs/srv/Trigger '{}'
ros2 service call /TTB06/stop_mission std_srvs/srv/Trigger '{}'
```

With Ewan's nodes absent, starting a mission does not move the robot and return mode waits for a planned path. Once installed, test exploration, timed return, return on detection, blockage/replanning, and manual stop individually. Check the actual robot position against a marked starting point. The FSM declares COMPLETE only after fresh path completion and being within 0.15 m of home for 0.5 seconds.

The original `test_navigation.py` and `test_paths.py` are retained for **isolated** testing of Luke's controller. They publish their own fake pose/state/path data; never run them concurrently with the mission launch, SLAM, FSM, or Ewan's planner. Start those tests with the standalone controller using the original `odom` frame configuration.

## Verification status

The standalone C++ SLAM core and Python syntax can be tested without ROS. Full ROS builds, DDS/QoS interoperability, real TF frame IDs, motor command compatibility, and live robot behavior must be verified on the companion laptop. This is an integration of the existing Gaussian color detector, not a YOLO model. The supplied model remains provisional.
