# Workspace source

This `src/` directory is a catkin workspace. The full project story, build instructions
and license/attribution details are in the [repository README](../README.md).

The original work for the thesis lives in two places:

- **`teleoperation/`** — the custom teleoperation and line-following stack (described below).
- **`vesc/vesc_hw_interface/`** — an adapted/extended `ros_control` hardware interface for the
  VESC (SoftBank Corp., Apache 2.0; see that package's own `README`).

All other packages are third-party (MIT RACECAR, `vesc` drivers, `razor_imu_9dof`, …) and are
used as-is or with configuration/URDF changes only.

## `teleoperation` package

A single, modular package that replaced the previous monolithic `racecar_additions` /
`racecar_class` code. Each node has one responsibility and communicates over the standard ROS
interfaces; teleop and autonomous commands are arbitrated through the `ackermann_cmd_mux`.

### Nodes

| Executable | Source | Role |
|------------|--------|------|
| `ps4_controller` | `src/ps4_controller.cpp` | PS4 teleoperation. Reads `joy`, publishes `AckermannDriveStamped` to `/ackermann_cmd_mux/input/teleop`. The Share button toggles between manual control and line following. |
| `xbox_controller` | `src/xbox_controller.cpp` | Xbox teleoperation. `~use_switch` routes commands through the manual/autonomous mux. |
| `detection` | `src/line_detection/detection.cpp`, `line_detection.cpp` | OpenCV line detection on the ZED camera image; publishes the desired driving direction. |
| `motion` | `src/line_detection/motion_node.cpp` | Subscribes to `direction` (`navigation` msg) and publishes `AckermannDriveStamped` to `/ackermann_cmd_mux/input/navigation`. |
| `switch` | `src/switch.cpp` | Runtime mode switch: forwards either the controller's or the line-follower's velocity/steering to the `ros_control` command topics, based on the current selection. |

### Messages

- `navigation.msg` — the driving direction for the line follower.

### Launch files

```bash
roslaunch teleoperation ps4_controller.launch                       # PS4 + joy_node
roslaunch teleoperation xbox_controller.launch use_switch:=true     # Xbox, via the mux
roslaunch teleoperation line_detection.launch                       # detection + motion
roslaunch teleoperation world.launch world:=racecar_house           # a Gazebo world only
```

To bring up the simulation together with a controller and line following, use the
`racecar_control` launch file:

```bash
roslaunch racecar_control all.launch ps4_controller:=true line_following:=true world_name:=racecar_line
```
