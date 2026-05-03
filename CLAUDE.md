# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Repository overview

This repository is a ROS 2 workspace rooted at the repo root. The main source packages live under `src/`:

- `wheelchair_gazebo_sim`: simulation integration package. Owns Gazebo/RViz launch, robot/world assets, ros2_control wiring, and helper nodes such as the torque bridge and target publisher.
- `wheelchair_lqr_control`: LQR-based balancing/motion controller.
- `wheelchair_cascade_control`: alternative cascade controller with the same high-level simulation interface.

Generated workspace outputs live in `build/`, `install/`, and `log/`; do not edit those directly.

## Environment and common commands

Run commands from the workspace root unless a command says otherwise.

### Base environment

```bash
source /opt/ros/humble/setup.bash
source scripts/use_sim_env.sh
```

`use_sim_env.sh` standardizes ROS networking for this workspace by setting:

- `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`
- `ROS_LOCALHOST_ONLY=1`
- `ROS_DOMAIN_ID=0`

After building, overlay the workspace:

```bash
source install/setup.bash
```

### Build

Build everything:

```bash
colcon build --symlink-install
```

Build one package:

```bash
colcon build --symlink-install --packages-select wheelchair_gazebo_sim
colcon build --symlink-install --packages-select wheelchair_lqr_control
colcon build --symlink-install --packages-select wheelchair_cascade_control
```

### Run

Start the simulation stack:

```bash
ros2 launch wheelchair_gazebo_sim sim.launch.py
```

Start simulation with LQR control:

```bash
ros2 launch wheelchair_gazebo_sim sim.launch.py run_lqr:=true
```

Start simulation with cascade control:

```bash
ros2 launch wheelchair_gazebo_sim sim.launch.py run_cascade:=true
```

Start simulation with a built-in target publisher:

```bash
ros2 launch wheelchair_gazebo_sim sim.launch.py run_lqr:=true use_target_sender:=true target_pos:=1.0 target_yaw:=0.0
```

Run controller packages directly:

```bash
ros2 launch wheelchair_lqr_control lqr_control.launch.py
ros2 launch wheelchair_cascade_control cascade_control.launch.py
```

Run an individual node:

```bash
ros2 run wheelchair_gazebo_sim target_sender --ros-args -p position:=2.0 -p yaw:=0.5
ros2 run wheelchair_gazebo_sim torque_bridge
ros2 run wheelchair_lqr_control lqr_controller
ros2 run wheelchair_cascade_control cascade_controller
```

### Inspect and debug

Useful ROS inspection commands:

```bash
ros2 topic list
ros2 topic echo /imu/data
ros2 topic echo /odom
ros2 topic echo /cmd_torque
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 run tf2_tools view_frames
```

### Tests and validation

There is no established automated test suite in this repository.

For targeted validation, rebuild the affected package and run the smallest relevant launch or node:

```bash
colcon build --symlink-install --packages-select wheelchair_lqr_control
source install/setup.bash
ros2 launch wheelchair_lqr_control lqr_control.launch.py
```

For full integration validation, use the simulation launch and inspect controller/topic behavior:

```bash
colcon build --symlink-install
source install/setup.bash
ros2 launch wheelchair_gazebo_sim sim.launch.py run_lqr:=true
```

## Architecture

### Top-level control flow

The main integration entrypoint is `src/wheelchair_gazebo_sim/launch/sim.launch.py`.

That launch file is the coordination layer for the whole workspace:

1. Starts Gazebo and RViz.
2. Publishes the robot description.
3. Starts ros2_control broadcasters/controllers when a controller package is enabled.
4. Starts `torque_bridge`, which converts controller output into Gazebo effort commands and publishes odometry.
5. Starts either the LQR controller or the cascade controller.
6. Optionally starts `target_sender` to keep publishing `/target_pose`.

Future edits to launch sequencing should be careful: the current startup order is intentional and uses delayed actions / process-exit chaining to avoid controller-manager race conditions.

### Package boundaries

#### `wheelchair_gazebo_sim`

This package owns the plant/integration side of the system:

- `launch/sim.launch.py`: top-level orchestration.
- `urdf/wheelchair.urdf.xacro`: robot model used for `robot_state_publisher` and RViz.
- `models/.../model.sdf.in` and `worlds/...`: Gazebo model/world assets.
- `config/controllers.yaml`: ros2_control controller definitions.
- `wheelchair_gazebo_sim/torque_bridge.py`: adapts `/cmd_torque` to `/effort_controller/commands` and derives `/odom` from joint states.
- `wheelchair_gazebo_sim/target_sender.py`: test helper for sending target poses.
- `wheelchair_gazebo_sim/publish_joint_states.py`: fallback/static publisher used when no controller stack is running.

A non-obvious detail from `sim.launch.py`: it generates a runtime world file under `/tmp` instead of relying on the usual Gazebo entity spawn path, because that path is known to trigger crashes on this machine.

Another important detail: Gazebo GUI software rendering is enabled by default to avoid graphics-driver issues.

#### `wheelchair_lqr_control`

This package owns the main advanced controller. The implementation is broader than a minimal static LQR: it includes state estimation/use of IMU + odometry inputs, target tracking, parameterized limits, and runtime-tunable behavior.

Important files:

- `wheelchair_lqr_control/lqr_controller.py`
- `config/lqr_params.yaml`
- `launch/lqr_control.launch.py`
- `wheelchair_lqr_control/rl_lqr_cem_tuner.py`

`config/lqr_params.yaml` is a primary tuning surface; changes there materially affect controller behavior.

#### `wheelchair_cascade_control`

This is an alternative controller package with a cascaded control structure. It presents the same external simulation contract as the LQR package, so the simulation layer can swap between them with launch arguments.

Important files:

- `wheelchair_cascade_control/cascade_controller.py`
- `config/cascade_params.yaml`
- `launch/cascade_control.launch.py`
- `wheelchair_cascade_control/rl_cascade_cem_tuner.py`

### Shared topic contract

The simulation and controller packages are loosely coupled through a stable topic boundary:

Inputs to controllers typically include:

- `/imu/data`
- `/odom`
- `/target_pose`
- optionally `/cmd_vel` in controller logic

Controller output is published on:

- `/cmd_torque`

`torque_bridge` is the adapter between `/cmd_torque` and Gazebo/ros2_control actuator commands.

When changing topic names or message contracts, check both the controller package and `wheelchair_gazebo_sim/torque_bridge.py` / launch wiring.

## Codebase conventions that matter

- This is an `ament_python` / `colcon` workspace, not a generic Python package repository.
- Preserve existing ROS 2 packaging patterns in `package.xml`, `setup.py`, and `setup.cfg`.
- Package-level Python lives under the package directory; launch files are in `launch/`; tunable parameters are in `config/`.
- Controller parameter YAML files are central to experimentation and tuning; prefer parameter changes there over hardcoding constants in nodes.
- Be cautious when changing `sim.launch.py`: it contains machine-specific workarounds and intentionally staged startup logic.
- For simulation behavior changes, the real validation path is usually launching Gazebo/RViz and observing topics/controllers, not running unit tests.
