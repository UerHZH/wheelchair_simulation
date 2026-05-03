# Repository Guidelines

## Project Structure & Module Organization
This repository is a ROS 2 workspace rooted at `/home/hzh/wheelchair_simulation`. Source packages live in `src/`. The active packages are:

- `src/wheelchair_gazebo_sim`: Gazebo simulation assets and ROS 2 nodes.
- `src/wheelchair_lqr_control`: the LQR controller node and runtime parameters.

Within each package, Python code is under the package directory (`wheelchair_gazebo_sim/`, `wheelchair_lqr_control/`), launch files are in `launch/`, YAML configs are in `config/`, and robot/world assets are in `urdf/`, `worlds/`, and `rviz/`. Generated workspace outputs live in `build/`, `install/`, and `log/`; do not edit those by hand.

## Build, Test, and Development Commands
Run all commands from the workspace root unless noted.

- `source /opt/ros/humble/setup.bash`: load the ROS 2 base environment.
- `colcon build --symlink-install`: build all packages with editable Python links.
- `colcon build --symlink-install --packages-select wheelchair_lqr_control`: rebuild one package.
- `source install/setup.bash`: overlay this workspace after a successful build.
- `ros2 launch wheelchair_gazebo_sim sim.launch.py`: start the simulation stack.
- `ros2 launch wheelchair_lqr_control lqr_control.launch.py`: start only the controller.

## Coding Style & Naming Conventions
Follow PEP 8 for Python: 4-space indentation, `snake_case` for functions, variables, topics, and parameters, and `PascalCase` for classes. Keep ROS node names, package names, and launch/config filenames lowercase with underscores. Prefer small modules with one clear node responsibility. Preserve existing ROS 2 patterns in `setup.py`, `setup.cfg`, and `package.xml`.

## Testing Guidelines
There is no dedicated test suite yet. Before opening a change, rebuild with `colcon build --symlink-install` and smoke-test the affected launch file or node with `ros2 launch` or `ros2 run`. When adding tests, place them in a package-level `test/` directory and name files `test_*.py` so they are easy to discover later.

## Commit & Pull Request Guidelines
This workspace is not currently a standalone Git repository, so no local commit history is available to infer conventions. Use short imperative commit subjects such as `Add yaw target clamp to LQR controller`. Keep commits scoped to one logical change. PRs should include a brief description, touched packages, manual test commands, and screenshots or logs for launch or simulation changes.

## Configuration Tips
Update controller tuning in `src/wheelchair_lqr_control/config/lqr_params.yaml`. Update simulation controllers and robot assets in `src/wheelchair_gazebo_sim/config/` and `src/wheelchair_gazebo_sim/urdf/`. Rebuild after changing launch files, package metadata, or entry points.
