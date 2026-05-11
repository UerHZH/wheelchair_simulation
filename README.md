# 轮椅导航与仿真分支

这个分支主要用于两类工作：

- 室内导航仿真
  使用 Gazebo + Nav2 + 地图 + AMCL
- 室外仿真与定位验证
  使用 Gazebo + GPS/IMU + `robot_localization` EKF

当前分支里有两套定位方式，分别服务于不同场景：

1. `AMCL + map`
   适合室内导航、已有二维地图的场景
2. `GPS + IMU + EKF`
   适合室外仿真、全局定位和传感器融合验证

## 包结构

主要包如下：

- `src/wheelchair_gazebo_sim`
  Gazebo 模型、世界、URDF、ros2_control、仿真启动入口
- `src/wheelchair_nav_bringup`
  室内导航、定位、地图、Nav2、EKF/GPS 融合入口
- `src/wheelchair_lqr_control`
  二轮平衡控制相关内容，当前分支不是重点
- `src/wheelchair_cascade_control`
  另一套控制实验包，当前分支不是重点

## 编译

```bash
source /opt/ros/humble/setup.bash
cd /home/hzh/wheelchair_simulation
colcon build --symlink-install
source install/setup.bash
```

如果只改导航相关：

```bash
colcon build --packages-select wheelchair_gazebo_sim wheelchair_nav_bringup --symlink-install
source install/setup.bash
```

## 室内导航

室内导航主入口：

```bash
ros2 launch wheelchair_nav_bringup nav_sim.launch.py
```

这个启动文件会做这些事：

- 启动导航版轮椅 Gazebo 模型
- 启动两路深度图转激光：
  一路给 Nav2 的 `/scan`
  一路给 AMCL 的 `/scan_amcl`
- 根据参数启动 `map_server`
- 可选启动 `AMCL`
- 可选启动 `robot_localization` EKF + `navsat_transform`
- 启动 Nav2：`planner_server`、`controller_server`、`bt_navigator` 等
- 启动 RViz 导航视图

需要注意的是，当前 `nav_sim.launch.py` 的默认值是：

- `use_ekf:=true`
- `use_amcl:=false`

也就是说，默认更偏向“EKF 融合定位 + Nav2”，而不是“默认直接 AMCL”。

默认地图文件：

- [test_map.yaml](./src/wheelchair_nav_bringup/maps/test_map.yaml)
- [test_map.pgm](./src/wheelchair_nav_bringup/maps/test_map.pgm)

默认 RViz 配置：

- [nav_demo.rviz](./src/wheelchair_nav_bringup/rviz/nav_demo.rviz)

## 室内定位方式

室内这条线支持两种定位配置：

- `AMCL + map`
- `EKF + map_server`

如果你要做传统室内导航定位，通常会显式打开 `AMCL`：

```bash
ros2 launch wheelchair_nav_bringup nav_sim.launch.py use_amcl:=true use_ekf:=false
```

定位链路大致如下：

```text
depth image -> /scan_amcl
                    ↓
                  AMCL
                    ↓
                 map -> odom
                    ↓
                  Nav2
```

相关文件：

- AMCL 参数：
  [amcl.yaml](./src/wheelchair_nav_bringup/config/amcl.yaml)
- 地图服务器参数：
  [map_server.yaml](./src/wheelchair_nav_bringup/config/map_server.yaml)
- 定位启动：
  [localization.launch.py](./src/wheelchair_nav_bringup/launch/localization.launch.py)

如果只想单独起室内 AMCL 定位：

```bash
ros2 launch wheelchair_nav_bringup localization.launch.py \
  map:=./src/wheelchair_nav_bringup/maps/test_map.yaml \
  amcl_params_file:=./src/wheelchair_nav_bringup/config/amcl.yaml \
  map_server_params_file:=./src/wheelchair_nav_bringup/config/map_server.yaml
```

## EKF / GPS 融合

这条线的重点不是激光地图定位，而是全局传感器融合。

这里使用：

- `/gps/fix`
- `/imu/data`
- `/odom`
- `robot_localization` 的 `ekf_node`
- `navsat_transform_node`

对应启动文件：

- [gps_fusion.launch.py](./src/wheelchair_nav_bringup/launch/gps_fusion.launch.py)

对应参数：

- [ekf_gps.yaml](./src/wheelchair_nav_bringup/config/ekf_gps.yaml)

单独启动 GPS/IMU/EKF 融合：

```bash
ros2 launch wheelchair_nav_bringup gps_fusion.launch.py \
  params_file:=./src/wheelchair_nav_bringup/config/ekf_gps.yaml
```

这套配置当前使用：

- `odom0: /odom`
- `imu0: /imu/data`
- `navsat_transform_node` 处理 `/gps/fix`
- `world_frame: odom`

更适合：

- 室外场景
- 没有静态地图时的定位验证
- 测试 GPS 与 IMU 的融合效果
- 或者在室内导航分支里先用一套连续、平滑的融合位姿替代纯 AMCL

## 两种定位方式怎么选

如果场景是室内导航，且你已经有静态地图：

- 优先用 `AMCL + map`
- 入口：`nav_sim.launch.py use_amcl:=true use_ekf:=false`
- 目标：让 Nav2 在已知地图中规划和导航

如果场景是室外仿真，或者你更想看连续融合位姿：

- 优先用 `GPS + IMU + EKF`
- 入口：`gps_fusion.launch.py`，或 `nav_sim.launch.py use_ekf:=true use_amcl:=false`
- 目标：得到连续、全局一致的定位结果

一个简单判断是：

- 有地图、要做室内路径规划：用 `AMCL`
- 更关注全局位置和传感器融合：用 `EKF + GPS`

## Nav2 启动

导航服务器入口：

- [navigation.launch.py](./src/wheelchair_nav_bringup/launch/navigation.launch.py)

主要会启动：

- `planner_server`
- `controller_server`
- `behavior_server`
- `bt_navigator`
- `waypoint_follower`

参数文件：

- [nav2_params.yaml](./src/wheelchair_nav_bringup/config/nav2_params.yaml)

如果只想单独起导航层：

```bash
ros2 launch wheelchair_nav_bringup navigation.launch.py \
  params_file:=./src/wheelchair_nav_bringup/config/nav2_params.yaml
```

## 常用启动组合

### 1. 室内导航完整链路

```bash
ros2 launch wheelchair_nav_bringup nav_sim.launch.py
```

### 2. 室内导航但不打开 Gazebo 图形界面

```bash
ros2 launch wheelchair_nav_bringup nav_sim.launch.py gazebo_gui:=false
```

### 3. 室内导航时使用 AMCL

```bash
ros2 launch wheelchair_nav_bringup nav_sim.launch.py use_amcl:=true use_ekf:=false
```

### 4. 室内导航时使用 EKF 融合定位

```bash
ros2 launch wheelchair_nav_bringup nav_sim.launch.py use_ekf:=true use_amcl:=false
```

### 5. 室内导航时指定自定义地图

```bash
ros2 launch wheelchair_nav_bringup nav_sim.launch.py \
  map:=/path/to/your_map.yaml \
  use_amcl:=true use_ekf:=false
```

### 6. 室外世界仿真

可以直接用 Gazebo 启动文件指定世界：

```bash
ros2 launch wheelchair_gazebo_sim sim.launch.py \
  model_variant:=nav \
  world_file:=/path/to/your_world.sdf
```

然后再单独起 GPS/IMU 融合：

```bash
ros2 launch wheelchair_nav_bringup gps_fusion.launch.py
```

## 重要参数

### `nav_sim.launch.py`

关键启动参数：

- `map`
  地图 yaml 路径
- `amcl_params_file`
  AMCL 参数文件
- `map_server_params_file`
  地图服务器参数文件
- `nav2_params_file`
  Nav2 参数文件
- `nav_rviz`
  是否启动 RViz
- `gazebo_gui`
  是否启动 Gazebo GUI
- `world_file`
  指定 Gazebo 世界文件
- `gazebo_master_uri`
  指定 Gazebo master URI
- `use_amcl`
  是否启用 AMCL
- `use_gps_initialpose`
  是否用 GPS 自动发布 `/initialpose`，当前只在 `use_amcl:=true` 时有意义
- `use_ekf`
  是否启用 EKF + `navsat_transform`
- `ekf_params_file`
  EKF 参数文件路径

### `ekf_gps.yaml`

这里最关键的是：

- `map_frame`
- `odom_frame`
- `base_link_frame`
- `world_frame`
- `odom0_config`
- `imu0_config`
- `use_odometry_yaw`

如果后续改传感器源、改坐标系，优先改这份文件。

### `amcl.yaml`

这里最关键的是：

- `base_frame_id`
- `odom_frame_id`
- `global_frame_id`
- `scan_topic`
- `initial_pose`

如果 AMCL 初始化不对、激光匹配不稳定，优先看这一份。

## 常用调试命令

看话题：

```bash
ros2 topic list
```

看激光：

```bash
ros2 topic echo /scan
```

看 GPS：

```bash
ros2 topic echo /gps/fix
```

看 EKF 输出：

```bash
ros2 topic echo /odometry/filtered
```

看导航动作接口：

```bash
ros2 action list
```

看 TF：

```bash
ros2 run tf2_ros tf2_echo map base_link
```

## 相关文件

- 仿真总启动：
  [sim.launch.py](./src/wheelchair_gazebo_sim/launch/sim.launch.py)
- 室内导航总启动：
  [nav_sim.launch.py](./src/wheelchair_nav_bringup/launch/nav_sim.launch.py)
- 室内定位：
  [localization.launch.py](./src/wheelchair_nav_bringup/launch/localization.launch.py)
- GPS/IMU 融合：
  [gps_fusion.launch.py](./src/wheelchair_nav_bringup/launch/gps_fusion.launch.py)
- 导航层：
  [navigation.launch.py](./src/wheelchair_nav_bringup/launch/navigation.launch.py)

## 当前建议

这个分支更适合这样理解：

- 室内导航主线：`nav_sim.launch.py`
- 室外仿真主线：`sim.launch.py + gps_fusion.launch.py`
- 地图定位：`AMCL + /scan_amcl`
- 传感器融合定位：`GPS + IMU + EKF`

如果后面你继续在这个分支上迭代，我建议默认先从 `nav_sim.launch.py` 起步，因为它把 Gazebo、定位、Nav2、RViz 都串起来了，最适合整体联调。
