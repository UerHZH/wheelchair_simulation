# 二轮自平衡轮椅 — Gazebo + RViz2 仿真包

## 📦 包结构

```
wheelchair_gazebo_sim/
├── package.xml                          # ROS2 包描述
├── setup.py / setup.cfg                 # Python 包配置
├── urdf/
│   └── wheelchair.urdf.xacro            # 轮椅 URDF 模型 (含物理参数)
├── config/
│   └── controllers.yaml                 # ros2_control 控制器配置
├── worlds/
│   └── wheelchair_world.sdf             # Gazebo 仿真世界
├── launch/
│   └── sim.launch.py                    # 一键启动文件
├── rviz/
│   └── wheelchair.rviz                  # RViz2 可视化配置
└── wheelchair_gazebo_sim/
    ├── torque_bridge.py                 # 力矩桥接 + 里程计节点
    └── target_sender.py                 # 目标位姿发送器 (测试用)
```

---

## 🔧 物理参数 (与 MATLAB 仿真 / LQR 控制器一致)

| 参数 | 符号 | 值 | 说明 |
|------|------|-----|------|
| 车身质量 | M | 60.0 kg | 含乘坐者 |
| 单轮质量 | m | 2.0 kg | — |
| 轮半径 | R | 0.15 m | — |
| 质心到轮轴距离 | L | 0.30 m | — |
| 左右轮间距 | d | 0.50 m | — |
| 俯仰转动惯量 | J_pitch | 5.4 kg·m² | 绕 Y 轴 |
| 偏航转动惯量 | J_yaw | 8.0 kg·m² | 绕 Z 轴 |
| 最大力矩 | τ_max | 50 N·m | 单轮 |

---

## 📡 话题接口

```
                    ┌──────────────────┐
                    │   LQR 控制器      │
                    │ (wheelchair_lqr   │
                    │  _control)        │
                    └──┬───────────┬───┘
          /cmd_torque │           │ /imu/data, /odom, /target_pose
              (Wrench)│           │
                    ▼           ▲
            ┌──────────────────┐│
            │  torque_bridge   ││
            │  (本包)           ││
            └──┬───────────┬───┘│
               │           │    │
    /effort_controller/     │    │
      commands (Float64)    │    │
               │           │    │
               ▼           ▼    ▼
        ┌──────────────────────────┐
        │     Gazebo 仿真环境       │
        │  (ros2_control + IMU)    │
        └──────────────────────────┘
```

| 话题 | 消息类型 | 方向 | 说明 |
|------|---------|------|------|
| `/cmd_torque` | geometry_msgs/Wrench | LQR → bridge | 左右轮力矩 [τ_L, τ_R] |
| `/effort_controller/commands` | std_msgs/Float64MultiArray | bridge → Gazebo | ros2_control 力矩输入 |
| `/imu/data` | sensor_msgs/Imu | Gazebo → LQR | IMU 数据 (俯仰/偏航/角速度) |
| `/odom` | nav_msgs/Odometry | bridge → LQR | 里程计 (位移/速度/航向) |
| `/joint_states` | sensor_msgs/JointState | Gazebo → bridge | 关节状态 (轮速) |
| `/target_pose` | geometry_msgs/PoseStamped | 用户 → LQR | 目标位姿 |

---

## 🚀 安装依赖

```bash
# ROS2 Humble
sudo apt install ros-humble-gazebo-ros-pkgs \
    ros-humble-gazebo-ros2-control \
    ros-humble-ros2-control \
    ros-humble-effort-controllers \
    ros-humble-joint-state-broadcaster \
    ros-humble-xacro \
    ros-humble-robot-state-publisher \
    ros-humble-rviz2

# ROS2 Jazzy (如果用 Jazzy)
sudo apt install ros-jazzy-gazebo-ros-pkgs \
    ros-jazzy-gazebo-ros2-control \
    ros-jazzy-ros2-control \
    ros-jazzy-effort-controllers \
    ros-jazzy-joint-state-broadcaster \
    ros-jazzy-xacro \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-rviz2
```

---

## 🏗️ 编译

```bash
# 假设工作空间为 ~/ros2_ws
cd ~/ros2_ws/src

# 复制本包到工作空间
cp -r wheelchair_gazebo_sim ./

# 编译
cd ~/ros2_ws
colcon build --packages-select wheelchair_gazebo_sim

# 加载环境
source install/setup.bash
```

---

## ▶️ 运行

### 1. 仅启动仿真环境 (Gazebo + RViz2)

```bash
ros2 launch wheelchair_gazebo_sim sim.launch.py
```

此时轮椅会出现在 Gazebo 中，RViz2 显示机器人模型。
Gazebo 会自动取消暂停，轮椅会因重力前倾/后倒 (无控制器)。

### 2. 同时启动 LQR 控制器 + 目标位姿

```bash
# 先确保 wheelchair_lqr_control 已编译
colcon build --packages-select wheelchair_lqr_control
source install/setup.bash

# 启动仿真 + LQR + 目标发送
ros2 launch wheelchair_gazebo_sim sim.launch.py \
    run_lqr:=true \
    target_pos:=1.0 \
    target_yaw:=0.0
```

### 3. 手动发送目标位姿

```bash
# 在另一个终端
ros2 topic pub /target_pose geometry_msgs/PoseStamped \
    "{header: {frame_id: 'odom'},
      pose: {position: {x: 1.0, y: 0.0, z: 0.0},
             orientation: {z: 0.0, w: 1.0}}}" \
    --rate 10
```

### 4. 单独运行目标发送器

```bash
ros2 run wheelchair_gazebo_sim target_sender --ros-args \
    -p position:=2.0 -p yaw:=0.5
```

---

## 🧪 调试技巧

### 查看话题列表
```bash
ros2 topic list
```

### 查看 IMU 数据
```bash
ros2 topic echo /imu/data
```

### 查看里程计
```bash
ros2 topic echo /odom
```

### 查看力矩命令
```bash
ros2 topic echo /cmd_torque
```

### 查看 TF 树
```bash
ros2 run tf2_tools view_frames
```

### 检查控制器状态
```bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
```

### 全栈快速重启
```bash
# 在工作空间根目录执行：
bash scripts/reset_sim_fast.sh
```

该脚本现在会：
- 终止当前 Gazebo / ros2_control / torque_bridge / 控制器进程组，
- 重新执行 `ros2 launch wheelchair_gazebo_sim sim.launch.py ...`，
- 等待 `/controller_manager`、`joint_state_broadcaster`、`effort_controller`、`/odom`、`/imu/data` 就绪，
- 在启用 LQR 时额外等待 `/lqr_controller/set_parameters` 可用。

这样做比仅调用 Gazebo reset service 更慢，但能清掉 `torque_bridge` 和 `lqr_controller` 的进程内状态，适合 RL/CEM 调参和重复 episode。

常用参数：
```bash
# 启动 LQR，但不启动内置 target_sender
bash scripts/reset_sim_fast.sh --run-lqr true --target-sender false

# 就绪后保持暂停，便于先改参数再继续
bash scripts/reset_sim_fast.sh --keep-paused

# 透传额外 launch 参数
bash scripts/reset_sim_fast.sh --launch-arg world_file:=/tmp/custom.world
```

---

## ⚠️ 注意事项

1. **Gazebo 暂停机制**: 启动时 Gazebo 处于暂停状态，等所有控制器就绪后自动取消暂停。如果轮椅仍然摔倒，可以手动暂停/恢复:
   ```bash
   ros2 service call /gazebo/pause_physics std_srvs/srv/Empty
   ros2 service call /gazebo/unpause_physics std_srvs/srv/Empty
   ```

2. **LQR 参数调整**: Gazebo 仿真与 MATLAB 理想模型存在差异 (摩擦、数值积分等)，可能需要微调 Q/R 矩阵。

3. **万向轮**: 后方有一个低摩擦万向轮防止侧翻，但不影响前后平衡动力学。

4. **力矩限幅**: ros2_control 中设置了 ±50 N·m 的力矩限幅，与 LQR 控制器一致。
