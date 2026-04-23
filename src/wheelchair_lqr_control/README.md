# 二轮自平衡轮椅 — LQR 全状态控制 ROS2 包

## 包结构

```
wheelchair_lqr_control/
├── package.xml
├── setup.py
├── setup.cfg
├── resource/
│   └── wheelchair_lqr_control
├── config/
│   └── lqr_params.yaml          # LQR 参数配置
├── launch/
│   └── lqr_control.launch.py    # Launch 文件
└── wheelchair_lqr_control/
    ├── __init__.py
    └── lqr_controller.py        # 控制器节点
```

## 依赖

- ROS2 (Humble / Iron / Jazzy)
- Python 3
- `scipy` (Riccati 方程求解)
- `numpy`

```bash
pip install scipy numpy
```

## 编译

```bash
# 放到 ROS2 工作空间的 src 目录下
cp -r wheelchair_lqr_control ~/ros2_ws/src/
cd ~/ros2_ws
colcon build --packages-select wheelchair_lqr_control
source install/setup.bash
```

## 运行

```bash
# 启动控制器
ros2 launch wheelchair_lqr_control lqr_control.launch.py

# 指定自定义参数文件
ros2 launch wheelchair_lqr_control lqr_control.launch.py config_file:=/path/to/my_params.yaml
```

## 话题接口

### 订阅 (输入)

| 话题 | 类型 | 说明 |
|------|------|------|
| `/imu/data` | `sensor_msgs/Imu` | IMU 数据（四元数 + 角速度） |
| `/odom` | `nav_msgs/Odometry` | 里程计（位移 + 速度） |
| `/target_pose` | `geometry_msgs/PoseStamped` | 目标位姿（位置 + 航向） |

### 发布 (输出)

| 话题 | 类型 | 说明 |
|------|------|------|
| `/cmd_torque` | `geometry_msgs/Wrench` | 左右轮力矩命令 |

力矩映射：
- `torque.x` → τ_L (左轮力矩, N·m)
- `torque.y` → τ_R (右轮力矩, N·m)

## 发送目标指令

```bash
# 发送目标位置 1.0m，航向 0.5rad (≈28.6°)
ros2 topic pub --once /target_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'base_link'}, \
    pose: {position: {x: 1.0, y: 0.0, z: 0.0}, \
           orientation: {x: 0.0, y: 0.0, z: 0.247, w: 0.969}}}"
```

> orientation.z / orientation.w 需要根据目标 yaw 角计算：
> `z = sin(yaw/2)`, `w = cos(yaw/2)`

## 参数配置

所有参数在 `config/lqr_params.yaml` 中配置，支持运行时热加载：

```yaml
# 修改 LQR 权重
lqr:
  Q: [2000.0, 500.0, 100000.0, 1000.0, 100.0, 100.0]
  R: [2.0, 2.0]

# 修改力矩限幅
limits:
  torque_max: 50.0

# 修改控制频率
control:
  rate: 100.0

# 修改话题名称（适配你的机器人）
topics:
  imu: "/imu/data"
  odom: "/odom"
  cmd_torque: "/cmd_torque"
  target_pose: "/target_pose"
```

## 控制原理

```
状态向量: x = [p, v, θ, ω, ψ, ψ̇]
参考向量: r = [p_ref, 0, 0, 0, ψ_ref, 0]
状态误差: e = x - r
控制律:   u = -K * e
```

K 矩阵由 `scipy.linalg.solve_continuous_are` 在线求解 Riccati 方程得到，
与 MATLAB `lqr(A, B, Q, R)` 结果一致。
