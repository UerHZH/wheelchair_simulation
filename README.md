# 二轮自平衡轮椅算法分支

这个分支用于二轮自平衡轮椅的 Gazebo 仿真、LQR 风格平衡控制验证，以及参数调试。

当前分支的重点是：
- 使用简化 LQR / 状态反馈思路实现轮椅平衡
- 在 Gazebo 中验证静态平衡、速度跟踪、偏航响应
- 保留一套 PID/级联控制器作为对照方案

如果只关心“现在推荐怎么跑”，直接看下面两部分：
- `LQR 控制器启动`
- `LQR 参数说明`

## 工作空间结构

主要包如下：

- `src/wheelchair_gazebo_sim`
  Gazebo 世界、URDF、ros2_control、桥接节点、总启动脚本
- `src/wheelchair_lqr_control`
  当前主用的 LQR 风格平衡控制器
- `src/wheelchair_cascade_control`
  级联 / PID 风格控制器，当前主要用于对照和试验

## 依赖与编译

基础环境：

```bash
source /opt/ros/humble/setup.bash
```

编译整个工作空间：

```bash
cd /home/hzh/wheelchair_simulation
colcon build --symlink-install
source install/setup.bash
```

如果只重编控制器：

```bash
colcon build --packages-select wheelchair_lqr_control --symlink-install
source install/setup.bash
```

## 仿真启动

只启动 Gazebo 轮椅模型：

```bash
ros2 launch wheelchair_gazebo_sim sim.launch.py
```

启动 Gazebo + LQR 控制器：

```bash
ros2 launch wheelchair_gazebo_sim sim.launch.py run_lqr:=true
```

只单独启动 LQR 控制器：

```bash
ros2 launch wheelchair_lqr_control lqr_control.launch.py
```

如果想运行 PID / 级联控制器：

```bash
ros2 launch wheelchair_gazebo_sim sim.launch.py run_cascade:=true
```

或者单独启动：

```bash
ros2 launch wheelchair_cascade_control cascade_control.launch.py
```

## LQR 控制器说明

虽然节点名仍然是 `lqr_controller`，但当前实现不是教科书式完整矩阵 LQR 求解器，而是一套更适合当前模型调试的简化状态反馈控制器。它保留了 LQR 风格的核心思想：以姿态、姿态角速度、速度和速度误差为主状态，用连续反馈直接生成左右轮控制量。

当前控制链路可以理解为：

```text
cmd_vel / target_pose
        ↓
   速度参考 velocity_ref
        ↓
   俯仰参考 pitch_ref
        ↓
俯仰环 + 速度阻尼 + 速度误差 + 前馈
        ↓
     body_torque
        ↓
 左右轮扭矩 /cmd_torque
```

控制器订阅：

- `/imu/data`
- `/odom`
- `/cmd_vel`
- `/target_pose`

控制器发布：

- `/cmd_torque`

Gazebo 中由桥接节点再把 `/cmd_torque` 转成左右轮控制输入。

## LQR 控制器特性

当前版本重点做了这些事情：

- 连续平衡控制
- 支持 `cmd_vel` 速度和偏航控制
- 支持 `target_pose` 目标位姿模式
- 支持 `fall_lock` 倾倒保护
- 支持零指令制动，减小停稳时漂移
- 支持速度前馈和速度误差反馈，提升跟踪速度
- 支持调试日志输出，便于看每个控制项的贡献

控制器日志里常见的 `terms[...]` 含义：

- `p`：俯仰比例项
- `d`：俯仰角速度阻尼项
- `i`：俯仰积分项
- `vd`：速度阻尼项
- `ve`：速度误差项
- `vff`：速度前馈项
- `zb`：零速度制动项

## LQR 参数说明

LQR 控制器参数文件：

[lqr_params.yaml](./src/wheelchair_lqr_control/config/lqr_params.yaml)

主要参数组如下。

### 1. `control`

运行和输入模式相关参数。

- `rate`
  控制频率，当前为 `100 Hz`
- `use_cmd_vel`
  是否启用 `/cmd_vel`
- `cmd_vel_timeout_sec`
  指令超时时间，超时后默认目标回零
- `use_target_pose`
  是否改用 `/target_pose`
- `pitch_sign`
  IMU 俯仰符号
- `odom_velocity_sign`
  里程计速度符号
- `drive_sign`
  线速度前进方向符号
- `output_sign`
  最终输出扭矩方向符号

如果出现“前进命令却后退”或“俯仰方向反了”，优先检查这一组。

### 2. `limits`

输出限幅和保护阈值。

- `torque_max`
  左右轮最大输出扭矩
- `torque_rate_max`
  扭矩变化率上限，抑制突变
- `pitch_ref_max_deg`
  最大目标俯仰角
- `pitch_abort_deg`
  开始进入恢复逻辑的俯仰阈值
- `fall_lock_pitch_deg`
  超过该角度进入倒地保护
- `cmd_vel_linear_max`
  最大线速度命令
- `cmd_vel_angular_max`
  最大偏航角速度命令

这一组决定了控制器“敢不敢发力”。

### 3. `balance_loop`

平衡主环参数，是最核心的一组。

- `kp_pitch`
  俯仰比例增益
- `kd_pitch`
  俯仰角速度阻尼增益
- `ki_pitch`
  俯仰积分增益
- `kp_velocity_damp`
  对实际速度的阻尼
- `kp_velocity_error`
  对目标速度误差的反馈
- `kp_velocity_ff`
  速度前馈
- `kp_zero_cmd_brake`
  没有速度命令时的附加制动

这一组直接决定“能不能稳住”和“稳住时抖不抖”。

### 4. `recover`

恢复与倒地保护相关参数。

- `pitch_kp_deg_per_deg`
  倾角恢复比例
- `pitch_rate_kp_deg_per_deg_s`
  倾角速度恢复比例
- `velocity_ref_max`
  恢复时允许生成的最大速度参考

这一组主要影响“快倒时能不能拉回来”。

### 5. `command_loop`

速度和偏航命令到平衡主环之间的映射层。

- `pitch_cmd_per_mps_deg`
  线速度命令对应多少俯仰参考角
- `yaw_rate_kp`
  偏航角速度误差增益
- `yaw_rate_limit`
  偏航参考限幅
- `yaw_torque_max`
  偏航控制最大扭矩
- `velocity_ref_accel_limit`
  速度参考加速斜率
- `velocity_ref_decel_limit`
  速度参考减速斜率

这一组主要影响“速度跟踪够不够快”和“转向会不会太猛”。

## LQR 使用方法

### 1. 原地平衡测试

```bash
ros2 launch wheelchair_gazebo_sim sim.launch.py run_lqr:=true
```

观察轮椅能否在无外部命令时持续站稳。

### 2. 发送速度命令

```bash
ros2 topic pub /cmd_vel geometry_msgs/Twist \
"{linear: {x: 0.03}, angular: {z: 0.0}}" -r 10
```

测试停止时可以直接停止发布，控制器会在超时后回零。

### 3. 测试偏航

```bash
ros2 topic pub /cmd_vel geometry_msgs/Twist \
"{linear: {x: 0.0}, angular: {z: 0.1}}" -r 10
```

如果偏航过快、停不住，优先调：

- `yaw_rate_kp`
- `yaw_torque_max`
- `cmd_vel_angular_max`

### 4. 查看调试日志

控制器会周期性输出：

- 当前速度与目标速度
- 当前俯仰角与参考俯仰角
- 各控制项 `terms[...]`
- 左右轮输出

这对调参非常重要，建议始终结合日志看问题，而不是只凭仿真画面判断。

## LQR 调参建议

一个简单有效的顺序是：

1. 先保证方向正确
2. 再保证原地能稳定平衡
3. 然后再加线速度跟踪
4. 最后再加偏航控制

更具体一点：

- 如果完全扶不住：
  先检查 `pitch_sign`、`drive_sign`、`odom_velocity_sign`、`output_sign`
- 如果会左右/前后高频抖动：
  优先减小 `kp_pitch`，或增大 `kd_pitch`
- 如果能稳住但很肉：
  增大 `kp_velocity_error`、`kp_velocity_ff`
- 如果停不下来：
  增大 `kp_zero_cmd_brake`
- 如果轻微震荡：
  降低 `kp_zero_cmd_brake` 或 `kp_velocity_error`
- 如果转向太猛：
  降低 `yaw_rate_kp`、`yaw_torque_max`

## PID / 级联控制器

PID / 级联控制器在这个分支里保留了下来，主要用于：

- 和 LQR 控制器做对照
- 验证不同控制结构在当前模型上的表现
- 做参数试验

参数文件：

[cascade_params.yaml](./src/wheelchair_cascade_control/config/cascade_params.yaml)

当前它包含：

- 外环位置 / 速度参考
- 中间层加速度 / 俯仰参考
- 内环俯仰平衡
- 偏航门控与恢复限幅

不过从目前这个分支的状态来看，LQR 控制器已经明显更稳定、调试链路也更清晰，因此日常建议优先使用 `run_lqr:=true`。

## 常用命令

查看话题：

```bash
ros2 topic list
```

看里程计：

```bash
ros2 topic echo /odom
```

看 IMU：

```bash
ros2 topic echo /imu/data
```

看 LQR 输出：

```bash
ros2 topic echo /cmd_torque
```

只重编 LQR：

```bash
colcon build --packages-select wheelchair_lqr_control --symlink-install
```

只重编 PID / cascade：

```bash
colcon build --packages-select wheelchair_cascade_control --symlink-install
```

## 相关文件

- LQR 控制器实现：
  [lqr_controller.py](./src/wheelchair_lqr_control/wheelchair_lqr_control/lqr_controller.py)
- LQR 参数：
  [lqr_params.yaml](./src/wheelchair_lqr_control/config/lqr_params.yaml)
- Gazebo 总启动：
  [sim.launch.py](./src/wheelchair_gazebo_sim/launch/sim.launch.py)
- PID / 级联控制器：
  [cascade_controller.py](./src/wheelchair_cascade_control/wheelchair_cascade_control/cascade_controller.py)

## 当前建议

如果你是在这个分支上继续做平衡调试，推荐默认流程是：

1. `ros2 launch wheelchair_gazebo_sim sim.launch.py run_lqr:=true`
2. 先做静态平衡
3. 再发很小的 `cmd_vel`
4. 结合日志看 `terms[...]` 调参

这一版分支的主要精力已经放在 LQR 控制链路上，所以 README 也以 LQR 为核心来组织。
