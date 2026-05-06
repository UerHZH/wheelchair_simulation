# 二轮自平衡轮椅控制包

这个包当前提供的是一版更小、更直接的自平衡控制器，用于替代之前过于复杂且不稳定的 LQR 状态机实现。

现阶段目标很明确：
- 先稳定实现原地平衡
- 再验证小扰动恢复
- 最后再考虑更复杂的目标跟踪

## 当前接口

订阅：
- `/imu/data`
- `/odom`
- `/cmd_vel`
- `/target_pose`

发布：
- `/cmd_torque`

## 运行

```bash
ros2 launch wheelchair_lqr_control lqr_control.launch.py
```

或通过仿真总启动：

```bash
ros2 launch wheelchair_gazebo_sim sim.launch.py run_lqr:=true
```

虽然可执行名仍然是 `lqr_controller`，但内部实现已经改成简化自平衡控制器，以保持现有启动链路兼容。

## 参数

参数文件：

[`config/lqr_params.yaml`](./config/lqr_params.yaml)

关键参数分组：
- `control`: 运行频率、`cmd_vel` 使用方式、符号配置
- `limits`: 力矩限幅、倾角阈值、速度指令限幅
- `balance_loop`: 俯仰平衡主增益
- `command_loop`: 速度命令到俯仰参考的映射

## 说明

当前实现参考了 `~/ros2_sbr` 中“小型自平衡控制器”的思路，但已适配到本仓库轮椅模型的：
- IMU 话题
- 里程计话题
- 力矩输出接口
- Gazebo 仿真链路
