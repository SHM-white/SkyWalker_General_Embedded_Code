# 头部惯性云台适配：接口与调用参考

> **定位**：提供基于头部 IMU 的两类惯性外环控制器——正式云台视觉直驱的 `HeadImuVisionController`，以及将惯性目标映射为关节 Rate 命令的 `InertialGimbalAdapter`。  
> **头文件 / 命名空间**：`include/robotics/gimbal/{head_imu_vision_controller,inertial_gimbal}.hpp`（`skywalker::robotics`）。  
> **Kconfig / 线程边界**：`CONFIG_SKYWALKER_ROBOTICS_INERTIAL_GIMBAL=y`（依赖 `SKYWALKER_ROBOTICS_GIMBAL`）；单一执行线程调用，不拥有电机、IMU 接收器或 CAN 总线；`HeadImuVisionController::update()` 为无状态纯计算 `const` 方法。  
> **核心单位与约定**：角度 rad、角速度 rad/s、加速度 rad/s²、时间 `now_us`（µs）；两轴数学有效性各自独立输出；IMU 质量或参考不足仅使数学输出无效，不撤销电机运行授权。

## 职责与关联

本模块包含两套互补的头部惯性控制接口：

1. **`HeadImuVisionController`（正式云台当前主视觉外环）**：直接使用 CAN3 外置头部 IMU 的世界姿态与陀螺仪角速度，输出 `PositionMotor::ExternalVelocityInput`，经 `GimbalExecutionInputs::{yaw_direct, pitch_direct}` 驱动底层速度内环，并集成软限位前瞻制动包络与越界回拉保护。
2. **`InertialGimbalAdapter`（通用惯性关节速率适配器）**：结合头部 IMU 快照与两轴机械编码器快照，将惯性世界/速率命令转换为关节空间 Rate `GimbalCommand`，供标准位置环 `GimbalExecutor` 消费，适用于惯性台架与非直驱路径。

- **输入 / 依赖**：[IMU 接口](imu.md)、[云台执行器](gimbal.md)、[命令仲裁](command.md)
- **消费者**：[双主控应用](application.md)

## 接口契约

### 1. `HeadImuVisionController`

```cpp
explicit HeadImuVisionController(const Config &config);
int HeadImuVisionController::validate() const;
HeadImuVisionOutput HeadImuVisionController::update(const HeadImuVisionInputs &in) const;
const HeadImuVisionController::Config &HeadImuVisionController::config() const;
```

头文件：[head_imu_vision_controller.hpp](../../include/robotics/gimbal/head_imu_vision_controller.hpp)。无内部可变状态，每周期纯函数计算两轴外部速度环输入。

| 输入字段（`HeadImuVisionInputs`） | 含义与边界 |
| --- | --- |
| `head_yaw_rad` / `head_pitch_rad` / `head_yaw_rate_rad_s` / `head_pitch_rate_rad_s` / `head_valid` | 头部 CAN IMU 世界欧拉角与世界角速度（rad、rad/s）。`head_valid=false` 时两轴均输出 `valid=false`。 |
| `yaw_target_*` / `pitch_target_*`（角度、速率、加速度、valid） | 视觉目标或规划参考（rad、rad/s、rad/s²）；Pitch 目标会受 `±max_inertial_pitch_rad` 约束。 |
| `yaw_joint_rad` / `pitch_joint_rad` 及对应 `valid` | 编码器坐标关节角；用于软限位制动包络与越界回拉计算。 |
| `carrier_rate_rad_s` / `carrier_valid` 与 `yaw_outward_budget_{pos,neg}_rad_s` / `yaw_budget_valid` | 板载 BMI088 载体偏航角速度与双 Yaw 分配器提供的外向行程预算，用于叠加前馈与收紧小 Yaw 制动边界。 |

**输出（`HeadImuVisionOutput`）：** `yaw_valid`、`pitch_valid`、`yaw_limit_clamped`、`pitch_limit_clamped`，以及已乘入电机方向符号的 `yaw_input` / `pitch_input`（`control::PositionMotor::ExternalVelocityInput`）。

**错误 / 边界：** `validate()` 在 `GimbalApp::init()` 时校验方向（±1）、限位区间与非负增益/减速度，非法返回 `-EINVAL`。

### 2. `InertialGimbalAdapter`

```cpp
explicit InertialGimbalAdapter(const Config &config);
InertialGimbalOutput InertialGimbalAdapter::update(const InertialGimbalInputs &inputs, core::TimeUs now_us);
InertialGimbalOutput InertialGimbalAdapter::suspend(core::TimeUs now_us, WaitReason reason, int error = 0);
```

头文件：[inertial_gimbal.hpp](../../include/robotics/gimbal/inertial_gimbal.hpp)。根据 `head` IMU 快照与 `yaw`/`pitch` 电机快照计算关节空间 Rate 命令。

| 输入字段（`InertialGimbalInputs`） | 含义与边界 |
| --- | --- |
| `head` / `yaw` / `pitch` | 保留原始采集时间戳与 `OrientationReference` 的 IMU 与电机快照。 |
| `command` / `source_stamp` / `prerequisites_ready` | 仲裁器云台命令、来源生产戳与前置就绪标志。 |
| `yaw_reference_valid` / `yaw_reference_rad` / `yaw_reference_rate_rad_s` | 可选：来自双 Yaw 分配器的可行世界 Yaw 参考，启用时替代内部 Yaw 积分目标。 |
| `pitch_rate_feedforward_valid` / `pitch_rate_feedforward_rad_s` | 可选：绝对视觉 Pitch 目标的世界角速度前馈。 |

**输出（`InertialGimbalOutput`）：** 关节空间 Rate `command`、保留原生产时间的 `source_stamp`、`RunStatus`、`head_yaw_rad`/`head_pitch_rad`、误差、`stabilization_valid`、两轴独立的 `yaw_output_valid`/`pitch_output_valid`，以及仅供诊断导出的载体速率估计 `carrier_yaw_rate_rad_s`/`carrier_pitch_rate_rad_s`（不参与控制公式，与 BMI088 载体速率不同源）。

**错误 / 边界：** 视觉目标的 `OrientationReference` 必须与头部 IMU 的 `frame_id`/`epoch` 匹配；IMU 超时、质量不足（`allow_unknown_quality=false` 时）或编码器快照过期将置对应轴 `output_valid=false`，且保留目标直至真实撤权。

## 调用示例

### 正式云台直驱路径（`HeadImuVisionController` → `GimbalExecutor`）

```cpp
const auto out = vision_control.update(vision_inputs);
gimbal_inputs.yaw_direct = {
    .valid = out.yaw_valid,
    .limit_clamped = out.yaw_limit_clamped,
    .input = out.yaw_input,
};
gimbal_inputs.pitch_direct = {
    .valid = out.pitch_valid,
    .limit_clamped = out.pitch_limit_clamped,
    .input = out.pitch_input,
};
const auto status = gimbal.update(gimbal_inputs, tick.now_us);
```

### 通用惯性适配路径（`InertialGimbalAdapter` → `GimbalExecutor`）

```cpp
const auto adapted = adapter.update(inertial_inputs, tick.now_us);
gimbal_inputs.command = adapted.command;
gimbal_inputs.source_stamp = adapted.source_stamp;
gimbal_inputs.yaw_output_valid = adapted.yaw_output_valid;
gimbal_inputs.pitch_output_valid = adapted.pitch_output_valid;
const auto status = gimbal.update(gimbal_inputs, tick.now_us);
```

## 配置对比与边界

| 配置结构 | 关键参数（库默认 vs 正式哨兵 `manual_profile.hpp`） |
| --- | --- |
| `HeadImuVisionController::Config` | 库默认：`yaw_angle_kp=15`、`pitch_angle_kp=14`、`yaw_max_rate=5`、`pitch_max_rate=4`、`yaw/pitch_brake_decel=12/20 rad/s²`、`limit_return_kp=6`。正式哨兵 `sentryVisionImuConfig()`：`yaw_angle_kp=16.5`、`pitch_angle_kp=13.0`、`yaw_max_rate=7.0`、`pitch_max_rate=5.5`、`yaw/pitch_brake_decel=20/25 rad/s²`、`limit_return_kp=8.0`、`yaw/pitch_limit_margin=0.03/0.02 rad`。 |
| `InertialGimbalAdapter::Config` | 库默认：`imu_timeout_us=20000`、`source_timeout_us=100000`、`command_timeout_ms=100`、`mechanical_timeout_ms=50`、`max_cycle_us=20000`、`yaw_kp/pitch_kp=3`、`gyro_damping=0.1`、`pitch_locked=true`、`allow_unknown_quality=false`。`sentryInertialConfig()` 设 `pitch_locked=false`、`allow_unknown_quality=true`、`max_goal_lead_rad=0`。 |

- 安装四元数（`ImuCalibration::head_sensor_to_body`）、关节方向符号（±1）与机械端点必须经实机核对，不可通过负 PID 增益修正方向。
- `InertialGimbalAdapter` 对 Rate 模式 Pitch 目标不做 `pitch_max_goal_lead_rad` 截断，防止松杆后误差常驻导致向限位爬行。

## 正文与源码

- [执行器架构](../modules/robotics/executors.md) · [双主控架构](../applications/dual-controller.md)
- [head_imu_vision_controller.hpp](../../include/robotics/gimbal/head_imu_vision_controller.hpp) · [head_imu_vision_controller.cpp](../../lib/robotics/head_imu_vision_controller.cpp)
- [inertial_gimbal.hpp](../../include/robotics/gimbal/inertial_gimbal.hpp) · [inertial_gimbal.cpp](../../lib/robotics/inertial_gimbal.cpp)
- [manual_profile.hpp](../../include/robotics/vehicle/manual_profile.hpp) · [惯性云台样例](../../samples/robotics/inertial_gimbal/src/main.cpp)

[全部接口参考](README.md) · [文档同步清单](../maintenance.md)
