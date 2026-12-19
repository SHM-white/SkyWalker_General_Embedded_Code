# 双 Yaw 分配、大 Yaw 航向跟随与独立速度环：接口与调用参考

> **定位**：云台侧 `DualYawMotionAllocator` 将头部世界速率拆分为小 Yaw 关节轨迹与大 Yaw 世界速率意图；底盘侧 `BigYawWorldHeadingFollower` 与 `BigYawExecutor` 完成世界航向闭环与独立速度内环执行。  
> **头文件 / 命名空间**：`include/robotics/gimbal/dual_yaw_motion_allocator.hpp`、`include/robotics/execution/{big_yaw_executor,big_yaw_heading_follower}.hpp`（`skywalker::robotics`）。  
> **Kconfig / 线程边界**：`CONFIG_SKYWALKER_ROBOTICS_INERTIAL_GIMBAL=y`（云台分配器）、`CONFIG_SKYWALKER_ROBOTICS_BIG_YAW=y`（底盘大 Yaw，依赖 `SKYWALKER_MOTOR_DM`）；各对象由单一执行线程拥有，`now_us` 单调递增；不依赖绝对机械零点，也不依赖四轮恢复授权，由应用在周期末提交物理 CAN。  
> **核心单位与约定**：遵循运动学恒等式 $\omega_{\text{head}} = \omega_{\text{big}} + d_s \dot{q}_{\text{small}}$（逆时针为正，rad、rad/s、rad/s²）；编码器方向 `joint_direction` / `direction`（±1）在各自层级**仅应用一次**；线协议传输世界角速度，不乘物理关节方向。

## 跨板双 Yaw 协作管线

```mermaid
flowchart LR
    subgraph Gimbal["云台板 (1 kHz)"]
        Est["CarrierAccelerationEstimator<br/>(载体陀螺微分)"] --> Alloc["DualYawMotionAllocator::update()"]
        HeadCmd["头部世界速率 / 视觉目标"] --> Alloc
        Alloc -->|"joint_position / joint_rate / outward_budget"| SmallYaw["小 Yaw (GimbalExecutor / HeadImuVision)"]
        Alloc -->|"big.rate_rad_s (世界速率)"| Link["InterBoard v4<br/>BigYawRequest (FollowCenter) + GimbalImuYaw"]
    end
    subgraph Chassis["底盘板 (500 Hz)"]
        Link --> Follow["BigYawWorldHeadingFollower::step()<br/>(世界航向 P + 速率 PI + 车体陀螺前馈)"]
        BodyGyro["底盘 BMI088 wz"] --> Follow
        Follow -->|"physical joint_rate_rad_s"| Exec["BigYawExecutor::update()<br/>(原生速度模式或 VelocityMotor 内环)"]
        Exec --> Commit["应用调用 big_bus.commit() (CAN3)"]
    end
```

- **输入 / 依赖**：[云台执行器](gimbal.md)、[VelocityMotor 硬件闭环](motor-control.md)、[双主控板间通信](interboard.md)
- **消费者**：[双主控应用](application.md)

## 接口契约

### 1. `DualYawMotionAllocator` 与 `CarrierAccelerationEstimator`

```cpp
explicit DualYawMotionAllocator(const DualYawAllocatorConfig &config);
int DualYawMotionAllocator::validate() const;
void DualYawMotionAllocator::reset();
DualYawAllocatorOutput DualYawMotionAllocator::update(const DualYawAllocatorInputs &inputs, core::TimeUs now_us);
const DualYawAllocatorConfig &DualYawMotionAllocator::config() const;

void CarrierAccelerationEstimator::reset();
void CarrierAccelerationEstimator::update(float rate_rad_s, const core::Stamp &stamp, float filter_tau_s, float limit_rad_s2);
bool CarrierAccelerationEstimator::valid() const;
float CarrierAccelerationEstimator::value_rad_s2() const;
```

头文件：[dual_yaw_motion_allocator.hpp](../../include/robotics/gimbal/dual_yaw_motion_allocator.hpp)。云台主线程每周期调用一次 `update()`：

| 核心机制 | 参数与输出字段 |
| --- | --- |
| 主动快慢分离 | 对有界头部意图做一阶低通（`slow_tau_s` / `vision_slow_tau_s`）分配给大 Yaw；高频与瞬态由小 Yaw 承担。被动载体跟转保护绝不回流为新的大 Yaw 主动意图。 |
| 分段非线性回中 | 中心死区 `center_deadband_rad`（视觉可独立设置 `vision_center_deadband_rad`，负值继承默认）；低于 `center_high_threshold_rad` 用 `center_kp_rad_s_per_rad`，超过拐点改用 `center_high_kp_rad_s_per_rad`，上限 `center_rate_max_rad_s`。 |
| 外向制动包络与滞回 | 基于 `brake_delay_s`、`brake_outward_acceleration_rad_s2`、`brake_deceleration_rad_s2` 计算 `outward_budget_{pos,neg}_rad_s` 与 `brake_margin_{pos,neg}_rad`；越界退出滞回由 `brake_release_scale`（哨兵 `0.8`）与最小重播种间隔 `reseed_interval_us` 抑制端点抖动；触发重播种时置 `joint_reseed_requested=true`。 |
| 静止锁存与超前保护 | `still_hold_joint_relative=true`（哨兵启用）时静止锁存仅保持小 Yaw 相对关节角，把世界角保持交给大 Yaw，避免双世界积分器振荡；`head_angle_lead_max_rad` 限制计划角领先实测角幅度。 |
| 载体加速度估计 | `CarrierAccelerationEstimator` 仅在收到新 `stamp`（间隔 ≤ 50 ms）时微分滤波并钳幅；重复读同帧保留原值，断流/倒退时 `valid()` 变 `false` 独立关闭加速度前馈。 |

**输出要点（`DualYawAllocatorOutput`）：** `enabled`、`head` / `big`（`BoundedRatePlan`）、已按 `joint_direction` 换算一次的 `joint_position_rad` / `joint_rate_rad_s` / `joint_acceleration_rad_s2`、`joint_rate_valid`（含退化路径）、`joint_reseed_requested`、`head_reference_valid` / `head_angle_rad` / `head_reference_rate_rad_s`（排除被动载体运动，供视觉姿态外环使用）、饱和与限制诊断标志（`big_saturated` / `travel_limited` / `tracking_limited`）。

### 2. `BigYawWorldHeadingFollower`（底盘侧世界航向闭环）

```cpp
BigYawWorldHeadingFollower();
explicit BigYawWorldHeadingFollower(const Config &config);
int BigYawWorldHeadingFollower::validate() const;
void BigYawWorldHeadingFollower::reset();
int BigYawWorldHeadingFollower::step(const BigYawWorldHeadingInputs &inputs, float &joint_rate_rad_s);
bool BigYawWorldHeadingFollower::initialized() const;
float BigYawWorldHeadingFollower::targetHeadingRad() const;
float BigYawWorldHeadingFollower::headingErrorRad() const;
float BigYawWorldHeadingFollower::worldRateRadS() const;
float BigYawWorldHeadingFollower::rateIntegralRadS() const;
const BigYawWorldHeadingFollower::Diagnostics &BigYawWorldHeadingFollower::diagnostics() const;
```

头文件：[big_yaw_heading_follower.hpp](../../include/robotics/execution/big_yaw_heading_follower.hpp)。运行在底盘板 500 Hz 主循环，将云台发来的 `FollowCenter` **世界偏航角速度**意图转换为大 Yaw 物理**关节角速度**（rad/s）：

| 机制 / 参数 | 默认值与行为 |
| --- | --- |
| 输入（`BigYawWorldHeadingInputs`） | 云台航向帧 `head`（`0x0404` `GimbalImuYaw`）、本机接收时刻 `now_ms`、底盘 BMI088 `body_rate_rad_s`、目标 `desired_world_rate_rad_s` 与实测步长 `dt_s`。 |
| 航向 P + 速率 PI | `heading_kp=2.0`（上限 `heading_rate_max_rad_s=1.5`、`heading_error_max_rad=π/2`），`rate_kp=0.25`、`rate_ki=0.5`（积分限幅 `1.5`、`output_max_rad_s=10.0`），叠加 `-body_rate_rad_s` 车体前馈。 |
| 零速释放驻留与静止死区 | `stop_capture_dwell_s`（默认 0）要求连续落入 `±release_epsilon_rad_s` 超过驻留时间才触发停止航向捕获，防止连续轨迹过零误丢目标；`hold_deadband_rad` 在静止保持时屏蔽亚度级陀螺噪声并清零速率积分。 |
| 诊断与复位 | 会话变化、离开 `FollowCenter` 或必需样本丢失时调用 `reset()`；`diagnostics()` 跨复位保留 `capture_count`、`clamp_count`、`capture_ms` 与 `capture_reason`（1=初始化/会话捕获，2=请求归零捕获）。 |

**返回 / 输出：** 成功返回 `0` 并写入物理关节速率 `joint_rate_rad_s`；样本超龄（`max_sample_age_s=0.05`）、`dt_s` 非法（`max_dt_s=0.02`）或参数非法时返回负 errno 并将输出清零。

### 3. `BigYawExecutor`（底盘侧独立速度执行器）

```cpp
BigYawExecutor(motor::Motor &drive, const control::VelocityMotor::Config &motor_config, const Config &config);
[[nodiscard]] int BigYawExecutor::begin();
RunStatus BigYawExecutor::update(const BigYawExecutionInputs &inputs, core::TimeUs now_us);
RunStatus BigYawExecutor::suspend(core::TimeUs now_us, WaitReason reason, int error = 0, bool blocked = false);
BigYawFeedback BigYawExecutor::feedback() const;
const RunStatus &BigYawExecutor::status() const;
bool BigYawExecutor::nativeVelocityStaged() const;
float BigYawExecutor::stagedJointRateRadS() const;
```

头文件：[big_yaw_executor.hpp](../../include/robotics/execution/big_yaw_executor.hpp)。消费板间 `BigYawRequest`（校验 `local_boot_id`、`peer_boot_id`、`peer_online`、`transport_ready` 与急停），仅暂存目标不提交 CAN。

| 配置字段（`BigYawExecutor::Config`） | 含义与边界 |
| --- | --- |
| `command_timeout_ms` / `source_timeout_us` / `max_cycle_us` | 默认 `100 ms` / `100000 µs` / `20000 µs`。 |
| `native_velocity_mode_confirmed` | 仅当 J4310 硬件已独立确认处于原生速度模式（`CTRL_MODE=3`）时置 `true`；由 `native_velocity_acceleration_rad_s2`（默认 `4.0`，哨兵标定 `45.0 rad/s²`）限制电机轴速度斜率。 |
| `heading_lock_enabled` / `mit_mode_confirmed` / `heading_reference_confirmed` | 启动期固定，不做世界/相对反馈自动静默切换。 |
| `rate_abs_max_rad_s` / `motor_to_joint_ratio` / `direction` | 关节速率限幅、传动比与唯一一次方向映射；`stagedJointRateRadS()` 反算最近一次成功暂存的物理关节速度。 |

### 4. `YawCenteringController`（已作废）

`include/robotics/gimbal/yaw_centering.hpp` 中的 `YawCenteringController` 仅保留给历史样例与契约测试。正式云台回中完全由 `DualYawMotionAllocator` 的 `center_*` 分段参数完成，禁止在新代码中新增引用。

## 调用示例

### 云台分配下发与底盘航向跟随执行

```cpp
// 云台侧（GimbalApp）：生成小 Yaw 轨迹与大 Yaw 世界速率请求
const auto alloc = dual_yaw.update(alloc_inputs, tick.now_us);
big_req.mode = alloc.enabled ? BigYawMode::FollowCenter : BigYawMode::Disabled;
big_req.target_rate_rad_s = alloc.enabled ? alloc.big.rate_rad_s : 0.0f;
endpoint.submitBigYaw(big_req);

// 底盘侧（ChassisApp）：世界速率 → 物理关节速率 → 速度执行器 → 提交 CAN3
float joint_rate_rad_s = 0.0f;
if (heading_follower.step(heading_inputs, joint_rate_rad_s) == 0) {
    big_inputs.request.target_rate_rad_s = joint_rate_rad_s;
    (void)big_yaw_axis.update(big_inputs, tick.now_us);
} else {
    heading_follower.reset();
    (void)big_yaw_axis.suspend(tick.now_us, WaitReason::Reference, -ESTALE);
}
(void)big_bus.commit();
```

## 使用边界

- `DualYawAllocatorConfig::joint_center_rad` 是实测机械工作中心，不是编码器零点；修改小 Yaw 软限位端点时必须同步复核中心值。
- 哨兵默认调参位于 `manual_profile.hpp` 的 `dualYawAllocatorConfig()`（`head_rate_max=8.0`、`big_intent_max=4.5`、`slow_tau_s=0.08`、`vision_slow_tau_s=0.18`、`vision_center_deadband_rad=0.10`、`still_hold_joint_relative=true`、`brake_release_scale=0.8`）。
- `BigYawExecutor::nativeVelocityStaged()` 仅表明已向驱动对象暂存速度指令，不代表 CAN 帧已被电机确认执行，诊断须同时结合 `feedback()` 与 `big_bus.commit()`。

## 正文与源码

- [执行器架构](../modules/robotics/executors.md) · [双主控架构](../applications/dual-controller.md) · [板间 v4 协议](../protocols/interboard-v4.md)
- [dual_yaw_motion_allocator.hpp](../../include/robotics/gimbal/dual_yaw_motion_allocator.hpp) · [dual_yaw_motion_allocator.cpp](../../lib/robotics/dual_yaw_motion_allocator.cpp)
- [big_yaw_heading_follower.hpp](../../include/robotics/execution/big_yaw_heading_follower.hpp) · [big_yaw_heading_follower.cpp](../../lib/robotics/big_yaw_heading_follower.cpp)
- [big_yaw_executor.hpp](../../include/robotics/execution/big_yaw_executor.hpp) · [big_yaw_executor.cpp](../../lib/robotics/big_yaw_executor.cpp)
- [yaw_centering.hpp](../../include/robotics/gimbal/yaw_centering.hpp)（历史兼容）

[全部接口参考](README.md) · [文档同步清单](../maintenance.md)
