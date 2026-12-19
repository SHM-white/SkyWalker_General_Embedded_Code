# 机构执行器、惯性适配与双 Yaw 分配

公共执行器位于 `include/robotics/` 与 `lib/robotics/`，负责消费带原始时间戳的命令、许可与本地反馈，并向 `Motor` 暂存本周期目标。**执行器不创建也不 `commit()` 物理 CAN 总线**；[云台应用](../../../applications/sentry_gimbal/README.md)、[底盘应用](../../../applications/sentry_chassis/README.md)与 [21 个独立上车工程](../../../samples/bringup/README.md)各自在 `main.cpp` 中持有 `Motor`、`Group`、`CanBus`，在所有执行器 `update()` 完成后统一对每条物理 CAN `commit()` 一次。

> **线程所有权**：每个执行器的 `begin()`、`update()`、`suspend()` 与 `status()` 引用访问均由单一执行线程拥有；跨线程只通过 `SnapshotCache` 或 `InterBoardEndpoint` 传递值副本，读者不刷新原始时间戳。`SnapshotCache` 首次发布前返回 `-EAGAIN`，ISR 调用返回 `-EWOULDBLOCK`。

## 1. 正式云台的周期执行组合

```mermaid
flowchart LR
    CM["CommandManager 快照<br/>(手动 / 巡航 / 视觉)"] --> ALLOC["DualYawMotionAllocator::update()<br/>行程/制动包络 · 载体加速度补偿"]
    BMI["板载 BMI088<br/>(载体航向与角速度)"] --> ALLOC
    BMI --> IB404["0x0404 载体航向 → 底盘"]
    HIMU["CAN3 外置头部 IMU"] --> HEAD["HeadImuVisionController /<br/>InertialGimbalAdapter"]

    ALLOC -->|"小 Yaw 关节轨迹 / 头部参考"| HEAD
    ALLOC -->|"大 Yaw 世界角速度"| IB402["0x0402 大 Yaw 请求 → 底盘"]
    HEAD --> GEXEC["GimbalExecutor::update()<br/>小 Yaw (CAN1) + Pitch (CAN2)"]
    CM --> SEXEC["ShooterExecutor::update()<br/>摩擦轮 + 拨盘 (CAN1)"]
    GEXEC --> COMMIT["应用主线程每周期<br/>CAN1 & CAN2 各 commit 一次"]
    SEXEC --> COMMIT
```

## 2. 公共输入与观测状态

| 字段 | 含义与边界 |
| --- | --- |
| `command.stamp` | 命令生产时间（ms 与 `sequence`） |
| `source_stamp` | 遥控 / 视觉 / 导航原始生产时间（`core::Stamp`，µs） |
| `permission` | 实际输出许可及原始时间；`require_permission` 决定是否强制要求 |
| `transport_ready` | 本地拓扑与 I/O 配置是否就绪；不等于所有电机反馈都在线 |
| `emergency_stop` / `clear_estop` | 输入级撤权与清除请求；不替代物理动力切断 |
| `RunStatus.requested` | 当前输入运行意图 |
| `member_count / active_count / waiting_count` | 成员诊断统计，不构成全体就绪门禁 |
| `RunStatus.stamp` | 执行线程的状态生产时间与序号；通信层不得重新盖戳 |
| `ready / state / reason / error` | 当前诊断观测，不能据此停止上层目标生产 |

只有用户主动停止、输入过期、权限撤销、急停或初始化配置错误才撤销业务输出；电机协议恢复与单次 CAN TX 错误均保留运行意图。`begin()` 返回 0 表示配置有效，不要求此时已有电机反馈。

## 3. 双轴 `GimbalExecutor`

头文件：[gimbal_executor.hpp](../../../include/robotics/gimbal/gimbal_executor.hpp)。构造注入 yaw/pitch 两台 `Motor`、批量 `Group`、两套 `PositionMotor`/`GimbalAxis` 配置与执行器配置。

| API | 契约 |
| --- | --- |
| `int begin()` | 在应用 `attach`/`start` 后配置两轴，不 `enable`、不 `commit`；配置错误返回负 `errno` |
| `RunStatus update(const GimbalExecutionInputs &, core::TimeUs now_us)` | 校验输入年龄、许可与周期，持续更新两轴机械目标；`now_us` 为本地单调微秒 |
| `RunStatus suspend(now_us, reason, error=0, blocked=false)` | 显式撤销业务输入；不用于单轴掉线后的周期恢复 |
| `yawTargetRad()` / `pitchTargetRad()` | 执行线程内读取机械目标（rad） |
| `const RunStatus &status()` | 仅执行线程读取内部引用；对外发布值副本 |

- `yaw_output_valid`、`pitch_output_valid` 表达数学输入是否足够；正式云台按本周期命令来源在分配器关节轨迹、手动编码器目标和头部惯性直控之间切换。
- 有限位轴必须使用真实标定范围与可信参考；Rate 目标时间轴不因单轴离线重置，`PositionMotor` 在本轴恢复后自动重建控制历史。

## 4. 惯性适配 `InertialGimbalAdapter`

头文件：[inertial_gimbal.hpp](../../../include/robotics/gimbal/inertial_gimbal.hpp)。`update()` 接收头部 IMU 快照、yaw/pitch `MotorSnapshot`、惯性 `GimbalCommand`、原始 `source_stamp` 与 `prerequisites_ready`，输出给 `GimbalExecutor` 的关节 Rate 命令与有效位。

- 适配器只做坐标变换与目标计算，不持有电机或总线。
- 库默认超时：头部 IMU 20 ms、机械测量 50 ms、来源/命令 100 ms、周期上限 20 ms。
- IMU `frame_id / epoch` 是真实坐标身份；视觉目标必须与头部参考匹配，禁止把世界角直接送入机械编码器位置。电机恢复不重定义世界业务目标。

## 5. 双 Yaw 分配与 `BigYawExecutor`

头文件：[dual_yaw_motion_allocator.hpp](../../../include/robotics/gimbal/dual_yaw_motion_allocator.hpp)、[big_yaw_executor.hpp](../../../include/robotics/execution/big_yaw_executor.hpp)。

- **`DualYawMotionAllocator::update()`**：将头部世界速率意图拆分为小 Yaw 关节轨迹（`joint_rate_rad_s` / `joint_position_rad`，已按 `joint_direction` 一次性换算到编码器坐标）与大 Yaw 世界角速度 `big.rate_rad_s`（经 `0x0402` 发往底盘）。行程/制动包络、手动居中项、视觉误差、载体加速度窗与静止锁存均在分配器内部完成（正式参数见 `dualYawAllocatorConfig()`）。
  > 旧版 `YawCenteringController`（`yaw_centering.hpp`）已废弃，仅保留给历史样例与合约测试，勿新增调用。
- **`BigYawExecutor`**：注入独立 `Motor`、`VelocityMotor::Config` 与自身配置，默认控制连续旋转速度，不需要绝对机械零点，也不依赖四舵轮状态。可选 `heading_lock` 后端仅在 MIT 模式与参考均已确认时启用，不自动回退。
- `BigYawFeedback` 保留真实状态生产年龄与实测速度有效位，无有效测量时绝不把目标速度伪装成反馈。

## 6. 底盘 `ChassisExecutor` 与 `SwerveHardware`

头文件：[chassis_executor.hpp](../../../include/robotics/chassis/chassis_executor.hpp)、[swerve_hardware.hpp](../../../include/robotics/chassis/swerve_hardware.hpp)。

- `SwerveHardware` 的电机顺序固定为：**舵向 FL/FR/RL/RR（CAN1），轮驱 FL/FR/RL/RR（CAN2）**。`read()` 逐轴填有效位与执行代次，`stage()` 逐轴暂存或作废输出，`suspend()` 显式批量停机；不调用 `commit()`。
- **独立模块解耦**：舵向需绝对角与速度，轮驱只需速度。`SwerveModule` 实现最短转向、翻转迟滞（1.658 / 1.483 rad）、转向斜坡与 Hold/Coast；**无四轮全体对齐互锁**，仅按最终优化角的 $\cos^3$ 逐轮缩速（`cosine_compensation = true`）。
- **功率边界**：功率模式需要新鲜预算与实测功率（`IPowerMeasurementSource::sample()` 原始时间戳不可刷新）。当前正式底盘 `power_control_calibrated = false`、`require_power_budget = false`，按中央标定上限运行手动机械链（舵向 2.0 A、轮驱 20.0 A）。

## 7. 发射 `ShooterExecutor`

头文件：[shooter_executor.hpp](../../../include/robotics/shooter/shooter_executor.hpp)。注入左/右摩擦轮与拨盘三台电机（共享云台 CAN1），输出 `friction` / `feed` 状态、`friction_ready`、`dial_busy`、`jammed`、`last_event_id`、`shots`、`dial_target_rad` 与 `reserved_heat`。

- 单发通过 `fire_event_id` 与原始事件时间去重；忙碌、失效或恢复期间的旧事件直接丢弃，恢复后不重放。
- `shots` 仅为软件执行统计，不等同于裁判实测弹数；电机自动清错不能代替解除机械卡弹。
- 当前正式云台已装配 `ShooterExecutor`，但 `require_heat = false`、`require_permission = false`，热量、发射许可与拨盘归位输入尚未接通；有载发射仍待现场确认。

相关文档：[模块联动与控制逻辑](../../applications/module-integration.md) · [双主控 main() 与控制循环](../../applications/main-loop-flow.md) · [电机工作链路](../../guides/motor-workflow.md)
