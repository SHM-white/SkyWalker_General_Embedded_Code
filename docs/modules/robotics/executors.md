# 机构执行器、惯性适配与双 Yaw 分配

> **定位**：消费仲裁后的命令、许可与本地传感器反馈，执行双 Yaw 分配、头部惯性外环、四舵轮逆解与发射控制，并向 `Motor` 暂存本周期电流/力矩或原生速度命令。  
> **权威源码**：[GimbalExecutor](../../../include/robotics/gimbal/gimbal_executor.hpp) · [GimbalAxis](../../../include/robotics/gimbal/gimbal_axis.hpp) · [DualYawMotionAllocator](../../../include/robotics/gimbal/dual_yaw_motion_allocator.hpp) · [HeadImuVisionController](../../../include/robotics/gimbal/head_imu_vision_controller.hpp) · [InertialGimbalAdapter](../../../include/robotics/gimbal/inertial_gimbal.hpp) · [BigYawExecutor](../../../include/robotics/execution/big_yaw_executor.hpp) · [BigYawWorldHeadingFollower](../../../include/robotics/execution/big_yaw_heading_follower.hpp) · [ChassisExecutor](../../../include/robotics/chassis/chassis_executor.hpp) · [SwerveModule](../../../include/robotics/swerve/swerve_module.hpp) · [ShooterExecutor](../../../include/robotics/shooter/shooter_executor.hpp)  
> **线程 / 周期 / 单位**：每个执行器的 `begin()` / `update()` / `suspend()` / `status()` 引用访问由本板单一执行线程拥有（云台 **1 ms**，底盘 **2 ms**）；跨线程仅通过 `SnapshotCache` 或 `InterBoardEndpoint` 传递值副本。  
> **核心不变量**：执行器**绝不创建、启动或 `commit()` 物理 CAN 总线**；应用在所有执行器 `update()` 结束后对每条物理 `CanBus` 集中 `commit()` 一次；`begin() == 0` 仅表示配置有效，不要求此时电机已上线。

## 1. 正式云台的周期执行组合

```mermaid
flowchart LR
    CM["CommandManager 快照<br/>(手动 / 巡航 / 视觉)"] --> ALLOC["DualYawMotionAllocator::update()<br/>w_head = w_big + dir * qdot_small<br/>行程/制动包络 · 载体加速度补偿"]
    BMI["板载 BMI088<br/>(大 Yaw 载体航向与角速度)"] --> ALLOC
    BMI -->|"2 ms 发布"| IB404["0x0404 GimbalImuYaw -> 底盘"]
    HIMU["CAN3 外置头部 IMU<br/>(世界姿态 + 头部陀螺)"] --> HEAD["HeadImuVisionController<br/>(直控外部陀螺速度环)<br/>/ InertialGimbalAdapter"]

    ALLOC -->|"outward_budget & head_reference"| HEAD
    ALLOC -->|"降级编码器关节速率"| GEXEC["GimbalExecutor::update()<br/>小 Yaw (CAN1) + Pitch (CAN2)"]
    ALLOC -->|"big.rate_rad_s (2 ms)"| IB402["0x0402 BigYawRequest -> 底盘"]
    HEAD -->|"ExternalVelocityInput"| GEXEC
    CM -->|"ShooterCommand"| SEXEC["ShooterExecutor::update()<br/>摩擦轮 + 速度环拨盘 (CAN1)"]
    GEXEC --> COMMIT["GimbalApp 每 1 ms 集中提交<br/>CAN1 & CAN2 各 commit() 一次"]
    SEXEC --> COMMIT
```

## 2. 公共执行输入、诊断状态与 `SnapshotCache`

| 字段 / 类型 | 含义与不变量 |
| --- | --- |
| `command.stamp` / `source_stamp` | 分别为命令生产戳（ms）与原始来源戳（`core::Stamp`，µs）；读快照与重发均不刷新 |
| `permission` / `require_permission` | 裁判输出许可及原始戳；`require_permission = true` 时过期或拒绝才撤权 |
| `transport_ready` | 本地拓扑与初始化配置就绪标志；不等同于所有电机反馈在线 |
| `emergency_stop` / `clear_estop` | 输入级撤权与清错（如清除发射卡弹锁存）；不替代硬件急停断电 |
| `RunStatus` (`state / reason / error / ready / requested`) | 执行线程每拍更新并填写 `stamp`（生产时间与序号）；通信层转发前核对 `status_timeout_ms`（100 ms），绝不代为盖戳 |
| `member_count / active_count / waiting_count` | 成员在线诊断计数，不作为全体就绪门禁 |
| `SnapshotCache<T>` | 自旋锁值拷贝非消费缓存；首次 `publish()` 前 `snapshot()` 返回 `-EAGAIN`，ISR 调用返回 `-EWOULDBLOCK` |

## 3. 双轴 `GimbalExecutor` 与 `GimbalAxis`

`GimbalExecutor` 注入小 Yaw 与 Pitch 两台 `Motor`、共享 `Group` 及两套 `PositionMotor` / `GimbalAxis` 配置（默认超时：`command = 100 ms`、`source = 100 ms`、`permission = 300 ms`、`max_cycle_us = 20 ms`）。

| 接口 | 契约 |
| --- | --- |
| `int begin()` | 在 `CanBus::attach()` / `start()` 之后调用，配置两轴控制器，不使能电机、不提交总线 |
| `RunStatus update(inputs, now_us)` | 校验输入年龄、许可与周期，按优先级选择控制路径并暂存两轴目标 |
| `RunStatus suspend(now_us, reason, error, blocked)` | 显式撤销业务输入；仅用于停机/急停/配置错，不用于单轴掉线恢复 |
| `reseedYawTarget()` / `reseedPitchTarget()` | 丢弃累计超前量，用当前实测关节角重新播种保持目标（不改编码器零点） |

`GimbalAxis` 支持三条互补更新路径：
1. **外置头部陀螺直控（`updateExternalVelocity`）**：正式云台在头部 IMU 就绪时（无论视觉追踪还是手动/巡航）均经 `HeadImuVisionController` 走此路径，由 `PositionMotor::updateExternalVelocity()` 直接执行头部陀螺速度内环与软限位保护。
2. **分配器轨迹路径（`updateTrajectory`）**：消费 `DualYawMotionAllocator` 产出的可行关节 `(position, rate, acceleration)`，无积分债务。
3. **编码器 Rate / Hold 降级路径（`update`）**：当头部 IMU 不可用时，保留关节机械软限位与可选超前角保护（`max_lead_rad`），由编码器串级位置/速度环独立保底；Rate 时间轴不因单轴掉线重置。

## 4. 头部惯性控制：`HeadImuVisionController` 与 `InertialGimbalAdapter`

- **`HeadImuVisionController`**（正式云台主力）：消费头部 IMU 世界欧拉角与欧拉角速度、外推后的视觉/手动目标、小 Yaw/Pitch 关节实测角以及分配器的 `outward_budget_pos/neg_rad_s`，执行带死区（默认 `0.0015 rad`）与速率前馈的世界姿态外环，同时叠加小 Yaw / Pitch 关节软限位平方根制动曲线（默认制动减速度 Yaw `12 rad/s²`、Pitch `20 rad/s²`），输出按电机正方向换算好的 `ExternalVelocityInput`。
- **`InertialGimbalAdapter`**（通用惯性适配层）：将头部世界姿态目标转为 `GimbalExecutor` 消费的关节 Rate 命令，库默认超时为头部 IMU `20 ms`、机械反馈 `50 ms`、来源/命令 `100 ms`、周期上限 `20 ms`。IMU `frame_id / epoch` 是真实坐标身份，禁止把世界角直接送入机械编码器位置。

## 5. 双 Yaw 分配与 `BigYawExecutor`

### 5.1 云台侧 `DualYawMotionAllocator`
依据运动学分解 `w_head = w_big + d_s * qdot_small`（`joint_direction` 仅在分配器内施加一次），将活跃头部世界速度意图经一阶低通（手动 `slow_tau_s = 0.1 s`、视觉 `vision_slow_tau_s = 0.24 s`）与小 Yaw 回中项（支持分段斜率 `center_high_threshold_rad` / `center_high_kp_rad_s_per_rad`）分配给大 Yaw；同时基于实测载体角速度与加速度估算小 Yaw 外向制动包络（`brake_delay_s = 0.02 s`、`brake_deceleration_rad_s2 = 10 rad/s²`）和静止锁存（`still_hold_joint_relative`），防止被动跟转反过来激起大 Yaw 震荡。

> 旧版 `YawCenteringController`（`yaw_centering.hpp`）已废弃，仅保留给历史样例与合约测试，勿新增调用。

### 5.2 底盘侧 `BigYawWorldHeadingFollower` 与 `BigYawExecutor`
- **`BigYawWorldHeadingFollower`**：在底盘板运行，消费云台发来的 `0x0404` 载体航向（年龄上限 `50 ms`）、底盘 BMI088 陀螺前馈与 `0x0402` 世界角速度意图，经世界航向 P 环 + 速率 PI 环输出物理关节角速度（带 `stop_capture_dwell_s` 与 `hold_deadband_rad` 防止反向过零误锁存或抖动）。航向或陀螺暂不可用时，`ChassisApp` 保持 `FollowCenter` 使能并下发零速等待重捕。
- **`BigYawExecutor`**：绑定底盘 CAN3 独立大 Yaw 电机，默认无需机械绝对零点、完全不依赖四舵轮状态。支持三种**启动期固定、禁止运行期自动回退**的后端：
  1. `native_velocity_mode_confirmed = true`：直接驱动 J4310 硬件原生速度模式（`CTRL_MODE = 3`），带电机轴加速度斜坡（默认 `4.0 rad/s²`，哨兵配置 `45.0 rad/s²`）；
  2. `heading_lock_enabled = true`（需同时确认 `mit_mode_confirmed` 与 `heading_reference_confirmed`）：经 `ImuHeadingLock` 走 MIT 力矩航向锁；
  3. 默认纯 `VelocityMotor` 速度环。

## 6. 底盘 `ChassisExecutor`、`SwerveHardware` 与 `SwerveModule`

`SwerveHardware` 固定 8 台电机顺序：**舵向 FL / FR / RL / RR（CAN1，GM6020）+ 轮驱 FL / FR / RL / RR（CAN2，M3508）**。`SwerveKinematics` 将 `(vx, vy, wz)` 解算为四轮目标角与线速度（带 `stationary_epsilon_m_s = 0.01` / `resume_velocity_m_s = 0.02` 静止迟滞与等比限速归一化），再由四个独立的 `SwerveModule` 分别完成最优转向与驱轮控制：

```mermaid
flowchart TD
    In["SwerveModule::prepare(target, feedback, dt)<br/>校验有限性与轮速上限"] --> Stat{"wheel_velocity == 0?"}
    Stat -->|"是 && IdleBehavior::Coast"| Coast["coasting = true<br/>清空舵向/驱轮历史，停止暂存电流"]
    Stat -->|"否 (或 Hold)"| FlipGate{"steer_valid && 非静止?"}

    FlipGate -->|"是"| ShortErr["计算最短角误差 err = wrap(target_angle - steer_abs)"]
    FlipGate -->|"否"| KeepFlip["保持上次 flipped_ 状态<br/>(未知角度绝不参与翻转判断)"]

    ShortErr --> Hyst{"当前 flipped_ 状态?"}
    Hyst -->|"false (未翻转)"| Enter{"|err| > 1.658 rad (95°)?"}
    Enter -->|"是"| SetTrue["flipped_ = true"]
    Enter -->|"否"| KeepFlip
    Hyst -->|"true (已翻转)"| Exit{"|err| < 1.483 rad (85°)?"}
    Exit -->|"是"| SetFalse["flipped_ = false"]
    Exit -->|"否"| KeepFlip

    SetTrue --> Opt["优化角 = wrap(target_angle + (flipped ? π : 0))<br/>优化轮速 = flipped ? -v_wheel : v_wheel"]
    SetFalse --> Opt
    KeepFlip --> Opt

    Opt --> SteerLoop["steer(): 局部连续展开角 + 代次检查<br/>• 首次/代次变化: 重置位置串级 PID，首拍零输出<br/>• 正常拍: 目标经 steer_target_rate_rad_s 斜坡限速<br/>  -> control_motor_position_step() 算舵向 effort"]
    SteerLoop --> SteerOk{"steer_output_valid?"}
    SteerOk -->|"否"| NoDrive["finishDrive(): 本轮驱轮不暂存输出<br/>(仅隔离本轮，不锁其他三轮)"]
    SteerOk -->|"是"| CosCalc["计算余弦缩速因子<br/>c = max(cos(alignment_error), 0)<br/>cosine_scale = cosine_comp ? (c > 1e-6 ? c^3 : 0) : 1"]
    CosCalc --> DriveLoop["finishDrive() -> drive(): 独立检查 drive_valid 与代次<br/>• 标称轮速先斜坡，再经 cosine_scale 缩速入速度环<br/>• control_motor_velocity_step_scaled() 算驱轮 effort"]
    Coast --> Done["输出本模块 ModuleOutput"]
    NoDrive --> Done
    DriveLoop --> Done
```

- **独立模块解耦与无全车互锁**：`SwerveChassis` 无四轮对齐死锁；单轮舵向失联仅停该轮驱动，其余三轮正常工作。
- **功率控制边界**：`ChassisExecutor` 支持绑定真实功率测量源（`IPowerMeasurementSource`，保留原始采集戳）与裁判功率上限。当前正式底盘 `sentry_chassis` 配置为 `power_model_calibrated = false`、`require_power_budget = false`，按 `kSentryCalibration` 硬件电流上限运行（舵向 GM6020 `3.0 A`，轮驱 M3508 `20.0 A`）。

## 7. 发射机构 `ShooterExecutor`

`ShooterExecutor` 注入左/右摩擦轮（M3508 ID 1/2）与拨盘（M2006 ID 4，36:1，9 齿分度 `2π/9`），三台电机与小 Yaw 共享云台 CAN1，分属 `friction_group_` 与 `dial_group_` 两个批量启停组。

> **关键架构事实**：拨盘**不再使用 `PositionMotor`**，而是采用单一 **`control::VelocityMotor`（`dial_velocity_control_`）** 与三态控制模式 `DialControlMode { Disabled, Coasting, FeedVelocity }`；单发与连发共用同一套速度环，请求消失后撤销电流自然滑停，避免位置环追尾或跨齿过冲。

| 核心配置项 | 库默认值 / 哨兵实车值 | 作用与边界 |
| --- | --- | --- |
| `friction_speed_rad_s` / `friction_tolerance_rad_s` | `40` / `2` rad/s（实车 `500` / `25` rad/s） | 摩擦轮双侧均须进入速度容差内 |
| `friction_dwell_ms` | `200` ms（实车 `150` ms） | 双摩擦轮持续满足容差满该时长才置位 `friction_ready = true` |
| `feed_hold_ms` | `120` ms（实车 `120` ms） | **仅对 `ControlSource::Vision` 生效**：视觉 `fire_requested` 消失后继续维持拨盘速度环 120 ms，桥接稀疏开火电平；手操点击不受影响 |
| `jam_timeout_ms` / `dial_tolerance_rad` | `1500` ms / `0.03` rad | 供弹期间位置增量持续不足 `0.03 rad` 满 1500 ms 判定堵转，锁存 `jammed = true` 与 `RunState::Blocked` |
| 拨盘速度合成 | `min(dial_speed_rad_s, min(fire_rate_hz, max_fire_rate_hz) * dial_step_rad)` | 单发/连发统一按目标射频 × 机械分度换算，受拨盘速度与电机上限双重约束 |
| 前瞻热量预留 | `lookahead = v² / (2a_dec) + v·dt + dial_phase_tolerance_rad` | 按减速刹停距离预留即将越过的分度热量（单周期上限 64 发，超限返 `-ERANGE` 停机）；`shots` 仅为软件预留计数，不等同裁判实测弹数 |

```mermaid
stateDiagram-v2
    [*] --> AllDisabled : begin() 完成 / suspend() / 急停

    AllDisabled --> FrictionSpinup : 有效 ShooterCommand (非 Disabled) && 许可/周期通过
    FrictionSpinup --> AllDisabled : 命令撤销 / 过期 / 摩擦轮 Fault

    state FrictionSpinup {
        [*] --> Ramping : friction_group_.enable() + 双速度环闭环
        Ramping --> FrictionReady : 双侧转速在容差内持续 >= friction_dwell_ms
        FrictionReady --> Ramping : 任一侧转速偏离容差
    }

    FrictionSpinup --> DialCoasting : friction_ready && allow_feed && aiming && heat_good && !jammed && 拨盘参考有效
    DialCoasting --> AllDisabled : 摩擦轮失能 / 拨盘 Fault / 急停

    state "拨盘已使能 (dial_group_.enable())" as DialActive {
        state "DialCoasting · DialControlMode::Coasting<br/>撤销速度环暂存电流，自然滑停待发，dial_busy = false" as DialCoasting
        state "DialFeeding · DialControlMode::FeedVelocity<br/>VelocityMotor 定速供弹 + 前瞻热量预留，dial_busy = true" as DialFeeding

        DialCoasting --> DialFeeding : (fire_request || 视觉 feed_hold_ms 内) && 热量充足
        DialFeeding --> DialCoasting : 驱动请求结束 (手操松开 / 视觉超过 feed_hold_ms) 或 热量耗尽
    }

    DialFeeding --> JamBlocked : 位置进展 < dial_tolerance_rad 持续 >= jam_timeout_ms
    state "JamBlocked · jammed = true<br/>DialControlMode::Disabled · RunState::Blocked (-ETIMEDOUT)" as JamBlocked
    JamBlocked --> AllDisabled : clear_estop && !emergency_stop (人工排除卡弹后清除)
```

- **单发事件去重**：新到达的 `fire_event_id` 若发生在未就绪、离线、参考变更或阻塞期间，会被 `consumeEvent()` 直接记录为拒绝消费，**恢复后绝不补发历史点击**。
- **正式云台当前配置**：`sentry_gimbal` 已启用 `ShooterExecutor`（`allow_feed = cal_.confirmations.shooter_constraints = true`），当前 `require_permission = false`、`require_heat = false`，拨盘热模型与裁判发射许可待有载实机确认后统一接入。

[机器人层总览](robotics.md) · [命令服务](command-service.md) · [持续控制与独立恢复](command-recovery.md) · [电机控制](../control/motor-control.md) · [云台 API](../../api/gimbal.md) · [底盘 API](../../api/chassis.md) · [发射 API](../../api/shooter.md)
