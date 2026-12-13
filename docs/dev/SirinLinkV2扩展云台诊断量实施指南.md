# SirinLink V2 扩展云台诊断量实施指南

## 1. 结论、目标与范围

### 1.1 上位机是否需要修改？

**不需要修改上位机代码。**

经核查上位机源码（`/home/shm-white/skywalker_diag`），SirinLink V2 的变量目录是**完全动态发现**的：

- 连接握手（`SYSTEM HELLO`）成功后，上位机 `sl::Client`（`src/protocol/client.cpp`）自动按每页 16 条（`PageLimit = 16`）分页调用 `SOURCE LIST_V2`，循环翻页直到固件返回 `next == 0xFFFF` 且不再置位 `MORE` 标志。
- 固件侧 `SirinLink::listV2()`（`lib/robotics/sirin_link.cpp`）已经实现了按 `kMaxPayload - kStatusSize`（478 字节）自动分页；`SirinLink::sendDueTelemetry()` 也已经按 `kDataGroupSize = 16` 分组打包多帧 `DATA_V2`。
- 上位机 `CatalogModel::populate()`（`src/model/catalog_model.cpp`）根据拉取到的目录动态生成表格行、配色、默认频率、曲线与数值展示，**没有任何硬编码通道名依赖**（仅示例配置 `configs/example_view.json` 与离线模拟源 `src/transport/mock_transport.cpp` 中写有旧示例名称，不影响实车连接）。

只需遵守以下协议边界，即可仅在电控固件侧自由增删诊断量：

| 约束项 | 协议/实现限制 | 说明 |
| --- | --- | --- |
| 变量总数 | 建议 ≤ 64（硬上限 118 路单批订阅） | 受 `SirinLink::subscribeV2()` 栈上 `Subscription pending[kVariableCount]` 影响（每项 16 B，线程栈 4096 B）；46 路仅占 736 B，余量充足 |
| 合计采样率 | ≤ 8000 标量/秒 | 上位机与固件均校验 `kMaxTotalRateHz = 8000`；目录变量增多不占带宽，只有**被勾选订阅**的变量才消耗带宽 |
| 类型与字节数 | `float32/int32/uint32` → `4`；`bool` → `1` | 上位机 `messages.cpp` 强校验 `valueSize(Type::Bool) == 1`，填 `4` 会导致目录校验失败 |
| `max_hz` | 5 的倍数，范围 `5..1000` | 上位机与固件均要求订阅频率为 5 的倍数且不超过 `max_hz` |
| 目录哈希 | 自动重算 | 增减变量会改变 `catalogHash()`；上位机重连后自动拉取新目录，不会冲突 |

### 1.2 本次目标与范围

- **目标**：在保留原有 16 个诊断量索引与名称完全不变的前提下，为 `sentry_gimbal` 扩展 **30 个高价值诊断量**（总计 **46 个**），覆盖：
  1. 云台 Pitch 角速度与双轴速度环/力矩环内部量（补齐原 VOFA Schema 113 核心闭环量）；
  2. 小 Yaw / Pitch 电机实测转速、电流/力矩与温度；
  3. 双 Yaw 分配器内部量（中心误差、回中速率、低通大 Yaw 速率）及板间大 Yaw 目标/实测速率；
  4. 状态来源、故障码、诊断原因、状态位图、单周期事件位图、头部 IMU 原因码与板间在线状态；
  5. 发射机构（左右摩擦轮、拨盘实测转速）与视觉接管状态。
- **工程化顺手改进**：在 `enum class Variable` 末尾引入 `Count` 哨兵值，使 `SirinLink::kVariableCount` 与 `kCatalog` 的 `static_assert` 不再硬编码最后一个变量名，以后再加诊断量只需改枚举和目录表。
- **范围**：仅修改电控仓库内 4 个文件；**不修改** `/home/shm-white/skywalker_diag` 上位机，不改变现有控制律与 VOFA 通道布局。

### 1.3 关键假设

- 当前仅 `applications/sentry_gimbal/src/main.cpp` 调用了 `diagnostics.publish(...)`；若后续底盘或其他应用也使用 SirinLink，同一目录机制同样适用（未发布的变量默认 `valid = false`，上位机显示“无效”）。
- `CONFIG_SKYWALKER_SIRIN_LINK` 在 `lib/Kconfig` 中已声明 `depends on SKYWALKER_VEHICLE_DIAGNOSTICS`，因此启用 SirinLink 时 `CONFIG_SKYWALKER_VEHICLE_DIAGNOSTICS` 必然启用。

---

## 2. 数据流与架构说明

```mermaid
flowchart LR
    A["sentry_gimbal/src/main.cpp<br/>1 kHz 控制循环<br/>diagnostics.publish(var, val, ts, valid)"] --> B["SirinLink::samples_[Count]<br/>spinlock 覆盖最新快照"]
    C["上位机 skywalker_diag<br/>Client::handshake()"] -->|"LIST_V2 (cursor, limit=16)"| D["SirinLink::listV2()<br/>按 478B 自动分页"]
    D -->|"kCatalog[0..Count-1] + catalogHash"| E["CatalogModel::populate()<br/>动态生成目录与曲线"]
    E -->|"SUBSCRIBE_V2 (勾选通道与频率)"| F["SirinLink::subscriptions_[Count]"]
    B --> G["SirinLink::sendDueTelemetry()<br/>按每帧 16 项分组发送 DATA_V2"]
    F --> G
    G -->|"UART7 DMA 异步发送"| E
```

### 为什么把 `publish` 块移到 `response_state` 计算之后？

目前 `applications/sentry_gimbal/src/main.cpp` 中：

- `diagnostics.publish(...)` 在第 838–861 行；
- `reason`、`yaw_execution`、`pitch_execution`、`response_state`、`cycle_error`、`response_events` 在第 862–966 行计算。

若把 `publish(...)` 块移到第 966 行之后（`diagnostics.gimbalResponse(...)` 之前），就能直接复用同一周期已经算好的 `yaw_execution`、`pitch_execution`、`response_state`、`cycle_error`、`reason` 与单周期事件 `cycle_events`，既不重复计算，也保证 SirinLink 与 VOFA Schema 113 看到的是同一控制周期的完全一致的数据。

> [!WARNING]
> **避坑：`response_events` 在 SirinLink 模式下不会被清零！**
> 在 `lib/robotics/vehicle_diagnostics.cpp` 中，处于 `DiagnosticOutput::SirinLink` 模式时 `gimbalResponse()` 会直接返回 `false`，导致 `if (consumed) { response_events = 0; }` 永不触发。因此 SirinLink 的 `gimbal.events` **必须发布本周期计算出的局部变量 `cycle_events`**，而不能直接发布累加变量 `response_events`，否则任何历史限幅/事件位都会永久锁死为 1。

---

## 3. 文件级修改清单（按先实现顺序）

遵循“先完整实现，最后一次编译检查”的顺序，依次修改以下 4 个文件：

1. [sirin_link_catalog.hpp](file:///home/shm-white/skywalker_ws/skywalker_code/include/robotics/diagnostics/sirin_link_catalog.hpp) — 扩展 `Variable` 枚举并添加 `Count` 哨兵。
2. [sirin_link.hpp](file:///home/shm-white/skywalker_ws/skywalker_code/include/robotics/diagnostics/sirin_link.hpp) — 将 `kVariableCount` 改为 `static_cast<std::size_t>(Variable::Count)`。
3. [sirin_link_catalog.cpp](file:///home/shm-white/skywalker_ws/skywalker_code/lib/robotics/sirin_link_catalog.cpp) — 补全 `kInt32`/`kBool` 常量，按枚举顺序追加 30 条 `CatalogEntry`，更新 `static_assert`。
4. [main.cpp](file:///home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp) — 拆分 `cycle_events`，将 `#if defined(CONFIG_SKYWALKER_SIRIN_LINK)` 发布块移至状态统计之后，补齐全部 46 个变量的 `diagnostics.publish(...)` 调用。

---

## 4. 逐文件实施步骤与代码

### 步骤 1：修改 `include/robotics/diagnostics/sirin_link_catalog.hpp`

将 `enum class Variable : std::uint16_t`（第 8–12 行）替换为以下内容。前 16 项索引 `0..15` 保持原样，新增项从 `16` 开始依次递增，末尾加 `Count`：

```cpp
enum class Variable : std::uint16_t {
    // 0..15: 原有诊断量（保持顺序与索引不变）
    GimbalMode = 0,
    GimbalState,
    GimbalDtUs,
    YawAngle,
    YawTarget,
    YawRate,
    PitchAngle,
    PitchTarget,
    JointAngle,
    JointRate,
    BigYawWorldRate,
    CarrierHeading,
    CarrierRate,
    ImuAccelNorm,
    LinkRxErrors,
    LinkTxDrops,

    // 16..23: 云台 Pitch 角速度与双轴控制环内部量
    PitchRate,
    YawVelReq,
    YawVelRef,
    YawEffort,
    PitchJoint,
    PitchVelReq,
    PitchVelRef,
    PitchEffort,

    // 24..29: 电机硬件实测反馈（转速/电流/力矩/温度）
    MotorYawVel,
    MotorYawCurrent,
    MotorYawTemp,
    MotorPitchVel,
    MotorPitchTorque,
    MotorPitchTemp,

    // 30..34: 双 Yaw 分配器与板间大 Yaw 协同
    BigYawTargetRate,
    BigYawActualRate,
    DualYawCenterErr,
    DualYawCenterRate,
    DualYawSlowRate,

    // 35..41: 状态、故障码、事件位图与外设健康
    GimbalSource,
    GimbalReason,
    GimbalError,
    GimbalFlags,
    GimbalEvents,
    HeadImuReason,
    PeerOnline,

    // 42..45: 发射机构与视觉状态
    ShooterFricLVel,
    ShooterFricRVel,
    ShooterDialVel,
    VisionActive,

    Count,
};
```

---

### 步骤 2：修改 `include/robotics/diagnostics/sirin_link.hpp`

定位第 53–54 行：

```cpp
    static constexpr std::size_t kVariableCount =
        static_cast<std::size_t>(Variable::LinkTxDrops) + 1;
```

替换为：

```cpp
    static constexpr std::size_t kVariableCount =
        static_cast<std::size_t>(Variable::Count);
```

> [!NOTE]
> `samples_[kVariableCount]`、`subscriptions_[kVariableCount]`、`publishBits()`、`subscribeV2()`、`cancelV2()`、`sendDueTelemetry()` 全部通过 `kVariableCount` 自动适配新尺寸，无需修改 `sirin_link.cpp`。

---

### 步骤 3：修改 `lib/robotics/sirin_link_catalog.cpp`

将第 6–27 行的类型常量、`kCatalog[]` 与 `static_assert` 替换为以下完整定义。**每一行必须与 `Variable` 枚举顺序严格一一对应**，特别注意 `kBool` 的 `value_size` 必须为 `1`：

```cpp
constexpr std::uint8_t kFloat32 = 1;
constexpr std::uint8_t kInt32 = 2;
constexpr std::uint8_t kUint32 = 3;
constexpr std::uint8_t kBool = 4;

constexpr CatalogEntry kCatalog[] = {
    // 0..15: 原有诊断量
    {"gimbal.mode",          "-",     kUint32,  4,   50},
    {"gimbal.state",         "-",     kUint32,  4,   50},
    {"gimbal.dt_us",         "us",    kFloat32, 4, 1000},
    {"gimbal.yaw_angle",     "rad",   kFloat32, 4, 1000},
    {"gimbal.yaw_target",    "rad",   kFloat32, 4, 1000},
    {"gimbal.yaw_rate",      "rad/s", kFloat32, 4, 1000},
    {"gimbal.pitch_angle",   "rad",   kFloat32, 4, 1000},
    {"gimbal.pitch_target",  "rad",   kFloat32, 4, 1000},
    {"gimbal.joint_angle",   "rad",   kFloat32, 4, 1000},
    {"gimbal.joint_rate",    "rad/s", kFloat32, 4, 1000},
    {"bigyaw.world_rate",    "rad/s", kFloat32, 4, 1000},
    {"carrier.heading",      "rad",   kFloat32, 4,  500},
    {"carrier.rate",         "rad/s", kFloat32, 4,  500},
    {"imu.accel_norm",       "m/s^2", kFloat32, 4,  500},
    {"link.rx_errors",       "-",     kUint32,  4,   50},
    {"link.tx_drops",        "-",     kUint32,  4,   50},

    // 16..23: 云台 Pitch 角速度与双轴控制环
    {"gimbal.pitch_rate",    "rad/s", kFloat32, 4, 1000},
    {"gimbal.yaw_vel_req",   "rad/s", kFloat32, 4, 1000},
    {"gimbal.yaw_vel_ref",   "rad/s", kFloat32, 4, 1000},
    {"gimbal.yaw_effort",    "A",     kFloat32, 4, 1000},
    {"gimbal.pitch_joint",   "rad",   kFloat32, 4, 1000},
    {"gimbal.pitch_vel_req", "rad/s", kFloat32, 4, 1000},
    {"gimbal.pitch_vel_ref", "rad/s", kFloat32, 4, 1000},
    {"gimbal.pitch_effort",  "Nm",    kFloat32, 4, 1000},

    // 24..29: 电机硬件实测反馈
    {"motor.yaw_vel",        "rad/s", kFloat32, 4, 1000},
    {"motor.yaw_current",    "A",     kFloat32, 4,  500},
    {"motor.yaw_temp",       "degC",  kFloat32, 4,   50},
    {"motor.pitch_vel",      "rad/s", kFloat32, 4, 1000},
    {"motor.pitch_torque",   "Nm",    kFloat32, 4,  500},
    {"motor.pitch_temp",     "degC",  kFloat32, 4,   50},

    // 30..34: 双 Yaw 分配器与板间大 Yaw 协同
    {"bigyaw.target_rate",   "rad/s", kFloat32, 4,  500},
    {"bigyaw.actual_rate",   "rad/s", kFloat32, 4,  500},
    {"dual_yaw.center_err",  "rad",   kFloat32, 4,  500},
    {"dual_yaw.center_rate", "rad/s", kFloat32, 4,  500},
    {"dual_yaw.slow_rate",   "rad/s", kFloat32, 4,  500},

    // 35..41: 状态、故障码、事件位图与外设健康
    {"gimbal.source",        "-",     kUint32,  4,   50},
    {"gimbal.reason",        "-",     kUint32,  4,   50},
    {"gimbal.error",         "-",     kInt32,   4,   50},
    {"gimbal.flags",         "-",     kUint32,  4,  200},
    {"gimbal.events",        "-",     kUint32,  4,  200},
    {"head_imu.reason",      "-",     kUint32,  4,   50},
    {"peer.online",          "-",     kBool,    1,   50},

    // 42..45: 发射机构与视觉状态
    {"shooter.fric_l_vel",   "rad/s", kFloat32, 4,  200},
    {"shooter.fric_r_vel",   "rad/s", kFloat32, 4,  200},
    {"shooter.dial_vel",     "rad/s", kFloat32, 4,  200},
    {"vision.active",        "-",     kBool,    1,  100},
};
constexpr std::size_t kCatalogSize = sizeof(kCatalog) / sizeof(kCatalog[0]);
static_assert(kCatalogSize == static_cast<std::size_t>(Variable::Count));
```

---

### 步骤 4：修改 `applications/sentry_gimbal/src/main.cpp`

1. **删除旧位置的 SirinLink 发布块**（第 838–861 行，从 `#if defined(CONFIG_SKYWALKER_SIRIN_LINK)` 到对应 `#endif`）。
2. **拆分单周期事件 `cycle_events`**（约第 942–958 行）：
   将原本直接 `response_events |= ...` 的部分改为先拼入局部 `std::uint32_t cycle_events = 0;`，再合并到 `response_events |= cycle_events;`。同时注意 CAN1/CAN2 commit 失败时的第 824/833 行事件位保留在 `response_events` 中（或者在周期初定义 `std::uint32_t commit_events = 0;` 并入 `cycle_events`）。最简写法如下（第 942–958 行替换为）：

```cpp
        std::uint32_t cycle_events = 0;
        cycle_events |= axisEvents(yaw_execution, yaw_target, yaw_executed, !cycle_invalid,
                                   yaw_motor_config.loop.velocity.effort_abs_max, 0);
        cycle_events |= axisEvents(pitch_execution, pitch_target, pitch_executed, !cycle_invalid,
                                   pitch_motor_config.loop.velocity.effort_abs_max, 1);
        if (allocation.travel_limited || (head_direct_active && vision_out.yaw_limit_clamped))
            cycle_events |= 1u << 16;
        if (input.command.source != response_previous_source || head_reference_changed || rate_session_changed)
            cycle_events |= 1u << 17;
        response_previous_source = input.command.source;
        if (cycle_invalid)
            cycle_events |= 1u << 18;
        if (!heading_fresh || (vision_selected && !head_ready))
            cycle_events |= 1u << 19;
        if (allocation.tracking_limited)
            cycle_events |= 1u << 20;
        if (allocation.big_saturated)
            cycle_events |= 1u << 21;
        response_events |= cycle_events;
```

3. **在 `response_max_dt_us = std::max(response_max_dt_us, float(dt_us));` 之后、`diagnostics.gimbalResponse(...)` 之前**，插入扩展后的 `#if defined(CONFIG_SKYWALKER_SIRIN_LINK)` 发布块：

```cpp
#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
        {
            using skywalker::robotics::diagnostics::Variable;
            const std::uint64_t sample_us = now_us;

            // 0..15: 原有诊断量
            diagnostics.publish(Variable::GimbalMode, static_cast<std::uint32_t>(input.command.mode), sample_us);
            diagnostics.publish(Variable::GimbalState, static_cast<std::uint32_t>(status.state), sample_us);
            diagnostics.publish(Variable::GimbalDtUs, static_cast<float>(dt_us), sample_us);
            diagnostics.publish(Variable::YawAngle, head_usable ? head_euler.yaw : 0.0f, sample_us, head_usable);
            diagnostics.publish(Variable::YawTarget, head_direct_active ? head_yaw_target_rad : 0.0f, sample_us,
                                head_direct_active);
            diagnostics.publish(Variable::YawRate, head_usable ? head_yaw_rate_rad_s : 0.0f, sample_us, head_usable);
            diagnostics.publish(Variable::PitchAngle, head_usable ? head_euler.pitch : 0.0f, sample_us, head_usable);
            diagnostics.publish(Variable::PitchTarget, head_direct_active ? head_pitch_target_rad : 0.0f, sample_us,
                                head_direct_active);
            diagnostics.publish(Variable::JointAngle, joint_valid ? ys.feedback.position_rad : 0.0f, sample_us,
                                joint_valid);
            diagnostics.publish(Variable::JointRate, alloc_input.joint_rate_rad_s, sample_us,
                                head_usable && heading_fresh || yaw_velocity_valid);
            diagnostics.publish(Variable::BigYawWorldRate, alloc_input.carrier_rate_rad_s, sample_us,
                                alloc_input.carrier_valid);
            diagnostics.publish(Variable::CarrierHeading, heading_fresh ? heading.yaw_rad : 0.0f, sample_us,
                                heading_fresh);
            diagnostics.publish(Variable::CarrierRate, heading_fresh ? heading.rate_rad_s : 0.0f, sample_us,
                                heading_fresh);
            const auto &accel = carrier_snapshot.sample.accel_m_s2;
            diagnostics.publish(Variable::ImuAccelNorm, accel.stamp.valid ? core::norm(accel.value) : 0.0f, sample_us,
                                accel.stamp.valid);
            diagnostics.publish(Variable::LinkRxErrors, diagnostics.linkRxErrors(), sample_us);
            diagnostics.publish(Variable::LinkTxDrops, diagnostics.linkTxDrops(), sample_us);

            // 16..23: 云台 Pitch 角速度与双轴控制环
            diagnostics.publish(Variable::PitchRate, head_usable ? head_pitch_rate_rad_s : 0.0f, sample_us,
                                head_usable);
            diagnostics.publish(Variable::YawVelReq,
                                yaw_executed ? yaw_execution.output.velocity_request_rad_s : 0.0f, sample_us,
                                yaw_executed);
            diagnostics.publish(Variable::YawVelRef,
                                yaw_executed ? yaw_execution.output.velocity.velocity_reference_rad_s : 0.0f, sample_us,
                                yaw_executed);
            diagnostics.publish(Variable::YawEffort, yaw_executed ? yaw_execution.effort_command : 0.0f, sample_us,
                                yaw_executed);
            diagnostics.publish(Variable::PitchJoint, pitch_valid ? ps.feedback.position_rad : 0.0f, sample_us,
                                pitch_valid);
            diagnostics.publish(Variable::PitchVelReq,
                                pitch_executed ? pitch_execution.output.velocity_request_rad_s : 0.0f, sample_us,
                                pitch_executed);
            diagnostics.publish(Variable::PitchVelRef,
                                pitch_executed ? pitch_execution.output.velocity.velocity_reference_rad_s : 0.0f,
                                sample_us, pitch_executed);
            diagnostics.publish(Variable::PitchEffort, pitch_executed ? pitch_execution.effort_command : 0.0f,
                                sample_us, pitch_executed);

            // 24..29: 电机硬件实测反馈
            const bool yaw_curr_valid = ys.feedback_fresh && bool(ys.feedback.valid & motor::FeedbackCurrent);
            const bool yaw_temp_valid = ys.feedback_fresh && bool(ys.feedback.valid & motor::FeedbackTemperature);
            const bool pitch_trq_valid = ps.feedback_fresh && bool(ps.feedback.valid & motor::FeedbackTorque);
            const bool pitch_temp_valid = ps.feedback_fresh && bool(ps.feedback.valid & motor::FeedbackTemperature);
            diagnostics.publish(Variable::MotorYawVel, yaw_velocity_valid ? ys.feedback.velocity_rad_s : 0.0f,
                                sample_us, yaw_velocity_valid);
            diagnostics.publish(Variable::MotorYawCurrent, yaw_curr_valid ? ys.feedback.current_a : 0.0f, sample_us,
                                yaw_curr_valid);
            diagnostics.publish(Variable::MotorYawTemp, yaw_temp_valid ? ys.feedback.temperature_c : 0.0f, sample_us,
                                yaw_temp_valid);
            diagnostics.publish(Variable::MotorPitchVel, pitch_velocity_valid ? ps.feedback.velocity_rad_s : 0.0f,
                                sample_us, pitch_velocity_valid);
            diagnostics.publish(Variable::MotorPitchTorque, pitch_trq_valid ? ps.feedback.torque_nm : 0.0f, sample_us,
                                pitch_trq_valid);
            diagnostics.publish(Variable::MotorPitchTemp, pitch_temp_valid ? ps.feedback.temperature_c : 0.0f,
                                sample_us, pitch_temp_valid);

            // 30..34: 双 Yaw 分配器与板间大 Yaw 协同
            const bool big_target_valid = std::isfinite(response_big_yaw_rate);
            diagnostics.publish(Variable::BigYawTargetRate, big_target_valid ? response_big_yaw_rate : 0.0f, sample_us,
                                big_target_valid);
            diagnostics.publish(Variable::BigYawActualRate, peer_feedback_valid ? feedback.actual_rate_rad_s : 0.0f,
                                sample_us, peer_feedback_valid);
            diagnostics.publish(Variable::DualYawCenterErr, allocation.enabled ? allocation.center_error_rad : 0.0f,
                                sample_us, allocation.enabled);
            diagnostics.publish(Variable::DualYawCenterRate, allocation.enabled ? allocation.center_rate_rad_s : 0.0f,
                                sample_us, allocation.enabled);
            diagnostics.publish(Variable::DualYawSlowRate, allocation.enabled ? allocation.slow_rate_rad_s : 0.0f,
                                sample_us, allocation.enabled);

            // 35..41: 状态、故障码、事件位图与外设健康
            diagnostics.publish(Variable::GimbalSource, static_cast<std::uint32_t>(input.command.source), sample_us);
            diagnostics.publish(Variable::GimbalReason, static_cast<std::uint32_t>(reason), sample_us);
            diagnostics.publish(Variable::GimbalError, static_cast<std::int32_t>(cycle_error), sample_us);
            diagnostics.publish(Variable::GimbalFlags, response_state, sample_us);
            diagnostics.publish(Variable::GimbalEvents, cycle_events, sample_us);
            diagnostics.publish(Variable::HeadImuReason, static_cast<std::uint32_t>(head_reason), sample_us);
            diagnostics.publish(Variable::PeerOnline, peer_state.online, sample_us);

            // 42..45: 发射机构与视觉状态
            const auto fls = friction_left.snapshot();
            const auto frs = friction_right.snapshot();
            const auto ds = dial.snapshot();
            const bool fl_vel_valid = fls.feedback_fresh && bool(fls.feedback.valid & motor::FeedbackVelocity);
            const bool fr_vel_valid = frs.feedback_fresh && bool(frs.feedback.valid & motor::FeedbackVelocity);
            const bool d_vel_valid = ds.feedback_fresh && bool(ds.feedback.valid & motor::FeedbackVelocity);
            diagnostics.publish(Variable::ShooterFricLVel, fl_vel_valid ? fls.feedback.velocity_rad_s : 0.0f,
                                sample_us, fl_vel_valid);
            diagnostics.publish(Variable::ShooterFricRVel, fr_vel_valid ? frs.feedback.velocity_rad_s : 0.0f,
                                sample_us, fr_vel_valid);
            diagnostics.publish(Variable::ShooterDialVel, d_vel_valid ? ds.feedback.velocity_rad_s : 0.0f,
                                sample_us, d_vel_valid);
            diagnostics.publish(Variable::VisionActive, vision_active, sample_us);
        }
#endif
```

---

## 5. 编译验证与上机自检

### 5.1 编译命令（仅语法与链接检查）

全部 4 个文件修改完毕后，在仓库根目录执行 `sentry_gimbal` 构建：

```bash
west build -b dm_mc02 applications/sentry_gimbal -- -DEXTRA_CONF_FILE=config/vehicle/installed/gimbal.conf
```

> [!TIP]
> 若你平时使用自定义 build 目录或额外的 overlay（例如 `build_gimbal`、`-DDTC_OVERLAY_FILE=...`），沿用你原有的 `west build` 命令即可，确保 `config/vehicle/installed/gimbal.conf` 中的 `CONFIG_SKYWALKER_SIRIN_LINK=y` 生效。

### 5.2 上机与上位机验证步骤

1. 烧录固件并上电（先保持遥控器安全档/未解锁，电机不上力矩）。
2. 打开 `skywalker_diag` 上位机，连接诊断串口（UART7）并确保模式为 `sirinlink`。
3. **验证目录分页**：连接成功后，在频道列表中应直接看到 **46 个变量**（原 16 个 + 新增 30 个），无报错提示。
4. **验证类型与单位**：
   - `peer.online`、`vision.active` 显示类型为 `bool`，数值为 `真`/`假`；
   - `gimbal.error` 显示类型为 `i32`（支持负错误码如 `-11`）；
   - `motor.yaw_temp`、`motor.pitch_temp` 单位为 `degC`。
5. **验证多帧分组订阅**：同时勾选 > 16 路变量（例如 20 路 × 50 Hz = 1000 标量/秒），应用订阅后观察 `link.tx_drops` 与 `link.rx_errors` 保持为 0，曲线正常刷新。

### 5.3 常见问题排查

| 现象 | 常见原因 | 排查方法 |
| --- | --- | --- |
| 编译报错 `static_assert failed` | `Variable` 枚举数量与 `kCatalog[]` 条数不一致 | 对照 `Variable` 与 `kCatalog[]` 逐行核对数量和顺序 |
| 上位机提示“变量目录读取失败 · 分页数据不一致” | `kBool` 的 `value_size` 误填成 `4`，或 `name` 重复 | 检查 `peer.online`/`vision.active` 的 `value_size` 是否为 `1`，确保所有 `name` 唯一 |
| 某变量勾选后一直显示“无效” | `publish()` 传入的 `valid` 为 `false`，或类型重载与 `kCatalog` 不匹配 | `publishBits()` 发现类型不匹配会静默丢弃：确认 `kInt32` 传 `int32_t`、`kUint32` 传 `uint32_t`、`kFloat32` 传 `float`、`kBool` 传 `bool` |
| 高频全选时 `link.tx_drops` 上升 | UART 波特率带宽或 `diagnostic_queue`（深度 8）被打满 | 降低慢变量（温度、状态码、故障码）的订阅频率至 10–50 Hz，仅对关注的控制环量开 200–1000 Hz |

---

## 6. 风险与安全说明

- 本次修改仅新增只读诊断发布（`publish` 只做 spinlock 拷贝，不阻塞控制线程），不改变电机使能、力矩限幅、双 Yaw 分配或发射门控逻辑。
- 控制循环内额外增加了 3 次电机 `snapshot()`（`friction_left`/`friction_right`/`dial`）和 30 次 `publish()`（每次约几十纳秒 spinlock 拷贝），总开销在微秒级；上电首次实测建议先订阅 `gimbal.dt_us` 确认控制周期抖动仍在正常范围内。
- 若未来继续把变量总数扩充到 > 80 路，需同步检查 `lib/robotics/sirin_link.cpp` 中 `sirin_link_stack`（当前 4096 字节）是否需要增大，或将 `subscribeV2()` 中的 `pending[]` 改为成员变量以避免栈溢出。

---

## 7. 最终勾选清单

- [ ] `include/robotics/diagnostics/sirin_link_catalog.hpp` 已新增 30 个 `Variable` 枚举值与 `Count` 哨兵
- [ ] `include/robotics/diagnostics/sirin_link.hpp` 已将 `kVariableCount` 改为 `Variable::Count`
- [ ] `lib/robotics/sirin_link_catalog.cpp` 已新增 30 条目录项（`kBool` 的 `value_size == 1`）并更新 `static_assert`
- [ ] `applications/sentry_gimbal/src/main.cpp` 已拆分 `cycle_events`、移动并补全全部 46 路 `diagnostics.publish(...)`
- [ ] `west build` 编译通过
- [ ] 上位机 `skywalker_diag` 未改代码直接连上并看到 46 路诊断量
