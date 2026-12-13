# 底盘板启用 SirinLink V2 诊断与变量扩展实施指南

## 1. 现状、目标与架构结论

### 1.1 底盘板当前诊断现状

经核查底盘应用与配置，底盘板**已经具备基础诊断框架和硬件串口配置，但尚未启用，也尚未接入 SirinLink V2**：

- **设备树已就绪**：[common.overlay](file:///home/shm-white/skywalker_ws/skywalker_code/config/vehicle/installed/common.overlay) 已定义 `diagnostic-uart = &uart7`（921600 8N1），[chassis.overlay](file:///home/shm-white/skywalker_ws/skywalker_code/config/vehicle/installed/chassis.overlay) 已 `#include "common.overlay"`，**无需改动设备树**。
- **Kconfig 未启用**：[base.conf](file:///home/shm-white/skywalker_ws/skywalker_code/config/vehicle/installed/base.conf) 默认关闭 `CONFIG_SKYWALKER_VEHICLE_DIAGNOSTICS=n`，[chassis.conf](file:///home/shm-white/skywalker_ws/skywalker_code/config/vehicle/installed/chassis.conf) 未开启 `CONFIG_SKYWALKER_VEHICLE_DIAGNOSTICS` 与 `CONFIG_SKYWALKER_SIRIN_LINK`（而 `gimbal.conf` 已开启）。
- **代码仅输出旧版 VOFA/Log**：[applications/sentry_chassis/src/main.cpp](file:///home/shm-white/skywalker_ws/skywalker_code/applications/sentry_chassis/src/main.cpp) 仅实例化了 `installed::Diagnostics diagnostics;` 并调用 `diagnostics.status(...)`（49 通道 `I19=109`），**没有任何 `diagnostics.publish(...)` 调用**。

### 1.2 为什么必须按板型拆分 SirinLink 目录？

当前 `lib/robotics/sirin_link_catalog.cpp` 与 `include/robotics/diagnostics/sirin_link_catalog.hpp` 是云台与底盘共享的。如果把底盘 ~50 个变量直接追加到云台 46 个变量后面，会导致：

1. 连底盘时，上位机目录里混入 46 个永远显示“无效”的云台变量；连云台时又多出 ~50 个永远显示“无效”的底盘变量。
2. `SirinLink::subscribeV2()` 栈上数组 `Subscription pending[kVariableCount]` 会膨胀到近 1.5 KB，接近 4096 B 线程栈安全边界。
3. 云台板原有 `catalogHash()` 会被动变化。

**推荐方案**：在 [lib/Kconfig](file:///home/shm-white/skywalker_ws/skywalker_code/lib/Kconfig) 新增一个 `choice SKYWALKER_SIRIN_LINK_CATALOG` 编译期目录选择项：

- `CONFIG_SKYWALKER_SIRIN_LINK_CATALOG_GIMBAL`（默认）：云台 46 路目录，云台原有索引、哈希、内存占用 100% 不变。
- `CONFIG_SKYWALKER_SIRIN_LINK_CATALOG_CHASSIS`：底盘专属 **51 路**目录，在 `config/vehicle/installed/chassis.conf` 中选中。

**上位机 `/home/shm-white/skywalker_diag` 无需修改**：连接云台时自动拉取 46 路云台目录，连接底盘时自动拉取 51 路底盘目录。

### 1.3 关键假设与注意事项

- `include/robotics/vehicle/diagnostics_config.hpp` 当前上电默认模式为 `DiagnosticOutput::Vofa`；若希望上电后直接进入 SirinLink 而无需上位机先发 `mode=sirinlink\n`，可将 `diagnostic_output` 改为 `DiagnosticOutput::SirinLink`（会同时影响云台与底盘，本指南默认保持原配置不变，由上位机自动切换或按需修改）。
- 底盘板 4 个舵向电机（`s0..s3`）与 4 个驱动电机（`d0..d3`）均在 `main.cpp` 中直接可见，在诊断块中调用 `snapshot()` 只读加锁拷贝，不改变电机控制或 CAN commit 顺序。

---

## 2. 数据流与模块划分

```mermaid
flowchart LR
    K["lib/Kconfig<br/>SKYWALKER_SIRIN_LINK_CATALOG<br/>(GIMBAL / CHASSIS)"] --> H["sirin_link_catalog.hpp<br/>条件编译 Variable 枚举"]
    K --> C["sirin_link_catalog.cpp<br/>条件编译 kCatalog[]"]
    H --> E["SirinLink 引擎<br/>(sirin_link.hpp/.cpp 零改动)"]
    C --> E
    M["sentry_chassis/src/main.cpp<br/>diagnostics.publish(...) 51 路"] --> E
    E -->|"UART7 DMA 921600"| U["skywalker_diag 上位机<br/>动态分页 LIST_V2 (无需改动)"]
```

---

## 3. 文件级修改清单（按先实现顺序）

遵循“先完整实现，最后一次编译检查”顺序，共修改 **5 个文件**：

1. [lib/Kconfig](file:///home/shm-white/skywalker_ws/skywalker_code/lib/Kconfig) — 在 `SKYWALKER_SIRIN_LINK` 下新增 `choice SKYWALKER_SIRIN_LINK_CATALOG`（`GIMBAL` / `CHASSIS`）。
2. [config/vehicle/installed/chassis.conf](file:///home/shm-white/skywalker_ws/skywalker_code/config/vehicle/installed/chassis.conf) — 启用 `CONFIG_SKYWALKER_VEHICLE_DIAGNOSTICS=y`、`CONFIG_SKYWALKER_SIRIN_LINK=y`、`CONFIG_SKYWALKER_SIRIN_LINK_CATALOG_CHASSIS=y`。
3. [include/robotics/diagnostics/sirin_link_catalog.hpp](file:///home/shm-white/skywalker_ws/skywalker_code/include/robotics/diagnostics/sirin_link_catalog.hpp) — 用 `#if defined(CONFIG_SKYWALKER_SIRIN_LINK_CATALOG_CHASSIS)` 分支提供底盘 51 路 `Variable` 枚举（末尾带 `Count`）。
4. [lib/robotics/sirin_link_catalog.cpp](file:///home/shm-white/skywalker_ws/skywalker_code/lib/robotics/sirin_link_catalog.cpp) — 同步分支提供底盘 51 条 `kCatalog[]` 目录项。
5. [applications/sentry_chassis/src/main.cpp](file:///home/shm-white/skywalker_ws/skywalker_code/applications/sentry_chassis/src/main.cpp) — 引入 `sirin_link_catalog.hpp`，在 `CONFIG_SKYWALKER_VEHICLE_DIAGNOSTICS` 块中新增 `#if defined(CONFIG_SKYWALKER_SIRIN_LINK)` 发布全部 51 路底盘变量。

---

## 4. 逐文件实施步骤与代码

### 步骤 1：修改 `lib/Kconfig`

在 `config SKYWALKER_SIRIN_LINK`（第 165–171 行）之后插入目录选择项：

```kconfig
choice SKYWALKER_SIRIN_LINK_CATALOG
    prompt "SirinLink V2 variable catalog profile"
    depends on SKYWALKER_SIRIN_LINK
    default SKYWALKER_SIRIN_LINK_CATALOG_GIMBAL

config SKYWALKER_SIRIN_LINK_CATALOG_GIMBAL
    bool "Sentry gimbal catalog"

config SKYWALKER_SIRIN_LINK_CATALOG_CHASSIS
    bool "Sentry chassis catalog"

endchoice
```

---

### 步骤 2：修改 `config/vehicle/installed/chassis.conf`

在文件末尾追加 3 行：

```ini
CONFIG_CAN=y
CONFIG_ENTROPY_GENERATOR=y
CONFIG_REGULATOR=y
CONFIG_REGULATOR_FIXED=y
CONFIG_SKYWALKER_VEHICLE_DIAGNOSTICS=y
CONFIG_SKYWALKER_SIRIN_LINK=y
CONFIG_SKYWALKER_SIRIN_LINK_CATALOG_CHASSIS=y
```

---

### 步骤 3：修改 `include/robotics/diagnostics/sirin_link_catalog.hpp`

用 `#if defined(CONFIG_SKYWALKER_SIRIN_LINK_CATALOG_CHASSIS)` 包裹 `enum class Variable`，保留 `#else` 中的云台 46 路原封不动：

```cpp
#if defined(CONFIG_SKYWALKER_SIRIN_LINK_CATALOG_CHASSIS)
enum class Variable : std::uint16_t {
    // 0..7: 底盘运行状态与车体速度指令
    ChassisMode = 0,
    ChassisState,
    ChassisReason,
    ChassisError,
    ChassisDtUs,
    ChassisVxCmd,
    ChassisVyCmd,
    ChassisWzCmd,

    // 8..22: 大 Yaw 执行器与航向跟随（覆盖原 VOFA I19=109 核心量）
    BigYawState,
    BigYawReason,
    BigYawGate,
    BigYawArmed,
    BigYawWorldTarget,
    BigYawJointTarget,
    BigYawStagedRate,
    BigYawActualRate,
    BigYawHeadingTarget,
    BigYawHeadingErr,
    BigYawRateIntegral,
    BigYawEncoderRaw,
    BigYawEncoderUnwrapped,
    BigYawStopCount,
    BigYawCaptureCount,

    // 23..27: 大 Yaw 电机硬件状态
    MotorBigYawTorque,
    MotorBigYawTemp,
    MotorBigYawState,
    MotorBigYawDriveStatus,
    MotorBigYawFault,

    // 28..39: 四舵轮实测状态（4 舵向角 + 4 驱动转速 + 4 驱动电流）
    SwerveSteer0Angle,
    SwerveSteer1Angle,
    SwerveSteer2Angle,
    SwerveSteer3Angle,
    SwerveDrive0Vel,
    SwerveDrive1Vel,
    SwerveDrive2Vel,
    SwerveDrive3Vel,
    SwerveDrive0Curr,
    SwerveDrive1Curr,
    SwerveDrive2Curr,
    SwerveDrive3Curr,

    // 40..50: 本体 IMU、板间云台航向、裁判功率与诊断链路
    ImuBodyGyroZ,
    ImuBodyAccelNorm,
    PeerOnline,
    PeerGimbalYaw,
    PeerGimbalRate,
    PeerReqAgeMs,
    RefereeOnline,
    RefereeChassisPower,
    RefereePowerLimit,
    RefereeBufferEnergy,
    LinkRxErrors,
    LinkTxDrops,

    Count,
};
#else
// 原有云台 46 路 enum class Variable 保持不变
#endif
```

*(注：上述底盘枚举从 0 到 51 共 **52 路**，`Count = 52`。)*

---

### 步骤 4：修改 `lib/robotics/sirin_link_catalog.cpp`

同样使用 `#if defined(CONFIG_SKYWALKER_SIRIN_LINK_CATALOG_CHASSIS)` 分支定义底盘 `kCatalog[]`，保留 `#else` 中的云台 `kCatalog[]` 不变。注意所有 `kBool` 的 `value_size` 必须为 **`1`**：

```cpp
#if defined(CONFIG_SKYWALKER_SIRIN_LINK_CATALOG_CHASSIS)
constexpr CatalogEntry kCatalog[] = {
    // 0..7: 底盘运行状态与车体速度指令
    {"chassis.mode",            "-",     kUint32,  4,   50},
    {"chassis.state",           "-",     kUint32,  4,   50},
    {"chassis.reason",          "-",     kUint32,  4,   50},
    {"chassis.error",           "-",     kInt32,   4,   50},
    {"chassis.dt_us",           "us",    kFloat32, 4, 1000},
    {"chassis.vx_cmd",          "m/s",   kFloat32, 4,  500},
    {"chassis.vy_cmd",          "m/s",   kFloat32, 4,  500},
    {"chassis.wz_cmd",          "rad/s", kFloat32, 4,  500},

    // 8..22: 大 Yaw 执行器与航向跟随
    {"bigyaw.state",            "-",     kUint32,  4,   50},
    {"bigyaw.reason",           "-",     kUint32,  4,   50},
    {"bigyaw.gate",             "-",     kUint32,  4,   50},
    {"bigyaw.armed",            "-",     kBool,    1,   50},
    {"bigyaw.world_target",     "rad/s", kFloat32, 4,  500},
    {"bigyaw.joint_target",     "rad/s", kFloat32, 4,  500},
    {"bigyaw.staged_rate",      "rad/s", kFloat32, 4,  500},
    {"bigyaw.actual_rate",      "rad/s", kFloat32, 4, 1000},
    {"bigyaw.heading_target",   "rad",   kFloat32, 4,  500},
    {"bigyaw.heading_err",      "rad",   kFloat32, 4,  500},
    {"bigyaw.rate_integral",    "rad/s", kFloat32, 4,  500},
    {"bigyaw.encoder_raw",      "rad",   kFloat32, 4,  500},
    {"bigyaw.encoder_unwrapped","rad",   kFloat32, 4,  500},
    {"bigyaw.stop_count",       "-",     kUint32,  4,   50},
    {"bigyaw.capture_count",    "-",     kUint32,  4,   50},

    // 23..27: 大 Yaw 电机硬件状态
    {"motor.bigyaw_torque",     "Nm",    kFloat32, 4,  500},
    {"motor.bigyaw_temp",       "degC",  kFloat32, 4,   50},
    {"motor.bigyaw_state",      "-",     kUint32,  4,   50},
    {"motor.bigyaw_drive_stat", "-",     kUint32,  4,   50},
    {"motor.bigyaw_fault",      "-",     kUint32,  4,   50},

    // 28..39: 四舵轮实测状态
    {"swerve.steer0_angle",     "rad",   kFloat32, 4,  500},
    {"swerve.steer1_angle",     "rad",   kFloat32, 4,  500},
    {"swerve.steer2_angle",     "rad",   kFloat32, 4,  500},
    {"swerve.steer3_angle",     "rad",   kFloat32, 4,  500},
    {"swerve.drive0_vel",       "rad/s", kFloat32, 4,  500},
    {"swerve.drive1_vel",       "rad/s", kFloat32, 4,  500},
    {"swerve.drive2_vel",       "rad/s", kFloat32, 4,  500},
    {"swerve.drive3_vel",       "rad/s", kFloat32, 4,  500},
    {"swerve.drive0_curr",      "A",     kFloat32, 4,  200},
    {"swerve.drive1_curr",      "A",     kFloat32, 4,  200},
    {"swerve.drive2_curr",      "A",     kFloat32, 4,  200},
    {"swerve.drive3_curr",      "A",     kFloat32, 4,  200},

    // 40..51: 本体 IMU、板间云台航向、裁判功率与诊断链路
    {"imu.body_gyro_z",         "rad/s", kFloat32, 4, 1000},
    {"imu.body_accel_norm",     "m/s^2", kFloat32, 4,  500},
    {"peer.online",             "-",     kBool,    1,   50},
    {"peer.gimbal_yaw",         "rad",   kFloat32, 4,  500},
    {"peer.gimbal_rate",        "rad/s", kFloat32, 4,  500},
    {"peer.req_age_ms",         "ms",    kUint32,  4,   50},
    {"referee.online",          "-",     kBool,    1,   50},
    {"referee.chassis_power",   "W",     kFloat32, 4,   50},
    {"referee.power_limit",     "W",     kFloat32, 4,   50},
    {"referee.buffer_energy",   "J",     kFloat32, 4,   50},
    {"link.rx_errors",          "-",     kUint32,  4,   50},
    {"link.tx_drops",           "-",     kUint32,  4,   50},
};
#else
// 原有云台 46 路 kCatalog[] 保持不变
#endif
```

---

### 步骤 5：修改 `applications/sentry_chassis/src/main.cpp`

1. 在头文件区（`#include <robotics/vehicle/diagnostics.hpp>` 之后）新增：

```cpp
#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
#include <robotics/diagnostics/sirin_link_catalog.hpp>
#endif
```

2. 在 `#if defined(CONFIG_SKYWALKER_VEHICLE_DIAGNOSTICS)` 块中（`diagnostics.status({...});` 之后、`#endif` 之前）新增以下 SirinLink 发布块：

```cpp
#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
        {
            using skywalker::robotics::diagnostics::Variable;
            const std::uint64_t sample_us = now_us;

            // 0..7: 底盘运行状态与车体速度指令
            diagnostics.publish(Variable::ChassisMode, static_cast<std::uint32_t>(input.command.mode), sample_us);
            diagnostics.publish(Variable::ChassisState, static_cast<std::uint32_t>(status.state), sample_us);
            diagnostics.publish(Variable::ChassisReason, static_cast<std::uint32_t>(reason), sample_us);
            diagnostics.publish(Variable::ChassisError, static_cast<std::int32_t>(execution_error), sample_us);
            diagnostics.publish(Variable::ChassisDtUs, static_cast<float>(dt_us), sample_us);
            diagnostics.publish(Variable::ChassisVxCmd, input.command.vx_m_s, sample_us);
            diagnostics.publish(Variable::ChassisVyCmd, input.command.vy_m_s, sample_us);
            diagnostics.publish(Variable::ChassisWzCmd, input.command.wz_rad_s, sample_us);

            // 8..22: 大 Yaw 执行器与航向跟随
            const bool heading_init = heading_follower.initialized();
            const bool staged_valid = big_axis.nativeVelocityStaged();
            diagnostics.publish(Variable::BigYawState, static_cast<std::uint32_t>(big_status.state), sample_us);
            diagnostics.publish(Variable::BigYawReason, static_cast<std::uint32_t>(big_status.reason), sample_us);
            diagnostics.publish(Variable::BigYawGate, static_cast<std::uint32_t>(big_gate), sample_us);
            diagnostics.publish(Variable::BigYawArmed, feedback.armed, sample_us);
            diagnostics.publish(Variable::BigYawWorldTarget, rx.big_yaw_request.target_rate_rad_s, sample_us,
                                rx.big_yaw_request.stamp.valid);
            diagnostics.publish(Variable::BigYawJointTarget, big_input.request.target_rate_rad_s, sample_us,
                                rx.big_yaw_request.stamp.valid);
            diagnostics.publish(Variable::BigYawStagedRate, staged_valid ? big_axis.stagedJointRateRadS() : 0.0f,
                                sample_us, staged_valid);
            diagnostics.publish(Variable::BigYawActualRate, feedback.valid ? feedback.actual_rate_rad_s : 0.0f,
                                sample_us, feedback.valid);
            diagnostics.publish(Variable::BigYawHeadingTarget,
                                heading_init ? heading_follower.targetHeadingRad() : 0.0f, sample_us, heading_init);
            diagnostics.publish(Variable::BigYawHeadingErr, heading_init ? heading_follower.headingErrorRad() : 0.0f,
                                sample_us, heading_init);
            diagnostics.publish(Variable::BigYawRateIntegral, heading_follower.rateIntegralRadS(), sample_us);
            diagnostics.publish(Variable::BigYawEncoderRaw,
                                big_motor.native_position_valid ? big_motor.native_position_rad : 0.0f, sample_us,
                                big_motor.native_position_valid);
            diagnostics.publish(Variable::BigYawEncoderUnwrapped,
                                big_motor.native_unwrapped_position_valid
                                    ? static_cast<float>(big_motor.native_unwrapped_position_rad)
                                    : 0.0f,
                                sample_us, big_motor.native_unwrapped_position_valid);
            diagnostics.publish(Variable::BigYawStopCount, big_stop_count, sample_us);
            diagnostics.publish(Variable::BigYawCaptureCount, static_cast<std::uint32_t>(hd.capture_count), sample_us);

            // 23..27: 大 Yaw 电机硬件状态
            const bool big_trq_valid =
                big_motor.feedback_fresh && bool(big_motor.feedback.valid & motor::FeedbackTorque);
            const bool big_temp_valid =
                big_motor.feedback_fresh && bool(big_motor.feedback.valid & motor::FeedbackTemperature);
            diagnostics.publish(Variable::MotorBigYawTorque, big_trq_valid ? big_motor.feedback.torque_nm : 0.0f,
                                sample_us, big_trq_valid);
            diagnostics.publish(Variable::MotorBigYawTemp, big_temp_valid ? big_motor.feedback.temperature_c : 0.0f,
                                sample_us, big_temp_valid);
            diagnostics.publish(Variable::MotorBigYawState, static_cast<std::uint32_t>(big_motor.state), sample_us);
            diagnostics.publish(Variable::MotorBigYawDriveStatus,
                                big_motor.native_drive_status_valid ? big_motor.native_drive_status : 0u, sample_us,
                                big_motor.native_drive_status_valid);
            diagnostics.publish(Variable::MotorBigYawFault, static_cast<std::uint32_t>(big_motor.last_fault.reason),
                                sample_us);

            // 28..39: 四舵轮实测状态
            const motor::MotorSnapshot steer_snaps[4] = {s0.snapshot(), s1.snapshot(), s2.snapshot(), s3.snapshot()};
            const motor::MotorSnapshot drive_snaps[4] = {d0.snapshot(), d1.snapshot(), d2.snapshot(), d3.snapshot()};
            constexpr Variable steer_vars[4] = {Variable::SwerveSteer0Angle, Variable::SwerveSteer1Angle,
                                                Variable::SwerveSteer2Angle, Variable::SwerveSteer3Angle};
            constexpr Variable drive_vel_vars[4] = {Variable::SwerveDrive0Vel, Variable::SwerveDrive1Vel,
                                                    Variable::SwerveDrive2Vel, Variable::SwerveDrive3Vel};
            constexpr Variable drive_curr_vars[4] = {Variable::SwerveDrive0Curr, Variable::SwerveDrive1Curr,
                                                     Variable::SwerveDrive2Curr, Variable::SwerveDrive3Curr};
            for (std::size_t i = 0; i < 4; ++i) {
                const bool s_ok = steer_snaps[i].feedback_fresh &&
                                  bool(steer_snaps[i].feedback.valid & motor::FeedbackPosition);
                const bool dv_ok = drive_snaps[i].feedback_fresh &&
                                   bool(drive_snaps[i].feedback.valid & motor::FeedbackVelocity);
                const bool dc_ok = drive_snaps[i].feedback_fresh &&
                                   bool(drive_snaps[i].feedback.valid & motor::FeedbackCurrent);
                diagnostics.publish(steer_vars[i], s_ok ? steer_snaps[i].feedback.position_rad : 0.0f, sample_us, s_ok);
                diagnostics.publish(drive_vel_vars[i], dv_ok ? drive_snaps[i].feedback.velocity_rad_s : 0.0f, sample_us,
                                    dv_ok);
                diagnostics.publish(drive_curr_vars[i], dc_ok ? drive_snaps[i].feedback.current_a : 0.0f, sample_us,
                                    dc_ok);
            }

            // 40..51: 本体 IMU、板间云台航向、裁判功率与诊断链路
            const bool body_gyro_ok = body_snapshot.state == imu::State::Running &&
                                      core::fresh(body_snapshot.sample.gyro_rad_s.stamp, now_us, 50000);
            const auto &body_accel = body_snapshot.sample.accel_m_s2;
            diagnostics.publish(Variable::ImuBodyGyroZ,
                                body_gyro_ok ? body_snapshot.sample.gyro_rad_s.value.z : 0.0f, sample_us, body_gyro_ok);
            diagnostics.publish(Variable::ImuBodyAccelNorm,
                                body_accel.stamp.valid ? core::norm(body_accel.value) : 0.0f, sample_us,
                                body_accel.stamp.valid);
            diagnostics.publish(Variable::PeerOnline, rx.online, sample_us);
            diagnostics.publish(Variable::PeerGimbalYaw, rx.gimbal_imu.valid ? rx.gimbal_imu.yaw_rad : 0.0f, sample_us,
                                rx.gimbal_imu.valid);
            diagnostics.publish(Variable::PeerGimbalRate, rx.gimbal_imu.valid ? rx.gimbal_imu.yaw_rate_rad_s : 0.0f,
                                sample_us, rx.gimbal_imu.valid);
            diagnostics.publish(Variable::PeerReqAgeMs, age(rx.big_yaw_request.stamp, now_ms), sample_us);
            const bool ref_pwr_ok = referee_state.online && referee_state.power.stamp.valid;
            const bool ref_lim_ok = referee_state.online && referee_state.power.limit_stamp.valid;
            diagnostics.publish(Variable::RefereeOnline, referee_state.online, sample_us);
            diagnostics.publish(Variable::RefereeChassisPower,
                                ref_pwr_ok ? referee_state.power.chassis_power_w : 0.0f, sample_us, ref_pwr_ok);
            diagnostics.publish(Variable::RefereePowerLimit,
                                ref_lim_ok ? referee_state.power.chassis_power_limit_w : 0.0f, sample_us, ref_lim_ok);
            diagnostics.publish(Variable::RefereeBufferEnergy,
                                ref_pwr_ok ? referee_state.power.buffer_energy_j : 0.0f, sample_us, ref_pwr_ok);
            diagnostics.publish(Variable::LinkRxErrors, diagnostics.linkRxErrors(), sample_us);
            diagnostics.publish(Variable::LinkTxDrops, diagnostics.linkTxDrops(), sample_us);
        }
#endif
```

---

## 5. 编译验证与上机自检

### 5.1 编译命令（底盘与云台各编译一次验证分支隔离）

```bash
# 编译底盘板（启用 SirinLink + CHASSIS 52 路目录）
/home/shm-white/skywalker_ws/.venv/bin/west build -d build/sentry_chassis -b dm_mc02 applications/sentry_chassis -- -DEXTRA_CONF_FILE="config/vehicle/installed/base.conf;config/vehicle/installed/chassis.conf"

# 回归确认云台板（默认 GIMBAL 46 路目录不受影响）
/home/shm-white/skywalker_ws/.venv/bin/west build -d build/sentry_gimbal
```

### 5.2 上机验证步骤

1. 烧录底盘固件，将 DAPLink / USB-TTL 接到底盘板 UART7（PE8-TX / PE7-RX，921600 8N1）。
2. 打开 `skywalker_diag` 上位机连接串口（若上电默认仍为 `Vofa`，上位机或串口先切 `mode=sirinlink`）。
3. 确认目录分页自动加载出 **52 路底盘变量**，不含任何云台 `gimbal.*` 变量。
4. 勾选 `chassis.dt_us`、`bigyaw.actual_rate`、`swerve.steer0_angle`、`referee.chassis_power`、`peer.online` 订阅，验证曲线与数值刷新正常且 `link.tx_drops == 0`。

---

## 6. 风险与安全说明

- 本次修改仅新增只读诊断快照与发布，不修改四舵轮解算、大 Yaw 航向跟随或 CAN 发送逻辑。
- 控制循环内额外读取了 8 个轮毂/舵向电机 `snapshot()` 和 52 次 `publish()`（spinlock 拷贝），总耗时微秒级；首次上电建议订阅 `chassis.dt_us` 确认控制周期无异常抖动。
- `SirinLink::subscribeV2()` 栈上 `Subscription pending[52]` 占 `52 × 16 = 832 B`，仍在 `sirin_link_stack`（4096 B）安全余量内。

---

## 7. 最终勾选清单

- [ ] `lib/Kconfig` 已新增 `SKYWALKER_SIRIN_LINK_CATALOG` 选择项
- [ ] `config/vehicle/installed/chassis.conf` 已启用 `VEHICLE_DIAGNOSTICS`、`SIRIN_LINK`、`SIRIN_LINK_CATALOG_CHASSIS`
- [ ] `include/robotics/diagnostics/sirin_link_catalog.hpp` 已新增底盘 52 路枚举分支
- [ ] `lib/robotics/sirin_link_catalog.cpp` 已新增底盘 52 路目录分支（`kBool` 的 `value_size == 1`）
- [ ] `applications/sentry_chassis/src/main.cpp` 已接入 52 路 `diagnostics.publish(...)`
- [ ] 底盘与云台 `west build` 均编译通过
