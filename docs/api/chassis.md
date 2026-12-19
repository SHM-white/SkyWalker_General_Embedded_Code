# 舵轮底盘与功率缩放：接口与调用参考

> **定位**：覆盖 v4 云台系→车体系运动变换、四轮舵轮运动学与逐轮独立 cos³ 控制（`SwerveKinematics` / `SwerveModule` / `SwerveChassis`）、八电机硬件适配（`SwerveHardware`）、底盘执行器（`ChassisExecutor`）与启发式功率限幅（`ChassisPowerLimiter`）。  
> **头文件 / 命名空间**：`include/robotics/chassis/{reference_v4_motion,swerve_hardware,chassis_executor,chassis_power_limiter}.hpp`、`include/robotics/swerve/{swerve_types,swerve_kinematics,swerve_module,swerve_chassis}.hpp`（`skywalker::robotics`）。  
> **Kconfig / 线程边界**：`CONFIG_SKYWALKER_ROBOTICS_SWERVE=y`（依赖 `SKYWALKER_LIB_ROBOTICS`）；单一底盘执行线程（500 Hz）独占状态；八台电机与 `motor::Group` 须长于执行器寿命，每条物理 CAN（CAN1 舵向、CAN2 轮驱）由应用周期末各 `commit()` 一次。  
> **核心单位与约定**：四轮数组固定顺序 `FL, FR, RL, RR`；坐标系 `+x` 前、`+y` 左、`+wz` 逆时针；线速度 m/s、角速度 rad/s、功率 W、缓冲能量 J；**无四轮全局对齐互锁**，单轴缺反馈仅使本轴输出无效。

## 底盘每周期执行管线

```mermaid
flowchart LR
    Rx["板间 v4 ChassisCommand<br/>(云台系 +X/+Y)"] --> Xform["referenceV4ChassisToBody()<br/>(J4310 连续展开角 + 陀螺超前补偿)"]
    Xform --> Exec["ChassisExecutor::update(inputs, now_us)"]
    subgraph Pipeline["ChassisExecutor 内部步骤"]
        direction TB
        Read["1. SwerveHardware::read(feedback)"] --> Kin["2. SwerveKinematics::solve()<br/>→ 4× SwerveModule::step() (逐轮 cos³)"]
        Kin --> Pwr["3. ChassisPowerLimiter::step()<br/>(真实/估计功率与缓冲计算缩放)"]
        Pwr --> Stage["4. SwerveHardware::stage(output, steer_scale, drive_scale)"]
    end
    Exec --> Pipeline
    Pipeline --> Commit["应用分别调用 steer_bus.commit() / drive_bus.commit()"]
```

- **输入 / 依赖**：[PID 与工具](pid.md)、[DJI 电机与共享 CAN](motor-dji.md)、[双主控板间通信](interboard.md)
- **消费者**：[双主控应用](application.md)

## 接口契约

### 1. `referenceV4ChassisToBody()`

```cpp
inline ChassisCommand referenceV4ChassisToBody(ChassisCommand input, bool encoder_valid, double encoder_rad, double forward_zero_rad, float joint_direction, float gear_ratio, float spin_forward_scale = .3f, float spin_lateral_scale = .4f, float spin_heading_lead_rad = 0.0f);
```

头文件：[reference_v4_motion.hpp](../../include/robotics/chassis/reference_v4_motion.hpp)。将板间 v4 下发的云台系平移命令（`+X` 前、`+Y` 左）按大 Yaw 机械角旋转到车体系。

| 参数 / 边界 | 含义与关键约束 |
| --- | --- |
| `encoder_rad` | **必须传入 `MotorSnapshot::native_unwrapped_position_rad`**（连续展开原生坐标），不可传原始 ±PMAX 折叠角：DM-J4310 单周期跨度为 25 rad 而非 $2\pi$ 整数倍，跨圈取模会引入 $|25 - 4\cdot 2\pi| \approx 0.133\text{ rad}$ 方向跳变。 |
| `forward_zero_rad` / `joint_direction` / `gear_ratio` | 大 Yaw 相对车体前向零点、安装符号（严格 ±1）与减速比；内部先计算连续机械角再对 $2\pi$ 取余。 |
| `spin_forward_scale` / `spin_lateral_scale` / `spin_heading_lead_rad` | 仅当 `|wz_rad_s| > 1e-4`（小陀螺状态）生效：按设定比例缩放平移并减去超前角 `spin_rate * spin_heading_lead_s`（哨兵 `0.04 s`），抵消旋转滞后。 |
| 编码器失效行为 | `encoder_valid=false` 或任一参数非法时，清零 `vx_m_s` 与 `vy_m_s`，但**保留合法旋转 `wz_rad_s`**，不阻断原地小陀螺。 |

### 2. `SwerveKinematics` 与 `SwerveChassis`

```cpp
explicit SwerveKinematics(const Config &config);
int SwerveKinematics::validate() const;
int SwerveKinematics::reset(const ModuleTargets &current);
int SwerveKinematics::solve(const ChassisCommand &command, ModuleTargets &out);

explicit SwerveChassis(const Config &config);
int SwerveChassis::validate() const;
int SwerveChassis::reset(const ChassisFeedback &feedback);
int SwerveChassis::step(const ChassisCommand &command, const ChassisFeedback &feedback, float dt_s, ChassisOutput &out);
```

头文件：[swerve_kinematics.hpp](../../include/robotics/swerve/swerve_kinematics.hpp)、[swerve_chassis.hpp](../../include/robotics/swerve/swerve_chassis.hpp)。

- `SwerveKinematics::Config` 包含四轮安装坐标 `locations[4]`、`max_wheel_velocity_m_s`、静止/恢复速度迟滞阈值 `stationary_epsilon_m_s=0.01` 与 `resume_velocity_m_s=0.02`。
- `SwerveChassis::step()` 持续解算四轮，不等待全轮反馈就绪；各轮 `steer_valid` / `drive_valid` 与 enable generation 独立决定 `ModuleOutput::steer_output_valid` / `drive_output_valid`。

### 3. `SwerveModule`（逐轮 cos³ 缩速，无全局对齐互锁）

```cpp
explicit SwerveModule(const Config &config);
int SwerveModule::validate() const;
int SwerveModule::reset(const ModuleFeedback &feedback);
int SwerveModule::step(const ModuleTarget &target, const ModuleFeedback &feedback, float dt_s, ModuleOutput &out);
int SwerveModule::prepare(const ModuleTarget &target, const ModuleFeedback &feedback, float dt_s, ModuleOutput &out);
int SwerveModule::finishDrive(const ModuleFeedback &feedback, float dt_s, ModuleOutput &out);
```

头文件：[swerve_module.hpp](../../include/robotics/swerve/swerve_module.hpp)。单轮舵向/轮驱解算核心：

- 完成最短转向路径、180° 翻转迟滞（默认 `flip_enter_error_rad ≈ 95°`、`flip_exit_error_rad ≈ 85°`）、转向目标斜率限制（`steer_target_rate_rad_s=4`）、静止策略（`IdleBehavior::{Hold, Coast}`）与局部绝对角展开（不再存在旧 `steer_continuous_rad`）。
- **逐轮 $\cos^3$ 驱动补偿**：`cosine_compensation` 默认 `true`，按本轮对齐误差对驱动目标施加 $\cos^3$ 缩速；**没有四轮全体对齐互锁**，`drive_output_valid` 仅由本模块自身反馈与舵向结果决定，舵向与轮驱各自独立恢复。

### 4. `SwerveHardware`

```cpp
SwerveHardware(const std::array<motor::Motor *, 8> &motors, motor::Group &group, const Config &config);
int SwerveHardware::begin();
int SwerveHardware::read(ChassisFeedback &out);
void SwerveHardware::suspend();
int SwerveHardware::stage(const ChassisOutput &output, float steer_scale, float drive_scale);
int SwerveHardware::stage(const ChassisOutput &output, float effort_scale);
motor::Group &SwerveHardware::group();
motor::Motor &SwerveHardware::motorAt(std::size_t index);
float SwerveHardware::absoluteCurrentSumA() const;
std::uint64_t SwerveHardware::oldestFeedbackMs() const;
```

头文件：[swerve_hardware.hpp](../../include/robotics/chassis/swerve_hardware.hpp)。按固定索引 `0..3`（舵向 FL/FR/RL/RR）、`4..7`（轮驱 FL/FR/RL/RR）注入八台电机指针与批量组。`stage()` 按轴携带 `enable_generation` 暂存缩放后电流并统计绝对电流总和 `absoluteCurrentSumA()`，**不提交 CAN 总线**。

### 5. `ChassisExecutor` 与 `ChassisPowerLimiter`

```cpp
ChassisExecutor(SwerveHardware &hardware, const SwerveChassis::Config &chassis, const Config &config);
int ChassisExecutor::begin();
RunStatus ChassisExecutor::update(const ChassisExecutionInputs &inputs, core::TimeUs now_us);
RunStatus ChassisExecutor::suspend(core::TimeUs now_us, WaitReason reason, int error = 0, bool blocked = false);
const RunStatus &ChassisExecutor::status() const;
const ChassisOutput &ChassisExecutor::output() const;
const ChassisFeedback &ChassisExecutor::feedback() const;
float ChassisExecutor::effortScale() const;
float ChassisExecutor::steerEffortScale() const;
const PowerMeasurement &ChassisExecutor::powerMeasurement() const;

ChassisPowerLimiter();
explicit ChassisPowerLimiter(const Config &config);
int ChassisPowerLimiter::reset();
int ChassisPowerLimiter::step(const ChassisPowerInput &input, float dt_s, ChassisPowerDecision &out);
```

头文件：[chassis_executor.hpp](../../include/robotics/chassis/chassis_executor.hpp)、[chassis_power_limiter.hpp](../../include/robotics/chassis/chassis_power_limiter.hpp)。

| 配置项（`ChassisExecutor::Config`） | 默认值与边界 |
| --- | --- |
| 时效上限 | `command_timeout_ms=100`、`source_timeout_us=100000`、`max_cycle_us=20000`、`measurement_timeout_us=300000`、`permission_timeout_ms=300`。 |
| 功率闭环策略 | `require_power_budget=false`、`power_model_calibrated=false`、`allow_estimated_power=false`；未标定模型时仅当允许估计回退才按 `estimate_idle_power_w + estimate_w_per_abs_amp * I_sum` 估算，绝不把功率预算冒充实测功率。 |
| `ChassisPowerLimiter::Config` | 台架启发式限幅器：`recovery_per_s=0.5`、`buffer_reserve_j=10`，依据 `measured_power_w`、`power_limit_w`、`buffer_energy_j` 输出 `[0, 1]` 的 `effort_scale`；非法数值或周期返回 `-EINVAL`。 |

## 调用示例

### 底盘主循环：v4 变换、舵轮与大 Yaw 分别推进并提交三条 CAN

```cpp
chassis_inputs.command = referenceV4ChassisToBody(
    rx.control.command, encoder_valid, encoder.native_unwrapped_position_rad,
    cal.gimbal.reference_big_yaw_forward_zero_rad, axis.direction, axis.gear_ratio,
    cal.chassis.spin_forward_scale, cal.chassis.spin_lateral_scale,
    spin_rate * cal.chassis.spin_heading_lead_s);

const auto wheels = chassis.update(chassis_inputs, tick.now_us);
const auto yaw = big_yaw_axis.update(yaw_inputs, tick.now_us);

const auto steer_tx = steer_bus.commit();
const auto drive_tx = drive_bus.commit();
const auto yaw_tx = big_bus.commit();
(void)wheels;
(void)yaw;
(void)steer_tx;
(void)drive_tx;
(void)yaw_tx;
```

## 使用边界

- `ChassisMode::Disabled` 的运动学目标不能替代 `Motor::disable()` / `SwerveHardware::suspend()`；真实撤销必须通过 `suspend()` 或组禁用完成。
- 电机恢复按轴独立进行，`motor::Group` 仅用于批量使能/禁用，不形成跨轴故障传播。
- `ChassisPowerLimiter` 是台架启发式模型，当前默认 `kSentryCalibration.confirmations.power_model = false`，不可直接当作赛场功率合规验收。

## 正文与源码

- [执行器架构](../modules/robotics/executors.md) · [单舵轮样例](../../samples/robotics/swerve/README.md) · [四轮舵轮样例](../../samples/robotics/four_swerve/README.md)
- [reference_v4_motion.hpp](../../include/robotics/chassis/reference_v4_motion.hpp) · [swerve_types.hpp](../../include/robotics/swerve/swerve_types.hpp) · [swerve_kinematics.hpp](../../include/robotics/swerve/swerve_kinematics.hpp)
- [swerve_module.hpp](../../include/robotics/swerve/swerve_module.hpp) · [swerve_chassis.hpp](../../include/robotics/swerve/swerve_chassis.hpp) · [swerve_hardware.hpp](../../include/robotics/chassis/swerve_hardware.hpp)
- [chassis_power_limiter.hpp](../../include/robotics/chassis/chassis_power_limiter.hpp) · [chassis_executor.hpp](../../include/robotics/chassis/chassis_executor.hpp) · [chassis_executor.cpp](../../lib/robotics/chassis_executor.cpp)

[全部接口参考](README.md) · [文档同步清单](../maintenance.md)
