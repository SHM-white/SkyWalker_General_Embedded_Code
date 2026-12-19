# 舵轮底盘与功率缩放

`ChassisExecutor` 将车体系命令分解到四个舵轮，根据本轮反馈计算舵向和驱动输出，再经功率缩放交给 `SwerveHardware` 暂存。板间 v4 命令由应用先从云台系转入车体系。

| 项目 | 约定 |
| --- | --- |
| 构建与命名空间 | `skywalker::robotics`。`CONFIG_SKYWALKER_ROBOTICS_SWERVE` 依赖 `SKYWALKER_LIB_ROBOTICS`，编译硬件适配和执行器还需 `CONFIG_SKYWALKER_DRIVER_MOTOR` |
| 线程与资源 | 500 Hz 底盘线程独占状态。八台电机和 `motor::Group` 须比执行器存活更久。每周期由应用分别提交 CAN1（舵向）和 CAN2（轮驱） |
| 轮序与坐标 | `FL, FR, RL, RR` 依次为左前、右前、左后、右后。`+x` 向前、`+y` 向左、`+wz` 逆时针 |
| 单位 | 线速度 m/s，角速度 rad/s，功率 W，缓冲能量 J |

## 每周期执行顺序

```mermaid
flowchart LR
    Rx["板间 v4 ChassisCommand<br/>(云台系 +X/+Y)"] --> Xform["referenceV4ChassisToBody()<br/>(J4310 连续展开角 + 陀螺超前补偿)"]
    Xform --> Exec["ChassisExecutor::update(inputs, now_us)"]
    subgraph Pipeline["ChassisExecutor 内部步骤"]
        direction TB
        Read["1. SwerveHardware::read(feedback)"] --> Kin["2. SwerveKinematics::solve()<br/>→ 4× SwerveModule::step() (逐轮 cos³)"]
        Kin --> Pwr["3. 按配置选择功率缩放<br/>预算启用且数据齐全时调用 ChassisPowerLimiter::step()"]
        Pwr --> Stage["4. SwerveHardware::stage(output, steer_scale, drive_scale)"]
    end
    Exec --> Read
    Stage --> Commit["应用分别调用 steer_bus.commit() / drive_bus.commit()"]
```

- **输入 / 依赖**：[PID 与工具](pid.md)、[DJI 电机与共享 CAN](motor-dji.md)、[双主控板间通信](interboard.md)
- **消费者**：[双主控应用](application.md)

## 接口契约

### `referenceV4ChassisToBody()`

```cpp
inline ChassisCommand referenceV4ChassisToBody(
    ChassisCommand input, bool encoder_valid, double encoder_rad,
    double forward_zero_rad, float joint_direction, float gear_ratio,
    float spin_forward_scale = .3f, float spin_lateral_scale = .4f,
    float spin_heading_lead_rad = 0.0f);
```

头文件：[reference_v4_motion.hpp](../../include/robotics/chassis/reference_v4_motion.hpp)。将板间 v4 下发的云台系平移命令（`+X` 前、`+Y` 左）按大 Yaw 机械角旋转到车体系。

| 参数 / 边界 | 含义与关键约束 |
| --- | --- |
| `encoder_rad` | **必须传入 `MotorSnapshot::native_unwrapped_position_rad`**（连续展开原生坐标），不可传原始 ±PMAX 折叠角：DM-J4310 单周期跨度为 25 rad 而非 $2\pi$ 整数倍，跨圈取模会引入 $\lvert 25 - 4\cdot 2\pi \rvert \approx 0.133\text{ rad}$ 方向跳变。 |
| `forward_zero_rad` / `joint_direction` / `gear_ratio` | 大 Yaw 相对车体前向零点、安装符号（严格 ±1）与减速比；内部先计算连续机械角再对 $2\pi$ 取余。 |
| `spin_forward_scale` / `spin_lateral_scale` | 两者均须在 [0, 1]。当 `abs(wz_rad_s) > 1e-4` 时，若 `abs(vy) > 1e-4` 则选横向系数，否则在 `abs(vx) > 1e-4` 时选前向系数。所选系数同时作用于两个平移分量。哨兵两项均为 1.0 |
| `spin_heading_lead_rad` | 仅旋转时从机械角减去该值。应用传入 `spin_rate * cal.chassis.spin_heading_lead_s`，哨兵超前时间 0.04 s。优先取新鲜的车体陀螺角速度，失效时使用命令角速度 |
| 无效输入 | `Disabled` 原样返回。其他模式下，编码器无效或变换参数非法时只清零 `vx_m_s` 和 `vy_m_s`，保留 `wz_rad_s`，允许原地旋转 |

### `SwerveKinematics` 与 `SwerveChassis`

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

### `SwerveModule`（逐轮 cos³ 缩速，无全局对齐互锁）

```cpp
explicit SwerveModule(const Config &config);
int SwerveModule::validate() const;
int SwerveModule::reset(const ModuleFeedback &feedback);
int SwerveModule::step(const ModuleTarget &target, const ModuleFeedback &feedback, float dt_s, ModuleOutput &out);
int SwerveModule::prepare(const ModuleTarget &target, const ModuleFeedback &feedback, float dt_s, ModuleOutput &out);
int SwerveModule::finishDrive(const ModuleFeedback &feedback, float dt_s, ModuleOutput &out);
```

头文件：[swerve_module.hpp](../../include/robotics/swerve/swerve_module.hpp)。单轮舵向/轮驱解算核心：

| 处理阶段 | 行为与默认值 |
| --- | --- |
| `prepare()` | 局部展开绝对角，选择最短转向路径。180° 翻转的进入和退出阈值为 `flip_enter_error_rad`（约 95°）和 `flip_exit_error_rad`（约 85°）。`steer_target_rate_rad_s=4`，静止策略默认为 `IdleBehavior::Hold`，可选 `Coast` |
| 对齐补偿 | `cosine_compensation=true` 时按本轮误差 $e$ 缩放驱动目标，比例为 $\max(\cos e, 0)^3$，余弦值不超过 `1e-6` 时取零。零比例仍是有效的零速目标 |
| `finishDrive()` | 正常运动时，本轮舵向输出无效或驱动目标非有限会使本轮驱动输出无效。缺少轮驱反馈不阻止舵向恢复，各轮无需等待全车对齐 |

### `SwerveHardware`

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

头文件：[swerve_hardware.hpp](../../include/robotics/chassis/swerve_hardware.hpp)。按固定索引 `0..3`（舵向 FL/FR/RL/RR）、`4..7`（轮驱 FL/FR/RL/RR）注入八台电机指针与批量组。`read()` 汇总新鲜、有效且有限的反馈电流绝对值，结果由 `absoluteCurrentSumA()` 返回。`stage()` 按轴携带 `enable_generation` 暂存缩放后的电流，作废无效轴的输出。CAN 提交由应用负责。

### `ChassisExecutor` 与 `ChassisPowerLimiter`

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
| 时效 | `command_timeout_ms=100`、`max_cycle_us=20000`、`measurement_timeout_us=300000`、`permission_timeout_ms=300`。配置还声明 `source_timeout_us=100000`，当前 `update()` 按 `command.stamp` 检查命令时效 |
| 功率预算 | `require_power_budget=false` 时舵向和轮驱缩放均为 1。启用后缓存最近有效的功率上限，缺少上限、新鲜缓冲能量或有效功率测量时沿用上次比例（初始为 1） |
| 功率估算 | `power_model_calibrated`、`allow_estimated_power` 默认均为 `false`。启用估算要求模型已标定且 `estimate_w_per_abs_amp > 0`，否则 `begin()` 失败。允许回退且测量无效时按 `estimate_idle_power_w + estimate_w_per_abs_amp * I_sum` 估算。预算不能代替实测功率 |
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

## 相关文档与源码

- [执行器架构](../modules/robotics/executors.md) · [单舵轮样例](../../samples/robotics/swerve/README.md) · [四轮舵轮样例](../../samples/robotics/four_swerve/README.md)
- [reference_v4_motion.hpp](../../include/robotics/chassis/reference_v4_motion.hpp) · [swerve_types.hpp](../../include/robotics/swerve/swerve_types.hpp) · [swerve_kinematics.hpp](../../include/robotics/swerve/swerve_kinematics.hpp)
- [swerve_module.hpp](../../include/robotics/swerve/swerve_module.hpp) · [swerve_chassis.hpp](../../include/robotics/swerve/swerve_chassis.hpp) · [swerve_hardware.hpp](../../include/robotics/chassis/swerve_hardware.hpp)
- [chassis_power_limiter.hpp](../../include/robotics/chassis/chassis_power_limiter.hpp) · [chassis_executor.hpp](../../include/robotics/chassis/chassis_executor.hpp) · [chassis_executor.cpp](../../lib/robotics/chassis_executor.cpp) · [swerve.cpp](../../lib/robotics/swerve.cpp)

[全部接口参考](README.md) · [文档同步清单](../maintenance.md)
