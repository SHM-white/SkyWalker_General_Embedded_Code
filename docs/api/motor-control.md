# VelocityMotor / PositionMotor 硬件闭环：接口与调用参考

> **定位**：将纯 C 速度/串级位置环与 `motor::Motor` producer 绑定，提供单轴反馈校验、自动历史重置、外部 IMU 速度内环切换与 MIT 阻尼暂存。  
> **头文件 / 命名空间**：`include/control/{velocity_motor,position_motor,motor_common}.hpp` · `skywalker::control`  
> **Kconfig / 线程边界**：`CONFIG_SKYWALKER_LIB_MOTOR_CONTROL`（自动选择 `SKYWALKER_LIB_CONTROL`）；`configure()` / `update*()` / `reset()` 由单一执行线程串行拥有，`telemetry()` 支持多读线程短锁拷贝。  
> **核心单位与约定**：位置 `rad`、速度 `rad/s`、加速度 `rad/s²`、周期 `dt_s` 为秒；effort 必须通过 `EffortUnit` 显式声明为 `Ampere`（DJI）或 `NewtonMeter`（DM MIT）。

**接入状态：已有代码。** 现行 `configure()` / `update()` / `updateExternalVelocity()` / `telemetry()` 契约已完整实现并服务于云台、大 Yaw 与发射执行器；历史 `MotorSession`、`MotorSafety`、`ControlFailurePolicy` 与 `preflight` 均已移除。

## 职责与关联

`VelocityMotor` 与 `PositionMotor` 组合底层纯 C 算法与电机唯一 producer 身份：读取 `MotorSnapshot`、验证新鲜度与参考有效性、按代次自动重置控制历史并向 `Motor` 暂存带 `enable_generation` 的计算输出。控制器不管理整车运行许可、不创建线程、也不调用 `CanBus::commit()`。

输入 / 依赖：[DJI 电机与共享 CAN 总线](motor-dji.md)、[达妙电机：MIT / 速度 / 位置速度](motor-dm.md)、[PID、前馈、斜坡与角度工具](pid.md)

消费者：[云台单轴与本地执行](gimbal.md)、[大 Yaw 回中与独立速度环](big-yaw.md)、[摩擦轮与拨盘发射执行](shooter.md)

## 控制闭环与双路径切换

```mermaid
flowchart TD
    A["执行线程每周期调用 enable()"] --> B{"PositionMotor 控制模式"}
    B -->|"编码器位置环: update()"| C["checkMeasurement + resolveMeasurement"]
    B -->|"外部 IMU 内环: updateExternalVelocity()"| D["校验 has_external_velocity + 有限输入"]
    C --> E{"与上一周期路径切换且同代次?"}
    D --> F{"从编码器环切换且同代次?"}
    E -->|"是: 无扰切换"| G["按 prev_effort - ff_out 预载速度环积分"]
    E -->|"否: 常规/重初始化"| H["control_motor_position_step()"]
    G --> H
    F -->|"是: 无扰切换"| I["按 prev_effort - ff_out 预载外速环积分"]
    F -->|"否: 常规/重初始化"| J["control_motor_velocity_step() + 加速度前馈"]
    I --> J
    J --> K{"超 effort_abs_max?"}
    K -->|"是"| L["freeze_integrator 重算并限幅"]
    K -->|"否"| M["stageEffort(effort, enable_generation)"]
    L --> M
    H --> M
    M -->|"EffortUnit::Ampere"| N["Motor::setCurrentFrom()"]
    M -->|"NewtonMeter 且 mit_damping_kd == 0"| O["Motor::setTorqueFrom()"]
    M -->|"NewtonMeter 且 mit_damping_kd > 0"| P["Motor::setMitFrom(kd, torque_ff)"]
    N --> Q["发布 Telemetry 快照 · 由应用统一 CanBus::commit()"]
    O --> Q
    P --> Q
```

## 接口契约

### 1. 构造与 `configure()`

```cpp
VelocityMotor::VelocityMotor(motor::Motor &motor, const Config &config, const void *execution_owner = nullptr);
PositionMotor::PositionMotor(motor::Motor &motor, const Config &config, const void *execution_owner = nullptr);
[[nodiscard]] int VelocityMotor::configure();
[[nodiscard]] int PositionMotor::configure();
```

构造仅保存引用与配置，不访问硬件。`execution_owner` 为 `nullptr` 时以 `this` 作为该电机的独占 producer；若同一执行线程需按模式在多个控制器间切换同一台电机，可传入共享 `execution_owner` 身份，并保证每周期仅由其中一个控制器写出。

`configure()` 校验算法参数、单位与电机能力、输出限幅、`mit_damping_kd` 约束、可选外部速度环配置，并向 `motor` 绑定 producer。须按 `bus.attach()` → `bus.start()` → `controller.configure()` 顺序装配。

| `PositionMotor::Config` 关键字段 | 默认值与约束 |
| --- | --- |
| `loop` | `control_motor_position_config`；内外环 `dt_min_s..dt_max_s` 必须有交集 |
| `effort_unit` | 须为 `EffortUnit::Ampere` 或 `EffortUnit::NewtonMeter`，与电机能力一致 |
| `reference` | `PositionReference`，默认 `StartupRelative` |
| `has_external_velocity` | 默认 `false`；置 `true` 时启用 `updateExternalVelocity()` 并校验 `external_velocity` |
| `external_velocity` | 外部 IMU 速度内环 `control_motor_velocity_config`，其 `effort_abs_max` 不得超电机上限 |
| `external_acceleration_effort_gain` | 默认 `0.0f`（须有限且 `≥ 0`），外部速度环加速度前馈增益（单位 effort / (rad/s²)） |
| `mit_damping_kd` | 默认 `0.0f`，范围 `[0.0f, 5.0f]`；`> 0` 时要求 `NewtonMeter` 且电机支持 `CommandMit`，暂存为 `dm::MitCommand{kp=0, kd=mit_damping_kd, v_des=0, torque_ff_nm=effort}` |
| `encoder_gravity_zero_rad` / `encoder_gravity_direction` | 默认 `0.0f` / `1.0f`（方向仅允许 `+1.0f` 或 `-1.0f`）；非默认值时，重力前馈角度改用 `direction * (measured_position - zero_rad)`，默认保持使用解析后的目标角 |

**返回 / 输出：** `0` 配置成功；重复调用返回 `-EALREADY`。

**线程 / 时序：** 单一执行线程；对象生命周期须覆盖关联电机与总线工作线程。

**错误 / 边界：** 参数非法 `-EINVAL`；限幅越界或 `dt` 无交集 `-ERANGE`；电机模式/能力或 `mit_damping_kd` 缺少 `CommandMit` 返回 `-ENOTSUP`；producer 冲突返回底层绑定错误。

### 2. `update()`

```cpp
[[nodiscard]] int VelocityMotor::update(float target_rad_s, float dt_s);
[[nodiscard]] int PositionMotor::update(double target_position_rad, float dt_s);
[[nodiscard]] int PositionMotor::update(double target_position_rad,
                                        float reference_velocity_rad_s,
                                        float reference_acceleration_rad_s2,
                                        float dt_s);
```

执行一次常规闭环更新。只要目标和 `dt_s` 合法，即使当前电机离线、反馈暂缺或未进入 `Active`，仍推进 `target_sequence` 并返回 `0`，同时在内部作废旧计算 effort（`telemetry().output_valid == false`）。当电机首次进入 `Active` 或 `enable_generation` / `reference_generation` 变化时，自动重置本轴历史并提交零 effort 首帧；若在同代次下从 `updateExternalVelocity()` 切回 `update()`，则自动预载内环速度积分实现无扰切换。

四参数重载将同一可行轨迹的参考速度与参考加速度送入 `control_motor_position_config::velocity_feedforward_gain` 与 `acceleration_effort_gain`；两增益均为 `0` 时与两参数重载结果逐位一致。

| 参数 | 含义与边界 |
| --- | --- |
| `target_rad_s` / `target_position_rad` | 有限目标值；`VelocityMotor` 受 `requested_velocity_abs_max_rad_s` 约束 |
| `reference_velocity_rad_s` / `reference_acceleration_rad_s2` | 四参数重载可选轨迹参考，须均为有限值 |
| `dt_s` | 真实周期秒；负数或非有限返回 `-EINVAL`，有限但超出 PID `[dt_min_s, dt_max_s]` 时跳过计算并返回 `0`（`issue = InvalidPeriod`） |

**返回 / 输出：** `0` 表示合法目标已接收；负 errno 表示调用错误。是否实际产出 effort 由 `telemetry().output_valid` 观察。

**线程 / 时序：** 单一执行线程拥有；与 `updateExternalVelocity()` 在同轴上由调用方按周期择一执行。

**错误 / 边界：** 未配置 `-EACCES`；非有限参数 `-EINVAL`；目标越界 `-ERANGE`；序号溢出 `-EOVERFLOW`；普通等待不返回负值，原因见 `telemetry().issue`。

### 3. `updateExternalVelocity()` 与 `ExternalVelocityInput`

```cpp
struct PositionMotor::ExternalVelocityInput {
    float velocity_request_rad_s = 0.0f;
    float measured_velocity_rad_s = 0.0f;
    float position_reference_rad = 0.0f;
    float reference_velocity_rad_s = 0.0f;
    float acceleration_ff_rad_s2 = 0.0f;
    float outer_position_error_rad = 0.0f;
    float outer_output_rad_s = 0.0f;
    bool outer_saturated = false;
    bool velocity_request_limited = false;
};

[[nodiscard]] int PositionMotor::updateExternalVelocity(const PositionMotor::ExternalVelocityInput &input, float dt_s);
```

在 `PositionMotor` 内直接运行外部速度内环（用于头部外置 IMU 陀螺仪闭环或视觉轨迹速度/加速度控制），跳过编码器外环位置 PID，但仍保留电机编码器健康检查、`enable_generation` / `reference_generation` 校验、防饱和积分冻结与 `stageEffort()` 统一输出通道。

| `ExternalVelocityInput` 字段 | 含义与边界 |
| --- | --- |
| `velocity_request_rad_s` | 电机正方向的期望角速度（rad/s），内部按 `external_velocity.requested_velocity_abs_max_rad_s` 限幅 |
| `measured_velocity_rad_s` | 外部 IMU 陀螺仪测得的电机正方向角速度（rad/s） |
| `position_reference_rad` | 重力前馈使用的物理角度（rad） |
| `reference_velocity_rad_s` | 轨迹前馈速度（rad/s），写入 `output.velocity_feedforward_rad_s` 供遥测诊断 |
| `acceleration_ff_rad_s2` | 可选电机正方向加速度前馈（rad/s²），乘以 `external_acceleration_effort_gain` 后叠加至总 effort |
| `outer_position_error_rad` / `outer_output_rad_s` / `outer_saturated` / `velocity_request_limited` | 外部姿态环诊断透传字段，填入 `Telemetry::output` |

当 `output.velocity.effort_command + external_acceleration_effort_gain * acceleration_ff_rad_s2` 超出 `external_velocity.effort_abs_max` 时，控制器会自动回滚本步状态并以 `freeze_integrator = true` 重算一次再做最终限幅，防止加速度前馈引起速度环积分饱和。同代次下从编码器 `update()` 切入 `updateExternalVelocity()` 时，会按 `prev_effort - ff_out` 预载外部速度环积分实现无扰切换。

**返回 / 输出：** `0` 接收成功；实际输出状态看 `telemetry().output_valid`。

**线程 / 时序：** 与 `update()` 同属单一执行线程。

**错误 / 边界：** 未配置 `-EACCES`；`Config::has_external_velocity == false` 返回 `-ENOTSUP`；任意输入字段非有限返回 `-EINVAL`；前馈或总输出非有限返回 `-ERANGE`。

### 4. `reset()` / `motor()` / `reference()`

```cpp
[[nodiscard]] int VelocityMotor::reset();
[[nodiscard]] int PositionMotor::reset();
motor::Motor &VelocityMotor::motor() const;
motor::Motor &PositionMotor::motor() const;
PositionReference PositionMotor::reference() const;
```

`reset()` 清除本轴编码器环与外部速度环控制历史、复位当前活跃环路标记并作废已暂存计算 effort；不改变 `StartupRelative` 已锁定的首次可信原点，也不触发 `Motor::disable()`。

**返回 / 输出：** `reset()` 返回 `0` 或 `-EACCES`（未 `configure()`）；访问器返回底层引用或参考策略。

**线程 / 时序：** `reset()` 仅由执行线程调用；访问器无 I/O。

**错误 / 边界：** `reset()` 不能替代 `configure()`，也不会把电机从 `Disabled` 切换为 `Active`。

### 5. `telemetry()` 与 `PositionReference`

```cpp
VelocityMotor::Telemetry VelocityMotor::telemetry() const;
PositionMotor::Telemetry PositionMotor::telemetry() const;
enum class PositionReference { StartupRelative, DriverContinuous, AbsoluteNearest };
```

- `telemetry()` 返回一致快照，含 `motor`（同周期 `MotorSnapshot`）、`output`、`dt_s`、`effort_command`、`effort_unit`、`target_valid`、`target_sequence`、`output_valid`、`error` 与 `issue`（`ControlIssue`：`None`、`NotConfigured`、`NotActive`、`FeedbackStale`、`MissingFeedback`、`ReferenceLost`、`InvalidMeasurement`、`InvalidTarget`、`InvalidPeriod`、`OutputRejected`）。
- `PositionReference` 决定坐标基准：`StartupRelative` 保留首次有效位置作为零点；`DriverContinuous` 直接使用驱动连续坐标（断流后需可信 `reseedPosition()`）；`AbsoluteNearest` 基于单圈绝对编码器本地展开并走最短路径，断流恢复无需猜测整圈数。

**返回 / 输出：** 值副本；读取不改变内部状态。

**线程 / 时序：** `telemetry()` 内部短自旋锁保护，允许遥测/日志线程并发读取。

**错误 / 边界：** 切勿仅凭 `update() == 0` 判断本周期产生了有效控制量，须同步检查 `output_valid` 与 `issue`。

## 调用示例

### 位置环与外部 IMU 速度内环切换

```cpp
#include <control/position_motor.hpp>
#include <drivers/motor/can_bus.hpp>

using namespace skywalker;

// 假定 bus.attach(pitch) -> bus.start() -> pitch_ctrl.configure() 已完成。
void stepPitchAxis(control::PositionMotor &pitch_ctrl,
                   motor::CanBus &bus,
                   bool run_requested,
                   bool use_head_imu,
                   double encoder_target_rad,
                   const control::PositionMotor::ExternalVelocityInput &imu_in,
                   float dt_s) {
    if (run_requested) {
        (void)pitch_ctrl.motor().enable();
        const int rc = use_head_imu
                           ? pitch_ctrl.updateExternalVelocity(imu_in, dt_s)
                           : pitch_ctrl.update(encoder_target_rad, dt_s);
        (void)rc;
    }
    else {
        (void)pitch_ctrl.motor().disable();
    }
    (void)bus.commit();
    const auto t = pitch_ctrl.telemetry();
    // t.target_valid / t.target_sequence 表示目标接收，t.output_valid 表示本周期已暂存有效 effort。
    (void)t;
}
```

## 调用顺序

1. 静态构造 `Motor`、`CanBus` 与 `VelocityMotor` / `PositionMotor`（按需配置 `has_external_velocity`、`mit_damping_kd`、`encoder_gravity_*`）。
2. 按固定顺序执行 `bus.attach(...)` → `bus.start()` → `controller.configure()`。
3. 运行意图有效时每周期执行 `enable()` + `update()` / `updateExternalVelocity()`，最后每物理 CAN 统一 `commit()` 一次。
4. 当单轴反馈缺失或未 `Active` 时控制器自动作废本轴 effort 并等待，不撤销其他轴。
5. `enable_generation` 或 `reference_generation` 变化时自动重置历史；同代次下可在编码器环与外部 IMU 速度环间无扰切换。

## 配置与使用边界

| 配置项 | 作用与前提 |
| --- | --- |
| `CONFIG_SKYWALKER_LIB_MOTOR_CONTROL` | 启用 C++ 闭环封装，依赖 `CPP`、`SKYWALKER_DRIVER_MOTOR` 与至少一种电机协议族 |
| `EffortUnit` | DJI 必须选 `Ampere`，DM MIT 必须选 `NewtonMeter`；`Unspecified` 在 `configure()` 被拒 |
| `mit_damping_kd` | 仅 DM MIT 可用，范围 `[0, 5]`；非零时以 `kp=0, v_des=0` 叠加驱动端阻尼 |
| `encoder_gravity_zero_rad` / `direction` | 编码器物理零点偏移或正方向与重力模型不一致时用于转换测量角 |

- | 结果组合 | 含义与周期策略 |
  | --- | --- |
  | `update*() == 0` 且 `output_valid == true` | 本周期已暂存有效 effort（重使能首周期可能为零输出），照常 `commit()` |
  | `update*() == 0` 且 `output_valid == false` | 目标合法已收，当前处于反馈/参考/状态/周期窗口等待，查 `telemetry().issue` |
  | `update*() < 0` | 未配置、非法参数、未启用外部环或计算溢出，记录并处理本轴错误，其余轴继续 |
- 同一电机禁止同时由外部直写 `setCurrent()` / `setTorque()` 与控制器 producer 混用。
- 位置跨度大于 `128 rad` 时内部自动平移 `coordinate_origin_rad_` 保持 `float` 精度，对调用方透明。

## 正文与源码

- [硬件闭环设计说明](../modules/control/motor-control.md) · [调用顺序总览](../modules/call-examples.md)
- [velocity_motor.hpp](../../include/control/velocity_motor.hpp) · [position_motor.hpp](../../include/control/position_motor.hpp) · [motor_common.hpp](../../include/control/motor_common.hpp)
- [motor_control.cpp](../../lib/control/motor_control.cpp)
- [速度闭环样例](../../samples/motor/dji_speed_control/src/main.cpp) · [位置闭环样例](../../samples/motor/dji_position_control/src/main.cpp)

[全部接口参考](README.md) · [文档同步清单](../maintenance.md)
