# 云台单轴与本地执行：接口与调用参考

> **定位**：封装云台机械单轴限位/目标会话（`GimbalAxis`）与双轴执行调度（`GimbalExecutor`），独立计算 Yaw/Pitch 力矩或电流暂存，由应用统一提交物理 CAN 总线。  
> **头文件 / 命名空间**：`include/robotics/gimbal/{gimbal_axis,gimbal_executor}.hpp`（`skywalker::robotics`）。  
> **Kconfig / 线程边界**：`CONFIG_SKYWALKER_ROBOTICS_GIMBAL=y`（依赖 `SKYWALKER_LIB_ROBOTICS && SKYWALKER_LIB_MOTOR_CONTROL`）；单一执行线程拥有全部状态，电机对象与 `motor::Group` 须长于执行器寿命，执行器不拥有、不启动、不提交任何 CAN 控制器。  
> **核心单位与约定**：角度 rad（编码器坐标）、角速度 rad/s、加速度 rad/s²、时间 `now_us`（µs）与 `dt_s`（s）；两轴反馈与数学有效性各自独立，单轴缺反馈仅作废本轴输出，不阻塞另一轴。

## 生命周期与每周期执行路由

```mermaid
flowchart TD
    Init["应用 attach 电机并 CanBus::start()"] --> Begin["GimbalExecutor::begin()<br/>校验并配置两轴 PositionMotor（不使能）"]
    Begin --> Tick["周期调用 GimbalExecutor::update(inputs, now_us)"]
    Tick --> Gate{"transport_ready & 命令/来源/许可新鲜<br/>& 非急停 & dt <= max_cycle_us？"}
    Gate -->|"否"| Susp["withdraw() / suspend()<br/>禁用 Group、丢弃累计目标与历史"]
    Gate -->|"是"| RouteY{"Yaw 目标通道优先级"}
    RouteY -->|"yaw_direct.valid"| YDir["GimbalAxis::updateExternalVelocity()"]
    RouteY -->|"yaw_trajectory 有效且新鲜"| YTraj["GimbalAxis::updateTrajectory()"]
    RouteY -->|"常规命令"| YCmd["GimbalAxis::update(AxisCommand)"]
    Gate -->|"是"| RouteP{"Pitch 目标通道"}
    RouteP -->|"pitch_direct.valid"| PDir["GimbalAxis::updateExternalVelocity()"]
    RouteP -->|"常规命令"| PCmd["GimbalAxis::update(AxisCommand)"]
    YDir --> Commit["应用统一调用 yaw_bus.commit() / pitch_bus.commit()"]
    YTraj --> Commit
    YCmd --> Commit
    PDir --> Commit
    PCmd --> Commit
    Susp --> Commit
```

- **输入 / 依赖**：[PositionMotor 硬件闭环](motor-control.md)、[命令仲裁与后台服务](command.md)
- **消费者**：[双主控应用](application.md)、[头部惯性适配](inertial.md)、[双 Yaw 分配](big-yaw.md)、[发射执行](shooter.md)

## 接口契约

### 1. `GimbalAxis` 生命周期与查询

```cpp
GimbalAxis(motor::Motor &drive, const control::PositionMotor::Config &position_config, const GimbalAxisConfig &config);
int GimbalAxis::validate() const;
int GimbalAxis::begin();
GimbalAxis::Status GimbalAxis::poll(std::uint64_t now_ms);
int GimbalAxis::reset();
void GimbalAxis::withdraw();
int GimbalAxis::reseedTargetFromFeedback();
```

头文件：[gimbal_axis.hpp](../../include/robotics/gimbal/gimbal_axis.hpp)。管理 `AxisTopology::{Continuous, Limited}` 机械范围、`AxisReferenceInit::{Preserve, CalibratedFeedback}` 参考初始化、可选超前角保护 `max_lead_rad` 及 `PositionMotor` 闭环实例。

| 接口 | 语义与边界 |
| --- | --- |
| `begin()` | 在 `CanBus::start()` 后配置底层 `PositionMotor`，绝不自动使能电机。 |
| `poll(now_ms)` | 观测电机快照健康度与参考准备状态，返回 `Status{feedback_healthy, error}`；仅在显式配置 `CalibratedFeedback` 且轴禁用时允许重播种有限轴参考。 |
| `reset()` | 从新鲜反馈重置控制历史与软件目标角，绝不重定义驱动编码器原点。 |
| `withdraw()` | 显式撤权：清空累计目标、控制历史与暂存输出，下次 Rate/Hold 会话从实测重新播种，不残留延迟动作。 |
| `reseedTargetFromFeedback()` | 丢弃累计超前角并用当前新鲜反馈重新播种软件目标（如越过制动包络或进入扫描时）。返回 `0`、`-EACCES`（未配置）、`-EAGAIN`（反馈暂不可用）、`-ENODATA`（无参考）或 `-EINVAL`。 |

### 2. `GimbalAxis` 周期更新与诊断

```cpp
int GimbalAxis::update(const AxisCommand &command, SafetyAction action, float dt_s);
int GimbalAxis::updateRate(float rate_rad_s, float dt_s);
int GimbalAxis::updateTrajectory(const GimbalJointTrajectory &trajectory, SafetyAction action, float dt_s);
int GimbalAxis::updateExternalVelocity(const control::PositionMotor::ExternalVelocityInput &input, bool limit_clamped, SafetyAction action, float dt_s);
double GimbalAxis::targetAngleRad() const;
control::PositionMotor::Telemetry GimbalAxis::telemetry() const;
const GimbalAxis::TargetStatus &GimbalAxis::targetStatus() const;
```

| 通道 | 适用场景与行为 |
| --- | --- |
| `update()` / `updateRate()` | 常规位置/速率/保持模式；`AxisCommand::use_rate_reference` 请求把实际积分参考速度送入位置环速度前馈（仅 Active + Rate 且未被软限位/超前角截断时生效，结果见 `TargetStatus::reference_accepted`）；`restart_rate_session` 丢弃旧目标从实测播种，本周期不积分不前馈（原因记录于 `AxisRestartReason`）。 |
| `updateTrajectory()` | 消费双 Yaw 分配器输出的编码器坐标绝对轨迹 `GimbalJointTrajectory{valid, position_rad, rate_rad_s, acceleration_rad_s2, stamp}`；不做速率积分，施加软限位与可选超前保护，被拒周期不会遗留延迟目标债务。 |
| `updateExternalVelocity()` | 直接驱动 `PositionMotor::updateExternalVelocity()`（例如头部 CAN IMU 视觉外环直驱速度内环），绕过编码器位置外环。 |

### 3. `GimbalExecutor` 构造、`begin()`、`update()`、`suspend()`

```cpp
GimbalExecutor(motor::Motor &yaw_drive, motor::Motor &pitch_drive, motor::Group &group, const control::PositionMotor::Config &yaw_motor, const GimbalAxisConfig &yaw_axis, const control::PositionMotor::Config &pitch_motor, const GimbalAxisConfig &pitch_axis, const Config &config);
[[nodiscard]] int GimbalExecutor::begin();
RunStatus GimbalExecutor::update(const GimbalExecutionInputs &inputs, core::TimeUs now_us);
RunStatus GimbalExecutor::suspend(core::TimeUs now_us, WaitReason reason, int error = 0, bool blocked = false);
```

头文件：[gimbal_executor.hpp](../../include/robotics/gimbal/gimbal_executor.hpp)。`GimbalExecutionInputs` 汇总单周期所有执行输入：

| 输入字段 | 含义与边界 |
| --- | --- |
| `command` / `source_stamp` / `permission` | 仲裁命令、原始来源生产时间戳与裁判许可；三者分别检查超时（默认 `command_timeout_ms=100`、`source_timeout_us=100000`、`permission_timeout_ms=300`、`max_cycle_us=20000`）。 |
| `yaw_direct` / `pitch_direct` | `DirectAxisCommand{valid, limit_clamped, ExternalVelocityInput}`；有效时走 `updateExternalVelocity()` 直驱路径（优先级高于 `yaw_trajectory` 与常规 `command`）。 |
| `yaw_trajectory` | 分配器产生的小 Yaw 编码器轨迹；有效且新鲜时本周期接管 Yaw 目标，Pitch 保持常规或 `pitch_direct` 通道。 |
| `yaw_output_valid` / `pitch_output_valid` | 独立声明两轴数学输入是否完整；单轴为 `false` 仅作废该轴暂存输出。 |
| `yaw_use_rate_reference` / `pitch_use_rate_reference` | 视觉 Rate 桥接前馈开关；默认 `false`。 |
| `yaw_restart_rate_session` / `pitch_restart_rate_session` | 来源切换或恢复时重建对应轴 Rate 会话；重启事件内部锁存至对应轴实际执行输出才消费。 |
| `transport_ready` / `emergency_stop` / `clear_estop` | 总线就绪与急停控制；须先释放 `emergency_stop` 再置位 `clear_estop` 清除锁存。 |

### 4. `GimbalExecutor` 诊断与重播种接口

```cpp
double GimbalExecutor::yawTargetRad() const;
double GimbalExecutor::pitchTargetRad() const;
control::PositionMotor::Telemetry GimbalExecutor::yawTelemetry() const;
control::PositionMotor::Telemetry GimbalExecutor::pitchTelemetry() const;
int GimbalExecutor::reseedYawTarget();
int GimbalExecutor::reseedPitchTarget();
const GimbalAxis::TargetStatus &GimbalExecutor::yawTargetDiagnostics() const;
const GimbalAxis::TargetStatus &GimbalExecutor::pitchTargetDiagnostics() const;
const RunStatus &GimbalExecutor::status() const;
```

上述只读查询与重播种方法仅限执行线程调用。

## 调用示例

### 双轴执行与跨物理 CAN 统一提交

```cpp
const auto status = gimbal.update(gimbal_inputs, tick.now_us);
// 正式哨兵中：小 Yaw 与发射机构共用 CAN1，Pitch 独占 CAN2。
// 所有机构完成 stage 后，每条已启动物理总线各提交一次。
const auto yaw_tx = yaw_bus.commit();
const auto pitch_tx = pitch_bus.commit();
(void)status;
(void)yaw_tx;
(void)pitch_tx;
```

## 配置与使用边界

- **机械限位与世界坐标**：世界姿态目标须先经 [头部惯性适配](inertial.md) 或 [双 Yaw 分配](big-yaw.md) 转换，不可直接把世界角写入编码器轴。
- **标定确认**：默认 `kSentryCalibration.confirmations.connections` 为 `true`，但实车更换机构、重新装机或变更零点后仍须在台架复测小 Yaw 端点与 Pitch 限位。
- **`reset()` 与电机恢复**：`reset()` / `reseed*Target()` 只重置软件控制目标，绝不改写底层编码器零点；软件停止状态不可替代物理停转测量。

## 正文与源码

- [执行器架构](../modules/robotics/executors.md) · [单轴云台样例](../../samples/robotics/gimbal_control/README.md)
- [gimbal_axis.hpp](../../include/robotics/gimbal/gimbal_axis.hpp) · [gimbal_executor.hpp](../../include/robotics/gimbal/gimbal_executor.hpp)
- [gimbal_axis.cpp](../../lib/robotics/gimbal_axis.cpp) · [gimbal_executor.cpp](../../lib/robotics/gimbal_executor.cpp)

[全部接口参考](README.md) · [文档同步清单](../maintenance.md)
