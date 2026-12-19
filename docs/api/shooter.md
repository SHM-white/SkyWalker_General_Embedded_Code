# 摩擦轮与拨盘发射执行：接口与调用参考

> **定位**：统一管理双摩擦轮与拨盘的独立速度闭环执行器；摩擦轮采用双 `control::VelocityMotor`，拨盘采用**独立 `control::VelocityMotor` 速度环**与三态 `DialControlMode`（无位置环追补），并内建视觉稀疏开火桥接（`feed_hold_ms`）、堵转保护、热量预留与单发事件去重。  
> **头文件 / 命名空间**：`include/robotics/shooter/shooter_executor.hpp`（`skywalker::robotics`）。  
> **Kconfig / 线程边界**：`CONFIG_SKYWALKER_ROBOTICS_SHOOTER=y`（依赖 `SKYWALKER_LIB_ROBOTICS && SKYWALKER_LIB_MOTOR_CONTROL && SKYWALKER_MOTOR_DJI`）；单一云台执行线程拥有状态，不拥有或提交 CAN 总线（正式云台与小 Yaw 共用 CAN1，由应用统一 `commit()`）。  
> **核心单位与约定**：摩擦轮与拨盘速度均为输出轴 rad/s，分度角 rad，射频 Hz，热量为裁判无量纲单位，时间 `now_us`（µs）与超时 ms；`ShooterStatus::shots` 为热量/供弹预留次数，绝不等同于实测出弹数。

## 拨盘三态状态机与视觉桥接

```mermaid
flowchart TD
    Dis["DialControlMode::Disabled<br/>(未使能 / 摩擦未就绪 / 停机 / 复位)"] -->|"allow_feed & 摩擦驻留就绪<br/>& 热量/云台/参考有效"| Coast["DialControlMode::Coasting<br/>(拨盘组已使能，不暂存电流，自然滑停)"]
    Coast -->|"fire_request 或 视觉 feed_hold_ms 内<br/>且 heatAvailable()"| Feed["DialControlMode::FeedVelocity<br/>(VelocityMotor 定速驱动: min(rate×step, limit))"]
    Feed -->|"请求与 feed_hold 均结束<br/>或热量预算耗尽"| Coast
    Feed -->|"持续 >= jam_timeout_ms<br/>位置推进 < dial_tolerance_rad"| Jam["jammed = true<br/>stopFeed(-ETIMEDOUT) → RunState::Blocked"]
    Coast -->|"摩擦失效 / 急停 / 撤权 / 参考丢失"| Dis
    Feed -->|"摩擦失效 / 急停 / 撤权 / 驱动故障"| Dis
    Jam -->|"释放 emergency_stop 并置 clear_estop"| Dis
```

- **输入 / 依赖**：[命令仲裁与后台服务](command.md)、[云台执行器](gimbal.md)、[VelocityMotor 硬件闭环](motor-control.md)、[裁判许可与功率预算](referee.md)
- **消费者**：[双主控应用](application.md)

## 接口契约

### 1. `DialControlMode` 与 `IShooterHeatSource`

```cpp
enum class DialControlMode : std::uint8_t {
    Disabled,
    Coasting,
    FeedVelocity,
};

class IShooterHeatSource {
public:
    virtual ~IShooterHeatSource() = default;
    virtual int sample(ShooterHeatState &out) = 0;
};
```

头文件：[shooter_executor.hpp](../../include/robotics/shooter/shooter_executor.hpp)。

| 拨盘模式 | 控制行为 |
| --- | --- |
| `Disabled` | 拨盘组禁用，重置 `dial_velocity_control_`，清空进行中的请求与保持计时。 |
| `Coasting` | 拨盘组已使能但不暂存电流，电机自然滑停待发；进入时立即 `dial_velocity_control_.reset()` 撤销上一次暂存电流。 |
| `FeedVelocity` | 单发与连发共用同一套速度环驱动：`dial_velocity_control_.update(dial_direction * feed_speed, dt)`，其中 `feed_speed = min(dial_velocity_limit_rad_s_, min(fire_rate_hz, max_fire_rate_hz) * dial_step_rad)`。 |

`IShooterHeatSource::sample()` 返回保留原始测量时间戳的 `ShooterHeatState{heat, limit, cooling_per_s, stamp}`；`-EAGAIN` 表示维持旧缓存年龄不变。

### 2. `ShooterExecutor` 构造与 `begin()`

```cpp
ShooterExecutor(motor::Motor &left, motor::Motor &right, motor::Motor &dial, motor::Group &friction_group, motor::Group &dial_group, const control::VelocityMotor::Config &friction_control, const control::VelocityMotor::Config &dial_control, const Config &config);
int ShooterExecutor::begin();
```

注入左右摩擦轮电机、拨盘电机、两套独立批量组（`friction_group` 与 `dial_group`），以及**两套 `control::VelocityMotor::Config`**（摩擦轮与拨盘均使用速度闭环）。应用须先完成电机 `attach()` 与 `CanBus::start()`，再调用一次 `begin()`（重复调用返回 `-EALREADY`，参数非法返回 `-EINVAL`）。`begin()` 仅配置控制器，不使能电机也不提交 CAN。

### 3. `update()`、`suspend()`、`status()`、`dialVelocityTelemetry()`

```cpp
ShooterStatus ShooterExecutor::update(const ShooterExecutionInputs &inputs, core::TimeUs now_us);
ShooterStatus ShooterExecutor::suspend(core::TimeUs now_us, WaitReason reason, int error = 0);
ShooterStatus ShooterExecutor::status() const;
control::VelocityMotor::Telemetry ShooterExecutor::dialVelocityTelemetry() const;
```

| 机制 | 实际行为与边界 |
| --- | --- |
| 摩擦轮就绪门控 | 左右摩擦轮均需反馈新鲜且转速落入 `±friction_tolerance_rad_s` 并连续保持 **`friction_dwell_ms`**（库默认 `200 ms`，哨兵 `shooterExecutionConfig()` 设为 `150 ms`）后 `friction_ready` 才置 `true`。 |
| 视觉稀疏开火桥接 | 仅当 `command.source == ControlSource::Vision` 时记录最近 `fire_request` 时刻 `feed_request_us_`；若视觉 `fire_requested` 间歇消失，在 **`feed_hold_ms`**（默认 **`120 ms`**，`0` 关闭）窗口内继续维持 `FeedVelocity`，桥接稀疏视觉帧；**手操点击完全不受影响**。 |
| 热量前瞻预留与堵转保护 | `FeedVelocity` 期间按速度环保守减速度 `dial_deceleration_rad_s2_`（取升/降斜率较小值）计算刹停前瞻距离，提前预留即将跨越的每个机械分度（单周期上限 64 次，超限返回 `-ERANGE`）；若在 **`jam_timeout_ms`**（默认 `1500 ms`）内正向推进小于 `dial_tolerance_rad`（默认 `0.03 rad`），锁存 `jammed=true` 并进入 `RunState::Blocked`，须释放急停并置 `clear_estop=true` 解除。 |
| 单发事件去重记账 | 依据 `command.fire_event_id` 单调序号去重：已处理/旧序号不重复计数；在未就绪、恢复中、急停或停机期间到达的新事件直接消费并计入 `rejected_single_events` / `last_rejected_event_id`，绝不缓存重放；就绪态的新 `FireSingle` 计入 `accepted_single_events` / `last_accepted_event_id`，实际驱动由当期与后续 `fire_request` 完成。 |
| 遥测与位置字段语义 | `dialVelocityTelemetry()` 返回拨盘 `VelocityMotor` 只读控制遥测（目标/参考/实测速度、电流输出与 `output_valid`）；`ShooterStatus::dial_target_rad` 仅镜像当前实测位置供遥测兼容，`dial_position_error_rad` **恒为 `0`**，不参与控制。 |

## 调用示例

### 云台周期内更新发射执行器并共享 CAN1 提交

```cpp
const auto shooter_status = shooter.update(shooter_inputs, tick.now_us);
const auto dial_diag = shooter.dialVelocityTelemetry();
// 正式哨兵中：小 Yaw、左右摩擦轮、拨盘共用 CAN1；
// 所有机构完成 update/stage 后由主循环统一提交一次 CAN1。
const auto can1_tx = yaw_bus.commit();
(void)shooter_status;
(void)dial_diag;
(void)can1_tx;
```

## 关键配置参数对比

| 参数（`ShooterExecutor::Config`） | 库默认值 | 哨兵实车（`shooterExecutionConfig()`） | 说明 |
| --- | --- | --- | --- |
| `command_timeout_ms` / `source_timeout_us` | `100` / `100000` | `100` / `100000` | 命令与原始输入有效期 |
| `permission_timeout_ms` / `heat_timeout_ms` / `gimbal_timeout_ms` | `300` / `300` / `100` | `300` / `300` / `100` | 裁判许可、热量、云台状态有效期 |
| `friction_speed_rad_s` / `friction_tolerance_rad_s` | `40` / `2` | `500` / `25.0` | 输出轴直驱目标与 ±5% 容差（rad/s） |
| `friction_dwell_ms` | `200` | `150` | 转速达标连续驻留时间（ms） |
| `feed_hold_ms` | `120` | `120` | 视觉稀疏开火桥接保持窗口（ms，0 关闭） |
| `jam_timeout_ms` | `1500` | `1500` | 供弹无进展堵转判定超时（ms） |
| `dial_step_rad` / `dial_speed_rad_s` | `π/4` / `π/2` | `2π/9` / `20 × 2π/9` | 9 孔拨盘分度与上限转速（输出轴 rad、rad/s） |
| `dial_tolerance_rad` / `dial_phase_tolerance_rad` | `0.03` / `0.03` | `0.03` / `0.03` | 堵转进展与分度相位容差（rad） |
| `heat_per_round` / `max_fire_rate_hz` | `10` / `50` | `10` / `50` | 单发热量预留与射频硬上限 |
| `allow_relative_dial_reseed` | `false` | `false` | 仅无弹台架首次启动允许相对零点；参考丢失后须提供真实 `dial_home_reference` |

## 使用边界

- 正式云台已构造 `ShooterExecutor` 并每周期调用 `update()`，但当前热量与发射许可源按配置可独立开关（`require_heat` / `require_permission`），有载发射前必须确认真实裁判热量与 `dial_home_reference` 来源有效。
- `ShooterStatus::shots` 包含减速前瞻预留计数，绝不可作为裁判真实弹量或视觉 AB 实测出弹反馈。
- `dialMotorConfig()` 的 `reference_slew`（哨兵 `{500, 60} rad/s²`）同时决定起步加速度与热量预留的保守刹停距离，两者均须为正。

## 正文与源码

- [执行器架构](../modules/robotics/executors.md) · [双主控架构](../applications/dual-controller.md) · [云台应用说明](../../applications/sentry_gimbal/README.md)
- [shooter_executor.hpp](../../include/robotics/shooter/shooter_executor.hpp) · [shooter_executor.cpp](../../lib/robotics/shooter_executor.cpp)
- [shooter_profile.hpp](../../include/robotics/vehicle/shooter_profile.hpp) · [发射台架基座](../../samples/robotics/common/shooter_bench.hpp)

[全部接口参考](README.md) · [文档同步清单](../maintenance.md)
