# 摩擦轮与拨盘发射执行器接口参考

`skywalker::robotics::ShooterExecutor` 用三个独立的 `control::VelocityMotor` 分别控制左右摩擦轮和拨盘。单发与连发共用拨盘速度环，停转后不按位置追补。**`ShooterStatus::shots` 统计供弹预留次数，包含减速期间的预留，不能用作实测出弹数。**

## 接入与调用

[头文件](../../include/robotics/shooter/shooter_executor.hpp)定义了执行器、输入、状态和热量源接口。启用 `CONFIG_SKYWALKER_ROBOTICS_SHOOTER=y` 需要满足 [Kconfig 依赖](../../lib/Kconfig) `SKYWALKER_LIB_ROBOTICS && SKYWALKER_LIB_MOTOR_CONTROL && SKYWALKER_MOTOR_DJI`。

由同一个云台执行线程更新执行器并读取状态。应用负责电机挂接、总线启动和提交。执行器不持有 CAN 总线，也不调用 `commit()`。

### 构造与初始化

```cpp
ShooterExecutor(motor::Motor &left, motor::Motor &right, motor::Motor &dial,
                motor::Group &friction_group, motor::Group &dial_group,
                const control::VelocityMotor::Config &friction_control,
                const control::VelocityMotor::Config &dial_control,
                const Config &config);
```

左右摩擦轮共用 `friction_control` 配置，拨盘使用 `dial_control`。将摩擦轮和拨盘分别放入 `friction_group` 和 `dial_group`，以便独立使能和停机。

应用先调用 `CanBus::attach()` 和 `CanBus::start()`，再调用一次 `begin()`。它只校验参数并配置三个控制器，不使能电机。成功返回 `0`，执行器参数校验失败返回 `-EINVAL`，控制器配置失败时返回相应错误。首次调用即使失败，再次调用也会返回 `-EALREADY`。

### 周期接口

```cpp
int begin();
ShooterStatus update(const ShooterExecutionInputs &inputs, core::TimeUs now_us);
ShooterStatus suspend(core::TimeUs now_us, WaitReason reason, int error = 0);
ShooterStatus status() const;
control::VelocityMotor::Telemetry dialVelocityTelemetry() const;
```

| 接口 | 调用约定 |
| --- | --- |
| `update()` | 每周期传入输入快照和微秒时间，返回当期状态。首次调用建立时间基准。时间未递增或间隔超过 `max_cycle_us` 时停机，不追补运动。 |
| `suspend()` | 停止摩擦轮和拨盘，记录等待原因与错误码，返回更新后的状态。 |
| `status()` | 返回最近一次发布的 `ShooterStatus` 副本。 |
| `dialVelocityTelemetry()` | 返回拨盘速度环的目标、参考、实测速度、电流输出和 `output_valid` 等只读遥测。 |

### 哨兵云台调用示例

[云台应用](../../applications/sentry_gimbal/src/gimbal_app.cpp)将小 Yaw、左右摩擦轮和拨盘挂接到 CAN1。各机构完成本周期的输出暂存后，应用统一提交一次 CAN1。以下片段省略其他机构的更新和总线错误处理。

```cpp
const auto shooter_status = shooter_.update(shooter_input, tick.now_us);
const auto dial_diag = shooter_.dialVelocityTelemetry();

// CAN1 上的所有机构均已暂存本周期输出。
const auto can1_tx = yaw_bus_.commit();
(void)shooter_status;
(void)dial_diag;
(void)can1_tx;
```

## 输入与供弹条件

### `ShooterExecutionInputs`

| 输入 | 生效条件与处理 |
| --- | --- |
| `command`、`source_stamp` | 命令和原始输入都须在有效期内。模式须有效且未禁用，`fire_rate_hz` 须为有限非负数。重复读取缓存不能延长原始输入的有效期。 |
| `transport_ready`、`permission` | 传输须就绪。若 `require_permission` 为真，许可还须在有效期内且 `valid`、`enabled` 均为真。条件不满足时停止两组电机。 |
| `allow_feed`、`gimbal` | 供弹须获准且摩擦轮已就绪。若 `require_gimbal` 为真，云台状态还须在有效期内、处于 `RunState::Active` 且 `ready` 为真。 |
| `heat` | 若 `require_heat` 为真，热量数据须在有效期内，三个数值均须有限，且 `heat >= 0`、`limit > 0`、`cooling_per_s >= 0`。数据失效时禁用拨盘。 |
| `dial_home_reference` | 拨盘反馈新鲜但位置参考无效时，可用有效期内的有限归零值重建参考。参考代次改变时，清除旧行程并在当期进入 `Recovering`。 |
| `emergency_stop`、`clear_estop` | 急停时停止两组电机。解除急停后置 `clear_estop = true` 可清除堵转锁存，清除当期仍停机。 |

**当前哨兵应用与接口默认值有差异。** `require_permission`、`require_heat` 和 `require_gimbal` 默认均为 `true`。云台应用将前两项设为 `false`，保留云台检查，由 `cal_.confirmations.shooter_constraints` 设置 `allow_feed`，且未填入 `dial_home_reference`。有载运行前须确认真实裁判许可、热量和拨盘归零参考的来源及有效性。

### 热量源 `IShooterHeatSource`

```cpp
class IShooterHeatSource {
public:
    virtual ~IShooterHeatSource() = default;
    virtual int sample(ShooterHeatState &out) = 0;
};
```

`sample()` 提供 `ShooterHeatState{heat, limit, cooling_per_s, stamp}`。热量和上限采用裁判热量单位，冷却速率按每秒计。`stamp` 保留原始测量时间。返回 `-EAGAIN` 时，沿用旧缓存的时间戳。

## 拨盘状态与供弹请求

左右摩擦轮的速度反馈都须新鲜有效，且相对各自带方向目标的偏差连续 `friction_dwell_ms` 不超过 `friction_tolerance_rad_s`。两个速度环的输出也都有效时，`friction_ready` 才为真。拨盘还须具有有效的位置参考、新鲜且有限的位置和速度反馈，并进入允许输出的 `Active` 状态。

### `DialControlMode` 三态转换

```mermaid
flowchart TD
    Dis["Disabled（拨盘组禁用）"] -->|"供弹条件满足且拨盘允许输出"| Coast["Coasting（自然滑停或待发）"]
    Coast -->|"有请求或处于保持窗口，且首个分度预留成功"| Feed["FeedVelocity（速度环驱动）"]
    Feed -->|"请求与保持均结束，或下一分度预算不足"| Coast
    Coast -->|"供弹条件失效或停机"| Dis
    Feed -->|"供弹条件失效、停机或堵转"| Dis
```

| 模式 | 控制行为 |
| --- | --- |
| `Disabled` | 禁用拨盘组。停止供弹时清除保持计时、进展计时和当前行程预算。 |
| `Coasting` | 拨盘组保持使能。进入时调用 `dial_velocity_control_.reset()` 撤销上次暂存的电流，此后不暂存新电流。 |
| `FeedVelocity` | 调用 `dial_velocity_control_.update(dial_direction * feed_speed, dt)`。输出有效时 `feed.state` 为 `Active`，等待有效输出时为 `Recovering`。 |

`dial_mode` 描述拨盘控制方式，`feed.state` 描述供弹运行状态。堵转时拨盘切到 `Disabled`，同时 `feed.state` 进入 `RunState::Blocked`。

### 视觉保持与速度计算

当模式为 `FireSingle` 或 `FireContinuous` 且 `fire_rate_hz > 0` 时，`fire_request` 成立。只有来自 `ControlSource::Vision` 的有效请求会刷新 `feed_request_us_`。请求中断后，在最近一次视觉请求的 `feed_hold_ms` 窗口内仍可维持驱动请求。设为 `0` 可关闭保持。

手操请求不会刷新计时。判断保持窗口时不再检查当前来源，切换来源也可能沿用尚未到期的视觉计时。保持期间仍按**当期** `fire_rate_hz` 计算速度，射频为零时目标速度也为零。

```text
dial_velocity_limit_rad_s_ = min(dial_speed_rad_s, dial_control.loop.requested_velocity_abs_max_rad_s)
feed_speed = min(dial_velocity_limit_rad_s_, min(fire_rate_hz, max_fire_rate_hz) × dial_step_rad)
```

### 单发事件与预留计数

| 字段 | 语义 |
| --- | --- |
| `fire_event_id`、`last_event_id` | 仅处理非零且按 `sequenceAfter()` 判定为新的序号。重复或旧序号不重复记账。 |
| `accepted_single_events`、`last_accepted_event_id` | 通过就绪检查后，新 `FireSingle` 事件记为接受。记账先于热量预留，不能据此判断拨盘已转动。 |
| `rejected_single_events`、`last_rejected_event_id` | 在未就绪、等待驱动恢复、急停或停机等分支消费的新事件记为拒绝，不排队重放。 |
| `shots`、`reserved_heat` | 每次预留一个分度就递增 `shots`。开启热量检查时，`reserved_heat` 为预测热量超出实测热量的非负差值。关闭检查时仍按每次 `heat_per_round` 累加。 |

事件序号只用于去重记账。拨盘是否驱动由当期请求、视觉保持和供弹条件决定。请勿用 `shots` 代替裁判实际弹量或视觉 AB 实测出弹反馈。

### 热量预留与堵转保护

从 `Coasting` 启动时先预留一个分度。当前位置在分度相位容差内时，按下一个完整分度计算，否则取前方最近的分度。启用热量检查后，预测热量按冷却速率衰减。新的裁判样本可以上调预测值，不能仅凭时间戳更新清除未确认的预留。

进入 `FeedVelocity` 后，执行器取请求速度与实测正向速度中的较大值，按预计刹停距离、一个控制周期的行程和相位容差，逐个预留将跨越的分度。

| 条件 | 处理 |
| --- | --- |
| 预测热量加 `heat_per_round` 超过 `limit` | 首次预留失败时保持 `Coasting`，追加预留失败时退回 `Coasting`。 |
| 单周期前瞻循环需要第 65 次追加预留 | 调用 `suspend()` 停止两组电机，状态记录 `WaitReason::Configuration` 和 `-ERANGE`。启动时的首次预留单独计算。 |
| 正向累计推进达到 `dial_tolerance_rad` | 更新进展位置并重新计时。 |
| 持续 `jam_timeout_ms` 未达到推进阈值 | 锁存 `jammed = true`，停止供弹并记录 `WaitReason::Drive` 和 `-ETIMEDOUT`。解除急停后用 `clear_estop` 清除锁存。 |

## 状态与遥测

| `ShooterStatus` 字段 | 读取约定 |
| --- | --- |
| `friction`、`feed` | 分别报告两组电机的运行状态、就绪标志、等待原因和错误码。`friction.ready` 只表示两个速度环输出有效，供弹还要检查 `friction_ready`。 |
| `dial_busy`、`dial_requested_velocity_rad_s` | 表示拨盘是否处于速度环驱动及其带方向的请求速度。自然滑停时请求速度为零，实际速度仍可能非零。 |
| `dial_feedback_valid`、`dial_position_rad`、`dial_actual_velocity_rad_s` | 仅在反馈有效时更新实测位置与速度。读取前先检查 `dial_feedback_valid`，避免将保留值当作当期测量值。 |
| `dial_target_rad`、`dial_position_error_rad` | 前者仅为兼容遥测而镜像实测位置，后者恒为 `0`。两者均不参与位置控制。 |

## 配置参数

下表对比 `ShooterExecutor::Config` 默认值与[哨兵车型标定](../../include/robotics/vehicle/profiles/sentry.hpp)经 [`shooterExecutionConfig(false, cal_)`](../../include/robotics/vehicle/shooter_profile.hpp) 生成的配置。角度和角速度均以输出轴为准。

| 参数 | 库默认值 | 哨兵配置 | 单位与含义 |
| --- | --- | --- | --- |
| `command_timeout_ms` | `100` | `100` | 命令有效期，ms |
| `source_timeout_us` | `100000` | `100000` | 原始输入和归零参考有效期，µs |
| `permission_timeout_ms` / `heat_timeout_ms` | `300` / `300` | `300` / `300` | 裁判许可与热量有效期，ms |
| `gimbal_timeout_ms` | `100` | `100` | 云台状态有效期，ms |
| `max_cycle_us` | `20000` | `20000` | 最大控制间隔，取值为 1 至 20000 µs |
| `friction_direction` / `dial_direction` | `{1, -1}` / `1` | `{-1, 1}` / `1` | 左右摩擦轮与拨盘方向，各取 ±1 |
| `friction_speed_rad_s` / `friction_tolerance_rad_s` | `40` / `2` | `500` / `25` | 目标速度幅值与就绪容差，rad/s，哨兵容差为 ±5% |
| `friction_dwell_ms` | `200` | `150` | 双轮连续达标时间，ms |
| `feed_hold_ms` | `120` | `120` | 视觉请求保持时间，ms，设为 0 关闭 |
| `jam_timeout_ms` | `1500` | `1500` | 无进展超时，ms |
| `dial_step_rad` / `dial_speed_rad_s` | `π/4` / `π/2` | `2π/9` / `20 × 2π/9` | 分度角（rad）与速度上限（rad/s），哨兵为 9 孔拨盘 |
| `dial_tolerance_rad` / `dial_phase_tolerance_rad` | `0.03` / `0.03` | `0.03` / `0.03` | 进展阈值与相位容差，rad。相位容差须非负且小于半个分度 |
| `heat_per_round` / `max_fire_rate_hz` | `10` / `50` | `10` / `50` | 单次预留热量与射频上限（Hz） |
| `allow_relative_dial_reseed` | `false` | `false` | 仅供无弹台架首次启动使用。已有参考丢失后须提供真实的 `dial_home_reference` |

哨兵 `dialMotorConfig()` 将 `loop.reference_slew` 设为 `{500, 60}` rad/s²。升、降速斜率都须为正。速度环按斜率限制参考速度变化，热量预留取两者中的较小值作为 `dial_deceleration_rad_s2_`。实际刹停距离仍需在无弹条件下标定。

## 相关文档与源码

- 输入与依赖包括[命令仲裁与后台服务](command.md)、[云台执行器](gimbal.md)、[电机速度闭环](motor-control.md)和[裁判许可与功率预算](referee.md)。
- 应用与架构参见[双主控应用](application.md)、[执行器架构](../modules/robotics/executors.md)、[双主控架构](../applications/dual-controller.md)和[云台应用说明](../../applications/sentry_gimbal/README.md)。
- 实现与台架示例见 [shooter_executor.cpp](../../lib/robotics/shooter_executor.cpp) 和 [shooter_bench.hpp](../../samples/robotics/common/shooter_bench.hpp)。

[全部接口参考](README.md) · [文档同步清单](../maintenance.md)
