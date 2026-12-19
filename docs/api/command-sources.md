# 命令来源适配与手动映射

三个运动来源和两种许可来源把接收器数据交给 `CommandManager`。`RcControlAdapter` 维护解锁与档位状态，`ManualCommandMapper` 映射操作意图，`CommandArbiter` 施加限速与许可约束。

| 项目 | 约定 |
| --- | --- |
| 命名空间与构建 | `skywalker::robotics`。内置接收器适配随 `CONFIG_SKYWALKER_COMMAND_SERVICE` 编译，各来源的附加条件见下表 |
| 线程与寿命 | 来源与接收器静态存活。启动线程调用一次 `start()`，后台线程独占 `sample()` 和 `nextOperatorFrame()`。应用线程单独持有 `RcControlAdapter` |
| 数据约定 | 保留原始生产时间戳。常规摇杆和键鼠意图归一化至 `[-1, 1]`，`ShooterSelectable` 另有角速度字段 |

## 职责与关联

- **输入 / 依赖**：[DR16 遥控](remote.md)、[视觉链路](vision.md)、[裁判许可](referee.md)、[双主控板间通信](interboard.md)
- **消费者**：[命令仲裁与后台服务](command.md)、[双主控应用](application.md)

## 接口契约

### `ICommandSource`、`IPermissionSource` 与 `sourceStamp()`

```cpp
virtual SourceRole ICommandSource::role() const = 0;
virtual int ICommandSource::start() = 0;
virtual int ICommandSource::sample(SourceSample &out) = 0;
virtual int ICommandSource::nextOperatorFrame(RemoteState &out);

virtual int IPermissionSource::start() = 0;
virtual int IPermissionSource::sample(std::uint64_t now_ms, RefereeState &out, SourceDiagnostics &diagnostics) = 0;

core::Stamp sourceStamp(const CommandSnapshot &frame, ControlSource source);
```

头文件：[command_source.hpp](../../include/robotics/command/command_source.hpp)。`SourceRole` 固定为 `Operator`、`Aim` 或 `Navigation`，对应 `SourceValue` variant 中的 `RemoteState`、`core::Measurement<AimCommand>` 或 `navigation::Command`。

| 契约项 | 行为与错误语义 |
| --- | --- |
| `sample()` 返回值 | `0`：写入完整样本（即使离线/无效也须完整写出）并替换缓存；`-EAGAIN`：保留上次缓存并记录 `sample_error=-EAGAIN`；其他负值：清空该源有效缓存。role 与 variant 不匹配被 `CommandManager` 视为 `-EINVAL`。 |
| `nextOperatorFrame()` | 可选的完整帧事件队列接口，默认返回 `-ENOTSUP`（仅快照源）。仅 `CommandManager` 后台线程每轮最多消费 32 帧；无新帧返回 `-EAGAIN`；其他错误立即撤销当前鼠标发射意图。 |
| `sourceStamp()` | 按实际选中的 `ControlSource` 取出对应生产时间戳（`Remote/KeyboardMouse` 将遥控毫秒戳转为微秒，离线时置无效、`Vision` 取 `selected_vision.stamp`、`Autonomous` 取导航戳、`LocalBehavior` 取 `decision.local_gimbal_stamp`），绝不借用仲裁时刻。 |

### 内置命令来源：`RemoteSource` / `VisionSource` / `NavigationSource`

```cpp
explicit RemoteSource(communication::RemoteReceiver &receiver);
int RemoteSource::start() override;
int RemoteSource::sample(SourceSample &out) override;
int RemoteSource::nextOperatorFrame(RemoteState &out) override;

explicit VisionSource(communication::vision::VisionReceiver &receiver);
int VisionSource::start() override;
int VisionSource::sample(SourceSample &out) override;

explicit NavigationSource(communication::navigation::NavigationReceiver &receiver);
int NavigationSource::start() override;
int NavigationSource::sample(SourceSample &out) override;
```

头文件：[receiver_sources.hpp](../../include/robotics/command/receiver_sources.hpp)。适配器仅保存接收器引用，不拥有生命周期；**不要在注册前手动启动接收器**，否则 `CommandManager::start()` 透传 `-EALREADY`。

| 适配器 | 固定角色 | 编译条件 | 行为要点 |
| --- | --- | --- | --- |
| `RemoteSource` | `Operator` | `CONFIG_SKYWALKER_REMOTE_RECEIVER` | `sample()` 从快照缓存复制 `RemoteState`。接收器返回 `-EAGAIN` 时，适配器在 `sample_error` 保留该值并返回 `0`。`nextOperatorFrame()` 从遥控接收队列逐帧取出以保留拨杆/鼠标边沿；`dropped_available=true`。 |
| `VisionSource` | `Aim` | `CONFIG_SKYWALKER_VISION_RECEIVER` | 从 `VisionReceiver::snapshot()` 提取原始 `Measurement<AimCommand>` 与 UART/丢包诊断；`dropped_available=true`。 |
| `NavigationSource` | `Navigation` | `CONFIG_SKYWALKER_NAVIGATION_RECEIVER` | 从 `NavigationReceiver`（AA/06 协议）提取 `navigation::Command` 及其原始时间戳与接收诊断，`dropped_available=true`。 |

### 内置许可来源：`RefereePermissionSource` / `InterBoardRefereeSource`

```cpp
explicit RefereePermissionSource(communication::RefereeReceiver &receiver);
int RefereePermissionSource::start() override;
int RefereePermissionSource::sample(std::uint64_t now_ms, RefereeState &out, SourceDiagnostics &diagnostics) override;

explicit InterBoardRefereeSource(communication::InterBoardEndpoint &endpoint);
int InterBoardRefereeSource::start() override;
int InterBoardRefereeSource::sample(std::uint64_t now_ms, RefereeState &out, SourceDiagnostics &diagnostics) override;
void InterBoardRefereeSource::setFrameHandler(communication::RefereeParser::FrameHandler handler, void *context);
```

| 适配器 | 编译条件 | 行为要点 |
| --- | --- | --- |
| `RefereePermissionSource` | `CONFIG_SKYWALKER_REFEREE && CONFIG_SKYWALKER_UART_TRANSPORT` | 适用于单板直连裁判串口；`start()` 调用 `receiver_.start()` 并透传结果。`sample()` 读取 `receiver_.snapshot()`，复制裁判状态、UART 错误、接收状态和丢包计数，`dropped_available=true`。 |
| `InterBoardRefereeSource` | `CONFIG_SKYWALKER_REFEREE && CONFIG_SKYWALKER_INTERBOARD_ENDPOINT` | 正式云台板使用；`endpoint` 须由应用在 `CommandManager::start()` 前先行启动，`start()` 返回 `0` 不重复启停板间线程。`sample()` 每轮最多读取 8 帧，按 `receive_ms - source_age_ms` 更新 `RefereeService`。对端离线或 Boot ID 变化时重置服务。可通过 `setFrameHandler()` 将原始裁判帧转发至 `NavigationReceiver::forwardRefereeFrame()`。 |

### `RcControlAdapter` 与 `defaultRemoteReceiverConfig()`

```cpp
communication::RemoteReceiver::Config defaultRemoteReceiverConfig();
RcControlAdapter();
explicit RcControlAdapter(Config config);
const RcControlState &RcControlAdapter::update(const RemoteState &remote, std::uint64_t now_ms, bool startup_no_action = false);
void RcControlAdapter::withdraw();
bool RcControlAdapter::controlsCentered() const;
bool RcControlAdapter::armReady() const;
std::uint64_t RcControlAdapter::neutralHeldMs() const;
static float RcControlAdapter::normalize(std::int16_t raw);
```

头文件：[rc_control_adapter.hpp](../../include/robotics/command/rc_control_adapter.hpp)。负责遥控解锁、档位状态机（`RcMode::{Safe, Navigation, Manual}`）、自主子模式选择与掉线保持。

| 配置字段（`RcControlAdapter::Config`） | 默认值与语义 |
| --- | --- |
| `input_timeout_ms` | `100` ms，与 `defaultRemoteReceiverConfig()` 的 `offline_timeout_ms=100` 协同；读取缓存不延长租期。 |
| `hold_navigation_on_link_loss` | `true`：已解锁且处于左 `Middle` 导航档失联时置 `navigation_hold=true` 保持导航授权；手动档（左 `Up`）失联立即 `withdraw()` 撤权。 |
| `enable_cruise_switches` | `false`（`GimbalApp` 显式设为 `true`）：左 `Middle` 下由右拨杆选择 `Navigation` / `Cruise` / `CruiseSpin`。 |
| `semantic_startup_unlock` | `false`（云台设为 `true`）。决定一次性快捷解锁资格使用 `startup_no_action` 还是四轴与拨轮均在 ±33 内且满足右拨杆条件。默认自主上电另走独立分支。 |
| `default_auto_on_boot` / `default_boot_autonomous` | `false` / `AutonomousMode::Navigation`（`GimbalApp` 设为 `true` + `Navigation`）：上电未收到有效遥控帧时保持默认自主模式。接收有效帧后，左 `Down` 进入 `Safe`，`Middle` 选择自主模式，`Up` 进入手动档。 |
| `require_right_middle_to_arm` / `allow_auto` / `keyboard_mouse_selectable` | `true` / `false` / `false`；手动档须先经过一次右拨杆中位（`right_neutral_seen_`）才接受小陀螺或发射请求，防止解锁瞬间误触发。 |

默认关闭 `default_auto_on_boot` 时，一次性快捷解锁资格用尽后，需先在安全档归中并满足右拨杆条件，再由左 `Down` 切至 `Middle`。`armReady()` 反映归中基线，`neutralHeldMs()` 为兼容诊断恒返回 `0`，无需等待旧版的 500 ms。

`update()` 返回内部 `RcControlState` 只读引用，调用方应复制到局部变量，不可跨线程保留引用。

### `ManualCommandMapper`

```cpp
explicit ManualCommandMapper(const Config &config);
static float ManualCommandMapper::normalizeChannel(float raw, float range, float deadband);
int ManualCommandMapper::map(const RemoteState &remote, OperatorIntent &out) const;
```

头文件：[manual_command_mapper.hpp](../../include/robotics/command/manual_command_mapper.hpp)。纯值映射器，无 I/O，不自行检查时间戳年龄。

| 配置字段（`ManualCommandMapper::Config`） | 默认值与行为 |
| --- | --- |
| `analog_deadband` / `channel_range` | `0.03f` / `660`；`normalizeChannel()` 先钳制 `raw/range` 再线性去除死区，死区内输出精确 `0`。 |
| `mouse_yaw_scale` / `mouse_pitch_scale` | `0.002f` / `0.002f`（正式云台 `manual_profile.hpp` 覆盖为 `0.08f` / `0.04f`）；`ShooterSelectable` 另用 `mouse_yaw_rate_per_unit=0.002f`、`mouse_pitch_rate_per_unit=0.0016f`。 |
| `input_profile` | 默认 `RemoteInputProfile::KeyboardMouseSelectable`（可选 `PhysicalRemote`、`ShooterSelectable`）。 |
| `merge_keyboard_mouse` | 默认 `false`（正式云台为 `true`）：实车手动档合并键鼠。平移轴优先使用非零摇杆，回中后接收键盘。Yaw 和 Pitch 逐轴比较摇杆与鼠标归一化值的绝对值，取较大者，相等时取摇杆。 |
| `auto_on_up` / `navigation_on_middle` / `cruise_on_middle` | 默认均为 `false`；正式云台通过 `CommandArbiter::Config` 与 `effectiveMapperConfig()` 开启 `navigation_on_middle` 和 `cruise_on_middle`，保持左 `Up` 为手动档。 |

轴向映射约定：`left_y → vx`、`-left_x → vy`、`-right_x → yaw_rate`、`right_y → pitch_rate`；`defaultRemoteReceiverConfig()` 显式设置 `decoder.decode_wheel=true`，正式云台把拨轮用作小陀螺模拟强度调节（而非直接映射 `wz`）。

## 调用示例

### 注册遥控来源与板间裁判回调

示例只展示注册阶段。应用还需启动板间端点，随后调用 `commands.start()`。

```cpp
#include <robotics/command/command_manager.hpp>
#include <robotics/command/rc_control_adapter.hpp>
#include <robotics/command/receiver_sources.hpp>

using namespace skywalker::robotics;

int setupGimbalInputs(CommandManager &commands, RemoteSource &remote_src,
                       InterBoardRefereeSource &referee_src,
                       skywalker::communication::navigation::NavigationReceiver &nav_rx) {
    referee_src.setFrameHandler(
        [](const std::uint8_t *bytes, std::size_t size, void *ctx) {
            auto &rx = *static_cast<skywalker::communication::navigation::NavigationReceiver *>(ctx);
            (void)rx.forwardRefereeFrame(bytes, size);
        },
        &nav_rx);
    const int ret = commands.registerSource(remote_src);
    return ret == 0 ? commands.bindPermissions(referee_src) : ret;
}
```

## 使用边界

- `sample()` 禁止阻塞等待串口或覆盖数据原始生产时间戳。
- `SourceDiagnostics::dropped_available == false` 表示底层不统计丢包数，不可当成“确认零丢包”。
- `RcControlAdapter::withdraw()` 仅应由用户停机、急停或真实输入/链路过期触发，电机或 CAN 恢复状态不可撤销操作员意图。

## 相关文档与源码

- [命令后台服务](../modules/robotics/command-service.md) · [命令三源台架](../../samples/robotics/command_manager/README.md) · [云台应用拨杆说明](../../applications/sentry_gimbal/README.md)
- [command_source.hpp](../../include/robotics/command/command_source.hpp) · [receiver_sources.hpp](../../include/robotics/command/receiver_sources.hpp) · [rc_control_adapter.hpp](../../include/robotics/command/rc_control_adapter.hpp) · [manual_command_mapper.hpp](../../include/robotics/command/manual_command_mapper.hpp)
- [receiver_sources.cpp](../../lib/robotics/receiver_sources.cpp) · [command.cpp](../../lib/robotics/command.cpp)

[全部接口参考](README.md) · [文档同步清单](../maintenance.md)
