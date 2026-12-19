# 命令仲裁与后台服务：接口与调用参考

> **定位**：汇总遥控/视觉/导航来源与裁判许可，按安全状态、新鲜度、外部门控与参考系仲裁输出一致的 `RobotCommand` 快照。  
> **头文件 / 命名空间**：`include/robotics/command/{command_manager,command_arbiter,command_inputs}.hpp`（`skywalker::robotics`）。  
> **Kconfig / 线程边界**：`CONFIG_SKYWALKER_ROBOTICS_COMMAND=y`、`CONFIG_SKYWALKER_COMMAND_SERVICE=y`（默认周期 10 ms、优先级 5、栈 6144 B）；所有公共方法仅限线程上下文（ISR 读返回 `-EWOULDBLOCK`，`setOperatorGate()` 返回 `0` 不写入）；静态寿命，不可停止或重启。  
> **核心单位与约定**：时间 `now_us`（µs）与 `now_ms`（ms）；线速度 m/s、角速度 rad/s、射频 Hz；`setOperatorGate()` 返回单调递增的 **revision** 而非 errno；读取快照不刷新生产时间戳。

## 后台服务与门控流程

```mermaid
flowchart LR
    Src["ICommandSource<br/>(Operator / Aim / Navigation)"] -->|"sample() / nextOperatorFrame()"| Worker["CommandManager 后台线程<br/>(10 ms, 优先级 5)"]
    Perm["IPermissionSource<br/>(可选裁判许可)"] -->|"sample(now_ms)"| Worker
    Exec["云台主控制线程 (1 kHz)"] -->|"setOperatorGate() → revision<br/>setPlantState(pitch, valid)"| Gate["operator_gate_lock_<br/>(自旋锁同批拷贝)"]
    Gate --> Worker
    Worker -->|"observeRemoteFrame() (最多 32 帧)<br/>CommandArbiter::update()"| Snap["CommandSnapshot<br/>(observed + decision + diagnostics)"]
    Snap -->|"current() / snapshot()"| Exec
    Snap -->|"snapshot()"| Obs["遥测与观测读者"]
```

`CommandArbiter` 是纯同步策略核心；`CommandManager` 持有后台线程，在启动前注册静态来源与可选许可源，并按周期采样、消费完整遥控事件队列、仲裁并发布非消费快照。正式双主控中仅云台板（`GimbalApp`）创建 `CommandManager`，底盘板不运行命令仲裁。

- **输入 / 依赖**：[来源适配与手动映射](command-sources.md)
- **消费者**：[双主控应用与执行器](application.md)、[云台执行器](gimbal.md)、[头部惯性适配](inertial.md)、[发射执行器](shooter.md)

## 接口契约

### 1. `CommandManager` 构造与来源注册

```cpp
explicit CommandManager(const Config &config);
[[nodiscard]] int CommandManager::registerSource(ICommandSource &source);
[[nodiscard]] int CommandManager::bindPermissions(IPermissionSource &source);
```

`Config` 是 `CommandArbiter::Config` 的别名。启动前由同一启动线程注册来源：至少需要一个 `SourceRole::Operator`，`Aim` 与 `Navigation` 可选，每个角色至多一个（总容量 3）。`bindPermissions()` 绑定独立的 `IPermissionSource`，不占用运动来源槽。

| 返回值 | 含义 |
| --- | --- |
| `0` | 注册或绑定成功（尚未启动来源）。 |
| `-EWOULDBLOCK` | 在 ISR 上下文调用。 |
| `-EBUSY` | 已尝试过 `start()`。 |
| `-EINVAL` | 非法 `SourceRole`。 |
| `-EEXIST` | 来源对象或角色重复，或已绑定许可源。 |
| `-ENOSPC` | 来源槽已满（超过 3 个）。 |

### 2. `CommandManager::start()`

```cpp
[[nodiscard]] int CommandManager::start();
```

校验仲裁配置与必需的 `Operator` 来源，依次调用已注册来源和已绑定许可源的 `start()`，随后创建后台仲裁线程。每个实例仅可尝试启动一次。

| 返回值 | 含义与边界 |
| --- | --- |
| `0` | 后台线程已创建（不代表输入已在线或已发布首帧）。 |
| `-EWOULDBLOCK` | ISR 调用。 |
| `-EALREADY` | 重复调用 `start()`。 |
| `-EINVAL` | `CommandArbiter::configError()` 非 0，或未注册 `Operator` 来源。 |
| 其他负值 | 透传来源或许可源 `start()` 的错误码；失败时发布 `error != 0` 且全机构 `Disabled` 的失败快照。 |

> **未绑定许可源的实际行为**：不调用 `bindPermissions()` 不会导致 `start()` 返回 `-ENODEV`；未绑定或裁判样本缺失/过期时权限视为未知允许，仅收到新鲜且明确为拒绝的裁判许可才限制对应机构输出。

### 3. `current()` / `snapshot()`

```cpp
int CommandManager::current(RobotCommand &out) const;
int CommandManager::snapshot(CommandSnapshot &out) const;
```

多读者非消费拷贝：`current()` 仅拷贝最终授权的 `decision.command`；`snapshot()` 一次性拷贝 `observed`、`decision` 与四路 `SourceDiagnostics`，保证同帧一致性。

| 返回值 | 含义与边界 |
| --- | --- |
| `0` | 已拷贝最新快照（可能与上次读取序号相同）；**不代表命令为 Active**，须继续检查模式、`decision.error`、原因位与原始时间戳。 |
| `-EAGAIN` | 尚未完成首次发布，`out` 保持不变。 |
| `-EWOULDBLOCK` | ISR 调用，`out` 保持不变。 |

### 4. `setOperatorGate()` / `setRunAllowed()` / `setPlantState()`

```cpp
std::uint32_t CommandManager::setOperatorGate(bool run_allowed, std::uint32_t session = 0, const OperatorSelection &selection = {});
void CommandManager::setRunAllowed(bool run_allowed);
void CommandManager::setPlantState(float pitch_joint_rad, bool pitch_joint_valid);
```

执行线程向后台仲裁线程同步本地授权与机械状态：

| 接口 | 语义与边界 |
| --- | --- |
| `setOperatorGate()` | 在同一自旋锁临界区写入运行意图、解锁会话 `session` 与接受的 `OperatorSelection`，返回当前单调递增的 **revision**（**不是 errno**）。仅当 `run_allowed`、`session`、`selection.valid`、`selection.mode` 或自主行为类别（`Cruise` 与 `CruiseSpin` 归为同一行为类）变化时递增 revision 并更新边界时刻 `boundary_ms`；新遥控帧时间戳变化本身不会推进 revision，避免误撤鼠标手势。ISR 调用返回 `0` 且不写入。 |
| `setRunAllowed()` | 便捷重载，等价于 `setOperatorGate(run_allowed)`。 |
| `setPlantState()` | 推送实测 Pitch 关节角及有效位（与门控共用自旋锁），供本地巡航摆头入口播种；不替代执行器自身闭环与重播种。ISR 调用不写入。 |

当开启 `require_external_run_gate` 时，执行线程应核对 `frame.decision.operator_session == session` 且 `frame.decision.operator_revision == revision`，避免消费授权切换前的旧快照；后台线程消费新遥控事件时若在边界后检测到 `left_switch == Down`，立即锁存安全门控并撤销 `run_allowed`。

### 5. `CommandArbiter` 同步核心与 `effectiveMapperConfig()`

```cpp
explicit CommandArbiter(const Config &config);
[[nodiscard]] int CommandArbiter::configError() const;
[[nodiscard]] CommandDecision CommandArbiter::update(const CommandInputs &inputs);
void CommandArbiter::reset();
int CommandArbiter::observeRemoteFrame(const RemoteState &remote, bool run_allowed, std::uint64_t now_ms);
void CommandArbiter::withdrawMouseShooter();
ManualCommandMapper::Config effectiveMapperConfig(const CommandArbiter::Config &config);
```

同步策略核心，单写入者串行调用，不操作硬件。`update()` 生成候选 `requested` 与经裁判/限幅裁剪的最终 `command`，同时保留 `selected_vision`、`local_gimbal_stamp`、`gimbal_behavior`（`None`/`Hold`/`Scan`/`Track`）及分机构原因位（`chassis_reasons` / `gimbal_reasons` / `shooter_reasons`）。

`observeRemoteFrame()` 供 `CommandManager` 按接收顺序逐帧输入完整遥控事件以驱动 `MouseShooterGesture`；`effectiveMapperConfig()` 为仲裁器与上电启动动作判定生成一致的有效映射配置。

## 调用示例

### 注册三源与板间许可并核对行为版本

```cpp
#include <robotics/command/command_manager.hpp>
#include <robotics/command/receiver_sources.hpp>

using namespace skywalker;

int startCommandService(robotics::CommandManager &manager,
                        robotics::RemoteSource &remote_source,
                        robotics::NavigationSource &nav_source,
                        robotics::VisionSource &vision_source,
                        robotics::InterBoardRefereeSource &referee_source) {
    int ret = manager.registerSource(remote_source);
    if (ret == 0) ret = manager.registerSource(nav_source);
    if (ret == 0) ret = manager.registerSource(vision_source);
    if (ret == 0) ret = manager.bindPermissions(referee_source);
    if (ret == 0) ret = manager.start();
    return ret;
}

void consumeDecision(robotics::CommandManager &manager, bool allowed, std::uint32_t session,
                     const robotics::OperatorSelection &selection) {
    const std::uint32_t rev = manager.setOperatorGate(allowed, session, selection);
    robotics::CommandSnapshot frame{};
    if (manager.snapshot(frame) == 0 && frame.decision.operator_session == session &&
        frame.decision.operator_revision == rev) {
        const auto &cmd = frame.decision.command; // 仅消费最终 command，不消费 requested
        (void)cmd;
    }
}
```

## 默认配置与实车覆盖

| 配置项 | 库默认值（`CommandArbiter::Config`） | 正式云台覆盖（`GimbalApp`） |
| --- | --- | --- |
| 后台调度 Kconfig | `PERIOD_MS=10`、`PRIORITY=5`、`STACK_SIZE=6144` | 同默认 |
| 新鲜度与参考 | `input_timeout_ms=100`、`permission_timeout_ms=300`、`vision_timeout_us=100000`、`navigation_timeout_us=100000`、`expected_vision_reference={1,1}` | 对齐 `cal_.imu.head_reference` |
| 门控与模式 | `require_referee_for_{chassis,gimbal,shooter}=true`、`require_external_run_gate=false`、`allow_auto=true`、`allow_navigation=false`、`enable_cruise=false` | `require_external_run_gate=true`、`require_referee_for_{chassis,gimbal}=false`、`merge_keyboard_mouse=true`、`enable_cruise=true`、`cruise_on_middle=true`、`navigation_on_middle=true`、`allow_auto/allow_navigation` 按 DTS+Kconfig 自动启用 |
| 速度与射频 | `vx/vy=3 m/s`、`wz=6 rad/s`、云台 `yaw=3`/`pitch=2 rad/s`、`requested_fire_rate_hz=15`、`vision_friction_hold_us=3000000`、`keyboard_direction_transition_s=0.2` | 限速取自 `VehicleCalibration::manual`（`vx/vy=1`、`wz=6`、`yaw/pitch=3`）与 `manual_profile.hpp` |
| 人工接管迟滞 | `override_enter_norm=0.15`、`override_exit_norm=0.05`、`override_release_us=200000` | 同默认 |

## 使用边界

- 执行器只能消费 `decision.command`，严禁将未裁剪的 `decision.requested` 送入电机。
- 进入自动模式、切换解锁会话或人工接管释放后，必须等待**新序号**的视觉/导航帧（`WaitNewVision` / `WaitNewNavigation`），旧快照不可跨上下文沿用。
- 时间戳倒退会触发 `ClockRegression` 与 `-ESTALE`；来源离线、Safe 模式与许可撤销返回 `error=0`，须检查各机构模式与原因位。

## 正文与源码

- [命令后台服务设计](../modules/robotics/command-service.md) · [命令与执行恢复](../modules/robotics/command-recovery.md) · [三源台架](../../samples/robotics/command_manager/README.md)
- [command_manager.hpp](../../include/robotics/command/command_manager.hpp) · [command_arbiter.hpp](../../include/robotics/command/command_arbiter.hpp) · [command_inputs.hpp](../../include/robotics/command/command_inputs.hpp)
- [command_manager.cpp](../../lib/robotics/command_manager.cpp) · [RobotCommand 定义](../../include/robotics/messages/command.hpp)

[全部接口参考](README.md) · [文档同步清单](../maintenance.md)
