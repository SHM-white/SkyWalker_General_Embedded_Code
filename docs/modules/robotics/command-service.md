# 注册式命令来源与后台仲裁服务

> **定位**：把多路输入接收器（遥控/键鼠、视觉、导航）与可选裁判许可源统一接入后台采样服务 `CommandManager`，经同步仲裁核 `CommandArbiter` 生成带诊断与版本信息的非消费 `CommandSnapshot`。  
> **权威源码**：[CommandManager](../../../include/robotics/command/command_manager.hpp) · [CommandArbiter](../../../include/robotics/command/command_arbiter.hpp) · [MouseShooterGesture](../../../include/robotics/command/mouse_shooter_gesture.hpp) · [CruiseScan](../../../include/robotics/command/cruise_scan.hpp) · [RcControlAdapter](../../../include/robotics/command/rc_control_adapter.hpp) · [ReceiverSources](../../../include/robotics/command/receiver_sources.hpp)  
> **线程 / 周期 / 协议速率**：`CommandManager` 独立后台线程（默认 `CONFIG_SKYWALKER_COMMAND_PERIOD_MS = 10` ms、栈 `6144` B、优先级 `5`），每轮最多消费 32 条原始遥控帧；`CommandArbiter` 为纯同步单所有者对象。  
> **核心不变量**：`CommandManager` 不操作任何电机或 CAN 总线；`setOperatorGate()` 返回单调递增的 `revision`（版本号，非错误码）；读取 `snapshot()` / `current()` 绝不消费队列事件，也绝不续期来源时间戳。

## 1. 服务架构与数据流

```mermaid
flowchart LR
    subgraph Sources["可注册输入源 (每角色至多 1 个 · 总计 <= 3)"]
        S1["RemoteSource<br/>(Operator · 必选 · 支持 32 帧队列)"]
        S2["VisionSource<br/>(Aim · 可选)"]
        S3["NavigationSource<br/>(Navigation · 可选)"]
    end

    subgraph Perm["可选裁判许可源 (至多 1 个)"]
        P1["InterBoardRefereeSource<br/>(正式云台：消费板间重组 0x0201 帧)"]
        P2["RefereePermissionSource<br/>(独立裁判 UART)"]
    end

    App["应用主线程 (GimbalApp)<br/>setOperatorGate(run, session, selection) -> revision<br/>setPlantState(pitch_joint_rad, valid)"]

    CM["CommandManager 后台线程<br/>(10 ms 周期 · 每轮最多取 32 条遥控队列帧)"]
    ARB["CommandArbiter::update()<br/>同步优先级、手势、巡航与裁判掩码"]
    SNAP["非消费式 CommandSnapshot<br/>(观测输入 + 最终决策 + 来源诊断 + revision)"]

    S1 --> CM
    S2 --> CM
    S3 --> CM
    P1 --> CM
    P2 --> CM
    App --> CM
    CM --> ARB --> SNAP
    SNAP --> Out1["snapshot()：完整观测 + 决策 + 诊断"]
    SNAP --> Out2["current()：仅复制 RobotCommand"]
```

## 2. 操作授权与模式切换状态机

执行线程通过 `RcControlAdapter` 判定遥控解锁、档位切换与掉线保活，再通过 `setOperatorGate(run_allowed, unlock_session, selection)` 在同一自旋锁内将允许状态、会话 ID 与拨杆选择交给 `CommandManager`，并取回单调递增的 **`revision`**（**注意：返回值是行为版本号，不是 `errno`**）。仅当 `run_allowed`、`session`、`selection.valid`、主模式或自主行为类别（巡航 `Cruise` 与 `CruiseSpin` 同类）变化时才递增 `revision`；每帧更新遥控时间戳不会无故递增 `revision`。

```mermaid
stateDiagram-v2
    [*] --> Safe : 默认未授权 (default_auto_on_boot=false)
    [*] --> NavHold : 上电自动入自主 (default_auto_on_boot=true)

    Safe --> Manual : 归中/语义快捷解锁且左拨 Up
    Safe --> Autonomous : 归中/语义快捷解锁且左拨 Middle (需 setupReady)

    Manual --> Autonomous : 左拨切至 Middle (导航 / 巡航 / 巡航小陀螺)
    Autonomous --> Manual : 左拨切回 Up (手动 / 键鼠合并)

    Autonomous --> NavHold : 导航档遥控断流 (navigation_hold 保留授权)
    NavHold --> Autonomous : 遥控恢复且左拨仍为 Middle

    Manual --> Safe : 左拨 Down 急停 / 遥控断流 / 对端离线或 Boot ID 变化
    Autonomous --> Safe : 左拨 Down 急停 / 对端离线或 Boot ID 变化
    NavHold --> Safe : 左拨 Down 急停 / 对端离线或 Boot ID 变化 (withdraw)
```

执行线程读到 `CommandSnapshot` 后，核对 **`(snapshot == 0 && operator_session 匹配 && operator_revision 匹配 && 主模式/自主行为匹配)`** 以拒绝后台线程尚未同步完的旧快照。在同一已授权会话的约 10 ms 同步窗口内，若上一拍云台处于 Active 且无裁判拒绝，`GimbalApp` 可用本地 `GimbalMode::Hold` 平滑过渡，防止云台瞬间失能。

## 3. `CommandArbiter` 内部仲裁、鼠标发射手势与巡航扫描流程

`CommandManager` 每轮先按时间顺序消费至多 32 条原始遥控帧并送入 `CommandArbiter::observeRemoteFrame()`（推进 `MouseShooterGesture` 状态机并拦截界后 `RcSwitch::Down`），再调用 `CommandArbiter::update()` 完成整车三机构同步仲裁：

```mermaid
flowchart TD
    In["CommandInputs<br/>(now_us · 遥控 · 视觉 · 导航 · 裁判 · 外部 Gate · Pitch 实测)"] --> Guard{"配置合法 && 时钟单调 &&<br/>run_allowed && 非 Safe?"}
    Guard -->|"否"| Disable["disable(): 全机构清零<br/>withdrawMouseShooter() / clearVisionShooter()"]
    Guard -->|"是"| ModeBranch{"当前主模式<br/>(OperatorMode)"}

    ModeBranch -->|"Manual (手动 / 键鼠合并)"| KB["ManualCommandMapper<br/>• 键盘 WASD 与摇杆按轴仲裁<br/>• shapeKeyboardMotion() 0.2 s 线性方向过渡<br/>• 鼠标与右摇杆取幅值更大者"]
    KB --> MouseG["MouseShooterGesture (键鼠来源)<br/>• 右键/左键 -> friction_requested<br/>• 单击 -> ClickSingle (2500 ms 窗口)<br/>• 连点间隔 < 500 ms -> RapidContinuous<br/>• 按住 >= 250 ms -> HeldContinuous<br/>• 松键后摩擦轮保持 3000 ms"]

    ModeBranch -->|"Navigation / Auto (自主模式)"| NavStep["底盘仲裁<br/>• Cruise 先清零重建 BodyVelocity(0)<br/>• 有效新导航帧 (<=100 ms & seq > baseline)<br/>  写入 vx/vy (非 Cruise 含 wz) 并限幅"]
    NavStep --> AimCheck{"手动覆盖判定 (仅 Auto 档)<br/>enter >= 0.15 / exit <= 0.05<br/>静默 >= 200 ms 释放?"}
    AimCheck -->|"手动覆盖激活"| OvOut["云台执行手动速率 + ManualOverride<br/>射击走手操逻辑"]
    AimCheck -->|"无覆盖"| VisCheck{"视觉目标校验<br/>valid && fresh(<=100ms) && control_requested<br/>&& reference 匹配 && 有限 && seq > baseline?"}

    VisCheck -->|"通过"| VisTrack["GimbalBehavior::Track<br/>输出 AbsoluteAngle + 限幅后 vel/acc<br/>视觉开火 -> FireContinuous (停火保活 3000 ms)"]
    VisCheck -->|"未通过且无非法/参考错"| CruiseCheck{"cruise_mode (左 Middle 右上/右下)?"}
    VisCheck -->|"InvalidVision / ReferenceMismatch"| HoldOut["GimbalBehavior::Hold (LocalBehavior)<br/>绝不用扫描掩盖故障"]

    CruiseCheck -->|"是"| ScanOut["GimbalBehavior::Scan (CruiseScan)<br/>• head_yaw_rate = cruise_yaw_rate_rad_s<br/>• Pitch 首次以实测角播种，在<br/>  [entry±span] ∩ [min, max] 内匀速折返"]
    CruiseCheck -->|"否"| HoldOut

    MouseG --> RefMask
    OvOut --> RefMask
    VisTrack --> RefMask
    ScanOut --> RefMask
    HoldOut --> RefMask

    RefMask["局部裁判许可掩码 (仅有效明确拒绝才生效)<br/>• 底盘拒绝 -> 速度归零闭环保持 (非 Disabled)<br/>• 云台/发射拒绝 -> 对应命令清零并撤手势<br/>• 云台 Hold/Disabled 时禁止发射 (AimNotControlling)"] --> Out["输出 CommandDecision<br/>(保留 session / revision / local_gimbal_stamp)"]
```

- **解锁会话基线隔离**：当 `in.operator_session` 变化时，仲裁器立即 `clearEntryBaselines()`，强制新会话等待新到达的导航帧与视觉帧（`sequence > baseline && time_us >= entry_us`），绝不复用上一会话残留目标。
- **鼠标手势安全边界**：进入键鼠模式、撤权或发生帧序号回退后，`MouseShooterGesture` 置位 `require_release_ = true`，必须收到一次左键释放帧后才重新接受新点击；`ClickSingle` 携带真实按下帧的 `click_event_id` 与 `click_stamp`，不会因后续仲裁周期重复盖戳。

## 4. 来源接口与内置适配器

- **`ICommandSource`**：固定角色 `Operator`、`Aim` 或 `Navigation`；每角色至多注册 1 个，其中 `Operator` 必选、`Aim` 与 `Navigation` 可选。
- **`IPermissionSource`**：提供裁判输出许可，不与运动来源竞争。**未绑定许可源不会阻止 `CommandManager::start()`**；缺失或过期的裁判许可按未知/放行处理，仅当在 `permission_timeout_ms`（默认 300 ms）内收到明确 `enabled == false` 才施加局部限制。
- 内置适配器定义在[receiver_sources.hpp](../../../include/robotics/command/receiver_sources.hpp)：

| 适配器 | 角色 / 类型 | 适配对象与行为 |
| --- | --- | --- |
| `RemoteSource` | `Operator` (`ICommandSource`) | 适配 `RemoteReceiver`，同时实现 `nextOperatorFrame()` 交付原始帧队列供鼠标手势与安全边沿消费 |
| `VisionSource` | `Aim` (`ICommandSource`) | 适配 `VisionReceiver`，原样透传 `AimCommand` 与本地接收微秒戳 |
| `NavigationSource` | `Navigation` (`ICommandSource`) | 适配 `NavigationReceiver`，原样透传 `VelocityCommand` 与微秒戳 |
| `InterBoardRefereeSource` | `IPermissionSource` | 正式云台使用：从 `InterBoardEndpoint::readRefereeFrame()` 消费底盘转发的原始帧并在本地解码，支持再挂回调转发给导航串口 |
| `RefereePermissionSource` | `IPermissionSource` | 独立台架使用：读取本地 `RefereeReceiver::snapshot()`，不占板间链路 |

> **时间戳规则**：所有适配器保留原始采样戳；`sample()` 返回 `-EAGAIN` 时沿用缓存且不续期时间戳，其他负错误清空缓存并记录在 `SourceDiagnostics.sample_error` 中。

## 5. 初始化与调用示例

注册、绑定与 `start()` 须由启动线程在运行前顺序完成；所有 `CommandManager`、来源适配器、接收器与 `__nocache` DMA 缓冲须具备静态生命周期。全部公开方法均为**线程上下文限定**（ISR 调用 `setOperatorGate()` 不写入且返回 `0`，其他接口返回 `-EWOULDBLOCK`）。

```cpp
#include <robotics/command/receiver_sources.hpp>
#include <robotics/vehicle/manual_profile.hpp>

using namespace skywalker;
using namespace skywalker::robotics;

static communication::AsyncUart::DmaBuffers remote_dma __nocache;
static communication::RemoteReceiver remote(
    DEVICE_DT_GET(DT_ALIAS(remote_uart)), remote_dma, defaultRemoteReceiverConfig());
static RemoteSource operator_source(remote);
static CommandManager manager(vehicle::manualCommandConfig());

int startCommandService() {
    int ret = manager.registerSource(operator_source);
    if (ret == 0)
        ret = manager.start(); // 返回 0 仅表示后台线程已创建，首次发布前 snapshot() 返回 -EAGAIN
    return ret;
}

void executionCycle(bool run_allowed, std::uint32_t session,
                    const OperatorSelection &selection,
                    float pitch_joint_rad, bool pitch_valid) {
    const auto revision = manager.setOperatorGate(run_allowed, session, selection);
    manager.setPlantState(pitch_joint_rad, pitch_valid);

    CommandSnapshot frame{};
    if (manager.snapshot(frame) == 0 &&
        frame.decision.operator_session == session &&
        frame.decision.operator_revision == revision) {
        // 检查 frame.decision.command 与 sourceStamp() 年龄后送入执行器
    }
}
```

若需完全自控采样节拍或编写确定性单元测试，可直接构造单所有者对象 `CommandArbiter`：

```cpp
CommandArbiter arbiter(config);
if (arbiter.configError() < 0)
    return arbiter.configError();

CommandInputs input{};
input.now_us = core::monotonicTimeUs();
input.remote = remote_state;
input.vision = aim_measurement;
input.referee = referee_state;
const CommandDecision decision = arbiter.update(input);
```

## 6. 各工程接入矩阵与 Kconfig

| 工程 | 接入方式 |
| --- | --- |
| `applications/sentry_gimbal` | 注册 `RemoteSource` + `NavigationSource` + `VisionSource`，绑定 `InterBoardRefereeSource`（并转发裁判帧至导航串口）；开启 `merge_keyboard_mouse` 与 `enable_cruise`，每 1 ms 调用 `setOperatorGate()` / `setPlantState()` |
| `applications/sentry_chassis` | **不运行** `CommandManager`，直接消费经 Boot ID 与年龄校验的板间 v4 请求 |
| `samples/robotics/command_manager` | 注册遥控 + 视觉 + 本地裁判三源，用于台架验证 |
| `samples/robotics/command_safety` | 仅注册 `RemoteSource`，验证 Safe / Manual 切换与断流恢复 |

启用后台服务需配置 `CONFIG_SKYWALKER_ROBOTICS_COMMAND=y` 与 `CONFIG_SKYWALKER_COMMAND_SERVICE=y`（默认 `CONFIG_SKYWALKER_COMMAND_PERIOD_MS=10`、`STACK_SIZE=6144`、`PRIORITY=5`）。

[机器人层总览](robotics.md) · [机构执行器](executors.md) · [持续控制与独立恢复](command-recovery.md) · [命令 API](../../api/command.md) · [命令来源 API](../../api/command-sources.md)
