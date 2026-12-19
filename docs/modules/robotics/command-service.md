# 注册式命令来源与后台仲裁服务

命令模块分为两层：**同步仲裁核心 `CommandArbiter`** 与 **后台服务 `CommandManager`**。`CommandManager` 负责管理输入来源与许可源、在后台线程定期采样并调用 `CommandArbiter`，最后发布**非消费式 `CommandSnapshot`**，自身不操作任何执行器或 CAN 总线。

## 1. 服务架构与数据流

```mermaid
flowchart LR
    subgraph Sources["可注册输入源 (每角色至多 1 个)"]
        S1["RemoteSource<br/>(Operator · 必选)"]
        S2["VisionSource<br/>(Aim · 可选)"]
        S3["NavigationSource<br/>(Navigation · 可选)"]
    end

    subgraph Perm["可选裁判许可源"]
        P1["InterBoardRefereeSource<br/>(正式云台：消费板间重组帧)"]
        P2["RefereePermissionSource<br/>(独立裁判 UART)"]
    end

    App["应用主线程 (GimbalApp)<br/>setOperatorGate(run, session, selection) → revision<br/>setPlantState(pitch_rad, valid)"]

    CM["CommandManager 后台线程<br/>(默认 10 ms 周期 · 每轮最多取 32 条遥控队列帧)"]
    ARB["CommandArbiter::update()<br/>同步优先级与新鲜度仲裁"]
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

执行线程通过 `setOperatorGate(run_allowed, unlock_session, selection)` 将本地真实遥控解锁与档位意图发布给 `CommandManager`，并取回单调递增的 **`revision`**（**注意：返回值是版本号，不是错误码**）。只有 `run_allowed`、解锁 `session`、主模式或行为类别发生变化时才推进 `revision`；每帧更新遥控时间戳不会无故递增 `revision`。

```mermaid
stateDiagram-v2
    [*] --> Safe: 上电默认未授权 (require_external_run_gate=true)

    Safe --> Manual: 归中解锁且拨杆进入手动/键鼠档
    Safe --> Autonomous: 归中解锁且进入导航/巡航档 (需 setupReady)

    Manual --> Autonomous: 拨杆切换至导航/巡航档
    Autonomous --> Manual: 拨杆切回手动/键鼠档

    Autonomous --> NavHold: 已获权导航档下遥控断流\n(navigation_hold 保持自主选择)
    NavHold --> Autonomous: 遥控恢复且仍为导航档

    Manual --> Safe: 左拨 Down 急停 / 遥控断流 / 对端离线或 Boot ID 变化
    Autonomous --> Safe: 左拨 Down 急停 / 对端离线或 Boot ID 变化
    NavHold --> Safe: 对端离线或 Boot ID 变化 (withdraw)
```

执行线程读到 `CommandSnapshot` 后，通过核对 **`(snapshot 成功 && session 匹配 && revision 匹配 && 主模式/自主行为匹配)`** 来拒绝异步线程尚未同步完的旧决策；在约 10 ms 的跨线程同步窗口内，若仍获权且上轮为 Active，云台可用本地 `Hold` 平滑过渡，避免 J4310 瞬间失能。

## 3. 来源接口与内置适配器

- **`ICommandSource`**：固定角色为 `Operator`、`Aim` 或 `Navigation`。一个 `CommandManager` 最多注册 3 个输入源（每角色至多 1 个），`Operator` 必选，`Aim` / `Navigation` 可选。
- **`IPermissionSource`**：独立提供裁判输出许可，不与运动目标竞争。**未绑定许可源不会导致 `start()` 失败**；运行期缺失或过期的许可不会伪装成明确拒绝，仅有效拒绝才会触发限制。
- 内置适配器位于 [receiver_sources.hpp](../../../include/robotics/command/receiver_sources.hpp)：
  - `RemoteSource`：适配 `RemoteReceiver`，并实现 `nextOperatorFrame()` 逐帧交付原始遥控/鼠标边沿事件（worker 每轮最多消费 32 帧，先按边界处理 Safe 与鼠标发射边沿，再执行仲裁）。
  - `VisionSource`：适配 `VisionReceiver` 的 Aim Measurement。
  - `NavigationSource`：适配 `NavigationReceiver` 的自主运动命令。
  - `InterBoardRefereeSource`：云台端消费经板间 Endpoint 重组的裁判原始帧，不占本地 UART。
  - `RefereePermissionSource`：在后台 worker 轮询本地 `RefereeReceiver::poll()`。

> **时间戳规则**：所有适配器原样传递原始采样时间戳；`sample()` 返回 `-EAGAIN` 时保留上次缓存，其他错误使缓存失效并写入诊断字段。读取 `snapshot()` / `current()` 绝不消费队列边沿，也绝不续期来源时间戳。

## 4. 初始化与典型调用

注册、绑定和 `start()` 必须由启动线程在运行前顺序完成，所有 `manager`、来源、接收器与 DMA 缓冲区需具备静态或同等长期生命周期。所有接口仅限线程上下文调用，**禁止在 ISR 中调用**（ISR 调用 `setOperatorGate()` 不写入且返回 0）。

```cpp
#include <robotics/command/receiver_sources.hpp>
#include <robotics/vehicle/manual_profile.hpp>

using namespace skywalker;
using namespace skywalker::robotics;

static communication::AsyncUart::DmaBuffers remote_dma __nocache;
static communication::RemoteReceiver remote(
    DEVICE_DT_GET(DT_ALIAS(remote_uart)), remote_dma, {});
static RemoteSource operator_source(remote);
static CommandManager manager(vehicle::manualCommandConfig());

int startCommandService() {
    int ret = manager.registerSource(operator_source);
    if (ret == 0) ret = manager.start();
    return ret;  // 返回 0 仅表示后台线程已创建，首次发布前 snapshot() 返回 -EAGAIN
}

void executionCycle(bool run_allowed, std::uint32_t unlock_session,
                    const OperatorSelection &selection,
                    float pitch_joint_rad, bool pitch_valid) {
    const auto revision = manager.setOperatorGate(
        run_allowed, unlock_session, selection);
    manager.setPlantState(pitch_joint_rad, pitch_valid);  // 供巡航摆头播种

    CommandSnapshot frame{};
    if (manager.snapshot(frame) == 0) {
        // 核对 frame.decision 的 session / revision，以及 command 与 sourceStamp 年龄
    }
}
```

需要自行控制采集线程与周期时，可直接实例化单写入者对象 `CommandArbiter`：

```cpp
CommandArbiter arbiter(config);
if (arbiter.configError() < 0) {
    // 阻止启动并记录配置错误
}
CommandInputs input{};
input.now_us = core::monotonicTimeUs();
input.remote = remote_state;
input.vision = aim_measurement;
input.referee = referee_state;
const CommandDecision decision = arbiter.update(input);
```

## 5. 各工程接入与 Kconfig 开关

| 工程 | 接入方式 |
| --- | --- |
| `applications/sentry_gimbal` | 注册 `RemoteSource` + 可选 `VisionSource` / `NavigationSource`，绑定 `InterBoardRefereeSource`；在 `manualCommandConfig()` 之上覆盖裁判许可、视觉与巡航策略，每周期调用 `setOperatorGate()` |
| `applications/sentry_chassis` | **不运行** `CommandManager`，直接消费经 Boot ID 与年龄校验的板间运动请求 |
| `samples/robotics/command_manager` | 注册遥控 + 视觉 + 本地裁判三源，用于台架验证 |
| `samples/robotics/command_safety` | 仅注册 `RemoteSource`，用于验证 Safe/Manual 与断流恢复 |

启用后台服务需开启 `SKYWALKER_ROBOTICS_COMMAND` 与 `SKYWALKER_COMMAND_SERVICE`（默认周期 `SKYWALKER_COMMAND_PERIOD_MS = 10`）；仅观察 IMU 或单轴机械测试的工程无需开启。

相关文档：[机器人模块总览](robotics.md) · [机构执行器](executors.md) · [持续控制与独立恢复](command-recovery.md) · [命令 API 手册](../../api/command.md)
