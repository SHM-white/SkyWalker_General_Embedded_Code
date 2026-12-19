# 公共电机模型：Motor、CanBus 与 Group

`Motor` 管一根轴的意图、反馈和命令，`CanBus` 管一条物理 CAN，`Group` 对固定成员批量启停。

每总线一个 I/O 线程，应用线程更新全部轴后每周期发布一次。时戳与超时用 ms，输出轴用 rad、rad/s，DJI 用 A，DM 用 N·m。

运行请求、实际激活、命令有效性和位置参考相互独立。单轴故障不会通过 `Group` 传播。

**源码**　[Motor](../../../include/drivers/motor/motor.hpp) · [状态与命令实现](../../../drivers/motor/motor.cpp) · [CanBus](../../../include/drivers/motor/can_bus.hpp) · [收发实现](../../../drivers/motor/can_bus.cpp) · [Group](../../../drivers/motor/group.cpp)

## 从装配到发布

启用 `CONFIG_CAN`、`CONFIG_SKYWALKER_DRIVER_MOTOR` 和所需的 `CONFIG_SKYWALKER_MOTOR_DJI` / `CONFIG_SKYWALKER_MOTOR_DM`。让总线、电机和绑定的控制器在工作线程与回调存续期间一直有效。

| 阶段 | 公开入口 | 调用约定 |
| --- | --- | --- |
| 注册 | `bus.attach(a, b, ...)` → `bus.start()` | 仅 `Unstarted` 可注册。批量注册先检查再写入。启动时校验配置、ID 和设备所有权，安装过滤器并启动线程 |
| 配置 | `axis.info()` · [控制器](../control/motor-control.md)的 `configure()` | 读取能力、限幅和时序。绑定控制器后由它独占目标写入 |
| 启停 | `axis.enable()` / `axis.disable()` | 总线启动后调用，返回 `int`。保存持续意图，异步执行 |
| 批量 | [`Group`](../../../include/drivers/motor/group.hpp) 的 `enable()` / `disable()` / `status()` | 可跨总线。启用遍历全部成员并返回首个错误，无回滚。停用返回 `void`。统计成员、请求、激活、反馈不新鲜和故障数 |
| 写目标 | `setCurrent`、`setTorque`、`setMit`、`setVelocity`、`setPositionVelocity` | 合法写入覆盖上次目标，离线也可接收。失败不会自动撤销旧直接目标 |
| 作废计算 | `invalidateComputedEffort()` | 使已暂存的计算输出失效，保留运行意图。绑定后由控制器处理 |
| 读反馈 | `snapshot()` / `active()` | 快照在读取时重算新鲜度。`active()` 要求已请求、`Active`、允许输出且反馈新鲜，无法证明命令仍有效 |
| 恢复坐标 | `reseedPosition(known_rad)` | 需要新鲜反馈和已知连续坐标。更新参考、作废已暂存的计算输出 |
| 发布与追踪 | `bus.commit()` / `bus.status()` | 读取 `CommitResult{error, sequence}`，再用 `last_tx` 和 `last_recovery` 排查实际传输 |

## MotorState 逐轴状态机与恢复路径

`enable()` 可在首帧之前调用。图中列出常见状态变化。`DriveFault` 对应 `Fault`。`UnexpectedDisabled` 记录在 `last_fault`，状态转为 `Disabled`。普通命令过期只影响可发输出。

```mermaid
stateDiagram-v2
    state "Offline（无可用反馈或通信中断）" as Offline
    state "Disabled（未激活）" as Disabled
    state "Enabling（DM 等待确认）" as Enabling
    state "Active（允许输出）" as Active
    state "Fault（DM 故障）" as Fault
    [*] --> Offline
    Offline --> Disabled : 未请求运行且收到正常反馈
    Offline --> Enabling : DM 已请求运行并到达重试时间
    Disabled --> Enabling : DM 发起 Enable
    Offline --> Active : DJI 已请求且反馈新鲜
    Disabled --> Active : DJI 已请求且反馈新鲜
    Enabling --> Active : Enable 发送完成后收到 Enabled
    Active --> Fault : 收到驱动故障
    Enabling --> Fault : 收到驱动故障
    Fault --> Fault : 仍请求运行且故障新鲜时重试清错
    Fault --> Disabled : ClearError 后确认 Disabled
    Fault --> Enabling : 仍请求运行且故障反馈已过期
    Enabling --> Offline : 尝试超时且反馈过期
    Enabling --> Disabled : 尝试超时且反馈正常或用户取消
    Active --> Offline : 反馈超时或总线恢复
    Active --> Disabled : 用户取消运行且反馈新鲜，或 DM 超过宽限期后意外失能
    note right of Fault
        disable() 取消清错和重试
        保留故障状态直到收到正常反馈
    end note
```

- **自动恢复**。只要 `enabled_requested` 为真，DJI 在新鲜反馈到达后可直接激活，DM 按[协议握手](motor-dm.md)重试。`last_fault` 保留历史，判断当前状态看 `state` 和 `feedback_fresh`。
- **用户停止**。意图从真变假时，`disable()` 作废旧命令、取消握手、安排停止。反馈过期时可回到 `Offline`。已停时重复调用不会清掉停用后写入的新目标。
- **总线故障**。TX 错误、控制器异常或 RX 溢出可让整条 CAN 进入 `Recovering`。I/O 线程保存恢复现场，等待在途回调结束，重启并确认控制器可用，再按原写入时间检查最新发布。

## 四个代次与 CanBus::commit() 发布流程

```mermaid
flowchart LR
    G["Group.enable() / disable()<br/>只逐个调用成员"] --> A["轴 A 的运行意图"]
    G --> B["轴 B 的运行意图"]
    S["一次 snapshot()<br/>反馈 + enable_generation"] --> C["按本轴反馈计算 A / N·m"]
    R["reference_generation 变化<br/>位置控制器重建历史"] --> C
    C --> W["setter 携带 sampled.enable_generation<br/>写入 revision 和 written_ms"]
    D["disable() 推进 cancellation<br/>撤销旧目标"] --> W
    W --> P["CanBus::commit()<br/>复制全总线暂存槽并发布 sequence"]
    P --> I["I/O 按发送单元捕获候选<br/>同批命令 + 各轴状态"]
    A --> I
    B --> I
    H["protocol_generation<br/>隔离旧握手和回调"] --> I
    I --> Q{"逐轴检查意图、状态、年龄<br/>取消代次及计算依据"}
    Q -->|"有效"| M["编码本轴目标"]
    Q -->|"无效"| N["DJI 本槽为零<br/>DM 中性帧或跳过"]
    M --> L["提交前锁内复查状态与代次"]
    N --> L
    L -->|"条件变化"| I
    L -->|"通过"| T["锁外 can_send(K_NO_WAIT)<br/>通过 last_tx 观测结果"]
```

| 代次 | 推进时机 | 谁检查 |
| --- | --- | --- |
| `cancellation_generation` | 用户取消运行请求 | 暂存时记录，构帧时拒绝取消前的命令 |
| `protocol_generation` | 新协议尝试、取消、超时及通信异常等 | I/O 线程匹配候选与握手完成事件，迟到确认不能恢复旧请求 |
| `enable_generation` | 本轴每次实际进入 `Active` | 计算输出须匹配采样时的激活代次，且 `revision` 高于已作废版本 |
| `reference_generation` | 可信连续位置失效或成功重设 | 位置控制器比较快照并重建历史。它没有作为独立参数传给 CAN setter |

例如，采样时为第 7 次激活，计算结束时电机已经第 8 次激活。传入 7 才能让发送端丢弃旧结果。重新采样后给旧结果填 8 会绕过这一检查。未绑定控制器的反馈计算可按下例写入。

```cpp
const auto sampled = axis.snapshot();
if (!sampled.feedback_fresh || !sampled.output_permitted ||
    !(sampled.feedback.valid & skywalker::motor::FeedbackVelocity))
    return axis.invalidateComputedEffort();
const float current_a = calculate(sampled.feedback);  // 应用提供计算函数
return axis.setCurrent(current_a, sampled.enable_generation);
```

直接电流或力矩目标用单参数重载。它们可跨自动恢复继续生效，仍受运行意图、取消代次、反馈和命令年龄约束。应用应串行安排参考重设与闭环计算。

## 共享总线的发布规则

| 场景 | 处理方式 |
| --- | --- |
| 多轴、多线程 | 同一物理 CAN 只建一个 `CanBus`。协调全部 setter / update 和一次 commit，逐轴复制期间避免其他写者插入。不同总线可独立调度 |
| 混合拓扑 | 禁止 TX 与 RX ID 冲突。相同 TX 只允许 [DJI 不同槽](motor-dji.md)，相同 RX 只允许 [DM 不同帧内 ID](motor-dm.md) |
| 新批次到达 | `Running`、`Recovering` 都接受发布。未发完的批次可被覆盖，计入 `superseded_batches`。成功仅确认发布 |
| 命令过期 | `written_ms` 来自写入，重复 commit 无法续期。DJI 清该槽，已激活的 DM 尝试中性输出。收到有效新目标后可继续 |
| 追踪单帧 | 目标帧携带发布序号。`SafeOutput`、`Enable`、`Probe`、`ClearFault` 的序号为 0，结合 `last_tx.purpose`、`can_id`、`error` 判断 |

[`Timing`](../../../include/drivers/motor/motor_types.hpp) 四项都须大于零。年龄等于上限仍有效。应用应让目标更新间隔短于命令超时，另为调度抖动留余量。

| 默认值（ms） | `feedback_timeout_ms` | `command_timeout_ms` | `enable_timeout_ms` | `retry_interval_ms` |
| --- | ---: | ---: | ---: | ---: |
| DJI | 20 | 10 | 100 | 100 |
| DM J4310 | 50 | 20 | 3000 | 100 |

| 配置来源 | 参数 | 默认值 |
| --- | --- | --- |
| `BusOptions` | `tx_timeout_ms` / `recovery_retry_ms` | 2 ms / 100 ms |
| [Kconfig](../../../drivers/motor/Kconfig) | 总线数 / 每总线轴数 / 每组成员数上限 | 3 / 16 / 16 |
| Kconfig | 每总线 RX 队列深度 / I/O 线程栈 / 优先级 | 32 / 3072 B / 5 |

## 停止进度与错误定位

读取 `snapshot().stop` 的 `request_generation`、`progress` 和 `tx_error`。在途帧可能已经交给硬件，机械停稳需另看实际测量。

| `StopProgress` | 观测含义 |
| --- | --- |
| `None` | 无当前停止报告，重新请求运行时清空 |
| `Pending` | 启动时或取消运行后等待安全帧 |
| `TxComplete` | 对应停止帧 TX 成功。DJI 到此为止 |
| `DriveConfirmed` | DM 在停止 TX 完成之后回报 `Disabled` |
| `Unreachable` | DM 从首次停止 TX 完成起超过协议等待上限仍未确认，可继续重试 |

### 按返回值排查

| 返回值 | 优先检查 |
| --- | --- |
| `-EACCES` | 启停或发布时总线未启动，注册时总线已离开 `Unstarted`，或写入者身份不匹配 |
| `-EALREADY` / `-EBUSY` | 重复注册、重复启动 / 控制器或目标写入权已被占用 |
| `-ENODEV` / `-EADDRINUSE` / `-ENOSPC` | 设备未就绪 / ID 冲突 / 总线、成员或过滤器资源不足 |
| `-EINVAL` / `-ERANGE` / `-ENOTSUP` | 参数非法或非有限 / 范围越界 / 型号、模式或能力不支持 |
| `-EAGAIN` / `-EOVERFLOW` | 重设坐标时反馈不新鲜 / 命令版本、代次或发布序号耗尽 |

继续阅读[周期装配](../../guides/motor-workflow.md)、[混合拓扑](../../../samples/motor/mixed_topology/README.md)和[恢复样例](../../../samples/motor/recovery/README.md)。
