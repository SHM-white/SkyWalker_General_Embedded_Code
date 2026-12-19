# 电机持续控制、逐轴恢复与并发调用

> **定位**：规范应用层从初始化到周期闭环的“持续意图 + 逐轴自动恢复 + 每总线统一 `commit()`”调用契约与并发边界。  
> **权威源码 / 配置**：[motor.hpp](../../include/drivers/motor/motor.hpp) · [can_bus.hpp](../../include/drivers/motor/can_bus.hpp) · [motor_types.hpp](../../include/drivers/motor/motor_types.hpp) · [dm_motor.hpp](../../include/drivers/motor/dm_motor.hpp)  
> **核心参数 / 不变量**：DJI 默认 `Timing` = `20 / 10 / 100 / 100 ms`，DM J4310 默认 = `50 / 20 / 3000 / 100 ms`；`BusOptions` 默认 TX 等待 `2 ms`、控制器恢复间隔 `100 ms`。`MotorState` 绝不反向决定运行意图；同一物理 CAN 上全部轴更新完毕后每周期统一 `commit()` 一次。

上层持续表达运行意图与最新目标，每台电机独立推进使能、清错与恢复。设备离线、掉线或报错既不要求上层重新启动，也不会经由 Group 传播停机；主动停止、急停与输入过期统一由输入入口控制。

旧代码迁移先读 [旧代码迁移指引](motor-migration.md)；型号与字节编码见 [DJI](../modules/drivers/motor-dji.md)、[DM](../modules/drivers/motor-dm.md)；PID 闭环见 [电机控制](../modules/control/motor-control.md)。

## 1. 对象分工与周期时序

先读 [公共电机模型](../modules/drivers/motor.md)：输入入口决定意图，机构产生目标，控制器基于本轴反馈计算，`Motor` 暂存命令，`CanBus` 统一发布并逐轴恢复，`Group` 仅做显式批量操作。

```mermaid
sequenceDiagram
    participant App as "应用主线程 (1 kHz / 500 Hz)"
    participant Ctrl as "VelocityMotor / PositionMotor"
    participant Motor as "Motor 端点 (每轴独立)"
    participant Bus as "CanBus I/O 工作线程"

    loop 每个控制周期
        Bus-->>Ctrl: "MotorSnapshot (最新反馈 + 执行代次)"
        App->>Motor: "enable() 或 disable() (仅由输入意图决定)"
        App->>Ctrl: "update(target, dt)"
        Ctrl->>Motor: "暂存最新目标 (绑定同一快照的 enable_generation)"
        Note over App: "同物理 CAN 全部轴更新完成后"
        App->>Bus: "commit() (每条物理 CAN 每周期一次)"
        Bus->>Bus: "按槽组装 DJI 共享帧 / DM 独立帧并异步发送"
        Note over Bus: "单轴掉线或报错：仅本轴独立清错与重试<br/>同总线其他轴与上层目标生产不受阻断"
    end
```

## 2. 从初始化到持续运行

1. **静态构造**电机端点、`CanBus` 与控制器（对象须长期存活至固件退出）。
2. 将同物理 CAN 的全部 `Motor` 端点 `attach()` 到唯一 `CanBus`，然后 `start()`。
3. 对控制器执行 `configure()`；能力或参数不匹配在此暴露为初始化错误。
4. 进入控制循环后，只要输入意图有效就持续调用 `enable()` 与 `setter`/`update()`——设备尚未收到反馈时也正常接受目标。
5. 每条物理 CAN 在同周期所有轴更新完毕后调用一次 `commit()`。
6. 底层独立建立实际执行条件；反馈恢复后控制器自动重置本轴历史状态。

```cpp
// 逐项记录调用错误；单轴处于等待或故障时不得跳过其他轴或总线提交。
void tick(bool requested, float first_target, float second_target, float dt_s) {
    if (requested) {
        recordCallError(first_motor.enable());
        recordCallError(second_motor.enable());
        recordCallError(first_axis.update(first_target, dt_s));
        recordCallError(second_axis.update(second_target, dt_s));
    } else {
        recordCallError(first_motor.disable());
        recordCallError(second_motor.disable());
    }
    recordCallError(bus.commit().error);
}
```

- `requested` 只由输入意图与真实输入有效期决定，**绝不由 `MotorState` 反向生成**。
- 多个物理 CAN 须分别调用 `commit()`，前一条返回错误时不可跳过其余总线。
- 本地固定目标由周期任务持续生产；遥控、视觉或板间外部目标必须保留原始生产时间，禁止重复读取旧缓存并覆写当前时间戳。

## 3. 三个成功层级

| 调用层级 | 返回 `0` / 成功的真实含义 |
| --- | --- |
| `setter` / `update()` | 目标已通过合法性检查并暂存；设备暂不可执行仍属成功接收 |
| `CanBus::commit()` | 已发布当前总线命令快照；总线处于 `Recovering` 时同样接受 |
| CAN TX 完成回调 | 该 CAN 帧已实际发送完成 |

> 上述任意一层成功都不代表机械机构已到位或已停稳。`setter` 仅拒绝本次非法调用（如 `NaN`/越界/协议不支持/写入者 producer 不匹配），不以设备是否 `Active` 作为准入条件。

## 4. 命令时效、逐轴恢复与共享总线发布

- **命令时间与执行代次**：每轴仅保留最新目标，`setter` 的原始生产时间不会被 `commit()` 或总线恢复续期；基于反馈计算的输出必须携带同一快照的 `enable_generation`。机制细节见 [四个代次与发布流水线](../modules/drivers/motor.md#四个代次与-canbuscommit-发布流水线)。
- **逐轴恢复**：设备离线、驱动报错和总线恢复期间上层持续生产目标；恢复仅影响本轴或本 CAN，连续多圈位置失效后等待可信参考。状态迁移与停止报告见 [MotorState 逐轴状态机](../modules/drivers/motor.md#motorstate-逐轴状态机与恢复路径) 与 [停止进度与错误定位](../modules/drivers/motor.md#停止进度与错误定位)。
- **共享帧发布**：DJI 共享命令帧按槽位独立编码，某槽位停机不会把同帧其他正常槽位清零。详见 [共享总线的发布规则](../modules/drivers/motor.md#共享总线的发布规则)。

## 5. 并发约定与默认期限

- **串行与所有权**：同一控制器的 `configure()` / `reset()` / `update()` 必须串行调用（内部 telemetry 锁只保护快照读取）；每台电机由单一普通目标写入者负责，producer 绑定仅校验身份。
- **跨总线并发**：不同线程独占不同物理 CAN 时可独立 `update()` / `commit()`。
- **共享总线协调**：多线程共用一条物理 CAN 时必须指定唯一发布者，或串行化整批 `setter`/`update()` + `commit()`；内部短锁不提供跨周期事务性，未协调会把不同周期的轴目标混编进同一帧。
- **业务级互锁**：独立轴不引入全员就绪屏障；对机械上必须同周期协同的轴，由应用业务层显式协调共同停止意图。

| 配置项 | 字段 | DJI 默认值 | DM J4310 默认值 |
| --- | --- | --- | --- |
| `Timing` | `feedback_timeout_ms` | `20 ms` | `50 ms` |
| `Timing` | `command_timeout_ms` | `10 ms` | `20 ms` |
| `Timing` | `enable_timeout_ms` | `100 ms` | `3000 ms` |
| `Timing` | `retry_interval_ms` | `100 ms` | `100 ms` |
| `BusOptions` | `tx_timeout_ms` / `recovery_retry_ms` | `2 ms` / `100 ms` | `2 ms` / `100 ms` |

`CanBus` 工作线程每轮 RX 处理与协议工作均有界，下一次唤醒时间综合当前尝试与重试期限计算；实际抖动取决于板卡 tick、线程优先级与总线负载。

## 6. 诊断入口与硬件边界

排障时建议按三层递进观察：

1. **输入层**：先看 `enabled_requested` 与最近命令序号，确认上层是否持续生产目标。
2. **轴层**：查 `feedback_fresh`、反馈年龄、实际 `MotorState`、`output_permitted`、`retry_count`、`last_fault` 与位置参考有效性。
3. **总线层**：查 `BusStatus.state`、`last_tx` 与 `last_recovery`。

> 历史记录与当前状态须分开解读：`BusStatus.state == Running` 时，`last_recovery` 仍保留最近一次历史恢复现场，不代表当前故障。若单轴掉线导致其他总线也停机，请排查应用层的输入撤权或主动 `disable()` 逻辑——`Group` 本身不传播故障。软件自动恢复无法修复 CAN 电气故障、错误接线、量化范围不匹配或机械卡滞，上电前务必完成对应硬件检查。
