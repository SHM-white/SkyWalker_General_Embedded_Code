# 命令持续控制与电机独立恢复

SkyWalker 将 **上层输入授权（“该不该动”）** 与 **底层电机/总线恢复（“轴通不通”）** 彻底解耦：

- **上层持续生产目标**：只要用户输入意图有效且新鲜，应用每周期持续下发目标，**绝不因为单台电机掉线或总线抖动就撤销运行意图或要求重新解锁**。
- **底层独立逐轴恢复**：每台 `Motor` 与每条 `CanBus` 在底层独立执行清错、重新使能和重试；历史上的 `MotorSession`、`RecoveryGate` 与旧 `Group` 授权状态机已移除。

## 故障分类与恢复边界

```mermaid
flowchart TD
    Event["运行期异常事件"] --> Type{"异常属于哪一类边界？"}

    Type -- "输入 / 会话边界失效<br/>• 遥控左拨 Down / 急停<br/>• 手动档遥控断流或命令过期<br/>• 板间对端离线或 Boot ID 变化<br/>• 初始化配置错误" --> InputFault["撤销授权 / 挂起执行器<br/>• 云台 RcControlAdapter::withdraw()<br/>• 底盘 suspend() 挂起四轮与大 Yaw<br/>• 退回 Safe，必须重新归中解锁"]

    Type -- "执行器 / 物理总线瞬断<br/>• 单台电机掉线或报驱动错<br/>• 单次 CAN TX 失败或总线恢复<br/>• 单个舵轮模块反馈超时" --> MotorFault["保留上层运行意图<br/>• 仅隔离故障轴/故障总线，其他轴继续工作<br/>• CanBus/Motor 后台独立清错与重使能<br/>• 反馈恢复后控制器自动重建本轴历史<br/>• 不改写 Boot ID，不要求用户重新解锁"]
```

## 核心设计原则

### 1. 原始时间戳不可续期
`sourceStamp()`（见 `command_source.hpp`）提取遥控、视觉或导航的原始生产时刻。**快照读取、板间重发、CAN `commit()` 都不会刷新原始时间戳**。消费者同时检查最终命令年龄和原始来源年龄，防止重发旧帧把过期指令“续命”。

### 2. 状态仅作观测，不反控上层意图
`RunStatus.requested`、`member_count / active_count / waiting_count`、`state / ready / waiting_reason` 仅用于诊断观测，**不是**上层是否继续生产目标的统一门禁：
- 单次 `CanBus::commit()` 发送失败只记入诊断错误，不触发全机构 `suspend()`；`suspend()` 仅用于真实输入停止或初始化配置错误。
- `Group` 仅负责显式批量 `enable()` / `disable()`，不向其他成员传播单轴故障。

### 3. 各机构的独立容错行为

| 机构 / 模块 | 单轴掉线或恢复时的行为 |
| --- | --- |
| **四舵轮 `SwerveHardware`** | 逐轴读取反馈并暂存输出：舵向需要绝对角与速度，轮驱只需速度。四轮无全体事务回滚，也不设全体对齐死锁，仅按最终转向误差的 $\cos^3$ 逐轮缩速（`cosine_compensation = true`）。 |
| **云台 `GimbalAxis`** | 有效 Rate 输入的目标时间轴不因单轴执行掉线而重建；单轴恢复后由 `PositionMotor` 自动重置本轴控制历史。 |
| **惯性适配 `InertialGimbalAdapter`** | 用 `output_valid` 表达数学测量是否足够；IMU `frame_id / epoch` 是真实坐标身份，电机执行恢复不重定义世界业务目标。 |
| **大 Yaw 与板间 v4** | 库层不要求大 Yaw `ready / armed` 才发请求；`Disabled + 0` 与“已授权零速 `FollowCenter`（`heading_hold`）”语义严格区分，详见 [板间 v4 契约](../../protocols/interboard-v4.md)。 |
| **发射 `ShooterExecutor`** | 单发按 `fire_event_id` 与原始事件时间去重；离线或恢复期间无法执行的旧发射事件直接丢弃，**恢复后绝不补发历史动作**。机械卡弹与热量策略仍由业务层管理，不能指望电机自动清错解除卡弹。 |

## 相关入口

- 电机持续控制调用细节：[电机工作链路](../../guides/motor-workflow.md) · [公共电机模型](../drivers/motor.md)
- 双板主循环中的实际落点：[双主控 main() 与控制循环](../../applications/main-loop-flow.md)
- 实车分阶段上车验证：[独立上车入口](../../../samples/bringup/README.md)
