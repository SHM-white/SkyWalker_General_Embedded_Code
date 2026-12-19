# 命令持续控制与电机独立恢复

> **定位**：确立 SkyWalker 将**上层输入授权（“该不该动”）**与**底层电机/总线恢复（“轴通不通”）**彻底解耦的安全架构，界定哪些故障触发整车撤权、哪些故障仅由单轴独立自恢复。  
> **权威源码**：[RcControlAdapter](../../../include/robotics/command/rc_control_adapter.hpp) · [RunStatus](../../../include/robotics/execution/run_status.hpp) · [GimbalApp](../../../applications/sentry_gimbal/src/gimbal_app.cpp) · [ChassisApp](../../../applications/sentry_chassis/src/chassis_app.cpp) · [InterBoardLink](../../../lib/communication/interboard_link.cpp) · [SwerveModule](../../../lib/robotics/swerve.cpp)  
> **线程 / 周期 / 协议速率**：云台主控 **1 ms**、底盘主控 **2 ms**、板间心跳超时 **200 ms**、遥控/命令超时 **100 ms**；电机独立重试周期 **100 ms**（DJI / DM 驱动后台线程运行，优先级 1）。  
> **核心不变量**：绝不因单台电机掉线或单次 CAN TX 失败撤销用户运行意图或要求重新归中解锁；绝不因快照读取、板间重发或 CAN 发布刷新原始输入时间戳；`RunStatus` 仅作观测，不构成反向停机门禁。

## 1. 故障分类与恢复边界

历史上由 `MotorSession`、`RecoveryGate` 与旧 `Group` 授权状态机引发的“一轴抖动、整车锁死”已被彻底移除。运行期异常严格按**边界性质**分为两类：

```mermaid
flowchart TD
    Event["运行期异常事件"] --> Type{"异常属于哪一类边界？"}

    Type -->|"第一类：输入 / 会话边界失效<br/>• 遥控左拨 Down 急停<br/>• 手动档遥控断流或命令过期 (>100 ms)<br/>• 板间心跳超时 (>200 ms) 或对端 Boot ID 变化<br/>• 初始化配置错误 / 硬件未确认"| InputFault["撤销授权 / 挂起执行器<br/>• 云台：RcControlAdapter::withdraw()<br/>  并推进 CommandManager gate revision<br/>• 底盘：chassis_.suspend() + big_yaw_axis_.suspend()<br/>• 退回 Safe，必须重新满足解锁边界"]

    Type -->|"第二类：执行器 / 物理总线瞬断<br/>• 单台电机掉线、过温或报驱动错<br/>• 单次 CAN TX 失败或控制器 bus-off 恢复<br/>• 单个舵轮模块 / 云台单轴反馈超时"| MotorFault["保留上层运行意图<br/>• 仅隔离故障轴/故障总线，其余轴继续正常闭环<br/>• Motor / CanBus 后台按 100 ms 独立清错与重使能<br/>• 反馈恢复后 PositionMotor / SwerveModule 自动重建本轴历史<br/>• 不改写 Boot ID，不触发 withdraw()，无需重新解锁"]
```

## 2. 双场景对比时序：单轴掉线恢复 vs 板间重启撤权

```mermaid
sequenceDiagram
    participant RC as "遥控 / 上层意图"
    participant GA as "GimbalApp (1 kHz)"
    participant IB as "InterBoardEndpoint v4"
    participant CA as "ChassisApp (500 Hz)"
    participant M1 as "故障轴 Motor (如 FL 舵向)"
    participant M2 as "其余正常轴 Motor"

    rect rgb(235, 248, 240)
        note over RC,M2: 场景 A：单轴掉线与底层独立自恢复（不撤权）
        RC->>GA: 持续有效遥控帧 (Session #1)
        GA->>IB: 每 2 ms 提交 ChassisControl (Active)
        IB->>CA: 转发控制帧 (peer_boot 不变)
        M1--xCA: 反馈超时 (>20 ms) -> steer_valid=false
        CA->>M1: SwerveModule 暂停暂存 FL 舵向/轮驱输出，清本轴历史
        CA->>M2: FR / RL / RR 与大 Yaw 继续正常闭环提交
        Note over GA,CA: 不调用 withdraw() · 不调用 chassis_.suspend() · Boot ID 不变
        M1->>M1: Motor 后台按 100 ms 自动重试恢复 -> enable_generation++
        M1-->>CA: 反馈恢复 (新 enable_generation)
        CA->>M1: SwerveModule 首拍按实测绝对角重初始化 -> 下一拍无缝恢复闭环
    end

    rect rgb(253, 238, 238)
        note over RC,M2: 场景 B：对端重启或板间链路断开（跨会话立即撤权）
        CA--xIB: 底盘断电重启 -> 新 64 位 sender_boot_id' (或心跳超时 >200 ms)
        IB->>IB: InterBoardLink 清空所有控制/约束/反馈缓存，登记旧 boot 退役
        IB-->>GA: Snapshot: online=false 或 peer.sender_boot_id 变化
        GA->>GA: RcControlAdapter::withdraw() -> 强制退回 Safe
        GA->>IB: BigYawRequest 降级发送 Disabled + 0，ChassisControl 置 Disabled
        IB-->>CA: 新会话检测到云台 peer_boot 变更
        CA->>CA: chassis_.suspend() & big_yaw_axis_.suspend() -> 全部电机 disable
        Note over RC,M2: 必须由操作员在安全档重新满足解锁边界后才能进入新 Session #2
    end
```

## 3. 核心设计原则

### 3.1 原始时间戳不可续期
`sourceStamp()`（见[command_source.hpp](../../../include/robotics/command/command_source.hpp)）始终追溯遥控、视觉或导航的原始生产时刻。**快照读取、板间重发与 `CanBus::commit()` 绝不刷新原始时间戳**；跨板消息通过 `forwardedFresh()` 同时累加本地驻留时间与对端传入的 `source_age_ms`，防止重发旧帧把过期指令“续命”。

### 3.2 状态仅作观测，不反控上层意图
`RunStatus.requested`、`member_count / active_count / waiting_count`、`state / ready / reason / error` 仅供诊断与板间反馈观测：
- 单次 `CanBus::commit()` 失败只记入 `status.error` 与诊断计数，**不触发**全机构 `suspend()`；`suspend()` 仅用于真实输入撤权、对端重启或初始化配置错误。
- `motor::Group` 仅负责批量 `enable()` / `disable()` 与状态汇总，不向其他成员传播单轴故障。
- 通信端打包心跳或底盘反馈时校验 `RunStatus.stamp` 年龄（默认 `status_timeout_ms = 100`），主循环停滞时自动撤销 `ready/armed` 并上报 `FeedbackStale`，但反馈中的未就绪绝不反向阻断上层继续下发合法目标。

## 4. 各机构的独立容错行为

| 机构 / 模块 | 单轴掉线或恢复时的实际行为 |
| --- | --- |
| **四舵轮 `SwerveHardware` / `SwerveModule`** | 逐轴读取反馈并暂存输出：舵向需新鲜绝对角与速度，轮驱只需速度。四轮无事务回滚、无全体对齐死锁；单轮反馈恢复后自动按新 `enable_generation` 重建局部展开角与控制器历史，并按最终转向误差的 $\cos^3$ 逐轮缩速。 |
| **云台 `GimbalAxis` & `GimbalExecutor`** | 有效 Rate 输入的目标时间轴不因单轴执行离线重建；单轴恢复后由 `PositionMotor` 按代次自动重置本轴 PID 历史。小 Yaw 短时掉线时，云台给底盘的大 Yaw 通道保持至多 `100 ms` 的局部宽限（`kLocalHoldMs`），超限后才降级为 `Disabled`。 |
| **头部惯性 `HeadImuVisionController` & `InertialGimbalAdapter`** | 用输出有效位（`yaw_valid / pitch_valid`）表达数学测量是否足够；IMU `frame_id / epoch` 是真实坐标身份，电机执行恢复绝不重定义世界业务目标。头部 IMU 掉线时 `GimbalApp` 回退至编码器路径或本地 `Hold`。 |
| **大 Yaw `BigYawExecutor` & 板间 v4** | 库层不要求大 Yaw `ready / armed` 才发请求；`Disabled + 0` 与“已授权零速 `FollowCenter`（`heading_hold`）”语义严格分离。若世界航向 `0x0404` 或底盘陀螺暂时过期，`ChassisApp` 保持 `FollowCenter` 使能并下发零关节速等待重捕，不触发整车撤权。 |
| **发射 `ShooterExecutor`** | 摩擦轮进入 `MotorState::Fault` 立即 `suspend()`；拨盘采用速度环 `VelocityMotor`，离线、参考变更或阻塞期间到达的 `fire_event_id` 直接标记拒绝并消费，**恢复后绝不补发历史动作**。机械卡弹（1500 ms 无进展）锁存 `jammed = true` 与 `RunState::Blocked`，须经人工排除卡弹并通过 `clear_estop` 清除，不能依赖电机清错自动重试。 |

[机器人层总览](robotics.md) · [命令来源与后台服务](command-service.md) · [机构执行器详解](executors.md) · [电机工作链路](../../guides/motor-workflow.md) · [公共电机模型](../drivers/motor.md) · [双主控主循环](../../applications/main-loop-flow.md)
