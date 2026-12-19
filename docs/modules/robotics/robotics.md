# 机器人决策与执行层总览

> **定位**：位于控制内核与具体应用之间的机器人策略与机构执行层，负责把带原始时间戳的多源输入仲裁为结构化 `RobotCommand`，再经运动学、惯性适配与双 Yaw 分配转换为逐轴 `Motor` 目标。  
> **权威源码**：[CommandManager](../../../include/robotics/command/command_manager.hpp) · [CommandArbiter](../../../include/robotics/command/command_arbiter.hpp) · [RcControlAdapter](../../../include/robotics/command/rc_control_adapter.hpp) · [DualYawMotionAllocator](../../../include/robotics/gimbal/dual_yaw_motion_allocator.hpp) · [GimbalExecutor](../../../include/robotics/gimbal/gimbal_executor.hpp) · [ChassisExecutor](../../../include/robotics/chassis/chassis_executor.hpp) · [BigYawExecutor](../../../include/robotics/execution/big_yaw_executor.hpp) · [ShooterExecutor](../../../include/robotics/shooter/shooter_executor.hpp)  
> **线程 / 周期 / 单位**：`CommandManager` 后台仲裁线程默认 **10 ms**（栈 6144B、优先级 5）；实车 `GimbalApp` 主执行线程 **1 ms（1 kHz）**、`ChassisApp` 主执行线程 **2 ms（500 Hz）**；全层统一采用 SI 单位（m、rad、m/s、rad/s、rad/s²、A、N·m、W、J）。  
> **核心不变量**：执行层只读取快照与暂存电机目标，**绝不创建、启动或 `commit()` 物理 CAN 总线**；上层运行意图与底层逐轴电机/总线恢复彻底解耦；原始来源时间戳永不因快照拷贝或跨板重发而续期。

## 1. 端到端决策与执行架构

```mermaid
flowchart LR
    subgraph Inputs["多源通信接收器"]
        DR16["RemoteReceiver<br/>DR16 遥控/键鼠"]
        VIS["VisionReceiver<br/>USB CDC AB 视觉"]
        NAV["NavigationReceiver<br/>USART1 导航速度"]
        REF["InterBoard / Local<br/>裁判许可与原始帧"]
    end

    subgraph CmdLayer["命令接入与仲裁层"]
        SRC["RemoteSource / VisionSource /<br/>NavigationSource / RefereeSource"]
        CM["CommandManager 后台线程<br/>(10 ms · 非消费快照)"]
        ARB["CommandArbiter<br/>优先级 · 手势 · 巡航 · 裁判掩码"]
    end

    subgraph GimbalBoard["云台板 GimbalApp (1 ms / 1 kHz)"]
        RC["RcControlAdapter<br/>解锁/撤权/掉线保活"]
        ALLOC["DualYawMotionAllocator<br/>小 Yaw 包络 + 大 Yaw 意图"]
        HCTRL["HeadImuVisionController /<br/>InertialGimbalAdapter"]
        GEXEC["GimbalExecutor<br/>小 Yaw (CAN1) + Pitch (CAN2)"]
        SEXEC["ShooterExecutor<br/>摩擦轮 + 速度环拨盘 (CAN1)"]
    end

    subgraph ChassisBoard["底盘板 ChassisApp (2 ms / 500 Hz)"]
        IB["InterBoardEndpoint v4<br/>1 Mbps UART (2 ms 发布)<br/>0x0101 / 0x0402 / 0x0404"]
        FOLL["BigYawWorldHeadingFollower<br/>世界航向 P + 速率 PI"]
        BEXEC["BigYawExecutor<br/>大 Yaw (CAN3)"]
        CEXEC["ChassisExecutor<br/>SwerveChassis + PowerLimiter<br/>舵向 (CAN1) + 轮驱 (CAN2)"]
    end

    DR16 --> SRC
    VIS --> SRC
    NAV --> SRC
    REF --> SRC
    SRC --> CM --> ARB
    DR16 --> RC
    RC -->|"setOperatorGate(run, session, sel)"| CM
    ARB -->|"CommandSnapshot"| ALLOC
    ARB -->|"ShooterCommand"| SEXEC
    ARB -->|"ChassisCommand"| IB
    ALLOC --> HCTRL --> GEXEC
    ALLOC -->|"0x0402 BigYawRequest"| IB
    IB --> FOLL --> BEXEC
    IB --> CEXEC
    GEXEC --> GBus["应用统一 CAN1 / CAN2 commit()"]
    SEXEC --> GBus
    CEXEC --> CBus["应用统一 CAN1 / CAN2 / CAN3 commit()"]
    BEXEC --> CBus
```

旧版 `GlobalSafetyManager`、`GimbalLocalSafety`、`ChassisLocalSafety`、`MotorSession`、`RecoveryGate` 及 `YawCenteringController`（已废弃）均已由上述清晰分层取代。

## 2. 子模块职责矩阵

| 子模块 | 核心职责与控制边界 | 权威头文件 | 深入文档 / API |
| --- | --- | --- | --- |
| `CommandArbiter` & `CommandManager` | 注册最多 3 类输入源（`Operator` / `Aim` / `Navigation`）与 1 个裁判许可源；统一处理键鼠方向平滑、鼠标发射手势、手动覆盖、巡航扫描与局部裁判限制，发布非消费 `CommandSnapshot` | [command_arbiter.hpp](../../../include/robotics/command/command_arbiter.hpp) · [command_manager.hpp](../../../include/robotics/command/command_manager.hpp) | [命令服务](command-service.md) · [命令 API](../../api/command.md) |
| `RcControlAdapter` | 执行线程侧的遥控状态机：上电语义快捷解锁、左拨三档（Down=Safe / Middle=Navigation / Up=Manual）、导航档掉线保活（`navigation_hold`）与 `withdraw()` 撤权 | [rc_control_adapter.hpp](../../../include/robotics/command/rc_control_adapter.hpp) | [命令服务](command-service.md) · [遥控键位](../../../samples/robotics/common/REMOTE_CONTROL.md) |
| `GimbalAxis` & `GimbalExecutor` | 管理小 Yaw / Pitch 双轴机械目标、软限位与超前角保护；支持编码器 Rate/Hold、分配器轨迹与外置头部陀螺直控三条路径，单轴掉线独立自恢复 | [gimbal_axis.hpp](../../../include/robotics/gimbal/gimbal_axis.hpp) · [gimbal_executor.hpp](../../../include/robotics/gimbal/gimbal_executor.hpp) | [机构执行器](executors.md) · [云台 API](../../api/gimbal.md) |
| `DualYawMotionAllocator` & 头部惯性控制 | 按 $\omega_{\text{head}} = \omega_{\text{big}} + d_s \dot{q}_{\text{small}}$ 分配双 Yaw 速度与制动包络；`HeadImuVisionController` 与 `InertialGimbalAdapter` 将世界姿态误差转为电机方向速度请求 | [dual_yaw_motion_allocator.hpp](../../../include/robotics/gimbal/dual_yaw_motion_allocator.hpp) · [head_imu_vision_controller.hpp](../../../include/robotics/gimbal/head_imu_vision_controller.hpp) · [inertial_gimbal.hpp](../../../include/robotics/gimbal/inertial_gimbal.hpp) | [机构执行器](executors.md) · [惯性 API](../../api/inertial.md) |
| `BigYawExecutor` & `BigYawWorldHeadingFollower` | 底盘端独立大 Yaw 通道：世界航向跟随器结合 `0x0404` 载体航向与底盘陀螺前馈输出物理关节速度；执行器支持原生速度、MIT 航向锁或 `VelocityMotor` 三种启动期固定后端 | [big_yaw_executor.hpp](../../../include/robotics/execution/big_yaw_executor.hpp) · [big_yaw_heading_follower.hpp](../../../include/robotics/execution/big_yaw_heading_follower.hpp) | [机构执行器](executors.md) · [大 Yaw API](../../api/big-yaw.md) |
| `SwerveChassis`、`ChassisExecutor` & `ChassisPowerLimiter` | 四舵轮逆运动学、单轮最短角翻转迟滞（1.658 / 1.483 rad）与 $\cos^3$ 逐轮缩速；无四轮全体对齐死锁；功率限制器保留独立测量时间戳与标定门禁 | [swerve_chassis.hpp](../../../include/robotics/swerve/swerve_chassis.hpp) · [chassis_executor.hpp](../../../include/robotics/chassis/chassis_executor.hpp) · [chassis_power_limiter.hpp](../../../include/robotics/chassis/chassis_power_limiter.hpp) | [机构执行器](executors.md) · [底盘 API](../../api/chassis.md) |
| `ShooterExecutor` | 双摩擦轮速度闭环 + 就绪驻留（`friction_dwell_ms`）；拨盘采用纯速度环 `VelocityMotor`（`Disabled / Coasting / FeedVelocity`）、视觉请求保持（`feed_hold_ms`）、前瞻热量预留与卡弹超时检测 | [shooter_executor.hpp](../../../include/robotics/shooter/shooter_executor.hpp) | [机构执行器](executors.md) · [发射 API](../../api/shooter.md) |
| `RunStatus` & `SnapshotCache` | 统一执行诊断结构（`RunState` / `WaitReason` / 成员计数 / 生产时间戳）与线程安全非消费值拷贝缓存 | [run_status.hpp](../../../include/robotics/execution/run_status.hpp) · [snapshot_cache.hpp](../../../include/robotics/execution/snapshot_cache.hpp) | [持续控制与恢复](command-recovery.md) |

## 3. 核心架构不变量

1. **输入撤权与电机恢复彻底解耦**：只有真实输入边界失效（左拨 Down 急停、手动档遥控断流、板间对端离线或 Boot ID 变化、初始化配置错误）才撤销运行授权；单台电机离线或单次 CAN TX 失败由底层 `Motor` / `CanBus` 逐轴独立恢复，不触发整车撤权。详见[命令持续控制与电机独立恢复](command-recovery.md)。
2. **原始时间戳不可续期**：`sourceStamp()` 追溯遥控、视觉或导航的原始生产时刻，跨线程读快照、板间重发与 CAN 发布均不得覆写生产时间。
3. **单一执行线程与物理总线集中提交**：每个执行器与控制器的 `begin()` / `update()` / `suspend()` 仅由本板执行主线程调用；应用在全部执行器 `update()` 结束后，对每条物理 `CanBus` 仅调用一次 `commit()`。
4. **`RunStatus` 仅作观测，不反控意图**：成员在线计数、`ready` 与 `waiting_reason` 用于诊断遥测与板间反馈，不构成禁止上层继续生产目标的统一门禁。

## 4. Kconfig 构建开关

```conf
CONFIG_SKYWALKER_LIB_ROBOTICS=y            # 自动 select SKYWALKER_LIB_CONTROL
CONFIG_SKYWALKER_ROBOTICS_COMMAND=y        # CommandArbiter / ManualCommandMapper
CONFIG_SKYWALKER_COMMAND_SERVICE=y         # CommandManager 后台线程 (默认 10 ms / 栈 6144 / 优先级 5)
CONFIG_SKYWALKER_ROBOTICS_GIMBAL=y         # GimbalAxis / GimbalExecutor
CONFIG_SKYWALKER_ROBOTICS_INERTIAL_GIMBAL=y # InertialGimbalAdapter / DualYawMotionAllocator
CONFIG_SKYWALKER_ROBOTICS_BIG_YAW=y        # BigYawExecutor / BigYawWorldHeadingFollower
CONFIG_SKYWALKER_ROBOTICS_SWERVE=y         # SwerveChassis / ChassisExecutor / ChassisPowerLimiter
CONFIG_SKYWALKER_ROBOTICS_SHOOTER=y        # ShooterExecutor
```

[命令来源与后台服务](command-service.md) · [持续控制与独立恢复](command-recovery.md) · [机构执行器详解](executors.md) · [封装模块调用示例](../call-examples.md) · [模块联动](../../applications/module-integration.md) · [三源命令样例](../../../samples/robotics/command_manager/README.md)
