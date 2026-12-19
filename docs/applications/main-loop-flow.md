# 双主控 main() 与控制循环

> **定位**：按一次真实调用的顺序追踪启动、授权、控制输出和故障提示。  
> **权威源码**：[GimbalApp](../../applications/sentry_gimbal/src/gimbal_app.cpp) · [ChassisApp](../../applications/sentry_chassis/src/chassis_app.cpp) · [RcControlAdapter](../../include/robotics/command/rc_control_adapter.hpp) · [BoardIndicator](../../include/robotics/vehicle/board_indicator.hpp)  
> **关键参数 / 不变量**：云台 1 ms，底盘 2 ms。先取输入快照，再取校验时刻，每条已启动的电机总线每轮提交一次。

[云台入口](../../applications/sentry_gimbal/src/main.cpp)与[底盘入口](../../applications/sentry_chassis/src/main.cpp)都用 `activeCalibration()` 构造局部静态应用对象。`init()` 记录各项返回值，`run()` 循环执行 `step(loop)` 和 `sleepUntilNext()`。初始化部分失败时仍能进入诊断路径。

## GimbalApp::init()

```mermaid
flowchart TD
    A["Diagnostics::start() → BoardIndicator::start()"] --> B["设置裁判原帧回调，转发到导航"]
    B --> C["依次注册 RemoteSource、NavigationSource、VisionSource"]
    C --> D["前序成功才继续注册并 bindPermissions()"]
    D --> E["endpoint_.start()"]
    E --> F["命令装配无错才 commands_.start()"]
    F --> G["onboard_.start() → head_.start()"]
    G --> H{"connections 已确认？"}
    H -->|是| I["CAN1 挂小 Yaw 和供球三轴，CAN2 挂 Pitch"]
    H -->|否| J["两路总线记 -ENODEV"]
    I --> K["各自 attach 成功才 start"]
    K --> L["双总线成功才 gimbal_.begin()，CAN1 成功才 shooter_.begin()"]
    J --> L
    L --> M["按 connections 使能 power1"]
    M --> N["记录各项事件，验证 vision_control_ 和 dual_yaw_"]
```

[InitStatus::setupReady()](../../applications/sentry_gimbal/src/gimbal_app.hpp) 要求命令服务、两条电机总线、云台执行器、视觉惯性控制器验证和电源都成功。板间、两套 IMU、分配器和供球还有各自的诊断或执行条件。头部 IMU 失败时仍可走手动编码器路径。

## ChassisApp::init()

```mermaid
flowchart TD
    A["启动 Diagnostics 和 BoardIndicator"] --> B["referee_.setFrameHandler() → submitRefereeFrame()"]
    B --> C["依次启动 body_、endpoint_、referee_"]
    C --> D{"connections 已确认？"}
    D -->|是| E["CAN1 四舵向 · CAN2 四轮驱 · CAN3 大 Yaw"]
    D -->|否| F["各总线记 -ENODEV"]
    E --> G["各路独立 attach 和 start"]
    F --> H["检查已启动的总线"]
    G --> H
    H --> I["CAN1 和 CAN2 均成功才 chassis_.begin()"]
    I --> J["CAN3 成功才 big_yaw_axis_.begin()"]
    J --> K["按 connections 使能 power1，记录各项事件"]
```

[InitStatus](../../applications/sentry_chassis/src/chassis_app.hpp) 分别计算 `chassisTransportReady()` 与 `bigYawTransportReady()`。车体 IMU 启动结果单独记录，运行时再看 gyro。执行器启动失败也要服务已启动的总线。

## GimbalApp::step() · 1 kHz

```mermaid
flowchart TD
    A["1 · acquireSnapshots() → beginCycle(20000)"] --> B["2 · updateOperatorAuthority()"]
    B --> C["3 · updateSpin()"]
    C --> D["4 · evaluateSensors()"]
    D --> E["5 · resolveGimbalCommand()"]
    E --> F["6 · stepDualYawAndGimbal()"]
    F --> G["7 · stepVisionFeedbackAndFeeder()"]
    G --> H["8 · publishInterboardAndCommit()"]
    H --> I["9 · updateIndicatorsAndTelemetry()"]
    I --> J["sleepUntilNext()"]
    J --> A
```

| 步骤 | 本轮读取、判断和写入 |
| --- | --- |
| 1 `acquireSnapshots()` | 取载体、头部、端点、小 Yaw、Pitch、命令和遥控快照，再调用 `beginCycle`。20000 µs 是周期有效性上限 |
| 2 `updateOperatorAuthority()` | 用首份命令快照评估启动动作，处理 RC 和对端撤权。`setOperatorGate()` 返回预期 revision，再取命令快照比对 session、revision、主模式及自主行为 |
| 3 `updateSpin()` | 要求决策匹配、行走命令新鲜、BodyVelocity 且许可未拒绝。手动和巡航切换时重置速度曲线 |
| 4 `evaluateSensors()` | 载体航向窗 20 ms。头部检查姿态、陀螺、质量和参考。另查两轴位置以及大 Yaw 反馈有效位、年龄、速率范围 |
| 5 `resolveGimbalCommand()` | 同一授权会话、前轮 Active、命令新鲜且无许可拒绝时，可用 Hold 跨过模式同步。扫描入口等待双轴和航向有效再重设目标。视觉用本地年龄加捕获延迟外推，最多 50 ms |
| 6 `stepDualYawAndGimbal()` | 每轮分配一次，选择头部惯性直控或编码器路径。执行后重读小 Yaw，结合输出有效性确定大 Yaw 通道授权 |
| 7 `stepVisionFeedbackAndFeeder()` | 更新 AB 模式和头部反馈。来源或决策不匹配则禁用供球。视觉已选但不能执行时，视觉连续供球请求降为 Ready |
| 8 `publishInterboardAndCommit()` | 每到 2 ms 提交载体样本（对端在线且身份已知）、大 Yaw 请求和行走命令。每轮提交 CAN1、CAN2，更新电机位 9..13 与状态 |
| 9 `updateIndicatorsAndTelemetry()` | 分类板级原因，交给指示器和 [GimbalTelemetry](../../applications/sentry_gimbal/src/gimbal_telemetry.cpp)，保留采样窗口内事件 |

## RcControlAdapter 解锁、快捷解锁与 navigation_hold

**正式云台上电默认进入 Navigation。** 构造器同时设置 `default_auto_on_boot=true` 和 `semantic_startup_unlock=true`，前者决定实际解锁分支。下图把可选策略也画出，便于对照台架配置。

```mermaid
flowchart TD
    A{"构造时 default_auto_on_boot？"} -->|是| H["Navigation 保持<br/>armed=true · navigation_hold=true"]
    A -->|否| S["Safe，等待有效输入"]
    H -->|收到候选帧| V{"在线、戳新鲜且不倒退、序号更新、拨杆已知？"}
    S --> V
    V -->|通过| L{"接收新帧，清 hold，左杆 Down？"}
    V -->|未通过| T{"明确离线或已接受帧过期？"}
    T -->|否| P["保留原状态和原时间戳"]
    T -->|是| U{"默认自主且尚无首帧，或已解锁且上次左中导航？"}
    U -->|是| H
    U -->|否| W["withdraw() 清运行权和自主选择"]
    L -->|是| S
    L -->|否| D{"已解锁或 default_auto_on_boot？"}
    D -->|是| M{"按左杆选择模式"}
    D -->|否| Q{"首次接受起一直满足快捷条件？"}
    Q -->|是| O["一次性快捷解锁，消耗资格"]
    Q -->|否| R{"左 Down → Middle 且两帧均归中、右中？"}
    R -->|是| O2["普通解锁"]
    R -->|否| S
    O --> M
    O2 --> M
    M -->|Up| X["Manual · run_allowed=true"]
    M -->|Middle| Y["Navigation · 按右杆选自主子模式"]
    X --> Z{"本轮对端从在线变离线或非零 Boot ID 改变？"}
    Y --> Z
    H -->|保持期间也检查| Z
    Z -->|是| W
    Z -->|否| G["setOperatorGate() 发布选择，核对新决策"]
    W --> S
```

- **正式路径**。无首帧时 `enterDefaultBootAuto()` 设初始会话 1。接受左 Down 立即停止，后续有效非 Down 帧可再次建立授权。`peer_revoked` 在 RC 更新之后执行，本轮强制 Safe。后续按配置重新判断，不能假设必须再做归中手势。
- **可选路径**。关闭默认自主后，普通解锁要求四摇杆轴及拨轮原始值绝对值 ≤ 33，默认右 Middle。一次性资格从首个被接受的帧开始，持续合格可跨过 Down，在首个非 Down 帧使用。语义开关开启时用 [assessStartupAction()](../../include/robotics/vehicle/startup_action.hpp) 判断无动作，否则看归中和右杆。失格或用过就不再重建。
- **运行中 RC 丢失**。接收器离线立即处理，坏帧或重复帧不续期，已接受输入期限为 100 ms。已解锁的左 Middle 保留原自主子模式，清手动请求，`fresh=false`、`run_allowed=false`。新帧可直接改选。手动丢失则撤权。
- **授权与输出**。`operator_authorized = fresh || navigation_hold`，自主还要求 `navigation_active` 和 `setupReady()`。巡航两档可共享同一行为版本。看[拨杆表](../../applications/sentry_gimbal/README.md)区分 RC 掉线和导航速度过期。

## ChassisApp::step() · 500 Hz

```mermaid
flowchart TD
    A["1 · acquireSnapshots() → beginCycle() → syncPeerSession()"] --> B["2 · stepChassis()"]
    B --> C["3 · stepBigYaw()"]
    C --> D["4 · commitBuses()"]
    D --> E["5 · publishPeerState()"]
    E --> F["6 · updateIndicatorsAndTelemetry()"]
    F --> G["sleepUntilNext()"]
    G --> A
```

| 步骤 | 本轮读取、判断和写入 |
| --- | --- |
| 1 `acquireSnapshots()` 与 `syncPeerSession()` | 读端点、裁判、车体 IMU、大 Yaw 编码器，再取时。`setReferee()` 更新状态。有效心跳 Boot ID 与记录不同（含首次）时，两执行器先 `suspend(Reference, -ESTALE)` |
| 2 `stepChassis()` | 缺 Active、在线或正确本机 ID 就设 Disabled。更新车体参考，用展开编码器换系，再经 `motion_.update()` 交给四轮执行器 |
| 3 `stepBigYaw()` | 仅取端点当前请求。FollowCenter 下用车体 gyro 和载体航向换算关节速度，失败时目标清零并记 `heading_hold`，再调用执行器 |
| 4 `commitBuses()` | 依次提交已启动的 CAN1、CAN2、CAN3。前两路错误写入底盘状态，大 Yaw 提交错误单独记录 |
| 5 `publishPeerState()` | 发布底盘状态和大 Yaw 反馈，再按舵向、轮驱、大 Yaw 的反馈新鲜度组装位 0..8 |
| 6 `updateIndicatorsAndTelemetry()` | 四轮或大 Yaw 任一 Active 即计板级活动。优先取负的底盘错误，否则取大 Yaw 错误。遥测另跟踪[大 Yaw 停机事件](../../applications/sentry_chassis/README.md) |

## classifyBoardReason() 两板声光告警优先级

沿各列自上而下取**首个命中项**。两板的 `active` 判据不同，指示器还会单独检查执行错误。

```mermaid
flowchart TD
    subgraph G["GimbalApp"]
        G1["1 · setupReady 失败、链路或载体初始化错<br/>或选视觉时头部初始化错 → InitFailed"]
        G1 -->|否则| G2["2 · 无新鲜 RC 且无保持 → RemoteStale"]
        G2 -->|否则| G3["3 · 无 gimbal_allowed → Disarmed"]
        G3 -->|否则| G4["4 · 未确认 IMU 安装 → Configuration"]
        G4 -->|否则| G5["5 · 航向过期或选视觉时头部未就绪 → ImuStale"]
        G5 -->|否则| G6["6 · 对端离线或大 Yaw 反馈无效 → PeerStale"]
        G6 -->|否则| G7["7 · 小 Yaw 位置或输出无效 → FeedbackStale"]
        G7 -->|否则| G8["8 · 云台 Active → Ready，否则 CommandStale"]
    end
    subgraph C["ChassisApp"]
        C1["1 · link、referee、chassis、big_yaw 或 power 初始化错 → InitFailed"]
        C1 -->|否则| C2["2 · 对端离线 → PeerStale"]
        C2 -->|否则| C3["3 · 任一执行器等 Feedback 或 heading_hold → FeedbackStale"]
        C3 -->|否则| C4["4 · 任一 Active → Ready，否则 CommandStale"]
    end
    G --> B["BoardIndicator::update() 接收首个命中原因"]
    C --> B
    B --> E{"显式急停？"}
    E -->|是| ES["EStop 灯与蜂鸣"]
    E -->|否| N{"execution_error 为负？"}
    N -->|是| F["Fault 红闪 + InitFault"]
    N -->|否| R["statusLedFor() 与 statusBuzzerFor() 按原因映射"]
```

两处调用均传 `emergency_stop=false`。开机前 450 ms 只有 EStop 或 InitFault 可打断开机音，LED 持续更新。

| 原因 | LED | 蜂鸣器 |
| --- | --- | --- |
| InitFailed、Configuration | Fault | InitFault |
| RemoteStale、PeerStale | LinkLost | LinkLost |
| FeedbackStale、ImuStale | Recovering | SensorFault |
| CommandStale | Recovering | Silent |
| Disarmed | Disarmed | Disarmed |
| Ready 且 Active | Running | Running（静音） |

## 线程与数据所有权

正式配置中 CAN I/O 优先级 1，IMU 2，应用主线程 3，命令服务默认 5，板间和输入接收默认 6。异步来源发布副本，主线程独占执行器。先读快照再取时可减少高优先级采集使样本看似来自未来的问题。读取已有数据不续期。

继续查[双板接线与声光](dual-controller.md)、[双 Yaw 与坐标变换](module-integration.md)或[板间时效](../protocols/interboard-v4.md)。
