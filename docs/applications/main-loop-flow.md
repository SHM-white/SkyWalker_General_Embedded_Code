# 双主控 main() 与控制循环

从 [双主控应用](dual-controller.md) 了解接线和分工。本文按默认 [sentry 标定](../../include/robotics/vehicle/profiles/sentry.hpp) 追踪一次启动和一个控制周期。图中周期是配置目标，实际间隔看 `tick.dt_us`。现场排查可直接查[声光诊断](../guides/debugging.md)和文末异常表。

## 入口与静态生命周期

两份 9 行的 `src/main.cpp` 都只做四件事。用 `activeCalibration()` 取得编译期选定的常量引用，在 `main()` 内构造局部静态对象 `static GimbalApp app(...)` 或 `static ChassisApp app(...)`，调用一次 `app.init()`，最后进入 `[[noreturn]] app.run()`。两个应用分别编译，各有自己的主线程。

| 职责 | applications/sentry_gimbal/src/ | applications/sentry_chassis/src/ |
| --- | --- | --- |
| 入口 | [main.cpp](../../applications/sentry_gimbal/src/main.cpp) | [main.cpp](../../applications/sentry_chassis/src/main.cpp) |
| 长寿命对象、初始化状态、周期数据结构 | [gimbal_app.hpp](../../applications/sentry_gimbal/src/gimbal_app.hpp) | [chassis_app.hpp](../../applications/sentry_chassis/src/chassis_app.hpp) |
| 构造、启动、循环、提交与诊断分类 | [gimbal_app.cpp](../../applications/sentry_gimbal/src/gimbal_app.cpp) | [chassis_app.cpp](../../applications/sentry_chassis/src/chassis_app.cpp) |
| 头部姿态、手动目标与小陀螺 | [head_imu_tracker.hpp](../../applications/sentry_gimbal/src/head_imu_tracker.hpp) / [实现](../../applications/sentry_gimbal/src/head_imu_tracker.cpp) | 车体航向和大 Yaw 跟随器由 ChassisApp 持有 |
| 遥测帧与事件记录 | [gimbal_telemetry.hpp](../../applications/sentry_gimbal/src/gimbal_telemetry.hpp) / [实现](../../applications/sentry_gimbal/src/gimbal_telemetry.cpp) | [chassis_telemetry.hpp](../../applications/sentry_chassis/src/chassis_telemetry.hpp) / [实现](../../applications/sentry_chassis/src/chassis_telemetry.cpp) |

- **零堆分配。** 按 `CONFIG_HEAP_MEM_POOL_SIZE=0` 的配置，应用把总线、接收器、执行器、诊断对象和跨周期状态放在静态 App 内。回调上下文、成员间引用和线程使用的对象地址在整个运行期保持稳定。单周期临时量留在栈上。
- **DMA 单独放置。** STM32H7 开启 D-cache 时，普通静态存储仍可能被缓存。两个应用都在文件作用域单独声明 `__nocache` 的 `AsyncUart::DmaBuffers`。两板各有 `link_dma`，云台另有 `remote_dma` 和按配置编入的 `vision_dma`、`navigation_dma`，底盘另有 `referee_dma`。USB CDC 视觉接口不占硬件 UART DMA 通道。
- **绝对节拍。** `run()` 用 `cal_.gimbal.period_us` 或 `cal_.chassis.period_us` 构造一次 `core::PeriodicLoop`。每轮执行 `step(loop)` 再调用 `loop.sleepUntilNext()`，等待下一绝对 tick，避免把本轮耗时累加到周期上。`beginCycle()` 的参数是周期有效性上限，调度周期由构造参数决定。

## 启动初始化流程

两板先调用 `Diagnostics::start()`，再调用 `BoardIndicator::start()`。后者启动 WS2812 和 PWM 蜂鸣器，可用时记录 `status_led`、`status_buzzer`，将灯设为 `Initializing`。开机音保留 450 ms，只有 `EStop` 或 `InitFault` 可提前抢占。该窗口不阻塞初始化。

### GimbalApp::init()

```mermaid
flowchart TD
    G0["activeCalibration() → static GimbalApp → init()"] --> G1["Diagnostics::start() → BoardIndicator::start()"]
    G1 --> G2["可选：绑定裁判重组帧到导航 UART 的回调"]
    G2 --> G3["注册遥控 → 可选导航 → 可选视觉 → 可选裁判权限"]
    G3 --> G4["endpoint_.start() → 注册成功才执行 commands_.start()"]
    G4 --> G5["onboard_.start() → head_.start()"]
    G5 --> G6{"cal_.confirmations.connections？"}
    G6 -->|是| G7["依次 attach CAN1、CAN2，再分别 start 已挂接的总线"]
    G6 -->|否| G8["两条电机总线记为 -ENODEV"]
    G7 --> G9["双总线成功才 gimbal_.begin()，CAN1 成功才 shooter_.begin()"]
    G8 --> G9
    G9 --> G10["接线已确认才 regulator_enable(power1)"]
    G10 --> G11["diagnostics_.event() 逐项记录，期间校验视觉控制器和双 Yaw 分配器"]
    G11 --> G12["返回 main() → run()，保持周期诊断"]
```

注册链遇错跳过后续注册和权限绑定。CAN1 挂小 Yaw、左右摩擦轮和拨盘，CAN2 挂 Pitch。CAN3 由头部 IMU 使用，启动早于电机接线判断。事件顺序为 `interboard → command → carrier_imu → head_imu → yaw_bus → pitch_bus → vision_imu → gimbal → dual_yaw → shooter → motor_rail`。记录 `vision_imu`、`dual_yaw` 前分别调用对应的 `validate()`。

### ChassisApp::init()

```mermaid
flowchart TD
    C0["activeCalibration() → static ChassisApp → init()"] --> C1["Diagnostics::start() → BoardIndicator::start()"]
    C1 --> C2["referee_.setFrameHandler() → 收到完整帧时 submitRefereeFrame()"]
    C2 --> C3["body_.start() → endpoint_.start() → referee_.start()"]
    C3 --> C4{"cal_.confirmations.connections？"}
    C4 -->|是| C5["依次 attach 四舵向、四轮驱、大 Yaw，再分别 start 成功的总线"]
    C4 -->|否| C6["三条总线记为 -ENODEV"]
    C5 --> C7["CAN1 和 CAN2 成功才 chassis_.begin()，CAN3 成功才 big_yaw_axis_.begin()"]
    C6 --> C7
    C7 --> C8["接线已确认才 regulator_enable(power1)"]
    C8 --> C9["diagnostics_.event() 逐项记录"]
    C9 --> C10["返回 main() → run()，保持周期诊断"]
```

事件顺序为 `interboard → referee → steer_bus → drive_bus → big_yaw → chassis → body_imu → motor_rail`。CAN3 启动失败时，`big_yaw` 记录总线错误。

**初始化失败也进入循环。** 未确认接线时两板都跳过电机总线挂接和动力供电，执行器无法使能。已确认接线时，即使某个 `begin()` 失败也会尝试开启 `power1`。失败的轴或底盘执行路径转入挂起，已启动的总线继续提交。供电、输出授权和板级告警是三个独立判断，不能由 `InitFailed` 推断所有支路都已断电。

## 云台 GimbalApp::step() · 1000 µs / 1 kHz

```mermaid
flowchart TD
    G1["1  acquireSnapshots() → beginCycle(20000)"] --> G2["2  updateOperatorAuthority()：撤权、会话与版本"]
    G2 --> G3["3  updateSpin()：选控制来源并更新转速"]
    G3 --> G4["4  evaluateSensors()：载体、头部、关节与对端"]
    G4 --> G5["5  resolveGimbalCommand()：模式同步、扫描、视觉"]
    G5 --> G6{"6  stepDualYawAndGimbal()：分配后可用头部直控？"}
    G6 -->|是| D["视觉或手动世界目标 → 头部惯性控制"]
    G6 -->|否| E["关节编码器路径，保留 Hold 或 Disabled"]
    D --> X["执行双轴 → 重读小 Yaw → 判定大 Yaw 授权"]
    E --> X
    X --> G7["7  stepVisionFeedbackAndFeeder()：AB 反馈与供球"]
    G7 --> G8{"8  publishInterboardAndCommit()：到 2 ms 发送点？"}
    G8 -->|是| P["提交航向、大 Yaw 请求与底盘命令"]
    G8 -->|否| B["已启动的 CAN1、CAN2 各提交一次，更新在线位和状态"]
    P --> B
    B --> G9["9  updateIndicatorsAndTelemetry()：声光与遥测"]
    G9 --> S["sleepUntilNext()"]
    S --> G1
```

### 1. acquireSnapshots() 与校验时刻

**先读完本轮异步输入，再取 `tick.now_us`。** 依次读载体 IMU、头部 IMU、Endpoint、小 Yaw、Pitch、命令观察快照，最后把遥控帧写入 `remote_frame_`，供快照中的引用使用。随后调用 `loop.beginCycle(kMaxCycleUs)`，其中 `kMaxCycleUs = 20000`。

若先取时间再读快照，高优先级 CAN 或 IMU 工作线程可在两步之间抢占并写入更晚的时间戳。校验时便会看到来自“未来”的样本，导致新鲜度判定失真。这个顺序约束针对本轮输入。下一阶段重新读取门控后的决策、执行后重读电机，都有各自用途。

### 2. updateOperatorAuthority() 确认本轮授权

`assessStartupAction()` 用相同的命令映射和小陀螺配置评估解锁后是否会产生动作。`RcControlAdapter::update()` 接收 `noAction()` 结果。对端从在线转为离线，或前后两个非零 boot ID 不同，立即 `withdraw()`，清除手动、导航保持及自主模式，回到 Safe。

遥控新鲜或 `navigation_hold` 才有操作授权。自主还要求 `navigation_active` 和 `setupReady()`。把模式、已接受的遥控时间戳和由 `start_event_id` 得到的会话交给 `CommandManager::setOperatorGate()`，取返回的行为版本，再读一次决策。`decision_matches` 要求快照成功、会话、版本和主模式均匹配，导航还要匹配自主行为。两种巡航档按同一行为处理。底盘命令另查时效和 `PermissionDenied`。

### 3. updateSpin() 计算小陀螺转速

`SpinController` 区分 `None / Manual / Cruise`。手动用 Shift 边沿锁存，Q/E 选择反向或正向满幅，也可用拨轮。手动与巡航交接时重置来源相关状态，避免沿用上个来源的锁存。巡航两档互切仍属同一来源。只有决策匹配、底盘命令新鲜、模式为 `BodyVelocity` 且权限通过，才满足 `body_command_ready`。`SpinSpeedProfile` 给出受加减速约束的 `applied_rad_s`。

### 4. evaluateSensors() 区分两套 IMU

- 板载 BMI088 经 `planarYawHeading()` 产生载体平面航向，要求有效且在 20 ms 内。头部 IMU 不替代这一参考。
- `HeadImuTracker::evaluate()` 检查头部姿态和角速度，输出欧拉角、投影后的 Yaw/Pitch 角速度、`usable`、`ready` 及参考变化标志。参考代次（epoch）变化会影响目标重建。上次来源为视觉时，失效期间和首次恢复时都重置分配器。
- 两轴都要求反馈新鲜、位置参考有效且有 `FeedbackPosition`，Pitch 另查位置有限。对端大 Yaw 要在线、反馈有效、含生产年龄的 `forwardedFresh()` 在 250 ms 内，且实测速率有限、绝对值不超过 `cal_.gimbal.big_yaw.velocity_limit_rad_s` 的 1.5 倍。

| HeadImuFault | 含义 | HeadImuFault | 含义 |
| --- | --- | --- | --- |
| 0 None | 无故障 | 5 QualityInvalid | 姿态质量无效 |
| 1 InitError | 启动错误 | 6 ReferenceInvalid | 姿态参考无效 |
| 2 NotRunning | 接收器未运行 | 7 QuaternionInvalid | 四元数无效 |
| 3 OrientationStale | 姿态过期 | 8 GyroNonFinite | 角速度含非有限值 |
| 4 GyroStale | 陀螺过期 | 9 PitchOutOfRange | 俯仰超出惯性控制范围 |

### 5. resolveGimbalCommand() 处理模式交接和视觉目标

1. 若未获权、决策不匹配或手动来源非 `KeyboardMouse`，先判断能否用本地 `Hold` 跨过约 10 ms 的命令线程同步窗口。仅当仍获权、上轮 Active、已有同会话决策、未拒绝权限且命令新鲜时保持，避免 J4310 短暂失能。其余情况置 `Disabled`。代码按上述条件判断，没有单独的 10 ms 定时器。
2. 保存原始速率，来源改变时重置分配器。`commands_.setPlantState()` 回传实测 Pitch 和有效位。首次进入巡航 `Scan` 时置 `scan_entry_pending_`。两轴有效且载体航向新鲜，再依次用实测位置重建 Yaw、Pitch 目标，两者都成功才清标志并重置手动目标。等待期间保持 Hold、Yaw 速率清零。
3. 区分 `vision_selected` 和 `vision_active`。已选视觉还需头部就绪、双轴有效、参考一致才能执行。条件不足时，有权且未被拒绝则 Hold，否则 Disabled。
4. AB 时间戳标记本地接收时刻。取非负接收年龄加 `vision_capture_latency_s`，总外推时间 `t` 最多 50 ms。两轴分别按 `角度 + 角速度 × t + 0.5 × 角加速度 × t²` 和 `角速度 + 角加速度 × t` 外推。

### 6. stepDualYawAndGimbal() 分配、执行、再授权

- 每轮先调用一次 `DualYawMotionAllocator::update()`。头部可用且载体新鲜时用两者角速度差和安装方向估计关节速度，否则取有效编码器速度或零。大 Yaw 参与分配还要求有运动请求、对端反馈有效且 armed、航向新鲜、小 Yaw 有效。按 `joint_reseed_requested` 重建小 Yaw 目标。
- 视觉激活时使用外推目标。非视觉的 Rate/Hold 在已获权、头部就绪、双轴有效时由 `ManualHeadTarget` 维护世界目标，按进入活动、来源切换、参考变化或扫描入口重建。两者都由 `HeadImuVisionController` 计算双轴直接输入。回退编码器路径时，Rate 优先用已分配的关节速率，否则按安装方向扣除新鲜载体角速度。退出有效直控会话时请求重启双轴速率会话。
- `GimbalExecutor::update()` 执行本轮输入，初始化失败则 `suspend()`。执行后重读小 Yaw，位置参考和位置反馈有效且 `yawTelemetry().output_valid` 才记为本地就绪。最近一次就绪可保留 **100 ms**。这只容忍本地短缺口，仍需设置就绪、操作和云台授权、决策匹配、对端在线、IMU 安装已确认。得到 `big_channel_authorized` 后还要航向新鲜才有 `big_channel_ready`。

### 7. stepVisionFeedbackAndFeeder() 更新反馈与供球

编入视觉时，每轮设置 AB `vision::Feedback`，自主获权选 `AutoAim`，其余选 `Idle`。头部就绪才复制原始姿态与陀螺测量，保留各自的采样时间戳。接收器反馈周期配置为 2000 µs。

`ShooterExecutor::update()` 接收来源时间戳、云台状态和 `shooter_constraints`。授权、版本或来源不符时禁用。已选视觉但无法执行时，视觉连续供球请求退至 `Ready` 并清零频率。当前 `require_permission` 和 `require_heat` 均为 false，带载条件仍待现场确认。

### 8. publishInterboardAndCommit() 分开板间发送与 CAN 提交

当 `now_ms >= next_send_ms_` 时，下次设为 `now_ms + 2`，目标 500 Hz。

| 提交顺序 | 数据与约束 |
| --- | --- |
| 1. `GimbalImuYaw` | 仅在对端在线且有非零发送方 boot ID 时提交。绑定接收方 ID，保留航向有效位、零点代次、采样序号和源年龄。 |
| 2. `BigYawRequest` | 带来源和命令年龄。通道获权选 `FollowCenter`，否则 Disabled。未就绪时目标速率为零，许可字段独立反映授权与就绪。 |
| 3. `ChassisCommand` | 普通导航掉线保持期间，决策匹配且有效戳命令为 Disabled 时，改发自主零速 `BodyVelocity` 保活。仍须过新鲜度和来源检查，否则禁用并清零三轴。手动或巡航满足条件时用小陀螺输出覆盖 wz。 |

无论是否到发送点，已启动的 CAN1（小 Yaw 与供球）和 CAN2（Pitch）每轮各 `commit()` 一次。负错误写入状态并记录对应提交失败。重读三台供球电机，以反馈新鲜度生成 `kGimbalMotorMask` 对应的在线位，位 9～13 依次为小 Yaw、Pitch、左摩擦轮、右摩擦轮、拨盘。最后调用 `setMotorStatus()` 和 `setStatus()`。

### 9. updateIndicatorsAndTelemetry() 输出诊断

`classifyBoardReason()` 按先命中者返回，顺序为 `InitFailed → RemoteStale → Disarmed → Configuration → ImuStale → PeerStale → FeedbackStale`，剩余按 Active 返回 `Ready` 或 `CommandStale`。头部 IMU 错误仅在已选视觉时进入对应判断。`BoardIndicator::update()` 同时接收活动位和执行错误，负错误可覆盖普通声光提示。`GimbalTelemetry::publish()` 使用本轮快照和执行结果，VOFA 布局为 [schema 113，32 个 float](../dev/云台双轴响应VOFA通道说明.md)，也支持 SirinLink V2。

## 底盘 ChassisApp::step() · 2000 µs / 500 Hz

```mermaid
flowchart TD
    C1["1  acquireSnapshots() → beginCycle(big_yaw_config_.max_cycle_us)"] --> B{"syncPeerSession()：有效对端 boot ID 改变？"}
    B -->|是| R["挂起四轮与大 Yaw 执行器"]
    B -->|否| C2["2  stepChassis()：授权、航向、展开角与平移换系"]
    R --> C2
    C2 --> M["ChassisMotionAdapter::update() → ChassisExecutor::update() 或挂起"]
    M --> C3{"3  stepBigYaw()：FollowCenter 且未开启 heading_lock？"}
    C3 -->|是| F{"车体陀螺有效且世界航向跟随成功？"}
    F -->|是| V["限幅关节目标速度"]
    F -->|否| H["保留 FollowCenter，目标关节速度清零"]
    C3 -->|否| X["BigYawExecutor::update() 或挂起"]
    V --> X
    H --> X
    X --> C4["4  commitBuses()：CAN1 → CAN2 → CAN3"]
    C4 --> C5["5  publishPeerState()：状态、反馈、九台电机在线位"]
    C5 --> C6["6  updateIndicatorsAndTelemetry()：声光与停机记录"]
    C6 --> S["sleepUntilNext()"]
    S --> C1
```

### 1. acquireSnapshots()、beginCycle() 与 syncPeerSession()

先读板间端点、裁判状态、车体 BMI088、大 Yaw 编码器，再调用 `loop.beginCycle(big_yaw_config_.max_cycle_us)`。`syncPeerSession()` 先用 `endpoint_.setReferee()` 发布裁判状态。原始帧由启动时注册的回调另行转发。若有效对端戳携带的 `sender_boot_id` 与缓存不同，更新缓存，并以 `WaitReason::Reference`、`-ESTALE` 依次挂起两个执行器。首次收到不同于初值的有效 ID 也走此路径，随后继续本轮检查。

### 2. stepChassis() 处理四舵轮

1. 复制 `rx.control.command`。全局动作必须为 `Active`、对端在线、本机 boot ID 非零且与命令接收方 ID 相符，否则置 `Disabled`。传入裁判的 `chassis_output`，当前 `require_permission=false`。
2. `body_heading_.update()` 接收车体快照、禁用标志和校验时刻。J4310 原生角每 25 rad 回绕，不能按整圈处理。检查 `native_unwrapped_position_valid` 和反馈原时间戳。正常使用 `feedback_timeout_ms`，驱动报告 Disabled 时放宽到 `retry_interval_ms + feedback_timeout_ms`，不刷新样本时间。
3. 车体 IMU 运行中、陀螺戳在 50 ms 内且 z 有限时采用实测转速，否则用命令 wz。`referenceV4ChassisToBody()` 使用展开角、前向零位、安装方向、减速比、纵横缩放和 `spin_rate × spin_heading_lead_s` 做平移换系。默认提前量为 0.04 s，角度无效时平移清零。
4. `ChassisMotionAdapter::update()` 结合本机航向、对端载体样本和会话处理命令。舵向和轮驱总线、底盘初始化、供电及对端在线共同决定传输就绪。`ChassisExecutor::update()` 执行，初始化失败则按 Configuration 挂起。

### 3. stepBigYaw() 处理大 Yaw

直接使用端点给出的 `rx.big_yaw_request`，不为过期请求续期。先按时间戳和模式分类。仅在 `FollowCenter` 且 `heading_lock_enabled=false` 时走世界航向跟随分支。

| BigYawGate | 条件与处理 |
| --- | --- |
| 0 None | 入口未记录阻断原因，执行器仍独立检查许可、时效与反馈。 |
| 1 PeerDisabled | 请求有戳，对端明确发送 Disabled。 |
| 3 BodyGyro | 车体 IMU 未运行、陀螺超过 50 ms 或向量含非有限值。 |
| 4 PeerImu | 车体陀螺有效，但跟随器返回负错误，先查对端载体航向。 |
| 5 MissingRequest | 端点没有有效请求戳，不能沿用上一帧。 |

`BigYawWorldHeadingFollower::step()` 使用对端载体航向、本机 gyro-z、世界目标速率及实际 dt。`dt_valid=false` 时传入 0 s，跳过积分。成功时按 `rate_abs_max_rad_s` 对关节速率限幅。航向暂失时保留 `FollowCenter`，令目标关节速率为零并置 `heading_hold`，避免仅因航向缺口就让 J4310 失能自由转动。未成功跟随且未开航向锁时重置跟随器。

最后将两端 boot ID、在线状态、载体样本和传输就绪交给 `BigYawExecutor::update()`，初始化失败则挂起。零速保持仍受执行器门控，不能跨越明确停机或过期请求。

### 4. commitBuses() 统一提交

每轮依次对已启动的 CAN1（舵向）、CAN2（轮驱）、CAN3（大 Yaw）各 `commit()` 一次。前两路负错误写入 `chassis_status.error`，CAN3 交给 `recordBigCommitError()` 记录错误变化。执行器初始化失败不会跳过已启动总线的提交。

### 5. publishPeerState() 回传状态

依次调用 `setStatus()`、`setBigYawFeedback()`，再读大 Yaw 和八台舵轮电机快照。按 `feedback_fresh` 置位，通过 `setMotorStatus(kChassisMotorMask, ...)` 发布。位 0～3 为舵向，4～7 为轮驱，两组均按 FL、FR、RL、RR 排列，位 8 为大 Yaw。在线位仅表示反馈新鲜。

### 6. updateIndicatorsAndTelemetry() 区分板级与单轴状态

四轮或大 Yaw 任一 Active 即视为板级活动。`classifyBoardReason()` 先看 `InitFailed`，再看 `PeerStale`，任一执行器等待反馈或 `heading_hold` 则报 `FeedbackStale`，最后按活动位返回 `Ready` 或 `CommandStale`。`BoardIndicator::update()` 优先取底盘负错误，否则取大 Yaw 错误。

`ChassisTelemetry::publish()` 使用同一批快照。`BigYawStopTracker` 保留请求撤回或退出 Active 时的门控、等待原因、错误、周期和驱动状态，便于捕捉短于输出间隔的事件。支持 SirinLink V2 和 [VOFA schema 109，49 个 float](../../applications/sentry_chassis/README.md)（I19=109）。VOFA 大 Yaw 活动位只反映该轴，可能与板级声光不同。

## 线程优先级与跨线程数据所有权

数字只列应用构造时显式指定的值。其他线程继承系统或模块配置，不能从调用顺序、轮询周期或发布频率推算优先级。

| 执行上下文 | 优先级与节拍 | 写入者与读取方式 |
| --- | --- | --- |
| 各板主线程 | 系统主线程优先级，云台 1 ms、底盘 2 ms | App 持有执行状态，串行更新各执行器，独占本板电机总线的周期提交。 |
| 载体、头部、车体 `ImuReceiver` | 三者均为优先级 2，轮询间隔 500 µs。两块 BMI088 采样周期均为 1000 µs | 接收器发布测量，主线程读取快照，保留传感器参考和采样戳。 |
| CAN 接收与电机反馈 | 驱动配置，可在主循环取样时更新 | 驱动维护反馈，应用读 `MotorSnapshot`，不由读者改写年龄。 |
| 遥控、导航、视觉、裁判与板间端点 | 接收器和端点配置，板间控制周期 2 ms | 接收端发布快照，应用用 `submit*`、`set*` 交付出站状态。裁判原始帧走回调。 |
| 命令线程 | CommandManager 配置，异步于控制周期 | 云台主线程持有 `RcControlAdapter`，写门控与实测状态。命令线程生成决策，主线程复核会话和版本。 |
| 声光与诊断发送 | 各模块工作线程配置 | 主线程提交状态和遥测。遥测帧中的引用仅在本次 `publish()` 内有效，后台按请求播放或发送，不能持有周期栈引用。 |

## 典型异常降级路径速查

| 触发条件 | 本轮行为 | 优先观察 |
| --- | --- | --- |
| InitFailed | 继续循环并记录错误。云台 `setupReady()` 检查命令、两条电机总线、云台、视觉控制配置与供电。底盘板级致命项为链路、裁判、底盘、大 Yaw 和供电。各执行路径单独判断。 | 启动事件的首个错误、`connections`、`motor_rail` |
| 手动档遥控断开 | 撤销手动运行权，停止沿用旧输入，未保持导航时可报 RemoteStale。 | UART5、遥控新鲜度、解锁会话 |
| 已获权的导航档遥控断开 | 允许 `navigation_hold` 保留自主选择。普通导航可发零速保活，巡航已有自己的命令。仍检查对端和决策。 | 最后接受的档位、行为版本、命令年龄 |
| 头部 IMU 失效 | 视觉直控退出，有权时转 Hold，手动可退到编码器路径。停止填入无效头部测量。 | CAN3、HeadImuFault、参考代次 |
| 载体 BMI088 失效 | 载体补偿清零，航向样本标无效。通道仍获权时请求零速 FollowCenter，底盘跟随失败时进入航向保持。 | 云台 SPI2、20 ms 航向年龄、底盘 Gate 4 |
| 对端离线或重启 | 云台检测离线边沿或 boot ID 变化时撤权。底盘离线时传输未就绪，收到新会话先挂起两执行器。 | 板间 UART、两端 boot ID、接收方绑定及原始年龄 |

本页描述软件路径。接线、实际周期抖动、机构方向、停机时限和带载表现仍需现场验收。
