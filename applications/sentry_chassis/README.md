# 哨兵底盘应用

> **定位**：接入裁判与板间数据，排查四轮、大 Yaw 和最近一次停机。  
> **权威源码**：[chassis_app.cpp](src/chassis_app.cpp) · [chassis_telemetry.cpp](src/chassis_telemetry.cpp) · [vehicle_diagnostics.cpp](../../lib/robotics/vehicle_diagnostics.cpp) · [big_yaw_executor.cpp](../../lib/robotics/big_yaw_executor.cpp)  
> **关键参数 / 不变量**：500 Hz，CAN1 舵向、CAN2 轮驱、CAN3 大 Yaw。VOFA 共 49 路，I19=109。

## 构建与接线

从仓库根目录构建。先用[分阶段工程](../../samples/bringup/README.md)确认板间、单轴和各轮方向。架空车轮并隔离动力，核对底盘探针后烧录。

```bash
west build -p -b dm_mc02/stm32h723xx -d build/sentry_chassis applications/sentry_chassis
west flash -d build/sentry_chassis
```

| 端口 | 连接与使用 |
| --- | --- |
| USART1 PA9 TX / PA10 RX | 交叉接云台 USART10，共地，板间 v4 1 Mbps 8N1 |
| USART10 PE2 RX | 裁判 TX，共地，原生 TTL 115200 8N1，单向接收可留空 PE3 TX |
| UART7 PE8 TX / PE7 RX | 诊断 921600 8N1，默认 VOFA，支持 Log、Off 和 SirinLink V2 底盘目录 |
| CAN1 / CAN2 | GM6020 ×4 / M3508 ×4，FL、FR、RL、RR 的 ID 依次为 1、4、2、3 |
| CAN3 | J4310 原生速度，当前 reference_big_yaw 为 ID 6、Master ID `0x11` |

[main.cpp](src/main.cpp) 静态构造 [ChassisApp](src/chassis_app.hpp)。每 2 ms 采样并同步会话，分别执行行走和大 Yaw，提交三路 CAN，发布反馈与电机位 0..8，最后更新指示和遥测。见[六步控制循环](../../docs/applications/main-loop-flow.md)。

## 裁判转发与大 Yaw 门控

```mermaid
flowchart TD
    A["USART10 · RefereeReceiver"] --> B["原帧 CRC8 和 CRC16 通过"]
    B --> C["submitRefereeFrame() → 0x0201 分片"]
    C --> D["云台重组再解析 → USART1 转发导航"]
    B --> E["本地裁判状态 → stepChassis()"]
    P["USART1 · InterBoardEndpoint"] --> Q{"0x0402 请求存在且 FollowCenter？"}
    Q -->|否| N["MissingRequest 或 PeerDisabled"]
    Q -->|是| G{"车体 gyro 和 0x0404 跟随有效？"}
    G -->|否| H["BodyGyro 或 PeerImu<br/>heading_hold，关节目标为零"]
    G -->|是| V["世界航向跟随 → 关节速度限幅"]
    N --> X["BigYawExecutor::update()"]
    H --> X
    V --> X
    X --> J["核对模式、Boot ID、年龄、反馈与周期"]
    J --> K["CAN3 提交 · 0x0403 反馈"]
```

- **裁判**。默认 RM2027。完整原帧可转发未知命令号，每片最多 100 B。底盘读取 `chassis_output`，当前 `require_permission=false`，未启用实测功率闭环。
- **行走**。`0x0101` 要求 Active、在线和目标 Boot ID 匹配。使用 J4310 的连续展开角和前向零位 0.048638 rad 换系，展开角无效时清平移。轮径、轮距、零位与限位需实测。见[换系公式](../../docs/applications/module-integration.md)。
- **大 Yaw**。`0x0402` 是独立请求，运行无需 `0x0301`。体陀螺或载体航向失效时保持 FollowCenter 并请求零关节速度。原生后端按电机轴 45 rad/s² 限斜率。对端身份改变时两执行器先挂起。

## VOFA schema 109 全部 49 通道

先核对 **I0=1、I19=109**。I0–I18 为通用头和大 Yaw 状态，I19–I48 为扩展。序号、时间、丢包数的双通道值按 `低位 + 65536 × 高位` 还原。无效测量可为 NaN。

| 通道 | 字段 | 单位或读法 |
| --- | --- | --- |
| I0 | 基础格式 | 1 |
| I1 / I2 | 诊断序号 | 低 / 高 16 位 |
| I3 / I4 | 本机采样时间 | ms，低 / 高 16 位 |
| I5 | 大 Yaw DiagnosticReason | 另看板级声光，二者覆盖范围不同 |
| I6 / I7 | 反馈有效 / feedback.armed | 大 Yaw 当前状态 |
| I8 / I9 | 关节目标 / 实测速度 | rad/s，I8 在斜率限制前 |
| I10 | 请求本地接收年龄 | ms，无请求为 −1，不含随包源年龄 |
| I11 | 控制周期 | µs，停机后锁存 |
| I12 | 电机反馈力矩 | N·m，结合 I6 看新鲜度 |
| I13 / I14 | WaitReason / 错误码 | 停机后锁存，错误有回退规则 |
| I15 / I16 | 诊断丢包数 | 低 / 高 16 位 |
| I17 | MotorState | 0 Offline，1 Disabled，2 Enabling，3 Active，4 Fault |
| I18 | BigYawGate | 停机后锁存 |
| I19 | 扩展布局 | 109 |
| I20 / I21 | 当前 BigYawGate / WaitReason | 对照下表 |
| I22 | 对端航向有效 | `0x0404.valid` |
| I23 / I24 | 载体世界航向 / 角速度 | rad / rad/s |
| I25 | 车体 gyro-z | rad/s，非 Running 或超过 50 ms 为 NaN |
| I26 | 请求的世界角速度 | rad/s |
| I27 / I28 | 捕获目标航向 / 航向误差 | rad |
| I29 | 斜率限制后暂存的关节速度 | rad/s，未暂存为 NaN |
| I30 / I31 | 原生角 / 连续展开角 | rad |
| I32 | 原生回绕计数 | 每个跨度 25 rad |
| I33 / I34 | 当前 DM 驱动状态 / 最近 Motor 故障原因 | 原生状态码 / FaultReason |
| I35 | 停机计数 | 低 16 位 |
| I36 / I37 | 最近停机时间 | ms，低 / 高 16 位 |
| I38 | 航向捕获计数 | 低 16 位 |
| I39 | 最近捕获原因 | 1 初始化或参考重建，2 持续零请求 |
| I40 | 速率环积分项 | rad/s |
| I41 | 停机时 DM 驱动状态 | 捕获时无效记 −1 |
| I42 / I43 | 最近捕获时间 | ms，低 / 高 16 位 |
| I44 | 进入 ±π/2 航向误差限幅的次数 | 低 16 位 |
| I45 | 最近记录的 CAN3 commit 错误 | 返回码 |
| I46 | 航向修正后的世界速率 | rad/s，扣车体速率前 |
| I47 / I48 | 保留 | 0 / 0 |

## BigYawGate 与 WaitReason 速查

[BigYawStopTracker](src/chassis_telemetry.hpp) 每轮观察 requested 或 armed 的下降沿。首次事件前 I11、I13、I14、I18 随当前状态更新，之后保存最近一次事件直至下次中断或重启。主动停止也会覆盖记录，先保存波形。

| BigYawGate（I18 / I20） | 含义与首查项 |
| --- | --- |
| 0 None | 入口未阻断，继续看执行器原因 |
| 1 PeerDisabled | 对端发 Disabled，查云台授权和小 Yaw 输出 |
| 3 BodyGyro | 车体陀螺无效，查 I25 |
| 4 PeerImu | 跟随器返回错误，先查 I22–I24、样本年龄和参考代次 |
| 5 MissingRequest | 请求缺失或已由端点清除，查 I10 和板间心跳 |

| [WaitReason](../../include/robotics/execution/run_status.hpp)（I13 / I21） | 含义与首查项 |
| --- | --- |
| 0 None | 无等待 |
| 1 Command | 模式、速度范围和源年龄 |
| 2 Transport | 对端在线、接收方 Boot ID 和传输就绪 |
| 3 Feedback | CAN3 速度反馈、使能和输出许可 |
| 4 Reference | 会话切换或参考无效 |
| 5 Configuration | 初始化与后端配置 |
| 6 Drive | 驱动使能或暂存失败 |
| 7 Power | 功率条件，通用枚举 |
| 8 Cycle | 首轮、时钟不前进或间隔超过 20000 µs |

例如 I18=0、I13=3、I20=0、I21=0 时，最近一次中断在反馈路径，当前已无等待。I14 优先显示大 Yaw 或电源初始化错误，停机事件用执行错误或 `last_fault.error`，无事件时用执行或提交错误。结果为零时通用编码还会回退到 `first_error_`，须结合 I35 和时间判断。

另查[共享配置](../../config/vehicle/installed/README.md)、[板间协议](../../docs/protocols/interboard-v4.md)与[云台输入](../sentry_gimbal/README.md)。
