# 板间协议 v4

> **定位**：从一包 UART 字节定位消息、会话、时效和拒收原因。  
> **权威源码**：[消息定义](../../include/communication/interboard/interboard_protocol.hpp) · [编解码](../../lib/communication/interboard_codec.cpp) · [会话](../../lib/communication/interboard_link.cpp) · [端点](../../lib/communication/interboard_endpoint.cpp)  
> **关键参数 / 不变量**：1 Mbps 8N1，小端，版本固定 4，帧长为载荷长度加 14 B。

云台 G（role 1）使用 USART10，底盘 C（role 2）使用 USART1。G 的 PE3 TX 接 C 的 PA10 RX，C 的 PA9 TX 接 G 的 PE2 RX，两板共地。物理配置见[实车资源表](../../config/vehicle/installed/README.md)。

## 帧结构与接收端校验流水线

```mermaid
flowchart TD
    A["0..1 同步字 A5 5A"] --> B["2 版本 04 · 3 发送角色 01 或 02"]
    B --> C["4..5 消息 ID · 6..7 长度 N · 8..11 帧序号"]
    C --> D["12 起 N 字节载荷 · 末尾 CRC16 两字节"]
    D --> E{"Parser：头合法且 N ≤ 128？"}
    E -->|否| R["丢 1 字节，重新找同步字"]
    E -->|是| F{"收齐 N + 14 字节？"}
    F -->|否| W["等待后续字节，超时则重同步"]
    F -->|是| H{"CRC16 匹配？"}
    H -->|否| R
    H -->|是| I{"messageIndex() 已知？"}
    I -->|否| U["unknown_messages 加一，跳过整帧"]
    I -->|是| J["记录末字节接收时间，送入 InterBoardLink"]
    J --> K{"对端角色且心跳会话成立？"}
    K -->|否| X["拒收，累计 rejected_frames"]
    K -->|是| L{"按 ID 检查帧序号、解码和会话字段"}
    L -->|失败| X
    L -->|通过| M["按生产序号更新缓存或交付分片"]
    M --> N["Endpoint::snapshot() 再检查在线与年龄"]
```

- 头长 12 B，载荷最多 128 B，整帧最多 142 B。多字节整数和 IEEE 754 浮点均按小端传输。CRC16/CCITT-FALSE 从同步字算到载荷末尾，初值 `0xFFFF`，多项式 `0x1021`，高位先移，结果低字节先发。
- [InterBoardParser](../../lib/communication/interboard_parser.cpp) 在后续 `consume()` 时处理半帧超时（默认 50 ms）或时钟倒退。队列满时丢最早一帧。`valid_frames` 只表示通过外层解析，继续查 `rejected_frames` 和应用门控。
- 首帧心跳先解码以确定会话。其他消息必须先见过有效心跳。同角色回环会被拒绝。帧序号按消息 ID 独立递增，允许跳号。

## 十种消息与发送节拍

`kMessageCount = 10`。下表为正式应用覆盖 [Endpoint 默认配置](../../include/communication/interboard/interboard_endpoint.hpp) 后的调度周期。应用写入缓存和串口实际发包各有节拍，传输忙或批次空间不足时可推迟。

| ID | MessageId | 方向 | 载荷 B | 调度与用途 |
| --- | --- | --- | ---: | --- |
| `0x0001` | Heartbeat | 双向 | 20 | 50 ms，报告启动身份 |
| `0x0101` | ChassisControl | G → C | 32 | 2 ms，云台系平移与旋转 |
| `0x0102` | ChassisConstraint | G → C | 20 | 20 ms，输出许可与功率约束，须看有效位 |
| `0x0103` | ChassisFeedback | C → G | 32 | 20 ms，底盘执行摘要 |
| `0x0201` | RefereeData | C → G | 29–128 | 按需，最小调度间隔 1 ms，裁判原始帧 |
| `0x0301` | OperatorControl | G → C | 36 | 可选，20 ms，正式应用没有提交该消息 |
| `0x0402` | BigYawRequest | G → C | 36 | 2 ms，大 Yaw 世界角速度意图或停止 |
| `0x0403` | BigYawFeedback | C → G | 24 | 2 ms，大 Yaw 关节速度与执行状态 |
| `0x0404` | GimbalImuYaw | G → C | 32 | 2 ms，载体 BMI088 航向 |
| `0x0501` | MotorStatus | 双向 | 8 | 50 ms，本板已知电机及反馈在线位 |

## Boot ID 与重启隔离

`InterBoardEndpoint::serviceOnce()` 首次运行生成非零本地 Boot ID。心跳超时为 200 ms。双方时钟独立，用本地接收时间和随包年龄判断时效。

```mermaid
sequenceDiagram
    participant G as 云台
    participant C as 底盘
    G->>C: 0x0001 声明 G1
    C->>G: 0x0001 声明 C1
    Note over G,C: 初次在线时记录已有命令和请求序号基线
    G->>C: 新生产的 0x0101 和 0x0402 绑定 C1
    G->>C: 0x0404 绑定 C1，发送方由心跳补齐
    C->>G: 0x0403 关节反馈
    alt 底盘重启
        C->>G: 0x0001 声明 C2
        Note over G: 隔离旧缓存，GimbalApp 撤销当前授权
        G-->>C: 残留目标 C1 的控制帧
        Note over C: 接收方身份不符，拒收
    else 云台重启
        G->>C: 0x0001 声明 G2
        Note over C: 清旧序号和缓存，挂起底盘与大 Yaw
    end
```

| 检查点 | 处理规则 |
| --- | --- |
| 心跳中断 | 离线时清控制缓存和未完成的解析帧，快照隐藏对端业务数据。重新在线时记录出站基线，运动命令须越过基线，停止可先发 |
| Boot ID 改变 | 清各 ID 序号与业务缓存，旧身份进入容量 8 的退役表。退役身份拒收，表满后拒绝再换身份，直至本机重启 |
| `0x0101` | 发送端要求命令在 100 ms 内。接收端只用更新的命令序号替换缓存，重复传输不刷新本地命令戳 |
| `0x0402` | `max(source_age_ms, command_age_ms)` 加接收后经过时间须在 100 ms 内。同一请求序号允许更新的线帧撤为 Disabled，不能借此续期或恢复 |
| `0x0403` / `0x0404` | 端点分别按生产年龄 100 ms、采样年龄 50 ms 检查。航向还核对双端身份、零点代次及样本序号，同代重复样本可撤销有效位 |
| `0x0501` | 超过心跳超时窗或对端离线时清空快照，回到未知。单轴离线只改变观测位 |

## 载荷逐字节速查

下文偏移均从 **payload[0]** 算起，抓整帧时加 12。`u8/u16/u32/u64` 表示无符号整数，`f32` 表示单精度浮点，布尔值只取 0 或 1。年龄单位为 ms。

### 心跳、行走与操作

| ID | 偏移与类型 | 字段顺序 |
| --- | --- | --- |
| `0x0001` | 0/1/2/3 u8 | role（须与头一致）、safety_state、ready、sync_requested |
| | 4/8 u32，12 u64 | active_reasons、sender_uptime_ms、sender_boot_id |
| `0x0101` | 0/1/2/3 u8 | mode、source、global_action、保留 0 |
| | 4/8/12 f32 | vx、vy（m/s）、wz（rad/s） |
| | 16/20 u32，24 u64 | active_reasons、命令 sequence、receiver_boot_id |
| `0x0102` | 0/1/2/3 u8 | output.valid、output.enabled、power_valid、保留 0 |
| | 4/8 f32，12/16 u32 | power_limit_w、buffer_energy_j、output_age_ms、power_age_ms |
| `0x0301` | 0/1 u8，2..3 保留 0 | run_allowed、emergency_stop，二者互斥 |
| | 4/8/12/16 u32 | source_sequence、source_age_ms、clear_event_id、clear_event_age_ms |
| | 20/28 u64 | sender_boot_id、receiver_boot_id，均非零 |

`0x0101` 接受 mode 0 Disabled、1 BodyVelocity、2 Spin，source 仅 0–4。底盘要求 `global_action=2`（Active）、在线且接收方 Boot ID 正确，再做[坐标换系](../applications/module-integration.md)。`0x0301` 无清除事件时年龄必须为 `UINT32_MAX`，有事件时运行与急停位都须清零。正式行走无需该消息。

### 大 Yaw 与载体航向

| ID | 偏移与类型 | 字段顺序 |
| --- | --- | --- |
| `0x0402` | 0/1/2/3 u8 | mode（0 Disabled，1 FollowCenter）、permission.valid、permission.enabled、保留 0 |
| | 4 f32，8/12/16 u32 | target_rate_rad_s、source_sequence、source_age_ms、command_age_ms |
| | 20 u64，28/32 u32 | receiver_boot_id、permission_age_ms、请求 sequence |
| `0x0404` | 0 u8，1..3 保留 0 | valid |
| | 4/8 f32 | yaw_rad、yaw_rate_rad_s |
| | 12/16/20 u32，24 u64 | source_age_ms、sample_sequence、zero_generation、receiver_boot_id |

- `0x0402` 的速度为世界系意图。底盘先做航向跟随，再由 [BigYawExecutor](../../lib/robotics/big_yaw_executor.cpp) 检查模式、速度、链路、目标身份、年龄及驱动反馈。当前执行器没有单独用两个 permission 位放行。
- `0x0404` 无发送方 Boot ID。接收方 ID 必须非零，航向绝对值 ≤ 3.142 rad，角速度绝对值 ≤ 35 rad/s，均须有限。有效样本还要求非零 zero_generation 且源年龄 ≤ 50 ms。

### 执行反馈

| ID | 偏移与类型 | 字段顺序 |
| --- | --- | --- |
| `0x0103` | 0/1/2/3 u8 | execution_state、safety_state、ready、armed |
| | 4/8/12 u32 | active_reasons、last_command_sequence、valid_fields（只允许低两位） |
| | 16/20/24/28 f32 | vx_m_s、vy_m_s、wz_rad_s、power_w |
| `0x0403` | 0/1/2/3 u8，4 f32 | execution_state、ready、armed、valid、actual_rate_rad_s |
| | 8/12/16/20 u32 | active_reasons、last_command_sequence、source_sequence、production_age_ms |

线上 execution_state 为 0 Waiting、1 Starting、2 Running、3 Stopping、4 Fault、5 Disabled。本地 Recovering 和 Ready 都编码为 1，EStopLatched 和 ConfigBlocked 都编码为 4。解码时 1/3 映射为 Recovering，4 映射为 ConfigBlocked，5 映射为 Waiting。用 `ready`、`armed` 和有效位辅助判断，禁止直接强转枚举。

### 0x0501 MotorStatus 双向电机状态

| 载荷偏移 | 整帧偏移 | 类型 | 字段 |
| --- | --- | --- | --- |
| 0..3 | 12..15 | u32LE | `known_mask`，发送方能判断哪些电机 |
| 4..7 | 16..19 | u32LE | `online_mask`，其中哪些电机具有新鲜反馈 |

载荷恰好 **8 B**，角色与序号来自帧头。`decodeMotorStatus()` 拒绝 `known_mask` 超出 `0x3FFF` 或 `online_mask & ~known_mask` 非零的帧。角色分工由两板发布函数确定，解码器检查全车掩码。

| 位 | 发送方 | 从低位到高位 |
| --- | --- | --- |
| 0..3 | 底盘 | 舵向 FL、FR、RL、RR |
| 4..7 | 底盘 | 轮驱 FL、FR、RL、RR |
| 8 | 底盘 | 大 Yaw |
| 9..13 | 云台 | 小 Yaw、Pitch、左摩擦轮、右摩擦轮、拨盘 |

[底盘](../../applications/sentry_chassis/src/chassis_app.cpp) 发布 `0x01FF`，[云台](../../applications/sentry_gimbal/src/gimbal_app.cpp) 发布 `0x3E00`。例如 `FF 01 00 00 FF 00 00 00` 表示底盘八台轮电机在线，大 Yaw 已知离线，云台五台未知。在线只说明 `feedback_fresh`。遥测的 [packVehicleMotorStatus()](../../include/robotics/messages/interboard.hpp) 另用每台两位编码，不能直接当作此载荷。

## 0x0201 RefereeData 分片与重组

```mermaid
flowchart TD
    A["底盘 USART10 接收裁判 A5 原帧"] --> B["RefereeReceiver 校验 CRC8 和 CRC16"]
    B --> C["submitRefereeFrame() 绑定云台 Boot ID，入 TX 队列"]
    C --> D["心跳和反馈优先，每片最多 100 B"]
    D --> E["0x0201 独立 v4 帧，更新 source_age_ms"]
    E --> F{"双端身份、传输 ID、总长、连续偏移与时间有效？"}
    F -->|否| X["拒收分片或丢弃未完成的重组"]
    F -->|是| G{"收到 total_size 字节？"}
    G -->|否| E
    G -->|是| H["进入 RX 队列，读取时再次核对会话和总龄"]
    H --> I["InterBoardRefereeSource 还原时间并重新解析 CRC"]
    I --> J["CommandManager 读取裁判状态"]
    I --> K["云台 USART1 TX 转发原帧给导航"]
```

| 偏移 | 类型 | 内容 |
| --- | --- | --- |
| 0/8 | u64 | sender_boot_id、receiver_boot_id |
| 16/20 | u32 | transfer_id、source_age_ms |
| 24/26 | u16 | total_size（9–256 B）、offset |
| 28 起 | bytes | 1–100 B，不能越过 total_size |

例如 237 B 原帧分成 100、100、37 B，偏移 0、100、200，载荷长度分别为 128、128、65 B。偏移 0 开始新重组，首尾片接收间隔 ≤ 100 ms。收发队列各容纳 8 个原帧，满时拒绝新帧。读取时末片源年龄加本地等待时间不得超过 300 ms。[接收源](../../lib/robotics/receiver_sources.cpp) 按 `receive_ms - source_age_ms` 交给裁判解析器，转发与操作解锁独立。
