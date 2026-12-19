# 板间协议 v4 契约

本文档定义云台板（role=1）与底盘板（role=2）之间的 **v4 线协议**，包括物理链路、帧结构、消息语义、Boot ID 会话边界以及 SkyWalker 扩展的 `0x0201` 裁判原始帧分片机制。

## 1. 物理链路与帧结构

- **物理连接**：云台 `USART10`（`PE3/PE2`）↔ 底盘 `USART1`（`PA9/PA10`），**1 Mbps（1000000 8N1）**（以 `config/vehicle/installed/{gimbal,chassis}.overlay` 为准；早期参考工程曾使用 460800）。
- **发送节拍**：云台主循环每 **2 ms（500 Hz）** 提交一次出站控制数据；底盘每 **2 ms（500 Hz）** 发布状态、反馈与在线位。
- **帧格式**：`A5 5A | version=04 | role:u8 | id:u16LE | payload_len:u16LE | frame_seq:u32LE | payload | crc16:u16LE`
  - 字节序：多字节整型与 IEEE754 `float` 均为小端（LE）。
  - 校验：CRC16/CCITT-FALSE（poly `0x1021`，init `0xffff`）；整帧长度 `payload_len + 14`，最大 142 字节。
  - 版本强校验：收发两端**硬检查 `version == 4`**，不做自动版本协商。

| ID | 方向 | Payload (B) | 用途 |
| --- | --- | ---: | --- |
| `0x0001` | 双向 | 20 | 心跳、源 Boot ID、在线状态与对端会话建立 |
| `0x0101` | 云台 → 底盘 | 32 | 底盘控制指令（**云台坐标系** `vx, vy` + `wz`） |
| `0x0102` | 云台 → 底盘 | 20 | 裁判许可及功率约束（可选） |
| `0x0103` | 底盘 → 云台 | 32 | 底盘执行状态反馈 |
| `0x0201` | 底盘 → 云台 | 29～128 | **SkyWalker 扩展**：裁判原始帧分片（需双板均运行本仓库固件） |
| `0x0301` | 云台 → 底盘 | 36 | 旧可选操作消息（**不再是运行前提**，正式应用不发送） |
| `0x0402` | 云台 → 底盘 | 36 | 大 Yaw 请求（仅 `mode = 0 / 1`，世界角速度语义） |
| `0x0403` | 底盘 → 云台 | 24 | 大 Yaw 状态与实测速度反馈 |
| `0x0404` | 云台 → 底盘 | 32 | 载体 IMU 航向及偏航角速度（固定 32 B，无发送方 Boot ID） |

## 2. 会话建立、Boot ID 绑定与重启隔离

v4 协议已移除旧版 `resume_generation`，改由 **双板 Boot ID + 真实生产年龄 + 接收方绑定** 共同防止过期命令或跨重启残留帧误驱动电机：

```mermaid
sequenceDiagram
    participant G as 云台板 (boot_G)
    participant C as 底盘板 (boot_C)

    G->>C: 0x0001 心跳 (sender_boot = boot_G)
    C->>G: 0x0001 心跳 (sender_boot = boot_C)
    Note over G,C: 双方确认在线并锁定对端 Boot ID

    loop 每 2 ms (500 Hz)
        G->>C: 0x0404 载体航向 (target_boot = boot_C, sample_age_ms)
        G->>C: 0x0402 大 Yaw 请求 (target_boot = boot_C, source_age, cmd_age)
        G->>C: 0x0101 底盘行走 (target_boot = boot_C, global_action=Active)
        C->>G: 0x0103 底盘反馈 + 0x0403 大 Yaw 反馈 + 0x0201 裁判分片
    end

    Note over C: 异常场景：底盘板复位重启，生成新 boot_C2
    C->>G: 0x0001 心跳 (sender_boot = boot_C2)
    Note over G: 检测到对端离线或 boot_C ≠ boot_C2<br/>立即 withdraw() 撤销操作授权，退回 Safe
    Note over C: 若云台重启 (boot_G → boot_G2)<br/>底盘 syncPeerSession() 立即挂起四轮与大 Yaw 执行器
```

**关键时效约束**：
- 通信重发与快照读取**绝不刷新**原始输入生产时间（`source_age` / `cmd_age` / `sample_age`）。
- 仅单台电机断线/恢复**不会**改变 Boot ID，也**不会**撤销双板操作授权；只有真实对端离线、板卡重启或遥控停机才触发授权撤销。

## 3. 核心消息字段语义

### `0x0101` 底盘行走（32 B）

| Offset | 类型 | 含义 |
| ---: | --- | --- |
| `0..3` | `u8 × 4` | `mode`、`source`、`global_action`、保留 0 |
| `4, 8, 12` | `f32` | `vx`、`vy`（云台系 m/s）、`wz`（rad/s，逆时针为正） |
| `16, 20` | `u32` | `active_reasons`、源命令 `sequence` |
| `24` | `u64` | 目标底盘 Boot ID |

- `mode`：`0 = Disabled`，`1 = BodyVelocity`（`2 = Spin` 编码保留，正式云台只发 `0 / 1`）。
- `global_action`：`2 = Active` 才请求运动；`0 = Disable` 为停止。**不再需要 `0x0301` 才能执行**。
- 底盘根据大 Yaw 展开绝对角与标定前向零位将云台系 `(vx, vy)` 旋转至车体系；关节角无效时平移必须清零。

### `0x0402` 大 Yaw 世界角速度（36 B）

| Offset | 类型 | 含义 |
| ---: | --- | --- |
| `0..3` | `u8 × 4` | `mode`（`0 = Disabled`、`1 = FollowCenter`）、`permission_valid`、`permission_enabled`、保留 0 |
| `4` | `f32` | 目标**头部对世界**偏航角速度（rad/s） |
| `8, 12, 16` | `u32` | 源 `sequence`、源年龄、命令年龄 |
| `20` | `u64` | 目标底盘 Boot ID |
| `28, 32` | `u32` | 许可年龄、请求 `sequence` |

- `mode = 1` 严格表示**头部对世界角速度**，不再解释为大 Yaw 关节相对速度。
- 底盘 `BigYawWorldHeadingFollower` 结合本板 BMI088 车体 `gyro-z` 与 `0x0404` 载体航向解算关节目标速度；来源年龄、命令年龄、接收 Boot ID、许可或反馈失效时停止输出。

### `0x0404` 载体 IMU 航向（32 B）

| Offset | 类型 | 含义 |
| ---: | --- | --- |
| `0..3` | `u8 + 3B` | `valid`（`0 / 1`）、保留 0 |
| `4, 8` | `f32` | 相对启动软件零位的航向（rad）、载体世界偏航率（rad/s） |
| `12, 16, 20` | `u32` | 真实采样年龄（ms）、`sample_sequence`、`zero_generation` |
| `24` | `u64` | 目标底盘 Boot ID |

- 固定 32 字节，**不含发送方 Boot ID**；接收侧从已接受心跳关联发送方会话。
- 源样本年龄有效窗为 **50 ms**，不能因重发延长。

### `0x0103` / `0x0403` 执行状态映射

线上状态沿用参考枚举：`0 Waiting`、`1 Starting`、`2 Running`、`3 Stopping`、`4 Fault`、`5 Disabled`。SkyWalker 内部 `ExecutionState` 与此不同，编解码必须显式映射，禁止直接 `static_cast`。`ready` / `armed` 仅作观测，不替代有效运动命令。

## 4. SkyWalker 扩展：`0x0201` 裁判原始帧分片与重组

底盘独享物理裁判串口，通过 `0x0201` 将校验通过的裁判原始帧分片转发给云台，供云台裁判许可源与导航上位机共用：

```mermaid
flowchart LR
    UART["底盘 USART10 (PE2)<br/>115200 8N1 裁判输入"] --> CRC1["底盘裁判帧解析<br/>CRC8 / CRC16 校验"]
    CRC1 --> FRAG["按最多 100 B 分片<br/>封装 0x0201 (TX 队列 ≤ 8 帧)<br/>优先发心跳与反馈，余量发分片"]
    FRAG --> LINK["板间 v4 1 Mbps<br/>(附带底层帧 CRC16)"]
    LINK --> REASM["云台连续偏移重组<br/>校验双板 Boot ID · 传输 ID · 总长<br/>分片时限 ≤ 100 ms · 总龄 ≤ 300 ms"]
    REASM --> CRC2["云台二次校验原始裁判 CRC"]
    CRC2 --> SRC["InterBoardRefereeSource<br/>(保留原始传输年龄)"]
    CRC2 --> NAV["云台 USART1 (PA9 TX)<br/>921600 转发至导航上位机"]
```

| Payload Offset | 类型 | 含义 |
| ---: | --- | --- |
| `0` | `u64LE` | 底盘发送方 Boot ID |
| `8` | `u64LE` | 目标云台 Boot ID |
| `16` | `u32LE` | 原始帧传输 ID（同一原始帧各分片相同） |
| `20` | `u32LE` | 原始帧在底盘入队后的年龄（ms） |
| `24` | `u16LE` | 原始帧总长度（9～256 字节） |
| `26` | `u16LE` | 当前分片在原始帧中的字节偏移 |
| `28` | `bytes` | 1～100 字节原始裁判帧切片 |

- 重组必须从偏移 0 开始连续拼接；失联、重启、缺片或队满（收发队列各上限 8 帧）时直接丢弃，不重放历史状态。
- 裁判转发不依赖遥控解锁，也不代替运动输出授权。
