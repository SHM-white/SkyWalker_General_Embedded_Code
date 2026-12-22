# 通信层总览：AsyncUart、DR16、裁判、导航、视觉与板间

通信层负责收发字节、解析协议和发布带时间戳的快照。机器人层根据快照判断权限、时效和控制动作。

每个 `AsyncUart` 由一个通信线程驱动。UART 回调搬运字节并记录到达时间，协议解析在工作线程进行。接收器默认优先级为 6，每轮休眠 1 ms。读取快照不会更新原始时间戳。

**源码**　[AsyncUart](../../../include/communication/async_uart.hpp) · [RemoteReceiver](../../../include/communication/remote/remote_receiver.hpp) · [RefereeReceiver](../../../include/communication/referee/referee_receiver.hpp) · [NavigationReceiver](../../../include/communication/navigation/navigation_receiver.hpp) · [VisionReceiver](../../../include/communication/vision/vision_receiver.hpp) · [InterBoardProtocol](../../../include/communication/interboard/interboard_protocol.hpp) · [InterBoardEndpoint](../../../include/communication/interboard/interboard_endpoint.hpp)

## 模块总览与实车端口映射

| 模块 | 传输后端与实车端口（MC02） | 上游输入 | 下游输出 | 样例 / 深入文档 |
| --- | --- | --- | --- | --- |
| `AsyncUart` | Zephyr Async DMA / IRQ FIFO 自动回退 | UART / USB CDC ACM 字节流 | 带毫秒戳与代次的 64B `RxChunk` | [UART DMA 说明](../../guides/uart-dma.md) |
| `RemoteReceiver` | 云台 `UART5`（100000 8E1，RX DMA） | DR16 18 字节遥控帧 | 非消费 `Snapshot` + 32 帧 `nextFrame()` 队列 | [DR16 样例](../../../samples/communication/dr16/README.md) |
| `RefereeReceiver` | 底盘 `USART10`（115200 8N1，DMA） | 裁判原始帧（默认 RM2027） | `RefereeState` 快照 + 原始帧回调转发 | [裁判样例](../../../samples/communication/referee/README.md) |
| `NavigationReceiver` | 云台 `USART1`（921600 8N1，DMA） | 9B `AA 06` 速度帧、5B `AA 02` 模式帧 | 速度与巡航快照 + 裁判帧反向转发（TX） | [双主控应用](../../applications/dual-controller.md) |
| `VisionReceiver` | 云台 `cdc_acm_uart0`（PA11/PA12，IRQ） | 上位机 29B AB 自瞄帧 | `AimCommand` 快照 + 43B 姿态反馈上行 | [视觉与 AB 协议](vision.md) |
| `InterBoardEndpoint` | 云台 `USART10` ↔ 底盘 `USART1`（**1 Mbps 8N1**） | v4 十类业务帧（UART / RS485 / CAN） | 双板心跳、控制、航向、裁判分片与状态快照 | [板间三传输后端](interboard-transports.md) · [协议 v4](../../protocols/interboard-v4.md) |

业务线程按需读取各接收器或端点的快照，并独立核对时间戳、会话身份与新鲜度。遥控到电机、双板协同到本地安全的完整调用链见[模块联动](../../applications/module-integration.md)。

## `AsyncUart`：双缓冲 DMA 与 IRQ 自动回退

`AsyncUart` 是所有串口与虚拟串口协议的统一边界：

- **双缓冲 DMA 路径**：`DmaBuffers` 含两块 32 字节对齐的 128B RX 缓冲（`rx[2][128]`）与一块 256B TX 缓冲（`tx[256]`），在开启 D-Cache（如 STM32H7）时必须静态声明并带 `__nocache` 属性且不写初始化器（避免写入 `NOLOAD` 段）。
- **自动 IRQ 回退（`enterIrqMode()`）**：当底层设备不支持 Zephyr Async API（如 `cdc_acm_uart0` USB CDC ACM 或未配置 DMA 通道的 UART），`uart_callback_set()` 或 `uart_rx_enable()` 返回 `-ENOSYS` / `-ENOTSUP` 时，`AsyncUart` 自动切换至中断 FIFO 模式（`irqCallback` / `drainIrq` / `fillIrq`），对外接口与代次语义完全一致，不消耗任何 UART DMA 通道。
- **单所有者与溢出恢复**：每个实例仅由一个通信线程调用 `init()` / `service()` / `read()` / `send()`；回调仅切分为至多 64 字节的 `RxChunk` 写入 8 项 `k_msgq`。队列满、RX 停止或禁用均递增 `generation_`，`read()` 检测到代次变化返回 `-EOVERFLOW`，调用方必须立即丢弃半包。只有 `UART_RX_DISABLED` 会在这两个事件中置位 `rx_disabled_`，由 `service()` 尝试重启。

```mermaid
flowchart LR
    Init["init()<br/>检查设备就绪与消息队列"] --> Probe{"uart_callback_set()<br/>& uart_rx_enable()"}

    Probe -->|"返回 0<br/>硬件 UART DMA"| DmaRx["双缓冲 RX DMA<br/>dma_.rx[0..1] (2×128B)<br/>BUF_REQUEST / BUF_RELEASED 交替切换"]
    Probe -->|"返回 -ENOSYS / -ENOTSUP<br/>USB CDC ACM / 无 DMA UART"| IrqMode["enterIrqMode()<br/>uart_irq_rx_enable()<br/>不占用 DMA 通道"]

    DmaRx -->|"UART_RX_RDY"| Slice["切分为至多 64 B 的 RxChunk<br/>打 k_uptime_get() 原始时间戳<br/>附带当前 generation_"]
    IrqMode -->|"irqCallback 调用 drainIrq()"| Slice

    Slice --> Queue{"k_msgq_put(8项, K_NO_WAIT)"}
    Queue -->|"入队成功"| Read["read(chunk)<br/>校验 observed_generation_"]
    Queue -->|"队列满"| Drop["atomic_inc(generation_)<br/>atomic_inc(dropped_)"]

    DmaRx -->|"UART_RX_STOPPED"| Stopped["仅递增 generation_"]
    DmaRx -->|"UART_RX_DISABLED"| RxStop["递增 generation_，设置 rx_disabled_"]
    Stopped --> Overflow
    RxStop --> Overflow
    Drop --> Overflow
    RxStop -->|"service(now_ms)<br/>重试间隔 100 ms"| Restart["startRx() 重启 DMA"]

    Read -->|"代次变化"| Overflow["返回 -EOVERFLOW<br/>更新 observed_generation_"]
    Overflow --> Discard["上层解析器必须调用<br/>discardPartial() / invalidate()"]
    Read -->|"代次一致"| Parser["送入协议解析器<br/>按 chunk.timestamp_ms 解析"]

    TxReq["send(buf, len, timeout_ms)"] --> TxCheck{"irq_mode_?"}
    TxCheck -->|"DMA 模式"| DmaTx["拷贝至 dma_.tx[256]<br/>uart_tx()；超时由 service() abort"]
    TxCheck -->|"IRQ 模式"| IrqTx["拷贝至 dma_.tx[256]<br/>uart_irq_tx_enable 后调用 fillIrq()"]
```

- `send()` 最大 256 字节、超时 1–1000 ms（默认 20 ms）；发送忙返回 `-EAGAIN`。DMA 提交成功后，`tx_busy_` 由 `UART_TX_DONE` 或 `UART_TX_ABORTED` 释放，`service(now_ms)` 超时触发 `uart_tx_abort()`；IRQ 模式下 `service()` 超时直接关闭 TX 中断并置 `tx_error_ = -ETIMEDOUT`。
- `txError()` 在 `!txBusy()` 后返回最近一次发送结果，供上层传输层与统计计数使用。

## DR16 遥控：`Dr16Decoder`、`RemoteService` 与 `RemoteReceiver`

`Dr16Decoder` 解码固定 18 字节 DR16 帧（四摇杆、左右三段拨杆、鼠标 XYZ 与左右键、键盘 bitmask 及可选拨轮扩展）：

- 通道中心 `1024`、合法范围 `364–1684`、默认 `center_deadband = 0`（应用层按需配置死区）。
- `decode_wheel = true` 默认解析字节偏移 16–17 的拨轮；若接收机将其作为保留字段，须显式关闭使 `analog.wheel = 0`。
- `RemoteService` 默认 `assembly_gap_ms = 10`、`offline_timeout_ms = 100`，内部维护 32 项 `frames_` 原始帧队列供命令线程逐帧消费边沿事件。
- 硬件映射：MC02 为 `UART5`，C 板为 `USART3`，均由 `remote-uart` alias 提供 **100000 baud、8E1** 与 RX DMA。

`RemoteReceiver` 组合 `AsyncUart`、`RemoteService` 与 `Latest<Snapshot>`，后台线程（`CONFIG_SKYWALKER_REMOTE_RX_STACK_SIZE = 3072`、默认优先级 6）每 1 ms 最多读取 8 个 chunk，遇到 `-EOVERFLOW` 时调用 `service_.discardPartial()`（同时清空半帧与标记帧队列丢失）。

| 接口 / 字段 | 语义 |
| --- | --- |
| `start()` | 校验配置并创建后台线程；返回 0 不代表 UART 已就绪，非法配置 `-EINVAL`，重复启动 `-EALREADY` |
| `snapshot(out)` | 多读者线程安全；争锁返回 `-EAGAIN` 时保留调用方旧值，但仍按 `offline_timeout_ms` 刷新其 `remote.online` |
| `nextFrame(out)` | 单一命令线程消费原始解码帧与原始戳（用于鼠标单击/连点边沿检测）；ISR 调用返回 `-EWOULDBLOCK` |
| `state` / `uart_error` | `NotStarted` / `Starting` / `Running` / `InitFailed`；初始化失败后每 100 ms 自动重试 |
| `rx_chunks` / `resets` / `dropped` | 成功读块数 / `-EOVERFLOW` 断流重置次数 / UART 消息队列丢块数 |

## 裁判系统：`RefereeParser`、`RefereeService` 与 `RefereeReceiver`

`RefereeParser` 按构建期 Kconfig 互斥选择协议版本，**运行时不靠 payload 长度猜测版本**：

- `CONFIG_SKYWALKER_REFEREE_RM2027`（默认，RoboMaster 2027 V1.0.0）或 `CONFIG_SKYWALKER_REFEREE_RM2026`（RoboMaster 2026 V1.3.0）。
- 严格校验 `0xA5` 帧头、CRC8、长度与 CRC16；识别 `0x0201`（机器人 ID、云台/底盘/发射机构输出许可、底盘功率上限）与 `0x0202`（缓冲能量等功率状态），保留字段绝不伪装成实测功率。
- 支持通过 `setFrameHandler(handler, context)` 注册同步零拷贝回调，每个通过 CRC 校验的完整原始帧（含未解码命令 ID）都会触发回调，供底盘板透明分片转发给云台板及导航上位机。

`RefereeReceiver` 已内置独立后台线程（`CONFIG_SKYWALKER_REFEREE_RX_STACK_SIZE = 3072`、默认优先级 6，1 ms 轮询，默认离线超时 `500 ms`），**无需外部手动轮询**：

| 方法 | 契约 |
| --- | --- |
| `int setFrameHandler(handler, context)` | 必须在 `start()` 前调用（已启动返回 `-EBUSY`，ISR 返回 `-EWOULDBLOCK`）；回调在接收线程执行，禁止阻塞 |
| `int start()` | 线程上下文调用，创建后台接收线程；`timeout_ms == 0` 返回 `-EINVAL`，重复启动 `-EALREADY`，ISR `-EWOULDBLOCK` |
| `Snapshot snapshot() const` | 多读者安全值拷贝；读取时按 `core::monotonicTimeUs() / 1000` 重新校验 `online` 时效，接收线程卡顿也不会维持旧在线状态 |

实车部署中，底盘 `sentry_chassis` 在 `USART10`（115200 8N1）上运行 `RefereeReceiver`，通过 `setFrameHandler()` 将原始帧调用 `InterBoardEndpoint::submitRefereeFrame()` 打包为板间 `RefereeData` 分片（板间 ID `0x0201` 与裁判命令 ID 分属两个协议）发往云台；云台端由 `InterBoardRefereeSource` 重组并解码，同时可通过回调把原始帧转发给 `NavigationReceiver`。

## 导航串口：`NavigationProtocol` 与 `NavigationReceiver`

`NavigationReceiver` 运行在云台 `USART1`（**921600 8N1**，栈 2048B、默认优先级 6，1 ms 周期），负责双工通信：

- **下行速度命令（RX）** 固定 9 字节 `0xAA 0x06 vx_le16 vy_le16 wz_le16 xor8`，速度为有符号 `int16 / 1000`（单位 m/s 与 rad/s，+X 前、+Y 左、+wz 逆时针，位于云台坐标系）。
- **下行巡航模式（RX，可选）** 固定 7 字节 `0xAA 0x04 0x01 flags spin_rate_le16 xor8`，可与速度帧交替发送。`flags` 的 `bit0` 请求巡航扫描，`bit1` 请求巡航小陀螺（含扫描），`bit2..7` 必须为零；`spin_rate` 为有符号 `int16 / 1000` rad/s（正逆时针、负顺时针，填 `0` 沿用下位机默认变速曲线）。未知命令或保留位置位的帧会被丢弃。

两种下行帧的 `xor8` 均为从帧头到末个数据字节的逐字节异或结果。半包超时为 `partial_timeout_us = 20000`（20 ms）。遇到 `-EOVERFLOW` 或传输错误时，`protocol_.invalidate()` 同时作废速度、巡航命令和半包。两种命令共用 `navigation_timeout_us`，各自维护时间戳与序号，互不续期。

仅在自主档且启用导航接收与巡航时，进入该档后收到的新鲜模式帧才与遥控器的两档巡航请求取逻辑或。任一方请求小陀螺时优先执行巡航小陀螺，否则任一方请求扫描时执行巡航扫描。`flags = 0`、缺帧或超时只撤销串口请求，遥控器选择仍然有效。

- **上行裁判原始帧转发（TX）**：`forwardRefereeFrame(bytes, size)` 为线程上下文非阻塞接口，拷贝完整帧（≤256B）至 8 项发送队列；接收线程优先排空 RX 后再发送，排队超过 `300 ms` 的过期帧直接丢弃计数（`forward_dropped`），不阻塞控制链路。

## 视觉链路与 AB 协议

视觉模块由 `AbProtocol`、`VisionLink` 与 `VisionReceiver` 组成，通过值类型交换数据。正式云台 `sentry_gimbal` 通过板载全速 **USB CDC ACM（`cdc_acm_uart0`，PA11/PA12）** 走 `AsyncUart` 自动 IRQ 模式接入上位机（零 UART DMA 占用），每 **2 ms（500 Hz）** 尝试回传 43B 姿态反馈并接收 29B 自瞄指令。完整线格式、CRC16（`0xFFFF / 0x8408`）与自瞄延迟外推见[视觉链路与 AB 协议](vision.md)。

## 板间协议 v4 与 `InterBoardEndpoint`

`InterBoardCodec` 统一封装 v4 帧，最大 payload 128 字节、最大整帧 142 字节（拒绝任何非 v4 帧）：

```text
0..1    0xA5 0x5A          帧头
2       4                  协议版本 (kInterBoardProtocolVersion = 4)
3       1 / 2              发送角色 (GimbalController=1 / ChassisController=2)
4..5    MessageId          小端 uint16
6..7    payload length     小端 uint16 (<= 128)
8..11   frame sequence     小端 uint32 (按消息类型独立递增)
12..    payload            业务载荷
end     CRC16-CCITT        小端 uint16
```

当前 v4 协议共定义 **10** 条消息 ID（`kMessageCount = 10`），完整字节偏移、物理量纲与停止契约见[板间协议 v4](../../protocols/interboard-v4.md)：

| MessageId | 名称 | 发送角色 | 载荷长度 | 调度周期（库默认 / 实车） | 核心内容 |
| ---: | --- | --- | --- | --- | --- |
| `0x0001` | `Heartbeat` | 双向 | 20 B | 50 ms / 50 ms | 角色、安全态、`ready`、`sync_requested`、原因掩码、uptime、`sender_boot_id` |
| `0x0101` | `ChassisControl` | 云台 | 32 B | 10 ms / **2 ms** | 底盘模式/来源、`global_action`、`vx/vy/wz`、生产序号、`receiver_boot_id` |
| `0x0102` | `ChassisConstraint` | 云台 | 20 B | 20 ms / 20 ms | 底盘裁判输出许可、功率上限、缓冲能量及各自原始年龄 |
| `0x0103` | `ChassisFeedback` | 底盘 | 32 B | 20 ms / 20 ms | 执行态、安全态、`ready/armed`、原因掩码、最近命令序号、速度/功率摘要 |
| `0x0201` | `RefereeData` | 底盘 | 29–128 B | 剩余带宽（1 ms） | 28B 分片头 + 1–100B 原始裁判帧分片，绑定双端 Boot ID，300 ms 过期 |
| `0x0301` | `OperatorControl` | 云台 | 36 B | 20 ms / 20 ms | `run_allowed`、`emergency_stop`、来源序号/年龄、清错事件、`sender/receiver_boot_id` |
| `0x0402` | `BigYawRequest` | 云台 | 36 B | 10 ms / **2 ms** | `Disabled / FollowCenter`、大 Yaw 目标世界角速度、权限、生产序号/年龄、`receiver_boot_id` |
| `0x0403` | `BigYawFeedback` | 底盘 | 24 B | 10 ms / **2 ms** | 执行态、`ready/armed/valid`、实测角速度、原因掩码、生产序号与生产年龄 |
| `0x0404` | `GimbalImuYaw` | 云台 | 32 B | 20 ms / **2 ms** | 载体航向 `yaw_rad` / `yaw_rate_rad_s`、50 ms 年龄窗、`zero_generation`、`receiver_boot_id` |
| `0x0501` | `MotorStatus` | 双向 | 8 B | 50 ms / 50 ms | 本板 `known_mask` 与 `online_mask` 位掩码（供诊断与联调观测） |

### 会话身份、时效与端点线程模型

- **`frame_sequence` 与生产者序号分离**：`frame_sequence` 过滤重复/乱序传输帧；重发同一生产者序号绝不刷新 `ChassisControl` 或 `BigYawRequest` 的命令缓存年龄，但允许更高帧序号将同一 `BigYawRequest` 从运行降为 `Disabled + 0`。
- **`sender_boot_id` 与重启隔离**：每板启动用硬件 RNG 生成非零 64 位 `boot_id_`；检测到对端 `sender_boot_id` 变更时，`InterBoardLink` 立即清空所有控制/约束/反馈缓存，并最多记录 8 个已退役 Boot ID 防止旧重放。
- **时效双检验**：`peerOnline()` 默认要求最近 200 ms 内收到心跳；`forwardedFresh()` 同时检查本地接收后流逝时间与对端携带的 `source_age_ms`，防止跨板转发掩盖过期输入。
- **`InterBoardEndpoint` 两种驱动方式（互斥）**：
  - **独立后台线程（正式应用默认）**：调用 `endpoint.start()` 启动后台线程（栈 `CONFIG_SKYWALKER_INTERBOARD_STACK_SIZE = 4096`、优先级 6、`poll_period_ms = 1`），`snapshot()` 读取时自动按本地单调时钟再次校验心跳与各字段年龄。
  - **手动单线程步进（确定性单元测试）**：不调用 `start()`，由单一线程周期调用 `endpoint.poll(now_ms)`。`InterBoardLink` 则是无硬件传输绑定的纯协议层。

## Kconfig 常用开关

以下按功能列出依赖。仅启用所需链路，视觉 AB 编解码和遥控解码需各自的协议开关。默认栈大小和优先级见 [lib/Kconfig](../../../lib/Kconfig)。

```conf
CONFIG_CPP=y
CONFIG_SERIAL=y
CONFIG_SKYWALKER_LIB_COMMUNICATION=y
# 自动 select UART_ASYNC_API
CONFIG_SKYWALKER_UART_TRANSPORT=y
CONFIG_SKYWALKER_REMOTE_DR16=y
# 栈 3072 / 优先级 6
CONFIG_SKYWALKER_REMOTE_RECEIVER=y
# 默认 SKYWALKER_REFEREE_RM2027，栈 3072 / 优先级 6
CONFIG_SKYWALKER_REFEREE=y
# 栈 2048 / 优先级 6
CONFIG_SKYWALKER_NAVIGATION_RECEIVER=y
CONFIG_SKYWALKER_VISION=y
CONFIG_SKYWALKER_VISION_AB=y
# 栈 4096 / 优先级 6
CONFIG_SKYWALKER_VISION_RECEIVER=y
CONFIG_ENTROPY_GENERATOR=y
CONFIG_SKYWALKER_INTERBOARD=y
# 栈 4096 / 优先级 6，需 ENTROPY_GENERATOR
CONFIG_SKYWALKER_INTERBOARD_ENDPOINT=y
```

启动后的接收器实例及其独占的 `__nocache` `DmaBuffers` 必须静态存活至系统重启（即使初始化失败），不支持停止、析构或跨模块复用同一 UART。

## 相关文档

[板间三传输后端](interboard-transports.md) · [视觉与 AB 协议](vision.md) · [板间协议 v4](../../protocols/interboard-v4.md) · [封装模块调用示例](../call-examples.md) · [UART DMA 指南](../../guides/uart-dma.md) · [通信 API 目录](../../api/README.md)
