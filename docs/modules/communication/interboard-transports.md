# 板间传输层：UART、RS485 与 CAN

> **定位**：定义 `InterBoardTransport` 统一传输抽象及其 UART、两线硬件 DE RS485 与经典 CAN 分片三种后端实现，在保持上层 `InterBoardEndpoint` 和 v4 业务协议完全不变的前提下隔离物理总线差异。  
> **权威源码**：[InterBoardTransport](../../../include/communication/interboard/interboard_transport.hpp) · [ConfiguredInterBoardTransport](../../../include/communication/interboard/configured_interboard_transport.hpp) · [Rs485Transport](../../../include/communication/interboard/rs485_interboard_transport.hpp) · [CanTransport](../../../include/communication/interboard/can_interboard_transport.hpp) · [InterBoardEndpoint](../../../include/communication/interboard/interboard_endpoint.hpp) · [实车云台 Overlay](../../../config/vehicle/installed/gimbal.overlay) · [实车底盘 Overlay](../../../config/vehicle/installed/chassis.overlay)  
> **线程 / 周期 / 协议速率**：实车云台主循环 **1 ms（1 kHz）**、底盘主循环 **2 ms（500 Hz）**，板间控制与航向发布 **2 ms（500 Hz）**，端点后台线程 **1 ms** 轮询；实车板间 UART 固定 **1 Mbps（1000000 8N1）**，两板诊断 UART7 固定 **921600 8N1**。  
> **核心不变量**：传输后端构造期选定且静态存活至重启，禁止热切换；`send() == 0` 仅代表后端接受批次，不代表对端已执行；物理总线控制器不得与 `motor::CanBus` 或诊断串口混用。

业务帧的完整字节偏移、10 类消息定义、物理单位与停止契约见[板间协议 v4](../../protocols/interboard-v4.md)；本页聚焦传输封装、三种后端机制与 MC02 硬件资源所有权。

## 1. 三种板间传输后端对比

```mermaid
flowchart TD
    EP["InterBoardEndpoint 后台线程 (1 ms poll)<br/>将到期 v4 帧打包为 <=240B 批次 (10 类 MessageId)"]
    EP --> Choice{"ConfiguredInterBoardTransport<br/>(std::variant 栈内构造 · 无堆分配)"}

    Choice -->|"Kind::Uart<br/>(实车默认 · 1 Mbps 8N1)"| Uart["UartInterBoardTransport<br/>• 直接收发 v4 原始字节流，零封装开销<br/>• AsyncUart 双缓冲 DMA (2×128B RX / 256B TX)<br/>• 原始 RxChunk 时间戳，TX abort 经 txError() 上报"]

    Choice -->|"Kind::Rs485<br/>(半双工两线 · 硬件 DE)"| Rs485["Rs485InterBoardTransport<br/>• 单 Coordinator 轮询，Responder 仅在授窗内应答<br/>• D3 91 封装 (12B 头 + 0..240B 载荷 + 2B CRC16)<br/>• 启动静默 1002 ms，默认应答窗 20 ms / 转向保护 1 ms<br/>• 错过窗口即静默丢弃，绝不迟发冲突"]

    Choice -->|"Kind::Can<br/>(经典 CAN 1 Mbps · 独占控制器)"| Can["CanInterBoardTransport<br/>• 批次封装: ver1(1B) + len16(2B) + batch + CRC16(2B)<br/>• 每帧最多 6B 数据 (单帧在途，防止同 ID 重排)<br/>• 默认云台 TX 0x600 / RX 0x601 (底盘互换)<br/>• 64 项原始队列，60 ms 重组超时，100 ms bus-off 恢复"]

    Uart --> Link["InterBoardLink (v4 Parser)<br/>CRC16 + frame_sequence + boot_id + forwardedFresh"]
    Rs485 --> Link
    Can --> Link
```

| 维度 | UART（实车默认） | RS485（单协调端轮询） | 经典 CAN（完整批次分片） |
| --- | --- | --- | --- |
| 实车采用情况 | **正式双板固定使用**（`1000000 8N1`） | 库级已实现，台架/样例可选 | 库级已实现，需独立 CAN 控制器 |
| 封装开销 | 0 字节（直接传输 v4 帧） | 14 字节（12B 头 + 2B CRC16） | 5 字节批次头尾 + 每 6B 载荷 2B 分片头 |
| 典型单批时延 | 1 Mbps 下 240B 约 **2.4 ms** | 受 20 ms 应答窗与轮询间隔约束（数十 ms） | 1 ms poll 下 240B 需 41 片（约数十 ms） |
| 接收时间戳语义 | 原始 `RxChunk` 到达时间 | 完整封包首字节到达时间 | 完整批次首片 CAN 帧到达时间 |
| DMA / 硬件要求 | `AsyncUart::DmaBuffers __nocache` | 硬件 DE（`UART_CFG_FLOW_CTRL_RS485`）+ 8N1 + DMA | 独占未启动 CAN 控制器（无需 UART DMA） |

## 2. 初始化选择与 `InterBoardEndpoint` 调度

```cpp
#include <communication/interboard/configured_interboard_transport.hpp>
#include <communication/interboard/interboard_endpoint.hpp>
using namespace skywalker;

static communication::AsyncUart::DmaBuffers link_dma __nocache;
static communication::ConfiguredInterBoardTransport transport(
    {.kind = communication::InterBoardTransportKind::Uart,
     .uart = DEVICE_DT_GET(DT_ALIAS(interboard_uart))},
    &link_dma);
static communication::InterBoardEndpoint endpoint(
    transport,
    {.role = robotics::BoardRole::GimbalController,
     .control_period_ms = 2,
     .imu_period_ms = 2});
```

- **正式应用调度**：[sentry_gimbal](../../../applications/sentry_gimbal/README.md) 与 [sentry_chassis](../../../applications/sentry_chassis/README.md) 均在 `init()` 中调用 `endpoint.start()` 启动独立板间工作线程（栈 4096B、优先级 6、`poll_period_ms = 1`）。云台主循环 **1 ms（1 kHz）** 中每 **2 ms（500 Hz）** 向端点提交底盘速度、大 Yaw 请求与载体航向；底盘主循环 **2 ms（500 Hz）** 读取 `endpoint.snapshot()` 并回写执行状态、大 Yaw 反馈、电机在线位掩码与裁判原始帧。
- **手动步进模式**：仅用于确定性单元测试或旧样例；不调用 `start()`，由单一线程周期调用 `endpoint.poll(now_ms)`（与 `start()` 互斥，一旦启动后台线程则 `poll()` 静默返回）。
- **状态时效保护**：执行线程每次真实生产时更新 `RunStatus.stamp` 并调用 `setStatus()`；默认 `status_timeout_ms = 100`。若执行线程停滞或时间过期，发送端在打包 `Heartbeat` / `ChassisFeedback` 时自动撤销 `ready/armed` 并置位 `FeedbackStale`，绝不帮停止的执行线程继续宣称就绪。
- **无堆内联构造**：`ConfiguredInterBoardTransport` 内部使用 `std::variant` 原地构造所选后端；也可直接构造 `UartInterBoardTransport` / `Rs485InterBoardTransport` / `CanInterBoardTransport`。选择未编译进固件的后端会在 `service()` 返回 `-ENOTSUP`。

## 3. 统一 v4 业务协议与发布节拍

所有传输后端均承载相同的 v4 协议（`kInterBoardProtocolVersion = 4`，**10 类消息**：`0x0001` Heartbeat、`0x0101` ChassisControl、`0x0102` ChassisConstraint、`0x0103` ChassisFeedback、`0x0201` RefereeData、`0x0301` OperatorControl、`0x0402` BigYawRequest、`0x0403` BigYawFeedback、`0x0404` GimbalImuYaw、`0x0501` MotorStatus）。

- **心跳与状态节拍**：库默认 `heartbeat_period_ms = 50`（20 Hz）、`control_period_ms = 10`（100 Hz）、`imu_period_ms = 20`（50 Hz）、`aux_period_ms = 20`（50 Hz）；实车云台覆盖为 `control_period_ms = 2`、`imu_period_ms = 2`（500 Hz），实车底盘覆盖为 `control_period_ms = 2`（500 Hz），`RefereeData` 仅在心跳/控制/反馈装包后占用每批 240B 中的剩余字节。
- **无恢复授权 generation**：电机协议恢复由本地 `Motor` / `CanBus` 独立完成，不再建立跨板 `resume_generation`；命令有效性依靠真实 `boot_id`、生产者序号、原始输入年龄与接收方时钟保护。
- **停止降级与年龄保真**：重发同一生产者序号绝不刷新缓存年龄。对端离线、授权撤销、请求过期或重连尚无新生产时，云台端改发 `BigYawRequest` 为 `Disabled + 0`（保留原序号与累计年龄）；接收端允许更新的 `frame_sequence` 将同序号请求降为停止，但禁止用同序号重新激活。

## 4. MC02 实车硬件路径与 DMA 分配

下表对应[installed 共享物理配置](../../../config/vehicle/installed/README.md)（`common.overlay` + `gimbal.overlay` + `chassis.overlay`）的实际映射：

| 板卡与职责 | 设备别名与外设 | 引脚与速率配置 | 唯一所有者与说明 |
| --- | --- | --- | --- |
| 云台板间 | `interboard-uart = &usart10` | PE3 TX / PE2 RX，**1000000 8N1** | `InterBoardEndpoint`（DMAMUX 12 TX / 13 RX） |
| 底盘板间 | `interboard-uart = &usart1` | PA9 TX / PA10 RX，**1000000 8N1** | `InterBoardEndpoint`（DMAMUX 3 TX / 4 RX） |
| 云台导航 | `navigation-uart = &usart1` | PA9 TX / PA10 RX，**921600 8N1** | `NavigationReceiver`（DMAMUX 3 TX / 4 RX） |
| 云台视觉 | `vision-uart = &cdc_acm_uart0` | PA11 / PA12 全速 USB CDC ACM | `VisionReceiver`（IRQ 回退，不占 UART DMA） |
| 云台遥控 | `remote-uart = &uart5` | 100000 8E1，反相接入 | `RemoteReceiver`（DMAMUX 6 RX） |
| 底盘裁判 | `referee-uart = &usart10` | PE3 TX / PE2 RX，**115200 8N1** | `RefereeReceiver`（Native TTL，非板载 RS485） |
| 两板诊断 | `diagnostic-uart = &uart7` | PE8 TX / PE7 RX，**921600 8N1** | 统一 `Diagnostics`（Log / VOFA / SirinLink V2，FIFO 启用） |
| 云台总线 | `can1` / `can2` / `imu-can = &can3` | 均为 1 Mbps | CAN1 小 Yaw+发射，CAN2 Pitch，CAN3 头部 DM-IMU 独占 |
| 底盘总线 | `can1` / `can2` / `can3` | 均为 1 Mbps | CAN1 舵向，CAN2 轮驱，CAN3 大 Yaw（三路已满，不可再分给板间 CAN） |

- SPI2（BMI088）占用 DMA 1/2、UART5 占用 DMA 6，均不可挪用；UART7 由诊断独占，禁止同时开启 Zephyr console / shell（`common.overlay` 已删除 `zephyr,console` 与 `zephyr,shell-uart`）。
- 通用多后端实验请参考[板间样例 overlay](../../../samples/communication/interboard/app.overlay)（其中台架 `usart1` 与 RS485 `usart2`（PD5 TX / PD6 RX / PD4 硬件 DE，DMAMUX 11 TX / 8 RX）使用 460800 8N1，`can3` 1 Mbps）；**切勿将其直接照搬覆盖实车 CAN3 IMU/大 Yaw 分配**。

## 5. `InterBoardTransport` 公共契约

| 方法 | 行为与错误语义 |
| --- | --- |
| `service(now_ms)` | 首次调用惰性初始化，后续每轮推进 I/O 与恢复（故障期间也必须调用）；`0` 本地可服务（不等同于对端在线），`-EAGAIN` 恢复等待，其他负值报错 |
| `read(out)` | 拷贝至多 64B `RxChunk` 与原始到达时间；无数据 `-EAGAIN`；丢包/重组断流返回 `-EOVERFLOW`，上层必须 `discardPartial()` |
| `send(bytes, size, timeout_ms)` | 全量拷贝 1–240B 批次，默认总生命周期 60 ms（允许 1–1000 ms）；忙 `-EAGAIN`，非法参数 `-EINVAL`，超长 `-EMSGSIZE`，未就绪 `-EACCES` |
| `txBusy()` | 后端仍持有待发批次或硬件在途传输时返回 `true`，端点暂缓装包，待空闲时用最新业务值重编码（不积压旧命令队列） |
| `kind()` | 返回 `Uart` / `Rs485` / `Can`，仅用于类型识别与诊断 |

`Snapshot.error` 保留最近一次非 `-EAGAIN` 服务错误并在恢复成功后清零；`Snapshot.online` 始终由对端心跳新鲜度判定，不代表物理总线电气连通。

## 6. 各后端封装细节

### 6.1 UART 直连（`UartInterBoardTransport`）

直接以字节流收发 v4 帧，零额外封装头尾。依托 `AsyncUart` 独占静态 `__nocache` DMA 缓冲；发送超时由 `service()` 中止并通过 `AsyncUart::txError()` 上报，缓冲区仅在驱动完成/中止回调后释放。

### 6.2 RS485 单协调端轮询（`Rs485InterBoardTransport`）

采用一主（`Coordinator`）一从（`Responder`）半双工轮询：无业务数据时亦发空请求/空应答以维持双向心跳机会。发送方向由 STM32 硬件 DE 控制（初始化强制校验 `UART_CFG_FLOW_CTRL_RS485` 与 8N1，不满足返回 `-ENOTSUP`），软件严格管理总线时隙。

封包格式（小端，payload 为 0–240B 的零个或多个完整 v4 帧）：

| 字节偏移 | 字段 | 说明 |
| --- | --- | --- |
| `0..1` | `0xD3 0x91` | RS485 传输封装帧头 |
| `2` | `1` | 封装版本 1 |
| `3` | `1 / 2` | `1` = Coordinator 请求，`2` = Responder 应答 |
| `4..7` | `token` (`uint32`) | 请求随机起算后逐次递增；应答原样回显 |
| `8..9` | `payload_len` (`uint16`) | 0–240 字节 |
| `10..11` | `response_window_ms` (`uint16`) | Coordinator 授予的应答窗口（ms，范围 5–1000，默认 20）；应答回显 |
| `12..` | `payload` | 完整 v4 业务帧批次 |
| 末尾 2B | `CRC16-CCITT` | 覆盖前面全部字节，小端 |

- **时序保护**：默认 `poll_interval_ms = 5`、`response_window_ms = 20`、`turnaround_ms = 1`。Coordinator 启动后先静默 **1002 ms** 以等待上一次运行可能授出的最大 1000 ms 窗口过期；即使应答提前完成也保留整个窗口不抢占。Responder 按首字节到达时间计算窗口截止时刻，扣除线上发送耗时后若超窗则保持静默，绝不迟发撞车。
- **适用边界**：仅支持双节点硬件 DE 两线半双工；与主动上报的 DM-IMU RS485 协议不通用，不支持 GPIO 软件 DE 或多从机 Modbus。

### 6.3 经典 CAN 批次分片（`CanInterBoardTransport`）

使用经典 CAN 数据帧（支持 11 位标准或 29 位扩展 ID，不发送 CAN FD 帧）。默认云台 `tx_id = 0x600` / `rx_id = 0x601`，底盘互换。

整批业务数据先封装为 `版本 1 (1B) + 长度 LE16 (2B) + 批次数据 (1..240B) + CRC16-LE (2B)`，再按每帧最多 6B 切片发送：

| CAN 数据字节 | 字段 | 说明 |
| --- | --- | --- |
| `data[0]` | `flags \| index` | `bit7` = 首片 (`0x80`)，`bit6` = 末片 (`0x40`)，`bit0..5` = 0 起递增分片序号 |
| `data[1]` | `token` (`uint8`) | 每次接受新批次递增 |
| `data[2..7]` | `fragment` (1–6B) | 封装切片；末片按实际 DLC 发送，不补零至 8B |

- **严格在途单帧与完整重组**：发送方一次仅提交一个 CAN 帧（`K_NO_WAIT`），待 `onTx` 回调返回后才发下一片，杜绝控制器对同 ID 重排；接收方通过 64 项原始帧队列逐片校验 ID、格式、token、序号、总长、首尾标志与整批 CRC16（默认 `reassembly_timeout_ms = 60`），仅整批无误才交付 v4 解析器，绝不交付残缺批次。
- **独占控制器与 Bus-off 恢复**：初始化要求控制器处于 `CAN_STATE_STOPPED`（否则返回 `-EBUSY`）；遇到 bus-off、发送超时或发送失败后执行 `can_stop()`、等待在途回调退出并按 `recovery_retry_ms = 100` 重启控制器。**严禁与 `motor::CanBus` 共用同一物理 CAN 控制器**。

## 7. 构建开关与上机接线原则

```conf
CONFIG_SKYWALKER_LIB_COMMUNICATION=y
CONFIG_SKYWALKER_INTERBOARD=y
CONFIG_ENTROPY_GENERATOR=y
CONFIG_SKYWALKER_INTERBOARD_ENDPOINT=y
# 按所选物理后端启用（实车仅需 UART）：
CONFIG_SKYWALKER_UART_TRANSPORT=y        # UART / RS485 必需
CONFIG_SKYWALKER_INTERBOARD_RS485=y      # 可选：同时自动 select UART_USE_RUNTIME_CONFIGURE
CONFIG_SKYWALKER_INTERBOARD_CAN=y        # 可选：需 CONFIG_CAN=y
```

初次双板联调建议先用无电机的[独立板间观察入口](../../../samples/bringup/README.md)或[通用板间样例](../../../samples/communication/interboard/README.md)核对双板角色、速率与接线：UART TX/RX 交叉并共地；RS485 A/B 对应并接正确终端电阻；CAN H/L 对应并确认收发器供电与 120 Ω 终端。

[通信层总览](communication.md) · [板间协议 v4](../../protocols/interboard-v4.md) · [板间 API](../../api/interboard.md) · [云台应用](../../../applications/sentry_gimbal/README.md) · [底盘应用](../../../applications/sentry_chassis/README.md) · [上车入口](../../../samples/bringup/README.md)
