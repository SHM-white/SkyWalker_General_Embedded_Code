# 板间传输层：UART、RS485 与 CAN

`InterBoardEndpoint` 通过 `InterBoardTransport` 收发 v4 帧。实车选用 UART，台架还可选用硬件 DE 的两线 RS485 或独占的经典 CAN。

构造时选定后端，实例保留至重启。`send() == 0` 表示后端已接收批次。确认对端是否执行需要读取反馈。板间链路须独占外设，避开电机 CAN 与诊断串口。

**源码**　[InterBoardTransport](../../../include/communication/interboard/interboard_transport.hpp) · [ConfiguredInterBoardTransport](../../../include/communication/interboard/configured_interboard_transport.hpp) · [Rs485Transport](../../../include/communication/interboard/rs485_interboard_transport.hpp) · [CanTransport](../../../include/communication/interboard/can_interboard_transport.hpp) · [InterBoardEndpoint](../../../include/communication/interboard/interboard_endpoint.hpp) · [实车云台 Overlay](../../../config/vehicle/installed/gimbal.overlay) · [实车底盘 Overlay](../../../config/vehicle/installed/chassis.overlay)

## 三种板间传输后端对比

| 维度 | UART（实车默认） | RS485（单协调端轮询） | 经典 CAN（完整批次分片） |
| --- | --- | --- | --- |
| 实车采用情况 | **正式双板固定使用**（`1000000 8N1`） | 库级已实现，台架/样例可选 | 库级已实现，需独立 CAN 控制器 |
| 封装开销 | 0 字节（直接传输 v4 帧） | 14 字节（12B 头 + 2B CRC16） | 5 字节批次头尾 + 每 6B 载荷 2B 分片头 |
| 240 B 批次的时序估算 | 1 Mbps、8N1 的线上时间为 **2.4 ms** | 受 20 ms 应答窗与轮询间隔约束（数十 ms） | 含头尾共 245 B，需 41 片，下一片等待前片发送完成 |
| 接收时间戳语义 | 原始 `RxChunk` 到达时间 | 完整封包首字节到达时间 | 完整批次首片 CAN 帧到达时间 |
| DMA / 硬件要求 | `AsyncUart::DmaBuffers __nocache` | 硬件 DE（`UART_CFG_FLOW_CTRL_RS485`）+ 8N1 + DMA | 独占未启动 CAN 控制器（无需 UART DMA） |

## 初始化选择与 `InterBoardEndpoint` 调度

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

- **正式应用调度**：[sentry_gimbal](../../../applications/sentry_gimbal/README.md) 与 [sentry_chassis](../../../applications/sentry_chassis/README.md) 均在 `init()` 中调用 `endpoint.start()` 启动独立板间工作线程（栈 4096B、优先级 6、`poll_period_ms = 1`）。云台主循环 **1 ms（1 kHz）** 中每 **2 ms（500 Hz）** 向端点提交底盘速度、大 Yaw 请求与载体航向；底盘主循环 **2 ms（500 Hz）** 读取 `endpoint.snapshot()` 并回写执行状态、大 Yaw 反馈和电机在线位掩码。裁判接收线程通过回调提交原始帧。
- **手动步进模式**：适用于确定性单元测试和手动调度的样例；不调用 `start()`，由单一线程周期调用 `endpoint.poll(now_ms)`。首次手动步进后 `start()` 返回 `-EBUSY`，后台线程启动后外部 `poll()` 直接返回。
- **状态时效保护**：执行线程每次真实生产时更新 `RunStatus.stamp` 并调用 `setStatus()`；默认 `status_timeout_ms = 100`。若执行线程停滞或时间过期，发送端在打包 `Heartbeat` / `ChassisFeedback` 时自动撤销 `ready/armed` 并置位 `FeedbackStale`，绝不帮停止的执行线程继续宣称就绪。
- **无堆内联构造**：`ConfiguredInterBoardTransport` 内部使用 `std::variant` 原地构造所选后端；也可直接构造 `UartInterBoardTransport` / `Rs485InterBoardTransport` / `CanInterBoardTransport`。选择未编译进固件的后端会在 `service()` 返回 `-ENOTSUP`。

## 统一 v4 业务协议与发布节拍

三个后端共用 `kInterBoardProtocolVersion = 4`。参见[十类消息及其 ID](communication.md)和[板间协议 v4 字节布局](../../protocols/interboard-v4.md)。下表给出消息到期时间，实际发送还取决于总线空闲状态和批次容量。

| 调度参数 | 库默认 | 实车 | 适用消息 |
| --- | --- | --- | --- |
| `heartbeat_period_ms` | 50 ms | 50 ms | `Heartbeat`、`MotorStatus` |
| `control_period_ms` | 10 ms | 2 ms | `ChassisControl`、`BigYawRequest`、`BigYawFeedback` |
| `imu_period_ms` | 20 ms | 2 ms | 云台发送的 `GimbalImuYaw` |
| `aux_period_ms` | 20 ms | 20 ms | `OperatorControl`、`ChassisConstraint`、`ChassisFeedback` |
| 裁判分片调度 | 1 ms | 1 ms | `RefereeData` 使用心跳和反馈装包后的剩余空间，单批上限 240 B |

- **本地电机恢复**：电机协议恢复由本地 `Motor` / `CanBus` 独立完成，不再建立跨板 `resume_generation`；命令有效性依靠真实 `boot_id`、生产者序号、原始输入年龄与接收方时钟保护。
- **停止降级与年龄保真**：重发同一生产者序号绝不刷新缓存年龄。对端离线、授权撤销、请求过期或重连尚无新生产时，云台端改发 `BigYawRequest` 为 `Disabled + 0`（保留原序号与累计年龄）；接收端允许更新的 `frame_sequence` 将同序号请求降为停止，但禁止用同序号重新激活。

## MC02 实车硬件路径与 DMA 分配

下表汇总 [MC02 设备树](../../../boards/damiao/dm_mc02/dm_mc02.dts) 与 [installed 共享物理配置](../../../config/vehicle/installed/README.md)（`common.overlay` + `gimbal.overlay` + `chassis.overlay`）的实际映射：

| 板卡与职责 | 设备别名与外设 | 引脚与速率配置 | 唯一所有者与说明 |
| --- | --- | --- | --- |
| 云台板间 | `interboard-uart = &usart10` | PE3 TX / PE2 RX，**1000000 8N1** | `InterBoardEndpoint`（DMAMUX 12 TX / 13 RX） |
| 底盘板间 | `interboard-uart = &usart1` | PA9 TX / PA10 RX，**1000000 8N1** | `InterBoardEndpoint`（DMAMUX 3 TX / 4 RX） |
| 云台导航 | `navigation-uart = &usart1` | PA9 TX / PA10 RX，**921600 8N1** | `NavigationReceiver`（DMAMUX 3 TX / 4 RX） |
| 云台视觉 | `vision-uart = &cdc_acm_uart0` | PA11 / PA12 全速 USB CDC ACM | `VisionReceiver`（IRQ 回退，不占 UART DMA） |
| 云台遥控 | `remote-uart = &uart5` | PD2 RX，100000 8E1，接线时核对反相要求 | `RemoteReceiver`（DMAMUX 6 RX） |
| 底盘裁判 | `referee-uart = &usart10` | PE3 TX / PE2 RX，**115200 8N1** | `RefereeReceiver`（Native TTL，非板载 RS485） |
| 两板诊断 | `diagnostic-uart = &uart7` | PE8 TX / PE7 RX，**921600 8N1** | 统一 `Diagnostics`（Log / VOFA / SirinLink V2，FIFO 启用） |
| 云台总线 | `can1` / `can2` / `imu-can = &can3` | 均为 1 Mbps | CAN1 小 Yaw+发射，CAN2 Pitch，CAN3 头部 DM-IMU 独占 |
| 底盘总线 | `can1` / `can2` / `can3` | 均为 1 Mbps | CAN1 舵向，CAN2 轮驱，CAN3 大 Yaw（三路已满，不可再分给板间 CAN） |

- SPI2（BMI088）占用 DMA 1/2、UART5 占用 DMA 6，均不可挪用；UART7 由诊断独占，禁止同时开启 Zephyr console / shell（`common.overlay` 已删除 `zephyr,console` 与 `zephyr,shell-uart`）。
- 通用多后端实验请参考[板间样例 overlay](../../../samples/communication/interboard/app.overlay)（其中台架 `usart1` 与 RS485 `usart2`（PD5 TX / PD6 RX / PD4 硬件 DE，DMAMUX 11 TX / 8 RX）使用 460800 8N1，`can3` 1 Mbps）；**切勿将其直接照搬覆盖实车 CAN3 IMU/大 Yaw 分配**。

## `InterBoardTransport` 公共契约

| 方法 | 行为与错误语义 |
| --- | --- |
| `service(now_ms)` | 首次调用惰性初始化，后续每轮推进 I/O 与恢复（故障期间也必须调用）；`0` 本地可服务（不等同于对端在线），`-EAGAIN` 恢复等待，其他负值报错 |
| `read(out)` | 拷贝至多 64B `RxChunk` 与原始到达时间；无数据 `-EAGAIN`；丢包/重组断流返回 `-EOVERFLOW`，上层必须 `discardPartial()` |
| `send(bytes, size, timeout_ms)` | 全量拷贝 1–240B 批次，默认总生命周期 60 ms（允许 1–1000 ms）；忙 `-EAGAIN`，非法参数 `-EINVAL`，超长 `-EMSGSIZE`，未就绪 `-EACCES` |
| `txBusy()` | 后端仍持有待发批次或硬件在途传输时返回 `true`，端点暂缓装包，待空闲时用最新业务值重编码（不积压旧命令队列） |
| `kind()` | 返回 `Uart` / `Rs485` / `Can`，仅用于类型识别与诊断 |

`Snapshot.error` 保留最近一次非 `-EAGAIN` 服务错误并在恢复成功后清零；`Snapshot.online` 始终由对端心跳新鲜度判定，不代表物理总线电气连通。

## 各后端封装细节

### UART 直连（`UartInterBoardTransport`）

直接以字节流收发 v4 帧，零额外封装头尾。依托 `AsyncUart` 独占静态 `__nocache` DMA 缓冲；发送超时由 `service()` 中止并通过 `AsyncUart::txError()` 上报，缓冲区仅在驱动完成/中止回调后释放。

### RS485 单协调端轮询（`Rs485InterBoardTransport`）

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

### 经典 CAN 批次分片（`CanInterBoardTransport`）

使用经典 CAN 数据帧（支持 11 位标准或 29 位扩展 ID，不发送 CAN FD 帧）。默认云台 `tx_id = 0x600` / `rx_id = 0x601`，底盘互换。

整批业务数据先封装为 `版本 1 (1B) + 长度 LE16 (2B) + 批次数据 (1..240B) + CRC16-LE (2B)`，再按每帧最多 6B 切片发送：

| CAN 数据字节 | 字段 | 说明 |
| --- | --- | --- |
| `data[0]` | `flags \| index` | `bit7` = 首片 (`0x80`)，`bit6` = 末片 (`0x40`)，`bit0..5` = 0 起递增分片序号 |
| `data[1]` | `token` (`uint8`) | 每次接受新批次递增 |
| `data[2..7]` | `fragment` (1–6B) | 封装切片；末片按实际 DLC 发送，不补零至 8B |

- **严格在途单帧与完整重组**：发送方一次仅提交一个 CAN 帧（`K_NO_WAIT`），待 `onTx` 回调返回后才发下一片，杜绝控制器对同 ID 重排；接收方通过 64 项原始帧队列逐片校验 ID、格式、token、序号、总长、首尾标志与整批 CRC16（默认 `reassembly_timeout_ms = 60`），仅整批无误才交付 v4 解析器，绝不交付残缺批次。
- **独占控制器与 Bus-off 恢复**：初始化要求控制器处于 `CAN_STATE_STOPPED`（否则返回 `-EBUSY`）；遇到 bus-off、发送超时或发送失败后执行 `can_stop()`、等待在途回调退出并按 `recovery_retry_ms = 100` 重启控制器。**严禁与 `motor::CanBus` 共用同一物理 CAN 控制器**。

## 构建开关与上机接线原则

UART 与 RS485 依赖 `CONFIG_SERIAL=y`。下面列出各后端选项，实车使用 UART，RS485 与 CAN 按台架配置选用。

```conf
CONFIG_SKYWALKER_LIB_COMMUNICATION=y
CONFIG_SKYWALKER_INTERBOARD=y
CONFIG_ENTROPY_GENERATOR=y
CONFIG_SKYWALKER_INTERBOARD_ENDPOINT=y
# 按所选物理后端启用（实车仅需 UART）：
# UART / RS485 必需
CONFIG_SKYWALKER_UART_TRANSPORT=y
# 可选，自动选择 UART_USE_RUNTIME_CONFIGURE
# CONFIG_SKYWALKER_INTERBOARD_RS485=y
# 可选，需 CONFIG_CAN=y
# CONFIG_SKYWALKER_INTERBOARD_CAN=y
```

初次双板联调建议先用无电机的[独立板间观察入口](../../../samples/bringup/README.md)或[通用板间样例](../../../samples/communication/interboard/README.md)核对双板角色、速率与接线：UART TX/RX 交叉并共地；RS485 A/B 对应并接正确终端电阻；CAN H/L 对应并确认收发器供电与 120 Ω 终端。

## 相关文档

[通信层总览](communication.md) · [板间协议 v4](../../protocols/interboard-v4.md) · [板间 API](../../api/interboard.md) · [云台应用](../../../applications/sentry_gimbal/README.md) · [底盘应用](../../../applications/sentry_chassis/README.md) · [上车入口](../../../samples/bringup/README.md)
