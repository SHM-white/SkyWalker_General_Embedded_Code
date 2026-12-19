# 双主控板间通信：接口与调用参考

> **定位**：双 MCU 间 v4 协议编解码、会话/Boot ID 重启隔离、多后端可配置传输（UART / RS485 / CAN）与带独立后台 I/O 线程的 `InterBoardEndpoint`。  
> **头文件 / 命名空间**：`include/communication/interboard/{interboard_protocol,interboard_codec,interboard_parser,interboard_link,interboard_endpoint,interboard_transport,configured_interboard_transport}.hpp` · `skywalker::communication`  
> **Kconfig / 线程边界**：`CONFIG_SKYWALKER_INTERBOARD` + `CONFIG_SKYWALKER_INTERBOARD_ENDPOINT`（依赖 `ENTROPY_GENERATOR`）；`start()` 后台线程与手动 `poll()` 严格互斥，应用线程通过短锁值副本调用 `submit*()` / `set*()` / `snapshot()`。  
> **核心单位与约定**：协议版本固定 `kInterBoardProtocolVersion = 4`（`kMessageCount = 10`），小端、CRC16、单载荷上限 `128 B`、整帧上限 `142 B`；实车 UART 固定 **1 Mbps（1000000 8N1）**，主循环周期为 **1 ms（云台主控）/ 2 ms（板间发送节拍与底盘主控）**；重发永不续期原始生产年龄。

**接入状态：已有代码。** v4 全 10 类消息、独立 I/O 线程（`start()`）、裁判原始帧分片转发（`0x0201`）、载体航向（`0x0404`）与 14 电机双向在线掩码（`0x0501`）均已实现并运行于正式 `sentry_gimbal` 与 `sentry_chassis`。两板当前固定使用 UART 后端：云台 `USART10` ↔ 底盘 `USART1`，速率 **1 Mbps（1000000 8N1）**；诊断另占 `UART7`（921600 8N1）。完整字节布局与校验细节以 [interboard-v4.md](../protocols/interboard-v4.md) 为权威规范。

## 职责与关联

`InterBoardTransport` / `ConfiguredInterBoardTransport` 负责物理收发批次（UART / RS485 / CAN）；`InterBoardParser` 负责帧同步与 CRC16；`InterBoardLink` 维护 Boot ID 会话、退役身份表与按 ID 帧序号防重放；`InterBoardEndpoint` 封装后台工作线程（默认 `poll_period_ms = 1`）、多优先级定时组包、裁判分片重组队列以及线程安全快照发布。

输入 / 依赖：[异步 UART 与 DMA](uart.md)、[板级：MC02 / RoboMaster Type-C](boards.md)

消费者：[双主控应用与执行器](application.md)、[舵轮底盘与功率缩放](chassis.md)、[大 Yaw 回中与独立速度环](big-yaw.md)、[裁判许可与功率预算](referee.md)

## 端点后台线程与双向 10 消息架构

```mermaid
flowchart LR
    subgraph Gimbal["云台主控 (1 ms 主循环 / USART10 1 Mbps)"]
        GA["GimbalApp<br/>2 ms 提交控制 / 大 Yaw / 航向<br/>每周期更新状态与 0x3E00 电机位"]
        GE["InterBoardEndpoint::start()<br/>后台线程 (1 ms poll, 2 ms control/imu)"]
        GR["InterBoardRefereeSource<br/>readRefereeFrame() 消费 0x0201"]
        GA -->|"submit / submitBigYaw /<br/>submitGimbalImuYaw / setMotorStatus"| GE
        GE -->|"snapshot()"| GA
        GE --> GR
    end

    subgraph Chassis["底盘主控 (2 ms 主循环 / USART1 1 Mbps)"]
        CA["ChassisApp<br/>setStatus / setBigYawFeedback /<br/>setReferee / setMotorStatus (0x01FF)"]
        CR["RefereeReceiver<br/>setFrameHandler() -> submitRefereeFrame()"]
        CE["InterBoardEndpoint::start()<br/>后台线程 (1 ms poll, 2 ms feedback)"]
        CA --> CE
        CR --> CE
        CE -->|"snapshot()"| CA
    end

    GE <-->|"ConfiguredInterBoardTransport (UART 1000000 8N1)<br/>v4 帧: 0x0001 / 0x0101-0103 / 0x0201 / 0x0301 / 0x0402-0404 / 0x0501"| CE
```

## 全部 10 种协议消息（`MessageId`）

`kMessageCount = 10`。表内“默认 / 实车周期”分别给出 `InterBoardEndpoint::Config` 默认值与 `sentry_gimbal` / `sentry_chassis` 实车覆盖值：

| `MessageId` | 十六进制 ID | 方向 | 载荷（B） | 默认 / 实车周期 | 对应 `InterBoardEndpoint` 接口与用途 |
| --- | --- | --- | ---: | --- | --- |
| `Heartbeat` | `0x0001` | 双向 | 20 | `50 ms` / `50 ms` | 端点自动发送，`Snapshot::peer`，承载 `sender_boot_id` 与就绪状态 |
| `ChassisControl` | `0x0101` | 云台 → 底盘 | 32 | `10 ms` / `2 ms` | `submit(ChassisCommand)` → `Snapshot::control` |
| `ChassisConstraint` | `0x0102` | 云台 → 底盘 | 20 | `20 ms` / `20 ms` | `setReferee(RefereeState)` → `Snapshot::constraint` |
| `ChassisFeedback` | `0x0103` | 底盘 → 云台 | 32 | `20 ms` / `20 ms` | `setStatus(RunStatus)` → `Snapshot::feedback` |
| `RefereeData` | `0x0201` | 底盘 → 云台 | 29–128 | 按需（最小 `1 ms`） | `submitRefereeFrame()` → `readRefereeFrame()`（分片透传 9–256 B 原裁判帧，每片 ≤ 100 B） |
| `OperatorControl` | `0x0301` | 云台 → 底盘 | 36 | `20 ms` / 按需可选 | `submitOperatorControl(OperatorControl)` → `Snapshot::operator_control`（附 `operator_control_valid`） |
| `BigYawRequest` | `0x0402` | 云台 → 底盘 | 36 | `10 ms` / `2 ms` | `submitBigYaw(BigYawRequest)` → `Snapshot::big_yaw_request` |
| `BigYawFeedback` | `0x0403` | 底盘 → 云台 | 24 | `10 ms` / `2 ms` | `setBigYawFeedback(BigYawFeedback)` → `Snapshot::big_yaw_feedback` |
| `GimbalImuYaw` | `0x0404` | 云台 → 底盘 | 32 | `20 ms` / `2 ms` | `submitGimbalImuYaw(GimbalImuYaw)` → `Snapshot::gimbal_imu`（线帧不含发送方 Boot ID，接收端由心跳补齐） |
| `MotorStatus` | `0x0501` | 双向 | 8 | `50 ms` / `50 ms` | `setMotorStatus(known_mask, online_mask)` → `Snapshot::peer_motor_status`（14 电机位图：底盘 `0x01FF`，云台 `0x3E00`） |

## 接口契约

### 1. `ConfiguredInterBoardTransport` 与 `InterBoardTransport`

```cpp
explicit ConfiguredInterBoardTransport::ConfiguredInterBoardTransport(
    const ConfiguredInterBoardTransport::Config &config,
    AsyncUart::DmaBuffers *dma = nullptr);

virtual InterBoardTransportKind InterBoardTransport::kind() const = 0;
virtual int InterBoardTransport::service(std::uint64_t now_ms) = 0;
virtual int InterBoardTransport::read(InterBoardTransport::RxChunk &out) = 0;
virtual int InterBoardTransport::send(const std::uint8_t *bytes, std::size_t size, std::uint32_t timeout_ms = 60) = 0;
virtual bool InterBoardTransport::txBusy() const = 0;
```

在静态内联 `std::variant` 存储中按 `InterBoardTransportKind`（`Uart` / `Rs485` / `Can`）一次性构造唯一物理后端，无堆分配、不支持运行期热切换。`Uart` / `Rs485` 需要静态 `__nocache AsyncUart::DmaBuffers`；纯 `Can` 后端传入 `dma = nullptr`（且必须独占 CAN 控制器，不能与 `motor::CanBus` 共用）。单批发送上限 `kTxCapacity = 240 B`（为 RS485 封装预留空间）。

**返回 / 输出：** `service()` 返回 `0`（本地就绪）、`-EAGAIN`（恢复中）或负 errno；`read()` 返回 `0`、`-EAGAIN`（空）或 `-EOVERFLOW`（断流，需丢弃半帧）；`send()` 返回 `0`（整批已接受）、`-EAGAIN`（背压）或负 errno。

**线程 / 时序：** 由 `InterBoardEndpoint` 唯一通信所有者线程驱动；构造不做 I/O，对象须存活至重启。

**错误 / 边界：** 后端未在 Kconfig 启用返回 `-ENOTSUP`；`Uart` / `Rs485` 缺少 `dma` 返回 `-EINVAL`；超过 `240 B` 返回 `-EMSGSIZE`。

### 2. `InterBoardEndpoint` 构造 / `start()` / `poll()`

```cpp
InterBoardEndpoint::InterBoardEndpoint(InterBoardTransport &transport,
                                       const InterBoardEndpoint::Config &config);
[[nodiscard]] int InterBoardEndpoint::start();
void InterBoardEndpoint::poll(std::uint64_t now_ms);
```

- `start()`：校验 `Config` 并启动专属后台通信线程（栈 `CONFIG_SKYWALKER_INTERBOARD_STACK_SIZE` 默认 `4096 B`，优先级 `CONFIG_SKYWALKER_INTERBOARD_PRIORITY` 默认 `6`），每 `poll_period_ms`（默认 `1 ms`）调用内部 `serviceOnce()` 推进收发、Boot ID 会话与快照发布。正式 `sentry_gimbal`（主循环 1 ms，配 `control_period_ms = 2, imu_period_ms = 2`）与 `sentry_chassis`（主循环 2 ms，配 `control_period_ms = 2`）均通过 `start()` 运行独立后台线程。
- `poll(now_ms)`：单线程手动步进入口，专用于确定性单元测试或无独立线程样例；与 `start()` **严格互斥**，一旦 `start()` 占领传输所有权，`poll()` 将被静默忽略。

| `InterBoardEndpoint::Config` 字段 | 默认值与实车覆盖 |
| --- | --- |
| `role` | `BoardRole::GimbalController` 或 `BoardRole::ChassisController`（必填） |
| `command_timeout_ms` / `status_timeout_ms` / `heartbeat_timeout_ms` | `100 ms` / `100 ms` / `200 ms` |
| `tx_timeout_ms` | `60 ms`（范围 `1..1000 ms`） |
| `heartbeat_period_ms` / `aux_period_ms` | `50 ms`（心跳与 `MotorStatus`）/ `20 ms`（约束、反馈、操作控制） |
| `control_period_ms` / `imu_period_ms` | 默认 `10 ms` / `20 ms`；正式哨兵均覆盖为 **`2 ms`** |
| `poll_period_ms` | 默认 `1 ms`（范围 `1..1000 ms`） |

**返回 / 输出：** `start()` 返回 `0` 表示后台线程已调度（实际传输就绪查 `Snapshot::state` 与 `error`）；ISR 调用 `-EWOULDBLOCK`；配置非法 `-EINVAL`；重复启动 `-EALREADY`；若已先使用过手动 `poll()` 返回 `-EBUSY`。

**线程 / 时序：** 对象、传输实例与 DMA 缓冲须静态存活至重启。

**错误 / 边界：** 首次运行 `serviceOnce()` 通过硬件熵源生成非零 `local_boot_id`。

### 3. 控制、状态、航向与电机在线发布接口

```cpp
void InterBoardEndpoint::submit(const robotics::ChassisCommand &command);
[[nodiscard]] int InterBoardEndpoint::submitOperatorControl(const robotics::OperatorControl &control);
void InterBoardEndpoint::setReferee(const robotics::RefereeState &referee);
void InterBoardEndpoint::setStatus(const robotics::RunStatus &status);
void InterBoardEndpoint::submitGimbalImuYaw(const robotics::GimbalImuYaw &sample);
void InterBoardEndpoint::submitBigYaw(const robotics::BigYawRequest &request);
void InterBoardEndpoint::setBigYawFeedback(const robotics::BigYawFeedback &feedback);
void InterBoardEndpoint::setMotorStatus(std::uint32_t known_mask, std::uint32_t online_mask);
```

上述方法均以短自旋锁拷贝调用方的值对象到出站缓存，由后台线程按各消息周期编码发送，**重发同一生产者缓存时不会续期原始生产时间戳或 `source_age_ms`**。

| 方法 | 角色与关键语义 |
| --- | --- |
| `submit()` | 云台提交 `ChassisCommand`（`0x0101`）；重新上线后非停止命令须越过上线基线序号才发往底盘 |
| `submitOperatorControl()` | 仅云台可用（非云台返回 `-EACCES`）；`run_allowed` / `emergency_stop` / `clear_event_id` 互斥冲突或缺少有效戳/`receiver_boot_id` 返回 `-EINVAL` |
| `setReferee()` | 提交裁判聚合态供 `0x0102 ChassisConstraint` 编码 |
| `setStatus()` | 提交本板执行器 `RunStatus`（用于心跳就绪位与底盘 `0x0103 ChassisFeedback`） |
| `submitGimbalImuYaw()` | 仅云台可用；提交 `0x0404` 载体航向（实车传递板载 BMI088 载体航向/去偏角速度），须绑定当前 `peer.sender_boot_id`，源年龄超过 `50 ms` 自动标无效 |
| `submitBigYaw()` / `setBigYawFeedback()` | 云台提交大 Yaw 世界角速度意图（`0x0402`），底盘回传执行状态与实测关节速度（`0x0403`） |
| `setMotorStatus(known_mask, online_mask)` | 双向发布 `0x0501`；内部按 `kVehicleMotorMaskAll`（`0x3FFF`）与 `online_mask & known_mask` 截断，底盘发布 `kChassisMotorMask = 0x01FF`，云台发布 `kGimbalMotorMask = 0x3E00` |

**返回 / 输出：** 除 `submitOperatorControl()` 返回 `0` / `-EACCES` / `-EINVAL` 外，其余均为 `void`；提交仅代表写入出站缓存，不代表物理发送完成。

**线程 / 时序：** 应用主循环线程安全调用。

**错误 / 边界：** 禁止篡改上游生产者的 `stamp` 伪装新数据；状态停止生产超过 `status_timeout_ms` 后，发送端自动撤销 `ready` / `armed` 位。

### 4. 裁判原始帧分片转发：`submitRefereeFrame()` / `readRefereeFrame()`

```cpp
int InterBoardEndpoint::submitRefereeFrame(const std::uint8_t *bytes,
                                           std::size_t size,
                                           std::uint64_t receive_ms);
int InterBoardEndpoint::readRefereeFrame(RefereeRelayFrame &out);
```

面向 `0x0201 RefereeData` 的底盘 → 云台原始裁判 A5 帧可靠分片转发（单帧 `9..256 B`，每片最多 `100 B`，收发队列各深度 `8` 帧）。分片仅利用心跳与控制反馈之后的批次剩余空间，按双板 Boot ID 严格绑定，首尾片重组间隔超过 `100 ms` 或整帧总龄（`source_age_ms + 等待时间`）超过 `300 ms` 或对端重启时自动丢弃。

| 底层回调绑定（`InterBoardLink`） | 说明 |
| --- | --- |
| `InterBoardLink::setRefereeHandler(RefereeHandler handler, void *context)` | 底层分片接收钩子；`InterBoardEndpoint` 构造时自动将其绑定到内部 `receiveRefereeFragment()`。业务层如需原始裁判帧回调，底盘用 `RefereeReceiver::setFrameHandler()`，云台用 `InterBoardRefereeSource::setFrameHandler()` |

**返回 / 输出：**
- `submitRefereeFrame()`（仅底盘）：`0` 已入队；ISR 返回 `-EWOULDBLOCK`；非底盘 `-EACCES`；空指针/长度不在 `9..256` 或首字节非 `0xA5` 返回 `-EINVAL`；对端离线 `-ENOTCONN`；TX 队列满 `-ENOSPC`。
- `readRefereeFrame()`（仅云台）：`0` 弹出一帧完整 `RefereeRelayFrame`；ISR 返回 `-EWOULDBLOCK`；非云台 `-EACCES`；无有效未过期帧 `-EAGAIN`。

**线程 / 时序：** 仅线程上下文调用，内部短自旋锁保护；底盘直接在 `RefereeReceiver::setFrameHandler()` 回调中非阻塞调用 `submitRefereeFrame()`。

**错误 / 边界：** 队列满时拒绝新帧，不覆盖未发完的分片。

### 5. `snapshot()`

```cpp
InterBoardEndpoint::Snapshot InterBoardEndpoint::snapshot() const;
```

返回全部 9 类缓存业务状态（`peer`、`control`、`constraint`、`feedback`、`operator_control` + `operator_control_valid`、`big_yaw_request`、`big_yaw_feedback`、`gimbal_imu`、`peer_motor_status`）以及 `local_boot_id`、`state`（`NotStarted` / `Starting` / `Running` / `InitFailed`）、`online`、`error`、`transport`、`parser_stats` 与 `rejected_frames`。

在后台线程模式（`start()`）下，`snapshot()` 会在读者侧按当前单调时刻重新核验心跳在线状态、Boot ID 匹配与转发总龄（`50 ms` 航向、`command_timeout_ms` 控制/大 Yaw 请求、`status_timeout_ms` 大 Yaw 反馈、`heartbeat_timeout_ms` 电机在线状态），过期或离线时自动清空/撤销对应字段。

**返回 / 输出：** 线程安全的 `Snapshot` 值副本。

**线程 / 时序：** 多读者安全，可由控制线程与遥测线程并发读取。

**错误 / 边界：** `online == true` 仅代表对端心跳在 `200 ms` 内新鲜，各业务字段仍须单独检查各自 `valid` 与 `stamp`。

### 6. `InterBoardLink` / `InterBoardParser` / `InterBoardCodec`（底层协议层）

```cpp
explicit InterBoardLink::InterBoardLink(BoardRole role);
int InterBoardLink::processRxBytes(const std::uint8_t *bytes, std::size_t size, std::uint64_t now_ms);
void InterBoardLink::setRefereeHandler(InterBoardLink::RefereeHandler handler, void *context);
void InterBoardLink::setLocalBootId(std::uint64_t boot_id);
void InterBoardLink::discardPartial();
void InterBoardLink::invalidateControl();
bool InterBoardLink::peerOnline(std::uint64_t now_ms, std::uint32_t timeout_ms = 200) const;
```

供自定义通信线程或协议单测直接使用：`InterBoardCodec` 提供全 10 类消息的静态 `encode*()` / `decode*()` 方法；`InterBoardLink` 维护容量 `8` 的退役 Boot ID 表（防止重启回放；表满后失败关闭直至本机重启），并提供 `latestHeartbeat()` / `latestChassisControl()` / `latestChassisConstraint()` / `latestChassisFeedback()` / `latestOperatorControl()` / `latestBigYawRequest()` / `latestBigYawFeedback()` / `latestGimbalImuYaw()` / `latestMotorStatus()` 与 `stats()` / `rejectedFrames()` 查询。

## 调用示例

### 双板正式应用标准用法（后台 I/O 线程 + 快照交换）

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

int startLink() {
    return endpoint.start();
}

void controlCycle(const robotics::ChassisCommand &cmd,
                  const robotics::BigYawRequest &big_yaw,
                  const robotics::GimbalImuYaw &imu_yaw,
                  const robotics::RunStatus &status,
                  std::uint32_t local_motor_online) {
    const auto rx = endpoint.snapshot();
    // 业务先消费 rx.online / rx.peer / rx.feedback / rx.big_yaw_feedback / rx.peer_motor_status
    (void)rx;
    endpoint.submit(cmd);
    endpoint.submitBigYaw(big_yaw);
    endpoint.submitGimbalImuYaw(imu_yaw);
    endpoint.setMotorStatus(robotics::kGimbalMotorMask, local_motor_online);
    endpoint.setStatus(status);
}
```

## 调用顺序

1. 确认双板固件使用同一 `kInterBoardProtocolVersion = 4` 与相同物理配置（实车：云台 `USART10` ↔ 底盘 `USART1`，**1 Mbps 8N1**）。
2. 静态构造 `__nocache DmaBuffers`、`ConfiguredInterBoardTransport` 与 `InterBoardEndpoint`。
3. 应用初始化阶段显式调用一次 `endpoint.start()`（须早于依赖它的 `CommandManager::start()`）。
4. 主循环（云台 `1 ms`、底盘 `2 ms`）先通过 `endpoint.snapshot()` 读取对端最新状态并核对 Boot ID，再按本板节拍（云台每 `2 ms` 提交运动/航向，每周期更新状态与电机掩码）调用 `submit*()` / `set*()`。
5. 对端心跳中断或 `sender_boot_id` 变化时，由应用层撤销当前授权或挂起执行器，等待新会话重新建立。

## 配置与使用边界

| 配置项 | 作用与前提 |
| --- | --- |
| `CONFIG_SKYWALKER_INTERBOARD` / `INTERBOARD_ENDPOINT` | 启用 v4 协议栈与后台端点（依赖 `CONFIG_ENTROPY_GENERATOR` 生成随机 Boot ID） |
| `CONFIG_SKYWALKER_INTERBOARD_STACK_SIZE` / `PRIORITY` | 端点线程默认栈 `4096 B`、优先级 `6` |
| `CONFIG_SKYWALKER_INTERBOARD_RS485` / `INTERBOARD_CAN` | 可选 RS485 轮询或分段经典 CAN 后端；底盘 CAN1/2/3 已被电机占满，实车默认固定 UART |
| 实车串口参数 | 云台 `USART10`、底盘 `USART1`，均配置 `current-speed = <1000000>`（1 Mbps 8N1） |

- v4 已彻底移除旧版 `resume_generation` 机制，请勿混用历史文档。
- 帧头 `frame_sequence` 是物理发包序号，不是业务生产者的 `stamp.sequence`。
- `0x0501 MotorStatus` 的 `known_mask` / `online_mask` 为每电机 1 位（共 14 位），与遥测 `packVehicleMotorStatus()` 的每电机 2 位编码不同，不能直接互换。
- 禁止对同一 `InterBoardEndpoint` 混用 `start()` 与 `poll()`。

## 正文与源码

- [板间协议 v4 规范](../protocols/interboard-v4.md) · [板间多后端说明](../modules/communication/interboard-transports.md) · [通信模块架构](../modules/communication/communication.md)
- [interboard_protocol.hpp](../../include/communication/interboard/interboard_protocol.hpp) · [interboard_codec.hpp](../../include/communication/interboard/interboard_codec.hpp) · [interboard_parser.hpp](../../include/communication/interboard/interboard_parser.hpp) · [interboard_link.hpp](../../include/communication/interboard/interboard_link.hpp) · [interboard_endpoint.hpp](../../include/communication/interboard/interboard_endpoint.hpp) · [interboard_transport.hpp](../../include/communication/interboard/interboard_transport.hpp) · [configured_interboard_transport.hpp](../../include/communication/interboard/configured_interboard_transport.hpp)
- [interboard_endpoint.cpp](../../lib/communication/interboard_endpoint.cpp) · [interboard_link.cpp](../../lib/communication/interboard_link.cpp) · [interboard_codec.cpp](../../lib/communication/interboard_codec.cpp) · [interboard_parser.cpp](../../lib/communication/interboard_parser.cpp) · [interboard.hpp](../../include/robotics/messages/interboard.hpp)

[全部接口参考](README.md) · [文档同步清单](../maintenance.md)
