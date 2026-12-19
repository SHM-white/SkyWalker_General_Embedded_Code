# 裁判许可与功率预算：接口与调用参考

> **定位**：编译期版本化（RM2027 / RM2026）的裁判串口后台接收、CRC8/CRC16 流式解析、原始 A5 帧回调转发与跨板裁判许可集成。  
> **头文件 / 命名空间**：`include/communication/referee/{referee_receiver,referee_service,referee_parser,referee_protocol,referee_2026_parser,referee_2027_parser}.hpp`（`skywalker::communication`）· `include/robotics/command/receiver_sources.hpp`（`skywalker::robotics`）  
> **Kconfig / 线程边界**：`CONFIG_SKYWALKER_REFEREE` + 互斥 choice `RM2027`（默认）/ `RM2026` + `SKYWALKER_UART_TRANSPORT`；`RefereeReceiver` 独占串口与后台线程（默认栈 `3072 B`、优先级 `6`），`setFrameHandler()` 须在 `start()` 前绑定，`snapshot()` 多读者安全。  
> **核心单位与约定**：时间戳单位 **ms**；功率 `W`、缓冲能量 `J`、弹速上限 `m/s`；整体 `online` 与机器人许可、功率、初速度上限各自维护独立时间戳，互不续期。

**接入状态：已有代码。** 编译期二选一支持 RM2027 V1.0.0（默认）与 RM2026 V1.3.0，当前解析 `0x0201`（机器人状态与三路输出许可）与 `0x0202`（缓冲能量），并通过原始帧回调支持任意合法 A5 帧（含未知命令号）透传转发。正式底盘在 `USART10`（115200 8N1）接收裁判并经板间 `0x0201 RefereeData` 分片转发至云台 `InterBoardRefereeSource`，云台再借帧回调透传给导航串口。

## 职责与关联

`RefereeParser` 统一执行流式帧头扫描（`0xA5`）、CRC8/CRC16 校验与原始帧回调派发，并将有效载荷路由至编译期固定的 `Referee2027Parser` 或 `Referee2026Parser`；`RefereeService` 封装超时判在线；`RefereeReceiver` 独占 `AsyncUart` 与独立后台线程发布 `Snapshot`；`RefereePermissionSource`（本地串口）与 `InterBoardRefereeSource`（跨板重组）作为 `IPermissionSource` 接入 `CommandManager`。

输入 / 依赖：[异步 UART 与 DMA](uart.md)、[双主控板间通信](interboard.md)

消费者：[来源适配与手动映射](command-sources.md)、[命令仲裁与后台服务](command.md)、[舵轮底盘与功率缩放](chassis.md)、[摩擦轮与拨盘发射执行](shooter.md)

## 底盘接收到云台跨板转发数据流

```mermaid
flowchart LR
    U["底盘 USART10<br/>115200 8N1 裁判流"] --> R["RefereeReceiver 后台线程<br/>start() 驱动 AsyncUart + RefereeService"]
    R -->|"snapshot() 多读者短锁副本"| C["ChassisApp<br/>底盘许可与功率预算"]
    R -->|"setFrameHandler() 同步回调<br/>全部 CRC 合法 A5 原帧"| S["InterBoardEndpoint::submitRefereeFrame()<br/>按 0x0201 分片转发 (≤100B/片)"]
    S -->|"1 Mbps 板间 UART"| E["云台 InterBoardEndpoint<br/>按 Boot ID 重组完整原帧"]
    E -->|"readRefereeFrame()"| I["InterBoardRefereeSource::sample()<br/>换算本板时间戳并重解析 CRC"]
    I --> M["CommandManager<br/>裁判许可与状态"]
    I -->|"setFrameHandler()"| N["NavigationReceiver::forwardRefereeFrame()<br/>透传至云台 USART1 导航"]
```

## 接口契约

### 1. `RefereeReceiver` 构造 / `setFrameHandler()` / `start()` / `snapshot()`

```cpp
RefereeReceiver::RefereeReceiver(const device *device,
                                 AsyncUart::DmaBuffers &dma,
                                 std::uint32_t timeout_ms = 500);
int RefereeReceiver::setFrameHandler(RefereeParser::FrameHandler handler, void *context);
[[nodiscard]] int RefereeReceiver::start();
RefereeReceiver::Snapshot RefereeReceiver::snapshot() const;
```

独占裁判串口的线程化接收器。后台线程以 1 ms 周期推进 `AsyncUart::service()`、懒初始化/100 ms 故障重试、有界读取最多 8 块字节并更新受自旋锁保护的 `Snapshot`（含 `referee`、`state`、`rx_chunks`、`resets`、`dropped`、`uart_error`）。

| 接口 / 参数 | 含义与边界 |
| --- | --- |
| `device` / `dma` | 独占裁判 UART 与静态 `__nocache AsyncUart::DmaBuffers`（存活至重启） |
| `timeout_ms` | 整体 `referee.online` 离线阈值（ms），必须 `> 0`，默认 `500 ms` |
| `setFrameHandler(handler, context)` | 必须在 `start()` 前调用；回调在接收器线程内同步执行，接收完整 CRC 合法原始帧（含未知命令 ID），**严禁阻塞** |
| `start()` | 启动独立工作线程（栈 `CONFIG_SKYWALKER_REFEREE_RX_STACK_SIZE` 默认 `3072 B`，优先级 `CONFIG_SKYWALKER_REFEREE_RX_PRIORITY` 默认 `6`） |
| `snapshot()` | 多读者安全拷贝，按读取时刻以 `robotics::isFresh(referee.stamp, now, timeout_ms)` 重新判定 `referee.online` |

**返回 / 输出：**
- `setFrameHandler()`：`0` 成功；ISR 中调用返回 `-EWOULDBLOCK`；已启动后调用返回 `-EBUSY`。
- `start()`：`0` 表示工作线程已创建（串口实际就绪见 `Snapshot::state` 与 `uart_error`）；ISR 返回 `-EWOULDBLOCK`；`timeout_ms == 0` 返回 `-EINVAL`；重复启动返回 `-EALREADY`。
- `snapshot()`：返回 `Snapshot` 值副本；`State` 取值 `NotStarted` / `Starting` / `Running` / `InitFailed`。

**线程 / 时序：** `RefereeReceiver` 仅支持单次启动，无 `stop()` 或析构协议。若交给 `RefereePermissionSource`，则由 `CommandManager::start()` 统一调用 `start()`；若在应用内先行调用 `setFrameHandler()`，须在 `start()` 之前完成。

**错误 / 边界：** `Snapshot::state == Running` 且 `uart_error == 0` 仅说明串口层运行正常，不替代具体机构许可与字段时间戳检查。

### 2. `InterBoardRefereeSource` 与 `RefereePermissionSource`

```cpp
explicit InterBoardRefereeSource::InterBoardRefereeSource(communication::InterBoardEndpoint &endpoint);
int InterBoardRefereeSource::start() override;
int InterBoardRefereeSource::sample(std::uint64_t now_ms,
                                    robotics::RefereeState &out,
                                    robotics::SourceDiagnostics &diagnostics) override;
void InterBoardRefereeSource::setFrameHandler(communication::RefereeParser::FrameHandler handler, void *context);

explicit RefereePermissionSource::RefereePermissionSource(communication::RefereeReceiver &receiver);
int RefereePermissionSource::start() override;
int RefereePermissionSource::sample(std::uint64_t now_ms,
                                    robotics::RefereeState &out,
                                    robotics::SourceDiagnostics &diagnostics) override;
```

- `InterBoardRefereeSource`（位于 `include/robotics/command/receiver_sources.hpp`）：面向云台板消费跨板转发的裁判帧，不占用本地裁判串口。每次 `sample()` 最多读取 8 帧 `endpoint_.readRefereeFrame()`，将时间戳还原为 `frame.receive_ms - frame.source_age_ms` 送入内部独立 `RefereeService` 重校验并解码，确保轮询不续期原权限时间；对端离线或 `sender_boot_id` 变更时自动 `service_.reset()`。支持 `setFrameHandler()`（例如 `sentry_gimbal` 将重组后的原帧转发至 `NavigationReceiver::forwardRefereeFrame()`）。
- `InterBoardRefereeSource::start()` 直接返回 `0`：共享的 `InterBoardEndpoint` 必须由应用在 `CommandManager::start()` 之前显式启动，权限来源不负责启停板间线程。
- `RefereePermissionSource`：直接包装本地 `RefereeReceiver`，`start()` 转发至 `receiver_.start()`，`sample()` 读取 `receiver_.snapshot()`。

**返回 / 输出：** `sample()` 返回 `0` 并填充 `out` 与 `diagnostics`。

**线程 / 时序：** 由 `CommandManager` 后台仲裁线程唯一拥有 `sample()`；`setFrameHandler()` 须在 `CommandManager::start()` 前绑定。

**错误 / 边界：** 对端离线时 `InterBoardRefereeSource::sample()` 输出清空后的 `RefereeState{}`，不延续历史许可。

### 3. `RefereeParser` 与 `RefereeService`

```cpp
using RefereeParser::FrameHandler = void (*)(const std::uint8_t *frame, std::size_t size, void *context);
void RefereeParser::setFrameHandler(RefereeParser::FrameHandler handler, void *context);
int RefereeParser::reset();
void RefereeParser::discardPartial();
int RefereeParser::consume(const std::uint8_t *bytes, std::size_t size, std::uint64_t timestamp_ms);
const robotics::RefereeState &RefereeParser::state() const;
const RefereeParser::Stats &RefereeParser::stats() const;

explicit RefereeService::RefereeService(std::uint32_t timeout_ms = 500);
int RefereeService::processBytes(const std::uint8_t *bytes, std::size_t size, std::uint64_t now_ms);
void RefereeService::discardPartial();
void RefereeService::reset();
void RefereeService::setFrameHandler(RefereeParser::FrameHandler handler, void *context);
int RefereeService::snapshot(std::uint64_t now_ms, robotics::RefereeState &out) const;
```

`RefereeParser` 维护 256 字节帧缓冲与逐字节接收时间戳数组，校验 `0xA5` 帧头、CRC8、总长度（`data_len + 9 ≤ 256`）及 CRC16；任意通过 CRC16 的完整帧都会先递增 `stats().valid_frames` 并同步触发 `FrameHandler`（包括未知命令号），再交由编译期选中的赛季解析器解码更新 `state_`。半帧装配超过 `100 ms` 或时钟回退时递增 `assembly_timeouts` 并滑动重同步。

**返回 / 输出：** `consume()` / `processBytes()` 返回 `0` 或 `-EINVAL`（空指针配非零长度）；`RefereeService::snapshot()` 返回 `0`（在线）、`-EAGAIN`（尚无有效帧）或 `-ESTALE`（已过期，仍复制 `out`）。

**线程 / 时序：** 单一所有者线程调用；不得将 `state()` / `stats()` 返回的引用跨线程传递。

**错误 / 边界：** `Stats` 分别记录 `valid_frames`、`crc8_errors`、`crc16_errors`、`length_errors`、`unknown_commands` 与 `assembly_timeouts`。坏帧或未知命令绝不刷新已有许可时间戳。

### 4. `refereeCrc8()` / `refereeCrc16()` 与赛季解码器

```cpp
std::uint8_t refereeCrc8(const std::uint8_t *data, std::size_t size);
std::uint16_t refereeCrc16(const std::uint8_t *data, std::size_t size);

static RefereeDecodeResult Referee2026Parser::decode(std::uint16_t command_id,
                                                     const std::uint8_t *payload,
                                                     std::size_t length,
                                                     const robotics::MessageStamp &stamp,
                                                     robotics::RefereeState &state);
static RefereeDecodeResult Referee2027Parser::decode(std::uint16_t command_id,
                                                     const std::uint8_t *payload,
                                                     std::size_t length,
                                                     const robotics::MessageStamp &stamp,
                                                     robotics::RefereeState &state);
```

通过 `lib/Kconfig` 互斥 `choice SKYWALKER_REFEREE_PROTOCOL` 在编译期二选一（默认 `CONFIG_SKYWALKER_REFEREE_RM2027=y`，旧赛季改选 `CONFIG_SKYWALKER_REFEREE_RM2026=y`）；CMake 仅编译链接选中赛季的源文件，不支持运行期热切换。

| 命令 | RM2026 V1.3.0 | RM2027 V1.0.0（默认） | 适配差异与安全边界 |
| --- | --- | --- | --- |
| 帧封装 | `0xA5` + 5 B 头 + 2 B 命令 + 载荷 + CRC16 | 不变 | 公共 `RefereeParser` 复用扫描与双 CRC |
| `0x0201` | 13 B，偏移 12 为三路输出许可掩码 | 17 B，偏移 12–15 为 float 初速度上限，偏移 16 为输出许可 | 严格校验载荷长度，防止将 2027 浮点首字节误判为输出许可；`bullet_speed_limit_stamp` 仅 2027 置有效 |
| `0x0202` | 14 B，偏移 8–9 为缓冲能量 | 不变 | 前 8 字节保留，不伪造实测 `chassis_power_w` |

## 调用示例

### 底盘接收裁判并绑定原始帧回调转发至板间

```cpp
#include <communication/interboard/interboard_endpoint.hpp>
#include <communication/referee/referee_receiver.hpp>
#include <core/clock.hpp>

using namespace skywalker;

static communication::AsyncUart::DmaBuffers referee_dma __nocache;
static communication::RefereeReceiver referee(DEVICE_DT_GET(DT_ALIAS(referee_uart)), referee_dma);

int startRefereeForwarding(communication::InterBoardEndpoint &endpoint) {
    int rc = referee.setFrameHandler(
        [](const std::uint8_t *bytes, std::size_t size, void *ctx) {
            auto &link = *static_cast<communication::InterBoardEndpoint *>(ctx);
            (void)link.submitRefereeFrame(bytes, size, core::monotonicTimeUs() / 1000);
        },
        &endpoint);
    if (rc < 0)
        return rc;
    return referee.start();
}

void readRefereeStatus() {
    const auto snap = referee.snapshot();
    const auto &permit = snap.referee.robot.chassis_output;
    (void)permit;
}
```

## 调用顺序

1. 在 `prj.conf` 核对赛季选择（默认 `CONFIG_SKYWALKER_REFEREE_RM2027=y`），静态分配 `__nocache DmaBuffers` 与 `RefereeReceiver`。
2. 如需原始帧透传（底盘转发板间或云台转发导航），必须在 `start()` 之前调用 `setFrameHandler()`。
3. 启动顺序：云台先 `endpoint_.start()`，再 `commands_.bindPermissions(referee_source_)` 与 `commands_.start()`；底盘依次启动 `endpoint_.start()` 与 `referee_.start()`。
4. 业务与仲裁层按机构分别检查 `chassis_output` / `gimbal_output` / `shooter_output` 的 `valid`、`enabled` 与独立 `stamp`，以及 `power.limit_stamp` / `power.stamp`。

## 配置与使用边界

| 配置项 | 作用与前提 |
| --- | --- |
| `CONFIG_SKYWALKER_REFEREE` / `SKYWALKER_UART_TRANSPORT` | 启用裁判解析库与后台串口接收器 |
| `CONFIG_SKYWALKER_REFEREE_RM2027` / `RM2026` | 编译期互斥选择，修改后须重新构建与烧录 |
| `CONFIG_SKYWALKER_REFEREE_RX_STACK_SIZE` / `PRIORITY` | 后台线程默认栈 `3072 B`、优先级 `6` |
| 许可门控策略 | `CommandManager` 库默认 `require_referee_for_chassis/gimbal/shooter` 为 `true`；当前实车 `sentry_gimbal` 与 `sentry_chassis` 代码中按现阶段上车配置显式覆写为 `false`，上线赛事须以实际应用代码为准 |

- 当前解码器仅解析 `0x0201` 与 `0x0202`，不覆盖比赛状态、小地图、UI 等其余裁判命令；但 `setFrameHandler()` 会透传全部 CRC 合法的原始 A5 帧供导航或上位机消费。
- `0x0201` 仅更新功率限额、初速度上限（2027）与三路输出许可，不刷新 `0x0202` 的缓冲能量时间戳。
- 切换赛季协议后应运行 `west twister -T tests/protocols -p native_sim/native/64` 验证协议回归测试。

## 正文与源码

- [裁判台架样例](../../samples/communication/referee/README.md) · [命令与许可服务](../modules/robotics/command-service.md) · [板间协议 v4](../protocols/interboard-v4.md)
- [referee_receiver.hpp](../../include/communication/referee/referee_receiver.hpp) · [referee_service.hpp](../../include/communication/referee/referee_service.hpp) · [referee_parser.hpp](../../include/communication/referee/referee_parser.hpp) · [referee_protocol.hpp](../../include/communication/referee/referee_protocol.hpp)
- [referee_2026_parser.hpp](../../include/communication/referee/referee_2026_parser.hpp) · [referee_2027_parser.hpp](../../include/communication/referee/referee_2027_parser.hpp) · [receiver_sources.hpp](../../include/robotics/command/receiver_sources.hpp)
- [referee.cpp](../../lib/communication/referee.cpp) · [referee_receiver.cpp](../../lib/communication/referee_receiver.cpp) · [referee_2026.cpp](../../lib/communication/referee_2026.cpp) · [referee_2027.cpp](../../lib/communication/referee_2027.cpp) · [receiver_sources.cpp](../../lib/robotics/receiver_sources.cpp)
- [referee.hpp](../../include/robotics/messages/referee.hpp) · [lib/Kconfig](../../lib/Kconfig)

[全部接口参考](README.md) · [文档同步清单](../maintenance.md)
