# 视觉链路与 AB 协议：接口与调用参考

> **定位**：面向 RM2026-AutoAim 的独立视觉收发协议栈（AB 29 B 下行目标 / 43 B 上行姿态反馈），通过 `AsyncUart` 透明支持硬件 UART DMA 与板载 USB CDC ACM 虚拟串口。  
> **头文件 / 命名空间**：`include/communication/vision/{vision_receiver,vision_link,ab_protocol,vision_protocol,vision_types}.hpp` · `skywalker::communication::vision`  
> **Kconfig / 线程边界**：`CONFIG_SKYWALKER_VISION` + `CONFIG_SKYWALKER_VISION_AB` + `CONFIG_SKYWALKER_VISION_RECEIVER`（USB 模式加配 `USB_DEVICE_STACK_NEXT` + `CDC_ACM_SERIAL_INITIALIZE_AT_BOOT`）；`VisionReceiver` 独占传输与后台线程，`snapshot()` / `setFeedback()` 支持跨线程调用。  
> **核心单位与约定**：角度 `rad`、角速度 `rad/s`、角加速度 `rad/s²`、弹速 `m/s`、时间戳 `core::TimeUs`（μs）；四元数为 Hamilton `wxyz`（机体→世界 `B→W`）；AB 线上无参考系元数据，双方按本地 `command_reference` 显式约定。

**接入状态：已有代码。** 正式云台 `sentry_gimbal` 已通过板载全速 USB CDC ACM（`vision-uart = &cdc_acm_uart0`，`usbotg_hs` PA11/PA12，不占用 DMA 通道与物理 UART 引脚）接入 AB 协议，由 `AsyncUart` 自动回退至 IRQ FIFO 模式运行；云台构造参数为 `feedback_period_us = 2000`（**2 ms / 500 Hz** 上行 43 字节反馈）与 `allow_unknown_ballistics = true`（未接实测弹速/弹数时编码为 0，头部外置 IMU 姿态与角速度仍强制要求新鲜有效）。

## 职责与关联

`AbProtocol` 实现 `VisionProtocol` 契约，负责 29 字节下行控制帧解析与 43 字节上行反馈帧编码及 CRC16 校验；`VisionLink` 校验时间戳单调性、目标有限性、反馈各字段有效期及姿态/陀螺最大时间偏斜；`VisionReceiver` 独占 `AsyncUart` 与独立后台线程（默认栈 `4096 B`、优先级 `6`）驱动周期收发。视觉模块不持有 IMU、不仲裁整车模式、也不直接操作电机或发射机构。

输入 / 依赖：[异步 UART 与 DMA](uart.md)

消费者：[来源适配与手动映射](command-sources.md)、[双主控应用与执行器](application.md)

## USB CDC ACM 集成与收发流水线

```mermaid
flowchart LR
    H["上位机 RM2026-AutoAim<br/>29B 下行目标 / 43B 上行反馈"] <-->|"USB 全速 PA11/PA12<br/>cdc_acm_uart0 (vision-uart)"| A["AsyncUart<br/>自动 enterIrqMode() IRQ FIFO<br/>(硬件 UART 自动走 DMA)"]
    A -->|"RxChunk (ms x 1000 -> us)"| W["VisionReceiver 后台线程<br/>1 ms 轮询 RX + 2 ms TX"]
    W --> L["VisionLink + AbProtocol<br/>CRC16 + 有效期与时间偏斜校验"]
    L -->|"snapshot() 读者侧算 aim_fresh"| VS["VisionSource -> CommandManager"]
    G["GimbalApp 主循环 (1 ms)<br/>拷贝头部 CAN IMU 姿态与陀螺"] -->|"setFeedback() 保留原始时间戳"| W
```

## 接口契约

### 1. `VisionReceiver` 构造 / `start()` / `snapshot()` / `setFeedback()`

```cpp
VisionReceiver::VisionReceiver(const device *uart,
                               AsyncUart::DmaBuffers &dma,
                               VisionProtocol &protocol,
                               const VisionReceiver::Config &config);
int VisionReceiver::start();
VisionReceiver::Snapshot VisionReceiver::snapshot() const;
int VisionReceiver::setFeedback(const Feedback &feedback);
```

独占串口（或 USB CDC ACM 设备）与静态 `VisionProtocol` 实例的后台工作线程封装。`Config::feedback_period_us` 默认为 `0`（仅接收、不发送伪造反馈）；设为正值（如 `sentry_gimbal` 的 `2000 μs`）后按周期调用 `VisionLink::encodeFeedback()` 并经 `AsyncUart::send()` 回传，TX 忙或反馈无效时自动跳过并递增 `tx_skipped`。

| 参数 / 配置字段 | 含义与边界 |
| --- | --- |
| `uart` | 专属视觉设备（`DT_ALIAS(vision_uart)`，实车为 `&cdc_acm_uart0`） |
| `dma` | 专属静态 `__nocache AsyncUart::DmaBuffers`（即便 USB 回退到 IRQ 模式仍用作 TX 副本存储） |
| `protocol` | 长生命周期 `AbProtocol` 或自定义 `VisionProtocol` 实现 |
| `config.link` | `VisionLink::Config` 超时配置 |
| `config.feedback_period_us` | 上行反馈周期（μs）；`0` 禁用上行，实车 `sentry_gimbal` 设为 `2000`（2 ms） |

**返回 / 输出：**
- `start()`：`0` 表示 `VisionLink::init()` 成功且后台线程已创建；重复调用返回 `-EALREADY`；配置/协议校验失败返回对应负 errno（并复位启动标志）。串口就绪状态另由 `Snapshot::state`（`NotStarted` / `Starting` / `Running` / `InitFailed`）与 `uart_error` 报告。
- `snapshot()`：返回 `Snapshot{link, state, rx_chunks, resets, dropped, tx_frames, tx_skipped, uart_error, tx_error}`，在读者侧按当前 `monotonicTimeUs()` 重新判定 `link.aim_fresh`。
- `setFeedback()`：委托 `link_.setFeedback()` 复制实测反馈。

**线程 / 时序：** `start()` 仅由初始化线程或 `CommandManager::start()`（经 `VisionSource`）调用一次，无停止/重启接口；`snapshot()` 与 `setFeedback()` 支持跨线程短锁访问。

**错误 / 边界：** 使用下行目标时必须**同时**检查 `link.aim_fresh`、`link.aim.stamp.valid` 与 `link.aim.value.control_requested`（合法停止帧同样是新鲜帧）。

### 2. `VisionLink`：`init()` / `processRxBytes()` / `discardPartial()` / `setFeedback()` / `encodeFeedback()` / `snapshot()`

```cpp
VisionLink::VisionLink(VisionProtocol &protocol, const VisionLink::Config &config);
int VisionLink::init();
int VisionLink::processRxBytes(const std::uint8_t *bytes, std::size_t size, core::TimeUs rx_us);
void VisionLink::discardPartial();
int VisionLink::setFeedback(const Feedback &feedback);
int VisionLink::encodeFeedback(std::uint8_t *out, std::size_t capacity);
Snapshot VisionLink::snapshot() const;
```

脱离串口线程的纯协议会话层，负责时间戳校验、状态缓存与反馈有效性门控。

| `VisionLink::Config` 字段 | 默认值与含义 |
| --- | --- |
| `aim_timeout_us` | `100000 μs`（100 ms），下行瞄准指令新鲜度窗口 |
| `orientation_timeout_us` / `gyro_timeout_us` | `20000 μs` / `20000 μs`（20 ms），上行姿态与角速度新鲜度窗口 |
| `bullet_speed_timeout_us` / `bullet_count_timeout_us` | `1000000 μs` / `1000000 μs`（1 s），弹速与发弹计数窗口 |
| `max_feedback_skew_us` | `20000 μs`（20 ms），姿态与陀螺时间戳允许的最大差值 |

| `Feedback` 字段 | 含义与约束 |
| --- | --- |
| `mode` | `Mode::Idle` / `AutoAim` / `SmallBuff` / `BigBuff` |
| `reference` | `core::OrientationReference{frame_id, epoch}`，须与 `AbProtocol::Config::command_reference` 一致 |
| `orientation` / `gyro_rad_s` | Hamilton `wxyz` 四元数（B→W）与机体系角速度（rad/s），须保留原始 IMU 采集时间戳 |
| `bullet_speed_m_s` / `bullet_count` | 可选实测弹速（`≥ 0` m/s）与累计弹数，带各自原始时间戳 |

**返回 / 输出：** `processRxBytes()` 返回接受帧数或负 errno；`encodeFeedback()` 成功返回编码字节数（AB 为 `43`），否则返回负 errno。

**线程 / 时序：** `init()` / `processRxBytes()` / `discardPartial()` / `encodeFeedback()` 由唯一通信所有者串行调用；`setFeedback()` 与 `snapshot()` 支持跨线程调用。

**错误 / 边界：**
- `setFeedback()`：未初始化 `-EACCES`；未知模式、未来时间戳、非法四元数/参考、非有限值或负弹速返回 `-EINVAL`。
- `encodeFeedback()`：未初始化 `-EACCES`；空指针 `-EINVAL`；容量不足 `-EMSGSIZE`；必需字段过期或缺失 `-ENODATA`；参考不匹配或姿态/陀螺时间差超 `max_feedback_skew_us` 返回 `-ESTALE`；ZYX 欧拉角 pitch 接近 `±π/2`（`|cos(pitch)| < 0.01`）奇异返回 `-ERANGE`。
- `processRxBytes()`：接收时间早于已有指令返回 `-ESTALE`；`control_requested == false` 的停止帧立即清空历史目标。

### 3. `AbProtocol`：`validateConfig()` / `reset()` / `discardPartial()` / `consume()` / `encodeFeedback()` / `crc16()`

```cpp
explicit AbProtocol::AbProtocol(const AbProtocol::Config &config);
int AbProtocol::validateConfig() const override;
void AbProtocol::reset() override;
void AbProtocol::discardPartial() override;
int AbProtocol::consume(const std::uint8_t *bytes, std::size_t size, core::TimeUs rx_us, CommandSink &sink) override;
int AbProtocol::encodeFeedback(const Feedback &feedback, core::TimeUs now_us, std::uint8_t *out, std::size_t capacity) override;
ProtocolStatistics AbProtocol::statistics() const override;
static std::uint16_t AbProtocol::crc16(const std::uint8_t *bytes, std::size_t size);
```

实现 RM2026-AutoAim AB 线协议：`CommandSize = 29` 字节（`'A' 'B' mode(0停/1控/2控+发) + yaw(angle,rate,acc) + pitch(angle,rate,acc) + CRC16`），`FeedbackSize = 43` 字节（`'A' 'B' mode + q(w,x,y,z) + yaw + yaw_rate + pitch + pitch_rate + bullet_speed + bullet_count(u16) + CRC16`），全部小端序。内部按 ZYX 欧拉运动学将机体系 `gyro_rad_s` 换算为 `yaw_rate` / `pitch_rate`。

| `AbProtocol::Config` 字段 | 默认值与含义 |
| --- | --- |
| `command_reference` | 默认 `{1, 1}`（`frame_id` 与 `epoch` 均须非零）；云台实车绑定 `cal_.imu.head_reference` |
| `assembly_timeout_us` | 默认 `20000 μs`（20 ms），半帧超时重置 |
| `allow_unknown_ballistics` | 默认 `false`；设为 `true` 时允许在未接入弹速/弹数测量时将两字段按 `0` 编码（仍保持原 `stamp.valid == false`），但 `orientation` 与 `gyro_rad_s` 始终强制有效 |

**返回 / 输出：** `consume()` 返回本批成功入站帧数或 `-EINVAL`；`encodeFeedback()` 返回 `43` 或负 errno；`statistics()` 返回 `ProtocolStatistics{frames, crc_errors, invalid_frames, assembly_timeouts}`。

**线程 / 时序：** 单所有者有状态流式编解码器；`statistics()` 不得跨线程直接读取（应从 `VisionLink::snapshot().protocol` 观测）。

**错误 / 边界：** 未知 `mode > 2`、CRC 错误或非有限目标值均被丢弃并计数；AB 协议线上不含远端会话号或采样时间戳，本地 `stamp.sequence` 仅代表本机接收计数。

## 调用示例

### `sentry_gimbal` 风格：USB CDC ACM 双向链路 + 2 ms 头部 IMU 反馈

```cpp
#include <communication/vision/ab_protocol.hpp>
#include <communication/vision/vision_receiver.hpp>

using namespace skywalker;
namespace vision = skywalker::communication::vision;

static communication::AsyncUart::DmaBuffers vision_dma __nocache;
static vision::AbProtocol protocol({
    .command_reference = {2, 1},
    .allow_unknown_ballistics = true,
});
// vision-uart 指向 cdc_acm_uart0 时，AsyncUart 自动进入 IRQ FIFO 模式。
static vision::VisionReceiver receiver(
    DEVICE_DT_GET(DT_ALIAS(vision_uart)),
    vision_dma,
    protocol,
    {.feedback_period_us = 2000});

void publishHeadImuFeedback(const imu::Snapshot &head_imu, bool autonomous_allowed) {
    vision::Feedback fb{};
    fb.mode = autonomous_allowed ? vision::Mode::AutoAim : vision::Mode::Idle;
    fb.reference = head_imu.sample.reference;
    if (head_imu.state == imu::State::Running &&
        (head_imu.fresh_mask & (imu::Orientation | imu::Gyro)) == (imu::Orientation | imu::Gyro)) {
        fb.orientation = head_imu.sample.orientation;
        fb.gyro_rad_s = head_imu.sample.gyro_rad_s;
    }
    (void)receiver.setFeedback(fb);
}
```

## 调用顺序

1. 在 overlay 中将 `vision-uart` 绑定至 `&cdc_acm_uart0`（USB CDC ACM）或独占硬件 UART，并在 `prj.conf` 开启对应 USB / 视觉 Kconfig。
2. 静态构造 `__nocache DmaBuffers`、`AbProtocol`（统一 `command_reference`）与 `VisionReceiver`（需要上行回传时设 `feedback_period_us = 2000`）。
3. 由应用或 `CommandManager`（通过 `VisionSource`）调用一次 `receiver.start()`；`AsyncUart` 在 USB CDC ACM 上自动调用 `enterIrqMode()`。
4. 主循环按实际 IMU 采集结果调用 `setFeedback()`（严禁覆盖原始采集时间戳）；`VisionSource` 消费 `snapshot().link.aim` 送入命令仲裁。

## 配置与使用边界

| 配置项 | 作用与前提 |
| --- | --- |
| `CONFIG_SKYWALKER_VISION` / `VISION_AB` / `VISION_RECEIVER` | 分别启用链路会话、AB 编解码与后台接收线程（默认栈 `4096 B`、优先级 `6`） |
| USB CDC ACM（`sentry_gimbal`） | `CONFIG_USB_DEVICE_STACK_NEXT=y`、`CONFIG_CDC_ACM_SERIAL_INITIALIZE_AT_BOOT=y`、`CONFIG_CDC_ACM_SERIAL_PRODUCT_STRING="SkyWalker Vision"` |
| `feedback_period_us` | 默认 `0`（仅接收）；`sentry_gimbal` 设为 `2000 μs`（2 ms / 500 Hz） |
| `allow_unknown_ballistics` | 默认 `false`；仅在纯瞄准或未接入裁判弹速时显式设为 `true` |

- `aim_fresh == true` 不等于允许控轴，停止帧（`mode = 0`）同样新鲜，必须同时判断 `control_requested`。
- `fire_requested` 是电平状态而非单发脉冲，连续多次 `snapshot()` 会读到同一电平，发射执行器须另行做频率/单发门控。
- 机体系 `gyro.z` / `gyro.y` 在非零 roll/pitch 下不等于 ZYX 欧拉角速度，由 `AbProtocol::encodeFeedback()` 统一转换，上层直接传机体系陀螺值即可。
- 严禁伪造姿态时间戳或无测值时硬填假四元数；姿态过期时 `encodeFeedback()` 自动返回 `-ENODATA` 并递增 `tx_skipped`。

## 正文与源码

- [AB 协议字节布局与坐标约定](../modules/communication/vision.md) · [视觉台架样例](../../samples/communication/vision/README.md) · [视觉/IMU 场景测试](../../tests/vision_imu/README.md)
- [vision_receiver.hpp](../../include/communication/vision/vision_receiver.hpp) · [vision_link.hpp](../../include/communication/vision/vision_link.hpp) · [ab_protocol.hpp](../../include/communication/vision/ab_protocol.hpp) · [vision_protocol.hpp](../../include/communication/vision/vision_protocol.hpp) · [vision_types.hpp](../../include/communication/vision/vision_types.hpp)
- [vision_receiver.cpp](../../lib/communication/vision_receiver.cpp) · [vision_link.cpp](../../lib/communication/vision_link.cpp) · [vision_ab_protocol.cpp](../../lib/communication/vision_ab_protocol.cpp)

[全部接口参考](README.md) · [文档同步清单](../maintenance.md)
