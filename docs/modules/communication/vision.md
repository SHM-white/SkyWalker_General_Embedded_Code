# 视觉链路与 AB 协议

> **定位**：实现自瞄上位机与云台 MCU 之间的双向二进制链路（29B 下行目标 + 43B 上行姿态/弹道反馈）；纯通信值类型模块，不持有 IMU、不包含机器人命令，也不直接驱动电机或发射。  
> **权威源码**：[AbProtocol](../../../include/communication/vision/ab_protocol.hpp) · [VisionLink](../../../include/communication/vision/vision_link.hpp) · [VisionReceiver](../../../include/communication/vision/vision_receiver.hpp) · [VisionTypes](../../../include/communication/vision/vision_types.hpp) · [AB 编解码实现](../../../lib/communication/vision_ab_protocol.cpp) · [云台自瞄接入](../../../applications/sentry_gimbal/src/gimbal_app.cpp)  
> **线程 / 周期 / 协议速率**：`VisionReceiver` 后台线程（栈 4096B、优先级 6，1 ms 周期）；实车 `sentry_gimbal` 走 **USB CDC ACM（PA11/PA12）** + `AsyncUart` 自动 IRQ 模式（零 UART DMA 占用），上行姿态反馈周期 **2 ms（500 Hz）**；独立串口样例默认 115200 8N1。  
> **核心不变量**：`mode = 0` 是合法停止帧，会覆盖旧活跃目标且 `aim_fresh` 可能为 `true`，消费者必须同时检查 `aim_fresh && control_requested`；AB 线协议不携带坐标参考元数据，上行 `Feedback.reference` 必须与本地约定 `command_reference` 一致否则返回 `-ESTALE`。

## 1. 双向帧结构与云台自瞄外推链路

在正式云台 `sentry_gimbal` 中，视觉端口通过设备树别名 `vision-uart = &cdc_acm_uart0` 绑定到板载全速 USB CDC ACM（`CONFIG_USB_DEVICE_STACK_NEXT=y`，产品名 `"SkyWalker Vision"`）。因 USB CDC ACM 仅支持中断 API，`AsyncUart` 初始化时自动切入 `enterIrqMode()`，完全不占用 STM32H7 紧缺的 UART DMA 通道。

```mermaid
flowchart LR
    subgraph Down["下行：视觉目标 -> 云台自瞄执行 (29B VisionToGimbal)"]
        PC1["上位机自瞄节点<br/>29B: 'A' 'B' + mode(0/1/2) +<br/>yaw/pitch (pos, vel, acc) + CRC16"] -->|"USB CDC ACM<br/>(AsyncUart IRQ)"| ABDec["AbProtocol::consume()<br/>CRC16(0xFFFF/0x8408)<br/>半包超时 20 ms"]
        ABDec --> VLink["VisionLink<br/>aim_timeout = 100 ms<br/>本地接收戳 + 序号"]
        VLink --> VSrc["VisionSource -> CommandManager<br/>-> CommandArbiter 仲裁<br/>(校验新鲜度/参考/限幅)"]
        VSrc --> Extrap["GimbalApp 延迟外推<br/>t = min(local_age + capture_latency, 50 ms)<br/>q(t) = q0 + v0*t + 0.5*a0*t^2<br/>v(t) = v0 + a0*t"]
        Extrap --> Alloc["DualYawMotionAllocator<br/>拆分小 Yaw 行程包络与大 Yaw 意图"]
        Extrap --> HeadCtrl["HeadImuVisionController<br/>头部世界姿态外环 + 软限位制动"]
        Alloc --> HeadCtrl
        HeadCtrl --> PosExt["PositionMotor::updateExternalVelocity()<br/>头部陀螺速度内环 (CAN1 / CAN2)"]
    end

    subgraph Up["上行：头部姿态 -> 上位机反馈 (43B GimbalToVision · 2 ms)"]
        HIMU["CAN3 外置头部 IMU<br/>Hamilton 四元数 wxyz (B->W)<br/>+ 机体角速度 gyro_rad_s"] --> SetFB["GimbalApp::stepVisionFeedbackAndFeeder()<br/>VisionLink::setFeedback()<br/>保留原始采集戳"]
        SetFB --> CheckFB["VisionLink::encodeFeedback()<br/>校验姿态/陀螺 20 ms 有效<br/>& max_feedback_skew <= 20 ms"]
        CheckFB --> ABEnc["AbProtocol::encodeFeedback()<br/>q -> ZYX Euler (yaw/pitch)<br/>body gyro -> Euler 角速度<br/>|cos(pitch)| < 0.01 返回 -ERANGE"]
        ABEnc -->|"43B 帧 (2 ms / 500 Hz)<br/>USB CDC ACM IRQ TX"| PC2["上位机读取线程<br/>姿态同步与弹道解算"]
    end
```

- **外推时间界限**：AB 协议帧本身不含上位机采样时间戳，`VisionLink` 使用本地接收块毫秒时间戳换算微秒。`GimbalApp::resolveGimbalCommand()` 按 `age_s = min(local_age_s + cal_.gimbal.vision_capture_latency_s, 0.05f)` 对 Yaw/Pitch 执行二阶外推（上限 50 ms），并将限幅后的加速度前馈送入 `HeadImuVisionController`（触发小 Yaw 行程保护时清零 Yaw 加速度前馈）。
- **独立串口样例差异**：[视觉通信样例](../../../samples/communication/vision/README.md)使用硬件 UART（115200 8N1）验证收发与回显，不代表正式应用的 USB CDC ACM 设备映射或发射许可。

## 2. AB 线协议字节规范

通用约定：小端整数与 IEEE 754 `float32`；CRC16 初值 `0xFFFF`，右移反射多项式 `0x8408`，无最终异或，覆盖从 `'A'` (`0x41`) 开始至 CRC 前全部字节，CRC 低字节在前。该算法与 DM-IMU 的左移算法不同，且视觉模块不链接裁判 CRC 实现。

### 2.1 下行 `VisionToGimbal`（固定 29 字节）

| 偏移 | 类型 | 字段与含义 |
| --- | --- | --- |
| `0..1` | `byte[2]` | `0x41 0x42`（ASCII `'A'` `'B'`） |
| `2` | `uint8` | `0` 不控制（停止）；`1` 控制但不请求开火；`2` 控制并请求开火；其他值拒绝 |
| `3 / 7 / 11` | `float32 × 3` | `yaw` (rad)、`yaw_vel` (rad/s)、`yaw_acc` (rad/s²) |
| `15 / 19 / 23` | `float32 × 3` | `pitch` (rad)、`pitch_vel` (rad/s)、`pitch_acc` (rad/s²) |
| `27..28` | `uint16` | 前 27 字节 CRC16（小端） |

角度按 ZYX Euler 绝对角约定解释；`mode != 0` 时任意非有限值立即拒绝并计入 `rejected_commands`。示例（`mode=2`, `yaw=0.25`, `yaw_vel=0.5`, `yaw_acc=1`, `pitch=-0.2`, `pitch_vel=-0.3`, `pitch_acc=0.25`）：

```text
41 42 02 00 00 80 3E 00 00 00 3F 00 00 80 3F CD CC 4C BE 9A 99 99 BE 00 00 80 3E 39 77
```

### 2.2 上行 `GimbalToVision`（固定 43 字节）

| 偏移 | 类型 | 字段与含义 |
| --- | --- | --- |
| `0..1` | `byte[2]` | `0x41 0x42`（ASCII `'A'` `'B'`） |
| `2` | `uint8` | 模式：`0` Idle、`1` AutoAim、`2` SmallBuff、`3` BigBuff |
| `3 / 7 / 11 / 15` | `float32 × 4` | Hamilton 四元数 `w, x, y, z`（表示机体到世界 `B -> W`） |
| `19 / 23` | `float32 × 2` | `yaw` (rad)、`yaw_vel` (rad/s，ZYX Euler 导数) |
| `27 / 31` | `float32 × 2` | `pitch` (rad)、`pitch_vel` (rad/s，ZYX Euler 导数) |
| `35..38` | `float32` | `bullet_speed` (m/s，非负有限值) |
| `39..40` | `uint16` | `bullet_count`（累计发弹数低 16 位） |
| `41..42` | `uint16` | 前 41 字节 CRC16（小端） |

`AbProtocol::encodeFeedback()` 由规范化四元数推导 `yaw` / `pitch`，并将机体系角速度 `gyro_rad_s` 严格转换为 ZYX Euler 角速度：

$$\dot{\psi} = \frac{\sin\phi \cdot \omega_y + \cos\phi \cdot \omega_z}{\cos\theta}, \qquad \dot{\theta} = \cos\phi \cdot \omega_y - \sin\phi \cdot \omega_z$$

绝不把机体系 `gyro.z / gyro.y` 直接当作任意姿态下的欧拉角速度；当 $|\cos\theta| < 0.01$（接近 $\pm \pi/2$ 奇异点）时返回 `-ERANGE`。

## 3. 参考会话边界、有效性校验与反馈发送

AB 线协议不含 `valid` 位、`frame_id`、`epoch` 或远端采样序号，所有安全边界由 `AbProtocol` 与 `VisionLink` 显式保护：

| 机制 / 参数 | 默认值与行为 |
| --- | --- |
| `AbProtocol::Config::command_reference` | `{1, 1}`（实车使用 `cal_.imu.head_reference = {3, 1}`）；双方离线约定的参考系，上行 `Feedback.reference` 不匹配时返回 `-ESTALE` |
| `AbProtocol::Config::assembly_timeout_us` | `20000`（20 ms）；零长度喂入推进半包超时并递增 `assembly_timeouts` |
| `AbProtocol::Config::allow_unknown_ballistics` | 默认 `false`（缺少有效弹速/弹数时返回 `-ENODATA` 不填造）；正式云台瞄准阶段显式置 `true`，允许弹速/弹数以 `0` 编码，但姿态与陀螺始终强制有效 |
| `VisionLink::Config` 有效期 | `aim_timeout_us = 100000` (100 ms)、`orientation_timeout_us = 20000`、`gyro_timeout_us = 20000`、`bullet_speed/count_timeout_us = 1000000`、`max_feedback_skew_us = 20000`（姿态与陀螺时间差超限返回 `-ESTALE`） |
| `VisionReceiver::Config::feedback_period_us` | 默认 `0`（仅接收）；正式云台设为 `2000`（500 Hz）。发送忙或数据未就绪时跳过并计入 `tx_skipped`，无历史反馈队列 |
| 停止语义与电平开火 | `mode = 0` 会将 `AimCommand` 清零覆盖旧目标；`fire_requested` 为电平请求而非离散单发事件，云台侧由 `ShooterExecutor::Config::feed_hold_ms`（120 ms）桥接稀疏开火请求 |

## 4. 最小 C++20 接入示例与 Kconfig

```cpp
#include <communication/vision/ab_protocol.hpp>
#include <communication/vision/vision_receiver.hpp>
namespace vision = skywalker::communication::vision;

static skywalker::communication::AsyncUart::DmaBuffers vision_dma __nocache;
static vision::AbProtocol protocol({
    .command_reference = {3, 1},
    .allow_unknown_ballistics = true,
});
static vision::VisionReceiver receiver(
    DEVICE_DT_GET(DT_ALIAS(vision_uart)), vision_dma, protocol,
    {.feedback_period_us = 2000});

int startVision() {
    return receiver.start(); // 返回 0 表示后台线程已创建，不代表串口就绪
}

void consumeVision() {
    const auto snap = receiver.snapshot(); // 读时按当前时钟复核 aim_fresh
    if (snap.link.aim_fresh && snap.link.aim.value.control_requested) {
        const auto &aim = snap.link.aim.value;
        // 携带原始 snap.link.aim.stamp 交由上层仲裁与外推
        (void)aim;
    }
}
```

- **对象生命周期**：`vision_dma`、`protocol` 与 `receiver` 必须静态存活至重启；`start()` 仅允许调用一次，不支持停止或销毁重建。
- **独立使用 `VisionLink`**：需要自建传输线程或做离线协议测试时，可直接调用 `init()` / `processRxBytes()` / `discardPartial()` / `encodeFeedback()`（单一所有者），其他线程通过 `setFeedback()` / `snapshot()` 交换值副本。
- **Kconfig 开关**：`CONFIG_SKYWALKER_VISION=y`、`CONFIG_SKYWALKER_VISION_AB=y`、`CONFIG_SKYWALKER_VISION_RECEIVER=y`（关闭 `REFEREE` / `REMOTE_DR16` / `INTERBOARD` 仍可独立构建）；USB CDC ACM 链路需同步启用 `CONFIG_USB_DEVICE_STACK_NEXT=y` 与 `CONFIG_CDC_ACM_SERIAL_INITIALIZE_AT_BOOT=y`。

[通信层总览](communication.md) · [视觉 API](../../api/vision.md) · [视觉样例](../../../samples/communication/vision/README.md) · [视觉 IMU 回归测试](../../../tests/vision_imu/README.md) · [封装模块调用示例](../call-examples.md)
