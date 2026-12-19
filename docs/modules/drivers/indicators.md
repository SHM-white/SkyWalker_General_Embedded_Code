# 板载声光指示：StatusLed、StatusBuzzer 与 BoardIndicator

应用通过 `BoardIndicator::update()` 提交诊断状态，`StatusLed` 和 `StatusBuzzer` 各自在后台播放。声光状态只用于诊断，运动权限由控制逻辑决定。

播放器线程默认优先级为 12。步长用 ms、频率用 Hz、占空比用 %，RGB 每通道 8 位。`start()` 设置 450 ms 开机音保护窗口，期间仅 `EStop` 和 `InitFault` 可抢占，灯效照常更新。

**源码**　[StatusLed](../../../include/drivers/led/status_led.hpp) · [StatusBuzzer](../../../include/drivers/buzzer/status_buzzer.hpp) · [灯光映射](../../../include/robotics/vehicle/led_status.hpp) · [BoardIndicator](../../../include/robotics/vehicle/board_indicator.hpp)

## 声光状态映射与开机音抢占

```mermaid
flowchart TD
    Start["BoardIndicator.start(diagnostics)<br/>分别启动 LED 与蜂鸣器"] --> Init["记录可用设备的启动结果<br/>灯切 Initializing，蜂鸣器默认 Boot"]
    Init --> Deadline["boot_chime_until_ms = 当前 uptime + 450"]
    Deadline --> Tick["周期 update(reason, active, emergency_stop, execution_error)"]
    Tick --> Led["statusLedFor()<br/>每次直接提交灯效"]
    Tick --> Beep["statusBuzzerFor()<br/>急停优先，其次负执行错误，再查原因"]
    Beep --> Urgent{"EStop 或 InitFault？"}
    Urgent -->|"是"| Send["setSignal(signal)<br/>同一曲谱默认不重播"]
    Urgent -->|"否"| Due{"已到 450 ms 截止点？"}
    Due -->|"否"| Hold["保持现有请求<br/>下一次 update() 重新判断"]
    Due -->|"是"| Send
    Send --> Mute{"muted？"}
    Mute -->|"是"| Silent["PWM 静音，保留最新曲谱"]
    Mute -->|"否"| Play["工作线程按版本播放 PWM"]
    Led --> Pixel["工作线程更新 WS2812"]
```

`start()` 对可用设备调用 `diagnostics.event()` 记录各自启动结果。Boot 曲谱合计 300 ms，450 ms 是从设置截止点起算的保护窗口。被窗口拦下的普通提示音不会排队，到期后需要下一次 `update()` 才会提交当时的状态。

### 诊断原因与声光输出

先判断显式传入的 `emergency_stop`，再判断 `execution_error < 0`，最后按 `DiagnosticReason` 选择声光状态。

| 条件或 `DiagnosticReason` | `LedStatus` 与灯效 | `BuzzerSignal` 与声音 |
| --- | --- | --- |
| `emergency_stop=true` | `EStop` 红常亮 | `EStop` 4000 Hz 双响，1.2 s 循环 |
| `execution_error < 0`、`InitFailed`、`Configuration` | `Fault` 红灯亮灭各 150 ms | `InitFault` 3800 / 2200 Hz 交替循环 |
| `TransportError` | `Initializing` 蓝短闪 | `InitFault`，可抢占开机音 |
| `RemoteStale`、`PeerStale` | `LinkLost` 琥珀双闪（亮 120 ms、灭 120 ms、亮 120 ms、灭 640 ms） | `LinkLost` 3200 Hz 双响，3 s 循环 |
| `FeedbackStale`、`ImuStale` | `Recovering` 蓝灯亮灭各 350 ms | `SensorFault` 2800 Hz 三响，3 s 循环 |
| `CycleInvalid` | `Initializing` 蓝短闪 | `SensorFault` |
| `CommandStale` | `Recovering` 蓝闪 | `Silent` |
| `Ready` 且 `active=true` | `Running` 青灯亮 100 ms、灭 900 ms | `Running` 静音 |
| `Ready` 且 `active=false` | `Ready` 绿常亮 | `Ready` 3500 → 4000 Hz，单次 |
| `Disarmed`、`Permission` | `Disarmed` 琥珀常亮 | `Disarmed` 2400 Hz 短响一次 |
| `Boot` | `Boot` 紫色三闪 | `Boot` 2700 → 3300 → 4000 Hz |
| `Aligning` 或默认分支 | `Initializing` 蓝灯亮 150 ms、灭 850 ms | `Silent` |

## 板级接口与空实现

| 设备 | [MC02 设备树](../../../boards/damiao/dm_mc02/dm_mc02.dts) | [Type-C 设备树](../../../boards/rm_typec/rm_typec.dts) |
| --- | --- | --- |
| `led-strip` | SPI6 驱动 WS2812，MOSI 为 PA7，播放器更新第一个像素 | 板上 RGB 使用 PWM，缺少 `led-strip` 时本播放器为空实现 |
| `buzzer0` | PWM 蜂鸣器，TIM12_CH2 / PB15。240 MHz 经 240 分频得 1 MHz 计数时钟，谐振频率 4 kHz，默认周期 250 µs | TIM4_CH3 / PD14，默认周期 1 ms，发声时按音符改周期 |

- [LED 开关](../../../drivers/led/Kconfig) `CONFIG_SKYWALKER_STATUS_LED` 依赖 C++、多线程和 `CONFIG_LED_STRIP`，还要求 `led-strip` 别名指向启用节点。默认栈 `CONFIG_SKYWALKER_STATUS_LED_STACK_SIZE=2048` 字节。
- [蜂鸣器开关](../../../drivers/buzzer/Kconfig) `CONFIG_SKYWALKER_STATUS_BUZZER` 依赖 C++、多线程。实际 PWM 路径还要求 `IS_ENABLED(CONFIG_PWM)` 且 `buzzer0` 可用。默认栈 `CONFIG_SKYWALKER_STATUS_BUZZER_STACK_SIZE=1024` 字节。
- 编译条件不满足时（例如缺少该别名的 `native_sim` 或 `!IS_ENABLED(CONFIG_PWM)` 的蜂鸣器），对应类的 `available=false`。空实现不启动线程，返回 `int` 的接口均为 0，`setMuted()` 无动作、`isMuted()` 为 false。实驱动已编入但设备未就绪时，`start()` 返回 `-ENODEV`。

## StatusLed 的颜色与时间表

[LedPattern](../../../include/drivers/led/led_pattern.hpp) 借用 `LedStep{color, duration_ms}` 数组。[预设灯效](../../../include/drivers/led/led_patterns.hpp)通过 `patterns::forStatus` 选择。[播放器](../../../drivers/led/status_led.cpp)启动后默认请求 `Boot`，`BoardIndicator` 随即请求 `Initializing`，因此启动时可能看不到完整紫色三闪。

| 调用 | 行为 |
| --- | --- |
| `setStatus(status)` / `play(pattern, restart)` | 同一对象重复请求保持进度。显式 `restart=true` 从首步开始 |
| `setColor({r,g,b})` / `off()` | 切换为常色 / 黑色，实际 SPI 写入在工作线程完成 |
| `LedStatus::HardwareTest` | 红、绿、蓝、白、灭，各步定义 300 ms。单次灯效保持最后一种颜色直到下个请求 |

## StatusBuzzer 的曲谱、唤醒与静音

[TonePattern](../../../include/drivers/buzzer/buzzer_pattern.hpp) 借用一组 `ToneStep{frequency_hz, duration_ms, duty_percent}`，默认占空比 25%。[预设曲谱](../../../include/drivers/buzzer/buzzer_patterns.hpp)由 `patterns::forSignal` 选择。`HardwareTest` 依次播放 2000、2800、3500、4000 Hz，各 200 ms。

1. [播放器](../../../drivers/buzzer/status_buzzer.cpp)启动先同步写零占空比，成功后初始化信号量并建线程。频率或占空比为 0 表示休止，其他音符限制在 200–12000 Hz 和 1–50%。单次曲谱末尾会主动停 PWM。
2. `setSignal()`、`play()` 改变曲谱或要求重播时，在锁内递增请求 `version`，再唤醒线程。`waitStepOrChange()` 以绝对截止时间等待。旧信号量唤醒若版本未变，继续等待剩余时间，避免提前截断音符。
3. `setMuted(true)` 也会在静音状态改变时推进版本。线程写静音，仍可接收新曲谱。`setMuted(false)` 从最新曲谱第一步播放，包括静音期间提交的告警。`silence()` 则把当前曲谱替换为 `Silent`。

## 应用接入与排障

```cpp
#include <robotics/vehicle/board_indicator.hpp>
using namespace skywalker::robotics::vehicle;

static BoardIndicator panel;

void startPanel(Diagnostics &diag) {
    panel.start(diag);
}

void report(DiagnosticReason reason, bool active, bool estop, int error) {
    panel.update(reason, active, estop, error);
}
```

实例、曲谱和步骤数组均使用静态生命周期。实驱动重复启动返回 `-EALREADY`，启动前播放返回 `-EAGAIN`，空曲谱或零时长步骤返回 `-EINVAL`。用 `panel.setBuzzerMuted(true)` 统一静音，排障时读 `panel.isBuzzerMuted()`、`panel.led().lastError()` 和 `panel.buzzer().lastError()`。直接调用播放器会绕过车辆层的窗口判断。

## 相关文档

[声光诊断速查表](../../guides/debugging.md) · [独立蜂鸣器样例](../../../samples/status_buzzer/README.md) · [独立 LED 样例](../../../samples/status_led/)
