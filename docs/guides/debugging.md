# 11 调试与观测

## 板载声光初步诊断（WS2812 状态灯 + 无源蜂鸣器）

先看灯色和节拍，再听一组提示音，最后用串口确认具体原因。两板的 [BoardIndicator](../../include/robotics/vehicle/board_indicator.hpp) 共用[灯态映射](../../include/robotics/vehicle/led_status.hpp)、[灯光时序](../../include/drivers/led/led_patterns.hpp)和[蜂鸣时序](../../include/drivers/buzzer/buzzer_patterns.hpp)。声光只反映诊断状态，不能据此判断电机是否已断电。

**上电前 450 ms** 内，`start()` 把灯设为 `Initializing`，蜂鸣器默认播放一次 Boot。此时 LED 仍随每次更新变化，只有 `EStop` 和 `InitFault` 可以立即打断开机音。窗口结束后按当前信号播放。相同请求默认不重启曲谱，正常 `Running` 静音。

表中时间均为 ms。灯光“亮/灭”按所列时长循环，单色常亮保持该颜色。蜂鸣“频率 × 时长”使用 Hz × ms，“停”为静音。先匹配前两行覆盖条件，再查 `DiagnosticReason`。

| 条件或原因 | LedStatus 与灯光 | BuzzerSignal 与节拍 | 第一项检查 |
| --- | --- | --- | --- |
| `emergency_stop=true` | `EStop` 红常亮 | `EStop` 循环，4000×120、停80、4000×120、停880 | 保持停机，检查急停输入和动力支路 |
| `execution_error < 0` | `Fault` 红 150/150 | `InitFault` 循环，3800×160、2200×160、停120、3800×160、2200×160、停1440 | 读执行错误码，查电机供电和对应 CAN |
| `InitFailed` | `Fault` 红 150/150 | `InitFault` 同上，双组高低音循环 | 查首个失败的初始化事件、`power1` 和总线接线 |
| `Configuration` | `Fault` 红 150/150 | `InitFault` 同上，双组高低音循环 | 核对车型、IMU 安装与接线确认值 |
| `TransportError` | `Initializing` 蓝 150/850 | `InitFault` 同上，双组高低音循环 | 核对串口分配、TX/RX、共地和波特率 |
| `RemoteStale` | `LinkLost` 琥珀亮120、灭120、亮120、灭640 | `LinkLost` 循环，3200×90、停90、3200×90、停2730 | 查 DR16 供电、配对及 UART5 RX |
| `PeerStale` | `LinkLost` 同上，琥珀双闪 | `LinkLost` 同上，每 3 s 两短鸣 | 查对板供电、板间交叉接线及 1 Mbps，云台还需查大 Yaw 反馈 |
| `FeedbackStale` | `Recovering` 蓝 350/350 | `SensorFault` 循环，2800×80、停80、2800×80、停80、2800×80、停2600 | 查电机供电、CAN ID 和反馈年龄，底盘同时查航向保持 |
| `ImuStale` | `Recovering` 蓝 350/350 | `SensorFault` 同上，每 3 s 三短鸣 | 查 BMI088 的 SPI2 或头部 IMU 的 CAN3、参考代次和时间戳 |
| `CycleInvalid` | `Initializing` 蓝 150/850 | `SensorFault` 同上，每 3 s 三短鸣 | 查调试器是否暂停、控制周期与超时记录 |
| `CommandStale` | `Recovering` 蓝 350/350 | `Silent` 静音 | 查输入源是否持续发送、会话和命令年龄 |
| `Disarmed` | `Disarmed` 琥珀常亮 | `Disarmed` 单次，2400×60、停10 | 查拨杆、归中状态及解锁条件 |
| `Permission` | `Disarmed` 琥珀常亮 | `Disarmed` 同上，单次 | 查权限来源接线与最近有效许可 |
| `Ready` 且未活动 | `Ready` 绿常亮 | `Ready` 单次，3500×70、停50、4000×100、停10 | 核对设备反馈和运行请求 |
| `Ready` 且活动 | `Running` 青 100/900 | `Running` 静音 | 对照各轴 Active 和电机在线位 |
| `Boot` | `Boot` 紫 100/100，共三闪，单次 | `Boot` 单次，2700×70、停30、3300×70、停30、4000×90、停10 | 反复出现时查供电与复位 |
| 其余未匹配原因 | `Initializing` 蓝 150/850 | `Silent` 静音 | 查启动事件及当前固件角色 |

表中包含通用映射。两个正式应用当前传给 `update()` 的急停参数均为 false，普通撤权不会点亮急停红灯。两板实际产生哪些原因及判断顺序见[主循环流程](../applications/main-loop-flow.md)。例如底盘四轮和大 Yaw 只要有一路活动就可能报 Running。

### 单独检查蜂鸣器

- MC02 板载 MLT-5020 由 `buzzer0`（TIM12_CH2 / PB15）驱动，计数时钟 1 MHz，谐振频率 4 kHz。可先用 [samples/status_buzzer](../../samples/status_buzzer/README.md) 独立检查，构建命令见[样例索引](../getting-started/samples.md)。`HardwareTest` 曲谱依次播放 2000、2800、3500、4000 Hz，各 200 ms，单次。
- `BoardIndicator::setBuzzerMuted(true)` 只静音，灯态照常更新。传 false 解除静音时从最新请求的第一步开始播放。可用 `isBuzzerMuted()` 查询。
- 始终无声时，先排除正常静音，再查 `CONFIG_SKYWALKER_STATUS_BUZZER`、`CONFIG_PWM` 和 `buzzer0` 节点状态。[StatusBuzzer](../../include/drivers/buzzer/status_buzzer.hpp) 不可用时使用空实现，不能仅凭 `start()` 返回 0 判断硬件可用。

## 0. 当前实车通过 DAPLink 观察

两板共享 [installed 配置](../../config/vehicle/installed/README.md)。[common.overlay](../../config/vehicle/installed/common.overlay) 将 `diagnostic-uart` 绑定到 UART7，按 [diagnostics_config.hpp](../../include/robotics/vehicle/diagnostics_config.hpp) 的诊断速率使用 **921600 8N1**。候选接线为 PE8 TX 接 DAPLink RX 并共地，实际接头仍需确认。板间云台 USART10 ↔ 底盘 USART1 使用 1 Mbps。

`gimbal.conf` 和 `chassis.conf` 均启用 `CONFIG_SKYWALKER_VEHICLE_DIAGNOSTICS=y` 和 `CONFIG_SKYWALKER_SIRIN_LINK=y`。先核对固件输出模式，同一时刻只让一个工具占用诊断串口。

| 输出模式 | 主机与观察内容 |
| --- | --- |
| Log | 串口终端查看车型与版本、启动事件、低频状态和原因变化。 |
| VOFA | 选择 JustFloat。正式云台为 [schema 113，32 通道](../dev/云台双轴响应VOFA通道说明.md)，底盘为 [schema 109，49 通道](../../applications/sentry_chassis/README.md)。多数独立上车工程使用 19 通道布局 1。 |
| SirinLink V2 | 使用匹配 V2 的上位机和对应板角色的通道目录。不要按文本或 JustFloat 解码。 |

按原工程配置选择输出并重新构建、烧录。无效反馈可为 NaN，未知年龄为 -1。停流时检查主机采集时间，不能继续使用最后一个样本。

共享系统配置从初始化阶段关闭 console/shell/banner 和默认 UART 日志后台，由专用诊断后台决定文本是否入队。实车诊断使用 16 包队列与独立发送 worker；满队列丢观测并统计，控制线程不等待串口。不要在同口再调用 `vofa_init()`、启动 AsyncUart 或直接打印文本。下面的 `lib/vofa` 和 USB 示例仍适用于其他独占观测口的通用台架。

先选无电机的 `gimbal_io`/`chassis_io`，并确认诊断已启用，再观察 RC、CAN IMU 和板间链路，随后进入单轴动作。当前编译通过记录不代表任何机构已经完成现场验证。

## 1. VOFA+ JustFloat

`lib/vofa` 的发送帧是：

```text
[little-endian float0] ... [little-endian floatN-1] [00 00 80 7F]
```

末尾 `0x7F800000` 是同步标记。USART 和 USB CDC ACM 共用 IRQ/FIFO 收发接口：`vofa_send()` 将完整帧复制进实例自己的队列并立即返回，驱动回调负责分段发送。USART 的 VOFA 路径不再使用 UART Async/DMA API。启用：

```conf
CONFIG_SKYWALKER_LIB_VOFA=y
```

库自动选择 `CONFIG_UART_INTERRUPT_DRIVEN=y`。其他设备如果需要异步 UART，仍可启用 `CONFIG_UART_ASYNC_API`，但不能对 VOFA 所占用的同一设备再注册 Async 回调。

### 初始化时切换设备

```c
static Vofa vofa;

/* 二选一；同一个实例只初始化一次。 */
int err = vofa_init(&vofa, DEVICE_DT_GET(DT_NODELABEL(usart1)));
/* int err = vofa_init(&vofa, DEVICE_DT_GET(DT_NODELABEL(cdc_acm_uart0))); */
if (err != 0) {
    /* 报告初始化错误，不能继续使用这个 VOFA 实例。 */
    return err;
}

const float channels[] = {1.0f, 2.0f};
err = vofa_send(&vofa, channels, 2);
```

两个设备使用完全相同的发送调用。也可像 `samples/hello` 一样使用 `DT_ALIAS(telemetry_uart)`，通过设备树选择目标。

- 每帧 1–19 个 float，每个实例可排队 4 帧；驱动还有自己的发送缓冲。
- 返回 0 表示已复制完整帧，可以立即复用输入数组；不表示主机已收到。
- 队列满返回 `-ENOBUFS`，拒绝整帧；输入无效返回 `-EINVAL`，实例未成功初始化返回 `-ENODEV`。
- FIFO 驱动返回负错误时停止该实例 TX，后续发送返回该错误；需要排查配置并重新启动，不支持原地重初始化。
- `vofa_send()` 可从多个线程或普通 ISR 调用，不等待主机打开端口。未连接时缓冲可能保留旧帧，缓冲满后新帧被拒绝；断线不保证数据交付。
- `Vofa` 实例必须保持地址不变且一直有效，不能复制、热切换设备，或让局部变量在回调仍有效时退出作用域。
- 初始化/接收配置应在启动线程中完成，并检查返回值。原有忽略返回值的发送语句仍可编译，但无法统计丢帧或报告错误。

### DM MC02 的 USB VOFA 示例

MC02 的 USB D−/D+ 为 PA11/PA12。板级设备树已启用 `usbotg_hs`，继承 HSI48 和片内 FS PHY，使用全速模式；USB 栈按应用配置启用。

从仓库根目录运行（已激活工作区 Zephyr 环境）：

```bash
# hello 默认通过 USB CDC ACM 输出 VOFA，无需额外配置参数。
# 首次迁移用 -p always 清理旧 overlay / EXTRA_CONF_FILE 缓存。
west build -p always -b dm_mc02/stm32h723xx \
  -d samples/hello/build/dm_mc02/stm32h723xx samples/hello

west flash -d samples/hello/build/dm_mc02/stm32h723xx
```

USB 配置已并入默认 `prj.conf`，设备选择在自动加载的 `app.overlay` 中；原来的 `usb-vofa.conf` / `usb-vofa.overlay` 已移除。若 IDE 曾显式添加这两个文件，需要移除对应参数。`prj.conf` 使用新 USB Device 栈的单 CDC ACM 启动辅助代码，不需要手动调用 `usb_enable()` 或 `usbd_enable()`。MC02 的 Console/Shell 继续指向 USART10，不要叠加 `cdc-acm-console` snippet。

要将 hello 的 VOFA 切回 USART1，只需把 `app.overlay` 中 `telemetry-uart` 的目标改为 `&usart1`，`main.c` 无需修改；保留 USB 配置时设备仍会枚举，但 VOFA 数据会发往 USART1。

电脑端在 VOFA+ 选择新出现的 COMx 或 `/dev/ttyACM*`、JustFloat 协议，hello 每隔约 10 ms 发送一个正弦波通道，周期 1 秒、幅值 1，数值范围为 −1 到 +1。可在 `samples/hello/src/main.c` 调整 `VOFA_SEND_PERIOD_MS`、`SINE_PERIOD_MS` 和 `SINE_AMPLITUDE`。USB 的串口波特率设置不改变 USB 总线速率。无需等待 DTR 才启动业务。

移植到其他应用时添加同样的 CDC ACM 节点和 USB 配置，再将初始化设备或 `telemetry-uart` 指向它；仅换设备指针不能代替 USB 栈初始化。USB VOFA 实例需独占，不能混入 Console/Shell 文字，也不能同时注册其他串口接收回调。

样例通道通常包括 target、measurement、error、reference、effort、温度和状态。使用 VOFA 看连续曲线，日志只打印状态切换和错误。

### 接收命令

初始化成功后调用一次 `vofa_set_handler(&vofa, buffer, sizeof(buffer), handler)`，它会自动启用接收。buffer 至少 2 字节，包含字符串结束符空间，且生命周期必须覆盖设备使用期间。

库按字节流拼接 `key=value\n`，支持命令跨多个 USART/USB 回调及 CRLF；超长或含 NUL 的行丢弃到下一次换行。数值保留原有十进制解析规则，不支持科学计数法。handler 的 key 指针仅在回调期间有效。

handler 在设备回调中运行：USART 可能在 ISR，当前 CDC ACM 在工作队列中。回调只更新参数快照或非阻塞投递消息，不要睡眠或直接运行闭环。RX 配置不支持并发设置或运行时替换。

从旧版迁移：移除手动注册 `vofa_uart_cb` 和调用 `uart_rx_enable()` 的代码；旧 Async 回调已移除，收发均由库管理。

## 2. 日志与构建信息

```conf
CONFIG_LOG=y
CONFIG_LOG_DEFAULT_LEVEL=3
CONFIG_ASSERT=y
CONFIG_MAIN_STACK_SIZE=8192
```

每次构建后先看：

- `build/<name>/zephyr/.config`：最终 Kconfig。
- `build/<name>/zephyr/zephyr.dts`：合并后的设备树。
- `build/<name>/zephyr/runners.yaml`：默认 runner 和 probe 参数。
- `build/<name>/zephyr/zephyr.map`：链接、Flash 和 RAM 占用。

不要只看 `prj.conf`；board defconfig、Kconfig select 和 overlay 可能改变最终结果。

## 3. 异步 UART 调试

`AsyncUart` 的 callback 只把 RX 数据切成固定 chunk 放入队列。业务线程必须循环：

```cpp
uart.service(now);
while (uart.read(chunk) == 0)
    parser.process(chunk.bytes, chunk.size, chunk.timestamp_ms);
```

`read()` 返回 `-EOVERFLOW` 时，表示 RX buffer/队列发生丢失或代际变化；必须调用 parser 的 `discardPartial()`，然后等待新帧。继续拼接旧半帧会污染协议状态。

## 4. 电机实时调试

软件闭环使用真实 dt。断点暂停会导致：

- 反馈 timestamp 超时。
- PID dt 超过 `dt_max_s`。
- command cache 超时。
- 当前轴计算输出暂不可用，Motor/CAN 独立恢复；输入停更仍按输入有效期撤销。

首次调试建议用日志/VOFA 而不是断点；要停机检查时先通过键盘/遥控发送 disable，或者直接切断动力电源。MC02 的部分样例打开 `CONFIG_STM32_ENABLE_DEBUG_SLEEP_STOP=y` 只是帮助睡眠时保持调试连接，不会修复控制时序。

## 5. 观测点

| 现象 | 优先观测 |
|---|---|
| 电机无动作 | `device state`、BusState、反馈 timestamp、enabled_requested、update/commit 返回值 |
| 位置方向错误 | raw encoder、`absolute_position_rad`、减速比、motor direction |
| 控制发抖 | dt、filtered velocity、PID error、effort、限幅状态 |
| 反复恢复 | `MotorSnapshot.last_fault/retry_count`、`BusStatus.last_recovery`、CAN state |
| 双主控不在线 | AsyncUart dropped chunks、parser CRC/sequence、peer boot_id、原始 source age/sequence、状态生产年龄 |
| 安全一直 Disable | active reason、权限 timestamp、远端 heartbeat/feedback age |

最新 M2006 台架通道、诊断触发与旧日志标签的区别见 [M2006 速度样例](../../samples/motor/m2006_speed_control/README.md)。单舵轮的 16 通道与两轴有效性见 [舵轮台架](../../samples/robotics/swerve/README.md)。

## 6. 现场记录

每次上机建议记录 board、commit、overlay、motor firmware、CAN ID、限幅、零点和日志中的错误码。这样才能区分代码变化、硬件接线和标定参数变化。
