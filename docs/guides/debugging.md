# 声光诊断与遥测观测

> **定位**：上电先靠板载声光做秒级分诊，再经 UART7 921600 异步 DMA 诊断链切换文本日志、VOFA 曲线或 SirinLink V2 遥测，无需为了换模式反复烧录。  
> **权威源码 / 配置**：[BoardIndicator](../../include/robotics/vehicle/board_indicator.hpp) · [灯光映射](../../include/robotics/vehicle/led_status.hpp) · [诊断实现](../../lib/robotics/vehicle_diagnostics.cpp) · [默认参数](../../include/robotics/vehicle/diagnostics_config.hpp) · [common.overlay](../../config/vehicle/installed/common.overlay)  
> **核心参数 / 不变量**：UART7 `921600 8N1`（PE8 TX / PE7 RX），上电默认 `Vofa` / `20 ms`；发送侧 `control_queue`（8×512 B）+ `diagnostic_queue`（16×512 B），`__nocache` DMA `tx_buffer`（512 B）+ `rx_buffers`（2×256 B）。声光仅反映诊断状态，不授予运动权限；上电 450 ms 内仅 `EStop` 与 `InitFault` 可抢占开机音。

## 双层诊断体系与运行期切换

```mermaid
flowchart LR
    subgraph L1["第一层：板载声光即时分诊 (BoardIndicator)"]
        App["GimbalApp / ChassisApp<br/>周期上报 reason / active / estop / error"]
        Led["StatusLed (WS2812 / SPI6)<br/>每次 update() 即时刷新灯效"]
        Buz["StatusBuzzer (PWM TIM12_CH2 / PB15)<br/>450 ms 窗口内仅 EStop / InitFault 抢占"]
        App --> Led
        App --> Buz
    end

    subgraph L2["第二层：UART7 921600 异步 DMA 诊断链 (Diagnostics)"]
        CtrlQ["control_queue (8 × 512 B)<br/>高优先级：SirinLink V2 响应"]
        DiagQ["diagnostic_queue (16 × 512 B)<br/>观测流：Log / VOFA / 遥测"]
        Worker["diagnostic_worker 线程<br/>栈 2048 B / prio 12 / 先读控制队列"]
        DmaTx["__nocache tx_buffer (512 B)<br/>单帧在途，等待 tx_done (250 ms)"]
        Uart7["UART7 921600 8N1<br/>PE8 TX / PE7 RX"]
        DmaRx["__nocache rx_buffers (2 × 256 B)<br/>双缓冲轮转接收上位机指令"]

        App --> CtrlQ
        App --> DiagQ
        CtrlQ --> Worker
        DiagQ --> Worker
        Worker --> DmaTx
        DmaTx --> Uart7
        Uart7 --> DmaRx
    end

    subgraph Out["输出模式与运行期控制（无需重烧）"]
        M_Log["Log：启动身份 + 事件 + 1 Hz 摘要"]
        M_Vofa["VOFA JustFloat：云台 schema 113 /<br/>底盘 schema 109 / 独立工程 layout 1"]
        M_Sirin["SirinLink V2：按目录订阅 + CONFIG"]
        M_Off["Off：关闭诊断输出"]
        Cmd["运行时指令（需接 PE7 RX）<br/>ASCII: mode=vofa|log|off|sirinlink|default<br/>ASCII: period=5..1000<br/>SirinLink CONFIG: diag.mode (0..3)"]

        Uart7 --> M_Log
        Uart7 --> M_Vofa
        Uart7 --> M_Sirin
        Uart7 --> M_Off
        DmaRx --> Cmd
        Cmd -.->|"原子更新 mode / period"| Worker
    end
```

## 1. 板载声光速查（WS2812 + 无源蜂鸣器）

现场先看灯色与节拍，再听提示音，最后接 UART7 核对具体错误码。两板的 [BoardIndicator](../../include/robotics/vehicle/board_indicator.hpp) 共用 [灯态映射](../../include/robotics/vehicle/led_status.hpp)、[灯光时序](../../include/drivers/led/led_patterns.hpp) 与 [蜂鸣时序](../../include/drivers/buzzer/buzzer_patterns.hpp)。驱动内部机制见 [板载声光模块](../modules/drivers/indicators.md)。

- **开机音窗口**：`start()` 将灯设为 `Initializing`，蜂鸣器默认播放一次 `Boot`（300 ms），并在接下来 **450 ms**（`kBootChimeGraceMs`）内只允许 `EStop` 和 `InitFault` 打断开机音；LED 仍随每次 `update()` 立即更新。
- **匹配顺序**：先匹配前两行覆盖条件（`emergency_stop`、`execution_error < 0`），再查 `DiagnosticReason`。相同曲谱默认不重启，正常 `Running` 保持静音。
- **表格记号**：灯光“亮/灭”单位为 ms，常亮表示保持单色；蜂鸣“频率×时长”单位为 Hz×ms，“停”为静音。

| 条件或 `DiagnosticReason` | `LedStatus` 与灯效 | `BuzzerSignal` 与节拍 | 第一项检查 |
| --- | --- | --- | --- |
| `emergency_stop=true` | `EStop` 红常亮 | `EStop` 循环：4000×120、停80、4000×120、停880 | 保持停机，查急停输入与动力支路 |
| `execution_error < 0` | `Fault` 红 150/150 | `InitFault` 循环：3800×160、2200×160、停120、3800×160、2200×160、停1440 | 查负错误码、电机供电与对应 CAN |
| `InitFailed` | `Fault` 红 150/150 | `InitFault` 同上，双组高低音循环 | 查首个失败的初始化事件、`power1` 与总线接线 |
| `Configuration` | `Fault` 红 150/150 | `InitFault` 同上，双组高低音循环 | 核对车型标定、IMU 安装与确认标志 |
| `TransportError` | `Initializing` 蓝 150/850 | `InitFault` 同上，可抢占开机音 | 核对串口分配、TX/RX 交叉、共地与波特率 |
| `RemoteStale` | `LinkLost` 琥珀 120/120/120/640 | `LinkLost` 循环：3200×90、停90、3200×90、停2730 | 查 DR16 供电、配对与 UART5 RX（PD2） |
| `PeerStale` | `LinkLost` 琥珀双闪 | `LinkLost` 同上，每 3 s 两短鸣 | 查对板供电、板间交叉线与 1 Mbps；云台同时查大 Yaw 反馈 |
| `FeedbackStale` | `Recovering` 蓝 350/350 | `SensorFault` 循环：2800×80、停80、2800×80、停80、2800×80、停2600 | 查电机供电、CAN ID 与反馈年龄；底盘同时查航向保持 |
| `ImuStale` | `Recovering` 蓝 350/350 | `SensorFault` 同上，每 3 s 三短鸣 | 查板载 BMI088（SPI2）或头部 IMU（CAN3）、参考代次与时间戳 |
| `CycleInvalid` | `Initializing` 蓝 150/850 | `SensorFault` 同上，每 3 s 三短鸣 | 查调试器是否暂停、控制周期与超时记录 |
| `CommandStale` | `Recovering` 蓝 350/350 | `Silent` 静音 | 查输入源是否持续发送、会话与命令年龄 |
| `Disarmed` | `Disarmed` 琥珀常亮 | `Disarmed` 单次：2400×60（10% 占空比）、停10 | 查遥控拨杆、归中状态与解锁条件 |
| `Permission` | `Disarmed` 琥珀常亮 | `Disarmed` 同上，单次 | 查权限来源接线与最近有效许可 |
| `Ready` 且未活动 | `Ready` 绿常亮 | `Ready` 单次：3500×70、停50、4000×100、停10 | 核对设备反馈与运行请求 |
| `Ready` 且活动 | `Running` 青 100/900 | `Running` 静音 | 对照各轴 `Active` 与电机在线位图 |
| `Boot` | `Boot` 紫 100/100（三闪，单次） | `Boot` 单次：2700×70、停30、3300×70、停30、4000×90、停10 | 反复出现时查供电跌落与复位原因 |
| 其余（含 `Aligning`） | `Initializing` 蓝 150/850 | `Silent` 静音 | 查启动事件与当前固件角色 |

> 两套正式应用当前传给 `BoardIndicator::update()` 的 `emergency_stop` 参数均为 `false`，普通撤权显示 `Disarmed` 而非 `EStop`。两板产生各原因的具体分支顺序见 [双主控主循环流程](../applications/main-loop-flow.md)。

### 单独检查蜂鸣器与静音控制

- MC02 板载 MLT-5020 接 `buzzer0`（TIM12_CH2 / PB15，计数时钟 1 MHz，谐振频率 4 kHz）。独立验证使用 [samples/status_buzzer](../../samples/status_buzzer/README.md)（构建命令见 [样例索引](../getting-started/samples.md)），`HardwareTest` 依次单次播放 2000、2800、3500、4000 Hz（各 200 ms）。
- 调参静音可调用 `BoardIndicator::setBuzzerMuted(true)`，仅关闭 PWM 发声，LED 照常更新；解除静音后从最新请求曲谱的第一步开始播放。状态通过 `isBuzzerMuted()` 查询。
- 始终无声时先排除 `Running` / `Silent` / 已静音，再核对 `CONFIG_SKYWALKER_STATUS_BUZZER`、`CONFIG_PWM` 与 `buzzer0` 节点状态。[StatusBuzzer](../../include/drivers/buzzer/status_buzzer.hpp) 编译条件不满足时退化为空实现（`available == false`），`start()` 返回 0 并不代表硬件可用。

## 2. 实车 UART7 921600 诊断与运行期模式切换

两板共享 [installed 配置](../../config/vehicle/installed/README.md)。[common.overlay](../../config/vehicle/installed/common.overlay) 将 `diagnostic-uart` 绑定到 **UART7（921600 8N1）**，资源日志标注 `UART7/PE8-TX,PE7-RX`（板间链路则为云台 USART10 ↔ 底盘 USART1，**1 Mbps**）。`gimbal.conf` 与 `chassis.conf` 均启用 `CONFIG_SKYWALKER_VEHICLE_DIAGNOSTICS=y` 与 `CONFIG_SKYWALKER_SIRIN_LINK=y`。

### 队列、DMA 缓冲与非阻塞边界

[vehicle_diagnostics.cpp](../../lib/robotics/vehicle_diagnostics.cpp) 在 `SYS_INIT(POST_KERNEL, 99)` 初始化诊断口并启动后台线程 `diagnostic_worker`（栈 2048 B，优先级 12）：

- **双队列隔离**：`control_queue`（**8 × 512 B**）专供 SirinLink V2 响应帧（如 `HELLO` / `QOS` / `LIST`），`diagnostic_queue`（**16 × 512 B**）承接文本日志、VOFA 与周期遥测；worker 每轮优先取控制队列，避免高频遥测饿死控制应答。满队非阻塞丢弃并累计 `dropped_packets`，控制线程永不等待串口。
- **独立 `__nocache` DMA 缓冲**：异步发送使用 `tx_buffer`（**512 B**，`__nocache`、32 B 对齐），单帧在途并等待 `tx_done`（250 ms 超时则 `uart_tx_abort` 记丢包）；异步接收使用 `rx_buffers`（**2 × 256 B**，`__nocache`、32 B 对齐）双缓冲轮转。无异步 API 的板卡自动退回 `uart_poll_out`。
- **独占所有权**：共享配置已删除 `zephyr,console` / `zephyr,shell-uart` 并禁用默认 UART 日志后台，由专用 `vehicle_diagnostic_backend` 统一决定文本是否入队。**严禁**对 UART7 再次调用 `vofa_init()`、挂载 `AsyncUart` 或同时被两个上位机打开。

### 四种输出模式与协议格式

| 输出模式 | 上电默认 | 适用工具与通道布局 |
| --- | --- | --- |
| `Vofa` | **是**（20 ms） | VOFA+ JustFloat。正式云台为 [schema 113（32 通道，132 B/帧）](../dev/云台双轴响应VOFA通道说明.md)；底盘为 [schema 109（49 通道，200 B/帧）](../../applications/sentry_chassis/README.md)；独立上车工程为 layout 1（19 通道，80 B/帧）。 |
| `Log` | 否 | 串口终端查看启动身份（`app/role/vehicle/hardware/calibration`）、初始化事件、原因跳变与 1 Hz 状态摘要。 |
| `SirinLink` | 否 | 匹配 SirinLink V2 的上位机与板角色通道目录（云台/底盘独立 catalog）；勿按文本或 JustFloat 解码。 |
| `Off` | 否 | 关闭常规遥测与日志输出，仅保留串口接收以便切回其他模式。 |

> 无效反馈编码为 `NaN`，未知年龄（`UINT32_MAX`）编码为 `-1.0f`。上位机停流时先检查时间戳与接收计数，不要把最后一个缓存样本误判为实时反馈。

### 运行期切换模式与周期（无需重烧）

只要把主机 TX 接到板端 **UART7 RX（PE7）并共地**，即可在运行期实时切换输出模式与周期，修改立即生效且不会打断控制线程：

| 控制通道 | 指令 / 参数 | 有效取值与行为说明 |
| --- | --- | --- |
| UART ASCII 行指令（非 SirinLink 模式，`\n` 结尾，忽略 `\r`，`=` 两侧勿加空格） | `mode=vofa` / `mode=log` / `mode=off` / `mode=sirinlink` / `mode=default` | 立即切换输出模式；`default` 恢复编译期默认值；同步更新 SirinLink 参数镜像。切入 `sirinlink` 后同批次后续字节立刻交给协议解析。 |
| UART ASCII 行指令 | `period=<ms>` | 仅接受 `0..1000` 的无符号十进制整数，小于 `5` 时钳位到 **5 ms**，大于 `1000` 忽略；同步更新 SirinLink 参数 `index=1`。 |
| SirinLink V2 `CONFIG`（SirinLink 模式） | `diag.mode`（`index=0`） | 外部编号：`0=vofa`、`1=log`、`2=off`、`3=sirinlink`。离开模式 `3` 时自动清空订阅表。 |
| SirinLink V2 `CONFIG`（SirinLink 模式） | `diag.period`（`index=1`） | 接受 **5..1000 ms**，越界忽略。 |

若现场仅接单向 TX（未接 PE7 RX），可在 [diagnostics_config.hpp](../../include/robotics/vehicle/diagnostics_config.hpp) 中修改编译期上电默认值 `diagnostic_output`、`diagnostic_period_ms` 后重新编译烧录。

上车调试建议先烧无电机的 `gimbal_io` / `chassis_io` 确认 RC、CAN IMU 与板间链路，再进入单轴动作；构建通过不代表硬件已验收。

## 3. 独立台架观测：`lib/vofa` 与 USB CDC ACM

正式整车使用上述 `Diagnostics` 后端；独立驱动/算法台架（独占其他串口或 USB CDC ACM）可使用 `lib/vofa`（`CONFIG_SKYWALKER_LIB_VOFA=y`，自动选择 `CONFIG_UART_INTERRUPT_DRIVEN=y`）。

- **帧格式**：`[little-endian float0 ... floatN-1][00 00 80 7F]`，每帧 1–19 个 float，每实例内置 4 帧非阻塞队列。
- **返回码**：`0` 表示整帧已入队（可立即复用局部数组）；`-ENOBUFS` 表示队列满拒收整帧；`-EINVAL` 参数无效；`-ENODEV` 未初始化。FIFO 底层报负错后停止 TX，不支持原地重初始化。
- **生命周期**：`Vofa` 实例及 `vofa_set_handler()` 的行缓冲（至少 2 B）必须静态存活，不可与 `AsyncUart` 或 Console 共享同一 UART。

```c
static Vofa vofa;
/* 二选一；同一实例仅初始化一次 */
int err = vofa_init(&vofa, DEVICE_DT_GET(DT_NODELABEL(usart1)));
/* int err = vofa_init(&vofa, DEVICE_DT_GET(DT_NODELABEL(cdc_acm_uart0))); */
if (err != 0) {
    return err;
}
const float ch[] = {1.0f, 2.0f};
err = vofa_send(&vofa, ch, 2);
```

- **接收行命令**：`vofa_set_handler(&vofa, buf, sizeof(buf), handler)` 自动开启 RX，按 `key=value\n`（兼容 CRLF，十进制，不含科学计数法）回调。回调运行于 ISR（USART）或工作队列（CDC ACM），仅允许更新参数快照或非阻塞投递，禁止睡眠或直接跑闭环。
- **MC02 USB VOFA 示例（`samples/hello`）**：MC02 的 USB D−/D+ 为 PA11/PA12，默认通过 `app.overlay` 的 `telemetry-uart` 指向 `cdc_acm_uart0` 输出 1 Hz 正弦波（无需等待 DTR，勿叠加 `cdc-acm-console` snippet）。如需改走 USART1，仅将 `app.overlay` 的 `telemetry-uart` 指向 `&usart1`。

```bash
west build -p always -b dm_mc02/stm32h723xx \
  -d samples/hello/build/dm_mc02/stm32h723xx samples/hello
west flash -d samples/hello/build/dm_mc02/stm32h723xx
```

## 4. 构建产物、AsyncUart 与实时电机调试

### 必查的四个构建产物

不要只看 `prj.conf`，board defconfig、Kconfig `select` 与 overlay 都会改写最终结果。每次排查配置先核对：

- `build/<name>/zephyr/.config`：最终生效的 Kconfig 符号。
- `build/<name>/zephyr/zephyr.dts`：合并后的完整设备树（引脚、波特率、DMA、节点 `status`）。
- `build/<name>/zephyr/runners.yaml`：默认烧录 runner 与探针参数。
- `build/<name>/zephyr/zephyr.map`：Flash/RAM 占用与 `.nocache` 段地址范围。

### AsyncUart 业务循环规范

`AsyncUart` 回调只切 64 B `RxChunk` 入队，业务线程必须循环排空并显式处理溢出：

```cpp
uart.service(now_ms);
while (true) {
    const int rc = uart.read(chunk);
    if (rc == 0) {
        parser.process(chunk.bytes, chunk.size, chunk.timestamp_ms);
    } else if (rc == -EOVERFLOW) {
        parser.discardPartial(); // 必须清空半帧，禁止继续拼接
    } else {
        break; // -EAGAIN 等无新数据
    }
}
```

### 电机闭环实时调试提醒

软件闭环采用真实 `dt`。打断点暂停 CPU 会立刻引发反馈时间戳超时、PID `dt > dt_max_s`、命令缓存过期以及对端心跳超时。首次调参请用 VOFA / SirinLink 曲线观察而非单步断点；需要停机检查时先用遥控/上位机撤权或物理断动力电。`CONFIG_STM32_ENABLE_DEBUG_SLEEP_STOP=y` 仅用于维持调试器连接，不会冻结控制时钟。

## 5. 观测速查与现场记录

| 异常现象 | 优先观测项 |
| --- | --- |
| 电机无动作 | `enabled_requested`、电机 `state`、`BusState`、反馈年龄、`update/commit` 返回码 |
| 方向或零点异常 | 原始编码器 ticks、`absolute_position_rad`、减速比、`direction` 符号 |
| 控制振荡或发抖 | `dt_us` / `max_dt_us`、滤波速度、PID 误差、`effort` 与限幅饱和位 |
| 总线或电机反复恢复 | `MotorSnapshot.last_fault` / `retry_count`、`BusStatus.last_recovery`、CAN 错误计数 |
| 双板通信掉线 | `AsyncUart::droppedChunks()`、CRC/序号、`peer boot_id`、原始源年龄与生产年龄 |
| 机构一直不输出 | 执行器 `WaitReason`、`BigYawGate`、权限时间戳、远端心跳与反馈年龄 |

台架细节另见 [M2006 速度样例](../../samples/motor/m2006_speed_control/README.md) 与 [舵轮台架](../../samples/robotics/swerve/README.md)。每次上机测试建议固定记录：**板型、commit、overlay/车型配置、电机固件版本、CAN ID/限幅/零点，以及观测到的首个负错误码**，以区分代码改动、接线故障与标定偏差。
