# 板级：MC02 / RoboMaster Type-C：接口与调用参考

> **定位**：规范 Zephyr 板级设备获取、电源支路、PWM 加热与蜂鸣器、WS2812 灯效及实车共享 overlay 边界。  
> **头文件 / 命名空间**：`<zephyr/device.h>`、`<zephyr/drivers/pwm.h>`、`<zephyr/drivers/regulator.h>`；`include/drivers/led/status_led.hpp`（`skywalker::led`）；`include/drivers/buzzer/status_buzzer.hpp`（`skywalker::buzzer`）；`include/robotics/vehicle/board_indicator.hpp`（`skywalker::robotics::vehicle`）。  
> **Kconfig / 线程边界**：`CONFIG_NOCACHE_MEMORY=y`（H7 DMA 必需）、`CONFIG_REGULATOR=y`、`CONFIG_PWM=y`、`CONFIG_SKYWALKER_STATUS_LED=y`、`CONFIG_SKYWALKER_STATUS_BUZZER=y`；LED 与蜂鸣器各自在低优先级线程（默认 12）执行硬件 I/O，调用方无阻塞。  
> **核心单位与约定**：PWM 周期 µs/ms，频率 Hz，电源支路 `power1`/`power2` 默认 `regulator-boot-off`；缺少对应 DTS alias 时 `StatusLed`/`StatusBuzzer` 编译期退化为空实现（`available == false`）。

## 职责与配置分层

DTS 描述芯片引脚与板载外设，`config/vehicle/installed/*.overlay` 绑定两板物理别名与波特率，`prj.conf` 决定编译模块，`include/robotics/vehicle/profiles/` 提供实车电机 ID、方向与限幅。四层解耦，修改 overlay 后须 pristine build。

- **输入 / 依赖**：Zephyr 设备模型、DMA 与外设驱动。
- **消费者**：[双主控应用与执行器](application.md)、[DJI 电机](motor-dji.md)、[达妙电机](motor-dm.md)、[IMU](imu.md)、[异步 UART 与 DMA](uart.md)、[统一诊断与声光](telemetry.md)。

## 两板物理规格速查

| 规格项 | `dm_mc02/stm32h723xx`（主战板） | `rm_typec`（教学/兼容板） |
| --- | --- | --- |
| MCU / 主频 | STM32H723VG，480 MHz，带 D-Cache（DMA 须放 `__nocache`） | STM32F407IG，168 MHz |
| CAN 总线 | `can1`（FDCAN1 PD0/PD1）、`can2`（PB5/PB6）、`can3`（PD12/PD13），均 1 Mbps | `can1`、`can2` |
| 板载 IMU | BMI088 挂 SPI2（`accel0`/`gyro0`，PB13/PC2/PC1）；加热 `imu-heater` TIM3_CH4 PB1（20 ms） | BMI088；加热 `imu-heater` 通道 1（20 ms） |
| 声光外设 | WS2812 挂 SPI6（`led-strip` PA7）；蜂鸣器 `buzzer0` TIM12_CH2 / PB15（MLT-5020，4 kHz `PWM_USEC(250)`，240 MHz ÷ 240 = 1 MHz） | 三色 GPIO/PWM LED（无 `led-strip`）；蜂鸣器 `buzzer0` TIM4_CH3 / PD14（默认 `PWM_MSEC(1)`） |
| UART 与 USB | `uart5`（PD2 DBUS 100k 8E1）、`uart7`（PE8/PE7，实车 `diagnostic-uart` 921600 8N1）、`usart1`（PA9/PA10）、`usart10`（PE3/PE2，DTS 默认 console）、`usart2`/`usart3` RS485、`cdc_acm_uart0` USB FS（PA11/PA12） | `usart1`（PA9/PB7，DTS console）、`usart3`（PC11 DBUS 100k 8E1）、`usart6`（`telemetry-uart`，注意板级 alias `usart1` 指向 `&usart6`）、`cdc_acm_uart0` |
| 可控电源 | `power1`（PC14，XT30_1）与 `power2`（PC13，XT30_2）默认 `regulator-boot-off`；`gimbal.overlay` 新增 `external_5v`（PC15，`regulator-boot-on`） | 无 `power1`/`power2` 节点 |

### 实车共享配置（`config/vehicle/installed/`）

| 文件 | 绑定内容 |
| --- | --- |
| `base.conf` | C++20、`CONFIG_HEAP_MEM_POOL_SIZE=0`、`CONFIG_UART_ASYNC_API=y`、`CONFIG_NOCACHE_MEMORY=y`、`CONFIG_FPU_SHARING=y`；关闭 `CONSOLE`、`UART_CONSOLE`、`BOOT_BANNER`、`SHELL`、`LOG_BACKEND_UART` |
| `common.overlay` | `diagnostic-uart = &uart7`（921600 8N1、`fifo-enable`）、`remote-uart = &uart5`、删除 `zephyr,console`/`zephyr,shell-uart`、启用 `can1/2/3`（1 Mbps）与 `rng` |
| `gimbal.overlay` / `gimbal.conf` | `interboard-uart = &usart10`（1 Mbps）、`imu-can = &can3`、`vision-uart = &cdc_acm_uart0`、`navigation-uart = &usart1`（921600 8N1）、`external_5v`；启用 CAN 头 IMU、`VEHICLE_DIAGNOSTICS`、`SIRIN_LINK` |
| `chassis.overlay` / `chassis.conf` | `interboard-uart = &usart1`（1 Mbps）、`referee-uart = &usart10`（115200 8N1）；启用 `VEHICLE_DIAGNOSTICS`、`SIRIN_LINK`、`SIRIN_LINK_CATALOG_CHASSIS`、`HWINFO` |

## 接口契约

### 1. `DEVICE_DT_GET()` / `device_is_ready()`

```cpp
const device *dev = DEVICE_DT_GET(DT_NODELABEL(can1));
const device *uart = DEVICE_DT_GET(DT_ALIAS(remote_uart));
bool device_is_ready(const device *dev);
```

取得 Zephyr 设备指针并检查驱动是否完成初始化。DTS 节点名中的 `-` 在 C 宏中转为 `_`（`remote-uart` → `remote_uart`）。

**返回 / 输出：** `device_is_ready()` 返回 `true` 仅证明片上驱动就绪，不代表远端电机在线、串口协议正确或姿态已收敛；未就绪时应用层通常返回 `-ENODEV`。

**错误 / 边界：** `rm_typec` 中 `DT_ALIAS(usart1)` 指向物理 `USART6`，而 `DT_NODELABEL(usart1)` 指向物理 `USART1`，禁止混用。

### 2. `PWM_DT_SPEC_GET()` 与 `regulator_enable()`

```cpp
const pwm_dt_spec heater = PWM_DT_SPEC_GET(DT_ALIAS(imu_heater));
const pwm_dt_spec buzzer = PWM_DT_SPEC_GET(DT_ALIAS(buzzer0));
int regulator_enable(const device *dev);
```

获取板载加热/蜂鸣器 PWM 规格，或显式开启 MC02 的 XT30 动力支路（`power1` / `power2`）。

**线程 / 时序：** 仅在启动线程调用；跨板代码须以 `#if DT_NODE_EXISTS(DT_NODELABEL(power1))` 条件编译。

**错误 / 边界：** 开启 `power1` 不等于电机软件使能；正式应用仅在 `cal_.confirmations.connections == true` 时启用动力支路。

### 3. `led::StatusLed`

```cpp
static constexpr bool StatusLed::available;
int StatusLed::start();
int StatusLed::play(const LedPattern &pattern, bool restart = false);
int StatusLed::setStatus(LedStatus status, bool restart = false);
int StatusLed::setColor(Color color);
int StatusLed::off();
int StatusLed::lastError() const;
```

头文件：[status_led.hpp](../../include/drivers/led/status_led.hpp)，命名空间 `skywalker::led`。当 `CONFIG_SKYWALKER_STATUS_LED=y` 且 `led-strip` alias 启用时（如 MC02 SPI6 WS2812）为实驱动（`available == true`）；否则退化为零开销空实现（`available == false`，接口返回 0）。

| 约束 | 说明 |
| --- | --- |
| 生命周期 | 须静态存储，调用 `start()` 后永不销毁；后台线程默认栈 `CONFIG_SKYWALKER_STATUS_LED_STACK_SIZE=2048`、优先级 `12`。 |
| 幂等语义 | 重复提交相同 `LedPattern`/`LedStatus` 默认不重播，仅 `restart=true` 时从第 0 步重新播放；`pattern` 及其步进表须为静态寿命。 |
| 非阻塞 | 控制/诊断线程只写自旋锁请求并唤醒信号量，绝不在调用方线程执行 SPI 传输。 |

### 4. `buzzer::StatusBuzzer`

```cpp
static constexpr bool StatusBuzzer::available;
int StatusBuzzer::start();
int StatusBuzzer::play(const TonePattern &pattern, bool restart = false);
int StatusBuzzer::setSignal(BuzzerSignal signal, bool restart = false);
int StatusBuzzer::silence();
void StatusBuzzer::setMuted(bool muted);
bool StatusBuzzer::isMuted() const;
int StatusBuzzer::lastError() const;
```

头文件：[status_buzzer.hpp](../../include/drivers/buzzer/status_buzzer.hpp)，命名空间 `skywalker::buzzer`。当 `CONFIG_SKYWALKER_STATUS_BUZZER=y`、`CONFIG_PWM=y` 且 `buzzer0` alias 启用时（MC02 与 Type-C 均支持）启用实驱动（`available == true`），默认线程栈 `1024` B、优先级 `12`。

| 约束 | 说明 |
| --- | --- |
| 静音语义 | `setMuted(true)` 立即静音 PWM 但保留最新请求的曲谱；`setMuted(false)` 从最新曲谱第 0 步重新播放。 |
| 幂等与错误处理 | 重复 `setSignal()` 不重置播放进度；设备未就绪时 `start()` 返回 `-ENODEV`，硬件写错误可经 `lastError()` 查询。 |

### 5. `vehicle::BoardIndicator`

```cpp
void BoardIndicator::start(Diagnostics &diagnostics);
void BoardIndicator::update(DiagnosticReason reason, bool active, bool emergency_stop = false, int execution_error = 0);
void BoardIndicator::setBuzzerMuted(bool muted);
bool BoardIndicator::isBuzzerMuted() const;
led::StatusLed &BoardIndicator::led();
buzzer::StatusBuzzer &BoardIndicator::buzzer();
```

头文件：[board_indicator.hpp](../../include/robotics/vehicle/board_indicator.hpp)，命名空间 `skywalker::robotics::vehicle`。组合管理 `StatusLed` 与 `StatusBuzzer`，开机后设有 450 ms 开机音保护窗口（仅 `EStop` / `InitFault` 可抢占）。完整状态映射表见 [声光驱动说明](../modules/drivers/indicators.md) 与 [telemetry.md](telemetry.md)。

## 调用示例

### MC02：按节点存在性使能 XT30 并检查 CAN

```cpp
#include <cerrno>
#include <zephyr/device.h>
#include <zephyr/drivers/regulator.h>

int initializeBoardPower() {
#if DT_NODE_EXISTS(DT_NODELABEL(power1))
    const device *power = DEVICE_DT_GET(DT_NODELABEL(power1));
    if (!device_is_ready(power)) {
        return -ENODEV;
    }
    const int r = regulator_enable(power);
    if (r < 0) {
        return r;
    }
#endif
    const device *can = DEVICE_DT_GET(DT_NODELABEL(can1));
    return device_is_ready(can) ? 0 : -ENODEV;
}
```

## 配置与使用边界

- **DMA 与缓存**：MC02 DMAMUX1 通道在 `dm_mc02.dts` 全局分配（SPI2 1/2、USART1 3/4、UART7 5/7、UART5 6、USART2 8/11、USART3 9/10、USART10 12/13，0/14/15 空闲）；H7 DMA 字节缓冲须标记 `__nocache` 并开启 `CONFIG_NOCACHE_MEMORY`。
- **串口独占**：Console、Shell、VOFA、`Diagnostics`、`AsyncUart` 不可共享同一物理 UART。
- **烧录探针**：`board.cmake` 通过 `SKYWALKER_OPENOCD_PROBE` 支持 `cmsis-dap`、`stlink`、`stlink-hla`。
- **只展示不授权**：`StatusLed`、`StatusBuzzer` 与 `BoardIndicator` 仅用于状态展示，严禁根据灯效或提示音状态授予运动权限。

## 正文与源码

- [板级入门](../getting-started/boards.md) · [声光指示模块](../modules/drivers/indicators.md) · [声光速查与调试](../guides/debugging.md) · [DMA 与缓存](../guides/uart-dma.md)
- [MC02 设备树](../../boards/damiao/dm_mc02/dm_mc02.dts) · [MC02 默认配置](../../boards/damiao/dm_mc02/dm_mc02_defconfig) · [MC02 烧录配置](../../boards/damiao/dm_mc02/board.cmake)
- [Type-C 设备树](../../boards/rm_typec/rm_typec.dts) · [Type-C 默认配置](../../boards/rm_typec/rm_typec_defconfig)
- [共享物理配置](../../config/vehicle/installed/README.md) · [蜂鸣器台架](../../samples/status_buzzer/README.md)
- [status_led.hpp](../../include/drivers/led/status_led.hpp) · [status_buzzer.hpp](../../include/drivers/buzzer/status_buzzer.hpp) · [board_indicator.hpp](../../include/robotics/vehicle/board_indicator.hpp)

[全部接口参考](README.md) · [文档同步清单](../maintenance.md)
