# 板级支持

> **定位**：选择 west board 和探针，查引脚、设备树别名与两板资源分工。  
> **权威源码**：[MC02 DTS](../../boards/damiao/dm_mc02/dm_mc02.dts) · [Type-C DTS](../../boards/rm_typec/rm_typec.dts) · [MC02 runner](../../boards/damiao/dm_mc02/board.cmake) · [实车配置](../../config/vehicle/installed/)  
> **关键参数 / 不变量**：板级默认值可被 overlay 覆盖，最终端口以目标构建的 zephyr.dts 为准。

## 选板

| west 目标 | SoC / CPU | RAM / Flash 元数据 | 默认烧录 |
| --- | --- | --- | --- |
| [dm_mc02/stm32h723xx](../../boards/damiao/dm_mc02/dm_mc02.yaml) | STM32H723 / 480 MHz | 192 / 512 KB | OpenOCD |
| [rm_typec](../../boards/rm_typec/rm_typec.yaml) | STM32F407 / 168 MHz | 128 / 1024 KB | OpenOCD，需外接探针 |

表中容量取板卡 YAML。检查实际链接区域时看构建输出、生成的设备树与 linker map。正式双主控使用两块 MC02。

## dm_mc02 总线与外设

同一张板级定义按角色装配成两套固件。图中同一行先写云台，再写底盘。

```mermaid
flowchart TD
    M["dm_mc02 · STM32H723"] --> A["三路 CAN · 各 1 Mbps"]
    A --> C1["CAN1 · 云台小 Yaw 和供球 / 底盘四舵向"]
    A --> C2["CAN2 · 云台 Pitch / 底盘四轮驱"]
    A --> C3["CAN3 · 云台头部 IMU / 底盘大 Yaw"]
    M --> U["串口与 USB"]
    U --> U5["UART5 · 云台 DR16 / 底盘未使用"]
    U --> U7["UART7 · 两板诊断 921600 8N1"]
    U --> S1["USART1 · 云台导航 / 底盘板间"]
    U --> S10["USART10 · 云台板间 / 底盘裁判"]
    U --> USB["USB CDC ACM · 云台视觉 AB / 底盘未使用"]
    M --> P["板载感知与提示"]
    P --> I["SPI2 BMI088 · 云台载体 / 底盘车体"]
    P --> L["SPI6 WS2812 · 两板状态灯"]
    P --> B["TIM12_CH2 PB15 · 两板蜂鸣器"]
```

| 资源 | 板级定义 | 实车注意点 |
| --- | --- | --- |
| FDCAN1 / 2 / 3 | TX/RX 分别为 PD1/PD0、PB6/PB5、PD13/PD12 | 云台 CAN3 由头部 IMU 独占 |
| USART1 / USART10 | PA9/PA10、PE3/PE2，默认均 115200，分别为 telemetry 和 console/shell | 实车移除默认输出。云台 USART10 与底盘 USART1 交叉接线，1 Mbps 8N1 |
| UART5 / UART7 | PD2 只收 100000 8E1，PE8/PE7 默认 115200 | 实车 UART7 改为 921600 8N1，保留 RX 供运行时命令 |
| USART2 / USART3 | RS485，硬件 DE 分别为 PD4、PB14 | 底盘裁判接原生 USART10 |
| USB | PA11/PA12，全速 CDC ACM | 云台 `vision-uart`，不占硬件 UART DMA |
| SPI2 / TIM3_CH4 | BMI088，PB1 加热 PWM | 温控另由应用选择 |
| SPI6 / TIM12_CH2 | WS2812 单灯，蜂鸣器 PB15 计数 1 MHz | `led-strip`、`buzzer0`，默认 PWM 周期 250 µs |
| GPIO | 用户键 PA15，XT30_1/2 为 PC14/PC13 | 两路 regulator 板级默认关闭，正式应用按连接确认启用 power1 |

完整的[角色别名和 DMA 请求号](../../config/vehicle/installed/README.md)集中维护。注意 MC02 的 `DT_ALIAS(usart2)` 指向 USART10，`DT_NODELABEL(usart2)` 才是物理 USART2。

## rm_typec

- CAN1、CAN2 均为 1 Mbps。板载 BMI088、USB FS CDC ACM、RGB PWM 灯、按键、音频和 `buzzer0`（TIM4_CH3 / PD14）。
- USART1 是 console/shell，USART6 是 telemetry-uart，均为 115200。`DT_ALIAS(usart1)` 指向 USART6，`DT_NODELABEL(usart1)` 指向 USART1。
- USART3 使用 PC11 RX，默认 100000，对应 remote-uart。使用[外部探针](../../boards/rm_typec/board.cmake)，单独核对样例 overlay。

## OpenOCD 探针

两板都在**构建时**读取 `-DSKYWALKER_OPENOCD_PROBE=`。可选 `cmsis-dap`（默认）、`stlink`、`stlink-hla`，分别加载 `openocd.cfg`、`openocd_stlink.cfg`、`openocd_stlink_hla.cfg`。

```bash
west build -p -b dm_mc02/stm32h723xx -d build/control samples/control -- -DSKYWALKER_OPENOCD_PROBE=cmsis-dap
west flash -d build/control

west build -p -b rm_typec -d build/typec-hello samples/hello -- -DSKYWALKER_OPENOCD_PROBE=stlink
west flash -d build/typec-hello
```

MC02 还注册了 pyOCD、STM32CubeProgrammer、ST-Link GDB server 和 J-Link。查看目标的 `zephyr/runners.yaml` 确认当前 runner。

## Overlay 排障清单

- [ ] 先查目标 `app.overlay` 和 include 顺序，辨别板级默认、教学样例和实车配置。
- [ ] 在生成的 `zephyr/zephyr.dts` 查 alias 最终指向、节点 `status`、pinctrl、速率、校验位和停止位。
- [ ] 核对 UART 的 DMA 通道与请求号、console 占用和 RX/TX 接线，参考 [UART DMA 排障](../guides/uart-dma.md)。
- [ ] 在 `zephyr/.config` 确认驱动和服务已启用，再查 `device_is_ready()` 与初始化返回码。
- [ ] 在 C++ 和车型 profile 核对电机 ID、模式、限幅和分组。改 overlay 或换板后用 `west build -p` 重建。

下一步可选[无电机样例](samples.md)或[双主控接线](../applications/dual-controller.md)。
