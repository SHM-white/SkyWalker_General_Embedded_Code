# MC02 实车共享配置

> **定位**：从目标工程追到最终的串口、引脚、DMA、诊断和车型配置。  
> **权威源码**：[dm_mc02.dts](../../../boards/damiao/dm_mc02/dm_mc02.dts) · [common.overlay](common.overlay) · [base.conf](base.conf) · [active_vehicle.hpp](../../../include/robotics/vehicle/active_vehicle.hpp)  
> **关键参数 / 不变量**：板级 DTS 统一分配 DMAMUX1。角色决定端口用途，应用决定启动哪些对象。

## Overlay 与 Conf 继承层级

箭头表示配置进入下一层的顺序。应用的 `app.overlay` 包含角色 overlay，角色再包含公共 overlay。两个应用在 `find_package(Zephyr)` 前按顺序设置 `CONF_FILE`。

```mermaid
flowchart TD
    subgraph DT["设备树 · 物理资源"]
        D["dm_mc02.dts"] --> O["common.overlay"]
        O --> G["gimbal.overlay"]
        O --> C["chassis.overlay"]
        G --> GA["云台 app.overlay"]
        C --> CA["底盘 app.overlay"]
    end
    subgraph KC["Kconfig · 编译能力"]
        B["base.conf"] --> GC["gimbal.conf"]
        B --> CC["chassis.conf"]
        GC --> GP["云台 prj.conf"]
        CC --> CP["底盘 prj.conf"]
    end
    GA --> GT["sentry_gimbal"]
    GP --> GT
    CA --> CT["sentry_chassis"]
    CP --> CT
```

| 层 | 云台 | 底盘 |
| --- | --- | --- |
| 角色定义 | [gimbal.overlay](gimbal.overlay) · [gimbal.conf](gimbal.conf) | [chassis.overlay](chassis.overlay) · [chassis.conf](chassis.conf) |
| 构建入口 | [CMakeLists.txt](../../../applications/sentry_gimbal/CMakeLists.txt) · [app.overlay](../../../applications/sentry_gimbal/app.overlay) · [prj.conf](../../../applications/sentry_gimbal/prj.conf) | [CMakeLists.txt](../../../applications/sentry_chassis/CMakeLists.txt) · [app.overlay](../../../applications/sentry_chassis/app.overlay) · [prj.conf](../../../applications/sentry_chassis/prj.conf) |

`common.overlay` 移除默认 console、shell UART、telemetry-uart 和 referee-uart，保留 remote-uart，统一 diagnostic-uart。`base.conf` 设置 C++20、主栈 16384 B、系统堆池 0、异步 UART、非缓存内存和延迟日志，关闭默认 UART 日志后台、console、shell 与 banner。基础诊断开关为 n，两份角色 conf 均将其置 y 并启用 SirinLink，底盘另选 `CONFIG_SKYWALKER_SIRIN_LINK_CATALOG_CHASSIS=y`。

## 资源和 DMAMUX1 总表

串口与 CAN 引脚按 **TX / RX** 排列，DMA 两列均为 **通道 / 请求号**。横线表示该表没有对应 DMA 分配。以下所有权对应正式应用，[分阶段工程](../../../samples/bringup/README.md)只启动各自所需对象。

| 外设与引脚 | 云台 | 底盘 | TX DMA | RX DMA |
| --- | --- | --- | --- | --- |
| SPI2 PB13 SCK、PC1 MOSI、PC2_C MISO，PC0/PC3 CS | BMI088 载体 | BMI088 车体 | 2 / 2 | 1 / 1 |
| USART1 PA9 / PA10 | navigation-uart，921600 8N1，收导航、发裁判 | interboard-uart，1 Mbps 8N1 | 3 / 42 | 4 / 41 |
| USART2 PD5 / PD6，PD4 DE | RS485 预留 | 同左 | 11 / 44 | 8 / 43 |
| USART3 PD8 / PD9，PB14 DE | RS485 预留 | 同左 | 9 / 46 | 10 / 45 |
| UART5 仅 PD2 RX | remote-uart，DR16 100000 8E1 | 保留 alias，未启动 RC | — | 6 / 65 |
| UART7 PE8 / PE7 | diagnostic-uart，921600 8N1 | 同左 | 5 / 80 | 7 / 79 |
| USART10 PE3 / PE2 | interboard-uart，1 Mbps 8N1 | referee-uart，TTL 115200 8N1 | 12 / 119 | 13 / 118 |
| USB PA11 DM、PA12 DP | vision-uart，全速 CDC ACM | 无视觉服务 | — | — |
| CAN1 PD1 / PD0 | GM6020 小 Yaw、两台 M3508、M2006 | 四台 GM6020 舵向 | — | — |
| CAN2 PB6 / PB5 | J4310 Pitch | 四台 M3508 轮驱 | — | — |
| CAN3 PD13 / PD12 | imu-can，DM 头部 IMU 独占，主动四元数，ID 1，反馈 `0x11` | J4310 大 Yaw | — | — |
| SPI6 PA5 SCK、PA7 MOSI | led-strip，单颗 WS2812 | 同左 | — | — |
| TIM12_CH2 PB15 | buzzer0，250 µs / 4 kHz | 同左 | — | — |
| TIM3_CH4 PB1 | imu-heater PWM | 同左 | — | — |
| PC14 / PC13 | power1 / power2，板级默认关闭 | 同左 | — | — |
| PC15 | external_5v，启动开启 | 无该角色定义 | — | — |

三路 CAN 均为 1 Mbps。DMAMUX1 剩余 0、14、15，USB CDC 不占硬件 UART DMA。两板 `connections` 确认后由应用调用 `regulator_enable(power1)`。STM32H7 的业务 `AsyncUart::DmaBuffers` 单独放在 `__nocache` 区。

## 诊断口怎么接

1. 板端 PE8 接适配器 RX，共地。要发模式命令或使用双向 SirinLink，再将适配器 TX 接 PE7。先确认实际 DAPLink 接头和电平。
2. 以 **921600 8N1** 独占打开。默认 [Vofa、20 ms](../../../include/robotics/vehicle/diagnostics_config.hpp)。[云台](../../../applications/sentry_gimbal/README.md) I0=113 共 32 路，[底盘](../../../applications/sentry_chassis/README.md) I19=109 共 49 路。
3. [运行时切换](../../../docs/getting-started/quickstart.md)支持 Log、VOFA、Off、SirinLink V2。诊断工作线程独占发送，队列满时丢观测并计数。灯与蜂鸣器由 [BoardIndicator](../../../include/robotics/vehicle/board_indicator.hpp) 更新。

## 改动应该放在哪层

| 需求 | 修改入口与确认方法 |
| --- | --- |
| 改接线、端口或波特率 | 先核对 DTS，再改公共或角色 overlay。用 `west build -p` 重建，查生成的 `zephyr/zephyr.dts` |
| 增减服务 | 核对角色 conf 与本地 prj.conf，在 `zephyr/.config` 查最终值 |
| 改方向、零位或机械参数 | [VehicleCalibration](../../../include/robotics/vehicle/vehicle_calibration.hpp) 定义结构，[sentry.hpp](../../../include/robotics/vehicle/profiles/sentry.hpp) 提供当前值，[模板](../../../include/robotics/vehicle/profiles/template_vehicle.hpp)供新车型起步 |
| 切换舵轮标定 | `chassis.swerve_set` 当前为 LegacyCandidate，另有 Reference20261028Candidate。模块顺序 FL、FR、RL、RR 与按 ID 排列的零点表分开 |

> **实车边界**　默认 sentry 的 connections、imu_mounting、vision_execute、shooter_constraints 为 true，power_model 为 false。编译期检查只验证参数结构，换车或重装后应重新确认接线、方向、零位、供电和负载。见[车型标定](../../../docs/guides/vehicle-calibration.md)。
