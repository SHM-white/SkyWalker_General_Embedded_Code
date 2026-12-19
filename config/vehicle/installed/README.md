# MC02 实车共享配置基线

正式应用的载体航向使用参考 v4 `0x0404`；外置头部 IMU 提供视觉参考。资源与现场验收要求见[双主控应用](../../../docs/applications/dual-controller.md)及[板间 v4 契约](../../../docs/protocols/interboard-v4.md)。

初始配置记录始于 2026-10-25。此目录为[独立上车工程](../../../samples/bringup/README.md)和两个正式应用提供共享板级资源、系统输出策略与驱动后端。实际 DAPLink 接线、供电与机构动作仍待实板确认。

工程的 `app.overlay` 包含 [gimbal.overlay](gimbal.overlay) 或 [chassis.overlay](chassis.overlay)，两者均包含 [common.overlay](common.overlay)。构建使用 `base.conf`、对应板级 conf 与本地 `prj.conf`。正式应用的 `main.cpp` 通过 `activeCalibration()` 构造静态 `GimbalApp` 或 `ChassisApp`，由应用对象启动服务和调度控制循环，详见[双板主循环](../../../docs/applications/main-loop-flow.md)。

## 资源所有权

| 板卡 | 设备 | 代码基线与所有者 |
| --- | --- | --- |
| 云台 | UART5 / DBUS | DR16 遥控，保留板上电气通路 |
| 云台 | USART10 | 板间 UART，PE3 TX / PE2 RX，1 Mbps（1000000 8N1）；DMAMUX 通道 12/13，TX/RX 请求 119/118 |
| 云台 | UART7 | `diagnostic-uart`，PE8 TX / PE7 RX，921600 8N1；全局配置 TX/RX DMA 5/7，由诊断 worker 单独发送 |
| 云台 | CAN1 / CAN2 | 小 Yaw 与供球电机 / Pitch 电机 |
| 云台 | CAN3 | 外置头部 DM IMU（1 Mbps、主动四元数）；正式云台实例化该来源，板载 SPI BMI088 为载体航向来源 |
| 云台 | PC15 | 外部 5 V 供电使能，启动时启用；仍须核对实物供电 |
| 底盘 | CAN1 / CAN2 / CAN3 | 四舵向 / 四轮驱 / 大 Yaw，分别只有一个 CAN 所有者 |
| 底盘 | USART1 | 板间 UART，1 Mbps（1000000 8N1）；沿用板级 DMA 通道 3/4 |
| 底盘 | UART7 | `diagnostic-uart`，921600 8N1，保留全局 DMA 5/7 |
| 底盘 | USART10 | 原生 TTL 裁判输入，PE2 RX / PE3 TX，115200 8N1，DMA 12/13；经板间转发至云台 |
| 云台 | USART1 | 导航 RX / 裁判转发 TX，PA10 / PA9，921600 8N1，DMA 3/4 |
| 云台 | USB CDC ACM | AB 自瞄目标接收，USB 通道不使用 UART DMA |
| 两板 | WS2812 与 `buzzer0` | `BoardIndicator` 统一控制。MLT-5020 无源蜂鸣器使用 TIM12_CH2 / PB15，计数时钟 1 MHz，谐振频率 4 kHz |

DMA 统一在全局 [dm_mc02.dts](../../../boards/damiao/dm_mc02/dm_mc02.dts) 声明；正式应用及 MC02 样例 overlay 不再重复分配或删除串口 DMA。角色只决定各口用途和波特率。

| 外设 | TX DMAMUX 通道 / 请求 | RX DMAMUX 通道 / 请求 |
| --- | --- | --- |
| SPI2 BMI088 | 2 / 2 | 1 / 1 |
| USART1 | 3 / 42 | 4 / 41 |
| USART2（RS485） | 11 / 44 | 8 / 43 |
| USART3（RS485） | 9 / 46 | 10 / 45 |
| UART5（DBUS） | 无 TX 引脚 | 6 / 65 |
| UART7 | 5 / 80 | 7 / 79 |
| USART10 | 12 / 119 | 13 / 118 |

六个板级硬件串口均配置了其已引出方向的 DMA，通道互不重复，剩余 0/14/15。UART5 仅有 RX；USB CDC ACM 属于 USB，不分配硬件 UART 的 DMA。配置 DMA 资源不意味着所有发送调用自动走 DMA：诊断 worker 现已改用 `uart_tx` 异步 DMA（2026-12-12 起），业务 `AsyncUart` 同样使用异步 DMA API。

DAPLink 目标连接尚未实查：当前候选是 UART7 PE8 TX 接 DAPLink RX，双方共地，电气形式和接头须与实际板卡一致。模式切换不依赖 RX 命令，因此无需为切换模式新增 PE7 RX 接线。若 DAPLink 实际接到别的 UART，先解决与业务口的冲突，再一次性修改对应共享 overlay；不要让不同阶段用不同接线。

正式云台的 `vision-uart` 使用 USB CDC ACM，UART7 由诊断独占。`referee-uart` 仅在底盘角色中绑定原生 USART10；云台裁判数据通过板间扩展 `0x0201` 接收，不占用云台 USART3，也不需要 TTL/RS485 转换。两块板都需烧录新应用；旧参考底盘不具备裁判原始帧转发能力。

## 诊断与声光

[gimbal.conf](gimbal.conf) 与 [chassis.conf](chassis.conf) 均设置 `CONFIG_SKYWALKER_VEHICLE_DIAGNOSTICS=y` 和 `CONFIG_SKYWALKER_SIRIN_LINK=y`。底盘另设 `CONFIG_SKYWALKER_SIRIN_LINK_CATALOG_CHASSIS=y`。同时启用模块不表示串口同时输出多种格式。

- UART7 固定为 **921600 8N1**。核对 [diagnostics_config.hpp](../../../include/robotics/vehicle/diagnostics_config.hpp) 和固件输出模式，主机使用匹配的日志终端、VOFA JustFloat 或 SirinLink V2 客户端，同一时间只开一个程序。
- Log 模式用于查询版本、初始化事件和状态变化。VOFA 模式下，正式云台为 schema 113（32 个 float），底盘为 schema 109（49 个 float）。SirinLink V2 使用对应板角色的通道目录。
- `base.conf` 关闭默认 UART 日志后台、console、shell 和启动 banner。诊断生产方非阻塞提交，发送线程独占 UART7。队列满时丢弃观测并计数，不改变运动授权。
- `BoardIndicator` 为开机音保留 450 ms，急停或初始化故障提示可抢占。灯光、鸣叫节拍与首查项见[板载声光诊断](../../../docs/guides/debugging.md)。

无效测量由有效位与 NaN 标识，未知年龄为 -1 ms；大序号和丢帧计数拆成高低 16 位，避免 float 精度损失。诊断初始化失败、系统致命故障或执行中止时，数据流可能停止，主机应保留采集时间，不能把停流解释为最后测量值仍有效。普通 RAM 记录在复位/重新烧录后丢失，切回日志固件不会恢复上次 VOFA 的历史故障；波形应由电脑保存。

## 参数与版本

[vehicle_calibration.hpp](../../../include/robotics/vehicle/vehicle_calibration.hpp) 定义 `VehicleCalibration` 和编译期校验。[profiles/sentry.hpp](../../../include/robotics/vehicle/profiles/sentry.hpp) 保存当前候选，[profiles/template_vehicle.hpp](../../../include/robotics/vehicle/profiles/template_vehicle.hpp) 提供确认项全关的模板。[active_vehicle.hpp](../../../include/robotics/vehicle/active_vehicle.hpp) 根据构建选择返回标定常量。`calibration.hpp` 保留兼容别名，各 `*_profile.hpp` 工厂将车型数据转换为模块配置。新增车型见[多车型标定指南](../../../docs/guides/vehicle-calibration.md)。

默认启动身份包含 `vehicle=sentry`、`hardware=mc02-installed-20261025-candidate` 和 `calibration=vehicle-20261025-unverified`。两板分别核对应用、角色、源码版本和这三个字段。更新车型后重建受影响的阶段和正式应用，旧固件及旧验收记录不会自动更新。

默认 sentry 的连接、IMU 安装、视觉执行、供球约束确认值为 true，功率模型为 false。热量与供球许可、功率实测和带载表现仍待单独核实。

## 2026-10-28 舵轮参考候选

`profiles/sentry.hpp` 的 `chassis.swerve_set` 默认选择 `LegacyCandidate`，另有参考工程 7c7e870 的 `Reference20261028Candidate`。轮位 ID 有历史核对记录，零位和方向仍待实测，详见[符号、单位及上车验收](../../../docs/dev/哨兵参考工程移植验收.md)。切换标定集不改变 CAN1/2/3 所有权。

> 正式云台通过参考 v4 `0x0404/32B` 向底盘发布板载 BMI088 载体航向，并单独启动 CAN3 外置头部 IMU。详见[当前双主控应用](../../../docs/applications/dual-controller.md)。
