# MC02 实车共享配置基线

正式应用的载体航向使用参考 v4 `0x0404`；外置头部 IMU 提供视觉参考。资源与现场验收要求见[双主控应用](../../../docs/applications/dual-controller.md)及[板间 v4 契约](../../../docs/protocols/interboard-v4.md)。

配置文档初始日期：2026-10-25；本页主要资源按 2026-11-15 的 `dd3f673` 源码整理。此目录固定新 [独立上车工程](../../../samples/bringup/README.md) 和两个最终应用的板级资源、系统输出策略与驱动后端。当前内容依据仓库已有接线配置收敛，尚未实查 DAPLink 接线或完成实板验证。

每个工程的 `app.overlay` 只包含对应 `gimbal.overlay` 或 `chassis.overlay`；构建文件固定引用 `base.conf`、板级 conf 与工程本地 `prj.conf`。本地工程只选择所需模块能力，使用自己的 `main.cpp` 装配对象、启动接收器和执行控制循环。物理设备声明不意味着每个工程都会创建或使能该设备的执行器。

## 资源所有权

| 板卡 | 设备 | 代码基线与所有者 |
| --- | --- | --- |
| 云台 | UART5 / DBUS | DR16 遥控，保留板上电气通路 |
| 云台 | USART10 | 板间 UART，PE3 TX / PE2 RX，460800 8N1；DMAMUX 通道 12/13，TX/RX 请求 119/118 |
| 云台 | UART7 | `diagnostic-uart`，PE8 TX / PE7 RX，921600 8N1；全局配置 TX/RX DMA 5/7，由诊断 worker 单独发送 |
| 云台 | CAN1 / CAN2 | 小 Yaw / Pitch 电机 |
| 云台 | CAN3 | 外置头部 DM IMU（1 Mbps、主动四元数）；正式云台实例化该来源，板载 SPI BMI088 为载体航向来源 |
| 云台 | PC15 | 外部 5 V 供电使能，启动时启用；仍须核对实物供电 |
| 底盘 | CAN1 / CAN2 / CAN3 | 四舵向 / 四轮驱 / 大 Yaw，分别只有一个 CAN 所有者 |
| 底盘 | USART1 | 板间 UART，460800 8N1；沿用板级 DMA 通道 3/4 |
| 底盘 | UART7 | 与云台相同的单口诊断配置，保留全局 DMA 5/7 |
| 底盘 | USART10 | 原生 TTL 裁判输入，PE2 RX / PE3 TX，115200 8N1，DMA 12/13；经板间转发至云台 |
| 云台 | USART1 | 导航 RX / 裁判转发 TX，PA10 / PA9，115200 8N1，DMA 3/4 |
| 云台 | USB CDC ACM | AB 自瞄目标接收，USB 通道不使用 UART DMA |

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

## 单变量选择日志或 VOFA

先启用 `CONFIG_SKYWALKER_VEHICLE_DIAGNOSTICS`（当前 `gimbal.conf` 启用、`base.conf` 关闭，底盘未覆盖）；输出选择位于 [diagnostics_config.hpp](../../../include/robotics/vehicle/diagnostics_config.hpp)：

```cpp
inline constexpr DiagnosticOutput diagnostic_output = DiagnosticOutput::Vofa;
```

选择 `DiagnosticOutput::Log` 或 `DiagnosticOutput::Vofa` 后，用原工程命令重新编译和烧录；如果工程尚未启用诊断，也需要在工程配置中启用该 Kconfig。模式编入二进制并在本次运行期间固定，复位继续使用该固件模式。电脑端同一时刻只让串口终端或 VOFA 中一个程序占用 DAPLink COM 口，波特率统一为 921600（可用 115200 作为降级）。

`base.conf` 关闭串口日志后台、console、shell 和启动 banner，启用专用日志后台。Log 模式把 `LOG_*` 与接入 Zephyr 日志的 `printk` 文本送入同一输出队列；Vofa 模式从初始化阶段丢弃这些文本，只发送 JustFloat，不因普通错误自动切回日志。以后新增错误路径也应使用这个输出策略，不能直接向 UART7 调用文本发送函数。

诊断队列固定为 16 项，每项报文缓冲 208 字节（扩展帧 200 字节，文本行缓冲 192 字节），生产方通过 `K_NO_WAIT` 提交。队列满或数据过长时丢弃观测并累计丢帧数，不阻塞控制线程。唯一诊断 worker 从队列读取后向 UART7 发送；日志、状态、波形不分别抢占串口。设备不可用时计数丢弃，也不改变电机授权或目标。VOFA 状态按 20 ms 预算提交，日志状态通常为 1 Hz，原因变化单独报告；共享通道、布局版本和单位见 [上车说明](../../../samples/bringup/README.md)。

无效测量由有效位与 NaN 标识，未知年龄为 -1 ms；大序号和丢帧计数拆成高低 16 位，避免 float 精度损失。诊断初始化失败、系统致命故障或执行中止时，数据流可能停止，主机应保留采集时间，不能把停流解释为最后测量值仍有效。普通 RAM 记录在复位/重新烧录后丢失，切回日志固件不会恢复上次 VOFA 的历史故障；波形应由电脑保存。

## 参数与版本

标定数据在 [calibration.hpp](../../../include/robotics/vehicle/calibration.hpp)，硬件/PID/控制策略由同目录的 `gimbal_profile.hpp`、`manual_profile.hpp`、`chassis_profile.hpp`、`swerve_profile.hpp` 和 `big_yaw_profile.hpp` 提供；这些都是无副作用配置，不隐藏静态电机、线程、总线提交或入口循环。

[diagnostics_config.hpp](../../../include/robotics/vehicle/diagnostics_config.hpp) 当前候选标识为硬件 `mc02-installed-20261025-candidate`、标定 `vehicle-20261025-unverified`；协议固定 v4。启动身份还包含应用、板角色和源码版本，便于区分本地未提交修改。配置修改后重建所有受影响阶段和最终应用；已烧录固件及旧通过记录不会自动更新。

中央确认标志当前保留连接、IMU 安装、发射约束为 true，功率模型为 false。它们是当前代码配置，不能代替现场核对。阶段工程只应使能其明确负责的机构；正式云台启用导航和视觉接收并装配发射执行器；热量与发射许可输入、功率实测和有载发射仍需单独核实与验收。

## 2026-10-28 舵轮参考候选

`calibration.hpp::swerve_calibration_set` 可选择旧候选或参考工程 7c7e870 的候选，默认仍保留旧值。
参考的轮位 ID 已核对，零位和方向尚未在本工程重新实测；详见
[符号、单位及上车验收](../../../docs/dev/哨兵参考工程移植验收.md)。默认新增最终舵角联锁和 cos³ 驱动补偿，
不改变 CAN1/2/3 所有权或功率标定状态。

> 正式云台通过参考 v4 `0x0404/32B` 向底盘发布板载 BMI088 载体航向，并单独启动 CAN3 外置头部 IMU。详见[当前双主控应用](../../../docs/applications/dual-controller.md)。
