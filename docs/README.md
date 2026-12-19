# SkyWalker 文档中心

> **定位**：按工程任务找主线手册，按运行现象跳到负责该行为的源码。  
> **权威源码**：[应用入口](../applications/) · [实车配置](../config/vehicle/installed/) · [公共接口](../include/) · [实现](../lib/)  
> **关键参数 / 不变量**：云台 1 ms，底盘 2 ms，板间按消息独立调度。现行行为以目标配置和源码为准。

**主线文档**覆盖入门、应用、协议、模块、API 和调试。[docs/dev 历史设计档案](dev/README.md)保留方案、调参和排障过程，查当前参数、接口和行为请从下表进入源码。

## 按任务选路线

```mermaid
flowchart LR
    A["现在想解决什么？"] --> B["首次上手"]
    A --> C["读懂运行流程"]
    A --> D["定位接口或改动"]
    A --> E["实车排障"]
    B --> F["环境 → 板卡 → 无电机样例"]
    C --> G["双主控 → 主循环 → 模块联动"]
    D --> H["权威源码速查 → 模块 → API"]
    E --> I["声光 → 两板通道 → 协议时效"]
```

| 任务 | 推荐阅读顺序 |
| --- | --- |
| 换机器或首次烧录 | [开发容器](getting-started/devcontainer.md) → [快速开始](getting-started/quickstart.md) → [板级支持](getting-started/boards.md) |
| 找合适的样例 | [样例索引](getting-started/samples.md) → [21 个固定上车工程](../samples/bringup/README.md) |
| 读懂整车 | [架构与构建](getting-started/architecture.md) → [双主控应用](applications/dual-controller.md) → [主循环与告警](applications/main-loop-flow.md) → [模块联动](applications/module-integration.md) |
| 接入另一块控制板 | [板间 v4](protocols/interboard-v4.md) → [传输后端](modules/communication/interboard-transports.md) → [无输出观察](../samples/bringup/gimbal_link_observe/README.md) |
| 查拨杆或遥测 | [云台模式与 32 路响应](../applications/sentry_gimbal/README.md) · [底盘 49 路与停机原因](../applications/sentry_chassis/README.md) |
| 换车型或外设 | [车型标定](guides/vehicle-calibration.md) → [实车资源与 DMAMUX](../config/vehicle/installed/README.md) |
| 现场异常 | [声光与遥测](guides/debugging.md) → [故障排查](guides/troubleshooting.md) → [UART DMA](guides/uart-dma.md) |

## AI Agent 与开发者权威源码速查

下表链接直达公共声明、配置和实现。先选问题所属行，再对照调用方确认实际启用的分支。

| 要定位的行为 | 声明或配置 | 运行实现与关键约束 |
| --- | --- | --- |
| 云台启动、九步循环 | [gimbal_app.hpp](../applications/sentry_gimbal/src/gimbal_app.hpp) | [gimbal_app.cpp](../applications/sentry_gimbal/src/gimbal_app.cpp)，1 kHz，板间控制提交 2 ms |
| 底盘启动、六步循环 | [chassis_app.hpp](../applications/sentry_chassis/src/chassis_app.hpp) | [chassis_app.cpp](../applications/sentry_chassis/src/chassis_app.cpp)，500 Hz，轮组和大 Yaw 独立执行 |
| 角色与引脚 | [dm_mc02.dts](../boards/damiao/dm_mc02/dm_mc02.dts) · [common.overlay](../config/vehicle/installed/common.overlay) | [gimbal.overlay](../config/vehicle/installed/gimbal.overlay) · [chassis.overlay](../config/vehicle/installed/chassis.overlay)，两板 USART1 与 USART10 分工不同 |
| 构建开关 | [drivers/Kconfig](../drivers/Kconfig) · [lib/Kconfig](../lib/Kconfig) | [base.conf](../config/vehicle/installed/base.conf) → 角色 conf → [云台 prj.conf](../applications/sentry_gimbal/prj.conf) 或 [底盘 prj.conf](../applications/sentry_chassis/prj.conf) |
| 车型、零点和方向 | [vehicle_calibration.hpp](../include/robotics/vehicle/vehicle_calibration.hpp) · [active_vehicle.hpp](../include/robotics/vehicle/active_vehicle.hpp) | [profiles/sentry.hpp](../include/robotics/vehicle/profiles/sentry.hpp) 给出实际默认值，区分轮位数组与 ID 顺序 |
| 解锁、RC 丢失 | [rc_control_adapter.hpp](../include/robotics/command/rc_control_adapter.hpp) · [startup_action.hpp](../include/robotics/vehicle/startup_action.hpp) | [GimbalApp 构造与授权](../applications/sentry_gimbal/src/gimbal_app.cpp)，正式配置默认自主，手动与导航失联处理不同 |
| 多源仲裁 | [command_manager.hpp](../include/robotics/command/command_manager.hpp) · [command_arbiter.hpp](../include/robotics/command/command_arbiter.hpp) | [command_manager.cpp](../lib/robotics/command_manager.cpp) 默认 10 ms，[command.cpp](../lib/robotics/command.cpp) 决定视觉、扫描和机构请求 |
| 头部与载体 IMU | [gimbal_profile.hpp](../include/robotics/vehicle/gimbal_profile.hpp) · [IMU 驱动](../drivers/imu/) | [head_imu_tracker.cpp](../applications/sentry_gimbal/src/head_imu_tracker.cpp) 检查 20 ms 头部样本，载体另走 `0x0404` |
| 双 Yaw 与头部控制 | [manual_profile.hpp](../include/robotics/vehicle/manual_profile.hpp) | [dual_yaw_motion_allocator.cpp](../lib/robotics/dual_yaw_motion_allocator.cpp) → [head_imu_vision_controller.cpp](../lib/robotics/head_imu_vision_controller.cpp) |
| 大 Yaw 世界跟随 | [big_yaw_profile.hpp](../include/robotics/vehicle/big_yaw_profile.hpp) · [motion_profile.hpp](../include/robotics/vehicle/motion_profile.hpp) | [big_yaw_heading_follower.cpp](../lib/robotics/big_yaw_heading_follower.cpp) → [big_yaw_executor.cpp](../lib/robotics/big_yaw_executor.cpp)，世界意图转关节速度 |
| 坐标与舵轮 | [reference_v4_motion.hpp](../include/robotics/chassis/reference_v4_motion.hpp) · [chassis_profile.hpp](../include/robotics/vehicle/chassis_profile.hpp) | [chassis_executor.cpp](../lib/robotics/chassis_executor.cpp) → [swerve.cpp](../lib/robotics/swerve.cpp)，展开角过期清平移 |
| 供球 | [shooter_profile.hpp](../include/robotics/vehicle/shooter_profile.hpp) | [shooter_executor.cpp](../lib/robotics/shooter_executor.cpp)，与小 Yaw 共用 CAN1 |
| 电机和 CAN | [motor.hpp](../include/drivers/motor/motor.hpp) · [can_bus.hpp](../include/drivers/motor/can_bus.hpp) | [motor.cpp](../drivers/motor/motor.cpp) 管型号、ID 和轴状态，[can_bus.cpp](../drivers/motor/can_bus.cpp) 管总线提交和收发 |
| 板间 v4 | [interboard_protocol.hpp](../include/communication/interboard/interboard_protocol.hpp) · [interboard_endpoint.hpp](../include/communication/interboard/interboard_endpoint.hpp) | [parser](../lib/communication/interboard_parser.cpp) → [codec](../lib/communication/interboard_codec.cpp) 与 [link](../lib/communication/interboard_link.cpp) → [endpoint](../lib/communication/interboard_endpoint.cpp) |
| 电机位图与裁判分片 | [interboard.hpp](../include/robotics/messages/interboard.hpp) · [receiver_sources.hpp](../include/robotics/command/receiver_sources.hpp) | `0x0501` 两个 u32LE，`0x0201` 每片最多 100 B，由 [receiver_sources.cpp](../lib/robotics/receiver_sources.cpp) 恢复源时间 |
| 诊断与提示 | [diagnostics_config.hpp](../include/robotics/vehicle/diagnostics_config.hpp) · [board_indicator.hpp](../include/robotics/vehicle/board_indicator.hpp) | [vehicle_diagnostics.cpp](../lib/robotics/vehicle_diagnostics.cpp) 管 UART7 模式，字段见[云台遥测](../applications/sentry_gimbal/src/gimbal_telemetry.cpp)与[底盘遥测](../applications/sentry_chassis/src/chassis_telemetry.cpp) |

查板间实现可直接搜索 `lib/communication/interboard_*.cpp`。控制与大 Yaw 反馈按 2 ms 调度，底盘摘要 20 ms，心跳与电机状态 50 ms。UART7 的默认 20 ms 诊断采样独立于这些节拍。

### 改代码前必查

- [ ] **目标**。确认应用、板卡、角色 overlay、conf 合并顺序和当前车型。对照生成的 `zephyr.dts` 与 `.config`。
- [ ] **所有权**。哪个线程拥有输入、执行器和输出口？每条电机 CAN 只建一个 CanBus，同轮暂存完成后提交一次。
- [ ] **时间**。先读快照再 `beginCycle()`。区分 µs 与 ms、源年龄与接收年龄、帧序号与生产序号。
- [ ] **授权**。检查 session、revision、模式、Boot ID、输入过期和对端重启。单轴故障独立恢复，不能给旧命令续期。
- [ ] **单位**。标注方向、零点、传动比、世界系与关节系，区分 DJI 电流 A 和 MIT 力矩 N·m。
- [ ] **内存和观测**。正式应用系统堆池为 0，长寿命对象静态持有，H7 UART DMA 缓冲单独 `__nocache`。确认诊断 schema 与主机一致。

## 模块、API 与维护

| 类别 | 参考 |
| --- | --- |
| 接口入口 | [模块地图](modules/README.md) · [API 手册](api/README.md) · [调用示例](modules/call-examples.md) |
| 电机 | [公共模型](modules/drivers/motor.md) · [DJI](modules/drivers/motor-dji.md) · [达妙](modules/drivers/motor-dm.md) · [工作链路](guides/motor-workflow.md) · [API 迁移](guides/motor-migration.md) |
| 感知与算法 | [IMU](modules/drivers/imu.md) · [Kalman 与矩阵](modules/drivers/kalman-matrix.md) · [控制算法](modules/control/algorithms.md) · [电机控制器](modules/control/motor-control.md) |
| 通信 | [通信层](modules/communication/communication.md) · [视觉 AB](modules/communication/vision.md) · [板间 API](api/interboard.md) · [遥测 API](api/telemetry.md) |
| 机器人 | [算法总览](modules/robotics/robotics.md) · [命令服务](modules/robotics/command-service.md) · [执行器](modules/robotics/executors.md) · [独立恢复](modules/robotics/command-recovery.md) |
| 维护 | [测试说明](../tests/README.md) · [文档同步清单](maintenance.md) · [硬件手册清单](datasheets/DOWNLOAD_LINKS.txt) |

## 离线阅读

在仓库根目录运行以下命令，打开终端给出的本地地址（默认端口 4173）。[架构浏览器](architecture-browser/README.md)从当前工作区读取文档与源码，使用本地资源原生渲染 Markdown 中的 Mermaid 图。按 Ctrl+C 停止。

```bash
bash docs/architecture-browser/run.sh
```
