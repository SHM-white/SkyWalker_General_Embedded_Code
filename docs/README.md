# SkyWalker 文档中心

这里按“**先看全局 → 再看核心机制 → 按模块查源码与 API → 上车调试与排障**”四条主线组织文档，同时提供面向 **开发者与 AI Agent 的代码速查表**，帮助在 1～2 跳内直达真实源码与配置。

## 文档全景地图

```mermaid
flowchart LR
    Start["文档中心<br/>docs/README.md"] --> Arch["1. 全局架构与运行流"]
    Start --> Mech["2. 核心机制与协议"]
    Start --> Mod["3. 模块与 API 手册"]
    Start --> Ops["4. 上车、标定与排障"]

    Arch --> A1["架构与构建<br/>getting-started/architecture.md"]
    Arch --> A2["双主控整车应用<br/>applications/dual-controller.md"]
    Arch --> A3["main() 与逐周期流程<br/>applications/main-loop-flow.md"]

    Mech --> M1["模块联动与控制逻辑<br/>applications/module-integration.md"]
    Mech --> M2["命令仲裁与授权门控<br/>modules/robotics/command-service.md"]
    Mech --> M3["电机持续控制与恢复<br/>guides/motor-workflow.md"]
    Mech --> M4["板间 v4 通信协议<br/>protocols/interboard-v4.md"]

    Mod --> D1["公共模块地图<br/>modules/README.md"]
    Mod --> D2["21 份独立 API 手册<br/>api/README.md"]
    Mod --> D3["调用示例手册<br/>modules/call-examples.md"]

    Ops --> O1["实车逐模块上车 (21 工程)<br/>samples/bringup/README.md"]
    Ops --> O2["多车型标定<br/>guides/vehicle-calibration.md"]
    Ops --> O3["声光与遥测诊断<br/>guides/debugging.md"]
    Ops --> O4["故障排查与 UART DMA<br/>guides/troubleshooting.md"]
```

## 1. 人类开发者按任务查阅

| 你现在想做什么 | 推荐阅读路线 |
| --- | --- |
| **首次搭建环境 / 换机器** | [预构建开发容器](getting-started/devcontainer.md) → [快速开始](getting-started/quickstart.md) → [板级支持](getting-started/boards.md) |
| **理清整车架构与双板分工** | [架构与构建](getting-started/architecture.md) → [双主控整车应用](applications/dual-controller.md) → [模块联动与控制逻辑](applications/module-integration.md) |
| **跟读 `main()` 和每个控制周期** | [双主控 main() 与控制循环](applications/main-loop-flow.md) → [云台 README](../applications/sentry_gimbal/README.md) / [底盘 README](../applications/sentry_chassis/README.md) |
| **调 DJI / 达妙电机与闭环** | [公共电机模型](modules/drivers/motor.md) → [DJI](modules/drivers/motor-dji.md) / [达妙](modules/drivers/motor-dm.md) → [电机控制器](modules/control/motor-control.md) → [电机工作链路](guides/motor-workflow.md) |
| **看遥控、视觉、导航与命令仲裁** | [通信模块](modules/communication/communication.md) → [命令来源与仲裁服务](modules/robotics/command-service.md) → [执行器与双 Yaw](modules/robotics/executors.md) |
| **对接另一套底盘或云台** | [板间 v4 协议](protocols/interboard-v4.md) → [板间传输后端](modules/communication/interboard-transports.md) → [无输出板间观察](../samples/bringup/gimbal_link_observe/README.md) |
| **切换车型或修改机械/PID 标定** | [多车型标定与配置选择](guides/vehicle-calibration.md) → [共享实车配置](../config/vehicle/installed/README.md) |
| **实车分阶段上车测试** | [21 个独立上车入口](../samples/bringup/README.md) → [样例索引](getting-started/samples.md) |
| **查声光报错、VOFA / SirinLink 曲线** | [声光与遥测诊断](guides/debugging.md) → [故障排查](guides/troubleshooting.md) → [UART DMA 专项](guides/uart-dma.md) |
| **直接查函数签名与生命周期** | [独立 Markdown API 手册](api/README.md) · [在线架构浏览器](architecture-browser/README.md) |

## 2. Agent 与开发者代码速查索引（Source of Truth）

在定位源码或规划修改时，优先直接核对下表中的**权威源码与配置文件**，避免被 `docs/dev/` 中的历史方案误导：

| 问题域 / 任务 | 权威源码与配置路径 | 对应主线文档 |
| --- | --- | --- |
| 云台主循环、模式切换、视觉接管、双 Yaw 分配 | `applications/sentry_gimbal/src/gimbal_app.{hpp,cpp}`、`head_imu_tracker.{hpp,cpp}` | [main() 控制循环](applications/main-loop-flow.md) · [云台应用](../applications/sentry_gimbal/README.md) |
| 底盘主循环、四舵轮、大 Yaw 航向跟随、裁判转发 | `applications/sentry_chassis/src/chassis_app.{hpp,cpp}`、`chassis_telemetry.{hpp,cpp}` | [main() 控制循环](applications/main-loop-flow.md) · [底盘应用](../applications/sentry_chassis/README.md) |
| 实车串口速率、CAN/UART 设备树别名、诊断开关 | `config/vehicle/installed/{common,gimbal,chassis}.overlay`、`{base,gimbal,chassis}.conf` | [共享实车配置](../config/vehicle/installed/README.md) |
| 车型切换、电机 ID、方向、零点、PID 与限幅 | `include/robotics/vehicle/active_vehicle.hpp`、`calibration.hpp`、`profiles/sentry.hpp` | [多车型标定](guides/vehicle-calibration.md) |
| 命令源注册、外部门控 revision、后台仲裁 | `include/robotics/command/`、`lib/robotics/command*.cpp` | [命令来源与仲裁](modules/robotics/command-service.md) · [命令 API](api/command.md) |
| 双 Yaw 分配、惯性云台、舵轮、发射执行器 | `include/robotics/{gimbal,chassis,shooter,execution}/`、`lib/robotics/` | [机构执行器](modules/robotics/executors.md) · [持续控制与恢复](modules/robotics/command-recovery.md) |
| 统一电机模型、CanBus 异步收发、DJI / 达妙协议 | `include/drivers/motor/`、`drivers/motor/` | [公共电机模型](modules/drivers/motor.md) · [电机工作链路](guides/motor-workflow.md) |
| 纯 C PID/前馈/斜坡、Kalman/EKF、速度/位置环 | `include/control/`、`lib/control/`、`lib/matrix/` | [控制算法](modules/control/algorithms.md) · [Kalman 与矩阵](modules/drivers/kalman-matrix.md) |
| 板载 BMI088、CAN3 外置头部 IMU、温控 | `include/drivers/imu/`、`drivers/imu/` | [IMU 模块](modules/drivers/imu.md) · [IMU API](api/imu.md) |
| 板间 v4 协议编解码、Boot ID、0x0201 裁判分片 | `include/communication/interboard/`、`lib/communication/interboard/` | [板间 v4 协议](protocols/interboard-v4.md) · [板间 API](api/interboard.md) |
| 视觉 AB 协议、DR16 遥控、裁判解析、AsyncUart | `include/communication/`、`lib/communication/` | [通信模块](modules/communication/communication.md) · [视觉模块](modules/communication/vision.md) |
| WS2812 状态灯、蜂鸣器、`BoardIndicator`、VOFA/SirinLink | `drivers/{led,buzzer}/`、`include/robotics/vehicle/diagnostics*` | [声光与遥测诊断](guides/debugging.md) · [遥测 API](api/telemetry.md) |

### 关键运行时不变量（改代码前必看）

- **节拍与周期**：云台 `GimbalApp` 主循环 **1 ms (1 kHz)**，板间控制发送 **2 ms (500 Hz)**；底盘 `ChassisApp` 主循环 **2 ms (500 Hz)**；均使用 `core::PeriodicLoop` 绝对节拍。
- **先快照后取时**：每周期必须先读取全部异步快照，再调用 `loop.beginCycle(...)` 获取校验时刻，防止高优先级工作线程写入“未来时间戳”。
- **零堆与非缓存 DMA**：应用配置 `CONFIG_HEAP_MEM_POOL_SIZE=0`，所有对象静态构造；STM32H7 硬件 UART 的 `AsyncUart::DmaBuffers` 必须单独加 `__nocache`。
- **单总线单提交**：一条物理 CAN 只创建一个 `CanBus`，所有轴 `update()` 后由应用主线程每周期统一 `commit()` 一次；执行器不持有总线也不调用 `commit()`。
- **不刷新原始时间戳**：快照读取、板间重发与 CAN 提交均不延长遥控/视觉/裁判原始生产时间。

## 3. 按层次完整目录

### 入门与工程构建

- [预构建开发容器](getting-started/devcontainer.md)：拉取已配置好的 SDK / west 环境。
- [快速开始](getting-started/quickstart.md)：west workspace 初始化、编译与烧录。
- [架构与构建](getting-started/architecture.md)：五层软件架构、Kconfig 能力树、数据与线程边界。
- [板级支持](getting-started/boards.md)：`dm_mc02/stm32h723xx`、`rm_typec` 外设与烧录配置。
- [样例索引](getting-started/samples.md)：独立可构建样例与硬件前提。

### 整机应用与协议

- [双主控整车应用](applications/dual-controller.md)：两板物理总线拓扑、跨板时序与构建命令。
- [双主控 main() 与控制循环](applications/main-loop-flow.md)：`GimbalApp`（9 阶段）与 `ChassisApp`（6 阶段）完整启动与逐周期流程图。
- [模块联动与控制逻辑](applications/module-integration.md)：双 Yaw 协同分配、云台系→车体系坐标换系、配置与诊断边界。
- [板间 v4 协议](protocols/interboard-v4.md)：帧格式、消息 ID、Boot ID 会话绑定与 `0x0201` 裁判原始帧分片。

### 可复用模块与 API

- [公共模块地图](modules/README.md)：模块依赖图与源码/样例映射。
- [独立 Markdown 接口参考](api/README.md)：21 个模块的签名、参数、错误码与生命周期手册。
- [封装模块调用示例](modules/call-examples.md)：初始化、快照、周期更新与错误路径范例。
- **驱动与控制**：[公共电机模型](modules/drivers/motor.md) · [DJI 电机](modules/drivers/motor-dji.md) · [达妙电机](modules/drivers/motor-dm.md) · [IMU](modules/drivers/imu.md) · [Kalman 与矩阵](modules/drivers/kalman-matrix.md) · [纯 C 控制算法](modules/control/algorithms.md) · [电机控制器](modules/control/motor-control.md)
- **通信与机器人**：[通信层总览](modules/communication/communication.md) · [板间传输后端](modules/communication/interboard-transports.md) · [视觉与 AB 协议](modules/communication/vision.md) · [命令来源与仲裁服务](modules/robotics/command-service.md) · [机器人算法总览](modules/robotics/robotics.md) · [机构执行器](modules/robotics/executors.md) · [持续控制与独立恢复](modules/robotics/command-recovery.md)

### 调试、标定与维护

- [电机持续控制工作流](guides/motor-workflow.md) · [旧版电机 API 迁移](guides/motor-migration.md)
- [多车型标定与配置选择](guides/vehicle-calibration.md)
- [声光诊断与遥测观测](guides/debugging.md) · [故障排查](guides/troubleshooting.md) · [STM32 UART DMA nocache 说明](guides/uart-dma.md)
- [架构浏览器说明](architecture-browser/README.md) · [文档同步维护清单](maintenance.md) · [开发专题归档（非现行契约）](dev/README.md)
