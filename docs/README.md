# SkyWalker 文档中心

文档按当前源码边界组织：工程与板级入口、可复用模块、跨模块工作流、整机应用。旧的 docs/01…19 文件名保留为迁移提示；正文以本目录链接指向的新页面为准。设计记录和待实施方案仍放在 dev/，不能当作当前 API 契约。

正式应用由云台 `GimbalApp` 和底盘 `ChassisApp` 分别装配。两板共享车型标定和声光诊断，接线、授权条件与未验收项见[双主控应用](applications/dual-controller.md)。**27 项编译成功仅为 2026-10-25 旧基线记录**。本次文档更新未运行构建、测试、烧录或实板验证。

## 按任务开始

| 目标 | 阅读路线 |
|---|---|
| 换设备 / VS Code 容器 | [预构建开发容器](getting-started/devcontainer.md)：SDK/west 预初始化，C/C++ 固定 1.17.4 |
| 首次构建和烧录 | [快速开始](getting-started/quickstart.md) → [板级支持](getting-started/boards.md) → [样例索引](getting-started/samples.md) |
| 当前实车逐模块上车 | [独立上车入口表](../samples/bringup/README.md) → [共享实车配置](../config/vehicle/installed/README.md) → [诊断与观测](guides/debugging.md) |
| 对接另一套底盘 / 云台 | [板间 v4 字节与物理量契约](protocols/interboard-v4.md) → [无输出板间观察](../samples/bringup/gimbal_link_observe/README.md) |
| 直接查接口，不开服务 | [独立 Markdown 接口参考](api/README.md)；签名、参数、示例和时序均可直接阅读 |
| 理解源码分层 | [架构与构建](getting-started/architecture.md) → [模块目录](modules/README.md) |
| 控制 DJI / 达妙电机 | [公共电机模型](modules/drivers/motor.md) → [DJI](modules/drivers/motor-dji.md) / [达妙](modules/drivers/motor-dm.md) → [控制器](modules/control/motor-control.md) → [工作流](guides/motor-workflow.md)；旧代码见[迁移](guides/motor-migration.md) |
| 读取 IMU 或姿态 | [IMU](modules/drivers/imu.md) → [Kalman 与矩阵](modules/drivers/kalman-matrix.md) → [双 IMU 样例](../samples/imu/dual_imu/README.md) |
| 接收遥控、裁判或板间消息 | [通信模块](modules/communication/communication.md) → [调用示例](modules/call-examples.md) |
| 从命令走到云台或底盘 | [命令来源服务](modules/robotics/command-service.md) → [机器人模块](modules/robotics/robotics.md) → [模块联动](applications/module-integration.md) |
| 跟读 main()、定位某一控制周期 | [双板启动与主循环流程图](applications/main-loop-flow.md) → [声光诊断与观测](guides/debugging.md) |
| 切换车型或新增标定 | [多车型标定与配置选择](guides/vehicle-calibration.md) → [共享硬件配置](../config/vehicle/installed/README.md) |
| 配置双主控应用 | [双主控应用](applications/dual-controller.md) → [板间参考 v4](protocols/interboard-v4.md) → [模块联动](applications/module-integration.md) |
| 查现场问题 | [调试与观测](guides/debugging.md) → [故障排查](guides/troubleshooting.md)；UART DMA 专项见 [说明](guides/uart-dma.md) |

## 接口与维护

- [独立接口参考](api/README.md)：21 个模块的契约、参数、错误、生命周期和示例；浏览器模块页读取同一 Markdown。多函数声明已按行拆分，完整签名直接在 VS Code 或 GitHub 中可读。
- [在线阅读器](architecture-browser/README.md#阅读器与手机端)：Qt 手册式标题层级、C/C++ 着色、手机目录与宽表格独立横向滚动。右上角可切换深色/浅色/跟随系统，并统一控制全部代码块的横向滚动或自动换行。
- [移动端架构图和提交历史](architecture-browser/README.md#外观代码布局与移动端关系图)：手机优先显示关系文字与纵向调用链；文档更新记录由 Git 自动筛选，不再人工编写。
- [文档同步清单](maintenance.md)：按源码变更定位文档，每次更新逐项完成接口、工作流、应用、图与发布。
- [电机迁移](guides/motor-migration.md)：持续目标、逐轴自动恢复、取消 / 执行代次与旧 API 替换。

## 按源码层查找

### 工程与板级

- [快速开始](getting-started/quickstart.md)：west workspace、构建、烧录与第一次上电。
- [架构与构建](getting-started/architecture.md)：module、Kconfig/CMake、线程与消息边界。
- [板级支持](getting-started/boards.md)：MC02、RoboMaster Type-C C 板与设备树。
- [样例索引](getting-started/samples.md)：独立构建项目及硬件前提。

### 可复用模块

| 源码区域 | 文档 | 核心调用对象 |
|---|---|---|
| drivers/motor | [DJI](modules/drivers/motor-dji.md)、[达妙](modules/drivers/motor-dm.md) | Motor、Group、CanBus |
| drivers/imu | [IMU](modules/drivers/imu.md) | ImuSource、ImuReceiver |
| lib/control、lib/matrix | [控制算法](modules/control/algorithms.md)、[电机控制器](modules/control/motor-control.md)、[Kalman 与矩阵](modules/drivers/kalman-matrix.md) | C PID、KalmanFilter、QuaternionEkf、VelocityMotor、PositionMotor |
| lib/communication | [UART、遥控、裁判、板间](modules/communication/communication.md)、[视觉](modules/communication/vision.md) | AsyncUart、RemoteReceiver、RefereeReceiver、InterBoardEndpoint、VisionReceiver |
| lib/robotics | [命令来源服务](modules/robotics/command-service.md)、[云台与舵轮](modules/robotics/robotics.md)、[机构执行器](modules/robotics/executors.md)、[恢复](modules/robotics/command-recovery.md) | CommandManager、CommandArbiter、GimbalExecutor、ChassisExecutor、BigYawExecutor、ShooterExecutor |
| 所有封装对象 | [调用示例手册](modules/call-examples.md) | 初始化、快照、周期更新与错误路径 |

### 工作流与应用

- [电机公共模型](modules/drivers/motor.md)：运行意图、命令 / 参考代次、停止进度、共享帧与独立恢复。
- [电机端到端链路](guides/motor-workflow.md)：反馈、控制目标、总线提交、停机与恢复。
- [模块联动](applications/module-integration.md)：遥控到云台、双主控到舵轮底盘。
- [双主控应用](applications/dual-controller.md)：应用线程、默认阻断和硬件配置。
- [调试](guides/debugging.md)、[故障排查](guides/troubleshooting.md)、[UART DMA 缓冲](guides/uart-dma.md)。

## 资料、交互图和开发记录

- datasheets/ 保存电机、传感器、裁判系统和开发板 PDF；下载索引见 [DOWNLOAD_LINKS.txt](datasheets/DOWNLOAD_LINKS.txt)。
- [架构与接口浏览器](architecture-browser/README.md) 提供当前双主控架构、最终上车蓝图、可点击模块关系、接口契约、调用示例和端到端链路；支持在页面内阅读本目录的 Markdown 正文及本地源码。运行 `bash docs/architecture-browser/run.sh`，打开脚本打印的地址。
- [开发专题索引](dev/README.md) 收录设计方案、分析与待实施记录；以模块文档和源码判断当前状态。
- `samples/bringup/` 是共享实车配置的固定上车入口；`applications/sentry_*` 各自装配对应控制器。其他 `samples/` 保留教学与历史台架用法，接线及输出路径以各自 README 为准。
- 共享接线、驱动后端与串口所有权见 [installed 配置](../config/vehicle/installed/README.md)；协议唯一规范入口为 [interboard-v4.md](protocols/interboard-v4.md)。视觉、功率实测与有载发射的接入状态单独登记。

> 独立示例与正式固件的装配不同；当前正式入口、诊断布局与实车参数优先查看各应用 README 和源码。
