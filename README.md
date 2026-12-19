# SkyWalker 机器人电控框架

> **定位**：从无电机样例入门，沿同一套接口读懂双主控整车固件。  
> **权威源码**：[应用](applications/) · [硬件配置](config/vehicle/installed/) · [车型标定](include/robotics/vehicle/) · [公共库](lib/)  
> **关键参数 / 不变量**：云台 1 kHz，底盘 500 Hz，板间 v4 1 Mbps，每条电机 CAN 每轮提交一次。

SkyWalker 是面向移动机器人教学与竞赛开发的 Zephyr RTOS 模块。用 C++20 和 C 把传感器、CAN 电机、多源命令与控制算法接到两块 MC02 上，协同驱动双 Yaw 云台、四舵轮底盘和软球供球机构。你可以从一条波形开始，逐步跟到整车的每个控制周期。

## 整车一图

```mermaid
flowchart TD
    R["DR16 · UART5 100000 8E1"] --> G["云台 GimbalApp · 1 kHz<br/>CommandManager 与双 Yaw 分配"]
    N["导航 · USART1 921600"] <--> G
    V["视觉 AB · USB CDC ACM"] <--> G
    H["CAN3 头部 IMU + SPI2 载体 BMI088"] --> G
    G --> A["CAN1 · GM6020 小 Yaw<br/>M3508×2 摩擦轮 + M2006 拨盘"]
    G --> P["CAN2 · J4310 Pitch"]
    G <-->|"v4 · USART10 ↔ USART1 · 1 Mbps"| C["底盘 ChassisApp · 500 Hz<br/>平移换系与世界航向跟随"]
    F["裁判 · USART10 115200"] --> C
    I["SPI2 车体 BMI088"] --> C
    C --> S["CAN1 · GM6020×4 舵向"]
    C --> W["CAN2 · M3508×4 轮驱"]
    C --> Y["CAN3 · J4310 大 Yaw"]
```

两板独立使用 UART7 921600 8N1 诊断。云台下发行走、大 Yaw 世界速率和载体航向，底盘回传执行反馈与裁判分片，双方交换心跳和电机在线位。查看[双板时序](docs/applications/dual-controller.md)或[协议字节表](docs/protocols/interboard-v4.md)。

## 三步跑起来

1. **准备环境**。按[开发容器](docs/getting-started/devcontainer.md)打开项目，或按[快速开始](docs/getting-started/quickstart.md)初始化 west 工作区。以下命令从仓库根目录执行。
2. **构建无电机样例**。运行 `west build -p -b dm_mc02/stm32h723xx -d build/control samples/control`。
3. **烧录并观察**。隔离动力、接好[调试探针](docs/getting-started/boards.md)，运行 `west flash -d build/control`。从样例 console 查找 `control sample passed`，再选[下一个样例](docs/getting-started/samples.md)。

## 按任务阅读

| 你想做什么 | 路线 |
| --- | --- |
| 第一次读工程 | [五层架构](docs/getting-started/architecture.md) → [双主控](docs/applications/dual-controller.md) → [主循环](docs/applications/main-loop-flow.md) |
| 上车或排故 | [21 个固定工程](samples/bringup/README.md) → [车型标定](docs/guides/vehicle-calibration.md) → [声光与遥测](docs/guides/debugging.md) → [排障](docs/guides/troubleshooting.md) |
| 读控制逻辑 | [命令仲裁](docs/modules/robotics/command-service.md) → [双 Yaw 和坐标变换](docs/applications/module-integration.md) → [电机工作链路](docs/guides/motor-workflow.md) |
| 开发者与 AI Agent 定位改动 | [文档中心与权威源码速查](docs/README.md) → [模块地图](docs/modules/README.md) → [API 手册](docs/api/README.md) |

离线阅读可在仓库根目录运行 `bash docs/architecture-browser/run.sh`。[本地架构浏览器](docs/architecture-browser/README.md)直接读取 Markdown 和源码，原生渲染 Mermaid 图。

## 目录地图

| 目录 | 从这里找 |
| --- | --- |
| [applications/sentry_gimbal](applications/sentry_gimbal/README.md) · [applications/sentry_chassis](applications/sentry_chassis/README.md) | 两板入口、拨杆和遥测通道 |
| [boards](boards/) · [dts/bindings](dts/bindings/) | 板卡、引脚、烧录器和设备绑定 |
| [config/vehicle/installed](config/vehicle/installed/README.md) · [include/robotics/vehicle](include/robotics/vehicle/) | 端口分配、构建片段、车型和参数工厂 |
| [include](include/) · [drivers](drivers/) | 公共接口、电机、IMU、灯和蜂鸣器驱动 |
| [lib/control](lib/control/) · [lib/matrix](lib/matrix/) | 控制环、前馈、滤波与矩阵 |
| [lib/communication](lib/communication/) · [lib/robotics](lib/robotics/) | 协议、命令服务、执行器和诊断 |
| [samples](samples/) · [tests](tests/README.md) | 单模块台架、实车分阶段工程和测试 |
| [docs](docs/README.md) · [docs/dev](docs/dev/README.md) | 现行手册与历史设计档案 |

## 六条工程约定

1. **配置分层**。DTS 管物理设备，Kconfig 管能力，车型 profile 管 ID、方向、零点和限幅，应用管实例。
2. **保证生命周期**。正式应用系统堆池为 0，设备与服务随静态 App 常驻，H7 UART DMA 缓冲单独放在 `__nocache`。
3. **统一提交**。每条物理电机 CAN 只建一个 `CanBus`。各轴先暂存，主线程统一 `commit()`。`Group` 用于显式批量启停。
4. **写清量纲与参考系**。角度 rad、角速度 rad/s、平移 m/s。DJI 电流用 A，达妙 MIT 力矩用 N·m。区分世界、关节和电机轴。
5. **保留时间与授权边界**。先采快照再取校验时刻，缓存读取不续期。单轴恢复保留输入意图，对端重启隔离旧会话。
6. **先观察再运动**。正式云台可在无遥控首帧时进入自主导航。上电前卸载机构、架空车轮并准备断电，软件停机不能代替物理隔离。
