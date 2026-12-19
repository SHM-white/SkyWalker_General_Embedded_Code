# SkyWalker 通用电控框架

SkyWalker 是基于 **Zephyr RTOS（C++20 / C）** 的机器人通用电控仓库，以 Zephyr module 形式提供板级支持（MC02 / C 板）、统一 CAN 电机驱动、控制算法、多源通信协议、机器人决策执行层，以及可直接上车的双主控哨兵应用与逐模块验证样例。

## 一图看懂整车系统

正式双主控应用由云台板 `GimbalApp`（1 kHz）和底盘板 `ChassisApp`（500 Hz）组成，通过 **1 Mbps 板间 v4 协议**协同运行：

```mermaid
flowchart LR
    subgraph Inputs["外部输入与上位机"]
        RC["DR16 遥控器<br/>UART5"]
        VIS["视觉上位机<br/>USB CDC (AB 协议)"]
        NAV["导航上位机<br/>USART1 (921600)"]
        REF["裁判系统<br/>USART10 (115200)"]
    end

    subgraph Gimbal["云台板 · dm_mc02 · GimbalApp (1 kHz / 1 ms)"]
        G_CMD["CommandManager<br/>多源仲裁与授权门控"]
        G_IMU["板载 BMI088 (载体航向)<br/>CAN3 外置头部 IMU"]
        G_CTRL["DualYawMotionAllocator<br/>HeadImuVisionController<br/>GimbalExecutor / ShooterExecutor"]
        G_BUS["CAN1: 小 Yaw + 摩擦轮 + 拨盘<br/>CAN2: Pitch"]
        G_DIAG["UART7 诊断 (921600)<br/>VOFA / SirinLink V2 / 声光"]
        G_CMD --> G_CTRL
        G_IMU --> G_CTRL
        G_CTRL --> G_BUS
    end

    subgraph Chassis["底盘板 · dm_mc02 · ChassisApp (500 Hz / 2 ms)"]
        C_IMU["板载 BMI088<br/>车体航向与陀螺"]
        C_CTRL["坐标换系 (云台系 → 车体系)<br/>ChassisExecutor (四舵轮)<br/>BigYawWorldHeadingFollower"]
        C_BUS["CAN1: 四舵向<br/>CAN2: 四轮驱<br/>CAN3: 大 Yaw"]
        C_DIAG["UART7 诊断 (921600)<br/>VOFA / SirinLink V2 / 声光"]
        C_IMU --> C_CTRL
        C_CTRL --> C_BUS
    end

    RC --> G_CMD
    VIS <--> G_CTRL
    NAV <--> G_CMD
    REF --> C_CTRL

    G_CTRL -- "板间 v4 · USART10↔USART1 (1 Mbps, 500 Hz)<br/>0x0101 行走 · 0x0402 大 Yaw · 0x0404 载体航向" --> C_CTRL
    C_CTRL -- "0x0103 底盘反馈 · 0x0403 大 Yaw 反馈 · 0x0201 裁判分片" --> G_CMD
```

## 推荐阅读路线

无论你是第一次接触仓库的开发者，还是正在定位代码的 AI Agent，建议按以下顺序阅读，完整索引见 [文档中心](docs/README.md)：

1. **看全局架构**：[架构与构建](docs/getting-started/architecture.md) → [双主控整车应用](docs/applications/dual-controller.md) → [main() 与逐周期流程图](docs/applications/main-loop-flow.md)
2. **看核心机制**：[模块联动与控制逻辑](docs/applications/module-integration.md) → [命令来源与仲裁](docs/modules/robotics/command-service.md) → [电机工作链路](docs/guides/motor-workflow.md) → [板间 v4 协议](docs/protocols/interboard-v4.md)
3. **查模块与接口**：[公共模块地图](docs/modules/README.md) → [独立 Markdown 接口手册](docs/api/README.md) · [本地架构浏览器](docs/architecture-browser/README.md)
4. **上手构建与上车**：[预构建开发容器](docs/getting-started/devcontainer.md) → [快速开始](docs/getting-started/quickstart.md) → [实车逐模块上车入口](samples/bringup/README.md) → [多车型标定](docs/guides/vehicle-calibration.md)
5. **现场调试与排障**：[声光与遥测诊断](docs/guides/debugging.md) → [故障排查](docs/guides/troubleshooting.md) → [UART DMA 排障](docs/guides/uart-dma.md)

> **关于 `docs/dev/`**：[开发专题索引](docs/dev/README.md) 保存历史设计方案、调参记录与排障笔记，**不作为当前代码契约**；查现行行为请以 `docs/` 主线文档和源码为准。

## 快速构建与烧录

以下命令在仓库根目录执行，每个目标使用独立构建目录；修改 `prj.conf` 或 overlay 后建议首次加 `-p` 做 pristine build。

### 正式双主控应用

```bash
# 云台板 (MC02)
west build -p -b dm_mc02/stm32h723xx applications/sentry_gimbal -d ../build/applications/sentry_gimbal
west flash -d ../build/applications/sentry_gimbal

# 底盘板 (MC02)
west build -p -b dm_mc02/stm32h723xx applications/sentry_chassis -d ../build/applications/sentry_chassis
west flash -d ../build/applications/sentry_chassis
```

### 常用台架与上车样例

```bash
# 实车逐模块上车（共 21 个独立工程，先观察再单轴再组合，详见 samples/bringup/README.md）
west build -p -b dm_mc02/stm32h723xx samples/bringup/gimbal_io -d ../build/bringup/gimbal_io

# 不接电机，只观察 CAN 接收
west build -p -b dm_mc02/stm32h723xx samples/motor/can_smoke -d ../build/can_smoke

# 达妙 MIT 速度控制
west build -p -b dm_mc02/stm32h723xx samples/motor/dm_mit_velocity_control -d ../build/dm_mit_velocity

# IMU、EKF、恒温和 VOFA+
west build -p -b dm_mc02/stm32h723xx samples/imu_test -d ../build/imu_test

# DJI 位置环（RoboMaster C 板）
west build -p -b rm_typec samples/motor/dji_position_control -d ../build/dji_position
```

## 仓库目录地图

| 目录 | 职责与核心内容 | 对应文档 |
| --- | --- | --- |
| `applications/sentry_gimbal/` | 云台正式应用：`GimbalApp`（1 kHz）、`HeadImuTracker`、`GimbalTelemetry` | [云台应用](applications/sentry_gimbal/README.md) |
| `applications/sentry_chassis/` | 底盘正式应用：`ChassisApp`（500 Hz）、`ChassisTelemetry`、`BigYawStopTracker` | [底盘应用](applications/sentry_chassis/README.md) |
| `config/vehicle/installed/` | 两板共享设备树 overlay 与基础配置（串口速率、诊断与外设别名） | [共享实车配置](config/vehicle/installed/README.md) |
| `include/robotics/vehicle/` | 多车型标定结构 `VehicleCalibration`、`profiles/` 与 `active_vehicle.hpp` | [多车型标定](docs/guides/vehicle-calibration.md) |
| `drivers/` | Zephyr 设备驱动：`motor/`（DJI/达妙/CanBus）、`imu/`、`led/`、`buzzer/` | [电机模型](docs/modules/drivers/motor.md) · [IMU](docs/modules/drivers/imu.md) |
| `lib/control/` & `lib/matrix/` | 纯 C PID/前馈/斜坡、线性 Kalman、姿态 EKF、`VelocityMotor`/`PositionMotor` | [控制算法](docs/modules/control/algorithms.md) · [电机控制](docs/modules/control/motor-control.md) |
| `lib/communication/` | `AsyncUart`、DR16、裁判系统、视觉 AB 协议、板间 v4 `InterBoardEndpoint` | [通信模块](docs/modules/communication/communication.md) · [板间 v4](docs/protocols/interboard-v4.md) |
| `lib/robotics/` | `CommandManager`、`CommandArbiter`、双 Yaw 分配、惯性云台、舵轮与各 `Executor` | [命令服务](docs/modules/robotics/command-service.md) · [执行器](docs/modules/robotics/executors.md) |
| `samples/bringup/` & `samples/` | 21 个实车分阶段上车工程 + 单模块教学/台架样例 | [上车入口](samples/bringup/README.md) · [样例索引](docs/getting-started/samples.md) |
| `boards/` & `dts/bindings/` | `dm_mc02/stm32h723xx` 与 `rm_typec` 板级定义及设备树绑定 | [板级支持](docs/getting-started/boards.md) |
| `tests/` | 电机协议/回归、算法、命令服务、执行与视觉/IMU 主机测试 | [测试说明](tests/README.md) |
| `docs/` | 主线文档、21 份独立 API 手册、架构浏览器与原厂 PDF 手册 | [文档中心](docs/README.md) · [硬件手册清单](docs/datasheets/DOWNLOAD_LINKS.txt) |

## 开发与上机核心约定

1. **硬件在设备树，业务在 C++**：设备树提供物理 CAN/UART/SPI/PWM 外设；电机型号、ID、限幅、方向和 `Group` 在应用 C++ 与车型标定 `profiles/` 中配置。
2. **零堆分配与 `__nocache` DMA**：正式应用采用 `CONFIG_HEAP_MEM_POOL_SIZE=0`，长寿命对象为静态成员；STM32H7 下的 `AsyncUart::DmaBuffers` 必须单独声明为 `__nocache`。
3. **统一 `CanBus` 提交**：同一物理 CAN 只创建一个 `CanBus`，各轴先 `update()` 暂存目标，每周期由应用主线程统一 `commit()` 一次；`Group` 仅做显式批量启停，不传播成员故障。
4. **单位与零点边界**：DJI effort 单位为 **A**，达妙 MIT effort 单位为 **N·m**（不自动换算）；`position_rad` 为首帧归零的连续输出轴角，GM6020 的 `absolute_position_rad` 为单圈绝对角。
5. **授权与恢复解耦**：输入入口决定运行意图，单台电机或总线恢复独立进行、不要求重新解锁；但遥控停机、对端离线或对端 Boot ID 变化会撤销授权并要求重新归中解锁。`disable()` 异步发送安全帧，不等同于机械制动或物理断电。
6. **上电安全**：首次调电机或改标定前，必须让机构悬空或脱载、准备物理断电手段，并从低限幅开始；完整检查见 [故障排查](docs/guides/troubleshooting.md)。
