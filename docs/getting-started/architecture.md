# 架构与构建

> **定位**　从 Zephyr 模块入口追踪构建配置，再沿命令和 CAN 两条路径定位运行代码。  
> **权威源码**　[module.yml](../../zephyr/module.yml) · [根 CMake](../../CMakeLists.txt) · [驱动 Kconfig](../../drivers/Kconfig) · [库 Kconfig](../../lib/Kconfig)  
> **关键参数 / 不变量**　设备树选物理设备，Kconfig 选编译能力，应用创建实例并持有生命周期。

## 五层软件架构

箭头从调用者指向依赖。公共接口在 [include](../../include/)，实现集中在 [drivers](../../drivers/) 和 [lib](../../lib/)。

```mermaid
flowchart TD
    A["应用层 · applications / samples<br/>装配、周期、总线提交"] --> R["机器人层 · lib/robotics<br/>命令仲裁、运动分配、执行器"]
    A --> P["通信与控制层 · lib/communication<br/>接收服务、协议、端点"]
    R --> P
    R --> K["通信与控制层 · lib/control 和 lib/matrix<br/>控制环、滤波、矩阵"]
    R --> D["驱动层 · drivers<br/>Motor、CanBus、IMU、LED、Buzzer"]
    K --> D
    P --> Z["平台层 · Zephyr RTOS、HAL、CMSIS-DSP<br/>boards 和 dts/bindings"]
    K --> Z
    D --> Z
```

[west.yml](../../west.yml) 固定依赖版本，[zephyr/module.yml](../../zephyr/module.yml) 注册 `board_root`、`dts_root`、Kconfig 和 CMake。应用通过 `find_package(Zephyr)` 接入模块。配置排查沿三条线进行。

| 要回答的问题 | 从哪里查到最终结果 |
| --- | --- |
| 外设存在吗 | board DTS → app.overlay 及其 include → `zephyr/zephyr.dts` |
| 功能编进去了吗 | [根 Kconfig](../../Kconfig) → 驱动和库依赖 → conf 列表 → `zephyr/.config` |
| 谁真正启动它 | 应用 CMake 的 `target_sources` → `main()` → App 构造器和 `init()`。标定入口为 [active_vehicle.hpp](../../include/robotics/vehicle/active_vehicle.hpp) |

### 正式应用的配置顺序

[云台 CMake](../../applications/sentry_gimbal/CMakeLists.txt) 和[底盘 CMake](../../applications/sentry_chassis/CMakeLists.txt) 分别设置 `CONF_FILE`。从左到右读取配置，再看生成的 `zephyr/.config`。

| 目标 | 共享配置 | 角色配置 | 应用配置 |
| --- | --- | --- | --- |
| `sentry_gimbal` | [base.conf](../../config/vehicle/installed/base.conf) | [gimbal.conf](../../config/vehicle/installed/gimbal.conf) | [prj.conf](../../applications/sentry_gimbal/prj.conf) |
| `sentry_chassis` | [base.conf](../../config/vehicle/installed/base.conf) | [chassis.conf](../../config/vehicle/installed/chassis.conf) | [prj.conf](../../applications/sentry_chassis/prj.conf) |

共享层关闭 `CONFIG_SKYWALKER_VEHICLE_DIAGNOSTICS`，两份角色配置都启用诊断和 SirinLink。底盘另选底盘变量目录。

## Kconfig 能力表

表中列出原始符号。在 `.conf` 中给可设置项加 `CONFIG_` 前缀。对 `choice` 组，只设置组内的具体选项。

### 驱动和控制

| 用途 | 核心符号 | 依赖与作用 |
| --- | --- | --- |
| CAN 电机 | `SKYWALKER_DRIVER_MOTOR`、`SKYWALKER_MOTOR_DJI`、`SKYWALKER_MOTOR_DM` | 依赖 CAN，按电机族选择后端 |
| IMU | `SKYWALKER_IMU`、`SKYWALKER_IMU_BMI088`、`SKYWALKER_IMU_DM_CAN`、`SKYWALKER_IMU_DM_RS485` | 选择传感器来源，见 [IMU Kconfig](../../drivers/imu/Kconfig) |
| 接收与温控 | `SKYWALKER_IMU_RECEIVER`、`SKYWALKER_IMU_HEATER` | 异步采集、独立温控 |
| 状态灯 | `SKYWALKER_STATUS_LED` | C++、LED_STRIP、多线程，[led-strip](../../drivers/led/Kconfig) |
| 蜂鸣器 | `SKYWALKER_STATUS_BUZZER` | C++、多线程，实际发声还需 PWM 与 buzzer0，见[驱动配置](../../drivers/buzzer/Kconfig) |
| 控制与电机环 | `SKYWALKER_LIB_CONTROL`、`SKYWALKER_LIB_MOTOR_CONTROL` | 后者需要 C++、电机驱动和至少一个电机族 |
| 估计与矩阵 | `SKYWALKER_ATTITUDE_EKF`、`SKYWALKER_LIB_KALMAN_FILTER`、`SKYWALKER_LIB_MATRIX` | 姿态 EKF 依赖 C++ 并选择控制库。线性 Kalman 选择控制库和矩阵，矩阵选择 CMSIS-DSP |

### 通信、机器人与诊断

| 用途 | 核心符号 | 使用位置 |
| --- | --- | --- |
| 通信基础 | `SKYWALKER_LIB_COMMUNICATION`、`SKYWALKER_UART_TRANSPORT` | UART 传输选择 UART_ASYNC_API |
| 板间后端 | `SKYWALKER_INTERBOARD_RS485`、`SKYWALKER_INTERBOARD_CAN` | 均需板间协议和熵源，分别依赖 UART 传输与 CAN |
| 遥控与导航 | `SKYWALKER_REMOTE_DR16`、`SKYWALKER_REMOTE_RECEIVER`、`SKYWALKER_NAVIGATION_RECEIVER` | DR16 与 AA/06 导航接收 |
| 视觉 | `SKYWALKER_VISION`、`SKYWALKER_VISION_AB`、`SKYWALKER_VISION_RECEIVER` | 正式云台使用 USB CDC ACM |
| 裁判与板间 | `SKYWALKER_REFEREE`、`SKYWALKER_INTERBOARD`、`SKYWALKER_INTERBOARD_ENDPOINT` | 裁判默认 RM2027。端点还需 ENTROPY_GENERATOR |
| 车型 | `SKYWALKER_LIB_ROBOTICS` → `SKYWALKER_VEHICLE_PROFILE` | 默认 `SKYWALKER_VEHICLE_SENTRY`，可选 `SKYWALKER_VEHICLE_TEMPLATE` |
| 命令 | `SKYWALKER_ROBOTICS_COMMAND`、`SKYWALKER_COMMAND_SERVICE` | 同步仲裁与后台服务，`SKYWALKER_COMMAND_PERIOD_MS` 默认 10 |
| 机构 | `SKYWALKER_ROBOTICS_SWERVE`、`SKYWALKER_ROBOTICS_GIMBAL`、`SKYWALKER_ROBOTICS_INERTIAL_GIMBAL` | 四舵轮、机械及惯性云台 |
| 独立执行器 | `SKYWALKER_ROBOTICS_BIG_YAW`、`SKYWALKER_ROBOTICS_SHOOTER` | 分别依赖 DM、DJI，均需电机控制库 |
| 实车诊断 | `SKYWALKER_VEHICLE_DIAGNOSTICS`、`SKYWALKER_SIRIN_LINK` | 诊断依赖机器人库、SERIAL 和 LOG。SirinLink V2 依赖诊断 |
| 变量目录 | `SKYWALKER_SIRIN_LINK_CATALOG_GIMBAL`、`SKYWALKER_SIRIN_LINK_CATALOG_CHASSIS` | 默认云台，底盘角色 conf 显式选择底盘 |
| 教学遥测 | `SKYWALKER_LIB_VOFA` | 独立的中断式 UART 库，避免与实车诊断共占串口 |

## 电机控制与 CAN 提交链路

```mermaid
flowchart TD
    R["CAN RX 回调"] --> I["CanBus I/O 线程<br/>解析、反馈更新、清错与重试"]
    I --> S["MotorSnapshot · 原始反馈时间与使能代次"]
    S --> E["应用主线程 · Executor::update()"]
    E --> P["位置或速度环 → 电流 A 或力矩 N·m"]
    E --> V["原生速度后端 → 轴速度 rad/s"]
    P --> M["Motor 暂存本轴目标"]
    V --> M
    M --> C["同一总线所有轴完成后 CanBus::commit()"]
    C --> J["DJI 按槽合帧"]
    C --> D["DM 独立帧"]
    J --> T["异步 CAN TX"]
    D --> T
```

云台 CAN1 的小 Yaw 与供球三轴共享一次提交。`Group` 提供显式批量启停和成员统计，可跨总线，成员故障由各轴独立处理。详见[电机工作链路](../guides/motor-workflow.md)。

## 命令采集与后台仲裁链路

```mermaid
flowchart TD
    R["RemoteReceiver → RemoteSource"] --> C["CommandManager 默认 10 ms"]
    N["NavigationSource · 速度"] --> C
    V["VisionSource · 目标"] --> C
    P["InterBoardRefereeSource · 裁判"] --> C
    R --> G["GimbalApp · RcControlAdapter"]
    G -->|"setOperatorGate() / setPlantState()"| C
    C --> A["CommandArbiter::update()"]
    A --> S["CommandSnapshot · 非消费式读取"]
    S --> X{"GimbalApp 核对会话、行为版本与年龄"}
    X -->|通过| L["本地执行与板间提交"]
    X -->|不匹配| H["按机构保持或禁用"]
    S --> O["观测与诊断"]
```

`CommandManager::start()` 前注册静态来源并绑定许可源。首份快照发布前 `snapshot()` 返回 `-EAGAIN`。云台主循环 1 ms，底盘 2 ms，底盘直接消费端点快照。各线程读取快照时保留生产时间。

两板系统堆池为 0，长寿命对象归静态 App 持有，硬件 UART 的 DMA 缓冲独立声明 `__nocache`。详见[配置继承](../../config/vehicle/installed/README.md)、[命令服务](../modules/robotics/command-service.md)与[主循环](../applications/main-loop-flow.md)。
