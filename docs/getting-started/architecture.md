# 架构与构建

本文说明 SkyWalker 的五层软件架构、Zephyr module 构建机制、Kconfig 能力开关，以及电机链路、命令链路和应用线程之间的数据与所有权边界。

## 1. 五层软件架构

代码严格自上而下依赖：下层不知道上层业务，驱动与通信层只产出带原始时间戳的数据快照，应用层负责装配对象、调度周期和提交物理总线。

```mermaid
flowchart TB
    L5["应用与上车层<br/>applications/ · samples/<br/>独立 main()、静态对象生命周期、绝对节拍循环、物理 CAN commit"]
    L4["机器人决策与执行层<br/>lib/robotics/<br/>CommandManager · CommandArbiter · DualYawMotionAllocator<br/>GimbalExecutor · ChassisExecutor · BigYawExecutor · ShooterExecutor"]
    L3A["控制与数学层<br/>lib/control/ · lib/matrix/<br/>纯 C PID/前馈/斜坡 · KalmanFilter · QuaternionEkf<br/>VelocityMotor · PositionMotor"]
    L3B["通信与协议层<br/>lib/communication/<br/>AsyncUart · RemoteReceiver · RefereeReceiver<br/>VisionReceiver (AB) · InterBoardEndpoint (v4)"]
    L2["设备驱动层<br/>drivers/<br/>CanBus · Motor (DJI/DM) · Group<br/>IMU (BMI088 / DM-IMU) · WS2812 LED · PWM Buzzer"]
    L1["底层平台<br/>Zephyr RTOS (Device/CAN/UART/SPI/PWM) · STM32 HAL · CMSIS-DSP"]

    L5 --> L4
    L5 --> L3B
    L4 --> L3A
    L4 --> L3B
    L3A --> L2
    L3B --> L1
    L2 --> L1
```

## 2. 仓库目录边界

| 路径 | 职责 |
| --- | --- |
| `boards/` | `dm_mc02/stm32h723xx`、`rm_typec` 板级定义与烧录器配置 |
| `dts/bindings/` | 本地 Zephyr 设备树 binding |
| `drivers/motor/` | 统一 `CanBus` / `Motor` / `Group` 与 DJI / 达妙协议实现 |
| `drivers/imu/` | BMI088、DM-IMU（RS485 / CAN）、`ImuState`、`ImuReceiver` 与可选 EKF/温控 |
| `drivers/led/`、`drivers/buzzer/` | 板载 WS2812 状态灯与无源 PWM 蜂鸣器驱动 |
| `include/` | 对应 `drivers/` 与 `lib/` 的公共 C / C++ 头文件 |
| `lib/control/`、`lib/matrix/` | 纯 C 控制内核、线性 Kalman、姿态 EKF、`VelocityMotor`/`PositionMotor` 与矩阵封装 |
| `lib/communication/` | 异步 UART DMA、DR16、裁判、视觉 AB 协议与板间 v4 端点 |
| `lib/robotics/` | 命令来源服务、同步仲裁、双 Yaw 分配、惯性云台、舵轮与功率限制 |
| `config/vehicle/installed/` | 两板共享物理 overlay、基础 conf 与驱动后端配置 |
| `include/robotics/vehicle/` | 多车型标定 `VehicleCalibration`、`profiles/` 与固定策略（无设备实例及启动副作用） |
| `applications/` | `sentry_gimbal`（`GimbalApp`）与 `sentry_chassis`（`ChassisApp`）正式应用 |
| `samples/bringup/` | 21 个独立 `main()` 的实车分阶段上车工程 |
| `samples/` | 单一功能与教学台架验证工程 |
| `tests/` | 电机协议/回归、算法、命令、执行与视觉/IMU 主机测试 |

## 3. Zephyr Module 集成与 Kconfig

`west.yml` 锁定 Zephyr 与白名单依赖；`zephyr/module.yml` 将本仓库声明为 Zephyr module，并注册本地 `boards/` 与 `dts/bindings/`。根 `CMakeLists.txt` 将 `drivers/` 与 `lib/` 接入应用构建，根 `Kconfig` 递归包含 `drivers/Kconfig` 与 `lib/Kconfig`。

应用通过 `prj.conf` 选择所需 Kconfig 能力，在 overlay 中启用物理外设，再在 C++ 中静态构造对象；**不要把公共模块源文件复制到 sample 中**。

### 常用驱动 Kconfig

| 能力分组 | 核心开关 | 说明 |
| --- | --- | --- |
| 电机驱动 | `SKYWALKER_DRIVER_MOTOR` → `SKYWALKER_MOTOR_DJI` / `SKYWALKER_MOTOR_DM` | 统一 CAN 电机与总线 I/O |
| IMU 与姿态 | `SKYWALKER_IMU` → `SKYWALKER_IMU_BMI088` / `SKYWALKER_IMU_RECEIVER` / `SKYWALKER_IMU_HEATER` / `SKYWALKER_IMU_DM_CAN` / `SKYWALKER_IMU_DM_RS485` / `SKYWALKER_ATTITUDE_EKF` | BMI088 姿态 EKF 为独立实例算法，不依赖线性 Kalman |
| 声光诊断 | `SKYWALKER_VEHICLE_DIAGNOSTICS`、`SKYWALKER_SIRIN_LINK` | 统一日志/VOFA/SirinLink V2 与板载指示 |

### 常用库 Kconfig

| 能力分组 | 核心开关 | 说明 |
| --- | --- | --- |
| 控制与滤波 | `SKYWALKER_LIB_CONTROL`、`SKYWALKER_LIB_KALMAN_FILTER`、`SKYWALKER_LIB_MOTOR_CONTROL` | 线性 Kalman 自动选 CONTROL/MATRIX/CMSIS-DSP，无需设备树节点 |
| 通信层 | `SKYWALKER_LIB_COMMUNICATION` → `SKYWALKER_UART_TRANSPORT` / `SKYWALKER_REMOTE_DR16` / `SKYWALKER_REMOTE_RECEIVER` / `SKYWALKER_REFEREE` / `SKYWALKER_INTERBOARD` / `SKYWALKER_VISION` / `SKYWALKER_VISION_AB` / `SKYWALKER_VISION_RECEIVER` | 通信收发与协议解析 |
| 机器人层 | `SKYWALKER_LIB_ROBOTICS` → `SKYWALKER_ROBOTICS_COMMAND` / `SKYWALKER_COMMAND_SERVICE` / `SKYWALKER_ROBOTICS_SWERVE` / `SKYWALKER_ROBOTICS_GIMBAL` / `SKYWALKER_ROBOTICS_INERTIAL_GIMBAL` / `SKYWALKER_ROBOTICS_BIG_YAW` | `SKYWALKER_COMMAND_SERVICE` 默认仲裁周期 10 ms，依赖 `SKYWALKER_ROBOTICS_COMMAND` |

> 具体依赖以 `lib/Kconfig`、`drivers/imu/Kconfig` 与目标应用的 `prj.conf` 为准。

## 4. 核心数据流与线程边界

### 4.1 电机控制与 CAN 提交链路

```mermaid
flowchart LR
    RX["CAN RX 回调"] --> IO["CanBus I/O 工作线程<br/>解析反馈 · 自动清错/使能重试"]
    IO --> SNAP["MotorSnapshot<br/>(保留原始反馈时间戳)"]
    SNAP --> CTRL["VelocityMotor / PositionMotor<br/>按本轴反馈计算输出"]
    CTRL --> STAGE["Motor 暂存命令<br/>(最新目标 + 执行代次)"]
    STAGE --> COMMIT["应用主线程每周期调用一次<br/>CanBus::commit()"]
    COMMIT --> TX["异步 CAN TX<br/>(DJI 共享帧按槽组装 / DM 独立帧)"]
```

- 同一物理 CAN 只创建一个 `CanBus`。
- `Group` 仅提供显式批量 `enable()` / `disable()` 和成员统计，可跨 CAN，**不传播成员故障**。
- 共享同一物理 CAN 的多个机构（如云台 CAN1 上的小 Yaw 与发射电机）由应用主线程依次 `update()` 后统一 `commit()` 一次。

### 4.2 命令采集与后台仲裁链路

```mermaid
flowchart LR
    R["RemoteReceiver → RemoteSource"] --> CM["CommandManager 后台线程<br/>(默认 10 ms 周期)"]
    V["VisionReceiver → VisionSource"] --> CM
    N["NavigationReceiver → NavigationSource"] --> CM
    P["InterBoardRefereeSource<br/>(或独立裁判 UART)"] --> CM
    G["应用主线程<br/>setOperatorGate() / setPlantState()"] --> CM

    CM --> ARB["CommandArbiter::update()<br/>同步仲裁"]
    ARB --> PUB["非消费式 CommandSnapshot"]
    PUB --> EXEC["执行线程 (GimbalApp)<br/>核对 session / revision / 年龄"]
    PUB --> IB["InterBoardEndpoint<br/>下发底盘与大 Yaw 请求"]
    PUB --> TEL["Telemetry / 诊断"]
```

- 在 `CommandManager::start()` 之前完成来源注册与可选许可源绑定；正式云台通过板间原始帧提供裁判许可，底盘不运行 `CommandManager`。
- `snapshot()` 在首次发布前返回 `-EAGAIN`；读取快照**不消费数据、不刷新原始时间戳**。
- 完整契约见 [命令来源与仲裁服务](../modules/robotics/command-service.md)。

### 4.3 应用线程与内存不变量

| 约束 | 实际做法 | 原因 |
| --- | --- | --- |
| **绝对节拍** | 云台 `GimbalApp` **1 ms (1 kHz)**，底盘 `ChassisApp` **2 ms (500 Hz)**，使用 `core::PeriodicLoop` | 避免单周期耗时累加造成节拍漂移 |
| **先快照后取时** | 每周期先读完所有异步快照，再调用 `beginCycle()` 取 `now_us` | 防止高优先级 IMU/CAN 线程抢占写入“未来时间戳” |
| **零堆分配** | `CONFIG_HEAP_MEM_POOL_SIZE=0`，总线、接收器、执行器全部静态构造在 App 内 | 保证回调指针、跨线程引用与对象地址在运行期永不失效 |
| **DMA 非缓存** | STM32H7 的 `AsyncUart::DmaBuffers` 必须在文件作用域单独声明 `__nocache` | 避免 D-cache 导致串口收发数据不一致 |
| **单写入者** | 每个执行器的 `begin()` / `update()` / `suspend()` 仅由本板主线程串行调用 | 消除控制状态竞争，跨线程只交换值副本快照 |

更多逐周期执行细节见 [双主控 main() 与控制循环](../applications/main-loop-flow.md) 与 [双主控整车应用](../applications/dual-controller.md)。
