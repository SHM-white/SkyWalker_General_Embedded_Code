# 独立 Markdown 接口参考

> **定位**：SkyWalker 双主控机器人固件的公开 C/C++ 接口速查总表与阅读入口。  
> **头文件 / 命名空间**：`include/` 全树（`skywalker::core` / `drivers` / `control` / `communication` / `robotics` / `app`）。  
> **Kconfig / 线程边界**：各页标明必需 Kconfig 开关、单写入者所有权、ISR 限制与对象静态寿命约定。  
> **核心单位与约定**：SI 单位（m、rad、s、A、N·m、W、J）；时间戳保留原始生产时刻，读取快照不刷新有效期。

本目录维护 21 份独立 Markdown API 手册，支持 GitHub 与 [在线架构浏览器](../architecture-browser/README.md) 同步查阅。各页接口代码块采用**单行单声明**排版，详细架构解析见 [模块文档总览](../modules/README.md)，实车逐级上车见 [独立工程入口](../../samples/bringup/README.md)，板间线协议见 [板间 v4 契约](../protocols/interboard-v4.md)。

电机开发建议阅读顺序：[电机公共契约](../modules/drivers/motor.md) → [迁移指引](../guides/motor-migration.md) → [周期调用](../guides/motor-workflow.md)。

> **重点设施收录说明**：`core::PeriodicLoop`、`core::ScopedSpinLock` 与 `VehicleCalibration` / `activeCalibration()` 收录于 [双主控应用与执行器](application.md)；`StatusLed`、`StatusBuzzer` 与 `BoardIndicator` 板级接口收录于 [板级：MC02 / RoboMaster Type-C](boards.md) 与 [统一诊断、VOFA 与一致快照](telemetry.md)；`SirinLink V2` 与运行时 UART 模式切换收录于 [统一诊断、VOFA 与一致快照](telemetry.md)。

## 应用与板级（2 篇）

| 模块 | 覆盖范围 | 接口参考 |
| --- | --- | --- |
| 双主控应用与执行器 | `GimbalApp`（1 kHz）、`ChassisApp`（500 Hz）、`PeriodicLoop`、`ScopedSpinLock`、`VehicleCalibration` | [application.md](application.md) |
| 板级：MC02 / RoboMaster Type-C | DTS / `config/vehicle/installed/`、电源支路、PWM、`StatusLed`、`StatusBuzzer`、`BoardIndicator` | [boards.md](boards.md) |

## 机器人与仲裁（7 篇）

| 模块 | 覆盖范围 | 接口参考 |
| --- | --- | --- |
| 命令仲裁与后台服务 | `CommandManager`、`CommandArbiter`、`setOperatorGate()` revision、`setPlantState()` | [command.md](command.md) |
| 来源适配与手动映射 | `ICommandSource`、`IPermissionSource`、`Remote/Vision/Navigation/InterBoardRefereeSource`、`RcControlAdapter`、`ManualCommandMapper` | [command-sources.md](command-sources.md) |
| 云台单轴与本地执行 | `GimbalAxis`、`GimbalExecutor`、`GimbalJointTrajectory`、`DirectAxisCommand` | [gimbal.md](gimbal.md) |
| 头部惯性云台适配 | `HeadImuVisionController`（头部 CAN IMU 视觉外环）、`InertialGimbalAdapter` | [inertial.md](inertial.md) |
| 双 Yaw 分配与大 Yaw 闭环 | `DualYawMotionAllocator`、`CarrierAccelerationEstimator`、`BigYawWorldHeadingFollower`、`BigYawExecutor` | [big-yaw.md](big-yaw.md) |
| 舵轮底盘与功率缩放 | `referenceV4ChassisToBody()`、`SwerveKinematics`、`SwerveModule`、`SwerveChassis`、`SwerveHardware`、`ChassisExecutor`、`ChassisPowerLimiter` | [chassis.md](chassis.md) |
| 摩擦轮与拨盘发射执行 | `ShooterExecutor`、`VelocityMotor` 拨盘速度环、`DialControlMode`、`feed_hold_ms`、`dialVelocityTelemetry()` | [shooter.md](shooter.md) |

## 通信与输入（5 篇）

| 模块 | 覆盖范围 | 接口参考 |
| --- | --- | --- |
| 异步 UART 与 DMA | `AsyncUart`、`DmaBuffers`、`__nocache` 约束 | [uart.md](uart.md) |
| DR16 遥控输入 | `Dr16Decoder`、`RemoteReceiver`、完整帧事件队列 | [remote.md](remote.md) |
| 裁判许可与功率预算 | `RefereeParser`、`RefereeService`、`RefereeReceiver` | [referee.md](referee.md) |
| 双主控板间通信 | `InterBoardEndpoint`、多传输后端、v4 控制与状态帧 | [interboard.md](interboard.md) |
| 视觉链路与 AB 协议 | `AbProtocol`、`VisionReceiver`、USB CDC 视觉回传与自瞄 | [vision.md](vision.md) |

## 控制算法（3 篇）

| 模块 | 覆盖范围 | 接口参考 |
| --- | --- | --- |
| 姿态 EKF 与通用 Kalman / Matrix | `QuaternionEkf`、`KalmanFilter`、`Matrix` | [kalman.md](kalman.md) |
| PID、前馈、斜坡与角度工具 | `control_pid`、重力前馈、斜率限制、角度环绕 | [pid.md](pid.md) |
| VelocityMotor / PositionMotor 硬件闭环 | `VelocityMotor`、`PositionMotor`、`updateExternalVelocity()` | [motor-control.md](motor-control.md) |

## 驱动与感知（3 篇）

| 模块 | 覆盖范围 | 接口参考 |
| --- | --- | --- |
| DJI 电机与共享 CAN 总线 | M3508 / M2006 / GM6020、`CanBus`、`Motor`、`Group` | [motor-dji.md](motor-dji.md) |
| 达妙电机：MIT / 速度 / 位置速度 | DM-J4310、原生展开坐标、模式与故障自恢复 | [motor-dm.md](motor-dm.md) |
| IMU：独立采集、姿态与加热 | `Bmi088Imu`、`DmImuCanSource`、`ImuReceiver`、`ImuHeater` | [imu.md](imu.md) |

## 调试与观测（1 篇）

| 模块 | 覆盖范围 | 接口参考 |
| --- | --- | --- |
| 统一诊断、VOFA 与一致快照 | `Diagnostics`（921600 8N1 / 运行时切换 / `SirinLink V2`）、`BoardIndicator`、`lib/vofa`、`Latest<T>`、`SnapshotCache<T>` | [telemetry.md](telemetry.md) |

---

文档同步规范见 [文档同步清单](../maintenance.md)。
