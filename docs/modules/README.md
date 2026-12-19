# 公共模块地图

按源码目录查找模块手册、API 和样例，或从依赖图追踪数据的生产者与使用者。

应用安排控制周期，每个物理接口由一个所有者负责启停。同一电机总线每周期统一提交一次。读取快照时逐字段检查有效性。

| 时间量 | 单位 |
| --- | --- |
| 控制步长 `dt_s` | 秒 |
| 电机反馈 `timestamp_ms` | 毫秒 |
| IMU 采集戳 `time_us` | 微秒 |

**源码**　[公共头文件](../../include/) · [设备驱动](../../drivers/) · [算法与服务](../../lib/) · [应用装配](../../applications/)

## 五层依赖

箭头从提供能力的一层指向使用者。同层的通信和设备驱动分别接入外设。BMI088 可调用纯算法层的姿态估计器，C++ 电机控制器则依赖电机驱动。

```mermaid
flowchart BT
    Base["1 · Zephyr / core<br/>设备、时钟、测量类型与坐标"]
    Math["2 · lib/control / lib/matrix<br/>纯 C 控制、QuaternionEkf、线性 Kalman"]
    Dev["3 · drivers<br/>Motor / CanBus、IMU、LED、Buzzer"]
    Link["3 · lib/communication<br/>AsyncUart、遥控、裁判、视觉、板间"]
    Axis["4 · C++ 电机控制<br/>VelocityMotor / PositionMotor"]
    Robot["4 · robotics<br/>命令仲裁、机构执行器、BoardIndicator"]
    App["5 · applications / samples<br/>绑定设备、调度、整总线 commit()"]
    Base --> Math
    Base --> Dev
    Base --> Link
    Math -->|"姿态与温控"| Dev
    Link -->|"RS485 串口"| Dev
    Link --> App
    Math --> Axis
    Dev --> Axis
    Dev --> Robot
    Link --> Robot
    Axis --> Robot
    Robot --> App
    Axis --> App
    Dev --> App
```

## 按目录查手册

| 源码目录 | 模块手册 | API 参考 | 样例入口 |
| --- | --- | --- | --- |
| `drivers/motor/` | [Motor、CanBus 与 Group](drivers/motor.md) | [DJI](../api/motor-dji.md) · [DM](../api/motor-dm.md) | [混合拓扑](../../samples/motor/mixed_topology/README.md) · [恢复](../../samples/motor/recovery/README.md) |
| `drivers/motor/dji/` | [DJI 共享电流帧](drivers/motor-dji.md) | [DJI](../api/motor-dji.md) | [速度环](../../samples/motor/dji_speed_control/src/main.cpp) |
| `drivers/motor/dm/` | [达妙 J4310](drivers/motor-dm.md) | [DM](../api/motor-dm.md) | [MIT](../../samples/motor/dm_mit_control/src/main.cpp) |
| `drivers/imu/`、`include/core/` | [IMU 采集、坐标与温控](drivers/imu.md) | [IMU](../api/imu.md) · [惯性参考](../api/inertial.md) | [双 IMU](../../samples/imu/dual_imu/README.md) |
| `drivers/led/`、`drivers/buzzer/`、`include/robotics/vehicle/` | [板载声光指示（LED / 蜂鸣器）](drivers/indicators.md) | [板级接口](../api/boards.md) · [诊断](../api/telemetry.md) | [灯](../../samples/status_led/) · [蜂鸣器](../../samples/status_buzzer/README.md) |
| `lib/control/`（C） | [PID、前馈与串级控制](control/algorithms.md) | [PID](../api/pid.md) | [纯 C 调用](../../samples/control/src/main.c) |
| `lib/control/`（C++） | [速度与位置电机控制](control/motor-control.md) | [电机控制](../api/motor-control.md) | [位置环](../../samples/motor/dji_position_control/src/main.cpp) |
| `lib/control/`、`lib/matrix/` | [姿态 EKF、线性 Kalman 与矩阵](drivers/kalman-matrix.md) | [Kalman](../api/kalman.md) | [板载 IMU](../../samples/imu_test/) |
| `lib/communication/` | [通信总览](communication/communication.md) · [板间后端](communication/interboard-transports.md) · [视觉 AB](communication/vision.md) | [UART](../api/uart.md) · [遥控](../api/remote.md) · [裁判](../api/referee.md) · [板间](../api/interboard.md) · [视觉](../api/vision.md) | [板间](../../samples/communication/interboard/) · [视觉](../../samples/communication/vision/) |
| `lib/robotics/`（命令） | [命令服务](robotics/command-service.md) · [持续控制与恢复](robotics/command-recovery.md) | [命令](../api/command.md) · [命令源](../api/command-sources.md) | [命令管理](../../samples/robotics/command_manager/README.md) |
| `lib/robotics/`（机构） | [机器人算法](robotics/robotics.md) · [机构执行器](robotics/executors.md) | [云台](../api/gimbal.md) · [底盘](../api/chassis.md) · [大 Yaw](../api/big-yaw.md) · [发射](../api/shooter.md) | [双轴云台](../../samples/robotics/gimbal_control/README.md) · [舵轮](../../samples/robotics/swerve/README.md) |
| `config/vehicle/`、`applications/` | [实车配置](../../config/vehicle/installed/README.md) · [标定](../guides/vehicle-calibration.md) · [板间 v4](../protocols/interboard-v4.md) | [应用](../api/application.md) · [遥测](../api/telemetry.md) | [上车工程](../../samples/bringup/README.md) |

## 按任务阅读

- 首次装配可从[封装模块调用示例](call-examples.md)进入，再查[电机周期工作流](../guides/motor-workflow.md)。
- 查询函数签名和返回值用 [API 索引](../api/README.md)，迁移已有调用用[电机迁移指引](../guides/motor-migration.md)。
- 现场排障先查[声光诊断速查表](../guides/debugging.md)，维护手册时参考[文档同步清单](../maintenance.md)。

## 实板确认项

源码与设备树描述预期配置。接线、驱动持久参数、传感器方向、温控与实际时序仍需在对应板卡上确认。
