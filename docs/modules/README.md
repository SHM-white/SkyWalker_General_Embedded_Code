# 公共模块地图

公共头文件按 `drivers`、`control`、`communication`、`robotics` 和 `core` 五个职责域组织。应用先通过 Kconfig 与设备树启用所需能力，再静态构造模块对象；绝大多数模块只负责数据处理与状态计算，不自行创建应用级调度或跨总线恢复逻辑。

## 模块依赖与分层

```mermaid
flowchart BT
    Platform["Zephyr Device API / CAN / SPI / UART / PWM / CMSIS-DSP"]
    Drivers["drivers/<br/>CanBus · Motor (DJI/DM) · Group<br/>IMU (BMI088 / DM-IMU) · LED · Buzzer"]
    Control["lib/control/ · lib/matrix/<br/>纯 C PID/前馈/斜坡 · KalmanFilter · QuaternionEkf<br/>VelocityMotor · PositionMotor"]
    Comm["lib/communication/<br/>AsyncUart · DR16 · Referee<br/>Vision (AB) · InterBoardEndpoint (v4)"]
    Robotics["lib/robotics/<br/>CommandManager · CommandArbiter · DualYawMotionAllocator<br/>InertialGimbal · SwerveChassis · 各 Executor"]
    Apps["applications/ · samples/<br/>线程所有权 · 板级设备绑定 · 物理 CAN commit"]

    Platform --> Drivers
    Platform --> Comm
    Drivers --> Control
    Control --> Robotics
    Comm --> Robotics
    Drivers --> Apps
    Comm --> Apps
    Robotics --> Apps
```

## 源码、主题文档与示例对照

| 源码目录 | 主题文档 | API 手册 | 推荐示例入口 |
| --- | --- | --- | --- |
| `drivers/motor/` | [公共电机模型](drivers/motor.md) · [DJI](drivers/motor-dji.md) · [达妙](drivers/motor-dm.md) | [DJI](../../api/motor-dji.md) · [达妙](../../api/motor-dm.md) | [混合拓扑与 Group](../../samples/motor/mixed_topology/) |
| `drivers/imu/` | [IMU 独立源与温控](drivers/imu.md) | [IMU](../../api/imu.md) | [双 IMU 样例](../../samples/imu/dual_imu/README.md) |
| `lib/control/`、`lib/matrix/` | [纯 C 算法](control/algorithms.md) · [电机控制器](control/motor-control.md) · [Kalman/矩阵](drivers/kalman-matrix.md) | [PID](../../api/pid.md) · [电机控制](../../api/motor-control.md) · [Kalman](../../api/kalman.md) | [DJI 速度](../../samples/motor/dji_speed_control/src/main.cpp) · [DJI 位置](../../samples/motor/dji_position_control/src/main.cpp) |
| `lib/communication/` | [通信层总览](communication/communication.md) · [板间传输后端](communication/interboard-transports.md) · [视觉 AB](communication/vision.md) | [UART](../../api/uart.md) · [遥控](../../api/remote.md) · [裁判](../../api/referee.md) · [板间](../../api/interboard.md) · [视觉](../../api/vision.md) | [命令管理样例](../../samples/robotics/command_manager/README.md) |
| `lib/robotics/` | [命令服务](robotics/command-service.md) · [机器人算法](robotics/robotics.md) · [机构执行器](robotics/executors.md) · [持续控制与恢复](robotics/command-recovery.md) | [命令](../../api/command.md) · [云台](../../api/gimbal.md) · [底盘](../../api/chassis.md) · [大 Yaw](../../api/big-yaw.md) · [发射](../../api/shooter.md) | [双轴云台](../../samples/robotics/gimbal_control/README.md) · [舵轮](../../samples/robotics/swerve/README.md) |
| `config/vehicle/`、`drivers/{led,buzzer}/` | [共享实车配置](../../config/vehicle/installed/README.md) · [多车型标定](../guides/vehicle-calibration.md) · [板间 v4](../protocols/interboard-v4.md) | [应用](../../api/application.md) · [遥测与诊断](../../api/telemetry.md) | [21 个实车上车工程](../../samples/bringup/README.md) |

## 下一步阅读

- 查“初始化 → 读快照 → 周期调用 → 错误路径”的标准写法：[封装模块调用示例](call-examples.md)
- 查完整函数签名与生命周期：[独立 Markdown API 参考](../api/README.md)
- 查旧版电机 API 替换步骤：[电机迁移指引](../guides/motor-migration.md)
- 更新文档时逐项核对：[文档同步清单](../maintenance.md)
