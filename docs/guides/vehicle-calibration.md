# 多车型标定与配置选择

更换车型时，先确认两板要使用的车型、硬件版本和标定版本，再选择同一份配置。串口、DMA、供电引脚归 [installed 配置](../../config/vehicle/installed/README.md) 和板级设备树管理。电机、机构和传感器的实物参数归 `VehicleCalibration` 管理。

## 从标定表到应用

以下路径相对于 `include/robotics/vehicle/`。

| 层次 | 文件 | 职责 |
| --- | --- | --- |
| 数据结构与约束 | [vehicle_calibration.hpp](../../include/robotics/vehicle/vehicle_calibration.hpp) | 定义 `VehicleCalibration`、各子结构和 `constexpr isValid()`。 |
| 具体车型 | [profiles/sentry.hpp](../../include/robotics/vehicle/profiles/sentry.hpp) | `profiles::kSentryCalibration` 保存当前候选参数，默认舵轮集为 `LegacyCandidate`。 |
| 新车起点 | [profiles/template_vehicle.hpp](../../include/robotics/vehicle/profiles/template_vehicle.hpp) | `profiles::kTemplateCalibration` 给出结构完整的占位值，五项确认均为 false。 |
| 编译期选择 | [active_vehicle.hpp](../../include/robotics/vehicle/active_vehicle.hpp) | `activeCalibration()` 返回所选常量的 const 引用，`kActiveCalibration` 是由它初始化的 constexpr 值，再执行 `static_assert(kActiveCalibration.isValid())`。 |
| 参数转换与兼容 | 各 `*_profile.hpp` 和 [calibration.hpp](../../include/robotics/vehicle/calibration.hpp) | 工厂把标定转换为模块配置，旧调用点可继续使用兼容别名。新参数维护在车型文件内。 |

[lib/Kconfig](../../lib/Kconfig) 的 `choice SKYWALKER_VEHICLE_PROFILE` 决定构建选择。默认 `CONFIG_SKYWALKER_VEHICLE_SENTRY` 使用 sentry。选择器按以下顺序判断预处理宏。

| 条件 | 引入与返回 |
| --- | --- |
| 定义 `CONFIG_SKYWALKER_VEHICLE_TEMPLATE` | 优先引入模板并返回 `kTemplateCalibration`。 |
| 否则定义 `CONFIG_SKYWALKER_VEHICLE_PROFILE_HEADER` | 将宏作为头文件路径引入，要求该头导出 `profiles::kCustomCalibration`。 |
| 其余情况 | 引入 sentry 并返回 `kSentryCalibration`。 |

两个 [main()](../applications/main-loop-flow.md) 显式传入 `activeCalibration()`。配置工厂的标定形参采用 `const VehicleCalibration &cal = kActiveCalibration`，已有索引或策略参数仍按原顺序传入。例如云台使用 `yawHardware(cal_)` 和 `frictionHardware(0, cal_)`，底盘使用 `steerHardware(0, cal_)` 和 `swerveConfig(cal_)`。同一套装配应始终传递同一个车型的标定。

| 工厂头文件 | 对应参数 |
| --- | --- |
| [gimbal_profile.hpp](../../include/robotics/vehicle/gimbal_profile.hpp) | 小 Yaw、Pitch 的硬件、轴控制和执行器 |
| [chassis_profile.hpp](../../include/robotics/vehicle/chassis_profile.hpp) / [swerve_profile.hpp](../../include/robotics/vehicle/swerve_profile.hpp) | 舵向、轮驱、轮位、舵轮运动学和底盘执行器 |
| [big_yaw_profile.hpp](../../include/robotics/vehicle/big_yaw_profile.hpp) | 大 Yaw 电机、世界航向跟随和执行器 |
| [manual_profile.hpp](../../include/robotics/vehicle/manual_profile.hpp) | 手动输入、双 Yaw 分配、头部惯性控制和小陀螺 |
| [motion_profile.hpp](../../include/robotics/vehicle/motion_profile.hpp) | 底盘运动适配 |
| [shooter_profile.hpp](../../include/robotics/vehicle/shooter_profile.hpp) | 摩擦轮、拨盘和供球执行器 |

## 编译期检查能发现什么

`VehicleCalibration::isValid()` 要求车型名和两个版本字符串非空，并逐项检查 `gimbal`、`chassis`、`spin`、`big_yaw_heading`、`manual`、`imu`、`shooter`。常见填表错误如下。

| 项目 | 检查要点 |
| --- | --- |
| 电机 | ID 非零，方向为 ±1，减速比、输出上限和速度上限为正，编码器零点小于 8192。`validMotorSet()` 在同一数组内检查重复 ID 和重复的非零 master ID。跨组共用 CAN 还要按实物核对。 |
| 云台 | 小 Yaw 中心严格位于换算后的低、高限之间。Pitch 最小值小于最大值，视觉水平角位于闭区间内。采集延迟非负，周期和命令超时非零。 |
| 底盘 | 几何尺寸为正，两套候选舵向和轮驱数组都需通过检查。旋转时的纵横缩放在 0～1，`spin_heading_lead_s` 在 0～0.25 s。 |
| IMU 与供球 | 三个安装四元数必须有限且不全为零，仍要核实单位化、安装方向和参考代次。摩擦轮与拨盘设定速度不能超过对应电机上限。 |

**结构有效与实物确认分开记录。** `isValid()` 不检查 `confirmations`。默认 sentry 的 `connections`、`imu_mounting`、`vision_execute`、`shooter_constraints` 为 true，`power_model` 为 false。两板用 `connections` 决定是否挂接电机总线和启用 `power1`，云台还用 `imu_mounting` 约束大 Yaw 授权、用 `shooter_constraints` 控制 `allow_feed`。不要把这些值当作实板验收记录或所有路径通用的开关。

## 新增 Infantry 车型的四步清单

1. **复制模板并标识车辆。** 将 `profiles/template_vehicle.hpp` 复制为 `profiles/infantry.hpp`，常量改名为 `kInfantryCalibration`。在 `identity` 中填写 `"infantry"`、`VehicleKind::Infantry`、实际硬件版和标定版。保留五项 false。在同一 `skywalker::robotics::vehicle::profiles` 命名空间内，在新常量定义后导出选择器需要的名字。

   ```cpp
   static_assert(kInfantryCalibration.isValid());
   inline constexpr auto &kCustomCalibration = kInfantryCalibration;
   ```

2. **按实物替换占位值。** 逐路记录 CAN、ID、master ID、方向、传动比（电机轴速 / 输出轴速）、零点、行程和限幅。区分 DJI 电流 A 与 DM 力矩 N·m。测量负载下轮半径、轴距、轮距和大 Yaw 前向零位，核对三套 IMU 安装与参考，填写手动、旋转、跟随及供球参数。每个子系统确认后再更新对应标志及标定版。

   注意 `steer_zero_ticks_by_id` 按 ID 存，模块数组按 FL、FR、RL、RR 存。以 sentry 旧候选为例，模块 ID 顺序为 1、4、2、3，因此 FR 取 `zeros[3]`。用 `chassis.swerve_set` 选择候选，`activeSteer()` 和 `activeWheel()` 读取同一组。

3. **接入构建选择。** 在 `lib/Kconfig` 的车型 choice 内增加布尔项 `SKYWALKER_VEHICLE_INFANTRY`，给 `SKYWALKER_VEHICLE_PROFILE_HEADER` 增加仅在该项启用时生效的条件默认值。示例如下，第二段放在头文件路径配置项下。

   ```kconfig
   config SKYWALKER_VEHICLE_INFANTRY
       bool "Infantry"

   # 在 SKYWALKER_VEHICLE_PROFILE_HEADER 的定义内添加
       default "robotics/vehicle/profiles/infantry.hpp" if SKYWALKER_VEHICLE_INFANTRY
   ```

4. **两板选同一车型并核对身份。** 在受影响的工程中选择新增的 `CONFIG_SKYWALKER_VEHICLE_INFANTRY=y`，重建对应阶段和两板固件。先用无输出观察入口核对启动身份、接线与反馈，再分机构确认方向、限位和停止行为。切换 Hero 时同样替换名称、枚举、常量和选择项。已烧录固件不会随源文件变化自动切换。

## 启动时核对版本

用[诊断日志](debugging.md)查看 `vehicle=<name>`、`hardware=<hardware_revision>`、`calibration=<calibration_revision>`。默认 sentry 的三个字段应对应以下值，应用名和板角色则各自不同。

```text
vehicle=sentry hardware=mc02-installed-20261025-candidate calibration=vehicle-20261025-unverified
```

若两板车型或版本不一致，先核对构建选择和烧录目录，再解释遥测。保留 `candidate` 和 `unverified` 标识，直到有对应的实物记录。
