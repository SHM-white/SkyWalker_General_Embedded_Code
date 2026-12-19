# 多车型标定与配置选择

> **定位**：说明如何通过 Kconfig 在编译期切换整车实物标定表、如何触发 `constexpr` 静态检查，以及新增步兵/英雄等新车的完整接入步骤。  
> **权威源码 / 配置**：[vehicle_calibration.hpp](../../include/robotics/vehicle/vehicle_calibration.hpp) · [active_vehicle.hpp](../../include/robotics/vehicle/active_vehicle.hpp) · [sentry.hpp](../../include/robotics/vehicle/profiles/sentry.hpp) · [template_vehicle.hpp](../../include/robotics/vehicle/profiles/template_vehicle.hpp) · [lib/Kconfig](../../lib/Kconfig)  
> **核心参数 / 不变量**：两板必须选中同一 `SKYWALKER_VEHICLE_PROFILE` 并在上电日志核对 `vehicle/hardware/calibration` 三元组；`static_assert(kActiveCalibration.isValid())` 仅验证结构与数值边界，不检查五项 `confirmations` 实物确认标志。

## 编译期车型选择与参数流向

板级引脚、串口、DMA 与供电归 [installed 配置](../../config/vehicle/installed/README.md) 与设备树管理；电机 ID、零点、方向、传动比、几何尺寸、IMU 安装与限幅统一归 `VehicleCalibration` 管理。

```mermaid
flowchart LR
    Kcfg["lib/Kconfig<br/>choice SKYWALKER_VEHICLE_PROFILE"]
    Kcfg -->|"SKYWALKER_VEHICLE_SENTRY (默认)"| Sentry["profiles/sentry.hpp<br/>kSentryCalibration"]
    Kcfg -->|"SKYWALKER_VEHICLE_TEMPLATE"| Tpl["profiles/template_vehicle.hpp<br/>kTemplateCalibration"]
    Kcfg -->|"SKYWALKER_VEHICLE_PROFILE_HEADER"| Cust["自定义车型头 (如 infantry.hpp)<br/>导出 profiles::kCustomCalibration"]

    Sentry --> Act["active_vehicle.hpp<br/>activeCalibration() + kActiveCalibration<br/>static_assert(kActiveCalibration.isValid())"]
    Tpl --> Act
    Cust --> Act

    Act --> Fac["7 个 *_profile.hpp 配置工厂<br/>gimbal / chassis / swerve / big_yaw /<br/>manual / motion / shooter"]
    Fac --> GApp["GimbalApp (1 kHz)<br/>云台双轴 + 头部 IMU + 发射"]
    Fac --> CApp["ChassisApp (500 Hz)<br/>四舵轮 + 大 Yaw + 航向保持"]
```

## 1. 文件层次、Kconfig 优先级与七个工厂

下表路径均位于 `include/robotics/vehicle/` 下：

| 层次 | 文件 | 职责 |
| --- | --- | --- |
| 数据结构与校验 | [vehicle_calibration.hpp](../../include/robotics/vehicle/vehicle_calibration.hpp) | 定义 `VehicleCalibration`、各子结构与 `constexpr isValid()`。 |
| 哨兵默认标定 | [profiles/sentry.hpp](../../include/robotics/vehicle/profiles/sentry.hpp) | `profiles::kSentryCalibration` 维护哨兵候选参数，默认舵轮集为 `LegacyCandidate`。 |
| 新车模板起点 | [profiles/template_vehicle.hpp](../../include/robotics/vehicle/profiles/template_vehicle.hpp) | `profiles::kTemplateCalibration` 提供完整合法占位值，五项 `confirmations` 均为 `false`。 |
| 编译期选择器 | [active_vehicle.hpp](../../include/robotics/vehicle/active_vehicle.hpp) | `activeCalibration()` 返回选中常量的 `const` 引用，以 `kActiveCalibration` 初始化并执行 `static_assert(kActiveCalibration.isValid())`。 |
| 参数转换与兼容 | 7 个 `*_profile.hpp` 与 [calibration.hpp](../../include/robotics/vehicle/calibration.hpp) | 将标定结构体转换为各模块 `Config`；旧调用点保留兼容别名，新参数统一写入车型头。 |

[lib/Kconfig](../../lib/Kconfig) 的 `choice SKYWALKER_VEHICLE_PROFILE` 默认选中 `CONFIG_SKYWALKER_VEHICLE_SENTRY`。[active_vehicle.hpp](../../include/robotics/vehicle/active_vehicle.hpp) 按以下严格顺序选择预处理分支：

| 预处理条件（按先后优先级） | 引入头文件与返回值 |
| --- | --- |
| 定义 `CONFIG_SKYWALKER_VEHICLE_TEMPLATE` | 引入 `profiles/template_vehicle.hpp`，返回 `profiles::kTemplateCalibration`。 |
| 否则定义 `CONFIG_SKYWALKER_VEHICLE_PROFILE_HEADER` | `#include CONFIG_SKYWALKER_VEHICLE_PROFILE_HEADER`，要求其导出 `profiles::kCustomCalibration`。 |
| 其余情况 | 引入 `profiles/sentry.hpp`，返回 `profiles::kSentryCalibration`。 |

两板的 [main()](../applications/main-loop-flow.md) 显式传入 `activeCalibration()`。工厂函数的标定形参统一默认 `const VehicleCalibration &cal = kActiveCalibration`，同一套装配须始终传递同一份车型标定：

| 工厂头文件 | 生成配置范围 |
| --- | --- |
| [gimbal_profile.hpp](../../include/robotics/vehicle/gimbal_profile.hpp) | 小 Yaw、Pitch 的硬件、轴控制器与云台执行器 |
| [chassis_profile.hpp](../../include/robotics/vehicle/chassis_profile.hpp) | 舵向、轮驱电机硬件与底盘执行器 |
| [swerve_profile.hpp](../../include/robotics/vehicle/swerve_profile.hpp) | 四轮几何位置、舵轮运动学与速度/转向斜率配置 |
| [big_yaw_profile.hpp](../../include/robotics/vehicle/big_yaw_profile.hpp) | 大 Yaw 电机、世界航向跟随器与执行器 |
| [manual_profile.hpp](../../include/robotics/vehicle/manual_profile.hpp) | 手动映射、双 Yaw 分配、头部惯性视觉控制与小陀螺 |
| [motion_profile.hpp](../../include/robotics/vehicle/motion_profile.hpp) | 底盘世界/车体运动适配 |
| [shooter_profile.hpp](../../include/robotics/vehicle/shooter_profile.hpp) | 摩擦轮、拨盘与供球执行器 |

## 2. 编译期静态检查与确认标志边界

`VehicleCalibration::isValid()` 要求 `vehicle_name`、`hardware_revision`、`calibration_revision` 非空，并递归校验 7 个子结构体，常见拦截图表如下：

| 校验域 | `constexpr isValid()` 检查要点 |
| --- | --- |
| 电机（`MotorCalibration` / `validMotorSet`） | `id != 0`、`direction` 为 `±1`、`gear_ratio > 0`、`effort_limit > 0`、`velocity_limit_rad_s > 0`、`encoder_zero_ticks < 8192`。同数组内禁止重复 `id` 或重复非零 `master_id`（跨组共用同一 CAN 仍须按实物核对）。 |
| 云台（`GimbalCalibration`） | `yaw_low_ticks < yaw_high_ticks < 8192`，且 `yawMinRad() < yaw_center_rad < yawMaxRad()`；`pitch_min_rad < pitch_max_rad` 且 `vision_pitch_horizontal_rad` 落在闭区间内；`vision_capture_latency_s >= 0`；`period_us` 与 `command_timeout_ms` 非零。 |
| 底盘与旋转（`ChassisCalibration` / `SpinCalibration`） | 减速比、轮半径、轴距、轮距均为正；`legacy_*` 与 `reference_*` 两套舵向/轮驱数组全部合法；`spin_forward_scale` / `spin_lateral_scale` ∈ `[0, 1]`；`spin_heading_lead_s` ∈ `[0, 0.25]` s；`min_rate_scale` ∈ `[0, 1)`。 |
| IMU 与供球（`ImuCalibration` / `ShooterCalibration`） | 三组 `sensor_to_body` 四元数各分量有限且不全为零（单位化与实际安装朝向仍须现场确认）；摩擦轮与拨盘目标速度不得超过对应电机的 `velocity_limit_rad_s`。 |

> **结构有效 ≠ 实物验收**：`isValid()` 刻意不检查 `confirmations`。默认 sentry 中 `connections`、`imu_mounting`、`vision_execute`、`shooter_constraints` 为 `true`，`power_model` 为 `false`。两板依据 `connections` 决定是否挂载电机总线并开启 `power1`，云台还依据 `imu_mounting` 约束大 Yaw 授权、依据 `shooter_constraints` 控制 `allow_feed`。切勿把这些配置开关当作实板验收证明。

## 3. 新增车型（Infantry / Hero）四步清单

以下以新增 **Infantry** 为例（新增 **Hero** 时替换相应名称、枚举 `VehicleKind::Hero` 与 Kconfig 符号）：

1. **复制模板并注册导出别名**  
   复制 `include/robotics/vehicle/profiles/template_vehicle.hpp` 为 `profiles/infantry.hpp`，常量改名为 `kInfantryCalibration`，在 `identity` 填写 `"infantry"`、`VehicleKind::Infantry`、实际 `hardware_revision` 与 `calibration_revision`，初始保持五项 `confirmations` 均为 `false`。在 `skywalker::robotics::vehicle::profiles` 命名空间末尾添加静态断言和自定义入口别名：

   ```cpp
   static_assert(kInfantryCalibration.isValid());
   inline constexpr auto &kCustomCalibration = kInfantryCalibration;
   ```

2. **按实物测量替换占位参数**  
   逐路填入 CAN ID、`master_id`、`direction`（安装符号 `±1`）、`gear_ratio`（电机轴速 / 输出轴速）、编码器零点、软限位与限幅（严格区分 DJI 电流 A 与 DM 力矩 N·m）。实测带载轮半径、轴距、轮距和大 Yaw 前向零位，核对三套 IMU 安装四元数与参考代次。每个子系统完成台架核验后再单独置位对应 `confirmations` 并递增 `calibration_revision`。
   - **索引陷阱**：`steer_zero_ticks_by_id` 按电机 ID 顺序存放，而 `legacy_steer` / `reference_steer` 数组按 **FL、FR、RL、RR** 顺序存放。例如 sentry 的模块 ID 为 1、4、2、3，因此 FR 取 `zeros[3]`。`chassis.swerve_set` 同时决定 `activeSteer()` 与 `activeWheel()` 读取哪一套候选表。

3. **接入 Kconfig 编译选项**  
   在 [lib/Kconfig](../../lib/Kconfig) 的 `choice SKYWALKER_VEHICLE_PROFILE` 中加入车型开关，并在 `SKYWALKER_VEHICLE_PROFILE_HEADER` 下补加对应条件默认值：

   ```kconfig
   config SKYWALKER_VEHICLE_INFANTRY
       bool "Infantry"

   # 在 config SKYWALKER_VEHICLE_PROFILE_HEADER 下添加：
       default "robotics/vehicle/profiles/infantry.hpp" if SKYWALKER_VEHICLE_INFANTRY
   ```

4. **双板同选重建与逐级上车**  
   在两板配置中同时启用 `CONFIG_SKYWALKER_VEHICLE_INFANTRY=y`，执行 pristine build 并重新烧录（已烧录固件不会随源码改动自动生效）。先运行无电机输出入口核对启动身份、接线与传感器反馈，再分机构验证方向、限位与停机行为。

## 4. 启动身份与版本核对

切到 UART7 921600 `Log` 模式（见 [声光诊断与遥测观测](debugging.md)），上电首两行会打印车型、硬件版与标定版：

```text
app=<app_name> role=<board_role> vehicle=sentry source=<ver> protocol=4
hardware=mc02-installed-20261025-candidate calibration=vehicle-20261025-unverified uart=... baud=921600
```

若云台与底盘打印的 `vehicle`、`hardware` 或 `calibration` 不一致，先核对两板的 Kconfig 选择与烧录目录，再分析遥测数据。在获得实测验收记录前，请保留 `candidate` 与 `unverified` 后缀。
