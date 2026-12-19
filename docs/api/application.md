# 双主控应用与执行器：接口与调用参考

两个正式入口都用 `activeCalibration()` 构造静态 App，调用一次 `init()` 后进入 `run()`。完整启动顺序、云台九阶段、底盘六阶段和异常路径见 [main() 与控制循环](../applications/main-loop-flow.md)。

**接入状态：应用已装配视觉、导航、外置头部 IMU 和发射执行器，实板待确认。** 板载 BMI088 提供载体角速度，底盘使用 v4 世界角速度及大 Yaw 原生展开角反馈。27 项编译、链接通过是 2026-10-25 旧基线；本次文档更新未重新构建、测试、烧录或实板验证，实测功率闭环仍未完成。

## 职责与关联

| 应用或阶段入口 | 持有的对象 | 固定职责 |
| --- | --- | --- |
| [GimbalApp](../../applications/sentry_gimbal/src/gimbal_app.hpp) | RemoteReceiver、RcControlAdapter、CommandManager、板载 BMI088、外置头部 IMU、视觉/导航来源、Yaw/Pitch 和发射电机与执行器、双 Yaw 分配器、UART Endpoint、Diagnostics、BoardIndicator | 遥控与自主来源仲裁、双轴及发射控制、大 Yaw 世界速度和底盘请求 |
| [ChassisApp](../../applications/sentry_chassis/src/chassis_app.hpp) | RefereeReceiver、车体 BMI088、四舵向/四轮驱电机、三个 CanBus、SwerveHardware、ChassisExecutor、大 Yaw 电机/执行器、UART Endpoint、Diagnostics、BoardIndicator | 消费真实板间操作授权，执行四轮与大 Yaw，回传生产状态 |
| `samples/bringup/<阶段>/src/main.cpp` | 只装配对应阶段需要的对象 | 观察、单机构与逐级组合；目录固定角色和机构 |

对象构造、attach/start、线程和循环归各入口所有；应用间只共享纯配置及已有驱动、通信、控制器和执行器 API。`include/robotics/vehicle/` 中的 profile 不隐藏静态电机、启动线程或无限循环。

输入 / 依赖：[命令服务](command.md)、[板间接口](interboard.md)、[线协议 v4](../protocols/interboard-v4.md)、[惯性适配](inertial.md)、[云台执行器](gimbal.md)、[底盘](chassis.md)、[大 Yaw](big-yaw.md)。发射接口及限制见[发射接口](shooter.md)和[云台应用](../../applications/sentry_gimbal/README.md)。

## 装配与调用顺序

1. 从 [独立上车入口表](../../samples/bringup/README.md) 选择当前阶段，不用角色宏、锁 Pitch 宏或额外 conf 改造一个公共入口。
2. CMake 固定加载 `config/vehicle/installed/base.conf`、对应板级 conf 与本地 `prj.conf`；本地 overlay 包含对应共享物理 overlay。核对候选接线及中央标定。
3. 静态 App 构造时按所选车型配置电机、接收器、总线、控制器和执行器。UART DMA 缓冲单独置于文件作用域的 `__nocache` 区。
4. `init()` 先启动 `Diagnostics` 和 `BoardIndicator`，注册来源或回调并启动服务。按 `cal_.confirmations.connections` 挂接电机、启动总线。执行器按依赖调用 `begin()`，接线已确认时再尝试启用 `power1`。记录各项返回值，失败仍进入循环，各路径独立判断就绪。
5. `run()` 用 `core::PeriodicLoop` 按绝对节拍调用 `step()` 和 `sleepUntilNext()`。默认云台 1 ms、底盘 2 ms。先用 `endpoint_.snapshot()` 等接口取得异步输入，再由 `beginCycle()` 取校验时刻。
6. 云台 `RcControlAdapter` 更新解锁和模式，`CommandManager::setOperatorGate()` 返回行为版本。复核会话与版本后执行双轴和供球，按 2 ms 周期提交板间请求。底盘核对接收方 boot ID，更新四轮与大 Yaw。
7. 同一主线程对每条已启动的电机 CAN 各提交一次，更新电机在线位。`BoardIndicator::update()` 驱动 WS2812 和无源蜂鸣器。遥测只借用本轮数据，不延长输入有效期。

各独立上车工程可使用不同的固定装配和通信调度，以各自源码为准。观察工程不会因为物理设备树声明了电机总线就自动注册电机。

## 当前配置来源

| 位置 | 内容 |
| --- | --- |
| `config/vehicle/installed/` | 两板资源、DMA、基础系统输出策略与可选 CAN IMU 后端 |
| `vehicle_calibration.hpp` | `VehicleCalibration` 结构与 `constexpr isValid()` |
| `profiles/sentry.hpp` / `profiles/template_vehicle.hpp` | 当前车型候选与未确认模板 |
| `active_vehicle.hpp` / `calibration.hpp` | 编译期选择、`kActiveCalibration` 与旧接口兼容别名 |
| `gimbal_profile.hpp` / `chassis_profile.hpp` / `swerve_profile.hpp` / `big_yaw_profile.hpp` | 共享硬件、PID 与执行器参数 |
| `manual_profile.hpp` | 最终应用的命令参数、双 Yaw 分配、回中与惯性外环策略 |
| `motion_profile.hpp` / `shooter_profile.hpp` | 底盘运动适配与供球机构配置 |
| `bringup_policy.hpp` / `bringup_chassis_policy.hpp` | 阶段保守动作幅度与电流上限 |
| `diagnostics_config.hpp` | 诊断输出与串口速率 |

上表头文件位于 `include/robotics/vehicle/`。默认 sentry 的 `confirmations` 中，`connections`、`imu_mounting`、`vision_execute`、`shooter_constraints` 为 true，`power_model` 为 false。这些值仍需现场核实。切换配置见[多车型标定](../guides/vehicle-calibration.md)。

云台 CAN1 为小 Yaw 和供球电机，CAN2 为 Pitch，CAN3 为外置头部 IMU，视觉使用 USB CDC。底盘 CAN1/2/3 为舵向、轮驱、大 Yaw。云台 USART10 与底盘 USART1 的板间速率为 1 Mbps。两板均启用诊断与 SirinLink 支持，UART7 为 921600 8N1，实际 DAPLink 接线待确认。

## 授权、时效与观测

遥控解锁及自主档掉线保持的具体条件见[云台应用拨杆说明](../../applications/sentry_gimbal/README.md#拨杆与巡航模式)；左 Down 撤销运行，板间离线或对端重启也有独立恢复边界。板间还保留 boot、命令/原始输入年龄与执行状态生产年龄检查；各字段实际契约见 [v4 规范](../protocols/interboard-v4.md)。

`RunStatus::stamp` 由执行 owner 生产。`SnapshotCache<T>::publish/snapshot` 和 Endpoint 只交换值副本，读取或重发不延长生产数据寿命。电机反馈等待、用户主动停止和输入失效是不同状态，观察时同时看来源年龄、反馈有效性、reason 与执行器状态。

诊断 API、单线程实例所有权及错误边界见[观测接口](telemetry.md)。Log、VOFA 和 SirinLink V2 按固件输出模式使用共享诊断口，不在同口额外 `vofa_init()` 或启动 console/shell。无效反馈有 valid/age，底盘协议摘要尚未提供实测速度/功率，默认零不能当作测量。

## 构建示例

在仓库目录执行，两个应用各自使用固定产物目录：

```sh
west build -b dm_mc02/stm32h723xx applications/sentry_gimbal -d ../build/applications/sentry_gimbal
west build -b dm_mc02/stm32h723xx applications/sentry_chassis -d ../build/applications/sentry_chassis
```

诊断输出选择示例位于共享配置头，修改后按原命令重编译、烧录：

```cpp
inline constexpr DiagnosticOutput diagnostic_output = DiagnosticOutput::Log;
// 看波形时将同一处改为 DiagnosticOutput::Vofa。
```

历史 `samples/robotics/vehicle_integration` 仍保留公共 `vehicle_bench.hpp` 和宏组合，用于理解旧实现；其 `run(power_source, heat_source, home_source)` 不是两个最终应用的当前入口。现场操作以独立工程 README 为准，不沿用历史额外 conf 组合。

## 正文与源码

- [双主控说明](../applications/dual-controller.md) · [独立上车入口](../../samples/bringup/README.md) · [共享物理配置](../../config/vehicle/installed/README.md)
- [云台 main](../../applications/sentry_gimbal/src/main.cpp) · [底盘 main](../../applications/sentry_chassis/src/main.cpp)
- [车型选择](../../include/robotics/vehicle/active_vehicle.hpp) · [诊断接口](../../include/robotics/vehicle/diagnostics.hpp)
- [执行器](../modules/robotics/executors.md) · [历史整车 sample](../../samples/robotics/vehicle_integration/README.md)

[全部接口参考](README.md) · [文档同步清单](../maintenance.md)
