# 开发专题与状态记录

本目录收录实施指南、调参手册、设计方案和现场排障记录。查接口、启动顺序和返回值时，先看[文档中心](../README.md)和对应源码。复现历史步骤前，核对固件版本、车型配置和诊断帧格式。

| 阅读目的 | 入口 | 使用范围 |
|---|---|---|
| 按步骤运行样例或调参 | [操作与调参参考](#操作与调参参考) | 先核对参数表与当前配置 |
| 继续设计或填写决策 | [方案与待决事项](#方案与待决事项) | 对照当前实现，确认哪些工作仍有必要 |
| 排查相似故障 | [现场排障记录](#现场排障记录) | 复用排查顺序，按现场固件替换通道号和参数 |
| 查找旧接口的替代入口 | [实施历史](#实施历史) | 追溯方案演进，按表中入口查当前行为 |
| 查阅已被取代的方案 | [已归档](#已归档) | 仅供追溯 |

## 操作与调参参考

### 诊断与云台

使用 VOFA 波形时先识别帧格式。云台响应帧和底盘扩展帧的版本号位于不同通道。

| 帧格式 | 版本标识 | 源码入口 |
|---|---|---|
| 云台 `GimbalResponse` | I0 = 113，共 32 个通道。I7 为状态位，I31 汇总采样窗口内的事件 | [字段定义](../../include/robotics/vehicle/diagnostics.hpp)、[帧编码](../../lib/robotics/vehicle_diagnostics.cpp) |
| 底盘扩展帧 | I19 = 109 | [chassis_telemetry.cpp](../../applications/sentry_chassis/src/chassis_telemetry.cpp) |

| 文档 | 用途与注意事项 |
|---|---|
| [云台双轴响应 VOFA 通道说明](云台双轴响应VOFA通道说明.md) | 按 schema 113 查通道、有效位和窗口事件。应用侧见 [gimbal_telemetry.cpp](../../applications/sentry_gimbal/src/gimbal_telemetry.cpp) |
| [云台双轴 MPC 响应逐轮调参手册](云台双轴MPC响应逐轮调参手册.md) | 按轮次采集、判读和回退。记录每轮使用的 [gimbal_profile.hpp](../../include/robotics/vehicle/gimbal_profile.hpp) 配置 |
| [云台 MPC 轨迹跟踪响应优化实施指南](云台MPC轨迹跟踪响应优化实施指南.md) | 追溯 B1、B2、C 各阶段的控制结构，对照 [GimbalAxis](../../include/robotics/gimbal/gimbal_axis.hpp) 和 [GimbalExecutor](../../include/robotics/gimbal/gimbal_executor.hpp) |
| [云台 MPC 测试 Pitch 最低点排查指南](云台MPC测试Pitch最低点排查指南.md) | 排查 Pitch 最低点和参考异常，采集前核对云台 schema 113 |
| [实车诊断输出编译开关](实车诊断输出编译开关.md) | [构建配置](../../lib/robotics/CMakeLists.txt)用 `CONFIG_SKYWALKER_VEHICLE_DIAGNOSTICS` 控制是否编入诊断实现，关闭时使用头文件中的空实现。启用后可在运行时选择 VOFA、日志或关闭输出，编入 `CONFIG_SKYWALKER_SIRIN_LINK` 后还可选择 SirinLink |

### 电机、状态灯与滤波

| 文档 | 用途与源码入口 |
|---|---|
| [CAN1 单 M3508 电机样例实现指南](CAN1单3508电机样例实现指南.md) | 从 DJI 模板复现单轴速度闭环。上电前区分[样例默认值](../../samples/motor/m3508_can1_speed_control/src/main.cpp)与首次空载调试建议 |
| [MC02-WS2812 状态灯](MC02-WS2812状态灯.md) | 查灯语和[状态灯驱动](../../drivers/led/status_led.cpp)的职责 |
| [卡尔曼滤波设备树取舍分析与迁移指南](卡尔曼滤波设备树取舍分析与迁移指南.md) | 了解采用 C 库的原因，查[接口](../../include/control/kalman_filter.h)和[实现](../../lib/control/kalman_filter.c) |

## 方案与待决事项

| 文档 | 继续工作前先核对 |
|---|---|
| [云台 GimbalAxis 与 Gimbal 分层重构方案](云台GimbalAxis与Gimbal分层重构方案.md) | 已有 `GimbalAxis`、`GimbalExecutor` 和 [DualYawMotionAllocator](../../include/robotics/gimbal/dual_yaw_motion_allocator.hpp)。评估提案中的 `Gimbal`、`DualYawCoordinator` 时先对照这些类的分工 |
| [门控、回退与许可删留决策清单（180 项）](SkyWalker_门控删留决策清单_180项.md) | 清单基于 `main@233cb5349328`。逐项决策前，按符号名重新定位旧行号对应的代码 |

## 现场排障记录

| 文档 | 可复用的步骤与版本限制 |
|---|---|
| [双路电机启动一秒停机定位](双路电机启动一秒停机定位.md) | 2026-10-05 的串口记录。可沿用 CAN 排查顺序，旧 `ready/Group` 判断需对照当前电机快照 |
| [外置 IMU 新固件 RS485 协议不兼容与 NaN 定位指南](外置IMU新固件RS485协议不兼容与NaN定位指南.md) | 追溯 RS485 从主动上报改为请求应答的过程。当前头部 IMU 的 [headSensorConfig()](../../include/robotics/vehicle/gimbal_profile.hpp) 使用 CAN3 主动上报四元数 |
| [大 Yaw 突发跟转诊断操作指南](大Yaw突发跟转诊断操作指南.md) | 复用双板采集流程。原通道表对应 schema 102、103、104、106，采集前按[当前帧格式](#诊断与云台)重新映射 |
| [舵轮零指令停机现场](舵轮零指令停机现场.md) | 对照 CAN2 Bus-off 与零指令停机现象 |
| [rm_typec 设备树 SPI 频率属性诊断指南](rm_typec设备树SPI频率属性诊断指南.md) | 用 BMI08x SPI 节点案例排查编辑器对设备树 binding 的误报 |

## 实施历史

原索引整理于 `dd3f673`（2026-11-15）。下表保留历史指南的阅读入口。文中的“尚未实现”、行号、标定值和接口名都与当时的版本有关。

### 命令、巡航与输入

| 文档 | 现行入口与历史差异 |
|---|---|
| [命令来源注册与后台仲裁服务实施指南](命令来源注册与后台仲裁服务实施指南.md) | [SourceRole](../../include/robotics/command/command_source.hpp) 包含 `Navigation`。容量、`setOperatorGate()` 和 `setPlantState()` 见 [CommandManager](../../include/robotics/command/command_manager.hpp) |
| [安全策略收敛与执行层自恢复实施指南](安全策略收敛与执行层自恢复实施指南.md) | 旧 `GlobalSafetyManager` 流程已变更。分别查 `CommandManager` 的操作许可和各轴的恢复逻辑 |
| [正式哨兵键鼠控制启用指南](正式哨兵键鼠控制启用指南.md) | [gimbal_app.cpp](../../applications/sentry_gimbal/src/gimbal_app.cpp) 已将 `mapper.input_profile` 设为 `KeyboardMouseSelectable`，无需重复修改 `main.cpp` |
| [鼠标发射手势与单双发控制实施指南](鼠标发射手势与单双发控制实施指南.md) | [CommandArbiter](../../include/robotics/command/command_arbiter.hpp) 已持有 `MouseShooterGesture`，文中“业务代码尚未修改”描述的是早期状态 |
| [哨兵空闲巡航与搜索模式规划](哨兵空闲巡航与搜索模式规划.md) | [AutonomousMode](../../include/robotics/messages/remote.hpp) 已包含 `Cruise` 和 `CruiseSpin`，云台使用 [GimbalBehavior::Scan](../../include/robotics/command/command_inputs.hpp) |
| [哨兵巡航模式与遥控掉线保持实施指南](哨兵巡航模式与遥控掉线保持实施指南.md) | 在 [GimbalApp](../../applications/sentry_gimbal/src/gimbal_app.cpp) 中核对巡航选择与 `navigation_hold` 条件。文中的 schema 111 → 112 是历史迁移步骤，当前云台使用 113 |
| [三源命令管理 sample 手工实施指南](三源命令管理sample手工实施指南.md) | [command_manager 样例](../../samples/robotics/command_manager/)已有独立工程，按样例说明核对接线和操作 |

### 云台、双 Yaw 与标定

先由 [active_vehicle.hpp](../../include/robotics/vehicle/active_vehicle.hpp) 确认构建选用的车型，再查 [calibration.hpp](../../include/robotics/vehicle/calibration.hpp) 引用的标定值。模板、自定义车型和默认哨兵配置可能不同。

| 文档 | 现行入口与历史差异 |
|---|---|
| [云台视觉姿态回传与外置 IMU 接管方案](云台视觉姿态回传与外置IMU接管方案.md) | [headSensorConfig()](../../include/robotics/vehicle/gimbal_profile.hpp) 配置 `DmImuCanSource`，采用 CAN3、`ActiveReport` 和 `Quaternion` |
| [双 Yaw 速度加速度分配与视觉轨迹控制方案](双Yaw速度加速度分配与视觉轨迹控制方案.md) | [GimbalApp](../../applications/sentry_gimbal/src/gimbal_app.cpp) 已接入 [DualYawMotionAllocator](../../include/robotics/gimbal/dual_yaw_motion_allocator.hpp) |
| [SkyWalker 双 Yaw 加速度协同控制实施方案](SkyWalker_双Yaw加速度协同控制_实施方案.md) | 正式应用的分配参数见 [manual_profile.hpp](../../include/robotics/vehicle/manual_profile.hpp) 中的 `dualYawAllocatorConfig()` |
| [小 Yaw 机械中心标定指南](小Yaw机械中心标定指南.md) | 可复用中心测量方法。正式云台由分配器回中，`joint_center_rad` 取自 `cal.gimbal.yaw_center_rad`。旧流程使用 `YawCenteringController` |
| [哨兵参考工程对照与大 Yaw 原生速度模式](哨兵参考工程对照与大Yaw原生速度模式.md) | [motion_profile.hpp](../../include/robotics/vehicle/motion_profile.hpp) 选择 `BigYawBackend::NativeVelocity`，文中的“默认关闭”已过时 |
| [哨兵参考工程移植验收](哨兵参考工程移植验收.md) | 旧零位和增益仅供追溯。[哨兵配置](../../include/robotics/vehicle/profiles/sentry.hpp)中的前向参考零位为 0.048638 rad，源码注明仍待硬件确认 |
| [大 Yaw 编码器展开与世界航向闭环标定排障](大Yaw编码器展开与世界航向闭环标定排障.md) | 对照[电机快照](../../include/drivers/motor/motor.hpp)中的 `native_unwrapped_position_rad` 和 [BigYawWorldHeadingFollower 配置](../../include/robotics/vehicle/big_yaw_profile.hpp)。文中零位为历史值 |

### 电机与 CAN

| 文档 | 现行入口与历史差异 |
|---|---|
| [多品牌电机驱动重构架构与手工实施指南](多品牌电机驱动重构架构与手工实施指南.md) | 仍可按 [Motor](../../include/drivers/motor/motor.hpp)、[Group](../../include/drivers/motor/group.hpp)、[CanBus](../../include/drivers/motor/can_bus.hpp) 理解分工。旧 `ready()`、`clearFault()` 调用已过时 |
| [电机 Session 首批实现与接入说明](电机Session首批实现与接入说明.md) | 仅追溯 `MotorSession` 迁移过程，现有速度控制示例见 [CAN1 指南](CAN1单3508电机样例实现指南.md) |
| [电机与 CAN 控制链收敛重构方案](电机与CAN控制链收敛重构方案.md) | 追溯持续目标和逐轴恢复。核对 [VelocityMotor](../../include/control/velocity_motor.hpp) 的目标序号、输出有效性和等待原因，跳过旧 `MotorSession` 接入步骤 |
| [电机持续指令与独立自动恢复重构实施指南](电机持续指令与独立自动恢复重构实施指南.md) | 云台和底盘各有 `main.cpp`，分别创建 [GimbalApp](../../applications/sentry_gimbal/src/main.cpp) 和 [ChassisApp](../../applications/sentry_chassis/src/main.cpp)。正文沿用旧 `vehicle_bench` 入口 |
| [电机驱动审查复核与线程弹性实施指南](电机驱动审查复核与线程弹性实施指南.md) | F1–F6 基于 `bc1e07b`，涉及 `ready()`、`clearFault()` 的结论需按现行电机接口重新判断 |
| [M2006 拨弹盘连续位置目标与卡弹恢复实施指南](M2006拨弹盘连续位置目标与卡弹恢复实施指南.md) | 保留连续位置目标与卡弹恢复思路。旧 `drive.ready()` 和 `Stopping` 状态机需按 `enable()`、`update()` 与电机快照重新核对 |

### 底盘与舵轮

| 文档 | 现行入口与历史差异 |
|---|---|
| [哨兵小陀螺变速提速与前进方向校准实施指南](哨兵小陀螺变速提速与前进方向校准实施指南.md) | 固定 0.5 rad/s 是旧设定。变速曲线见 [spinRateCurveRadS()](../../include/robotics/vehicle/calibration.hpp)，应用侧查 `SpinSpeedProfile` |
| [舵轮参考移植](舵轮参考移植.md) | [底盘应用](../../applications/sentry_chassis/src/chassis_app.cpp)独立装配。[vehicle_integration 样例](../../samples/robotics/vehicle_integration/src/main.cpp)仍引用 `vehicle_bench.hpp` |
| [舵轮已调通源码对照与修改建议](舵轮已调通源码对照与修改建议.md) | 2026-10-02 的对照记录。旧 `ready/Group` 联锁已过时，翻转迟滞和可配置的逐轮 cos³ 补偿见 [swerve.cpp](../../lib/robotics/swerve.cpp) |
| [SkyWalker 底盘方向偏移与小陀螺漂移修复执行任务书](SkyWalker_底盘方向偏移与小陀螺漂移修复_执行任务书.md) | 展开位置与航向跟随已接入。查 [ChassisApp](../../applications/sentry_chassis/src/chassis_app.hpp) 的 `heading_follower_` 和当前车型标定，跳过旧行号和示例零位 |
| [SkyWalker 门控精简修改方案（按 dev 批注）](SkyWalker_门控精简修改方案_按dev批注.md) | 追溯 P1 编译期检查和逐轮 cos³ 补偿。文中的 0.10/0.40 rad 对齐联锁已过时 |

### 板间通信与样例集成

| 文档 | 现行入口与历史差异 |
|---|---|
| [板间通信统一传输接口与三种后端实施指南](板间通信统一传输接口与三种后端实施指南.md) | [传输配置](../../include/communication/interboard/configured_interboard_transport.hpp)支持 UART、RS485 和 CAN。[线上协议](../../include/communication/interboard/interboard_protocol.hpp)的 `kInterBoardProtocolVersion` 为 4 |
| [samples 遥控控制统一改造指南](samples遥控控制统一改造指南.md) | 板间协议已从 v3 升至 v4。样例目录和遥控操作按各自 README 核对 |
| [逐模块上车与协议配置收敛方案](逐模块上车与协议配置收敛方案.md) | 旧索引记录了 21 个 bringup 工程和共享配置。该数量对应当时的工程布局，复现前先核对相应工程，避免重复新建 |
| [项目优化与逐级整车验证样例实施指南](项目优化与逐级整车验证样例实施指南.md) | 复用逐级集成顺序。旧 `RecoveryGate` 步骤已过时，恢复逻辑见[电机与 CAN](#电机与-can) |

## 已归档

以下六篇已由后续方案取代，详见[归档索引](archive/README.md)。仅用于追溯历史决策。

- 云台遥控样例安全策略阅读指南
- 双 Yaw 回滚与控制分工分析
- 命令管理器调用接口简化实施指南
- 哨兵 IMU 航向控制验收
- 小 Yaw 低速偏慢的定位与提速参数指南
- 当前项目完成度分析与后续实施清单

## 维护约定

- 新增方案时登记状态。实施后补充源码入口，移除已失效的操作步骤，保留有用的历史背景。
- 方案完全被取代时移入 `archive/`，同步更新引用链接。
- API 签名、默认值和错误码链接到 `docs/api/` 的对应文档，避免维护两份接口说明。
- 现场排障记录注明固件版本、诊断帧 schema 和通道编号方式。
