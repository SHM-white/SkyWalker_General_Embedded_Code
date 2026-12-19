# 10 样例索引

`samples/` 中的每个目录都是独立 Zephyr 应用，拥有自己的 `CMakeLists.txt`、`prj.conf`、overlay 和入口。样例用于功能验证和台架观察，不等同于完整机器人固件。

## 0. 当前实车的独立上车工程

现场使用优先从 [samples/bringup 入口表](../../samples/bringup/README.md) 选目录：诊断与 RC/CAN IMU 观察 → 小 Yaw/Pitch 单轴 → 机械/惯性双轴 → 板间只观察 → 大 Yaw/双 Yaw → 固定 FL/FR/RL/RR → 四轮直线与低速行走。共有 21 个独立工程，每个 main 只装配所需对象，不用角色宏或额外 conf 换机构。

所有入口共享 [实车配置](../../config/vehicle/installed/README.md) 和 `include/robotics/vehicle/` 参数，诊断候选为 UART7 / DAPLink，921600 8N1。按固件选择日志、VOFA 或 SirinLink V2，见[调试与观测](../guides/debugging.md)。2026-10-25 的 27 项相关工程编译记录见入口表；实板输入、单机构与组合均待确认。其余本页样例用于学习模块或历史台架，不能由旧目录名推断接线与当前实车一致。

## 1. 基础与算法

| 样例 | 作用 | 主要前提 |
|---|---|---|
| `samples/hello` | 最小启动、UART/VOFA 单通道 | 任一已支持板卡 |
| `samples/control` | PID、前馈、角度、斜坡等控制算法自检 | 任一已支持板卡 |
| `samples/imu_test` | 新接口的单板载 BMI088、EKF、温控、VOFA | MC02 板载传感器与 TIM3 CH4 加热 |
| `samples/status_led` | MC02 板载 WS2812 状态灯自检、满亮度与白色阶梯 | MC02 板载 SPI6 WS2812 |
| [samples/status_buzzer](../../samples/status_buzzer/README.md) | 台架单独检查无源蜂鸣器和提示音 | `buzzer0`。MC02 为 TIM12_CH2 / PB15，MLT-5020，4 kHz 谐振，计数时钟 1 MHz。Type-C 为 TIM4_CH3 / PD14 |
| [samples/imu/dual_imu](../../samples/imu/dual_imu/README.md) | 底盘/载体/头部安装位置观测，原始时间、质量、参考代次及 VOFA | MC02；云台配置另需 DM-IMU-L1 |

```bash
west build -p -b dm_mc02/stm32h723xx -d build/hello samples/hello
west build -p -b dm_mc02/stm32h723xx -d build/control samples/control
west build -p -b dm_mc02/stm32h723xx -d build/imu samples/imu_test
west build -p -b dm_mc02/stm32h723xx -d build/status_led samples/status_led
west build -p -b dm_mc02/stm32h723xx -d build/status_buzzer samples/status_buzzer
```

## 2. 通信样例

| 样例 | 作用 | 操作/观察 |
|---|---|---|
| `samples/communication/dr16` | RemoteReceiver 接收与 18 字节 DR16 解码 | MC02 UART5 接收，独立 VOFA UART 显示 16 通道；console 查看初始化与异常 |
| [samples/communication/vision](../../samples/communication/vision/README.md) | AB 视觉指令独立接收与 VOFA 回显 | MC02 UART7 115200 输入，USART1 输出 |
| `samples/communication/referee` | 裁判串口 CRC 和状态解析 | MC02 USART1，观察权限、功率、buffer 和统计量 |
| [samples/communication/interboard](../../samples/communication/interboard/README.md) | 两块板的 v4 协议与可选 UART/RS485/CAN 传输实验 | 按样例配置配对角色、后端与物理连线；实车正式应用仍固定 UART |

通信样例都只验证消息链路，不自动控制电机。样例级说明还在各自的 `README.md`。

```bash
west build -p -b dm_mc02/stm32h723xx -d build/dr16 samples/communication/dr16
west build -p -b dm_mc02/stm32h723xx -d build/referee samples/communication/referee
west build -p -b dm_mc02/stm32h723xx -d build/interboard-gimbal samples/communication/interboard
west build -p -b dm_mc02/stm32h723xx -d build/interboard-chassis \
  -DEXTRA_CONF_FILE=samples/communication/interboard/chassis.conf \
  samples/communication/interboard
```

当样例选择普通 UART 时，两块板互连使用 TX→RX、RX→TX 和共地，不要把两个板的同名 TX 直接并联；切到 RS485 或 CAN 时须按相应收发器/终端规范接线，不能沿用 UART 直连。参考[三种板间后端](../modules/communication/interboard-transports.md)。

## 3. DJI 电机

| 样例 | 作用 |
|---|---|
| `samples/motor/can_smoke` | 只接收 CAN 帧并输出观察信息，不发送命令 |
| `samples/motor/dji_unified` | GM6020 `Motor`/`CanBus` 低电流台架 |
| `samples/motor/dji_speed_control` | DJI `VelocityMotor` 速度闭环 |
| `samples/motor/dji_position_control` | DJI `PositionMotor` 位置-速度串级，推荐参考 |
| `samples/motor/m2006_speed_control` | M2006 + C610，36:1 输出轴速度环、USB CDC 12 通道与 CAN/反馈诊断 |

```bash
west build -p -b dm_mc02/stm32h723xx -d build/can-smoke samples/motor/can_smoke
west build -p -b dm_mc02/stm32h723xx -d build/dji-speed samples/motor/dji_speed_control
west build -p -b rm_typec -d build/dji-position samples/motor/dji_position_control
```

上机前必须核对 `src/main.cpp` 中的 motor ID、CAN、零点、减速比和限流；GM6020 还必须确认 current loop。先悬空、低电流，再验证正负方向。

## 4. 达妙电机

| 样例 | 控制层 |
|---|---|
| `samples/motor/dm_mit_control` | 原生 MIT 力矩 |
| `samples/motor/dm_velocity_control` | 电机内置速度模式 |
| `samples/motor/dm_position_control` | 电机内置位置-速度模式 |
| `samples/motor/dm_mit_velocity_control` | MIT + SkyWalker 软件速度环 |
| `samples/motor/dm_mit_position_control` | MIT + SkyWalker 软件位置-速度环 |
| `samples/motor/recovery` | DJI 或 DM MIT 掉电/总线恢复台架 |
| `samples/motor/mixed_topology` | DJI 同帧独立组、DM 共用 Master ID、跨 CAN 批量启停与成员独立恢复 |

```bash
west build -p -b dm_mc02/stm32h723xx -d build/dm-mit \
  samples/motor/dm_mit_control
west build -p -b dm_mc02/stm32h723xx -d build/dm-position \
  samples/motor/dm_mit_position_control
```

DM 的 C++ 模式、Master ID、PMAX/VMAX/TMAX 必须和电机实际设置一致。掉电恢复样例只切电机动力，不切 MCU 电源；运行意图仍有效时反馈恢复后自动跟踪最新目标；主动停止后的启动须由用户重新请求。

## 5. 机器人算法台架

| 样例 | 作用 | 是否驱动电机 |
|---|---|---|
| `samples/robotics/command_safety` | RemoteSource → CommandManager 保险与恢复观察 | 否 |
| [samples/robotics/command_manager](../../samples/robotics/command_manager/README.md) | 遥控/视觉/裁判三源仲裁服务观测 | 否，仅消息观测 |
| [samples/robotics/execution_skeleton](../../samples/robotics/execution_skeleton/README.md) | 真实命令服务、独立消费者、生产停更与自动恢复 | 否，执行器模拟 |
| `samples/robotics/yaw_gimbal` | GM6020 Yaw，Hold/Rate/AbsoluteAngle | 是，单电机 |
| `samples/robotics/swerve` | 单物理舵轮：GM6020 舵向 + M3508 驱动 | 是，单模块 |
| `samples/robotics/gimbal_control` | DJI + DM 双轴 Group 云台台架 | 是，双轴联动；确认值来自中央标定 |
| [samples/robotics/command_gimbal](../../samples/robotics/command_gimbal/README.md) | CommandManager → 小 Yaw/Pitch 双轴机械执行器，统一总线提交 | 是，双 CAN；使用共享 PID/标定 |
| [samples/robotics/inertial_gimbal](../../samples/robotics/inertial_gimbal/README.md) | 头部 IMU → 惯性适配 → 机械双轴，锁 Pitch/释放 Pitch 配置 | 是，当前使用 CAN3 头 IMU；安装待实板核对 |
| [samples/robotics/gimbal_shared_can](../../samples/robotics/gimbal_shared_can/README.md) | 小云台、双摩擦轮、拨盘；`big_yaw.conf` 增加无 IMU 板间大 Yaw 手控 | 是，无弹空载，沿用中央接线确认 |
| [samples/robotics/big_yaw](../../samples/robotics/big_yaw/README.md) | 大 Yaw 独立 MIT 软件速度环，连续旋转 | 是，参数与实板状态见各 README |
| [samples/robotics/big_yaw_interboard](../../samples/robotics/big_yaw_interboard/README.md) | 无 IMU：云台板 DR16 右拨杆 Down 经板间通信控制底盘板真实大 Yaw | 是，双角色，沿用中央接线确认 |
| [samples/robotics/dual_yaw_centering](../../samples/robotics/dual_yaw_centering/README.md) | 双板头部惯性保持、中心外环与大 Yaw 内环 | 是，历史双角色入口；优先新固定工程 |
| [samples/robotics/four_swerve](../../samples/robotics/four_swerve/README.md) | 四舵四驱、完整 SwerveChassis、双 CAN 统一提交 | 是，参数与实板状态见各 README |
| [samples/robotics/chassis_power](../../samples/robotics/chassis_power/README.md) | 裁判预算、真实功率测量合同和八电机执行器 | 是，完整功率标定默认关闭 |
| [samples/robotics/shooter_bench](../../samples/robotics/shooter_bench/README.md) | 摩擦就绪、拨盘分度、单发/连发、恢复丢弃和卡滞 | 是，默认空载；loaded 条件缺失时禁用 |
| [samples/robotics/vehicle_integration](../../samples/robotics/vehicle_integration/README.md) | 历史宏组合入口，保留原阶段配置，不再供两个应用共用运行体 | 是，参数与实板状态见各 README |

典型构建：

```bash
west build -p -b dm_mc02/stm32h723xx -d build/command-safety \
  samples/robotics/command_safety
west build -p -b dm_mc02/stm32h723xx -d build/yaw \
  samples/robotics/yaw_gimbal
west build -p -b dm_mc02/stm32h723xx -d build/swerve \
  samples/robotics/swerve
```

`dr16`、`command_safety`、`gimbal_control` 统一使用 `RemoteReceiver`；后两者分别保留 10 ms 命令循环和 5 ms 双轴控制循环。DMA 声明和协议参数由各 sample 提供，接收循环由库管理。接入与返回值见 [13 通信](../modules/communication/communication.md)。

键盘操作和默认 GPIO/CAN 配置见各 sample README 及 `src/board_config.hpp`。

当前实车阶段和操作说明见[独立上车入口](../../samples/bringup/README.md)；[旧逐级整车验证指南](../dev/项目优化与逐级整车验证样例实施指南.md)仅作历史设计背景。上述索引描述代码入口，实板通过状态须以验收记录为准；单舵轮、视觉接收和历史设计方案不表示完成整车闭环。

## 6. applications 与 samples 的区别

| 路径 | 状态 |
|---|---|
| `samples/bringup/` | 当前实车的 21 个固定装配入口，共享物理参数、纯配置和诊断 |
| 其他 `samples/` | 教学或历史台架，接线、USB、角色配置以各样例为准 |
| `applications/sentry_chassis` | `ChassisApp`（2 ms），四舵轮、大 Yaw、实际板间授权；不启用功率闭环 |
| `applications/sentry_gimbal` | `GimbalApp`（1 ms），遥控、CAN3 头 IMU、视觉/导航来源、双轴控制与发射执行器；详见应用 README |

整机应用的配置和线程关系见 [双主控应用](../applications/dual-controller.md)；从遥控到执行器的调用顺序见 [模块联动](../applications/module-integration.md)。

车型选择入口为 `include/robotics/vehicle/active_vehicle.hpp`，见[多车型标定](../guides/vehicle-calibration.md)。所有新入口的源码 TODO 指向硬件端口、模式、机械参数、IMU 安装、索引/热量来源和实测性能；框架入口存在不代表实板通过。`command_gimbal` 另有裁判权限、视觉观察和视觉执行三种配置，视觉执行必须经过头部惯性参考适配。
