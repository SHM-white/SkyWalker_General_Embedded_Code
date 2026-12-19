# 样例索引

> **定位**：按调试目标找到能独立构建的样例、固定上车阶段或正式应用。  
> **权威源码**：[samples](../../samples/) · [实车阶段](../../samples/bringup/) · [applications](../../applications/) · [installed](../../config/vehicle/installed/)  
> **关键参数 / 不变量**：选带 CMakeLists.txt 的工程目录，每个目标独立构建。普通样例与实车的串口分配可能不同。

## 按调试目标选择入口

```mermaid
flowchart TD
    A{"本次要验证什么？"}
    A -->|无电机冒烟| B["samples/control · 算法<br/>samples/motor/can_smoke · CAN 只收"]
    A -->|传感器自检| C["samples/imu_test<br/>samples/imu/dual_imu"]
    A -->|单电机闭环| D{"驱动器类型？"}
    D -->|DJI| E["dji_speed_control / dji_position_control"]
    D -->|达妙| F["dm_velocity_control / dm_mit_velocity_control"]
    A -->|通信链路| G["samples/communication<br/>dr16、vision、referee、interboard"]
    A -->|实车分阶段上车| H["samples/bringup · 21 个固定工程"]
    A -->|正式双主控应用| I["applications/sentry_gimbal<br/>applications/sentry_chassis"]
```

- **通用样例**使用各自的 `prj.conf`、源码和可选 overlay，适合看单个模块或历史组合台架。下方五张表均可点击工程名进入源码目录。
- **[实车分阶段上车](../../samples/bringup/README.md)** 共 21 个固定工程。共享[实车配置](../../config/vehicle/installed/README.md)，直接选目录，无需叠加角色或场景 conf。
- **[正式双主控](../applications/dual-controller.md)** 由[云台应用](../../applications/sentry_gimbal/README.md)和[底盘应用](../../applications/sentry_chassis/README.md)配对运行，分别为 1 kHz 和 500 Hz。

## 实车阶段怎么选

1. [gimbal_io](../../samples/bringup/gimbal_io/) 或 [chassis_io](../../samples/bringup/chassis_io/) 查 UART7 921600 8N1，再用 [gimbal_remote](../../samples/bringup/gimbal_remote/) 和 [gimbal_head_imu](../../samples/bringup/gimbal_head_imu/) 看输入。
2. 小 Yaw 与 Pitch 各自验证编码器，再选机械双轴、惯性单轴和惯性双轴。
3. [云台链路观察](../../samples/bringup/gimbal_link_observe/)配[底盘链路观察](../../samples/bringup/chassis_link_observe/)，先无输出，再大 Yaw、双 Yaw。
4. [gimbal_drive_command](../../samples/bringup/gimbal_drive_command/) 配底盘 FL、FR、RL、RR 各固定轮位工程，再进四轮与低速行走。

> **台架前提**　涉及执行器时先架空或卸载、支撑 Pitch、清空供球机构、准备物理断电。按目标源码核对总线、ID、模式、方向、零点和限幅，先看反馈再使能。工程存在只说明提供了入口。

在仓库根目录执行，替换样例时同时更换 `-d` 目录。

```bash
west build -p -b dm_mc02/stm32h723xx -d build/control samples/control
west build -p -b dm_mc02/stm32h723xx -d build/can_smoke samples/motor/can_smoke
west build -p -b dm_mc02/stm32h723xx -d build/gimbal_io samples/bringup/gimbal_io
west flash -d build/gimbal_io
```

## 基础与算法

| samples/ 下的工程 | 调试目标 | 首查 |
| --- | --- | --- |
| [hello](../../samples/hello/) | 启动与单通道正弦波 | console 和 telemetry-uart |
| [cpp_test](../../samples/cpp_test/) | 最小打印和周期 Tick | 实际入口为 src/main.c |
| [control](../../samples/control/) | 前馈 PID 自检 | console 的通过或失败信息 |
| [imu_test](../../samples/imu_test/) | 板载 BMI088、EKF、温控与遥测 | MC02 SPI2 和加热 PWM |
| [imu/dual_imu](../../samples/imu/dual_imu/) | 比较安装位置、戳、质量和参考代次 | 按角色准备板载或外置 IMU |
| [status_led](../../samples/status_led/) | 盘点颜色和亮度 | MC02 SPI6 WS2812 |
| [status_buzzer](../../samples/status_buzzer/) | 单独播放提示音 | buzzer0，MC02 PB15，Type-C PD14 |

## 通信链路

| samples/communication/ | 调试目标 | 样例配置 |
| --- | --- | --- |
| [dr16](../../samples/communication/dr16/) | DR16 输入与解码 | 查 remote-uart 和本工程遥测配置 |
| [vision](../../samples/communication/vision/) | AB 接收与回显 | UART7 收，USART1 遥测，均 115200 |
| [referee](../../samples/communication/referee/) | 裁判 CRC、权限、功率与缓冲 | MC02 USART1 PA10 RX，115200 |
| [interboard](../../samples/communication/interboard/) | 配对角色、观察 v4 | USART1、USART2 RS485 或 CAN3，按该工程 overlay 配对 |

普通 UART 交叉 TX/RX 并共地。RS485 和 CAN 使用各自收发器及端接。正式视觉走 USB，正式板间使用 1 Mbps UART。详见[通信模块](../modules/communication/communication.md)和[传输后端](../modules/communication/interboard-transports.md)。

## DJI 电机与 CAN

| samples/motor/ | 调试目标 | 观察重点 |
| --- | --- | --- |
| [can_smoke](../../samples/motor/can_smoke/) | 只收 CAN | 总线速率和反馈 ID |
| [dji_unified](../../samples/motor/dji_unified/) | GM6020 基础控制 | 电流模式、Motor 与 CanBus |
| [dji_speed_control](../../samples/motor/dji_speed_control/) | M3508 速度环 | 速度参考和实测 |
| [dji_position_control](../../samples/motor/dji_position_control/) | GM6020 位置环 | 位置到速度的串级输出 |
| [m2006_speed_control](../../samples/motor/m2006_speed_control/) | M2006 速度控制 | 减速比与输出轴速度 |
| [m2006_position_control](../../samples/motor/m2006_position_control/) | M2006 位置控制 | 位置参考与反馈 |
| [m3508_can1_speed_control](../../samples/motor/m3508_can1_speed_control/) | CAN1 上的 M3508 | alias 与速度环 |

## 达妙电机及混合总线

| samples/motor/ | 模式 | 观察重点 |
| --- | --- | --- |
| [dm_mit_control](../../samples/motor/dm_mit_control/) | MIT | 原生指令与力矩 |
| [dm_velocity_control](../../samples/motor/dm_velocity_control/) | 原生速度 | 驱动器内环 |
| [dm_position_control](../../samples/motor/dm_position_control/) | 原生位置速度 | 目标角与速度限制 |
| [dm_mit_velocity_control](../../samples/motor/dm_mit_velocity_control/) | MIT 软件速度环 | 速度误差到力矩 |
| [dm_mit_position_control](../../samples/motor/dm_mit_position_control/) | MIT 软件位置环 | 位置、速度与力矩 |
| [recovery](../../samples/motor/recovery/) | DJI 或 DM MIT | 保持 MCU 供电，观察掉电恢复与新反馈 |
| [mixed_topology](../../samples/motor/mixed_topology/) | 同帧或跨 CAN 分组 | Group 批量启停与故障隔离 |

达妙电机先核对设备模式、Master ID 和 PMAX/VMAX/TMAX。恢复样例在意图仍有效时可能自动恢复输出，见[电机工作链路](../guides/motor-workflow.md)。

## 机器人算法台架

| samples/robotics/ | 调试目标 | 执行器范围 |
| --- | --- | --- |
| [command_safety](../../samples/robotics/command_safety/) | 遥控意图、保险与恢复 | 消息观察 |
| [command_manager](../../samples/robotics/command_manager/) | 多源后台仲裁 | 消息观察 |
| [execution_skeleton](../../samples/robotics/execution_skeleton/) | 消费者、生产停更与恢复 | 模拟执行 |
| [yaw_gimbal](../../samples/robotics/yaw_gimbal/) | Hold、Rate、AbsoluteAngle | 单 Yaw |
| [swerve](../../samples/robotics/swerve/) | 单轮运动学 | GM6020 舵向与 M3508 驱动 |
| [gimbal_control](../../samples/robotics/gimbal_control/) | 双轴分组 | DJI 与 DM |
| [command_gimbal](../../samples/robotics/command_gimbal/) | 仲裁到机械执行 | 小 Yaw 与 Pitch |
| [inertial_gimbal](../../samples/robotics/inertial_gimbal/) | 头部参考和惯性适配 | 双轴，按配置选择 Pitch |
| [gimbal_shared_can](../../samples/robotics/gimbal_shared_can/) | 同总线多机构提交 | 云台与供球 |
| [big_yaw](../../samples/robotics/big_yaw/) | 连续速度执行 | 单大 Yaw |
| [big_yaw_interboard](../../samples/robotics/big_yaw_interboard/) | 跨板请求与反馈 | 双板大 Yaw |
| [dual_yaw_centering](../../samples/robotics/dual_yaw_centering/) | 惯性保持和回中 | 双板双 Yaw |
| [four_swerve](../../samples/robotics/four_swerve/) | 舵轮组合与提交 | 四舵四驱 |
| [chassis_power](../../samples/robotics/chassis_power/) | 裁判预算与功率限制 | 底盘台架 |
| [shooter_bench](../../samples/robotics/shooter_bench/) | 就绪、分度和恢复 | 摩擦轮与拨盘 |
| [vehicle_integration](../../samples/robotics/vehicle_integration/) | 历史组合配置 | 随配置变化，当前上车选 bringup |

需要更换参数时先看[车型标定](../guides/vehicle-calibration.md)。查正式应用中的执行顺序看[主循环](../applications/main-loop-flow.md)。
