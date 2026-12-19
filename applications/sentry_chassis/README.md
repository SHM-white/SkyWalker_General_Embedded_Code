# 哨兵底盘应用

参考 v4 的 `0x0101` 平移以云台系定义。底盘在舵轮运动学之前用大 Yaw 的 `native_unwrapped_position_rad`、前向零位、方向和减速比换算到车体系。J4310 原生角每 25 rad 回绕，因此使用连续展开角。展开参考无效或过期时平移清零。电机报告 Disabled 时允许额外一个停止重试间隔，仍保留原反馈时间戳。

大 Yaw 只接受 `0x0402 mode=0/1`。车体 BMI088 和板间载体航向参与世界速度到关节速度的换算。跟随成功后按执行器关节速度上限限幅。当前 sentry 候选的 `big_yaw_heading.native_acceleration_rad_s2` 为 45 rad/s²。两板启动与断流规则见[共享实车配置](../../config/vehicle/installed/README.md)和 [v4 契约](../../docs/protocols/interboard-v4.md)。

## 源码与主循环

[main.cpp](src/main.cpp) 通过 `activeCalibration()` 构造静态 `ChassisApp`，调用 `init()` 和 `run()`。[chassis_app.hpp](src/chassis_app.hpp) 定义对象和周期数据，[chassis_app.cpp](src/chassis_app.cpp) 负责装配与控制，[chassis_telemetry.hpp](src/chassis_telemetry.hpp) 定义 `BigYawGate`、`BigYawStopTracker` 和遥测接口。

默认每 **2000 µs（500 Hz）** 执行以下六步，详见[启动与主循环流程图](../../docs/applications/main-loop-flow.md)。

1. `acquireSnapshots()` 后取周期时间，`syncPeerSession()` 转发裁判状态，发现对端 boot ID 变化时挂起两个执行器。
2. `stepChassis()` 核对授权和接收方 ID，用展开角换系并执行四舵轮。
3. `stepBigYaw()` 判断请求有效性并跟随世界航向。航向短时丢失时保留 FollowCenter、目标关节速率清零，仍受执行器门控。
4. `commitBuses()` 对已启动的 CAN1 舵向、CAN2 轮驱、CAN3 大 Yaw 各提交一次。
5. `publishPeerState()` 回传底盘状态、大 Yaw 反馈与九台电机在线位。
6. `updateIndicatorsAndTelemetry()` 更新声光与停机记录，再由 `run()` 等待下一绝对节拍。

`BoardIndicator` 驱动 WS2812 和无源蜂鸣器。青灯短闪、静音表示板级运行，琥珀双闪伴两短鸣先查板间链路，蓝灯慢闪伴三短鸣先查电机反馈和航向保持。详见[声光速查表](../../docs/guides/debugging.md)。

## 构建与配置

```sh
west build -b dm_mc02/stm32h723xx applications/sentry_chassis -d ../build/applications/sentry_chassis
```

硬件使用 [chassis.overlay](../../config/vehicle/installed/chassis.overlay)，系统配置固定引用同目录 `base.conf` / `chassis.conf`。参数由 [当前车型标定](../../docs/guides/vehicle-calibration.md)、[chassis_profile.hpp](../../include/robotics/vehicle/chassis_profile.hpp)、[swerve_profile.hpp](../../include/robotics/vehicle/swerve_profile.hpp) 和 [big_yaw_profile.hpp](../../include/robotics/vehicle/big_yaw_profile.hpp) 提供。不要通过角色参数或额外 conf 改成另一个上车应用；先运行 [无输出板间观察与大 Yaw 单项入口](../../samples/bringup/README.md)。

底盘以参考 v4 的新鲜 `0x0101` 命令及 `0x0402` 请求为运行依据，不再要求独立 `0x0301` 授权。左下档由发送端转为停止命令。行走命令必须满足对端在线、接收方 boot 绑定与命令新鲜度；大 Yaw 还独立检查原始输入/命令年龄、许可和本轴反馈。对端 boot 改变时，两执行器均先跨越恢复边界；停止、失联或授权失效时撤销输出，恢复行为由执行器的当前命令与恢复代次约束。

默认是受中央电流上限约束的手动机械链，不启用功率闭环，不以估算功率冒充实测，不宣称已实现裁判约束。当前轮半径、轮距、轴距和舵向零点仍需实车标定。大 Yaw 的 gear_ratio 指 Motor API 接口侧到关节侧速度比；线路目标/反馈均为关节 rad/s，见 [v4 契约](../../docs/protocols/interboard-v4.md)。

## 诊断与 VOFA 通道

[chassis.conf](../../config/vehicle/installed/chassis.conf) 已启用 `CONFIG_SKYWALKER_VEHICLE_DIAGNOSTICS=y`、`CONFIG_SKYWALKER_SIRIN_LINK=y` 和 `CONFIG_SKYWALKER_SIRIN_LINK_CATALOG_CHASSIS=y`。UART7 使用 **921600 8N1**，DAPLink 接线待确认。按固件选择日志、VOFA 或 SirinLink V2。初始化出错后仍进入主循环，失败路径保留诊断。

VOFA 输出 **49 通道**（基础 19 通道 + 30 项扩展，`I19=109`）。运行诊断聚焦大 Yaw，板级声光综合四轮与大 Yaw 状态。

| 通道（从 0 开始） | 含义 |
| --- | --- |
| 5 | 当前大 Yaw DiagnosticReason |
| 6 / 7 | 大 Yaw 实际速度测量有效 / 大 Yaw 执行 Active；四轮运行不再影响通道 7 |
| 8 / 9 | 补偿并限幅后的关节速度目标 / 实测关节速度，rad/s |
| 10 | 大 Yaw 请求的本地接收年龄，ms；不包含请求携带的原始年龄，-1 表示无请求 |
| 11 | 最近一次大 Yaw 中断时的控制周期，µs；首次中断前显示当前周期 |
| 12 | 电机实测力矩，N·m；是否新鲜需结合通道 6 |
| 13 / 14 | 最近一次大 Yaw 中断的 WaitReason / 错误；首次中断前显示当前执行原因和错误 |
| 17 | 当前 MotorState：0 Offline、1 Disabled、2 Enabling、3 Active、4 Fault |
| 18 | 最近一次中断时的入口阻断条件；首次中断前显示当前条件，编号见下文 |

扩展通道（I19～I48，启用扩展布局时追加）：

| 通道 | 含义 |
| --- | --- |
| 19 | 布局标识，固定 109 |
| 20 | 当前 BigYawGate：0 None、1 PeerDisabled、3 BodyGyro、4 PeerImu、5 MissingRequest |
| 21 | 当前执行 WaitReason |
| 22 / 23 / 24 | 云台 `0x0404` 可用 / 世界航向 rad / 世界角速度 rad/s |
| 25 | 底盘 BMI088 的 gyro-z，rad/s；超过 50 ms 为 NaN |
| 26 | 收到的世界速度意图，rad/s |
| 27 / 28 | 航向跟随目标 / 误差，rad |
| 29 | 斜率限制后的关节速度目标，rad/s |
| 30 / 31 / 32 | 原生编码器角 / 展开角 / 展开圈数 |
| 33 / 34 | DM 驱动状态 / 最近电机故障原因 |
| 35 / 36 / 37 | 停机计数 / 停机时间低 16 位 / 高 16 位 |
| 38 / 39 | 航向捕获次数 / 最近捕获原因 |
| 40 | 航向跟随速率积分项 |
| 41 | 停机时的 DM 驱动状态 |
| 42 / 43 | 捕获时间低 16 位 / 高 16 位 |
| 44 | 90° 限幅进入次数 |
| 45 | 上一周期 CAN commit 错误 |
| 46 | 载体补偿前的旧世界速率，rad/s |
| 47 / 48 | 保留，当前恒为 0 |

WaitReason：0 None、1 Command、2 Transport、3 Feedback、4 Reference、5 Configuration、6 Drive、7 Power、8 Cycle。通道 14 优先记录执行错误；中断时执行错误为零则保留电机 `last_fault.error`，该电机错误可能来自此前恢复，须结合通道 13/18 判断。常见 -34 为范围错误，-116 为数据过期，-110 为超时。

通道 18：0 表示入口没有主动改成 Disabled，继续根据通道 13 排查执行器；1 表示收到的请求为 Disabled；3 表示底盘 BMI088 陀螺无效或超过 50 ms；4 表示云台发来的 `0x0404` 载体航向样本无效；5 表示没有可用的大 Yaw 请求，包含接收端因原始年龄过期清空请求的情况。旧的“2=行走命令禁用”分支已删除。

每个控制周期捕获“请求撤回”或“Active 退出”事件，通道 11/13/14/18 保留该事件直至下一次中断或重启，使 2 ms 级的短暂中断不会被 20 ms 输出周期漏掉。左 Down 主动停止也会更新这份记录，因此应保存包含故障发生过程的波形。通道 5/6/7/8/9/10/12/17 始终反映当前值。

先看通道 18 再看 13/14：18=1 时看云台的 `yaw_running`、航向新鲜度和实际小 Yaw 是否越界；18=3/4 时分别检查底盘陀螺/板间 IMU 样本；18=0、13=3 时查 CAN3 反馈及电机状态；13=8 时结合通道 11 检查是否超过 20000 µs。云台侧原有通道 14=-34 且小 Yaw 实测角反复越过软件限位，是上游撤权的直接线索。

尚未进行实板验证；每个方向、停止时限和机构组合结论需现场单独记录。

舵轮只保留逐轮 cos³ 缩速，最终优化角的 0.10/0.40 rad 驱动联锁已删除；参考 2026-10-28
标定以可切换候选保存在 `profiles/sentry.hpp`，默认保留旧值。见
[符号、单位、故障与上车验收](../../docs/dev/哨兵参考工程移植验收.md)。

## 裁判输入与板间转发

底盘使用空闲的原生 USART10：PE2 RX 接裁判 TX，双方共地，115200 8N1；PE3 为 TX，单向接收可不连接。该接口不经过板载 RS485 转换。底盘 USART1 PA9/PA10 仍专用于 1 Mbps（1000000 8N1）板间链路，UART7 用于 921600 8N1 诊断。

`RefereeReceiver` 的帧回调将通过 CRC8/CRC16 的完整原始 A5 帧入队，通过新增 v4 `0x0201` 分片消息传给云台，再由云台 USART1 PA9 TX 以 921600 8N1 转发给导航。未知裁判命令号也保留。底盘同时读取裁判状态，将许可传入底盘执行器，当前 `require_permission=false`。本地季节解码仍沿用默认 RM2027，原始帧转发不受命令号是否受支持影响。

板间单片最多携带 100 字节原始数据，一帧最多 256 字节；帧按当前双板 Boot ID 绑定，排队超过 300 ms、断线或对端重启时丢弃旧帧。控制与状态消息优先，裁判分片只使用剩余发送预算。完整链路需要两块板都烧录本仓库的新应用，旧参考底盘不会发送新增消息。

所有串口 DMA 通道统一声明在全局 [dm_mc02.dts](../../boards/damiao/dm_mc02/dm_mc02.dts)，应用 overlay 只选择角色、波特率和帧格式；详见[全局资源表](../../config/vehicle/installed/README.md)。

大 Yaw 请求只取端点当前值，不为过期请求重新盖章。当前候选前向零位为 `reference_big_yaw_forward_zero_rad=0.048638 rad`，仍待实测。`-2.62 rad` 和 `4dc29fb` 的回滚背景仅见[历史记录](../../docs/dev/archive/双Yaw回滚与控制分工分析.md#大-yaw-全链路统一回滚)。
