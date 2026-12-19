# 哨兵云台应用

当前双 Yaw 控制使用 `DualYawMotionAllocator` 分配小 Yaw 与大 Yaw 运动意图。视觉自瞄使用 CAN3 外置头部 IMU 的世界参考；板载 BMI088 为底盘 v4 `0x0404` 提供载体航向/角速度。历史回滚背景见 [双 Yaw 分析](../../docs/dev/archive/双Yaw回滚与控制分工分析.md)，当前行为以本页和源码为准。

```sh
west build -b dm_mc02/stm32h723xx applications/sentry_gimbal -d ../build/applications/sentry_gimbal
west flash -d ../build/applications/sentry_gimbal
```

VS Code 的 `sentry_gimbal` 使用独立构建目录 `applications/sentry_gimbal/build/dm_mc02/stm32h723xx`；使用哪个目录构建，就从哪个目录烧录。双调试器同时连接时选 `DM MC02 Gimbal DAPLink`。

## 源码与主循环

[main.cpp](src/main.cpp) 用 `activeCalibration()` 构造静态 `GimbalApp`，再调用 `init()` 和 `run()`。[gimbal_app.hpp](src/gimbal_app.hpp) 定义设备与周期状态，[gimbal_app.cpp](src/gimbal_app.cpp) 负责装配和调度。[head_imu_tracker.hpp](src/head_imu_tracker.hpp) 集中头部姿态、手动目标和小陀螺状态，[gimbal_telemetry.hpp](src/gimbal_telemetry.hpp) 定义遥测帧和事件接口。

默认每 **1000 µs（1 kHz）** 执行以下九步，见[启动与主循环流程图](../../docs/applications/main-loop-flow.md)。

1. `acquireSnapshots()` 读取两套 IMU、板间、电机、命令和遥控，再调用 `beginCycle(20000)`。
2. `updateOperatorAuthority()` 评估启动动作、检查对端并核对会话和决策版本。
3. `updateSpin()` 处理手动或巡航小陀螺和转速变化。
4. `evaluateSensors()` 判断载体航向、头部 IMU、关节和对端反馈是否有效。
5. `resolveGimbalCommand()` 处理模式同步 Hold、扫描入口重建和视觉外推。
6. `stepDualYawAndGimbal()` 分配双 Yaw，执行头部直控或编码器路径，再判断大 Yaw 授权。
7. `stepVisionFeedbackAndFeeder()` 更新 AB 反馈和供球执行器。
8. `publishInterboardAndCommit()` 到期时提交板间消息，每轮提交电机 CAN 并更新在线位。
9. `updateIndicatorsAndTelemetry()` 更新声光和遥测，再由 `run()` 等待下一绝对节拍。

`BoardIndicator` 驱动 WS2812 和无源蜂鸣器。青灯短闪且静音表示运行，琥珀双闪伴两短鸣先查遥控或对端，蓝灯慢闪伴三短鸣先查 IMU 和关节反馈。详见[声光速查表](../../docs/guides/debugging.md)。

## 控制链

- 头部就绪且关节有效时，手动 Rate/Hold 由 `ManualHeadTarget` 维护世界目标，与视觉共用 `HeadImuVisionController`。小 Yaw 的行程和速度分配由 `DualYawMotionAllocator` 计算。
- 回退编码器路径时优先使用分配器的关节速度，否则按安装方向用头部目标速率减去新鲜的载体速率。大 Yaw 世界速度意图来自同一分配器的 `big.rate_rad_s`。
- 本地控制周期 1 ms。板间提交与视觉反馈周期均为 **2 ms（500 Hz）**。已启动的 CAN1、CAN2 每个控制周期各提交一次。

外置 IMU 的姿态和角速度需在 20 ms 内，质量为 Tracking 或 Unknown，参考有效，头部 pitch 在惯性适配器范围内。失效时停止视觉控制和姿态回传，手动仍走旧编码器路径。载体航向无效时大 Yaw 目标速率清零，通道仍获权时保留 FollowCenter；板载平面 yaw 仍需上电静止标定。传感器内部归零若未在报文中暴露参考代次，需停止后重建视觉参考。

视觉 USB CDC 使用 AB：反馈 43 字节，四元数顺序 `w,x,y,z`，来自 `snap.head.sample.orientation`，保留采样时间，安装转换当前为单位四元数；不以板载 IMU 或编码器合成替代。接收 29 字节的 yaw/pitch 是同一世界参考下的绝对角，单位 rad，跨 ±π 按最短方向瞄准；不表达多圈转动。大角度目标需要持续发送，新鲜度超时即撤销。

按本次瞄准联调约定，未知弹速/弹量填 0；内部测量时间戳仍无效，不冒充已测值。协议默认仍拒绝缺少弹道数据的反馈，仅本应用显式启用该约定。

## 键鼠键位

遥控器解锁后键鼠即生效，**不再需要右拨杆上拨选择来源**。摇杆与鼠标按轴合并：两路换算成同一归一化角速度后取幅值更大的一路（相等时听摇杆），所以杆推得更猛时压过鼠标、鼠标甩得更快时压过杆；键盘是开关量，摇杆离开死区时该轴听摇杆。

| 输入 | 作用 |
| --- | --- |
| 左摇杆 / W、S、A、D | 底盘前后左右平移 |
| 右摇杆 / 鼠标 X、Y | 云台 Yaw / Pitch 角速度 |
| Shift（单点） | 锁存开关小陀螺；解锁撤销时自动清零 |
| Q / E（按住） | 小陀螺方向反转 / 正转，等同于把拨轮压到满幅；不按时仍按拨轮回中语义 |
| 右拨杆 Down | 拨杆版小陀螺（与 Shift 锁存并联） |
| 鼠标左键 | 发射：单击单发、快速连点连发、长按持续 |
| 鼠标右键 | 摩擦轮 |

摩擦轮（M3508 ID 1/2）和拨盘（M2006 ID 4）由云台板 CAN1 上的 `ShooterExecutor` 执行，与小 Yaw 共用一次 `commit`；速度、方向、每发分度在当前车型的 `cal.shooter`，电流/PID 在 `shooter_profile.hpp`。裁判热量门控尚未接入，当前 `require_heat=false`、`require_permission=false`，只保留执行器自身的反馈就绪、云台 Active 和拨盘位置参考约束。

## 拨杆与巡航模式

巡航（`Cruise`）指云台自动搜索：没有有效视觉目标时低速扫描，出现有效目标时沿用现有视觉跟踪；底盘小陀螺是与之并行的旋转选择。下表所有运动都要求已经解锁：未解锁时拨到巡航位置不会直接启动。

| 左拨杆 | 右拨杆 | 模式与输出 | 遥控掉线后 |
| --- | --- | --- | --- |
| Down | 任意合法位置 | 停止并撤销解锁 | 保持停止 |
| Up | Middle / Up | 现有手动及合并键鼠控制 | 撤销解锁 |
| Up | Down | 现有手动小陀螺控制 | 撤销解锁 |
| Middle | Middle | 普通导航 + 视觉；无目标时 Hold | 保持解锁与该模式 |
| Middle | Up | 云台扫描/视觉跟踪；小陀螺关闭 | 保持解锁与该模式 |
| Middle | Down | 云台扫描/视觉跟踪；小陀螺开启 | 保持解锁与该模式 |

- 解锁：左 Down 建立归中基线，右 Middle，摇杆与拨轮满足 `centered()`（原始值 ±33）后再左 Down→Middle。上电首帧还提供一次性快捷解锁：只要正式配置下的映射判定为“解锁后不会主动产生动作”即可（左上右上、左上右中均满足），不再固定要求右 Middle；右 Down/Shift/Q/E/有效拨轮、非零摇杆或鼠标机构请求、巡航档本身都会拒绝快捷解锁。快捷解锁资格一旦消耗不会因输入回零而重建。
- 掉线保持：只有“最后一帧已接受的有效输入处于左 Middle 且已经解锁”才保持自主运行。重连后新帧立即更新选择（左 Down 先停止），掉线期间的旧摇杆/鼠标/键盘值不参与自主运动。手动档掉线、板间掉线或对端重启会撤权。另需注意，应用配置了 `default_auto_on_boot=true` 和默认 Navigation，上电默认选择与运行中掉线保持分开判断。
- 巡航分工：两档的 `wz` 由本地小陀螺逻辑独占，不与导航 `wz` 相加。右下切右上是“停止请求旋转并按现有减速度回零”，不是物理转速瞬间为零；两档互切不重启视觉会话、不重新捕获扫描 Pitch、不重置减速状态。
- 扫描：Yaw 使用头部世界角速度（`cruise_yaw_rate_rad_s`，0.6 rad/s ≈ 34.4°/s）；Pitch 以 `cruise_pitch_rate_rad_s`（1.6 rad/s）在“进入扫描时的实测角 ± `cruise_pitch_span_rad`（1.0 rad ≈ 57.3°）”之间往返，并与 `cruise_pitch_min_rad`/`cruise_pitch_max_rad`（`pitch_min/max_rad` 内缩 0.02 rad）求交集；速率为 0 时只保持入口角度；幅度必须为正。两者都经同一个双 Yaw 分配器与 `GimbalAxis` 的速率积分执行，视觉接管或退出扫描后重新从当前实测角播种，不会延续上一次视觉目标。参数均在 `manual_profile.hpp`，方向与幅度待实机确认。
- 导航：巡航在无有效导航帧时平移为零（仍发合法零速 `BodyVelocity`），任一轴过期立即归零；普通导航（左中右中）的 `wz` 仍来自导航帧。
- 视觉失效：`VisionMissing/VisionStale/VisionStopped/WaitNewVision` 转入扫描；非法目标、世界参考不匹配、时钟倒退仍保留原拒绝/Hold/Disabled 语义，不用扫描掩盖故障。头部 IMU 不可用时退出视觉直控，仍有权且未被拒绝时转 Hold，否则禁用。

## 配置与资源

| 资源 | 用途 |
| --- | --- |
| CAN1 | GM6020 小 Yaw + M3508×2 摩擦轮 + M2006 拨盘（0x1FF 与 0x200 控制帧、0x207 与 0x201/0x202/0x204 反馈互不冲突） |
| CAN2 | J4310 MIT Pitch |
| CAN3 / imu-can | 专供外置头部 CAN IMU，驱动独占控制器 |
| 板载 BMI088 | 大 Yaw 载体姿态与独立 gyro-z 航向 |
| UART5 | DR16 遥控 |
| USART10 | 底盘 v4 板间链路，1 Mbps（1000000 8N1） |
| USART1 | 导航接收与裁判转发，921600 8N1 |
| USB CDC | 视觉 AB 链路 |
| UART7 / diagnostic-uart | DAPLink 诊断，921600 8N1，接线待确认 |

外置 IMU 沿用 `headSensorConfig()`：主动上报四元数、feedback_id=0x11、slave_id=1，安装转换由 `head_sensor_to_body` 提供，参考为 `head_reference`。头部和载体接收器的轮询间隔均为 500 µs，板载 BMI088 采样周期为 1 ms。已有 CAN 惯性样例的传感器设置继续适用，程序不会替用户改写 IMU 模块参数。

### 调参入口

- [profiles/sentry.hpp](../../include/robotics/vehicle/profiles/sentry.hpp) 保存机械方向、零点、限位、IMU 安装参考和手动速度上限。`vision_pitch_horizontal_rad` 为待实测水平零位。切换车辆见[多车型标定](../../docs/guides/vehicle-calibration.md)。
- `manual_profile.hpp` 提供命令、双 Yaw 分配和头部惯性控制配置，应用调用 `dualYawAllocatorConfig(cal_)` 和 `sentryVisionImuConfig(cal_)`。
- `gimbal_profile.hpp` 提供小 Yaw/Pitch 电机和轴控制参数。底盘侧跟随参数见 `big_yaw_profile.hpp` 和车型的 `big_yaw_heading`。

保留遥控/键鼠、导航、视觉和裁判授权仲裁、变速小陀螺及发射机构。此次需要**同时重新构建并烧录云台和底盘**；编译不能证明实机跟踪性能。

## VOFA 诊断：schema 113，32 通道

当前正式云台选择 `GimbalResponse` 布局，`I0=113`，共 32 个 float（I0～I31），这是 UART7 选择 VOFA 时的布局。`gimbal.conf` 也启用 SirinLink V2 支持，主机解码方式须与固件一致。完整通道、有效位、窗口事件及参数调试见[云台双轴响应 VOFA 通道说明](../../docs/dev/云台双轴响应VOFA通道说明.md)与[逐轮调参手册](../../docs/dev/云台双轴MPC响应逐轮调参手册.md)。旧 schema 112 为 49 通道，不能使用旧通道表解释当前固件。


本次不自动烧录；外置安装转换、方向、实际机械行程和带载响应仍需现场确认。
