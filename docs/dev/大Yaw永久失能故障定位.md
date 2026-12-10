# 大Yaw永久失能故障定位

依据仓库 `0793a43` 的源码和已安装车型配置。实车烧录版本、J4310 寄存器和故障抓包尚未核对，以下根因均标为**假设**。整车断电后仍失能，可能是驱动参数、接线或物理故障跨断电保留，也可能是同一条件在每次上电时重新触发保护。

**首个判据是底盘 CAN3 上有没有 `0x206` 的 Enable 帧，以及随后有没有 `0x011` 的有效响应。** 若只有 Disable 帧，先看底盘 `I20` 和 UART `0x0402`。若有 Enable 帧，沿电机供电、CAN 应答、反馈地址和状态查。若 `I7=1`、实时 DM 状态为 `1` 且 `I29≈0`，先核对速度目标，零速保持可以表现为轴不动。

## 按优先级排查

### 1. 底盘 CAN3 或 J4310 供电持续异常（假设）

底盘先启动 CAN3，再启用 `power1`。应用循环使用启动时的 `power_error`，实际电机端电压和 CAN 发送结果由其他观测点提供。板级 `power1` 是 PC14 控制的 XT30_1，CAN3 配置为 1 Mbit/s。 [applications/sentry_chassis/src/main.cpp:94](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_chassis/src/main.cpp:94) · [boards/damiao/dm_mc02/dm_mc02.dts:64](/home/shm-white/skywalker_ws/skywalker_code/boards/damiao/dm_mc02/dm_mc02.dts:64) · [config/vehicle/installed/common.overlay:34](/home/shm-white/skywalker_ws/skywalker_code/config/vehicle/installed/common.overlay:34)

```cpp
        big_input.transport_ready = big_error == 0 && power_error == 0 && rx.online;
        const auto big_status = big_error == 0 ? big_axis.update(big_input, now_us)
                                               : big_axis.suspend(now_us, WaitReason::Configuration, big_error, true);
```

- **机制与断电复现。** 驱动失电、CAN 线束开路或终端故障可使发送超时、bus-off 或反馈消失。CAN 工作线程会尝试恢复，线路、端子和供电故障会在下一次上电继续存在。启动阶段也可能先于电机上电发送 Disable。若 `can_stop()` 后待完成的发送回调始终未返回，恢复线程会继续等 `in_flight_.busy`，这种卡住要解释整车冷启动失败，须在每次启动重新发生。 [drivers/motor/can_bus.cpp:443](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/can_bus.cpp:443) · [drivers/motor/can_bus.cpp:936](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/can_bus.cpp:936)
- **实车确认。** 在 J4310 接头处测量电源轨从断电到上电的电压，以及尝试使能时的跌落。被动抓底盘 CAN3 的 ACK、错误帧、`0x206` 和 `0x011`。`I20=0`、`I21=3`、`.valid=0` 且 `I34=8/9` 时，优先看 `big_bus.status().last_tx`、`last_recovery` 和控制器错误计数。`I45` 只记录 `commit().error`，CAN 工作线程反复恢复时它仍可为 `0`。姿态相关复现时，同时观察故障角度处的线束应力和电机端电压。 [drivers/motor/can_bus.cpp:257](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/can_bus.cpp:257) · [include/drivers/motor/can_bus.hpp:49](/home/shm-white/skywalker_ws/skywalker_code/include/drivers/motor/can_bus.hpp:49)
- **建议修复。** 修复测得异常的 XT30 供电、接地、CAN 线束或终端。若抓包证实故障只在电机电源建立前触发，将首次协议发送放到电源稳定后，并记录 CAN 停止、重启及待完成回调的结果。

### 2. J4310 持久参数与底盘固件不匹配（假设）

当前源码选择 `NativeVelocity`，`bigYawHardware()` 选 `reference_big_yaw`。实车对应电机 ID `6`、Master ID `0x11`、方向 `-1`、外部传动比 `1`，主控按 `PMAX=12.5`、`VMAX=30`、`TMAX=10` 解码。旧 `big_yaw{2, 0x12, …}` 属于另一套配置。 [include/robotics/vehicle/motion_profile.hpp:9](/home/shm-white/skywalker_ws/skywalker_code/include/robotics/vehicle/motion_profile.hpp:9) · [include/robotics/vehicle/big_yaw_profile.hpp:7](/home/shm-white/skywalker_ws/skywalker_code/include/robotics/vehicle/big_yaw_profile.hpp:7) · [include/robotics/vehicle/calibration.hpp:152](/home/shm-white/skywalker_ws/skywalker_code/include/robotics/vehicle/calibration.hpp:152)

```cpp
inline constexpr MotorCalibration reference_big_yaw{6, 0x11, 1, -1, 10.0f, 10.0f, 0};
```

- **机制与断电复现。** `dm::j4310Velocity()` 创建主控侧配置。执行器检查的 `CommandVelocity` 能力也来自这份配置。驱动器保存的 `CTRL_MODE` 应为 `3`，速度帧用 `0x200 + ID`。若驱动器保存的是 MIT 或位置速度模式，控制帧格式及地址会不匹配。若 `ESC_ID` 变化，命令可能到不了目标电机。若 `MST_ID` 变化，底盘的精确接收过滤会漏掉回复。调参保存或换机带来的差异会跨断电保留。实车是否发生过这些变化仍待确认。 [drivers/motor/motor.cpp:166](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/motor.cpp:166) · [drivers/motor/motor.cpp:240](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/motor.cpp:240) · [drivers/motor/can_bus.cpp:170](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/can_bus.cpp:170) · [达妙 J4310 V1.1 手册](https://damiao.enactic.ai/assets/files/dm-j4310-2ec-v1.1-zh-5d089e0b013d8e2fc203c5b670008a66.pdf#page=8) · [达妙官方 SDK 寄存器定义](https://github.com/dmBots/motor-sdk/blob/main/Python%E4%BE%8B%E7%A8%8B/u2can/DM_CAN.py)
- **实车确认。** 若 `0x206` 有 ACK、底盘持续 `I21=3`、`.valid=0`，先抓全总线，确认电机是否在另一个 Master ID 回包，或 `0x011` 的 `data[0] & 0x0F` 是否为 `6`。再用达妙助手只读导出 `ESC_ID`、`MST_ID`、`CTRL_MODE`、`TIMEOUT`、波特率和三个量程。`PMAX/VMAX/TMAX` 不配套主要会改变测量的换算值。特别是速度被换算到 `|actual_rate| > 10 rad/s` 时，云台会撤掉非零大 Yaw 意图。 [drivers/motor/dm/dm_protocol.cpp:240](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/dm/dm_protocol.cpp:240) · [applications/sentry_gimbal/src/main.cpp:434](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:434)
- **建议修复。** 依据已核对的装车参数统一驱动器和底盘配置。用厂商工具完成必要的参数校正后，冷启动读回复核。若问题只在量程换算，校正量程并重验速度和前向标定。

### 3. DM 保护每次重触发，或清错／使能确认失败（假设）

驱动**会给大 Yaw 发 `ClearError 0xFB`**。前提是上层仍请求使能，且发起新尝试时已有新鲜、有效的故障反馈。没有新鲜故障反馈时选择 Enable。 [drivers/motor/can_bus.cpp:496](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/can_bus.cpp:496) · [drivers/motor/can_bus.cpp:787](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/can_bus.cpp:787)

```cpp
                    motor.attempt_ = fault ? Motor::AttemptKind::ClearFault : Motor::AttemptKind::Enable;
```

```cpp
    clear_confirmed = attempt_ == AttemptKind::ClearFault && attempt_tx_done_ && attempt_tx_completed_order_ != 0u &&
                      callback_order > attempt_tx_completed_order_ && decoded.raw.status == dm::DriveStatus::Disabled;
    const bool enable_confirmed = snapshot_.enabled_requested && attempt_ == AttemptKind::Enable && attempt_tx_done_ &&
                                  attempt_tx_completed_order_ != 0u && callback_order > attempt_tx_completed_order_ &&
                                  decoded.raw.status == dm::DriveStatus::Enabled;
```

- **机制与断电复现。** ClearError 后等待发送完成之后的 `Disabled` 反馈，必要时补发一帧 Disable 探测。Enable 后同样等待发送完成之后的 `Enabled` 反馈，必要时发一帧零速度探测。此配置的主控等待上限为 `3000 ms`，超时后间隔 `100 ms` 再试。若持续存在欠压、过载、机械卡滞，或电机保存的 `TIMEOUT` 短于实际有效命令间隔，冷启动后可再次进入故障。另一种假设是设备只回一帧、探测未获得后续反馈，或反馈回调顺序无法满足上述条件，导致每次握手都超时。 [drivers/motor/motor.cpp:786](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/motor.cpp:786) · [drivers/motor/can_bus.cpp:478](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/can_bus.cpp:478) · [drivers/motor/can_bus.cpp:804](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/can_bus.cpp:804) · [达妙 J4310 V1.1 手册](https://damiao.enactic.ai/assets/files/dm-j4310-2ec-v1.1-zh-5d089e0b013d8e2fc203c5b670008a66.pdf#page=9)
- **实车确认。** 对齐 `I33`、`I41` 和 CAN 反馈的高半字节。`0x8` 超压、`0x9` 欠压、`0xA` 过流、`0xB` MOS 过温、`0xC` 线圈过温、`0xD` 通信丢失、`0xE` 过载。`I34=3` 是 `DriveFault`，`4` 是意外掉使能，`7` 是握手超时。记录 `FB → 0x06 → FC → 0x16` 是否完整，`0x06/0x16` 均指 `0x011` 的首字节。若总线上有 `0x16`，而 `.extra0` 长期为 `Enabling=2`，进一步比对 RX 回调顺序与 `attempt_tx_completed_order_`。主控的命令 `20 ms`、反馈 `50 ms` 与驱动器自己的 `TIMEOUT` 分别核对。 [include/drivers/motor/dm_protocol.hpp:15](/home/shm-white/skywalker_ws/skywalker_code/include/drivers/motor/dm_protocol.hpp:15) · [include/drivers/motor/motor.hpp:51](/home/shm-white/skywalker_ws/skywalker_code/include/drivers/motor/motor.hpp:51) · [include/robotics/vehicle/big_yaw_profile.hpp:16](/home/shm-white/skywalker_ws/skywalker_code/include/robotics/vehicle/big_yaw_profile.hpp:16)
- **建议修复。** 按状态码修复电源、散热、负载或通信故障。若确认是 `0xD`，依据抓到的最大有效指令间隔和驱动固件的时间单位校正 `TIMEOUT`。若确认是回复时序，按该版驱动的实测行为增加有界的状态探测，继续要求当前操作代次的新鲜设备状态。

### 4. 云台载体平面航向锁存，或底盘陀螺持续无效（假设）

云台 `heading_fresh` 来自**板载 BMI088 载体**平面航向。底盘还要求自己的 BMI088 陀螺处于 `Running`，采样在 `50 ms` 内且有限。云台外置 CAN3 头部 IMU 是另一条输入，手动模式有编码器回退。 [applications/sentry_gimbal/src/main.cpp:124](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:124) · [applications/sentry_gimbal/src/main.cpp:349](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:349) · [applications/sentry_gimbal/src/main.cpp:660](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:660) · [applications/sentry_chassis/src/main.cpp:188](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_chassis/src/main.cpp:188)

```cpp
        if (interval > max_gap_us) {
            if (calibrated_)
                return block(State::SampleGap); // Unobserved rotation cannot be reconstructed.
            clearCalibration();
        }
```

```cpp
            if (follow_error < 0) {
                big_input.request.mode = BigYawMode::Disabled;
                big_gate = body_gyro_valid ? BigYawGate::PeerImu : BigYawGate::BodyGyro;
            }
```

- **机制与断电复现。** 云台载体平面航向校准后，陀螺采样间隔超过 `20 ms` 或时间倒退会进入 `blocked_`，后续采样直接返回前次状态。该锁存位于 RAM，能解释运行中突然失能。冷启动仍失败需要采样故障再次发生，或启动时一直收集不到静止校准窗口。代码要求先等待 `1 s`，随后累计至少 `1 s`、`800` 个满足条件的样本，陀螺模长须小于 `0.05 rad/s`。固定安装偏差会改变轴向和补偿结果，代码中的软件航向零点在校准时重新建立。 [include/control/planar_yaw.hpp:18](/home/shm-white/skywalker_ws/skywalker_code/include/control/planar_yaw.hpp:18) · [include/control/planar_yaw.hpp:81](/home/shm-white/skywalker_ws/skywalker_code/include/control/planar_yaw.hpp:81) · [lib/robotics/imu_heading.cpp:12](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/imu_heading.cpp:12)
- **实车确认。** 底盘 `I20=3` 时看 `I25` 和底盘 BMI088 采样。`I20=4` 时看 `I22–I24`、UART `0x0404` 的有效位、年龄、`zero_generation` 和目标 boot ID。若云台已经发 `Disabled`，底盘通常显示 `I20=1`，此时从云台 schema 113 看 `I27` 载体角速度及 `I31` 的 bit 19，再读 `planar_yaw.state`、采样间隔和 `ImuReceiver::status().init_error`。`start()` 成功只表示接收线程已启动。 [applications/sentry_gimbal/src/main.cpp:913](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:913) · [applications/sentry_gimbal/src/main.cpp:950](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:950) · [drivers/imu/imu_receiver.cpp:54](/home/shm-white/skywalker_ws/skywalker_code/drivers/imu/imu_receiver.cpp:54)
- **建议修复。** 修复 BMI088 的 SPI、供电或采样调度。确认为参考丢失时，可在失能和静止条件下重新校准，发布递增的参考代次，让底盘重新捕获实测航向。恢复条件仍由新鲜采样和授权共同决定。

### 5. 云台小 Yaw 未就绪，或本地运行授权被撤销（假设）

大 Yaw 的请求模式取决于云台这一周期的小 Yaw 反馈参考和实际控制输出。 [applications/sentry_gimbal/src/main.cpp:680](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:680)

```cpp
        const auto center_yaw = yaw.snapshot();
        const bool center_joint_valid = center_yaw.feedback_fresh && center_yaw.position_reference_valid &&
                                        bool(center_yaw.feedback.valid & motor::FeedbackPosition);
        const bool yaw_running = gimbal.yawTelemetry().output_valid;
        const bool big_channel_ready = setup_ready && operator_authorized && gimbal_allowed && decision_matches &&
                                       peer_state.online && installed::imu_mounting_confirmed && heading_fresh &&
                                       center_joint_valid && yaw_running;
```

- **机制与断电复现。** 小 Yaw CAN1 反馈丢失、位置参考未建立、控制周期超限、遥控或命令会话失效，都能让云台每 `2 ms` 继续生产 `Disabled` 请求。板间掉线或对端 boot ID 变化会调用 `controls.withdraw()`。持续的反馈故障、物理拨杆停在 Safe，或同一命令源始终无法提供有效会话，均可在重启后重现。当前应用启用了默认上电自主逻辑，实际授权须看当前遥控和会话状态。 [applications/sentry_gimbal/src/main.cpp:206](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:206) · [applications/sentry_gimbal/src/main.cpp:266](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:266) · [lib/robotics/gimbal_executor.cpp:62](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/gimbal_executor.cpp:62) · [samples/robotics/common/rc_controls.hpp:184](/home/shm-white/skywalker_ws/skywalker_code/samples/robotics/common/rc_controls.hpp:184)
- **实车确认。** 底盘 `I20=1`、`I21=1` 且 UART `0x0402` 持续为 `Disabled` 时，看云台 `I7` 的 bit 17（大 Yaw 通道就绪）、bit 15（小 Yaw 关节有效）、bit 7（小 Yaw 本周期执行），以及 `I8`、`I14`、`I30`。小 Yaw 是 GM6020 ID `7`。按驱动计算，云台 CAN1 实际反馈为 `0x20B`、电流命令为 `0x2FE`，抓包应以这两个 ID 为准。 [applications/sentry_gimbal/src/main.cpp:860](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:860) · [include/robotics/vehicle/calibration.hpp:65](/home/shm-white/skywalker_ws/skywalker_code/include/robotics/vehicle/calibration.hpp:65) · [drivers/motor/motor.cpp:128](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/motor.cpp:128)
- **建议修复。** 恢复小 Yaw 电流模式、CAN 反馈及可信绝对参考，或修复首个失败的授权、会话、周期条件。给 `big_channel_ready` 的各项前提增加独立诊断位，以便现场区分同为 `Disabled` 的原因。

### 6. 双板 UART、协议或启动会话每次重新失败（假设）

Endpoint 从当前心跳绑定大 Yaw 的 `receiver_boot_id`。对端上线或换 boot ID 时，会记录生产序号基线，要求下一条新鲜请求越过基线。 [lib/communication/interboard_endpoint.cpp:309](/home/shm-white/skywalker_ws/skywalker_code/lib/communication/interboard_endpoint.cpp:309) · [lib/communication/interboard_endpoint.cpp:428](/home/shm-white/skywalker_ws/skywalker_code/lib/communication/interboard_endpoint.cpp:428)

```cpp
                request.receiver_boot_id = peer_boot_;
                if (!next.online || !current || request.mode != BigYawMode::FollowCenter ||
                    !std::isfinite(request.target_rate_rad_s)) {
                    request.mode = BigYawMode::Disabled;
                    request.target_rate_rad_s = 0;
                    request.permission.enabled = false;
                }
```

- **机制与断电复现。** 心跳的在线判定依赖接收新鲜度，心跳发送独立于电机是否就绪。两端 UART 引脚、波特率、板角色、协议布局或固件版本固定不匹配时，每次开机都会失败。当前 overlay 的板间口为底盘 USART1、云台 USART10，两端 `2,000,000 baud`。大 Yaw 执行器检查的是 `r.receiver_boot_id`。`rx.control.receiver_boot_id` 那处检查的作用对象是底盘轮系命令。 [config/vehicle/installed/chassis.overlay:3](/home/shm-white/skywalker_ws/skywalker_code/config/vehicle/installed/chassis.overlay:3) · [config/vehicle/installed/gimbal.overlay:33](/home/shm-white/skywalker_ws/skywalker_code/config/vehicle/installed/gimbal.overlay:33) · [lib/communication/interboard_link.cpp:151](/home/shm-white/skywalker_ws/skywalker_code/lib/communication/interboard_link.cpp:151) · [applications/sentry_chassis/src/main.cpp:143](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_chassis/src/main.cpp:143) · [lib/robotics/big_yaw_executor.cpp:73](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/big_yaw_executor.cpp:73)
- **实车确认。** `I20=5`、`.age_ms` 无效时查两方向 `0x0001` 心跳和 `0x0402` 的生产序号、source/command age。若 `I20=0` 且 `I21=2`，比对 `0x0402` 的目标 boot ID 与底盘本次 boot ID，同时核对 `power_error`。若心跳正常但 `I20=4`，检查 `0x0404` 的 32 字节布局、样本序号和目标 boot ID。查看 `parser_stats.version_errors`、`crc_errors` 和 `rejected_frames`。 [lib/communication/interboard_parser.cpp:56](/home/shm-white/skywalker_ws/skywalker_code/lib/communication/interboard_parser.cpp:56) · [lib/communication/interboard_codec.cpp:300](/home/shm-white/skywalker_ws/skywalker_code/lib/communication/interboard_codec.cpp:300) · [lib/communication/interboard_codec.cpp:380](/home/shm-white/skywalker_ws/skywalker_code/lib/communication/interboard_codec.cpp:380)
- **建议修复。** 按实际 overlay 修正 TX/RX、共地和串口速率，核对两板角色，使用配套的 v4 固件。会话恢复应继续等待当前 boot ID 下的新鲜请求。

### 7. 固定启动配置错误，每次进入同一阻塞状态（假设）

底盘只在启动时执行 `attach/start/begin` 和 `regulator_enable`。`begin_attempted_` 会阻止同一运行中的重复 `begin()`。 [applications/sentry_chassis/src/main.cpp:92](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_chassis/src/main.cpp:92) · [lib/robotics/big_yaw_executor.cpp:9](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/big_yaw_executor.cpp:9)

```cpp
int BigYawExecutor::begin() {
    if (begin_attempted_)
        return -EALREADY;
    begin_attempted_ = true;
```

- **机制与断电复现。** 当前两份 `prj.conf` 都启用了 DM、板间 Endpoint 和大 Yaw 模块。源码中的 `connections_confirmed=true`、`imu_mounting_confirmed=true`，原生速度后端令 `native_velocity_mode_confirmed=true`。若实车镜像使用旧配置、错误 overlay、冲突的 CAN 所有者或不匹配的后端，同一初始化错误会在每次上电重现。`begin_attempted_` 随对象重新初始化。 [applications/sentry_chassis/prj.conf:4](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_chassis/prj.conf:4) · [applications/sentry_gimbal/prj.conf:4](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/prj.conf:4) · [include/robotics/vehicle/calibration.hpp:14](/home/shm-white/skywalker_ws/skywalker_code/include/robotics/vehicle/calibration.hpp:14) · [include/robotics/execution/big_yaw_executor.hpp:70](/home/shm-white/skywalker_ws/skywalker_code/include/robotics/execution/big_yaw_executor.hpp:70)
- **实车确认。** `I21=5` 或 `.reason=InitFailed` 时记录 `big_yaw`、`motor_rail`、`interboard` 启动结果和 `.error`。CAN 拓扑、设备就绪、所有权冲突可分别从 `-EADDRINUSE`、`-ENODEV`、`-EBUSY` 追查。若 `I21=8` 持续出现，检查 `dt_us` 是否反复超过 `20 ms`。该分支保留使能请求，但本周期跳过新速度输出。 [drivers/motor/can_bus.cpp:101](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/can_bus.cpp:101) · [drivers/motor/can_bus.cpp:203](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/can_bus.cpp:203) · [lib/robotics/big_yaw_executor.cpp:84](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/big_yaw_executor.cpp:84)
- **建议修复。** 依据第一个失败的启动步骤修正实车镜像、overlay 或设备所有权。若实测是电源建立或外设就绪时序造成的可恢复启动错误，应在启动层增加有界重试，并保留首次失败和最终结果。

## 请求、CAN 输出与反馈闭环

1. **云台生产请求。** 分配器根据小 Yaw 关节反馈、头部运动意图和载体速率计算大 Yaw 世界速率。`big_channel_ready` 决定 `FollowCenter` 或 `Disabled`。`peer_feedback_valid` 和 `allocation.enabled` 决定是否给出非零意图，所以具备本地前提时会先发 `FollowCenter + 0`。`request.permission` 随报文编码和解码，当前板间发送和底盘执行以请求模式、会话及新鲜度为门控，执行器未读取该权限字段。 [applications/sentry_gimbal/src/main.cpp:538](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:538) · [applications/sentry_gimbal/src/main.cpp:735](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:735) · [lib/communication/interboard_codec.cpp:300](/home/shm-white/skywalker_ws/skywalker_code/lib/communication/interboard_codec.cpp:300) · [lib/robotics/big_yaw_executor.cpp:67](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/big_yaw_executor.cpp:67)
2. **UART 转发。** `submitBigYaw()` 交给 Endpoint。v4 `0x0402` 是 36 字节载荷，接收方经版本、CRC、会话和序号处理后取请求。请求的源年龄和命令年龄加上本地等待时间须在 `100 ms` 内，重发不延长原请求寿命。`0x0404` 载体航向走独立消息，底盘核对会话及 `50 ms` 时限。 [lib/communication/interboard_endpoint.cpp:147](/home/shm-white/skywalker_ws/skywalker_code/lib/communication/interboard_endpoint.cpp:147) · [lib/communication/interboard_link.cpp:76](/home/shm-white/skywalker_ws/skywalker_code/lib/communication/interboard_link.cpp:76) · [include/robotics/messages/interboard.hpp:101](/home/shm-white/skywalker_ws/skywalker_code/include/robotics/messages/interboard.hpp:101)
3. **底盘执行。** `BigYawWorldHeadingFollower` 用载体航向和底盘陀螺将世界速率换为关节速率。执行器先调 `drive_.enable()`，取得 `Active`、`output_permitted` 和新鲜速度反馈后才调用 `setVelocity()`。关节速率上限为 `10 rad/s`，按方向 `-1`、比值 `1` 换算，以 `30 rad/s²` 限制电机轴目标变化。撤权会调用 `drive_.disable()`，由驱动撤销待发运动命令和协议尝试。 [applications/sentry_chassis/src/main.cpp:183](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_chassis/src/main.cpp:183) · [lib/robotics/big_yaw_executor.cpp:34](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/big_yaw_executor.cpp:34) · [lib/robotics/big_yaw_executor.cpp:117](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/big_yaw_executor.cpp:117) · [drivers/motor/motor.cpp:338](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/motor.cpp:338)
4. **CAN 发送及反向反馈。** `setVelocity()` 只暂存目标，`big_bus.commit()` 发布给 CAN 工作线程，实际由 `can_send()` 发送。反馈经 `0x011` 精确过滤、标准数据帧 DLC 8 校验、帧内 ID `6` 校验，再由 `acceptDmFeedback()` 更新状态。`BigYawExecutor::feedback()` 用新鲜速度生成 `.valid` 和实际关节速率，另用执行状态生成 `.armed`。底盘发布 UART `0x0403`，Endpoint 按 `100 ms` 状态寿命淘汰旧反馈，云台再筛选有效性和速度范围。新鲜反馈在电机失能时也可令 `.valid=1`。 [drivers/motor/motor.cpp:558](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/motor.cpp:558) · [drivers/motor/can_bus.cpp:355](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/can_bus.cpp:355) · [drivers/motor/can_bus.cpp:735](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/can_bus.cpp:735) · [lib/robotics/big_yaw_executor.cpp:160](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/big_yaw_executor.cpp:160) · [lib/communication/interboard_endpoint.cpp:476](/home/shm-white/skywalker_ws/skywalker_code/lib/communication/interboard_endpoint.cpp:476)

| 底盘 CAN3 标准帧 | DLC | 抓包识别 |
| --- | ---: | --- |
| `0x206` | 8 | `FF FF FF FF FF FF FF FC` 使能 |
| `0x206` | 8 | `FF FF FF FF FF FF FF FB` 清错 |
| `0x206` | 8 | `FF FF FF FF FF FF FF FD` 停止或清错后的探测 |
| `0x206` | 4 | 小端 `float` 电机轴速度，`00 00 00 00` 为零速目标或探测 |
| `0x011` | 8 | `data[0]` 低四位为 `6`，高四位为移位后的 DM 状态。`0x06` 为失能，`0x16` 为使能。末两字节为 MOS 和转子温度 |

帧号由速度偏移 `0x200` 加电机 ID 得到，特殊命令使用相同地址映射。 [drivers/motor/dm/dm_protocol.cpp:99](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/dm/dm_protocol.cpp:99) · [drivers/motor/dm/dm_protocol.cpp:197](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/dm/dm_protocol.cpp:197) · [drivers/motor/dm/dm_protocol.cpp:252](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/dm/dm_protocol.cpp:252)

## 底盘诊断字段

仓库默认 `base.conf` 将 `CONFIG_SKYWALKER_VEHICLE_DIAGNOSTICS` 设为 `n`，底盘配置未覆盖，云台配置设为 `y`。若底盘是默认镜像，应先用 UART 和 CAN 抓包定位。有诊断的底盘镜像以 `I19=109` 识别本文布局。 [config/vehicle/installed/base.conf:22](/home/shm-white/skywalker_ws/skywalker_code/config/vehicle/installed/base.conf:22) · [config/vehicle/installed/chassis.conf:1](/home/shm-white/skywalker_ws/skywalker_code/config/vehicle/installed/chassis.conf:1) · [config/vehicle/installed/gimbal.conf:10](/home/shm-white/skywalker_ws/skywalker_code/config/vehicle/installed/gimbal.conf:10) · [applications/sentry_chassis/src/main.cpp:289](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_chassis/src/main.cpp:289)

| 字段 | 现场判读 |
| --- | --- |
| `I20` / `I21` | 当前应用门控 / 执行原因。`I20` 的 `0` 无前置门控、`1` 对端发失能、`3` 底盘陀螺、`4` 对端航向、`5` 请求缺失或过期。`I21` 的 `1` 命令、`2` 传输、`3` 反馈、`5` 配置、`6` 驱动、`8` 周期。 |
| `I22–I29` | 对端航向有效位、航向和角速度、底盘陀螺 Z、原始世界意图、捕获目标、航向误差、限加速度后的关节速度。`I29` 表示已暂存速度。 |
| `I30–I34` | 原生编码角、展开角、跨度计数、最后收到的 DM 状态、最近驱动故障。`I33` 可以保留旧值，须结合 `.valid` 或实际 CAN 时间戳看新鲜度。 |
| `I35–I44` | 停止次数、最近停止时间、最近停止时 DM 状态为 `I35–I37` 和 `I41`。航向捕获次数、原因、积分、捕获时间和钳位次数为 `I38–I40`、`I42–I44`。 |
| `I45–I48` | `I45` 是 CAN 提交错误，`I46` 是底盘补偿前的世界速率，`I47/I48` 保留。 |
| `diagnostics.status` | `.valid` 为速度反馈可用，`.enabled` 为执行器 `armed`。`.age_ms` 是请求本地接收年龄。`.extra0` 是 `MotorState`，`0/1/2/3/4` 对应 `Offline/Disabled/Enabling/Active/Fault`。出现过停止后，`.detail`、`.extra1`、`.dt_us` 优先保留最近停止值，`.error` 也优先取启动或停止错误。实时原因看 `I20/I21`。 |

字段定义与编码见 [applications/sentry_chassis/src/main.cpp:27](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_chassis/src/main.cpp:27) · [applications/sentry_chassis/src/main.cpp:245](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_chassis/src/main.cpp:245) · [applications/sentry_chassis/src/main.cpp:329](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_chassis/src/main.cpp:329) · [lib/robotics/vehicle_diagnostics.cpp:136](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/vehicle_diagnostics.cpp:136)

## 已核对并排除的候选

- **正式应用运行时写 MCU 闪存，保存了失能标志。** 在两应用及相关调用链中未找到 Flash、Settings、NVS 或备份 SRAM 的写入或恢复路径。仓库确有可选 `matrix_storage_save()` 调用 `zms_write()`，两应用没有启用该存储模块，也没有调用其读写接口。DM 的 `reseedPosition()` 只更新 RAM 中的位置偏移、反馈参考和代次。 [lib/matrix/CMakeLists.txt:3](/home/shm-white/skywalker_ws/skywalker_code/lib/matrix/CMakeLists.txt:3) · [lib/matrix/matrix.c:86](/home/shm-white/skywalker_ws/skywalker_code/lib/matrix/matrix.c:86) · [drivers/motor/motor.cpp:573](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/motor.cpp:573)
- **当前固件主动或意外发出 SaveZero／写保存寄存器。** `0xFE` 只出现在 DM 特殊命令定义和编码器允许列表。实际 `CanBus` 调用只传 `0xFB/FC/FD`。候选帧和协议帧以 `{}` 初始化，特殊帧明确写满 8 字节，速度帧只有 4 字节，无法形成 `FF FF FF FF FF FF FF FE`。通用 MIT 编码器的极限字段可拼出特殊命令字节型，但装车大 Yaw 的目标和探测都走速度帧。底盘 CAN3 只挂 `big_drive`，Pitch 在云台 CAN2，反馈同为 `0x11` 的外置 IMU 在云台的独立 CAN3。代码无厂商 `0x7FF` 参数写入 `0x55` 或保存 `0xAA` 发送路径。实车若抓到此类帧，应核对实际连线、外部调参节点和烧录镜像。 [applications/sentry_chassis/src/main.cpp:66](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_chassis/src/main.cpp:66) · [drivers/motor/can_bus.cpp:548](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/can_bus.cpp:548) · [drivers/motor/can_bus.cpp:660](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/can_bus.cpp:660) · [drivers/motor/can_bus.cpp:802](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/can_bus.cpp:802) · [drivers/motor/dm/dm_protocol.cpp:217](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/dm/dm_protocol.cpp:217) · [达妙官方寄存器操作示例](https://github.com/dmBots/motor-control-routine/blob/master/orin%E8%BD%BD%E6%9D%BFcan%E6%8E%A7%E5%88%B6%E8%BE%BE%E5%A6%99%E7%94%B5%E6%9C%BA%E4%BE%8B%E7%A8%8B/dm_hw/src/hardware_interface/damiao.cpp)
- **大 Yaw 绝对角、展开圈数或前向零点触发关节失能。** `native_wrap_count` 在底盘首个 DM 反馈归零，按 `2 × PMAX = 25 rad` 展开。冷启动丢掉一个跨度时，即使外部传动比为 `1`，对 `2π` 取余后的方向也可相差约 `0.133 rad`。`reference_big_yaw_forward_zero_rad=0.048638` 与展开角只用于 `referenceV4ChassisToBody()` 的平移旋转。参考无效时该函数将 `vx/vy` 置零。当前大 Yaw 原生速度门控读取速度反馈，完全没有用展开角、相对位置参考或机械角范围拒绝使能的分支。 [drivers/motor/motor.cpp:759](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/motor.cpp:759) · [applications/sentry_chassis/src/main.cpp:157](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_chassis/src/main.cpp:157) · [include/robotics/chassis/reference_v4_motion.hpp:15](/home/shm-white/skywalker_ws/skywalker_code/include/robotics/chassis/reference_v4_motion.hpp:15) · [lib/robotics/big_yaw_executor.cpp:120](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/big_yaw_executor.cpp:120)
- **90° 钳位、小 Yaw 软限位或固定 IMU 零角直接锁死使能。** 90° 分支钳制航向误差并继续算速率，`I44` 累加进入次数。小 Yaw 标定范围约 `0.077–1.281 rad`，分配器缩减向外速度预算，`GimbalAxis::feedbackError()` 接受有限且新鲜的越界测量，目标钳制仍允许回到范围内。航向跟随器首次有效时捕获实测航向。物理卡滞、姿态相关线束断续、IMU 采样无效仍可分别触发前述门控或保护。 [lib/robotics/big_yaw_heading_follower.cpp:53](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/big_yaw_heading_follower.cpp:53) · [lib/robotics/big_yaw_heading_follower.cpp:95](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/big_yaw_heading_follower.cpp:95) · [include/robotics/vehicle/calibration.hpp:234](/home/shm-white/skywalker_ws/skywalker_code/include/robotics/vehicle/calibration.hpp:234) · [lib/robotics/dual_yaw_motion_allocator.cpp:137](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/dual_yaw_motion_allocator.cpp:137) · [lib/robotics/gimbal_axis.cpp:37](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/gimbal_axis.cpp:37)
- **正常启动必然形成“双方等大 Yaw 反馈”的死锁，或 RAM 计数跨整车断电保留。** 云台允许零速 `FollowCenter` 先行，底盘在等待速度反馈前置位 `enabled_requested`，CAN 工作线程在尚无反馈时仍能发送 Enable 及探测。`retry_count`、`last_fault`、`begin_attempted_` 和已退役 boot ID 表均随各自对象初始化。退役 boot ID 表满可令**未复位的一侧**拒绝后续新会话，能解释部分单板复位现象，整车冷启动会清空两侧的表。 [applications/sentry_gimbal/src/main.cpp:750](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:750) · [lib/robotics/big_yaw_executor.cpp:82](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/big_yaw_executor.cpp:82) · [drivers/motor/motor.cpp:323](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/motor.cpp:323) · [drivers/motor/can_bus.cpp:496](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/can_bus.cpp:496) · [include/communication/interboard/interboard_link.hpp:59](/home/shm-white/skywalker_ws/skywalker_code/include/communication/interboard/interboard_link.hpp:59)