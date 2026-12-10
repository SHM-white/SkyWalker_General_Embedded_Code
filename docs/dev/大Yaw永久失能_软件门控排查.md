# 大Yaw永久失能：软件门控排查（编码器正常前提）

> **后续修正（2026-12-10）**：本文的"嫌疑 1（平面航向锁死）"已确认为真实的一次性闩锁并已修复，
> 同时拆开了"授权"和"航向新鲜度"两个门。云台 `I7` 的位定义随之改变：
> **bit 17 = 大 Yaw 通道已授权（mode 为 FollowCenter）**，**bit 18 = 允许非零速率（航向新鲜）**，
> 不再是单一合取位。见[快速摆头失能的自恢复修复](大Yaw快速摆头失能_自恢复修复.md)。
> 另外已用 DAPLink 在线确认：RX 与 TX-done 使用同一个回调序号计数器，
> 本文第 3 条的"漏确认"只丢一次机会，不会造成永久失能。

## 结论摘要

1. **首查云台板载 BMI088 的平面航向门控。** `PlanarYawIntegrator` 上电必须完成静止校准，校准后遇到一次超过 20 ms 的采样间隔又会锁死到本次运行结束，两种情况都会让云台持续撤销 `FollowCenter`。
2. **次查云台授权与小 Yaw 的 `yaw_running`。** 固定在 RC 左 Down、导航授权被撤销后没有新遥控帧，或小 Yaw 始终没有有效输出，都能让云台一直发 `Disabled`，而 `0793a43` 默认 Navigation 下的零速 `FollowCenter` 本身仍可使能。
3. **若底盘持续收到有效 `FollowCenter`，首查 DM 清故障与使能确认。** 新鲜故障状态会让 worker 选择 `ClearFault`，而 `Enabled` 回包即使已更新编码器，也可能因 TX 完成回调的时序未被采纳，导致软件一直无法进入 `Active`。

依据为部署版本 `HEAD`（`0793a43c0025f01997f696f4000f0b8b6504d072`）的只读源码和 Git 历史。下文的代码条件可直接核实，凡涉及本车实际触发条件均标为 **假设**。现有现场事实还不足以在三者中唯一落点。最快的分界是**云台 `I7` bit 17、底盘 `I20/I21`、电机状态 `I17` 和 DM 状态 `I33`**。

编码器正常与这三条路径都相容。`acceptDmFeedback()` 先更新位置、速度和 `native_unwrapped_position_rad`，再判定驱动故障与使能确认。四轮前向变换只需要新鲜的展开角，没有读取 `MotorState::Active`。如果观察时四轮同时在执行实际的非零平移，还可确认**该时段**底盘接受了四轮控制帧和心跳，从而降低「整个 UART 持续离线」的优先级。大 Yaw 请求和航向帧仍需分别核对。  
[DM 反馈更新与确认](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/motor.cpp:752) · [底盘编码器门控](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_chassis/src/main.cpp:147) · [四轮坐标变换](/home/shm-white/skywalker_ws/skywalker_code/include/robotics/chassis/reference_v4_motion.hpp:15)

## 使能链路逐级门控表

| 环节 | 文件:行号 | 条件 | 能否每次上电都不满足 | 依据 |
|---|---|---|---|---|
| 云台初始化 | [云台 main.cpp:175](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:175)、[main.cpp:206](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:206) | `setup_ready` 要求 `command_error`、`yaw_error`、`pitch_error`、`control_error`、`vision_imu_error`、`power_error` 全为 0 | **可，假设启动错误重复** | 返回值在主循环外固定。`commands.start()` 可因任一已注册来源启动失败而返回错误。`link_error`、`onboard_error` 通过在线和航向条件另行体现。云台 bit 17 为 0，初始化诊断或红灯可提供线索。 |
| RC 授权 | [rc_controls.hpp:113](/home/shm-white/skywalker_ws/skywalker_code/samples/robotics/common/rc_controls.hpp:113)、[云台 main.cpp:265](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:265) | 新 RC 帧要有有效戳、更新的序号、未回退的采样时间、100 ms 内新鲜度及两个合法拨杆。发送门要求 `fresh \|\| navigation_hold`，并要求 `run_allowed \|\| autonomous_allowed` | **可，假设相同拨杆或失联条件重现** | 左 Down 每次都撤权。在线变离线或对端 boot ID 变化会调用 `controls.withdraw()`。从未接收有效 RC 的默认 Navigation 会置 `navigation_hold=true`，因此单纯无遥控帧可通过这一级。 |
| 仲裁会话 | [云台 main.cpp:290](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:290)、[command_manager.cpp:30](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/command_manager.cpp:30)、[command_manager.cpp:234](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/command_manager.cpp:234) | `decision_matches` 要求快照存在、`operator_session`、`operator_revision`、主模式相同，Navigation 还要求相同子模式或同属巡航。手动执行另要求 `KeyboardMouse` 来源 | **可，假设仲裁持续拒绝、线程长期无法发布或输入反复切换** | 稳定选择下管理线程名义约 10 ms 更新一次，新 RC 帧本身不递增 revision。Down 帧锁存由 revision 变化清除。短时 Hold 跨版本保活仍要求发送门自己的 `decision_matches`。 |
| 载体平面航向 | [planar_yaw.hpp:18](/home/shm-white/skywalker_ws/skywalker_code/include/control/planar_yaw.hpp:18)、[imu_heading.cpp:12](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/imu_heading.cpp:12)、[云台 main.cpp:349](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:349) | IMU `Running`、有 `PlanarYaw` 能力、积分器 `Ready`、代次非零、航向与陀螺戳均在 20 ms 内、数据有限且 `abs(rate) <= 35 rad/s` | **可，假设校准无法完成或每次都重新触发锁死** | `heading_fresh=false` 直接关闭发送门，也使 `0x0404.valid=false`。云台 `I27=NaN` 是最直接的现有信号。 |
| 小 Yaw 执行 | [gimbal_executor.cpp:62](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/gimbal_executor.cpp:62)、[gimbal_axis.cpp:132](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/gimbal_axis.cpp:132)、[motor_control.cpp:337](/home/shm-white/skywalker_ws/skywalker_code/lib/control/motor_control.cpp:337) | 云台命令和真实来源均在 100 ms 内，命令可执行。小 Yaw 要有新鲜反馈、有效位置参考、有效位置/速度、马达 `Active`、允许输出及有效控制周期，控制器成功暂存输出才产生 `output_valid` | **可，假设该轴一直不就绪** | GM6020 反馈期限为 20 ms。云台 `I14/I18` 看小 Yaw 位置/速度，`I7` bit 7 和 `I8` 看执行及错误。大 Yaw 编码器正常不提供这一级的证据。 |
| 云台产出 `FollowCenter` | [云台 main.cpp:686](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:686)、[main.cpp:735](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:735) | `setup_ready && operator_authorized && gimbal_allowed && decision_matches && peer_state.online && imu_mounting_confirmed && heading_fresh && center_joint_valid && yaw_running`。其中 `center_joint_valid` 为小 Yaw 新鲜反馈、位置参考有效且有 `FeedbackPosition` | **可，任一前置条件持续为假** | `imu_mounting_confirmed` 在 HEAD 为 `true`。云台 `I7` bit 17 显示完整合取结果。`peer_feedback_valid`、`allocation.enabled` 只参与目标速率选择，目标可为 0。 |
| UART 出站与会话基线 | [interboard_endpoint.cpp:305](/home/shm-white/skywalker_ws/skywalker_code/lib/communication/interboard_endpoint.cpp:305)、[interboard_endpoint.cpp:428](/home/shm-white/skywalker_ws/skywalker_code/lib/communication/interboard_endpoint.cpp:428) | 对端在线、请求新鲜、生产序号超过重连时基线、模式为 `FollowCenter`、目标有限。发送时绑定对端 boot ID，并累加排队年龄 | **可，假设链路持续掉线、生产者停更或来源一直陈旧** | 任一发送条件失败会改发 `Disabled`。基线只记重连时的请求序号，云台每次发布 `++request_sequence`，正常下一份就能越过。 |
| UART 解析与收包序号 | [interboard_parser.cpp:56](/home/shm-white/skywalker_ws/skywalker_code/lib/communication/interboard_parser.cpp:56)、[interboard_codec.cpp:317](/home/shm-white/skywalker_ws/skywalker_code/lib/communication/interboard_codec.cpp:317)、[interboard_link.cpp:6](/home/shm-white/skywalker_ws/skywalker_code/lib/communication/interboard_link.cpp:6) | v4 帧头、长度、角色、CRC 合法。先有心跳会话，wire sequence 按消息种类递增。`0x0402` 为 36 字节载荷，模式与标志合法、速率有限，更新缓存还要生产序号更新 | **可，假设有效帧持续缺失。正常同版冷启动无矛盾** | RX 以末字节所在接收块的本地时间盖戳。同生产序号的 `Disabled` 可撤销旧请求，同序号的 `FollowCenter` 无法恢复授权或续龄。 |
| 底盘请求快照 | [interboard_endpoint.cpp:157](/home/shm-white/skywalker_ws/skywalker_code/lib/communication/interboard_endpoint.cpp:157)、[interboard_endpoint.cpp:326](/home/shm-white/skywalker_ws/skywalker_code/lib/communication/interboard_endpoint.cpp:326)、[底盘 main.cpp:175](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_chassis/src/main.cpp:175) | 心跳年龄 `<=200 ms`。`max(source_age_ms, command_age_ms) + 本地收包年龄 <=100 ms`，戳有效且不在未来 | **可，假设陈旧或断流反复发生** | 过期直接清空请求，底盘 `I20=5`、`I10=-1`。有有效戳但 mode 为 `Disabled` 时 `I20=1`。源戳无效的停机帧也可能被清空成 `I20=5`。 |
| 底盘本体陀螺 | [底盘 main.cpp:183](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_chassis/src/main.cpp:183) | 收到 `FollowCenter` 以后要求本体 BMI088 `Running`、陀螺戳 `<=50 ms`、三轴有限，取 `z` 供跟随器使用 | **可，假设底盘陀螺始终不可用** | 失败把请求改为 `Disabled`，`I20=3`，随后 `I21=1`。对应 `I25` 为本体 gyro z，缺样时为 `NaN`。本级无需底盘姿态零点。 |
| 对端航向与跟随器 | [interboard_codec.cpp:380](/home/shm-white/skywalker_ws/skywalker_code/lib/communication/interboard_codec.cpp:380)、[interboard_link.cpp:92](/home/shm-white/skywalker_ws/skywalker_code/lib/communication/interboard_link.cpp:92)、[big_yaw_heading_follower.cpp:35](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/big_yaw_heading_follower.cpp:35) | `0x0404` 有效且绑定当前双方 boot ID，航向/速率有限，编解码限制 `abs(yaw) <= 3.142`、`abs(rate) <= 35`；有效样本要非零 `zero_generation`、序号推进、总年龄 `<=50 ms`。跟随器还要求配置有效、输入有限、`dt>=0` | **可，假设有效航向始终缺失、被过滤或过期** | 失败时 `I20=4`、`I21=1`。合规的代次变化会重新捕获航向并在首周期返回成功、零关节速率，`I38/I39` 可见捕获。 |
| `BigYawExecutor` 调用 `enable()` 前 | [底盘 main.cpp:216](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_chassis/src/main.cpp:216)、[big_yaw_executor.cpp:57](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/big_yaw_executor.cpp:57) | 已配置，无 `emergency_stop/clear_estop`，模式为 `FollowCenter`，目标有限且 `abs(rate) <=10 rad/s`，在线、`big_error==0 && power_error==0`、本地 boot 非零且和请求匹配，100 ms 新鲜度复检通过 | **可，假设固定初始化错误、会话不匹配或请求一直被撤销** | 每个 `suspend()` 都调用 `drive_.disable()`。`I21=1/2/5` 分别对应 `Command/Transport/Configuration`。HEAD 的 native 分支跳过内部 MIT 航向锁复检。 |
| 进入 DM 协议尝试 | [motor.cpp:323](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/motor.cpp:323)、[can_bus.cpp:478](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/can_bus.cpp:478)、[can_bus.cpp:760](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/can_bus.cpp:760) | `enable()` 置 `enabled_requested`。worker 要处于 `Running`，并见到已请求、非 `Active`、无进行中的尝试、到达重试时间。若最近 50 ms 内有故障状态则选 `ClearFault`，否则选 `Enable` | **可，假设持续收到故障状态、反复撤权或反复进入总线恢复** | 清故障走 `0xFB`，使能走 `0xFC`。尝试超期 `>3000 ms` 后清理并等 100 ms 再试。`I17/I33/I34` 区分 `Enabling`、`Fault` 和超时。 |
| CAN 提交、确认与转 `Active` | [can_bus.cpp:668](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/can_bus.cpp:668)、[can_bus.cpp:395](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/can_bus.cpp:395)、[motor.cpp:784](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/motor.cpp:784) | 提交时 bus/protocol/cancellation generation、请求和状态仍匹配。成功 TX 完成后，Enable 要有 `attempt_tx_done_ && tx_order!=0 && rx_order>tx_order && status==Enabled`。ClearFault 要同样满足顺序，期待 `Disabled` | **可，假设关键回包每次都被顺序检查漏掉且后续 probe/反馈也未确认** | 接受反馈与采纳确认为两步。真正 `markPrepared()` 才增加 `enable_generation`、置 `Active` 和 `output_permitted`。 |
| 周期与 `feedback_ready` | [big_yaw_executor.cpp:82](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/big_yaw_executor.cpp:82)、[big_yaw_executor.cpp:117](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/big_yaw_executor.cpp:117) | 当前周期 `0<dt<=20 ms`。驱动须 `Active && enabled_requested && output_permitted && feedback_fresh` 且有有限速度反馈 | **可，假设周期持续超限或反馈频繁断档** | 先 `enable()` 再查周期，所以 `I21=8` 可伴随 `I17=3`。未完成握手时 `I21=3`，保持请求等待。若已经 `Active` 又失去反馈前提，会 `suspend(Feedback,-ESTALE)`。 |
| 暂存与发送速度 | [big_yaw_executor.cpp:135](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/big_yaw_executor.cpp:135)、[motor.cpp:91](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/motor.cpp:91)、[can_bus.cpp:525](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/can_bus.cpp:525) | 使能代次变化时把斜坡起点归零。按方向 `-1`、比值 `1` 与 `30 rad/s²` 斜坡暂存速度，有限且电机轴速率 `<=30 rad/s`。commit 后仍须当前代次、命令年龄 `<=20 ms`、反馈年龄 `<=50 ms` | **可因持续超期无有效速度输出。已进入 `Active`** | `setVelocity()` 返回错误才走 `WaitReason::Drive`。输出失效时 CAN worker 对仍启用的 DM 可发零速中性帧。`I29` 是暂存关节速率，`I45` 是 commit 错误。 |

## 详细嫌疑点

### 1. 云台板载平面航向卡在校准，或校准后永久锁住

[`include/control/planar_yaw.hpp:18`](/home/shm-white/skywalker_ws/skywalker_code/include/control/planar_yaw.hpp:18) 的关键分支如下。

```cpp
if (blocked_)
    return output_;
```

[`include/control/planar_yaw.hpp:31`](/home/shm-white/skywalker_ws/skywalker_code/include/control/planar_yaw.hpp:31) 在校准前后采用不同处理。

```cpp
if (interval > max_gap_us) {
    if (calibrated_)
        return block(State::SampleGap);
    clearCalibration();
}
```

- **代码已证实的门控。** 从首个有效样本起先等 1 s，再累计至少 1 s 且至少 800 个静止样本。期间要求加速度戳有效、与 gyro 时差 `<=20 ms`、加速度模长距 `9.80665 m/s²` 不超过 `1.0 m/s²`、`norm(gyro)<0.05 rad/s`。结束时还要求 Z 轴样本方差 `<=0.01²`。1 s 和 800 样本是下限，实际采样少于 800 Hz 只会延长等待。校准后若样本间隔 `>20 ms`、时间倒退或扣偏后的速率越界进入 `block()`，此对象后续只返回锁定结果。载体航向使用安装变换后的原始 gyro，四元数 EKF 的 800 样本初始化和姿态质量属于独立路径。  
  [校准条件](/home/shm-white/skywalker_ws/skywalker_code/include/control/planar_yaw.hpp:39) · [锁存实现](/home/shm-white/skywalker_ws/skywalker_code/include/control/planar_yaw.hpp:97) · [BMI088 数据流](/home/shm-white/skywalker_ws/skywalker_code/drivers/imu/bmi088_imu.cpp:103)
- **跨上电复现是假设。** 相同原始零偏、持续振动、启动动作或同样的采样断档可以每次重建故障。一次历史采样断档的锁存随云台重启清除。静态大 Yaw 角度和纯静态倾斜没有对应的角度拒绝项，校准检查的是模长、采样时差和方差。
- **区分方法。** 云台 `I27` 是本机载体速率。启动静止窗口后始终 `NaN`，同时 `I7` bit 17 为 0，优先定位载体航向。若 `I27` 曾有限，随后永久 `NaN`，且 `I31` bit 19 随之出现，更符合校准后的采样间断或其他航向失效。`I31` bit 19 同时覆盖视觉头部 IMU 的异常，用 `I27` 区分。schema 113 没有逐项输出 `PlanarYawState`，仅凭这些通道无法区分一直校准和 `SampleGap` 闩锁。  
  [云台事件位](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:913) · [载体速率通道](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:950)
- **最小修复建议。** 保留静止数据要求。若证实是启动动作破坏校准，让初始校准在受控静止阶段完成。若证实是正常运行中的 `SampleGap`，在输出已撤销时提供重新静止校准的入口，成功后发布递增的 `zero_generation`，让底盘重新捕获实测航向。

### 2. 上电自主授权、小 Yaw 就绪和零速 Hold

[`applications/sentry_gimbal/src/main.cpp:690`](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:690) 是生产侧最终门控。

```cpp
const bool big_channel_ready = setup_ready && operator_authorized && gimbal_allowed && decision_matches &&
                               peer_state.online && installed::imu_mounting_confirmed && heading_fresh &&
                               center_joint_valid && yaw_running;
```

- **RC 和会话。** `0793a43` 配置无 RC 上电进入 Navigation，`enterDefaultBootAuto()` 置 `armed_`、`navigation_active`、`navigation_hold` 并建立会话。收到合法新帧后，左 Down 进入 Safe，左 Up 为手动，左 Middle 按右 Middle/Up/Down 选择 Navigation/Cruise/CruiseSpin。HEAD 启用了 `default_auto_on_boot`，合法非 Down 新帧可以重新授权，因此旧版「必须 Down→Middle 且归中」的快捷解锁规则不限制这个入口。**假设** RC 每次上电都发左 Down，则可重复失能。若此前收过 RC、目前掉线，底盘重启触发的 `controls.withdraw()` 会撤掉 Navigation 掉线保持，直到接受新的非 Down 帧。双方冷启动且从未收过 RC 时，默认自主入口会重新建立。  
  [RC 拨杆判定](/home/shm-white/skywalker_ws/skywalker_code/samples/robotics/common/rc_controls.hpp:184) · [默认导航授权](/home/shm-white/skywalker_ws/skywalker_code/samples/robotics/common/rc_controls.hpp:285) · [云台会话撤权](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:266)
- **默认 Navigation 可产生持续零速意图。** 普通 Navigation 在 `allow_navigation=false` 时会整体拒绝。HEAD 的正式云台配置有导航和视觉接收器及对应 UART alias。导航速度帧缺失或未跨过导航入场基线只影响四轮意图。没有可用视觉目标时，仲裁器生成 `LocalBehavior/Hold`，并赋予自己的新鲜来源戳。Hold 使 `yaw_motion_commanded=false`、禁止分配器产生大 Yaw 非零意图，但小 Yaw 能执行 Hold，因此仍可发 `FollowCenter(0)`。**假设** 现场是在默认 Navigation 无目标时凭不转判断失能，底盘 `I7=1`、`I17=3`、`I29≈0` 可以直接辨明。  
  [正式云台配置](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/prj.conf:13) · [UART alias](/home/shm-white/skywalker_ws/skywalker_code/config/vehicle/installed/gimbal.overlay:3) · [Navigation 分支](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/command.cpp:404) · [Hold 来源](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/command.cpp:480) · [大 Yaw 速率选择](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:538)
- **小 Yaw 可单独卡住大 Yaw。** `yaw_running` 直接读小 Yaw 的 `output_valid`。即使 Pitch 使云台汇总状态显示 `Active`，小 Yaw 未成功输出仍会封住大 Yaw。`8eed8d6` 将外置头部 IMU 直控扩到 Rate/Hold。头部 IMU 不可用时允许编码器路径，俯仰达到 `0.9 rad` 会使头部 IMU 路径不合格，有限的小 Yaw 软限位外角度则按目标钳制或内向回退处理。**假设** 若直控输入或小 Yaw 本地反馈反复失效，才会经 `output_valid` 间接阻断。  
  [小 Yaw 遥测门](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:686) · [云台执行状态](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/gimbal_executor.cpp:138) · [轴角度处理](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/gimbal_axis.cpp:37) · [外置 IMU 限位处理](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/head_imu_vision_controller.cpp:95)
- **区分方法与修复。** `I27` 有限而云台 `I7` bit 17 为 0 时，解读 `I7` 低四位的来源、bits 4–6 的模式以及 bits 7/15 的小 Yaw 执行和早期位置有效标志。`Disabled=0`、`Hold=1`、`Rate=2`，`LocalBehavior=5`，`KeyboardMouse=2`。同时查看 `I8`、`I14/I18`、`I30/I31` 和初始化事件。bit 7 比 `yaw_running` 多检查本周期执行条件，bit 15 读取早于最终发送门的快照。若证实是权限恢复问题，修复落在新授权会话的恢复条件。若证实默认子模式与编译能力冲突，在启动时校验该组合。若证实小 Yaw 直控输入失效，在满足编码器执行条件时使用现有 Hold 回退。  
  [云台状态位](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:845) · [云台响应通道](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:927)

### 3. DM 故障分流或回包确认丢失

HEAD 的原生速度配置为 J4310，ID `6`，master `0x11`。`can3` worker 使用标准控制 ID `0x206`。特殊帧 8 字节，前 7 字节 `0xFF`，末字节为 `0xFB` 清故障、`0xFC` 使能或 `0xFD` 停机。Enable 的探测帧是同一控制 ID 的 4 字节浮点零速，ClearFault 的探测帧是 Disable。  
[大 Yaw 配置](/home/shm-white/skywalker_ws/skywalker_code/include/robotics/vehicle/big_yaw_profile.hpp:7) · [电机标定](/home/shm-white/skywalker_ws/skywalker_code/include/robotics/vehicle/calibration.hpp:152) · [DM 帧格式](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/dm/dm_protocol.cpp:197) · [探测选择](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/can_bus.cpp:787)

**故障状态分流。** DM 反馈首字节高四位解码成状态。仅 `0` 和 `1` 为非故障，其余包括 `0xB/0xC` 的过温状态、`0xD` 的通信丢失和 `Unknown` 都进入 `DriveFault`。温度字节本身只记入快照。worker 在每次选尝试时根据当下新鲜故障状态选择 `ClearFault`，清除尝试期待本次 TX 后收到 `Disabled`，随后才能立即开始新尝试。旧 `last_fault` 保留作记录，选路读的是新鲜 `native_drive_status`。若故障反馈在下次选择时已经陈旧，代码可以改选 `Enable`，因此持续落在 `ClearFault` 需要故障在选路时仍新鲜。**假设** 每次启动均重新收到同一故障状态，则位置反馈可持续更新，软件仍反复走清故障。  
[状态解码](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/dm/dm_protocol.cpp:57) · [清故障选路及超时](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/can_bus.cpp:481) · [清故障成功处理](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/motor.cpp:428)

**回调顺序确实有漏确认窗口。** [`drivers/motor/motor.cpp:794`](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/motor.cpp:794) 的条件是：

```cpp
const bool enable_confirmed = snapshot_.enabled_requested && attempt_ == AttemptKind::Enable && attempt_tx_done_ &&
                              attempt_tx_completed_order_ != 0u && callback_order > attempt_tx_completed_order_ &&
                              decoded.raw.status == dm::DriveStatus::Enabled;
```

1. `onRx` 与 `onTxDone` 在各自回调里取同一递增序号。如果 RX 回调先执行，即使 worker 稍后先处理 TX，仍会因 `rx_order <= tx_order` 丢掉确认，位置和原生状态照常更新。
2. 即使 TX 回调先于 RX 回调，仍有另一个窗口。worker 本轮经过 `processTx()` 时完成回调尚未到达，随后两个回调在 RX 队列出队之前到达，`processRx()` 可先消费回复，此时 `attempt_tx_done_` 还为假。下一轮 `processTx()` 只登记完成信息，不会重判已经消费的帧。
3. **假设成为永久失能还需一个条件。** Enable 完成后 worker 会发一次零速 probe，ClearFault 完成后发一次 Disable probe。之后任何满足顺序的新鲜对应状态都能确认。首次应答顺序颠倒只是丢了一次机会。要每次都失败，还需要探测没有得到所需状态、后续够新的反馈未到，或新的请求撤销打断了本次尝试。仓库代码证明了窗口，现场 STM32 回调次序和 DM 对 probe 的应答尚未观测。  
   [回调序号](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/can_bus.cpp:300) · [worker 顺序](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/can_bus.cpp:1057) · [登记 TX 完成](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/motor.cpp:377)

**无 CAN 抓包的区分方法。** 确认底盘 `I20=0`、`I21=3` 持续，且 `I35` 没有持续增加。`I17=4` 配合 `I33=8…15`、`I34=3` 指向 DriveFault 分流。`I17` 主要为 `2`、`I33` 曾为 `1`、`I34` 在约 3 s 后出现 `7`，符合「见过 Enabled，软件未确认」的路径。`I33=0` 持续则表示最近被记录的是 Disabled。`I33` 会保留最后一个状态，须结合 `I6` 判断采样时反馈是否仍新鲜。`I34=8/9` 应优先看 CAN TX 错误或 RX 溢出恢复。若可读现有对象状态，`big_bus.status().last_tx.purpose/error`、`last_recovery` 和 `big_drive.snapshot().retry_count` 可进一步区分 Enable、Probe、ClearFault。当前 VOFA 通道没有回调序号，无法靠 `I33=1` 单独证明竞态。  
[底盘故障通道](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_chassis/src/main.cpp:305) · [MotorState/FaultReason 枚举](/home/shm-white/skywalker_ws/skywalker_code/include/drivers/motor/motor.hpp:51) · [CAN 状态结构](/home/shm-white/skywalker_ws/skywalker_code/include/drivers/motor/can_bus.hpp:40)

**最小修复建议。** 若证实漏确认，把同一次尝试的已完成 TX 与 RX 按可验证的因果关系交给状态机，并在成功 TX 后允许有界的中性探测重试。保留当前代次、轴身份、授权和期望状态校验。若证实卡在 ClearFault，记录每次清故障的 TX 结果及后续状态，对持续故障报告明确的拒绝原因，并在取得新鲜的非故障确认后恢复正常使能流程。

### 4. 两板新鲜度、会话和 20 ms 周期

[`include/robotics/messages/interboard.hpp:101`](/home/shm-white/skywalker_ws/skywalker_code/include/robotics/messages/interboard.hpp:101) 给出的年龄合同是：

```cpp
return isFresh(s, now_ms, timeout_ms) && age_ms <= timeout_ms && now_ms - s.timestamp_ms <= timeout_ms - age_ms;
```

- **请求 100 ms。** 发送时分别计算源年龄、云台命令年龄，再给两者各加一次发送排队时间。接收时取两者最大值，加底盘本地收包后经过的时间。源码没有把两个原始年龄相加，也没有直接比较两板 uptime。名义上云台主循环 1 ms、底盘 2 ms、请求与航向发送 2 ms、endpoint 轮询 1 ms、仲裁约 10 ms。正式 UART 两端均配置 2 Mbaud，这些数值没有构成必然优于或必然超过期限的运行保证。**假设** 高优先级线程持续挤占、来源停更、队列屡次溢出或时间戳反复无效，可让每次上电都达不到门限。`I10` 只显示本地收包年龄，不能用其数值还原发送端来源年龄。  
  [发送端年龄累加](/home/shm-white/skywalker_ws/skywalker_code/lib/communication/interboard_endpoint.cpp:428) · [线程周期配置](/home/shm-white/skywalker_ws/skywalker_code/include/communication/interboard/interboard_endpoint.hpp:18) · [UART 溢出处理](/home/shm-white/skywalker_ws/skywalker_code/lib/communication/async_uart.cpp:152)
- **航向 50 ms 与请求 100 ms 是独立期限。** 底盘可能仍持有新鲜 `FollowCenter`，同时 `0x0404` 因停更、会话不符或重复采样序号而过期。`I20=4` 配 `I22=0` 指向航向快照失效，`I20=3` 指向本体陀螺。`I22=1` 时如果仍有 `I20=4`，应看跟随器的配置、输入有限性及最后一次年龄复检。`I27/I28/I38` 可确认是否进入过捕获。`I44` 增加只代表误差进入 90° 钳位。  
  [接收端失效处理](/home/shm-white/skywalker_ws/skywalker_code/lib/communication/interboard_endpoint.cpp:326) · [跟随器返回条件](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/big_yaw_heading_follower.cpp:35) · [90° 钳位](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/big_yaw_heading_follower.cpp:95)
- **周期和 CAN 发送期限属于不同层。** 底盘周期 `>20 ms` 或首周期时，跟随器收到 `dt=0`，执行器仍调用 `enable()`，本周期不暂存速度。持续发生时可见 `I21=8`、`I29=NaN`，即使 `I17=3`。CAN worker 另有默认 **2 ms TX 完成超时**。若完成回调超期或发送失败，会进入 `TransportError` 恢复。`commit()` 在 `Recovering` 时仍可成功发布，所以 `I45=0` 不能证明 CAN 的 TX 已完成。若 `I35` 不断增加，优先查上游撤权及 `I18/I41` 记录的中断现场，握手可能一直在 3 s 窗口结束前被取消。  
  [周期处理顺序](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/big_yaw_executor.cpp:82) · [CAN TX 期限](/home/shm-white/skywalker_ws/skywalker_code/include/drivers/motor/can_bus.hpp:25) · [commit 语义](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/can_bus.cpp:257)
- **最小修复建议。** 依据触发项修正生产/接收调度或时间戳采样顺序，保留原始样本年龄和无新输入时的停机语义。若证实新会话边界反复撤销，先修复心跳或授权状态抖动。若 `I34=TransportError`，使用现有 CAN 恢复快照区分提交、完成回调超时与控制器恢复失败。

### 现有诊断的读法

| 同时观察到的值 | 优先定位 |
|---|---|
| 云台 `I7` bit 17 为 0、`I27=NaN` | 载体平面航向，结合启动后是否曾出现有限 `I27` 区分始终未就绪和运行后失效。 |
| 云台 `I7` bit 17 为 0、`I27` 有限 | 云台初始化、RC/会话、小 Yaw 参考及输出。用 `I7` 模式、`I14/I18`、`I8` 判断。 |
| 云台 bit 17 持续为 1，底盘 `I20=5` 或 `1` | 发送前新鲜度/基线、链路解析、快照期限或实际 TX 时的授权。`I20=5` 同时涵盖收到了过期请求。 |
| 底盘 `I20=3` 或 `4` | 分别从底盘本体 gyro、对端航向与跟随器查起。`I21` 通常都显示 `Command=1`，因为应用先改写了模式。 |
| 底盘 `I20=0`、`I21=3` | 已到驱动反馈/确认阶段。联看 `I17/I33/I34` 与 `I35`，区分持续等待、DM 故障和反复取消。 |
| 底盘 `I17=3`、`I7=0`、`I21=8` | 电机软件状态已 Active，执行器因周期不有效而未暂存输出。 |
| 底盘 `I7=1`、`I17=3`、`I29` 有限 | 执行器已成功暂存速度。`I26/I29≈0` 符合零速意图，若需判断实际发送结果可读 `big_bus.status()`。 |

云台为 schema `113`（`I0`），`I30` 是采样窗最大周期，`I31` 为窗内事件按位或。底盘为 schema `109`（`I19`）。底盘 `I5/I6/I7` 分别是 `.reason/.valid/.enabled`，`I17` 是当前 MotorState，`I20/I21` 是实时门控和原因。`I11/I13/I14/I18` 在出现中断后会保留最近一次中断值，`I35–I37`、`I41` 提供次数、时刻和当时的 DM 状态。判断当前状态优先用实时字段。  
[诊断序列化](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/vehicle_diagnostics.cpp:138) · [底盘中断记录](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_chassis/src/main.cpp:245) · [底盘扩展通道](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_chassis/src/main.cpp:289)

**现场可见性限制。** HEAD 正式配置默认开启云台诊断、关闭底盘诊断。底盘 `I19–I48` 仅在现场固件已开启该选项时可读，默认固件的状态灯只能粗分。黄常亮是 `Disarmed`，黄双闪是 `LinkLost`，蓝闪是 `Recovering`，快红闪是 `Fault`。底盘灯综合四轮和大 Yaw，四轮执行正常时青闪也可能伴随大 Yaw 被入口门控拒绝。默认 VOFA 输出也不会输出 `diagnostics.event()` 的文本步骤名。  
[诊断默认配置](/home/shm-white/skywalker_ws/skywalker_code/config/vehicle/installed/base.conf:22) · [云台覆盖项](/home/shm-white/skywalker_ws/skywalker_code/config/vehicle/installed/gimbal.conf:10) · [底盘灯态判断](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_chassis/src/main.cpp:260) · [灯型定义](/home/shm-white/skywalker_ws/skywalker_code/include/drivers/led/led_patterns.hpp:31)

## 新近引入的可疑安全机制

| 提交 | HEAD 中的影响 |
|---|---|
| `0793a43` | 打开无 RC 上电默认 Navigation，加入 `explicit_safe_` 和非 Down 重新授权规则。最可能改变每次开机重现的**模式与运动条件**。默认 Navigation 的 Hold 仅把大 Yaw 意图置零，仍允许零速使能。 |
| `8eed8d6` | 请求和载体航向周期改为 2 ms，两端 UART 从 460800 改为 2 Mbaud，调整执行与 IMU 线程优先级，并扩大外置头部 IMU 的直控适用范围。若从该版本开始出问题，优先对照采样断档、命令超期及小 Yaw 输出位。该提交对 `motor.cpp` 的改动是增加 `setMitFrom()`，DM 确认条件来自更早的提交。 |
| `c783186` | 加入裁判数据板间转发，并在应用调用 `snapshot()` 时重新检查心跳、请求和航向年龄。worker 已发布的快照现在也可在读取时过期。 |
| `2843658`、`041dbe2` | 前者把会话、行为 revision 和模式一致性加进 `big_channel_ready`，后者停止在 Hold 中分配大 Yaw 非零速率。可分别用云台 bit 17 和 `I29` 区分。 |
| `83609bf`、`4dc29fb` | 前者恢复由 `big_channel_ready` 一次决定 `FollowCenter/Disabled` 的路径，后者引入独立 planar yaw 静止校准及 `SampleGap/TimeReset` 锁存。 |
| `33a9d35`、`6a4a340` | 前者在 native velocity 路径恢复底盘世界航向跟随，增加真实航向输入失效导致停机的入口。后者增加停车捕获停留和小误差死区，影响速率，不构成新的使能前置条件。 |
| `3a51352` | 将两种请求年龄统一为 `max()` 校验，移除大 Yaw 执行器的 wire permission 硬门，并让无效周期保留 `enable()` 请求。用较早版本的权限或周期停机逻辑解释 HEAD 会得到错误结论。 |
| `529702e`、`330b98f`、`6a95a3b` | 分别引入旧 boot ID 退休表、航向代次/样本序号检查、v4 航向按心跳绑定发送会话。 |
| `4937c12`、`9dacbea` | 较早的电机通用化和恢复机制引入基于 TX/RX 回调顺序的确认，随后统一为版本化的 Enable/ClearFault 尝试。它们能解释条件性复现，提交时间早于最近的上电模式变更。 |

## 未提交的抖动修复对门控的影响

- **云台新增 `feedback.armed` 只收紧非零大 Yaw 规划。** `alloc_input.big_yaw_available` 在底盘确认执行前为假，分配器将大 Yaw 规划清零。`request.mode` 仍由 `big_channel_ready` 决定，所以 `FollowCenter(0)` 可以先建立使能。若底盘 `armed` 因周期或反馈短失效而抖动，非零规划会更频繁归零。改动同时移除了 `peer_feedback_valid` 翻转就重置整个分配器的逻辑。  
  [工作树云台规划条件](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:540) · [工作树发包条件](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:743)
- **底盘延长的是四轮换算使用的编码器年龄。** DM 报 `Disabled` 时允许 `100+50=150 ms`，其余状态仍为 50 ms。这会让四轮前向在停机探测间隙更连续，可以在大 Yaw 失能期间继续看到方位随动。它不参与 `BigYawGate` 或 `feedback_ready`。  
  [工作树底盘编码器条件](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_chassis/src/main.cpp:157)
- **分配器的制动锁存会延长端点的外向限速。** 外向预算为零时已经进入的制动态继续保持，内向路径仍可打开余量。只在进入制动包络时请求重播种，以及将静止相对保持限制在大 Yaw 已可用时，均作用于规划或小 Yaw 输出。由差异可以确认新增的是运动条件，现场故障早于这些改动。  
  [工作树包络制动](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/dual_yaw_motion_allocator.cpp:240) · [工作树重播种条件](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/dual_yaw_motion_allocator.cpp:372)

## 已排除项

- **大 Yaw 绝对角度、启动对齐和底盘姿态零点作为直接使能门。** `startup_heading_alignment_confirmed=false` 属于可选坐标对齐和内部 MIT 航向锁配置。HEAD 是 `NativeVelocity`，四轮适配器为 `Frame::Body`，大 Yaw 外部跟随器直接用新鲜本体 gyro z。`ImuHeadingReference::blocked_` 即使置位，也不在这条大 Yaw 使能链上。  
  [后端配置](/home/shm-white/skywalker_ws/skywalker_code/include/robotics/vehicle/motion_profile.hpp:6) · [底盘跟随器调用](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_chassis/src/main.cpp:183)
- **静止零速、测得速率 `abs(actual_rate)<=10`、90° 钳位作为直接使能门。** 零速合法。云台的 10 rad/s 反馈过滤只影响规划及非零意图，板间反馈有效标志本身也可在失能时为真。底盘将有限关节速率钳到 ±10，再经比值 1 转到电机轴，处于 ±30 rad/s 的 DM 软件合法范围。航向误差 90° 钳位和小 Yaw 机械软限位都允许继续执行受限输出。  
  [反馈速率过滤](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:434) · [零速使能发包](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:748) · [关节速率钳位](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_chassis/src/main.cpp:208)
- **裁判许可、板间 `OperatorControl` 和底盘四轮 `global_action` 作为大 Yaw 的第二次授权。** 云台仍填写 `request.permission`，HEAD 的大 Yaw 接收执行路径不消费这组位。`big_input.emergency_stop`、`clear_estop` 在正式底盘入口保持默认 `false`，`rx.control.global_action` 用于四轮命令。大 Yaw 的授权实际来自云台是否生产当前会话的有效 `FollowCenter`。  
  [请求构造](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_gimbal/src/main.cpp:737) · [底盘独立输入](/home/shm-white/skywalker_ws/skywalker_code/applications/sentry_chassis/src/main.cpp:143) · [执行器门控](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/big_yaw_executor.cpp:63)
- **退休 boot ID 表、旧序号基线及旧故障记录跨整车掉电保存。** 退休表为易失的 8 项数组。接收板一直开机时，第 9 次对端 boot ID 变化可以被永久拒收直至本板重启。双方冷启动会清空该表、基线与旧故障记录。正常新心跳还会清除旧消息序号和航向缓存。航向新代次必须向前推进，但首次 `0→1` 和后续合法前进代次均有接受路径。  
  [退休及清缓存](/home/shm-white/skywalker_ws/skywalker_code/lib/communication/interboard_link.cpp:15) · [退休表初值](/home/shm-white/skywalker_ws/skywalker_code/include/communication/interboard/interboard_link.hpp:49)
- **停机确认未完成、第一次执行周期无效或 enable generation 初值为 0 形成循环依赖。** 新 `enable()` 会清停机等待并唤醒 worker。首个无效周期仍提交使能请求，`markPrepared()` 成功时才递增代次。native 速度暂存见到新代次只会清斜坡历史。因此还未 Active 时的代次初值、一次周期抖动或一次停机确认丢失，均不足以解释永久失能。  
  [使能请求入口](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/motor.cpp:323) · [进入 Active](/home/shm-white/skywalker_ws/skywalker_code/drivers/motor/motor.cpp:388) · [native 斜坡代次](/home/shm-white/skywalker_ws/skywalker_code/lib/robotics/big_yaw_executor.cpp:135)