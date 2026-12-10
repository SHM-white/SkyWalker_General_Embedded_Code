# 大 Yaw 快速摆头后失能：通道保持与航向自恢复修复

## 1. 现象

右摇杆快速左右拨、大小 Yaw 快速反向转动后，大 Yaw 电机失能（可用手自由转动），
恢复时间不确定，整车断电重上电也不能稳定复位。

## 2. 本次在两块主控上的实测（DAPLink 在线读，非推测）

工具链：`openocd 0.12` + Zephyr SDK `arm-zephyr-eabi-gdb`，两块板各一个 CMSIS-DAP：

| 探针序列号 | 板卡 | 运行固件 |
|---|---|---|
| `134244834173` | 云台 | 与 `applications/sentry_gimbal/build/dm_mc02/stm32h723xx/zephyr/zephyr.elf` 同源（差值约 2 KB `.rodata`） |
| `288485685614` | 底盘 | 与 `applications/sentry_chassis/build/dm_mc02/stm32h723xx/zephyr/zephyr.elf` 同源 |

实测状态（`uptime` 云台 261 s / 底盘 191 s）：

- 云台 `PlanarYawIntegrator`：`Ready`、`calibrated_=true`、`blocked_=false`、
  `generation=1`、`bias≈0.0032 rad/s`；`state_.last_error=-34`、`io_errors=2`。
- 云台遥控：`online=true`、左拨杆 **Down**（Safe）、右拨杆 Middle →
  云台 `GimbalExecutor::status_` = `Disabled/Command`，于是
  `outgoing_.big_yaw_request.mode = Disabled`。**当前"大 Yaw 失能"是左 Down 的正常结果，
  不是故障态**，所以本次没能直接抓到故障瞬间。
- 底盘 `big_drive.snapshot_`：`state=Disabled`、`enabled_requested=false`、
  `enable_generation=0`、`retry_count=0`、`native_drive_status=0`、
  `last_fault={TransportError,-116,973 ms}`；`stop=DriveConfirmed`。
- 底盘 `big_bus.status_`：`last_recovery={count=10, 973 ms, TransportError,
  CAN_STATE_ERROR_PASSIVE, tx_err_cnt=128}`，之后未再恢复；
  `last_tx={can_id=0x206, purpose=SafeOutput, error=0}`，说明 CAN3 现在健康。
  `superseded_batches=515`。
- 底盘 `heading_follower.diagnostics_`：`capture_count=0`、`clamp_count=0`
  ——本次上电从未进入过跟随，即大 Yaw 从未被云台放行过。

结论：**电机侧和 CAN 侧当前都正常，失能是"云台不放行 → 底盘 suspend → drive.disable()"
这条链造成的**。要抓到故障瞬间，需要在复现时同时盯云台 `big_channel_*` 和底盘
`big_drive`（脚本见第 6 节）。

## 3. 代码里会让"短暂失效"变成"长时间失能"的三处门控

### 3.1 载体平面航向一次性锁死（已在本次修复）

`include/control/planar_yaw.hpp` 原实现用 `blocked_` 把一次异常锁到重启：

- 采样间隔 > 20 ms（含 SPI 读失败后跨度累积）→ `SampleGap`；
- 时间戳回退 → `TimeReset`；
- `|gyro.z|>35 rad/s` 或校准后 `|rate|>35 rad/s` → `RateInvalid`。

一旦 `blocked_`，`output_.state` 永远停在故障态，`planarYawHeading()` 一直判无效，
云台 `heading_fresh=false`，于是**每次循环都在给底盘发 Disabled**。
实测 `io_errors=2` 证明这类读失败确实会发生；只要连续失败跨过 20 ms 就永久失能，
只有重启云台才能清——这解释了"恢复时间玄学"。

### 3.2 通道把"授权"和"航向/本机遥测"绑在一起（已在本次修复）

原 `big_channel_ready` 是 9 项合取（`setup_ready && operator_authorized && gimbal_allowed &&
decision_matches && peer_state.online && imu_mounting_confirmed && heading_fresh &&
center_joint_valid && yaw_running`），**任一项抖动一个周期就整条通道关闭**，
底盘立刻 `drive_.disable()`。快速摆头时小 Yaw 转速 3 rad/s、关节行程接近软限位，
`yaw_running`（小 Yaw `output_valid`）与 `center_joint_valid`（反馈/reference 有效）
最容易在这时抖一下，于是 J4310 被反复 disable→enable。丢一次使能要重走
`0xFB/0xFC` 握手，密集抖动时就会表现为"掉力矩且很久回不来"。

### 3.3 底盘把"航向跟随失败"直接升级成停机（已在本次修复）

`applications/sentry_chassis/src/main.cpp` 原先在 `follow_error<0` 时把
`request.mode` 改成 `Disabled`，执行器随即 `withdraw()→drive_.disable()`。
对端航向只是短暂过期（云台正在重新标定）也会让大 Yaw 变成自由轮。

### 3.4 使能确认顺序（结论：保留原样）

`drivers/motor/motor.cpp` 的 `enable_confirmed` 要求
`callback_order > attempt_tx_completed_order_`。已确认 RX 与 TX-done 取的是**同一个**
`CanBus::recordCallbackOrder()` 计数器（`can_bus.cpp:301`），且之后每一帧的序号都更大，
所以首次应答被顺序检查漏掉只是丢一次机会，下一帧即可确认，不构成永久失能。
本次不改这段，避免削弱"回包必须晚于本次发送"的因果约束。

## 4. 修改清单

| 文件 | 修改 |
|---|---|
| `include/control/planar_yaw.hpp` | 删除 `blocked_`；`block()` 改为 `restart()`：作废积分角、清标定、`previous_us_/first_us_` 归零后重新静止标定；每次标定成功 `++generation_`，对端据此重新捕获航向目标。 |
| `applications/sentry_gimbal/src/main.cpp` | 拆成 `big_channel_authorized_base`（授权）/ `big_channel_local_ready`（本机小 Yaw 遥测）/ `big_channel_authorized`（含 100 ms 本机抖动保持）/ `big_channel_ready`（再加 `heading_fresh`）。`request.mode` 只看 `big_channel_authorized`，`target_rate_rad_s` 看 `big_channel_ready`：**非零速率仍需新鲜航向，使能不需要**。诊断位改为 bit17=`big_channel_authorized`、bit18=`big_channel_ready`。 |
| `applications/sentry_chassis/src/main.cpp` | `follow_error<0` 不再改 `Disabled`，改为 `FollowCenter` + 目标速率 0，并置 `big_heading_hold`；诊断原因在保持期内报 `FeedbackStale`。 |
| `include/drivers/motor/motor.hpp`、`drivers/motor/motor.cpp` | 新增 `prepared_ms_`；`UnexpectedDisabled` 增加 100 ms 握手静默窗，避免刚使能就收到使能前的状态帧而触发 disable→enable 抖动。 |

### 行为变化

- 航向暂时无效、或小 Yaw 遥测短暂抖动时，大 Yaw **保持使能、目标速率 0**
  （关节被速度环锁住、跟着车体走），不再自由转动。
- 航向失效后不再锁死，云台静止约 2 s（1 s 沉降 + 1 s/800 样本标定）后自动重新建立
  参考并推进 `generation`，对端跟随器在新代次上直接重捕获，无需断电。
- 大 Yaw 通道的关闭条件现在只剩：初始化失败、遥控/仲裁撤权、对端离线、
  安装未确认、或本机遥测连续失效超过 100 ms。

### 风险

- 航向长期不可用时，大 Yaw 会持续通电并锁在零关节速度。若现场不喜欢"通电保持"，
  可以把第 3.3 节改动退化成"保持 X 秒后停机"。
- 重新标定会把世界零位重置为该时刻的实测角；对端在同一代次内重捕获，不会追旧目标。
  但跨代次的绝对角度不再连续，视觉绝对角标定需重新确认。

## 5. 编译

```sh
cd /home/shm-white/skywalker_ws
ZEPHYR_TOOLCHAIN_VARIANT=zephyr ZEPHYR_SDK_INSTALL_DIR=/home/shm-white/zephyr-sdk-1.0.1 \
  .venv/bin/west build -b dm_mc02/stm32h723xx skywalker_code/applications/sentry_gimbal \
  -d skywalker_code/build/sentry-gimbal
ZEPHYR_TOOLCHAIN_VARIANT=zephyr ZEPHYR_SDK_INSTALL_DIR=/home/shm-white/zephyr-sdk-1.0.1 \
  .venv/bin/west build -b dm_mc02/stm32h723xx skywalker_code/applications/sentry_chassis \
  -d skywalker_code/build/sentry-chassis
```

本次已在 2026-12-10 编译通过（云台 235192 B / 22.43 % FLASH，底盘 157488 B / 15.02 %），
并已用两个 DAPLink 烧录、`verify` 通过、复位运行：

| 板卡 | 结果 |
|---|---|
| 云台 `134244834173` | `Programming Finished` → `Verified OK` → `Resetting Target`；之后探针 USB/IP 链路损坏（`CMSIS-DAP command CMD_INFO failed`），需要用万向节那一侧的 DAPLink 重新插拔后再做在线判读。 |
| 底盘 `288485685614` | `Verified OK` → 复位运行；新固件起来后 `big_bus.status_.state=Running`、`last_recovery.count=0`（上一版启动时是 10 次 `ERROR_PASSIVE`），SysTick 递增证明主循环在跑。 |

云台新固件是否真的在跑，可以在**底盘侧**间接确认（云台探针坏掉时用这个方法）：
底盘 `main::endpoint.published_.peer` 里 `role=GimbalController`、`sender_uptime_ms` 递增、
`main::endpoint.published_.gimbal_imu.valid=true`（云台平面航向 Ready）。
本次读到的结果就是这一组：云台起来后 `safety_state=Active`、`gimbal_imu.valid=true`。

## 6. 现场验证与在线调试

### 6.1 烧录（保持未解锁）

两板各接一个 DAPLink，先烧云台再烧底盘：

```sh
west flash -d build/sentry-gimbal --runner openocd
west flash -d build/sentry-chassis --runner openocd
```

若 runner 找不到探针，用序列号直连（`/tmp/skydebug/oc_gimbal.cfg`、`oc_chassis.cfg`
用的是 `adapter serial <序列号>`）：

```sh
openocd -f /tmp/skydebug/oc_gimbal.cfg -c "init" -c "program build/sentry-gimbal/zephyr/zephyr.elf verify reset exit"
```

### 6.2 复现时的在线判读

启动 gdb server（脚本见 `/tmp/skydebug/oc_gimbal.cfg`，端口 3333；底盘 3334），
然后按 Ctrl-C 式短停读一次即可，不必长时间 halt：

```sh
GDB=/home/shm-white/zephyr-sdk-1.0.1/gnu/arm-zephyr-eabi/bin/arm-zephyr-eabi-gdb
$GDB -batch -nx \
  -ex "file applications/sentry_gimbal/build/dm_mc02/stm32h723xx/zephyr/zephyr.elf" \
  -ex "target extended-remote :3333" \
  -ex "p main::onboard_source.planar_yaw_" \
  -ex "p main::remote.service_.latest_.left_switch" \
  -ex "p main::gimbal.status_" \
  -ex "p main::endpoint.outgoing_.big_yaw_request" -ex "detach"
```

判读顺序：

1. `planar_yaw_.output_.state` 不是 `Ready` → 航向门控；看 `calibrated_`、`output_.rate_rad_s`。
   修复后应看到 `calibration_samples_` 重新累加并在约 2 s 内回到 `Ready`，
   `output_.generation` 由 1 变 2。
2. `output_.state=Ready` 但 `outgoing_.big_yaw_request.mode=Disabled` → 看
   `main::remote.service_.latest_`（左拨杆）、`main::gimbal.status_.reason`（本机小 Yaw）。
3. `mode=FollowCenter` 且 `target_rate_rad_s=0` → 通道开着、只在等航向或处在
   `big_channel_local_held` 保持窗内，此时底盘应当是 `Active`。

底盘侧：

```sh
$GDB -batch -nx \
  -ex "file applications/sentry_chassis/build/dm_mc02/stm32h723xx/zephyr/zephyr.elf" \
  -ex "target extended-remote :3334" \
  -ex "p main::big_drive.snapshot_" \
  -ex "p main::big_axis.status_" \
  -ex "p main::big_bus.status_.last_recovery" -ex "detach"
```

- `snapshot_.state`：`Active` 才算使能；`Fault` 看 `native_drive_status`
  （`0x8` 超压 / `0x9` 欠压 / `0xA` 过流 / `0xB`MOS 过温 / `0xC` 线圈过温 /
  `0xD` 通信丢失 / `0xE` 过载）。
- `snapshot_.last_fault.reason`：`3=DriveFault`、`4=UnexpectedDisabled`、`7=EnableTimeout`、
  `8=TransportError`。
- `big_bus.status_.last_recovery.controller_state`：出现 `CAN_STATE_ERROR_PASSIVE`
  且 `tx_err_cnt` 上涨，说明是线束/供电问题，不是本文件修的控制逻辑。

### 6.3 验收标准

- 快速左右拨右摇杆 30 次以上：大 Yaw 不掉使能；即使掉一次，松杆静止 2 s 内自行恢复。
- 底盘 `big_drive.snapshot_.state` 全程 `Active`；`enable_generation` 不再频繁自增
  （频繁自增=每次都在重新握手）。
- 云台 `planar_yaw_.output_.generation` 只在真正重新标定时才 +1。

## 7. 仍未验证 / 下一步

- **两块探针的 USB/IP 链路很脆。** 反复开合 openocd 会让 CMSIS-DAP 进入
  `command CMD_INFO failed`，此时只能重新插拔 DAPLink（Windows 侧 `usbipd detach` /
  `usbipd attach`）。另外 gdb 的 `detach` 在这套链路下**不一定会 resume**，
  看起来像"主控卡死"：读数全冻结、PC 不变。判活请用 openocd 原生命令，
  在同一会话里 `halt; reg pc; resume; sleep 400; halt; reg pc` 比对 PC，
  或比较 SysTick `0xE000E018`，不要用冻结的软件时间戳下结论。
- 本次没有抓到故障瞬间：修复依据是代码里可证的"一次性锁死 / 抖一帧就关通道"两条放大链，
  以及实测到的 IMU 读数失败计数。若复现后 `planar_yaw_` 仍是 `Ready` 而底盘
  `native_drive_status` 是 `0x8`/`0xA`，那就是 DM 驱动器自身保护，
  需要按 6.2 第 2 条继续查电源/线束，本次控制逻辑修改无效。
- 烧录后实测到一个待解释的现象：底盘侧读到的 `big_yaw_request.mode` 仍是
  `Disabled`，但同时 `permission.valid=true`、云台 `safety_state=Active`、
  `gimbal_imu.valid=true`。说明云台侧还有一项 `big_channel_authorized` 的合取为假
  （最可能是 `center_joint_valid` 或 `decision_matches`）。云台探针恢复后**第一优先**看：
  `main::gimbal` 的 `yawTelemetry().output_valid`、小 Yaw `snapshot_` 的
  `feedback_fresh`/`position_reference_valid`、以及 `main::remote.service_.latest_.left_switch`。
  这一项若常假，它本身就是"大 Yaw 永远不放行"的另一条独立原因。
- 断电重上电无法复位这一条，如果复现后确认是 DM 驱动内部锁存，需要单独确认
  J4310 的 `TIMEOUT` 与保护复位条件（达妙手册），软件只能做到尽快清错重试。
