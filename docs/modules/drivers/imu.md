# IMU 独立采集源、姿态滤波与温控

为板载 BMI088、外置 DM-IMU-L1 CAN 或 RS485 各建一个独立数据源，向控制线程提供带时间戳的快照。

每源一个采集所有者，可多线程读。默认每轮服务后休眠 1000 µs。时间戳为本机单调时钟 µs，向量用 m/s²、rad/s，温度用 °C。

按字段检查 `fresh_mask`。比较两个姿态时还要核对 `frame_id`、`epoch` 和姿态质量。

**源码**　[ImuSource](../../../include/drivers/imu/imu.hpp) · [快照类型](../../../include/drivers/imu/imu_types.hpp) · [ImuState](../../../drivers/imu/imu_state.cpp) · [ImuReceiver](../../../drivers/imu/imu_receiver.cpp) · [驱动实现](../../../drivers/imu/)

## 三类后端如何发布快照

```mermaid
flowchart TD
    Sensor["BMI088 · accel0 / gyro0<br/>分别读取与打时戳"] --> BMI["Bmi088Imu<br/>加速度、角速度、温度"]
    BMI -->|"两次读取成功且偏差合格"| EKF["可选 QuaternionEkf<br/>姿态、零偏与质量"]
    BMI -->|"可选平面航向"| Yaw["PlanarYawIntegrator<br/>独立校准与积分"]
    Push["独占 CAN（云台为 CAN3）· ActiveReport<br/>模块主动上报"] --> Can["DmImuCanSource<br/>64 帧队列，按类型解码"]
    Poll["独占 CAN（云台为 CAN3）· RequestReply<br/>主控轮询 RID"] --> Can
    UART["RS485 · AsyncUart + DMA<br/>24 字节请求应答"] --> Serial["DmImuRs485Source<br/>解析、比例换算"]
    BMI --> State["各实例自己的 ImuState<br/>按 updated_mask 校验并发布"]
    Yaw --> State
    EKF --> State
    Can --> State
    Serial --> State
    State --> Read["ImuReceiver.snapshot()<br/>委托源复制，读时计算年龄"]
    Read --> Snap["Snapshot<br/>逐字段 fresh_mask + reference + diagnostics"]
    State -->|"板载温度与有效性"| Heat["可选 ImuHeater<br/>接收线程每轮检查"]
    Heat --> PWM["imu-heater PWM"]
    Owner["ImuReceiver 工作线程<br/>一次 init()，循环 service()"] -.-> BMI
    Owner -.-> Can
    Owner -.-> Serial
```

每个 `ImuReceiver` 管理一个源。工作线程只调用一次 `source.init()`，即使初始化报错也继续调用 `service()`，以便 RS485 源在内部恢复 UART。

| 调用 | 预期结果与诊断 |
| --- | --- |
| `receiver.start()` | 0 表示已启动线程。检查 `status().init_complete`、`init_error`、`heater_init_error`。重复启动为 `-EALREADY` |
| `source.service()` | 自行调度时由唯一所有者调用。0 表示有进展，`-EAGAIN` 表示暂未更新。接收线程保留最近一次非 `-EAGAIN` 的 `service_error` |
| `receiver.snapshot()` | 短锁复制、锁外计算年龄，无外设 I/O。`status()` 单独读取，与快照不保证同一时刻 |
| 生命周期 | 使用接收线程后，由它独占源和加热器的初始化与服务。源、接收器、估计器、设备和 DMA 缓冲长期存活，无运行中销毁或重启接口 |

## Snapshot 字段与有效期

`capabilities` 表示支持的字段，`stamp.valid` 表示已有有效测量，`fresh_mask` 表示读取快照时尚未过期。仅 `State::Running` 计算新鲜位，`Uninitialized` 和 `Fault` 时为零。年龄须在 `[0, limit]` 内。

| `sample` 字段 | 掩码 / 默认有效期 | 单位和使用条件 |
| --- | --- | --- |
| `accel_m_s2` | `Accel`，20 ms | B 系三轴比力，m/s²，静止时含重力对应分量 |
| `gyro_rad_s` | `Gyro`，20 ms | B 系三轴角速度，rad/s |
| `orientation` | `Orientation`，20 ms | Hamilton 四元数 `w,x,y,z`，`q_WB` 将 B 系向量转到 W 系 |
| `temperature_c` | `Temperature`，1000 ms | °C，BMI088 与 CAN 支持，RS485 不发布 |
| `planar_yaw` | `PlanarYaw`，复用 `gyro_us`，20 ms | `yaw_rad`、`rate_rad_s`、`bias_rad_s` 和独立 `generation`。有效角要求 `Ready` |
| `reference`、`attitude_quality` | 随姿态使用 | `Unavailable`、`Unknown`、`Initializing`、`Tracking`、`Degraded`。外置源的 `Unknown` 表示没有设备收敛信息 |

每个 `Measurement` 有 `value` 和 `stamp{time_us, sequence, valid}`。`ImuState::publish()` 对一次 `Update` 整体校验，拒绝未来时间、时间倒退、非法数值和不匹配的姿态参考。加速度到达不会给旧姿态续期。`diagnostics` 记录 `last_error`、`io_errors`、`invalid_updates`、`transport_gaps` 与 `estimator`。

```cpp
// receiver 已启动，以下代码在读取线程中执行
const auto s = receiver.snapshot();
constexpr auto needed = skywalker::imu::Gyro | skywalker::imu::Orientation;
if ((s.fresh_mask & needed) == needed) {
    const auto &sample = s.sample;
    // 使用前按应用要求检查时间差、sample.reference 和 attitude_quality
    consume(sample.gyro_rad_s.value, sample.orientation.value);
}
```

## 安装变换与参考代次

S 是传感器，B 是安装后的载体，W 是局部世界。`sensor_to_body` 为 `q_BS`，初始化时归一化。若设备已做安装补偿，只应用剩余旋转。

```mermaid
flowchart LR
    S["S 系测量<br/>完成单位换算"] --> V["accel_B = R(q_BS) accel_S<br/>gyro_B = R(q_BS) gyro_S"]
    S --> Est["BMI088 在 S 系估计 q_WS"]
    D["外置设备姿态"] --> Dir{"设备给出 q_SW？"}
    Dir -->|"是"| Conj["取共轭得到 q_WS"]
    Dir -->|"否"| Q["q_WB = q_WS * conj(q_BS)"]
    Est --> Q
    Conj --> Q
    Q --> Ref["姿态绑定非零 frame_id / epoch"]
    V --> Out["按各字段时间戳发布"]
    Ref --> Out
    Reset["BMI088 检测到 EKF generation 改变<br/>或外置源成功 resetReference()"] --> Epoch["epoch 加 1，跳过 0<br/>撤销旧姿态时间戳"]
    Epoch --> Ref
    Out --> Use{"参考相同且字段新鲜？"}
    Use -->|"是"| Compare["按质量策略比较姿态"]
    Use -->|"否"| Anchor["等待新姿态，重新建立参考"]
```

- BMI088 默认 `{frame_id=1, epoch=1}`，DM 两后端默认 `{2,1}`。应用需为独立参考指定可区分的身份。收到新帧或普通通信恢复不会自动证明远端参考未变。
- 确知外置设备归零、校准或重启后，由**源所有者**调用 `resetReference()`，仅改变本地参考。CAN 存在在途事务时返回 `-EBUSY`，成功后清队列并隔离一个应答超时窗口。RS485 丢弃残帧、回到空闲并延迟下一请求。
- [Bmi088Imu](../../../include/drivers/imu/bmi088_imu.hpp) 默认 `sample_period_us=1000`、`temperature_period_us=10000`、`max_input_skew_us=2000`。两路读取独立发布，超出时间差时跳过 [EKF](kalman-matrix.md) 并报告 `-ESTALE`。未传估计器时不发布四元数。
- 可选 `lever_arm_m` 为 B 系偏移，两路成功时扣除 `ω × (ω × r)`。`correct_gyro_bias` 要求估计器，在初始化结束后先减 S 系零偏再旋转。它与 `planar_yaw_enabled` 互斥。[平面航向](../../../include/control/planar_yaw.hpp)针对近水平载体，每次完成静止校准才推进自己的代次，独立于姿态重置。

## DM-IMU-L1 CAN

[云台设备树](../../../config/vehicle/installed/gimbal.overlay)将 `imu-can` 指向 CAN3。[双 IMU 示例](../../../samples/imu/dual_imu/app.overlay)按 1 Mbit/s 配置。`DmImuCanSource` 独占控制器，已被 `motor::CanBus` 等启动时返回 `-EBUSY`。模块模式、地址、速率和上报项需在设备端保存，驱动只读。

| [Config](../../../include/drivers/imu/dm_imu_can.hpp) 字段 | 默认值与约束 |
| --- | --- |
| `can`、`slave_id`、`feedback_id` | 传入可用设备。请求发到 `0x01`，接收 `0x11`，须为不同的标准 ID |
| `mode` | 默认 `ActiveReport` 只收。`RequestReply` 用于被动模块，一次一个请求 |
| `attitude` | `Quaternion=4`，可选 `Euler=3`。只发布选定的姿态流 |
| `request_interval_us`、`response_timeout_us` | 事务结束后至少等 1000 µs；TX 完成后应答窗口 50000 µs |
| `max_retries`、`recovery_retry_us` | 默认重试 2 次，允许 0–3。控制器恢复重试 100000 µs |
| `device_quaternion_is_world_to_sensor` | 默认 `false`，设备给出反向旋转时设为 `true` |

被动请求为 `CC RID 00 DD 00 00 00 00`，轮询姿态 4 或 3 → 角速度 2 → 加速度 1。按 RID 和接收时间窗口匹配，无事务序号，无法完全区分同 RID 的迟到回复。[解码实现](../../../drivers/imu/dm_imu_can.cpp)要求响应 ID 匹配、flags 为 0、DLC 为 8。

| B0 | B1–B7 的解释 | 发布前换算 |
| --- | --- | --- |
| 1 | B1 为整数温度，B2/4/6 各起一个小端 u16，X/Y/Z | `raw × 470.4 / 65535 − 235.2` m/s²，同时更新温度 |
| 2 | B2/4/6 小端 u16，X/Y/Z | `raw × 69.76 / 65535 − 34.88` rad/s |
| 3 | B2/4/6 小端 u16，顺序 pitch、yaw、roll | pitch 映射 ±90°，另两轴 ±180°，转 rad 后按 roll、pitch、yaw 构造四元数 |
| 4 | B1–B7 连续四个 14 位数，W/X/Y/Z，高位先行。W 为 `(B1 << 6) + (B2 >> 2)` | 每分量 `raw × 2 / 16383 − 1`，再归一化 |

接收回调入队并记录本机时间。队列溢出会丢弃积压并记录断流。总线异常进入 `Fault`，等待在途 TX 回调结束后复用上下文。排障看 `dm_imu_can` 日志，主动模式 `tx=0` 正常，被动模式对比 `tx/replies/timeouts`。

## DM-IMU-L1 RS485

[RS485 源](../../../drivers/imu/dm_imu_rs485.cpp)通过 `AsyncUart` 轮询[协议头文件](../../../include/drivers/imu/dm_imu_protocol.hpp)注明的 2.0.3.0 固件，使用[固定 24 字节协议](../../../drivers/imu/dm_imu_protocol.cpp)。帧头 `A5 0D ID RID`，B4 为 0，B5 起为小端 float32，B21 为响应码，末尾 `00 5A`，无 CRC。收发器须抑制本机回显。

| RS485 参数 | 默认值或处理方式 |
| --- | --- |
| `protocol.id` / RID 顺序 | ID 为 1，依次请求 3（四元数）、1（角速度）、0（加速度） |
| `assembly_timeout_us` / `response_timeout_us` | 组帧 20 ms，应答 50 ms |
| `max_retries` / 事务间隔 | 默认重试 2 次，可配置 0–3 次。事务结束后等 1 ms |
| `acceleration_scale` / `angular_velocity_scale` | 默认均为 1，先按比例换算再旋转 |
| 到达时间 | UART 块时间戳的精度为 ms，换算成 µs 后仍保留该精度 |

## ImuHeater 与板级 PWM

| 板卡 | `imu-heater` | PWM 周期 |
| --- | --- | ---: |
| [MC02](../../../boards/damiao/dm_mc02/dm_mc02.dts) | TIM3_CH4 / PB1 | 20 ms |
| [Type-C](../../../boards/rm_typec/rm_typec.dts) | TIM10_CH1 / PF6 | 20 ms |

[温控器](../../../drivers/imu/imu_heater.cpp)从 `PWM_DT_SPEC_GET(DT_ALIAS(imu_heater))` 接收配置。`init()` 先写零占空比。默认目标 50 °C，控制周期 100 ms，温度超时 200 ms，PID 输出 duty 为 0–1。这个超时比快照温度的 1 s 更短。

加热器初始化成功后，即使本轮没有新测量，接收线程也会检查温度。过期、非有限、低于 −40 °C、达到 65 °C、时间倒退或 PID/PWM 错误都会触发清历史并尝试关闭。查 `heater_error` 和 `heater_disable_error` 区分原始错误与关断失败，后者发生时 duty 保留上次记录。

## 编译选择

| [Kconfig](../../../drivers/imu/Kconfig) | 作用 |
| --- | --- |
| `CONFIG_SKYWALKER_IMU` | 独立源和快照基础，依赖 `CONFIG_CPP` |
| `CONFIG_SKYWALKER_IMU_RECEIVER` | 依赖多线程。`CONFIG_SKYWALKER_IMU_RX_STACK_SIZE` 默认 8192 字节，`CONFIG_SKYWALKER_IMU_RX_PRIORITY` 默认 6 |
| `CONFIG_SKYWALKER_IMU_BMI088` | 依赖 `CONFIG_SENSOR` 及 `CONFIG_BMI08X` 或 `CONFIG_SKYWALKER_SIM_IMU` |
| `CONFIG_SKYWALKER_ATTITUDE_EKF` / `CONFIG_SKYWALKER_IMU_HEATER` | 分别启用估计器与 PWM 温控，温控还依赖 `CONFIG_PWM` |
| `CONFIG_SKYWALKER_IMU_DM_CAN` | 依赖 `CONFIG_CAN`。应用用 `CONFIG_SKYWALKER_IMU_DM_CAN_PASSIVE` 选择被动模式，默认 n |
| `CONFIG_SKYWALKER_IMU_DM_CAN_SLAVE_ID` / `CONFIG_SKYWALKER_IMU_DM_CAN_FEEDBACK_ID` | 应用配置地址，实例最终使用传入的 `Config` |
| `CONFIG_SKYWALKER_IMU_DM_RS485` | 依赖 `CONFIG_SKYWALKER_UART_TRANSPORT`，选择 `CONFIG_SKYWALKER_IMU_DM_PROTOCOL` |

## 相关文档

[IMU API](../../api/imu.md) · [单独检查头部 IMU](../../../samples/bringup/gimbal_head_imu/README.md) · [双 IMU](../../../samples/imu/dual_imu/README.md) · [惯性参考 API](../../api/inertial.md)
