# 达妙电机的 MIT、速度与位置速度接口

达妙 J4310-2EC-V1.1 支持 MIT、速度和位置速度三种模式。按驱动器保存的模式与量程构造 `Motor`，通过 `CanBus` 提交目标，通过 `snapshot()` 读取反馈并确认停机。

| 接入项 | 约定 |
| --- | --- |
| 头文件与命名空间 | `include/drivers/motor/{dm_motor,dm_protocol,motor,can_bus,group,motor_types}.hpp` · `skywalker::motor` / `skywalker::motor::dm` |
| 配置与线程 | `CONFIG_SKYWALKER_DRIVER_MOTOR` + `CONFIG_SKYWALKER_MOTOR_DM`。每条物理 CAN 独占一个 `CanBus` 工作线程，单执行线程写入意图并 `commit()`，多读线程可拷贝 `snapshot()`。 |
| 单位与约束 | effort 单位为 **N·m**，位置 `rad`、速度 `rad/s`、温度 `°C`、时间戳 `ms`。驱动器固件持久化模式与 PMAX / VMAX / TMAX 必须与软件配置一致。 |

## 职责与关联

`Motor` 保存运行意图、模式命令、故障重试状态及原生/连续两套位置反馈。`CanBus` 负责协议特殊帧（Enable / Disable / ClearError）与控制帧调度、限频重试及总线恢复，并可与 DJI 电机共享物理 CAN。`Group` 仅执行显式批量启停与计数汇总。

输入 / 依赖：[板级：MC02 / RoboMaster Type-C](boards.md)

消费者：[VelocityMotor / PositionMotor 硬件闭环](motor-control.md)、[云台单轴与本地执行](gimbal.md)、[大 Yaw 回中与独立速度环](big-yaw.md)

## 接口契约

### `j4310Mit()` / `j4310Velocity()` / `j4310PositionVelocity()`

```cpp
dm::Config dm::j4310Mit(const dm::J4310Options &options);
dm::Config dm::j4310Velocity(const dm::J4310Options &options);
dm::Config dm::j4310PositionVelocity(const dm::J4310Options &options);
```

按目标工作模式构建 `dm::Config` 值配置后传给 `Motor(dm::Config)`。工厂不会自动改写电机固件持久化模式，电机须事先通过上位机工具配置并保存对应模式。

| 参数 / 选项字段 | 含义与边界 |
| --- | --- |
| `options.id` | 电机 CAN ID，范围 `1–15` |
| `options.master_id` | 驱动器反馈帧标准 CAN ID（`0–0x7FF`），不得与总线任意 TX 控制帧 ID 冲突 |
| `position_max_rad` / `velocity_max_rad_s` / `torque_max_nm` | 须严格匹配驱动器保存的 PMAX / VMAX / TMAX（均为正数），用于量化与反馈解码 |
| `options.torque_limit_nm` | 应用软件力矩上限（N·m），须 `> 0` 且 `≤ torque_max_nm` |
| `options.timing` | J4310 默认超时（ms）：`feedback=50`、`command=20`、`enable=3000`、`retry=100` |

**返回值**　返回 `dm::Config`。交给 `Motor(dm::Config)` 值存储。

**调用时机**　初始化阶段纯调用。`Motor` 不可拷贝/移动，生命周期须覆盖固件全程。

**边界**　完整参数校验在 `CanBus::start()` 执行。不支持的型号/模式返回 `-EINVAL`，量程或限幅越界返回 `-ERANGE`。

### `describe()` / `controlFrameId()`

```cpp
int dm::describe(const dm::Config &config, dm::Descriptor &out);
int dm::controlFrameId(dm::ControlMode mode, std::uint16_t motor_id, std::uint16_t &out);
```

计算不同模式的控制帧标准 ID：`Mit` 为 `id`，`PositionVelocity` 为 `0x100 + id`，`Velocity` 为 `0x200 + id`。反馈帧按 `master_id` 接收，再由帧内 `motor_id` 分流到对应电机实例。

| 参数 | 含义与边界 |
| --- | --- |
| `config` / `mode` | 须与驱动器固件当前模式一致 |
| `motor_id` | 电机地址 `1–15` |
| `out` | 输出 `Descriptor` 或计算后的控制帧 CAN ID |

**返回值**　`0` 成功，负 errno 表示参数非法。

**调用时机**　纯函数，无 CAN I/O。

**边界**　`-EINVAL` / `-ERANGE` 表示型号、模式或地址越界。同总线多台 DM 电机可共用同一反馈 `master_id`，但帧内 `motor_id` 必须互不相同。

### `buildMitFrame()` / `buildVelocityFrame()` / `buildPositionVelocityFrame()`

```cpp
int dm::buildMitFrame(std::uint16_t motor_id, const dm::Limits &limits, const dm::MitCommand &command, struct can_frame &out);
int dm::buildVelocityFrame(std::uint16_t motor_id, float velocity_rad_s, struct can_frame &out);
int dm::buildPositionVelocityFrame(std::uint16_t motor_id, float position_rad, float velocity_rad_s, struct can_frame &out);
```

底层协议编帧函数：MIT 按 16 位位置与各 12 位速度 / `kp` / `kd` / `torque_ff_nm` 量化打包。速度与位置速度模式按小端 IEEE 754 float 打包。正常业务应调用 `Motor` setter，避免绕开软件限幅与使能生命周期。

| 参数 | 含义与边界 |
| --- | --- |
| `motor_id` | 电机地址 `1–15` |
| `limits` | 与驱动器一致的 `Limits{position_max_rad, velocity_max_rad_s, torque_max_nm}` |
| `command` | `MitCommand{position_rad, velocity_rad_s, kp, kd, torque_ff_nm}` |
| `position_rad` / `velocity_rad_s` | 对应模式浮点目标 |
| `out` | 编码后的标准 CAN 帧 |

**返回值**　`0` 编帧完成，负 errno 表示参数非有限或越界。函数不发送帧。

**调用时机**　纯编解码，驱动内部在 `CanBus` 工作线程执行。

**边界**　协议量程 `TMAX` 不等于应用 `torque_limit_nm`。绕过 `Motor` 会丢失软件力矩限幅与命令超时检查。

### `buildSpecialFrame()` / `decodeFeedback()` / `isFaultStatus()`

```cpp
int dm::buildSpecialFrame(dm::ControlMode mode, std::uint16_t motor_id, dm::SpecialCommand command, struct can_frame &out);
int dm::decodeFeedback(const struct can_frame &frame, std::uint8_t expected_motor_id, const dm::Limits &limits, dm::DecodedFeedback &out);
bool dm::isFaultStatus(dm::DriveStatus status);
```

编码特殊协议命令（`ClearError=0xFB`、`Enable=0xFC`、`Disable=0xFD`、`SaveZero=0xFE`）、解码驱动器反馈帧并判定故障状态。除 `Disabled` 与 `Enabled` 外，`isFaultStatus()` 均返回 `true`，包括 `OverVoltage=0x8` 至 `Overload=0xE` 和 `Unknown=0xF`。`SaveZero` 仅作为底层协议能力存在，统一 `Motor` 公开接口不暴露硬件写零操作。

| 参数 | 含义与边界 |
| --- | --- |
| `mode` / `motor_id` / `command` | 真实固件模式、电机地址与特殊命令枚举 |
| `frame` / `expected_motor_id` / `limits` | 反馈 CAN 帧、预期帧内地址与真实量程 |
| `out` / `status` | 解码输出 `DecodedFeedback` 或驱动状态枚举 `DriveStatus` |

**返回值**　编解码成功返回 `0`。`decodeFeedback()` 遇到非标准 8 字节数据帧返回 `-EBADMSG`，帧内地址不匹配返回 `-ENOENT`。`isFaultStatus()` 返回该状态是否属于驱动故障。

**调用时机**　纯编解码。驱动在 CAN RX 回调入队后于工作线程解析。

**边界**　不能把 `Disable` 帧 TX 完成当作驱动已失能：`StopProgress::DriveConfirmed` 表示后续反馈确认进入 `DriveStatus::Disabled`，`Unreachable` 表示超时未获确认。

### `setTorque()` / `setMit()` / `setVelocity()` / `setPositionVelocity()`

```cpp
[[nodiscard]] int Motor::setTorque(float newton_meter);
[[nodiscard]] int Motor::setTorque(float newton_meter, std::uint64_t sampled_enable_generation);
[[nodiscard]] int Motor::setMit(const dm::MitCommand &command);
[[nodiscard]] int Motor::setVelocity(float rad_s);
[[nodiscard]] int Motor::setPositionVelocity(float rad, float max_rad_s);
```

| 固件模式 | 暂存接口 | 参数约束 |
| --- | --- | --- |
| `Mit` | `setTorque()` | 力矩绝对值不超过 `torque_limit_nm`。闭环计算须传入采样时的 `enable_generation` |
| `Mit` | `setMit()` | 位置和速度在量程内，`kp` 为 0–500，`kd` 为 0–5，`torque_ff_nm` 受软件力矩上限约束 |
| `Velocity` | `setVelocity()` | 有符号速度的绝对值不超过 `velocity_max_rad_s` |
| `PositionVelocity` | `setPositionVelocity()` | 位置在量程内，`max_rad_s` 为 0 到 `velocity_max_rad_s` 之间的非负上限 |

`PositionMotor` 配置 `mit_damping_kd > 0` 时，通过内部 `setMitFrom()` 组合阻尼与力矩前馈。底层两个浮点编帧函数不接收 `Limits`，不会代替上述范围检查。

**返回值**　`0` 表示目标被暂存。实际状态与执行结果另行通过 `snapshot()` 观测。

**调用时机**　单一执行线程调用。离线或重试期间继续接受合法目标。

**边界**　非有限输入 `-EINVAL`。超出 `torque_limit_nm` 或 `Limits` `-ERANGE`。当前模式不支持该指令 `-ENOTSUP`。已绑定控制器 producer 时外部直写 `-EACCES`。

### `info()` / `snapshot()` / `active()`

```cpp
MotorInfo Motor::info() const;
MotorSnapshot Motor::snapshot() const;
bool Motor::active() const;
```

查询静态能力（`MotorInfo`）、实时状态副本（`MotorSnapshot`）或是否已请求使能、处于 `Active`、允许输出且反馈新鲜。除通用 `feedback` 外，DM 电机在 `MotorSnapshot` 中提供以下专有字段：

| `MotorSnapshot` 专有字段 | 语义与生命周期 |
| --- | --- |
| `native_position_rad` / `native_position_valid` | 驱动器原始单帧解码角（`[-PMAX, +PMAX]`） |
| `native_unwrapped_position_rad` / `native_unwrapped_position_valid` / `native_wrap_count` | 跨 `±PMAX` 连续展开的固定协议坐标。首帧保留原始角，**不受 `disable()`/`enable()` 或 `reseedPosition()` 重置**，反馈间断时也保留原回卷计数 |
| `native_mos_temperature_c` / `native_rotor_temperature_c` / `native_temperatures_valid` | 驱动 MOS 与转子温度（°C） |
| `native_drive_status` / `native_drive_status_valid` | 原始 `dm::DriveStatus` 数值编码 |

**返回值**　线程安全的值副本或布尔值。读取不生产新反馈。

**调用时机**　多读线程安全（内部自旋锁保护）。

**边界**　大 Yaw 等机构使用原生展开角时，要按驱动器 `PMAX` 识别回卷（例如 `±25 rad`，周期为 `50 rad`）。检查 `feedback_fresh`、对应的 `*_valid` 和 `feedback.timestamp_ms`。断流期间的未知运动无法靠保留的计数还原。

### `enable()` / `disable()` / `reseedPosition()` / `invalidateComputedEffort()`

```cpp
[[nodiscard]] int Motor::enable();
[[nodiscard]] int Motor::disable();
[[nodiscard]] int Motor::reseedPosition(double known_position_rad);
int Motor::invalidateComputedEffort();
```

- `enable()` / `disable()`：记录运行意图。`enable()` 下工作线程按 `retry_interval_ms` 限频发送探测/清错/使能帧。`disable()` 在真→假跳变时取消旧命令并下发协议 `Disable`，通过 `StopReport` 跟踪 `Pending → TxComplete → DriveConfirmed / Unreachable`。
- `reseedPosition(known_position_rad)`：仅重设相对坐标 `Feedback::position_rad` 并递增 `reference_generation`，不修改驱动器固件零点，也不影响 `native_unwrapped_position_rad`。
- `invalidateComputedEffort()`：仅作废计算型力矩输出，保留运行意图。

**返回值**　`0` 请求已接受。`enable()` / `disable()` 在总线未启动时返回 `-EACCES`。绑定控制器后，外部直接调用 `invalidateComputedEffort()` 返回 `-EACCES`。`reseedPosition()` 要求反馈新鲜，否则返回 `-EAGAIN`。

**调用时机**　单一执行线程调用。

**边界**　驱动器故障时由工作线程自动限频执行 `ClearError` + `Enable`，无公共 `clearFault()` 方法。

### `CanBus` 与 `Group` 公共总线接口

```cpp
explicit CanBus::CanBus(const device *can, BusOptions options = {});
[[nodiscard]] int CanBus::attach(Motor &motor);
template <class... Motors>
[[nodiscard]] int CanBus::attach(Motor &first, Motor &second, Motors &...rest);
[[nodiscard]] int CanBus::start();
[[nodiscard]] CommitResult CanBus::commit();
BusStatus CanBus::status() const;
explicit Group::Group(std::span<Motor *const> members);
[[nodiscard]] int Group::enable();
void Group::disable();
GroupStatus Group::status() const;
```

与 DJI 家族共享同一套 `CanBus` 与 `Group` 契约：每条物理 CAN 独占一个 `CanBus`（可混挂 DJI 与 DM 电机），初始化 `attach` 全部电机后 `start()`，每周期所有轴暂存完毕统一 `commit()` 一次。详见 [DJI 电机与共享 CAN 总线](motor-dji.md)。

## 调用示例

### MIT 力矩控制与状态观测

```cpp
#include <drivers/motor/can_bus.hpp>
#include <drivers/motor/dm_motor.hpp>

using namespace skywalker::motor;

// 以下量程仅作示例。进入控制周期前须完成 bus.attach(pitch) 和 bus.start()。
static Motor pitch(dm::j4310Mit({
    .id = 1,
    .master_id = 0x00,
    .position_max_rad = 12.5f,
    .velocity_max_rad_s = 30.0f,
    .torque_max_nm = 10.0f,
    .torque_limit_nm = 5.0f,
}));
static CanBus bus(DEVICE_DT_GET(DT_NODELABEL(can2)));

void controlStep(bool run_requested, float torque_nm) {
    if (run_requested) {
        (void)pitch.enable();
        (void)pitch.setTorque(torque_nm);
    }
    else {
        (void)pitch.disable();
    }
    const CommitResult published = bus.commit();
    const MotorSnapshot snap = pitch.snapshot();
    (void)published;
    (void)snap;
}
```

effort 单位为 N·m。若轴绑定了 `PositionMotor` / `VelocityMotor`，应统一改由控制器 `update()` / `updateExternalVelocity()` 输出，避免 producer 冲突。

## 调用顺序

1. 核对驱动器固件保存的模式与 PMAX / VMAX / TMAX，静态构造 `Motor` 与 `CanBus`。
2. `attach()` 总线全部电机后调用 `start()`，不阻塞等待设备上线。
3. 运行意图有效时每周期调用 `enable()` + 对应模式 setter（或控制器 `update()`）+ 总线统一 `commit()`。
4. 工作线程独立对各轴执行探测、清错、使能与限频重试，反馈新鲜且进入 `Active` 后执行最新未过期命令。
5. 停止时调用 `disable()`，通过 `snapshot().stop.progress` 观测是否已获驱动确认。

## 配置与使用边界

| 配置项 | 作用与前提 |
| --- | --- |
| `CONFIG_SKYWALKER_DRIVER_MOTOR` / `CONFIG_SKYWALKER_MOTOR_DM` | 启用统一电机驱动与达妙协议后端（依赖 `CONFIG_CAN`） |
| `Limits`（PMAX / VMAX / TMAX） | 必须与驱动器上位机配置完全一致，否则位置/速度/力矩解码与量化将整体失真 |
| `Timing` | J4310 默认 `50 / 20 / 3000 / 100 ms`。`commit()` 或重试均不延长原始命令年龄 |
| 物理总线所有权 | 禁止将 `CanBus` 与 `DmImuCanSource` 或 `CanInterBoardTransport` 复用同一 CAN 控制器 |

- 原生 `Velocity` / `PositionVelocity` 模式不与主控力矩闭环（`VelocityMotor` / `PositionMotor`）混用。
- `native_unwrapped_position_rad` 保留驱动原始零点并跨 `±PMAX` 展开，适用于重启前大角度绝对机械偏角追踪。`Feedback::position_rad` 以首帧为 `0 rad` 且可被 `reseedPosition()` 调整。
- 历史 `MotorSnapshot::last_fault` / `BusStatus::last_recovery` 不会因后续恢复自动清空，判别当前是否异常应看 `state`、`feedback_fresh` 与 `output_permitted`。

## 正文与源码

- [电机公共契约](../modules/drivers/motor.md) · [达妙驱动说明](../modules/drivers/motor-dm.md) · [三模式台架说明](../../samples/motor/DM_J4310_EXAMPLES.md)
- [dm_motor.hpp](../../include/drivers/motor/dm_motor.hpp) · [dm_protocol.hpp](../../include/drivers/motor/dm_protocol.hpp) · [motor.hpp](../../include/drivers/motor/motor.hpp) · [can_bus.hpp](../../include/drivers/motor/can_bus.hpp)
- [dm_protocol.cpp](../../drivers/motor/dm/dm_protocol.cpp) · [motor.cpp](../../drivers/motor/motor.cpp) · [can_bus.cpp](../../drivers/motor/can_bus.cpp)
- [MIT 控制样例](../../samples/motor/dm_mit_control/src/main.cpp)

[全部接口参考](README.md) · [文档同步清单](../maintenance.md)
