# DJI 电机与共享 CAN 总线：接口与调用参考

> **定位**：统一 `Motor` / `CanBus` / `Group` 驱动契约的 DJI 协议族接口（GM6020 / M3508 / M2006），支持持续目标提交与单轴独立自动恢复。  
> **头文件 / 命名空间**：`include/drivers/motor/{dji_motor,dji_protocol,motor,can_bus,group,motor_types}.hpp` · `skywalker::motor` / `skywalker::motor::dji`  
> **Kconfig / 线程边界**：`CONFIG_SKYWALKER_DRIVER_MOTOR` + `CONFIG_SKYWALKER_MOTOR_DJI`；每条物理 CAN 独占一个 `CanBus` 及其 I/O 工作线程，单执行线程写入目标并统一 `commit()`，多读线程可安全拷贝 `snapshot()`。  
> **核心单位与约定**：effort 单位为 **A**，位置 `rad`、速度 `rad/s`、温度 `°C`、时间戳 `ms`；计算型 effort 须携带采样时的 `enable_generation`。

**接入状态：已有代码。** 统一电机驱动与台架样例已实现并接入正式双板应用；各轴 ID、方向、电流上限、机械零点与减速比按实车车型配置确认。单台设备掉线或故障不撤销同总线其他轴。

## 职责与关联

`Motor` 保存本轴运行意图、最新命令与真实反馈；`CanBus` 独占一条物理 CAN 控制器，负责帧打包、异步收发、限频协议重试与控制器总线恢复；`Group` 仅提供固定成员列表的显式批量启停与状态汇总，不持有电机状态也不传播故障。

输入 / 依赖：[板级：MC02 / RoboMaster Type-C](boards.md)

消费者：[VelocityMotor / PositionMotor 硬件闭环](motor-control.md)、[舵轮底盘与功率缩放](chassis.md)、[云台单轴与本地执行](gimbal.md)、[摩擦轮与拨盘发射执行](shooter.md)

## 接口契约

### 1. `gm6020()` / `m3508()` / `m2006()`

```cpp
dji::Config dji::gm6020(const dji::Gm6020Options &options);
dji::Config dji::m3508(const dji::M3508Options &options);
dji::Config dji::m2006(const dji::M2006Options &options);
```

按 DJI 型号构建 `dji::Config` 值配置，随后传入 `Motor(dji::Config)`。工厂函数纯构造值对象，不访问硬件、不发送 CAN、也不延迟校验总线拓扑。

| 参数 / 选项字段 | 含义与边界 |
| --- | --- |
| `options.id` | 电机 CAN ID：GM6020 为 `1–7`，M3508 / M2006 为 `1–8` |
| `options.current_limit_a` | 软件电流上限（A），须 `> 0` 且不超过协议满幅：GM6020 `≤ 3 A`，M3508 `≤ 20 A`，M2006 `≤ 10 A` |
| `options.gear_ratio` | 电机轴与输出轴转速比，须 `> 0`；M3508 默认 `19.0f`，M2006 默认 `36.0f`，GM6020 固定 `1.0f` |
| `Gm6020Options::encoder_zero_ticks` | 单圈编码器固定零点，`0–8191` tick，定义 `Feedback::absolute_position_rad` 的 `0 rad` |
| `Gm6020Options::current_mode_confirmed` | 仅在确认 GM6020 固件工作于电流控制模式后置 `true` |
| `options.timing` | `Timing` 超时组（ms，全部须 `> 0`），默认 `feedback=20`、`command=10`、`enable=100`、`retry=100` |

**返回 / 输出：** 返回 `dji::Config`；`Motor` 构造时复制保存配置。

**线程 / 时序：** 初始化阶段纯调用；`Motor` 不可拷贝、不可移动，对象须在整个固件生命周期存活。

**错误 / 边界：** 配置合法性在 `CanBus::start()` 统一校验；GM6020 未确认电流模式返回 `-EINVAL`。

### 2. `describe()`

```cpp
int dji::describe(const dji::Config &config, dji::Descriptor &out);
```

计算反馈帧 ID、组帧命令 ID、槽位与协议电流满幅：GM6020 反馈 `0x204 + id`、命令 `0x1FE` / `0x2FE`；M3508 / M2006 反馈 `0x200 + id`、命令 `0x200` / `0x1FF`。

| 参数 | 含义与边界 |
| --- | --- |
| `config` | DJI 电机配置 |
| `out` | 输出 `Descriptor`（含 `feedback_id`、`command_id`、`command_slot` 范围 `0–3`、`protocol_current_max_a`、`temperature_valid`） |

**返回 / 输出：** `0` 成功；不替代完整配置与总线冲突检查。

**线程 / 时序：** 无 I/O 纯函数；常规应用无需手算 CAN ID。

**错误 / 边界：** 型号或 ID 非法返回 `-EINVAL` / `-ERANGE`；同总线跨协议 TX/RX 冲突由 `CanBus::start()` 拒绝。

### 3. `decodeFeedback()` / `buildCommandFrame()`

```cpp
bool dji::decodeFeedback(const struct can_frame &frame, dji::RawFeedback &out);
int dji::buildCommandFrame(struct can_frame &frame, std::uint16_t command_id, const std::int16_t command_raw[4]);
```

底层协议编解码工具：解析编码器、RPM、原始电流、温度至 `RawFeedback`，或按大端字节序将 4 个 `int16_t` 槽位打包为标准 CAN 帧。业务代码应通过 `Motor` 下发指令，避免绕过限幅与超时保护。

| 参数 | 含义与边界 |
| --- | --- |
| `frame` | 标准 8 字节 CAN 数据帧 |
| `out` | 原始协议字段（`encoder` / `speed_rpm` / `current_raw` / `temperature_raw` / `timestamp_ms`），非 SI 单位 |
| `command_id` | DJI 合法组帧命令 ID（`0x200` / `0x1FF` / `0x1FE` / `0x2FE`） |
| `command_raw` | 4 个槽位的有符号原始电流值 |

**返回 / 输出：** `decodeFeedback` 返回帧是否合法；`buildCommandFrame` 返回 `0` 或负 errno。

**线程 / 时序：** 纯内存操作，不触发 CAN I/O；驱动内部在 `CanBus` 工作线程调用。

**错误 / 边界：** 非法帧或非标准 DLC 解码返回 `false`；不维护新鲜度、运行意图或命令超时。

### 4. `setCurrent()`

```cpp
[[nodiscard]] int Motor::setCurrent(float ampere);
[[nodiscard]] int Motor::setCurrent(float ampere, std::uint64_t sampled_enable_generation);
```

提交本轴电流目标（单位 A）。由外部反馈闭环计算得到的电流必须传入计算快照对应的 `sampled_enable_generation`，防止跨失能/重使能代次误发旧积分输出；不得在计算后重新读取新代次补填。

| 参数 | 含义与边界 |
| --- | --- |
| `ampere` | 有限电流目标（A），绝对值不得超过 `current_limit_a` |
| `sampled_enable_generation` | 计算本次输出时读取的 `MotorSnapshot::enable_generation` |

**返回 / 输出：** `0` 表示目标已被暂存；实际总线发送与电机执行须另行观测。

**线程 / 时序：** 由单一执行线程调用；离线或非 `Active` 状态下仍接受合法目标，反馈恢复后若未过期即按新目标执行。

**错误 / 边界：** 非有限值 `-EINVAL`；超出 `current_limit_a` `-ERANGE`；型号不支持电流模式 `-ENOTSUP`；已绑定控制器 producer 时外部直接调用 `-EACCES`。

### 5. `info()` / `snapshot()` / `active()`

```cpp
MotorInfo Motor::info() const;
MotorSnapshot Motor::snapshot() const;
bool Motor::active() const;
```

读取电机静态能力/限幅（`MotorInfo`）、实时状态副本（`MotorSnapshot`）或当前是否处于 `MotorState::Active`。`MotorSnapshot` 同时保留 SI 单位的 `feedback`（含连续 `position_rad`、单圈绝对角 `absolute_position_rad`、输出轴角速度 `velocity_rad_s`、电流 `current_a`、温度 `temperature_c` 与 `valid` 能力掩码）以及 `native_dji_feedback` 原始反馈、`enabled_requested`、`output_permitted`、`feedback_fresh`、`enable_generation`、`reference_generation`、`retry_count`、`last_fault` 和 `stop`。

**返回 / 输出：** 线程安全的值副本或布尔状态；读取不产生新反馈，也不延长任何时间戳。

**线程 / 时序：** 允许多读线程并发调用（内部短自旋锁保护）。

**错误 / 边界：** 使用前须同时检查 `feedback_fresh` 与 `feedback.valid` 对应能力位；`last_fault` 为历史记录，不代表当前仍处于故障态。

### 6. `enable()` / `disable()`

```cpp
[[nodiscard]] int Motor::enable();
[[nodiscard]] int Motor::disable();
```

`enable()` 幂等记录“请求运行”意图，设备离线时亦可调用；`disable()` 在“请求运行”由真变假时递增 `cancellation_generation` 以作废旧目标，并将本轴槽位切为安全零输出，已停止状态重复 `disable()` 不会清除之后新暂存的目标。

**返回 / 输出：** `0` 表示意图已被接收；不保证物理制动或远端立即停转。

**线程 / 时序：** 单一执行线程调用；隶属 `Group` 的电机仍可按单轴单独启停。

**错误 / 边界：** 所属 `CanBus` 未启动返回 `-EACCES`；代次溢出返回 `-EOVERFLOW`。

### 7. `reseedPosition()`

```cpp
[[nodiscard]] int Motor::reseedPosition(double known_position_rad);
```

依据可信机械参考重建本轴连续坐标 `Feedback::position_rad` 并递增 `reference_generation`。仅作用于主控内存坐标，不向电调写入零点，也不影响其他轴。

| 参数 | 含义与边界 |
| --- | --- |
| `known_position_rad` | 已确认的输出轴连续坐标（rad），禁止凭断电前记忆猜测圈数 |

**返回 / 输出：** `0` 成功，负 errno 拒绝。

**线程 / 时序：** 单一执行线程调用；调用后依赖连续坐标的闭环控制器会自动按 `reference_generation` 变更重置历史。

**错误 / 边界：** 非有限值、缺少有效编码器参考或未启动时返回负 errno。

### 8. `invalidateComputedEffort()`

```cpp
int Motor::invalidateComputedEffort();
```

仅作废当前已暂存的计算型 effort（输出切回零），保留 `enabled_requested` 运行意图。当外部传感器反馈缺失或本周期无法完成有效闭环计算时调用。

**返回 / 输出：** `0` 成功；已绑定控制器 producer 时普通外部调用返回 `-EACCES`（由 `VelocityMotor` / `PositionMotor` 内部以自身 producer 身份调用）。

**线程 / 时序：** 单一执行线程调用。

**错误 / 边界：** 不触发 `disable()`，不递增 `cancellation_generation`。

### 9. `CanBus` 构造 / `attach()` / `start()` / `busDevice()`

```cpp
explicit CanBus::CanBus(const device *can, BusOptions options = {});
[[nodiscard]] int CanBus::attach(Motor &motor);
template <class... Motors>
[[nodiscard]] int CanBus::attach(Motor &first, Motor &second, Motors &...rest);
[[nodiscard]] int CanBus::start();
const device *CanBus::busDevice() const;
```

每条物理 CAN 控制器仅允许一个 `CanBus` 所有者。初始化阶段调用单电机或可变参 `attach()` 挂接全部端点（同总线允许 DJI 与达妙电机混挂，上限 `CONFIG_SKYWALKER_MOTOR_MAX_MOTORS_PER_BUS` 默认 16），再调用一次 `start()` 校验配置、安装硬件过滤器并启动专属 CAN I/O 工作线程。

| 参数 | 含义与边界 |
| --- | --- |
| `can` | 独占的 Zephyr CAN 控制器设备指针 |
| `options` | `tx_timeout_ms` 默认 `2 ms`，`recovery_retry_ms` 默认 `100 ms` |

**返回 / 输出：** `0` 成功；负 errno 表示设备未就绪、容量满、ID 冲突或参数非法。

**线程 / 时序：** 启动线程顺序执行 `attach` → `start`；`start()` 后不可再动态 `attach` 新电机，且 `CanBus` 与所有已挂接 `Motor` 须存活至系统重启。

**错误 / 边界：** `start()` 失败会自动回滚已安装过滤器；`start()` 成功不等待物理电机上线。

### 10. `commit()` / `status()`

```cpp
[[nodiscard]] CommitResult CanBus::commit();
BusStatus CanBus::status() const;
```

`commit()` 将本总线全部电机的最新暂存命令作为一个原子批次发布给 I/O 工作线程；总线处于 `BusState::Recovering` 时仍继续接受发布。`status()` 返回 `BusState`（`Unstarted` / `Running` / `Recovering` / `ConfigBlocked`）、`latest_submitted_sequence`、`last_tx`、`superseded_batches`、`rx_overflows`、`rx_invalid_frames` 与 `last_recovery`。

**返回 / 输出：** `CommitResult{error, sequence}` 仅确认批次已发布到 I/O 线程；真实硬件发送结果须查 `status().last_tx`。

**线程 / 时序：** 每条物理 CAN 每控制周期在所有关联轴完成暂存后统一 `commit()` 一次；多条不同 CAN 总线可归属不同控制线程。

**错误 / 边界：** 总线未启动或永久配置阻塞时返回调用错误；`commit()` 不刷新原命令的 `command_written_ms` 年龄。

### 11. `Group` 构造 / `enable()` / `disable()` / `status()`

```cpp
template <class... Others>
explicit Group::Group(Motor &first, Others &...others);
explicit Group::Group(std::span<Motor *const> members);
[[nodiscard]] int Group::enable();
void Group::disable();
GroupStatus Group::status() const;
```

对固定成员列表执行显式批量 `enable()` / `disable()` 并汇总统计（`member_count` / `enabled_count` / `active_count` / `offline_count` / `fault_count`）。成员上限 `CONFIG_SKYWALKER_MOTOR_MAX_GROUP_MEMBERS`（默认 16）。

**返回 / 输出：** `enable()` 遇到首个调用错误时记录错误码但继续尝试其余成员；`status()` 返回瞬时统计副本。

**线程 / 时序：** 单一执行线程调用；`Group` 不拥有电机对象生命周期。

**错误 / 边界：** 不提供故障跨轴传播、就绪屏障或 `clearFault()` 语义；成员故障或掉线仍按单轴独立处理。

## 调用示例

### 持续运行意图与单总线统一提交

```cpp
#include <drivers/motor/can_bus.hpp>
#include <drivers/motor/dji_motor.hpp>

using namespace skywalker::motor;

static Motor drive(dji::m3508({.id = 1, .current_limit_a = 10.0f, .gear_ratio = 19.0f}));
static CanBus bus(DEVICE_DT_GET(DT_NODELABEL(can1)));

// 初始化：先 attach 全部端点，再 start()；不等待电机上线。
void controlStep(bool run_requested, float target_a) {
    if (run_requested) {
        (void)drive.enable();
        (void)drive.setCurrent(target_a);
    }
    else {
        (void)drive.disable();
    }
    const CommitResult published = bus.commit();
    const MotorSnapshot actual = drive.snapshot();
    (void)published;
    (void)actual;
}
```

上例演示直接电流指令（单位 A）。若该轴绑定了 [VelocityMotor / PositionMotor](motor-control.md)，则由控制器作为唯一 producer 调用 `axis.update()`，不得在同一轴混用 `Motor::setCurrent()`。

## 调用顺序

1. 按实车型号、CAN ID、电流上限、减速比与编码器零点静态构造 `Motor`、`CanBus`（及可选 `Group`）。
2. 调用 `bus.attach(...)` 挂接该物理 CAN 上的全部电机，再调用 `bus.start()`。
3. 控制周期内：运行意图有效时调用 `enable()` 与 `setCurrent()`（或闭环控制器 `update()`），否则 `disable()`。
4. 同总线全部机构暂存完毕后，调用一次 `bus.commit()`。
5. 通过 `motor.snapshot()` 与 `bus.status()` 分别观测单轴反馈新鲜度、运行态、停止进展和总线恢复记录。

## 配置与使用边界

| 配置项 | 作用与前提 |
| --- | --- |
| `CONFIG_SKYWALKER_DRIVER_MOTOR` / `CONFIG_SKYWALKER_MOTOR_DJI` | 启用统一电机框架与 DJI 协议后端（依赖 `CONFIG_CAN`） |
| `CONFIG_SKYWALKER_MOTOR_IO_STACK_SIZE` / `PRIORITY` | 每条 `CanBus` 独立 I/O 线程，默认栈 `3072 B`、优先级 `5`（正式应用按 1 kHz 调度可提升至 `1`） |
| `CONFIG_SKYWALKER_MOTOR_RX_QUEUE_DEPTH` | 每总线 RX 回调队列深度，默认 `32`；溢出记录 `rx_overflows` 并触发相关轴诊断 |
| `Timing` | 反馈（20 ms）、命令（10 ms）、使能（100 ms）、重试（100 ms）超时；`commit()` 不续期旧命令 |

- 共享 DJI 命令帧中，不可执行或未使能的槽位仅自身置零，不影响同帧其余正常槽位。
- 没有公共 `Motor::ready()` 或 `clearFault()` 接口；单轴在反馈恢复后按最新未过期命令自动恢复。
- `setter` 接受、`commit()` 发布、CAN TX 完成、电机机械执行属于四个不同阶段，不能互相替代。
- 反馈断流导致多圈参考失效时不可凭记忆猜圈数；须由可信机械依据调用 `reseedPosition()` 或采用 `AbsoluteNearest`。

## 正文与源码

- [电机公共契约](../modules/drivers/motor.md) · [DJI 驱动说明](../modules/drivers/motor-dji.md) · [周期调用指引](../guides/motor-workflow.md)
- [dji_motor.hpp](../../include/drivers/motor/dji_motor.hpp) · [dji_protocol.hpp](../../include/drivers/motor/dji_protocol.hpp) · [motor.hpp](../../include/drivers/motor/motor.hpp) · [can_bus.hpp](../../include/drivers/motor/can_bus.hpp) · [group.hpp](../../include/drivers/motor/group.hpp)
- [motor.cpp](../../drivers/motor/motor.cpp) · [can_bus.cpp](../../drivers/motor/can_bus.cpp) · [group.cpp](../../drivers/motor/group.cpp)
- [DJI 统一样例](../../samples/motor/dji_unified/src/main.cpp)

[全部接口参考](README.md) · [文档同步清单](../maintenance.md)
