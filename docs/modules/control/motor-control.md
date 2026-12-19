# 速度与位置电机控制：VelocityMotor 与 PositionMotor

把单轴 `MotorSnapshot` 和当前目标送入纯 C 控制内核，暂存带采样代次的电流或力矩。`PositionMotor` 还可切换到外部陀螺速度反馈。

每轴由一个执行线程写入，每拍只选一条控制路径。位置、速度、加速度分别用 rad、rad/s、rad/s²，`dt_s` 用 s，输出用 A 或 N·m。

**源码**　[VelocityMotor](../../../include/control/velocity_motor.hpp) · [PositionMotor](../../../include/control/position_motor.hpp) · [单位与诊断枚举](../../../include/control/motor_common.hpp) · [控制器实现](../../../lib/control/motor_control.cpp)

## 从目标到总线发送

| 阶段 | 判断依据 |
| --- | --- |
| 接收目标 | `update() == 0` 包含等待状态。查看 `target_sequence` 和 `issue` |
| 暂存输出 | `output_valid == true` 表示本次成功暂存，首拍可能为零 |
| 发布批次 | 同一总线的各轴更新完后调用一次 `bus.commit()`，记录返回的 `error` 和 `sequence` |
| 观测发送 | 结合 `bus.status().last_tx` 的用途、序号和错误定位最近一次传输，详见[公共电机模型](../drivers/motor.md) |

## 选择控制器与绑定输出

| 目标来源 | 控制入口 | 必需反馈与用途 |
| --- | --- | --- |
| 输出轴速度 | `VelocityMotor::update(v, dt)` | 新鲜 `FeedbackVelocity`，无需连续角 |
| 编码器位置 | `PositionMotor::update(p, dt)` | 新鲜速度与所选模式的位置，内部运行位置、速度两环 |
| 可行轨迹 | `PositionMotor::update(p, v_ref, a_ref, dt)` | 与位置路径相同，附加同一轨迹的速度和加速度前馈 |
| 外置头部 IMU 与应用姿态外环 | `PositionMotor::updateExternalVelocity(input, dt)` | 外部角速度用于内环，同时保留本轴电机速度、位置和参考检查 |

启用 `CONFIG_SKYWALKER_LIB_MOTOR_CONTROL`，依赖 `CONFIG_CPP`、`CONFIG_SKYWALKER_DRIVER_MOTOR` 和至少一个电机家族，自动选择 `CONFIG_SKYWALKER_LIB_CONTROL`。装配顺序为 `attach` 全部电机 → `bus.start()` → 各控制器 `configure()` → 周期启停与更新 → `bus.commit()`。

| `configure()` 检查项 | 要求 |
| --- | --- |
| `effort_unit` | DJI 用 `EffortUnit::Ampere`，要求 `CommandCurrent`。DM MIT 用 `EffortUnit::NewtonMeter`，要求 `CommandTorque`。`Unspecified` 无效；DM 原生 Velocity / PosVel 直接走[驱动接口](../drivers/motor-dm.md) |
| 环路限幅 | 每个已启用速度环的 `effort_abs_max` 须满足 `0 ≤ effort_abs_max ≤ 电机软件上限`。外环输出上下限必须落在内环速度请求范围内 |
| 时间范围 | 编码器串级两个 PID 的 dt 区间必须有交集。外置路径单独采用 `external_velocity.regulator.feedback` 的范围 |
| 可选路径 | `has_external_velocity=true` 才校验并启用外部速度环。`external_acceleration_effort_gain` 有限且非负；`mit_damping_kd` 在 0–5 内，正值要求 DM MIT 力矩输出 |
| 写入身份 | 默认使用控制器自身地址。已绑定不同身份返回 `-EBUSY`，重复配置返回 `-EALREADY`。共享 `execution_owner` 时同一执行线程每拍只选一个控制器写值 |

控制器构造时复制配置，`configure()` 绑定写入身份。此后不要再用 `Motor` 的直接 setter 混写。`enable()` 和 `disable()` 仍由应用决定。合法目标可在电机未上线时持续提交，恢复计算依靠应用继续调用更新函数。

## PositionMotor 双模式内部路径

```mermaid
flowchart TD
    Snap["采样一次 MotorSnapshot"] --> Inputs{"配置、目标、dt 数值合法？"}
    Inputs -->|"否"| Error["返回负错误码，查看 error 和 issue"]
    Inputs -->|"是"| Gate{"本轴参考可用、字段有效且新鲜<br/>Active 且周期合格？"}
    Gate -->|"等待"| Wait["作废旧计算输出，清本轴历史<br/>issue 说明原因，output_valid = false"]
    Gate -->|"通过"| Gen{"enable_generation 或<br/>reference_generation 变化？"}
    Gen -->|"是"| Reset["按新反馈重建所选环路历史<br/>禁止沿用前一代积分"]
    Gen -->|"否"| Switch{"同代有效环路交接？"}
    Switch -->|"是"| Seed["用新环实测速率初始化斜坡<br/>按上次 effort − 新前馈预置积分"]
    Switch -->|"否"| Mode{"本拍调用入口"}
    Seed --> Mode
    Reset --> Mode
    Mode -->|"update()"| Encoder["ActiveLoop::EncoderPosition<br/>解析参考与本地坐标"]
    Encoder --> Cold{"首次有效或历史重建<br/>且没有同代交接？"}
    Cold -->|"是"| Zero["跳过本拍串级 step<br/>暂存零 effort"]
    Cold -->|"否"| Outer["位置 PID + 可选轨迹速度前馈<br/>限速后进入编码器速度环"]
    Outer --> Inner["实测电机速度 + 重力前馈<br/>可选轨迹加速度补偿"]
    Mode -->|"updateExternalVelocity()"| Ext["ActiveLoop::ExternalVelocity<br/>外部姿态环给速度请求"]
    Ext --> Gyro["限速 + 头部 IMU 陀螺速度反馈<br/>重建历史后当拍执行速度环"]
    Gyro --> Gravity["物理角重力前馈<br/>叠加外部加速度补偿"]
    Gravity --> Limit["总 effort 超限时冻结积分重算并限幅"]
    Inner --> Limit
    Zero --> Stage["stageEffort(effort, sampled.enable_generation)"]
    Limit --> Stage
    Stage --> DJI["DJI · 电流 A"]
    Stage --> DM["DM MIT · 力矩 N·m<br/>可选驱动端 mit_damping_kd"]
```

### 首拍和切换行为

| 场景 | 重建方式 | 首个可用周期 |
| --- | --- | --- |
| `VelocityMotor` 首次、等待恢复、reset 或 `enable_generation` 改变 | 用当前电机速度初始化测量滤波，斜坡参考置 0。只跟踪激活代次 | 零 effort，`output_valid=true` |
| 编码器位置路径首次、恢复或任一代次改变 | 当前连续位置作为局部原点，位置 PID 测量从 0 开始，内环读取实测速度 | 零 effort，下一拍正常串级 |
| 外置速度路径首次、恢复或任一代次改变 | 陀螺实测速度初始化滤波，限幅后的实测速度作为初始斜坡参考 | **当拍执行** `control_motor_velocity_step`，前馈或反馈均可产生非零输出 |
| 两条位置路径同代交接，旧历史和上次输出有效 | 新环取自己的实测速率。前馈计算成功时，将 `prev_effort − ff_out` 限制在新环积分范围内作为初值 | 当拍计算，减少切换跳变，无法保证两拍输出相等 |

`PositionMotor::reset()` 清两条环路历史、活动路径和局部绝对角展开，作废已计算输出。`VelocityMotor::reset()` 只清自己的计算历史并作废输出。两者均不会替用户停机，也不会重新定义启动原点。等待或出错后下一拍按历史无效处理。

### 重力和驱动阻尼

- 编码器路径默认用解析后的目标角作为重力参考。若 `encoder_gravity_zero_rad` 非零或 `encoder_gravity_direction` 非 +1，改用 `direction × (position − zero)`，方向仅允许 ±1。局部 PID 原点平移不改变此物理角。
- 外置路径直接使用 `input.position_reference_rad`。`input.velocity_request_rad_s` 与 `measured_velocity_rad_s` 必须按电机正方向给出。应用先检查 [IMU 的新鲜度与参考](../drivers/imu.md)，该接口只接收数值，没有时间戳可供它判断传感器是否断流。
- `mit_damping_kd > 0` 时，两条位置路径都经 `setMitFrom` 暂存 `kp=0`、`v_des=0`、`kd=mit_damping_kd`、`torque_ff_nm=effort`。零 effort 表示零前馈力矩，运动中的驱动端阻尼仍可能产生力矩。

## 三种位置参考与恢复决策

```mermaid
flowchart TD
    Ref{"PositionReference"} -->|"AbsoluteNearest"| A{"具备新鲜绝对角与速度？"}
    Ref -->|"DriverContinuous"| D["目标是驱动连续坐标"]
    Ref -->|"StartupRelative"| S["目标是相对首次原点的偏移"]
    A -->|"否"| W["等待相应反馈，作废旧输出"]
    A -->|"是"| Local["新代次用当前绝对角起算<br/>新时间戳才累加最短角差"]
    Local --> Nearest["目标 = 本地展开位置<br/>+ wrap(请求角 − 实测绝对角)"]
    D --> Valid{"position_reference_valid<br/>且连续位置与速度有效？"}
    S --> Valid
    Valid -->|"参考丢失"| Lost["ReferenceLost<br/>保留已有启动原点"]
    Lost --> Known{"已知当前可信连续坐标？"}
    Known -->|"否"| Wait["继续等待，不猜圈数"]
    Known -->|"是且反馈新鲜"| Reseed["Motor.reseedPosition(known_rad)<br/>推进 reference_generation"]
    Reseed --> Valid
    Valid -->|"仅反馈不可用"| W
    Valid -->|"DriverContinuous 可用"| Direct["目标 = 请求值"]
    Valid -->|"StartupRelative 可用"| Offset["首次编码器初始化记原点<br/>目标 = 原点 + 请求值"]
    Nearest --> Control["按本轴代次决定重建或继续闭环"]
    Direct --> Control
    Offset --> Control
```

| 模式 | 选择依据 | 读遥测时注意 |
| --- | --- | --- |
| `AbsoluteNearest` | 当前驱动中由 1:1 GM6020 提供固定零点单圈角。最短误差落在 `[-π,π)`，不依赖驱动连续参考 | `position_rad` 显示单圈实测角，`target_position_rad` 是本地展开目标。跨界时不要直接相减 |
| `DriverContinuous` | 目标带圈数，使用 `feedback.position_rad` 的坐标 | 请求与解析目标相同。DM 的 `native_unwrapped_position_rad` 不会自动替代这个坐标 |
| `StartupRelative`（默认） | 首次有效的编码器路径初始化时记录 `initial_position_rad`。单独调用外置路径不会捕获该原点 | `position_rad` 显示相对位移，解析目标包含启动原点。reset、重新使能和 reseed 都保留已有原点 |

例如绝对角实测 +179°、目标 −179° 时，最近误差为 +2°。若启动原点为 1.2 rad，相对请求 +0.3 rad 对应连续目标 1.5 rad。反馈中断后只有在旧坐标系下知道真实位置，才能继续使用这个目标。

编码器路径还维护一个独立的数值原点。实测位置偏离该原点超过 128 rad 时，同步平移 PID 上次测量并换原点，以缩小送入 float 内核的数值。这个操作不改变用户参考。

## C++20 接入示例

下面让两台 DJI 电机共用一条 CAN。`wheel` 用速度环，`joint` 用 GM6020 绝对角，允许在编码器串级和外置速度之间二选一。示例假定 `can1` 已启用且已确认 GM6020 电流模式。零点、限幅和增益用于说明字段，按机构标定填写。

```cpp
#include <control/velocity_motor.hpp>
#include <control/position_motor.hpp>
#include <drivers/motor/can_bus.hpp>
#include <zephyr/devicetree.h>
using namespace skywalker;

static motor::CanBus bus{DEVICE_DT_GET(DT_NODELABEL(can1))};
static motor::Motor wheel{motor::dji::m3508({.id = 1, .current_limit_a = 1.0f})};
static motor::Motor joint{motor::dji::gm6020({
    .id = 1, .current_limit_a = 1.0f,
    .encoder_zero_ticks = 0, .current_mode_confirmed = true,
})};

static control_motor_velocity_config speedLoop() {
    control_motor_velocity_config v{};
    v.regulator.feedback = {
        .kp = 0.1f, .ki = 0.02f,
        .integral_min = -0.2f, .integral_max = 0.2f,
        .output_min = -1.0f, .output_max = 1.0f,
        .dt_min_s = 0.0005f, .dt_max_s = 0.005f,
    };
    v.reference_slew = {.rising_rate_per_s = 10.0f, .falling_rate_per_s = 10.0f};
    v.requested_velocity_abs_max_rad_s = 5.0f;
    v.effort_abs_max = 1.0f;
    return v;
}

static control::VelocityMotor speed{wheel, {
    .loop = speedLoop(), .effort_unit = control::EffortUnit::Ampere,
}};
static control::PositionMotor position{joint, {
    .loop = {
        .position = {.kp = 2.0f, .output_min = -5.0f, .output_max = 5.0f,
                     .dt_min_s = 0.0005f, .dt_max_s = 0.005f},
        .velocity = speedLoop(),
        .velocity_feedforward_gain = 1.0f,
    },
    .effort_unit = control::EffortUnit::Ampere,
    .reference = control::PositionReference::AbsoluteNearest,
    .has_external_velocity = true,
    .external_velocity = speedLoop(),
}};

int prepare() {
    int rc = bus.attach(wheel, joint);
    if (rc == 0) rc = bus.start();
    if (rc == 0) rc = speed.configure();
    if (rc == 0) rc = position.configure();
    return rc;
}
```

### 标准速度与编码器位置

一次周期保留各轴及总线结果，单轴等待不会跳过另一个轴的更新。示例用同一个运行开关，应用也可分别决定。

```cpp
struct CycleResult {
    int wheel_error, joint_error;
    motor::CommitResult publication;
};

CycleResult tick(bool run, float v_rad_s, double p_rad, float dt_s) {
    int w = run ? wheel.enable() : wheel.disable();
    int j = run ? joint.enable() : joint.disable();
    if (run && w == 0) w = speed.update(v_rad_s, dt_s);
    if (run && j == 0) j = position.update(p_rad, dt_s);
    return {w, j, bus.commit()};
}
```

有轨迹时用 `position.update(p_rad, v_ref, a_ref, dt_s)` 替换位置调用。`velocity_feedforward_gain` 将轨迹速度加到外环输出，`acceleration_effort_gain` 将轨迹加速度换算为执行输出。示例仅开启前者。完整限幅顺序见[纯 C 串级内核](algorithms.md)。

### 外置头部 IMU 速度环

在上例同一个位置更新点，调用下方函数替换 `position.update(...)`，保留末尾那一次 `bus.commit()`。`request` 是应用姿态外环已经合成的最终速度请求。示例在外置反馈不可用时调用 `reset()` 作废该轴输出，下个周期重新取数。

```cpp
int updateHead(bool imu_usable, float request, float gyro, float physical_angle,
               float accel_ff, float outer_error, float dt_s) {
    if (!imu_usable) return position.reset();
    const control::PositionMotor::ExternalVelocityInput input{
        .velocity_request_rad_s = request,
        .measured_velocity_rad_s = gyro,
        .position_reference_rad = physical_angle,
        .acceleration_ff_rad_s2 = accel_ff,
        .outer_position_error_rad = outer_error,
        .outer_output_rad_s = request,
    };
    return position.updateExternalVelocity(input, dt_s);
}
```

外置速度请求会被限制到 `±requested_velocity_abs_max_rad_s`，独立 `VelocityMotor` 则拒绝超范围请求。`reference_velocity_rad_s` 在外置路径仅写入诊断，不会再叠加一次。`acceleration_ff_rad_s2` 乘 `external_acceleration_effort_gain`，默认增益为 0。需要重力补偿时还要配置 `external_velocity.regulator.feedforward` 的模型和参数。

## 遥测诊断

`telemetry()` 返回上次更新发布的一份副本。`motor` 是当时的采样快照，`reset()` 和直接启停不会发布新遥测。若需判断当前是否已停，另读 `motor().snapshot()`。

| 观察字段 | 如何判断 |
| --- | --- |
| `target_valid`、`target_sequence`、`dt_s` | 合法输入即推进序号，包括等待期。非法调用可保留前一合法目标，结合 `error` 判断 |
| `output_valid`、`effort_command`、`effort_unit` | 本拍暂存成功才有效，有效的零值可能是初始化首拍。总线发送另查 `bus.status().last_tx` |
| `target_rad_s` / `requested_position_rad`、`target_position_rad` | 分别是速度请求、原始位置请求、解析目标。外置路径成功时两个位置目标字段都记录当前解算位置 |
| `output.position` | 编码器外环 PID 结果。外置路径由调用者提供误差、输出和饱和标志 |
| `output.velocity_request_raw_rad_s`、`velocity_feedforward_rad_s`、`velocity_request_rad_s`、`velocity_request_limited` | 编码器路径的 raw 实际为**叠加速度前馈后、限幅前**的请求。外置路径的 raw 是输入请求，limited 还会合并上游标志 |
| 速度环 `filtered_velocity_rad_s`、`velocity_reference_rad_s`、`regulator.feedback.saturated` | 在速度控制器读 `output`，位置控制器读 `output.velocity`。区分滤波延迟、斜坡限速和 PID 饱和 |
| `motor.enable_generation`、`motor.reference_generation` | 解释激活变化、位置重建和历史清空。驱动并发约定见[公共电机模型](../drivers/motor.md) |

### 按 ControlIssue 排查

| `ControlIssue` | 返回值 / 排查方向 |
| --- | --- |
| `None` | 正常更新时返回 0，仍需看有效标志 |
| `NotActive`、`FeedbackStale`、`MissingFeedback`、`ReferenceLost` | 等待时返回 0，`output_valid=false`。依次查实际状态、反馈年龄、字段掩码和连续参考 |
| `InvalidMeasurement` | 电机反馈非有限时可进入等待，测量解析或重置失败时可返回负值 |
| `InvalidPeriod` | 非有限或负 dt 返回 `-EINVAL`。有限非负但超出适用 PID 窗口时等待，含 dt 为 0 |
| `NotConfigured`、`InvalidTarget` | 未配置为 `-EACCES`。检查数值、速度请求上限、外置路径开关和目标序号 |
| `OutputRejected` | 内核或暂存失败，读取 `error`，核对限幅、单位和写入身份 |

## 相关文档

[电机控制 API](../../api/motor-control.md) · [PID API](../../api/pid.md) · [DJI API](../../api/motor-dji.md) · [DM API](../../api/motor-dm.md) · [惯性云台样例](../../../samples/robotics/inertial_gimbal/README.md) · [电机恢复样例](../../../samples/motor/recovery/README.md)
