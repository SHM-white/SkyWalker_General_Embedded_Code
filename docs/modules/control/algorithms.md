# 纯 C 控制算法库

纯 C 控制库从测量和参考计算 PID、前馈及位置与速度串级输出。应用负责设备 I/O、保存状态和串行调用。

算法没有后台线程。输入须为有限值，PID 要求 `dt_min_s ≤ dt_s ≤ dt_max_s`。步进失败时保留原状态与输出，调用者应先检查返回值。

| 物理量 | 单位 |
| --- | --- |
| `dt_s` | s |
| 输出轴位置、速度、加速度 | rad、rad/s、rad/s² |
| 电机执行输出及对应前馈 | A 或 N·m |

**源码**　[C 接口](../../../include/control/) · [算法实现](../../../lib/control/) · [位置串级](../../../lib/control/motor_position.c) · [速度调节](../../../lib/control/motor_velocity.c) · [PID 内核](../../../lib/control/pid.c)

## 从位置请求到执行输出

启用 `CONFIG_SKYWALKER_LIB_CONTROL=y`。图中从左到右为信号依赖，测量滤波与参考斜坡各自保留历史。仅使用速度环时，直接向速度内核提供合法的速度请求。

```mermaid
flowchart LR
    subgraph Pos["control_motor_position · 外环"]
        T["连续目标与实测位置"] --> P["Position PID<br/>冻结积分"]
        P --> Add["相加后限速<br/>±requested_velocity_abs_max_rad_s"]
        V["轨迹参考速度 × velocity_feedforward_gain"] --> Add
    end
    subgraph Vel["control_motor_velocity · 内环"]
        Add --> Slew["SlewRateLimiter<br/>限制每步变化量"]
        Slew --> Ref["参考速度与实际斜率<br/>可选 reference_scale"]
        Meas["实测速度"] --> LPF["速度测量低通滤波"]
        LPF --> Soft["速度误差软死区"]
        Ref --> Soft
        subgraph Reg["control_feedforward_pid"]
            Soft --> PID["Velocity PID<br/>测量微分、条件积分"]
            Ref --> FF["Bias + StaticFriction<br/>+ Vel + Acc + Gravity"]
            Angle["物理参考角"] --> FF
            PID --> Sum["合成输出与抗积分饱和<br/>output_min / output_max"]
            FF --> Sum
        end
        Sum --> Limit["速度环 effort_abs_max 限幅"]
    end
    Limit --> Final["叠加轨迹加速度前馈<br/>最终限幅"]
    Acc["轨迹加速度 × acceleration_effort_gain"] --> Final
    Final -.->|"超限则回到步前状态，冻结积分重算一次"| PID
```

## 接口选择与初始化

| 头文件 | 入口 / 状态 | 调用要点 |
| --- | --- | --- |
| [pid.h](../../../include/control/pid.h) | `control_pid_validate`、`control_pid_reset`、`control_pid_step` | 可从全零状态首步初始化，显式 reset 以当前测量建立微分基准 |
| [feedforward.h](../../../include/control/feedforward.h) | `control_feedforward_calculate` | 无状态，按位置、速度和加速度参考计算前馈 |
| [feedforward_pid.h](../../../include/control/feedforward_pid.h) | `control_feedforward_pid_step` | 先算前馈，与 PID 共同参与饱和判定 |
| [slew_rate_limiter.h](../../../include/control/slew_rate_limiter.h) | `control_slew_rate_reset`、`control_slew_rate_step` | 必须先 reset。升降速率均非负，步长严格为正，同时返回限速值与实际斜率 |
| [angle.h](../../../include/control/angle.h) | `control_angle_unwrap_reset`、`control_angle_unwrap_step` | 先用首角 reset，再累加相邻最短角差 |
| [motor_velocity.h](../../../include/control/motor_velocity.h) | `control_motor_velocity_reset`、`control_motor_velocity_step`、`control_motor_velocity_step_scaled` | 用实测速度和初始参考重置，速度请求超过配置上限返回 `-ERANGE` |
| [motor_position.h](../../../include/control/motor_position.h) | `control_motor_position_reset`、`control_motor_position_step` | 用连续位置和实测速度重置两环，内环初始参考为 0，步长取两个 PID 允许区间的交集 |

配置、输入、状态、结果使用各自的结构体。若步进失败，避免将遗留的上周期结果当作本次输出。

| 常见错误 | 优先检查 |
| --- | --- |
| `-EINVAL` | 空指针、非有限输入、非法配置 |
| `-ERANGE` | 数值溢出、速度请求或时间步长越界 |
| `-EACCES` | 要求先 reset 的状态尚未初始化 |

## PID、前馈与限幅

| 项目 | 计算语义 |
| --- | --- |
| P | `e = setpoint − measurement`。绝对误差 ≤ `deadband` 时有效误差为 0，超过时保留全部误差 |
| I | `I_candidate = clamp(I + ki × e_eff × dt, integral_min, integral_max)`。限幅作用于积分输出。`freeze_integrator` 为真或候选总输出超限且误差继续推向饱和时，保留原 I |
| D | `−kd × filtered_measurement_rate`。一阶滤波系数 `dt / (derivative_tau_s + dt)`，时间常数为 0 时直接使用测量变化率 |
| 合成 | `feedback_unsaturated = P + I + D`，`total_unsaturated = feedback_unsaturated + FF`。按 `[output_min, output_max]` 限幅并报告 `saturated` |

[前馈实现](../../../lib/control/feedforward.c)计算 `FF = k_bias + k_static × direction + k_velocity × v + k_acceleration × a + gravity`。所有项最终必须与 PID 输出同单位。

- **静摩擦**。`static_friction_ramp_rad_s > 0` 时用 `clamp(v / ramp, −1, 1)`。否则先按速度阈值取符号，再试加速度阈值，均未超过时为 0。
- **重力**。`CONTROL_GRAVITY_NONE` 为零。`CONTROL_GRAVITY_SIN` / `CONTROL_GRAVITY_COS` 计算 `k_gravity × sin/cos(position_ref_rad − gravity_angle_offset_rad)`。`CONTROL_GRAVITY_TABLE` 按原参考角查表，角度须严格递增，区间内线性插值，区间外取端点，不再乘增益或减偏移。
- **斜坡与测量**。按请求与旧参考之差选择上升或下降速率，`Δ = clamp(request − old, −rate × dt, rate × dt)`。`control_motor_velocity_step_scaled` 在斜坡之后将速度及 `Δ/dt` 同乘 `[0,1]` 内的比例。速度测量低通使用 `dt / (measurement_filter_tau_s + dt)`。
- **软死区**。速度误差经 `sign(e) × max(abs(e) − soft_deadband_rad_s, 0)` 处理，送入 PID 的等效测量为参考速度减去处理后的误差。PID 自身仍有独立死区。

### 串级的两处前馈

| 外部轨迹量 | 生效条件 | 叠加位置 |
| --- | --- | --- |
| `reference_velocity_rad_s` | `has_reference_velocity` | 乘 `velocity_feedforward_gain` 加到外环输出，再限制到内环允许的请求范围 |
| `reference_acceleration_rad_s2` | `has_reference_acceleration` | 乘 `acceleration_effort_gain` 加到内环输出，超限则从本步开始前的速度环状态冻结积分重算一次，再限幅 |

两个增益均须非负，设为零即关闭。内环自身的 `k_acceleration` 使用斜坡产生的加速度。两处都启用时要检查是否重复补偿。外环 PID 始终冻结积分，配置的输出范围须落在允许的速度请求范围内。

## 最小 C 调用

下面用一次初始化和一次步进演示 PID。实际循环中保持 `state`，每拍替换目标、测量与实际时间差。参数仅用于演示接口。

```c
#include <control/pid.h>

int first_step(control_pid_state *state, float measured, control_pid_result *out) {
    const control_pid_config cfg = {
        .kp = 0.4f, .ki = 0.1f, .kd = 0.0f,
        .integral_min = -0.2f, .integral_max = 0.2f,
        .output_min = -1.0f, .output_max = 1.0f,
        .dt_min_s = 0.0005f, .dt_max_s = 0.005f,
    };
    const control_pid_input in = {
        .setpoint = 1.0f, .measurement = measured, .dt_s = 0.001f,
    };
    int rc = control_pid_validate(&cfg);
    if (rc < 0) return rc;
    rc = control_pid_reset(state, measured);
    if (rc < 0) return rc;
    return control_pid_step(state, &cfg, &in, out);
}
```

## 常见误判

| 现象 | 检查 |
| --- | --- |
| 参考速度停在初值 | [斜坡](../../../lib/control/slew_rate_limiter.c)速率为 0 会冻结对应方向。`reference_scale=0` 时斜坡状态仍推进，速度环按零参考计算 |
| 跨 ±π 目标绕远 | [角度工具](../../../lib/control/angle.c)将最短差折到 `[-π,π)`，精确 +π 映射到 −π。最近连续目标为当前连续角加最短差，调用 `control_angle_nearest_continuous_target` 后再进入串级 |
| 重置后立刻报范围错误 | 核对秒与毫秒，检查积分上下限能否容纳 reset 后的 0，检查内外环的步长交集 |
| 重力补偿随局部坐标漂移 | 位置 PID 换原点时单独提供 `has_position_reference=true` 和物理角，否则使用 `continuous_target_rad` |

## 相关文档

[PID API](../../api/pid.md) · [纯 C 样例](../../../samples/control/src/main.c) · [C++ 电机控制器](motor-control.md)
