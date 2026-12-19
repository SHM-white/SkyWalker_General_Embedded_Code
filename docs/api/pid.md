# PID、前馈、斜坡与角度工具：接口与调用参考

> **定位**：无堆分配、无硬件 I/O 的纯 C 控制算法库，覆盖 PID、多模型前馈、斜坡限速、角度展开与串级速度/位置环算子。  
> **头文件 / 命名空间**：`include/control/{pid,feedforward,feedforward_pid,slew_rate_limiter,angle,motor_velocity,motor_position}.h` · C API（`extern "C"`）  
> **Kconfig / 线程边界**：`CONFIG_SKYWALKER_LIB_CONTROL`；无全局可变状态，无内部锁，调用方为每个控制环持有独立 `state` 并单线程串行推进。  
> **核心单位与约定**：角度 `rad`、角速度 `rad/s`、角加速度 `rad/s²`、采样周期 `dt_s` 为秒；PID `integral_min/max` 限制的是 **乘过 `ki` 后的 I 项输出**，D 项作用于测量变化率（无设定值微分冲击）。

**接入状态：已有代码。** 纯 C 控制算子已被 `VelocityMotor` / `PositionMotor`、`ImuHeater`、舵轮控制及台架样例复用；实际增益与限幅随车型机构标定。

## 职责与关联

`pid` 计算抗饱和反馈校正，`feedforward` 按参考运动估算偏置/摩擦/速度/加速度/重力前馈（含查表重力模型与静摩擦斜坡过渡），`feedforward_pid` 在统一总输出限幅下联合抗饱和，`slew_rate_limiter` 约束目标变化率，`angle` 处理 `±π` 跳变，`motor_velocity` / `motor_position` 将上述算子组合为单轴纯数学速度环与串级位置环。

输入 / 依赖：直接对接调用方数值与物理模型，不依赖 Zephyr 设备树或外设驱动。

消费者：[VelocityMotor / PositionMotor 硬件闭环](motor-control.md)、[IMU：独立采集、姿态与加热](imu.md)、[舵轮底盘与功率缩放](chassis.md)

## 接口契约

### 1. `control_pid_validate()` / `control_pid_reset()` / `control_pid_step()`

```c
int control_pid_validate(const control_pid_config *config);
int control_pid_reset(control_pid_state *state, float current_measurement);
int control_pid_step(control_pid_state *state,
                     const control_pid_config *config,
                     const control_pid_input *input,
                     control_pid_result *result);
```

执行一次带测量微分（可选一阶低通 `derivative_tau_s`）与条件积分抗饱和的 PID 计算。当输出饱和且误差继续推向饱和侧，或 `input->freeze_integrator == true` 时冻结积分。

| 参数 / 字段 | 含义与边界 |
| --- | --- |
| `config` | `kp` / `ki` / `kd`、`derivative_tau_s`、`integral_min/max`、`output_min/max`、`deadband`、`dt_min_s/max_s`（`dt_min_s > 0`） |
| `state` | 每环独立状态；`reset()` 清零积分与滤波导数并记录 `current_measurement` |
| `input` | `setpoint`、`measurement`（同单位）、真实间隔 `dt_s`、`freeze_integrator` |
| `result` | `error`、`effective_error`、`p` / `i` / `d`、`feedback_unsaturated`、`total_unsaturated`、`output`、`saturated` |

**返回 / 输出：** `0` 成功；失败时保持原 `state` 与 `result` 不变。

**线程 / 时序：** 纯计算，单实例单所有者串行调用。

**错误 / 边界：** `-EINVAL` 表示空指针、非有限值、负增益或上下限逆序；`-ERANGE` 表示 `dt_s` 超出 `[dt_min_s, dt_max_s]`、积分越界或运算溢出。

### 2. `control_feedforward_validate()` / `control_feedforward_calculate()`

```c
int control_feedforward_validate(const control_feedforward_config *config);
int control_feedforward_calculate(const control_feedforward_config *config,
                                  const control_feedforward_reference *reference,
                                  float *output);
```

计算偏置、静摩擦、速度、加速度及重力前馈总和。重力模型支持 `CONTROL_GRAVITY_NONE`、`CONTROL_GRAVITY_SIN`、`CONTROL_GRAVITY_COS` 与分段线性查表 `CONTROL_GRAVITY_TABLE`；静摩擦支持以 `static_friction_ramp_rad_s` 线性斜坡平滑过渡（为 `0` 时沿用 `velocity_epsilon` / `acceleration_epsilon` 方向阈值判定）。

| 参数 / 字段 | 含义与边界 |
| --- | --- |
| `config` | `k_bias` / `k_static` / `k_velocity` / `k_acceleration` / `k_gravity`、`velocity_epsilon` / `acceleration_epsilon`、`gravity_model`、`gravity_angle_offset_rad`、`gravity_table` / `gravity_table_count`（`control_gravity_point{angle_rad, torque}`）、`static_friction_ramp_rad_s` |
| `reference` | `position_ref_rad`、`velocity_ref`、`acceleration_ref` |
| `output` | 前馈输出（未限幅），物理单位须与配套 PID 输出一致 |

**返回 / 输出：** `0` 成功；失败不修改 `*output`。

**线程 / 时序：** 无状态纯函数，可任意线程调用。

**错误 / 边界：** `-EINVAL` 表示空指针、非有限值、负阈值、无效 `gravity_model` 或不合法查表；`-ERANGE` 表示浮点溢出。

### 3. `control_feedforward_pid_validate()` / `reset()` / `step()`

```c
int control_feedforward_pid_validate(const control_feedforward_pid_config *config);
int control_feedforward_pid_reset(control_feedforward_pid_state *state, float current_measurement);
int control_feedforward_pid_step(control_feedforward_pid_state *state,
                                 const control_feedforward_pid_config *config,
                                 const control_feedforward_pid_input *input,
                                 control_feedforward_pid_result *result);
```

先计算前馈，再在 PID 内部合成 `feedback + feedforward` 并做统一总输出限幅，抗积分饱和按总输出饱和状态判断，避免前馈与积分叠加导致额外超调。

| 参数 | 含义与边界 |
| --- | --- |
| `config` | `feedback`（`control_pid_config`）+ `feedforward`（`control_feedforward_config`） |
| `input` | `feedback`（`control_pid_input`）+ `reference`（`control_feedforward_reference`） |
| `result` | `feedback` 细节、`feedforward` 分量与最终限幅后 `output` |

**返回 / 输出：** `0` 成功；失败时原子保持原 `state` 与 `result`。

**线程 / 时序：** 单所有者纯计算。

**错误 / 边界：** 透传 PID 与前馈的 `-EINVAL` / `-ERANGE`。

### 4. `control_slew_rate_validate()` / `reset()` / `step()`

```c
int control_slew_rate_validate(const control_slew_rate_config *config);
int control_slew_rate_reset(control_slew_rate_state *state, float current_value);
int control_slew_rate_step(control_slew_rate_state *state,
                           const control_slew_rate_config *config,
                           float requested_value,
                           float dt_s,
                           float *limited_value,
                           float *limited_rate);
```

限制目标值的单步变化率，并输出限幅后的目标值及实际变化率（每秒）。上升/下降按**数值增减方向**判定（例如 `-2 → -5` 为数值下降，使用 `falling_rate_per_s`）。

| 参数 | 含义与边界 |
| --- | --- |
| `config` | 非负的 `rising_rate_per_s` 与 `falling_rate_per_s`（为 `0` 表示该方向不允许变化） |
| `state` | 独立斜坡状态；首次 `step()` 前必须 `reset()` |
| `requested_value` / `dt_s` | 请求目标与正周期秒 |
| `limited_value` / `limited_rate` | 输出限幅值与实际斜率 |

**返回 / 输出：** `0` 成功；失败不写状态与输出。

**线程 / 时序：** 每个目标轴持有独立 `state`。

**错误 / 边界：** 未 `reset()` 返回 `-EACCES`；空指针/非有限/负斜率 `-EINVAL`；`dt_s ≤ 0` 或溢出 `-ERANGE`。

### 5. `control_angle_unwrap_*()` / `control_shortest_angle_error()` / `control_angle_nearest_continuous_target()`

```c
int control_angle_unwrap_reset(control_angle_unwrapper *state, float wrapped_rad);
int control_angle_unwrap_step(control_angle_unwrapper *state, float wrapped_rad, float *continuous_rad);
int control_shortest_angle_error(float target_rad, float measurement_rad, float *error_rad);
int control_angle_nearest_continuous_target(float requested_absolute_rad,
                                            float measured_absolute_rad,
                                            float measured_continuous_rad,
                                            float *continuous_target_rad);
```

- `unwrap_reset/step` 将单圈角度按 `[-π, π)` 最短增量展开为连续角，要求相邻两样本间真实位移 `< π`。
- `shortest_angle_error` 返回规范化到 `[-π, π)` 的最短角差（`+π` 映射为 `-π`）。
- `nearest_continuous_target` 将绝对单圈目标映射到距离当前连续角最近的等效多圈目标。

**返回 / 输出：** `0` 成功；失败不改输出。

**线程 / 时序：** `unwrapper` 单所有者有序消费；其余两函数无状态纯调用。

**错误 / 边界：** 未初始化 `-EACCES`；空指针/非有限 `-EINVAL`；溢出 `-ERANGE`。展开器无法恢复丢帧期间超过半圈的未知圈数。

### 6. `control_motor_velocity_*()` 与 `control_motor_velocity_step_scaled()`

```c
int control_motor_velocity_validate(const control_motor_velocity_config *config);
int control_motor_velocity_reset(control_motor_velocity_state *state,
                                 float measured_velocity_rad_s,
                                 float initial_reference_rad_s);
int control_motor_velocity_step(control_motor_velocity_state *state,
                                const control_motor_velocity_config *config,
                                const control_motor_velocity_input *input,
                                control_motor_velocity_output *output);
int control_motor_velocity_step_scaled(control_motor_velocity_state *state,
                                       const control_motor_velocity_config *config,
                                       const control_motor_velocity_input *input,
                                       float reference_scale,
                                       control_motor_velocity_output *output);
```

纯数学速度环：依次串联测量一阶低通（`measurement_filter_tau_s`）、目标斜坡（`reference_slew`）、软死区（`soft_deadband_rad_s`）、前馈 PID（`regulator`）与执行量限幅（`effort_abs_max`）。

`control_motor_velocity_step_scaled()` 专用于舵轮余弦补偿（`cos³` 缩速）：先对名义速度做斜坡，再将 PID 参考乘以 `reference_scale`；`reference_scale == 0` 表示零速闭环保持，而非电机失能。

| 参数 | 含义与边界 |
| --- | --- |
| `config` | `regulator`、`reference_slew`、`measurement_filter_tau_s`、`soft_deadband_rad_s`、`requested_velocity_abs_max_rad_s`、`effort_abs_max` |
| `input` | `requested_velocity_rad_s`、`measured_velocity_rad_s`、`position_reference_rad`、`dt_s`、`freeze_integrator` |
| `output` | `velocity_reference_rad_s`、`acceleration_reference_rad_s2`、`filtered_velocity_rad_s`、`velocity_error_rad_s`、`regulator`、`effort_command` |

**返回 / 输出：** `0` 成功；失败时原子保持原 `state` 与 `output`。

**线程 / 时序：** 单所有者纯计算；不涉及电机在线或 CAN I/O。

**错误 / 边界：** 未 `reset()` 返回 `-EACCES`；配置/参数非法 `-EINVAL`；目标或 `dt_s` 越界 `-ERANGE`。

### 7. `control_motor_position_*()`

```c
int control_motor_position_validate(const control_motor_position_config *config);
int control_motor_position_reset(control_motor_position_state *state,
                                 const control_motor_position_config *config,
                                 float measured_position_rad,
                                 float measured_velocity_rad_s);
int control_motor_position_step(control_motor_position_state *state,
                                const control_motor_position_config *config,
                                const control_motor_position_input *input,
                                control_motor_position_output *output);
```

串级位置环：外环位置 PID 输出速度请求，叠加可选轨迹参考速度前馈后经统一限幅送入内环速度控制，并可选叠加轨迹加速度 effort 前馈。位置外环内部冻结 I 项，不随位置误差持续累积位置积分。

| 参数 / 字段 | 含义与边界 |
| --- | --- |
| `config` | `position`（外环 PID，其输出上下限不得超过内环 `requested_velocity_abs_max_rad_s`）、`velocity`（内环配置）、`velocity_feedforward_gain`、`acceleration_effort_gain`（零值与旧路径逐位一致） |
| `input` | `continuous_target_rad`、`continuous_position_rad`、`measured_velocity_rad_s`、`dt_s`；可选 `has_position_reference` / `position_reference_rad`、`has_reference_velocity` / `reference_velocity_rad_s`、`has_reference_acceleration` / `reference_acceleration_rad_s2` |
| `output` | `position` / `velocity` 结果、`effort_command`、`velocity_request_raw_rad_s`、`velocity_feedforward_rad_s`、`velocity_request_rad_s`、`velocity_request_limited` |

**返回 / 输出：** `0` 成功；失败不修改外环、内环或 `output`。

**线程 / 时序：** 单所有者纯计算；硬件集成优先使用 [PositionMotor](motor-control.md)。

**错误 / 边界：** 透传 PID/速度环错误；外环输出上限超过内环速度上限时 `validate()` 返回 `-ERANGE`。

## 调用示例

### 前馈 + PID 单周期计算

```c
#include <control/feedforward_pid.h>

int calculateEffort(float measured_rad_s, float dt_s, float *ampere) {
    static control_feedforward_pid_state state = {0};
    static const control_feedforward_pid_config cfg = {
        .feedback = {.kp = 0.02f,
                     .ki = 0.05f,
                     .kd = 0.0f,
                     .derivative_tau_s = 0.0f,
                     .integral_min = -0.1f,
                     .integral_max = 0.1f,
                     .output_min = -0.8f,
                     .output_max = 0.8f,
                     .deadband = 0.0f,
                     .dt_min_s = 0.001f,
                     .dt_max_s = 0.020f},
        .feedforward = {.k_bias = 0.0f,
                        .k_static = 0.005f,
                        .k_velocity = 0.0f,
                        .k_acceleration = 0.0f,
                        .k_gravity = 0.0f,
                        .velocity_epsilon = 0.0f,
                        .acceleration_epsilon = 0.0f,
                        .gravity_model = CONTROL_GRAVITY_NONE,
                        .gravity_angle_offset_rad = 0.0f,
                        .gravity_table = NULL,
                        .gravity_table_count = 0,
                        .static_friction_ramp_rad_s = 0.0f},
    };
    if (!state.feedback.initialized) {
        const int r = control_feedforward_pid_reset(&state, measured_rad_s);
        if (r < 0)
            return r;
    }
    const control_feedforward_pid_input in = {
        .feedback = {.setpoint = 2.0f, .measurement = measured_rad_s, .dt_s = dt_s, .freeze_integrator = false},
        .reference = {.position_ref_rad = 0.0f, .velocity_ref = 2.0f, .acceleration_ref = 0.0f},
    };
    control_feedforward_pid_result out = {0};
    const int r = control_feedforward_pid_step(&state, &cfg, &in, &out);
    if (r == 0)
        *ampere = out.output;
    return r;
}
```

返回负值时调用方必须放弃旧 `*ampere` 并按安全策略置零或失效输出。

## 调用顺序

1. 为每个独立控制轴配置物理单位一致的增益、限幅与 `[dt_min_s, dt_max_s]`，并调用 `*_validate()` 核验。
2. 启动、恢复或模式切换时调用 `*_reset()` 清除旧积分与导数历史。
3. 每控制周期传入真实 `dt_s` 调用 `*_step()`，仅在返回 `0` 时使用输出。

## 配置与使用边界

| 配置项 | 作用与前提 |
| --- | --- |
| `CONFIG_SKYWALKER_LIB_CONTROL` | 编译纯 C 控制库，无硬件设备依赖 |
| `integral_min/max` | 按 I 项最终输出单位限幅，而非原始误差积分和 |
| `dt_min_s / dt_max_s` | 严格校验真实间隔，越界返回 `-ERANGE`，不静默截断 |
| `gravity_table` | `CONTROL_GRAVITY_TABLE` 要求表按 `angle_rad` 严格递增且点数 ≥ 2 |

- 微分项作用于测量值变化率，目标阶跃不会直接引起微分踢。
- 位置外环 I 项冻结，调整外环 `ki` 不会产生位置积分累积。
- 纯算法返回 `0` 仅代表数值计算合法，不代表传感器新鲜或电机允许输出。

## 正文与源码

- [控制算法设计说明](../modules/control/algorithms.md)
- [pid.h](../../include/control/pid.h) · [feedforward.h](../../include/control/feedforward.h) · [feedforward_pid.h](../../include/control/feedforward_pid.h) · [slew_rate_limiter.h](../../include/control/slew_rate_limiter.h) · [angle.h](../../include/control/angle.h) · [motor_velocity.h](../../include/control/motor_velocity.h) · [motor_position.h](../../include/control/motor_position.h)
- [pid.c](../../lib/control/pid.c) · [feedforward.c](../../lib/control/feedforward.c) · [motor_velocity.c](../../lib/control/motor_velocity.c) · [motor_position.c](../../lib/control/motor_position.c)
- [纯算法样例](../../samples/control/src/main.c)

[全部接口参考](README.md) · [文档同步清单](../maintenance.md)
