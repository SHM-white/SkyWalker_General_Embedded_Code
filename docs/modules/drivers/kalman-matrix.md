# 姿态 EKF、线性 Kalman 与矩阵库

BMI088 的四元数姿态与陀螺零偏由 `QuaternionEkf` 估计。自定义线性状态空间模型可使用 `KalmanFilter`。

每实例由一个线程串行更新。EKF 输入时间 µs、加速度 m/s²、角速度 rad/s。线性模型的步长和单位由调用者定义。

EKF 的输出质量与函数返回值分开判断。线性滤波器借用七块独立缓冲，容量按 float 元素计。

**源码**　[attitude_ekf.hpp](../../../include/control/attitude_ekf.hpp) · [EKF 实现](../../../lib/control/attitude_ekf.cpp) · [kalman_filter.h](../../../include/control/kalman_filter.h) · [线性实现](../../../lib/control/kalman_filter.c) · [matrix.h](../../../include/lib/matrix/matrix.h)

## 选择滤波器

| 选择 | `QuaternionEkf` | `KalmanFilter` |
| --- | --- | --- |
| 任务 | 本仓库 BMI088 专用姿态路径，估计 `q_WS` 与陀螺零偏 | 通用线性预测与观测校正，输出 `X` |
| 内存 | 实例内固定数组，4×4 协方差，固定尺寸临时量 | 调用方提供 7 块持久矩阵，临时栈随维度增长 |
| [Kconfig](../../../lib/Kconfig) | `CONFIG_SKYWALKER_ATTITUDE_EKF`，无 Matrix / CMSIS-DSP 依赖 | `CONFIG_SKYWALKER_LIB_KALMAN_FILTER` 选择 `CONFIG_SKYWALKER_LIB_CONTROL` 和 `CONFIG_SKYWALKER_LIB_MATRIX`，依赖 CMSIS-DSP |
| 更新接口 | `init()` → `update(Input)` → `quality()`、`attitude()` | `KalmanFilter_Init` → 配置模型 → `KalmanFilter_Predict` → `KalmanFilter_Correct` |

## QuaternionEkf 的预测、门控与恢复

```mermaid
flowchart TD
    Boot["init() / reset()<br/>P = 0.01 I，generation 递增"] --> Init["Initializing<br/>累积连续静止样本"]
    Init -->|"运动时重新累计"| Init
    Init -->|"默认 100 个"| Seed["均值估计零偏和 roll / pitch<br/>局部 yaw = 0，Tracking"]
    Seed --> Time{"下一有效输入的 dt"}
    Time -->|"小于 0.2 ms"| Skip["返回 -EAGAIN，保留原时间基准"]
    Skip --> Time
    Time -->|"大于 20 ms"| Reset["reset() 后返回 -EAGAIN"]
    Reset --> Init
    Time -->|"范围内"| Pred["扣除零偏后预测 q 与 P<br/>归一化 q，低通加速度"]
    Pred --> Gate{"原始模长接近重力<br/>且滤波模长大于 0.1？"}
    Gate -->|"否"| Degrade["Degraded · 只保留预测<br/>AccelMagnitude / FilteredNorm / Innovation"]
    Gate -->|"是"| NIS{"计算残差与新息协方差 S<br/>NIS ≤ 16.27？"}
    NIS -->|"有限但超限"| Degrade
    NIS -->|"通过"| Correct["计算增益并可选屏蔽 yaw 校正<br/>修正四元数并归一化"]
    Correct --> Joseph["Joseph 形式更新 P<br/>Tracking / Accepted"]
    Joseph --> Valid{"协方差有限且对角非负？"}
    Degrade --> Valid
    Valid -->|"是，返回 0"| Time
    Valid -->|"否"| Fail["数值错误，reset() 后返回 -ERANGE"]
    NIS -->|"求逆失败或 NIS 非有限"| Fail
    Pred -->|"归一化失败"| Fail
    Fail --> Init
```

图中使用 `Config` 默认阈值。`update()` 返回值与估计质量应分别读取。

| 返回值 | 处理依据 |
| --- | --- |
| `0` | 检查 `quality()`。`Tracking` 与仅保留预测的 `Degraded` 都可能成功返回 |
| `-EAGAIN` | 静止样本不足、间隔过短或过长。间隔过长会重置，可通过 `generation()` 区分 |
| `-EACCES` / `-EINVAL` | 尚未初始化 / 输入分量非有限 |
| `-ESTALE` | 时间戳未严格递增 |
| `-ERANGE` | 数值错误，检查诊断和估计器代次 |

### 默认参数与更新公式

| 步骤 | 默认参数与算法 |
| --- | --- |
| 静止检测 | 重力模长误差 ≤ 1.0 m/s²，重力基准 9.80665 m/s²，角速度模长 < 0.15 rad/s |
| 零偏与预测 | 初始化后静止时默认更新零偏（`adapt_gyro_bias=true`），时间常数 20 s。`P⁻ = fading_factor × FPFᵀ + process_noise × dt × I`，默认因子 1、过程噪声 0.002 |
| 重力校正 | 加速度低通时间常数 0.02 s，`R = 0.01 I`。用 `NIS = rᵀ S⁻¹ r` 检查归一化重力残差。默认 `shield_yaw_correction=true`，重力无法观测绝对航向 |
| Joseph 更新 | 令 `A = I − KH`，则 `P = A P⁻ Aᵀ + K R Kᵀ`。拒绝观测时使用预测协方差 |

所有者可读 `diagnostics().correction`、`gravity_error_m_s2`、`innovation_nis`。其他线程读 [IMU 快照](imu.md)的 `diagnostics.estimator`，对比 `last_tracking_us` 和当前时间。BMI088 检测到更新期间代次改变时会推进姿态 `epoch`。

## 线性 Kalman 的七块缓冲

令 n 为状态维度，m 为观测维度，二者均大于零。`KalmanBuffers` 的每项提供 `{data, capacity}`。数组互不重叠，存活时间覆盖实例使用期。描述符可在初始化后释放。

| 字段 | 维度 | 最少 float 数 | 初始化值 |
| --- | --- | ---: | --- |
| `F` | n×n | n² | I |
| `H` | m×n | mn | 前 min(m,n) 个对角元素为 1，其余为 0 |
| `R` | m×m | m² | I |
| `X` | n×1 | n | 0 |
| `P` | n×n | n² | 1000 I |
| `Q` | n×n | n² | 0.001 I |
| `K` | n×m | nm | 0，由校正步骤计算 |

`KalmanFilter_Init` 对空指针或零维返回 `-EINVAL`，容量不足返回 `-ENOSPC`，索引或字节数溢出返回 `-EOVERFLOW`。失败时不改缓冲。重复初始化会覆盖模型与状态，成功后再设置应用的 F、H、Q、R、X、P。

### 一维常量观测示例

```c
#include <stdbool.h>
#include <errno.h>
#include <math.h>
#include <control/kalman_filter.h>

int smooth(float observation, float *estimate) {
    static KalmanFilter kf;
    static float f, h, r, x, p, q, gain;
    static bool ready;
    if (!estimate || !isfinite(observation)) return -EINVAL;
    if (!ready) {
        const KalmanBuffers b = {
            .F = {&f, 1}, .H = {&h, 1}, .R = {&r, 1}, .X = {&x, 1},
            .P = {&p, 1}, .Q = {&q, 1}, .K = {&gain, 1},
        };
        int rc = KalmanFilter_Init(&kf, 1, 1, &b);
        if (rc < 0) return rc;
        ready = true;
    }
    Matrix z;
    Matrix_Init(&z, 1, 1, &observation);
    KalmanFilter_Predict(&kf);
    KalmanFilter_Correct(&kf, &z);
    if (!isfinite(x)) return -ERANGE;
    *estimate = x;
    return 0;
}
```

示例沿用默认噪声，由单线程重复调用。预测计算 `X = FX`、`P = FPFᵀ + Q`。校正使用 m×1 观测 z，增益 `K = PHᵀ(HPHᵀ + R)⁻¹`，更新 `X = X + K(z − HX)`、`P = (I − KH)P`。两步均返回 `void`，不会传出 CMSIS-DSP 求逆等错误。调用前确保维度匹配、新息协方差可逆，并为临时数组预留线程栈。

## Matrix 与可选 Flash

- `CONFIG_SKYWALKER_LIB_MATRIX` 选择 `CONFIG_CMSIS_DSP` 和 `CONFIG_CMSIS_DSP_MATRIX`。`Matrix` 映射到 `arm_matrix_instance_f32`，`Matrix_Init` 仅绑定行主序缓冲。`Matrix_SetDiag` 会先清零整矩阵。
- 直接使用 `Matrix_Multiply`、`Matrix_Transpose`、`Matrix_Inverse` 等运算时检查 `arm_status`，为结果提供独立空间。
- 需要持久化时再开 `CONFIG_SKYWALKER_LIB_MATRIX_STORAGE`。它选择 `CONFIG_FILE_SYSTEM`、`CONFIG_ZMS`、`CONFIG_FLASH_PAGE_LAYOUT`、`CONFIG_FLASH_MAP`。[存储实现](../../../lib/matrix/matrix.c)要求可用 Flash 和 `storage_partition`，按页划分至少两个扇区。
- 用 `matrix_storage_get_size` 查询行列，初始化目标缓冲后再 `matrix_storage_read`。`matrix_storage_save` 和读取路径在栈上暂存整条记录，长度使用 16 位计数，调用前确保 `4 + rows × cols × sizeof(float) ≤ 65535`，并核对可用栈空间和存储容量。避免在控制周期中执行 Flash 操作。

## 相关文档

[Kalman API](../../api/kalman.md) · [IMU API](../../api/imu.md)
