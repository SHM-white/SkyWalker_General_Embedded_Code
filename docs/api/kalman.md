# 姿态 EKF 与通用 Kalman / Matrix：接口与调用参考

> **定位**：分离提供两条独立算法路线——无堆分配的四元数姿态 EKF（供 BMI088 姿态估计）与基于 CMSIS-DSP 的通用线性 Kalman 滤波器及矩阵工具。  
> **头文件 / 命名空间**：`include/control/attitude_ekf.hpp`（`skywalker::control`）· `include/control/kalman_filter.h` / `include/lib/matrix/matrix.h`（C API）  
> **Kconfig / 线程边界**：`CONFIG_SKYWALKER_ATTITUDE_EKF` 与 `CONFIG_SKYWALKER_LIB_KALMAN_FILTER` / `CONFIG_SKYWALKER_LIB_MATRIX` 独立启用；无内部锁，每实例由单一所有者线程串行调用。  
> **核心单位与约定**：加速度 `m/s²`、角速度 `rad/s`、时间戳 `core::TimeUs`（μs，严格递增）；`QuaternionEkf::attitude()` 为传感器→局部重力对齐世界的四元数 `q_WS`（偏航不可观测）。

**接入状态：已有代码。** `QuaternionEkf` 已接入板载 BMI088 采集链与正式双板应用（云台载体 BMI088 采用 `initialization_samples = 800, adapt_gyro_bias = false, fading_factor = 1.0002f`，底盘 BMI088 采用 `fading_factor = 1.0002f`）；通用 `KalmanFilter` 与 `Matrix` 为可选数学工具，不参与 BMI088 姿态链。

## 职责与关联

`QuaternionEkf` 为每个实例独立维护四元数、`4×4` 协方差、陀螺零偏、静止初始化与自适应/航向屏蔽策略；`KalmanFilter` 封装线性预测与校正，由调用者静态提供 7 块矩阵缓冲并显式 `KalmanFilter_Init()`；`Matrix` 是 CMSIS-DSP `arm_matrix_instance_f32` 的轻量别名及可选 Flash 存储接口。两条路线互不依赖。

输入 / 依赖：直接对接传感器测量或调用方状态空间模型。

消费者：[IMU：独立采集、姿态与加热](imu.md)

## 接口契约

### 1. `QuaternionEkf` 构造与 `init()`

```cpp
explicit QuaternionEkf::QuaternionEkf(const QuaternionEkf::Config &c);
int QuaternionEkf::init();
```

构造保存配置；`init()` 校验全部正数/范围并清零协方差、零偏与初始化计数，不执行动态内存分配。

| `QuaternionEkf::Config` 字段 | 默认值与含义 |
| --- | --- |
| `dt_min_s` / `dt_max_s` | `0.0002f` / `0.02f`（s），允许的有效采样周期范围 |
| `gravity_m_s2` / `accel_gate_m_s2` | `9.80665f` / `1.0f`（m/s²），重力幅值与加速度门限 |
| `process_noise` / `measurement_noise` | `0.002f` / `0.01f`，过程与观测噪声强度 |
| `innovation_gate` / `accel_tau_s` | `16.27f` / `0.02f`（s），卡方创新门限与加速度低通时间常数 |
| `stationary_gyro_rad_s` / `bias_tau_s` | `0.15f`（rad/s）/ `20.0f`（s），静止判定阈值与零偏自适应时间常数 |
| `initialization_samples` | `100`（须 `≥ 2`），初始静止采样次数 |
| `adapt_gyro_bias` | `true`；为 `false` 时仅执行开机静止零偏标定，禁止运动中把慢速真实转向学成零偏（运动载体建议关闭） |
| `shield_yaw_correction` | `true`；将加速度计卡尔曼增益投影到与纯世界偏航正交的子空间，避免动态加速度污染航向分量 |
| `fading_factor` | `1.0f`（须 `≥ 1.0f`）；`> 1.0f` 时启用协方差渐消因子防止长期协方差过度收敛 |

**返回 / 输出：** `0` 初始化成功。

**线程 / 时序：** 单一所有者线程调用；若将指针交给 `Bmi088Imu`，由 `Bmi088Imu::init()` 内部负责初始化，调用方不可提前自行 `init()`。

**错误 / 边界：** 非有限/非正参数、逆序 `dt` 范围、`fading_factor < 1.0f` 或 `initialization_samples < 2` 返回 `-EINVAL`；重复 `init()` 返回 `-EALREADY`。

### 2. `update()`

```cpp
int QuaternionEkf::update(const QuaternionEkf::Input &input);
```

输入同传感器坐标系的加速度与角速度样本。完成静止初始化后以陀螺仪积分预测、以重力方向观测校正倾角；当加速度幅值超门限或创新超限时保留陀螺预测并将质量标记为 `Quality::Degraded`。

| `Input` 字段 | 含义与边界 |
| --- | --- |
| `accel_m_s2` | 传感器系三轴加速度（m/s²），须全部有限 |
| `gyro_rad_s` | 传感器系三轴角速度（rad/s），须全部有限 |
| `time_us` | `core::TimeUs` 单调时间（μs），必须严格递增 |

**返回 / 输出：** `0` 产生有效姿态输出；`-EAGAIN` 处于静止初始化中、间隔 `< dt_min_s` 或超 `dt_max_s` 触发重置；其他负 errno 为错误。

**线程 / 时序：** 仅所有者线程调用；不可与 `reset()` / 读接口并发。接入 `Bmi088Imu` 后外部应通过 `ImuReceiver::snapshot()` 读取。

**错误 / 边界：** 未初始化 `-EACCES`；非有限输入 `-EINVAL`；时间戳重复或倒退 `-ESTALE`；数值异常重置并返回 `-ERANGE`。超 `dt_max_s` 重置时会递增 `generation()`。

### 3. `reset()` / `attitude()` / `gyroBiasRadS()` / `quality()` / `diagnostics()` / `generation()`

```cpp
void QuaternionEkf::reset();
core::Quaternion QuaternionEkf::attitude() const;
core::Vec3 QuaternionEkf::gyroBiasRadS() const;
QuaternionEkf::Quality QuaternionEkf::quality() const;
const QuaternionEkf::Diagnostics &QuaternionEkf::diagnostics() const;
std::uint32_t QuaternionEkf::generation() const;
```

- `reset()`：清空滤波历史与零偏，回到 `Quality::Initializing`，并递增非零 `generation()`。
- `attitude()`：返回 `q_WS`（传感器→重力对齐局部世界四元数）。
- `gyroBiasRadS()`：返回传感器系陀螺零偏估计（rad/s）。
- `quality()`：`Initializing` / `Tracking` / `Degraded`。
- `diagnostics()`：返回只读观测 `Diagnostics{correction, gravity_error_m_s2, innovation_nis}`，其中 `Correction` 枚举记录最近步加速度校正判定（`NotEvaluated` / `Accepted` / `AccelMagnitude` / `FilteredNorm` / `Innovation`）。

**返回 / 输出：** 值副本或所有者线程只读引用；`Initializing` 期间不可把默认四元数当作有效姿态。

**线程 / 时序：** 全部仅在所有者线程读取；跨线程使用时须由上层（如 `ImuState`）复制发布快照。

**错误 / 边界：** `reset()` 不重新校验配置；`generation()` 变化会映射为 `OrientationReference::epoch` 递增，下游须清空旧代次姿态目标。

### 4. `KalmanFilter_Init()` / `KalmanFilter_Predict()` / `KalmanFilter_Correct()`

```c
int KalmanFilter_Init(KalmanFilter *kf,
                      uint16_t state_dim,
                      uint16_t measure_dim,
                      const KalmanBuffers *buffers);
void KalmanFilter_Predict(KalmanFilter *kf);
void KalmanFilter_Correct(KalmanFilter *kf, const Matrix *z);
```

- `KalmanFilter_Init()` 校验维度 `n = state_dim > 0`、`m = measure_dim > 0` 及七块缓冲容量（`F/P/Q: n*n`，`H/K: n*m`，`R: m*m`，`X: n`，以 `float` 元素计数），绑定调用者持久内存，并设为默认初值 `F = I`、`P = 1000I`、`Q = 0.001I`、`R = I`、`H` 对角观测、`X = 0`、`K = 0`。不依赖设备树、不分配堆内存。
- `KalmanFilter_Predict()` 执行 `X = F·X` 与 `P = F·P·Fᵀ + Q`。
- `KalmanFilter_Correct()` 由 `P / H / R` 计算增益 `K` 并更新 `X`、`P`。

| 参数 | 含义与边界 |
| --- | --- |
| `kf` | 调用方持有的滤波器结构体 |
| `buffers` | `KalmanBuffers{F, H, R, X, P, Q, K}`，七块 `float` 数组必须互不重叠且存活至滤波器结束 |
| `z` | `m × 1` 观测矩阵，调用方保证维度、有限值及创新协方差可逆 |

**返回 / 输出：** `Init` 返回 `0` 或 `-EINVAL`（空指针/零维）、`-ENOSPC`（容量不足）、`-EOVERFLOW`（索引/字节数溢出），失败不修改实例；`Predict` / `Correct` 为遗留 `void` 接口，**不向上传播内部 CMSIS-DSP 矩阵错误**。

**线程 / 时序：** 单所有者线程串行调用；`Predict` / `Correct` 使用与 `n²` / `m²` / `nm` 成比例的栈临时数组，不宜在 ISR 或小栈线程调用。

**错误 / 边界：** 不可将局部短寿命数组绑定给长寿命 `KalmanFilter`；创新协方差奇异或维度错误时 `Correct` 不会返回错误码，调用方须保证模型良态。

### 5. `Matrix_*` 与 `matrix_storage_*()`

```c
Matrix_Init(Matrix *mat, uint16_t rows, uint16_t cols, float *buffer);
void Matrix_Zero(Matrix *mat);
void Matrix_SetDiag(Matrix *mat, float val);
arm_status Matrix_Add(const Matrix *a, const Matrix *b, Matrix *dst);
arm_status Matrix_Subtract(const Matrix *a, const Matrix *b, Matrix *dst);
arm_status Matrix_Multiply(const Matrix *a, const Matrix *b, Matrix *dst);
arm_status Matrix_Transpose(const Matrix *src, Matrix *dst);
arm_status Matrix_Inverse(const Matrix *src, Matrix *dst);
```

`Matrix` 是 `arm_matrix_instance_f32` 宏别名，仅绑定调用者 `float` 数组，不拥有或拷贝缓冲区。当开启 `CONFIG_SKYWALKER_LIB_MATRIX_STORAGE` 时，额外提供基于 ZMS Flash 的矩阵持久化接口：

```c
int matrix_storage_save(uint32_t id, const float *data, uint16_t rows, uint16_t cols);
int matrix_storage_get_size(uint32_t id, uint16_t *rows, uint16_t *cols);
int matrix_storage_read(uint32_t id, Matrix *mat);
bool matrix_storage_exists(uint32_t id);
int matrix_storage_delete(uint32_t id);
```

**返回 / 输出：** 运算宏返回 CMSIS `arm_status`（需检查奇异或维度不匹配）；存储接口返回 `0` / 布尔值或负 errno。

**线程 / 时序：** 共享矩阵缓冲区由调用方保证并发串行；Flash 存储仅在线程上下文执行。

**错误 / 边界：** `Matrix_Init` 不检查空指针或容量；输入输出矩阵通常不可原地重叠。

## 调用示例

### 独立 `QuaternionEkf` 静止初始化与更新

```cpp
#include <cerrno>
#include <control/attitude_ekf.hpp>

using skywalker::control::QuaternionEkf;

int estimateExample() {
    QuaternionEkf::Config cfg{};
    cfg.adapt_gyro_bias = false;
    cfg.fading_factor = 1.0002f;
    QuaternionEkf estimator{cfg};
    int r = estimator.init();
    if (r < 0)
        return r;
    for (unsigned i = 0; i < 120; ++i) {
        const QuaternionEkf::Input in{
            .accel_m_s2 = {0.0f, 0.0f, 9.80665f},
            .gyro_rad_s = {0.0f, 0.0f, 0.0f},
            .time_us = 1000u + i * 1000u,
        };
        r = estimator.update(in);
        if (r < 0 && r != -EAGAIN)
            return r;
        if (r == 0 && estimator.quality() == QuaternionEkf::Quality::Tracking) {
            const auto q_ws = estimator.attitude();
            (void)q_ws;
        }
    }
    return r;
}
```

### 一维线性 `KalmanFilter` 静态缓冲初始化

```c
#include <control/kalman_filter.h>
#include <math.h>

float smoothExample(float measurement) {
    if (!isfinite(measurement))
        return NAN;
    static float f, h, r, x, p, q, gain;
    static KalmanFilter kf;
    static const KalmanBuffers buffers = {
        .F = {&f, 1}, .H = {&h, 1}, .R = {&r, 1}, .X = {&x, 1},
        .P = {&p, 1}, .Q = {&q, 1}, .K = {&gain, 1},
    };
    static bool initialized = false;
    if (!initialized) {
        if (KalmanFilter_Init(&kf, 1, 1, &buffers) < 0)
            return NAN;
        initialized = true;
    }
    Matrix z;
    Matrix_Init(&z, 1, 1, &measurement);
    KalmanFilter_Predict(&kf);
    KalmanFilter_Correct(&kf, &z);
    return kf.X.pData[0];
}
```

## 调用顺序

1. 明确选择独立 `QuaternionEkf` 或线性 `KalmanFilter`，避免将两者叠接形成重复延迟滤波。
2. `QuaternionEkf`：构造 → `init()` → 静止采样收敛至 `Tracking` → 周期 `update()` → 按 `quality()` 与 `generation()` 消费。
3. `KalmanFilter`：静态分配 7 块缓冲 → `KalmanFilter_Init()` 并检查返回值 → 配置 `F/H/Q/R` → 周期 `Predict` / `Correct`。

## 配置与使用边界

| 配置项 | 作用与前提 |
| --- | --- |
| `CONFIG_SKYWALKER_ATTITUDE_EKF` | 启用 C++ 四元数姿态 EKF，自动选择 `SKYWALKER_LIB_CONTROL` |
| `CONFIG_SKYWALKER_LIB_KALMAN_FILTER` | 启用通用线性 Kalman，自动选择 `SKYWALKER_LIB_CONTROL`、`SKYWALKER_LIB_MATRIX` 与 CMSIS-DSP |
| `CONFIG_SKYWALKER_LIB_MATRIX_STORAGE` | 可选 ZMS Flash 矩阵存储，需板级 Flash 驱动与分区 |

- 重力参考 EKF 无法观测绝对地理偏航；将 yaw 用作整车航向需配合独立参考策略（如 `Bmi088Imu` 的 `PlanarYaw` 或外置 IMU）。
- 运动载体使用 `QuaternionEkf` 建议置 `adapt_gyro_bias = false` 并保留 `shield_yaw_correction = true`。
- 通用 `KalmanFilter` 不再存在设备树配置节点；所有矩阵尺寸由调用方显式传入。

## 正文与源码

- [Kalman 与 Matrix 模块说明](../modules/drivers/kalman-matrix.md)
- [attitude_ekf.hpp](../../include/control/attitude_ekf.hpp) · [attitude_ekf.cpp](../../lib/control/attitude_ekf.cpp)
- [kalman_filter.h](../../include/control/kalman_filter.h) · [kalman_filter.c](../../lib/control/kalman_filter.c)
- [matrix.h](../../include/lib/matrix/matrix.h) · [lib/Kconfig](../../lib/Kconfig)

[全部接口参考](README.md) · [文档同步清单](../maintenance.md)
