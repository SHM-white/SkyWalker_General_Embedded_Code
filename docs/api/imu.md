# IMU：独立采集、姿态与加热：接口与调用参考

> **定位**：统一多后端 IMU 采集抽象（板载 BMI088、达妙 CAN、达妙 RS485）、独立字段新鲜度快照发布、后台采集线程与可选恒温加热保护。  
> **头文件 / 命名空间**：`include/drivers/imu/{imu,imu_types,imu_state,imu_receiver,bmi088_imu,dm_imu_can,dm_imu_rs485,dm_imu_protocol,imu_heater}.hpp` · `skywalker::imu`  
> **Kconfig / 线程边界**：`CONFIG_SKYWALKER_IMU` + 按后端选 `BMI088` / `DM_CAN` / `DM_RS485` + `RECEIVER` / `HEATER`；每个 `ImuReceiver` 独占一个采集线程驱动唯一 `ImuSource`（及可选 `ImuHeater`），业务线程仅只读 `snapshot()` / `status()`。  
> **核心单位与约定**：加速度 `m/s²`、角速度 `rad/s`、温度 `°C`、时间戳 `core::TimeUs`（μs）；每个字段独立判新鲜（`fresh_mask`），不同 `OrientationReference{frame_id, epoch}` 不可直接混算。

**接入状态：已有代码。** 板载 BMI088、达妙 CAN 与 RS485 采集及独立加热器均已实现；正式云台装配板载 BMI088（载体 `planar_yaw_enabled = true`）与 CAN3 外置头部 IMU（`DmImuCanSource`），正式底盘装配板载 BMI088；实车安装旋转矩阵与姿态质量仍需按实物标定核验。

## 职责与关联

`ImuSource` 定义后端最小驱动契约；`ImuState` 按字段（`Accel` / `Gyro` / `Orientation` / `Temperature` / `PlanarYaw`）发布机体坐标测量并按读取时刻计算 `fresh_mask`；`ImuReceiver` 独占采集工作线程并可选托管 `ImuHeater`；`Bmi088Imu` 可选挂载 `QuaternionEkf` 及独立 `PlanarYawIntegrator`，`DmImuCanSource` 独占经典 CAN 控制器支持主动上报与请求应答，`DmImuRs485Source` 通过 `AsyncUart` 执行固件 2.x RS485 请求应答。

输入 / 依赖：[板级：MC02 / RoboMaster Type-C](boards.md)、[姿态 EKF 与通用 Kalman / Matrix](kalman.md)、[PID、前馈、斜坡与角度工具](pid.md)、[异步 UART 与 DMA](uart.md)

消费者：[头部惯性云台适配](inertial.md)、[双主控应用与执行器](application.md)

## 采集线程与快照数据流

```mermaid
flowchart LR
    subgraph Sources["ImuSource 后端 (每实例独占硬件)"]
        B["Bmi088Imu<br/>SPI + 可选 QuaternionEkf / PlanarYaw"]
        C["DmImuCanSource<br/>独占 CAN (主动上报 / 请求应答)"]
        R["DmImuRs485Source<br/>AsyncUart + DmImuRs485Parser (24B)"]
    end
    B --> S["ImuState::publish()<br/>按字段存时间戳与参考代次"]
    C --> S
    R --> S
    W["ImuReceiver 独占线程<br/>init() + 周期 service()"] -->|"驱动"| Sources
    W -->|"可选驱动"| H["ImuHeater::update()<br/>PWM 温控 + 超温/过期关断"]
    S -->|"snapshot() 按读取时刻算 fresh_mask"| U["业务控制 / 遥测线程<br/>(多读者短锁拷贝)"]
    W -->|"status() 独立诊断副本"| U
```

## 接口契约

### 1. `ImuSource`：`init()` / `service()` / `snapshot()`

```cpp
virtual int ImuSource::init() = 0;
virtual int ImuSource::service() = 0;
virtual Snapshot ImuSource::snapshot() const = 0;
```

所有 IMU 后端的统一接口：构造不执行 I/O；`init()` 完成硬件/协议初始化；`service()` 推进一次采集或帧解析；`snapshot()` 返回按读取时刻计算好 `fresh_mask` 的完整值副本（含 `Sample`、`State`、`capabilities`、`fresh_mask`、`Diagnostics`）。

**返回 / 输出：** `init()` 返回 `0` 或负 errno；`service()` 返回 `0`（有进展）、`-EAGAIN`（无新样本）或其他负 errno。

**线程 / 时序：** 仅单一所有者调用 `init()` / `service()`；任意线程可并发 `snapshot()`；已注册硬件回调的对象须永久存活。

**错误 / 边界：** `State::Running` 不代表全部字段都新鲜；消费前须按字段检查 `fresh_mask`、`Measurement::stamp.valid` 与 `attitude_quality`。

### 2. `Bmi088Imu`

```cpp
Bmi088Imu::Bmi088Imu(const device *accel,
                     const device *gyro,
                     const Bmi088Imu::Config &c,
                     control::QuaternionEkf *estimator = nullptr);
int Bmi088Imu::init() override;
int Bmi088Imu::service() override;
Snapshot Bmi088Imu::snapshot() const override;
```

通过 Zephyr Sensor API 读取加速度、角速度与芯片温度，应用 `sensor_to_body` 旋转至机体坐标系，可选消除杆臂向心加速度、运行 `QuaternionEkf` 姿态估计或启用独立高频 `PlanarYawIntegrator` 偏航积分。

| `Bmi088Imu::Config` 字段 | 默认值与含义 |
| --- | --- |
| `sample_period_us` / `temperature_period_us` | 默认 `1000 μs`（1 kHz）/ `10000 μs`（100 Hz） |
| `max_input_skew_us` | 默认 `2000 μs`，加速度与陀螺读取最大允许时间差 |
| `reference` / `sensor_to_body` | 默认 `{1, 1}` 与单位四元数；标识参考系身份及传感器→机体安装旋转 |
| `freshness` | 默认加速度/角速度/姿态 `20000 μs`，温度 `1000000 μs` |
| `correct_gyro_bias` | 默认 `false`；置 `true` 时在 EKF 收敛后扣除零偏发布陀螺（与 `planar_yaw_enabled` 互斥） |
| `planar_yaw_enabled` | 默认 `false`；启用独立高频平面航向积分，结果写入 `Sample::planar_yaw` 与 `Field::PlanarYaw`，不受 EKF `resetOrientation` 影响 |
| `lever_arm_m` | 传感器相对载体旋转中心的机体偏移（m）；非零时扣除向心加速度 `ω × (ω × r)` 后再发布与送入 EKF |

**返回 / 输出：** `init()` 返回 `0` 成功；`service()` 返回 `0`（完成采样）或 `-EAGAIN`（未到采样周期）。

**线程 / 时序：** 由所有者线程或 `ImuReceiver` 独占驱动；传入的 `estimator` 由 `Bmi088Imu::init()` 初始化并独占更新。

**错误 / 边界：** 重复 `init()` 返回 `-EALREADY`；周期/旋转/互斥开关非法 `-EINVAL`；设备不可用 `-ENODEV`；传入 EKF 但未启用 `CONFIG_SKYWALKER_ATTITUDE_EKF` 返回 `-ENOTSUP`；时间差超限 `-ESTALE`。

### 3. `DmImuCanSource`

```cpp
explicit DmImuCanSource::DmImuCanSource(const DmImuCanSource::Config &c);
int DmImuCanSource::init() override;
int DmImuCanSource::service() override;
Snapshot DmImuCanSource::snapshot() const override;
int DmImuCanSource::resetReference();
```

独占一条经典 CAN 控制器读取 DM-IMU-L1 模块数据（不向模块写入配置，参数须事先由上位机工具保存）。支持主动上报（`Mode::ActiveReport`，默认）与轮询请求应答（`Mode::RequestReply`），支持接收欧拉角或四元数（`Attitude::Quaternion` 默认）并具备 64 帧有界 RX 队列与 CAN 总线自动恢复。

| `DmImuCanSource::Config` 字段 | 默认值与含义 |
| --- | --- |
| `can` | 独占 Zephyr CAN 设备指针（禁止与 `motor::CanBus` 共用） |
| `feedback_id` / `slave_id` | 默认 `0x11`（接收 ID）/ `1`（请求 ID） |
| `mode` / `attitude` | `Mode::ActiveReport`（默认）或 `RequestReply`；`Attitude::Quaternion`（默认）或 `Euler` |
| `reference` / `sensor_to_body` / `device_quaternion_is_world_to_sensor` | 默认 `{2, 1}`、单位四元数、`false`（若模块输出世界→传感器则置 `true` 自动共轭） |
| `request_interval_us` / `response_timeout_us` / `recovery_retry_us` / `max_retries` | 默认 `1000 μs` / `50000 μs` / `100000 μs` / `2` |

**返回 / 输出：** `0` 成功或负 errno；`resetReference()` 在已知远端复位/清零后本地递增 `epoch` 并撤销旧姿态。

**线程 / 时序：** 单一所有者线程调用；CAN RX/TX 回调仅入队，解析与总线恢复均在 `service()` 中执行。

**错误 / 边界：** 不可在 `ImuReceiver` 运行期间由外部线程调用 `resetReference()`；RX 溢出记录 `diagnostics.transport_gaps`。

### 4. `DmImuRs485Source` 与协议解析器

```cpp
DmImuRs485Source::DmImuRs485Source(const device *uart,
                                   communication::AsyncUart::DmaBuffers &dma,
                                   const DmImuRs485Source::Config &c);
int DmImuRs485Source::init() override;
int DmImuRs485Source::service() override;
Snapshot DmImuRs485Source::snapshot() const override;
int DmImuRs485Source::resetReference();
```

驱动 DM-IMU-L1 固件 `2.0.3.0` 的 24 字节无 CRC RS485 请求/应答协议，内置 `AsyncUart` 与 `DmImuRs485Parser`（默认 `reference = {2, 1}`、`response_timeout_us = 50000`、`max_retries = 2`、`acceleration_scale = 1`、`angular_velocity_scale = 1`）。收发器硬件须抑制本地 TX 回声。

底层协议头 `dm_imu_protocol.hpp` 同时提供两个无 I/O 流式解析器：

```cpp
int DmImuRs485Parser::init();
int DmImuRs485Parser::encodeRead(std::uint8_t rid, std::uint8_t *out, std::size_t capacity) const;
int DmImuRs485Parser::consume(const std::uint8_t *bytes, std::size_t size, core::TimeUs now, DmImuRs485Sink &sink);
void DmImuRs485Parser::discardPartial();
DmImuRs485Parser::Statistics DmImuRs485Parser::statistics() const;

int DmImuParser::init();
int DmImuParser::consume(const std::uint8_t *bytes, std::size_t size, core::TimeUs now, DmImuSink &sink);
void DmImuParser::discardPartial();
DmImuParser::Statistics DmImuParser::statistics() const;
```

其中 `DmImuRs485Parser` 处理固件 2.x 的 24 字节应答帧，`DmImuParser` 保留用于 USB/旧版 23 字节带 CRC16 主动串口帧。

**返回 / 输出：** `0` 或接受帧数 / 负 errno；UART 断流溢出时须调用 `discardPartial()` 防止拼接残帧。

**线程 / 时序：** 所有者线程串行调用；`dma` 须为静态 `__nocache` 存储。

**错误 / 边界：** 配置非法 `-EINVAL`，重复初始化 `-EALREADY`，未初始化 `-EACCES`，无新帧 `-EAGAIN`。

### 5. `ImuReceiver`：`start()` / `snapshot()` / `status()`

```cpp
ImuReceiver::ImuReceiver(ImuSource &source,
                         const ImuReceiver::Config &config,
                         ImuHeater *heater = nullptr);
int ImuReceiver::start();
Snapshot ImuReceiver::snapshot() const;
ImuReceiver::Status ImuReceiver::status() const;
```

启动一个专属采集线程（栈 `CONFIG_SKYWALKER_IMU_RX_STACK_SIZE` 默认 `8192 B`，优先级默认 `CONFIG_SKYWALKER_IMU_RX_PRIORITY = 6`，正式双板应用设为 `2`；`poll_interval_us` 默认 `1000 μs`），在线程内异步执行可选 `heater->init()` 与 `source.init()`，并持续调用 `source.service()` 与 `heater->update()`。

**返回 / 输出：** `start()` 返回 `0` 仅表示工作线程已创建，不代表传感器已就绪；异步初始化与运行状态通过 `status()`（`started`、`init_complete`、`init_error`、`service_error`、`heater_*`）观测；`snapshot()` 直接委托 `source_.snapshot()` 按当前时刻算新鲜度，不引入二次缓存。

**线程 / 时序：** 仅可启动一次，不支持停止、重启或销毁；启动后禁止任何其他线程再调用 `source.init()/service()` 或 `heater.init()/update()/disable()`。

**错误 / 边界：** 轮询或优先级非法 `-EINVAL`；传入 `heater` 但未编译 `CONFIG_SKYWALKER_IMU_HEATER` 返回 `-ENOTSUP`；重复启动 `-EALREADY`。

### 6. `ImuState`

```cpp
explicit ImuState::ImuState(const Freshness &f);
int ImuState::init(std::uint32_t capabilities, core::OrientationReference reference);
int ImuState::publish(const Update &update);
Snapshot ImuState::snapshot() const;
void ImuState::error(int code, bool io = false);
void ImuState::estimatorDiagnostics(const EstimatorDiagnostics &diag);
void ImuState::transportGap();
void ImuState::setState(State state);
void ImuState::resetOrientation(core::OrientationReference reference,
                                AttitudeQuality quality = AttitudeQuality::Initializing);
```

各后端复用的字段快照发布器：`Update::updated_mask` 按位（`Accel` / `Gyro` / `Orientation` / `Temperature` / `PlanarYaw`）声明本轮更新字段，未更新字段保持原有值与时间戳；`resetOrientation()` 推进参考代次并撤销旧姿态，但不清零独立 `planar_yaw`。

**返回 / 输出：** `0` 或负 errno；被拒绝的非有限/非法更新累计到 `diagnostics.invalid_updates`。

**线程 / 时序：** 写操作由所属 `ImuSource` 单线程串行调用；读操作自旋锁保护支持多读者。

**错误 / 边界：** `snapshot()` 每次调用按读取时刻独立计算五类字段的 `fresh_mask`。

### 7. `ImuHeater`

```cpp
explicit ImuHeater::ImuHeater(const ImuHeater::Config &c);
int ImuHeater::init();
int ImuHeater::update(const core::Measurement<float> &temperature, core::TimeUs now);
int ImuHeater::disable();
ImuHeater::Snapshot ImuHeater::snapshot() const;
```

独立 PWM 恒温控制与超温/过期保护：`init()` 显式写出 `0` 占空比；默认目标 `50 °C`、上限 `65 °C`、温度超时 `200 ms`、控制周期 `100 ms`、PID 输出 `[0, 1]`。当温度过期、超限或非有限时立即尝试关闭 PWM，并在 `Snapshot{duty, last_error, disable_error}` 中分别记录触发原因与关断硬件操作错误。

**返回 / 输出：** `0` 成功；未到控制周期返回 `-EAGAIN`；故障时返回负 errno（`-ESTALE` / `-ERANGE` / `-ENODEV` / 底层 PWM 错误）。

**线程 / 时序：** 单所有者调用 `init()` / `update()` / `disable()`（挂载至 `ImuReceiver` 后全权由其工作线程驱动）；`snapshot()` 支持多读者。

**错误 / 边界：** 停机确认须检查 `disable_error == 0`，仅软件占空比归零不代表 PWM 寄存器写入成功。

## 调用示例

### 板载 BMI088 + EKF 异步采集与快照消费

```cpp
#include <core/attitude.hpp>
#include <drivers/imu/bmi088_imu.hpp>
#include <drivers/imu/imu_receiver.hpp>
#include <zephyr/kernel.h>

namespace imu = skywalker::imu;

static skywalker::control::QuaternionEkf ekf{
    skywalker::control::QuaternionEkf::Config{.adapt_gyro_bias = false, .fading_factor = 1.0002f}};
static imu::Bmi088Imu source{
    DEVICE_DT_GET(DT_ALIAS(accel0)),
    DEVICE_DT_GET(DT_ALIAS(gyro0)),
    imu::Bmi088Imu::Config{.sample_period_us = 1000,
                           .reference = {1, 1},
                           .sensor_to_body = {},
                           .planar_yaw_enabled = true},
    &ekf};
static imu::ImuReceiver receiver{source, imu::ImuReceiver::Config{.poll_interval_us = 500, .priority = 2}};

void pollImu() {
    if (receiver.start() < 0)
        return;
    for (;;) {
        const auto s = receiver.snapshot();
        const auto st = receiver.status();
        if (st.init_complete && st.init_error < 0)
            return;
        if ((s.fresh_mask & imu::Orientation) &&
            s.sample.attitude_quality == imu::AttitudeQuality::Tracking) {
            const auto e = skywalker::core::euler(s.sample.orientation.value);
            (void)e;
        }
        k_msleep(20);
    }
}
```

## 调用顺序

1. 静态构造 `ImuSource`（以及可选 `QuaternionEkf`、`ImuHeater`、RS485 `__nocache` DMA 缓冲）与 `ImuReceiver`。
2. 调用 `receiver.start()` 启动后台线程，通过 `status().init_complete` 与 `init_error` 观测异步初始化结果。
3. 业务与控制线程仅调用 `receiver.snapshot()`，按字段检查 `fresh_mask`、`reference`（`frame_id` / `epoch`）与 `attitude_quality`。
4. 外置 IMU 已知复位或重新标定后，由所有者在受控时机调用 `resetReference()` 递增 `epoch` 通知下游重置姿态目标。

## 配置与使用边界

| 配置项 | 作用与前提 |
| --- | --- |
| `CONFIG_SKYWALKER_IMU` / `IMU_BMI088` / `IMU_RECEIVER` | 基础快照、BMI088 后端、独立接收线程（默认栈 8192 B、优先级 6） |
| `CONFIG_SKYWALKER_IMU_DM_CAN` / `DM_CAN_PASSIVE` | 外置 DM-IMU-L1 CAN 后端（默认主动上报、`slave_id=0x1`、`feedback_id=0x11`），须独占 CAN |
| `CONFIG_SKYWALKER_IMU_DM_RS485` | 外置 DM-IMU-L1 RS485 后端，依赖 `SKYWALKER_UART_TRANSPORT` 与 `__nocache` DMA |
| `CONFIG_SKYWALKER_IMU_HEATER` | 独立 PWM 温控保护，依赖 `CONFIG_PWM` 并自动选择 `SKYWALKER_LIB_CONTROL` |

- 双 IMU 并存不代表自动融合；不同 `reference.frame_id` 或不同 `epoch` 的姿态四元数禁止直接相减。
- `State::Running` 时若 `fresh_mask & Orientation` 为 0，禁止复用过期四元数驱动云台。
- `ImuReceiver` 无 `stop()` 或析构支持，严禁把栈上局部对象传给接收器。

## 正文与源码

- [IMU 驱动模块说明](../modules/drivers/imu.md) · [DM-IMU-L1 CAN 配置](../modules/drivers/imu.md#dm-imu-l1-can) · [双 IMU 台架说明](../../samples/imu/dual_imu/README.md)
- [imu.hpp](../../include/drivers/imu/imu.hpp) · [imu_types.hpp](../../include/drivers/imu/imu_types.hpp) · [imu_state.hpp](../../include/drivers/imu/imu_state.hpp) · [imu_receiver.hpp](../../include/drivers/imu/imu_receiver.hpp)
- [bmi088_imu.hpp](../../include/drivers/imu/bmi088_imu.hpp) · [dm_imu_can.hpp](../../include/drivers/imu/dm_imu_can.hpp) · [dm_imu_rs485.hpp](../../include/drivers/imu/dm_imu_rs485.hpp) · [dm_imu_protocol.hpp](../../include/drivers/imu/dm_imu_protocol.hpp) · [imu_heater.hpp](../../include/drivers/imu/imu_heater.hpp)
- [bmi088_imu.cpp](../../drivers/imu/bmi088_imu.cpp) · [dm_imu_can.cpp](../../drivers/imu/dm_imu_can.cpp) · [dm_imu_rs485.cpp](../../drivers/imu/dm_imu_rs485.cpp) · [imu_heater.cpp](../../drivers/imu/imu_heater.cpp)
- [双 IMU 样例](../../samples/imu/dual_imu/src/main.cpp)

[全部接口参考](README.md) · [文档同步清单](../maintenance.md)
