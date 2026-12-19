# 双主控应用与控制周期

`GimbalApp` 以 1 kHz 运行云台控制，`ChassisApp` 以 500 Hz 运行底盘控制。两板都先拷贝输入快照，再取本周期时间。主线程在各执行器暂存输出后，对每条已启动的电机 CAN 总线调用一次 `commit()`。

| 项目 | 约定 |
| --- | --- |
| 应用与配置 | `skywalker::app`，启用 `CONFIG_SKYWALKER_LIB_ROBOTICS=y`，默认车型为 `CONFIG_SKYWALKER_VEHICLE_SENTRY=y` |
| 时间 | `skywalker::core::TimeUs` 使用单调微秒时间，`now_ms` 使用毫秒。读取快照保留生产时间戳 |
| 线程优先级 | 电机 I/O（`CONFIG_SKYWALKER_MOTOR_IO_PRIORITY=1`）、IMU 接收（`CONFIG_SKYWALKER_IMU_RX_PRIORITY=2`）、主线程（`CONFIG_MAIN_THREAD_PRIORITY=3`）、命令与通信（5～6）、声光提示（12） |

## 启动与控制循环

```mermaid
flowchart TD
    Main["main(): activeCalibration() 构造静态 App"] --> Init["app.init(): 启动诊断、声光、通信与总线"]
    Init --> Confirm{"cal_.confirmations.connections？"}
    Confirm -->|"是"| Attach["挂接电机 → CanBus::start() → executor.begin() → power1"]
    Confirm -->|"否"| Skip["跳过电机挂接与供电，保留诊断"]
    Attach --> Loop["app.run(): core::PeriodicLoop(period_us)"]
    Skip --> Loop
    Loop --> Snap["acquireSnapshots() 拷贝异步输入"]
    Snap --> Tick["loop.beginCycle() 读取时间与步长"]
    Tick --> Split{"板卡角色"}
    Split -->|"GimbalApp (1 kHz)"| GStep["授权、小陀螺与传感器 → 解析命令<br/>双 Yaw 与云台 → 视觉反馈与供球 → 板间发布与 CAN1/2 提交"]
    Split -->|"ChassisApp (500 Hz)"| CStep["同步会话 → 底盘变换与舵轮 → 大 Yaw<br/>CAN1/2/3 提交 → 状态回传"]
    GStep --> Obs["更新 BoardIndicator 与遥测"]
    CStep --> Obs
    Obs --> Sleep["loop.sleepUntilNext() 绝对节拍休眠"]
    Sleep --> Snap
```

| 入口 | 频率与周期 | 持有的核心对象 | 固定职责 |
| --- | --- | --- | --- |
| [GimbalApp](../../applications/sentry_gimbal/src/gimbal_app.hpp) | 1 kHz（1000 µs） | `RemoteReceiver`、`RcControlAdapter`、`CommandManager`、`VisionReceiver`、`NavigationReceiver`、`InterBoardRefereeSource`、板载 BMI088、CAN3 外置头部 IMU、`HeadImuVisionController`、`DualYawMotionAllocator`、Yaw/Pitch/发射电机与执行器、`InterBoardEndpoint`、`Diagnostics`（`GimbalResponse` 布局 + `SirinLink V2`）、`BoardIndicator` | 遥控/自主授权仲裁、双轴控制、视觉外环、发射执行、双 Yaw 分配、板间请求下发（2 ms） |
| [ChassisApp](../../applications/sentry_chassis/src/chassis_app.hpp) | 500 Hz（2000 µs） | `RefereeReceiver`、车体 BMI088、四舵向/四轮驱/大 Yaw 电机、CAN1/2/3、`SwerveHardware`、`ChassisExecutor`、`BigYawWorldHeadingFollower`、`BigYawExecutor`、`InterBoardEndpoint`、`Diagnostics`（`Legacy` + `SirinLink V2` 底盘目录）、`BoardIndicator` | 核对板间会话和运动请求、v4 坐标系变换、四轮舵控与功率限幅、大 Yaw 航向闭环、裁判原帧与状态回传 |
| [独立上车样例](../../samples/bringup/README.md) | 按阶段配置 | 仅装配当前验证阶段所需对象 | 观察、单机构与逐级联合调试，不靠角色宏改造正式入口 |

## 接口契约

### `GimbalApp` / `ChassisApp`

```cpp
explicit GimbalApp(const robotics::vehicle::VehicleCalibration &cal);
void GimbalApp::init();
[[noreturn]] void GimbalApp::run();

explicit ChassisApp(const robotics::vehicle::VehicleCalibration &cal);
void ChassisApp::init();
[[noreturn]] void ChassisApp::run();
```

正式双主控入口类，禁止拷贝与移动，在 `main()` 中以函数内 `static` 对象构造并注入 `activeCalibration()`。

| 阶段 | 行为与边界 |
| --- | --- |
| 构造 | 按 `VehicleCalibration` 初始化全部接收器、估算器、电机、总线、控制器与执行器；UART DMA 缓冲在文件作用域声明为 `__nocache`，不放入 App 对象内部。 |
| `init()` | 先启动 `Diagnostics` 与 `BoardIndicator`，注册裁判转发回调、命令来源与许可源，再启动通信/IMU。仅当 `cal_.confirmations.connections == true` 时挂接电机、启动总线并使能 `power1`。`InitStatus` 记录启动结果，关键错误通过 `diagnostics_.event()` 上报。部分组件启动失败后仍进入 `run()`。 |
| `run()` | 创建 `core::PeriodicLoop(period_us)`，循环执行 `step(loop)` 与 `loop.sleepUntilNext()`；各执行路径按 `InitStatus` 独立判断是否就绪。 |

云台双轴执行器依赖 CAN1 和 CAN2，发射执行器只依赖 CAN1。底盘的舵轮执行器依赖 CAN1 和 CAN2，大 Yaw 执行器单独依赖 CAN3。两板都在连接确认后尝试使能 `power1`，供电结果和总线启动结果分别记录。

### `core::PeriodicLoop` 与 `core::ageMs()`

```cpp
explicit PeriodicLoop(TimeUs period_us);
CycleTick beginCycle(TimeUs max_valid_dt_us);
void sleepUntilNext();
std::uint32_t ageMs(const Stamp &stamp, TimeUs now_us) noexcept;
```

头文件：[periodic_loop.hpp](../../include/core/periodic_loop.hpp)，命名空间 `skywalker::core`。提供基于绝对 tick 的固定周期调度与周期合法性判断。

| 成员 / 参数 | 含义与边界 |
| --- | --- |
| `period_us` | 目标控制周期（µs）；0 时退化为 1 tick。云台默认 1000 µs，底盘默认 2000 µs。 |
| `beginCycle(max_valid_dt_us)` | 返回 `CycleTick{now_us, now_ms, dt_us, dt_valid}`。仅 `0 < dt_us ≤ max_valid_dt_us` 时 `dt_valid=true`，首周期无效。云台传入 `kMaxCycleUs=20000`，底盘传入 `big_yaw_config_.max_cycle_us`。 |
| `sleepUntilNext()` | 推进绝对截止时间 `deadline_ += period_ticks_`；若发生超时丢拍，跳过错过周期并保持相位对齐，不连续追赶执行。 |
| `ageMs(stamp, now_us)` | 计算 `core::Stamp` 年龄（ms）；时间戳无效、晚于 `now_us` 或年龄超出 32 位范围时返回 `UINT32_MAX`。 |

**线程 / 时序：** 单线程所有，禁止在 ISR 中调用 `sleepUntilNext()`。须在 `acquireSnapshots()` 之后调用 `beginCycle()`，保证已抓取快照时间戳不超过 `tick.now_us`。

### `core::ScopedSpinLock`

```cpp
explicit ScopedSpinLock(k_spinlock &lock) noexcept;
~ScopedSpinLock();
```

头文件：[sync.hpp](../../include/core/sync.hpp)，命名空间 `skywalker::core`。RAII 包装 Zephyr `k_spin_lock` / `k_spin_unlock`，不可拷贝与移动。仅用于极短的纯内存快照拷贝临界区，持锁期间禁止 I/O、休眠或回调。

### `VehicleCalibration` 与 `activeCalibration()`

```cpp
inline constexpr const VehicleCalibration &activeCalibration() noexcept;
inline constexpr VehicleCalibration kActiveCalibration = activeCalibration();
constexpr bool VehicleCalibration::isValid() const;
```

头文件：[vehicle_calibration.hpp](../../include/robotics/vehicle/vehicle_calibration.hpp)、[active_vehicle.hpp](../../include/robotics/vehicle/active_vehicle.hpp)，命名空间 `skywalker::robotics::vehicle`。

| 组成部分 | 内容与编译期校验 |
| --- | --- |
| 选择机制 | 默认选中 `profiles::kSentryCalibration`；`CONFIG_SKYWALKER_VEHICLE_TEMPLATE=y` 切换至 `kTemplateCalibration`；自定义车型通过 `CONFIG_SKYWALKER_VEHICLE_PROFILE_HEADER` 提供 `profiles::kCustomCalibration`。 |
| `isValid()` | `active_vehicle.hpp` 以 `static_assert(kActiveCalibration.isValid())` 在编译期拦截零/负减速比、非法方向（非 ±1）、编码器零点 ≥ 8192、限位倒置、同一受检电机组内的重复 ID 等结构错误。 |
| `ConfirmationFlags` | 包含 `connections`、`imu_mounting`、`vision_execute`、`power_model`、`shooter_constraints`。当前 `kSentryCalibration` 中仅 `power_model=false`，其余四项均为 `true`；结构合法不替代实车台架确认。 |
| 子配置块 | `identity`、`gimbal`、`chassis`、`spin`、`big_yaw_heading`、`manual`、`imu`、`shooter`，以及按车型派生的各 `*_profile.hpp` 工厂函数。 |

### `BoardIndicator` 与 `Diagnostics`（含 `SirinLink V2`）

两板应用均在 `init()` 启动 `Diagnostics` 与 `BoardIndicator`，在每周期末尾调用 `indicator_.update(reason, active, emergency_stop, error)` 驱动板载 WS2812 与无源蜂鸣器。`telemetry_.publish(diagnostics_, ...)` 汇总本周期数据，支持 `SirinLink V2` 变量输出。完整接口、队列规格与运行时模式切换见 [统一诊断、VOFA 与一致快照](telemetry.md) 与 [声光驱动模块](../modules/drivers/indicators.md)。

## 资源分配与配置来源

| 位置 | 内容 |
| --- | --- |
| `config/vehicle/installed/` | `base.conf`（C++20 / 无堆 / 异步 UART / `__nocache` / 关闭默认 console/shell）、`common.overlay`（UART7 921600 8N1、UART5 DBUS、CAN1/2/3 1 Mbps）、`gimbal.{conf,overlay}`、`chassis.{conf,overlay}` |
| `include/robotics/vehicle/profiles/` | `sentry.hpp`（当前哨兵参数）、`template_vehicle.hpp`（未确认模板） |
| `include/robotics/vehicle/*_profile.hpp` | `gimbal_profile`、`chassis_profile`、`swerve_profile`、`big_yaw_profile`、`manual_profile`、`motion_profile`、`shooter_profile` |
| `include/robotics/vehicle/diagnostics_config.hpp` | 上电默认诊断模式（`DiagnosticOutput::Vofa`）、波特率（`921600`）、周期（`20 ms`）；支持运行时 UART/SirinLink 切换 |

- **云台板外设**：CAN1 小 Yaw + 左右摩擦轮 + 拨盘；CAN2 Pitch；CAN3 外置头部 IMU（`imu-can`）；USART10 板间（1 Mbps）；USART1 导航（921600 8N1）；UART5 DR16 遥控；USB CDC ACM 视觉；UART7 诊断（921600 8N1，启用 `Diagnostics` + `SirinLink V2`）。
- **底盘板外设**：CAN1 四舵向；CAN2 四轮驱；CAN3 大 Yaw；USART1 板间（1 Mbps）；USART10 裁判（115200 8N1）；UART7 诊断（921600 8N1，启用 `Diagnostics` + `SirinLink V2` 底盘目录）。

## 调用示例

### 云台应用入口

```cpp
#include "gimbal_app.hpp"
#include <robotics/vehicle/active_vehicle.hpp>

int main() {
    static skywalker::app::GimbalApp app(skywalker::robotics::vehicle::activeCalibration());
    app.init();
    app.run();
}
```

### 构建命令

```sh
west build -b dm_mc02/stm32h723xx applications/sentry_gimbal -d ../build/applications/sentry_gimbal
west build -b dm_mc02/stm32h723xx applications/sentry_chassis -d ../build/applications/sentry_chassis
```

## 授权、时效与边界

- **状态生产时间**：`RunStatus::stamp` 由执行器写入，`SnapshotCache<T>` 与 `InterBoardEndpoint` 仅交换值副本，读取或重发绝不延长生产数据寿命。
- **故障隔离**：电机反馈等待、用户主动停机与输入失效是独立状态；观察诊断时需同时核对来源年龄、反馈有效位、reason 与执行器状态。
- **历史入口说明**：`samples/robotics/vehicle_integration` 仅作历史参考，不再作为双主控正式构建或上车入口。

## 相关文档与源码

- [启动顺序与控制循环](../applications/main-loop-flow.md) · [双主控架构](../applications/dual-controller.md) · [模块集成](../applications/module-integration.md)
- [独立上车入口](../../samples/bringup/README.md) · [共享物理配置](../../config/vehicle/installed/README.md) · [多车型标定](../guides/vehicle-calibration.md)
- [云台应用](../../applications/sentry_gimbal/src/gimbal_app.hpp) · [底盘应用](../../applications/sentry_chassis/src/chassis_app.hpp) · [PeriodicLoop](../../include/core/periodic_loop.hpp) · [ScopedSpinLock](../../include/core/sync.hpp)
- [车型标定结构](../../include/robotics/vehicle/vehicle_calibration.hpp) · [当前车型选择](../../include/robotics/vehicle/active_vehicle.hpp)

[全部接口参考](README.md) · [文档同步清单](../maintenance.md)
