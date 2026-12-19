# 双主控应用与执行器：接口与调用参考

> **定位**：定义云台板 `GimbalApp`（1 kHz）与底盘板 `ChassisApp`（500 Hz）的装配生命周期、共享节拍原语与车型标定入口。  
> **头文件 / 命名空间**：`applications/sentry_gimbal/src/gimbal_app.hpp`、`applications/sentry_chassis/src/chassis_app.hpp`（`skywalker::app`）；`include/core/{periodic_loop,sync}.hpp`（`skywalker::core`）；`include/robotics/vehicle/{vehicle_calibration,active_vehicle,board_indicator,diagnostics}.hpp`（`skywalker::robotics::vehicle`）。  
> **Kconfig / 线程边界**：`CONFIG_SKYWALKER_LIB_ROBOTICS=y`、`CONFIG_SKYWALKER_VEHICLE_SENTRY=y`（默认车型）；静态 App 对象永不销毁，主控制线程优先级 `CONFIG_MAIN_THREAD_PRIORITY=3`，每条已启动 CAN 总线每周期由主线程唯一 `commit()` 一次。  
> **核心单位与约定**：时间均为单调 `TimeUs`（µs）与 `now_ms`（ms）；先 `acquireSnapshots()` 再 `beginCycle()` 防止高优先级接收线程时间戳超前；读取快照不刷新生产时间戳。

完整启动顺序、云台九阶段与底盘七步控制循环见 [main() 与控制循环](../applications/main-loop-flow.md)，双板职责与故障边界见 [双主控架构说明](../applications/dual-controller.md) 与 [模块集成总览](../applications/module-integration.md)。

## 职责与生命周期

```mermaid
flowchart TD
    Main["main(): activeCalibration() 构造静态 App"] --> Init["app.init(): 启动诊断、声光、通信与总线"]
    Init --> Confirm{"cal_.confirmations.connections？"}
    Confirm -->|"是"| Attach["挂接电机 → CanBus::start() → executor.begin() → power1"]
    Confirm -->|"否"| Skip["总线记 -ENODEV，仍进入主循环输出诊断"]
    Attach --> Loop["app.run(): core::PeriodicLoop(period_us)"]
    Skip --> Loop
    Loop --> Snap["1. acquireSnapshots() 抓取异步输入副本"]
    Snap --> Tick["2. loop.beginCycle(max_valid_dt_us) 取校验时刻"]
    Tick --> Split{"板卡角色"}
    Split -->|"GimbalApp (1 kHz)"| GStep["授权/小陀螺/传感器 → 双Yaw+云台 → 视觉+供球 → 板间+CAN1/2 commit"]
    Split -->|"ChassisApp (500 Hz)"| CStep["同步会话 → v4底盘+舵轮 → 大Yaw航向+执行 → CAN1/2/3 commit → 回传"]
    GStep --> Obs["BoardIndicator::update() + Diagnostics/SirinLink 遥测"]
    CStep --> Obs
    Obs --> Sleep["loop.sleepUntilNext() 绝对节拍休眠"]
    Sleep --> Snap
```

| 入口 | 周期 | 持有的核心对象 | 固定职责 |
| --- | --- | --- | --- |
| [GimbalApp](../../applications/sentry_gimbal/src/gimbal_app.hpp) | 1 kHz（1000 µs） | `RemoteReceiver`、`RcControlAdapter`、`CommandManager`、`VisionReceiver`、`NavigationReceiver`、`InterBoardRefereeSource`、板载 BMI088、CAN3 外置头部 IMU、`HeadImuVisionController`、`DualYawMotionAllocator`、Yaw/Pitch/发射电机与执行器、`InterBoardEndpoint`、`Diagnostics`（`GimbalResponse` 布局 + `SirinLink V2`）、`BoardIndicator` | 遥控/自主授权仲裁、双轴控制、视觉外环、发射执行、双 Yaw 分配、板间请求下发（2 ms） |
| [ChassisApp](../../applications/sentry_chassis/src/chassis_app.hpp) | 500 Hz（2000 µs） | `RefereeReceiver`、车体 BMI088、四舵向/四轮驱/大 Yaw 电机、CAN1/2/3、`SwerveHardware`、`ChassisExecutor`、`BigYawWorldHeadingFollower`、`BigYawExecutor`、`InterBoardEndpoint`、`Diagnostics`（`Legacy` + `SirinLink V2` 底盘目录）、`BoardIndicator` | 消费板间操作授权、v4 坐标系变换、四轮舵控与功率限幅、大 Yaw 航向闭环、裁判原帧与状态回传 |
| [独立上车样例](../../samples/bringup/README.md) | 按阶段配置 | 仅装配当前验证阶段所需对象 | 观察、单机构与逐级联合调试，不靠角色宏改造正式入口 |

## 接口契约

### 1. `GimbalApp` / `ChassisApp`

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
| `init()` | 先启动 `Diagnostics` 与 `BoardIndicator`，注册裁判转发回调、命令来源与许可源，再启动通信/IMU。仅当 `cal_.confirmations.connections == true` 时挂接电机、启动总线并使能 `power1`。每一步结果写入 `InitStatus` 并调用 `diagnostics_.event()`；部分失败不阻止进入 `run()`。 |
| `run()` | 创建 `core::PeriodicLoop(period_us)`，循环执行 `step(loop)` 与 `loop.sleepUntilNext()`；各执行路径按 `InitStatus` 独立判断是否就绪。 |

**线程 / 时序：** 仅在主线程调用。线程优先级规划：`CONFIG_SKYWALKER_MOTOR_IO_PRIORITY=1` > `CONFIG_SKYWALKER_IMU_RX_PRIORITY=2` > `CONFIG_MAIN_THREAD_PRIORITY=3` > 命令/板间/视觉/遥控（5～6）> 诊断/LED/蜂鸣器（12）。

### 2. `core::PeriodicLoop` 与 `core::ageMs()`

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
| `beginCycle(max_valid_dt_us)` | 返回 `CycleTick{now_us, now_ms, dt_us, dt_valid}`。首次调用或 `dt_us > max_valid_dt_us`（默认 20000 µs）时 `dt_valid = false`。 |
| `sleepUntilNext()` | 推进绝对截止时间 `deadline_ += period_ticks_`；若发生超时丢拍，跳过错过周期并保持相位对齐，不连续追赶执行。 |
| `ageMs(stamp, now_us)` | 计算 `core::Stamp` 年龄（ms）；无效或时间戳超前 `now_us` 时返回 `UINT32_MAX`。 |

**线程 / 时序：** 单线程所有，禁止在 ISR 中调用 `sleepUntilNext()`。须在 `acquireSnapshots()` 之后调用 `beginCycle()`，保证已抓取快照时间戳不超过 `tick.now_us`。

### 3. `core::ScopedSpinLock`

```cpp
explicit ScopedSpinLock(k_spinlock &lock) noexcept;
~ScopedSpinLock();
```

头文件：[sync.hpp](../../include/core/sync.hpp)，命名空间 `skywalker::core`。RAII 包装 Zephyr `k_spin_lock` / `k_spin_unlock`，不可拷贝与移动。仅用于极短的纯内存快照拷贝临界区，持锁期间禁止 I/O、休眠或回调。

### 4. `VehicleCalibration` 与 `activeCalibration()`

```cpp
inline constexpr const VehicleCalibration &activeCalibration() noexcept;
inline constexpr VehicleCalibration kActiveCalibration = activeCalibration();
constexpr bool VehicleCalibration::isValid() const;
```

头文件：[vehicle_calibration.hpp](../../include/robotics/vehicle/vehicle_calibration.hpp)、[active_vehicle.hpp](../../include/robotics/vehicle/active_vehicle.hpp)，命名空间 `skywalker::robotics::vehicle`。

| 组成部分 | 内容与编译期校验 |
| --- | --- |
| 选择机制 | 默认选中 `profiles::kSentryCalibration`；`CONFIG_SKYWALKER_VEHICLE_TEMPLATE=y` 切换至 `kTemplateCalibration`；自定义车型通过 `CONFIG_SKYWALKER_VEHICLE_PROFILE_HEADER` 提供 `profiles::kCustomCalibration`。 |
| `isValid()` | `active_vehicle.hpp` 以 `static_assert(kActiveCalibration.isValid())` 在编译期拦截零/负减速比、非法方向（非 ±1）、编码器零点 ≥ 8192、限位倒置、重复电机 ID 等结构错误。 |
| `ConfirmationFlags` | 包含 `connections`、`imu_mounting`、`vision_execute`、`power_model`、`shooter_constraints`。当前 `kSentryCalibration` 中前四项除 `power_model=false` 外均为 `true`；结构合法不替代实车台架确认。 |
| 子配置块 | `identity`、`gimbal`、`chassis`、`spin`、`big_yaw_heading`、`manual`、`imu`、`shooter`，以及按车型派生的各 `*_profile.hpp` 工厂函数。 |

### 5. `BoardIndicator` 与 `Diagnostics`（含 `SirinLink V2`）

两板应用均在 `init()` 启动 `Diagnostics` 与 `BoardIndicator`，在每周期末尾调用 `indicator_.update(reason, active, emergency_stop, error)` 驱动板载 WS2812 与无源蜂鸣器，并通过 `diagnostics_.publish(...)` 发布 `SirinLink V2` 变量目录。完整接口、队列规格与运行时模式切换见 [统一诊断、VOFA 与一致快照](telemetry.md) 与 [声光驱动模块](../modules/drivers/indicators.md)。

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

### 正式应用入口与 `PeriodicLoop`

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

- **状态生产时间**：`RunStatus::stamp` 由执行 owner 生产，`SnapshotCache<T>` 与 `InterBoardEndpoint` 仅交换值副本，读取或重发绝不延长生产数据寿命。
- **故障隔离**：电机反馈等待、用户主动停机与输入失效是独立状态；观察诊断时需同时核对来源年龄、反馈有效位、reason 与执行器状态。
- **历史入口说明**：`samples/robotics/vehicle_integration` 仅作历史参考，不再作为双主控正式构建或上车入口。

## 正文与源码

- [main() 与控制循环](../applications/main-loop-flow.md) · [双主控架构](../applications/dual-controller.md) · [模块集成](../applications/module-integration.md)
- [独立上车入口](../../samples/bringup/README.md) · [共享物理配置](../../config/vehicle/installed/README.md) · [多车型标定](../guides/vehicle-calibration.md)
- [云台应用](../../applications/sentry_gimbal/src/gimbal_app.hpp) · [底盘应用](../../applications/sentry_chassis/src/chassis_app.hpp) · [PeriodicLoop](../../include/core/periodic_loop.hpp) · [ScopedSpinLock](../../include/core/sync.hpp)
- [车型标定结构](../../include/robotics/vehicle/vehicle_calibration.hpp) · [当前车型选择](../../include/robotics/vehicle/active_vehicle.hpp)

[全部接口参考](README.md) · [文档同步清单](../maintenance.md)
