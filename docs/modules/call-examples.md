# 封装模块调用示例

> **定位**：汇总 SkyWalker 各公开封装模块（电机、控制器、IMU、通信接收器、板间端点、命令服务、机构执行器与周期调度/指示器）的现行 C++20 标准调用模板与对象生命周期约束。  
> **权威源码**：[Motor / CanBus](../../include/drivers/motor/can_bus.hpp) · [ImuReceiver](../../include/drivers/imu/imu_receiver.hpp) · [RemoteReceiver](../../include/communication/remote/remote_receiver.hpp) · [RefereeReceiver](../../include/communication/referee/referee_receiver.hpp) · [NavigationReceiver](../../include/communication/navigation/navigation_receiver.hpp) · [InterBoardEndpoint](../../include/communication/interboard/interboard_endpoint.hpp) · [VisionReceiver](../../include/communication/vision/vision_receiver.hpp) · [PeriodicLoop](../../include/core/periodic_loop.hpp) · [BoardIndicator](../../include/robotics/vehicle/board_indicator.hpp)  
> **线程 / 周期 / 协议速率**：所有对象及其 `__nocache` DMA 缓冲均须静态构造并存活至重启；后台工作线程按 500 µs–10 ms 异步生产快照，主控制线程通过 `PeriodicLoop`（云台 1 ms / 底盘 2 ms）驱动同步闭环。  
> **核心不变量**：严格遵守“静态构造 → 装配注册 → 启动后台与总线 → 执行器 `begin()` → 周期循环（先采样再计时 → 更新暂存 → 每条 CAN 提交一次 → 遥测与指示）”的顺序；不得在 ISR 调用任何线程上下文 API。

## 标准对象生命周期与周期调度模板

```mermaid
flowchart TD
    S1["1. 静态对象与存储声明<br/>• Motor / CanBus / Group / 控制器 / 执行器<br/>• 接收器 / Endpoint / CommandManager<br/>• AsyncUart::DmaBuffers __nocache (不写初始化器)"] --> S2["2. 启动前装配与绑定 (单线程顺序执行)<br/>• referee.setFrameHandler() / referee_source.setFrameHandler()<br/>• commands.registerSource() & bindPermissions()<br/>• bus.attach(motors...)"]
    S2 --> S3["3. 启动后台线程与物理总线<br/>• diagnostics.start() & indicator.start()<br/>• endpoint.start() / commands.start() / imu.start() / referee.start()<br/>• bus.start()"]
    S3 --> S4["4. 配置控制器与机构执行器<br/>• VelocityMotor/PositionMotor::configure()<br/>• gimbal.begin() / shooter.begin() / chassis.begin() / big_yaw.begin()<br/>• regulator_enable(power1) (确认接线后)"]
    S4 --> Loop

    subgraph Loop["5. PeriodicLoop 主控制循环 (云台 1 ms / 底盘 2 ms)"]
        L1["acquireSnapshots()<br/>先一次性采样 IMU / CAN / Endpoint / Remote 快照<br/>(确保更高优先级中断时间戳不超前于本拍 now_us)"] --> L2["tick = loop.beginCycle(max_cycle_us)<br/>计算单调时间与 dt_valid"]
        L2 --> L3["策略与执行 update()<br/>• setOperatorGate() / setPlantState()<br/>• 分配器 / 执行器暂存 Motor 目标<br/>• 向 InterBoardEndpoint 提交发送值"]
        L3 --> L4["集中总线提交<br/>每条物理 CanBus 仅调用一次 commit()"]
        L4 --> L5["状态上报与指示<br/>• endpoint.setStatus() / setMotorStatus()<br/>• indicator.update() & diagnostics 发布<br/>• loop.sleepUntilNext()"]
        L5 --> L1
    end
```

## 1. `Motor`、`Group`、`CanBus`

先用合法配置构造全部 `Motor`，经 `bus.attach()` 绑定后再 `bus.start()`。`Group` 仅提供批量 `enable()` / `disable()` 与在线统计，不要求成员同时在线。

```cpp
if (run_requested) {
    const int enabled = axes.enable();
    const int first = left.setCurrent(left_current_a);
    const int second = right.setCurrent(right_current_a);
    // 分别记录调用错误，继续处理其他成员
    (void)enabled; (void)first; (void)second;
} else {
    axes.disable();
}
const auto publication = bus.commit();
const auto counts = axes.status();
```

`enable()` / setter 返回 `0` 表示意图或合法目标已保存，不代表机械已动作；单轴掉线或恢复期不拒绝合法目标，底层驱动独立重试。

## 2. `VelocityMotor` 与 `PositionMotor`

在 `bus.attach()` 与 `bus.start()` 完成后执行 `configure()`，随后每周期持续调用 `update()`，无需外部 `ready` 门控。

```cpp
if (run_requested) {
    (void)drive.enable();
    const int accepted = axis.update(target_rad_s, dt_s);
    (void)accepted;
} else {
    (void)drive.disable();
}
const auto publication = bus.commit();
const auto telemetry = axis.telemetry();
// 通过 telemetry.target_sequence / output_valid / issue 区分等待期与有效暂存
```

电机离线等待期间 `update()` 返回 `0` 且 `output_valid = false`；恢复首拍自动按当前反馈重建历史。完整位置参考与外置陀螺速度环用法见[电机控制文档](control/motor-control.md)。

## 3. `ImuReceiver`

`ImuReceiver` 独占其 `ImuSource`（以及可选的 `ImuHeater`）的采集与更新责任；`start()` 后禁止其他线程再调用 `source.init()` / `service()` 或 `heater.update()`。

```cpp
#include <drivers/imu/imu_receiver.hpp>

static skywalker::imu::ImuReceiver imu_rx(
    source, {.poll_interval_us = 500, .priority = 2}, &heater);

int startImu() {
    return imu_rx.start();
}

void consumeImu() {
    const auto snap = imu_rx.snapshot(); // 非阻塞拷贝，不触发总线 I/O
    if (snap.fresh_mask & skywalker::imu::Orientation) {
        const auto q = snap.sample.orientation.value;
        // 携带 snap.sample.orientation.stamp 一并交给下游
        (void)q;
    }
    const auto st = imu_rx.status();
    (void)st; // init_error / service_error / heater_error 独立观测
}
```

完整 BMI088 + EKF 与 DM-IMU 示例见[IMU 文档](drivers/imu.md)与[双 IMU 样例](../../samples/imu/dual_imu/README.md)。

## 4. `RemoteReceiver`

`RemoteReceiver` 内部拥有 `AsyncUart` 与 `RemoteService`；每个消费线程持有自己的零初始化 `Snapshot`，争锁返回 `-EAGAIN` 时保留上一副本但仍按当前时钟校验 `online`。

```cpp
#include <communication/remote/remote_receiver.hpp>
#include <robotics/command/rc_control_adapter.hpp>

static skywalker::communication::AsyncUart::DmaBuffers remote_dma __nocache;
static skywalker::communication::RemoteReceiver remote(
    DEVICE_DT_GET(DT_ALIAS(remote_uart)), remote_dma,
    skywalker::robotics::defaultRemoteReceiverConfig());
static skywalker::communication::RemoteReceiver::Snapshot remote_snap{};

int startRemote() {
    return remote.start();
}

void controlTick(std::uint64_t now_ms) {
    (void)remote.snapshot(remote_snap);
    if (remote_snap.remote.online &&
        skywalker::robotics::isFresh(remote_snap.remote.stamp, now_ms, 100)) {
        // 消费本帧并保留 remote_snap.remote.stamp
    } else {
        // 撤销依赖遥控的手动命令，绝不刷新旧时间戳
    }
}
```

## 5. `RefereeReceiver`

`RefereeReceiver` 内置独立后台接收线程（1 ms 周期），支持在 `start()` 前绑定原始帧回调 `setFrameHandler()`（例如底盘端直接把完整裁判帧交由板间端点转发给云台）。读取状态统一走 `snapshot()`，**不再需要外部手动轮询**。

```cpp
#include <communication/referee/referee_receiver.hpp>
#include <core/clock.hpp>

static skywalker::communication::AsyncUart::DmaBuffers referee_dma __nocache;
static skywalker::communication::RefereeReceiver referee(
    DEVICE_DT_GET(DT_ALIAS(referee_uart)), referee_dma);

int startReferee(skywalker::communication::InterBoardEndpoint &link) {
    int ret = referee.setFrameHandler(
        [](const std::uint8_t *bytes, std::size_t size, void *ctx) {
            auto &ep = *static_cast<skywalker::communication::InterBoardEndpoint *>(ctx);
            (void)ep.submitRefereeFrame(bytes, size, skywalker::core::monotonicTimeUs() / 1000);
        },
        &link);
    if (ret == 0)
        ret = referee.start();
    return ret;
}

void consumeReferee() {
    const auto snap = referee.snapshot(); // 读时自动复核 online 超时
    if (snap.referee.online) {
        // 按各字段自身 stamp 校验权限与功率新鲜度
    }
}
```

## 6. `NavigationReceiver`

云台端在 `USART1`（921600 8N1）运行 `NavigationReceiver`，后台接收 9 字节 `AA 06` 导航速度帧，并允许线程安全地向导航上位机非阻塞转发裁判原始帧：

```cpp
#include <communication/navigation/navigation_receiver.hpp>

static skywalker::communication::AsyncUart::DmaBuffers nav_dma __nocache;
static skywalker::communication::navigation::NavigationReceiver nav(
    DEVICE_DT_GET(DT_ALIAS(navigation_uart)), nav_dma);

int startNav() {
    return nav.start();
}

void forwardRefereeToNav(const std::uint8_t *bytes, std::size_t size) {
    (void)nav.forwardRefereeFrame(bytes, size); // 8 项有界队列，300 ms 过期丢弃
}
```

## 7. `InterBoardEndpoint`

正式应用调用 `start()` 启动独立板间工作线程（栈 4096B、优先级 6、`poll_period_ms = 1`），主控线程仅调用短锁 `submit*()` / `set*()` 与 `snapshot()`；确定性单元测试则跳过 `start()` 改由单一线程手动步进 `poll(now_ms)`（两种模式互斥）。

```cpp
#include <communication/interboard/configured_interboard_transport.hpp>
#include <communication/interboard/interboard_endpoint.hpp>

using namespace skywalker;

static communication::AsyncUart::DmaBuffers link_dma __nocache;
static communication::ConfiguredInterBoardTransport transport(
    {.kind = communication::InterBoardTransportKind::Uart,
     .uart = DEVICE_DT_GET(DT_ALIAS(interboard_uart))},
    &link_dma);
static communication::InterBoardEndpoint endpoint(
    transport,
    {.role = robotics::BoardRole::GimbalController,
     .control_period_ms = 2,
     .imu_period_ms = 2});

int startInterboard() {
    return endpoint.start();
}

void publishGimbalOutputs(const robotics::ChassisCommand &wheel_cmd,
                          const robotics::BigYawRequest &big_req,
                          const robotics::GimbalImuYaw &heading_sample,
                          const robotics::RunStatus &status,
                          std::uint32_t online_mask) {
    endpoint.submitGimbalImuYaw(heading_sample);
    endpoint.submitBigYaw(big_req);
    endpoint.submit(wheel_cmd);
    endpoint.setMotorStatus(robotics::kGimbalMotorMask, online_mask);
    endpoint.setStatus(status);
}

communication::InterBoardEndpoint::Snapshot readPeer() {
    return endpoint.snapshot(); // 后台线程模式下自动复核心跳与各字段年龄
}
```

底盘端把 `role` 设为 `BoardRole::ChassisController`，调用 `setReferee()`、`setBigYawFeedback()`、`setStatus()` 与 `setMotorStatus()`。三种传输后端选型见[板间传输层](communication/interboard-transports.md)。

## 8. `VisionReceiver`

`VisionReceiver` 组合 `AsyncUart`（USB CDC ACM 自动切 IRQ 回退）、`VisionLink` 与 `AbProtocol`。启用反馈上行时，须保留姿态与陀螺的原始采集时间戳并确保 `reference` 与协议配置一致。

```cpp
#include <communication/vision/ab_protocol.hpp>
#include <communication/vision/vision_receiver.hpp>

namespace vision = skywalker::communication::vision;

static skywalker::communication::AsyncUart::DmaBuffers vision_dma __nocache;
static vision::AbProtocol vision_protocol({
    .command_reference = {3, 1},
    .allow_unknown_ballistics = true,
});
static vision::VisionReceiver vision_rx(
    DEVICE_DT_GET(DT_ALIAS(vision_uart)), vision_dma, vision_protocol,
    {.feedback_period_us = 2000});

int startVision() {
    return vision_rx.start();
}

void visionTick(const vision::Feedback &feedback) {
    (void)vision_rx.setFeedback(feedback);
    const auto snap = vision_rx.snapshot();
    if (snap.link.aim_fresh && snap.link.aim.value.control_requested) {
        const auto &aim = snap.link.aim.value;
        (void)aim; // 携带 snap.link.aim.stamp 进入仲裁与外推
    }
}
```

## 9. `CommandManager` 与 `CommandArbiter`

`CommandManager` 通过 `registerSource()` / `bindPermissions()` 装配来源并在 `start()` 后由后台线程自动仲裁；执行线程通过 `setOperatorGate()` 推送解锁门控与档位选择并核对返回的 `revision`，再读取 `snapshot()` 或 `current()`。完整接入与同步 `CommandArbiter` 示例见[命令来源与后台仲裁服务](robotics/command-service.md)。

## 10. `GimbalAxis`、`SwerveChassis` 与 `ChassisPowerLimiter`

单轴云台与纯计算底盘封装均不拥有 CAN 总线，由应用或上层执行器负责使能与总线提交：

```cpp
// GimbalAxis：按运行意图启停与更新，再集中提交每条 CAN
if (run_requested) {
    (void)group.enable();
    const int yr = yaw.updateRate(yaw_rate_rad_s, dt_s);
    const int pr = pitch.updateRate(pitch_rate_rad_s, dt_s);
    (void)yr; (void)pr;
} else {
    group.disable();
}
(void)yaw_bus.commit();
(void)pitch_bus.commit();
```

```cpp
// SwerveChassis + ChassisPowerLimiter：validate 后每拍解算并缩放 effort
skywalker::robotics::SwerveChassis chassis(chassis_config);
skywalker::robotics::ChassisPowerLimiter limiter{};
int ret = chassis.validate();

skywalker::robotics::ChassisOutput output{};
skywalker::robotics::ChassisPowerDecision power{};
if (ret == 0)
    ret = chassis.step(command, feedback, dt_s, output);
if (ret == 0)
    ret = limiter.step({measured_power_w, referee_limit_w, buffer_energy_j}, dt_s, power);
// 硬件适配器按 power.effort_scale 缩放并 stage()，最后每条 CAN commit() 一次
```

## 11. `PeriodicLoop` 与 `BoardIndicator`

正式应用统一使用 `core::PeriodicLoop` 实现抗漂移绝对节拍调度，并用 `BoardIndicator` 同步驱动板载 WS2812 状态灯与蜂鸣器：

```cpp
#include <core/periodic_loop.hpp>
#include <robotics/vehicle/board_indicator.hpp>

static skywalker::robotics::vehicle::Diagnostics diagnostics{};
static skywalker::robotics::vehicle::BoardIndicator indicator{};

void runLoop() {
    diagnostics.start("my_app", "gimbal");
    indicator.start(diagnostics);

    skywalker::core::PeriodicLoop loop(1000); // 1 ms (1 kHz)
    for (;;) {
        // 1. 先采集全部输入快照，再调用 beginCycle()
        const auto tick = loop.beginCycle(20000);
        // 2. 执行控制更新与 CAN commit()
        // 3. 按本拍诊断原因更新 LED 与蜂鸣器（含 450 ms 开机提示宽限）
        indicator.update(skywalker::robotics::vehicle::DiagnosticReason::Ready,
                         /*active=*/true, /*emergency_stop=*/false, /*execution_error=*/0);
        (void)tick;
        loop.sleepUntilNext();
    }
}
```

[通信层总览](communication/communication.md) · [机器人层总览](robotics/robotics.md) · [机构执行器](robotics/executors.md) · [电机控制](control/motor-control.md) · [双主控主循环](../applications/main-loop-flow.md) · [API 索引](../api/README.md)
