# 统一诊断、VOFA 与一致快照：接口与调用参考

> **定位**：提供实车统一诊断后端（VOFA / Log / Off / SirinLink V2，共享 UART7 921600 8N1 异步 DMA）、板载声光聚合 `BoardIndicator`，以及教学 `lib/vofa`、`Latest<T>`、`SnapshotCache<T>` 一致快照工具。  
> **头文件 / 命名空间**：`include/robotics/vehicle/{diagnostics,diagnostics_config,board_indicator,led_status}.hpp`（`skywalker::robotics::vehicle`）；`include/robotics/diagnostics/{sirin_link,sirin_link_catalog}.hpp`；`include/lib/vofa/vofa.h`；`include/latest.hpp`；`include/robotics/execution/snapshot_cache.hpp`（`skywalker::robotics`）。  
> **Kconfig / 线程边界**：`CONFIG_SKYWALKER_VEHICLE_DIAGNOSTICS=y`、`CONFIG_SKYWALKER_SIRIN_LINK=y`、`CONFIG_NOCACHE_MEMORY=y`（H7 必需）；`Diagnostics` 单线程提交，共享低优先级 `diagnostic_worker`（栈 2048 B、优先级 12）独占发送；`publish()` 可由控制线程直接调用；`SnapshotCache<T>` 禁止 ISR，`Latest<T>` 互斥锁禁止 ISR。  
> **核心单位与约定**：实车诊断口 `diagnostic-uart` 为 **UART7（PE8 TX / PE7 RX），921600 8N1**；拥塞时丢观测计数，绝不阻塞控制循环或改变运动授权。

## 诊断管线与运行时模式切换

```mermaid
flowchart LR
    Ctrl["控制/应用线程"] -->|"status() / gimbalResponse() / event()"| ModeGate{"当前 output_mode<br/>(Vofa / Log / Off / SirinLink)"}
    Ctrl -->|"publish(Variable, val, us)"| Sirin["SirinLink V2 引擎<br/>(目录订阅 + 参数)"]
    Ctrl -->|"update(reason, active, estop, err)"| Ind["BoardIndicator<br/>(StatusLed + StatusBuzzer)"]
    ModeGate -->|"Vofa / Log 帧"| DiagQ["diagnostic_queue<br/>(16 × 512 B)"]
    Sirin -->|"Telemetry 帧"| DiagQ
    Sirin -->|"HELLO/LIST/QOS 响应<br/>(0xA5 0x02 0x01)"| CtrlQ["control_queue<br/>(8 × 512 B 优先)"]
    CtrlQ --> Worker["diagnostic_worker<br/>(优先级 12, 2048 B)"]
    DiagQ --> Worker
    Worker -->|"copy → tx_buffer (512 B __nocache)"| Uart["UART7 921600 8N1<br/>Async DMA / 轮询回退"]
    Uart -->|"rx_buffers (2 × 256 B __nocache)"| Rx["diagnosticEvent()"]
    Rx -->|"ASCII: mode=... / period=..."| ModeGate
    Rx -->|"SirinLink 线帧"| Sirin
```

两板正式应用（`config/vehicle/installed/gimbal.conf` 与 `chassis.conf`）**均已默认启用** `CONFIG_SKYWALKER_VEHICLE_DIAGNOSTICS=y` 与 `CONFIG_SKYWALKER_SIRIN_LINK=y`（底盘额外选择 `CONFIG_SKYWALKER_SIRIN_LINK_CATALOG_CHASSIS=y`）。`base.conf` 关闭默认 console/shell/banner 与串口日志后台，由 `vehicle_diagnostic_backend` 统一接管 LOG/printk 文本，禁止对同一 UART 再调用 `vofa_init()`。

## 实车统一诊断 API

### 1. `Diagnostics` 构造、`start()`、`event()`、`status()`、`gimbalResponse()`

```cpp
explicit Diagnostics(DiagnosticLayout layout = DiagnosticLayout::Legacy);
int Diagnostics::start(const char *application, const char *role, const char *limits = "see application profile");
void Diagnostics::event(const char *step, int result);
void Diagnostics::status(const DiagnosticStatus &sample);
bool Diagnostics::gimbalResponse(const GimbalResponseStatus &sample);
```

头文件：[diagnostics.hpp](../../include/robotics/vehicle/diagnostics.hpp)，实现：[vehicle_diagnostics.cpp](../../lib/robotics/vehicle_diagnostics.cpp)。当 `CONFIG_SKYWALKER_VEHICLE_DIAGNOSTICS` 未开启时编译为空实现。

| 接口 | 含义与边界 |
| --- | --- |
| `Diagnostics(layout)` | `DiagnosticLayout::Legacy` 用于底盘与常规台架（19 通道基础帧或 49 通道扩展帧）；`DiagnosticLayout::GimbalResponse` 用于正式云台（32 通道 schema 113，132 B/帧）。 |
| `start()` | 启动初期调用一次，保存 `application` 指针（须为字面量或静态存储），Log 模式下打印版本、波特率（921600）、硬件/标定版本并提交初始状态；返回 `diagnostic_uart` 设备状态（`0` 或 `-ENODEV`），不代表业务外设就绪。 |
| `event()` | 记录初始化步骤与返回码；首次负错误保存在实例 `first_error_` 内供后续状态报告。Log 模式输出文本行，Vofa 模式经错误通道上报。 |
| `status()` | 仅 `Legacy` 布局生效；按当前周期（默认 20 ms）限频入队。VOFA 布局 1 输出 19 float（80 B，含拆分 16 位 seq/uptime/dropped；`valid=false` 时 `feedback=NaN`，未知 `age=-1`），`extended=true` 时追加 30 float 扩展（I19..I48，共 200 B）。Log 模式 1 Hz 输出且在 `reason` 变化时立即补发。 |
| `gimbalResponse()` | 仅 `GimbalResponse` 布局生效；打包 32 float（`I0=113`、I1..I6 序号/时间/丢包、I7 state、I8 error、I9..I29 信号、I30 `max_dt_us`、I31 `events` 位或）。**仅当本窗口实际消费并入队成功时返回 `true`**，节流或丢帧返回 `false` 以便调用方保留窗口累计事件。 |

### 2. `Diagnostics::publish()` 与 `SirinLink V2` 计数

```cpp
void Diagnostics::publish(skywalker::robotics::diagnostics::Variable variable, float value, std::uint64_t sample_time_us, bool valid = true);
void Diagnostics::publish(skywalker::robotics::diagnostics::Variable variable, std::int32_t value, std::uint64_t sample_time_us, bool valid = true);
void Diagnostics::publish(skywalker::robotics::diagnostics::Variable variable, std::uint32_t value, std::uint64_t sample_time_us, bool valid = true);
void Diagnostics::publish(skywalker::robotics::diagnostics::Variable variable, bool value, std::uint64_t sample_time_us, bool valid = true);
std::uint32_t Diagnostics::linkRxErrors() const;
std::uint32_t Diagnostics::linkTxDrops() const;
```

仅在 `CONFIG_SKYWALKER_SIRIN_LINK=y` 时提供。控制线程直接发布只读 `SOURCE V2` 目录变量（云台目录默认、底盘目录由 `CONFIG_SKYWALKER_SIRIN_LINK_CATALOG_CHASSIS=y` 切换），由内部 `SirinLink` 引擎按主机订阅频率推送。

- **双队列分级**：`control_queue`（深度 **8 × 512 B**）专供 SirinLink V2 响应帧（`wire==true` 且 `bytes[2..4] == {0xA5, 0x02, 0x01}`），防止高频遥测饿死 `HELLO`/`LIST`/`QOS`；`diagnostic_queue`（深度 **16 × 512 B**）承载常规 VOFA、Log 文本与 SirinLink 遥测。
- **异步 DMA 与 `__nocache`**：`SYS_INIT(initializeOutput, POST_KERNEL, 99)` 在支持异步 API 的串口启用 DMA，发送缓冲 `tx_buffer`（**512 B**，`alignas(32)`）与双交替接收缓冲 `rx_buffers`（**2 × 256 B**，`alignas(32)`）位于 `__nocache` 区；开启 `CONFIG_DCACHE` 时编译期强制断言 `CONFIG_NOCACHE_MEMORY=y`。若底层不支持异步发送（`-ENOSYS`/`-ENOTSUP`），自动退回 `uart_poll_out`。

### 3. 运行时 UART 模式与周期切换

上电默认常量位于 [diagnostics_config.hpp](../../include/robotics/vehicle/diagnostics_config.hpp)：`diagnostic_output = DiagnosticOutput::Vofa`、`diagnostic_baudrate = 921600`、`diagnostic_period_ms = 20`。运行期间主机无需重编译即可通过 UART7 RX 动态切换：

| 方式 | 指令 / 参数 | 生效语义与边界 |
| --- | --- | --- |
| ASCII 行命令（非 SirinLink 模式） | `mode=vofa` / `mode=log` / `mode=off` / `mode=sirinlink` / `mode=default` | 行尾 `\n`（忽略 `\r`）；允许整行前后空白，但 `=` 两侧不可有空格。切入 `sirinlink` 后同行剩余字节立即喂给 `SirinLink`；同步更新 SirinLink `CONFIG` 参数 0。 |
| ASCII 周期命令 | `period=5` .. `period=1000` | 单位 ms；低于 5 自动钳位到 5，大于 1000 或非法数字忽略；同步更新参数 1。 |
| SirinLink `CONFIG` 参数 | `index=0`（`diag.mode`）：`0=vofa`、`1=log`、`2=off`、`3=sirinlink` | 从 `3` 切离到其他模式时自动调用 `sirin_link.clearSubscriptions()` 清空订阅；`index=1`（`diag.period`）接受 `5..1000` ms。 |

### 4. `BoardIndicator`（声光聚合）

```cpp
void BoardIndicator::start(Diagnostics &diagnostics);
void BoardIndicator::update(DiagnosticReason reason, bool active, bool emergency_stop = false, int execution_error = 0);
void BoardIndicator::setBuzzerMuted(bool muted);
bool BoardIndicator::isBuzzerMuted() const;
led::StatusLed &BoardIndicator::led();
buzzer::StatusBuzzer &BoardIndicator::buzzer();
```

头文件：[board_indicator.hpp](../../include/robotics/vehicle/board_indicator.hpp)、[led_status.hpp](../../include/robotics/vehicle/led_status.hpp)。内部静态持有 `StatusLed` 与 `StatusBuzzer`，调用 `statusLedFor()` 与 `statusBuzzerFor()` 将 `DiagnosticReason`、`active`、`emergency_stop`、`execution_error` 分别映射为灯效与音型。

- **开机保护窗**：`start()` 记录设备启动事件后置位 450 ms 保护窗口（`kBootChimeGraceMs = 450`），窗口内仅 `BuzzerSignal::EStop` 与 `BuzzerSignal::InitFault` 可抢占开机音；普通状态在窗口结束后由后续 `update()` 生效。
- **静音控制**：`setBuzzerMuted(true)` 静音蜂鸣器但不影响 LED；完整声光状态映射见 [声光驱动模块](../modules/drivers/indicators.md)。

## 教学 VOFA 与一致快照接口

以下接口供独占串口/USB CDC 的独立教学样例或跨线程状态发布使用，队列与实车 `Diagnostics` 完全独立。

### 5. `vofa_init()` / `vofa_send()` / `vofa_set_handler()`

```cpp
int vofa_init(Vofa *vofa, const struct device *uart);
int vofa_send(Vofa *vofa, const float *data, uint8_t num);
int vofa_set_handler(Vofa *vofa, uint8_t *rx_buf, size_t rx_buf_size, vofa_cmd_handler on_cmd);
```

头文件：[vofa.h](../../include/lib/vofa/vofa.h)，开关 `CONFIG_SKYWALKER_LIB_VOFA`（依赖 `UART_INTERRUPT_DRIVEN`）。

| 接口 | 参数与边界 | 返回值与线程 |
| --- | --- | --- |
| `vofa_init()` | 静态零初始化 `Vofa` 与独占 IRQ/FIFO UART 或 USB CDC ACM；不等待 DTR。 | 线程调用一次；返回 `0`、`-EINVAL`、`-ENODEV` 或回调注册错误。 |
| `vofa_send()` | `num` 为 `1..19`（`VOFA_MAX_FLOATS=19`），非阻塞整帧拷入深度 `4`（`VOFA_TX_QUEUE_DEPTH`）队列。 | 线程或普通 ISR 可调用；队列满返回 `-ENOBUFS`，整帧丢弃。 |
| `vofa_set_handler()` | 静态 `rx_buf`（≥ 2 B）与 `void (*)(const char *key, float val)`；支持 LF/CRLF。 | 线程配置一次；回调运行于驱动上下文（可能 ISR），禁止阻塞。 |

### 6. `Latest<T>` 与 `SnapshotCache<T>`

```cpp
int Latest<T>::put(const T &value);
int Latest<T>::get(T &value);

int SnapshotCache<T>::publish(const T &value);
int SnapshotCache<T>::snapshot(T &out) const;
```

头文件：[latest.hpp](../../include/latest.hpp)、[snapshot_cache.hpp](../../include/robotics/execution/snapshot_cache.hpp)。两者均为非消费、值拷贝快照容器，读取绝不刷新内部生产时间戳。

| 对比项 | `Latest<T>` | `SnapshotCache<T>` |
| --- | --- | --- |
| 同步原语 | `k_mutex`（`K_NO_WAIT`） | `k_spinlock`（短临界区拷贝） |
| 首次写入前读取 | 返回 `0`（输出默认构造 `T{}`） | 返回 `-EAGAIN`，不修改 `out` |
| 锁竞争 / ISR | 锁忙返回 `-EAGAIN`；不可用于 ISR | 阻塞等待自旋锁；ISR 调用直接返回 `-EWOULDBLOCK` |
| 适用场景 | 较大对象线程间非阻塞最新值传递 | 执行状态、命令与跨模块一致快照发布 |

## 调用示例

### 实车诊断、SirinLink 发布与板载声光

```cpp
#include <core/clock.hpp>
#include <robotics/vehicle/board_indicator.hpp>
#include <robotics/vehicle/diagnostics.hpp>

using namespace skywalker::robotics::vehicle;

void initDiagnostics(Diagnostics &diag, BoardIndicator &indicator) {
    (void)diag.start("sentry_chassis", "chassis", "steer=0.8A; drive=0.5A");
    indicator.start(diag);
}

void reportCycle(Diagnostics &diag, BoardIndicator &indicator, float dt_us, bool active) {
    const auto now_us = skywalker::core::monotonicTimeUs();
    indicator.update(DiagnosticReason::Ready, active);
    diag.status({.reason = DiagnosticReason::Ready, .valid = true, .enabled = active, .dt_us = dt_us});
#if defined(CONFIG_SKYWALKER_SIRIN_LINK)
    diag.publish(skywalker::robotics::diagnostics::Variable::ChassisDtUs, dt_us, now_us);
#endif
}
```

### 教学样例独立使用 `lib/vofa`

```cpp
#include <lib/vofa/vofa.h>
#include <robotics/command/command_manager.hpp>

int telemetryLoop(const device *uart, const skywalker::robotics::CommandManager &manager) {
    static Vofa vofa{};
    const int init = vofa_init(&vofa, uart);
    if (init < 0) {
        return init;
    }
    skywalker::robotics::CommandSnapshot frame{};
    for (;;) {
        if (manager.snapshot(frame) == 0) {
            const auto &c = frame.decision.command;
            const float values[] = {c.chassis.vx_m_s, c.chassis.vy_m_s, c.chassis.wz_rad_s,
                                    c.gimbal.yaw_rate_rad_s, float(frame.decision.error)};
            (void)vofa_send(&vofa, values, 5);
        }
        k_sleep(K_MSEC(20));
    }
}
```

## 使用边界

- 32 位序号、毫秒时间或位掩码不要直接压进单个 float，应拆分为低/高 16 位（`Diagnostics` 内部已按此规范拆分）。
- `gimbalResponse()` 输出的 32 通道 schema 113 与 `Legacy` 19/49 通道布局互不兼容，主机侧须按 `I0` 布局号区分。
- 诊断发生硬故障时不会同步阻塞写串口，主机须基于单调时间戳判断停流，不可把最后一帧当成持续有效。

## 正文与源码

- [统一诊断实现](../../lib/robotics/vehicle_diagnostics.cpp) · [诊断接口](../../include/robotics/vehicle/diagnostics.hpp) · [诊断默认配置](../../include/robotics/vehicle/diagnostics_config.hpp)
- [SirinLink V2 引擎](../../include/robotics/diagnostics/sirin_link.hpp) · [变量目录](../../include/robotics/diagnostics/sirin_link_catalog.hpp) · [BoardIndicator](../../include/robotics/vehicle/board_indicator.hpp)
- [云台双轴响应 VOFA 通道说明](../dev/云台双轴响应VOFA通道说明.md) · [声光驱动模块](../modules/drivers/indicators.md) · [调试指南](../guides/debugging.md)
- [vofa.h](../../include/lib/vofa/vofa.h) · [latest.hpp](../../include/latest.hpp) · [snapshot_cache.hpp](../../include/robotics/execution/snapshot_cache.hpp) · [共享资源配置](../../config/vehicle/installed/README.md)

[全部接口参考](README.md) · [文档同步清单](../maintenance.md)
