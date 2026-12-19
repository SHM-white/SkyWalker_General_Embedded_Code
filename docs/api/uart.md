# 异步 UART 与 DMA：接口与调用参考

> **定位**：面向实时通信线程的有界串口传输层，优先使用 Zephyr Async UART + 双缓冲 `__nocache` DMA，在 USB CDC ACM 或无 DMA 串口上自动回退为中断驱动 FIFO 模式并保持完全一致的公共接口。  
> **头文件 / 命名空间**：`include/communication/async_uart.hpp` · `skywalker::communication`  
> **Kconfig / 线程边界**：`CONFIG_SKYWALKER_LIB_COMMUNICATION` + `CONFIG_SKYWALKER_UART_TRANSPORT`（选择 `UART_ASYNC_API`；开启 DCACHE 时编译期强制要求 `CONFIG_NOCACHE_MEMORY`）；每个串口设备仅允许一个 `AsyncUart` 实例且由单一通信线程调用 `init()` / `service()` / `read()` / `send()`。  
> **核心单位与约定**：时间戳单位为 **ms**（`k_uptime_get()`）；单块最大 `64 B`、内部队列深度 `8` 块、单次发送上限 `256 B`；断流或队列溢出递增 `generation`，读端收到 `-EOVERFLOW` 必须丢弃上层半帧。

**接入状态：已有代码。** 已全面用于 DR16 遥控、裁判串口、视觉 USB CDC ACM、导航串口、DM-IMU RS485 与板间 UART/RS485 传输。

## 职责与关联

`AsyncUart` 封装串口底层 I/O 差异：在具备 DMA 通道的硬件 USART 上使用双 128 B RX 缓冲与整批 256 B TX 缓冲；当底层驱动不支持异步 API（`uart_callback_set()` 或 `uart_rx_enable()` 返回 `-ENOSYS` / `-ENOTSUP`，典型如 `cdc_acm_uart0` USB CDC ACM 或无 DMA 的 UART）时，通过内部 `enterIrqMode()` 无缝切入中断驱动 FIFO 收发模式。它不解析任何业务协议，也不判定业务在线。

输入 / 依赖：[板级：MC02 / RoboMaster Type-C](boards.md)

消费者：[IMU：独立采集、姿态与加热](imu.md)、[DR16 遥控输入](remote.md)、[裁判许可与功率预算](referee.md)、[双主控板间通信](interboard.md)、[视觉链路与 AB 协议](vision.md)

## DMA 异步路径与自动 IRQ FIFO 回退

```mermaid
flowchart TD
    A["AsyncUart::init()"] --> B["uart_callback_set() + startRx()"]
    B -->|"返回 0: 异步 DMA 模式"| C["双 128B __nocache RX 缓冲<br/>UART_RX_RDY 分片入队"]
    B -->|"返回 -ENOSYS / -ENOTSUP"| D["自动调用 enterIrqMode()<br/>(USB CDC ACM / 无 DMA UART)"]
    D --> E["uart_irq_callback_user_data_set()<br/>开启 RX IRQ, 关闭 TX IRQ"]
    E --> F["drainIrq(): uart_fifo_read() 入队<br/>fillIrq(): uart_fifo_fill() 发完关 TX IRQ"]
    C --> G["有界 k_msgq (8 x RxChunk, 每块 ≤64B)<br/>满队列/断流递增 generation_"]
    F --> G
    G --> H{"read(RxChunk)"}
    H -->|"generation 变化"| I["返回 -EOVERFLOW<br/>调用方必须 discardPartial()"]
    H -->|"同代次有效块"| J["返回 0 + 原始 timestamp_ms"]
```

## 接口契约

### 1. `AsyncUart()` 与 `DmaBuffers`

```cpp
struct AsyncUart::DmaBuffers {
    alignas(32) std::uint8_t rx[2][128];
    alignas(32) std::uint8_t tx[256];
};

AsyncUart::AsyncUart(const device *uart, AsyncUart::DmaBuffers &buffers);
```

绑定独占串口与外部实例专属缓冲区；构造不执行任何驱动调用。`DmaBuffers` 须以静态存储加 `__nocache` 属性声明，且不带初始化器（`__nocache` 段可能为 `NOLOAD`）。即便底层自动回退到 IRQ 模式，发送缓冲 `dma_.tx` 仍用于保存整批发送副本。

| 参数 | 含义与边界 |
| --- | --- |
| `uart` | 独占的 Zephyr UART 或 USB CDC ACM 设备（不得与 console、VOFA、诊断串口复用） |
| `buffers` | 每实例独立、静态存活的 `__nocache DmaBuffers`；仅将缓冲区置于 nocache 段 |

**返回 / 输出：** 构造不可拷贝的 `AsyncUart` 实例。

**线程 / 时序：** 对象与 `buffers` 必须存活至系统重启（含初始化出错后）；无 `stop()` 或热切换设备能力。

**错误 / 边界：** 构造不校验设备指针；实际就绪与模式选择在 `init()` 执行。

### 2. `init()`

```cpp
int AsyncUart::init();
```

初始化内部 8 槽 `k_msgq`，优先注册异步 UART 回调并调用 `uart_rx_enable(..., 1000 μs)`。若 `uart_callback_set()` 或 `uart_rx_enable()` 返回 `-ENOSYS` 或 `-ENOTSUP`，自动调用内部 `enterIrqMode()` 注册 `uart_irq_callback_user_data_set()`、禁用 TX 中断并启用 RX 中断，对上层透明。

**返回 / 输出：** `0` 表示 RX 已启用（DMA 异步或 IRQ FIFO 模式）；负 errno 为设备未就绪或驱动错误。

**线程 / 时序：** 仅由唯一通信线程调用；不可在 ISR 调用。

**错误 / 边界：** 空指针或 `!device_is_ready()` 返回 `-ENODEV`；重复调用返回 `-EALREADY`。若异步回调已注册成功但首次 `startRx()` 失败（非 `-ENOSYS`/`-ENOTSUP`），后续应通过 `service()` 自动重试而不再调用 `init()`。

### 3. `service()`

```cpp
int AsyncUart::service(std::uint64_t now_ms);
```

按当前单调时间（ms）推进接收恢复与发送超时处理：
- **DMA 异步模式**：若 `txBusy()` 超过 `tx_deadline_ms_` 则调用 `uart_tx_abort()`（等待 `UART_TX_ABORTED` 回调释放 `dma_.tx` 并将 `txError()` 置为 `-ECANCELED`）；若 RX 因错误进入禁用态则每 `100 ms` 重试 `startRx()`。
- **IRQ FIFO 模式**：RX/TX FIFO 均仅在驱动中断回调中访问（满足 Zephyr USB CDC ACM 对回调上下文的约束）；`service()` 检查 `txBusy()` 是否超时，超时时关闭 TX 中断、置 `txError() = -ETIMEDOUT` 并释放 `txBusy()`，防止主机断开或 FIFO 满时永久锁死发送通道。

| 参数 | 含义与边界 |
| --- | --- |
| `now_ms` | 本机单调毫秒时间（如 `k_uptime_get()`） |

**返回 / 输出：** `0` 当前 RX 可服务；`-EAGAIN` 处于 100 ms RX 重试退避期；其他负值为驱动错误。

**线程 / 时序：** 唯一通信线程每周期调用（即使无字节或处于故障状态）。

**错误 / 边界：** 尚未 `init()` 返回 `-EACCES`。

### 4. `read()`

```cpp
int AsyncUart::read(AsyncUart::RxChunk &out);
```

非阻塞读取一块最多 64 字节的数据及其回调入队时的原始 `timestamp_ms` 与 `generation`。每当异步 RX 停止/禁用或内部 8 槽队列满丢块时，`generation_` 自动递增；`read()` 检测到代次变化时先同步 `observed_generation_` 并返回 `-EOVERFLOW`，随后跳过所有旧代次残留块。

| 参数 | 含义与边界 |
| --- | --- |
| `out` | `RxChunk{bytes[64], size, timestamp_ms, generation}` |

**返回 / 输出：** `0` 取得有效块；`-EAGAIN` 队列为空；`-EOVERFLOW` 发生断流或溢出；`-EACCES` 未初始化。

**线程 / 时序：** 与 `service()` 同属唯一通信线程；解析器须使用 `out.timestamp_ms` 而非当前读取时刻。

**错误 / 边界：** 收到 `-EOVERFLOW` 时调用方**必须**立即丢弃上层协议解析器半帧（`discardPartial()`），严禁将溢出前后字节拼接成帧。

### 5. `send()`

```cpp
int AsyncUart::send(const std::uint8_t *bytes, std::size_t size, std::uint32_t timeout_ms = 20);
```

单批次非阻塞发送：将全部字节复制到实例 `dma_.tx` 后启动发送（DMA 模式调用 `uart_tx()`；IRQ 模式在 `irq_tx_lock_` 下装载发送长度并调用 `uart_irq_tx_enable()`，由 `fillIrq()` 经 `uart_fifo_fill()` 逐步写入并在发完或出错时关闭 TX 中断）。返回 `0` 后调用方可立即复用原 `bytes` 缓冲。

| 参数 | 含义与边界 |
| --- | --- |
| `bytes` | 非空发送数据指针 |
| `size` | 有效范围 `1–256` 字节 |
| `timeout_ms` | 整批发送超时期限，`1–1000 ms`，默认 `20 ms` |

**返回 / 输出：** `0` 表示驱动已接受该批次；不代表远端已接收或解析。

**线程 / 时序：** 唯一通信线程调用；同一时刻仅允许一个在途发送批次，忙时应丢弃/延后旧状态而不积压控制队列。

**错误 / 边界：** 未初始化、空指针、长度或超时越界返回 `-EINVAL`；上一批未完成返回 `-EAGAIN`；其他负值透传底层驱动错误。

### 6. `txBusy()` / `txError()` / `droppedChunks()`

```cpp
bool AsyncUart::txBusy() const;
int AsyncUart::txError() const;
atomic_val_t AsyncUart::droppedChunks() const;
```

原子读取发送占用状态、最近一次发送结果以及累计队列溢出丢块数，用于通信诊断。

**返回 / 输出：** `txError()` 在 `txBusy()` 变为 `false` 后稳定（DMA 中止为 `-ECANCELED`，IRQ 超时为 `-ETIMEDOUT`，IRQ 写入失败为驱动错误或 `-EIO`）。

**线程 / 时序：** 原子读取，支持跨线程观测；但串口 I/O 仍由唯一通信线程驱动。

**错误 / 边界：** `txError() == 0` 或 `droppedChunks() == 0` 仅说明本地串口层无错误，不证明远端设备在线。

## 调用示例

### 通信线程驱动 `AsyncUart` 与半帧重置

```cpp
#include <communication/async_uart.hpp>
#include <communication/remote/remote_service.hpp>
#include <zephyr/kernel.h>

using namespace skywalker::communication;

static AsyncUart::DmaBuffers dma __nocache;
static AsyncUart uart(DEVICE_DT_GET(DT_ALIAS(remote_uart)), dma);
static RemoteService parser({}, {});

void communicationTask() {
    (void)uart.init();
    for (;;) {
        const auto now = static_cast<std::uint64_t>(k_uptime_get());
        int ret = uart.service(now);
        if (ret == -EACCES)
            ret = uart.init();
        if (ret == 0) {
            AsyncUart::RxChunk chunk{};
            for (unsigned budget = 0; budget < 8; ++budget) {
                const int rr = uart.read(chunk);
                if (rr == -EOVERFLOW) {
                    parser.discardPartial();
                    continue;
                }
                if (rr != 0)
                    break;
                (void)parser.processBytes(chunk.bytes, chunk.size, chunk.timestamp_ms);
            }
        }
        (void)parser.processBytes(nullptr, 0, now);
        k_sleep(K_MSEC(1));
    }
}
```

上车工程通常直接使用 `RemoteReceiver` / `RefereeReceiver` / `VisionReceiver` / `InterBoardEndpoint`，无需另建第二个 `AsyncUart` 实例。

## 调用顺序

1. 静态声明 `__nocache AsyncUart::DmaBuffers` 与独占串口的 `AsyncUart`。
2. 在唯一通信线程调用一次 `init()`（自动判定 DMA 异步或 IRQ FIFO 模式）。
3. 周期执行 `service(now_ms)` → 循环 `read()`（按有界预算，遇 `-EOVERFLOW` 调 `discardPartial()`）→ 零长度推进解析超时 → 按需 `send()`。

## 配置与使用边界

| 配置项 | 作用与前提 |
| --- | --- |
| `CONFIG_SKYWALKER_UART_TRANSPORT` | 启用 `AsyncUart`，自动选择 `CONFIG_UART_ASYNC_API` |
| `CONFIG_NOCACHE_MEMORY` | 当 `CONFIG_DCACHE=y`（如 STM32H7）时源码 `static_assert` 强制要求启用 |
| USB CDC ACM 回退 | 开启 `CONFIG_USB_DEVICE_STACK_NEXT` + `CONFIG_CDC_ACM_SERIAL_INITIALIZE_AT_BOOT` 后，对 `cdc_acm_uart0` 自动进入 `enterIrqMode()`，无需 DMA 通道 |
| 时间单位换算 | `AsyncUart` 使用 ms；`VisionLink` 等 μs 解析器传入时需乘以 `1000` |

- 禁止将同一串口同时交给 `AsyncUart` 与 console / shell / VOFA。
- IRQ 模式下 `fillIrq()` 发完立即关闭 TX 中断，避免 USB CDC ACM 在协同系统工作队列上持续重提交空闲回调饿死控制线程。
- STM32H7 上仅 `alignas(32)` 无法保证 DMA 缓存一致性，必须将 `DmaBuffers` 放在 `__nocache` 段。

## 正文与源码

- [UART DMA 配置指引](../guides/uart-dma.md) · [通信模块架构](../modules/communication/communication.md)
- [async_uart.hpp](../../include/communication/async_uart.hpp) · [async_uart.cpp](../../lib/communication/async_uart.cpp)

[全部接口参考](README.md) · [文档同步清单](../maintenance.md)
