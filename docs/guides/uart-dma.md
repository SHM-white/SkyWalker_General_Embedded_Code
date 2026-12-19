# STM32 UART DMA 的 nocache 报错：原因、修复与排查

> **定位**：解释 STM32H7 开启 D-Cache 后 `uart_stm32` 返回 `-EFAULT` 的根因，并给出 `AsyncUart::DmaBuffers` 与诊断 UART DMA 缓冲区的规范用法与链接校验方法。  
> **权威源码 / 配置**：[AsyncUart](../../include/communication/async_uart.hpp) · [async_uart.cpp](../../lib/communication/async_uart.cpp) · [vehicle_diagnostics.cpp](../../lib/robotics/vehicle_diagnostics.cpp) · [common.overlay](../../config/vehicle/installed/common.overlay)  
> **核心参数 / 不变量**：启用 `CONFIG_DCACHE=y` 时必须同时开启 `CONFIG_NOCACHE_MEMORY=y`（编译期 `static_assert` 强制校验）；每路 `AsyncUart` 必须独占一份 `static AsyncUart::DmaBuffers ... __nocache`（`rx[2][128]` + `tx[256]`，32 B 对齐，不加 `{}` 初始化），不得跨串口共享。

## 1. 报错日志与驱动校验点

在 STM32H7（如 MC02 / STM32H723）上，如果将普通内存传给 Zephyr `uart_stm32` 异步 API，驱动会在 DMA 启动前直接拒绝并输出：

```text
<err> uart_stm32: Rx buffer should be placed in a nocache memory region
```

这是**内存区域配置错误**，说明此次 DMA 接收或发送根本尚未启动，并非线路干扰或遥控器未配对。本地驱动 `zephyr/drivers/serial/uart_stm32.c` 在三个入口调用 `stm32_buf_in_nocache()` 检查整段缓冲区地址范围：

| 驱动入口 | 用途 | 校验失败行为 |
| --- | --- | --- |
| `uart_rx_enable()` | 启动接收并提交首个 RX 缓冲 | 打印 RX nocache 错误，返回 `-EFAULT` |
| `uart_rx_buf_rsp()` | 在 `UART_RX_BUF_REQUEST` 回调中续接下一 RX 缓冲 | 打印 RX nocache 错误，返回 `-EFAULT` |
| `uart_tx()` | 提交异步 DMA 发送缓冲 | 打印 TX nocache 错误，返回 `-EFAULT` |

> 注意区分三个常见负错误码：`-EFAULT` 是缓冲区未落在 `.nocache` 区域；`-ENODEV` 多见于设备未就绪或缺少 RX DMA 通道；`-EBUSY` 表示接收已处于开启状态。另注意 `RemoteReceiver::snapshot()` 返回 `0` 仅表示快照拷贝成功，是否收到有效遥控帧要看 `remote.online` 与 `remote.stamp.valid`。

## 2. D-Cache vs `__nocache` 通路与双缓冲轮转

CPU 开启数据缓存（D-Cache）后，CPU 读写默认先经过缓存，而 DMA 控制器经独立总线直接访问 SRAM，不会自动同步 CPU 缓存：RX 时 CPU 可能读到缓存里的旧字节，TX 时 DMA 可能发出尚未刷回 SRAM 的旧数据。`uart_stm32` 驱动因此在提交 DMA 前直接拒绝非 nocache 地址。

```mermaid
flowchart LR
    subgraph Bad["普通缓存 SRAM（触发 -EFAULT）"]
        CPU1["CPU (Cortex-M7)"] <--> DC["D-Cache"]
        DC <--> SRAM["普通静态 / 栈 / 堆 RAM<br/>(static / alignas(32) 仍在此区)"]
        SRAM --> Chk["uart_stm32:<br/>stm32_buf_in_nocache()"]
        Chk -->|"地址不在 .nocache"| Fail["拒绝启动 DMA<br/>返回 -EFAULT"]
    end

    subgraph Good["__nocache 区域 + 双缓冲轮转（正确路径）"]
        CPU2["CPU 业务线程 / 回调"] <-->|"直通访问，绕过 D-Cache"| NC["static AsyncUart::DmaBuffers __nocache<br/>rx[0] (128 B) ⇄ rx[1] (128 B) / tx (256 B)"]
        NC <-->|"rx[0] 与 rx[1] 交替交接<br/>UART_RX_BUF_REQUEST / RELEASED"| DMA["STM32 DMA 控制器"]
        DMA <--> UART["UART 外设 (RX / TX)"]
        NC -->|"UART_RX_RDY 切 64 B RxChunk"| Q["8 槽 k_msgq 队列<br/>(普通 RAM，由业务线程 read())"]
    end
```

### 常见误解与报错时机

- **`static` / `alignas(32)` / DTS `dmas` 均不改变缓存属性**：`static` 只决定生命周期，`alignas(32)` 只保证对齐，DTS `dmas` 只选硬件通道，`CONFIG_NOCACHE_MEMORY=y` 也只创建段而不自动迁移普通变量——必须显式给变量加 `__nocache`。
- **为什么 MC02 报错而 C 板不报错**：MC02（STM32H723）开启了 D-Cache；C 板（STM32F407）无 D-Cache，`stm32_buf_in_nocache()` 退化为恒真，但这不代表普通成员缓冲跨平台安全。
- **为什么反复刷屏或运行一段时间才报错**：直接调用 `AsyncUart` 时，`service()` 每 100 ms 重试失败的 `startRx()`，地址不变就会反复打印（`RemoteReceiver` 在初始化失败时则锁定 `InitFailed`，不进入重试循环）；若只把 `rx[0]` 放进 `__nocache`，启动瞬间看似正常，直到首次 `UART_RX_BUF_REQUEST` 切换 `rx[1]` 或调用 `send()` 才会暴露 `-EFAULT`。

## 3. 标准写法与内存分离设计

### `AsyncUart` 分离控制对象与 DMA 缓冲

[AsyncUart](../../include/communication/async_uart.hpp) 将 DMA 缓冲提取为纯数据结构体 `AsyncUart::DmaBuffers`（含 `alignas(32) uint8_t rx[2][128]` 与 `alignas(32) uint8_t tx[256]`），控制状态、原子计数与 8 槽 `RxChunk` 队列留在普通内存，通过构造函数引用绑定：

```cpp
#include <communication/async_uart.hpp>

using skywalker::communication::AsyncUart;

// 1. 静态存储 + __nocache 属性，放入不可缓存段。
// 2. 不加 {} 或非零初始化器：.nocache 段可能为 NOLOAD。
static AsyncUart::DmaBuffers remote_dma __nocache;
static AsyncUart remote_uart(DEVICE_DT_GET(DT_ALIAS(remote_uart)), remote_dma);
```

使用规则：

1. **属性必须加在变量定义处**：不能只给结构体类型或非静态类成员加 section 属性。
2. **一串口一缓冲，严禁共享**：遥控器、裁判系统、板间通信、视觉/导航各自声明独立的静态 `DmaBuffers`，且不能把同一 UART 设备同时交给多个 `AsyncUart` 管理。
3. **生命周期覆盖最后一次回调**：对象与 `DmaBuffers` 须为静态存储，`AsyncUart` 禁止拷贝与赋值。
4. **无需依赖启动清零**：RX 仅消费驱动报告的有效字节长度，`send()` 先拷贝有效载荷到 `dma_.tx` 再提交 `uart_tx()`。
5. **与 `RemoteReceiver` 配合**：遥控调用方同样声明 `static AsyncUart::DmaBuffers ... __nocache` 并传入 `RemoteReceiver`，不再重复创建 `AsyncUart`。完整接入见 [通信层模块](../modules/communication/communication.md)。
6. **自动回退 IRQ 模式**：对无异步 DMA 的外设（如 USB CDC ACM 或移除 DMA 的 UART），`AsyncUart::init()` / `startRx()` 收到 `-ENOSYS` 或 `-ENOTSUP` 后自动回退中断 FIFO 模式，对外接口保持不变。
7. **诊断口同理**：[vehicle_diagnostics.cpp](../../lib/robotics/vehicle_diagnostics.cpp) 对 UART7 采用相同策略，独立声明 `tx_buffer`（512 B `__nocache`）与 `rx_buffers`（2×256 B `__nocache`）。

## 4. 不建议采用的替代方案

| 做法 | 缺陷 |
| --- | --- |
| 只加 `alignas(32)` 或只开 `CONFIG_NOCACHE_MEMORY=y` | 普通变量仍在缓存区，驱动照样返回 `-EFAULT` |
| 手动 `cache_data_flush/invd` 后仍传普通数组 | `uart_stm32` 入口直接校地址，无法绕过检查 |
| 将整个 `AsyncUart` / Receiver 对象放入 `__nocache` | `.nocache` 可能是 NOLOAD，破坏 C++ 对象初始化并浪费宝贵不可缓存 RAM |
| 多路串口共用同一全局 `DmaBuffers` | 并发收发互相踩踏数据，破坏驱动缓冲区所有权 |
| 全局关闭 `CONFIG_DCACHE` | 损失 Cortex-M7 整体性能，且掩盖缓冲区归属缺陷 |
| 随意放进 DTCM / CCM | 不可缓存不等于该 DMA 控制器总线可达，可能引发 DMA 总线错误 |

## 5. 构建验证与 `zephyr.map` 排查清单

先用独立无电机的 DR16 样例做最小验证（`-p always` 清除残留缓存）：

```bash
# MC02 (STM32H723，D-Cache 开启，UART5 / PD2)
west build -p always -b dm_mc02/stm32h723xx samples/communication/dr16 -d build/dr16_dm
west flash -d build/dr16_dm

# C 板 (STM32F407，USART3 / PC11)
west build -p always -b rm_typec/stm32f407xx samples/communication/dr16 -d build/dr16_c
west flash -d build/dr16_c
```

用两条命令直接核验编译期配置与链接地址（以实际构建目录为准）：

```bash
# 1. 核对关键 Kconfig 开关
rg -n 'CONFIG_(DCACHE|NOCACHE_MEMORY|DMA|UART_ASYNC_API)=' build/dr16_dm/zephyr/.config

# 2. 核对 .nocache 边界与实际变量地址（变量起止必须完整落在 [_nocache_ram_start, _nocache_ram_end) 内）
rg -n '_nocache_ram_|\\.nocache|dma_buffers|rx_buffers|tx_buffer' build/dr16_dm/zephyr/zephyr.map
```

若上板后仍然报 nocache 错误，按以下顺序逐项排除：

1. **确认烧录产物**：确认烧录目录与刚构建的 `-d` 目录一致，查看开机初始化日志。
2. **区分失败阶段**：首次开启 RX 即失败查 `rx[0]`；运行片刻后失败查 `UART_RX_BUF_REQUEST` / `rx[1]`；发送时失败查 `tx`。
3. **核对 `.config`**：STM32H723 必须同时具备 `CONFIG_DCACHE=y`、`CONFIG_NOCACHE_MEMORY=y`、`CONFIG_DMA=y` 与 `CONFIG_UART_ASYNC_API=y`。
4. **核对 `zephyr.map`**：确认目标 `DmaBuffers` 符号完整位于 `_nocache_ram_start` 与 `_nocache_ram_end` 之间，切勿在代码中硬编码历史链接地址。
5. **排查误传临时缓冲**：检查是否还有局部数组或旧封装绕过 `DmaBuffers` 直接传入 `uart_rx_enable()` / `uart_tx()`。
6. **内存错误清零后再查串口链路**：检查 `zephyr.dts` 的 `remote-uart` / DMA 通道 / `100000 8E1`，以及供电、共地与 DBUS 电平反相硬件。

**源码依据**（相对 west 工作区）：`skywalker_code/include/communication/async_uart.hpp`、`skywalker_code/lib/communication/async_uart.cpp`、`skywalker_code/lib/robotics/vehicle_diagnostics.cpp`、`zephyr/drivers/serial/uart_stm32.c`、`zephyr/soc/st/stm32/common/stm32_cache.c`、`zephyr/include/zephyr/linker/section_tags.h`。
