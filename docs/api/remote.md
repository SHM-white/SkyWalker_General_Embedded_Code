# DR16 遥控输入：接口与调用参考

> **定位**：解析 18 字节 DT7/DR16 帧，提供多读者非消费状态快照与单消费者无丢帧队列（用于键鼠/拨杆事件），掉线时撤销 `online` 标志。  
> **头文件 / 命名空间**：`include/communication/remote/{dr16_decoder,remote_service,remote_receiver}.hpp` · `skywalker::communication`  
> **Kconfig / 线程边界**：`CONFIG_SKYWALKER_REMOTE_DR16` + `CONFIG_SKYWALKER_REMOTE_RECEIVER`（依赖 `SKYWALKER_UART_TRANSPORT`）；`RemoteReceiver` 独占串口与后台线程，`snapshot()` 支持多读者，`nextFrame()` 仅允许唯一命令线程消费。  
> **核心单位与约定**：时间戳单位 **ms**；摇杆通道为减去中心后的原始值（`center=1024`，范围 `364..1684`，未缩放为 m/s 或 rad/s）；默认离线超时 `100 ms`、半帧间隔超时 `10 ms`。

**接入状态：已有代码。** `Dr16Decoder`、`RemoteService`、`RemoteReceiver` 与 `RemoteSource` 已实现并接入 `sentry_gimbal`（包含键鼠与拨杆控制）；物理接线与板级 DBUS 串口配置按车型 overlay 确认。

## 职责与关联

`Dr16Decoder` 负责单帧 18 字节位解包与合法性检查；`RemoteService` 负责字节流滑动重同步、半帧超时、最新快照以及容量 32 的完整帧队列；`RemoteReceiver` 独占 `AsyncUart` 与后台工作线程对外发布 `Snapshot` 与逐帧 `nextFrame()`。遥控如何映射为底盘/云台/发射模式由命令层负责。

输入 / 依赖：[异步 UART 与 DMA](uart.md)

消费者：[来源适配与手动映射](command-sources.md)、[命令仲裁与后台服务](command.md)

## 接口契约

### 1. `RemoteReceiver` 构造与 `start()`

```cpp
RemoteReceiver::RemoteReceiver(const device *uart,
                               AsyncUart::DmaBuffers &dma,
                               const RemoteReceiver::Config &config);
[[nodiscard]] int RemoteReceiver::start();
```

构造独占 UART 的后台接收器（不做 I/O）；`start()` 校验 `Config{decoder, remote}` 后创建后台线程（栈 `CONFIG_SKYWALKER_REMOTE_RX_STACK_SIZE` 默认 `3072 B`，优先级 `CONFIG_SKYWALKER_REMOTE_RX_PRIORITY` 默认 `6`）。

| 参数 | 含义与边界 |
| --- | --- |
| `uart` | 独占的 DR16 串口设备 |
| `dma` | 静态 `__nocache AsyncUart::DmaBuffers`，存活至重启 |
| `config` | 含 `Dr16Decoder::Config`（通道范围/死区/拨轮开关）与 `RemoteService::Config`（离线与半帧超时） |

**返回 / 输出：** `start()` 返回 `0` 仅表示后台线程已调度，不代表串口就绪或遥控器在线；串口异步状态见 `Snapshot::state` 与 `uart_error`。

**线程 / 时序：** 仅线程上下文启动一次，不支持停止或析构；若已包装为 `RemoteSource` 注册到 `CommandManager`，由 `CommandManager::start()` 统一启动，勿提前手动调用 `start()`。

**错误 / 边界：** 配置非法 `-EINVAL`；重复启动 `-EALREADY`。

### 2. `RemoteReceiver::snapshot()` / `nextFrame()`

```cpp
int RemoteReceiver::snapshot(RemoteReceiver::Snapshot &out);
int RemoteReceiver::nextFrame(robotics::RemoteState &out);
```

- `snapshot(out)`：复制最新遥控状态与诊断信息（`remote`、`state`、`rx_chunks`、`resets`、`dropped`、`uart_error`），并按读取时刻重新判定 `out.remote.online`。每个读者须长期保留并初始化自己的 `Snapshot{}` 实例。
- `nextFrame(out)`：从内部 32 帧有界队列按顺序弹出下一帧完整解码的 `RemoteState`（保留原始接收时间戳），供命令层无遗漏检测短脉冲键鼠按键或鼠标发射手势。

**返回 / 输出：**
- `snapshot()`：`0` 表示拷贝成功（仍可能 `remote.online == false`）；`-EAGAIN` 表示短锁竞争暂时未取到新副本，保留调用者原 `out` 并仍按当前时刻使其 `online` 过期。
- `nextFrame()`：`0` 弹出一帧；`-EAGAIN` 队列空；`-EOVERFLOW` 发生过断流或队列溢出；`-ESTALE` 队列帧已过期。

**线程 / 时序：** `snapshot()` 允许任意多读线程调用且不消费队列；`nextFrame()` 仅允许**唯一命令线程**消费。

**错误 / 边界：** 严禁把 `snapshot() == 0` 直接等同于遥控器在线，也不可把 `-EAGAIN` 当作新帧；必须同时检查 `out.remote.online` 与原始 `stamp`。

### 3. `RemoteService`：`processBytes()` / `snapshot()` / `nextFrame()` / `online()` / `discardPartial()`

```cpp
int RemoteService::processBytes(const std::uint8_t *bytes, std::size_t size, std::uint64_t now_ms);
int RemoteService::snapshot(std::uint64_t now_ms, robotics::RemoteState &out) const;
int RemoteService::nextFrame(std::uint64_t now_ms, robotics::RemoteState &out);
bool RemoteService::online(std::uint64_t now_ms) const;
void RemoteService::discardPartial();
```

自行管理通信线程时的流式服务入口：累积 18 字节帧，非法帧逐字节滑动重同步，同时更新最新快照与 32 帧消费队列。`discardPartial()` 同时丢弃半帧缓冲并使消费队列置溢出标记。

| 参数 | 含义与边界 |
| --- | --- |
| `bytes` / `size` | 原始串口字节块；`nullptr` 配 `size = 0` 用于推进 `assembly_gap_ms` 半帧超时 |
| `now_ms` | `processBytes` 传块原始接收 ms；`snapshot` / `nextFrame` / `online` 传当前单调 ms |
| `out` | 输出解码后的 `robotics::RemoteState` |

**返回 / 输出：** `processBytes()` 返回 `0` 或 `-EINVAL`；`snapshot()` 返回 `0`（在线）、`-EAGAIN`（尚无合法帧）或 `-ESTALE`（已过期，仍输出副本）。

**线程 / 时序：** `processBytes()` / `discardPartial()` / `snapshot()` 由服务所有者线程驱动；队列 `kFrameCapacity = 32` 仅覆盖短暂调度抖动，不可借扩大队列延长输入有效期。

**错误 / 边界：** 非零长度配空指针返回 `-EINVAL`；UART 返回 `-EOVERFLOW` 后必须调用 `discardPartial()`。

### 4. `Dr16Decoder`：`decodeFrame()` / `reset()` / 统计

```cpp
int Dr16Decoder::reset();
int Dr16Decoder::decodeFrame(const std::uint8_t *bytes,
                             std::size_t size,
                             std::uint64_t timestamp_ms,
                             robotics::RemoteState &out);
std::uint32_t Dr16Decoder::validFrameCount() const;
std::uint32_t Dr16Decoder::invalidFrameCount() const;
```

对固定 `kFrameSize = 18` 字节完整帧执行解包，通道值减去 `channel_center` 并应用 `center_deadband`，鼠标 `x / y / z` 按有符号 16 位解析，并分配单调递增本地序号；`reset()` 清零统计与序号。

| 参数 | 含义与边界 |
| --- | --- |
| `bytes` / `size` | 完整 DR16 帧，`size` 必须等于 `18` |
| `timestamp_ms` | 帧原始接收时刻（ms） |
| `out` | 仅在合法时写入 `robotics::RemoteState` |

**返回 / 输出：** `0` 解码成功；负 errno 拒绝且不修改 `out`。

**线程 / 时序：** 单线程所有，不直接接收任意分片串口流。

**错误 / 边界：** 参数或配置非法 `-EINVAL`；通道越界、开关值非 `1..3` 或鼠标按键非 `0..1` 返回 `-EBADMSG`。

## 调用示例

### 独立启动并读取遥控快照

```cpp
#include <communication/remote/remote_receiver.hpp>
#include <zephyr/kernel.h>

using namespace skywalker::communication;

static AsyncUart::DmaBuffers dma __nocache;
static RemoteReceiver remote(DEVICE_DT_GET(DT_ALIAS(remote_uart)), dma, {});

int main() {
    const int ret = remote.start();
    if (ret < 0)
        return ret;
    RemoteReceiver::Snapshot frame{};
    for (;;) {
        const int copied = remote.snapshot(frame);
        if (copied == 0 && frame.remote.online) {
            const auto right_x = frame.remote.analog.right_x;
            (void)right_x;
        }
        k_sleep(K_MSEC(10));
    }
}
```

正式应用通过 `RemoteSource` 与 `RcControlAdapter` 消费遥控输入，不在控制线程手写摇杆映射。

## 调用顺序

1. 静态分配 `__nocache DmaBuffers` 与 `RemoteReceiver`（或交给 `RemoteSource`）。
2. 调用 `start()`（或由 `CommandManager::start()` 启动），分别观测 `Snapshot::state == Running`（串口层）与 `remote.online`（输入层）。
3. 后台线程按约 1 ms 节拍以有界预算读取串口并更新快照与帧队列；业务/遥测线程只读 `snapshot()`，唯一命令线程可经 `nextFrame()` 消费完整按键/鼠标事件。
4. 断流撤销 `online`；重连后由上层授权状态机重新判定解锁，不凭遗留摇杆值直接使能执行器。

## 配置与使用边界

| 配置项 | 作用与前提 |
| --- | --- |
| `Dr16Decoder::Config` | 默认 `center=1024`、`min=364`、`max=1684`、`center_deadband=0`、`decode_wheel=true` |
| `RemoteService::Config` | 默认 `offline_timeout_ms=100`、`assembly_gap_ms=10`（单位 ms） |
| `CONFIG_SKYWALKER_REMOTE_DR16` / `REMOTE_RECEIVER` | 分别启用纯解码服务与后台串口接收线程（默认栈 `3072 B`、优先级 `6`） |

- DT7/DR16 协议字节 `16..17` 为保留/拨轮通道，默认 `decode_wheel = true`；若所用接收机不输出第五通道，须显式设为 `false` 以防解出无效拨轮值或被判非法帧。
- 读取 `snapshot()` 不消费 `nextFrame()` 队列，也不延长原始帧有效期。
- `RemoteReceiver` 不支持 `stop()`、重复 `start()` 或运行期销毁。

## 正文与源码

- [DR16 接线与台架样例](../../samples/communication/dr16/README.md) · [命令与来源服务](../modules/robotics/command-service.md)
- [remote_receiver.hpp](../../include/communication/remote/remote_receiver.hpp) · [remote_service.hpp](../../include/communication/remote/remote_service.hpp) · [dr16_decoder.hpp](../../include/communication/remote/dr16_decoder.hpp)
- [remote.cpp](../../lib/communication/remote.cpp) · [remote_receiver.cpp](../../lib/communication/remote_receiver.cpp) · [remote.hpp](../../include/robotics/messages/remote.hpp)

[全部接口参考](README.md) · [文档同步清单](../maintenance.md)
