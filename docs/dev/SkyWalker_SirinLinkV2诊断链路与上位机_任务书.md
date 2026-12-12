# SkyWalker SirinLink V2 诊断链路与跨平台上位机 任务书

> 版本：2026-12-12（决策更新：Qt 6/QML、双波特率、单板优先、设备端持久化取消）
> 状态：待执行（先不委派；用户会把工作区打包到另一台电脑上做）
> 读者：执行模型（P1 固件可派 gpt-6.2-sol；P2 上位机按本文档执行）、用户（验收人）
> 事实底稿：[SirinLink V2 资料汇编](SkyWalker_SirinLinkV2_资料汇编.md)（协议字段、源码索引、本仓库接入点、带宽/许可）
> 参考实现：SirinEmbedOS `7458c3a`（MPL-2.0，见资料汇编第 1 节）

> **实施进度（2026-12-12）**：P1.1 编解码、P1.2 SYSTEM、P1.3 SOURCE V2（16 变量 +
> LIST/SUBSCRIBE/DATA/CANCEL）、P1.4 CONFIG（SCHEMA/READ/WRITE/STATE/IDENTITY/STABLE_IDS，
> `diag.mode` 可切回 vofa/log/off，SAVE/LOAD 返回 UNSUPPORTED）、P1.5 云台 main 发布点均已完成；
> `vehicle_diagnostics.cpp` 的 `mode=sirinlink` 已接入（512 B wire 队列、线程优先级 8、CONFIG 写模式回调）。
> P1.0 未单独拆 `DiagnosticLink`，UART7 单所有者仍在 `vehicle_diagnostics.cpp`。
> P1.6 目前只做了编译/链接验收（Flash 250,588 B / RAM 159,616 B）；上板或 HIL 的
> HELLO/LIST/SUBSCRIBE/CONFIG 读写验收待用户执行。底盘转发（可选）未做。

## 0. 执行方式（先读）

1. 本文是**分阶段计划**，不是一次性大改。每个阶段单独出任务卡、单独验收；未验收不得进入下一阶段。
2. 先做 **P1 固件**，再做 **P2 上位机**；P3（USB/ECM）另立任务卡。P1 不依赖上位机完整 UI，用资料汇编里的参考 Python 脚本即可验收。
3. **不要复制 SirinEmbedOS 的 C 源码**（MPL-2.0 文件级 copyleft）。按资料汇编第 2–6 节的线格式独立重写；Python 参考只用于对照，若复制需保留 MPL 声明。
4. 只动诊断链路：不改控制律、增益、限位、安全门控、电机/IMU 驱动；不动工作区里已有的 `shooter_*` 未提交改动。
5. 不写“防御式”包装：不加默认关闭的新开关、不套无意义抽象、不加无意义判空/日志。固定数组，不用堆分配；ISR 不阻塞、不编码大帧。
6. 每个阶段最多做**一次**完整编译/链接；失败只修与本次改动相关的错误一次。不跑测试循环、不做代码审查/格式化。
7. 协议字段以资料汇编为准。任何与 SirinEmbedOS 行为不一致的取舍，写进交付说明，不擅自“改进”线协议。

## 1. 背景与目标

现状：云台板诊断输出只有两种——VOFA JustFloat 二进制流（132 B/帧、schema 113）和 1 Hz 文本；上位机只能看波形，不能发现设备、读参数、按变量订阅。诊断口 UART7（PE8/PE7）已有异步 DMA，但只有云台板启用（`gimbal.conf:10`）。

目标：在 SkyWalker 上实现 **SirinLink V2 兼容子集**，并配套一个**Qt 6 + QML 跨平台上位机**（桌面优先，Windows/Linux/macOS；同一代码库为 Android/iOS 保留入口）：

- 设备发现/握手（HELLO）、通信统计；
- 只读变量目录（SOURCE V2）→ 勾选变量、设置频率 → 实时波形/仪表；
- 参数目录（CONFIG SCHEMA）→ 动态生成参数界面 → READ/WRITE（RAM）；
- **上位机侧**保存视图配置（订阅集合、布局、串口设置）与录制数据（CSV + 原始字节 + 回放）；
- 保留现有 VOFA/Log/off 模式；SirinLink 作为第四种模式，由上位机或 ASCII 指令切换；
- 1 kHz 控制环不受影响（线程优先级/预算见第 3 节）。

成功标准（P2 桌面版结束时）：上位机连上设备 → HELLO → 16 个变量 @100 Hz 实时曲线 + 录制 + 回放，视图配置可保存/恢复，参数页可读写 `diag.*` 参数，断线重连自动重订阅；控制环 `max_dt` 不劣于基线。

**设备端参数持久化（CONFIG SAVE/LOAD）不在本任务内**：P1 起这两条消息固定返回 `UNSUPPORTED_MESSAGE`。需要跨重启保存的是上位机的视图配置，不是 MCU 里的业务参数。

## 2. 非目标（本任务书不授权）

- **不做 CONTROL（0x03）**：不允许上位机直接写电机/云台控制邮箱。运动控制仍走现有遥控/仲裁/门控。
- **不做设备端参数持久化**：CONFIG SAVE/LOAD 固定 UNSUPPORTED；不新增 NVS/settings/flash 分区写入。
- 不做固件升级、不做身份认证/加密（协议本身没有）。
- 不替换或删除现有 VOFA/Log 模式；不改变 `mode=`/`period=` ASCII 指令语义（新增 `mode=sirinlink`）。
- P1/P2 不做 USB CDC 复合设备、不做 ECM/Bonjour/mDNS（P3 评估）。
- 不把 SirinEmbedOS 的 FreeRTOS/HAL 代码移植进 Zephyr。
- 不为了“兼容”而实现本仓库没有的 INS/磁力计/气压计/静态校准服务（返回 UNSUPPORTED 即可）。
- 移动端不是 P2 的验收门槛：桌面版必须完成；Android/iOS 受 USB 串口/签名限制，作为同一 QML 代码库的延伸目标。

## 3. 现状与硬约束

| 项 | 值 |
|---|---|
| 诊断口 | UART7，PE8 TX / PE7 RX，**默认 115200 8N1**，DMA TX 5/80、RX 7/79 |
| 现有实现 | `lib/robotics/vehicle_diagnostics.cpp`：VOFA/Log/off + ASCII 指令，worker 优先级 12，已用 `uart_tx` 异步 DMA + `__nocache` 缓冲 |
| 应用使能 | 云台 `gimbal.conf:10` = y；底盘 `base.conf:22` = n |
| 线程优先级 | 电机 1 / IMU 2 / 主控 3 / 命令 5 / 板间·视觉·导航·遥控 6 / LED 12 / 诊断 12 / log 14 |
| 时基 | `CONFIG_SYS_CLOCK_TICKS_PER_SEC=10000`（0.1 ms），支持 1 kHz 订阅 |
| 存储 | 无 NVS/settings；**本任务不使用 `storage_partition`** |
| USB | 单个 CDC ACM 已给视觉（`cdc_acm_uart0`）；P3 前不新增 |
| 资源 | 当前 text ≈238 KB / bss ≈148 KB；H723 1 MB Flash / 564 KB RAM |
| 带宽 | 115200 ≈11.52 kB/s；921600 ≈92.16 kB/s（资料汇编 8.4） |

**波特率策略**：默认保持 **115200**（DAPLink 已稳定）；`921600` 只作为可配置项（`common.overlay` 的 UART7 `current-speed` + `diagnostic_baudrate` + 上位机选择），不强制切换。P1 先在 115200 下验收（≤8 变量 @50 Hz，带宽 ≤80%）；上位机默认提供 115200/921600 两个选项并分别测一遍，实际用哪个由用户现场决定。

**单板/双板策略**：默认只在**云台板**启用 SirinLink（底盘板继续 `CONFIG_SKYWALKER_VEHICLE_DIAGNOSTICS=n`）。P1 增加一项验证：底盘的状态/诊断量能否通过现有板间链路（USART10 2 Mbps、板间 v4 端点）稳定转发到云台板；能则保持单板接入，不能则把 `CONFIG_SKYWALKER_SIRIN_LINK` 做成按应用可编译的选项，由用户决定是否给底盘也编译。

## 4. 总体架构

```text
Qt/QML 上位机 (PC; Android/iOS 预留)
      │ USB-TTL / 未来网络
      ▼
UART7 115200 (可选 921600)
      │
┌─────▼──────────────┐
│ DiagnosticLink     │  UART7 唯一所有者：异步 DMA TX、RX 环形缓冲、
│ (worker prio 12)   │  ASCII 指令、模式切换、TX 队列
└───┬───────────┬────┘
  Vofa/Log/Off  │ SirinLink
                │
      vehicle_diagnostics        SirinLink 服务线程 (prio 8)
      (JustFloat/文本)            ├─ Codec：COBS/CRC32/帧解析
                                  ├─ Router：请求/响应/去重
                                  ├─ SYSTEM / TELEMETRY V2 / CONFIG
                                  └─ Catalog：静态变量表（原子发布）
```

- **单一 UART 所有者**：任何模块都不得直接调用 `uart_tx`；一律走 `DiagnosticLink::send()`（线程安全、TX 队列、DMA 完成信号量）。
- **RX 永远开启**：非 SirinLink 模式解析 ASCII（`mode=`/`period=`）；SirinLink 模式把字节交给服务线程的 COBS 解码器。SirinLink 模式下不再解析 ASCII，退出该模式用 CONFIG 参数 `diag.mode`。
- **SirinLink 线程优先级 8、栈 4096**，低于通信线程、高于诊断/LED；纯事件驱动（RX 信号量 + 遥测截止时间），不忙等、不 malloc。
- **Catalog 固定数组**（≤48 项），控制环发布值用短临界区/原子；编码在服务线程完成。

## 5. 阶段划分

| 阶段 | 内容 | 验收 |
|---|---|---|
| **P1** | 传输拆分 + Codec + SYSTEM + TELEMETRY SOURCE V2 + CONFIG 只读/RAM 写 + `mode=sirinlink`；底盘转发能力验证 | 参考 Python 探针完成 HELLO/LIST/SUBSCRIBE/10 s 数据/参数读写，CRC/序号无误 |
| **P2** | 新工作区 `~/skywalker_diag`：Qt 6 C++/QML 桌面版；曲线、参数、视图配置、录制/回放 | 16 变量 @100 Hz、10 min、重连、参数往返；115200/921600 各测一次 |
| **P3**（可选） | USB CDC 复合（日志+链路）或 ECM+mDNS+WebSocket；移动端网络传输 | 单独评估，不在本任务书范围 |

## 6. P1 固件任务（详细）

### P1.0 传输拆分（先做，行为不变）

**新增**
- `include/robotics/diagnostics/diagnostic_link.hpp`
- `lib/robotics/diagnostic_link.cpp`

**接口契约**（名称可微调，语义固定）：

```cpp
class DiagnosticLink {
public:
    enum class Mode : std::uint8_t { Vofa, Log, Off, SirinLink };
    int start();                                  // UART7 异步初始化 + RX 开启 + worker
    bool send(const std::uint8_t *bytes, std::size_t size); // 线程安全，最终线字节
    Mode mode() const;
    int setMode(Mode);                            // 原子生效；Off 停止发送但 RX 保持
    std::size_t read(std::uint8_t *out, std::size_t max); // 非阻塞 RX
    k_sem_t *rxSignal();
    bool asciiCommandsEnabled() const;            // 仅 Vofa/Log/Off
};
```

**行为**
- 把 `vehicle_diagnostics.cpp` 里的 UART7 初始化、TX/RX 缓冲、`uart_tx`、ASCII 解析（`mode=vofa|log|off`、`period=5..1000`）迁入 `DiagnosticLink`；`Diagnostics` 类改为调用 `link.send()`，不再直接碰 UART。
- `mode=sirinlink` 进入 SirinLink 模式：停止 VOFA/Log 生产；RX 交给 SirinLink 服务线程。
- `Off`：停止发送，RX 保留（ASCII 仍可用，直到进入 SirinLink 模式）。
- 保持现有 `DiagnosticOutput` 语义；`diagnostic_config.hpp` 的默认值/周期仍是上电默认。

**约束**
- `vehicle_diagnostics.cpp` 的帧格式、采样窗口、`extended` 语义不变。
- 不新增第二个 UART 所有者；`uart_tx` 只能出现在 `diagnostic_link.cpp`。
- 验收：VOFA 波形与 Log 文本与改动前一致；模式切换正常；CPU 占用不高于改动前。

### P1.1 编解码

**新增**
- `include/robotics/diagnostics/sirin_link_protocol.hpp`
- `lib/robotics/sirin_link_protocol.cpp`

内容（纯函数，可脱离 Zephyr 单测）：
- COBS encode/decode（含 0x00 定界、跨 read 状态、498 B 上限丢帧）；
- CRC32（与 `zlib.crc32` 一致；查表或逐位，两者取一，不得改变结果）；
- 帧头 `<6BHI>`、kind/flags、service/message 枚举、状态码；
- `pack`/`unpack`：magic/version/kind/flags/长度/CRC 校验，payload 0..480；
- 分页辅助（`MORE`、`next`）。

验收：用资料汇编第 7 节的 Python 参考对拍：HELLO 样例、随机 payload 的往返、坏 CRC/坏 COBS/超长帧丢弃。

### P1.2 服务线程与 SYSTEM

**新增**
- `include/robotics/diagnostics/sirin_link.hpp`
- `lib/robotics/sirin_link.cpp`

- 线程：`sirin_link_thread`，优先级 **8**，栈 4096，事件驱动（`k_sem_take(rxSignal, 到期时间)`）。
- 帧处理：从 `DiagnosticLink::read()` 取字节 → COBS 解码 → 校验 → 路由。
- 请求去重：`(service, message, sequence)` + 指纹；完成缓存 4 条、TTL 2 s；同身份不同内容 → CONFLICT；容量满 → BUSY。P1 处理器同步，不实现延后 ACCEPTED；收到重复请求直接重放缓存。
- 响应：payload 前 2 B 为 status LE。
- SYSTEM：
  - `HELLO` (0/1)：正文 `u8 version=2, u8 qos_count=0, u16 max_payload=480, u32 caps=0x3F, u8 tx_slots=1, u8 request_cache=4, u16 0x000F`；
  - `QOS_GET` (0/2)：至少 `rx_frames, rx_errors, tx_frames, tx_drops` 四个 u32；
  - `QOS_RESET` (0/3)：清计数；
  - `ECHO` (0/4)：原样回显 payload。
- 会话：UART 无 DTR；P1 以“上电/重启”为会话边界，不实现 DTR 清理。

验收：参考 Python 发 HELLO/ECHO/QOS，校验 status/正文；坏帧不崩溃、不回应。

### P1.3 只读变量目录 + SOURCE V2

**新增**
- `include/robotics/diagnostics/sirin_link_catalog.hpp`
- `lib/robotics/sirin_link_catalog.cpp`（数据表独立文件，便于增删变量）

- 静态目录 ≤48 项：`{index, name, unit, type(1..4), value_size, max_hz, atomic value, sequence, sample_us}`；`catalogHash` 用 FNV-1a 对 `index/name/unit/type` 计算，启动时固定。
- 发布 API：`void publish(std::uint16_t index, float value, std::uint64_t sample_us)` 等重载；控制环每周期发布，内部短自旋锁。
- TELEMETRY 0x04：
  - `0x10 LIST V2`：`cursor:u16, limit:u8`；响应头 `catalogHash u32, total u16, next u16, count u8`；每项按资料汇编第 5 节编码；分页 `next=0xFFFF` 结束 + MORE。
  - `0x11 SUBSCRIBE V2`：`catalogHash u32, count u8` + `index u16, rateHz u16`；校验 5..1000、5 的倍数、≤maxHz、合计 ≤8000 标量/s、hash 匹配；成功响应 7 B。
  - `0x13 CANCEL V2` / `0x14 CANCEL_ALL V2`。
  - `0x12 DATA V2`：EVENT；16 B 头 + 最多 16 项；按订阅频率调度（0.1 ms 时基，5 Hz 步进可取整到 ms）；`valid=0` 也发（带最后值/序号/时间）。
- 调度：固定订阅表 ≤32 项；每项 `next_due_us`；线程睡到最近截止；LATEST 语义（不补发历史）。
- 变量清单（P1 最小集；用户要求“不影响性能就加”，视觉/导航信号按发布点开销决定是否加）：

| # | 名称 | 类型 | 单位 | max Hz |
|---:|---|---|---|---:|
| 0 | `gimbal.mode` | u32 | - | 50 |
| 1 | `gimbal.state` | u32 | - | 50 |
| 2 | `gimbal.dt_us` | f32 | us | 1000 |
| 3 | `gimbal.yaw_angle` | f32 | rad | 1000 |
| 4 | `gimbal.yaw_target` | f32 | rad | 1000 |
| 5 | `gimbal.yaw_rate` | f32 | rad/s | 1000 |
| 6 | `gimbal.pitch_angle` | f32 | rad | 1000 |
| 7 | `gimbal.pitch_target` | f32 | rad | 1000 |
| 8 | `gimbal.joint_angle` | f32 | rad | 1000 |
| 9 | `gimbal.joint_rate` | f32 | rad/s | 1000 |
| 10 | `bigyaw.world_rate` | f32 | rad/s | 1000 |
| 11 | `carrier.heading` | f32 | rad | 500 |
| 12 | `carrier.rate` | f32 | rad/s | 500 |
| 13 | `imu.accel_norm` | f32 | m/s^2 | 500 |
| 14 | `link.rx_errors` | u32 | - | 50 |
| 15 | `link.tx_drops` | u32 | - | 50 |
| 16 | `vision.target_yaw` | f32 | rad | 200（可选） |
| 17 | `nav.command_rate` | f32 | rad/s | 200（可选） |

（实现时以 `applications/sentry_gimbal/src/main.cpp` 现有变量为准；只在 main 增加发布点，不改控制逻辑。）

#### 与旧诊断的覆盖关系（决定是否替代）

| 旧诊断（Vofa/Log） | SirinLink 对应 | 覆盖情况 |
|---|---|---|
| I0 schema 113 | `HELLO` 的 version/caps + 变量目录 | 等价能力查询，帧内不再重复 schema |
| I1/I2 序号、I3/I4 时间 | `QOS_GET` 计数 + DATA V2 的 `sequence/sampleTimeUs` | 覆盖（没有"整帧序号"，按变量序号） |
| I5/I6 dropped | `QOS_GET` 的 rx/tx 计数 | 覆盖 |
| I7 state、I8 error | 变量 `gimbal.state`/`gimbal.error` | 覆盖 |
| I9..I29 共 21 个信号 | 目录变量（同名信号） | 可 100% 镜像，需扩目录 |
| I30 max_dt_us、I31 events | 变量 `gimbal.max_dt_us`/`gimbal.events` | 覆盖（按窗口值） |
| 底盘 legacy 扩展 I19..I48 | 追加目录项（上限 48） | 可覆盖，但目录会变长 |
| 1 Hz 文本（reason/target/feedback/effort/detail） | 无文本通道；只能拆成变量 | **不完全覆盖** |
| `diagnostics.event()` 启动/步骤事件行 | 无文本事件通道 | **不覆盖**（可保留 Log 模式） |
| 固定 132/200 B 帧、schema 113 契约 | 动态目录 + 按变量订阅 | 对 VOFA+ 不兼容，对自有上位机更好 |

结论：**数值诊断可以基本替代**（把旧 21 个信号 + 扩展字段全部搬进目录即可），但**文本日志/事件行、VOFA+ 的固定帧契约不覆盖**。因此：
- P1 保留 Vofa/Log 模式，不做删除；SirinLink 作为新上位机的主诊断；
- 若要把旧信号全部镜像，目录扩到 21 + 底盘扩展项（≤48），并给 `max_dt_us`/`events` 两个窗口变量；
- 若将来要“只留新协议”，需要接受丢失文本日志，或另加一个文本事件服务（本任务不做）。

带宽提醒：21 个变量 @100 Hz ≈ 21×20+16 ≈ 436 B/帧，数据 V2 一包最多 16 项，需要拆两包；总带宽约 43.6 kB/s，115200 不够，要用 921600（或降到 20–25 Hz）。

验收：LIST 分页完整；SUBSCRIBE 8 项 @50 Hz 稳定 10 s，序号/时间单调，无 CRC/COBS 错误；115200 下带宽 ≤80%。

### P1.4 CONFIG（P1 只读 + RAM 写）

- 静态参数表（2–4 项）：`diag.mode`（u32，0=vofa/1=log/2=off/3=sirinlink）、`diag.period_ms`（u32，5..1000）。
- `0x01 SCHEMA` 分页：`layout_hash`（FNV-1a，名字/类型/范围/默认）；每项 `index/type/registered/value_size/name_len/name/default/min/max`。
- `0x02 READ`：整批一致快照。
- `0x03 WRITE`：校验 hash/type/size/范围/重复项；整批成功才提交；只改 RAM；`diag.mode` 写入后立即生效（切回 vofa/log/off）。
- `0x06 STATE`：32 B（version=1、flags、compat、app_id、generation、saved_generation、storage_revision、last_load/save、计数）；无存储时 `saved_valid=0`，WRITE 递增 generation 并置 dirty。
- `0x07 IDENTITY`：28 B，序列号取 MCU 96-bit UID（20 B 其余 0 填充）；`valid=1`。
- `0x08 STABLE_IDS`：`index→stable_id`（固定常量）。
- `0x04 SAVE` / `0x05 LOAD`：**固定返回 UNSUPPORTED_MESSAGE（0x0105）**，本任务不实现设备端持久化。
- 参数结果码/外层状态按资料汇编。

验收：SCHEMA 分页；READ 回读；WRITE `period=50` 后生效；非法批次整批拒绝；SAVE/LOAD 返回 UNSUPPORTED。

### P1.5 接线与模式

- `applications/sentry_gimbal/src/main.cpp`：初始化后 `sirin_link_start()`；控制环发布 P1.3 变量（只在 main 的发布点新增代码）。
- `config/vehicle/installed/gimbal.conf`：新增 `CONFIG_SKYWALKER_SIRIN_LINK=y`（默认只云台）。
- `lib/Kconfig` + `lib/robotics/CMakeLists.txt`：新模块开关，默认 n。
- 四种模式共用 UART7，同一时刻只一种：

  | 模式 | 线上内容 | 典型使用者 |
  |---|---|---|
  | Vofa | 原 JustFloat 帧（云台 132 B / 底盘 200 B） | VOFA+、现有调试 |
  | Log | 1 Hz 文本 | 串口助手 |
  | Off | 不发送，RX 仍可切模式 | 静默 |
  | SirinLink | COBS+CRC 新协议 | 新上位机 |

- **上电默认**取 `diagnostics_config.hpp` 的 `diagnostic_output`（当前 Vofa）。不改这个常量时，新协议不会自动出现，原诊断行为保持不变。
- **旧→新**：UART7 RX 收到 ASCII `mode=sirinlink\n`。
- **新→旧**：SirinLink CONFIG `diag.mode` 写 0/1/2（Vofa/Log/Off），立即生效；或重启回到编译期默认。
- SirinLink 模式下 ASCII 不解析（RX 是二进制 COBS），切回不能依赖 ASCII；因此 CONFIG `diag.mode` 必须能写回 0/1/2。运行时不持久化模式，重启即回默认，不会“卡死”。
- 不建议加“超时自动回退 Vofa”的隐式逻辑（会掩盖链路问题）；现场确实需要再单独加。
- 进入 SirinLink 时 `Diagnostics` 停止 VOFA/Log 采样；退出后重新起算采样窗口。旧帧格式、旧日志文本和现有 VOFA+ 工具都不变。
- 底盘：P1 验证“底盘诊断量经板间链路转发到云台”的可行性与稳定性；能则保持单板接入，不能则把开关做成按应用可编译（用户决定）。

### P1.6 验收清单（P1 完成条件）

1. `west build -d build/sentry-gimbal ...`（dm_mc02）一次链接通过；text/bss 增量记录在交付说明。
2. 参考 Python 探针：HELLO → LIST 全量 → SUBSCRIBE 8 项@50 Hz → 采集 10 s → 序号/时间/CRC 全部正确；QOS 计数合理。
3. CONFIG：SCHEMA/READ/WRITE/STATE/IDENTITY 往返；SAVE/LOAD 返回 UNSUPPORTED。
4. 模式：`mode=sirinlink` 后 VOFA 停止、SirinLink 工作；`diag.mode=0` 后 VOFA 恢复；`mode=off` 后停流、RX 仍可 `mode=vofa`。
5. 控制环：`max_dt_us` 不劣于改动前基线（用现有诊断帧 I30 观察 60 s）。
6. 无 malloc/无阻塞 ISR；SirinLink 线程栈水位有记录。
7. 115200/921600 各做一次 30 s 收发（921600 只记录误码/丢帧，不强制切换）。

## 7. P2 上位机（Qt 6 + QML，新工作区）

### 7.1 工作区与栈

- 目录：`~/skywalker_diag`（独立 git；与 `skywalker_ws` 平级，可整体打包到另一台电脑）。
- 栈：**Qt 6.8 LTS（最低 6.5）+ C++17/QML**，CMake；Qt Quick、Qt SerialPort（桌面）、Qt Core/Network。
- 平台：桌面（Windows/Linux/macOS）为 P2 验收目标；Android/iOS 用同一 QML/协议层，通过 `Transport` 抽象保留入口。
- 绘图性能：**不要用 QML Canvas 画 16×100 Hz**；C++ 侧环形缓冲 + 自定义 `QQuickItem`（Scene Graph `QSGGeometry`）或 Qt Graphs 2D，QML 只放控件。
- 目录建议：

```text
skywalker_diag/
  CMakeLists.txt
  README.md
  docs/protocol.md              # 线格式/服务/参数表，引用资料汇编
  src/protocol/{cobs,crc,frame,services,client}.{h,cpp}
  src/transport/{transport,serial_port}.{h,cpp}   # 预留 network transport
  src/model/{catalog,subscriptions,parameters,recorder,view_config}.{h,cpp}
  src/ui/...                    # QML 类型注册、绘图 item
  qml/{Main.qml, DevicePage.qml, PlotPage.qml, ParamsPage.qml, RecordPage.qml, ...}
  tools/link_probe.py           # P1 验收（Python 参考实现，不依赖上位机）
```

- 协议层按资料汇编重写，不复制 SirinEmbedOS 的 C；Python 参考若复制片段需 MPL 声明。
- 移动端说明（写进 README）：Qt SerialPort 在 Android/iOS 没有官方桌面级支持；Android 需 USB Host + JNI（如 usb-serial-for-android），iOS 需 MFi/ExternalAccessory。**移动端最现实的是 P3 的网络传输**（USB-ECM/WebSocket）；P2 的 QML 界面保持与传输解耦，便于后续替换。

### 7.2 功能（MVP）

1. 串口页：枚举/连接，**115200 与 921600 两个预设**（可选自定义），HELLO 后显示协议版本/能力/IDENTITY。
2. 变量页：`LIST V2` 分页拉全目录 → 复选框 + 频率输入（5..maxHz，5 的倍数）→ `SUBSCRIBE V2`；实时曲线 + 数值面板；`CANCEL`。
3. 参数页：`SCHEMA` 分页 → 动态控件（float/int/uint/bool，范围校验）→ `READ`/`WRITE`；`SAVE` 按钮置灰并提示“设备端不支持”。
4. 录制页：CSV（时间戳、序号、变量名/单位/值）+ 原始字节 `.bin` + 元数据 JSON；开始/停止、目录选择、时长/大小上限。
5. 视图配置：保存/加载 JSON（串口、波特率、订阅集合与频率、窗口布局、曲线颜色/量程）；启动可恢复上次配置。
6. 回放：加载 CSV/`.bin`，按时间轴回放曲线与数值。
7. 状态：QOS 计数、序号缺口、CRC/COBS 错误、重连次数；断线重连 → 重新 HELLO → 重新 LIST/SUBSCRIBE（不拼接旧会话）。
8. 可选：`tools/device_sim.py` 用 PTY 假设备（Python，独立于上位机）供无硬件时开发 UI。

### 7.3 验收

- 桌面（至少 Linux，最好 Windows）对固件：16 变量 @100 Hz 连续 10 min，曲线流畅、CSV 完整、序号无异常；重连自动重订阅；参数 WRITE 生效；SAVE 提示不支持。
- 对模拟器/回放：无硬件时全流程可走通。
- 115200、921600 各测一次（921600 只作可选能力）。
- Android/iOS 不作为 P2 验收门槛；若尝试，记录串口方案与限制。

## 8. P3 可选（单独评估，不承诺）

- 方案 A：USB CDC 复合（CDC0 日志 + CDC1 SirinLink），复刻视频体验；需新 USB 栈的多 CDC 实例/复合描述符，视觉链路要共存或分时。
- 方案 B：USB CDC-ECM + LwIP + mDNS/Bonjour + WebSocket/HTTP，浏览器/iOS 客户端；Windows 无通用 ECM 驱动，需单独验证。
- 移动端串口受限时，方案 B 是移动端的现实路径。
- 评估项：Flash/RAM、USB 端点、线程优先级、控制环抖动、Windows 驱动、许可。

## 9. 纪律与禁止项

- 不复制 MPL 源码；不实现 CONTROL；不改控制/安全路径；不写测试循环；不做“防御式”开关。
- 每个阶段一次编译；P1 只在 `docs/dev/`、`lib/robotics/diagnostics/`、`include/robotics/diagnostics/`、`lib/Kconfig`、`lib/robotics/CMakeLists.txt`、`applications/sentry_gimbal/src/main.cpp`、`config/vehicle/installed/gimbal.conf` 范围内改动。
- 不动 `shooter_*` 未提交改动；不改 `vofa.c`/`AsyncUart`；不改 UART7 引脚。
- 交付说明必须写：改了哪些文件、线程/内存增量、UART7 实际波特率、未验证项、与 SirinEmbedOS 的差异。

## 10. 交付物

1. P1 固件补丁 + 编译记录 + 参考 Python 验收日志。
2. P2 Qt/QML 工作区（可构建运行）+ `docs/protocol.md` + 视图配置示例 + 录制/回放样例。
3. 每个阶段一份“差异与未验证项”说明（中文，≤1 页）。
4. 打包说明：`~/skywalker_diag` 的 CMake 依赖（Qt 6 组件）、构建命令、串口权限（Linux `dialout`）。

## 11. 风险

| 风险 | 应对 |
|---|---|
| 115200 带宽不够 | P1 先 8 变量@50 Hz；需要更高时再评估 921600（双方同步） |
| 921600 在 DAPLink/USB-TTL 上不稳 | 只作为可选配置；默认 115200；记录误码/丢帧 |
| Qt 绘图 16×100 Hz 卡顿 | C++ Scene Graph/自定义 item，不用 QML Canvas；先做 4 通道再扩 |
| 移动端 USB 串口不可用 | P2 桌面优先；移动端走 P3 网络传输；QML 与 Transport 解耦 |
| 底盘数据转发不稳定 | 默认只云台；转发验证不过则改为按应用可选编译 |
| SirinLink 线程影响控制 | 优先级 8、固定数组、无阻塞；用现有 `max_dt_us` 监测 |
| 设备端无持久化 | 本任务明确不做；上位机保存视图配置/录制数据 |
| MPL 许可 | 只重写线格式，不复制 C；Python 复制需声明 |
| 协议细节记错 | 以资料汇编和 `Docs/SirinLink.md` 为准；偏差写进交付说明 |

## 12. 已确认决策与待办

已确认（2026-12-12）：

1. 上位机用 **Qt 6 + QML**，桌面优先，移动端尽量（同一代码库）。
2. 波特率默认 **115200**，**921600 作为可选项**；上位机两个都测；电控侧由用户自行确认。
3. 默认**只启用云台板**；P1 验证底盘数据经板间转发的可行性，不行则做成按应用可选编译。
4. 变量清单可在不影响性能时增加（视觉/导航两项已列为可选）。
5. **不做设备端 CONFIG SAVE/LOAD**；上位机负责视图配置保存与数据录制。

待办（执行前）：

- 用户把工作区打包到另一台电脑后，按本文档先出 P1 任务卡（不委派时由用户/本机执行）。
- P1 前确认 Qt 6.8 与 Qt SerialPort 在目标电脑上的安装方式（Qt Maintenance Tool / 发行版包）。
