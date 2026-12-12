# SirinLink V2 资料汇编（协议 / 参考实现 / 本仓库接入点）

> 用途：给“SkyWalker SirinLink V2 诊断链路 + 跨平台上位机”任务书提供事实底稿。
> 外部资料来自 SirinEmbedOS 仓库；本仓库部分对应 2026-12-12 的工作区状态。
> 本文是资料索引与协议速查，不是实施指南；实施边界见同目录任务书。

## 0. 结论摘要

- SirinEmbedOS 使用 **MPL-2.0**：可以阅读、对照、重写线格式；**不要把它的 C 源文件复制进 `skywalker_code`**（复制文件会带入 MPL 的文件级 copyleft）。协议字段本身是实现事实，可独立重写。
- 线格式：`00 | COBS(raw) | 00`，`raw = 12 B header + payload(0..480) + CRC32 LE`；CRC-32/ISO-HDLC 与 Python `zlib.crc32` 完全一致。
- 上位机最小可用集合：`SYSTEM/HELLO` + `TELEMETRY SOURCE V2（0x10..0x14）` + `CONFIG（SCHEMA/READ/WRITE/STATE）`。
- 本仓库现状：UART7（PE8 TX / PE7 RX，921600 8N1，DMA 5/7）是唯一诊断口；诊断 worker 已改为 `uart_tx` 异步 DMA；**没有持久化参数存储**；USB CDC 已被视觉链路占用。

## 1. 来源与版本

| 项 | 值 |
|---|---|
| 本地路径（Windows） | `C:\Users\11312\Documents\Codex\2026-12-12\https-git-omni-x-net-software\outputs\sirinembedos` |
| 本地路径（WSL） | `/mnt/c/Users/11312/Documents/Codex/2026-12-12/https-git-omni-x-net-software/outputs/sirinembedos` |
| 远程仓库 | <https://git.omni-x.net/software/sirinembedos/sirinembedos> |
| 当前版本 | `7458c3a`（`main`，工作区干净，1126 个文件） |
| 许可 | Mozilla Public License 2.0（仓库根 `LICENSE`） |
| 平台 | STM32H7 / OmniCtrl 2 Pro，FreeRTOS + CMSIS-RTOS2（与 SkyWalker 的 Zephyr 不同） |

关键文档与源码：

| 文件 | 用途 |
|---|---|
| `Docs/SirinLink.md` | 协议入口（COBS/CRC、服务总表、SOURCE V2、CONFIG 索引） |
| `Source/Services/Parameters/SirinLink/README.md` | CONFIG 01–08 逐字段格式 |
| `Source/Services/SirinLink/Codec/Protocol.h` / `Protocol.c` | 帧头、CRC、编解码 |
| `Source/Services/SirinLink/Codec/COBS.c` | COBS 编解码 |
| `Source/Services/SirinLink/Codec/Link.c` | 路由、去重、应答 |
| `Source/Services/SirinLink/sirin_link_service.c` | 服务入口 |
| `Source/Services/Parameters/SirinLink/ParameterProtocol.c` | 参数协议 |
| `Tools/SirinLink/imu_telemetry.py` | 参考 Python 编解码（`pack_raw/unpack_raw/Decoder`） |
| `Tools/SirinLink/imu_capture.py`、`system_monitor.py` | 采集与系统监控参考 |
| `Tools/CmdLineTool/`（`srneos`） | 官方 Python CLI（pyserial/pylink/pyelftools，Python 3.11+） |

## 2. 线格式速查

```text
00 | COBS(raw) | 00
raw = header(12 B) | payload(0..480 B) | CRC32(4 B)
```

| 偏移 | 类型 | 字段 |
|---:|---|---|
| 0 | u8 | magic `0xA5` |
| 1 | u8 | version `2` |
| 2 | u8 | kind：REQUEST=0 / RESPONSE=1 / EVENT=2 |
| 3 | u8 | flags：bit0=MORE，其余必须 0 |
| 4 | u8 | service |
| 5 | u8 | message |
| 6 | u16 LE | payload 长度 0..480 |
| 8 | u32 LE | sequence（响应回填请求序号） |
| 12 | bytes | payload；RESPONSE 前 2 B 为 `status:u16 LE` |
| 12+N | u32 LE | CRC32，覆盖 header+payload，不含分隔符/COBS 字节/CRC 自身 |

- CRC 参数：poly `0x04C11DB7`（反射 `0xEDB88320`）、init/xorout `0xFFFFFFFF`、refin/refout true；`123456789` → `0xCBF43926`。
- 上限：payload 480 B，raw 496 B，COBS 区 498 B，含分隔符线帧 500 B。
- COBS 解码要跨串口 read 保留状态；坏 COBS/CRC/版本/长度丢弃，超长帧丢弃到下一分隔符再重新定界。

帧头 Python 打包：`struct.pack("<6BHI", 0xA5, 2, kind, flags, service, message, len(payload), sequence)`。

### 状态码（RESPONSE 的 u16 前缀）

| 值 | 名称 |
|---|---|
| 0x0000 / 0x0001 | OK / ACCEPTED（未完成） |
| 0x0101 / 0x0102 / 0x0103 | BAD_LENGTH / BAD_KIND / BAD_FLAGS |
| 0x0104 / 0x0105 | UNSUPPORTED_SERVICE / UNSUPPORTED_MESSAGE |
| 0x0106 / 0x0107 / 0x0108 | BUSY / CONFLICT / INVALID_ARGUMENT |
| 0x0109 / 0x010A / 0x010B | NOT_FOUND / TYPE_MISMATCH / OUT_OF_RANGE |
| 0x010C / 0x010D | STORAGE_ERROR / CALIBRATION_ERROR |
| 0x01FF | INTERNAL_ERROR |

`0xFFFF DEFERRED_INTERNAL` 是固件内部结果，不应作为线上最终响应。

### 请求去重（SDK 默认）

`(service, message, sequence)` + 请求指纹；完成重放缓存 4 条、TTL 2 s。同身份同内容未完成 → ACCEPTED；已完成且缓存有效 → 重放；同身份不同内容 → CONFLICT；活动表满 → BUSY。

## 3. 服务与消息表

| service | message | 方向/用途 |
|---|---|---|
| `0x00 SYSTEM` | 01 HELLO、02 QOS_GET、03 QOS_RESET、04 ECHO | 能力/计数/回显 |
| `0x01 EXEC` | 01 CALL | u16 command_id + 参数；延后 RESPONSE |
| `0x02 CONFIG` | 01 SCHEMA、02 READ、03 WRITE、04 SAVE、05 LOAD、06 STATE、07 IDENTITY、08 STABLE_IDS、09 STATIC_CALIBRATE、0A STATIC_STATUS | 业务参数/存储/校准 |
| `0x03 CONTROL` | 01 STATE | 主机→设备 EVENT：`channel:u16, generation:u32, deadline_us:u32, data[]`，不按请求应答 |
| `0x04 TELEMETRY` | 01 SUBSCRIBE、02 SAMPLE、08 IMU_STATUS、09 INS_STATUS | 专用二进制流 |
| `0x04 TELEMETRY` | 03..07 | SOURCE V1 |
| `0x04 TELEMETRY` | 10..14 | SOURCE V2 |

专用流 ID：`0x0001` 任务、`0x0002` ADC/系统、`0x0003` 托管循环、`0x0100` BMI、`0x0101` LSM、`0x0102` INS 姿态、`0x0103` 磁场、`0x0104` 气压。

### HELLO（service 0 / message 1）

空请求；成功响应正文 12 B：`u8 version, u8 qos_count, u16 max_payload, u32 caps(0x3F), u8 tx_slots, u8 request_cache, u16 0x000F`。
官方文档线帧样例（sequence=1）：

```text
00 03 a5 02 01 01 02 01 01 02 01 01 01 05 77 d0 27 dd 00
```

（COBS 解码后：`A5 02 00 00 00 01 00 00 01 00 00 00 77 D0 27 DD`，是 REQUEST，kind=0。）

## 4. CONFIG 参数协议（01–08）

请求/响应正文均**不含**外层 2 B status；多字节小端。参数类型：1=float32、2=int32、3=uint32（均 4 B）、4=bool（1 B，0/1）。

| 消息 | 请求 | 响应正文 |
|---|---|---|
| 01 SCHEMA | `u16 cursor, u8 max_count` | `u32 layout_hash, u16 total, u16 next, u8 count`；每项 `u16 index, u8 type, u8 registered, u8 value_size, u8 name_len, name, default, min, max`（按 type 编码） |
| 02 READ | `u8 count, u16 index[count]` | `u32 layout_hash, u8 count`；每项 `u16 index, u8 type, u8 size, value` |
| 03 WRITE | `u32 layout_hash, u8 count`；每项 `u16 index, u8 type, u8 size, value` | 8 B：`u32 layout_hash, u8 count, u8 failed_item, u8 status, u8 0` |
| 04 SAVE | 空 | 7 B：`u32 layout_hash, u16 count, u8 status`（延后完成） |
| 05 LOAD | 空 | 同 SAVE；失败保留 RAM |
| 06 STATE | 空 | 固定 32 B（版本、flags、compat、app_id、generation、saved_generation、storage_revision、last_load/save、计数） |
| 07 IDENTITY | 空 | 固定 28 B（版本、valid、StorageStatus、revision、20 B 序列号） |
| 08 STABLE_IDS | `u16 cursor, u8 max_count` | `u32 layout_hash, u16 total, u16 next, u8 count`，每项 `u16 index, u32 stable_id` |

- 分页：`next=0xFFFF` 表示结束，否则外层 flags 置 MORE。
- WRITE 只改 RAM；SAVE 才落盘；LOAD 与并发 WRITE 冲突返回 CONFLICT。
- 参数结果码（正文里的 ParametersStatus）与外层 SirinLink status 是不同枚举：0 OK、1 ERROR、2 INVALID_PARAM、3 NOT_FOUND、4 DUPLICATE、5 NO_SPACE、6 TYPE_MISMATCH、7 OUT_OF_RANGE、8 BUFFER_TOO_SMALL、9 PARSE_ERROR、10 EEPROM_ERROR、11 EEPROM_BUSY、12 BAD_DATA、13 LAYOUT_MISMATCH、14 CRC_ERROR、15 NOT_INITIALIZED、16 LOCKED、17 READ_ONLY、18 CONFLICT、19 TIMEOUT、20 DISABLED、21 CONTEXT_ERROR。
- 关闭存储能力时 SAVE/LOAD 返回 UNSUPPORTED_MESSAGE，READ/WRITE 仍可只用 RAM。

## 5. TELEMETRY SOURCE V2（0x10..0x14）

只读变量目录在启动期冻结；类型同上（1/2/3/4）。

| 消息 | 请求/事件正文 |
|---|---|
| 10 LIST V2 | `u16 cursor, u8 limit`；响应正文 9 B 头：`u32 catalogHash, u16 total, u16 next, u8 count`；每项 `u16 index, u8 type, u8 valueSize, u16 maxHz, u16 currentHz, u8 subscriptionVersion, u8 nameLen, u8 unitLen, name, unit`（无 NUL） |
| 11 SUBSCRIBE V2 | `u32 catalogHash, u8 count`，每项 `u16 index, u16 rateHz` |
| 12 DATA V2 | EVENT；16 B 头：`u32 catalogHash, u64 encodeTimeUs, u8 count, u8 reserved[3]=0`；每项 `u16 index, u8 type, u8 valid, u32 sequence, u64 sampleTimeUs, value` |
| 13 CANCEL V2 | `u32 catalogHash, u8 count`，每项 `u16 index` |
| 14 CANCEL_ALL V2 | `u32 catalogHash` |

- 订阅频率 5..1000 Hz、5 的倍数、不得超过变量 maxHz；V1+V2 合计 ≤8000 标量/秒；每包最多 16 项，DATA V2 包最大 336 B。
- 订阅成功响应正文 7 B：`u32 catalogHash, u8 activeCount, u16 totalRateHz`。
- 断连清理订阅，重连后需重新 LIST/SUBSCRIBE；`valid=0` 的值不能当正常测量；序号可回绕。
- 组包按目录 index 0..15 / 16..31 两半分组，`catalogHash` 变化必须重新 LIST。

## 6. 其他服务的边界

- **EXEC CALL**：`u16 command_id` + 参数；当前 HostCmd 延后执行限制输入 256 B、输出正文 128 B；业务命令由父项目注册（SirinEmbedOS 是 SDK，具体业务看引用它的工程）。
- **CONTROL STATE**：只更新控制邮箱，不自动执行/停止电机；时效由应用判断。上位机 MVP **不要**使用。
- **专用 IMU/INS 流**：记录 72/108/52/44 B，属高频传感器流；本仓库没有 INS，可按需实现 `0x0100`（BMI）或跳过，优先用 SOURCE V2。
- **静态校准 0x09/0x0A**：会写 EEPROM、阻塞约 5 s；MVP 不做。

## 7. Python 参考实现

`Tools/SirinLink/imu_telemetry.py`（MPL-2.0 仓库内）提供可对照的最小实现：

```python
HEADER = struct.Struct("<6BHI")
def pack_raw(service, message, sequence, payload=b"", kind=0):
    raw = HEADER.pack(0xA5, 2, kind, 0, service, message, len(payload), sequence) + payload
    return raw + struct.pack("<I", zlib.crc32(raw))
def pack(...): return b"\0" + cobs_encode(pack_raw(...)) + b"\0"
def unpack_raw(raw):  # 校验 magic/version/kind/flags/长度/CRC
    ...
class Decoder:        # 跨 read 的 0x00 定界状态机，498 B 上限丢帧
    def feed(self, data): ...
```

- 参考脚本是 CDC1 监视器；协议层只依赖标准库，GUI 客户端可以只借鉴 `pack_raw/unpack_raw/Decoder` 的语义。
- 官方 CLI `srneos`（Python 3.11+，pyserial/pylink-square/pyelftools）已实现参数读写、SOURCE V2 采集等，可作为行为对照，但不要直接依赖其内部模块。
- 若复制上述 Python 文件/片段，需保留 MPL-2.0 声明；更稳妥的是按线格式重写编解码（约 100 行）。

## 8. 本仓库接入点（skywalker_code）

### 8.1 诊断口

| 项 | 值 |
|---|---|
| 设备 | `diagnostic-uart = &uart7`（`config/vehicle/installed/common.overlay:4`） |
| 引脚/速率 | PE8 TX / PE7 RX，921600 8N1（`common.overlay:16-19`） |
| DMA | TX 5/80、RX 7/79（`boards/damiao/dm_mc02/dm_mc02.dts:283-292`） |
| 应用使能 | `config/vehicle/installed/gimbal.conf:10` = y；`base.conf:22` = n（底盘未覆盖，默认关） |
| 现有实现 | `lib/robotics/vehicle_diagnostics.cpp`：VOFA JustFloat / 1 Hz 文本 / off，`mode=`/`period=` ASCII 指令；已改为 `uart_tx` 异步 DMA + `__nocache` 缓冲，worker 优先级 12 |
| 帧 | 云台紧凑帧 132 B（schema 113，32×float）；底盘 legacy 200 B（19+30×float） |

### 8.2 线程优先级（云台 app）

`motor 1 / IMU RX 2 / main 3 / command 5 / 板间·视觉·导航·遥控·裁判 6 / 状态灯 12 / 诊断 worker 12 / log 14`。SirinLink 服务线程建议 **8**（低于通信、高于诊断/LED），且不得阻塞 1 kHz 控制。

### 8.3 资源

- 当前 `sentry_gimbal`：text ≈ 238 KB，bss ≈ 148 KB；H723 为 1 MB Flash / 564 KB RAM。
- 无 NVS/settings/flash 参数存储配置；**本任务不做设备端持久化**，CONFIG SAVE/LOAD 固定返回 UNSUPPORTED；需要跨重启保存的是上位机的视图配置（JSON），不是 MCU 业务参数。
- USB：`cdc_acm_uart0` 已用于视觉 AB 协议（`gimbal.overlay:10`，`CONFIG_USB_DEVICE_STACK_NEXT=y`，`CONFIG_CDC_ACM_SERIAL_INITIALIZE_AT_BOOT=y`）；没有第二条 CDC。ECM/mDNS 需要复合设备或改 USB 拓扑。

### 8.4 带宽估算

| 链路 | 有效字节率 |
|---|---:|
| UART7 115200 8N1（降级） | 11.52 kB/s |
| UART7 921600 8N1（默认） | 92.16 kB/s |

DATA V2 16 变量：16 B 头 + 16×20 B = 336 B；加 12 B header + 4 B CRC + 2 B 分隔符 + COBS 开销 ≈ 356 B/帧。
- 20 Hz ≈ 7.1 kB/s（115200 可跑，约 62%）
- 50 Hz ≈ 17.8 kB/s（115200 不够，921600 轻松）
- 100 Hz ≈ 35.6 kB/s（921600 可跑）

8 变量：≈ 194 B/帧；50 Hz ≈ 9.7 kB/s（115200 约 84%，仅降级可用）；100 Hz ≈ 19.4 kB/s（921600 余量充足）。

## 9. 许可与复用边界

| 事项 | 结论 |
|---|---|
| 复制 SirinEmbedOS C 源到本仓库 | **不要**（MPL-2.0 文件级 copyleft，且架构是 FreeRTOS/HAL） |
| 按线格式重写 | 允许；协议字段是事实，代码独立实现 |
| 复制 Python 参考 | 允许但需保留 MPL-2.0 声明；发布修改需按 MPL 提供源 |
| 引用文档表格 | 用于内部资料/任务书可以，注明来源；不要把整篇文档复制进产品代码 |
| 官方 `srneos` CLI | 可安装使用/对照行为，不把其内部模块作为运行时依赖 |

## 10. 待核实 / 开放问题

1. SirinEmbedOS 的 GitLab 是否需要账号/是否允许公开镜像；本地 `7458c3a` 是否就是视频对应版本。
2. 其 UDP/SirinLink 变体（无 COBS）与本仓库无关，不要混用。
3. 921600 在目标 DAPLink/USB-TTL 上的稳定性（默认 921600；不稳时降回 115200 并同步上位机）。
4. 底盘诊断量能否经板间链路稳定转发到云台板；能则单板接入，不能则 `CONFIG_SKYWALKER_SIRIN_LINK` 按应用可选编译。
5. ~~参数持久化~~：本任务不做设备端持久化；上位机负责视图配置保存与 CSV/原始字节录制。
6. 上位机平台：Qt 6/QML 桌面优先；移动端 USB 串口受限，后续走网络传输（P3）。
