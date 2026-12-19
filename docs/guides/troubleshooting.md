# 故障排查

> **定位**：按“声光分诊 → 配置构建 → 总线电机 → 通信授权 → 传感算法”顺序排查现场异常，把表象映射到唯一负责该行为的模块或参数。  
> **权威源码 / 配置**：[BoardIndicator](../../include/robotics/vehicle/board_indicator.hpp) · [RunStatus / WaitReason](../../include/robotics/execution/run_status.hpp) · [CanBus](../../include/drivers/motor/can_bus.hpp) · [底盘遥测与 BigYawGate](../../applications/sentry_chassis/src/chassis_telemetry.hpp) · [云台应用](../../applications/sentry_gimbal/src/gimbal_app.cpp)  
> **核心参数 / 不变量**：负返回码均为标准 `-errno`。板间 v4 链路速率为 `1 Mbps (1000000 8N1)`，诊断口 UART7 为 `921600 8N1`，DR16 为 `100000 8E1`。电机与 IMU 加热参数全部在 C++ 结构体中配置，`dts/bindings/` 仅包含仿真用 `sim/` 绑定。

## 现场快速分诊决策树

```mermaid
flowchart TD
    Boot["上电或运行异常"] --> CheckInd["第一步：看 WS2812 灯色 + 听无源蜂鸣器"]

    CheckInd -->|"红常亮 + 4000 Hz 双响<br/>(EStop)"| ActEstop["保持停机，先查急停输入与动力支路"]
    CheckInd -->|"红快闪 150/150 ms + 高低音交替<br/>(InitFault / Fault)"| ActInit["查首个初始化错误、power1 供电、<br/>车型确认项、CAN/串口就绪与 DMA"]
    CheckInd -->|"琥珀双闪 + 3200 Hz 两短鸣<br/>(LinkLost)"| ActLink["查 DR16 (UART5 100000 8E1) 或<br/>对板供电、交叉线与 1 Mbps 板间链路"]
    CheckInd -->|"蓝慢闪 350/350 ms + 2800 Hz 三短鸣<br/>(SensorFault / Recovering)"| ActSens["查电机供电/CAN ID、BMI088 SPI2、<br/>头部 IMU CAN3 与 CycleInvalid 超时"]
    CheckInd -->|"琥珀常亮 + 2400 Hz 单短鸣<br/>(Disarmed / Permission)"| ActDis["查遥控拨杆解锁、归中条件与操作许可"]
    CheckInd -->|"绿常亮或青闪 100/900 ms<br/>(Ready / Running)"| ActRun["核对各轴 Active、电机在线位图<br/>与上层目标是否持续生产"]

    ActEstop --> UartDiag["第二步：连 UART7 921600 8N1<br/>发 mode=log / mode=vofa 或接 SirinLink V2<br/>核对错误码、BigYawGate 与 WaitReason"]
    ActInit --> UartDiag
    ActLink --> UartDiag
    ActSens --> UartDiag
    ActDis --> UartDiag
    ActRun --> UartDiag
```

声光完整时序与运行期 UART7 模式切换指令见 [声光诊断与遥测观测](debugging.md)。

## 1. 配置、构建与烧录

| 现象 | 检查与处理 |
| --- | --- |
| 找不到 board | 必须在 west workspace 内构建；核对 `zephyr/module.yml` 与 board 标识（`dm_mc02/stm32h723xx` 或 `rm_typec/stm32f407xx`）。 |
| 驱动或库源码未参与编译 | 检查 `build/<name>/zephyr/.config` 中对应 `CONFIG_SKYWALKER_*` 开关；CMake 严格按 Kconfig 条件挂载子目录。 |
| `__device_dts_ord` 链接错误 | 检查合并后的 `build/<name>/zephyr/zephyr.dts`：目标外设节点（CAN/UART/SPI/PWM/alias）是否 `status = "okay"`、alias/phandle 是否匹配、对应驱动 Kconfig 是否开启。 |
| 误以为缺少电机或 IMU 加热 DT binding | 电机参数与 `ImuHeater::Config` 均已收敛至 C++ 配置结构体，`dts/bindings/` 仅保留 `sim/`；设备树只需提供标准 CAN/PWM/SPI/UART 节点与 alias。 |
| C++ 链接错误或线程栈溢出 | 确认启用 `CONFIG_CPP=y`、`CONFIG_STD_CPP20=y`、`CONFIG_REQUIRES_FULL_LIBCPP=y`，并适当调大主栈或模块线程栈（如 `CONFIG_MAIN_STACK_SIZE`、`CONFIG_SKYWALKER_COMMAND_STACK_SIZE`）。 |
| 修改 overlay / conf 后行为不变 | 使用独立 `-d` 目录或执行 `west build -p always` 清除旧 CMake cache，烧录时确认 `-d` 指向刚编译的目录。 |
| `no runners.yaml found` | 重新执行 pristine build，检查 `build/<name>/zephyr/runners.yaml`。 |
| OpenOCD 无法连接目标板 | 核对 USB 权限、目标板供电、SWDIO/SWCLK/GND（WSL 需先 USB 透传）；MC02 构建时按调试器指定 `-DSKYWALKER_OPENOCD_PROBE=cmsis-dap` 或 `stlink` / `stlink-hla`；`rm_typec` 无板载调试器，必须接外部探针。 |
| 诊断串口无输出或乱码 | 核对 UART7 波特率 **921600 8N1**（PE8 TX 共地）、是否与默认 `Vofa` 二进制流混淆（发 `mode=log\n` 或按 JustFloat 解析），并确认没有第二个工具同时占用串口。 |

## 2. CAN 与电机硬件层

带载测试前建议按顺序推进：`samples/motor/can_smoke` → 原生模式单电机样例 → 软件闭环样例 → 整车应用。

| 现象 | 常见原因与排查 |
| --- | --- |
| 反馈一直 `Offline` | CAN 控制器未 `start()`、CANH/CANL 接反或漏终端电阻、波特率非 `1000000`、电机供电未开、C++ 中的 `id` / `master_id` 与实物不符。 |
| DJI 有反馈但始终 `Disabled` | 反馈时间戳超期（`feedback_timeout_ms`）、电机未 `attach` 到 `CanBus`、GM6020 未确认电流模式（`current_mode_confirmed`），或设备处于 `Fault`。 |
| DM 使能超时 | 动力电源未通、`master_id` 反馈路由错误、C++ 的 `PMAX`/`VMAX`/`TMAX` 与达妙上位机持久化参数不一致，或控制模式（MIT / 速度 / 位置速度）不匹配。 |
| 返回 `-ERANGE` | effort、速度、温度、`dt` 或控制配置超出合法范围，或应用限幅超过协议量程上限。 |
| 多台电机互相干扰 | 同一物理 CAN 创建了多个 `CanBus`、DJI 命令 ID/槽位冲突，或 DM 的 `(master_id, motor_id)` 冲突。 |
| 位置或速度差一个减速比 | 电机驱动反馈已按 `gear_ratio` 换算到输出轴，应用层切勿重复除一次减速比。 |
| 位置零点偏移 | GM6020 核对 `VehicleCalibration` 中的 `encoder_zero_ticks`（注意 `steer_zero_ticks_by_id` 按 ID 索引而模块数组按 FL/FR/RL/RR 排列）；统一封装检查 `PositionReference` 来源。 |

## 3. 统一电机封装错误码速查

现行生命周期为 `configure → enable（持续运行意图）→ update/commit`；`MotorState` 仅包含 `Offline / Disabled / Enabling / Active / Fault` 五态，已无旧版 `Ready` / `resume` 阶段。单轴恢复由底层自动推进，排障时重点对比 `enabled_requested`、`feedback_fresh`、`output_permitted`、`last_fault` 与 `retry_count`。

| 返回码 / 状态 | 含义与处理 |
| --- | --- |
| `-EACCES` | 控制器未 `configure()`、写入者 producer 不匹配，或当前权限不允许。 |
| `-EAGAIN` | 正常等待：正在等待首帧反馈、CAN 控制器恢复或使能稳定窗口；继续保持周期调用。 |
| `-ESTALE` / `-EHOSTDOWN` | 反馈已超过 `feedback_timeout_ms`，或底层驱动状态当前不可输出。 |
| `-ERANGE` | `dt`、速度、温度、effort 或控制参数越界（含非有限值 `NaN`/`Inf`）。 |
| `-EALREADY` | 对同一对象重复调用 `configure()` / `init()` / `start()`。 |
| `telemetry.output_valid == false` | 本轮 `update()` 未产生可用控制量；禁止沿用上一周期 effort。 |

## 4. 通信、遥控、裁判与板间 v4

| 现象 | 检查与处理 |
| --- | --- |
| `uart_stm32` 报 `-EFAULT`（nocache 错误） | STM32H7 开启 D-Cache 后 DMA 缓冲落在普通内存；为每路串口单独定义 `static AsyncUart::DmaBuffers ... __nocache`。详见 [UART DMA 指南](uart-dma.md)。 |
| `RemoteReceiver` 处于 `NotStarted` / `InitFailed` | 核对是否调用 `start()` 并检查返回值；`InitFailed` 时读 `uart_error`（设备就绪、`CONFIG_UART_ASYNC_API`、`__nocache` DMA、串口独占），修复后需重启。 |
| `RemoteReceiver::snapshot()` 返回 0 但无遥控 | 返回 `0` 仅表示快照复制成功；必须检查 `remote.stamp.valid`、`remote.online` 与有效帧年龄。 |
| DR16 一直离线 | 核对 UART5（MC02 PD2）/ USART3（Type-C PC11）参数为 **100000 8E1**、硬件电平反相链路、18 字节帧长与 `offline_timeout_ms`。 |
| 裁判在线但无发射/底盘权限 | 核对编译期选择的是 `CONFIG_SKYWALKER_REFEREE_RM2027`（默认）还是 `CONFIG_SKYWALKER_REFEREE_RM2026`，以及 `0x0201` 权限帧 CRC 是否通过。 |
| 板间 v4 反复掉线或丢包 | 核对云台 USART10 ↔ 底盘 USART1 的 TX/RX 交叉、共地、波特率 **1 Mbps（1000000 8N1）**、两板角色不冲突、CRC16 与单调序号。 |
| 对端重启后短暂拒绝执行 | 板间携带随机 `boot_id`，对端复位导致 `boot_id` 变化时会清空旧状态并重新同步，属于预期保护；频繁变化需查对板供电与看门狗/复位。 |
| `AsyncUart::read()` 返回 `-EOVERFLOW` 后长期不恢复 | `-EOVERFLOW` 代表 RX 队列溢出或代际跳变；调用方**必须**立即执行 `parser.discardPartial()` 再等待下一帧，不可继续拼接残留半帧。 |
| 急停锁存清不掉 | 必须先释放物理/逻辑急停输入，再显式触发一次 `clear_estop`；清除后仍需新的有效命令与目标，不会自动恢复运动。 |
| 机构一直不动（无全局 `active_reasons`） | 已取消全局汇总对象；分别检查输入源年龄、机构许可，以及下方底盘遥测的 `BigYawGate` 与执行器 `WaitReason`。 |

### `BigYawGate` 与 `WaitReason` 速查（底盘 schema 109 / SirinLink V2）

底盘 `BigYawStopTracker` 在 `requested` 或 `armed` 下降沿锁存最近一次停机现场（VOFA `I18`/`I13` 为锁存值，`I20`/`I21` 为实时值；注意主动停止也会覆盖锁存，分析前请先保存波形）：

| 枚举 | 数值与名称 | 含义与首查项 |
| --- | --- | --- |
| `BigYawGate`（`I18` / `I20`） | `0 None` | 入口未阻断，继续查下方 `WaitReason` |
| `BigYawGate` | `1 PeerDisabled` | 对端发送 Disabled，查云台解锁授权与小 Yaw 输出 |
| `BigYawGate` | `3 BodyGyro` | 车体陀螺仪无效，查底盘 BMI088（`I25`） |
| `BigYawGate` | `4 PeerImu` | 世界航向跟随器报错，查 `I22–I24`、载体 IMU 样本年龄与参考代次 |
| `BigYawGate` | `5 MissingRequest` | 大 Yaw 请求缺失或已由端点清除，查 `I10` 与板间心跳 |
| `WaitReason`（`I13` / `I21`） | `0 None` / `1 Command` | 无等待 / 检查控制模式、速度范围与命令源年龄 |
| `WaitReason` | `2 Transport` / `3 Feedback` | 检查对端在线与 `boot_id` / 检查 CAN3 反馈、使能与输出许可 |
| `WaitReason` | `4 Reference` / `5 Configuration` | 检查会话切换或参考失效 / 检查初始化与后端配置 |
| `WaitReason` | `6 Drive` / `7 Power` / `8 Cycle` | 检查电机使能或暂存失败 / 检查功率许可 / 检查首轮、时钟停滞或周期超过 `20000 µs` |

## 5. IMU、温控与数学库

| 现象 | 检查与处理 |
| --- | --- |
| 姿态 EKF 不收敛或发散 | 确认上电静置完成零偏采样、核对传感器到车体的安装四元数方向、`dt` 稳定性、加速度计模长，以及 EKF 4/3 维度配置。 |
| Yaw 在 `±π` 处跳变 | IMU/EKF 对外输出为包角 `[-π, π]`，连续旋转目标须在应用层自行解包或使用航向差函数。 |
| IMU 温控加热不工作 | 确认开启 `CONFIG_SKYWALKER_IMU_HEATER=y`，检查 `ImuReceiver` 诊断中的 `heater_init_error` / `heater_error` / `heater_duty`；核对板级设备树 `imu-heater` PWM 节点（MC02 为 `pwm_heat` 通道 4 / 20 ms 周期，Type-C 为通道 1 / 20 ms 周期）以及 C++ 中 `ImuHeater::Config` 的目标温度（默认 50 °C / 上限 65 °C）与温度超时（200 ms）。 |
| 运行 Kalman 或打印日志时栈溢出 | Kalman 临时矩阵与 C++ 格式化均消耗栈空间，结合 `zephyr.map` 或线程栈水印调大对应线程栈。 |

## 6. 上电安全底线

任何带电排查必须同时满足：**机构架空或脱离负载、调低电流/力矩限幅、手边保留物理动力断电开关**。软件 `stop()` / `disable()` 不等于机械抱闸；CAN 控制器自动恢复成功也不代表可以直接重新下发大幅值目标——务必先确认传感器反馈、权限状态与新周期命令，再逐步放开限幅。
