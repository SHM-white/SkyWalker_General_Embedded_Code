# 达妙 J4310 CAN 电机驱动

本页说明 `J4310_2EC_V1_1` 三种持久模式的配置、反馈路由、故障握手和协议角展开。

应用周期写目标，总线线程异步握手。输出轴用 rad、rad/s，力矩用 N·m。持久模式和 PMAX、VMAX、TMAX 须与驱动器一致。清错与使能分别等待对应 TX 完成后的反馈。

**源码**　[配置工厂](../../../include/drivers/motor/dm_motor.hpp) · [协议枚举](../../../include/drivers/motor/dm_protocol.hpp) · [帧编解码](../../../drivers/motor/dm/dm_protocol.cpp) · [角度与确认](../../../drivers/motor/motor.cpp) · [协议调度](../../../drivers/motor/can_bus.cpp)

## 选模式和配置

启用 `CONFIG_CAN`、`CONFIG_SKYWALKER_DRIVER_MOTOR` 和 `CONFIG_SKYWALKER_MOTOR_DM`。`id` 范围 1–15。选择工厂只决定主控编解码方式，驱动器的持久模式需事先配置。

| `dm::ControlMode` / 工厂 | 标准控制 ID | DLC 与载荷 | `Motor` 入口 |
| --- | --- | --- | --- |
| `Mit` / `j4310Mit` | `id` | 8，P16、V12、Kp12、Kd12、T12 | `setMit(cmd)` 或 `setTorque(nm)` |
| `PositionVelocity`（PosVel）/ `j4310PositionVelocity` | `0x100 + id` | 8，两个小端 float32，位置与非负速度上限 | `setPositionVelocity(rad, max_rad_s)` |
| `Velocity` / `j4310Velocity` | `0x200 + id` | 4，一个小端 float32，有符号速度 | `setVelocity(rad_s)` |

```cpp
#include <drivers/motor/motor.hpp>
using namespace skywalker::motor;

static Motor joint{dm::j4310Mit({
    .id = 1, .master_id = 0x11,
    .position_max_rad = 12.5f, .velocity_max_rad_s = 30.0f,
    .torque_max_nm = 10.0f, .torque_limit_nm = 1.0f,
})};
```

本段沿用 [MIT 样例](../../../samples/motor/dm_mit_control/src/main.cpp)的协议量程，示例软件上限 `torque_limit_nm` 单独设为 1 N·m，样例源码为 10 N·m。三个协议量程均需有限且为正，软件上限满足 `0 < torque_limit_nm ≤ TMAX`。`setTorque()` 产生仅含前馈力矩的 MIT 命令，其余工程量为零。`setMit()` 的软件上限约束 `torque_ff_nm`，驱动器内部的 Kp、Kd 还会产生额外作用。

| `Timing` 参数 | 默认值 | 用途 |
| --- | ---: | --- |
| `feedback_timeout_ms` | 50 ms | 判断反馈新鲜度 |
| `command_timeout_ms` | 20 ms | 检查目标写入年龄 |
| `enable_timeout_ms` | 3000 ms | 单次协议等待上限 |
| `retry_interval_ms` | 100 ms | 协议重试间隔 |

## 位布局与共享 master_id

`master_id` 是标准反馈 ID，范围 `0x000–0x7FF`。总线先按反馈 ID 筛选，再按 `B0` 低四位分发。两台 DM 可共享反馈 ID，但帧内 ID 必须不同。控制 ID 不得重复或撞上任一反馈 ID。例如 Velocity ID 1 的 `0x201` 会与 DJI M3508 ID 1 的反馈冲突。

| 字节 | MIT TX（高位先行） | 三种模式共用 RX（DLC 8） |
| --- | --- | --- |
| B0 | P[15:8] | 高 4 位状态，低 4 位电机 ID |
| B1 | P[7:0] | P[15:8] |
| B2 | V[11:4] | P[7:0] |
| B3 | V[3:0]、Kp[11:8] | V[11:4] |
| B4 | Kp[7:0] | V[3:0]、T[11:8] |
| B5 | Kd[11:4] | T[7:0] |
| B6 | Kd[3:0]、T[11:8] | MOS 温度 °C |
| B7 | T[7:0] | 转子温度 °C，同时发布为 `feedback.temperature_c` |

每个拼接字节先列高位。P、V、T 分别以 ±PMAX、±VMAX、±TMAX 映射，Kp 为 0–500，Kd 为 0–5。令 `M = 2ⁿ − 1`，编码先检查范围，再将 `(x − min) × M / (max − min)` 向零截断并限制到 M。解码为 `raw × (max − min) / M + min`。

`DriveStatus` 的 `0x0` 为 `Disabled`，`0x1` 为 `Enabled`。`0x8–0xE` 依次为过压、欠压、过流、MOS 过温、电机过温、通信丢失、过载。其余值映射为 `Unknown`，也按故障处理。查看 `native_drive_status_valid` 和 `native_temperatures_valid` 后再读原始状态和两路温度。

## 协议恢复与 ±PMAX 展开角

### 特殊帧与确认顺序

特殊帧沿用当前模式的控制 ID，DLC 为 8，B0–B6 均为 `FF`。

| B7 | `SpecialCommand` | 使用时机 |
| --- | --- | --- |
| `0xFB` | `ClearError` | 仍请求运行且有新鲜故障状态 |
| `0xFC` | `Enable` | 无新鲜故障或清错已确认，尝试激活 |
| `0xFD` | `Disable` | 用户停止或清错后的探测 |
| `0xFE` | `SaveZero` | 仅协议层提供，自动恢复和 `reseedPosition()` 都不会发送 |

```mermaid
flowchart TD
    Start["持续请求运行，当前未激活"] --> Fault{"有新鲜的驱动故障？"}
    Fault -->|"有"| Clear["ClearError (0xFB)<br/>记录 TX 完成回调序号 c"]
    Clear --> Check{"Disabled 且 RX 序号大于 c？"}
    Check -->|"确认"| Enable["Enable (0xFC)<br/>记录 TX 完成回调序号 e"]
    Fault -->|"无"| Enable
    Enable --> Ready{"Enabled 且 RX 序号大于 e？"}
    Ready -->|"确认"| Active["Active<br/>enable_generation 递增"]
    Check -->|"未确认"| Wait["忽略旧确认，必要时探测<br/>尝试超时后按间隔重试"]
    Ready -->|"未确认"| Wait
    Wait --> Start
    Active -->|"再次报告故障"| Start
    Rx["每个被接收的反馈<br/>按 callback_order 去除旧事件"] --> Status["状态字段用于确认握手"]
    Status -.-> Check
    Status -.-> Ready
    Rx --> Raw["P16 → native_position_rad<br/>首帧保留原始角，计数为 0"]
    Raw --> Diff{"后续 raw − previous"}
    Diff -->|"小于 −PMAX"| Up["native_wrap_count 加 1"]
    Diff -->|"大于 +PMAX"| Down["native_wrap_count 减 1"]
    Diff -->|"其余"| Same["计数不变"]
    Up --> Angle["native_unwrapped_position_rad<br/>raw + count × 2 × PMAX"]
    Down --> Angle
    Same --> Angle
    Keep["disable() / reseedPosition()<br/>均保留原始角和跨度计数"] -.-> Angle
```

DM 允许同一毫秒内的多帧反馈，`callback_order` 必须递增，接收时间不能回退。清错探测可发 `Disable`，使能探测用中性目标。MIT 各工程量置零，Velocity 速度置零，PosVel 使用已知原生位置和零速度上限，缺少位置就跳过。进入 `Active` 后有 100 ms 宽限，随后再收到 `Disabled` 会记录 `UnexpectedDisabled`。用户取消运行时中止自动尝试，详见[停止进度](motor.md)。

### 区分三种位置读数

| 位置读数 | 本例 PMAX = 12.5 rad 时的含义 |
| --- | --- |
| `native_position_rad` | 本次协议角，跨边界可能从 +12.4 跳到 −12.4 rad |
| `native_unwrapped_position_rad` | 跨度为 25 rad，向上跨界后 `−12.4 + 25 = 12.6` rad。跨度与机械一圈 `2π` 不同 |
| `feedback.position_rad` | 首帧相对位置为 0，正常时累计修正过的差分。参考丢失后需由已知连续坐标重设 |

展开计数在反馈间断时也保留，但相邻读数无法辨识超过半跨度的真实运动。间断或设备重启后要独立判断坐标是否仍可信。

## 相关文档

[DM API](../../api/motor-dm.md) · [原生速度](../../../samples/motor/dm_velocity_control/) · [原生位置速度](../../../samples/motor/dm_position_control/) · [MIT 软件速度环](../../../samples/motor/dm_mit_velocity_control/) · [MIT 软件位置环](../../../samples/motor/dm_mit_position_control/)
