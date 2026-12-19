# DJI CAN 电机驱动

配置 M3508、M2006 或 GM6020，按标准 CAN ID 和槽位定位共享电流命令与单轴反馈。

应用周期写 **A**，总线 I/O 线程收发。输出轴位置 rad、速度 rad/s，默认命令 10 ms、反馈 20 ms 超时。

逐槽判断输出资格。GM6020 仅支持电流模式，确认固件配置后才可设 `current_mode_confirmed = true`。

**源码**　[型号配置](../../../include/drivers/motor/dji_motor.hpp) · [帧接口](../../../include/drivers/motor/dji_protocol.hpp) · [编解码](../../../drivers/motor/dji/dji_protocol.cpp) · [反馈换算](../../../drivers/motor/motor.cpp) · [共享帧构建](../../../drivers/motor/can_bus.cpp)

## 型号与 ID

| 工厂 / `dji::Model` | 电机 ID | 反馈 ID | 协议满幅 A / raw | 默认减速比 | 温度 |
| --- | --- | --- | --- | ---: | --- |
| `m3508` / `M3508C620` | 1–8 | `0x200 + id` | 20 / 16384 | 19 | 有 |
| `m2006` / `M2006C610` | 1–8 | `0x200 + id` | 10 / 10000 | 36 | 无 |
| `gm6020` / `GM6020Current` | 1–7 | `0x204 + id` | 3 / 16384 | 1 | 有 |

| 配置项 | 约束 |
| --- | --- |
| `current_limit_a` | 有限正数，不能超过型号的协议满幅。默认 0，须显式填写 |
| `gear_ratio` | 电机轴转数除以输出轴转数。M3508 和 M2006 按实际传动填写，`gm6020()` 固定为 1 |
| `encoder_zero_ticks` | GM6020 单圈零点，取值 0–8191 |
| `current_mode_confirmed` | GM6020 默认 `false`，确认电流模式后设为 `true` |

`dji::describe()` 返回 ID 与槽位，`CanBus::start()` 校验完整配置。例如 GM6020 ID 1 与 M3508 ID 5 的反馈都是 `0x205`，同总线会报 `-EADDRINUSE`。

## CAN 共享帧的四槽打包与单槽隔离

```mermaid
flowchart LR
    Low["ID 1 / 2 / 3 / 4<br/>slot = id − 1"] --> L1["M3508 / M2006 · 0x200<br/>槽 0 / 1 / 2 / 3"]
    Low --> L2["GM6020 · 0x1FE<br/>槽 0 / 1 / 2 / 3"]
    High["ID 5 / 6 / 7 / 8<br/>slot = id − 5"] --> H1["M3508 / M2006 · 0x1FF<br/>槽 0 / 1 / 2 / 3"]
    High -->|"仅 ID 5–7"| H2["GM6020 · 0x2FE<br/>槽 0 / 1 / 2，槽 3 固定为零"]
    L1 --> Ex["例：同一批次的 0x200<br/>四槽初值均为零"]
    Ex --> Ok["ID 1 / 3 / 4 有效<br/>填入各自的有符号电流"]
    Ex --> Lost["ID 2 离线<br/>仅槽 1 保持 0"]
    Ok --> Wire["槽 0：I1 ｜ 槽 1：0 ｜ 槽 2：I3 ｜ 槽 3：I4<br/>每槽两字节，高字节在前"]
    Lost --> Wire
```

I/O 线程为同一命令 ID 只建一个发送单元。即使由某轴 `disable()` 触发安全帧，也会为同帧其他轴重新判断有效性并保留可用命令。共享物理 CAN 故障的处理见[公共电机模型](motor.md)。

## 8 字节对照与换算

经典标准数据帧，DLC 为 8。下表按从 0 开始的字节索引排列。TX 每槽为大端有符号 16 位数，RX 多字节字段同样高字节在前。

| 字节 | TX 共享命令 | RX 单轴反馈 | 解码后用途 |
| --- | --- | --- | --- |
| 0–1 | 槽 0 | `encoder`，无符号，0–8191 | 越界拒收整帧 |
| 2–3 | 槽 1 | `speed_rpm`，有符号 | `velocity_rad_s = rpm × 2π / (60 × gear_ratio)` |
| 4–5 | 槽 2 | `current_raw`，有符号 | 在原始满幅内才置 `FeedbackCurrent` |
| 6 | 槽 3 高字节 | `temperature_raw` | 支持温度的型号按 °C 发布 |
| 7 | 槽 3 低字节 | 未使用 | 解码器忽略 |

| 方向 | 公式与边界 |
| --- | --- |
| 命令 A → raw | `lround(I_A × raw_max / protocol_max_A)`。软件限幅只用于拒绝越界值，不改变比例 |
| 反馈 raw → A | `current_a = current_raw × protocol_max_A / raw_max` |
| 示例 | M3508 ID 3 的 +1 A 量化为 819，字节 4–5 为 `03 33`。−1 A 对应 −819，即 `FC CD` |

## 选用位置字段

先保存一次 `snapshot()`，在同一副本上检查 `feedback_fresh` 和 `feedback.valid` 的对应位。调试原始值时看 `native_dji_feedback_valid` 与 `native_dji_feedback`，同一轴时间戳未严格递增的帧会被拒绝。

| 字段 | 坐标与计算 | 断流后 |
| --- | --- | --- |
| `position_rad` | 三型号首帧为 0。相邻编码器差大于 4096 减 8192，小于 −4096 加 8192，恰为 ±4096 时保留原符号。累计 tick 再乘 `2π / (8192 × gear_ratio)` | 连续参考失效后等待可信 `reseedPosition()`，同时检查 `position_reference_valid` |
| `absolute_position_rad` | 仅 1:1 GM6020。将 `encoder − encoder_zero_ticks` 折到 `[-4096,4096)`，乘 `2π / 8192` 得 `[-π,π)`。固定零点范围 0–8191 | 有新鲜 `FeedbackAbsolutePosition` 即可重建最近目标，无需恢复多圈计数 |

## 最小 C++20 调用

启用 `CONFIG_CAN`、`CONFIG_SKYWALKER_DRIVER_MOTOR`、`CONFIG_SKYWALKER_MOTOR_DJI`。下面假定设备树启用了 `can1` 且仅挂这一轴，示范直接电流目标。调用一次 `prepare()`，成功后周期调用 `tick()`。

```cpp
#include <drivers/motor/can_bus.hpp>
#include <zephyr/devicetree.h>
using namespace skywalker::motor;

static Motor drive{dji::m3508({.id = 3, .current_limit_a = 1.0f})};
static CanBus bus{DEVICE_DT_GET(DT_NODELABEL(can1))};

int prepare() {
    const int rc = bus.attach(drive);
    return rc < 0 ? rc : bus.start();
}

int tick(bool run, float current_a) {
    int rc = run ? drive.enable() : drive.disable();
    if (run && rc == 0) {
        rc = drive.setCurrent(current_a);
        if (rc < 0) (void)drive.disable();  // 本例在非法输入时取消该轴
    }
    const auto publication = bus.commit();
    return rc < 0 ? rc : publication.error;
}
```

反馈闭环计算请用带 `sampled.enable_generation` 的重载或[电机控制器](../control/motor-control.md)。查阅 [DJI API](../../api/motor-dji.md)、[速度样例](../../../samples/motor/dji_speed_control/src/main.cpp)和[位置样例](../../../samples/motor/dji_position_control/src/main.cpp)。
