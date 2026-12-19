# 哨兵云台应用

> **定位**：查拨杆与键鼠、视觉接管、两套 IMU 的分工和云台响应曲线。  
> **权威源码**：[gimbal_app.cpp](src/gimbal_app.cpp) · [rc_control_adapter.hpp](../../include/robotics/command/rc_control_adapter.hpp) · [command.cpp](../../lib/robotics/command.cpp) · [head_imu_tracker.cpp](src/head_imu_tracker.cpp)  
> **关键参数 / 不变量**：主循环 1 ms，板间控制提交与 AB 反馈周期 2 ms。无 RC 首帧时默认 Navigation。

[main.cpp](src/main.cpp) 用 `activeCalibration()` 构造静态 [GimbalApp](src/gimbal_app.hpp)，调用 `init()` 和 `run()`。查[九步主循环](../../docs/applications/main-loop-flow.md)可定位每次快照、授权、分配和提交。

> **上电前**　隔离动力、支撑 Pitch、清空供球机构并准备断电。正式配置允许非 Down 有效帧建立授权，手动右 Up 可请求连续供球。裁判许可和热量门控当前均关闭。先按[分阶段入口](../../samples/bringup/README.md)核对安装、方向和行程。

## 拨杆、视觉与巡航

左 Down 对所有合法右杆位置都停止并撤权。其余六种组合如下。图中“掉线”专指 DR16，导航串口、视觉和板间各有独立时效。

```mermaid
flowchart TD
    A{"左拨杆或 RC 状态"} -->|Down| S["Safe · 撤权"]
    A -->|Up| M{"手动 · 右拨杆"}
    M -->|Middle| M1["摇杆与键鼠合并"]
    M -->|Up| M2["手动 + 摩擦轮与连续供球请求"]
    M -->|Down| M3["手动 + 小陀螺请求，须先见右中"]
    A -->|Middle| N{"自主 · 右拨杆"}
    N -->|Middle| N1["Navigation · 导航控制平移和 wz"]
    N -->|Up| N2["Cruise · 本地旋转请求关闭"]
    N -->|Down| N3["CruiseSpin · 本地旋转请求开启"]
    A -->|掉线| L{"已解锁且最后接受左中？"}
    L -->|否| S
    L -->|是| H["navigation_hold · 保留原自主选择"]
    H --> V{"视觉仲裁结果"}
    N1 --> V
    N2 --> V
    N3 --> V
    V -->|有效新目标| T{"头部就绪、双轴有效、参考匹配？"}
    T -->|是| F["Track · 视觉世界目标"]
    T -->|否| B["有权则 Hold，否则 Disabled"]
    V -->|非法或参考不符| B
    V -->|缺失、过期、停止或等待新帧| C{"巡航且无手动接管？"}
    C -->|是| P["Scan · 从当前实测角重新起扫"]
    C -->|否| O["普通导航无目标时 Hold"]
```

- **启动与重连**。`default_auto_on_boot=true` 时，无首帧已进入自主保持。左 Down 后的有效非 Down 帧可直接重新授权。`assessStartupAction()` 仍提供诊断，常规归中与一次性快捷条件见[解锁状态机](../../docs/applications/main-loop-flow.md)。
- **RC 失联**。手动立即撤销运行意图。已授权左中保留最后子模式，清空手动请求，重连按新帧改选。对端离线边沿或 Boot ID 改变会另行撤权。
- **导航失效**。巡航每轮以合法零速度开始，只从新鲜导航帧取平移，`wz` 由本地小陀螺独占。普通导航在 RC 保持期间，若匹配决策给出有效戳的 Disabled 行走命令，应用改送零速 BodyVelocity，仍检查命令年龄。
- **巡航切换**。两档共享行为版本，右下切右上按减速度回零。扫描 Yaw 速率 0.6 rad/s，Pitch 速率 1.6 rad/s，范围取入口角 ±1 rad 与机械限位内缩 0.02 rad 的交集。首次进入扫描等待两轴和航向有效，重建失败先 Hold。
- **视觉失效**。`VisionMissing`、`VisionStale`、`VisionStopped`、`WaitNewVision` 可回到巡航扫描。非法值和参考不匹配阻止扫描。已选视觉却无法执行时，视觉连续供球请求退到 Ready。

## 手动输入速查

| 输入 | 生效规则 |
| --- | --- |
| 左摇杆与 W/S/A/D | 逐轴平移，摇杆离开死区时优先 |
| 右摇杆与鼠标 X/Y | 逐轴比较归一化速率，取幅值较大者，相等取摇杆 |
| Shift | 按下边沿切换小陀螺锁存，离开手动清除 |
| 右 Down | 手动内先见右 Middle 才接受拨杆旋转，与 Shift 锁存并联 |
| Q / E 与拨轮 | 旋转请求下选择负向或正向满幅，E 优先，其余用拨轮 |
| 鼠标右键 / 左键 | 摩擦轮请求 / 单击、连点或长按供球 |
| 右 Up | 合并映射中直接生成机构请求。`CommandArbiter` 单独计算 `rc_continuous`，不能套用右 Down 的回中条件 |

## 信号、设备与调参入口

| 资源 | 实际用途 |
| --- | --- |
| UART5 / USART1 / USART10 | DR16 100000 8E1，导航与裁判转发 921600 8N1，板间 1 Mbps 8N1 |
| CAN1 | 小 Yaw GM6020 ID 7，左/右摩擦轮 M3508 ID 1/2，拨盘 M2006 ID 4。每轮合并提交一次 |
| CAN2 | Pitch J4310 MIT，ID 1，Master ID 0 |
| CAN3 | 专用 DM 头部 IMU，主动四元数，slave 1，反馈 ID `0x11` |
| SPI2 | 板载 BMI088 采样周期 1 ms，提供载体航向与角速度给 `0x0404` |
| USB CDC ACM | [AB 协议](../../include/communication/vision/ab_protocol.hpp) 收 29 B 世界角目标，发 43 B 反馈。应用允许未知弹道量填零 |

[DJI 驱动](../../drivers/motor/motor.cpp) 按型号计算帧 ID。当前小 Yaw 用 `0x2FE` 控制、`0x20B` 反馈。三台供球电机用 `0x200` 控制，反馈分别为 `0x201/0x202/0x204`。

头部姿态与角速度需在 20 ms 内，质量为 Tracking 或 Unknown，四元数可归一化、陀螺有限、参考有效且俯仰在范围内。参考变化当轮不就绪。手动 Rate/Hold 满足条件时维护世界目标，否则可回退编码器。AB 回传使用头部原始采样戳。载体航向失效时大 Yaw 请求速率清零，详见[分配与跟随](../../docs/applications/module-integration.md)。

- [sentry.hpp](../../include/robotics/vehicle/profiles/sentry.hpp) 管机械零位、方向、限位与 IMU 参考。
- [manual_profile.hpp](../../include/robotics/vehicle/manual_profile.hpp) 管扫描、手动映射和双 Yaw 分配。[gimbal_profile.hpp](../../include/robotics/vehicle/gimbal_profile.hpp) 与 [shooter_profile.hpp](../../include/robotics/vehicle/shooter_profile.hpp) 构造轴与机构参数。

## 构建与观测

在仓库根目录执行，先确认探针对应云台板。

```bash
west build -p -b dm_mc02/stm32h723xx -d build/sentry_gimbal applications/sentry_gimbal
west flash -d build/sentry_gimbal
```

UART7 921600 8N1 默认 VOFA，`GimbalResponse` 为 **32 个 float，I0=113**。对照 [GimbalTelemetry](src/gimbal_telemetry.cpp) 与[通用编码](../../lib/robotics/vehicle_diagnostics.cpp)读图。

| 通道 | 含义 |
| --- | --- |
| I1–I6 | 序号、时间 ms、丢包数，各占低/高 16 位 |
| I7–I8 | 状态位、窗口内错误 |
| I9–I12 | 头部世界 Yaw 目标/实测、Pitch 目标/实测，rad |
| I13–I19 | 小 Yaw 目标角、实测角、参考速度、请求速度、速度环参考、实测速率、电流 A |
| I20–I26 | Pitch 同序，末项为力矩 N·m |
| I27–I29 | 载体角速度、由头部与关节反推的载体速率、最近提交的大 Yaw 世界意图，rad/s |
| I30–I31 | 窗口内最大周期 µs、累计事件位 |

无效信号可为 NaN。先查 I7、I8、I31，再沿目标到实测定位。串口模式切换见[快速开始](../../docs/getting-started/quickstart.md)，对端反馈见[底盘应用](../sentry_chassis/README.md)。
