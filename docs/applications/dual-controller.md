# 双主控整车应用

**延伸阅读**：[main()、初始化与逐周期流程图](main-loop-flow.md) · [模块联动与控制逻辑](module-integration.md) · [多车型标定与配置选择](../guides/vehicle-calibration.md) · [板载声光诊断](../guides/debugging.md)

两个正式应用（`applications/sentry_gimbal` 与 `applications/sentry_chassis`）的 `src/main.cpp` 均只有 9 行：通过 `activeCalibration()` 读取编译期选定的车型标定，构造局部静态 `GimbalApp` 或 `ChassisApp`，调用一次 `init()` 后进入 `[[noreturn]] run()`。

默认 sentry 配置下，云台以 **1 ms（1 kHz）** 运行九阶段控制循环，底盘以 **2 ms（500 Hz）** 运行六阶段控制循环。两板均使用 `core::PeriodicLoop` 等待绝对节拍，每周期**先读完所有异步输入快照，再取校验时刻**，最后对每条已启动的电机 CAN 总线各 `commit()` 一次。

## 两板硬件与总线拓扑

```mermaid
flowchart TB
    subgraph Ext["外部设备与上位机"]
        DR16["DR16 遥控器<br/>UART5 (100000 8E2)"]
        VIS["视觉上位机<br/>USB CDC ACM (AB 协议)"]
        NAV["导航上位机<br/>USART1 (921600 8N1)"]
        REF["裁判系统<br/>USART10 PE2 (115200 8N1)"]
    end

    subgraph G["云台板 · dm_mc02 · GimbalApp (1 kHz)"]
        G_BMI["板载 SPI2 BMI088<br/>载体平面航向 / 角速度"]
        G_HIMU["CAN3 外置头部 IMU<br/>视觉世界姿态参考"]
        G_C1["CAN1: 小 Yaw (J4310) + 左右摩擦轮 + 拨盘"]
        G_C2["CAN2: Pitch (J4310)"]
        G_D["UART7 诊断 (921600 8N1)<br/>VOFA schema 113 / SirinLink V2 / 声光"]
    end

    subgraph C["底盘板 · dm_mc02 · ChassisApp (500 Hz)"]
        C_BMI["板载 SPI2 BMI088<br/>车体航向与 gyro-z"]
        C_C1["CAN1: 四舵向 (FL/FR/RL/RR)"]
        C_C2["CAN2: 四轮驱 (FL/FR/RL/RR)"]
        C_C3["CAN3: 大 Yaw (J4310)"]
        C_D["UART7 诊断 (921600 8N1)<br/>VOFA schema 109 / SirinLink V2 / 声光"]
    end

    DR16 --> G
    VIS <--> G
    NAV <--> G
    REF --> C

    G -- "USART10 (PE3/PE2) ↔ USART1 (PA9/PA10)<br/>板间 v4 · 1 Mbps 8N1 · 500 Hz" <--> C
```

| 板卡 | 输入与感知资源 | 电机总线与通信 | 诊断与指示 |
| --- | --- | --- | --- |
| **云台板** (`sentry_gimbal`) | UART5 遥控、CAN3 外置头部 IMU、板载 BMI088、USB CDC 视觉、USART1 导航 (921600) | CAN1 小 Yaw 及发射三电机，CAN2 Pitch；USART10 板间 v4 (1 Mbps) | UART7 (921600)、VOFA schema 113 (32 ch) / SirinLink V2、WS2812 + 蜂鸣器 |
| **底盘板** (`sentry_chassis`) | USART1 板间 v4 (1 Mbps)、板载 BMI088、USART10 裁判输入 (115200) | CAN1 四舵向、CAN2 四轮驱、CAN3 大 Yaw | UART7 (921600)、VOFA schema 109 (49 ch) / SirinLink V2、WS2812 + 蜂鸣器 |

## 双板控制与回传时序

```mermaid
sequenceDiagram
    participant Op as 遥控 / 导航 / 视觉
    participant G as 云台 GimbalApp (1 kHz)
    participant IB as 板间 v4 (1 Mbps, 500 Hz)
    participant C as 底盘 ChassisApp (500 Hz)
    participant Ref as 裁判系统 (115200)

    Op->>G: 遥控帧 / 视觉目标 / 导航速度
    Note over G: 1. 读快照 → beginCycle()<br/>2. 门控与模式仲裁<br/>3. 双 Yaw 分配 + 小 Yaw/Pitch/发射执行<br/>4. CAN1 & CAN2 各 commit 一次

    G->>IB: 每 2 ms 发送 0x0404(载体航向) + 0x0402(大 Yaw 请求) + 0x0101(云台系行走)
    IB->>C: Endpoint 解码并校验 Boot ID 与年龄

    Note over C: 1. 读快照 → syncPeerSession()<br/>2. 大 Yaw 展开角换系 (云台系 → 车体系)<br/>3. ChassisExecutor + BigYawWorldHeadingFollower<br/>4. CAN1/CAN2/CAN3 各 commit 一次

    Ref->>C: 裁判原始帧 (CRC 校验)
    C->>IB: 0x0103(底盘反馈) + 0x0403(大 Yaw 反馈) + 0x0201(裁判分片)
    IB->>G: 云台重组裁判帧 → InterBoardRefereeSource + 转发导航 USART1
    G->>Op: 每 2 ms 经 USB CDC 回传视觉 AB 反馈
```

- **两套 IMU 分工明确**：板载 BMI088 提供**载体平面航向**（发送给底盘 `0x0404` 并参与双 Yaw 载体补偿）；CAN3 外置头部 IMU 提供**头部世界姿态**（供视觉直控与惯性保持，不替代载体航向）。
- **云台系→车体系换系**：底盘使用大 Yaw 原生展开角与标定前向零位，加上 `spin_rate × spin_heading_lead_s`（默认 0.04 s）提前量，将云台系 `(vx, vy)` 旋转至车体系；展开角无效时平移清零。
- **裁判原始帧透传**：底盘 USART10 收到并通过 CRC 校验的裁判帧，经 `0x0201` 分片送至云台重组后，既供给 `InterBoardRefereeSource` 也转发给导航 USART1。该扩展要求双板均运行本仓库固件。

## 授权边界与现场验收前提

- 遥控解锁、导航档掉线保持、巡航扫描、视觉接管与停止语义详见 [云台应用 README](../../applications/sentry_gimbal/README.md) 与 [底盘应用 README](../../applications/sentry_chassis/README.md)。
- 两板共享 [config/vehicle/installed/](../../config/vehicle/installed/README.md) 的设备树与基础配置；车型参数集中在 `include/robotics/vehicle/profiles/`，由 `active_vehicle.hpp` 在编译期选定。
- **当前尚未接通或仍需实车验收的项**：
  - 云台 `ShooterExecutor` 当前 `require_permission = false`、`require_heat = false`，有载发射安全条件仍待实车验收；
  - 底盘实测功率闭环与功率模型标定尚未启用；
  - 接线极性、机构零点/正方向、机械限位、停止时限与带载组合表现均需按 [实车上车入口](../../samples/bringup/README.md) 逐项确认。

## 构建、烧录与声光诊断

在仓库根目录分别构建和烧录两块板卡：

```bash
west build -b dm_mc02/stm32h723xx applications/sentry_gimbal -d ../build/applications/sentry_gimbal
west build -b dm_mc02/stm32h723xx applications/sentry_chassis -d ../build/applications/sentry_chassis

west flash -d ../build/applications/sentry_gimbal
west flash -d ../build/applications/sentry_chassis
```

[gimbal.conf](../../config/vehicle/installed/gimbal.conf) 与 [chassis.conf](../../config/vehicle/installed/chassis.conf) 均默认启用 `CONFIG_SKYWALKER_VEHICLE_DIAGNOSTICS=y` 和 `CONFIG_SKYWALKER_SIRIN_LINK=y`（UART7，921600 8N1），可在配置中切换 Log、VOFA 或 SirinLink V2。

两板统一使用 `BoardIndicator` 驱动 WS2812 与无源蜂鸣器：
- **青灯短闪 + 静音**：正常活动（Active）；
- **琥珀双闪 + 两短鸣**：链路异常（优先查板间或遥控/对端在线状态）；
- **红灯快闪 + 高低音**：初始化失败或执行错误（优先查 `InitFailed` 事件与电机总线状态）。

完整声光编码见 [板载声光诊断与观测](../guides/debugging.md)。
