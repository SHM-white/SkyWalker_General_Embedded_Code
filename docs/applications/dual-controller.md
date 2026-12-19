# 双主控整车应用

> **定位**：给两块 MC02 分配角色、交叉接线、分别烧录并定位首个异常。  
> **权威源码**：[云台](../../applications/sentry_gimbal/src/gimbal_app.cpp) · [底盘](../../applications/sentry_chassis/src/chassis_app.cpp) · [共享配置](../../config/vehicle/installed/) · [端点调度](../../lib/communication/interboard_endpoint.cpp)  
> **关键参数 / 不变量**：云台 1 kHz，底盘 500 Hz，板间 UART 1 Mbps 8N1。每块板使用独立固件。

## 两板硬件与总线拓扑

```mermaid
flowchart TD
    R["DR16 · UART5 (100000 8E1)"] --> G["云台 GimbalApp"]
    V["视觉 AB · USB CDC ACM"] <--> G
    N["导航 · USART1 (921600 8N1)"] <--> G
    G --> Y["CAN1: 小 Yaw (GM6020) + 左右摩擦轮 (M3508×2) + 拨盘 (M2006)"]
    G --> P["CAN2: Pitch (J4310 MIT)"]
    H["CAN3 头部 IMU · SPI2 载体 BMI088"] --> G
    G <-->|"USART10 ↔ USART1 · v4"| C["底盘 ChassisApp"]
    F["裁判 · USART10 (115200 8N1)"] --> C
    I["SPI2 车体 BMI088"] --> C
    C --> S["CAN1: 四舵向 (GM6020×4)"]
    C --> W["CAN2: 四轮驱 (M3508×4)"]
    C --> B["CAN3: 大 Yaw (J4310 原生速度)"]
```

| 接线 | 发送端 | 接收端 |
| --- | --- | --- |
| 板间下行 | 云台 PE3 | 底盘 PA10 |
| 板间回传 | 底盘 PA9 | 云台 PE2 |
| 导航与裁判 | 导航 TX，底盘裁判源 TX | 云台 PA10，底盘 PE2，分别接入 |
| 裁判转发 | 云台 PA9 | 导航 RX |
| 两板独立诊断 | 各板 PE8，主机 TX | 各主机 RX，对应板 PE7 |

核对电平并共地。两块板上的同名端口用途不同，查[引脚与 DMAMUX 表](../../config/vehicle/installed/README.md)确认角色。

## 控制与回传时序

```mermaid
sequenceDiagram
    participant N as 导航
    participant G as 云台
    participant C as 底盘
    participant R as 裁判
    G->>C: 0x0001 云台 Boot ID
    C->>G: 0x0001 底盘 Boot ID
    N->>G: 导航速度
    Note over G: 1 ms 主循环核对决策并执行双轴与供球
    loop 控制调度周期 2 ms
        G->>C: 0x0101 云台系行走
        G->>C: 0x0402 大 Yaw 世界速率
        G->>C: 0x0404 载体航向
        Note over C: 展开角换系，四轮与大 Yaw 分别执行
        C->>G: 0x0403 大 Yaw 关节反馈
    end
    Note over G,C: 辅助消息每 20 ms 到期
    G->>C: 0x0102 约束及有效位
    C->>G: 0x0103 底盘状态
    Note over G,C: 心跳和 MotorStatus 每 50 ms 到期
    G->>C: 0x0501 MotorStatus 位 9..13
    C->>G: 0x0501 MotorStatus 位 0..8
    opt 收到裁判原帧
        R->>C: A5 原帧
        C->>G: 0x0201 按剩余预算分片
        G->>N: 重组并校验后转发原帧
    end
```

上述周期是各消息的调度目标。端点异步组包，主循环不会等待对端应答。抓包时结合[十种消息的长度、序号与年龄](../protocols/interboard-v4.md)判断。

## 构建和烧录

> **首次联调**　正式云台无遥控首帧也可进入自主导航。先隔离动力、架空机构、清空供球通道并准备物理断电，按[实车分阶段入口](../../samples/bringup/README.md)验证接线、方向、零点、限位和停机。当前供球未启用热量和裁判许可门控，底盘未启用实测功率闭环。

在仓库根目录构建。烧录时一次只接目标板探针，切换板卡后再运行对应的 flash 命令。

```bash
west build -p -b dm_mc02/stm32h723xx -d build/sentry_gimbal applications/sentry_gimbal
west build -p -b dm_mc02/stm32h723xx -d build/sentry_chassis applications/sentry_chassis

# 接云台板
west flash -d build/sentry_gimbal
# 换接底盘板
west flash -d build/sentry_chassis
```

## 用声光和遥测分流故障

两板均用 UART7 **921600 8N1**，上电默认 VOFA。云台看 `I0=113`（32 路），底盘看 `I19=109`（49 路）。[切换 Log 或 SirinLink V2](../getting-started/quickstart.md)时先关闭其他占用串口的程序。

| WS2812 与蜂鸣器 | 首查 |
| --- | --- |
| 红快闪、高低音 | 初始化事件、供电、CAN 提交和执行错误 |
| 琥珀双闪、两短鸣 | 对端心跳、TX/RX 交叉、两板角色。云台还查 RC |
| 琥珀常亮、短提示 | 云台是否收到左 Down、当前授权是否撤回 |
| 蓝慢闪、三短鸣 | 头部与载体 IMU、关节反馈、底盘 heading_hold |
| 蓝慢闪、静音 | 当前命令是否可执行，核对 session 与 revision |
| 青短闪、静音 | 板级活动。底盘任一执行器 Active 即可，另查每轴反馈 |

继续查[告警优先级与主循环](main-loop-flow.md)、[双 Yaw 和换系](module-integration.md)、[云台拨杆](../../applications/sentry_gimbal/README.md)、[底盘通道](../../applications/sentry_chassis/README.md)或[完整声光表](../guides/debugging.md)。
