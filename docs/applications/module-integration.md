# 模块联动与控制逻辑

> **定位**：追踪一个世界系目标如何变成两板的关节速度和四轮指令。  
> **权威源码**：[分配器](../../lib/robotics/dual_yaw_motion_allocator.cpp) · [航向跟随器](../../lib/robotics/big_yaw_heading_follower.cpp) · [换系函数](../../include/robotics/chassis/reference_v4_motion.hpp) · [会话端点](../../lib/communication/interboard_endpoint.cpp)  
> **关键参数 / 不变量**：世界角速度、关节角速度、电机轴角速度均用 rad/s，转换时各应用一次方向和传动比。

## 先找负责这个量的模块

| 问题 | 生产者 → 消费者 | 边界 |
| --- | --- | --- |
| 谁允许运动 | `RcControlAdapter` → `setOperatorGate()` → `CommandArbiter` | 主线程核对授权会话和决策版本 |
| 谁知道头部姿态 | CAN3 头部 IMU → `HeadImuTracker` → `HeadImuVisionController` | 头部参考用于视觉和惯性保持 |
| 谁知道载体航向 | 云台板 BMI088 → `planarYawHeading()` → `0x0404` | 发送载体航向和角速度，保留采样年龄 |
| 谁知道车体自转 | 底盘板 BMI088 → `stepChassis()`、`stepBigYaw()` | 换系提前量和大 Yaw 反向补偿共用 gyro-z |
| 谁发送电机指令 | 各 Executor → Motor 暂存 → 应用 `CanBus::commit()` | 每条已启动的电机 CAN 每轮提交一次 |

## 双 Yaw 分配与大 Yaw 世界航向跟随

```mermaid
flowchart TD
    subgraph G["云台 · 1 kHz"]
        I["手动、扫描或视觉外推"] --> A["DualYawMotionAllocator::update()"]
        Q["小 Yaw 位置与速度、载体速率、头部角、对端可用性"] --> A
        A --> S["按行程和制动余量限制外向运动"]
        S --> D{"视觉可执行，或 Rate / Hold 满足头部直控条件？"}
        D -->|是| H["世界目标 → HeadImuVisionController"]
        D -->|否| E["编码器路径，优先分配后的关节速度"]
        H --> X["GimbalExecutor::update()"]
        E --> X
        X --> B{"复读小 Yaw，通道仍获授权？"}
        B -->|否| O["0x0402 Disabled"]
        B -->|是| Y["0x0402 FollowCenter<br/>航向新鲜用 big.rate_rad_s，否则给零"]
        P["载体 BMI088 → 0x0404"]
    end
    subgraph C["底盘 · 500 Hz · NativeVelocity"]
        Y --> T{"车体 gyro 可用且航向样本有效？"}
        P --> T
        T -->|是| F["BigYawWorldHeadingFollower::step()<br/>预测航向，捕获或积分目标"]
        F --> W["航向 P 修正世界速率<br/>扣车体速率，加速率 PI，限幅"]
        T -->|否| Z["heading_hold，目标关节速度为零，重置跟随器"]
        W --> V["BigYawExecutor::update()"]
        Z --> V
        O --> V
        V --> M["校验请求和反馈，按方向与减速比换算<br/>限斜率 → J4310 → CAN3"]
    end
```

**云台侧有两次判断。** 分配前，运动请求、对端反馈有效且 armed、航向和小 Yaw 位置有效共同决定 `big_yaw_available`。执行后，`setupReady()`、操作授权、云台允许、决策匹配、对端在线和 IMU 安装确认共同构成基础条件。只有“小 Yaw 位置有效且有输出”这一项可沿用最近 100 ms 的就绪记录。航向短时失效时仍可发零速 FollowCenter。

**底盘侧区分零世界速率和零关节目标。** 有航向时，世界速率为零仍可能需要反向转动关节抵消底盘自转。车体 gyro 不可用或跟随失败时，`heading_hold` 将关节目标直接清零，实际暂存速度仍受斜率限制。请求过期、Disabled 或链路不符会进入执行器的停机路径。

[当前跟随参数](../../include/robotics/vehicle/big_yaw_profile.hpp)使首次有效样本、发送板重启或软件零点换代触发重新捕获，当轮输出零。运动后零请求持续 100 ms 才重新捕获，静止死区 0.008 rad，航向误差限于 ±π/2。`rate_ki` 当前为 0。原生速度后端由驱动器闭合速度环。

## 云台系转车体系

```mermaid
flowchart TD
    A["0x0101 · 云台系 vx、vy，旋转 wz"] --> B{"Active、在线、接收方 Boot ID 正确且模式有效？"}
    B -->|否| D["Disabled"]
    B -->|是| G{"大 Yaw 展开角新鲜且参数合法？"}
    E["native_unwrapped_position_rad<br/>方向、前向零位、传动比"] --> G
    G -->|否| Z["清零 vx 和 vy，保留合法 wz"]
    G -->|是| R["referenceV4ChassisToBody()"]
    F["旋转时用车体 gyro-z，失效回退命令 wz"] --> R
    R --> T["扣提前角，旋转平移向量"]
    T --> M["ChassisMotionAdapter::update()"]
    Z --> M
    D --> M
    M --> C["ChassisExecutor → 各轮转向优化与驱动缩速"]
    C --> K["CAN1 舵向，CAN2 轮驱"]
```

约定 +X 前、+Y 左。J4310 原生角每 25 rad 回绕，必须先展开。默认 [sentry](../../include/robotics/vehicle/profiles/sentry.hpp) 采用 `reference_big_yaw`，方向 −1、传动比 1、前向零位 0.048638 rad。普通反馈窗 50 ms，驱动报告 Disabled 时加一个 100 ms 重试间隔。

```text
机械角 = direction × (展开角 − forward_zero) / gear_ratio
提前角 = |wz| > 0.0001 时取 spin_rate × 0.04 s，否则为 0
θ = remainder(机械角 − 提前角, 2π)
vx_body = scale × (cos θ × vx − sin θ × vy)
vy_body = scale × (sin θ × vx + cos θ × vy)
```

例如 θ 为 π/2 时，云台向前 1 m/s 对应车体向左 1 m/s。两项旋转平移缩放当前均为 1。[motion_profile.hpp](../../include/robotics/vehicle/motion_profile.hpp) 已选 Body 且关闭额外补偿。[舵轮算法](../../lib/robotics/swerve.cpp) 逐轮按 `max(cos(对齐误差), 0)³` 缩速，接近零时置零。

## InterBoard 会话重启隔离与单电机独立恢复

```mermaid
flowchart TD
    A{"哪一层发生变化？"} -->|对端心跳超时| L["Endpoint 隐藏旧控制和反馈"]
    A -->|对端 Boot ID 改变| B["Link 退役旧身份，清各 ID 序号和缓存"]
    L --> G["云台 withdraw()，本轮 Safe"]
    B --> G
    B --> C["底盘 syncPeerSession() 挂起两执行器"]
    L --> X["底盘离线门控，行走禁用、请求失效"]
    G --> N["恢复后按当前授权策略和新命令基线重新判断"]
    C --> N
    X --> N
    A -->|单轴反馈中断| M["Motor 反馈过期，相关执行路径等待或暂停"]
    M --> R["保持会话，驱动独立重试，Group 不扩散故障"]
    R --> V{"反馈恢复且当前意图仍有效？"}
    V -->|是| U["按新使能代次和当前目标恢复"]
    V -->|否| S["继续等待或停止"]
```

单电机断开不会调用 `controls_.withdraw()`，但依赖该反馈的功能仍会降级。例如大 Yaw 编码器过期会阻断平移。对端重启改变了命令所属会话，必须隔离旧输入。详见[主循环](main-loop-flow.md)、[持续控制与独立恢复](../modules/robotics/command-recovery.md)及[协议时效](../protocols/interboard-v4.md)。
