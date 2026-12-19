# 模块联动与控制逻辑

本文串联 SkyWalker 各个公共模块在**正式双主控应用**中的真实协作逻辑，重点用流程图说明最容易混淆的三条细节链路：**分层职责边界**、**双 Yaw 运动分配与大 Yaw 世界航向跟随**、以及**底盘云台系→车体系坐标换系**。

逐周期代码顺序请对照 [双主控 main() 与控制循环](main-loop-flow.md)，物理接线与构建命令见 [双主控整车应用](dual-controller.md)。

## 1. 模块分层与职责边界

两个正式应用各自在 `src/main.cpp` 中静态装配 `GimbalApp` / `ChassisApp`，与 [21 个独立上车工程](../../samples/bringup/README.md) 共享 [installed 物理配置](../../config/vehicle/installed/README.md) 和 `include/robotics/vehicle/` 车型标定，不再使用旧的公共 `vehicle_bench::run()`。

| 模块层 | 负责什么 | 明确不负责什么 |
| --- | --- | --- |
| **Remote / IMU / Vision 来源** | 采集原始数据并保留真实采样时间戳、质量位与参考代次 | 不在读取快照时刷新时间戳 |
| **`RcControlAdapter`** | DR16 归中解锁、急停撤权、导航档掉线保持 (`navigation_hold`) | 不直接操作电机或执行器 |
| **`CommandManager`** | 后台轮询来源、消费遥控队列边沿、同步调用 `CommandArbiter` 发布非消费快照 | 不持有执行器、不操作 CAN |
| **`DualYawMotionAllocator` / 运动学适配** | 拆分头部世界速率到小 Yaw/大 Yaw；底盘将云台系平移旋转至车体系 | 不直接写 CAN 或决定全局解锁 |
| **`Executor`（云台/底盘/大 Yaw/发射）** | 校验命令、来源、许可与反馈年龄，维护业务目标、停止与恢复边界 | 不创建或 `commit()` 物理 CAN |
| **`Motor` / `CanBus` / `Group`** | 保存每轴暂存目标，独立推进使能/清错/总线恢复；`Group` 仅批量启停 | 不传播单轴故障到其他轴 |
| **`InterBoardEndpoint`** | v4 帧编解码、Boot ID 绑定、转发年龄统计与 `0x0201` 裁判分片重组 | 不替执行器放行过期命令 |
| **`Diagnostics` / `BoardIndicator`** | 后台队列输出 Log/VOFA/SirinLink V2 与声光状态提示 | 不阻塞控制线程，不影响输出授权 |

## 2. 双 Yaw 协同分配与大 Yaw 航向跟随逻辑

哨兵双 Yaw 的核心设计是：**云台只表达头部世界角速度/姿态意图，由 `DualYawMotionAllocator` 拆成小 Yaw 关节轨迹 + 大 Yaw 世界角速度（`0x0402`）；底盘不直接接收大 Yaw 关节速度，而是结合自身车体陀螺与云台载体航向（`0x0404`）解算大 Yaw 关节速度**。

```mermaid
flowchart TD
    subgraph GimbalSide["云台板 · GimbalApp (1 kHz)"]
        Intent["头部世界速率/目标意图<br/>(手动 / 巡航 Scan / 视觉外推)"]
        Sens["传感器输入<br/>板载 BMI088 载体航向 + 头部 IMU<br/>小 Yaw 编码器 + 对端大 Yaw 反馈"]
        Alloc["DualYawMotionAllocator::update()<br/>行程与制动包络 · 载体加速度补偿 · 居中项"]
        HeadPath{"头部 IMU 就绪且<br/>满足直控条件？"}
        HeadCtrl["HeadImuVisionController<br/>头部世界惯性直控"]
        EncPath["编码器回退路径<br/>(优先用分配关节速率，否则扣载体角速度)"]
        GExec["GimbalExecutor::update() → CAN1/CAN2"]
        BigAuth{"小 Yaw 本地就绪(100 ms 容忍)<br/>+ 操作/云台授权 + 对端在线<br/>+ 载体航向新鲜？"}
        TxBig["0x0402 BigYawRequest<br/>mode=FollowCenter + 世界角速度<br/>0x0404 载体航向 (500 Hz)"]
        TxHold["0x0402 mode=FollowCenter (零速)<br/>或 mode=Disabled"]

        Intent --> Alloc
        Sens --> Alloc
        Alloc --> HeadPath
        HeadPath -->|是| HeadCtrl --> GExec
        HeadPath -->|否| EncPath --> GExec
        GExec --> BigAuth
        BigAuth -->|全部满足| TxBig
        BigAuth -->|未就绪/未授权| TxHold
    end

    subgraph ChassisSide["底盘板 · ChassisApp (500 Hz)"]
        RxCheck{"0x0402 有效且<br/>mode==FollowCenter？"}
        GyroCheck{"车体 BMI088 陀螺新鲜(≤50 ms)<br/>且 BigYawWorldHeadingFollower 成功？"}
        RateOut["限幅大 Yaw 关节目标速度<br/>(rate_abs_max_rad_s)"]
        HeadingHold["保留 FollowCenter<br/>关节目标速度清零 (heading_hold)<br/>防止 J4310 失能自由转动"]
        BExec["BigYawExecutor::update() → CAN3 (大 Yaw)"]

        RxCheck -->|是| GyroCheck
        RxCheck -->|否| BExec
        GyroCheck -->|是| RateOut --> BExec
        GyroCheck -->|否| HeadingHold --> BExec
    end

    TxBig --> RxCheck
    TxHold --> RxCheck
```

**关键设计点**：
- **为什么底盘航向暂失时用零速 `FollowCenter`（`heading_hold`）而不是立即 `Disabled`？** 避免因载体航向短暂丢包就让大 Yaw J4310 失能自由滑转；同时该保持仍受执行器门控，遇到明确停机、对端离线或请求过期仍会立即撤销。
- **为什么小 Yaw 就绪保留 100 ms 容忍窗？** 吸收单轴反馈偶发抖动，避免大 Yaw 通道频繁启停；但前提依然要求授权有效、决策匹配且对端在线。

## 3. 底盘云台系→车体系坐标换系与舵轮执行

云台发出的 `0x0101` 平移速度 `(vx, vy)` 位于**云台坐标系**。底盘每 2 ms 读取大 Yaw 展开编码器角与车体旋转角速度，将平移速度旋回**车体系**后送入四舵轮运动学：

```mermaid
flowchart LR
    Rx["0x0101 ChassisCommand<br/>云台系 (vx, vy) + wz<br/>校验 Active / 对端在线 / Boot ID"]
    Enc["大 Yaw J4310 原生展开角<br/>(每 25 rad 回绕需连续展开)<br/>+ 标定前向零位 + 减速比"]
    Spin["旋转角速度来源<br/>车体 BMI088 gyro-z (≤50 ms)<br/>不可用时回退命令 wz"]
    Rot["referenceV4ChassisToBody()<br/>角度提前补偿: spin_rate × 0.04 s<br/>云台系 (vx, vy) → 车体系 (vx_b, vy_b)"]
    Guard{"大 Yaw 原生展开角有效？"}
    Zero["平移 (vx_b, vy_b) 清零<br/>仅保留合法旋转/停机处理"]
    Exec["ChassisMotionAdapter → ChassisExecutor<br/>四舵轮最短转向 + 翻转迟滞 + cos³ 逐轮缩速"]
    Bus["CAN1 四舵向 · CAN2 四轮驱<br/>每 2 ms 统一 commit 一次"]

    Rx --> Guard
    Enc --> Guard
    Spin --> Rot
    Guard -->|是| Rot --> Exec --> Bus
    Guard -->|否| Zero --> Exec
```

- **逐轮独立、无全体对齐死锁**：四个舵轮模块各自独立判断 `steer_valid` / `drive_valid`，按最终转向误差的 $\cos^3$ 缩减该轮驱动速度（`cosine_compensation = true`）；单轮故障不触发全底盘事务回滚。
- **CAN 映射（现行实车）**：底盘 **CAN1 = 四舵向**、**CAN2 = 四轮驱**、**CAN3 = 大 Yaw**（FL/FR/RL/RR 顺次排列）。

## 4. 故障边界与会话隔离

- **板间会话变化（对端离线 / Boot ID 变化）**：云台立即 `withdraw()` 撤销操作授权，清除手动、导航保持与自主模式并退回 Safe；底盘检测到 `sender_boot_id` 变化时立即挂起四轮与大 Yaw 执行器。
- **单电机 / 总线异常**：电机与 `CanBus` 各自在底层独立清错与重试，**不会**改写板间 Boot ID，也**不会**撤销用户运行意图或要求重新归中解锁。详细对照见 [命令持续控制与电机独立恢复](../modules/robotics/command-recovery.md)。

## 5. 共享配置、串口速率与诊断输出

| 链路 | 物理接口 | 参数（以 `config/vehicle/installed/` 为准） |
| --- | --- | --- |
| 板间通信 v4 | 云台 `USART10` ↔ 底盘 `USART1` | **1 Mbps (1000000) 8N1**，云台 500 Hz (2 ms) 发送 |
| 导航上位机 | 云台 `USART1` (`PA9/PA10`) | **921600 8N1**（双向：导航指令 + 裁判转发） |
| 视觉上位机 | 云台 `USB CDC ACM` (`PA11/PA12`) | 全速 USB，无 DMA；2 ms 周期回传 AB 反馈 |
| 裁判系统 | 底盘 `USART10` (`PE2` RX) | **115200 8N1**；CRC 校验后经 `0x0201` 分片转发云台 |
| 诊断输出 | 两板 `UART7` (DAPLink) | **921600 8N1**；两板均默认启用 `DIAGNOSTICS` + `SIRIN_LINK` |

诊断后端使用独立工作线程从固定队列发送观测数据，队列满时丢弃新观测并累计丢包计数，**绝不阻塞控制主循环**。VOFA 模式自动关闭 console/shell/printk 文本输出，无效测量保留有效位/NaN 与年龄戳。
