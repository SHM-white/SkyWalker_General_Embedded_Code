# 大 Yaw 编码器展开与世界航向闭环：标定与排障

平移变换使用连续编码角，世界航向保持使用载体 IMU。本文记录 `fix/big-yaw-encoder-heading` 的两项改动，并区分[默认哨兵标定](../../include/robotics/vehicle/profiles/sentry.hpp)和历史候选值。

1. 底盘平移坐标改用大 Yaw 电机**连续原始编码器坐标**（跨 ±12.5 rad 协议边界不跳变）。
2. 恢复参考工程已有的大 Yaw 世界航向闭环（航向 P + 角速度 PI）。

涉及源码：

- [`applications/sentry_chassis/src/chassis_app.cpp`](../../applications/sentry_chassis/src/chassis_app.cpp)
- [`include/robotics/chassis/reference_v4_motion.hpp`](../../include/robotics/chassis/reference_v4_motion.hpp)
- [`include/robotics/execution/big_yaw_heading_follower.hpp`](../../include/robotics/execution/big_yaw_heading_follower.hpp)
- [`lib/robotics/big_yaw_heading_follower.cpp`](../../lib/robotics/big_yaw_heading_follower.cpp)
- [`drivers/motor/motor.cpp`](../../drivers/motor/motor.cpp)
- [`include/drivers/motor/motor.hpp`](../../include/drivers/motor/motor.hpp)
- [`include/robotics/vehicle/calibration.hpp`](../../include/robotics/vehicle/calibration.hpp)
- [`include/robotics/vehicle/big_yaw_profile.hpp`](../../include/robotics/vehicle/big_yaw_profile.hpp)

## 1. 数据流

```mermaid
flowchart LR
    RC["遥控 0x0101<br/>云台坐标 vx/vy/wz"] --> X["referenceV4ChassisToBody<br/>连续角减零位，换算方向与传动比"]
    ENC["DM 反馈 raw ±12.5 rad"] --> UNW["Motor::acceptDmFeedback<br/>raw + wrap_count*25 rad"]
    UNW -->|"native_unwrapped_position_rad"| X
    X -->|"Body 坐标 vx/vy/wz"| K["SwerveKinematics"]
    GIMU["云台板 BMI088<br/>0x0404 yaw/yaw_rate"] --> F["BigYawWorldHeadingFollower"]
    BGYRO["底盘 BMI088 gyro.z"] --> F
    RATE["0x0402 FollowCenter<br/>目标世界角速度"] --> F
    F -->|"物理关节角速度 rad/s"| E["BigYawExecutor NativeVelocity<br/>× ratio × direction"]
    E -->|"电机速度帧"| DM["DM-J4310 速度模式"]
```

编码器坐标与 IMU 航向是**两件事**：

- 编码器决定“云台相对底盘的角度”，只用于平移坐标变换；
- 云台板 BMI088 决定“云台相对世界的航向”，只用于航向保持。

自旋时还会从机械角扣除角速度前馈，默认提前量为 `spin_heading_lead_s=0.04` 秒。两种参考不可互换。

## 2. 编码器语义：raw 与 unwrapped

| 名称 | 字段 | 含义 |
| --- | --- | --- |
| 原始角 | `native_position_rad` | 驱动器反馈的 `[-PMAX, +PMAX)` 单段角度，J4310 为 ±12.5 rad |
| 连续角 | `native_unwrapped_position_rad` | 原始角 + `native_wrap_count * 25`，第一帧等于原始角 |
| 相对角 | `feedback.position_rad` | 第一帧为 0 的增量位置，受 `position_reference_valid` / `reseedPosition()` 影响 |

新字段 `native_unwrapped_position_rad` / `native_wrap_count` 位于 [`MotorSnapshot`](../../include/drivers/motor/motor.hpp)：

- 与 `feedback.position_rad` 完全独立，停用/使能、`reseedPosition()`、反馈 gap 都不会重启它；
- 只在通过现有序列/时间戳/有限性检查的新帧上更新；
- 只在跨段时按最近分支 ±1 计数，双精度累计，最终角度再转 `float`。

### 25 rad ≠ 2π 的陷阱

J4310 协议段为 25 rad，而 4 圈是 25.1327 rad。若直接用原始角算方向：

$$
\Delta\theta = \left|25 - 4\times2\pi\right| = 0.132741\ \text{rad} \approx 7.61^\circ
$$

传动比为 1 时，直接用原始角会使平移方向在跨段处跳变约 7.61°。连续同向跨段时误差会累积，反向跨段时符号相反。
测试 `test_dm_native_unwrap_stays_continuous_across_25_rad_spans` 同时断言：新坐标步进 ≈ 0.05 rad，旧坐标在跨段处 > 0.12 rad。

### 恢复边界

- 软件按相邻有效样本的最近分支展开。`feedback_timeout_ms=50` 是反馈新鲜度门限，不能证明期间未跨段。
- 若断流期间位移超过半个协议跨度，可能选错分支。漏计 k 段对应约 k × 7.61° 的方向差（按整圈折算，传动比为 1）。
- 主控重新初始化后从首个有效样本建立跨度计数。驱动单独重启也可能改变原始角参考，恢复前核对车头零位。

现场判断方法：让大 Yaw 在安全环境中持续同向旋转跨过 ±12.5 rad 反馈边界，记录 `native_position_rad`、`native_unwrapped_position_rad`、`native_wrap_count` 与平移方向。若方向在跨段瞬间跳约 7.6°，说明仍在用原始角；若是缓慢偏移，则不是本项问题。

## 3. 车头零位现场标定（不自动改写）

默认车型在 `profiles/sentry.hpp` 中配置 `.reference_big_yaw_forward_zero_rad = 0.048638f`，`calibration.hpp` 只导出当前车型的值。2026-10-28 参考车记录为 `-1.132792 rad`。两个值都不能代替本车实测。

1. 云台物理正前方与车体正前方严格对齐；
2. 读取 `big_drive_.snapshot().native_position_rad`（原始角）5–10 次，确认稳定、时间戳新鲜、驱动无错误码；
3. 若与所选车型的零位不同，由现场人员确认后再改车型标定，并记录日期、量具、硬件零位状态；
4. 静态把大 Yaw 相对底盘转 +90°，正前推杆应输出车体 +Y；转 −90° 应输出 −Y。方向不符时先核对 `reference_big_yaw.direction` 的物理含义，**不要用额外负号补偿**。

禁止把首次上电角度、遥控开始运行角度或两颗 IMU 的 yaw 初值自动当作车头零位。

## 4. 世界航向闭环

`BigYawWorldHeadingFollower`（[头文件](../../include/robotics/execution/big_yaw_heading_follower.hpp)）输出**物理关节角速度**，`BigYawExecutor` 的 NativeVelocity 分支再做一次 `× motor_to_joint_ratio × direction`，单位与符号只应用一次。

默认车型的简化控制关系如下。

$$
e_\theta = \mathrm{clamp}\big(\mathrm{wrap}(\theta_{target} + \omega_{req}dt - \theta_{meas}), \pm90^\circ\big)
$$

$$
\omega_{world} = \omega_{req} + \mathrm{clamp}(K_\theta e_\theta,\ \pm6.0)
$$

$$
\omega_{joint} = \omega_{world} - \omega_{body} + K_p(\omega_{world}-\omega_{head}) + I
$$

- 航向误差限幅 ±90°，避免跟随失败后误差穿过 π 使修正方向翻转；
- 角速度积分含前馈抗饱和：输出饱和且误差仍指向饱和方向时不积分；
- 请求绝对值持续不超过 `1e-4 rad/s` 达 `0.1 s` 后捕获当前航向并清积分。保持死区为 `0.008 rad`，见[跟随配置](../../include/robotics/vehicle/big_yaw_profile.hpp)。
- 云台板 Boot ID、软件零位代次变化或采样失效时清除状态，恢复后以当前测量重新捕获；
- 云台 IMU 采样按 `source_age_ms + 接收后经过时间` 做短时预测，上限 50 ms。

上式省略保持死区和最终关节限幅。默认 `rate_ki=0`，积分项不累积。下表中的候选值为原始整定起点，未经新硬件验证。

| `calibration.hpp` 导出名 | 默认哨兵 | 历史候选 | 含义 |
| --- | ---: | ---: | --- |
| `big_yaw_heading_kp` | 3.0 | 2.0 | 航向 P |
| `big_yaw_heading_rate_max_rad_s` | 6.0 | 1.5 | 航向修正限幅（rad/s） |
| `big_yaw_heading_rate_kp` | 0.25 | 0.25 | 角速度 P |
| `big_yaw_heading_rate_ki` | 0 | 0.5 | 角速度 I |
| `big_yaw_heading_integral_max_rad_s` | 1.5 | 1.5 | 积分限幅（rad/s） |
| `big_yaw_native_acceleration_rad_s2` | 45 | 4 | 电机轴目标加速度（rad/s²） |

## 5. 现场调参与排障

1. **先看方向后再闭环**：架空、低速、关闭小陀螺，确认平移方向与四舵轮目标正确；
2. **记录基线**：`head_yaw, head_rate, body_rate, target_heading, heading_error, joint_rate, motor_feedback_rate`；
3. **一次只动一个参数**：先 `big_yaw_heading_kp`，再 `rate_kp`，最后 `rate_ki`；
4. **振荡**：降低 `rate_kp` 或 `rate_ki`；持续单侧偏移：检查 `body_rate` 轴方向与安装；
5. **反复重捕获**：确认 `desired_world_rate` 的回中死区与 `release_epsilon_rad_s` 匹配，避免浮点噪声触发“松手捕获”；
6. **断链/重启**：分别重启两块板，确认恢复后是平滑重捕获，而不是快速转向旧航向。

## 6. 6 轴 IMU 的长期航向边界

BMI088 无外部航向约束时，yaw 会随零偏缓慢漂移，闭环只能让“云台相对其自身 IMU 参考”保持稳定，**不能承诺永久无漂移**。消除该漂移需要视觉/激光等外部航向观测；编码器坐标变换与航向闭环都不能替代它。

## 7. 验证命令

```bash
# 单元测试（含新增 encoder / follower 用例）
west twister -T tests -p native_sim/native/64 --inline-logs --jobs 4 -O build/unit-tests

# 固件编译
west build -b dm_mc02/stm32h723xx applications/sentry_chassis -d build/sentry-chassis --pristine
west build -b dm_mc02/stm32h723xx applications/sentry_gimbal -d build/sentry-gimbal --pristine
```

新增用例集中在 [`tests/sentry_control`](../../tests/sentry_control/src/main.cpp)：

- 编码器：跨 ±12.5 rad 连续性、正反向多圈、非法/旧帧、`reseedPosition()` 独立性、坐标象限与旋转倍率；
- 航向：捕获/前馈符号、±π 连续旋转、松手捕获、会话与零位切换、输出饱和抗积分、执行器只应用一次符号与传动比；
- 仿真：0.03 rad/s 底盘陀螺偏置 + 10% 速度增益误差 + 20 ms 延迟，两分钟不发散。

以上全部为宿主机回归，**不能替代实车验证**。
