# 小 Yaw 机械中心标定

标定小 Yaw 时，先在机械中心读取关节反馈，再把该角度写入所选车型的 `yaw_center_rad`。这个值供双 Yaw 分配器计算回中偏差，松手时小 Yaw 不会独立执行位置命令。

## 标定基准

| 参数 | 默认哨兵值 | 含义 |
| --- | ---: | --- |
| `small_yaw.encoder_zero_ticks` | 5670 | GM6020 编码器零点，传动比 1 |
| `yaw_low_ticks` / `yaw_high_ticks` | 5770 / 7340 | 软件限位，约 0.0767～1.2809 rad |
| `yaw_center_rad` | 0.35 rad | 独立标定值，旧软件中点为 6555 tick，约 0.6788 rad |
| `center_deadband_rad` / `vision_center_deadband_rad` | 0.0087 / 0.10 rad | 普通与视觉回中死区 |

[车型标定](../../include/robotics/vehicle/profiles/sentry.hpp)经 [`dualYawAllocatorConfig()`](../../include/robotics/vehicle/manual_profile.hpp) 写入 `joint_center_rad`。分配器结合关节反馈与载体运动生成大 Yaw 世界速率请求。正式应用已不走旧 `YawCenteringController` 路径。

## 1. 测量机械中心

1. 撤销遥控运行授权并断开电机动力，固定或支撑机构。手动缓慢将云台对准你定义的机械中心，例如小 Yaw 头部与大 Yaw 载体的结构中心线重合；确认该位置在安全行程内。
2. 保持电机无输出，通电读取[云台遥测](../../applications/sentry_gimbal/src/gimbal_telemetry.cpp)。VOFA `I0=113` 时，确认 `I7` 的 bit 15 有效，记录稳定的 `I14`（关节反馈，rad）、启动位置和测量条件。也可读取有效的 SirinLink `gimbal.joint_angle`。`I9` 是头部目标角，`I17` 是速度参考。
3. 若只能取得 GM6020 原始编码器 tick，工作区当前的 `small_yaw.encoder_zero_ticks` 为 5670，单圈 8192 tick；当测得的 tick 与零点的差在 `[-4096, 4095]` 内，且与限位处于相同连续参考分支时，中心角为 `(实测 tick - 5670) * 6.283185307179586 / 8192` rad。例如**假设**测得 6500 tick，结果约为 0.6366 rad；6500 只是算例，不是本车实测值。驱动绝对角对差值按 8192 环绕到 `[-4096, 4095]`，有限位轴再以该绝对角建立连续位置参考，后续连续位置可能跨圈；跨圈、超过半圈或连续参考分支不确定时不要直接套用差值，应确认启动参考及整个安全行程的坐标一致。

软件端点不能代替实测安全端点。中心超出限位时先停机核对物理中心、参考分支及安全行程，切勿为通过编译放宽限位。

## 2. 修改中心标定

先通过 [active_vehicle.hpp](../../include/robotics/vehicle/active_vehicle.hpp) 确认实际车型。默认哨兵在 `profiles/sentry.hpp` 的 `cal.gimbal` 初始化列表中设置中心。保留零点和两端限位，替换现有字段即可。`calibration.hpp` 仅导出活动车型的配置。

```cpp
// 算例：6500 tick，实际使用时替换为该车的测量结果。
.yaw_center_rad = 0.6366f,
```

若保留 tick 记录，可在同一参考分支上用 `(6500 - 5670) * two_pi / 8192.0f` 表示该值。[车型校验](../../include/robotics/vehicle/vehicle_calibration.hpp)要求 `yawMinRad() < yaw_center_rad < yawMaxRad()`。改动零点会同时移动整套反馈坐标与限位。所有读取该车型中心的样例也会受影响。

## 3. 编译与上车确认

完成修改后，可由操作者在项目目录执行正式云台的构建、烧录：

```sh
west build -b dm_mc02/stm32h723xx applications/sentry_gimbal -d ../build/applications/sentry_gimbal
west flash -d ../build/applications/sentry_gimbal
```

回中存在死区和速率限制，稳定值允许有小偏差。大 Yaw 不动作时，先查运行授权、板间反馈、载体航向和小 Yaw 反馈，再查中心参数。本指南不含实测、编译或烧录结果。

## 完成清单

- [ ] 机械中心定义及反馈角已在实车测量，并确认属于限位坐标分支。
- [ ] 将实测值写入 `yaw_center_rad`，确认中心在真实安全行程与软件限位之内。
- [ ] 编译烧录后，撤权核对反馈；从两侧小幅验证偏差收敛和停机。
