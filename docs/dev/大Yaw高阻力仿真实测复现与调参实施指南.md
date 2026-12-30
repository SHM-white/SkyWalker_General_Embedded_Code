# 大 Yaw 高阻力仿真实测复现与调参实施指南

> **边界说明**：本指南严格遵守仓库只读规范，仅记录仿真实测结论、原厂手册核对表、明日台架排查/调参步骤与可手工合入的参考补丁。**本指南不会自动修改任何业务源码或电机寄存器。**

## 1. 仿真实测核心结论（先看答案）

基于 `main @ 18d9668` 双板 Zephyr 固件与 `rm_sentry_sim` 锁步 HIL 仿真（23 组复现 + 211 组标准 UDP 调参矩阵）：

1. **为什么会出现 ~1 Hz 正速度抖动、手推同向即缓解、小陀螺明显抖？**
   - 主导机理：**无轴承打印压块产生高滑动阻力（约 `1.45–2.25 N·m`）与角度周期阻力波动 + DM-J4310 速度环积分饱和钳位**。在 `1.93 rad/s` 巡航时，3 阶空间纹波频率 `3 × 1.932 / (2π) = 0.922 Hz`，仿真复现 FFT 主峰 **`0.925 Hz`**、最低速度 **`+1.652 rad/s`（无反转）**；施加同向 `0.95 N·m` 辅助力矩后，RMS 波纹骤降 **`64.8%`**，积分钳位从 `71.35%` 降至 **`0%`**。
   - 小陀螺工况下，滑动压块载台速率误差为轴承惰轮的 **`4.99×`**（`0.1555` vs `0.0312 rad/s`），小 yaw 被迫代偿行程放大 **`4×`**。
2. **明天到底要不要调 DM-J4310 电机内部速度环？全工况最稳妥的唯一首选是什么？**
   - **要调，且无需改动固件、无需改 `V_BW`！** 原厂 DM-J4310 **无速度环积分限幅寄存器（固定 `1.65 N·m`）**。经 Pipe 1–4 共 **805 次双板实固件 HIL 验证**（含 6 组皮带松紧/过阻扰动与连续反转安全包络）：
     - **#1 全工况无条件安全首选：`tau3_bal`（`KP_ASR ×1.613 / KI_ASR ×1.304`，`V_BW` 完全不动，原版 `main` 固件）** —— **全部 6 组皮带张力扰动回放扭矩均 `< 1.5×`**（紧带 Bearing **`1.301×`**、过紧阻力 Bearing **`1.327×`**、Block `1.2×` 阻力 **`1.475×`**、松带 Block `0.889×` / Bearing `0.846×`）；连续反转 **`±0.30`** 在 Block 与 Bearing 双工况均 **0 触限**！
     - **标称高阻进阶档（须确认皮带张力适中）：`tau3_mid`（`KP_ASR ×2.065 / KI_ASR ×1.630`，`V_BW` 不动）** —— Block 扫转纹波再降 **`57.37%`**，但紧带/过紧 Bearing 下回放扭矩升至 **`1.904× / 1.907×`**（且 Block 阶跃 `seed 42` 擦边触限 30 ms）。若确需更高带宽且实车无紧带颤振再试。
   - **关键避坑**：
     - **不要上 `fw_rate_pi_strong/fast`（`S2B`）**：动态轨迹回放下轴承力矩 RMS 暴涨至 **`3.043×`**（峰值 `4.22 N·m`）、压块驱动误差恶化 **+52.9%**；**全部 `*/fast` 配对（`1.824×–3.043×`）与 `tau15_hi`（紧带 Bearing `2.118×`）均超红线。**
     - **绝对禁止只加 `KI_ASR` 不加 `KP_ASR`**（仿真中 `kp=1.55, ki=80` 导致波纹炸到 `0.550 rad/s`！）。
     - **现阶段不要切到 `MIT + 1 kHz 跨 CAN 软件速度环`**（全工况最大窗口 RMS **`3.18 – 4.36 N·m`** 突破 `3.0 N·m` 额定值）。
     - **连续全幅换向提醒**：Block 上 **`±0.30`** 为零触限最大实测连续反转幅度（Bearing 可达 `±0.30–0.40`），**明天台架请从小幅扫转/换向起步**。

---

## 2. DM-J4310 原厂寄存器核对与安全操作协议

*(依据 `docs/datasheets/DM-J4310-2EC V1.1 减速电机使用说明书 V1.3 2026-09-14.pdf` pp.15–19；《调试助手 V1.4》不含 RID 表，以下全部地址与单位以 V1.3 为准。)*

### 2.1 明日上车必备份寄存器清单（改参前先截图保存）

| RID | 符号 | 类型 / 单位 / 范围 | 手册/GUI 参考值 | 原厂定义与注意事项 |
|---|---|---|---|---|
| `0x19` | `KP_ASR` | `float` / `[0, fmax]` | GUI `0.00618` | 速度环 Kp（**优先调**） |
| `0x1A` | `KI_ASR` | `float` / `[0, fmax]` | GUI `0.002` | 速度环 Ki（**`KP_ASR` 稳定后再调**） |
| `0x20` | `V_BW` (`fbw`) | `float` / **`Hz`** `(0, 500)` | GUI `40` | **速度环滤波带宽**（非闭环带宽！`τ=3 ms` ≈ `53 Hz`） |
| `0x22` | `VL_c1` (`Ki_speed`) | `float` / `(0, 1e4]`（推荐 `200–800`） | GUI `500` | **速度环增强系数**（非滤波/限幅系数） |
| `0x18` | `I_BW` | `float` / `[100, 1e4]` | 默认 `1000` | 电流环带宽（一般保持原值） |
| `0x1F` | `Deta` | `float` / `[1, 30]` | 默认 `4.0` | 手册注“未使用到”，先记录勿乱改 |
| `0x04` / `0x05` | `ACC` / `DEC` | `float` / **转子侧 `Krad/s²`** | GUI `2` / **`-2`** | 非 MIT 模式加减速度；**`DEC` 必须为负数** |
| `0x03` | `OC_Value` | `float` / `(0, 1.0)` **占 `Imax` 比例** | 默认 `0.8`（推荐 `≤0.98`） | 过流保护值（**不是安培数！严禁放大**） |
| `0x3B` | `Imax` | `float` RO / `A` | 以实车读出为准 | 驱动板最大采样相电流 |
| `0x09` | `TIMEOUT` | `uint32` / `50 μs/count` | GUI `0`（关闭） | 确认实车是否开启 CAN 超时保护 |
| `0x15–0x17` | `PMAX/VMAX/TMAX` | `float` / `rad, rad/s, N·m` | M: `12.5/30/10` | **两份手册默认值不一致，务必核对实车与固件一致** |
| `0x3D` / `0x3E` | `Tpcb` / `Tmtr` | `float` RO / `°C` | 保护 `120°C` / `OT_Value ≤100°C` | 调试时重点盯防实时温度（外壳 `≤65°C` 仅作保守手感参考） |
| `0x10` / `0x14` / `0x21` | `NPP` / `Gr` / `IQ_c1` | `14` / `10` / `2500` | — | **严禁修改！**（且原厂**无 `TOR_LIMIT`、无速度环积分限幅寄存器**） |

### 2.2 DMTool 安全写入流程（必读）
1. **`读参数`**：读取并截图备份全部当前值（**不要重新运行原厂参数标定/零点**，除非明确异常）。
2. **`暂存`（调试期首选）**：在线试参一律点 **`暂存`**（仅写入 RAM、立即生效、掉电丢失、**不消耗 Flash 寿命**）。
3. **`写参数`（仅确认最终值后固化）**：**必须先将电机置为失能（`失能` / `0xFF×7 0xFD`）** → 点击 **`写参数`**（等价 CAN `0x7FF [ID_L, ID_H, 0xAA, 0x01]`，写入 Flash 耗时 ≤`30 ms` 并**自动软复位**，Flash 寿命约 `10,000` 次勿频繁连点）→ 再点击 **`读参数`** 复核已持久化。

---

## 3. 明日上车第一步：3 速台实验 + 自动辨识脚本（约 10 分钟）

1. **优先换装纯 3D 打印双 F625ZZ 轴承张紧器（V2.2，含完整打印图纸与六步装配图册）**（文件在 `D:\Desktop\Files\0总装\大yaw同步带轴承张紧装置\`，V2.2 已完成 72 姿态 360° 扫掠 **0 碰撞**、最小动态间隙 **`4.450 mm`**、M4 背墙 **`6.0 mm`**、`Ø5.40 mm` M5 轴孔/隔套孔最不利间隙 **`+0.050 mm` PASS**、全套无需特种钢垫与热熔嵌件）。**打印前请先打印独立校准试块 `大yaw张紧器_打印公差校准试块.STL`**，并对照 `manufacturing_pack\LAB_PRINT_AND_ASSEMBLY_GUIDE.md` 实测孔径与 `M5×30` 穿出量（选项 A `DIN 985 ny5` 名义 `+0.95 / +0.85 mm`；可选备选 B `DIN 934 + Loctite 243` 名义 `+1.95 / +0.85 mm`，须确认后替换）。
2. 若暂需用滑动压块过渡，控制遥控器保持大 Yaw 约 `1.1 / 2.0 / 3.0 rad/s` 各持续 10 s，录下含 `t, big_yaw_pos, big_yaw_vel, big_yaw_torque` 的 CSV 日志，直接运行配套自动辨识脚本：
   ```bash
   cd /home/shm-white/rm_sentry_sim
   .venv/bin/python -B analysis/big_yaw_drag/identify_real_log.py 你的实测日志.csv \
     --out-json analysis/big_yaw_drag/out/real_sysid.json \
     --out-png analysis/big_yaw_drag/out/real_sysid.png
   ```
   - 自动判定 **`spatial_ripple`（主频随转速线性移动，机械周期阻力主导 → 必须换轴承）** 还是 **`fixed_hz_pole`（主频恒定 ~1 Hz，控制环主导）**，并自动分解 `1..6/rev` 谐波与库伦/Stribeck/粘滞阻力。

---

## 4. 明日上车第二步：DM-J4310 内部速度环分步调参

> **警告**：仿真增益（`1.55→4.5`, `46→100`）是关节侧等效 SI 单位，**严禁直接把数字填进 DMTool**！请以 **实车读出原值为 `1.0×` 基准**，按相对倍率配合 **`暂存`** 渐进调节。

| 步骤 | `KP_ASR (0x19)` | `KI_ASR (0x1A)` | `V_BW (0x20, Hz)` | 观察目标 | 止损/回退判据 |
|---|---:|---:|---:|---|---|
| **0（基线）** | `1.0×` | `1.0×` | 原值 | 记录抖动幅度、平均力矩、`0x3E Tmtr` / `0x3D Tpcb` | — |
| **1（补阻尼）** | **`1.4×`** | `1.0×` | 原值 | 确认无高频啸叫、抖动明显收敛 | 出现 >20 Hz 嗡鸣/齿隙振颤 → 退回 `1.2×` |
| **2（起步档 `M-bal`）** | **`1.613×`** | **`1.304×`** | 原值（暂不盲改 `V_BW`） | 对应 Sprint 3A `main/stock_cap_balanced`；全部倍率各自相对原值、**不可累乘** | 过冲变大或启动打齿 → 退回步 1 |
| **3（首选终点 `M-mid`）** | **`2.065×`** | **`1.630×`** | 视实测响应微调 | 对应 Sprint 3A **唯一首选 `main/stock_cap_mid`**（40/40 零触限） | 静止细颤、噪音增大或温升过快 → 退回步 2 |

- **额外实车杠杆**：如提高 `KP_ASR`/`KI_ASR` 后低频跟踪仍偏软，可在手册推荐区间 `200–800` 内小步试调 **`0x22 VL_c1` (`Ki_speed`)**。注：仿真 `vel_fb_tau` 由 `3 → 2 ms` 尚无与 `V_BW`/`VL_c1` 的原厂换算标定，请以实车响应为准，勿直接填数字。
- **好消息**：原厂本就**无速度环积分限幅寄存器（固定 `1.65 N·m`）**；Sprint 3A 已用 189 次双板验证证明仅靠 `main/stock_cap_mid`（固定 `1.65 N·m`、零改固件）即可压低 Block 扫转纹波 **`56.2%`**、Bearing 回放误差 **`9.0%`**。

---

## 5. 可选次级备选：温和固件外环补丁 `fw_rate_p`（仅在需要时评估）

**首选推荐 `main/stock_cap_mid` 不需要修改固件！** 仅当未来确认压块工况仍需更小低速波纹且可接受动态回放驱动误差小幅上升时，才评估温和、无积分的 **`fw_rate_p.patch`**（`include/robotics/vehicle/profiles/sentry.hpp`）：

```diff
--- a/include/robotics/vehicle/profiles/sentry.hpp
+++ b/include/robotics/vehicle/profiles/sentry.hpp
@@ -110,13 +110,13 @@
                 .deceleration_limit_rad_s2 = 5.0f,
                 .stop_epsilon_rad_s = 0.01f};
     // World heading P and rate PI are independent of the motor's internal velocity loop.
-    cal.big_yaw_heading = {.heading_kp = 3.0f,
+    cal.big_yaw_heading = {.heading_kp = 2.0f,
                            .heading_rate_max_rad_s = 6.0f,
-                           .rate_kp = 0.25f,
+                           .rate_kp = 0.5f,
                            .rate_ki = 0.0f,
                            .integral_max_rad_s = 1.5f,
                            .release_epsilon_rad_s = 1e-4f,
-                           .native_acceleration_rad_s2 = 45.0f};
+                           .native_acceleration_rad_s2 = 25.0f};
```

> ⚠ **明确不建议上 `fw_rate_pi_strong`（`rate_kp=0.85, rate_ki=1.5`）**：
> - 对带延时的速度外环，$u = r + K_p(r - y)$ 在 $K_p \ge 1.0$ 时必然失稳。Sprint 2C 动态轨迹回放已证实 `fw_rate_pi_strong/fast` 会使压块驱动误差恶化 **+52.9%**，并在换装轴承后将回放力矩 RMS 放大至 **`3.043×`**（峰值 **`4.22 N·m`**）。
> - 若未来仅针对纯压块且非激烈自瞄场景单独尝试更大 `rate_kp`，也应先保持 `rate_ki=0`，按 `0.50 → 0.65` 分步试探，切勿一步到位。

---

## 6. 换装双 F625ZZ 轴承张紧器（V2.2）后的回查

1. **安装核验**（详见 `D:\Desktop\Files\0总装\大yaw同步带轴承张紧装置\manufacturing_pack\`）：
   - **先打印独立校准试块 `大yaw张紧器_打印公差校准试块.STL`**，按 `LAB_PRINT_AND_ASSEMBLY_GUIDE.md` 表格记录实测 `Ø16.36 / Ø5.40 / Ø4.50` 孔、M4/M3 螺母槽与 `0.32 mm` 双缝，单独做孔洞补偿（勿全局缩放）。
   - 对照 printable 图册 `sheet_01_base_slider.png`、`sheet_02_bridge_roller_shim_coupon.png`、`sheet_03_assembly_exploded.png` 完成六步装配；装完后确认 `M5×30` 穿出锁母（选项 A `DIN 985 ny5` 或经确认后备选 B `DIN 934 + Loctite 243`）、尾端不顶碳板，且**手指轻拨 Ø40 惰轮可自由顺滑空转数圈**。
   - 断电手动旋转云台 360° 检查 `-Y` 侧电池盒上方线束、C620 插头（最小静态间隙 `1.745 mm`）及 `M4×30` 全螺纹调节螺钉扳手操作空间。
2. **参数是否需要回退？**
   - 如果采用 **`main/stock_cap_mid`（`×2.065 / ×1.630`）或 `main/stock_cap_balanced`**：**完全不需要回退！** 换装轴承后 `main/stock_cap_mid` 回放驱动误差反而比 `stock` 低 **`9.0%`**，扭矩比仅 **`1.042×`（`0.6718 N·m`）**，40/40 零触限。
   - 如果此前临时用了激进的 `fast` 档（`2.5× / 2.2×`）或 `fw_rate_pi_strong`：**必须回调至 `stock_cap_mid` 与原版 `main`**，避免动态目标跟踪时力矩爆冲（`1.82× – 3.04×`）。

---

## 7. 关联报告与工具

- **总索引与离线交互台架看板（Pipe 1–4 汇总）**：`/home/shm-white/rm_sentry_sim/analysis/big_yaw_drag/MASTER_SUMMARY.md` · `bench_dashboard/big_yaw_bench_dashboard.html`
- **V2.4 完整工程图册 PDF 与离线 3D STL 检查器**：`D:\Desktop\Files\0总装\大yaw同步带轴承张紧装置\manufacturing_pack\大yaw张紧器_V2.4_完整工程图册.pdf` · `v24_stl_viewer_offline.html` · `sheet_04_slicer_overhang_wrench.png`
- **V2.3 解析力学与离线张紧力计算器**：`/home/shm-white/rm_sentry_sim/analysis/sw_tensioner/mechanics_calc/belt_tension_calculator.html`
- **Pipe 4 精调与 `tau3_bal` 终验报告**：`/home/shm-white/rm_sentry_sim/analysis/big_yaw_drag/PIPE4_OPTIMIZATION_REPORT.md` · `PIPE4_TAU3_CONFIRM_REPORT.md`
- **硬件可实现最终验证报告（Sprint 3A，189 次验证）**：`/home/shm-white/rm_sentry_sim/analysis/big_yaw_drag/PIPE3_REALIZABLE_REPORT.md`
- **双工况通用 Pareto 报告（Sprint 2C，80 次验证）**：`/home/shm-white/rm_sentry_sim/analysis/big_yaw_drag/PIPE2_PARETO_REPORT.md`
- 多随机种子 / 回放 / 热预算报告（Sprint 2A）：`/home/shm-white/rm_sentry_sim/analysis/big_yaw_drag/PIPE2_VALIDATION_REPORT.md`
- 复现报告：`/home/shm-white/rm_sentry_sim/analysis/big_yaw_drag/REPRO_REPORT.md`
- 调参矩阵报告：`/home/shm-white/rm_sentry_sim/analysis/big_yaw_drag/TUNING_REPORT.md`
- V2.4 CAD 360° 扫掠、舵轮避让、工具净空、9 孔核验与公差报告：`D:\Desktop\Files\0总装\大yaw同步带轴承张紧装置\pipe2_verify\PIPE2_CAD_VERIFY.md`
- 实车日志辨识脚本（已修复 `k=1` 与两速检测至 **100%/100%**）：`/home/shm-white/rm_sentry_sim/analysis/big_yaw_drag/identify_real_log.py`
- 仿真启动器预设：`./start.sh` 已内置 `big_yaw_tensioner_drag` 逼真度选项
