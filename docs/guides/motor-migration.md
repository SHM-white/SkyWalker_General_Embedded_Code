# 电机持续目标与逐轴恢复：旧代码迁移

> **定位**：指导旧代码从“会话/组级就绪门控”模型迁移到现行“持续目标 + 逐轴自动恢复”契约，避免仅替换方法名却残留已废弃的全员阻塞逻辑。  
> **权威源码 / 配置**：[motor.hpp](../../include/drivers/motor/motor.hpp) · [can_bus.hpp](../../include/drivers/motor/can_bus.hpp) · [公共电机模型](../modules/drivers/motor.md) · [周期工作流](motor-workflow.md)  
> **核心参数 / 不变量**：`MotorSession`、`RecoveryGate`、`ready()`、`clearFault()` 及板间 `resume_generation` 均已移除；`enable()` 只表达持续运行意图，恢复由 `Motor` / `CanBus` 逐轴独立完成。

推荐阅读顺序：[公共电机模型](../modules/drivers/motor.md) → [控制封装](../modules/control/motor-control.md) → [周期工作流](motor-workflow.md)。完整函数签名与调用示例见 [DJI 接口](../api/motor-dji.md)、[DM 接口](../api/motor-dm.md) 与 [速度/位置控制器接口](../api/motor-control.md)。

## 1. 范式切换：从全员就绪门控到逐轴独立恢复

```mermaid
flowchart LR
    subgraph Old["旧模型（已移除）"]
        O1["ready() / clearFault() /<br/>MotorSession / RecoveryGate"] -->|"任一轴未就绪即阻断"| O2["Group 故障传播<br/>整组停机等待人工重授权"]
    end

    subgraph New["现行契约"]
        N1["输入源有效性与意图<br/>(与 MotorState 解耦)"] -->|"每周期持续 enable + update"| N2["各 Motor 端点独立恢复<br/>CanBus 按槽统一 commit()"]
    end
```

## 2. 旧假设与现行契约对照

| 旧代码 / 旧假设 | 现行契约 | 迁移修改动作 |
| --- | --- | --- |
| `MotorSession`、`RecoveryGate` 或 `Group` 统一托管机构恢复 | 已删除；`Motor` / `CanBus` 逐轴自动恢复 | 删除组级故障锁存和设备恢复后的人工重新授权逻辑 |
| 用 `ready()` / `clearFault()` / preflight 门控目标写入 | 公共 `ready()` / `clearFault()` 已移除；合法目标持续接受 | 初始化阶段校验能力，运行期持续下发，不再以 `Active`/`ready` 门控 |
| `enable()` 成功等同于电机已上线或已运动 | `enable()` 仅保存用户持续运行意图 | 诊断中分开展示 `enabled_requested`、实际 `state`、`feedback_fresh` 与 `output_permitted` |
| 单轴 `update`/`setter` 返回等待或一轴离线就停止全部轴 | 等待设备或参考期间合法目标仍正常接收 | 逐轴记录返回值，禁止提前 `return` 跳过同总线其他轴或 `commit()` |
| `Group` 将单台故障传播给所有成员 | `Group` 只做显式批量 `enable`/`disable` 与状态统计 | 联动停机必须来自明确业务意图，不可沿用组级恢复状态机 |
| 重复调用 `commit()` 能续期命令超时 | 命令生产时间仅来自 `setter` | 由真实控制周期生产新目标；总线重发不刷新命令年龄 |
| 反馈计算完成后再读取当前代次提交 | 输出绑定计算所依据快照的 `enable_generation` | 使用同一快照代次；标准控制器已通过专属 producer 自动绑定 |
| 丢失多圈位置后把恢复首帧直接当新零点 | 连续位置等待可信参考，绝对位置按模式恢复 | 明确选择位置模式；仅在有可信参考时执行 reseed |
| `reset()` 会重置 `StartupRelative` 原点 | `reset()` 仅清零本轴控制历史（积分/微分等） | 保留可信原点；恢复流程不采集任意新零点 |
| 恢复后补发掉线期间积压的历史目标 | 每轴只保留最新有效目标且受原年龄约束 | 不在应用层排队补发旧轨迹；恢复不会复活停机前旧命令 |
| 自动恢复过程中发送 DM `SaveZero` | 自动恢复绝不执行 `SaveZero` | 持久零点仅限独立硬件标定操作，不纳入软件重试 |
| DJI 共享帧中任一轴停机即把整帧清零 | 共享帧按槽位独立决策输出 | 保留同帧其余正常槽位的有效目标，由 `CanBus` 统一编码发送 |
| 板间依赖 `resume_generation` 或反馈 ready 才允许发控 | 板间 v4 无 `resume_generation`，严格校验原生产年龄 | 两板同步升级 v4；保留 `boot_id`、producer sequence 与原年龄，禁止重盖当前时间 |

## 3. 现行周期任务模板

```cpp
// 前提：静态对象已完成构造、attach/start 与 configure。
// input_valid 必须源自真实用户/外部输入有效期，绝不由 MotorState 推导。
void controlTick(bool input_valid, float left_target, float right_target, float dt_s) {
    if (input_valid) {
        recordCallError(left_motor.enable());
        recordCallError(right_motor.enable());
        recordCallError(left_axis.update(left_target, dt_s));
        recordCallError(right_axis.update(right_target, dt_s));
    } else {
        recordCallError(left_motor.disable());
        recordCallError(right_motor.disable());
    }
    recordCallError(can_bus.commit().error);
}
```

多条物理 CAN 须分别 `commit()`，一条出错不能漏掉其余总线。同时区分四个独立观测事件：**停止请求返回 0、停止帧 TX 完成、驱动回报 `Disabled`、机械真正停稳**。停机前在途 CAN 帧可能稍后到达；存在机械互锁要求时，须在业务层表达共同停止意图，切勿把独立恢复误解为机械同步保障。

## 4. 迁移与验收待办清单

- [ ] 核对电机型号、控制模式、ID/`master_id`、`Timing`、唯一物理 CAN 所有权与 `attach()`/`start()` 返回值。
- [ ] 移除旧版会话管理、组级恢复、人工 `clearFault()`、`ready()`/preflight 与 `resume_generation`。
- [ ] 将运行意图改为仅由启停操作、急停与真实输入有效期驱动，不从电机反馈状态反向推导。
- [ ] 所有轴每周期持续接收目标，每条 CAN 末尾统一 `commit()`，逐项记录返回码。
- [ ] 自写反馈闭环严格绑定同一快照的 `enable_generation`；控制器已绑定电机后不混用普通 `setter`。
- [ ] 遥测中分开展示目标接收、输出许可、反馈新鲜度、实际 `MotorState`、位置参考与停止进度。
- [ ] 覆盖测试：失联重接、单轴故障隔离、CAN 控制器恢复、停机后新目标下发、位置参考丢失。
- [ ] 两板同步升级板间 v4 并保留原始生产年龄；存在联动约束的机构由业务层显式控制共同停机。
- [ ] 按 [文档同步清单](../maintenance.md) 更新关联 API、主题页、样例与架构浏览器说明。

> 新契约在条件恢复后会立即执行最新有效目标。现场上电前务必按对应单轴样例完成空载接线、模式、单位、限幅与机械限位验证。
