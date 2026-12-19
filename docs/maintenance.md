# 文档更新与代码同步清单

> **定位**：规定固件源码演进时各层 Markdown 文档、离线 Mermaid 架构浏览器与 `dev`/`main` 分支的同步分工、校验门禁和发布流程。  
> **权威源码 / 配置**：[文档中心](README.md) · [架构浏览器](architecture-browser/README.md) · [架构数据](architecture-browser/architecture-data.js) · [扫描脚本](architecture-browser/workspace_docs.py)  
> **核心参数 / 不变量**：当前文档体系对齐 **2026-12-20 重构基线**（`GimbalApp` / `ChassisApp`、`VehicleCalibration`、`BoardIndicator`、UART7 921600 运行期诊断、1 Mbps 板间 v4 与离线 Mermaid 11.4.1 架构浏览器）。公开 API 唯一真相在 `docs/api/*.md`，`data.js` 不再保存重复接口数组。

## 同步与发布工作流

```mermaid
flowchart LR
    Code["源码 / 配置变更"] --> Map["按源码映射表定位受影响文档"]
    Map --> Edit["更新 docs/api、docs/modules、<br/>docs/guides、应用与协议正文 + Mermaid 图"]
    Edit --> Browser["同步 architecture-data.js /<br/>data.js / vehicle-diagram.js"]
    Browser --> Verify["校验相对链接零断链、<br/>Mermaid 语法与离线浏览器渲染"]
    Verify --> Sync["main / dev 非强制快进同步<br/>与 GitHub Pages 部署核验"]
```

## 1. 当前重构基线与事实边界

- **现行基线**：`2026-12-20` 重构基线（对应 `GimbalApp` / `ChassisApp` C++20 模块化应用、`VehicleCalibration` 编译期多车型标定、`BoardIndicator` 声光分诊、UART7 921600 运行期可切换 `Diagnostics` 与 SirinLink V2、1 Mbps 板间 v4，以及本地内置 `vendor/mermaid.min.js` 11.4.1 的离线架构浏览器）。
- **目录与接口真相**：`docs/architecture-browser/workspace_docs.py` 自动递归发现仓库 Markdown，但无法校验语义正确性；公开签名、参数、单位、返回码与时序统一维护在 `docs/api/*.md`，浏览器直接读取原文件。
- **代码存在 ≠ 实板验收**：文档必须明确区分“已实现代码”“待配置/待装配”与“已完成实板带载验收”，禁止把构建通过或历史提交记录写成整车验收结论。

## 2. 文档分工表

| 位置 | 维护内容 | 触发更新时机 |
| --- | --- | --- |
| `docs/api/*.md` | 公开签名、参数、单位、返回码、错误码、时序、边界、示例、生命周期与源码链接 | 公开 API 或运行契约变化 |
| `docs/modules/**` | 模块职责、数据流、算法/协议原理、Kconfig/设备树前提与 Mermaid 架构图 | 模块内部行为、状态机或配置变化 |
| `docs/guides/**` | 跨模块工作流、声光与遥测观测、故障分诊、UART DMA、车型标定与旧代码迁移 | 调用链、并发边界、诊断通道或标定结构变化 |
| `docs/applications/**` | 双主控应用线程、`GimbalApp`/`ChassisApp` 装配、权限来源与已知缺口 | 正式应用主循环、任务分配或外设接入变化 |
| `config/vehicle/installed/README.md`、`samples/bringup/README.md` | 实车引脚/DMAMUX 资源、独立上车阶段、诊断布局与硬件确认边界 | 共享 overlay/conf 或上车工程变化 |
| `docs/protocols/interboard-v4.md` | 板间 v4 字节布局、CRC16、单位、年龄、`boot_id` 与 1 Mbps 传输约定 | 板间消息类型、字段或线协议版本变化 |
| `samples/**/README.md`、`tests/**/README.md` | 独立样例入口、构建命令、接线前提与预期现象 | 样例或测试入口变化 |
| 根 `README.md`、[docs/README.md](README.md) | 推荐阅读路线、权威源码速查表与离线浏览器入口 | 顶层结构、关键能力或基线切换 |
| `docs/dev/**` | 现行调参参考、待实施方案、现场排障记录与已落地档案（过时方案移入 `docs/dev/archive/`） | 方案状态变更；不作为现行 API 权威入口 |
| `docs/architecture-browser/data.js` | 模块稳定 ID、分类、摘要、接入状态、依赖与 Markdown 路径 | 模块增删、依赖变化或接入状态变更 |
| `architecture-data.js`、`vehicle-diagram.js` | 当前/目标架构、调用链、主图连线与源码基线 | 实际装配、数据流向或基线提交变化 |
| `app.js` / `reader*.css` / `vendor/mermaid.min.js` / `workspace_docs.py` / `run.sh` | 离线 Mermaid 渲染、响应式排版、静态索引与提交历史生成、Pages 部署 workflow | 阅读体验修复、Mermaid 升级或发布流程变化 |

## 3. 按源码变化定位文档表

| 源码变化范围 | 至少检查并同步的文档 |
| --- | --- |
| `include/drivers/motor`、`drivers/motor` | [公共模型](modules/drivers/motor.md)、[DJI](modules/drivers/motor-dji.md)、[DM](modules/drivers/motor-dm.md)、[DJI API](api/motor-dji.md)、[DM API](api/motor-dm.md)、[周期工作流](guides/motor-workflow.md)、[旧代码迁移](guides/motor-migration.md) 及电机样例 |
| `include/drivers/led`、`drivers/led`、`include/drivers/buzzer`、`drivers/buzzer` | [板载声光驱动](modules/drivers/indicators.md)、[声光诊断与遥测](guides/debugging.md)、[故障排查](guides/troubleshooting.md) 及 `samples/status_*` |
| `include/drivers/imu`、`drivers/imu` | [IMU 模块](modules/drivers/imu.md)、[IMU API](api/imu.md)、[故障排查](guides/troubleshooting.md) |
| `include/control`、`lib/control` | [电机控制器](modules/control/motor-control.md)、[控制算法](modules/control/algorithms.md)、[控制器 API](api/motor-control.md)、[PID API](api/pid.md)、[Kalman API](api/kalman.md) |
| `include/robotics`、`lib/robotics` | [机器人总览](modules/robotics/robotics.md)、[执行器](modules/robotics/executors.md)、[命令服务](modules/robotics/command-service.md)、[独立恢复](modules/robotics/command-recovery.md)、[API 参考](api/README.md) 与架构主图 |
| `include/communication`、`lib/communication` | [通信层](modules/communication/communication.md)、[板间 v4](protocols/interboard-v4.md)、[板间传输后端](modules/communication/interboard-transports.md)、[UART DMA](guides/uart-dma.md) 及通信 API |
| `applications/sentry_*`、`include/robotics/vehicle/*`、`config/vehicle/installed/*` | [双主控架构](applications/dual-controller.md)、[主循环流程](applications/main-loop-flow.md)、[多车型标定](guides/vehicle-calibration.md)、[声光诊断与遥测](guides/debugging.md)、两应用 README 与 `installed/README.md` |
| `boards/**`、`dts/**`、`Kconfig`、`CMakeLists.txt` | [快速开始](getting-started/quickstart.md)、[板级支持](getting-started/boards.md)、[架构与构建](getting-started/architecture.md)、[样例索引](getting-started/samples.md) 与 [故障排查](guides/troubleshooting.md) |

## 4. `dev` / `main` 双向同步约定

1. 先比较 `main...dev` 与 `dev...main`。若 `main` 无独有提交，优先**非强制快进（fast-forward）** `main` 至 `dev`，避免制造无意义的合并提交。
2. 在最新 `main` 上校对应用 README、模块/API、板间协议、文档中心与架构浏览器；纯文档改动保留实际固件能力基线与硬件未验收状态。
3. 文档提交落入 `main` 后，再以非强制快进将 `dev` 指向该提交，确保最终双向 compare 为 identical；若任一分支出现并行提交，严禁强推覆盖，先人工核对分歧。
4. GitHub Pages 发布须检查对应 workflow 执行结果与在线页面内容，仓库推送成功不代表静态站点已刷新。

## 5. 每次更新检查清单

### 5.1 确定源码基线与范围

- [ ] 确认目标分支、完整 commit 与核对日期，按源码映射表列出受影响文档。
- [ ] 明确区分“已有源码”“配置未完成”与“实板已验收”，不凭编译结果推断实机完成。
- [ ] 涉及破坏性契约变更时，同步更新阅读路线与旧到新迁移对照表。

### 5.2 正文、API 与元数据质量

- [ ] 对照最新头文件与 `.cpp` 实现同步 `docs/api/*.md` 签名、参数、单位、返回码、错误码、线程/中断边界与生命周期。
- [ ] 一个 C/C++ 代码块内的多个声明各自独占一行；接口小节标题保持简短，完整参数留在 fenced code 中。
- [ ] 主线页面顶栏 Metadata Quick-Card 齐全（定位 / 权威源码 / 核心参数与不变量），标题无遗留数字编号前缀。
- [ ] 清理过期波特率/队列参数、历史提交号与已删除的旧设备树绑定表述，确保与当前源码、overlay 与 Kconfig 一致。

### 5.3 Mermaid v11 图示与离线浏览器

- [ ] 所有 Mermaid 围栏（` ```mermaid ` ... ` ``` `）成对闭合，仅使用兼容 Mermaid 11.4.1 的图类型（`flowchart` / `sequenceDiagram` / `stateDiagram-v2`）。
- [ ] 凡节点或边标签包含括号 `()`、方括号 `[]`、冒号 `:`、斜杠 `/`、`<br/>` 或标点时，一律使用双引号包裹（如 `A["名称 (说明)<br/>细节"]`）。
- [ ] 运行 `bash docs/architecture-browser/run.sh`（默认端口 4173），确认离线环境下 `vendor/mermaid.min.js` 将全部新图正确渲染为 SVG，无解析错误与源码回退提示。
- [ ] 核对新增/改动页面的全部相对文件链接与页内锚点零断链；新逻辑模块同步 `data.js`、`architecture-data.js`、`vehicle-diagram.js` 的 `moduleId` 与源码基线。
- [ ] 如改动阅读排版或结构，顺手抽查桌面端目录跳转、代码复制与手机窄屏（360/390/430 px）横向滚动及侧栏抽屉。

### 5.4 验证、静态发布与归档

- [ ] 按任务授权执行并如实记录本次完成的验证命令与结果；未执行的构建/烧录/硬件实测明确标出。
- [ ] GitHub Pages 与其他静态部署须通过 `workspace_docs.py` 生成 `docs-index.json` 与 `history.json`（保留完整 Git 历史与 `vendor/mermaid.min.js`）。
- [ ] PR 说明中写清核对基线、行为变化、受影响文档、验证范围、未验证项与发布方式。

> 本地纯文本阅读 Markdown 无需启动服务器；使用离线架构浏览器时运行 `bash docs/architecture-browser/run.sh`（自动扫描含未提交文件），详见 [架构浏览器说明](architecture-browser/README.md#自动发现-markdown)。

## 6. 每轮更新记录模板

将下表复制到 PR 描述或变更记录中，未执行项保持未勾选并写明原因：

```md
代码基线：<branch>@<完整 commit>，<日期>
范围：<模块 / 应用 / 协议 / 指南>
行为变化：<原行为 → 当前行为>

- [ ] API / 模块 / 指南 / 应用 / 协议正文与权威源码对齐
- [ ] Mermaid v11 图示语法与离线架构浏览器渲染校验通过
- [ ] 全部改动页面相对链接零断链检查通过
- [ ] `data.js` / `architecture-data.js` / `vehicle-diagram.js` 与基线同步
- [ ] 样例 README、文档中心阅读路线与旧链接清理完成
- [ ] `main` / `dev` 同步与 GitHub Pages 部署状态确认

验证：<命令 / 结果>
未完成 / 未验证：<具体事项及原因>
在线版本：<地址>；部署提交：<commit>
```
