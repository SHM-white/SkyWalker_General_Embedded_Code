# 架构与接口浏览器

从两块 MC02 的整车图进入模块、控制循环与协议，直接阅读工作区 Markdown 和源码。

## GitHub Pages 在线部署链接

[https://shm-white.github.io/SkyWalker_General_Embedded_Code/docs/architecture-browser/](https://shm-white.github.io/SkyWalker_General_Embedded_Code/docs/architecture-browser/)

## 启动

在仓库根目录运行：

```sh
bash docs/architecture-browser/run.sh
```

打开 [http://127.0.0.1:4173/docs/architecture-browser/#overview](http://127.0.0.1:4173/docs/architecture-browser/#overview)。脚本启动 Python 文件服务器，并按请求扫描工作区 Markdown，按 Ctrl+C 停止。自定义端口可运行 `bash docs/architecture-browser/run.sh 8000`；从任意工作目录运行该脚本，都以仓库根目录提供文件。

页面无需 npm、CDN 或额外服务；扫描器仅使用 Python 标准库。使用服务器打开，才能通过 `fetch` 读取 Markdown 和源码；直接双击 `index.html` 不适合文件阅读。旧服务器若仍在以 `docs/` 为根目录运行，先停止，再用新脚本启动。

## 离线阅读 Mermaid 图示

通过本地服务器打开[双主控 main() 与控制循环](../applications/main-loop-flow.md)，可直接阅读初始化和控制周期流程图。阅读器用仓库内的 `vendor/mermaid.min.js`（Mermaid 11.4.1）在浏览器中把 `mermaid` 围栏代码块渲染为 SVG。断开外网后，本地文档、图示和源码仍可用。静态部署时也要保留该脚本。

- 每张图独立缩放。**−** 和 **＋** 每次调整 20 个百分点，范围为 60% 到 240%。**重置** 恢复 100%。放大后可在图内横向滚动，手机上可左右滑动。
- 展开 **查看 Mermaid 源码** 阅读定义。**复制源码** 直接复制围栏内文本，折叠时也可使用。
- 在 **显示 → 界面主题** 切换浅色、深色或跟随系统。主题变化时重新绘制图示并保留各图的缩放比例。打印时隐藏操作按钮和源码，图示适配版心。
- 脚本缺失或某张图解析失败时，阅读器显示提示并自动展开该图源码。其他图仍可独立阅读。

## 怎么阅读

| 入口                     | 解决的问题                                                                            |
| ------------------------ | ------------------------------------------------------------------------------------- |
| 整车架构 → 当前实际接入 | 现在源码真正连通了什么？两板如何分工？哪些配置仍阻断输出？                            |
| 整车架构 → 最终上车蓝图 | 视觉、IMU、双轴、底盘、发射和观测最终应如何装配？哪些部分仍待实现？                   |
| 模块关系                 | 谁依赖谁？点击节点高亮直接上游和消费者，并进入详细接口。                              |
| 接口与示例               | 21 个逻辑模块的职责、主要 API、参数、返回、错误、线程边界、调用顺序、配置和真实用法。 |
| 端到端调用链             | 从双板主循环、板间消息、车型标定到声光诊断，每一步由谁推进？                                |
| Markdown 文档            | 保留已有目录结构，内嵌阅读模块正文、指南、开发记录及样例 README。                     |
| 文档更新记录             | 最近哪些提交改动了文档、浏览器及部署流程？可展开查看涉及文件。                        |

顶部搜索支持模块说明、Markdown 接口签名、参数、示例、配置，以及文档标题和路径；接口检索文本由扫描器从 `docs/api` 自动提取，不需手工维护。按 `/` 聚焦搜索框；示例提供复制按钮。模块页的右侧目录可以直接跳到接口或示例，页面路由可收藏和分享给使用同一份本地服务器的人。

示例分为具体工程中的周期片段和带构造上下文的使用示意，适用范围写在代码块下方。真实设备、PID、机械参数及完整线程入口仍以链接到的应用或样例源码为依据。

## 阅读器与手机端

在线正文采用接近 Qt 接口手册的阅读排版：标题有明确层级，正文与代码使用较大的行距，C/C++ 代码块带轻量语法着色，并保留原文换行、缩进与复制功能。长代码默认可横向滚动，点击“自动换行”切换阅读方式；**手机窄屏默认自动换行**，需要精确查看缩进时可切回“横向滚动”。

桌面宽屏提供右侧粘性章节目录；平板和手机改为正文上方的“本页目录”折叠入口，不丢失页面内跳转。小屏侧栏以抽屉形式打开，可点击遮罩关闭，搜索框尽量保留输入宽度。宽表格在自身区域内横向滚动，不会撑宽整个页面；阅读器不加载外部前端依赖。

重要：**代码块中的多个声明也已在 `docs/api/*.md` 原始 Markdown 按函数分行**，所以 GitHub 和 VS Code 阅读同样受益；浏览器不应依靠正则擅自改写用户源码。长签名的完整参数仍在原始接口代码块中，接口标题以便于目录速查的函数名为主。

## 外观、代码布局与移动端关系图

右上角的 **显示** 菜单提供两个独立的全局偏好：

- **界面主题**：跟随系统（默认）、浅色、深色。跟随系统时会响应操作系统切换；深色模式覆盖 Markdown、代码、架构 SVG、关系图和调用链，不使用整页反色滤镜。
- **所有代码块**：自适应屏幕（默认：桌面横向滚动、手机自动换行）、横向滚动、自动换行。此选项是 **全局设置**，在任意代码块上点击“全部横向滚动 / 全部自动换行”也会同步修改全部已加载代码块及后续打开的文档。

设置保存在当前浏览器的 `localStorage` 中，刷新和跨文档跳转保留；隐私模式禁用本地存储时仅保证当前页面的切换效果。

窄屏不再强制把整张模块依赖图缩小到不可读：模块关系页优先提供 **模块选择、上下游详情及分层列表**，完整 SVG 放入可展开的横向滚动区域。调用链页把原来的横向时间轴替换为可独立展开的纵向步骤卡片，场景选择保留在顶部。首页“当前实际接入”和“最终上车蓝图”两种图在手机上均提供按物理角色分组的文字版、全部连线索引和按需展开的原始矢量图；桌面完整图增加缩放按钮。第二层按职责调用链在小屏按纵向排列。

## 自动文档提交记录

“文档更新记录”不再写死少量历史提交。页面从 `docs/architecture-browser/history.json` 读取最近 **100 条触及 Markdown、文档浏览器或 Pages 部署脚本** 的 Git 提交；纯固件改动不会混入列表。每条展示提交原始标题、哈希、北京时间和可展开的改动路径；可直接打开 GitHub 提交查看差异。较早的记录默认折叠。

本地 `run.sh` 在每次读取历史时运行 `git log`，要求工作区有 `.git` 和可用的 Git CLI。GitHub Pages 部署先用 `fetch-depth: 0` 获取完整历史，再通过 `workspace_docs.py` 同时生成 Markdown 目录和提交历史；静态站点显示部署时的快照，下一次部署后才更新。浅克隆的本地工作区只能列出已获取的提交，不会捏造缺失的记录。

## 状态怎么理解

- **已有代码**：当前仓库存在这项模块能力或调用路径。它不代表已完成真实接线、带载验证或整车验收。
- **接入 / 配置未完成**：基础模块已实现，但正式应用尚未装配，或板级、协议、参考、功率等配置仍有缺口。
- **目标 / 待实现**：最终蓝图中的建议扩展，当前没有对应的完整应用链路。

总览的箭头表示运行时数据方向；模块关系图的箭头表示“被依赖模块 → 使用者”，两种关系有各自说明。蓝图中的待接入测量路径以虚线标注。

## 当前源码基线

架构数据对应 `main@08513dc`（2026-12-20），采用 Zephyr、C++20 和默认 sentry 标定。顶栏版本取自 `architecture-data.js` 的 `baseline`。模块页先列当前装配和源码入口，再展示 `docs/api/` 原文。原文可能沿用旧基线，实际通信参数和应用行为以所链接的设备树、配置与源码为准。

两个 `main()` 都用 `activeCalibration()` 构造静态应用对象，调用 `init()` 后进入 `run()`。两板使用 [core::PeriodicLoop](../../include/core/periodic_loop.hpp) 等待绝对节拍。下表列出配置目标，实际间隔见 `tick.dt_us`。

| 应用 | 控制循环 | 电机与传感器 | 外部通信 |
| --- | --- | --- | --- |
| [GimbalApp](../../applications/sentry_gimbal/src/gimbal_app.cpp) | 九阶段，1 ms（1 kHz） | CAN1 小 Yaw GM6020、摩擦轮与拨盘，CAN2 Pitch J4310，CAN3 外置达妙头部 IMU，板载 BMI088 测载体航向 | UART5 100000 8E1 遥控，USB CDC ACM 视觉，USART1 921600 导航，USART10 板间 |
| [ChassisApp](../../applications/sentry_chassis/src/chassis_app.cpp) | 六阶段，2 ms（500 Hz） | CAN1 四舵向，CAN2 四轮驱，CAN3 大 Yaw J4310，板载 BMI088 测车体运动 | USART1 板间，USART10 115200 裁判 |

云台用 `RcControlAdapter` 处理解锁和导航保持。[HeadImuTracker、ManualHeadTarget 与 SpinController](../../applications/sentry_gimbal/src/head_imu_tracker.hpp) 分别负责头部测量评估、手动世界目标和旋转请求。板间控制提交与视觉反馈均配置为 2 ms。

- **板间通信**使用 [v4 协议](../protocols/interboard-v4.md)，链路速率为 1 Mbps（1000000 8N1）。[10 类消息](../../include/communication/interboard/interboard_protocol.hpp)涵盖心跳、底盘控制与约束、底盘反馈、裁判原帧分片、旧版可选操作消息、大 Yaw 请求与反馈、载体航向和双向电机在线位。
- **车型标定**由 [Kconfig](../../lib/Kconfig) 的 `choice SKYWALKER_VEHICLE_PROFILE` 选择。[active_vehicle.hpp](../../include/robotics/vehicle/active_vehicle.hpp) 提供默认 [sentry](../../include/robotics/vehicle/profiles/sentry.hpp) 或[模板车型](../../include/robotics/vehicle/profiles/template_vehicle.hpp)的 `VehicleCalibration`，七个 `*_profile.hpp` 配置工厂头文件共用这套参数。详见[多车型标定指南](../guides/vehicle-calibration.md)。
- **串口诊断**使用 UART7 921600 8N1。[Diagnostics](../../include/robotics/vehicle/diagnostics.hpp) 支持 Log、VOFA、Off 和 SirinLink V2，可通过串口在运行时调整模式与周期。[默认值](../../include/robotics/vehicle/diagnostics_config.hpp)为 VOFA、20 ms。[GimbalTelemetry](../../applications/sentry_gimbal/src/gimbal_telemetry.cpp) 使用 schema 113，[ChassisTelemetry](../../applications/sentry_chassis/src/chassis_telemetry.cpp) 使用 schema 109，并由 `BigYawStopTracker` 记录短暂停机。
- **板载声光诊断**由两板各自的 [BoardIndicator](../../include/robotics/vehicle/board_indicator.hpp) 驱动。按 [MC02 设备树](../../boards/damiao/dm_mc02/dm_mc02.dts)，WS2812 使用 SPI6，`StatusBuzzer` 通过 TIM12_CH2/PB15 的 PWM 驱动无源蜂鸣器。灯色与提示音见[调试与观测](../guides/debugging.md)。

**验收边界**　当前应用已装配双轴、四舵轮、大 Yaw 和发射执行器。实测功率闭环、真实热量与许可来源、拨盘参考、有载发射及整车实板验收仍待完成。车型确认值仅记录配置选择。

## 维护文件

| 文件                            | 维护内容                                                      |
| ------------------------------- | ------------------------------------------------------------- |
| `index.html` / `styles.css` / `reader.css` / `reader-ui.css` | 页面骨架、主题选择、关系图与响应式阅读排版 |
| `app.js`                      | 路由、搜索、Markdown 与源码读取、离线 Mermaid 渲染与交互 |
| `data.js`                     | 模块摘要、分类、状态、依赖图布局和 Markdown 参考路径          |
| `architecture-data.js`        | 代码基线、当前调用路径、缺口、上车蓝图、场景与启动顺序        |
| `vehicle-diagram.js`          | 当前与目标主图的节点、物理分区、显式数据连线及标签            |
| `workspace_docs.py`          | 自动扫描 Markdown、提取标题与分组，并生成文档 Git 提交索引 |
| `run.sh`                      | 以仓库根目录启动文件服务器和动态扫描端点                       |

修改公开接口时更新 `docs/api/*.md` 和模块主题正文；签名、参数、返回、时序、错误、示例、生命周期和配置只在 Markdown 中维护。`data.js` 保留导航摘要、依赖和实际接入状态，不再保存接口 / 示例数组。全部模块详情复用 Markdown 阅读器，编辑器和 GitHub 可直接阅读；浏览器的代码块仍支持复制。每轮更新按[文档同步清单](../maintenance.md)执行。`depends` 使用已有模块 ID，供依赖图和上下游文字导航共用。

修改实际应用装配时同步当前链路、缺口和主图；蓝图仍待实现的连接不得标成已接入。主图节点通过稳定的 `moduleId` 关联模块，模块与场景的 `sources` 使用仓库相对路径。

## 自动发现 Markdown

无需维护文档列表。`run.sh` 以仓库根目录作为工作区，每次进入 Markdown 文档页、搜索或点击“刷新目录”时，页面请求 `docs-index.json`，服务器重新递归扫描 `.md` 文件（扩展名不区分大小写）。尚未提交的新增文件也会出现，删除、改名和标题修改在下次扫描后生效；读取正文仍直接请求原文件。

标题来自第一个 Markdown 标题（支持 ATX 和 Setext，跳过围栏代码块），无标题时使用文件名。已知文档目录按入门、模块、应用、指南、协议规范、接口参考和开发记录等分组，样例和其他目录按路径分组；根 README、旧迁移说明和自建目录也自动加入。隐藏文件/目录、`AGENTS.md`、符号链接、`build`/`build-*`、`dist`、`_site`、`node_modules`、`target`、`vendor`、`__pycache__`、`venv`、`env`、`coverage`、`htmlcov` 被排除，避免把依赖、内部指令或生成产物加入目录。

GitHub Pages 的发布流程在仓库归档后自动生成索引。在线静态站点展示的是该次部署的 Markdown 快照，无法直接扫描访问者的本地磁盘；新增或删除文档在下一次部署后生效。其他静态部署在打包前运行（`_site` 是准备好的部署根目录）：

```sh
python3 docs/architecture-browser/workspace_docs.py \
  --root _site --output _site/docs/architecture-browser/docs-index.json
```

普通 `python3 -m http.server` 不提供动态扫描，需要先生成同路径 JSON；使用 `run.sh` 不需要生成或提交它。生成文件已被 Git 忽略。目录加载失败时页面提供重试提示，并保留上次成功加载的结果；全局搜索和总览数量使用同一份目录。

阅读器处理标题、段落、链接、代码块、表格、列表、引用和任务项，不执行 Markdown 内的 HTML 或脚本；原始文件入口始终保留。整车架构图和模块关系图由浏览器根据本目录的架构数据绘制。
