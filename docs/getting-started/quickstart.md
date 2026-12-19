# 快速开始

> **定位**　从空工作区到第一次烧录，再确认串口、声光与应用配置。  
> **权威源码**　[west.yml](../../west.yml) · [control](../../samples/control/) · [诊断默认值](../../include/robotics/vehicle/diagnostics_config.hpp) · [串口命令解析](../../lib/robotics/vehicle_diagnostics.cpp)  
> **关键参数 / 不变量**　每个目标独立构建目录。实车 UART7 为 921600 8N1，教学样例按自己的 overlay 接线。

```mermaid
flowchart TD
    A["宿主机 west init → west update"] --> C["west build -p · 独立目录"]
    B["预构建开发容器已备好依赖"] --> C
    C --> D["隔离动力，核对探针 → west flash"]
    D --> E["上电安全检查：仅控制板供电，确认目标固件"]
    E --> F{"当前工程？"}
    F -->|control| G["看 console 自检结果"]
    F -->|"实车 IO 样例"| J["检查 UART7 诊断帧"]
    F -->|正式应用| H["看 WS2812，听蜂鸣器"]
    H --> I["UART7 · 921600 8N1<br/>SirinLink V2 / VOFA / Log"]
    J --> I
```

## 准备工作区

使用[开发容器](devcontainer.md)时，打开项目后直接进入第一次构建。以下步骤适用于宿主机。

先准备 Git、Python 虚拟环境、CMake、Ninja、设备树编译器和 ARM 工具链。在空的父目录执行以下命令。

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install west==1.5.0
west init -m https://github.com/SHM-white/SkyWalker_General_Embedded_Code.git skywalker_ws
cd skywalker_ws
west update
python -m pip install -r zephyr/scripts/requirements-base.txt -r zephyr/scripts/requirements-build-test.txt
west zephyr-export
cd skywalker_code
```

已有独立克隆时，在其父目录执行 `west init -l skywalker_code`，跳过上面的远程初始化和 `cd skywalker_ws`，从 `west update` 继续。已有 west 工作区则直接在工作区根执行 `west update`。清单锁定 Zephyr 并导入 CMSIS、CMSIS-DSP、STM32 HAL 等依赖。缺 SDK 时按 `zephyr/SDK_VERSION` 安装 ARM 工具链与 host tools，配方见 [Dockerfile](../../.devcontainer/Dockerfile)。

## 第一次构建和烧录

下文在 **skywalker_code 仓库根目录**执行。首次只给控制板和调试器供电，断开电机动力。先用[控制算法样例](../../samples/control/src/main.c)确认工具链与下载路径。

```bash
west build -p -b dm_mc02/stm32h723xx -d build/control samples/control
west flash -d build/control
```

- 看到 `control sample passed` 即可继续。若无输出，查生成的 `build/control/zephyr/zephyr.dts` 中 `zephyr,console`，区分 console 与样例 VOFA 口。
- 下载失败时核对目标电压、共地、探针与 `build/control/zephyr/runners.yaml`。默认 CMSIS-DAP，ST-Link 选择方法见[板级支持](boards.md)。
- 更换 board、overlay、binding 或配置后使用 `-p` 重新生成。`west flash -d` 始终指向刚构建的目录。

## 第一次看实车诊断

先烧录只启动诊断的 [gimbal_io](../../samples/bringup/gimbal_io/src/main.cpp)。该工程没有电机和 `BoardIndicator`，默认用 JustFloat 解码，检查 `I0=1`、`I5` 对应 `Ready`、`I6=1`。这一步只确认诊断链路。要单测灯或蜂鸣器，分别选 `samples/status_led` 或 `samples/status_buzzer`。

```bash
west build -p -b dm_mc02/stm32h723xx -d build/gimbal_io samples/bringup/gimbal_io
west flash -d build/gimbal_io
```

两板 [installed 配置](../../config/vehicle/installed/README.md)使用 `diagnostic-uart`，独占 **UART7 921600 8N1**。PE8 TX 接主机 RX，PE7 RX 接主机 TX，共地。默认 console、shell 和 banner 关闭。正式应用开机还可看 WS2812、听提示音，查[声光速查表](../applications/dual-controller.md)。

### 切换模式和周期

[diagnostics_config.hpp](../../include/robotics/vehicle/diagnostics_config.hpp) 设定上电默认 `DiagnosticOutput::Vofa` 和 `diagnostic_period_ms=20`。非 SirinLink 模式下，主机逐行发送 ASCII 命令，以 LF 结束，可带 CR，等号两侧不要加空格。

| 命令 | 预期 |
| --- | --- |
| `mode=log` | 读后续文本日志、状态与事件，启动信息不会重放 |
| `mode=vofa` | 用 VOFA JustFloat 读二进制曲线 |
| `mode=off` | 停止观测输出，仍可发 ASCII 命令 |
| `period=20` | 设置采样周期（ms）。只用十进制数字，0–4 按 5 处理，5–1000 原样采用，更大值忽略 |
| `mode=default` | 恢复编译时的输出模式，周期单独设置 |
| `mode=sirinlink` | 切入 SirinLink V2 二进制服务，需要启用 `CONFIG_SKYWALKER_SIRIN_LINK` |

进入 SirinLink 后 RX 交给协议引擎。通过 [CONFIG 参数](../../lib/robotics/sirin_link_params.cpp) `diag.mode`（0 VOFA、1 Log、2 Off、3 SirinLink）和 `diag.period_ms`（5–1000 ms）调整，或复位恢复编译默认。串口同一时间只交给一个程序。诊断周期不改变控制周期。

## 从观察到运动

1. 先用 [can_smoke](../../samples/motor/can_smoke/) 看总线接收，检查 CAN 速率、终端、反馈 ID 和供电。
2. 按[实车分阶段工程](../../samples/bringup/README.md)依次观察遥控、头部 IMU，再做单轴、双轴、板间和逐轮验证。架空机构、支撑 Pitch、清空供球通道、准备物理断电，从低限幅开始。
3. 进入[正式双主控应用](../applications/dual-controller.md)前核对上电策略。云台无遥控首帧也会默认进入自主导航，软件停止无法替代断电。

## 最小 C++ 应用

在仓库根目录新建 `my_app/src/`。以下三个路径均相对 `my_app/`。这个模板只验证入口，使用普通板级 console。需要覆盖外设时再加 `app.overlay`。

**CMakeLists.txt**

```cmake
cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(my_app)
target_sources(app PRIVATE src/main.cpp)
```

**prj.conf**

```conf
CONFIG_CPP=y
CONFIG_STD_CPP20=y
CONFIG_REQUIRES_FULL_LIBCPP=y
CONFIG_MAIN_STACK_SIZE=8192
CONFIG_PRINTK=y
```

**src/main.cpp**

```cpp
#include <zephyr/sys/printk.h>

int main() {
    printk("SkyWalker ready\n");
    return 0;
}
```

用 `west build -p -b dm_mc02/stm32h723xx -d build/my_app my_app` 构建。公共库通过 Zephyr module 与 Kconfig 引入。

### 接入设备树和电机

1. 在 `app.overlay` 启用物理节点，如 `&can1 { status = "okay"; };`。确认 alias、pinctrl、速率和 DMA 分配。
2. 在 `prj.conf` 启用 `CONFIG_CAN`、`CONFIG_SKYWALKER_DRIVER_MOTOR`，按型号选 `CONFIG_SKYWALKER_MOTOR_DJI` 或 `CONFIG_SKYWALKER_MOTOR_DM`。查看[架构与构建](architecture.md)补齐控制库。
3. 用 `DEVICE_DT_GET(DT_NODELABEL(can1))` 获取设备并检查 `device_is_ready()`。型号、方向、ID、减速比和限幅来自 C++ 配置。
4. 单条 CAN 只构造一个 `CanBus`，先对各电机调用 `attach()`，再启动总线 `start()`。直接使用控制器时调用 `configure()`，使用执行器时按其接口调用 `begin()`。各轴更新后统一 `commit()`。对照生成的 `zephyr/zephyr.dts` 与 `zephyr/.config` 定位缺项。

按目标继续查[样例索引](samples.md)、[DJI](../modules/drivers/motor-dji.md)、[达妙](../modules/drivers/motor-dm.md)、[通信](../modules/communication/communication.md)和[机器人算法](../modules/robotics/robotics.md)。
