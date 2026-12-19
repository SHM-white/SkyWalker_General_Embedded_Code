'use strict';
// Navigation and graph metadata only. Interface details live in docs/api/*.md.
window.SKYWALKER_CATEGORIES = [
  "工程与板级",
  "驱动与感知",
  "控制算法",
  "通信与输入",
  "机器人与仲裁",
  "调试与观测"
];
window.SKYWALKER_GRAPH_COLUMNS = [
  {
    "title": "设备与测量",
    "ids": [
      "boards",
      "imu",
      "kalman",
      "uart"
    ]
  },
  {
    "title": "协议与输入",
    "ids": [
      "remote",
      "referee",
      "vision",
      "interboard"
    ]
  },
  {
    "title": "决策与编排",
    "ids": [
      "command-sources",
      "command",
      "application",
      "telemetry"
    ]
  },
  {
    "title": "机构执行",
    "ids": [
      "gimbal",
      "inertial",
      "chassis",
      "big-yaw",
      "shooter"
    ]
  },
  {
    "title": "算法与电机",
    "ids": [
      "pid",
      "motor-control",
      "motor-dji",
      "motor-dm"
    ]
  }
];
window.SKYWALKER_MODULES = [
  {
    "id": "application",
    "title": "双主控应用与执行器",
    "category": "机器人与仲裁",
    "status": "ready",
    "summary": "Zephyr C++20 双主控。GimbalApp 每 1 ms（1 kHz）执行九阶段循环，ChassisApp 每 2 ms（500 Hz）执行六阶段循环。",
    "responsibility": "两个 main() 分别用 activeCalibration() 构造静态 App。init() 启动设备和服务，run() 用 core::PeriodicLoop 调度 step()。各板统一提交已启动的电机总线。",
    "statusNote": "默认 sentry 周期为配置目标。实际间隔看 tick.dt_us，实测功率闭环、有载发射及整车实板验收待完成。",
    "depends": [
      "command",
      "interboard",
      "inertial",
      "gimbal",
      "chassis",
      "big-yaw",
      "shooter",
      "referee",
      "telemetry",
      "boards"
    ],
    "reference": "docs/api/application.md",
    "sources": [
      "docs/applications/main-loop-flow.md",
      "applications/sentry_gimbal/src/gimbal_app.cpp",
      "applications/sentry_chassis/src/chassis_app.cpp",
      "include/core/periodic_loop.hpp",
      "docs/guides/vehicle-calibration.md"
    ]
  },
  {
    "id": "motor-dji",
    "title": "DJI 电机与共享 CAN 总线",
    "category": "驱动与感知",
    "status": "ready",
    "summary": "DJI 电机共用 Motor 与 CanBus，电流指令以 A 表示。同一物理 CAN 上的多个目标由应用集中提交。",
    "responsibility": "Motor 保存各轴的目标和反馈，CanBus 管理收发与恢复。Group 用于批量操作。",
    "statusNote": "云台 CAN1 挂 GM6020 小 Yaw、两台 M3508 摩擦轮和 M2006 拨盘。底盘 CAN1 挂四台 GM6020 舵向电机，CAN2 挂四台 M3508 轮驱电机。",
    "depends": [
      "boards"
    ],
    "reference": "docs/api/motor-dji.md",
    "sources": [
      "include/drivers/motor/dji_motor.hpp",
      "include/robotics/vehicle/gimbal_profile.hpp",
      "include/robotics/vehicle/shooter_profile.hpp",
      "include/robotics/vehicle/chassis_profile.hpp"
    ]
  },
  {
    "id": "motor-dm",
    "title": "达妙电机：MIT / 速度 / 位置速度",
    "category": "驱动与感知",
    "status": "ready",
    "summary": "两板各有一台达妙 J4310。云台 Pitch 使用 MIT 模式，底盘大 Yaw 使用原生速度模式。",
    "responsibility": "达妙驱动处理协议、反馈、使能和重试。应用通过 Motor 和 CanBus 交换目标与状态，MIT 力矩以 N·m 表示。",
    "statusNote": "Pitch 在云台 CAN2，大 Yaw 在底盘 CAN3。驱动器模式、方向与量程仍需在实物上核对。",
    "depends": [
      "boards"
    ],
    "reference": "docs/api/motor-dm.md",
    "sources": [
      "include/drivers/motor/dm_motor.hpp",
      "include/robotics/vehicle/gimbal_profile.hpp",
      "include/robotics/vehicle/big_yaw_profile.hpp",
      "include/robotics/vehicle/motion_profile.hpp"
    ]
  },
  {
    "id": "imu",
    "title": "IMU：独立采集、姿态与加热",
    "category": "驱动与感知",
    "status": "ready",
    "summary": "板载 BMI088 分别测量云台载体和底盘车体。云台 CAN3 另接达妙头部 IMU，提供头部姿态和角速度。",
    "responsibility": "ImuReceiver 独立采集，消费者按快照中的时间戳和参考判断数据可用性。库另有 RS485 来源与加热支持。",
    "statusNote": "HeadImuTracker 检查头部质量与参考变化。板间 0x0404 传云台载体航向，视觉反馈取外置头部 IMU。安装变换与实机响应待核实。",
    "depends": [
      "boards",
      "kalman",
      "pid",
      "uart"
    ],
    "reference": "docs/api/imu.md",
    "sources": [
      "include/drivers/imu/imu_receiver.hpp",
      "include/drivers/imu/bmi088_imu.hpp",
      "include/drivers/imu/dm_imu_can.hpp",
      "applications/sentry_gimbal/src/gimbal_app.cpp",
      "applications/sentry_chassis/src/chassis_app.cpp"
    ]
  },
  {
    "id": "kalman",
    "title": "姿态 EKF 与通用 Kalman / Matrix",
    "category": "控制算法",
    "status": "ready",
    "summary": "QuaternionEkf 用于 BMI088 姿态估计。库还提供通用线性 Kalman 滤波和矩阵运算。",
    "responsibility": "每个 QuaternionEkf 实例维护自己的姿态、协方差和初始化状态。通用 KalmanFilter 由调用方提供缓冲。",
    "statusNote": "GimbalApp 和 ChassisApp 各自持有估计器，云台同时启用载体平面航向计算。外置头部 IMU 保持独立参考。",
    "depends": [],
    "reference": "docs/api/kalman.md",
    "sources": [
      "include/control/attitude_ekf.hpp",
      "include/control/kalman_filter.h",
      "applications/sentry_gimbal/src/gimbal_app.cpp",
      "applications/sentry_chassis/src/chassis_app.cpp"
    ]
  },
  {
    "id": "pid",
    "title": "PID、前馈、斜坡与角度工具",
    "category": "控制算法",
    "status": "ready",
    "summary": "PID、前馈、斜坡限速和角度运算为速度环与位置环提供基础计算。",
    "responsibility": "调用方传入采样间隔、目标与反馈，控制算法计算校正量并按配置限幅。设备收发和运行授权由上层负责。",
    "statusNote": "增益、输出范围和机械参数随机构变化。底盘大 Yaw 的原生速度内环由 J4310 驱动器执行。",
    "depends": [],
    "reference": "docs/api/pid.md",
    "sources": [
      "include/control/pid.h",
      "include/control/feedforward.h",
      "include/control/slew_rate_limiter.h",
      "include/control/angle.h"
    ]
  },
  {
    "id": "motor-control",
    "title": "VelocityMotor / PositionMotor 硬件闭环",
    "category": "控制算法",
    "status": "ready",
    "summary": "VelocityMotor 与 PositionMotor 按轴保存目标，读取反馈并计算控制输出。",
    "responsibility": "configure() 设置控制器，update() 推进计算，telemetry() 提供观测。控制器把输出交给 Motor，物理 CAN 由应用提交。",
    "statusNote": "目标被接受后仍需检查本轴 output_valid 和反馈时效。主动停止、掉线恢复和命令过期各有独立语义。",
    "depends": [
      "motor-dji",
      "motor-dm",
      "pid"
    ],
    "reference": "docs/api/motor-control.md",
    "sources": [
      "include/control/velocity_motor.hpp",
      "include/control/position_motor.hpp",
      "docs/guides/motor-workflow.md"
    ]
  },
  {
    "id": "boards",
    "title": "MC02 板级资源与车型标定",
    "category": "工程与板级",
    "status": "ready",
    "summary": "MC02 的 DTS 与 installed overlay/conf 确定外设。Kconfig choice SKYWALKER_VEHICLE_PROFILE 选择车型标定。",
    "responsibility": "active_vehicle.hpp 按车型提供 VehicleCalibration。gimbal、chassis、swerve、big_yaw、manual、motion、shooter 七个 *_profile.hpp 工厂接收标定参数。",
    "statusNote": "默认 profiles/sentry.hpp，模板 profiles/template_vehicle.hpp 的接线确认关闭。两板共用 UART7 诊断、SPI6 WS2812 和 TIM12_CH2/PB15 无源蜂鸣器。",
    "depends": [],
    "reference": "docs/api/boards.md",
    "sources": [
      "docs/guides/vehicle-calibration.md",
      "boards/damiao/dm_mc02/dm_mc02.dts",
      "config/vehicle/installed/common.overlay",
      "config/vehicle/installed/gimbal.overlay",
      "config/vehicle/installed/chassis.overlay",
      "include/robotics/vehicle/active_vehicle.hpp"
    ]
  },
  {
    "id": "uart",
    "title": "异步 UART 与 DMA",
    "category": "通信与输入",
    "status": "ready",
    "summary": "AsyncUart 在回调中复制接收数据，通信线程读取带时间戳与断流代次的字节块。",
    "responsibility": "每个实例独占设备和 DMA 缓冲，接收双缓冲与发送副本独立管理。解析器负责处理断流，业务层判断消息时效。",
    "statusNote": "两板的板间链路各有 __nocache 缓冲。云台导航走 USART1，视觉使用 USB CDC ACM，底盘裁判走 USART10。",
    "depends": [
      "boards"
    ],
    "reference": "docs/api/uart.md",
    "sources": [
      "include/communication/async_uart.hpp",
      "lib/communication/async_uart.cpp",
      "docs/guides/uart-dma.md"
    ]
  },
  {
    "id": "remote",
    "title": "DR16 遥控输入",
    "category": "通信与输入",
    "status": "ready",
    "summary": "云台 UART5 以 100000 8E1 接收 DR16。RemoteReceiver 发布摇杆、拨杆、拨轮和键鼠快照。",
    "responsibility": "接收线程解码 18 字节帧并跟踪在线状态。RcControlAdapter 处理解锁、模式选择和导航保持，GimbalApp 将会话交给命令服务。",
    "statusNote": "启动时评估输入是否会产生动作。手动档失联撤权，导航档可进入 navigation_hold。对端掉线或 boot ID 变化会撤销原授权。",
    "depends": [
      "uart"
    ],
    "reference": "docs/api/remote.md",
    "sources": [
      "include/communication/remote/remote_receiver.hpp",
      "include/robotics/command/rc_control_adapter.hpp",
      "include/robotics/vehicle/startup_action.hpp",
      "applications/sentry_gimbal/src/gimbal_app.cpp"
    ]
  },
  {
    "id": "referee",
    "title": "裁判许可与功率预算",
    "category": "通信与输入",
    "status": "ready",
    "summary": "底盘 USART10 以 115200 8N1 接收裁判数据，完整原始帧通过 v4 RefereeData 分片转发到云台。",
    "responsibility": "RefereeReceiver 更新本地快照。云台 InterBoardRefereeSource 提供许可信息，并将重组帧交给导航串口。",
    "statusNote": "当前应用未强制要求云台、底盘和发射的裁判许可。裁判预算与缓冲信息不能替代实测功率或有载验收。",
    "depends": [
      "uart"
    ],
    "reference": "docs/api/referee.md",
    "sources": [
      "include/communication/referee/referee_receiver.hpp",
      "applications/sentry_chassis/src/chassis_app.cpp",
      "applications/sentry_gimbal/src/gimbal_app.cpp",
      "docs/protocols/interboard-v4.md"
    ]
  },
  {
    "id": "interboard",
    "title": "双主控板间通信",
    "category": "通信与输入",
    "status": "ready",
    "summary": "板间 v4 共 10 类消息，云台 USART10 ↔ 底盘 USART1，1 Mbps（1000000 8N1）。",
    "responsibility": "InterBoardEndpoint::start() 启动独立收发线程。应用提交命令和状态、读取快照，检查 boot ID、输入年龄与反馈生产时间。",
    "statusNote": "0x0001 Heartbeat、0x0101 ChassisControl、0x0102 ChassisConstraint、0x0103 ChassisFeedback、0x0201 RefereeData 原帧分片、0x0301 OperatorControl 旧可选消息、0x0402 BigYawRequest、0x0403 BigYawFeedback、0x0404 GimbalImuYaw 载体航向、0x0501 MotorStatus 双向在线位。",
    "depends": [
      "uart",
      "boards"
    ],
    "reference": "docs/api/interboard.md",
    "sources": [
      "docs/protocols/interboard-v4.md",
      "include/communication/interboard/interboard_protocol.hpp",
      "lib/communication/interboard_endpoint.cpp",
      "config/vehicle/installed/gimbal.overlay",
      "config/vehicle/installed/chassis.overlay"
    ]
  },
  {
    "id": "vision",
    "title": "视觉链路与 AB 协议",
    "category": "通信与输入",
    "status": "ready",
    "summary": "云台通过 USB CDC ACM 交换 AB 帧，接收 29 字节视觉目标并发送 43 字节反馈。",
    "responsibility": "VisionSource 向仲裁器提供目标。GimbalApp 区分视觉已选中和当前可执行，要求头部就绪、双轴反馈有效且参考一致。",
    "statusNote": "VisionReceiver 反馈周期配置为 2000 µs。姿态与角速度取自头部 IMU，实际弹速与弹数来源仍待补齐。",
    "depends": [
      "uart"
    ],
    "reference": "docs/api/vision.md",
    "sources": [
      "include/communication/vision/ab_protocol.hpp",
      "lib/communication/vision_receiver.cpp",
      "applications/sentry_gimbal/src/gimbal_app.cpp"
    ]
  },
  {
    "id": "command",
    "title": "命令仲裁与后台服务",
    "category": "机器人与仲裁",
    "status": "ready",
    "summary": "CommandManager 在后台采样、仲裁并发布 CommandSnapshot。云台按操作会话、行为版本和模式筛选决策。",
    "responsibility": "CommandArbiter 处理来源选择、时效和许可。GimbalApp 用 setOperatorGate() 更新授权，执行器再检查本地条件。",
    "statusNote": "正式云台支持手动、导航和巡航扫描。SpinController 独立管理手动与巡航的旋转请求。",
    "depends": [
      "command-sources"
    ],
    "reference": "docs/api/command.md",
    "sources": [
      "lib/robotics/command_manager.cpp",
      "lib/robotics/command.cpp",
      "applications/sentry_gimbal/src/gimbal_app.cpp"
    ]
  },
  {
    "id": "command-sources",
    "title": "来源适配与手动映射",
    "category": "机器人与仲裁",
    "status": "ready",
    "summary": "RemoteSource、VisionSource 和 NavigationSource 提供操作、瞄准与导航输入。InterBoardRefereeSource 单独提供许可。",
    "responsibility": "来源适配器保留原始时间和参考。ManualCommandMapper 合并摇杆与键鼠，RcControlAdapter 决定模式和授权。",
    "statusNote": "云台使用 UART5 遥控、USB CDC 视觉和 USART1 921600 8N1 导航。板间重组的裁判帧可转给导航接收器。",
    "depends": [
      "remote",
      "vision",
      "referee",
      "interboard"
    ],
    "reference": "docs/api/command-sources.md",
    "sources": [
      "include/robotics/command/receiver_sources.hpp",
      "lib/robotics/receiver_sources.cpp",
      "include/robotics/command/rc_control_adapter.hpp",
      "applications/sentry_gimbal/src/gimbal_app.cpp"
    ]
  },
  {
    "id": "gimbal",
    "title": "云台单轴与本地执行",
    "category": "机器人与仲裁",
    "status": "ready",
    "summary": "GimbalExecutor 执行小 Yaw 与 Pitch，分别处理直接控制输入和编码器控制路径。",
    "responsibility": "GimbalAxis 维护机械范围与关节目标，PositionMotor 按轴计算。GimbalApp 处理来源切换、反馈有效性和总线提交。",
    "statusNote": "小 Yaw GM6020 在 CAN1，Pitch J4310 在 CAN2。每轮对已启动的两条电机 CAN 各提交一次，机械零位与限位待实板确认。",
    "depends": [
      "motor-control",
      "command"
    ],
    "reference": "docs/api/gimbal.md",
    "sources": [
      "lib/robotics/gimbal_executor.cpp",
      "include/robotics/vehicle/gimbal_profile.hpp",
      "applications/sentry_gimbal/src/gimbal_app.cpp"
    ]
  },
  {
    "id": "chassis",
    "title": "舵轮底盘与功率缩放",
    "category": "机器人与仲裁",
    "status": "ready",
    "summary": "ChassisApp 以 500 Hz 将云台系平移目标转换至车体系，ChassisExecutor 和 SwerveHardware 驱动四套舵轮。",
    "responsibility": "坐标转换使用大 Yaw 连续编码器位置。车体 BMI088 提供角速度，舵轮运动学计算各轮的转向和轮驱目标。",
    "statusNote": "底盘 CAN1 接四舵向，CAN2 接四轮驱。当前未要求功率预算，也未启用估算回退。实测功率闭环待接入。",
    "depends": [
      "pid",
      "motor-dji",
      "interboard",
      "imu"
    ],
    "reference": "docs/api/chassis.md",
    "sources": [
      "applications/sentry_chassis/src/chassis_app.cpp",
      "include/robotics/chassis/reference_v4_motion.hpp",
      "lib/robotics/chassis_executor.cpp",
      "include/robotics/vehicle/chassis_profile.hpp"
    ]
  },
  {
    "id": "telemetry",
    "title": "串口遥测与板载声光诊断",
    "category": "调试与观测",
    "status": "ready",
    "summary": "Diagnostics 通过 UART7（921600 8N1）输出 Log / VOFA / Off / SirinLink V2，可在运行时切换模式和周期。",
    "responsibility": "GimbalTelemetry 使用 schema 113。ChassisTelemetry 使用 schema 109，BigYawStopTracker 保留短暂停机事件。两板均支持 SirinLink V2 变量发布。",
    "statusNote": "上电默认 VOFA、20 ms。BoardIndicator 通过 SPI6 WS2812 和 StatusBuzzer 无源 PWM 蜂鸣器（TIM12_CH2/PB15）提示板级状态。",
    "depends": [
      "boards"
    ],
    "reference": "docs/api/telemetry.md",
    "sources": [
      "docs/guides/debugging.md",
      "include/robotics/vehicle/diagnostics.hpp",
      "include/robotics/vehicle/diagnostics_config.hpp",
      "include/robotics/vehicle/board_indicator.hpp",
      "lib/robotics/vehicle_diagnostics.cpp",
      "applications/sentry_gimbal/src/gimbal_telemetry.cpp",
      "applications/sentry_chassis/src/chassis_telemetry.cpp"
    ]
  },
  {
    "id": "inertial",
    "title": "头部惯性云台适配",
    "category": "机器人与仲裁",
    "status": "ready",
    "summary": "HeadImuTracker 评估头部姿态和参考，ManualHeadTarget 维护手动世界目标。视觉与手动惯性控制共用 HeadImuVisionController。",
    "responsibility": "控制器结合关节测量、载体角速度和双 Yaw 分配结果，为小 Yaw 与 Pitch 生成直接控制输入。",
    "statusNote": "手动惯性条件不满足时可走编码器路径。已选视觉目标参考不匹配时，根据授权和许可保持或停用。",
    "depends": [
      "imu",
      "gimbal",
      "command"
    ],
    "reference": "docs/api/inertial.md",
    "sources": [
      "applications/sentry_gimbal/src/head_imu_tracker.cpp",
      "lib/robotics/head_imu_vision_controller.cpp",
      "applications/sentry_gimbal/src/gimbal_app.cpp"
    ]
  },
  {
    "id": "big-yaw",
    "title": "大 Yaw 回中与独立速度环",
    "category": "机器人与仲裁",
    "status": "ready",
    "summary": "DualYawMotionAllocator 在云台分配小 Yaw 关节运动和大 Yaw 世界角速度。底盘在 CAN3 执行 J4310 原生速度控制。",
    "responsibility": "BigYawWorldHeadingFollower 结合 0x0404 载体航向与车体陀螺，将 0x0402 世界角速度请求转换为关节速度。BigYawExecutor 发布反馈。",
    "statusNote": "0x0403 回传大 Yaw 反馈，ChassisTelemetry 记录停止原因。驱动器配置与带载响应待实板核实。",
    "depends": [
      "imu",
      "motor-control",
      "motor-dm",
      "interboard"
    ],
    "reference": "docs/api/big-yaw.md",
    "sources": [
      "lib/robotics/dual_yaw_motion_allocator.cpp",
      "lib/robotics/big_yaw_heading_follower.cpp",
      "include/robotics/vehicle/motion_profile.hpp",
      "applications/sentry_chassis/src/chassis_app.cpp"
    ]
  },
  {
    "id": "shooter",
    "title": "摩擦轮与拨盘发射执行",
    "category": "机器人与仲裁",
    "status": "partial",
    "summary": "ShooterExecutor 处理摩擦轮与拨盘目标，GimbalApp 将命令来源、云台状态和标定确认值交给执行器。",
    "responsibility": "云台先判断操作授权、会话与来源，再更新执行器。两台摩擦轮与拨盘和小 Yaw 共用 CAN1。",
    "statusNote": "当前 require_heat 和 require_permission 均为 false。真实热量、许可及拨盘参考仍需核实，有载发射未验收。",
    "depends": [
      "command",
      "gimbal",
      "motor-control",
      "referee"
    ],
    "reference": "docs/api/shooter.md",
    "sources": [
      "applications/sentry_gimbal/src/gimbal_app.cpp",
      "lib/robotics/shooter_executor.cpp",
      "include/robotics/vehicle/shooter_profile.hpp"
    ]
  }
];
