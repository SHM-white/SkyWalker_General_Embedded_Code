'use strict';
// The documentation history is loaded separately from history.json.
window.SKYWALKER_ARCHITECTURE = {
  "baseline": {
    "branch": "main",
    "commit": "08513dc",
    "date": "2026-12-20"
  },
  "current": {
    "summary": "GimbalApp 负责输入仲裁、头部控制与发射，ChassisApp 执行四舵轮和大 Yaw。两板通过 1 Mbps UART 交换 v4 消息，各自用 core::PeriodicLoop 调度控制循环。",
    "lanes": [
      {
        "title": "云台 · GimbalApp · 1 ms",
        "steps": [
          {
            "moduleId": "remote",
            "title": "采样与操作授权",
            "note": "UART5 100000 8E1 接收 DR16。RcControlAdapter 管理解锁和导航保持，CommandManager 按会话与行为版本提供决策。",
            "status": "ready"
          },
          {
            "moduleId": "command",
            "title": "手动、导航与巡航",
            "note": "USB CDC 接入视觉，USART1 921600 接入导航。SpinController 处理手动与巡航的旋转请求。",
            "status": "ready"
          },
          {
            "moduleId": "imu",
            "title": "区分头部与载体",
            "note": "CAN3 外置达妙 IMU 由 HeadImuTracker 评估。板载 BMI088 提供载体航向和角速度。",
            "status": "ready"
          },
          {
            "moduleId": "inertial",
            "title": "头部目标与双 Yaw 分配",
            "note": "ManualHeadTarget 保存手动世界目标。HeadImuVisionController 结合关节反馈与分配结果生成双轴输入。",
            "status": "ready"
          },
          {
            "moduleId": "gimbal",
            "title": "双轴与发射共用总线",
            "note": "CAN1 连接 GM6020 小 Yaw、两台摩擦轮和拨盘，CAN2 连接 J4310 Pitch。每轮对已启动的电机总线各提交一次。",
            "status": "ready"
          }
        ],
        "parallel": false
      },
      {
        "title": "底盘 · ChassisApp · 2 ms",
        "steps": [
          {
            "moduleId": "interboard",
            "title": "板间快照与会话",
            "note": "云台 USART10 ↔ 底盘 USART1，1000000 8N1。Endpoint 线程收发 v4 消息，控制循环读取快照并同步对端 boot ID。",
            "status": "ready"
          },
          {
            "moduleId": "chassis",
            "title": "平移坐标转换",
            "note": "用大 Yaw 连续编码器角和标定参数将云台系平移转换到车体系，结合车体角速度处理旋转补偿。",
            "status": "ready"
          },
          {
            "moduleId": "chassis",
            "title": "四舵轮执行",
            "note": "ChassisExecutor 调用 SwerveHardware。CAN1 接四台舵向电机，CAN2 接四台轮驱电机。",
            "status": "ready"
          },
          {
            "moduleId": "big-yaw",
            "title": "大 Yaw 世界航向跟随",
            "note": "0x0402 提供世界角速度请求，0x0404 提供载体航向。跟随器结合车体陀螺，BigYawExecutor 经 CAN3 驱动 J4310。",
            "status": "ready"
          },
          {
            "moduleId": "interboard",
            "title": "总线提交与状态回传",
            "note": "提交三条已启动的电机总线，发布执行状态、0x0403 大 Yaw 反馈和 0x0501 电机在线位。",
            "status": "ready"
          }
        ],
        "parallel": false
      },
      {
        "title": "两板配置与观测",
        "steps": [
          {
            "moduleId": "boards",
            "title": "多车型标定",
            "note": "Kconfig choice SKYWALKER_VEHICLE_PROFILE 选择标定。activeCalibration() 将 VehicleCalibration 交给两个 App 和七个配置工厂头文件。",
            "status": "ready"
          },
          {
            "moduleId": "referee",
            "title": "裁判原始帧转发",
            "note": "底盘 USART10 115200 接收裁判帧。0x0201 分片传至云台，重组后交给许可来源和导航串口。",
            "status": "ready"
          },
          {
            "moduleId": "telemetry",
            "title": "分板遥测",
            "note": "GimbalTelemetry 使用 schema 113。ChassisTelemetry 使用 schema 109，BigYawStopTracker 记录短暂停机。两板均发布 SirinLink V2 变量。",
            "status": "ready"
          },
          {
            "moduleId": "telemetry",
            "title": "运行时诊断",
            "note": "Diagnostics 使用 UART7 921600 8N1，可切换 Log / VOFA / Off / SirinLink V2 和采样周期。",
            "status": "ready"
          },
          {
            "moduleId": "telemetry",
            "title": "板载声光提示",
            "note": "BoardIndicator 将板级原因、活动状态和错误映射到 WS2812（SPI6）和 StatusBuzzer（无源 PWM，TIM12_CH2/PB15）。",
            "status": "ready"
          }
        ],
        "parallel": true
      }
    ],
    "gaps": [
      {
        "title": "实车接线与机械标定",
        "detail": "sentry 配置中的接线、IMU 安装、视觉执行与发射约束标志为 true。电机方向、机械零位、安装变换及有效轮径仍需现场记录。",
        "source": "include/robotics/vehicle/profiles/sentry.hpp"
      },
      {
        "title": "实测功率闭环",
        "detail": "当前 power_model 为 false。底盘未强制功率预算，也未允许估算功率回退，仍缺实测功率与模型标定。",
        "source": "include/robotics/vehicle/chassis_profile.hpp"
      },
      {
        "title": "发射约束与有载验收",
        "detail": "云台已装配 ShooterExecutor，当前 require_permission 和 require_heat 关闭。真实许可、热量来源和拨盘参考待核实。",
        "source": "applications/sentry_gimbal/src/gimbal_app.cpp"
      },
      {
        "title": "视觉反馈完整性",
        "detail": "AB 上行采用头部 IMU 的姿态与角速度，允许未知弹道数据。实际弹速、弹数与参考会话仍需核实。",
        "source": "applications/sentry_gimbal/src/gimbal_app.cpp"
      },
      {
        "title": "车体速度与里程计",
        "detail": "ChassisApp 发布执行状态、大 Yaw 反馈和电机在线位。车体实测速度及功率摘要仍待接入。",
        "source": "applications/sentry_chassis/src/chassis_app.cpp"
      },
      {
        "title": "周期与实板验收",
        "detail": "1 ms 和 2 ms 是默认调度目标。实际周期、失联响应、机械带载表现和双板联合运行需要实板记录。",
        "source": "docs/applications/main-loop-flow.md"
      }
    ]
  },
  "target": {
    "summary": "在现有双主控和 v4 链路上补齐实测反馈、现场标定与验收记录。虚线标出仍需独立测量的反馈路径。",
    "lanes": [
      {
        "title": "车型与实物",
        "steps": [
          {
            "moduleId": "boards",
            "title": "统一两板标定",
            "note": "按车型核对硬件版本、各轴方向、零位和行程。",
            "status": "partial"
          },
          {
            "moduleId": "imu",
            "title": "核实惯性参考",
            "note": "记录头部、载体与车体的安装变换、质量和参考变化。",
            "status": "partial"
          },
          {
            "moduleId": "referee",
            "title": "确认约束来源",
            "note": "核实裁判输出许可、功率预算、热量及各项时间戳。",
            "status": "partial"
          }
        ],
        "parallel": true
      },
      {
        "title": "控制与执行",
        "steps": [
          {
            "moduleId": "command",
            "title": "授权与仲裁",
            "note": "由操作会话和模式约束手动、导航、巡航与视觉目标。",
            "status": "ready"
          },
          {
            "moduleId": "gimbal",
            "title": "双轴与头部控制",
            "note": "验证惯性控制、编码器回退和姿态参考切换。",
            "status": "partial"
          },
          {
            "moduleId": "big-yaw",
            "title": "双 Yaw 联动",
            "note": "核实世界航向跟随、关节速度与停止响应。",
            "status": "partial"
          },
          {
            "moduleId": "chassis",
            "title": "四轮组合",
            "note": "核实车体系方向、轮速反馈和旋转补偿。",
            "status": "partial"
          },
          {
            "moduleId": "shooter",
            "title": "供弹约束",
            "note": "补齐实际许可、热量与拨盘参考后记录有载验证结果。",
            "status": "partial"
          }
        ],
        "parallel": false
      },
      {
        "title": "实测反馈与验收",
        "steps": [
          {
            "moduleId": "vision",
            "title": "视觉反馈",
            "note": "补充独立弹速、弹数来源和明确的参考会话。",
            "status": "planned"
          },
          {
            "moduleId": "chassis",
            "title": "速度与功率",
            "note": "接入真实车体速度、里程计与实测功率闭环。",
            "status": "planned"
          },
          {
            "moduleId": "telemetry",
            "title": "实板观测",
            "note": "用双板遥测对齐事件、控制周期与失联恢复记录。",
            "status": "partial"
          }
        ],
        "parallel": true
      }
    ],
    "requirements": [
      {
        "title": "操作会话",
        "detail": "决策与当前会话、版本和模式匹配。对端重启后重新判定授权。"
      },
      {
        "title": "输入与生产时间",
        "detail": "保留原始输入年龄和状态生产时间，重发不延长旧数据的有效期。"
      },
      {
        "title": "坐标与单位",
        "detail": "区分头部姿态、载体航向、车体角速度和关节速度。跨板目标保留约定的参考系与单位。"
      },
      {
        "title": "物理总线归属",
        "detail": "每板在同一轮内暂存机构目标，对已启动的每条电机 CAN 总线各提交一次。"
      },
      {
        "title": "实测反馈",
        "detail": "仅在测量有效时置位。命令速度、功率预算与软件计数分别保留其来源。"
      },
      {
        "title": "验收记录",
        "detail": "分开登记配置选择、软件接入、台架测量和整车实板结果。"
      }
    ]
  },
  "scenarios": [
    {
      "id": "manual-gimbal",
      "title": "云台九阶段循环",
      "summary": "GimbalApp::step() 默认每 1 ms（1 kHz）运行一次。板间控制数据按 2 ms 提交，CAN 提交和状态观察随控制循环进行。",
      "steps": [
        {
          "moduleId": "application",
          "title": "采集快照与本轮时间",
          "detail": "acquireSnapshots() 先读两套 IMU、板间、电机、命令和遥控快照，再用 beginCycle() 取得校验时刻。"
        },
        {
          "moduleId": "remote",
          "title": "更新操作授权",
          "detail": "updateOperatorAuthority() 结合启动动作评估和 RcControlAdapter 的状态更新门控，按当前会话、版本与模式检查命令快照。"
        },
        {
          "moduleId": "command",
          "title": "更新旋转请求",
          "detail": "updateSpin() 让 SpinController 区分手动与巡航来源，计算本轮旋转速度。"
        },
        {
          "moduleId": "imu",
          "title": "评估传感器",
          "detail": "evaluateSensors() 分别检查载体航向、外置头部 IMU、双轴编码器及对端大 Yaw 反馈。"
        },
        {
          "moduleId": "command",
          "title": "选择云台命令",
          "detail": "resolveGimbalCommand() 处理来源切换、巡航扫描入口与视觉参考，区分 Hold、Disabled 和有效控制目标。"
        },
        {
          "moduleId": "inertial",
          "title": "分配双 Yaw 并执行双轴",
          "detail": "stepDualYawAndGimbal() 完成分配，用 ManualHeadTarget 或视觉目标驱动头部控制，也可走编码器路径。执行后重新判断大 Yaw 授权。"
        },
        {
          "moduleId": "shooter",
          "title": "更新视觉反馈与发射状态",
          "detail": "stepVisionFeedbackAndFeeder() 提交头部测量，检查命令来源和会话，更新 ShooterExecutor。"
        },
        {
          "moduleId": "interboard",
          "title": "发布板间数据并提交 CAN",
          "detail": "publishInterboardAndCommit() 在发送时刻提交载体航向、大 Yaw 请求和底盘命令。已启动的 CAN1、CAN2 每轮各提交一次，再发布状态和在线位。"
        },
        {
          "moduleId": "telemetry",
          "title": "更新声光与遥测",
          "detail": "updateIndicatorsAndTelemetry() 调用 BoardIndicator 和 GimbalTelemetry。run() 随后调用 sleepUntilNext() 等待绝对节拍。"
        }
      ],
      "sources": [
        {
          "label": "主循环流程图",
          "path": "docs/applications/main-loop-flow.md"
        },
        {
          "label": "云台九阶段循环",
          "path": "applications/sentry_gimbal/src/gimbal_app.cpp"
        },
        {
          "label": "头部姿态、手动目标与小陀螺",
          "path": "applications/sentry_gimbal/src/head_imu_tracker.cpp"
        },
        {
          "label": "周期调度",
          "path": "include/core/periodic_loop.hpp"
        }
      ]
    },
    {
      "id": "interboard-chassis",
      "title": "底盘六阶段循环",
      "summary": "ChassisApp::step() 默认每 2 ms（500 Hz）运行一次。轮控与大 Yaw 分别检查命令和反馈，统一提交总线。",
      "steps": [
        {
          "moduleId": "interboard",
          "title": "采样并同步对端会话",
          "detail": "acquireSnapshots() 读取板间、裁判、车体 IMU 和大 Yaw 编码器，beginCycle() 取时间。syncPeerSession() 在有效对端 boot ID 改变时挂起两个执行器。"
        },
        {
          "moduleId": "chassis",
          "title": "转换坐标并执行四舵轮",
          "detail": "stepChassis() 核对在线状态、全局动作和接收方 boot ID。referenceV4ChassisToBody() 使用连续编码器角转换平移，随后推进运动适配和 ChassisExecutor。"
        },
        {
          "moduleId": "big-yaw",
          "title": "执行大 Yaw 请求",
          "detail": "stepBigYaw() 读取 0x0402，并用 0x0404 载体航向与车体陀螺推进世界航向跟随。跟随失败时将关节速度请求置零。"
        },
        {
          "moduleId": "motor-dji",
          "title": "提交已启动的 CAN",
          "detail": "commitBuses() 依次提交 CAN1 四舵向、CAN2 四轮驱和 CAN3 大 Yaw。"
        },
        {
          "moduleId": "interboard",
          "title": "回传执行状态",
          "detail": "publishPeerState() 更新底盘状态、BigYawFeedback 和九台本地电机的在线位。"
        },
        {
          "moduleId": "telemetry",
          "title": "记录板级与单轴状态",
          "detail": "updateIndicatorsAndTelemetry() 更新声光状态和 ChassisTelemetry。BigYawStopTracker 跨诊断窗口保留短暂停机信息。"
        }
      ],
      "sources": [
        {
          "label": "主循环流程图",
          "path": "docs/applications/main-loop-flow.md"
        },
        {
          "label": "底盘六阶段循环",
          "path": "applications/sentry_chassis/src/chassis_app.cpp"
        },
        {
          "label": "板间协议 v4",
          "path": "docs/protocols/interboard-v4.md"
        },
        {
          "label": "底盘遥测",
          "path": "applications/sentry_chassis/src/chassis_telemetry.cpp"
        }
      ]
    },
    {
      "id": "interboard-v4",
      "title": "v4 板间消息",
      "summary": "云台 USART10 与底盘 USART1 使用 1 Mbps（1000000 8N1）。协议定义 10 类消息，正式应用按业务需要发送。",
      "steps": [
        {
          "moduleId": "interboard",
          "title": "建立对端会话",
          "detail": "0x0001 Heartbeat 双向交换板身份和在线状态。InterBoardEndpoint::start() 启动通信线程，两个 App 通过快照与提交接口交换数据。"
        },
        {
          "moduleId": "chassis",
          "title": "区分控制、约束和反馈",
          "detail": "0x0101 ChassisControl 传底盘控制，0x0102 ChassisConstraint 表示可选约束，0x0103 ChassisFeedback 返回执行反馈。旧 0x0301 OperatorControl 不作为当前运行前提。"
        },
        {
          "moduleId": "referee",
          "title": "转发完整裁判帧",
          "detail": "底盘 USART10 115200 接收原帧。0x0201 RefereeData 分片传至云台，重组后可由 USART1 921600 转给导航端。"
        },
        {
          "moduleId": "big-yaw",
          "title": "区分请求与测量",
          "detail": "0x0402 BigYawRequest 传世界角速度请求。0x0403 BigYawFeedback 返回大 Yaw 状态和速度，0x0404 GimbalImuYaw 传云台载体航向与角速度。"
        },
        {
          "moduleId": "interboard",
          "title": "双向交换电机在线位",
          "detail": "0x0501 MotorStatus 传已知位和在线位掩码。底盘使用位 0–8，云台使用位 9–13。"
        }
      ],
      "sources": [
        {
          "label": "板间协议 v4",
          "path": "docs/protocols/interboard-v4.md"
        },
        {
          "label": "消息 ID 与帧结构",
          "path": "include/communication/interboard/interboard_protocol.hpp"
        },
        {
          "label": "云台九阶段循环",
          "path": "applications/sentry_gimbal/src/gimbal_app.cpp"
        },
        {
          "label": "底盘六阶段循环",
          "path": "applications/sentry_chassis/src/chassis_app.cpp"
        },
        {
          "label": "板间端点",
          "path": "lib/communication/interboard_endpoint.cpp"
        }
      ]
    },
    {
      "id": "vision-auto",
      "title": "视觉目标与反馈",
      "summary": "USB CDC ACM 承载 AB 帧。仲裁器选中视觉后，应用还要检查头部参考与关节反馈。",
      "steps": [
        {
          "moduleId": "vision",
          "title": "接收目标",
          "detail": "VisionReceiver 解码 29 字节目标帧，VisionSource 将测量交给 CommandManager。"
        },
        {
          "moduleId": "command",
          "title": "核对授权与来源",
          "detail": "应用根据接收器配置启用视觉来源。云台循环检查授权、决策版本、命令来源和视觉时间戳。"
        },
        {
          "moduleId": "inertial",
          "title": "匹配参考",
          "detail": "头部就绪、双轴反馈有效且视觉参考与头部参考相同，才进入视觉控制。参考不匹配时按权限保持或停用。"
        },
        {
          "moduleId": "vision",
          "title": "反馈头部测量",
          "detail": "反馈周期配置为 2 ms，43 字节上行使用头部姿态和角速度的采集时间。实际弹速、弹数仍待接入。"
        }
      ],
      "sources": [
        {
          "label": "云台九阶段循环",
          "path": "applications/sentry_gimbal/src/gimbal_app.cpp"
        },
        {
          "label": "AB 协议",
          "path": "include/communication/vision/ab_protocol.hpp"
        },
        {
          "label": "头部控制",
          "path": "lib/robotics/head_imu_vision_controller.cpp"
        }
      ]
    },
    {
      "id": "imu-feedback",
      "title": "头部、载体与车体参考",
      "summary": "两板共三处 IMU 测量。视觉反馈、载体航向和车体角速度分别保留各自参考。",
      "steps": [
        {
          "moduleId": "imu",
          "title": "外置头部 IMU",
          "detail": "云台 CAN3 接外置达妙 IMU。HeadImuTracker 校验姿态、角速度、参考及时间戳。"
        },
        {
          "moduleId": "inertial",
          "title": "手动惯性目标",
          "detail": "ManualHeadTarget 根据当前测量建立世界目标。参考变化、来源切换或进入扫描时，应用可重新建立目标。"
        },
        {
          "moduleId": "imu",
          "title": "云台载体航向",
          "detail": "云台板载 BMI088 产生平面航向与角速度。GimbalApp 用 0x0404 传递载体测量、参考代次和原始年龄。"
        },
        {
          "moduleId": "big-yaw",
          "title": "底盘车体角速度",
          "detail": "底盘 BMI088 提供车体陀螺测量。世界航向跟随器结合载体测量计算大 Yaw 关节速度。"
        }
      ],
      "sources": [
        {
          "label": "头部姿态、手动目标与小陀螺",
          "path": "applications/sentry_gimbal/src/head_imu_tracker.cpp"
        },
        {
          "label": "云台九阶段循环",
          "path": "applications/sentry_gimbal/src/gimbal_app.cpp"
        },
        {
          "label": "底盘六阶段循环",
          "path": "applications/sentry_chassis/src/chassis_app.cpp"
        },
        {
          "label": "世界航向跟随",
          "path": "lib/robotics/big_yaw_heading_follower.cpp"
        }
      ]
    },
    {
      "id": "stop-recovery",
      "title": "失联、停止与恢复",
      "summary": "遥控失联、对端重启和单轴反馈中断分别处理。诊断状态与运行授权分开记录。",
      "steps": [
        {
          "moduleId": "remote",
          "title": "检查当前操作模式",
          "detail": "手动档遥控失联时撤权。导航档可保留 navigation_hold，普通导航没有有效平移目标时可保持零速度。"
        },
        {
          "moduleId": "interboard",
          "title": "识别会话变化",
          "detail": "对端由在线转为离线或有效 boot ID 变化时，GimbalApp 撤销旧授权。ChassisApp 在有效对端 boot ID 改变时挂起轮控和大 Yaw。"
        },
        {
          "moduleId": "motor-control",
          "title": "区分目标与有效输出",
          "detail": "控制器持有最新目标，依据本轴反馈计算输出。单轴恢复不会延长过期输入的有效期。"
        },
        {
          "moduleId": "motor-dm",
          "title": "区分恢复与主动停止",
          "detail": "Motor 与 CanBus 推进设备恢复。主动停止取消原运行意图，设备重新上线后仍需有效目标和授权。"
        },
        {
          "moduleId": "telemetry",
          "title": "追溯停机原因",
          "detail": "BigYawStopTracker 记录请求撤销或反馈从 armed 退出时的原因、错误、驱动状态与周期信息。"
        }
      ],
      "sources": [
        {
          "label": "云台九阶段循环",
          "path": "applications/sentry_gimbal/src/gimbal_app.cpp"
        },
        {
          "label": "底盘六阶段循环",
          "path": "applications/sentry_chassis/src/chassis_app.cpp"
        },
        {
          "label": "遥控适配",
          "path": "include/robotics/command/rc_control_adapter.hpp"
        },
        {
          "label": "电机工作流",
          "path": "docs/guides/motor-workflow.md"
        },
        {
          "label": "电机状态",
          "path": "drivers/motor/motor.cpp"
        }
      ]
    },
    {
      "id": "shooter",
      "title": "发射执行与验收边界",
      "summary": "正式云台已装配摩擦轮、拨盘与 ShooterExecutor。真实热量、许可、拨盘参考及有载验证仍待完成。",
      "steps": [
        {
          "moduleId": "command",
          "title": "检查请求来源",
          "detail": "应用按当前授权、会话和来源筛选命令。视觉已选但暂不可执行时，视觉连续发射请求回到 Ready。"
        },
        {
          "moduleId": "shooter",
          "title": "区分配置与实测",
          "detail": "执行输入包含云台状态和 shooter_constraints 确认值。当前 require_heat 与 require_permission 均为 false，无法据此确认现场条件。"
        },
        {
          "moduleId": "motor-dji",
          "title": "共用物理总线",
          "detail": "两台 M3508 摩擦轮、M2006 拨盘与 GM6020 小 Yaw 共用云台 CAN1，由 GimbalApp 统一提交。"
        }
      ],
      "sources": [
        {
          "label": "云台九阶段循环",
          "path": "applications/sentry_gimbal/src/gimbal_app.cpp"
        },
        {
          "label": "执行器",
          "path": "lib/robotics/shooter_executor.cpp"
        },
        {
          "label": "发射配置",
          "path": "include/robotics/vehicle/shooter_profile.hpp"
        }
      ]
    },
    {
      "id": "calibration",
      "title": "选择车型标定",
      "summary": "两份 main() 都使用 activeCalibration()，车辆参数与 MC02 的外设连接分别维护。",
      "steps": [
        {
          "moduleId": "boards",
          "title": "选择构建车型",
          "detail": "lib/Kconfig 的 choice SKYWALKER_VEHICLE_PROFILE 默认选择 profiles/sentry.hpp，另有未确认接线的 profiles/template_vehicle.hpp。"
        },
        {
          "moduleId": "application",
          "title": "检查并传递标定",
          "detail": "active_vehicle.hpp 选择 VehicleCalibration 并静态检查 isValid()。main() 将常量引用传入静态 GimbalApp 或 ChassisApp。"
        },
        {
          "moduleId": "boards",
          "title": "按机构生成配置",
          "detail": "七个 *_profile.hpp 头文件覆盖 gimbal、manual、shooter、chassis、swerve、motion 和 big_yaw。应用持有运行对象。"
        },
        {
          "moduleId": "application",
          "title": "区分配置与验收",
          "detail": "默认 sentry 的 connections 已开启，power_model 关闭。编译期检查覆盖参数合法性，实车安装与电气状态要另行核实。"
        }
      ],
      "sources": [
        {
          "label": "车型标定指南",
          "path": "docs/guides/vehicle-calibration.md"
        },
        {
          "label": "编译期车型选择",
          "path": "include/robotics/vehicle/active_vehicle.hpp"
        },
        {
          "label": "车型选择",
          "path": "lib/Kconfig"
        },
        {
          "label": "标定结构",
          "path": "include/robotics/vehicle/vehicle_calibration.hpp"
        },
        {
          "label": "默认标定",
          "path": "include/robotics/vehicle/profiles/sentry.hpp"
        },
        {
          "label": "模板标定",
          "path": "include/robotics/vehicle/profiles/template_vehicle.hpp"
        }
      ]
    },
    {
      "id": "diagnostics",
      "title": "声光与串口诊断",
      "summary": "两板使用 UART7 921600 8N1。BoardIndicator 在本地提示状态，串口提供详细原因和遥测。",
      "steps": [
        {
          "moduleId": "telemetry",
          "title": "启动诊断与声光",
          "detail": "Diagnostics::start() 后启动 BoardIndicator。WS2812 连接 SPI6，StatusBuzzer 使用 TIM12_CH2/PB15 的 PWM 驱动无源蜂鸣器。"
        },
        {
          "moduleId": "telemetry",
          "title": "按板级原因更新提示",
          "detail": "每轮末尾调用 updateIndicatorsAndTelemetry()。板级原因、活动状态和执行错误共同决定灯光与提示音。"
        },
        {
          "moduleId": "telemetry",
          "title": "读取对应布局",
          "detail": "GimbalTelemetry 汇总 schema 113 的响应与窗口事件。ChassisTelemetry 使用 schema 109，含 BigYawStopTracker 的停机信息。两板均支持 SirinLink V2。"
        },
        {
          "moduleId": "telemetry",
          "title": "运行时选择输出",
          "detail": "默认 VOFA、20 ms。诊断 UART 支持 Log、VOFA、Off、SirinLink V2。文本命令可调整模式和周期，SirinLink 模式使用协议配置。"
        }
      ],
      "sources": [
        {
          "label": "声光与串口诊断",
          "path": "docs/guides/debugging.md"
        },
        {
          "label": "板载声光指示",
          "path": "include/robotics/vehicle/board_indicator.hpp"
        },
        {
          "label": "诊断默认值",
          "path": "include/robotics/vehicle/diagnostics_config.hpp"
        },
        {
          "label": "串口诊断实现",
          "path": "lib/robotics/vehicle_diagnostics.cpp"
        },
        {
          "label": "云台遥测",
          "path": "applications/sentry_gimbal/src/gimbal_telemetry.cpp"
        },
        {
          "label": "底盘遥测",
          "path": "applications/sentry_chassis/src/chassis_telemetry.cpp"
        }
      ]
    }
  ],
  "startup": [
    {
      "title": "选择车型和板级配置",
      "detail": "默认 sentry 标定确定两板控制周期和机构参数。installed 的 common 与分板 overlay/conf 确定外设和功能。"
    },
    {
      "title": "构造静态应用对象",
      "detail": "两个 main() 分别构造 GimbalApp 和 ChassisApp，将 DMA 缓冲单独放在 __nocache 区域。"
    },
    {
      "title": "启动诊断与接收服务",
      "detail": "init() 先启动 Diagnostics 和 BoardIndicator，然后按分板职责配置回调、消息来源、板间线程和 IMU。"
    },
    {
      "title": "初始化执行器",
      "detail": "按接线确认值挂接和启动电机总线，按总线状态初始化执行器，记录各项启动结果。"
    },
    {
      "title": "进入绝对周期循环",
      "detail": "每轮先读取快照，再取校验时刻。执行、提交、发布状态后调用 sleepUntilNext()，跳过错过的节拍。"
    },
    {
      "title": "对照实际测量",
      "detail": "用 tick.dt_us、反馈年龄、诊断原因与停机记录核实运行状态。功率、带载及实板验收另行记录。"
    }
  ],
  "sources": [
    {
      "label": "主循环流程图",
      "path": "docs/applications/main-loop-flow.md"
    },
    {
      "label": "云台九阶段循环",
      "path": "applications/sentry_gimbal/src/gimbal_app.cpp"
    },
    {
      "label": "底盘六阶段循环",
      "path": "applications/sentry_chassis/src/chassis_app.cpp"
    },
    {
      "label": "车型标定指南",
      "path": "docs/guides/vehicle-calibration.md"
    },
    {
      "label": "编译期车型选择",
      "path": "include/robotics/vehicle/active_vehicle.hpp"
    },
    {
      "label": "板间协议 v4",
      "path": "docs/protocols/interboard-v4.md"
    },
    {
      "label": "消息 ID 与帧结构",
      "path": "include/communication/interboard/interboard_protocol.hpp"
    },
    {
      "label": "声光与串口诊断",
      "path": "docs/guides/debugging.md"
    },
    {
      "label": "板载声光指示",
      "path": "include/robotics/vehicle/board_indicator.hpp"
    },
    {
      "label": "诊断接口",
      "path": "include/robotics/vehicle/diagnostics.hpp"
    },
    {
      "label": "MC02 板级资源",
      "path": "boards/damiao/dm_mc02/dm_mc02.dts"
    },
    {
      "label": "云台外设",
      "path": "config/vehicle/installed/gimbal.overlay"
    },
    {
      "label": "底盘外设",
      "path": "config/vehicle/installed/chassis.overlay"
    }
  ]
};
