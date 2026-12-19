'use strict';
// main@08513dc · 2026-12-20. Both maps use the sentry VehicleCalibration.
window.SKYWALKER_VEHICLE_MAP = {
  "current": {
    "height": 920,
    "nodes": [
      {
        "id": "remote",
        "title": "DR16 / 键鼠",
        "detail": "UART5 · 100000 8E1",
        "moduleId": "remote",
        "x": 20,
        "y": 4,
        "w": 175,
        "h": 90,
        "status": "ready",
        "zone": "input"
      },
      {
        "id": "referee",
        "title": "裁判原始帧",
        "detail": "底盘 USART10 · 115200",
        "moduleId": "referee",
        "x": 210,
        "y": 4,
        "w": 190,
        "h": 90,
        "status": "ready",
        "zone": "input"
      },
      {
        "id": "imu",
        "title": "头部与载体 IMU",
        "detail": "CAN3 达妙头部 IMU · 板载 BMI088",
        "moduleId": "imu",
        "x": 420,
        "y": 4,
        "w": 200,
        "h": 90,
        "status": "ready",
        "zone": "input"
      },
      {
        "id": "host",
        "title": "视觉 AB · USB CDC",
        "detail": "姿态反馈 · 2 ms",
        "moduleId": "vision",
        "x": 640,
        "y": 4,
        "w": 200,
        "h": 90,
        "status": "ready",
        "zone": "host"
      },
      {
        "id": "navigation",
        "title": "导航 / 巡航",
        "detail": "USART1 · 921600 8N1",
        "moduleId": "command-sources",
        "x": 860,
        "y": 4,
        "w": 215,
        "h": 90,
        "status": "ready",
        "zone": "host"
      },
      {
        "id": "command",
        "title": "GimbalApp · 九阶段",
        "detail": "1 ms（1 kHz）· core::PeriodicLoop · RcControlAdapter 解锁与导航保持 · CommandManager",
        "moduleId": "application",
        "x": 55,
        "y": 175,
        "w": 275,
        "h": 88,
        "status": "ready",
        "zone": "gimbal"
      },
      {
        "id": "glink",
        "title": "云台 Endpoint v4",
        "detail": "USART10 · 1 Mbps 8N1 · 10 类消息 · 控制与航向每 2 ms 提交",
        "moduleId": "interboard",
        "x": 380,
        "y": 175,
        "w": 245,
        "h": 88,
        "status": "ready",
        "zone": "gimbal"
      },
      {
        "id": "clink",
        "title": "底盘 Endpoint v4",
        "detail": "USART1 · 1 Mbps 8N1 · 独立收发线程 · 会话与时效检查",
        "moduleId": "interboard",
        "x": 770,
        "y": 175,
        "w": 245,
        "h": 88,
        "status": "ready",
        "zone": "chassis"
      },
      {
        "id": "inertial",
        "title": "头部惯性控制",
        "detail": "HeadImuTracker · ManualHeadTarget · HeadImuVisionController",
        "moduleId": "inertial",
        "x": 55,
        "y": 320,
        "w": 275,
        "h": 88,
        "status": "ready",
        "zone": "gimbal"
      },
      {
        "id": "gimbal",
        "title": "GimbalExecutor",
        "detail": "小 Yaw 与 Pitch · 头部直控或编码器路径",
        "moduleId": "gimbal",
        "x": 55,
        "y": 465,
        "w": 275,
        "h": 88,
        "status": "ready",
        "zone": "gimbal"
      },
      {
        "id": "shooter",
        "title": "ShooterExecutor",
        "detail": "真实热量、许可与拨盘参考待核实 · 有载未验收",
        "moduleId": "shooter",
        "x": 380,
        "y": 465,
        "w": 245,
        "h": 88,
        "status": "partial",
        "zone": "gimbal"
      },
      {
        "id": "gmotor",
        "title": "云台电机总线",
        "detail": "CAN1 小 Yaw GM6020、摩擦轮、拨盘 · CAN2 Pitch J4310",
        "moduleId": "motor-dji",
        "x": 55,
        "y": 650,
        "w": 275,
        "h": 88,
        "status": "ready",
        "zone": "gimbal"
      },
      {
        "id": "centering",
        "title": "双 Yaw 分配器",
        "detail": "小 Yaw 关节运动与大 Yaw 世界角速度",
        "moduleId": "big-yaw",
        "x": 380,
        "y": 320,
        "w": 245,
        "h": 88,
        "status": "ready",
        "zone": "gimbal"
      },
      {
        "id": "chassis",
        "title": "ChassisApp · 六阶段",
        "detail": "2 ms（500 Hz）· core::PeriodicLoop · 车体 BMI088 · ChassisExecutor",
        "moduleId": "application",
        "x": 770,
        "y": 320,
        "w": 245,
        "h": 88,
        "status": "ready",
        "zone": "chassis"
      },
      {
        "id": "wheel",
        "title": "四舵向 + 四轮驱",
        "detail": "CAN1 舵向 · CAN2 轮驱 · 实测功率闭环待接入",
        "moduleId": "motor-dji",
        "x": 770,
        "y": 465,
        "w": 245,
        "h": 88,
        "status": "partial",
        "zone": "chassis"
      },
      {
        "id": "bigyaw",
        "title": "大 Yaw · CAN3 J4310",
        "detail": "世界航向跟随 · BigYawExecutor · 原生速度模式",
        "moduleId": "big-yaw",
        "x": 770,
        "y": 650,
        "w": 245,
        "h": 88,
        "status": "ready",
        "zone": "chassis"
      },
      {
        "id": "gtelemetry",
        "title": "GimbalTelemetry · schema 113",
        "detail": "UART7 921600 · SirinLink V2 · BoardIndicator 声光诊断",
        "moduleId": "telemetry",
        "x": 55,
        "y": 800,
        "w": 275,
        "h": 88,
        "status": "ready",
        "zone": "gimbal"
      },
      {
        "id": "gstatus",
        "title": "BoardIndicator",
        "detail": "WS2812 · SPI6 / StatusBuzzer · TIM12_CH2/PB15 无源 PWM",
        "moduleId": "telemetry",
        "x": 380,
        "y": 800,
        "w": 245,
        "h": 88,
        "status": "ready",
        "zone": "gimbal"
      },
      {
        "id": "ctelemetry",
        "title": "ChassisTelemetry · schema 109",
        "detail": "BigYawStopTracker · UART7 921600 · SirinLink V2 · BoardIndicator",
        "moduleId": "telemetry",
        "x": 770,
        "y": 800,
        "w": 245,
        "h": 88,
        "status": "ready",
        "zone": "chassis"
      },
      {
        "id": "spin",
        "title": "SpinController",
        "detail": "手动 / 巡航旋转请求 · SpinSpeedProfile",
        "moduleId": "command",
        "x": 380,
        "y": 650,
        "w": 245,
        "h": 88,
        "status": "ready",
        "zone": "gimbal"
      }
    ],
    "edges": [
      {
        "to": "command",
        "label": "原输入",
        "kind": "command",
        "from": "remote"
      },
      {
        "to": "command",
        "label": "0x0201 分片转发",
        "kind": "permission",
        "from": "referee",
        "points": [
          {
            "x": 305,
            "y": 94
          },
          {
            "x": 305,
            "y": 132
          },
          {
            "x": 280,
            "y": 132
          },
          {
            "x": 280,
            "y": 175
          }
        ],
        "labelPosition": {
          "x": 300,
          "y": 123
        }
      },
      {
        "to": "command",
        "label": "视觉 Aim",
        "kind": "command",
        "from": "host",
        "points": [
          {
            "x": 740,
            "y": 94
          },
          {
            "x": 740,
            "y": 112
          },
          {
            "x": 350,
            "y": 112
          },
          {
            "x": 350,
            "y": 197
          },
          {
            "x": 330,
            "y": 197
          }
        ],
        "labelPosition": {
          "x": 680,
          "y": 103
        }
      },
      {
        "to": "inertial",
        "label": "头部姿态 / 载体角速度",
        "kind": "feedback",
        "from": "imu",
        "points": [
          {
            "x": 520,
            "y": 94
          },
          {
            "x": 520,
            "y": 140
          },
          {
            "x": 350,
            "y": 140
          },
          {
            "x": 350,
            "y": 345
          },
          {
            "x": 330,
            "y": 345
          }
        ],
        "labelPosition": {
          "x": 420,
          "y": 131
        }
      },
      {
        "to": "inertial",
        "label": "云台命令",
        "kind": "command",
        "from": "command"
      },
      {
        "to": "gimbal",
        "label": "双轴输入",
        "kind": "command",
        "from": "inertial"
      },
      {
        "to": "gmotor",
        "label": "stage / 一次 commit",
        "kind": "command",
        "from": "gimbal"
      },
      {
        "to": "gmotor",
        "label": "共享 CAN1 stage",
        "kind": "command",
        "from": "shooter",
        "points": [
          {
            "x": 502,
            "y": 553
          },
          {
            "x": 502,
            "y": 600
          },
          {
            "x": 290,
            "y": 600
          },
          {
            "x": 290,
            "y": 650
          }
        ],
        "labelPosition": {
          "x": 440,
          "y": 591
        }
      },
      {
        "to": "shooter",
        "label": "发射请求",
        "kind": "command",
        "from": "command",
        "points": [
          {
            "x": 300,
            "y": 263
          },
          {
            "x": 300,
            "y": 290
          },
          {
            "x": 665,
            "y": 290
          },
          {
            "x": 665,
            "y": 510
          },
          {
            "x": 625,
            "y": 510
          }
        ],
        "labelPosition": {
          "x": 668,
          "y": 455
        }
      },
      {
        "to": "glink",
        "label": "0x0101",
        "kind": "command",
        "from": "command",
        "points": [
          {
            "x": 330,
            "y": 218
          },
          {
            "x": 380,
            "y": 218
          }
        ]
      },
      {
        "to": "clink",
        "label": "控制 / 载体航向",
        "kind": "command",
        "from": "glink",
        "points": [
          {
            "x": 625,
            "y": 207
          },
          {
            "x": 770,
            "y": 207
          }
        ]
      },
      {
        "to": "glink",
        "label": "反馈 / 在线位",
        "kind": "feedback",
        "from": "clink",
        "points": [
          {
            "x": 770,
            "y": 244
          },
          {
            "x": 625,
            "y": 244
          }
        ]
      },
      {
        "to": "chassis",
        "label": "输入快照",
        "kind": "command",
        "from": "clink"
      },
      {
        "to": "wheel",
        "label": "四轮目标 / stage",
        "kind": "command",
        "from": "chassis"
      },
      {
        "to": "centering",
        "label": "头部目标",
        "kind": "command",
        "from": "command",
        "points": [
          {
            "x": 300,
            "y": 263
          },
          {
            "x": 300,
            "y": 288
          },
          {
            "x": 450,
            "y": 288
          },
          {
            "x": 450,
            "y": 320
          }
        ],
        "labelPosition": {
          "x": 394,
          "y": 280
        }
      },
      {
        "to": "glink",
        "label": "0x0402 世界角速度",
        "kind": "command",
        "from": "centering",
        "points": [
          {
            "x": 502,
            "y": 320
          },
          {
            "x": 502,
            "y": 263
          }
        ],
        "labelPosition": {
          "x": 542,
          "y": 303
        }
      },
      {
        "to": "bigyaw",
        "label": "0x0402",
        "kind": "command",
        "from": "clink",
        "points": [
          {
            "x": 1015,
            "y": 235
          },
          {
            "x": 1058,
            "y": 235
          },
          {
            "x": 1058,
            "y": 694
          },
          {
            "x": 1015,
            "y": 694
          }
        ],
        "labelPosition": {
          "x": 1045,
          "y": 578
        }
      },
      {
        "to": "chassis",
        "label": "反馈",
        "kind": "feedback",
        "from": "wheel",
        "points": [
          {
            "x": 1015,
            "y": 507
          },
          {
            "x": 1038,
            "y": 507
          },
          {
            "x": 1038,
            "y": 365
          },
          {
            "x": 1015,
            "y": 365
          }
        ],
        "labelPosition": {
          "x": 1037,
          "y": 451
        }
      },
      {
        "to": "gimbal",
        "label": "反馈",
        "kind": "feedback",
        "from": "gmotor",
        "points": [
          {
            "x": 55,
            "y": 694
          },
          {
            "x": 25,
            "y": 694
          },
          {
            "x": 25,
            "y": 510
          },
          {
            "x": 55,
            "y": 510
          }
        ],
        "labelPosition": {
          "x": 25,
          "y": 565
        }
      },
      {
        "to": "clink",
        "label": "0x0403",
        "kind": "feedback",
        "from": "bigyaw",
        "points": [
          {
            "x": 1015,
            "y": 715
          },
          {
            "x": 1080,
            "y": 715
          },
          {
            "x": 1080,
            "y": 249
          },
          {
            "x": 1015,
            "y": 249
          }
        ],
        "labelPosition": {
          "x": 1066,
          "y": 435
        }
      },
      {
        "from": "navigation",
        "to": "command",
        "label": "Navigation / 巡航",
        "kind": "command",
        "points": [
          {
            "x": 967,
            "y": 94
          },
          {
            "x": 967,
            "y": 158
          },
          {
            "x": 365,
            "y": 158
          },
          {
            "x": 365,
            "y": 242
          },
          {
            "x": 330,
            "y": 242
          }
        ],
        "labelPosition": {
          "x": 689,
          "y": 151
        }
      },
      {
        "from": "centering",
        "to": "inertial",
        "label": "分配结果",
        "kind": "command",
        "points": [
          {
            "x": 380,
            "y": 380
          },
          {
            "x": 330,
            "y": 380
          }
        ],
        "labelPosition": {
          "x": 356,
          "y": 425
        }
      },
      {
        "from": "spin",
        "to": "glink",
        "label": "旋转速度",
        "kind": "command",
        "points": [
          {
            "x": 625,
            "y": 694
          },
          {
            "x": 704,
            "y": 694
          },
          {
            "x": 704,
            "y": 273
          },
          {
            "x": 602,
            "y": 273
          },
          {
            "x": 602,
            "y": 263
          }
        ],
        "labelPosition": {
          "x": 705,
          "y": 615
        }
      },
      {
        "from": "gmotor",
        "to": "gtelemetry",
        "label": "本板反馈",
        "kind": "feedback"
      },
      {
        "from": "bigyaw",
        "to": "ctelemetry",
        "label": "停止事件",
        "kind": "feedback"
      },
      {
        "from": "glink",
        "to": "clink",
        "label": "0x0501 双向",
        "kind": "feedback",
        "points": [
          {
            "x": 624,
            "y": 261
          },
          {
            "x": 645,
            "y": 261
          },
          {
            "x": 645,
            "y": 280
          },
          {
            "x": 747,
            "y": 280
          },
          {
            "x": 747,
            "y": 261
          },
          {
            "x": 770,
            "y": 261
          }
        ],
        "labelPosition": {
          "x": 697,
          "y": 296
        }
      },
      {
        "from": "gtelemetry",
        "to": "gstatus",
        "label": "板态",
        "kind": "feedback"
      },
      {
        "from": "ctelemetry",
        "to": "gstatus",
        "label": "板态",
        "kind": "feedback"
      }
    ]
  },
  "target": {
    "height": 920,
    "nodes": [
      {
        "id": "remote",
        "title": "DR16 / 键鼠",
        "detail": "UART5 · 100000 8E1",
        "moduleId": "remote",
        "x": 35,
        "y": 24,
        "w": 175,
        "h": 70,
        "status": "ready",
        "zone": "input"
      },
      {
        "id": "referee",
        "title": "裁判原始帧",
        "detail": "底盘 USART10 · 115200",
        "moduleId": "referee",
        "x": 230,
        "y": 24,
        "w": 175,
        "h": 70,
        "status": "ready",
        "zone": "input"
      },
      {
        "id": "imu",
        "title": "头部与载体 IMU",
        "detail": "CAN3 达妙头部 IMU · 板载 BMI088",
        "moduleId": "imu",
        "x": 470,
        "y": 24,
        "w": 185,
        "h": 70,
        "status": "ready",
        "zone": "input"
      },
      {
        "id": "host",
        "title": "视觉 AB · USB CDC",
        "detail": "待补实测弹速与弹数",
        "moduleId": "vision",
        "x": 765,
        "y": 24,
        "w": 250,
        "h": 70,
        "status": "partial",
        "zone": "host"
      },
      {
        "id": "command",
        "title": "GimbalApp · 九阶段",
        "detail": "1 ms（1 kHz）· core::PeriodicLoop · RcControlAdapter 解锁与导航保持 · CommandManager",
        "moduleId": "application",
        "x": 55,
        "y": 175,
        "w": 275,
        "h": 88,
        "status": "ready",
        "zone": "gimbal"
      },
      {
        "id": "glink",
        "title": "云台 Endpoint v4",
        "detail": "USART10 · 1 Mbps 8N1 · 10 类消息 · 控制与航向每 2 ms 提交",
        "moduleId": "interboard",
        "x": 380,
        "y": 175,
        "w": 245,
        "h": 88,
        "status": "ready",
        "zone": "gimbal"
      },
      {
        "id": "clink",
        "title": "底盘 Endpoint v4",
        "detail": "USART1 · 1 Mbps 8N1 · 独立收发线程 · 会话与时效检查",
        "moduleId": "interboard",
        "x": 770,
        "y": 175,
        "w": 245,
        "h": 88,
        "status": "ready",
        "zone": "chassis"
      },
      {
        "id": "inertial",
        "title": "头部惯性控制",
        "detail": "HeadImuTracker · ManualHeadTarget · HeadImuVisionController",
        "moduleId": "inertial",
        "x": 55,
        "y": 320,
        "w": 275,
        "h": 88,
        "status": "ready",
        "zone": "gimbal"
      },
      {
        "id": "gimbal",
        "title": "GimbalExecutor",
        "detail": "小 Yaw 与 Pitch · 头部直控或编码器路径",
        "moduleId": "gimbal",
        "x": 55,
        "y": 465,
        "w": 275,
        "h": 88,
        "status": "ready",
        "zone": "gimbal"
      },
      {
        "id": "shooter",
        "title": "ShooterExecutor",
        "detail": "接入真实热量、许可与拨盘参考",
        "moduleId": "shooter",
        "x": 380,
        "y": 465,
        "w": 245,
        "h": 88,
        "status": "partial",
        "zone": "gimbal"
      },
      {
        "id": "gmotor",
        "title": "云台电机总线",
        "detail": "CAN1 小 Yaw GM6020、摩擦轮、拨盘 · CAN2 Pitch J4310",
        "moduleId": "motor-dji",
        "x": 55,
        "y": 650,
        "w": 275,
        "h": 88,
        "status": "ready",
        "zone": "gimbal"
      },
      {
        "id": "centering",
        "title": "双 Yaw 分配器",
        "detail": "小 Yaw 关节运动与大 Yaw 世界角速度",
        "moduleId": "big-yaw",
        "x": 380,
        "y": 320,
        "w": 245,
        "h": 88,
        "status": "ready",
        "zone": "gimbal"
      },
      {
        "id": "chassis",
        "title": "ChassisApp · 六阶段",
        "detail": "2 ms（500 Hz）· core::PeriodicLoop · 车体 BMI088 · ChassisExecutor",
        "moduleId": "application",
        "x": 770,
        "y": 320,
        "w": 245,
        "h": 88,
        "status": "ready",
        "zone": "chassis"
      },
      {
        "id": "wheel",
        "title": "四舵向 + 四轮驱",
        "detail": "CAN1 舵向 · CAN2 轮驱 · 补齐功率闭环与里程计",
        "moduleId": "motor-dji",
        "x": 770,
        "y": 465,
        "w": 245,
        "h": 88,
        "status": "partial",
        "zone": "chassis"
      },
      {
        "id": "bigyaw",
        "title": "大 Yaw · CAN3 J4310",
        "detail": "世界航向跟随 · BigYawExecutor · 原生速度模式",
        "moduleId": "big-yaw",
        "x": 770,
        "y": 650,
        "w": 245,
        "h": 88,
        "status": "ready",
        "zone": "chassis"
      },
      {
        "id": "gtelemetry",
        "title": "GimbalTelemetry · schema 113",
        "detail": "UART7 921600 · SirinLink V2 · BoardIndicator 声光诊断",
        "moduleId": "telemetry",
        "x": 55,
        "y": 800,
        "w": 275,
        "h": 88,
        "status": "ready",
        "zone": "gimbal"
      },
      {
        "id": "gstatus",
        "title": "BoardIndicator",
        "detail": "WS2812 · SPI6 / StatusBuzzer · TIM12_CH2/PB15 无源 PWM",
        "moduleId": "telemetry",
        "x": 380,
        "y": 800,
        "w": 245,
        "h": 88,
        "status": "ready",
        "zone": "gimbal"
      },
      {
        "id": "ctelemetry",
        "title": "ChassisTelemetry · schema 109",
        "detail": "BigYawStopTracker · UART7 921600 · SirinLink V2 · BoardIndicator",
        "moduleId": "telemetry",
        "x": 770,
        "y": 800,
        "w": 245,
        "h": 88,
        "status": "ready",
        "zone": "chassis"
      },
      {
        "id": "ballistics",
        "title": "弹道测量来源",
        "detail": "实测弹速与弹数待接入",
        "moduleId": "vision",
        "x": 380,
        "y": 650,
        "w": 245,
        "h": 88,
        "status": "planned",
        "zone": "gimbal"
      }
    ],
    "edges": [
      {
        "to": "command",
        "label": "原输入",
        "kind": "command",
        "from": "remote"
      },
      {
        "to": "command",
        "label": "0x0201 分片转发",
        "kind": "permission",
        "from": "referee",
        "points": [
          {
            "x": 317,
            "y": 94
          },
          {
            "x": 317,
            "y": 132
          },
          {
            "x": 280,
            "y": 132
          },
          {
            "x": 280,
            "y": 175
          }
        ],
        "labelPosition": {
          "x": 300,
          "y": 123
        }
      },
      {
        "to": "command",
        "label": "可选 Aim",
        "kind": "command",
        "from": "host",
        "points": [
          {
            "x": 890,
            "y": 94
          },
          {
            "x": 890,
            "y": 112
          },
          {
            "x": 350,
            "y": 112
          },
          {
            "x": 350,
            "y": 197
          },
          {
            "x": 330,
            "y": 197
          }
        ],
        "labelPosition": {
          "x": 700,
          "y": 103
        }
      },
      {
        "to": "inertial",
        "label": "姿态 / 参考",
        "kind": "feedback",
        "from": "imu",
        "points": [
          {
            "x": 562,
            "y": 94
          },
          {
            "x": 562,
            "y": 140
          },
          {
            "x": 350,
            "y": 140
          },
          {
            "x": 350,
            "y": 345
          },
          {
            "x": 330,
            "y": 345
          }
        ],
        "labelPosition": {
          "x": 420,
          "y": 131
        }
      },
      {
        "to": "inertial",
        "label": "云台命令",
        "kind": "command",
        "from": "command"
      },
      {
        "to": "gimbal",
        "label": "双轴输入",
        "kind": "command",
        "from": "inertial"
      },
      {
        "to": "gmotor",
        "label": "stage / 一次 commit",
        "kind": "command",
        "from": "gimbal"
      },
      {
        "to": "gmotor",
        "label": "共享 DJI stage",
        "kind": "command",
        "from": "shooter",
        "points": [
          {
            "x": 502,
            "y": 553
          },
          {
            "x": 502,
            "y": 600
          },
          {
            "x": 290,
            "y": 600
          },
          {
            "x": 290,
            "y": 650
          }
        ],
        "labelPosition": {
          "x": 440,
          "y": 591
        }
      },
      {
        "to": "shooter",
        "label": "发射请求",
        "kind": "command",
        "from": "command",
        "points": [
          {
            "x": 300,
            "y": 263
          },
          {
            "x": 300,
            "y": 290
          },
          {
            "x": 665,
            "y": 290
          },
          {
            "x": 665,
            "y": 510
          },
          {
            "x": 625,
            "y": 510
          }
        ],
        "labelPosition": {
          "x": 668,
          "y": 455
        }
      },
      {
        "to": "glink",
        "label": "0x0101",
        "kind": "command",
        "from": "command",
        "points": [
          {
            "x": 330,
            "y": 218
          },
          {
            "x": 380,
            "y": 218
          }
        ]
      },
      {
        "to": "clink",
        "label": "控制 / 载体航向",
        "kind": "command",
        "from": "glink",
        "points": [
          {
            "x": 625,
            "y": 207
          },
          {
            "x": 770,
            "y": 207
          }
        ]
      },
      {
        "to": "glink",
        "label": "反馈 / 在线位",
        "kind": "feedback",
        "from": "clink",
        "points": [
          {
            "x": 770,
            "y": 244
          },
          {
            "x": 625,
            "y": 244
          }
        ]
      },
      {
        "to": "chassis",
        "label": "输入快照",
        "kind": "command",
        "from": "clink"
      },
      {
        "to": "wheel",
        "label": "四轮目标 / stage",
        "kind": "command",
        "from": "chassis"
      },
      {
        "to": "glink",
        "label": "0x0402 世界角速度",
        "kind": "command",
        "from": "centering",
        "points": [
          {
            "x": 502,
            "y": 320
          },
          {
            "x": 502,
            "y": 263
          }
        ],
        "labelPosition": {
          "x": 542,
          "y": 303
        }
      },
      {
        "to": "bigyaw",
        "label": "0x0402",
        "kind": "command",
        "from": "clink",
        "points": [
          {
            "x": 1015,
            "y": 235
          },
          {
            "x": 1058,
            "y": 235
          },
          {
            "x": 1058,
            "y": 694
          },
          {
            "x": 1015,
            "y": 694
          }
        ],
        "labelPosition": {
          "x": 1045,
          "y": 578
        }
      },
      {
        "to": "chassis",
        "label": "反馈",
        "kind": "feedback",
        "from": "wheel",
        "points": [
          {
            "x": 1015,
            "y": 507
          },
          {
            "x": 1038,
            "y": 507
          },
          {
            "x": 1038,
            "y": 365
          },
          {
            "x": 1015,
            "y": 365
          }
        ],
        "labelPosition": {
          "x": 1037,
          "y": 451
        }
      },
      {
        "to": "gimbal",
        "label": "反馈",
        "kind": "feedback",
        "from": "gmotor",
        "points": [
          {
            "x": 55,
            "y": 694
          },
          {
            "x": 25,
            "y": 694
          },
          {
            "x": 25,
            "y": 510
          },
          {
            "x": 55,
            "y": 510
          }
        ],
        "labelPosition": {
          "x": 25,
          "y": 565
        }
      },
      {
        "to": "clink",
        "label": "0x0403",
        "kind": "feedback",
        "from": "bigyaw",
        "points": [
          {
            "x": 1015,
            "y": 715
          },
          {
            "x": 1080,
            "y": 715
          },
          {
            "x": 1080,
            "y": 249
          },
          {
            "x": 1015,
            "y": 249
          }
        ],
        "labelPosition": {
          "x": 1066,
          "y": 435
        }
      },
      {
        "to": "centering",
        "label": "头部目标",
        "kind": "command",
        "from": "command",
        "points": [
          {
            "x": 300,
            "y": 263
          },
          {
            "x": 300,
            "y": 288
          },
          {
            "x": 450,
            "y": 288
          },
          {
            "x": 450,
            "y": 320
          }
        ],
        "labelPosition": {
          "x": 394,
          "y": 280
        }
      },
      {
        "from": "centering",
        "to": "inertial",
        "label": "分配结果",
        "kind": "command",
        "points": [
          {
            "x": 380,
            "y": 380
          },
          {
            "x": 330,
            "y": 380
          }
        ],
        "labelPosition": {
          "x": 356,
          "y": 425
        }
      },
      {
        "from": "ballistics",
        "to": "host",
        "label": "实测反馈",
        "kind": "planned",
        "points": [
          {
            "x": 625,
            "y": 694
          },
          {
            "x": 703,
            "y": 694
          },
          {
            "x": 703,
            "y": 125
          },
          {
            "x": 920,
            "y": 125
          },
          {
            "x": 920,
            "y": 94
          }
        ],
        "labelPosition": {
          "x": 703,
          "y": 620
        }
      },
      {
        "from": "gmotor",
        "to": "gtelemetry",
        "label": "本板反馈",
        "kind": "feedback"
      },
      {
        "from": "bigyaw",
        "to": "ctelemetry",
        "label": "停止事件",
        "kind": "feedback"
      },
      {
        "from": "glink",
        "to": "clink",
        "label": "0x0501 双向",
        "kind": "feedback",
        "points": [
          {
            "x": 624,
            "y": 261
          },
          {
            "x": 645,
            "y": 261
          },
          {
            "x": 645,
            "y": 280
          },
          {
            "x": 747,
            "y": 280
          },
          {
            "x": 747,
            "y": 261
          },
          {
            "x": 770,
            "y": 261
          }
        ],
        "labelPosition": {
          "x": 697,
          "y": 296
        }
      },
      {
        "from": "gtelemetry",
        "to": "gstatus",
        "label": "板态",
        "kind": "feedback"
      },
      {
        "from": "ctelemetry",
        "to": "gstatus",
        "label": "板态",
        "kind": "feedback"
      }
    ]
  }
};
