# Booster K1 RoboCup KidSize Soccer

基于 Booster K1 人形机器人的 RoboCup KidSize 足球比赛开发项目。

## 项目架构

```
booster/
├── src/
│   ├── booster_msgs/            # 自定义 ROS2 消息接口
│   │   ├── msg/                 # 消息定义 (BallDetection, GameState, ...)
│   │   └── srv/                 # 服务定义 (SetRole, GetStatus)
│   ├── booster_vision/          # 视觉感知系统
│   │   ├── ball_detector.py     # YOLO 足球检测
│   │   ├── field_detector.py    # 场地线和球门检测
│   │   ├── robot_detector.py    # 其他机器人检测
│   │   └── vision_fusion.py     # 多传感器融合
│   ├── booster_brain/           # 自主决策系统
│   │   ├── brain_node.py        # 主决策节点
│   │   ├── behavior_tree.py     # 行为树引擎 + 足球行为节点
│   │   └── strategy_manager.py  # 团队策略管理
│   ├── booster_game_controller/ # 比赛裁判接口
│   │   └── game_controller.py   # RoboCup GameController UDP 解析
│   └── booster_comm/            # 多机协同通信
│       └── team_bridge.py       # 机器人间状态同步与指令
├── config/
│   └── robot_params.yaml        # 主配置文件
├── launch/
│   ├── soccer_bringup.launch.py # 完整系统启动
│   └── vision_only.launch.py    # 视觉系统测试
├── scripts/
│   ├── setup.sh                 # 环境安装脚本
│   └── build.sh                 # 编译构建脚本
└── docs/                        # 文档
```

## 系统架构

```
┌─────────────┐    ┌──────────────┐    ┌─────────────┐
│   Vision    │───▶│    Brain     │───▶│   Motion    │
│  (YOLO-v8)  │    │ (BehaviorTree)│    │  (K1 SDK)   │
│             │    │              │    │             │
│ 球检测       │    │ 行为树决策    │    │ 行走/踢球    │
│ 球门检测     │    │ 角色策略      │    │ 起身/扑救    │
│ 场地线检测   │    │ 状态机       │    │             │
│ 机器人检测   │    │              │    │             │
└──────┬──────┘    └──────┬───────┘    └──────┬──────┘
       │                  │                   │
       │         ┌────────┴────────┐          │
       │         │ GameController  │          │
       │         │ (裁判信号解析)   │          │
       │         └─────────────────┘          │
       │                                      │
       │         ┌─────────────────┐          │
       └─────────│   Team Bridge   │──────────┘
                 │ (多机通信)       │
                 └─────────────────┘
```

## 快速开始

### 1. 系统要求

- **硬件**: Booster K1 Edu (Jetson Orin NX 8GB)
- **OS**: Ubuntu 22.04 (Jetson Linux)
- **ROS2**: Humble Hawksbill
- **Python**: 3.10+

### 2. 环境安装

```bash
chmod +x scripts/setup.sh
./scripts/setup.sh
```

### 3. 准备模型文件

将训练好的 YOLO 模型放到 `models/` 目录：

```bash
mkdir -p models
# 放置以下文件：
#   models/ball_v8n.pt    (或 .engine TensorRT 模型)
#   models/goal_v8n.pt
#   models/robot_v8n.pt
```

推荐将 PyTorch 模型转为 TensorRT 以获得最佳性能：
```bash
# 在 Jetson 上转换
yolo export model=ball_v8n.pt format=engine device=0
```

### 4. 编译

```bash
chmod +x scripts/build.sh
./scripts/build.sh
```

### 5. 运行

```bash
source install/setup.bash

# 完整系统
ros2 launch launch/soccer_bringup.launch.py

# 仅视觉系统（测试用）
ros2 launch launch/vision_only.launch.py
```

### 6. 配置

编辑 `config/robot_params.yaml` 修改参数：
- `robot.id` — 机器人编号
- `robot.team_color` — 队伍颜色 (blue/red)
- `strategy.default_role` — 默认角色

## ROS2 Topic 说明

| Topic | 类型 | 方向 | 说明 |
|-------|------|------|------|
| `/vision/balls` | BallDetectionArray | Vision→Brain | 检测到的球 |
| `/vision/field` | FieldDetection | Vision→Brain | 场地线和球门 |
| `/vision/robots` | RobotDetection | Vision→Brain | 检测到的机器人 |
| `/game/state` | GameState | GC→Brain | 比赛状态 |
| `/brain/motion_command` | Float32MultiArray | Brain→Motion | 运动指令 |
| `/brain/robot_state` | RobotState | Brain→Team | 自身状态 |
| `/team/teammates` | RobotState | Team↔Team | 队友状态 |
| `/team/command` | TeamCommand | Team↔Team | 协同指令 |
| `/team/heartbeat` | String | Team↔Team | 心跳保活 |

## 角色行为树

### Striker (前锋)
```
Selector
├── GetUp (摔倒起身)
├── Attack (进攻)
│   ├── ball_visible?
│   ├── is_playing?
│   ├── approach_ball (接近球)
│   └── kick (射门)
├── Search (搜索球)
│   └── scan_for_ball (旋转扫描)
└── Return (回到位置)
```

### Defender (后卫)
```
Selector
├── GetUp
├── ClearBall (解围)
│   ├── ball_near?
│   ├── approach_ball
│   └── kick_away
├── Defend (防守站位)
└── Return
```

### Goalkeeper (守门员)
```
Selector
├── GetUp
├── SaveGoal (扑救)
│   └── ball_in_area?
└── Defend (守门站位)
```

## 开发计划

参见 [开发计划文档](./CLAUDE.md) 或项目 plan 文件。

## 参考资源

- [BoosterRobotics/robocup_demo](https://github.com/BoosterRobotics/robocup_demo) — 官方 Demo
- [Hamburg Bit-Bots](https://github.com/bit-bots) — 开源人形机器人足球 stack
- [ROS Sports](https://github.com/ros-sports) — 模块化 ROS2 足球库
- [RoboCup Humanoid League Rules](https://humanoid.robocup.org/)
- [Booster K1 文档](https://www.booster.tech/)

## License

MIT
