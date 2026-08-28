# ROS2 TurtleBot3 Trajectory Tracking Controller

基于 **ROS2 + Gazebo** 的 TurtleBot3 移动机器人轨迹跟踪控制项目。

本项目面向差速移动机器人，设计并实现了一个基于**前馈 + 反馈控制**的轨迹跟踪控制器，通过 ROS2 订阅 `/odom` 获取机器人实时位姿，并向 `/cmd_vel` 发布线速度与角速度控制指令，在 Gazebo 仿真环境中实现 Figure-8（8 字）利萨如（Lissajous）轨迹跟踪。

> **Note:** 当前版本采用前馈 + 反馈轨迹跟踪控制律，并引入最近轨迹点搜索、Look-ahead 前瞻、控制量约束和低通滤波机制。

---

## 1. Project Overview

项目主要实现以下闭环控制流程：

```text
        Figure-8 Reference Trajectory
                    │
                    ▼
        Reference State Generation
                    │
          ┌─────────┴─────────┐
          │                   │
     Feedforward          Feedback
     v_ref, w_ref       Position / Heading Error
          │                   │
          └─────────┬─────────┘
                    ▼
              v_cmd, w_cmd
                    │
                    ▼
                 /cmd_vel
                    │
                    ▼
          TurtleBot3 in Gazebo
                    │
                    ▼
                  /odom
                    │
                    └──────────► Controller
```

控制器通过机器人当前位姿与参考轨迹之间的误差计算控制输入，并通过 ROS2 形成实时闭环。

---

## 2. Features

- **Figure-8 轨迹生成**
  - 基于 Lissajous 曲线生成平滑的 8 字参考轨迹。
  - 支持设置轨迹振幅和角频率。

- **前馈 + 反馈轨迹跟踪**
  - 根据参考轨迹计算前馈线速度。
  - 根据轨迹曲率计算前馈角速度。
  - 使用纵向位置误差、横向位置误差和航向误差进行反馈校正。

- **最近轨迹点搜索**
  - 根据机器人当前位置搜索轨迹上的最近点。
  - 避免单纯依赖时间推进导致参考轨迹与机器人运动进度失配。

- **Look-ahead 前瞻控制**
  - 在最近轨迹点基础上向前选取目标点。
  - 提高机器人对未来轨迹的跟踪能力。

- **控制输入约束**
  - 限制最大线速度和角速度。
  - 避免产生超过机器人运动能力的控制指令。

- **控制输入平滑**
  - 对线速度和角速度采用一阶低通滤波。
  - 减少控制指令高频变化。

- **定量轨迹评价**
  - 记录机器人实际轨迹。
  - 计算 RMSE、MAE 等轨迹跟踪指标。
  - 对线速度和角速度进行统计分析。

---

## 3. System Environment

### Software

- Ubuntu 22.04
- ROS2 Humble
- Gazebo 11
- Python 3
- TurtleBot3 Burger

### ROS2 Packages

主要使用：

- `turtlebot3_gazebo`
- `turtlebot3_description`
- `gazebo_ros`
- `nav_msgs`
- `geometry_msgs`
- `rclpy`

---

## 4. Project Structure

```text
turtlebot3-trajectory-tracking/
│
├── mpc_controller/
│   ├── __init__.py
│   └── controller_node.py
│
├── resource/
│   └── mpc_controller
│
├── results/
│   └── trajectory_analysis.png
│
├── test/
│   ├── test_copyright.py
│   ├── test_flake8.py
│   └── test_pep257.py
│
├── package.xml
├── setup.py
├── setup.cfg
├── .gitignore
└── README.md
```

---

## 5. Installation

### 5.1 Create ROS2 Workspace

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
```

### 5.2 Clone Repository

```bash
git clone https://github.com/2421444784qq-afk/turtlebot3-trajectory-tracking.git
```

### 5.3 Build

```bash
cd ~/ros2_ws

source /opt/ros/humble/setup.bash

colcon build --packages-select mpc_controller
```

编译完成后：

```bash
source install/setup.bash
```

---

## 6. Launch Gazebo Simulation

设置 TurtleBot3 模型：

```bash
export TURTLEBOT3_MODEL=burger
```

加载 Gazebo 环境：

```bash
source /usr/share/gazebo/setup.sh
```

启动 TurtleBot3 仿真：

```bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

如果希望使用无障碍物环境：

```bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py world:=empty_world.world
```

启动后可以检查 ROS2 话题：

```bash
ros2 topic list
```

控制器需要使用：

```text
/odom
/cmd_vel
```

---

## 7. Run the Controller

打开新的终端：

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

export TURTLEBOT3_MODEL=burger

ros2 run mpc_controller controller_node
```

控制器订阅：

```text
/odom
```

并发布：

```text
/cmd_vel
```

---

## 8. ROS2 Node Interface

### Subscribed Topics

| Topic | Message Type | Description |
|---|---|---|
| `/odom` | `nav_msgs/msg/Odometry` | Robot position, orientation and velocity information |

### Published Topics

| Topic | Message Type | Description |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Robot linear and angular velocity commands |

控制输入包括：

```text
v → linear velocity (m/s)
w → angular velocity (rad/s)
```

---

## 9. Figure-8 Reference Trajectory

参考轨迹采用 Lissajous 曲线：

```text
x(t) = A sin(ωt)

y(t) = B sin(2ωt)
```

其中：

- `A` — X 轴振幅
- `B` — Y 轴振幅
- `ω` — 轨迹角频率

参考轨迹速度：

```text
dx/dt = Aω cos(ωt)

dy/dt = 2Bω cos(2ωt)
```

参考线速度：

```text
v_ref = sqrt(dx² + dy²)
```

根据轨迹曲率计算前馈角速度：

```text
w_ref = v_ref κ
```

其中 `κ` 为轨迹曲率。

---

## 10. Tracking Controller

控制器首先将世界坐标系中的位置误差转换到机器人车体坐标系。

纵向误差：

```text
e_lon = (x_ref - x) cos(θ)
      + (y_ref - y) sin(θ)
```

横向误差：

```text
e_lat = -(x_ref - x) sin(θ)
      + (y_ref - y) cos(θ)
```

航向误差被归一化到：

```text
[-π, π]
```

### Linear Velocity

线速度由参考前馈速度和纵向反馈组成：

```text
v_cmd = v_ref + Kp_lon e_lon
```

### Angular Velocity

角速度由曲率前馈、横向误差反馈和航向误差反馈组成：

```text
w_cmd =
    w_ref
    + Kp_lat atan2(e_lat, v_soft)
    + Kp_theta e_theta
```

因此控制器同时考虑：

- 纵向位置误差
- 横向位置误差
- 航向误差
- 参考轨迹速度
- 参考轨迹曲率

---

## 11. Look-ahead Tracking

为了降低轨迹跟踪滞后，控制器不会直接使用最近轨迹点作为目标点。

控制流程为：

```text
Current Robot Position
        │
        ▼
Search Nearest Point
        │
        ▼
Look-ahead Time
        │
        ▼
Future Reference Point
        │
        ▼
Control Input
```

当前实现采用：

```text
lookahead_time = 0.4 s
```

即在最近轨迹点的基础上向前预测一定时间，形成前瞻目标点。

---

## 12. Control Constraints

控制器对速度指令进行约束：

```text
|v| ≤ 0.5 m/s

|w| ≤ 1.0 rad/s
```

同时采用一阶低通滤波平滑控制输入：

```text
u_filtered =
    α u_raw
    + (1 - α) u_previous
```

其中：

```text
α = 0.4
```

通过输入约束和低通滤波减少过大的控制指令以及高频抖动。

---

## 13. Experimental Results

控制器在 Gazebo 仿真环境中进行了 Figure-8 轨迹跟踪实验。

### Trajectory Tracking Performance

![Trajectory Tracking Result](results/trajectory_analysis.png)

### Performance Metrics

| Metric | Result |
|---|---:|
| **RMSE** | **0.0270 m** |
| **MAE** | **0.0098 m** |
| Mean linear velocity | **0.298 m/s** |
| Linear velocity std | **0.077 m/s** |
| Mean angular velocity | **-0.006 rad/s** |
| Angular velocity std | **0.557 rad/s** |

实验结果表明，TurtleBot3 能够在 Gazebo 仿真环境中成功完成 Figure-8 参考轨迹跟踪。

---

## 14. Data Collection and Evaluation

机器人实际轨迹通过 ROS2 `/odom` 话题获取：

```bash
ros2 topic echo /odom
```

里程计数据包含：

```text
position:
    x
    y

orientation:
    quaternion

velocity:
    linear
    angular
```

通过实际轨迹与参考轨迹之间的位置误差计算跟踪性能指标。

### RMSE

```text
RMSE = sqrt(1/N Σ e_i²)
```

### MAE

```text
MAE = 1/N Σ |e_i|
```

同时对以下数据进行记录和分析：

- Reference trajectory
- Actual trajectory
- Position tracking error
- Linear velocity
- Angular velocity

---

## 15. Parameter Tuning

### Tracking Lag

如果机器人跟踪存在明显滞后：

- 降低 `omega`
- 增大 `Kp_lon`
- 适当增大 `lookahead_time`

### Overshoot / Oscillation

如果机器人出现明显超调或振荡：

- 降低 `Kp_lon`
- 降低 `Kp_lat`
- 降低 `Kp_theta`
- 增强低通滤波

### Angular Velocity Saturation

如果角速度频繁达到限制：

```text
max_angular_speed = 1.0 rad/s
```

可以考虑：

- 降低 `omega`
- 降低 `Kp_lat`
- 降低 `Kp_theta`
- 增大 `lookahead_time`

---

## 16. Troubleshooting

### Robot does not move

检查 Gazebo 是否发布 `/odom`：

```bash
ros2 topic info /odom
```

正常情况下应看到：

```text
Publisher count: 1
```

检查控制器是否发布 `/cmd_vel`：

```bash
ros2 topic echo /cmd_vel
```

---

### `/odom` has no messages

检查 ROS2 话题：

```bash
ros2 topic list
```

然后：

```bash
ros2 topic info /odom
```

如果没有 publisher，请检查 Gazebo 和 TurtleBot3 是否正常启动。

---

### Controller cannot be found

重新加载 ROS2 工作空间：

```bash
source ~/ros2_ws/install/setup.bash
```

然后检查：

```bash
ros2 pkg executables mpc_controller
```

正常情况下应该看到：

```text
mpc_controller controller_node
```

---

## 17. Future Improvements

后续可以进一步扩展：

- 将当前控制律替换为真正的优化求解型 MPC。
- 引入差速移动机器人的运动学预测模型。
- 增加控制输入变化率约束。
- 与 PID、Pure Pursuit、Stanley 等轨迹跟踪方法进行对比。
- 加入里程计噪声和外部扰动。
- 测试不同轨迹速度下的跟踪性能。
- 对不同控制器进行 RMSE、MAE 和最大误差对比。

---

## 18. License

This project is intended for learning, research and technical demonstration purposes.
