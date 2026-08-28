# ROS2 MPC 轨迹跟踪控制器

基于 ROS2 的简化 MPC 控制器，用于控制差速移动机器人跟踪 8 字（Figure-8）利萨如（Lissajous）轨迹。

## 功能特性

- **8 字轨迹生成**：基于利萨如曲线生成平滑的参考轨迹
- **简化 MPC 控制**：纯 Python 实现，无需 cvxpy 等复杂依赖
- **实时轨迹跟踪**：订阅 `/odom` 里程计，发布 `/cmd_vel` 速度指令
- **控制量约束**：线速度和角速度限制，保护机器人执行器

## 依赖环境

- ROS2 (Humble / Foxy / Jazzy 等)
- Python 3
- `numpy` (可选，当前版本未使用)

## 安装

1. 克隆到工作空间：

```bash
cd ~/ros2_ws/src
git clone &lt;your-repo-url&gt; mpc_controller
2.编译
cd ~/ros2_ws
colcon build --packages-select mpc_controller
source install/setup.bash
3.启动控制器
ros2 run mpc_controller controller_node
# 启动 Gazebo / RViz 中的机器人
ros2 launch <your_robot_package> robot.launch.py

# 启动控制器
ros2 run mpc_controller controller_node
# mpc_controller 节点

## 节点概述

`mpc_controller` 是一个基于模型预测控制（MPC）的ROS 2控制器节点，用于机器人的运动控制。

## 节点接口

### 订阅话题 (Subscribed Topics)

| 话题名称 | 消息类型 | 说明 |
|---------|---------|------|
| `/odom` | `nav_msgs/Odometry` | 订阅机器人的里程计信息，获取当前位置和姿态 |

### 发布话题 (Published Topics)

| 话题名称 | 消息类型 | 说明 |
|---------|---------|------|
| `/cmd_vel` | `geometry_msgs/Twist` | 发布速度控制指令，包含线速度和角速度 |

### 服务 (Services)

| 服务名称 | 服务类型 | 说明 |
|---------|---------|------|
| (可选) `/mpc_controller/set_params` | `rcl_interfaces/srv/SetParameters` | 动态调整MPC控制器参数 |

### 参数 (Parameters)

| 参数名称 | 类型 | 默认值 | 说明 |
|---------|------|--------|------|
| `control_frequency` | `double` | 20.0 | 控制循环频率 (Hz) |
| `max_linear_vel` | `double` | 0.5 | 最大线速度 (m/s) |
| `max_angular_vel` | `double` | 1.0 | 最大角速度 (rad/s) |
| `prediction_horizon` | `int` | 10 | 预测时域步数 |

## 使用示例

### 启动节点

```bash
# 直接运行
ros2 run mpc_controller mpc_controller_node

# 使用 launch 文件
ros2 launch mpc_controller mpc_controller.launch.py

参数配置
| 参数                  | 默认值 | 说明                 |
| ------------------- | --- | ------------------ |
| `A`                 | 1.0 | X 轴振幅 (m)          |
| `B`                 | 0.5 | Y 轴振幅 (m)          |
| `omega`             | 0.5 | 角频率 (rad/s)，控制轨迹速度 |
| `N`                 | 10  | 预测时域 (预留参数)        |
| `Q`                 | 1.0 | 位置误差权重             |
| `R`                 | 0.1 | 控制量权重              |
| `max_linear_speed`  | 0.5 | 最大线速度 (m/s)        |
| `max_angular_speed` | 1.0 | 最大角速度 (rad/s)      |

控制器生成 利萨如曲线 形式的 8 字轨迹：
x(t) = A * sin(ω * t)
y(t) = B * sin(2ω * t)

##调参指南
跟踪滞后
降低 omega 使轨迹理论速度低于机器人最大速度
增大纵向比例增益 Kp_lon
超调/震荡
降低 Kp_lon 和 Kp_lat
增大控制量权重 R
角速度饱和
检查 max_angular_speed 是否设置合理
降低 Kp_theta 或 Kp_lat
##常见问题 (FAQ)
Q: 机器人一直原地打转，无法跟踪轨迹？
A: 通常是角速度饱和导致。检查 omega 是否过大，或降低 Kp_lat。
Q: 轨迹参考点跑得比机器人快？
A: 时间步进 self.t += 0.1 假设回调周期为 100ms。如果 /odom 发布频率更高，需要改为基于 ROS 时间戳计算。
Q: 可以换成其他轨迹吗？
A: 可以。修改 get_target_state() 函数，替换为圆形、螺旋线或自定义路径即可
