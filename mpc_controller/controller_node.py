import rclpy
from rclpy.node import Node
import math

from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist


class ControllerNode(Node):

    def __init__(self):
        super().__init__('controller_node')

        self.sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # 8字轨迹参数 (利萨如曲线)
        self.A = 1.0      # X轴振幅 (米)
        self.B = 0.5      # Y轴振幅 (米)
        # 关键修改：降低omega，使轨迹峰值速度 < max_linear_speed
        # v_max = omega * sqrt(A^2 + 4*B^2) ≈ omega * 1.414
        # 原0.5 -> v_max≈0.71m/s (超过0.5限制)；现0.3 -> v_max≈0.42m/s (安全)
        self.omega = 0.3  

        # 控制约束
        self.max_linear_speed = 0.5
        self.max_angular_speed = 1.0

        # 前瞻时间：在最近点基础上往前看多少秒，产生"牵引"效果
        self.lookahead_time = 0.4

        # 控制平滑 (一阶低通滤波)
        self.v_prev = 0.0
        self.w_prev = 0.0
        self.alpha = 0.4   # 越大越响应，越小越平滑

        # 时间同步：记录启动时刻
        self.start_time = self.get_clock().now()
        self.t = 0.0       # 当前轨迹进度（由最近点搜索决定，而非盲目递增）

        self.get_logger().info("Improved Controller started. Target: Figure-8 trajectory.")

    def get_target_state(self, t, compute_derivatives=True):
        """生成8字轨迹的目标位姿，以及前馈速度/角速度"""
        wt = self.omega * t
        x_ref = self.A * math.sin(wt)
        y_ref = self.B * math.sin(2 * wt)

        dx_ref = self.A * self.omega * math.cos(wt)
        dy_ref = 2 * self.B * self.omega * math.cos(2 * wt)
        theta_ref = math.atan2(dy_ref, dx_ref)

        if not compute_derivatives:
            return x_ref, y_ref, theta_ref

        # 参考线速度 (前馈)
        v_ref = math.hypot(dx_ref, dy_ref)

        # 参考角速度 (前馈) = 曲率 * 线速度
        # curvature = (x' * y'' - y' * x'') / (x'^2 + y'^2)^(3/2)
        ddx_ref = -self.A * self.omega**2 * math.sin(wt)
        ddy_ref = -4 * self.B * self.omega**2 * math.sin(2 * wt)
        
        denom = (dx_ref**2 + dy_ref**2)
        if denom > 1e-6:
            curvature = (dx_ref * ddy_ref - dy_ref * ddx_ref) / (denom * math.sqrt(denom))
            w_ref = v_ref * curvature
        else:
            w_ref = 0.0

        return x_ref, y_ref, theta_ref, v_ref, w_ref

    def find_nearest_time(self, x, y, t_guess, search_radius=1.0, step=0.03):
        """
        在轨迹上搜索离 (x,y) 最近的点对应的时刻。
        这是防止"越追越远"的关键：即使机器人滞后，参考点也会等它。
        """
        t_min = max(0.0, t_guess - search_radius)
        t_max = t_guess + search_radius
        best_t = t_guess
        best_dist = float('inf')

        t = t_min
        while t <= t_max:
            xr, yr, _ = self.get_target_state(t, compute_derivatives=False)
            d = (xr - x)**2 + (yr - y)**2
            if d < best_dist:
                best_dist = d
                best_t = t
            t += step
        return best_t

    def mpc_solve(self, x, y, theta, x_ref, y_ref, theta_ref, v_ref, w_ref):
        """
        改进的轨迹跟踪控制律 (前馈 + 反馈)
        """
        # 1. 计算误差并转换到车体坐标系
        error_x = x_ref - x
        error_y = y_ref - y

        cos_theta = math.cos(theta)
        sin_theta = math.sin(theta)
        e_lon =  error_x * cos_theta + error_y * sin_theta   # 纵向误差
        e_lat = -error_x * sin_theta + error_y * cos_theta   # 横向误差

        # 航向误差 (归一化到 -pi ~ pi)
        error_theta = math.atan2(math.sin(theta_ref - theta), math.cos(theta_ref - theta))

        # 2. 前馈 + 反馈
        # 纵向：前馈速度 + P项消除距离误差
        Kp_lon = 1.2
        v_cmd = v_ref + Kp_lon * e_lon

        # 横向：Stanley-like 控制
        # 用 atan2(e_lat, v) 代替直接 e_lat，避免大误差时角速度饱和
        Kp_lat = 2.0
        Kp_theta = 1.2
        
        v_soft = max(abs(v_cmd), 0.15)  # 防止除零，保证最小前向速度
        w_cmd = w_ref + Kp_lat * math.atan2(e_lat, v_soft) + Kp_theta * error_theta

        # 3. 控制量约束
        v_cmd = max(-self.max_linear_speed, min(self.max_linear_speed, v_cmd))
        w_cmd = max(-self.max_angular_speed, min(self.max_angular_speed, w_cmd))

        return v_cmd, w_cmd

    def odom_callback(self, msg):
        # 当前位姿
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        # 标准四元数转偏航角 (Yaw)
        theta = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                           1.0 - 2.0 * (q.y * q.y + q.z * q.z))

        # 获取真实经过的 wall-clock 时间
        now = self.get_clock().now()
        wall_t = (now - self.start_time).nanoseconds * 1e-9

        # 关键改进1：在轨迹上搜索离当前位置最近的点，而不是盲目用 wall_t
        # 这样即使机器人启动慢或暂时滞后，参考点也不会"跑丢"
        self.t = self.find_nearest_time(x, y, wall_t, search_radius=1.0)

        # 关键改进2：在最近点基础上向前看一段，产生" carrot "牵引效果
        t_target = self.t + self.lookahead_time
        x_ref, y_ref, theta_ref, v_ref, w_ref = self.get_target_state(t_target)

        # 计算控制量
        v_raw, w_raw = self.mpc_solve(x, y, theta, x_ref, y_ref, theta_ref, v_ref, w_ref)

        # 关键改进3：控制量低通滤波，防止高频抖动
        self.v_prev = self.alpha * v_raw + (1.0 - self.alpha) * self.v_prev
        self.w_prev = self.alpha * w_raw + (1.0 - self.alpha) * self.w_prev
        v_cmd, w_cmd = self.v_prev, self.w_prev

        # 日志
        err = math.hypot(x_ref - x, y_ref - y)
        self.get_logger().info(
            f"Pos=({x:.2f},{y:.2f}), Ref=({x_ref:.2f},{y_ref:.2f}), "
            f"err={err:.2f}, v={v_cmd:.2f}, w={w_cmd:.2f}"
        )

        # 发布
        cmd = Twist()
        cmd.linear.x = v_cmd
        cmd.angular.z = w_cmd
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = ControllerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()