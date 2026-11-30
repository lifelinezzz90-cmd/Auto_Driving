"""基于人工势场法 (APF) 的参数化反应式激光避障节点.

所有话题名、速度限幅、势场影响半径与角度阈值均通过 YAML 配置文件注入，
实现“雷达输入 -> 斥力场计算 -> 死锁判别 -> 速度输出”完整闭环。
"""

import math

from geometry_msgs.msg import Twist
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class APFAvoidance(Node):
    """基于人工势场法实现反应式避障与死锁脱困."""

    def __init__(self):
        """初始化参数、话题订阅者与速度发布者."""
        super().__init__('apf_avoidance')

        # 话题与坐标系参数（集中由 config/apf_params.yaml 配置）
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('scan_topic', '/rpl_scan')

        # 运动学与避障势场参数
        self.declare_parameter('forward_speed', 0.18)
        self.declare_parameter('max_turn_speed', 1.0)
        self.declare_parameter('deadlock_turn_speed', 0.6)
        self.declare_parameter('repulsion_max_dist', 0.80)
        self.declare_parameter('repulsion_min_dist', 0.15)
        self.declare_parameter('deadlock_dist', 0.35)
        self.declare_parameter('deadlock_angle', math.pi / 6.0)
        self.declare_parameter('sector_angle', math.pi / 2.0)
        self.declare_parameter('angular_gain', 0.35)

        cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        scan_topic = self.get_parameter('scan_topic').value
        self.v_forward = float(self.get_parameter('forward_speed').value)
        self.w_max = float(self.get_parameter('max_turn_speed').value)
        self.w_deadlock = float(self.get_parameter('deadlock_turn_speed').value)
        self.r_max = float(self.get_parameter('repulsion_max_dist').value)
        self.r_min = float(self.get_parameter('repulsion_min_dist').value)
        self.d_deadlock = float(self.get_parameter('deadlock_dist').value)
        self.deadlock_angle = float(self.get_parameter('deadlock_angle').value)
        self.sector_angle = float(self.get_parameter('sector_angle').value)
        self.angular_gain = float(self.get_parameter('angular_gain').value)

        self.cmd_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        self.scan_sub = self.create_subscription(
            LaserScan,
            scan_topic,
            self.scan_callback,
            10,
        )

        self.get_logger().info(
            f'APF 避障节点已启动 | scan={scan_topic}, cmd_vel={cmd_vel_topic}, '
            f'v={self.v_forward:.2f}m/s, r_max={self.r_max:.2f}m, '
            f'deadlock={self.d_deadlock:.2f}m'
        )

    def scan_callback(self, msg: LaserScan):
        """处理激光雷达扫描数据并计算合成速度指令."""
        twist = Twist()

        angle = msg.angle_min
        min_front_dist = float('inf')
        left_repulsion = 0.0
        right_repulsion = 0.0
        lateral_force = 0.0
        repulsion_count = 0

        for r in msg.ranges:
            if math.isnan(r) or math.isinf(r):
                angle += msg.angle_increment
                continue

            if r < self.r_min or r > msg.range_max:
                angle += msg.angle_increment
                continue

            # 1. 检测正前方扇区最近障碍物，用于触发死锁脱困保护
            if -self.deadlock_angle <= angle <= self.deadlock_angle:
                if r < min_front_dist:
                    min_front_dist = r

            # 2. 对前方半球且落入势场影响半径内的点累积距离平方反比斥力
            if -self.sector_angle <= angle <= self.sector_angle and r <= self.r_max:
                f_rep = (1.0 / r - 1.0 / self.r_max) * (1.0 / (r * r))
                # 横向斥力分量：障碍在左侧(angle>0)时产生向右(负)转向力
                lateral_force += -f_rep * math.sin(angle)
                repulsion_count += 1

                if angle > 0.0:
                    left_repulsion += f_rep
                else:
                    right_repulsion += f_rep

            angle += msg.angle_increment

        # 3. 决策控制：死锁脱困优先于常规势场巡航
        if min_front_dist < self.d_deadlock:
            twist.linear.x = 0.0
            # 选择斥力较小的一侧旋转，加快脱离局部极小值
            twist.angular.z = (
                -self.w_deadlock if left_repulsion > right_repulsion
                else self.w_deadlock
            )
            self.get_logger().debug(
                f'触发死锁脱困: front={min_front_dist:.2f}m, w={twist.angular.z:.2f}'
            )
        else:
            twist.linear.x = self.v_forward
            if repulsion_count > 0:
                f_lat_avg = lateral_force / repulsion_count
                angular_z = self.angular_gain * f_lat_avg
                twist.angular.z = float(
                    max(min(angular_z, self.w_max), -self.w_max)
                )
            else:
                twist.angular.z = 0.0

        self.cmd_pub.publish(twist)

    def stop_car(self):
        """退出时发布全零速度，确保机器人安全驻停."""
        self.cmd_pub.publish(Twist())


def main(args=None):
    """启动 APF 避障节点."""
    rclpy.init(args=args)
    node = None
    try:
        node = APFAvoidance()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node:
            node.stop_car()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
