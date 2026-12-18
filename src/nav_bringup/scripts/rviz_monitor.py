#!/usr/bin/env python3
"""RViz 实时监控节点。

订阅:
  /Odometry            机器人位姿与速度
  /target_pos          go_go_go 输出的底盘速度指令 (Int16MultiArray, 车体系 mm/s)
  /manual_stop_latched 人工停止锁存状态 (Bool)
发布:
  /monitor_markers     MarkerArray:
                         - 蓝色/青色箭头: 实际 odom 速度向量
                         - 绿色箭头:      当前 MPC 指令速度向量
                         - 文字状态:       MANUAL STOP / RUNNING / IDLE + 速度数值
"""
import math

import rclpy
from rclpy.node import Node
import tf2_ros
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Int16MultiArray
from visualization_msgs.msg import Marker, MarkerArray


def yaw_from_quaternion(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class RvizMonitor(Node):
    def __init__(self):
        super().__init__('rviz_monitor')

        self.odom_pos = (0.0, 0.0)
        self.odom_yaw = 0.0
        self.odom_vel = (0.0, 0.0)          # odom 世界系速度 (m/s)
        self.cmd_body_vel = (0.0, 0.0)      # 车体系指令速度 (m/s)
        self.stop_latched = False
        self.has_odom = False

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_subscription(Odometry, '/Odometry', self.odom_callback, 10)
        self.create_subscription(Int16MultiArray, '/target_pos', self.cmd_callback, 10)
        self.create_subscription(Bool, '/manual_stop_latched', self.stop_callback, 10)

        self.marker_pub = self.create_publisher(MarkerArray, '/monitor_markers', 10)
        self.timer = self.create_timer(0.1, self.tick)

        self.get_logger().info('rviz_monitor started: publishing /monitor_markers')

    def odom_callback(self, msg: Odometry):
        self.odom_pos = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.odom_yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.odom_vel = (msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        self.has_odom = True

    def cmd_callback(self, msg: Int16MultiArray):
        if len(msg.data) >= 2:
            self.cmd_body_vel = (msg.data[0] / 1000.0, msg.data[1] / 1000.0)

    def stop_callback(self, msg: Bool):
        self.stop_latched = bool(msg.data)

    def robot_pose_in_map(self):
        """优先使用 TF map->base_link 获取 map 系位姿，失败则退回 odom 位姿"""
        try:
            tf: TransformStamped = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time())
            x = tf.transform.translation.x
            y = tf.transform.translation.y
            yaw = yaw_from_quaternion(tf.transform.rotation)
            return x, y, yaw
        except Exception:
            return self.odom_pos[0], self.odom_pos[1], self.odom_yaw

    @staticmethod
    def make_arrow(marker_id, x, y, vx, vy, color, z=0.25):
        marker = Marker()
        marker.header.frame_id = 'map'
        marker.ns = 'monitor'
        marker.id = marker_id
        marker.type = Marker.ARROW
        marker.action = Marker.ADD
        marker.pose.position.x = x
        marker.pose.position.y = y
        marker.pose.position.z = z

        speed = math.hypot(vx, vy)
        if speed > 1e-3:
            yaw = math.atan2(vy, vx)
            marker.pose.orientation.z = math.sin(yaw / 2.0)
            marker.pose.orientation.w = math.cos(yaw / 2.0)
        else:
            marker.pose.orientation.w = 1.0

        # ARROW: scale.x 为箭头长度，按“速度 × 1 秒”显示
        marker.scale.x = max(0.02, speed * 1.0)
        marker.scale.y = 0.05
        marker.scale.z = 0.08

        marker.color.r = color[0]
        marker.color.g = color[1]
        marker.color.b = color[2]
        marker.color.a = 0.95
        return marker

    def tick(self):
        if not self.has_odom:
            return

        x, y, yaw = self.robot_pose_in_map()

        # 将 odom 系速度旋转到 map 系（两个 frame 的 yaw 差）
        dyaw = yaw - self.odom_yaw
        c_d, s_d = math.cos(dyaw), math.sin(dyaw)
        odom_vx_map = c_d * self.odom_vel[0] - s_d * self.odom_vel[1]
        odom_vy_map = s_d * self.odom_vel[0] + c_d * self.odom_vel[1]

        # 车体系指令速度 -> map 系（与 go_go_go 的坐标变换互逆）
        c, s = math.cos(yaw), math.sin(yaw)
        cmd_vx_map = c * self.cmd_body_vel[0] + s * self.cmd_body_vel[1]
        cmd_vy_map = s * self.cmd_body_vel[0] - c * self.cmd_body_vel[1]

        odom_speed = math.hypot(odom_vx_map, odom_vy_map)
        cmd_speed = math.hypot(*self.cmd_body_vel)

        array = MarkerArray()

        # id 0: 实际速度（青蓝色）
        array.markers.append(self.make_arrow(
            0, x, y, odom_vx_map, odom_vy_map, (0.0, 0.6, 1.0), z=0.20))
        # id 1: 指令速度（绿色）
        array.markers.append(self.make_arrow(
            1, x, y, cmd_vx_map, cmd_vy_map, (0.1, 1.0, 0.1), z=0.30))

        # id 2: 状态文字
        text = Marker()
        text.header.frame_id = 'map'
        text.ns = 'monitor'
        text.id = 2
        text.type = Marker.TEXT_VIEW_FACING
        text.action = Marker.ADD
        text.pose.position.x = x
        text.pose.position.y = y
        text.pose.position.z = 0.8
        text.scale.z = 0.22

        if self.stop_latched:
            state_str = 'MANUAL STOP'
            text.color.r, text.color.g, text.color.b = 1.0, 0.1, 0.1
        elif odom_speed < 0.03 and cmd_speed < 0.03:
            state_str = 'IDLE'
            text.color.r, text.color.g, text.color.b = 0.9, 0.9, 0.2
        else:
            state_str = 'RUNNING'
            text.color.r, text.color.g, text.color.b = 0.2, 1.0, 0.2
        text.color.a = 1.0
        text.text = f'{state_str}\nodom={odom_speed:.2f} m/s\ncmd={cmd_speed:.2f} m/s'
        array.markers.append(text)

        now = self.get_clock().now().to_msg()
        for m in array.markers:
            m.header.stamp = now
        self.marker_pub.publish(array)


def main(args=None):
    rclpy.init(args=args)
    node = RvizMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
