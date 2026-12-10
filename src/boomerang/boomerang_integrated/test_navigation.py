#!/usr/bin/env python3
"""Temporary ROS2 controller test: wheel odometry, heartbeat, one relative goal."""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import String


class NavigationTest(Node):
    def __init__(self):
        super().__init__('navigation_test')
        self.frame = self.declare_parameter('global_frame', 'odom').value
        self.pose_pub = self.create_publisher(PoseStamped, 'estimated_pose', 1)
        self.state_pub = self.create_publisher(String, 'mission_state', QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.path_pub = self.create_publisher(Path, 'planned_path', 1)
        self.odom_sub = self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.start = None
        self.last_odom = None
        self.goal = None
        self.sent = False
        self.finished = False
        self.timer = self.create_timer(0.1, self.tick)
        self.get_logger().info(f'Waiting for odometry in {self.frame!r}; one 0.5 m goal, 25 s test limit')

    def on_odom(self, msg):
        if msg.header.frame_id != self.frame:
            if not self.finished:
                self.get_logger().error(f'Odometry frame {msg.header.frame_id!r} does not match {self.frame!r}; stopping test')
            self.finished = True
            return
        if self.finished:
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        if not all(math.isfinite(v) for v in (p.x, p.y, q.x, q.y, q.z, q.w)):
            return
        if q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w < 1e-12:
            return
        pose = PoseStamped()
        pose.header = msg.header
        pose.pose = msg.pose.pose
        self.pose_pub.publish(pose)
        self.last_odom = time.monotonic()
        if self.start is None:
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            self.goal = (p.x+0.5*math.cos(yaw), p.y+0.5*math.sin(yaw))
            self.start = time.monotonic()
            self.get_logger().info(f'Start ({p.x:.3f}, {p.y:.3f}); goal ({self.goal[0]:.3f}, {self.goal[1]:.3f})')

    def tick(self):
        now = time.monotonic()
        if self.start is not None and (now-self.start > 25 or now-self.last_odom > 0.5):
            if not self.finished:
                self.get_logger().info('Test ended or odometry lost; publishing IDLE')
            self.finished = True
        active = self.start is not None and not self.finished
        self.state_pub.publish(String(data='RETURN_HOME' if active else 'IDLE'))
        if active and not self.sent and now-self.start >= 1.0:
            # Wait for DDS matching before publishing the one-shot path.
            if self.path_pub.get_subscription_count() == 0 or self.state_pub.get_subscription_count() == 0:
                return
            path = Path()
            path.header.frame_id = self.frame
            path.header.stamp = self.get_clock().now().to_msg()
            goal = PoseStamped()
            goal.header = path.header
            goal.pose.position.x, goal.pose.position.y = self.goal
            goal.pose.orientation.w = 1.0
            path.poses = [goal]
            self.path_pub.publish(path)
            self.sent = True
            self.get_logger().info('Published test path')


def main():
    rclpy.init()
    node = NavigationTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.state_pub.publish(String(data='IDLE'))
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
