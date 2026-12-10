#!/usr/bin/env python3
"""Standalone ROS2 test harness for the existing navigation path controller.
Uses odometry for feedback; does not publish velocity commands.
"""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, DurabilityPolicy, ReliabilityPolicy,
                       qos_profile_sensor_data)
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Bool, String

# Coordinates relative to the initial robot heading: x forward, y left.
ROUTES = {
    'straight': [(1, 0), (2, 0)],
    'left': [(1, 0), (1, 1)],
    'right': [(1, 0), (1, -1)],
    'square': [(1, 0), (1, 1), (0, 1), (0, 0)],
    'zigzag': [(1, 0), (2, 1), (3, 0)],
}
TIMEOUTS = {'straight': 40., 'left': 45., 'right': 45., 'square': 85., 'zigzag': 75.}
CURVES = ('arc', 'circle', 's_curve', 'figure8')


def curve_point(name, t):
    """Normalized curve, starting at (0,0) and heading along +x."""
    if name in ('arc', 'circle'):
        a = (math.pi if name == 'arc' else 2*math.pi)*t
        return math.sin(a), 1-math.cos(a)
    if name == 's_curve':
        return 4*t, 0.65*math.sin(2*math.pi*t)*math.sin(math.pi*t)
    if name == 'figure8':
        # Two tangent circles, left then right; continuous heading at crossover.
        a = 4*math.pi*t
        if t <= 0.5:
            return math.sin(a), 1-math.cos(a)
        a -= 2*math.pi
        return math.sin(a), -(1-math.cos(a))
    raise ValueError(f'Unknown curve: {name}')


def local_route(name, side, spacing=0.20):
    """Return local coordinates in meters, excluding the initial pose."""
    if name in ROUTES:
        return [(side*u, side*v) for u,v in ROUTES[name]]
    if name not in CURVES:
        raise ValueError(f'Unknown route: {name}')
    # Dense sampling, then approximately equal arc-length waypoint spacing.
    samples = [(side*u, side*v) for u,v in
               (curve_point(name, i/2000) for i in range(2001))]
    lengths = [0.0]
    for (x0,y0),(x1,y1) in zip(samples, samples[1:]):
        lengths.append(lengths[-1] + math.hypot(x1-x0,y1-y0))
    # Include the endpoint, and keep an exact midpoint for the figure-eight.
    count = max(1, math.ceil(lengths[-1]/spacing))
    if name == 'figure8' and count % 2:
        count += 1
    result = []
    j = 1
    for k in range(1, count+1):
        target = lengths[-1]*k/count
        while j < len(lengths)-1 and lengths[j] < target:
            j += 1
        fraction = (target-lengths[j-1])/(lengths[j]-lengths[j-1])
        x0,y0 = samples[j-1]
        x1,y1 = samples[j]
        result.append((x0+fraction*(x1-x0), y0+fraction*(y1-y0)))
    result[-1] = samples[-1]
    return result


def route_length(points):
    return sum(math.hypot(x1-x0,y1-y0) for (x0,y0),(x1,y1) in
               zip([(0.0,0.0)]+points, points))


def world_route(name, side, x, y, yaw, spacing=0.20):
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x+c*u-s*v, y+s*u+c*v) for u,v in local_route(name,side,spacing)]


class PathTest(Node):
    def __init__(self):
        super().__init__('navigation_path_test')
        self.frame = self.declare_parameter('global_frame', 'odom').value
        self.route = self.declare_parameter('route', 'left').value
        self.side = self.declare_parameter('side', 0.5).value
        self.timeout = self.declare_parameter('timeout_sec', 0.0).value
        self.spacing = self.declare_parameter('waypoint_spacing', 0.20).value
        if self.route not in (*ROUTES, *CURVES, 'wander') or not math.isfinite(self.side) or not 0.25 <= self.side <= 1.0:
            raise ValueError('Use a supported route and side between 0.25 and 1.0 m')
        if self.route in CURVES and self.side < 0.5:
            raise ValueError('Use side >= 0.5 m for curves to avoid tight turns')
        if not math.isfinite(self.spacing) or not 0.18 <= self.spacing <= 0.30:
            raise ValueError('waypoint_spacing must be between 0.18 and 0.30 m')
        if not math.isfinite(self.timeout) or self.timeout < 0:
            raise ValueError('Invalid timeout_sec')
        if self.timeout == 0:
            self.timeout = (15.0 if self.route == 'wander' else
                            TIMEOUTS[self.route]*max(1.0, self.side/0.5)
                            if self.route in ROUTES else
                            max(60., 25.+30.*route_length(local_route(self.route,self.side,self.spacing))))
        self.pose_pub = self.create_publisher(PoseStamped, 'estimated_pose', 1)
        self.state_pub = self.create_publisher(String, 'mission_state', QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.path_pub = self.create_publisher(Path, 'planned_path', 1)
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Bool, 'path_complete', self.on_complete, 1)
        self.create_subscription(Bool, 'path_blocked', self.on_blocked, 1)
        self.phase = 'waiting'
        self.ready_since = None
        self.started = None
        self.last_odom = None
        self.last_odom_stamp = 0
        self.last_path = None
        self.xy_yaw = None
        self.goals = []
        self.saw_incomplete = False
        self.blocked = False
        self.timer = self.create_timer(0.1, self.tick)
        self.get_logger().info(f'Route={self.route}, side={self.side:.2f} m, timeout={self.timeout:.0f} s; waiting for controller and odometry')

    def on_odom(self, msg):
        if self.phase == 'done':
            return
        if msg.header.frame_id != self.frame:
            self.finish(f'Odometry frame mismatch: {msg.header.frame_id!r}')
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        n = math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)
        stamp = msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
        if not all(math.isfinite(v) for v in (p.x, p.y, n)) or n < 1e-6 or stamp <= self.last_odom_stamp:
            return
        self.last_odom_stamp = stamp
        a,b,c,d = q.x/n,q.y/n,q.z/n,q.w/n
        yaw = math.atan2(2*(d*c+a*b),1-2*(b*b+c*c))
        self.xy_yaw = (p.x,p.y,yaw)
        self.last_odom = time.monotonic()
        pose = PoseStamped()
        pose.header = msg.header
        pose.pose = msg.pose.pose
        self.pose_pub.publish(pose)

    def on_complete(self, msg):
        if self.phase != 'active' or self.last_path is None:
            return
        if not msg.data:
            self.saw_incomplete = True
        elif self.saw_incomplete and self.xy_yaw is not None:
            x,y,_ = self.xy_yaw
            gx,gy = self.goals[-1]
            # Guard against an unrelated or old completion notification.
            if math.hypot(x-gx,y-gy) <= 0.12:
                self.finish('Path complete!')

    def on_blocked(self, msg):
        if self.phase == 'active' and msg.data != self.blocked:
            self.get_logger().info('Path blocked; controller should stop' if msg.data else 'Path clear')
        self.blocked = msg.data

    def finish(self, reason):
        if self.phase != 'done':
            self.get_logger().info(reason + '; publishing IDLE')
        self.phase = 'done'
        self.state_pub.publish(String(data='IDLE'))

    def publish_path(self):
        path = Path()
        path.header.frame_id = self.frame
        path.header.stamp = self.get_clock().now().to_msg()
        for x,y in self.goals:
            goal = PoseStamped()
            goal.header = path.header
            goal.pose.position.x = x
            goal.pose.position.y = y
            goal.pose.orientation.w = 1.0
            path.poses.append(goal)
        self.path_pub.publish(path)

    def tick(self):
        now = time.monotonic()
        fresh = self.last_odom is not None and now-self.last_odom <= 0.5
        connected = (self.path_pub.get_subscription_count() > 0 and
                     self.state_pub.get_subscription_count() > 0 and
                     self.pose_pub.get_subscription_count() > 0)
        if self.phase == 'done':
            self.state_pub.publish(String(data='IDLE'))
            return
        if self.phase == 'waiting':
            # Establish IDLE before starting, to clear any previous route.
            self.state_pub.publish(String(data='IDLE'))
            if not fresh or not connected:
                self.ready_since = None
                return
            if self.ready_since is None:
                self.ready_since = now
                return
            if now-self.ready_since < 1.0:
                return
            self.goals = ([] if self.route == 'wander' else
                          world_route(self.route, self.side, *self.xy_yaw, spacing=self.spacing))
            self.started = now
            self.phase = 'active'
            self.get_logger().info('Reactive wandering; no path published' if self.route == 'wander' else
                                   'Waypoints: ' + ', '.join(f'({x:.3f}, {y:.3f})' for x,y in self.goals))
        if not fresh or not connected:
            self.finish('Odometry or controller connection lost')
            return
        if now-self.started >= self.timeout:
            self.finish('Test timed out')
            return
        self.state_pub.publish(String(data='EXPLORATION' if self.route == 'wander' else 'RETURN_HOME'))
        if self.route == 'wander':
            return
        # Send the identical route again at 2 Hz, with a fresh planner stamp.
        # The working controller explicitly preserves progress on identical paths.
        if now-self.started >= 1.0 and (self.last_path is None or now-self.last_path >= 0.5):
            first = self.last_path is None
            self.publish_path()
            self.last_path = now
            if first:
                self.get_logger().info(f'Published {len(self.goals)} waypoints')


def main():
    rclpy.init()
    node = None
    try:
        node = PathTest()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.finish('Test stopped')
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
