import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class AutoExplorer(Node):
    def __init__(self):
        super().__init__('auto_explorer')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.path_pub = self.create_publisher(Path, '/robot_path', 10)

        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)

        self.pose = None
        self.front_min = 10.0
        self.left_min = 10.0
        self.right_min = 10.0
        self.start_time = None
        self.last_path_pose = None
        self.done = False

        self.path_msg = Path()
        self.path_msg.header.frame_id = 'odom'

        # Closed-loop patrol visiting all 4 rooms and returning to origin
        self.waypoints = [
            (1.4, 0.0),
            (1.4, 1.5),
            (4.2, 1.5),
            (3.4, 3.8),
            (1.1, 3.8),
            (1.1, 1.2),
            (-1.2, 1.2),
            (-1.2, 3.8),
            (-3.4, 3.8),
            (-3.6, 1.5),
            (-1.4, 1.1),
            (-1.4, -1.2),
            (-4.2, -1.5),
            (-3.4, -3.8),
            (-1.1, -3.8),
            (-1.1, -1.2),
            (1.2, -1.2),
            (1.2, -3.8),
            (3.4, -3.8),
            (4.2, -1.5),
            (1.4, -1.0),
            (0.0, 0.0),
        ]
        self.wp_idx = 0

        self.timer = self.create_timer(0.05, self.control_loop)
        self.get_logger().info('AutoExplorer initialized with %d waypoints.' % len(self.waypoints))

    def odom_cb(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = yaw_from_quaternion(q)
        self.pose = (p.x, p.y, yaw)

        # Append to trajectory path every 0.15m
        if self.last_path_pose is None or math.hypot(p.x - self.last_path_pose[0], p.y - self.last_path_pose[1]) > 0.15:
            ps = PoseStamped()
            ps.header = msg.header
            ps.header.frame_id = 'odom'
            ps.pose = msg.pose.pose
            self.path_msg.header.stamp = msg.header.stamp
            self.path_msg.poses.append(ps)
            self.path_pub.publish(self.path_msg)
            self.last_path_pose = (p.x, p.y)

    def scan_cb(self, msg: LaserScan):
        n = len(msg.ranges)
        if n == 0:
            return
        front = []
        left = []
        right = []
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < msg.range_min or r > msg.range_max:
                continue
            angle = msg.angle_min + i * msg.angle_increment
            if -0.45 <= angle <= 0.45:
                front.append(r)
            elif 0.45 < angle <= 1.25:
                left.append(r)
            elif -1.25 <= angle < -0.45:
                right.append(r)
        self.front_min = min(front) if front else 10.0
        self.left_min = min(left) if left else 10.0
        self.right_min = min(right) if right else 10.0

    def control_loop(self):
        if self.pose is None:
            return

        now = self.get_clock().now().nanoseconds * 1e-9
        if self.start_time is None:
            self.start_time = now
            return

        # Give SLAM 2.5 seconds to settle initial scan
        if now - self.start_time < 2.5:
            return

        cmd = Twist()
        if self.done:
            self.cmd_pub.publish(cmd)
            return

        x, y, yaw = self.pose
        tx, ty = self.waypoints[self.wp_idx]
        dist = math.hypot(tx - x, ty - y)

        if dist < 0.35:
            self.get_logger().info(f'[EXPLORER] Reached waypoint {self.wp_idx + 1}/{len(self.waypoints)}: ({tx:.1f}, {ty:.1f})')
            self.wp_idx += 1
            if self.wp_idx >= len(self.waypoints):
                self.done = True
                self.cmd_pub.publish(Twist())
                self.get_logger().info('[EXPLORER] Full SLAM arena tour complete!')
                return
            tx, ty = self.waypoints[self.wp_idx]
            dist = math.hypot(tx - x, ty - y)

        desired_yaw = math.atan2(ty - y, tx - x)
        err = normalize_angle(desired_yaw - yaw)

        # Reactive safety check
        if self.front_min < 0.42:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.8 if self.left_min >= self.right_min else -0.8
        elif abs(err) > 0.55:
            cmd.linear.x = 0.12
            cmd.angular.z = max(-1.1, min(1.1, 1.8 * err))
        else:
            cmd.linear.x = min(0.68, max(0.25, 0.75 * dist))
            cmd.angular.z = max(-1.0, min(1.0, 1.6 * err))

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = AutoExplorer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
