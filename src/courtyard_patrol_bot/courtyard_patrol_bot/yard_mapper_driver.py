import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


def yaw_from_q(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def norm_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class YardMapperDriver(Node):
    """Autonomous closed-loop driver for Step 1: Courtyard SLAM Mapping."""
    def __init__(self):
        super().__init__('yard_mapper_driver')
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)

        self.pose = None
        self.front_min = 10.0
        self.left_min = 10.0
        self.right_min = 10.0
        self.start_t = None
        self.done = False

        # Spawn is at (0.0, -3.4); odom frame is centered at spawn -> world offset (0.0, -3.4)
        # Waypoints in world coordinates, converted to odom-relative below
        self.spawn_x = 0.0
        self.spawn_y = -3.4
        world_wps = [
            (2.8, -3.4),
            (2.8, -1.2),
            (2.8, 2.2),
            (2.2, 3.6),
            (0.0, 3.4),
            (-2.4, 3.5),
            (-2.8, 1.5),
            (-2.8, -1.5),
            (-2.6, -3.4),
            (0.0, -3.4),
        ]
        self.wps = world_wps
        self.idx = 0
        self.create_timer(0.05, self.step)
        self.get_logger().info('YardMapperDriver ready (%d waypoints).' % len(self.wps))

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y, yaw_from_q(msg.pose.pose.orientation))

    def scan_cb(self, msg):
        front, left, right = [], [], []
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < msg.range_min or r > msg.range_max:
                continue
            ang = msg.angle_min + i * msg.angle_increment
            if -0.45 <= ang <= 0.45:
                front.append(r)
            elif 0.45 < ang <= 1.2:
                left.append(r)
            elif -1.2 <= ang < -0.45:
                right.append(r)
        self.front_min = min(front) if front else 10.0
        self.left_min = min(left) if left else 10.0
        self.right_min = min(right) if right else 10.0

    def step(self):
        if self.pose is None:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.start_t is None:
            self.start_t = now
            return
        if now - self.start_t < 2.0 or self.done:
            self.cmd_pub.publish(Twist())
            return

        x, y, yaw = self.pose
        tx, ty = self.wps[self.idx]
        dist = math.hypot(tx - x, ty - y)
        if dist < 0.35:
            self.get_logger().info(f'[MAPPER] Reached waypoint {self.idx + 1}/{len(self.wps)}')
            self.idx += 1
            if self.idx >= len(self.wps):
                self.done = True
                self.cmd_pub.publish(Twist())
                self.get_logger().info('[MAPPER] Courtyard mapping tour complete!')
                return
            tx, ty = self.wps[self.idx]
            dist = math.hypot(tx - x, ty - y)

        err = norm_angle(math.atan2(ty - y, tx - x) - yaw)
        cmd = Twist()
        if self.front_min < 0.45:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.8 if self.left_min >= self.right_min else -0.8
        elif abs(err) > 0.55:
            cmd.linear.x = 0.12
            cmd.angular.z = max(-1.1, min(1.1, 1.8 * err))
        else:
            cmd.linear.x = min(0.70, max(0.28, 0.8 * dist))
            cmd.angular.z = max(-1.0, min(1.0, 1.6 * err))
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = YardMapperDriver()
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
