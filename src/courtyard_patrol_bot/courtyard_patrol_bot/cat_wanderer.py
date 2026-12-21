import math
import random
import time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from gazebo_msgs.srv import SetEntityState


def norm_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


AVOID_ZONES = [
    (0.0, 0.3, 1.30),    # central flowerbed
    (2.4, -1.4, 0.85),   # delivery box
    (-2.4, 1.2, 0.85),   # garden crate
    (2.8, 2.8, 0.70),    # person_laowang
    (-2.9, -1.5, 0.70),  # person_stranger
    (4.2, 3.2, 0.70),    # tree_ne
    (-4.2, 3.2, 0.70),   # tree_nw
    (-4.2, -3.2, 0.70),  # tree_sw
    (4.2, -3.2, 0.70),   # tree_se
]


def is_safe_point(x: float, y: float) -> bool:
    if not (-3.9 <= x <= 3.9 and -3.5 <= y <= 3.5):
        return False
    for cx, cy, r in AVOID_ZONES:
        if math.hypot(x - cx, y - cy) < r:
            return False
    return True


class CatAgent:
    def __init__(self, name: str, x: float, y: float, yaw: float, waypoints: list, speed: float):
        self.name = name
        self.x = x
        self.y = y
        self.yaw = yaw
        self.waypoints = waypoints
        self.speed = speed
        self.wp_idx = 0
        self.target = waypoints[0]
        self.pause_until = 0.0
        self.look_dir = 1.0

    def pick_next_target(self):
        if random.random() < 0.55:
            self.wp_idx = (self.wp_idx + 1) % len(self.waypoints)
            self.target = self.waypoints[self.wp_idx]
        else:
            for _ in range(25):
                rx = random.uniform(-3.6, 3.6)
                ry = random.uniform(-3.2, 3.2)
                if is_safe_point(rx, ry):
                    self.target = (round(rx, 2), round(ry, 2))
                    return
            self.wp_idx = (self.wp_idx + 1) % len(self.waypoints)
            self.target = self.waypoints[self.wp_idx]

    def step(self, dt: float, now: float):
        if now < self.pause_until:
            self.yaw = norm_angle(self.yaw + 0.35 * self.look_dir * dt)
            return

        tx, ty = self.target
        dist = math.hypot(tx - self.x, ty - self.y)
        if dist < 0.25:
            self.pick_next_target()
            self.pause_until = now + random.uniform(1.0, 2.5)
            self.look_dir = random.choice([-1.0, 1.0])
            return

        rep_x, rep_y = 0.0, 0.0
        for cx, cy, r in AVOID_ZONES:
            dx, dy = self.x - cx, self.y - cy
            d = math.hypot(dx, dy)
            if 0.01 < d < r + 0.30:
                s = (r + 0.30 - d) / 0.30
                rep_x += (dx / d) * s * 1.6
                rep_y += (dy / d) * s * 1.6

        desired_yaw = math.atan2((ty - self.y) / max(dist, 0.01) + rep_y, (tx - self.x) / max(dist, 0.01) + rep_x)
        err = norm_angle(desired_yaw - self.yaw)
        max_turn = 2.0 * dt
        self.yaw = norm_angle(self.yaw + max(-max_turn, min(max_turn, err)))

        v = self.speed if abs(err) < 0.7 else 0.08
        nx = self.x + v * math.cos(self.yaw) * dt
        ny = self.y + v * math.sin(self.yaw) * dt
        if -4.4 <= nx <= 4.4 and -3.9 <= ny <= 3.9:
            self.x, self.y = nx, ny


class CatWandererNode(Node):
    """Moves 3 simulated courtyard cats smoothly via Gazebo /set_entity_state and publishes their odometry."""
    def __init__(self):
        super().__init__('cat_wanderer')
        self.set_state_cli = self.create_client(SetEntityState, '/set_entity_state')
        self.cats = [
            CatAgent('cat_orange', 1.3, -1.6, 0.6, [(1.4, -2.4), (3.4, -0.2), (1.6, 2.1), (0.9, -1.1)], speed=0.40),
            CatAgent('cat_calico', -1.6, 1.8, -0.8, [(-1.6, 2.2), (0.8, 3.0), (-3.2, 2.4), (-1.4, 0.2)], speed=0.35),
            CatAgent('cat_black', -1.4, -2.2, 1.2, [(-1.6, -2.6), (-3.2, -0.2), (-0.8, -1.8), (1.1, -3.0)], speed=0.44),
        ]
        self.odom_pubs = {c.name: self.create_publisher(Odometry, f'/{c.name}/odom', 10) for c in self.cats}
        self.last_t = time.time()
        self.create_timer(0.25, self.tick)
        self.get_logger().info('CatWandererNode started (SetEntityState): 3 courtyard cats wandering!')

    def tick(self):
        now = time.time()
        dt = min(0.25, max(0.02, now - self.last_t))
        self.last_t = now
        srv_ready = self.set_state_cli.service_is_ready()

        for cat in self.cats:
            cat.step(dt, now)
            qz = math.sin(cat.yaw / 2.0)
            qw = math.cos(cat.yaw / 2.0)

            if srv_ready:
                req = SetEntityState.Request()
                req.state.name = cat.name
                req.state.reference_frame = 'world'
                req.state.pose.position.x = cat.x
                req.state.pose.position.y = cat.y
                req.state.pose.position.z = 0.0
                req.state.pose.orientation.z = qz
                req.state.pose.orientation.w = qw
                self.set_state_cli.call_async(req)

            odom = Odometry()
            odom.header.frame_id = 'map'
            odom.header.stamp = self.get_clock().now().to_msg()
            odom.pose.pose.position.x = cat.x
            odom.pose.pose.position.y = cat.y
            odom.pose.pose.orientation.z = qz
            odom.pose.pose.orientation.w = qw
            self.odom_pubs[cat.name].publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = CatWandererNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
