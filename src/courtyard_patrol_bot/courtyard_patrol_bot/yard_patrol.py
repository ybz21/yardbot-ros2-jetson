import json
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path, Odometry
from nav2_msgs.action import ComputePathToPose, FollowPath
from std_msgs.msg import String


def quat_from_yaw(yaw: float):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class YardPatrolNode(Node):
    """Nav2 Global Planner (A* + Global Costmap) + DWB Local Controller (Local Costmap) Patrol Node."""
    def __init__(self):
        super().__init__('yard_patrol')
        self.plan_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.follow_client = ActionClient(self, FollowPath, 'follow_path')
        self.init_pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.path_pub = self.create_publisher(Path, '/patrol_path', 10)

        self.create_subscription(String, '/greeting_event', self.greeting_cb, 10)
        self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.amcl_cb, 10)

        self.amcl_ready = False
        self.path_msg = Path()
        self.path_msg.header.frame_id = 'map'
        self.last_xy = None
        self.cur_xy = (0.0, -3.4)
        self.spawn_x = 0.0
        self.spawn_y = -3.4
        self.greetings = []

        # Patrol route in map/world coordinates:
        # Unmapped Obstacles at (2.4, -1.4) and (-2.4, 1.2)
        # Familiar Person "老王" at (2.8, 2.8) facing SW; Stranger at (-2.9, -1.5) facing NE
        self.waypoints = [
            (2.4, -3.0, 1.57, '东南角（接近未建图快递箱障碍物）', 0.5),
            (2.4, 0.7, 1.57, '东侧花径（Nav2 实时探测并绕过快递箱）', 0.5),
            (1.70, 1.70, 0.785, '东北区（面向熟人【老王】人脸比对打招呼）', 4.5),
            (0.0, 2.8, 3.14, '北侧屋檐门廊', 0.5),
            (-2.4, 2.6, -1.57, '西北角（接近未建图花盆箱障碍物）', 0.5),
            (-1.80, -0.40, -2.356, '西南区（绕过花盆箱并面向陌生访客核验）', 4.0),
            (0.0, -3.4, 0.0, '返回南门入口完成院子巡逻闭环', 0.5),
        ]

    def amcl_cb(self, msg):
        if not self.amcl_ready:
            self.amcl_ready = True
            p = msg.pose.pose.position
            self.get_logger().info(f'[PATROL] AMCL 定位已激活: ({p.x:.2f}, {p.y:.2f})')

    def greeting_cb(self, msg: String):
        try:
            evt = json.loads(msg.data)
            self.greetings.append(evt)
            self.get_logger().info(f'[PATROL] 收到人脸识别事件: {evt}')
        except Exception:
            pass

    def odom_cb(self, msg: Odometry):
        wx = msg.pose.pose.position.x
        wy = msg.pose.pose.position.y
        self.cur_xy = (wx, wy)
        if self.last_xy is None or math.hypot(wx - self.last_xy[0], wy - self.last_xy[1]) > 0.15:
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.header.stamp = self.get_clock().now().to_msg()
            ps.pose.position.x = wx
            ps.pose.position.y = wy
            ps.pose.orientation = msg.pose.pose.orientation
            self.path_msg.header.stamp = ps.header.stamp
            self.path_msg.poses.append(ps)
            self.path_pub.publish(self.path_msg)
            self.last_xy = (wx, wy)

    def publish_initial_pose(self):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp.sec = 0
        msg.header.stamp.nanosec = 0
        msg.pose.pose.position.x = self.spawn_x
        msg.pose.pose.position.y = self.spawn_y
        _, _, qz, qw = quat_from_yaw(0.0)
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.pose.covariance[0] = 0.15
        msg.pose.covariance[7] = 0.15
        msg.pose.covariance[35] = 0.08
        self.init_pose_pub.publish(msg)

    def compute_plan(self, x: float, y: float, yaw: float):
        goal = ComputePathToPose.Goal()
        goal.planner_id = 'GridBased'
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp.sec = 0
        goal.pose.header.stamp.nanosec = 0
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        _, _, qz, qw = quat_from_yaw(yaw)
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        fut = self.plan_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=8.0)
        gh = fut.result()
        if not gh or not gh.accepted:
            return None
        rfut = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rfut, timeout_sec=10.0)
        res = rfut.result()
        if not res or len(res.result.path.poses) == 0:
            return None
        return res.result.path

    def follow_path(self, path: Path, timeout_s: float = 35.0) -> int:
        goal = FollowPath.Goal()
        goal.path = path
        goal.controller_id = 'FollowPath'

        fut = self.follow_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=8.0)
        gh = fut.result()
        if not gh or not gh.accepted:
            return -1

        rfut = gh.get_result_async()
        t0 = time.time()
        while rclpy.ok() and not rfut.done():
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.time() - t0 > timeout_s:
                gh.cancel_goal_async()
                return -2
        return rfut.result().status

    def navigate_to(self, x: float, y: float, yaw: float, label: str) -> bool:
        for attempt in range(1, 4):
            path = self.compute_plan(x, y, yaw)
            if path is None:
                self.get_logger().warn(f'[PATROL] Nav2 A* 规划等待重试 ({label}, attempt {attempt})')
                t_w = time.time() + 1.5
                while time.time() < t_w:
                    rclpy.spin_once(self, timeout_sec=0.1)
                continue

            self.get_logger().info(
                f'[PATROL] Nav2 A* 规划成功 ({len(path.poses)} 点) -> DWB 局部避障跟踪前往 ({x:.2f}, {y:.2f}) [{label}]'
            )
            st = self.follow_path(path, timeout_s=35.0)
            dist = math.hypot(self.cur_xy[0] - x, self.cur_xy[1] - y)
            if st == 4 or dist < 0.45:
                self.get_logger().info(f'[PATROL] 到达航点 ({x:.2f}, {y:.2f}) [{label}] (status={st}, dist={dist:.2f}m)')
                return True
            self.get_logger().warn(f'[PATROL] 检测到新障碍或未到达 (status={st}, dist={dist:.2f}m)，触发 Nav2 重规划...')
        return False

    def run_patrol(self):
        self.get_logger().info('[PATROL] Waiting for Nav2 planner & controller servers...')
        while rclpy.ok() and not (self.plan_client.wait_for_server(timeout_sec=1.5) and self.follow_client.wait_for_server(timeout_sec=1.5)):
            pass

        for _ in range(15):
            self.publish_initial_pose()
            t_end = time.time() + 1.0
            while time.time() < t_end:
                rclpy.spin_once(self, timeout_sec=0.1)
            if self.amcl_ready:
                break

        # Allow global/local costmaps 4s to activate cleanly
        t_end = time.time() + 4.0
        while time.time() < t_end:
            rclpy.spin_once(self, timeout_sec=0.1)

        self.get_logger().info('[PATROL] 开始院子 Nav2 自主巡逻 + 实时避障 + 熟人人脸比对打招呼!')
        for idx, (x, y, yaw, label, pause_s) in enumerate(self.waypoints, 1):
            self.get_logger().info(f'[PATROL] === 航点 {idx}/{len(self.waypoints)}: {label} ===')
            self.navigate_to(x, y, yaw, label)
            t_end = time.time() + pause_s
            while rclpy.ok() and time.time() < t_end:
                rclpy.spin_once(self, timeout_sec=0.1)

        self.get_logger().info(f'[PATROL] 院子巡逻任务全部完成！共触发视觉事件 {len(self.greetings)} 次。')


def main(args=None):
    rclpy.init(args=args)
    node = YardPatrolNode()
    try:
        node.run_patrol()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
