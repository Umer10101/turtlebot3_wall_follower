#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

# Optional: action client & service client come later (Sections 2 & 3)
from rclpy.task import Future
from rclpy.action import ActionClient
from wall_follower.action import OdomRecord
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from wall_follower.srv import FindWall


def clamp(val, lo, hi):
    return max(lo, min(hi, val))


class WallFollower(Node):
    def __init__(self):
        super().__init__('wall_follower')

        # Parameters
        self.declare_parameter('target_right', 0.25)   # desired distance to right wall [m]
        self.declare_parameter('min_right', 0.20)
        self.declare_parameter('max_right', 0.30)
        self.declare_parameter('forward_speed', 0.05)  # m/s
        self.declare_parameter('turn_speed', 0.6)      # rad/s for corrections
        self.declare_parameter('hard_turn_speed', 1.0) # rad/s when front blocked
        self.declare_parameter('front_block', 0.5)     # front distance threshold

        self.target_right = self.get_parameter('target_right').value
        self.min_right = self.get_parameter('min_right').value
        self.max_right = self.get_parameter('max_right').value
        self.forward_speed = self.get_parameter('forward_speed').value
        self.turn_speed = self.get_parameter('turn_speed').value
        self.hard_turn_speed = self.get_parameter('hard_turn_speed').value
        self.front_block = self.get_parameter('front_block').value

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5
        )

        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_cb, qos)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # Service client: /find_wall (Section 2)
        self.cb_group = ReentrantCallbackGroup()
        self.find_wall_cli = self.create_client(FindWall, '/find_wall')
        self.get_logger().info('Waiting for /find_wall service...')
        self.find_wall_cli.wait_for_service(timeout_sec=3.0)
        if not self.find_wall_cli.service_is_ready():
            self.get_logger().warn('/find_wall not available; proceeding anyway (sim tests OK).')
        else:
            self.call_find_wall()

        # Action client: /record_odom (Section 3)
        self.odom_action = ActionClient(self, OdomRecord, '/record_odom')
        self.get_logger().info('Waiting for /record_odom action...')
        self.odom_action.wait_for_server(timeout_sec=3.0)
        if self.odom_action.server_is_ready():
            self.start_odom_recording()
        else:
            self.get_logger().warn('/record_odom action not available; proceeding.')

        self.latest_scan = None
        self.timer = self.create_timer(0.1, self.control_loop)  # 10 Hz

    # ----- Section 2: call find_wall once before control starts -----
    def call_find_wall(self):
        req = FindWall.Request()
        future = self.find_wall_cli.call_async(req)

        def done_cb(fut: Future):
            try:
                resp = fut.result()
                if resp and resp.wallfound:
                    self.get_logger().info('find_wall: alignment complete.')
                else:
                    self.get_logger().warn('find_wall: returned False; starting anyway.')
            except Exception as e:
                self.get_logger().error(f'find_wall call failed: {e}')
        future.add_done_callback(done_cb)

    # ----- Section 3: start action to record odometry -----
    def start_odom_recording(self):
        goal = OdomRecord.Goal()  # empty goal
        send_future = self.odom_action.send_goal_async(
            goal,
            feedback_callback=self.odom_feedback_cb
        )

        def goal_response_cb(fut):
            goal_handle = fut.result()
            if not goal_handle.accepted:
                self.get_logger().warn('OdomRecord goal rejected.')
                return
            self.get_logger().info('OdomRecord goal accepted.')
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(self.odom_result_cb)

        send_future.add_done_callback(goal_response_cb)

    def odom_feedback_cb(self, feedback_msg):
        fb = feedback_msg.feedback
        self.get_logger().info(f'OdomRecord feedback: distance so far = {fb.current_total:.2f} m')

    def odom_result_cb(self, fut):
        try:
            result = fut.result().result
            self.get_logger().info(f'OdomRecord finished, {len(result.list_of_odoms)} points recorded.')
        except Exception as e:
            self.get_logger().error(f'OdomRecord result error: {e}')

    # ----- Topics control loop -----
    def scan_cb(self, msg: LaserScan):
        self.latest_scan = msg

    def control_loop(self):
        if self.latest_scan is None:
            return
        scan = self.latest_scan

        # Helper to get a ray by angle (deg) -> index
        def range_at_deg(deg):
            # normalize angle to [0, 360)
            deg = (deg + 360.0) % 360.0
            # convert deg -> rad angle
            angle = math.radians(deg)
            # LaserScan angles: min..max, increment
            idx = int(round((angle - scan.angle_min) / scan.angle_increment))
            idx = clamp(idx, 0, len(scan.ranges) - 1)
            r = scan.ranges[idx]
            if math.isinf(r) or math.isnan(r):
                r = scan.range_max
            return r

        dist_front = range_at_deg(0.0)     # front
        dist_right = range_at_deg(270.0)   # right side (90 deg to the right)

        cmd = Twist()
        cmd.linear.x = self.forward_speed

        # Hard turn if obstacle in front
        if dist_front < self.front_block:
            cmd.angular.z = self.hard_turn_speed  # turn left hard while moving forward
            self.cmd_pub.publish(cmd)
            return

        # Otherwise keep the right distance band
        if dist_right > self.max_right:
            # too far from right wall -> steer right a bit (negative z)
            cmd.angular.z = -self.turn_speed
        elif dist_right < self.min_right:
            # too close -> steer left a bit
            cmd.angular.z = self.turn_speed
        else:
            # good corridor: slight bias left to keep hugging right wall softly
            cmd.angular.z = 0.0

        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = WallFollower()
    executor = MultiThreadedExecutor()
    rclpy.spin(node, executor=executor)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
