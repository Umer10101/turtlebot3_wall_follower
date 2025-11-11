#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from wall_follower.srv import FindWall
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

def clamp(val, lo, hi):
    return max(lo, min(hi, val))

class WallFinder(Node):
    def __init__(self):
        super().__init__('wall_finder')
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5
        )
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_cb, qos)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.srv = self.create_service(FindWall, '/find_wall', self.handle_find_wall)

        self.latest_scan = None

        # tunables
        self.approach_dist = 0.30  # m
        self.front_tol = 0.02      # m tolerance
        self.rot_speed = 0.5       # rad/s
        self.fwd_speed = 0.12      # m/s

        self.get_logger().info('find_wall service ready.')

    def scan_cb(self, msg):
        self.latest_scan = msg

    def range_at_idx(self, scan, idx):
        r = scan.ranges[idx]
        if math.isinf(r) or math.isnan(r):
            r = scan.range_max
        return r

    def idx_for_deg(self, scan, deg):
        deg = (deg + 360.0) % 360.0
        angle = math.radians(deg)
        idx = int(round((angle - scan.angle_min) / scan.angle_increment))
        return clamp(idx, 0, len(scan.ranges) - 1)

    def handle_find_wall(self, request, response):
        self.get_logger().info('find_wall requested.')
        if self.latest_scan is None:
            self.get_logger().warn('No scan yet; waiting briefly...')
            rclpy.spin_once(self, timeout_sec=0.5)
            if self.latest_scan is None:
                self.get_logger().error('Still no scan; aborting.')
                response.wallfound = False
                return response

        scan = self.latest_scan

        # 1) find index of minimum range (closest wall direction)
        min_idx = min(range(len(scan.ranges)),
                      key=lambda i: (self.range_at_idx(scan, i)))
        # 2) rotate until that index is at the front (closest seen at front)
        front_idx = self.idx_for_deg(scan, 0.0)

        def angular_cmd(sign):
            tw = Twist()
            tw.angular.z = self.rot_speed * sign
            return tw

        def forward_cmd(v= None):
            tw = Twist()
            tw.linear.x = self.fwd_speed if v is None else v
            return tw

        # rotate — bring min_idx toward front_idx
        # heuristic: if min index is to the left of front, turn left; else turn right.
        while True:
            scan = self.latest_scan or scan
            min_idx = min(range(len(scan.ranges)), key=lambda i: (self.range_at_idx(scan, i)))
            if abs(min_idx - front_idx) <= 2:
                break
            if (min_idx - front_idx) % len(scan.ranges) < len(scan.ranges) / 2:
                self.cmd_pub.publish(angular_cmd(+1.0))  # turn left
            else:
                self.cmd_pub.publish(angular_cmd(-1.0))  # turn right
            rclpy.spin_once(self, timeout_sec=0.05)

        # stop rotation
        self.cmd_pub.publish(Twist())

        # 3) move forward until front distance ≈ 0.30 m
        front_dist = self.range_at_idx(scan, front_idx)
        while front_dist > (self.approach_dist + self.front_tol):
            self.cmd_pub.publish(forward_cmd())
            rclpy.spin_once(self, timeout_sec=0.05)
            scan = self.latest_scan or scan
            front_dist = self.range_at_idx(scan, front_idx)
        # stop
        self.cmd_pub.publish(Twist())

        # 4) rotate so that the wall is to the right (i.e., closest ray at ≈270°)
        target_right_idx = self.idx_for_deg(scan, 270.0)
        while True:
            scan = self.latest_scan or scan
            # find current closest
            min_idx = min(range(len(scan.ranges)), key=lambda i: (self.range_at_idx(scan, i)))
            if abs(min_idx - target_right_idx) <= 2:
                break
            if (min_idx - target_right_idx) % len(scan.ranges) < len(scan.ranges) / 2:
                self.cmd_pub.publish(angular_cmd(+1.0))  # turn left
            else:
                self.cmd_pub.publish(angular_cmd(-1.0))  # turn right
            rclpy.spin_once(self, timeout_sec=0.05)

        # stop
        self.cmd_pub.publish(Twist())

        self.get_logger().info('find_wall completed. Wall aligned on right.')
        response.wallfound = True
        return response


def main():
    rclpy.init()
    node = WallFinder()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
