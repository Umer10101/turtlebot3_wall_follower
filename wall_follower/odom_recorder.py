#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point
from wall_follower.action import OdomRecord

def dist(x1, y1, x2, y2):
    return math.hypot(x2 - x1, y2 - y1)

class OdomRecorder(Node):
    def __init__(self):
        super().__init__('odom_recorder')
        self.last_odom = Point()
        self.have_odom = False

        self.sub = self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
        self.server = ActionServer(
            self,
            OdomRecord,
            '/record_odom',
            execute_callback=self.execute_cb,
            cancel_callback=self.cancel_cb
        )
        self.get_logger().info('Odom recorder action server ready.')

    def odom_cb(self, msg: Odometry):
        self.last_odom.x = msg.pose.pose.position.x
        self.last_odom.y = msg.pose.pose.position.y
        # theta isn’t explicitly needed for this assignment’s output format
        self.have_odom = True

    async def execute_cb(self, goal_handle):
        self.get_logger().info('OdomRecord goal received.')
        result = OdomRecord.Result()
        feedback = OdomRecord.Feedback()

        # wait for first odom
        while not self.have_odom and rclpy.ok():
            await self._sleep(0.05)

        first = Point()
        first.x, first.y = self.last_odom.x, self.last_odom.y
        lastx, lasty = first.x, first.y
        total = 0.0

        odom_points = []
        record_period = 1.0
        t_accum = 0.0
        dt = 0.05

        # record until we return near the starting point (radius 0.05 m) after having moved a bit
        min_loop_distance = 0.8  # ensure we don't immediately stop at start
        moved_enough = False

        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.get_logger().info('OdomRecord canceled.')
                return OdomRecord.Result(list_of_odoms=[])

            # feedback accumulation
            curx, cury = self.last_odom.x, self.last_odom.y
            step = dist(lastx, lasty, curx, cury)
            if step > 1e-4:
                total += step
                lastx, lasty = curx, cury

            if total > min_loop_distance:
                moved_enough = True

            # publish feedback
            feedback.current_total = float(total)
            goal_handle.publish_feedback(feedback)

            # record at 1 Hz
            t_accum += dt
            if t_accum >= record_period:
                t_accum = 0.0
                p = Point()
                p.x, p.y = curx, cury
                odom_points.append(p)

            # check “back near start”
            if moved_enough and dist(curx, cury, first.x, first.y) < 0.10:
                break

            await self._sleep(dt)

        result.list_of_odoms = odom_points
        goal_handle.succeed()
        self.get_logger().info('OdomRecord done.')
        return result

    def cancel_cb(self, goal_handle):
        self.get_logger().info('OdomRecord cancel requested.')
        return CancelResponse.ACCEPT

    async def _sleep(self, sec):
        # tiny async sleep helper
        timer = self.create_timer(sec, lambda: None)
        fut = rclpy.task.Future()
        def _done():
            if not fut.done():
                fut.set_result(True)
        timer.callback = _done  # type: ignore
        await fut
        self.destroy_timer(timer)

def main():
    rclpy.init()
    node = OdomRecorder()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
