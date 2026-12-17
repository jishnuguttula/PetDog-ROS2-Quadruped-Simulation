import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class TurnTest(Node):
    def __init__(self):
        super().__init__('spot_turn_test')
        self.odom = None

        self.pub = self.create_publisher(
            Twist, '/cmd_vel', 10
        )
        self.sub = self.create_subscription(
            Odometry, '/spot/odometry', self.odom_cb, 10
        )

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        stamp = (
            msg.header.stamp.sec
            + msg.header.stamp.nanosec / 1e9
        )

        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        self.odom = (stamp, p.x, p.y, p.z, yaw)

    def command(self, angular_z):
        msg = Twist()
        msg.linear.x = 0.05 if angular_z != 0.0 else 0.0
        msg.linear.y = 0.0
        msg.angular.z = angular_z
        self.pub.publish(msg)


rclpy.init()
node = TurnTest()
start = None
end = None

try:
    deadline = time.monotonic() + 5.0

    while node.odom is None and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)

    if node.odom is None:
        raise RuntimeError('No odometry received on /spot/odometry')

    # Establish a stopped baseline.
    for _ in range(10):
        node.command(0.0)
        rclpy.spin_once(node, timeout_sec=0.05)

    start = node.odom

    print('\nSTART:', start, flush=True)
    print(
        'Turning with forward compensation: linear.x = 0.05, '
        'angular.z = -0.15 rad/s for 5 seconds...',
        flush=True
    )

    wall_end = time.monotonic() + 5.0
    next_publish = time.monotonic()

    while time.monotonic() < wall_end:
        now = time.monotonic()

        if now >= next_publish:
            node.command(-0.15)
            next_publish += 0.1

        rclpy.spin_once(node, timeout_sec=0.02)

    end = node.odom

finally:
    # Stop all commanded movement.
    for _ in range(10):
        node.command(0.0)
        rclpy.spin_once(node, timeout_sec=0.05)

    if start is not None and end is not None:
        dx = end[1] - start[1]
        dy = end[2] - start[2]
        dt = end[0] - start[0]

        yaw_change = (
            (end[4] - start[4] + math.pi)
            % (2.0 * math.pi)
        ) - math.pi

        print('\nEND:', end)
        print(f'Simulation time: {dt:.2f} s')
        print(f'X displacement: {dx:.4f} m')
        print(f'Y displacement: {dy:.4f} m')
        print(f'Horizontal drift: {math.hypot(dx, dy):.4f} m')
        print(f'Heading change: {math.degrees(yaw_change):.2f} degrees')

        if dt > 0:
            print(
                'Average angular speed: '
                f'{yaw_change / dt:.4f} rad/s'
            )

    node.destroy_node()
    rclpy.shutdown()
