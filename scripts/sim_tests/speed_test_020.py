import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class SpeedTest(Node):
    def __init__(self):
        super().__init__('spot_speed_test')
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

        self.odom = (stamp, p.x, p.y, yaw)

    def command(self, speed):
        msg = Twist()
        msg.linear.x = speed
        msg.linear.y = 0.0
        msg.angular.z = 0.0
        self.pub.publish(msg)


rclpy.init()
node = SpeedTest()

try:
    # Wait for initial odometry.
    deadline = time.monotonic() + 5.0

    while node.odom is None and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)

    if node.odom is None:
        raise RuntimeError(
            'No odometry received from /spot/odometry'
        )

    # Ensure the robot is commanded to stop before measuring.
    for _ in range(10):
        node.command(0.0)
        rclpy.spin_once(node, timeout_sec=0.05)

    start = node.odom

    print('\nSTART:', start, flush=True)
    print(
        'Testing forward speed 0.20 m/s for 5 seconds...',
        flush=True
    )

    wall_start = time.monotonic()
    wall_end = wall_start + 5.0
    next_publish = wall_start

    while time.monotonic() < wall_end:
        now = time.monotonic()

        if now >= next_publish:
            node.command(0.20)
            next_publish += 0.1

        rclpy.spin_once(node, timeout_sec=0.02)

    end = node.odom

finally:
    # Explicitly stop commanded movement.
    for _ in range(10):
        node.command(0.0)
        rclpy.spin_once(node, timeout_sec=0.05)

    if 'start' in locals() and 'end' in locals():
        dx = end[1] - start[1]
        dy = end[2] - start[2]
        dt = end[0] - start[0]

        distance = math.hypot(dx, dy)

        dyaw = math.degrees(
            (end[3] - start[3] + math.pi)
            % (2.0 * math.pi) - math.pi
        )

        print('\nEND:', end)
        print(f'Simulation time: {dt:.2f} s')
        print(f'X displacement: {dx:.4f} m')
        print(f'Y displacement: {dy:.4f} m')
        print(f'Horizontal distance: {distance:.4f} m')

        if dt > 0:
            print(
                f'Measured speed: {distance / dt:.4f} m/s'
            )
        else:
            print('Measured speed unavailable: simulation time did not advance.')

        print(f'Heading change: {dyaw:.2f} degrees')

    node.destroy_node()
    rclpy.shutdown()
