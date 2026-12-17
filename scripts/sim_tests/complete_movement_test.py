import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class CompleteMovementTest(Node):
    def __init__(self):
        super().__init__('spot_complete_movement_test')

        self.odom = None

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.sub = self.create_subscription(
            Odometry, '/spot/odometry', self.odom_callback, 10
        )

    def odom_callback(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        sim_time = (
            msg.header.stamp.sec
            + msg.header.stamp.nanosec / 1e9
        )

        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        self.odom = (sim_time, p.x, p.y, p.z, yaw)

    def send_velocity(self, linear_x, angular_z):
        msg = Twist()
        msg.linear.x = linear_x
        msg.linear.y = 0.0
        msg.angular.z = angular_z
        self.pub.publish(msg)

    def run_phase(self, label, linear_x, angular_z, duration):
        print(f'\n--- {label} ---')
        print(f'Command: linear.x={linear_x:.2f} m/s, '
              f'angular.z={angular_z:.2f} rad/s')
        print(f'Target simulation duration: {duration:.2f} s')

        while self.odom is None:
            rclpy.spin_once(self, timeout_sec=0.1)

        start = self.odom
        start_sim_time = start[0]

        wall_start = time.monotonic()
        wall_timeout = max(15.0, duration * 8.0 + 10.0)
        next_publish = time.monotonic()

        self.send_velocity(linear_x, angular_z)

        while True:
            rclpy.spin_once(self, timeout_sec=0.02)

            if self.odom is not None:
                sim_elapsed = self.odom[0] - start_sim_time
                if sim_elapsed >= duration:
                    break

            now = time.monotonic()

            # Keep publishing the command while the simulation advances.
            if now >= next_publish:
                self.send_velocity(linear_x, angular_z)
                next_publish = now + 0.1

            # Prevent an endless wait if Gazebo is paused or simulation
            # time stops advancing.
            if now - wall_start > wall_timeout:
                self.send_velocity(0.0, 0.0)
                raise RuntimeError(
                    'Simulation time did not advance quickly enough. '
                    'Check whether Gazebo is running and unpaused.'
                )

        end = self.odom

        dx = end[1] - start[1]
        dy = end[2] - start[2]
        actual_sim_time = end[0] - start[0]
        distance = math.hypot(dx, dy)

        dyaw = (
            (end[4] - start[4] + math.pi) % (2.0 * math.pi)
        ) - math.pi

        print(f'Actual simulation time: {actual_sim_time:.2f} s')
        print(f'X displacement: {dx:.4f} m')
        print(f'Y displacement: {dy:.4f} m')
        print(f'Horizontal displacement: {distance:.4f} m')
        print(f'Heading change: {math.degrees(dyaw):.2f} degrees')


def main():
    rclpy.init()
    node = CompleteMovementTest()

    sequence = [
        # Label, linear.x, angular.z, duration in SIMULATION seconds
        ('Initial settle',          0.00,  0.00, 1.0),
        ('1. Walk forward',          0.20,  0.00, 3.5),
        ('2. Stop',                  0.00,  0.00, 1.0),
        ('3. Turn left',             0.05,  0.30, 7.5),
        ('4. Stop',                  0.00,  0.00, 1.0),
        ('5. Walk forward again',    0.20,  0.00, 3.5),
        ('6. Stop',                  0.00,  0.00, 1.0),
        ('7. Turn right',            0.05, -0.30, 7.1),
        ('8. Final stop',            0.00,  0.00, 1.5),
    ]

    print('=' * 44)
    print('SPOT QUADRUPED MOVEMENT TEST - REVISION 2')
    print('=' * 44)
    print('Forward command: 0.20 m/s')
    print('Turn compensation: 0.05 m/s forward')
    print('Turn commands: +/-0.30 rad/s')
    print('Durations are measured in Gazebo simulation time.')
    print('=' * 44)

    try:
        deadline = time.monotonic() + 10.0

        while node.odom is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)

        if node.odom is None:
            raise RuntimeError(
                'No odometry received on /spot/odometry. '
                'Check that Gazebo and the robot are running.'
            )

        for phase in sequence:
            node.run_phase(*phase)

        print('\nCOMPLETE MOVEMENT TEST FINISHED.')

    except KeyboardInterrupt:
        print('\nTest interrupted.')

    except Exception as exc:
        print(f'\nTEST ERROR: {exc}')

    finally:
        for _ in range(10):
            node.send_velocity(0.0, 0.0)
            rclpy.spin_once(node, timeout_sec=0.05)

        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
