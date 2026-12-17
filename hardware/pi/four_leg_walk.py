#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class RealQuadrupedDog(Node):

    def __init__(self):

        super().__init__("real_quadruped_dog")

        self.pub = self.create_publisher(
            JointState,
            "/joint_states",
            10
        )

        # ======================================================
        # JOINT NAMES
        # ======================================================

        self.joint_names = [

            # FRONT LEFT
            "lf_hip_joint",
            "lf_upper_leg_joint",
            "lf_lower_leg_joint",

            # FRONT RIGHT
            "rf_hip_joint",
            "rf_upper_leg_joint",
            "rf_lower_leg_joint",

            # REAR LEFT
            "lh_hip_joint",
            "lh_upper_leg_joint",
            "lh_lower_leg_joint",

            # REAR RIGHT
            "rh_hip_joint",
            "rh_upper_leg_joint",
            "rh_lower_leg_joint",
        ]

        # ======================================================
        # STANDING POSITION
        # ======================================================

        self.upper_stand = 0.75
        self.lower_stand = -1.45

        # ======================================================
        # WALK PARAMETERS
        # ======================================================

        # SPEED
        self.step_hz = 0.55

        # FRONT LEG MOVEMENT
        self.front_stride = 0.35

        # BACK LEG MOVEMENT
        self.rear_stride = 0.4

        # LEG LIFT
        self.knee_lift = 0.33

        # BODY BALANCE
        self.hip_swing = 0.08

        # ======================================================

        self.msg = JointState()
        self.msg.name = self.joint_names

        self.start_time = time.time()

        self.timer = self.create_timer(
            0.01,
            self.loop
        )

        self.get_logger().info(
            "Real quadruped dog gait running"
        )

    # ==========================================================
    # LEG TRAJECTORY
    # ==========================================================

    def generate_leg(
        self,
        phase,
        front=True,
        left=True
    ):

        s = math.sin(phase)
        c = math.cos(phase)

        # ======================================================
        # STRIDE
        # ======================================================

        if front:
            stride = self.front_stride
        else:
            stride = self.rear_stride

        # ======================================================
        # FORWARD/BACK MOTION
        # ======================================================

        # FRONT LEGS
        if front:
            upper = self.upper_stand + stride * s

        # REAR LEGS
        else:
            # FIX 2026-12-11: rear thighs use the same sign as the front, so the
            # diagonal pairs (LF+RH, RF+LH) swing together = trot. With '-' the
            # thighs moved left-side/right-side together (a pace) and the rear
            # legs swung backward while lifted. CONFIRMED on the robot 2026-12-11.
            upper = self.upper_stand + stride * s

        # ======================================================
        # LEG LIFT
        # ======================================================

        # ONLY LIFT DURING FORWARD SWING
        lift = max(0.0, s)

        lower = (
            self.lower_stand +
            self.knee_lift * lift
        )

        # ======================================================
        # BODY STABILIZATION
        # ======================================================

        if left:
            hip = self.hip_swing * c
        else:
            hip = -self.hip_swing * c

        return [hip, upper, lower]

    # ==========================================================

    def loop(self):

        t = time.time() - self.start_time

        phase = (
            2.0 *
            math.pi *
            self.step_hz *
            t
        )

        # ======================================================
        # REAL TROT GAIT
        #
        # LF + RH together
        # RF + LH together
        # ======================================================

        # GROUP 1
        lf = self.generate_leg(
            phase,
            front=True,
            left=True
        )

        rh = self.generate_leg(
            phase,
            front=False,
            left=False
        )

        # GROUP 2
        rf = self.generate_leg(
            phase + math.pi,
            front=True,
            left=False
        )

        lh = self.generate_leg(
            phase + math.pi,
            front=False,
            left=True
        )

        # ======================================================

        positions = (

            lf +
            rf +
            lh +
            rh
        )

        self.msg.header.stamp = (
            self.get_clock().now().to_msg()
        )

        self.msg.position = positions

        self.pub.publish(self.msg)


# =============================================================

def main():

    rclpy.init()

    node = RealQuadrupedDog()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    node.destroy_node()

    rclpy.shutdown()


# =============================================================

if __name__ == "__main__":
    main()
