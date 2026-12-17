#!/usr/bin/env python3
"""
PET_DOG Gazebo -> hardware command relay (Phase 2B; Phase 2D: all 12 joints).

Resolves the topic/name mismatch between Gazebo and the servo driver:

    /spot/joint_states   (Spot joint names, Gazebo angles)
        -> petdog_joint_map: Spot -> CHAMP names, re-centre the Gazebo stand
           pose onto the CHAMP neutral, scale by `amplitude`
        -> /petdog/servo_cmd (CHAMP joint names, CHAMP-convention radians)
        -> all_legs_servo_driver.py

The driver then applies offset/direction/limits from the central config.

Safety:
  * Joints disabled in the central config are never included in outgoing
    messages (filtered at startup, plus a final check before every publish);
    the driver also ignores disabled joints. Phase 2D: no joint is disabled,
    so valid frames carry all 12 joints. (The temporary hard-coded
    CH5/CH9/CH11 block was removed at the owner's request.)
  * No hardware access: the relay only publishes ROS messages and refuses to
    start if a hardware library (ServoKit/PCA9685/I2C) is loaded.
  * Frames missing any of the 12 Gazebo joints, or containing non-finite
    values, are dropped (never partially forwarded).
  * amplitude defaults to 0.5 and is limited to [0.0, 1.0].
  * The driver itself still refuses commands if this topic has more than
    one publisher.

Does not modify Gazebo, CHAMP or the walking behaviour; it only listens.
"""
import math
import os
import sys

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import petdog_joint_map as jm  # noqa: E402  (stdlib only, loads central config)

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402

SIM_TOPIC = "/spot/joint_states"
HARDWARE_MODULES = frozenset({"adafruit_servokit", "adafruit_pca9685", "adafruit_motor",
                              "board", "busio", "smbus", "smbus2"})
MAX_AMPLITUDE = 1.0
DEFAULT_AMPLITUDE = 0.5


class PetdogSimRelay(Node):
    def __init__(self):
        super().__init__("petdog_sim_relay")
        self.amplitude = float(self.declare_parameter("amplitude", DEFAULT_AMPLITUDE).value)
        if not math.isfinite(self.amplitude) or not 0.0 <= self.amplitude <= MAX_AMPLITUDE:
            raise ValueError(f"amplitude must be within [0, {MAX_AMPLITUDE}], "
                             f"got {self.amplitude}")
        out_topic = self.declare_parameter("output_topic", jm.CONFIG.command_topic).value
        if out_topic == "/joint_states":
            raise ValueError("output_topic must not be /joint_states")

        # The relay has no hardware access; refuse to run if a hardware
        # library is loaded in this process.
        loaded = HARDWARE_MODULES & set(sys.modules)
        if loaded:
            raise RuntimeError(f"relay must not load hardware modules: {sorted(loaded)}")

        # Only joints enabled in the central config are forwarded.
        self.forward = [(sim, jm.SIM_TO_HW[sim]) for sim in jm.SIM_JOINTS
                        if not jm.is_blocked(jm.SIM_TO_HW[sim])]
        self._never_send = {hw for hw in jm.HW_JOINTS if jm.is_blocked(hw)}

        self.pub = self.create_publisher(JointState, out_topic, 10)
        self.create_subscription(JointState, SIM_TOPIC, self.callback, 10)
        self._dropped = 0
        self.get_logger().info(
            f"relaying {SIM_TOPIC} -> {self.pub.topic_name}, amplitude {self.amplitude}, "
            f"{len(self.forward)} joints forwarded, disabled channels "
            f"{sorted(jm.BLOCKED_CHANNELS) or 'none'}")

    def callback(self, msg: JointState):
        index = {n: i for i, n in enumerate(msg.name)}
        values = {}
        for sim in jm.SIM_JOINTS:
            i = index.get(sim)
            try:
                v = float(msg.position[i]) if i is not None and i < len(msg.position) else None
            except (TypeError, ValueError):
                v = None
            if v is None or not math.isfinite(v):
                self._dropped += 1
                if self._dropped % 200 == 1:
                    self.get_logger().warn(f"dropping incomplete/invalid Gazebo frame ({sim}); "
                                           f"{self._dropped} dropped so far")
                return
            values[sim] = v

        out = JointState()
        out.header.stamp = self.get_clock().now().to_msg()
        for sim, hw in self.forward:
            out.name.append(hw)
            out.position.append(jm.sim_to_hw_rad(sim, values[sim], self.amplitude))
        # final guards before publishing
        if self._never_send & set(out.name):
            self.get_logger().error("disabled joint in outgoing message; frame dropped")
            return
        if len(set(out.name)) != len(out.name) or not all(math.isfinite(p) for p in out.position):
            self.get_logger().error("duplicate joint or non-finite value; frame dropped")
            return
        self.pub.publish(out)


def main():
    rclpy.init()
    node = None
    try:
        node = PetdogSimRelay()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
