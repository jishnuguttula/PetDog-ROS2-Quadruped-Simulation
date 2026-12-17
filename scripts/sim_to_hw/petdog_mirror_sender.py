#!/usr/bin/env python3
"""
PET_DOG sim -> robot mirror, LAPTOP SIDE (new file, 2026-12-11).

Listens to the Gazebo robot (/spot/joint_states), converts the 12 joints to
PET_DOG / CHAMP joint angles with the SAME validated conversion as
petdog_sim_relay.py (petdog_joint_map.sim_to_hw_rad), and writes one JSON line
per frame to stdout:

    {"seq": 17, "names": ["lf_hip_joint", ...], "pos": [0.01, ...]}

The line stream is meant to be piped through SSH into
petdog_mirror_receiver.py on the Pi (see petdog_mirror.sh). ROS is NOT used
between laptop (Jazzy) and Pi (Humble): their DDS messages are not compatible.

Safety:
  * No hardware libraries are loaded here; the script refuses to run if one is.
  * Incomplete or non-finite Gazebo frames are dropped, never partly sent.
  * amplitude (default 0.5, limited to 0..1) scales motion about the stand pose.
  * Output is rate-limited (default 20 Hz) so the SSH link is never flooded.
  * Log messages go to stderr; stdout carries only data lines.

Usage (normally via petdog_mirror.sh):
    python3 petdog_mirror_sender.py [--amplitude 0.5] [--rate 20]
"""
import argparse
import json
import math
import os
import sys
import time

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import petdog_joint_map as jm  # noqa: E402  (stdlib only, loads central servo config)

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402

SIM_TOPIC = "/spot/joint_states"
HARDWARE_MODULES = frozenset({"adafruit_servokit", "adafruit_pca9685", "adafruit_motor",
                              "board", "busio", "smbus", "smbus2"})


def log(msg):
    print(f"[mirror_sender] {msg}", file=sys.stderr, flush=True)


class MirrorSender(Node):
    def __init__(self, amplitude, rate_hz):
        super().__init__("petdog_mirror_sender")
        loaded = HARDWARE_MODULES & set(sys.modules)
        if loaded:
            raise RuntimeError(f"sender must not load hardware modules: {sorted(loaded)}")
        self.amplitude = amplitude
        self.min_period = 1.0 / rate_hz
        self.forward = [(sim, jm.SIM_TO_HW[sim]) for sim in jm.SIM_JOINTS
                        if not jm.is_blocked(jm.SIM_TO_HW[sim])]
        self.names = [hw for _, hw in self.forward]
        self.seq = 0
        self.last_sent = 0.0
        self.dropped = 0
        self.create_subscription(JointState, SIM_TOPIC, self.callback, 10)
        log(f"listening on {SIM_TOPIC}; amplitude {amplitude}; max {rate_hz} Hz; "
            f"{len(self.names)} joints; servo config {jm.SERVO_CONFIG_PATH}")

    def callback(self, msg):
        now = time.monotonic()
        if now - self.last_sent < self.min_period:
            return
        index = {n: i for i, n in enumerate(msg.name)}
        pos = []
        for sim, _hw in self.forward:
            i = index.get(sim)
            try:
                v = float(msg.position[i]) if i is not None and i < len(msg.position) else None
            except (TypeError, ValueError):
                v = None
            if v is None or not math.isfinite(v):
                self.dropped += 1
                if self.dropped % 200 == 1:
                    log(f"dropping incomplete Gazebo frame ({sim}); {self.dropped} so far")
                return
            pos.append(round(jm.sim_to_hw_rad(sim, v, self.amplitude), 5))
        if not all(math.isfinite(p) for p in pos):
            log("non-finite converted value; frame dropped")
            return
        self.seq += 1
        line = json.dumps({"seq": self.seq, "names": self.names, "pos": pos},
                          separators=(",", ":"))
        try:
            sys.stdout.write(line + "\n")
            sys.stdout.flush()
        except BrokenPipeError:
            log("link closed (receiver gone); stopping")
            raise SystemExit(0)
        self.last_sent = now
        if self.seq == 1 or self.seq % 200 == 0:
            log(f"sent {self.seq} frames")


def main():
    ap = argparse.ArgumentParser(description="PET_DOG Gazebo -> robot mirror (laptop side)")
    ap.add_argument("--amplitude", type=float, default=0.5,
                    help="scale of motion about the stand pose, 0..1 (default 0.5)")
    ap.add_argument("--rate", type=float, default=20.0,
                    help="max frames per second sent (default 20, max 50)")
    args, ros_args = ap.parse_known_args()
    if not math.isfinite(args.amplitude) or not 0.0 <= args.amplitude <= 1.0:
        ap.error("--amplitude must be within 0..1")
    if not math.isfinite(args.rate) or not 1.0 <= args.rate <= 50.0:
        ap.error("--rate must be within 1..50")

    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = None
    try:
        node = MirrorSender(args.amplitude, args.rate)
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        log("stopped")


if __name__ == "__main__":
    main()
