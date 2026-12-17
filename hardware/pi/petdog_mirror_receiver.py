#!/usr/bin/env python3
"""
PET_DOG sim -> robot mirror, PI SIDE (new file, 2026-12-11).

Reads JSON lines from stdin (sent by petdog_mirror_sender.py on the laptop,
through SSH) and publishes them as sensor_msgs/JointState on
/petdog/servo_cmd for all_legs_servo_driver.py, which still applies every
calibration, limit, smoothing and speed cap.

Modes:
  --dry-run   print what would be published; NO publisher is created, so the
              servo driver can never receive anything from this process.
  (default)   publish on /petdog/servo_cmd.

Safety:
  * No hardware libraries are imported; refuses to run if one is loaded.
  * Every line must carry exactly the 12 expected joint names, each once, with
    finite values within +/-pi rad; anything else is dropped, never partly sent.
  * End of input (Ctrl+C on the laptop, SSH lost) -> the process exits and its
    publisher disappears; the driver then reports "no publisher, holding position".
  * Never publishes on /joint_states.

Python 3.10 compatible (Pi, ROS 2 Humble).
"""
import argparse
import json
import math
import sys
import time

COMMAND_TOPIC = "/petdog/servo_cmd"
EXPECTED = {
    "lf_hip_joint", "lf_upper_leg_joint", "lf_lower_leg_joint",
    "rf_hip_joint", "rf_upper_leg_joint", "rf_lower_leg_joint",
    "lh_hip_joint", "lh_upper_leg_joint", "lh_lower_leg_joint",
    "rh_hip_joint", "rh_upper_leg_joint", "rh_lower_leg_joint",
}
HARDWARE_MODULES = frozenset({"adafruit_servokit", "adafruit_pca9685", "adafruit_motor",
                              "board", "busio", "smbus", "smbus2"})


def log(msg):
    print(f"[mirror_receiver] {msg}", file=sys.stderr, flush=True)


def parse(line):
    """Return (names, positions) or raise ValueError."""
    data = json.loads(line)
    names = data["names"]
    pos = data["pos"]
    if not isinstance(names, list) or not isinstance(pos, list) or len(names) != len(pos):
        raise ValueError("names/pos malformed")
    if len(names) != len(EXPECTED) or set(names) != EXPECTED:
        raise ValueError(f"joint set mismatch: {sorted(set(names) ^ EXPECTED)}")
    out = []
    for p in pos:
        v = float(p)
        if not math.isfinite(v) or abs(v) > math.pi:
            raise ValueError(f"bad value {p!r}")
        out.append(v)
    return [str(n) for n in names], out, data.get("seq")


def main():
    ap = argparse.ArgumentParser(description="PET_DOG mirror receiver (Pi side)")
    ap.add_argument("--dry-run", action="store_true",
                    help="print only; never create a publisher")
    args = ap.parse_args()

    loaded = HARDWARE_MODULES & set(sys.modules)
    if loaded:
        log(f"refusing to run: hardware modules loaded {sorted(loaded)}")
        sys.exit(2)

    node = pub = None
    JointState = None
    if not args.dry_run:
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import JointState
        rclpy.init()
        node = Node("petdog_mirror_receiver")
        pub = node.create_publisher(JointState, COMMAND_TOPIC, 10)
        log(f"publishing on {COMMAND_TOPIC}")
    else:
        log("DRY RUN: printing only, nothing is published")

    received = dropped = 0
    t0 = time.monotonic()
    try:
        for line in sys.stdin:
            line = line.strip()
            if not line:
                continue
            try:
                names, pos, seq = parse(line)
            except (ValueError, KeyError, TypeError) as e:
                dropped += 1
                if dropped % 50 == 1:
                    log(f"dropped bad line ({e}); {dropped} so far")
                continue
            received += 1
            if args.dry_run:
                if received <= 3 or received % 20 == 0:
                    summary = " ".join(f"{n.replace('_joint', '')}={p:+.3f}"
                                       for n, p in zip(names, pos))
                    rate = received / max(time.monotonic() - t0, 1e-6)
                    print(f"#{seq} ({rate:.1f}/s) {summary}", flush=True)
                continue
            msg = JointState()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.name = names
            msg.position = pos
            pub.publish(msg)
            if received == 1 or received % 200 == 0:
                log(f"published {received} frames ({dropped} dropped)")
    except KeyboardInterrupt:
        pass
    finally:
        log(f"input ended: {received} frames received, {dropped} dropped; exiting "
            f"(driver will hold position)")
        if node is not None:
            node.destroy_node()
            import rclpy
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    main()
