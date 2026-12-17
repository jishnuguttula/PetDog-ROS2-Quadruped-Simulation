#!/usr/bin/env bash
# PET_DOG sim -> robot mirror launcher (new file, 2026-12-11). Run on the LAPTOP.
#
#   ./petdog_mirror.sh test      Gazebo joints -> Pi, Pi only PRINTS (no servo can move)
#   ./petdog_mirror.sh live      Gazebo joints -> Pi -> /petdog/servo_cmd -> servo driver
#   ./petdog_mirror.sh driver    start the servo driver alone on the Pi (no gait script)
#   ./petdog_mirror.sh driver-fast  same, with petdog_servo_config_mirror.json (faster smoothing)
#   ./petdog_mirror.sh stop      normal stop of the driver (ramp to 90 deg, PWM off)
#   ./petdog_mirror.sh estop     emergency stop (PWM off at once)
#
# Options (environment): PETDOG_PI=user@host of the Pi (required)
#                        PETDOG_PI_DIR=folder on the Pi holding hardware/pi/* (default ~/petdog_hw)
#                        AMPLITUDE=0..1 (default 0.5)   RATE=Hz (default 20)
#
# Order for a live run (robot ON ITS STAND, servo power on):
#   1. Gazebo running + robot spawned (see README.md)
#   2. terminal A: ./petdog_mirror.sh driver     (wait for "state -> RUNNING", ~15 s)
#   3. terminal B: ./petdog_mirror.sh live       (Ctrl+C ends the mirror; driver holds)
#   4. terminal C: teleop_twist_keyboard          (drives the sim, the robot follows)
#   5. ./petdog_mirror.sh stop                   (or estop)
set -euo pipefail

PI="${PETDOG_PI:?set PETDOG_PI=user@host of the Raspberry Pi}"
PI_DIR="${PETDOG_PI_DIR:-~/petdog_hw}"
AMPLITUDE="${AMPLITUDE:-0.5}"
RATE="${RATE:-20}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$HERE/../.." && pwd)"
PI_ROS="source /opt/ros/humble/setup.bash && cd $PI_DIR"

sender() {
  set +u   # ROS setup scripts reference unset variables
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  # shellcheck disable=SC1091
  source "$WS/install/setup.bash"
  set -u
  python3 -u "$HERE/petdog_mirror_sender.py" --amplitude "$AMPLITUDE" --rate "$RATE"
}

case "${1:-}" in
  test)
    echo "[mirror] TEST: Pi prints frames only (Ctrl+C to end)" >&2
    sender | ssh -o BatchMode=yes "$PI" "$PI_ROS && python3 -u petdog_mirror_receiver.py --dry-run"
    ;;
  live)
    echo "[mirror] LIVE: robot must be ON ITS STAND. Ctrl+C ends the mirror (driver holds position)." >&2
    sender | ssh -o BatchMode=yes "$PI" "$PI_ROS && python3 -u petdog_mirror_receiver.py"
    ;;
  driver)
    echo "[mirror] starting servo driver on $PI (robot must be ON ITS STAND)" >&2
    ssh -t "$PI" "$PI_ROS && python3 all_legs_servo_driver.py --ros-args -p robot_on_stand:=true"
    ;;
  driver-fast)
    # Same driver, same calibration and limits; loads petdog_servo_config_mirror.json,
    # whose only difference is faster smoothing so CHAMP's quicker steps are visible.
    echo "[mirror] starting servo driver (mirror smoothing) on $PI (robot must be ON ITS STAND)" >&2
    ssh -t "$PI" "$PI_ROS && PETDOG_SERVO_CONFIG=petdog_servo_config_mirror.json python3 all_legs_servo_driver.py --ros-args -p robot_on_stand:=true"
    ;;
  stop)
    ssh "$PI" "$PI_ROS && ros2 topic pub --once /petdog/shutdown std_msgs/msg/Bool '{data: true}'"
    ;;
  estop)
    ssh "$PI" "$PI_ROS && ros2 topic pub --once /petdog/estop std_msgs/msg/Bool '{data: true}'"
    ;;
  *)
    sed -n '2,20p' "$0"; exit 1 ;;
esac
