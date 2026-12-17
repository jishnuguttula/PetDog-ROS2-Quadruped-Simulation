#!/usr/bin/env python3
"""
Gazebo (Spot model) -> CHAMP joint mapping and servo-angle conversion for PET_DOG.

Pure Python, standard library only. This module deliberately does NOT import
rclpy or adafruit_servokit, so importing it can never move a servo.

Conversion chain (per joint):
    sim rad  --sim_to_hw_rad-->  CHAMP rad  --hw_rad_to_servo_deg-->  servo deg

    hw_rad    = JOINT_NEUTRAL_RAD[hw] + amplitude * (sim_rad - SIM_STAND_RAD[sim])
    servo_deg = OFFSET_DEG[hw] + DIR[hw] * degrees(hw_rad - JOINT_NEUTRAL_RAD[hw])

The second formula is copied from all_legs_servo_driver.py (callback), so the
servo angles reported here are exactly what that driver would compute before
its 20-160 deg clamp. With this chain the Gazebo stand pose lands exactly on
each servo's existing offset.

Servo parameters (channels, offsets, directions, neutrals, limits, blocked
channels) are NOT defined here. They are loaded from the central
petdog_servo_config.json through petdog_servo_config.py, the same loader and
validator the hardware driver uses. Path: $PETDOG_SERVO_CONFIG, default
hardware/pi/petdog_servo_config.json in this repository.
"""

import ast
import importlib.util
import math
import os

_REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
DEFAULT_SERVO_CONFIG = os.path.join(_REPO_ROOT, "hardware", "pi", "petdog_servo_config.json")
SERVO_CONFIG_PATH = os.path.expanduser(os.environ.get("PETDOG_SERVO_CONFIG",
                                                      DEFAULT_SERVO_CONFIG))


def _load_config_module(config_path):
    """Import petdog_servo_config.py from the directory that holds the JSON."""
    module_path = os.path.join(os.path.dirname(config_path), "petdog_servo_config.py")
    if not os.path.isfile(module_path):
        raise ImportError(f"petdog_servo_config.py not found next to {config_path}")
    spec = importlib.util.spec_from_file_location("petdog_servo_config", module_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


psc = _load_config_module(SERVO_CONFIG_PATH)
CONFIG = psc.load_config(SERVO_CONFIG_PATH)   # raises psc.ConfigError if unsafe

# ---------------------------------------------------------------------------
# Gazebo joints, in the column order of petdog_walk_angles.csv
# (extract_petdog_angles.py JOINTS list).
# ---------------------------------------------------------------------------
SIM_JOINTS = [
    "front_left_hip_x", "front_left_hip_y", "front_left_knee",
    "front_right_hip_x", "front_right_hip_y", "front_right_knee",
    "rear_left_hip_x", "rear_left_hip_y", "rear_left_knee",
    "rear_right_hip_x", "rear_right_hip_y", "rear_right_knee",
]

# ---------------------------------------------------------------------------
# Gazebo -> CHAMP mapping (verified in Phase 2A Task 1: same parent/child
# links, same axes, sign +1). Taken from the central config, whose validator
# enforces exactly this verified mapping.
# ---------------------------------------------------------------------------
SIM_TO_HW = {sim: hw for hw, sim in CONFIG.sim_joint.items()}
if set(SIM_TO_HW) != set(SIM_JOINTS):
    raise psc.ConfigError("config sim_joint names do not match the CSV joint columns")

HW_JOINTS = [SIM_TO_HW[j] for j in SIM_JOINTS]

# ---------------------------------------------------------------------------
# Servo parameters from the central config (shared with the driver).
# ---------------------------------------------------------------------------
CHANNELS = dict(CONFIG.channels)
OFFSET_DEG = dict(CONFIG.offset_deg)
JOINT_NEUTRAL_RAD = dict(CONFIG.neutral_rad)
DIR = dict(CONFIG.dir)
MIN_DEG = dict(CONFIG.min_deg)
MAX_DEG = dict(CONFIG.max_deg)

# ---------------------------------------------------------------------------
# Gazebo stand pose (reference for re-centring).
# Recovered from CHAMP source at zero velocity: body_controller.poseCommand()
# places each foot at nominal_height 0.48 m below the hip, shifted by
# com_x_translation -0.05 m; trajectory_planner.generate() returns unchanged
# when step_length == 0; kinematics::inverse() with the Spot model.urdf leg
# geometry and knee_orientation ">>" gives the angles below (same for all
# four legs). This is the commanded pose; Gazebo gravity sag is not included.
# ---------------------------------------------------------------------------
_STAND_PART = {"hip_x": 0.0, "hip_y": 1.05473044, "knee": -1.67952334}
SIM_STAND_RAD = {j: _STAND_PART[j.split("_", 2)[2]] for j in SIM_JOINTS}

# ---------------------------------------------------------------------------
# Channels disabled in the central config (never driven while disabled).
# ---------------------------------------------------------------------------
BLOCKED_CHANNELS = dict(CONFIG.blocked_channels)   # config-disabled channels (none in Phase 2D)

STATUS_OK = "OK"
STATUS_CLIP = "CLIP"
STATUS_BLOCKED = "BLOCKED"


def is_blocked(hw_joint):
    return CHANNELS[hw_joint] in BLOCKED_CHANNELS


def sim_to_hw_rad(sim_joint, rad, amplitude=1.0):
    """Re-centre a Gazebo angle on the Gazebo stand pose, then on the CHAMP neutral."""
    hw = SIM_TO_HW[sim_joint]
    return JOINT_NEUTRAL_RAD[hw] + amplitude * (rad - SIM_STAND_RAD[sim_joint])


def hw_rad_to_servo_deg(hw_joint, rad):
    """Driver formula, unclamped (so out-of-range values stay visible)."""
    delta_deg = (rad - JOINT_NEUTRAL_RAD[hw_joint]) * 180.0 / math.pi
    return OFFSET_DEG[hw_joint] + DIR[hw_joint] * delta_deg


def clamp_deg(hw_joint, servo_deg):
    return max(MIN_DEG[hw_joint], min(MAX_DEG[hw_joint], servo_deg))


def classify(hw_joint, servo_deg):
    if is_blocked(hw_joint):
        return STATUS_BLOCKED
    if servo_deg < MIN_DEG[hw_joint] or servo_deg > MAX_DEG[hw_joint]:
        return STATUS_CLIP
    return STATUS_OK


def convert_frame(sim_positions, amplitude=1.0):
    """
    sim_positions: {sim_joint: rad} for all 12 joints.
    Returns a list (in SIM_JOINTS order) of dicts with the full conversion.
    Config-disabled joints are reported with status BLOCKED; they are never cleared.
    """
    out = []
    for sim in SIM_JOINTS:
        hw = SIM_TO_HW[sim]
        hw_rad = sim_to_hw_rad(sim, sim_positions[sim], amplitude)
        raw = hw_rad_to_servo_deg(hw, hw_rad)
        out.append({
            "sim_joint": sim,
            "hw_joint": hw,
            "channel": CHANNELS[hw],
            "hw_rad": hw_rad,
            "servo_deg_raw": raw,
            "servo_deg_clamped": clamp_deg(hw, raw),
            "out_of_range": raw < MIN_DEG[hw] or raw > MAX_DEG[hw],
            "status": classify(hw, raw),
        })
    return out


# ---------------------------------------------------------------------------
# Read-only single-source check against the real driver source.
# The driver is parsed with ast; it is never imported or executed.
# ---------------------------------------------------------------------------
_PARAM_ATTRS = {"channels", "offset_deg", "dir", "joint_neutral_rad", "min_deg", "max_deg"}


def _self_attr(node):
    if (isinstance(node, ast.Attribute) and isinstance(node.value, ast.Name)
            and node.value.id == "self"):
        return node.attr
    return None


def driver_config_path(driver_path):
    """The config file the driver will load (same resolution as petdog_servo_config)."""
    env = os.environ.get(psc.ENV_VAR)
    if env:
        return os.path.expanduser(env)
    return os.path.join(os.path.dirname(os.path.abspath(driver_path)), psc.DEFAULT_CONFIG_NAME)


def check_against_driver(path):
    """
    Verify that the driver and this module share one configuration.
    Returns a list of human-readable problems (empty list = single source OK):
      * the driver must import petdog_servo_config and call load_config();
      * the driver must not hard-code any servo parameter dictionary;
      * the config file the driver loads must be the one loaded here.
    """
    with open(path, "r") as f:
        tree = ast.parse(f.read(), filename=path)

    problems = []
    imports_psc = any(
        (isinstance(n, ast.Import) and any(a.name == "petdog_servo_config" for a in n.names))
        or (isinstance(n, ast.ImportFrom) and n.module == "petdog_servo_config")
        for n in ast.walk(tree))
    calls_load = any(
        isinstance(n, ast.Call) and isinstance(n.func, (ast.Attribute, ast.Name))
        and getattr(n.func, "attr", getattr(n.func, "id", None)) == "load_config"
        for n in ast.walk(tree))
    if not imports_psc:
        problems.append("driver does not import petdog_servo_config")
    if not calls_load:
        problems.append("driver does not call load_config()")

    for n in ast.walk(tree):
        if not isinstance(n, ast.Assign):
            continue
        for target in n.targets:
            name = _self_attr(target)
            if name is None and isinstance(target, ast.Subscript):
                name = _self_attr(target.value)
            if name in _PARAM_ATTRS:
                problems.append(f"driver hard-codes self.{name} (line {n.lineno})")

    drv_cfg = driver_config_path(path)
    if not os.path.isfile(drv_cfg):
        problems.append(f"driver config not found: {drv_cfg}")
    elif not os.path.samefile(drv_cfg, CONFIG.path):
        problems.append(f"driver loads {drv_cfg} but this module loads {CONFIG.path}")
    return problems
