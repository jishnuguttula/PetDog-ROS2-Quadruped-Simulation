#!/usr/bin/env python3
"""
PET_DOG central servo configuration: loader and validator.

Standard library only. Importing this module never touches ROS or hardware.
Both all_legs_servo_driver.py and petdog_joint_map.py load the servo
parameters through load_config(), so there is exactly one set of values
(petdog_servo_config.json) and one set of validation rules (this file).

Config path resolution:
    1. explicit path argument
    2. environment variable PETDOG_SERVO_CONFIG
    3. petdog_servo_config.json next to this file

Command line (read-only):
    python3 petdog_servo_config.py --check [path]
"""

import json
import math
import os
import sys

DEFAULT_CONFIG_NAME = "petdog_servo_config.json"
ENV_VAR = "PETDOG_SERVO_CONFIG"

# Phase 2D (2026-11-21): the temporary hard-coded block on CH5, CH9 and CH11
# (REQUIRED_BLOCKED_CHANNELS) was removed at the owner's request. Any channel
# can still be disabled through the config ("enabled": false + blocked_reason).

# Absolute servo window. No per-joint limit may extend beyond it.
HARD_MIN_DEG = 20.0
HARD_MAX_DEG = 160.0

# Verified Gazebo (Spot) -> CHAMP joint mapping (Phase 2A Task 1).
_LEGS = {"lf": "front_left", "rf": "front_right", "lh": "rear_left", "rh": "rear_right"}
_PARTS = {"hip_joint": "hip_x", "upper_leg_joint": "hip_y", "lower_leg_joint": "knee"}
EXPECTED_SIM_JOINT = {
    f"{hw_leg}_{hw_part}": f"{sim_leg}_{sim_part}"
    for hw_leg, sim_leg in _LEGS.items()
    for hw_part, sim_part in _PARTS.items()
}

_JOINT_KEYS = {
    "joint", "sim_joint", "channel", "offset_deg", "dir", "neutral_rad",
    "mount_ref_rad", "min_deg", "max_deg", "enabled", "blocked_reason",
}
_OPTIONAL_JOINT_KEYS = {"offset_source", "dir_status"}   # documentation only

# Phase 2E: every offset must be DERIVED from the physical reference pose:
#     offset_deg = physical_reference.servo_deg + dir * degrees(neutral_rad - mount_ref_rad)
OFFSET_CONSISTENCY_TOL_DEG = 0.001
_PHYS_REF_KEYS = {"name", "confirmed", "description", "servo_deg", "pulse_us", "method"}


def derived_offset_deg(servo_deg, direction, neutral_rad, mount_ref_rad):
    """Servo command at the CHAMP neutral pose for a servo mounted at mount_ref_rad."""
    return servo_deg + direction * math.degrees(neutral_rad - mount_ref_rad)


class ConfigError(Exception):
    """Raised when the configuration is missing, malformed or unsafe."""

    def __init__(self, errors):
        if isinstance(errors, str):
            errors = [errors]
        self.errors = list(errors)
        super().__init__("invalid servo configuration:\n  " + "\n  ".join(self.errors))


class ServoConfig:
    """Validated, read-only view of the configuration (dicts keyed by CHAMP joint name)."""

    def __init__(self, raw, path):
        self.path = path
        self.raw = raw
        joints = raw["joints"]
        self.joints = [j["joint"] for j in joints]
        self.channels = {j["joint"]: int(j["channel"]) for j in joints}
        self.sim_joint = {j["joint"]: j["sim_joint"] for j in joints}
        self.offset_deg = {j["joint"]: float(j["offset_deg"]) for j in joints}
        self.dir = {j["joint"]: float(j["dir"]) for j in joints}
        self.neutral_rad = {j["joint"]: float(j["neutral_rad"]) for j in joints}
        self.mount_ref_rad = {j["joint"]: float(j["mount_ref_rad"]) for j in joints}
        self.reference_servo_deg = float(raw["physical_reference"]["servo_deg"])
        self.min_deg = {j["joint"]: float(j["min_deg"]) for j in joints}
        self.max_deg = {j["joint"]: float(j["max_deg"]) for j in joints}
        self.enabled = {j["joint"]: bool(j["enabled"]) for j in joints}
        self.blocked_reason = {j["joint"]: j["blocked_reason"] for j in joints}
        self.pca9685_channels = int(raw["pca9685_channels"])
        self.command_topic = raw["command_topic"]
        self.offset_margin_deg = float(raw["safety"]["offset_margin_deg"])
        self.smoothing = {k: float(v) for k, v in raw["smoothing"].items()}

    @property
    def enabled_joints(self):
        return [j for j in self.joints if self.enabled[j]]

    @property
    def blocked_channels(self):
        """{channel: reason} for every disabled joint."""
        return {self.channels[j]: self.blocked_reason[j]
                for j in self.joints if not self.enabled[j]}


def default_config_path():
    env = os.environ.get(ENV_VAR)
    if env:
        return os.path.expanduser(env)
    return os.path.join(os.path.dirname(os.path.abspath(__file__)), DEFAULT_CONFIG_NAME)


def _reject_duplicate_keys(pairs):
    seen = {}
    for key, value in pairs:
        if key in seen:
            raise ConfigError(f"duplicate key in JSON: {key!r}")
        seen[key] = value
    return seen


def _is_number(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def validate(raw):
    """Return a list of human-readable errors (empty list = valid and safe)."""
    errors = []
    if not isinstance(raw, dict):
        return ["top level must be a JSON object"]

    for key in ("schema_version", "pca9685_channels", "command_topic", "safety",
                "smoothing", "physical_reference", "joints"):
        if key not in raw:
            errors.append(f"missing top-level key {key!r}")
    if errors:
        return errors

    ref = raw["physical_reference"]
    ref_servo = None
    if not isinstance(ref, dict):
        errors.append("physical_reference must be an object")
    else:
        missing_ref = _PHYS_REF_KEYS - set(ref)
        if missing_ref:
            errors.append(f"physical_reference: missing keys {sorted(missing_ref)}")
        ref_servo = ref.get("servo_deg")
        if not _is_number(ref_servo) or not HARD_MIN_DEG <= ref_servo <= HARD_MAX_DEG:
            errors.append(f"physical_reference.servo_deg must be a number in "
                          f"{HARD_MIN_DEG}-{HARD_MAX_DEG}, got {ref_servo!r}")
            ref_servo = None
        pulse = ref.get("pulse_us")
        if not _is_number(pulse) or not 1000 <= pulse <= 2000:
            errors.append(f"physical_reference.pulse_us must be a number in 1000-2000, got {pulse!r}")

    if raw["schema_version"] != 1:
        errors.append(f"unsupported schema_version {raw['schema_version']!r} (expected 1)")

    n_ch = raw["pca9685_channels"]
    if not isinstance(n_ch, int) or isinstance(n_ch, bool) or n_ch != 16:
        errors.append(f"pca9685_channels must be 16, got {n_ch!r}")
        n_ch = 16

    topic = raw["command_topic"]
    if not isinstance(topic, str) or not topic.startswith("/") or topic == "/joint_states":
        errors.append(f"command_topic must be an absolute topic other than /joint_states, got {topic!r}")

    safety = raw["safety"]
    margin = None
    if not isinstance(safety, dict):
        errors.append("safety must be an object")
    else:
        if safety.get("hard_min_deg") != HARD_MIN_DEG or safety.get("hard_max_deg") != HARD_MAX_DEG:
            errors.append(f"safety hard limits must be {HARD_MIN_DEG}-{HARD_MAX_DEG} deg "
                          f"(got {safety.get('hard_min_deg')!r}-{safety.get('hard_max_deg')!r})")
        margin = safety.get("offset_margin_deg")
        if not _is_number(margin) or margin < 20.0:
            errors.append(f"safety.offset_margin_deg must be a number >= 20, got {margin!r}")
            margin = None

    smoothing = raw["smoothing"]
    if not isinstance(smoothing, dict):
        errors.append("smoothing must be an object")
    else:
        for key, lo, hi in (("deadband_deg", 0.0, 10.0), ("max_update_hz", 1.0, 50.0),
                            ("alpha", 0.001, 1.0)):
            v = smoothing.get(key)
            if not _is_number(v) or not lo <= v <= hi:
                errors.append(f"smoothing.{key} must be a number in [{lo}, {hi}], got {v!r}")

    joints = raw["joints"]
    if not isinstance(joints, list):
        return errors + ["joints must be a list"]
    if len(joints) != 12:
        errors.append(f"expected exactly 12 joints, got {len(joints)}")

    names, channels = [], []
    for i, j in enumerate(joints):
        tag = f"joints[{i}]"
        if not isinstance(j, dict):
            errors.append(f"{tag}: must be an object")
            continue
        missing = _JOINT_KEYS - set(j)
        extra = set(j) - _JOINT_KEYS - _OPTIONAL_JOINT_KEYS
        if missing:
            errors.append(f"{tag}: missing keys {sorted(missing)}")
            continue
        if extra:
            errors.append(f"{tag}: unknown keys {sorted(extra)}")
        for k in _OPTIONAL_JOINT_KEYS:
            if k in j and not isinstance(j[k], str):
                errors.append(f"{tag}: {k} must be a string")

        name = j["joint"]
        tag = f"{name} " if isinstance(name, str) else tag
        if name not in EXPECTED_SIM_JOINT:
            errors.append(f"{tag}: unknown joint name {name!r}")
        else:
            names.append(name)
            if j["sim_joint"] != EXPECTED_SIM_JOINT[name]:
                errors.append(f"{tag}: sim_joint {j['sim_joint']!r} does not match verified "
                              f"mapping {EXPECTED_SIM_JOINT[name]!r}")

        ch = j["channel"]
        if not isinstance(ch, int) or isinstance(ch, bool) or not 0 <= ch < n_ch:
            errors.append(f"{tag}: channel must be an integer in 0..{n_ch - 1}, got {ch!r}")
            ch = None
        else:
            channels.append(ch)

        if j["dir"] not in (1, -1) or isinstance(j["dir"], bool):
            errors.append(f"{tag}: dir must be +1 or -1, got {j['dir']!r}")
        if not _is_number(j["neutral_rad"]) or abs(j["neutral_rad"]) > math.pi:
            errors.append(f"{tag}: neutral_rad must be a finite number within +/-pi, "
                          f"got {j['neutral_rad']!r}")

        lo, hi = j["min_deg"], j["max_deg"]
        limits_ok = _is_number(lo) and _is_number(hi) and HARD_MIN_DEG <= lo < hi <= HARD_MAX_DEG
        if not limits_ok:
            errors.append(f"{tag}: limits must satisfy {HARD_MIN_DEG} <= min_deg < max_deg <= "
                          f"{HARD_MAX_DEG}, got {lo!r}..{hi!r}")

        off = j["offset_deg"]
        if not _is_number(off):
            errors.append(f"{tag}: offset_deg must be a finite number, got {off!r}")

        mref = j["mount_ref_rad"]
        if not _is_number(mref) or abs(mref) > math.pi:
            errors.append(f"{tag}: mount_ref_rad must be a finite number within +/-pi, got {mref!r}")
        elif (ref_servo is not None and _is_number(off) and _is_number(j["neutral_rad"])
              and j["dir"] in (1, -1) and not isinstance(j["dir"], bool)):
            expected = derived_offset_deg(ref_servo, j["dir"], j["neutral_rad"], mref)
            if abs(off - expected) > OFFSET_CONSISTENCY_TOL_DEG:
                errors.append(f"{tag}: offset {off} deg not consistent with physical reference "
                              f"(servo_deg + dir*deg(neutral - mount_ref) = {expected:.4f} deg)")

        enabled = j["enabled"]
        reason = j["blocked_reason"]
        if not isinstance(enabled, bool):
            errors.append(f"{tag}: enabled must be true or false, got {enabled!r}")
            continue

        if enabled:
            if reason is not None:
                errors.append(f"{tag}: enabled joint must have blocked_reason null")
            if limits_ok and margin is not None and _is_number(off):
                if not lo + margin <= off <= hi - margin:
                    errors.append(f"{tag}: unsafe offset {off} deg for enabled CH{ch}; must be "
                                  f"within [{lo + margin}, {hi - margin}] deg")
        else:
            if not isinstance(reason, str) or not reason.strip():
                errors.append(f"{tag}: blocked joint needs a non-empty blocked_reason")

    dup_names = sorted({n for n in names if names.count(n) > 1})
    if dup_names:
        errors.append(f"duplicate joint names: {dup_names}")
    elif len(names) == 12 and set(names) != set(EXPECTED_SIM_JOINT):
        errors.append("joint set does not match the 12 expected CHAMP joints")
    dup_ch = sorted({c for c in channels if channels.count(c) > 1})
    if dup_ch:
        errors.append(f"duplicate channels: {dup_ch}")
    return errors


def load_config(path=None):
    """Load, validate and return a ServoConfig. Raises ConfigError on any problem."""
    path = os.path.expanduser(path) if path else default_config_path()
    if not os.path.isfile(path):
        raise ConfigError(f"config file not found: {path}")
    try:
        with open(path, "r") as f:
            raw = json.load(f, object_pairs_hook=_reject_duplicate_keys)
    except ConfigError:
        raise
    except (OSError, ValueError) as e:
        raise ConfigError(f"cannot read {path}: {e}")
    errors = validate(raw)
    if errors:
        raise ConfigError(errors)
    return ServoConfig(raw, path)


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if not argv or argv[0] != "--check":
        print("usage: petdog_servo_config.py --check [path]", file=sys.stderr)
        return 2
    path = argv[1] if len(argv) > 1 else None
    try:
        cfg = load_config(path)
    except ConfigError as e:
        print(f"FAIL: {e}", file=sys.stderr)
        return 1
    print(f"OK: {cfg.path}")
    if cfg.raw.get("calibration_status"):
        print(f"CALIBRATION STATUS: {cfg.raw['calibration_status']}")
    ref = cfg.raw["physical_reference"]
    print(f"PHYSICAL REFERENCE: {ref['name']} ({ref['description']}); servo {ref['servo_deg']} deg "
          f"= {ref['pulse_us']} us")
    print(f"{'ch':>3} {'joint':20s} {'offset':>8} {'dir':>3} {'neutral':>7} {'mount_ref':>9} "
          f"{'limits':>9} {'margin':>7}  status")
    m = cfg.offset_margin_deg
    for j in sorted(cfg.joints, key=lambda x: cfg.channels[x]):
        status = "enabled" if cfg.enabled[j] else f"BLOCKED: {cfg.blocked_reason[j]}"
        margin = min(cfg.offset_deg[j] - (cfg.min_deg[j] + m), (cfg.max_deg[j] - m) - cfg.offset_deg[j])
        flag = "  <-- LOW MARGIN" if margin < 1.0 else ""
        print(f"{cfg.channels[j]:3d} {j:20s} {cfg.offset_deg[j]:8.4f} {int(cfg.dir[j]):+3d} "
              f"{cfg.neutral_rad[j]:7.2f} {cfg.mount_ref_rad[j]:9.6f} "
              f"{cfg.min_deg[j]:4.0f}-{cfg.max_deg[j]:<4.0f} {margin:7.4f}  {status}{flag}")
    print("directions: " + ("PROVISIONAL (not physically verified)"
                            if any("PROVISIONAL" in str(jj.get("dir_status", "PROVISIONAL"))
                                   for jj in cfg.raw["joints"]) else "verified"))
    print(f"command topic: {cfg.command_topic}")
    return 0


if __name__ == "__main__":
    sys.dont_write_bytecode = True
    sys.exit(main())
