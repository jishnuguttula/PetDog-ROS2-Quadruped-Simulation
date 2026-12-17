#!/usr/bin/env python3
"""
PET_DOG all-leg servo driver (Phase 2F: ramped startup / shutdown, latched e-stop).

All servo parameters come from petdog_servo_config.json via
petdog_servo_config.py (loaded and validated BEFORE any hardware object is
created). Offsets are DERIVED from the confirmed October 2026 physical
reference pose (Pose B: servo 90 deg, thigh vertical, shank horizontal).
Directions are PROVISIONAL. Previous versions: *.bak_phase2b/2c/2d/2f_20261121.

!!! THE ROBOT MUST BE MECHANICALLY SUPPORTED (on a stand, feet clear, legs free)
!!! FOR THE WHOLE SESSION: before power-up, during startup, while running,
!!! during shutdown and after any emergency stop. These servos have no brakes
!!! and no position feedback: with PWM off a joint has NO holding torque and
!!! will fall under gravity. PWM-off is the safe electrical state, not a safe
!!! mechanical state. Start with:  robot_on_stand:=true

STATE MACHINE
  INIT            config valid, single-instance lock, robot_on_stand:=true,
                  reference pulse consistent, command topic != /joint_states.
                  No hardware object exists and nothing is written until all
                  of these pass. Then the PCA9685 is initialised and EVERY
                  configured channel gets a full-OFF write with read-back
                  (clears any PWM left by an unclean previous exit). If any
                  channel fails to verify, no servo is enabled, no angle is
                  written, and startup is refused (cleanup + EXIT_STARTUP).
  REFERENCE_HOLD  enabled servos switched on ONE AT A TIME at the 90 deg
                  assembly reference (Pose B), 0.3 s apart, then held 1 s.
  RAMP_TO_NEUTRAL all joints move together, linearly, 90 deg -> offset
                  (CHAMP neutral), <= 5 deg/s at 50 Hz (<= 0.1 deg per update).
  SETTLE          offsets held 1 s.
  RUNNING         commands on /petdog/servo_cmd accepted (exactly one
                  publisher), smoothed, clamped, and limited to 60 deg/s.
  SHUTDOWN_RAMP   normal stop (publish true on /petdog/shutdown): all joints
                  ramp back to the 90 deg reference at <= 5 deg/s, then
  PWM_OFF         every channel switched off (single-byte full-OFF write,
                  read back to verify), then
  OFF             done.  Joints are limp from PWM_OFF on.  If any channel
                  failed to verify OFF, the failed channels are logged and
                  the process exits EXIT_OFF_UNVERIFIED (6), not 0.
  ESTOP           latched, from any state: immediate full-OFF on every
                  channel, no ramp. Triggers: Ctrl+C, SIGTERM, SIGHUP, true
                  on /petdog/estop, any exception, or loss of the main loop.
                  Only a restart clears it.  Joints are limp immediately.
  Commands received before RUNNING or after it are ignored.

SIGNALS (SIGINT, SIGTERM, SIGHUP; see _StopSignals)
  1st signal      only recorded; the main loop turns it into an e-stop on its
                  next pass (<= one spin, 0.1 s). No exception is ever thrown
                  into running code, so no cleanup can be cut short by it.
  later signals   ignored once any stop / cleanup has begun.  If the main loop
                  has NOT reacted yet (hung), the 2nd signal escalates: the
                  handler switches every channel OFF itself, then raises once
                  to abort the hung code.  After that nothing ever raises again.
  OFF passes      SIGINT/SIGTERM/SIGHUP are additionally set to SIG_IGN.

OFF PASS (emergency stop and normal shutdown)
  phase 1: full-OFF write on all channels (fastest path to all-limp),
  phase 2: read back every channel, then one retry (write + read) of any
  channel not verified.  A failure never stops the pass.

WRITE PATHS (the only places the PCA9685 is written)
  Pca9685Bank.__init__  chip reset + 50 Hz (chip-wide, once)
  Pca9685Bank.set_angle angle on one channel   <- called only by _write()
  Pca9685Bank.off       full-OFF + read-back    <- called only by _off_channel()
  Pca9685Bank.write_off full-OFF on one channel <- _off_write(), _bank_emergency_off()
  Pca9685Bank.read_off  read-back (no write)    <- _off_verify(), _bank_emergency_off()
PWM settings reproduce Adafruit ServoKit defaults exactly (50 Hz, 25 MHz
reference clock, 750-2250 us over 180 deg), i.e. the method used to set the
assembly reference (90 deg = 1500 us).
"""
import fcntl
import math
import os
import signal
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import petdog_servo_config as psc  # noqa: E402  (stdlib only, no hardware)

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402

LOCK_PATH = os.environ.get("PETDOG_SERVO_LOCK", "/tmp/petdog_servo_driver.lock")
SHARED_TOPIC = "/joint_states"
ESTOP_TOPIC = "/petdog/estop"
SHUTDOWN_TOPIC = "/petdog/shutdown"
PUBLISHER_CHECK_PERIOD_S = 0.5
I2C_ADDRESS = 0x40

# ---- PWM: identical to Adafruit ServoKit defaults (assembly reference method)
PWM_FREQUENCY_HZ = 50
REFERENCE_CLOCK_HZ = 25_000_000
MIN_PULSE_US = 750
MAX_PULSE_US = 2250
ACTUATION_RANGE_DEG = 180
FULL_BIT = 0x10                        # bit 4 of LEDn_OFF_H = full OFF

# ---- I2C bus-lock handling and OFF retries
I2C_LOCK_WAIT_S = 0.05                 # then a stale (process-local) bus lock is reclaimed
OFF_RETRIES = 1                        # extra write+read attempts per unverified channel

# ---- startup / shutdown sequence (owner-approved)
UPDATE_HZ = 50.0
STAGGER_S = 0.3
REFERENCE_HOLD_S = 1.0
RAMP_RATE_DEG_S = 5.0
SETTLE_S = 1.0
RUNNING_MAX_SPEED_DEG_S = 60.0
SPEED_DT_CAP_S = 0.1                   # so a long idle gap never permits a big jump

EXIT_CONFIG = 2
EXIT_LOCKED = 3
EXIT_STARTUP = 4                       # refused before / during hardware start
EXIT_TOPIC = EXIT_STARTUP
EXIT_ESTOP = 5                         # ended in emergency stop
EXIT_OFF_UNVERIFIED = 6                # normal shutdown, but >= 1 channel not verified OFF

INIT = "INIT"
REFERENCE_HOLD = "REFERENCE_HOLD"
RAMP_TO_NEUTRAL = "RAMP_TO_NEUTRAL"
SETTLE = "SETTLE"
RUNNING = "RUNNING"
SHUTDOWN_RAMP = "SHUTDOWN_RAMP"
PWM_OFF = "PWM_OFF"
OFF = "OFF"
ESTOP = "ESTOP"
TERMINAL = frozenset({OFF, ESTOP})
NO_ANGLE_WRITES = frozenset({PWM_OFF, OFF, ESTOP})


class EStopSignal(Exception):
    """Raised (at most once per process) by an escalated signal, after the
    handler has already switched every channel OFF, to abort hung code."""


class _StopSignals:
    """SIGINT / SIGTERM / SIGHUP policy (see module docstring, SIGNALS)."""
    SIGNALS = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)
    REASONS = {"SIGINT": "Ctrl+C", "SIGTERM": "SIGTERM", "SIGHUP": "SIGHUP"}

    def __init__(self):
        self.reset()

    def reset(self):
        self.requested = None          # name of the first signal received
        self.stopping = False          # an OFF pass / cleanup has begun
        self.escalated = False         # the single permitted raise has happened
        self.ignored = 0
        self.emergency = None          # callable(reason) used on escalation
        self._prev = {}

    def reason(self):
        return self.REASONS.get(self.requested, self.requested)

    def install(self):
        for s in self.SIGNALS:
            self._prev[s] = signal.signal(s, self.handler)
        for s in self.SIGNALS:          # must be ours (overrides any rclpy handler)
            if signal.getsignal(s) != self.handler:
                raise RuntimeError(f"could not install handler for {signal.Signals(s).name}")

    def restore(self):
        for s, h in self._prev.items():
            try:
                signal.signal(s, h if h is not None else signal.SIG_DFL)
            except (ValueError, OSError, TypeError):
                pass
        self._prev = {}

    def begin_stop(self):
        self.stopping = True

    def handler(self, signum, frame):
        name = signal.Signals(signum).name
        if self.requested is None:
            self.requested = name       # main loop e-stops on its next pass
            return
        if self.stopping or self.escalated:
            self.ignored += 1           # never interrupt a stop or cleanup
            return
        # 2nd signal and the main loop has not reacted: it is hung.
        self.escalated = True
        self.stopping = True
        cb = self.emergency
        if cb is not None:
            try:
                cb(f"{self.REASONS.get(name, name)} repeated, main loop unresponsive")
            except Exception:
                pass
        raise EStopSignal(f"{name} (escalated)")


STOP_SIGNALS = _StopSignals()


def off_pass(write, verify, channels, retries=OFF_RETRIES):
    """Two-phase OFF pass; never raises an Exception.
    Phase 1 writes full-OFF to every channel, phase 2 reads every written channel
    back; channels not verified are retried (write + read) up to `retries` times.
    Returns (failed, errors, retried): failed = channels still not verified OFF,
    errors = {ch: exception or None (read back but not OFF)}, retried = channels
    that needed at least one retry."""
    pending = list(channels)
    errors, retried = {}, []
    for attempt in range(retries + 1):
        errors = {}
        written = []
        for ch in pending:
            try:
                write(ch)
                written.append(ch)
            except Exception as e:
                errors[ch] = e
        for ch in written:
            try:
                if not verify(ch):
                    errors[ch] = None
            except Exception as e:
                errors[ch] = e
        pending = sorted(errors)
        if not pending:
            break
        if attempt < retries:
            retried.extend(ch for ch in pending if ch not in retried)
    return pending, errors, sorted(retried)


def _bank_emergency_off(bank, channels):
    """OFF pass straight on a bank (no node available). Never raises an Exception."""
    try:
        return off_pass(bank.write_off, bank.read_off, channels)[0]
    except Exception:
        return list(channels)


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def pulse_at(deg):
    return MIN_PULSE_US + (MAX_PULSE_US - MIN_PULSE_US) * deg / ACTUATION_RANGE_DEG


def led_off_h(ch):
    return 0x06 + 4 * ch + 3


def plan_ramp(start, goal, rate=RAMP_RATE_DEG_S, hz=UPDATE_HZ):
    """Linear, synchronised ramp. Returns frames {joint: deg}; the last frame is
    exactly `goal`; no joint moves more than rate/hz deg between frames."""
    if set(start) != set(goal):
        raise ValueError("start and goal must cover the same joints")
    if not start:
        return []
    for d in (start, goal):
        for j, v in d.items():
            if not (isinstance(v, (int, float)) and math.isfinite(v)):
                raise ValueError(f"non-finite angle for {j}: {v!r}")
    if not (rate > 0 and hz > 0):
        raise ValueError("rate and hz must be positive")
    span = max(abs(goal[j] - start[j]) for j in start)
    steps = max(1, math.ceil(span / (rate / hz) - 1e-9))
    frames = [{j: start[j] + (goal[j] - start[j]) * k / steps for j in start}
              for k in range(1, steps + 1)]
    frames[-1] = dict(goal)
    return frames


def acquire_lock(path=None):
    """Return an fd holding an exclusive lock, or raise RuntimeError if already held."""
    path = path or LOCK_PATH
    fd = os.open(path, os.O_RDWR | os.O_CREAT, 0o644)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        os.close(fd)
        raise RuntimeError(f"another servo driver holds {path}; refusing to start")
    os.ftruncate(fd, 0)
    os.write(fd, f"{os.getpid()}\n".encode())
    return fd


def release_lock(fd):
    if fd is None:
        return
    try:
        fcntl.flock(fd, fcntl.LOCK_UN)
    finally:
        os.close(fd)


# =============================================================== hardware
class Pca9685Bank:
    """Owns the PCA9685. Constructed only after every INIT check has passed."""

    def __init__(self, i2c, address=I2C_ADDRESS):
        from adafruit_pca9685 import PCA9685
        from adafruit_motor import servo as servo_mod
        self._i2c = i2c
        self._address = address
        self._servo_mod = servo_mod
        self._servos = {}
        self.closed = False
        self.lock_reclaims = 0
        self.pca = PCA9685(i2c, address=address, reference_clock_speed=REFERENCE_CLOCK_HZ)
        self.pca.frequency = PWM_FREQUENCY_HZ

    def set_angle(self, ch, deg):
        s = self._servos.get(ch)
        if s is None:
            s = self._servo_mod.Servo(self.pca.channels[ch], actuation_range=ACTUATION_RANGE_DEG,
                                      min_pulse=MIN_PULSE_US, max_pulse=MAX_PULSE_US)
            self._servos[ch] = s
        # adafruit_bus_device's I2CDevice spins on try_lock() with no timeout, so a
        # stale lock would hang here forever: check (and reclaim) it first.
        self._acquire(I2C_LOCK_WAIT_S)
        self._i2c.unlock()
        s.angle = deg

    def _acquire(self, timeout):
        """Take the busio bus lock. That lock is a process-local flag, not a kernel
        lock. With a single Python thread, nothing else can be mid-transaction
        while this code runs, so a lock still held after `timeout` is stale (left
        by an interrupted transaction) and is reclaimed. With more than one Python
        thread it is never reclaimed."""
        t0 = time.monotonic()
        while not self._i2c.try_lock():
            if time.monotonic() - t0 >= timeout:
                if threading.active_count() != 1:
                    raise OSError("I2C bus lock timeout (other threads present; not reclaimed)")
                try:
                    self._i2c.unlock()
                except Exception:
                    pass
                self.lock_reclaims += 1
                if not self._i2c.try_lock():
                    raise OSError("I2C bus lock could not be reclaimed")
                return
            time.sleep(0.001)

    def _locked(self, fn, timeout=I2C_LOCK_WAIT_S):
        self._acquire(timeout)
        try:
            return fn()
        finally:
            self._i2c.unlock()

    def write_off(self, ch):
        """Full-OFF on one channel with a single-byte write (independent of MODE1.AI)."""
        reg = led_off_h(ch)
        self._locked(lambda: self._i2c.writeto(self._address, bytes([reg, FULL_BIT])))

    def read_off(self, ch):
        """Read back LEDn_OFF_H. True only if the full-OFF bit is set. No write."""
        reg = led_off_h(ch)
        buf = bytearray(1)
        self._locked(lambda: self._i2c.writeto_then_readfrom(self._address, bytes([reg]), buf))
        return bool(buf[0] & FULL_BIT)

    def off(self, ch):
        """Full-OFF on one channel, then read back. Returns True only if verified."""
        self.write_off(ch)
        return self.read_off(ch)

    def close(self):
        if self.closed:
            return
        self.closed = True
        self._i2c.deinit()


def default_bank_factory():
    import board
    import busio
    i2c = busio.I2C(board.SCL, board.SDA)
    try:
        return Pca9685Bank(i2c)
    except BaseException:
        try:
            i2c.deinit()
        except Exception:
            pass
        raise


# =============================================================== node
class AllLegServoDriver(Node):
    def __init__(self, cfg, bank_factory, clock=time.monotonic):
        super().__init__('all_leg_servo_driver')
        self.cfg = cfg
        self.bank = None
        self._mono_clock = clock
        self.state = INIT
        self.done = False
        self.estop_reason = None
        self.pwm_off_complete = False          # True once a full switch-off pass finished
        self.shutdown_off_failed = []          # channels not verified OFF at normal shutdown
        self.transitions = [INIT]

        self.deadband_deg = cfg.smoothing["deadband_deg"]
        self.max_update_hz = cfg.smoothing["max_update_hz"]
        self.alpha = cfg.smoothing["alpha"]
        self.reference_deg = cfg.reference_servo_deg

        joints = cfg.enabled_joints
        self._order = sorted(joints, key=lambda j: cfg.channels[j])
        self._all_channels = sorted(cfg.channels.values())
        self._last_sent = {j: None for j in joints}
        self._filtered = {j: None for j in joints}
        self._last_time = {j: 0.0 for j in joints}
        self._frames = []
        self._bounds = {}
        self._hold_idx = 0
        self._t_last_enable = None
        self._t_state = clock()

        self.debug = True
        self._counter = 0
        self._publishers_ok = False
        self._last_pub_count = None
        self._last_freeze_log = 0.0

        # ---------------- INIT checks: nothing touches hardware before these pass
        on_stand = self.declare_parameter('robot_on_stand', False).value
        if on_stand is not True:
            raise RuntimeError("refusing to start: robot_on_stand:=true is required (robot "
                               "mechanically supported, feet clear, legs free to move)")
        ref_pulse = pulse_at(self.reference_deg)
        cfg_pulse = cfg.raw["physical_reference"]["pulse_us"]
        if abs(ref_pulse - cfg_pulse) > 1.0:
            raise RuntimeError(f"reference {self.reference_deg} deg -> {ref_pulse:.1f} us with this "
                               f"driver's PWM settings, but the config records {cfg_pulse} us")
        topic = self.declare_parameter('command_topic', cfg.command_topic).value
        self._sub = self.create_subscription(JointState, topic, self.callback, 10)
        self.topic = self._sub.topic_name
        if self.topic == SHARED_TOPIC:
            raise RuntimeError(f"refusing to drive hardware from shared topic {SHARED_TOPIC}; "
                               f"use {cfg.command_topic}")
        self.create_subscription(Bool, ESTOP_TOPIC, self._on_estop_msg, 10)
        self.create_subscription(Bool, SHUTDOWN_TOPIC, self._on_shutdown_msg, 10)
        if cfg.raw.get("calibration_status"):
            self.get_logger().warn(f"CALIBRATION STATUS: {cfg.raw['calibration_status']}")
        self.get_logger().warn("ROBOT MUST STAY MECHANICALLY SUPPORTED: PWM off = no holding torque")

        # ---------------- hardware (only now)
        self.bank = bank_factory()
        try:
            # Full-OFF + read-back on every channel BEFORE any servo is enabled.
            failed = self._startup_off_pass()
            if failed:
                raise RuntimeError(f"startup OFF verification failed on CH{failed}; "
                                   "no servo enabled, no angle written")
            self._off_channels = sorted(cfg.blocked_channels)
            self._release_blocked(strict=True)
            for ch in self._off_channels:
                self.get_logger().warn(f"CH{ch} DISABLED, PWM switched off (joint limp): "
                                       f"{cfg.blocked_channels[ch]}")
            self._check_publishers()
            self.create_timer(PUBLISHER_CHECK_PERIOD_S, self._check_publishers)
            self.create_timer(1.0 / UPDATE_HZ, self._on_timer)
            self._enter(REFERENCE_HOLD)
            if not self._order:
                self._t_last_enable = self._t_state
        except BaseException:                    # includes Ctrl+C during startup
            STOP_SIGNALS.begin_stop()            # no signal may interrupt this cleanup
            self.state = ESTOP
            self._pwm_off_all()
            self.close_hardware()
            raise
        self.get_logger().info(
            f"All-leg servo driver started on {self.topic} ({len(joints)} enabled, "
            f"{len(cfg.blocked_channels)} disabled); REFERENCE_HOLD at {self.reference_deg} deg")

    # ------------------------------------------------------------ state helpers
    def _enter(self, state):
        self.state = state
        self._t_state = self._mono_clock()
        self.transitions.append(state)
        self.get_logger().info(f"state -> {state}")

    def _on_timer(self):
        self.tick(self._mono_clock())

    def tick(self, now):
        """Advance the startup / shutdown sequence by at most one step."""
        if self.state in TERMINAL:
            return
        try:
            if self.state == REFERENCE_HOLD:
                self._tick_hold(now)
            elif self.state == RAMP_TO_NEUTRAL:
                self._tick_frames(SETTLE)
            elif self.state == SETTLE:
                if now - self._t_state >= SETTLE_S:
                    self._enter_running(now)
            elif self.state == SHUTDOWN_RAMP:
                self._tick_frames(PWM_OFF)
                if self.state == PWM_OFF:
                    failed = self._pwm_off_all()     # attempts every channel, never raises
                    self.shutdown_off_failed = sorted(failed)
                    if failed:
                        self.get_logger().error(
                            f"normal shutdown: OFF NOT VERIFIED on CH{self.shutdown_off_failed} "
                            "- CUT SERVO POWER")
                    self._enter(OFF)
                    self.done = True
        except Exception as e:
            self.estop(f"exception in {self.state}: {e!r}")

    def _tick_hold(self, now):
        if self._hold_idx < len(self._order):
            # one servo per tick, and always >= STAGGER_S after the previous one
            # (measured from the previous enable, so late ticks never compress it)
            if self._t_last_enable is None or now - self._t_last_enable >= STAGGER_S:
                self._command(self._order[self._hold_idx], self.reference_deg, now)
                self._hold_idx += 1
                self._t_last_enable = now
        elif now - self._t_last_enable >= REFERENCE_HOLD_S:
            start = {j: self._last_sent[j] for j in self._order}
            goal = {j: self.cfg.offset_deg[j] for j in self._order}
            self._start_frames(start, goal)
            self._enter(RAMP_TO_NEUTRAL)

    def _start_frames(self, start, goal):
        self._frames = plan_ramp(start, goal)
        self._bounds = {j: (min(start[j], goal[j]), max(start[j], goal[j])) for j in start}

    def _tick_frames(self, next_state):
        if self._frames:
            frame = self._frames.pop(0)
            now = self._mono_clock()
            for j, deg in frame.items():
                lo, hi = self._bounds[j]
                if not lo - 1e-9 <= deg <= hi + 1e-9:
                    raise RuntimeError(f"ramp target {deg} for {j} outside [{lo}, {hi}]")
                last = self._last_sent[j]
                if last is not None and abs(deg - last) < 1e-9:
                    continue                                      # unchanged: no write
                self._command(j, deg, now)
        if not self._frames:
            self._enter(next_state)

    def _command(self, joint, deg, now):
        sent = self._write(joint, deg)
        if sent is None:
            raise RuntimeError(f"write refused for {joint} ({deg!r})")
        self._last_sent[joint] = sent
        self._filtered[joint] = sent
        self._last_time[joint] = now

    def _enter_running(self, now):
        for j in self._order:
            self._filtered[j] = self._last_sent[j]
            self._last_time[j] = now
        self._enter(RUNNING)

    # ------------------------------------------------------------ stop paths
    def request_shutdown(self, reason="request"):
        """Normal stop: ramp to the 90 deg reference, then PWM off."""
        if self.state in TERMINAL or self.state in (SHUTDOWN_RAMP, PWM_OFF):
            return
        self.get_logger().info(f"shutdown requested ({reason}) in {self.state}")
        try:
            start = {j: v for j, v in self._last_sent.items() if v is not None}
            self._start_frames(start, {j: self.reference_deg for j in start})
            self._enter(SHUTDOWN_RAMP)
        except Exception as e:
            self.estop(f"shutdown planning failed: {e!r}")

    def estop(self, reason):
        """Latched emergency stop: immediate full-OFF on every channel, no ramp."""
        STOP_SIGNALS.begin_stop()                # from here on, signals never interrupt
        if self.state == ESTOP:
            if not self.pwm_off_complete:        # a previous stop was interrupted: finish it
                self._pwm_off_all()
            return
        prev = self.state
        self.state = ESTOP                       # first: blocks every further angle write
        self.transitions.append(ESTOP)
        self.estop_reason = reason
        self._frames = []
        self.get_logger().error(f"E-STOP ({reason}) in {prev}: all servo PWM OFF - joints limp, "
                                "robot must be supported")
        self._pwm_off_all()
        self.done = True

    def _on_estop_msg(self, msg):
        if getattr(msg, "data", False) is True:
            self.estop(f"{ESTOP_TOPIC}")

    def _on_shutdown_msg(self, msg):
        if getattr(msg, "data", False) is True:
            self.request_shutdown(SHUTDOWN_TOPIC)

    # ------------------------------------------------------------ writes
    def _write(self, joint, deg):
        """The only place an angle is commanded. Returns the angle sent, or None."""
        cfg = self.cfg
        if self.state in NO_ANGLE_WRITES or self.bank is None:
            return None
        if joint not in cfg.channels or not cfg.enabled[joint]:
            return None
        ch = cfg.channels[joint]
        try:
            deg = float(deg)
        except (TypeError, ValueError):
            return None
        if not math.isfinite(deg):
            return None
        deg = clamp(deg, cfg.min_deg[joint], cfg.max_deg[joint])
        self.bank.set_angle(ch, deg)
        return deg

    def _off_channel(self, ch):
        """Full-OFF + read-back on one channel (startup / disabled channels).
        Returns True if verified OFF."""
        if self.bank is None:
            return False
        return bool(self.bank.off(ch))

    def _off_write(self, ch):
        """Full-OFF write on one channel (stop passes, phase 1)."""
        if self.bank is None:
            raise RuntimeError("no PCA9685 bank")
        self.bank.write_off(ch)

    def _off_verify(self, ch):
        """Read back one channel (stop passes, phase 2)."""
        if self.bank is None:
            return False
        return bool(self.bank.read_off(ch))

    def _pwm_off_all(self):
        """Switch every configured channel OFF; never raises an Exception.
        Returns the channels not verified OFF."""
        STOP_SIGNALS.begin_stop()
        prev = {}
        for s in _StopSignals.SIGNALS:
            try:
                prev[s] = signal.signal(s, signal.SIG_IGN)       # do not interrupt the stop
            except (ValueError, OSError):
                pass
        failed = []
        try:
            failed, errors, retried = off_pass(self._off_write, self._off_verify,
                                               self._all_channels)
            if retried:
                self.get_logger().warn(f"OFF retried on CH{retried}")
            for ch in failed:
                e = errors.get(ch)
                if e is None:
                    self.get_logger().error(f"CH{ch} OFF NOT VERIFIED - CUT SERVO POWER")
                else:
                    self.get_logger().error(f"CH{ch} OFF FAILED ({e!r}) - CUT SERVO POWER")
            if not failed:
                self.get_logger().warn("all servo PWM OFF (verified); joints limp")
            self.pwm_off_complete = True
        finally:
            for s, h in prev.items():
                try:
                    signal.signal(s, h)
                except (ValueError, OSError, TypeError):
                    pass
        return failed

    def _startup_off_pass(self):
        """Full-OFF + read-back on every configured channel before REFERENCE_HOLD.
        Attempts every channel; returns the sorted list of channels NOT verified OFF.
        Does not touch pwm_off_complete (that flag tracks the final stop pass)."""
        failed = []
        for ch in self._all_channels:
            try:
                ok = self._off_channel(ch)
                err = None
            except Exception as e:
                ok, err = False, e
            if not ok:
                failed.append(ch)
                self.get_logger().error(f"startup: CH{ch} OFF NOT VERIFIED"
                                        + (f" ({err!r})" if err is not None else ""))
        if not failed:
            self.get_logger().info(f"startup: all {len(self._all_channels)} channels verified OFF")
        return failed

    def _release_blocked(self, strict):
        """Switch config-disabled channels OFF (none in the current config)."""
        released = []
        for ch in self._off_channels:
            try:
                ok = self._off_channel(ch)
            except Exception as e:
                ok, err = False, e
            else:
                err = None
            if ok:
                released.append(ch)
            elif strict:
                raise RuntimeError(f"could not switch off disabled CH{ch}: {err!r}")
            else:
                self.get_logger().error(f"could not switch off disabled CH{ch}: {err!r}")
        return released

    def close_hardware(self):
        if self.bank is not None:
            try:
                self.bank.close()
            except Exception as e:
                self.get_logger().error(f"I2C close failed: {e!r}")
            self.bank = None

    # ------------------------------------------------------------ publisher guard
    def _check_publishers(self):
        n = self.count_publishers(self.topic)
        ok = (n == 1)
        if n != self._last_pub_count:
            if ok:
                self.get_logger().info(f"{self.topic}: exactly 1 publisher, commands accepted")
            elif n == 0:
                self.get_logger().info(f"{self.topic}: no publisher, holding position")
            else:
                self.get_logger().error(
                    f"{self.topic}: {n} publishers; FROZEN until exactly one remains")
            self._last_pub_count = n
        self._publishers_ok = ok
        return ok

    # ------------------------------------------------------------ commands
    def callback(self, msg: JointState):
        if self.state != RUNNING:
            return                                   # ignored outside RUNNING
        if not self._check_publishers():
            now = time.time()
            if now - self._last_freeze_log > 2.0:
                self.get_logger().error(
                    f"ignoring command: {self._last_pub_count} publishers on {self.topic}")
                self._last_freeze_log = now
            return

        if not msg.name or not msg.position:
            return

        name_to_index = {n: i for i, n in enumerate(msg.name)}
        now = self._mono_clock()

        for joint in self._order:
            if joint not in name_to_index:
                continue
            idx = name_to_index[joint]
            if idx >= len(msg.position):
                continue
            try:
                rad = float(msg.position[idx])
            except (TypeError, ValueError):
                continue
            if not math.isfinite(rad):
                continue

            # Neutral-centred mapping (unchanged)
            delta_deg = (rad - self.cfg.neutral_rad[joint]) * 180.0 / math.pi
            target_deg = self.cfg.offset_deg[joint] + self.cfg.dir[joint] * delta_deg
            target_deg = clamp(target_deg, self.cfg.min_deg[joint], self.cfg.max_deg[joint])

            self._filtered[joint] = ((1.0 - self.alpha) * self._filtered[joint]
                                     + self.alpha * target_deg)
            filt = self._filtered[joint]

            dt = now - self._last_time[joint]
            if dt < (1.0 / self.max_update_hz):
                continue
            last = self._last_sent[joint]
            if abs(filt - last) < self.deadband_deg:
                continue
            max_step = RUNNING_MAX_SPEED_DEG_S * min(dt, SPEED_DT_CAP_S)   # 60 deg/s limit
            cmd = last + clamp(filt - last, -max_step, max_step)

            sent = self._write(joint, cmd)
            if sent is None:
                continue
            self._last_sent[joint] = sent
            self._last_time[joint] = now

        if self.debug:
            self._counter += 1
            if self._counter % 25 == 0:
                out = [f"{j}:{self._last_sent[j]:.1f}" for j in self._order
                       if self._last_sent[j] is not None]
                self.get_logger().info(" | ".join(out))

    def destroy_node(self):
        # No servo motion here: stopping is done by request_shutdown() / estop().
        super().destroy_node()


# =============================================================== main
def _rclpy_init():
    """Initialise rclpy WITHOUT its own signal handlers (Humble and later:
    SignalHandlerOptions.NO installs none). On older rclpy (Foxy) the fallback
    lets rclpy install its handlers; _StopSignals.install() runs afterwards and
    replaces them, so the driver's policy applies either way.
    Returns True if the NO option was used."""
    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        return True
    except (ImportError, TypeError, AttributeError):
        rclpy.init()
        return False


def main(argv=None, bank_factory=None, clock=time.monotonic):
    # 1. Configuration: load and validate before anything touches hardware.
    try:
        cfg = psc.load_config()
    except psc.ConfigError as e:
        print(f"[all_leg_servo_driver] {e}\nRefusing to start; no servo was commanded.",
              file=sys.stderr)
        sys.exit(EXIT_CONFIG)

    # 2. Single driver instance.
    try:
        lock_fd = acquire_lock()
    except RuntimeError as e:
        print(f"[all_leg_servo_driver] {e}", file=sys.stderr)
        sys.exit(EXIT_LOCKED)

    sig = STOP_SIGNALS
    sig.reset()
    all_channels = sorted(cfg.channels.values())
    factory = bank_factory or default_bank_factory
    st = {"node": None, "banks": [], "lock": lock_fd, "startup_failed": False,
          "startup_abort": False, "destroyed": False, "rclpy_init": False, "rclpy_down": False}

    def tracked_factory():
        b = factory()
        st["banks"].append(b)
        return b

    def emergency(reason):
        """Escalation (called from the signal handler): everything OFF, now."""
        if st["node"] is not None:
            st["node"].estop(reason)
        else:                                    # node still being constructed
            for b in st["banks"]:
                _bank_emergency_off(b, all_channels)

    def cleanup():
        """Idempotent; runs in `finally` and again if an escalation cut it short."""
        sig.begin_stop()
        n = st["node"]
        if n is not None:
            if n.state not in TERMINAL:
                n.estop("cleanup")               # never leave the main loop with PWM on
            elif not n.pwm_off_complete:
                n._pwm_off_all()                 # an interrupted stop is completed here
            n.close_hardware()
            if not st["destroyed"]:
                st["destroyed"] = True
                try:
                    n.destroy_node()
                except Exception:
                    pass
        for b in st["banks"]:                    # a bank the node never took over / closed
            if not getattr(b, "closed", False):
                _bank_emergency_off(b, all_channels)
                try:
                    b.close()
                except Exception:
                    pass
        if st["rclpy_init"] and not st["rclpy_down"]:
            st["rclpy_down"] = True
            try:
                rclpy.shutdown()
            except Exception:
                pass
        fd, st["lock"] = st["lock"], None
        if fd is not None:
            try:
                release_lock(fd)
            except OSError:
                pass
        sig.restore()                            # last: our handlers cover all of cleanup

    sig.emergency = emergency
    try:
        try:
            st["rclpy_init"] = True
            if not _rclpy_init():
                print("[all_leg_servo_driver] rclpy without SignalHandlerOptions (pre-Humble); "
                      "rclpy signal handlers are replaced by the driver's", file=sys.stderr)
            sig.install()
            try:
                # 3. INIT checks, then (only then) hardware, inside the node.
                st["node"] = AllLegServoDriver(cfg, tracked_factory, clock=clock)
            except (Exception, KeyboardInterrupt) as e:
                print(f"[all_leg_servo_driver] startup refused/failed: {e!r}", file=sys.stderr)
                st["startup_failed"] = True
            node = st["node"]
            if node is not None:
                try:
                    if sig.requested:            # signal during startup: nothing has moved
                        st["startup_abort"] = True
                        node.estop(f"{sig.reason()} during startup")
                    while not node.done:
                        rclpy.spin_once(node, timeout_sec=0.1)
                        if sig.requested and not node.done:
                            node.estop(sig.reason())
                except KeyboardInterrupt:
                    node.estop("Ctrl+C")
                except EStopSignal as e:
                    node.estop(str(e))
                except Exception as e:
                    node.estop(f"unhandled {e!r}")
        finally:
            cleanup()
    except (KeyboardInterrupt, EStopSignal):
        cleanup()                                # an escalation cut the first run short

    node = st["node"]
    if node is None or st["startup_failed"]:
        code = EXIT_STARTUP
    elif st["startup_abort"]:
        code = EXIT_STARTUP
    elif node.state == ESTOP:
        code = EXIT_ESTOP
    elif node.state == OFF and node.shutdown_off_failed:
        print(f"[all_leg_servo_driver] normal shutdown: OFF not verified on "
              f"CH{node.shutdown_off_failed}; CUT SERVO POWER", file=sys.stderr)
        code = EXIT_OFF_UNVERIFIED
    elif node.state == OFF:
        code = 0
    else:
        code = EXIT_ESTOP                        # unreachable: cleanup always ends terminal
    if code:
        sys.exit(code)


if __name__ == '__main__':
    main()
