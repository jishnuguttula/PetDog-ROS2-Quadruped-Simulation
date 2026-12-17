#!/usr/bin/env python3
"""
PET_DOG Phase 1: dry-run conversion of the Gazebo walk to servo angles.

Reads petdog_walk_angles.csv (read-only), converts every frame with
petdog_joint_map.py and reports what all_legs_servo_driver.py would command
on each of the 12 servos.

DRY-RUN ONLY: no ROS, no publishing, no hardware imports, no file writes.
Channels disabled in the central config are reported as BLOCKED (Phase 2D: none).
All offsets are PROVISIONAL, not calibrated for the October 2026 assembly.

Exit codes:
    0  all enabled joints stay within their servo limits
    1  at least one enabled joint clips
    2  input error (missing file, bad header, bad values, driver mismatch)
"""

import sys
sys.dont_write_bytecode = True   # dry-run: no files written, including __pycache__

import argparse
import csv
import math
import os
import statistics

try:
    import petdog_joint_map as jm
except Exception as e:   # missing or unsafe central servo config
    print(f"INPUT ERROR: cannot load servo configuration: {e}", file=sys.stderr)
    sys.exit(2)

DEFAULT_CSV = os.path.expanduser("~/petdog_walk_angles.csv")
DEFAULT_DRIVER = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..",
                              "hardware", "pi", "all_legs_servo_driver.py")

# Gazebo joint limits from spot_description/models/spot/model.sdf (rad).
SIM_LIMITS = {
    "hip_x": (-0.785398, 0.785398),
    "hip_y": (-0.898845, 2.29511),
    "knee": (-2.7929, -0.254801),
}


class InputError(Exception):
    pass


def sim_part(sim_joint):
    return sim_joint.split("_", 2)[2]


# ---------------------------------------------------------------------------
# CSV loading and validation
# ---------------------------------------------------------------------------
def load_csv(path):
    if not os.path.isfile(path):
        raise InputError(f"CSV not found: {path}")

    expected = ["time"] + jm.SIM_JOINTS
    times, frames, line_nos, errors = [], [], [], []

    with open(path, "r", newline="") as f:
        reader = csv.reader(f)
        try:
            header = next(reader)
        except StopIteration:
            raise InputError("CSV is empty")
        header = [h.strip() for h in header]
        if header != expected:
            missing = [c for c in expected if c not in header]
            extra = [c for c in header if c not in expected]
            msg = "CSV header does not match the 12 expected joint columns"
            if missing:
                msg += f"; missing: {missing}"
            if extra:
                msg += f"; unexpected: {extra}"
            if not missing and not extra:
                msg += "; columns are in the wrong order"
            raise InputError(msg)

        for line_no, row in enumerate(reader, start=2):
            if not row or all(not c.strip() for c in row):
                continue
            if len(row) != len(expected):
                errors.append(f"line {line_no}: {len(row)} fields, expected {len(expected)}")
                continue
            values = []
            for col, cell in zip(expected, row):
                try:
                    v = float(cell)
                except ValueError:
                    errors.append(f"line {line_no}: {col}={cell!r} is not a number")
                    break
                if not math.isfinite(v):
                    errors.append(f"line {line_no}: {col}={cell!r} is not finite")
                    break
                values.append(v)
            else:
                times.append(values[0])
                frames.append(dict(zip(jm.SIM_JOINTS, values[1:])))
                line_nos.append(line_no)

    if errors:
        shown = "\n  ".join(errors[:20])
        more = f"\n  ... {len(errors) - 20} more" if len(errors) > 20 else ""
        raise InputError(f"{len(errors)} invalid row(s):\n  {shown}{more}")
    if len(frames) < 2:
        raise InputError("CSV has fewer than 2 data rows")

    bad = [(line_nos[i + 1], times[i], times[i + 1])
           for i in range(len(times) - 1) if times[i + 1] <= times[i]]
    if bad:
        shown = "\n  ".join(
            f"line {ln}: time {t1!r} {'duplicates' if t1 == t0 else 'is before'} "
            f"previous {t0!r}" for ln, t0, t1 in bad[:20])
        more = f"\n  ... {len(bad) - 20} more" if len(bad) > 20 else ""
        raise InputError(f"timestamps must be strictly increasing; "
                         f"{len(bad)} violation(s):\n  {shown}{more}")
    return times, frames, line_nos


def validate_sim_limits(frames, line_nos):
    """Reject any Gazebo sample outside the model.sdf joint limits."""
    problems = []
    for sim in jm.SIM_JOINTS:
        lo, hi = SIM_LIMITS[sim_part(sim)]
        bad = [(ln, f[sim]) for ln, f in zip(line_nos, frames)
               if not lo <= f[sim] <= hi]
        if bad:
            ln, v = bad[0]
            problems.append(
                f"{sim}: {len(bad)} sample(s) outside [{lo}, {hi}] rad "
                f"(first at line {ln}: {v!r})")
    if problems:
        raise InputError("Gazebo joint values outside SIM_LIMITS:\n  "
                         + "\n  ".join(problems))


def timing_stats(times):
    dts = [b - a for a, b in zip(times, times[1:])]
    return {
        "rows": len(times),
        "start": times[0],
        "end": times[-1],
        "duration": times[-1] - times[0],
        "dt_median": statistics.median(dts),
        "dt_min": min(dts),
        "dt_max": max(dts),
        "gaps_over_20ms": sum(1 for dt in dts if dt > 0.020),
    }


# ---------------------------------------------------------------------------
# Conversion
# ---------------------------------------------------------------------------
def convert_all(frames, amplitude):
    """Returns {sim_joint: [conversion dict per frame]}."""
    per_joint = {j: [] for j in jm.SIM_JOINTS}
    for frame in frames:
        for r in jm.convert_frame(frame, amplitude):
            per_joint[r["sim_joint"]].append(r)
    return per_joint


def clipping_events(times, results):
    """Group consecutive out-of-range samples into events."""
    events, cur = [], None
    for t, r in zip(times, results):
        if r["out_of_range"]:
            raw = r["servo_deg_raw"]
            if cur is None:
                cur = {"start": t, "end": t, "samples": 0, "min": raw, "max": raw}
            cur["end"] = t
            cur["samples"] += 1
            cur["min"] = min(cur["min"], raw)
            cur["max"] = max(cur["max"], raw)
        elif cur is not None:
            events.append(cur)
            cur = None
    if cur is not None:
        events.append(cur)
    return events


# ---------------------------------------------------------------------------
# Mathematical validation
# ---------------------------------------------------------------------------
def validate_math(driver_path):
    checks = []

    def add(name, ok, detail):
        checks.append((name, ok, detail))

    # 1. Driver and joint map share the single central servo config.
    if os.path.isfile(driver_path):
        diffs = jm.check_against_driver(driver_path)
        add("driver uses shared servo config", not diffs,
            jm.CONFIG.path if not diffs else "; ".join(diffs[:5]))
    else:
        add("driver uses shared servo config", False, f"driver not found: {driver_path}")

    # 2. Stand pose maps exactly onto each existing offset.
    stand = jm.convert_frame(jm.SIM_STAND_RAD)
    err = max(abs(r["servo_deg_raw"] - jm.OFFSET_DEG[r["hw_joint"]]) for r in stand)
    add("stand pose -> existing offsets", err < 1e-9, f"max error {err:.2e} deg")

    # 3. Hand-computed case: +0.1 rad on hip_y of a +1 and a -1 joint.
    p = dict(jm.SIM_STAND_RAD)
    p["front_left_hip_y"] += 0.1
    p["front_right_hip_y"] += 0.1
    r = {x["sim_joint"]: x for x in jm.convert_frame(p)}
    lf, rf = r["front_left_hip_y"]["servo_deg_raw"], r["front_right_hip_y"]["servo_deg_raw"]
    exp_lf = jm.OFFSET_DEG["lf_upper_leg_joint"] + math.degrees(0.1)
    exp_rf = jm.OFFSET_DEG["rf_upper_leg_joint"] - math.degrees(0.1)
    add("hand-computed +0.1 rad case",
        abs(lf - exp_lf) < 1e-9 and abs(rf - exp_rf) < 1e-9,
        f"lf_upper {lf:.4f} (exp {exp_lf:.4f}), rf_upper {rf:.4f} (exp {exp_rf:.4f})")

    # 4. Amplitude 0 -> every servo at its offset; amplitude is linear.
    p = {j: v + 0.2 for j, v in jm.SIM_STAND_RAD.items()}
    zero = jm.convert_frame(p, amplitude=0.0)
    e0 = max(abs(x["servo_deg_raw"] - jm.OFFSET_DEG[x["hw_joint"]]) for x in zero)
    one = jm.convert_frame(p, amplitude=1.0)
    half = jm.convert_frame(p, amplitude=0.5)
    elin = max(abs((h["servo_deg_raw"] - jm.OFFSET_DEG[h["hw_joint"]])
                   - 0.5 * (o["servo_deg_raw"] - jm.OFFSET_DEG[o["hw_joint"]]))
               for h, o in zip(half, one))
    add("amplitude 0 / linearity", e0 < 1e-9 and elin < 1e-9,
        f"amp0 error {e0:.2e}, linearity error {elin:.2e}")

    # 5. Phase 2D: all 12 channels enabled (no config-disabled channel).
    blocked = sorted(x["channel"] for x in stand if x["status"] == jm.STATUS_BLOCKED)
    add("all 12 channels enabled", blocked == [] and not jm.BLOCKED_CHANNELS,
        f"disabled channels {blocked or 'none'}")

    # 6. Mapping covers 12 joints and 12 distinct channels.
    chans = sorted(jm.CHANNELS[h] for h in jm.HW_JOINTS)
    add("12 joints -> 12 distinct channels",
        len(set(jm.HW_JOINTS)) == 12 and len(set(chans)) == 12,
        f"channels {chans}")

    return checks


# ---------------------------------------------------------------------------
# Report
# ---------------------------------------------------------------------------
def pct(n, total):
    return 100.0 * n / total if total else 0.0


def print_report(args, times, frames, per_joint, checks):
    n = len(frames)
    ts = timing_stats(times)

    print("=" * 78)
    print("PET_DOG PHASE 1 DRY-RUN  (no ROS, no hardware, no servo commands)")
    print("=" * 78)
    print(f"CSV:        {args.csv}")
    print(f"Driver ref: {args.driver}")
    print(f"Amplitude:  {args.amplitude}")
    print(f"Reference:  Gazebo stand pose hip_x {jm._STAND_PART['hip_x']:.8f}, "
          f"hip_y {jm._STAND_PART['hip_y']:.8f}, knee {jm._STAND_PART['knee']:.8f} rad")

    # --- Input validation ---------------------------------------------------
    print("\n-- Input validation " + "-" * 58)
    print(f"Header:            OK (time + 12 joint columns in expected order)")
    print(f"Rows:              {ts['rows']} (all numeric and finite)")
    print(f"Sim time:          {ts['start']:.3f} -> {ts['end']:.3f} s "
          f"(duration {ts['duration']:.3f} s)")
    print(f"Sample interval:   median {ts['dt_median'] * 1000:.1f} ms, "
          f"min {ts['dt_min'] * 1000:.1f} ms, max {ts['dt_max'] * 1000:.1f} ms, "
          f"{ts['gaps_over_20ms']} gap(s) > 20 ms")
    print("Timestamps:        strictly increasing (verified)")
    print("Gazebo limits:     all samples inside model.sdf joint limits (verified)")

    # --- 12-servo conversion report ---------------------------------------
    print("\n-- 12-servo conversion report (servo degrees, before driver clamp) " + "-" * 10)
    hdr = (f"{'sim joint':18s} {'hw joint':19s} {'ch':>2s} {'off':>5s} {'dir':>3s} "
           f"{'min':>7s} {'median':>7s} {'max':>7s} {'clip%':>6s} {'limits':>8s}  status")
    print(hdr)
    print("-" * len(hdr))
    summary = []
    for sim in jm.SIM_JOINTS:
        res = per_joint[sim]
        hw = res[0]["hw_joint"]
        raw = [r["servo_deg_raw"] for r in res]
        clipped = sum(1 for r in res if r["out_of_range"])
        status = (jm.STATUS_BLOCKED if jm.is_blocked(hw)
                  else jm.STATUS_CLIP if clipped else jm.STATUS_OK)
        summary.append((sim, hw, status, clipped))
        print(f"{sim:18s} {hw:19s} {jm.CHANNELS[hw]:2d} {jm.OFFSET_DEG[hw]:5.1f} "
              f"{int(jm.DIR[hw]):+3d} {min(raw):7.2f} {statistics.median(raw):7.2f} "
              f"{max(raw):7.2f} {pct(clipped, n):6.1f} "
              f"{jm.MIN_DEG[hw]:3.0f}-{jm.MAX_DEG[hw]:3.0f}  {status}")

    # --- Clipping events ------------------------------------------------------
    print("\n-- Clipping events (consecutive out-of-range samples grouped) " + "-" * 16)
    total_events = 0
    for sim in jm.SIM_JOINTS:
        res = per_joint[sim]
        hw = res[0]["hw_joint"]
        events = clipping_events(times, res)
        if not events:
            continue
        total_events += len(events)
        tag = " [BLOCKED]" if jm.is_blocked(hw) else ""
        n_clip = sum(e["samples"] for e in events)
        print(f"{hw} (CH{jm.CHANNELS[hw]}){tag}: {len(events)} event(s), "
              f"{n_clip}/{n} samples ({pct(n_clip, n):.1f}%)")
        limit = args.max_events if args.max_events > 0 else len(events)
        for i, e in enumerate(events[:limit], 1):
            side = []
            if e["min"] < jm.MIN_DEG[hw]:
                side.append(f"below {jm.MIN_DEG[hw]:.0f}")
            if e["max"] > jm.MAX_DEG[hw]:
                side.append(f"above {jm.MAX_DEG[hw]:.0f}")
            print(f"   {i:3d}. t {e['start']:.3f}-{e['end']:.3f} s "
                  f"({e['end'] - e['start']:.3f} s, {e['samples']} samples) "
                  f"raw {e['min']:.2f}..{e['max']:.2f} deg, {', '.join(side)}")
        if limit < len(events):
            print(f"   ... {len(events) - limit} more (use --max-events 0 to list all)")
    if total_events == 0:
        print("No clipping events.")

    # --- Optional frame samples ---------------------------------------------
    if args.frames > 0:
        print(f"\n-- {args.frames} sample frame(s), servo degrees (raw) " + "-" * 30)
        idx = sorted(set(round(i * (n - 1) / max(args.frames - 1, 1))
                         for i in range(args.frames)))
        print(f"{'t (s)':>9s} " + " ".join(f"CH{jm.CHANNELS[h]:<4d}" for h in jm.HW_JOINTS))
        for i in idx:
            vals = [per_joint[s][i]["servo_deg_raw"] for s in jm.SIM_JOINTS]
            print(f"{times[i]:9.3f} " + " ".join(f"{v:6.1f}" for v in vals))

    if args.joint:
        sim = args.joint if args.joint in jm.SIM_JOINTS else next(
            (s for s in jm.SIM_JOINTS if jm.SIM_TO_HW[s] == args.joint), None)
        res = per_joint[sim]
        print(f"\n-- Detail: {sim} -> {res[0]['hw_joint']} (CH{res[0]['channel']}) " + "-" * 20)
        sim_vals = [f[sim] for f in frames]
        print(f"sim rad:   {min(sim_vals):.4f} .. {max(sim_vals):.4f} "
              f"(stand {jm.SIM_STAND_RAD[sim]:.4f})")
        hw_vals = [r["hw_rad"] for r in res]
        print(f"hw rad:    {min(hw_vals):.4f} .. {max(hw_vals):.4f} "
              f"(neutral {jm.JOINT_NEUTRAL_RAD[res[0]['hw_joint']]:.4f})")
        cl = [r["servo_deg_clamped"] for r in res]
        print(f"servo deg: raw {min(r['servo_deg_raw'] for r in res):.2f} .. "
              f"{max(r['servo_deg_raw'] for r in res):.2f}, "
              f"after driver clamp {min(cl):.2f} .. {max(cl):.2f}")

    # --- Mathematical validation summary -----------------------------------
    print("\n-- Mathematical validation summary " + "-" * 43)
    for name, ok, detail in checks:
        print(f"[{'PASS' if ok else 'FAIL'}] {name}: {detail}")

    # --- Result --------------------------------------------------------------
    unblocked_clip = [(hw, c) for _, hw, st, c in summary if st == jm.STATUS_CLIP]
    blocked = [(hw, c) for _, hw, st, c in summary if st == jm.STATUS_BLOCKED]
    ok_joints = [hw for _, hw, st, _ in summary if st == jm.STATUS_OK]
    print("\n-- Result " + "-" * 68)
    print(f"OK:      {len(ok_joints)} joint(s) within limits for every sample")
    print(f"CLIP:    {len(unblocked_clip)} unblocked joint(s) clip"
          + (": " + ", ".join(f"{h} ({pct(c, n):.1f}%)" for h, c in unblocked_clip)
             if unblocked_clip else ""))
    print("BLOCKED: " + (", ".join(
        f"CH{jm.CHANNELS[h]} {h} (would clip {pct(c, n):.1f}%)" for h, c in blocked) or "none"))
    for ch, reason in sorted(jm.BLOCKED_CHANNELS.items()):
        print(f"         CH{ch}: {reason}")
    if jm.CONFIG.raw.get("calibration_status"):
        print(f"NOTE:    {jm.CONFIG.raw['calibration_status']}")
    print("No ROS messages published. No servo commands sent.")
    return unblocked_clip


def main(argv=None):
    p = argparse.ArgumentParser(description="PET_DOG Phase 1 dry-run conversion (no hardware).")
    p.add_argument("--csv", default=DEFAULT_CSV, help="Gazebo walk CSV (read-only)")
    p.add_argument("--driver", default=DEFAULT_DRIVER,
                   help="servo driver source used only for the parameter check (parsed, not run)")
    p.add_argument("--amplitude", type=float, default=1.0,
                   help="scale of motion about the stand pose (default 1.0)")
    p.add_argument("--frames", type=int, default=0, help="print N evenly spaced frames")
    p.add_argument("--joint", default="", help="detail for one joint (sim or CHAMP name)")
    p.add_argument("--max-events", type=int, default=0,
                   help="max clipping events listed per joint (0 = all)")
    args = p.parse_args(argv)
    args.csv = os.path.expanduser(args.csv)
    args.driver = os.path.expanduser(args.driver)

    try:
        if not math.isfinite(args.amplitude) or args.amplitude < 0:
            raise InputError("--amplitude must be a finite number >= 0")
        if args.joint and args.joint not in jm.SIM_JOINTS and args.joint not in jm.HW_JOINTS:
            raise InputError(f"unknown joint: {args.joint}")
        times, frames, line_nos = load_csv(args.csv)
        validate_sim_limits(frames, line_nos)
        checks = validate_math(args.driver)
    except InputError as e:
        print(f"INPUT ERROR: {e}", file=sys.stderr)
        return 2

    per_joint = convert_all(frames, args.amplitude)
    unblocked_clip = print_report(args, times, frames, per_joint, checks)

    if not all(ok for _, ok, _ in checks):
        return 2
    return 1 if unblocked_clip else 0


if __name__ == "__main__":
    sys.exit(main())
