"""Read-only Go2 simulation telemetry; never publishes motor commands."""

import argparse
import csv
import math
import sys
import time
from pathlib import Path

JOINTS = tuple(f"{leg}_{joint}" for leg in ("FR", "FL", "RR", "RL")
               for joint in ("hip", "thigh", "calf"))


def finite_vector(values, size):
    """Convert an SDK vector to finite floats; reject malformed data."""
    values = tuple(float(value) for value in values)
    if len(values) != size or not all(math.isfinite(v) for v in values):
        raise ValueError(f"expected {size} finite values")
    return values


def quaternion_to_rpy(quaternion):
    """Convert a MuJoCo (w, x, y, z) quaternion to ZYX roll/pitch/yaw (rad)."""
    w, x, y, z = finite_vector(quaternion, 4)
    norm = math.hypot(w, x, y, z)
    if norm < 1e-9:
        raise ValueError("invalid zero quaternion")
    w, x, y, z = (v / norm for v in (w, x, y, z))
    roll = math.atan2(2 * (w*x + y*z), 1 - 2 * (x*x + y*y))
    sin_pitch = max(-1.0, min(1.0, 2 * (w*y - z*x)))
    pitch = math.asin(sin_pitch)
    yaw = math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
    return roll, pitch, yaw


def extract_sample(msg):
    """Copy the first 12 motor states and IMU from a Go2 LowState message."""
    if len(msg.motor_state) < len(JOINTS):
        raise ValueError("missing Go2 motor states")
    motors = msg.motor_state[:len(JOINTS)]
    imu = msg.imu_state
    quat = finite_vector(imu.quaternion, 4)
    return {
        "quat": quat,
        "rpy": quaternion_to_rpy(quat),
        "gyro": finite_vector(imu.gyroscope, 3),
        "accel": finite_vector(imu.accelerometer, 3),
        "q": finite_vector((motor.q for motor in motors), 12),
        "dq": finite_vector((motor.dq for motor in motors), 12),
        "tau": finite_vector((motor.tau_est for motor in motors), 12),
    }


def csv_header():
    return (
        ["host_elapsed_s", "quat_w", "quat_x", "quat_y", "quat_z",
         "roll_rad", "pitch_rad", "yaw_rad"]
        + [f"gyro_{axis}_rad_s" for axis in "xyz"]
        + [f"accel_{axis}_m_s2" for axis in "xyz"]
        + [f"{joint}_{quantity}" for quantity in ("q_rad", "dq_rad_s", "tau_est_Nm")
           for joint in JOINTS]
    )


def csv_row(elapsed, sample):
    return [elapsed, *sample["quat"], *sample["rpy"], *sample["gyro"],
            *sample["accel"], *sample["q"], *sample["dq"], *sample["tau"]]


def positive_float(value):
    value = float(value)
    if not math.isfinite(value) or value <= 0:
        raise argparse.ArgumentTypeError("must be a positive finite number")
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=positive_float, default=15.0,
                        help="capture duration after first valid sample (seconds)")
    parser.add_argument("--startup-timeout", type=positive_float, default=8.0,
                        help="maximum wait for valid telemetry (seconds)")
    parser.add_argument("--csv", type=Path, help="optional new CSV file (no overwrite)")
    args = parser.parse_args()

    # Import lazily so the mathematical extraction can be tested without DDS.
    try:
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_
    except ImportError as exc:
        print(f"SDK2 import failed: {exc}. Activate the project virtual environment.",
              file=sys.stderr)
        return 2

    print("SIMULATION ONLY | DDS domain=1 | interface=lo | rt/lowstate")
    print("Read-only: no LowCmd publisher. Start MuJoCo first.")
    subscriber = None
    csv_file = None
    writer = None
    first = last = None
    count = rejected = 0
    max_gap = 0.0
    next_display = 0.0
    exit_code = 0

    try:
        ChannelFactoryInitialize(1, "lo")
        subscriber = ChannelSubscriber("rt/lowstate", LowState_)
        subscriber.Init()
        startup_deadline = time.monotonic() + args.startup_timeout
        if args.csv:
            args.csv.parent.mkdir(parents=True, exist_ok=True)
            csv_file = args.csv.open("x", newline="", encoding="utf-8")
            writer = csv.writer(csv_file)
            writer.writerow(csv_header())
        while True:
            now = time.monotonic()
            deadline = startup_deadline if first is None else first + args.duration
            if now >= deadline:
                break
            msg = subscriber.Read(timeout=min(0.25, deadline - now))
            if msg is None:
                continue
            try:
                sample = extract_sample(msg)
            except (AttributeError, TypeError, ValueError, OverflowError):
                rejected += 1
                continue
            now = time.monotonic()
            if first is None:
                first = now
                print("First valid Go2 LowState received.")
            if last is not None:
                max_gap = max(max_gap, now - last)
            last = now
            count += 1
            elapsed = now - first
            if writer:
                writer.writerow(csv_row(elapsed, sample))
            if elapsed >= next_display:
                angles_deg = tuple(math.degrees(angle) for angle in sample["rpy"])
                print(f"t={elapsed:6.2f}s | RPY [deg] = "
                      f"({angles_deg[0]:7.2f}, {angles_deg[1]:7.2f}, {angles_deg[2]:7.2f})"
                      f" | FR q [rad] = {tuple(round(v, 3) for v in sample['q'][:3])}")
                next_display = elapsed + 0.5
    except KeyboardInterrupt:
        print("\nCapture interrupted.")
        exit_code = 130
    except Exception as exc:
        print(f"Telemetry capture failed: {exc}", file=sys.stderr)
        exit_code = 2
    finally:
        if subscriber is not None:
            subscriber.Close()
        if csv_file is not None:
            csv_file.close()

    if count == 0:
        print(f"FAIL: no valid samples received (rejected={rejected}). "
              "Check MuJoCo, DDS domain 1 and loopback configuration.", file=sys.stderr)
        return 2

    rate = (count - 1) / (last - first) if count > 1 and last > first else 0.0
    if args.csv:
        print(f"CSV: {args.csv}")
    print(f"Samples: {count} | rejected: {rejected} | observed receive rate: {rate:.1f} Hz"
          f" | max host receive gap: {max_gap:.3f} s")
    if exit_code:
        return exit_code
    if count < 2 or (last - first) < args.duration * 0.8:
        print("FAIL: insufficient sustained feedback.")
        return 2
    print("PASS: received sustained, finite joint and IMU telemetry.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
