"""One bounded RS04 bench trial. Offline unless explicitly armed."""

import argparse
import csv
import json
import math
import subprocess
import time
from dataclasses import asdict, dataclass
from pathlib import Path

import can

from lerobot.motors.robstride.tables import MotorType
from lerobot.teleoperators.robstride_test import RobstrideTestConfig
from lerobot.teleoperators.robstride_test.robstride_test import (
    build_decoder,
    decode,
    motor_rows,
)

ON = bytes.fromhex("fffffffffffffffc")
OFF = bytes.fromhex("fffffffffffffffd")
CFG = RobstrideTestConfig(port="can0", host_id=17, motor_config={"joint_1": (1, 1, "O4", "robstride")})
driver, lookup = build_decoder(CFG, motor_rows(CFG))


@dataclass(frozen=True)
class Settings:
    kp: float = 12.3
    kd: float = 0.5
    amplitude: float = 3.0
    frequency: float = 0.1
    cycles: int = 2
    preview_only: bool = False

    @property
    def wide(self):
        return (self.amplitude, self.frequency, self.cycles, self.kp, self.kd) == (10, 0.025, 1, 12.3, 0.5)

    def __post_init__(self):
        if self.wide:
            return
        for name, low, high in (
            ("kp", 1.23, 12.3),
            ("kd", 0.025, 0.5),
            ("amplitude", 0.05, 90 if self.preview_only else 3),
            ("frequency", 0.025 if self.preview_only else 0.05, 0.1),
        ):
            if not low <= getattr(self, name) <= high:
                raise ValueError(f"{name} must be in [{low}, {high}]")
        maximum = 40 if self.preview_only else 20
        if self.cycles not in (1, 2) or self.duration > maximum:
            raise ValueError(f"Use 1 or 2 cycles with total duration <= {maximum} s")

    @property
    def duration(self):
        return self.cycles / self.frequency

    def target(self, center, t):
        return center + self.amplitude * math.sin(math.tau * self.frequency * min(t, self.duration))

    def packet(self, q):
        return bytes(driver._encode_mit_packet(MotorType.O4, self.kp, self.kd, q, 0, 0))

    def gains(self):
        data = self.packet(0)
        return ((data[3] & 15) * 256 + data[4]) * 5000 / 4095, (data[5] * 16 + (data[6] >> 4)) * 100 / 4095


class FeedbackError(RuntimeError):
    def __init__(self, reason, raw, state):
        self.raw = raw.hex()
        self.state = tuple(map(float, state))
        super().__init__(f"{reason}: {self.raw} {self.state}")


def exchange(bus, payload):
    bus.send(can.Message(arbitration_id=1, is_extended_id=False, data=payload), timeout=0.005)
    msg = bus.recv(0.012)
    feedback = None if msg is None or msg.is_fd else decode(driver, lookup, msg)
    if not feedback:
        raise RuntimeError("Missing or unexpected feedback")
    d = msg.data
    q, v, torque, _ = feedback[1]
    temp = ((d[6] & 15) * 256 + d[7]) / 10
    mode = d[6] >> 6
    for exceeded, reason in (
        (d[6] & 48, "Fault or warning"),
        (mode == 1, "Calibration mode"),
        (temp > 55, "Temperature > 55 C"),
        (abs(torque) > 2, "Torque magnitude > 2 Nm"),
        (abs(q) > 715, "Position magnitude > 715 deg"),
    ):
        if exceeded:
            raise FeedbackError(reason, d, (q, v, torque, temp))
    return mode, q, v, torque, temp


def stop(bus):
    for _ in range(3):
        try:
            if exchange(bus, OFF)[0] == 0:
                print("Reset feedback received", flush=True)
                return
        except (can.CanError, RuntimeError) as exc:
            print(exc, flush=True)
        time.sleep(0.01)
    raise RuntimeError("Disable unconfirmed. Cut motor power.")


def trial(bus, rows, settings, report):
    if settings.preview_only:
        raise ValueError("Preview cannot control a motor")
    try:
        samples = []
        for _ in range(20):
            time.sleep(0.025)
            mode, q, v, *_ = exchange(bus, OFF)
            if mode:
                raise RuntimeError("Reset not confirmed")
            samples.append((q, v))
        angles, speeds = zip(*samples, strict=True)
        center = sum(angles) / len(samples)
        if max(angles) - min(angles) > 0.06 or abs(sum(speeds) / len(samples)) > 1:
            raise RuntimeError("Not stationary in reset")
        if settings.wide and abs(center) + settings.amplitude >= 715:
            raise RuntimeError("Trajectory outside position limits")
        report["center_deg"] = center
        print(f"Center {center:.3f} deg", flush=True)
        mode, q, v, *_ = exchange(bus, ON)
        if abs(q - center) > 0.3:
            raise RuntimeError("Unexpected movement on enable")
        for _ in range(3):
            time.sleep(0.01)
            mode, q, v, *_ = exchange(bus, settings.packet(center))
            if abs(q - center) > 0.4:
                raise RuntimeError("Unexpected startup movement")
        if mode != 2:
            raise RuntimeError("Run mode not confirmed")
        start = time.monotonic()
        for i in range(math.ceil(settings.duration * 60) + 1):
            time.sleep(max(0, start + i / 60 - time.monotonic()))
            t = time.monotonic() - start
            if t - i / 60 > 0.010:
                raise RuntimeError("Missed scheduling deadline")
            goal = settings.target(center, t)
            report["last_command"] = {"time_s": t, "target_deg": goal}
            mode, q, v, torque, temp = exchange(bus, settings.packet(goal))
            rows.append((t, goal, q, v, torque, temp))
            if mode != 2 or abs(q - center) > (10 if settings.wide else 4):
                raise RuntimeError(f"Travel or mode violation {mode=} {q=} {center=}")
            if i % 120 == 0:
                print(f"{t:.2f}s target {goal:.2f} actual {q:.2f}", flush=True)
        report["status"] = "completed"
    except BaseException as exc:
        report["status"] = str(exc) or type(exc).__name__
        if isinstance(exc, FeedbackError):
            report["fault_frame"] = exc.raw
            report["fault_feedback"] = dict(zip(COLUMNS[2:], exc.state, strict=True))
        raise
    finally:
        report["reset_confirmed"] = False
        stop(bus)
        report["reset_confirmed"] = True


COLUMNS = ("time_s", "target_deg", "actual_deg", "deg_s", "Nm", "temp_C")


def analyze(path, output=None):
    import numpy as np
    from matplotlib.figure import Figure

    with path.open() as f:
        reader = csv.reader(f)
        if next(reader, None) != list(COLUMNS):
            raise ValueError("Expected an RS04 sine CSV")
        data = np.asarray(list(reader), dtype=float)
    if len(data) < 2 or not np.isfinite(data).all() or np.any(np.diff(data[:, 0]) <= 0):
        raise ValueError("Need at least two finite samples with increasing time")
    t, g, q, v, m, _ = data.T
    hz = (len(t) - 1) / (t[-1] - t[0])
    rmse = np.sqrt(np.mean((q - g) ** 2))
    print(f"{len(t)} samples, {hz:.3f} Hz, RMSE {rmse:.3f} deg, max error {max(abs(g - q)):.3f} deg")
    fig = Figure(figsize=(10, 8), layout="constrained")
    a, b, c = fig.subplots(3, 1, sharex=True)
    fig.suptitle(f"RS04    /    {hz:.2f} Hz    /    Tracking RMSE {rmse:.2f}°", fontsize=16)
    a.plot(t, g, "--", color="#416793", label="Target")
    a.plot(t, q, color="#007969", label="Measured")
    b.plot(t, v, color="#94a8c3", lw=0.9, label="Motor feedback")
    if len(t) > 6:
        velocity = (q[6:] - q[:-6]) / (t[6:] - t[:-6])
        b.plot(
            (t[6:] + t[:-6]) / 2,
            velocity,
            color="#006950",
            label="Position difference (6 intervals)",
        )
        print(f"Last six intervals: {velocity[-1]:.3f} deg/s")
    for limit in (-10, 10):
        b.axhline(limit, ls="--", color="#b84230", lw=1)
    c.plot(t, m, color="#95601b", label="Feedback torque")
    c.set_xlabel("Time (s)")
    for ax, label in zip((a, b, c), ("Position (deg)", "Speed (deg/s)", "Torque (Nm)"), strict=True):
        ax.set_ylabel(label)
        ax.grid(alpha=0.18)
        ax.legend(loc="upper left", bbox_to_anchor=(0, 1.24), ncol=2, frameon=False)
        ax.margins(x=0.01)
    output = output or path.with_suffix(".tracking.png")
    with output.open("xb") as f:
        fig.savefig(f, format="png", dpi=150)
    print(output)


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, epilog="Hardware exception: ±10 deg only at 0.025 Hz, 1 cycle, default gains."
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--run-fixed-unloaded-rs04", action="store_true")
    mode.add_argument("--analyze", type=Path, metavar="CSV", help="Plot existing data offline")
    parser.add_argument("--output", type=Path, help="New PNG file for --analyze")
    parser.add_argument("--kp", type=float, default=12.3)
    parser.add_argument("--kd", type=float, default=0.5)
    parser.add_argument("--amplitude", type=float, help="Degrees (default 90 offline, 3 on hardware)")
    parser.add_argument(
        "--frequency", type=float, default=0.1, help="Hz (0.025 to 0.1 offline, 0.05 to 0.1 on hardware)"
    )
    parser.add_argument(
        "--cycles", type=int, default=2, help="1 or 2; maximum 40 s offline, 20 s on hardware"
    )
    args = parser.parse_args()
    if args.analyze:
        try:
            analyze(args.analyze, args.output)
        except (ValueError, OSError, ImportError) as exc:
            parser.error(str(exc))
        return
    if args.output:
        parser.error("--output requires --analyze")
    try:
        settings = Settings(
            args.kp,
            args.kd,
            args.amplitude if args.amplitude is not None else (3 if args.run_fixed_unloaded_rs04 else 90),
            args.frequency,
            args.cycles,
            preview_only=not args.run_fixed_unloaded_rs04,
        )
    except ValueError as exc:
        parser.error(str(exc))
    kp, kd = settings.gains()
    print(f"{settings} encoded Kp={kp:.4f} Kd={kd:.4f}, duration={settings.duration:.2f} s")
    if not args.run_fixed_unloaded_rs04:
        for i in range(math.ceil(settings.duration * 60) + 1):
            q = settings.target(170, i / 60)
            p = settings.packet(q)
            if abs(q - 170) > settings.amplitude + 1e-9 or len(p) != 8 or p in (ON, OFF):
                raise RuntimeError("Invalid offline trajectory")
        print(
            f"Offline trajectory only: ±{settings.amplitude:g} deg, peak target speed {math.tau * settings.frequency * settings.amplitude:.3f} deg/s"
        )
        return
    info = subprocess.check_output(["ip", "-details", "link", "show", "can0"], text=True)
    if not all(x in info for x in ("mtu 16 ", "state UP", "bitrate 1000000 ", "can state ERROR-ACTIVE")):
        raise RuntimeError("Check can0")
    rows = []
    report = {
        "settings": asdict(settings),
        "encoded_kp": kp,
        "encoded_kd": kd,
        "status": "not started",
    }
    path = Path.home() / f"rs04-sine-{time.time_ns()}.csv"
    try:
        with path.open("x") as f:
            try:
                with can.Bus(interface="socketcan", channel="can0", ignore_config=True) as bus:
                    if bus.recv(0.1) is not None:
                        raise RuntimeError("Bus already active")
                    trial(bus, rows, settings, report)
            finally:
                writer = csv.writer(f)
                writer.writerow(COLUMNS)
                writer.writerows(rows)
                f.flush()
                print(path, len(rows), flush=True)
                with path.with_suffix(".json").open("x") as log:
                    json.dump(report, log, indent=2)
    except (RuntimeError, can.CanError, KeyboardInterrupt) as exc:
        raise SystemExit(str(exc) or "Interrupted") from exc
    finally:
        if report.get("reset_confirmed") and len(rows) > 1:
            try:
                analyze(path)
            except (ImportError, OSError, RuntimeError, ValueError) as exc:
                print(f"Plot skipped: {exc}")


if __name__ == "__main__":
    main()
