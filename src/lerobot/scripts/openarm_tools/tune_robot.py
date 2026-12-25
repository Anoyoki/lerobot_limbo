"""Whole-robot tracking trials for the two 48 V OpenArm followers."""

import argparse
import csv
import fcntl
import json
import math
import time
from contextlib import ExitStack
from datetime import datetime
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from lerobot.scripts.openarm_workflow import follower
from lerobot.robots.openarm_follower.config_openarm_follower import (
    LEFT_DEFAULT_JOINTS_LIMITS,
    RIGHT_DEFAULT_JOINTS_LIMITS,
)

PORTS = {"left": "can0", "right": "can1"}
RATE = 30
HEADERS = ["time_s", "target_deg", "actual_deg", "velocity_deg_s", "torque_nm"]


def target(t):
    """One-degree excursion: ramp out, hold, ramp back, hold."""
    return max(0.0, min(1.0, (t - 0.3) / 0.5, (2.3 - t) / 0.5))


def simulate(kp, kd):
    pos = vel = 0.0
    rows = []
    for i in range(100):
        t = i / RATE
        goal = target(t)
        torque = kp * math.radians(goal - pos) - kd * math.radians(vel)
        vel += (math.degrees(torque) - 3 * vel) / RATE
        pos += vel / RATE
        rows.append((t, goal, pos, vel, torque))
    return rows


class ActiveJoint:
    def __init__(self, bus, side, name, addr, reply, codec):
        self.bus = bus
        self.side = side
        self.name = name
        self.addr = addr
        self.reply = reply
        self.codec = codec
        self.model = codec._motor_types[name]
        self.limits = (LEFT_DEFAULT_JOINTS_LIMITS if side == "left" else RIGHT_DEFAULT_JOINTS_LIMITS)[name]

    def exchange(self, data, arbitration_id=None):
        import can

        addr = self.addr if arbitration_id is None else arbitration_id
        self.bus.send(
            can.Message(arbitration_id=addr, is_extended_id=False, is_fd=True, data=data), timeout=0.025
        )
        msg = self.bus.recv(0.025)
        if (
            msg is None
            or msg.is_error_frame
            or msg.arbitration_id != self.reply
            or len(msg.data) != 8
            or msg.data[0] & 15 != self.addr
        ):
            raise RuntimeError(f"{self.side} {self.name}: 缺少有效反馈")
        return msg.data[0] >> 4, self.codec._decode_motor_state(msg.data, self.model)

    def switch(self, enabled):
        from lerobot.motors.damiao.tables import CAN_CMD_DISABLE, CAN_CMD_ENABLE

        status, _ = self.exchange([255] * 7 + [CAN_CMD_ENABLE if enabled else CAN_CMD_DISABLE])
        if status != int(enabled):
            raise RuntimeError(f"{self.side} {self.name}: 电机状态确认失败 {status}")

    def command(self, goal, kp, kd):
        packet = self.codec._encode_mit_packet(self.model, kp, kd, goal, 0.0, 0.0)
        status, state = self.exchange(packet)
        pos, vel, _, mos, rotor = state
        if status != 1 or abs(pos - goal) > 3 or abs(vel) > 30 or max(mos, rotor) >= 60:
            raise RuntimeError(f"{self.side} {self.name}: 跟随超限 {state}")
        return state


def start_holds(stack, gains):
    import can
    from lerobot.motors import Motor, MotorNormMode
    from lerobot.motors.damiao import DamiaoMotorsBus
    from lerobot.motors.damiao.tables import CAN_CMD_REFRESH, CAN_PARAM_ID

    joints = {}
    for side, port in PORTS.items():
        cfg = follower(port, side)
        bus = stack.enter_context(
            can.Bus(
                interface="socketcan",
                channel=port,
                fd=True,
                can_filters=[
                    {"can_id": reply, "can_mask": 0x7FF, "extended": False}
                    for _, reply, _ in cfg.motor_config.values()
                ],
            )
        )
        for name, (addr, reply, model) in cfg.motor_config.items():
            motor = Motor(addr, model, MotorNormMode.DEGREES)
            motor.recv_id = reply
            motor.motor_type_str = model
            joint = ActiveJoint(bus, side, name, addr, reply, DamiaoMotorsBus(port, {name: motor}))
            status, feedback = joint.exchange([addr, 0, CAN_CMD_REFRESH, 0, 0, 0, 0, 0], CAN_PARAM_ID)
            joint.start = feedback[0]
            low, high = joint.limits
            if (
                status != 0
                or not low <= joint.start <= high
                or abs(feedback[1]) > 3
                or max(feedback[3:]) >= 60
            ):
                raise RuntimeError(f"{side} {name}: 启动姿态或状态异常")
            joints[side, addr] = joint
    for (side, addr), joint in joints.items():
        stack.callback(joint.switch, False)
        joint.switch(True)
        joint.command(joint.start, gains[side]["position_kp"][addr - 1], gains[side]["position_kd"][addr - 1])
    return joints


def measure(joints, gains, side, index, pair):
    selected = joints[side, index]
    low, high = selected.limits
    direction = 1 if high - selected.start >= selected.start - low else -1
    if not low <= selected.start + direction <= high:
        raise RuntimeError("测试目标超出限位")
    origin = time.monotonic()
    rows = []
    for i in range(100):
        due = origin + i / RATE
        time.sleep(max(0.0, due - time.monotonic()))
        t = time.monotonic() - origin
        for (arm, addr), joint in joints.items():
            goal = joint.start
            kp, kd = gains[arm]["position_kp"][addr - 1], gains[arm]["position_kd"][addr - 1]
            if joint is selected:
                goal += direction * target(t)
                kp, kd = pair
            feedback = joint.command(goal, kp, kd)
            if joint is selected:
                rows.append((time.monotonic() - origin, goal, *feedback[:3]))
        if time.monotonic() - due > 1 / RATE:
            raise RuntimeError("整机反馈超过一个控制周期")
    return rows


def assess(rows):
    t, goal, pos, vel, torque = np.array(rows).T
    direction = np.sign(goal[np.argmax(abs(goal - goal[0]))] - goal[0])
    hold = (t >= 0.9) & (t < 1.75)
    error = goal - pos
    return dict(
        rmse_deg=float(np.sqrt(np.mean(error**2))),
        overshoot_deg=float(max(0.0, np.max(-direction * error[hold]))),
        hold_error_deg=float(np.mean(np.abs(error[hold]))),
        peak_torque_nm=float(np.max(abs(torque))),
    )


def record(folder, key, label, rows, gains, previous=None):
    prefix = folder / (datetime.now().strftime("%Y%m%d_%H%M%S_%f") + "_" + key + "_" + label)
    with prefix.with_suffix(".csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(HEADERS)
        writer.writerows(rows)
    fig, axes = plt.subplots(2, 1, sharex=True, figsize=(8, 6))
    for title, data in ([("Baseline", previous)] if previous else []) + [(label, rows)]:
        t, goal, pos, vel, torque = np.array(data).T
        axes[0].plot(t, pos - goal[0], label=title)
        axes[1].plot(t, torque, label=title)
    axes[0].plot(t, goal - goal[0], "k--", label="Target")
    axes[0].set(
        ylabel="Relative angle (deg)", title=f"{folder.name} | {key} | Kp={gains[0]:g}, Kd={gains[1]:g}"
    )
    axes[1].set(xlabel="Time (s)", ylabel="Feedback torque (Nm)")
    for ax in axes:
        ax.legend()
        ax.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(prefix.with_suffix(".png"))
    plt.close(fig)
    print(prefix.with_suffix(".png"))
    metrics = assess(rows)
    prefix.with_suffix(".json").write_text(json.dumps(dict(kp=gains[0], kd=gains[1], **metrics), indent=2))
    return metrics


def save(folder, state):
    path = folder / "gains.json"
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(state, indent=2) + "\n")
    temp.replace(path)
    args = [
        f"--robot.{side}_arm_config.{k}='{json.dumps(v)}'" for side in PORTS for k, v in state[side].items()
    ]
    temp = folder / "args.tmp"
    temp.write_text((" " + chr(92) + "\n").join(args) + "\n")
    temp.replace(folder / "args.txt")


def run(args, folder, stack, plots):
    path = folder / "gains.json"
    if path.exists():
        state = json.loads(path.read_text())
    else:
        state = {"tested": []}
        for side, port in PORTS.items():
            cfg = follower(port, side)
            state[side] = dict(position_kp=cfg.position_kp, position_kd=cfg.position_kd)
    joints = None
    pending = args.joint or len(state["tested"]) < 16
    if args.live and pending:
        if input("确认两臂处于可安全失能的起始姿态、行程清空。输入 RUN 后双臂主动保持并连续测试：") != "RUN":
            return
        joints = start_holds(stack, state)

    def evaluate(key, label, rows, pair, previous=None):
        plots.append((folder, key.replace(":", "_"), label, rows, pair, previous))
        return assess(rows)

    for side in PORTS:
        for index in range(1, 9):
            key = f"{side}:{index}"
            if args.joint and args.joint != key or not args.joint and key in state["tested"]:
                continue
            kp_list, kd_list = (state[side][k] for k in ("position_kp", "position_kd"))
            i = index - 1
            gains = kp_list[i], kd_list[i]

            def trial(pair, label):
                if not args.live:
                    return simulate(*pair)
                return measure(joints, state, side, index, pair)

            baseline = trial(gains, "baseline")
            metrics = evaluate(key, "baseline", baseline, gains)
            print(key, metrics)
            candidate = None
            if metrics["overshoot_deg"] > 0.12:
                candidate = (gains[0], round(gains[1] * 1.05, 4))
            elif metrics["hold_error_deg"] > 0.15:
                candidate = (round(gains[0] * 1.05, 4), gains[1])
            if candidate:
                initial = follower(PORTS[side], side)
                if (
                    candidate[0] > 1.25 * initial.position_kp[i]
                    or candidate[1] > 1.25 * initial.position_kd[i]
                ):
                    print("已达本工具试调上限，保留现值")
                    candidate = None
            if candidate:
                rows = trial(candidate, "candidate")
                comparable = abs(rows[0][1] - baseline[0][1]) < 0.3 and (
                    (rows[35][1] - rows[0][1]) * (baseline[35][1] - baseline[0][1]) > 0
                )
                new = evaluate(key, "candidate", rows, candidate, baseline)
                print(key, candidate, new)
                if (
                    comparable
                    and new["rmse_deg"] < 0.95 * metrics["rmse_deg"]
                    and new["overshoot_deg"] <= metrics["overshoot_deg"] + 0.03
                    and new["peak_torque_nm"] <= 1.1 * metrics["peak_torque_nm"] + 0.02
                ):
                    kp_list[i], kd_list[i] = candidate
                    print("采用候选参数")
                else:
                    print("对照未达到采用标准，保留基准")
            if key not in state["tested"]:
                state["tested"].append(key)
            save(folder, state)
    save(folder, state)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--live", action="store_true", help="实机模式，默认运行离线演示")
    parser.add_argument("--joint", choices=[f"{s}:{i}" for s in PORTS for i in range(1, 9)])
    parser.add_argument("--output", type=Path, default=Path("data/openarm_tuning"))
    args = parser.parse_args()
    folder = args.output / ("hardware" if args.live else "simulation")
    folder.mkdir(parents=True, exist_ok=True)
    with (folder / ".lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        plots = []
        try:
            with ExitStack() as stack:
                run(args, folder, stack, plots)
        finally:
            for plot in plots:
                record(*plot)


if __name__ == "__main__":
    main()
