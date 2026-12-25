"""Local dual HyOpenArm / OpenArm workflow. See follow.md for wiring and units."""

import argparse
import json
import math
import time
from contextlib import ExitStack
from pathlib import Path

from lerobot.cameras.realsense import RealSenseCameraConfig
from lerobot.configs.dataset import DatasetRecordConfig
from lerobot.configs.video import RGBEncoderConfig
from lerobot.motors import MotorCalibration
from lerobot.robots.bi_openarm_follower import BiOpenArmFollower, BiOpenArmFollowerConfig
from lerobot.robots.openarm_follower import OpenArmFollowerConfigBase
from lerobot.teleoperators.bi_hyopenarm_leader import BiHyOpenArmLeader, BiHyOpenArmLeaderConfig
from lerobot.teleoperators.hyopenarm_leader import HyOpenArmLeaderConfigBase
from lerobot.utils.constants import HF_LEROBOT_CALIBRATION

SERIALS = {"top": "141322252011", "wrist_left": "260322272305", "wrist_right": "352122273643"}


def follower(port: str, side: str) -> OpenArmFollowerConfigBase:
    # Only this installation uses the 0.5 48 V models and gains.
    cfg = OpenArmFollowerConfigBase(port=port, side=side, use_can_fd=True)
    cfg.motor_config = {
        name: (tx, rx, model + "_48v" if model in ("dm4340", "dm4310") else model)
        for name, (tx, rx, model) in cfg.motor_config.items()
    }
    cfg.position_kp = [50.0, 50.0, 50.0, 50.0, 25.0, 8.0, 8.0, 8.0]
    cfg.position_kd = [1.0, 1.0, 1.0, 1.0, 0.5, 0.2, 0.2, 0.2]
    return cfg


def configs(args: argparse.Namespace):
    ports = [args.leader_left, args.leader_right, args.follower_left, args.follower_right]
    if len(set(ports)) != 4 or not all(p.strip() for p in ports):
        raise ValueError("Each arm needs a distinct CAN interface")
    cameras = {}
    if args.command in ("check", "record", "resume") or (args.command == "teleop" and args.display):
        serials = {name: getattr(args, name) for name in SERIALS}
        if len(set(serials.values())) != 3 or not all(s.strip() for s in serials.values()):
            raise ValueError("Three distinct RealSense serial numbers are required")
        cameras = {
            key: RealSenseCameraConfig(serial_number_or_name=serial, width=640, height=480, fps=30)
            for key, serial in serials.items()
        }
    leader = BiHyOpenArmLeaderConfig(
        id="my_bimanual_hyleader",
        calibration_dir=args.calibration_root / "teleoperators" / "hyopenarm_leader",
        left_arm_config=HyOpenArmLeaderConfigBase(port=args.leader_left),
        right_arm_config=HyOpenArmLeaderConfigBase(port=args.leader_right),
    )
    robot = BiOpenArmFollowerConfig(
        id="my_bimanual_follower",
        calibration_dir=args.calibration_root / "robots" / "openarm_follower",
        left_arm_config=follower(args.follower_left, "left"),
        right_arm_config=follower(args.follower_right, "right"),
        cameras=cameras,
    )
    return leader, robot


def calibration_files(config):
    for side in ("left", "right"):
        arm = getattr(config, f"{side}_arm_config")
        path = config.calibration_dir / f"{config.id}_{side}.json"
        yield side, arm, path


def check_files(config) -> bool:
    valid = True
    for side, arm, path in calibration_files(config):
        try:
            data = json.loads(path.read_text())
            # Some 0.5 files contain two identical entries for motor 8.
            if "joint_8" in data and data["joint_8"] == data.get("gripper"):
                del data["joint_8"]
            ok = (
                not path.with_suffix(".pending").exists()
                and set(data) == set(arm.motor_config)
                and all(
                    data[k]["id"] == motor[0]
                    and data[k]["range_min"] < data[k]["range_max"]
                    and "drive_mode" in data[k]
                    and "homing_offset" in data[k]
                    for k, motor in arm.motor_config.items()
                )
            )
        except (OSError, ValueError, KeyError, TypeError):
            ok = False
        print(side, arm.port, "CAN FD" if arm.use_can_fd else "CAN", path, "OK" if ok else "missing/invalid")
        valid &= ok
    return valid


def calibrate_arm(arm, buses) -> None:
    """Calibrate one supported arm at a time, without enabling the follower for motion."""
    with ExitStack() as cleanup:
        for bus in buses:
            bus.connect(handshake=False)
            cleanup.callback(bus.disconnect, disable_torque=True)
            bus.disable_torque()
        for bus in buses:
            for name in bus.motors:
                if not math.isfinite(bus.read("Present_Position", name)):
                    raise ValueError(f"Invalid position for {name}")
        if (
            input(
                f"{arm.id} ({arm.config.port}) 支撑手臂，垂直向下、夹爪闭合。输入 ZERO 写入电机零位，其他输入取消："
            ).strip()
            != "ZERO"
        ):
            raise SystemExit("Calibration cancelled")
        # A partial hardware reset invalidates any older file even if its IDs match.
        path = arm.calibration_fpath
        path.parent.mkdir(exist_ok=True, parents=True)
        pending = path.with_suffix(".pending")
        pending.write_text("Zero verification incomplete. Repeat calibration.\n")
        for bus in buses:
            bus.set_zero_position()
        time.sleep(0.1)
        calibration = {}
        for bus in buses:
            for name, motor in bus.motors.items():
                pos = bus.read("Present_Position", name)
                if not math.isfinite(pos) or abs(pos) > 2:
                    raise ValueError(f"{arm.id} {name}: zero verification failed ({pos} deg)")
                calibration[name] = MotorCalibration(
                    id=motor.id, drive_mode=0, homing_offset=0, range_min=-90, range_max=90
                )
        arm.calibration = calibration
        temp = path.with_suffix(".tmp")
        arm._save_calibration(temp)
        temp.replace(path)
        pending.unlink()
        print("Saved", path)


def recording(args, leader, robot):
    from lerobot.scripts.lerobot_record import RecordConfig

    if not args.task.strip():
        raise ValueError("Provide a nonempty --task")
    if args.episodes < 1 or args.seconds <= 0 or args.reset < 0:
        raise ValueError("Check --episodes, --seconds and --reset")
    root = args.root.expanduser().resolve()
    resume = args.command == "resume"
    if not resume and root.exists():
        raise FileExistsError(f"{root} exists. Choose a new root or use resume.")
    if resume:
        info = json.loads((root / "meta/info.json").read_text())
        if info["robot_type"] != robot.type or info["fps"] != 30 or info["total_episodes"] < 1:
            raise ValueError("Expected a nonempty 30 Hz dual OpenArm dataset")
    dataset = DatasetRecordConfig(
        repo_id=f"local/{root.name}",
        root=root,
        single_task=args.task.strip(),
        fps=30,
        num_episodes=args.episodes,
        episode_time_s=args.seconds,
        reset_time_s=args.reset,
        push_to_hub=False,
        no_stamp=True,
        video=True,
        streaming_encoding=False,
        rgb_encoder=RGBEncoderConfig(vcodec="h264", crf=18, preset="veryfast"),
    )
    return RecordConfig(
        robot=robot,
        teleop=leader,
        dataset=dataset,
        resume=resume,
        display_data=args.display,
        play_sounds=False,
        record_sent_action=True,
    )


def inspect_dataset(root: Path) -> None:
    """Offline check of every recorded control row and each camera stream."""
    import av
    import numpy as np
    import pyarrow.parquet as pq

    info = json.loads((root / "meta/info.json").read_text())
    if info["robot_type"] != "bi_openarm_follower" or info["fps"] != 30 or info["total_episodes"] < 1:
        raise ValueError("Expected a nonempty 30 Hz dual OpenArm dataset")
    expected = [
        f"{side}_{motor}.pos"
        for side in ("left", "right")
        for motor in [*(f"joint_{i}" for i in range(1, 8)), "gripper"]
    ]
    frames = 0
    episodes = 0
    next_frame = 0
    for file in sorted((root / "data").rglob("*.parquet")):
        for batch in pq.ParquetFile(file).iter_batches(batch_size=2048):
            for key in ("observation.state", "action"):
                values = np.asarray(batch.column(key).to_pylist())
                if (
                    info["features"][key]["names"] != expected
                    or values.shape != (len(batch), 16)
                    or not np.isfinite(values).all()
                ):
                    raise ValueError(f"Unexpected joint order or invalid values in {file} {key}")
            for ep, idx in zip(
                batch.column("episode_index").to_pylist(),
                batch.column("frame_index").to_pylist(),
                strict=True,
            ):
                if ep == episodes:
                    next_frame = 0
                    episodes += 1
                if ep != episodes - 1 or idx != next_frame:
                    raise ValueError(f"Missing frame in {file}")
                next_frame += 1
            frames += len(batch)
    if frames != info["total_frames"] or episodes != info["total_episodes"]:
        raise ValueError("Parquet counts disagree with metadata")
    for name in SERIALS:
        key = f"observation.images.{name}"
        count = 0
        for file in sorted((root / "videos" / key).rglob("*.mp4")):
            with av.open(str(file)) as video:
                for frame in video.decode(video=0):
                    if (frame.width, frame.height) != (640, 480):
                        raise ValueError(f"Unexpected resolution in {file}")
                    count += 1
        if count != frames:
            raise ValueError(f"{key} has {count} frames, expected {frames}")
    print(f"{root}: {episodes} episodes, {frames} frames, 16 positions, 16 targets, 3 RGB streams")


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "command",
        choices=("check", "inspect", "calibrate-leader", "calibrate-follower", "teleop", "record", "resume"),
    )
    for name, default in zip(
        ("leader-left", "leader-right", "follower-left", "follower-right"),
        ("can1", "can0", "can2", "can3"),
        strict=True,
    ):
        parser.add_argument("--" + name, default=default)
    for name, serial in SERIALS.items():
        parser.add_argument("--" + name.replace("_", "-"), default=serial)
    parser.add_argument("--calibration-root", type=Path, default=HF_LEROBOT_CALIBRATION)
    parser.add_argument("--side", choices=("left", "right", "both"), default="both")
    parser.add_argument("--display", action="store_true")
    parser.add_argument("--task", default="")
    parser.add_argument("--root", type=Path, default=Path("data/openarm_real"))
    parser.add_argument("--episodes", type=int, default=1)
    parser.add_argument("--seconds", type=int, default=60)
    parser.add_argument("--reset", type=int, default=30)
    args = parser.parse_args(argv)
    if args.side != "both" and not args.command.startswith("calibrate"):
        parser.error("--side is only for calibration")
    return args


def main(argv=None):
    args = parse_args(argv)
    if args.command == "inspect":
        inspect_dataset(args.root.expanduser().resolve())
        return
    leader, robot = configs(args)
    if args.command.startswith("calibrate"):
        is_leader = args.command == "calibrate-leader"
        device = BiHyOpenArmLeader(leader) if is_leader else BiOpenArmFollower(robot)
        for side in ("left", "right"):
            if args.side in (side, "both"):
                arm = getattr(device, f"{side}_arm")
                buses = (arm.robstride_bus, arm.damiao_bus) if is_leader else (arm.bus,)
                calibrate_arm(arm, buses)
        return
    leader_ok = check_files(leader)
    robot_ok = check_files(robot)
    for key, cam in robot.cameras.items():
        print(key, cam.serial_number_or_name, cam.width, cam.height, cam.fps)
    if not leader_ok or not robot_ok:
        raise SystemExit("Missing or incompatible calibrations. Check the paths and motor IDs before use.")
    if args.command == "check":
        return
    if args.command == "teleop":
        from lerobot.scripts.lerobot_teleoperate import TeleoperateConfig, teleoperate

        teleoperate(TeleoperateConfig(teleop=leader, robot=robot, fps=30, display_data=args.display))
    else:
        from lerobot.scripts.lerobot_record import record

        record(recording(args, leader, robot))


if __name__ == "__main__":
    main()
