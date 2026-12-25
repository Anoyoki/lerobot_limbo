"""Offline integration checks. Never open a physical CAN interface or camera."""

from unittest.mock import Mock

import numpy as np
import pytest

from lerobot.scripts import openarm_workflow as flow

pytestmark = [pytest.mark.dataset, pytest.mark.hardware]


def test_profile(tmp_path):
    args = flow.parse_args(["check", "--calibration-root", str(tmp_path)])
    leader, robot = flow.configs(args)
    assert [
        leader.left_arm_config.port,
        leader.right_arm_config.port,
        robot.left_arm_config.port,
        robot.right_arm_config.port,
    ] == ["can1", "can0", "can2", "can3"]
    assert not leader.left_arm_config.use_can_fd and robot.right_arm_config.use_can_fd
    assert robot.left_arm_config.motor_config["joint_3"][2] == "dm4340_48v"
    assert robot.left_arm_config.position_kp[-1] == 8
    assert not flow.check_files(leader)
    args.leader_right = "can2"
    with pytest.raises(ValueError):
        flow.configs(args)


def test_zero_and_legacy(tmp_path, monkeypatch):
    import json

    args = flow.parse_args(["calibrate-leader", "--calibration-root", str(tmp_path)])
    cfg, _ = flow.configs(args)
    dev = flow.BiHyOpenArmLeader(cfg)
    monkeypatch.setattr("builtins.input", lambda prompt: "ZERO")
    for arm in (dev.left_arm, dev.right_arm):
        buses = [Mock(motors=b.motors) for b in arm.buses.values()]
        for b in buses:
            b.read.return_value = 0.0
        flow.calibrate_arm(arm, buses)
        for b in buses:
            b.connect.assert_called_once_with(handshake=False)
            b.set_zero_position.assert_called_once()
            b.disconnect.assert_called_once_with(disable_torque=True)
        data = json.loads(arm.calibration_fpath.read_text())
        assert len(data) == 8
        data["joint_8"] = data["gripper"]
        arm.calibration_fpath.write_text(json.dumps(data))
    assert flow.check_files(cfg)
    data["joint_8"] = {"id": 7}
    arm.calibration_fpath.write_text(json.dumps(data))
    assert not flow.check_files(cfg)


def test_failed_zero(tmp_path, monkeypatch):
    _, cfg = flow.configs(flow.parse_args(["calibrate-follower", "--calibration-root", str(tmp_path)]))
    arm = flow.BiOpenArmFollower(cfg).left_arm
    monkeypatch.setattr("builtins.input", lambda prompt: "ZERO")
    bus = Mock(motors=arm.bus.motors)
    bus.read.side_effect = [0.0] * 8 + [20.0]
    with pytest.raises(ValueError, match="verification"):
        flow.calibrate_arm(arm, [bus])
    assert not arm.calibration_fpath.exists()
    assert arm.calibration_fpath.with_suffix(".pending").exists()
    bus.disconnect.assert_called_once()


def test_record_and_resume(tmp_path, monkeypatch):
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    from lerobot.scripts import lerobot_record as rec, lerobot_teleoperate as tele

    root = tmp_path / "capture"
    argv = ["--calibration-root", str(tmp_path), "--root", str(root), "--task", "苹果入盘"]
    args = flow.parse_args(["record", *argv])
    leader, robot = flow.configs(args)
    # Keep the camera keys but substitute frames and motor states at the hardware boundary.
    monkeypatch.setattr("can.interface.Bus", Mock(side_effect=AssertionError("hardware access")))
    monkeypatch.setattr(
        "lerobot.robots.openarm_follower.openarm_follower.make_cameras_from_configs",
        lambda configs: {
            k: Mock(
                is_connected=True,
                use_rgb=True,
                read_latest=Mock(return_value=np.full((480, 640, 3), 100, np.uint8)),
            )
            for k in configs
        },
    )
    monkeypatch.setattr(flow.BiHyOpenArmLeader, "connect", lambda self: None)
    monkeypatch.setattr(flow.BiOpenArmFollower, "connect", lambda self: None)
    monkeypatch.setattr(flow.BiHyOpenArmLeader, "disconnect", lambda self: None)
    monkeypatch.setattr(flow.BiOpenArmFollower, "disconnect", lambda self: None)

    def states(self):
        return {k: {"position": 100.0 if k == "joint_1" else 0.0} for k in self.motors}

    sent = []
    for cls in ("lerobot.motors.damiao.DamiaoMotorsBus", "lerobot.motors.robstride.RobstrideMotorsBus"):
        monkeypatch.setattr(cls + ".is_connected", property(lambda self: True))
        monkeypatch.setattr(cls + ".sync_read_all_states", states)
        monkeypatch.setattr(cls + ".disconnect", lambda *a, **kw: None)
    monkeypatch.setattr(
        "lerobot.motors.damiao.DamiaoMotorsBus._mit_control_batch", lambda self, cmd: sent.append(cmd)
    )
    monkeypatch.setattr(
        rec,
        "init_keyboard_listener",
        lambda: (None, {"exit_early": False, "rerecord_episode": False, "stop_recording": False}),
    )
    tele.teleoperate(tele.TeleoperateConfig(teleop=leader, robot=robot, teleop_time_s=0.03, fps=30))
    assert sent and sent[0]["joint_1"][2] == 75.0
    for command in ["record", "resume"]:
        args = flow.parse_args([command, *argv])
        cfg = flow.recording(args, leader, robot)
        assert not cfg.dataset.push_to_hub
        cfg.dataset.episode_time_s = 0.3
        rec.record(cfg)
        with pytest.raises(FileExistsError):
            flow.recording(flow.parse_args(["record", *argv]), leader, robot)
    ds = LeRobotDataset("local/capture", root=root, video_backend="pyav")
    assert ds.num_episodes == 2
    flow.main(["inspect", "--root", str(root)])
    for i in [0, len(ds) - 1]:
        row = ds[i]
        assert row["observation.state"].shape == row["action"].shape == (16,)
        assert row["observation.state"][0] == 100 and row["action"][0] == 75
        assert row["task"] == "苹果入盘"
        for name in flow.SERIALS:
            assert row[f"observation.images.{name}"].shape == (3, 480, 640)


def test_bimanual_connect_failure(tmp_path, monkeypatch):
    _, cfg = flow.configs(flow.parse_args(["calibrate-follower", "--calibration-root", str(tmp_path)]))
    dev = flow.BiOpenArmFollower(cfg)
    for arm in (dev.left_arm, dev.right_arm):
        arm.bus = Mock(is_connected=False)
    dev.left_arm.connect = Mock()
    dev.left_arm.disconnect = Mock()
    dev.right_arm.bus.connect.side_effect = ConnectionError("right offline")
    with pytest.raises(ConnectionError, match="right offline"):
        dev.connect()
    dev.left_arm.disconnect.assert_called_once()


def test_camera_failure(tmp_path):
    _, cfg = flow.configs(flow.parse_args(["calibrate-follower", "--calibration-root", str(tmp_path)]))
    arm = flow.BiOpenArmFollower(cfg).left_arm
    arm.bus = Mock(is_connected=False)
    arm.cameras = {"top": Mock(), "wrist": Mock()}
    arm.cameras["wrist"].connect.side_effect = RuntimeError("no camera")
    with pytest.raises(RuntimeError, match="no camera"):
        arm.connect(calibrate=False)
    arm.bus.disconnect.assert_called_once()
    arm.cameras["top"].disconnect.assert_called_once()


def test_handshake_failure(tmp_path, monkeypatch):
    _, cfg = flow.configs(flow.parse_args(["calibrate-follower", "--calibration-root", str(tmp_path)]))
    bus = flow.BiOpenArmFollower(cfg).left_arm.bus
    interface = Mock()
    monkeypatch.setattr("can.interface.Bus", Mock(return_value=interface))
    bus._handshake = Mock(side_effect=RuntimeError("missing feedback"))
    bus.disable_torque = Mock()
    with pytest.raises(ConnectionError, match="missing feedback"):
        bus.connect()
    bus.disable_torque.assert_called_once()
    interface.shutdown.assert_called_once()
    assert not bus.is_connected
