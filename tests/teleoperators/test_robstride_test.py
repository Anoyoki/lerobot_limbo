import unittest
from unittest.mock import Mock, patch

import can

from lerobot.teleoperators.robstride_test import RobstrideTestConfig
from lerobot.teleoperators.robstride_test.robstride_test import decode, motor_rows


class FeedbackTests(unittest.TestCase):
    def test_motor_config(self):
        cfg = RobstrideTestConfig(port="can0")
        self.assertEqual(motor_rows(cfg), [("joint_1", 1, 1, "O6")])
        cfg.motor_config["joint_2"] = (2, 2, "O6", "robstride")
        with self.assertRaises(ValueError):
            motor_rows(cfg)
        cfg.motor_config = {"elbow": (3, 7, "O0", "robstride")}
        self.assertEqual(motor_rows(cfg), [("elbow", 3, 7, "O0")])
        cfg.motor_config = {"wrist": (5, 21, "dm4310", "damiao")}
        with self.assertRaises(ValueError):
            motor_rows(cfg)
        self.assertEqual(len(RobstrideTestConfig(port="can1").motor_config), 1)

    def test_reject(self):
        bus = Mock()
        for kw in [
            {"is_extended_id": True},
            {"is_error_frame": True},
            {"is_remote_frame": True},
            {"arbitration_id": 5},
            {"data": [2] * 8},
            {"data": [1] * 7},
        ]:
            msg = can.Message(**({"arbitration_id": 17, "data": [1] * 8, "is_extended_id": False} | kw))
            self.assertIsNone(decode(bus, {1: ("joint_1", 17)}, msg))
        bus._decode_motor_state.assert_not_called()

    @patch("lerobot.teleoperators.robstride_test.robstride_test.can.Bus")
    def test_factory(self, factory):
        from pathlib import Path
        from tempfile import TemporaryDirectory

        from lerobot.teleoperators import TeleoperatorConfig, make_teleoperator_from_config

        with TemporaryDirectory() as tmp:
            cfg = TeleoperatorConfig.get_choice_class("robstride_test")(
                port="can0", calibration_dir=Path(tmp), use_velocity_and_torque=True
            )
            device = make_teleoperator_from_config(cfg)
            bus = factory.return_value
            bus.recv.side_effect = [
                can.Message(arbitration_id=i, is_extended_id=False, data=[i, 128, 0, 128, 8, 0, 1, 44])
                for i in (5, 4, 3, 2, 1)
            ] + [None]
            device.connect()
            action = device.get_action()
            self.assertEqual(list(action), list(device.action_features))
            self.assertEqual(list(action), ["joint_1.pos", "joint_1.vel", "joint_1.torque"])
            with self.assertRaises(TimeoutError):
                device.get_action()
            device.disconnect()
            bus.send.assert_not_called()
            bus.shutdown.assert_called_once()


class SetupCanTests(unittest.TestCase):
    @patch("can.interface.Bus")
    @patch("lerobot.scripts.lerobot_setup_can.check_interface_status", return_value=(True, "UP", False))
    def test_setup_can_probe(self, status, factory):
        from lerobot.scripts import lerobot_setup_can as setup

        cfg = setup.CANSetupConfig(motor_ids=[1], robstride_host_id=17, use_fd=False)
        bus = factory.return_value

        def reply(arb, ident):
            return can.Message(
                arbitration_id=arb, is_extended_id=False, data=[ident, 128, 0, 128, 8, 0, 1, 44]
            )

        bus.recv.side_effect = [None, reply(17, 2), reply(18, 1), reply(17, 1), reply(17, 1)]
        result = setup.test_interface(cfg, "can0")
        self.assertTrue(result[1]["found"])
        self.assertEqual(result[1]["responses"][0][:2], (17, "018000800800012c"))
        self.assertEqual(
            [(c.args[0].arbitration_id, c.args[0].data[-1]) for c in bus.send.call_args_list],
            [(1, 252), (1, 253)],
        )
        bus.shutdown.assert_called_once()
