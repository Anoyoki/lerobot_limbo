import json
import unittest
from unittest.mock import Mock, patch

import can

from lerobot.scripts import lerobot_robstride_sine as sine


def frame(raw):
    return can.Message(arbitration_id=17, is_extended_id=False, data=bytes.fromhex(raw))


class SineTests(unittest.TestCase):
    def test_bounds(self):
        for params in (
            {"kp": float("nan")},
            {"kd": 0},
            {"amplitude": 4},
            {"frequency": 0.2},
            {"cycles": 3},
            {"frequency": 0.05, "cycles": 2},
        ):
            with self.subTest(params=params), self.assertRaises(ValueError):
                sine.Settings(**params)

    def test_wide_preview(self):
        cfg = sine.Settings(amplitude=90, frequency=0.025, cycles=1, preview_only=True)
        self.assertAlmostEqual(cfg.target(170, 10), 260)
        self.assertAlmostEqual(cfg.target(170, 30), 80)
        with self.assertRaises(ValueError):
            sine.Settings(amplitude=90, frequency=0.025, cycles=1)
        bus = Mock()
        with self.assertRaises(ValueError):
            sine.trial(bus, [], cfg, {})
        bus.send.assert_not_called()
        with self.assertRaises(ValueError):
            sine.Settings(amplitude=10)

    def test_wide_hardware_profile(self):
        cfg = sine.Settings(amplitude=10, frequency=0.025, cycles=1)
        self.assertTrue(cfg.wide)
        self.assertEqual(cfg.duration, 40)
        for change in ({"frequency": 0.05}, {"cycles": 2}, {"kp": 10}, {"amplitude": 11}):
            with self.assertRaises(ValueError):
                sine.Settings(**({"amplitude": 10, "frequency": 0.025, "cycles": 1} | change))

    @patch.object(sine.time, "sleep")
    def test_tracking_error_and_overspeed_are_logged(self, _sleep) -> None:
        bus = Mock()
        reset = frame("019e327ff7ff0118")
        active = frame("019e327ff7ff8118")
        overspeed = frame("019e327e77f88118")
        bus.recv.side_effect = [reset] * 20 + [active] * 5 + [overspeed, None, reset]
        report, rows = {}, []
        with (
            patch.object(sine.time, "monotonic", side_effect=[0, 0, 0, 0, 1 / 60, 1 / 60, 2 / 60]),
            patch.object(sine.Settings, "target", return_value=174),
            self.assertRaisesRegex(RuntimeError, "Missing or unexpected feedback"),
        ):
            sine.trial(bus, rows, sine.Settings(amplitude=10, frequency=0.025, cycles=1), report)
        self.assertEqual(len(rows), 2)
        self.assertGreater(abs(rows[1][3]), 10)
        self.assertGreater(abs(rows[0][1] - rows[0][2]), 3.2)
        self.assertTrue(report["reset_confirmed"])
        self.assertEqual(bytes(bus.send.call_args.args[0].data), sine.OFF)

    def test_trajectory(self):
        cfg = sine.Settings(amplitude=1, frequency=0.05, cycles=1, kp=6, kd=0.25)
        self.assertAlmostEqual(cfg.target(170, 5), 171)
        self.assertAlmostEqual(cfg.target(170, 20), 170)
        self.assertNotEqual(cfg.packet(170), sine.Settings().packet(170))
        self.assertAlmostEqual(sine.Settings().gains()[0], 12.21, places=3)

    @patch.object(sine.time, "sleep")
    def test_stop(self, _sleep):
        for event in (None, frame("019de37e77f89118"), frame("029e327ff7ff8118")):
            bus = Mock()
            reset = frame("019e327ff7ff0118")
            running = frame("019e327ff7ff8118")
            bus.recv.side_effect = [reset] * 20 + [running] * 4 + [event, reset]
            report = {}
            with self.assertRaises(RuntimeError):
                sine.trial(bus, [], sine.Settings(), report)
            self.assertEqual(bytes(bus.send.call_args.args[0].data), sine.OFF)
            self.assertTrue(report["reset_confirmed"])
            json.dumps(report)
            if event and event.data[0] == 1:
                self.assertEqual(report["fault_frame"], "019de37e77f89118")
                self.assertLess(report["fault_feedback"]["deg_s"], -10)

    @patch.object(sine.can, "Bus")
    def test_default_offline(self, bus):
        with patch("sys.argv", ["sine"]):
            sine.main()
        bus.assert_not_called()
