import math
import time
from typing import TYPE_CHECKING, Any

from lerobot.utils.import_utils import _can_available, require_package

from ..teleoperator import Teleoperator
from .config_robstride_test import RobstrideTestConfig
from .motor_test import build_decoder, config as motor_rows, decode

if TYPE_CHECKING or _can_available:
    import can


class RobstrideTest(Teleoperator):
    """Passive MIT feedback source. No enable, calibration or motion commands."""

    config_class = RobstrideTestConfig
    name = "robstride_test"

    def __init__(self, config: RobstrideTestConfig):
        self.bus = None
        if not config.port or not math.isfinite(config.timeout_s) or config.timeout_s <= 0:
            raise ValueError("需要有效的 port 和正数 timeout_s")
        super().__init__(config)
        self.config = config
        self.rows = motor_rows(config)
        self.driver, self.lookup = build_decoder(config, self.rows)

    @property
    def action_features(self) -> dict[str, type]:
        keys = ("pos", "vel", "torque") if self.config.use_velocity_and_torque else ("pos",)
        return {f"{name}.{key}": float for name, *_ in self.rows for key in keys}

    @property
    def feedback_features(self) -> dict[str, type]:
        return {}

    @property
    def is_connected(self) -> bool:
        return self.bus is not None

    @property
    def is_calibrated(self) -> bool:
        return True

    def connect(self, calibrate: bool = True) -> None:
        require_package("python-can", extra="robstride", import_name="can")
        if self.is_connected:
            raise RuntimeError("Already connected")
        self.bus = can.Bus(
            interface="socketcan", channel=self.config.port, fd=self.config.use_can_fd, ignore_config=True
        )

    def configure(self) -> None:
        """Use the existing SocketCAN configuration."""

    def calibrate(self) -> None:
        """Read-only monitor requires no calibration."""

    def get_action(self) -> dict[str, float]:
        if self.bus is None:
            raise RuntimeError("Not connected")
        deadline = time.monotonic() + self.config.timeout_s
        pending = {name for name, *_ in self.rows}
        out = {}
        while pending:
            remaining = deadline - time.monotonic()
            if remaining <= 0 or (msg := self.bus.recv(remaining)) is None:
                raise TimeoutError(f"Missing RobStride feedback: {sorted(pending)}")
            result = decode(self.driver, self.lookup, msg)
            if result is None:
                continue
            name, (pos, vel, tau, _) = result
            out[f"{name}.pos"] = float(pos)
            if self.config.use_velocity_and_torque:
                out[f"{name}.vel"] = float(vel)
                out[f"{name}.torque"] = float(tau)
            pending.discard(name)
        return {key: out[key] for key in self.action_features}

    def send_feedback(self, feedback: dict[str, Any]) -> None:
        """No outbound feedback."""

    def disconnect(self) -> None:
        if self.bus is not None:
            self.bus.shutdown()
            self.bus = None
