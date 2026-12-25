import math
import time
from typing import TYPE_CHECKING, Any

from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.robstride.robstride import RobstrideMotorsBus
from lerobot.motors.robstride.tables import MotorType
from lerobot.utils.import_utils import _can_available, require_package

from ..teleoperator import Teleoperator
from .config_robstride_test import RobstrideTestConfig

if TYPE_CHECKING or _can_available:
    import can


def motor_rows(cfg: RobstrideTestConfig) -> list[tuple[str, int, int, str]]:
    if len(cfg.motor_config) != 1:
        raise ValueError("robstride_test 仅支持配置一台电机")
    name, (tx, rx, model, kind) = next(iter(cfg.motor_config.items()))
    if not name or kind != "robstride":
        raise ValueError("请提供关节名称并使用 robstride 总线")
    model = model.upper().replace("RS0", "O")
    if model not in MotorType.__members__:
        raise ValueError(f"未知型号 {model}，支持 {list(MotorType.__members__)}")
    if not (1 <= tx <= 255 and 1 <= rx <= 255):
        raise ValueError("MIT 电机 ID 请使用 1 至 255")
    if cfg.host_id is not None and not 0 <= cfg.host_id <= 0x7FF:
        raise ValueError("主机 ID 应为 11 位标准帧 ID")
    return [(name, tx, rx, model)]


def decode(bus, lookup, msg):
    if msg.is_extended_id or msg.is_error_frame or msg.is_remote_frame or len(msg.data) != 8 or msg.dlc != 8:
        return None
    match = lookup.get(msg.data[0])
    if not match or msg.arbitration_id != match[1]:
        return None
    return match[0], bus._decode_motor_state(msg.data)


def build_decoder(args: RobstrideTestConfig, rows):
    motors = {
        name: Motor(tx, model, MotorNormMode.DEGREES, motor_type_str=model, recv_id=rx)
        for name, tx, rx, model in rows
    }
    lookup = {rx: (name, rx if args.host_id is None else args.host_id) for name, _, rx, _ in rows}
    # Construct the LeRobot decoder only. Never connect or poll the motor driver.
    driver = RobstrideMotorsBus(args.port or "virtual", motors, use_can_fd=args.use_can_fd)
    return driver, lookup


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
