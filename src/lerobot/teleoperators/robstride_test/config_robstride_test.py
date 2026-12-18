from dataclasses import dataclass, field

from ..config import TeleoperatorConfig


@TeleoperatorConfig.register_subclass("robstride_test")
@dataclass
class RobstrideTestConfig(TeleoperatorConfig):
    """Listen to existing RobStride MIT feedback, without sending commands."""

    port: str
    # 电机名称 -> (发送 CAN ID, 反馈匹配 ID, 电机型号, 总线类型)
    motor_config: dict[str, tuple[int, int, str, str]] = field(
        default_factory=lambda: {
            "joint_1": (0x01, 0x01, "O6", "robstride"),
        }
    )
    host_id: int | None = None
    use_can_fd: bool = False
    timeout_s: float = 0.1
    use_velocity_and_torque: bool = False
