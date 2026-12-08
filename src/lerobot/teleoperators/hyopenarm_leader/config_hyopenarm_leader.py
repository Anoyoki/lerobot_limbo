#!/usr/bin/env python

# Copyright 2025 The HuggingFace Inc. team. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from dataclasses import dataclass, field

from ..config import TeleoperatorConfig


@dataclass
class HyOpenArmLeaderConfigBase:
    """使用达妙和灵足电机的 HyOpenArm 遥操作主臂基础配置。"""

    # 两种电机共用一个 CAN 接口，例如 "can0"。
    port: str
    # CAN 接口类型可选 "socketcan"（Linux）、"slcan"（串口）或 "auto"（自动检测）。
    can_interface: str = "socketcan"

    # CAN FD 设置
    use_can_fd: bool = False
    can_bitrate: int = 1000000
    can_data_bitrate: int = 5000000

    # 电机配置（每条手臂 7 个自由度）
    # 每个电机名称对应（发送 CAN ID、反馈匹配 ID、电机型号、总线类型）。
    # Based on: https://docs.openarm.dev/software/setup/configure-test
    # HyOpenArm 使用三种电机：
    # - 肩部使用灵足 RS06（高力矩）
    # - 肩部旋转和肘部使用灵足 RS00
    # - 腕部和夹爪使用达妙 DM4310（DM-J4310-2EC V1.1）
    motor_config: dict[str, tuple[int, int, str, str]] = field(
        default_factory=lambda: {
            "joint_1": (0x01, 0x01, "O6", "robstride"),
            "joint_2": (0x02, 0x02, "O6", "robstride"),
            "joint_3": (0x03, 0x03, "O0", "robstride"),
            "joint_4": (0x04, 0x04, "O0", "robstride"),
            "joint_5": (0x05, 0x15, "dm4310", "damiao"),
            "joint_6": (0x06, 0x16, "dm4310", "damiao"),
            "joint_7": (0x07, 0x17, "dm4310", "damiao"),
            "gripper": (0x08, 0x18, "dm4310", "damiao"),
        }
    )

    # 手动操作模式
    # 启用后关闭电机力矩输出，便于手动移动关节。
    manual_control: bool = True

    # 启用后，动作字段同时包含每个电机的速度和力矩，默认只输出位置。
    use_velocity_and_torque: bool = False

    # 关节增益按 joint_1 至 gripper 的顺序排列。
    position_kp: list[float] = field(
        default_factory=lambda: [240.0, 240.0, 240.0, 240.0, 24.0, 31.0, 25.0, 16.0]
    )
    position_kd: list[float] = field(default_factory=lambda: [3.0, 3.0, 3.0, 3.0, 0.2, 0.2, 0.2, 0.2])


@TeleoperatorConfig.register_subclass("hyopenarm_leader")
@dataclass
class HyOpenArmLeaderConfig(TeleoperatorConfig, HyOpenArmLeaderConfigBase):
    pass
