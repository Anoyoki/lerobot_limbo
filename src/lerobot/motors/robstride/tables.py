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

"""灵足（RobStride）电机配置表。"""

from enum import IntEnum


# 电机型号定义
class MotorType(IntEnum):
    O0 = 0
    O1 = 1
    O2 = 2
    O3 = 3
    O4 = 4
    O5 = 5
    ELO5 = 6
    O6 = 7


class CommMode(IntEnum):
    PrivateProtocole = 0
    CANopen = 1
    MIT = 2


# 电机控制模式
class ControlMode(IntEnum):
    MIT = 0
    POS_VEL = 1
    VEL = 2


# 电机量程上限 [PMAX, VMAX, TMAX]
# PMAX：位置上限（rad）
# VMAX：速度上限（rad/s）
# TMAX：力矩上限（N·m）
MOTOR_LIMIT_PARAMS: dict[MotorType, tuple[float, float, float]] = {
    MotorType.O0: (12.57, 33, 14),
    MotorType.O1: (12.57, 44, 17),
    MotorType.O2: (12.57, 44, 17),
    MotorType.O3: (12.57, 20, 60),
    MotorType.O4: (12.57, 15, 120),
    MotorType.O5: (12.57, 50, 5.5),
    MotorType.ELO5: (12.57, 50, 6),
    MotorType.O6: (12.57, 50, 36),
}

# 电机型号名称
MODEL_NAMES = {
    MotorType.O0: "O0",
    MotorType.O1: "O1",
    MotorType.O2: "O2",
    MotorType.O3: "O3",
    MotorType.O4: "O4",
    MotorType.O5: "O5",
    MotorType.ELO5: "ELO5",
    MotorType.O6: "O6",
}

# 电机分辨率表（编码器每转计数）
MODEL_RESOLUTION = {
    "O0": 65536,
    "O1": 65536,
    "O2": 65536,
    "O3": 65536,
    "O4": 65536,
    "O5": 65536,
    "ELO5": 65536,
    "O6": 65536,
}

# 灵足电机支持的 CAN 波特率
AVAILABLE_BAUDRATES = [
    1000000,  # 档位 4，默认 1 Mbps
]
DEFAULT_BAUDRATE = 1000000

# 默认超时配置
DEFAULT_TIMEOUT_MS = 0  # 默认关闭，20000 对应 1 秒


# 需要归一化的数据项
NORMALIZED_DATA = ["Present_Position", "Goal_Position"]


# 各型号的 MIT 增益上限 (Kp, Kd)，两者的下限均为 0。
MIT_GAIN_MAX_BY_MODEL: dict[MotorType, tuple[float, float]] = {
    MotorType.O0: (500.0, 5.0),
    MotorType.O1: (500.0, 5.0),
    MotorType.O2: (500.0, 5.0),
    MotorType.O3: (5000.0, 100.0),
    MotorType.O4: (5000.0, 100.0),
    MotorType.O5: (500.0, 5.0),
    MotorType.ELO5: (500.0, 5.0),
    MotorType.O6: (5000.0, 100.0),
}

# CAN 帧命令码
CAN_CMD_ENABLE = 0xFC
CAN_CMD_DISABLE = 0xFD
CAN_CMD_SET_ZERO = 0xFE
CAN_CMD_CLEAR_FAULT = 0xFB


CAN_CMD_QUERY_PARAM = 0x33
CAN_CMD_WRITE_PARAM = 0x55
CAN_CMD_SAVE_PARAM = 0xAA

# 参数操作使用的 CAN ID
CAN_PARAM_ID = 0x7FF


RUNNING_TIMEOUT = 0.003
HANDSHAKE_TIMEOUT_S = 0.05
PARAM_TIMEOUT = 0.01

STATE_CACHE_TTL_S = 0.02
