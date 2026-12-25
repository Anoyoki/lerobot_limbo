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

import logging
import time
from contextlib import ExitStack

from lerobot.lerobot_types import RobotAction
from lerobot.motors import Motor, MotorCalibration, MotorNormMode
from lerobot.motors.damiao import DamiaoMotorsBus
from lerobot.motors.robstride import RobstrideMotorsBus
from lerobot.utils.decorators import check_if_already_connected, check_if_not_connected

from ..teleoperator import Teleoperator
from .config_hyopenarm_leader import HyOpenArmLeaderConfig

logger = logging.getLogger(__name__)


class HyOpenArmLeader(Teleoperator):
    """使用灵足和达妙电机的 HyOpenArm 遥操作主臂。

    电机分配：
    - joint_1 至 joint_4 使用灵足电机
    - joint_5 至 gripper 使用达妙 DM4310
    """

    config_class = HyOpenArmLeaderConfig
    name = "hyopenarm_leader"

    def __init__(self, config: HyOpenArmLeaderConfig):
        super().__init__(config)
        self.config = config

        # 按电机品牌分组，并记录每个关节对应的驱动。
        robstride_motors: dict[str, Motor] = {}
        damiao_motors: dict[str, Motor] = {}
        self.motor_to_bus_name: dict[str, str] = {}

        for motor_name, (send_id, recv_id, motor_type_str, motor_bus) in config.motor_config.items():
            # 位置统一使用角度。灵足通过反馈数据的首字节匹配 recv_id，
            # 达妙通过反馈帧头的 CAN ID 匹配 recv_id。
            motor = Motor(
                send_id, motor_type_str, MotorNormMode.DEGREES, motor_type_str=motor_type_str, recv_id=recv_id
            )

            if motor_bus == "robstride":
                robstride_motors[motor_name] = motor
            elif motor_bus == "damiao":
                damiao_motors[motor_name] = motor
            else:
                raise ValueError(f"Unsupported motor bus '{motor_bus}' for motor '{motor_name}'")

            self.motor_to_bus_name[motor_name] = motor_bus

        # 两个驱动共用配置里的 CAN 接口，各自只加载所属电机的标定数据。
        self.robstride_bus = RobstrideMotorsBus(
            port=self.config.port,
            motors=robstride_motors,
            calibration={k: v for k, v in self.calibration.items() if k in robstride_motors},
            can_interface=self.config.can_interface,
            use_can_fd=self.config.use_can_fd,
            bitrate=self.config.can_bitrate,
            data_bitrate=self.config.can_data_bitrate if self.config.use_can_fd else None,
        )
        self.damiao_bus = DamiaoMotorsBus(
            port=self.config.port,
            motors=damiao_motors,
            calibration={k: v for k, v in self.calibration.items() if k in damiao_motors},
            can_interface=self.config.can_interface,
            use_can_fd=self.config.use_can_fd,
            bitrate=self.config.can_bitrate,
            data_bitrate=self.config.can_data_bitrate if self.config.use_can_fd else None,
        )

        self.buses = {
            "robstride": self.robstride_bus,
            "damiao": self.damiao_bus,
        }

    @property
    def action_features(self) -> dict[str, type]:
        """声明主臂输出的动作字段，默认提供各关节的位置。"""
        features: dict[str, type] = {}
        for motor_name in self.config.motor_config:
            features[f"{motor_name}.pos"] = float
            if self.config.use_velocity_and_torque:
                features[f"{motor_name}.vel"] = float
                features[f"{motor_name}.torque"] = float
        return features

    @property
    def feedback_features(self) -> dict[str, type]:
        """返回主臂支持的反馈字段，目前为空。"""
        return {}

    @property
    def is_connected(self) -> bool:
        """两个电机驱动均已连接时，主臂才算连接成功。"""
        return self.robstride_bus.is_connected and self.damiao_bus.is_connected

    @property
    def is_calibrated(self) -> bool:
        """检查灵足和达妙驱动是否均有标定数据。"""
        return self.robstride_bus.is_calibrated and self.damiao_bus.is_calibrated

    @check_if_already_connected
    def connect(self, calibrate: bool = True) -> None:
        """连接两个驱动，按需执行标定，再按操作模式配置电机。"""
        with ExitStack() as cleanup:
            logger.info(f"Connecting Robstride arm bus on {self.config.port}...")
            self.robstride_bus.connect()
            cleanup.callback(self.robstride_bus.disconnect)

            logger.info(f"Connecting Damiao arm bus on {self.config.port}...")
            self.damiao_bus.connect()
            cleanup.callback(self.damiao_bus.disconnect)

            if not self.is_calibrated and calibrate:
                logger.info(
                    "Mismatch between calibration values in the motor and the calibration file or no calibration file found"
                )
                self.calibrate()

            self.configure()
            cleanup.pop_all()
        logger.info(f"{self} connected.")

    def calibrate(self) -> None:
        """复用主机上的标定文件，或按当前参考姿态重新设零并保存。"""
        if self.calibration:
            # 已有标定文件时，由操作者选择直接复用或重新标定。
            user_input = input(
                f"Press ENTER to use provided calibration file associated with the id {self.id}, or type 'c' and press ENTER to run calibration: "
            )
            if user_input.strip().lower() != "c":
                logger.info(f"Writing calibration file associated with the id {self.id} to the motors")
                self.robstride_bus.write_calibration(
                    {k: v for k, v in self.calibration.items() if k in self.robstride_bus.motors}
                )
                self.damiao_bus.write_calibration(
                    {k: v for k, v in self.calibration.items() if k in self.damiao_bus.motors}
                )
                return

        logger.info(f"\nRunning calibration for {self}")
        self.robstride_bus.disable_torque()
        self.damiao_bus.disable_torque()

        # 关闭力矩后，等待操作者把主臂摆到参考姿态。
        input(
            "\nCalibration: Set Zero Position\n"
            "Position the arm in the reference configuration, then press ENTER..."
        )

        # 分别向两个驱动发送设零指令，把当前位置设为零位。
        self.robstride_bus.set_zero_position()
        self.damiao_bus.set_zero_position()
        logger.info("Hybrid arm zero position set.")

        logger.info("Setting default range: -90° to +90° for all joints")
        # ±90° 是写入标定文件的默认范围，标定过程只设置零位。
        for bus in (self.robstride_bus, self.damiao_bus):
            for motor_name, motor in bus.motors.items():
                self.calibration[motor_name] = MotorCalibration(
                    id=motor.id,
                    drive_mode=0,
                    homing_offset=0,
                    range_min=-90,
                    range_max=90,
                )

        # 按电机分组更新驱动的标定缓存，再把完整标定写入本地文件。
        self.robstride_bus.write_calibration(
            {k: v for k, v in self.calibration.items() if k in self.robstride_bus.motors}
        )
        self.damiao_bus.write_calibration(
            {k: v for k, v in self.calibration.items() if k in self.damiao_bus.motors}
        )
        self._save_calibration()
        print(f"Calibration saved to {self.calibration_fpath}")

    def configure(self) -> None:
        """手动模式关闭力矩，其他模式配置电机并设置位置控制增益。"""
        if self.config.manual_control:
            self.robstride_bus.disable_torque()
            self.damiao_bus.disable_torque()
            return

        self.robstride_bus.configure_motors()
        self.damiao_bus.configure_motors()

        # Kp 和 Kd 按 motor_config 的关节顺序对应。
        for idx, motor_name in enumerate(self.config.motor_config.keys()):
            kp = self.config.position_kp[idx]
            kd = self.config.position_kd[idx]
            bus = self._get_bus_for_motor(motor_name)
            bus.write("Kp", motor_name, kp)
            bus.write("Kd", motor_name, kd)

    def setup_motors(self) -> None:
        raise NotImplementedError(
            "Motor ID configuration is typically done via manufacturer tools for CAN motors."
        )

    def _get_bus_for_motor(self, motor_name: str) -> RobstrideMotorsBus | DamiaoMotorsBus:
        bus_name = self.motor_to_bus_name[motor_name]
        return self.buses[bus_name]

    @check_if_not_connected
    def get_action(self) -> RobotAction:
        """读取主臂的关节状态，并整理为可发送给从臂的动作字段。"""
        start = time.perf_counter()
        action_dict: RobotAction = {}

        # 依次批量读取灵足和达妙电机的位置、速度与力矩。
        robstride_states = self.robstride_bus.sync_read_all_states() if self.robstride_bus.motors else {}
        damiao_states = self.damiao_bus.sync_read_all_states() if self.damiao_bus.motors else {}

        all_states = {}
        all_states.update(robstride_states)
        all_states.update(damiao_states)

        for motor_name in self.config.motor_config:
            state = all_states[motor_name]
            action_dict[f"{motor_name}.pos"] = state["position"]
            if self.config.use_velocity_and_torque:
                action_dict[f"{motor_name}.vel"] = state["velocity"]
                action_dict[f"{motor_name}.torque"] = state["torque"]

        dt_ms = (time.perf_counter() - start) * 1e3
        logger.debug(f"{self} read state: {dt_ms:.1f}ms")
        return action_dict

    def send_feedback(self, feedback: dict[str, float]) -> None:
        raise NotImplementedError("Feedback is not yet implemented for HyOpenArm leader.")

    @check_if_not_connected
    def disconnect(self) -> None:
        """关闭两个驱动的 CAN 连接，手动模式下先关闭力矩。"""
        self.robstride_bus.disconnect(disable_torque=self.config.manual_control)
        self.damiao_bus.disconnect(disable_torque=self.config.manual_control)
        logger.info(f"{self} disconnected.")
