# RobStride 单电机测试

在 [config_robstride_test.py](config_robstride_test.py) 中维护一台电机，字段顺序与 HyOpenArm 相同。模块独立配置，不读取整臂清单。默认测试 joint_1 的 RS06。

```python
motor_config: dict[str, tuple[int, int, str, str]] = field(
    default_factory=lambda: {
        "joint_1": (0x01, 0x01, "O6", "robstride"),
    }
)
```

依次为发送 ID、反馈数据首字节 ID、型号、总线类型。换成 3 号 RS00 时把这一行替换成 `"joint_3": (0x03, 0x03, "O0", "robstride"),`。型号中的 O 是字母。空配置、多台电机或达妙电机会被拒绝。

## LeRobot 接口

本设备仅监听已有 MIT 反馈，不发送使能、运动或标定指令。没有主动上报时可能超时。

```python
from lerobot.teleoperators import make_teleoperator_from_config
from lerobot.teleoperators.robstride_test import RobstrideTestConfig

cfg = RobstrideTestConfig(port="can0", timeout_s=0.2)
with make_teleoperator_from_config(cfg) as device:
    print(device.get_action())
```

LeRobot 参数为 `--teleop.type=robstride_test --teleop.port=can0`。默认仅输出 joint_1.pos，启用 use_velocity_and_torque 后增加 .vel 和 .torque。设备 id 与电机编号分开。原先的 teleop.motor_id 和 teleop.model 由 motor_config 取代。

## 单电机测试

[测试脚本与实机记录](../../scripts/README_robstride.md) 包含 setupcan 和 RS04 正弦试验。设备模块仅保留配置、反馈解析和 LeRobot 接口。
