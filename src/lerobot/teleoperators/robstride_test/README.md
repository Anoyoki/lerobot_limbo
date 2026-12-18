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

## 通过原有框架验证

```bash
conda activate lerobotv0.6
cd ~/lerobotv0.6/lerobot
python -m unittest discover -s tests/teleoperators -p test_robstride_test.py -v
python -m lerobot.teleoperators.robstride_test
```

单元测试通过 LeRobot 注册表和工厂实例化设备，用模拟反馈验证 get_action、超时和断开连接。第二条 Python 命令通过虚拟总线测试解码。实机接口已有 MIT 回传时可使用下面的代码。

```python
from lerobot.teleoperators import make_teleoperator_from_config
from lerobot.teleoperators.robstride_test import RobstrideTestConfig

cfg = RobstrideTestConfig(port="can0", timeout_s=0.2)
with make_teleoperator_from_config(cfg) as device:
    print(device.get_action())
```

LeRobot 参数为 `--teleop.type=robstride_test --teleop.port=can0`。默认仅输出 joint_1.pos，启用 use_velocity_and_torque 后增加 .vel 和 .torque。设备 id 与电机编号分开。原先的 teleop.motor_id 和 teleop.model 由 motor_config 取代。

## 独立监听

```bash
python -m lerobot.teleoperators.robstride_test --port can0 --seconds 10
```

独立命令的 --id 同时覆盖发送和反馈 ID，--model 临时覆盖型号，--host-id 指定反馈仲裁 ID（默认与反馈匹配 ID 相同），--fd 允许接收 FD 帧。仅解析 8 字节 MIT 标准帧。输出帧数、最后的位置、速度、力矩和 MOS 温度，多帧时统计反馈频率。反馈频率与控制频率不同。

实机路径只接收，不发使能、清故障、运动或标定命令。没有主动回传时会超时，无法据此判断电机离线。离线测试未覆盖实机通信与整臂控制。

## 用 lerobot-setup-can 单独测试通信

该工具独立于 Teleoperator，不读取 motor_config。用 --motor_ids 指定发送目标，--robstride_host_id 指定实际 Master ID（反馈仲裁 ID）。同时核对反馈数据首字节中的电机 ID。省略 --motor_ids 会默认测试 1 至 8 号电机。

以下仅为示例，电机 CAN ID 为 1，Master ID 为 17（0x11），接口为经典 CAN。请按实际设置替换参数。test 会使能再尝试失能，运行前请确认电机已固定、运动范围内无人。仅监听时使用上方独立监听命令。

```bash
lerobot-setup-can --mode=test --interfaces=can0 --motor_ids='[1]' --robstride_host_id=17 --use_fd=false
```
