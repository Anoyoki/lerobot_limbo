# 两条 OpenArm 从臂独立调试

一台电脑通过两个 SocketCAN 通道连接左右从臂，无需接入主臂或相机。以下命令适用于两侧均采用本项目 48 V 达妙电机组合、每臂独占一路 CAN FD 的接线。

## 1. 确认接口和左右侧

在同一个 Bash 终端执行。先列出系统实际识别的 CAN 接口。如果接了多个适配器，可在机械臂断电时对照 USB 适配器插拔前后的列表确认端口。

```bash
conda activate lerobotv0.6
cd ~/lerobotv0.6/lerobot
unset PYTHONPATH
export PYTHONNOUSERSITE=1
ip -brief link show type can
```

WP 主机实测输出：

```text
can0             DOWN           <NOARP,ECHO>
can1             DOWN           <NOARP,ECHO>
```

WP 当前接线与第 4 节已完成的标定一致：

| 物理从臂 | CAN 接口 | 标定文件 |
|---|---|---|
| 左臂（L） | `can0` | `single_follower_left.json` |
| 右臂（R） | `can1` | `single_follower_right.json` |

现场在 `can0` 上向 J1（ID `0x01`）发送使能指令，操作者确认是左臂；右臂端口按双臂接线推定为 `can1`。本次端口确认无需重新设零。若更换接线或接口编号，请重新确认映射并同步更新下方变量和第 4 节命令中的端口。[现场映射记录](src/lerobot/scripts/openarm_tools/arm_ports.txt) · [端口识别工具说明](src/lerobot/scripts/openarm_tools/README.md)

```bash
left_port=can0
right_port=can1
arm_calib="$HOME/.local/share/openarm-single/calibration"
ip -details link show dev "$left_port"
ip -details link show dev "$right_port"
```

WP 主机上 can0 启用前的实测输出：

```text
6: can0: <NOARP,ECHO> mtu 16 qdisc noop state DOWN mode DEFAULT group default qlen 10
    link/can  promiscuity 0 minmtu 0 maxmtu 0
    can state STOPPED (berr-counter tx 0 rx 0) restart-ms 0
      pcan_usb_pro_fd: tseg1 1..256 tseg2 1..128 sjw 1..128 brp 1..1024 brp-inc 1
      pcan_usb_pro_fd: dtseg1 1..32 dtseg2 1..16 dsjw 1..16 dbrp 1..1024 dbrp-inc 1
      clock 80000000 numtxqueues 1 numrxqueues 1 gso_max_size 65536 gso_max_segs 65535 parentbus usb parentdev 1-5.4.4:1.0
```

此时 `can0` 状态为 `DOWN`，CAN 控制器为 `STOPPED`。驱动已列出 FD 数据段的时序范围，收发错误计数均为 0。电机是否在线需在第 3 节按 ID 检查应答。

## 2. 配置从臂 CAN FD 接口

确认适配器空闲，电机支持 CAN FD 并已配置为仲裁段 1 Mbps、数据段 5 Mbps。以下命令配置电脑端接口。运行后检查输出中的 UP、bitrate 和 dbitrate。

```bash
lerobot-setup-can \
  --mode=setup \
  --interfaces="$left_port,$right_port" \
  --use_fd=true \
  --bitrate=1000000 \
  --data_bitrate=5000000
ip -details -statistics link show dev "$left_port"
ip -details -statistics link show dev "$right_port"
```

WP 主机实测：`can0` 启用后显示 `UP,LOWER_UP`、`mtu 72` 和 `can <FD> state ERROR-ACTIVE`。仲裁段为 `bitrate 1000000`，数据段为 `dbitrate 5000000`，均与配置值一致。此时控制器错误计数为 `tx 0 rx 0`，接口收发包数也均为 0。`ERROR-ACTIVE` 是 CAN 控制器的正常工作状态。此记录确认了主机端配置，电机应答见第 3 节测试。

### 实时监看 CAN 报文

两个接口都已启用时，可在同一窗口查看带时间戳和接口名的报文：

```bash
candump -t a can0 can1
```

分窗口监看时，在第一个终端运行：

```bash
candump -t a can0
```

在第二个终端运行：

```bash
candump -t a can1
```

若出现 `read: Network is down`，运行 `ip -brief link show type can`，确认两路都已 UP 后重新启动监看。在第 1 节已激活环境的终端执行第 3 节的命令，同时观察监视窗口中的收发报文。按 `Ctrl+C` 退出监看。

## 3. 用一条命令检查两路从臂

支撑好两条从臂并清空活动范围。工具按端口顺序检查，每路逐个使能电机、等待反馈，再尝试失能。每路应显示 `8/8 motors found`，最终汇总应为 `Total motors found: 16`。

| 部位 | 驱动配置 | 发送 ID | 反馈 ID |
|---|---|---|---|
| J1、J2 | dm8009 | 0x01、0x02 | 0x11、0x12 |
| J3、J4 | dm4340_48v | 0x03、0x04 | 0x13、0x14 |
| J5、J6、J7、夹爪 | dm4310_48v | 0x05–0x08 | 0x15–0x18 |

在第 1 节已激活环境的终端执行：

```bash
lerobot-setup-can \
  --mode=test \
  --interfaces=can0,can1 \
  --use_fd=true \
  --bitrate=1000000 \
  --data_bitrate=5000000 \
  --motor_ids='[1,2,3,4,5,6,7,8]'
```

全部超时先核对端口、供电和两端速率；单个关节超时先核对该关节的接线和收发 ID。通信检查通过后再进行标定。

### WP 主机双端口实测结果

本次先测 can0，再测 can1。两路各发现 8/8 个电机，总计 16 个；每路请求 ID 为 0x01–0x08，应答 ID 为 0x11–0x18，测试工具将两路的全部使能应答标为 `[FD]`。抓包中每个 ID 都有使能和失能应答。以 can0 的 J1 为例：

```text
can0  001  [08]  FF FF FF FF FF FF FF FC
can0  011  [08]  11 80 89 7F F7 FE 1B 16
can0  001  [08]  FF FF FF FF FF FF FF FD
can0  011  [08]  01 80 89 7F F7 FE 1B 16
```

前两行为使能命令与应答，后两行为失能命令与应答。

## 4. 用一条命令标定两条从臂

已有正确零位且只需排查通信时，到第 3 节即可。重新标定会改变电机内部零位，同一条臂先前使用的双臂标定也需重新核对。独立目录仅隔离本机 JSON 文件。

先支撑好两条从臂。命令会连接两侧，随后先标定左臂，再标定右臂；每侧按各自的提示确认。连接阶段会配置电机并使能，进入重新标定流程后驱动会关闭力矩。若提示发现已有文件，回车复用，输入 `c` 并回车重新标定。出现设零提示后，将臂摆至垂直向下、夹爪闭合，确认姿态后按回车写入零位。

仅在需要重新标定时，在已激活环境的终端执行。以下命令使用第 1 节记录的 WP 接线。

```bash
lerobot-calibrate \
  --robot.type=bi_openarm_follower \
  --robot.id=single_follower \
  --robot.calibration_dir="$HOME/.local/share/openarm-single/calibration" \
  --robot.left_arm_config.port=can0 \
  --robot.left_arm_config.side=left \
  --robot.left_arm_config.use_can_fd=true \
  --robot.left_arm_config.can_bitrate=1000000 \
  --robot.left_arm_config.can_data_bitrate=5000000 \
  --robot.left_arm_config.motor_config='{"joint_1":[1,17,"dm8009"],"joint_2":[2,18,"dm8009"],"joint_3":[3,19,"dm4340_48v"],"joint_4":[4,20,"dm4340_48v"],"joint_5":[5,21,"dm4310_48v"],"joint_6":[6,22,"dm4310_48v"],"joint_7":[7,23,"dm4310_48v"],"gripper":[8,24,"dm4310_48v"]}' \
  --robot.right_arm_config.port=can1 \
  --robot.right_arm_config.side=right \
  --robot.right_arm_config.use_can_fd=true \
  --robot.right_arm_config.can_bitrate=1000000 \
  --robot.right_arm_config.can_data_bitrate=5000000 \
  --robot.right_arm_config.motor_config='{"joint_1":[1,17,"dm8009"],"joint_2":[2,18,"dm8009"],"joint_3":[3,19,"dm4340_48v"],"joint_4":[4,20,"dm4340_48v"],"joint_5":[5,21,"dm4310_48v"],"joint_6":[6,22,"dm4310_48v"],"joint_7":[7,23,"dm4310_48v"],"gripper":[8,24,"dm4310_48v"]}'
```

核对保存路径与八个条目，J1–J7 和 gripper 的 id 应依次为 1–8。文件中的 ±90° 是标定流程写入的默认范围。Kp、Kd 用于后续位置跟随，不参与零位计算。

```bash
python -m json.tool "$HOME/.local/share/openarm-single/calibration/single_follower_left.json"
python -m json.tool "$HOME/.local/share/openarm-single/calibration/single_follower_right.json"
```

WP 主机 2026-12-25 实测：两路握手成功，左臂（can0）09:51:32 完成设零并保存，右臂（can1）09:52:37 完成设零并保存，随后两侧正常断开。已核对两份 JSON 中 J1–J7 与夹爪的 ID 分别为 1–8。

## 5. 关节增益配置（MIT 位置控制）

左从臂 can0、右从臂 can1 使用同一组项目基准值。Kp 决定位置偏差产生的纠正力矩，Kd 提供速度阻尼。当前控制入口提供 Kp 和 Kd 两项，未提供积分增益 Ki。本表来自本项目 48 V 从臂工作流，本次通信与标定测试尚未验证这些值在负载下的跟随效果。

| 关节 | Kp | Kd |
|---|---:|---:|
| J1、J2、J3、J4 | 50 | 1 |
| J5 | 25 | 0.5 |
| J6、J7、夹爪 | 8 | 0.2 |

用 LeRobot 命令启动带有 `bi_openarm_follower` 的位置控制程序时，把下面四个参数接在已有命令后（前一行末尾加反斜杠）。列表从左到右依次对应 J1–J7、夹爪。例如只改左臂 J5 的 Kp，应改左臂 `position_kp` 的第 5 个数。

```bash
--robot.left_arm_config.position_kp='[50,50,50,50,25,8,8,8]' \
--robot.left_arm_config.position_kd='[1,1,1,1,0.5,0.2,0.2,0.2]' \
--robot.right_arm_config.position_kp='[50,50,50,50,25,8,8,8]' \
--robot.right_arm_config.position_kd='[1,1,1,1,0.5,0.2,0.2,0.2]'
```

发送位置目标时，驱动按关节从配置取值并编码到当次 MIT 控制帧。仅在标定命令中加入这些参数不会持久写入电机，后续控制进程仍要加载它们。第 3 节的通信测试和端口识别工具发送的是使能、失能帧，不能据此验证位置增益。[项目基准配置](src/lerobot/scripts/openarm_workflow.py) · [从臂控制实现](src/lerobot/robots/openarm_follower/openarm_follower.py)

### 5.1 用单关节响应决定下一次数值

以左臂 J5 为例，项目基准为 Kp=25、Kd=0.5。这组数值尚未在本机带载验收。用能周期性发送位置目标并记录反馈的控制程序做试验。支撑好手臂、移开负载，首个目标取实测当前角度，再在远离限位的位置做小幅往返。保持姿态、负载、目标曲线和控制频率相同，每轮只改一个数。

| 同一目标下的表现 | 下一轮如何比较 |
|---|---|
| 跟随偏软、误差大，运动平稳且未限流 | 固定 Kd，小幅提高 Kp；比较跟随误差与峰值力矩 |
| 到位时冲过目标，又回摆 | 若刚提高 Kp，先退回上一组；也可在原 Kp 下单独小幅增加 Kd，比较超调和稳定时间 |
| 增加 Kd 后超调已小，但动作明显变慢 | 小幅降低 Kd，再测同一动作 |
| 高频抖动、持续振荡或反馈异常 | 立即停止试验，支撑好手臂并失能；检查反馈、机械松动和控制周期后再试 |
| 缓慢停在目标下方，改变姿态后误差也变 | 检查重力负载与力矩限制；静止时速度误差近零，增加 Kd 通常不能消除这种偏差 |

例如在 J5 的 25/0.5 已平稳跟随后，若仍偏软，可比较 25/0.5 与 26/0.5；若原来就有轻微回摆，则可比较 25/0.5 与 25/0.55。两项是独立的对照例子。记录每轮 Kp、Kd、目标与实际角度、最大超调、进入任务允许误差范围后保持稳定的时间，以及峰值反馈力矩。满足任务要求后，再在实际使用姿态和负载下复核。

### 5.2 整机跟随测试与增益导出

从仓库根目录运行。默认模式使用简化的模拟关节检查流程、绘图与文件输出。实机模式按左 can0、右 can1 各测试 J1–J7 和夹爪；先读两臂 16 个关节的当前角度，再用项目分关节基准或上次保存的增益主动保持整机姿态。每轮仅被测关节偏离初始目标，其余 15 个关节保持初始目标。先确认现有标定、急停和物理活动范围，停止其他控制程序。输入 RUN 前将双臂放在退出或故障失能时可安全停放的姿态，确保各关节均有试验空间；程序向软件限位余量较大的一侧移动约 1° 后返回。夹爪应空载。

```bash
python -m lerobot.scripts.openarm_tools.tune_robot
```

启动整机实测：

```bash
python -m lerobot.scripts.openarm_tools.tune_robot --live
```

也可用 `--live --joint left:5` 单独重测左 J5。输入一次 RUN 后连续测试，中途保持双臂使能，运行中按 Ctrl+C 会尝试失能。程序按反馈检查状态、位置偏差、速度、温度和超时。基准与候选共用同一组启动角度。完成或中止时尝试逐个失能，退出控制循环后绘图。

每轮以 30 Hz 采样约 3.3 秒，保存 CSV 与 PNG。上图展示目标和实测角度相对起点的变化，下图展示反馈力矩。程序先看保持段超调，再看保持误差：明显超调时试增 Kd，保持误差较大时试增 Kp，每次只改一项、增加 5%。候选曲线与基准叠加；起点和方向可比、整体均方根误差至少降低约 5%、且超调及峰值力矩符合程序容差时才保留候选。该规则筛选当前姿态下的候选值，负载和双臂联动需另行复核。

输出位于 `data/openarm_tuning/hardware/`；模拟结果单独放在 `simulation/`。中断后重跑会从已完成关节之后继续。`gains.json` 记录已完成关节和当前增益，`args.txt` 给出可接到实际控制命令后的四行配置。未测试的关节保留项目基准值。工具只更新本次输出目录中的参数，不修改驱动默认值。
