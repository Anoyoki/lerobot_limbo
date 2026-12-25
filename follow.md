# 双臂 HyOpenArm 主臂与 OpenArm 从臂

本机使用 `~/lerobotv0.6/lerobot` 和 Conda 环境 `lerobotv0.6`。当前源码与安装包声明版本为 0.7.1。入口复用本仓库的遥操作与采集循环，参数按旧版 follow.md 中完整的双臂三相机实例设置。命令均在同一个终端执行。

## 1. 离线检查

```bash
conda activate lerobotv0.6
cd ~/lerobotv0.6/lerobot
unset PYTHONPATH
export PYTHONNOUSERSITE=1
python -m lerobot.scripts.openarm_workflow check
```

`check` 只读四份标定 JSON 并打印配置，不打开 CAN 或相机。OK 表示字段与电机编号匹配，实物接线、方向、零位、电机型号和相机序列号仍需现场核实。旧主臂文件同时含 joint_8 和 gripper 时，仅接受内容完全相同的重复字段。标定目录可用 `--calibration-root` 指定，后续命令使用相同路径。

| 设备 | 左 | 右 | 模式 |
|---|---|---|---|
| 主臂 my_bimanual_hyleader | can1 | can0 | 经典 CAN，1 Mbps |
| 从臂 my_bimanual_follower | can2 | can3 | CAN FD，1/5 Mbps |
| 腕部 D405 | 260322272305 | 352122273643 | RGB 640×480，30 fps |

头部 D455 的序列号为 `141322252011`。各命令可附加 `--leader-left`、`--leader-right`、`--follower-left`、`--follower-right`、`--top`、`--wrist-left`、`--wrist-right` 覆盖配置。修改后需核实物理左右臂仍对应各自标定文件。

主臂使用 RobStride O6、O0 和达妙 DM4310。从臂 J1–2 按 DM8009，J3–4 按 DM4340 48V，J5–7 和夹爪按 DM4310 48V。工作流沿用旧版从臂 Kp [50,50,50,50,25,8,8,8] 和 Kd [1,1,1,1,0.5,0.2,0.2,0.2]。以上仅为该设备配置，并未在现场验证。与 README_CAN.md 的全 FD 测试示例不同，此处主臂采用经典 CAN。

如需配置接口，先检查 `ip -details link show type can`。以下 setup 操作会重配接口，仅在已确认接线和接口空闲时执行。

```bash
lerobot-setup-can --mode=setup --interfaces=can0,can1 --use_fd=false
lerobot-setup-can --mode=setup --interfaces=can2,can3 --use_fd=true
```

## 2. 需要重设电机零位时才进行标定

以下命令会操作硬件。先支撑手臂，核对急停和工作区。进入标定会尝试关闭力矩。每侧分别按提示让手臂垂下、夹爪闭合，输入 `ZERO` 才执行电机设零，其他输入取消。此操作会改变电机内部零位，旧 JSON 无法恢复旧零位。可添加 `--side left` 或 `--side right` 单独处理一侧。

```bash
python -m lerobot.scripts.openarm_workflow calibrate-leader
python -m lerobot.scripts.openarm_workflow calibrate-follower
python -m lerobot.scripts.openarm_workflow check
```

本流程沿用旧版设零方式，文件中 ±90° 为兼容字段，没有测量机械限位。从臂实际限幅来自左右臂配置。设零后逐电机回读，采用 2° 作为本流程的验收容差。若写入中断或回读失败，电机可能已部分设零，目录中的 .pending 会阻止本入口继续遥操作。排查后对该侧重新标定。不要仅删除标记或恢复 JSON。

### 2.1 直接使用 lerobot-calibrate 标定

主臂和从臂分两次运行。通用入口会先连接所选设备，再开始交互标定，运行前请支撑好左右两臂。已有标定文件时，按回车复用，输入 `c` 并回车才重新标定。重新设零时，按屏幕提示将对应手臂垂直向下、夹爪闭合，再按回车确认。第 2 节工作流的 `ZERO` 提示、2° 回读检查和中断标记仅适用于工作流入口。

**左右主臂**

左右主臂均默认使用手动模式（`manual_control=true`）。驱动关闭力矩，跳过 Kp、Kd 写入，因此标定命令可省略增益。按 J1–J7、夹爪排序，每侧主臂的配置默认值为 Kp `[240,240,240,240,24,31,25,16]`、Kd `[3,3,3,3,0.2,0.2,0.2,0.2]`。

```bash
lerobot-calibrate \
  --teleop.type=bi_hyopenarm_leader \
  --teleop.id=my_bimanual_hyleader \
  --teleop.calibration_dir="${HF_LEROBOT_CALIBRATION:-${HF_LEROBOT_HOME:-${HF_HOME:-${XDG_CACHE_HOME:-$HOME/.cache}/huggingface}/lerobot}/calibration}/teleoperators/hyopenarm_leader" \
  --teleop.left_arm_config.port=can1 \
  --teleop.right_arm_config.port=can0
```

**左右从臂**

```bash
lerobot-calibrate \
  --robot.type=bi_openarm_follower \
  --robot.id=my_bimanual_follower \
  --robot.calibration_dir="${HF_LEROBOT_CALIBRATION:-${HF_LEROBOT_HOME:-${HF_HOME:-${XDG_CACHE_HOME:-$HOME/.cache}/huggingface}/lerobot}/calibration}/robots/openarm_follower" \
  --robot.left_arm_config.port=can2 \
  --robot.left_arm_config.side=left \
  --robot.left_arm_config.use_can_fd=true \
  --robot.left_arm_config.motor_config='{"joint_1":[1,17,"dm8009"],"joint_2":[2,18,"dm8009"],"joint_3":[3,19,"dm4340_48v"],"joint_4":[4,20,"dm4340_48v"],"joint_5":[5,21,"dm4310_48v"],"joint_6":[6,22,"dm4310_48v"],"joint_7":[7,23,"dm4310_48v"],"gripper":[8,24,"dm4310_48v"]}' \
  --robot.left_arm_config.position_kp='[50,50,50,50,25,8,8,8]' \
  --robot.left_arm_config.position_kd='[1,1,1,1,0.5,0.2,0.2,0.2]' \
  --robot.right_arm_config.port=can3 \
  --robot.right_arm_config.side=right \
  --robot.right_arm_config.use_can_fd=true \
  --robot.right_arm_config.motor_config='{"joint_1":[1,17,"dm8009"],"joint_2":[2,18,"dm8009"],"joint_3":[3,19,"dm4340_48v"],"joint_4":[4,20,"dm4340_48v"],"joint_5":[5,21,"dm4310_48v"],"joint_6":[6,22,"dm4310_48v"],"joint_7":[7,23,"dm4310_48v"],"gripper":[8,24,"dm4310_48v"]}' \
  --robot.right_arm_config.position_kp='[50,50,50,50,25,8,8,8]' \
  --robot.right_arm_config.position_kd='[1,1,1,1,0.5,0.2,0.2,0.2]'
```

完成后运行第 1 节的离线检查，核对四份标定文件。

## 3. 遥操作

先对齐主从臂姿态、夹爪和零位。遥操作和采集都会连接并使能从臂，首帧即可跟随主臂。仅在确认方向和工作区后启动。以下两条命令任选一条，Ctrl+C 退出。断开时会尝试失能，需支撑机械臂。

```bash
python -m lerobot.scripts.openarm_workflow teleop
python -m lerobot.scripts.openarm_workflow teleop --display
```

第一条不打开相机，第二条打开三路相机并显示数据。目标频率 30 Hz。检查控制台的实际循环频率、丢包和超时提示。

### 3.1 直接使用 lerobot-teleoperate 遥操作

完成第 1 节检查后，在已激活的 LeRobot 环境中运行。此命令以 30 Hz 为目标频率，显示三路相机画面。若只需控制双臂，删除整行 `--robot.cameras` 并将 `--display_data` 改为 `false`。

```bash
lerobot-teleoperate \
  --robot.type=bi_openarm_follower \
  --robot.id=my_bimanual_follower \
  --robot.calibration_dir="${HF_LEROBOT_CALIBRATION:-${HF_LEROBOT_HOME:-${HF_HOME:-${XDG_CACHE_HOME:-$HOME/.cache}/huggingface}/lerobot}/calibration}/robots/openarm_follower" \
  --robot.left_arm_config.port=can2 \
  --robot.left_arm_config.side=left \
  --robot.left_arm_config.use_can_fd=true \
  --robot.left_arm_config.motor_config='{"joint_1":[1,17,"dm8009"],"joint_2":[2,18,"dm8009"],"joint_3":[3,19,"dm4340_48v"],"joint_4":[4,20,"dm4340_48v"],"joint_5":[5,21,"dm4310_48v"],"joint_6":[6,22,"dm4310_48v"],"joint_7":[7,23,"dm4310_48v"],"gripper":[8,24,"dm4310_48v"]}' \
  --robot.left_arm_config.position_kp='[50,50,50,50,25,8,8,8]' \
  --robot.left_arm_config.position_kd='[1,1,1,1,0.5,0.2,0.2,0.2]' \
  --robot.right_arm_config.port=can3 \
  --robot.right_arm_config.side=right \
  --robot.right_arm_config.use_can_fd=true \
  --robot.right_arm_config.motor_config='{"joint_1":[1,17,"dm8009"],"joint_2":[2,18,"dm8009"],"joint_3":[3,19,"dm4340_48v"],"joint_4":[4,20,"dm4340_48v"],"joint_5":[5,21,"dm4310_48v"],"joint_6":[6,22,"dm4310_48v"],"joint_7":[7,23,"dm4310_48v"],"gripper":[8,24,"dm4310_48v"]}' \
  --robot.right_arm_config.position_kp='[50,50,50,50,25,8,8,8]' \
  --robot.right_arm_config.position_kd='[1,1,1,1,0.5,0.2,0.2,0.2]' \
  --robot.cameras='{"top":{"type":"intelrealsense","serial_number_or_name":"141322252011","width":640,"height":480,"fps":30},"wrist_left":{"type":"intelrealsense","serial_number_or_name":"260322272305","width":640,"height":480,"fps":30},"wrist_right":{"type":"intelrealsense","serial_number_or_name":"352122273643","width":640,"height":480,"fps":30}}' \
  --teleop.type=bi_hyopenarm_leader \
  --teleop.id=my_bimanual_hyleader \
  --teleop.calibration_dir="${HF_LEROBOT_CALIBRATION:-${HF_LEROBOT_HOME:-${HF_HOME:-${XDG_CACHE_HOME:-$HOME/.cache}/huggingface}/lerobot}/calibration}/teleoperators/hyopenarm_leader" \
  --teleop.left_arm_config.port=can1 \
  --teleop.right_arm_config.port=can0 \
  --fps=30 \
  --display_data=true
```

## 4. 本地录制、检查及续录

按真实任务改写 task。首次使用新目录，先试录一条。录制默认打开三路相机，可附加 `--display`。

```bash
root="$PWD/data/openarm_real_01"
task="用左臂把苹果放入盘中，再用右臂把橘子放入盘中"
python -m lerobot.scripts.openarm_workflow record --root "$root" --task "$task" --episodes 1 --seconds 60
python -m lerobot.scripts.openarm_workflow inspect --root "$root"
```

确认采集质量后，可在同一个目录追加。下例新增 49 条，单条最长 60 秒，两条之间预留 30 秒复位。复位时遥操作仍然生效。

```bash
python -m lerobot.scripts.openarm_workflow resume --root "$root" --task "$task" --episodes 49 --seconds 60 --reset 30
python -m lerobot.scripts.openarm_workflow inspect --root "$root"
```

键盘监听可用时，右方向键提前结束当前阶段，左方向键重录，Esc 停止本次采集。检查退出日志是否完成写入。仅对同一套设备、视角、单位与字段的数据使用 resume。不要向旧 48 维数据或仿真目录续录。

- 生成本地 LeRobot v3.0 数据集，repo_id 取 local/目录名，不上传、不附加时间戳。视频为 H.264，采集结束后编码。目标 30 Hz，不保证相机硬件同步。
- observation.state 记录从臂实际读数，action 记录从臂驱动限幅后返回的目标。两者均为 16 维，先左后右，每侧依次为 joint_1 到 joint_7 与 gripper，均为电机角度（度）。旧版速度和力矩通道未混入位置标签。不可直接与仿真的弧度和米制数据合并。
- observation.images.top、observation.images.wrist_left、observation.images.wrist_right 保持固定命名。inspect 离线检查关节字段、有限值、帧序号和计数，逐帧解码三路视频并核对尺寸。它不能判断每条示范是否成功或真实帧是否重复。
- 若需要检查数据质量，保留当前原始目录及标定文件，另建目录处理派生数据。

### 4.1 直接使用 lerobot-record 录制

完成 CAN 配置和标定检查后，在已激活的 LeRobot 环境中执行。下例采集两条抓方块示范并显示三路相机画面。首次录制请使用新目录，录完可用第 4 节的 inspect 检查，将 --root 指向本次目录。

```bash
lerobot-record \
  --robot.type=bi_openarm_follower \
  --robot.id=my_bimanual_follower \
  --robot.calibration_dir="${HF_LEROBOT_CALIBRATION:-${HF_LEROBOT_HOME:-${HF_HOME:-${XDG_CACHE_HOME:-$HOME/.cache}/huggingface}/lerobot}/calibration}/robots/openarm_follower" \
  --robot.left_arm_config.port=can2 \
  --robot.left_arm_config.side=left \
  --robot.left_arm_config.use_can_fd=true \
  --robot.left_arm_config.motor_config='{"joint_1":[1,17,"dm8009"],"joint_2":[2,18,"dm8009"],"joint_3":[3,19,"dm4340_48v"],"joint_4":[4,20,"dm4340_48v"],"joint_5":[5,21,"dm4310_48v"],"joint_6":[6,22,"dm4310_48v"],"joint_7":[7,23,"dm4310_48v"],"gripper":[8,24,"dm4310_48v"]}' \
  --robot.left_arm_config.position_kp='[50,50,50,50,25,8,8,8]' \
  --robot.left_arm_config.position_kd='[1,1,1,1,0.5,0.2,0.2,0.2]' \
  --robot.right_arm_config.port=can3 \
  --robot.right_arm_config.side=right \
  --robot.right_arm_config.use_can_fd=true \
  --robot.right_arm_config.motor_config='{"joint_1":[1,17,"dm8009"],"joint_2":[2,18,"dm8009"],"joint_3":[3,19,"dm4340_48v"],"joint_4":[4,20,"dm4340_48v"],"joint_5":[5,21,"dm4310_48v"],"joint_6":[6,22,"dm4310_48v"],"joint_7":[7,23,"dm4310_48v"],"gripper":[8,24,"dm4310_48v"]}' \
  --robot.right_arm_config.position_kp='[50,50,50,50,25,8,8,8]' \
  --robot.right_arm_config.position_kd='[1,1,1,1,0.5,0.2,0.2,0.2]' \
  --robot.cameras='{"top":{"type":"intelrealsense","serial_number_or_name":"141322252011","width":640,"height":480,"fps":30},"wrist_left":{"type":"intelrealsense","serial_number_or_name":"260322272305","width":640,"height":480,"fps":30},"wrist_right":{"type":"intelrealsense","serial_number_or_name":"352122273643","width":640,"height":480,"fps":30}}' \
  --teleop.type=bi_hyopenarm_leader \
  --teleop.id=my_bimanual_hyleader \
  --teleop.calibration_dir="${HF_LEROBOT_CALIBRATION:-${HF_LEROBOT_HOME:-${HF_HOME:-${XDG_CACHE_HOME:-$HOME/.cache}/huggingface}/lerobot}/calibration}/teleoperators/hyopenarm_leader" \
  --teleop.left_arm_config.port=can1 \
  --teleop.right_arm_config.port=can0 \
  --dataset.repo_id=local/openarm_cube_01 \
  --dataset.root="$PWD/data/openarm_cube_01" \
  --dataset.num_episodes=2 \
  --dataset.single_task="Grab the cube" \
  --dataset.fps=30 \
  --dataset.episode_time_s=60 \
  --dataset.reset_time_s=30 \
  --dataset.video=true \
  --dataset.streaming_encoding=false \
  --dataset.rgb_encoder.vcodec=h264 \
  --dataset.rgb_encoder.crf=18 \
  --dataset.rgb_encoder.preset=veryfast \
  --dataset.push_to_hub=false \
  --dataset.no_stamp=true \
  --record_sent_action=true \
  --play_sounds=false \
  --display_data=true
```
