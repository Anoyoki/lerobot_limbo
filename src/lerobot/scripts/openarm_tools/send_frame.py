"""Identify the two OpenArm ports and save their physical sides."""

import subprocess
from pathlib import Path

MAPPING_FILE = Path(__file__).with_name("arm_ports.txt")


def choose(prompt, options):
    while True:
        value = input(prompt).strip().upper()
        if value in options:
            return value
        print("请输入列出的选项。")


def send(port, frame):
    subprocess.run(["cansend", port, frame], check=True)


def main():
    print("支撑好两条臂。选择端口和关节后，将使能所选电机。")
    port = choose("选择接口 [can0/can1]：", ("CAN0", "CAN1")).lower()
    other = "can1" if port == "can0" else "can0"
    motor_id = int(choose("选择关节 [1–7 对应 J1–J7，8 为夹爪]：", tuple("12345678")))
    joint = "夹爪" if motor_id == 8 else f"J{motor_id}"
    frame_prefix = f"{motor_id:03X}##0" + "FF" * 7
    print(f"目标：{port} · {joint} · CAN ID 0x{motor_id:02X}")
    try:
        send(port, frame_prefix + "FC")
        side = choose("观察实物：被使能的是左臂 [L]、右臂 [R]，或无法判断 [Q]？", ("L", "R", "Q"))
    finally:
        # Release the same motor even when the operator cancels identification.
        send(port, frame_prefix + "FD")
    if side == "Q":
        print("已发送失能帧，未更新映射。")
        return
    left, right = (port, other) if side == "L" else (other, port)
    confirmed_side = "左" if side == "L" else "右"
    mapping = (
        "OpenArm 双从臂 CAN 端口对应表\n\n"
        f"OpenArm 左从臂（L）连接到 SocketCAN 接口：{left}\n"
        f"OpenArm 右从臂（R）连接到 SocketCAN 接口：{right}\n\n"
        f"现场确认：在 {port} 上向 {joint}（电机 ID 0x{motor_id:02X}）发送使能指令后，"
        f"操作者将该接口标记为{confirmed_side}从臂。另一侧接口按双臂接线推定。\n"
        "两路总线各自使用电机 ID 1–8。更换接线或接口编号后，请重新确认。\n\n"
        f"L={left}\nR={right}\n"
    )
    MAPPING_FILE.write_text(mapping, encoding="utf-8")
    print(f"已发送失能帧。映射已保存至 {MAPPING_FILE}\n{mapping}", end="")


if __name__ == "__main__":
    try:
        main()
    except (EOFError, KeyboardInterrupt):
        raise SystemExit(1) from None
    except (OSError, subprocess.CalledProcessError) as error:
        raise SystemExit(f"操作失败：{error}") from None
