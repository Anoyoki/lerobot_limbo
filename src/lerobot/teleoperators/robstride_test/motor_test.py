"""RobStride MIT feedback monitor for one motor."""

import argparse
import math
import time
from collections import defaultdict
from typing import TYPE_CHECKING
from uuid import uuid4

from lerobot.utils.import_utils import _can_available, require_package

if TYPE_CHECKING or _can_available:
    import can
from lerobot.motors import Motor, MotorNormMode
from lerobot.motors.robstride.robstride import RobstrideMotorsBus
from lerobot.motors.robstride.tables import MOTOR_LIMIT_PARAMS, MotorType

from .config_robstride_test import RobstrideTestConfig


def number(s):
    return int(s, 0)


def config(cfg: RobstrideTestConfig) -> list[tuple[str, int, int, str]]:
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


def run(args):
    require_package("python-can", extra="robstride", import_name="can")
    cfg = RobstrideTestConfig(port=args.port or "virtual", host_id=args.host_id, use_can_fd=args.fd)
    name, (tx, rx, model, kind) = next(iter(cfg.motor_config.items()))
    if args.id is not None:
        tx = rx = args.id
    cfg.motor_config[name] = (tx, rx, args.model or model, kind)
    rows = config(cfg)
    driver, lookup = build_decoder(cfg, rows)
    samples = defaultdict(list)
    latest = {}
    virtual = args.port is None
    channel = uuid4().hex if virtual else args.port
    print("虚拟 CAN 自检" if virtual else f"被动监听 {channel}", flush=True)
    with can.Bus(
        interface="virtual" if virtual else "socketcan",
        channel=channel,
        fd=args.fd,
        ignore_config=True,
    ) as rxbus:
        if virtual:
            with can.Bus(interface="virtual", channel=channel, ignore_config=True) as txbus:
                for _ in range(3):
                    for ident, (_, host) in lookup.items():
                        txbus.send(
                            can.Message(
                                arbitration_id=host,
                                is_extended_id=False,
                                is_fd=args.fd,
                                data=[ident, 128, 0, 128, 8, 0, 1, 44],
                            )
                        )
        end = time.monotonic() + args.seconds
        while (remaining := end - time.monotonic()) > 0:
            msg = rxbus.recv(remaining)
            if msg is None:
                break
            result = decode(driver, lookup, msg)
            if result:
                name, state = result
                samples[name].append(msg.timestamp)
                latest[name] = state
                if virtual and all(len(samples[n]) >= 3 for n, *_ in rows):
                    break
    ok = True
    for name, tx, rx, model in rows:
        times = samples[name]
        print(
            f"{name} {model} motor=0x{tx:02X} arb=0x{lookup[rx][1]:02X} frames={len(times)}",
            end=" ",
        )
        if not times:
            print("未收到匹配反馈")
            ok = False
            continue
        pos, vel, tau, temp = latest[name]
        if virtual:
            pmax, vmax, tmax = MOTOR_LIMIT_PARAMS[MotorType[model]]
            expected = (
                math.degrees(pmax / 65535),
                math.degrees(vmax / 4095),
                tmax / 4095,
                30.0,
            )
            ok &= len(times) == 3 and all(
                math.isclose(a, b, abs_tol=1e-9) for a, b in zip(latest[name], expected, strict=True)
            )
        elif len(times) > 1 and times[-1] > times[0]:
            hz = (len(times) - 1) / (times[-1] - times[0])
            print(f"反馈={hz:.2f} Hz", end=" ")
        print(f"位置={pos:.3f}° 速度={vel:.3f}°/s 力矩={tau:.3f} N·m MOS={temp:.1f}°C")
    return 0 if ok else 1


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", help="SocketCAN 接口，例如 can0。省略时只运行虚拟 CAN 自检")
    p.add_argument("--id", type=number, help="临时覆盖单台电机的发送和反馈 ID")
    p.add_argument("--model", help="自定义单电机型号，如 RS06 或 O0")
    p.add_argument("--host-id", type=number, help="共用反馈仲裁 ID，仍按数据首字节区分电机")
    p.add_argument("--fd", action="store_true", help="允许接收 CAN FD 帧")
    p.add_argument("--seconds", type=float, default=5)
    args = p.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        p.error("--seconds 必须是有限正数")
    try:
        return run(args)
    except (can.CanError, OSError, ValueError) as e:
        p.error(str(e))


if __name__ == "__main__":
    raise SystemExit(main())
