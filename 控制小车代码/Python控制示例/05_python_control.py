"""RoboMaster EP control example. Default: query firmware only.

Disconnect the desktop console before running this standalone SDK client.
--led red changes the LEDs. --forward explicitly enables a short forward move.
"""
import argparse
from contextlib import suppress
import ipaddress
import math
import time


def bounded(value, low, high, label):
    if not math.isfinite(value) or not low <= value <= high:
        raise ValueError("{}须在 {} 到 {} 之间".format(label, low, high))
    return value


def drive_forward(chassis, speed, seconds):
    """Renew a short speed command, and request zero speed on exit."""
    bounded(speed, 0.05, 0.2, "速度 m/s")
    bounded(seconds, 0.1, 2.0, "时长 s")
    deadline = time.monotonic() + seconds
    try:
        while time.monotonic() < deadline:
            # This SDK's speed messages do not return a usable ACK boolean.
            chassis.drive_speed(x=speed, y=0, z=0, timeout=0.4)
            time.sleep(min(0.1, max(0, deadline - time.monotonic())))
    finally:
        chassis.drive_speed(x=0, y=0, z=0)


def main():
    parser = argparse.ArgumentParser(description="电脑 Python 控制 EP：默认只查版本；运动必须显式加 --forward。")
    parser.add_argument("--local-ip", help="电脑连接手机热点的 WLAN IPv4；切换网络后可能变化")
    parser.add_argument("--sn", help="可选：指定某一台机器人")
    parser.add_argument("--led", choices=("red", "blue", "off"), help="设置装甲灯")
    parser.add_argument("--forward", action="store_true", help="低速向前运行，默认 0.1 m/s、1 秒")
    parser.add_argument("--speed", type=float, default=0.1, help="前进速度 0.05–0.2 m/s")
    parser.add_argument("--seconds", type=float, default=1.0, help="前进时长 0.1–2 秒")
    args = parser.parse_args()
    if args.local_ip:
        ipaddress.IPv4Address(args.local_ip)
    if args.forward:
        bounded(args.speed, 0.05, 0.2, "速度 m/s")
        bounded(args.seconds, 0.1, 2.0, "时长 s")

    from robomaster import config, robot
    config.LOCAL_IP_STR = args.local_ip or None
    ep = robot.Robot()
    try:
        print("请先断开综合控制台及其他 SDK 程序；正在以 STA 模式连接……")
        if not ep.initialize(conn_type="sta", proto_type="udp", sn=args.sn):
            raise RuntimeError("机器人初始化失败")
        version = ep.get_version()
        if not version:
            raise RuntimeError("未收到版本回复，请检查热点和电脑网卡 IP")
        print("连接成功，固件版本：", version)

        # Add your own SDK operations here, using ep.chassis / ep.gimbal / etc.
        if args.led:
            from robomaster import led
            rgb = {"red": (255, 0, 0), "blue": (0, 120, 255), "off": (0, 0, 0)}[args.led]
            effect = led.EFFECT_OFF if args.led == "off" else led.EFFECT_ON
            if not ep.led.set_led(comp=led.COMP_ALL, r=rgb[0], g=rgb[1], b=rgb[2], effect=effect):
                raise RuntimeError("灯光设置未获设备确认")
            print("已设置灯光：", args.led)
        if args.forward:
            print("向前运行：{} m/s，{} 秒".format(args.speed, args.seconds))
            drive_forward(ep.chassis, args.speed, args.seconds)
            print("已发送停止指令")
        if not args.forward and not args.led:
            print("本次只查询版本，未发送运动或灯光指令")
    finally:
        with suppress(Exception):
            ep.close()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n已中断运行，并尝试停止、断开连接")
        raise SystemExit(130)
    except Exception as error:
        print("运行失败：", error)
        raise SystemExit(1)
