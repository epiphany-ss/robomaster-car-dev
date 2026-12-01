"""通过手机热点连接 RoboMaster EP，低速向前运行一次。"""

import argparse
from queue import Empty, SimpleQueue
import time

from robomaster import config, robot


def main():
    parser = argparse.ArgumentParser(description="向 EP 发送前进速度指令，并打印车身回传速度。")
    parser.add_argument("--local-ip", default="192.168.81.23", help="电脑连接热点的 WLAN IPv4")
    parser.add_argument("--speed", type=float, default=0.10, help="前进速度指令（0.05–0.20 m/s，默认 0.10）")
    parser.add_argument("--seconds", type=float, default=1.0, help="指令持续时间（0.1–2.0 秒，默认 1.0）")
    args = parser.parse_args()
    if not 0.05 <= args.speed <= 0.20:
        parser.error("--speed 须在 0.05–0.20 m/s 之间")
    if not 0.1 <= args.seconds <= 2.0:
        parser.error("--seconds 须在 0.1–2.0 秒之间")
    config.LOCAL_IP_STR = args.local_ip

    ep = robot.Robot()
    try:
        if not ep.initialize(conn_type="sta", proto_type="udp") or not ep.get_version():
            raise SystemExit("连接失败，请检查手机热点和电脑 WLAN 地址。")

        chassis = ep.chassis
        samples = SimpleQueue()

        def on_velocity(velocity):
            # SDK returns world-frame XYZ, then body-frame XYZ.
            samples.put((time.monotonic(), velocity[3]))

        if not chassis.sub_velocity(freq=20, callback=on_velocity):
            print("未能订阅车身速度，仍可执行前进指令。")

        print("已连接，发送前进速度指令 {:.2f} m/s，持续 {:.1f} 秒。".format(args.speed, args.seconds), flush=True)
        started = time.monotonic()
        deadline = started + args.seconds
        try:
            while time.monotonic() < deadline:
                chassis.drive_speed(x=args.speed, y=0, z=0, timeout=0.4)
                remaining = deadline - time.monotonic()
                if remaining > 0:
                    time.sleep(min(0.1, remaining))
        finally:
            ended = time.monotonic()
            chassis.drive_speed(x=0, y=0, z=0)
            print("已发送停止指令。")

        forward_feedback = []
        while True:
            try:
                stamp, speed = samples.get_nowait()
            except Empty:
                break
            if stamp > ended:
                break
            if stamp >= started:
                forward_feedback.append(speed)
        if forward_feedback:
            average = sum(forward_feedback) / len(forward_feedback)
            print("底盘回传前后速度（含起步，{} 点）：平均 {:+.2f} m/s，范围 {:+.2f} 至 {:+.2f} m/s。".format(
                len(forward_feedback), average, min(forward_feedback), max(forward_feedback)))
        else:
            print("运动期间没有收到车身速度样本。")
    finally:
        ep.close()


if __name__ == "__main__":
    main()
