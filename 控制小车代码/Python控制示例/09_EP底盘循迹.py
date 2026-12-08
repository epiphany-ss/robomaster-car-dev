"""先校正 EP 云台，再实时预览双黄线或启动循迹。"""

import argparse
from contextlib import ExitStack, nullcontext
from pathlib import Path
import subprocess
import sys
from threading import Event, Thread
from time import perf_counter, sleep
import webbrowser


def run_with_project_python():
    script = Path(__file__).resolve()
    project_python = script.parents[2] / "RoboMaster Python SDK" / "venv" / "Scripts" / "python.exe"
    if not project_python.is_file():
        raise SystemExit("找不到项目 SDK 的 Python 环境。请检查 {}".format(project_python))
    if Path(sys.executable).resolve() == project_python.resolve():
        return
    print("Switching to the project's RoboMaster SDK Python...", flush=True)
    command = [str(project_python), "-X", "utf8", "-u", str(script), *sys.argv[1:]]
    with subprocess.Popen(command) as child:
        try:
            exit_code = child.wait()
        except KeyboardInterrupt:
            # The SDK process shares this console and handles Ctrl+C itself.
            exit_code = child.wait()
    raise SystemExit(exit_code)


if __name__ == "__main__" and sys.platform == "win32":
    run_with_project_python()


from ep_gimbal import GimbalAim, follow_chassis, maintain_body_pitch, move_for_aim
from track_camera_start import find_track_view
from track_drive import CONTROL_HZ, DEFAULT_CURVE_SPEED, DEFAULT_TRACK_SPEED, CurveExit, DistanceLimit, DriveState, run_drive
from track_io import TrackFeed, add_connection_arguments, connect_ep, demo_reader, load_image, open_camera
from track_route import RouteFollower


DEFAULT_WEB_PORT = 8765
STA_SEND_HZ = 50
CURVE_DISTANCE_LIMIT = 3.0


def show_web_preview(url, args):
    if url and not args.no_open_browser:
        try:
            if webbrowser.open(url, new=2):
                return
        except (OSError, webbrowser.Error):
            pass
        print("无法自动打开浏览器，请打开 {}".format(url), flush=True)


def report_line(state, distance=None, curve=None):
    text = ("控制 {:.1f} Hz · 下发 {:.1f} Hz · 跳过 {} 周期 · {} "
            "· 前进 {:.3f} m/s · 转向 {:+.1f} °/s").format(
        state.tick_hz, state.send_hz, state.missed, state.status, state.forward, state.yaw)
    if distance is not None:
        target_label = "上限 " if curve is not None else ""
        text += " · 底盘里程 {:.2f} / {}{:.2f} m".format(distance.travelled, target_label, distance.target)
    if curve is not None:
        text += " · " + curve.phase()
    return text


def drive_session(feed, send_speed, args, aim=None, prepare=None, distance=None, curve=None):
    stop = Event()
    done = Event()
    state = DriveState()
    error = None

    def report(update):
        nonlocal state
        state = update
        if args.no_window:
            print(report_line(update, distance, curve), flush=True)

    def worker():
        nonlocal error
        try:
            if prepare:
                issue = prepare(stop, lambda message: report(DriveState(status=message)))
                if issue or stop.is_set():
                    report(DriveState(status=issue or "手动停止"))
                    return
            run_drive(feed.tracking, send_speed, stop, seconds=args.seconds, speed=args.speed,
                      send_hz=args.send_hz, report=report, guard=aim.check if aim else None,
                      distance=distance, curve=curve)
        except Exception as exc:
            error = exc
        finally:
            if args.keep_preview and not args.no_window:
                print(report_line(state, distance, curve), flush=True)
            done.set()

    def describe(image, fps):
        lines = [vision_status(image, fps), report_line(state, distance, curve)]
        if aim:
            lines.append(aim.describe())
        return "\n".join(lines)

    def finished():
        return done.is_set() and (not args.keep_preview or error is not None)

    window = None
    web = nullcontext()
    if args.web_port:
        from track_overlay import vision_status
        from track_web import serve_view
        web = serve_view(args.web_port, feed.display, describe, feed.next_frame)
    elif not args.no_window:
        from track_overlay import OverlayWindow, vision_status
        window = OverlayWindow("EP 底盘循迹 · " + ("离线演练" if args.demo else "实车"), on_close=stop.set)

    with web as url:
        show_web_preview(url, args)
        thread = Thread(target=worker, name="chassis-200hz")
        thread.start()
        try:
            if window is None:
                while not finished():
                    sleep(0.15)
            else:
                window.show(feed.display, describe, done=finished)
        finally:
            stop.set()
            thread.join()
    if not args.no_window and not args.keep_preview:
        print(report_line(state, distance, curve), flush=True)
    if state.ticks:
        print("累计 {} 个计算周期，{} 次运动指令调用，另发停车指令。".format(state.ticks, state.sent), flush=True)
    if error is not None:
        raise error


def preview_session(feed, args, calibration_issue=None, aim=None, prepare=None):
    from track_overlay import vision_status

    stop = Event()
    camera_status = calibration_issue

    def update(message):
        nonlocal camera_status
        camera_status = message

    def search():
        issue = prepare(stop, update)
        update(issue or "正前方双黄边已确认")

    def describe(image, fps):
        status = vision_status(image, fps)
        if camera_status:
            status += "\n底盘未启动 · " + camera_status
        if aim:
            status += "\n" + aim.describe()
        return status

    with ExitStack() as cleanup:
        if args.web_port:
            from track_web import serve_view
            url = cleanup.enter_context(serve_view(args.web_port, feed.display, describe, feed.next_frame))
            show_web_preview(url, args)
        if prepare:
            thread = Thread(target=search, name="camera-search")
            thread.start()
            cleanup.callback(thread.join)
            cleanup.callback(stop.set)
        if args.web_port:
            while not stop.wait(0.25):
                feed.display()
        else:
            from track_overlay import OverlayWindow
            OverlayWindow("EP · 实时黄线识别").show(feed.display, describe)


def configure_camera_hold(ep, args, cleanup, robot):
    aim = GimbalAim(args.pitch, clock=perf_counter, chassis_relative=True)
    if not ep.gimbal.sub_angle(freq=10, callback=aim.publish):
        return aim, None
    cleanup.callback(ep.gimbal.unsub_angle)

    def hold(stop, report):
        try:
            report("云台相对车身校正 · 目标俯仰 {:+g}°、偏航 0°".format(aim.pitch))
            if not ep.set_robot_mode(mode=robot.FREE) or ep.get_robot_mode() != robot.FREE:
                raise RuntimeError("云台未能切入自由模式进行对准。")
            if stop.is_set():
                return "已取消云台校正"
            move_for_aim(ep.gimbal, aim, aim.pitch)
            if stop.is_set():
                return "已取消云台校正"
            follow_chassis(ep, robot.CHASSIS_LEAD)
            pitch, yaw = aim.wait_until_aligned()
            print("云台相对车身对准 · 俯仰 {:+.1f}° · 偏航 {:+.1f}°".format(pitch, yaw), flush=True)
            maintain_body_pitch(ep.gimbal, aim, stop, report)
        except RuntimeError as error:
            print(str(error), flush=True)
            return str(error)
        return "云台预览已停止"

    return aim, hold


def main(argv=None):
    parser = argparse.ArgumentParser(
        description=__doc__,
        epilog="直接运行（无参数）会沿双黄线过弯至直道，并在本机 8765 端口显示识别画面。",
    )
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--demo", action="store_true", help="使用合成赛道或本地图片离线演练")
    mode.add_argument("--check-connection", action="store_true", help="只连接并读取 EP 固件版本")
    mode.add_argument("--preview", action="store_true", help="校正实车云台后查看实时识别画面，底盘静止")
    mode.add_argument("--hold-gimbal", action="store_true", help="仅云台随车头并保持相对俯仰，底盘静止")
    mode.add_argument("--run", action="store_true", help="连接 EP，确认双黄边后实车行驶")
    parser.add_argument("--keep-gimbal", action="store_true", help="预览时沿用相机当前角度")
    parser.add_argument("--image", help="离线演练用静态赛道图片")
    view = parser.add_mutually_exclusive_group()
    view.add_argument("--no-window", action="store_true", help="只在终端显示统计，Ctrl+C 停车")
    view.add_argument("--web-port", type=int, help="通过本机 HTTP 端口实时查看识别画面")
    parser.add_argument("--no-open-browser", action="store_true", help="开启本机预览服务并手动打开浏览器")
    parser.add_argument("--keep-preview", action="store_true", help="试跑停车后保留实时图传窗口")
    parser.add_argument("--speed", type=float,
                        help="直道速度上限 m/s (0.05–0.30，普通循迹默认 {:.2f}，过弯模式默认 {:.2f})".format(
                            DEFAULT_TRACK_SPEED, DEFAULT_CURVE_SPEED))
    parser.add_argument("--seconds", type=float, help="最长行驶时间，普通试跑默认 5 秒，里程试跑默认 25 秒，地图默认 240 秒")
    goal = parser.add_mutually_exclusive_group()
    goal.add_argument("--distance", type=float, metavar="米", help="从起步位置计的目标里程，过弯模式下为里程上限")
    goal.add_argument("--route-spacing", type=float, metavar="米",
                      help="启用 ①–⑦ 路线，填写赛道起点 ① 至终点 ⑦ 中心的实测直线距离")
    parser.add_argument("--until-straight", action="store_true", help="实车沿双黄线过弯，确认进入直道后停车")
    parser.add_argument("--pitch", type=float, default=-15, help="实车云台下视角 (-20 至 0°)")
    parser.add_argument("--send-hz", type=int,
                        help="速度指令目标下发频率 10–200 Hz，STA 默认 50，其他模式默认 200")
    add_connection_arguments(parser)
    argv = sys.argv[1:] if argv is None else argv
    args = parser.parse_args(argv or ["--run", "--until-straight", "--web-port", str(DEFAULT_WEB_PORT), "--keep-preview"])
    if args.speed is None:
        args.speed = DEFAULT_CURVE_SPEED if args.until_straight else DEFAULT_TRACK_SPEED
    if not 0.05 <= args.speed <= 0.30:
        parser.error("--speed 须在 0.05 至 0.30 m/s 之间")
    if not -20 <= args.pitch <= 0:
        parser.error("--pitch 须在 -20 至 0° 之间")
    if args.route_spacing is not None and (args.demo or not 0 < args.route_spacing < float("inf")):
        parser.error("--route-spacing 需要实车模式与实测的正数距离")
    if args.until_straight:
        if not args.run or args.route_spacing is not None:
            parser.error("--until-straight 须与 --run 一起使用，且不能启用地图模式")
        if args.distance is None:
            args.distance = CURVE_DISTANCE_LIMIT
    if args.distance is not None and (not (args.run or args.demo) or not 0 < args.distance < float("inf")):
        parser.error("--distance 需要 --run 或 --demo，且里程须为有限正数")
    if args.seconds is None:
        if args.until_straight:
            args.seconds = 32
        else:
            args.seconds = 240 if args.route_spacing else 25 if args.distance is not None else 5
    max_seconds = 300 if args.route_spacing else 60
    if not 1 <= args.seconds <= max_seconds:
        parser.error("--seconds 须在 1 至 {} 秒之间".format(max_seconds))
    if args.send_hz is None:
        args.send_hz = STA_SEND_HZ if args.mode == "sta" and not args.demo else CONTROL_HZ
        if args.distance is not None and not args.demo:
            args.send_hz = 25
    if not 10 <= args.send_hz <= CONTROL_HZ:
        parser.error("--send-hz 须在 10 至 200 Hz 之间")
    if args.image and not args.demo:
        parser.error("--image 仅用于 --demo")
    if args.keep_gimbal and not args.preview:
        parser.error("--keep-gimbal 仅用于 --preview")
    if args.no_window and (args.preview or args.hold_gimbal or args.keep_preview):
        parser.error("--preview、--hold-gimbal 和 --keep-preview 需要图像窗口")
    if args.web_port is not None and not 1024 <= args.web_port <= 65535:
        parser.error("--web-port 须在 1024 至 65535 之间")

    if args.check_connection:
        with connect_ep(args):
            return

    distance = DistanceLimit(args.distance) if args.distance is not None else None
    curve = CurveExit() if args.until_straight else None
    if args.demo:
        print("离线演练 · 不连接 EP", flush=True)
        image = load_image(args.image) if args.image else None
        read_demo = demo_reader(image)
        simulator = (perf_counter(), 0.0, 0.0)

        def demo_frame():
            frame = read_demo()
            if distance is not None:
                stamp, position, speed = simulator
                distance.publish_position((position + speed * (perf_counter() - stamp), 0.0, 0.0))
            return frame

        def demo_command(forward, _yaw):
            nonlocal simulator
            stamp, position, speed = simulator
            now = perf_counter()
            simulator = now, position + speed * (now - stamp), forward

        with TrackFeed(demo_frame) as feed:
            drive_session(feed, demo_command, args, distance=distance)
        return

    from robomaster import robot

    with ExitStack() as cleanup:
        if args.route_spacing:
            print("地图模式 · ①→⑦ · ①与⑦中心实测间距 {:.3f} m".format(args.route_spacing), flush=True)
        elif curve is not None:
            print("实车过弯 · 进入直道后停车 · 直道速度上限 {:.2f} m/s · 最长 {:.2f} m / {:g} 秒".format(
                args.speed, distance.target, args.seconds), flush=True)
        elif distance is not None:
            print("实车循迹 · 从起步位置计 {:.2f} m · 直道上限 {:.2f} m/s".format(
                distance.target, args.speed), flush=True)
        elif args.run:
            print("实车循迹 · 确认双黄边后自动试跑 {:g} 秒 · 直道上限 {:.2f} m/s".format(
                args.seconds, args.speed), flush=True)
        ep = cleanup.enter_context(connect_ep(args))
        if args.keep_gimbal:
            read_frame = cleanup.enter_context(open_camera(ep, args.resolution))
            feed = cleanup.enter_context(TrackFeed(read_frame))
            preview_session(feed, args)
            return
        if args.hold_gimbal:
            aim, hold = configure_camera_hold(ep, args, cleanup, robot)
            read_frame = cleanup.enter_context(open_camera(ep, args.resolution))
            feed = cleanup.enter_context(TrackFeed(read_frame))
            issue = "无法订阅云台角度" if hold is None else None
            preview_session(feed, args, issue, aim=aim, prepare=hold)
            return

        print("正在校正云台 · 相对车身俯仰 {:+g}°、偏航 0°".format(args.pitch), flush=True)
        aim = GimbalAim(args.pitch, clock=perf_counter, chassis_relative=True)
        calibration_issue = None
        feedback_ready = False
        home_since = perf_counter()
        try:
            if not ep.gimbal.sub_angle(freq=10, callback=aim.publish):
                raise RuntimeError("云台角度订阅失败。")
            cleanup.callback(ep.gimbal.unsub_angle)
            feedback_ready = True
            move_for_aim(ep.gimbal, aim, args.pitch)
            follow_chassis(ep, robot.CHASSIS_LEAD)
            pitch, yaw = aim.wait_until_aligned()
        except RuntimeError as error:
            if args.no_window and not feedback_ready:
                raise
            calibration_issue = str(error)
            print("底盘未启动 · {} 继续开启实时视频。".format(calibration_issue), flush=True)
        else:
            print("云台校正通过 · 相对车身俯仰 {:+.1f}°、偏航 {:+.1f}°".format(pitch, yaw), flush=True)

        route = None
        if args.route_spacing and feedback_ready:
            route = RouteFollower(args.route_spacing)
            chassis = ep.chassis
            if not chassis.sub_position(cs=1, freq=20, callback=route.publish_position):
                raise RuntimeError("地图循迹无法订阅底盘位置。")
            cleanup.callback(chassis.unsub_position)
            if not chassis.sub_attitude(freq=20, callback=route.publish_attitude):
                raise RuntimeError("地图循迹无法订阅底盘朝向。")
            cleanup.callback(chassis.unsub_attitude)
        elif distance is not None and feedback_ready:
            chassis = ep.chassis
            if not chassis.sub_position(cs=1, freq=20, callback=distance.publish_position):
                raise RuntimeError("里程循迹无法订阅底盘位置。")
            cleanup.callback(chassis.unsub_position)
            if curve is not None:
                if not chassis.sub_attitude(freq=20, callback=curve.publish_attitude):
                    raise RuntimeError("过弯循迹无法订阅底盘朝向。")
                cleanup.callback(chassis.unsub_attitude)
        read_frame = cleanup.enter_context(open_camera(ep, args.resolution))
        feed = cleanup.enter_context(TrackFeed(read_frame, route=route) if route else TrackFeed(read_frame))

        def prepare(stop, report):
            try:
                return find_track_view(ep, feed, aim, stop, report, home_pitch=args.pitch,
                                       free_mode=robot.FREE, follow_mode=robot.CHASSIS_LEAD, home_since=home_since)
            except RuntimeError as error:
                return "{} 底盘保持静止。".format(error)

        if args.preview or not feedback_ready:
            preview_session(feed, args, calibration_issue, aim=aim, prepare=prepare if feedback_ready else None)
            return

        print("等待连续三帧有效双黄边，再开始低速循迹。", flush=True)
        chassis = ep.chassis

        def send_speed(forward, yaw):
            if distance is not None and (forward or yaw):
                chassis.drive_speed(x=forward, y=0.0, z=yaw, timeout=0.35)
            else:
                chassis.drive_speed(x=forward, y=0.0, z=yaw)

        drive_session(feed, send_speed, args, aim=aim, prepare=prepare, distance=distance, curve=curve)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130)
    except (RuntimeError, OSError) as error:
        raise SystemExit(str(error)) from error
