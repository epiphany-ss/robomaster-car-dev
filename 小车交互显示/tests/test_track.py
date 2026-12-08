import pathlib
import runpy
import sys
import unittest
from contextlib import nullcontext
from math import atan2, degrees
from threading import Event
from time import perf_counter
from types import SimpleNamespace
from unittest import mock
from urllib.request import urlopen

import cv2
import numpy as np

EXAMPLES = pathlib.Path(__file__).resolve().parents[2] / "控制小车代码" / "Python控制示例"
sys.path.insert(0, str(EXAMPLES))
import track_drive
from ep_gimbal import GimbalAim, maintain_body_pitch, move_for_aim
from track_camera_start import find_track_view
from track_io import TrackFeed, connect_ep, demo_reader
from track_overlay import LAYERS, render_comparison, render_overlay, vision_status
from track_route import RouteFollower, RouteGuidance
from track_vision import Lane, track_frame
from track_web import serve_view


class TrackTests(unittest.TestCase):
    def test_curve_steering_uses_centerline_heading_with_a_centered_aim_point(self):
        centers = ((0.5375, 0.93), (0.5396, 0.88), (0.5354, 0.82), (0.5240, 0.76),
                   (0.5073, 0.70), (0.4875, 0.64), (0.4615, 0.58), (0.4260, 0.52))
        pairs = tuple((x - 0.18, x + 0.18, y) for x, y in centers)
        lane = Lane(0, pairs)
        self.assertAlmostEqual(track_drive.aim_speed(lane, 0.24)[1], 0.0)
        _, yaw = track_drive.aim_speed(lane, 0.24, follow_heading=True)
        self.assertAlmostEqual(yaw, -8.36, places=2)
        nearby = Lane(0, pairs, near_only=True)
        self.assertEqual(track_drive.aim_speed(nearby, 0.24, follow_heading=True), (0.06, -5.0))

    def test_curve_exit_requires_an_actual_turn_and_reliable_straight_frames(self):
        clock = mock.Mock(return_value=0.0)
        curve = track_drive.CurveExit(clock=clock)
        straight = ((0.18, 0.82, 0.93), (0.21, 0.79, 0.88), (0.25, 0.75, 0.82), (0.28, 0.72, 0.76))
        turning = ((0.18, 0.82, 0.93), (0.23, 0.82, 0.88), (0.32, 0.82, 0.82), (0.43, 0.83, 0.76))

        def observe(pairs, yaw, travelled, near_only=False):
            clock.return_value += 0.1
            curve.publish_attitude((yaw, 0, 0))
            return curve.update(Lane(clock.return_value, pairs, near_only), travelled)

        self.assertEqual(curve.check_attitude(0), "底盘朝向回传未更新")
        for index in range(8):
            self.assertFalse(observe(straight, 177, index * 0.02))
        self.assertEqual(curve.phase(), "寻找弯道")
        for index, yaw in enumerate((178, 179, -178, -174, -171, -165, -158)):
            self.assertFalse(observe(turning, yaw, 0.16 + index * 0.03))
        self.assertEqual(curve.phase(), "弯道循迹")
        for index in range(8):
            self.assertFalse(observe(straight, -158, 0.45 + index * 0.02, near_only=True))
        self.assertEqual(curve.phase(), "弯道循迹")
        self.assertFalse(observe(straight, -158, 0.61))
        self.assertEqual(curve.phase(), "确认直道")
        curve.pause()
        self.assertEqual(curve.phase(), "弯道循迹")
        self.assertFalse(curve.yaw_history)
        self.assertFalse(observe(straight, -150, 0.63))
        self.assertEqual(curve.phase(), "弯道循迹")
        for index in range(12):
            if observe(straight, -150, 0.65 + index * 0.02):
                break
        else:
            self.fail("未在连续的直道画面与稳定朝向后停车")

    def test_distance_limit_counts_curved_path_after_arming_and_slows_before_stop(self):
        clock = mock.Mock(return_value=1.0)
        distance = track_drive.DistanceLimit(1.0, clock=clock)
        distance.publish_position((2.0, 3.0, 0))
        distance.begin(1.0)
        for index in range(1, 11):
            clock.return_value += 0.1
            distance.publish_position((2.0 + 0.05 * index, 3.0, 0))
            self.assertIsNone(distance.check(clock.return_value))
        for index in range(1, 10):
            clock.return_value += 0.1
            distance.publish_position((2.5, 3.0 + 0.05 * index, 0))
            self.assertIsNone(distance.check(clock.return_value))
        self.assertAlmostEqual(distance.travelled, 0.95)
        self.assertAlmostEqual(distance.speed_limit(), 0.05)
        clock.return_value += 0.1
        distance.publish_position((2.5, 3.5, 0))
        self.assertEqual(distance.check(clock.return_value), track_drive.DISTANCE_REACHED)
        self.assertAlmostEqual(distance.travelled, 1.0)

    def test_distance_limit_rejects_stale_and_discontinuous_position(self):
        clock = mock.Mock(return_value=2.0)
        distance = track_drive.DistanceLimit(1.0, clock=clock)
        self.assertEqual(distance.check(2.0), "底盘位置未更新")
        distance.publish_position((1.0, 0, 0))
        distance.begin(2.0)
        self.assertEqual(distance.check(2.3), "底盘位置未更新")
        clock.return_value = 2.4
        distance.publish_position((1.4, 0, 0))
        self.assertEqual(distance.check(2.4), "底盘位置回传跳变")
        self.assertEqual(distance.travelled, 0.0)

    def test_faster_straight_speed_fades_on_turns_and_respects_near_limit(self):
        straight = Lane(0, ((0.20, 0.80, 0.93), (0.26, 0.74, 0.75), (0.33, 0.67, 0.55)))
        bend = Lane(0, ((0.20, 0.80, 0.93), (0.34, 0.84, 0.75), (0.31, 0.71, 0.55)))
        close_only = Lane(straight.received_at, straight.pairs, near_only=True)
        new_speed = track_drive.DEFAULT_TRACK_SPEED
        self.assertAlmostEqual(track_drive.aim_speed(straight, new_speed)[0], 0.20)
        self.assertAlmostEqual(track_drive.aim_speed(straight, 0.12)[0], 0.12)
        self.assertEqual(track_drive.aim_speed(bend, new_speed), track_drive.aim_speed(bend, 0.16))
        self.assertEqual(track_drive.aim_speed(close_only, new_speed)[0], 0.06)
        curve_speed = track_drive.DEFAULT_CURVE_SPEED
        turn_reference = track_drive.CURVE_TURN_SPEED_REFERENCE
        faster_bend = track_drive.aim_speed(bend, curve_speed, turn_reference)[0]
        self.assertAlmostEqual(track_drive.aim_speed(straight, curve_speed, turn_reference)[0], 0.24)
        self.assertGreater(faster_bend, track_drive.aim_speed(bend, new_speed)[0])
        self.assertLess(faster_bend, curve_speed)
        self.assertEqual(track_drive.aim_speed(close_only, curve_speed, turn_reference)[0], 0.06)

    def test_connected_mask_rejects_reflection_and_centerline_uses_both_edges(self):
        image = demo_reader()()
        result = track_frame(image, 10.0)
        self.assertGreaterEqual(len(result.lane.pairs), 3)
        self.assertTrue(result.hsv_mask[160, 448])
        self.assertFalse(result.connected_mask[160, 448])
        for (left, right, row), (center, y) in zip(result.lane.pairs, result.lane.centerline):
            self.assertEqual(y, row)
            self.assertAlmostEqual(center, (left + right) / 2)
        image[:, 340:] = (110, 55, 30)
        self.assertIsNone(track_frame(image, 10.0).lane.target)

    def test_layers_can_be_rendered_separately_and_do_not_mutate_source(self):
        result = track_frame(demo_reader()(), 10.0, RouteGuidance("路线", hint=0.5))
        original = result.image.copy()
        self.assertTrue(np.array_equal(original, render_overlay(result, set())))
        for layer, _, _ in LAYERS:
            if layer != "status":
                self.assertFalse(np.array_equal(original, render_overlay(result, {layer})), layer)
        self.assertTrue(np.array_equal(original, result.image))

    def test_median_filter_removes_isolated_yellow_pixel(self):
        frame = track_frame(demo_reader()(), 10.0).image.copy()
        frame[210, 12] = (0, 217, 235)
        result = track_frame(frame, 10.0)
        self.assertEqual(result.hsv_mask[210, 12], 255)
        self.assertEqual(result.filtered_mask[210, 12], 0)
        self.assertGreaterEqual(len(result.lane.pairs), 3)

    def test_reflection_recovery_keeps_both_edges_and_requires_map_exit_confirmation(self):
        with mock.patch("track_io.perf_counter", return_value=0):
            frame = track_frame(demo_reader()(), 10.0).image.copy()
        frame[212:229, 345:445] = (235, 235, 235)
        result = track_frame(frame, 11.0)
        self.assertLess(result.lane.pairs[-1][2], 0.76)
        self.assertAlmostEqual(result.lane.target[0], 0.5, delta=0.03)
        self.assertTrue(result.lane.near_only)
        self.assertFalse(np.any(result.connected_mask[217:224, 365:405]))
        guidance = RouteGuidance("路线", hint=0.5)
        self.assertIsNotNone(track_frame(frame, 11.0, guidance).lane.route_fault)

    def test_comparison_pairs_original_and_processed_halves(self):
        result = track_frame(demo_reader()(), 10.0)
        enabled = {"hsv", "left", "right", "center"}
        paired = render_comparison(result, enabled)
        width = result.image.shape[1]
        self.assertTrue(np.array_equal(paired[:, :width], result.image))
        self.assertTrue(np.array_equal(paired[:, width:], render_overlay(result, enabled)))
        self.assertFalse(np.array_equal(paired[:, :width], paired[:, width:]))

    def test_map_progress_follows_order_through_the_same_crossing(self):
        route = RouteFollower(0.47)
        visited = []
        end = int(route.distance[-1])
        for distance in range(0, end - 3, 3):
            x, y = route.point_at(distance)
            tx, ty = route.point_at(min(route.distance[-1], distance + 26))
            direction = degrees(atan2(tx - x, y - ty))
            guide = route.locate((x, y), direction)
            if guide.fault == "到达 ⑦ 终点":
                break
            self.assertIsNone(guide.fault)
            if not visited or visited[-1] != route.checkpoint:
                visited.append(route.checkpoint)
        self.assertEqual(visited, list(range(6)))
        self.assertEqual(guide.fault, "到达 ⑦ 终点")
        self.assertEqual(RouteFollower(0.47).locate((495, 365), 0).fault, "当前位置偏离地图路线")

    def test_stream_returns_sequential_frames_on_one_connection(self):
        with TrackFeed(demo_reader()) as feed:
            with serve_view(0, feed.display, vision_status, feed.next_frame) as url:
                with urlopen(url + "stream.mjpg?layers=left,right,center", timeout=2) as stream:
                    self.assertIn("multipart/x-mixed-replace", stream.headers["Content-Type"])
                    stamps = []
                    for _ in range(2):
                        self.assertEqual(stream.readline(), b"--frame\r\n")
                        self.assertEqual(stream.readline(), b"Content-Type: image/jpeg\r\n")
                        size = int(stream.readline().decode().split(": ")[1])
                        stamps.append(float(stream.readline().decode().split(": ")[1]))
                        self.assertEqual(stream.readline(), b"\r\n")
                        payload = stream.read(size)
                        self.assertTrue(payload.startswith(b"\xff\xd8"))
                        frame = cv2.imdecode(np.frombuffer(payload, dtype=np.uint8), cv2.IMREAD_COLOR)
                        self.assertEqual(frame.shape, (270, 960, 3))
                        self.assertEqual(stream.readline(), b"\r\n")
                    self.assertGreater(stamps[1], stamps[0])

    def test_control_stops_on_invalid_or_stale_frame(self):
        for lost in ("missing", "stale"):
            with self.subTest(lost=lost):
                start = perf_counter()
                commands = []
                states = []
                pairs = ((0.2, 0.8, 0.93), (0.25, 0.79, 0.88), (0.32, 0.77, 0.82))
                snapshot = track_drive.LaneSnapshot()

                def read_tracking():
                    nonlocal snapshot
                    now = perf_counter()
                    if now - start > 0.23 and lost == "missing":
                        lane = Lane(now)
                    else:
                        index = min(int((now - start) * 30), 6)
                        lane = Lane(start + index / 30, pairs)
                    snapshot = snapshot.publish(lane)
                    return snapshot

                def send(forward, yaw):
                    commands.append((forward, yaw))

                track_drive.run_drive(read_tracking, send, Event(), seconds=1, speed=0.16,
                                      send_hz=50, report=states.append)
                self.assertGreater(states[-1].sent, 2)
                self.assertEqual(commands[-1], (0.0, 0.0))
                expected = "未确认两侧黄线" if lost == "missing" else "图传或识别超时"
                self.assertEqual(states[-1].status, expected)

    def test_short_video_gap_sends_zero_then_recovers_on_fresh_frames(self):
        start = perf_counter()
        pairs = ((0.2, 0.8, 0.93), (0.25, 0.79, 0.88), (0.32, 0.77, 0.82))
        snapshot = track_drive.LaneSnapshot()
        commands = []
        reports = []

        def read_tracking():
            nonlocal snapshot
            elapsed = perf_counter() - start
            frame_number = 5 if 0.20 <= elapsed < 0.50 else int(elapsed * 30)
            snapshot = snapshot.publish(Lane(start + frame_number / 30, pairs))
            return snapshot

        def send(forward, yaw):
            commands.append((perf_counter() - start, forward, yaw))

        track_drive.run_drive(read_tracking, send, Event(), seconds=0.85, speed=0.16,
                              send_hz=50, report=reports.append)
        stops = [i for i, (t, v, _) in enumerate(commands) if 0.30 < t < 0.50 and v == 0]
        self.assertTrue(stops)
        self.assertTrue(any(v > 0 for _, v, _ in commands[:stops[0]]))
        self.assertFalse(any(v > 0 for t, v, _ in commands[stops[0]:] if t < 0.56))
        self.assertTrue(any(v > 0 for t, v, _ in commands if t > 0.56))
        self.assertEqual(commands[-1][1:], (0.0, 0.0))
        self.assertEqual(reports[-1].status, "试跑时长已到")

    def test_curve_stops_for_video_gap_and_recovers_only_with_fresh_yellow_edges(self):
        for result in ("recovered", "missing", "timeout"):
            with self.subTest(result=result):
                start = perf_counter()
                pairs = ((0.18, 0.82, 0.93), (0.23, 0.82, 0.88),
                         (0.32, 0.82, 0.82), (0.43, 0.83, 0.76))
                snapshot = track_drive.LaneSnapshot()
                distance = track_drive.DistanceLimit(3.0)
                curve = track_drive.CurveExit()
                commands = []
                reports = []

                def read_tracking():
                    nonlocal snapshot
                    elapsed = perf_counter() - start
                    distance.publish_position((0.12 * (min(elapsed, 0.20) + max(0.0, elapsed - 0.56)), 0, 0))
                    curve.publish_attitude((-95 * min(elapsed, 0.20), 0, 0))
                    frame_number = int(elapsed * 30)
                    if elapsed >= 0.20 and (elapsed < 0.50 or result == "timeout"):
                        frame_number = 5
                    visible = pairs if elapsed < 0.50 or result != "missing" else ()
                    snapshot = snapshot.publish(Lane(start + frame_number / 30, visible))
                    return snapshot

                def send(forward, yaw):
                    commands.append((perf_counter() - start, forward, yaw))

                track_drive.run_drive(read_tracking, send, Event(), seconds=2 if result == "timeout" else 0.85,
                                      speed=0.24, send_hz=25, report=reports.append, distance=distance, curve=curve)
                self.assertEqual(curve.phase(), "弯道循迹")
                self.assertTrue(any(t < 0.20 and v > 0 for t, v, _ in commands))
                self.assertTrue(any(0.30 < t < 0.50 and (v, z) == track_drive.STOP for t, v, z in commands))
                self.assertFalse(any(0.40 < t < 0.56 and v > 0 for t, v, _ in commands))
                self.assertEqual(any(t > 0.56 and v > 0 for t, v, _ in commands), result == "recovered")
                self.assertEqual(commands[-1][1:], track_drive.STOP)
                self.assertEqual(reports[-1].status, {
                    "recovered": "达到时长上限，尚未确认直道",
                    "missing": track_drive.MISSING_EDGES,
                    "timeout": track_drive.STALE_FRAME,
                }[result])

    def test_web_preview_opens_the_local_url(self):
        show = runpy.run_path(str(EXAMPLES / "09_EP底盘循迹.py"))["show_web_preview"]
        with mock.patch("webbrowser.open", return_value=True) as browser:
            show("http://127.0.0.1:8765/", SimpleNamespace(no_open_browser=False))
            show("http://127.0.0.1:8765/", SimpleNamespace(no_open_browser=True))
        browser.assert_called_once_with("http://127.0.0.1:8765/", new=2)

    def test_startup_alignment_checks_feedback(self):
        aim = GimbalAim(-15, clock=lambda: 10.0)
        aim.publish((0, 9, -15, 0))
        with self.assertRaisesRegex(RuntimeError, "校正超时"):
            aim.wait_until_aligned(timeout=0)
        aim.publish((0, 1, -14.5, 0))
        self.assertEqual(aim.wait_until_aligned(timeout=0), (-14.5, 1))

    def test_body_pitch_uses_chassis_reference(self):
        aim = GimbalAim(-15, clock=lambda: 10.0, chassis_relative=True)
        aim.publish((-5, 1, 2, 0))
        gimbal = mock.Mock()
        move_for_aim(gimbal, aim, -15)
        gimbal.move.assert_called_once_with(pitch=-10, yaw=-1, pitch_speed=20, yaw_speed=30)
        aim.publish((-15, 1, -8, 0))
        self.assertEqual(aim.wait_until_aligned(timeout=0), (-15, 1))

    def test_body_pitch_compensation_changes_pitch_without_turning_yaw(self):
        aim = GimbalAim(-15, clock=lambda: 10.0, chassis_relative=True)
        aim.publish((-6, 0.5, -15, 0))
        stop = Event()
        gimbal = mock.Mock()
        maintain_body_pitch(gimbal, aim, stop, lambda _: stop.set())
        gimbal.move.assert_called_once_with(pitch=-4.0, yaw=0, pitch_speed=18, yaw_speed=25)

    def test_camera_waits_five_seconds_then_sweeps_and_returns_home(self):
        ep = mock.Mock()
        ep.get_robot_mode.side_effect = ["free", "chassis_lead"]
        aim = GimbalAim(-15)
        with mock.patch("track_camera_start.wait_for_track", return_value=False) as wait, \
             mock.patch("track_camera_start.sweep_link_issue", return_value=None):
            result = find_track_view(ep, mock.Mock(), aim, Event(), mock.Mock(),
                                     home_pitch=-15, free_mode="free", follow_mode="chassis_lead", home_since=0)
        self.assertEqual(wait.call_args_list[0].args[3:], (-15, 0, 0, 5.0))
        poses = [(call.kwargs["pitch"], call.kwargs["yaw"]) for call in ep.gimbal.moveto.call_args_list]
        self.assertEqual(poses, [(-20, 0), (-10, 0), (-15, -12), (-15, 12), (-15, 0)])
        self.assertIn("底盘保持静止", result)
        ep.chassis.drive_speed.assert_not_called()

    def test_new_pitch_is_only_adopted_after_forward_view_is_reconfirmed(self):
        ep = mock.Mock()
        ep.get_robot_mode.side_effect = ["free", "chassis_lead"]
        aim = GimbalAim(-15)
        with mock.patch("track_camera_start.wait_for_track", side_effect=[False, True, True]), \
             mock.patch("track_camera_start.sweep_link_issue", return_value=None):
            result = find_track_view(ep, mock.Mock(), aim, Event(), mock.Mock(),
                                     home_pitch=-15, free_mode="free", follow_mode="chassis_lead", home_since=0)
        self.assertIsNone(result)
        self.assertEqual(aim.pitch, -20)
        ep.chassis.drive_speed.assert_not_called()

    def test_no_camera_frame_prevents_starting_sweep(self):
        ep = mock.Mock()
        feed = mock.Mock()
        feed.tracking.return_value = track_drive.LaneSnapshot()
        with mock.patch("track_camera_start.wait_for_track", return_value=False):
            issue = find_track_view(ep, feed, GimbalAim(-15), Event(), mock.Mock(),
                                    home_pitch=-15, free_mode="free", follow_mode="chassis_lead", home_since=0)
        self.assertIn("图传未更新", issue)
        ep.gimbal.moveto.assert_not_called()
        ep.set_robot_mode.assert_not_called()
        ep.chassis.drive_speed.assert_not_called()

    def test_sta_handshake_failure_stops_before_version_query_and_restores_ips(self):
        ep = mock.Mock()
        config = SimpleNamespace(LOCAL_IP_STR=None, ROBOT_IP_STR=None)
        sdk = SimpleNamespace(config=config, robot=SimpleNamespace(Robot=lambda: ep))

        def handshake(**kwargs):
            self.assertEqual(kwargs, {"conn_type": "sta", "proto_type": "udp"})
            self.assertEqual(config.LOCAL_IP_STR, "192.0.2.10")
            self.assertEqual(config.ROBOT_IP_STR, "192.0.2.20")
            return False

        ep.initialize.side_effect = handshake
        args = SimpleNamespace(mode="sta", protocol="udp", local_ip="192.0.2.10", robot_ip="192.0.2.20", serial=None)
        with mock.patch.dict(sys.modules, {"robomaster": sdk}):
            with self.assertRaisesRegex(RuntimeError, "未与 EP 建立 STA 握手"):
                with connect_ep(args):
                    self.fail("failed handshake opened an EP session")
        ep.get_version.assert_not_called()
        ep.close.assert_called_once()
        self.assertIsNone(config.LOCAL_IP_STR)
        self.assertIsNone(config.ROBOT_IP_STR)

    def test_sdk_line_points_accept_example_and_firmware_payloads(self):
        line_points = runpy.run_path(str(EXAMPLES / "07_EP巡线.py"))["line_points"]
        points = [(0.31, 0.75, 0, 1), (0.32, 0.8, 0, 1)]
        expected = ((0.31, 0.75), (0.32, 0.8))
        self.assertEqual(line_points(points), expected)
        self.assertEqual(line_points([1, *points]), expected)

    def test_check_connection_does_not_access_gimbal_or_camera(self):
        main = runpy.run_path(str(EXAMPLES / "09_EP底盘循迹.py"))["main"]
        ep = mock.Mock()
        connect = mock.Mock(return_value=nullcontext(ep))
        with mock.patch.dict(main.__globals__, {"connect_ep": connect}):
            main(["--check-connection", "--mode", "ap", "--protocol", "tcp"])
        args = connect.call_args.args[0]
        self.assertEqual((args.mode, args.protocol), ("ap", "tcp"))
        self.assertEqual(ep.mock_calls, [])

    def test_preview_aligns_before_opening_camera_without_driving(self):
        main = runpy.run_path(str(EXAMPLES / "09_EP底盘循迹.py"))["main"]
        ep = mock.Mock()
        ep.get_robot_mode.return_value = "chassis_lead"
        ep.gimbal.sub_angle.side_effect = lambda freq, callback: callback((-15, 0, -15, 0)) or True
        sdk = SimpleNamespace(robot=SimpleNamespace(FREE="free", CHASSIS_LEAD="chassis_lead"))
        feed = mock.Mock()
        feed.tracking.return_value = track_drive.LaneSnapshot()
        camera = mock.Mock(side_effect=lambda *_: nullcontext())
        with mock.patch.dict(sys.modules, {"robomaster": sdk}), \
             mock.patch.object(sys, "argv", ["track", "--preview"]), \
             mock.patch.dict(main.__globals__, {"connect_ep": lambda _: nullcontext(ep),
                                               "open_camera": camera, "TrackFeed": lambda _: nullcontext(feed)}), \
             mock.patch("track_overlay.OverlayWindow") as window:
            main()
        ep.gimbal.move.assert_not_called()
        camera.assert_called_once()
        window.return_value.show.assert_called_once()
        ep.chassis.drive_speed.assert_not_called()
        ep.gimbal.unsub_angle.assert_called_once()

    def test_run_button_passes_live_camera_feed_to_track_control(self):
        main = runpy.run_path(str(EXAMPLES / "09_EP底盘循迹.py"))["main"]
        ep = mock.Mock()
        ep.get_robot_mode.return_value = "chassis_lead"
        ep.gimbal.sub_angle.side_effect = lambda freq, callback: callback((-15, 0, -15, 0)) or True
        sdk = SimpleNamespace(robot=SimpleNamespace(FREE="free", CHASSIS_LEAD="chassis_lead"))
        connect = mock.Mock(return_value=nullcontext(ep))
        reader = mock.Mock()
        camera = mock.Mock(return_value=nullcontext(reader))
        feed = mock.Mock()
        track = mock.Mock(return_value=nullcontext(feed))
        drive = mock.Mock()
        with mock.patch.dict(sys.modules, {"robomaster": sdk}), \
             mock.patch.dict(main.__globals__, {"connect_ep": connect, "open_camera": camera,
                                               "TrackFeed": track, "drive_session": drive}):
            main([])
        track.assert_called_once_with(reader)
        self.assertIs(drive.call_args.args[0], feed)
        args = connect.call_args.args[0]
        self.assertTrue(args.run)
        self.assertTrue(args.until_straight)
        self.assertTrue(args.keep_preview)
        self.assertEqual(args.web_port, 8765)
        self.assertEqual((args.speed, args.send_hz, args.seconds), (0.24, 25, 32))
        self.assertIsInstance(drive.call_args.kwargs["curve"], track_drive.CurveExit)

    def test_one_meter_mode_subscribes_position_and_uses_only_speed_commands(self):
        main = runpy.run_path(str(EXAMPLES / "09_EP底盘循迹.py"))["main"]
        ep = mock.Mock()
        ep.get_robot_mode.return_value = "chassis_lead"
        ep.gimbal.sub_angle.side_effect = lambda freq, callback: callback((-15, 0, -15, 0)) or True
        sdk = SimpleNamespace(robot=SimpleNamespace(FREE="free", CHASSIS_LEAD="chassis_lead"))
        drive = mock.Mock()
        with mock.patch.dict(sys.modules, {"robomaster": sdk}), \
             mock.patch.dict(main.__globals__, {"connect_ep": lambda _: nullcontext(ep),
                                               "open_camera": lambda *_: nullcontext(),
                                               "TrackFeed": lambda _: nullcontext(), "drive_session": drive}):
            main(["--run", "--distance", "1", "--speed", "0.20"])
        _, send, args = drive.call_args.args
        distance = drive.call_args.kwargs["distance"]
        ep.chassis.sub_position.assert_called_once_with(cs=1, freq=20, callback=distance.publish_position)
        ep.chassis.unsub_position.assert_called_once()
        self.assertEqual((distance.target, args.speed, args.seconds, args.send_hz), (1.0, 0.20, 25, 25))
        send(0.14, 3)
        send(0.0, 0.0)
        self.assertEqual(ep.chassis.drive_speed.call_args_list, [mock.call(x=0.14, y=0.0, z=3, timeout=0.35),
                                                                mock.call(x=0.0, y=0.0, z=0.0)])
        ep.chassis.move.assert_not_called()

    def test_curve_mode_wires_chassis_feedback_and_uses_distance_as_limit(self):
        main = runpy.run_path(str(EXAMPLES / "09_EP底盘循迹.py"))["main"]
        ep = mock.Mock()
        ep.get_robot_mode.return_value = "chassis_lead"
        ep.gimbal.sub_angle.side_effect = lambda freq, callback: callback((-15, 0, -15, 0)) or True
        sdk = SimpleNamespace(robot=SimpleNamespace(FREE="free", CHASSIS_LEAD="chassis_lead"))
        drive = mock.Mock()
        with mock.patch.dict(sys.modules, {"robomaster": sdk}), \
             mock.patch.dict(main.__globals__, {"connect_ep": lambda _: nullcontext(ep),
                                               "open_camera": lambda *_: nullcontext(),
                                               "TrackFeed": lambda _: nullcontext(), "drive_session": drive}):
            main(["--run", "--until-straight"])
        options = drive.call_args.kwargs
        ep.chassis.sub_position.assert_called_once_with(cs=1, freq=20, callback=options["distance"].publish_position)
        ep.chassis.sub_attitude.assert_called_once_with(freq=20, callback=options["curve"].publish_attitude)
        ep.chassis.unsub_attitude.assert_called_once()
        self.assertEqual(options["distance"].target, 3.0)
        self.assertEqual((drive.call_args.args[2].speed, drive.call_args.args[2].seconds), (0.24, 32))

    def test_failed_calibration_keeps_video_open_without_starting_chassis(self):
        main = runpy.run_path(str(EXAMPLES / "09_EP底盘循迹.py"))["main"]
        ep = mock.Mock()
        ep.get_robot_mode.return_value = "chassis_lead"
        ep.gimbal.sub_angle.side_effect = lambda freq, callback: callback((-11.6, -2.8, -11.6, 0)) or True
        sdk = SimpleNamespace(robot=SimpleNamespace(FREE="free", CHASSIS_LEAD="chassis_lead"))
        feed = mock.Mock()
        camera = mock.Mock(return_value=nullcontext())
        preview = mock.Mock()
        drive = mock.Mock()
        wait = GimbalAim.wait_until_aligned
        with mock.patch.dict(sys.modules, {"robomaster": sdk}), \
             mock.patch.object(GimbalAim, "wait_until_aligned", lambda aim: wait(aim, timeout=0)), \
             mock.patch.dict(main.__globals__, {"connect_ep": lambda _: nullcontext(ep),
                                               "open_camera": camera, "TrackFeed": lambda _: nullcontext(feed),
                                               "preview_session": preview, "drive_session": drive}):
            main(["--preview", "--web-port", "8765"])
        camera.assert_called_once_with(ep, "360p")
        preview.assert_called_once()
        self.assertIs(preview.call_args.args[0], feed)
        self.assertEqual(preview.call_args.args[1].web_port, 8765)
        self.assertIn("回传俯仰 -11.6°", preview.call_args.args[2])
        drive.assert_not_called()
        ep.chassis.drive_speed.assert_not_called()


if __name__ == "__main__":
    unittest.main()
