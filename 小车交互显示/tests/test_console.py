"""Hardware-free controller and GUI integration tests, using the real scheduler."""
import pathlib
import queue
import re
import runpy
import sys
import tempfile
import threading
import time
import tkinter as tk
from types import SimpleNamespace
import unittest
from unittest import mock

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / "控制小车代码" / "Python控制示例"))
from ep_console import backend, ui
from ep_console.backend import ConsoleController, Lease, number, integer
from ep_console.catalog import audit_features
from ep_console.demo import DemoRobot
from ep_console.recording import FPS, record_video
from ep_console.ui import ConsoleWindow
from ep_console.video_metrics import FrameRate


def until(predicate, seconds=3):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.015)
    raise AssertionError("Timed out waiting for expected state")


class ValidationTests(unittest.TestCase):
    def test_invalid_and_nonfinite_motion_values_rejected(self):
        for value in ("nan", "inf", "-inf", "wrong", 999):
            with self.assertRaises(ValueError):
                number(value, -1, 1)
        with self.assertRaises(ValueError):
            integer(1.5, 1, 8)
        self.assertEqual(integer("0", 0, 1), 0)

    def test_manual_intent_expires_without_ui_renewal(self):
        now = [0]
        lease = Lease(clock=lambda: now[0])
        lease.set("chassis", (0.1, 0, 0))
        now[0] = 0.29
        self.assertIsNotNone(lease.get())
        now[0] = 0.31
        self.assertIsNone(lease.get())
        self.assertFalse(lease.renew())
        self.assertIsNone(lease.get())
        lease.clear()
        lease.renew()
        self.assertIsNone(lease.get())

    def test_retained_features_have_sources_and_sdk_interfaces(self):
        result = audit_features()
        self.assertEqual(len(result), 12)
        self.assertTrue(all(row["status"] == "齐全" for row in result), result)
        self.assertTrue(all(row["count"] > 0 for row in result))


class ControllerTests(unittest.TestCase):
    def setUp(self):
        self.robot = DemoRobot()
        self.controller = ConsoleController(robot_factory=lambda: self.robot)
        self.controller.submit("connect", mode="sta")
        until(lambda: self.controller.connected and len(self.controller.subscriptions) == 6)

    def tearDown(self):
        self.controller.quit()
        self.assertTrue(self.controller.done.wait(5), "Controller failed to close")

    def test_open_and_connect_do_not_send_nonzero_motion(self):
        time.sleep(0.12)
        self.assertFalse(any(method in ("move", "moveto", "drive_speed", "drive_wheels", "fire") for _, method, _ in self.robot.calls))

    def test_release_and_expiry_send_zero_motion(self):
        self.assertTrue(self.controller.hold("chassis", (0.15, 0, 0)))
        until(lambda: any(method == "drive_speed" and p.get("x", 0) > 0 for _, method, p in self.robot.calls))
        until(lambda: self.controller._last_drive is None, seconds=1.2)
        self.assertTrue(any(method == "drive_speed" and p.get("x") == 0 for _, method, p in self.robot.calls))
        self.assertTrue(self.controller.hold("wheels", (20, 0, 0, 0)))
        until(lambda: any(method == "drive_wheels" and p.get("w1") == 20 for _, method, p in self.robot.calls))
        self.controller.release()
        until(lambda: self.controller._last_drive is None)
        self.assertTrue(any(method == "drive_wheels" and all(p.get(w) == 0 for w in ("w1", "w2", "w3", "w4"))
                            for _, method, p in self.robot.calls))

    def test_straight_speed_ramps_to_target_and_release_sends_zero(self):
        for target in (0.30, -0.30):
            start = len(self.robot.calls)
            self.assertTrue(self.controller.hold("chassis", (target, 0, 0)))

            def reached_target():
                self.controller.lease.renew()
                return any(name == "drive_speed" and p["x"] == target
                           for _, name, p in self.robot.calls[start:])

            until(reached_target)
            self.controller.release()
            until(lambda: self.controller._last_drive is None)
            speeds = [p["x"] for _, name, p in self.robot.calls[start:] if name == "drive_speed"]
            self.assertGreater(len(speeds), 2)
            self.assertLess(0, speeds[0] / target)
            self.assertLess(speeds[0] / target, 1)
            self.assertEqual(speeds[-2:], [target, 0])
            self.assertEqual(list(map(abs, speeds[:-1])), sorted(map(abs, speeds[:-1])))
            history, _ = self.controller.wave_snapshot()
            self.assertEqual([value for _, value in history["drive_x"]][-len(speeds):], speeds)

    def test_turns_do_not_wait_for_a_wheel_stop_ack(self):
        def unexpected_wheel_call(**kwargs):
            self.fail("普通转向不应发送四轮指令")

        self.robot.chassis.drive_wheels = unexpected_wheel_call
        for turn in (-30, 30):
            self.assertTrue(self.controller.hold("chassis", (0, 0, turn)))
            until(lambda: any(name == "drive_speed" and p.get("z") == turn
                              for _, name, p in self.robot.calls), seconds=0.5)
            self.controller.release()
            until(lambda: self.controller._last_drive is None, seconds=0.5)
            self.assertEqual(self.robot.calls[-1], ("chassis", "drive_speed", {"x": 0, "y": 0, "z": 0}))

    def test_gimbal_lease_stops_without_video_or_gui(self):
        self.assertTrue(self.controller.hold("gimbal", (10, 0)))
        until(lambda: any(module == "gimbal" and p.get("pitch_speed") == 10 for module, _, p in self.robot.calls))
        until(lambda: any(module == "gimbal" and p.get("pitch_speed") == 0 for module, _, p in self.robot.calls))

    def test_action_is_nonblocking_and_emergency_stop_cancels(self):
        self.controller.submit("move", x=0.2, y=0, z=0, speed=0.5)
        until(lambda: "chassis" in self.controller.actions)
        action = self.controller.actions["chassis"][0]
        self.assertFalse(self.controller.hold("chassis", (0.1, 0, 0)))
        self.controller.emergency_stop()
        until(lambda: action.cancelled and not self.controller.stop_requested.is_set())
        self.assertFalse(self.controller.actions)
        self.assertTrue(any(name == "drive_speed" and p == {"x": 0, "y": 0, "z": 0}
                            for _, name, p in self.robot.calls))

    def test_normal_action_completion(self):
        self.controller.submit("gimbal_center")
        until(lambda: "gimbal" in self.controller.actions)
        until(lambda: not self.controller.actions)

    def test_stop_discards_queued_fire_and_motion(self):
        entered, release = threading.Event(), threading.Event()
        def slow_adc(**kwargs):
            entered.set()
            release.wait(2)
            return 0
        self.robot.sensor_adaptor.get_adc = slow_adc
        self.controller.submit("sensor_query", id=1, port=1)
        self.assertTrue(entered.wait(1))
        self.controller.submit("fire", type="ir")
        self.controller.submit("move", x=0.2, y=0, z=0, speed=0.5)
        self.controller.emergency_stop()
        release.set()
        until(lambda: self.controller.commands.empty())
        time.sleep(0.1)
        self.assertFalse(any(name in ("fire", "move") for _, name, _ in self.robot.calls))

    def test_slow_light_ack_does_not_delay_motion_release(self):
        entered, release = threading.Event(), threading.Event()
        def slow_led(**kwargs):
            entered.set()
            release.wait(2)
            return True
        self.robot.led.set_led = slow_led
        self.controller.hold("gimbal", (10, 0))
        until(lambda: self.controller._last_drive is not None)
        self.controller.submit("led", comp="all", effect="on", r=0, g=0, b=255)
        self.assertTrue(entered.wait(1))
        self.controller.release()
        until(lambda: self.controller._last_drive is None, seconds=0.5)
        release.set()

    def test_stale_callbacks_after_unsubscribe_and_disconnect_ignored(self):
        callback = self.robot.callbacks[("battery", "battery_info")]
        self.controller.submit("subscribe", key="battery", enabled=False)
        until(lambda: self.controller.subscriptions["battery"] == "未订阅")
        callback(99)
        self.assertNotIn("battery", self.controller.snapshot()[0])
        old = self.robot.callbacks[("chassis", "position")]
        self.controller.disconnect()
        old((999, 999, 999))
        until(lambda: self.controller.device is None)
        self.assertNotIn("position", self.controller.snapshot()[0])

    def test_failed_subscription_can_be_retried(self):
        self.robot.gimbal.sub_angle = lambda **kw: False
        self.controller.submit("subscribe", key="gimbal", enabled=True)
        until(lambda: self.controller.subscriptions.get("gimbal") == "订阅失败")
        del self.robot.gimbal.sub_angle
        self.controller.submit("subscribe", key="gimbal", enabled=True)
        until(lambda: "gimbal" in self.controller.snapshot()[0])

    def test_retry_replaces_an_existing_subscription(self):
        old = self.robot.callbacks[("battery", "battery_info")]
        self.controller.submit("subscribe", key="battery", enabled=True)
        until(lambda: self.robot.callbacks.get(("battery", "battery_info")) is not old)
        old(99)
        self.assertNotEqual(self.controller.snapshot()[0].get("battery", (0, None))[1], 99)

    def test_health_failure_disconnects_and_sends_stop(self):
        self.robot.get_version = lambda: None
        until(lambda: not self.controller.connected, seconds=5)
        until(lambda: self.controller.device is None)
        self.assertTrue(any(method == "drive_speed" and p.get("x") == 0 for _, method, p in self.robot.calls))

    def test_zero_servo_angle_and_sensor_io_are_valid(self):
        self.controller.submit("servo_query", index=1)
        self.controller.submit("sensor_query", id=1, port=1)
        until(lambda: "servo_query" in self.controller.latest and "sensor_query" in self.controller.latest)
        self.assertEqual(self.controller.latest["servo_query"][1]["角度 °"], 0)
        self.assertEqual(self.controller.latest["sensor_query"][1]["IO"], 0)

    def test_malformed_actuation_never_reaches_device(self):
        self.controller.submit("move", x="nan", y=0, z=0, speed=0.5)
        self.controller.submit("servo_move", index=9, angle=0)
        self.controller.submit("fire", type="invalid")
        until(lambda: self.controller.commands.empty())
        time.sleep(0.1)
        self.assertFalse(any(name in ("move", "moveto", "fire") for _, name, _ in self.robot.calls))

    def test_media_concurrent_with_control_and_clean_shutdown(self):
        with tempfile.TemporaryDirectory() as folder:
            original = backend.OUTPUT
            backend.OUTPUT = pathlib.Path(folder)
            strategies = []
            read_frame = self.robot.camera.read_video_frame

            def spy_frame(**kwargs):
                strategies.append(kwargs["strategy"])
                return read_frame(**kwargs)

            self.robot.camera.read_video_frame = spy_frame
            try:
                self.controller.submit("video_start", resolution="360p", strategy="newest")
                self.controller.submit("audio_start", seconds=1)
                until(lambda: self.controller.video_running and self.controller.audio_running)
                until(lambda: self.controller.get_frame()[0] is not None)
                self.controller.submit("recording_start")
                until(lambda: strategies.count("pipeline") >= 3)
                self.controller.hold("chassis", (0.1, 0, 0))
                until(lambda: self.controller._last_drive is not None)
                self.controller.emergency_stop()
                until(lambda: self.controller._last_drive is None)
                until(lambda: not self.controller.audio_running)
                recordings = list(pathlib.Path(folder).glob("*.wav"))
                self.assertEqual(len(recordings), 1)
                self.assertGreater(recordings[0].stat().st_size, 44)
                self.controller.submit("recording_stop")
                until(lambda: not self.controller.recording_thread.is_alive())
                until(lambda: strategies[-1] == "newest")
                videos = list((pathlib.Path(folder) / "视频").glob("*.mp4"))
                self.assertEqual(len(videos), 1)
                self.assertFalse(videos[0].name.endswith(".part.mp4"))
                self.assertTrue(self.controller.video_running)
                self.controller.submit("video_stop")
                until(lambda: not self.controller.video_running)
            finally:
                backend.OUTPUT = original

    def test_vision_switch_drops_previous_mode_callbacks(self):
        self.controller.submit("vision_start", name="marker", color="blue")
        until(lambda: self.controller.vision_name == "marker")
        old = self.robot.callbacks[("vision", "detect_info")]
        self.controller.submit("vision_start", name="person", color="blue")
        until(lambda: self.controller.vision_name == "person")
        old(["old-mode-sentinel"])
        values = self.controller.snapshot()[0].get("vision", (0, None))[1]
        self.assertNotEqual(values, ["old-mode-sentinel"])

    def test_wire_cancel_uses_action_id_and_cancel_control_bit(self):
        from robomaster.action import ActionDispatcher
        from robomaster.chassis import ChassisMoveAction
        from robomaster.gimbal import GimbalMoveAction
        from robomaster.servo import ServoSetAngleAction
        sent = []
        client = SimpleNamespace(hostbyte=1, send_msg=lambda msg: sent.append(msg))
        device = SimpleNamespace(action_dispatcher=ActionDispatcher(client), client=client)
        for action_cls in (ChassisMoveAction, GimbalMoveAction, ServoSetAngleAction):
            action = action_cls()
            action._action_id = 17
            self.controller._cancel_action(device, "test", action)
            self.assertEqual(sent[-1].get_proto()._action_id, 17)
            self.assertEqual(sent[-1].get_proto()._action_ctrl, 1)
            self.assertTrue(action.is_completed)


class LifecycleTests(unittest.TestCase):
    def test_failed_initialize_before_modules_discovered_is_recoverable(self):
        class PartialRobot:
            def initialize(self, **kwargs):
                return False
            @property
            def chassis(self):
                raise KeyError("chassis")
            @property
            def gimbal(self):
                raise KeyError("gimbal")
            def close(self):
                pass
        controller = ConsoleController(robot_factory=PartialRobot)
        try:
            with self.assertLogs("ep_console.backend", level="ERROR"):
                controller.submit("connect", mode="sta")
                until(lambda: controller.device is None and not controller.pending_connection)
            self.assertFalse(controller.connected)
            self.assertTrue(controller._thread.is_alive())
            controller.robot_factory = DemoRobot
            controller.submit("connect", mode="ap")
            until(lambda: controller.connected)
        finally:
            controller.quit()
            self.assertTrue(controller.done.wait(5))

    def test_reconnect_rejects_previous_robot_data(self):
        robots = []
        def factory():
            robot = DemoRobot()
            robots.append(robot)
            return robot
        controller = ConsoleController(robot_factory=factory)
        try:
            controller.submit("connect", mode="sta")
            until(lambda: "position" in controller.snapshot()[0])
            old = robots[0].callbacks[("chassis", "position")]
            controller.disconnect()
            until(lambda: controller.device is None)
            controller.submit("connect", mode="ap")
            until(lambda: controller.connected and "position" in controller.snapshot()[0])
            old((999, 999, 999))
            self.assertNotEqual(controller.snapshot()[0]["position"][1], (999, 999, 999))
            self.assertTrue(robots[0].closed.is_set())
        finally:
            controller.quit()
            self.assertTrue(controller.done.wait(5))


class RecordingTests(unittest.TestCase):
    def test_frame_rate_reflects_missing_camera_frames(self):
        counter = FrameRate()
        self.assertEqual(counter.measure(100), (None, None))
        for index in range(61):
            counter.append(100 + index / 30)
        rate, gap = counter.measure(102)
        self.assertAlmostEqual(rate, 30)
        self.assertAlmostEqual(gap, 1 / 30)
        rate, gap = counter.measure(103)
        self.assertAlmostEqual(rate, 15)
        self.assertAlmostEqual(gap, 1)
        self.assertEqual(counter.measure(104), (0, 2))

    def test_recording_preserves_frame_order_and_short_camera_gap(self):
        import cv2
        import numpy as np

        samples = queue.Queue()
        stop = threading.Event()
        for slot, brightness in ((0, 20), (1, 70), (2, 120), (6, 170), (7, 220)):
            samples.put((1 + slot / FPS, np.full((48, 64, 3), brightness, dtype=np.uint8)))
        stop.set()
        with tempfile.TemporaryDirectory() as folder:
            path, stale, quality = record_video(folder, samples, stop, lambda status: None)
            self.assertFalse(stale)
            self.assertIn("最大间隔 133 ms", quality)
            capture = cv2.VideoCapture(str(path))
            try:
                self.assertAlmostEqual(capture.get(cv2.CAP_PROP_FPS), FPS)
                actual = []
                while True:
                    ok, frame = capture.read()
                    if not ok:
                        break
                    actual.append(frame.mean())
            finally:
                capture.release()
        expected = [20, 70, 120, 120, 120, 120, 170, 220]
        np.testing.assert_allclose(actual, expected, atol=5)


class LineFollowTests(unittest.TestCase):
    def setUp(self):
        script = pathlib.Path(__file__).resolve().parents[2] / "控制小车代码" / "Python控制示例" / "07_EP巡线.py"
        self.script = runpy.run_path(str(script))

    def test_gimbal_aligns_before_enabling_chassis_follow(self):
        ep = mock.Mock()
        action = ep.gimbal.moveto.return_value
        action.wait_for_completed.return_value = True
        action.has_succeeded = True
        ep.set_robot_mode.return_value = True
        ep.get_robot_mode.return_value = "chassis_lead"
        self.script["align_gimbal"](ep, "chassis_lead", -15)
        self.assertEqual(ep.mock_calls, [
            mock.call.gimbal.moveto(pitch=-15, yaw=0, pitch_speed=30, yaw_speed=45),
            mock.call.gimbal.moveto().wait_for_completed(timeout=8),
            mock.call.set_robot_mode(mode="chassis_lead"),
            mock.call.get_robot_mode(),
        ])

    def test_mode_mismatch_aborts_before_starting_line_follow(self):
        ep = mock.Mock()
        ep.gimbal.moveto.return_value.has_succeeded = True
        ep.gimbal.moveto.return_value.wait_for_completed.return_value = True
        ep.get_robot_mode.return_value = "free"
        sdk = SimpleNamespace(config=SimpleNamespace(LOCAL_IP_STR=None, ROBOT_IP_STR=None), robot=SimpleNamespace(
            Robot=lambda: ep, CHASSIS_LEAD="chassis_lead"), vision=SimpleNamespace())
        with mock.patch.dict(sys.modules, {"robomaster": sdk}), mock.patch.object(
                sys, "argv", ["line", "--run", "--local-ip", "192.0.2.10"]):
            with self.assertRaisesRegex(RuntimeError, "未确认云台跟随底盘"):
                self.script["main"]()
        ep.camera.start_video_stream.assert_not_called()
        ep.chassis.drive_speed.assert_not_called()
        ep.close.assert_called_once()

    def track_frame(self, curved=False, both_edges=True):
        import cv2
        import numpy as np

        frame = np.full((360, 640, 3), (110, 50, 30), dtype=np.uint8)
        near_left, near_right = (118, 359), (522, 359)
        far_left, far_right = ((270, 110), (475, 110)) if curved else ((210, 110), (430, 110))
        cv2.fillConvexPoly(frame, np.int32([near_left, near_right, far_right, far_left]), (180, 180, 180))
        cv2.line(frame, near_left, far_left, (0, 220, 235), 7)
        if both_edges:
            cv2.line(frame, near_right, far_right, (0, 220, 235), 7)
        return frame

    def test_yellow_track_uses_both_edges_and_slows_on_a_bend(self):
        detect = self.script["yellow_corridor"]
        steer = self.script["steering"]
        straight = detect(self.track_frame())
        self.assertGreaterEqual(len(straight), 3)
        self.assertAlmostEqual(sum(straight[0][:2]) / 2, 0.5, places=2)
        curved = detect(self.track_frame(curved=True))
        self.assertGreaterEqual(len(curved), 3)
        near, far = (sum(pair[:2]) / 2 for pair in (curved[0], curved[-1]))
        bend = far - near
        forward, turn = steer(near + 0.68 * bend, 0.16, bend)
        self.assertGreater(turn, 0)
        self.assertLess(forward, 0.16)
        self.assertEqual(detect(self.track_frame(both_edges=False)), [])

    def test_calibrated_mask_keeps_anchored_edges_and_rejects_side_reflection(self):
        import numpy as np

        hsv = np.full((100, 160, 3), (0, 0, 110), dtype=np.uint8)
        hsv[51:, 34:40] = (35, 115, 210)
        hsv[51:, 116:122] = (35, 115, 210)
        hsv[51:, 136:] = (50, 75, 205)
        anchors = [(37 / 160, 119 / 160, y) for y in (.93, .88, .82)]
        mask = self.script["calibrated_yellow_mask"](hsv, anchors)
        self.assertTrue(np.all(mask[60:90, [37, 119]]))
        self.assertFalse(np.any(mask[:, 136:]))

    def test_near_start_requires_both_close_edges_and_caps_speed(self):
        detect = self.script["yellow_corridor"]
        frame = self.track_frame()
        frame[:284] = (180, 180, 180)
        self.assertEqual(detect(frame), [])
        self.assertEqual(len(detect(frame, near_start=True)), 3)
        camera = mock.Mock()
        camera.read_video_frame.side_effect = [frame, frame, self.track_frame(both_edges=False)]
        chassis = mock.Mock()
        aim = self.script["GimbalAim"](-15)
        aim.publish((2, 0, -15, 0))
        args = SimpleNamespace(run=True, color="yellow", seconds=5, speed=0.16, preview=False, near_start=True, calibrated_yellow=False)
        self.script["follow_loop"](camera, chassis, self.script["LineFeed"](), args, aim)
        self.assertEqual(chassis.drive_speed.call_count, 2)
        forward = chassis.drive_speed.call_args_list[0].kwargs["x"]
        self.assertGreater(forward, 0)
        self.assertLessEqual(forward, 0.06)
        self.assertEqual(chassis.drive_speed.call_args_list[-1], mock.call(x=0, y=0, z=0))

    def test_frame_loss_stops_automatic_run(self):
        camera = mock.Mock()
        frame = self.track_frame()
        camera.read_video_frame.side_effect = [frame, frame] + [queue.Empty] * 20
        chassis = mock.Mock()
        args = SimpleNamespace(run=True, color="yellow", seconds=2, speed=0.16, preview=False, near_start=False, calibrated_yellow=False)
        aim = self.script["GimbalAim"](-15)
        aim.publish((-15, 0, -15, 0))
        result = self.script["follow_loop"](camera, chassis, self.script["LineFeed"](), args, aim)
        self.assertEqual(result, 0)
        self.assertGreater(chassis.drive_speed.call_args_list[0].kwargs["x"], 0)
        self.assertEqual(chassis.drive_speed.call_args_list[-1], mock.call(x=0, y=0, z=0))

    def test_gimbal_drift_stops_run_even_with_valid_lane(self):
        camera = mock.Mock()
        frame = self.track_frame()
        aim = self.script["GimbalAim"](-15)
        self.assertIn("未收到", aim.check(time.monotonic()))
        aim.publish((2, 0, -15, 95))
        self.assertIsNone(aim.check(time.monotonic()))
        self.assertIn("未收到", aim.check(time.monotonic() + 1))
        chassis = mock.Mock()
        args = SimpleNamespace(run=True, color="yellow", seconds=2, speed=0.08, preview=False, near_start=False, calibrated_yellow=False)

        def frames():
            yield frame
            yield frame
            aim.publish((2, 22, -15, 117))
            yield frame

        camera.read_video_frame.side_effect = frames()
        result = self.script["follow_loop"](camera, chassis, self.script["LineFeed"](), args, aim)
        self.assertEqual(result, 0)
        self.assertEqual(chassis.drive_speed.call_count, 2)
        self.assertEqual(chassis.drive_speed.call_args_list[-1], mock.call(x=0, y=0, z=0))


class TerminalDriveTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        script = pathlib.Path(__file__).resolve().parents[2] / "控制小车代码" / "Python控制示例" / "08_EP终端控制.py"
        cls.terminal = runpy.run_path(str(script))

    def test_terminal_stop_takes_priority_over_queued_keys(self):
        read_key = self.terminal["read_key"]
        for keys, expected in ((["\xe0", "H"], "w"), (["w", " ", "s"], "stop"), (["w", " ", "\x1b"], "exit")):
            keys = list(keys)
            self.assertEqual(read_key(lambda: bool(keys), lambda: keys.pop(0)), expected)

    def test_terminal_motion_releases_when_video_expires(self):
        process = self.terminal["motion_input"]
        robot = DemoRobot()
        controller = ConsoleController(robot_factory=lambda: robot)
        settings = SimpleNamespace(speed=.12, turn=20)
        try:
            controller.submit("connect", mode="sta")
            until(lambda: controller.connected and not controller.pending_connection)
            controller.submit("video_start", resolution="360p", strategy="pipeline")
            until(lambda: controller.get_frame()[0] is not None)
            frame, stamp = controller.get_frame()
            picture = self.terminal["terminal_image"](frame, 80, 25)
            self.assertIn("\x1b[38;2;", picture)
            process(controller, "w", settings, time.monotonic() - stamp)
            until(lambda: any(name == "drive_speed" and p.get("x", 0) > 0 for _, name, p in robot.calls))
            process(controller, None, settings, self.terminal["VIDEO_MAX_AGE"] + .01)
            until(lambda: any(name == "drive_speed" and p.get("x") == 0 for _, name, p in robot.calls))
        finally:
            controller.quit()
            self.assertTrue(controller.done.wait(5))


class GuiTests(unittest.TestCase):
    def test_all_pages_render_and_operate_against_simulator(self):
        robot = DemoRobot()
        controller = ConsoleController(robot_factory=lambda: robot)
        root = tk.Tk()
        root.tk.call("tk", "scaling", 1.25)
        root.withdraw()
        errors = []
        root.report_callback_exception = lambda *args: errors.append(args)
        window = ConsoleWindow(root, controller, demo=True)
        temp = tempfile.TemporaryDirectory()
        old_output = ui.OUTPUT
        ui.OUTPUT = pathlib.Path(temp.name)
        try:
            self.assertFalse(controller.connected)
            self.assertEqual(window.connect_button["text"], "连接小车")
            window.toggle_connection()
            deadline = time.monotonic() + 2
            while not window.connected and time.monotonic() < deadline:
                root.update()
                time.sleep(0.02)
            self.assertTrue(window.connected)
            self.assertEqual(window.vars["drive_speed"].get(), "0.35")
            window.show_straight_speed()
            self.assertEqual(window.current_page, "参数曲线")
            channels = window.waveform.channels
            self.assertEqual([channels.get(i) for i in channels.curselection()], ["下发速度 X", "车身速度 X"])
            window.show("驾驶总览")
            window.vars["drive_speed"].set("")
            for direction, yaw in (("turn_left", -30), ("turn_right", 30)):
                window.drive(direction)
                until(lambda: any(name == "drive_speed" and p.get("z") == yaw
                                  for _, name, p in robot.calls))
                window.release()
                until(lambda: controller._last_drive is None)
            for title in window.pages:
                window.show(title)
                root.update()
                window.update_data()
            for mode, label in (("chassis_lead", "云台跟随车头"), ("free", "自由模式")):
                window.send("robot_mode", mode=mode)
                deadline = time.monotonic() + 1
                while label not in window.robot_mode_status.get() and time.monotonic() < deadline:
                    root.update()
                    time.sleep(0.02)
                self.assertEqual(robot.mode, mode)
                self.assertIn(label, window.robot_mode_status.get())
            self.assertIn("参数曲线", window.pages)
            window.send("vision_start", name="marker", color="blue")
            until(lambda: controller.vision_name == "marker")
            window.show("驾驶总览")
            window.start_video()
            until(lambda: controller.get_frame()[0] is not None)
            window.render_video()
            metrics_pattern = r"收帧 \d+\.\d fps · 预览 \d+\.\d fps · 最大间隔 \d+ ms"
            deadline = time.monotonic() + 3
            while not re.search(metrics_pattern, window.video_metrics.get()) and time.monotonic() < deadline:
                root.update()
                time.sleep(0.02)
            self.assertRegex(window.video_metrics.get(), metrics_pattern)
            window.send("video_stop")
            until(lambda: controller.get_frame()[0] is None)
            window.render_video()
            self.assertLess(window.video_label.winfo_reqheight(), 400)
            window.show("灯光与发射器")
            window.fire("ir")
            time.sleep(0.1)
            self.assertFalse(any(method == "fire" for _, method, _ in robot.calls))
            window.armed.set(True)
            window.fire("ir")
            until(lambda: any(method == "fire" for _, method, _ in robot.calls))
            self.assertFalse(window.armed.get())
            window.export_csv()
            window.export_events()
            self.assertEqual(len(list(pathlib.Path(temp.name).glob("*.csv"))), 1)
            self.assertEqual(len(list(pathlib.Path(temp.name).glob("*.txt"))), 1)
            self.assertEqual(errors, [])
        finally:
            controller.quit()
            self.assertTrue(controller.done.wait(5))
            root.destroy()
            ui.OUTPUT = old_output
            temp.cleanup()


if __name__ == "__main__":
    unittest.main(verbosity=2)
