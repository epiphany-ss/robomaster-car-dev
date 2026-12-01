"""Hardware-free controller and GUI integration tests, using the real scheduler."""
import pathlib
import sys
import tempfile
import threading
import time
import tkinter as tk
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from ep_console import backend, ui
from ep_console.backend import ConsoleController, Lease, number, integer
from ep_console.catalog import audit_features
from ep_console.demo import DemoRobot
from ep_console.ui import ConsoleWindow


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
        until(lambda: any(method == "drive_speed" and p.get("x") == 0.15 for _, method, p in self.robot.calls))
        until(lambda: self.controller._last_drive is None, seconds=1.2)
        self.assertTrue(any(method == "drive_speed" and p.get("x") == 0 for _, method, p in self.robot.calls))
        self.assertTrue(self.controller.hold("wheels", (20, 0, 0, 0)))
        until(lambda: any(method == "drive_wheels" and p.get("w1") == 20 for _, method, p in self.robot.calls))
        self.controller.release()
        until(lambda: self.controller._last_drive is None)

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
        until(lambda: action.cancelled and not self.controller.actions)
        self.assertTrue(any(name == "drive_wheels" and p.get("w1") == 0 for _, name, p in self.robot.calls))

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
            try:
                self.controller.submit("video_start", resolution="360p", strategy="newest")
                self.controller.submit("audio_start", seconds=1)
                until(lambda: self.controller.video_running and self.controller.audio_running)
                until(lambda: self.controller.get_frame()[0] is not None)
                self.controller.hold("chassis", (0.1, 0, 0))
                until(lambda: self.controller._last_drive is not None)
                self.controller.emergency_stop()
                until(lambda: self.controller._last_drive is None)
                until(lambda: not self.controller.audio_running)
                recordings = list(pathlib.Path(folder).glob("*.wav"))
                self.assertEqual(len(recordings), 1)
                self.assertGreater(recordings[0].stat().st_size, 44)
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
            for title in window.pages:
                window.show(title)
                root.update()
                window.update_data()
            self.assertIn("参数曲线", window.pages)
            window.send("vision_start", name="marker", color="blue")
            until(lambda: controller.vision_name == "marker")
            window.show("驾驶总览")
            window.start_video()
            until(lambda: controller.get_frame()[0] is not None)
            window.render_video()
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
