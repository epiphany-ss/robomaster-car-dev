"""Launch the EP desktop console. No connection is made until the user clicks."""
import argparse
import ctypes
import logging
from pathlib import Path
import sys
import tkinter as tk

from ep_console.catalog import OUTPUT


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--demo", action="store_true", help="Offline simulator; no robot connection")
    parser.add_argument("--pair", action="store_true", help="Isolated QR pairing window")
    parser.add_argument("--smoke", action="store_true", help="Render and close without connecting")
    parser.add_argument("--screenshot", type=Path, help="Save the smoke-test window image")
    args = parser.parse_args()
    try:
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except (AttributeError, OSError):
        pass
    OUTPUT.mkdir(parents=True, exist_ok=True)
    logs = OUTPUT / "logs"
    logs.mkdir(exist_ok=True)
    stream = open(logs / "console.log", "a", encoding="utf-8", buffering=1)
    if sys.stdout is None:
        sys.stdout = stream
    if sys.stderr is None:
        sys.stderr = stream
    logging.basicConfig(filename=str(logs / "console.log"), level=logging.WARNING,
                        format="%(asctime)s %(levelname)s %(message)s")
    if args.pair:
        from ep_console.pairing import run_pairing
        run_pairing()
        return
    from ep_console.backend import ConsoleController
    from ep_console.ui import ConsoleWindow
    if args.demo:
        from ep_console.demo import DemoRobot
        controller = ConsoleController(robot_factory=DemoRobot)
    else:
        controller = ConsoleController()
    root = tk.Tk()
    # Keep the 1440 px dashboard usable on Windows displays with high DPI.
    root.tk.call("tk", "scaling", 1.25)
    window = ConsoleWindow(root, controller, demo=args.demo)
    callback_errors = []
    def report_callback(error_type, error, traceback):
        callback_errors.append(error)
        logging.error("Tk callback failed", exc_info=(error_type, error, traceback))
        window.log("错误", "界面操作异常：" + str(error))
    root.report_callback_exception = report_callback
    if args.smoke:
        if args.demo:
            root.after(300, window.toggle_connection)
            root.after(1000, window.start_video)
        def finish():
            if args.screenshot:
                from PIL import ImageGrab
                root.update_idletasks()
                x, y = root.winfo_rootx(), root.winfo_rooty()
                args.screenshot.parent.mkdir(parents=True, exist_ok=True)
                ImageGrab.grab(bbox=(x, y, x + root.winfo_width(), y + root.winfo_height())).save(str(args.screenshot))
            window.close()
        root.after(4000 if args.demo else 2000, finish)
        root.after(15000, root.destroy)
    try:
        root.mainloop()
    finally:
        controller.quit()
        controller.done.wait(8)
    if args.smoke:
        if callback_errors or not controller.done.is_set():
            raise RuntimeError("UI smoke failed: callbacks or shutdown did not complete")
        print("UI smoke passed; demo={}, connected_at_exit={}".format(args.demo, controller.connected))


if __name__ == "__main__":
    main()
