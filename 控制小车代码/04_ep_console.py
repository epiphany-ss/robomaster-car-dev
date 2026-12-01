"""Compatibility entry; the actual console now lives in 小车交互显示."""
from pathlib import Path
import runpy
import sys

folder = Path(__file__).resolve().parents[1] / "小车交互显示"
sys.path.insert(0, str(folder))
if __name__ == "__main__":
    runpy.run_path(str(folder / "04_ep_console.py"), run_name="__main__")
