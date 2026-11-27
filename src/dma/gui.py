"""兼容入口：gui.py 也启动 PySide6 成熟 GUI（旧 tkinter 版在 gui_tk.py）。"""
import os
import sys

_src = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _src not in sys.path:
    sys.path.insert(0, _src)

from dma.qt_gui import main as _qt_main  # noqa: E402

if __name__ == "__main__":
    _qt_main()
