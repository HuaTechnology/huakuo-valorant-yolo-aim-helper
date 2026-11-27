"""兼容入口。

历史包袱：v1 时代 `aim` 这个别名执行的是本文件（→ qt_gui.py）。为了让「直接敲
aim」在**已经打开的终端**里也立刻走 v2（不动任何 shell 配置），本文件现在转发到
v2 的统一 CLI：无参数时等价于 `aim2 run --aim`。

v1 GUI 仍然可用：`aim-v1`（直接执行 qt_gui.py），或用 `DMA_LEGACY=1` 启动本文件。
"""
from __future__ import annotations

import os
import sys

_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(_ROOT, "src"))

if os.environ.get("DMA_LEGACY") == "1":  # 显式回滚到 v1 GUI
    from dma import qt_gui  # noqa: F401

    qt_gui.main()
else:
    from dma.cli import main as cli_main

    raise SystemExit(cli_main(sys.argv[1:] or ["gui", "--aim"]))
