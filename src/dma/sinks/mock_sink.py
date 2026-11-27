import csv
from .base import MouseSink

class MockSink(MouseSink):
    def __init__(self, csv_path: str = "out/replay.csv"):
        self._csv = open(csv_path, "w", newline="")
        self._writer = csv.writer(self._csv)
        self._writer.writerow(["frame", "dx", "dy", "in_fov"])

    def move_rel(self, dx: float, dy: float) -> None:
        # 这里的 in_fov 先写死为 1，后面替换真实逻辑
        self._writer.writerow([0, f"{dx:.3f}", f"{dy:.3f}", 1])

    def click(self, button: str = "left") -> None:
        pass

    def stop(self) -> None:
        pass

    def close(self):
        self._csv.close()
