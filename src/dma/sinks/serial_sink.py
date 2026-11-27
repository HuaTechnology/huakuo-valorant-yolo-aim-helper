import queue, threading, time, glob
import serial
from .base import MouseSink
from .. import protocol as P

class SerialSink(MouseSink):
    def __init__(self, port: str = "auto", baud: int = 921600, gain: float = 1.0, heartbeat_ms: int = 100):
        self.port = port if port != "auto" else self._resolve_port()
        self.ser = serial.Serial(self.port, baud, timeout=0.01, write_timeout=0.05)
        self.gain = gain
        self.heartbeat_s = heartbeat_ms / 1000.0
        self.q = queue.Queue(maxsize=4096)
        self._seq = 0
        self._stop = threading.Event()
        threading.Thread(target=self._worker, daemon=True).start()

    @staticmethod
    def _resolve_port():
        cands = glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/cu.wchusbserial*")
        if not cands: raise RuntimeError("未找到串口")
        return sorted(cands)[0]

    def _next_seq(self):
        self._seq = (self._seq + 1) & 0xFF
        return self._seq

    def _send(self, frame: bytes):
        t0 = time.monotonic()
        try:
            n = self.ser.write(frame)
            if n != len(frame):
                print(f"[SINK] 部分写入 {n}/{len(frame)}")
        except Exception as e:
            print(f"[SINK] write异常: {e}")
        dt = time.monotonic() - t0
        if dt > 0.02:
            print(f"[SINK] write慢 {dt*1000:.1f}ms")

    def _worker(self):
        last_hb = 0.0
        while not self._stop.is_set():
            try:
                frame = self.q.get(timeout=0.01)
                self._send(frame)
            except queue.Empty: pass
            now = time.monotonic()
            if now - last_hb >= self.heartbeat_s:
                self._send(P.pack_heartbeat(self._next_seq()))
                last_hb = now

    def clear_queue(self):
        while not self.q.empty():
            try: self.q.get_nowait()
            except queue.Empty: break

    def move_rel(self, dx: float, dy: float) -> None:
        # [spring_fix] 分包发送，避免单次位移超 127 被截断
        dx = int(round(dx * self.gain))
        dy = int(round(dy * self.gain))
        while dx != 0 or dy != 0:
            sx = max(-127, min(127, dx))
            sy = max(-127, min(127, dy))
            frame = P.pack_move(sx, sy, self._next_seq())
            try: self.q.put_nowait(frame)
            except queue.Full:
                print(f"[SINK] 队列满丢弃!")
            dx -= sx
            dy -= sy

    def click(self, button: str = "left") -> None:
        self._send(P.pack_button(1, self._next_seq()))

    def release(self, button: str = "left") -> None:
        self._send(P.pack_button(0, self._next_seq()))

    def stop(self) -> None:
        self._send(P.pack_stop(self._next_seq()))

    def close(self):
        self.stop()
        time.sleep(0.05)
        self._stop.set()
        self.ser.close()
