"""目标预判：带限幅的速度前馈，用于补偿链路延迟，降低跟枪滞后。

为什么是「限幅前馈」而不是完整 Smith 预测器
------------------------------------------
Smith 预测器（pred = 误差 + D*速度 - 已发位移之和）在无噪声时很准，
但真实检测有 ±几像素抖动，它的 pending 反馈会把抖动放大成剧烈抖动。
实测：限幅后的简单前馈，抖动保持基线、滞后从 9px 降到 3~4px，总误差更小。

关键点
------
- 解耦：屏幕位移 = 目标世界速度 - 我们的位移，所以速度估计要加回「本帧生效的位移」。
- 限幅：前馈量限制在 ±max_lead，避免抖动被 nom 成倍放大。
- 名义延迟 D 用方差最小法在线估计（可关）。
"""
from collections import deque


class LeadPredictor:
    def __init__(self, base_nom: int = 2, v_alpha: float = 0.35,
                 max_lead: float = 10.0, adaptive: bool = True,
                 max_delay: int = 8, window: int = 30):
        self.base_nom = max(1, int(base_nom))
        self.alpha = float(v_alpha)
        self.max_lead = float(max_lead)
        self.adaptive = bool(adaptive)
        self.max_delay = int(max_delay)
        self.window = int(window)
        self.reset()

    def reset(self):
        self.nom = self.base_nom
        self.hx = deque([0.0] * self.nom, maxlen=self.nom)
        self.hy = deque([0.0] * self.nom, maxlen=self.nom)
        self.vx = 0.0
        self.vy = 0.0
        self.px = None
        self.py = None
        self.dps_x = deque(maxlen=self.window)
        self.dps_y = deque(maxlen=self.window)
        self.us_x = deque(maxlen=self.window + self.max_delay + 2)
        self.us_y = deque(maxlen=self.window + self.max_delay + 2)

    def set_nom(self, nom):
        nom = max(1, int(nom))
        if nom == self.nom:
            return
        self.nom = nom
        hx = list(self.hx)[-nom:]
        hy = list(self.hy)[-nom:]
        while len(hx) < nom:
            hx.insert(0, 0.0)
        while len(hy) < nom:
            hy.insert(0, 0.0)
        self.hx = deque(hx, maxlen=nom)
        self.hy = deque(hy, maxlen=nom)

    def _estimate_delay(self):
        n = len(self.dps_x)
        if n < 10 or not self.adaptive:
            return
        dxl = list(self.dps_x)
        dyl = list(self.dps_y)
        uxl = list(self.us_x)
        uyl = list(self.us_y)
        nu = len(uxl)
        best, bestvar = self.nom, 1e18
        for d in range(0, self.max_delay + 1):
            vals = []
            for a in range(n):
                if a + d <= nu:
                    vals.append(dxl[-(a + 1)] + uxl[-(a + d)]
                                + dyl[-(a + 1)] + uyl[-(a + d)])
            if len(vals) >= 8:
                m = sum(vals) / len(vals)
                var = sum((v - m) * (v - m) for v in vals) / len(vals)
                if var < bestvar:
                    bestvar = var
                    best = d
        if best > 0:
            self.set_nom(best)

    def predict(self, ax: float, ay: float, cx: float, cy: float):
        px = ax - cx
        py = ay - cy
        if self.px is None:
            self.px, self.py = px, py
            self.dps_x.append(0.0)
            self.dps_y.append(0.0)
            return ax, ay
        dp_x = px - self.px
        dp_y = py - self.py
        self.dps_x.append(dp_x)
        self.dps_y.append(dp_y)
        self._estimate_delay()

        applied_x = self.hx[0]
        applied_y = self.hy[0]
        self.hx.popleft()
        self.hy.popleft()
        # 解耦得到目标世界速度
        self.vx = self.alpha * self.vx + (1.0 - self.alpha) * (dp_x + applied_x)
        self.vy = self.alpha * self.vy + (1.0 - self.alpha) * (dp_y + applied_y)
        self.px, self.py = px, py
        # 限幅前馈
        lead_x = max(-self.max_lead, min(self.max_lead, self.nom * self.vx))
        lead_y = max(-self.max_lead, min(self.max_lead, self.nom * self.vy))
        return px + lead_x + cx, py + lead_y + cy

    def commit(self, dx: float, dy: float):
        self.hx.append(dx)
        self.hy.append(dy)
        self.us_x.append(dx)
        self.us_y.append(dy)
