from __future__ import annotations

class EMA:
    def __init__(self, alpha=0.35):
        self.alpha = float(alpha)
        self.value = None

    def update(self, x):
        x = float(x)
        if self.value is None:
            self.value = x
        else:
            self.value = self.alpha * x + (1.0 - self.alpha) * self.value
        return self.value


def deadzone(dx, dy, dz=5.0):
    dx = 0.0 if abs(dx) <= dz else dx
    dy = 0.0 if abs(dy) <= dz else dy
    return dx, dy
