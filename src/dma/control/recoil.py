"""Recoil compensation ("压枪").

The v2 pipeline deliberately did not model recoil (see ADR-0002): the camera line
only accounts for *our own* commands, so the upward kick of each shot looks like
the world moving.  That is fine for aiming, but it means spraying needs a separate
downward pull, which is what the external Logitech/Lua macros used to provide.

This module adds that pull inside the engine: after every shot the crosshair is
nudged back down along a decaying profile, so the operator can hold the trigger
without the view climbing off the target.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

from ..core.config import RecoilCfg


@dataclass
class RecoilState:
    since: float = 0.0        # seconds since the reference shot
    active: bool = False


class RecoilController:
    """Decaying downward pull after each shot."""

    def __init__(self, cfg: RecoilCfg):
        self.cfg = cfg
        self._last_shot = -1e9
        self._shots = 0
        self._pattern = self._parse_pattern(getattr(cfg, "pattern_deg", ""))

    @staticmethod
    def _parse_pattern(text: str):
        out = []
        for part in str(text).replace(";", ",").split(","):
            part = part.strip()
            if not part:
                continue
            try:
                out.append(float(part))
            except ValueError:
                continue
        return out

    def reset(self) -> None:
        self._last_shot = -1e9
        self._shots = 0

    def on_shot(self, now: float) -> None:
        # 连发间隔超过 pattern_reset_s 视为新的一次扫射，重新从第 1 发算
        gap = float(getattr(self.cfg, "pattern_reset_s", 0.6))
        if now - self._last_shot > gap:
            self._shots = 0
        self._last_shot = now
        self._shots += 1

    def aim_offset(self, now: float, frame_h: float = 720.0) -> tuple[float, float]:
        """吸附中心应该上移多少屏幕像素（返回 y 为负 = 向上）。

        依据公开的 Valorant 武器数据：悍狼(Warden) 每发子弹的垂直后坐力（度）
        约 0.45 / 0.9 / 1.8 / 3.2（13.09 调整后），连发时累加。
        常见 bot 的做法（pattern compensation）是：把已知弹道按比例直接加在
        瞄准目标上（而不是只拉一下鼠标）—— 因为闭环会把敌人重新拉回中心。
        """
        cfg = self.cfg
        if not getattr(cfg, "enabled", False):
            return 0.0, 0.0
        comp = float(getattr(cfg, "pattern_comp", 0.0))
        if comp <= 0.0 or not self._pattern or self._shots <= 0:
            return 0.0, 0.0
        gap = float(getattr(cfg, "pattern_reset_s", 0.6))
        if now - self._last_shot > gap:
            return 0.0, 0.0
        n = min(self._shots, len(self._pattern))
        deg = sum(self._pattern[:n])
        vfov = float(getattr(cfg, "vfov_deg", 70.5)) or 70.5
        px_per_deg = float(frame_h) / vfov
        return 0.0, -deg * px_per_deg * comp

    def step(self, now: float, dt: float) -> tuple[float, float]:
        """Return the (dx, dy) pull to add to the controller output this tick."""
        cfg = self.cfg
        if not cfg.enabled:
            return 0.0, 0.0
        elapsed = now - self._last_shot
        if elapsed < 0.0 or elapsed > cfg.window_s:
            return 0.0, 0.0
        # Linear decay over the window: strongest right after the shot, zero at the end.
        remain = 1.0 - (elapsed / max(1e-6, cfg.window_s))
        # Distribute the configured total pull over the window.
        # 悍狼的弹道：前 stable_shots 发稳定，之后垂直后坐力快速上扬
        shots = self._shots
        grow = 1.0
        if shots > cfg.stable_shots:
            grow = cfg.growth
        rate = (cfg.pull_px * grow) / max(1e-6, cfg.window_s)
        dy = rate * dt * remain
        # Cap the per-tick contribution so a long frame cannot yank the view.
        dy = min(dy, cfg.max_per_tick_px)
        return 0.0, dy
