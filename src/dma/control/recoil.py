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
        self._shift_t0: Optional[float] = None   # 第 stable_shots 枪的时刻（上移起点）

    def reset(self) -> None:
        self._last_shot = -1e9
        self._shots = 0
        self._shift_t0 = None

    def on_shot(self, now: float) -> None:
        # 连发间隔超过 0.6s 视为新的一次扫射，重新从第 1 发算
        if now - self._last_shot > 0.6:
            self._shots = 0
            self._shift_t0 = None
        self._last_shot = now
        self._shots += 1
        if self._shots >= self.cfg.stable_shots and self._shift_t0 is None:
            # 第 stable_shots 枪之后开始：吸附中心逐渐上移
            self._shift_t0 = now

    def aim_offset(self, now: float) -> tuple[float, float]:
        """吸附中心的上移量（屏幕坐标，y 负 = 向上）。

        闭环会把敌人一直拉回屏幕中心，所以只拉鼠标（压枪）没有用：
        第 3 枪之后准星机制本身上跳，必须让瞄准点（吸附中心）也跟着上移。
        从上移起点开始按比例在 aim_shift_ramp_s 内逐渐升到 aim_shift_px 并保持。
        """
        cfg = self.cfg
        if not cfg.enabled or cfg.aim_shift_px <= 0.0 or self._shift_t0 is None:
            return 0.0, 0.0
        elapsed = now - self._shift_t0
        if elapsed <= 0.0:
            return 0.0, 0.0
        frac = min(1.0, elapsed / max(1e-3, cfg.aim_shift_ramp_s))
        # 停火一段时间后逐渐回落到中心（否则会一直抬着准星）
        since = now - self._last_shot
        if since > cfg.aim_shift_hold_s + cfg.aim_shift_decay_s:
            return 0.0, 0.0
        if since > cfg.aim_shift_hold_s:
            frac *= 1.0 - (since - cfg.aim_shift_hold_s) / max(1e-3, cfg.aim_shift_decay_s)
        return 0.0, -cfg.aim_shift_px * frac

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
