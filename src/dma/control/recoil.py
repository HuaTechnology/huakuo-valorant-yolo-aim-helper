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

    def reset(self) -> None:
        self._last_shot = -1e9
        self._shots = 0

    def on_shot(self, now: float) -> None:
        # 连发间隔超过 0.6s 视为新的一次扫射，重新从第 1 发算
        if now - self._last_shot > 0.6:
            self._shots = 0
        self._last_shot = now
        # 上限保护：连发计数不允许无限累积（否则吸附中心会被顶到上限）
        self._shots = min(self._shots + 1, self.cfg.stable_shots + 8)

    def aim_offset(self, now: float) -> tuple[float, float]:
        """Screen-space offset to ADD to the aim center, to follow the crosshair rise.

        The aim loop is closed: it always drives the enemy's aim point back to
        ``center``.  A downward mouse pull alone is therefore cancelled by the loop
        and the enemy stays under the screen center, while the bullets (recoil
        pattern after the stable shots) go above it.  The fix is to move the
        *set-point* itself upward by the recoil rise.
        """
        cfg = self.cfg
        if not cfg.enabled or cfg.aim_shift_px <= 0.0:
            return 0.0, 0.0
        # first ``stable_shots`` shots are stable; from the next one the rise starts
        extra = self._shots - cfg.stable_shots + 1
        if extra <= 0:
            return 0.0, 0.0
        rise = min(cfg.aim_shift_max_px, extra * cfg.aim_shift_px)
        elapsed = now - self._last_shot
        if elapsed < 0.0:
            return 0.0, 0.0
        if elapsed <= cfg.aim_shift_hold_s:
            factor = 1.0
        elif elapsed <= cfg.aim_shift_hold_s + cfg.aim_shift_decay_s:
            factor = 1.0 - (elapsed - cfg.aim_shift_hold_s) / max(1e-6, cfg.aim_shift_decay_s)
        else:
            factor = 0.0
        return 0.0, -rise * factor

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
