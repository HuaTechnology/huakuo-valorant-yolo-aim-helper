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
        self._last_shot = now
        self._shots += 1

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
        rate = cfg.pull_px / max(1e-6, cfg.window_s)
        dy = rate * dt * remain
        # Cap the per-tick contribution so a long frame cannot yank the view.
        dy = min(dy, cfg.max_per_tick_px)
        return 0.0, dy
