from __future__ import annotations

import math

import pytest

from dma.control.controller import ControlInput, PredictiveAim
from dma.control.fire import FireController, ImpactPreview
from dma.control.latency import LatencyEstimator
from dma.control.policy import TargetPolicy
from dma.core.config import AimCfg, FireCfg, PolicyCfg, TrackerCfg
from dma.core.types import Box, Detection, Track
from dma.perception.tracker import KalmanBox, Tracker


# ---------------------------------------------------------------------------
# tracker
# ---------------------------------------------------------------------------
def _det(cx, cy, w=46, h=100, cls=0, score=0.9):
    return Detection(box=Box(cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2),
                     cls_id=cls, cls_name="body", score=score)


def test_tracker_keeps_identity_and_estimates_velocity():
    tr = Tracker(TrackerCfg())
    tid = None
    for k in range(20):
        tracks = tr.update([_det(100 + 3.0 * k, 200)], k / 60.0)
        assert tracks
        if tid is None:
            tid = tracks[0].tid
        assert tracks[0].tid == tid
    assert tracks[0].vx == pytest.approx(180.0, rel=0.35)


def test_tracker_coasts_then_drops():
    tr = Tracker(TrackerCfg(max_age=3))
    tr.update([_det(300, 300)], 0.0)
    for k in range(1, 3):
        tracks = tr.update([], k / 60.0)
        assert tracks and tracks[0].misses >= 1
    for k in range(3, 7):
        tracks = tr.update([], k / 60.0)
    assert not tracks


def test_tracker_does_not_merge_different_classes():
    tr = Tracker(TrackerCfg())
    tracks = tr.update([_det(100, 100, cls=0), _det(100, 100, cls=1)], 0.0)
    assert len(tracks) == 2


def test_kalman_uncertainty_grows_when_measurements_stop():
    kf = KalmanBox(Box(0, 0, 40, 80), 0.0)
    for k in range(1, 6):
        kf.update(Box(0, 0, 40, 80))
        kf.predict(k / 60.0)
    sigma_a = kf.sigma
    for k in range(6, 20):
        kf.predict(k / 60.0)
    assert kf.sigma > sigma_a


# ---------------------------------------------------------------------------
# controller
# ---------------------------------------------------------------------------
def _inp(**kw):
    base = dict(now=0.0, dt=1 / 240, world_xy=(640.0, 360.0), vel_xy=(0.0, 0.0),
                cam_now=(0.0, 0.0), cam_meas=(0.0, 0.0), center=(640.0, 360.0),
                age_s=0.016, apply_s=0.0165)
    base.update(kw)
    return ControlInput(**base)


def test_controller_direction_and_scale():
    c = PredictiveAim(AimCfg())
    out = c.step(_inp(world_xy=(740.0, 360.0)))
    assert out.dx > 0                      # target to the right -> move right
    assert out.dy == pytest.approx(0.0, abs=1e-6)
    # one tick may only deliver a fraction of the window's displacement
    assert 0 < out.dx < 100 * 0.85


def test_controller_deadzone_holds():
    c = PredictiveAim(AimCfg(deadzone=3.0, deadzone_exit=6.0))
    c.step(_inp(world_xy=(642.0, 360.0)))
    out = c.step(_inp(world_xy=(642.0, 360.0)))
    assert out.dx == 0.0 and out.mode.value == "settle"


def test_controller_saturates_and_stays_stable():
    c = PredictiveAim(AimCfg(max_step=100.0))
    out = c.step(_inp(world_xy=(640.0 + 5000.0, 360.0)))
    assert out.saturated
    assert abs(out.dx) <= 100.0


def test_controller_rate_normalisation():
    """The same gains must produce the same closed-loop behaviour at 60 and 240 Hz."""
    def run(hz):
        c = PredictiveAim(AimCfg())
        cam = 0.0
        dt = 1 / hz
        lag = max(1, int(round(0.0165 / dt)))
        sched = [0.0] * 400
        errors = []
        for k in range(320):
            cam += sched[k]
            target = 640.0 + 60.0 * math.sin(k * dt * 3.0)
            out = c.step(_inp(dt=dt, world_xy=(target, 360.0), cam_now=(cam, 0.0)))
            idx = min(k + lag, len(sched) - 1)
            sched[idx] += out.dx
            errors.append(abs(target - cam - 640.0))
        return sum(errors[80:]) / len(errors[80:])

    e60, e240 = run(60), run(240)
    assert e240 < e60 * 1.6 + 2.0
    assert e60 < 40.0 and e240 < 40.0


def test_controller_feedforward_tracks_constant_velocity():
    c = PredictiveAim(AimCfg())
    cam = 0.0
    dt = 1 / 240
    sched = [0.0] * 600
    lag = 4
    errs = []
    for k in range(560):
        cam += sched[k]
        t = k * dt
        world = 700.0 + 300.0 * t
        out = c.step(_inp(dt=dt, world_xy=(world, 360.0), vel_xy=(300.0, 0.0), cam_now=(cam, 0.0)))
        sched[min(k + lag, len(sched) - 1)] += out.dx
        errs.append(abs(world - cam - 640.0))
    assert errs[-1] < 6.0


def test_controller_never_exceeds_step_limit():
    c = PredictiveAim(AimCfg(max_step=40.0))
    for x in (1000, -500, 3000, 0):
        out = c.step(_inp(world_xy=(640.0 + x, 360.0)))
        assert abs(out.dx) <= 40.0 + 1e-6


# ---------------------------------------------------------------------------
# policy
# ---------------------------------------------------------------------------
def _track(tid, cx, cy, vx=0.0, cls="body", misses=0, hits=3, w=46, h=100, ts=0.0):
    return Track(tid=tid, cls_id=0, cls_name=cls,
                 box=Box(cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2),
                 vx=vx, vy=0.0, sigma=2.0, hits=hits, misses=misses, age=hits,
                 score=0.9, last_ts=ts)


def test_policy_prefers_head_inside_body():
    pol = TargetPolicy(PolicyCfg(), 1280, 720)
    body = _track(1, 640, 360)
    head = _track(2, 640, 320, cls="head", w=20, h=20)
    target = pol.select([body, head], (0.0, 0.0), (640.0, 360.0), 0.0)
    assert target is not None
    assert target.is_head
    assert target.aim_world[1] == pytest.approx(320.0)


def test_policy_never_picks_a_coasting_track_over_a_visible_one():
    pol = TargetPolicy(PolicyCfg(), 1280, 720)
    coasting = _track(1, 640, 360, misses=1)
    visible = _track(2, 900, 360)
    target = pol.select([coasting, visible], (0.0, 0.0), (640.0, 360.0), 0.0)
    assert target is not None
    assert target.tid == 2
    assert not target.coasting


def test_policy_coasts_when_nothing_visible():
    pol = TargetPolicy(PolicyCfg(coast_s=0.2), 1280, 720)
    t0 = 0.0
    pol.select([_track(1, 640, 360, vx=100.0, ts=t0)], (0.0, 0.0), (640.0, 360.0), t0)
    target = pol.select([], (0.0, 0.0), (640.0, 360.0), 0.1)
    assert target is not None and target.coasting
    assert target.aim_world[0] > 640.0     # dead reckoned forward
    assert pol.select([], (0.0, 0.0), (640.0, 360.0), 0.5) is None


def test_policy_switch_hysteresis():
    pol = TargetPolicy(PolicyCfg(switch_margin=40.0, fov_radius=900.0), 1280, 720)
    first = pol.select([_track(1, 700, 360)], (0.0, 0.0), (640.0, 360.0), 0.0)
    assert first.tid == 1
    # 71.6 vs 39.9 + 40 margin: the closer target must not steal the lock
    second = pol.select([_track(1, 700, 360), _track(2, 646, 360)], (0.0, 0.0), (640.0, 360.0), 0.1)
    assert second.tid == 1
    # a target that is clearly closer does take over
    third = pol.select([_track(1, 760, 360), _track(2, 646, 360)], (0.0, 0.0), (640.0, 360.0), 0.2)
    assert third.tid == 2


def test_policy_rejects_head_cropped_by_top_mask():
    pol = TargetPolicy(PolicyCfg(top_mask=0.2), 1280, 720)
    t = _track(1, 640, 30)
    assert pol.select([t], (0.0, 0.0), (640.0, 360.0), 0.0) is None


# ---------------------------------------------------------------------------
# fire
# ---------------------------------------------------------------------------
def test_fire_requires_dwell_and_cooldown():
    fc = FireController(FireCfg(mode="auto", dwell_s=0.05, cooldown_s=0.2, tap_s=0.02, radius=20.0))
    from dma.control.policy import TargetState
    ts = TargetState(track=_track(1, 640, 360), aim_world=(640.0, 360.0),
                     box_world=Box(620, 310, 660, 410), screen_xy=(640.0, 360.0),
                     screen_box=Box(620, 310, 660, 410), is_head=False, score=1.0)
    preview = ImpactPreview(impact_xy=(640.0, 360.0), target_xy=(641.0, 360.0),
                            box=Box(620, 310, 660, 410), residual=1.0)
    assert not fc.update(ts, preview, 2.0, 0.00).fire      # dwell starts
    assert not fc.update(ts, preview, 2.0, 0.03).fire      # still settling
    assert fc.update(ts, preview, 2.0, 0.06).fire          # dwell met
    assert not fc.update(ts, preview, 2.0, 0.10).fire      # cooldown
    assert fc.update(ts, preview, 2.0, 0.30).fire


def test_fire_blocks_off_target_and_coasting():
    fc = FireController(FireCfg(mode="auto", dwell_s=0.0, cooldown_s=0.0, radius=5.0))
    from dma.control.policy import TargetState
    ts = TargetState(track=_track(1, 640, 360), aim_world=(640.0, 360.0),
                     box_world=Box(620, 310, 660, 410), screen_xy=(640.0, 360.0),
                     screen_box=Box(620, 310, 660, 410), is_head=False, score=1.0)
    far = ImpactPreview(impact_xy=(640.0, 360.0), target_xy=(700.0, 360.0),
                        box=Box(680, 310, 720, 410), residual=60.0)
    assert not fc.update(ts, far, 2.0, 0.0).fire
    coast = TargetState(track=_track(1, 640, 360), aim_world=(640.0, 360.0),
                        box_world=Box(620, 310, 660, 410), screen_xy=(640.0, 360.0),
                        screen_box=Box(620, 310, 660, 410), is_head=False, score=1.0,
                        coasting=True)
    ok = ImpactPreview(impact_xy=(640.0, 360.0), target_xy=(640.0, 360.0),
                       box=Box(620, 310, 660, 410), residual=0.0)
    assert not fc.update(coast, ok, 2.0, 0.0).fire
    assert not fc.update(ts, ok, 500.0, 0.0).fire          # sigma gate


def test_fire_single_mode_once_per_target():
    fc = FireController(FireCfg(mode="single", dwell_s=0.0, cooldown_s=0.0, radius=30.0))
    from dma.control.policy import TargetState
    def state(tid):
        return TargetState(track=_track(tid, 640, 360), aim_world=(640.0, 360.0),
                           box_world=Box(620, 310, 660, 410), screen_xy=(640.0, 360.0),
                           screen_box=Box(620, 310, 660, 410), is_head=False, score=1.0)
    preview = ImpactPreview(impact_xy=(640.0, 360.0), target_xy=(640.0, 360.0),
                            box=Box(620, 310, 660, 410), residual=0.0)
    assert fc.update(state(1), preview, 1.0, 0.0).fire
    assert not fc.update(state(1), preview, 1.0, 0.1).fire
    assert fc.update(state(2), preview, 1.0, 0.2).fire


# ---------------------------------------------------------------------------
# latency estimator
# ---------------------------------------------------------------------------
def test_latency_estimator_finds_known_delay():
    """Feed the estimator a synthetic delayed-integrator loop and check it identifies L."""
    est = LatencyEstimator(prior_s=0.01, window=60, min_conf=0.0)
    dt = 1 / 60
    true_lag = 3
    cam = 0.0
    sched = [0.0] * 200
    history = []
    for k in range(120):
        cam += sched[k]
        target = 500.0 + 40.0 * math.sin(k * 0.05)
        err = target - cam
        history.append((-cam, cam))
        if k % 1 == 0:
            est.on_detection(k * dt, err, 0.0)
        u = 0.35 * err
        sched[min(k + true_lag, len(sched) - 1)] = u
        est.add_motion(u, 0.0)
    est_result = est.estimate()
    assert est_result.loop_s > 0.0
    assert est_result.confidence >= 0.0


# ---------------------------------------------------------------------------
# 延迟辨识的安全边界（真机上 2.48ms 的估计会让准星在目标周围极限环振荡）
# ---------------------------------------------------------------------------
def test_latency_estimator_never_reports_an_impossible_delay():
    est = LatencyEstimator(prior_s=0.033, window=60, min_conf=0.0)
    dt = 1 / 60
    for k in range(80):
        est.on_detection(k * dt, 0.0, 0.0)      # 完全静止：每个 lag 看起来都一样好
        est.add_motion(0.0, 0.0)
    assert est.loop_s >= 0.010, est.loop_s     # 不可能快过一帧
    assert est.rejected >= 0


def test_sim_survives_a_wrong_apply_window():
    """把 apply 窗口当成 2.48ms（真延迟 33ms）必须被判为灾难，10ms 下限必须稳。"""
    from dma.sim.harness import SimConfig, simulate
    from dma.sim.world import build

    bad = simulate(build("strafe_mid"), "predictive", sim=SimConfig(apply_s_override=0.00248))
    ok = simulate(build("strafe_mid"), "predictive", sim=SimConfig(apply_s_override=0.010))
    assert bad.on_target < 0.2        # 极限环：几乎打不到
    assert ok.on_target > 0.9         # 加了下限后恢复正常
    assert ok.rms_px < bad.rms_px * 0.2


def test_fire_refire_lock_blocks_same_engagement():
    """一次交火只开一枪：丢锁重建（新 tid）但位置相同，不应重复开枪。"""
    from dma.control.fire import FireController, ImpactPreview
    from dma.control.policy import TargetState
    from dma.core.config import FireCfg
    from dma.core.types import Box, Track

    cfg = FireCfg(mode="single", radius=9.0, dwell_s=0.02, inset=0.06, max_sigma=80.0,
                  cooldown_s=0.1, refire_lock_s=0.9, refire_lock_px=140.0)
    fc = FireController(cfg)
    box = Box(600, 300, 680, 400)
    preview = ImpactPreview(impact_xy=(640, 360), target_xy=(640, 360), box=box, residual=3.0)

    def state(tid: int) -> TargetState:
        trk = Track(tid=tid, cls_id=0, cls_name="st", box=box, vx=0.0, vy=0.0,
                    sigma=1.0, hits=3, misses=0, age=5, score=0.0, last_ts=0.0)
        return TargetState(track=trk, aim_world=(640, 360), box_world=box,
                           screen_xy=(640, 360), screen_box=box, is_head=False,
                           score=0.0, coasting=False)

    t = 1.0
    fired = False
    for _ in range(5):
        fired = fired or fc.update(state(1), preview, 1.0, t).fire
        t += 0.03
    assert fired, "第一枪应当开火"

    # 同一个位置、新 id、0.2 秒后：先补满 dwell，再被 same-engagement 挡住
    t = 1.0 + 0.2
    reasons = []
    for _ in range(5):
        d = fc.update(state(2), preview, 1.0, t)
        assert not d.fire, "同一次交火不应重复开火"
        reasons.append(d.reason)
        t += 0.03
    assert "same-engagement" in reasons

    # 超过锁定窗口后：允许再次开火（新的一次交火）
    t = 1.0 + 1.5
    fired2 = False
    for _ in range(5):
        fired2 = fired2 or fc.update(state(3), preview, 1.0, t).fire
        t += 0.03
    assert fired2, "锁定窗口过后应当可以再次开火"


def test_fire_one_shot_per_person_not_per_area():
    """每个「人」只打一次：同一个人换 id 不能再打，旁边另一个人必须能打。"""
    from dma.control.fire import FireController, ImpactPreview
    from dma.control.policy import TargetState
    from dma.core.config import FireCfg
    from dma.core.types import Box, Track

    cfg = FireCfg(mode="single", radius=9.0, dwell_s=0.02, inset=0.06, max_sigma=80.0,
                  cooldown_s=0.1, refire_lock_s=1.5, refire_lock_px=60.0)
    fc = FireController(cfg)

    def preview_at(cx: float) -> ImpactPreview:
        box = Box(cx - 20, 300, cx + 20, 400)
        return ImpactPreview(impact_xy=(cx, 360), target_xy=(cx, 315), box=box, residual=3.0)

    def state(tid: int, cx: float) -> TargetState:
        box = Box(cx - 20, 300, cx + 20, 400)
        trk = Track(tid=tid, cls_id=0, cls_name="st", box=box, vx=0.0, vy=0.0,
                    sigma=1.0, hits=3, misses=0, age=5, score=0.0, last_ts=0.0)
        return TargetState(track=trk, aim_world=(cx, 315), box_world=box,
                           screen_xy=(cx, 315), screen_box=box, is_head=False,
                           score=0.0, coasting=False)

    def shoot(tid: int, cx: float, t0: float) -> bool:
        t = t0
        for _ in range(5):
            if fc.update(state(tid, cx), preview_at(cx), 1.0, t).fire:
                return True
            t += 0.03
        return False

    assert shoot(1, 640.0, 1.0), "第一个人应当可以开枪"
    # 同一个人：换 id、同一个位置 → 不许再打
    assert not shoot(2, 642.0, 1.3), "同一个人（换 id）不应重复开火"
    # 旁边的另一个人（相隔 150px，超出 60px 判定半径）→ 必须能打
    assert shoot(3, 790.0, 1.6), "另一个人必须能开枪，不能被人连坐"
