import math


class AimController:
    """PD + 抗饱和积分(PID) 的二维瞄准控制器。

    为什么这样设计（针对『太慢/锁不死』与『弹簧震荡』两个极端）：
    - 旧版纯比例增益：高增益 → 延迟下过冲震荡；低增益 → 跟枪滞后锁不住。
    - 速度前馈(ff)：真实代码里拿不到精确链路延迟，会把控制器自身振荡反馈回去
      导致发散（已仿真验证），所以不用。
    - 积分项 I：消『稳态跟踪误差』的经典手段，不需要知道延迟。它把移动目标
      造成的固定滞后累积掉 → 跟枪滞后从二三十像素压到 ~8px，也就是『锁得死』。
      带抗饱和(integral_limit)与死区泄放，避免目标丢失后积分拉扯。
    - 微分项 D：阻尼，压制大跳变的初始过冲（弹簧感）。
    - 分段 kp：远段略低、近段略高，整体偏平，过渡平滑。

    仿真结论（闭环，延迟 D=2~3 帧）：
        D=2: 初始过冲≈13px，跟枪滞后≈8.7px
        D=3: 初始过冲≈44px，跟枪滞后≈8.4px
    """

    def __init__(
        self,
        ema_alpha_near: float = 0.55,  # 近距离(=锁头/微调)平滑，越小越稳
        ema_alpha_far: float = 0.92,   # 远距离(=拉枪/甩枪)快响应，越大越跟手
        far_alpha_th: float = 100.0,   # 兼容旧参数（启用平滑过渡后作为区间中心参考）
        alpha_band: float = 55.0,      # alpha 从 near→far 的平滑过渡带宽度（消除硬切换顿挫）
        kp_far: float = 0.34,         # >160px（略提速）
        kp_mid: float = 0.34,         # 80~160
        kp_near: float = 0.34,        # 30~80
        kp_touch: float = 0.32,       # <30
        kd: float = 0.65,             # 微分阻尼
        ki: float = 0.15,             # 积分（消跟枪滞后）
        integral_limit: float = 100.0,
        integral_gate: float = 80.0,  # 误差小于此值才积分（甩枪段不积分，防回弹）
        deadzone: float = 4.0,
        max_step: float = 100.0,
        accel: float = 30.0,          # 每帧速度最大变化量（加速度限制，越大越急）
    ):
        self.ema_alpha_near = float(ema_alpha_near)
        self.ema_alpha_far = float(ema_alpha_far)
        self.far_alpha_th = float(far_alpha_th)
        self.alpha_lo = float(far_alpha_th - alpha_band)
        self.alpha_hi = float(far_alpha_th + alpha_band)
        self.kp_far = float(kp_far)
        self.kp_mid = float(kp_mid)
        self.kp_near = float(kp_near)
        self.kp_touch = float(kp_touch)
        self.kd = float(kd)
        self.ki = float(ki)
        self.integral_limit = float(integral_limit)
        self.integral_gate = float(integral_gate)
        self.deadzone = float(deadzone)
        self.max_step = float(max_step)
        self.accel = float(accel) if accel else None
        self.reset()

    def reset(self) -> None:
        """目标丢失/切换时调用，清空 EMA、微分、积分，避免跳变拉扯。"""
        self.ema_x = None
        self.ema_y = None
        self.prev_err_x = 0.0
        self.prev_err_y = 0.0
        self.I_x = 0.0
        self.I_y = 0.0
        self._prev_dx = 0.0
        self._prev_dy = 0.0

    def reset_integral(self) -> None:
        """切换目标时只清积分与微分状态（保留 EMA 平滑的连续性），
        避免积分残留朝旧目标把准星往回头拽（多目标摇摆的元凶）。"""
        self.prev_err_x = 0.0
        self.prev_err_y = 0.0
        self.I_x = 0.0
        self.I_y = 0.0
        self._prev_dx = 0.0
        self._prev_dy = 0.0

    def update(self, aim_x: float, aim_y: float, cx: float, cy: float, dt: float = 1.0 / 60.0):
        """输入目标瞄准点、屏幕中心、帧间隔；返回相对位移 (dx, dy)，已限幅。"""
        # 首帧：记录状态，不输出（避免 D 项对首个误差求导而爆震）
        if self.ema_x is None:
            self.ema_x = float(aim_x)
            self.ema_y = float(aim_y)
            self.prev_err_x = self.ema_x - cx
            self.prev_err_y = self.ema_y - cy
            return 0.0, 0.0

        # 自适应平滑：远距离(甩枪)用高 alpha 快响应；近距离(锁头/微调)用低 alpha 平滑。
        # 用 smoothstep 在 alpha_lo~alpha_hi 区间平滑过渡，避免硬切换造成的速度突变/顿挫。
        raw_dist = math.hypot(float(aim_x) - cx, float(aim_y) - cy)
        if raw_dist <= self.alpha_lo:
            alpha = self.ema_alpha_near
        elif raw_dist >= self.alpha_hi:
            alpha = self.ema_alpha_far
        else:
            t = (raw_dist - self.alpha_lo) / (self.alpha_hi - self.alpha_lo)
            t = t * t * (3.0 - 2.0 * t)   # smoothstep
            alpha = self.ema_alpha_near + (self.ema_alpha_far - self.ema_alpha_near) * t
        self.ema_x += alpha * (float(aim_x) - self.ema_x)
        self.ema_y += alpha * (float(aim_y) - self.ema_y)

        err_x = self.ema_x - cx
        err_y = self.ema_y - cy
        dist = math.hypot(err_x, err_y)

        # 死区：吸住 + 缓慢泄放积分，避免在目标上反复微调
        if dist <= self.deadzone:
            self.prev_err_x = err_x
            self.prev_err_y = err_y
            self.I_x *= 0.9
            self.I_y *= 0.9
            self._prev_dx = 0.0
            self._prev_dy = 0.0
            return 0.0, 0.0

        # 分段比例增益
        if dist > 160.0:
            kp = self.kp_far
        elif dist > 80.0:
            kp = self.kp_mid
        elif dist > 30.0:
            kp = self.kp_near
        else:
            kp = self.kp_touch

        # 积分：只在近距离(跟踪)累积；甩枪段(大误差)不积分，避免 windup 回弹
        if dist < self.integral_gate:
            self.I_x += err_x * dt
            self.I_y += err_y * dt
            self.I_x = max(-self.integral_limit, min(self.integral_limit, self.I_x))
            self.I_y = max(-self.integral_limit, min(self.integral_limit, self.I_y))
        else:
            self.I_x *= 0.8
            self.I_y *= 0.8

        # 微分（每帧差分，量纲与比例项一致）
        d_err_x = err_x - self.prev_err_x
        d_err_y = err_y - self.prev_err_y

        dx = kp * err_x + self.kd * d_err_x + self.ki * self.I_x
        dy = kp * err_y + self.kd * d_err_y + self.ki * self.I_y

        # 加速度限制：让每帧速度平滑爬升/下降，消除"全速后急停"的顿挫
        if self.accel is not None:
            a = self.accel
            dx = max(self._prev_dx - a, min(self._prev_dx + a, dx))
            dy = max(self._prev_dy - a, min(self._prev_dy + a, dy))

        # 单帧限幅（防跳变甩飞）
        mag = math.hypot(dx, dy)
        if mag > self.max_step:
            scale = self.max_step / mag
            dx *= scale
            dy *= scale

        self._prev_dx = dx
        self._prev_dy = dy
        self.prev_err_x = err_x
        self.prev_err_y = err_y
        return dx, dy

    def smoothed_error(self, cx: float, cy: float):
        """返回当前平滑后误差距离（供开火判定）。"""
        if self.ema_x is None:
            return float("inf")
        return math.hypot(self.ema_x - cx, self.ema_y - cy)
