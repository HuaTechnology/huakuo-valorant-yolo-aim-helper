class PID:
    def __init__(self, kp, ki, kd, out_limit=300.0, integral_limit=50.0):
        self.kp, self.ki, self.kd = kp, ki, kd
        self.out_limit = out_limit
        self.integral_limit = integral_limit
        self.integral = 0.0
        self.prev_error = 0.0
        self.prev_time = None
        self.d_filtered = 0.0

    def update(self, error, now):
        # 动态时间步长 (应对 Mac 帧率波动)
        dt = 1/60.0 if self.prev_time is None else max(now - self.prev_time, 1e-4)
        
        # 1. 比例项 P
        p_term = self.kp * error
        
        # 2. 积分项 I (带抗饱和，防止目标丢失时积分无限累加导致复位拉扯)
        self.integral += error * dt
        self.integral = max(-self.integral_limit, min(self.integral_limit, self.integral))
        i_term = self.ki * self.integral
        
        # 3. 微分项 D (带 EMA 低通滤波，专门用来吃掉 YOLO 框的坐标抖动)
        derivative = (error - self.prev_error) / dt
        alpha = 0.7
        self.d_filtered = alpha * self.d_filtered + (1 - alpha) * derivative
        d_term = self.kd * self.d_filtered
        
        self.prev_error = error
        self.prev_time = now
        
        out = p_term + i_term + d_term
        return max(-self.out_limit, min(self.out_limit, out))
