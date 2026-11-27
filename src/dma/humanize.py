import random
import math

class BezierHumanizer:
    def __init__(self):
        pass

    def _get_easing(self, t, curve_type):
        # 缓动曲线：1=平滑，2=极速起步，3=极速收尾
        if curve_type == 1: return t * t * (3.0 - 2.0 * t)
        elif curve_type == 2: return 1.0 - pow(1.0 - t, 3)
        elif curve_type == 3: return t * t * t
        else: return t

    def _single_bezier(self, dx, dy, steps, start_curve_type, end_curve_type):
        distance = math.hypot(dx, dy)
        mid_x, mid_y = dx / 2, dy / 2
        
        # 弧度（甩狙的弧线感）
        offset_mag = max(5, distance * random.uniform(0.1, 0.3))
        angle = math.atan2(dy, dx) + math.pi / 2
        sign = random.choice([1, -1])
        
        ctrl_x = mid_x + math.cos(angle) * offset_mag * sign + random.uniform(-5, 5)
        ctrl_y = mid_y + math.sin(angle) * offset_mag * sign + random.uniform(-5, 5)

        points = []
        prev_x, prev_y = 0, 0
        for i in range(1, steps + 1):
            t_linear = i / steps
            t = self._get_easing(t_linear, start_curve_type if i < steps/2 else end_curve_type)
            
            x = (1 - t)**2 * 0 + 2 * (1 - t) * t * ctrl_x + t**2 * dx
            y = (1 - t)**2 * 0 + 2 * (1 - t) * t * ctrl_y + t**2 * dy
            
            step_x = x - prev_x
            step_y = y - prev_y
            
            # 微震颤：保留手感，但幅度减小，不拖慢速度
            speed = math.hypot(step_x, step_y)
            tremor = 0.0  # [spring_fix] 关闭微震颤
            
            points.append((step_x + tremor, step_y + tremor))
            prev_x, prev_y = x, y
        return points

    def generate_trajectory(self, dx, dy):
        distance = math.hypot(dx, dy)
        if distance < 10:
            return [(dx, dy)]

        # 【核心提速点】：步子变大！以前距离除以4，现在除以 15（跨度翻了近4倍）
        base_steps = int(distance / 1.5)
        
        if distance > 60 and random.random() > 0.2:
            # 保留过冲（甩过头再拉回来）
            overshoot_ratio = 1.0  # [spring_fix] 关闭人为过冲
            target_overshoot_x = dx * overshoot_ratio
            target_overshoot_y = dy * overshoot_ratio
            
            steps1 = max(3, int(base_steps * random.uniform(0.8, 1.2)))
            curve_types = [2, 2, 1] # 起步优先使用极速曲线
            traj_overshoot = self._single_bezier(
                target_overshoot_x, target_overshoot_y, 
                steps1, random.choice(curve_types), random.choice(curve_types)
            )
            
            pullback_x = dx - target_overshoot_x
            pullback_y = dy - target_overshoot_y
            steps2 = max(2, int(base_steps * 0.2))
            traj_pullback = self._single_bezier(
                pullback_x, pullback_y, 
                steps2, 1, 1
            )
            return traj_overshoot + traj_pullback
        else:
            steps = max(2, base_steps)
            return self._single_bezier(
                dx, dy, steps, 2, 1 # 快速起步，平滑收尾
            )
