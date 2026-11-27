import math


def compute_aim_point(det, head_ratio):
    """根据检测框算瞄准点。有 head 类锁头中心，否则锁身体顶部。"""
    x1, y1, x2, y2 = det["box"]
    if det["cls_name"] == "head":
        return (x1 + x2) / 2.0, (y1 + y2) / 2.0
    return (x1 + x2) / 2.0, y1 + (y2 - y1) * head_ratio


def select_target(candidates, lock, cx, cy, fov, lock_radius):
    """从候选目标里选一个。candidates 元素: (aim_x, aim_y, is_head)"""
    if not candidates:
        return None

    # 锁定态：优先找离锁点最近的目标（坚持跟住同一个人）
    if lock is not None:
        lx, ly = lock
        best, best_d = None, lock_radius
        for c in candidates:
            d = math.hypot(c[0] - lx, c[1] - ly)
            if d < best_d:
                best_d = d
                best = c
        if best is not None:
            return best

    # 未锁定/锁点丢失：FOV 内按「距离 - 头部奖励」打分
    in_fov = [c for c in candidates if math.hypot(c[0] - cx, c[1] - cy) <= fov]
    if not in_fov:
        return None
    return min(in_fov, key=lambda c: math.hypot(c[0] - cx, c[1] - cy) - (30.0 if c[2] else 0.0))
