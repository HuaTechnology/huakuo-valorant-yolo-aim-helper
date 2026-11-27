import os

import cv2
import numpy as np

from dma.humanize import BezierHumanizer


def draw_path():
    os.makedirs("out", exist_ok=True)
    humanizer = BezierHumanizer()

    # 设置一个较远的距离 (dx=300, dy=-200)，方便看弧度和过冲
    target_dx, target_dy = 300, -200

    # 创建一个 1200x1200 的大画布
    canvas_size = 1200
    canvas = np.zeros((canvas_size, canvas_size, 3), dtype=np.uint8)

    # 起点设在左下角，终点在右上角
    start_x, start_y = 300, 900
    end_x, end_y = start_x + target_dx, start_y + target_dy

    # 6 种颜色：红、橙、黄、绿、青、蓝
    colors = [
        (0, 0, 255), (0, 128, 255), (0, 255, 255),
        (0, 255, 0), (255, 255, 0), (255, 0, 0)
    ]

    # 画 6 条不同的轨迹
    for i in range(6):
        traj = humanizer.generate_trajectory(target_dx, target_dy)

        current_x, current_y = start_x, start_y
        points = [(int(current_x), int(current_y))]

        for dx, dy in traj:
            current_x += dx
            current_y += dy
            points.append((int(current_x), int(current_y)))

        # 将点连成线
        pts = np.array(points, np.int32).reshape((-1, 1, 2))
        cv2.polylines(canvas, [pts], isClosed=False, color=colors[i], thickness=2)

        # 在终点画个小圆点
        cv2.circle(canvas, points[-1], 4, colors[i], -1)

    # 标记起点（白点）和理想终点（白色十字星）
    cv2.circle(canvas, (start_x, start_y), 8, (255, 255, 255), -1)
    cv2.drawMarker(canvas, (end_x, end_y), (255, 255, 255), cv2.MARKER_CROSS, 20, 2)

    cv2.putText(canvas, "Start", (start_x - 30, start_y + 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
    cv2.putText(canvas, "Target", (end_x - 30, end_y - 20), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)

    out_path = "out/bezier_6_paths.png"
    cv2.imwrite(out_path, canvas)
    print(f"6 条轨迹图已保存到: {out_path}")

    # 用 Mac 默认看图软件打开
    os.system(f"open {out_path}")

if __name__ == "__main__":
    draw_path()
