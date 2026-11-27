import cv2


def scan_cameras():
    print("正在扫描 Mac 视频输入设备 (请确保 HDMI 采集卡已插入)...")
    for index in range(5):
        # 强制使用 AVFoundation 后端，这在 Mac 上最稳定
        cap = cv2.VideoCapture(index, cv2.CAP_AVFOUNDATION)
        if cap.isOpened():
            width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
            height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
            print(f"[{index}] 分辨率: {width}x{height}")
            cap.release()
        else:
            print(f"[{index}] 未找到设备")

if __name__ == "__main__":
    scan_cameras()
