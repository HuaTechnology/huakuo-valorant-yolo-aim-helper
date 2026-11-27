import os
os.environ["ORT_DISABLE_TELEMETRY"] = "1"
import cv2
import numpy as np
import onnxruntime as ort


# 可射击的目标类别名（其余如 teammate/ai/crosshair/各种闪 一律忽略）
TARGETABLE_NAMES = {"body", "head", "st", "person", "enemy", "target"}
# 单独的「头」类名，有它就直接锁头
HEAD_NAMES = {"head"}


class VisionDetector:
    """通用 ONNX 目标检测器，自动识别输出格式。

    支持两种常见输出：
    1. 端到端 (1, N, 6)   —— 7-wa-v26s 系列：[x1, y1, x2, y2, conf, cls]
       已内置 NMS，直接取框。
    2. YOLOv5 (1, 25200, 7) —— 黄瓦 / 红瓦 88元 系列：[x, y, w, h, objectness, c0, c1]
       需要 letterbox + objectness*class 过滤 + 分类别 NMS。

    换模型只需把 .onnx 放进 models/ 并改 main.py 里的 MODEL_PATH，这里会自动适配。
    """

    def __init__(self, model_path: str, conf_thres: float = 0.40, iou_thres: float = 0.45):
        providers = ["CoreMLExecutionProvider", "CPUExecutionProvider"]
        self.sess = ort.InferenceSession(model_path, providers=providers)
        self.input_name = self.sess.get_inputs()[0].name
        self.input_w = int(self.sess.get_inputs()[0].shape[3])
        self.input_h = int(self.sess.get_inputs()[0].shape[2])

        out = self.sess.get_outputs()[0]
        self.out_shape = out.shape
        self.conf_thres = conf_thres
        self.iou_thres = iou_thres

        # 读取类别名（模型元数据里的 names）
        meta = self.sess.get_modelmeta().custom_metadata_map
        self.names = {}
        if "names" in meta:
            try:
                self.names = {int(k): v for k, v in eval(meta["names"]).items()}
            except Exception:
                self.names = {}

        # 自动识别输出格式
        self.format = self._detect_format(self.out_shape)
        print(f"✅ 已加载模型: {os.path.basename(model_path)} "
              f"({self.input_w}x{self.input_h}, 格式={self.format}, 类别={self.names})")

    @staticmethod
    def _detect_format(shape) -> str:
        """根据输出张量形状判断解码方式。"""
        if shape is None:
            return "e2e"
        dims = [d for d in shape if isinstance(d, int) and d > 1] or [int(d) for d in shape if d and d > 1]
        if len(dims) >= 2:
            last = dims[-1]
            if last == 6:
                return "e2e"       # [1, N, 6] 端到端
            if last == 7:
                return "yolov5"    # [1, 25200, 7] 原始输出
            if last == 5:
                return "yolov5"    # [1, N, 5] 单类原始输出
        return "e2e"

    # ------------------------------------------------------------------
    # 预处理
    # ------------------------------------------------------------------
    def _letterbox(self, frame):
        """保持宽高比缩放到输入尺寸，四周填灰。YOLOv5 系模型用。"""
        h, w = frame.shape[:2]
        r = min(self.input_w / w, self.input_h / h)
        nw, nh = round(w * r), round(h * r)
        left = (self.input_w - nw) // 2
        top = (self.input_h - nh) // 2
        resized = cv2.resize(frame, (nw, nh))
        canvas = np.full((self.input_h, self.input_w, 3), 114, dtype=np.uint8)
        canvas[top:top + nh, left:left + nw] = resized
        return canvas, r, (left, top)

    def _to_tensor(self, img_bgr):
        """BGR -> RGB NCHW float32 /255。"""
        img = img_bgr[:, :, ::-1].transpose(2, 0, 1)
        img = np.ascontiguousarray(img[None], dtype=np.float32) / 255.0
        return img

    # ------------------------------------------------------------------
    # 解码
    # ------------------------------------------------------------------
    def _decode_yolov5(self, raw, frame_shape, ratio, pad):
        """YOLOv5 原始输出 -> 过滤 + 分类别 NMS + 坐标还原。"""
        pred = raw[0]                      # (25200, 5/6/7)
        obj = pred[:, 4:5]                 # objectness
        cls_scores = pred[:, 5:]           # 各类别概率
        scores = obj * cls_scores
        cls_ids = scores.argmax(axis=1)
        confs = scores[np.arange(len(scores)), cls_ids]
        keep = confs >= self.conf_thres
        p, confs, cls_ids = pred[keep], confs[keep], cls_ids[keep]
        if len(p) == 0:
            return []

        # 中心点+宽高 -> 左上/右下
        boxes = np.column_stack((
            p[:, 0] - p[:, 2] / 2, p[:, 1] - p[:, 3] / 2,
            p[:, 0] + p[:, 2] / 2, p[:, 1] + p[:, 3] / 2,
        ))

        # 分类别 NMS
        selected = []
        for cls in np.unique(cls_ids):
            ix = np.flatnonzero(cls_ids == cls)
            keep_i = cv2.dnn.NMSBoxes(
                boxes[ix].tolist(), confs[ix].tolist(), self.conf_thres, self.iou_thres
            )
            if len(keep_i):
                selected.extend(int(ix[k]) for k in np.asarray(keep_i).reshape(-1))

        h, w = frame_shape[:2]
        results = []
        for k in selected:
            x1, y1, x2, y2 = boxes[k]
            # letterbox 坐标还原回原图
            coords = np.clip(
                [(x1 - pad[0]) / ratio, (y1 - pad[1]) / ratio,
                 (x2 - pad[0]) / ratio, (y2 - pad[1]) / ratio],
                0, [w - 1, h - 1, w - 1, h - 1],
            ).astype(int).tolist()
            results.append(self._mk_det(int(cls_ids[k]), coords, float(confs[k])))
        return results

    def _decode_e2e(self, raw, frame_shape):
        """端到端 (N, 6) 输出 -> 直接取框。"""
        h, w = frame_shape[:2]
        scale_x = w / self.input_w
        scale_y = h / self.input_h
        results = []
        for p in raw[0]:
            conf = float(p[4])
            cls_id = int(p[5])
            if conf < self.conf_thres:
                continue
            x1, y1, x2, y2 = p[0], p[1], p[2], p[3]
            bx1 = max(0, int(x1 * scale_x))
            by1 = max(0, int(y1 * scale_y))
            bx2 = min(w, int(x2 * scale_x))
            by2 = min(h, int(y2 * scale_y))
            if bx2 - bx1 < 5 or by2 - by1 < 10:
                continue
            results.append(self._mk_det(cls_id, [bx1, by1, bx2, by2], conf))
        return results

    def _mk_det(self, cls_id, box, conf):
        return {
            "cls_id": cls_id,
            "cls_name": self.names.get(cls_id, str(cls_id)),
            "box": box,          # [x1, y1, x2, y2]
            "conf": conf,
        }

    # ------------------------------------------------------------------
    # 对外接口
    # ------------------------------------------------------------------
    def detect(self, frame, conf_thres=None):
        """返回目标列表，每项含 cls_id / cls_name / box / conf。"""
        if conf_thres is not None:
            self.conf_thres = conf_thres
        h, w = frame.shape[:2]

        if self.format == "yolov5":
            canvas, ratio, pad = self._letterbox(frame)
            tensor = self._to_tensor(canvas)
            raw = self.sess.run(None, {self.input_name: tensor})[0]
            return self._decode_yolov5(raw, (h, w), ratio, pad)
        else:
            img = cv2.resize(frame, (self.input_w, self.input_h))
            tensor = self._to_tensor(img)
            raw = self.sess.run(None, {self.input_name: tensor})[0]
            return self._decode_e2e(raw, (h, w))

    def is_targetable(self, det) -> bool:
        """是否是可射击目标（排除队友/道具/闪等）。"""
        name = det["cls_name"]
        return name in TARGETABLE_NAMES

    def is_head(self, det) -> bool:
        return det["cls_name"] in HEAD_NAMES
