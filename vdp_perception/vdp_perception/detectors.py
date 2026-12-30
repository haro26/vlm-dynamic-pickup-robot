"""
YOLO 추론. ROS와 무관하다.

backend: 'pytorch' | 'onnx' | 'openvino' (모두 CPU). openvino도 같은 ONNX 파일을 읽는다.
가중치와 변환 파일은 레포 밖 캐시(~/venvs/vdp_perception/models, VDP_MODEL_DIR로 변경)에 둔다.
없으면 처음 한 번 자동으로 내려받고 변환한다.
"""
from dataclasses import dataclass
import os

import cv2
import numpy as np

COCO_IDS = {0: 'person', 41: 'cup'}


@dataclass
class Detection:
    """화면 박스 하나. box = (x1, y1, x2, y2) 픽셀."""

    cls: str
    score: float
    box: tuple


def model_dir():
    root = os.environ.get('VDP_VENV', os.path.expanduser('~/venvs/vdp_perception'))
    d = os.environ.get('VDP_MODEL_DIR', os.path.join(root, 'models'))
    os.makedirs(d, exist_ok=True)
    return d


def letterbox_shape(w, h, imgsz, stride=32):
    """긴 변을 imgsz로 줄였을 때의 입력 크기 (h, w). 짧은 변은 stride 배수로 올린다."""
    r = imgsz / max(w, h)
    return tuple(int(np.ceil(round(v * r) / stride) * stride) for v in (h, w))


def nms(boxes, scores, thr):
    order = np.argsort(-scores)
    keep = []
    area = (boxes[:, 2] - boxes[:, 0]) * (boxes[:, 3] - boxes[:, 1])
    while len(order):
        i, rest = order[0], order[1:]
        keep.append(i)
        lt = np.maximum(boxes[i, :2], boxes[rest, :2])
        rb = np.minimum(boxes[i, 2:], boxes[rest, 2:])
        inter = np.prod(np.clip(rb - lt, 0, None), axis=1)
        order = rest[inter / (area[i] + area[rest] - inter + 1e-9) < thr]
    return keep


class YoloDetector:
    """BGR 이미지를 받아 컵과 사람 박스를 돌려준다."""

    def __init__(self, model, backend, imgsz, conf, iou=0.5, size=(1280, 720), threads=4,
                 class_conf=None):
        self.conf = dict.fromkeys(COCO_IDS.values(), conf)
        self.conf.update(class_conf or {})
        self.iou = iou
        self.shape = letterbox_shape(size[0], size[1], imgsz)
        pt = os.path.join(model_dir(), model + '.pt')
        base = os.path.join(model_dir(), f'{model}_{self.shape[0]}x{self.shape[1]}')
        if backend == 'openvino':
            import openvino as ov
            net = ov.Core().compile_model(self._onnx(pt, base), 'CPU', {
                'PERFORMANCE_HINT': 'LATENCY', 'INFERENCE_NUM_THREADS': threads})
            req = net.create_infer_request()
            self._run = lambda x: req.infer({0: x})[net.output(0)]
        elif backend == 'onnx':
            import onnxruntime as ort
            so = ort.SessionOptions()
            so.intra_op_num_threads = threads
            so.add_session_config_entry('session.intra_op.allow_spinning', '0')   # CPU 양보
            s = ort.InferenceSession(self._onnx(pt, base), so, providers=['CPUExecutionProvider'])
            name = s.get_inputs()[0].name
            self._run = lambda x: s.run(None, {name: x})[0]
        elif backend == 'pytorch':
            import torch
            from ultralytics import YOLO
            torch.set_num_threads(threads)
            net = YOLO(pt).model.fuse().eval()

            def run(x):
                with torch.inference_mode():
                    return net(torch.from_numpy(x))[0].numpy()
            self._run = run
        else:
            raise ValueError(f'모르는 backend: {backend}')

    def _onnx(self, pt, base):
        """ONNX 파일 경로. 없으면 임시 폴더에서 변환한 뒤 옮긴다(끊겨도 깨진 파일이 안 남는다)."""
        dst = base + '.onnx'
        if os.path.exists(dst):
            return dst
        import shutil
        import tempfile
        from ultralytics import YOLO
        if not os.path.exists(pt):
            YOLO(pt)
        with tempfile.TemporaryDirectory(dir=model_dir()) as tmp:
            src = shutil.copy(pt, os.path.join(tmp, 'model.pt'))
            out = YOLO(src).export(format='onnx', imgsz=list(self.shape), simplify=False)
            os.replace(out, dst)
        return dst

    def __call__(self, bgr):
        h, w = bgr.shape[:2]
        H, W = self.shape
        r = min(H / h, W / w)
        nw, nh = round(w * r), round(h * r)
        px, py = (W - nw) // 2, (H - nh) // 2
        img = np.full((H, W, 3), 114, np.uint8)
        img[py:py + nh, px:px + nw] = bgr if (nw, nh) == (w, h) else cv2.resize(bgr, (nw, nh))
        x = img[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0
        p = self._run(np.ascontiguousarray(x))[0]
        if p.shape[-1] == 6:       # yolo26 계열: NMS가 끝난 (x1, y1, x2, y2, 점수, 클래스)
            q = np.zeros((84, len(p)), np.float32)
            q[0], q[1] = (p[:, 0] + p[:, 2]) / 2, (p[:, 1] + p[:, 3]) / 2
            q[2], q[3] = p[:, 2] - p[:, 0], p[:, 3] - p[:, 1]
            q[4 + p[:, 5].astype(int), np.arange(len(p))] = p[:, 4]
            p = q
        out = []                   # 여기서 p는 (4 + 80클래스, N)
        for cid, name in COCO_IDS.items():
            s = p[4 + cid]
            k = s >= self.conf[name]
            if not k.any():
                continue
            cx, cy, bw, bh = p[:4, k]
            b = np.stack([cx - bw / 2 - px, cy - bh / 2 - py,
                          cx + bw / 2 - px, cy + bh / 2 - py], 1) / r
            b[:, [0, 2]] = b[:, [0, 2]].clip(0, w)
            b[:, [1, 3]] = b[:, [1, 3]].clip(0, h)
            sc = s[k]
            out += [Detection(name, float(sc[i]), tuple(float(v) for v in b[i]))
                    for i in nms(b, sc, self.iou)]
        return out


def create_detector(model='yolo26n', backend='onnx', imgsz=1280, conf=0.3, **kw):
    return YoloDetector(model, backend, imgsz, conf, **kw)
