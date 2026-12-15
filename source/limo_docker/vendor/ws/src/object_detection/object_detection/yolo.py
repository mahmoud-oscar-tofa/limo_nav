"""YOLO26 inference without ROS, so it can be tested on its own.

Two backends, picked by the model file:
- .onnx: ONNX Runtime on the CPU (the robot image: no PyTorch needed). Export once with
  `yolo export model=yolo26n.pt format=onnx imgsz=640`.
- anything else (.pt, .engine): Ultralytics `YOLO(model_path)`, e.g. M5's TensorRT engine.

Both return the same list of boxes in the pixels of the original image.
"""
from dataclasses import dataclass

import numpy as np

COCO = (
    'person', 'bicycle', 'car', 'motorcycle', 'airplane', 'bus', 'train', 'truck', 'boat', 'traffic light',
    'fire hydrant', 'stop sign', 'parking meter', 'bench', 'bird', 'cat', 'dog', 'horse', 'sheep', 'cow',
    'elephant', 'bear', 'zebra', 'giraffe', 'backpack', 'umbrella', 'handbag', 'tie', 'suitcase', 'frisbee',
    'skis', 'snowboard', 'sports ball', 'kite', 'baseball bat', 'baseball glove', 'skateboard', 'surfboard',
    'tennis racket', 'bottle', 'wine glass', 'cup', 'fork', 'knife', 'spoon', 'bowl', 'banana', 'apple',
    'sandwich', 'orange', 'broccoli', 'carrot', 'hot dog', 'pizza', 'donut', 'cake', 'chair', 'couch',
    'potted plant', 'bed', 'dining table', 'toilet', 'tv', 'laptop', 'mouse', 'remote', 'keyboard',
    'cell phone', 'microwave', 'oven', 'toaster', 'sink', 'refrigerator', 'book', 'clock', 'vase',
    'scissors', 'teddy bear', 'hair drier', 'toothbrush')


@dataclass
class Box:
    cls: str
    score: float
    x1: float
    y1: float
    x2: float
    y2: float


def letterbox(image, size):
    """image (h, w, 3) -> (size, size, 3) with the aspect ratio kept and grey bars, plus the scale and
    the padding, to map boxes back."""
    import cv2
    h, w = image.shape[:2]
    r = min(size / h, size / w)
    nh, nw = round(h * r), round(w * r)
    top, left = (size - nh) // 2, (size - nw) // 2
    out = np.full((size, size, 3), 114, dtype=np.uint8)
    out[top:top + nh, left:left + nw] = cv2.resize(image, (nw, nh), interpolation=cv2.INTER_LINEAR)
    return out, r, left, top


def decode(output, conf, r, left, top, width, height, names=COCO, iou=0.5):
    """The network output -> boxes in original pixels.

    YOLO26 is end-to-end (no NMS needed): (1, N, 6) rows of x1 y1 x2 y2 score class; a segmentation
    model adds 32 mask numbers to each row, which are not used here.
    Older YOLO exports give (1, 4 + classes, N) with cx cy w h and one score per class; those get NMS.
    """
    out = np.asarray(output)[0]
    if out.ndim == 2 and out.shape[1] in (6, 38):
        rows = out[out[:, 4] >= conf]
        xyxy, scores, ids = rows[:, :4], rows[:, 4], rows[:, 5].astype(int)
    else:
        out = out.T                                    # (N, 4 + classes)
        cls_scores = out[:, 4:]
        ids = cls_scores.argmax(1)
        scores = cls_scores[np.arange(len(ids)), ids]
        keep = scores >= conf
        c, ids, scores = out[keep, :4], ids[keep], scores[keep]
        xyxy = np.stack([c[:, 0] - c[:, 2] / 2, c[:, 1] - c[:, 3] / 2,
                         c[:, 0] + c[:, 2] / 2, c[:, 1] + c[:, 3] / 2], 1)
        keep = _nms(xyxy, scores, ids, iou)
        xyxy, scores, ids = xyxy[keep], scores[keep], ids[keep]
    boxes = []
    for (x1, y1, x2, y2), s, i in zip(xyxy, scores, ids):
        x1, x2 = [min(max((v - left) / r, 0.0), width) for v in (x1, x2)]
        y1, y2 = [min(max((v - top) / r, 0.0), height) for v in (y1, y2)]
        if x2 - x1 >= 1 and y2 - y1 >= 1:
            boxes.append(Box(names[i] if 0 <= i < len(names) else str(i), float(s), x1, y1, x2, y2))
    return boxes


def _nms(xyxy, scores, ids, iou):
    keep = []
    for c in np.unique(ids):
        idx = np.where(ids == c)[0]
        idx = idx[np.argsort(-scores[idx])]
        while len(idx):
            i, rest = idx[0], idx[1:]
            keep.append(i)
            xx1 = np.maximum(xyxy[i, 0], xyxy[rest, 0])
            yy1 = np.maximum(xyxy[i, 1], xyxy[rest, 1])
            xx2 = np.minimum(xyxy[i, 2], xyxy[rest, 2])
            yy2 = np.minimum(xyxy[i, 3], xyxy[rest, 3])
            inter = np.clip(xx2 - xx1, 0, None) * np.clip(yy2 - yy1, 0, None)
            area = lambda k: (xyxy[k, 2] - xyxy[k, 0]) * (xyxy[k, 3] - xyxy[k, 1])  # noqa: E731
            idx = rest[inter / (area(i) + area(rest) - inter + 1e-9) < iou]
    return np.array(keep, dtype=int)


class OnnxYolo:
    def __init__(self, path, imgsz=640, threads=2):
        import onnxruntime as ort
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = threads        # leave the other cores to SLAM and Nav2
        self.session = ort.InferenceSession(path, opts, providers=['CPUExecutionProvider'])
        inp = self.session.get_inputs()[0]
        self.input = inp.name
        fixed = inp.shape[2] if isinstance(inp.shape[2], int) else None
        self.imgsz = fixed or imgsz               # an export with a fixed size only takes that size
        self.names = _names(self.session) or COCO

    def __call__(self, bgr, conf):
        h, w = bgr.shape[:2]
        img, r, left, top = letterbox(bgr, self.imgsz)
        x = img[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0   # BGR -> RGB, NCHW, 0-1
        out = self.session.run(None, {self.input: np.ascontiguousarray(x)})[0]
        return decode(out, conf, r, left, top, w, h, self.names)


class UltralyticsYolo:
    def __init__(self, path, imgsz=640, threads=2):
        from ultralytics import YOLO
        self.model = YOLO(path)
        self.imgsz = imgsz
        self.names = tuple(self.model.names.values())

    def __call__(self, bgr, conf):
        res = self.model.predict(bgr, conf=conf, imgsz=self.imgsz, verbose=False)[0]
        names = res.names
        return [Box(names[int(c)], float(s), *map(float, xyxy))
                for xyxy, s, c in zip(res.boxes.xyxy.tolist(), res.boxes.conf.tolist(), res.boxes.cls.tolist())]


def load(path, imgsz=640, threads=2):
    return (OnnxYolo if str(path).endswith('.onnx') else UltralyticsYolo)(path, imgsz, threads)


def _names(session):
    """Class names from the metadata Ultralytics writes into its ONNX exports ("{0: 'person', ...}")."""
    import ast
    raw = session.get_modelmeta().custom_metadata_map.get('names')
    if not raw:
        return None
    try:
        d = ast.literal_eval(raw)
        return tuple(d[i] for i in range(len(d)))
    except (ValueError, SyntaxError, KeyError):
        return None
