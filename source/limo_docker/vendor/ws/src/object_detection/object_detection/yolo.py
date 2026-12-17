"""YOLO26 inference without ROS, so it can be tested on its own.

Two backends, picked by the model file:
- .onnx: ONNX Runtime on the CPU (the robot image: no PyTorch needed). Export once with
  `yolo export model=yolo26n.pt format=onnx imgsz=640`.
- anything else (.pt, .engine): Ultralytics `YOLO(model_path)`, e.g. M5's TensorRT engine.

Both return the same list of boxes in the pixels of the original image. A segmentation model
(yolo26n-seg.onnx) also gives the outline of each object: `labels()` paints them into a small label image,
which object_localization uses to read the depth of the object itself instead of the whole box.
"""
from dataclasses import dataclass, field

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
    coef: object = field(default=None, repr=False, compare=False)   # the 32 mask numbers of a seg model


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
    model adds 32 mask numbers to each row, kept in Box.coef for paint_masks().
    Other exports give (1, 4 + classes [+ 32], N) with cx cy w h, one score per class and, for a
    segmentation model, the 32 mask numbers last; those get NMS. The mask numbers are no scores: only
    the first len(names) rows after the box are classes.
    """
    out = np.asarray(output)[0]
    coefs = None
    if out.ndim == 2 and out.shape[1] in (6, 38):
        rows = out[out[:, 4] >= conf]
        xyxy, scores, ids = rows[:, :4], rows[:, 4], rows[:, 5].astype(int)
        coefs = rows[:, 6:] if out.shape[1] == 38 else None
    else:
        out = out.T                                    # (N, 4 + classes [+ 32])
        nc = len(names) if out.shape[1] in (4 + len(names), 4 + len(names) + 32) else out.shape[1] - 4
        cls_scores = out[:, 4:4 + nc]
        ids = cls_scores.argmax(1)
        scores = cls_scores[np.arange(len(ids)), ids]
        keep = scores >= conf
        c, ids, scores = out[keep, :4], ids[keep], scores[keep]
        extra = out[keep, 4 + nc:] if out.shape[1] == 4 + nc + 32 else None
        xyxy = np.stack([c[:, 0] - c[:, 2] / 2, c[:, 1] - c[:, 3] / 2,
                         c[:, 0] + c[:, 2] / 2, c[:, 1] + c[:, 3] / 2], 1)
        keep = _nms(xyxy, scores, ids, iou)
        xyxy, scores, ids = xyxy[keep], scores[keep], ids[keep]
        coefs = None if extra is None else extra[keep]
    boxes = []
    for j, ((x1, y1, x2, y2), s, i) in enumerate(zip(xyxy, scores, ids)):
        x1, x2 = [min(max((v - left) / r, 0.0), width) for v in (x1, x2)]
        y1, y2 = [min(max((v - top) / r, 0.0), height) for v in (y1, y2)]
        if x2 - x1 >= 1 and y2 - y1 >= 1:
            boxes.append(Box(names[i] if 0 <= i < len(names) else str(i), float(s), x1, y1, x2, y2,
                             None if coefs is None else coefs[j]))
    return boxes


def paint_masks(boxes, protos, size, r, left, top, width, height, out_w, out_h):
    """The outlines of a seg model -> a label image (out_h, out_w) uint8 over the whole picture:
    0 nothing, i + 1 where boxes[i] is. Higher scores are painted last, so they win where two overlap.

    protos (32, ph, pw) is the model's second output for the letterboxed picture of `size`; each box's
    mask is sigmoid(coef . protos) > 0.5, i.e. coef . protos > 0, cut to its box. Boxes are in the
    pixels of the picture (width, height) that was letterboxed with r, left, top."""
    import cv2
    c, ph, pw = protos.shape
    k = pw / size
    nh, nw = round(height * r), round(width * r)
    y0, x0 = int(round(top * k)), int(round(left * k))
    y1, x1 = max(y0 + 1, int(round((top + nh) * k))), max(x0 + 1, int(round((left + nw) * k)))
    flat = protos.reshape(c, -1)
    out = np.zeros((out_h, out_w), np.uint8)
    sx, sy = out_w / width, out_h / height
    for i in sorted(range(min(len(boxes), 254)), key=lambda i: boxes[i].score):
        b = boxes[i]
        if b.coef is None:
            continue
        m = (np.asarray(b.coef, np.float32) @ flat).reshape(ph, pw)[y0:y1, x0:x1]   # the picture, no bars
        m = cv2.resize(m, (out_w, out_h), interpolation=cv2.INTER_LINEAR) > 0
        bx1, by1 = int(b.x1 * sx), int(b.y1 * sy)
        bx2, by2 = int(np.ceil(b.x2 * sx)), int(np.ceil(b.y2 * sy))
        inside = np.zeros_like(m)
        inside[by1:by2, bx1:bx2] = True
        out[m & inside] = i + 1
    return out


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
        self.protos, self.frame = None, None

    def __call__(self, bgr, conf):
        h, w = bgr.shape[:2]
        img, r, left, top = letterbox(bgr, self.imgsz)
        x = img[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0   # BGR -> RGB, NCHW, 0-1
        outs = self.session.run(None, {self.input: np.ascontiguousarray(x)})
        protos = np.asarray(outs[1]) if len(outs) > 1 else None
        self.protos = protos[0] if protos is not None and protos.ndim == 4 else None
        self.frame = (r, left, top, w, h)
        return decode(outs[0], conf, r, left, top, w, h, self.names)

    def labels(self, boxes, out_w, out_h):
        """The label image of the boxes of the last call (see paint_masks), None without a seg model."""
        if self.protos is None or not any(b.coef is not None for b in boxes):
            return None
        return paint_masks(boxes, self.protos, self.imgsz, *self.frame, out_w, out_h)


class UltralyticsYolo:
    def __init__(self, path, imgsz=640, threads=2):
        from ultralytics import YOLO
        self.model = YOLO(path)
        self.imgsz = imgsz
        self.names = tuple(self.model.names.values())

    def labels(self, boxes, out_w, out_h):
        return None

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
