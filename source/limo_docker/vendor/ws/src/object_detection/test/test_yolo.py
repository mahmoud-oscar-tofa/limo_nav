import numpy as np

from object_detection.yolo import decode, letterbox


def test_letterbox_keeps_aspect():
    img = np.zeros((480, 640, 3), np.uint8)
    out, r, left, top = letterbox(img, 640)
    assert out.shape == (640, 640, 3)
    assert r == 1.0 and left == 0 and top == 80


def test_decode_end_to_end_maps_back_to_image_pixels():
    # YOLO26: x1 y1 x2 y2 score class, in letterboxed pixels; 56 = chair
    out = np.array([[[100, 180, 200, 380, 0.9, 56], [0, 0, 10, 10, 0.2, 0]]], np.float32)
    boxes = decode(out, 0.5, r=1.0, left=0, top=80, width=640, height=480)
    assert len(boxes) == 1
    b = boxes[0]
    assert b.cls == 'chair' and abs(b.score - 0.9) < 1e-6
    assert (b.x1, b.y1, b.x2, b.y2) == (100, 100, 200, 300)


def test_decode_classic_output_with_nms():
    # (1, 4 + 80, N): two overlapping cups and one bottle, cx cy w h
    n = 3
    out = np.zeros((1, 84, n), np.float32)
    out[0, :4, 0] = [100, 100, 40, 40]
    out[0, :4, 1] = [102, 101, 40, 40]
    out[0, :4, 2] = [300, 300, 20, 60]
    out[0, 4 + 41, 0], out[0, 4 + 41, 1] = 0.8, 0.7    # cup
    out[0, 4 + 39, 2] = 0.6                            # bottle
    boxes = decode(out, 0.5, r=1.0, left=0, top=0, width=640, height=640)
    assert sorted(b.cls for b in boxes) == ['bottle', 'cup']
