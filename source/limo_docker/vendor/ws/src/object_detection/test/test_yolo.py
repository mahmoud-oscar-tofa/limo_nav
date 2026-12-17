import numpy as np

from object_detection.yolo import Box, decode, letterbox, paint_masks


def test_seg_rows_keep_their_mask_numbers():
    row = [100, 180, 200, 380, 0.9, 56] + [0.5] * 32
    boxes = decode(np.array([[row]], np.float32), 0.5, r=1.0, left=0, top=80, width=640, height=480)
    assert len(boxes[0].coef) == 32


def test_classic_seg_output_mask_numbers_are_no_classes():
    # (1, 4 + 80 + 32, N): one chair, and big mask numbers that must not become class 106
    out = np.zeros((1, 116, 2), np.float32)
    out[0, :4, 0] = [150, 280, 100, 200]               # cx cy w h
    out[0, 4 + 56, 0] = 0.9                            # chair
    out[0, 84:, :] = 5.0                               # mask numbers
    boxes = decode(out, 0.5, r=1.0, left=0, top=80, width=640, height=480)
    assert [b.cls for b in boxes] == ['chair'] and len(boxes[0].coef) == 32


def test_masks_are_painted_per_detection_the_surest_on_top():
    protos = np.where(np.arange(16) < 8, 1.0, -1.0)[None, None, :].repeat(16, 1).astype(np.float32)
    # a 64 x 48 picture letterboxed into 64 (8 px bars above and below), protos at a quarter: 16 x 16
    big = Box('table', 0.5, 0, 0, 64, 48, np.array([1.0]))      # its outline: the left half
    small = Box('cup', 0.9, 0, 0, 16, 48, np.array([1.0]))      # inside it, sure: wins its pixels
    out = paint_masks([big, small], protos, 64, 1.0, 0, 8, 64, 48, 16, 12)
    assert out.shape == (12, 16)
    assert out[6, 2] == 2 and out[6, 6] == 1 and out[6, 12] == 0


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


def test_the_target_class_is_kept_from_a_lower_score():
    from object_detection.node import keep
    from object_detection.yolo import Box
    boxes = [Box('chair', 0.3, 0, 0, 1, 1), Box('chair', 0.6, 0, 0, 1, 1), Box('suitcase', 0.3, 0, 0, 1, 1),
             Box('bottle', 0.3, 0, 0, 1, 1), Box('dog', 0.9, 0, 0, 1, 1)]
    classes = {'chair', 'suitcase', 'bottle'}
    assert [(b.cls, b.score) for b in keep(boxes, classes, 0.5)] == [('chair', 0.6)]
    got = keep(boxes, classes, 0.5, target='suitcase', target_conf=0.25)
    assert [(b.cls, b.score) for b in got] == [('chair', 0.6), ('suitcase', 0.3)]
    assert [b.cls for b in keep(boxes, classes, 0.5, target='dog', target_conf=0.25)] == ['chair', 'dog']


def test_focus_classes_are_kept_from_their_lower_score():
    from object_detection.node import keep
    boxes = [Box('bottle', 0.3, 0, 0, 10, 10), Box('cup', 0.3, 0, 0, 10, 10), Box('mouse', 0.1, 0, 0, 10, 10)]
    got = keep(boxes, set(), 0.45, focus={'bottle', 'mouse'}, focus_conf=0.25)
    assert [b.cls for b in got] == ['bottle']
