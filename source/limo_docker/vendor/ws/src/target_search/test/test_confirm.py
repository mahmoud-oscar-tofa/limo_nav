from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from target_search.confirm import TargetConfirmer, frame_has


def frame(cls, score):
    msg = Detection2DArray()
    d = Detection2D()
    h = ObjectHypothesisWithPose()
    h.hypothesis.class_id, h.hypothesis.score = cls, score
    d.results.append(h)
    msg.detections.append(d)
    return msg


def test_frame_has():
    assert frame_has(frame('bottle', 0.6), 'bottle', 0.5)
    assert not frame_has(frame('bottle', 0.4), 'bottle', 0.5)
    assert not frame_has(frame('cup', 0.9), 'bottle', 0.5)


def test_five_of_ten():
    c = TargetConfirmer()
    for seen in [True, False, True, False, True, False, True]:
        assert not c.add(seen)
    assert c.add(True)          # 5 of the last 8


def test_old_frames_drop_out():
    c = TargetConfirmer()
    for _ in range(4):
        c.add(True)
    for _ in range(10):
        c.add(False)
    assert not c.add(True)      # the 4 early hits are out of the window


def test_colour_must_fit():
    msg = frame('backpack', 0.8)
    h = ObjectHypothesisWithPose()
    h.hypothesis.class_id = 'color:red'
    msg.detections[0].results.append(h)
    assert frame_has(msg, 'backpack', 0.5, 'red') and frame_has(msg, 'backpack', 0.5)
    assert not frame_has(msg, 'backpack', 0.5, 'blue')
