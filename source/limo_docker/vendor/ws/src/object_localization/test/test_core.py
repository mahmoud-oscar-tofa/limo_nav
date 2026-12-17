import math

import numpy as np

from object_localization.core import (ObjectMap, TargetTrack, back_project, box_depth, box_to_depth, mask_depth,
                                      photo_box, photo_folder, view_quality)


def test_mask_depth_reads_only_the_object():
    depth = np.full((40, 40), 3.0)           # the wall behind
    depth[10:30, 10:20] = 1.2                 # the object fills only the left half of its box (x 10-30)
    labels = np.zeros((10, 10), np.uint8)     # a quarter of the size, as the detector sends it
    labels[3:7, 3:5] = 1                      # its outline: x 12-20, y 12-28
    k = (40.0, 40.0, 20.0, 20.0)
    z, u, v, width = mask_depth(depth, labels, 1, k, k, 40, min_depth=0.3, max_depth=4.0, min_pixels=4)
    assert abs(z - 1.2) < 0.05
    assert 0.1 < width < 0.4                  # 8 px at 40 px per m-at-1-m, 1.2 m away: 0.24 m
    assert 12 <= u <= 20 and 12 <= v <= 28   # the middle of the object, not of the box (x 20)
    assert mask_depth(depth, labels, 2, k, k, 40, min_pixels=4) is None   # no such detection


def test_box_depth_uses_inner_half_and_ignores_bad_pixels():
    depth = np.full((100, 100), 3.0, np.float32)    # wall behind
    depth[30:70, 30:70] = 1.2                       # the object
    depth[45:50, 45:50] = 0.0                       # no reading
    assert abs(box_depth(depth, (20, 20, 80, 80)) - 1.2) < 1e-6
    assert box_depth(np.zeros((10, 10), np.float32), (0, 0, 10, 10)) is None


def test_box_depth_prefers_the_near_object_over_more_background():
    depth = np.full((100, 100), 3.0, np.float32)    # table behind, 64 % of the window
    depth[25:75, 25:43] = 1.5                       # chair legs and back, 36 %
    assert abs(box_depth(depth, (0, 0, 100, 100)) - 1.5) < 1e-6
    depth[50, 50] = 0.6                             # one noisy pixel in front is not the object
    assert abs(box_depth(depth, (0, 0, 100, 100)) - 1.5) < 1e-6


def test_box_to_depth_through_normalised_coordinates():
    color = (500.0, 500.0, 320.0, 240.0)
    depth = (250.0, 250.0, 160.0, 120.0)            # half the resolution
    assert box_to_depth((320, 240, 420, 340), color, depth) == (160.0, 120.0, 210.0, 170.0)


def test_back_project():
    x, y, z = back_project(420, 240, 2.0, (500.0, 500.0, 320.0, 240.0))
    assert (round(x, 6), y, z) == (0.4, 0.0, 2.0)


def test_two_names_for_one_thing_the_majority_wins():
    m = ObjectMap(min_hits=3)
    for _ in range(5):
        m.add('chair', 1.0, 1.0, 0.4, 0.5, 0.8, now=0.0)
    for _ in range(3):
        m.add('suitcase', 1.1, 1.0, 0.4, 0.5, 0.6, now=0.0)
    m.add('suitcase', 3.0, 1.0, 0.4, 0.5, 0.6, now=0.0)        # a real suitcase elsewhere: not yet seen enough
    for _ in range(2):
        m.add('suitcase', 3.0, 1.0, 0.4, 0.5, 0.6, now=0.0)
    assert sorted((o.cls, round(o.x)) for o in m.confirmed()) == [('chair', 1), ('suitcase', 3)]


def test_object_needs_three_sightings_and_merges():
    m = ObjectMap(merge_dist=0.5, min_hits=3)
    for i in range(2):
        m.add('chair', 1.0 + 0.02 * i, 2.0, 0.3, 0.5, 0.8, now=i)
    assert m.confirmed() == []
    m.add('chair', 1.04, 2.0, 0.3, 0.5, 0.8, now=2)
    m.add('cup', 1.0, 2.0, 0.3, 0.1, 0.8, now=2)    # other class: its own object
    (chair,) = m.confirmed()
    assert chair.id == 'chair_1' and abs(chair.x - 1.02) < 1e-9
    m.add('chair', 4.0, 2.0, 0.3, 0.5, 0.8, now=3)  # far away: a second chair
    assert [o.id for o in m.objects if o.cls == 'chair'] == ['chair_1', 'chair_2']


def test_missed_objects_are_dropped():
    m = ObjectMap(min_hits=1, max_misses=3)
    o = m.add('bottle', 0, 0, 0, 0.1, 0.9)
    for _ in range(2):
        m.missed(o)
    assert m.objects
    m.missed(o)
    assert not m.objects


def test_unconfirmed_are_forgotten():
    m = ObjectMap(min_hits=3, forget_unconfirmed=10.0)
    m.add('cup', 0, 0, 0, 0.1, 0.9, now=0)
    m.prune(now=5)
    assert m.objects
    m.prune(now=11)
    assert not m.objects


def test_target_track_needs_five_close_sightings():
    t = TargetTrack()
    for i in range(4):
        assert t.add(1.0, 1.0 + 0.01 * i, now=i * 0.2) is None
    x, y = t.add(1.0, 1.04, now=1.0)
    assert math.isclose(x, 1.0) and math.isclose(y, 1.02)
    assert t.add(1.0, 1.35, now=1.2) is None        # same object, but the spread is now > 0.2 m


def test_target_track_keeps_two_chairs_apart():
    t = TargetTrack()
    got = []
    for i in range(5):                              # two chairs 1.5 m apart, both seen in every frame
        got.append(t.add(3.0, 0.0, now=i * 0.2))
        got.append(t.add(3.0, 1.5, now=i * 0.2 + 0.01))
    assert got[-2:] == [(3.0, 0.0), (3.0, 1.5)] and not any(got[:-2])
    assert t.add(3.0, 0.0, now=5.0) is None         # 2 s unseen: that group starts again


def test_centre_is_behind_the_seen_front():
    from object_localization.core import to_centre
    x, y, z = to_centre((0.0, 0.0, 2.0), 0.5)
    assert (x, y, round(z, 6)) == (0.0, 0.0, 2.25)


def test_often_seen_object_needs_more_misses():
    m = ObjectMap(min_hits=3, max_misses=10)
    o = None
    for i in range(30):
        o = m.add('chair', 0, 0, 0, 0.5, 0.9, now=i)
    for _ in range(29):
        m.missed(o)
    assert m.objects
    m.missed(o)
    assert not m.objects


def test_saved_objects_are_known_at_start_and_new_ids_follow_on():
    m = ObjectMap(min_hits=3)
    m.load([{'id': 'chair_4', 'class': 'chair', 'x': 1.0, 'y': 2.0, 'z': 0.4, 'size': 0.5, 'score': 0.8}])
    assert [o.id for o in m.confirmed()] == ['chair_4']
    new = m.add('chair', 5.0, 5.0, 0.4, 0.5, 0.9, now=0.0)
    assert new.id == 'chair_5'
    again = m.add('chair', 1.1, 2.0, 0.4, 0.5, 0.9, now=0.0)        # seen again: refines the saved one
    assert again.id == 'chair_4' and again.hits == 4


def test_colour_is_what_most_sightings_say():
    m = ObjectMap(min_hits=3)
    for i, color in enumerate(('red', 'brown', 'red', '')):
        o = m.add('chair', 1.0, 1.0, 0.4, 0.5, 0.8, now=i, color=color)
    assert o.color == 'red' and o.hits == 4


def test_tagged_object_is_there_at_once_and_stays():
    m = ObjectMap(min_hits=3, max_misses=2)
    o = m.tag('fire extinguisher', 2.0, 1.0, color='red')
    assert m.confirmed() == [o] and o.id == 'fire extinguisher_1'
    for _ in range(50):
        m.missed(o)
    assert m.objects == [o]


def test_the_best_view_is_large_sure_and_whole():
    size = (640, 480)
    near, far = view_quality((200, 100, 440, 400), size, 0.8), view_quality((300, 200, 340, 250), size, 0.8)
    assert near > far and near > view_quality((200, 100, 440, 400), size, 0.5)
    assert near > view_quality((0, 100, 240, 400), size, 0.8)           # cut off by the edge


def test_a_photo_has_room_around_the_object_but_stays_in_the_image():
    assert photo_box((100, 100, 200, 300), (640, 480), margin=0.25) == (75, 50, 225, 350)
    assert photo_box((0, 0, 640, 480), (640, 480)) == (0, 0, 640, 480)
    assert photo_folder('/data/maps/lab.objects.yaml') == '/data/maps/lab.photos'


def test_a_joined_piece_brings_its_objects_along():
    m = ObjectMap(min_hits=1)
    m.add('chair', 1.0, 1.0, 0.4, 0.5, 0.8, now=0)
    m.add('chair', 1000.0, 0.0, 0.4, 0.5, 0.8, now=0)           # the same chair, seen on the separate piece
    m.add('cup', 1002.0, 0.0, 0.4, 0.1, 0.8, now=0)
    m.move((-999.0, 1.0, 0.0), lambda x: x > 500)
    assert [(o.id, round(o.x, 6), round(o.y, 6)) for o in m.objects] == [('chair_1', 1.0, 1.0), ('cup_1', 3.0, 1.0)]
    assert m.objects[0].hits == 2
    m.drop(lambda x: x > 2)
    assert [o.id for o in m.objects] == ['chair_1']
