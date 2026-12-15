import numpy as np

from object_detection.color import COLORS, classify, name_of, same


def test_plain_colours():
    bgr = {'red': (30, 30, 200), 'orange': (20, 130, 240), 'yellow': (30, 220, 230), 'green': (60, 160, 40),
           'blue': (200, 90, 30), 'brown': (30, 60, 110), 'black': (15, 15, 15), 'grey': (120, 120, 120),
           'white': (240, 240, 240)}
    for name, value in bgr.items():
        assert COLORS[classify(np.array([value], np.uint8))[0]] == name


def test_the_middle_of_the_box_counts():
    image = np.full((100, 100, 3), 240, np.uint8)
    image[30:70, 30:70] = (30, 30, 200)
    assert name_of(image, (20, 20, 80, 80)) == 'red'
    assert name_of(image, (200, 200, 210, 210)) == ''


def test_neighbours_count_as_the_same():
    assert same('red', 'red') and same('white', 'grey') and same('orange', 'red')
    assert not same('red', 'blue') and not same('', 'red')
