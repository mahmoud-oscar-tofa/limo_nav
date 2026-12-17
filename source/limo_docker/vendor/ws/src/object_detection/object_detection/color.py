"""The colour of a detected object, as a word a person would use (numpy only).

name_of() looks at the middle of the box (its edges show the background), gives every pixel a colour
name by hue, saturation and brightness and returns the most frequent one. Light changes colours: a
white cup in the shade is grey. same() therefore also accepts the neighbours of a colour, and the
object map (object_localization) takes the vote of all sightings instead of a single frame.

A Detection2D carries the colour as a second hypothesis with score 0: class_id "color:red".
"""
import numpy as np

COLORS = ('red', 'orange', 'yellow', 'green', 'blue', 'purple', 'pink', 'brown', 'black', 'grey', 'white')
CLOSE = {frozenset(p) for p in (('red', 'orange'), ('red', 'pink'), ('orange', 'yellow'), ('orange', 'brown'),
                                ('red', 'brown'), ('blue', 'purple'), ('purple', 'pink'), ('black', 'grey'),
                                ('grey', 'white'))}
PREFIX = 'color:'


def same(a, b):
    """Could the colours a and b be the same thing in another light?"""
    return a == b or frozenset((a, b)) in CLOSE


def classify(bgr):
    """Index in COLORS for every pixel of an (N, 3) BGR uint8 array."""
    p = np.asarray(bgr, dtype=float).reshape(-1, 3) / 255.0
    b, g, r = p[:, 0], p[:, 1], p[:, 2]
    v = p.max(axis=1)
    span = v - p.min(axis=1)
    sat = np.divide(span, v, out=np.zeros_like(v), where=v > 0)
    d = np.where(span > 0, span, 1.0)
    hue = np.where(v == r, ((g - b) / d) % 6, np.where(v == g, (b - r) / d + 2, (r - g) / d + 4)) * 60.0
    out = np.full(len(p), COLORS.index('red'))
    for name, low, high in (('orange', 15, 42), ('yellow', 42, 70), ('green', 70, 170), ('blue', 170, 255),
                            ('purple', 255, 295), ('pink', 295, 345)):
        out[(hue >= low) & (hue < high)] = COLORS.index(name)
    out[(hue >= 8) & (hue < 45) & (v < 0.6)] = COLORS.index('brown')
    out[((hue >= 330) | (hue < 15)) & (v > 0.75) & (sat < 0.5)] = COLORS.index('pink')
    plain = sat < 0.22
    out[plain & (v >= 0.75)] = COLORS.index('white')
    out[plain & (v < 0.75)] = COLORS.index('grey')
    out[v < 0.2] = COLORS.index('black')
    return out


def name_of(image, box, samples=40):
    """The colour of what is in box (x1, y1, x2, y2) of a BGR image, or '' for an empty box."""
    h, w = image.shape[:2]
    x1, y1, x2, y2 = box
    dx, dy = (x2 - x1) / 4, (y2 - y1) / 4
    c0, c1 = max(0, int(x1 + dx)), min(w, int(np.ceil(x2 - dx)))
    r0, r1 = max(0, int(y1 + dy)), min(h, int(np.ceil(y2 - dy)))
    if c1 <= c0 or r1 <= r0:
        return ''
    patch = image[r0:r1:max(1, (r1 - r0) // samples), c0:c1:max(1, (c1 - c0) // samples)]
    return COLORS[int(np.bincount(classify(patch), minlength=len(COLORS)).argmax())]


def name_of_mask(image, labels, index, samples=400):
    """The colour of the object's own pixels (labels == index, a label image of any size over image), so
    a chair's colour is the chair's, not the wall seen through its back; '' when it has none."""
    ys, xs = np.nonzero(labels == index)
    if len(xs) < 4:
        return ''
    step = max(1, len(xs) // samples)
    h, w = image.shape[:2]
    rows = np.minimum((ys[::step] + 0.5) * h / labels.shape[0], h - 1).astype(int)
    cols = np.minimum((xs[::step] + 0.5) * w / labels.shape[1], w - 1).astype(int)
    return COLORS[int(np.bincount(classify(image[rows, cols]), minlength=len(COLORS)).argmax())]


def of_detection(det):
    """The colour in a vision_msgs Detection2D / Detection3D, or ''."""
    for r in det.results:
        if r.hypothesis.class_id.startswith(PREFIX):
            return r.hypothesis.class_id[len(PREFIX):]
    return ''
