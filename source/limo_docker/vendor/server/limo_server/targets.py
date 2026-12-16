"""What the user typed ("find the black box") -> what to look for (class "suitcase", color "black").

The detector (YOLO26, COCO) only knows the 80 COCO classes. target_class() refuses anything else with
the closest classes as suggestions; describe() passes it on as it is, for the VLA (LightNav-0), which
understands free text.
"""
import difflib
import re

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

# everyday words -> COCO class (the longest phrase found in the text wins)
SYNONYMS = {
    'box': 'suitcase', 'case': 'suitcase', 'suit case': 'suitcase', 'luggage': 'suitcase', 'trolley': 'suitcase',
    'bag': 'backpack', 'rucksack': 'backpack', 'school bag': 'backpack', 'purse': 'handbag',
    'mug': 'cup', 'glass': 'wine glass', 'drink': 'bottle', 'water bottle': 'bottle',
    'computer': 'laptop', 'notebook': 'laptop', 'phone': 'cell phone', 'mobile': 'cell phone',
    'smartphone': 'cell phone', 'table': 'dining table', 'desk': 'dining table', 'sofa': 'couch',
    'seat': 'chair', 'stool': 'chair', 'plant': 'potted plant', 'flower pot': 'potted plant',
    'tv': 'tv', 'television': 'tv', 'monitor': 'tv', 'screen': 'tv', 'fridge': 'refrigerator',
    'ball': 'sports ball', 'football': 'sports ball', 'teddy': 'teddy bear', 'bike': 'bicycle',
    'human': 'person', 'man': 'person', 'woman': 'person', 'people': 'person',
}

# the colours object_detection/color.py tells apart, and other words for them
COLORS = {c: c for c in ('red', 'orange', 'yellow', 'green', 'blue', 'purple', 'pink', 'brown', 'black', 'grey',
                         'white')} | {'gray': 'grey', 'silver': 'grey', 'violet': 'purple', 'beige': 'brown'}

GOTO = r'go to|go back to|drive to|navigate to|move to'
LEAD = r'take me to|bring me to|lead me to|guide me to|show me the way to|walk me to'
FILLER = re.compile(r'\b(and (come|go|drive) back|and return( to (the )?start)?|please|can you|could you|go and|'
                    + LEAD + '|' + GOTO + r'|find|search for|search|look for|where is|where are|show me|the|a|an|my|'
                    r'some|me)\b')


def intent(text: str) -> str:
    """'stop', 'lead' (find it, then guide the person there), 'goto' (something on the map) or 'find'."""
    t = ' '.join(text.lower().split())
    if re.match(r'(please )?(stop|cancel|halt)\b(?! sign)', t):
        return 'stop'
    if re.search(rf'\b({LEAD})\b', t):
        return 'lead'
    return 'goto' if re.search(rf'\b({GOTO})\b', t) and not re.search(r'\b(find|search|look for)\b', t) else 'find'


def _words(text: str) -> str:
    t = re.sub(r'[^a-z ]+', ' ', text.lower())
    t = re.sub(r'\s+', ' ', FILLER.sub(' ', t)).strip()
    if not t:
        raise ValueError('say what to look for, e.g. chair, bottle or suitcase')
    return t


def _named(t: str, extra=()):
    """The class of the longest name in t, or None."""
    names = {c: c for c in (*COCO, *extra)} | SYNONYMS
    hits = [w for w in names if f' {w} ' in f' {t} ' or f' {w}s ' in f' {t} ']
    return names[max(hits, key=len)] if hits else None


def describe(text: str, extra=()) -> dict:
    """{"class", "color" ('' = any), "name" (both, to show), "known" (the detector, or extra, has that
    class)}. The colour is left out of the class: "the orange bag" is an orange backpack, "the orange"
    a fruit."""
    t = _words(text)
    colors = [w for w in t.split() if w in COLORS]
    rest = ' '.join(w for w in t.split() if w not in COLORS)
    if not rest:                            # only a colour was named, or the fruit
        rest, colors = t, []
    cls = _named(rest, extra)
    color = COLORS[colors[0]] if colors else ''
    return {'class': cls or rest, 'color': color, 'name': f'{color} {cls or rest}'.strip(), 'known': cls is not None}


def target_class(text: str) -> str:
    """The COCO class meant by text. ValueError (with suggestions) when it names none."""
    d = describe(text)
    if d['known']:
        return d['class']
    t, names = d['class'], {c: c for c in COCO} | SYNONYMS
    close = difflib.get_close_matches(t, list(names), n=3, cutoff=0.6)
    hint = ', '.join(dict.fromkeys(names[c] for c in close)) or 'chair, bottle, cup, backpack, laptop, suitcase'
    raise ValueError(f'"{text.strip()}" is not something the detector knows; try: {hint}')
