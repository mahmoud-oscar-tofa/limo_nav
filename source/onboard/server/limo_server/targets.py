"""What the user typed ("find the black box") -> the detector class to look for ("suitcase").

The detector (YOLO26, COCO) only knows the 80 COCO classes, so anything else would be searched for
in vain: such a word is refused with the closest classes instead.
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

FILLER = re.compile(r'\b(please|can you|could you|go and|go to|drive to|navigate to|find|search for|search|'
                    r'look for|where is|where are|show me|bring me to|the|a|an|my|some|me)\b')


def target_class(text: str) -> str:
    """The COCO class meant by text. ValueError (with suggestions) when it names none."""
    t = re.sub(r'[^a-z ]+', ' ', text.lower())
    t = re.sub(r'\s+', ' ', FILLER.sub(' ', t)).strip()
    if not t:
        raise ValueError('say what to look for, e.g. chair, bottle or suitcase')
    names = {c: c for c in COCO} | SYNONYMS
    padded = f' {t} '
    hits = [w for w in names if f' {w} ' in padded or f' {w}s ' in padded]
    if hits:
        return names[max(hits, key=len)]
    close = difflib.get_close_matches(t, list(names), n=3, cutoff=0.6)
    hint = ', '.join(dict.fromkeys(names[c] for c in close)) or 'chair, bottle, cup, backpack, laptop, suitcase'
    raise ValueError(f'"{text.strip()}" is not something the detector knows; try: {hint}')
