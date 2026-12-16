"""Transcript -> target class (O2), no ROS.

A command has a command word ("find", "where is", "where's", "look for", "go to") and a phrase from
targets.yaml ("water bottle" -> bottle). The longest phrase wins ("water bottle" before "bottle").
"""
import re

FIND_WORDS = ('find', 'where is', "where's", 'look for', 'search for')
GO_WORDS = ('go to', 'go back to', 'drive to')     # something found before
LEAD_WORDS = ('take me to', 'bring me to', 'lead me to', 'guide me to', 'show me the way to')   # lead the person
COMMAND_WORDS = FIND_WORDS + GO_WORDS + LEAD_WORDS
COLORS = ('red', 'orange', 'yellow', 'green', 'blue', 'purple', 'pink', 'brown', 'black', 'grey', 'white')

DEFAULT_TARGETS = {
    'bottle': ['water bottle', 'bottle', 'drink'],
    'cup': ['cup', 'mug'],
    'backpack': ['backpack', 'bag', 'rucksack'],
    'laptop': ['laptop', 'computer'],
    'chair': ['chair', 'seat'],
}


def normalise(text):
    """Lower case, letters, digits, apostrophes and single spaces only."""
    text = re.sub(r"[^a-z0-9' ]+", ' ', text.lower())
    return re.sub(r'\s+', ' ', text).strip()


def phrases(targets):
    """[(phrase, class)], longest phrase first."""
    out = [(normalise(p), cls) for cls, ps in targets.items() for p in ps]
    return sorted(out, key=lambda pc: -len(pc[0]))


def wants_to_lead(text):
    """"take me to the chair": find it, come back to the person and lead them there."""
    padded = f' {normalise(text)} '
    return any(f' {w} ' in padded for w in LEAD_WORDS)


def wants_to_go(text):
    """"go to the bottle" (drive to one on the map), not "find the bottle"."""
    padded = f' {normalise(text)} '
    return any(f' {w} ' in padded for w in GO_WORDS) and not any(f' {w} ' in padded for w in FIND_WORDS)


def color(text):
    """The first colour named in text, or ''."""
    return next((w for w in normalise(text).replace('gray', 'grey').split() if w in COLORS), '')


def parse(text, targets=None):
    """('target', class) | ('unknown', None): a command for an object we do not know |
    ('ignore', None): no command word | ('empty', None): nothing was said."""
    t = normalise(text or '')
    if not t:
        return 'empty', None
    padded = f' {t} '
    if not any(f' {w} ' in padded for w in COMMAND_WORDS):
        return 'ignore', None
    for phrase, cls in phrases(targets or DEFAULT_TARGETS):
        if re.search(rf"\b{re.escape(phrase)}s?\b", t):     # "bottles" too
            return 'target', cls
    return 'unknown', None
