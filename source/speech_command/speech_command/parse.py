"""Transcript -> target class (O2), no ROS.

A command has a command word ("find", "where is", "where's", "look for") and a phrase from
targets.yaml ("water bottle" -> bottle). The longest phrase wins ("water bottle" before "bottle").
"""
import re

COMMAND_WORDS = ('find', 'where is', "where's", 'look for', 'search for')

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
