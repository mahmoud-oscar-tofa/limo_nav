import numpy as np

from speech_command.parse import color, parse, wants_to_go, wants_to_lead
from speech_command.vad import RATE, Vad


def test_commands():
    assert parse('Find the water bottle') == ('target', 'bottle')
    assert parse('Where is my cup?') == ('target', 'cup')
    assert parse("where's the mug") == ('target', 'cup')
    assert parse('Look for my bag') == ('target', 'backpack')
    assert parse('find the computer') == ('target', 'laptop')
    assert parse('Where is the seat?') == ('target', 'chair')
    assert parse('find a drink') == ('target', 'bottle')
    assert parse('find the bottles') == ('target', 'bottle')


def test_unknown_ignored_empty():
    assert parse('Find the umbrella') == ('unknown', None)
    assert parse('Hello robot how are you?') == ('ignore', None)
    assert parse('the bottle is nice') == ('ignore', None)     # no command word: no mission
    assert parse('  ') == ('empty', None)
    assert parse('finding nemo') == ('ignore', None)


def test_vad_cuts_one_utterance():
    rng = np.random.default_rng(0)
    noise = lambda s: rng.normal(0, 0.003, int(s * RATE)).astype(np.float32)       # noqa: E731
    t = np.arange(int(1.2 * RATE)) / RATE
    voice = (0.2 * np.sin(2 * np.pi * 220 * t)).astype(np.float32)
    vad = Vad()
    got = []
    for chunk in (noise(1.5), voice, noise(1.5)):
        for i in range(0, len(chunk), 1600):
            out = vad.feed(chunk[i:i + 1600])
            if out is not None:
                got.append(out)
    assert len(got) == 1
    assert 1.2 <= len(got[0]) / RATE <= 2.5          # the voice + pre-roll + 0.8 s of silence


def test_take_me_to_is_leading():
    assert wants_to_lead('Take me to the chair') and wants_to_lead('please show me the way to my bag')
    assert not wants_to_lead('go to the chair') and not wants_to_go('take me to the chair')


def test_go_to_is_not_find():
    assert wants_to_go('Go to the red chair') and wants_to_go('drive to my bag')
    assert not wants_to_go('find the red chair')
    assert not wants_to_go('find the chair and go to it')


def test_colour():
    assert color('Find the RED backpack!') == 'red'
    assert color('the gray cup') == 'grey'
    assert color('find the cup') == ''
