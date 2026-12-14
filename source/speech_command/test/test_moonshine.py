"""The recorded commands through VAD + Moonshine + parser. Skipped without transformers or the
recordings (SPEECH_TESTSET: a folder of cmd_<n>.wav and texts.txt, one expected command per line)."""
import os
import wave

import numpy as np
import pytest

from speech_command.parse import parse
from speech_command.vad import RATE, Vad

FOLDER = os.environ.get('SPEECH_TESTSET', '')


@pytest.mark.skipif(not os.path.isfile(os.path.join(FOLDER, 'texts.txt')), reason='no SPEECH_TESTSET')
def test_classes_from_recordings():
    pytest.importorskip('transformers')
    from speech_command.transcribe import Transcriber
    tr = Transcriber('moonshine-ai/moonshine-streaming-tiny')
    with open(os.path.join(FOLDER, 'texts.txt'), encoding='utf-8-sig') as f:
        texts = [t.strip() for t in f.read().split('\n') if t.strip()]
    right = 0
    for i, want in enumerate(texts):
        with wave.open(os.path.join(FOLDER, f'cmd_{i}.wav')) as w:
            audio = np.frombuffer(w.readframes(w.getnframes()), np.int16).astype(np.float32) / 32768
        vad = Vad()
        pad = np.zeros(RATE, np.float32) + np.random.default_rng(i).normal(0, 0.002, RATE).astype(np.float32)
        utt = None
        for chunk in (pad, pad, audio, pad, pad):
            utt = vad.feed(chunk) if utt is None else utt
        assert utt is not None, want
        right += parse(tr(utt)) == parse(want)
    assert right / len(texts) >= 0.9
