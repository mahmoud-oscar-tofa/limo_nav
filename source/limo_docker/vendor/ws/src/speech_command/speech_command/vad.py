"""Energy voice activity detection (O2), no ROS.

feed() 16 kHz mono float samples in frames of any size; it returns a finished utterance (float array)
when one ends: speech starts when the RMS of a 30 ms frame stays above the threshold for 2 frames,
ends after `silence` s below it, and is cut at `max_len` s. The threshold is `factor` x the noise
floor (the median RMS of the first `calibrate` s, then followed slowly while nobody speaks), at
least `min_rms`. `pre_roll` s before the start are kept, so the first syllable is not lost.
"""
from collections import deque

import numpy as np

RATE = 16000
FRAME = 480                 # 30 ms


class Vad:
    def __init__(self, factor=3.0, min_rms=0.01, silence=0.8, max_len=6.0, calibrate=1.0, pre_roll=0.3):
        self.factor, self.min_rms = factor, min_rms
        self.silence_frames = int(silence * RATE / FRAME)
        self.max_frames = int(max_len * RATE / FRAME)
        self.calibrate_frames = int(calibrate * RATE / FRAME)
        self.pre = deque(maxlen=max(1, int(pre_roll * RATE / FRAME)))
        self.buf = np.zeros(0, np.float32)
        self.noise = None
        self.calib = []
        self.speech = None          # frames of the utterance going on
        self.loud = 0
        self.quiet = 0

    @property
    def threshold(self):
        return max(self.min_rms, self.factor * (self.noise or 0.0))

    def feed(self, samples):
        self.buf = np.concatenate([self.buf, np.asarray(samples, np.float32)])
        done = None
        while len(self.buf) >= FRAME:
            frame, self.buf = self.buf[:FRAME], self.buf[FRAME:]
            out = self._frame(frame)
            if out is not None:
                done = out
        return done

    def _frame(self, frame):
        rms = float(np.sqrt(np.mean(frame ** 2)))
        if self.noise is None:
            self.calib.append(rms)
            if len(self.calib) >= self.calibrate_frames:
                self.noise = float(np.median(self.calib))
            return None
        if self.speech is None:
            self.pre.append(frame)
            if rms > self.threshold:
                self.loud += 1
                if self.loud >= 2:
                    self.speech = list(self.pre)
                    self.quiet = 0
            else:
                self.loud = 0
                self.noise = 0.98 * self.noise + 0.02 * rms       # follows a fan switched on
            return None
        self.speech.append(frame)
        self.quiet = self.quiet + 1 if rms <= self.threshold else 0
        if self.quiet >= self.silence_frames or len(self.speech) >= self.max_frames:
            out = np.concatenate(self.speech)
            self.speech, self.loud, self.quiet = None, 0, 0
            self.pre.clear()
            return out
        return None
