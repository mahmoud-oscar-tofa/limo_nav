"""Spoken command -> target class (O2): microphone, energy VAD, Moonshine Streaming Tiny, targets.yaml.

  ros2 run speech_command speech_command [--ros-args -p device:=plughw:1,0]

- Audio: `arecord` (ALSA), 16 kHz mono S16_LE from `device` ("" = the default card). No microphone
  (arecord fails): the node keeps running for typed commands and tries the microphone again every 10 s.
- Utterances: speech_command.vad (start above the calibrated noise floor, end after 0.8 s of silence,
  6 s at most).
- Transcription: `moonshine-ai/moonshine-streaming-tiny` with transformers
  (MoonshineStreamingForConditionalGeneration), FP16 on the GPU when there is one, otherwise CPU
  FP32. At most 6.5 tokens per second of audio + 10 (the model card's limit against repetition).
  The weights come from the Hugging Face cache (the robot image downloads them while it is built).
- Typed commands: /speech/text (std_msgs/String) goes through the same parser (the app's text box).

Out: /mission/instruction (the transcript) and, for a known object, /mission/find ("find the red cup":
look for it, tag it, come back) or /mission/goto ("go to the red cup": one on the map);
unknown.wav for a command about an object not in targets.yaml, repeat.wav for an empty transcript;
/speech/heard (JSON {"text", "result", "class", "source": "mic" | "text"}) for the UI.
"""
import json
import os
import shutil
import subprocess
import threading
import time

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from speech_command.parse import DEFAULT_TARGETS, color, parse, wants_to_go, wants_to_lead
from speech_command.transcribe import Transcriber
from speech_command.vad import RATE, Vad


class SpeechCommand(Node):
    def __init__(self):
        super().__init__('speech_command')
        p = self.declare_parameter
        share = get_package_share_directory('speech_command')
        self.device = p('device', '').value
        self.sound_dir = p('sound_dir', os.path.join(get_package_share_directory('mission_control'), 'sounds')
                           if _has('mission_control') else '').value
        targets_file = p('targets_file', os.path.join(share, 'config', 'targets.yaml')).value
        self.targets = DEFAULT_TARGETS
        try:
            with open(targets_file, encoding='utf-8') as f:
                self.targets = yaml.safe_load(f)['targets']
        except (OSError, KeyError, TypeError) as e:
            self.get_logger().warn(f'{targets_file}: {e}; using the built-in targets')
        self.vad = Vad(factor=p('vad_factor', 3.0).value, min_rms=p('vad_min_rms', 0.01).value,
                       silence=p('silence', 0.8).value, max_len=p('max_len', 6.0).value)
        self.instruction_pub = self.create_publisher(String, '/mission/instruction', 10)
        self.find_pub = self.create_publisher(String, '/mission/find', 10)
        self.goto_pub = self.create_publisher(String, '/mission/goto', 10)
        self.heard_pub = self.create_publisher(String, '/speech/heard', 10)
        self.create_subscription(String, '/speech/text', self.on_text, 10)
        self.transcribe = None
        model = p('model', 'moonshine-ai/moonshine-streaming-tiny').value
        threading.Thread(target=self.load, args=(model,), daemon=True).start()
        self.running = True
        threading.Thread(target=self.listen, daemon=True).start()

    def load(self, model):
        t = time.monotonic()
        try:
            self.transcribe = Transcriber(model)
            self.get_logger().info(f'{model} on {self.transcribe.device} in {time.monotonic() - t:.0f} s')
        except Exception as e:  # noqa: BLE001 - no model: typed commands still work
            self.get_logger().error(f'{model} not loaded ({e}): only typed commands (/speech/text)')

    def listen(self):
        cmd = ['arecord', '-q', '-t', 'raw', '-f', 'S16_LE', '-c', '1', '-r', str(RATE)]
        if self.device:
            cmd += ['-D', self.device]
        while self.running and rclpy.ok():
            if not shutil.which('arecord'):
                self.get_logger().warn('no arecord (alsa-utils): only typed commands')
                return
            proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            self.get_logger().info(f'listening ({self.device or "default"} microphone)')
            while self.running:
                raw = proc.stdout.read(RATE // 10 * 2)             # 0.1 s
                if not raw:
                    break
                utterance = self.vad.feed(np.frombuffer(raw, np.int16).astype(np.float32) / 32768.0)
                if utterance is not None:
                    self.heard_audio(utterance)
            proc.kill()
            err = proc.stderr.read().decode(errors='replace').strip()
            if self.running:
                self.get_logger().warn(f'microphone stopped ({err[-200:] or "no data"}); again in 10 s')
                time.sleep(10.0)

    def heard_audio(self, audio):
        if self.transcribe is None:
            self.get_logger().warn('heard something, but the model is not loaded (yet)')
            return
        t = time.monotonic()
        text = self.transcribe(audio)
        self.get_logger().info(f'heard "{text}" ({len(audio) / RATE:.1f} s, {time.monotonic() - t:.2f} s)')
        self.act_on(text, 'mic')

    def on_text(self, msg):
        self.act_on(msg.data, 'text')

    def act_on(self, text, source):
        result, cls = parse(text, self.targets)
        self.heard_pub.publish(String(data=json.dumps({'text': text, 'result': result, 'class': cls,
                                                       'source': source})))
        if result == 'target':
            self.instruction_pub.publish(String(data=text))
            go, lead = wants_to_go(text), wants_to_lead(text)
            what = {'class': cls, 'color': color(text)}
            if lead:
                what.update(home=False, guide=True)
            (self.goto_pub if go and not lead else self.find_pub).publish(String(data=json.dumps(what)))
            self.get_logger().info(f'{"take me to" if lead else "go to" if go else "find"} "{color(text)} {cls}"')
        elif result == 'unknown':
            self.get_logger().warn(f'"{text}": not an object I know')
            self.play('unknown.wav')
        elif result == 'empty' and source == 'mic':
            self.play('repeat.wav')

    def play(self, name):
        path = os.path.join(self.sound_dir, name)
        if os.path.isfile(path) and shutil.which('aplay'):
            subprocess.Popen(['aplay', '-q', path], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def _has(package):
    try:
        get_package_share_directory(package)
        return True
    except Exception:  # noqa: BLE001
        return False


def main():
    rclpy.init()
    node = SpeechCommand()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.running = False
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
