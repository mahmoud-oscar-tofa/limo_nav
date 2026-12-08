#!/usr/bin/env python3
"""Run every test on the LIMO, real or simulated, one after another: live view, charts and a STOP
button that is always on screen. One client for both; only the connector differs.

  python3 scripts/run_tests.py              the real robot: find it on the network (like run_irl.py)
  python3 scripts/run_tests.py --url http://<robot>:8000 --token <token>
  python3 scripts/run_tests.py --sim        the simulation: first `scripts/run_sim.sh connect` in WSL
  python3 scripts/run_tests.py --only safety nav

The connector is limo_server with a jobs file: on the robot source/limo_docker/jobs.yaml, in the
simulation sim_jobs.yaml (run_sim.sh connect). Both have the same jobs; the simulation's also has
`scene` (puts the robot on the start mark, puts a box down, ...) and `explore` (drives while mapping).
Where the connector has them, this client runs them; where not (the real robot), it asks you.

The steps, in order (each one waits until the scene is set and you press Start):
  check      connection, /odom, /scan, camera, safety layer running
  safety     T6: drive at a box at 0.2 / 0.35 / 0.5 m/s, the safety layer must stop it >= 0.10 m before
  map        T4: map the test area (you drive it with the gamepad; the sim drives itself), save the map
  nav        T5 + T9: goals from goals.yaml at both speeds, then go-and-return runs
  obstacles  a box that is taken away (the map must follow), a board lower than the LiDAR (marked, backed off)
  mission    T9 + T10: a mission to an object that is there (ARRIVED) and to one that is not (FAILED)
  keepup     T13: a person follows and falls behind three times; the robot must stop within 2 s

STOP, always:
  - the red bar at the top of the window, and the small STOP window that stays above every other
    window (it cannot be closed or minimised; drag it by its strip)
  - Space or Esc in either window, Ctrl+C in the terminal, closing the test window
  STOP = e-stop on (nothing can drive), Nav2 goals and the mission cancelled, every task halted.
  If this program hangs, it stops the robot by itself; if the laptop goes quiet (crash, Wi-Fi), the
  robot's watchdog e-stops and halts the tasks within 3 s. Gamepad B and the phone page
  (http://<robot>:8000/stop) work as well.

Results: results/<robot>_<time>/ (results.jsonl: every measurement; log.txt; summary.txt).
Light or dark follows the system (--theme to choose). Needs tkinter: included in Python from
python.org (Windows, macOS); Ubuntu: sudo apt install python3-tk.
"""
import argparse
import json
import math
import os
import queue
import re
import signal
import subprocess
import sys
import threading
import time
from datetime import datetime
from types import SimpleNamespace

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import run_irl  # noqa: E402  (Robot, finding robots, the token prompt)

try:
    import tkinter as tk
    from tkinter import messagebox, ttk
except ImportError:
    tk = None

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))     # testing/limo_navigation
SIM_URL, SIM_TOKEN = 'http://localhost:8010', 'sim'                    # run_sim.sh connect

# Colours: the urban-scout tokens (warm neutrals, bronze primary), light and dark. Series slots 1-3
# (one per speed, in this order) checked for colour-blind separation and contrast on both surfaces.
# Status colours always come with an icon and a word, never alone.
THEMES = {
    'light': dict(bg='#FAF7F2', surface='#FFFFFF', alt='#F2ECE3', border='#E2D8CA', text='#2B2219',
                  muted='#7A6D5E', primary='#8F6224', primary_hover='#714C1D', on_primary='#FFFFFF',
                  good='#4F7942', warn='#B05A1A', bad='#A63D2F', info='#2F6F73',
                  series=['#257de0', '#f47230', '#00b894'], log='#F2ECE3'),
    'dark': dict(bg='#1A1510', surface='#241D16', alt='#2E251C', border='#3D3226', text='#F2E9DC',
                 muted='#B3A592', primary='#C9954A', primary_hover='#D9B274', on_primary='#1A1510',
                 good='#8DB87A', warn='#E08A4F', bad='#E07A6B', info='#6FB3B8',
                 series=['#338ced', '#e76624', '#00a888'], log='#1F1913'),
}
STOP_RED, STOP_DARK = '#A63D2F', '#6E2219'     # the STOP button, the same in both themes
C = SimpleNamespace(**THEMES['dark'])          # the colours in use (set in main)
FONT = 'Segoe UI' if os.name == 'nt' else 'Inter'
MONO = 'Consolas' if os.name == 'nt' else 'DejaVu Sans Mono'
RADIUS = 8

FRONT, HALF_WIDTH, LASER_X = 0.161, 0.11, 0.103     # robot outline and LiDAR position (m, from base_link)
PARAM = re.compile(r'^[A-Za-z0-9_.,/-]{1,200}$')     # what the server accepts as a param value
LINE = re.compile(r'^\S+ \[([\w-]+)\] (.*)$')        # "12:40:37 [job] text"
RESULT = re.compile(r'RESULT (\{.*\})\s*$')
NAV_READY = re.compile(r'active: .*bt_navigator')    # limo_mapping activate: Nav2 is up
ENDED = re.compile(r'^(?:ended with code (-?\d+)|stopped)$')
LOCALIZING = ('mapping', 'localization', 'mission')  # stacks that must restart when the robot is moved


def icon_of(ok):
    return {True: ('✔', C.good), False: ('✘', C.bad), None: ('⚠', C.warn)}[ok]


def step_icon(status):
    return {'waiting': ('○', C.muted), 'running': ('▶', C.primary), 'passed': ('✔', C.good),
            'done': ('✔', C.good), 'failed': ('✘', C.bad), 'error': ('✘', C.bad),
            'stopped': ('■', C.warn), 'skipped': ('–', C.muted)}[status]


def system_theme():
    """'dark' or 'light', like the system setting (prefers-color-scheme)."""
    try:
        if os.name == 'nt':
            import winreg
            key = r'Software\Microsoft\Windows\CurrentVersion\Themes\Personalize'
            with winreg.OpenKey(winreg.HKEY_CURRENT_USER, key) as k:
                return 'light' if winreg.QueryValueEx(k, 'AppsUseLightTheme')[0] else 'dark'
        if sys.platform == 'darwin':
            out = subprocess.run(['defaults', 'read', '-g', 'AppleInterfaceStyle'], capture_output=True, text=True)
            return 'dark' if 'Dark' in out.stdout else 'light'
        out = subprocess.run(['gsettings', 'get', 'org.gnome.desktop.interface', 'color-scheme'],
                             capture_output=True, text=True, timeout=2)
        return 'dark' if 'dark' in out.stdout else 'light'
    except (OSError, ValueError, subprocess.SubprocessError):
        return 'dark'


# ---------------------------------------------------------------------- the test plan

class Step:
    """A test: what to set up, the params you may change, and the actions run on the robot.

    Actions: ('start', job, params) start a stack (or a long task) and wait until it is ready;
    ('task', job, params) run a job and wait until it ends; ('wait', job) wait until it ends;
    ('halt', job); ('user', text) wait for Continue; ('mission', target_param, expected final state);
    ('check',); ('scene', name, text, moves_robot) set the scene: the connector's scene job when it
    has one (simulation), else text for the person (None: done before Start); a scene that moves the
    robot first stops the localizing stacks; ('drive', job, text) the connector's job (simulation:
    explore), else text for the person. In params, '$name' is the step's param, anything else as it is."""

    def __init__(self, key, title, setup, params, actions, drives=True):
        self.key, self.title, self.setup = key, title, setup
        self.params, self.actions, self.drives = params, actions, drives
        self.status = 'waiting'
        self.verdicts = []          # (text, ok): ok True / False / None (a warning)


def plan():
    spot = {'part': 'box', 'spot': '$spot', 'goal': '$goal'}
    return [
        Step('check', 'Check the robot',
             'Robot on the floor and powered, the connector started on it (bash setup.sh; simulation: '
             'run_sim.sh connect). Nothing moves: this checks the connection, /odom, /scan, the camera '
             'and the safety layer.',
             {}, [('check',)], drives=False),
        Step('safety', 'T6  Safety stop',
             'Put the robot 2-3 m in front of a box or a wall, facing it, with at least 2 m of free '
             'space behind it. It drives at the obstacle at each speed until the safety layer stops '
             'it, then backs up for the next run.\nPASS: every stop gap is at least 0.10 m.',
             {'runs': '3', 'speeds': '0.2,0.35,0.5'},
             [('scene', 'safety', None, True),
              ('task', 'test_safety', {'runs': '$runs', 'speeds': '$speeds'})]),
        Step('map', 'T4  Map the test area',
             'Put the robot where the map should start: nav, obstacles, mission and keep-up start there '
             'later, so mark the spot and the heading on the floor. After Start, drive it slowly with '
             'the gamepad (hold LB) around the whole test area and back, then press Continue: the map '
             'is saved on the robot as maps/<map>.',
             {'map': 'test_area'},
             [('scene', 'start', None, True),
              ('start', 'mapping', {}),
              ('drive', 'explore', 'Drive the whole test area with the gamepad (hold LB), slowly, and '
                                   'come back to the start. Then press Continue to save the map.'),
              ('task', 'save_map', {'map': '$map'})]),
        Step('nav', 'T5 + T9  Navigation',
             'Put the robot back on the map\'s start mark, facing the same way. The goals are in '
             'goals.yaml on the robot (x, y, yaw in the map) and must lie in the test area. It drives '
             'to every goal at each speed, then out to a goal and back to the start, runs times.'
             '\nPASS: every goal reached.',
             {'map': 'test_area', 'goals': 'goals.yaml', 'speeds': '0.5,0.35', 'runs': '5'},
             [('scene', 'start', None, True),
              ('start', 'localization', {'map': '$map'}),
              ('task', 'test_nav', {'goals': '$goals', 'speeds': '$speeds'}),
              ('task', 'test_return', {'goals': '$goals', 'runs': '$runs'})]),
        Step('obstacles', 'Moving objects and low walls',
             'Robot on the start mark, facing the way it faced when mapping. Put a box (higher than '
             '0.15 m) on the spot, straight ahead (default 1.5 m); the goal is further on (3 m), with '
             'room on both sides to drive around. Have a board 5-8 cm high and about 60 cm wide ready.'
             '\nPASS: it sees the box and drives around it; once the box is gone the map is free there '
             'again; it runs into the low board, marks it, backs up and gets past it.',
             {'map': 'test_area', 'spot': '1.5,0', 'goal': '3,0'},
             [('scene', 'start', None, True),
              ('scene', 'box', None, False),
              ('start', 'localization', {'map': '$map'}),
              ('task', 'test_obstacles', spot),
              ('scene', 'gone', 'Take the box away (the robot waits at the goal), then press Continue.', False),
              ('task', 'test_obstacles', {**spot, 'part': 'gone'}),
              ('scene', 'low', 'Lay the low board (5-8 cm high) across the way on the spot, then press '
                               'Continue. The robot will run into it.', False),
              ('task', 'test_obstacles', {**spot, 'part': 'low'})]),
        Step('mission', 'T9 + T10  Missions',
             'Needs the camera: the lab\'s robot.launch.py does not start it (the check step says '
             'whether images arrive). Put the <target> object somewhere in the mapped area, the robot '
             'on the start mark. Mission 1 searches <target> (PASS: ARRIVED), mission 2 searches '
             '<missing>, which is not there (PASS: FAILED, and back at the start).',
             {'map': 'test_area', 'target': 'bottle', 'missing': 'umbrella'},
             [('scene', 'start', None, True),
              ('start', 'mission', {'map': '$map'}),
              ('mission', 'target', 'ARRIVED'),
              ('mission', 'missing', 'FAILED'),
              ('halt', 'mission')]),
        Step('keepup', 'T13  Keep up with the user',
             'Needs the camera and a person. Robot on the start mark, the <target> object in the area. '
             'When the robot guides you to it, walk behind it and fall back three times (stand still '
             'about 5 s), then catch up.\nPASS: it stops within 2 s every time.',
             {'map': 'test_area', 'target': 'chair'},
             [('scene', 'start', None, True),
              ('start', 'mission', {'map': '$map'}),
              ('start', 'test_keepup', {'runs': '1'}),
              ('mission', 'target', 'ARRIVED'),
              ('wait', 'test_keepup'),
              ('halt', 'mission')]),
    ]


class Aborted(Exception):
    pass


class StepError(Exception):
    pass


# ---------------------------------------------------------------------- talking to the robot

class Link:
    """Everything that talks to the robot, off the GUI thread. The GUI reads its fields and gets
    events from its queue; it never waits for the network."""

    def __init__(self, robot, name, out_dir):
        self.robot, self.name = robot, name
        self.stopper = run_irl.Robot(robot.url, robot.token)    # its own connection, only for STOP
        self.events = queue.Queue()      # (kind, payload) for the GUI
        self.lock = threading.Lock()
        self.lines = []                  # every monitor line (for the runner)
        self.state = {}                  # last monitor: jobs, estop, connected, driving
        self.reachable = True
        self.odom, self.scan, self.trail = None, None, []
        self.results = []
        self.abort = threading.Event()   # set by STOP: the running step ends
        self.cont = threading.Event()    # set by Continue
        self.done = threading.Event()
        self.gui_beat = time.monotonic()
        self.gui_hung = False
        self.modal = False               # a dialog is open: the window does not tick, that is no hang
        self.kinds = {}                  # job name -> stack / task
        self.started = {}                # job name -> log cursor when this program last started it
        self.out_dir = out_dir
        os.makedirs(out_dir, exist_ok=True)

    @property
    def sets_scenes(self):
        """The connector sets the scene itself (the simulation): nobody has to be at the robot."""
        return 'scene' in self.kinds

    def post(self, kind, payload=None):
        self.events.put((kind, payload))

    def save(self, name, text, mode='a'):
        try:
            with open(os.path.join(self.out_dir, name), mode, encoding='utf-8') as f:
                f.write(text)
        except OSError:
            pass

    # -------------------------------------------------- STOP

    def stop(self, reason):
        """e-stop + halt every task, tried until it gets through (5 tries); never blocks the caller."""
        self.abort.set()
        self.cont.set()
        self.post('stopping', reason)
        threading.Thread(target=self._stop, args=(reason,), daemon=True).start()

    def _stop(self, reason):
        err = None
        for _ in range(5):
            try:
                self.stopper.call('estop', wait=1.5, on=True)
                try:
                    halted = self.stopper.call('halt', wait=1.5, kind='task')['halting']
                except RuntimeError:
                    halted = []
                self.post('stopped', halted)
                self.save('log.txt', f'{datetime.now():%H:%M:%S} STOP ({reason}): e-stop on, halted {halted}\n')
                return
            except (OSError, RuntimeError) as e:
                err = e
                time.sleep(0.2)
        self.post('stop_failed', str(err))

    # -------------------------------------------------- background loops

    def start(self):
        for loop in (self.poll_loop, self.sensor_loop):
            threading.Thread(target=loop, daemon=True).start()

    def poll_loop(self):
        """monitor every 0.4 s: log lines, job states, e-stop. Also the heartbeat the robot's watchdog
        needs, and the check that the window still answers."""
        since, lost_since = 0, None
        try:
            since = max(0, self.robot.call('monitor', since=0)['next'] - 20)
        except (OSError, RuntimeError):
            pass
        while not self.done.is_set():
            if time.monotonic() - self.gui_beat > 2.0 and not self.gui_hung and not self.modal:
                self.gui_hung = True     # the window froze: nobody can press STOP, so stop now
                self.stop('the test window stopped responding')
            try:
                m = self.robot.call('monitor', wait=2.0, since=since)
            except (OSError, RuntimeError) as e:
                lost_since = lost_since or time.monotonic()
                if self.reachable and time.monotonic() - lost_since > 1.0:
                    self.reachable = False
                    self.post('lost', str(e))
                self.done.wait(0.4)
                continue
            lost_since = None
            if not self.reachable:
                self.reachable = True
                self.post('back')
            since = m['next']
            with self.lock:
                self.lines.extend(m['lines'])
                self.state = m
            for line in m['lines']:
                self.save('log.txt', line + '\n')
                hit = RESULT.search(line)
                if hit:
                    try:
                        r = json.loads(hit[1])
                    except ValueError:
                        continue
                    r['time'] = line.split(' ', 1)[0]
                    with self.lock:
                        self.results.append(r)
                    self.save('results.jsonl', json.dumps(r) + '\n')
                    self.post('result', r)
                else:
                    self.post('line', line)
            self.post('state', m)
            self.done.wait(0.4)

    def sensor_loop(self):
        """odom and scan 4 times a second for the live view."""
        while not self.done.is_set():
            try:
                o = self.robot.call('odom', wait=1.5)
                s = self.robot.call('scan', wait=1.5)
                with self.lock:
                    self.odom, self.scan = o, s
                    if not self.trail or math.dist(self.trail[-1], (o['x'], o['y'])) > 0.02:
                        self.trail.append((o['x'], o['y']))
                        del self.trail[:-5000]
            except (OSError, RuntimeError, KeyError, TypeError):
                pass
            self.done.wait(0.25)

    # -------------------------------------------------- helpers for the runner

    def job_state(self, job):
        with self.lock:
            return self.state.get('jobs', {}).get(job, '?')

    def cursor(self):
        with self.lock:
            return len(self.lines)

    def new_lines(self, cursor):
        with self.lock:
            return self.lines[cursor:], len(self.lines)

    def check_abort(self):
        if self.abort.is_set():
            raise Aborted()


# ---------------------------------------------------------------------- running a step

class Runner:
    """Runs one step's actions in a thread; STOP (link.abort) ends it at the next check."""

    def __init__(self, link, step, values):
        self.link, self.step, self.values = link, step, values

    def verdict(self, text, ok):
        self.step.verdicts.append((text, ok))
        self.link.post('verdict', (self.step, text, ok))

    def params(self, mapping):
        return ' '.join(f'{k}={self.values[v[1:]] if v.startswith("$") else v}' for k, v in mapping.items())

    def run(self):
        step, link = self.step, self.link
        link.abort.clear()
        link.cont.clear()
        step.status, step.verdicts = 'running', []
        link.post('step', step)
        try:
            for action in step.actions:
                link.check_abort()
                getattr(self, 'do_' + action[0])(*action[1:])
            bad = [v for v in step.verdicts if v[1] is False]
            step.status = 'failed' if bad else ('passed' if step.verdicts else 'done')
        except Aborted:
            step.status = 'stopped'
        except StepError as e:
            self.verdict(str(e), False)
            step.status = 'error'
        except (OSError, RuntimeError) as e:
            self.verdict(f'lost the robot: {e}', False)
            step.status = 'error'
        link.post('step', step)
        link.post('step_end', step)

    # -------------------------------------------------- actions

    def launch(self, job, mapping):
        """Start a job; returns the log cursor from just before it started."""
        cursor = self.link.cursor()
        params = self.params(mapping)
        self.link.post('note', f'starting {job} {params}'.strip())
        try:
            self.link.robot.call('run', wait=40.0, name=job, params=params)
        except RuntimeError as e:
            raise StepError(f'{job} refused: {e}') from None
        self.link.started[job] = cursor
        return cursor

    def follow(self, job, cursor, until, timeout, what):
        """Read the job's log lines from cursor until until(text) says so; checks the job did not end
        and that STOP was not pressed. Returns (text that matched, cursor)."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.link.check_abort()
            lines, cursor = self.link.new_lines(cursor)
            for line in lines:
                m = LINE.match(line)
                if not m or m[1] != job:
                    continue
                text = m[2]
                self.judge(job, text)
                if until(text):
                    return text, cursor
                e = ENDED.match(text)
                if e:
                    raise StepError(f'{job} ended before it was ready ({text})')
            time.sleep(0.2)
        raise StepError(f'{job}: no {what} after {timeout:.0f} s')

    def judge(self, job, text):
        """Verdict lines a test prints."""
        if text.startswith('PASS:'):
            self.verdict(f'{job}: {text[5:].strip()}', True)
        elif text.startswith('FAIL:'):
            self.verdict(f'{job}: {text[5:].strip()}', False)
        m = re.match(r'reached (\d+)/(\d+)$', text)
        if m:
            self.verdict(f'{job}: reached {m[1]} of {m[2]} goals', m[1] == m[2])

    def ended(self, job, text):
        e = ENDED.match(text)
        if e and e[1] not in (None, '0'):
            self.verdict(f'{job} ended with code {e[1]}', False)
        return e is not None

    def do_check(self):
        robot = self.link.robot
        info = robot.call('info')
        self.verdict('base driver sends data' if info.get('connected') else
                     'no data from the base: is the driver running? (docker compose logs driver)',
                     True if info.get('connected') else False)
        try:
            o = robot.call('odom')
            self.verdict(f'/odom ({o["frame_id"]}): x {o["x"]:.2f} y {o["y"]:.2f}', True)
        except RuntimeError as e:
            self.verdict(f'/odom: {e}', False)
        try:
            s = robot.call('scan')
            n = len(s['ranges'])
            seen = sum(r is not None for r in s['ranges'])
            self.verdict(f'/scan ({s["frame_id"]}): {n} beams, {seen} with a return', seen > n // 4)
        except RuntimeError as e:
            self.verdict(f'/scan: {e}', False)
        try:
            robot.call('echo', wait=6.0, topic='/camera/color/image_raw/compressed', timeout=3.0)
            self.verdict('camera images arrive', True)
        except RuntimeError:
            self.verdict('no camera images: mission and keep-up cannot find objects until a camera '
                         'driver runs', None)
        if self.link.job_state('safety') != 'running':
            self.verdict('safety was not running: starting it', None)
            cursor = self.launch('safety', {})
            self.follow('safety', cursor, lambda t: 'Managed nodes are active' in t, 60, 'safety layer')
        self.verdict('safety layer running (twist_mux, collision monitor, e-stop locks)', True)
        if self.link.sets_scenes:
            self.verdict('this connector sets the scenes itself (simulation): Run all works', True)
        if self.link.state.get('estop'):
            self.verdict('the e-stop is on: release it (button at the top) before a test drives', None)

    def do_start(self, job, mapping):
        if self.link.job_state(job) == 'running':
            self.link.post('note', f'{job} already runs')
            return
        cursor = self.launch(job, mapping)
        if job in LOCALIZING:
            self.follow(job, cursor, NAV_READY.search, 300, 'Nav2 ready message')
            self.link.post('note', f'{job} ready')
        else:
            self.follow(job, cursor, lambda t: t.startswith('started:'), 30, 'start')

    def do_task(self, job, mapping):
        cursor = self.launch(job, mapping)
        text, _ = self.follow(job, cursor, lambda t: self.ended(job, t), 4 * 3600, 'end')
        if job == 'save_map' and text == 'ended with code 0':
            self.verdict(f'map saved on the robot as maps/{self.values.get("map", "?")}', True)

    def do_wait(self, job):
        if self.link.job_state(job) not in ('running', 'stopping'):
            return
        cursor = self.link.started.get(job, self.link.cursor())
        try:
            self.follow(job, cursor, lambda t: self.ended(job, t), 120, 'end')
        except StepError:
            self.link.robot.call('halt', name=job)
            raise

    def do_halt(self, job):
        if self.link.job_state(job) not in ('running', 'stopping'):
            return
        cursor = self.link.cursor()
        self.link.robot.call('halt', name=job)
        try:
            self.follow(job, cursor, lambda t: ENDED.match(t) is not None, 40, 'stop')
        except StepError:
            pass

    def do_user(self, text):
        self.link.post('ask', text)
        while not self.link.cont.wait(0.2):
            pass
        self.link.post('ask', None)
        self.link.check_abort()

    def do_scene(self, name, text, moves_robot):
        if moves_robot:     # the robot gets carried: whatever localizes it has to start again
            for job in LOCALIZING:
                self.do_halt(job)
        if 'scene' in self.link.kinds:
            self.do_task('scene', {'name': name})
        elif text:
            self.do_user(text)

    def do_drive(self, job, text):
        if job in self.link.kinds:
            self.do_task(job, {})
        else:
            self.do_user(text)

    def do_mission(self, param, expected):
        target = self.values[param]
        self.do_task('find', {'target': target})
        self.link.post('note', f'mission: searching {target}, expecting {expected}')
        seen, last = [], None
        end = time.monotonic() + 30 * 60
        while time.monotonic() < end:
            self.link.check_abort()
            try:
                state = self.link.robot.call('echo', wait=4.0, topic='/mission/state', timeout=2.0)['data']
            except RuntimeError:
                state = None
            if state and state != last:
                seen.append(state)
                last = state
                self.link.post('note', f'mission state: {state}')
                self.link.save('results.jsonl', json.dumps({'test': 'mission', 'target': target,
                                                            'state': state, 'time': f'{datetime.now():%H:%M:%S}'}) + '\n')
            final = state in ('ARRIVED', 'FAILED') or (state == 'IDLE' and len(seen) > 1)
            if final:
                result = state if state != 'IDLE' else next((s for s in reversed(seen) if s in ('ARRIVED', 'FAILED')), None)
                if result is None:      # ARRIVED lasts 5 s: a poll can miss it, /mission/result keeps it
                    result = self.mission_result(target) or 'IDLE'
                    if result != 'IDLE':
                        seen.insert(len(seen) - 1, result)     # it came before this IDLE
                self.verdict(f'mission "{target}" ended in {result} (expected {expected}); '
                             f'went {" > ".join(seen)}', result == expected)
                self.link.post('result', {'test': 'mission', 'target': target, 'final': result,
                                          'expected': expected, 'states': seen})
                return
            time.sleep(0.5)
        raise StepError(f'mission "{target}" did not end within 30 min')

    def mission_result(self, target):
        """How the last mission for target ended according to mission_control (/mission/result), or None."""
        for _ in range(3):
            try:
                msg = json.loads(self.link.robot.call('echo', wait=4.0, topic='/mission/result', timeout=2.0)['data'])
            except (RuntimeError, ValueError, KeyError, TypeError):
                continue
            return msg.get('result') if msg.get('target') == target else None
        return None


# ---------------------------------------------------------------------- drawing helpers

def rounded(c, x0, y0, x1, y1, r=RADIUS, **kw):
    """A rounded rectangle on a canvas (a smoothed polygon)."""
    pts = [x0 + r, y0, x1 - r, y0, x1, y0, x1, y0 + r, x1, y1 - r, x1, y1, x1 - r, y1, x0 + r, y1,
           x0, y1, x0, y1 - r, x0, y0 + r, x0, y0]
    return c.create_polygon(pts, smooth=True, **kw)


def card(c, x, y, lines, anchor='nw', pad=10):
    """A floating card on the map: text lines [(text, colour, bold) or (swatch kind, colour, text)]
    on the surface colour with a border, like the panels that float over the map in urban-scout."""
    items, row_h, width = [], 18, 0
    for i, line in enumerate(lines):
        if line[0] in ('dot', 'line'):
            kind, colour, text = line
            ty = y + pad + i * row_h + 8
            if kind == 'dot':
                items.append(c.create_rectangle(x + pad, ty - 3, x + pad + 7, ty + 4, fill=colour, outline=''))
            else:
                items.append(c.create_line(x + pad, ty, x + pad + 10, ty, fill=colour, width=2))
            t = c.create_text(x + pad + 16, ty, text=text, fill=C.text, anchor='w', font=(FONT, 9))
        else:
            text, colour, bold = line
            t = c.create_text(x + pad, y + pad + i * row_h, text=text, fill=colour, anchor='nw',
                              font=(FONT, 10, 'bold' if bold else 'normal'))
        items.append(t)
        width = max(width, c.bbox(t)[2] - x)
    w, h = width + pad, pad * 2 + len(lines) * row_h - 4
    if anchor == 'ne':
        dx = -w
    else:
        dx = 0
    dy = -h if anchor in ('sw', 'se') else 0
    for it in items:
        c.move(it, dx, dy)
    box = rounded(c, x + dx, y + dy, x + dx + w, y + dy + h, fill=C.surface, outline=C.border)
    c.tag_lower(box, items[0])
    return box


def nice_ticks(value):
    """Round tick step (1, 2, 2.5 or 5 x 10^k) giving 3-6 ticks up to just above value: (step, top)."""
    value = max(value, 1e-6)
    exp = 10 ** math.floor(math.log10(value / 4))
    for m in (1, 2, 2.5, 5, 10):
        step = m * exp
        if value / step <= 5:
            return step, math.ceil(value / step - 1e-9) * step
    return 10 * exp, math.ceil(value / (10 * exp)) * 10 * exp


class Tooltip:
    def __init__(self, canvas):
        self.canvas = canvas

    def bind(self, item, text):
        self.canvas.tag_bind(item, '<Enter>', lambda e: self.show(e, text))
        self.canvas.tag_bind(item, '<Leave>', lambda e: self.canvas.delete('tip'))

    def show(self, e, text):
        c = self.canvas
        c.delete('tip')
        t = c.create_text(e.x + 14, e.y - 14, text=text, fill=C.text, anchor='sw', font=(FONT, 10), tags='tip')
        x0, y0, x1, y1 = c.bbox(t)
        if x1 > c.winfo_width() - 6:            # keep it inside the chart
            c.move(t, -(x1 - x0) - 28, 0)
            x0, y0, x1, y1 = c.bbox(t)
        c.tag_lower(rounded(c, x0 - 8, y0 - 5, x1 + 8, y1 + 5, r=6, fill=C.surface, outline=C.border, tags='tip'), t)


def dot_chart(canvas, title, unit, points, categories, series_names, limit=None, limit_label='',
              verdict=None, empty='no results yet'):
    """Dot plot: one column per category, dots per series (side by side), an optional limit line.

    points: (category, value, series index, tooltip text, filled)."""
    c = canvas
    c.delete('all')
    w, h = max(c.winfo_width(), 200), max(c.winfo_height(), 150)
    c.create_text(16, 14, text=title, fill=C.text, anchor='nw', font=(FONT, 12, 'bold'))
    top = 40
    if verdict is not None:                     # the step's verdict: icon in its status colour + words
        icon, colour = icon_of(verdict[1])
        c.create_text(16, top, text=icon, fill=colour, anchor='nw', font=(FONT, 11, 'bold'))
        c.create_text(36, top, text=verdict[0], fill=C.text, anchor='nw', font=(FONT, 10), width=w - 52)
        top += 26
    if len(series_names) > 1:                   # legend row, for two or more series
        x = 16
        for i, name in enumerate(series_names):
            c.create_rectangle(x, top + 4, x + 10, top + 14, fill=C.series[i], outline='')
            item = c.create_text(x + 16, top + 9, text=name, fill=C.text, anchor='w', font=(FONT, 10))
            x = c.bbox(item)[2] + 18
        top += 24
    left, right, bottom = 70, w - 20, h - 32
    if not points:
        c.create_text(w / 2, (top + bottom) / 2, text=empty, fill=C.muted, font=(FONT, 11))
        return
    step, vmax = nice_ticks(max([p[1] for p in points] + [limit or 0]) * 1.1)
    decimals = max(0, -math.floor(math.log10(step) + 1e-9)) + (1 if round(step / 10 ** math.floor(math.log10(step)), 3) == 2.5 else 0)

    def y_of(v):
        return bottom - (bottom - top) * v / vmax
    for i in range(round(vmax / step) + 1):     # hairline grid and y ticks
        v = i * step
        y = y_of(v)
        c.create_line(left, y, right, y, fill=C.border if i else C.muted)
        c.create_text(left - 8, y, text=f'{v:.{decimals}f}', fill=C.muted, anchor='e', font=(FONT, 9))
    c.create_text(18, top + (bottom - top) / 2, text=unit, fill=C.muted, angle=90, font=(FONT, 9))
    if limit is not None:
        y = y_of(limit)
        c.create_line(left, y, right, y, fill=C.muted, dash=(6, 4))
        c.create_text(right, y - 4, text=limit_label, fill=C.muted, anchor='se', font=(FONT, 9))
    tip = Tooltip(c)
    col = (right - left) / max(len(categories), 1)
    n_series = max(len(series_names), 1)
    for k, cat in enumerate(categories):
        cx = left + col * (k + 0.5)
        c.create_text(cx, bottom + 8, text=cat, fill=C.muted, anchor='n', font=(FONT, 9))
        here = [p for p in points if p[0] == cat]
        for p in here:
            same = [q for q in here if q[2] == p[2]]
            slot = (p[2] - (n_series - 1) / 2) * min(col / (n_series + 1), 18)
            spread = (same.index(p) - (len(same) - 1) / 2) * 6
            x, y = cx + slot + spread, y_of(p[1])
            colour = C.series[p[2] % len(C.series)]
            dot = c.create_oval(x - 5, y - 5, x + 5, y + 5, fill=colour if p[4] else C.surface,
                                outline=colour if not p[4] else C.surface, width=2)
            hit = c.create_oval(x - 10, y - 10, x + 10, y + 10, outline='', fill='')   # bigger than the dot
            tip.bind(dot, p[3])
            tip.bind(hit, p[3])


# ---------------------------------------------------------------------- the window

class App:
    def __init__(self, root, link, steps):
        self.root, self.link, self.steps = root, link, steps
        self.selected = steps[0]
        self.runner_thread = None
        self.entries = {}
        self.last_estop = None
        self.sigint = False
        self.run_all = False
        self.zoom = 70.0                      # px per m in the live view
        kind = 'simulation' if link.sets_scenes else 'robot'
        root.title(f'LIMO tests · {link.name} ({kind}, {link.robot.url})')
        root.configure(bg=C.bg)
        sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
        root.geometry(f'{min(1560, sw - 40)}x{min(980, sh - 100)}+10+10')     # fits above the taskbar
        root.minsize(min(1150, sw - 40), min(680, sh - 100))
        self.style()
        self.build()
        self.build_stop_window()
        for widget in (root, self.stop_win):
            widget.bind_all('<space>', lambda e: self.stop('Space'))
            widget.bind_all('<Escape>', lambda e: self.stop('Esc'))
        root.protocol('WM_DELETE_WINDOW', self.close)
        signal.signal(signal.SIGINT, lambda *a: setattr(self, 'sigint', True))
        self.select(steps[0])
        self.tick()

    # -------------------------------------------------- widgets in the urban-scout style

    def style(self):
        s = ttk.Style()
        s.theme_use('clam')
        s.configure('.', background=C.surface, foreground=C.text, fieldbackground=C.surface,
                    bordercolor=C.border, lightcolor=C.border, darkcolor=C.border, font=(FONT, 10))
        s.configure('Treeview', background=C.surface, fieldbackground=C.surface, foreground=C.text,
                    rowheight=24, borderwidth=0)
        s.map('Treeview', background=[('selected', C.alt)], foreground=[('selected', C.text)])
        s.configure('Treeview.Heading', background=C.surface, foreground=C.muted, relief='flat',
                    font=(FONT, 10, 'bold'))
        s.map('Treeview.Heading', background=[('active', C.alt)])
        s.configure('TEntry', foreground=C.text, fieldbackground=C.surface, insertcolor=C.text, padding=5)
        s.map('TEntry', bordercolor=[('focus', C.primary), ('hover', C.primary)])
        s.configure('Vertical.TScrollbar', background=C.border, troughcolor=C.surface, arrowsize=0,
                    borderwidth=0, gripcount=0)

    def panel(self, parent, **kw):
        """A box: surface colour, 1 px border (the rounded boxes of urban-scout, square in tk)."""
        return tk.Frame(parent, bg=C.surface, highlightthickness=1, highlightbackground=C.border,
                        highlightcolor=C.border, **kw)

    def button(self, parent, text, command, kind='primary', **kw):
        """kind: primary (bronze, filled), secondary (surface, border), quiet (text only, like the
        side panel tabs)."""
        b = tk.Button(parent, text=text, command=command, relief='flat', bd=0, cursor='hand2',
                      padx=14, pady=6, font=(FONT, 10, 'bold' if kind == 'primary' else 'normal'),
                      highlightthickness=1 if kind == 'secondary' else 0, takefocus=0, **kw)
        b.kind = kind
        self.paint(b)
        b.bind('<Enter>', lambda e: self.paint(b, hover=True))
        b.bind('<Leave>', lambda e: self.paint(b))
        return b

    def paint(self, b, hover=False, selected=False):
        on = str(b['state']) != 'disabled'
        if b.kind == 'primary':
            bg = (C.primary_hover if hover else C.primary) if on else C.alt
            b.configure(bg=bg, fg=C.on_primary, activebackground=C.primary_hover, activeforeground=C.on_primary,
                        disabledforeground=C.muted)
        elif b.kind == 'secondary':
            b.configure(bg=C.alt if hover and on else C.surface, fg=C.text, activebackground=C.alt,
                        activeforeground=C.text, highlightbackground=C.border, disabledforeground=C.border)
        else:
            sel = getattr(b, 'selected', False)
            b.configure(bg=C.alt if (hover and on) or sel else C.surface, fg=C.text if sel or hover else C.muted,
                        activebackground=C.alt, activeforeground=C.text, disabledforeground=C.border)

    def enable(self, b, on, text=None):
        b.configure(state='normal' if on else 'disabled', **({'text': text} if text else {}))
        self.paint(b)

    # -------------------------------------------------- layout

    def build(self):
        r = self.root
        # STOP: the whole width, reacts on the press (not the release)
        self.stop_bar = tk.Label(r, text='STOP   (Space / Esc)', bg=STOP_RED, fg='white', cursor='hand2',
                                 font=(FONT, 26, 'bold'), pady=10)
        self.stop_bar.pack(side='top', fill='x', padx=8, pady=(8, 0))
        self.stop_bar.bind('<ButtonPress-1>', lambda e: self.stop('STOP button'))

        bar = self.panel(r)
        bar.pack(side='top', fill='x', padx=8, pady=8)
        self.status_icon = tk.Label(bar, text='', bg=C.surface, font=(FONT, 14, 'bold'), padx=10)
        self.status_icon.pack(side='left')
        self.status = tk.Label(bar, text='', bg=C.surface, fg=C.text, anchor='w', font=(FONT, 11), pady=8)
        self.status.pack(side='left', fill='x', expand=True)
        self.release_btn = self.button(bar, 'Release e-stop', self.release, 'secondary')
        self.release_btn.pack(side='right', padx=8, pady=6)

        body = tk.PanedWindow(r, orient='horizontal', bg=C.bg, sashwidth=8, bd=0, sashrelief='flat')
        body.pack(side='top', fill='both', expand=True, padx=8, pady=(0, 8))

        # left side panel: the steps and the selected step
        left = self.panel(body)
        body.add(left, minsize=380, width=440)
        head = tk.Frame(left, bg=C.surface)
        head.pack(fill='x', padx=6, pady=6)
        tk.Label(head, text='Tests', bg=C.alt, fg=C.text, font=(FONT, 10, 'bold'), padx=12, pady=4).pack(side='left')
        self.all_btn = self.button(head, 'Run all', self.start_all, 'secondary')
        self.all_btn.pack(side='right')
        tk.Frame(left, bg=C.border, height=1).pack(fill='x')
        self.step_rows = {}
        rows = tk.Frame(left, bg=C.surface)
        rows.pack(fill='x', padx=6, pady=6)
        for step in self.steps:
            row = tk.Frame(rows, bg=C.surface, cursor='hand2')
            row.pack(fill='x', pady=1)
            icon = tk.Label(row, text='○', bg=C.surface, fg=C.muted, width=2, font=(FONT, 12, 'bold'))
            icon.pack(side='left', padx=(4, 0), pady=3)
            title = tk.Label(row, text=step.title, bg=C.surface, fg=C.text, anchor='w', font=(FONT, 10))
            title.pack(side='left', fill='x', expand=True)
            word = tk.Label(row, text='waiting', bg=C.surface, fg=C.muted, font=(FONT, 9))
            word.pack(side='right', padx=8)
            for wdg in (row, icon, title, word):
                wdg.bind('<Button-1>', lambda e, s=step: self.select(s))
            self.step_rows[step.key] = (row, icon, title, word)
        tk.Frame(left, bg=C.border, height=1).pack(fill='x')

        card_f = tk.Frame(left, bg=C.surface, padx=14, pady=12)
        card_f.pack(fill='both', expand=True)
        self.card_title = tk.Label(card_f, bg=C.surface, fg=C.text, anchor='w', font=(FONT, 13, 'bold'))
        self.card_title.pack(fill='x')
        self.card_setup = tk.Label(card_f, bg=C.surface, fg=C.text, anchor='nw', justify='left', wraplength=400,
                                   font=(FONT, 10))
        self.card_setup.pack(fill='x', pady=(6, 10))
        self.param_frame = tk.Frame(card_f, bg=C.surface)
        self.param_frame.pack(fill='x')
        self.ask_label = tk.Label(card_f, bg=C.surface, fg=C.warn, anchor='w', justify='left', wraplength=400,
                                  font=(FONT, 10, 'bold'))
        self.ask_label.pack(fill='x', pady=6)
        buttons = tk.Frame(card_f, bg=C.surface)
        buttons.pack(fill='x', pady=4)
        self.start_btn = self.button(buttons, 'Start this test', self.start_step)
        self.start_btn.pack(side='left')
        self.cont_btn = self.button(buttons, 'Continue', self.link.cont.set, 'secondary', state='disabled')
        self.cont_btn.pack(side='left', padx=8)
        self.skip_btn = self.button(buttons, 'Skip', self.skip_step, 'quiet')
        self.skip_btn.pack(side='left')
        self.verdict_box = tk.Text(card_f, bg=C.alt, fg=C.text, relief='flat', height=10, wrap='word',
                                   font=(FONT, 10), highlightthickness=0, padx=10, pady=8)
        self.verdict_box.pack(fill='both', expand=True, pady=(10, 0))
        for status in (True, False, None):
            self.verdict_box.tag_configure(str(status), foreground=icon_of(status)[1], font=(FONT, 10, 'bold'))
        self.verdict_box.configure(state='disabled')

        # middle: the live view (like the map in urban-scout) with the log under it
        mid = tk.PanedWindow(body, orient='vertical', bg=C.bg, sashwidth=8, bd=0)
        body.add(mid, minsize=380, width=560)
        live_box = self.panel(mid)
        mid.add(live_box, minsize=260, height=600)
        self.live = tk.Canvas(live_box, bg=C.bg, highlightthickness=0)
        self.live.pack(fill='both', expand=True)
        self.live.bind('<MouseWheel>', lambda e: self.set_zoom(1.15 if e.delta > 0 else 1 / 1.15))
        self.live.bind('<Button-4>', lambda e: self.set_zoom(1.15))
        self.live.bind('<Button-5>', lambda e: self.set_zoom(1 / 1.15))
        log_box = self.panel(mid)
        mid.add(log_box, minsize=120)
        tk.Label(log_box, text='Robot log', bg=C.surface, fg=C.muted, anchor='w', font=(FONT, 9, 'bold'),
                 padx=10, pady=4).pack(fill='x')
        self.log = tk.Text(log_box, bg=C.log, fg=C.muted, relief='flat', wrap='none', font=(MONO, 9),
                           highlightthickness=0, padx=8, pady=4)
        scroll = ttk.Scrollbar(log_box, command=self.log.yview)
        self.log.configure(yscrollcommand=scroll.set)
        scroll.pack(side='right', fill='y')
        self.log.pack(side='left', fill='both', expand=True)
        self.log.tag_configure('err', foreground=C.bad)
        self.log.tag_configure('warn', foreground=C.warn)
        self.log.tag_configure('me', foreground=C.text)
        self.log.configure(state='disabled')

        # right side panel: tabs (quiet text buttons) over the charts and the table
        right = self.panel(body)
        body.add(right, minsize=380, width=540)
        tabs = tk.Frame(right, bg=C.surface)
        tabs.pack(fill='x', padx=6, pady=6)
        tk.Frame(right, bg=C.border, height=1).pack(fill='x')
        self.tab_body = tk.Frame(right, bg=C.surface)
        self.tab_body.pack(fill='both', expand=True)
        self.tab_buttons, self.tab_pages = {}, {}
        self.charts = {}
        for key, name in (('safety', 'Safety stop'), ('nav', 'Goals'), ('return', 'Returns'),
                          ('obstacles', 'Obstacles'), ('keepup', 'Keep up')):
            c = tk.Canvas(self.tab_body, bg=C.surface, highlightthickness=0)
            c.bind('<Configure>', lambda e: self.draw_charts())
            self.charts[key] = c
            self.add_tab(tabs, key, name, c)
        table = tk.Frame(self.tab_body, bg=C.surface)
        self.table = ttk.Treeview(table, columns=('time', 'test', 'values'), show='headings')
        for col, width in (('time', 70), ('test', 80), ('values', 420)):
            self.table.heading(col, text=col)
            self.table.column(col, width=width, anchor='w', stretch=col == 'values')
        self.table.pack(fill='both', expand=True, padx=6, pady=6)
        self.add_tab(tabs, 'table', 'Table', table)
        self.show_tab('safety')

    def add_tab(self, bar, key, name, page):
        b = self.button(bar, name, lambda: self.show_tab(key), 'quiet')
        b.configure(padx=10, pady=4)
        b.pack(side='left', padx=1)
        self.tab_buttons[key], self.tab_pages[key] = b, page

    def show_tab(self, key):
        for k, page in self.tab_pages.items():
            page.pack_forget()
            self.tab_buttons[k].selected = k == key
            self.paint(self.tab_buttons[k])
        self.tab_pages[key].pack(fill='both', expand=True)
        self.root.after(50, self.draw_charts)

    def build_stop_window(self):
        """A small STOP that stays above every window: no title bar, so it cannot be closed or
        minimised; dragged by its strip."""
        w = self.stop_win = tk.Toplevel(self.root)
        w.overrideredirect(True)
        w.attributes('-topmost', True)
        w.configure(bg=STOP_RED)
        grip = tk.Label(w, text='⠿ drag  ·  LIMO STOP', bg=C.surface, fg=C.text, font=(FONT, 9), cursor='fleur')
        grip.pack(fill='x')
        self.mini_stop = tk.Label(w, text='STOP', bg=STOP_RED, fg='white', font=(FONT, 32, 'bold'),
                                  width=6, pady=8, cursor='hand2')
        self.mini_stop.pack(fill='both', expand=True)
        self.mini_stop.bind('<ButtonPress-1>', lambda e: self.stop('floating STOP'))
        sw = w.winfo_screenwidth()
        w.geometry(f'+{sw - 260}+{40}')

        def press(e):
            self._drag = (e.x_root - w.winfo_x(), e.y_root - w.winfo_y())

        def move(e):
            w.geometry(f'+{e.x_root - self._drag[0]}+{e.y_root - self._drag[1]}')
        grip.bind('<ButtonPress-1>', press)
        grip.bind('<B1-Motion>', move)

    # -------------------------------------------------- dialogs (the window does not tick meanwhile)

    def ask_yes(self, *args, **kw):
        self.link.modal = True
        try:
            return messagebox.askyesno(*args, **kw)
        finally:
            self.link.gui_beat = time.monotonic()
            self.link.modal = False

    def show_error(self, *args, **kw):
        self.link.modal = True
        try:
            return messagebox.showerror(*args, **kw)
        finally:
            self.link.gui_beat = time.monotonic()
            self.link.modal = False

    # -------------------------------------------------- STOP and release

    def stop(self, reason):
        self.run_all = False
        self.link.stop(reason)
        self.show_stop('STOPPING ...', STOP_DARK)
        self.add_log(f'STOP ({reason}): sending e-stop and halting every task', 'err')
        return 'break'

    def show_stop(self, text, colour):
        self.stop_bar.configure(text=text, bg=colour)
        self.mini_stop.configure(bg=colour)

    def release(self):
        if not self.link.state.get('estop'):
            return
        if not self.ask_yes('Release the e-stop?', 'The robot can move again (gamepad, tests).\n'
                                   'Is the area clear?', icon='warning', parent=self.root):
            return
        threading.Thread(target=self._release, daemon=True).start()

    def _release(self):
        try:
            self.link.robot.call('estop', on=False)
        except (OSError, RuntimeError) as e:
            self.link.post('note', f'release failed: {e}')

    # -------------------------------------------------- steps

    def select(self, step):
        self.selected = step
        self.card_title.configure(text=step.title)
        self.card_setup.configure(text=step.setup)
        for w in self.param_frame.winfo_children():
            w.destroy()
        self.entries = {}
        for i, (key, default) in enumerate(step.params.items()):
            tk.Label(self.param_frame, text=key, bg=C.surface, fg=C.muted, font=(FONT, 10)).grid(
                row=i, column=0, sticky='w', padx=(0, 10))
            e = ttk.Entry(self.param_frame, width=28)
            e.insert(0, default)
            e.grid(row=i, column=1, sticky='w', pady=3)
            self.entries[key] = e
        self.show_verdicts()
        self.refresh_buttons()

    def busy(self):
        return self.runner_thread is not None and self.runner_thread.is_alive()

    def refresh_buttons(self):
        busy = self.busy()
        self.enable(self.start_btn, not busy,
                    'Run again' if self.selected.status not in ('waiting', 'skipped') else 'Start this test')
        self.enable(self.skip_btn, not busy)
        self.enable(self.all_btn, not busy and self.link.sets_scenes)

    def start_step(self, step=None, ask=True):
        step = step or self.selected
        if step is self.selected:
            values = {k: e.get().strip() for k, e in self.entries.items()}
        else:
            values = dict(step.params)
        bad = [k for k, v in values.items() if not PARAM.match(v)]
        if bad:
            self.show_error('Check the values', f'{", ".join(bad)}: letters, digits and _ . , / - only, '
                                 'no spaces', parent=self.root)
            return
        step.params.update(values)
        if self.link.state.get('estop') and step.drives:
            if ask and not self.ask_yes('The e-stop is on', 'Release the e-stop and start? The robot will drive.',
                                        icon='warning', parent=self.root):
                return
            try:
                self.link.robot.call('estop', on=False)
            except (OSError, RuntimeError) as e:
                self.show_error('Could not release', str(e), parent=self.root)
                return
        elif ask and step.drives and not self.link.sets_scenes and not self.ask_yes(
                f'Start: {step.title}', 'The robot will drive.\nIs the area set up and clear, and can you '
                'see the robot?\n\nSTOP: Space, Esc or the red buttons.', icon='warning', parent=self.root):
            return
        self.show_stop('STOP   (Space / Esc)', STOP_RED)
        runner = Runner(self.link, step, values)
        self.runner_thread = threading.Thread(target=runner.run, daemon=True)
        self.runner_thread.start()
        self.refresh_buttons()

    def start_all(self):
        """Every step that has not passed yet, one after another (only when the connector sets the
        scenes itself: nobody has to set up anything between the steps)."""
        if not self.link.sets_scenes or self.busy():
            return
        todo = [s for s in self.steps if s.status not in ('passed', 'done')]
        if not todo:
            return
        self.run_all = True
        self.select(todo[0])
        self.start_step(todo[0], ask=False)

    def skip_step(self):
        self.selected.status = 'skipped'
        self.update_step(self.selected)
        self.next_step(self.selected)

    def next_step(self, step):
        i = self.steps.index(step)
        if i + 1 < len(self.steps):
            self.select(self.steps[i + 1])
        self.write_summary()

    def update_step(self, step):
        row, icon, title, word = self.step_rows[step.key]
        symbol, colour = step_icon(step.status)
        icon.configure(text=symbol, fg=colour)
        word.configure(text=step.status)
        self.show_verdicts()
        self.refresh_buttons()

    def show_verdicts(self):
        box = self.verdict_box
        box.configure(state='normal')
        box.delete('1.0', 'end')
        for text, ok in self.selected.verdicts:
            box.insert('end', f'{icon_of(ok)[0]} ', str(ok))
            box.insert('end', text + '\n')
        box.configure(state='disabled')
        for s in self.steps:
            row, icon, title, word = self.step_rows[s.key]
            bg = C.alt if s is self.selected else C.surface
            for wdg in (row, icon, title, word):
                wdg.configure(bg=bg)
            title.configure(font=(FONT, 10, 'bold' if s is self.selected else 'normal'))

    def write_summary(self):
        lines = [f'LIMO tests on {self.link.name} ({self.link.robot.url}), {datetime.now():%Y-%m-%d %H:%M}', '']
        for s in self.steps:
            lines.append(f'{s.title}: {s.status}  {json.dumps(s.params) if s.params else ""}')
            lines += [f'   {icon_of(ok)[0]} {text}' for text, ok in s.verdicts]
        self.link.save('summary.txt', '\n'.join(lines) + '\n', mode='w')

    # -------------------------------------------------- log, charts, live view

    def add_log(self, text, tag=None):
        self.log.configure(state='normal')
        self.log.insert('end', text + '\n', tag or ())
        if int(self.log.index('end-1c').split('.')[0]) > 3000:
            self.log.delete('1.0', '500.0')
        self.log.see('end')
        self.log.configure(state='disabled')

    def show_line(self, line):
        m = run_irl.ROS_LINE.search(line)
        if m and (m[1] == 'DEBUG' or not any(k in m[2] for k in run_irl.INFO_FROM)):
            return
        if '[launch]' in line and '[INFO]' in line:
            return
        tag = 'err' if ('ERROR' in line or 'FATAL' in line or '[watchdog]' in line) else ('warn' if 'WARN' in line else None)
        self.add_log(line, tag)

    def draw_charts(self):
        with self.link.lock:
            results = list(self.link.results)
        verdicts = {s.key: s.verdicts for s in self.steps}

        def step_verdict(key, word):
            v = [x for x in verdicts.get(key, []) if word in x[0]]
            return v[-1] if v else None

        safety = [r for r in results if r.get('test') == 'safety']
        speeds = sorted({r['speed'] for r in safety})
        dot_chart(self.charts['safety'], 'Stop gap in front of the obstacle', 'stop gap (m)',
                  [(f'{r["speed"]} m/s', r['stop_gap_m'], 0,
                    f'{r["speed"]} m/s, run {r["run"]}: stopped {r["stop_gap_m"]:.3f} m before it '
                    f'(drove {r["travelled_m"]:.2f} m)', True) for r in safety],
                  [f'{v} m/s' for v in speeds], ['stop gap'], limit=0.10, limit_label='PASS line: at least 0.10 m',
                  verdict=step_verdict('safety', 'test_safety'))

        nav = [r for r in results if r.get('test') == 'nav' and r.get('pos_err_m') is not None
               and not math.isnan(r['pos_err_m'])]
        nav_speeds = sorted({r['speed'] for r in nav}, reverse=True)[:3]
        goals = sorted({r['goal'] for r in nav})
        dot_chart(self.charts['nav'], 'Position error at each goal (map)', 'error (m)',
                  [(f'goal {r["goal"]}', r['pos_err_m'], nav_speeds.index(r['speed']),
                    f'goal {r["goal"]} at {r["speed"]} m/s: {"reached" if r["reached"] else "NOT reached"}, '
                    f'off by {r["pos_err_m"]:.3f} m and {r["yaw_err_deg"]}°, {r["time_s"]} s', bool(r['reached']))
                   for r in nav if r['speed'] in nav_speeds],
                  [f'goal {g}' for g in goals], [f'{v} m/s' for v in nav_speeds],
                  limit=0.08, limit_label='Nav2 goal tolerance 0.08 m  (hollow = not reached)',
                  verdict=step_verdict('nav', 'test_nav'))

        ret = [r for r in results if r.get('test') == 'return' and r.get('pos_err_m') is not None
               and not math.isnan(r['pos_err_m'])]
        dot_chart(self.charts['return'], 'Back at the start: position error', 'error (m)',
                  [(f'{r["run"]}', r['pos_err_m'], 0,
                    f'run {r["run"]}: {"back" if r["reached"] else "NOT back"}, off by {r["pos_err_m"]:.3f} m, '
                    f'{r["time_s"]} s', bool(r['reached'])) for r in ret],
                  [f'{r["run"]}' for r in ret], ['return'], limit=0.08,
                  limit_label='Nav2 goal tolerance 0.08 m  (hollow = not back)',
                  verdict=step_verdict('nav', 'test_return'))

        obs = [r for r in results if r.get('test') == 'obstacles' and r.get('time_s') is not None]
        names = {'box': 'around the box', 'gone': 'back, box gone', 'low': 'past the low board',
                 'low_back': 'back past it'}

        def obs_tip(r):
            extra = {'box': f'box {"seen" if r.get("seen") else "NOT seen"} (cost {r.get("cost")})',
                     'gone': f'cost at the spot {r.get("cost_before")} -> {r.get("cost_after")}: '
                             f'{"cleared" if r.get("cleared") else "NOT cleared"}',
                     'low': f'{r.get("bumps")} bump(s) marked', 'low_back': f'{r.get("bumps")} bump(s) in all'}
            return f'{names.get(r["part"], r["part"])}: {"reached" if r["reached"] else "NOT reached"} ' \
                   f'after {r["time_s"]} s; {extra.get(r["part"], "")}'
        dot_chart(self.charts['obstacles'], 'Moving objects and low walls: time to the goal', 'time (s)',
                  [(names.get(r['part'], r['part']), r['time_s'], 0, obs_tip(r),
                    bool(r['reached']) and r.get('seen', True) is not False and r.get('cleared', True) is not False
                    and (r['part'] != 'low' or r.get('bumps', 0) >= 1)) for r in obs],
                  [n for k, n in names.items() if any(r['part'] == k for r in obs)], ['time'],
                  verdict=step_verdict('obstacles', 'test_obstacles'),
                  empty='no results yet  (hollow dot = that part failed; hover a dot for the details)')

        keep = [r for r in results if r.get('test') == 'keepup' and r.get('stop_time_s') is not None]
        dot_chart(self.charts['keepup'], 'Time until the robot stopped for the user', 'time (s)',
                  [(f'#{i}', r['stop_time_s'], 0,
                    f'fall-back {i}: stopped after {r["stop_time_s"]} s, resumed {r["resume_time_s"]} s '
                    'after you caught up', True) for i, r in enumerate(keep, 1)],
                  [f'#{i}' for i in range(1, len(keep) + 1)], ['stop time'], limit=2.0,
                  limit_label='PASS line: within 2 s', verdict=step_verdict('keepup', 'test_keepup'))

    def add_result(self, r):
        values = ', '.join(f'{k} {v}' for k, v in r.items() if k not in ('test', 'time'))
        self.table.insert('', 'end', values=(r.get('time', ''), r.get('test', ''), values))
        self.table.yview_moveto(1.0)
        self.draw_charts()

    def set_zoom(self, factor):
        self.zoom = min(400.0, max(10.0, self.zoom * factor))

    def draw_live(self):
        c = self.live
        c.delete('all')
        w, h = c.winfo_width(), c.winfo_height()
        with self.link.lock:
            odom, scan, trail = self.link.odom, self.link.scan, list(self.link.trail)
        title = [('Live view', C.text, True), ('LiDAR and path, odom frame', C.muted, False)]
        if odom is None:
            c.create_text(w / 2, h / 2, text='no /odom yet', fill=C.muted, font=(FONT, 11))
            card(c, 12, 12, title)
            return
        ox, oy, yaw = odom['x'], odom['y'], odom['yaw']
        cx, cy, k = w / 2, h / 2 + 10, self.zoom

        def px(x, y):                            # odom (m) -> screen, the robot in the middle, x up
            return cx - (y - oy) * k, cy - (x - ox) * k
        step = 1.0 if k >= 30 else 5.0           # hairline grid every metre (5 m zoomed out)
        span = max(w, h) / k / 2 + step
        gx = math.floor((ox - span) / step) * step
        while gx < ox + span:
            c.create_line(*px(gx, oy - span), *px(gx, oy + span), fill=C.border)
            gx += step
        gy = math.floor((oy - span) / step) * step
        while gy < oy + span:
            c.create_line(*px(ox - span, gy), *px(ox + span, gy), fill=C.border)
            gy += step
        if len(trail) > 1:
            c.create_line(*[v for p in trail for v in px(*p)], fill=C.muted, width=2)
        if scan:
            a, inc = scan['angle_min'], scan['angle_increment']
            lx, ly = ox + LASER_X * math.cos(yaw), oy + LASER_X * math.sin(yaw)
            for i, r in enumerate(scan['ranges']):
                if r is None:
                    continue
                t = yaw + a + i * inc
                x, y = px(lx + r * math.cos(t), ly + r * math.sin(t))
                c.create_rectangle(x - 1.5, y - 1.5, x + 1.5, y + 1.5, fill=C.series[0], outline='')
        corners = [(FRONT, HALF_WIDTH), (FRONT, -HALF_WIDTH), (-FRONT, -HALF_WIDTH), (-FRONT, HALF_WIDTH)]
        pts = [v for fx, fy in corners for v in px(ox + fx * math.cos(yaw) - fy * math.sin(yaw),
                                                    oy + fx * math.sin(yaw) + fy * math.cos(yaw))]
        c.create_polygon(*pts, fill=C.primary, outline=C.surface, width=2)
        c.create_line(*px(ox, oy), *px(ox + 0.3 * math.cos(yaw), oy + 0.3 * math.sin(yaw)),
                      fill=C.text, width=2, arrow='last')
        # floating cards last, so the data never covers them
        card(c, 12, 12, title)
        card(c, w - 12, 12, [('dot', C.series[0], 'LiDAR returns'), ('line', C.muted, 'path driven'),
                             ('dot', C.primary, 'the robot')], anchor='ne')
        card(c, 12, h - 12, [(f'x {ox:.2f}   y {oy:.2f}   heading {math.degrees(yaw):.0f}°', C.text, False),
                             (f'{odom["linear"]:.2f} m/s   {odom["angular"]:.2f} rad/s   grid {step:g} m   '
                              'wheel: zoom', C.muted, False)], anchor='sw')

    # -------------------------------------------------- the GUI loop

    def tick(self):
        self.link.gui_beat = time.monotonic()
        if self.sigint:
            self.sigint = False
            self.stop('Ctrl+C')
            self.root.after(800, self.quit)
        try:
            while True:
                kind, data = self.link.events.get_nowait()
                self.handle(kind, data)
        except queue.Empty:
            pass
        self.update_status()
        if not hasattr(self, '_live_at') or time.monotonic() - self._live_at > 0.2:
            self._live_at = time.monotonic()
            self.draw_live()
        if not hasattr(self, '_top_at') or time.monotonic() - self._top_at > 1.0:
            self._top_at = time.monotonic()
            self.stop_win.attributes('-topmost', True)       # some programs take "topmost" away
            self.stop_win.deiconify()
            self.stop_win.lift()
        self.root.after(100, self.tick)

    def handle(self, kind, data):
        if kind == 'line':
            self.show_line(data)
        elif kind == 'result':
            if data.get('test') != 'mission':
                self.add_result(data)
            else:
                self.table.insert('', 'end', values=(f'{datetime.now():%H:%M:%S}', 'mission',
                                                     f'{data["target"]}: {data["final"]} (expected {data["expected"]})'))
        elif kind == 'note':
            self.add_log(f'-- {data}', 'me')
        elif kind == 'verdict':
            step, text, ok = data
            self.add_log(f'{icon_of(ok)[0]} {step.title}: {text}', 'me' if ok else ('err' if ok is False else 'warn'))
            if step is self.selected:
                self.show_verdicts()
            self.draw_charts()
        elif kind == 'step':
            self.update_step(data)
        elif kind == 'step_end':
            self.add_log(f'-- {data.title}: {data.status}', 'me')
            self.write_summary()
            if data.status in ('passed', 'done', 'failed', 'error'):
                self.next_step(data)
            if self.run_all:
                self.root.after(2000, lambda: self.continue_all(data))
            self.refresh_buttons()
        elif kind == 'ask':
            self.ask_label.configure(text=f'⚠ {data}' if data else '')
            self.enable(self.cont_btn, bool(data))
        elif kind == 'stopping':
            self.run_all = False         # whoever stopped (button, Ctrl+C, frozen window): Run all ends
            self.refresh_buttons()
        elif kind == 'stopped':
            self.run_all = False
            self.show_stop('STOPPED: e-stop on   (Release e-stop to drive again)', STOP_DARK)
            self.add_log('STOPPED: e-stop on, goals cancelled' + (f', halted {", ".join(data)}' if data else ''), 'err')
        elif kind == 'stop_failed':
            self.show_stop('COULD NOT REACH THE ROBOT: gamepad B or the power switch!', STOP_RED)
            self.add_log(f'STOP did not get through ({data}): use the gamepad (B) or the power switch!', 'err')
        elif kind == 'lost':
            self.add_log(f'LOST THE ROBOT ({data}): its watchdog e-stops and halts the tasks within 3 s', 'err')
        elif kind == 'back':
            self.add_log('robot reachable again', 'me')

    def continue_all(self, finished):
        if not self.run_all or self.busy():
            return
        if finished.status == 'stopped':
            self.run_all = False
            return
        later = self.steps[self.steps.index(finished) + 1:]
        todo = [s for s in later if s.status not in ('passed', 'done')]
        if not todo:
            self.run_all = False
            self.add_log('-- Run all: every step has run', 'me')
            return
        self.select(todo[0])
        self.start_step(todo[0], ask=False)

    def update_status(self):
        s, link = self.link.state, self.link
        if not link.reachable:
            icon, text, colour = '⚠', 'NO CONTACT with the robot: its watchdog stops it within 3 s', C.warn
        elif s.get('estop'):
            icon, text, colour = '■', 'E-STOP ON: nothing can drive', C.bad
        else:
            icon, text, colour = '●', 'e-stop off: the robot can drive', C.good
        running = [n for n, st in s.get('jobs', {}).items() if st in ('running', 'stopping')]
        base = 'base data ok' if s.get('connected') else 'NO data from the base'
        self.status_icon.configure(text=icon, fg=colour)
        self.status.configure(text=f'{text}     ·     running: {", ".join(running) or "-"}     ·     {base}')
        if str(self.release_btn['state']) != ('normal' if s.get('estop') else 'disabled'):
            self.enable(self.release_btn, bool(s.get('estop')))
        if self.last_estop and s.get('estop') is False:      # released (here, on the phone or gamepad)
            self.show_stop('STOP   (Space / Esc)', STOP_RED)
        if s:
            self.last_estop = s.get('estop')

    def close(self):
        """Closing the window stops whatever runs (a test can be halfway), then quits."""
        running_tasks = [n for n, st in self.link.state.get('jobs', {}).items()
                         if st == 'running' and self.link.kinds.get(n) == 'task']
        if self.busy() or running_tasks:
            self.stop('window closed')
            self.root.after(1500, self.quit)
        else:
            self.quit()

    def quit(self):
        self.write_summary()
        self.link.done.set()
        self.root.destroy()


# ---------------------------------------------------------------------- main

def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--url', default=os.environ.get('LIMO_URL'), help='robot address, skips the search (env LIMO_URL)')
    parser.add_argument('--token', help='access token (env LIMO_TOKEN; asked when missing)')
    parser.add_argument('--sim', action='store_true',
                        help=f'the simulation (run_sim.sh connect): --url {SIM_URL} --token {SIM_TOKEN}')
    parser.add_argument('--only', nargs='+', choices=[s.key for s in plan()], help='only these steps')
    parser.add_argument('--theme', choices=['light', 'dark'], help='default: like the system')
    args = parser.parse_args()
    if tk is None:
        print('tkinter is missing: on Ubuntu sudo apt install python3-tk; on Windows use Python from python.org')
        return 1
    if args.sim:
        args.url = args.url or SIM_URL
        args.token = args.token or os.environ.get('LIMO_TOKEN') or SIM_TOKEN
    C.__dict__.update(THEMES[args.theme or system_theme()])

    with run_irl.Keys() as keys:
        if args.url:
            url = args.url if '://' in args.url else f'http://{args.url}'
            info = run_irl.Robot(url).health()
            if not info:
                print(f'no LIMO connector answers at {url}' +
                      ('  (start the simulation first: scripts/run_sim.sh connect, in WSL)' if args.sim else ''))
                return 1
        else:
            url, info = run_irl.choose_robot(keys)
            if url is None:
                return 0
        robot = run_irl.Robot(url)
        if not run_irl.get_token(robot, info, args.token, keys):
            return 1
    if not args.sim:
        run_irl.remember(url)
    try:
        kinds = {j['name']: j['kind'] for j in robot.call('jobs')}
    except RuntimeError as e:
        print(f'this connector has no jobs ({e}): start the robot container (source/limo_docker) '
              'or scripts/run_sim.sh connect')
        return 1
    steps = [s for s in plan() if not args.only or s.key in args.only]
    needed = {a[1] for s in steps for a in s.actions if a[0] in ('start', 'task', 'wait')}
    missing = needed - set(kinds)
    if missing:
        print(f'the connector has no job {", ".join(sorted(missing))}: update it (robot: git pull && bash setup.sh)')

    name = info.get('name', 'limo')
    out_dir = os.path.join(HERE, 'results', f'{re.sub(r"[^A-Za-z0-9_-]", "_", name)}_{datetime.now():%Y%m%d_%H%M%S}')
    link = Link(robot, name, out_dir)
    link.kinds = kinds
    if os.name == 'nt':
        try:
            import ctypes
            ctypes.windll.shcore.SetProcessDpiAwareness(1)     # sharp text on scaled screens
        except (AttributeError, OSError):
            pass
    root = tk.Tk()
    App(root, link, steps)
    link.start()
    print(f'test window open; results go to {out_dir}')
    try:
        root.mainloop()
    finally:
        link.done.set()
    print(f'results: {out_dir}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
