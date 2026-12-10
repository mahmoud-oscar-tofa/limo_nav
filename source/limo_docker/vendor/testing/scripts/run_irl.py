#!/usr/bin/env python3
"""Run the tests and missions on the real LIMO from a laptop, with a STOP key that always works.

Finds the robots on the network that run the robot container (source/limo_docker: limo_server with
jobs), lets you pick one, then starts and stops jobs on it (safety, mapping, localization, tests,
missions) and shows their output live, with the robot's state.

  python3 scripts/run_irl.py                 find robots, pick one, control it
  python3 scripts/run_irl.py --url http://<robot>:8000
  python3 scripts/run_irl.py --list          only list the robots found
  python3 scripts/run_irl.py --stop          e-stop every robot found (or --url) and halt its tasks

Keys while connected:
  SPACE, s, Enter or Esc   STOP: e-stop on (nothing can drive), Nav2 goals and the mission cancelled,
                           every test / mission halted. Ctrl+C does the same.
  r                        release the e-stop (asks first)
  1-9, a-...               start a job, or stop it when it runs (see the list: l)
  v                        all ROS log lines on / off
  q                        quit (halts the tasks; asks whether to stop the stack too)
If the laptop goes quiet for 3 s (crash, Wi-Fi), the robot stops its tasks and e-stops by itself.
Also a STOP button in any browser, e.g. a phone: http://<robot>:8000/stop

Token: --token, else env LIMO_TOKEN, else asked. Only the standard library: runs on Windows or Linux.
"""
import argparse
import getpass
import ipaddress
import json
import os
import re
import socket
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request

DISCOVERY_PORT = 8001
PROBE = b'limo?'
RECENT_FILE = os.path.join(os.path.expanduser('~'), '.limo_irl.json')
STOP_KEYS = {' ', 's', 'S', '\r', '\n', '\x1b', '\x03'}
RESERVED = set('srqlv?')                # job keys skip these letters
JOB_KEYS = [k for k in '123456789abcdefghijkmnoptuwxyz' if k not in RESERVED]
# ROS INFO lines from these nodes are shown; other INFO lines only with v (like live_log.py)
INFO_FROM = ('mission', 'search', 'explore', 'gyro_odom', 'activate', 'adapter', 'vln', 'nav_goals', 'keep_up',
             'safety_stop', 'save_map', 'intervention', 'live_map', 'bump_guard', 'obstacles')
ROS_LINE = re.compile(r'\[(DEBUG|INFO)\] \[[\d.]+\] \[([^\]]*)\]')

if os.name == 'nt':
    os.system('')                       # Windows console: turn on ANSI colours
COLOUR = sys.stdout.isatty()


def red(text):
    return f'\033[1;97;41m{text}\033[0m' if COLOUR else text


def yellow(text):
    return f'\033[1;33m{text}\033[0m' if COLOUR else text


def green(text):
    return f'\033[1;32m{text}\033[0m' if COLOUR else text


# ---------------------------------------------------------------------- talking to a robot

# Calls the server answers at once: how long they take is the link's round trip (ping), not work
QUICK = {'monitor', 'live', 'drive', 'stop', 'estop', 'pause', 'pose', 'odom', 'clearance', 'info'}


class Robot:
    def __init__(self, url, token=None):
        self.url = url.rstrip('/')
        self.token = token
        self.rtt = None          # s, smoothed round trip of the quick calls
        self.rtt_peak = None     # s, the slowest recent one (follows a spike at once, forgets it in ~10 s)

    def note_rtt(self, seconds):
        self.rtt = seconds if self.rtt is None else 0.8 * self.rtt + 0.2 * seconds
        self.rtt_peak = seconds if self.rtt_peak is None else max(seconds, 0.99 * self.rtt_peak)

    def patience(self, base):
        """A timeout for a call: base on a fast link, three times the recent slowest round trip on a
        slow one, so a slow but working link is not taken for a lost one."""
        return max(base, 3.0 * (self.rtt_peak or 0.0))

    def request(self, method, path, body=None, timeout=3.0):
        headers = {'Content-Type': 'application/json'}
        if self.token:
            headers['Authorization'] = f'Bearer {self.token}'
        data = json.dumps(body).encode() if body is not None else None
        req = urllib.request.Request(self.url + path, data=data, method=method, headers=headers)
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.loads(r.read() or b'null')

    def call(self, func, /, *, wait=3.0, **kwargs):
        """Call a server function; raises RuntimeError with the server's reason when it refuses.

        func is positional-only and the timeout is called wait, so that server params such as
        name or timeout can be passed as keywords."""
        try:
            start = time.monotonic()
            result = self.request('POST', f'/call/{func}', kwargs, wait)['result']
            if func in QUICK:
                self.note_rtt(time.monotonic() - start)
            return result
        except urllib.error.HTTPError as e:
            try:
                detail = json.loads(e.read())['detail']
            except (ValueError, KeyError, TypeError):
                detail = e.reason
            raise RuntimeError(f'{e.code}: {detail}') from None

    def health(self, timeout=1.0):
        try:
            return self.request('GET', '/health', timeout=timeout)
        except (OSError, ValueError):
            return None


# ---------------------------------------------------------------------- finding robots

def networks():
    """The laptop's IPv4 networks with their real masks (from ip / ipconfig / ifconfig), loopback left out."""
    found = set()
    try:
        if os.name == 'nt':
            out = subprocess.run(['ipconfig'], capture_output=True, text=True, timeout=5).stdout
            addr = None
            for line in out.splitlines():     # an address line, then its mask line; labels depend on the language
                m = re.search(r':\s*(\d+\.\d+\.\d+\.\d+)', line)
                if not m:
                    addr = None
                elif m[1].startswith('255.') and addr:
                    found.add(ipaddress.IPv4Interface(f'{addr}/{m[1]}'))
                    addr = None
                else:
                    addr = m[1]
        else:
            out = subprocess.run(['ip', '-o', '-4', 'addr', 'show'], capture_output=True, text=True, timeout=5).stdout
            found.update(ipaddress.IPv4Interface(a) for a in re.findall(r'inet (\d+\.\d+\.\d+\.\d+/\d+)', out))
    except (OSError, ValueError, subprocess.SubprocessError):
        pass
    if not found:                             # no tool: guess /24 around the addresses we have
        ips = set()
        try:
            ips.update(i[4][0] for i in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET))
        except OSError:
            pass
        found.update(ipaddress.IPv4Interface(f'{ip}/24') for ip in ips)
    return sorted((n for n in found if not n.ip.is_loopback and not n.ip.is_link_local), key=str)


def probe(targets, timeout=1.5):
    """Send 'limo?' to every target (UDP 8001); every limo_server answers with its name, port and state."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    if hasattr(socket, 'SIO_UDP_CONNRESET'):  # Windows: an unreachable host must not break recvfrom
        sock.ioctl(socket.SIO_UDP_CONNRESET, False)
    found = {}

    def collect(wait):
        end = time.monotonic() + wait
        while (left := end - time.monotonic()) > 0:
            sock.settimeout(left)
            try:
                data, (host, _) = sock.recvfrom(4096)
                info = json.loads(data)
            except socket.timeout:
                return
            except (OSError, ValueError):
                continue
            if isinstance(info, dict) and info.get('limo') == 1:
                found[f'http://{host}:{info.get("port", 8000)}'] = info

    try:
        for i, target in enumerate(targets):
            try:
                sock.sendto(PROBE, (str(target), DISCOVERY_PORT))
            except OSError:
                time.sleep(0.01)            # send buffer full: let it drain
            if i % 256 == 255:
                collect(0.005)              # paced, and answers are read while sending
        collect(timeout)
    finally:
        sock.close()
    return found


def discover():
    """Broadcast on every network the laptop is on. Some Wi-Fi (e.g. a university's) drops broadcasts:
    then scan() finds the robot."""
    return probe({'255.255.255.255'} | {str(n.network.broadcast_address) for n in networks()})


def scan():
    """Fallback when broadcasts are dropped: one small UDP probe to every address of the laptop's
    networks (up to /16 = 65 534 addresses, a few seconds)."""
    hosts = [h for n in networks() if n.network.prefixlen >= 16 for h in n.network.hosts()]
    return probe(hosts, timeout=2.0)


def load_recent():
    try:
        with open(RECENT_FILE, encoding='utf-8') as f:
            return [u for u in json.load(f).get('recent', []) if isinstance(u, str)]
    except (OSError, ValueError, AttributeError):
        return []


def remember(url):
    recent = [url] + [u for u in load_recent() if u != url]
    try:
        with open(RECENT_FILE, 'w', encoding='utf-8') as f:
            json.dump({'recent': recent[:5]}, f)
    except OSError:
        pass


def describe(info):
    parts = [info.get('backend', '?')]
    parts.append('base connected' if info.get('connected') else 'no base data')
    if info.get('estop'):
        parts.append('E-STOP ON')
    if not info.get('jobs', True):
        parts.append('no jobs (plain limo_server)')
    return ', '.join(parts)


def find_robots():
    """Discovered robots plus recently used ones that answer: {url: info}."""
    found = discover()
    for url in load_recent():
        if url not in found:
            info = Robot(url).health()
            if info and info.get('ok'):
                found[url] = {**info, 'recent': True}
    if not found:
        print('no answer to the broadcast (this network may drop them): scanning, ~20 s ...')
        found = scan()
        for url in found:                     # next time they are asked directly, no scan
            remember(url)
    return found


def choose_robot(keys):
    found = None
    while True:
        if found is None:
            print('looking for robots on the network ...')
            found = find_robots()
        urls = list(found)
        if urls:
            print('\nrobots:')
            for i, url in enumerate(urls, 1):
                info = found[url]
                tag = ' (used before)' if info.get('recent') else ''
                print(f'  {i}  {info.get("name", "?"):<16} {url:<28} {describe(info)}{tag}')
        else:
            print('\nno robot answered. Is the container running on it (docker compose ps)? Same Wi-Fi?')
        print('\n  number = connect   Enter = 1   f = look again   n = scan the local network   '
              'a = type an address   q = quit')
        answer = keys.line('> ').strip().lower()
        if answer in ('', '1') and urls:
            return urls[0], found[urls[0]]
        if answer.isdigit() and 1 <= int(answer) <= len(urls):
            return urls[int(answer) - 1], found[urls[int(answer) - 1]]
        if answer == 'f':
            found = None
        elif answer == 'n':
            print('scanning ' + ', '.join(str(n.network) for n in networks() if n.network.prefixlen >= 16)
                  + ' (one small UDP packet per address, a few seconds) ...')
            found = {**found, **scan()}
        elif answer == 'a':
            url = keys.line('address (e.g. 192.168.1.20 or http://limo.local:8000): ').strip()
            if url:
                url = url if '://' in url else f'http://{url}'
                url = url if re.search(r':\d+$', url) else f'{url}:8000'
                info = Robot(url).health()
                if info and info.get('ok'):
                    return url, info
                print(f'no LIMO server answers at {url}')
        elif answer == 'q':
            return None, None


def get_token(robot, info, given, keys):
    """Token from --token / LIMO_TOKEN, else asked; checked with a harmless call."""
    robot.token = given or os.environ.get('LIMO_TOKEN') or None
    while True:
        try:
            robot.call('info')
            return True
        except RuntimeError as e:
            if not str(e).startswith('401'):
                raise
        except OSError as e:
            print(f'cannot reach {robot.url}: {e}')
            return False
        if robot.token:
            print('wrong token')
        robot.token = keys.secret(f'token for {info.get("name", robot.url)}: ')
        if not robot.token:
            return False


# ---------------------------------------------------------------------- keyboard

class Keys:
    """Single key presses (with a timeout) and whole lines, on Windows and Linux; lines when piped."""

    def __init__(self):
        self.tty = sys.stdin.isatty()
        self.win = os.name == 'nt'
        self.old = None

    def __enter__(self):
        self._raw()
        return self

    def __exit__(self, *exc):
        self._cooked()

    def _raw(self):
        if self.tty and not self.win:
            import termios
            import tty
            self.old = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())    # keys at once, no echo; Ctrl+C still works

    def _cooked(self):
        if self.old is not None:
            import termios
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old)
            self.old = None

    def get(self, timeout):
        """One key, or None after timeout s."""
        if not self.tty:
            line = sys.stdin.readline()
            if not line:
                time.sleep(timeout)
                return None
            return line.rstrip('\n')[:1] or '\n'
        if self.win:
            import msvcrt
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                if msvcrt.kbhit():
                    key = msvcrt.getwch()
                    if key in ('\x00', '\xe0'):   # arrow / function key: second half, ignore
                        msvcrt.getwch()
                        return None
                    return key
                time.sleep(0.02)
            return None
        import select
        ready, _, _ = select.select([sys.stdin], [], [], timeout)
        return sys.stdin.read(1) if ready else None

    def line(self, prompt):
        self._cooked()
        try:
            if not self.tty:
                print(prompt, end='', flush=True)
                text = sys.stdin.readline()
                print(text.rstrip('\n'))
                return text.rstrip('\n')
            return input(prompt)
        except EOFError:
            return 'q'
        finally:
            self._raw()

    def secret(self, prompt):
        self._cooked()
        try:
            return getpass.getpass(prompt) if self.tty else sys.stdin.readline().strip()
        except EOFError:
            return ''
        finally:
            self._raw()


# ---------------------------------------------------------------------- the session

class Session:
    def __init__(self, robot, name, keys, verbose=False):
        self.robot = robot
        self.name = name
        self.keys = keys
        self.verbose = verbose
        self.jobs = []                    # from the server: name, kind, doc, params, ...
        self.state = {}                   # last monitor: jobs, estop, connected, driving
        self.since = 0
        self.reachable = True
        self.out = threading.Lock()
        self.done = threading.Event()

    # -------------------------------------------------- output

    def say(self, text):
        with self.out:
            print(text, flush=True)

    def show_line(self, line):
        m = ROS_LINE.search(line)
        if m and not self.verbose:
            if m[1] == 'DEBUG' or not any(k in m[2] for k in INFO_FROM):
                return
        if '[launch]' in line and '[INFO]' in line and not self.verbose:
            return
        if '] RESULT {' in line and not self.verbose:     # for run_tests.py's charts
            return
        if 'ERROR' in line or 'FATAL' in line or '[watchdog]' in line:
            line = red(line)
        elif 'WARN' in line:
            line = yellow(line)
        self.say(line)

    def menu(self):
        lines = [f'\n{self.name} ({self.robot.url}): jobs']
        for key, job in zip(JOB_KEYS, self.jobs):
            state = self.state.get('jobs', {}).get(job['name'], job.get('state', '?'))
            mark = green(f'{state:<10}') if state in ('running', 'done') else f'{state:<10}'
            lines.append(f'  {key}  {job["name"]:<14} {job["kind"]:<6} {mark} {job["doc"]}')
        lines.append('  ' + red(' SPACE / s / Enter = STOP ') + '   r = release e-stop   l = list   '
                     'v = all log lines   q = quit')
        lines.append(self.summary())
        self.say('\n'.join(lines))

    def summary(self):
        s = self.state
        running = [n for n, st in s.get('jobs', {}).items() if st in ('running', 'stopping')]
        estop = red(' E-STOP ON ') + ' (r = release)' if s.get('estop') else 'e-stop off'
        base = 'base connected' if s.get('connected') else yellow('no data from the base (driver running?)')
        return f'[{self.name}] {estop} | running: {", ".join(running) or "-"} | {base}'

    # -------------------------------------------------- polling (also the watchdog's heartbeat)

    def poll_loop(self):
        lost_since = None
        while not self.done.is_set():
            try:
                if self.jobs:
                    m = self.robot.call('monitor', wait=2.0, since=self.since)
                else:                    # a plain limo_server: only the e-stop state
                    info = self.robot.call('info', wait=2.0)
                    m = {'next': 0, 'lines': [], 'estop': info.get('estop'), 'connected': info.get('connected')}
            except (OSError, RuntimeError) as e:
                if lost_since is None:
                    lost_since = time.monotonic()
                elif self.reachable and time.monotonic() - lost_since > 1.0:
                    self.reachable = False
                    self.say(red(f' LOST THE ROBOT ({e}) ') + ' its watchdog halts the tasks and e-stops '
                             'within 3 s. Gamepad B / power switch if it still moves.')
                self.done.wait(0.5)
                continue
            lost_since = None
            if not self.reachable:
                self.reachable = True
                self.say(green('robot reachable again'))
            self.since = m['next']
            for line in m['lines']:
                self.show_line(line)
            old = self.state
            self.state = m
            if old and old.get('estop') != m.get('estop'):
                self.say(red(' E-STOP ON ') if m.get('estop') else green('e-stop released'))
            if old and old.get('connected') != m.get('connected'):
                self.say(green('base connected') if m.get('connected')
                         else yellow('no more data from the base (/odom)'))
            self.done.wait(0.5)

    # -------------------------------------------------- actions

    def stop(self):
        """e-stop + halt every task; tried a few times because this one must get through."""
        self.say(red(' STOP ') + ' sending ...')
        for attempt in range(3):
            try:
                self.robot.call('estop', wait=1.5, on=True)
                halted = self.robot.call('halt', wait=1.5, kind='task')['halting']
                self.say(red(' STOPPED ') + ' e-stop on, goals cancelled'
                         + (f', halting {", ".join(halted)}' if halted else '') + '. r = release')
                return True
            except (OSError, RuntimeError) as e:
                err = e
        self.say(red(f' COULD NOT REACH THE ROBOT ({err}) ') + ' use the gamepad (B) or the power switch!')
        return False

    def release(self):
        if self.keys.line('release the e-stop? The robot can move again (y/N) ').strip().lower() != 'y':
            return
        try:
            self.robot.call('estop', on=False)
        except (OSError, RuntimeError) as e:
            self.say(f'release failed: {e}')

    def toggle_job(self, job):
        name = job['name']
        state = self.state.get('jobs', {}).get(name)
        if state in ('running', 'stopping'):
            if self.keys.line(f'stop {name}? (y/N) ').strip().lower() == 'y':
                self.background(lambda: self.robot.call('halt', name=name))
            return
        values = []
        if job['params']:
            self.say(f'{name}: Enter keeps the value in [ ]; Ctrl+C = STOP')
            for key, default in job['params'].items():
                value = self.keys.line(f'  {key} [{default}]: ').strip()
                if value and value != default:
                    values.append(f'{key}={value}')
        if job['kind'] == 'task':
            if self.keys.line(f'start {name}? The robot may drive: keep it in sight (y/N) ').strip().lower() != 'y':
                return
        self.say(f'starting {name} ...')
        self.background(lambda: self.robot.call('run', wait=30.0, name=name, params=' '.join(values)))

    def background(self, action):
        """Slow calls (run waits for replaced jobs) in a thread, so the STOP key keeps working."""
        def go():
            try:
                action()
            except (OSError, RuntimeError) as e:
                self.say(yellow(f'refused: {e}'))
        threading.Thread(target=go, daemon=True).start()

    def quit(self):
        tasks = [j['name'] for j in self.jobs if j['kind'] == 'task'
                 and self.state.get('jobs', {}).get(j['name']) == 'running']
        stack = [j['name'] for j in self.jobs if j['kind'] == 'stack'
                 and self.state.get('jobs', {}).get(j['name']) == 'running']
        try:
            if tasks:
                self.robot.call('halt', kind='task')
                self.say(f'halted {", ".join(tasks)}')
            if stack and self.keys.line(f'also stop {", ".join(stack)} on the robot? (y/N) ').strip().lower() == 'y':
                self.robot.call('halt', kind='stack')
                self.say('stopping the stack (safety and teleop come back when the container restarts)')
        except (OSError, RuntimeError) as e:
            self.say(f'could not halt: {e}')

    # -------------------------------------------------- main loop

    def run(self):
        try:
            self.jobs = self.robot.call('jobs')
        except RuntimeError as e:
            self.say(yellow(f'this server has no jobs ({e}): only STOP and release work'))
        try:
            self.state = self.robot.call('monitor', since=0) if self.jobs else {}
        except (OSError, RuntimeError):
            pass
        self.since = max(0, self.state.get('next', 0) - 30)    # show the last lines once
        poller = threading.Thread(target=self.poll_loop, daemon=True)
        poller.start()
        time.sleep(0.6)
        self.menu()
        if self.state.get('estop'):
            self.say(red(' E-STOP IS ON ') + ' press r to release it')
        last_ctrl_c = 0.0
        try:
            while True:
                try:
                    key = self.keys.get(0.1)
                    if key is None:
                        continue
                    if key in STOP_KEYS:
                        self.stop()
                    elif key == 'r':
                        self.release()
                    elif key in ('l', '?'):
                        self.menu()
                    elif key == 'v':
                        self.verbose = not self.verbose
                        self.say(f'all log lines {"on" if self.verbose else "off"}')
                    elif key == 'q':
                        self.quit()
                        return
                    elif key in JOB_KEYS[:len(self.jobs)]:
                        self.toggle_job(self.jobs[JOB_KEYS.index(key)])
                except KeyboardInterrupt:
                    self.stop()
                    if time.monotonic() - last_ctrl_c < 2.0:
                        self.quit()
                        return
                    last_ctrl_c = time.monotonic()
                    self.say('(Ctrl+C again within 2 s to quit)')
        finally:
            self.done.set()


# ---------------------------------------------------------------------- main

def stop_all(urls, token, keys):
    """--stop: e-stop every given robot and halt its tasks."""
    ok = True
    for url, info in urls.items():
        robot = Robot(url, token or os.environ.get('LIMO_TOKEN'))
        if info.get('auth') and not robot.token:
            robot.token = keys.secret(f'token for {info.get("name", url)}: ')
        try:
            robot.call('estop', wait=1.5, on=True)
            try:
                robot.call('halt', wait=1.5, kind='task')
            except RuntimeError:
                pass                      # a server without jobs
            print(red(f' STOPPED {info.get("name", url)} '))
        except (OSError, RuntimeError) as e:
            print(red(f' COULD NOT STOP {info.get("name", url)}: {e} '))
            ok = False
    return ok


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--url', default=os.environ.get('LIMO_URL'), help='robot address, skips the search (env LIMO_URL)')
    parser.add_argument('--token', help='access token (env LIMO_TOKEN; asked when missing)')
    parser.add_argument('--list', action='store_true', help='list the robots found and exit')
    parser.add_argument('--stop', action='store_true', help='e-stop every robot found (or --url) and exit')
    parser.add_argument('--verbose', action='store_true', help='show every ROS log line')
    args = parser.parse_args()

    with Keys() as keys:
        if args.list or (args.stop and not args.url):
            found = find_robots()
            for url, info in found.items():
                print(f'{info.get("name", "?"):<16} {url:<28} {describe(info)}')
            if not found:
                print('no robot answered')
            if args.stop:
                return 0 if found and stop_all(found, args.token, keys) else 1
            return 0
        if args.url:
            url = args.url if '://' in args.url else f'http://{args.url}'
            info = Robot(url).health()
            if not info:
                print(f'no LIMO server answers at {url}')
                return 1
            if args.stop:
                return 0 if stop_all({url: info}, args.token, keys) else 1
        else:
            url, info = choose_robot(keys)
            if url is None:
                return 0
        robot = Robot(url)
        if not get_token(robot, info, args.token, keys):
            return 1
        remember(url)
        Session(robot, info.get('name', url), keys, args.verbose).run()
    return 0


if __name__ == '__main__':
    sys.exit(main())
