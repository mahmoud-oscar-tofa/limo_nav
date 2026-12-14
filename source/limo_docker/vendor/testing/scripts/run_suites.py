"""Every unit test suite of the project in one run, for the connector job test_units (app: Tests).

  python3 run_suites.py [all | ours | mahmoud | <suite name>]

- ours: the pytest suites of our ROS packages (<ws>/src/<package>/test), from LIMO_WS (the colcon
  workspace; /opt/limo/ws on the robot)
- mahmoud: the unittest suites of the integration track (branch testing-integration): testing/
  integration, evaluation, perception, replay and code/edge_benchmark, edge_deploy, demonstrations,
  under LIMO_SUITES (/opt/limo/suites on the robot), kept in their repository layout because some
  read fixtures from PROJECT_RECOVERY/

One line per suite (PASS / FAIL / SKIP and counts), then "PASS" or "FAIL" for all of them. A suite
that cannot even import because a Python module is missing on this machine (casadi for vln_mpc, for
example) is SKIP with the module named, not FAIL: the code was not tested, it did not fail. Nothing
here drives the robot: these suites run on recorded data and synthetic fixtures only.
"""
import os
import re
import subprocess
import sys
import time

MAHMOUD = ['testing/integration', 'testing/evaluation', 'testing/perception', 'testing/replay',
           'code/edge_benchmark', 'code/edge_deploy', 'code/demonstrations']


def packages(src):
    """Folders with a package.xml in src, also one level down (lightnav_robot holds three packages)."""
    if not os.path.isdir(src):
        return []
    found = []
    for name in sorted(os.listdir(src)):
        top = os.path.realpath(os.path.join(src, name))
        if os.path.isfile(os.path.join(top, 'package.xml')):
            found.append(top)
        elif os.path.isdir(top):
            found += [os.path.join(top, n) for n in sorted(os.listdir(top))
                      if os.path.isfile(os.path.join(top, n, 'package.xml'))]
    return found


def suites():
    out = []
    ws = os.environ.get('LIMO_WS', '/opt/limo/ws')
    src = os.path.join(ws, 'src')
    for pkg_dir in packages(src):
        test = os.path.join(pkg_dir, 'test')
        if os.path.isdir(test) and any(f.startswith('test_') and f.endswith('.py') for f in os.listdir(test)):
            out.append(('ours', os.path.basename(pkg_dir), pkg_dir, 'pytest'))
    root = os.environ.get('LIMO_SUITES', '/opt/limo/suites')
    for rel in MAHMOUD:
        if os.path.isdir(os.path.join(root, rel)):
            out.append(('mahmoud', rel.split('/')[-1], os.path.join(root, rel), 'unittest'))
    return out


def run(kind, path):
    if kind == 'pytest':
        cmd = [sys.executable, '-m', 'pytest', '-q', '-p', 'no:cacheprovider', 'test']
    else:
        cmd = [sys.executable, '-B', '-m', 'unittest', 'discover', '-s', '.']
    t = time.monotonic()
    try:
        p = subprocess.run(cmd, cwd=path, capture_output=True, text=True, timeout=600)
        text, code = p.stdout + p.stderr, p.returncode
    except subprocess.TimeoutExpired:
        return 'FAIL', 'timeout after 600 s', ''
    secs = time.monotonic() - t
    missing = sorted(set(re.findall(r"No module named '([\w.]+)'", text)))
    if code != 0 and missing and not re.search(r'\d+ failed|FAILED \(failures', text):
        return 'SKIP', f'missing python module {", ".join(missing)} (not installed here)', text
    if kind == 'pytest':
        m = re.findall(r'(\d+) (passed|failed|skipped|error)', text)
        counts = ', '.join(f'{n} {w}' for n, w in m) or 'no tests'
        if code == 5:                      # pytest: no tests collected
            return 'SKIP', counts, text
    else:
        ran = re.search(r'Ran (\d+) test', text)
        extra = re.search(r'(OK|FAILED) ?(\(.*\))?', text)
        counts = f"{ran.group(1) if ran else 0} tests" + (f' {extra.group(2)}' if extra and extra.group(2) else '')
        if ran and ran.group(1) == '0':
            return 'SKIP', counts, text
    return ('PASS' if code == 0 else 'FAIL'), f'{counts} in {secs:.1f} s', text


def main():
    want = sys.argv[1] if len(sys.argv) > 1 else 'all'
    chosen = [s for s in suites() if want in ('all', s[0], s[1])]
    if not chosen:
        print(f'no suite "{want}" (have: {", ".join(s[1] for s in suites()) or "none"})')
        return 1
    failed, skipped = [], []
    for group, name, path, kind in chosen:
        verdict, counts, text = run(kind, path)
        print(f'{verdict:4}  {group:7}  {name:22} {counts}', flush=True)
        if verdict == 'SKIP':
            skipped.append(name)
        if verdict == 'FAIL':
            failed.append(name)
            print('\n'.join('      ' + line for line in text.strip().splitlines()[-15:]), flush=True)
    note = f' ({len(skipped)} skipped: {", ".join(skipped)})' if skipped else ''
    print((f'FAIL: {", ".join(failed)}' if failed else f'PASS: {len(chosen) - len(skipped)} suites') + note)
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
