"""One foreground session, one private timestamped troubleshooting log."""
import argparse
import datetime
import fcntl
import json
import os
from pathlib import Path
import secrets
import signal
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
HOME = Path.home()/'.local/state/limo-nav'
STATE = HOME/'active.json'
LATEST = HOME/'latest.log'


def identity(pid):
    return Path('/proc',str(pid),'stat').read_text().split()[21]


def current():
    try:
        info = json.loads(STATE.read_text())
        if identity(info['pid']) == info['birth']:
            return info
    except (OSError,ValueError,KeyError):
        pass
    return None


def command(args, project):
    if args.action in ('start','mapping'):
        return ['bash',str(HERE/'hallway.sh'),'--hallway','--target',args.target,
                '--seconds',str(args.seconds),'--port',str(args.port)] + (['--passive-map'] if args.action=='mapping' else [])
    if args.action == 'demo':
        return ['bash',str(HERE/'hallway.sh'),'--search-demo','--seconds',str(args.seconds),
                '--port',str(args.port)]
    if args.action == 'safety-test':
        return ['bash',str(HERE/'compose_service.sh'),'safety-test',project+'-bench']
    if args.action == 'navigation-test':
        return ['bash','-ec','source /opt/ros/foxy/setup.bash; exec /usr/bin/python3 -Bu "$@"',
                'bench',str(HERE/'navigation_view.py'),args.target,str(args.port),args.layout]
    if args.action == 'rehearse':
        return ['bash',str(HERE/'compose_service.sh'),'rehearsal',project+'-simulation',
                '-k','3','150','/bin/bash','-ec',
                'source /opt/ros/jazzy/setup.bash; exec python3 -B /project/testing/integration/final_fixture.py rehearse-search "$@"',
                'simulation','find '+args.target,args.layout]
    if args.action == 'check':
        return ['bash',str(HERE/'final_test.sh'),'check','--instruction','find '+args.target]
    if args.action == 'inspect':
        return ['bash',str(HERE/'final_stack.sh'),str(args.stack),'inspect']
    raise ValueError('Unknown session type')


def run(args):
    with (HOME/'session.lock').open('a') as lock:
        try:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit('A session is active. Run ./limo.sh status')
        project = 'limo-'+secrets.token_hex(6)
        name = time.strftime('%Y%m%d-%H%M%S')+'-'+project+'.log'
        with (HOME/name).open('x',buffering=1) as log:
            link = HOME/(name+'.link')
            link.symlink_to(name)
            link.replace(LATEST)
            def record(line):
                stamp = datetime.datetime.now().astimezone().isoformat(timespec='milliseconds')
                log.write(stamp+' '+line.rstrip()+'\n')
                try:
                    print(line.rstrip(),flush=True)
                except BrokenPipeError:
                    pass
            env = dict(os.environ,LIMO_PROJECT=project,LIMO_STACK=str(args.stack.resolve()),
                       LIMO_COURSE_DOMAIN='93',PYTHONUNBUFFERED='1')
            details = dict(pid=os.getpid(),birth=identity(os.getpid()),mode=args.action,
                           host=os.uname().nodename,project=project,log=log.name)
            record(json.dumps(details))
            record('Revision '+subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip())
            child = None
            stopping = False
            def stop(*unused):
                nonlocal stopping
                if stopping and child:
                    return
                stopping = True
                if child and child.poll() is None:
                    child.terminate()
            for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP,signal.SIGTSTP):
                signal.signal(sig,stop)
            try:
                STATE.write_text(json.dumps(details))
                if args.action in ('safety-test','navigation-test','mapping') and not (args.stack/'guard.yaml').is_file():
                    raise ValueError('Supply --stack with a prepared overlay')
                child = subprocess.Popen(command(args,project),env=env,stdin=subprocess.DEVNULL,
                    stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,errors='replace',
                    start_new_session=True)
                if stopping:
                    child.terminate()
                stopped_cleanly = result = False
                folder = None
                for line in child.stdout:
                    record(line)
                    if line.startswith('Local session: '):
                        folder = Path(line.strip().split(': ',1)[1])
                    if line.startswith('{"guard_limit'):
                        result = json.loads(line).get('collision_stop') is True
                    if 'collision_monitor-' in line and 'process has finished cleanly' in line:
                        stopped_cleanly = True
                rc = child.wait()
                if folder:
                    for part in ('session','before','release','end'):
                        path = folder/(part+'.json')
                        if path.exists():
                            record(part+' '+path.read_text())
                            if part=='end' and json.loads(path.read_text())['errors']:
                                rc = rc or 1
                if args.action in ('start','mapping'):
                    detections = folder/'detections.jsonl' if folder else None
                    frames = 0
                    if detections and detections.exists():
                        with detections.open() as stream:
                            frames = sum(1 for line in stream if line.strip() and '"stamp"' in line)
                    record(f'Detector frames: {frames}')
                    if not frames and not stopping:
                        rc = rc or 1
                if args.action=='safety-test' and not (result and stopped_cleanly):
                    rc = rc or 1
                record(f'Exit {rc} · stop requested={stopping} · no physical drive')
                return rc
            except Exception as error:
                record('Session error: '+str(error))
                return 1
            finally:
                if child and child.poll() is None:
                    child.terminate()
                    child.wait(timeout=35)
                STATE.unlink(missing_ok=True)
                if args.action in ('start','mapping','safety-test','rehearse','navigation-test'):
                    # Only this invocation's Compose one-offs, even after interrupted startup.
                    ids = subprocess.check_output(['docker','ps','-aq','--filter',
                        'label=com.docker.compose.project='+project],text=True).split()
                    for cid in ids:
                        record('Releasing remaining session container '+cid)
                        subprocess.run(['docker','stop','-t','5',cid],stdout=log,stderr=log)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=['start','mapping','demo','status','logs','stop','safety-test','check','inspect','rehearse','navigation-test'])
    parser.add_argument('--target',default='black box')
    parser.add_argument('--layout',choices=['room','corner','junction','partition'])
    parser.add_argument('--port',type=int,default=8767)
    parser.add_argument('--seconds',type=int)
    parser.add_argument('--stack',type=Path,default=Path.home()/'limo-map-params.JROG26XV')
    args = parser.parse_args()
    if args.layout is None:
        args.layout = 'room' if args.action=='navigation-test' else 'corner'
    if ((args.action=='navigation-test' and args.layout not in ('room','corner'))
            or (args.action=='rehearse' and args.layout=='room')):
        parser.error('Unsupported layout for this test')
    if args.seconds is None:
        args.seconds = 120 if args.action=='mapping' else 300
    os.umask(0o077)
    HOME.mkdir(mode=0o700,parents=True,exist_ok=True)
    if args.action=='logs':
        if not LATEST.exists():
            raise SystemExit('No log yet')
        print(LATEST.resolve(),flush=True)
        os.execlp('tail','tail','-n','80',*(['-F'] if current() else []),str(LATEST))
    if args.action in ('status','stop'):
        info = current()
        if info is None:
            print('No active session. Last log:',LATEST.resolve())
        elif args.action=='stop':
            os.kill(info['pid'],signal.SIGTERM)
            print('Viewer/test shutdown requested. This is not a chassis stop.')
        else:
            print(json.dumps(info,indent=2))
            subprocess.run(['docker','ps','--filter','label=com.docker.compose.project='+info['project'],
                            '--format','{{.Names}}  {{.Status}}'])
        return 0
    return run(args)


if __name__=='__main__':
    sys.exit(main())
