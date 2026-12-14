"""One-way local stop request scoped to the current operator and supervised run."""
import os
from pathlib import Path
import stat
import tempfile
import time

PREFIX = 'limo-supervisor-v2-'
STOP = 'dashboard-stop'


def sessions():
    result = []
    for path in Path(tempfile.gettempdir()).glob(PREFIX+'*'):
        try:
            meta = path.lstat()
            if (meta.st_uid == os.getuid() and stat.S_ISDIR(meta.st_mode)
                    and stat.S_IMODE(meta.st_mode) == 0o700
                    and 0 <= time.time()-(path/'heartbeat').stat().st_mtime <= .6):
                result.append(path)
        except OSError:
            continue
    return result


def status():
    active = sessions()
    if not active:
        return 'unavailable'
    return 'requested' if all((path/STOP).exists() for path in active) else 'available'


def request():
    active = sessions()
    if not active:
        raise RuntimeError('No supervised mission')
    for path in active:
        try:
            (path/STOP).touch(mode=0o600, exist_ok=False)
        except FileExistsError:
            pass
