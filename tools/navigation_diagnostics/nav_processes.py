"""Linux process ownership for start_nav.sh. Caller holds the launch lock."""
from functools import lru_cache
import os
from pathlib import Path
import re
import signal
import sys
import time

STATE = Path.home() / '.local/state/sentry_nav'
PIDS = STATE / 'pids'


def roots():
    if not PIDS.exists():
        return {}
    # A power loss/corrupted append can leave NUL padding or partial lines in
    # the state file. Ignore malformed records; live processes are still found
    # by the /proc ownership scan and logged children.
    raw = PIDS.read_bytes().replace(b'\x00', b'')
    result = {}
    for line in raw.decode('utf-8', 'ignore').splitlines():
        parts = line.split()
        if len(parts) != 3:
            continue
        label, pid, ticks = parts
        try:
            result[int(pid)] = (label, int(ticks))
        except ValueError:
            continue
    return result


@lru_cache(maxsize=32)
def logged_children(run):
    # Older start_nav.sh may already have removed pids after losing a launcher.
    ids = set()
    for name in ('navigation.log', 'driver.log'):
        log = run / name
        if log.is_file():
            with log.open('rb') as stream:
                for line in stream:
                    match = re.search(rb'process started with pid \[(\d+)\]', line)
                    if match:
                        ids.add(int(match[1]))
    return ids


def identity(proc):
    # /proc/comm can contain spaces or parentheses.
    fields = (proc / 'stat').read_text().rsplit(')', 1)[1].split()
    if fields[0] in ('Z', 'X'):
        raise ProcessLookupError
    return int(fields[3]), int(fields[19])  # session ID, start ticks


def owned(records, latest):
    for proc in Path('/proc').glob('[0-9]*'):
        pid = int(proc.name)
        try:
            if proc.stat().st_uid != os.getuid():
                continue
            sid, ticks = identity(proc)
            env = (proc / 'environ').read_bytes().split(b'\0')
            log = next((v[12:] for v in env if v.startswith(b'ROS_LOG_DIR=')), None)
            if not log:
                continue
            path = Path(os.fsdecode(log))
            run = path.parent
            if (path.name != 'ros' or run.parent != STATE or
                    not re.fullmatch(r'run\.[A-Za-z0-9]{8}', run.name) or
                    run.is_symlink() or not run.is_dir()):
                continue
            if run == latest and pid in records:
                name, born = records[pid]
                if ticks != born:
                    continue
            elif ((run == latest and sid in records and ticks >= records[sid][1])
                  or pid in logged_children(run)):
                name = (proc / 'comm').read_text().strip()
            else:
                continue
            yield pid, sid, ticks, name, run.name
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue


def interrupt(pid, sid, ticks):
    # The descriptor pins the recipient even if the PID is recycled.
    try:
        fd = os.pidfd_open(pid)
        try:
            if identity(Path('/proc') / str(pid)) == (sid, ticks):
                signal.pidfd_send_signal(fd, signal.SIGINT)
        finally:
            os.close(fd)
    except (FileNotFoundError, ProcessLookupError):
        pass


def main(action):
    records = roots()
    latest = (STATE / 'latest').resolve()
    deadline = time.monotonic() + 20.
    sent = set()
    while True:
        active = list(owned(records, latest))
        if not active:
            if action == 'stop':
                PIDS.unlink(missing_ok=True)
                print('本入口管理的导航进程已退出。')
            return 0
        if action == 'check' or time.monotonic() >= deadline:
            for pid, sid, _, name, run in active:
                print(f'仍在运行 {run} {name} PID={pid} SID={sid}', file=sys.stderr)
            return 1
        # Let ros2 launch shut down its own nodes. Signal orphans only after
        # the session leader is gone. Never signal a whole process group.
        leaders = {pid for pid, sid, *_ in active if pid == sid}
        for pid, sid, ticks, name, run in sorted(active, reverse=True):
            if (pid != sid and sid in leaders) or (pid, ticks) in sent:
                continue
            interrupt(pid, sid, ticks)
            print(f'SIGINT {run} {name} PID={pid}', flush=True)
            sent.add((pid, ticks))
        time.sleep(.2)


if __name__ == '__main__':
    raise SystemExit(main(sys.argv[1]))
