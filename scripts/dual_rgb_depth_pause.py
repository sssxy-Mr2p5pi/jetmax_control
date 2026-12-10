"""Pause one identified Gemini depth publisher while a board recorder holds its lock."""
import fcntl
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


def recording(run):
    with (run / 'capture.lock').open('rb') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return True
    return False


def guard(run, depth):
    pidfile = depth / 'camera.pid'
    pid = int(pidfile.read_text())
    proc = Path('/proc', str(pid))
    pidfd = os.pidfd_open(pid)
    argv = [os.fsdecode(a) for a in (proc / 'cmdline').read_bytes().split(b'\0') if a]
    if argv[1:] != ['-B', str(depth / 'camera.py'), '--serial', 'CV2TC510009H']:
        raise RuntimeError('depth publisher command has changed')
    cwd = (proc / 'cwd').resolve()
    env = dict(entry.split(b'=', 1) for entry in (proc / 'environ').read_bytes().split(b'\0') if entry)
    if (run / 'STOP').exists() or not recording(run):
        raise RuntimeError('no active recorder')
    paused = False
    ending = False
    def end(*_):
        nonlocal ending
        ending = True
    signal.signal(signal.SIGTERM, end)
    signal.signal(signal.SIGINT, end)
    try:
        signal.pidfd_send_signal(pidfd, signal.SIGINT)
        paused = True
        print('Pausing original depth PID', pid, flush=True)
        while not ending and recording(run) and not (run / 'STOP').exists():
            time.sleep(1)
    finally:
        os.close(pidfd)
        if paused:
            for _ in range(15):
                if not recording(run):
                    break
                time.sleep(1)
            if proc.exists() and (proc / 'cmdline').read_bytes().rstrip(b'\0') == os.fsencode('\0'.join(argv)):
                print('Original depth publisher is still running', flush=True)
                return
            with (run / 'depth-restored.log').open('ab') as log:
                p = subprocess.Popen(argv, cwd=cwd, env=env, stdin=subprocess.DEVNULL,
                                     stdout=log, stderr=log, start_new_session=True)
            pfile = pidfile.with_suffix('.restore.tmp')
            pfile.write_text(str(p.pid)+'\n')
            pfile.replace(pidfile)
            print('Restored original depth command, PID', p.pid, flush=True)


if __name__ == '__main__':
    guard(Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve())
