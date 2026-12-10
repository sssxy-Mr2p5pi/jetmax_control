"""Run once with sudo from the operator's terminal. Read-only hardware startup."""
import json
import os
import signal
from pathlib import Path
import pwd
import subprocess
import time
import urllib.request

ROOT = Path('/home/jetmax/astrex/worldstate_acceptance/20261104')
OVERLAY = '/home/jetmax/jetmax_joint_acceptance/20261101-SvhtPO/install'
DROPIN = Path('/etc/systemd/system/astrbotex.service.d/40-worldstate-interfaces.conf')

def api(path):
    token = Path('/home/jetmax/astrex/data/secrets/admin.token').read_text().strip()
    req = urllib.request.Request('http://127.0.0.1:8765'+path, headers={'Authorization':'Bearer '+token})
    return json.load(urllib.request.urlopen(req, timeout=5))

def run(*args):
    return subprocess.run(args, check=True, capture_output=True, text=True).stdout

def main():
    if os.geteuid() != 0: raise SystemExit('Use sudo in the terminal.')
    ROOT.mkdir(parents=True, exist_ok=True)
    if (ROOT/'prepared.json').exists(): raise SystemExit('Already prepared; inspect before repeating.')
    status = api('/api/status')
    action = status.get('actions', {})
    goals = action.get('goals', {})
    if any(goals.get(k) for k in ('active_goal_id','pending_goal_id')) or action.get('unresolved'):
        raise SystemExit('Existing EX action; no restart performed.')
    previous_joint = []
    for p in Path('/proc').iterdir():
        if not p.name.isdigit(): continue
        try: cmd = (p/'cmdline').read_bytes().replace(b'\0',b' ').decode()
        except (OSError,UnicodeError): continue
        if ' -m jetmax_joint_nodes.nodes ' in ' '+cmd+' ':
            expected = ['/usr/bin/python3','-m','jetmax_joint_nodes.nodes','--backend','real','--config','src/jetmax_joint_nodes/config/real.yaml']
            args = (p/'cmdline').read_bytes().split(b'\0')
            args = [x.decode() for x in args if x]
            cwd = os.readlink(p/'cwd')
            if args != expected or cwd != '/home/jetmax/jetmax_joint_acceptance/20261101-SvhtPO':
                raise SystemExit('Unrecognized joint process '+p.name+'; no changes.')
            previous_joint.append(int(p.name))
        try:
            for fd in (p/'fd').iterdir():
                try: target = os.readlink(fd)
                except OSError: continue
                if target == '/dev/ttyTHS1' and int(p.name) not in previous_joint: raise SystemExit('UART owned by another PID '+p.name)
        except OSError: pass
    if len(previous_joint) > 1: raise SystemExit('Multiple joint owners; no changes.')
    if DROPIN.exists(): raise SystemExit('Overlay drop-in already exists; inspect before changing.')
    (ROOT/'service-before.txt').write_text(run('systemctl','cat','astrbotex.service'))
    (ROOT/'status-before.json').write_text(json.dumps(status, indent=2))
    (ROOT/'plugins-before.json').write_text(json.dumps(api('/api/plugins'), indent=2))
    (ROOT/'joint-before.json').write_text(json.dumps({'pids':previous_joint,'mode':'readonly'}))
    for pid in previous_joint:
        os.kill(pid, signal.SIGINT)
        for _ in range(100):
            if not Path('/proc',str(pid)).exists(): break
            time.sleep(.1)
        else: raise SystemExit('Old readonly process did not exit; no forced kill.')
    DROPIN.parent.mkdir(exist_ok=True)
    DROPIN.write_text('[Service]\nEnvironment=ASTRBOTEX_ROS_OVERLAY='+OVERLAY+'\n')
    try:
        run('systemctl','daemon-reload')
        run('systemctl','restart','astrbotex.service')
        for _ in range(30):
            try:
                api('/api/status'); break
            except Exception: time.sleep(1)
        else: raise RuntimeError('EX did not recover within 30 seconds')
        script = ROOT/'run_joint_readonly.sh'
        run('systemd-run','--unit=worldstate-joint-readonly-20261104',
            '--property=Type=exec','--property=KillSignal=SIGINT',
            '--property=TimeoutStopSec=10','/bin/bash',str(script))
        time.sleep(2)
        run('systemctl','is-active','worldstate-joint-readonly-20261104.service')
    except Exception:
        # Restore EX settings if preparation failed; never send a motion command.
        DROPIN.unlink(missing_ok=True)
        run('systemctl','daemon-reload')
        run('systemctl','restart','astrbotex.service')
        raise
    (ROOT/'prepared.json').write_text(json.dumps({'overlay':OVERLAY,'joint_mode':'readonly',
        'joint_unit':'worldstate-joint-readonly-20261104.service','time':time.time()}))
    user = pwd.getpwnam('jetmax')
    for p in ROOT.iterdir():
        if p.is_file(): os.chown(p,user.pw_uid,user.pw_gid)
    print('PREPARED: EX overlay loaded; joint nodes started READ ONLY. No motion commands.')

if __name__ == '__main__': main()
