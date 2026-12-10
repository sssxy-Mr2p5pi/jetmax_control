"""Restore the EX service configuration after incomplete visual acceptance."""
import json
import os
from pathlib import Path
import subprocess
import time
import urllib.request

ROOT = Path('/home/jetmax/astrex/worldstate_acceptance/20261104')
DROPIN = Path('/etc/systemd/system/astrbotex.service.d/40-worldstate-interfaces.conf')
EXPECTED = '[Service]\nEnvironment=ASTRBOTEX_ROS_OVERLAY=/home/jetmax/jetmax_joint_acceptance/20261101-SvhtPO/install\n'

def api(path, body=None):
    token = Path('/home/jetmax/astrex/data/secrets/admin.token').read_text().strip()
    req = urllib.request.Request('http://127.0.0.1:8765'+path,
        data=None if body is None else json.dumps(body).encode(),
        headers={'Authorization':'Bearer '+token,'Content-Type':'application/json'})
    return json.load(urllib.request.urlopen(req,timeout=10))

def main():
    if os.geteuid()!=0: raise SystemExit('Use sudo in terminal.')
    if (ROOT/'restored.json').exists(): raise SystemExit('Already restored; no changes.')
    if not (ROOT/'plugins-cleaned.json').exists(): raise SystemExit('Finish plugin cleanup first.')
    status=api('/api/status');goals=status.get('actions',{}).get('goals',{})
    if goals.get('active_goal_id') or goals.get('pending_goal_id'):
        raise SystemExit('Another EX task is active; no restart.')
    if not DROPIN.exists() or DROPIN.read_text()!=EXPECTED:
        raise SystemExit('Drop-in differs from this round; no automatic overwrite.')
    DROPIN.unlink()
    subprocess.run(['systemctl','daemon-reload'],check=True)
    subprocess.run(['systemctl','restart','astrbotex.service'],check=True)
    for _ in range(30):
        try: status=api('/api/status');break
        except Exception:time.sleep(1)
    else: raise RuntimeError('EX restart failed')
    original=json.loads((ROOT/'status-before.json').read_text())
    if original.get('runtime_state')=='running' and status.get('runtime_state')=='idle':
        api('/api/runtime/start',{})
    status=api('/api/status')
    result={'runtime_state':status.get('runtime_state'),'overlay_dropin_removed':not DROPIN.exists(),
        'joint_mode':'readonly','motion_commands_sent':False,'time':time.time()}
    (ROOT/'restored.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result))

if __name__=='__main__':main()
