"""Create an offline-buildable source archive, excluding instance data and credentials."""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
from hashlib import sha256
from io import BytesIO
import json
from pathlib import Path
import sys
import tarfile
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from scripts.package_plugins import package_plugins
from scripts.package_upper import package_upper


def source_files(root):
    for path in sorted(root.rglob('*')):
        if (not path.is_symlink() and path.is_file() and not
                any(part.startswith('.') or part == '__pycache__' for part in path.relative_to(root).parts)
                and path.suffix not in ('.pyc', '.pyo', '.so', '.db', '.log')):
            yield path


def collect(ex, aeb):
    files = {}

    def include(path, member):
        if path.is_symlink() or not path.is_file() or member in files:
            raise ValueError(f'missing, duplicate, or linked source file: {member}')
        files[member] = path

    for folder in ('ros2_ws/src', 'plugins/control/jetmax_joint', 'plugins/perception/worldstate',
                   'plugins/astrbot/astrbot_plugin_jetmax_tools'):
        for p in source_files(ROOT / folder):
            include(p, p.relative_to(ROOT).as_posix())
    for name in ('scripts/package_plugins.py', 'scripts/package_upper.py', 'scripts/astrbot_trial_client.py', 'scripts/camera_preview.py',
                 'scripts/camera_preview_source.py', 'experiments/provider_options.py', 'experiments/control_trial.py',
                 'experiments/direct_route.py', 'experiments/strict_probe.py',
                 'experiments/CANDIDATE.md', 'experiments/benchmark_ledger.py', 'experiments/score_trials.py', 'experiments/check_upper_bridge.py', 'experiments/fake_matrix.py',
                 'experiments/real_matrix.py', 'experiments/camera_domain.py', 'experiments/candidate_build.sh', 'deploy/aeb-structured-actions.patch'):
        include(ROOT/name, name)
    for folder, allowed in [('astrbot_ex', {'.py', '.json'}), ('dashboard', {'.js', '.css', '.html', '.svg'})]:
        for p in source_files(ex / folder):
            if p.suffix in allowed:
                include(p, 'ex/' + p.relative_to(ex).as_posix())
    for name in ('README.md', 'pyproject.toml', 'requirements.txt'):
        include(ex/name, 'ex/'+name)
    if not (ex/'astrbot_ex/core/decision/backends/openai_json.py').is_file():
        raise ValueError('the chosen EX tree does not contain the candidate model backend')
    if aeb:
        for name in ('control_channel.py', 'zmq_transport.py', 'upper_contracts.py'):
            include(aeb/name, 'aeb/'+name)
        if 'aeb/control_channel.py' not in files:
            raise ValueError('expected A.E.B control_channel.py')
    return files


def write_archive(ex, destination, aeb=None):
    destination.mkdir(parents=True, exist_ok=False, mode=0o700)
    contents = collect(ex, aeb)
    output = destination/'jetmax-control-candidate.tar.gz'
    with TemporaryDirectory(dir=destination) as temporary:
        for archive in [*package_plugins(Path(temporary)), package_upper(Path(temporary))]:
            contents['dist/'+archive.name] = archive
        with tarfile.open(output, 'x:gz') as tar:
            hashes = []
            for name, path in sorted(contents.items()):
                data = path.read_bytes()
                info = tarfile.TarInfo(name)
                info.mtime = int(path.stat().st_mtime)
                info.size = len(data)
                info.mode = 0o755 if path.stat().st_mode & 0o111 else 0o644
                tar.addfile(info, BytesIO(data))
                hashes.append(sha256(data).hexdigest()+'  '+name+'\n')
            manifest = ''.join(hashes).encode()
            info = tarfile.TarInfo('candidate.sha256')
            info.size = len(manifest)
            tar.addfile(info, BytesIO(manifest))
    expected = dict(line.split('  ', 1)[::-1] for line in manifest.decode().splitlines())
    with tarfile.open(output) as tar:
        seen = {member.name: sha256(tar.extractfile(member).read()).hexdigest()
                for member in tar if member.name != 'candidate.sha256'}
    if seen != expected:
        raise RuntimeError('candidate verification failed')
    digest = sha256(output.read_bytes()).hexdigest()
    (destination/'SHA256SUMS').write_text(f'{digest}  {output.name}\n')
    description = dict(file=output.name, sha256=digest, members=len(seen), aeb_included=aeb is not None,
                       includes=['EX runtime source', 'JetMax ROS packages', 'two EX plugin ZIPs', 'AstrBot upper tools ZIP', 'A.E.B bridge validation', 'trial runners and scoring'],
                       target='Ubuntu 22.04 ARM64 ROS 2 Humble', verified='archive digest and per-file SHA256')
    (destination/'candidate.json').write_text(json.dumps(description, indent=2)+'\n')
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ex', type=Path, required=True, help='candidate AstrBotEX source')
    parser.add_argument('--aeb', type=Path, help='A.E.B plugin source for the candidate protocol tests')
    args = parser.parse_args()
    target = ROOT/'experiments/runs'/(datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')+'-candidate')
    print(write_archive(args.ex.resolve(), target, args.aeb.resolve() if args.aeb else None))


if __name__ == '__main__':
    main()
