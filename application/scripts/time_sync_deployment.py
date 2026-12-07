"""Snapshot/restore only files and service states owned by this clock deployment.

The root argument exists for filesystem fixtures. The installer always uses '/'.
No robot state, sensor capture or motor command is involved.
"""
from pathlib import Path
import argparse
import io
import json
import os
import shutil
import subprocess
import tarfile

MANAGED = (
    'usr/local/lib/dognav-time-sync',
    'usr/local/lib/dognav-host-clock',
    'etc/dognav-time-sync',
    'etc/systemd/system/dognav-time-sync.service',
    'etc/systemd/system/dognav-host-clock.service',
    'etc/systemd/system/systemd-timesyncd.service',
    'run/systemd/system/systemd-timesyncd.service',
    'var/lib/dognav-host-clock',
    'home/zhaolab/Code/build_bench/config.json',
)
SERVICES = ('systemd-timesyncd.service', 'dognav-host-clock.service', 'dognav-time-sync.service')
METADATA = '.dognav-deployment-state.json'


def unit_links(root):
    """Preserve enablement and masking independently, including runtime links."""
    links = {}
    for base in ('etc/systemd/system', 'run/systemd/system'):
        directory = root/base
        if not directory.exists():
            continue
        for path in directory.rglob('*'):
            if path.is_symlink():
                target = os.readlink(path)
                if path.name in SERVICES or Path(target).name in SERVICES:
                    links[str(path.relative_to(root))] = target
    return links


def command(argv):
    return subprocess.run(argv, text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE)


def require(result, argv):
    if result.returncode:
        raise RuntimeError(f'{argv}: {result.stderr.strip() or result.stdout.strip()}')
    return result.stdout.strip()


def snapshot(backup, root=Path('/'), run=command):
    backup.mkdir(parents=True, exist_ok=True)
    os.chmod(backup, 0o700)
    states = {}
    for unit in SERVICES:
        states[unit] = {}
        for key in ('active', 'enabled'):
            result = run(['systemctl', f'is-{key}', unit])
            states[unit][key] = result.stdout.strip() or ('not-found' if key == 'enabled' else 'inactive')
    paths = [name for name in MANAGED if os.path.lexists(root/name)]
    data = {'version': 2, 'managed': list(MANAGED), 'services': states, 'present': paths,
            'unit_links': unit_links(root)}
    metadata = (json.dumps(data, indent=2)+'\n').encode()
    temporary = backup/'previous.tar.tmp'
    with tarfile.open(temporary, 'w') as archive:
        header = tarfile.TarInfo(METADATA)
        header.size = len(metadata)
        header.mode = 0o600
        archive.addfile(header, io.BytesIO(metadata))
        for name in paths:
            archive.add(root/name, arcname=name, recursive=True)
    # One atomic commit keeps files and original unit states in the same generation.
    with temporary.open('rb') as file:
        os.fsync(file.fileno())
    os.replace(temporary, backup/'previous.tar')
    descriptor = os.open(backup, os.O_DIRECTORY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)
    return data


def has_metadata(backup):
    if not (backup/'previous.tar').is_file():
        return False
    with tarfile.open(backup/'previous.tar') as archive:
        return METADATA in archive.getnames()


def restore(backup, root=Path('/'), run=command):
    with tarfile.open(backup/'previous.tar') as archive:
        if METADATA in archive.getnames():
            state = json.load(archive.extractfile(METADATA))
        else:
            # Compatibility with the preceding two-file version of this helper.
            state = json.loads((backup/'state.json').read_text())
    if state.get('version') != 2 or state.get('managed') != list(MANAGED):
        raise RuntimeError('Rollback snapshot has an unexpected managed-file manifest')
    saved_links = state['unit_links']
    for name, target in saved_links.items():
        p = Path(name)
        if p.is_absolute() or '..' in p.parts or not any(name.startswith(base+'/') for base in ('etc/systemd/system','run/systemd/system')):
            raise RuntimeError(f'Unexpected rollback unit link: {name}')
        if p.name not in SERVICES and Path(target).name not in SERVICES:
            raise RuntimeError(f'Unrelated rollback unit link: {name}')
    # Stop PTP first, then all managed clock owners before replacing files.
    for unit in reversed(SERVICES):
        loaded = run(['systemctl', 'show', '-p', 'LoadState', '--value', unit])
        if loaded.stdout.strip() != 'not-found':
            args = ['systemctl', 'stop', unit]
            require(run(args), args)
    current_links = unit_links(root)
    with tarfile.open(backup/'previous.tar') as archive:
        for member in archive.getmembers():
            if member.name == METADATA:
                continue
            path = Path(member.name)
            if path.is_absolute() or '..' in path.parts or not any(
                    member.name == allowed or member.name.startswith(allowed+'/') for allowed in MANAGED):
                raise RuntimeError(f'Unexpected rollback archive path: {member.name}')
        for name in MANAGED:
            path = root/name
            if path.is_symlink() or path.is_file():
                path.unlink()
            elif path.exists():
                shutil.rmtree(path)
        archive.extractall(root, members=[m for m in archive.getmembers() if m.name != METADATA], filter='fully_trusted')
    # systemctl is-enabled reports only 'masked' for an enabled-and-masked
    # service. Restoring actual symlinks preserves both facts without guessing.
    for name in set(current_links) | set(saved_links):
        path = root/name
        if path.is_symlink():
            path.unlink()
        if name in saved_links:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.symlink_to(saved_links[name])
    if run(['nft', 'list', 'table', 'inet', 'dognav_ptp']).returncode == 0:
        args = ['nft', 'delete', 'table', 'inet', 'dognav_ptp']
        require(run(args), args)
    args = ['systemctl', 'daemon-reload'];require(run(args), args)
    # An already-running unit can have been masked without being stopped.
    # Temporarily lift those masks so its original active state is restorable.
    active = [unit for unit in SERVICES if state['services'][unit]['active'] in ('active', 'activating')]
    lifted = {}
    for name, target in saved_links.items():
        if Path(name).name in active and target == '/dev/null':
            lifted[name] = target
            (root/name).unlink()
    if lifted:
        args = ['systemctl', 'daemon-reload'];require(run(args), args)
    try:
        # Restore the original clock before the original PTP service.
        for unit in active:
            args = ['systemctl', 'start', '--no-block', unit];require(run(args), args)
    finally:
        for name, target in lifted.items():
            (root/name).symlink_to(target)
        if lifted:
            args = ['systemctl', 'daemon-reload'];require(run(args), args)
    return state


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('operation', choices=('snapshot', 'restore', 'has-metadata'))
    parser.add_argument('--backup', type=Path, required=True)
    args = parser.parse_args()
    if os.geteuid() != 0:
        parser.error('Deployment requires root')
    if args.operation == 'has-metadata':
        raise SystemExit(0 if has_metadata(args.backup) else 1)
    globals()[args.operation](args.backup)


if __name__ == '__main__':
    main()
