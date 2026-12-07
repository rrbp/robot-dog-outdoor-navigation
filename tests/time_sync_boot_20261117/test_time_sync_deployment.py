"""Transactional clock install rollback using ordinary-user filesystem fixtures."""
import importlib.util
import io
import json
from pathlib import Path
import subprocess
import tarfile

import pytest

PROJECT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('deployment', PROJECT/'application/scripts/time_sync_deployment.py')
deployment = importlib.util.module_from_spec(spec)
spec.loader.exec_module(deployment)
T = 'systemd-timesyncd.service'
H = 'dognav-host-clock.service'
P = 'dognav-time-sync.service'


class System:
    def __init__(self, states, loaded=None, fail_stop=None):
        self.states = states
        self.loaded = set(loaded or states)
        self.fail_stop = fail_stop
        self.calls = []

    def __call__(self, argv):
        self.calls.append(argv)
        output, code = '', 0
        if argv[0] == 'nft':
            code = 1  # This fixture has no project-owned PTP firewall table.
        elif argv[1].startswith('is-'):
            key = argv[1][3:]
            output = self.states.get(argv[-1], {}).get(key, 'inactive' if key == 'active' else 'not-found')
        elif argv[1] == 'show':
            output = 'loaded' if argv[-1] in self.loaded else 'not-found'
        elif argv[1] == 'stop':
            if argv[-1] == self.fail_stop:
                code = 1
            else:
                self.states[argv[-1]]['active'] = 'inactive'
        elif argv[1] == 'start':
            self.states.setdefault(argv[-1], {})['active'] = 'active'
        return subprocess.CompletedProcess(argv, code, output+'\n', 'injected failure' if code else '')


def put(root, name, text):
    path = root/name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    return path


def link(root, name, target):
    path = root/name
    path.parent.mkdir(parents=True, exist_ok=True)
    path.symlink_to(target)
    return path


def original(tmp_path, host=False):
    root, backup = tmp_path/'root', tmp_path/'backup'
    root.mkdir()
    put(root, 'usr/local/lib/dognav-time-sync/old.py', 'old service')
    put(root, 'etc/dognav-time-sync/config.json', '{"original":true}')
    put(root, 'etc/systemd/system/'+P, 'old unit')
    put(root, 'home/zhaolab/Code/build_bench/config.json', '{"clock_sync_service":false}')
    put(root, 'etc/vendor-private.conf', 'untouched')
    link(root, 'etc/systemd/system/multi-user.target.wants/'+P, '/etc/systemd/system/'+P)
    link(root, 'etc/systemd/system/sysinit.target.wants/'+T, '/usr/lib/systemd/system/'+T)
    states = {T: {'enabled': 'enabled', 'active': 'active'}, P: {'enabled': 'enabled', 'active': 'active'}}
    if host:
        put(root, 'usr/local/lib/dognav-host-clock/chronyd', 'old binary')
        put(root, 'etc/systemd/system/'+H, 'old host unit')
        put(root, 'var/lib/dognav-host-clock/drift', '12.0 0.4')
        link(root, 'etc/systemd/system/'+T, '/dev/null')
        states[T] = {'enabled': 'masked', 'active': 'inactive'}
        states[H] = {'enabled': 'enabled', 'active': 'active'}
        link(root, 'etc/systemd/system/multi-user.target.wants/'+H, '/etc/systemd/system/'+H)
    system = System(states)
    deployment.snapshot(backup, root, system)
    return root, backup, system


def partial_install(root, system):
    put(root, 'usr/local/lib/dognav-time-sync/new.py', 'partial replacement')
    put(root, 'etc/dognav-time-sync/config.json', '{"new":true}')
    put(root, 'etc/dognav-time-sync/chrony.conf', 'new clock settings')
    put(root, 'usr/local/lib/dognav-host-clock/chronyd', 'new binary')
    put(root, 'etc/systemd/system/'+H, 'new host unit')
    put(root, 'var/lib/dognav-host-clock/drift', 'changed drift')
    put(root, 'home/zhaolab/Code/build_bench/config.json', '{"clock_sync_service":true}')
    mask = root/'etc/systemd/system'/T
    if not mask.is_symlink():
        link(root, 'etc/systemd/system/'+T, '/dev/null')
    enabled = root/'etc/systemd/system/sysinit.target.wants'/T
    enabled.unlink(missing_ok=True)
    host_link = root/'etc/systemd/system/multi-user.target.wants'/H
    if not host_link.is_symlink():
        link(root, 'etc/systemd/system/multi-user.target.wants/'+H, '/etc/systemd/system/'+H)
    system.loaded.add(H)
    system.states[H] = {'active': 'active', 'enabled': 'enabled'}
    system.states[T]['active'] = 'inactive'


def test_failed_first_install_restores_files_absence_states_and_order(tmp_path):
    root, backup, system = original(tmp_path)
    partial_install(root, system)
    system.calls.clear()
    deployment.restore(backup, root, system)
    assert (root/'usr/local/lib/dognav-time-sync/old.py').read_text() == 'old service'
    assert not (root/'usr/local/lib/dognav-time-sync/new.py').exists()
    assert not (root/'usr/local/lib/dognav-host-clock').exists()
    assert not (root/'etc/dognav-time-sync/chrony.conf').exists()
    assert not (root/'var/lib/dognav-host-clock').exists()
    assert not (root/'etc/systemd/system/multi-user.target.wants'/H).is_symlink()
    assert not (root/'etc/systemd/system'/T).is_symlink()
    assert (root/'etc/systemd/system/sysinit.target.wants'/T).is_symlink()
    assert (root/'etc/vendor-private.conf').read_text() == 'untouched'
    assert (root/'home/zhaolab/Code/build_bench/config.json').read_text() == '{"clock_sync_service":false}'
    assert [cmd[-1] for cmd in system.calls if cmd[:2] == ['systemctl','stop']] == [P,H,T]
    assert [cmd[-1] for cmd in system.calls if cmd[:2] == ['systemctl','start']] == [T,P]
    assert system.states[H]['active'] == 'inactive'


def test_upgrade_rollback_preserves_original_mask_enablement_and_drift(tmp_path):
    root, backup, system = original(tmp_path, host=True)
    original_links = deployment.unit_links(root)
    partial_install(root, system)
    deployment.restore(backup, root, system)
    assert deployment.unit_links(root) == original_links
    assert (root/'usr/local/lib/dognav-host-clock/chronyd').read_text() == 'old binary'
    assert (root/'var/lib/dognav-host-clock/drift').read_text() == '12.0 0.4'
    assert [cmd[-1] for cmd in system.calls if cmd[:2] == ['systemctl','start']] == [H,P]
    assert system.states[T]['active'] == 'inactive'


def test_runtime_enablement_alias_and_disabled_active_are_preserved(tmp_path):
    root, backup, system = original(tmp_path)
    (root/'etc/systemd/system/sysinit.target.wants'/T).unlink()
    link(root, 'run/systemd/system/sysinit.target.wants/'+T, '/usr/lib/systemd/system/'+T)
    link(root, 'run/systemd/system/time-sync-alias.service', '/usr/lib/systemd/system/'+T)
    system.states[T]['enabled'] = 'enabled-runtime'
    system.states[P]['enabled'] = 'disabled'
    (root/'etc/systemd/system/multi-user.target.wants'/P).unlink()
    deployment.snapshot(backup, root, system)
    original_links = deployment.unit_links(root)
    partial_install(root, system)
    link(root, 'etc/systemd/system/multi-user.target.wants/'+P, '/etc/systemd/system/'+P)
    deployment.restore(backup, root, system)
    assert deployment.unit_links(root) == original_links
    assert system.states[P]['active'] == 'active'


def test_masked_but_active_service_restores_both_facts(tmp_path):
    root, backup, system = original(tmp_path)
    link(root, 'etc/systemd/system/'+T, '/dev/null')
    system.states[T]['enabled'] = 'masked'
    deployment.snapshot(backup, root, system)
    original_links = deployment.unit_links(root)
    partial_install(root, system)
    deployment.restore(backup, root, system)
    assert deployment.unit_links(root) == original_links
    assert system.states[T]['active'] == 'active'
    assert [cmd[-1] for cmd in system.calls if cmd[:2] == ['systemctl','start']] == [T,P]


def test_missing_old_ptp_unit_does_not_leave_dangling_new_enablement(tmp_path):
    root, backup = tmp_path/'root', tmp_path/'backup'
    root.mkdir()
    system = System({T: {'active':'active','enabled':'enabled'}})
    deployment.snapshot(backup, root, system)
    put(root, 'etc/systemd/system/'+P, 'new PTP')
    link(root, 'etc/systemd/system/multi-user.target.wants/'+P, '/etc/systemd/system/'+P)
    system.loaded.add(P)
    system.states[P] = {'active':'active','enabled':'enabled'}
    deployment.restore(backup, root, system)
    assert not (root/'etc/systemd/system'/P).exists()
    assert not (root/'etc/systemd/system/multi-user.target.wants'/P).is_symlink()
    assert system.states[P]['active'] == 'inactive'


def test_stop_failure_keeps_files_before_restoration(tmp_path):
    root, backup, system = original(tmp_path)
    partial_install(root, system)
    system.fail_stop = P
    with pytest.raises(RuntimeError, match='injected failure'):
        deployment.restore(backup, root, system)
    assert (root/'etc/dognav-time-sync/config.json').read_text() == '{"new":true}'
    assert (root/'usr/local/lib/dognav-host-clock/chronyd').read_text() == 'new binary'


@pytest.mark.parametrize('name', ['../../outside', '/etc/shadow', 'etc/unrelated'])
def test_unrelated_archive_path_is_rejected_before_files_removed(tmp_path, name):
    root, backup, system = original(tmp_path)
    with tarfile.open(backup/'previous.tar') as archive:
        state = archive.extractfile(deployment.METADATA).read()
    with tarfile.open(backup/'previous.tar', 'w') as archive:
        metadata = tarfile.TarInfo(deployment.METADATA)
        metadata.size = len(state)
        archive.addfile(metadata, io.BytesIO(state))
        member = tarfile.TarInfo(name)
        member.size = 1
        archive.addfile(member, io.BytesIO(b'x'))
    with pytest.raises(RuntimeError, match='Unexpected rollback archive path'):
        deployment.restore(backup, root, system)
    assert (root/'usr/local/lib/dognav-time-sync/old.py').read_text() == 'old service'
    assert (root/'etc/vendor-private.conf').read_text() == 'untouched'


def test_interrupted_snapshot_keeps_preceding_files_and_states_together(tmp_path, monkeypatch):
    root, backup, system = original(tmp_path)
    previous = (backup/'previous.tar').read_bytes()
    partial_install(root, system)
    def interrupted_replace(source, destination):
        raise OSError('simulated disk full before atomic commit')
    with monkeypatch.context() as patch:
        patch.setattr(deployment.os, 'replace', interrupted_replace)
        with pytest.raises(OSError, match='simulated disk full'):
            deployment.snapshot(backup, root, system)
    assert (backup/'previous.tar').read_bytes() == previous
    deployment.restore(backup, root, system)
    assert (root/'etc/dognav-time-sync/config.json').read_text() == '{"original":true}'
    assert system.states[T]['active'] == 'active'
    assert not (root/'usr/local/lib/dognav-host-clock').exists()


def test_old_two_file_snapshot_remains_restorable(tmp_path):
    root, backup, system = original(tmp_path)
    with tarfile.open(backup/'previous.tar') as archive:
        state = json.load(archive.extractfile(deployment.METADATA))
        files = [(member, archive.extractfile(member).read() if member.isfile() else None)
                 for member in archive.getmembers() if member.name != deployment.METADATA]
    (backup/'state.json').write_text(json.dumps(state))
    with tarfile.open(backup/'previous.tar', 'w') as archive:
        for member, data in files:
            archive.addfile(member, io.BytesIO(data) if data is not None else None)
    assert not deployment.has_metadata(backup)
    partial_install(root, system)
    deployment.restore(backup, root, system)
    assert (root/'etc/dognav-time-sync/config.json').read_text() == '{"original":true}'
