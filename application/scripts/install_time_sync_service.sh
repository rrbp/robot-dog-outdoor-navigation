#!/usr/bin/env bash
# Root-only transactional install; --rollback restores the preceding deployment.
set -euo pipefail
if [[ ${EUID} -ne 0 ]]; then
  echo "Run: sudo bash /home/zhaolab/outdoor_navigation/application/scripts/install_time_sync_service.sh" >&2
  exit 1
fi
project=/home/zhaolab/outdoor_navigation
destination=/usr/local/lib/dognav-time-sync
backup=/var/lib/dognav-time-sync/rollback
unit=dognav-time-sync.service
host_unit=dognav-host-clock.service
deployment="$project/application/scripts/time_sync_deployment.py"
exec 9>/run/lock/dognav-time-sync-install.lock
flock -n 9 || { echo 'Another time synchronization install/rollback is running.' >&2; exit 1; }
restore_legacy() {
  [[ -f "$backup/previous.tar" ]] || { echo 'No previous installation snapshot.' >&2; return 1; }
  tar -tf "$backup/previous.tar" >/dev/null || return
  if [[ $(systemctl show -p LoadState --value "$unit") == loaded ]]; then
    systemctl stop "$unit" || return
  fi
  /usr/bin/python3 - <<'PY'
from pathlib import Path
import shutil
for name in ['/usr/local/lib/dognav-time-sync', '/etc/dognav-time-sync']:
    path = Path(name)
    if path.exists(): shutil.rmtree(path)
Path('/etc/systemd/system/dognav-time-sync.service').unlink(missing_ok=True)
PY
  tar -xpf "$backup/previous.tar" -C /
  # Old versions have no gate controller. Remove only this service's own table.
  if nft list table inet dognav_ptp >/dev/null 2>&1; then
    nft delete table inet dognav_ptp
  fi
  systemctl daemon-reload
  if [[ $(cat "$backup/enabled") == enabled ]]; then
    systemctl enable "$unit"
  else
    systemctl disable "$unit" 2>/dev/null || true
  fi
  if [[ $(cat "$backup/active") == active ]]; then
    systemctl start --no-block "$unit"
  fi
  echo 'Restored preceding time synchronization installation.'
}
restore_previous() {
  if /usr/bin/python3 "$deployment" has-metadata --backup "$backup" || [[ -f "$backup/state.json" ]]; then
    /usr/bin/python3 "$deployment" restore --backup "$backup"
    echo 'Restored preceding clock files, unit masks, enablement and running states.'
  else
    restore_legacy
  fi
}
if [[ ${1:-} == --rollback ]]; then
  restore_previous
  exit 0
fi
bash -n "$0"
for command in nft ptp4l phc2sys pmc tcpdump systemd-analyze tar dpkg-deb sha256sum ldd; do
  command -v "$command" >/dev/null || { echo "Missing dependency: $command" >&2; exit 1; }
done
for other in chrony.service chronyd.service ntp.service ntpsec.service openntpd.service; do
  if systemctl is-active --quiet "$other"; then
    echo "Another clock owner is active: $other; stop it through its owner before installation." >&2
    exit 1
  fi
done
if pgrep -f '[r]ecord.py' >/dev/null; then
  echo 'Finish the current recording before installing the shared clock service.' >&2
  exit 1
fi
# Generate every installed file and validate it before stopping the old unit.
stage=$(mktemp -d /var/tmp/dognav-time-sync.XXXXXX)
trap 'rm -rf -- "$stage"' EXIT
install -d -m 0755 "$stage/lib"
install -m 0644 "$project/application/live/time_sync_service.py" "$stage/lib/"
install -m 0644 "$project/application/live/clock_control.py" "$stage/lib/"
install -m 0644 "$project/application/live/host_clock.py" "$stage/lib/"
DOGNAV_STAGE="$stage" /usr/bin/python3 - <<'PY'
from pathlib import Path
import ast
import hashlib
import json
import os

source = Path('/home/zhaolab/Code/build_bench')
target = Path(os.environ['DOGNAV_STAGE'])/'lib'
manifest = {}
for name in ['sync.py', 'common.py', 'privileged.py', 'lidar.py']:
    original = (source/name).read_text()
    installed = original
    # The service already runs as root. Remove only sudo prefixes from the
    # installed copies; the recorder's synchronization calculations are intact.
    if name == 'common.py':
        before = "['sudo', '-n', sys.executable, str(ROOT/'privileged.py'), *command]"
        assert installed.count(before) == 1
        installed = installed.replace(before, "[sys.executable, str(ROOT/'privileged.py'), *command]")
    if name == 'sync.py':
        before = "['sudo','-n','pmc','-u','-b','0','-s',self.socket,settings]"
        assert installed.count(before) == 1
        installed = installed.replace(before, "['pmc','-u','-b','0','-i','/run/dognav-time-sync/pmc','-s',self.socket,settings]")
        before = "self.runtime=ROOT/'.runtime';self.runtime.mkdir(exist_ok=True)"
        assert installed.count(before) == 1
        installed = installed.replace(before, "self.runtime=Path('/var/lib/dognav-time-sync/runtime');self.runtime.mkdir(exist_ok=True)")
    if name == 'privileged.py':
        # A raw descriptor read avoids Python's buffered-stdin shutdown lock
        # when a short-lived helper exits before the lifeline pipe is closed.
        before = "sys.stdin.buffer.read(1)"
        assert installed.count(before) == 1
        installed = installed.replace(before, "os.read(sys.stdin.fileno(), 1)")
    ast.parse(installed)
    path = target/name
    path.write_text(installed)
    os.chown(path, 0, 0)
    os.chmod(path, 0o644)
    manifest[name] = {'recorder_sha256':hashlib.sha256(original.encode()).hexdigest(),
                      'installed_sha256':hashlib.sha256(installed.encode()).hexdigest()}
for name in ['time_sync_service.py', 'clock_control.py', 'host_clock.py']:
    manifest[name] = {'installed_sha256': hashlib.sha256((target/name).read_bytes()).hexdigest()}
(target/'source_manifest.json').write_text(json.dumps(manifest, indent=2))
configuration = json.loads((source/'config.json').read_text())
service_config = {key:configuration[key] for key in ['interface','phc','lidar_ip','ptp_domain','ptp_discovery_seconds']}
service_config.update(chronyc='/usr/local/lib/dognav-host-clock/chronyc',
                      chrony_socket='/run/dognav-host-clock/chronyd.sock')
(target.parent/'config.json').write_text(json.dumps(service_config, indent=2)+'\n')
for path in target.glob('*.py'):
    ast.parse(path.read_text(), filename=str(path))
PY
PYTHONPATH="$stage/lib" /usr/bin/python3 -B -c 'import time_sync_service, clock_control, host_clock, sync, common, lidar'
# Deploy official Ubuntu binaries without replacing the distro's time-daemon
# packages. Verify the pinned package before extraction and every shared library.
bundle="$project/third_party/chrony_binary/chrony_4.5-1ubuntu4.2_arm64.deb"
echo "503d1f389dde1d540ae6f2c98bdac98040c70a2ce7d8da1458a8e04cd9dad1fd  $bundle" | sha256sum -c -
dpkg-deb -x "$bundle" "$stage/chrony-package"
install -d -m 0755 "$stage/host-clock"
install -m 0755 "$stage/chrony-package/usr/sbin/chronyd" "$stage/host-clock/chronyd"
install -m 0755 "$stage/chrony-package/usr/bin/chronyc" "$stage/host-clock/chronyc"
install -m 0644 "$project/third_party/chrony_binary/source.json" "$stage/host-clock/source_manifest.json"
install -m 0644 "$stage/chrony-package/usr/share/doc/chrony/copyright" "$stage/host-clock/copyright"
install -m 0644 "$project/application/live/wait_ptp_stopped.py" "$stage/host-clock/wait_ptp_stopped.py"
DOGNAV_STAGE="$stage" /usr/bin/python3 - <<'PY'
import ast
import hashlib
import json
import os
from pathlib import Path
directory = Path(os.environ['DOGNAV_STAGE'])/'host-clock'
helper = directory/'wait_ptp_stopped.py'
ast.parse(helper.read_text(), filename=str(helper))
manifest = directory/'source_manifest.json'
data = json.loads(manifest.read_text())
data['wait_ptp_stopped_sha256'] = hashlib.sha256(helper.read_bytes()).hexdigest()
manifest.write_text(json.dumps(data, indent=2)+'\n')
PY
for executable in chronyd chronyc; do
  ldd "$stage/host-clock/$executable" > "$stage/$executable.libraries"
  if grep -q 'not found' "$stage/$executable.libraries"; then
    cat "$stage/$executable.libraries" >&2
    exit 1
  fi
done
install -m 0644 "$project/application/config/chrony_host_clock.conf" "$stage/chrony.conf"
"$stage/host-clock/chronyd" -p -f "$stage/chrony.conf" > "$stage/chrony.parsed"
install -m 0644 "$project/application/systemd/dognav-time-sync.service" "$stage/$unit"
install -m 0644 "$project/application/systemd/dognav-host-clock.service" "$stage/$host_unit"
# Validate the unit graph with staged executables, then install the original unit.
install -d "$stage/verify"
cp "$stage/$unit" "$stage/verify/$unit"
sed "s|/usr/local/lib/dognav-host-clock/chronyd|$stage/host-clock/chronyd|" "$stage/$host_unit" > "$stage/verify/$host_unit"
systemd-analyze verify "$stage/verify/$unit" "$stage/verify/$host_unit"
# --check asks the kernel to validate the exact hook/action without applying it.
nft --check -f - <<'NFT'
add table inet dognav_ptp_preflight
add chain inet dognav_ptp_preflight output { type filter hook output priority -10; policy accept; }
add rule inet dognav_ptp_preflight output oifname "enP2p1s0" udp dport { 319, 320 } drop
delete table inet dognav_ptp_preflight
NFT
# Keep one durable rollback snapshot, outside the application repository.
install -d -o root -g root -m 0700 "$backup"
/usr/bin/python3 "$deployment" snapshot --backup "$backup"
on_failure() {
  result=$?
  trap - ERR
  echo 'Installation failed; restoring the preceding deployment.' >&2
  restore_previous || echo 'Rollback failed; inspect the time synchronization unit before retrying.' >&2
  exit "$result"
}
trap on_failure ERR
on_signal() {
  trap - ERR INT TERM
  echo 'Installation interrupted; restoring the preceding deployment.' >&2
  restore_previous || echo 'Rollback failed; inspect the time synchronization unit before retrying.' >&2
  exit "$1"
}
trap 'on_signal 130' INT
trap 'on_signal 143' TERM
if [[ $(systemctl show -p LoadState --value "$unit") == loaded ]]; then
  systemctl stop "$unit"
fi
if [[ $(systemctl show -p LoadState --value "$host_unit") == loaded ]]; then
  systemctl stop "$host_unit"
fi
if pgrep -x ptp4l >/dev/null || pgrep -x phc2sys >/dev/null; then
  echo 'An existing helper remains; stop it through its owner before installation.' >&2
  false
fi
install -d -o root -g root -m 0755 "$destination" /etc/dognav-time-sync /var/lib/dognav-time-sync/runtime
install -d -o root -g root -m 0755 /usr/local/lib/dognav-host-clock
install -o root -g root -m 0644 "$stage"/lib/* "$destination/"
install -o root -g root -m 0755 "$stage/host-clock/chronyd" "$stage/host-clock/chronyc" /usr/local/lib/dognav-host-clock/
install -o root -g root -m 0644 "$stage/host-clock/source_manifest.json" /usr/local/lib/dognav-host-clock/
install -o root -g root -m 0644 "$stage/host-clock/copyright" /usr/local/lib/dognav-host-clock/
install -o root -g root -m 0644 "$stage/host-clock/wait_ptp_stopped.py" /usr/local/lib/dognav-host-clock/
install -o root -g root -m 0644 "$stage/config.json" /etc/dognav-time-sync/config.json
install -o root -g root -m 0644 "$stage/chrony.conf" /etc/dognav-time-sync/chrony.conf
install -o root -g root -m 0644 "$stage/$unit" "/etc/systemd/system/$unit"
install -o root -g root -m 0644 "$stage/$host_unit" "/etc/systemd/system/$host_unit"
# Mask only this former clock owner. Its vendor unit and configuration remain
# unchanged; the snapshot records the original mask/enablement/running state.
systemctl stop systemd-timesyncd.service
systemctl disable systemd-timesyncd.service
systemctl mask systemd-timesyncd.service
systemctl daemon-reload
systemctl enable "$host_unit" "$unit"
systemctl start "$host_unit" "$unit"
for started in "$host_unit" "$unit"; do
  systemctl is-active --quiet "$started"
done
/usr/bin/python3 - <<'PY'
from pathlib import Path
import json
path = Path('/home/zhaolab/Code/build_bench/config.json')
configuration = json.loads(path.read_text())
configuration['clock_sync_service'] = True
path.write_text(json.dumps(configuration, indent=2)+'\n')
PY
trap - ERR INT TERM
echo 'Enabled shared clock synchronization; inspect readiness before field startup.'
echo 'Host clock: /usr/local/lib/dognav-host-clock/chronyc tracking'
echo 'Host clock logs: journalctl -u dognav-host-clock.service -f'
echo 'Status: cat /run/dognav-time-sync/status.json'
echo 'Logs: journalctl -u dognav-time-sync.service -f'
echo 'Rollback: sudo bash /home/zhaolab/outdoor_navigation/application/scripts/install_time_sync_service.sh --rollback'
