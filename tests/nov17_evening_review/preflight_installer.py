"""Run only installer file generation/validation, with no service or clock writes."""
from pathlib import Path
import subprocess

project = Path(__file__).resolve().parents[2]
source = (project/'application/scripts/install_time_sync_service.sh').read_text()
body = source.split('# Generate every installed file and validate it before stopping the old unit.\n', 1)[1]
body = body.split('# --check asks the kernel', 1)[0]
# Production chown is root-only; this fixture owns only its temporary stage.
assert body.count('os.chown(path, 0, 0)') == 1
body = body.replace('os.chown(path, 0, 0)', 'os.chown(path, os.getuid(), os.getgid())')
prefix = f'''#!/usr/bin/env bash
set -euo pipefail
project={project}
unit=dognav-time-sync.service
host_unit=dognav-host-clock.service
'''
result = subprocess.run(['bash'], input=prefix+body, text=True, capture_output=True)
report = project/'runs/nov17_evening_review_20261117/sync/installer_preflight.log'
report.write_text(result.stdout+result.stderr+f'\nexit_code={result.returncode}\n')
print(result.stdout, end='')
print(result.stderr, end='')
print(f'Preflight log: {report}')
raise SystemExit(result.returncode)
