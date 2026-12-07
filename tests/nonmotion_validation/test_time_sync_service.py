"""Unprivileged lifecycle/installation-copy checks; no PTP or robot commands."""
import ast
import importlib.util
import json
from pathlib import Path
import subprocess
import sys
import tempfile

PROJECT=Path('/home/zhaolab/outdoor_navigation')
RECORDER=Path('/home/zhaolab/Code/build_bench')
OUTPUT=PROJECT/'runs/nov17_evening_review_20261117/sync/preinstall_checks'
sys.dont_write_bytecode=True
sys.path.insert(0,str(RECORDER))
spec=importlib.util.spec_from_file_location('service_under_test', PROJECT/'application/live/time_sync_service.py')
module=importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)

with tempfile.TemporaryDirectory(prefix='dognav-clock-test-') as temporary:
    directory=Path(temporary)
    config=dict(interface='enP2p1s0',phc='/dev/ptp0',lidar_ip='192.168.1.201',ptp_domain=0,ptp_discovery_seconds=10)
    (directory/'config.json').write_text(json.dumps(config))
    module.CONFIG=directory/'config.json'
    module.LOGS=directory
    module.STATUS=directory/'status.json'
    notices=[]
    module.notify=notices.append
    module.host_clock_status=lambda *args: dict(ready=True, reason='host_clock_ready', selected_ntp_source='test-only')
    module.discover=lambda *args: {'foreign_masters':[]}
    module.carrier_present=lambda *args: True
    clock_calls=[]
    class Clock:
        offset=37
        leaps={'source':'test-only'}
        def __init__(self,*args): pass
        def start(self): clock_calls.append('start')
        def stop(self): clock_calls.append('stop')
        def phc_status(self): return dict(ready=True,offset_ns=10,ptp_port='MASTER')
        def healthy(self): return True
    module.ClockSync=Clock
    reads=[0]
    def device_status(*args):
        reads[0]+=1
        return dict(state='free_run' if reads[0]==1 else 'locked',master_offset_ns=20)
    module.status=device_status
    def advance(*args):
        if reads[0]==1:
            assert any(message.startswith('READY=1') for message in notices)
            assert not json.loads(module.STATUS.read_text())['ready']
        else:
            module.running=False
    original_sleep=module.time.sleep
    module.time.sleep=advance
    module.main()
    module.time.sleep=original_sleep
    assert len([message for message in notices if message.startswith('READY=1')])==1
    assert clock_calls==['start','stop']
    final=json.loads(module.STATUS.read_text())
    assert final['phase']=='stopped' and not final['ready']

    stage=directory/'installed'
    stage.mkdir()
    replacements={
      'common.py':[("['sudo', '-n', sys.executable, str(ROOT/'privileged.py'), *command]", "[sys.executable, str(ROOT/'privileged.py'), *command]")],
      'sync.py':[("['sudo','-n','pmc','-u','-b','0','-s',self.socket,settings]", "['pmc','-u','-b','0','-i','/run/dognav-time-sync/pmc','-s',self.socket,settings]"),
                 ("self.runtime=ROOT/'.runtime';self.runtime.mkdir(exist_ok=True)", "self.runtime=Path('/var/lib/dognav-time-sync/runtime');self.runtime.mkdir(exist_ok=True)")],
      'privileged.py':[("sys.stdin.buffer.read(1)", "os.read(sys.stdin.fileno(), 1)")],
    }
    for name in ['sync.py','common.py','privileged.py','lidar.py']:
        text=(RECORDER/name).read_text()
        for before,after in replacements.get(name,[]):
            assert text.count(before)==1
            text=text.replace(before,after)
        ast.parse(text)
        (stage/name).write_text(text)
    check="from pathlib import Path; import common; h=common.Helper(['/usr/bin/true'],Path('helper.log')); h.process.wait(timeout=5); h.stop(); assert h.process.returncode==0"
    subprocess.run([sys.executable,'-c',check],cwd=stage,check=True,timeout=10)

OUTPUT.mkdir(exist_ok=True)
result=dict(lifecycle='passed: supervisor announces alive once; navigation not ready before locked; owned helpers stop and final status clears',
            installed_copy='passed: exact sudo/storage replacements parse, harmless child executes and stops without sudo',
            root_installation_performed=False,ptp_processes_started=False,robot_commands_sent=0)
(OUTPUT/'service_preinstall_checks.json').write_text(json.dumps(result,indent=2))
print(json.dumps(result))
