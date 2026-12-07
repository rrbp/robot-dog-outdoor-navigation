from pathlib import Path
import subprocess,json,hashlib,datetime,time
OUT=Path('/home/zhaolab/outdoor_navigation/runs/nov17_evening_review_20261117/sync/post_install_1857');OUT.mkdir(parents=True,exist_ok=True)
def cmd(args):
 r=subprocess.run(args,text=True,capture_output=True);return dict(returncode=r.returncode,stdout=r.stdout,stderr=r.stderr)
tz=datetime.timezone(datetime.timedelta(hours=8));result={'observed_bj':datetime.datetime.now(tz).isoformat(),'status':json.loads(Path('/run/dognav-time-sync/status.json').read_text())}
result['status_age_s']=(time.monotonic_ns()-result['status']['host_mono_ns'])/1e9
result['interface']={name:(Path('/sys/class/net/enP2p1s0')/name).read_text().strip() for name in ['carrier','operstate','flags']}
result['sha256']={str(p):hashlib.sha256(p.read_bytes()).hexdigest() for p in [Path('/usr/local/lib/dognav-time-sync/time_sync_service.py'),Path('/home/zhaolab/outdoor_navigation/application/live/time_sync_service.py')]}
result['services']=cmd(['systemctl','show','dognav-time-sync.service','dognav-host-clock.service','-p','MainPID','-p','NRestarts','-p','ActiveState','-p','SubState'])
result['enabled']=cmd(['systemctl','is-enabled','systemd-timesyncd.service','chrony.service','chronyd.service','dognav-host-clock.service','dognav-time-sync.service'])
kernel=cmd(['journalctl','-k','-b','-o','json','--no-pager'])
result['kernel_link_events']=[]
for row in kernel['stdout'].splitlines():
 j=json.loads(row)
 if 'enP2p1s0' in j.get('MESSAGE','') and 'link ' in j['MESSAGE']:
  result['kernel_link_events'].append(dict(bj=datetime.datetime.fromtimestamp(int(j['__REALTIME_TIMESTAMP'])/1e6,tz).isoformat(),monotonic_s=int(j['__MONOTONIC_TIMESTAMP'])/1e6,message=j['MESSAGE']))
result['processes']=[line for line in cmd(['ps','-eo','pid,ppid,stat,etime,args'])['stdout'].splitlines() if any(word in line for word in ['ptp4l','phc2sys','tcpdump','time_sync_service.py'])]
result['log_files']=[p.name for p in Path(result['status']['log_directory']).iterdir()]
(OUT/'snapshot.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
print(json.dumps(result,ensure_ascii=False,indent=2))
