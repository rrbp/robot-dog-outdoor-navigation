import re
import subprocess
import time
from pathlib import Path
from common import Helper, ROOT
from lidar import PcapReader, ethernet

def utc_offset():
    path=Path('/usr/share/zoneinfo/leap-seconds.list')
    text=path.read_text(); now=time.time()+2208988800
    expiry=re.search(r'^#@\s+(\d+)',text,re.M)
    if not expiry or now>=int(expiry[1]):
        raise RuntimeError('System leap-seconds.list expired; update tzdata before recording')
    values=[(int(a),int(b)) for a,b in re.findall(r'^(\d+)\s+(\d+)',text,re.M) if int(a)<=now]
    return max(values)[1],dict(source=str(path),expires_unix=int(expiry[1])-2208988800)

def discover(cfg, folder):
    for name in ('ptp4l','phc2sys'):
        if subprocess.run(['pgrep','-x',name],stdout=subprocess.DEVNULL).returncode==0:
            raise RuntimeError(f'{name} already running; refusing to compete')
    capture=folder/'ptp_discovery.pcap'
    h=Helper(['tcpdump','-i',cfg['interface'],'-n','-s','0','-U','-w',str(capture),
              '-Z',subprocess.check_output(['id','-un'],text=True).strip(),
              'udp port 319 or udp port 320 or ether proto 0x88f7'],folder/'discovery.log')
    try:
        time.sleep(cfg['ptp_discovery_seconds'])
        if not h.alive():raise RuntimeError('PTP discovery tcpdump failed')
    finally:h.stop()
    reader=PcapReader(capture); masters=set()
    try:
        for _,packet,_ in reader.read():
            item=ethernet(packet)
            if item and (item[0] in (319,320,'ptp')) and len(item[2])>=34:
                data=item[2]
                if data[0]&15 in (0,8,11):masters.add(data[20:28].hex())
    finally:reader.close()
    if masters:raise RuntimeError(f'Existing PTP master detected: {sorted(masters)}')
    return dict(observation_seconds=cfg['ptp_discovery_seconds'],foreign_masters=[])

class ClockSync:
    def __init__(self,cfg,folder):
        self.cfg=cfg;self.folder=folder;self.helpers=[]
        self.offset,self.leaps=utc_offset()
        self.runtime=ROOT/'.runtime';self.runtime.mkdir(exist_ok=True)
        # Keep UNIX socket names below sockaddr_un's 108-byte limit.
        self.socket='/tmp/build-bench-ptp-'+str(__import__('os').getuid())

    def start(self):
        conf=self.folder/'ptp4l.conf'
        conf.write_text(f'''[global]
domainNumber {self.cfg['ptp_domain']}
ptp_minor_version 0
network_transport UDPv4
delay_mechanism E2E
time_stamping hardware
serverOnly 1
priority1 128
priority2 128
clockClass 248
clockAccuracy 0xfe
offsetScaledLogVariance 0xffff
utc_offset {self.offset}
timeSource 0x50
uds_address {self.socket}
uds_ro_address {self.socket}ro
logging_level 6
''')
        self.helpers.append(Helper(['ptp4l','-i',self.cfg['interface'],'-f',str(conf),'-m','-q'],self.folder/'ptp4l.log'))
        settings=(f'SET GRANDMASTER_SETTINGS_NP clockClass 248 clockAccuracy 0xfe '
                  f'offsetScaledLogVariance 0xffff currentUtcOffset {self.offset} leap61 0 leap59 0 '
                  'currentUtcOffsetValid 1 ptpTimescale 1 timeTraceable 0 frequencyTraceable 0 timeSource 0x50')
        for _ in range(8):
            time.sleep(.5)
            r=subprocess.run(['sudo','-n','pmc','-u','-b','0','-s',self.socket,settings],
                             capture_output=True,text=True,timeout=3)
            if 'RESPONSE MANAGEMENT GRANDMASTER_SETTINGS_NP' in r.stdout:
                (self.folder/'grandmaster_settings.txt').write_text(r.stdout);break
        else:raise RuntimeError('Could not set valid UTC offset in PTP announcements')
        # The r8126 driver resets the link/PHC while enabling timestamping.
        # Wait until that initialization has finished before disciplining the PHC.
        deadline=time.monotonic()+20
        while time.monotonic()<deadline:
            data=(self.folder/'ptp4l.log').read_text(errors='replace')
            if re.search(r'port 1 .* to MASTER ',data):break
            if not self.helpers[0].alive():raise RuntimeError('ptp4l exited during initialization')
            time.sleep(.25)
        else:raise RuntimeError('PTP port did not become MASTER')
        self.helpers.append(Helper(['phc2sys','-s','CLOCK_REALTIME','-c',self.cfg['phc'],
                                    '-O',str(self.offset),'-R','1','-N','5','-S','0.5','-m','-q'],self.folder/'phc2sys.log'))
        deadline=time.monotonic()+15
        while time.monotonic()<deadline:
            if self.phc_status()['ready']:break
            if not all(h.alive() for h in self.helpers):raise RuntimeError('PTP helper exited; inspect logs')
            time.sleep(.25)
        else:raise RuntimeError('PHC did not converge to host time')

    def phc_status(self):
        path=self.folder/'phc2sys.log'
        if not path.exists():return dict(ready=False,offset_ns=None)
        data=path.read_text(errors='replace')[-4096:]
        rows=re.findall(r'\[([\d.]+)\].*?offset\s+(-?\d+)\s+s(\d+)',data)
        ready=len(rows)>=3 and all(abs(int(r[1]))<100000 and int(r[2])>=2 for r in rows[-3:])
        fresh=bool(rows) and time.monotonic()-float(rows[-1][0])<4
        return dict(ready=ready and fresh,offset_ns=int(rows[-1][1]) if rows else None)

    def healthy(self):
        return all(h.alive() for h in self.helpers) and len(self.helpers)==2 and self.phc_status()['ready']

    def stop(self):
        for h in reversed(self.helpers):h.stop()
