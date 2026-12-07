"""Receiver and two affine clock mappings. Only the robot relay needs CAP_NET_RAW."""
import csv
from collections import deque
import json
import math
import os
import secrets
import socket
import struct
import threading
import time
from pathlib import Path
from imu_relay import QUERY,REPLY,DATA,NATIVE

FIELDS=('session seq raw_ms extended_ms dog_rx_mono_ns host_rx_mono_ns host_rx_utc_ns '
        'mapped_utc_ns mapping_valid mapping_error_est_ns roll_raw pitch_raw yaw_raw '
        'gx_raw gy_raw gz_raw ax_raw ay_raw az_raw gx_rad_s gy_rad_s gz_rad_s payload_hex').split()

class Fit:
    """Bounded, centered least squares, input/output in ns."""
    def __init__(self):
        self.points=deque(maxlen=60);self.slope=1.;self.residual=0

    def add(self,x,y):
        if not self.points:
            self.x0,self.y0=x,y
            self.bias=0.
        self.points.append((x,y))
        n=len(self.points);x0,y0=self.points[0]
        xy=[(a-x0,b-y0) for a,b in self.points]
        mx=sum(a for a,b in xy)/n;my=sum(b for a,b in xy)/n
        var=sum((a-mx)**2 for a,b in xy)
        if var==0:return  # Keep the already-defined mapping if slope is unidentifiable.
        self.x0,self.y0=x0,y0
        self.slope=sum((a-mx)*(b-my) for a,b in xy)/var
        self.bias=my-self.slope*mx
        self.residual=max(abs(b-self.bias-self.slope*a) for a,b in xy)

    def healthy(self):
        return (len(self.points)>=5 and self.points[-1][0]-self.points[0][0]>=2e9
                and abs(self.slope-1)<.003 and self.residual<5e6)

    def at(self,x):
        return self.y0+round(self.slope*(x-self.x0)+self.bias)

class ImuClock:
    """Per relay session: native uint32 ms -> dog monotonic -> Thor UTC."""
    def __init__(self):
        self.device=Fit();self.link=Fit();self.previous=None
        self.best=None;self.last_anchor=0;self.rtt=0

    def probe(self,t1,t2,t3,m):
        self.rtt=(m-t1)-(t3-t2)
        self.link.add((t2+t3)//2,(t1+m)//2)
        self.last_anchor=m
        return self.rtt

    def sample(self,raw,dog,m,w):
        # Nearest signed modular difference: wrap advances, small backsteps stay negative.
        if self.previous is None:
            self.ext=raw
            self.device.add(raw*1_000_000,dog)
        else:
            self.ext+=((raw-self.previous+0x80000000)&0xffffffff)-0x80000000
        self.previous=raw;x=self.ext*1_000_000
        # Lowest-latency fit anchor per 250 ms device-time bin, not a sample filter.
        if self.best is None or x//250_000_000!=self.best[0]//250_000_000:
            if self.best is not None and self.best!=self.device.points[-1]:
                self.device.add(*self.best)
            self.best=(x,dog)
        elif dog-x<self.best[1]-self.best[0]:self.best=(x,dog)
        stamp=self.link.at(self.device.at(x))+w-m
        return self.ext,stamp

class Imu:
    def __init__(self,cfg,folder):
        self.cfg=cfg;self.folder=Path(folder);self.start_ns=None;self.error=None
        self.last=0.;self.saved=0;self.suspect=0;self.seq_gaps=0;self.malformed=0
        self.done=threading.Event();self.thread=None
        self.unit=cfg.get('imu_verified_gyro_unit')
        if self.unit not in (None,'deg/s','rad/s'):raise ValueError('Unsupported verified gyro unit')
        if self.unit and not cfg.get('imu_unit_evidence'):raise ValueError('Missing imu_unit_evidence')

    def start(self):
        self.thread=threading.Thread(target=self.run,daemon=True);self.thread.start()

    def stop(self):
        self.done.set()
        if self.thread:self.thread.join(5)
        if self.thread and self.thread.is_alive():raise RuntimeError('IMU worker failed to stop')

    def healthy(self):
        return self.last>0 and self.error is None

    def run(self):
        try:
            with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock, (self.folder/'imu.csv').open('x',newline='') as data, (self.folder/'imu_clock.csv').open('x',newline='') as anchors:
                sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,1<<20)
                sock.connect((self.cfg['imu_ip'],self.cfg['imu_port']));sock.settimeout(.1)
                writer=csv.writer(data);writer.writerow(FIELDS)
                cw=csv.writer(anchors);cw.writerow(['session','host_t1_mono_ns','dog_t2_mono_ns','dog_t3_mono_ns','host_t4_mono_ns','host_t4_utc_ns','rtt_ns','accepted'])
                nonce=secrets.randbits(64);pending=set();last_probe=flush=0
                clock=ImuClock();session=None;prevseq=None
                while not self.done.is_set():
                    now=time.monotonic_ns()
                    if now-last_probe>=400_000_000:
                        pending.add(now);sock.send(QUERY.pack(b'BBQ1',nonce,now));last_probe=now
                    try:b=sock.recv(65535)
                    except (socket.timeout,ConnectionRefusedError):continue
                    m=time.monotonic_ns();w=time.time_ns()
                    if b[:4]==b'BBR1' and len(b)==REPLY.size:
                        _,n,t1,t2,t3,sid=REPLY.unpack(b)
                        if n!=nonce or t1 not in pending:continue
                        pending.remove(t1)
                        if sid!=session:
                            session=sid;clock=ImuClock();prevseq=None
                        delay=clock.probe(t1,t2,t3,m)
                        cw.writerow([sid,t1,t2,t3,m,w,delay,1])
                        continue
                    if b[:4]!=b'BBD1' or len(b)<DATA.size+12+NATIVE.size:continue
                    _,n,sid,seq,dog=DATA.unpack_from(b);payload=b[DATA.size:]
                    if n!=nonce or sid!=session:continue
                    if payload[:4]!=b'\x01\x09\x01\x00':
                        self.malformed+=1;continue
                    raw,*v=NATIVE.unpack_from(payload,12)
                    ext,mapped=clock.sample(raw,dog,m,w)
                    estimate=round(clock.device.residual+clock.link.residual+abs(clock.rtt)/2+500_000)
                    if self.start_ns is not None and prevseq is not None and seq!=prevseq+1:self.seq_gaps+=1
                    prevseq=seq;self.last=m/1e9
                    if self.start_ns is not None and m>=self.start_ns:
                        si=[None]*3 if self.unit is None else [g*(math.pi/180 if self.unit=='deg/s' else 1) for g in v[3:6]]
                        writer.writerow([sid,seq,raw,ext,dog,m,w,mapped,1,estimate,*v,*si,payload.hex()])
                        self.saved+=1
                        self.suspect+=not (clock.device.healthy() and clock.link.healthy()
                            and 0<=clock.rtt<=10e6 and m-clock.last_anchor<1.5e9
                            and abs(dog-clock.device.at(ext*1_000_000))<10e6 and abs(mapped-w)<30e6
                            and all(map(math.isfinite,v)))
                    if m-flush>=1e9:
                        for f in (data,anchors):f.flush();os.fsync(f.fileno())
                        flush=m
                for f in (data,anchors):f.flush();os.fsync(f.fileno())
        except Exception as e:self.error=f'{type(e).__name__}: {e}'

def calibration_metadata(cfg):
    meta=dict(source='Lite3 body IMU, command 0x010901',frame='native body IMU axes',
              raw_ms='uint32 relative counter',acceleration='m/s^2 per SDK',attitude='degrees per SDK',
              gyro_sdk_declared='deg/s',gyro_empirical_unit=cfg.get('imu_verified_gyro_unit'),
              unit_evidence=cfg.get('imu_unit_evidence'),extrinsic_status='uncalibrated',
              mapping='device -> dog RX monotonic -> blackbox monotonic -> CLOCK_REALTIME',
              uncertainty='fit residuals + half RTT + half tick; not measured acquisition accuracy')
    if cfg.get('imu_extrinsic'):
        import numpy as np
        data=json.loads(Path(cfg['imu_extrinsic']).read_text());a=np.asarray(data['T_lidar_from_imu'],dtype=float)
        if (a.shape!=(4,4) or not np.isfinite(a).all() or not np.allclose(a[3],[0,0,0,1]) or
            not np.allclose(a[:3,:3].T@a[:3,:3],np.eye(3),atol=.001) or not np.isclose(np.linalg.det(a[:3,:3]),1,atol=.001)):
            raise ValueError('Invalid T_lidar_from_imu')
        meta.update(extrinsic_status='provided_not_independently_validated',T_lidar_from_imu=a.tolist(),translation_unit='meter',extrinsic_source=data.get('source'))
    return meta

def inspect_imu(folder):
    result=dict(samples=0,sequence_gaps=0,irregular_device_intervals=0,invalid_time=0,
                malformed=0,first_ns=None,last_ns=None,rate_hz=None,max_device_gap_ms=0)
    prev=None;first_ext=None;ext=None
    try:
        with (Path(folder)/'imu.csv').open() as f:
            for row in csv.DictReader(f):
                payload=bytes.fromhex(row['payload_hex'])
                if payload[:4]!=b'\x01\x09\x01\x00':result['malformed']+=1
                raw,*v=NATIVE.unpack_from(payload,12)
                ext=int(row['extended_ms']);seq=int(row['seq']);sid=int(row['session'])
                numbers=[float(row[k]) for k in FIELDS[10:19]]
                if raw!=int(row['raw_ms']) or numbers!=v or not all(map(math.isfinite,v)):result['malformed']+=1
                if prev is not None:
                    dt=ext-prev[2]
                    if sid!=prev[0] or seq!=prev[1]+1:result['sequence_gaps']+=max(1,seq-prev[1]-1) if sid==prev[0] else 1
                    if not 3<=dt<=7:result['irregular_device_intervals']+=1
                    result['max_device_gap_ms']=max(dt,result['max_device_gap_ms'])
                else:first_ext=ext
                prev=(sid,seq,ext);result['samples']+=1
                if row['mapping_valid']!='1':result['invalid_time']+=1;continue
                ns=int(row['mapped_utc_ns'])
                if result['last_ns'] is not None and ns<=result['last_ns']:result['invalid_time']+=1
                if result['first_ns'] is None:result['first_ns']=ns
                result['last_ns']=ns
        if first_ext is not None and ext>first_ext:result['rate_hz']=(result['samples']-1)*1000/(ext-first_ext)
        with (Path(folder)/'imu_clock.csv').open() as f:
            result['accepted_clock_probes']=sum(int(row['accepted']) for row in csv.DictReader(f))
    except (OSError,ValueError,KeyError,TypeError,struct.error) as e:
        result['error']=str(e)
    return result
