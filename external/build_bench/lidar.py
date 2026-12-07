"""Read-only JT128 PTC queries and streaming classic Ethernet PCAP inspection."""
import calendar
import csv
import hashlib
import io
import math
import os
import re
import socket
import struct
from collections import Counter
from pathlib import Path

def exact(sock, n):
    out = bytearray()
    while len(out) < n:
        part = sock.recv(n-len(out))
        if not part:
            raise ConnectionError('PTC closed before complete response')
        out.extend(part)
    return bytes(out)

def ptc(ip, command, payload=b''):
    if command not in (5, 6, 7, 9, 0x3a):
        raise ValueError('Only read-only PTC commands are allowed')
    with socket.create_connection((ip, 9347), timeout=1.5) as s:
        s.sendall(b'Gt'+bytes([command, 0])+struct.pack('!I', len(payload))+payload)
        h = exact(s, 8)
        n = int.from_bytes(h[4:8], 'big')
        if h[:3] != b'Gt'+bytes([command]) or h[3] or n > 1024*1024:
            raise ValueError(f'Invalid PTC response {h.hex()}')
        return exact(s, n)

def status(ip):
    raw = ptc(ip, 9)
    if len(raw) != 63:
        raise ValueError('Short JT128 status')
    # JT128's status field is offset 52; the generic XT32 layout uses offset 48.
    code = raw[52]
    d = ptc(ip, 6, b'\x01')
    return dict(state={0:'free_run',1:'tracking',2:'locked',3:'frozen'}.get(code,'unknown'),
                code=code, master_offset_ns=struct.unpack('!q',d[:8])[0] if len(d)==24 else None,
                raw_status_hex=raw.hex(), raw_diagnostics_hex=d.hex())

def calibration(ip, folder):
    raw = ptc(ip,5)
    (folder/'lidar_angles.raw').write_bytes(raw)
    lines=raw.splitlines(keepends=True)
    if len(lines)<129:raise ValueError('Short JT128 angle calibration')
    csv_bytes=b''.join(lines[:129])
    checksum=lines[129].strip() if len(lines)>129 else b''
    if re.fullmatch(rb'[0-9a-fA-F]{64}',checksum):
        if hashlib.sha256(csv_bytes).hexdigest().encode()!=checksum.lower():
            raise ValueError('JT128 angle calibration checksum mismatch')
        csv_bytes+=lines[129]
    (folder/'lidar_angles.csv').write_bytes(csv_bytes)
    rows = list(csv.DictReader(io.StringIO(csv_bytes.decode('ascii'))))
    channels = [int(r['Channel']) for r in rows if r.get('Channel','').isdigit()]
    if sorted(channels) != list(range(1,129)):
        raise ValueError('JT128 factory calibration must contain channels 1..128')
    for r in rows[:128]:
        if not all(math.isfinite(float(r[k])) for k in ('Elevation','Azimuth')):
            raise ValueError('Nonfinite lidar calibration angle')
    inv = ptc(ip,7)
    strings=[s.decode('ascii') for s in re.findall(rb'[\x20-\x7e]{4,}',inv)]
    return dict(model='JT128', ip=ip, calibration_sha256=hashlib.sha256(raw).hexdigest(),
                calibration_channels=128, inventory_raw_hex=inv.hex(),
                serial_number=strings[0] if strings else None,inventory_ascii_fields=strings,
                lock_threshold_us=int.from_bytes(ptc(ip,0x3a),'big'))

def ethernet(packet):
    if len(packet)<14:
        return None
    offset, kind = 14, int.from_bytes(packet[12:14],'big')
    while kind in (0x8100,0x88a8) and len(packet)>=offset+4:
        kind=int.from_bytes(packet[offset+2:offset+4],'big'); offset+=4
    if kind==0x88f7:
        return ('ptp',None,packet[offset:])
    if kind!=0x0800 or len(packet)<offset+20 or packet[offset+9]!=17:
        return None
    ihl=(packet[offset]&15)*4
    if ihl<20 or len(packet)<offset+ihl+8:
        return None
    if int.from_bytes(packet[offset+6:offset+8],'big') & 0x3fff:
        return None
    src=socket.inet_ntoa(packet[offset+12:offset+16])
    port=int.from_bytes(packet[offset+ihl+2:offset+ihl+4],'big')
    length=int.from_bytes(packet[offset+ihl+4:offset+ihl+6],'big')
    return (port,src,packet[offset+ihl+8:offset+ihl+length])

def jt128(payload):
    """UDP v1.4: extract packet time and sequence; preserve all bytes in PCAP."""
    if len(payload)<12 or payload[:4]!=b'\xee\xff\x01\x04':
        raise ValueError('Unsupported lidar UDP protocol')
    channels, blocks, flags = payload[6], payload[7], payload[11]
    unit=3+bool(flags&0x10)+bool(flags&0x20)+bool(flags&0x40)
    tail=12+blocks*(2+channels*unit)+4+(17 if flags&4 else 0)
    needed=tail+26+(4 if flags&1 else 0)+(22 if flags&2 else 0)+4+(32 if flags&8 else 0)
    if len(payload)!=needed:
        raise ValueError(f'Unexpected v1.4 packet size {len(payload)} != {needed}')
    utc=payload[tail+15:tail+21]
    micros=struct.unpack_from('<I',payload,tail+21)[0]
    if utc[0]:
        epoch=calendar.timegm((1900+utc[0],*utc[1:],0,0,0))
    else:
        epoch=int.from_bytes(utc[2:6],'big')
    seq=struct.unpack_from('<I',payload,tail+26)[0] if flags&1 else None
    return seq,epoch*1000000+micros

class PcapReader:
    def __init__(self, path):
        self.file=Path(path).open('rb'); self.ready=False
        self.truncated=0

    def read(self):
        f=self.file
        if not self.ready:
            h=f.read(24)
            if len(h)<24:
                self.truncated=1
                f.seek(0); return
            formats={b'\xd4\xc3\xb2\xa1':('<',1000),b'\xa1\xb2\xc3\xd4':('>',1000),
                     b'\x4d\x3c\xb2\xa1':('<',1),b'\xa1\xb2\x3c\x4d':('>',1)}
            if h[:4] not in formats:
                raise ValueError('Not classic PCAP')
            self.endian,self.ns_factor=formats[h[:4]]
            if struct.unpack_from(self.endian+'I',h,20)[0]!=1:
                raise ValueError('PCAP must have Ethernet link type')
            self.ready=True
            self.truncated=0
        while True:
            pos=f.tell(); h=f.read(16)
            if len(h)<16:
                f.seek(pos); self.truncated=int(bool(h)); return
            sec,sub,n,original=struct.unpack(self.endian+'IIII',h)
            if n>1024*1024:
                raise ValueError('Invalid PCAP packet length')
            data=f.read(n)
            if len(data)<n:
                f.seek(pos); self.truncated=1; return
            self.truncated=0
            yield sec*1000000000+sub*self.ns_factor,data,n!=original

    def close(self):
        self.file.close()

class PacketStats:
    def __init__(self, folder, ip, tai_offset=0):
        self.folder=Path(folder); self.ip=ip; self.readers={}; self.counts=Counter()
        self.tai_offset=tai_offset
        self.previous=None; self.missing=0; self.reordered=0; self.duplicates=0
        self.parse_errors=0; self.snaplen_truncations=0; self.first_ns=None; self.last_ns=None
        self.last_main_ns=None; self.first_lidar_us=None; self.last_lidar_us=None
        self.first_lidar_raw_us=None;self.last_lidar_raw_us=None
        self.max_gap_ns=0; self.sample_offsets=[]
        self.foreign_masters=set(); self.local_mac=None

    def poll(self):
        paths=sorted(self.folder.glob('packets.pcap*'),key=lambda p:int(p.name[12:] or 0))
        for p in paths:
            if p not in self.readers:self.readers[p]=PcapReader(p)
            for ns,packet,truncated in self.readers[p].read():
                self.snaplen_truncations+=truncated
                item=ethernet(packet)
                if not item:continue
                port,ip,data=item
                if port in (319,320,'ptp') and len(data)>=34 and (data[0]&15) in (0,8,11):
                    if self.local_mac is not None and packet[6:12].hex()!=self.local_mac:
                        self.foreign_masters.add(data[20:28].hex())
                if ip!=self.ip or port not in (2368,2369):continue
                self.counts[port]+=1
                if self.first_ns is None:self.first_ns=ns
                self.last_ns=ns
                if port!=2368:continue
                if self.last_main_ns:self.max_gap_ns=max(self.max_gap_ns,ns-self.last_main_ns)
                self.last_main_ns=ns
                try:seq,t=jt128(data)
                except (ValueError,struct.error,OverflowError):
                    self.parse_errors+=1;continue
                if self.first_lidar_raw_us is None:self.first_lidar_raw_us=t
                self.last_lidar_raw_us=t
                t-=self.tai_offset*1000000
                if self.first_lidar_us is None:self.first_lidar_us=t
                self.last_lidar_us=t
                if self.counts[2368]%1000==1:self.sample_offsets.append(ns//1000-t)
                if seq is not None and self.previous is not None:
                    delta=(seq-self.previous)&0xffffffff
                    if delta==0:self.duplicates+=1
                    elif delta<0x80000000:self.missing+=delta-1
                    else:self.reordered+=1
                self.previous=seq

    def result(self):
        return dict(packets=dict(self.counts),sequence_missing=self.missing,
                    sequence_duplicates=self.duplicates,sequence_reorder_or_reset=self.reordered,
                    parse_errors=self.parse_errors,snaplen_truncations=self.snaplen_truncations,
                    incomplete_records=sum(r.truncated for r in self.readers.values()),
                    first_receive_ns=self.first_ns,last_receive_ns=self.last_ns,
                    first_lidar_utc_us=self.first_lidar_us,last_lidar_utc_us=self.last_lidar_us,
                    first_lidar_raw_us=self.first_lidar_raw_us,last_lidar_raw_us=self.last_lidar_raw_us,
                    raw_to_utc_subtract_seconds=self.tai_offset,
                    max_receive_gap_ms=self.max_gap_ns/1e6,
                    sampled_receive_minus_lidar_us=self.sample_offsets,pcap_files=len(self.readers))

    def close(self):
        for r in self.readers.values():r.close()

    def flush_to_disk(self):
        """Bound the page-cache-only window of tcpdump's already flushed packets."""
        for r in self.readers.values():os.fdatasync(r.file.fileno())
        fd=os.open(self.folder,os.O_RDONLY|os.O_DIRECTORY)
        try:os.fsync(fd)
        finally:os.close(fd)
