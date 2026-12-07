"""Failure-path and format tests; no camera, sudo, or network needed."""
import csv
import hashlib
import json
from pathlib import Path
import struct
import tempfile
import threading
import time
import unittest
from unittest.mock import patch
import numpy as np
from PIL import Image
from record import Writer, stop_reason, FIELDS
from lidar import PcapReader, jt128, status, PacketStats
from check_dataset import check

class RecorderTests(unittest.TestCase):
    def test_depth_lossless_and_index(self):
        with tempfile.TemporaryDirectory() as d:
            folder=Path(d)
            for s in ('rgb','depth'):(folder/s).mkdir()
            original=np.array([[0,1,255],[256,65534,65535]],dtype=np.uint16)
            w=Writer(folder,2)
            w.put((dict(stream='depth',frame_id=8,pixel_sha256=hashlib.sha256(original.tobytes()).hexdigest()),original))
            w.stop()
            self.assertIsNone(w.error)
            with Image.open(folder/'depth/0000000008.png') as im:
                np.testing.assert_array_equal(original,np.asarray(im).astype(np.uint16))
            with (folder/'depth.csv').open() as f:self.assertEqual(len(list(csv.DictReader(f))),1)

    def test_real_writer_failure_is_reported(self):
        with tempfile.TemporaryDirectory() as d:
            folder=Path(d);(folder/'depth').mkdir();(folder/'rgb').mkdir()
            with patch.object(Image.Image,'save',side_effect=OSError('injected disk full')):
                w=Writer(folder,2);w.put((dict(stream='depth',frame_id=1),np.zeros((2,2),np.uint16)))
                w.stop()
            self.assertIn('injected disk full',w.error)
            self.assertIn('write_failure',stop_reason(10,5,10,{'depth':10},5,w.error))

    def test_bounded_queue_reports_overflow(self):
        with tempfile.TemporaryDirectory() as d:
            folder=Path(d)
            for stream in ('rgb','depth'):(folder/stream).mkdir()
            entered=threading.Event();release=threading.Event();original=Image.Image.save
            def slow_save(image,*args,**kwargs):
                entered.set();release.wait(2);return original(image,*args,**kwargs)
            with patch.object(Image.Image,'save',slow_save):
                w=Writer(folder,1);array=np.zeros((2,2),np.uint16)
                w.put((dict(stream='depth',frame_id=1),array));self.assertTrue(entered.wait(2))
                w.put((dict(stream='depth',frame_id=2),array));w.put((dict(stream='depth',frame_id=3),array))
                self.assertEqual(w.dropped,1);release.set();w.stop()
            self.assertEqual(w.saved['depth'],2);self.assertIsNone(w.error)

    def test_sensor_timeout_and_disk_threshold(self):
        self.assertEqual(stop_reason(4.99,5,10,{'lidar':10},5,None),'low_disk: 4.99 GiB')
        self.assertEqual(stop_reason(100,5,10.1,{'lidar':5},5,None),'no_data: lidar')
        self.assertIsNone(stop_reason(5,5,10,{'lidar':5},5,None))

    def test_partial_pcap_record_can_resume(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'x.pcap';packet=b'12345678'
            p.write_bytes(struct.pack('<IHHIIII',0xa1b2c3d4,2,4,0,0,65535,1)+struct.pack('<IIII',1,2,8,8)+packet[:3])
            r=PcapReader(p);self.assertEqual(list(r.read()),[]);self.assertEqual(r.truncated,1)
            with p.open('ab') as f:f.write(packet[3:])
            self.assertEqual(list(r.read()),[(1000002000,packet,False)]);self.assertEqual(r.truncated,0);r.close()
            p.write_bytes(bytes(8));r=PcapReader(p)
            self.assertEqual(list(r.read()),[]);self.assertEqual(r.truncated,1);r.close()

    def test_jt128_optional_sections_and_utc(self):
        packet=bytearray(1100);packet[:12]=bytes.fromhex('eeff01048900800200040123')
        tail=1044;packet[tail+15:tail+21]=bytes([126,10,30,12,0,0])
        struct.pack_into('<I',packet,tail+21,123456);struct.pack_into('<I',packet,tail+26,4294967295)
        seq,t=jt128(packet);self.assertEqual(seq,4294967295);self.assertEqual(t%1000000,123456)
        with self.assertRaises(ValueError):jt128(packet[:-1])

    def test_jt128_status_is_not_xt32_layout(self):
        raw=bytearray(63);raw[52]=2
        with patch('lidar.ptc',side_effect=[bytes(raw),struct.pack('!q',-1234)+bytes(16)]):
            self.assertEqual(status('unused')['state'],'locked')

    def test_pcap_sequence_wrap_and_tai_conversion(self):
        with tempfile.TemporaryDirectory() as d:
            folder=Path(d);payload=bytearray(1100);payload[:12]=bytes.fromhex('eeff01048900800200040123')
            tail=1044;payload[tail+15:tail+21]=bytes([126,10,30,12,0,37])
            struct.pack_into('<I',payload,tail+21,123456)
            raw_time=jt128(payload)[1]
            ip=bytearray(20);ip[0]=0x45;ip[9]=17;ip[12:16]=bytes([192,168,1,201])
            header=bytes(12)+bytes.fromhex('0800')+ip+struct.pack('!HHHH',10000,2368,1108,0)
            with (folder/'packets.pcap0').open('wb') as f:
                f.write(struct.pack('<IHHIIII',0xa1b2c3d4,2,4,0,0,65535,1))
                for seq in (0xffffffff,0):
                    struct.pack_into('<I',payload,tail+26,seq);data=header+payload
                    f.write(struct.pack('<IIII',(raw_time-37000000)//1000000,123900,len(data),len(data))+data)
            stats=PacketStats(folder,'192.168.1.201',37);stats.poll();r=stats.result();stats.close()
            self.assertEqual(r['sequence_missing'],0);self.assertEqual(r['packets'][2368],2)
            self.assertEqual(r['last_lidar_utc_us'],raw_time-37000000)

    def test_offline_checker_detects_modified_depth_pixels(self):
        with tempfile.TemporaryDirectory() as d:
            folder=Path(d)
            for name in ('rgb','depth','lidar','calibration','diagnostics'):(folder/name).mkdir()
            raw=b'Channel,Elevation,Azimuth\n'+b''.join(f'{i},0,0\n'.encode() for i in range(1,129))
            raw+=hashlib.sha256(raw).hexdigest().encode()+b'\n'
            (folder/'calibration/lidar_angles.raw').write_bytes(raw)
            (folder/'calibration/lidar_angles.csv').write_bytes(raw)
            (folder/'calibration/camera.json').write_text(json.dumps({'depth_to_rgb':{'rotation':np.eye(3).reshape(-1).tolist()}}))
            (folder/'calibration/joint_extrinsic.json').write_text('{"status":"uncalibrated"}')
            manifest=dict(config=dict(width=2,height=2,fps=15,lidar_ip='192.168.1.201'),state='complete',
                          recording_started_ns=1,synchronization_lost=False,
                          lidar={'calibration_sha256':hashlib.sha256(raw).hexdigest()},
                          writer={'saved':{'rgb':2,'depth':2}})
            (folder/'manifest.json').write_text(json.dumps(manifest))
            (folder/'sync.jsonl').write_text('{"event":"sample","healthy":true}\n')
            for stream in ('rgb','depth'):
                with (folder/f'{stream}.csv').open('w',newline='') as f:
                    writer=csv.DictWriter(f,FIELDS);writer.writeheader()
                    for i in (1,2):
                        array=np.full((2,2) if stream=='depth' else (2,2,3),i,dtype=np.uint16 if stream=='depth' else np.uint8)
                        path=f'{stream}/{i}.png';Image.fromarray(array).save(folder/path)
                        writer.writerow(dict(stream=stream,frame_id=i,global_us=i*66667,global_valid=1,
                                             depth_scale_mm=1,pixel_sha256=hashlib.sha256(array.tobytes()).hexdigest(),path=path))
            # Minimal valid Ethernet PCAP containing both required UDP ports.
            payload=bytearray(1100);payload[:12]=bytes.fromhex('eeff01048900800200040123')
            payload[1059:1065]=bytes([126,10,30,12,0,0])
            ip=bytearray(20);ip[0]=0x45;ip[9]=17;ip[12:16]=bytes([192,168,1,201])
            with (folder/'lidar/packets.pcap0').open('wb') as f:
                f.write(struct.pack('<IHHIIII',0xa1b2c3d4,2,4,0,0,65535,1))
                for port,data in ((2368,payload),(2369,b'x'*99)):
                    packet=bytes(12)+bytes.fromhex('0800')+ip+struct.pack('!HHHH',10000,port,len(data)+8,0)+data
                    f.write(struct.pack('<IIII',jt128(payload)[1]//1000000,0,len(packet),len(packet))+packet)
            (folder/'diagnostics/tcpdump.log').write_text('0 packets dropped by kernel\n')
            self.assertEqual(check(folder)['status'],'pass')
            Image.fromarray(np.zeros((2,2),np.uint16)).save(folder/'depth/1.png')
            report=check(folder)
            self.assertEqual(report['status'],'needs_check')
            self.assertEqual(len(report['streams']['depth']['file_errors']),1)
            Image.fromarray(np.ones((2,2),np.uint16)).save(folder/'depth/1.png')
            for relative in ('lidar/packets.pcap0','calibration/lidar_angles.raw','calibration/lidar_angles.csv'):
                (folder/relative).unlink()
            self.assertEqual(check(folder)['status'],'needs_check')
            manifest['mode']='camera_only';(folder/'manifest.json').write_text(json.dumps(manifest))
            camera_report=check(folder)
            self.assertEqual(camera_report['status'],'pass')
            self.assertEqual(camera_report['lidar']['status'],'not_recorded')
            with (folder/'depth.csv').open() as f:rows=list(csv.DictReader(f))
            rows[0]['global_us']='0';rows[0]['global_valid']='0'
            with (folder/'depth.csv').open('w',newline='') as f:
                writer=csv.DictWriter(f,FIELDS);writer.writeheader();writer.writerows(rows)
            clock_report=check(folder)
            self.assertEqual(clock_report['clock_synchronization']['status'],'needs_check')
            self.assertEqual(clock_report['storage_integrity'],'verified')
            with (folder/'depth.csv').open('a') as f:f.write('depth,broken\n')
            self.assertEqual(check(folder)['storage_integrity'],'needs_check')

if __name__=='__main__':unittest.main()
