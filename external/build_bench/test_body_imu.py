import csv,json,math,socket,tempfile,threading,time,unittest
from pathlib import Path
from imu import Imu,inspect_imu
from imu_relay import QUERY,REPLY,DATA,NATIVE
from check_imu_rotation import evaluate

class BodyImuTest(unittest.TestCase):
    def test_new_mode_requires_imu_and_common_coverage(self):
        from check_dataset import check
        with tempfile.TemporaryDirectory() as d:
            f=Path(d);(f/'manifest.json').write_text(json.dumps(dict(state='failed',
                mode='rgbd_lidar_body_imu',recording_started_ns=None,
                config={'lidar_ip':'192.168.1.201','fps':15})))
            report=check(f)
            self.assertEqual(report['status'],'needs_check')
            self.assertEqual(report['body_imu']['samples'],0)
            self.assertIsNone(report['common_coverage'])
            self.assertTrue(any('Body IMU' in item for item in report['storage_issues']))

    def test_distinct_clocks_wrap_packet_loss_and_stalled_probes(self):
        srv=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);srv.bind(('127.0.0.1',0));srv.setblocking(False)
        quit=threading.Event();lose=threading.Event();ignore_probes=threading.Event()
        def robot():
            base=time.monotonic_ns();seq=0;peer=None
            def dog(t):return 7650000000000+int((t-base)*1.00012)
            while not quit.is_set():
                now=time.monotonic_ns()
                try:
                    b,peer=srv.recvfrom(128);_,nonce,t1=QUERY.unpack(b)
                    if not ignore_probes.is_set():srv.sendto(REPLY.pack(b'BBR1',nonce,t1,dog(now),dog(time.monotonic_ns()),99),peer)
                except BlockingIOError:pass
                if peer and now>=base+seq*5000000:
                    if not lose.is_set():
                        raw=(0xfffffff0+seq*5)&0xffffffff
                        payload=b'\x01\x09\x01\0'+bytes(8)+NATIVE.pack(raw,0,0,0,90,0,0,0,0,9.81)
                        srv.sendto(DATA.pack(b'BBD1',nonce,99,seq,dog(now))+payload,peer)
                    seq+=1
                time.sleep(.0005)
        t=threading.Thread(target=robot);t.start()
        try:
            with tempfile.TemporaryDirectory() as d:
                f=Path(d);i=Imu(dict(imu_ip='127.0.0.1',imu_port=srv.getsockname()[1]),f);i.start()
                try:
                    deadline=time.monotonic()+10
                    while not i.healthy() and time.monotonic()<deadline:time.sleep(.025)
                    self.assertTrue(i.healthy(),i.error);i.start_ns=time.monotonic_ns()
                    time.sleep(.3);lose.set();time.sleep(.04);lose.clear();time.sleep(.3)
                    ignore_probes.set();time.sleep(2)
                    self.assertFalse(i.healthy());self.assertGreater(i.bad,0)
                finally:i.stop()
                self.assertIsNone(i.error);r=inspect_imu(f)
                self.assertGreater(r['sequence_gaps'],0);self.assertGreater(r['invalid_time'],0)
                self.assertGreater(r['max_device_gap_ms'],10);self.assertEqual(r['malformed'],0)
                with (f/'imu.csv').open() as fp:
                    row=next(csv.DictReader(fp));self.assertEqual(row['gx_rad_s'],'')
                    self.assertEqual(float(row['gx_raw']),90.)
                    self.assertGreater(int(row['extended_ms']),0xffffffff)
                    self.assertLess(abs(int(row['mapped_utc_ns'])-int(row['host_rx_utc_ns'])),20000000)
        finally:quit.set();t.join();srv.close()

    def test_known_angle_discriminates_radians_from_degrees(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'imu.csv'
            for unit,speed in [('deg/s',90.),('rad/s',math.pi/2)]:
                with p.open('w',newline='') as f:
                    w=csv.writer(f);w.writerow(['extended_ms','seq','session','gz_raw'])
                    for i in range(401):w.writerow([i*5,i,1,.01+(speed if i>=200 else 0)])
                self.assertEqual(evaluate(p,'z',90,1,2)['candidate_unit'],unit)

if __name__=='__main__':unittest.main()
