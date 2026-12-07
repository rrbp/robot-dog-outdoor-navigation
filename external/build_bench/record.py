#!/usr/bin/env python3
import argparse
import csv
from datetime import datetime
import json
import importlib.metadata
import os
from pathlib import Path
import queue
import re
import shutil
import signal
import subprocess
import threading
import time
import traceback
import sys
from zoneinfo import ZoneInfo
from PIL import Image
from common import ROOT, Helper, save_json, event
from lidar import calibration, status, PacketStats
from sync import discover, ClockSync

FIELDS=['stream','frame_id','device_us','global_us','sdk_system_us','receive_ns',
        'receive_monotonic_ns','global_valid','exposure_sdk','depth_scale_mm','pixel_sha256','path']

class Writer:
    def __init__(self,folder):
        self.folder=folder;self.queue=queue.Queue();self.error=None
        self.saved={'rgb':0,'depth':0};self.high_water=0
        self.directory_fds=[]
        self.thread=threading.Thread(target=self.run,daemon=True);self.thread.start()

    def put(self,item):
        self.queue.put(item);self.high_water=max(self.high_water,self.queue.qsize())

    def run(self):
        files={};last_sync=time.monotonic()
        try:
            writers={}
            for stream in ('rgb','depth'):
                if hasattr(os,'O_DIRECTORY'):
                    self.directory_fds.append(os.open(self.folder/stream,os.O_RDONLY|os.O_DIRECTORY))
                files[stream]=(self.folder/f'{stream}.csv').open('w',newline='')
                writers[stream]=csv.DictWriter(files[stream],FIELDS);writers[stream].writeheader()
            while True:
                item=self.queue.get()
                try:
                    if item is None:return
                    row,array=item;stream=row['stream']
                    relative=f"{stream}/{row['frame_id']:010d}.png"
                    path=self.folder/relative
                    temp=path.with_suffix('.png.tmp')
                    with temp.open('wb') as image_file:
                        Image.fromarray(array).save(image_file,format='PNG',compress_level=1)
                        image_file.flush();os.fsync(image_file.fileno())
                    temp.replace(path)
                    row['path']=relative;writers[stream].writerow(row);files[stream].flush()
                    self.saved[stream]+=1
                    if time.monotonic()-last_sync>=1:
                        for fd in self.directory_fds:os.fsync(fd)
                        for f in files.values():os.fsync(f.fileno())
                        last_sync=time.monotonic()
                finally:self.queue.task_done()
        except BaseException as e:
            self.error=f'{type(e).__name__}: {e}'
        finally:
            for fd in self.directory_fds:
                try:os.fsync(fd);os.close(fd)
                except OSError as e:self.error=str(e)
            for f in files.values():
                try:f.flush();os.fsync(f.fileno());f.close()
                except OSError as e:self.error=str(e)

    def stop(self):
        if self.thread.is_alive():self.queue.put(None)
        self.thread.join(timeout=30)
        if self.thread.is_alive():self.error='Writer did not finish within 30 seconds'

def stop_reason(free_gib,minimum,now,last_seen,timeout,writer_error):
    if writer_error:return 'write_failure: '+writer_error
    if free_gib<minimum:return f'low_disk: {free_gib:.2f} GiB'
    for sensor,last in last_seen.items():
        if now-last>timeout:return f'no_data: {sensor}'
    return None

def capture(cfg,folder,log):
    return Helper(['tcpdump','-i',cfg['interface'],'-n','-s','0','-B','32768','-U',
                   '-C',str(cfg['pcap_rotate_mb']),'-w',str(folder/'packets.pcap'),
                   '-Z',subprocess.check_output(['id','-un'],text=True).strip(),
                   f"(src host {cfg['lidar_ip']} and (udp port 2368 or udp port 2369)) or udp port 319 or udp port 320 or ether proto 0x88f7"],log)

def main():
    import fcntl
    parser=argparse.ArgumentParser()
    parser.add_argument('--name',required=True)
    parser.add_argument('--config',default=str(ROOT/'config.json'))
    parser.add_argument('--duration',type=float,help='Optional automatic stop, seconds after ready')
    parser.add_argument('--camera-only',action='store_true',help='Explicit RGB-D-only test; no lidar or PTP, dataset marked camera_only')
    parser.add_argument('--no-lidar',action='store_true',help='Record without lidar or PTP; keep body IMU unless disabled')
    parser.add_argument('--no-imu',action='store_true',help='Record legacy RGB-D + LiDAR only')
    args=parser.parse_args()
    if args.duration is not None and (not __import__('math').isfinite(args.duration) or args.duration<=0):
        parser.error('--duration must be positive and finite')
    # full controls JT128 and its PTP clock. Body IMU uses a separate wired relay.
    full=not (args.camera_only or args.no_lidar)
    with_imu=not (args.camera_only or args.no_imu)
    no_lidar_label='RGB-D + BODY IMU (no lidar)' if with_imu else 'CAMERA ONLY (no lidar)'
    if not re.fullmatch(r'[\w.-]{1,60}',args.name):parser.error('Scene name: letters, digits, Chinese, _, . or -; max 60')
    cfg=json.loads(Path(args.config).read_text(encoding='utf-8'))
    lock=(ROOT/'.record.lock').open('w')
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:raise SystemExit('Another recorder is running')
    root=Path(cfg['data_root']);root.mkdir(parents=True,exist_ok=True)
    if shutil.disk_usage(root).free<cfg['minimum_free_gib']*1024**3:raise SystemExit('Free disk below configured minimum')
    stamp=datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S_%f')
    folder=root/(f'{stamp}_{args.name}'+('' if full else ('_no_lidar' if with_imu else '_camera_only')));folder.mkdir()
    directories=['rgb','depth','calibration','diagnostics','previews']
    if full:directories+=['lidar','diagnostics/warmup']
    for name in directories:
        (folder/name).mkdir()
    print(f'DATASET={folder}',flush=True)
    manifest=dict(schema_version=1,state='preparing',mode='rgbd_lidar' if full else 'camera_only',
                  required_sensors=['rgb','depth','lidar'] if full else ['rgb','depth'],config=cfg,created_ns=time.time_ns(),
                  requested_duration_seconds=args.duration,cross_sensor_accuracy='unknown; not measured',
                  timezone='Asia/Shanghai',recording_started_ns=None)
    if with_imu:
        manifest.update(schema_version=2,mode='rgbd_lidar_body_imu' if full else 'rgbd_body_imu')
        manifest['required_sensors'].append('body_imu')
    manifest['software']=dict(python=sys.version,packages={n:importlib.metadata.version(n) for n in ('pyorbbecsdk2','numpy','Pillow')})
    events=(folder/'events.jsonl').open('w');syncfile=(folder/'sync.jsonl').open('w')
    stop=threading.Event()
    for s in (signal.SIGINT,signal.SIGTERM):signal.signal(s,lambda *_:stop.set())
    camera=None;clocks=None;cap=None;stats=None;writer=None;warm=None;warmstats=None
    imu=None
    reason='startup_failed';exit_code=1;sync_bad=False;sync_intervals=[];bad_since=None
    try:
        save_json(folder/'manifest.json',manifest)
        if full or with_imu:
            carrier=Path('/sys/class/net',cfg['interface'],'carrier')
            if carrier.exists() and carrier.read_text().strip()!='1':
                raise RuntimeError(f"No wired link on {cfg['interface']}; connect the robot and blackbox before recording")
        if with_imu:
            from imu import Imu, calibration_metadata
            save_json(folder/'calibration/body_imu.json',calibration_metadata(cfg))
            imu=Imu(cfg,folder);imu.start()
        if full or with_imu:manifest['network']=json.loads(subprocess.check_output(['ip','-j','addr','show',cfg['interface']],text=True))
        manifest['host_ntp']=subprocess.check_output(['timedatectl','show','-p','NTPSynchronized','-p','NTP'],text=True).strip()
        manifest['usb_topology']=subprocess.check_output(['lsusb','-t'],text=True)
        if full:manifest['lidar']=calibration(cfg['lidar_ip'],folder/'calibration')
        else:manifest['lidar']=dict(status='not_recorded',reason='explicit --no-lidar' if args.no_lidar else 'explicit camera-only mode')
        joint=dict(status='uncalibrated',transform=None)
        if cfg.get('joint_extrinsic') and not args.no_lidar:
            source=Path(cfg['joint_extrinsic']);data=json.loads(source.read_text())
            import numpy as np
            matrix=np.asarray(data['T_lidar_from_depth'],dtype=float)
            if matrix.shape!=(4,4) or not np.isfinite(matrix).all() or not np.allclose(matrix[3],[0,0,0,1]):
                raise ValueError('Joint extrinsic must contain finite 4x4 T_lidar_from_depth, meters')
            if not np.allclose(matrix[:3,:3].T@matrix[:3,:3],np.eye(3),atol=1e-3) or not np.isclose(np.linalg.det(matrix[:3,:3]),1,atol=1e-3):
                raise ValueError('Joint extrinsic rotation must be orthonormal with determinant +1')
            joint=dict(status='provided_not_independently_validated',translation_unit='meter',**data)
        save_json(folder/'calibration/joint_extrinsic.json',joint)
        if full:
            if cfg.get('clock_sync_service', False):
                manifest['ptp_discovery']=dict(managed_by_system_service=True)
            else:
                print('Checking existing PTP masters...',flush=True)
                manifest['ptp_discovery']=discover(cfg,folder/'diagnostics')
        ready_deadline=time.monotonic()+cfg['ready_timeout_seconds']
        manifest['time_reference']=dict(host='CLOCK_REALTIME',camera_global_timescale='Unix UTC',
            precision_note='PTP status/offset and transport latency are not cross-sensor acquisition accuracy')
        if full:
            if cfg.get('clock_sync_service', False):
                sys.path.insert(0, '/home/zhaolab/outdoor_navigation/application/capture')
                from time_sync_client import ServiceClockSync
                clocks=ServiceClockSync(cfg,folder/'diagnostics')
            else:
                clocks=ClockSync(cfg,folder/'diagnostics')
            clocks.start()
            manifest['time_reference'].update(phc_timescale='TAI',utc_tai_offset_seconds=clocks.offset,
                leap_seconds=clocks.leaps,lidar_packet_timescale='TAI encoded in JT128 calendar/microsecond fields',
                lidar_raw_to_utc_subtract_seconds=clocks.offset)
        from camera import Camera
        camera=Camera(cfg);manifest['camera']=camera.info
        save_json(folder/'calibration/camera.json',camera.calibration)
        if full:
            warm=capture(cfg,folder/'diagnostics/warmup',folder/'diagnostics/warmup_tcpdump.log')
            warmstats=PacketStats(folder/'diagnostics/warmup',cfg['lidar_ip'],clocks.offset)
            warmstats.local_mac=Path('/sys/class/net',cfg['interface'],'address').read_text().strip().replace(':','')
        deadline=ready_deadline;next_check=0;current={}
        last_global_good={'rgb':False,'depth':False}
        while not stop.is_set() and time.monotonic()<deadline:
            for row,_ in camera.read():
                last_global_good[row['stream']]=bool(row['global_valid'])
            now=time.monotonic()
            if now<next_check:continue
            next_check=now+1;current=dict(state='not_recorded')
            if full:
                warmstats.poll()
                if warmstats.foreign_masters:raise RuntimeError('New PTP master appeared during warmup')
                try:current=status(cfg['lidar_ip'])
                except Exception as e:current=dict(state='unavailable',error=str(e))
            camera_received=all(camera.last_seen.get(s,0)>0 for s in ('rgb','depth'))
            good=all(last_global_good.values())
            if imu and imu.error:raise RuntimeError('IMU: '+imu.error)
            lidar_received=not full or (warmstats.counts[2368] and warmstats.counts[2369])
            packet_sane=not full or (warmstats.last_lidar_us is not None and abs(time.time_ns()//1000-warmstats.last_lidar_us)<2_000_000)
            event(syncfile,'warmup',lidar=current,phc=clocks.phc_status() if clocks else None,camera_valid=good,packet_utc_sane=packet_sane if full else None,imu_ready=imu.healthy() if imu else None)
            if imu:print(f'IMU receiving={imu.healthy()}',flush=True)
            print(f"Waiting: camera_valid={good}"+(f" lidar={current['state']} PHC={clocks.phc_status()} packet_UTC={packet_sane}" if full else ' '+no_lidar_label),flush=True)
            if camera_received and lidar_received and (not imu or imu.healthy()):break
        else:
            raise RuntimeError('Stopped before ready' if stop.is_set() else 'Timed out waiting for sensor data')
        if warm:warm.stop();warm=None;warmstats.close();warmstats=None
        writer=Writer(folder)
        if full:
            cap=capture(cfg,folder/'lidar',folder/'diagnostics/tcpdump.log')
            stats=PacketStats(folder/'lidar',cfg['lidar_ip'],clocks.offset)
            stats.local_mac=Path('/sys/class/net',cfg['interface'],'address').read_text().strip().replace(':','')
            # tcpdump starts asynchronously. Confirm both UDP streams before the
            # formal camera interval; draining frames prevents a stale backlog.
            capture_deadline=time.monotonic()+cfg['no_data_seconds']
            while time.monotonic()<capture_deadline and not stop.is_set():
                for _ in camera.read():pass
                stats.poll()
                if not cap.alive():raise RuntimeError('tcpdump_exited_before_recording')
                if stats.counts[2368] and stats.counts[2369]:break
            else:raise RuntimeError('Stopped or lidar capture did not become ready')
        if imu and imu.error:raise RuntimeError('IMU: '+imu.error)
        start=time.monotonic();manifest.update(state='recording',recording_started_ns=time.time_ns())
        if imu:imu.start_ns=round(start*1e9)
        save_json(folder/'manifest.json',manifest)
        baseline=camera.counts.copy();basegaps=camera.gaps.copy();last_counts=baseline.copy();last_packets=0
        last_seen=dict(rgb=start,depth=start);next_check=start+1;last_poll=start
        if full:last_seen['lidar']=start
        imu_n=imu_suspect=0
        if imu:last_seen['body_imu']=start
        base_clock=time.time()-time.monotonic()
        bad_camera_interval=False
        print(('开始录制 / RECORDING' if full else no_lidar_label)+' — Ctrl+C to stop',flush=True)
        while not stop.is_set():
            for row,array in camera.read():
                writer.put((row,array));last_seen[row['stream']]=time.monotonic()
                if not row['global_valid']:
                    last_global_good[row['stream']]=False
                    bad_camera_interval=True
                else:last_global_good[row['stream']]=True
            now=time.monotonic()
            if now<next_check:continue
            elapsed=now-last_poll;last_poll=now;next_check=now+1
            packets=0;current=dict(state='not_recorded')
            if full:
                stats.poll();stats.flush_to_disk();packets=stats.counts[2368]
                if packets>last_packets:last_seen['lidar']=now
                try:current=status(cfg['lidar_ip'])
                except Exception as e:current=dict(state='unavailable',error=str(e))
            clock_step=abs((time.time()-time.monotonic())-base_clock)>.01
            base_clock=time.time()-time.monotonic()
            packet_sane=not full or (stats.last_lidar_us is not None and abs(time.time_ns()//1000-stats.last_lidar_us)<2_000_000)
            camera_fresh=all(now-last_seen[s]<1 for s in ('rgb','depth'))
            healthy=(not full or (current['state']=='locked' and clocks.healthy())) and all(last_global_good.values()) and camera_fresh and not clock_step and not bad_camera_interval and packet_sane
            if imu:
                if imu.error:raise RuntimeError('IMU receiver/write failure: '+imu.error)
                last_seen['body_imu']=imu.last
                healthy=healthy and imu.healthy() and imu.suspect==imu_suspect
                print(f'IMU {(imu.saved-imu_n)/max(elapsed,.001):.1f} Hz | seq gaps={imu.seq_gaps} clock_anomalies={imu.suspect}',flush=True)
                imu_n,imu_suspect=imu.saved,imu.suspect
            event(syncfile,'sample',lidar=current,phc=clocks.phc_status() if clocks else None,camera_valid=last_global_good.copy(),healthy=healthy,clock_step=clock_step,packet_utc_sane=packet_sane if full else None,imu_clock_anomalies=imu.suspect if imu else None)
            if not healthy and bad_since is None:
                sync_bad=True;bad_since=time.time_ns();event(events,'sync_lost',lidar=current)
            if healthy and bad_since is not None:
                sync_intervals.append([bad_since,time.time_ns()]);bad_since=None;event(events,'sync_restored')
            bad_camera_interval=False
            free=shutil.disk_usage(folder).free/1024**3
            rates={s:(camera.counts[s]-last_counts[s])/max(elapsed,.001) for s in baseline}
            lidar_text=f"LiDAR {(packets-last_packets)/max(elapsed,.001):.0f} pkt/s gaps={stats.missing} PTP={current['state']} | " if full else no_lidar_label+' | '
            print(f"{now-start:7.1f}s RGB {rates['rgb']:4.1f} Depth {rates['depth']:4.1f} fps | "+lidar_text+
                  f"frames_gap={sum(camera.gaps[s]-basegaps[s] for s in basegaps)} queue={writer.queue.qsize()} sync={healthy} free={free:.1f}GiB",flush=True)
            last_counts=camera.counts.copy();last_packets=packets
            reason=stop_reason(free,cfg['minimum_free_gib'],now,last_seen,cfg['no_data_seconds'],writer.error)
            if cap and not cap.alive():reason='tcpdump_exited'
            if stats and stats.foreign_masters:reason=f'foreign_ptp_master: {sorted(stats.foreign_masters)}'
            if reason:raise RuntimeError(reason)
            if args.duration and now-start>=args.duration:
                reason='duration_completed';break
        else:reason='user_stop'
        manifest['camera_captured']={s:camera.counts[s]-baseline[s] for s in baseline}
        manifest['camera_device_gaps']={s:camera.gaps[s]-basegaps[s] for s in baseline}
        exit_code=0
    except Exception as e:
        reason=str(e);event(events,'error',message=reason,traceback=traceback.format_exc())
        print(f'ERROR: {reason}',flush=True)
    finally:
        manifest['recording_ended_ns']=time.time_ns()
        for name,resource in [('body_imu',imu),('camera',camera),('capture',cap),('warmup',warm),('clocks',clocks)]:
            if resource:
                try:resource.stop()
                except Exception as e:event(events,'cleanup_error',resource=name,error=str(e));exit_code=1
        if imu:
            manifest['body_imu']=dict(saved=imu.saved,invalid_mapping=0,clock_anomalies=imu.suspect,relay_gap_events=imu.seq_gaps,error=imu.error)
            if imu.error:exit_code=1
        if writer:
            # Keep the manifest field for existing readers; this queue has no capacity limit.
            writer.stop();manifest['writer']=dict(saved=writer.saved,queue_overflows=0,
                high_water=writer.high_water,error=writer.error,remaining=writer.queue.qsize())
            if writer.error:exit_code=1
        if stats:
            try:stats.poll();manifest['live_lidar']=stats.result()
            except Exception as e:
                event(events,'cleanup_error',resource='pcap_statistics',error=str(e));exit_code=1
            finally:stats.close()
        if warmstats:warmstats.close()
        if bad_since:sync_intervals.append([bad_since,manifest['recording_ended_ns']])
        manifest.update(state='complete' if exit_code==0 else 'failed',stop_reason=reason,
                        synchronization_lost=sync_bad,sync_bad_intervals_ns=sync_intervals)
        event(events,'stopped',reason=reason);events.close();syncfile.close()
        save_json(folder/'manifest.json',manifest)
        from check_dataset import check
        try:
            report=check(folder);print(report['summary'],flush=True)
            if report['status']!='pass' and exit_code==0:exit_code=2
        except Exception as e:print(f'Quality check failed: {e}',flush=True);exit_code=1
    return exit_code

if __name__=='__main__':
    raise SystemExit(main())
