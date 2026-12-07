#!/usr/bin/env python3
"""Offline full-file verification. No camera, network or root permissions required."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import re
import numpy as np
from PIL import Image
from common import save_json
from lidar import PacketStats

def check(folder):
    folder=Path(folder);manifest=json.loads((folder/'manifest.json').read_text())
    cfg=manifest['config'];issues=[];storage_issues=[];streams={}
    full=('lidar' in manifest['required_sensors'] if 'required_sensors' in manifest
          else manifest.get('mode','rgbd_lidar')!='camera_only')
    for stream in ('rgb','depth'):
        path=folder/f'{stream}.csv'
        rows=[]
        if path.exists():
            with path.open() as f:rows=list(csv.DictReader(f))
        errors=[];gaps=0;previous=None;first=None;last=None;bad_time=0;prior_global=0;time_count=0
        depth_valid=[];scale=set()
        for i,row in enumerate(rows):
            try:
                index=int(row['frame_id']);g=int(row['global_us']);global_valid=int(row['global_valid'])
            except (TypeError,ValueError,KeyError) as e:
                errors.append(dict(path=f'{stream}.csv row {i+2}',error='Incomplete/invalid index row: '+str(e)))
                continue
            if previous is not None and index!=previous+1:gaps+=max(1,index-previous-1)
            previous=index
            time_count+=1
            if g<=prior_global or not global_valid:bad_time+=1
            prior_global=g
            if first is None:first=g
            last=g
            try:
                p=(folder/row['path']).resolve()
                if not p.is_relative_to(folder.resolve()):raise ValueError('Image path escapes dataset')
                with Image.open(p) as im:
                    array=np.asarray(im)
                    if stream=='depth':
                        if im.mode not in ('I;16','I;16L','I'):raise ValueError('Not uint16 PNG')
                        if array.min()<0 or array.max()>65535:raise ValueError('Depth outside uint16')
                        array=array.astype(np.uint16)
                        scale.add(float(row['depth_scale_mm']))
                    elif im.mode!='RGB':raise ValueError('Not RGB PNG')
                    expected=(cfg['height'],cfg['width'])+(() if stream=='depth' else (3,))
                    if array.shape!=expected:raise ValueError('Wrong image size')
                    if hashlib.sha256(array.tobytes()).hexdigest()!=row['pixel_sha256']:
                        raise ValueError('Pixel values differ from original SDK buffer')
                    if stream=='depth' and i%max(1,len(rows)//20)==0:
                        depth_valid.append(float(np.count_nonzero(array)/array.size))
                    if i==len(rows)//2:
                        out=folder/'previews';out.mkdir(exist_ok=True)
                        if stream=='rgb':im.save(out/'rgb.png')
                        else:
                            valid=array[array>0];low,high=np.percentile(valid,[2,98]) if len(valid) else (0,1)
                            gray=(np.clip((array.astype(float)-low)/max(1,high-low),0,1)*255).astype(np.uint8)
                            gray[array==0]=0;Image.fromarray(gray).save(out/'depth_preview.png')
            except Exception as e:
                errors.append(dict(path=row.get('path',f'{stream}.csv row {i+2}'),error=str(e)))
        files=list((folder/stream).glob('*.png'))
        empty_files=sum(p.stat().st_size==0 for p in files)
        expected_count=manifest.get('writer',{}).get('saved',{}).get(stream)
        orphan_count=len(files)-len(rows)
        if not rows or errors or gaps or orphan_count or (expected_count is not None and expected_count!=len(rows)):
            issues.append(f'{stream}: missing data / frame gaps / file verification error')
            storage_issues.append(issues[-1])
        if bad_time:issues.append(f'{stream}: invalid or nonmonotonic global timestamps')
        fps=(time_count-1)*1e6/(last-first) if time_count>1 and last>first else None
        if fps is not None and abs(fps-cfg['fps'])>cfg['fps']*.05:issues.append(f'{stream}: rate outside ±5%')
        streams[stream]=dict(frames=len(rows),fps=fps,frame_id_gaps=gaps,invalid_timestamps=bad_time,
            first_global_us=first,last_global_us=last,pixel_hash_verified=len(rows)-len(errors),
            file_errors=errors,empty_png_files=empty_files,unindexed_file_count=orphan_count,depth_scales_mm=sorted(scale),
            sampled_nonzero_ratio=depth_valid)
    stats=PacketStats(folder/'lidar',cfg['lidar_ip'],manifest.get('time_reference',{}).get('lidar_raw_to_utc_subtract_seconds',0))
    pcap_error=None
    try:
        if full:stats.poll()
        lidar=stats.result()
    except (OSError,ValueError) as e:
        pcap_error=str(e);lidar=stats.result()
    finally:stats.close()
    log=folder/'diagnostics/tcpdump.log'
    text=log.read_text(errors='replace') if log.exists() else ''
    drops=re.findall(r'(\d+) packets dropped by kernel',text)
    lidar['kernel_drops']=int(drops[-1]) if drops else None
    lidar['status']='recorded' if full else 'not_recorded'
    lidar['read_error']=pcap_error
    if full and (pcap_error or not lidar['packets'].get(2368) or not lidar['packets'].get(2369) or
        any(lidar[k] for k in ('sequence_missing','sequence_duplicates','sequence_reorder_or_reset',
                               'parse_errors','snaplen_truncations','incomplete_records')) or lidar['kernel_drops']!=0):
        issues.append('LiDAR: packet gaps / parsing error / capture loss or unknown capture statistics')
        storage_issues.append(issues[-1])
    writer=manifest.get('writer',{})
    if writer.get('error') or writer.get('queue_overflows',0) or writer.get('remaining',0):
        issues.append('Local image writer loss/error');storage_issues.append(issues[-1])
    if manifest['state']!='complete':issues.append('Recording did not finish normally')
    calibration_ok=False
    try:
        if full:
            raw=(folder/'calibration/lidar_angles.raw').read_bytes()
            if hashlib.sha256(raw).hexdigest()!=manifest['lidar']['calibration_sha256']:
                raise ValueError('Factory calibration raw hash mismatch')
            lines=(folder/'calibration/lidar_angles.csv').read_bytes().splitlines(keepends=True)
            angles=list(csv.DictReader([s.decode('ascii') for s in lines[:129]]))
            if sorted(int(r['Channel']) for r in angles)!=list(range(1,129)):
                raise ValueError('Expected 128 laser angle entries')
            if len(lines)>129 and hashlib.sha256(b''.join(lines[:129])).hexdigest()!=lines[129].decode().strip():
                raise ValueError('Factory calibration checksum mismatch')
        camera=json.loads((folder/'calibration/camera.json').read_text())
        if len(camera['depth_to_rgb']['rotation'])!=9:raise ValueError('Invalid camera extrinsic')
        calibration_ok=True
    except Exception as e:
        issues.append('Calibration verification: '+str(e));storage_issues.append(issues[-1])
    sync_samples=[];sync_error=None
    try:
        with (folder/'sync.jsonl').open() as f:
            sync_samples=[json.loads(line) for line in f if line.strip()]
        sync_samples=[s for s in sync_samples if s.get('event')=='sample']
    except (OSError,ValueError) as e:sync_error=str(e)
    sync_ok=(manifest['recording_started_ns'] is not None and not manifest.get('synchronization_lost',True)
             and bool(sync_samples) and all(s.get('healthy') for s in sync_samples) and sync_error is None
             and all(s['invalid_timestamps']==0 for s in streams.values()))
    if full and any(abs(x)>2000000 for x in lidar['sampled_receive_minus_lidar_us']):sync_ok=False
    if not sync_ok:issues.append('Clock synchronization requires inspection')
    has_imu='body_imu' in manifest.get('required_sensors',[]) or manifest.get('mode')=='rgbd_lidar_body_imu'
    imu_report=None;overlap=None
    if has_imu:
        from imu import inspect_imu
        imu_report=inspect_imu(folder);recorded=manifest.get('body_imu',{})
        imu_report['clock_anomalies']=recorded.get('clock_anomalies',0)
        if imu_report['clock_anomalies']:
            sync_ok=False;issues.append(f"Body IMU: clock quality anomalies in {imu_report['clock_anomalies']} samples")
        if (not imu_report['samples'] or imu_report['samples']!=recorded.get('saved') or recorded.get('error') or
            any(imu_report.get(k) for k in ('error','sequence_gaps','irregular_device_intervals','malformed'))):
            issues.append('Body IMU: missing/corrupt samples or discontinuity');storage_issues.append(issues[-1])
        if not 190<=(imu_report['rate_hz'] or 0)<=210:issues.append('Body IMU: rate outside 200 Hz ±5%')
        if imu_report['invalid_time'] or imu_report.get('accepted_clock_probes',0)<5:
            sync_ok=False;issues.append('Body IMU: invalid mapping or missing clock probes')
        try:
            imu_report['calibration']=json.loads((folder/'calibration/body_imu.json').read_text())
        except (OSError,ValueError):
            calibration_ok=False;issues.append('Body IMU calibration metadata missing/invalid');storage_issues.append(issues[-1])
        starts=[imu_report['first_ns'],manifest.get('recording_started_ns')]
        ends=[imu_report['last_ns'],manifest.get('recording_ended_ns')]
        intervals=[(v['first_global_us'],v['last_global_us']) for v in streams.values()]
        if full:intervals.append((lidar['first_lidar_utc_us'],lidar['last_lidar_utc_us']))
        for a,b in intervals:
            starts.append(a*1000 if a is not None else None);ends.append(b*1000 if b is not None else None)
        if None not in starts+ends and min(ends)>max(starts):
            overlap=dict(start_utc_ns=max(starts),end_utc_ns=min(ends),seconds=(min(ends)-max(starts))/1e9)
            duration=(manifest['recording_ended_ns']-manifest['recording_started_ns'])/1e9
            if duration-overlap['seconds']>1.:issues.append('Common sensor coverage falls over 1 s short of recording')
        else:issues.append('No common RGB/depth/LiDAR/body IMU time coverage' if full else 'No common RGB/depth/body IMU time coverage')
    joint=json.loads((folder/'calibration/joint_extrinsic.json').read_text()) if (folder/'calibration/joint_extrinsic.json').exists() else {}
    clock_scope='camera + lidar' if full else 'camera'
    if has_imu:clock_scope+=' + body IMU'
    elif not full:clock_scope+=' global mapping only; no lidar/PTP'
    no_lidar_summary='RGB-D + body IMU; LiDAR not recorded' if has_imu else 'CAMERA ONLY; LiDAR not recorded'
    report=dict(schema_version=1,dataset=str(folder),mode=manifest.get('mode','rgbd_lidar'),status='pass' if not issues else 'needs_check',
        issues=issues,streams=streams,lidar=lidar,
        calibration_verified=calibration_ok,
        storage_integrity='verified' if not storage_issues else 'needs_check',storage_issues=storage_issues,
        clock_synchronization=dict(status='maintained' if sync_ok else 'needs_check',
                                   scope=clock_scope,
                                   samples=len(sync_samples),log_error=sync_error,
                                   bad_intervals_ns=manifest.get('sync_bad_intervals_ns',[])),
        actual_cross_sensor_timing_accuracy=dict(status='unknown',measured_error_us=None,
            explanation='PTP lock, reported servo offset and receive-time differences do not measure acquisition alignment'),
        joint_extrinsic_status=joint.get('status','missing'))
    report['summary']=(f"Result: {report['status']} | RGB {streams['rgb']['frames']} / Depth {streams['depth']['frames']} | "
        +(f"LiDAR {lidar['packets'].get(2368,0)} packets, missing={lidar['sequence_missing']}, kernel_drop={lidar['kernel_drops']}\n" if full else no_lidar_summary+'\n')+
        f"Clock status: {report['clock_synchronization']['status']}; actual cross-sensor accuracy: UNKNOWN\n"+
        '\n'.join(issues))
    if has_imu:
        report.update(body_imu=imu_report,common_coverage=overlap)
        report['summary']+=f"\nBody IMU: {imu_report['samples']} samples, {imu_report['rate_hz']} Hz; common coverage: {overlap['seconds'] if overlap else 0:.3f}s"
    save_json(folder/'quality.json',report);(folder/'quality.txt').write_text(report['summary']+'\n')
    return report

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('dataset');a=p.parse_args()
    r=check(a.dataset);print(r['summary']);raise SystemExit(0 if r['status']=='pass' else 1)
