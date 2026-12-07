"""IMU-only diagnostic; no camera, clock adjustment or motion commands."""
import argparse,json,time
from pathlib import Path
from imu import Imu,inspect_imu,calibration_metadata

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('output',type=Path)
    p.add_argument('--host',default='192.168.1.120');p.add_argument('--seconds',type=float,default=30)
    a=p.parse_args()
    if not 0<a.seconds<=3600:p.error('Diagnostic duration must be in (0, 3600] s')
    a.output.mkdir(parents=True,exist_ok=False)
    cfg=dict(imu_ip=a.host,imu_port=43970)
    i=Imu(cfg,a.output);i.start()
    try:
        deadline=time.monotonic()+15
        while not i.healthy():
            if i.error or time.monotonic()>deadline:raise SystemExit(i.error or 'IMU clock/data not ready')
            time.sleep(.05)
        i.start_ns=time.monotonic_ns();deadline=time.monotonic()+a.seconds
        while time.monotonic()<deadline:
            if i.error or time.monotonic()-i.last>5:raise SystemExit(i.error or 'IMU stream stopped')
            time.sleep(.05)
    finally:i.stop()
    report=inspect_imu(a.output);report.update(source=a.host,calibration=calibration_metadata(cfg),worker_error=i.error)
    (a.output/'imu_report.json').write_text(json.dumps(report,indent=2));print(json.dumps(report))
    return int(bool(i.error or report['samples']==0 or report.get('error') or
                    any(report[k] for k in ['sequence_gaps','irregular_device_intervals','invalid_time','malformed'])))

if __name__=='__main__':raise SystemExit(main())
