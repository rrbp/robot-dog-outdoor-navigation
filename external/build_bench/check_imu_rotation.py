"""Integrate a physically measured signed rotation about one native IMU axis.

Use a stationary prefix for gyro bias, then a known signed rotation with
known start/end times (seconds from first sample). No motion commands.
"""
import argparse,csv,json,math
from pathlib import Path

def evaluate(path,axis,degrees,start,end):
    if abs(degrees)<30 or not 0.5<=start<end:raise ValueError('Need >=30 degrees, >=0.5 s stationary prefix, start < end')
    with path.open() as f: rows=list(csv.DictReader(f))
    if not rows:raise ValueError('Empty imu.csv')
    t0=int(rows[0]['extended_ms']);rows=[((int(r['extended_ms'])-t0)/1000,float(r['g'+axis+'_raw']),int(r['seq']),r['session']) for r in rows]
    bias_values=[v for t,v,_,_ in rows if t<start]
    motion=[r for r in rows if start<=r[0]<=end]
    if len(bias_values)<50 or len(motion)<10 or motion[-1][0]<end-.015:raise ValueError('Insufficient motion/bias window coverage')
    bias=sum(bias_values)/len(bias_values);area=0.
    for (a,u,j,s),(b,v,k,h) in zip(motion,motion[1:]):
        if s!=h or k!=j+1 or not .002<b-a<.009:raise ValueError('Motion window contains a sample gap')
        area+=(b-a)*((u+v)*.5-bias)
    candidates={'deg/s':area,'rad/s':math.degrees(area)}
    hits=[key for key,v in candidates.items() if abs(v-degrees)<=abs(degrees)*.15]
    return dict(axis=axis,expected_degrees=degrees,integrated_degrees=candidates,
                candidate_unit=hits[0] if len(hits)==1 else None,window_sec=[start,end],bias_raw=bias)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('csv',type=Path)
    p.add_argument('--axis',choices=list('xyz'),required=True);p.add_argument('--degrees',type=float,required=True)
    p.add_argument('--start',type=float,required=True);p.add_argument('--end',type=float,required=True)
    a=p.parse_args();result=evaluate(a.csv,a.axis,a.degrees,a.start,a.end)
    print(json.dumps(result,indent=2));raise SystemExit(0 if result['candidate_unit'] else 1)
