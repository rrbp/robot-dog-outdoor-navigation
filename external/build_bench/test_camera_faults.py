"""Explicit fault-injection acceptance test using the actual RGB-D camera.

Runs camera-only, never starts PTP or controls the robot. Does not fill the disk.
Fault datasets are separately named and marked in their saved configuration.
"""
import argparse
import errno
import json
from pathlib import Path
import sys
import tempfile

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('fault',choices=['write_failure','low_disk','no_data','sync_loss'])
    args=parser.parse_args()
    import record
    from camera import Camera
    from PIL import Image
    cfg=json.loads((record.ROOT/'config.json').read_text())
    cfg['test_fault_injection']=args.fault
    counts={'submitted':0,'suppressed':0}
    original_put=record.Writer.put
    original_save=Image.Image.save
    original_usage=record.shutil.disk_usage
    original_read=Camera.read

    def put(writer,item):
        counts['submitted']+=1
        return original_put(writer,item)

    def save(image,file,*a,**kw):
        if args.fault=='write_failure' and counts['submitted']>=60 and str(getattr(file,'name',file)).endswith('.png.tmp'):
            raise OSError(errno.ENOSPC,'test injection: disk full')
        return original_save(image,file,*a,**kw)

    def usage(path):
        result=original_usage(path)
        if args.fault=='low_disk' and counts['submitted']>=60:
            return type(result)(result.total,result.total-4*1024**3,4*1024**3)
        return result

    def read(camera):
        rows=original_read(camera)
        if args.fault=='no_data' and counts['submitted']>=60:
            counts['suppressed']+=len(rows)
            return []
        if args.fault=='sync_loss' and 60<=counts['submitted']<120:
            for row,_ in rows:row['global_valid']=0
        return rows

    record.Writer.put=put;Image.Image.save=save;record.shutil.disk_usage=usage;Camera.read=read
    data_root=Path(cfg['data_root'])
    before=set(data_root.iterdir())
    with tempfile.TemporaryDirectory(prefix='bench-fault-') as tmp:
        config=Path(tmp)/'config.json';config.write_text(json.dumps(cfg))
        sys.argv=['record.py','--camera-only','--name','test_'+args.fault,'--duration','12','--config',str(config)]
        code=record.main()
    created=set(data_root.iterdir())-before
    if len(created)!=1:raise AssertionError(f'Expected one fault dataset: {created}')
    path=created.pop();m=json.loads((path/'manifest.json').read_text());q=json.loads((path/'quality.json').read_text())
    expected={'write_failure':'write_failure:','low_disk':'low_disk:','no_data':'no_data:'}
    if args.fault=='sync_loss':
        assert code==2 and m['state']=='complete' and m['synchronization_lost']
        assert m['sync_bad_intervals_ns'] and m['writer']['saved']['rgb']>150
    else:
        assert code==1 and m['state']=='failed' and m['stop_reason'].startswith(expected[args.fault]),m
    assert q['status']=='needs_check' and m['writer']['saved']['depth']>0
    result=dict(test=args.fault,passed=True,dataset=str(path),recorder_exit_code=code,
                stop_reason=m['stop_reason'],saved=m['writer']['saved'],injection_counts=counts)
    record.save_json(path/'fault_test_result.json',result)
    print(json.dumps(result,ensure_ascii=False))

if __name__=='__main__':main()
