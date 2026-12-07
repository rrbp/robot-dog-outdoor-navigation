"""Optimization must preserve the original classifier's real-cloud output."""
import importlib.util,json
from pathlib import Path
import numpy as np
from outdoor_navigation.terrain_detection import step_cells
root=Path('/home/zhaolab/outdoor_navigation')
old=root/'runs/nav_fix_20261117/rgbd_backup/application/outdoor_navigation/terrain_detection.py'
spec=importlib.util.spec_from_file_location('old_terrain',old);module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
counts=[]
for sec in (5650,5655,5660,5662,5664,5665,5666):
    p=np.load(f'/tmp/recheck_curb/sensors_lidar_points_179483{sec}.npy')
    distance=np.linalg.norm(p,axis=1);p=p[(distance>=.4)&(distance<=8.)]
    a=module.step_cells(p);b=step_cells(p)
    assert a==b,sec
    counts.append(dict(sec=sec,points=len(p),step_cells=len(b[0]),observed_cells=len(b[1])))
print(json.dumps({'real_frames_bitwise_equal':len(counts),'frames':counts},indent=2))
