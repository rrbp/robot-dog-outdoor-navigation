"""Check explicit goal polygons against all touched static cells, without ROS.

Uses the configured Lite3 rectangular footprint/padding and FrontStop polygon.
This checks the final pose only, not a full-body path or live obstacle clearance.
"""
from pathlib import Path
import json
import math
import sys
import yaml

ROOT = Path('/home/zhaolab/outdoor_navigation')
META = ROOT / 'maps/lite3_480s_b/map_meta.yaml'
OUT = ROOT / 'runs/arrival_pose_validation/goal_geometry.json'
sys.path.insert(0, str(ROOT / 'navigation_agent/src/dog_nav_map'))
from dog_nav_map.map_package import load_grid


def world_polygon(points, pose):
    c, s = math.cos(pose['yaw']), math.sin(pose['yaw'])
    return [(pose['x']+c*x-s*y, pose['y']+s*x+c*y) for x,y in points]


def intersect(a,b):
    # Separating-axis test for convex polygons; touching counts as intersection.
    for polygon in (a,b):
        for i,(x,y) in enumerate(polygon):
            nx,ny=polygon[(i+1)%len(polygon)]
            ax,ay=-(ny-y),nx-x
            pa=[px*ax+py*ay for px,py in a]
            pb=[px*ax+py*ay for px,py in b]
            if max(pa)<min(pb) or max(pb)<min(pa): return False
    return True


def check_polygon(pkg, polygon):
    grid=pkg.grid
    ox,oy,_=grid['origin'];res=grid['resolution']
    c0=math.floor((min(x for x,y in polygon)-ox)/res)
    c1=math.floor((max(x for x,y in polygon)-ox)/res)
    r0=math.floor((min(y for x,y in polygon)-oy)/res)
    r1=math.floor((max(y for x,y in polygon)-oy)/res)
    cells=[]
    for r in range(r0,r1+1):
        for c in range(c0,c1+1):
            x,y=ox+c*res,oy+r*res
            square=[(x,y),(x+res,y),(x+res,y+res),(x,y+res)]
            if intersect(polygon,square):
                state=pkg.cell_state(x+res/2,y+res/2)
                cells.append({'column':c,'row':r,'state':state})
    return {'all_touched_cells_free':bool(cells) and all(x['state']=='free' for x in cells),
            'cells':cells,'world_polygon':polygon}


if __name__=='__main__':
    cfg=ROOT/'navigation_agent/src/dog_nav_bringup/config'
    lite=yaml.safe_load((cfg/'nav2_params_lite3.yaml').read_text())
    params=lite['global_costmap']['global_costmap']['ros__parameters']
    footprint=yaml.safe_load(params['footprint']);pad=params['footprint_padding']
    padded=[(x+math.copysign(pad,x),y+math.copysign(pad,y)) for x,y in footprint]
    obstacle=yaml.safe_load((cfg/'lidar_obstacles.yaml').read_text())
    front=yaml.safe_load(obstacle['collision_monitor']['ros__parameters']['FrontStop']['points'])
    pkg=load_grid(str(META));results=[]
    for place in pkg.places:
        ap=place['approach_pose']
        results.append({'name':place['name'],'approach_pose':ap,
                        'body':check_polygon(pkg,world_polygon(padded,ap)),
                        'front_stop':check_polygon(pkg,world_polygon(front,ap))})
    passed=all(r[p]['all_touched_cells_free'] for r in results for p in ('body','front_stop'))
    output={'map_meta':str(META),'scope':'Final explicit pose only; no path/motion/live clearance acceptance',
            'footprint_padding_m':pad,'extra_annotation_clearance_m':0,'results':results,'passed':passed}
    OUT.write_text(json.dumps(output,ensure_ascii=False,indent=2))
    print(json.dumps({'passed':passed,'goals':len(results)},ensure_ascii=False))
    assert passed
