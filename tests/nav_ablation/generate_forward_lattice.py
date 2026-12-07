"""Build Lite3's forward-preferred Omni lattice from pinned native primitives.

Short lateral/rotation moves remain available. Native forward straights and
curves let every heading move forward without approximating it by strafing.
The legacy trajectory_length field stores traversal-time cost for translations;
its lateral preference is an additional cost, not a distance or speed limit.
"""
import argparse,copy,hashlib,json
from pathlib import Path
import numpy as np

def generate(root,output):
    base=root/'application/config/lite3_omni_lattice_30cm.json'
    source=root/'third_party/navigation2_1_3_13/nav2_smac_planner/lattice_primitives/sample_primitives/5cm_resolution/0.5m_turning_radius/omni/output.json'
    data=json.loads(base.read_text());reference=json.loads(source.read_text());scale=.3/reference['lattice_metadata']['grid_resolution']
    for p in data['primitives']:
        if p['trajectory_length']<1e-6:continue
        xy=np.array(p['poses'][-1][:2]);angle=data['lattice_metadata']['heading_angles'][p['start_angle_index']]
        lateral=abs(-np.sin(angle)*xy[0]+np.cos(angle)*xy[1])
        p['trajectory_length']*=1+4*lateral/np.linalg.norm(xy)
    added=0
    for p in reference['primitives']:
        poses=np.array(p['poses']);start=reference['lattice_metadata']['heading_angles'][p['start_angle_index']]
        xy=poses[-1,:2];distance=np.linalg.norm(xy)
        straight_forward=distance>1e-6 and np.dot(xy,[np.cos(start),np.sin(start)])/distance>1-1e-6
        if p['arc_length']<.001 and not straight_forward:continue
        q=copy.deepcopy(p)
        for key in ('trajectory_radius','trajectory_length','arc_length','straight_length'):q[key]*=scale
        poses[:,:2]*=scale;poses=np.vstack(([0.,0.,start],poses));poses[:,2]=np.unwrap(poses[:,2]);dense=[]
        for a,b in zip(poses[:-1],poses[1:]):
            n=max(1,int(np.ceil(np.linalg.norm(b[:2]-a[:2])/.03)),int(np.ceil(abs(b[2]-a[2])/.03)))
            dense.extend(a+(b-a)*i/n for i in range(1,n+1))
        dense=np.array(dense);dense[:,2]%=2*np.pi;q['poses']=dense.tolist();data['primitives'].append(q);added+=1
    data['primitives'].sort(key=lambda p:p['start_angle_index'])
    for i,p in enumerate(data['primitives']):p['trajectory_id']=i
    data['lattice_metadata'].update(number_of_trajectories=len(data['primitives']),lateral_cost_preference=4.,
        forward_source=str(source.relative_to(root)),forward_source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        base_source_sha256=hashlib.sha256(base.read_bytes()).hexdigest(),forward_primitives_added=added)
    output.write_text(json.dumps(data));return data

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--root',type=Path,default=Path('/home/zhaolab/outdoor_navigation'));parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();print(generate(args.root,args.output)['lattice_metadata'])
