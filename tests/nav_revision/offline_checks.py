"""Run with only offline arrays; no actuator interface is instantiated."""
import json, math, sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from outdoor_navigation.planar_geometry import PlanarProjection, project_cloud
from outdoor_navigation.terrain_detection import step_cells
from dog_nav_nodes.tasks import TaskRecord
from dog_nav_agent.guard import Guard
from dog_nav_agent.agent import grounded_readonly_reply

root=Path('/home/zhaolab/outdoor_navigation')
out=root/'runs/nav_revision_20261114';out.mkdir(exist_ok=True)
audit=root/'runs/nov14_field_audit'
report={}
for case in (1,3,4,5):
    d=json.loads((audit/f'{case}.json').read_text());tf=[x for x in d['/tf'] if x[2:4]==['map','odom']]
    model=PlanarProjection();errors=[];cloud_errors=[]
    for o in d['/odom']:
        # source: [receive,stamp,frame,child,xyz+quaternion,twist]
        t=o[1];i=max(0,np.searchsorted([x[1] for x in tf],t,side='right')-1)
        tr=tf[i][4];r=Rotation.from_quat(tr[3:]);pose=o[4]
        result=model.project(t,pose[:3],Rotation.from_quat(pose[3:]),r,np.array(tr[:3]),o[5][:3],o[5][3:])
        corr=Rotation.from_euler('z',result['correction_yaw']);offset=np.r_[result['correction_xy'],0.]
        mapped=corr.apply(np.r_[result['position'],0.])+offset
        errors.append(float(np.linalg.norm(mapped[:2]-result['map_position'][:2])))
        # Route points and actual cloud points must have identical XY under the
        # same planar map transform, independent of arbitrary map altitude.
        cloud=np.array([pose[:3],np.array(pose[:3])+[1.,.3,.2]])
        projected=project_cloud(cloud,r,np.array(tr[:3]),corr,offset)
        back=corr.apply(projected)+offset
        cloud_errors.append(float(np.max(np.abs(back[:,:2]-(r.apply(cloud)+tr[:3])[:,:2]))))
    report[f'projection_case_{case}']={'samples':len(errors),'max_pose_xy_error_m':max(errors),'max_cloud_xy_error_m':max(cloud_errors)}
    assert max(errors)<1e-10 and max(cloud_errors)<1e-10

def plane(step=False,slope=0.,overhead=False):
    x,y=np.meshgrid(np.arange(-1,1,.0125),np.arange(-1,1,.0125));z=-.5+slope*x
    if step:z+=np.where(x>.02,.13,0.)
    if overhead:z[:]=.31
    return np.c_[x.ravel(),y.ravel(),z.ravel()]
assert not step_cells(plane())[0]
assert not step_cells(plane(slope=.2))[0]
assert not step_cells(plane(overhead=True))[0]
assert len(step_cells(plane(step=True))[0])>20
report['synthetic_terrain']={'flat_false_cells':0,'ramp_20percent_false_cells':0,'above_upper_false_cells':0,
    '13cm_step_cells':len(step_cells(plane(step=True))[0])}
for case in (4,5):
    data=np.load(audit/f'depth_points_{case}.npz')
    points=np.c_[data['body'].reshape(-1,3)[:,:2],data['height'].ravel()]
    points=points[data['valid'].ravel()]
    detected,observed=step_cells(points)
    report[f'depth_reconstruction_case_{case}']={'input_points':len(points),'step_cells':len(detected),'observed_supported_cells':len(observed),
        'source':'recorded RGB-D reconstruction; candidate camera extrinsics, not raw lidar'}
    assert len(detected)>0

t=TaskRecord('a','p','地点',0);t.feedback(1,9,10,0,None,'');t.pause(2,'operator_takeover')
assert not t.is_final and not t.has_feedback and t.state=='PAUSED'
assert '暂停' in t.fields(3)['progress_text']
g=Guard(100);g.new_turn();assert g.check('resume_navigation',{})
g.resume_requested=True;assert g.check('resume_navigation',{}) is None
reply=grounded_readonly_reply([dict(name='start_navigation',blocked=False,result=dict(accepted=True))])
assert '目标已接受' in reply and '已出发' not in reply
report['task_and_agent']={'paused_goal_preserved':True,'ordinary_turn_cannot_resume':True,'accepted_reply_does_not_claim_motion':True}
(out/'offline_checks.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
