from pathlib import Path
import json,numpy as np,math
out=Path('/home/zhaolab/outdoor_navigation/runs/nav_review_20261117_11/stalls');d=json.loads((out/'small_topics.json').read_text()); windows=json.loads((out/'pivot_windows.json').read_text())
def rotate(y):return np.array([[np.cos(y),-np.sin(y)],[np.sin(y),np.cos(y)]])
pieces=[]; reports=[]
for window in windows:
 a,b=window['a'],window['b'];od=np.array([[t,v['x'],v['y'],v['yaw'],v['vx'],v['vy'],v['wz']] for t,v in d['/navigation/odom'] if a<=t<=b]);
 theta=np.unwrap(od[:,3]);rmat=np.array([rotate(y) for y in theta]);dp=od[:,1:3]-od[0,1:3];A=(rmat-rmat[0]).reshape(-1,2)
 r,res,_,_=np.linalg.lstsq(A,dp.ravel(),rcond=None);pred=(A@r).reshape(-1,2);rms=float(np.sqrt(np.mean(np.sum((pred-dp)**2,axis=1))))
 pieces.append((A,dp,od,window))
 vb=dp[-1]@rmat[0]
 reports.append(dict(start=window['start'],end=window['end'],turn_deg=float(np.degrees(theta[-1]-theta[0])),observed_body_delta_m=vb.tolist(),independent_fitted_reference_offset_m=r.tolist(),fit_error_rms_m=rms,fit_error_max_m=float(np.max(np.linalg.norm(pred-dp,axis=1)))))
A=np.concatenate([p[0] for p in pieces]);b=np.concatenate([p[1].ravel() for p in pieces]);r,_,_,_=np.linalg.lstsq(A,b,rcond=None)
for A,dp,od,w in pieces:
 pred=(A@r).reshape(-1,2);report=next(x for x in reports if x['start']==w['start']);report['common_offset_error_rms_m']=float(np.sqrt(np.mean(np.sum((pred-dp)**2,axis=1))));report['common_offset_end_error_m']=float(np.linalg.norm(pred[-1]-dp[-1]))
# Estimate rotational velocity lever arm directly; also allow constant translation bias.
allod=np.concatenate([p[2] for p in pieces]);omega=allod[:,6];vx=allod[:,4];vy=allod[:,5];mask=np.abs(omega)>.02
ry=-np.dot(omega[mask],vx[mask])/np.dot(omega[mask],omega[mask]);rx=np.dot(omega[mask],vy[mask])/np.dot(omega[mask],omega[mask]);velres=np.hypot(vx[mask]+omega[mask]*ry,vy[mask]-omega[mask]*rx)
summary=dict(position_fit_common_reference_offset_m=r.tolist(),position_fit_rms_m=float(np.sqrt(np.mean((A@r-b[-len(A):])**2))) if False else None,velocity_fit_reference_offset_m=[float(rx),float(ry)],velocity_fit_residual_rms_m_s=float(np.sqrt(np.mean(velres**2))),windows=reports)
(out/'pivot_geometry.json').write_text(json.dumps(summary,indent=2));print(json.dumps(summary,indent=2))
