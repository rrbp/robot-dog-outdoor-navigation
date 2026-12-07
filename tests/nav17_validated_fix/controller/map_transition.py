"""Isolated map-correction connector experiment, no production imports/writes."""
import numpy as np,math
def connector(pose,path,forward_distance,collision,kind='cubic'):
 P=np.asarray(path,float);A=P[:-1,:2];V=np.diff(P[:,:2],axis=0);ds=np.sum(V*V,axis=1);u=np.clip(np.sum((pose[:2]-A)*V,axis=1)/np.maximum(ds,1e-12),0,1);Q=A+u[:,None]*V;dist=np.linalg.norm(Q-pose[:2],axis=1);dist[ds<1e-12]=np.inf;i=int(dist.argmin())
 arc=np.r_[0.,np.cumsum(np.sqrt(ds))];s0=arc[i]+u[i]*math.sqrt(ds[i]);target=min(s0+forward_distance,arc[-1]);j=int(np.searchsorted(arc,target));j=max(i+1,min(j,len(P)-1));end=P[j]
 d=float(np.linalg.norm(end[:2]-pose[:2]));m0=d*np.array([math.cos(pose[2]),math.sin(pose[2])]);m1=d*np.array([math.cos(end[2]),math.sin(end[2])]);n=max(3,int(np.ceil(2*d/.025))+1);U=np.linspace(0,1,n)
 if kind=='cubic':
  xy=(2*U**3-3*U**2+1)[:,None]*pose[:2]+(U**3-2*U**2+U)[:,None]*m0+(-2*U**3+3*U**2)[:,None]*end[:2]+(U**3-U**2)[:,None]*m1
  deriv=(6*U**2-6*U)[:,None]*pose[:2]+(3*U**2-4*U+1)[:,None]*m0+(-6*U**2+6*U)[:,None]*end[:2]+(3*U**2-2*U)[:,None]*m1
  second=(12*U-6)[:,None]*pose[:2]+(6*U-4)[:,None]*m0+(-12*U+6)[:,None]*end[:2]+(6*U-2)[:,None]*m1
 else:
  # Tangent-matched quintic with zero endpoint curvature, for the straight-line
  # correction comparison only. The cubic is the general C1 candidate.
  C=np.empty((6,2));C[0]=pose[:2];C[1]=m0;C[2]=0;C[3:]=np.linalg.solve([[1,1,1],[3,4,5],[6,12,20]],np.stack([end[:2]-C[0]-C[1],m1-C[1],[0.,0.]]))
  xy=np.array([sum(C[k]*v**k for k in range(6)) for v in U]);deriv=np.array([sum(k*C[k]*v**(k-1) for k in range(1,6)) for v in U]);second=np.array([sum(k*(k-1)*C[k]*v**(k-2) for k in range(2,6)) for v in U])
 curve=np.column_stack([xy,np.arctan2(deriv[:,1],deriv[:,0])]);speeds=np.linalg.norm(deriv,axis=1);curvature=(deriv[:,0]*second[:,1]-deriv[:,1]*second[:,0])/np.maximum(speeds**3,1e-12)
 forward=bool(np.all(deriv@(end[:2]-pose[:2])>0));collisions=[collision(p) for p in curve];hit=any(r[0] for r in collisions)
 info=dict(kind=kind,join_index=j,samples=len(curve),max_spacing_m=float(np.linalg.norm(np.diff(xy,axis=0),axis=1).max()),max_curvature=float(abs(curvature).max()),forward=forward,collision=hit,min_clearance_m=min(r[1] for r in collisions),start_heading=float(curve[0,2]),end_heading=float(curve[-1,2]),length_m=float(np.linalg.norm(np.diff(xy,axis=0),axis=1).sum()))
 if not forward or hit:return None,info
 return np.vstack([curve,P[j+1:]]),info
