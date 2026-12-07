from pathlib import Path
import math,json,time
import numpy as np,yaml
from PIL import Image
scope={};exec(Path(__file__).with_name('independent_resolution.py').read_text().split('results=[];begin=')[0],scope);collision=scope['collision']
R=Path('/home/zhaolab/outdoor_navigation/runs/nov17_evening_review_20261117/obstacles');F=R/'layer_fine';orig=json.loads((R/'resolution_ab/results.json').read_text());real=json.loads((F/'results.json').read_text());results=[]
for item in real:
 old=next(x for x in orig if x['index']==item['index'] and x['factor']==3);a=np.load(F/(str(item['index'])+'_path.npy'));a=np.vstack([old['start'],a,old['goal']]);g=np.load(F/(str(item['index'])+'_grid.npy'));m=item['map'];count=0;hits=0;first=[]
 for prev,nxt in zip(a,a[1:]):
  delta=nxt-prev;delta[2]=math.remainder(delta[2],2*math.pi);n=max(1,math.ceil(max(np.linalg.norm(delta[:2])/.01,abs(delta[2])/.01)))
  for u in np.linspace(0,1,n+1):
   p=prev+u*delta;h=collision(g,m['resolution'],*m['origin'],p);count+=1;hits+=bool(h)
   if h and len(first)<5:first.append({'pose':p.tolist(),'cells':h})
 results.append({'index':item['index'],'poses':count,'hits':hits,'first_hits':first})
P=Path('/home/zhaolab/outdoor_navigation/maps/1511新图_454df17a1f50/nav_grid.yaml');y=yaml.safe_load(P.read_text());img=np.flipud(np.array(Image.open(P.parent/y['image'])));prob=img/255 if y.get('negate') else (255-img)/255;original=np.full(img.shape,255,np.uint8);original[prob>y['occupied_thresh']]=254;original[prob<y['free_thresh']]=0;fine=np.repeat(np.repeat(original,3,0),3,1);actual=np.load(F/'static.npy');m=json.loads((F/'static.json').read_text());coarse=np.float32(y['resolution']).item();target=m['resolution'];lethal_mismatch=int(np.sum((fine==254)!=(actual==254)));unknown_removed=np.column_stack(np.where((fine==255)&(actual!=255)));unknown_added=int(np.sum((fine!=255)&(actual==255)))
out={'actual_paths':results,'total_poses':sum(x['poses'] for x in results),'collisions':sum(x['hits'] for x in results),'static':{'shape':list(actual.shape),'expected_shape':list(fine.shape),'lethal_exact_mismatch':lethal_mismatch,'lethal_cells_source':int(sum((original==254).ravel())),'lethal_cells_fine':int(sum((actual==254).ravel())),'unknown_to_inflation253':int(sum(actual[unknown_removed[:,0],unknown_removed[:,1]]==253)),'unknown_to_other':int(sum(actual[unknown_removed[:,0],unknown_removed[:,1]]!=253)),'unknown_added':unknown_added,'origin':m['origin'],'extent_delta_m':[(target*3-coarse)*original.shape[1],(target*3-coarse)*original.shape[0]],'source_lethal_area_m2':float(sum((original==254).ravel())*coarse**2),'fine_lethal_area_m2':float(sum((actual==254).ravel())*target**2),'bytes_one_grid':int(actual.nbytes)}};(F/'independent_review.json').write_text(json.dumps(out,indent=2));print(json.dumps(out,indent=2))
