from verify import *
root=ROOT/'tests/nav17_validated_fix/controller';sys.path.insert(0,str(root))
scope={'__name__':'prior_tests'};code=(root/'native_ablation.py').read_text().replace("=='186'","=='197'");exec(compile(code,str(root/'native_ablation.py'),'exec'),scope)
scope['OUT']=O;scope['PARAM']=PARAM
cases=['ideal_left','ideal_right','recorded_left','recorded_right','drift_left','drift_right','final_left','final_right','sweep_blocked','route_blocked','shift_left','shift_right','shift_corridor_left','shift_corridor_right','continuous_tf_real','curve','curve_sharp']
out=[]
for case in cases:
 for v in ['baseline','candidate']:scope['run'](v,case)
 a=np.load(O/('baseline_'+case+'.npy'));b=np.load(O/('candidate_'+case+'.npy'))
 same=a.shape==b.shape and np.allclose(a,b,atol=1e-10,rtol=0);out.append({'case':case,'same':same,'rows':[len(a),len(b)],'maxdiff':float(np.max(abs(a-b))) if a.shape==b.shape else None})
 print('REGRESSION',out[-1],flush=True)
(O/'regression.json').write_text(json.dumps(out,indent=2))
# Additional handoff failure geometry: close wall, opposite new heading, final turn.
out=[]
for case in ['clear','wall','unknown','body_overlap','opposite_update','final_update']:
 for variant in ['baseline','candidate']:
  tag=variant+'_guard_'+case;g=np.zeros((400,400),np.uint8)
  if case in ['wall','unknown']:g[140:225,189:191]=254 if case=='wall' else 255
  if case=='body_overlap':g[160,178]=254
  f=O/(tag+'_grid.bin');g.tofile(f);grid={'file':str(f),'nx':400,'ny':400,'res':.05,'ox':-8.,'oy':-8.};pose=[1.,0.,0.];vel=[.55,0.,0.];path=route([.89,0.,0.],[7.,2.,.35])
  if case=='opposite_update':path=route([.89,0.,0.],[-3.,0.,math.pi])
  if case=='final_update':path=[[1,0,a] for a in np.linspace(0,math.pi/2,60)]
  native=Native(variant,tag)
  try:
   native.call(0,pose,vel,grid,route([0,0,0],[8,0,0]));cmd,err,done=native.call(.05,pose,vel,grid,path)
  finally:native.close()
  out.append({'case':case,'variant':variant,'cmd':cmd.tolist(),'error':err,'joined':'joined continuously' in (O/(tag+'.log')).read_text()})
(O/'guards.json').write_text(json.dumps(out,indent=2));print('GUARDS',json.dumps(out),flush=True)
