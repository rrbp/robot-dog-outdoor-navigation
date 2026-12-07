import copy,json
import run_ablation as a
root=a.OUT;a.OUT=root/'no_strafe_native';a.OUT.mkdir(exist_ok=True)
link=a.OUT/'build'
if not link.exists():link.symlink_to(root/'build',target_is_directory=True)
original=copy.deepcopy(a.PARAMS);results=[]
for scene in a.scenes[:4]:
    for condition in a.CONDITIONS:
        for mode in ('omni','diff'):
            a.PARAMS=copy.deepcopy(original)
            if mode=='diff':a.PARAMS['FollowPath'].update(motion_model='DiffDrive',vy_max=0.,vy_std=0.)
            selected=copy.deepcopy(scene);selected['name']+='_'+mode
            r=a.run(selected,condition,True,False);r['mode']=mode;r['original_scene']=scene['name'];results.append(r)
            (a.OUT/'results.json').write_text(json.dumps(results,indent=2))
