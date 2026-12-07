from pathlib import Path
root=Path('/home/zhaolab/outdoor_navigation');code=(root/'tests/nav_ablation/full_goal_weights20.py').read_text()
for name,slow in [('matched_accel',False),('matched_accel_slow',True)]:
    text=code.replace("scene=out/'full_goal_weights20'",f"scene=out/'full_{name}'")
    text=text.replace("cfgpath.write_text(yaml.safe_dump(cfg))","cfg['controller_server']['ros__parameters']['FollowPath'].update(ax_max=.5,ax_min=-.8,ay_max=.5,ay_min=-.8);cfgpath.write_text(yaml.safe_dump(cfg))")
    if slow:text=text.replace('np.array([.2,.35,.2])','np.array([.3,.6,.3])')
    (root/f'tests/nav_ablation/full_{name}.py').write_text(text)
