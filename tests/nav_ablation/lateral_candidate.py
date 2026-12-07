from pathlib import Path
root=Path('/home/zhaolab/outdoor_navigation')
code=(root/'tests/nav_ablation/full_rotation01.py').read_text().replace("scene=out/'full_rotation01'","scene=out/'full_lateral015'")
code=code.replace("cfgpath.write_text(yaml.safe_dump(cfg))", "cfg['controller_server']['ros__parameters']['FollowPath']['vy_max']=.15;cfg['velocity_smoother']['ros__parameters']['max_velocity'][1]=.15;cfg['velocity_smoother']['ros__parameters']['min_velocity'][1]=-.15;cfgpath.write_text(yaml.safe_dump(cfg))")
(root/'tests/nav_ablation/full_lateral015.py').write_text(code)
