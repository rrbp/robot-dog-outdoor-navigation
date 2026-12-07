from pathlib import Path
root=Path('/home/zhaolab/outdoor_navigation')
for original,name in [('arrival','goal_early'),('arrival_slow','goal_early_slow')]:
    code=(root/f'tests/nav_ablation/full_{original}.py').read_text().replace(f"scene=out/'full_{original}'",f"scene=out/'full_{name}'")
    code=code.replace("cfgpath.write_text(yaml.safe_dump(cfg))","cfg['controller_server']['ros__parameters']['FollowPath']['GoalAngleCritic']={'threshold_to_consider':1.4};cfgpath.write_text(yaml.safe_dump(cfg))")
    (root/f'tests/nav_ablation/full_{name}.py').write_text(code)
