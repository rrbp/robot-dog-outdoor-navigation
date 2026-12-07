from pathlib import Path
root=Path('/home/zhaolab/outdoor_navigation')
code=(root/'tests/nav_ablation/full_goal_early.py').read_text()
for name,position,angle in [('goal_weights10',10.,6.),('goal_weights20',20.,10.)]:
    text=code.replace("scene=out/'full_goal_early'",f"scene=out/'full_{name}'")
    text=text.replace("cfgpath.write_text(yaml.safe_dump(cfg))",f"cfg['controller_server']['ros__parameters']['FollowPath']['GoalCritic']={{'cost_weight':{position}}};cfg['controller_server']['ros__parameters']['FollowPath']['GoalAngleCritic']['cost_weight']={angle};cfgpath.write_text(yaml.safe_dump(cfg))")
    (root/f'tests/nav_ablation/full_{name}.py').write_text(text)
