from pathlib import Path
root=Path('/home/zhaolab/outdoor_navigation');out=root/'runs/nav_ablation_20261114'
code=(root/'tests/nav_ablation/full_final.py').read_text()
for name,penalty in [('rotation1',1.),('rotation01',.1)]:
    text=code.replace("scene=out/'full_final'",f"scene=out/'full_{name}'")
    insertion="\ncfgpath=Path(profiles['robot_params_file']);cfg=yaml.safe_load(cfgpath.read_text());cfg['planner_server']['ros__parameters']['GridBased']['rotation_penalty']="+str(penalty)+";cfgpath.write_text(yaml.safe_dump(cfg))\n"
    text=text.replace('rclpy.init();node=',insertion+'rclpy.init();node=')
    (root/f'tests/nav_ablation/full_{name}.py').write_text(text)
