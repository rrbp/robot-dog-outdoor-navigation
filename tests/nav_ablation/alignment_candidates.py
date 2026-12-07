from pathlib import Path
root=Path('/home/zhaolab/outdoor_navigation')
code=(root/'tests/nav_ablation/full_rotation01.py').read_text()
for weight in (28.,56.):
    name=f'align{int(weight)}'
    text=code.replace("scene=out/'full_rotation01'",f"scene=out/'full_{name}'")
    text=text.replace("cfgpath.write_text(yaml.safe_dump(cfg))",f"cfg['controller_server']['ros__parameters']['FollowPath']['PathAlignCritic']['cost_weight']={weight};cfgpath.write_text(yaml.safe_dump(cfg))")
    (root/f'tests/nav_ablation/full_{name}.py').write_text(text)
