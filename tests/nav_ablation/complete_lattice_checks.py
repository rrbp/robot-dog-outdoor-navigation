from pathlib import Path
root=Path('/home/zhaolab/outdoor_navigation')
for original,name in [('forward_preferred','complete'),('selected_repeat','complete_repeat'),('selected_slow','complete_slow')]:
    code=(root/f'tests/nav_ablation/full_{original}.py').read_text().replace(f"scene=out/'full_{original}'",f"scene=out/'full_{name}'").replace('forward_preferred_lattice.json','forward_complete_lattice.json')
    (root/f'tests/nav_ablation/full_{name}.py').write_text(code)
code=(root/'tests/nav_ablation/selected_planner_regression.py').read_text().replace('selected_planner_regression','complete_planner_regression').replace('forward_preferred_lattice.json','forward_complete_lattice.json')
(root/'tests/nav_ablation/complete_planner_regression.py').write_text(code)
