from pathlib import Path
root=Path('/home/zhaolab/outdoor_navigation')
code=(root/'tests/nav_ablation/full_forward_preferred.py').read_text()
for name,slow in [('selected_repeat',False),('selected_slow',True)]:
    text=code.replace("scene=out/'full_forward_preferred'",f"scene=out/'full_{name}'")
    if slow:text=text.replace('np.array([.2,.35,.2])','np.array([.3,.6,.3])')
    (root/f'tests/nav_ablation/full_{name}.py').write_text(text)
code=(root/'tests/nav_ablation/planner_regression.py').read_text().replace("runs/nav_ablation_20261114/planner_regression","runs/nav_ablation_20261114/selected_planner_regression").replace('forward_arcs_lattice.json','forward_preferred_lattice.json')
(root/'tests/nav_ablation/selected_planner_regression.py').write_text(code)
