from pathlib import Path
root=Path('/home/zhaolab/outdoor_navigation')
code=(root/'tests/nav_ablation/full_goal_weights20.py').read_text().replace("scene=out/'full_goal_weights20'","scene=out/'full_goal_weights20_slow'").replace('np.array([.2,.35,.2])','np.array([.3,.6,.3])')
(root/'tests/nav_ablation/full_goal_weights20_slow.py').write_text(code)
