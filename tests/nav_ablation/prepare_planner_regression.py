from pathlib import Path
root=Path('/home/zhaolab/outdoor_navigation');out=root/'runs/nav_ablation_20261114'
code=(root/'tests/nav_revision/planner_checks.py').read_text()
code=code.replace("out=root/'runs/nav_revision_20261114'","out=root/'runs/nav_ablation_20261114/planner_regression';out.mkdir(exist_ok=True)")
code=code.replace("str(out/'native_build/planner')","str(root/'runs/nav_revision_20261114/native_build/planner')")
code=code.replace("params=profile['planner_server']['ros__parameters']", "params=profile['planner_server']['ros__parameters']\nparams['GridBased']['lattice_filepath']=str(root/'runs/nav_ablation_20261114/forward_arcs_lattice.json')\nos.environ['LD_LIBRARY_PATH']=str(root/'build/nav2_smac_planner')+':'+os.environ.get('LD_LIBRARY_PATH','')")
(root/'tests/nav_ablation/planner_regression.py').write_text(code)
