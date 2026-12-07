import hashlib,json,shutil
from pathlib import Path
from generate_forward_lattice import generate
root=Path('/home/zhaolab/outdoor_navigation');work=root/'tests/nav_ablation';out=root/'runs/nav_ablation_20261114'
path=root/'application/outdoor_navigation/field_profile.py';old=path.read_text()
assert old==(work/'field_profile.before.py').read_text(),'Profile changed since inspection'
for name in ('arrival','arrival_repeat','arrival_slow'):
    r=json.loads((out/f'full_{name}/result.json').read_text())
    assert r['status']==4 and r['goal_distance']<.3 and r['body_contact_samples']==0,r
asset=root/'application/config/lite3_forward_lattice_30cm.json';assert not asset.exists()
generated=generate(root,asset)
assert generated==json.loads((out/'forward_complete_lattice.json').read_text())
shutil.copy2(work/'generate_forward_lattice.py',root/'application/scripts/generate_forward_lattice.py')
new=old.replace('    profile_path = application / "config/lite3_field.yaml"','    profile_path = application / "config/lite3_field.yaml"\n    lattice_path = application / "config/lite3_forward_lattice_30cm.json"')
new=new.replace('    controller["min_y_velocity_threshold"] = 0.001','    controller["min_y_velocity_threshold"] = 0.001\n    # Both position and heading must be satisfied by the current pose.\n    controller["general_goal_checker"] = {"stateful": False}')
new=new.replace('        LateralDampingCritic={"cost_weight": 8.0, "response_delay": 0.35},','        # Isolated ablation: score alone improved 11/12 paired tracking runs.\n        LateralDampingCritic={"cost_weight": 8.0, "response_delay": 0.35},')
new=new.replace('str(application / "config/lite3_omni_lattice_30cm.json")','str(lattice_path)')
new=new.replace('(profile_path, Path(__file__), nav2_path, controller_path, base_path,','(profile_path, Path(__file__), lattice_path, nav2_path, controller_path, base_path,')
(out/'before_final_config/field_profile.py').write_bytes(path.read_bytes());path.write_text(new)
records=[]
for p in (path,asset,root/'application/scripts/generate_forward_lattice.py'):
    records.append(dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest()))
(out/'profile_deployment.json').write_text(json.dumps(records,indent=2));print(json.dumps(records,indent=2))
# Final smoke uses installed entry points and default parameters, no overrides.
code=(root/'tests/nav_revision/nav2_simulation.py').read_text().replace("out=root/'runs/nav_revision_20261114';scene=out/'simulation'","out=root/'runs/nav_ablation_20261114';scene=out/'full_production'")
(work/'full_production.py').write_text(code)
