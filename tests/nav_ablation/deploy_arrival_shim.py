import json,hashlib
from pathlib import Path
root=Path('/home/zhaolab/outdoor_navigation');out=root/'runs/nav_ablation_20261114'
for mode in ('omni','diff'):
    for condition in ('normal','slow'):
        r=json.loads((out/f'full_shim_{mode}_{condition}/result.json').read_text())
        assert r['status']==4 and r['goal_distance']<.3 and r['body_contact_samples']==0,r
        if mode=='diff':assert r['raw_vy_max']==r['smoothed_vy_max']==r['final_vy_max']==0.
p=root/'application/outdoor_navigation/field_profile.py';old=p.read_text()
assert hashlib.sha256(p.read_bytes()).hexdigest()=='a491dc3018ffb619a409bb324c005d4b2121aebdc7cadfac49de1e6b2d3178cf'
(out/'before_arrival_shim_field_profile.py').write_bytes(p.read_bytes())
new=old.replace('from math import hypot','from math import hypot, pi')
new=new.replace('    controller["general_goal_checker"] = {"stateful": False}','    controller["general_goal_checker"] = {"stateful": False}\n    # Nav2 1.3.13 initializes the shim position checker under this exact key.\n    controller[".position_checker.stateful"] = False')
new=new.replace('    controller["FollowPath"].update(\n','    controller["FollowPath"].update(\n        plugin="nav2_rotation_shim_controller::RotationShimController",\n        primary_controller="nav2_mppi_controller::MPPIController",\n        # Shim only final heading: keep MPPI in charge of normal path following.\n        angular_dist_threshold=pi, angular_disengage_threshold=pi,\n        rotate_to_goal_heading=True, rotate_to_heading_angular_vel=wz,\n        max_angular_accel=1.0, closed_loop=True, use_path_orientations=True,\n')
p.write_text(new)
package=root/'application/package.xml';(out/'before_arrival_shim_package.xml').write_bytes(package.read_bytes())
text=package.read_text();assert 'nav2_rotation_shim_controller' not in text
package.write_text(text.replace('  <exec_depend>outdoor_nav2_field_plugins</exec_depend>','  <exec_depend>outdoor_nav2_field_plugins</exec_depend>\n  <exec_depend>nav2_rotation_shim_controller</exec_depend>'))
(out/'arrival_shim_deployment.json').write_text(json.dumps([dict(path=str(f),sha256=hashlib.sha256(f.read_bytes()).hexdigest())for f in (p,package)],indent=2))
code=(root/'tests/nav_ablation/full_production.py').read_text().replace("scene=out/'full_production'","scene=out/'full_production_final'")
(root/'tests/nav_ablation/full_production_final.py').write_text(code)
print('Omni default retained. Native terminal rotation shim enabled; MPPI weights and acceleration limits unchanged.')
