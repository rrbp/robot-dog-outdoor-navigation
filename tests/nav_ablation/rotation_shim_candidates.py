from pathlib import Path
root=Path('/home/zhaolab/outdoor_navigation')
for condition in ('normal','slow'):
    for mode in ('omni','diff'):
        original=f'paired_{mode}_{condition}';name=f'shim_{mode}_{condition}'
        code=(root/f'tests/nav_ablation/full_{original}.py').read_text().replace(f"scene=out/'full_{original}'",f"scene=out/'full_{name}'")
        code=code.replace("cfgpath.write_text(yaml.safe_dump(cfg))", "cfg['controller_server']['ros__parameters']['FollowPath'].update(plugin='nav2_rotation_shim_controller::RotationShimController',primary_controller='nav2_mppi_controller::MPPIController',rotate_to_goal_heading=True,angular_dist_threshold=3.141592653589793,angular_disengage_threshold=3.141592653589793,rotate_to_heading_angular_vel=.4,max_angular_accel=1.,closed_loop=True,use_path_orientations=True);cfg['controller_server']['ros__parameters']['.position_checker.stateful']=False;cfgpath.write_text(yaml.safe_dump(cfg))")
        (root/f'tests/nav_ablation/full_{name}.py').write_text(code)
