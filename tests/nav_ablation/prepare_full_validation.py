from pathlib import Path
root=Path('/home/zhaolab/outdoor_navigation');out=root/'runs/nav_ablation_20261114'
source=(root/'tests/nav_revision/nav2_simulation.py').read_text()
launch=(root/'navigation_agent/src/dog_nav_bringup/launch/grid_nav.launch.py').read_text()
for name,window in [('before',.2),('final',0.)]:
    target=out/f'full_{name}.launch.py'
    old='executable="planar_navigation", parameters=[{"use_sim_time": use_sim_time}]'
    new='executable="planar_navigation", parameters=[{"use_sim_time": use_sim_time, "velocity_window_s": '+str(window)+'}]'
    assert old in launch
    target.write_text(launch.replace(old,new))
    code=source.replace("out=root/'runs/nav_revision_20261114';scene=out/'simulation'",f"out=root/'runs/nav_ablation_20261114';scene=out/'full_{name}'")
    code=code.replace("'dog_nav_bringup','grid_nav.launch.py'",repr(str(target)))
    code=code.replace('scene.mkdir(exist_ok=True)','scene.mkdir(exist_ok=True)')
    (root/f'tests/nav_ablation/full_{name}.py').write_text(code)
print('Full Nav2 fixtures prepared; only synthetic body; domains enforced by fixture.')
