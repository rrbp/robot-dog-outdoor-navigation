from pathlib import Path
root=Path('/home/zhaolab/outdoor_navigation')
for original,name in [('arcs','arcs_checked'),('arcs_rotation1','arcs_checked_rotation1')]:
    code=(root/f'tests/nav_ablation/full_{original}.py').read_text().replace(f"scene=out/'full_{original}'",f"scene=out/'full_{name}'")
    code=code.replace("rclpy.init();node=", "os.environ['LD_LIBRARY_PATH']=str(root/'build/nav2_smac_planner')+':'+os.environ.get('LD_LIBRARY_PATH','')\nrclpy.init();node=")
    (root/f'tests/nav_ablation/full_{name}.py').write_text(code)
