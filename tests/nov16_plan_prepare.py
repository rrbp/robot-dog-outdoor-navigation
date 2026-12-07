from pathlib import Path
import shutil
R=Path('/home/zhaolab/outdoor_navigation');T=R/'tests/nov16_current_recheck/planner';T.mkdir(parents=True,exist_ok=True)
src=R/'tests/nav17_validated_fix/planner'
(T/'planner_native.cpp').write_text((src/'planner_native.cpp').read_text().replace('!= "187"','!= "196"'))
shutil.copy2(src/'CMakeLists.txt',T/'CMakeLists.txt')
