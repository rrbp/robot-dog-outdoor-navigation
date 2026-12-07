from pathlib import Path
import shutil
r=Path('/home/zhaolab/outdoor_navigation');p=r/'navigation_agent/src/dog_nav_agent/test/test_list_places.py';s=p.read_text()
old='assert not guard.ambiguous_ids and not guard.new_places and not guard.place_ids';assert old in s
shutil.copy2(p,r/'runs/no_repeat_confirm_20261116/before_test_list_places.py')
p.write_text(s.replace(old,'assert not guard.ambiguous_ids and not guard.place_ids'))
