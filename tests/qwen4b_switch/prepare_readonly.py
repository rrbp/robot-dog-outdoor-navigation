from pathlib import Path
root=Path('/home/zhaolab/outdoor_navigation')
s=(root/'tests/list_places_check/verify_real_model.py').read_text()
s=s.replace("OUT=ROOT/'runs/list_places_check'","OUT=ROOT/'runs/qwen4b_switch_20261116/list_places'")
(root/'tests/qwen4b_switch/verify_list_places.py').write_text(s)
