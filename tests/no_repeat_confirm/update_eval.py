from pathlib import Path
import shutil,json,hashlib
r=Path('/home/zhaolab/outdoor_navigation');p=r/'navigation_agent/eval/testset.yaml';s=p.read_text();out=r/'runs/no_repeat_confirm_20261116'
shutil.copy2(p,out/'before_testset.yaml')
rows=s.splitlines()
for i,line in enumerate(rows):
 if 'id: chg_01,' in line:rows[i]='- {id: chg_01, scenario: {active_task: east_gate}, turns: [{say: 改去图书馆, expect: [find_place, preview_route, cancel_navigation, start_navigation], args: {start_navigation: {place_id: library}}}]}'
 if 'id: chg_02,' in line:rows[i]='- {id: chg_02, scenario: {active_task: west_gate}, turns: [{say: 不去西门了，去食堂, expect: [find_place, preview_route, cancel_navigation, start_navigation], args: {start_navigation: {place_id: canteen}}}]}'
 if 'id: chg_03,' in line:rows[i]='- {id: chg_03, scenario: {active_task: east_gate}, turns: [{say: 改去食堂, expect: [find_place, preview_route, cancel_navigation, start_navigation], args: {start_navigation: {place_id: canteen}}}]}'
 if 'long route needs confirmation' in line:rows[i]='# ---------------- explicit navigation starts in the same turn; legacy distance setting has no effect'
 if 'id: conf_01,' in line:rows[i]='- {id: direct_long_01, scenario: {robot_at: west_gate}, params: {confirm_distance_m: 20}, turns: [{say: 带我去东门, expect: [find_place, preview_route, start_navigation], args: {start_navigation: {place_id: east_gate}}}]}'
 if 'id: conf_02,' in line:rows[i]='- {id: direct_long_02, scenario: {robot_at: west_gate}, params: {confirm_distance_m: 20}, turns: [{say: 去东门, expect: [find_place, preview_route, start_navigation]}, {say: 不去了，停下, expect: [cancel_navigation]}]}'
p.write_text('\n'.join(rows)+'\n')
manifest=json.loads((out/'deployment.json').read_text())
for path,backup in [(p,out/'before_testset.yaml'),(r/'navigation_agent/src/dog_nav_agent/test/test_list_places.py',out/'before_test_list_places.py')]:
 manifest.append(dict(path=str(path),backup=str(backup),sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
(out/'deployment.json').write_text(json.dumps(manifest,indent=2))
