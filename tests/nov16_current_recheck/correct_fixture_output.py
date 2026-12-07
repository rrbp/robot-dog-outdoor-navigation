from pathlib import Path
import json,hashlib,os
R=Path('/home/zhaolab/outdoor_navigation');A=R/'runs/nov16_current_recheck_20261117';O=R/'runs/nav_fix_20261117'
def result_from_log(p):
 s=p.read_text();start=s.rfind('{\n  "manual_takeover"');assert start>=0
 return json.JSONDecoder().raw_decode(s[start:])[0]
fresh=result_from_log(A/'agent_state_integration.log')
old=result_from_log(O/'agent_state_installed_integration.log')
p=O/'agent_state_integration.json';assert json.loads(p.read_text())==fresh
(A/'agent_state_integration.json').write_text(json.dumps(fresh,indent=2))
p.write_text(json.dumps(old,indent=2))
script=R/'tests/nov16_current_recheck/agent_state_integration.py'
s=script.read_text().replace('runs/nav_fix_20261117','runs/nov16_current_recheck_20261117');script.write_text(s)
audit={'corrected_test_output_path':str(A/'agent_state_integration.json'),'old_test_summary_restored_from':str(O/'agent_state_installed_integration.log'),'restored_summary_sha256':hashlib.sha256(p.read_bytes()).hexdigest(),'fresh_summary_matches_current_test_stdout':True,'note':'Copied fixture initially retained old summary directory; raw old/current logs were preserved, summaries separated and test output path corrected.'}
(A/'fixture_output_correction.json').write_text(json.dumps(audit,indent=2));os.sync();print(json.dumps(audit))
