from pathlib import Path
import re,json,hashlib
R=Path('/home/zhaolab/outdoor_navigation');T=R/'tests/nov16_current_recheck/tracking';A=R/'runs/nov16_current_recheck_20261117/tracking';T.mkdir(parents=True,exist_ok=True);A.mkdir(parents=True,exist_ok=True)
for name in ['tracking_final_loop.py','tracking_recorded_commands.py']:
 s=(R/'tests/nav_fix_20261117'/name).read_text();s=s.replace("=='117'","=='195'")
 s=s.replace("Path('/tmp/recheck_motion.json')","(root/'runs/nov16_current_recheck_20261117/inputs/recheck_motion.json')")
 s=s.replace("out=root/'runs/nav_fix_20261117'/os.getenv('TRACK_OUT','tracking')","out=root/'runs/nov16_current_recheck_20261117/tracking'/os.getenv('TRACK_OUT','closed_loop')")
 s=s.replace("out=root/'runs/nav_fix_20261117/tracking_recorded';out.mkdir(exist_ok=True)","out=root/'runs/nov16_current_recheck_20261117/tracking/recorded';out.mkdir(parents=True,exist_ok=True)")
 s=re.sub(r"mapyaml=root/'maps/[^']+/nav_grid.yaml'", "mapyaml=next((root/'maps').glob('1511*_454df17a1f50/nav_grid.yaml'))",s)
 # Freeze the original flattened parameters exactly; only cap vx for each test.
 first=s.index('params={}');last=s.index('\nmapyaml=',first) if name=='tracking_final_loop.py' else s.index('\nmaps=',first)
 s=s[:first]+'''params={'FollowPath':{}} # Parameters loaded per variant from archived or currently installed profile.
from outdoor_navigation.field_profile import write_field_profile
current_dir=out/'current_profile';current_dir.mkdir(exist_ok=True)
current_files,_,_=write_field_profile(current_dir)
current_cfg=yaml.safe_load(Path(current_files['robot_params_file']).read_text())['controller_server']['ros__parameters']
historical=yaml.safe_load((root/'runs/nav_fix_20261117/tracking_final_10/baseline.yaml').read_text())['nov13_mppi']['ros__parameters']
''' + s[last:]
 # After old hand-built settings are flattened, replace the entire config.
 needle=' flatten(cfg)\n'
 assert s.count(needle)==1
 s=s.replace(needle,''' flatten(cfg)
 flat=copy.deepcopy(historical)
 if variant=='rpp':
  flat={};flatten(current_cfg)
  flat['FollowPath.regenerate_noises']=False
 cap=float(os.getenv('TRACK_VMAX','1'))
 flat['FollowPath.vx_max']=cap;flat['FollowPath.desired_linear_vel']=cap
 f['vx_max']=cap
''')
 s=s.replace("if variant in ['forward','filter','angle','rpp']", "if variant in ['forward','filter','angle','rpp']")
 # Retain physical model and 150 s cut-off, capture loaded plugin path evidence.
 needle="rows=[]\n try:" if name=='tracking_recorded_commands.py' else "reached=False;arrival=None\n try:"
 insertion="\n import time as _time\n _time.sleep(.3)\n (out/f'{variant}_loaded_libraries.txt').write_text(''.join(l for l in Path(f'/proc/{p.pid}/maps').read_text().splitlines(True) if 'libforward_segment_controller' in l or 'libmppi_controller' in l))\n try:"
 if name=='tracking_recorded_commands.py':s=s.replace(needle,"rows=[]"+insertion)
 else:s=s.replace(needle,"reached=False;arrival=None"+insertion)
 (T/name).write_text(s)
manifest={str(p.relative_to(R)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [R/'application/nav2_field_plugins/forward_segment_controller.cpp',R/'build/outdoor_nav2_field_plugins/libforward_segment_controller.so',R/'runs/nav_fix_20261117/tracking_harness_build/tracking_controller',R/'runs/nav_fix_20261117/tracking_final_10/baseline.yaml',R/'runs/nov16_current_recheck_20261117/inputs/recheck_motion.json']}
(A/'input_source_hashes.json').write_text(json.dumps(manifest,indent=2));print(T)
