from pathlib import Path
import hashlib,json,os
R=Path('/home/zhaolab/outdoor_navigation');T=R/'tests/nov16_current_recheck';A=R/'runs/nov16_current_recheck_20261117'
T.mkdir(exist_ok=True);A.mkdir(exist_ok=True);(A/'inputs').mkdir(exist_ok=True)
src=R/'tests/nav_fix_20261117'
for name in ['collision_monitor_delay.py','agent_state_integration.py','agent_state_history.py']:
 s=(src/name).read_text()
 s=s.replace("== '191'","== '193'").replace("=='119'","=='193'")
 s=s.replace('runs/nav_fix_20261117/collision_monitor','runs/nov16_current_recheck_20261117/collision_monitor')
 s=s.replace('runs/nav_fix_20261117/agent_state_integration','runs/nov16_current_recheck_20261117/agent_state_integration')
 s=s.replace('runs/nav_fix_20261117/agent_state_history','runs/nov16_current_recheck_20261117/agent_state_history')
 s=s.replace("Path('/tmp/recheck_ops.json')","Path('/home/zhaolab/outdoor_navigation/runs/nov16_current_recheck_20261117/inputs/recheck_ops.json')")
 (T/name).write_text(s)
paths=['application/nav2_field_plugins/forward_segment_controller.cpp','application/nav2_field_plugins/terrain_layer.cpp','application/outdoor_navigation/field_profile.py','application/outdoor_navigation/terrain_obstacles.py','application/outdoor_navigation/terrain_detection.py','application/outdoor_navigation/terrain_fusion.py','navigation_agent/src/dog_nav_bringup/config/lidar_obstacles.yaml','navigation_agent/src/dog_nav_agent/dog_nav_agent/agent.py','navigation_agent/src/dog_nav_nodes/dog_nav_nodes/nav_executive.py','navigation_agent/src/dog_nav_base/dog_nav_base/bridge_core.py']
manifest={p:hashlib.sha256((R/p).read_bytes()).hexdigest() for p in paths if (R/p).exists()}
(A/'current_source_manifest.json').write_text(json.dumps(manifest,indent=2));os.sync()
print(json.dumps({'output':str(A),'files':len(manifest)}))
