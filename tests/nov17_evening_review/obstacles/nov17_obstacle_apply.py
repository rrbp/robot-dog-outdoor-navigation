from pathlib import Path
import json,hashlib,shutil
R=Path('/home/zhaolab/outdoor_navigation');O=R/'runs/nov17_evening_review_20261117/obstacles';B=O/'before';B.mkdir(exist_ok=True)
paths=['application/nav2_field_plugins/CMakeLists.txt','application/outdoor_navigation/field_profile.py']
for p in paths:
 target=B/p;target.parent.mkdir(parents=True,exist_ok=True)
 if not target.exists():shutil.copy2(R/p,target)
for name in ['resolution_static_layer.cpp','resolution_static_plugins.xml']:shutil.copy2(O/'candidate_src'/name,R/'application/nav2_field_plugins'/name)
p=R/paths[0];s=p.read_text();insert='''add_library(resolution_static_layer SHARED resolution_static_layer.cpp)
target_compile_features(resolution_static_layer PRIVATE cxx_std_17)
ament_target_dependencies(resolution_static_layer nav2_costmap_2d nav_msgs pluginlib)
pluginlib_export_plugin_description_file(nav2_costmap_2d resolution_static_plugins.xml)
install(TARGETS resolution_static_layer LIBRARY DESTINATION lib)
'''
if 'add_library(resolution_static_layer 'not in s:p.write_text(s.replace('ament_package()',insert+'ament_package()'))
p=R/paths[1];s=p.read_text().replace('config/lite3_forward_only_lattice_30cm.json','config/lite3_forward_only_lattice_10cm.json')
old='        params["terrain_layer"] = {"plugin": "outdoor_navigation::TerrainLayer"}\n';new=old+'''        if name == "global_costmap":
            # Preserve the saved static occupancy while retaining 10 cm live obstacles.
            params["resolution"] = 0.10
            params["static_layer"] = {"plugin": "outdoor_navigation::ResolutionStaticLayer",
                                      "map_subscribe_transient_local": True,
                                      "subscribe_to_updates": False}
'''
if 'ResolutionStaticLayer'not in s:
 assert old in s;s=s.replace(old,new)
p.write_text(s)
lat=json.loads((R/'application/config/lite3_forward_only_lattice_30cm.json').read_text());lat['lattice_metadata']['grid_resolution']=.10;lat['lattice_metadata']['navigation_grid_resolution_note']='Only grid metadata changed; all metric motion poses and physical turning radii are preserved from the 30 cm navigation lattice.'
(R/'application/config/lite3_forward_only_lattice_10cm.json').write_text(json.dumps(lat))
changed=paths+['application/nav2_field_plugins/resolution_static_layer.cpp','application/nav2_field_plugins/resolution_static_plugins.xml','application/config/lite3_forward_only_lattice_10cm.json']
(O/'applied_manifest.json').write_text(json.dumps({p:hashlib.sha256((R/p).read_bytes()).hexdigest()for p in changed},indent=2));print('\n'.join(changed))
