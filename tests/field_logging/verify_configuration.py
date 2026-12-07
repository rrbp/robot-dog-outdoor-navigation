"""Resolve launch parameters without running any ROS nodes or sensor processes."""
from pathlib import Path
import importlib.util
import json
import math
import shutil
import yaml
from launch import LaunchContext
from launch.actions import IncludeLaunchDescription
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters

ROOT=Path('/home/zhaolab/outdoor_navigation')
OUT=ROOT/'runs/field_startup_checks/configuration'
OUT.mkdir(parents=True,exist_ok=True)

def module(name,path):
    spec=importlib.util.spec_from_file_location(name,path)
    result=importlib.util.module_from_spec(spec);spec.loader.exec_module(result);return result

def resolve(context,value):
    return perform_substitutions(context,normalize_to_list_of_substitutions(value))

runner=module('field_runner',ROOT/'application/scripts/outdoor_field_session.py')
folder=OUT/'generated'
if folder.exists():shutil.rmtree(folder)
folder.mkdir();manifest=runner.prepare(folder)
robot=yaml.safe_load((folder/'nav2_lite3_field.yaml').read_text())
base=yaml.safe_load((folder/'base_field.yaml').read_text())
assert robot['controller_server']['ros__parameters']['FollowPath']['vx_max']==1.0
assert robot['velocity_smoother']['ros__parameters']['max_velocity']==[1.0,0.5,0.4]
assert base['lite3_base_bridge']['ros__parameters']['max_vx']==1.0
assert robot['controller_server']['ros__parameters']['FollowPath']['motion_model']=='Omni'
assert robot['controller_server']['ros__parameters']['FollowPath']['vy_max']==.5
assert robot['controller_server']['ros__parameters']['min_y_velocity_threshold']==.001
assert base['lite3_base_bridge']['ros__parameters']['max_vy']==.5
assert base['lite3_base_bridge']['ros__parameters']['max_vy_measured']==.5
assert base['lite3_base_bridge']['ros__parameters']['lateral_sign']==1
assert math.isclose(robot['controller_server']['ros__parameters']['FollowPath']['prune_distance'],2.8*math.hypot(1,.5))
assert base['lite3_base_bridge']['ros__parameters']['state_timeout_s']==.2
assert robot['global_costmap']['global_costmap']['ros__parameters']['footprint_padding']==.05
ctx=LaunchContext()
ctx.launch_configurations.update(map_meta=str(runner.MAP_META),
    robot_params_file=str(folder/'nav2_lite3_field.yaml'),base_params_file=str(folder/'base_field.yaml'),
    nominal_speed='1.0',cmd_vel_topic='/grid_nav/cmd_vel',base_state_topic='/dog/base_state',
    battery_topic='/dog/battery',use_sim_time='false',start_sensors='true',with_agent='true',
    start_base_bridge='true',publish_map='false',autostart='false',use_composition='false',
    workspace=str(ROOT),sensor_output_dir=str(folder/'sensor_status'))
session=module('session_launch',ROOT/'application/launch/navigation_session.launch.py')
stack=module('stack_launch',ROOT/'navigation_agent/src/dog_nav_bringup/launch/grid_stack.launch.py')
includes=[]
for entry in session.generate_launch_description().entities:
    if isinstance(entry,IncludeLaunchDescription):
        args={k:resolve(ctx,v) for k,v in entry.launch_arguments};includes.append(args)
assert any(a.get('robot_params_file')==str(folder/'nav2_lite3_field.yaml') and a.get('base_params_file')==str(folder/'base_field.yaml') and a.get('nominal_speed')=='1.0' for a in includes)
assert any(a.get('output_dir')==str(folder/'sensor_status') for a in includes)
nodes={}
for entry in stack.generate_launch_description().entities:
    if isinstance(entry,IncludeLaunchDescription):
        args={k:resolve(ctx,v) for k,v in entry.launch_arguments}
        assert args['robot_params_file']==str(folder/'nav2_lite3_field.yaml')
    if isinstance(entry,Node):
        name=resolve(ctx,entry._Node__node_name)
        # Inspect normalized parameters only; never execute the Node action.
        params=evaluate_parameters(ctx,entry._Node__parameters)
        nodes[name]=[str(p) if isinstance(p,Path) else p for p in params]
assert nodes['nav_executive'][-2]['nominal_speed']==1.0
assert nodes['lite3_base_bridge'][0]==str(folder/'base_field.yaml')
assert nodes['lite3_base_bridge'][-1]['publish_odom_tf'] is False
assert nodes['lite3_base_bridge'][-1]['odom_topic']=='/dog/leg_odom'
output={'passed':True,'all_speed_layers_m_s':1.0,'lateral_limit_m_s':.5,'turn_limit_rad_s':.4,
        'motion_model':'Omni','mppi_prune_distance_m':2.8*math.hypot(1,.5),'no_automatic_arm_or_goal':True,
        'no_ros_or_hardware_processes_started':True,'resolved_stack_node_parameters':nodes,
        'manifest':manifest}
(OUT/'result.json').write_text(json.dumps(output,ensure_ascii=False,indent=2))
print('PASS: runtime files + session/stack parameter propagation; no node executed')
