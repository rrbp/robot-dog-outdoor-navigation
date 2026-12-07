"""Request one native path, retaining the unmodified action result and inflated costmap."""
import json
import os
from pathlib import Path
import time

os.environ['ROS_DOMAIN_ID'] = '94'
os.environ['ROS_LOCALHOST_ONLY'] = '1'

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import GetCostmap
from rclpy.action import ActionClient
from rclpy.node import Node
from rosidl_runtime_py.convert import message_to_ordereddict


WORKSPACE = Path('/home/zhaolab/outdoor_navigation')
OUT = WORKSPACE / 'runs/arrival_pose_validation'
CASE = os.environ.get('PREVIEW_CASE', 'native')


rclpy.init()
node = Node('static_route_preview_client')
request = json.loads((OUT / 'requests.json').read_text())[int(os.environ.get('ARRIVAL_INDEX','0'))]
import sys
sys.path.insert(0,str(WORKSPACE / 'navigation_agent/src/dog_nav_map'))
from dog_nav_map.map_package import load_grid
if os.environ.get('ARRIVAL_FORMAL') == '1':
    place = load_grid(str(WORKSPACE / 'maps/lite3_480s_b/map_meta.yaml')).places[int(os.environ['ARRIVAL_INDEX'])]
    request['goal'] = place['approach_pose']
    request['name'] = place['name']
    request['goal_source'] = 'load_grid.places.approach_pose'
client = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
client.wait_for_server()

# Explicit map-frame endpoints avoid using the actual robot's pose or localization.
goal = ComputePathToPose.Goal()
goal.planner_id = 'GridBased'
goal.use_start = True
for name in ('start', 'goal'):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = node.get_clock().now().to_msg()
    pose.pose.position.x = float(request[name]['x'])
    pose.pose.position.y = float(request[name]['y'])
    import math
    yaw = request[name].get('yaw',0.0)
    pose.pose.orientation.z = math.sin(yaw/2)
    pose.pose.orientation.w = math.cos(yaw/2)
    setattr(goal, name, pose)

started = time.perf_counter()
future = client.send_goal_async(goal)
rclpy.spin_until_future_complete(node, future)
handle = future.result()
output = {'case': CASE, 'request': request, 'planner_id': goal.planner_id,
          'use_start': True, 'accepted': handle.accepted, 'status': None,
          'error_code': None, 'error_msg': None, 'planning_time': None, 'path': None}
if handle.accepted:
    future = handle.get_result_async()
    rclpy.spin_until_future_complete(node, future)
    wrapped = future.result()
    result = wrapped.result
    output.update(status=wrapped.status, error_code=result.error_code,
                  error_msg=result.error_msg,
                  planning_time=message_to_ordereddict(result.planning_time),
                  path=message_to_ordereddict(result.path))
output['action_wall_s'] = time.perf_counter() - started
(OUT / f'{CASE}.json').write_text(json.dumps(output, ensure_ascii=False, indent=2))

# Export the native costmap, not a separately reconstructed inflation approximation.
costmap_client = node.create_client(GetCostmap, '/global_costmap/get_costmap')
costmap_client.wait_for_service()
future = costmap_client.call_async(GetCostmap.Request())
rclpy.spin_until_future_complete(node, future)
costmap = future.result().map
np.savez_compressed(OUT / f'{CASE}_costmap.npz',
                   data=np.asarray(costmap.data, dtype=np.uint8).reshape(
                       costmap.metadata.size_y, costmap.metadata.size_x),
                   metadata_json=json.dumps(message_to_ordereddict(costmap.metadata)),
                   header_json=json.dumps(message_to_ordereddict(costmap.header)))
print(json.dumps({'case': CASE, 'accepted': output['accepted'], 'status': output['status'],
                  'error_code': output['error_code'], 'error_msg': output['error_msg'],
                  'action_wall_s': output['action_wall_s']}, ensure_ascii=False))
node.destroy_node()
rclpy.shutdown()
