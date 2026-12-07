# One places.json record, unchanged (handoff manual 4.1).
string place_id
string name
string[] aliases
string category
string description               # empty = not provided
bool has_approach_node          # false for grid navigation
uint16 approach_node_id
bool has_approach_pose          # explicit arrival position and yaw are available
geometry_msgs/Pose2D approach_pose   # frame map; metres and radians
geometry_msgs/Polygon area_polygon   # frame map; empty = not provided
