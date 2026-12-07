# One find_road result: a named stretch of road, both directions included.
uint16[] edge_ids               # all route-graph edges of the segment, both directions
string name                     # edge metadata.name
string road_class               # edge metadata.class (sidewalk/road/plaza/ramp/stairs)
string start_node_name          # node metadata.name at each end; empty = unnamed
string end_node_name
float32 score                   # match score 0..1
