# Published by the mapping module on /map_update_notice when a new map package is ready.
# Shared interface: see navigation_agent/docs/shared_interfaces.md.
string map_version              # version folder name under /opt/dog_nav/maps/
string map_dir                  # absolute path of that version folder
string[] changed                # files that differ from parent_version, e.g. route_graph.geojson, places.json, nav_grid.yaml
geometry_msgs/Polygon changed_region  # area that changed, frame map, metres; empty = not specified
