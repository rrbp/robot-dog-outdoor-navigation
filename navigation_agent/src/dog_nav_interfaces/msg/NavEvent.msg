# One event in the navigation status record (handoff manual 4.4).
string TYPE_TASK_ACCEPTED="task_accepted"
string TYPE_EDGE_CHANGED="edge_changed"
string TYPE_RECOVERY="recovery"
string TYPE_ROAD_CLOSED="road_closed"
string TYPE_ROAD_REOPENED="road_reopened"
string TYPE_LOCALIZATION_CHANGED="localization_changed"
string TYPE_MAP_UPDATED="map_updated"
string TYPE_TASK_FINISHED="task_finished"
string TYPE_OBSTACLE_SEEN="obstacle_seen"

builtin_interfaces/Time t
string type                     # one of TYPE_*
string source                   # interface the event was derived from, e.g. navigate_to_pose/feedback, /localization/status, close_road
string detail_json              # event-specific fields as a JSON object, built by code only (never by the LLM)
