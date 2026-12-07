# Navigation status record (handoff manual 4.4). Every field has a fixed source.
# has_* flags are false when the source has not provided a value; the agent must then omit those fields.
string STATE_ACTIVE="ACTIVE"
string STATE_PAUSED="PAUSED"
string STATE_SUCCEEDED="SUCCEEDED"
string STATE_FAILED="FAILED"
string STATE_CANCELED="CANCELED"
string FAILURE_NAV2_ABORTED="NAV2_ABORTED"
string FAILURE_GOAL_REJECTED="GOAL_REJECTED"
string FAILURE_LOCALIZATION_LOST="LOCALIZATION_LOST"
string FAILURE_BASE_FAULT="BASE_FAULT"   # base bridge disarmed itself / robot not ready during the task

# nav_executive itself; place_name looked up in places.json
string task_id
string place_id
string place_name
string state                    # one of STATE_*
builtin_interfaces/Time state_since
float64 elapsed_s               # seconds since the goal was accepted

# navigate_to_pose feedback
bool has_feedback
float64 navigation_time_s       # feedback.navigation_time
float64 distance_remaining_m    # feedback.distance_remaining
float64 eta_s                   # feedback.estimated_time_remaining
int16 recoveries                # feedback.number_of_recoveries

# feedback.current_pose projected onto the route graph
bool has_current_edge
uint16 current_edge_id
string current_edge_name        # edge metadata.name; empty = edge has no name

string localization_state       # /localization/status state, or UNKNOWN after loc_timeout_s
uint16[] closed_edges_active    # close_road records not yet expired

# navigate_to_pose result
bool has_last_error
uint16 last_error_code
string last_error_msg
string failure_reason           # one of FAILURE_*, empty unless state is FAILED

string progress_text            # fixed template, see handoff manual 4.4
NavEvent[] events               # most recent max_events
