# State of the robot base bridge (dog_nav_base lite3_base_bridge), published at the state rate.
# All robot values come from the robot's own state packets (Lite3 0x0901); cmd_* are what the bridge sent.
builtin_interfaces/Time stamp
bool connected        # state packets arrive (age <= state_timeout_s)
bool armed            # operator allowed the bridge to take control (~/arm); cleared by any fault
bool in_control       # bridge currently holds autonomous control and sends velocity packets
bool ready            # connected, basic_state == ready_basic_state, roll/pitch within max_tilt_deg
string fault          # why the bridge last disarmed itself; empty = none since the last ~/arm
int32 basic_state
int32 gait_state
int32 motion_state
float64 battery_pct   # -1 = unknown
float64 roll_deg
float64 pitch_deg
float64 yaw_deg
float64 vx            # measured body velocity, m/s (forward)
float64 vy            # measured body velocity, m/s (left)
float64 wz            # measured yaw rate, rad/s (ROS convention, counter-clockwise positive)
float64 cmd_vx        # last forward velocity sent, m/s (after limits)
float64 cmd_vy        # last left velocity sent, m/s (ROS convention, after limits)
float64 cmd_wz        # last yaw rate sent, rad/s (ROS convention, after limits)
