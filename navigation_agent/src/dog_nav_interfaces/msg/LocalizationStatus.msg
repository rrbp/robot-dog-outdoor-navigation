# Published by the mapping/localization module on /localization/status.
# Shared interface: see navigation_agent/docs/shared_interfaces.md.
string STATE_OK="OK"
string STATE_DEGRADED="DEGRADED"
string STATE_LOST="LOST"

builtin_interfaces/Time stamp   # time this navigation-usability assessment was made
string state                    # OK / DEGRADED / LOST; NO_MATCH before the first native map pose
float32 score                   # current adapter: 1 if usable, 0 otherwise; not a confidence probability
