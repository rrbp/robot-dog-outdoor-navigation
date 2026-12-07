# Diagnostic transport fixture (not enabled)

FastDDS2.14.7 / rmw_fastrtps_cpp8.4.4. field_fastdds_candidate.xml only changes participant transports: explicit UDPv4 plus shared memory64MiB, SHM maximum message8MiB. No endpoint QoS/history/action policy. UDP retains default-console/probe discovery and interoperability.

Session-wide child environment, including launch and recorder, if a future A/B is explicitly enabled:
- RMW_IMPLEMENTATION=rmw_fastrtps_cpp
- FASTRTPS_DEFAULT_PROFILES_FILE=/home/zhaolab/outdoor_navigation/tests/field_readiness/fixtures/field_fastdds_candidate.xml
- RMW_FASTRTPS_USE_QOS_FROM_XML=0

The installed2.14.7 binary recognizes FASTRTPS_DEFAULT_PROFILES_FILE rather than the later FASTDDS_DEFAULT_PROFILES_FILE key. Participant transports load with USE_QOS_FROM_XML=0, verified by actual70,255,136byte mapped segments. Keep publication mode, reliability/durability/depth and Nav2 action QoS at their existing ROS values. Setting USE_QOS_FROM_XML=1 is unnecessary and can change unspecified memory-policy defaults to PREALLOCATED.

Validation: lxml.etree.XMLSchema(/opt/ros/jazzy/share/fastRTPS_profiles.xsd).assertValid(field_fastdds_candidate.xml) passed against the installed2.14.7 schema. tests/field_readiness/verify_fastdds_transport.py ran two processes in isolated domain81, localhost only: default/default, profile/profile, profile/default. Each pair received100/100 synthetic3MiB/6MiB samples; all6 children exited0. Default age median/max17.49/46.00ms, profile11.35/17.35ms, mixed9.33/25.38ms. Exact results and measured recorded payload sizes: runs/lio_live_check/fastdds_transport/.

This small test establishes parsing/application/compatibility. The monitor-only corrected session was fast in early light-load windows but exceeded0.9s during the later actual45s pressure test. Root then authorized copying this fixture to application/config/field_fastdds.xml and selecting it in field_env.sh for a separate future-session A/B. The fixture itself is not automatically loaded. Field pressure acceptance remains pending; see runs/lio_live_check/current_delay_audit/REPORT.md.

No global shell/system/service environment, sysctl, hardware, driver, SDK, endpoint QoS or SHM-file cleanup changed.

Sources:
- https://github.com/ros2/rmw_fastrtps/blob/8.4.4/README.md
- https://fast-dds.docs.eprosima.com/en/2.x/fastdds/transport/shared_memory/shared_memory.html
