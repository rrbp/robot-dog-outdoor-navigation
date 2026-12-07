# Field localization health replay

Run on the board from the authoritative repository:

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
source navigation_agent/install/local_setup.bash
python3 tests/localization_health/replay.py
```

The recorder's 32 closed, unchunked MCAP files are opened read-only. The
player skips the other payloads and republishes the original CDR for
`/lio/odom`, `/dog/base_state`, `/rtabmap/info`, `/rtabmap/localization_pose`,
`/tf`, `/tf_static` and `/map` in stable recorder receive-time order. A
separate `/clock` stream preserves recorded intervals, with extra ticks every
50 ms of simulated time. Playback uses up to 12× wall-time acceleration and
pauses simulated time at service probes. Original message source stamps are
unchanged.

The real localization adapter and two real grid-mode NavExecutive instances
run on ROS domain 86 with localhost discovery. The executive at
`/nav_executive` checks recorded drive readiness. The comparison executive at
`/localization_only/nav_executive` has drive readiness disabled to isolate the
localization gate. Both load the saved stride4 map and forward accepted
requests exclusively to `/localization_replay_sink/navigate_to_pose`, a fake
server that records the goal and immediately succeeds. Graph checks require
a single action sink and zero command-velocity publishers or base bridges.
The player excludes the recording's historical localization status.

This exercise uses recorded estimator outputs. It leaves FAST-LIVO2, RTAB-Map,
Nav2 control and the base bridge stopped. Results are stored in
`runs/localization_health_replay/summary.json`. The executable fails if any
probe or isolation check fails. The report includes the imported module and
applied health-config hashes.
