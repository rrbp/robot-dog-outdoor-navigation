"""Verify heading, arrival yaw, and lateral avoidance with native field MPPI."""
import json

from simulate import ROOT, run_case, write_test_map


def main():
    output = ROOT / "runs/path_tracking/field_heading"
    meta = write_test_map(output)
    cases = [(False, False), (None, False), (None, True)]
    results = []
    for heading_override, obstacle in cases:
        result = run_case(5, obstacle, 0., meta, output=output, start_yaw=-.55, heading=heading_override)
        results.append(result)
        print(json.dumps(result, indent=2), flush=True)
    (output / "comparison.json").write_text(json.dumps(results, indent=2))
    baseline, clear, blocked = results
    assert all(r.get("status") == 4 and r["stack_exit"] == 0 for r in results), results
    assert not baseline["use_path_orientations"]
    assert clear["use_path_orientations"] and blocked["use_path_orientations"]
    assert all(r["max_smoother_tangent_error_deg"] < .001 for r in (clear, blocked))
    assert clear["smoothing_max_displacement_m"] == baseline["smoothing_max_displacement_m"]
    assert clear["straight_abs_yaw_median_deg"] < 5.
    assert clear["straight_abs_vy_mean_m_s"] < .05
    assert clear["approach_abs_yaw_max_deg"] < 10.
    assert clear["after_turn_abs_yaw_error_median_deg"] < 10.
    assert clear["corner_xtrack_max_m"] < .15
    assert all(abs(r["endpoint"][2]) <= .25 for r in (clear, blocked))
    assert blocked["obstacle_center_min_m"] > .55
    assert blocked["peak_abs_vy"] > .10


if __name__ == "__main__":
    main()
