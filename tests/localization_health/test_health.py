"""Source-time health behavior shared by live navigation and field replay."""

import math

import pytest

from outdoor_navigation.localization_health import LocalizationHealth


IDENTITY = (0.0, 0.0, 0.0, 1.0)


def health_with_map(**parameters):
    health = LocalizationHealth(**parameters)
    health.set_map((-20.0, -20.0, 0.0), IDENTITY, 1.0, 40, 40)
    return health


def sample(health, stamp, x=0.0, y=0.0, vx=0.0, vy=0.0, *, info=True, base=True):
    if base:
        health.add_base(stamp, vx, vy, True)
    if info:
        health.add_info(stamp)
    health.add_odom(stamp, (x, y, 0.0), IDENTITY)
    return health.evaluate(stamp)


def stationary_fix(**parameters):
    health = health_with_map(**parameters)
    for step in range(9):
        sample(health, step / 4)
    assert health.add_anchor(2.0, (0.0, 0.0, 0.0), IDENTITY)
    assert health.evaluate(2.0)[:2] == ("OK", "tracking")
    return health


def test_info_heartbeat_without_native_pose_cannot_initialize_tracking():
    health = health_with_map()
    for step in range(16):
        assert sample(health, step / 4)[:2] == ("NO_MATCH", "waiting_native_map_pose")


def test_short_native_no_match_keeps_healthy_anchor():
    health = stationary_fix()
    for step in range(9, 17):
        # Matched and unmatched Info use the same heartbeat API. Only a
        # native pose updates the anchor, so these calls cannot refresh it.
        state, reason, details = sample(health, step / 4)
        assert (state, reason) == ("OK", "tracking")
        assert details["last_native_match_age_s"] == step / 4 - 2


@pytest.mark.parametrize(
    ("stamp", "position", "quaternion", "reason"),
    [
        (2.25, (math.nan, 0.0, 0.0), IDENTITY, "invalid_lio_pose"),
        (math.nan, (0.0, 0.0, 0.0), IDENTITY, "invalid_lio_pose"),
        (math.inf, (0.0, 0.0, 0.0), IDENTITY, "invalid_lio_pose"),
        (2.25, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0), "invalid_lio_pose"),
        (2.0, (0.0, 0.0, 0.0), IDENTITY, "lio_stamp_not_increasing"),
        (1.75, (0.0, 0.0, 0.0), IDENTITY, "lio_stamp_not_increasing"),
    ],
)
def test_invalid_odometry_revokes_usability_until_relocalized(stamp, position, quaternion, reason):
    health = stationary_fix()
    health.add_odom(stamp, position, quaternion)
    assert health.evaluate(2.25)[:2] == ("DEGRADED", reason)
    assert sample(health, 2.5)[:2] == ("DEGRADED", f"awaiting_relocalization_after_{reason}")
    assert health.add_anchor(2.5, (0.0, 0.0, 0.0), IDENTITY)
    assert health.evaluate(2.5)[:2] == ("OK", "tracking")


def test_native_pose_at_invalid_odometry_stamp_cannot_clear_latch():
    health = stationary_fix()
    health.add_odom(2.25, (math.nan, 0.0, 0.0), IDENTITY)
    assert not health.add_anchor(2.25, (0.0, 0.0, 0.0), IDENTITY)
    assert sample(health, 2.5)[:2] == ("DEGRADED", "awaiting_relocalization_after_invalid_lio_pose")
    health.add_anchor(2.25, (0.0, 0.0, 0.0), IDENTITY)
    assert health.evaluate(2.5)[:2] == ("DEGRADED", "awaiting_relocalization_after_invalid_lio_pose")
    assert health.add_anchor(2.5, (0.0, 0.0, 0.0), IDENTITY)
    assert health.evaluate(2.5)[:2] == ("OK", "tracking")


def test_sustained_excessive_lio_speed_fails_with_matching_body_motion():
    health = stationary_fix()
    health.add_base(2.125, 2.5, 0.0, True)
    for step in range(9, 12):
        state, reason, details = sample(health, step / 4, x=(step - 8) * 0.625, vx=2.5)
    assert (state, reason) == ("DEGRADED", "lio_speed_exceeds_limit")
    assert details["lio_speed_mps"] == 2.5
    assert details["lio_window_displacement_m"] <= details["motion_limit_m"]


def test_odom_source_gap_invalidates_existing_anchor():
    health = stationary_fix()
    health.add_base(2.25, 0.0, 0.0, True)
    health.add_base(2.5, 0.0, 0.0, True)
    assert sample(health, 2.75)[:2] == ("DEGRADED", "awaiting_relocalization_after_lio_source_gap")


def test_sustained_disagreement_latches_until_healthy_with_new_anchor():
    health = stationary_fix()
    for step in range(9, 13):
        assert sample(health, step / 4, x=(step - 8) / 4)[:2] == ("OK", "tracking")
    state, reason, details = sample(health, 3.25, x=1.25)
    assert (state, reason) == ("DEGRADED", "lio_base_motion_disagreement")
    assert details["base_window_travel_m"] == 0.0
    assert details["lio_window_displacement_m"] == 1.25

    # An updated native pose during disagreement cannot make navigation usable.
    health.add_anchor(3.25, (0.0, 0.0, 0.0), IDENTITY)
    assert health.evaluate(3.25)[:2] == ("DEGRADED", "lio_base_motion_disagreement")
    for step in range(14, 22):
        result = sample(health, step / 4, x=1.25)
    assert result[:2] == ("DEGRADED", "awaiting_relocalization_after_lio_base_motion_disagreement")
    assert health.add_anchor(5.25, (0.0, 0.0, 0.0), IDENTITY)
    assert health.evaluate(5.25)[:2] == ("OK", "tracking")


def test_near_future_native_pose_during_fault_cannot_clear_latch_after_motion_stops():
    health = stationary_fix()
    for step in range(9, 19):
        result = sample(health, step / 4, x=min((step - 8) / 4, 1.25))
    assert result[:2] == ("DEGRADED", "lio_base_motion_disagreement")
    # A native stamp can lead the latest LIO within alignment tolerance.
    # This native fix arrives while the disagreement is still active.
    health.add_anchor(4.625, (0.0, 0.0, 0.0), IDENTITY)
    assert health.evaluate(4.625)[0] == "DEGRADED"
    assert sample(health, 4.75, x=1.25)[:2] == (
        "DEGRADED", "awaiting_relocalization_after_lio_base_motion_disagreement",
    )
    assert health.add_anchor(4.75, (0.0, 0.0, 0.0), IDENTITY)
    assert health.evaluate(4.75)[:2] == ("OK", "tracking")


@pytest.mark.parametrize("invalid_stamp", [math.nan, math.inf, -math.inf, 1.0])
def test_invalid_or_unaligned_native_stamp_cannot_initialize_tracking(invalid_stamp):
    health = health_with_map(require_base_velocity=False)
    sample(health, 2.0)
    assert not health.add_anchor(invalid_stamp, (0.0, 0.0, 0.0), IDENTITY)
    assert health.evaluate(2.0)[:2] == ("NO_MATCH", "waiting_native_map_pose")


def test_future_native_pose_cannot_enable_current_navigation():
    health = health_with_map(require_base_velocity=False)
    sample(health, 2.0)
    health.add_anchor(2.125, (0.0, 0.0, 0.0), IDENTITY)
    assert health.evaluate(2.0)[0] != "OK"


@pytest.mark.parametrize("stale_stream", ["lio", "info", "base"])
def test_health_heartbeat_cannot_refresh_stale_inputs(stale_stream):
    health = stationary_fix()
    for step in range(9, 23):
        stamp = step / 4
        if stale_stream == "lio":
            health.add_info(stamp)
            health.add_base(stamp, 0.0, 0.0, True)
            result = health.evaluate(stamp)
        else:
            result = sample(health, stamp, info=stale_stream != "info", base=stale_stream != "base")
    state, reason, _ = result
    assert state == "DEGRADED"
    assert reason in {
        "lio": {"lio_stale"},
        "info": {"rtab_info_stale"},
        "base": {"base_velocity_stale", "base_velocity_unavailable"},
    }[stale_stream]
    assert health.evaluate(5.6)[:2] == (state, reason)


def test_native_age_expires_despite_fresh_inputs():
    health = stationary_fix(native_max_age_s=1.0)
    for step in range(9, 13):
        assert sample(health, step / 4)[0] == "OK"
    assert sample(health, 3.25)[:2] == ("DEGRADED", "native_match_expired")


def test_native_distance_uses_traveled_path_even_after_return():
    health = stationary_fix(native_max_distance_m=0.75)
    for step, x in enumerate((0.25, 0.5, 0.25, 0.0), start=9):
        result = sample(health, step / 4, x=x, vx=1.0)
    state, reason, details = result
    assert (state, reason) == ("DEGRADED", "native_match_travel_exceeded")
    assert details["travel_since_native_match_m"] == 1.0
    assert details["map_position"] == [0.0, 0.0, 0.0]


@pytest.mark.parametrize(("vx", "vy"), [(0.8, 0.0), (0.0, -0.8), (0.6, 0.4)])
def test_forward_lateral_and_diagonal_body_motion_remain_usable(vx, vy):
    health = health_with_map()
    for step in range(9):
        stamp = step / 4
        sample(health, stamp, x=vx * stamp, y=vy * stamp, vx=vx, vy=vy)
    assert health.add_anchor(2.0, (0.0, 0.0, 0.0), IDENTITY)
    for step in range(9, 21):
        stamp = step / 4
        state, reason, details = sample(health, stamp, x=vx * stamp, y=vy * stamp, vx=vx, vy=vy)
        assert (state, reason) == ("OK", "tracking")
        assert details["lio_window_displacement_m"] == pytest.approx(details["base_window_travel_m"])


def test_rotated_map_bounds_check_propagated_anchor_in_grid_coordinates():
    health = LocalizationHealth(require_base_velocity=False)
    yaw_90 = (0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5))
    sample(health, 0.0)
    assert health.add_anchor(0.0, (9.0, 21.5, 0.0), yaw_90)
    assert health.evaluate(0.0)[:2] == ("DEGRADED", "waiting_map")
    # Grid-local (1.5, 1) lies inside its 2m x 3m rectangle. Increasing
    # odom X moves along map Y because the native anchor has a 90° yaw.
    health.set_map((10.0, 20.0, 0.0), yaw_90, 0.5, 4, 6)
    assert health.evaluate(0.0)[:2] == ("OK", "tracking")
    state, reason, details = sample(health, 0.5, x=0.75)
    assert (state, reason) == ("DEGRADED", "outside_map_bounds")
    assert details["map_position"] == pytest.approx([9.0, 22.25, 0.0])
