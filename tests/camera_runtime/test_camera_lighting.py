"""Deterministic unit tests for camera_lighting_controller (day/night FSM + depth guards)."""
import os
import sys
import time
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, 'application', 'live'))

from camera_lighting_controller import (  # noqa: E402
    AdaptiveLightingStateMachine,
    DepthPostProcessor,
    LightingMetrics,
    load_camera_tuning_config,
    measure_color_lighting,
)


def _mk_metrics(lux: float, glare: bool = False, sat: float = 0.0, luma: float = 80.0) -> LightingMetrics:
    return LightingMetrics(
        lux_index=lux,
        smoothed_lux_index=lux,
        mean_luma=luma,
        p98_luma=250.0 if glare else luma,
        sat_ratio=sat,
        upper_sat_ratio=sat,
        color_exp=100,
        color_gain=16,
        used_ae_metadata=True,
        glare_detected=glare,
    )


def test_config_and_env_overrides():
    cfg = load_camera_tuning_config(os.path.join(ROOT, 'application', 'config', 'camera_strong_light.json'))
    assert cfg['enabled'] is True
    assert cfg['preset'] == 'AMR with IR-Pass'
    assert cfg['profiles']['day']['hardware_properties']['ir_brightness'] == 25
    assert cfg['profiles']['night']['hardware_properties']['ir_brightness'] == 65
    assert cfg['profiles']['day']['sdk_filters']['FalsePositiveFilter']['params']['fpTextureSparsityFilterEnable'] == 1.0

    # One-click rollback via env var
    os.environ['CAMERA_STRONG_LIGHT_TUNING'] = '0'
    try:
        cfg_off = load_camera_tuning_config(os.path.join(ROOT, 'application', 'config', 'camera_strong_light.json'))
        assert cfg_off['enabled'] is False
    finally:
        os.environ.pop('CAMERA_STRONG_LIGHT_TUNING', None)


def test_state_machine_day_night_glare_lifecycle():
    cfg = load_camera_tuning_config(os.path.join(ROOT, 'application', 'config', 'camera_strong_light.json'))
    fsm = AdaptiveLightingStateMachine(cfg, force_mode='auto')
    assert fsm.mode == 'day'

    # 1. Brief darkness (10s < 20s) must NOT switch to night
    t = 0.0
    for _ in range(11):
        sw, mode, _ = fsm.update(_mk_metrics(lux=0.05), t)
        assert not sw and mode == 'day'
        t += 1.0

    # Brief daylight resets the dark timer
    sw, mode, _ = fsm.update(_mk_metrics(lux=3.0), t)
    assert not sw and mode == 'day'
    t += 1.0

    # 2. Sustained darkness for 20s -> switch day -> night
    t0 = t
    switched_at = None
    for step in range(25):
        sw, mode, reason = fsm.update(_mk_metrics(lux=0.04), t0 + step)
        if sw:
            switched_at = (step, mode, reason)
            break
    assert switched_at == (20, 'night', 'sustained_dark_enter_night'), switched_at

    # 3. Hysteresis dusk band (0.65 between 0.45 and 0.90) -> must stay in night (zero chatter)
    t = t0 + 25.0
    for step in range(30):
        sw, mode, _ = fsm.update(_mk_metrics(lux=0.65), t + step)
        assert not sw and mode == 'night'

    # 4. Sudden car headlight glare in night -> fast switch within 1.0s
    t = t + 35.0
    # 0.5s brief flash -> no switch yet
    sw, mode, _ = fsm.update(_mk_metrics(lux=0.20, glare=True, sat=0.03), t)
    assert not sw and mode == 'night'
    sw, mode, _ = fsm.update(_mk_metrics(lux=0.20, glare=True, sat=0.03), t + 0.5)
    assert not sw and mode == 'night'
    # At 1.0s continuous glare -> switch to temporary day
    sw, mode, reason = fsm.update(_mk_metrics(lux=0.20, glare=True, sat=0.03), t + 1.0)
    assert sw and mode == 'day' and reason == 'sudden_glare_temp_day'
    assert fsm.in_temporary_glare is True

    # 5. Glare disappears -> after 20s continuous dark, return to night
    t_clear = t + 2.0
    for step in range(20):
        sw, mode, _ = fsm.update(_mk_metrics(lux=0.03, glare=False), t_clear + step)
        assert not sw and mode == 'day'
    sw, mode, reason = fsm.update(_mk_metrics(lux=0.03, glare=False), t_clear + 20.0)
    assert sw and mode == 'night' and reason == 'glare_cleared_return_night'
    assert fsm.in_temporary_glare is False

    # 6. Exiting dark tunnel into bright daylight -> switches in 3.0s
    t_exit = t_clear + 25.0
    for step in range(3):
        sw, mode, _ = fsm.update(_mk_metrics(lux=8.0, glare=False), t_exit + step)
        assert not sw and mode == 'night'
    sw, mode, reason = fsm.update(_mk_metrics(lux=8.0, glare=False), t_exit + 3.0)
    assert sw and mode == 'day' and reason == 'sustained_bright_enter_day'


def test_measure_color_lighting_speed_and_headlight():
    # Dark night road with bright headlight patch (3% saturated white in upper region)
    rgb = np.full((480, 640, 3), 18, dtype=np.uint8)
    rgb[100:180, 260:380, :] = 255  # 80x120 = 9600 px (~3.1% of frame)
    t0 = time.perf_counter()
    m = measure_color_lighting(rgb, color_exp=500, color_gain=128)
    dt_ms = (time.perf_counter() - t0) * 1000.0
    assert m.glare_detected is True, m
    assert m.lux_index < 0.1, m
    assert dt_ms < 5.0, f'measure_color_lighting too slow: {dt_ms:.2f}ms'


def test_depth_post_processor_speckle_and_upper_flicker():
    pp = DepthPostProcessor()
    speckle_cfg = {'enabled': True, 'min_component_px': 100, 'depth_jump_m': 0.20}
    flicker_cfg = {'enabled': True, 'top_ratio': 0.45, 'dilate_kernel_px': 7, 'depth_tol_m': 0.35, 'min_consecutive': 2}

    # Frame 1: real high pole (upper half, 1.8m), real lower obstacle (lower half, 1.2m), random sky flicker (upper, 2.5m)
    f1 = np.zeros((480, 640), dtype=np.float32)
    f1[50:150, 200:220] = 1.8   # persistent high pole (2000 px)
    f1[300:360, 300:360] = 1.2  # lower obstacle (3600 px)
    f1[20:40, 400:420] = 2.5    # 1-frame sky glare blob (400 px, > min_component_px)
    f1[30:36, 50:56] = 0.9      # tiny 36px speckle

    out1 = pp.apply_speckle_guard(f1, speckle_cfg)
    assert np.all(out1[30:36, 50:56] == 0.0)
    assert np.count_nonzero(out1[50:150, 200:220] == 1.8) == 2000
    _ = pp.apply_upper_flicker_guard(out1, flicker_cfg)

    # Frame 2: robot turned slightly -> high pole shifted right by 2 px; NEW sky flicker appears at (60:80, 500:520);
    # NEW lower-half obstacle suddenly appears (must be preserved immediately with zero delay!)
    f2 = np.zeros((480, 640), dtype=np.float32)
    f2[50:150, 202:222] = 1.82  # shifted real pole
    f2[60:80, 500:520] = 2.2    # sudden 1-frame sky glare in upper 45%
    f2[350:400, 100:150] = 0.8  # sudden close curb/obstacle in lower 55%

    t0 = time.perf_counter()
    s2 = pp.apply_speckle_guard(f2, speckle_cfg)
    u2 = pp.apply_upper_flicker_guard(s2, flicker_cfg)
    dt_ms = (time.perf_counter() - t0) * 1000.0

    # Shifted real high pole must be KEPT
    assert np.count_nonzero(u2[50:150, 202:222] > 0) == 2000, 'Shifted real high obstacle dropped!'
    # 1-frame sky flicker in upper 45% must be REMOVED
    assert np.all(u2[60:80, 500:520] == 0.0), 'Upper 1-frame sky flicker not removed!'
    # Sudden lower-half obstacle must be KEPT immediately (zero delay)
    assert np.count_nonzero(u2[350:400, 100:150] > 0) == 2500, 'Lower obstacle delayed/dropped!'
    print(f'DepthPostProcessor latency: {dt_ms:.2f} ms')


if __name__ == '__main__':
    test_config_and_env_overrides()
    test_state_machine_day_night_glare_lifecycle()
    test_measure_color_lighting_speed_and_headlight()
    test_depth_post_processor_speckle_and_upper_flicker()
    print('ALL_UNIT_TESTS_PASSED')
