"""Adaptive day/night & strong-light lighting controller for Orbbec Gemini 336L.

Decouples ambient light sensing (Color RGB + hardware AE exposure/gain metadata)
from depth/IR actuation (ir_brightness, ir_ae_max_exposure_us, noise filters) so
switching between day and night profiles never creates a control feedback loop.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass
import json
import os
from typing import Any

import cv2
import numpy as np

try:
    import pyorbbecsdk as ob
except ImportError:  # Allows pure-Python unit testing without SDK installed
    ob = None


DEFAULT_CONFIG_PATH = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    'config',
    'camera_strong_light.json',
)

_HW_PROPERTY_SPECS = (
    ('depth_auto_exposure', 'OB_PROP_DEPTH_AUTO_EXPOSURE_BOOL', 'bool'),
    ('ir_brightness', 'OB_PROP_IR_BRIGHTNESS_INT', 'int'),
    ('ir_ae_max_exposure_us', 'OB_PROP_IR_AE_MAX_EXPOSURE_INT', 'int'),
    ('laser_control', 'OB_PROP_LASER_CONTROL_INT', 'int'),
    ('laser_energy_level', 'OB_PROP_LASER_ENERGY_LEVEL_INT', 'int'),
    ('noise_removal_filter_enable', 'OB_PROP_DEPTH_NOISE_REMOVAL_FILTER_BOOL', 'bool'),
    ('noise_removal_max_diff', 'OB_PROP_DEPTH_NOISE_REMOVAL_FILTER_MAX_DIFF_INT', 'int'),
    ('noise_removal_max_speckle_size', 'OB_PROP_DEPTH_NOISE_REMOVAL_FILTER_MAX_SPECKLE_SIZE_INT', 'int'),
    ('hw_noise_remove_enable', 'OB_PROP_HW_NOISE_REMOVE_FILTER_ENABLE_BOOL', 'bool'),
    ('hw_noise_remove_threshold', 'OB_PROP_HW_NOISE_REMOVE_FILTER_THRESHOLD_FLOAT', 'float'),
)


@dataclass
class LightingMetrics:
    """Instantaneous scene illumination and glare metrics derived from Color stream."""

    lux_index: float
    smoothed_lux_index: float
    mean_luma: float
    p98_luma: float
    sat_ratio: float
    upper_sat_ratio: float
    color_exp: int | None
    color_gain: int | None
    used_ae_metadata: bool
    glare_detected: bool


def load_camera_tuning_config(config_path: str | None = None) -> dict[str, Any]:
    """Load camera lighting configuration, honoring environment overrides."""
    env_toggle = os.environ.get('CAMERA_STRONG_LIGHT_TUNING')
    if env_toggle is not None and env_toggle.strip().lower() in ('0', 'false', 'off', 'no'):
        return {'enabled': False, 'reason': 'disabled via CAMERA_STRONG_LIGHT_TUNING=0'}

    path = config_path or os.environ.get('CAMERA_STRONG_LIGHT_CONFIG', DEFAULT_CONFIG_PATH)
    if not os.path.exists(path):
        return {'enabled': False, 'reason': f'config not found: {path}', 'config_path': path}
    try:
        with open(path, 'r', encoding='utf-8') as fh:
            cfg = json.load(fh)
        if not isinstance(cfg, dict):
            return {'enabled': False, 'reason': 'invalid config root', 'config_path': path}
        cfg['_config_path'] = path
        return cfg
    except Exception as exc:
        print(f'[camera_bridge] warn: failed to load {path}: {exc}', flush=True)
        return {'enabled': False, 'reason': f'load error: {exc}', 'config_path': path}


def measure_color_lighting(
    rgb: np.ndarray,
    color_exp: int | None,
    color_gain: int | None,
    sat_threshold: int = 246,
    glare_sat_ratio_enter: float = 0.015,
    glare_upper_sat_ratio_enter: float = 0.020,
    glare_lux_enter: float = 1.20,
    prev_smoothed_lux: float | None = None,
    ema_alpha: float = 0.25,
) -> LightingMetrics:
    """Estimate physical scene illuminance and sudden glare from a subsampled RGB frame.

    Subsamples 4x (160x120 from 640x480) so computation stays under ~0.15 ms on Jetson.
    """
    sub = rgb[::4, ::4]
    # Fast integer-weighted Rec.601 luma approximation
    luma = (
        0.299 * sub[:, :, 0].astype(np.float32)
        + 0.587 * sub[:, :, 1].astype(np.float32)
        + 0.114 * sub[:, :, 2].astype(np.float32)
    )
    mean_luma = float(np.mean(luma))
    p98_luma = float(np.percentile(luma, 98))

    sat_mask = (sub[:, :, 0] >= sat_threshold) & (sub[:, :, 1] >= sat_threshold) & (sub[:, :, 2] >= sat_threshold)
    sat_ratio = float(np.mean(sat_mask))
    upper_h = max(1, int(sub.shape[0] * 0.65))
    upper_sat_ratio = float(np.mean(sat_mask[:upper_h, :]))

    used_ae = color_exp is not None and color_exp > 0 and color_gain is not None and color_gain > 0
    if used_ae:
        eff_exp = float(max(color_exp, 1)) * (float(max(color_gain, 16)) / 16.0)
        lux_index = mean_luma / eff_exp
    else:
        # Fallback if AE metadata is absent: scale luma into comparable range
        lux_index = mean_luma / 100.0

    if prev_smoothed_lux is None:
        smoothed_lux = lux_index
    else:
        smoothed_lux = ema_alpha * lux_index + (1.0 - ema_alpha) * prev_smoothed_lux

    glare_detected = (
        (sat_ratio >= glare_sat_ratio_enter)
        or (upper_sat_ratio >= glare_upper_sat_ratio_enter)
        or (used_ae and lux_index >= glare_lux_enter and p98_luma >= 235.0)
    )

    return LightingMetrics(
        lux_index=round(lux_index, 4),
        smoothed_lux_index=round(smoothed_lux, 4),
        mean_luma=round(mean_luma, 2),
        p98_luma=round(p98_luma, 2),
        sat_ratio=round(sat_ratio, 5),
        upper_sat_ratio=round(upper_sat_ratio, 5),
        color_exp=color_exp,
        color_gain=color_gain,
        used_ae_metadata=used_ae,
        glare_detected=bool(glare_detected),
    )


class AdaptiveLightingStateMachine:
    """Hysteresis state machine managing day, night, and fast night-glare transitions.

    Transitions:
      - Startup default: ``day`` (safe under bright outdoor light).
      - ``day -> night``: continuous dark ambient (``smoothed_lux < night_enter_lux``
        and no glare) for ``night_enter_hold_s`` (default 20 s) — or
        ``glare_recover_hold_s`` when returning from a temporary night glare trigger.
      - ``night -> day`` (sudden glare / car headlights): ``glare_detected`` holds
        continuously for ``glare_trigger_s`` (default 1.0 s).
      - ``night -> day`` (exiting tunnel into daytime): ``smoothed_lux > day_enter_lux``
        holds continuously for ``day_enter_hold_s`` (default 3.0 s).
    """

    def __init__(self, cfg: dict[str, Any], force_mode: str | None = None):
        adaptive = cfg.get('adaptive_lighting', {})
        self.enabled = bool(adaptive.get('enabled', True))
        default_mode = str(cfg.get('default_mode', 'day')).strip().lower()
        if default_mode not in ('day', 'night'):
            default_mode = 'day'

        env_mode = force_mode if force_mode is not None else os.environ.get('CAMERA_LIGHTING_MODE', 'auto')
        env_mode = env_mode.strip().lower()
        self.force_mode = env_mode if env_mode in ('day', 'night') else None

        self.mode: str = self.force_mode or default_mode
        self.last_reason: str = f'forced_{self.force_mode}' if self.force_mode else f'startup_{self.mode}'
        self.in_temporary_glare: bool = False
        self.switch_count: int = 0
        self.last_switch_mono: float | None = None

        self.eval_interval_s = float(adaptive.get('eval_interval_s', 0.2))
        self.ema_alpha = float(adaptive.get('ema_alpha', 0.25))
        self.night_enter_lux = float(adaptive.get('night_enter_lux', 0.45))
        self.day_enter_lux = float(adaptive.get('day_enter_lux', 0.90))
        self.night_enter_hold_s = float(adaptive.get('night_enter_hold_s', 20.0))
        self.day_enter_hold_s = float(adaptive.get('day_enter_hold_s', 3.0))
        self.glare_sat_threshold = int(adaptive.get('glare_sat_threshold', 246))
        self.glare_sat_ratio_enter = float(adaptive.get('glare_sat_ratio_enter', 0.015))
        self.glare_upper_sat_ratio_enter = float(adaptive.get('glare_upper_sat_ratio_enter', 0.020))
        self.glare_lux_enter = float(adaptive.get('glare_lux_enter', 1.20))
        self.glare_trigger_s = float(adaptive.get('glare_trigger_s', 1.0))
        self.glare_recover_hold_s = float(adaptive.get('glare_recover_hold_s', 20.0))
        self.fallback_night_luma = float(adaptive.get('fallback_night_luma', 45.0))
        self.fallback_day_luma = float(adaptive.get('fallback_day_luma', 85.0))

        self._last_eval_mono: float = -1e9
        self._smoothed_lux: float | None = None
        self._dark_since_mono: float | None = None
        self._bright_since_mono: float | None = None
        self._glare_since_mono: float | None = None
        self.last_metrics: LightingMetrics | None = None

    def should_evaluate(self, now_mono: float) -> bool:
        return (now_mono - self._last_eval_mono) >= self.eval_interval_s

    def evaluate_rgb(
        self,
        rgb: np.ndarray,
        color_exp: int | None,
        color_gain: int | None,
        now_mono: float,
    ) -> tuple[bool, str, str]:
        """Measure RGB illumination and advance state machine.

        Returns ``(switched, active_mode, reason)``.
        """
        self._last_eval_mono = now_mono
        metrics = measure_color_lighting(
            rgb=rgb,
            color_exp=color_exp,
            color_gain=color_gain,
            sat_threshold=self.glare_sat_threshold,
            glare_sat_ratio_enter=self.glare_sat_ratio_enter,
            glare_upper_sat_ratio_enter=self.glare_upper_sat_ratio_enter,
            glare_lux_enter=self.glare_lux_enter,
            prev_smoothed_lux=self._smoothed_lux,
            ema_alpha=self.ema_alpha,
        )
        self._smoothed_lux = metrics.smoothed_lux_index
        self.last_metrics = metrics
        return self.update(metrics, now_mono)

    def _is_dark(self, m: LightingMetrics) -> bool:
        if m.glare_detected:
            return False
        if m.used_ae_metadata:
            return m.smoothed_lux_index < self.night_enter_lux
        return m.mean_luma < self.fallback_night_luma

    def _is_bright_ambient(self, m: LightingMetrics) -> bool:
        if m.used_ae_metadata:
            return m.smoothed_lux_index > self.day_enter_lux
        return m.mean_luma > self.fallback_day_luma

    def update(self, metrics: LightingMetrics, now_mono: float) -> tuple[bool, str, str]:
        """Advance state machine given precomputed LightingMetrics (unit-testable)."""
        self.last_metrics = metrics
        if self.force_mode is not None or not self.enabled:
            return False, self.mode, self.last_reason

        is_dark = self._is_dark(metrics)
        is_bright = self._is_bright_ambient(metrics)

        if self.mode == 'day':
            self._bright_since_mono = None
            self._glare_since_mono = None
            if is_dark:
                if self._dark_since_mono is None:
                    self._dark_since_mono = now_mono
                required_hold = (
                    self.glare_recover_hold_s if self.in_temporary_glare else self.night_enter_hold_s
                )
                if (now_mono - self._dark_since_mono) >= required_hold:
                    reason = 'glare_cleared_return_night' if self.in_temporary_glare else 'sustained_dark_enter_night'
                    self.mode = 'night'
                    self.in_temporary_glare = False
                    self.last_reason = reason
                    self.switch_count += 1
                    self.last_switch_mono = now_mono
                    self._dark_since_mono = None
                    return True, self.mode, reason
            else:
                self._dark_since_mono = None
                # If sustained true bright daylight is observed, clear temporary glare flag
                if self.in_temporary_glare and is_bright and not metrics.glare_detected:
                    self.in_temporary_glare = False
                    self.last_reason = 'ambient_daylight_confirmed'
            return False, self.mode, self.last_reason

        # self.mode == 'night'
        self._dark_since_mono = None

        # Fast path (1-2s): sudden headlights / intense glare while in night mode
        if metrics.glare_detected:
            if self._glare_since_mono is None:
                self._glare_since_mono = now_mono
            if (now_mono - self._glare_since_mono) >= self.glare_trigger_s:
                self.mode = 'day'
                self.in_temporary_glare = True
                self.last_reason = 'sudden_glare_temp_day'
                self.switch_count += 1
                self.last_switch_mono = now_mono
                self._glare_since_mono = None
                self._bright_since_mono = None
                return True, self.mode, self.last_reason
        else:
            self._glare_since_mono = None

        # Normal path (e.g. exiting dark indoor area into daytime)
        if is_bright:
            if self._bright_since_mono is None:
                self._bright_since_mono = now_mono
            if (now_mono - self._bright_since_mono) >= self.day_enter_hold_s:
                self.mode = 'day'
                self.in_temporary_glare = False
                self.last_reason = 'sustained_bright_enter_day'
                self.switch_count += 1
                self.last_switch_mono = now_mono
                self._bright_since_mono = None
                self._glare_since_mono = None
                return True, self.mode, self.last_reason
        else:
            self._bright_since_mono = None

        return False, self.mode, self.last_reason

    def status_dict(self) -> dict[str, Any]:
        return {
            'adaptive_enabled': self.enabled,
            'force_mode': self.force_mode,
            'active_mode': self.mode,
            'in_temporary_glare': self.in_temporary_glare,
            'last_reason': self.last_reason,
            'switch_count': self.switch_count,
            'metrics': asdict(self.last_metrics) if self.last_metrics is not None else None,
        }


class DepthPostProcessor:
    """Fast CPU post-processing: discontinuity-aware speckle pruning & upper-region anti-flicker."""

    def __init__(self):
        self._prev_upper_depth: np.ndarray | None = None
        self._upper_hit_streak: np.ndarray | None = None
        self._kernel_cache: dict[int, np.ndarray] = {}

    def reset(self):
        self._prev_upper_depth = None
        self._upper_hit_streak = None

    def _get_kernel(self, size: int) -> np.ndarray:
        k = max(3, int(size) | 1)
        if k not in self._kernel_cache:
            self._kernel_cache[k] = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
        return self._kernel_cache[k]

    def apply_speckle_guard(self, depth_m: np.ndarray, guard_cfg: dict[str, Any]) -> np.ndarray:
        """Remove small disconnected floating blobs without eroding boundaries of valid obstacles."""
        if not guard_cfg or not guard_cfg.get('enabled', False):
            return depth_m
        min_px = int(guard_cfg.get('min_component_px', 100))
        jump_m = float(guard_cfg.get('depth_jump_m', 0.20))
        if min_px <= 0:
            return depth_m

        valid_u8 = (np.isfinite(depth_m) & (depth_m > 0.0)).astype(np.uint8)
        if not np.any(valid_u8):
            return depth_m

        # Split only across discontinuities between two valid depth neighbors (zero-copy slices)
        dx = np.abs(depth_m[:, 1:] - depth_m[:, :-1])
        jump_x = (valid_u8[:, 1:] > 0) & (valid_u8[:, :-1] > 0) & (dx > jump_m)
        valid_u8[:, 1:][jump_x] = 0

        dy = np.abs(depth_m[1:, :] - depth_m[:-1, :])
        jump_y = (valid_u8[1:, :] > 0) & (valid_u8[:-1, :] > 0) & (dy > jump_m)
        valid_u8[1:, :][jump_y] = 0

        num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(valid_u8, connectivity=4)
        if num_labels <= 1:
            return depth_m
        areas = stats[:, cv2.CC_STAT_AREA]
        keep = areas >= min_px
        keep[0] = False
        if np.all(keep[1:]):
            return depth_m
        out = depth_m.copy()
        out[~keep[labels]] = 0.0
        return out

    def apply_upper_flicker_guard(self, depth_m: np.ndarray, guard_cfg: dict[str, Any]) -> np.ndarray:
        """Reject transient sky/glare flickering points in the upper image region.

        Uses neighborhood dilation/erosion on the previous frame so real high obstacles
        remain intact while the robot walks or turns (ego-motion tolerant), while
        1-frame random sky speckles are rejected. Lower region is untouched (zero delay).
        """
        if not guard_cfg or not guard_cfg.get('enabled', False):
            self.reset()
            return depth_m

        top_ratio = float(guard_cfg.get('top_ratio', 0.45))
        dilate_px = int(guard_cfg.get('dilate_kernel_px', 7))
        depth_tol = float(guard_cfg.get('depth_tol_m', 0.35))
        min_consec = max(2, int(guard_cfg.get('min_consecutive', 2)))

        h = depth_m.shape[0]
        cut_y = max(1, min(h, int(round(h * top_ratio))))
        cur_upper = depth_m[:cut_y, :]
        cur_valid = np.isfinite(cur_upper) & (cur_upper > 0.0)
        # Quantize upper depth to uint16 millimetres for SIMD-accelerated OpenCV morphology
        cur_mm = np.where(cur_valid, np.clip(cur_upper * 1000.0, 1.0, 65000.0), 0.0).astype(np.uint16)

        if self._prev_upper_depth is None or self._prev_upper_depth.shape != cur_mm.shape:
            self._prev_upper_depth = cur_mm
            self._upper_hit_streak = cur_valid.astype(np.uint8)
            return depth_m

        prev_mm = self._prev_upper_depth
        kernel = self._get_kernel(dilate_px)
        tol_mm = int(round(depth_tol * 1000.0))

        # Compute min and max valid depth (mm) within neighborhood of previous frame
        nbr_max = cv2.dilate(prev_mm, kernel)
        prev_for_min = np.where(prev_mm > 0, prev_mm, 65535).astype(np.uint16)
        nbr_min = cv2.erode(prev_for_min, kernel)

        cur_i32 = cur_mm.astype(np.int32)
        consistent = (
            cur_valid
            & (nbr_max > 0)
            & (cur_i32 >= nbr_min.astype(np.int32) - tol_mm)
            & (cur_i32 <= nbr_max.astype(np.int32) + tol_mm)
        )
        # Propagate neighborhood streak count so moving objects maintain their streak
        prev_streak = cv2.dilate(self._upper_hit_streak, kernel)
        new_streak = np.where(consistent, np.minimum(prev_streak + 1, 255), cur_valid.astype(np.uint8)).astype(
            np.uint8
        )

        self._prev_upper_depth = cur_mm
        self._upper_hit_streak = new_streak

        drop_mask = cur_valid & (new_streak < min_consec)
        if not np.any(drop_mask):
            return depth_m
        out = depth_m.copy()
        out[:cut_y, :][drop_mask] = 0.0
        return out


class GeminiCameraTuner:
    """Applies Gemini 336L presets, day/night hardware properties, and SDK/CPU depth filters."""

    def __init__(self, cfg: dict[str, Any]):
        self.cfg = cfg
        self.enabled = bool(cfg.get('enabled', False))
        self.state_machine = AdaptiveLightingStateMachine(cfg)
        self.post_processor = DepthPostProcessor()
        self.preset_applied: str | None = None
        self.firmware_version: str | None = None
        self._recommended_filters: dict[str, Any] = {}
        self._active_sdk_filters: list[Any] = []
        self._active_sdk_filter_names: list[str] = []
        self._last_hw_applied: list[str] = []

    def _get_profile(self, mode: str) -> dict[str, Any]:
        profiles = self.cfg.get('profiles', {})
        if mode in profiles and isinstance(profiles[mode], dict):
            return profiles[mode]
        # Backwards-compatible fallback for flat legacy config
        return self.cfg

    def apply_preset_before_start(self, device) -> str | None:
        """Load Depth Preset BEFORE pipeline.start(config) (required by Gemini 336L FW 1.8.x)."""
        try:
            self.firmware_version = device.get_device_info().get_firmware_version()
        except Exception:
            self.firmware_version = None

        if not self.enabled:
            return None

        available: list[str] = []
        try:
            plist = device.get_available_preset_list()
            available = [plist.get_name_by_index(i) for i in range(plist.get_count())]
        except Exception as exc:
            print(f'[camera_bridge] warn: get_available_preset_list failed: {exc}', flush=True)

        candidates = []
        if self.cfg.get('preset'):
            candidates.append(self.cfg['preset'])
        candidates.extend(self.cfg.get('fallback_presets', []))

        for pname in candidates:
            if not available or pname in available:
                try:
                    device.load_preset(pname)
                    self.preset_applied = pname
                    print(
                        f'[camera_bridge] loaded depth preset {pname!r} before pipeline.start '
                        f'(fw={self.firmware_version})',
                        flush=True,
                    )
                    return pname
                except Exception as exc:
                    print(f'[camera_bridge] warn: load_preset({pname!r}) failed: {exc}', flush=True)
        return None

    def init_recommended_filters(self, device) -> None:
        """Cache SDK recommended depth filters safely from the connected depth sensor."""
        self._recommended_filters.clear()
        if not self.enabled or ob is None:
            return
        try:
            sensors = device.get_sensor_list()
            depth_sensor = None
            for i in range(sensors.get_count()):
                s = sensors.get_sensor_by_index(i)
                if s.get_type() == ob.OBSensorType.DEPTH_SENSOR:
                    depth_sensor = s
                    break
            if depth_sensor is None:
                return
            flist = depth_sensor.get_recommended_filters()
            if hasattr(flist, 'get_count'):
                items = [flist.get_filter(j) for j in range(flist.get_count())]
            else:
                items = list(flist)
            for flt in items:
                self._recommended_filters[flt.get_name()] = flt
        except Exception as exc:
            print(f'[camera_bridge] warn: get_recommended_filters failed: {exc}', flush=True)

    @staticmethod
    def _set_property(device, prop_name: str, kind: str, val: Any) -> bool:
        if ob is None:
            return False
        pid = getattr(ob.OBPropertyID, prop_name, None)
        if pid is None:
            return False
        try:
            if not device.is_property_supported(pid, ob.OBPermissionType.PERMISSION_WRITE):
                return False
            if kind == 'bool':
                device.set_bool_property(pid, bool(val))
            elif kind == 'int':
                rng = device.get_int_property_range(pid)
                device.set_int_property(pid, max(rng.min, min(rng.max, int(val))))
            elif kind == 'float':
                rng = device.get_float_property_range(pid)
                device.set_float_property(pid, max(rng.min, min(rng.max, float(val))))
            return True
        except Exception as exc:
            print(f'[camera_bridge] warn: set_{kind}({prop_name}={val}) failed: {exc}', flush=True)
            return False

    def apply_mode(self, device, mode: str, reason: str = '') -> None:
        """Apply hardware properties and SDK filters for the requested mode ('day' or 'night')."""
        if not self.enabled:
            self._active_sdk_filters = []
            self._active_sdk_filter_names = []
            self._last_hw_applied = []
            return

        profile = self._get_profile(mode)

        # 1. Hardware properties (safe to switch live while streaming)
        hw = profile.get('hardware_properties', {})
        applied_hw: list[str] = []
        for cfg_key, prop_name, kind in _HW_PROPERTY_SPECS:
            if cfg_key in hw and hw[cfg_key] is not None:
                if self._set_property(device, prop_name, kind, hw[cfg_key]):
                    applied_hw.append(f'{cfg_key}={hw[cfg_key]}')
        self._last_hw_applied = applied_hw

        # 2. SDK post-processing filters
        sdk_specs = profile.get('sdk_filters', {})
        active_filters: list[Any] = []
        active_names: list[str] = []
        for fname, spec in sdk_specs.items():
            flt = self._recommended_filters.get(fname)
            if flt is None or not isinstance(spec, dict):
                continue
            want_on = bool(spec.get('enabled', False))
            try:
                flt.enable(want_on)
                for pk, pv in spec.get('params', {}).items():
                    try:
                        flt.set_config_value(pk, float(pv))
                    except Exception as exc:
                        print(f'[camera_bridge] warn: filter {fname}.{pk}={pv} failed: {exc}', flush=True)
                if want_on:
                    active_filters.append(flt)
                    active_names.append(fname)
            except Exception as exc:
                print(f'[camera_bridge] warn: configure filter {fname} failed: {exc}', flush=True)

        self._active_sdk_filters = active_filters
        self._active_sdk_filter_names = active_names
        # Reset temporal streak when switching mode
        self.post_processor.reset()

        print(
            f'[camera_bridge] applied lighting mode={mode!r} (reason={reason!r}): '
            f'hw={applied_hw}, sdk_filters={active_names}',
            flush=True,
        )

    def maybe_update_lighting(
        self,
        device,
        rgb: np.ndarray,
        color_frame,
        now_mono: float,
    ) -> bool:
        """Periodically evaluate Color AE + RGB glare and switch day/night mode when needed."""
        if not self.enabled or not self.state_machine.should_evaluate(now_mono):
            return False

        c_exp = None
        c_gain = None
        if ob is not None and color_frame is not None:
            try:
                if color_frame.has_metadata(ob.OBFrameMetadataType.EXPOSURE):
                    c_exp = int(color_frame.get_metadata_value(ob.OBFrameMetadataType.EXPOSURE))
                if color_frame.has_metadata(ob.OBFrameMetadataType.GAIN):
                    c_gain = int(color_frame.get_metadata_value(ob.OBFrameMetadataType.GAIN))
            except Exception:
                pass

        switched, new_mode, reason = self.state_machine.evaluate_rgb(rgb, c_exp, c_gain, now_mono)
        if switched:
            self.apply_mode(device, new_mode, reason=reason)
        return switched

    def filter_depth_frame(self, depth_frame, h: int, w: int) -> np.ndarray:
        """Run active SDK depth filters + CPU speckle/upper-flicker guards, returning float32 meters."""
        cur_df = depth_frame
        if self.enabled:
            for flt in self._active_sdk_filters:
                try:
                    res = flt.process(cur_df)
                    if res is not None:
                        cur_df = res.as_depth_frame()
                except Exception:
                    pass

        depth_m = (
            np.frombuffer(cur_df.get_data(), np.uint16).reshape(h, w).astype(np.float32)
            * cur_df.get_depth_scale()
            * 0.001
        )
        if not self.enabled:
            return depth_m

        profile = self._get_profile(self.state_machine.mode)
        speckle_cfg = profile.get('post_speckle_guard', {})
        if speckle_cfg.get('enabled', False):
            depth_m = self.post_processor.apply_speckle_guard(depth_m, speckle_cfg)
        flicker_cfg = profile.get('upper_flicker_guard', {})
        if flicker_cfg.get('enabled', False):
            depth_m = self.post_processor.apply_upper_flicker_guard(depth_m, flicker_cfg)
        return depth_m

    def summary(self) -> dict[str, Any]:
        if not self.enabled:
            return {
                'enabled': False,
                'reason': self.cfg.get('reason', 'disabled in config'),
                'config_path': self.cfg.get('_config_path', DEFAULT_CONFIG_PATH),
            }
        profile = self._get_profile(self.state_machine.mode)
        return {
            'enabled': True,
            'config_path': self.cfg.get('_config_path', DEFAULT_CONFIG_PATH),
            'firmware': self.firmware_version,
            'preset_applied': self.preset_applied,
            'properties_applied': list(self._last_hw_applied),
            'sdk_filters_applied': list(self._active_sdk_filter_names),
            'post_speckle_guard': bool(profile.get('post_speckle_guard', {}).get('enabled', False)),
            'upper_flicker_guard': bool(profile.get('upper_flicker_guard', {}).get('enabled', False)),
            'lighting': self.state_machine.status_dict(),
        }
