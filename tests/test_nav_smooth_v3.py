"""Regression tests for nav_smooth_v3 (profile switches, 2.5D despeckling/CAD bounds, BT XML)."""
from __future__ import annotations

from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import yaml

from outdoor_navigation import field_profile
from outdoor_navigation.traversability_25d_core import Traversability25DGrid


def _flat_road(rng: np.random.Generator) -> np.ndarray:
    xs = np.arange(-3.0, 3.0, 0.025, dtype=np.float64)
    ys = np.arange(-2.5, 2.5, 0.025, dtype=np.float64)
    gx, gy = np.meshgrid(xs, ys, indexing='ij')
    return np.column_stack((gx.ravel(), gy.ravel(), rng.normal(0.0, 0.003, gx.size)))


def test_despeckle_toggle_and_thin_pole_preservation():
    """Single-point isolated speckle is filtered by default, toggleable, while 2-hit thin poles survive."""
    rng = np.random.default_rng(7)
    road = _flat_road(rng)
    extras = np.array([
        [2.02, 0.02, 0.40],   # isolated 1-point flying pixel
        [2.52, 0.52, 0.40],   # thin pole hit 1
        [2.52, 0.52, 0.48],   # thin pole hit 2
    ], dtype=np.float64)
    frame = np.vstack((road, extras))
    t0 = 100_000_000_000

    g_on = Traversability25DGrid(despeckle_obstacles=True)
    g_on.update('lidar', frame, (0.0, 0.0), 0.0, 0.44, t0)
    pers_on = g_on.persistent_obstacle_points(t0)
    assert len(pers_on[(np.abs(pers_on[:, 0] - 2.02) < 0.06) & (np.abs(pers_on[:, 1] - 0.02) < 0.06)]) == 0
    assert len(pers_on[(np.abs(pers_on[:, 0] - 2.52) < 0.06) & (np.abs(pers_on[:, 1] - 0.52) < 0.06)]) == 1

    # Thin pole hit by 1 point across 2 consecutive frames also survives!
    g_2f = Traversability25DGrid(despeckle_obstacles=True)
    single_pole = np.vstack((road, np.array([[2.02, 0.02, 0.40]])))
    g_2f.update('lidar', single_pole, (0.0, 0.0), 0.0, 0.44, t0)
    g_2f.update('lidar', single_pole, (0.0, 0.0), 0.0, 0.44, t0 + 100_000_000)
    pers_2f = g_2f.persistent_obstacle_points(t0 + 100_000_000)
    assert len(pers_2f[(np.abs(pers_2f[:, 0] - 2.02) < 0.06) & (np.abs(pers_2f[:, 1] - 0.02) < 0.06)]) == 1

    # Toggle off preserves single-frame single-point cell
    g_off = Traversability25DGrid(despeckle_obstacles=False)
    g_off.update('lidar', frame, (0.0, 0.0), 0.0, 0.44, t0)
    pers_off = g_off.persistent_obstacle_points(t0)
    assert len(pers_off[(np.abs(pers_off[:, 0] - 2.02) < 0.06) & (np.abs(pers_off[:, 1] - 0.02) < 0.06)]) == 1


def test_rear_cad_self_hit_and_overhanging_foliage_filtered():
    """Rear CAD self-hits (-0.46m) and overhanging leaves (>0.75m) do not emit persistent obstacles."""
    rng = np.random.default_rng(8)
    road = _flat_road(rng)
    extras = np.array([
        [-0.45, 0.10, 0.30],
        [-0.45, 0.10, 0.36],
        [1.52, -0.52, 0.85],
        [1.52, -0.52, 0.92],
    ], dtype=np.float64)
    g = Traversability25DGrid()
    t0 = 110_000_000_000
    g.update('lidar', np.vstack((road, extras)), (0.0, 0.0), 0.0, 0.44, t0)
    assert len(g.persistent_obstacle_points(t0)) == 0
    assert len(g.dynamic_obstacle_points(t0)) == 0


def test_field_profile_v3_and_v2_toggle(tmp_path, monkeypatch):
    """write_field_profile toggles cleanly between v3 smooth profile and exact v2 baseline."""
    lp_v3, sum_v3, _ = field_profile.write_field_profile(tmp_path / 'v3')
    cfg_v3 = yaml.safe_load(Path(lp_v3['robot_params_file']).read_text())
    assert sum_v3['nav_smooth_v3'] is True
    assert cfg_v3['planner_server']['ros__parameters']['GridBased']['use_astar'] is True
    assert 'LateralDampingCritic' in cfg_v3['controller_server']['ros__parameters']['FollowPath']['critics']
    assert 'PathAngleCritic' in cfg_v3['controller_server']['ros__parameters']['FollowPath']['critics']
    assert cfg_v3['global_costmap']['global_costmap']['ros__parameters']['always_send_full_costmap'] is False

    orig_read = Path.read_text
    def _v2_read(self, *args, **kwargs):
        txt = orig_read(self, *args, **kwargs)
        if str(self).endswith('lite3_field.yaml'):
            txt = txt.replace('nav_smooth_v3: true', 'nav_smooth_v3: false')
        return txt

    monkeypatch.setattr(Path, 'read_text', _v2_read)
    lp_v2, sum_v2, _ = field_profile.write_field_profile(tmp_path / 'v2')
    cfg_v2 = yaml.safe_load(Path(lp_v2['robot_params_file']).read_text())
    assert sum_v2['nav_smooth_v3'] is False
    assert cfg_v2['planner_server']['ros__parameters']['GridBased']['use_astar'] is False
    assert 'LateralDampingCritic' not in cfg_v2['controller_server']['ros__parameters']['FollowPath']['critics']
    assert cfg_v2['global_costmap']['global_costmap']['ros__parameters']['always_send_full_costmap'] is True


def test_bt_xml_files_well_formed():
    """Both v3 navigate_on_grid.xml and v2 fallback XML exist and are valid BTCPP v4 XML."""
    bt_dir = Path('/home/zhaolab/outdoor_navigation/navigation_agent/src/dog_nav_bringup/behavior_trees')
    v3_root = ET.parse(bt_dir / 'navigate_on_grid.xml').getroot()
    v2_root = ET.parse(bt_dir / 'navigate_on_grid_v2.xml').getroot()
    assert v3_root.attrib.get('BTCPP_format') == '4'
    assert v2_root.attrib.get('BTCPP_format') == '4'
    assert v3_root.find('.//CanReusePath') is not None
    assert v3_root.find('.//RecoveryNode').attrib['number_of_retries'] == '8'
