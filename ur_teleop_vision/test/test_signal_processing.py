"""Unit tests for Signal Processing, EMA Filter, Pinch Detector, and Geofencing."""

import numpy as np
import pytest
from ur_teleop_vision.signal_processing import EMAFilter, PinchDetector, WorkspaceMapper


def test_ema_filter():
    filt = EMAFilter(alpha=0.3)
    assert filt.filtered_value is None

    p0 = np.array([1.0, 2.0, 3.0])
    out0 = filt.filter(p0)
    np.testing.assert_allclose(out0, p0)

    p1 = np.array([2.0, 2.0, 3.0])
    # Expected: 0.3 * 2.0 + 0.7 * 1.0 = 0.6 + 0.7 = 1.3
    out1 = filt.filter(p1)
    assert np.isclose(out1[0], 1.3)
    assert np.isclose(out1[1], 2.0)
    assert np.isclose(out1[2], 3.0)

    filt.reset()
    assert filt.filtered_value is None


def test_pinch_detector_hysteresis():
    detector = PinchDetector(close_thresh=0.22, open_thresh=0.38)
    assert not detector.is_gripped

    wrist = np.array([0.5, 0.8, 0.0])
    mid_mcp = np.array([0.5, 0.6, 0.0])
    # ref_len = 0.2

    # Thumb and index far apart (e.g. dist = 0.1 -> pinch_dist = 0.5 > 0.38)
    thumb = np.array([0.45, 0.4, 0.0])
    index_tip = np.array([0.55, 0.4, 0.0])
    dist, gripped = detector.update(wrist, thumb, index_tip, mid_mcp)
    assert dist == pytest.approx(0.5)
    assert not gripped

    # Pinching close together (dist = 0.03 -> pinch_dist = 0.15 < 0.22)
    thumb_close = np.array([0.5, 0.4, 0.0])
    index_close = np.array([0.53, 0.4, 0.0])
    dist_close, gripped_close = detector.update(wrist, thumb_close, index_close, mid_mcp)
    assert dist_close == pytest.approx(0.15)
    assert gripped_close is True

    # In deadband (dist = 0.06 -> pinch_dist = 0.30 in [0.22, 0.38])
    thumb_mid = np.array([0.5, 0.4, 0.0])
    index_mid = np.array([0.56, 0.4, 0.0])
    dist_mid, gripped_mid = detector.update(wrist, thumb_mid, index_mid, mid_mcp)
    assert dist_mid == pytest.approx(0.30)
    # Should maintain True!
    assert gripped_mid is True

    # Open wide (dist = 0.08 -> pinch_dist = 0.40 > 0.38)
    thumb_wide = np.array([0.46, 0.4, 0.0])
    index_wide = np.array([0.54, 0.4, 0.0])
    dist_wide, gripped_wide = detector.update(wrist, thumb_wide, index_wide, mid_mcp)
    assert dist_wide == pytest.approx(0.40)
    assert gripped_wide is False


def test_workspace_mapper_deadband_and_mapping():
    mapper = WorkspaceMapper(deadband=0.03, gain_x=2.0, gain_y=1.5, gain_z=1.5, max_linear_vel=0.3)

    # Within deadband -> zeros
    vx, vy, vz = mapper.compute_twist(np.array([0.02, -0.01, 0.025]))
    assert vx == 0.0 and vy == 0.0 and vz == 0.0

    # Camera delta: move right (+0.1) -> robot base -Y (-0.15)
    # Camera delta: move up (-0.1)    -> robot base +Z (+0.15)
    # Camera delta: move away (+0.1)  -> robot base +X (+0.20)
    vx, vy, vz = mapper.compute_twist(np.array([0.1, -0.1, 0.1]))
    assert np.isclose(vy, -0.15)
    assert np.isclose(vz, 0.15)
    assert np.isclose(vx, 0.20)


def test_workspace_mapper_clamping():
    mapper = WorkspaceMapper(max_linear_vel=0.3)
    # Very large motion
    vx, vy, vz = mapper.compute_twist(np.array([1.0, -1.0, 1.0]))
    assert np.isclose(vy, -0.3)
    assert np.isclose(vz, 0.3)
    assert np.isclose(vx, 0.3)


def test_virtual_geofencing():
    mapper = WorkspaceMapper(z_min_safety=0.04, r_max_safety=0.48)

    # Z geofence: at Z = 0.03 (near table), downward motion (vz < 0) must be stopped
    vx, vy, vz = mapper.apply_geofence(0.1, 0.0, -0.2, current_z=0.03)
    assert vz == 0.0
    assert vx == 0.1

    # Upward motion allowed
    vx, vy, vz = mapper.apply_geofence(0.1, 0.0, 0.2, current_z=0.03)
    assert vz == 0.2

    # Radial reach geofence: at R = 0.50 (outside max reach), outward motion suppressed
    # Point at (x=0.5, y=0.0), trying to move further positive X (vx = 0.2)
    vx, vy, vz = mapper.apply_geofence(0.2, 0.0, 0.0, current_x=0.5, current_y=0.0)
    assert np.isclose(vx, 0.0)
