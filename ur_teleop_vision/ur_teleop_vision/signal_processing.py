"""
Signal Processing & Workspace Mapping Library for UR3 Teleoperation.

Implements:
- Exponential Moving Average (EMA) filtering for physiological micro-tremor suppression.
- Scale-normalized pinch gesture recognition with Schmitt Trigger (hysteresis thresholding).
- Workspace mapping, linear scaling and safety clamping.
- Virtual workspace geofencing and velocity saturation.
"""

from typing import Optional, Tuple
import numpy as np


class EMAFilter:
    """First-order Exponential Moving Average (EMA) filter."""

    def __init__(self, alpha: float = 0.3):
        """
        Initialize the EMA filter.

        :param alpha: Smoothing factor in (0, 1]. Optimal value: 0.25 - 0.35.
        """
        if not (0.0 < alpha <= 1.0):
            raise ValueError(f"Alpha must be in (0, 1], got {alpha}")
        self.alpha = float(alpha)
        self.filtered_value: Optional[np.ndarray] = None

    def reset(self) -> None:
        """Reset the internal filter state."""
        self.filtered_value = None

    def filter(self, raw_value: np.ndarray) -> np.ndarray:
        """
        Filter an incoming raw vector.

        p_filtered(k) = alpha * p_raw(k) + (1 - alpha) * p_filtered(k - 1)
        """
        raw = np.asarray(raw_value, dtype=np.float64)
        if self.filtered_value is None:
            self.filtered_value = raw.copy()
        else:
            self.filtered_value = self.alpha * raw + (1.0 - self.alpha) * self.filtered_value
        return self.filtered_value.copy()


class PinchDetector:
    """
    Scale-normalized pinch gesture detector with Schmitt Trigger (Hysteresis).

    - Scale normalization uses length between Wrist (0) and Middle MCP (9): L_ref
    - Pinch distance: d_pinch = Euclidean_dist(Thumb_tip, Index_tip) / L_ref
    - Close threshold: theta_close = 0.22
    - Open threshold: theta_open = 0.38
    - Deadband: theta_close <= d_pinch <= theta_open (maintains current state)
    """

    def __init__(self, close_thresh: float = 0.22, open_thresh: float = 0.38):
        self.close_thresh = float(close_thresh)
        self.open_thresh = float(open_thresh)
        self.is_gripped = False

    def update(self, wrist: np.ndarray, thumb_tip: np.ndarray,
               index_tip: np.ndarray, mid_mcp: np.ndarray) -> Tuple[float, bool]:
        """
        Compute pinch distance and updated grip state.

        :return: (pinch_distance, is_gripped)
        """
        ref_len = float(np.linalg.norm(mid_mcp - wrist))
        if ref_len < 1e-4:
            return 1.0, self.is_gripped

        pinch_dist = float(np.linalg.norm(thumb_tip - index_tip) / ref_len)

        if pinch_dist < self.close_thresh:
            self.is_gripped = True
        elif pinch_dist > self.open_thresh:
            self.is_gripped = False
        # else in deadband: keep self.is_gripped

        return pinch_dist, self.is_gripped


class WorkspaceMapper:
    """
    Workspace mapping, velocity generation, and safety geofencing.

    Maps camera coordinate changes to UR3 robot base_link frame:
    - Camera horizontal (X_cam) -> Robot -Y
    - Camera vertical (Y_cam)   -> Robot -Z
    - Camera depth (Z_cam)      -> Robot +X
    """

    def __init__(
        self,
        deadband: float = 0.03,
        gain_x: float = 2.0,
        gain_y: float = 1.5,
        gain_z: float = 1.5,
        max_linear_vel: float = 0.3,
        max_angular_vel: float = 0.5,
        z_min_safety: float = 0.04,
        r_max_safety: float = 0.48,
    ):
        self.deadband = deadband
        self.gain_x = gain_x
        self.gain_y = gain_y
        self.gain_z = gain_z
        self.max_linear_vel = max_linear_vel
        self.max_angular_vel = max_angular_vel
        self.z_min_safety = z_min_safety
        self.r_max_safety = r_max_safety

    def compute_twist(self, delta: np.ndarray) -> Tuple[float, float, float]:
        """
        Convert delta (filtered_pos - reference_pos) into (vx, vy, vz) in base_link.

        delta[0]: camera x (right positive)
        delta[1]: camera y (down positive in OpenCV normalized image)
        delta[2]: camera z (away from camera positive)
        """
        vx = 0.0
        vy = 0.0
        vz = 0.0

        # Y axis in base_link (horizontal motion)
        if abs(delta[0]) > self.deadband:
            vy = float(-np.clip(delta[0] * self.gain_y, -self.max_linear_vel, self.max_linear_vel))

        # Z axis in base_link (vertical motion)
        if abs(delta[1]) > self.deadband:
            vz = float(-np.clip(delta[1] * self.gain_z, -self.max_linear_vel, self.max_linear_vel))

        # X axis in base_link (depth/forward motion)
        if abs(delta[2]) > self.deadband:
            vx = float(np.clip(delta[2] * self.gain_x, -self.max_linear_vel, self.max_linear_vel))

        return vx, vy, vz

    def apply_geofence(
        self,
        vx: float,
        vy: float,
        vz: float,
        current_x: Optional[float] = None,
        current_y: Optional[float] = None,
        current_z: Optional[float] = None,
    ) -> Tuple[float, float, float]:
        """
        Apply virtual workspace geofencing.
        - If Z <= z_min_safety and vz < 0, prevent downward motion.
        - If R >= r_max_safety and motion points outward, suppress outward velocity.
        """
        out_vx, out_vy, out_vz = vx, vy, vz

        if current_z is not None and current_z <= self.z_min_safety:
            if out_vz < 0.0:
                out_vz = 0.0

        if current_x is not None and current_y is not None:
            r = np.hypot(current_x, current_y)
            if r >= self.r_max_safety:
                # Radial velocity: v_r = (x * vx + y * vy) / r
                radial_vel = (current_x * out_vx + current_y * out_vy) / max(r, 1e-4)
                if radial_vel > 0.0:
                    # Remove outward radial component
                    out_vx -= radial_vel * (current_x / r)
                    out_vy -= radial_vel * (current_y / r)

        return out_vx, out_vy, out_vz
