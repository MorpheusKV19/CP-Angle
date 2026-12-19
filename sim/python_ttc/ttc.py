"""TTC calculation and sensor frame validation helpers."""

from __future__ import annotations

import math
from typing import Optional, Tuple

from .models import CoPilotConfig, SensorFrame


def _is_finite(value: Optional[float]) -> bool:
    return value is not None and math.isfinite(value)


def compute_ttc(distance_m: Optional[float], rel_speed_mps: Optional[float]) -> Optional[float]:
    """Compute Time to Collision: TTC = d / v_rel.

    Returns None if inputs are missing, non-finite, non-positive distance,
    or target is stationary/diverging (v_rel <= 0.01 m/s).
    """
    if not _is_finite(distance_m) or not _is_finite(rel_speed_mps):
        return None
    assert distance_m is not None and rel_speed_mps is not None
    if distance_m <= 0.0 or rel_speed_mps <= 0.01:
        return None
    return distance_m / rel_speed_mps


def validate_sensor_frame(
    frame: SensorFrame,
    cfg: CoPilotConfig,
    last_valid_ts_ms: Optional[int],
) -> Tuple[bool, Optional[str]]:
    """Validate sensor health, ranges, NaN/Inf, and timeouts."""
    if not frame.post_ok:
        return False, "POST_FAILED"

    if not frame.lidar_ok:
        # Allow fallback only if ultrasonic distance is valid
        if not (_is_finite(frame.us_dist_m) and cfg.min_dist_m <= (frame.us_dist_m or -1.0) <= cfg.max_dist_m):
            return False, "LIDAR_OFFLINE"

    if not _is_finite(frame.ego_speed_mps) or (frame.ego_speed_mps or 0.0) < 0.0:
        return False, "INVALID_EGO_SPEED"

    if last_valid_ts_ms is not None and (frame.ts_ms - last_valid_ts_ms) > cfg.watchdog_timeout_ms:
        return False, "WATCHDOG_TIMEOUT"

    if frame.dist_m is not None:
        if not _is_finite(frame.dist_m):
            return False, "DIST_NAN_OR_INF"
        if frame.dist_m < cfg.min_dist_m or frame.dist_m > cfg.max_dist_m:
            return False, "DIST_OUT_OF_RANGE"

    if frame.rel_speed_mps is not None and not _is_finite(frame.rel_speed_mps):
        return False, "REL_SPEED_NAN_OR_INF"

    if frame.quality < 0.0 or frame.quality > 1.0 or not math.isfinite(frame.quality):
        return False, "QUALITY_INVALID"

    return True, None


def effective_distance_and_speed(
    frame: SensorFrame,
    cfg: CoPilotConfig,
) -> Tuple[Optional[float], Optional[float], bool]:
    """Select best valid obstacle channel and check optional dual-channel confirmation.

    Returns (dist_m, rel_speed_mps, dual_confirmed).
    """
    primary_ok = (
        frame.lidar_ok
        and _is_finite(frame.dist_m)
        and frame.quality >= cfg.min_sensor_quality
        and cfg.min_dist_m <= (frame.dist_m or -1.0) <= cfg.max_dist_m
    )
    radar_ok = (
        _is_finite(frame.radar_dist_m)
        and cfg.min_dist_m <= (frame.radar_dist_m or -1.0) <= cfg.max_dist_m
    )
    us_ok = (
        _is_finite(frame.us_dist_m)
        and cfg.min_dist_m <= (frame.us_dist_m or -1.0) <= cfg.max_dist_m
    )

    if primary_ok:
        dist = frame.dist_m
        rel_speed = frame.rel_speed_mps
    elif radar_ok:
        dist = frame.radar_dist_m
        rel_speed = frame.radar_rel_speed_mps
    elif us_ok:
        dist = frame.us_dist_m
        rel_speed = frame.rel_speed_mps
    else:
        return None, None, False

    if cfg.require_dual_channel_confirm:
        dual_ok = (primary_ok and (radar_ok or frame.vision_confirmed is True)) or (
            radar_ok and frame.vision_confirmed is True
        )
        return dist, rel_speed, dual_ok

    return dist, rel_speed, True
