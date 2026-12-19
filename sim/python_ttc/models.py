"""Data models and configuration parameters for CoPilot Brake (ВП-1) SIL."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum, IntEnum
from typing import Optional


class SystemState(str, Enum):
    POST = "POST"
    FAULT = "FAULT"
    PARKED_LOCKED = "PARKED_LOCKED"
    STANDBY = "STANDBY"
    WARNING = "WARNING"
    BRAKE_LEVEL_2 = "BRAKE_LEVEL_2"
    BRAKE_LEVEL_3 = "BRAKE_LEVEL_3"
    OVERRIDE_COOLDOWN = "OVERRIDE_COOLDOWN"


class TriggerType(str, Enum):
    NONE = "NONE"
    OBSTACLE_TTC = "OBSTACLE_TTC"
    ALCOHOL_INACTIVE = "ALCOHOL_INACTIVE"
    MEDICAL_PULSE = "MEDICAL_PULSE"
    DROWSINESS = "DROWSINESS"
    AGGRESSIVE_DRIVING = "AGGRESSIVE_DRIVING"
    DRIVER_OVERRIDE = "DRIVER_OVERRIDE"
    ESTOP = "ESTOP"
    SENSOR_FAULT = "SENSOR_FAULT"
    PARKED = "PARKED"


class BrakeLevel(IntEnum):
    NONE = 0
    WARNING_ONLY = 1
    GRADED_L2 = 2
    EMERGENCY_L3 = 3


@dataclass(frozen=True)
class CoPilotConfig:
    """Calibratable safety and TTC thresholds (prototype target <= 30 km/h)."""

    # Sensor validity bounds (TF-Luna default 0.2..8.0 m; extend to 40.0 m for TF02-Pro)
    min_dist_m: float = 0.2
    max_dist_m: float = 40.0
    min_sensor_quality: float = 0.3
    sensor_timeout_ms: int = 100
    watchdog_timeout_ms: int = 200

    # FR-6: Parking lockout
    min_active_speed_mps: float = 1.0  # ~3.6 km/h

    # TTC thresholds (seconds)
    ttc_warning_s: float = 2.2       # range 1.8..2.5 s
    ttc_brake_l2_s: float = 1.3      # graded braking
    ttc_brake_l3_s: float = 0.9      # emergency braking (range 0.8..1.2 s)

    # FR-2: Mandatory warning lead time before braking begins
    warning_lead_time_s: float = 0.4

    # Debounce persistence to reject single-frame false targets (cones/glare/noise)
    obstacle_confirm_steps: int = 3

    # Driver state thresholds (Table 3)
    hr_min_bpm: float = 35.0
    hr_max_bpm: float = 160.0
    medical_confirm_s: float = 1.0
    drowsiness_timeout_s: float = 8.0
    alcohol_inactivity_s: float = 3.0
    aggressive_accel_g: float = 0.45

    # FR-4: Human override & cooldown
    driver_pedal_override_n: float = 45.0
    override_cooldown_s: float = 2.0

    # Actuator PWM targets (BTS7960 0..255)
    pwm_l2: int = 128
    pwm_l3: int = 255

    # Optional Variant B sensor fusion requirement
    require_dual_channel_confirm: bool = False


@dataclass
class SensorFrame:
    ts_ms: int
    dist_m: Optional[float] = None
    rel_speed_mps: Optional[float] = None
    ego_speed_mps: Optional[float] = None
    quality: float = 1.0
    lidar_ok: bool = True
    us_dist_m: Optional[float] = None
    radar_dist_m: Optional[float] = None
    radar_rel_speed_mps: Optional[float] = None
    vision_confirmed: Optional[bool] = None
    post_ok: bool = True


@dataclass
class DriverStateFrame:
    ts_ms: int
    alcohol_above_thresh: bool = False
    heart_rate_bpm: Optional[float] = 75.0
    hands_on_wheel: bool = True
    steering_active: bool = True
    imu_accel_g: float = 0.05
    zigzag_detected: bool = False
    cancel_button: bool = False
    gas_pressed: bool = False
    estop_active: bool = False
    driver_pedal_force_n: float = 0.0


@dataclass
class DecisionOutput:
    ts_ms: int
    state: SystemState
    trigger: TriggerType
    brake_level: BrakeLevel
    target_pwm: int
    warning_active: bool
    ttc_s: Optional[float]
    fault_code: Optional[str] = None
    env: str = "SIL"


@dataclass
class EventLogEntry:
    ts_ms: int
    env: str
    prev_state: str
    new_state: str
    trigger: str
    ttc_s: Optional[float]
    ego_speed_mps: Optional[float]
    dist_m: Optional[float]
    driver_override: bool
    note: str = ""
    extra: dict = field(default_factory=dict)
