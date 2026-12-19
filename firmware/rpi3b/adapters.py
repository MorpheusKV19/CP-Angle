"""Pluggable sensor and actuator adapters for Raspberry Pi 3B runner.

Separates hardware access from the pure decision logic in sim/python_ttc/state_machine.py.
On PC or bench without hardware, MockInputAdapter + VirtualActuatorAdapter are used safely.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Protocol

from sim.python_ttc.models import (
    BrakeLevel,
    DecisionOutput,
    DriverStateFrame,
    SensorFrame,
)


class InputAdapter(Protocol):
    def read(self, ts_ms: int) -> tuple[SensorFrame, DriverStateFrame]:
        ...


class ActuatorAdapter(Protocol):
    def apply(self, decision: DecisionOutput) -> None:
        ...

    def emergency_stop(self) -> None:
        ...


@dataclass
class BenchInputs:
    """Thread-safe snapshot of simulated/bench inputs controlled via Web HUD or CLI."""

    dist_m: float = 15.0
    ego_speed_kmh: float = 20.0
    rel_speed_kmh: Optional[float] = None  # None => assume stationary obstacle (rel == ego)
    lidar_ok: bool = True
    post_ok: bool = True
    bench_mode: bool = True

    alcohol_above_thresh: bool = False
    heart_rate_bpm: float = 75.0
    hands_on_wheel: bool = True
    steering_active: bool = True
    imu_accel_g: float = 0.05
    zigzag_detected: bool = False

    cancel_button: bool = False
    gas_pressed: bool = False
    estop_active: bool = False
    driver_pedal_force_n: float = 0.0


class MockInputAdapter:
    """Provides SensorFrame & DriverStateFrame from BenchInputs (SIL/bench only)."""

    def __init__(self, inputs: Optional[BenchInputs] = None) -> None:
        self.inputs = inputs or BenchInputs()

    def read(self, ts_ms: int) -> tuple[SensorFrame, DriverStateFrame]:
        inp = self.inputs
        ego_mps = max(0.0, inp.ego_speed_kmh / 3.6)
        rel_mps = ego_mps if inp.rel_speed_kmh is None else (inp.rel_speed_kmh / 3.6)
        sensor = SensorFrame(
            ts_ms=ts_ms,
            dist_m=inp.dist_m,
            rel_speed_mps=rel_mps,
            ego_speed_mps=ego_mps,
            quality=0.95 if inp.lidar_ok else 0.0,
            lidar_ok=inp.lidar_ok,
            post_ok=inp.post_ok,
        )
        driver = DriverStateFrame(
            ts_ms=ts_ms,
            alcohol_above_thresh=inp.alcohol_above_thresh,
            heart_rate_bpm=inp.heart_rate_bpm,
            hands_on_wheel=inp.hands_on_wheel,
            steering_active=inp.steering_active,
            imu_accel_g=inp.imu_accel_g,
            zigzag_detected=inp.zigzag_detected,
            cancel_button=inp.cancel_button,
            gas_pressed=inp.gas_pressed,
            estop_active=inp.estop_active,
            driver_pedal_force_n=inp.driver_pedal_force_n,
        )
        return sensor, driver


class VirtualActuatorAdapter:
    """Safe no-hardware actuator sink that mirrors the latest command in memory."""

    def __init__(self) -> None:
        self.last_brake_level: BrakeLevel = BrakeLevel.NONE
        self.last_pwm: int = 0
        self.warning_led: bool = False
        self.buzzer: bool = False
        self.estop_latched: bool = False

    def apply(self, decision: DecisionOutput) -> None:
        if decision.state.value == "OVERRIDE_COOLDOWN" and decision.trigger.value == "ESTOP":
            self.estop_latched = True
        else:
            self.estop_latched = False
        self.last_brake_level = decision.brake_level
        self.last_pwm = decision.target_pwm
        self.warning_led = decision.warning_active
        self.buzzer = decision.warning_active and decision.brake_level.value >= 1

    def emergency_stop(self) -> None:
        self.estop_latched = True
        self.last_brake_level = BrakeLevel.NONE
        self.last_pwm = 0
        self.warning_led = True
        self.buzzer = False
