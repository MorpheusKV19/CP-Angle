"""Deterministic state machine for CoPilot Brake (ВП-1) SIL simulation.

Implements fail-safe priority order documented in docs/trigger_matrix.md:
P0: Hardware E-Stop
P1: Driver override (cancel button / gas pedal / HX711 pedal force)
P2: POST / sensor fault / Watchdog timeout
P3: Parking lockout (FR-6)
P4: Medical emergency (heart rate out of 35..160 bpm)
P5: Obstacle TTC (with debounce & mandatory warning lead time >= 0.4 s)
P6: Alcohol (MQ-3) + hand-off inactivity
P7: Drowsiness (no steering/touch > 8 s)
P8: Aggressive driving (WARNING + LOG ONLY; NEVER actuates brake)
"""

from __future__ import annotations

from typing import List, Optional

from .models import (
    BrakeLevel,
    CoPilotConfig,
    DecisionOutput,
    DriverStateFrame,
    EventLogEntry,
    SensorFrame,
    SystemState,
    TriggerType,
)
from .ttc import compute_ttc, effective_distance_and_speed, validate_sensor_frame


class CoPilotStateMachine:
    """Real-time-friendly deterministic state machine for AEB & driver state."""

    def __init__(self, config: Optional[CoPilotConfig] = None, env: str = "SIL") -> None:
        self.cfg = config or CoPilotConfig()
        self.env = env
        self.state: SystemState = SystemState.POST
        self.active_trigger: TriggerType = TriggerType.NONE
        self.events: List[EventLogEntry] = []

        self._last_ts_ms: Optional[int] = None
        self._last_valid_sensor_ts_ms: Optional[int] = None
        self._warning_started_ts_ms: Optional[int] = None
        self._override_until_ts_ms: Optional[int] = None

        self._obstacle_confirm_count: int = 0
        self._no_hands_elapsed_s: float = 0.0
        self._medical_elapsed_s: float = 0.0
        self._alcohol_inactive_elapsed_s: float = 0.0

    def _transition(
        self,
        new_state: SystemState,
        trigger: TriggerType,
        ts_ms: int,
        ttc_s: Optional[float],
        sensor: SensorFrame,
        driver_override: bool = False,
        note: str = "",
    ) -> None:
        if new_state == self.state and trigger == self.active_trigger:
            return
        prev = self.state
        self.state = new_state
        self.active_trigger = trigger
        self.events.append(
            EventLogEntry(
                ts_ms=ts_ms,
                env=self.env,
                prev_state=prev.value,
                new_state=new_state.value,
                trigger=trigger.value,
                ttc_s=round(ttc_s, 3) if ttc_s is not None else None,
                ego_speed_mps=sensor.ego_speed_mps,
                dist_m=sensor.dist_m,
                driver_override=driver_override,
                note=note,
            )
        )

    def _warning_elapsed_s(self, ts_ms: int) -> float:
        if self._warning_started_ts_ms is None:
            return 0.0
        return max(0.0, (ts_ms - self._warning_started_ts_ms) / 1000.0)

    def _reset_warning_timer(self) -> None:
        self._warning_started_ts_ms = None

    def _make_output(
        self,
        ts_ms: int,
        ttc_s: Optional[float],
        fault_code: Optional[str] = None,
    ) -> DecisionOutput:
        if self.state == SystemState.BRAKE_LEVEL_3:
            return DecisionOutput(
                ts_ms=ts_ms,
                state=self.state,
                trigger=self.active_trigger,
                brake_level=BrakeLevel.EMERGENCY_L3,
                target_pwm=self.cfg.pwm_l3,
                warning_active=True,
                ttc_s=ttc_s,
                fault_code=fault_code,
                env=self.env,
            )
        if self.state == SystemState.BRAKE_LEVEL_2:
            return DecisionOutput(
                ts_ms=ts_ms,
                state=self.state,
                trigger=self.active_trigger,
                brake_level=BrakeLevel.GRADED_L2,
                target_pwm=self.cfg.pwm_l2,
                warning_active=True,
                ttc_s=ttc_s,
                fault_code=fault_code,
                env=self.env,
            )
        if self.state == SystemState.WARNING:
            return DecisionOutput(
                ts_ms=ts_ms,
                state=self.state,
                trigger=self.active_trigger,
                brake_level=BrakeLevel.WARNING_ONLY,
                target_pwm=0,
                warning_active=True,
                ttc_s=ttc_s,
                fault_code=fault_code,
                env=self.env,
            )
        return DecisionOutput(
            ts_ms=ts_ms,
            state=self.state,
            trigger=self.active_trigger,
            brake_level=BrakeLevel.NONE,
            target_pwm=0,
            warning_active=(self.state == SystemState.FAULT),
            ttc_s=ttc_s,
            fault_code=fault_code,
            env=self.env,
        )

    def step(self, sensor: SensorFrame, driver: DriverStateFrame) -> DecisionOutput:
        """Execute one deterministic control cycle."""
        ts_ms = sensor.ts_ms
        dt_s = 0.0 if self._last_ts_ms is None else max(0.0, (ts_ms - self._last_ts_ms) / 1000.0)
        self._last_ts_ms = ts_ms

        # P0: Hardware E-Stop (highest priority)
        if driver.estop_active:
            self._override_until_ts_ms = ts_ms + int(self.cfg.override_cooldown_s * 1000)
            self._reset_warning_timer()
            self._obstacle_confirm_count = 0
            self._transition(
                SystemState.OVERRIDE_COOLDOWN,
                TriggerType.ESTOP,
                ts_ms,
                None,
                sensor,
                driver_override=True,
                note="Hardware E-Stop engaged",
            )
            return self._make_output(ts_ms, None)

        # P1: Human override (FR-4: cancel button, gas pedal, HX711 foot force)
        driver_override = (
            driver.cancel_button
            or driver.gas_pressed
            or driver.driver_pedal_force_n >= self.cfg.driver_pedal_override_n
        )
        if driver_override:
            self._override_until_ts_ms = ts_ms + int(self.cfg.override_cooldown_s * 1000)
            self._reset_warning_timer()
            self._obstacle_confirm_count = 0
            self._transition(
                SystemState.OVERRIDE_COOLDOWN,
                TriggerType.DRIVER_OVERRIDE,
                ts_ms,
                None,
                sensor,
                driver_override=True,
                note="Driver override active (button/gas/HX711)",
            )
            return self._make_output(ts_ms, None)

        # Hold cooldown after override so actuator does not immediately re-engage
        if self._override_until_ts_ms is not None and ts_ms < self._override_until_ts_ms:
            return self._make_output(ts_ms, None)
        self._override_until_ts_ms = None

        # P2: POST / sensor validation / watchdog timeout
        sensor_ok, fault_code = validate_sensor_frame(sensor, self.cfg, self._last_valid_sensor_ts_ms)
        if not sensor_ok:
            self._reset_warning_timer()
            self._obstacle_confirm_count = 0
            self._transition(
                SystemState.FAULT,
                TriggerType.SENSOR_FAULT,
                ts_ms,
                None,
                sensor,
                note=f"Fault: {fault_code}",
            )
            return self._make_output(ts_ms, None, fault_code=fault_code)

        self._last_valid_sensor_ts_ms = ts_ms

        # P3: Parking lockout (FR-6)
        ego_speed = sensor.ego_speed_mps or 0.0
        if ego_speed < self.cfg.min_active_speed_mps:
            self._reset_warning_timer()
            self._obstacle_confirm_count = 0
            self._no_hands_elapsed_s = 0.0
            self._medical_elapsed_s = 0.0
            self._alcohol_inactive_elapsed_s = 0.0
            self._transition(
                SystemState.PARKED_LOCKED,
                TriggerType.PARKED,
                ts_ms,
                None,
                sensor,
                note="Vehicle stationary; actuator inhibited (FR-6)",
            )
            return self._make_output(ts_ms, None)

        # Transition out of POST / FAULT / PARKED_LOCKED / OVERRIDE_COOLDOWN into active monitoring
        if self.state in (
            SystemState.POST,
            SystemState.FAULT,
            SystemState.PARKED_LOCKED,
            SystemState.OVERRIDE_COOLDOWN,
        ):
            self._transition(SystemState.STANDBY, TriggerType.NONE, ts_ms, None, sensor)

        # Update driver timers
        if not driver.hands_on_wheel and not driver.steering_active:
            self._no_hands_elapsed_s += dt_s
        else:
            self._no_hands_elapsed_s = 0.0

        hr_invalid = (
            driver.heart_rate_bpm is None
            or driver.heart_rate_bpm < self.cfg.hr_min_bpm
            or driver.heart_rate_bpm > self.cfg.hr_max_bpm
        )
        if hr_invalid:
            self._medical_elapsed_s += dt_s
        else:
            self._medical_elapsed_s = 0.0

        if driver.alcohol_above_thresh and not driver.hands_on_wheel:
            self._alcohol_inactive_elapsed_s += dt_s
        else:
            self._alcohol_inactive_elapsed_s = 0.0

        # Compute TTC from best valid obstacle channel
        dist_m, rel_speed_mps, dual_ok = effective_distance_and_speed(sensor, self.cfg)
        ttc_s = compute_ttc(dist_m, rel_speed_mps)

        if ttc_s is not None and ttc_s <= self.cfg.ttc_warning_s and dual_ok:
            self._obstacle_confirm_count += 1
        else:
            self._obstacle_confirm_count = 0

        obstacle_confirmed = (
            ttc_s is not None
            and ttc_s <= self.cfg.ttc_warning_s
            and dual_ok
            and self._obstacle_confirm_count >= self.cfg.obstacle_confirm_steps
        )
        medical_triggered = self._medical_elapsed_s >= self.cfg.medical_confirm_s
        alcohol_triggered = self._alcohol_inactive_elapsed_s >= self.cfg.alcohol_inactivity_s
        drowsiness_triggered = self._no_hands_elapsed_s >= self.cfg.drowsiness_timeout_s
        aggressive_triggered = (
            driver.imu_accel_g >= self.cfg.aggressive_accel_g or driver.zigzag_detected
        )

        # P4: Medical emergency (heart rate outside 35..160 bpm) -> WARNING >= 0.4 s -> L3
        if medical_triggered:
            return self._escalate_with_warning(
                ts_ms=ts_ms,
                ttc_s=ttc_s,
                sensor=sensor,
                trigger=TriggerType.MEDICAL_PULSE,
                target_brake_state=SystemState.BRAKE_LEVEL_3,
                note="Heart rate out of safe range (35..160 bpm)",
            )

        # P5: Obstacle TTC -> WARNING >= 0.4 s -> L2 -> L3
        if obstacle_confirmed and ttc_s is not None:
            target = (
                SystemState.BRAKE_LEVEL_3
                if ttc_s <= self.cfg.ttc_brake_l3_s
                else SystemState.BRAKE_LEVEL_2
                if ttc_s <= self.cfg.ttc_brake_l2_s
                else SystemState.WARNING
            )
            if target == SystemState.WARNING:
                if self._warning_started_ts_ms is None:
                    self._warning_started_ts_ms = ts_ms
                self._transition(
                    SystemState.WARNING,
                    TriggerType.OBSTACLE_TTC,
                    ts_ms,
                    ttc_s,
                    sensor,
                    note="TTC warning threshold breached",
                )
                return self._make_output(ts_ms, ttc_s)
            return self._escalate_with_warning(
                ts_ms=ts_ms,
                ttc_s=ttc_s,
                sensor=sensor,
                trigger=TriggerType.OBSTACLE_TTC,
                target_brake_state=target,
                note="TTC braking threshold breached after warning lead time",
            )

        # P6: Alcohol + hand-off -> WARNING >= 0.4 s -> L2
        if alcohol_triggered:
            return self._escalate_with_warning(
                ts_ms=ts_ms,
                ttc_s=ttc_s,
                sensor=sensor,
                trigger=TriggerType.ALCOHOL_INACTIVE,
                target_brake_state=SystemState.BRAKE_LEVEL_2,
                note="Alcohol vapor detected with driver inactivity",
            )

        # P7: Drowsiness (> 8 s no touch/steering) -> WARNING >= 0.4 s -> L2
        if drowsiness_triggered:
            return self._escalate_with_warning(
                ts_ms=ts_ms,
                ttc_s=ttc_s,
                sensor=sensor,
                trigger=TriggerType.DROWSINESS,
                target_brake_state=SystemState.BRAKE_LEVEL_2,
                note="No wheel touch or steering corrections > 8 s",
            )

        # P8: Aggressive driving -> WARNING + LOG ONLY (never brakes)
        if aggressive_triggered:
            self._reset_warning_timer()
            self._transition(
                SystemState.WARNING,
                TriggerType.AGGRESSIVE_DRIVING,
                ts_ms,
                ttc_s,
                sensor,
                note="Aggressive driving: warning and log only (no braking)",
            )
            return self._make_output(ts_ms, ttc_s)

        # No active triggers -> STANDBY
        self._reset_warning_timer()
        self._transition(SystemState.STANDBY, TriggerType.NONE, ts_ms, ttc_s, sensor)
        return self._make_output(ts_ms, ttc_s)

    def _escalate_with_warning(
        self,
        ts_ms: int,
        ttc_s: Optional[float],
        sensor: SensorFrame,
        trigger: TriggerType,
        target_brake_state: SystemState,
        note: str,
    ) -> DecisionOutput:
        """Enforce FR-2: at least warning_lead_time_s (0.4 s) in WARNING before braking."""
        if self._warning_started_ts_ms is None:
            self._warning_started_ts_ms = ts_ms
        if self._warning_elapsed_s(ts_ms) < self.cfg.warning_lead_time_s:
            self._transition(
                SystemState.WARNING,
                trigger,
                ts_ms,
                ttc_s,
                sensor,
                note=f"Warning lead time active ({self.cfg.warning_lead_time_s:.1f}s required)",
            )
            return self._make_output(ts_ms, ttc_s)
        self._transition(target_brake_state, trigger, ts_ms, ttc_s, sensor, note=note)
        return self._make_output(ts_ms, ttc_s)
