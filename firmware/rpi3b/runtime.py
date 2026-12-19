"""Runtime controller loop uniting CoPilotStateMachine with pluggable adapters."""

from __future__ import annotations

from dataclasses import asdict
import threading
import time
from typing import Any, Dict, Optional

from sim.python_ttc.models import CoPilotConfig, DecisionOutput
from sim.python_ttc.state_machine import CoPilotStateMachine

from .adapters import ActuatorAdapter, BenchInputs, InputAdapter, MockInputAdapter, VirtualActuatorAdapter


class CoPilotRuntime:
    """Thread-safe controller runtime reusable on PC (SIL/demo) and Raspberry Pi 3B."""

    def __init__(
        self,
        input_adapter: Optional[InputAdapter] = None,
        actuator_adapter: Optional[ActuatorAdapter] = None,
        config: Optional[CoPilotConfig] = None,
        env: str = "BENCH_MOCK",
        loop_hz: float = 20.0,
    ) -> None:
        self.lock = threading.Lock()
        self.env = env
        self.cfg = config or CoPilotConfig()
        self.sm = CoPilotStateMachine(config=self.cfg, env=env)
        self.input_adapter: InputAdapter = input_adapter or MockInputAdapter()
        self.actuator_adapter: ActuatorAdapter = actuator_adapter or VirtualActuatorAdapter()
        self.loop_period_s = 1.0 / max(1.0, loop_hz)

        self._t0 = time.monotonic()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self.latest_decision: Optional[DecisionOutput] = None
        self.latest_dist_m: Optional[float] = None
        self.latest_speed_kmh: Optional[float] = None

    def _now_ms(self) -> int:
        return int((time.monotonic() - self._t0) * 1000)

    def tick(self) -> DecisionOutput:
        with self.lock:
            ts_ms = self._now_ms()
            sensor, driver = self.input_adapter.read(ts_ms)
            decision = self.sm.step(sensor, driver)
            self.actuator_adapter.apply(decision)
            self.latest_decision = decision
            self.latest_dist_m = sensor.dist_m
            self.latest_speed_kmh = (sensor.ego_speed_mps or 0.0) * 3.6
            return decision

    def _run_loop(self) -> None:
        while not self._stop_event.is_set():
            started = time.monotonic()
            self.tick()
            elapsed = time.monotonic() - started
            sleep_s = max(0.0, self.loop_period_s - elapsed)
            self._stop_event.wait(sleep_s)

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._run_loop, name="copilot-loop", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    def update_mock_inputs(self, updates: Dict[str, Any]) -> Dict[str, Any]:
        """Apply partial updates when running with MockInputAdapter."""
        if not isinstance(self.input_adapter, MockInputAdapter):
            return {"ok": False, "error": "NOT_MOCK_ADAPTER"}
        with self.lock:
            inp: BenchInputs = self.input_adapter.inputs
            allowed = {
                "dist_m": float,
                "ego_speed_kmh": float,
                "lidar_ok": bool,
                "post_ok": bool,
                "bench_mode": bool,
                "alcohol_above_thresh": bool,
                "heart_rate_bpm": float,
                "hands_on_wheel": bool,
                "steering_active": bool,
                "imu_accel_g": float,
                "zigzag_detected": bool,
                "cancel_button": bool,
                "gas_pressed": bool,
                "estop_active": bool,
                "driver_pedal_force_n": float,
            }
            for key, caster in allowed.items():
                if key in updates and updates[key] is not None:
                    setattr(inp, key, caster(updates[key]))
            if "rel_speed_kmh" in updates:
                val = updates["rel_speed_kmh"]
                inp.rel_speed_kmh = None if val is None or val == "" else float(val)
            return {"ok": True, "inputs": asdict(inp)}

    def trigger_estop(self, active: bool) -> Dict[str, Any]:
        with self.lock:
            if isinstance(self.input_adapter, MockInputAdapter):
                self.input_adapter.inputs.estop_active = active
            if active:
                self.actuator_adapter.emergency_stop()
            return {"ok": True, "estop_active": active}

    def snapshot(self) -> Dict[str, Any]:
        with self.lock:
            dec = self.latest_decision
            act = self.actuator_adapter
            events = [asdict(e) for e in self.sm.events[-20:]][::-1]
            inputs_dict = (
                asdict(self.input_adapter.inputs)
                if isinstance(self.input_adapter, MockInputAdapter)
                else {}
            )
            return {
                "env": self.env,
                "state": dec.state.value if dec else self.sm.state.value,
                "trigger": dec.trigger.value if dec else self.sm.active_trigger.value,
                "brake_level": int(dec.brake_level) if dec else 0,
                "target_pwm": dec.target_pwm if dec else 0,
                "warning_active": dec.warning_active if dec else False,
                "ttc_s": round(dec.ttc_s, 3) if (dec and dec.ttc_s is not None) else None,
                "fault_code": dec.fault_code if dec else None,
                "dist_m": self.latest_dist_m,
                "ego_speed_kmh": round(self.latest_speed_kmh, 1) if self.latest_speed_kmh is not None else None,
                "actuator": {
                    "warning_led": getattr(act, "warning_led", False),
                    "buzzer": getattr(act, "buzzer", False),
                    "estop_latched": getattr(act, "estop_latched", False),
                },
                "inputs": inputs_dict,
                "events": events,
            }
