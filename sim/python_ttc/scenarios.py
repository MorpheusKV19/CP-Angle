"""Baseline SIL scenarios for CoPilot Brake (ВП-1).

All outputs are SIL-only (env="SIL") and do not represent road certification.
"""

from __future__ import annotations

from dataclasses import asdict
import json
from pathlib import Path
from typing import List, Optional, Tuple

from .models import (
    CoPilotConfig,
    DecisionOutput,
    DriverStateFrame,
    SensorFrame,
)
from .state_machine import CoPilotStateMachine


def run_approach_scenario(
    initial_dist_m: float = 18.0,
    ego_speed_mps: float = 6.94,  # ~25 km/h
    dt_ms: int = 50,
    duration_ms: int = 3500,
    config: Optional[CoPilotConfig] = None,
    cancel_at_ms: Optional[int] = None,
    gas_at_ms: Optional[int] = None,
    hx711_override_at_ms: Optional[int] = None,
    estop_at_ms: Optional[int] = None,
) -> Tuple[List[DecisionOutput], CoPilotStateMachine]:
    """Simulate approaching a stationary obstacle/mannequin with optional overrides."""
    sm = CoPilotStateMachine(config=config, env="SIL")
    outputs: List[DecisionOutput] = []
    dist = initial_dist_m
    speed = ego_speed_mps

    for ts_ms in range(0, duration_ms + 1, dt_ms):
        if ts_ms > 0:
            dist = max(0.25, dist - speed * (dt_ms / 1000.0))

        sensor = SensorFrame(
            ts_ms=ts_ms,
            dist_m=round(dist, 3),
            rel_speed_mps=round(speed, 3),
            ego_speed_mps=round(speed, 3),
            quality=0.95,
            lidar_ok=True,
        )
        driver = DriverStateFrame(
            ts_ms=ts_ms,
            cancel_button=(cancel_at_ms is not None and ts_ms >= cancel_at_ms),
            gas_pressed=(gas_at_ms is not None and ts_ms >= gas_at_ms),
            estop_active=(estop_at_ms is not None and ts_ms >= estop_at_ms),
            driver_pedal_force_n=(80.0 if (hx711_override_at_ms is not None and ts_ms >= hx711_override_at_ms) else 0.0),
        )
        out = sm.step(sensor, driver)
        outputs.append(out)

        # Simple SIL deceleration model
        if out.brake_level == 2:
            speed = max(0.0, speed - 3.5 * (dt_ms / 1000.0))
        elif out.brake_level == 3:
            speed = max(0.0, speed - 7.5 * (dt_ms / 1000.0))

    return outputs, sm


def export_events_json(sm: CoPilotStateMachine, out_path: Path) -> None:
    """Export DSSAD-style SIL event log to JSON."""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "env": sm.env,
        "disclaimer": "SIL simulation log only. Not a road readiness certificate.",
        "events": [asdict(e) for e in sm.events],
    }
    out_path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
