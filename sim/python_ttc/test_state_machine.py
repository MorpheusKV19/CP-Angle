"""Unit and scenario tests for CoPilot Brake (ВП-1) SIL state machine and protocol."""

from __future__ import annotations

import math
import unittest

from sim.python_ttc.models import (
    BrakeLevel,
    CoPilotConfig,
    DriverStateFrame,
    SensorFrame,
    SystemState,
    TriggerType,
)
from sim.python_ttc.protocol import crc16_ccitt_false, decode_frame, encode_frame
from sim.python_ttc.scenarios import run_approach_scenario
from sim.python_ttc.state_machine import CoPilotStateMachine
from sim.python_ttc.ttc import compute_ttc


class TestProtocol(unittest.TestCase):
    def test_crc16_and_frame_roundtrip(self) -> None:
        payload = {"v": 1, "env": "SIL", "type": "SENSOR", "seq": 1, "data": {"dist_m": 6.5}}
        raw = encode_frame(payload)
        ok, decoded, err = decode_frame(raw)
        self.assertTrue(ok, msg=err)
        self.assertEqual(decoded, payload)

    def test_crc_mismatch_rejected(self) -> None:
        raw = encode_frame({"v": 1, "type": "DECISION"})
        corrupted = raw.replace(b"DECISION", b"DECISIOX")
        ok, decoded, err = decode_frame(corrupted)
        self.assertFalse(ok)
        self.assertIsNone(decoded)
        self.assertEqual(err, "CRC_MISMATCH")

    def test_crc_known_vector(self) -> None:
        # Standard check value for CRC-16/CCITT-FALSE("123456789") == 0x29B1
        self.assertEqual(crc16_ccitt_false(b"123456789"), 0x29B1)


class TestTTC(unittest.TestCase):
    def test_compute_ttc_valid(self) -> None:
        self.assertAlmostEqual(compute_ttc(10.0, 5.0) or 0.0, 2.0)

    def test_compute_ttc_invalid_cases(self) -> None:
        self.assertIsNone(compute_ttc(None, 5.0))
        self.assertIsNone(compute_ttc(math.nan, 5.0))
        self.assertIsNone(compute_ttc(10.0, math.inf))
        self.assertIsNone(compute_ttc(0.0, 5.0))
        self.assertIsNone(compute_ttc(10.0, 0.0))
        self.assertIsNone(compute_ttc(10.0, -3.0))


class TestStateMachine(unittest.TestCase):
    def test_parking_lockout_fr6(self) -> None:
        sm = CoPilotStateMachine()
        s = SensorFrame(ts_ms=0, dist_m=1.0, rel_speed_mps=0.5, ego_speed_mps=0.2)
        d = DriverStateFrame(ts_ms=0, heart_rate_bpm=0.0)
        out = sm.step(s, d)
        self.assertEqual(out.state, SystemState.PARKED_LOCKED)
        self.assertEqual(out.brake_level, BrakeLevel.NONE)
        self.assertEqual(out.target_pwm, 0)

    def test_post_failure_blocks_activation(self) -> None:
        sm = CoPilotStateMachine()
        s = SensorFrame(ts_ms=0, dist_m=2.0, rel_speed_mps=5.0, ego_speed_mps=5.0, post_ok=False)
        d = DriverStateFrame(ts_ms=0)
        out = sm.step(s, d)
        self.assertEqual(out.state, SystemState.FAULT)
        self.assertEqual(out.fault_code, "POST_FAILED")
        self.assertEqual(out.target_pwm, 0)

    def test_watchdog_timeout_triggers_fault(self) -> None:
        sm = CoPilotStateMachine()
        out1 = sm.step(
            SensorFrame(ts_ms=0, dist_m=15.0, rel_speed_mps=2.0, ego_speed_mps=5.0),
            DriverStateFrame(ts_ms=0),
        )
        self.assertEqual(out1.state, SystemState.STANDBY)
        # Gap > 200 ms watchdog timeout
        out2 = sm.step(
            SensorFrame(ts_ms=300, dist_m=14.0, rel_speed_mps=2.0, ego_speed_mps=5.0),
            DriverStateFrame(ts_ms=300),
        )
        self.assertEqual(out2.state, SystemState.FAULT)
        self.assertEqual(out2.fault_code, "WATCHDOG_TIMEOUT")
        self.assertEqual(out2.target_pwm, 0)

    def test_approach_scenario_warns_before_braking_fr2_fr3(self) -> None:
        outputs, sm = run_approach_scenario(initial_dist_m=18.0, ego_speed_mps=6.94, dt_ms=50, duration_ms=3500)
        warn_ts = next((o.ts_ms for o in outputs if o.state == SystemState.WARNING), None)
        brake_ts = next(
            (o.ts_ms for o in outputs if o.state in (SystemState.BRAKE_LEVEL_2, SystemState.BRAKE_LEVEL_3)),
            None,
        )
        self.assertIsNotNone(warn_ts, "System should warn before braking")
        self.assertIsNotNone(brake_ts, "System should brake on confirmed obstacle")
        assert warn_ts is not None and brake_ts is not None
        self.assertGreaterEqual(brake_ts - warn_ts, 400, "FR-2: warning must lead braking by >= 400 ms")
        self.assertTrue(len(sm.events) >= 2)

    def test_false_target_single_spike_ignored(self) -> None:
        sm = CoPilotStateMachine(config=CoPilotConfig(obstacle_confirm_steps=3))
        sm.step(
            SensorFrame(ts_ms=0, dist_m=20.0, rel_speed_mps=0.0, ego_speed_mps=6.0),
            DriverStateFrame(ts_ms=0),
        )
        # Two noisy cone/glare frames (< 3 confirm steps)
        for ts in (50, 100):
            out = sm.step(
                SensorFrame(ts_ms=ts, dist_m=3.0, rel_speed_mps=6.0, ego_speed_mps=6.0),
                DriverStateFrame(ts_ms=ts),
            )
            self.assertEqual(out.brake_level, BrakeLevel.NONE)
            self.assertEqual(out.state, SystemState.STANDBY)
        # Return to clear road
        out_clear = sm.step(
            SensorFrame(ts_ms=150, dist_m=20.0, rel_speed_mps=0.0, ego_speed_mps=6.0),
            DriverStateFrame(ts_ms=150),
        )
        self.assertEqual(out_clear.state, SystemState.STANDBY)

    def test_driver_override_cancel_gas_hx711_estop_fr4(self) -> None:
        for kw in (
            {"cancel_at_ms": 1800},
            {"gas_at_ms": 1800},
            {"hx711_override_at_ms": 1800},
            {"estop_at_ms": 1800},
        ):
            with self.subTest(override=kw):
                outputs, _ = run_approach_scenario(
                    initial_dist_m=18.0,
                    ego_speed_mps=6.94,
                    dt_ms=50,
                    duration_ms=2500,
                    **kw,
                )
                at_override = [o for o in outputs if o.ts_ms == 1800][0]
                self.assertEqual(at_override.state, SystemState.OVERRIDE_COOLDOWN)
                self.assertEqual(at_override.brake_level, BrakeLevel.NONE)
                self.assertEqual(at_override.target_pwm, 0)

    def test_aggressive_driving_warns_and_logs_only(self) -> None:
        sm = CoPilotStateMachine()
        for ts in range(0, 3001, 50):
            out = sm.step(
                SensorFrame(ts_ms=ts, dist_m=25.0, rel_speed_mps=0.0, ego_speed_mps=7.0),
                DriverStateFrame(ts_ms=ts, imu_accel_g=0.6, zigzag_detected=True),
            )
            self.assertEqual(out.state, SystemState.WARNING)
            self.assertEqual(out.trigger, TriggerType.AGGRESSIVE_DRIVING)
            self.assertEqual(out.brake_level, BrakeLevel.WARNING_ONLY)
            self.assertEqual(out.target_pwm, 0)
        self.assertTrue(any(e.trigger == TriggerType.AGGRESSIVE_DRIVING.value for e in sm.events))

    def test_alcohol_alone_does_not_brake(self) -> None:
        sm = CoPilotStateMachine()
        for ts in range(0, 5001, 100):
            out = sm.step(
                SensorFrame(ts_ms=ts, dist_m=25.0, rel_speed_mps=0.0, ego_speed_mps=6.0),
                DriverStateFrame(ts_ms=ts, alcohol_above_thresh=True, hands_on_wheel=True),
            )
            self.assertEqual(out.brake_level, BrakeLevel.NONE)

    def test_alcohol_plus_handoff_triggers_warning_then_l2(self) -> None:
        sm = CoPilotStateMachine()
        states = []
        for ts in range(0, 5001, 100):
            out = sm.step(
                SensorFrame(ts_ms=ts, dist_m=25.0, rel_speed_mps=0.0, ego_speed_mps=6.0),
                DriverStateFrame(ts_ms=ts, alcohol_above_thresh=True, hands_on_wheel=False, steering_active=False),
            )
            states.append(out.state)
        self.assertIn(SystemState.WARNING, states)
        self.assertIn(SystemState.BRAKE_LEVEL_2, states)

    def test_drowsiness_triggers_after_8s(self) -> None:
        sm = CoPilotStateMachine()
        out_before = None
        out_after = None
        for ts in range(0, 9001, 100):
            out = sm.step(
                SensorFrame(ts_ms=ts, dist_m=25.0, rel_speed_mps=0.0, ego_speed_mps=6.0),
                DriverStateFrame(ts_ms=ts, hands_on_wheel=False, steering_active=False),
            )
            if ts == 7500:
                out_before = out
            if ts == 9000:
                out_after = out
        assert out_before is not None and out_after is not None
        self.assertEqual(out_before.brake_level, BrakeLevel.NONE)
        self.assertEqual(out_after.state, SystemState.BRAKE_LEVEL_2)
        self.assertEqual(out_after.trigger, TriggerType.DROWSINESS)

    def test_medical_pulse_anomaly_triggers_l3(self) -> None:
        sm = CoPilotStateMachine()
        states = []
        for ts in range(0, 2501, 100):
            out = sm.step(
                SensorFrame(ts_ms=ts, dist_m=25.0, rel_speed_mps=0.0, ego_speed_mps=6.0),
                DriverStateFrame(ts_ms=ts, heart_rate_bpm=185.0),
            )
            states.append((ts, out.state))
        self.assertTrue(any(st == SystemState.WARNING for _, st in states))
        self.assertTrue(any(st == SystemState.BRAKE_LEVEL_3 for _, st in states))

    def test_dual_channel_confirmation_blocks_single_lidar_in_variant_b(self) -> None:
        cfg = CoPilotConfig(require_dual_channel_confirm=True, obstacle_confirm_steps=2)
        sm = CoPilotStateMachine(config=cfg)
        for ts in (0, 50, 100, 500, 1000):
            out = sm.step(
                SensorFrame(
                    ts_ms=ts,
                    dist_m=4.0,
                    rel_speed_mps=5.0,
                    ego_speed_mps=5.0,
                    radar_dist_m=None,
                    vision_confirmed=False,
                ),
                DriverStateFrame(ts_ms=ts),
            )
            self.assertEqual(out.brake_level, BrakeLevel.NONE)


if __name__ == "__main__":
    unittest.main()
