"""Tests for Raspberry Pi 3B runtime and zero-dependency Wi-Fi Web HUD."""

from __future__ import annotations

import json
import threading
import unittest
import urllib.request

from firmware.rpi3b.runtime import CoPilotRuntime
from firmware.rpi3b.web_hud import create_server


class TestRuntimeAndHud(unittest.TestCase):
    def test_runtime_tick_and_estop(self) -> None:
        rt = CoPilotRuntime(env="BENCH_MOCK")
        dec = rt.tick()
        self.assertEqual(dec.state.value, "STANDBY")
        self.assertEqual(dec.target_pwm, 0)

        rt.trigger_estop(True)
        dec2 = rt.tick()
        self.assertEqual(dec2.state.value, "OVERRIDE_COOLDOWN")
        self.assertEqual(dec2.trigger.value, "ESTOP")
        self.assertEqual(dec2.target_pwm, 0)

        snap = rt.snapshot()
        self.assertTrue(snap["actuator"]["estop_latched"])
        self.assertGreaterEqual(len(snap["events"]), 1)

    def test_web_hud_endpoints(self) -> None:
        rt = CoPilotRuntime(env="BENCH_MOCK")
        rt.tick()
        server = create_server(rt, host="127.0.0.1", port=0)
        port = server.server_address[1]
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            with urllib.request.urlopen(f"http://127.0.0.1:{port}/") as resp:
                self.assertEqual(resp.status, 200)
                html = resp.read().decode("utf-8")
                self.assertIn("E-STOP", html)

            with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/state") as resp:
                self.assertEqual(resp.status, 200)
                data = json.loads(resp.read().decode("utf-8"))
                self.assertEqual(data["env"], "BENCH_MOCK")

            req = urllib.request.Request(
                f"http://127.0.0.1:{port}/api/inputs",
                data=json.dumps({"dist_m": 4.0, "ego_speed_kmh": 25.0}).encode("utf-8"),
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib.request.urlopen(req) as resp:
                self.assertEqual(resp.status, 200)
                body = json.loads(resp.read().decode("utf-8"))
                self.assertTrue(body["ok"])
                self.assertAlmostEqual(body["inputs"]["dist_m"], 4.0)

            req_estop = urllib.request.Request(
                f"http://127.0.0.1:{port}/api/estop",
                data=json.dumps({"active": True}).encode("utf-8"),
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib.request.urlopen(req_estop) as resp:
                self.assertEqual(resp.status, 200)
                body = json.loads(resp.read().decode("utf-8"))
                self.assertTrue(body["estop_active"])
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=2.0)


if __name__ == "__main__":
    unittest.main()
