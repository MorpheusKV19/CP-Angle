"""Entrypoint for CoPilot Brake (ВП-1) unified runner + Wi-Fi Web HUD.

Run on PC or Raspberry Pi 3B:
    python -m firmware.rpi3b.main --port 8080
Then open http://localhost:8080 (or http://<rpi-ip>:8080 from phone).
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

if __package__ in (None, ""):
    repo_root = str(Path(__file__).resolve().parents[2])
    if repo_root not in sys.path:
        sys.path.insert(0, repo_root)
    from firmware.rpi3b.runtime import CoPilotRuntime
    from firmware.rpi3b.web_hud import create_server
else:
    from .runtime import CoPilotRuntime
    from .web_hud import create_server


def main() -> None:
    parser = argparse.ArgumentParser(description="CoPilot Brake (ВП-1) RPi 3B runner + Web HUD")
    parser.add_argument("--host", default="0.0.0.0", help="Bind host (default 0.0.0.0 for Wi-Fi access)")
    parser.add_argument("--port", type=int, default=8080, help="HTTP port (default 8080)")
    parser.add_argument("--hz", type=float, default=20.0, help="Control loop frequency in Hz")
    args = parser.parse_args()

    runtime = CoPilotRuntime(env="BENCH_MOCK", loop_hz=args.hz)
    runtime.start()
    server = create_server(runtime, host=args.host, port=args.port)
    print(f"[CoPilot Brake] Web HUD running at http://{args.host}:{args.port} (BENCH_MOCK mode)")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[CoPilot Brake] Stopping...")
    finally:
        server.server_close()
        runtime.stop()


if __name__ == "__main__":
    main()
