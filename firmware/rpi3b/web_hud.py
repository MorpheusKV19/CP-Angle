"""Zero-dependency Wi-Fi Web HUD for CoPilot Brake (ВП-1) on Raspberry Pi 3B / PC.

Replaces the 0.96" OLED on MVP with a live phone/browser dashboard using only Python stdlib.
WARNING: BENCH/SIL DEMO ONLY — not certified for public roads.
"""

from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from typing import Any, Dict

from .runtime import CoPilotRuntime

HTML_PAGE = """<!doctype html>
<html lang="ru">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Второй пилот — HUD</title>
<style>
  :root { --bg:#0f1216; --card:#181d24; --text:#eef2f7; --muted:#9aa5b1; --ok:#22c55e; --warn:#f59e0b; --danger:#ef4444; --accent:#38bdf8; }
  * { box-sizing:border-box; font-family:system-ui,-apple-system,sans-serif; }
  body { margin:0; background:var(--bg); color:var(--text); padding:14px; max-width:960px; margin-inline:auto; }
  .banner { background:#2b1d12; border:1px solid #f59e0b66; color:#fcd34d; padding:8px 12px; border-radius:10px; font-size:13px; margin-bottom:12px; }
  .grid { display:grid; grid-template-columns:repeat(auto-fit,minmax(220px,1fr)); gap:12px; margin-bottom:12px; }
  .card { background:var(--card); border:1px solid #26303d; border-radius:14px; padding:14px; }
  .label { color:var(--muted); font-size:12px; text-transform:uppercase; letter-spacing:.05em; }
  .big { font-size:36px; font-weight:700; margin-top:4px; }
  .badge { display:inline-block; padding:6px 12px; border-radius:999px; font-weight:700; font-size:14px; background:#26303d; margin-top:6px; }
  .badge.STANDBY { background:#14532d; color:#86efac; }
  .badge.WARNING { background:#78350f; color:#fcd34d; }
  .badge.BRAKE_LEVEL_2, .badge.BRAKE_LEVEL_3, .badge.FAULT { background:#7f1d1d; color:#fca5a5; }
  .badge.OVERRIDE_COOLDOWN { background:#1e3a8a; color:#93c5fd; }
  .bar { height:14px; background:#0b0e12; border-radius:8px; overflow:hidden; margin-top:8px; border:1px solid #26303d; }
  .bar > div { height:100%; background:linear-gradient(90deg,var(--warn),var(--danger)); width:0%; transition:width .1s; }
  .btns { display:flex; gap:10px; flex-wrap:wrap; margin-bottom:12px; }
  button { cursor:pointer; border:none; border-radius:12px; padding:12px 18px; font-weight:700; font-size:15px; }
  .estop { background:var(--danger); color:white; flex:1; min-width:160px; }
  .cancel { background:#334155; color:white; flex:1; min-width:160px; }
  .controls { display:grid; grid-template-columns:repeat(auto-fit,minmax(210px,1fr)); gap:10px; }
  .ctrl label { display:flex; justify-content:space-between; font-size:13px; color:var(--muted); margin-bottom:4px; }
  input[type=range] { width:100%; }
  .toggle { display:flex; align-items:center; gap:8px; font-size:14px; padding:4px 0; }
  table { width:100%; border-collapse:collapse; font-size:12px; }
  th, td { text-align:left; padding:6px; border-bottom:1px solid #26303d; }
  th { color:var(--muted); }
</style>
</head>
<body>
  <div class="banner"><b>DEMO / BENCH_MOCK:</b> Это интерфейс стенда и прототипа на Raspberry Pi 3B. Не является допуском к дорогам общего пользования.</div>

  <div class="btns">
    <button class="estop" id="estopBtn" onclick="toggleEstop()">E-STOP (РАЗРЫВ)</button>
    <button class="cancel" onclick="sendReset()">СБРОС E-STOP / ОТМЕНА</button>
  </div>

  <div class="grid">
    <div class="card">
      <div class="label">Состояние</div>
      <div class="badge" id="state">—</div>
      <div style="margin-top:8px;color:var(--muted);font-size:13px">Триггер: <b id="trigger" style="color:var(--text)">—</b></div>
    </div>
    <div class="card">
      <div class="label">TTC (время до столкновения)</div>
      <div class="big" id="ttc">— s</div>
      <div style="color:var(--muted);font-size:13px">Дист: <b id="dist">—</b> м · Скорость: <b id="spd">—</b> км/ч</div>
    </div>
    <div class="card">
      <div class="label">Усилие привода (PWM)</div>
      <div class="big" id="pwm">0 / 255</div>
      <div class="bar"><div id="pwmBar"></div></div>
      <div style="margin-top:6px;font-size:12px;color:var(--muted)">LED: <b id="led">OFF</b> · Зуммер: <b id="buz">OFF</b></div>
    </div>
  </div>

  <div class="card" style="margin-bottom:12px">
    <div class="label" style="margin-bottom:8px">Стенд / Имитация датчиков</div>
    <div class="controls">
      <div class="ctrl"><label><span>Дистанция (м)</span><b id="vDist">15.0</b></label><input id="sDist" type="range" min="0.2" max="30" step="0.1" value="15" oninput="pushInputs()"></div>
      <div class="ctrl"><label><span>Скорость (км/ч)</span><b id="vSpd">20</b></label><input id="sSpd" type="range" min="0" max="35" step="1" value="20" oninput="pushInputs()"></div>
      <div class="ctrl"><label><span>Пульс (уд/мин)</span><b id="vHr">75</b></label><input id="sHr" type="range" min="20" max="200" step="1" value="75" oninput="pushInputs()"></div>
      <div class="ctrl"><label><span>Ускорение IMU (g)</span><b id="vImu">0.05</b></label><input id="sImu" type="range" min="0" max="1.0" step="0.05" value="0.05" oninput="pushInputs()"></div>
      <div class="ctrl"><label><span>Усилие педали HX711 (Н)</span><b id="vForce">0</b></label><input id="sForce" type="range" min="0" max="100" step="1" value="0" oninput="pushInputs()"></div>
      <div>
        <label class="toggle"><input id="cHands" type="checkbox" checked onchange="pushInputs()"> Руки на руле (TTP223)</label>
        <label class="toggle"><input id="cAlc" type="checkbox" onchange="pushInputs()"> Пары алкоголя (MQ-3)</label>
        <label class="toggle"><input id="cGas" type="checkbox" onchange="pushInputs()"> Педаль газа нажата</label>
        <label class="toggle"><input id="cLidar" type="checkbox" checked onchange="pushInputs()"> LiDAR исправен</label>
      </div>
    </div>
  </div>

  <div class="card">
    <div class="label" style="margin-bottom:6px">DSSAD-журнал событий (последние 20)</div>
    <table>
      <thead><tr><th>ts (мс)</th><th>Переход</th><th>Триггер</th><th>TTC</th><th>Примечание</th></tr></thead>
      <tbody id="logBody"></tbody>
    </table>
  </div>

<script>
let estopOn = false;
async function post(url, body) {
  await fetch(url, {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(body)});
}
async function toggleEstop() {
  estopOn = !estopOn;
  await post('/api/estop', {active: estopOn});
}
async function sendReset() {
  estopOn = false;
  document.getElementById('cGas').checked = false;
  document.getElementById('sForce').value = 0;
  await post('/api/estop', {active: false});
  await pushInputs();
}
async function pushInputs() {
  const payload = {
    dist_m: parseFloat(sDist.value),
    ego_speed_kmh: parseFloat(sSpd.value),
    heart_rate_bpm: parseFloat(sHr.value),
    imu_accel_g: parseFloat(sImu.value),
    driver_pedal_force_n: parseFloat(sForce.value),
    hands_on_wheel: cHands.checked,
    steering_active: cHands.checked,
    alcohol_above_thresh: cAlc.checked,
    gas_pressed: cGas.checked,
    lidar_ok: cLidar.checked,
  };
  vDist.textContent = payload.dist_m.toFixed(1);
  vSpd.textContent = payload.ego_speed_kmh.toFixed(0);
  vHr.textContent = payload.heart_rate_bpm.toFixed(0);
  vImu.textContent = payload.imu_accel_g.toFixed(2);
  vForce.textContent = payload.driver_pedal_force_n.toFixed(0);
  await post('/api/inputs', payload);
}
async function poll() {
  try {
    const r = await fetch('/api/state');
    const d = await r.json();
    const st = document.getElementById('state');
    st.textContent = d.state + (d.fault_code ? ' ('+d.fault_code+')' : '');
    st.className = 'badge ' + d.state;
    trigger.textContent = d.trigger;
    ttc.textContent = d.ttc_s === null ? '— s' : d.ttc_s.toFixed(2) + ' s';
    dist.textContent = d.dist_m === null ? '—' : d.dist_m.toFixed(1);
    spd.textContent = d.ego_speed_kmh === null ? '—' : d.ego_speed_kmh.toFixed(1);
    pwm.textContent = d.target_pwm + ' / 255';
    pwmBar.style.width = Math.round((d.target_pwm / 255) * 100) + '%';
    led.textContent = d.actuator.warning_led ? 'ON' : 'OFF';
    buz.textContent = d.actuator.buzzer ? 'ON' : 'OFF';
    estopBtn.textContent = d.inputs.estop_active ? 'E-STOP АКТИВЕН!' : 'E-STOP (РАЗРЫВ)';
    logBody.innerHTML = d.events.map(e =>
      `<tr><td>${e.ts_ms}</td><td>${e.prev_state} → ${e.new_state}</td><td>${e.trigger}</td><td>${e.ttc_s ?? '—'}</td><td>${e.note}</td></tr>`
    ).join('');
  } catch (e) {}
}
setInterval(poll, 150);
poll();
</script>
</body>
</html>
"""


def make_handler(runtime: CoPilotRuntime):
    class HudHandler(BaseHTTPRequestHandler):
        def _send_json(self, code: int, obj: Dict[str, Any]) -> None:
            raw = json.dumps(obj, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def _read_json(self) -> Dict[str, Any]:
            length = int(self.headers.get("Content-Length", "0") or 0)
            if length <= 0:
                return {}
            body = self.rfile.read(length)
            return json.loads(body.decode("utf-8"))

        def do_GET(self) -> None:  # noqa: N802
            if self.path in ("/", "/index.html"):
                raw = HTML_PAGE.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)
                return
            if self.path == "/api/state":
                self._send_json(200, runtime.snapshot())
                return
            self._send_json(404, {"error": "NOT_FOUND"})

        def do_POST(self) -> None:  # noqa: N802
            try:
                data = self._read_json()
            except Exception:
                self._send_json(400, {"error": "INVALID_JSON"})
                return
            if self.path == "/api/inputs":
                self._send_json(200, runtime.update_mock_inputs(data))
                return
            if self.path == "/api/estop":
                self._send_json(200, runtime.trigger_estop(bool(data.get("active", True))))
                return
            self._send_json(404, {"error": "NOT_FOUND"})

        def log_message(self, format: str, *args: Any) -> None:  # quiet stdout
            return

    return HudHandler


def create_server(runtime: CoPilotRuntime, host: str = "0.0.0.0", port: int = 8080) -> ThreadingHTTPServer:
    return ThreadingHTTPServer((host, port), make_handler(runtime))
