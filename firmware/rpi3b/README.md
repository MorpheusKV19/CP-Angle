# firmware/rpi3b

Каталог для основного контроллера прототипа на **Raspberry Pi 3B** (работает и на ПК в режиме `BENCH_MOCK` без железа):
- `adapters.py` — подключаемые адаптеры входов и выходов (`MockInputAdapter`, `VirtualActuatorAdapter`, интерфейсы под будущие `HC-SR04`, `TF-Luna`, `servo/BTS7960`).
- `runtime.py` — единый цикл управления `CoPilotRuntime`, напрямую переиспользующий [sim/python_ttc/state_machine.py](../../sim/python_ttc/state_machine.py).
- `web_hud.py` — встроенная **Wi-Fi веб-панель** (замена OLED 0.96", только стандартная библиотека Python): TTC, PWM, LED/зуммер, E-Stop, ползунки имитации датчиков и живой DSSAD-журнал.
- `main.py` — точка входа.

## Запуск (на ПК или Raspberry Pi 3B)

```powershell
python -m firmware.rpi3b.main --port 8080
```

Открыть в браузере или с телефона (в той же Wi-Fi сети): `http://localhost:8080` или `http://<IP-Raspberry-Pi>:8080`.
