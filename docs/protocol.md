# Протокол обмена «Второй пилот» (ВП-1 / CoPilot Brake)

Единый контракт обмена сообщениями между:
1. **Контуром восприятия** (сенсоры препятствий и состояния водителя, опционально Raspberry Pi с камерой и радаром HLK-LD2450),
2. **Контуром принятия решения** (логика TTC и state machine на **Raspberry Pi 3B**; в SIL — Python на ПК),
3. **Исполнительным контуром** (драйвер BTS7960, актуатор 12 В, сигнализация) и DSSAD-style логгером.

---

## 1. Физический и канальный уровень

| Канал | Интерфейс (Raspberry Pi 3B) | Параметры | Назначение |
|---|---|---|---|
| LiDAR (TF-Luna / TFmini-S) | UART (`/dev/serial0` или USB-TTL) | 115200 бод, 8N1, 100 Гц | Дистанция до препятствия, сигнал strength/quality |
| Радар 24 ГГц (HLK-LD2450, Вар. B) | UART (USB-TTL адаптер) | 256000 бод, 8N1 | Дальность, относительная скорость, угол целей |
| GPS (NEO-6M / M8N) | UART (USB-TTL адаптер или soft-UART) | 9600 бод (настройка 38400), NMEA | Скорость авто, координаты, UTC-время для логов |
| RPi 3B ↔ PC (HIL/SIL телеметрия) | USB / Wi-Fi (TCP/UDP) или UART | 115200–921600 бод, 8N1 | JSON-framed пакеты с CRC-16/CCITT и `\n` |
| MAX30102 / MPU-6050 / OLED / **ADS1115** | I2C1 (`GPIO2/3`) | 400 кГц (3.3 В) | Пульс, IMU, индикация, **чтение аналоговых каналов** (`MQ-3 AO`, ток `BTS7960`) |
| HC-SR04 (×2) | GPIO Trig/Echo (`pigpio`) | Через делитель 5 В → 3.3 В | Резервный ближний контур |
| TTP223 (×2), E-Stop, Cancel, Gas, Endstops | GPIO Interrupt | 3.3 В, подтяжка pull-up/pull-down | Безопасность и приоритет человека |
| HX711 | GPIO DOUT/SCK | 3.3 В питание | Усилие на педали тормоза («нога водителя») |

---

## 2. Формат кадра (JSON-framed + CRC-16)

Для читаемости на этапе прототипа, отладки и HIL-логирования используется текстовый кадр **NDJSON** с обязательной контрольной суммой **CRC-16/CCITT-FALSE**:

```text
$<JSON_PAYLOAD>*<CRC16_HEX>\r\n
```

- **Полином CRC-16/CCITT-FALSE:** `0x1021`, начальное значение `0xFFFF`, без отражения, XORout `0x0000`.
- Расчёт CRC выполняется по всем байтам `<JSON_PAYLOAD>` (между `$` и `*`, не включая их).
- Максимальная длина кадра: **512 байт**. Кадры с неверным CRC, невалидным JSON или устаревшим `seq` **отбрасываются** со счётчиком ошибок `rx_crc_err`.

### Пример кадра

```text
${"v":1,"env":"SIL","type":"SENSOR","seq":42,"ts_ms":12400,"src":"rpi3b","data":{"dist_m":6.4,"rel_speed_mps":5.5,"lidar_ok":true,"us_dist_m":null,"ego_speed_mps":5.5,"quality":0.95}}*A1B2
```

---

## 3. Типы сообщений (`type`)

### 3.1. `SENSOR` (perception → decision, 20–50 Гц)

| Поле | Тип | Описание |
|---|---|---|
| `dist_m` | `float \| null` | Дистанция основного канала (м). `null` / `NaN` = невалидно |
| `rel_speed_mps` | `float \| null` | Скорость сближения (м/с, положительная = сближение) |
| `quality` | `float` [0..1] | Достоверность измерения (strength LiDAR / confidence CV) |
| `lidar_ok` | `bool` | Состояние основного LiDAR |
| `us_dist_m` | `float \| null` | Резервная дистанция HC-SR04 (м) |
| `radar_dist_m` | `float \| null` | Вариант B: дистанция HLK-LD2450 (м) |
| `radar_rel_speed_mps` | `float \| null` | Вариант B: доплеровская скорость сближения (м/с) |
| `vision_confirmed` | `bool \| null` | Вариант B: подтверждение цели камерой (RPi CV) |
| `ego_speed_mps` | `float \| null` | Собственная скорость авто (GPS / датчик Холла) |

### 3.2. `DRIVER` (driver monitoring → decision, 10–20 Гц)

| Поле | Тип | Описание |
|---|---|---|
| `alcohol_raw` | `float` | Нормализованное показание MQ-3 (ppm / отн. ед.) |
| `alcohol_above_thresh` | `bool` | Флаг превышения калиброванного порога паров алкоголя |
| `heart_rate_bpm` | `float \| null` | Пульс MAX30102 (уд/мин). В норме: `35..160` |
| `hands_on_wheel` | `bool` | Касание руля (TTP223) |
| `steering_active` | `bool` | Наличие коррекций руля |
| `imu_accel_g` | `float` | Модуль продольного/бокового ускорения (g) |
| `zigzag_detected` | `bool` | Признак зигзагообразных коррекций |
| `cancel_button` | `bool` | Нажата кнопка отмены |
| `gas_pressed` | `bool` | Нажата педаль газа |
| `estop_active` | `bool` | Активирована физическая кнопка E-Stop |
| `driver_pedal_force_n` | `float` | Усилие водителя на педали по тензодатчику HX711 (Н) |

### 3.3. `DECISION` (decision → actuator / logger, 20–50 Гц)

| Поле | Тип | Описание |
|---|---|---|
| `state` | `string` | `POST`, `FAULT`, `PARKED_LOCKED`, `STANDBY`, `WARNING`, `BRAKE_LEVEL_2`, `BRAKE_LEVEL_3`, `OVERRIDE_COOLDOWN` |
| `trigger` | `string` | `NONE`, `OBSTACLE_TTC`, `ALCOHOL_INACTIVE`, `MEDICAL_PULSE`, `DROWSINESS`, `AGGRESSIVE_DRIVING`, `DRIVER_OVERRIDE`, `ESTOP`, `SENSOR_FAULT`, `PARKED` |
| `ttc_s` | `float \| null` | Рассчитанное время до столкновения (с) |
| `brake_level` | `int` | `0` = нет, `1` = только предупреждение, `2` = дозированное (~40–50 %), `3` = экстренное (100 %) |
| `target_pwm` | `int` [0..255] | Целевое ШИМ-задание драйвера BTS7960 |
| `warning_active` | `bool` | Включить зуммер и предупреждающий LED |
| `fault_code` | `string \| null` | Код неисправности при `state == FAULT` |

### 3.4. `ACTUATOR_FB` (actuator → decision / logger, 50 Гц)

| Поле | Тип | Описание |
|---|---|---|
| `current_a` | `float` | Ток драйвера BTS7960 (А) |
| `endstop_home` | `bool` | Концевик исходного положения (актуатор втянут) |
| `endstop_max` | `bool` | Концевик максимального хода |
| `driver_power_ok` | `bool` | Наличие питания 12 В после кнопки E-Stop |

### 3.5. `EVENT_LOG` (DSSAD-style журнал событий)

Записывается при каждом переходе состояния, срабатывании триггера, отмене водителем, предупреждении об агрессивной езде или ошибке датчика:

```json
{
  "ts_ms": 12450,
  "env": "SIL",
  "prev_state": "WARNING",
  "new_state": "BRAKE_LEVEL_2",
  "trigger": "OBSTACLE_TTC",
  "ttc_s": 1.15,
  "ego_speed_mps": 5.5,
  "dist_m": 6.3,
  "driver_override": false,
  "note": "Warning lead time >= 0.4s satisfied"
}
```

---

## 4. Таймауты и сторожевой таймер (Watchdog)

- **Watchdog цикла принятия решения:** `200 мс` — при отсутствии обновления датчиков/команд привод переводится в `brake_level = 0`, `EN = LOW`.
- **Таймаут основного LiDAR:** `100 мс` (при штатной частоте 100 Гц = 10 пропущенных пакетов).
- **Таймаут камеры/радара (Вариант B):** `300 мс` — основной контур на Raspberry Pi 3B не падает, а переходит в деградированный режим или `FAULT` в зависимости от конфигурации.
- **Максимальная задержка отмены (FR-4):** `<= 150 мс` от фронта `estop_active` / `cancel_button` / `gas_pressed` / превышения `driver_pedal_force_n` до снятия команды привода.

---

## 5. Опциональный переход на CAN (серийный/автомобильный задел)

При переходе на CAN 2.0B (500 кбит/с) используются следующие базовые ID:
- `0x100` — `EST_STOP / OVERRIDE` (наивысший приоритет арбитража)
- `0x110` — `DECISION / BRAKE_CMD`
- `0x120` — `ACTUATOR_FB`
- `0x200` — `OBSTACLE_PRIMARY` (LiDAR/радар)
- `0x210` — `DRIVER_STATE`
- `0x300` — `DIAG_POST / FAULT`
