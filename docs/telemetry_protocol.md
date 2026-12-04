# Telemetry protocol v1 (ESP32 → laptop)

The ESP32 reads the MoTeC CAN stream, runs the active aero supervisor, and sends **telemetry frames** to the
pit-wall laptop. The same frames travel over any link: USB serial now, Wi-Fi UDP next (decision kr27-01TLM-dec).
Reference implementation: `sim/pitwall/protocol.py`. The ESP32 firmware must match it byte for byte, and
`tests/test_pitwall.py` holds the test vectors.

## Frame

Little-endian.

| Field | Type | Meaning |
|---|---|---|
| magic | 2 bytes | `"KR"` |
| version | u8 | `1` |
| flags | u8 | bit 0 `SIMULATED`: produced by the mock, not the car |
| seq | u16 | +1 per frame, wraps. Gaps = lost frames |
| boot_id | u16 | random per ESP32 power-up. A change = the board restarted |
| t_ms | u32 | ESP32 monotonic milliseconds |
| count | u8 | number of entries (max 255) |
| entries | count × 6 bytes | `id u8`, `status u8`, `value float32` |
| crc | u16 | CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over all bytes above. Check value of `"123456789"` = `0x29B1` |

**Status byte:** 0 OK, 1 NOT_RECEIVED, 2 STALE, 3 INVALID, 4 NO_SENSOR. A missing or bad value is sent as NaN with
a non-OK status, never as a fake zero.

**Channel ids** come from the catalog in `sim/pitwall/channels.py` (one row per channel: unit, rate, MoTeC source,
and whether it's live on the car). Ids are part of the wire format: add new ids, never renumber or reuse one.
Canonical units: km/h, °C, kPa, rpm, %, g, deg, deg/s, V, mm, lambda.

## Rates and size

Each 20 ms frame carries the channels that are due: 50 Hz (driver inputs, g, wheel speed, DRS), 10 Hz (temperatures,
GPS, lambda aim), 2 Hz (slow and NO_SENSOR channels). Measured on the real Lot D replay: 315–519 bytes per frame,
about 17 kB/s on average.

- **USB serial:** each frame is COBS-encoded and followed by one `0x00` byte. Use ≥ 460800 baud (default 921600)
  or the ESP32-S3's native USB-CDC. **115200 baud is too slow.**
- **UDP:** one frame per datagram, no COBS. The laptop listens on port 5005 by default, on all interfaces.

GPS latitude/longitude are float32: about 0.2 m / 0.8 m resolution, which is fine for the map. If centimetre
positions are ever needed, add a separate higher-precision channel rather than changing these ids.

## Laptop behavior

- A link is **STALE** after 0.5 s without a frame and **LOST** after 2 s. Each counts as an alert.
- Loss % comes from sequence gaps over the last 5 s. Corrupt frames (CRC/COBS failures) are counted, never displayed.
- Alarm thresholds are evaluated per received frame (debounce follows the data, not the screen refresh).
- Recording writes one CSV row per frame. It starts with the Apex Delta canonical columns (`Time_s, Distance_m,
  Speed_kmh, …`), so recordings load in Apex Delta, then adds every other catalog channel.
  `Brake_pressure_psi` is rear brake pressure. `Distance_m` is integrated from front-left wheel speed.
  Rear heave keeps the logged sign.

## Mock ESP32

`sim/pitwall/mock_esp32.py` is a stand-in for the firmware. It replays a real MoTeC export from
`car_data/motec_logged/raw_exports/`, or a synthetic lap if `car_data/` is missing, through the real C supervisor
and actuator plant. It sets `SIMULATED`. It also lets the pit wall inject link, CAN, engine and DRS faults.
Steering and yaw rate are **estimates** (bicycle model from lateral g and speed). No such sensors exist on the
car yet.

`python scripts/mock_esp32.py --udp 127.0.0.1:5005` (or `--serial PORT`) runs the same mock outside the dashboard,
to exercise the real UDP/serial receive path.

## DRS zone channels (kr27-01ZONE-dec)

| id | key | meaning |
|---|---|---|
| 111 | `drs_zone_status` | 0 zones off · 1 active · 2 fallback, no position · 3 fallback, position stale |
| 144 | `drs_in_zone` | the position is inside a DRS zone |
| 145 | `drs_ld_via_zone` | the current DRS-open period was opened inside a zone |
| 146 | `drs_position_m` | distance along the lap from the position estimate (`INVALID` when lost) |

The zone map itself is not sent per frame. The pit wall gets it from the mock ESP32's description; a real board
would send it once per session.
