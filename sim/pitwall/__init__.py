"""Pit wall: live telemetry from the car (MoTeC -> CAN -> ESP32 -> laptop).

channels   - the shared channel catalog (ids, units, where each value comes from)
protocol   - versioned binary telemetry frames + serial framing (COBS)
motec      - MoTeC CSV export reader and unit normalization
mock_esp32 - stands in for the ESP32: replays a real MoTeC log and runs the C supervisor
receiver   - laptop side: transports (mock / USB serial / UDP), live state, alerts, recorder
"""
