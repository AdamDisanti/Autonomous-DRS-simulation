"""Pit wall: telemetry protocol, MoTeC reader, mock ESP32, receiver, alarms, recorder."""
import csv
import json
import math
import random
import socket
from pathlib import Path

import pytest

from pitwall import protocol as P
from pitwall.channels import BY_KEY, CATALOG, NO_SENSOR, OK, STALE
from pitwall.mock_esp32 import MockEsp32, MotecReplay, SyntheticLap, estimate_steering_yaw
from pitwall.motec import MotecLog, inventory
from pitwall.receiver import AlarmMonitor, LiveTelemetry, LoopbackLink, SerialLink, SessionRecorder, UdpLink
from pitwall.service import CAR_DATA, PitWallService

REAL_LOGS = sorted((CAR_DATA / "motec_logged" / "raw_exports").glob("*.csv"))
needs_car_data = pytest.mark.skipif(not REAL_LOGS, reason="car_data/ MoTeC export not present (it is not in git)")


def run_mock(mock, ms, link=None, live=None, t0=0.0):
    """Tick the mock for `ms` and feed a receiver; returns (link, live, now)."""
    link = link or LoopbackLink()
    live = live or LiveTelemetry(mock.config.get("pitwall_alarms"))
    now = t0
    for k in range(ms // 5):
        for data in mock.tick():
            link.write(data)
        now += 0.005
        if k % 4 == 3:
            live.ingest(link.read_frames(), now)
    return link, live, now


# ------------------------------------------------------------------ protocol
def test_frame_roundtrip_and_flags():
    f = P.Frame(seq=65535, boot_id=0xBEEF, t_ms=123456789, entries=[(1, OK, 42.5), (7, NO_SENSOR, math.nan)],
                flags=P.FLAG_SIMULATED)
    g = P.decode(P.encode(f))
    assert (g.seq, g.boot_id, g.t_ms, g.simulated) == (65535, 0xBEEF, 123456789, True)
    assert g.entries[0] == (1, OK, 42.5)
    assert g.entries[1][1] == NO_SENSOR and math.isnan(g.entries[1][2])


def test_crc_catches_every_single_byte_corruption():
    data = P.encode(P.Frame(1, 2, 3, [(i, OK, i * 1.5) for i in range(1, 30)]))
    assert P.crc16(b"123456789") == 0x29B1  # CRC-16/CCITT-FALSE check value
    for k in range(len(data)):
        bad = data[:k] + bytes([data[k] ^ 0x01]) + data[k + 1:]
        with pytest.raises(P.FrameError):
            P.decode(bad)


@pytest.mark.parametrize("payload", [b"", b"\x00", b"\x00\x00", b"abc", bytes(range(256)) * 3, b"\x11" * 254,
                                     b"\x11" * 255, b"\x11" * 253 + b"\x00"])
def test_cobs_roundtrip(payload):
    enc = P.cobs_encode(payload)
    assert 0 not in enc
    assert P.cobs_decode(enc) == payload


def test_stream_decoder_handles_split_reads_and_garbage():
    frames = [P.Frame(i, 9, i * 20, [(3, OK, float(i))]) for i in range(20)]
    stream = b"\x07\x13garbage\x00" + b"".join(P.stream_encode(f) for f in frames)
    dec, got = P.StreamDecoder(), []
    rng = random.Random(1)
    i = 0
    while i < len(stream):
        n = rng.randint(1, 40)
        got += dec.feed(stream[i:i + n])
        i += n
    assert [f.seq for f in got] == list(range(20))
    assert dec.errors == 1  # the garbage chunk


def test_full_frame_fits_and_ids_are_stable():
    assert len(P.encode(P.Frame(0, 0, 0, [(c.id, OK, 1.0) for c in CATALOG]))) <= P.MAX_FRAME
    # ids are part of the wire format; these must never change
    assert (BY_KEY["speed_kmh"].id, BY_KEY["rpm"].id, BY_KEY["coolant_temp_c"].id, BY_KEY["drs_state"].id) == (1, 3, 30, 100)


# ------------------------------------------------------------------ MoTeC reader
def write_export(path: Path, rows: list[list]) -> Path:
    header = ["Time", "Wheel Speed FL", "Coolant Temperature", "Engine Oil Pressure", "Wheel Speed FR",
              "Ambient Temperature", "Trim B1", "Trim B2"]
    units = ["s", "mph", "F", "psi", "km/h", "C", "%", "%"]
    with open(path, "w", newline="") as f:
        w = csv.writer(f, quoting=csv.QUOTE_ALL)
        w.writerow(["Format", "MoTeC CSV File", "", "", "Workbook", ""])
        w.writerow(["Venue", "Test Lot", "", "", "Vehicle Desc", "FSAE"])
        w.writerow([])
        w.writerow(header)
        w.writerow(units)
        w.writerow([])
        w.writerows(rows)
    return path


def test_motec_units_are_converted_from_the_units_row(tmp_path):
    rows = [[f"{t * 0.1:.3f}", 10 * t, 212, 50, 0, 255 if t != 5 else 300, t % 3, t % 3] for t in range(30)]
    log = MotecLog.load(write_export(tmp_path / "x.csv", rows))
    assert log.meta["Venue"] == "Test Lot"
    assert log.canonical("speed_kmh")[3] == pytest.approx(30 * 1.609344)
    assert log.canonical("coolant_temp_c")[0] == pytest.approx(100.0)
    assert log.canonical("oil_pressure_kpa")[0] == pytest.approx(50 * 6.894757)
    inv = {r["motec_channel"]: r for r in inventory(log)}
    assert inv["Wheel Speed FL"]["status"] == "LIVE"
    assert inv["Wheel Speed FR"]["status"] == "CONSTANT"
    assert inv["Ambient Temperature"]["status"] == "PLACEHOLDER"
    assert inv["Trim B1"]["status"] == "SUSPECT" and "Trim B2" in inv["Trim B1"]["note"]


def test_not_a_motec_export_is_rejected(tmp_path):
    p = tmp_path / "bad.csv"
    p.write_text("a,b\n1,2\n")
    with pytest.raises(ValueError):
        MotecLog.load(p)


# ------------------------------------------------------------------ mock ESP32
def test_mock_frames_rates_and_statuses(cfg):
    mock = MockEsp32(cfg, SyntheticLap())
    frames = []
    for _ in range(400):  # 2 s
        frames += [P.decode(d) for d in mock.tick()]
    assert len(frames) == 100 and all(f.simulated for f in frames)
    count = {}
    for f in frames:
        for cid, st, _v in f.entries:
            count[cid] = count.get(cid, 0) + 1
    assert count[BY_KEY["speed_kmh"].id] == 100          # 50 Hz
    assert count[BY_KEY["coolant_temp_c"].id] == 20      # 10 Hz
    assert count[BY_KEY["gps_sats"].id] == 4             # 2 Hz
    assert count[BY_KEY["tire_temp_fl"].id] == 4         # no sensor: announced at 2 Hz
    last = {cid: (st, v) for f in frames for cid, st, v in f.entries}
    assert last[BY_KEY["tire_temp_fl"].id][0] == NO_SENSOR
    assert last[BY_KEY["oil_temp_c"].id][0] == NO_SENSOR   # dead on the car
    assert last[BY_KEY["drs_state"].id][0] == OK
    assert [f.seq for f in frames] == list(range(100))


def test_steering_and_yaw_estimates():
    sw, yaw = estimate_steering_yaw(54.0, 1.0)            # 15 m/s, 1 g
    assert yaw == pytest.approx(math.degrees(9.80665 / 15.0))
    assert sw == pytest.approx(math.degrees(9.80665 * 1.5748 / 225.0) * 4.62)
    assert estimate_steering_yaw(5.0, 1.0) == (0.0, 0.0)  # too slow to estimate
    assert estimate_steering_yaw(30.0, 3.0)[0] == 130.0   # clamped at steering lock


def test_receiver_detects_loss_corruption_and_restart(cfg):
    mock = MockEsp32(cfg, SyntheticLap(), seed=3)
    mock.injections["packet_loss"] = True
    mock.injections["corrupt_bytes"] = True
    link, live, now = run_mock(mock, 5000)
    assert live.lost > 0 and link.errors > 0
    assert 5 < live.link_status(now)["loss_pct"] < 40
    assert any(a["key"] == "link" for a in live.alerts(now))
    mock.injections.update(packet_loss=False, corrupt_bytes=False)
    mock.reboot()
    run_mock(mock, 200, link, live, now)
    assert live.restarts == 1


def test_link_down_raises_link_lost(cfg):
    mock = MockEsp32(cfg, SyntheticLap())
    link, live, now = run_mock(mock, 1000)
    mock.injections["link_down"] = True
    link, live, now = run_mock(mock, 3000, link, live, now)
    assert live.link_status(now)["state"] == "lost"
    assert live.alerts(now)[0]["level"] == "alarm" and live.alerts(now)[0]["key"] == "link"


def test_motec_can_silence_goes_stale_and_drs_falls_back(cfg):
    mock = MockEsp32(cfg, SyntheticLap())
    link, live, now = run_mock(mock, 3000)
    mock.injections["motec_can_silent"] = True
    link, live, now = run_mock(mock, 1000, link, live, now)
    assert live.latest[BY_KEY["rpm"].id][1] == STALE
    assert live.drs()["state"] == "COMMANDED_FALLBACK" and live.drs()["reason"] == "CAN_BUS_SILENT"
    assert any("stale" in a["text"] for a in live.alerts(now))


def test_drs_inhibit_switch_reaches_the_pit_wall(cfg):
    mock = MockEsp32(cfg, SyntheticLap())
    link, live, now = run_mock(mock, 2000)
    mock.injections["manual_inhibit"] = True
    link, live, now = run_mock(mock, 200, link, live, now)
    d = live.drs()
    assert d["state"] == "INHIBITED" and d["manual_inhibit"]
    assert len(d["channels"]) == 3


# ------------------------------------------------------------------ alarms
def test_alarm_gating_debounce_and_levels():
    mon = AlarmMonitor({"oil_pressure_kpa": {"low_warn": 70, "low_alarm": 35, "min_rpm": 3000, "debounce_ms": 500}})
    oil, rpm = BY_KEY["oil_pressure_kpa"].id, BY_KEY["rpm"].id
    latest = {oil: (20.0, OK, 0, 0.0), rpm: (2000.0, OK, 0, 0.0)}
    assert mon.check(latest, 0.0) == [] and mon.check(latest, 1.0) == []  # gated: engine below 3000 rpm
    latest[rpm] = (8000.0, OK, 0, 0.0)
    assert mon.check(latest, 2.0) == []                                    # debouncing
    assert mon.check(latest, 2.6)[0]["level"] == "alarm"
    latest[oil] = (60.0, OK, 0, 0.0)
    assert mon.check(latest, 2.7) == []                                    # level changed: debounce restarts
    assert mon.check(latest, 3.3)[0]["level"] == "warn"


def test_real_config_raises_no_threshold_alarms():
    real = json.loads((CAR_DATA.parent / "config" / "controls_thresholds.json").read_text())
    mon = AlarmMonitor(real["pitwall_alarms"])
    latest = {BY_KEY[k].id: (v, OK, 0, 0.0) for k, v in
              (("coolant_temp_c", 150.0), ("oil_pressure_kpa", 0.0), ("rpm", 12000.0), ("lambda", 1.5))}
    assert mon.check(latest, 0.0) == [] and mon.check(latest, 10.0) == []


def test_injected_engine_faults_alarm(cfg):
    mock = MockEsp32(cfg, SyntheticLap())
    link, live, now = run_mock(mock, 4000)
    mock.injections["low_fuel_pressure"] = True
    link, live, now = run_mock(mock, 1500, link, live, now)
    assert any(a["key"] == "fuel_pressure_kpa" and a["level"] == "alarm" for a in live.alerts(now))


# ------------------------------------------------------------------ links + recorder
def test_serial_link_over_pyserial_loopback(cfg):
    link = SerialLink("loop://")
    mock = MockEsp32(cfg, SyntheticLap())
    sent, frames = 0, []
    for _ in range(100):
        for data in mock.tick():
            link.write(P.cobs_encode(data) + b"\x00")
            sent += 1
        frames += link.read_frames()  # loop:// buffers only 4 KB, like a real port it must be drained
    link.close()
    assert len(frames) == sent == 25 and link.errors == 0


def test_udp_link_receives_datagrams(cfg):
    link = UdpLink(0, host="127.0.0.1")
    port = link._sock.getsockname()[1]
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    mock = MockEsp32(cfg, SyntheticLap())
    for _ in range(40):
        for data in mock.tick():
            tx.sendto(data, ("127.0.0.1", port))
    tx.sendto(b"not a frame", ("127.0.0.1", port))
    tx.close()
    frames = []
    for _ in range(50):
        frames += link.read_frames()
        if len(frames) == 10:
            break
    link.close()
    assert len(frames) == 10 and link.errors == 1


def test_recorder_writes_apex_delta_columns(cfg, tmp_path):
    mock = MockEsp32(cfg, SyntheticLap())
    live = LiveTelemetry()
    live.recorder = SessionRecorder(tmp_path / "s.csv")
    run_mock(mock, 3000, live=live)
    live.recorder.close()
    rows = list(csv.DictReader(open(tmp_path / "s.csv")))
    assert list(rows[0])[:4] == ["Time_s", "Distance_m", "Speed_kmh", "Throttle_percent"]
    assert len(rows) == 150 and float(rows[-1]["Time_s"]) == pytest.approx(2.98, abs=0.03)
    assert float(rows[-1]["Distance_m"]) > 0
    assert rows[-1]["tire_temp_fl"] == ""  # no sensor: empty, never a fake zero


def test_service_snapshot_is_json_and_mock_recordings_stay_out_of_car_data(cfg, tmp_path):
    svc = PitWallService(cfg, car_data=tmp_path / "car_data", results=tmp_path / "results")
    svc.control({"record": True})
    for _ in range(5):
        svc.mock = svc._ensure_mock()
        for _ in range(40):
            for d in svc.mock.tick():
                svc.link.write(d)
        svc.live.ingest(svc.link.read_frames(), 0.0)
    snap = json.loads(json.dumps(svc.snapshot()))
    assert snap["mock"]["real_log"] is False and snap["drs"]["state"]
    svc.close()
    assert list((tmp_path / "results" / "live_sessions").glob("MOCK_*.csv"))
    assert not (tmp_path / "car_data").exists()


# ------------------------------------------------------------------ the real log
@needs_car_data
def test_real_log_replays_clean(cfg):
    src = MotecReplay(REAL_LOGS[0])
    assert src.duration_s > 100
    mock = MockEsp32(cfg, src)
    live = LiveTelemetry(cfg["pitwall_alarms"])
    link, now, levels = LoopbackLink(), 0.0, set()
    for k in range(int(src.duration_s * 200)):
        for d in mock.tick():
            link.write(d)
        now += 0.005
        if k % 4 == 3:
            live.ingest(link.read_frames(), now)
            if k % 200 == 3:
                levels |= {(a["level"], a["key"]) for a in live.alerts(now)}
    assert live.lost == 0 and link.errors == 0
    assert not [x for x in levels if x[0] != "info"], f"synthetic alarms fire on the real log: {levels}"
    assert live.drs()["latched_faults"] == []


# ------------------------------------------------------------------ DRS opening-speed slider
def test_ld_entry_speed_changes_live_and_keeps_hysteresis(cfg):
    mock = MockEsp32(cfg, SyntheticLap())
    run_mock(mock, 1000)
    state_before = mock.sim.state
    gap = cfg["ld_entry_speed_mps"] - cfg["ld_exit_speed_mps"]
    assert mock.set_ld_entry_speed(50.0)
    assert mock.sim.state == state_before  # no reboot, no reset
    assert mock.config["ld_entry_speed_mps"] == pytest.approx(50 / 3.6)
    assert mock.config["ld_exit_speed_mps"] == pytest.approx(50 / 3.6 - gap)
    assert cfg["ld_entry_speed_mps"] == 20.0  # the DRS simulator tab's config is untouched
    mock.reboot()
    assert mock.config["ld_entry_speed_mps"] == pytest.approx(50 / 3.6)  # survives an ESP32 reboot


def test_lower_opening_speed_lets_drs_open_and_never_below_it(cfg):
    mock = MockEsp32(cfg, SyntheticLap())
    mock.set_ld_entry_speed(40.0)
    mock.sim.set_vehicle(speed=12.0, throttle=1.0, brake=0, steering=0, yaw_rate=0, lat_accel=0)
    opened = []
    for _ in range(20_000 // 5):
        mock.tick()
        if mock.sim.state == "REDUCED_DRAG":
            opened.append(mock.last_values["speed_kmh"][0])
    assert opened, "DRS never opened at a 40 km/h threshold"
    assert min(opened) >= 40.0 - 10.8 - 1e-6  # never open below the exit speed


def test_service_rejects_out_of_range_opening_speed(cfg, tmp_path):
    svc = PitWallService(cfg, car_data=tmp_path / "car_data", results=tmp_path / "results")
    svc.control({"ld_entry_kmh": 5})
    assert "rejected" in svc.error
    svc.control({"ld_entry_kmh": 55})
    assert svc.error == "" and svc.mock.describe()["ld_entry_kmh"] == pytest.approx(55)
    svc.close()


def test_pause_freezes_the_view_without_a_lost_link(cfg, tmp_path, monkeypatch):
    import pitwall.service as service_mod

    clock = [1000.0]
    monkeypatch.setattr(service_mod.time, "monotonic", lambda: clock[0])
    svc = PitWallService(cfg, car_data=tmp_path / "car_data", results=tmp_path / "results")

    def run(seconds):
        for _ in range(int(seconds / 0.02)):
            clock[0] += 0.02
            svc.advance()

    svc.control({"start": True})
    run(2.0)
    assert svc.snapshot()["link"]["state"] == "live"
    svc.control({"paused": True})
    frozen = svc.snapshot()
    run(10.0)  # ten seconds paused
    snap = svc.snapshot()
    assert snap["paused"] and snap["link"]["state"] == "live"
    assert snap["mock"]["replay_t"] == frozen["mock"]["replay_t"]
    assert snap["link"]["frames"] == frozen["link"]["frames"]
    assert not any(a["key"] == "link" for a in snap["alerts"])
    svc.control({"paused": False})
    run(1.0)
    snap = svc.snapshot()
    assert not snap["paused"] and snap["link"]["state"] == "live" and snap["link"]["fps"] > 20
    assert snap["mock"]["replay_t"] == pytest.approx(frozen["mock"]["replay_t"] + 1.0, abs=0.05)
    assert not any(a["key"] == "link" for a in snap["alerts"])
    svc.close()


def test_mock_waits_for_start_and_reset_returns_to_the_beginning(cfg, tmp_path, monkeypatch):
    import pitwall.service as service_mod

    clock = [1000.0]
    monkeypatch.setattr(service_mod.time, "monotonic", lambda: clock[0])
    svc = PitWallService(cfg, car_data=tmp_path / "car_data", results=tmp_path / "results")

    def run(seconds):
        for _ in range(int(seconds / 0.02)):
            clock[0] += 0.02
            svc.advance()

    run(3.0)
    snap = svc.snapshot()
    assert not snap["started"] and snap["link"]["frames"] == 0  # opened: nothing runs yet
    svc.control({"paused": True})                               # pause before start is ignored
    assert not svc.paused
    svc.control({"ld_entry_kmh": 40})                           # threshold can be set while waiting
    svc.control({"start": True, "inject": {"manual_inhibit": True}})
    run(3.0)
    snap = svc.snapshot()
    assert snap["started"] and snap["link"]["frames"] > 100
    assert snap["mock"]["replay_t"] == pytest.approx(3.0, abs=0.05)
    boot = snap["link"]["boot_id"]

    svc.control({"reset": True})
    snap = svc.snapshot()
    assert not snap["started"] and snap["link"]["frames"] == 0 and snap["history"] == [] and snap["gps"] == []
    assert snap["mock"]["replay_t"] == 0.0
    assert snap["mock"]["ld_entry_kmh"] == pytest.approx(40)    # slider setting kept
    assert snap["mock"]["injections"]["manual_inhibit"]          # injections kept
    run(1.0)
    assert svc.snapshot()["link"]["frames"] == 0                # waits for Start again
    svc.control({"start": True})
    run(1.0)
    snap = svc.snapshot()
    assert snap["link"]["frames"] > 30 and snap["link"]["boot_id"] != boot and snap["link"]["restarts"] == 0
    assert snap["drs"]["state"] in ("WAIT_FOR_VALID_INPUTS", "INHIBITED")  # supervisor started fresh
    svc.close()


# ------------------------------------------------------------------ MATLAB lap-sim source
MATLAB_RUNS = (CAR_DATA / "matlab_simulated")
needs_matlab = pytest.mark.skipif(not list(MATLAB_RUNS.glob("*/sim_trace.csv")) and not list(MATLAB_RUNS.glob("*/demo-sim.csv")),
                                  reason="car_data/ MATLAB runs not present (they are not in git)")


@needs_matlab
def test_matlab_source_populates_every_sensor_channel():
    from pitwall.matlab_source import MatlabReplay, find_runs

    runs = find_runs(MATLAB_RUNS)
    assert (runs[0] / "tire_trace.csv").exists(), "the most complete run should be the default"
    src = MatlabReplay(runs[0])
    sensor_keys = [c.key for c in CATALOG if c.source != "esp32"]
    for t in (0.0, src.duration_s / 3, src.duration_s * 0.9):
        vals = src.sample(t)
        missing = [k for k in sensor_keys if k not in vals or vals[k][1] != OK or math.isnan(vals[k][0])]
        assert not missing, f"no value at t={t:.1f}: {missing}"
    prov = src.provenance
    assert prov["speed_kmh"] == prov["steering_deg"] == prov["wheel_speed_rr_kmh"] == "matlab"
    assert prov["tire_temp_fl"] == prov["coolant_temp_c"] == prov["brake_front_kpa"] == "synthetic"
    # sanity of the synthetic models over a lap
    temps = [src.sample(t)["tire_temp_fl"][0] for t in range(0, int(src.duration_s))]
    press = [src.sample(t)["tire_press_fl"][0] for t in range(0, int(src.duration_s))]
    assert 35 < min(temps) and max(temps) < 110 and 60 < min(press) and max(press) < 120
    # steering comes from the lap sim, not the lateral-g estimate
    mid = src.sample(src.duration_s / 2)
    assert mid["steering_deg"][0] != pytest.approx(estimate_steering_yaw(mid["speed_kmh"][0], mid["g_lat"][0])[0])


@needs_matlab
def test_matlab_sim_source_in_the_pit_wall(cfg, tmp_path, monkeypatch):
    import pitwall.service as service_mod

    clock = [1000.0]
    monkeypatch.setattr(service_mod.time, "monotonic", lambda: clock[0])
    svc = PitWallService(cfg, results=tmp_path / "results")  # real car_data/, mock recordings to tmp
    svc.control({"ld_entry_kmh": 45})
    base = [r for r in svc.matlab_runs() if "BASE" in r]  # a run without its own DRS triggers keeps the slider
    svc.control({"source": "matlab", **({"run": base[0]} if base else {})})
    snap = svc.snapshot()
    assert snap["source"]["kind"] == "matlab" and snap["source"]["run"] and not snap["started"]
    assert snap["mock"]["ld_entry_kmh"] == pytest.approx(45)  # slider setting carried over
    svc.control({"start": True, "record": True})
    for _ in range(int(20.0 / 0.02)):
        clock[0] += 0.02
        svc.advance()
    snap = svc.snapshot()
    v = snap["values"]
    assert snap["link"]["state"] == "live" and snap["mock"]["provenance"]["tire_temp_rr"] == "synthetic"
    for k in ("tire_temp_fl", "tire_press_rr", "brake_front_kpa", "wheel_speed_rl_kmh", "oil_temp_c", "steering_deg"):
        assert v[k]["st"] == "OK" and v[k]["v"] is not None, k
    assert snap["drs"]["state"] in ("HIGH_DOWNFORCE", "REDUCED_DRAG")
    assert not [a for a in snap["alerts"] if a["level"] == "alarm"]
    svc.close()
    assert list((tmp_path / "results" / "live_sessions").glob("MATLAB_*.csv"))


# ---------------------------------------------------------------- satellite map tiles
def test_map_tiles_cache_offline_backoff_and_validation(tmp_path):
    import urllib.error
    from pitwall.map_tiles import RETRY_OFFLINE_S, TileCache

    jpeg, calls, now = b"\xff\xd8 fake jpeg", [], [0.0]
    mode = {"v": "ok"}

    def fetch(url):
        calls.append(url)
        if mode["v"] == "offline":
            raise OSError("no network")
        if mode["v"] == "missing":
            raise urllib.error.HTTPError(url, 404, "nope", {}, None)
        return b"<html>error</html>" if mode["v"] == "html" else jpeg

    tc = TileCache(tmp_path, url="t/{z}/{y}/{x}", fetch=fetch, clock=lambda: now[0])
    assert tc.get(19, 1, 2) == jpeg and calls == ["t/19/2/1"]
    assert tc.get(19, 1, 2) == jpeg and len(calls) == 1  # served from disk
    assert (tmp_path / "19" / "1" / "2.jpg").read_bytes() == jpeg
    assert tc.get(20, 0, 0) is None and tc.get(2, 4, 0) is None and tc.get(2, 0, -1) is None
    assert len(calls) == 1  # bad addresses never hit the network

    mode["v"] = "html"
    assert tc.get(5, 1, 1) is None and not (tmp_path / "5").exists()  # error page never cached
    mode["v"] = "missing"
    assert tc.get(5, 1, 1) is None and tc.get(5, 1, 2) is None and len(calls) == 4  # 404 is not "offline"

    mode["v"] = "offline"
    assert tc.get(6, 1, 1) is None and len(calls) == 5
    assert tc.get(6, 1, 2) is None and len(calls) == 5  # backing off: cache only
    assert tc.get(19, 1, 2) == jpeg  # cached tiles still work offline
    now[0] += RETRY_OFFLINE_S + 1
    mode["v"] = "ok"
    assert tc.get(6, 1, 2) == jpeg and len(calls) == 6


# ------------------------------------------------------------------ DRS zones in the replay (kr27-01ZONE-dec)
def test_replay_runs_drs_on_zones_and_telemetry_carries_them(cfg):
    mock = MockEsp32(cfg, SyntheticLap())
    zs = mock.zone_summary()
    assert zs and zs["zones"] and all(z["gps"] for z in zs["zones"]) and zs["max_lat_g"] == 1.0
    link, live = LoopbackLink(), LiveTelemetry(mock.config.get("pitwall_alarms"))
    opens, prev = [], None
    for k in range(int(mock.source.duration_s * 200)):  # one lap
        for data in mock.tick():
            link.write(data)
        if k % 4 == 3:
            live.ingest(link.read_frames(), k * 0.005)
        r = mock.sim.row()
        if r["state"] == "REDUCED_DRAG" and prev != "REDUCED_DRAG":
            opens.append(r)
        prev = r["state"]
    assert opens and all(r["ld_via_zone"] and r["in_zone"] for r in opens)  # DRS only ever opened inside a zone
    d = live.drs()
    assert d["zone_status"] == "ACTIVE" and d["position_m"] is not None


def test_position_lost_falls_back_and_invalidates_the_position_channel(cfg):
    mock = MockEsp32(cfg, SyntheticLap())
    mock.injections["position_lost"] = True
    _, live, _ = run_mock(mock, 2000)
    d = live.drs()
    assert d["zone_status"] == "FALLBACK_NO_POSITION" and d["position_m"] is None and not d["ld_via_zone"]


@needs_car_data
def test_motec_replay_has_track_position_from_the_c125_distance():
    src = MotecReplay(REAL_LOGS[0])
    assert src.distance_m and src.position_at(src.duration_s) > 300
    assert src.reference_lap()["lat_g"]
