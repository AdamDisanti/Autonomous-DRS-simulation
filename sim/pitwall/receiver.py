"""Laptop side: receive frames, keep live state, raise alerts, record sessions.

Links (all return decoded frames from read_frames()):
  LoopbackLink - in-process byte stream for the mock ESP32 (same COBS framing as USB)
  SerialLink   - USB serial (pyserial); any pyserial URL, e.g. COM5, /dev/cu.usbmodem1101, loop://
  UdpLink      - Wi-Fi: one frame per UDP datagram
"""
from __future__ import annotations

import csv
import math
import socket
import time
from collections import deque
from pathlib import Path

from active_aero_sim.core import CHANNELS as AERO_CHANNELS
from active_aero_sim.core import LS_CHECK, POS_STATUS, REASONS, STATES, TARGETS, ZONE_STATUS, fault_names, inhibit_names

from .channels import BY_ID, BY_KEY, CATALOG, INVALID, OK, STATUS_NAMES
from .protocol import Frame, FrameError, StreamDecoder, cobs_encode, decode

LINK_STALE_S = 0.5      # no frame for this long: data on screen is stale
LINK_LOST_S = 2.0       # no frame for this long: link lost
HISTORY_S = 30
HISTORY_HZ = 10
DEFAULT_BAUD = 921600   # 50 Hz frames are ~25 kB/s; 115200 baud is too slow


class LoopbackLink:
    kind = "mock"

    def __init__(self) -> None:
        self._buf = bytearray()
        self._decoder = StreamDecoder()

    def write(self, frame_bytes: bytes) -> None:
        self._buf += cobs_encode(frame_bytes) + b"\x00"

    def read_frames(self) -> list[Frame]:
        data, self._buf = bytes(self._buf), bytearray()
        return self._decoder.feed(data)

    @property
    def errors(self) -> int:
        return self._decoder.errors

    def close(self) -> None:
        pass


class SerialLink:
    kind = "serial"

    def __init__(self, url: str, baud: int = DEFAULT_BAUD):
        import serial  # pyserial; imported here so the mock works without it

        self.url = url
        self._port = serial.serial_for_url(url, baudrate=baud, timeout=0)
        self._decoder = StreamDecoder()

    def read_frames(self) -> list[Frame]:
        n = self._port.in_waiting
        return self._decoder.feed(self._port.read(n)) if n else []

    def write(self, data: bytes) -> None:  # used by tests (loop://) and future commands
        self._port.write(data)

    @property
    def errors(self) -> int:
        return self._decoder.errors

    def close(self) -> None:
        self._port.close()


class UdpLink:
    kind = "udp"

    def __init__(self, port: int, host: str = "0.0.0.0"):
        self.port = port
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.bind((host, port))
        self._sock.setblocking(False)
        self.errors = 0

    def read_frames(self) -> list[Frame]:
        frames = []
        while True:
            try:
                data, _ = self._sock.recvfrom(65535)
            except (BlockingIOError, InterruptedError):
                return frames
            try:
                frames.append(decode(data))
            except FrameError:
                self.errors += 1

    def close(self) -> None:
        self._sock.close()


def list_serial_ports() -> list[dict]:
    try:
        from serial.tools import list_ports
    except ImportError:
        return []
    return [{"device": p.device, "description": p.description or ""} for p in list_ports.comports()]


# ------------------------------------------------------------------ alarms
def _limit(cfg: dict, name: str):
    v = cfg.get(name)
    return None if v is None else float(v)


class AlarmMonitor:
    """Pit-wall threshold alarms with rpm gating and debounce. Thresholds come from config
    (`pitwall_alarms`); the real config leaves them TBD so nothing alarms until approved."""

    def __init__(self, alarm_cfg: dict | None):
        self.cfg = {k: v for k, v in (alarm_cfg or {}).items() if not k.startswith("_") and k in BY_KEY}
        self._since: dict[tuple[str, str], float] = {}

    def shift_time(self, dt_s: float) -> None:
        self._since = {k: t + dt_s for k, t in self._since.items()}

    def check(self, latest: dict, now_s: float) -> list[dict]:
        rpm = latest.get(BY_KEY["rpm"].id)
        rpm_v = rpm[0] if rpm and rpm[1] == OK else math.nan
        alerts = []
        for key, c in self.cfg.items():
            ch = BY_KEY[key]
            cur = latest.get(ch.id)
            hit = None
            if cur and cur[1] == OK and not math.isnan(cur[0]):
                v = cur[0]
                gate = _limit(c, "min_rpm")
                if gate is None or (not math.isnan(rpm_v) and rpm_v >= gate):
                    for level in ("alarm", "warn"):
                        lo, hi = _limit(c, f"low_{level}"), _limit(c, f"high_{level}")
                        if lo is not None and v < lo:
                            hit = (level, f"{ch.label} low", v)
                            break
                        if hi is not None and v > hi:
                            hit = (level, f"{ch.label} high", v)
                            break
            k = (key, hit[0]) if hit else None
            for old in [x for x in self._since if x[0] == key and x != k]:
                del self._since[old]
            if hit:
                since = self._since.setdefault(k, now_s)
                if now_s - since >= (c.get("debounce_ms") or 0) / 1000.0:
                    alerts.append({"level": hit[0], "key": key, "text": hit[1], "value": hit[2]})
        return alerts


# ------------------------------------------------------------------ recorder
APEX_COLUMNS = (  # Apex Delta canonical extract columns (Lap sim/apex_delta/public/demo-real.csv) come first
    ("Time_s", None), ("Distance_m", None), ("Speed_kmh", "speed_kmh"), ("Throttle_percent", "throttle_pedal_pct"),
    ("Brake_pressure_psi", "brake_rear_kpa"), ("Gear", "gear"), ("RPM", "rpm"), ("LatG_g", "g_lat"),
    ("LongG_g", "g_long"), ("VertG_g", "g_vert"), ("FrontHeave_mm", "front_heave_mm"),
    ("FrontRoll_mm", "front_roll_mm"), ("RearHeave_mm", "rear_heave_mm"), ("RearRoll_mm", "rear_roll_mm"),
    ("Latitude_deg", "gps_lat"), ("Longitude_deg", "gps_lon"),
)
KPA_PER_PSI = 6.894757


class SessionRecorder:
    """One CSV row per received frame, holding the latest value of every channel."""

    def __init__(self, path: Path):
        path.parent.mkdir(parents=True, exist_ok=True)
        self.path = path
        self._f = open(path, "w", newline="", encoding="utf-8")
        self._extra = [c for c in CATALOG if c.key not in {k for _, k in APEX_COLUMNS}]
        self._w = csv.writer(self._f)
        self._w.writerow([n for n, _ in APEX_COLUMNS] + [f"{c.key}" for c in self._extra])
        self.rows = 0
        self._t0: int | None = None
        self._last_t: float | None = None
        self.distance_m = 0.0
        self.started = time.time()

    def write(self, t_ms: int, latest: dict) -> None:
        if self._t0 is None:
            self._t0 = t_ms
        t = (t_ms - self._t0) / 1000.0

        def val(key):
            cur = latest.get(BY_KEY[key].id)
            return cur[0] if cur and cur[1] == OK else math.nan

        speed = val("speed_kmh")
        if self._last_t is not None and not math.isnan(speed):
            self.distance_m += max(0.0, speed / 3.6 * (t - self._last_t))
        self._last_t = t
        row = []
        for name, key in APEX_COLUMNS:
            if name == "Time_s":
                v = t
            elif name == "Distance_m":
                v = self.distance_m
            elif name == "Brake_pressure_psi":
                v = val(key) / KPA_PER_PSI
            else:
                v = val(key)
            row.append("" if math.isnan(v) else round(v, 6))
        row += ["" if math.isnan(v := val(c.key)) else round(v, 6) for c in self._extra]
        self._w.writerow(row)
        self.rows += 1

    def close(self) -> None:
        self._f.close()


# ------------------------------------------------------------------ live state
class LiveTelemetry:
    def __init__(self, alarm_cfg: dict | None = None):
        self.latest: dict[int, tuple[float, int, int, float]] = {}  # id -> (value, status, esp_t_ms, arrival_s)
        self.alarms = AlarmMonitor(alarm_cfg)
        self.threshold_alerts: list[dict] = []  # evaluated per frame so debounce follows the data
        self.history: deque[dict] = deque(maxlen=HISTORY_S * HISTORY_HZ)
        self.gps_trail: deque[tuple[float, float]] = deque(maxlen=6000)
        self.gg_trail: deque[tuple[float, float]] = deque(maxlen=150)
        self.frames = 0
        self.lost = 0
        self.restarts = 0
        self.boot_id: int | None = None
        self.last_seq: int | None = None
        self.last_arrival: float | None = None
        self.last_t_ms = 0
        self.simulated = False
        self._arrivals: deque[float] = deque(maxlen=200)
        self._recent: deque[tuple[float, int]] = deque(maxlen=400)  # (arrival, lost since previous)
        self._next_hist = 0.0
        self.recorder: SessionRecorder | None = None

    # ------------------------------------------------------------ ingest
    def ingest(self, frames: list[Frame], now_s: float) -> None:
        for f in frames:
            gap = 0
            if self.boot_id is not None and f.boot_id != self.boot_id:
                self.restarts += 1
                self.last_seq = None
            if self.last_seq is not None:
                gap = (f.seq - self.last_seq - 1) & 0xFFFF
                if gap > 1000:  # out-of-order or duplicate: not a loss
                    gap = 0
                self.lost += gap
            self.boot_id, self.last_seq = f.boot_id, f.seq
            self.frames += 1
            self.simulated = f.simulated
            self.last_arrival = now_s
            self.last_t_ms = f.t_ms
            self._arrivals.append(now_s)
            self._recent.append((now_s, gap))
            for cid, status, value in f.entries:
                if cid in BY_ID:
                    self.latest[cid] = (value, status, f.t_ms, now_s)
            self.threshold_alerts = self.alarms.check(self.latest, now_s)
            if self.recorder:
                self.recorder.write(f.t_ms, self.latest)
            self._sample_trails(f.t_ms / 1000.0)

    def shift_time(self, dt_s: float) -> None:
        """Move every receive timestamp forward by dt (after a replay pause), so the pause
        doesn't count as link silence, stale data or alarm time."""
        self.latest = {k: (v, st, t, a + dt_s) for k, (v, st, t, a) in self.latest.items()}
        if self.last_arrival is not None:
            self.last_arrival += dt_s
        self._arrivals = deque((a + dt_s for a in self._arrivals), maxlen=self._arrivals.maxlen)
        self._recent = deque(((a + dt_s, g) for a, g in self._recent), maxlen=self._recent.maxlen)
        self.alarms.shift_time(dt_s)

    def value(self, key: str) -> float:
        cur = self.latest.get(BY_KEY[key].id)
        return cur[0] if cur and cur[1] == OK else math.nan

    def _sample_trails(self, t_s: float) -> None:
        if t_s < self._next_hist and self.history:
            return
        self._next_hist = t_s + 1.0 / HISTORY_HZ
        if self.history and t_s < self.history[-1]["t"]:  # ESP32 clock restarted
            self.history.clear()
        v = self.value
        self.history.append({
            "t": t_s, "speed": v("speed_kmh"), "rpm": v("rpm"), "throttle": v("throttle_pedal_pct"),
            "brake": v("brake_rear_kpa"), "state": None if math.isnan(v("drs_state")) else STATES[int(v("drs_state"))],
        })
        lat, lon = v("gps_lat"), v("gps_lon")
        if not (math.isnan(lat) or math.isnan(lon)):
            if not self.gps_trail or (lat, lon) != self.gps_trail[-1]:
                self.gps_trail.append((lat, lon))
        gl, gx = v("g_lat"), v("g_long")
        if not (math.isnan(gl) or math.isnan(gx)):
            self.gg_trail.append((gl, gx))

    # ------------------------------------------------------------ link health
    def link_status(self, now_s: float) -> dict:
        age = None if self.last_arrival is None else now_s - self.last_arrival
        window = [a for a in self._arrivals if now_s - a <= 2.0]
        recent = [(a, g) for a, g in self._recent if now_s - a <= 5.0]
        got, lost = len(recent), sum(g for _, g in recent)
        if age is None:
            state = "waiting"
        elif age > LINK_LOST_S:
            state = "lost"
        elif age > LINK_STALE_S:
            state = "stale"
        else:
            state = "live"
        return {
            "state": state, "age_ms": None if age is None else round(age * 1000),
            "fps": round(len(window) / 2.0, 1), "loss_pct": round(100.0 * lost / (got + lost), 1) if got + lost else 0.0,
            "frames": self.frames, "lost": self.lost, "restarts": self.restarts, "boot_id": self.boot_id,
            "simulated": self.simulated, "esp_t_s": self.last_t_ms / 1000.0,
        }

    # ------------------------------------------------------------ DRS decode
    def drs(self) -> dict | None:
        v = self.value
        if math.isnan(v("drs_state")):
            return None
        chans = []
        for i, ch in enumerate(AERO_CHANNELS):
            if BY_KEY[f"drs_{ch}_pos_status"].id not in self.latest:
                continue
            chans.append({
                "name": ch, "cmd": v(f"drs_{ch}_cmd_deg"), "sensor": v(f"drs_{ch}_sensor_deg"),
                "status": POS_STATUS[int(v(f"drs_{ch}_pos_status"))],
                "ls_hdf": bool(v(f"drs_{ch}_ls_hdf")), "ls_ld": bool(v(f"drs_{ch}_ls_ld")),
                "ls_check": LS_CHECK[int(v(f"drs_{ch}_ls_check"))], "ls_fault": LS_CHECK[int(v(f"drs_{ch}_ls_fault"))],
            })
        return {
            "state": STATES[int(v("drs_state"))], "reason": REASONS[int(v("drs_reason"))],
            "target": TARGETS[int(v("drs_target"))], "command_enabled": bool(v("drs_command_enabled")),
            "output_confirmed": bool(v("drs_output_confirmed")),
            "active_faults": fault_names(int(v("drs_active_faults"))),
            "latched_faults": fault_names(int(v("drs_latched_faults"))),
            "inhibit": inhibit_names(int(v("drs_inhibit_flags"))),
            "manual_inhibit": bool(v("drs_manual_inhibit")), "actuator_power": bool(v("drs_actuator_power")),
            "transitions": int(v("drs_transition_count")) if not math.isnan(v("drs_transition_count")) else 0,
            "zone_status": ZONE_STATUS[int(v("drs_zone_status"))] if not math.isnan(v("drs_zone_status")) else None,
            "in_zone": bool(v("drs_in_zone")) if not math.isnan(v("drs_in_zone")) else None,
            "ld_via_zone": bool(v("drs_ld_via_zone")) if not math.isnan(v("drs_ld_via_zone")) else False,
            "position_m": None if math.isnan(v("drs_position_m")) else v("drs_position_m"),
            "channels": chans,
        }

    # ------------------------------------------------------------ alerts
    def alerts(self, now_s: float) -> list[dict]:
        out = []
        link = self.link_status(now_s)
        if link["state"] in ("lost", "stale"):
            out.append({"level": "alarm" if link["state"] == "lost" else "warn", "key": "link",
                        "text": f"No data from the ESP32 for {link['age_ms'] / 1000:.1f} s"})
        elif link["loss_pct"] >= 5:
            out.append({"level": "warn", "key": "link", "text": f"Link dropping {link['loss_pct']:.0f}% of frames"})
        for c in CATALOG:
            cur = self.latest.get(c.id)
            if cur is None:
                continue
            value, status = cur[0], cur[1]
            if c.group == "ECU warnings" and status == OK and value >= 0.5:
                if c.source == "motec_suspect":
                    out.append({"level": "info", "key": c.key, "text": f"{c.label} (decode unverified)"})
                else:
                    out.append({"level": "alarm", "key": c.key, "text": c.label})
            elif c.source in ("motec", "derived") and status != OK and c.group != "ECU warnings":
                if not (c.key == "lambda" and status == INVALID):  # LTC sensor warming up
                    out.append({"level": "warn", "key": c.key, "text": f"{c.label}: {STATUS_NAMES[status].lower()}"})
        out += self.threshold_alerts
        d = self.drs()
        if d:
            if d["latched_faults"]:
                out.append({"level": "alarm", "key": "drs", "text": "DRS fault latched: " + ", ".join(d["latched_faults"])})
            elif d["state"] == "COMMANDED_FALLBACK":
                out.append({"level": "alarm", "key": "drs", "text": "DRS in fallback (" + d["reason"].replace("_", " ").lower() + ")"})
            if d["state"] == "INHIBITED":
                out.append({"level": "warn", "key": "drs", "text": "DRS inhibited (" + d["reason"].replace("_", " ").lower() + ")"})
            bad = [c["name"] for c in d["channels"] if c["status"] in ("UNCONFIRMED", "UNKNOWN")]
            if bad:
                out.append({"level": "warn", "key": "drs", "text": "Wing position not confirmed: " + ", ".join(bad)})
        order = {"alarm": 0, "warn": 1, "info": 2}
        return sorted(out, key=lambda a: order[a["level"]])
