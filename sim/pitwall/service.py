"""Pit wall service used by the dashboard server: owns the data source and live state.

Sources: "mock" (MockEsp32 replaying a MoTeC log), "matlab" (MockEsp32 replaying a MATLAB lap-sim run,
every channel populated), "serial" (USB), "udp" (Wi-Fi). Both replays go through the same mock ESP32 ->
LoopbackLink path. Recordings: replay sessions go to results/live_sessions/ (they are not car data);
real-link sessions go to car_data/motec_logged/live_sessions/.
"""
from __future__ import annotations

import math
import threading
import time
from datetime import datetime
from pathlib import Path

from .channels import BY_ID, CATALOG, STATUS_NAMES
from active_aero_sim.run_names import label as run_label

from .matlab_source import MatlabReplay, find_runs
from .mock_esp32 import INJECTIONS, TICK_MS, MockEsp32, default_source
from .receiver import DEFAULT_BAUD, LiveTelemetry, LoopbackLink, SerialLink, SessionRecorder, UdpLink, list_serial_ports

ROOT = Path(__file__).resolve().parents[2]
CAR_DATA = ROOT / "car_data"
SPEEDS = (0.5, 1, 2, 4, 8)
DEFAULT_UDP_PORT = 5005
API_VERSION = 5  # bump when the page needs new fields; the page warns if the running server is older
LD_ENTRY_KMH_RANGE = (15.0, 120.0)  # pit-wall slider limits (replay sources only)
REPLAY_KINDS = ("mock", "matlab")


def _num(v):
    return None if isinstance(v, float) and (math.isnan(v) or math.isinf(v)) else v


class PitWallService:
    def __init__(self, config: dict, car_data: Path = CAR_DATA, results: Path = ROOT / "results"):
        self.config = config
        self.car_data = car_data
        self.results = results
        self.lock = threading.Lock()
        self._sources: dict[tuple, object] = {}  # loaded lazily and cached (parsing a log takes a moment)
        self.kind = "mock"
        self.matlab_run: str | None = None
        self._ld_entry_kmh: float | None = None  # slider setting, carried across sources and resets
        self.link = LoopbackLink()
        self.mock: MockEsp32 | None = None
        self.error = ""
        self.started = False  # the mock replay waits at t = 0 until the user presses Start
        self.paused = False
        self._paused_at = 0.0  # monotonic time the replay was paused (the view freezes at this instant)
        self.speed = 1.0
        self.live = LiveTelemetry(config.get("pitwall_alarms"))
        self._last_wall = time.monotonic()
        self._budget_ms = 0.0
        self.last_recording: str | None = None

    # ------------------------------------------------------------ source control
    @property
    def is_replay(self) -> bool:
        return self.kind in REPLAY_KINDS

    def matlab_runs(self) -> list[str]:
        return [d.name for d in find_runs(self.car_data / "matlab_simulated")]

    def _replay_source(self):
        key = (self.kind, self.matlab_run)
        if key not in self._sources:
            if self.kind == "matlab":
                self._sources[key] = MatlabReplay(self.car_data / "matlab_simulated" / self.matlab_run)
            else:
                self._sources[key] = default_source(self.car_data)
        return self._sources[key]

    def _ensure_mock(self) -> MockEsp32:
        if self.mock is None:
            self.mock = MockEsp32(self.config, self._replay_source())
            if self._ld_entry_kmh is not None:
                self.mock.set_ld_entry_speed(self._ld_entry_kmh)
        return self.mock

    def _set_source(self, kind: str, port: str | None = None, baud: int = DEFAULT_BAUD,
                    run: str | None = None) -> None:
        self.stop_recording()
        self.link.close()
        self.error = ""
        self.live = LiveTelemetry(self.config.get("pitwall_alarms"))
        self.kind = kind
        self.mock = None  # rebuilt from the new source on demand
        self.started = False  # a replay source waits for Start again
        self.paused = False  # pause only applies to the mock replay
        try:
            if kind == "serial":
                if not port:
                    raise ValueError("pick a serial port")
                self.link = SerialLink(port, baud)
            elif kind == "udp":
                self.link = UdpLink(int(port or DEFAULT_UDP_PORT))
            elif kind == "matlab":
                runs = self.matlab_runs()
                if not runs:
                    raise ValueError("no MATLAB lap-sim runs in car_data/matlab_simulated/")
                self.matlab_run = run if run in runs else runs[0]
                if getattr(self._replay_source(), "drs_config", None):
                    self._ld_entry_kmh = None  # show the run's own DRS-open speed, not the last slider value
                self.link = LoopbackLink()
                self._ensure_mock()
            else:
                self.kind = "mock"
                self.link = LoopbackLink()
        except Exception as e:  # noqa: BLE001 - any open failure is shown to the user
            self.error = f"could not open {kind} {port or ''}: {e}"
            self.kind, self.link = "mock", LoopbackLink()

    # ------------------------------------------------------------ stepping
    def advance(self) -> None:
        with self.lock:
            now = time.monotonic()
            wall_dt, self._last_wall = now - self._last_wall, now
            if self.is_replay and self.started and not self.paused:
                mock = self._ensure_mock()
                self._budget_ms = min(self._budget_ms + wall_dt * 1000 * self.speed, 2000)
                while self._budget_ms >= TICK_MS:
                    for data in mock.tick():
                        self.link.write(data)
                    self._budget_ms -= TICK_MS
            try:
                frames = self.link.read_frames()
            except Exception as e:  # noqa: BLE001 - e.g. USB cable pulled
                self.error = f"link error: {e}"
                frames = []
            self.live.ingest(frames, now)

    # ------------------------------------------------------------ controls
    def control(self, msg: dict) -> None:
        with self.lock:
            if "source" in msg:
                self._set_source(msg["source"], msg.get("port"), int(msg.get("baud") or DEFAULT_BAUD), msg.get("run"))
            if msg.get("start") and self.is_replay:
                self.started = True
                self.set_paused(False)
                self._last_wall = time.monotonic()
            if "paused" in msg and self.started:
                self.set_paused(bool(msg["paused"]))
            if msg.get("reset") and self.is_replay:
                self.reset()
            if "speed" in msg and float(msg["speed"]) in SPEEDS:
                self.speed = float(msg["speed"])
            mock = self._ensure_mock() if self.is_replay else None
            if mock:
                for k, v in msg.get("inject", {}).items():
                    if k in INJECTIONS:
                        mock.injections[k] = bool(v)
                if msg.get("clear_injections"):
                    mock.injections = {k: False for k in INJECTIONS}
                if msg.get("fault_reset"):
                    mock.fault_reset()
                if msg.get("reboot"):
                    mock.reboot()
                if "ld_entry_kmh" in msg:
                    kmh = float(msg["ld_entry_kmh"])
                    if not (LD_ENTRY_KMH_RANGE[0] <= kmh <= LD_ENTRY_KMH_RANGE[1]) or not mock.set_ld_entry_speed(kmh):
                        self.error = f"DRS opening speed {kmh:.0f} km/h rejected"
                    else:
                        self.error = ""
                        self._ld_entry_kmh = kmh
            if msg.get("record") is True:
                self.start_recording()
            elif msg.get("record") is False:
                self.stop_recording()

    def set_paused(self, paused: bool) -> None:
        """Pause/resume the mock replay. The whole view freezes: link health, data ages and alarm
        timers stop too, so a pause never shows up as a lost link."""
        now = time.monotonic()
        if paused and not self.paused:
            self._paused_at = now
        elif not paused and self.paused:
            self.live.shift_time(now - self._paused_at)
        self.paused = paused
        self._last_wall = now

    def reset(self) -> None:
        """Back to the beginning: fresh mock ESP32 at t = 0 (same DRS threshold and injections),
        cleared charts/map/alerts, waiting for Start."""
        self.stop_recording()
        old = self._ensure_mock()
        self.mock = MockEsp32(old.config, old.source, seed=old.rng.randrange(1 << 30))  # fresh power-up
        self.mock.injections = dict(old.injections)
        self.link = LoopbackLink()
        self.live = LiveTelemetry(self.config.get("pitwall_alarms"))
        self.started = self.paused = False
        self._budget_ms = 0.0
        self.error = ""

    def _view_time(self) -> float:
        return self._paused_at if self.paused and self.is_replay else time.monotonic()

    def start_recording(self) -> None:
        if self.live.recorder:
            return
        stamp = datetime.now().strftime("%Y-%m-%d_%H%M%S")
        if self.is_replay:  # replays are not car data
            path = self.results / "live_sessions" / f"{'MATLAB' if self.kind == 'matlab' else 'MOCK'}_{stamp}.csv"
        else:
            path = self.car_data / "motec_logged" / "live_sessions" / f"{stamp}_{self.kind}.csv"
        self.live.recorder = SessionRecorder(path)

    def stop_recording(self) -> None:
        rec = self.live.recorder
        if rec:
            rec.close()
            self.live.recorder = None
            self.last_recording = str(rec.path.relative_to(ROOT)) if rec.path.is_relative_to(ROOT) else str(rec.path)

    def close(self) -> None:
        with self.lock:
            self.stop_recording()
            self.link.close()

    # ------------------------------------------------------------ state for the UI
    def catalog(self) -> dict:
        return {
            "channels": [{"id": c.id, "key": c.key, "label": c.label, "group": c.group, "unit": c.unit,
                          "rate_hz": c.rate_hz, "source": c.source, "motec": c.motec, "lo": c.lo, "hi": c.hi,
                          "decimals": c.decimals, "note": c.note} for c in CATALOG],
            "injections": INJECTIONS,
            "alarms": {k: v for k, v in (self.config.get("pitwall_alarms") or {}).items() if not k.startswith("_")},
            "api_version": API_VERSION,
            "matlab_runs": self.matlab_runs(),
            "matlab_run_labels": {r: run_label(self.car_data / "matlab_simulated" / r) for r in self.matlab_runs()},
            "aero": {k: (self.config.get("channels") or {}).get(k) for k in ("count", "hdf_position_deg", "ld_position_deg")},
            "speeds": SPEEDS,
            "ld_entry_kmh_range": LD_ENTRY_KMH_RANGE,
            "ld_entry_kmh_default": self.config["ld_entry_speed_mps"] * 3.6,
            "udp_port": DEFAULT_UDP_PORT,
            "baud": DEFAULT_BAUD,
        }

    def snapshot(self) -> dict:
        with self.lock:
            if self.is_replay:
                self._ensure_mock()  # the board exists (at t = 0) before Start, so its settings can be changed
            now = self._view_time()
            live = self.live
            rec = live.recorder
            values = {}
            for cid, (v, st, _t, arrival) in live.latest.items():
                values[BY_ID[cid].key] = {"v": _num(v), "st": STATUS_NAMES[st], "age_ms": round((now - arrival) * 1000)}
            return {
                "source": {"kind": self.kind, "error": self.error, "run": self.matlab_run if self.kind == "matlab" else None,
                           "port": getattr(self.link, "url", None) or getattr(self.link, "port", None)},
                "mock": self.mock.describe() if self.is_replay and self.mock else None,
                "started": self.started, "paused": self.paused, "speed": self.speed,
                "link": {**live.link_status(now), "bad_frames": self.link.errors},
                "values": values,
                "drs": _clean(live.drs()),
                "alerts": _clean(live.alerts(now)),
                "history": _clean(list(live.history)),
                "gps": list(live.gps_trail),
                "gg": list(live.gg_trail),
                "recording": {"on": rec is not None, "file": rec.path.name if rec else self.last_recording,
                              "rows": rec.rows if rec else 0, "seconds": round(time.time() - rec.started) if rec else 0},
            }

    def aero(self) -> dict:
        """Small snapshot for the Aero elements tab: is the pit wall source moving, and the DRS channels."""
        with self.lock:
            now = self._view_time()
            link = self.live.link_status(now)["state"]
            running = (self.started and not self.paused) if self.is_replay else link == "live"
            return {"running": running, "kind": self.kind, "run": self.matlab_run if self.kind == "matlab" else None,
                    "started": self.started, "paused": self.paused, "link": link, "drs": _clean(self.live.drs()),
                    "aero": {k: (self.config.get("channels") or {}).get(k) for k in ("count", "hdf_position_deg", "ld_position_deg")}}

    @staticmethod
    def ports() -> list[dict]:
        return list_serial_ports()


def _clean(v):
    if isinstance(v, float):
        return _num(v)
    if isinstance(v, dict):
        return {k: _clean(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [_clean(x) for x in v]
    return v
